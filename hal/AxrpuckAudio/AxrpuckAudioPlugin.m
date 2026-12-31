// AxrpuckAudioPlugin.m: the puck's CoreAudio device on visionOS. The sound goes to the kernel's DisplayPort audio
// driver when that runs (boot argument dpaud); otherwise the device is a clocked null sink.
//
// Derived from vphone-cli's VPVirtIOSoundPlugin.m (MIT, Copyright (c) 2026 @Lakr233, see LICENSE.vphone-cli), which found out what
// visionOS 27.2's audio server and VirtualAudio accept. The virtio transport is replaced by a sink that measures the mix and
// hands it to the kernel's ring.
//
// audiomxd loads this bundle from /System/Library/Audio/Plug-Ins/HAL when the kernel has published AxrpuckAudio (Info.plist's loading
// condition, boot argument aud=1). VirtualAudio builds a speaker port only for a device UID it knows ("PuffinOutput") and runs Vision
// Pro's AID10001 tuning into it, whose last stage is a two-way crossover: four Float32 channels at 48 kHz and nothing else.

#import "VPVirtIOSoundAudioServerDriver.h"

#include <IOKit/IOKitLib.h>
#include <dlfcn.h>
#include <mach-o/dyld.h>
#include <mach/mach_time.h>
#include <math.h>
#include <os/log.h>
#include <ptrauth.h>
#include <stdarg.h>
#include <stdatomic.h>
#include <string.h>
#include <unistd.h>

#include "AxrpuckAudioAbi.h"
#include "AxrpuckAudioMix.h"
#include "AxrpuckAudioRing.h"
#include "AxrpuckMicReader.h"
#include "VPVirtIOSoundClock.h"

static NSString *const kDeviceUID = @"PuffinOutput";
/// The one name under which VirtualAudio builds a built-in microphone from a device it does not know (vphone-cli's finding).
static NSString *const kMicUID = @"Digital Mic";
static const double kRate = 48000;
static const uint32_t kChannels = 4;
static const uint32_t kMicChannels = 2;
/// 260 ms, the period of Apple's virtual sound device.
static const uint32_t kTimestampPeriodFrames = 12480;
static const UInt32 kSafetyOffsetFrames = 100;
/// What AxrpuckMicReader keeps back beyond a read (AX_MIC_SLACK), in 48 kHz frames.
static const UInt32 kMicLatencyFrames = (UInt32)AX_MIC_SLACK * 3;
static const float kMinimumDecibels = -36.0f;
static const int64_t kReportSeconds = 10;

/// Selectors the visionOS SDK's trimmed CoreAudio headers leave out.
static const UInt32 kPropertyMute = 'mute';
static const UInt32 kPropertyNominalRate = 'nsrt';
static const UInt32 kPropertyDevices = 'dev#';
static const UInt32 kPropertyDeviceUID = 'duid';
static const UInt32 kDataSourceInternalSpeaker = 'ispk';
static const UInt32 kDataSourceInternalMicrophone = 'imic';

// MARK: - Kernel service

static io_connect_t gConnection = IO_OBJECT_NULL;
/// The DisplayPort driver's sound ring, or NULL; set once, before the device exists, and mapped as long as audiomxd runs.
static AxRing *gRing = NULL;
/// The microphones' ring, or NULL.
static AxMicRing *gMicRing = NULL;

static os_log_t AXLogHandle(void) {
    static os_log_t log;
    static dispatch_once_t once;
    dispatch_once(&once, ^{
        log = os_log_create("org.unixnu.axrpuck.audio", "plugin");
    });
    return log;
}

/// One line to the unified log and, through the service, to the kernel console. Never from the I/O thread.
static void AXLog(const char *format, ...) __attribute__((format(printf, 1, 2)));
static void AXLog(const char *format, ...) {
    char line[AXRPUCK_AUDIO_LOG_BYTES];
    va_list arguments;
    va_start(arguments, format);
    vsnprintf(line, sizeof line, format, arguments);
    va_end(arguments);
    os_log(AXLogHandle(), "%{public}s", line);
    if (gConnection != IO_OBJECT_NULL) {
        (void)IOConnectCallStructMethod(gConnection, kAxrpuckAudioLog, line, strlen(line) + 1, NULL, NULL);
    }
}

static BOOL AXOpenService(void) {
    io_service_t service = IOServiceGetMatchingService(kIOMainPortDefault, IOServiceMatching(AXRPUCK_AUDIO_CLASS));
    if (service == IO_OBJECT_NULL) {
        os_log_error(AXLogHandle(), "no %{public}s service", AXRPUCK_AUDIO_CLASS);
        return NO;
    }
    kern_return_t result = IOServiceOpen(service, mach_task_self(), 0, &gConnection);
    IOObjectRelease(service);
    if (result != KERN_SUCCESS) {
        os_log_error(AXLogHandle(), "%{public}s did not open: %#x", AXRPUCK_AUDIO_CLASS, result);
        return NO;
    }
    return YES;
}

static void AXMapRing(void) {
    mach_vm_address_t address = 0;
    mach_vm_size_t size = 0;
    kern_return_t result = IOConnectMapMemory64(gConnection, AXRPUCK_AUDIO_MEMORY_RING, mach_task_self(), &address, &size, kIOMapAnywhere);
    if (result != KERN_SUCCESS) {
        AXLog("no DisplayPort sound ring (%#x)", result);
        return;
    }
    AxRing *ring = (AxRing *)address;
    if (size < AX_RING_BYTES || ring->magic != AX_RING_MAGIC || ring->frames != AX_RING_FRAMES || ring->channels != AX_RING_CHANNELS
        || ring->rate != (uint32_t)kRate) {
        AXLog("the DisplayPort sound ring is of another version");
        return;
    }
    gRing = ring;
}

static void AXMapMicRing(void) {
    mach_vm_address_t address = 0;
    mach_vm_size_t size = 0;
    kern_return_t result = IOConnectMapMemory64(gConnection, AXRPUCK_AUDIO_MEMORY_MIC, mach_task_self(), &address, &size, kIOMapAnywhere);
    if (result != KERN_SUCCESS) {
        AXLog("no microphones' ring (%#x)", result);
        return;
    }
    AxMicRing *ring = (AxMicRing *)address;
    if (size < AX_MIC_BYTES || ring->magic != AX_MIC_MAGIC || ring->frames != AX_MIC_FRAMES || ring->channels != AX_MIC_CHANNELS
        || ring->rate != AX_MIC_RATE) {
        AXLog("the microphones' ring is of another version");
        return;
    }
    gMicRing = ring;
}

/// CoreAudio takes the host clock for 24 MHz and this board's runs at 19.2 MHz (AxrpuckAudio.cpp, setHostClock). The constant is found
/// through the code of AudioGetHostClockFrequency, `adrp; ldr d0; ret` in 24N124. Repeated at every start: the shared page can have been
/// read back from disk in between.
static void AXCorrectHostClock(void) {
    static double reported = 0;
    void *function = dlsym(RTLD_DEFAULT, "AudioGetHostClockFrequency");
    if (!function) {
        AXLog("host clock: AudioGetHostClockFrequency not found");
        return;
    }
    const uint32_t *code = (const uint32_t *)ptrauth_strip(function, ptrauth_key_function_pointer);
    uint32_t adrp = code[0], ldr = code[1];
    if ((adrp & 0x9f000000u) != 0x90000000u || (ldr & 0xffc00000u) != 0xfd400000u || ((ldr >> 5) & 31) != (adrp & 31)) {
        AXLog("host clock: unexpected code %08x %08x, left alone", adrp, ldr);
        return;
    }
    int64_t pages = (int64_t)(((adrp >> 5) & 0x7ffffu) << 2 | ((adrp >> 29) & 3u));
    if (pages & (1 << 20)) {
        pages -= 1 << 21;
    }
    uint64_t address = ((uint64_t)code & ~0xfffull) + (uint64_t)(pages * 4096) + ((ldr >> 10) & 0xfffu) * 8;
    kern_return_t result = IOConnectCallScalarMethod(gConnection, kAxrpuckAudioSetHostClock, &address, 1, NULL, NULL);
    double now = ((Float64 (*)(void))function)();
    if (result != KERN_SUCCESS || now != reported) {
        reported = now;
        AXLog("host clock: CoreAudio uses %.0f Hz (result %#x)", now, result);
    }
}

// MARK: - VirtualAudio's settings

static BOOL AXImageLoaded(const char *part) {
    for (uint32_t i = 0; i < _dyld_image_count(); i++) {
        const char *name = _dyld_get_image_name(i);
        if (name && strstr(name, part)) {
            return YES;
        }
    }
    return NO;
}

/// VirtualAudio picks its board description by product: 193 is Vision Pro's. The values are set in this process, which works when the
/// plug-in is loaded before VirtualAudio reads them; the line says which came first.
static void AXSetVirtualAudioProduct(void) {
    CFStringRef domain = CFSTR("com.apple.audio.virtualaudio");
    CFPreferencesSetAppValue(CFSTR("ProductIDOverride"), (__bridge CFNumberRef)@193, domain);
    CFPreferencesSetAppValue(CFSTR("AcousticIDFolder"), CFSTR("AID10001"), domain);
    CFPreferencesSetAppValue(CFSTR("VADBlockSize"), (__bridge CFNumberRef)@480, domain);
    id product = CFBridgingRelease(CFPreferencesCopyAppValue(CFSTR("ProductIDOverride"), domain));
    AXLog("VirtualAudio product %s; VirtualAudio %s", [product description].UTF8String ?: "not set",
        AXImageLoaded("/VirtualAudio.plugin/") ? "was already loaded" : "not loaded yet");
}

/// With the effects of speaker_general.austrip bypassed (the add-on's copy) both channels of a side carry the same signal and half their
/// sum is unity. With Apple's file the headset's speaker equalizer runs, and 16 makes up for what it takes away. Bypassed, the gain of that
/// speaker chain is missing and visionOS's own volume is all there is: -18 dB at half. 18 dB more brought media out as it was made at half
/// volume, and was a little loud in the glasses. 12 dB is a choice by ear; the mixer's limiter keeps loud media from clipping.
static float AXMakeupGain(void) {
    NSDictionary *strip = [NSDictionary dictionaryWithContentsOfFile:@"/Library/Audio/Tunings/AID10001/VAD/speaker_general.austrip"];
    BOOL bypassed = NO;
    for (NSDictionary *effect in [strip[@"strips"] firstObject][@"effects"]) {
        if ([effect[@"displayname"] isEqual:@"systemEQ"]) {
            bypassed = [effect[@"bypass"] boolValue];
        }
    }
    AXLog("speaker tuning %s", !strip ? "not readable" : bypassed ? "bypassed" : "is Apple's");
    return bypassed ? 0.5f * 4 : 16.0f;
}

// MARK: - 48 kHz for Null_Device

/// VirtualAudio's default route pairs the speaker with HALS_NullDevice as its input and makes that the aggregate's clock. It starts at
/// 44.1 kHz, against which the speaker's 48 kHz misses every I/O deadline, so it and the aggregates are set to 48 kHz once a route has
/// been set up. The HAL's client calls are not in the SDK.
typedef OSStatus (*AXGetSize)(UInt32, const AudioObjectPropertyAddress *, UInt32, const void *, UInt32 *);
typedef OSStatus (*AXGetData)(UInt32, const AudioObjectPropertyAddress *, UInt32, const void *, UInt32 *, void *);
typedef OSStatus (*AXSetData)(UInt32, const AudioObjectPropertyAddress *, UInt32, const void *, UInt32, const void *);
typedef OSStatus (*AXListener)(UInt32, UInt32, const AudioObjectPropertyAddress *, void *);
typedef OSStatus (*AXAddListener)(UInt32, const AudioObjectPropertyAddress *, AXListener, void *);

static void AXAlignRates(void);

static dispatch_queue_t AXRateQueue(void) {
    static dispatch_queue_t queue;
    static dispatch_once_t once;
    dispatch_once(&once, ^{
        queue = dispatch_queue_create("org.unixnu.axrpuck.audio.rate", DISPATCH_QUEUE_SERIAL);
    });
    return queue;
}

static OSStatus AXRatesChanged(UInt32 object, UInt32 count, const AudioObjectPropertyAddress *addresses, void *context) {
    (void)object;
    (void)count;
    (void)addresses;
    (void)context;
    dispatch_async(AXRateQueue(), ^{
        AXAlignRates();
    });
    return kAudioHardwareNoError;
}

static void AXAlignRates(void) {
    dispatch_assert_queue(AXRateQueue());
    static AXGetSize getSize;
    static AXGetData getData;
    static AXSetData setData;
    static AXAddListener addListener;
    static UInt32 watched = 0;
    static dispatch_once_t once;
    const UInt32 system = 1;
    const AudioObjectPropertyAddress devices = {kPropertyDevices, kAudioObjectPropertyScopeGlobal, 0};
    const AudioObjectPropertyAddress uidAddress = {kPropertyDeviceUID, kAudioObjectPropertyScopeGlobal, 0};
    const AudioObjectPropertyAddress rateAddress = {kPropertyNominalRate, kAudioObjectPropertyScopeGlobal, 0};
    dispatch_once(&once, ^{
        getSize = (AXGetSize)dlsym(RTLD_DEFAULT, "AudioObjectGetPropertyDataSize");
        getData = (AXGetData)dlsym(RTLD_DEFAULT, "AudioObjectGetPropertyData");
        setData = (AXSetData)dlsym(RTLD_DEFAULT, "AudioObjectSetPropertyData");
        addListener = (AXAddListener)dlsym(RTLD_DEFAULT, "AudioObjectAddPropertyListener");
        if (addListener) {
            (void)addListener(system, &devices, AXRatesChanged, NULL);
        }
    });
    if (!getSize || !getData || !setData) {
        return;
    }
    UInt32 ids[128];
    UInt32 bytes = 0;
    if (getSize(system, &devices, 0, NULL, &bytes) != 0 || bytes > sizeof ids
        || getData(system, &devices, 0, NULL, &bytes, ids) != 0) {
        return;
    }
    for (UInt32 i = 0; i < bytes / sizeof ids[0]; i++) {
        CFStringRef name = NULL;
        UInt32 size = sizeof name;
        if (getData(ids[i], &uidAddress, 0, NULL, &size, &name) != 0 || !name) {
            continue;
        }
        NSString *uid = CFBridgingRelease(name);
        BOOL null = [uid isEqualToString:@"Null_Device"];
        if (!null && ![uid hasPrefix:@"VAD [vdef]"] && ![uid hasPrefix:@"VAD [vhaw]"]
            && ![uid isEqualToString:@"VirtualAudioDevice_Default"]) {
            continue;
        }
        double rate = 0;
        size = sizeof rate;
        if (getData(ids[i], &rateAddress, 0, NULL, &size, &rate) == 0 && fabs(rate - kRate) > 0.5) {
            OSStatus status = setData(ids[i], &rateAddress, 0, NULL, sizeof kRate, &kRate);
            AXLog("%s (id %u): %.0f -> %.0f Hz, status %d", uid.UTF8String, (unsigned)ids[i], rate, kRate, (int)status);
        }
        if (null && addListener && watched != ids[i]) {
            watched = ids[i];
            (void)addListener(ids[i], &rateAddress, AXRatesChanged, NULL);
        }
    }
}

/// After a route change, once VirtualAudio has finished with it.
static void AXAlignRatesSoon(void) {
    static _Atomic uint64_t generation;
    uint64_t mine = atomic_fetch_add(&generation, 1) + 1;
    for (int64_t delay = 250; delay <= 1000; delay += 750) {
        dispatch_after(dispatch_time(DISPATCH_TIME_NOW, delay * (int64_t)NSEC_PER_MSEC), AXRateQueue(), ^{
            if (atomic_load(&generation) == mine) {
                AXAlignRates();
            }
        });
    }
}

// MARK: - Stream

static ASDStreamFormat *AXFormat(uint32_t channels) {
    AudioStreamBasicDescription description = {
        .mSampleRate = kRate,
        .mFormatID = kAudioFormatLinearPCM,
        .mFormatFlags = kAudioFormatFlagIsFloat | kAudioFormatFlagIsPacked,
        .mBytesPerPacket = channels * sizeof(float),
        .mFramesPerPacket = 1,
        .mBytesPerFrame = channels * sizeof(float),
        .mChannelsPerFrame = channels,
        .mBitsPerChannel = 8 * sizeof(float),
    };
    ASDStreamFormat *format = [[ASDStreamFormat alloc] initWithAudioStreamBasicDescription:&description];
    format.minimumSampleRate = kRate;
    format.maximumSampleRate = kRate;
    return format;
}

/// What both directions share: one format, and a set of it.
@interface AXAudioStream : ASDStream
@property (weak, nonatomic) ASDAudioDevice *device;
- (instancetype)initWithDirection:(ASDStreamDirection)direction channels:(uint32_t)channels plugin:(ASDPlugin *)plugin;
- (void)setGain:(float)gain;
@end

@interface AXSpeakerStream : AXAudioStream
- (instancetype)initWithPlugin:(ASDPlugin *)plugin;
@end

@interface AXMicStream : AXAudioStream
- (instancetype)initWithPlugin:(ASDPlugin *)plugin;
@end

@implementation AXAudioStream

- (instancetype)initWithDirection:(ASDStreamDirection)direction channels:(uint32_t)channels plugin:(ASDPlugin *)plugin {
    self = [super initWithDirection:direction withPlugin:plugin];
    if (!self) {
        return nil;
    }
    ASDStreamFormat *format = AXFormat(channels);
    self.streamName = direction == ASDStreamDirectionInput ? @"Input Stream" : @"Output Stream";
    self.physicalFormat = format;
    self.physicalFormats = @[format];
    return self;
}

- (void)setGain:(float)gain {
    (void)gain;
}

- (BOOL)deviceChangedToSamplingRate:(double)rate {
    return rate == kRate && [super deviceChangedToSamplingRate:rate];
}

/// ASDStream refuses a plug-in stream's format. There is one format here, so a set of it is the device's rate change.
- (BOOL)setProperty:(AudioObjectPropertyAddress *)address withQualifierSize:(UInt32)qualifierSize
      qualifierData:(const void *)qualifierData dataSize:(UInt32)dataSize andData:(const void *)data forClient:(UInt32)clientID {
    if ([super setProperty:address withQualifierSize:qualifierSize qualifierData:qualifierData dataSize:dataSize andData:data
                 forClient:clientID]) {
        return YES;
    }
    if ((address->mSelector == kAudioStreamPropertyPhysicalFormat || address->mSelector == kAudioStreamPropertyVirtualFormat)
        && data && dataSize >= sizeof(AudioStreamBasicDescription)) {
        double rate = ((const AudioStreamBasicDescription *)data)->mSampleRate;
        ASDAudioDevice *device = self.device;
        if ([device supportsSamplingRate:rate]) {
            device.samplingRate = rate;
            return YES;
        }
    }
    return NO;
}

@end

@implementation AXSpeakerStream {
    AXAudioMix _mix;
    dispatch_queue_t _queue;
    dispatch_source_t _timer;
    uint64_t _startedAt;
    BOOL _running;
}

- (instancetype)initWithPlugin:(ASDPlugin *)plugin {
    self = [super initWithDirection:ASDStreamDirectionOutput channels:kChannels plugin:plugin];
    if (!self) {
        return nil;
    }
    AXAudioMixInit(&_mix, AXMakeupGain());
    _queue = dispatch_queue_create("org.unixnu.axrpuck.audio.stream", DISPATCH_QUEUE_SERIAL);
    [self installMixBlock];
    return self;
}

- (void)setGain:(float)gain {
    AXAudioMixSetGain(&_mix, gain);
}

/// ASDStream drops the block at every stop, so it goes back in before every start. It captures plain state only: the I/O thread must not
/// touch Objective-C, and the stream lives as long as audiomxd.
- (void)installMixBlock {
    AXAudioMix *mix = &_mix;
    AxRing *ring = gRing;
    self.writeMixBlock = ^int(UInt32 frames, const AudioServerPlugInIOCycleInfo *cycle, void *main, void *secondary, UInt32 client) {
        (void)cycle;
        (void)secondary;
        (void)client;
        AXAudioMixBlock(mix, main, frames, mach_absolute_time());
        if (ring) {
            axRingWrite(ring, main, frames);
        }
        return kAudioHardwareNoError;
    };
}

- (void)report:(const char *)what {
    dispatch_assert_queue(_queue);
    mach_timebase_info_data_t timebase;
    mach_timebase_info(&timebase);
    double tick = (double)timebase.numer / timebase.denom / 1e9;
    double seconds = (double)(mach_absolute_time() - _startedAt) * tick;
    AXAudioMixCounters c = AXAudioMixTake(&_mix);
    AXLog("%s after %.1f s: %llu frames in %llu blocks (%.0f/s), blocks <= %.1f ms apart, peak in %.4f out %.4f", what, seconds,
        (unsigned long long)c.frames, (unsigned long long)c.blocks, seconds > 0 ? (double)c.frames / seconds : 0,
        (double)c.longestGap * tick * 1000, (double)c.inPeak, (double)c.outPeak);
}

- (void)startStream {
    dispatch_sync(_queue, ^{
        if (self->_running) {
            return;
        }
        self->_running = YES;
        AXAudioMixReset(&self->_mix);
        self->_startedAt = mach_absolute_time();
        // Only while the stream runs, so an idle audiomxd is not woken.
        self->_timer = dispatch_source_create(DISPATCH_SOURCE_TYPE_TIMER, 0, 0, self->_queue);
        dispatch_source_set_timer(self->_timer, dispatch_time(DISPATCH_TIME_NOW, NSEC_PER_SEC),
            (uint64_t)kReportSeconds * NSEC_PER_SEC, NSEC_PER_SEC / 10);
        __weak AXSpeakerStream *weakSelf = self;
        dispatch_source_set_event_handler(self->_timer, ^{
            [weakSelf report:"sink"];
        });
        dispatch_resume(self->_timer);
    });
    [self installMixBlock];
    [super startStream];
}

- (void)stopStream {
    dispatch_sync(_queue, ^{
        if (!self->_running) {
            return;
        }
        self->_running = NO;
        dispatch_source_cancel(self->_timer);
        self->_timer = nil;
        [self report:"sink stopped"];
    });
    [super stopStream];
}

@end

// MARK: - Microphone

/// VirtualAudio's only route on visionOS plays and records, so this input runs whenever there is sound at all, with nobody listening. Who records is
/// known to MediaExperience, which lives in this process.
@protocol AXSystemController
- (instancetype)initWithPID:(int)pid;
- (int)copyAttributeForKey:(NSString *)key withValueOut:(id __strong *)value;
@end

static NSUInteger AXRecordingClients(void) {
    static id<AXSystemController> controller;
    static dispatch_once_t once;
    dispatch_once(&once, ^{
        Class kind = NSClassFromString(@"MXSystemController");
        if ([kind instancesRespondToSelector:@selector(initWithPID:)]
            && [kind instancesRespondToSelector:@selector(copyAttributeForKey:withValueOut:)]) {
            controller = [(id<AXSystemController>)[kind alloc] initWithPID:getpid()];
        }
        if (!controller) {
            AXLog("microphone: nobody to ask who records, it stays off");
        }
    });
    id value = nil;
    if (!controller || [controller copyAttributeForKey:@"RecordingClientPIDs" withValueOut:&value] != 0) {
        return 0;
    }
    return [value isKindOfClass:[NSArray class]] ? [(NSArray *)value count] : 0;
}

/// The stream runs almost always; the driver has the microphones on while the ring is wanted and for half a second more, which is while somebody records.
@implementation AXMicStream {
    AxMicReader _reader;
    dispatch_queue_t _queue;
    dispatch_source_t _asks;
    _Atomic BOOL _recorded;
    BOOL _running;
}

- (instancetype)initWithPlugin:(ASDPlugin *)plugin {
    self = [super initWithDirection:ASDStreamDirectionInput channels:kMicChannels plugin:plugin];
    if (!self) {
        return nil;
    }
    static const float weight[AX_MIC_CHANNELS] = {0.25f, 0.25f, 0.25f, 0.25f};
    axMicReaderInit(&_reader, weight);
    _queue = dispatch_queue_create("org.unixnu.axrpuck.audio.microphone", DISPATCH_QUEUE_SERIAL);
    // On a queue of its own: MediaExperience may be waiting for this device while it is asked.
    _asks = dispatch_source_create(DISPATCH_SOURCE_TYPE_TIMER, 0, 0,
        dispatch_queue_create("org.unixnu.axrpuck.audio.recorders", DISPATCH_QUEUE_SERIAL));
    dispatch_source_set_timer(_asks, DISPATCH_TIME_NOW, NSEC_PER_SEC / 4, NSEC_PER_SEC / 50);
    __weak AXMicStream *weak = self;
    dispatch_source_set_event_handler(_asks, ^{
        AXMicStream *stream = weak;
        if (stream) {
            [stream askWhoRecords];
        }
    });
    dispatch_resume(_asks);
    [self installReadBlock];
    return self;
}

- (void)setGain:(float)gain {
    atomic_store(&_reader.gain, gain);
}

- (void)askWhoRecords {
    const NSUInteger clients = AXRecordingClients();
    const BOOL recorded = clients != 0;
    if (atomic_exchange(&_recorded, recorded) != recorded) {
        AXLog("microphone: %lu programs record", (unsigned long)clients);
    }
}

- (void)installReadBlock {
    _Atomic BOOL *recorded = &_recorded;
    AxMicReader *reader = &_reader;
    AxMicRing *ring = gMicRing;
    mach_timebase_info_data_t timebase;
    mach_timebase_info(&timebase);
    self.readInputBlock = ^int(UInt32 frames, const AudioServerPlugInIOCycleInfo *cycle, void *main, void *secondary, UInt32 client) {
        (void)cycle;
        (void)secondary;
        (void)client;
        if (atomic_load_explicit(recorded, memory_order_relaxed)) {
            __atomic_store_n(&ring->wanted, mach_absolute_time() * timebase.numer / timebase.denom, __ATOMIC_RELEASE);
        }
        axMicRead(reader, ring, main, frames, kMicChannels);
        return kAudioHardwareNoError;
    };
}

- (void)startStream {
    dispatch_sync(_queue, ^{
        if (!self->_running) {
            self->_running = YES;
            axMicReaderStart(&self->_reader);
        }
    });
    [self installReadBlock];
    [super startStream];
    AXLog("microphone stream on");
}

- (void)stopStream {
    [super stopStream];
    dispatch_sync(_queue, ^{
        if (self->_running) {
            self->_running = NO;
            const AxMicReader *r = &self->_reader;
            AXLog("microphone stream off: %llu frames, %llu of them silent, starts %u, dry %u, peak %.4f", (unsigned long long)r->frames,
                (unsigned long long)r->silent, r->starts, r->dry, (double)r->peak);
        }
    });
}

@end

// MARK: - Controls

@class AXAudioDevice;

/// The framework's controls refuse every change a client asks for; a driver is expected to subclass them.
@interface AXAudioVolume : ASDLevelControl
@property (weak, nonatomic) AXAudioDevice *device;
@end

@interface AXAudioMute : ASDBooleanControl
@property (weak, nonatomic) AXAudioDevice *device;
@end

@interface AXAudioDevice : ASDAudioDevice
- (instancetype)initSpeakerWithPlugin:(ASDPlugin *)plugin;
- (instancetype)initMicrophoneWithPlugin:(ASDPlugin *)plugin;
- (void)addControls;
- (void)applyGain;
- (void)setMuted:(BOOL)muted;
@end

@implementation AXAudioVolume
- (BOOL)changeDecibelValue:(float)value {
    [self setDecibelValue:value];
    [self.device applyGain];
    return YES;
}
- (BOOL)changeScalarValue:(float)value {
    [self setScalarValue:value];
    [self.device applyGain];
    return YES;
}
@end

@implementation AXAudioMute
- (BOOL)changeValue:(BOOL)value {
    [self setValue:value];
    [self.device setMuted:value];
    return YES;
}
@end

// MARK: - Device

@implementation AXAudioDevice {
    VPVirtIOSoundClock _clock;
    AXAudioStream *_stream;
    ASDStreamDirection _direction;
    AXAudioVolume *_volume;
    AXAudioMute *_mute;
    _Atomic UInt32 _muted;
}

- (instancetype)initSpeakerWithPlugin:(ASDPlugin *)plugin {
    self = [self initWithUID:kDeviceUID name:@"Puck Speaker" stream:[[AXSpeakerStream alloc] initWithPlugin:plugin]
                   direction:ASDStreamDirectionOutput plugin:plugin];
    self.canBeDefaultOutputDevice = YES;
    self.canBeDefaultSystemDevice = YES;
    self.canBeDefaultInputDevice = NO;
    self.outputSafetyOffset = kSafetyOffsetFrames;
    self.outputLatency = 0;
    return self;
}

- (instancetype)initMicrophoneWithPlugin:(ASDPlugin *)plugin {
    self = [self initWithUID:kMicUID name:@"Glasses Microphone" stream:[[AXMicStream alloc] initWithPlugin:plugin]
                   direction:ASDStreamDirectionInput plugin:plugin];
    self.canBeDefaultOutputDevice = NO;
    self.canBeDefaultSystemDevice = NO;
    self.canBeDefaultInputDevice = YES;
    self.inputSafetyOffset = kSafetyOffsetFrames;
    self.inputLatency = kMicLatencyFrames;
    return self;
}

- (instancetype)initWithUID:(NSString *)uid name:(NSString *)name stream:(AXAudioStream *)stream direction:(ASDStreamDirection)direction
                     plugin:(ASDPlugin *)plugin {
    self = [super initWithDeviceUID:uid withPlugin:plugin];
    if (!self || !stream) {
        return nil;
    }
    _stream = stream;
    _direction = direction;
    _stream.device = self;
    if (direction == ASDStreamDirectionInput) {
        [self addInputStream:_stream];
    } else {
        [self addOutputStream:_stream];
    }
    VPVirtIOSoundClockConfigure(&_clock, kTimestampPeriodFrames, kRate, mach_absolute_time());
    self.deviceName = name;
    self.modelName = name;
    self.manufacturerName = @"UniXNU";
    self.canChangeDeviceName = NO;
    self.samplingRates = @[@(kRate)];
    self.samplingRate = kRate;
    self.transportType = kAudioDeviceTransportTypeUSB;
    self.timestampPeriod = kTimestampPeriodFrames;
    [self installIOBlocks];
    return self;
}

/// ASDAudioDevice drops these at every stop, as the stream does its block.
- (void)installIOBlocks {
    VPVirtIOSoundClock *clock = &_clock;
    const Boolean reads = _direction == ASDStreamDirectionInput;
    self.getZeroTimestampBlock = ^int(Float64 *sampleTime, UInt64 *hostTime, UInt64 *seed, UInt32 client) {
        (void)client;
        return VPVirtIOSoundClockZeroTimestamp(clock, mach_absolute_time(), sampleTime, hostTime, seed)
            ? kAudioHardwareNoError : kAudioHardwareUnspecifiedError;
    };
    self.willDoReadInputBlock = ^int(UInt32 operation, Boolean *willDo, Boolean *inPlace) {
        (void)operation;
        *willDo = reads;
        *inPlace = true;
        return kAudioHardwareNoError;
    };
    self.willDoWriteMixBlock = ^int(UInt32 operation, Boolean *willDo, Boolean *inPlace) {
        (void)operation;
        *willDo = !reads;
        *inPlace = true;
        return kAudioHardwareNoError;
    };
}

- (int)performStartIO {
    AXCorrectHostClock();
    [self installIOBlocks];
    int result = [super performStartIO];
    if (result == kAudioHardwareNoError) {
        VPVirtIOSoundClockAnchor(&_clock, mach_absolute_time());
    }
    AXLog("%s: start I/O: %d", _direction == ASDStreamDirectionInput ? "microphone" : "speaker", result);
    return result;
}

- (BOOL)supportsSamplingRate:(double)rate {
    return rate == kRate;
}

// MARK: Properties ASDAudioDevice does not take for a plug-in

/// The device's 'mute', which VirtualAudio's speaker route sets and reads back, has no case in ASDAudioDevice; its 'nsrt' set ends in a
/// refusal even for the current rate.
static BOOL AXIsMute(const AudioObjectPropertyAddress *address, ASDStreamDirection direction) {
    return address->mSelector == kPropertyMute && address->mElement == 0
        && (address->mScope == direction || address->mScope == kAudioObjectPropertyScopeGlobal);
}

static BOOL AXIsRate(const AudioObjectPropertyAddress *address) {
    return address->mSelector == kPropertyNominalRate && address->mElement == 0
        && address->mScope == kAudioObjectPropertyScopeGlobal;
}

- (BOOL)hasProperty:(AudioObjectPropertyAddress *)address {
    return AXIsMute(address, _direction) || [super hasProperty:address];
}

- (BOOL)isPropertySettable:(AudioObjectPropertyAddress *)address {
    return AXIsMute(address, _direction) || AXIsRate(address) || [super isPropertySettable:address];
}

- (UInt32)dataSizeForProperty:(AudioObjectPropertyAddress *)address withQualifierSize:(UInt32)qualifierSize
             andQualifierData:(const void *)qualifierData {
    return AXIsMute(address, _direction) ? (UInt32)sizeof(UInt32)
        : [super dataSizeForProperty:address withQualifierSize:qualifierSize andQualifierData:qualifierData];
}

- (BOOL)getProperty:(AudioObjectPropertyAddress *)address withQualifierSize:(UInt32)qualifierSize
      qualifierData:(const void *)qualifierData dataSize:(UInt32 *)dataSize andData:(void *)data forClient:(UInt32)clientID {
    if (AXIsMute(address, _direction)) {
        if (!dataSize || *dataSize < sizeof(UInt32) || !data) {
            return NO;
        }
        *(UInt32 *)data = atomic_load(&_muted);
        *dataSize = sizeof(UInt32);
        return YES;
    }
    return [super getProperty:address withQualifierSize:qualifierSize qualifierData:qualifierData dataSize:dataSize andData:data
                    forClient:clientID];
}

- (BOOL)setProperty:(AudioObjectPropertyAddress *)address withQualifierSize:(UInt32)qualifierSize
      qualifierData:(const void *)qualifierData dataSize:(UInt32)dataSize andData:(const void *)data forClient:(UInt32)clientID {
    if (AXIsMute(address, _direction)) {
        if (dataSize < sizeof(UInt32) || !data) {
            return NO;
        }
        BOOL muted = *(const UInt32 *)data != 0;
        [_mute setValue:muted];
        [self setMuted:muted];
        return YES;
    }
    if (AXIsRate(address)) {
        // The device already runs at the only rate it has.
        return data && dataSize >= sizeof(double) && *(const double *)data == kRate;
    }
    if ([super setProperty:address withQualifierSize:qualifierSize qualifierData:qualifierData dataSize:dataSize andData:data
                 forClient:clientID]) {
        return YES;
    }
    static _Atomic int refused;
    if (atomic_fetch_add(&refused, 1) < 16) {
        UInt32 s = CFSwapInt32HostToBig(address->mSelector), scope = CFSwapInt32HostToBig(address->mScope);
        AXLog("refused a set of '%.4s' in '%.4s'", (const char *)&s, (const char *)&scope);
    }
    return NO;
}

// MARK: Volume and mute

/// The square of the position in the control's range: -12 dB at half, unity at the top.
- (void)applyGain {
    float position = fminf(fmaxf(1 - _volume.decibelValue / kMinimumDecibels, 0), 1);
    float gain = atomic_load(&_muted) ? 0 : position * position;
    [_stream setGain:gain];
    AXLog("%s%s, %.1f dB, gain %.3f", _direction == ASDStreamDirectionInput ? "microphone " : "", atomic_load(&_muted) ? "muted" : "unmuted", (double)_volume.decibelValue, (double)gain);
    AXAlignRatesSoon();
}

- (void)setMuted:(BOOL)muted {
    atomic_store(&_muted, muted ? 1 : 0);
    [self applyGain];
}

/// The set a built-in speaker answers with. After init, before the device is added to the plug-in: from inside init the HAL drops the
/// device. Through the initializers that name the class, as the framework's factories do not give a control that answers 'mute'.
- (void)addControls {
    ASDPlugin *plugin = self.plugin;
    const BOOL input = _direction == ASDStreamDirectionInput;
    ASDSelectorValue *value = [[ASDSelectorValue alloc] init];
    [value setValue:input ? kDataSourceInternalMicrophone : kDataSourceInternalSpeaker];
    [value setName:input ? @"Microphone" : @"Speakers"];
    ASDSelectorControl *source = [[ASDSelectorControl alloc] initWithIsSettable:YES forElement:0 inScope:_direction
        withPlugin:plugin andObjectClassID:kAudioDataSourceControlClassID];
    [source addValue:value];
    [source setSelectedValues:@[value]];
    [self addControl:source];

    _mute = [[AXAudioMute alloc] initWithValue:NO isSettable:YES forElement:0 inScope:_direction withPlugin:plugin
        andObjectClassID:kAudioMuteControlClassID];
    _volume = [[AXAudioVolume alloc] initWithDecibelValue:0 minimumValue:kMinimumDecibels maximumValue:0 isSettable:YES forElement:0
        inScope:_direction withPlugin:plugin andObjectClassID:kAudioVolumeControlClassID];
    _mute.device = self;
    _volume.device = self;
    [self addControl:_mute];
    [self addControl:_volume];
}

@end

// MARK: - Plug-in

@interface AXAudioPlugin : ASDPlugin
@end

@implementation AXAudioPlugin

- (void)halInitializeWithPluginHost:(AudioServerPlugInHostRef)host {
    [super halInitializeWithPluginHost:host];
    if (!AXOpenService()) {
        return;
    }
    AXLog("plug-in loaded in %s", getprogname());
    AXMapRing();
    AXSetVirtualAudioProduct();
    AXCorrectHostClock();
    AXMapMicRing();
    AXAudioDevice *device = [[AXAudioDevice alloc] initSpeakerWithPlugin:self];
    if (!device) {
        AXLog("no device");
        return;
    }
    [device addControls];
    [self addAudioDevice:device];
    AXLog("device %s added: %.0f Hz, %u channels, %s", kDeviceUID.UTF8String, kRate, kChannels,
        gRing ? "to DisplayPort" : "null sink");
    AXAudioDevice *microphone = gMicRing ? [[AXAudioDevice alloc] initMicrophoneWithPlugin:self] : nil;
    if (microphone) {
        [microphone addControls];
        [self addAudioDevice:microphone];
        AXLog("device %s added", kMicUID.UTF8String);
    }
}

@end

__attribute__((visibility("default"))) void *AxrpuckAudioFactory(CFAllocatorRef allocator, CFUUIDRef type);

void *AxrpuckAudioFactory(CFAllocatorRef allocator, CFUUIDRef type) {
    (void)allocator;
    if (!CFEqual(type, kAudioServerPlugInTypeUUID)) {
        return NULL;
    }
    static AXAudioPlugin *plugin;
    static dispatch_once_t once;
    dispatch_once(&once, ^{
        plugin = [[AXAudioPlugin alloc] init];
    });
    return plugin.driverRef;
}
