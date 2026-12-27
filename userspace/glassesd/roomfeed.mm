// The room behind screenshots and recordings (xr/AxrpuckRoom.h). While wakeboardd has a recorder, this reads the colour
// camera (kern.axrpuck_color), has the video processor decode its HEVC pictures, and gives the part an eye sees to the kernel for wakeboardd
// (kern.axrpuck_room). The camera is on only then, and its pictures go nowhere else, nor to the disk. /private/var/puck/noroom switches it off: ./puck.sh room off.
#import <CoreMedia/CoreMedia.h>
#import <Foundation/Foundation.h>
#import <VideoToolbox/VideoToolbox.h>
#include <errno.h>
#include <fcntl.h>
#include <notify.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/sysctl.h>
#include <atomic>
#include <vector>
#include "../../package/AxrpuckCameraFrames.h"
#include "../../xr/VPhoneVisionOSXRPacket.h"
#include "annexb.h"
#include "roomfeed.h"
#include "roompage.h"
#include "ycbcr.h"

namespace {
void (*sayLine)(const char *);
__attribute__((format(printf, 1, 2))) void say(const char *format, ...) {
    char line[300];
    va_list list;
    va_start(list, format);
    vsnprintf(line, sizeof line, format, list);
    va_end(list);
    sayLine(line);
}

// The decoder gives its pictures out when it likes, a few later than they went in: waiting for each would make the video processor empty its
// queue every time, which takes a second. So each goes along with what is known of it.
struct Taken {uint64_t ns; float head[4]; uint32_t exposure, gain, nth; uint64_t arrived, put;};       // nth: of those the camera took since it is wanted, and knows how bright it is
struct Decoder {
    VTDecompressionSessionRef session = nullptr;
    CMFormatDescriptionRef format = nullptr;
    std::vector<uint8_t> sets;                          // the parameter sets that `format` was made of
    unsigned failures = 0;
    std::atomic<int> inside{0};
    void (^give)(CVPixelBufferRef image, const Taken &taken);

    void close() {
        if (session) {
            VTDecompressionSessionInvalidate(session);  // no picture comes after it
            CFRelease(session);
        }
        if (format) CFRelease(format);
        session = nullptr;
        format = nullptr;
        sets.clear();
        inside = 0;
    }
    void came(OSStatus status, CVPixelBufferRef image, Taken *taken) {
        if (!status && image) give(image, *taken);
        else if (failures++ < 5) say("room: not decoded: %d", int(status));
        delete taken;
        --inside;
    }
    bool open(const Nals &nals) {
        std::vector<uint8_t> now;
        const uint8_t *at[3] = {};
        size_t sizes[3] = {};
        for (const Nal &n : nals) {
            const unsigned type = n.type();
            if (type < 32 || type > 34) continue;
            at[type - 32] = n.bytes;
            sizes[type - 32] = n.size;
            now.insert(now.end(), n.bytes, n.bytes + n.size);
        }
        if (session && now == sets) return true;
        if (!sizes[0] || !sizes[1] || !sizes[2]) return session != nullptr;
        close();
        OSStatus error = CMVideoFormatDescriptionCreateFromHEVCParameterSets(nullptr, 3, at, sizes, 4, nullptr, &format);
        if (!error) {
            const VTDecompressionOutputCallbackRecord done = {[](void *self, void *taken, OSStatus status, VTDecodeInfoFlags, CVImageBufferRef image, CMTime, CMTime) {
                static_cast<Decoder *>(self)->came(status, image, static_cast<Taken *>(taken));
            }, this};
            error = VTDecompressionSessionCreate(nullptr, format, nullptr, nullptr, &done, &session);      // no wish for its pictures: see send()
        }
        if (error) {
            if (failures++ < 5) say("room: no decoder: %d", int(error));
            close();
            return false;
        }
        VTSessionSetProperty(session, kVTDecompressionPropertyKey_RealTime, kCFBooleanTrue);
        sets = now;
        return true;
    }
    void put(const uint8_t *bytes, size_t size, const Taken &taken) {
        const Nals nals = split(bytes, size);
        if (!open(nals)) return;
        const std::vector<uint8_t> packed = pack(nals);
        if (packed.empty()) return;
        CMBlockBufferRef block = nullptr;
        CMSampleBufferRef sample = nullptr;
        const size_t length = packed.size();
        const CMSampleTimingInfo time = {CMTimeMake(1, 30), CMTimeMake(int64_t(taken.ns), 1000000000), kCMTimeInvalid};
        OSStatus error = CMBlockBufferCreateWithMemoryBlock(nullptr, nullptr, length, nullptr, nullptr, 0, length, kCMBlockBufferAssureMemoryNowFlag, &block);
        if (!error) error = CMBlockBufferReplaceDataBytes(packed.data(), block, 0, length);
        if (!error) error = CMSampleBufferCreateReady(nullptr, block, format, 1, 1, &time, 1, &length, &sample);
        if (!error) {
            ++inside;
            Taken *const with = new Taken(taken);
            error = VTDecompressionSessionDecodeFrame(session, sample, kVTDecodeFrame_EnableAsynchronousDecompression, with, nullptr);
            if (error) {                                // then nothing comes for it
                --inside;
                delete with;
            }
        }
        if (sample) CFRelease(sample);
        if (block) CFRelease(block);
        if (error && failures++ < 5) say("room: not taken by the decoder: %d", int(error));
        if (error == kVTInvalidSessionErr) close();
    }
};

// The part of a picture that an eye sees, behind its head: what kern.axrpuck_room takes.
// It comes in the decoder's own surface, asked for nothing else: for any other, 2016 x 1512 in 420f as well, VideoToolbox makes a copy that is
// black or stays as it was. Its format says 420v, but nothing was converted: the camera's pictures use all 256 steps, as their stream says.
bool send(CVPixelBufferRef image, const Taken &taken, unsigned *light) {
    static uint8_t *const out = static_cast<uint8_t *>(calloc(1, AXRPUCK_ROOM_BYTES));
    if (!out || CVPixelBufferGetWidth(image) != 2016 || CVPixelBufferGetHeight(image) != 1512) return false;
    AxrpuckRoomHead head = {AXRPUCK_ROOM_PICTURE, taken.nth, taken.ns, {}};
    memcpy(head.head, taken.head, sizeof head.head);
    memcpy(out, &head, sizeof head);
    if (CVPixelBufferGetPlaneCount(image) != 2 || CVPixelBufferLockBaseAddress(image, kCVPixelBufferLock_ReadOnly)) return false;
    const auto plane = [&](size_t which, size_t y) {return static_cast<const uint8_t *>(CVPixelBufferGetBaseAddressOfPlane(image, which)) + y * CVPixelBufferGetBytesPerRowOfPlane(image, which) + AXRPUCK_ROOM_LEFT;};
    for (size_t y = 0; y < AXRPUCK_ROOM_HIGH; ++y)
        ycbcrRow(plane(0, y + AXRPUCK_ROOM_TOP), plane(1, (y + AXRPUCK_ROOM_TOP) / 2), out + (y + 1) * AXRPUCK_ROOM_ROW, AXRPUCK_ROOM_WIDE / 2);
    uint64_t sum = 0;
    for (size_t y = 0; y < AXRPUCK_ROOM_HIGH; y += 32) for (size_t x = 0; x < AXRPUCK_ROOM_WIDE; x += 32) sum += plane(0, y + AXRPUCK_ROOM_TOP)[x];
    *light = unsigned(sum / (AXRPUCK_ROOM_HIGH / 32 * (AXRPUCK_ROOM_WIDE / 32)));
    CVPixelBufferUnlockBaseAddress(image, kCVPixelBufferLock_ReadOnly);
    return !sysctlbyname("kern.axrpuck_room", nullptr, nullptr, out, AXRPUCK_ROOM_BYTES);
}
void wipe() {
    uint8_t none = 0;
    sysctlbyname("kern.axrpuck_room", nullptr, nullptr, &none, 1);
}

void *openPage() {
    const int fd = open(VPHONE_OPENXR_SHM_PATH, O_RDWR | O_NOFOLLOW | O_CLOEXEC);
    if (fd < 0) return nullptr;
    struct stat st;
    void *const map = !fstat(fd, &st) && st.st_size >= VPHONE_OPENXR_SHM_TOTAL_SIZE
        ? mmap(nullptr, VPHONE_OPENXR_SHM_TOTAL_SIZE, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0) : MAP_FAILED;
    close(fd);
    return map == MAP_FAILED ? nullptr : map;
}
bool offered() {
    int state = 0;
    size_t size = sizeof state;
    return access("/private/var/puck/noroom", F_OK) && !sysctlbyname("kern.axrpuck_glasses", &state, &size, nullptr, 0) && state & 1;
}

void feed() {
    void *page = nullptr;
    while (!(page = openPage())) sleep(1);
    roomPageReset(page);
    roomPageCamera(page);
    int token = 0;
    if (notify_register_check(ROOM_WANTED, &token) != NOTIFY_STATUS_OK) {say("room: no notifications"); return;}
    static Decoder decoder;
    std::vector<uint8_t> data(sizeof(AxrpuckColorHead) + AXRPUCK_COLOR_ROOM);
    bool on = false;
    static std::atomic<unsigned> shown, untracked;
    static std::atomic<bool> open;
    static std::atomic<uint64_t> from, worst, ages, coming, waiting;      // of the ages: until it was here, until the decoder had it
    unsigned late = 0, full = 0, nth = 0, extra = 0;
    uint64_t left = 0;
    decoder.give = ^(CVPixelBufferRef image, const Taken &taken) {
        if (!open || taken.ns < from) return;           // the last ones, come late
        if (!taken.head[0] && !taken.head[1] && !taken.head[2] && !taken.head[3]) ++untracked;
        unsigned light = 0;
        if (!send(image, taken, &light)) {
            if (decoder.failures++ < 5) say("room: the kernel did not take a picture: %s", strerror(errno));
            return;
        }
        const uint64_t now = clock_gettime_nsec_np(CLOCK_UPTIME_RAW), age = now - taken.ns;
        if (!shown++) say("room: first picture after %.2f s, %.0f ms old, light %u us, gain %u, %u of 255 bright", (now - from) * 1e-9, age * 1e-6, taken.exposure, taken.gain, light);
        ages += age;
        coming += taken.arrived > taken.ns ? taken.arrived - taken.ns : 0;
        waiting += taken.put > taken.arrived ? taken.put - taken.arrived : 0;
        if (shown > 12 && age > worst) worst = age;
    };
    for (unsigned round = 0;; ++round) {
        uint64_t wanted = 0;
        notify_get_state(token, &wanted);
        if (round % 32 == 0) roomPageOffer(page, offered());
        if (!wanted || !roomPageOffered(page)) @autoreleasepool {
            if (on) {
                const double lasted = (clock_gettime_nsec_np(CLOCK_UPTIME_RAW) - from) * 1e-9;
                left = clock_gettime_nsec_np(CLOCK_UPTIME_RAW);
                open = false;
                usleep(20000);                          // one that is on its way
                wipe();
                say("room: %u pictures in %.1f s, %u too old, %u with the decoder full, %u without the head's pose, %.0f ms old (%.0f to come, %.0f waiting), at most %.0f",
                    shown.load(), lasted, late, full, untracked.load(), shown ? double(ages) / shown * 1e-6 : 0,
                    shown ? double(coming) / shown * 1e-6 : 0, shown ? double(waiting) / shown * 1e-6 : 0, worst.load() * 1e-6);
            }
            on = false;
            // Opening the decoder takes more than half a second, which the next screenshot need not wait for.
            if (decoder.session && clock_gettime_nsec_np(CLOCK_UPTIME_RAW) - left > 120000000000ull) decoder.close();
            usleep(30000);
            continue;
        }
        if (!on) {
            on = true;
            late = full = nth = 0;
            shown = untracked = 0;
            worst = ages = coming = waiting = 0;
            from = clock_gettime_nsec_np(CLOCK_UPTIME_RAW);
            open = true;
        }
        @autoreleasepool {
            const AxrpuckColorAsk ask = {1, 1, 30};     // HEVC, 2016 x 1512: the size its lens was measured at
            size_t size = data.size();
            if (sysctlbyname("kern.axrpuck_color", data.data(), &size, const_cast<AxrpuckColorAsk *>(&ask), sizeof ask)) {
                if (errno != EAGAIN) usleep(100000);
                continue;
            }
            const AxrpuckColorHead &head = *reinterpret_cast<const AxrpuckColorHead *>(data.data());
            if (size < sizeof head || head.magic != AXRPUCK_COLOR_MAGIC || head.bytes != size - sizeof head || !head.ns) continue;
            // From the glasses' start on the camera takes 37 pictures to open up to a dark room, later ones begin where it was.
            if (!nth++) extra = head.exposure == 4894 && head.gain == 100 ? 28 : 0;
            const uint64_t now = clock_gettime_nsec_np(CLOCK_UPTIME_RAW);
            if (now - head.arrived > 60000000 && now > head.arrived) {++late; continue;}    // a newer one waits; each stands alone
            if (decoder.inside > 8) {++full; continue;}
            Taken taken = {head.ns, {}, head.exposure, head.gain, nth > extra ? nth - extra : 1, head.arrived, now};
            memcpy(taken.head, head.head, sizeof taken.head);
            decoder.put(data.data() + sizeof head, head.bytes - AXRPUCK_COLOR_RECORD, taken);
        }
    }
}
}

void roomFeedStart(void (*line)(const char *)) {
    sayLine = line;
    // As urgent as the tracking of head and hands: behind it, a third of a film's pictures came too late and the others were 285 ms old.
    dispatch_async(dispatch_queue_create("com.unixnu.puck.glassesd.room", dispatch_queue_attr_make_with_qos_class(DISPATCH_QUEUE_SERIAL, QOS_CLASS_USER_INTERACTIVE, 0)), ^{feed();});
}
