// AxrpuckAudioMix.h: what the device does with one block of the HAL's mix. Real-time safe: no locks, allocation or system calls.
// The downmix and soft clip are vphone-cli's VPVirtIOSoundFilter.c (MIT, Copyright (c) 2026 @Lakr233, see LICENSE.vphone-cli).
#ifndef AxrpuckAudioMix_h
#define AxrpuckAudioMix_h

#include <stdatomic.h>
#include <stdint.h>

typedef struct {
    /// The gain the volume and mute controls ask for (a float's bits), and the one the last block ended on (I/O thread only).
    _Atomic uint32_t gainBits;
    float appliedGain;
    /// Applied when the four crossover channels are recombined.
    float makeupGain;
    /// The limiter's gain, 0 to 1 (I/O thread only).
    float limit;
    /// Since the last start.
    _Atomic uint64_t frames, blocks;
    /// Largest samples since the last take: the HAL's mix, and the stereo result.
    _Atomic uint32_t inPeakBits, outPeakBits;
    /// Host ticks: the last block's time and the longest wait between two blocks since the last take.
    _Atomic uint64_t lastBlock, longestGap;
} AXAudioMix;

typedef struct {
    uint64_t frames, blocks, longestGap;
    float inPeak, outPeak;
} AXAudioMixCounters;

void AXAudioMixInit(AXAudioMix *mix, float makeupGain);
/// Before I/O starts.
void AXAudioMixReset(AXAudioMix *mix);
void AXAudioMixSetGain(AXAudioMix *mix, float gain);

/// Folds `frames` frames of four-channel Float32 (left woofer, left tweeter, right woofer, right tweeter, the output of AID10001's
/// speaker_general.dspg) in place to interleaved stereo, limits it, applies the gain and counts the block. The stereo result is what a real
/// output would be handed.
void AXAudioMixBlock(AXAudioMix *mix, float *samples, uint32_t frames, uint64_t now);

/// The counters; the peaks and the longest gap start over.
AXAudioMixCounters AXAudioMixTake(AXAudioMix *mix);

#endif
