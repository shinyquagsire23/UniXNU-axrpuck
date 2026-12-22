// AxrpuckAudioMix.c: see AxrpuckAudioMix.h.
// The downmix and soft clip are vphone-cli's VPVirtIOSoundFilter.c (MIT, Copyright (c) 2026 @Lakr233, see LICENSE.vphone-cli).

#include "AxrpuckAudioMix.h"

#include <math.h>
#include <string.h>

static uint32_t bitsOf(float value) {
    uint32_t bits;
    memcpy(&bits, &value, sizeof bits);
    return bits;
}

static float floatOf(uint32_t bits) {
    float value;
    memcpy(&value, &bits, sizeof value);
    return value;
}

static void raise(_Atomic uint32_t *slot, float candidate) {
    uint32_t current = atomic_load_explicit(slot, memory_order_relaxed);
    while (candidate > floatOf(current)
        && !atomic_compare_exchange_weak_explicit(slot, &current, bitsOf(candidate), memory_order_relaxed, memory_order_relaxed)) {
    }
}

/// The limiter turns both sides down together as soon as one would pass the ceiling and comes back over about 0.2 s at 48 kHz.
static const float kCeiling = 0.75f, kRelease = 1.0f / (0.2f * 48000);

/// Linear up to 0.75, then bounded below 1.
static float softClip(float sample) {
    float magnitude = fabsf(sample);
    if (magnitude <= 0.75f) {
        return sample;
    }
    float excess = magnitude - 0.75f;
    return copysignf(0.75f + 0.25f * (excess / (0.25f + excess)), sample);
}

void AXAudioMixInit(AXAudioMix *mix, float makeupGain) {
    memset(mix, 0, sizeof *mix);
    atomic_init(&mix->gainBits, bitsOf(1.0f));
    mix->appliedGain = 1.0f;
    mix->makeupGain = makeupGain;
    mix->limit = 1.0f;
}

void AXAudioMixReset(AXAudioMix *mix) {
    atomic_store(&mix->frames, 0);
    atomic_store(&mix->blocks, 0);
    atomic_store(&mix->inPeakBits, 0);
    atomic_store(&mix->outPeakBits, 0);
    atomic_store(&mix->lastBlock, 0);
    atomic_store(&mix->longestGap, 0);
}

void AXAudioMixSetGain(AXAudioMix *mix, float gain) {
    atomic_store_explicit(&mix->gainBits, bitsOf(gain), memory_order_relaxed);
}

void AXAudioMixBlock(AXAudioMix *mix, float *samples, uint32_t frames, uint64_t now) {
    if (frames == 0) {
        return;
    }
    float inPeak = 0, outPeak = 0;
    // The gain moves across the block, so a change does not click.
    float target = floatOf(atomic_load_explicit(&mix->gainBits, memory_order_relaxed));
    float gain = mix->appliedGain;
    float step = (target - gain) / (float)frames;
    for (uint32_t frame = 0; frame < frames; frame++) {
        float quad[4];
        for (int channel = 0; channel < 4; channel++) {
            float sample = samples[(size_t)frame * 4 + (size_t)channel];
            quad[channel] = isfinite(sample) ? sample : 0;
            inPeak = fmaxf(inPeak, fabsf(quad[channel]));
        }
        gain += step;
        float left = (quad[0] + quad[1]) * mix->makeupGain;
        float right = (quad[2] + quad[3]) * mix->makeupGain;
        float peak = fmaxf(fabsf(left), fabsf(right));
        mix->limit += (1 - mix->limit) * kRelease;
        if (peak * mix->limit > kCeiling) {
            mix->limit = kCeiling / peak;
        }
        left = softClip(left * mix->limit) * gain;
        right = softClip(right * mix->limit) * gain;
        outPeak = fmaxf(outPeak, fmaxf(fabsf(left), fabsf(right)));
        samples[(size_t)frame * 2] = left;
        samples[(size_t)frame * 2 + 1] = right;
    }
    mix->appliedGain = target;
    raise(&mix->inPeakBits, inPeak);
    raise(&mix->outPeakBits, outPeak);
    // One I/O thread writes these three; the taker only exchanges the gap.
    uint64_t last = atomic_load_explicit(&mix->lastBlock, memory_order_relaxed);
    if (last && now > last && now - last > atomic_load_explicit(&mix->longestGap, memory_order_relaxed)) {
        atomic_store_explicit(&mix->longestGap, now - last, memory_order_relaxed);
    }
    atomic_store_explicit(&mix->lastBlock, now, memory_order_relaxed);
    atomic_fetch_add_explicit(&mix->frames, frames, memory_order_relaxed);
    atomic_fetch_add_explicit(&mix->blocks, 1, memory_order_relaxed);
}

AXAudioMixCounters AXAudioMixTake(AXAudioMix *mix) {
    return (AXAudioMixCounters){
        .frames = atomic_load(&mix->frames),
        .blocks = atomic_load(&mix->blocks),
        .longestGap = atomic_exchange(&mix->longestGap, 0),
        .inPeak = floatOf(atomic_exchange(&mix->inPeakBits, 0)),
        .outPeak = floatOf(atomic_exchange(&mix->outPeakBits, 0)),
    };
}
