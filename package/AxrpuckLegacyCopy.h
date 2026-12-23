// SPDX-License-Identifier: BSD-2-Clause-Patent
// Included by NativeLegacyDisplay.cpp through the generated ABI header (scripts/build-axrpuck-legacy-display.py): on the glasses the driver's CPU copy goes into a
// buffer that is not on screen, and AxrpuckDp.cpp shows it together with the header of its pose. Anywhere else into the boot framebuffer,
// as before. Only 8-bit pictures; the half-float conversion still writes into the boot framebuffer.
#pragma once
extern "C" volatile void *axrpuck_dp_draw_begin(uint64_t bytes,uint64_t stride,uint32_t width,uint32_t height);
extern "C" void axrpuck_dp_draw_end(volatile void *buffer,int good);
static inline int axrpuck_copy_pixels(volatile void *destination,uint64_t destinationBytes,uint64_t destinationStride,const void *source,
    uint64_t sourceBytes,uint64_t sourceStride,uint32_t width,uint32_t height) {
    volatile void *const buffer=axrpuck_dp_draw_begin(destinationBytes,destinationStride,width,height);
    const int good=native_legacy_copy_pixels(buffer?buffer:destination,destinationBytes,destinationStride,source,sourceBytes,sourceStride,
        width,height);
    if(buffer)axrpuck_dp_draw_end(buffer,good);
    return good;
}
static inline int axrpuck_fill_pixels(volatile void *destination,uint64_t destinationBytes,uint64_t destinationStride,uint32_t width,
    uint32_t height,uint32_t value) {
    volatile void *const buffer=axrpuck_dp_draw_begin(destinationBytes,destinationStride,width,height);
    const int good=native_legacy_fill_pixels(buffer?buffer:destination,destinationBytes,destinationStride,width,height,value);
    if(buffer)axrpuck_dp_draw_end(buffer,good);
    return good;
}
#define native_legacy_copy_pixels axrpuck_copy_pixels
#define native_legacy_fill_pixels axrpuck_fill_pixels
