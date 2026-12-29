// SPDX-License-Identifier: BSD-2-Clause-Patent
// The DisplayPort input's way into the camera block: power and clocks (once, until the next reset), and the questions to the LT7911UXC bridge over
// the camera's own I2C controller. Sequences and sources: NiobeCamera.h, DP_INPUT.md. Only AxrpuckDpIn.cpp's thread comes here.
#include <pexpert/pexpert.h>
#include <sys/errno.h>
#include "AxrpuckAdsp.h"
#include "AxrpuckDpInCamera.h"
#include "AxrpuckVideo.h"
#include "AxrpuckWireless.h"

namespace {
AxrpuckWindow gCc, gCci;
AxrpuckWindow &window(unsigned which) {return which == NIOBE_CAM_GCC ? gAxrpuckGcc : which == NIOBE_CAM_CC ? gCc : gCci;}
uint32_t camRead(void *, unsigned which, uint32_t offset) {return window(which).rd(offset);}
void camWrite(void *, unsigned which, uint32_t offset, uint32_t value) {window(which).wr(offset, value);}
void camDelay(void *, unsigned us) {IODelay(us);}
const niobe_camera_io kIo = {nullptr, camRead, camWrite, camDelay};
niobe_camera gCamera = {&kIo, false, nullptr, 0, 0};
bool gTried;

int failed(const char *what) {
    printf("axrpuck dpin: camera: %s failed at %s: %#x, refused %u\n", what, gCamera.step ? gCamera.step : "?", gCamera.value, gCamera.refused);
    return -EIO;
}
// 0, or the controller's error.
uint32_t put(uint8_t reg, uint8_t value) {
    const uint8_t bytes[2] = {reg, value};
    return niobe_cci_write(&gCamera, LT7911_ADDRESS, bytes, 2);
}
uint32_t bus(bool open) {
    uint32_t error = put(LT7911_PAGE, LT7911_PAGE_INFO);
    if (!error) error = put(LT7911_BUS, open);
    IOSleep(100);                                      // the vendor's wait, both ways
    return error;
}
}  // namespace

int axrpuck_dpin_camera_on(void) {
    if (gCamera.on) return 0;
    if (gTried) return -EIO;                           // a failure is left as it is, for the log
    gTried = true;
    // The rails and MM1 are the video processor's votes, made once and never taken back; nothing here needs more.
    const int rc = axrpuck_video_votes();
    if (rc) {printf("axrpuck dpin: camera: no votes (%d)\n", rc); return rc;}
    if (!axrpuck_wireless_windows() || !gCc.map(NIOBE_CAMCC_BASE, NIOBE_CAMCC_BYTES) || !gCci.map(NIOBE_CCI0_BASE, NIOBE_CCI0_BYTES)) return failed("map");
    if (!niobe_camera_on(&gCamera)) return failed("power");
    const uint32_t i2c = axrpuck_pin_cfg(AXRPUCK_PULL_UP, 1, 2, false);
    axrpuck_pin(NIOBE_CCI0_SDA, i2c, -1);
    axrpuck_pin(NIOBE_CCI0_SCL, i2c, -1);
    const bool ready = niobe_cci_init(&gCamera);
    printf("axrpuck dpin: camera block on, I2C controller %#x\n", nc_rd(&gCamera, NIOBE_CAM_CCI, NC_CCI_VERSION));
    return ready ? 0 : failed("I2C");
}

int axrpuck_dpin_look(lt7911_picture *picture) {
    uint8_t info[LT7911_INFO_BYTES] = {}, format[3] = {};
    if (!gCamera.on) return -ENXIO;
    uint32_t error = bus(true);
    if (!error) error = put(LT7911_PAGE, LT7911_PAGE_INFO);
    if (!error) error = niobe_cci_read(&gCamera, LT7911_ADDRESS, LT7911_INFO, info, 12);
    if (!error) error = niobe_cci_read(&gCamera, LT7911_ADDRESS, LT7911_INFO + 12, info + 12, sizeof info - 12);
    if (!error) error = niobe_cci_read(&gCamera, LT7911_ADDRESS, LT7911_FORMAT, format, sizeof format);
    const uint32_t closed = bus(false);
    if (error || closed) {
        printf("axrpuck dpin: the bridge does not answer: %#x, %#x\n", error, closed);
        return -EIO;
    }
    lt7911_parse(info, format, picture);
    return 0;
}

int axrpuck_dpin_mipi(bool on) {
    static const uint8_t page[2] = {LT7911_PAGE, LT7911_PAGE_INFO};
    const uint8_t steps[6][2] = {{page[0], page[1]}, {LT7911_BUS, 1}, {page[0], page[1]}, {LT7911_MIPI, on}, {page[0], page[1]}, {LT7911_BUS, 0}};
    if (!gCamera.on) return -ENXIO;
    for (const auto &step : steps)
        if (const uint32_t error = put(step[0], step[1])) {
            printf("axrpuck dpin: camera output %s: %#x at %#x\n", on ? "on" : "off", error, step[0]);
            return -EIO;
        }
    return 0;
}
