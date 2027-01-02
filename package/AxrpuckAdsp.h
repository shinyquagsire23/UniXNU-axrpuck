/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Clients of the audio DSP (AxrpuckAdsp.cpp; the API of UniXNU-sheng's ShengAdsp.h). A client registers a GLINK channel by name at any
 * time, before or after the DSP is up. It gets the channel's state and messages through callbacks that run on the DSP thread, and these
 * must not block. Sends are queued and go out from the DSP thread, so a caller never waits for the DSP. */
#ifndef AXRPUCK_ADSP_H
#define AXRPUCK_ADSP_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

#define AXRPUCK_ADSP_MAX_MESSAGE 560u

typedef struct AxrpuckAdspChannel AxrpuckAdspChannel;
typedef struct {
    void (*state)(void *context, int up);
    void (*receive)(void *context, const uint8_t *data, uint32_t length);
} AxrpuckAdspClient;

/* Registers the channel. intent_size and intent_count are the receive buffers offered to the DSP. initiator: we open the channel;
 * otherwise we answer the DSP's open. Returns null when out of slots or memory. */
AxrpuckAdspChannel *axrpuck_adsp_channel(const char *name, uint32_t intent_size, uint32_t intent_count, int initiator,
                                         const AxrpuckAdspClient *client, void *context);
/* Queues one message of at most AXRPUCK_ADSP_MAX_MESSAGE bytes: 0 queued, -1 queue full or too big, -2 bad arguments. */
int axrpuck_adsp_send(AxrpuckAdspChannel *channel, const void *data, uint32_t length);

/* The IPC router link and its service locator (AxrpuckQrtr.c), and the USB-C alternate mode client (AxrpuckAltmode.c). Both register
 * their channels before the DSP starts. */
void axrpuck_qrtr_start(void);
void axrpuck_altmode_start(void);
/* The DP-out port (port 0) as the DSP last reported it: DP byte (pin assignment bits 0-5, HPD bit 6, IRQ bit 7) | orientation << 8 |
 * mux << 16, or -1 before any report; events counts the reports. Written by the DSP thread. */
extern volatile int32_t axrpuck_dp_state;
extern volatile uint32_t axrpuck_dp_events;
extern volatile uint32_t axrpuck_glasses_synced;  /* AxrpuckGlassesUsb.cpp: the glasses follow our clock (mach_absolute_time in ns) */
/* The head's orientation (x, y, z, w; Y up, -Z forward) at ns of our clock, its place (m) and speed (m/s); p and v may be null. */
int axrpuck_glasses_head(double q[4], uint64_t *ns, double p[3], double v[3]);
int axrpuck_glasses_place_at(uint64_t ns, float p[3]);  /* where visionOS was told that it is, at ns; 0 when that is not known (any more) */
uint32_t axrpuck_glasses_lag_us(void);
void axrpuck_glasses_lag(uint64_t ns);                 /* from the pose a picture was drawn for to its light: how far ahead the place is given */
int axrpuck_place_way(void);                           /* boot-arg place-way, what visionOS is told: 2 (or none) the eyes' place when the light comes, 1 the eyes' now, 0 the neck's */
int axrpuck_place_test(void);                          /* boot-arg place-test=1, 10 s each: 1 the header's place sways, 2 the eyes' place now, 3 as place-way says; 0 off */
void axrpuck_glasses_usb_start(void);         /* called once the USB host runs */
/* AxrpuckDpIn.cpp: the DisplayPort input of the data port. want: any thread. report: from the DSP thread, 1 when it will answer itself. */
void axrpuck_dpin_start(void);
int axrpuck_dpin_report(uint8_t dp, uint8_t orientation, uint8_t mux);
void axrpuck_altmode_dpin(uint32_t command, uint32_t port);
void axrpuck_altmode_dpin_offer(int on, unsigned source, unsigned last);
uint32_t axrpuck_altmode_dpin_port(void);
void axrpuck_altmode_dpin_look(void);                  /* reads the port's status and the port manager's log; may be called every 100 ms */
void axrpuck_port0_reset(void);               /* AxrpuckAltmode.c: a hard reset of the display port's connector, like a replug (ucsi=1) */
int axrpuck_dp_posing(void);                   /* AxrpuckDp.cpp: every frame carries a pose header */
/* AxrpuckDp.cpp: when the glasses' last refresh started, how long one is in 1/65536, and how long before the next one the compositor's
   deadline is, in mach_absolute_time's units; 0: not known */
int axrpuck_dp_refresh(uint64_t *start, uint64_t *length, uint64_t *early);
int axrpuck_dp_sleepy(void);                   /* AxrpuckDp.cpp: nobody has used anything for dp-sleep seconds (900; 0: never): the glasses may sleep */
void axrpuck_dp_asleep(void);                  /* AxrpuckDp.cpp: the glasses were just sent to sleep: they leave, and are only called back for the next use */
int axrpuck_dp_idle(void);                     /* AxrpuckDp.cpp: 1 the glasses are black, nobody has moved them for dp-idle seconds; 2 for five minutes, or there is no display */
int axrpuck_dp_wide(void);                     /* AxrpuckDp.cpp: visionOS draws 3840x1200, an eye in each half */
void axrpuck_dp_fov(const uint32_t fov[8]);     /* the same: the field of view these glasses have, for the pose headers (struct AxrpuckCalibration) */
void axrpuck_dp_wake(void);                   /* AxrpuckDp.cpp: somebody uses the device; keeps the glasses' picture on */
extern volatile int32_t axrpuck_usb3_phy;     /* AxrpuckDp.cpp: 1 port 0 has USB3 on two lanes, -1 it has none, 0 not decided */
extern volatile uint32_t axrpuck_dp_drops;   /* reports without HPD: the sink left, even if it is back by now */
/* One RPMh active vote by cmd-db name (AxrpuckAdsp.cpp): arc 0 = VRM {value mV, mode, enable}, arc 1 = ARC level >= value (vlvl). */
int axrpuck_rpmh_vote(const char *name, int arc, uint32_t value, uint32_t mode);
/* The same for one of the radio chip's rails: mode 0 sends no mode. A BCM's unit and width from the command database, no vote. */
int axrpuck_rpmh_rail(const char *name, uint32_t mv, uint32_t mode);
int axrpuck_cmd_db_bcm(const char *name, uint32_t *unit, uint32_t *width);
int axrpuck_rpmh_bcm_vote(const char *name, uint32_t kbps, uint32_t buswidth, uint32_t enable);
/* What the display (who 0), the CPUs (who 1) and the video processor (who 2) need of DDR (MC0) and the LLCC (SH0), in kBps; the largest is voted. */
int axrpuck_memory_vote(unsigned who, uint32_t ddr, uint32_t llcc);
/* The secure world's loader for another processor's signed image (thread context; the file must be there already). check parses the file and
 * calls nothing. load: init_image, mem_setup, the segments into the region, auth_and_reset; shutdown after a failure. 0 or an error. */
int axrpuck_pas_check(const char *path, uint64_t size);
int axrpuck_pas_load(const char *path, uint32_t pas, uint64_t base, uint64_t size);
void axrpuck_pas_shutdown(uint32_t pas);
/* Two calls of the video processor's driver (VIDEO_CODEC.md): which of its bus addresses are protected content, and its suspend state. */
int axrpuck_scm_video_memory(uint32_t start, uint32_t bytes, uint32_t nonpixel, uint32_t nonpixel_bytes);
int axrpuck_scm_video_state(int resume);
void axrpuck_video_start(void);                /* AxrpuckVideo.cpp: boot-arg vpu */
// AxrpuckLlcc.cpp: the GPU's system cache slices; its slice id, 0 for none.
uint32_t axrpuck_llcc_gpu(void);
/* AxrpuckDp.cpp: the DisplayPort output (boot-arg dp); started with the DSP. */
void axrpuck_dp_start(void);
/* Whether the video stream runs; the audio packets and clock recovery of the controller, switched on for a PCM stream (0, or -1 with
 * no stream); one line of those registers. Thread context. */
int axrpuck_dp_stream_up(void);
int axrpuck_dp_has_audio(void);  /* valid once the stream is up */
int axrpuck_dp_audio_on(unsigned channels);
void axrpuck_dp_audio_report(const char *when);
/* AxrpuckDpAudio.cpp: sound over that output through the DSP (boot-arg dpaud); its own thread. */
void axrpuck_dp_audio_start(void);
/* AxrpuckUsbHost.cpp: USB host on the DP-out port (boot-arg usbh); its own thread. */
void axrpuck_usb_host_start(void);
/* AxrpuckWcnPower.cpp: the WCN7850, Wi-Fi (boot-arg wifi) and Bluetooth (boot-arg bt); their own threads. */
void axrpuck_wireless_start(void);
/* Prints the altmode state when it changed since the last call (DSP thread). */
void axrpuck_altmode_report(void);
/* AxrpuckUsbRepeater.cpp: the data port's eUSB2 repeater for the USB debug gadget's link recovery. Thread context. */
void axrpuck_usb_repeater_prepare(void);
void axrpuck_usb_repeater_report(const char *when);
/* Prints the gadget's link-recovery lines and applies usb-lost-panic (DSP thread). */
void axrpuck_usb_link_service(void);
/* AxrpuckI2c.cpp: the shared I2C bus (GENI SE6: the DP redriver 0x1c, the fan controller 0x50). Thread context; each call takes the
 * bus for one transfer. Return 0 / bytes read, or negative. */
int axrpuck_i2c_init(void);
int axrpuck_i2c_read(uint8_t device, uint8_t reg, uint8_t *out, unsigned count);
int axrpuck_i2c_write(uint8_t device, uint8_t reg, uint8_t value);
/* The trackpad's bus (GENI SE5): 16-bit register addresses. As above; at most 58 data bytes a write. */
int axrpuck_touch_i2c_read(uint8_t device, uint16_t reg, uint8_t *out, unsigned count);
int axrpuck_touch_i2c_write(uint8_t device, uint16_t reg, const uint8_t *data, unsigned count);
/* AxrpuckTouch.cpp: the trackpad (boot-arg touch); its own thread. */
void axrpuck_touch_start(void);
/* AxrpuckButtons.cpp: home and the volume pair as the Digital Crown (boot-arg buttons); its own thread. inject: the buttons held from
 * the Mac (bits of AxrpuckButtonSteps.h). */
void axrpuck_buttons_start(void);
void axrpuck_buttons_inject(unsigned held);
/* AxrpuckThermal.cpp: TSENS readout and the fan (boot-arg thermal); its own thread. */
void axrpuck_thermal_start(void);

#ifdef __cplusplus
/* The puck's HID devices (AxrpuckTouchHid.cpp; published by AxrpuckTouch.cpp). Thread context. publish returns a started device or
 * null; submit takes one report (the report number first, 8 bytes readable). */
enum {AXRPUCK_HID_POINTER, AXRPUCK_HID_KEYS, AXRPUCK_HID_DIAL};
class IOService;
IOService *axrpuck_hid_publish(int kind);
int axrpuck_hid_submit(IOService *device, uint8_t *report);
int axrpuck_hid_scroll(IOService *device, int32_t vertical, int32_t horizontal, uint32_t phase);   // 16.16 points, AxrpuckTouchGesture.h
bool axrpuck_hid_surface(IOService *service, uint32_t width, uint32_t height);   // the pad's size in micrometers; false: no driver yet
}
#endif
#endif
