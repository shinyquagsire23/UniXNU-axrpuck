/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* The audio side of niobe's DisplayPort controller: secondary data packet headers, the Maud/Naud generator and the enable bit, in the
 * controller's LINK block (0xaf55000). Values and order were read from the vendor msm_drm.ko (dp_audio_info_setup and its catalog
 * calls) and match Android's live registers (DP_AUDIO.md). No waits; the caller owns the block's clocks and calls this only while the
 * video stream runs. */
#ifndef AXRPUCK_DP_AUDIO_REGS_H
#define AXRPUCK_DP_AUDIO_REGS_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

enum {
    DPA_AUDIO_CFG = 0x200,       /* bit 0: send audio */
    DPA_AUDIO_STATUS = 0x204,
    DPA_ACR_CTRL = 0x210,
    DPA_SDP_CFG = 0x228,
    DPA_SDP_CFG2 = 0x22c,
};

typedef struct {
    uint32_t (*read)(void *context, uint32_t offset);
    void (*write)(void *context, uint32_t offset, uint32_t value);
    void *context;
} DpaIo;

/* The parity byte of one packet header byte (DisplayPort's RS(15,13) code over GF(16), shortened to two nibbles). */
uint8_t dpa_parity(uint8_t header);
/* Headers and clock recovery for a PCM stream; link_rate is the DPCD code (0x06, 0x0a, 0x14, 0x1e). Returns 0, or -1 for a rate or
 * channel count it does not know, with nothing written. Audio stays off. */
int dpa_setup(const DpaIo *io, unsigned channels, unsigned link_rate);
void dpa_enable(const DpaIo *io, int on);

#ifdef __cplusplus
}
#endif
#endif
