/* SPDX-License-Identifier: BSD-2-Clause-Patent */
#include "AxrpuckDpAudioRegs.h"

static uint32_t twice(uint32_t v) {return ((v << 1) ^ ((v & 8) ? 0x13u : 0)) & 0xfu;}   /* in GF(16), x^4 + x + 1 */

uint8_t dpa_parity(uint8_t header)
{
    /* Remainder of the two nibbles, low one first, by (x + 1)(x + 2) = x^2 + 3x + 2. */
    uint32_t high = 0, low = 0;
    for (unsigned i = 0; i < 2; ++i) {
        const uint32_t in = ((header >> (4 * i)) & 0xfu) ^ high;
        high = low ^ in ^ twice(in);
        low = twice(in);
    }
    return (uint8_t)(high | low << 4);
}

/* One header byte and its parity in the low (half 0) or high half of a header register; the other half stays. */
static void header(const DpaIo *io, uint32_t offset, unsigned half, uint8_t value)
{
    const unsigned shift = 16 * half;
    const uint32_t field = (uint32_t)value | (uint32_t)dpa_parity(value) << 8;
    io->write(io->context, offset, (io->read(io->context, offset) & ~(0xffffu << shift)) | field << shift);
}

int dpa_setup(const DpaIo *io, unsigned channels, unsigned link_rate)
{
    uint32_t select;
    switch (link_rate) {
    case 0x06: select = 0; break;
    case 0x0a: select = 1; break;
    case 0x14: select = 2; break;
    case 0x1e: select = 3; break;
    default: return -1;
    }
    if (channels < 1 || channels > 8) return -1;
    io->write(io->context, DPA_SDP_CFG, io->read(io->context, DPA_SDP_CFG) | 0x100066u);
    io->write(io->context, DPA_SDP_CFG2, io->read(io->context, DPA_SDP_CFG2) & ~3u);
    /* Each packet's header bytes 1, 2 and 3; byte 0, the packet id, is the hardware's. */
    header(io, 0x240, 1, 0x02);                        /* audio stream */
    header(io, 0x244, 0, 0x00);
    header(io, 0x244, 1, (uint8_t)(channels - 1));
    header(io, 0x230, 1, 0x01);                        /* audio time stamp: Maud, Naud */
    header(io, 0x234, 0, 0x17);
    header(io, 0x234, 1, 0x44);
    header(io, 0x2a8, 1, 0x84);                        /* audio InfoFrame */
    header(io, 0x2ac, 0, 0x1b);
    header(io, 0x2ac, 1, 0x44);
    header(io, 0x278, 1, 0x05);                        /* copy management */
    header(io, 0x27c, 0, 0x0f);
    header(io, 0x290, 1, 0x06);                        /* ISRC */
    header(io, 0x294, 0, 0x0f);
    io->write(io->context, DPA_ACR_CTRL, 0x80004100u | select << 4);
    return 0;
}

void dpa_enable(const DpaIo *io, int on)
{
    const uint32_t value = io->read(io->context, DPA_AUDIO_CFG);
    io->write(io->context, DPA_AUDIO_CFG, on ? value | 1u : value & ~1u);
}
