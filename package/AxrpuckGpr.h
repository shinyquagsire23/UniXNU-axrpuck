/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* The audio DSP's packet router (GPR) on the GLINK channel "adsp_apps": every packet starts with a 24-byte header (version and header
 * size in words, total size, destination and source domain, source and destination port, token, opcode) followed by the payload. Pure
 * codec, no I/O. From UniXNU-sheng's package/ShengGpr.[ch]; niobe's spf_core_dlkm and audio_prm_dlkm build the same header. */
#ifndef AXRPUCK_GPR_H
#define AXRPUCK_GPR_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

#define GPR_HEADER_BYTES 24u
#define GPR_VERSION 0u
#define GPR_DOMAIN_MODEM 1u
#define GPR_DOMAIN_ADSP 2u
#define GPR_DOMAIN_APPS 3u
#define GPR_PORT_APM 1u                       /* the APM module instance, and the port its client uses */
#define GPR_OP_BASIC_RESULT 0x02001005u      /* payload {opcode, status} */
#define GPR_OP_APM_GET_SPF_STATE 0x01001021u
#define GPR_OP_APM_SPF_STATE 0x02001007u     /* payload {status}: 1 ready */
#define GPR_MAX_PACKET 512u

typedef struct {
    uint32_t version, header_bytes, size;
    uint32_t dst_domain, src_domain, src_port, dst_port, token, opcode;
    const uint8_t *payload;
    uint32_t payload_bytes;
} GprPacket;

enum {GprOk = 0, GprShort = -1, GprBadVersion = -2, GprBadHeader = -3, GprBadSize = -4};

/* Writes header and payload into out; returns the packet size, or 0 when it does not fit. */
uint32_t gpr_encode(uint8_t *out, uint32_t capacity, const GprPacket *p, const void *payload, uint32_t payload_bytes);
/* Parses a received packet (length: the bytes received; the packet may be shorter). Returns GprOk or an error. */
int gpr_decode(const uint8_t *in, uint32_t length, GprPacket *p);
/* A basic result's {opcode, status}; returns 0 when the packet is one. */
int gpr_basic_result(const GprPacket *p, uint32_t *opcode, uint32_t *status);

#ifdef __cplusplus
}
#endif
#endif
