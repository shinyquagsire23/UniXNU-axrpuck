/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* The audio DSP's graph manager (APM) commands for playback over DisplayPort, as GPR packets: a device graph that owns the DisplayPort
 * sink module and a stream graph that owns the shared memory endpoint; the stream graph's open carries the connection into the device
 * graph. Derived from UniXNU-sheng's package/ShengAudioReach.[ch], with the DisplayPort sink in place of its I2S sink. All modules are
 * built into niobe's adsp.mbn (its static module table), so nothing is loaded into the DSP. Each packet stays within one GLINK intent
 * (GPR_MAX_PACKET). Pure encoding: no I/O, no waits. */
#ifndef AXRPUCK_AUDIOREACH_H
#define AXRPUCK_AUDIOREACH_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

#define AR_APM_IID 1u
#define AR_OP_GRAPH_OPEN 0x01001000u
#define AR_OP_GRAPH_PREPARE 0x01001001u
#define AR_OP_GRAPH_START 0x01001002u
#define AR_OP_GRAPH_STOP 0x01001003u
#define AR_OP_GRAPH_CLOSE 0x01001004u
#define AR_OP_SET_CFG 0x01001006u
#define AR_OP_MEM_MAP 0x0100100Cu
#define AR_OP_MEM_MAP_DONE 0x02001001u          /* payload {handle} */
#define AR_OP_WRITE 0x0400100Au                 /* DATA_CMD_WR_SH_MEM_EP_DATA_BUFFER_V2 */
#define AR_OP_WRITE_DONE 0x05001004u
#define AR_OP_READ 0x0400100Bu                  /* DATA_CMD_RD_SH_MEM_EP_DATA_BUFFER_V2 */
#define AR_OP_READ_DONE 0x05001005u

/* Module ids. The DisplayPort sink's is from the module table of niobe's adsp.mbn (not in Linux). */
#define AR_MOD_WR_SHMEM 0x07001000u
#define AR_MOD_RD_SHMEM 0x07001001u
#define AR_MOD_PCM_CNV 0x07001003u
#define AR_MOD_PCM_ENC 0x07001004u
#define AR_MOD_PCM_DEC 0x07001005u
#define AR_MOD_I2S_SOURCE 0x0700100Bu
#define AR_MOD_DISPLAY_PORT_SINK 0x07001069u
/* Subgraph and instance ids: ours to choose. */
#define AR_SG_PLAY 0x4001u
#define AR_SG_DP 0x4005u
#define AR_IID_PLAY_SHMEM 0x6001u
#define AR_IID_PLAY_DEC 0x6002u
#define AR_IID_PLAY_CNV 0x6003u
#define AR_IID_DP_SINK 0x6051u
/* The DisplayPort input's sound: the bridge's I2S -> converter -> encoder -> shared memory. */
#define AR_SG_I2S 0x4007u
#define AR_SG_CAPTURE 0x4008u
#define AR_IID_I2S_SOURCE 0x6071u
#define AR_IID_CAP_CNV 0x6081u
#define AR_IID_CAP_ENC 0x6082u
#define AR_IID_CAP_SHMEM 0x6083u
#define AR_LPAIF_VA 3u

typedef struct {
    uint32_t rate;           /* Hz */
    uint16_t bits;           /* 16 */
    uint16_t channels;       /* 2 */
} ArFormat;

/* Each builder writes one complete GPR packet into out (capacity bytes) and returns its size, or 0 when it does not fit.
 * port: the GPR port the answers come back to; token: echoed in the answer. */
uint32_t ar_open_dp_device(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token);
/* mst: the stream within the controller, dptx: the controller (both 0 for port 0). Must be sent before the graph starts. */
uint32_t ar_config_dp_device(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token, const ArFormat *f, uint32_t mst, uint32_t dptx);
uint32_t ar_open_playback_stream(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token);
uint32_t ar_config_playback_stream(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token, const ArFormat *f);
uint32_t ar_config_playback_shmem(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token, const ArFormat *f);
/* opcode: AR_OP_GRAPH_PREPARE, _START, _STOP or _CLOSE for the one subgraph sg. */
uint32_t ar_graph_command(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token, uint32_t opcode, uint32_t sg);
/* Maps one contiguous region (rounded up to 4 KiB) for the DSP; the answer is AR_OP_MEM_MAP_DONE with the handle. */
uint32_t ar_map(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token, uint64_t address, uint32_t bytes);
/* One buffer for the playback shared memory endpoint; the answer is AR_OP_WRITE_DONE with the same token. */
uint32_t ar_write(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token, uint64_t address, uint32_t handle, uint32_t bytes);
/* An I2S input: interface type (AR_LPAIF_*), its number from 0, the data line from 1, and own: 0 takes the word select from outside. */
uint32_t ar_open_i2s_device(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token);
uint32_t ar_config_i2s_device(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token, const ArFormat *f, uint32_t lpaif, uint32_t index, uint32_t line, uint32_t own);
uint32_t ar_open_capture_stream(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token);
uint32_t ar_config_capture_stream(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token, const ArFormat *f);
/* One empty buffer for the capture; the answer is AR_OP_READ_DONE with the same token. */
uint32_t ar_read(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token, uint64_t address, uint32_t handle, uint32_t bytes);

/* A hardware block vote with the DSP's power and resource manager (PRM); the answer is AR_OP_PRM_REQUEST_DONE / _RELEASE_DONE. */
#define AR_PRM_IID 2u
#define AR_OP_PRM_REQUEST 0x0100100Fu
#define AR_OP_PRM_RELEASE 0x01001010u
#define AR_OP_PRM_REQUEST_DONE 0x02001002u
#define AR_OP_PRM_RELEASE_DONE 0x02001003u
#define AR_HW_LPASS 1u
#define AR_HW_DCODEC 2u
/* The bit clock from outside of the VA interface's I2S. The number is this DSP's own (adsp.b33: interface type 3 at 0x33c1000 has clocks 0x108 and 0x109);
 * Linux's list for older chips calls something else so. */
#define AR_CLK_VA_I2S_OUTSIDE 0x109u
#define AR_CLK_VA_I2S_OWN 0x108u
/* An audio clock at hz, 0 gives it back; answers as for a vote. */
uint32_t ar_prm_clock(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token, uint32_t clock, uint32_t hz);
uint32_t ar_prm_vote(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token, uint32_t block, int enable);

/* Answers. The longest is that of ar_read: 80 bytes. One that was cut short does not parse. */
#define AR_ANSWER_BYTES 128u
typedef struct {
    uint32_t opcode, token, src_port;
    uint32_t result_opcode, status;  /* basic result: the command and its status (0 success); framework state: 1 ready; PRM: status */
    uint32_t handle;                 /* AR_OP_MEM_MAP_DONE */
    uint64_t address;                /* write and read done: the buffer */
    uint32_t bytes;                  /* read done: how much it holds */
} ArAnswer;
enum {ArUnknown = 0, ArBasicResult = 1, ArMapped = 2, ArWriteDone = 3, ArReadDone = 4, ArFrameworkState = 5, ArPrmDone = 6, ArBad = -1};
int ar_parse(const uint8_t *in, uint32_t length, ArAnswer *a);

#ifdef __cplusplus
}
#endif
#endif
