// SPDX-License-Identifier: BSD-2-Clause-Patent
// The room behind recorded pictures: what the colour camera on the glasses' bridge sees goes behind what visionOS drew, so that a screenshot
// shows both. The program that feeds the poses (tools/puck_glassesd/roomfeed.mm) decodes the camera's pictures while somebody records, and
// gives them to the kernel, from which wakeboardd's half of the library takes them (kern.axrpuck_room, AxrpuckRoomDraw.h): visionOS's kernel
// lets no program look up another's surface. What this page of the poses says is whether there will be any.
#ifndef AXRPUCK_ROOM_H
#define AXRPUCK_ROOM_H
#include "AxrpuckKnuckles.h"
#include "AxrpuckMoveMath.h"
#include "../package/AxrpuckCameraFrames.h"
#define AXRPUCK_ROOM_MAGIC 0x4d4f4f52u      // 'ROOM'
#define AXRPUCK_ROOM_WANTED "org.unixnu.puck.room"      // notify(3): its state is 1 while there is a recorder
enum {AXRPUCK_ROOM_AT = 3840, AXRPUCK_ROOM_SETTLED = 12};     // so many until the camera has found its exposure
typedef struct {
    uint32_t magic;
    _Atomic uint32_t offered;       // 1: there will be pictures when they are wanted
} axrpuck_room_t;
_Static_assert(AXRPUCK_KNUCKLES_AT + sizeof(axrpuck_knuckles_t) <= AXRPUCK_ROOM_AT && AXRPUCK_ROOM_AT + sizeof(axrpuck_room_t) <= 4096, "the page of the poses");

// What AxrpuckMove.metal's room_fragment takes.
typedef struct __attribute__((aligned(16))) {
    float at[3][4];     // rows: this picture's (u, v, 1) to a direction in the camera's axes (+X right, +Y down, +Z forward)
    float lens[4];      // focal lengths and centre, as shares of the part of the camera's picture there is, its first row included
    float bend[4];      // Kannala-Brandt: k1 to k4
    float more[4];      // xy: the lens's offset; z: 1 when the pictures hold sRGB's values rather than light
} axrpuck_room_view;
_Static_assert(sizeof(axrpuck_room_view) == 96, "the shader's structure");

// Where the camera is, from the eyes' middle in the head's axes (right, up, back): -mount' * middle of axrpuck_room_look. A hand at 0.36 m
// is 150 pixels off for the right eye, so what visionOS drew is drawn again as seen from here (vp_move_again).
static const float axrpuck_room_seat[3] = {-0.00336f, 0.01472f, -0.03176f};
// shown, taken: the head's orientations (as in axrpuck_view). side, tangents: as for axrpuck_layer_move. The room is taken for a wall
// `distance` metres away; INFINITY for a picture drawn from the camera's own place, which is right at every distance.
static inline void axrpuck_room_look(const float shown[4], const float taken[4], float side, const float tangents[4], float distance, axrpuck_room_view *out) {
    // From the glasses' factory calibration (FRAMES_TLS_GRPC_AND_INTRINSICS.md, sections 4 and 5; its quaternions are JPL's): the head's axes
    // in the camera's, and the eyes' middle there, by the IMU's THIRD_EYE. Then what these glasses really have, worn: 838 places of a room at
    // 1 to 1.5 m and 118 on two hands at 0.38 m, each found by both tracking cameras and by this one, were 13 pixels further right and 11
    // further down than the factory says, near and far. The camera is turned by 0.62, -0.39 and -0.04 degrees and 2 mm to the left; that
    // leaves 1.5 pixels. The tracked hands fit the tracking cameras' pictures, so it is this camera and not the hands.
    static const float mount[3][3] = {{0.999230f, 0.036753f, -0.013703f}, {0.036582f, -0.999252f, -0.012550f}, {-0.014154f, 0.012039f, -0.999827f}};
    static const float middle[3] = {0.002380f, 0.014436f, -0.031978f};
    static const float lens[4] = {951.069127f / AXRPUCK_ROOM_WIDE, 951.499815f / (AXRPUCK_ROOM_HIGH + 1),
        (1000.059160f - AXRPUCK_ROOM_LEFT) / AXRPUCK_ROOM_WIDE, (758.795202f - AXRPUCK_ROOM_TOP + 1) / (AXRPUCK_ROOM_HIGH + 1)};
    static const float bend[4] = {0.35959877f, -0.32440686f, 1.16763906f, -0.82427505f}, offset[4] = {-0.00509575f, -0.00169641f, 0, 0};
    const float l = tangents[0], r = tangents[1], t = tangents[2], b = tangents[3];
    float to[3][3], from[3][3], back[3][3], m[3][3];
    axrpuck_view_matrix(shown, to);
    axrpuck_view_matrix(taken, from);
    for (int i = 0; i < 3; i++) for (int k = 0; k < 3; k++) back[i][k] = from[k][i];
    axrpuck_matrix_product(back, to, m);
    axrpuck_matrix_product(mount, m, m);
    const float ray[3][3] = {{l + r, 0, -l}, {0, -(t + b), t}, {0, 0, -1}};
    float at[3][3];
    axrpuck_matrix_product(m, ray, at);
    for (int i = 0; i < 3; i++) {
        for (int k = 0; k < 3; k++) out->at[i][k] = at[i][k];
        out->at[i][2] += (m[i][0] * side + middle[i]) / distance;
        out->at[i][3] = 0;
    }
    memcpy(out->lens, lens, sizeof lens);
    memcpy(out->bend, bend, sizeof bend);
    memcpy(out->more, offset, sizeof offset);
}
// The place in the camera's picture, as the shader finds it; false: outside of it.
static inline bool axrpuck_room_seen(const axrpuck_room_view *v, const float uv[2], float out[2]) {
    float p[3];
    for (int i = 0; i < 3; i++) p[i] = v->at[i][0] * uv[0] + v->at[i][1] * uv[1] + v->at[i][2];
    const float flat = hypotf(p[0], p[1]), a = atan2f(flat, p[2]), s = a * a;
    const float bent = a * (1 + s * (v->bend[0] + s * (v->bend[1] + s * (v->bend[2] + s * v->bend[3])))), scale = flat > 1e-6f ? bent / flat : 1;
    out[0] = v->lens[0] * (p[0] * scale + v->more[0]) + v->lens[2];
    out[1] = v->lens[1] * (p[1] * scale + v->more[1]) + v->lens[3];
    return a < 0.9f && out[0] >= 0 && out[0] <= 1 && out[1] >= 1.5f / (AXRPUCK_ROOM_HIGH + 1) && out[1] <= 1;
}
#endif
