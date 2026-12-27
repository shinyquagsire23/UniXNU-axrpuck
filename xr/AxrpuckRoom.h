// SPDX-License-Identifier: BSD-2-Clause-Patent
// The room behind recorded pictures: what the colour camera on the glasses' bridge sees goes behind what visionOS drew, so that a screenshot
// shows both. The program that feeds the poses (userspace/glassesd/roomfeed.mm) decodes the camera's pictures while somebody records, and
// gives them to the kernel, from which wakeboardd's half of the library takes them (kern.axrpuck_room, AxrpuckRoomDraw.h): visionOS's kernel
// lets no program look up another's surface. What this page of the poses says is whether there will be any.
#ifndef AXRPUCK_ROOM_H
#define AXRPUCK_ROOM_H
#include "AxrpuckKnuckles.h"
#include "AxrpuckMoveMath.h"
#include "../package/AxrpuckCalibration.h"
#include "../package/AxrpuckCameraFrames.h"
#define AXRPUCK_ROOM_MAGIC 0x4d4f4f52u      // 'ROOM'
#define AXRPUCK_ROOM_WANTED "org.unixnu.puck.room"      // notify(3): its state is 1 while there is a recorder
enum {AXRPUCK_ROOM_AT = 3840, AXRPUCK_ROOM_SETTLED = 12};     // so many until the camera has found its exposure
// The colour camera of these glasses, from their calibration (axrpuck_room_camera_of).
typedef struct {
    float mount[3][3], middle[3];   // the head's axes in the camera's, and the eyes' middle there
    float seat[3];                  // the camera, from the eyes' middle in the head's axes (right, up, back): -mount' * middle
    float lens[4], bend[4];         // as in axrpuck_room_view
} axrpuck_room_camera;
typedef struct {
    uint32_t magic;
    _Atomic uint32_t offered;       // 1: there will be pictures when they are wanted
    axrpuck_room_camera camera;     // written before the first offer, then left alone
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

// What these glasses really have, worn (v530): 838 places of a room at 1 to 1.5 m and 118 on two hands at 0.38 m, each found by both tracking
// cameras and by this one, were 13 pixels further right and 11 further down than the factory says, near and far. The camera is turned by
// 0.67, -0.36 and -0.01 degrees and 2 mm to the left; that leaves 1.5 pixels (found again on 2026-12-27, with better tracking cameras). The tracked hands fit the tracking cameras' pictures, so it is
// this camera and not the hands. Measured on the pair with the built-in calibration alone, so only that pair gets it.
static inline bool axrpuck_room_measured(const struct AxrpuckLens *l) {
    static const struct AxrpuckCalibration known = AXRPUCK_CALIBRATION_DEFAULT;
    bool same = fabs(l->fx - known.color.fx) < 1e-3 && fabs(l->cx - known.color.cx) < 1e-3 && fabs(l->cy - known.color.cy) < 1e-3;
    for (int i = 0; i < 4; i++) same = same && fabs(l->q[i] - known.color.q[i]) < 1e-6;
    return same;
}
static inline void axrpuck_room_camera_of(const struct AxrpuckCalibration *glasses, axrpuck_room_camera *out) {
    static const float turn[3][3] = {{0.9999805f, -0.0002726f, 0.0062410f}, {0.0001993f, 0.9999309f, 0.0117573f}, {-0.0062438f, -0.0117559f, 0.9999114f}};
    static const float shift[3] = {-0.002256f, -0.000109f, -0.001054f};
    const struct AxrpuckLens *const l = &glasses->color;
    const double *const m = glasses->mount;
    const float camera[4] = {(float)l->q[0], (float)l->q[1], (float)l->q[2], (float)l->q[3]}, head[4] = {(float)-m[0], (float)-m[1], (float)-m[2], (float)m[3]};
    float to[3][3], from[3][3], back[3][3], middle[3];
    axrpuck_view_matrix(head, from);
    axrpuck_view_matrix(camera, to);
    for (int i = 0; i < 3; i++) for (int k = 0; k < 3; k++) back[i][k] = to[k][i];
    axrpuck_matrix_product(back, from, out->mount);
    for (int i = 0; i < 3; i++) {
        middle[i] = 0;
        for (int k = 0; k < 3; k++) middle[i] += back[i][k] * (float)(glasses->arm[k] - l->p[k]);
    }
    if (axrpuck_room_measured(l)) {
        axrpuck_matrix_product(turn, out->mount, out->mount);
        for (int i = 0; i < 3; i++) middle[i] -= shift[i];
        const float was[3] = {middle[0], middle[1], middle[2]};
        for (int i = 0; i < 3; i++) middle[i] = turn[i][0] * was[0] + turn[i][1] * was[1] + turn[i][2] * was[2];
    }
    for (int i = 0; i < 3; i++) {
        out->middle[i] = middle[i];
        out->seat[i] = -(out->mount[0][i] * middle[0] + out->mount[1][i] * middle[1] + out->mount[2][i] * middle[2]);
    }
    out->lens[0] = (float)(l->fx / AXRPUCK_ROOM_WIDE);
    out->lens[1] = (float)(l->fy / (AXRPUCK_ROOM_HIGH + 1));
    out->lens[2] = (float)((l->cx - AXRPUCK_ROOM_LEFT) / AXRPUCK_ROOM_WIDE);
    out->lens[3] = (float)((l->cy - AXRPUCK_ROOM_TOP + 1) / (AXRPUCK_ROOM_HIGH + 1));
    for (int i = 0; i < 4; i++) out->bend[i] = (float)l->k[i];
}
// A hand at 0.36 m is 150 pixels off for the right eye, so what visionOS drew is drawn again as seen from the camera's seat (vp_move_again).
// shown, taken: the head's orientations (as in axrpuck_view). side, tangents: as for axrpuck_layer_move. The room is taken for a wall
// `distance` metres away; INFINITY for a picture drawn from the camera's own place, which is right at every distance.
static inline void axrpuck_room_look(const axrpuck_room_camera *camera, const float shown[4], const float taken[4], float side, const float tangents[4], float distance, axrpuck_room_view *out) {
    const float l = tangents[0], r = tangents[1], t = tangents[2], b = tangents[3];
    float to[3][3], from[3][3], back[3][3], m[3][3];
    axrpuck_view_matrix(shown, to);
    axrpuck_view_matrix(taken, from);
    for (int i = 0; i < 3; i++) for (int k = 0; k < 3; k++) back[i][k] = from[k][i];
    axrpuck_matrix_product(back, to, m);
    axrpuck_matrix_product(camera->mount, m, m);
    const float ray[3][3] = {{l + r, 0, -l}, {0, -(t + b), t}, {0, 0, -1}};
    float at[3][3];
    axrpuck_matrix_product(m, ray, at);
    for (int i = 0; i < 3; i++) {
        for (int k = 0; k < 3; k++) out->at[i][k] = at[i][k];
        out->at[i][2] += (m[i][0] * side + camera->middle[i]) / distance;
        out->at[i][3] = 0;
    }
    memcpy(out->lens, camera->lens, sizeof out->lens);
    memcpy(out->bend, camera->bend, sizeof out->bend);
    memset(out->more, 0, sizeof out->more);         // the lens's offset is in its centre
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
