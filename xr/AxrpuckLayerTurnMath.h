// SPDX-License-Identifier: BSD-2-Clause-Patent
// A layer drawn for one head orientation as it looks from another: a rotation only, so exact for anything far away.
#ifndef AXRPUCK_LAYER_TURN_MATH_H
#define AXRPUCK_LAYER_TURN_MATH_H
#include <math.h>
#include <string.h>

// What wakeboardd's intermission_renderer_vertex_shader takes: buffer 0 four of these, buffer 1 the parameters, buffer 2 a zero byte. It
// puts out matrix * (x, y - 0.09, -1, 1) and the texture coordinate as it is with one row and one column.
typedef struct {float position[2], uv[2];} axrpuck_turn_vertex;
typedef struct __attribute__((aligned(16))) {float matrix[16]; unsigned char frame, rows, columns, unused[13];} axrpuck_turn_params;
_Static_assert(sizeof(axrpuck_turn_vertex) == 16 && sizeof(axrpuck_turn_params) == 80, "the shader's structures");

// Degrees between two orientations, from the turn's sine: acosf of the scalar part gives 0.04 for equal ones.
static inline float axrpuck_turn_angle(const float a[4], const float b[4]) {
    float back[4], q[4];
    vphone_openxr_quat_conj(a, back);
    vphone_openxr_quat_mul(back, b, q);
    return 2.0f * atan2f(sqrtf(q[0] * q[0] + q[1] * q[1] + q[2] * q[2]), fabsf(q[3])) * 57.29578f;
}

// tangents: left, right, top, bottom, all positive. from, to: head-to-world quaternions x, y, z, w (+Y up, -Z forward).
// inverted: the texture's first row is the bottom one.
static inline void axrpuck_layer_turn(const float from[4], const float to[4], const float tangents[4], int inverted,
                                      axrpuck_turn_vertex v[4], axrpuck_turn_params *p) {
    const float l = tangents[0], r = tangents[1], t = tangents[2], b = tangents[3];
    for (int i = 0; i < 4; i++) {  // a triangle strip
        const int right = i & 1, low = i >> 1;
        v[i].position[0] = right ? r : -l;
        v[i].position[1] = (low ? -b : t) + 0.09f;
        v[i].uv[0] = (float)right;
        v[i].uv[1] = (float)(low ^ (inverted ? 1 : 0));
    }
    float back[4], q[4];
    vphone_openxr_quat_conj(to, back);
    vphone_openxr_quat_mul(back, from, q);
    const float x = q[0], y = q[1], z = q[2], w = q[3];
    const float turn[3][3] = {  // columns
        {1 - 2 * (y * y + z * z), 2 * (x * y + z * w), 2 * (x * z - y * w)},
        {2 * (x * y - z * w), 1 - 2 * (x * x + z * z), 2 * (y * z + x * w)},
        {2 * (x * z + y * w), 2 * (y * z - x * w), 1 - 2 * (x * x + y * y)},
    };
    memset(p, 0, sizeof *p);
    for (int c = 0; c < 3; c++) {
        p->matrix[4 * c + 0] = (2 * turn[c][0] + (r - l) * turn[c][2]) / (r + l);
        p->matrix[4 * c + 1] = (2 * turn[c][1] + (t - b) * turn[c][2]) / (t + b);
        p->matrix[4 * c + 3] = -turn[c][2];
    }
    p->rows = p->columns = 1;
}
#endif
