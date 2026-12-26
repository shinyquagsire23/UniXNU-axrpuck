// SPDX-License-Identifier: BSD-2-Clause-Patent
// A layer drawn by one eye at one place and orientation, as it looks from another. For a point `d` metres in front of the drawn eye (along
// its -Z), the place in the drawn picture is far + shift * far.z / (d + shift.w), all of them (u, v) * w; far alone for what is far away.
#ifndef AXRPUCK_MOVE_MATH_H
#define AXRPUCK_MOVE_MATH_H
#include <math.h>
#include <string.h>

typedef struct {float q[4], p[3];} axrpuck_view;        // head to world: orientation x, y, z, w (+Y up, -Z forward) and the place of the eyes' middle
// What AxrpuckMove.metal takes (the fields are explained there).
typedef struct {float at[3][4], shift[4], depth[4], guess[4];} axrpuck_layer;
typedef struct __attribute__((aligned(16))) {float background[4], how[4]; axrpuck_layer layer[5];} axrpuck_moves;
_Static_assert(sizeof(axrpuck_moves) == 512, "the shader's structure");

static inline void axrpuck_view_matrix(const float q[4], float m[3][3]) {   // rows
    const float x = q[0], y = q[1], z = q[2], w = q[3];
    const float r[3][3] = {
        {1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)},
        {2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)},
        {2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)},
    };
    memcpy(m, r, sizeof r);
}
static inline void axrpuck_matrix_product(const float a[3][3], const float b[3][3], float out[3][3]) {
    float m[3][3];
    for (int r = 0; r < 3; r++) for (int c = 0; c < 3; c++) m[r][c] = a[r][0] * b[0][c] + a[r][1] * b[1][c] + a[r][2] * b[2][c];
    memcpy(out, m, sizeof m);
}
// drawn, shown: the two views. side: where this eye sits to the right of the middle, in metres (negative: left). tangents: left, right,
// top, bottom, all positive, the same for both pictures. inverted: the texture's first row is the bottom one. Fills in at[..][0..2], shift.
// With `wanted` the new picture has those tangents instead.
static inline void axrpuck_layer_look(const axrpuck_view *drawn, const axrpuck_view *shown, float side, const float tangents[4], const float wanted[4],
                                      int inverted, axrpuck_layer *out) {
    const float l = tangents[0], r = tangents[1], t = tangents[2], b = tangents[3];
    float from[3][3], to[3][3], back[3][3], m[3][3], c[3];
    axrpuck_view_matrix(drawn->q, from);
    axrpuck_view_matrix(shown->q, to);
    for (int i = 0; i < 3; i++) for (int k = 0; k < 3; k++) back[i][k] = from[k][i];
    axrpuck_matrix_product(back, to, m);        // a direction in the new view to one in the drawn view
    // The new eye in the drawn eye's axes. A ray from there, c + k * v, meets the plane z = -d where k = -(d + c.z) / v.z, and the drawn eye
    // saw that point in the direction v + c / k = v - c * v.z / (d + c.z). seat's last row makes w = -v.z of it.
    for (int i = 0; i < 3; i++) {
        c[i] = side * m[i][0] - (i == 0 ? side : 0);
        for (int k = 0; k < 3; k++) c[i] += back[i][k] * (shown->p[k] - drawn->p[k]);
    }
    const float ray[3][3] = {{wanted[0] + wanted[1], 0, -wanted[0]}, {0, -(wanted[2] + wanted[3]), wanted[2]}, {0, 0, -1}};     // from (u, v, 1), v downwards
    float seat[3][3] = {{1 / (l + r), 0, -l / (l + r)}, {0, -1 / (t + b), -t / (t + b)}, {0, 0, -1}};
    if (inverted) for (int k = 0; k < 3; k++) seat[1][k] = seat[2][k] - seat[1][k];
    axrpuck_matrix_product(m, ray, m);
    axrpuck_matrix_product(seat, m, m);
    for (int i = 0; i < 3; i++) {
        for (int k = 0; k < 3; k++) out->at[i][k] = m[i][k];
        out->shift[i] = seat[i][0] * c[0] + seat[i][1] * c[1] + seat[i][2] * c[2];
    }
    out->shift[3] = c[2];
}
static inline void axrpuck_layer_move(const axrpuck_view *drawn, const axrpuck_view *shown, float side, const float tangents[4], int inverted,
                                      axrpuck_layer *out) {
    axrpuck_layer_look(drawn, shown, side, tangents, tangents, inverted, out);
}
// An eye's view in square pixels, for a picture of width x height: the display's are 7 % wider than high, and so were people in recordings.
// As wide as the eye sees; what is above and below that is cut off a recording (1080 of 1200 rows).
static inline void axrpuck_square_view(const float eye[4], float width, float height, float out[4]) {
    const float more = (eye[0] + eye[1]) * height / (width * (eye[2] + eye[3]));
    out[0] = eye[0]; out[1] = eye[1]; out[2] = eye[2] * more; out[3] = eye[3] * more;
}
// The view whose eye at `side` is at `seat` instead (right, up, back, in metres from the eyes' middle in the head's axes).
static inline axrpuck_view axrpuck_view_from(const axrpuck_view *shown, float side, const float seat[3]) {
    const float way[3] = {seat[0] - side, seat[1], seat[2]};
    float m[3][3];
    axrpuck_view out = *shown;
    axrpuck_view_matrix(shown->q, m);
    for (int i = 0; i < 3; i++) out.p[i] += m[i][0] * way[0] + m[i][1] * way[1] + m[i][2] * way[2];
    return out;
}
// The place in the drawn picture, as the shader finds it.
static inline void axrpuck_layer_seen(const axrpuck_layer *l, const float uv[2], float distance, float out[2]) {
    float h[3];
    for (int i = 0; i < 3; i++) h[i] = l->at[i][0] * uv[0] + l->at[i][1] * uv[1] + l->at[i][2];
    if (distance > 0) {
        const float k = h[2] / (distance + l->shift[3]);
        for (int i = 0; i < 3; i++) h[i] += l->shift[i] * k;
    }
    out[0] = h[0] / h[2];
    out[1] = h[1] / h[2];
}
#endif
