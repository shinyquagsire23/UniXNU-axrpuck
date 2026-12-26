// SPDX-License-Identifier: BSD-2-Clause-Patent
// The composite of wakeboardd's layers for one eye (AxrpuckMove.h), as its composite_N_layers_frag_func blends them, but every layer is
// looked up where it was drawn (AxrpuckMoveMath.h): for a layer with depth, each pixel by its own distance. After a change: xr/make-move-lib.sh.
#include <metal_stdlib>
using namespace metal;

struct Layer {
    float4 at[3];   // rows: this picture's (u, v, 1) to the layer's (u, v) * w for what is far away. In their w: the layer's opacity, 1 when
                    // nothing is to be seen beyond its edge, the first row of its depth picture (-1: none)
    float4 shift;   // what is added for something at a distance d in front of the drawn eye: xyz * w' / (d + shift.w), w' the far one's w
    float4 depth;   // distance = (y - value * w) / (value * z - x), from the projection it was drawn with; 0 is nothing drawn
    float4 guess;   // xy: distances to try where that says nothing; 0: far away. zw: the depth picture's size
};
struct Moves {
    float4 background;
    float4 how;     // x: 1 shows the distances instead (a test)
    Layer layer[5];
};
struct Corner {
    float4 position [[position]];
    float2 uv;
};

vertex Corner move_vertex(uint i [[vertex_id]]) {   // one triangle over everything
    const float2 uv = float2((i << 1) & 2, i & 2);
    return {float4(uv * float2(2, -2) + float2(-1, 1), 0, 1), uv};
}

static float2 seen(float3 far, float4 shift, float distance) {
    const float3 h = distance > 0 ? far + shift.xyz * (far.z / max(distance + shift.w, 0.05f)) : far;
    return h.xy / h.z;
}
static float distance_at(texture2d<float> depth, constant Layer &l, float2 uv) {
    if (any(uv < 0 || uv >= 1)) return 0;
    const float v = depth.read(uint2(uv * l.guess.zw + float2(0, l.at[2].w))).x;
    return v > 0 ? (l.depth.y - v * l.depth.w) / (v * l.depth.z - l.depth.x) : 0;
}
static float4 over(float4 below, constant Layer &l, texture2d_array<float> layer, texture2d<float> depth, float2 uv, float show) {
    constexpr sampler smooth(filter::linear, address::clamp_to_edge);
    const float3 p = float3(uv, 1);
    const float3 far = float3(dot(l.at[0].xyz, p), dot(l.at[1].xyz, p), dot(l.at[2].xyz, p));
    float2 from = seen(far, l.shift, l.guess.x);
    float d = l.guess.x;
    if (l.at[2].w >= 0) {
        // A pixel shows what is at distance d when the drawn picture has just that where such a thing comes from. Near things first.
        d = distance_at(depth, l, from);
        if (d <= 0 && l.guess.y > 0) d = distance_at(depth, l, from = seen(far, l.shift, l.guess.y));
        if (d > 0) {
            const float2 first = from;
            from = seen(far, l.shift, d);
            const float next = distance_at(depth, l, from);
            if (next > 0 && abs(next - d) > 0.05f * d) {
                const float2 second = from;
                from = seen(far, l.shift, next);
                const float last = distance_at(depth, l, from);
                // Neither: this was behind something. What is farther away fills the gap, from close by.
                if (abs(last - next) > 0.05f * next && max(d, next) > last) from = d > next ? first : second;
                d = max(d, next);
            }
        }
    }
    const bool inside = far.z > 0 && (l.at[1].w == 0 || all(from >= 0 && from <= 1));
    const float4 c = layer.sample(smooth, from, 0, level(0)) * (inside ? l.at[0].w : 0.0f);
    if (show > 0) return d > 0 ? float4(float3(d / 5.1f), 1) : below;
    return below * (1 - c.a) + c;
}

#define MOVE(n) \
fragment float4 move_##n(Corner in [[stage_in]], constant Moves &m [[buffer(0)]], array<texture2d_array<float>, n> layer [[texture(0)]], \
                         array<texture2d<float>, n> depth [[texture(5)]]) { \
    float4 c = m.background; \
    for (int i = 0; i < n; ++i) c = over(c, m.layer[i], layer[i], depth[i], in.uv, m.how.x); \
    return c; \
}
MOVE(1) MOVE(2) MOVE(3) MOVE(4) MOVE(5)

// AxrpuckDepth.h: a depth picture with a quarter of the rows and columns, one eye's rows below the other's. Of each place and those around
// it the nearest: the soft edge of a window has colour but no depth, and would be left behind where the window was drawn.
kernel void depth_small(depth2d_array<float> from [[texture(0)]], texture2d<float, access::write> to [[texture(1)]],
                        constant uint &rows [[buffer(0)]], uint3 at [[thread_position_in_grid]]) {
    const int2 last = int2(from.get_width(), from.get_height()) - 1;
    float nearest = 0;
    for (int y = -1; y <= 1; ++y)
        for (int x = -1; x <= 1; ++x) nearest = max(nearest, from.read(uint2(clamp(int2(at.xy * 4 + 2) + int2(x, y) * 4, int2(0), last)), at.z));
    to.write(float4(nearest), uint2(at.x, at.y + at.z * rows));
}

// AxrpuckRoomDraw.h: one eye of the finished picture with the room behind it. The camera's lens as in axrpuck_room_seen.
struct RoomView {float4 at[3]; float4 lens, bend, more;};
static float3 light_of(float3 c) {return select(pow((c + 0.055f) / 1.055f, 2.4f), c / 12.92f, c <= 0.04045f);}
static float3 code_of(float3 c) {return select(1.055f * pow(max(c, 0.0f), 1 / 2.4f) - 0.055f, c * 12.92f, c <= 0.0031308f);}
fragment float4 room_fragment(Corner in [[stage_in]], constant RoomView &v [[buffer(0)]], constant uint &left [[buffer(1)]],
                              texture2d<float> drawn [[texture(0)]], texture2d<float> room [[texture(1)]]) {
    constexpr sampler smooth(filter::linear, address::clamp_to_edge);
    const float4 c = drawn.read(uint2(in.position.xy) + uint2(left, 0));
    const float3 uv = float3(in.uv, 1), p = float3(dot(v.at[0].xyz, uv), dot(v.at[1].xyz, uv), dot(v.at[2].xyz, uv));
    const float flat = length(p.xy), a = atan2(flat, p.z), s = a * a;
    const float bent = a * (1 + s * (v.bend.x + s * (v.bend.y + s * (v.bend.z + s * v.bend.w))));
    const float2 from = v.lens.xy * (p.xy * (flat > 1e-6f ? bent / flat : 1.0f) + v.more.xy) + v.lens.zw;
    const bool inside = a < 0.9f && all(from >= float2(0, 1.5f / room.get_height()) && from <= 1);     // the first row is no picture
    const float3 behind = inside ? room.sample(smooth, from, level(0)).rgb : float3(0);      // light: the texture is an sRGB one
    const float left_over = 1 - saturate(c.a);
    if (v.more.z > 0) return float4(code_of(light_of(saturate(c.rgb)) + behind * left_over), 1);
    return float4(c.rgb + behind * left_over, 1);
}
