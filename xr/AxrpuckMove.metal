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
    float4 how;     // x: 1 shows the distances instead (a test); y: how many layers, for the hands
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
// Where in the drawn picture what this pixel shows is, and its distance there; 0: unknown.
static float looked_up(constant Layer &l, texture2d<float> depth, float3 far, thread float2 &from) {
    from = seen(far, l.shift, l.guess.x);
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
    return d;
}
static float4 over(float4 below, constant Layer &l, texture2d_array<float> layer, texture2d<float> depth, float2 uv, float show) {
    constexpr sampler smooth(filter::linear, address::clamp_to_edge);
    const float3 p = float3(uv, 1);
    const float3 far = float3(dot(l.at[0].xyz, p), dot(l.at[1].xyz, p), dot(l.at[2].xyz, p));
    float2 from;
    const float d = looked_up(l, depth, far, from);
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

// AxrpuckHands.h: a hand over all that, but behind what is nearer. First its own shape, which is black, then sticks and balls on it.
// It is device memory for the puck's sake: as `constant` it went into the shader's constants, and groups of 8 x 8 pixels now and then got a wrong
// value from there (small red squares, v558).
struct Cell {uint bones, sticks, balls, part;};
struct Hand {float4 rect, view, how, ball, joint[26]; uint pair[52]; Cell cell[12 * 8];};
struct Part {
    float4 position [[position]];
    float2 uv;
    uint bones [[flat]], sticks [[flat]], balls [[flat]];
};
vertex Part hands_vertex(uint i [[vertex_id]], uint n [[instance_id]], const device Hand &h [[buffer(0)]]) {    // a strip of two triangles for each cell
    const device Cell &cell = h.cell[n];
    const float2 uv = mix(h.rect.xy, h.rect.zw, float2(cell.part % 12 + (i & 1), cell.part / 12 + (i >> 1)) / float2(12, 8));
    return {float4(uv * float2(2, -2) + float2(-1, 1), 0, 1), uv, cell.bones, cell.sticks, cell.balls};
}
struct Hits {float4 first, second; float near, next;};  // the two nearest things here: light and how much of the pixel, and their distances
static void hit(thread Hits &h, float at, float covers, float3 colour, float3 normal) {
    const float light = 0.25f + 0.75f * saturate(dot(normal, float3(0.18f, 0.55f, 0.815f)));       // from above, behind the wearer
    const float4 c = float4(colour * light, 1) * covers;
    if (at < h.near) h.second = h.first, h.next = h.near, h.first = c, h.near = at;
    else if (at < h.next) h.second = c, h.next = at;
}
fragment float4 hands_fragment(Part in [[stage_in]], constant Moves &m [[buffer(0)]], const device Hand &h [[buffer(1)]],
                               array<texture2d<float>, 5> depth [[texture(5)]]) {
    const float3 ray = normalize(float3(h.view.x + in.uv.x * h.view.z, h.view.y - in.uv.y * h.view.w, -1));
    float shape = 0, nearest = 1e6f;
    for (uint left = in.bones; left; left &= left - 1) {
        const uint pair = h.pair[ctz(left)];
        const float4 one = h.joint[pair & 255], two = h.joint[pair >> 8];
        // The two places closest to each other, on the bone's axis and on the ray.
        const float3 a = one.xyz, along = two.xyz - a;
        const float b = dot(ray, along), c = max(dot(along, along), 1e-8f), d = dot(ray, a), e = dot(along, a);
        const float u = saturate((b * d - e) / max(c - b * b, 1e-3f * c));
        const float3 axis = a + u * along;
        const float s = dot(ray, axis), size = mix(one.w, two.w, u), beside = length(ray * s - axis);
        const float inside = saturate(0.5f + (size - beside) / (h.how.y * s));
        if (inside <= 0) continue;
        shape = max(shape, inside);
        nearest = min(nearest, s - sqrt(max(size * size - beside * beside, 0.0f)));
    }
    Hits hits = {float4(0), float4(0), 1e6f, 1e6f};
    for (uint left = in.sticks; left; left &= left - 1) {       // their ends are inside of balls
        const uint pair = h.pair[28 + ctz(left)];
        const float3 a = h.joint[pair & 255].xyz, way = h.joint[pair >> 8].xyz - a;
        const float along = length(way), size = h.how.z;
        const float3 axis = way / max(along, 1e-5f), r = ray - axis * dot(ray, axis), o = axis * dot(a, axis) - a;
        const float rr = max(dot(r, r), 1e-6f), ro = dot(r, o), beside = sqrt(max(dot(o, o) - ro * ro / rr, 0.0f));
        const float s = (-ro - sqrt(max(size * size - beside * beside, 0.0f) * rr)) / rr, place = dot(ray * s - a, axis);
        const float inside = saturate(0.5f + (size - beside) / (h.how.y * max(s, 0.01f)));
        if (inside > 0 && s > 0 && place > 0 && place < along) hit(hits, s, inside, float3(0.10f, 0.11f, 0.13f), (o + r * s) / size);
    }
    for (uint left = in.balls; left; left &= left - 1) {
        const uint j = ctz(left);
        const float3 centre = h.joint[j].xyz;
        const float size = j ? h.how.w : h.ball.w, s = dot(ray, centre), beside = length(ray * s - centre), inside = saturate(0.5f + (size - beside) / (h.how.y * s));
        const float at = s - sqrt(max(size * size - beside * beside, 0.0f));
        if (inside > 0) hit(hits, at, inside, h.ball.rgb, (ray * at - centre) / size);
    }
    float4 drawn = hits.first + hits.second * (1 - hits.first.a);
    if (shape <= 0 && drawn.a <= 0) discard_fragment();
    const float2 ahead = float2(nearest, hits.near) * -ray.z;
    for (int n = 0; n < int(m.how.y); ++n) {
        constant Layer &l = m.layer[n];
        const float3 p = float3(in.uv, 1);
        const float3 far = float3(dot(l.at[0].xyz, p), dot(l.at[1].xyz, p), dot(l.at[2].xyz, p));
        float2 from;
        const float d = l.at[2].w >= 0 && far.z > 0 ? looked_up(l, depth[n], far, from) : 0;
        if (d <= 0) continue;
        const float2 seen = 1 - l.at[0].w * smoothstep(0.015f, 0.03f, ahead - d);      // a finger goes a little into what it presses
        shape *= seen.x;
        drawn *= seen.y;
    }
    return (drawn + float4(0, 0, 0, shape) * (1 - drawn.a)) * h.how.x;      // light: the picture is an sRGB one
}

// AxrpuckRoomDraw.h: one layer as seen from the camera, 5 cm from the eye that drew it. A hand's joints are 150 pixels elsewhere then, too far
// for the tries above, so each pixel's line of sight is followed from `how.x` metres away to the farthest until it meets something.
// The depth picture then holds two more for each eye (AxrpuckDepth.h): beside the small ones one of half the size, and below them the
// nearest of every 16 x 16 of the small one's and those around. Those say from where on to look. at[2].w is 0 for the first of the eyes.
static float distance_of(constant Layer &l, float v) {return v > 0 ? (l.depth.y - v * l.depth.w) / (v * l.depth.z - l.depth.x) : 0;}
static float distance_fine(texture2d<float> depth, constant Layer &l, float2 uv) {
    const float around = distance_at(depth, l, uv);     // the nearest within a few pixels
    if (around <= 0) return 0;
    const float v = depth.read(uint2(uv * l.guess.zw * 2 + float2(l.guess.z, l.at[2].w * 2))).x;
    return v > 0 ? distance_of(l, v) : around;          // a window's soft edge has no depth
}
static float distance_first(texture2d<float> depth, constant Layer &l, float2 a, float2 b) {
    const int steps = clamp(int(length((b - a) * l.guess.zw) / 16) + 1, 1, 12);
    float nearest = 0;
    for (int i = 0; i <= steps; ++i) {
        const float2 at = clamp(mix(a, b, float(i) / steps), 0, 0.9999f) * l.guess.zw / 16;
        nearest = max(nearest, depth.read(uint2(at) + uint2(l.at[2].w > 0 ? 64 : 0, uint(l.guess.w) * 2)).x);
    }
    return distance_of(l, nearest);
}
enum {Nothing, Met, Guess, Unknown};    // Guess: hidden from this eye, `from` is what is next to it. Unknown: hidden, or outside of its picture
struct Found {float2 from; int what;};
static Found seek(texture2d<float> depth, constant Layer &l, float4 how, float3 p) {
    const float3 far = float3(dot(l.at[0].xyz, p), dot(l.at[1].xyz, p), dot(l.at[2].xyz, p));
    const float2 end = far.xy / far.z;
    if (far.z <= 0) return {end, Unknown};
    // Without depth, or all round: also where it says nothing.
    Found found = {seen(far, l.shift, l.guess.x), l.at[2].w < 0 || l.at[1].w == 0 ? Met : any(end < 0 || end > 1) ? Unknown : Nothing};
    const float some = l.at[2].w >= 0 ? distance_first(depth, l, seen(far, l.shift, how.x), end) : 0;
    if (some <= 0) return found;
    const float start = max(how.x, some * 0.97f), first = 1 / (start + l.shift.w);
    const float2 way = (seen(far, l.shift, start) - end) * l.guess.zw;
    const int steps = clamp(int(length(way) * how.y) + 1, 2, 160);
    float before = start, hidden = 0;
    // Beyond the farthest only to get out from behind something.
    for (int i = 1; i <= steps || (hidden > 0 && i <= 2 * steps); ++i) {
        const float k = first * (1 - float(i) / steps), d = i < steps ? 1 / k - l.shift.w : 1e6f;
        const float3 h = far + l.shift.xyz * (far.z * k);
        const float there = distance_fine(depth, l, h.xy / h.z);
        if (there > 0 && there < d) {
            if (i <= steps && there >= before * 0.98f - 0.01f) {          // met since the last step, if it is seen at that distance
                const float again = distance_fine(depth, l, seen(far, l.shift, there));
                if (abs(again - there) < 0.02f * there) return {seen(far, l.shift, again), Met};
            }
            if (hidden > 0 && there > hidden * 1.05f + 0.01f) {     // met it behind something nearer: what is next to that
                const float3 on = h - l.shift.xyz * (far.z * first / steps);    // a step on, clear of its rim
                return {on.xy / on.z, Guess};
            }
            hidden = there;
        } else hidden = 0;
        before = d;
    }
    if (hidden > 0) found.what = Unknown;
    return found;
}
// l, layer, depth: the right eye's; other...: the left one's, which sees most of what something near hides from the right one.
fragment float4 seat_fragment(Corner in [[stage_in]], constant Layer &l [[buffer(0)]], constant float4 &how [[buffer(1)]], constant Layer &other [[buffer(2)]],
                              texture2d_array<float> layer [[texture(0)]], texture2d<float> depth [[texture(1)]],
                              texture2d_array<float> other_layer [[texture(2)]], texture2d<float> other_depth [[texture(3)]]) {
    constexpr sampler smooth(filter::linear, address::clamp_to_edge);
    const float3 p = float3(in.uv, 1);
    Found found = seek(depth, l, how, p);
    bool left = false;
    if (found.what >= Guess && other.at[2].w >= 0) {
        const Found second = seek(other_depth, other, how, p);
        left = second.what < Guess || (second.what == Guess && found.what == Unknown);
        if (left) found = second;
    }
    const float whole = left ? other.at[1].w : l.at[1].w, opacity = left ? other.at[0].w : l.at[0].w;
    if (found.what == Nothing || found.what == Unknown || (whole != 0 && any(found.from < 0 || found.from > 1))) return 0;
    return (left ? other_layer.sample(smooth, found.from, 0, level(0)) : layer.sample(smooth, found.from, 0, level(0))) * opacity;
}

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

// The two for seat_fragment. size: columns and rows of a small one.
kernel void depth_fine(depth2d_array<float> from [[texture(0)]], texture2d<float, access::write> to [[texture(1)]],
                       constant uint2 &size [[buffer(0)]], uint3 at [[thread_position_in_grid]]) {
    float nearest = 0;      // of the four pixels, so that the rim of a thing goes with it
    for (uint i = 0; i < 4; ++i) nearest = max(nearest, from.read(at.xy * 2 + uint2(i & 1, i >> 1), at.z));
    to.write(float4(nearest), at.xy + uint2(size.x, at.z * size.y * 2));
}
// For each 16 x 16 of the small picture and 9 around them the nearest. From the small picture, which has the nearest of 3 x 3 already: every third
// place says it all. (Of the drawn picture itself it took 1156 reads instead of 144, and a tenth of the GPU during a recording.)
kernel void depth_tiles(texture2d<float, access::read_write> to [[texture(1)]], constant uint2 &size [[buffer(0)]], uint3 at [[thread_position_in_grid]]) {
    float nearest = 0;
    for (int y = -8; y <= 25; y += 3)
        for (int x = -8; x <= 25; x += 3)
            nearest = max(nearest, to.read(uint2(clamp(int2(at.xy) * 16 + int2(x, y), int2(0), int2(size) - 1)) + uint2(0, at.z * size.y)).x);
    to.write(float4(nearest), at.xy + uint2(at.z * 64, size.y * 2));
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
