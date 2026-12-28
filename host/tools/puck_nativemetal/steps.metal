#include <metal_stdlib>
using namespace metal;

kernel void fill(device uint *out [[buffer(0)]], constant uint &seed [[buffer(1)]], uint i [[thread_position_in_grid]]) {out[i] = i * 2654435761u + seed;}

kernel void groups(device uint *out [[buffer(0)]], uint i [[thread_position_in_grid]], uint l [[thread_position_in_threadgroup]],
                   uint g [[threadgroup_position_in_grid]], threadgroup uint *shared [[threadgroup(0)]]) {
    shared[l] = l + 1;
    threadgroup_barrier(mem_flags::mem_threadgroup);
    uint sum = 0;
    for (uint n = 0; n < 32; ++n) sum += shared[n];
    out[i] = sum * 1000 + g;
}

kernel void paint(texture2d<float, access::write> to [[texture(0)]], uint2 at [[thread_position_in_grid]]) {
    to.write(float4(float2(at) / 255.0, 0.25, 1), at);
}

struct Out {float4 at [[position]]; float2 uv; float4 color;};

vertex Out corner(uint v [[vertex_id]], constant float4 *spots [[buffer(0)]], constant float4 *colors [[buffer(1)]]) {
    Out o;
    o.at = float4(spots[v].xyz, 1);
    o.uv = spots[v].xy * float2(0.5, -0.5) + 0.5;
    o.color = colors[v];
    return o;
}

struct In {float3 at [[attribute(0)]]; float4 color [[attribute(1)]];};
vertex Out fetched(In in [[stage_in]], uint i [[instance_id]]) {
    Out o;
    o.at = float4(in.at.x + float(i), in.at.yz, 1);
    o.uv = in.at.xy;
    o.color = in.color;
    return o;
}

fragment float4 flat_color(Out in [[stage_in]]) {return in.color;}
fragment float4 textured(Out in [[stage_in]], texture2d<float> from [[texture(0)]], sampler s [[sampler(0)]]) {return from.sample(s, in.uv);}
// A bit a pixel, four bits a quad; red: any of the quad's, green: all of them, and a third of the quads stay out of the vote.
fragment float4 quad_votes(Out in [[stage_in]]) {
    const uint2 at = uint2(in.at.xy), quad = at / 2;
    const uint number = quad.x + quad.y * 32, bits = number * 2654435761u >> 20 & 15;
    if (number % 3 == 0) return float4(0, 0, 0.6, 1);
    const bool mine = bits >> (at.x % 2 + at.y % 2 * 2) & 1;
    return float4(quad_any(mine), quad_all(mine), mine, 1);
}
fragment float4 fetch_add(Out in [[stage_in]], float4 was [[color(0)]]) {return float4(was.rgb + in.color.rgb, 1);}

// Two views: each amplification is moved and coloured by its number, on both sides of the rasterizer, and lands in its own slice.
struct ViewOut {float4 at [[position]]; float4 color;};
vertex ViewOut view_corner(uint v [[vertex_id]], constant float4 *spots [[buffer(0)]], constant float4 *colors [[buffer(1)]],
                           ushort id [[amplification_id]], ushort count [[amplification_count]]) {
    ViewOut o;
    o.at = float4(spots[v].x + (id ? 1.0 : 0.0), spots[v].yz, 1);
    o.color = float4(colors[v].r, count / 4.0, 0, 1);
    return o;
}
fragment float4 view_color(ViewOut in [[stage_in]], ushort id [[amplification_id]], uint slice [[render_target_array_index]]) {
    return float4(in.color.r, in.color.g, (id + slice) / 4.0, 1);
}

// Framebuffer fetch in a pass of two slices: each instance, or each view, adds its own share to its own slice.
struct LayerOut {float4 at [[position]]; float4 color; uint slice [[render_target_array_index]];};
vertex LayerOut layer_corner(uint v [[vertex_id]], uint i [[instance_id]], constant float4 *spots [[buffer(0)]]) {
    LayerOut o;
    o.at = float4(spots[v].xyz, 1);
    o.color = float4(0.2 * (i + 1), 0, 0, 1);
    o.slice = i;
    return o;
}
fragment float4 layer_add(LayerOut in [[stage_in]], float4 was [[color(0)]]) {return float4(was.rgb + in.color.rgb, 1);}
vertex ViewOut view_plain(uint v [[vertex_id]], constant float4 *spots [[buffer(0)]]) {
    ViewOut o;
    o.at = float4(spots[v].xyz, 1);
    o.color = float4(0, 0, 0, 1);
    return o;
}
fragment float4 view_add(ViewOut in [[stage_in]], ushort id [[amplification_id]], float4 was [[color(0)]]) {
    return float4(was.r + in.color.r + 0.2 * (id + 1), was.gb, 1);
}

// Data of the pixel that only the pass knows, carried from draw to draw in an explicit imageblock: 2 bytes, as visionOS's compositor has it,
// and 40 bytes of mixed members, as one pass of RealityKit has it. A tile function clears it first.
struct SmallData {ushort sum [[raster_order_group(0)]];};
struct LargeData {half unused [[raster_order_group(0)]]; ushort count [[raster_order_group(0)]]; uint2 sum [[raster_order_group(0)]];
    uint2 a [[raster_order_group(0)]]; uint2 b [[raster_order_group(0)]]; uint2 last [[raster_order_group(0)]];};
template <typename D> struct WithData {float4 color [[color(0)]]; D data [[imageblock_data]];};
kernel void clear_small(imageblock<SmallData, imageblock_layout_explicit> block, ushort2 at [[thread_position_in_threadgroup]]) {
    block.data(at)->sum = 0;
}
kernel void clear_large(imageblock<LargeData, imageblock_layout_explicit> block, ushort2 at [[thread_position_in_threadgroup]]) {
    threadgroup_imageblock LargeData *d = block.data(at);
    d->unused = 0; d->count = 0; d->sum = 0; d->a = 0; d->b = 0; d->last = 0;
}
fragment WithData<SmallData> small_add(LayerOut in [[stage_in]], SmallData was [[imageblock_data]]) {
    WithData<SmallData> o;
    o.data.sum = was.sum + 51;
    o.color = float4(o.data.sum / 255.0, 0, 1, 1);
    return o;
}
fragment WithData<LargeData> large_add(LayerOut in [[stage_in]], LargeData was [[imageblock_data]]) {
    WithData<LargeData> o;
    o.data.unused = 0;
    o.data.count = was.count + 1;
    o.data.sum = was.sum + uint2(0, 51);
    o.data.a = was.a + 1;
    o.data.b = was.b + o.data.a;
    o.data.last = was.last + uint2(0, 51);
    o.color = float4(o.data.last.y / 255.0, o.data.sum.x + o.data.last.x, o.data.count == 2 && all(o.data.b == 3) && o.data.sum.y == 102, 1);
    return o;
}

// A tile function over the attachments themselves, whose threads touch their own pixel only: what CoreRE's comfort effects are.
struct Pixels {half4 first [[color(0)]]; half4 second [[color(1)]];};
constant bool tile_mixes [[function_constant(0)]];
kernel void tile_mix(imageblock<Pixels, imageblock_layout_implicit> block, constant float4 &add [[buffer(0)]],
                     texture2d_array<float> side [[texture(0)]], ushort2 at [[thread_position_in_threadgroup]],
                     ushort2 pixel [[thread_position_in_grid]], uint slice [[render_target_array_index]]) {
    if (!tile_mixes || pixel.y >= 48) return;
    Pixels p = block.read(at);
    p.second = half4(p.first.b, at.x / 255.0h, half(side.read(uint2(pixel) % 2, slice).r), 1);
    p.first += half4(add);
    block.write(p, at);
}
fragment Pixels both_colors(LayerOut in [[stage_in]]) {return {half4(in.color), half4(0, 1, 0, 1)};}

// Tables in the shader itself, big enough to become constant data, read at places that only the draw knows.
#define T1(n) ((n) * 7 + 3) & 255, ((n) * 7 + 10) & 255, ((n) * 7 + 17) & 255, ((n) * 7 + 24) & 255
#define T4(n) T1(n), T1(n + 4), T1(n + 8), T1(n + 12)
#define T16(n) T4(n), T4(n + 16), T4(n + 32), T4(n + 48)
#define T64(n) T16(n), T16(n + 64), T16(n + 128), T16(n + 192)
constant uint words_table[1024] = {T64(0), T64(256), T64(512), T64(768)};
constant packed_uchar3 bytes_table[] = {{1, 2, 3}, {4, 5, 6}, {7, 8, 9}};
kernel void read_tables(device uint *out [[buffer(0)]], constant uint &step_ [[buffer(1)]], uint i [[thread_position_in_grid]]) {
    const uint at = (i * step_) & 1023;
    constant packed_uint3 *threes = (constant packed_uint3 *)words_table;
    out[i] = words_table[at] + (threes[at % 341].z << 8) + (uint(bytes_table[i % 3].y) << 16);
}

// Halves of a word, read as the last operand of a multiply-add as soon as the word is there (the compiler has to leave time).
kernel void packed_pair(device half2 *out [[buffer(0)]], constant half4 &k [[buffer(1)]], uint i [[thread_position_in_grid]]) {
    const half a = half(i & 255), b = half(i >> 3 & 255);
    const uint low = i * 40503u & 0x3ff, pair = (i * 25173u & 0x3ff) << 16 | (low | 0x3c00);
    const half2 back = as_type<half2>(pair | 0x3c000000);
    out[i] = half2(a * k.x + back.y, b * k.y + back.x);
}
kernel void packed_memory(device half2 *out [[buffer(0)]], constant half4 &k [[buffer(1)]], uint i [[thread_position_in_grid]]) {
    const half a = half(i & 255), b = half(i >> 3 & 255);
    thread half3 kept = half3(a * k.x, b * k.x, a);
    thread half *p = (thread half *)&kept;
    p[i >> 5 & 1] *= k.y;
    out[i] = half2(a * k.z + kept.y, b * k.z + kept.x);
}
