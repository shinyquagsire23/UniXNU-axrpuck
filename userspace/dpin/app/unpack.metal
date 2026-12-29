// The picture as the cable brings it, U Y V Y with two pixels to a word (BT.709, video range), to light: the target encodes sRGB itself.
#include <metal_stdlib>
using namespace metal;

struct Place {float4 position [[position]];};

vertex Place whole(uint i [[vertex_id]]) {
    Place p;
    p.position = float4(float(i & 1) * 4 - 1, float(i & 2) * 2 - 1, 0, 1);
    return p;
}

fragment float4 unpack(Place in [[stage_in]], device const uchar4 *pairs [[buffer(0)]]) {
    const uint x = uint(in.position.x), y = uint(in.position.y), n = y * 960 + x / 2;
    const float4 here = float4(pairs[n]);
    float2 colour = here.xz;
    if ((x & 1) && x < 1919) colour = (colour + float4(pairs[n + 1]).xz) * 0.5;      // the colour belongs to the pair's left pixel
    const float l = ((x & 1 ? here.w : here.y) - 16) / 219;
    const float2 c = (colour - 128) / 224;
    const float3 s = saturate(float3(l + 1.5748 * c.y, l - 0.1873 * c.x - 0.4681 * c.y, l + 1.8556 * c.x));
    return float4(select(pow((s + 0.055) / 1.055, 2.4), s / 12.92, s <= 0.04045), 1);
}
