/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Ported from a model published under the same licence. */
#define GPU_METAL_SOURCE(...) #__VA_ARGS__
static const char gpu_metal_render_source[] =
    "#include <metal_stdlib>\n"
GPU_METAL_SOURCE(
using namespace metal;

struct Vertex {
    float x, y, w, u, v;
    uint span_offset, axes;
};

struct Raster {
    float4 position [[position]];
    float2 uv [[center_perspective]];
    uint span_offset [[flat]], axes [[flat]];
};

vertex Raster raster_vertex(uint i [[vertex_id]], const device Vertex *vertices [[buffer(0)]])
{
    Vertex v = vertices[i];
    return {float4(v.x * v.w, v.y * v.w, 0, v.w), float2(v.u, v.v),
            v.span_offset, v.axes};
}

bool in_span(Raster in, const device uint *spans)
{
    uint2 p = uint2(in.position.xy);
    uint first = spans[in.span_offset], end = spans[in.span_offset + 1];
    if (p.y < first || p.y >= end) { return false; }
    uint span = spans[in.span_offset + 2 + p.y - first];
    return p.x >= (span & 65535) && p.x < (span >> 16);
}

fragment float4 solid_fragment(Raster in [[stage_in]],
                              const device uint *spans [[buffer(0)]],
                              constant uint &color [[buffer(2)]])
{
    if (!in_span(in, spans)) { discard_fragment(); return 0; }
    return float4((uint4(color) >> uint4(0, 8, 16, 24)) & 255) / 255.0f;
}

float4 raster_sample(Raster in, const device uint *axes, constant uint4 &state,
                      constant uint2 &format, texture2d<float> texture, sampler s)
{
    float2 uv = in.uv;
    if (state.z) {
        uint2 p = uint2(in.position.xy);
        uv = (float2(axes[in.axes + p.x], axes[in.axes + state.w + p.y]) + 0.5f)
             / float2(state.xy);
    }
    float4 rgba = texture.sample(s, uv, level(0));
    if (format.x != 229) {
        if (format.x & 4) { rgba = rgba.bgra; }
        if (format.x & 16) { rgba.a = 1; }
    }
    float channels[6] = {rgba.r, rgba.g, rgba.b, rgba.a, 0, 1};
    return float4(half4(channels[format.y & 7], channels[(format.y >> 3) & 7],
                        channels[(format.y >> 6) & 7], channels[(format.y >> 9) & 7]));
}

fragment float4 texture_fragment(Raster in [[stage_in]],
                                const device uint *spans [[buffer(0)]],
                                const device uint *axes [[buffer(1)]],
                                constant uint4 &state [[buffer(2)]],
                                constant uint2 &format [[buffer(3)]],
                                texture2d<float> texture [[texture(0)]],
                                sampler s [[sampler(0)]])
{
    if (!in_span(in, spans)) { discard_fragment(); return 0; }
    return raster_sample(in, axes, state, format, texture, s);
}
);
#undef GPU_METAL_SOURCE
