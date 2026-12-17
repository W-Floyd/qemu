/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Ported from a model published under the same licence. */
#define GPU_METAL_SOURCE(...) #__VA_ARGS__

static const char gpu_accel_source[] =
    "#include <metal_stdlib>\n"
    GPU_METAL_SOURCE(
using namespace metal;

enum { Solid, ConstantBlend, Texture, Premultiplied, Reload };

struct Triangle {
    long edge[3], dx[3], dy[3];
    uint u_offset, v_offset, u_axis, v_axis;
    uint minx, miny, maxx, maxy;
    uint varying[2];
};

struct Draw {
    Triangle triangles[2];
    uint x, y, width, height, count, color, mode;
    uint texture_width, order, swizzle, tile_map;
};

kernel void clear_pixels(device uint *row [[buffer(0)]],
                         constant uint &color [[buffer(1)]],
                         uint x [[thread_position_in_grid]])
{
    row[x] = color;
}

uint texel(uint color, uint order, uint swizzle)
{
    if (order != 229) {
        if (order & 4) {
            color = (color & 0xff00ff00u) | ((color & 255) << 16) |
                    ((color >> 16) & 255);
        }
        if (order & 16) {
            color |= 0xff000000u;
        }
    }
    if (swizzle == 0x688) {
        return color;
    }
    uint out = 0;
    for (uint c = 0; c < 4; c++) {
        uint s = (swizzle >> (c * 3)) & 7;
        uint v = s < 4 ? (color >> (s * 8)) & 255 : s == 5 ? 255 : 0;
        out |= v << (c * 8);
    }
    return out;
}

/* The host table maps UNORM8 to its reference FP16 value times 2^18.
 * Away from a half-integer, the exact result and the CPU double calculation
 * round the same way. A tie needs the CPU's floating-point evaluation. */
uint premultiplied(uint src, uint dst, constant uint *lookup, thread bool &tie)
{
    uint inverse_alpha = (1u << 18) - lookup[src >> 24];
    uint out = 0;
    for (uint shift = 0; shift < 32; shift += 8) {
        uint value = 255 * lookup[(src >> shift) & 255] +
                     ((dst >> shift) & 255) * inverse_alpha;
        tie |= (value & 0x3ffff) == 0x20000;
        out |= min((value + 0x20000) >> 18, 255u) << shift;
    }
    return out;
}

kernel void draw_pixels(device uint *image [[buffer(0)]],
                        constant Draw &draw [[buffer(1)]],
                        const device uint *texture [[buffer(2)]],
                        const device uint *axes [[buffer(3)]],
                        constant uchar *tiles [[buffer(4)]],
                        constant uint *lookup [[buffer(5)]],
                        device atomic_uint *stats [[buffer(6)]],
                        uint2 pos [[thread_position_in_grid]])
{
    uint hits = 0;
    bool tie = false;
    if (pos.x < draw.width && pos.y < draw.height) {
        uint tx = (pos.x + draw.x) / 16, ty = (pos.y + draw.y) / 16;
        if (!draw.tile_map || (tiles[ty * 32 + tx / 8] & (1 << (tx % 8)))) {
            uint index = pos.y * draw.width + pos.x;
            uint value = draw.mode == ConstantBlend || draw.mode == Premultiplied ? image[index] : 0;
            for (uint i = 0; i < draw.count; i++) {
                constant Triangle &t = draw.triangles[i];
                bool covered = true;
                for (uint a = 0; a < 3; a++) {
                    covered &= t.edge[a] + t.dx[a] * pos.x + t.dy[a] * pos.y >= 0;
                }
                if (!covered) {
                    continue;
                }
                hits++;
                if (draw.mode == Solid) {
                    value = draw.color;
                } else if (draw.mode == ConstantBlend) {
                    uint blended = 0;
                    for (uint c = 0; c < 4; c++) {
                        blended |= lookup[c * 256 + ((value >> (c * 8)) & 255)] << (c * 8);
                    }
                    value = blended;
                } else if (draw.mode == Reload) {
                    uint offset = (pos.y + draw.y) * draw.texture_width + pos.x + draw.x;
                    value = texel(texture[offset], draw.order, draw.swizzle);
                } else {
                    uint u = axes[t.u_offset + pos[t.u_axis]];
                    uint v = axes[t.v_offset + pos[t.v_axis]];
                    uint src = texel(texture[v * draw.texture_width + u], draw.order, draw.swizzle);
                    value = draw.mode == Texture ? src : premultiplied(src, value, lookup, tie);
                }
            }
            if (hits) {
                image[index] = value;
            }
        }
    }
    uint total = simd_sum(hits);
    bool any_tie = simd_any(tie);
    if (simd_is_first()) {
        if (total) {
            atomic_fetch_add_explicit(stats, total, memory_order_relaxed);
        }
        if (any_tie) {
            atomic_store_explicit(stats + 1, 1u, memory_order_relaxed);
        }
    }
}
);
#define GPU_METAL_ENUM(name) "GPU_F_" #name ","
#define GPU_METAL_STRING(value) GPU_METAL_SOURCE(value)
static const char gpu_accel_fragment_source[] =
    "enum { GPU_F_INVALID," GPU_FRAGMENT_OPS(GPU_METAL_ENUM) "};\n"
    "#define GPU_FRAGMENT_REGISTERS " GPU_METAL_STRING(GPU_FRAGMENT_REGISTERS) "\n"
#include "mali-g51-metal-blend.h"
    "\n"
#include "mali-g51-metal-fragment.h"
    ;
#undef GPU_METAL_STRING
#undef GPU_METAL_ENUM
#undef GPU_METAL_SOURCE
