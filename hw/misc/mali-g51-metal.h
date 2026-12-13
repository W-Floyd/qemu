/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Ported from a model published under the same licence. */
#ifndef MALI_G51_METAL_H
#define MALI_G51_METAL_H

#include "mali-g51-fragment-ir.h"

typedef struct GPUMetal GPUMetal;

enum {
    GPU_METAL_SOLID,
    GPU_METAL_CONSTANT_BLEND,
    GPU_METAL_TEXTURE,
    GPU_METAL_PREMULTIPLIED,
    GPU_METAL_RELOAD,
};

/* Scalars and arrays keep the C and Metal buffer layouts identical. */
typedef struct GPUMetalTriangle {
    int64_t edge[3], dx[3], dy[3];
    uint32_t u_offset, v_offset, u_axis, v_axis;
    uint32_t minx, miny, maxx, maxy;
    uint32_t varying[2];
} GPUMetalTriangle;

typedef struct GPUMetalDraw {
    GPUMetalTriangle triangles[2];
    uint32_t x, y, width, height, count, color, mode;
    uint32_t texture_width, order, swizzle, tile_map;
} GPUMetalDraw;

typedef struct GPUMetalVertex {
    float x, y, w, u, v;
    uint32_t span_offset, axes;
} GPUMetalVertex;

enum { GPU_RENDER_OPAQUE, GPU_RENDER_PREMULTIPLIED, GPU_RENDER_STRAIGHT };

typedef struct GPUMetalRender {
    uint32_t width, height, color, blend;
    GPUMetalTexture texture;
} GPUMetalRender;

#define GPU_RENDER_MAX_OPS 64

typedef struct GPUMetalProgram GPUMetalProgram;
typedef struct GPUMetalProgramCode {
    GPUMetalFragmentOp ops[GPU_RENDER_MAX_OPS];
    uint32_t constants[GPU_FRAGMENT_MAX_CONSTANTS];
    unsigned op_count, constant_count;
} GPUMetalProgramCode;

typedef bool (*GPUMetalLowerProgram)(const void *opaque, GPUMetalProgramCode *code);

GPUMetal *gpu_metal_create(void);
void gpu_metal_destroy(GPUMetal *metal);
GPUMetalProgram *gpu_metal_get_program(GPUMetal *metal, const void *clauses, size_t size,
                                      uint32_t preload, uint32_t state,
                                      GPUMetalLowerProgram lower, const void *opaque);
const GPUMetalProgramCode *gpu_metal_program_code(const GPUMetalProgram *program);
bool gpu_metal_render(GPUMetal *metal, const GPUMetalRender *draw,
                     const GPUMetalVertex *vertices, unsigned count,
                     const uint32_t *spans, size_t span_count,
                     const uint32_t *axes, size_t axis_count,
                     const uint8_t *texture, uint8_t *image, size_t stride,
                     GPUMetalProgram *program, const uint32_t *constants,
                     uint32_t expected_pixels);
uint8_t *gpu_metal_clear_row(GPUMetal *metal, uint32_t color, size_t size);
bool gpu_metal_draw(GPUMetal *metal, const GPUMetalDraw *draw,
                   uint8_t *image, size_t stride,
                   const uint8_t *texture, size_t texture_size,
                   const uint32_t *axes, size_t axes_size,
                   const void *tiles, const uint32_t *lookup, uint32_t *pixels);
bool gpu_metal_shade(GPUMetal *metal, const GPUMetalDraw *draw,
                    const GPUMetalFragment *fragment, const GPUMetalFragmentOp *ops,
                    const uint32_t *constants, unsigned constant_count,
                    const uint8_t *texture[2], const uint32_t *varyings, size_t varying_count,
                    const GPUMetalTriangle *triangles, const void *tiles,
                    uint8_t *image, size_t stride, uint32_t *pixels);
#endif
