/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Ported from a model published under the same licence. */
#ifndef MALI_G51_ACCEL_H
#define MALI_G51_ACCEL_H

#include "mali-g51-fragment-ir.h"

typedef struct GPUAccel GPUAccel;

enum {
    GPU_DRAW_SOLID,
    GPU_DRAW_CONSTANT_BLEND,
    GPU_DRAW_TEXTURE,
    GPU_DRAW_PREMULTIPLIED,
    GPU_DRAW_RELOAD,
};

/* Scalars and arrays keep the C and Metal buffer layouts identical. */
typedef struct GPUAccelTriangle {
    int64_t edge[3], dx[3], dy[3];
    uint32_t u_offset, v_offset, u_axis, v_axis;
    uint32_t minx, miny, maxx, maxy;
    uint32_t varying[2];
} GPUAccelTriangle;

typedef struct GPUAccelDraw {
    GPUAccelTriangle triangles[2];
    uint32_t x, y, width, height, count, color, mode;
    uint32_t texture_width, order, swizzle, tile_map;
} GPUAccelDraw;

typedef struct GPUAccelVertex {
    float x, y, w, u, v;
    uint32_t span_offset, axes;
} GPUAccelVertex;

enum { GPU_RENDER_OPAQUE, GPU_RENDER_PREMULTIPLIED, GPU_RENDER_STRAIGHT };

typedef struct GPUAccelRender {
    uint32_t width, height, color, blend;
    GPUAccelTexture texture;
} GPUAccelRender;

#define GPU_RENDER_MAX_OPS 64

typedef struct GPUAccelProgram GPUAccelProgram;
typedef struct GPUAccelProgramCode {
    GPUAccelFragmentOp ops[GPU_RENDER_MAX_OPS];
    uint32_t constants[GPU_FRAGMENT_MAX_CONSTANTS];
    unsigned op_count, constant_count;
} GPUAccelProgramCode;

typedef bool (*GPUAccelLowerProgram)(const void *opaque, GPUAccelProgramCode *code);

GPUAccel *gpu_accel_create(void);
void gpu_accel_destroy(GPUAccel *metal);
GPUAccelProgram *gpu_accel_get_program(GPUAccel *metal, const void *clauses, size_t size,
                                      uint32_t preload, uint32_t state,
                                      GPUAccelLowerProgram lower, const void *opaque);
const GPUAccelProgramCode *gpu_accel_program_code(const GPUAccelProgram *program);
bool gpu_accel_render(GPUAccel *metal, const GPUAccelRender *draw,
                     const GPUAccelVertex *vertices, unsigned count,
                     const uint32_t *spans, size_t span_count,
                     const uint32_t *axes, size_t axis_count,
                     const uint8_t *texture, uint8_t *image, size_t stride,
                     GPUAccelProgram *program, const uint32_t *constants,
                     uint32_t expected_pixels);
uint8_t *gpu_accel_clear_row(GPUAccel *metal, uint32_t color, size_t size);
bool gpu_accel_draw(GPUAccel *metal, const GPUAccelDraw *draw,
                   uint8_t *image, size_t stride,
                   const uint8_t *texture, size_t texture_size,
                   const uint32_t *axes, size_t axes_size,
                   const void *tiles, const uint32_t *lookup, uint32_t *pixels);
bool gpu_accel_shade(GPUAccel *metal, const GPUAccelDraw *draw,
                    const GPUAccelFragment *fragment, const GPUAccelFragmentOp *ops,
                    const uint32_t *constants, unsigned constant_count,
                    const uint8_t *texture[2], const uint32_t *varyings, size_t varying_count,
                    const GPUAccelTriangle *triangles, const void *tiles,
                    uint8_t *image, size_t stride, uint32_t *pixels);
#endif
