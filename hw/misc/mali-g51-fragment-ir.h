/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Ported from a model published under the same licence. */
#ifndef MALI_G51_FRAGMENT_IR_H
#define MALI_G51_FRAGMENT_IR_H

/* Shared by the host lowering pass and the Metal evaluator. */
#define GPU_FRAGMENT_OPS(X) \
    X(HADD) X(HFMA) X(FMA) X(FADD) X(FMAX) X(FRCP) X(CSEL) X(MKVEC) \
    X(SHADDXL) X(S16_TO_S32) X(VARYING) X(SAMPLE) X(FETCH) X(PRELOAD) \
    X(POSITION) X(ATEST) X(EXPORT)

#define GPU_FRAGMENT_REGISTERS 32
#define GPU_FRAGMENT_MAX_CONSTANTS 128

#define GPU_FRAGMENT_ENUM(name) GPU_F_##name,
enum { GPU_F_INVALID, GPU_FRAGMENT_OPS(GPU_FRAGMENT_ENUM) };
#undef GPU_FRAGMENT_ENUM

typedef struct GPUMetalFragmentOp {
    uint32_t op, bits, dst, src;
} GPUMetalFragmentOp;

typedef struct GPUMetalTexture {
    uint32_t offset, width, height, order, swizzle, wrap_s, wrap_t, flags;
} GPUMetalTexture;

typedef struct GPUMetalFragment {
    GPUMetalTexture texture[2];
    uint32_t op_count, flags, equation, opaque;
} GPUMetalFragment;

#endif
