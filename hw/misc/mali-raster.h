/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Native reference rasterizer, Mesa mesa-24.3.0 v7 descriptors/ISA.
 * Opaque tiler intermediates live in bounded host storage, never guest-supplied
 * host pointers. This is an observable rendering subset, not a model of the
 * silicon's polygon-list encoding. No success for unsupported pixel work. */
#ifndef MALI_RASTER_H
#define MALI_RASTER_H
#define GPU_MAX_FRAMES 8
#define GPU_MAX_DRAWS 64
#define GPU_MAX_TRIANGLES 4096

typedef struct GPUTriangle {
    int32_t x[3], y[3];
    float u[3], v[3], u2[3], v2[3], reciprocal_w[3];
} GPUTriangle;
typedef struct GPUDraw {
    struct GPUDraw *next;
    GPUTriangle *tri;
    unsigned count, varying_index, varying_index2;
    uint16_t x0, y0, x1, y1;
    uint32_t color;
    uint8_t draw[128], state[64], blend[16];
    bool stores_only, textured, scalar_preload;
    int point_x, point_y;
} GPUDraw;
typedef struct GPUFrame {
    uint64_t tt, context, generation;
    uint8_t descriptor[192];
    GPUDraw *first, *last;
    unsigned draws, triangles;
    bool retained;
} GPUFrame;
struct GPUPipeline {
    GPUFrame frames[GPU_MAX_FRAMES];
    uint64_t generation;
};

static void gpu_draws_free(GPUDraw *d)
{
    while (d) { GPUDraw *next = d->next; free(d->tri); free(d); d = next; }
}

static void gpu_frame_clear(GPUFrame *f)
{
    gpu_draws_free(f->first);
    memset(f, 0, sizeof(*f));
}

typedef struct GPUFrameCheckpoint {
    GPUDraw *last;
    uint64_t generation;
    unsigned draws, triangles;
    bool retained;
} GPUFrameCheckpoint;

static GPUFrameCheckpoint gpu_frame_checkpoint(const GPUFrame *frame)
{
    return (GPUFrameCheckpoint){
        .last = frame->last, .generation = frame->generation,
        .draws = frame->draws, .triangles = frame->triangles,
        .retained = frame->retained,
    };
}

static void gpu_pipeline_rollback(GPUPipeline *p,
                                  const GPUFrameCheckpoint *before)
{
    for (unsigned i = 0; i < GPU_MAX_FRAMES; i++) {
        GPUFrame *f = &p->frames[i];
        if (!f->context) { continue; }
        bool same_frame = f->generation == before[i].generation;
        if (same_frame && f->draws == before[i].draws) { continue; }
        GPUDraw *last = same_frame ? before[i].last : NULL;
        if (!last) {
            gpu_frame_clear(f);
            continue;
        }
        gpu_draws_free(last->next);
        last->next = NULL;
        f->last = last;
        f->draws = before[i].draws;
        f->triangles = before[i].triangles;
        f->retained = before[i].retained;
    }
}

static inline void gpu_pipeline_clear(GPUPipeline *p)
{
    for (unsigned i = 0; i < GPU_MAX_FRAMES; i++) { gpu_frame_clear(&p->frames[i]); }
}

static inline bool gpu_pipeline_pending(const GPUPipeline *p)
{
    for (unsigned i = 0; i < GPU_MAX_FRAMES; i++) {
        if (p->frames[i].context) { return true; }
    }
    return false;
}

static GPUFrame *gpu_tiler_frame(GPUExec *e, uint64_t context, const uint8_t *descriptor)
{
    GPUFrame *available = NULL;
    for (unsigned i = 0; i < GPU_MAX_FRAMES; i++) {
        GPUFrame *f = &e->pipeline->frames[i];
        if (f->context == context && f->tt == e->tt) {
            if (f->retained && memcmp(f->descriptor, descriptor, sizeof(f->descriptor))) {
                gpu_frame_clear(f);
            }
            return f;
        }
        if (!f->context || (!available && f->retained)) { available = f; }
    }
    if (available && available->retained) { gpu_frame_clear(available); }
    return available;
}

static void gpu_tiler_append(GPUExec *e, GPUFrame *frame, GPUDraw *draw,
                             uint64_t context, const uint8_t *descriptor)
{
    if (!frame->context) { frame->generation = ++e->pipeline->generation; }
    frame->tt = e->tt;
    frame->context = context;
    frame->retained = false;
    memcpy(frame->descriptor, descriptor, sizeof(frame->descriptor));
    if (frame->last) { frame->last->next = draw; }
    else { frame->first = draw; }
    frame->last = draw;
    frame->draws++;
    frame->triangles += draw->count;
}

/* Fragment shader subset. Execute ordinary ALU/register routing;
 * ATEST only with unconditional alpha/depth tests; BLEND exports F16 or F32 RGBA.
 * No shader-byte/address matching or guessed terminator. Uniform shaders run
 * once per draw; textured shaders run with interpolated sample inputs. */
typedef struct GPUFragmentTuple {
    BIRegs regs, next;
    BIOp fma, add;
} GPUFragmentTuple;

typedef struct GPUFragmentProgram {
    BIProgram p;
    BIClause clauses[BI_MAX_CLAUSES];
    GPUFragmentTuple decoded[BI_MAX_CLAUSES][8];
    unsigned count, varying_index, tuple_count, export_format;
    bool has_varying, direct_texture_export, has_texel_fetch, has_filtered_sample;
} GPUFragmentProgram;

/* Register routing and opcode recognition are invariant over all samples. */
static bool gpu_fragment_prepare(GPUFragmentProgram *program)
{
    program->tuple_count = 0;
    for (unsigned ci = 0; ci < program->count; ci++) {
        const BIClause *c = &program->clauses[ci];
        program->tuple_count += c->count;
        for (unsigned i = 0; i < c->count; i++) {
            GPUFragmentTuple *t = &program->decoded[ci][i];
            if (!bi_regs(c->instrs[i].reg_bits, i == 0, &t->regs) ||
                !bi_regs(c->instrs[(i + 1) % c->count].reg_bits,
                         i + 1 == c->count, &t->next)) { return false; }
            t->fma = bi_opcode(c->instrs[i].fma_bits, true);
            t->add = bi_opcode(c->instrs[i].add_bits, false);
        }
    }
    return true;
}

enum GPUFragmentSymbol {
    GPU_S_U = 1, GPU_S_V, GPU_S_RG, GPU_S_BA, GPU_S_COVER, GPU_S_ZERO, GPU_S_SAMPLE0,
    GPU_S_POSITION, GPU_S_X, GPU_S_Y, GPU_S_FETCH,
    GPU_S_R, GPU_S_G, GPU_S_B, GPU_S_A,
};

static bool gpu_fragment_fetch_descriptor(uint32_t value)
{
    const uint32_t fetch = (6u << 12) | (2u << 18) | (1u << 20) |
                           (4u << 24) | (15u << 28);
    return value == (fetch | 12u) || value == (fetch | (1u << 11));
}
static BIValue gpu_symbolic_source(unsigned src, const BIRegs *r, BIValue *regs,
                                  BIValue t0, BIValue t1, BIValue f,
                                  const BIClause *c, const BIProgram *p, bool fma, bool reload)
{
    if (src < 3) { return r->read[src] ? regs[r->r[src]] : (BIValue){0}; }
    if (src == 3) { return fma ? bi_value(GPU_S_ZERO) : f; }
    if (src == 6) { return t0; } if (src == 7) { return t1; }
    BIValue value = bi_source(src, r, regs, t0, t1, f, c, p, fma);
    if (reload && value.valid && gpu_fragment_fetch_descriptor(value.u)) { return bi_value(GPU_S_FETCH); }
    return value.valid && !value.u ? bi_value(GPU_S_ZERO) : (BIValue){0};
}

static BIValue gpu_symbolic_alu(BIOp op, uint32_t bits, bool fma, BIValue s[4])
{
    if (op == BI_MOV) { return s[0]; }
    if (op == BI_S16_TO_S32 && s[0].valid && s[0].u == GPU_S_POSITION) {
        return bi_value(bits & 16 ? GPU_S_Y : GPU_S_X);
    }
    if (op != BI_HADD || !s[0].valid || !s[1].valid ||
        (bits & ((1u << 7) | (1u << 8))) ||
        (!fma && (bits & ((1u << 6) | (1u << 15)))) ||
        ((bits >> 9) & 3) != 2 || ((bits >> 11) & 3) != 2) { return (BIValue){0}; }
    /* Sampled UNORM lanes already lie in [0,1]. ADD zero, with any supported
     * clamp, is exactly the identity after half rounding. No host shader hash
     * or guest address participates in this proof. */
    BIValue value = s[0].u == GPU_S_ZERO ? s[1] : s[1].u == GPU_S_ZERO ? s[0] : (BIValue){0};
    return value.valid && (value.u == GPU_S_RG || value.u == GPU_S_BA ||
                           value.u == GPU_S_ZERO) ? value : (BIValue){0};
}

static bool gpu_fragment_identity_export_mode(const GPUFragmentProgram *program, bool reload)
{
    BIValue regs[64]={0}, t0={0}, t1={0}; bool exported=false, sampled=false;
    regs[60]=bi_value(GPU_S_COVER); regs[61]=bi_value(GPU_S_SAMPLE0);
    if (reload) { regs[59] = bi_value(GPU_S_POSITION); }
    for (unsigned ci=0; ci<program->count; ci++) {
        const BIClause *c=&program->clauses[ci];
        unsigned staging=(c->header>>18)&63, count=0;
        BIValue pending[4]={{0}};
        for (unsigned i=0; i<c->count; i++) {
            const BITuple *t=&c->instrs[i];
            const GPUFragmentTuple *decoded=&program->decoded[ci][i];
            const BIRegs *r=&decoded->regs, *next=&decoded->next;
            BIValue fs[4],as[4],f={0},a={0};
            for (unsigned k=0;k<4;k++) {
                fs[k]=gpu_symbolic_source((t->fma_bits>>(k*3))&7,r,regs,t0,t1,f,c,&program->p,true,reload);
            }
            if (decoded->fma != BI_NOP) {
                f=gpu_symbolic_alu(decoded->fma,t->fma_bits,true,fs);
                if (!f.valid) { return false; }
            }
            for (unsigned k=0;k<4;k++) {
                as[k]=gpu_symbolic_source((t->add_bits>>(k*3))&7,r,regs,t0,t1,f,c,&program->p,false,reload);
            }
            uint32_t bits=t->add_bits;
            if ((bits&0x7c000)==0x50000) {
                if (reload || (bits&(1u<<19)) || count || ((bits>>8)&3)!=1) { return false; }
                if (((bits>>10)&15)==2 && (!as[0].valid ||
                    (as[0].u!=GPU_S_SAMPLE0 && as[0].u!=GPU_S_ZERO))) { return false; }
                count=2; pending[0]=bi_value(GPU_S_U);pending[1]=bi_value(GPU_S_V);
            } else if ((bits&0xfc000)==0xd8000) {
                if (reload || sampled || count || !as[0].valid || as[0].u!=GPU_S_U ||
                    !as[1].valid || as[1].u!=GPU_S_V ||
                    (bits&((7u<<6)|(7u<<10)))) { return false; }
                sampled=true;count=2;pending[0]=bi_value(GPU_S_RG);pending[1]=bi_value(GPU_S_BA);
            } else if ((bits & 0xffc00) == 0xd7000) {
                if (!reload || sampled || count || staging > 60 ||
                    !as[0].valid || as[0].u != GPU_S_X || !as[1].valid || as[1].u != GPU_S_Y ||
                    !as[2].valid || as[2].u != GPU_S_FETCH ||
                    !regs[staging].valid || regs[staging].u != GPU_S_ZERO) { return false; }
                sampled = true;
                count = 4;
                for (unsigned k = 0; k < count; k++) { pending[k] = bi_value(GPU_S_R + k); }
            } else if ((bits&0xfff00)==0xc8f00) {
                if (count || !as[0].valid || as[0].u!=GPU_S_COVER || !as[1].valid) { return false; }
                count=1;a=pending[0]=bi_value(GPU_S_COVER);
            } else if ((bits&0xffe00)==0xca800) {
                unsigned lanes = reload ? 4 : 2;
                if (!sampled || exported || staging + lanes > 64 ||
                    !as[0].valid || as[0].u != GPU_S_COVER) { return false; }
                for (unsigned k = 0; k < lanes; k++) {
                    unsigned expected = reload ? GPU_S_R + k : GPU_S_RG + k;
                    if (!regs[staging + k].valid || regs[staging + k].u != expected) { return false; }
                }
                exported=true;a=bi_value(GPU_S_ZERO);
            } else if (decoded->add != BI_NOP) {
                a=gpu_symbolic_alu(decoded->add,bits,false,as);
                if (!a.valid) { return false; }
            }
            const BITuple *following=&c->instrs[(i+1)%c->count];
            if (next->op2==2) {
                if (!f.valid) { return false; } regs[(following->reg_bits>>14)&63]=f;
            }
            if (next->op3==2) {
                BIValue value=next->fma3?f:a;
                if (!value.valid) { return false; } regs[(following->reg_bits>>8)&63]=value;
            }
            t0=f;t1=a;
        }
        if (staging+count>64) { return false; }
        for (unsigned k=0;k<count;k++) { regs[staging+k]=pending[k]; }
        t0.valid=t1.valid=false;
    }
    return exported;
}

static bool gpu_fragment_identity_export(const GPUFragmentProgram *program)
{
    return gpu_fragment_identity_export_mode(program, false);
}

static bool gpu_fragment_program(GPUExec *e, const GPUDraw *d, GPUFragmentProgram *program)
{
    program->export_format = gpu_u32(d->blend + 12) >> 24;
    if (program->export_format > 1) { return false; }
    BIProgram *p = &program->p;
    uint32_t preload = gpu_u32(d->state + 48);
    uint64_t pc = gpu_u64(d->state);
    if (!pc || (pc & 15) ||
        (preload & ~((127u << 15) | (1u << 13) | (1u << 11) | (1u << 7))) || gpu_u32(d->state + 52) ||
        gpu_u32(d->state + 56) ||
        (!d->textured && (gpu_u32(d->state + 8) || gpu_u32(d->state + 12) ||
                         gpu_u32(d->state + 60)))) { return false; }
    p->uniform_count = (preload >> 15) & 127;
    if (p->uniform_count && !gpu_memory(e, gpu_u64(d->draw + 48), p->uniforms,
                                       p->uniform_count * 8, false)) { return false; }
    unsigned quads = 0;
    for (unsigned i = 0; i < BI_MAX_CLAUSES; i++) {
        BIClause *c = &program->clauses[i];
        if (!bi_decode_clause(e, pc, c)) { return false; }
        quads += c->size / 16;
        if (quads > BI_MAX_QUADS) { return false; }
        program->count++;
        for (unsigned ti = 0; ti < c->count; ti++) {
            uint32_t add = c->instrs[ti].add_bits;
            program->has_texel_fetch |= (add & 0xffc00) == 0xd7000;
            program->has_filtered_sample |= (add & 0xfc000) == 0xd8000 ||
                                            (add & 0xfc000) == 0x58000;
            if ((add & 0x7c000) == 0x50000) {
                unsigned index = (add >> 3) & 31;
                if (program->has_varying && program->varying_index != index) { return false; }
                program->has_varying = true; program->varying_index = index;
            }
        }
        if (!((c->header >> 11) & 7)) {
            /* Semantic fast path: two ordinary single-tuple clauses that only
             * ATEST coverage and export the untouched preloaded r0:r1 color.
             * The generic evaluator below validates all modifiers and routing
             * before the fast path is used. No shader bytes/addresses matched. */
            if (!program->export_format && d->textured && gpu_u32(d->state + 60) &&
                !(gpu_u32(d->state + 60) >> 16) && program->count == 2) {
                BIClause *a = &program->clauses[0], *b = &program->clauses[1];
                BIRegs ar, br;
                program->direct_texture_export = a->count == 1 && b->count == 1 &&
                    a->instrs[0].fma_bits == 0x701963 && b->instrs[0].fma_bits == 0x701963 &&
                    (a->instrs[0].add_bits & 0xfff00) == 0xc8f00 &&
                    (b->instrs[0].add_bits & 0xffe00) == 0xca800 &&
                    ((a->header >> 18) & 63) == 60 && !((b->header >> 18) & 63) &&
                    bi_regs(a->instrs[0].reg_bits, true, &ar) &&
                    bi_regs(b->instrs[0].reg_bits, true, &br) &&
                    ar.op2 != 2 && br.op2 != 2 &&
                    ((a->instrs[0].reg_bits >> 8) & 63) == 60 &&
                    ((b->instrs[0].reg_bits >> 8) & 63) >= 2;
            }
            if (!gpu_fragment_prepare(program)) { return false; }
            if (!program->export_format && d->textured && !gpu_u32(d->state + 60)) {
                program->direct_texture_export = gpu_fragment_identity_export(program);
            }
            return true;
        }
        pc += c->size;
    }
    return false;
}

static bool gpu_export_color(const uint32_t *words, unsigned format, uint32_t *color)
{
    if (format > 1) { return false; }
    uint32_t rgba = 0;
    for (unsigned ch = 0; ch < 4; ch++) {
        float v = format ? bi_float(words[ch]) :
                  bi_float(bi_half_to_float(words[ch / 2] >> ((ch & 1) * 16)));
        if (!isfinite(v)) { return false; }
        if (v < 0) { v = 0; } if (v > 1) { v = 1; }
        rgba |= (uint32_t)bi_round_even(v * 255.0f) << (ch * 8);
    }
    *color = rgba; return true;
}

static bool gpu_export_half(const uint32_t words[2], uint32_t *color)
{
    return gpu_export_color(words, 0, color);
}

#include "mali-blend.h"

static unsigned gpu_u_order(unsigned x, unsigned y);
static const uint8_t *gpu_u_order_table(void);
static uint32_t gpu_swizzle(uint32_t color, uint32_t format);
#include "mali-texture.h"

static bool gpu_run_fragment_sample(GPUExec *e, const GPUFragmentProgram *program,
                             const uint32_t *texel, const uint8_t *state,
                             uint32_t *color, uint32_t *output,
                             const GPUTexture *texture, float u, float v, unsigned x, unsigned y)
{
    const BIProgram *p = &program->p;
    bool exported = false;
    BIValue regs[64] = {0}, t0 = {0}, t1 = {0};
    bool coverage[64] = {0};
    if (texel && gpu_u32(state + 60)) {
        for (unsigned m = 0; m < 2; m++) {
            unsigned preload = (gpu_u32(state + 60) >> (m * 16)) & 65535;
            if (!preload) { continue; }
            unsigned n = (preload & 15) == 1 ? 1 :
                         (preload & (1u << 9)) ? 2 : 4;
            for (unsigned i = 0; i < n; i++) { regs[m * 4 + i] = bi_value(texel[m * 4 + i]); }
        }
    }
    if (gpu_u32(state + 48) & (1u << 11)) {
        /* Bifrost fragment position: signed 16-bit X and Y in r59. */
        regs[59] = bi_value(x | (y << 16));
    }
    if (gpu_u32(state + 48) & (1u << 7)) {
        regs[60] = bi_value(0xffffffff); coverage[60] = true;
    }
    if (gpu_u32(state + 48) & (1u << 13)) {
        /* Mesa bi_load_sample_id/load_sample_mask_in: r61 low 16 bits are
         * coverage, bits 16:23 are sample ID. Single-sample ID is zero. */
        regs[61] = bi_value(0xffff);
    }
    for (unsigned ci = 0; ci < program->count; ci++) {
        const BIClause *c = &program->clauses[ci];
        unsigned flow = (c->header >> 11) & 7, message = (c->header >> 35) & 31;
        unsigned staging = (c->header >> 18) & 63, messages = 0;
        if ((flow != 0 && flow != 3) ||
            (c->header & (31u | (3u << 5) | (1u << 14))) ||
            (message != 0 && message != 1 && message != 3 && message != 9 && message != 13)) { goto done; }
        BIValue pending = {0}, loaded[4] = {0};
        unsigned loaded_count = 0;
        for (unsigned i = 0; i < c->count; i++) {
            BITuple t = c->instrs[i];
            const GPUFragmentTuple *decoded = &program->decoded[ci][i];
            BIRegs r = decoded->regs, next = decoded->next;
            BIValue fs[4], as[4], f = {0}, a = {0};
            for (unsigned j = 0; j < 4; j++) {
                unsigned src = (t.fma_bits >> (j * 3)) & 7;
                fs[j] = bi_source(src, &r, regs, t0, t1, f, c, p, true);
                if (src < 3 && r.read[src] && coverage[r.r[src]]) { fs[j].valid = false; }
            }
            BIOp fop = decoded->fma;
            if (!fop || !bi_alu(fop, t.fma_bits, true, fs, c->header, &f)) { goto done; }
            bool atest = (t.add_bits & 0xfff00) == 0xc8f00;
            bool blend_op = (t.add_bits & 0xffe00) == 0xca800;
            for (unsigned j = 0; j < 4; j++) {
                unsigned src = (t.add_bits >> (j * 3)) & 7;
                as[j] = bi_source(src, &r, regs, t0, t1, f, c, p, false);
                if (src < 3 && r.read[src] && coverage[r.r[src]] &&
                    !(j == 0 && (atest || blend_op))) { as[j].valid = false; }
            }
            if ((t.add_bits & 0x7c000) == 0x50000) {
                /* Immediate varying 0, center interpolation, two components.
                 * The tiler has already performed perspective correction. */
                unsigned bits = t.add_bits;
                if (!texture || message != 1 || ++messages != 1 ||
                    i + 1 != c->count || ((bits >> 3) & 31) != program->varying_index ||
                    ((bits >> 8) & 3) != 1 || (((bits >> 10) & 15) != 0 && ((bits >> 10) & 15) != 2) ||
                    staging > 62) { goto done; }
                if (((bits >> 10) & 15) == 2 &&
                    (!as[0].valid || (as[0].u >> 16))) { goto done; }
                if (bits & (1u << 19)) {
                    loaded_count = 1;
                    loaded[0] = bi_value(bi_float_to_half(bi_uint(u)) |
                               (uint32_t)bi_float_to_half(bi_uint(v)) << 16);
                } else {
                    loaded_count = 2;
                    loaded[0] = bi_value(bi_uint(u)); loaded[1] = bi_value(bi_uint(v));
                }
            } else if ((t.add_bits & 0xffc00) == 0xd7000) {
                /* Bifrost TEXC: plain 2D texel fetch, four F32 lanes, with
                 * either shared or separate immediate zero indices. The
                 * first staging input packs the level and cube face. */
                uint32_t words[4];
                if (!texture || message != 3 || ++messages != 1 ||
                    i + 1 != c->count || staging > 60 ||
                    !as[0].valid || !as[1].valid || !as[2].valid ||
                    ((t.add_bits >> 6) & 7) == 3 ||
                    !gpu_fragment_fetch_descriptor(as[2].u) ||
                    !regs[staging].valid || coverage[staging] || regs[staging].u ||
                    !gpu_texture_fetch(texture, as[0].u, as[1].u, words)) { goto done; }
                loaded_count = 4;
                for (unsigned k = 0; k < 4; k++) { loaded[k] = bi_value(words[k]); }
            } else if ((t.add_bits & 0xfc000) == 0xd8000 ||
                       (t.add_bits & 0xfc000) == 0x58000) {
                /* Single-level 2D texture/sampler 0. Helpers are not executed. */
                uint32_t sampled[4];
                bool f32 = (t.add_bits & 0xfc000) == 0x58000;
                unsigned n = f32 ? 4 : 2;
                if (!texture || message != 3 || ++messages != 1 ||
                    i + 1 != c->count || staging + n > 64 ||
                    (t.add_bits & ((7u << 6) | (7u << 10))) ||
                    !as[0].valid || !as[1].valid ||
                    !gpu_texture_sample_format(texture, bi_float(as[0].u), bi_float(as[1].u), sampled, f32)) {
                    goto done;
                }
                loaded_count = n;
                for (unsigned k = 0; k < n; k++) { loaded[k] = bi_value(sampled[k]); }
            } else if ((t.add_bits & 0xfff00) == 0xc8f00) {
                if (message != 13 || ++messages != 1 ||
                    !as[0].valid || as[0].u != 0xffffffff || !as[1].valid ||
                    ((t.add_bits >> 6) & 3) == 0) { goto done; }
                /* Alpha compare ALWAYS and disabled depth/stencil were checked
                 * before entry. ATEST preserves the incoming coverage mask. */
                a = pending = as[0];
            } else if ((t.add_bits & 0xffe00) == 0xca800) {
                unsigned n = program->export_format ? 4 : 2;
                if (message != 9 || ++messages != 1 || exported || flow ||
                    i + 1 != c->count || staging + n > 64 ||
                    r.fau != 8 || ((t.add_bits >> 3) & 7) != 4 ||
                    ((t.add_bits >> 6) & 7) != 5 ||
                    !as[0].valid || as[0].u != 0xffffffff) { goto done; }
                uint32_t words[4];
                for (unsigned k = 0; k < n; k++) {
                    if (!regs[staging + k].valid || coverage[staging + k]) { goto done; }
                    words[k] = regs[staging + k].u;
                }
                if (!gpu_export_color(words, program->export_format, color)) { goto done; }
                memcpy(output, words, n * sizeof(*words));
                exported = true;
                /* The ordinary BLEND result register is dead at EOS. */
                a = bi_value(0);
            } else {
                BIOp op = decoded->add;
                if (!op || op == BI_LD_ATTR || op == BI_LEA_ATTR || op == BI_ST_CVT || op == BI_STORE ||
                    !bi_alu(op, t.add_bits, false, as, c->header, &a)) { goto done; }
            }
            if (next.op2 == 2) {
                if (!f.valid) { goto done; }
                unsigned dest = (c->instrs[(i + 1) % c->count].reg_bits >> 14) & 63;
                regs[dest] = f; coverage[dest] = false;
            }
            if (next.op3 == 2) {
                BIValue v = next.fma3 ? f : a;
                if (!v.valid) { goto done; }
                unsigned dest = (c->instrs[(i + 1) % c->count].reg_bits >> 8) & 63;
                regs[dest] = v; coverage[dest] = atest && !next.fma3;
            }
            t0 = f; t1 = a;
        }
        if (!!messages != !!message) { goto done; }
        for (unsigned k = 0; k < loaded_count; k++) {
            regs[staging + k] = loaded[k]; coverage[staging + k] = false;
        }
        if (pending.valid) { regs[staging] = pending; coverage[staging] = true; }
        t0.valid = t1.valid = false;
        e->shader_tuples += c->count;
        if (!flow) { return exported; }
    }
done:
    return false;
}

static inline bool gpu_run_fragment_inputs(GPUExec *e,
                             const GPUFragmentProgram *program,
                             const uint32_t *texel, const uint8_t *state,
                             uint32_t *color, uint32_t *output,
                             const GPUTexture *texture, float u, float v)
{
    return gpu_run_fragment_sample(e, program, texel, state, color, output,
                                   texture, u, v, 0, 0);
}

static inline bool gpu_run_fragment(GPUExec *e, const GPUFragmentProgram *program,
                             const uint32_t *texel, const uint8_t *state,
                             uint32_t *color, uint32_t *output)
{
    return gpu_run_fragment_inputs(e, program, texel, state, color, output, NULL, 0, 0);
}

static int64_t gpu_edge(const GPUTriangle *t, unsigned a, unsigned b,
                         int32_t x, int32_t y)
{
    return (int64_t)(t->x[b] - t->x[a]) * (y - t->y[a]) -
           (int64_t)(t->y[b] - t->y[a]) * (x - t->x[a]);
}

/* Single-sample, fixed-size one-pixel points used for ordered shader stores.
 * No pixel/varying/texture inputs: the program is independently validated and
 * runs only when the point covers a sample. Resource counts alone are not reads. */
static uint32_t gpu_point_tiler(GPUExec *e, const uint8_t *job)
{
    const uint8_t *draw = job + 128;
    uint8_t ctx[192], state[64], viewport[32], position[16];
    uint64_t context = gpu_u64(job + 72);
    e->unsupported_stage = "tiler-draw-configuration";
    /* Index type is still NONE: primitive-restart fields are unused. Vertex
     * attributes were consumed by the vertex stage; fragment instructions in
     * this subset cannot read them, so their pointers are not dereferenced. */
    if (!(job[16] & 1) || !context || (context & 63) ||
        gpu_u32(job + 32) || gpu_u32(job + 36) != 0x28000000 ||
        gpu_u32(job + 40) != 1 || gpu_u64(job + 44) ||
        gpu_u32(job + 52) || gpu_u64(job + 56) ||
        gpu_u32(job + 64) != 0x3f800000 || gpu_u32(job + 68) ||
        gpu_u32(draw) != 0x803 || gpu_u32(draw + 4) || gpu_u64(draw + 8) ||
        gpu_u64(draw + 64) || gpu_u64(draw + 72) || gpu_u64(draw + 80) ||
        gpu_u64(draw + 88) || gpu_u64(draw + 104) || gpu_u64(draw + 120)) { return 0x40; }
    e->unsupported_stage = "tiler-descriptor-memory";
    if (!gpu_memory(e, context, ctx, sizeof(ctx), false) ||
        !gpu_memory(e, gpu_u64(draw + 56), state, sizeof(state), false) ||
        !gpu_memory(e, gpu_u64(draw + 96), viewport, sizeof(viewport), false) ||
        !gpu_memory(e, gpu_u64(draw + 16), position, sizeof(position), false)) { return 0x42; }
    /* Force-late pixel kill/ZS, disabled color export, depth NEVER, no depth or
     * stencil writes. Side effects execute before that late depth rejection. */
    e->unsupported_stage = "point-renderer-state";
    uint32_t props = gpu_u32(state + 16), preload = gpu_u32(state + 48);
    if ((props & ~((255u) | (3u << 12) | (1u << 27))) != 0x00600200 ||
        (((props >> 12) & 3) != 0 && ((props >> 12) & 3) != 2) ||
        gpu_u32(state + 12) || gpu_u64(state + 20) || gpu_u32(state + 28) ||
        gpu_u32(state + 32) != 65535 || gpu_u32(state + 36) ||
        gpu_u32(state + 40) || gpu_u32(state + 44) ||
        (preload & ~((127u << 15) | (1u << 13) | (1u << 7))) ||
        gpu_u32(state + 52) || gpu_u64(state + 56) ||
        (gpu_u32(ctx + 8) & ~0x11fffu)) { return 0x40; }
    e->unsupported_stage = "point-shader-program";
    BIProgram *program = calloc(1, sizeof(*program));
    if (!program) { return 0x40; }
    uint64_t pc = gpu_u64(state);
    bool valid = pc && !(pc & 15) && bi_load_program(e, program, pc, true);
    free(program);
    if (!valid) { return e->fault_status ? 0x42 : 0x40; }
    e->unsupported_stage = "point-position";
    float x = bi_float(gpu_u32(position)), y = bi_float(gpu_u32(position + 4));
    if (!isfinite(x) || !isfinite(y) || fabsf(x) > 32768 || fabsf(y) > 32768 ||
        gpu_u32(position + 8) || gpu_u32(position + 12) != 0x3f800000) { return 0x40; }
    GPUFrame *frame = gpu_tiler_frame(e, context, ctx);
    e->unsupported_stage = "point-frame-storage";
    if (!frame || frame->draws == GPU_MAX_DRAWS ||
        (frame->context && memcmp(ctx, frame->descriptor, sizeof(ctx)))) { return 0x40; }
    GPUDraw *d = calloc(1, sizeof(*d));
    if (!d) { return 0x40; }
    d->stores_only = true;
    d->point_x = (int)floorf(x); d->point_y = (int)floorf(y);
    d->x0 = gpu_u32(viewport + 24); d->y0 = gpu_u32(viewport + 24) >> 16;
    d->x1 = gpu_u32(viewport + 28); d->y1 = gpu_u32(viewport + 28) >> 16;
    if (d->x0 > d->x1 || d->y0 > d->y1) { free(d); return 0x40; }
    memcpy(d->draw, draw, 128); memcpy(d->state, state, 64);
    gpu_tiler_append(e, frame, d, context, ctx);
    return 1;
}

static uint32_t gpu_tiler(GPUExec *e, uint64_t head)
{
    uint8_t job[256], ctx[192], state[64], blend[16], viewport[32];
    e->unsupported_stage = "tiler-pipeline";
    if (!e->pipeline) { return 0x40; }
    e->unsupported_stage = "tiler-job-memory";
    if (!gpu_memory(e, head, job, sizeof(job), false)) { return 0x42; }
    if ((gpu_u32(job + 40) & 255) == 1) { return gpu_point_tiler(e, job); }
    uint8_t *draw = job + 128;
    uint32_t primitive = gpu_u32(job + 40), mode = primitive & 255;
    unsigned vertices = gpu_u32(job + 32) + 1;
    unsigned index_type = (primitive >> 8) & 7;
    unsigned count = index_type ? gpu_u32(job + 52) + 1 : vertices;
    unsigned index_size = index_type >= 1 && index_type <= 3 ? 1u << (index_type - 1) : 0;
    uint64_t context = gpu_u64(job + 72);
    e->unsupported_stage = "tiler-draw-configuration";
    if (!(job[16] & 1) || !context || (context & 63) ||
        gpu_u32(job + 36) != 0x28000000 || !vertices || vertices > 4096 ||
        (mode != 8 && mode != 10 && mode != 12) ||
        (primitive & ~((15u << 26) | (3u << 19) | (3u << 16) | (1u << 15) | (7u << 8) | 255u)) ||
        index_type > 3 || !count || count > GPU_MAX_TRIANGLES * 3 ||
        (index_type && (((primitive >> 19) & 3) || !gpu_u64(job + 56) ||
                        (gpu_u64(job + 56) & (index_size - 1)))) ||
        (!index_type && (gpu_u32(job + 44) ||
                        gpu_u32(job + 52) != vertices - 1 || gpu_u64(job + 56))) ||
        (gpu_u32(draw) & ~0x7e3u) || (gpu_u32(draw) & 3) != 3 ||
        gpu_u32(draw + 4) || gpu_u64(draw + 8) ||
        gpu_u64(draw + 104) || gpu_u64(draw + 120) ||
        count < 3 || (mode == 8 && count % 3)) { return 0x40; }
    if (!gpu_memory(e, context, ctx, sizeof(ctx), false) ||
        !gpu_memory(e, gpu_u64(draw + 56), state, sizeof(state), false) ||
        !gpu_memory(e, gpu_u64(draw + 56) + 64, blend, sizeof(blend), false) ||
        !gpu_memory(e, gpu_u64(draw + 96), viewport, sizeof(viewport), false)) { return 0x42; }
    /* One sample, no depth/stencil/alpha rejection or bias, opaque floating-point
     * export with checked fixed-function blending. Synchronous execution satisfies the
     * shader barrier property; barrier instructions remain unsupported. */
    /* Overdraw alpha hints permit hardware elision of redundant blends.
     * This reference backend always evaluates the checked blend equation. */
    uint32_t properties = gpu_u32(state + 16);
    e->unsupported_stage = "tiler-renderer-state";
    if ((properties & ~0xc9f83bffu) || ((properties >> 8) & 3) != 2 ||
        (((properties >> 12) & 3) != 0 && ((properties >> 12) & 3) != 2) ||
        (gpu_u32(ctx + 8) & ~0x11fffu) ||
        gpu_u32(state + 20) || gpu_u32(state + 24) || gpu_u32(state + 28) ||
        (gpu_u32(state + 32) & ~0x30d0ffffu) != (7u << 24) ||
        (gpu_u32(state + 32) & 65535) != 65535 ||
        (gpu_u32(state + 36) & ~0xc400ffffu) != 0) { return 0x40; }
    e->unsupported_stage = "tiler-blend-configuration";
    if (!gpu_blend_valid(blend)) { return 0x40; }
    uint32_t preloads = gpu_u32(state + 60);
    bool textured = preloads || gpu_u32(state + 8) != 0;
    bool scalar_preload = ((preloads >> 16) & 15) == 1;
    if (textured) {
        e->unsupported_stage = "tiler-texture-preload-configuration";
        /* VAR_TEX uses packed F16 or F32. The second message can instead
         * interpolate one FP16 component into the low half of r4.
         * Ordinary sample location.
         * Skip affects helper lanes; this renderer executes covered samples only.
         * One mip level makes computed and zero LOD equivalent. */
        if (
            !(gpu_u32(state + 8) & 65535) || !(gpu_u32(state + 8) >> 16) ||
            (gpu_u32(state + 8) & 65535) > 8 || (gpu_u32(state + 8) >> 16) > 8 ||
            !(gpu_u32(state + 12) >> 16) || (gpu_u32(state + 12) >> 16) > 32 ||
            gpu_u32(state + 52) || gpu_u32(state + 56) ||
            !gpu_u64(draw + 32) || !gpu_u64(draw + 40) ||
            !gpu_u64(draw + 80) || !gpu_u64(draw + 88)) { return 0x40; }
        for (unsigned m = 0; m < 2; m++) {
            unsigned preload = (preloads >> (m * 16)) & 65535;
            if (!preload) { continue; }
            if (m && scalar_preload) {
                if ((preload & ~(31u << 4)) != 0x201 ||
                    (preloads & 15) != 2) { return 0x40; }
                continue;
            }
            unsigned texture = (preload >> 7) & 3;
            if ((preload & ~(0xc000u | (1u << 9) | (7u << 4) | (3u << 7))) != 2 ||
                texture > 1 || texture >= (gpu_u32(state + 8) & 65535) ||
                texture >= (gpu_u32(state + 8) >> 16)) { return 0x40; }
        }
    }
    GPUFrame *frame = gpu_tiler_frame(e, context, ctx);
    unsigned n = mode == 8 ? count / 3 : count - 2;
    if (!frame) {
        e->unsupported_stage = "tiler-frame-capacity";
        return 0x40;
    }
    if (frame->draws == GPU_MAX_DRAWS ||
        n > GPU_MAX_TRIANGLES - frame->triangles) {
        e->unsupported_stage = "tiler-frame-draw-or-triangle-limit";
        return 0x40;
    }
    if (frame->context && memcmp(ctx, frame->descriptor, sizeof(ctx))) {
        e->unsupported_stage = "tiler-context-changed";
        return 0x40;
    }
    e->unsupported_stage = "tiler-draw-allocation";
    GPUDraw *d = calloc(1, sizeof(*d));
    if (!d) { return 0x40; }
    d->tri = calloc(n, sizeof(*d->tri));
    uint8_t *positions = malloc(vertices * 16);
    uint32_t *indices = index_type ? malloc(count * sizeof(*indices)) : NULL;
    uint32_t result = 0x40;
    if (!d->tri || !positions || (index_type && !indices)) { goto fail; }
    e->unsupported_stage = "tiler-index-buffer";
    for (unsigned i = 0; index_type && i < count; i++) {
        uint8_t raw[4] = {0};
        if (!gpu_memory(e, gpu_u64(job + 56) + (uint64_t)i * index_size,
                        raw, index_size, false)) { result = 0x42; goto fail; }
        int64_t v = (int64_t)gpu_u32(raw) + (int32_t)gpu_u32(job + 44);
        if (v < 0 || v >= vertices) { goto fail; }
        indices[i] = v;
    }
    e->unsupported_stage = "tiler-position-memory";
    if (!gpu_memory(e, gpu_u64(draw + 16), positions, vertices * 16, false)) {
        result = 0x42; goto fail;
    }
    d->x0 = gpu_u32(viewport + 24); d->y0 = gpu_u32(viewport + 24) >> 16;
    d->x1 = gpu_u32(viewport + 28); d->y1 = gpu_u32(viewport + 28) >> 16;
    if (d->x0 > d->x1 || d->y0 > d->y1) { goto fail; }
    BIProgram varying = {0};
    memcpy(varying.draw, draw, 128); memcpy(varying.state, state, 64);
    unsigned varying_index = (gpu_u32(state + 60) >> 4) & 7;
    if (textured && !gpu_u32(state + 60)) {
        GPUFragmentProgram *decoded = calloc(1, sizeof(*decoded));
        memcpy(d->draw, draw, 128); memcpy(d->state, state, 64);
        memcpy(d->blend, blend, 16); d->textured = true;
        if (!decoded) { goto fail; }
        e->unsupported_stage = "tiler-explicit-fragment-program";
        bool valid = gpu_fragment_program(e, d, decoded);
        varying_index = decoded->varying_index;
        valid = valid && decoded->has_varying;
        free(decoded);
        if (!valid) { result = e->fault_status ? 0x42 : 0x40; goto fail; }
    }
    d->textured = textured; d->varying_index = varying_index;
    d->scalar_preload = scalar_preload;
    d->varying_index2 = (preloads >> 20) & (scalar_preload ? 31 : 7);
    /* +/-65536 pixels at 8 fractional bits keeps coordinate differences
     * within 27 signed bits and edge products within signed 64-bit range. */
    e->unsupported_stage = "tiler-position-value";
    for (unsigned i = 0; i < n; i++) {
        GPUTriangle t = {0};
        for (unsigned k = 0; k < 3; k++) {
            unsigned v = mode == 8 ? i * 3 + k : mode == 12 ? (k ? i + k : 0) :
                         i + ((i & 1) && k < 2 ? 1 - k : k);
            if (indices) { v = indices[v]; }
            for (unsigned c = 0; c < 4; c++) {
                float f = bi_float(gpu_u32(positions + v * 16 + c * 4));
                if (!isfinite(f) || (c < 2 && (fabsf(f) > 65536 || f * 256 != truncf(f * 256))) ||
                    (c == 2 && (f < 0 || f > 1)) || (c == 3 && f <= 0)) { goto fail; }
                if (c == 0) { t.x[k] = (int32_t)(f * 256); }
                if (c == 1) { t.y[k] = (int32_t)(f * 256); }
                if (c == 3) { t.reciprocal_w[k] = f; }
            }
            if (textured) {
                for (unsigned m = 0; m < (preloads >> 16 ? 2u : 1u); m++) {
                    e->unsupported_stage = "tiler-varying-attribute";
                    uint64_t address; uint32_t format; unsigned extent;
                    uint8_t uv[8] = {0};
                    if (!bi_attribute(e, &varying, m ? d->varying_index2 : varying_index,
                                      v, 0, true, &address, &format, &extent)) {
                        result = e->fault_status ? 0x42 : 0x40; goto fail;
                    }
                    bool scalar = m && scalar_preload;
                    if (scalar ? format != (199u << 12) :
                        (format & ~16u) != (207u << 12) &&
                        (format & ~16u) != (175u << 12)) { goto fail; }
                    if (!gpu_memory(e, address, uv, extent, false)) { result = 0x42; goto fail; }
                    float u = bi_float(extent <= 4 ? bi_half_to_float(gpu_u32(uv)) : gpu_u32(uv));
                    float w = bi_float(extent <= 4 ? bi_half_to_float(gpu_u32(uv) >> 16) : gpu_u32(uv + 4));
                    if (!isfinite(u) || !isfinite(w)) { goto fail; }
                    if (m) { t.u2[k] = u; t.v2[k] = w; }
                    else { t.u[k] = u; t.v[k] = w; }
                }
            }
        }
        int64_t area = gpu_edge(&t, 0, 1, t.x[2], t.y[2]);
        bool front = (area > 0) == !!(gpu_u32(draw) & 32);
        if (!area || (front && (gpu_u32(draw) & 64)) ||
            (!front && (gpu_u32(draw) & 128))) { continue; }
        if (area < 0) {
            int32_t x = t.x[1], y = t.y[1];
            t.x[1] = t.x[2]; t.y[1] = t.y[2]; t.x[2] = x; t.y[2] = y;
            float f = t.u[1]; t.u[1] = t.u[2]; t.u[2] = f;
            f = t.v[1]; t.v[1] = t.v[2]; t.v[2] = f;
            f = t.u2[1]; t.u2[1] = t.u2[2]; t.u2[2] = f;
            f = t.v2[1]; t.v2[1] = t.v2[2]; t.v2[2] = f;
            f = t.reciprocal_w[1]; t.reciprocal_w[1] = t.reciprocal_w[2]; t.reciprocal_w[2] = f;
        }
        d->tri[d->count++] = t;
    }
    memcpy(d->draw, draw, 128); memcpy(d->state, state, 64); memcpy(d->blend, blend, 16);
    gpu_tiler_append(e, frame, d, context, ctx);
    e->tiler_triangles += d->count;
    free(indices); free(positions); return 1;
fail:
    free(indices); free(positions); free(d->tri); free(d); return result;
}

/* Reference single-sample rasterization. Bounds use pixel centers and fixed
 * 24.8 edges. Normalize winding, then include top/left edges exactly once. */
static inline bool gpu_sample_covered(const GPUTriangle *t, unsigned x, unsigned y)
{
    for (unsigned a = 0; a < 3; a++) {
        unsigned b = (a + 1) % 3;
        int64_t edge = gpu_edge(t, a, b, x * 256 + 128, y * 256 + 128);
        int32_t dx = t->x[b] - t->x[a], dy = t->y[b] - t->y[a];
        if (edge < 0 || (!edge && !(dy < 0 || (dy == 0 && dx > 0)))) { return false; }
    }
    return true;
}

typedef struct GPURasterWrite { uint64_t va, pa; size_t offset, size; } GPURasterWrite;

/* Use the normalized triangle's three half-planes and its axis-aligned
 * bounds to find the clipped tiles which contain geometry. */
static bool gpu_intersect_tiles(GPUTileMap *tiles, const GPUTileMap *enabled,
                                const GPUFrame *frame, unsigned first_x,
                                unsigned last_x, unsigned first_y, unsigned last_y)
{
    unsigned candidates = 0;
    for (const GPUDraw *d = frame->first; d; d = d->next) {
        int left = d->x0 > first_x ? d->x0 : first_x;
        int top = d->y0 > first_y ? d->y0 : first_y;
        int right = d->x1 < last_x - 1 ? d->x1 : last_x - 1;
        int bottom = d->y1 < last_y - 1 ? d->y1 : last_y - 1;
        if (left > right || top > bottom) { continue; }
        if (d->stores_only && d->point_x >= left && d->point_x <= right &&
            d->point_y >= top && d->point_y <= bottom) {
            unsigned x = d->point_x / 16, y = d->point_y / 16;
            if (gpu_tile_enabled(enabled, x, y)) {
                tiles->bits[y][x / 8] |= 1u << (x % 8);
            }
        }
        for (unsigned i = 0; i < d->count; i++) {
            const GPUTriangle *t = &d->tri[i];
            int minx = t->x[0], maxx = minx, miny = t->y[0], maxy = miny;
            for (unsigned j = 1; j < 3; j++) {
                if (t->x[j] < minx) { minx = t->x[j]; }
                if (t->x[j] > maxx) { maxx = t->x[j]; }
                if (t->y[j] < miny) { miny = t->y[j]; }
                if (t->y[j] > maxy) { maxy = t->y[j]; }
            }
            if (minx > (right + 1) * 256 || maxx < left * 256 ||
                miny > (bottom + 1) * 256 || maxy < top * 256) { continue; }
            int x0 = minx > left * 256 ? minx / 4096 : left / 16;
            int y0 = miny > top * 256 ? miny / 4096 : top / 16;
            int x1 = maxx < right * 256 ? maxx / 4096 : right / 16;
            int y1 = maxy < bottom * 256 ? maxy / 4096 : bottom / 16;
            if (x0 > x1 || y0 > y1) { continue; }
            candidates += (x1 - x0 + 1) * (y1 - y0 + 1);
            if (candidates > 1u << 20) { return false; }
            for (int y = y0; y <= y1; y++) {
                for (int x = x0; x <= x1; x++) {
                    if (!gpu_tile_enabled(enabled, x, y) ||
                        gpu_tile_enabled(tiles, x, y)) { continue; }
                    int tile_left = x * 16 > left ? x * 16 : left;
                    int tile_top = y * 16 > top ? y * 16 : top;
                    int tile_right = x * 16 + 15 < right ? x * 16 + 15 : right;
                    int tile_bottom = y * 16 + 15 < bottom ? y * 16 + 15 : bottom;
                    bool intersects = true;
                    for (unsigned a = 0; a < 3; a++) {
                        unsigned b = (a + 1) % 3;
                        int px = t->y[b] > t->y[a] ? tile_left : tile_right + 1;
                        int py = t->x[b] > t->x[a] ? tile_bottom + 1 : tile_top;
                        if (gpu_edge(t, a, b, px * 256, py * 256) < 0) {
                            intersects = false;
                            break;
                        }
                    }
                    if (intersects) { tiles->bits[y][x / 8] |= 1u << (x % 8); }
                }
            }
        }
    }
    return true;
}

static bool gpu_record_raster_write(GPUExec *e, GPURasterWrite *writes,
                                    unsigned *count, unsigned capacity,
                                    uint64_t va, size_t offset, size_t bytes)
{
    while (bytes) {
        size_t page_bytes = 4096 - (va & 4095);
        size_t n = bytes < page_bytes ? bytes : page_bytes;
        uint64_t pa;
        if (*count == capacity || !gpu_validate_write(e, va, n) ||
            !gpu_translate(e, va, true, &pa)) { return false; }
        writes[(*count)++] = (GPURasterWrite){ va, pa, offset, n };
        va += n;
        offset += n;
        bytes -= n;
    }
    return true;
}

/*
 * A format's channel swizzle, decoded once: each output byte is either an
 * input byte (shift) or a constant 0 or 255 (constant, shift -1).
 */
typedef struct GPUSwizzle {
    bool identity;
    bool swap_rb;   /* BGRA <-> RGBA: Android's usual framebuffer */
    int8_t shift[4];
    uint32_t constant;
} GPUSwizzle;

static GPUSwizzle gpu_swizzle_prepare(uint32_t format)
{
    GPUSwizzle sw = { .identity = ((format >> 16) & 4095) == 0x688,
                      .swap_rb = ((format >> 16) & 4095) == 0x60a };
    for (unsigned c = 0; c < 4; c++) {
        unsigned s = (format >> (16 + c * 3)) & 7;
        sw.shift[c] = s < 4 ? s * 8 : -1;
        sw.constant |= s == 5 ? 255u << (c * 8) : 0;
    }
    return sw;
}

static inline uint32_t gpu_swizzle_apply(const GPUSwizzle *sw, uint32_t color)
{
    if (sw->identity) { return color; }
    if (sw->swap_rb) {
        return (color & 0xff00ff00) | ((color >> 16) & 0xff) | ((color & 0xff) << 16);
    }
    uint32_t out = sw->constant;
    for (unsigned c = 0; c < 4; c++) {
        if (sw->shift[c] >= 0) {
            out |= ((color >> sw->shift[c]) & 255) << (c * 8);
        }
    }
    return out;
}

static uint32_t gpu_swizzle(uint32_t color, uint32_t format)
{
    if (((format >> 16) & 4095) == 0x688) { return color; }
    GPUSwizzle sw = gpu_swizzle_prepare(format);
    return gpu_swizzle_apply(&sw, color);
}

/* The u-interleaved order of a pixel within its 16x16 tile, by (y & 15) * 16 + (x & 15) */
static const uint8_t *gpu_u_order_table(void)
{
    static uint8_t table[256];
    static bool ready;
    if (!qatomic_load_acquire(&ready)) {
        for (unsigned i = 0; i < 256; i++) {
            unsigned x = i & 15, y = i >> 4, offset = 0;
            for (unsigned b = 0; b < 4; b++) {
                offset |= (((x ^ y) >> b) & 1) << (2 * b);
                offset |= ((y >> b) & 1) << (2 * b + 1);
            }
            table[i] = offset;
        }
        qatomic_store_release(&ready, true);
    }
    return table;
}

static inline unsigned gpu_u_order(unsigned x, unsigned y)
{
    return gpu_u_order_table()[(y & 15) * 16 + (x & 15)];
}



typedef struct GPUStoreOverlay {
    GPUExec *parent;
    BIProgram *journal;
} GPUStoreOverlay;

static bool gpu_store_read(void *opaque, uint64_t pa, void *data, size_t size, bool write)
{
    GPUStoreOverlay *o = opaque;
    if (write || !o->parent->io(o->parent->opaque, pa, data, size, false)) { return false; }
    for (unsigned i = 0; i < o->journal->store_count; i++) {
        BIStore *s = &o->journal->stores[i];
        for (unsigned j = 0; j < 2; j++) {
            unsigned off = j ? s->first_size : 0;
            unsigned n = j ? s->size - s->first_size : s->first_size;
            if (!n) { continue; }
            uint64_t lo = pa > s->pa[j] ? pa : s->pa[j];
            uint64_t hi = pa + size < s->pa[j] + n ? pa + size : s->pa[j] + n;
            if (lo < hi) { memcpy((uint8_t *)data + lo - pa, s->data + off + lo - s->pa[j], hi - lo); }
        }
    }
    return true;
}

static bool gpu_store_check(void *opaque, uint64_t pa, size_t size, bool write)
{
    GPUStoreOverlay *o = opaque;
    return !o->parent->check || o->parent->check(o->parent->opaque, pa, size, write);
}

static uint32_t gpu_point_fragment(GPUExec *e, const GPUDraw *d, BIProgram *journal)
{
    BIProgram *p = calloc(1, sizeof(*p));
    if (!p) { return 0x40; }
    uint32_t result = 0x40;
    fenv_t host_fp;
    if (feholdexcept(&host_fp)) { free(p); return 0x40; }
    if (fesetround(FE_TONEAREST)) { fesetenv(&host_fp); free(p); return 0x40; }
    memcpy(p->draw, d->draw, 128); memcpy(p->state, d->state, 64);
    p->uniform_count = (gpu_u32(p->state + 48) >> 15) & 127;
    if (p->uniform_count && !gpu_memory(e, gpu_u64(p->draw + 48), p->uniforms,
                                      p->uniform_count * 8, false)) { goto done; }
    p->stores = calloc(BI_MAX_STORES, sizeof(*p->stores));
    if (!p->stores || !bi_load_program(e, p, gpu_u64(p->state), true) ||
        !bi_run_vertex(e, p, 0)) { goto done; }
    if (p->store_count > BI_MAX_STORES - journal->store_count) { goto done; }
    if (!bi_preflight_stores(e, p)) { result = 0x43; goto done; }
    memcpy(journal->stores + journal->store_count, p->stores, p->store_count * sizeof(BIStore));
    journal->store_count += p->store_count;
    e->shader_tuples += p->tuples;
    result = 1;
done:
    if (result == 0x40 && e->fault_status) { result = 0x42; }
    free(p->stores); free(p); fesetenv(&host_fp); return result;
}

/* Side-effect-only render passes have a disabled color writeback. They must
 * execute their covered point shaders without inventing a framebuffer clear
 * or dereferencing the unused output pointer (often zero in stock jobs). */
static uint32_t gpu_store_fragment(GPUExec *e, GPUFrame *frame, const uint8_t *job,
                                   const uint8_t *fb, uint64_t tagged)
{
    uint32_t result = 0x40;
    e->unsupported_stage = "store-framebuffer-configuration";
    uint8_t rt[64], ctx[192];
    BIProgram journal = {0};
    GPUStoreOverlay overlay = {e, &journal};
    GPUExec shader = *e;
    shader.io = gpu_store_read; shader.check = gpu_store_check; shader.opaque = &overlay;
    shader.shader_tuples = 0;
    unsigned width = (gpu_u32(fb + 32) & 65535) + 1;
    unsigned height = (gpu_u32(fb + 32) >> 16) + 1;
    unsigned context_width = (gpu_u32(frame->descriptor + 12) & 65535) + 1;
    unsigned context_height = (gpu_u32(frame->descriptor + 12) >> 16) + 1;
    unsigned x0 = gpu_u32(fb + 36) & 65535, y0 = gpu_u32(fb + 36) >> 16;
    unsigned x1 = gpu_u32(fb + 40) & 65535, y1 = gpu_u32(fb + 40) >> 16;
    unsigned tx0 = (gpu_u32(job + 32) & 4095) * 16;
    unsigned ty0 = ((gpu_u32(job + 32) >> 16) & 4095) * 16;
    unsigned tx1 = ((gpu_u32(job + 36) & 4095) + 1) * 16;
    unsigned ty1 = (((gpu_u32(job + 36) >> 16) & 4095) + 1) * 16;
    /* Keep rejection reasons distinct: a stock capture must identify the
     * unsupported state before we can safely extend the implemented subset. */
    e->unsupported_stage = "store-framebuffer-size";
    if (width > 4096 || height > 4096) { goto done; }
    e->unsupported_stage = "store-framebuffer-extensions";
    if (gpu_u32(fb) || (tagged & 2)) { goto done; }
    e->unsupported_stage = "store-framebuffer-flags";
    if ((gpu_u32(fb + 44) & 0x007fe1ffu) ||
        (gpu_u32(fb + 48) & ~(255u | (3u << 16)))) { goto done; }
    e->unsupported_stage = "store-framebuffer-scissor";
    if (x0 > x1 || y0 > y1 || x1 >= width || y1 >= height) { goto done; }
    e->unsupported_stage = "store-framebuffer-tiles";
    if (tx0 >= tx1 || ty0 >= ty1 || tx0 >= width || ty0 >= height) { goto done; }
    GPUTileMap tile_map;
    const GPUTileMap *enabled = NULL;
    if (gpu_u32(job + 36) & (1u << 31)) {
        unsigned last_x = tx1 < width ? tx1 : width;
        unsigned last_y = ty1 < height ? ty1 : height;
        uint32_t status = gpu_read_tile_map(e, job, &tile_map, (last_x - 1) / 16,
                                            ty0 / 16, (last_y - 1) / 16);
        if (status != 1) { result = status; goto done; }
        enabled = &tile_map;
    }
    e->unsupported_stage = "store-framebuffer-context-size";
    if (width != ((context_width + 15) & ~15u) ||
        height != ((context_height + 15) & ~15u)) { goto done; }
    e->unsupported_stage = "store-framebuffer-memory";
    if (!gpu_memory(e, frame->context, ctx, sizeof(ctx), false) ||
        !gpu_memory(e, (tagged & ~63ULL) + 128, rt, 64, false)) { result = 0x42; goto done; }
    e->unsupported_stage = "store-context-changed";
    if (memcmp(ctx, frame->descriptor, sizeof(ctx))) { goto done; }
    e->unsupported_stage = "store-color-enabled";
    if (gpu_u32(rt + 4) & 1) { goto done; }
    journal.stores = calloc(BI_MAX_STORES, sizeof(*journal.stores));
    if (!journal.stores) { goto done; }
    for (const GPUDraw *d = frame->first; d; d = d->next) {
        e->unsupported_stage = "store-draw-has-color";
        if (!d->stores_only) { goto done; }
        int x = d->point_x, y = d->point_y;
        if (x >= (int)context_width || y >= (int)context_height ||
            x < (int)x0 || y < (int)y0 || x > (int)x1 || y > (int)y1 ||
            x < (int)tx0 || y < (int)ty0 || x >= (int)tx1 || y >= (int)ty1 ||
            x < d->x0 || y < d->y0 || x > d->x1 || y > d->y1 ||
            !gpu_tile_enabled(enabled, x / 16, y / 16)) { continue; }
        e->unsupported_stage = "store-point-shader";
        result = gpu_point_fragment(&shader, d, &journal);
        if (result != 1) { goto done; }
        result = 0x40;
    }
    result = bi_commit_stores(e, &journal) ? 1 : 0x43;
done:
    e->shader_tuples += shader.shader_tuples;
    if (shader.fault_status) {
        e->fault_status = shader.fault_status;
        e->fault_va = shader.fault_va;
        e->fault_extra = shader.fault_extra;
        e->fault_type = shader.fault_type;
    }
    free(journal.stores); gpu_frame_clear(frame); return result;
}

typedef struct GPURasterBounds {
    int x0, y0, x1, y1;
} GPURasterBounds;

static inline GPURasterBounds gpu_raster_bounds(const GPUTriangle *t, const GPUDraw *d,
                                               unsigned first_x, unsigned first_y,
                                               unsigned last_x, unsigned last_y)
{
    int minx = t->x[0], maxx = minx, miny = t->y[0], maxy = miny;
    for (unsigned k = 1; k < 3; k++) {
        if (t->x[k] < minx) { minx = t->x[k]; } if (t->x[k] > maxx) { maxx = t->x[k]; }
        if (t->y[k] < miny) { miny = t->y[k]; } if (t->y[k] > maxy) { maxy = t->y[k]; }
    }
    /* Conservative integer bounds; the edge equations decide coverage. */
    minx = minx < 0 ? 0 : minx / 256; miny = miny < 0 ? 0 : miny / 256;
    maxx = maxx < 0 ? -1 : maxx / 256; maxy = maxy < 0 ? -1 : maxy / 256;
    if (minx < d->x0) { minx = d->x0; } if (miny < d->y0) { miny = d->y0; }
    if (maxx > d->x1) { maxx = d->x1; } if (maxy > d->y1) { maxy = d->y1; }
    if (minx < (int)first_x) { minx = first_x; }
    if (miny < (int)first_y) { miny = first_y; }
    if (maxx >= (int)last_x) { maxx = last_x - 1; }
    if (maxy >= (int)last_y) { maxy = last_y - 1; }
    return (GPURasterBounds){minx, miny, maxx, maxy};
}

static inline float gpu_interpolate_varying(double a, double b, double c,
                                            double sum, const float values[3])
{
    return (float)((a * values[0] + b * values[1] + c * values[2]) / sum);
}

#ifdef MALI_GPU_ACCEL
#include "mali-raster-metal.h"
#endif

/* The pre-frame pass covers its selected tiles before the usual geometry.
 * Execute RGBA8 color shaders using the fragment position ABI. */
static bool gpu_pre_frame(GPUExec *e, const uint8_t *fb, unsigned index,
                          uint8_t *image, unsigned width, unsigned first_x,
                          unsigned last_x, unsigned first_y, unsigned last_y,
                          const GPUTileMap *tiles)
{
    GPUDraw d = {0};
    uint8_t viewport[32];
    uint64_t dcd = gpu_u64(fb + 24);
    e->unsupported_stage = "pre-frame-descriptors";
    if (!dcd || (dcd & 63)) { return false; }
    if (!gpu_memory(e, dcd + index * sizeof(d.draw), d.draw, sizeof(d.draw), false)) {
        return false;
    }
    uint64_t state = gpu_u64(d.draw + 56), vp = gpu_u64(d.draw + 96);
    if (!state || (state & 63) || !vp || (vp & 31) ||
        (gpu_u32(d.draw) & ~0x803u) || gpu_u64(d.draw + 104)) { return false; }
    if (!gpu_memory(e, state, d.state, sizeof(d.state), false) ||
        !gpu_memory(e, state + sizeof(d.state), d.blend, sizeof(d.blend), false) ||
        !gpu_memory(e, vp, viewport, sizeof(viewport), false)) { return false; }
    e->unsupported_stage = "pre-frame-renderer-state";
    unsigned resources = gpu_u32(d.state + 8);
    uint32_t properties = gpu_u32(d.state + 16);
    unsigned preload = gpu_u32(d.state + 48);
    if ((resources != 0 && resources != 0x10001) ||
        (properties & ~0xc9f83bffu) || ((properties >> 8) & 3) != 2 ||
        gpu_u32(d.state + 20) || gpu_u32(d.state + 24) || gpu_u32(d.state + 28) ||
        gpu_u32(d.state + 32) != 0x0700ffffu ||
        (gpu_u32(d.state + 36) & ~0xc400ffffu) ||
        gpu_u32(d.state + 52) || gpu_u64(d.state + 56) ||
        !gpu_blend_valid(d.blend)) { return false; }
    d.textured = resources != 0;
    if (d.textured && !(preload & (1u << 11))) { return false; }

    e->unsupported_stage = "pre-frame-program";
    GPUFragmentProgram *program = calloc(1, sizeof(*program));
    GPUTexture texture = {0};
    bool ok = false;
    if (!program || !gpu_fragment_program(e, &d, program) ||
        program->has_varying) { goto done; }
    e->unsupported_stage = "pre-frame-texture";
    if (d.textured && !gpu_texture_load_index_mode(e, d.draw, 0,
            program->has_texel_fetch && !program->has_filtered_sample, &texture)) {
        goto done;
    }
    e->unsupported_stage = "pre-frame-instructions";
    uint32_t min = gpu_u32(viewport + 24), max = gpu_u32(viewport + 28);
    if (first_x < (min & 65535)) { first_x = min & 65535; }
    if (last_x > (max & 65535) + 1) { last_x = (max & 65535) + 1; }
    if (first_y < (min >> 16)) { first_y = min >> 16; }
    if (last_y > (max >> 16) + 1) { last_y = (max >> 16) + 1; }
#ifdef MALI_GPU_ACCEL
    if (!texture.r16f &&
        gpu_accel_pre_frame(e, &d, program, &texture, image, width, first_x, first_y,
                            last_x, last_y, tiles)) {
        ok = true;
        goto done;
    }
#endif
    unsigned end_tile = (last_x + 15) / 16;
    for (unsigned y = first_y; y < last_y; y++) {
        for (unsigned tile = first_x / 16; tile < end_tile;) {
            unsigned end = gpu_tile_run(tiles, &tile, end_tile, y / 16);
            if (tile == end) { break; }
            unsigned x = tile * 16 > first_x ? tile * 16 : first_x;
            unsigned limit = end * 16 < last_x ? end * 16 : last_x;
            for (; x < limit; x++) {
                uint32_t color, words[4];
                if (!gpu_run_fragment_sample(e, program, NULL, d.state, &color, words,
                                             d.textured ? &texture : NULL, 0, 0, x, y)) {
                    goto done;
                }
                uint8_t *pixel = image + ((size_t)y * width + x) * 4;
                gpu_put32(pixel, ((gpu_u32(d.blend + 8) & 3) == 1 ? color :
                                  gpu_blend_pixel(d.blend, words, gpu_u32(pixel))));
                e->raster_pixels++;
            }
            tile = end;
        }
    }
    ok = true;
done:
    free(program);
    free(texture.pixels);
    return ok;
}

static uint32_t gpu_fragment(GPUExec *e, const uint8_t *job)
{
    uint8_t fb[128], rt[64], ext[64];
    uint64_t crc_base = 0; uint32_t crc_stride = 0;
    uint64_t tagged = gpu_u64(job + 40), base = tagged & ~63ULL;
    if (!(job[16] & 1) || !(tagged & 1) || (tagged & 0x3c)) { return 0x40; }
    if (!gpu_memory(e, base, fb, sizeof(fb), false)) { return 0x42; }
    uint64_t context = gpu_u64(fb + 56);
    if (!context) { return gpu_clear_fragment(e, job); }
    GPUFrame *frame = NULL;
    if (e->pipeline) {
        for (unsigned i = 0; i < GPU_MAX_FRAMES; i++) {
            GPUFrame *f = &e->pipeline->frames[i];
            if (f->context == context && f->tt == e->tt) { frame = f; break; }
        }
    }
    e->unsupported_stage = "fragment-missing-tiler-context";
    if (!frame) { return 0x40; }
    e->unsupported_stage = "fragment-framebuffer-configuration";
    bool stores_only = frame->first != NULL;
    for (const GPUDraw *d = frame->first; d; d = d->next) { stores_only &= d->stores_only; }
    if (stores_only && !(gpu_u32(fb + 48) & (1u << 29))) { return gpu_store_fragment(e, frame, job, fb, tagged); }
    fenv_t host_fp;
    if (feholdexcept(&host_fp)) { gpu_frame_clear(frame); return 0x40; }
    if (fesetround(FE_TONEAREST)) { fesetenv(&host_fp); gpu_frame_clear(frame); return 0x40; }
    uint32_t result = 0x40;
    GPUFragmentProgram *program = NULL;
    GPUTexture texture = {0};
    GPUTexture texture2 = {0};
    BIProgram journal = {0};
    GPUStoreOverlay overlay = {e, &journal};
    GPUExec shader = *e;
    shader.io = gpu_store_read; shader.check = gpu_store_check; shader.opaque = &overlay;
    shader.shader_tuples = 0;
    shader.raster_pixels = 0;
#ifdef MALI_GPU_ACCEL
    shader.accel_pixels = 0;
#endif
    /* The shader copy inherits the entry stage. Propagate its stage at done
     * only when a loader refined it; a guest-memory fault leaves the entry
     * copy behind while e already names the active phase. */
    const char *shader_entry_stage = shader.unsupported_stage;
    uint8_t *image = NULL, *packed = NULL;
    GPURasterWrite *writes = NULL;
    bool framebuffer_locked = false;
    bool keep_tiler = false;
    uint32_t dims = gpu_u32(fb + 32), flags = gpu_u32(fb + 44), control = gpu_u32(fb + 48);
    unsigned width = (dims & 65535) + 1, height = (dims >> 16) + 1;
    unsigned x0 = gpu_u32(job + 32) & 4095, y0 = (gpu_u32(job + 32) >> 16) & 4095;
    unsigned x1 = gpu_u32(job + 36) & 4095, y1 = (gpu_u32(job + 36) >> 16) & 4095;
    uint8_t ctx[192];
    /* Framebuffer control bit 28 appears on UI strips whose render targets
     * are byte-identical to known-good renders (same RGBA8 format word,
     * same geometry rules). No draw, blend or target descriptor changes
     * with it, so it is job management outside the pixel subset. */
    if (width > 4096 || height > 4096) {
        e->unsupported_stage = shader.unsupported_stage = "fragment-framebuffer-dims"; goto done;
    }
    /* Bifrost framebuffer parameters select pre/post frame shaders in word
     * 0. A DCD pointer at byte 24 is unused when all modes are Never. */
    uint32_t frame_modes = gpu_u32(fb);
    if ((frame_modes & ~0x1bu) || (frame_modes & 3) == 3 ||
        ((frame_modes >> 3) & 3) == 3) {
        e->unsupported_stage = shader.unsupported_stage = "fragment-frame-shader-mode"; goto done;
    }
    if ((flags & 0x007fe1ffu) || /* single sample, default edge rule */
        (control & ~((3u << 16) | (1u << 21) | (1u << 28) | (1u << 29) | (3u << 30))) ||
        !!(tagged & 2) != !!(control & (1u << 21))) {
        e->unsupported_stage = shader.unsupported_stage = "fragment-framebuffer-flags"; goto done;
    }
    if (x0 > x1 || y0 > y1 || x1 > (width - 1) / 16 ||
        y1 > (height - 1) / 16 || gpu_u32(fb + 36) ||
        gpu_u32(fb + 40) != dims || gpu_u32(frame->descriptor + 12) != dims) {
        e->unsupported_stage = shader.unsupported_stage = "fragment-framebuffer-tiles"; goto done;
    }
    unsigned first_x = x0 * 16, last_x = (x1 + 1) * 16;
    unsigned first_y = y0 * 16, last_y = (y1 + 1) * 16;
    if (last_x > width) { last_x = width; }
    if (last_y > height) { last_y = height; }
    GPUTileMap tile_map, intersections = {0};
    const GPUTileMap *enabled = NULL;
    if (gpu_u32(job + 36) & (1u << 31)) {
        uint32_t status = gpu_read_tile_map(e, job, &tile_map, x1, y0, y1);
        if (status != 1) { result = status; goto done; }
        enabled = &tile_map;
    }
    if ((frame_modes & 0x12u) &&
        !gpu_intersect_tiles(&intersections, enabled, frame, first_x, last_x, first_y, last_y)) {
        e->unsupported_stage = "fragment-pre-frame-tile-limit";
        goto done;
    }
    if (!gpu_memory(e, context, ctx, sizeof(ctx), false) ||
        !gpu_memory(e, base + 128 + ((tagged & 2) ? 64 : 0), rt, sizeof(rt), false)) { result = 0x42; goto done; }
    if (memcmp(ctx, frame->descriptor, sizeof(ctx))) { goto done; }
    uint32_t format = gpu_u32(rt + 4);
    bool color_write = format & 1;
    bool sparse_write = color_write && !(control & (1u << 29));
    if (!color_write && (control & (3u << 30))) {
        e->unsupported_stage = "fragment-framebuffer-flags"; goto done;
    }
    if (control & (3u << 30)) {
        if (!(tagged & 2)) { goto done; }
        if (!gpu_memory(e, base + 128, ext, sizeof(ext), false)) { result = 0x42; goto done; }
        crc_base = gpu_u64(ext); crc_stride = gpu_u32(ext + 8);
        if (!crc_base || crc_base >= (1ULL << 33) ||
            crc_stride < ((width + 15) / 16) * 8 || (gpu_u32(ext + 12) & (15u << 11)) ||
            (uint64_t)((height + 15) / 16 - 1) * crc_stride + ((width + 15) / 16) * 8 >
                (1ULL << 33) - crc_base) { goto done; }
    }
    uint32_t stride = gpu_u32(rt + 40);
    unsigned block = (format >> 8) & 15;
    uint64_t output = gpu_u64(rt + 32);
    unsigned tile_width = (width + 15) & ~15u;
    if (gpu_u32(rt) != (1u << 26)) { goto done; }
    /* An Intersect preload leaves the previous color of empty tiles intact
     * unless the RT requests clean pixel writeback. */
    const GPUTileMap *write_tiles = enabled;
    if (sparse_write) {
        if (!(frame_modes & 0x12u) &&
            !gpu_intersect_tiles(&intersections, enabled, frame, first_x,
                                 last_x, first_y, last_y)) {
            e->unsupported_stage = "fragment-write-tile-limit";
            goto done;
        }
        write_tiles = &intersections;
    } else if ((frame_modes & 0x12u) && !(frame_modes & 0x9u) && !(format & (1u << 31))) {
        write_tiles = &intersections;
    }
    for (unsigned c = 0; c < 4; c++) {
        if (gpu_u32(rt + 48 + c * 4) != gpu_u32(rt + 48)) { goto done; }
    }
    unsigned rows = block == 1 ? (height + 15) / 16 : height;
    size_t row_size = block == 1 ? tile_width * 64 : width * 4;
    size_t image_size = (size_t)width * height * 4;
    size_t packed_size = rows * row_size;
    size_t crc_row = crc_base ? ((width + 15) / 16) * 8 : 0;
    size_t crc_size = crc_row * ((height + 15) / 16);
    /* Account for page boundaries and fragmented runs in a tile map. */
    unsigned run_overhead = write_tiles ? x1 - x0 + 3 : 2;
    unsigned max_writes = rows * (row_size / 4096 + run_overhead) +
        ((height + 15) / 16) * (crc_row / 4096 + run_overhead), write_count = 0;
    if (color_write) {
        /* Linear subrectangles retain framebuffer-space coordinates with
         * their own pitch. Validate the actual span and final address. */
        size_t write_span = sparse_write && block == 2 ? (last_x - first_x) * 4 : row_size;
        uint64_t write_end = sparse_write && block == 2 ?
            (uint64_t)(last_y - 1) * stride + last_x * 4 :
            (uint64_t)(rows - 1) * stride + row_size;
        keep_tiler = sparse_write && block == 2 && stride < row_size;
        if ((format & ~((1u << 31) | (1u << 15) | (0xfffu << 16))) !=
            (1u | (19u << 3) | (block << 8)) ||
            (block != 1 && block != 2) || stride < write_span ||
            output >= (1ULL << 33) || write_end > (1ULL << 33) - output) { goto done; }
        for (unsigned c = 0; c < 4; c++) {
            if (((format >> (16 + c * 3)) & 7) > 5) { goto done; }
        }
        packed = calloc(1, packed_size + crc_size);
        writes = calloc(max_writes, sizeof(*writes));
        if (!packed || !writes) { goto done; }
    }
    image = malloc(image_size);
    if (!image) { goto done; }
    for (size_t i = 0; i < image_size; i += 4) { gpu_put32(image + i, gpu_u32(rt + 48)); }
    for (unsigned i = 0; i < 2; i++) {
        unsigned mode = (frame_modes >> (i * 3)) & 7;
        if (mode && !gpu_pre_frame(&shader, fb, i, image, width, first_x,
                                  last_x, first_y, last_y,
                                  mode == 2 ? &intersections : enabled)) {
            result = shader.fault_status ? 0x42 : 0x40;
            goto done;
        }
        shader.unsupported_stage = shader_entry_stage;
    }
    journal.stores = calloc(BI_MAX_STORES, sizeof(*journal.stores));
    if (!journal.stores) { goto done; }
    uint64_t samples = 0;
    for (GPUDraw *d = frame->first; d; d = d->next) {
        if (d->stores_only) {
            int x = d->point_x, y = d->point_y;
            if (x < (int)first_x || y < (int)first_y ||
                x >= (int)last_x || y >= (int)last_y ||
                x < d->x0 || x > d->x1 || y < d->y0 || y > d->y1 ||
                !gpu_tile_enabled(enabled, x / 16, y / 16)) { continue; }
            result = gpu_point_fragment(&shader, d, &journal);
            if (result != 1) { goto done; }
            result = 0x40;
            continue;
        }
        e->unsupported_stage = "fragment-program";
        free(program); free(texture.pixels); memset(&texture, 0, sizeof(texture));
        free(texture2.pixels); memset(&texture2, 0, sizeof(texture2));
        program = calloc(1, sizeof(*program));
        if (!program || (gpu_u32(d->state + 48) & (1u << 11)) ||
            !gpu_fragment_program(&shader, d, program) || program->has_texel_fetch) {
            result = shader.fault_status ? 0x42 : 0x40; goto done;
        }
        e->unsupported_stage = "fragment-varying-interface";
        if (d->textured && !gpu_u32(d->state + 60) &&
            (!program->has_varying || program->varying_index != d->varying_index)) {
            goto done;
        }
        e->unsupported_stage = "fragment-texture";
        uint32_t preload = gpu_u32(d->state + 60);
        if (d->textured && (!gpu_texture_load_index(&shader, d->draw, (preload >> 7) & 3, &texture) ||
            (preload >> 16 && !d->scalar_preload &&
             !gpu_texture_load_index(&shader, d->draw, (preload >> 23) & 3, &texture2)))) {
            result = shader.fault_status ? 0x42 : 0x40; goto done;
        }
        e->unsupported_stage = "fragment-shader-execution";
        uint32_t probe[8] = {0}, output_words[4];
        /* Validate even a fully clipped draw before reporting completion. */
        if (!gpu_run_fragment_inputs(&shader, program, d->textured ? probe : NULL, d->state, &d->color, output_words, d->textured ? &texture : NULL, 0, 0)) {
            result = shader.fault_status ? 0x42 : 0x40; goto done;
        }
        /* These shaders consume preloaded texels and fixed draw data only.
         * Adjacent pixels with identical texels reuse the same export. */
        bool reuse_export = !program->has_varying && !program->has_filtered_sample;
        bool opaque = (gpu_u32(d->blend + 8) & 3) == 1;
#ifdef MALI_GPU_ACCEL
        uint32_t pixels;
        if (!d->scalar_preload && !texture.r16f && !texture2.r16f &&
            (gpu_render_draw(e, d, program, &texture, image, width, first_x, first_y,
                            last_x, last_y, enabled, &samples, &pixels) ||
            gpu_accel_fragment_draw(e, d, program, &texture, output_words, image,
                                    width, first_x, first_y, last_x, last_y,
                                    enabled, &samples, &pixels) ||
            gpu_accel_program_draw(e, d, program, &texture, &texture2, image, width,
                                   first_x, first_y, last_x, last_y, enabled, &samples, &pixels))) {
            e->raster_pixels += pixels;
            e->accel_pixels += pixels;
            if (d->textured) { shader.shader_tuples += pixels * program->tuple_count; }
            continue;
        }
#endif
        uint32_t last_sample[8] = {0};
        for (unsigned i = 0; i < d->count; i++) {
            const GPUTriangle *t = &d->tri[i];
            GPURasterBounds bounds = gpu_raster_bounds(t, d, first_x, first_y, last_x, last_y);
            int minx = bounds.x0, miny = bounds.y0, maxx = bounds.x1, maxy = bounds.y1;
            if (minx > maxx || miny > maxy) { continue; }
            samples += (uint64_t)(maxx - minx + 1) * (maxy - miny + 1);
            if (samples > 67108864) { goto done; }
            int64_t edge_row[3], step_x[3], step_y[3], bias[3];
            for (unsigned a = 0; a < 3; a++) {
                unsigned b = (a + 1) % 3;
                int32_t dx = t->x[b] - t->x[a], dy = t->y[b] - t->y[a];
                edge_row[a] = gpu_edge(t, a, b, minx * 256 + 128, miny * 256 + 128);
                bias[a] = !(dy < 0 || (dy == 0 && dx > 0));
                edge_row[a] -= bias[a];
                step_x[a] = -(int64_t)dy * 256; step_y[a] = (int64_t)dx * 256;
            }
            for (int y = miny; y <= maxy; y++) {
                int64_t edges[3] = {edge_row[0], edge_row[1], edge_row[2]};
                for (int x = minx; x <= maxx; x++) {
                    if (edges[0] >= 0 && edges[1] >= 0 && edges[2] >= 0 &&
                        gpu_tile_enabled(enabled, x / 16, y / 16)) {
                        if (d->textured) {
                            /* Edge functions give barycentrics at sample centers.
                             * Position.w is the reciprocal clip W written by the
                             * vertex stage; interpolate UV/W and divide by 1/W. */
                            double a = (double)(edges[1] + bias[1]) * t->reciprocal_w[0];
                            double b = (double)(edges[2] + bias[2]) * t->reciprocal_w[1];
                            double c = (double)(edges[0] + bias[0]) * t->reciprocal_w[2];
                            double sum = a + b + c;
                            float u = gpu_interpolate_varying(a, b, c, sum, t->u);
                            float v = gpu_interpolate_varying(a, b, c, sum, t->v);
                            uint32_t sampled[8] = {0};
                            if (preload >> 16) {
                                float u2 = gpu_interpolate_varying(a, b, c, sum, t->u2);
                                if (d->scalar_preload) {
                                    sampled[4] = bi_float_to_half(bi_uint(u2));
                                } else {
                                    float v2 = gpu_interpolate_varying(a, b, c, sum, t->v2);
                                    if (!gpu_texture_sample_format(&texture2, u2, v2, sampled + 4,
                                                                   !(preload & (1u << 25)))) { goto done; }
                                }
                            }
                            if (program->direct_texture_export && texture.nearest && opaque &&
                                !texture.r16f) {
                                /* Every RGBA8 UNORM value survives FP16 then
                                 * RGBA8 export exactly (exhaustively tested).
                                 * Keep the original channels in this case. */
                                if (!gpu_texture_nearest(&texture, u, v, &d->color)) { goto done; }
                            } else {
                                if (!gpu_texture_sample_format(&texture, u, v, sampled,
                                    preload && !(preload & (1u << 9)))) { goto done; }
                                if (program->direct_texture_export) {
                                    memcpy(output_words, sampled, sizeof(output_words));
                                    if (opaque && !gpu_export_half(sampled, &d->color)) { goto done; }
                                } else if (reuse_export && !memcmp(sampled, last_sample, sizeof(sampled))) {
                                    shader.shader_tuples += program->tuple_count;
                                } else {
                                    if (!gpu_run_fragment_inputs(&shader, program, sampled,
                                        d->state, &d->color, output_words, &texture, u, v)) { goto done; }
                                    if (reuse_export) {
                                        memcpy(last_sample, sampled, sizeof(last_sample));
                                    }
                                }
                            }
                            if (program->direct_texture_export) {
                                shader.shader_tuples += program->tuple_count;
                            }
                        }
                        uint8_t *pixel = image + ((size_t)y * width + x) * 4;
                        gpu_put32(pixel, opaque ? d->color :
                                  gpu_blend_pixel(d->blend, output_words, gpu_u32(pixel)));
                        e->raster_pixels++;
                    }
                    for (unsigned a = 0; a < 3; a++) { edges[a] += step_x[a]; }
                }
                for (unsigned a = 0; a < 3; a++) { edge_row[a] += step_y[a]; }
            }
        }
    }
    if (!color_write) { goto commit; }
    unsigned row_start = block == 1 ? y0 : first_y;
    unsigned row_end = block == 1 ? y1 + 1 : last_y;
    /* Preserve padding only in edge tiles the fragment actually writes. */
    if (block == 1) {
        for (unsigned y = row_start; y < row_end; y++) {
            bool partial_row = y == rows - 1 && (height & 15);
            for (unsigned x = x0; x <= x1;) {
                unsigned end = gpu_tile_run(write_tiles, &x, x1 + 1, y);
                if (x == end) { break; }
                bool partial_column = width != tile_width && end == tile_width / 16;
                if (partial_column || partial_row) {
                    size_t column = x * 1024;
                    size_t offset = (size_t)y * row_size + column;
                    if (!gpu_memory(e, output + (uint64_t)y * stride + column,
                                    packed + offset, (end - x) * 1024, false)) {
                        result = 0x42; goto done;
                    }
                }
                x = end;
            }
        }
    }
    if (block == 2 && ((format >> 16) & 4095) == 0x688) {
        /* Identity RGBA8 in linear memory needs no per-pixel conversion.
         * libc uses the host's native vector copy on Apple Silicon. */
        memcpy(packed, image, image_size);
    } else {
        /* Decode the format and the tile order once, not per pixel */
        GPUSwizzle sw = gpu_swizzle_prepare(format);
        const uint8_t *order = gpu_u_order_table();
        for (unsigned y = first_y; y < last_y; y++) {
            const uint8_t *src = image + (size_t)y * width * 4;
            if (block == 2 && sw.swap_rb) {
                /* A straight loop the compiler vectorizes */
                uint8_t *dst = packed + (size_t)y * width * 4;
                for (unsigned x = first_x; x < last_x; x++) {
                    uint32_t c = gpu_u32(src + x * 4);
                    gpu_put32(dst + x * 4, (c & 0xff00ff00) | ((c >> 16) & 0xff) |
                                           ((c & 0xff) << 16));
                }
            } else if (block == 2) {
                uint8_t *dst = packed + (size_t)y * width * 4;
                for (unsigned x = first_x; x < last_x; x++) {
                    gpu_put32(dst + x * 4, gpu_swizzle_apply(&sw, gpu_u32(src + x * 4)));
                }
            } else {
                size_t row = (size_t)(y / 16) * tile_width * 16;
                const uint8_t *urow = order + (y & 15) * 16;
                for (unsigned x = first_x; x < last_x; x++) {
                    size_t index = row + (x / 16) * 256 + urow[x & 15];
                    gpu_put32(packed + index * 4,
                              gpu_swizzle_apply(&sw, gpu_u32(src + x * 4)));
                }
            }
        }
    }
    /* Capture every physical mapping before commit. Even output aliasing its
     * own PTEs cannot redirect subsequent writes. Keep padding untouched. */
    e->unsupported_stage = "fragment-writeback";
    for (unsigned y = row_start; y < row_end; y++) {
        unsigned tile_y = block == 1 ? y : y / 16;
        for (unsigned x = x0; x <= x1;) {
            unsigned end = gpu_tile_run(write_tiles, &x, x1 + 1, tile_y);
            if (x == end) { break; }
            unsigned unit = block == 1 ? 1024 : 64;
            size_t column = x * unit, limit = end * unit;
            if (limit > row_size) { limit = row_size; }
            if (!gpu_record_raster_write(e, writes, &write_count, max_writes,
                    output + (uint64_t)y * stride + column,
                    (size_t)y * row_size + column, limit - column)) {
                result = 0x43; goto done;
            }
            x = end;
        }
    }
    /* Always store rendered pixels; do not emulate transaction elimination.
     * An all-zero v7 CRC is an invalid signature (Mesa pan_crc_clear_color).
     * Invalidate instead of copying a clear-only signature onto drawn tiles.
     * The exact non-empty hardware CRC polynomial is not modeled. */
    for (unsigned y = y0; crc_base && y <= y1; y++) {
        for (unsigned x = x0; x <= x1;) {
            unsigned end = gpu_tile_run(write_tiles, &x, x1 + 1, y);
            if (x == end) { break; }
            if (!gpu_record_raster_write(e, writes, &write_count, max_writes,
                    crc_base + (uint64_t)y * crc_stride + x * 8,
                    packed_size + y * crc_row + x * 8, (end - x) * 8)) {
                result = 0x43; goto done;
            }
            x = end;
        }
    }
commit:
    if (e->framebuffer_write && write_count) {
        e->framebuffer_write(e->opaque, true);
        framebuffer_locked = true;
    }
    if (!bi_commit_stores(e, &journal)) { result = 0x43; goto done; }
    for (unsigned i = 0; i < write_count; i++) {
        GPURasterWrite *w = &writes[i];
        if (!e->io(e->opaque, w->pa, packed + w->offset, w->size, true)) {
            gpu_bus_fault(e, w->va, w->pa, true, 0xd0); result = 0x43; goto done;
        }
        e->bytes_written += w->size;
    }
    result = 1;
done:
    if (framebuffer_locked) { e->framebuffer_write(e->opaque, false); }
    e->shader_tuples += shader.shader_tuples;
    e->raster_pixels += shader.raster_pixels;
#ifdef MALI_GPU_ACCEL
    e->accel_pixels += shader.accel_pixels;
#endif
    if (shader.fault_status) {
        e->fault_status = shader.fault_status;
        e->fault_va = shader.fault_va;
        e->fault_extra = shader.fault_extra;
        e->fault_type = shader.fault_type;
    }
    if (shader.unsupported_stage && shader.unsupported_stage != shader_entry_stage) {
        e->unsupported_stage = shader.unsupported_stage;
    }
    free(program); free(texture.pixels); free(texture2.pixels);
    free(journal.stores); free(image); free(packed); free(writes);
    fesetenv(&host_fp);
    /* Compact subrectangle jobs read the polygon list. Keep the draws for
     * the next subrectangle and any tiler work appended before full render. */
    if (result == 1 && keep_tiler) { frame->retained = true; }
    else { gpu_frame_clear(frame); }
    return result;
}
#endif
