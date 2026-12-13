/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Ported from a model published under the same licence. */
#ifndef MALI_RASTER_RENDER_H
#define MALI_RASTER_RENDER_H

/* Each edge constrains one endpoint of the row's inclusive sample interval.
 * The span mask excludes extra hardware samples. The visibility query then
 * detects missing samples before the render target is copied back. */
static uint32_t gpu_render_spans(const GPUTriangle *t, GPURasterBounds b,
                                 unsigned x, unsigned y, uint32_t *spans)
{
    GPUMetalTriangle edges;
    gpu_metal_edges(t, &edges, b.x0, b.y0);
    *spans++ = b.y0 - y;
    *spans++ = b.y1 + 1 - y;
    uint32_t pixels = 0;
    for (int j = b.y0; j <= b.y1; j++) {
        int64_t lo = 0, hi = b.x1 - b.x0;
        for (unsigned k = 0; k < 3; k++) {
            int64_t e = edges.edge[k], dx = edges.dx[k];
            if (dx > 0 && e < 0) {
                int64_t first = (-e + dx - 1) / dx;
                if (lo < first) { lo = first; }
            } else if (dx < 0) {
                int64_t last = e < 0 ? -1 : e / -dx;
                if (hi > last) { hi = last; }
            } else if (!dx && e < 0) {
                hi = -1;
            }
            edges.edge[k] += edges.dy[k];
        }
        if (lo > hi) {
            *spans++ = 0;
        } else {
            unsigned first = b.x0 - x + lo, end = b.x0 - x + hi + 1;
            *spans++ = first | (end << 16);
            pixels += end - first;
        }
    }
    return pixels;
}

/* Keep native sampling inside the fragment subset with finite half exports
 * and bounded sensitivity to filter precision. CPU validation covers routing
 * and modifiers. The linearized IR lets us check each value before slot reuse. */
static bool gpu_render_half_program(const GPUMetalProgramCode *code, const uint32_t *constants)
{
    float magnitude[256] = {0}, sensitivity[256] = {0};
    unsigned levels[256] = {0};
    for (unsigned i = 0; i < code->constant_count; i++) {
        uint32_t word = constants[i];
        float a = bi_float(bi_half_to_float(word));
        float b = bi_float(bi_half_to_float(word >> 16));
        magnitude[128 + i] = isfinite(a) && isfinite(b) ? fmaxf(fabsf(a), fabsf(b)) : INFINITY;
    }
    for (unsigned i = 0; i < code->op_count; i++) {
        GPUMetalFragmentOp op = code->ops[i];
        unsigned a = op.src & 255, b = (op.src >> 8) & 255, c = (op.src >> 16) & 255;
        float limit, gain;
        switch (op.op) {
        case GPU_F_PRELOAD:
            if (i || op.bits) { return false; }
            magnitude[op.dst] = magnitude[op.dst + 1] = 1;
            sensitivity[op.dst] = sensitivity[op.dst + 1] = 1;
            continue;
        case GPU_F_HADD:
            limit = magnitude[a] + magnitude[b];
            gain = sensitivity[a] + sensitivity[b];
            break;
        case GPU_F_HFMA:
            if (a < 128 && b < 128) { return false; }
            limit = magnitude[a] * magnitude[b] + magnitude[c];
            gain = sensitivity[a] * magnitude[b] + magnitude[a] * sensitivity[b] + sensitivity[c];
            break;
        case GPU_F_ATEST:
            if (a < 128 || constants[a - 128] != UINT32_MAX) { return false; }
            continue;
        case GPU_F_EXPORT:
            return i + 1 == code->op_count && !op.bits &&
                   isfinite(magnitude[a]) && isfinite(magnitude[b]);
        default:
            return false;
        }
        if (!isfinite(limit) || limit > 8 || !isfinite(gain) || gain > 2) { return false; }
        unsigned depth = levels[a] > levels[b] ? levels[a] : levels[b];
        if (op.op == GPU_F_HFMA && levels[c] > depth) { depth = levels[c]; }
        if (gain && ++depth > 1) { return false; }
        levels[op.dst] = depth;
        magnitude[op.dst] = limit;
        sensitivity[op.dst] = gain;
    }
    return false;
}

typedef struct GPURenderLowering {
    const GPUFragmentProgram *program;
    const GPUDraw *draw;
} GPURenderLowering;

static bool gpu_render_lower(const void *opaque, GPUMetalProgramCode *code)
{
    const GPURenderLowering *input = opaque;
    GPUFragmentIR *ir = calloc(1, sizeof(*ir));
    if (!ir) { return false; }
    ir->uniform_words = ir->constant_count = input->program->p.uniform_count * 2;
    bool ok = gpu_fragment_lower(ir, input->program, input->draw) &&
              ir->count <= GPU_RENDER_MAX_OPS;
    for (unsigned i = 0; ok && i < ir->count; i++) {
        unsigned op = ir->ops[i].op;
        ok = op == GPU_F_PRELOAD || op == GPU_F_HADD || op == GPU_F_HFMA ||
             op == GPU_F_ATEST || op == GPU_F_EXPORT;
    }
    if (ok) {
        code->op_count = ir->count;
        code->constant_count = ir->constant_count;
        memcpy(code->ops, ir->ops, ir->count * sizeof(*ir->ops));
        memcpy(code->constants, ir->constants, ir->constant_count * sizeof(*ir->constants));
    }
    free(ir);
    return ok;
}

static bool gpu_render_draw(GPUExec *e, const GPUDraw *d,
                             const GPUFragmentProgram *program, const GPUTexture *texture,
                             uint8_t *image, unsigned width, unsigned first_x, unsigned first_y,
                             unsigned last_x, unsigned last_y, const GPUTileMap *tiles,
                             uint64_t *samples, uint32_t *pixels)
{
    enum { MAX_TRIANGLES = 64 };
    if (!e->metal || !d->count || d->count > MAX_TRIANGLES || tiles) { return false; }

    GPUMetalRender draw = {.color = d->color};
    uint32_t flags = gpu_u32(d->blend), equation = gpu_u32(d->blend + 4);
    if ((gpu_u32(d->blend + 8) & 3) != 1) {
        /* These equations map directly to Metal's independent RGB/alpha factors. */
        if (!d->textured || (flags & 0x100)) { return false; }
        if (equation == 0xf0d32d32u) {
            draw.blend = GPU_RENDER_PREMULTIPLIED;
        } else if (equation == 0xf0503503u) {
            draw.blend = GPU_RENDER_STRAIGHT;
        } else {
            return false;
        }
    }

    bool nearest = d->textured && texture->nearest;
    if (d->textured) {
        uint32_t preload = gpu_u32(d->state + 60);
        if ((preload >> 16) ||
            (preload && !(preload & (1u << 9)))) { return false; }
        if (!nearest && (texture->width > 256 || texture->height > 256)) { return false; }
        draw.texture = (GPUMetalTexture){
            .width = texture->width, .height = texture->height, .order = texture->order,
            .swizzle = texture->swizzle, .wrap_s = texture->wrap_s, .wrap_t = texture->wrap_t,
            .flags = nearest,
        };
    }

    GPURasterBounds bounds[MAX_TRIANGLES];
    unsigned visible[MAX_TRIANGLES], count = 0;
    unsigned x0 = last_x, y0 = last_y, x1 = first_x, y1 = first_y;
    uint64_t candidates = 0;
    size_t span_count = 0;
    for (unsigned i = 0; i < d->count; i++) {
        GPURasterBounds b = gpu_raster_bounds(&d->tri[i], d, first_x, first_y, last_x, last_y);
        if (b.x0 > b.x1 || b.y0 > b.y1) { continue; }
        unsigned rows = b.y1 - b.y0 + 1;
        candidates += (uint64_t)rows * (b.x1 - b.x0 + 1);
        span_count += rows + 2;
        if ((unsigned)b.x0 < x0) { x0 = b.x0; }
        if ((unsigned)b.y0 < y0) { y0 = b.y0; }
        if ((unsigned)b.x1 + 1 > x1) { x1 = b.x1 + 1; }
        if ((unsigned)b.y1 + 1 > y1) { y1 = b.y1 + 1; }
        visible[count] = i;
        bounds[count++] = b;
    }
    if (!count || *samples + candidates > 67108864) { return false; }
    draw.width = x1 - x0;
    draw.height = y1 - y0;
    size_t area = (size_t)draw.width * draw.height;
    if (area < (d->textured ? 2048 : 65536) || area > candidates * 2) { return false; }
    GPUMetalProgram *native = NULL;
    uint32_t constants[GPU_FRAGMENT_MAX_CONSTANTS];
    if (d->textured && !program->direct_texture_export) {
        uint32_t preload = gpu_u32(d->state + 60), state = gpu_u32(d->state + 48);
        unsigned uniforms = program->p.uniform_count * 2;
        if (!preload || uniforms >= GPU_FRAGMENT_MAX_CONSTANTS || program->export_format ||
            program->has_varying || program->has_filtered_sample) { return false; }
        GPURenderLowering input = {.program = program, .draw = d};
        native = gpu_metal_get_program(e->metal, program->clauses,
                                       program->count * sizeof(*program->clauses),
                                       preload, state, gpu_render_lower, &input);
        if (!native) { return false; }
        const GPUMetalProgramCode *code = gpu_metal_program_code(native);
        memcpy(constants, code->constants, code->constant_count * sizeof(*constants));
        memcpy(constants, program->p.uniforms, uniforms * sizeof(*constants));
        if (!gpu_render_half_program(code, constants)) { return false; }
    }
    GPUMetalVertex vertices[MAX_TRIANGLES * 3];
    size_t axes_per_triangle = nearest ? draw.width + draw.height : 0;
    uint32_t *spans = malloc((span_count + count * axes_per_triangle) * sizeof(*spans));
    if (!spans) { return false; }
    uint32_t *axes = spans + span_count;
    unsigned offset = 0;
    uint32_t expected = 0;
    bool ok = false;
    for (unsigned i = 0; i < count; i++) {
        const GPUTriangle *t = &d->tri[visible[i]];
        if (nearest) {
            GPUMetalTriangle edges;
            gpu_metal_edges(t, &edges, x0, y0);
            int exponent;
            if (t->reciprocal_w[0] != t->reciprocal_w[1] ||
                t->reciprocal_w[0] != t->reciprocal_w[2] ||
                frexpf(t->reciprocal_w[0], &exponent) != 0.5f ||
                !gpu_metal_axis(t, &edges, t->u, true, x0, draw.width, texture->wrap_s,
                                texture->width, texture->unnormalized, axes + i * axes_per_triangle) ||
                !gpu_metal_axis(t, &edges, t->v, false, y0, draw.height, texture->wrap_t,
                                texture->height, texture->unnormalized,
                                axes + i * axes_per_triangle + draw.width)) { goto done; }
        }
        for (unsigned k = 0; k < 3; k++) {
            float x = ((float)t->x[k] * 0x1p-8f - x0) * 2 / draw.width - 1;
            float y = 1 - ((float)t->y[k] * 0x1p-8f - y0) * 2 / draw.height;
            float w = 1, u = 0, v = 0;
            if (d->textured && !nearest) {
                float rw = t->reciprocal_w[k];
                if (rw < 0.25f || rw > 4.0f) { goto done; }
                w = 1 / rw;
                u = t->u[k];
                v = t->v[k];
                if (texture->unnormalized) {
                    u /= texture->width;
                    v /= texture->height;
                }
                if (fabsf(u) > 4 || fabsf(v) > 4) { goto done; }
            }
            vertices[i * 3 + k] = (GPUMetalVertex){x, y, w, u, v, offset, i * axes_per_triangle};
        }
        expected += gpu_render_spans(t, bounds[i], x0, y0, spans + offset);
        offset += bounds[i].y1 - bounds[i].y0 + 3;
    }
    ok = expected && gpu_metal_render(e->metal, &draw, vertices, count * 3, spans, span_count,
                                      axes, count * axes_per_triangle, texture->pixels,
                                      image + ((size_t)y0 * width + x0) * 4, width * 4,
                                      native, native ? constants : NULL, expected);
    if (ok) {
        *samples += candidates;
        *pixels = expected;
        e->metal_render_pixels += expected;
    }
done:
    free(spans);
    return ok;
}
#endif
