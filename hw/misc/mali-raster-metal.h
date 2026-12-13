/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Ported from a model published under the same licence. */
#ifndef MALI_RASTER_METAL_H
#define MALI_RASTER_METAL_H

#include "mali-raster-fragment-ir.h"

/* Sample the reference coordinate function once per axis for affine
 * rectangles. The exactness guard proves that each covered sample's
 * barycentric numerator and denominator are exactly representable in double.
 * This also makes the float conversion at nearest-texel boundaries identical.
 * With size zero, retain the raw coordinate for the fragment evaluator. */
static bool gpu_metal_axis(const GPUTriangle *t, const GPUMetalTriangle *edges,
                           const float uv[3], bool horizontal,
                           unsigned start, unsigned count,
                           unsigned wrap, unsigned size, bool unnormalized,
                           uint32_t *axis)
{
    const int32_t *pos = horizontal ? t->x : t->y;
    unsigned a = 0, b = 1;
    if (uv[0] != uv[1] || uv[0] != uv[2]) {
        unsigned c;
        for (c = 0; c < 3; c++) {
            a = (c + 1) % 3;
            b = (c + 2) % 3;
            if (pos[a] == pos[c] && uv[a] == uv[c] && pos[a] != pos[b]) {
                break;
            }
        }
        if (c == 3) { return false; }
    } else {
        if (pos[a] == pos[b]) { b = 2; }
    }
    int64_t q[3];
    uint64_t common = 0, edge_common = 0;
    for (unsigned k = 0; k < 3; k++) {
        if (!size && bi_uint(uv[k]) == 0x80000000u) { return false; }
        double scaled = (double)uv[k] * 0x1p24;
        if (fabs(scaled) > 0x1p30 || scaled != trunc(scaled)) { return false; }
        q[k] = (int64_t)scaled;
        common |= (uint64_t)q[k];
        int64_t dx = edges->dx[k], dy = edges->dy[k];
        unsigned bias = !(dx > 0 || (dx == 0 && dy > 0));
        edge_common |= (uint64_t)(edges->edge[k] + bias) | (uint64_t)dx | (uint64_t)dy;
    }
    unsigned fraction = 24;
    if (common) {
        unsigned shift = __builtin_ctzll(common);
        if (shift > fraction) { shift = fraction; }
        fraction -= shift;
        for (unsigned k = 0; k < 3; k++) { q[k] /= INT64_C(1) << shift; }
    }
    int64_t max = llabs(q[0]);
    if (llabs(q[1]) > max) { max = llabs(q[1]); }
    if (llabs(q[2]) > max) { max = llabs(q[2]); }
    int64_t area = gpu_edge(t, 0, 1, t->x[2], t->y[2]);
    if (!edge_common || (double)(area >> __builtin_ctzll(edge_common)) * max >= 0x1p53) {
        return false;
    }
    int64_t length = pos[b] - pos[a];
    if (!length || fabs((double)length) * max >= 0x1p53) { return false; }
    for (unsigned i = 0; i < count; i++) {
        int64_t delta = (start + i) * 256 + 128 - (int64_t)pos[a];
        int64_t numerator = q[a] * (length - delta) + q[b] * delta;
        /* Coordinates outside the triangle bounds are unused. Clamp the
         * location to the axis interval to keep the proof local to it. */
        float coord;
        if ((length > 0 && delta <= 0) || (length < 0 && delta >= 0)) {
            coord = uv[a];
        } else if ((length > 0 && delta >= length) || (length < 0 && delta <= length)) {
            coord = uv[b];
        } else {
            coord = (float)ldexp((double)numerator / length, -(int)fraction);
        }
        if (size) {
            unsigned texel = gpu_texture_coordinate(coord, wrap, size, unnormalized);
            axis[i] = texel < size ? texel : wrap == 8 ? 0 : size - 1;
        } else {
            axis[i] = bi_uint(coord);
        }
    }
    return true;
}

static void gpu_metal_edges(const GPUTriangle *t, GPUMetalTriangle *out,
                            unsigned x, unsigned y)
{
    for (unsigned a = 0; a < 3; a++) {
        unsigned b = (a + 1) % 3;
        int32_t dx = t->x[b] - t->x[a], dy = t->y[b] - t->y[a];
        out->edge[a] = gpu_edge(t, a, b, x * 256 + 128, y * 256 + 128) -
                       !(dy < 0 || (dy == 0 && dx > 0));
        out->dx[a] = -(int64_t)dy * 256;
        out->dy[a] = (int64_t)dx * 256;
    }
}

#include "mali-raster-render.h"

static bool gpu_metal_fragment_draw(GPUExec *e, const GPUDraw *d,
                                    const GPUFragmentProgram *program,
                                    const GPUTexture *texture,
                                    const uint32_t *words, uint8_t *image,
                                    unsigned width, unsigned first_x, unsigned first_y,
                                    unsigned last_x, unsigned last_y,
                                    const GPUTileMap *enabled, uint64_t *samples,
                                    uint32_t *pixels)
{
    if (!e->metal || !d->count || d->count > 2) { return false; }
    bool opaque = (gpu_u32(d->blend + 8) & 3) == 1;
    uint32_t equation = gpu_u32(d->blend + 4);
    GPUMetalDraw draw = {.color = d->color, .tile_map = enabled != NULL};
    if (d->textured) {
        unsigned preload = gpu_u32(d->state + 60);
        if (!program->direct_texture_export || !texture->nearest ||
            (!opaque && (equation != 0xf0d32d32u || (gpu_u32(d->blend) & 0x100) ||
                         (preload && !(preload & (1u << 9)))))) {
            return false;
        }
        draw.mode = opaque ? GPU_METAL_TEXTURE : GPU_METAL_PREMULTIPLIED;
        draw.texture_width = texture->width;
        draw.order = texture->order;
        draw.swizzle = texture->swizzle;
    } else if (!opaque) {
        /* An independent lookup per channel handles all equations whose
         * RGB output does not depend on the previous pixel's alpha. */
        if (((equation >> 8) & 7) == 6 && (equation >> 28 & 7)) { return false; }
        draw.mode = GPU_METAL_CONSTANT_BLEND;
    }

    unsigned x0 = last_x, y0 = last_y, x1 = first_x, y1 = first_y;
    unsigned visible[2];
    uint64_t count = *samples;
    for (unsigned i = 0; i < d->count; i++) {
        GPURasterBounds bounds = gpu_raster_bounds(&d->tri[i], d, first_x, first_y, last_x, last_y);
        int minx = bounds.x0, miny = bounds.y0, maxx = bounds.x1, maxy = bounds.y1;
        if (minx > maxx || miny > maxy) { continue; }
        count += (uint64_t)(maxx - minx + 1) * (maxy - miny + 1);
        if (minx < (int)x0) { x0 = minx; }
        if (miny < (int)y0) { y0 = miny; }
        if (maxx + 1 > (int)x1) { x1 = maxx + 1; }
        if (maxy + 1 > (int)y1) { y1 = maxy + 1; }
        visible[draw.count++] = i;
    }
    if (!draw.count || count > 67108864) { return false; }
    draw.x = x0;
    draw.y = y0;
    draw.width = x1 - x0;
    draw.height = y1 - y0;
    size_t area = (size_t)draw.width * draw.height;
    unsigned min_area = draw.mode == GPU_METAL_SOLID ? 65536 : 2048;
    if (area < min_area || area > (count - *samples) * 2) { return false; }

    /* At most four axes of up to 4096 pixels each. Allocate only after
     * rejecting draws smaller than a Metal dispatch can amortize. */
    uint32_t *axes = d->textured ? malloc(4 * (draw.width > draw.height ? draw.width : draw.height) * sizeof(*axes)) : NULL;
    if (d->textured && !axes) { return false; }
    size_t axis_count = 0;
    uint32_t lookup[4 * 256];
    const uint32_t *lookup_data = NULL;
    bool done = false;
    for (unsigned i = 0; i < draw.count; i++) {
        const GPUTriangle *t = &d->tri[visible[i]];
        GPUMetalTriangle *out = &draw.triangles[i];
        gpu_metal_edges(t, out, x0, y0);
        if (!axes) { continue; }
        int exponent;
        if (t->reciprocal_w[0] != t->reciprocal_w[1] ||
            t->reciprocal_w[0] != t->reciprocal_w[2] ||
            frexpf(t->reciprocal_w[0], &exponent) != 0.5f) { goto done; }
        out->u_offset = axis_count;
        if (gpu_metal_axis(t, out, t->u, true, x0, draw.width, texture->wrap_s,
                           texture->width, texture->unnormalized, axes + axis_count)) {
            axis_count += draw.width;
        } else if (gpu_metal_axis(t, out, t->u, false, y0, draw.height, texture->wrap_s,
                                  texture->width, texture->unnormalized, axes + axis_count)) {
            out->u_axis = 1;
            axis_count += draw.height;
        } else { goto done; }
        out->v_offset = axis_count;
        if (gpu_metal_axis(t, out, t->v, false, y0, draw.height, texture->wrap_t,
                           texture->height, texture->unnormalized, axes + axis_count)) {
            out->v_axis = 1;
            axis_count += draw.height;
        } else if (gpu_metal_axis(t, out, t->v, true, x0, draw.width, texture->wrap_t,
                                  texture->height, texture->unnormalized, axes + axis_count)) {
            axis_count += draw.width;
        } else { goto done; }
    }
    if (draw.mode == GPU_METAL_CONSTANT_BLEND) {
        lookup_data = lookup;
        for (unsigned v = 0; v < 256; v++) {
            uint32_t result = gpu_blend_pixel(d->blend, words, v * 0x01010101u);
            for (unsigned c = 0; c < 4; c++) { lookup[c * 256 + v] = (result >> (c * 8)) & 255; }
        }
    } else if (draw.mode == GPU_METAL_PREMULTIPLIED) {
        lookup_data = lookup;
        for (unsigned v = 0; v < 256; v++) {
            uint16_t half = bi_float_to_half(bi_uint(v / 255.0f));
            lookup[v] = (uint32_t)(bi_float(bi_half_to_float(half)) * 0x1p18f);
        }
    }
    done = gpu_metal_draw(e->metal, &draw, image + ((size_t)y0 * width + x0) * 4,
                          width * 4, texture->pixels, (size_t)texture->width * texture->height * 4,
                          axes, axis_count * sizeof(*axes), enabled, lookup_data, pixels);
    if (done) { *samples = count; }
done:
    free(axes);
    return done;
}

static bool gpu_metal_submit_program(GPUExec *e, const GPUDraw *d,
                                     const GPUFragmentProgram *program,
                                     const GPUMetalDraw *draw,
                                     const GPUTexture *texture, const GPUTexture *texture2,
                                     const GPUMetalTriangle *triangles,
                                     const uint32_t *varyings, size_t varying_count,
                                     const GPUTileMap *tiles,
                                     uint8_t *image, unsigned width, uint32_t *pixels)
{
    GPUFragmentIR *ir = calloc(1, sizeof(*ir));
    if (!ir) { return false; }
    bool ok = false;
    if (gpu_fragment_lower(ir, program, d)) {
        GPUMetalFragment fragment = {
            .op_count = ir->count, .flags = gpu_u32(d->blend),
            .equation = gpu_u32(d->blend + 4), .opaque = (gpu_u32(d->blend + 8) & 3) == 1,
        };
        const uint8_t *data[2] = {0};
        unsigned offset = 0;
        const GPUTexture *textures[] = {texture, texture2};
        for (unsigned m = 0; m < 2; m++) {
            const GPUTexture *t = textures[m];
            if (!t || !t->pixels) { continue; }
            fragment.texture[m] = (GPUMetalTexture){
                offset, t->width, t->height, t->order, t->swizzle, t->wrap_s, t->wrap_t,
                t->nearest | (t->unnormalized << 1),
            };
            offset += t->width * t->height;
            data[m] = t->pixels;
        }
        ok = gpu_metal_shade(e->metal, draw, &fragment, ir->ops, ir->constants,
                            ir->constant_count, data, varyings, varying_count, triangles,
                            tiles, image + ((size_t)draw->y * width + draw->x) * 4,
                            width * 4, pixels);
    }
    free(ir);
    return ok;
}

static bool gpu_metal_varyings(const GPUTriangle *t, GPUMetalTriangle *out,
                               const GPUMetalDraw *draw, unsigned sets,
                               uint32_t **buffer, size_t *used, size_t *capacity)
{
    if (!sets) { return true; }
    unsigned width = out->maxx - out->minx + 1, height = out->maxy - out->miny + 1;
    unsigned x = draw->x + out->minx, y = draw->y + out->miny;
    GPUMetalTriangle origin = *out;
    int64_t bias[3];
    for (unsigned k = 0; k < 3; k++) {
        origin.edge[k] += out->dx[k] * out->minx + out->dy[k] * out->miny;
        bias[k] = !(out->dx[k] > 0 || (out->dx[k] == 0 && out->dy[k] > 0));
    }
    int exponent;
    bool affine = t->reciprocal_w[0] == t->reciprocal_w[1] &&
                  t->reciprocal_w[0] == t->reciprocal_w[2] &&
                  frexpf(t->reciprocal_w[0], &exponent) == 0.5f;
    const float *u[] = {t->u, t->u2}, *v[] = {t->v, t->v2};
    for (unsigned m = 0; m < sets; m++) {
        size_t axes = width + height;
        size_t needed = *used + axes;
        if (needed > *capacity) {
            uint32_t *next = realloc(*buffer, needed * sizeof(**buffer));
            if (!next) { return false; }
            *buffer = next;
            *capacity = needed;
        }
        uint32_t *data = *buffer + *used;
        if (affine && gpu_metal_axis(t, &origin, u[m], true, x, width, 0, 0, false, data) &&
            gpu_metal_axis(t, &origin, v[m], false, y, height, 0, 0, false, data + width)) {
            out->varying[m] = *used | 0x80000000u;
            *used += axes;
            continue;
        }

        // Upload the reference barycentrics for nonseparable or perspective
        // inputs. Bound the staging memory even for a large, overlapping draw.
        needed = *used + 2 * (size_t)width * height;
        if (needed > (64u << 20) / sizeof(**buffer)) { return false; }
        if (needed > *capacity) {
            uint32_t *next = realloc(*buffer, needed * sizeof(**buffer));
            if (!next) { return false; }
            *buffer = next;
            *capacity = needed;
            data = next + *used;
        }
        out->varying[m] = *used;
        *used = needed;
        int64_t row[3] = {origin.edge[0], origin.edge[1], origin.edge[2]};
        for (unsigned j = 0; j < height; j++) {
            int64_t edge[3] = {row[0], row[1], row[2]};
            for (unsigned i = 0; i < width; i++) {
                uint32_t ubits = 0, vbits = 0;
                if (edge[0] >= 0 && edge[1] >= 0 && edge[2] >= 0) {
                    double a = (double)(edge[1] + bias[1]) * t->reciprocal_w[0];
                    double b = (double)(edge[2] + bias[2]) * t->reciprocal_w[1];
                    double c = (double)(edge[0] + bias[0]) * t->reciprocal_w[2];
                    double sum = a + b + c;
                    ubits = bi_uint(gpu_interpolate_varying(a, b, c, sum, u[m]));
                    vbits = bi_uint(gpu_interpolate_varying(a, b, c, sum, v[m]));
                }
                *data++ = ubits;
                *data++ = vbits;
                for (unsigned k = 0; k < 3; k++) { edge[k] += out->dx[k]; }
            }
            for (unsigned k = 0; k < 3; k++) { row[k] += out->dy[k]; }
        }
    }
    return true;
}

static bool gpu_metal_program_draw(GPUExec *e, const GPUDraw *d,
                                   const GPUFragmentProgram *program,
                                   const GPUTexture *texture, const GPUTexture *texture2,
                                   uint8_t *image, unsigned width, unsigned first_x,
                                   unsigned first_y, unsigned last_x, unsigned last_y,
                                   const GPUTileMap *tiles, uint64_t *samples, uint32_t *pixels)
{
    enum { MAX_TRIANGLES = 64 };
    if (!e->metal || !d->count || d->count > MAX_TRIANGLES) { return false; }
    GPUMetalTriangle triangles[MAX_TRIANGLES] = {0};
    GPURasterBounds bounds[MAX_TRIANGLES];
    unsigned visible[MAX_TRIANGLES];
    GPUMetalDraw draw = {.x = last_x, .y = last_y, .tile_map = tiles != NULL};
    unsigned end_x = first_x, end_y = first_y;
    uint64_t count = 0;
    for (unsigned i = 0; i < d->count; i++) {
        GPURasterBounds b = gpu_raster_bounds(&d->tri[i], d, first_x, first_y, last_x, last_y);
        if (b.x0 > b.x1 || b.y0 > b.y1) { continue; }
        count += (uint64_t)(b.x1 - b.x0 + 1) * (b.y1 - b.y0 + 1);
        if ((unsigned)b.x0 < draw.x) { draw.x = b.x0; }
        if ((unsigned)b.y0 < draw.y) { draw.y = b.y0; }
        if ((unsigned)b.x1 + 1 > end_x) { end_x = b.x1 + 1; }
        if ((unsigned)b.y1 + 1 > end_y) { end_y = b.y1 + 1; }
        visible[draw.count] = i;
        bounds[draw.count++] = b;
    }
    if (!draw.count || *samples + count > 67108864) { return false; }
    draw.width = end_x - draw.x;
    draw.height = end_y - draw.y;
    size_t area = (size_t)draw.width * draw.height;
    unsigned min_area = !d->textured && (gpu_u32(d->blend + 8) & 3) == 1 ? 65536 : 2048;
    if (area < min_area || area > count * 2 || area * draw.count > 67108864) { return false; }

    unsigned sets = d->textured ? (texture2->pixels ? 2 : 1) : 0;
    uint32_t *varyings = NULL;
    size_t used = 0, capacity = 0;
    bool ok = false;
    for (unsigned i = 0; i < draw.count; i++) {
        const GPUTriangle *t = &d->tri[visible[i]];
        GPUMetalTriangle *out = &triangles[i];
        GPURasterBounds b = bounds[i];
        out->minx = b.x0 - draw.x;
        out->miny = b.y0 - draw.y;
        out->maxx = b.x1 - draw.x;
        out->maxy = b.y1 - draw.y;
        out->varying[0] = out->varying[1] = UINT32_MAX;
        gpu_metal_edges(t, out, draw.x, draw.y);
        if (!gpu_metal_varyings(t, out, &draw, sets,
                                &varyings, &used, &capacity)) { goto done; }
    }
    ok = gpu_metal_submit_program(e, d, program, &draw, texture, texture2, triangles,
                                  varyings, used, tiles, image, width, pixels);
    if (ok) { *samples += count; }
done:
    free(varyings);
    return ok;
}

static bool gpu_metal_pre_frame(GPUExec *e, const GPUDraw *d,
                                const GPUFragmentProgram *program,
                                const GPUTexture *texture, uint8_t *image,
                                unsigned width, unsigned x0, unsigned y0,
                                unsigned x1, unsigned y1, const GPUTileMap *tiles)
{
    if (!e->metal || x0 >= x1 || y0 >= y1 || (x1 - x0) * (y1 - y0) < 2048) {
        return false;
    }
    /* The proof checks data flow. The reference evaluator still checks
     * every instruction's modifiers, message, flow and coverage rules. */
    GPUExec probe = {0};
    uint32_t color, words[4];
    if (!gpu_run_fragment_sample(&probe, program, NULL, d->state, &color,
                                 words, d->textured ? texture : NULL, 0, 0, x0, y0)) {
        return false;
    }
    GPUMetalDraw draw = {
        .x = x0, .y = y0, .width = x1 - x0, .height = y1 - y0,
        .count = 1, .mode = GPU_METAL_RELOAD, .texture_width = texture->width,
        .order = texture->order, .swizzle = texture->swizzle, .tile_map = tiles != NULL,
    };
    uint32_t pixels;
    bool identity = x1 <= texture->width && y1 <= texture->height && program->has_texel_fetch &&
                    program->export_format == 1 && (gpu_u32(d->blend + 8) & 3) == 1 &&
                    (gpu_u32(d->state + 48) & 0x880u) == 0x880u &&
                    gpu_fragment_identity_export_mode(program, true);
    if (!identity || !gpu_metal_draw(e->metal, &draw, image + ((size_t)y0 * width + x0) * 4,
                                     width * 4, texture->pixels,
                                     (size_t)texture->width * texture->height * 4,
                                     NULL, 0, tiles, NULL, &pixels)) {
        draw.count = 0;
        if (!gpu_metal_submit_program(e, d, program, &draw, texture, NULL, NULL,
                                      NULL, 0, tiles, image, width, &pixels)) {
            return false;
        }
    }
    e->raster_pixels += pixels;
    e->metal_pixels += pixels;
    e->shader_tuples += pixels * program->tuple_count;
    return true;
}
#endif
