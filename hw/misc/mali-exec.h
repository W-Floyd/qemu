/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Bifrost reference execution subset. No host pointers originate in guest data.
 * Layouts: Mesa mesa-24.3.0 src/panfrost/lib/genxml/v7.xml; vendor
 * mali_kbase_mmu_mode_aarch64.c and mali_midg_regmap.h. */
#ifndef MALI_EXEC_H
#define MALI_EXEC_H

#ifdef MALI_GPU_ACCEL
#include "mali-g51-accel.h"
#endif

/* The embedding device supplies checked physical RAM access. */
typedef bool (*GPUPhysicalIO)(void *, uint64_t, void *, size_t, bool);
typedef bool (*GPUPhysicalCheck)(void *, uint64_t, size_t, bool);
typedef struct GPUPipeline GPUPipeline;
typedef enum GPUFaultType {
    GPU_FAULT_NONE = 0,
    GPU_FAULT_PAGE,
    GPU_FAULT_BUS,
} GPUFaultType;
typedef struct GPUExec {
    GPUPipeline *pipeline;
#ifdef MALI_GPU_ACCEL
    GPUAccel *metal;
    uint32_t accel_pixels, accel_render_pixels, accel_clears;
#endif
    GPUPhysicalIO io;
    GPUPhysicalCheck check; /* Optional side-effect-free RAM-range validation. */
    void (*framebuffer_write)(void *opaque, bool begin);
    uint32_t (*stop_status)(void *opaque);
    void *opaque;
    uint64_t tt;
    uint64_t fault_va;
    uint64_t fault_extra; /* Secondary physical/transaction address for bus faults. */
    uint32_t fault_status;
    GPUFaultType fault_type;
    uint64_t bytes_written;
    uint32_t vertex_invocations, shader_tuples;
    uint32_t tiler_triangles, raster_pixels;
    const char *unsupported_stage; /* Host diagnosis only, never a guest status. */
    struct { uint64_t va, pa; bool valid, writable; } tlb[64];
} GPUExec;

static uint32_t gpu_u32(const uint8_t *p)
{
    return (uint32_t)p[0] | (uint32_t)p[1] << 8 |
           (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

static uint64_t gpu_u64(const uint8_t *p)
{
    return gpu_u32(p) | (uint64_t)gpu_u32(p + 4) << 32;
}

static void gpu_put32(uint8_t *p, uint32_t v)
{
    for (unsigned i = 0; i < 4; i++) { p[i] = v >> (i * 8); }
}

static bool gpu_fault(GPUExec *e, uint64_t va, bool write, uint32_t code)
{
    e->fault_va = va;
    e->fault_extra = 0;
    e->fault_status = code | (write ? 3u : 2u) << 8;
    e->fault_type = GPU_FAULT_PAGE;
    return false;
}

static bool gpu_bus_fault(GPUExec *e, uint64_t va, uint64_t pa, bool write,
                          uint32_t code)
{
    gpu_fault(e, va, write, code);
    e->fault_extra = pa;
    e->fault_type = GPU_FAULT_BUS;
    return false;
}

static bool gpu_translate(GPUExec *e, uint64_t va, bool write, uint64_t *pa)
{
    const uint64_t mask = (1ULL << 40) - 1;
    unsigned key = (va >> 12) % 64;
    uint64_t table = e->tt;
    uint8_t raw[8];
    if (va >= (1ULL << 33)) {
        return gpu_fault(e, va, write, 0xe0);
    }
    if (e->tlb[key].valid && e->tlb[key].va == (va >> 12)) {
        if (write && !e->tlb[key].writable) {
            return gpu_fault(e, va, write, 0xc8);
        }
        *pa = e->tlb[key].pa | (va & 4095);
        return true;
    }
    for (unsigned level = 0; level < 4; level++) {
        unsigned shift = 39 - level * 9;
        uint64_t pte, base;
        uint64_t table_address = table + ((va >> shift) & 511) * 8;
        if (!e->io(e->opaque, table_address, raw, 8, false)) {
            return gpu_bus_fault(e, va, table_address, write, 0xd0 + level);
        }
        pte = gpu_u64(raw);
        base = pte & mask & ~4095ULL;
        if ((pte & 3) == 3 && level < 3) {
            if (pte & 0x000fff0000000000ULL) {
                return gpu_fault(e, va, write, 0xe0 + level);
            }
            table = base;
            continue;
        }
        if (!((level == 3 && (pte & 3) == 3) ||
              ((level == 1 || level == 2) && (pte & 3) == 1))) {
            return gpu_fault(e, va, write, 0xc0 + level);
        }
        if ((pte & 0x000fff0000000000ULL) ||
            (base & ((1ULL << shift) - 1))) {
            return gpu_fault(e, va, write, 0xe0 + level);
        }
        if (!(pte & (1u << 10))) {
            return gpu_fault(e, va, write, 0xd8 + level);
        }
        if (!(pte & (1u << 6)) || (write && (pte & (1u << 7)))) {
            return gpu_fault(e, va, write, 0xc8);
        }
        *pa = base | (va & ((1ULL << shift) - 1));
        e->tlb[key].valid = true;
        e->tlb[key].va = va >> 12;
        e->tlb[key].pa = *pa & ~4095ULL;
        e->tlb[key].writable = !(pte & (1u << 7));
        return true;
    }
    return gpu_fault(e, va, write, 0xc0);
}

static bool gpu_memory(GPUExec *e, uint64_t va, void *data, size_t size,
                       bool write)
{
    uint8_t *p = data;
    if (va >= (1ULL << 33) || size > (1ULL << 33) - va) {
        return gpu_fault(e, va, write, 0xe0);
    }
    while (size) {
        uint64_t pa;
        size_t chunk = size < 4096 - (va & 4095) ? size : 4096 - (va & 4095);
        if (!gpu_translate(e, va, write, &pa)) { return false; }
        if (!e->io(e->opaque, pa, p, chunk, write)) {
            return gpu_bus_fault(e, va, pa, write, 0xd0);
        }
        if (write) { e->bytes_written += chunk; }
        va += chunk; p += chunk; size -= chunk;
    }
    return true;
}

/* Preflight includes physical backing, not just PTE permissions. The adapter
 * must not mutate memory in check(). No host pointer is cached in a GPU PTE. */
static bool gpu_validate_write(GPUExec *e, uint64_t va, size_t size)
{
    if (va >= (1ULL << 33) || size > (1ULL << 33) - va) {
        return gpu_fault(e, va, true, 0xe0);
    }
    while (size) {
        uint64_t pa;
        size_t n = size < 4096 - (va & 4095) ? size : 4096 - (va & 4095);
        if (!gpu_translate(e, va, true, &pa)) { return false; }
        if (e->check && !e->check(e->opaque, pa, n, true)) {
            return gpu_bus_fault(e, va, pa, true, 0xd0);
        }
        va += n; size -= n;
    }
    return true;
}

/* v7 fragment job tile maps use framebuffer tile coordinates, with one
 * little-endian bit per tile and a byte stride between rows. */
typedef struct GPUTileMap {
    uint8_t bits[256][32];
} GPUTileMap;

static uint32_t gpu_read_tile_map(GPUExec *e, const uint8_t *job, GPUTileMap *map,
                                  unsigned last_x, unsigned first_y, unsigned last_y)
{
    unsigned stride = gpu_u32(job + 56);
    /* Job bounds and internal raster tiles are 16x16. Each hardware
     * enable-map bit covers a 32x32 block at absolute framebuffer coordinates. */
    unsigned bytes = last_x / 16 + 1;
    uint64_t base = gpu_u64(job + 48);
    e->unsupported_stage = "fragment-tile-enable-map";
    if (!base || base >= (1ULL << 33) || stride < bytes || stride > 255 ||
        last_x >= 256 || last_y >= 256) { return 0x40; }
    uint8_t row[16];
    memset(map, 0, sizeof(*map));
    for (unsigned y = first_y; y <= last_y; y++) {
        if ((y == first_y || !(y & 1)) &&
            !gpu_memory(e, base + (uint64_t)(y / 2) * stride, row, bytes, false)) {
            return 0x42;
        }
        for (unsigned x = 0; x <= last_x; x++) {
            unsigned block = x / 2;
            if (row[block / 8] & (1u << (block % 8))) {
                map->bits[y][x / 8] |= 1u << (x % 8);
            }
        }
    }
    return 1;
}

static inline bool gpu_tile_enabled(const GPUTileMap *map, unsigned x, unsigned y)
{
    return !map || (map->bits[y][x / 8] & (1u << (x % 8)));
}

/* Return the end of the next contiguous enabled run and advance its start. */
static unsigned gpu_tile_run(const GPUTileMap *map, unsigned *x,
                             unsigned end, unsigned y)
{
    if (!map) { return end; }
    while (*x < end && !gpu_tile_enabled(map, *x, y)) { ++*x; }
    unsigned next = *x;
    while (next < end && gpu_tile_enabled(map, next, y)) { next++; }
    return next;
}

static bool gpu_clear_rows(GPUExec *e, const GPUTileMap *map, uint64_t base,
                           unsigned stride, unsigned first_byte, unsigned last_byte,
                           unsigned first_row, unsigned last_row, unsigned tile_bytes,
                           unsigned rows_per_tile, uint8_t *row, size_t row_size)
{
    unsigned end_tile = (last_byte + tile_bytes - 1) / tile_bytes;
    for (unsigned y = first_row; y < last_row; y++) {
        for (unsigned x = first_byte / tile_bytes; x < end_tile;) {
            unsigned end = gpu_tile_run(map, &x, end_tile, y / rows_per_tile);
            if (x == end) { break; }
            unsigned start_byte = x * tile_bytes > first_byte ? x * tile_bytes : first_byte;
            unsigned end_byte = end * tile_bytes < last_byte ? end * tile_bytes : last_byte;
            uint64_t va = base + (uint64_t)y * stride + start_byte;
            size_t bytes = end_byte - start_byte;
            if (!row) {
                if (!gpu_validate_write(e, va, bytes)) { return false; }
            } else {
                while (bytes) {
                    size_t n = bytes < row_size ? bytes : row_size;
                    if (!gpu_memory(e, va, row, n, true)) { return false; }
                    va += n;
                    bytes -= n;
                }
            }
            x = end;
        }
    }
    return true;
}

/* Clear-only, single-sample, linear or tile-aligned U-interleaved RGBA8.
 * Reject shader/tiler, depth, stencil, CRC reads, preload, MSAA, compressed
 * and conversion work before writes. */
static uint32_t gpu_clear_fragment(GPUExec *e, const uint8_t *job)
{
    uint8_t fb[128], rt[64], ext[64];
    uint64_t tagged = gpu_u64(job + 40), base, output;
    uint32_t dims, flags, control, format, stride, color;
    uint64_t crc_base = 0, crc_color = 0;
    uint32_t crc_stride = 0;
    unsigned width, height, x0, y0, x1, y1, block;
    unsigned bx0, by0, bx1, by1;
    uint8_t row[4096];
    if (!(job[16] & 1) || !(tagged & 1) || (tagged & 0x3c)) { return 0x40; }
    base = tagged & ~63ULL;
    if (!gpu_memory(e, base, fb, sizeof(fb), false)) { return 0x42; }
    dims = gpu_u32(fb + 32);
    flags = gpu_u32(fb + 44);
    control = gpu_u32(fb + 48);
    width = (dims & 65535) + 1; height = (dims >> 16) + 1;
    unsigned crc_row_bytes = ((width + 15) / 16) * 8;
    unsigned crc_rows = (height + 15) / 16;
    e->unsupported_stage = "clear-framebuffer-configuration";
    if (width > 4096 || height > 4096 || gpu_u32(fb) ||
        gpu_u64(fb + 56) ||
        (flags & 0x007fe007) ||
        (control & ~((3u << 16) | (1u << 21) | (1u << 28) | (1u << 29) | (1u << 31)))) { return 0x40; }
    if (!!(tagged & 2) != !!(control & (1u << 21))) { return 0x40; }
    if (control & (1u << 31)) {
        if (!(tagged & 2) || !gpu_memory(e, base + 128, ext, sizeof(ext), false)) {
            return e->fault_status ? 0x42 : 0x40;
        }
        crc_base = gpu_u64(ext); crc_stride = gpu_u32(ext + 8);
        crc_color = gpu_u64(ext + 48);
        if ((gpu_u32(ext + 12) & (15u << 11)) ||
            !crc_base || crc_stride < crc_row_bytes || crc_base >= (1ULL << 33) ||
            (uint64_t)(crc_rows - 1) * crc_stride + crc_row_bytes >
            (1ULL << 33) - crc_base) { return 0x40; }
    }
    if (!gpu_memory(e, base + 128 + ((tagged & 2) ? 64 : 0),
                    rt, sizeof(rt), false)) { return 0x42; }
    format = gpu_u32(rt + 4);
    block = (format >> 8) & 15;
    /* v7 block-format bits are 11:8. RGBA8 has no quantization loss,
     * so its dither-enable does not change a constant clear. */
    if (gpu_u32(rt) != (1u << 26) ||
        (format & ~((1u << 31) | (1u << 15) | (0xfffu << 16))) !=
        (1u | (19u << 3) | (block << 8)) ||
        (block != 1 && block != 2)) { return 0x40; }
    if (!(control & (1u << 29))) { return 0x40; }
    output = gpu_u64(rt + 32); stride = gpu_u32(rt + 40);
    color = gpu_u32(rt + 48);
    for (unsigned i = 1; i < 4; i++) {
        if (gpu_u32(rt + 48 + i * 4) != color) { return 0x40; }
    }
    {
        uint32_t packed = 0;
        for (unsigned c = 0; c < 4; c++) {
            unsigned swizzle = (format >> (16 + c * 3)) & 7;
            uint32_t value;
            if (swizzle > 5) { return 0x40; }
            value = swizzle < 4 ? (color >> (swizzle * 8)) & 255 :
                    swizzle == 5 ? 255 : 0;
            packed |= value << (c * 8);
        }
        color = packed;
    }
    x0 = (gpu_u32(job + 32) & 4095) * 16;
    y0 = ((gpu_u32(job + 32) >> 16) & 4095) * 16;
    x1 = ((gpu_u32(job + 36) & 4095) + 1) * 16;
    y1 = (((gpu_u32(job + 36) >> 16) & 4095) + 1) * 16;
    if (x1 > width) { x1 = width; }
    if (y1 > height) { y1 = height; }
    /* Framebuffer bounds are inclusive pixel coordinates. START's tile range
     * selects tiles, then the framebuffer scissor clips their edge pixels. */
    bx0 = gpu_u32(fb + 36) & 65535; by0 = gpu_u32(fb + 36) >> 16;
    bx1 = (gpu_u32(fb + 40) & 65535) + 1;
    by1 = (gpu_u32(fb + 40) >> 16) + 1;
    if (bx0 >= bx1 || by0 >= by1 || bx1 > width || by1 > height) { return 0x59; }
    if (x0 < bx0) { x0 = bx0; } if (y0 < by0) { y0 = by0; }
    if (x1 > bx1) { x1 = bx1; } if (y1 > by1) { y1 = by1; }
    if (x0 >= x1 || y0 >= y1 || stride < width * 4 ||
        output >= (1ULL << 33) ||
        (block == 2 && (uint64_t)(height - 1) * stride + width * 4 >
         (1ULL << 33) - output)) {
        return 0x59;
    }
    /* A constant covers every pixel of a complete 16x16 U-interleaved tile,
     * so no per-pixel swizzle is necessary. Restrict this path to whole tiles;
     * edge/padding pixels must never be cleared as an optimization. Row stride
     * is in bytes per tile row for tiled surfaces (Mesa pan_tiling.c). */
    if (block == 1) {
        if ((width | height | x0 | y0 | x1 | y1) & 15) { return 0x40; }
        if (stride < width * 64 || (stride & 1023)) { return 0x40; }
        if ((uint64_t)(height / 16 - 1) * stride + width * 64 >
            (1ULL << 33) - output) { return 0x59; }
    }
    if (crc_base && (x0 || y0 || x1 != width || y1 != height)) { return 0x40; }
    GPUTileMap tile_map;
    const GPUTileMap *map = NULL;
    if (gpu_u32(job + 36) & (1u << 31)) {
        uint32_t status = gpu_read_tile_map(e, job, &tile_map, (x1 - 1) / 16,
                                            y0 / 16, (y1 - 1) / 16);
        if (status != 1) { return status; }
        map = &tile_map;
    }
    /* Validate every destination, including backing RAM, before any output. */
    unsigned first_row = block == 1 ? y0 / 16 : y0;
    unsigned last_row = block == 1 ? y1 / 16 : y1;
    unsigned start_byte = block == 1 ? x0 * 64 : x0 * 4;
    unsigned end_byte = block == 1 ? x1 * 64 : x1 * 4;
    unsigned unit = block == 1 ? 1024 : 64;
    unsigned rows_per_tile = block == 1 ? 1 : 16;
    if (crc_base && !gpu_clear_rows(e, map, crc_base, crc_stride, 0,
            crc_row_bytes, 0, crc_rows, 8, 1, NULL, 0)) { return 0x43; }
    if (!gpu_clear_rows(e, map, output, stride, start_byte, end_byte,
                        first_row, last_row, unit, rows_per_tile, NULL, 0)) { return 0x43; }
    uint8_t *clear_row = NULL;
#ifdef MALI_GPU_ACCEL
    if (e->metal && (uint64_t)(end_byte - start_byte) * (last_row - first_row) >= 8192) {
        clear_row = gpu_accel_clear_row(e->metal, color, sizeof(row));
        e->accel_clears += clear_row != NULL;
    }
#endif
    if (!clear_row) {
        for (unsigned i = 0; i < sizeof(row); i += 4) { gpu_put32(row + i, color); }
        clear_row = row;
    }
    if (e->framebuffer_write) { e->framebuffer_write(e->opaque, true); }
    bool written = gpu_clear_rows(e, map, output, stride, start_byte, end_byte,
                                  first_row, last_row, unit, rows_per_tile, clear_row, sizeof(row));
    /* Publish the supplied signature only for full clear tiles. Invalidate
     * edge tiles so the next pass cannot skip pixels using a full-tile CRC. */
    if (written && crc_base) {
        for (unsigned i = 0; i < sizeof(row); i += 8) {
            gpu_put32(row + i, crc_color);
            gpu_put32(row + i + 4, crc_color >> 32);
        }
        unsigned full_bytes = (width / 16) * 8, full_rows = height / 16;
        written = gpu_clear_rows(e, map, crc_base, crc_stride, 0, full_bytes,
                                 0, full_rows, 8, 1, row, sizeof(row));
        if (written && (crc_row_bytes != full_bytes || crc_rows != full_rows)) {
            memset(row, 0, sizeof(row));
            if (crc_row_bytes != full_bytes) {
                written = gpu_clear_rows(e, map, crc_base, crc_stride, full_bytes,
                                         crc_row_bytes, 0, full_rows, 8, 1, row, sizeof(row));
            }
            if (written && crc_rows != full_rows) {
                written = gpu_clear_rows(e, map, crc_base, crc_stride, 0,
                                         crc_row_bytes, full_rows, crc_rows, 8, 1, row, sizeof(row));
            }
        }
    }
    if (e->framebuffer_write) { e->framebuffer_write(e->opaque, false); }
    return written ? 1 : 0x43;
}

/* Immediate stores are real guest memory writes. Clock-producing payloads
 * require a GPU time model and remain unsupported. */
static uint32_t gpu_write_value(GPUExec *e, const uint8_t *job)
{
    uint32_t type = gpu_u32(job + 40);
    uint64_t address = gpu_u64(job + 32);
    size_t size;
    uint8_t value[8];
    if (!(job[16] & 1) || type < 4 || type > 7) { return 0x40; }
    size = 1u << (type - 4);
    if (address & (size - 1)) { return 0x56; }
    memcpy(value, job + 48, size);
    return gpu_memory(e, address, value, size, true) ? 1 : 0x43;
}

#include "mali-bifrost.h"
#include "mali-raster.h"

/* Bounded chain execution. Unknown job types and dependencies never succeed. */
static uint32_t gpu_execute(GPUExec *e, uint64_t *head, uint32_t config)
{
    uint8_t job[64], status[4];
    uint16_t completed[256];
    unsigned count = 0;
    uint32_t result = 0x40;
    GPUFrameCheckpoint before[GPU_MAX_FRAMES] = {0};
    e->unsupported_stage = "submission-configuration";
    if ((config & 15) || !*head || (*head & 7)) { return 0x40; }
    if (e->pipeline) {
        for (unsigned i = 0; i < GPU_MAX_FRAMES; i++) {
            before[i] = gpu_frame_checkpoint(&e->pipeline->frames[i]);
        }
    }
    while (*head) {
        /* Hard stops take effect between descriptors. A soft stop before
         * the chain begins can resume without losing dependency history. */
        if (e->stop_status) {
            uint32_t stopped = e->stop_status(e->opaque);
            if (stopped && (!count || stopped == 4)) {
                result = stopped;
                goto abort;
            }
        }
        result = 0x40;
        uint16_t index;
        e->unsupported_stage = "job-header";
        if (count == 256 || (*head & 7)) { goto abort; }
        memset(job, 0, sizeof(job));
        if (!gpu_memory(e, *head, job, 32, false)) { result = 0x42; goto abort; }
        {
            unsigned type = job[16] >> 1;
            size_t payload = type == 9 ? 32 : type == 2 ? 24 : type == 3 ? 8 : 0;
            if (payload && !gpu_memory(e, *head + 32, job + 32, payload, false)) {
                result = 0x42; goto abort;
            }
            if (type == 9 && (job[16] & 1) && (gpu_u32(job + 36) & (1u << 31)) &&
                !gpu_memory(e, *head + 48, job + 48, 16, false)) { result = 0x42; goto abort; }
        }
        index = gpu_u32(job + 16) >> 16;
        if (!index) { goto abort; }
        e->unsupported_stage = "job-dependencies";
        for (unsigned d = 0; d < 2; d++) {
            uint16_t dep = gpu_u32(job + 20) >> (16 * d);
            bool found = dep == 0;
            for (unsigned i = 0; i < count; i++) {
                if (completed[i] == dep) { found = true; }
            }
            if (!found) { goto abort; }
        }
        for (unsigned i = 0; i < count; i++) {
            if (completed[i] == index) { goto abort; }
        }
        e->unsupported_stage = "job-type-or-payload";
        result = 1;
        switch (job[16] >> 1) {
        case 1: break; /* NULL has no payload effects. */
        case 2: result = gpu_write_value(e, job); break;
        case 3:
            /* The reference backend has no incoherent caches or outstanding
             * writes. Named clean/invalidate actions are already satisfied. */
            if ((gpu_u32(job + 32) & ~0x03030007u) ||
                (gpu_u32(job + 36) & ~3u)) { result = 0x40; }
            break;
        case 4: result = gpu_shader_job(e, *head, true); break;
        case 5: result = gpu_vertex(e, *head); break;
        case 7: result = gpu_tiler(e, *head); break;
        case 9:
            result = gpu_fragment(e, job);
            /* A fragment either consumes its polygon list or retains the
             * draws it rendered so future jobs can reuse them. Roll back only
             * draws submitted since this checkpoint. */
            if (e->pipeline) {
                for (unsigned i = 0; i < GPU_MAX_FRAMES; i++) {
                    const GPUFrame *f = &e->pipeline->frames[i];
                    if (!f->context || f->retained) {
                        before[i] = gpu_frame_checkpoint(f);
                    }
                }
            }
            break;
        default: result = 0x40; break;
        }
        if (!(config & (1u << 15))) {
            gpu_put32(status, result);
            if (!gpu_memory(e, *head, status, 4, true)) { result = 0x43; goto abort; }
        }
        if (result != 1) { goto abort; }
        completed[count++] = index;
        *head = (job[16] & 1) ? gpu_u64(job + 24) : gpu_u32(job + 24);
    }
    return 1;
abort:
    /* Pending tiler draws only exist in host memory. Drop the failed
     * submission's draws so retries cannot render or accumulate them. */
    if (e->pipeline) { gpu_pipeline_rollback(e->pipeline, before); }
    return result;
}
#endif
