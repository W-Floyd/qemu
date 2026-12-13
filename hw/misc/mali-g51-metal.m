/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Ported from a model published under the same licence. */
#import <Foundation/Foundation.h>
#import <Metal/Metal.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "mali-g51-metal.h"
#include "mali-g51-metal-kernel.h"
#include "mali-g51-metal-render.h"

enum { GPU_RENDER_PROGRAMS = 32 };

struct GPUMetalProgram {
    void *clauses;
    size_t size;
    uint32_t preload, state;
    GPUMetalProgramCode code;
    id<MTLLibrary> library;
    id<MTLRenderPipelineState> pipeline[3];
    bool tried[3], tried_library;
};

struct GPUMetal {
    id<MTLDevice> device;
    id<MTLCommandQueue> queue;
    id<MTLComputePipelineState> clear, draw, shade;
    bool tried_shade, tried_render;
    id<MTLLibrary> render_library;
    id<MTLRenderPipelineState> render[2][3];
    bool tried_pipeline[2][3];
    GPUMetalProgram programs[GPU_RENDER_PROGRAMS];
    unsigned program_count;
    id<MTLSamplerState> samplers[8];
    id<MTLTexture> target, texture;
    id<MTLBuffer> geometry, visibility;
    id<MTLBuffer> image, input;
    id<MTLBuffer> clear_row;
    uint32_t clear_color;
    size_t clear_size;
};

void gpu_metal_destroy(GPUMetal *metal)
{
    if (!metal) {
        return;
    }
    [metal->geometry release];
    [metal->visibility release];
    [metal->target release];
    [metal->texture release];
    for (unsigned i = 0; i < 2; i++) {
        for (unsigned j = 0; j < 3; j++) {
            [metal->render[i][j] release];
        }
    }
    for (unsigned i = 0; i < 8; i++) {
        [metal->samplers[i] release];
    }
    for (unsigned i = 0; i < metal->program_count; i++) {
        GPUMetalProgram *program = &metal->programs[i];
        free(program->clauses);
        [program->library release];
        for (unsigned j = 0; j < 3; j++) { [program->pipeline[j] release]; }
    }
    [metal->render_library release];
    [metal->clear_row release];
    [metal->input release];
    [metal->image release];
    [metal->shade release];
    [metal->draw release];
    [metal->clear release];
    [metal->queue release];
    [metal->device release];
    free(metal);
}

GPUMetal *gpu_metal_create(void)
{
    @autoreleasepool {
        GPUMetal *metal = calloc(1, sizeof(*metal));
        if (!metal) {
            return NULL;
        }
        metal->device = MTLCreateSystemDefaultDevice();
        if (metal->device.hasUnifiedMemory) {
            NSString *source = [NSString stringWithUTF8String:gpu_metal_source];
            id<MTLLibrary> library = [metal->device newLibraryWithSource:source
                                                               options:nil error:NULL];
            id<MTLFunction> draw = [library newFunctionWithName:@"draw_pixels"];
            id<MTLFunction> clear = [library newFunctionWithName:@"clear_pixels"];
            if (draw && clear) {
                metal->draw = [metal->device newComputePipelineStateWithFunction:draw error:NULL];
                metal->clear = [metal->device newComputePipelineStateWithFunction:clear error:NULL];
                metal->queue = [metal->device newCommandQueue];
            }
            [clear release];
            [draw release];
            [library release];
        }
        if (metal->draw && metal->clear && metal->queue) {
            return metal;
        }
        gpu_metal_destroy(metal);
        return NULL;
    }
}

static bool gpu_metal_buffer(GPUMetal *metal, id<MTLBuffer> *buffer, size_t size)
{
    if ((*buffer).length < size) {
        id<MTLBuffer> next = [metal->device newBufferWithLength:size
                                                      options:MTLResourceStorageModeShared];
        if (!next) {
            return false;
        }
        [*buffer release];
        *buffer = next;
    }
    return true;
}

static bool gpu_metal_finish(id<MTLCommandBuffer> command)
{
    [command commit];
    [command waitUntilCompleted];
    return command.status == MTLCommandBufferStatusCompleted;
}

uint8_t *gpu_metal_clear_row(GPUMetal *metal, uint32_t color, size_t size)
{
    @autoreleasepool {
        if (metal->clear_size < size || metal->clear_color != color) {
            metal->clear_size = 0;
            if (!gpu_metal_buffer(metal, &metal->clear_row, size)) {
                return NULL;
            }
            id<MTLCommandBuffer> command = [metal->queue commandBuffer];
            id<MTLComputeCommandEncoder> encoder = [command computeCommandEncoder];
            if (!encoder) {
                return NULL;
            }
            [encoder setComputePipelineState:metal->clear];
            [encoder setBuffer:metal->clear_row offset:0 atIndex:0];
            [encoder setBytes:&color length:sizeof(color) atIndex:1];
            [encoder dispatchThreads:MTLSizeMake(size / 4, 1, 1)
               threadsPerThreadgroup:MTLSizeMake(64, 1, 1)];
            [encoder endEncoding];
            if (!gpu_metal_finish(command)) {
                return NULL;
            }
            metal->clear_color = color;
            metal->clear_size = size;
        }
        return metal->clear_row.contents;
    }
}

static size_t gpu_metal_align(size_t size)
{
    return (size + 255) & ~(size_t)255;
}

bool gpu_metal_draw(GPUMetal *metal, const GPUMetalDraw *draw,
                   uint8_t *image, size_t stride,
                   const uint8_t *texture, size_t texture_size,
                   const uint32_t *axes, size_t axes_size,
                   const void *tiles, const uint32_t *lookup, uint32_t *pixels)
{
    @autoreleasepool {
        size_t row_size = draw->width * 4;
        size_t axes_offset = gpu_metal_align(texture_size);
        size_t tiles_offset = axes_offset + gpu_metal_align(axes_size);
        size_t stats_offset = tiles_offset + (tiles ? 8192 : 0);
        size_t lookup_offset = lookup ? stats_offset + 256 : stats_offset;
        size_t lookup_size = draw->mode == GPU_METAL_PREMULTIPLIED ? 1024 : 4096;
        size_t input_size = stats_offset + 256 + (lookup ? lookup_size : 0);
        if (!gpu_metal_buffer(metal, &metal->image, row_size * draw->height) ||
            !gpu_metal_buffer(metal, &metal->input, input_size)) {
            return false;
        }
        uint8_t *input = metal->input.contents;
        uint8_t *scratch = metal->image.contents;
        uint32_t *stats = (uint32_t *)(input + stats_offset);
        stats[0] = stats[1] = 0;
        if (texture) {
            memcpy(input, texture, texture_size);
            if (axes_size) {
                memcpy(input + axes_offset, axes, axes_size);
            }
        }
        if (tiles) {
            memcpy(input + tiles_offset, tiles, 8192);
        }
        if (lookup) {
            memcpy(input + lookup_offset, lookup, lookup_size);
        }
        for (unsigned y = 0; y < draw->height; y++) {
            memcpy(scratch + y * row_size, image + y * stride, row_size);
        }
        id<MTLCommandBuffer> command = [metal->queue commandBuffer];
        id<MTLComputeCommandEncoder> encoder = [command computeCommandEncoder];
        if (!encoder) {
            return false;
        }
        [encoder setComputePipelineState:metal->draw];
        [encoder setBuffer:metal->image offset:0 atIndex:0];
        [encoder setBytes:draw length:sizeof(*draw) atIndex:1];
        [encoder setBuffer:metal->input offset:0 atIndex:2];
        [encoder setBuffer:metal->input offset:axes_offset atIndex:3];
        [encoder setBuffer:metal->input offset:tiles_offset atIndex:4];
        [encoder setBuffer:metal->input offset:lookup_offset atIndex:5];
        [encoder setBuffer:metal->input offset:stats_offset atIndex:6];
        [encoder dispatchThreads:MTLSizeMake(draw->width, draw->height, 1)
           threadsPerThreadgroup:MTLSizeMake(32, 4, 1)];
        [encoder endEncoding];
        if (!gpu_metal_finish(command) || stats[1]) {
            return false;
        }
        for (unsigned y = 0; y < draw->height; y++) {
            memcpy(image + y * stride, scratch + y * row_size, row_size);
        }
        *pixels = stats[0];
        return true;
    }
}

static bool gpu_metal_fragment_pipeline(GPUMetal *metal)
{
    if (!metal->tried_shade) {
        metal->tried_shade = true;
        NSString *source = [NSString stringWithFormat:@"%s\n%s", gpu_metal_source,
                            gpu_metal_fragment_source];
        MTLCompileOptions *options = [[MTLCompileOptions alloc] init];
#if __MAC_OS_X_VERSION_MAX_ALLOWED >= 150000
        if (@available(macOS 15.0, *)) {
            options.mathMode = MTLMathModeSafe;
            options.mathFloatingPointFunctions = MTLMathFloatingPointFunctionsPrecise;
        } else
#endif
        {
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wdeprecated-declarations"
            options.fastMathEnabled = NO;
#pragma clang diagnostic pop
        }
        id<MTLLibrary> lib = [metal->device newLibraryWithSource:source options:options
                                                          error:NULL];
        id<MTLFunction> shader = [lib newFunctionWithName:@"shade_pixels"];
        if (shader) {
            metal->shade = [metal->device newComputePipelineStateWithFunction:shader error:NULL];
        }
        [shader release];
        [lib release];
        [options release];
    }
    return metal->shade != nil;
}

bool gpu_metal_shade(GPUMetal *metal, const GPUMetalDraw *draw,
                    const GPUMetalFragment *fragment, const GPUMetalFragmentOp *ops,
                    const uint32_t *constants, unsigned constant_count,
                    const uint8_t *texture[2], const uint32_t *varyings, size_t varying_count,
                    const GPUMetalTriangle *triangles, const void *tiles,
                    uint8_t *image, size_t stride, uint32_t *pixels)
{
    @autoreleasepool {
        if (!gpu_metal_fragment_pipeline(metal)) { return false; }
        size_t row_size = draw->width * 4;
        size_t texture_size[2];
        for (unsigned i = 0; i < 2; i++) {
            texture_size[i] = (size_t)fragment->texture[i].width * fragment->texture[i].height * 4;
        }
        size_t varying_offset = gpu_metal_align(texture_size[0] + texture_size[1]);
        size_t tiles_offset = varying_offset + gpu_metal_align(varying_count * sizeof(*varyings));
        size_t stats_offset = tiles_offset + (tiles ? 8192 : 0);
        size_t ops_offset = stats_offset + 256;
        size_t constants_offset = ops_offset + gpu_metal_align(fragment->op_count * sizeof(*ops));
        size_t triangles_offset = constants_offset + gpu_metal_align(constant_count * sizeof(*constants));
        size_t end = triangles_offset + gpu_metal_align((draw->count ? draw->count : 1) * sizeof(*triangles));
        if (!gpu_metal_buffer(metal, &metal->image, row_size * draw->height) ||
            !gpu_metal_buffer(metal, &metal->input, end)) {
            return false;
        }
        uint8_t *input = metal->input.contents;
        uint8_t *scratch = metal->image.contents;
        uint32_t *stats = (uint32_t *)(input + stats_offset);
        stats[0] = stats[1] = 0;
        if (texture_size[0]) { memcpy(input, texture[0], texture_size[0]); }
        if (texture_size[1]) { memcpy(input + texture_size[0], texture[1], texture_size[1]); }
        if (varying_count) { memcpy(input + varying_offset, varyings, varying_count * sizeof(*varyings)); }
        if (tiles) { memcpy(input + tiles_offset, tiles, 8192); }
        memcpy(input + ops_offset, ops, fragment->op_count * sizeof(*ops));
        memcpy(input + constants_offset, constants, constant_count * sizeof(*constants));
        if (draw->count) { memcpy(input + triangles_offset, triangles, draw->count * sizeof(*triangles)); }
        for (unsigned y = 0; y < draw->height; y++) {
            memcpy(scratch + y * row_size, image + y * stride, row_size);
        }

        id<MTLCommandBuffer> command = [metal->queue commandBuffer];
        id<MTLComputeCommandEncoder> encoder = [command computeCommandEncoder];
        if (!encoder) { return false; }
        [encoder setComputePipelineState:metal->shade];
        [encoder setBuffer:metal->image offset:0 atIndex:0];
        [encoder setBytes:draw length:sizeof(*draw) atIndex:1];
        [encoder setBuffer:metal->input offset:0 atIndex:2];
        [encoder setBuffer:metal->input offset:varying_offset atIndex:3];
        [encoder setBuffer:metal->input offset:tiles_offset atIndex:4];
        [encoder setBytes:fragment length:sizeof(*fragment) atIndex:5];
        [encoder setBuffer:metal->input offset:stats_offset atIndex:6];
        [encoder setBuffer:metal->input offset:ops_offset atIndex:7];
        [encoder setBuffer:metal->input offset:constants_offset atIndex:8];
        [encoder setBuffer:metal->input offset:triangles_offset atIndex:9];
        [encoder dispatchThreads:MTLSizeMake(draw->width, draw->height, 1)
           threadsPerThreadgroup:MTLSizeMake(32, 4, 1)];
        [encoder endEncoding];
        if (!gpu_metal_finish(command) || stats[1]) { return false; }
        for (unsigned y = 0; y < draw->height; y++) {
            memcpy(image + y * stride, scratch + y * row_size, row_size);
        }
        *pixels = stats[0];
        return true;
    }
}

GPUMetalProgram *gpu_metal_get_program(GPUMetal *metal, const void *clauses, size_t size,
                                      uint32_t preload, uint32_t state,
                                      GPUMetalLowerProgram lower, const void *opaque)
{
    for (unsigned i = 0; i < metal->program_count; i++) {
        GPUMetalProgram *p = &metal->programs[i];
        if (p->size == size && p->preload == preload && p->state == state &&
            !memcmp(p->clauses, clauses, size)) {
            return p;
        }
    }
    if (metal->program_count == GPU_RENDER_PROGRAMS) { return NULL; }
    GPUMetalProgram *p = &metal->programs[metal->program_count];
    if (!lower(opaque, &p->code) || !p->code.op_count) { return NULL; }
    void *key = malloc(size);
    if (!key) { return NULL; }
    memcpy(key, clauses, size);
    metal->program_count++;
    p->clauses = key;
    p->size = size;
    p->preload = preload;
    p->state = state;
    return p;
}

const GPUMetalProgramCode *gpu_metal_program_code(const GPUMetalProgram *program)
{
    return &program->code;
}

static id<MTLLibrary> gpu_metal_render_program(GPUMetal *metal, GPUMetalProgram *program)
{
    if (program->tried_library) { return program->library; }
    program->tried_library = true;
    NSMutableString *source = [NSMutableString stringWithFormat:@"%s\n%s\n%s",
                               gpu_metal_source, gpu_metal_fragment_source, gpu_metal_render_source];
    [source appendString:
        @"\nfragment float4 program_fragment(Raster in [[stage_in]],"
         "const device uint *spans [[buffer(0)]], const device uint *axes [[buffer(1)]],"
         "constant uint4 &state [[buffer(2)]], constant uint2 &format [[buffer(3)]],"
         "constant uint *constants [[buffer(4)]], texture2d<float> tex [[texture(0)]],"
         "sampler s [[sampler(0)]]) {"
         "if (!in_span(in, spans)) { discard_fragment(); return 0; }"
         "uint regs[GPU_FRAGMENT_REGISTERS]; bool failed = false;\n"];
    for (unsigned i = 0; i < program->code.op_count; i++) {
        GPUMetalFragmentOp op = program->code.ops[i];
        unsigned a = op.src & 255, b = (op.src >> 8) & 255, c = (op.src >> 16) & 255;
        switch (op.op) {
        case GPU_F_PRELOAD:
            [source appendFormat:@"uint4 h = uint4(as_type<ushort4>(half4(raster_sample(in, axes, state, format, tex, s))));"
                                  "regs[%u] = h.x | (h.y << 16); regs[%u] = h.z | (h.w << 16);\n",
                                  op.dst, op.dst + 1];
            break;
        case GPU_F_HADD:
        case GPU_F_HFMA:
            [source appendFormat:@"regs[%u] = half_alu(%uu, %uu, uint3(fragment_value(%uu, regs, constants),"
                                  "fragment_value(%uu, regs, constants), fragment_value(%uu, regs, constants)), failed);\n",
                                  op.dst, op.op, op.bits, a, b, c];
            break;
        case GPU_F_EXPORT:
            [source appendFormat:@"uint rg = fragment_value(%uu, regs, constants),"
                                 "ba = fragment_value(%uu, regs, constants);"
                                 "return clamp(as_type<float4>(uint4(half_to_float(rg), half_to_float(rg >> 16),"
                                 "half_to_float(ba), half_to_float(ba >> 16))), 0.0f, 1.0f);\n", a, b];
            break;
        }
    }
    [source appendString:@"}"];
    MTLCompileOptions *options = [MTLCompileOptions new];
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wdeprecated-declarations"
    options.fastMathEnabled = NO;
#pragma clang diagnostic pop
    program->library = [metal->device newLibraryWithSource:source options:options error:NULL];
    [options release];
    return program->library;
}

static id<MTLRenderPipelineState> gpu_metal_render_pipeline(GPUMetal *metal,
                                                            bool textured, unsigned blend,
                                                            GPUMetalProgram *program)
{
    id<MTLLibrary> library;
    id<MTLRenderPipelineState> *pipeline;
    bool *tried;
    if (program) {
        library = gpu_metal_render_program(metal, program);
        pipeline = &program->pipeline[blend];
        tried = &program->tried[blend];
    } else {
        if (!metal->tried_render) {
            metal->tried_render = true;
            NSString *source = [NSString stringWithUTF8String:gpu_metal_render_source];
            metal->render_library = [metal->device newLibraryWithSource:source options:nil error:NULL];
        }
        library = metal->render_library;
        pipeline = &metal->render[textured][blend];
        tried = &metal->tried_pipeline[textured][blend];
    }
    if (!library || *tried) { return *pipeline; }
    *tried = true;
    MTLRenderPipelineDescriptor *desc = [MTLRenderPipelineDescriptor new];
    id<MTLFunction> vertex = [library newFunctionWithName:@"raster_vertex"];
    id<MTLFunction> fragment = [library newFunctionWithName:
                                program ? @"program_fragment" : textured ? @"texture_fragment" : @"solid_fragment"];
    desc.vertexFunction = vertex;
    desc.fragmentFunction = fragment;
    MTLRenderPipelineColorAttachmentDescriptor *color = desc.colorAttachments[0];
    color.pixelFormat = MTLPixelFormatRGBA8Unorm;
    if (blend != GPU_RENDER_OPAQUE) {
        color.blendingEnabled = YES;
        color.sourceRGBBlendFactor = color.sourceAlphaBlendFactor =
            blend == GPU_RENDER_PREMULTIPLIED ? MTLBlendFactorOne : MTLBlendFactorSourceAlpha;
        color.destinationRGBBlendFactor = color.destinationAlphaBlendFactor =
            MTLBlendFactorOneMinusSourceAlpha;
    }
    *pipeline = [metal->device newRenderPipelineStateWithDescriptor:desc error:NULL];
    [vertex release];
    [fragment release];
    [desc release];
    return *pipeline;
}

static bool gpu_metal_render_texture(GPUMetal *metal, id<MTLTexture> *slot,
                                     unsigned width, unsigned height, MTLTextureUsage usage)
{
    if ((*slot).width == width && (*slot).height == height) { return true; }
    MTLTextureDescriptor *desc = [MTLTextureDescriptor
        texture2DDescriptorWithPixelFormat:MTLPixelFormatRGBA8Unorm
        width:width height:height mipmapped:NO];
    desc.storageMode = MTLStorageModeShared;
    desc.usage = usage;
    id<MTLTexture> next = [metal->device newTextureWithDescriptor:desc];
    if (!next) { return false; }
    [*slot release];
    *slot = next;
    return true;
}

static id<MTLSamplerState> gpu_metal_sampler(GPUMetal *metal, const GPUMetalTexture *texture)
{
    bool nearest = texture->flags & 1;
    bool repeat_s = texture->wrap_s == 8, repeat_t = texture->wrap_t == 8;
    unsigned index = nearest | (repeat_s << 1) | (repeat_t << 2);
    if (!metal->samplers[index]) {
        MTLSamplerDescriptor *desc = [MTLSamplerDescriptor new];
        desc.minFilter = desc.magFilter = nearest ? MTLSamplerMinMagFilterNearest :
                                                  MTLSamplerMinMagFilterLinear;
        desc.sAddressMode = repeat_s ? MTLSamplerAddressModeRepeat : MTLSamplerAddressModeClampToEdge;
        desc.tAddressMode = repeat_t ? MTLSamplerAddressModeRepeat : MTLSamplerAddressModeClampToEdge;
        metal->samplers[index] = [metal->device newSamplerStateWithDescriptor:desc];
        [desc release];
    }
    return metal->samplers[index];
}

bool gpu_metal_render(GPUMetal *metal, const GPUMetalRender *draw,
                     const GPUMetalVertex *vertices, unsigned count,
                     const uint32_t *spans, size_t span_count,
                     const uint32_t *axes, size_t axis_count,
                     const uint8_t *texture, uint8_t *image, size_t stride,
                     GPUMetalProgram *program, const uint32_t *constants,
                     uint32_t expected_pixels)
{
    @autoreleasepool {
        id<MTLRenderPipelineState> pipeline =
            gpu_metal_render_pipeline(metal, texture != NULL, draw->blend, program);
        size_t vertex_size = count * sizeof(*vertices);
        size_t span_offset = gpu_metal_align(vertex_size);
        size_t span_size = span_count * sizeof(*spans);
        size_t axis_offset = span_offset + gpu_metal_align(span_size);
        if (!pipeline ||
            !gpu_metal_render_texture(metal, &metal->target, draw->width, draw->height,
                                      MTLTextureUsageRenderTarget) ||
            !gpu_metal_buffer(metal, &metal->geometry,
                              axis_offset + (axis_count ? axis_count * sizeof(*axes) : 4)) ||
            !gpu_metal_buffer(metal, &metal->visibility, 256)) { return false; }
        uint8_t *geometry = metal->geometry.contents;
        memcpy(geometry, vertices, vertex_size);
        memcpy(geometry + span_offset, spans, span_size);
        if (axis_count) { memcpy(geometry + axis_offset, axes, axis_count * sizeof(*axes)); }

        id<MTLSamplerState> sampler = nil;
        const GPUMetalTexture *t = &draw->texture;
        if (texture) {
            sampler = gpu_metal_sampler(metal, t);
            if (!sampler || !gpu_metal_render_texture(metal, &metal->texture, t->width, t->height,
                                                      MTLTextureUsageShaderRead)) { return false; }
            [metal->texture replaceRegion:MTLRegionMake2D(0, 0, t->width, t->height)
                              mipmapLevel:0 withBytes:texture bytesPerRow:t->width * 4];
        }
        MTLRegion region = MTLRegionMake2D(0, 0, draw->width, draw->height);
        [metal->target replaceRegion:region mipmapLevel:0 withBytes:image bytesPerRow:stride];
        uint64_t *visible = metal->visibility.contents;
        *visible = 0;
        MTLRenderPassDescriptor *pass = [MTLRenderPassDescriptor renderPassDescriptor];
        pass.colorAttachments[0].texture = metal->target;
        pass.colorAttachments[0].loadAction = MTLLoadActionLoad;
        pass.colorAttachments[0].storeAction = MTLStoreActionStore;
        pass.visibilityResultBuffer = metal->visibility;
        id<MTLCommandBuffer> command = [metal->queue commandBuffer];
        id<MTLRenderCommandEncoder> encoder = [command renderCommandEncoderWithDescriptor:pass];
        if (!encoder) { return false; }
        [encoder setRenderPipelineState:pipeline];
        [encoder setVisibilityResultMode:MTLVisibilityResultModeCounting offset:0];
        [encoder setVertexBuffer:metal->geometry offset:0 atIndex:0];
        [encoder setFragmentBuffer:metal->geometry offset:span_offset atIndex:0];
        if (texture) {
            uint32_t state[4] = {t->width, t->height, t->flags & 1, draw->width};
            uint32_t format[2] = {t->order, t->swizzle};
            [encoder setFragmentBuffer:metal->geometry offset:axis_offset atIndex:1];
            [encoder setFragmentBytes:state length:sizeof(state) atIndex:2];
            [encoder setFragmentBytes:format length:sizeof(format) atIndex:3];
            if (program) {
                [encoder setFragmentBytes:constants
                                    length:program->code.constant_count * sizeof(*constants) atIndex:4];
            }
            [encoder setFragmentTexture:metal->texture atIndex:0];
            [encoder setFragmentSamplerState:sampler atIndex:0];
        } else {
            [encoder setFragmentBytes:&draw->color length:sizeof(draw->color) atIndex:2];
        }
        [encoder drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:count];
        [encoder endEncoding];
        if (!gpu_metal_finish(command) || *visible != expected_pixels) { return false; }
        [metal->target getBytes:image bytesPerRow:stride fromRegion:region mipmapLevel:0];
        return true;
    }
}
