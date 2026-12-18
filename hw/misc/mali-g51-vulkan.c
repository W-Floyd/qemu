/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Vulkan compute backend for the Mali-G51 model. The kernels mirror the MSL
 * ones in mali-g51-metal-kernel.h and mali-g51-metal-fragment.h; the fragment
 * blend arithmetic stays integer-only because exact binary64 emulation cannot
 * rely on float64 shaders. Host memory is shared with the device. */
#include "qemu/osdep.h"
#include <stdlib.h>
#include <string.h>
#include "qemu/thread.h"

#include "mali-g51-accel.h"

#if defined(CONFIG_MALI_GPU_VULKAN)
#include <vulkan/vulkan.h>
#include "vulkan-clear.h"
#include "vulkan-draw.h"
#include "vulkan-shade.h"
#include "vulkan-shade-spec.h"
#include "vulkan-render.h"

enum { GPU_RENDER_PROGRAMS = 32 };
/* SPEC_OPS in shade.comp */
enum { GPU_SHADE_SPEC_OPS = 16, GPU_SHADE_PIPELINES = 64 };

/* Specialization constants of shade.comp's SHADE_SPECIALIZED variant. */
typedef struct GPUShadeKey {
    uint32_t op_count, edge32;
    GPUAccelFragmentOp ops[GPU_SHADE_SPEC_OPS];
} GPUShadeKey;

typedef struct GPUShadePipeline {
    GPUShadeKey key;
    VkPipeline pipeline;
    bool failed;
} GPUShadePipeline;

struct GPUAccelProgram {
    void *clauses;
    size_t size;
    uint32_t preload, state;
    GPUAccelProgramCode code;
};

struct GPUAccel {
    VkInstance instance;
    VkPhysicalDevice physical;
    VkDevice device;
    VkQueue queue;
    uint32_t queue_family;
    VkCommandPool pool;
    VkCommandBuffer command;
    VkFence fence;
    VkDescriptorSetLayout set_layout;
    VkDescriptorPool descriptor_pool;
    VkDescriptorSet descriptor_set;
    VkPipelineLayout pipeline_layout;
    VkPipeline pipeline_clear, pipeline_draw, pipeline_shade, pipeline_render;
    VkBuffer image, input, clear_row;
    VkDeviceMemory image_memory, input_memory, clear_row_memory;
    void *image_host, *input_host, *clear_row_host;
    size_t image_size, input_size, clear_row_size;
    uint32_t clear_color;
    size_t clear_size;
    GPUAccelProgram programs[GPU_RENDER_PROGRAMS];
    unsigned program_count;
    /* Specialized shade pipelines take ~0.35 s each to build, so a thread
     * builds them while the interpreting pipeline covers the draws. */
    VkShaderModule shade_spec_module;
    GPUShadePipeline shade[GPU_SHADE_PIPELINES];
    unsigned shade_count;
    QemuMutex shade_lock;
    QemuCond shade_wake;
    QemuThread shade_thread;
    bool shade_thread_started, shade_stop;
};

static VkDeviceSize gpu_accel_align(VkDeviceSize size)
{
    return (size + 255) & ~(VkDeviceSize)255;
}

static bool gpu_accel_buffer(GPUAccel *metal, VkBuffer *buffer, VkDeviceMemory *memory,
                             void **host, size_t *capacity, size_t size)
{
    if (*capacity >= size) {
        return true;
    }
    if (*buffer != VK_NULL_HANDLE) {
        vkDeviceWaitIdle(metal->device);
        vkUnmapMemory(metal->device, *memory);
        vkDestroyBuffer(metal->device, *buffer, NULL);
        vkFreeMemory(metal->device, *memory, NULL);
        *buffer = VK_NULL_HANDLE;
        *memory = VK_NULL_HANDLE;
        *host = NULL;
        *capacity = 0;
    }
    VkBufferCreateInfo info = {
        .sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO,
        .size = size,
        .usage = VK_BUFFER_USAGE_STORAGE_BUFFER_BIT,
        .sharingMode = VK_SHARING_MODE_EXCLUSIVE,
    };
    if (vkCreateBuffer(metal->device, &info, NULL, buffer) != VK_SUCCESS) {
        return false;
    }
    VkMemoryRequirements requirements;
    vkGetBufferMemoryRequirements(metal->device, *buffer, &requirements);
    VkPhysicalDeviceMemoryProperties properties;
    vkGetPhysicalDeviceMemoryProperties(metal->physical, &properties);
    VkMemoryPropertyFlags flags = VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT |
                                  VK_MEMORY_PROPERTY_HOST_COHERENT_BIT;
    bool found = false;
    VkMemoryAllocateInfo allocate = {
        .sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO,
        .allocationSize = requirements.size,
    };
    for (uint32_t i = 0; i < properties.memoryTypeCount; i++) {
        if ((requirements.memoryTypeBits & (1u << i)) &&
            (properties.memoryTypes[i].propertyFlags & flags) == flags) {
            allocate.memoryTypeIndex = i;
            found = true;
            break;
        }
    }
    if (!found || vkAllocateMemory(metal->device, &allocate, NULL, memory) != VK_SUCCESS ||
        vkBindBufferMemory(metal->device, *buffer, *memory, 0) != VK_SUCCESS) {
        if (*memory != VK_NULL_HANDLE) {
            vkFreeMemory(metal->device, *memory, NULL);
        }
        vkDestroyBuffer(metal->device, *buffer, NULL);
        *buffer = VK_NULL_HANDLE;
        *memory = VK_NULL_HANDLE;
        return false;
    }
    if (vkMapMemory(metal->device, *memory, 0, VK_WHOLE_SIZE, 0, host) != VK_SUCCESS) {
        vkDestroyBuffer(metal->device, *buffer, NULL);
        vkFreeMemory(metal->device, *memory, NULL);
        *buffer = VK_NULL_HANDLE;
        *memory = VK_NULL_HANDLE;
        return false;
    }
    *capacity = size;
    return true;
}

static bool gpu_accel_has_extension(VkPhysicalDevice physical, const char *name)
{
    uint32_t count = 0;
    if (vkEnumerateDeviceExtensionProperties(physical, NULL, &count, NULL) != VK_SUCCESS) {
        return false;
    }
    VkExtensionProperties *available = calloc(count, sizeof(*available));
    bool found = false;
    if (available &&
        vkEnumerateDeviceExtensionProperties(physical, NULL, &count, available) == VK_SUCCESS) {
        for (uint32_t i = 0; i < count && !found; i++) {
            found = !strcmp(available[i].extensionName, name);
        }
    }
    free(available);
    return found;
}

/* A compute queue family on a device with shaderInt64, or -1. */
static int gpu_accel_compute_family(VkPhysicalDevice physical)
{
    VkPhysicalDeviceFeatures supported = {0};
    vkGetPhysicalDeviceFeatures(physical, &supported);
    if (!supported.shaderInt64) {
        return -1;
    }
    uint32_t count = 0;
    vkGetPhysicalDeviceQueueFamilyProperties(physical, &count, NULL);
    VkQueueFamilyProperties *families = calloc(count, sizeof(*families));
    int family = -1;
    if (families) {
        vkGetPhysicalDeviceQueueFamilyProperties(physical, &count, families);
        for (uint32_t i = 0; i < count && family < 0; i++) {
            if (families[i].queueFlags & VK_QUEUE_COMPUTE_BIT) {
                family = i;
            }
        }
    }
    free(families);
    return family;
}

/* Buffers stay mapped for the device's lifetime: MoltenVK rejects a second
 * map of the same allocation, and the storage is host-coherent anyway. */
static void *gpu_accel_map(void *host)
{
    return host;
}

static void *gpu_accel_shade_compiler(void *opaque)
{
    GPUAccel *metal = opaque;
    VkSpecializationMapEntry entries[sizeof(GPUShadeKey) / 4];
    for (unsigned i = 0; i < ARRAY_SIZE(entries); i++) {
        entries[i] = (VkSpecializationMapEntry){i, i * 4, 4};
    }
    qemu_mutex_lock(&metal->shade_lock);
    while (!metal->shade_stop) {
        GPUShadePipeline *p = NULL;
        for (unsigned i = 0; i < metal->shade_count && !p; i++) {
            if (!metal->shade[i].pipeline && !metal->shade[i].failed) {
                p = &metal->shade[i];
            }
        }
        if (!p) {
            qemu_cond_wait(&metal->shade_wake, &metal->shade_lock);
            continue;
        }
        GPUShadeKey key = p->key;
        qemu_mutex_unlock(&metal->shade_lock);
        VkSpecializationInfo spec = {
            .mapEntryCount = ARRAY_SIZE(entries),
            .pMapEntries = entries,
            .dataSize = sizeof(key),
            .pData = &key,
        };
        VkComputePipelineCreateInfo info = {
            .sType = VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO,
            .stage = {
                .sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO,
                .stage = VK_SHADER_STAGE_COMPUTE_BIT,
                .module = metal->shade_spec_module,
                .pName = "main",
                .pSpecializationInfo = &spec,
            },
            .layout = metal->pipeline_layout,
        };
        VkPipeline pipeline = VK_NULL_HANDLE;
        bool ok = vkCreateComputePipelines(metal->device, VK_NULL_HANDLE, 1, &info, NULL,
                                           &pipeline) == VK_SUCCESS;
        qemu_mutex_lock(&metal->shade_lock);
        p->pipeline = ok ? pipeline : VK_NULL_HANDLE;
        p->failed = !ok;
    }
    qemu_mutex_unlock(&metal->shade_lock);
    return NULL;
}

/* The pipeline specialized to key, or the interpreting one until it is built. */
static VkPipeline gpu_accel_shade_pipeline(GPUAccel *metal, const GPUShadeKey *key)
{
    if (!metal->shade_spec_module || key->op_count > GPU_SHADE_SPEC_OPS) {
        return metal->pipeline_shade;
    }
    VkPipeline pipeline = metal->pipeline_shade;
    qemu_mutex_lock(&metal->shade_lock);
    unsigned i;
    for (i = 0; i < metal->shade_count; i++) {
        if (!memcmp(&metal->shade[i].key, key, sizeof(*key))) {
            break;
        }
    }
    if (i < metal->shade_count) {
        if (metal->shade[i].pipeline) {
            pipeline = metal->shade[i].pipeline;
        }
    } else if (i < GPU_SHADE_PIPELINES) {
        metal->shade[i] = (GPUShadePipeline){.key = *key};
        metal->shade_count++;
        if (!metal->shade_thread_started) {
            metal->shade_thread_started = true;
            qemu_thread_create(&metal->shade_thread, "mali-g51-shade",
                               gpu_accel_shade_compiler, metal, QEMU_THREAD_JOINABLE);
        }
        qemu_cond_signal(&metal->shade_wake);
    }
    qemu_mutex_unlock(&metal->shade_lock);
    return pipeline;
}

static uint64_t gpu_accel_gcd(uint64_t a, uint64_t b)
{
    while (b) {
        uint64_t t = a % b;
        a = b;
        b = t;
    }
    return a;
}

/* Divide each edge function by the gcd of its steps, rounding the constant
 * down: the sign at every pixel, all the shader tests, is unchanged, and
 * the values usually shrink to fit int32. Returns whether they all do over
 * the triangle's bounds, where the extremes of a linear function lie at
 * the corners. */
static bool gpu_accel_reduce_edges(GPUAccelTriangle *t)
{
    bool fit = true;
    for (unsigned k = 0; k < 3; k++) {
        uint64_t g = gpu_accel_gcd(t->dx[k] < 0 ? -(uint64_t)t->dx[k] : t->dx[k],
                                   t->dy[k] < 0 ? -(uint64_t)t->dy[k] : t->dy[k]);
        if (!g) {
            t->edge[k] = t->edge[k] >= 0 ? 0 : -1;
        } else if (g > 1) {
            int64_t q = t->edge[k] / (int64_t)g;
            if (t->edge[k] % (int64_t)g < 0) {
                q--;
            }
            t->edge[k] = q;
            t->dx[k] /= (int64_t)g;
            t->dy[k] /= (int64_t)g;
        }
        for (unsigned c = 0; c < 4; c++) {
            int64_t x = c & 1 ? t->maxx : t->minx, y = c & 2 ? t->maxy : t->miny;
            int64_t v = t->edge[k] + t->dx[k] * x + t->dy[k] * y;
            fit = fit && v >= INT32_MIN && v <= INT32_MAX;
        }
    }
    return fit;
}

GPUAccel *gpu_accel_create(void)
{
    GPUAccel *metal = calloc(1, sizeof(*metal));
    if (!metal) {
        return NULL;
    }
    qemu_mutex_init(&metal->shade_lock);
    qemu_cond_init(&metal->shade_wake);
    VkApplicationInfo app = {
        .sType = VK_STRUCTURE_TYPE_APPLICATION_INFO,
        .apiVersion = VK_API_VERSION_1_1,
    };
    /* MoltenVK only enumerates its device when asked, via the portability
     * enumeration extension on macOS/iOS builds. */
    const char *instance_extensions[2];
    uint32_t instance_extension_count = 0;
    bool portability = false;
    uint32_t extension_count = 0;
    if (vkEnumerateInstanceExtensionProperties(NULL, &extension_count, NULL) ==
        VK_SUCCESS && extension_count) {
        VkExtensionProperties *available = calloc(extension_count, sizeof(*available));
        if (available &&
            vkEnumerateInstanceExtensionProperties(NULL, &extension_count, available) ==
            VK_SUCCESS) {
            for (uint32_t i = 0; i < extension_count; i++) {
                if (!strcmp(available[i].extensionName,
                            VK_KHR_PORTABILITY_ENUMERATION_EXTENSION_NAME)) {
                    instance_extensions[instance_extension_count++] =
                        VK_KHR_PORTABILITY_ENUMERATION_EXTENSION_NAME;
                    portability = true;
                } else if (!strcmp(available[i].extensionName,
                                   VK_KHR_GET_PHYSICAL_DEVICE_PROPERTIES_2_EXTENSION_NAME)) {
                    instance_extensions[instance_extension_count++] =
                        VK_KHR_GET_PHYSICAL_DEVICE_PROPERTIES_2_EXTENSION_NAME;
                }
            }
        }
        free(available);
    }
    VkInstanceCreateInfo instance_info = {
        .sType = VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO,
        .pApplicationInfo = &app,
        .enabledExtensionCount = instance_extension_count,
        .ppEnabledExtensionNames = instance_extensions,
        .flags = portability ? VK_INSTANCE_CREATE_ENUMERATE_PORTABILITY_BIT_KHR : 0,
    };
    if (vkCreateInstance(&instance_info, NULL, &metal->instance) != VK_SUCCESS) {
        gpu_accel_destroy(metal);
        return NULL;
    }
    uint32_t count = 0;
    if (vkEnumeratePhysicalDevices(metal->instance, &count, NULL) != VK_SUCCESS || !count) {
        gpu_accel_destroy(metal);
        return NULL;
    }
    VkPhysicalDevice *devices = calloc(count, sizeof(*devices));
    if (!devices ||
        vkEnumeratePhysicalDevices(metal->instance, &count, devices) != VK_SUCCESS) {
        free(devices);
        gpu_accel_destroy(metal);
        return NULL;
    }
    /* A hardware GPU over a software rasteriser such as lavapipe. */
    int best_rank = -1;
    for (uint32_t i = 0; i < count; i++) {
        int family = gpu_accel_compute_family(devices[i]);
        if (family < 0) {
            continue;
        }
        VkPhysicalDeviceProperties properties;
        vkGetPhysicalDeviceProperties(devices[i], &properties);
        int rank = properties.deviceType == VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU ? 3 :
                   properties.deviceType == VK_PHYSICAL_DEVICE_TYPE_INTEGRATED_GPU ? 2 :
                   properties.deviceType == VK_PHYSICAL_DEVICE_TYPE_CPU ? 0 : 1;
        if (rank > best_rank) {
            best_rank = rank;
            metal->physical = devices[i];
            metal->queue_family = family;
        }
    }
    free(devices);
    if (best_rank < 0) {
        gpu_accel_destroy(metal);
        return NULL;
    }
    VkPhysicalDeviceFeatures features = {0};
    features.shaderInt64 = VK_TRUE;
    /* Required wherever the implementation advertises it (MoltenVK). */
    const char *device_extensions[] = {"VK_KHR_portability_subset"};
    bool subset = gpu_accel_has_extension(metal->physical, device_extensions[0]);
    float priority = 1.0f;
    VkDeviceQueueCreateInfo queue_info = {
        .sType = VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO,
        .queueFamilyIndex = metal->queue_family,
        .queueCount = 1,
        .pQueuePriorities = &priority,
    };
    VkDeviceCreateInfo device_info = {
        .sType = VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO,
        .queueCreateInfoCount = 1,
        .pQueueCreateInfos = &queue_info,
        .pEnabledFeatures = &features,
        .enabledExtensionCount = subset ? 1 : 0,
        .ppEnabledExtensionNames = device_extensions,
    };
    if (vkCreateDevice(metal->physical, &device_info, NULL, &metal->device) != VK_SUCCESS) {
        gpu_accel_destroy(metal);
        return NULL;
    }
    vkGetDeviceQueue(metal->device, metal->queue_family, 0, &metal->queue);

    VkCommandPoolCreateInfo pool_info = {
        .sType = VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO,
        .flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT,
        .queueFamilyIndex = metal->queue_family,
    };
    if (vkCreateCommandPool(metal->device, &pool_info, NULL, &metal->pool) != VK_SUCCESS) {
        gpu_accel_destroy(metal);
        return NULL;
    }
    VkCommandBufferAllocateInfo buffer_info = {
        .sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO,
        .commandPool = metal->pool,
        .level = VK_COMMAND_BUFFER_LEVEL_PRIMARY,
        .commandBufferCount = 1,
    };
    if (vkAllocateCommandBuffers(metal->device, &buffer_info, &metal->command) != VK_SUCCESS) {
        gpu_accel_destroy(metal);
        return NULL;
    }
    VkFenceCreateInfo fence_info = {.sType = VK_STRUCTURE_TYPE_FENCE_CREATE_INFO};
    if (vkCreateFence(metal->device, &fence_info, NULL, &metal->fence) != VK_SUCCESS) {
        gpu_accel_destroy(metal);
        return NULL;
    }

    VkDescriptorSetLayoutBinding bindings[10];
    memset(bindings, 0, sizeof(bindings));
    for (unsigned i = 0; i < 10; i++) {
        bindings[i].binding = i;
        bindings[i].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
        bindings[i].descriptorCount = 1;
        bindings[i].stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
    }
    VkDescriptorSetLayoutCreateInfo layout_info = {
        .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO,
        .bindingCount = 10,
        .pBindings = bindings,
    };
    if (vkCreateDescriptorSetLayout(metal->device, &layout_info, NULL,
                                    &metal->set_layout) != VK_SUCCESS) {
        gpu_accel_destroy(metal);
        return NULL;
    }
    VkPushConstantRange push = {
        .stageFlags = VK_SHADER_STAGE_COMPUTE_BIT,
        .offset = 0,
        .size = sizeof(uint32_t),
    };
    VkPipelineLayoutCreateInfo pipeline_layout_info = {
        .sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO,
        .setLayoutCount = 1,
        .pSetLayouts = &metal->set_layout,
        .pushConstantRangeCount = 1,
        .pPushConstantRanges = &push,
    };
    if (vkCreatePipelineLayout(metal->device, &pipeline_layout_info, NULL,
                               &metal->pipeline_layout) != VK_SUCCESS) {
        gpu_accel_destroy(metal);
        return NULL;
    }
    VkDescriptorPoolSize pool_size = {
        .type = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,
        .descriptorCount = 10,
    };
    VkDescriptorPoolCreateInfo descriptor_pool_info = {
        .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO,
        .maxSets = 1,
        .poolSizeCount = 1,
        .pPoolSizes = &pool_size,
    };
    if (vkCreateDescriptorPool(metal->device, &descriptor_pool_info, NULL,
                               &metal->descriptor_pool) != VK_SUCCESS) {
        gpu_accel_destroy(metal);
        return NULL;
    }
    VkDescriptorSetAllocateInfo di = {
        .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO,
        .descriptorPool = metal->descriptor_pool,
        .descriptorSetCount = 1,
        .pSetLayouts = &metal->set_layout,
    };
    if (vkAllocateDescriptorSets(metal->device, &di, &metal->descriptor_set) != VK_SUCCESS) {
        gpu_accel_destroy(metal);
        return NULL;
    }

    struct { const uint32_t *code; size_t size; VkPipeline *pipeline; } shaders[] = {
        {gpu_vulkan_clear_spv, sizeof(gpu_vulkan_clear_spv), &metal->pipeline_clear},
        {gpu_vulkan_draw_spv, sizeof(gpu_vulkan_draw_spv), &metal->pipeline_draw},
        {gpu_vulkan_shade_spv, sizeof(gpu_vulkan_shade_spv), &metal->pipeline_shade},
        {gpu_vulkan_render_spv, sizeof(gpu_vulkan_render_spv), &metal->pipeline_render},
    };
    for (unsigned i = 0; i < 4; i++) {
        VkShaderModuleCreateInfo module_info = {
            .sType = VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO,
            .codeSize = shaders[i].size,
            .pCode = shaders[i].code,
        };
        VkShaderModule module = VK_NULL_HANDLE;
        if (vkCreateShaderModule(metal->device, &module_info, NULL, &module) != VK_SUCCESS) {
            gpu_accel_destroy(metal);
            return NULL;
        }
        VkComputePipelineCreateInfo pipeline_info = {
            .sType = VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO,
            .stage = {
                .sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO,
                .stage = VK_SHADER_STAGE_COMPUTE_BIT,
                .module = module,
                .pName = "main",
            },
            .layout = metal->pipeline_layout,
        };
        VkResult result = vkCreateComputePipelines(metal->device, VK_NULL_HANDLE, 1,
                                                   &pipeline_info, NULL, shaders[i].pipeline);
        vkDestroyShaderModule(metal->device, module, NULL);
        if (result != VK_SUCCESS) {
            gpu_accel_destroy(metal);
            return NULL;
        }
    }
    VkShaderModuleCreateInfo spec_info = {
        .sType = VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO,
        .codeSize = sizeof(gpu_vulkan_shade_spec_spv),
        .pCode = gpu_vulkan_shade_spec_spv,
    };
    if (vkCreateShaderModule(metal->device, &spec_info, NULL,
                             &metal->shade_spec_module) != VK_SUCCESS) {
        metal->shade_spec_module = VK_NULL_HANDLE;
    }
    return metal;
}

void gpu_accel_destroy(GPUAccel *metal)
{
    if (!metal) {
        return;
    }
    for (unsigned i = 0; i < metal->program_count; i++) {
        free(metal->programs[i].clauses);
    }
    if (metal->shade_thread_started) {
        qemu_mutex_lock(&metal->shade_lock);
        metal->shade_stop = true;
        qemu_cond_signal(&metal->shade_wake);
        qemu_mutex_unlock(&metal->shade_lock);
        qemu_thread_join(&metal->shade_thread);
    }
    if (metal->device) {
        vkDeviceWaitIdle(metal->device);
        for (unsigned i = 0; i < metal->shade_count; i++) {
            if (metal->shade[i].pipeline) {
                vkDestroyPipeline(metal->device, metal->shade[i].pipeline, NULL);
            }
        }
        if (metal->shade_spec_module) {
            vkDestroyShaderModule(metal->device, metal->shade_spec_module, NULL);
        }
        if (metal->pipeline_clear) {
            vkDestroyPipeline(metal->device, metal->pipeline_clear, NULL);
        }
        if (metal->pipeline_draw) {
            vkDestroyPipeline(metal->device, metal->pipeline_draw, NULL);
        }
        if (metal->pipeline_shade) {
            vkDestroyPipeline(metal->device, metal->pipeline_shade, NULL);
        }
        if (metal->pipeline_render) {
            vkDestroyPipeline(metal->device, metal->pipeline_render, NULL);
        }
        if (metal->descriptor_pool) {
            vkDestroyDescriptorPool(metal->device, metal->descriptor_pool, NULL);
        }
        if (metal->pipeline_layout) {
            vkDestroyPipelineLayout(metal->device, metal->pipeline_layout, NULL);
        }
        if (metal->set_layout) {
            vkDestroyDescriptorSetLayout(metal->device, metal->set_layout, NULL);
        }
        if (metal->fence) {
            vkDestroyFence(metal->device, metal->fence, NULL);
        }
        if (metal->pool) {
            vkDestroyCommandPool(metal->device, metal->pool, NULL);
        }
        if (metal->clear_row) {
            vkUnmapMemory(metal->device, metal->clear_row_memory);
            vkDestroyBuffer(metal->device, metal->clear_row, NULL);
            vkFreeMemory(metal->device, metal->clear_row_memory, NULL);
        }
        if (metal->input) {
            vkUnmapMemory(metal->device, metal->input_memory);
            vkDestroyBuffer(metal->device, metal->input, NULL);
            vkFreeMemory(metal->device, metal->input_memory, NULL);
        }
        if (metal->image) {
            vkUnmapMemory(metal->device, metal->image_memory);
            vkDestroyBuffer(metal->device, metal->image, NULL);
            vkFreeMemory(metal->device, metal->image_memory, NULL);
        }
        vkDestroyDevice(metal->device, NULL);
    }
    if (metal->instance) {
        vkDestroyInstance(metal->instance, NULL);
    }
    qemu_cond_destroy(&metal->shade_wake);
    qemu_mutex_destroy(&metal->shade_lock);
    free(metal);
}

/* Offsets into the input buffer for each binding; a size of zero binds the
 * whole buffer, which is harmless because the shader will not read it. */
typedef struct GPUAccelBinding {
    VkBuffer buffer;
    VkDeviceSize offset;
    VkDeviceSize range;
} GPUAccelBinding;

static void gpu_accel_bind(GPUAccel *metal, const GPUAccelBinding *in)
{
    VkDescriptorBufferInfo infos[10];
    VkWriteDescriptorSet writes[10];
    memset(writes, 0, sizeof(writes));
    for (unsigned i = 0; i < 10; i++) {
        infos[i].buffer = in[i].buffer;
        infos[i].offset = in[i].offset;
        infos[i].range = in[i].range ? in[i].range : VK_WHOLE_SIZE;
        writes[i].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
        writes[i].dstSet = metal->descriptor_set;
        writes[i].dstBinding = i;
        writes[i].descriptorCount = 1;
        writes[i].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
        writes[i].pBufferInfo = &infos[i];
    }
    vkUpdateDescriptorSets(metal->device, 10, writes, 0, NULL);
}

static bool gpu_accel_submit(GPUAccel *metal, VkPipeline pipeline,
                             const GPUAccelBinding *in, uint32_t x, uint32_t y,
                             const uint32_t *push, size_t push_size)
{
    gpu_accel_bind(metal, in);
    vkResetCommandBuffer(metal->command, 0);
    VkCommandBufferBeginInfo begin = {
        .sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO,
        .flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT,
    };
    if (vkBeginCommandBuffer(metal->command, &begin) != VK_SUCCESS) {
        return false;
    }
    vkCmdBindPipeline(metal->command, VK_PIPELINE_BIND_POINT_COMPUTE, pipeline);
    vkCmdBindDescriptorSets(metal->command, VK_PIPELINE_BIND_POINT_COMPUTE,
                            metal->pipeline_layout, 0, 1, &metal->descriptor_set, 0, NULL);
    if (push && push_size) {
        vkCmdPushConstants(metal->command, metal->pipeline_layout, VK_SHADER_STAGE_COMPUTE_BIT,
                           0, push_size, push);
    }
    vkCmdDispatch(metal->command, (x + 31) / 32, (y + 3) / 4, 1);
    vkEndCommandBuffer(metal->command);
    VkSubmitInfo submit = {
        .sType = VK_STRUCTURE_TYPE_SUBMIT_INFO,
        .commandBufferCount = 1,
        .pCommandBuffers = &metal->command,
    };
    vkResetFences(metal->device, 1, &metal->fence);
    if (vkQueueSubmit(metal->queue, 1, &submit, metal->fence) != VK_SUCCESS) {
        return false;
    }
    return vkWaitForFences(metal->device, 1, &metal->fence, VK_TRUE, UINT64_MAX) ==
           VK_SUCCESS;
}

uint8_t *gpu_accel_clear_row(GPUAccel *metal, uint32_t color, size_t size)
{
    if (metal->clear_size < size || metal->clear_color != color) {
        metal->clear_size = 0;
        size_t bytes = gpu_accel_align(size);
        if (!gpu_accel_buffer(metal, &metal->clear_row, &metal->clear_row_memory,
                              &metal->clear_row_host, &metal->clear_row_size, bytes)) {
            return NULL;
        }
        GPUAccelBinding in[10];
        memset(in, 0, sizeof(in));
        in[0] = (GPUAccelBinding){metal->clear_row, 0, bytes};
        if (!gpu_accel_submit(metal, metal->pipeline_clear, in, size / 4, 1,
                              &color, sizeof(color))) {
            return NULL;
        }
        metal->clear_color = color;
        metal->clear_size = size;
    }
    return gpu_accel_map(metal->clear_row_host);
}

bool gpu_accel_draw(GPUAccel *metal, const GPUAccelDraw *draw,
                    uint8_t *image, size_t stride,
                    const uint8_t *texture, size_t texture_size,
                    const uint32_t *axes, size_t axes_size,
                    const void *tiles, const uint32_t *lookup, uint32_t *pixels)
{
    size_t row_size = draw->width * 4;
    size_t image_bytes = row_size * draw->height;
    size_t draw_size = sizeof(*draw);
    size_t texture_offset = gpu_accel_align(draw_size);
    size_t axes_offset = texture_offset + gpu_accel_align(texture_size);
    size_t tiles_offset = axes_offset + gpu_accel_align(axes_size);
    size_t stats_offset = tiles_offset + (tiles ? 8192 : 0);
    size_t lookup_offset = lookup ? stats_offset + 256 : stats_offset;
    size_t lookup_size = draw->mode == GPU_DRAW_PREMULTIPLIED ? 1024 : 4096;
    size_t input_size = stats_offset + 256 + (lookup ? lookup_size : 0);
    if (!gpu_accel_buffer(metal, &metal->image, &metal->image_memory, &metal->image_host,
                          &metal->image_size, image_bytes) ||
        !gpu_accel_buffer(metal, &metal->input, &metal->input_memory, &metal->input_host,
                          &metal->input_size, input_size)) {
        return false;
    }
    uint8_t *scratch = gpu_accel_map(metal->image_host);
    uint8_t *input = gpu_accel_map(metal->input_host);
    if (!scratch || !input) {
        return false;
    }
    memcpy(input, draw, draw_size);
    uint32_t *stats = (uint32_t *)(input + stats_offset);
    stats[0] = stats[1] = 0;
    if (texture) {
        memcpy(input + texture_offset, texture, texture_size);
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
    GPUAccelBinding in[10];
    memset(in, 0, sizeof(in));
    in[0] = (GPUAccelBinding){metal->image, 0, image_bytes};
    in[1] = (GPUAccelBinding){metal->input, 0, draw_size};
    in[2] = (GPUAccelBinding){metal->input, texture_offset, texture_size};
    in[3] = (GPUAccelBinding){metal->input, axes_offset, axes_size};
    in[4] = (GPUAccelBinding){metal->input, tiles_offset, tiles ? 8192 : 0};
    in[5] = (GPUAccelBinding){metal->input, lookup_offset, lookup ? lookup_size : 0};
    in[6] = (GPUAccelBinding){metal->input, stats_offset, 256};
    if (!gpu_accel_submit(metal, metal->pipeline_draw, in, draw->width, draw->height,
                          NULL, 0) || stats[1]) {
        return false;
    }
    for (unsigned y = 0; y < draw->height; y++) {
        memcpy(image + y * stride, scratch + y * row_size, row_size);
    }
    *pixels = stats[0];
    return true;
}

bool gpu_accel_shade(GPUAccel *metal, const GPUAccelDraw *draw,
                     const GPUAccelFragment *fragment, const GPUAccelFragmentOp *ops,
                     const uint32_t *constants, unsigned constant_count,
                     const uint8_t *texture[2], const uint32_t *varyings, size_t varying_count,
                     const GPUAccelTriangle *triangles, const void *tiles,
                     uint8_t *image, size_t stride, uint32_t *pixels)
{
    size_t row_size = draw->width * 4;
    size_t image_bytes = row_size * draw->height;
    size_t texture_size[2];
    for (unsigned i = 0; i < 2; i++) {
        texture_size[i] = (size_t)fragment->texture[i].width *
                          fragment->texture[i].height * 4;
    }
    size_t draw_size = sizeof(*draw);
    size_t texture_offset = gpu_accel_align(draw_size);
    size_t varying_offset = texture_offset + gpu_accel_align(texture_size[0] + texture_size[1]);
    size_t tiles_offset = varying_offset + gpu_accel_align(varying_count * sizeof(*varyings));
    size_t fragment_offset = tiles_offset + (tiles ? 8192 : 0);
    size_t stats_offset = fragment_offset + gpu_accel_align(sizeof(*fragment));
    size_t ops_offset = stats_offset + 256;
    size_t constants_offset = ops_offset + gpu_accel_align(fragment->op_count * sizeof(*ops));
    size_t triangles_offset = constants_offset +
                              gpu_accel_align(constant_count * sizeof(*constants));
    size_t end = triangles_offset +
                 gpu_accel_align((draw->count ? draw->count : 1) * sizeof(*triangles));
    if (!gpu_accel_buffer(metal, &metal->image, &metal->image_memory, &metal->image_host,
                          &metal->image_size, image_bytes) ||
        !gpu_accel_buffer(metal, &metal->input, &metal->input_memory, &metal->input_host,
                          &metal->input_size, end)) {
        return false;
    }
    uint8_t *scratch = gpu_accel_map(metal->image_host);
    uint8_t *input = gpu_accel_map(metal->input_host);
    if (!scratch || !input) {
        return false;
    }
    memcpy(input, draw, draw_size);
    if (texture_size[0]) {
        memcpy(input + texture_offset, texture[0], texture_size[0]);
    }
    if (texture_size[1]) {
        memcpy(input + texture_offset + texture_size[0], texture[1], texture_size[1]);
    }
    if (varying_count) {
        memcpy(input + varying_offset, varyings, varying_count * sizeof(*varyings));
    }
    if (tiles) {
        memcpy(input + tiles_offset, tiles, 8192);
    }
    memcpy(input + fragment_offset, fragment, sizeof(*fragment));
    uint32_t *stats = (uint32_t *)(input + stats_offset);
    stats[0] = stats[1] = 0;
    memcpy(input + ops_offset, ops, fragment->op_count * sizeof(*ops));
    memcpy(input + constants_offset, constants, constant_count * sizeof(*constants));
    GPUShadeKey key = {.op_count = fragment->op_count, .edge32 = 1};
    if (key.op_count <= GPU_SHADE_SPEC_OPS) {
        memcpy(key.ops, ops, key.op_count * sizeof(*ops));
    }
    GPUAccelTriangle *reduced = (GPUAccelTriangle *)(input + triangles_offset);
    for (unsigned i = 0; i < draw->count; i++) {
        reduced[i] = triangles[i];
        key.edge32 &= gpu_accel_reduce_edges(&reduced[i]);
    }
    for (unsigned y = 0; y < draw->height; y++) {
        memcpy(scratch + y * row_size, image + y * stride, row_size);
    }
    GPUAccelBinding in[10];
    memset(in, 0, sizeof(in));
    in[0] = (GPUAccelBinding){metal->image, 0, image_bytes};
    in[1] = (GPUAccelBinding){metal->input, 0, draw_size};
    in[2] = (GPUAccelBinding){metal->input, texture_offset, texture_size[0] + texture_size[1]};
    in[3] = (GPUAccelBinding){metal->input, varying_offset, varying_count * sizeof(*varyings)};
    in[4] = (GPUAccelBinding){metal->input, tiles_offset, tiles ? 8192 : 0};
    in[5] = (GPUAccelBinding){metal->input, fragment_offset, sizeof(*fragment)};
    in[6] = (GPUAccelBinding){metal->input, stats_offset, 256};
    in[7] = (GPUAccelBinding){metal->input, ops_offset, fragment->op_count * sizeof(*ops)};
    in[8] = (GPUAccelBinding){metal->input, constants_offset, constant_count * sizeof(*constants)};
    in[9] = (GPUAccelBinding){metal->input, triangles_offset, (draw->count ? draw->count : 1) * sizeof(*triangles)};
    VkPipeline pipeline = gpu_accel_shade_pipeline(metal, &key);
    if (!gpu_accel_submit(metal, pipeline, in, draw->width, draw->height,
                          NULL, 0) || stats[1]) {
        return false;
    }
    for (unsigned y = 0; y < draw->height; y++) {
        memcpy(image + y * stride, scratch + y * row_size, row_size);
    }
    *pixels = stats[0];
    return true;
}

GPUAccelProgram *gpu_accel_get_program(GPUAccel *metal, const void *clauses, size_t size,
                                       uint32_t preload, uint32_t state,
                                       GPUAccelLowerProgram lower, const void *opaque)
{
    for (unsigned i = 0; i < metal->program_count; i++) {
        GPUAccelProgram *p = &metal->programs[i];
        if (p->size == size && p->preload == preload && p->state == state &&
            !memcmp(p->clauses, clauses, size)) {
            return p;
        }
    }
    if (metal->program_count == GPU_RENDER_PROGRAMS) {
        return NULL;
    }
    GPUAccelProgram *p = &metal->programs[metal->program_count];
    if (!lower(opaque, &p->code) || !p->code.op_count) {
        return NULL;
    }
    void *key = malloc(size);
    if (!key) {
        return NULL;
    }
    memcpy(key, clauses, size);
    metal->program_count++;
    p->clauses = key;
    p->size = size;
    p->preload = preload;
    p->state = state;
    return p;
}

const GPUAccelProgramCode *gpu_accel_program_code(const GPUAccelProgram *program)
{
    return &program->code;
}

bool gpu_accel_render(GPUAccel *metal, const GPUAccelRender *draw,
                      const GPUAccelVertex *vertices, unsigned count,
                      const uint32_t *spans, size_t span_count,
                      const uint32_t *axes, size_t axis_count,
                      const uint8_t *texture, uint8_t *image, size_t stride,
                      GPUAccelProgram *program, const uint32_t *constants,
                      uint32_t expected_pixels)
{
    size_t row_size = draw->width * 4;
    size_t image_bytes = row_size * draw->height;
    size_t draw_size = sizeof(*draw);
    size_t vertex_size = count * sizeof(*vertices);
    size_t span_bytes = span_count * sizeof(*spans);
    size_t axis_bytes = axis_count ? axis_count * sizeof(*axes) : 4;
    size_t texture_bytes = (size_t)draw->texture.width * draw->texture.height * 4;
    unsigned op_count = program ? program->code.op_count : 0;
    unsigned constant_count = program ? program->code.constant_count : 0;
    uint32_t info[4] = {count, op_count, constant_count, program ? 1u : 0u};
    /* Bindings 8 and 9 always bind at least a word, so reserve it. */
    size_t constant_bytes = constant_count ? constant_count * sizeof(*constants) : 4;
    size_t op_bytes = op_count ? op_count * sizeof(*program->code.ops) : 4;
    size_t vertex_offset = gpu_accel_align(draw_size);
    size_t span_offset = vertex_offset + gpu_accel_align(vertex_size);
    size_t axis_offset = span_offset + gpu_accel_align(span_bytes);
    size_t texture_offset = axis_offset + gpu_accel_align(axis_bytes);
    size_t info_offset = texture_offset + gpu_accel_align(texture_bytes);
    size_t stats_offset = info_offset + gpu_accel_align(sizeof(info));
    size_t constants_offset = stats_offset + gpu_accel_align(8);
    size_t ops_offset = constants_offset + gpu_accel_align(constant_bytes);
    size_t input_size = ops_offset + gpu_accel_align(op_bytes);
    if (!gpu_accel_buffer(metal, &metal->image, &metal->image_memory, &metal->image_host,
                          &metal->image_size, image_bytes) ||
        !gpu_accel_buffer(metal, &metal->input, &metal->input_memory, &metal->input_host,
                          &metal->input_size, input_size)) {
        return false;
    }
    uint8_t *scratch = gpu_accel_map(metal->image_host);
    uint8_t *input = gpu_accel_map(metal->input_host);
    if (!scratch || !input) {
        return false;
    }
    memcpy(input, draw, draw_size);
    memcpy(input + vertex_offset, vertices, vertex_size);
    memcpy(input + span_offset, spans, span_bytes);
    memcpy(input + axis_offset, axes, axis_count ? axis_count * sizeof(*axes) : 0);
    if (texture) {
        memcpy(input + texture_offset, texture, texture_bytes);
    }
    memcpy(input + info_offset, info, sizeof(info));
    uint32_t *stats = (uint32_t *)(input + stats_offset);
    stats[0] = stats[1] = 0;
    if (program) {
        memcpy(input + constants_offset, constants, constant_count * sizeof(*constants));
        memcpy(input + ops_offset, program->code.ops, op_count * sizeof(*program->code.ops));
    }
    for (unsigned y = 0; y < draw->height; y++) {
        memcpy(scratch + y * row_size, image + y * stride, row_size);
    }
    GPUAccelBinding in[10];
    memset(in, 0, sizeof(in));
    in[0] = (GPUAccelBinding){metal->image, 0, image_bytes};
    in[1] = (GPUAccelBinding){metal->input, 0, draw_size};
    in[2] = (GPUAccelBinding){metal->input, vertex_offset, vertex_size};
    in[3] = (GPUAccelBinding){metal->input, span_offset, span_bytes};
    in[4] = (GPUAccelBinding){metal->input, axis_offset, axis_bytes};
    in[5] = (GPUAccelBinding){metal->input, texture_offset, texture_bytes};
    in[6] = (GPUAccelBinding){metal->input, info_offset, sizeof(info)};
    in[7] = (GPUAccelBinding){metal->input, stats_offset, 8};
    in[8] = (GPUAccelBinding){metal->input, constants_offset, constant_bytes};
    in[9] = (GPUAccelBinding){metal->input, ops_offset, op_bytes};
    if (!gpu_accel_submit(metal, metal->pipeline_render, in, draw->width, draw->height,
                          NULL, 0) || stats[1] || stats[0] != expected_pixels) {
        return false;
    }
    for (unsigned y = 0; y < draw->height; y++) {
        memcpy(image + y * stride, scratch + y * row_size, row_size);
    }
    return true;
}

#else /* !CONFIG_MALI_GPU_VULKAN */

GPUAccel *gpu_accel_create(void) { return NULL; }
void gpu_accel_destroy(GPUAccel *metal) { (void)metal; }
uint8_t *gpu_accel_clear_row(GPUAccel *metal, uint32_t color, size_t size)
{ (void)metal; (void)color; (void)size; return NULL; }
bool gpu_accel_draw(GPUAccel *metal, const GPUAccelDraw *draw, uint8_t *image, size_t stride,
                    const uint8_t *texture, size_t texture_size, const uint32_t *axes,
                    size_t axes_size, const void *tiles, const uint32_t *lookup, uint32_t *pixels)
{ (void)metal; (void)draw; (void)image; (void)stride; (void)texture; (void)texture_size;
  (void)axes; (void)axes_size; (void)tiles; (void)lookup; (void)pixels; return false; }
bool gpu_accel_shade(GPUAccel *metal, const GPUAccelDraw *draw, const GPUAccelFragment *fragment,
                     const GPUAccelFragmentOp *ops, const uint32_t *constants,
                     unsigned constant_count, const uint8_t *texture[2],
                     const uint32_t *varyings, size_t varying_count,
                     const GPUAccelTriangle *triangles, const void *tiles, uint8_t *image,
                     size_t stride, uint32_t *pixels)
{ (void)metal; (void)draw; (void)fragment; (void)ops; (void)constants; (void)constant_count;
  (void)texture; (void)varyings; (void)varying_count; (void)triangles; (void)tiles;
  (void)image; (void)stride; (void)pixels; return false; }
GPUAccelProgram *gpu_accel_get_program(GPUAccel *metal, const void *clauses, size_t size,
                                       uint32_t preload, uint32_t state,
                                       GPUAccelLowerProgram lower, const void *opaque)
{ (void)metal; (void)clauses; (void)size; (void)preload; (void)state; (void)lower;
  (void)opaque; return NULL; }
const GPUAccelProgramCode *gpu_accel_program_code(const GPUAccelProgram *program)
{ (void)program; return NULL; }
bool gpu_accel_render(GPUAccel *metal, const GPUAccelRender *draw, const GPUAccelVertex *vertices,
                      unsigned count, const uint32_t *spans, size_t span_count,
                      const uint32_t *axes, size_t axis_count, const uint8_t *texture,
                      uint8_t *image, size_t stride, GPUAccelProgram *program,
                      const uint32_t *constants, uint32_t expected_pixels)
{ (void)metal; (void)draw; (void)vertices; (void)count; (void)spans; (void)span_count;
  (void)axes; (void)axis_count; (void)texture; (void)image; (void)stride; (void)program;
  (void)constants; (void)expected_pixels; return false; }

#endif
