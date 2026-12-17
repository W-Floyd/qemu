# SPDX-License-Identifier: GPL-2.0-or-later
# Compile the Mali-G51 Vulkan compute shaders at build time. The SPIR-V
# lives in a generated header, never checked in precompiled.

vulkan_shaders = [
  ['clear', 'gpu_vulkan_clear_spv'],
  ['draw', 'gpu_vulkan_draw_spv'],
  ['shade', 'gpu_vulkan_shade_spv'],
  ['render', 'gpu_vulkan_render_spv'],
]

foreach e : vulkan_shaders
  output = 'vulkan-@0@.h'.format(e[0])
  genh += custom_target(
    output,
    input: files('@0@.comp'.format(e[0])),
    output: output,
    command: [glsltoc, glslc, '@INPUT@', '@OUTPUT@', e[1]],
    depend_files: files('common.glsl'),
  )
endforeach
