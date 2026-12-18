# SPDX-License-Identifier: GPL-2.0-or-later
# Compile the Mali-G51 Vulkan compute shaders at build time. The SPIR-V
# lives in a generated header, never checked in precompiled.

# The specialized shade variant is left unoptimized: glslc would inline the
# whole op evaluator into every step, while the Metal compiler only does so
# after specialization has folded away all but the program's own ops.
vulkan_shaders = [
  ['clear', 'clear', 'gpu_vulkan_clear_spv', []],
  ['draw', 'draw', 'gpu_vulkan_draw_spv', []],
  ['shade', 'shade', 'gpu_vulkan_shade_spv', []],
  ['shade', 'shade-spec', 'gpu_vulkan_shade_spec_spv', ['-O0', '-DSHADE_SPECIALIZED']],
  ['render', 'render', 'gpu_vulkan_render_spv', []],
]

foreach e : vulkan_shaders
  output = 'vulkan-@0@.h'.format(e[1])
  genh += custom_target(
    output,
    input: files('@0@.comp'.format(e[0])),
    output: output,
    command: [glsltoc, glslc, '@INPUT@', '@OUTPUT@', e[2]] + e[3],
    depend_files: files('common.glsl'),
  )
endforeach
