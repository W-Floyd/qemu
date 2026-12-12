/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef HW_DISPLAY_TCC_VIOC_H
#define HW_DISPLAY_TCC_VIOC_H

#include "hw/core/qdev.h"
#include "qemu/thread.h"

/*
 * The GPU composites into a buffer the display controller scans out. Both
 * run outside the BQL, so they share one lock: the scanout takes it and
 * skips the frame rather than tearing a half-written composition.
 */
QemuMutex *mali_g51_framebuffer_lock(DeviceState *gpu);
void tcc_vioc_set_framebuffer_lock(DeviceState *vioc, QemuMutex *lock);

#endif
