/*
 * Telechips video clock controller
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_TCC_VIDEO_CKC_H
#define HW_MISC_TCC_VIDEO_CKC_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_TCC_VIDEO_CKC "tcc-video-ckc"
OBJECT_DECLARE_SIMPLE_TYPE(TccVideoCkcState, TCC_VIDEO_CKC)

#define TCC_VIDEO_CKC_SIZE 0x3c

struct TccVideoCkcState {
    SysBusDevice parent_obj;

    MemoryRegion mmio;
    uint32_t regs[TCC_VIDEO_CKC_SIZE / 4];
};

#endif
