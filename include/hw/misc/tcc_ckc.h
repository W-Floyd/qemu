/*
 * Telechips clock controller (CKC)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_TCC_CKC_H
#define HW_MISC_TCC_CKC_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_TCC_CKC "tcc-ckc"
OBJECT_DECLARE_SIMPLE_TYPE(TccCkcState, TCC_CKC)

#define TCC_CKC_MMIO_SIZE 0x1000

struct TccCkcState {
    SysBusDevice parent_obj;

    MemoryRegion mmio;
    uint32_t regs[TCC_CKC_MMIO_SIZE / 4];
};

#endif
