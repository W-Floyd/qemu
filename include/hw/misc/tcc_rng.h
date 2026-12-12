/*
 * Telechips random number generator
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_MISC_TCC_RNG_H
#define HW_MISC_TCC_RNG_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_TCC_RNG "tcc-rng"
OBJECT_DECLARE_SIMPLE_TYPE(TccRngState, TCC_RNG)

#define TCC_RNG_MMIO_SIZE 0x200
#define TCC_RNG_DATA_WORDS 6

struct TccRngState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;

    uint32_t enable;
    uint32_t ctrl;
    uint32_t cfg;
    uint32_t mode;
    uint32_t imask;
    uint32_t status;
    uint32_t data[TCC_RNG_DATA_WORDS];
};

#endif
