/*
 * Telechips digest engine
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_MISC_TCC_DIGEST_H
#define HW_MISC_TCC_DIGEST_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_TCC_DIGEST "tcc-digest"
OBJECT_DECLARE_SIMPLE_TYPE(TccDigestState, TCC_DIGEST)

#define TCC_DIGEST_MMIO_SIZE 0x200
#define TCC_DIGEST_RESULT_WORDS 4

struct TccDigestState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;

    uint32_t ctrl;
    uint32_t src;
    uint32_t len;
    uint32_t status;
    uint32_t cfg;
    uint32_t result[TCC_DIGEST_RESULT_WORDS];
};

#endif
