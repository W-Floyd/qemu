/*
 * Telechips cluster clock controller
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_MISC_TCC_CLUSTER_CKC_H
#define HW_MISC_TCC_CLUSTER_CKC_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_TCC_CLUSTER_CKC "tcc-cluster-ckc"
OBJECT_DECLARE_SIMPLE_TYPE(TccClusterCkcState, TCC_CLUSTER_CKC)

#define TCC_CLUSTER_CKC_MMIO_SIZE 0x18
#define TCC_CLUSTER_CKC_WORDS (TCC_CLUSTER_CKC_MMIO_SIZE / 4)

struct TccClusterCkcState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    bool has_second_selector;
    uint32_t regs[TCC_CLUSTER_CKC_WORDS];
};

#endif
