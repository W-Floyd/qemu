/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Ported from a model published under the same licence. */
#ifndef HW_MISC_TCC_MEMORY_CONFIG_H
#define HW_MISC_TCC_MEMORY_CONFIG_H

#include "hw/core/qdev.h"
#include "system/memory.h"

#define TYPE_TCC_MEMORY_CONFIG "tcc-memory-config"

/* Interpose the main TZC-400 on one A53 view of a DRAM alias. Other masters
 * retain their existing views; their security attribution is board-specific
 * and is not inferred by this helper. */
void tcc_memory_config_filter_dram(DeviceState *dev, MemoryRegion *view,
                                     MemoryRegion *target, hwaddr base,
                                     unsigned index);

#endif
