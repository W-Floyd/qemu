/*
 * Telechips cluster clock controller: one per CPU cluster and per DRAM
 * channel, each with its own PLL.
 *
 * +0x00 selects the source, +0x08 holds the PLL's P/M/S word with its enable,
 * and bit 23 of the same word reports lock. Firmware writes the word and then
 * polls it, so lock is reported as soon as a usable divider is programmed:
 * enabled, with a non-zero S, an M of at least 64 and a P no greater than 6.
 * The DRAM channels carry a second selector at +0x04 that the CPU clusters
 * leave reserved.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/core/sysbus.h"
#include "hw/core/qdev-properties.h"
#include "hw/misc/tcc_cluster_ckc.h"
#include "migration/vmstate.h"

#define REG_SELECT      0x00
#define REG_SELECT2     0x04
#define REG_PLL         0x08

#define PLL_EN          (1u << 31)
#define PLL_RUN         (1u << 26)
#define PLL_LOCKED      (1u << 23)

static bool tcc_cluster_ckc_pll_usable(uint32_t v)
{
    return (v & PLL_EN) && (v & PLL_RUN) && (v & 63) &&
           ((v >> 6) & 1023) >= 64 && ((v >> 16) & 7) <= 6;
}

static uint64_t tcc_cluster_ckc_read(void *opaque, hwaddr offset, unsigned size)
{
    TccClusterCkcState *s = opaque;

    if (offset == REG_SELECT2 && !s->has_second_selector) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "tcc-cluster-ckc: read of reserved register +0x04\n");
        return 0;
    }
    return s->regs[offset / 4];
}

static void tcc_cluster_ckc_write(void *opaque, hwaddr offset, uint64_t value,
                                  unsigned size, MemTxAttrs attrs)
{
    TccClusterCkcState *s = opaque;
    uint32_t v = value;

    switch (offset) {
    case REG_SELECT:
        v &= 3;
        break;
    case REG_SELECT2:
        if (!s->has_second_selector) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "tcc-cluster-ckc: write to reserved register +0x04\n");
            return;
        }
        v &= 3;
        break;
    case REG_PLL:
        v &= ~PLL_LOCKED;
        if (tcc_cluster_ckc_pll_usable(v)) {
            v |= PLL_LOCKED;
        }
        break;
    default:
        break;
    }
    s->regs[offset / 4] = v;
}

static void tcc_cluster_ckc_write_noattrs(void *opaque, hwaddr offset,
                                          uint64_t value, unsigned size)
{
    tcc_cluster_ckc_write(opaque, offset, value, size, MEMTXATTRS_UNSPECIFIED);
}

static const MemoryRegionOps tcc_cluster_ckc_ops = {
    .read = tcc_cluster_ckc_read,
    .write = tcc_cluster_ckc_write_noattrs,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void tcc_cluster_ckc_reset(DeviceState *dev)
{
    TccClusterCkcState *s = TCC_CLUSTER_CKC(dev);

    memset(s->regs, 0, sizeof(s->regs));
    if (!s->has_second_selector) {
        s->regs[REG_PLL / 4] = 0x05017c86;
        s->regs[REG_PLL / 4 + 1] = 0xfc0;
    }
}

static void tcc_cluster_ckc_init(Object *obj)
{
    TccClusterCkcState *s = TCC_CLUSTER_CKC(obj);

    memory_region_init_io(&s->iomem, obj, &tcc_cluster_ckc_ops, s,
                          TYPE_TCC_CLUSTER_CKC, TCC_CLUSTER_CKC_MMIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
}

static const VMStateDescription vmstate_tcc_cluster_ckc = {
    .name = TYPE_TCC_CLUSTER_CKC,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, TccClusterCkcState, TCC_CLUSTER_CKC_WORDS),
        VMSTATE_END_OF_LIST()
    },
};

static const Property tcc_cluster_ckc_properties[] = {
    DEFINE_PROP_BOOL("second-selector", TccClusterCkcState,
                     has_second_selector, false),
};

static void tcc_cluster_ckc_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_legacy_reset(dc, tcc_cluster_ckc_reset);
    dc->vmsd = &vmstate_tcc_cluster_ckc;
    device_class_set_props(dc, tcc_cluster_ckc_properties);
}

static const TypeInfo tcc_cluster_ckc_info = {
    .name = TYPE_TCC_CLUSTER_CKC,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(TccClusterCkcState),
    .instance_init = tcc_cluster_ckc_init,
    .class_init = tcc_cluster_ckc_class_init,
};

static void tcc_cluster_ckc_register_types(void)
{
    type_register_static(&tcc_cluster_ckc_info);
}

type_init(tcc_cluster_ckc_register_types)
