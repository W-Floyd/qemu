/*
 * NXP MPC5607B: one e200z0h core, 1.5 MB code flash, 64 KB data flash,
 * 96 KB SRAM (MPC5607BRM Rev. 7.1, Table 2-1).
 *
 * e200 fork only; not an upstream QEMU file. Written with AI assistance.
 *
 * The core is the e200z4251n3 model: like the e200z0h it executes VLE
 * only, has no MMU and takes interrupts at IVPR plus a fixed offset.
 *
 * Modelled: INTC (mpc5607b-intc), PIT (8 channels, the MPC5744P model)
 * and LINFlex_0-7 (the MPC5744P LINFlexD model without FIFO mode, the
 * same UART-mode layout). The rest of the two peripheral windows is
 * unimplemented-device slots: reads return 0, accesses are logged with
 * -d unimp.
 *
 * Boot (MPC5607BRM 4.3.5, BAM): the first of the boot sectors at 0x0,
 * 0x4000, 0x10000, 0x1C000, 0x20000 and 0x30000 whose RCHW BOOT_ID is
 * 0x5A gives the start address in its second word. -bios loads a raw
 * code flash image at 0.
 *
 * Serial ports: -serial 0, 1 and 2 are LINFlex_2, LINFlex_1 and LINFlex_5.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/error-report.h"
#include "qemu/units.h"
#include "qapi/error.h"
#include "cpu.h"
#include "hw/core/boards.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/sysbus.h"
#include "hw/char/mpc5744p_linflexd.h"
#include "hw/intc/mpc5607b_intc.h"
#include "hw/misc/unimp.h"
#include "hw/timer/mpc5744p_pit.h"
#include "hw/ppc/ppc.h"
#include "system/address-spaces.h"
#include "system/memory.h"
#include "system/reset.h"
#include "system/system.h"

#define TYPE_MPC5607B_MACHINE MACHINE_TYPE_NAME("mpc5607b")
OBJECT_DECLARE_SIMPLE_TYPE(MPC5607BMachineState, MPC5607B_MACHINE)

#define CFLASH_SIZE     0x180000
#define SHADOW_BASE     0x00200000
#define SHADOW_SIZE     0x4000
#define DFLASH_BASE     0x00800000
#define DFLASH_SIZE     (64 * KiB)
#define SRAM_BASE       0x40000000
#define SRAM_SIZE       (96 * KiB)

#define INTC_BASE       0xFFF48000
#define PIT_BASE        0xC3FF0000
#define PIT_CLOCK_HZ    64000000
#define LINFLEX_BASE    0xFFE40000
#define NUM_LINFLEX     8

#define WIN_LO_BASE     0xC3F80000      /* flash config .. PIT */
#define WIN_LO_SIZE     0x80000
#define WIN_HI_BASE     0xFFE00000      /* ADC .. end of map */
#define WIN_HI_SIZE     0x200000

static const hwaddr boot_sectors[] = {
    0x0, 0x4000, 0x10000, 0x1C000, 0x20000, 0x30000,
};
static const int pit_irq[8] = { 59, 60, 61, 127, 128, 129, 130, 131 };
static const int linflex_rx_irq[NUM_LINFLEX] = {
    79, 99, 119, 122, 187, 199, 216, 224,
};

struct MPC5607BMachineState {
    MachineState parent_obj;

    PowerPCCPU *cpu;
    MemoryRegion cflash, shadow, dflash, sram;
    MPC5607BINTCState intc;
    MPC5744PPITState pit;
    MPC5744PLinFlexDState linflex[NUM_LINFLEX];

    uint32_t start;
    bool have_start;
};

static qemu_irq intc_in(MPC5607BMachineState *s, int vector)
{
    return qdev_get_gpio_in(DEVICE(&s->intc), vector - MPC5607B_INTC_NUM_SW);
}

static void mpc5607b_reset(void *opaque)
{
    MPC5607BMachineState *s = opaque;
    CPUState *cs = CPU(s->cpu);

    cpu_reset(cs);
    if (s->have_start) {
        s->cpu->env.nip = s->start;
        cs->halted = 0;
    } else {
        cs->halted = 1;
    }
}

static void mpc5607b_load_flash(MPC5607BMachineState *s, const char *path)
{
    g_autofree char *buf = NULL;
    gsize len;
    uint8_t *flash = memory_region_get_ram_ptr(&s->cflash);
    int i;

    if (!g_file_get_contents(path, &buf, &len, NULL) || len > CFLASH_SIZE) {
        error_report("mpc5607b: cannot load '%s' (raw code flash image, "
                     "at most %d bytes)", path, CFLASH_SIZE);
        exit(1);
    }
    memcpy(flash, buf, len);
    for (i = 0; i < ARRAY_SIZE(boot_sectors); i++) {
        hwaddr o = boot_sectors[i];

        if (flash[o + 1] == 0x5A) {
            s->start = ldl_be_p(flash + o + 4);
            s->have_start = true;
            return;
        }
    }
    warn_report("mpc5607b: no boot sector has a valid RCHW; the core stays "
                "halted");
}

static void init_rom(MPC5607BMachineState *s, MemoryRegion *mr,
                     const char *name, hwaddr base, uint64_t size)
{
    memory_region_init_rom(mr, NULL, name, size, &error_fatal);
    memset(memory_region_get_ram_ptr(mr), 0xff, size);
    memory_region_add_subregion(get_system_memory(), base, mr);
}

static void mpc5607b_init(MachineState *machine)
{
    MPC5607BMachineState *s = MPC5607B_MACHINE(machine);
    MemoryRegion *sysmem = get_system_memory();
    static const int serial_port[NUM_LINFLEX] = {
        [2] = 0, [1] = 1, [5] = 2, [0] = -1, [3] = -1, [4] = -1, [6] = -1,
        [7] = -1,
    };
    int i, j;

    s->cpu = POWERPC_CPU(cpu_create(machine->cpu_type));

    init_rom(s, &s->cflash, "mpc5607b.cflash", 0, CFLASH_SIZE);
    init_rom(s, &s->shadow, "mpc5607b.shadow", SHADOW_BASE, SHADOW_SIZE);
    init_rom(s, &s->dflash, "mpc5607b.dflash", DFLASH_BASE, DFLASH_SIZE);
    memory_region_init_ram(&s->sram, NULL, "mpc5607b.sram", SRAM_SIZE,
                           &error_fatal);
    memory_region_add_subregion(sysmem, SRAM_BASE, &s->sram);

    /* Below the modelled devices, which sit at priority 0 */
    create_unimplemented_device("mpc5607b.periph-lo", WIN_LO_BASE,
                                WIN_LO_SIZE);
    create_unimplemented_device("mpc5607b.periph-hi", WIN_HI_BASE,
                                WIN_HI_SIZE);

    object_initialize_child(OBJECT(s), "intc", &s->intc, TYPE_MPC5607B_INTC);
    sysbus_realize(SYS_BUS_DEVICE(&s->intc), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->intc), 0, INTC_BASE);
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->intc), 0,
                       qdev_get_gpio_in(DEVICE(s->cpu), PPCE500_INPUT_INT));

    object_initialize_child(OBJECT(s), "pit", &s->pit, TYPE_MPC5744P_PIT);
    qdev_prop_set_uint32(DEVICE(&s->pit), "clock-frequency", PIT_CLOCK_HZ);
    qdev_prop_set_uint32(DEVICE(&s->pit), "num-channels", 8);
    sysbus_realize(SYS_BUS_DEVICE(&s->pit), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->pit), 0, PIT_BASE);
    for (i = 0; i < 8; i++) {
        sysbus_connect_irq(SYS_BUS_DEVICE(&s->pit), i, intc_in(s, pit_irq[i]));
    }

    for (i = 0; i < NUM_LINFLEX; i++) {
        g_autofree char *name = g_strdup_printf("linflex_%d", i);
        DeviceState *dev;

        object_initialize_child(OBJECT(s), name, &s->linflex[i],
                                TYPE_MPC5744P_LINFLEXD);
        dev = DEVICE(&s->linflex[i]);
        qdev_prop_set_uint32(dev, "clock-frequency", PIT_CLOCK_HZ);
        qdev_prop_set_bit(dev, "has-fifo-mode", false);
        if (serial_port[i] >= 0 && serial_hd(serial_port[i])) {
            qdev_prop_set_chr(dev, "chardev", serial_hd(serial_port[i]));
        }
        sysbus_realize(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, LINFLEX_BASE + i * 0x4000);
        for (j = 0; j < MPC5744P_LINFLEXD_NUM_IRQS; j++) {
            sysbus_connect_irq(SYS_BUS_DEVICE(dev), j,
                               intc_in(s, linflex_rx_irq[i] + j));
        }
    }

    if (machine->firmware) {
        mpc5607b_load_flash(s, machine->firmware);
    } else {
        warn_report("mpc5607b: no -bios image; the core stays halted");
    }
    qemu_register_reset(mpc5607b_reset, s);
}

static void mpc5607b_class_init(ObjectClass *oc, const void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);

    mc->desc = "NXP MPC5607B (e200z0h, modelled by the e200z4251n3; e200 fork)";
    mc->init = mpc5607b_init;
    mc->default_cpu_type = POWERPC_CPU_TYPE_NAME("e200z4251n3");
    mc->max_cpus = 1;
    mc->no_floppy = 1;
    mc->no_cdrom = 1;
    mc->no_parallel = 1;
}

static const TypeInfo mpc5607b_machine_info = {
    .name          = TYPE_MPC5607B_MACHINE,
    .parent        = TYPE_MACHINE,
    .instance_size = sizeof(MPC5607BMachineState),
    .class_init    = mpc5607b_class_init,
};

static void mpc5607b_machine_register(void)
{
    type_register_static(&mpc5607b_machine_info);
}

type_init(mpc5607b_machine_register)
