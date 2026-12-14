/*
 * NXP MPC5607B: one e200z0h core, 1.5 MB code flash, 64 KB data flash,
 * 96 KB SRAM (MPC5607BRM Rev. 7.1, Table 2-1).
 *
 * e200 fork only; not an upstream QEMU file. Written with AI assistance.
 *
 * The core is the e200z4251n3 model: like the e200z0h it executes VLE
 * only, has no MMU and takes interrupts at IVPR plus a fixed offset.
 *
 * Modelled: INTC (mpc5607b-intc), PIT (8 channels, the MPC5744P model),
 * LINFlex_0-7 (the MPC5744P LINFlexD model without FIFO mode, the same
 * UART-mode layout), DSPI_0/4 (the MPC57xx DSPI), FlexCAN_0-2 (the
 * MPC5744P FlexCAN: the same 64 buffers and groups, except that buffers
 * 32-63 share one vector here) and ADC_0/1 (mpc5607b-adc: 10-bit with
 * channels 0-15, 32-59 and 64-95, and 12-bit with 0-15 and 32-39; their
 * ADC_WD vectors stay unconnected). The rest of the two peripheral
 * windows is unimplemented-device slots: reads return 0, accesses are
 * logged with -d unimp.
 *
 * Board: a switch monitor (spi-switch-monitor) on DSPI_0 PCS0, its input
 * word set by "switches" and, while running, by qom-set on
 * /machine/switch-monitor's "inputs". A 32 KiB SPI EEPROM (eeprom-25xx,
 * 16-bit addresses, 64-byte pages) on DSPI_4 PCS0, its contents from
 * -drive if=mtd,format=raw (index 0), else blank: the firmware's variant
 * record and event log. "canbus0" to "canbus2" put FlexCAN_0-2 on
 * -object can-bus buses. The analog inputs are /machine/adc_0 and
 * /machine/adc_1's "input[n]", raw results that qom-set changes while
 * running; "adc0" and "adc1" set them at start, as colon-separated
 * CH=HEX (decimal channel, hex result: at most 3ff on ADC_0, fff on
 * ADC_1). Inputs not set read 0.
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
#include "qemu/ctype.h"
#include "qemu/cutils.h"
#include "qemu/error-report.h"
#include "qemu/units.h"
#include "qapi/error.h"
#include "qapi/qapi-builtin-type-infos.h"
#include "qapi/visitor.h"
#include "cpu.h"
#include "hw/core/boards.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "system/block-backend.h"
#include "system/blockdev.h"
#include "hw/core/sysbus.h"
#include "hw/adc/mpc5607b_adc.h"
#include "hw/char/mpc5744p_linflexd.h"
#include "hw/core/clock.h"
#include "hw/core/qdev-clock.h"
#include "hw/core/or-irq.h"
#include "hw/net/mpc5744p_flexcan.h"
#include "hw/ssi/mpc57xx_dspi.h"
#include "net/can_emu.h"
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
#define DSPI0_BASE      0xFFF90000
#define DSPI0_IRQ       74              /* TFUF/RFOF, EOQF, TFFF, TCF, RFDF */
#define DSPI4_BASE      0xFFFA0000
#define DSPI4_IRQ       211
#define EEPROM_SIZE     (32 * KiB)
#define SPI_CLOCK_HZ    64000000
#define FLEXCAN_BASE    0xFFFC0000
#define NUM_FLEXCAN     3
#define ADC_BASE        0xFFE00000      /* ADC_0; ADC_1 at +0x4000 */
#define NUM_ADC         2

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
/* ESR[ERR_INT], then bus off and warnings; buffers 0-3 at +3 to 32-63 at +8 */
static const int flexcan_irq[NUM_FLEXCAN] = { 65, 85, 105 };
/* ADC_EOC (MPC5607BRM Table 18-10) */
static const int adc_irq[NUM_ADC] = { 62, 82 };

struct MPC5607BMachineState {
    MachineState parent_obj;

    PowerPCCPU *cpu;
    MemoryRegion cflash, shadow, dflash, sram;
    MPC5607BINTCState intc;
    MPC5744PPITState pit;
    MPC5744PLinFlexDState linflex[NUM_LINFLEX];
    MPC57xxDSPIState dspi0, dspi4;
    MPC5744PFlexCANState flexcan[NUM_FLEXCAN];
    MPC5607BADCState adc[NUM_ADC];
    OrIRQState flexcan_hi[NUM_FLEXCAN];     /* buffers 32-63 */
    Clock *spi_clk;
    DeviceState *swmon;
    CanBusState *canbus[NUM_FLEXCAN];
    uint32_t switches;
    char *adc_inputs[NUM_ADC];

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

/* "CH=HEX:CH=HEX" into @adc's inputs */
static void mpc5607b_set_adc_inputs(Object *adc, const char *prop,
                                    const char *str)
{
    g_auto(GStrv) items = g_strsplit(str, ":", -1);
    int i;

    for (i = 0; items[i]; i++) {
        g_autofree char *name = NULL;
        Error *err = NULL;
        unsigned long ch, val;
        const char *end;

        if (!*items[i]) {
            continue;
        }
        if (qemu_strtoul(items[i], &end, 10, &ch) || *end != '=' ||
            !qemu_isxdigit(end[1]) || qemu_strtoul(end + 1, NULL, 16, &val)) {
            error_report("mpc5607b: %s: want CH=HEX, got '%s'", prop,
                         items[i]);
            exit(1);
        }
        name = g_strdup_printf("input[%lu]", ch);
        if (!object_property_set_uint(adc, name, val, &err)) {
            error_reportf_err(err, "mpc5607b: %s: ", prop);
            exit(1);
        }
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

    s->spi_clk = clock_new(OBJECT(s), "spi-clk");
    clock_set_hz(s->spi_clk, SPI_CLOCK_HZ);
    object_initialize_child(OBJECT(s), "dspi_0", &s->dspi0, TYPE_MPC57XX_DSPI);
    qdev_prop_set_uint8(DEVICE(&s->dspi0), "num-pcs", 8);
    qdev_connect_clock_in(DEVICE(&s->dspi0), "clk", s->spi_clk);
    sysbus_realize(SYS_BUS_DEVICE(&s->dspi0), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->dspi0), 0, DSPI0_BASE);
    for (i = 0; i < MPC57XX_DSPI_NUM_IRQS; i++) {
        sysbus_connect_irq(SYS_BUS_DEVICE(&s->dspi0), i,
                           intc_in(s, DSPI0_IRQ + i));
    }
    s->swmon = qdev_new("spi-switch-monitor");
    object_property_add_child(OBJECT(s), "switch-monitor", OBJECT(s->swmon));
    object_property_set_uint(OBJECT(s->swmon), "inputs", s->switches,
                             &error_fatal);
    /* On PCS0: the DSPI selects SSI peripherals by their cs_index */
    ssi_realize_and_unref(s->swmon, s->dspi0.ssi, &error_fatal);

    object_initialize_child(OBJECT(s), "dspi_4", &s->dspi4, TYPE_MPC57XX_DSPI);
    qdev_prop_set_uint8(DEVICE(&s->dspi4), "num-pcs", 8);
    qdev_connect_clock_in(DEVICE(&s->dspi4), "clk", s->spi_clk);
    sysbus_realize(SYS_BUS_DEVICE(&s->dspi4), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->dspi4), 0, DSPI4_BASE);
    for (i = 0; i < MPC57XX_DSPI_NUM_IRQS; i++) {
        sysbus_connect_irq(SYS_BUS_DEVICE(&s->dspi4), i,
                           intc_in(s, DSPI4_IRQ + i));
    }
    {
        DeviceState *ee = qdev_new("eeprom-25xx");
        DriveInfo *dinfo = drive_get(IF_MTD, 0, 0);

        object_property_add_child(OBJECT(s), "spi-eeprom", OBJECT(ee));
        qdev_prop_set_uint32(ee, "size", EEPROM_SIZE);
        if (dinfo) {
            qdev_prop_set_drive_err(ee, "drive", blk_by_legacy_dinfo(dinfo),
                                    &error_fatal);
        }
        ssi_realize_and_unref(ee, s->dspi4.ssi, &error_fatal);
    }

    for (i = 0; i < NUM_FLEXCAN; i++) {
        g_autofree char *name = g_strdup_printf("flexcan_%d", i);
        g_autofree char *hi = g_strdup_printf("flexcan_%d-hi", i);
        SysBusDevice *can;
        DeviceState *or;

        object_initialize_child(OBJECT(s), name, &s->flexcan[i],
                                TYPE_MPC5744P_FLEXCAN);
        can = SYS_BUS_DEVICE(&s->flexcan[i]);
        if (s->canbus[i]) {
            object_property_set_link(OBJECT(can), "canbus",
                                     OBJECT(s->canbus[i]), &error_fatal);
        }
        sysbus_realize(can, &error_fatal);
        sysbus_mmio_map(can, 0, FLEXCAN_BASE + i * 0x4000);

        object_initialize_child(OBJECT(s), hi, &s->flexcan_hi[i], TYPE_OR_IRQ);
        or = DEVICE(&s->flexcan_hi[i]);
        qdev_prop_set_uint16(or, "num-lines", 4);
        qdev_realize(or, NULL, &error_fatal);
        qdev_connect_gpio_out(or, 0, intc_in(s, flexcan_irq[i] + 8));

        /* error, bus off; buffers 0-3, 4-7, 8-11, 12-15, 16-31 */
        sysbus_connect_irq(can, 0, intc_in(s, flexcan_irq[i]));
        sysbus_connect_irq(can, 1, intc_in(s, flexcan_irq[i] + 1));
        for (j = 2; j < 7; j++) {
            sysbus_connect_irq(can, j, intc_in(s, flexcan_irq[i] + 1 + j));
        }
        for (j = 7; j < MPC5744P_FLEXCAN_NUM_IRQS; j++) {
            sysbus_connect_irq(can, j, qdev_get_gpio_in(or, j - 7));
        }
    }

    for (i = 0; i < NUM_ADC; i++) {
        g_autofree char *name = g_strdup_printf("adc_%d", i);
        g_autofree char *prop = g_strdup_printf("adc%d", i);
        DeviceState *dev;

        object_initialize_child(OBJECT(s), name, &s->adc[i],
                                TYPE_MPC5607B_ADC);
        dev = DEVICE(&s->adc[i]);
        qdev_prop_set_uint32(dev, "clock-frequency", PIT_CLOCK_HZ);
        /* Figure 28-1 */
        qdev_prop_set_uint8(dev, "resolution", i ? 12 : 10);
        qdev_prop_set_uint8(dev, "num-standard", i ? 8 : 28);
        qdev_prop_set_uint8(dev, "num-external", i ? 0 : 32);
        qdev_prop_set_uint8(dev, "num-thresholds", i ? 3 : 6);
        sysbus_realize(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, ADC_BASE + i * 0x4000);
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0, intc_in(s, adc_irq[i]));
        if (s->adc_inputs[i]) {
            mpc5607b_set_adc_inputs(OBJECT(dev), prop, s->adc_inputs[i]);
        }
    }

    if (machine->firmware) {
        mpc5607b_load_flash(s, machine->firmware);
    } else {
        warn_report("mpc5607b: no -bios image; the core stays halted");
    }
    qemu_register_reset(mpc5607b_reset, s);
}

static void mpc5607b_get_adc_inputs(Object *obj, Visitor *v,
                                    const char *name, void *opaque,
                                    Error **errp)
{
    MPC5607BMachineState *s = MPC5607B_MACHINE(obj);
    char *str = s->adc_inputs[(uintptr_t)opaque];

    visit_type_str(v, name, &str, errp);
}

static void mpc5607b_set_adc_inputs_prop(Object *obj, Visitor *v,
                                         const char *name, void *opaque,
                                         Error **errp)
{
    MPC5607BMachineState *s = MPC5607B_MACHINE(obj);
    char *str;

    if (visit_type_str(v, name, &str, errp)) {
        g_free(s->adc_inputs[(uintptr_t)opaque]);
        s->adc_inputs[(uintptr_t)opaque] = str;
    }
}

static void mpc5607b_instance_init(Object *obj)
{
    MPC5607BMachineState *s = MPC5607B_MACHINE(obj);
    int i;

    object_property_add_uint32_ptr(obj, "switches", &s->switches,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_set_description(obj, "switches",
        "Switch monitor input word at reset (bits 24..1)");
    for (i = 0; i < NUM_ADC; i++) {
        g_autofree char *name = g_strdup_printf("adc%d", i);

        object_property_add(obj, name, "str", &str_type_info,
                            mpc5607b_get_adc_inputs,
                            mpc5607b_set_adc_inputs_prop, NULL,
                            (void *)(uintptr_t)i);
        object_property_set_description(obj, name,
            "ADC inputs at start: colon-separated CH=HEX raw results");
    }
    for (i = 0; i < NUM_FLEXCAN; i++) {
        g_autofree char *name = g_strdup_printf("canbus%d", i);

        object_property_add_link(obj, name, TYPE_CAN_BUS,
                                 (Object **)&s->canbus[i],
                                 object_property_allow_set_link, 0);
        object_property_set_description(obj, name,
            "CAN bus (-object can-bus) for this FlexCAN");
    }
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
    .instance_init = mpc5607b_instance_init,
    .class_init    = mpc5607b_class_init,
};

static void mpc5607b_machine_register(void)
{
    type_register_static(&mpc5607b_machine_info);
}

type_init(mpc5607b_machine_register)
