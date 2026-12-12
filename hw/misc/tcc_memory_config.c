/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Ported from a model published under the same licence; its register
 * knowledge is kept intact. */
/* Memory-subsystem configuration, sibling manual Part4 table7.1.
 * Configuration storage does not synthesize PHY training completion. In
 * particular DRAM_INIT_DONE is a software-written handshake (Part4 p48).
 */
#include "qemu/osdep.h"
#include "hw/core/sysbus.h"
#include "hw/core/qdev-properties.h"
#include "migration/vmstate.h"
#include "qemu/log.h"
#include "hw/core/irq.h"
#include "hw/core/cpu.h"
#include "system/runstate.h"
#include "hw/misc/tcc_memory_config.h"
#define TYPE_MEMORY_CONFIG TYPE_TCC_MEMORY_CONFIG
OBJECT_DECLARE_SIMPLE_TYPE(MemoryConfig, MEMORY_CONFIG)
typedef struct {
    MemoryConfig *parent;
    unsigned index;
} TZCOpaque;
struct MemoryConfig {
    SysBusDevice parent_obj;
    MemoryRegion maintenance_regs[4], video_config_regs;
    uint32_t video_config[2];
    uint32_t maintenance[4];
    MemoryRegion regs, init_done_reg, io_periclk_reg, io_gate_regs, io_storage_regs;
    MemoryRegion tzc_regs[3];
    uint32_t tzc[3][0x220 / 4];
    MemoryRegion tzc_dram_filter[2];
    MemoryRegion tzc_dram_bypass[2][9];
    MemoryRegion *tzc_dram_target[2];
    hwaddr tzc_dram_base[2];
    TZCOpaque tzc_config_opaque[3], tzc_dram_opaque[2];
    bool pause_violation;
    qemu_irq tzc_irq[3];
    MemoryRegion wrapper_regs[10];
    uint32_t wrapper[10][25];
    MemoryRegion secure_regs, dmc_regs, bootstrap_regs;
    uint32_t bootstrap[6];
    uint32_t secure[6];
    uint32_t dmc[0x2000 / 4];
    bool dfi_bootstrapped;
    uint8_t dram_mr8;
    uint16_t mode_register[2][256];
    MemoryRegion io_hclk3_reg, io_reset3_reg, phy_regs[2];
    uint32_t phy[2][0xb58 / 4];
    uint32_t io_gates[6], io_storage[2], io_hclk3, io_reset3;
    uint32_t io_periclk;
    uint32_t words[0xd8 / 4], init_done;
};
/* PHY register inventory/reset values: Part4 table5.6. TCC803x has
 * the second PHY at 13320000, unlike the sibling's 13330000.
 * Unknown offsets fault; configuration alone never marks DRAM initialized.
 */
static const struct { unsigned off; uint32_t reset; } phy_inventory[] = {
    { 0x0, 0x47005020 }, /* GNR_CON0 */
    { 0x4, 0x188406c0 }, /* CAL_CON0 */
    { 0x8, 0x00142001 }, /* CAL_CON1 */
    { 0xc, 0x42001000 }, /* CAL_CON2 */
    { 0x10, 0x80609000 }, /* CAL_CON3 */
    { 0x14, 0x0080004f }, /* CAL_CON4 */
    { 0x18, 0x0000000f }, /* LP_CON0 */
    { 0x1c, 0x0f003333 }, /* GATE_CON0 */
    { 0x20, 0x00000000 }, /* OFFSETR_CON0 */
    { 0x30, 0x00000000 }, /* OFFSETW_CON0 */
    { 0x3c, 0x00000000 }, /* OFFSET_DQ_CON0 */
    { 0x40, 0x00000000 }, /* OFFSETC_CON0 */
    { 0x4c, 0x00000000 }, /* SHIFTC_CON0 */
    { 0x50, 0x00000000 }, /* OFFSETD_CON0 */
    { 0x58, 0x00000000 }, /* OFFSETO_CON0 */
    { 0x6c, 0x00000000 }, /* WR_LVL_CON0 */
    { 0x70, 0x00000000 }, /* WR_LVL_CON1 */
    { 0x78, 0x00000b00 }, /* WR_LVL_CON3 */
    { 0x7c, 0x00000000 }, /* CA_DESKEW_CON0 */
    { 0x80, 0x00000000 }, /* CA_DESKEW_CON1 */
    { 0x84, 0x00000000 }, /* CA_DESKEW_CON2 */
    { 0x88, 0x00000000 }, /* CA_DESKEW_CON3 */
    { 0x8c, 0x00000000 }, /* CA_DESKEW_CON4 */
    { 0x98, 0x00ff00ff }, /* CAL_WR_PATTERN_CON0 */
    { 0x9c, 0x00ff00ff }, /* CAL_WR_PATTERN_CON1 */
    { 0xa0, 0x00ff00ff }, /* CAL_WR_PATTERN_CON2 */
    { 0xa4, 0x00ff00ff }, /* CAL_WR_PATTERN_CON3 */
    { 0xa8, 0x00005555 }, /* CAL_WR_PATTERN_CON4 */
    { 0xac, 0x55555a3c }, /* CAL_RD_PATTERN_CON0 */
    { 0xb0, 0x10000170 }, /* MDLL_CON0 */
    { 0xb4, 0x00404010 }, /* MDLL_CON1 */
    { 0xb8, 0x00002640 }, /* DVFS_CON */
    { 0xbc, 0x64080800 }, /* DVFS0_CON0 */
    { 0xc0, 0x64080800 }, /* DVFS1_CON0 */
    { 0xc4, 0x00100000 }, /* DVFS0_CON1 */
    { 0xc8, 0x00100000 }, /* DVFS1_CON1 */
    { 0xcc, 0x60002001 }, /* DVFS0_CON2 */
    { 0xd0, 0x60002001 }, /* DVFS1_CON2 */
    { 0xd4, 0x0003ffff }, /* DVFS0_CON3 */
    { 0xd8, 0x0003ffff }, /* DVFS1_CON3 */
    { 0xdc, 0x00242020 }, /* DVFS0_CON4 */
    { 0xe0, 0x00242020 }, /* DVFS1_CON4 */
    { 0xe4, 0x00000000 }, /* CAL_WRLVL_STAT */
    { 0xe8, 0x00000000 }, /* CAL_FAIL_STAT0 */
    { 0xec, 0x00000000 }, /* CAL_FAIL_STAT1 */
    { 0xf0, 0x00000000 }, /* CAL_GT_CS0_VWMC0 */
    { 0xfc, 0x00000000 }, /* CAL_GT_CS0_CYC */
    { 0x100, 0x00000000 }, /* CAL_RD_VWMC0 */
    { 0x110, 0x00000000 }, /* CAL_RD_VWML0 */
    { 0x120, 0x00000000 }, /* CAL_RD_VWMR0 */
    { 0x130, 0x00000000 }, /* CAL_WR_VWMC0 */
    { 0x140, 0x00000000 }, /* CAL_WR_VWML0 */
    { 0x150, 0x00000000 }, /* CAL_WR_VWMR0 */
    { 0x18c, 0x00000000 }, /* RD_DESKEW_CENTER_CS0_CON_DM */
    { 0x190, 0x00000000 }, /* RD_DESKEW_CENTER_CS0_CON0 */
    { 0x19c, 0x00000000 }, /* RD_DESKEW_CENTER_CS0_CON1 */
    { 0x1a8, 0x00000000 }, /* RD_DESKEW_CENTER_CS0_CON2 */
    { 0x1b4, 0x00000000 }, /* RD_DESKEW_CENTER_CS0_CON3 */
    { 0x1c0, 0x00000000 }, /* RD_DESKEW_CENTER_CS0_CON4 */
    { 0x1cc, 0x00000000 }, /* RD_DESKEW_CENTER_CS0_CON5 */
    { 0x1d8, 0x00000000 }, /* RD_DESKEW_CENTER_CS0_CON6 */
    { 0x1e4, 0x00000000 }, /* RD_DESKEW_CENTER_CS0_CON7 */
    { 0x1f0, 0x00000000 }, /* WR_DESKEWC_CS0_CON0 */
    { 0x1fc, 0x00000000 }, /* WR_DESKEWC_CS0_CON1 */
    { 0x208, 0x00000000 }, /* WR_DESKEWC_CS0_CON2 */
    { 0x214, 0x00000000 }, /* WR_DESKEWC_CS0_CON3 */
    { 0x220, 0x00000000 }, /* WR_DESKEWC_CS0_CON4 */
    { 0x22c, 0x00000000 }, /* WR_DESKEWC_CS0_CON5 */
    { 0x238, 0x00000000 }, /* WR_DESKEWC_CS0_CON6 */
    { 0x244, 0x00000000 }, /* WR_DESKEWC_CS0_CON7 */
    { 0x250, 0x00000000 }, /* DM_DESKEWC_CS0_CON0 */
    { 0x25c, 0x00000000 }, /* VWMC_STAT0 */
    { 0x268, 0x00000000 }, /* VWMC_STAT3 */
    { 0x274, 0x00000000 }, /* VWMC_STAT6 */
    { 0x280, 0x00000000 }, /* VWMC_STAT9 */
    { 0x28c, 0x00000000 }, /* VWMC_STAT12 */
    { 0x298, 0x00000000 }, /* VWMC_STAT15 */
    { 0x2a4, 0x00000000 }, /* VWMC_STAT18 */
    { 0x2b0, 0x00000000 }, /* VWMC_STAT21 */
    { 0x2bc, 0x00000000 }, /* DM_VWMC_STAT0 */
    { 0x2c8, 0x00000000 }, /* VWML_STAT0 */
    { 0x2d4, 0x00000000 }, /* VWML_STAT3 */
    { 0x2e0, 0x00000000 }, /* VWML_STAT6 */
    { 0x2ec, 0x00000000 }, /* VWML_STAT9 */
    { 0x2f8, 0x00000000 }, /* VWML_STAT12 */
    { 0x304, 0x00000000 }, /* VWML_STAT15 */
    { 0x310, 0x00000000 }, /* VWML_STAT18 */
    { 0x31c, 0x00000000 }, /* VWML_STAT21 */
    { 0x328, 0x00000000 }, /* DM_VWML_STAT0 */
    { 0x334, 0x00000000 }, /* VWMR_STAT0 */
    { 0x340, 0x00000000 }, /* VWMR_STAT3 */
    { 0x34c, 0x00000000 }, /* VWMR_STAT6 */
    { 0x358, 0x00000000 }, /* VWMR_STAT9 */
    { 0x364, 0x00000000 }, /* VWMR_STAT12 */
    { 0x370, 0x00000000 }, /* VWMR_STAT15 */
    { 0x37c, 0x00000000 }, /* VWMR_STAT18 */
    { 0x388, 0x00000000 }, /* VWMR_STAT21 */
    { 0x394, 0x00000000 }, /* DM_VWMR_STAT0 */
    { 0x3a0, 0x00000000 }, /* DQ_IO_RDATA0 */
    { 0x3ac, 0x08070105 }, /* VERSION_INFO_STAT0 */
    { 0x3c8, 0xff807304 }, /* ZQ_CON0 */
    { 0x3cc, 0x00040000 }, /* ZQ_CON1 */
    { 0x3d0, 0x00f00007 }, /* ZQ_CON2 */
    { 0x3d4, 0x003f3f3f }, /* ZQ_CON3 */
    { 0x3dc, 0x073f003f }, /* ZQ_CON5 */
    { 0x3e0, 0x00002121 }, /* ZQ_CON6 */
    { 0x3ec, 0x00000404 }, /* ZQ_CON9 */
    { 0x3f8, 0x00000707 }, /* ZQ_CON12 */
    { 0x400, 0x00000000 }, /* TESTIRCV_CON0 */
    { 0x404, 0x00011100 }, /* DRV_CON0 */
    { 0x408, 0x00000fff }, /* DRV_CON1 */
    { 0x410, 0x00000000 }, /* WR_DESKEWC_CS1_CON0 */
    { 0x41c, 0x00000000 }, /* WR_DESKEWC_CS1_CON1 */
    { 0x428, 0x00000000 }, /* WR_DESKEWC_CS1_CON2 */
    { 0x434, 0x00000000 }, /* WR_DESKEWC_CS1_CON3 */
    { 0x440, 0x00000000 }, /* WR_DESKEWC_CS1_CON4 */
    { 0x44c, 0x00000000 }, /* WR_DESKEWC_CS1_CON5 */
    { 0x458, 0x00000000 }, /* WR_DESKEWC_CS1_CON6 */
    { 0x464, 0x00000000 }, /* WR_DESKEWC_CS1_CON7 */
    { 0x470, 0x00000000 }, /* DM_DESKEWC_CS1_CON0 */
    { 0x490, 0x00000000 }, /* WR_DESKEWL_CS0_CON0 */
    { 0x49c, 0x00000000 }, /* WR_DESKEWL_CS0_CON1 */
    { 0x4a8, 0x00000000 }, /* WR_DESKEWL_CS0_CON2 */
    { 0x4b4, 0x00000000 }, /* WR_DESKEWL_CS0_CON3 */
    { 0x4c0, 0x00000000 }, /* WR_DESKEWL_CS0_CON4 */
    { 0x4cc, 0x00000000 }, /* WR_DESKEWL_CS0_CON5 */
    { 0x4d8, 0x00000000 }, /* WR_DESKEWL_CS0_CON6 */
    { 0x4e4, 0x00000000 }, /* WR_DESKEWL_CS0_CON7 */
    { 0x4f0, 0x00000000 }, /* DM_DESKEWL_CS0_CON0 */
    { 0x500, 0x00000000 }, /* WR_DESKEWL_CS1_CON0 */
    { 0x50c, 0x00000000 }, /* WR_DESKEWL_CS1_CON1 */
    { 0x518, 0x00000000 }, /* WR_DESKEWL_CS1_CON2 */
    { 0x524, 0x00000000 }, /* WR_DESKEWL_CS1_CON3 */
    { 0x530, 0x00000000 }, /* WR_DESKEWL_CS1_CON4 */
    { 0x53c, 0x00000000 }, /* WR_DESKEWL_CS1_CON5 */
    { 0x548, 0x00000000 }, /* WR_DESKEWL_CS1_CON6 */
    { 0x554, 0x00000000 }, /* WR_DESKEWL_CS1_CON7 */
    { 0x560, 0x00000000 }, /* DM_DESKEWL_CS1_CON0 */
    { 0x574, 0x00000000 }, /* RD_DQS_VWML_CS0_CON0 */
    { 0x580, 0x00000000 }, /* RD_DQS_VWMC_CS0_CON0 */
    { 0x58c, 0x00000000 }, /* GT_STATUS_CON0 */
    { 0x590, 0x00000000 }, /* GT_STATUS_CON1 */
    { 0x594, 0x80402040 }, /* GT_FSM_STATUS_CON1 */
    { 0x598, 0x00000000 }, /* GT_STATUS_CON2 */
    { 0x5e4, 0x00000000 }, /* CAL_GT_CS1_VWMC0 */
    { 0x5e8, 0x00000000 }, /* CAL_GT_CS2_VWMC0 */
    { 0x5ec, 0x00000000 }, /* CAL_GT_CS3_VWMC0 */
    { 0x5f0, 0x00000000 }, /* CAL_GT_CS1_CYC */
    { 0x5f4, 0x00000000 }, /* CAL_GT_CS2_CYC */
    { 0x5f8, 0x00000000 }, /* CAL_GT_CS3_CYC */
    { 0x604, 0x00000100 }, /* CBT_CMD */
    { 0x608, 0x3f08004d }, /* CBT_CON0 */
    { 0x610, 0x00000000 }, /* RD_DESKEW_LEFT_CS0_CON_DM */
    { 0x614, 0x00000000 }, /* RD_DESKEW_LEFT_CS0_CON0 */
    { 0x620, 0x00000000 }, /* RD_DESKEW_LEFT_CS0_CON1 */
    { 0x62c, 0x00000000 }, /* RD_DESKEW_LEFT_CS0_CON2 */
    { 0x638, 0x00000000 }, /* RD_DESKEW_LEFT_CS0_CON3 */
    { 0x644, 0x00000000 }, /* RD_DESKEW_LEFT_CS0_CON4 */
    { 0x650, 0x00000000 }, /* RD_DESKEW_LEFT_CS0_CON5 */
    { 0x65c, 0x00000000 }, /* RD_DESKEW_LEFT_CS0_CON6 */
    { 0x668, 0x00000000 }, /* RD_DESKEW_LEFT_CS0_CON7 */
    { 0x680, 0x00000000 }, /* FREQ_OFFSET_CON */
    { 0x684, 0x00050000 }, /* PRBS_CON0 */
    { 0x688, 0x1542010c }, /* PRBS_CON1 */
    { 0x68c, 0x00000000 }, /* PRBS_CON2 */
    { 0x690, 0x00000000 }, /* PRBS_CON3 */
    { 0x694, 0x00000000 }, /* PRBS_CON4 */
    { 0x698, 0x00000000 }, /* PRBS_CON5 */
    { 0x69c, 0x00000000 }, /* PRBS_CON6 */
    { 0x6a0, 0x00000000 }, /* PRBS_CON7 */
    { 0x700, 0x00000000 }, /* MON_CON0 */
    { 0x704, 0x00000000 }, /* MON_CON1 */
    { 0x708, 0x00000000 }, /* MON_CON2 */
    { 0x70c, 0x00000000 }, /* MON_CON3 */
    { 0x710, 0x00000000 }, /* MON_CON4 */
    { 0x714, 0x20202020 }, /* MON_CON5 */
    { 0x718, 0x20202020 }, /* MON_CON6 */
    { 0x71c, 0x00200200 }, /* MON_CON7 */
    { 0x720, 0x00000000 }, /* WR_TRAIN_MON0 */
    { 0x728, 0x0017fc01 }, /* LOCK_VAL0 */
    { 0x72c, 0x0017fc01 }, /* LOCK_VAL1 */
    { 0x730, 0x0017fc01 }, /* LOCK_VAL2 */
    { 0x734, 0x00000000 }, /* MON_CON8 */
    { 0x738, 0x00000000 }, /* MON_CON9 */
    { 0x750, 0x00000000 }, /* WR_CHECK_CON0 */
    { 0x754, 0x00000000 }, /* WR_CHECK_CON1 */
    { 0x760, 0x00000000 }, /* WR_CHECK_CON2 */
    { 0x7c0, 0x00000000 }, /* SW_RD_DQS_VWML_CS0_CON0 */
    { 0x7c4, 0x00000000 }, /* SW_RD_DQS_VWMC_CS0_CON0 */
    { 0x7c8, 0x00000000 }, /* SW_RD_DESKEW_CENTER_CS0_CON_DM */
    { 0x7cc, 0x00000000 }, /* SW_RD_DESKEW_CENTER_CS0_CON0 */
    { 0x7d0, 0x00000000 }, /* SW_RD_DESKEW_CENTER_CS0_CON1 */
    { 0x7d4, 0x00000000 }, /* SW_RD_DESKEW_CENTER_CS0_CON2 */
    { 0x7d8, 0x00000000 }, /* SW_RD_DESKEW_CENTER_CS0_CON3 */
    { 0x7dc, 0x00000000 }, /* SW_RD_DESKEW_CENTER_CS0_CON4 */
    { 0x7e0, 0x00000000 }, /* SW_RD_DESKEW_CENTER_CS0_CON5 */
    { 0x7e4, 0x00000000 }, /* SW_RD_DESKEW_CENTER_CS0_CON6 */
    { 0x7e8, 0x00000000 }, /* SW_RD_DESKEW_CENTER_CS0_CON7 */
    { 0x7f0, 0x00000000 }, /* SW_RD_DESKEW_LEFT_CS0_CON_DM */
    { 0x7f4, 0x00000000 }, /* SW_RD_DESKEW_LEFT_CS0_CON0 */
    { 0x7f8, 0x00000000 }, /* SW_RD_DESKEW_LEFT_CS0_CON1 */
    { 0x7fc, 0x00000000 }, /* SW_RD_DESKEW_LEFT_CS0_CON2 */
    { 0x800, 0x00000000 }, /* SW_RD_DESKEW_LEFT_CS0_CON3 */
    { 0x804, 0x00000000 }, /* SW_RD_DESKEW_LEFT_CS0_CON4 */
    { 0x808, 0x00000000 }, /* SW_RD_DESKEW_LEFT_CS0_CON5 */
    { 0x80c, 0x00000000 }, /* SW_RD_DESKEW_LEFT_CS0_CON6 */
    { 0x810, 0x00000000 }, /* SW_RD_DESKEW_LEFT_CS0_CON7 */
    { 0x880, 0x00000000 }, /* SW_WR_DESKEWC_CS0_CON0 */
    { 0x884, 0x00000000 }, /* SW_WR_DESKEWC_CS0_CON1 */
    { 0x888, 0x00000000 }, /* SW_WR_DESKEWC_CS0_CON2 */
    { 0x88c, 0x00000000 }, /* SW_WR_DESKEWC_CS0_CON3 */
    { 0x890, 0x00000000 }, /* SW_WR_DESKEWC_CS0_CON4 */
    { 0x894, 0x00000000 }, /* SW_WR_DESKEWC_CS0_CON5 */
    { 0x898, 0x00000000 }, /* SW_WR_DESKEWC_CS0_CON6 */
    { 0x89c, 0x00000000 }, /* SW_WR_DESKEWC_CS0_CON7 */
    { 0x8a0, 0x00000000 }, /* SW_DM_DESKEWC_CS0_CON0 */
    { 0x8b0, 0x00000000 }, /* SW_WR_DESKEWL_CS0_CON0 */
    { 0x8b4, 0x00000000 }, /* SW_WR_DESKEWL_CS0_CON1 */
    { 0x8b8, 0x00000000 }, /* SW_WR_DESKEWL_CS0_CON2 */
    { 0x8bc, 0x00000000 }, /* SW_WR_DESKEWL_CS0_CON3 */
    { 0x8c0, 0x00000000 }, /* SW_WR_DESKEWL_CS0_CON4 */
    { 0x8c4, 0x00000000 }, /* SW_WR_DESKEWL_CS0_CON5 */
    { 0x8c8, 0x00000000 }, /* SW_WR_DESKEWL_CS0_CON6 */
    { 0x8cc, 0x00000000 }, /* SW_WR_DESKEWL_CS0_CON7 */
    { 0x8d0, 0x00000000 }, /* SW_WR_DM_DESKEWL_CS0_CON0 */
    { 0x8e0, 0x00000000 }, /* SW_WR_DESKEWC_CS1_CON0 */
    { 0x8e4, 0x00000000 }, /* SW_WR_DESKEWC_CS1_CON1 */
    { 0x8e8, 0x00000000 }, /* SW_WR_DESKEWC_CS1_CON2 */
    { 0x8ec, 0x00000000 }, /* SW_WR_DESKEWC_CS1_CON3 */
    { 0x8f0, 0x00000000 }, /* SW_WR_DESKEWC_CS1_CON4 */
    { 0x8f4, 0x00000000 }, /* SW_WR_DESKEWC_CS1_CON5 */
    { 0x8f8, 0x00000000 }, /* SW_WR_DESKEWC_CS1_CON6 */
    { 0x8fc, 0x00000000 }, /* SW_WR_DESKEWC_CS1_CON7 */
    { 0x900, 0x00000000 }, /* SW_WR_DM_DESKEWC_CS1_CON0 */
    { 0x910, 0x00000000 }, /* SW_WR_DESKEWL_CS1_CON0 */
    { 0x914, 0x00000000 }, /* SW_WR_DESKEWL_CS1_CON1 */
    { 0x918, 0x00000000 }, /* SW_WR_DESKEWL_CS1_CON2 */
    { 0x91c, 0x00000000 }, /* SW_WR_DESKEWL_CS1_CON3 */
    { 0x920, 0x00000000 }, /* SW_WR_DESKEWL_CS1_CON4 */
    { 0x924, 0x00000000 }, /* SW_WR_DESKEWL_CS1_CON5 */
    { 0x928, 0x00000000 }, /* SW_WR_DESKEWL_CS1_CON6 */
    { 0x92c, 0x00000000 }, /* SW_WR_DESKEWL_CS1_CON7 */
    { 0x930, 0x00000000 }, /* SW_DM_DESKEWL_CS1_CON0 */
    { 0x934, 0x00000040 }, /* DVFS0_CON5 */
    { 0x938, 0x00000040 }, /* DVFS1_CON5 */
    { 0x93c, 0x00ff00ff }, /* CAL_WR_PATTERN_CON5 */
    { 0x940, 0x00ff00ff }, /* CAL_WR_PATTERN_CON6 */
    { 0x944, 0x00ff00ff }, /* CAL_WR_PATTERN_CON7 */
    { 0x948, 0x00ff00ff }, /* CAL_WR_PATTERN_CON8 */
    { 0x94c, 0x00ff00ff }, /* CAL_WR_PATTERN_CON9 */
    { 0x950, 0x00ff00ff }, /* CAL_WR_PATTERN_CON10 */
    { 0x954, 0x00ff00ff }, /* CAL_WR_PATTERN_CON11 */
    { 0x958, 0x00ff00ff }, /* CAL_WR_PATTERN_CON12 */
    { 0x95c, 0x00ff00ff }, /* CAL_WR_PATTERN_CON13 */
    { 0x960, 0x00ff00ff }, /* CAL_WR_PATTERN_CON14 */
    { 0x964, 0x00ff00ff }, /* CAL_WR_PATTERN_CON15 */
    { 0x968, 0x00ff00ff }, /* CAL_WR_PATTERN_CON16 */
    { 0x96c, 0x00005555 }, /* CAL_WR_PATTERN_CON17 */
    { 0x970, 0x00005555 }, /* CAL_WR_PATTERN_CON18 */
    { 0x974, 0x00005555 }, /* CAL_WR_PATTERN_CON19 */
    { 0x978, 0x292c2f33 }, /* READ_DQ_OFFSET_CTRL0_CS0 */
    { 0x97c, 0x36332f2c }, /* READ_DQ_OFFSET_CTRL1_CS0 */
    { 0x980, 0x00000024 }, /* READ_DQ_OFFSET_CTRL2_CS0 */
    { 0x984, 0x292c2f33 }, /* READ_DQ_OFFSET_CTRL3_CS0 */
    { 0x988, 0x36332f2c }, /* READ_DQ_OFFSET_CTRL4_CS0 */
    { 0x98c, 0x00000024 }, /* READ_DQ_OFFSET_CTRL5_CS0 */
    { 0x9a8, 0x00000000 }, /* WRITE_DQ_DLINE_DUTY_CTRL0 */
    { 0x9ac, 0x00000000 }, /* WRITE_DQ_DLINE_DUTY_CTRL1 */
    { 0x9b0, 0x00000000 }, /* READ_DQ_DLINE_DUTY_CTRL0 */
    { 0x9b4, 0x00000000 }, /* READ_DQ_DLINE_DUTY_CTRL1 */
    { 0x9c0, 0x00000000 }, /* WRITE_DQS_DLINE_DUTY_CTRL0 */
    { 0x9c4, 0x02492492 }, /* DQ_SEL_CTRL0 */
    { 0x9c8, 0x02492492 }, /* DQ_SEL_CTRL1 */
    { 0x9cc, 0x02492492 }, /* DQ_SEL_CTRL2 */
    { 0x9d0, 0x02492492 }, /* DQ_SEL_CTRL3 */
    { 0x9e4, 0x00000000 }, /* CK_DLINE_DUTY_CTRL0 */
    { 0x9e8, 0x2db6db6d }, /* IO_DUTY_CTRL0 */
    { 0x9ec, 0x2db6db6d }, /* IO_DUTY_CTRL1 */
    { 0x9f0, 0x1b6db6db }, /* IO_DUTY_CTRL2 */
    { 0x9f4, 0x1b6db6db }, /* IO_DUTY_CTRL3 */
    { 0x9f8, 0x00000000 }, /* IO_DUTY_CTRL4 */
    { 0x9fc, 0x0000001d }, /* IO_DUTY_CTRL5 */
    { 0xa00, 0x003f0000 }, /* DVFS0_CON6 */
    { 0xa04, 0x003f0000 }, /* DVFS1_CON6 */
    { 0xa08, 0x00000000 }, /* DQOENDESKEWCODE0 */
    { 0xa0c, 0x00000000 }, /* DQOENDESKEWCODE1 */
    { 0xa10, 0x00000000 }, /* DQSOENDESKEWCODE */
    { 0xa14, 0x00000000 }, /* DTB */
    { 0xa18, 0x00000000 }, /* GTCC_CON0 */
    { 0xa2c, 0x00000000 }, /* SW_WR_DESKEWC_CS2_CON0 */
    { 0xa30, 0x00000000 }, /* SW_WR_DESKEWC_CS2_CON1 */
    { 0xa34, 0x00000000 }, /* SW_WR_DESKEWC_CS2_CON2 */
    { 0xa38, 0x00000000 }, /* SW_WR_DESKEWC_CS2_CON3 */
    { 0xa3c, 0x00000000 }, /* SW_WR_DESKEWC_CS2_CON4 */
    { 0xa40, 0x00000000 }, /* SW_WR_DESKEWC_CS2_CON5 */
    { 0xa44, 0x00000000 }, /* SW_WR_DESKEWC_CS2_CON6 */
    { 0xa48, 0x00000000 }, /* SW_WR_DESKEWC_CS2_CON7 */
    { 0xa4c, 0x00000000 }, /* SW_WR_DM_DESKEWC_CS2_CON0 */
    { 0xa50, 0x00000000 }, /* SW_WR_DESKEWL_CS2_CON0 */
    { 0xa54, 0x00000000 }, /* SW_WR_DESKEWL_CS2_CON1 */
    { 0xa58, 0x00000000 }, /* SW_WR_DESKEWL_CS2_CON2 */
    { 0xa5c, 0x00000000 }, /* SW_WR_DESKEWL_CS2_CON3 */
    { 0xa60, 0x00000000 }, /* SW_WR_DESKEWL_CS2_CON4 */
    { 0xa64, 0x00000000 }, /* SW_WR_DESKEWL_CS2_CON5 */
    { 0xa68, 0x00000000 }, /* SW_WR_DESKEWL_CS2_CON6 */
    { 0xa6c, 0x00000000 }, /* SW_WR_DESKEWL_CS2_CON7 */
    { 0xa70, 0x00000000 }, /* SW_DM_DESKEWL_CS2_CON0 */
    { 0xa74, 0x00000000 }, /* WR_DESKEWC_CS2_CON0 */
    { 0xa78, 0x00000000 }, /* WR_DESKEWC_CS2_CON1 */
    { 0xa7c, 0x00000000 }, /* WR_DESKEWC_CS2_CON2 */
    { 0xa80, 0x00000000 }, /* WR_DESKEWC_CS2_CON3 */
    { 0xa84, 0x00000000 }, /* WR_DESKEWC_CS2_CON4 */
    { 0xa88, 0x00000000 }, /* WR_DESKEWC_CS2_CON5 */
    { 0xa8c, 0x00000000 }, /* WR_DESKEWC_CS2_CON6 */
    { 0xa90, 0x00000000 }, /* WR_DESKEWC_CS2_CON7 */
    { 0xa94, 0x00000000 }, /* DM_DESKEWC_CS2_CON0 */
    { 0xa98, 0x00000000 }, /* WR_DESKEWL_CS2_CON0 */
    { 0xa9c, 0x00000000 }, /* WR_DESKEWL_CS2_CON1 */
    { 0xaa0, 0x00000000 }, /* WR_DESKEWL_CS2_CON2 */
    { 0xaa4, 0x00000000 }, /* WR_DESKEWL_CS2_CON3 */
    { 0xaa8, 0x00000000 }, /* WR_DESKEWL_CS2_CON4 */
    { 0xaac, 0x00000000 }, /* WR_DESKEWL_CS2_CON5 */
    { 0xab0, 0x00000000 }, /* WR_DESKEWL_CS2_CON6 */
    { 0xab4, 0x00000000 }, /* WR_DESKEWL_CS2_CON7 */
    { 0xab8, 0x00000000 }, /* DM_DESKEWL_CS2_CON0 */
    { 0xabc, 0x00000000 }, /* SW_WR_DESKEWC_CS3_CON0 */
    { 0xac0, 0x00000000 }, /* SW_WR_DESKEWC_CS3_CON1 */
    { 0xac4, 0x00000000 }, /* SW_WR_DESKEWC_CS3_CON2 */
    { 0xac8, 0x00000000 }, /* SW_WR_DESKEWC_CS3_CON3 */
    { 0xacc, 0x00000000 }, /* SW_WR_DESKEWC_CS3_CON4 */
    { 0xad0, 0x00000000 }, /* SW_WR_DESKEWC_CS3_CON5 */
    { 0xad4, 0x00000000 }, /* SW_WR_DESKEWC_CS3_CON6 */
    { 0xad8, 0x00000000 }, /* SW_WR_DESKEWC_CS3_CON7 */
    { 0xadc, 0x00000000 }, /* SW_WR_DM_DESKEWC_CS3_CON0 */
    { 0xae0, 0x00000000 }, /* SW_WR_DESKEWL_CS3_CON0 */
    { 0xae4, 0x00000000 }, /* SW_WR_DESKEWL_CS3_CON1 */
    { 0xae8, 0x00000000 }, /* SW_WR_DESKEWL_CS3_CON2 */
    { 0xaec, 0x00000000 }, /* SW_WR_DESKEWL_CS3_CON3 */
    { 0xaf0, 0x00000000 }, /* SW_WR_DESKEWL_CS3_CON4 */
    { 0xaf4, 0x00000000 }, /* SW_WR_DESKEWL_CS3_CON5 */
    { 0xaf8, 0x00000000 }, /* SW_WR_DESKEWL_CS3_CON6 */
    { 0xafc, 0x00000000 }, /* SW_WR_DESKEWL_CS3_CON7 */
    { 0xb00, 0x00000000 }, /* SW_DM_DESKEWL_CS3_CON0 */
    { 0xb04, 0x00000000 }, /* WR_DESKEWC_CS3_CON0 */
    { 0xb08, 0x00000000 }, /* WR_DESKEWC_CS3_CON1 */
    { 0xb0c, 0x00000000 }, /* WR_DESKEWC_CS3_CON2 */
    { 0xb10, 0x00000000 }, /* WR_DESKEWC_CS3_CON3 */
    { 0xb14, 0x00000000 }, /* WR_DESKEWC_CS3_CON4 */
    { 0xb18, 0x00000000 }, /* WR_DESKEWC_CS3_CON5 */
    { 0xb1c, 0x00000000 }, /* WR_DESKEWC_CS3_CON6 */
    { 0xb20, 0x00000000 }, /* WR_DESKEWC_CS3_CON7 */
    { 0xb24, 0x00000000 }, /* DM_DESKEWC_CS3_CON0 */
    { 0xb28, 0x00000000 }, /* WR_DESKEWL_CS3_CON0 */
    { 0xb2c, 0x00000000 }, /* WR_DESKEWL_CS3_CON1 */
    { 0xb30, 0x00000000 }, /* WR_DESKEWL_CS3_CON2 */
    { 0xb34, 0x00000000 }, /* WR_DESKEWL_CS3_CON3 */
    { 0xb38, 0x00000000 }, /* WR_DESKEWL_CS3_CON4 */
    { 0xb3c, 0x00000000 }, /* WR_DESKEWL_CS3_CON5 */
    { 0xb40, 0x00000000 }, /* WR_DESKEWL_CS3_CON6 */
    { 0xb44, 0x00000000 }, /* WR_DESKEWL_CS3_CON7 */
    { 0xb48, 0x00000000 }, /* DM_DESKEWL_CS3_CON0 */
    { 0xb4c, 0x00000000 }, /* CMD_DESKEWC_CON0 */
    { 0xb50, 0x00000000 }, /* CMD_DESKEWC_CON1 */
    { 0xb54, 0x00000000 }, /* CMD_DESKEWC_CON2 */
};
static bool phy_valid(hwaddr off)
{
    for (unsigned i = 0; i < ARRAY_SIZE(phy_inventory); i++) {
        if (phy_inventory[i].off == off) { return true; }
    }
    return false;
}
static MemTxResult phy_read(void *opaque, hwaddr off, uint64_t *value,
                           unsigned size, MemTxAttrs attrs)
{
    if (!phy_valid(off)) { return MEMTX_DECODE_ERROR; }
    *value = ((uint32_t *)opaque)[off / 4];
    return MEMTX_OK;
}
static MemTxResult phy_write(void *opaque, hwaddr off, uint64_t value,
                            unsigned size, MemTxAttrs attrs)
{
    uint32_t *words = opaque;
    if (!phy_valid(off)) { return MEMTX_DECODE_ERROR; }
    /* Calibration results and version are hardware-owned. */
    if ((off >= 0xe4 && off <= 0x150) ||
        (off >= 0x25c && off <= 0x3ac) || off == 0x3cc) {
        return MEMTX_OK;
    }
    if (off == 0x68c || off == 0x690 || off == 0x69c || off == 0x6a0) {
        return MEMTX_OK;
    }
    if (off == 0x684) {
        words[off / 4] = value & 0xffff0006;
        bool read = value & 2, write = value & 4;
        bool trained = (!read || words[0x100 / 4]) &&
                       (!write || words[0x130 / 4]);
        if ((read || write) && trained && (value >> 16) >= 2 &&
            (words[0xb4 / 4] & (1U << 18)) &&
            (words[0x688 / 4] & 0x30000000)) {
            words[off / 4] |= 1;
            /* Already centered: zero correction, 32 fine steps each side. */
            words[0x68c / 4] = words[0x690 / 4] = 0;
            words[0x69c / 4] = words[0x6a0 / 4] = 0x00200020;
        }
        return MEMTX_OK;
    }
    if (off == 0xb4) {
        /* Only ctrl_inc and the explicitly enabled initial-code override are writable. */
        uint32_t mask = 0x20007f | ((value & (1U << 21)) ? 0x7fc00000 : 0);
        words[off / 4] = (words[off / 4] & ~mask) | (value & mask);
        return MEMTX_OK;
    }
    words[off / 4] = value;
    if (off == 0xb0) {
        /* Ideal jitter-free DLL, nominal lock code 0x40. Lock disappears
         * when the guest disables the DLL; it is not a permanent ready bit. */
        words[0xb4 / 4] = (words[0xb4 / 4] & ~0x1c0000) |
                          ((value & (1U << 5)) ? 0x1c0000 : 0);
    }
    if (off == 0x3c8) {
        /* A ZQ request with its clock enabled calibrates the ideal endpoint.
         * Monitor codes 4/4 represent the virtual board's nominal impedance. */
        words[0x3cc / 4] &= ~0x1ff;
        if ((value & 0x08000002) == 0x08000002) {
            words[0x3cc / 4] |= 1 | (4 << 6) | (4 << 3);
        }
    }
    return MEMTX_OK;
}
static const MemoryRegionOps phy_ops = {
    .read_with_attrs = phy_read, .write_with_attrs = phy_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4, .unaligned = false },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};
static const struct { unsigned off; uint32_t reset; } dmc_inventory[] = {
    { 0x0, 0x00002000 }, /* MC_CONFIG */
    { 0x4, 0x00000000 }, /* MR_COMMAND_DATA */
    { 0x8, 0x00000000 }, /* MR_COMMAND_RD_DATA */
    { 0xc, 0x00000000 }, /* MR_COMMAND_CTRL */
    { 0x10, 0x00000000 }, /* DRAM_COMMAND_DATA */
    { 0x14, 0x00000000 }, /* DRAM_COMMAND_CTRL */
    { 0x20, 0x00000000 }, /* DRAM_INIT_DONE */
    { 0x30, 0x00000000 }, /* IP_PART_NUM */
    { 0x40, 0x00000000 }, /* INT_TEST_CTRL */
    { 0x100, 0x00000000 }, /* REFRESH_TYPE_0 */
    { 0x104, 0x00000000 }, /* REFRESH_CTRL */
    { 0x108, 0x00000000 }, /* TEMP_CTRL */
    { 0x10c, 0x00000000 }, /* MRR_BYTE_LANE */
    { 0x114, 0x00000000 }, /* TEMP_STATUS */
    { 0x118, 0x00000000 }, /* MR4_INTERVAL */
    { 0x11c, 0x00000000 }, /* BYTE_LANE_INVERSION */
    { 0x200, 0x00000000 }, /* PER_TRAIN_CTRL0_0 */
    { 0x204, 0x00000000 }, /* PER_TRAIN_CTRL1_0 */
    { 0x210, 0x00000000 }, /* DFS_TRAIN_CTRL */
    { 0x220, 0x00000000 }, /* PWR_TRAIN_CTRL */
    { 0x240, 0x00000000 }, /* GATE_TRAIN_SW */
    { 0x244, 0x00000000 }, /* RD_TRAIN_SW */
    { 0x248, 0x00000000 }, /* WR_LEVEL_SW */
    { 0x250, 0x00000000 }, /* WR_TRAIN_SW */
    { 0x25c, 0x00000000 }, /* SW_TRAIN_START */
    { 0x300, 0x00000000 }, /* PCH_CTRL */
    { 0x304, 0x00000000 }, /* PCH_FREQ_CTRL */
    { 0x310, 0x00000000 }, /* DFS_CTRL0 */
    { 0x314, 0x00000000 }, /* DFS_CTRL1 */
    { 0x320, 0x00000000 }, /* DRAMCLK_DISABLE_CTRL */
    { 0x324, 0x00000000 }, /* DPWDN_DSR_CTRL */
    { 0x330, 0x00000000 }, /* DCG_ENABLE */
    { 0x334, 0x00000000 }, /* PHY_LP_CTRL */
    { 0x338, 0x00000000 }, /* DEVICE_PWRSURGE */
    { 0x340, 0x00000000 }, /* DFS_COMMAND_0 */
    { 0x344, 0x00000000 }, /* DFS_COMMAND_DELAY_0 */
    { 0x348, 0x00000000 }, /* DFS_COMMAND_1 */
    { 0x34c, 0x00000000 }, /* DFS_COMMAND_DELAY_1 */
    { 0x350, 0x00000000 }, /* DFS_COMMAND_2 */
    { 0x354, 0x00000000 }, /* DFS_COMMAND_DELAY_2 */
    { 0x358, 0x00000000 }, /* DFS_COMMAND_3 */
    { 0x35c, 0x00000000 }, /* DFS_COMMAND_DELAY_3 */
    { 0x360, 0x00000000 }, /* DFS_COMMAND_4 */
    { 0x364, 0x00000000 }, /* DFS_COMMAND_DELAY_4 */
    { 0x368, 0x00000000 }, /* DFS_COMMAND_5 */
    { 0x36c, 0x00000000 }, /* DFS_COMMAND_DELAY_5 */
    { 0x370, 0x00000000 }, /* DFS_COMMAND_6 */
    { 0x374, 0x00000000 }, /* DFS_COMMAND_DELAY_6 */
    { 0x378, 0x00000000 }, /* DFS_COMMAND_7 */
    { 0x37c, 0x00000000 }, /* DFS_COMMAND_DELAY_7 */
    { 0x380, 0x00000000 }, /* DFS_COMMAND_8 */
    { 0x384, 0x00000000 }, /* DFS_COMMAND_DELAY_8 */
    { 0x388, 0x00000000 }, /* DFS_COMMAND_9 */
    { 0x38c, 0x00000000 }, /* DFS_COMMAND_DELAY_9 */
    { 0x390, 0x00000000 }, /* DFS_COMMAND_10 */
    { 0x394, 0x00000000 }, /* DFS_COMMAND_DELAY_10 */
    { 0x398, 0x00000000 }, /* DFS_COMMAND_11 */
    { 0x39c, 0x00000000 }, /* DFS_COMMAND_DELAY_11 */
    { 0x3a0, 0x00000000 }, /* DFS_COMMAND_12 */
    { 0x3a4, 0x00000000 }, /* DFS_COMMAND_DELAY_12 */
    { 0x3a8, 0x00000000 }, /* DFS_COMMAND_13 */
    { 0x3ac, 0x00000000 }, /* DFS_COMMAND_DELAY_13 */
    { 0x3b0, 0x00000000 }, /* DFS_COMMAND_14 */
    { 0x3b4, 0x00000000 }, /* DFS_COMMAND_DELAY_14 */
    { 0x3b8, 0x00000000 }, /* DFS_COMMAND_15 */
    { 0x3bc, 0x00000000 }, /* DFS_COMMAND_DELAY_15 */
    { 0x410, 0x00000000 }, /* LATENCY_CTRL */
    { 0x420, 0x00000000 }, /* WR_MODE_CTRL0 */
    { 0x424, 0x00000000 }, /* WR_MODE_CTRL1 */
    { 0x428, 0x00000000 }, /* WR_MODE_CTRL2 */
    { 0x42c, 0x00000000 }, /* PAGE_POLICY */
    { 0x430, 0x00000000 }, /* URGENCY_CTRL_0 */
    { 0x440, 0x00000000 }, /* CONGEST_CTRL */
    { 0x500, 0x00000001 }, /* PHY_CTRL */
    { 0x504, 0x00000000 }, /* UPDATE_CTRL */
    { 0x50c, 0x00000000 }, /* DRAM_RESET_CTRL */
    { 0x510, 0x00000000 }, /* PHYUPD_CTRL */
    { 0x514, 0x00000000 }, /* PHY_CTRL2 */
    { 0x520, 0x00000000 }, /* DFI_SIGNAL_GEN */
    { 0x524, 0x00000000 }, /* DQ_IO_READ */
    { 0x528, 0x00000000 }, /* PHY_INT_STATUS */
    { 0x52c, 0x00000000 }, /* PHY_INT_CLEAR */
    { 0x600, 0x00000000 }, /* REF_INTERVAL0 */
    { 0x604, 0x00000000 }, /* REF_INTERVAL1 */
    { 0x608, 0x00000000 }, /* REF_INTERVAL2 */
    { 0x60c, 0x00000000 }, /* REF_INTERVAL3 */
    { 0x610, 0x00000000 }, /* REF_INTERVAL4 */
    { 0x614, 0x00000000 }, /* REF_INTERVAL5 */
    { 0x618, 0x00000000 }, /* REF_INTERVAL6 */
    { 0x61c, 0x00000000 }, /* REF_INTERVAL7 */
    { 0x620, 0x00000000 }, /* TIMING_PARAM0_0 */
    { 0x624, 0x00000000 }, /* TIMING_PARAM1_0 */
    { 0x628, 0x00000000 }, /* TIMING_PARAM2_0 */
    { 0x62c, 0x00000000 }, /* TIMING_PARAM3_0 */
    { 0x630, 0x00000000 }, /* TIMING_PARAM4_0 */
    { 0x634, 0x00000000 }, /* TIMING_PARAM5_0 */
    { 0x638, 0x00000000 }, /* TIMING_PARAM6_0 */
    { 0x63c, 0x00000000 }, /* TIMING_PARAM7_0 */
    { 0x640, 0x00000000 }, /* TIMING_PARAM8_0 */
    { 0x644, 0x00000000 }, /* TIMING_PARAM9_0 */
    { 0x648, 0x00000000 }, /* TIMING_PARAM10_0 */
    { 0x64c, 0x00000000 }, /* TIMING_PARAM11_0 */
    { 0x650, 0x00000000 }, /* TIMING_PARAM_DERATE0_0 */
    { 0x654, 0x00000000 }, /* TIMING_PARAM_DERATE1_0 */
    { 0x658, 0x00000000 }, /* TIMING_SCHEDULER_0 */
    { 0x65c, 0x00000000 }, /* TIMING_ZQCAL_0 */
    { 0x660, 0x00000000 }, /* TIMING_CONFIGURE_0 */
    { 0x678, 0x00000000 }, /* TIMING_PARAM_RCLK */
    { 0x680, 0x00000000 }, /* DFI_TIMING_PARAM0_0 */
    { 0x684, 0x00000000 }, /* DFI_TIMING_PARAM1_0 */
    { 0x688, 0x00000000 }, /* DFI_TIMING_PARAM2_0 */
    { 0x68c, 0x00000000 }, /* DFI_TIMING_PARAM3_0 */
    { 0x690, 0x00000000 }, /* DFI_TIMING_PARAM4_0 */
    { 0x698, 0x00000000 }, /* DFI_TIMING_PARAM6_0 */
    { 0x69c, 0x00000000 }, /* DFI_TIMING_PARAM7_0 */
    { 0x6a0, 0x00000000 }, /* DFI_TIMING_PARAM8_0 */
    { 0x6a4, 0x00000000 }, /* DFI_TIMING_PARAM9_0 */
    { 0x6a8, 0x00000000 }, /* DFI_TIMING_PARAM10_0 */
    { 0x900, 0x00000000 }, /* REFRESH_TYPE_1 */
    { 0xa00, 0x00000000 }, /* PER_TRAIN_CTRL0_1 */
    { 0xa04, 0x00000000 }, /* PER_TRAIN_CTRL1_1 */
    { 0xc30, 0x00000000 }, /* URGENCY_CTRL_1 */
    { 0xe20, 0x00000000 }, /* TIMING_PARAM0_1 */
    { 0xe24, 0x00000000 }, /* TIMING_PARAM1_1 */
    { 0xe28, 0x00000000 }, /* TIMING_PARAM2_1 */
    { 0xe2c, 0x00000000 }, /* TIMING_PARAM3_1 */
    { 0xe30, 0x00000000 }, /* TIMING_PARAM4_1 */
    { 0xe34, 0x00000000 }, /* TIMING_PARAM5_1 */
    { 0xe38, 0x00000000 }, /* TIMING_PARAM6_1 */
    { 0xe3c, 0x00000000 }, /* TIMING_PARAM7_1 */
    { 0xe40, 0x00000000 }, /* TIMING_PARAM8_1 */
    { 0xe44, 0x00000000 }, /* TIMING_PARAM9_1 */
    { 0xe48, 0x00000000 }, /* TIMING_PARAM10_1 */
    { 0xe4c, 0x00000000 }, /* TIMING_PARAM11_1 */
    { 0xe50, 0x00000000 }, /* TIMING_PARAM_DERATE0_1 */
    { 0xe54, 0x00000000 }, /* TIMING_PARAM_DERATE1_1 */
    { 0xe58, 0x00000000 }, /* TIMING_SCHEDULER_1 */
    { 0xe5c, 0x00000000 }, /* TIMING_ZQCAL_1 */
    { 0xe60, 0x00000000 }, /* TIMING_CONFIGURE_1 */
    { 0xe80, 0x00000000 }, /* DFI_TIMING_PARAM0_1 */
    { 0xe84, 0x00000000 }, /* DFI_TIMING_PARAM1_1 */
    { 0xe88, 0x00000000 }, /* DFI_TIMING_PARAM2_1 */
    { 0xe8c, 0x00000000 }, /* DFI_TIMING_PARAM3_1 */
    { 0xe90, 0x00000000 }, /* DFI_TIMING_PARAM4_1 */
    { 0xe98, 0x00000000 }, /* DFI_TIMING_PARAM6_1 */
    { 0xe9c, 0x00000000 }, /* DFI_TIMING_PARAM7_1 */
    { 0xea0, 0x00000000 }, /* DFI_TIMING_PARAM8_1 */
    { 0xea4, 0x00000000 }, /* DFI_TIMING_PARAM9_1 */
    { 0xea8, 0x00000000 }, /* DFI_TIMING_PARAM10_1 */
    { 0x1004, 0x00000000 }, /* ACTION */
    { 0x1010, 0x00000000 }, /* AR_INT_STATUS */
    { 0x1014, 0x00000000 }, /* INT_CLEAR */
    { 0x1020, 0x00000000 }, /* AR_FAIL_ADDRESS_LOW */
    { 0x1024, 0x00000000 }, /* AR_FAIL_ADDRESS_HIGH */
    { 0x1028, 0x00000000 }, /* AR_FAIL_CONTROL */
    { 0x102c, 0x00000000 }, /* AR_FAIL_ID */
    { 0x1030, 0x00000000 }, /* AW_INT_STATUS */
    { 0x1040, 0x00000000 }, /* AW_FAIL_ADDRESS_LOW */
    { 0x1044, 0x00000000 }, /* AW_FAIL_ADDRESS_HIGH */
    { 0x1048, 0x00000000 }, /* AW_FAIL_CONTROL */
    { 0x104c, 0x00000000 }, /* AW_FAIL_ID */
    { 0x1100, 0x00000000 }, /* REGION_BASE_LOW_0 */
    { 0x1104, 0x00000000 }, /* REGION_BASE_HIGH_0 */
    { 0x1108, 0xfffff000 }, /* REGION_TOP_LOW_0 */
    { 0x110c, 0xffffffff }, /* REGION_TOP_HIGH_0 */
    { 0x1110, 0x00000000 }, /* REGION_ATTRIBUTES_0 */
    { 0x1114, 0x00000000 }, /* REGION_ID_ACCESS_0 */
    { 0x1120, 0x00000000 }, /* REGION_BASE_LOW_1 */
    { 0x1124, 0x00000000 }, /* REGION_BASE_HIGH_1 */
    { 0x1128, 0x00000000 }, /* REGION_TOP_LOW_1 */
    { 0x112c, 0x00000000 }, /* REGION_TOP_HIGH_1 */
    { 0x1130, 0x00000000 }, /* REGION_ATTRIBUTES_1 */
    { 0x1134, 0x00000000 }, /* REGION_ID_ACCESS_1 */
    { 0x1140, 0x00000000 }, /* REGION_BASE_LOW_2 */
    { 0x1144, 0x00000000 }, /* REGION_BASE_HIGH_2 */
    { 0x1148, 0x00000000 }, /* REGION_TOP_LOW_2 */
    { 0x114c, 0x00000000 }, /* REGION_TOP_HIGH_2 */
    { 0x1150, 0x00000000 }, /* REGION_ATTRIBUTES_2 */
    { 0x1154, 0x00000000 }, /* REGION_ID_ACCESS_2 */
    { 0x1160, 0x00000000 }, /* REGION_BASE_LOW_3 */
    { 0x1164, 0x00000000 }, /* REGION_BASE_HIGH_3 */
    { 0x1168, 0x00000000 }, /* REGION_TOP_LOW_3 */
    { 0x116c, 0x00000000 }, /* REGION_TOP_HIGH_3 */
    { 0x1170, 0x00000000 }, /* REGION_ATTRIBUTES_3 */
    { 0x1174, 0x00000000 }, /* REGION_ID_ACCESS_3 */
    { 0x1180, 0x00000000 }, /* REGION_BASE_LOW_4 */
    { 0x1184, 0x00000000 }, /* REGION_BASE_HIGH_4 */
    { 0x1188, 0x00000000 }, /* REGION_TOP_LOW_4 */
    { 0x118c, 0x00000000 }, /* REGION_TOP_HIGH_4 */
    { 0x1190, 0x00000000 }, /* REGION_ATTRIBUTES_4 */
    { 0x1194, 0x00000000 }, /* REGION_ID_ACCESS_4 */
    { 0x11a0, 0x00000000 }, /* REGION_BASE_LOW_5 */
    { 0x11a4, 0x00000000 }, /* REGION_BASE_HIGH_5 */
    { 0x11a8, 0x00000000 }, /* REGION_TOP_LOW_5 */
    { 0x11ac, 0x00000000 }, /* REGION_TOP_HIGH_5 */
    { 0x11b0, 0x00000000 }, /* REGION_ATTRIBUTES_5 */
    { 0x11b4, 0x00000000 }, /* REGION_ID_ACCESS_5 */
    { 0x11c0, 0x00000000 }, /* REGION_BASE_LOW_6 */
    { 0x11c4, 0x00000000 }, /* REGION_BASE_HIGH_6 */
    { 0x11c8, 0x00000000 }, /* REGION_TOP_LOW_6 */
    { 0x11cc, 0x00000000 }, /* REGION_TOP_HIGH_6 */
    { 0x11d0, 0x00000000 }, /* REGION_ATTRIBUTES_6 */
    { 0x11d4, 0x00000000 }, /* REGION_ID_ACCESS_6 */
    { 0x11e0, 0x00000000 }, /* REGION_BASE_LOW_7 */
    { 0x11e4, 0x00000000 }, /* REGION_BASE_HIGH_7 */
    { 0x11e8, 0x00000000 }, /* REGION_TOP_LOW_7 */
    { 0x11ec, 0x00000000 }, /* REGION_TOP_HIGH_7 */
    { 0x11f0, 0x00000000 }, /* REGION_ATTRIBUTES_7 */
    { 0x11f4, 0x00000000 }, /* REGION_ID_ACCESS_7 */
    { 0x1200, 0x00000000 }, /* REGION_BASE_LOW_8 */
    { 0x1204, 0x00000000 }, /* REGION_BASE_HIGH_8 */
    { 0x1208, 0x00000000 }, /* REGION_TOP_LOW_8 */
    { 0x120c, 0x00000000 }, /* REGION_TOP_HIGH_8 */
    { 0x1210, 0x00000000 }, /* REGION_ATTRIBUTES_8 */
    { 0x1214, 0x00000000 }, /* REGION_ID_ACCESS_8 */
    { 0x1220, 0x00000000 }, /* REGION_BASE_LOW_9 */
    { 0x1224, 0x00000000 }, /* REGION_BASE_HIGH_9 */
    { 0x1228, 0x00000000 }, /* REGION_TOP_LOW_9 */
    { 0x122c, 0x00000000 }, /* REGION_TOP_HIGH_9 */
    { 0x1230, 0x00000000 }, /* REGION_ATTRIBUTES_9 */
    { 0x1234, 0x00000000 }, /* REGION_ID_ACCESS_9 */
    { 0x1240, 0x00000000 }, /* REGION_BASE_LOW_10 */
    { 0x1244, 0x00000000 }, /* REGION_BASE_HIGH_10 */
    { 0x1248, 0x00000000 }, /* REGION_TOP_LOW_10 */
    { 0x124c, 0x00000000 }, /* REGION_TOP_HIGH_10 */
    { 0x1250, 0x00000000 }, /* REGION_ATTRIBUTES_10 */
    { 0x1254, 0x00000000 }, /* REGION_ID_ACCESS_10 */
    { 0x1260, 0x00000000 }, /* REGION_BASE_LOW_11 */
    { 0x1264, 0x00000000 }, /* REGION_BASE_HIGH_11 */
    { 0x1268, 0x00000000 }, /* REGION_TOP_LOW_11 */
    { 0x126c, 0x00000000 }, /* REGION_TOP_HIGH_11 */
    { 0x1270, 0x00000000 }, /* REGION_ATTRIBUTES_11 */
    { 0x1274, 0x00000000 }, /* REGION_ID_ACCESS_11 */
    { 0x1280, 0x00000000 }, /* REGION_BASE_LOW_12 */
    { 0x1284, 0x00000000 }, /* REGION_BASE_HIGH_12 */
    { 0x1288, 0x00000000 }, /* REGION_TOP_LOW_12 */
    { 0x128c, 0x00000000 }, /* REGION_TOP_HIGH_12 */
    { 0x1290, 0x00000000 }, /* REGION_ATTRIBUTES_12 */
    { 0x1294, 0x00000000 }, /* REGION_ID_ACCESS_12 */
    { 0x12a0, 0x00000000 }, /* REGION_BASE_LOW_13 */
    { 0x12a4, 0x00000000 }, /* REGION_BASE_HIGH_13 */
    { 0x12a8, 0x00000000 }, /* REGION_TOP_LOW_13 */
    { 0x12ac, 0x00000000 }, /* REGION_TOP_HIGH_13 */
    { 0x12b0, 0x00000000 }, /* REGION_ATTRIBUTES_13 */
    { 0x12b4, 0x00000000 }, /* REGION_ID_ACCESS_13 */
    { 0x12c0, 0x00000000 }, /* REGION_BASE_LOW_14 */
    { 0x12c4, 0x00000000 }, /* REGION_BASE_HIGH_14 */
    { 0x12c8, 0x00000000 }, /* REGION_TOP_LOW_14 */
    { 0x12cc, 0x00000000 }, /* REGION_TOP_HIGH_14 */
    { 0x12d0, 0x00000000 }, /* REGION_ATTRIBUTES_14 */
    { 0x12d4, 0x00000000 }, /* REGION_ID_ACCESS_14 */
    { 0x12e0, 0x00000000 }, /* REGION_BASE_LOW_15 */
    { 0x12e4, 0x00000000 }, /* REGION_BASE_HIGH_15 */
    { 0x12e8, 0x00000000 }, /* REGION_TOP_LOW_15 */
    { 0x12ec, 0x00000000 }, /* REGION_TOP_HIGH_15 */
    { 0x12f0, 0x00000000 }, /* REGION_ATTRIBUTES_15 */
    { 0x12f4, 0x00000000 }, /* REGION_ID_ACCESS_15 */
    { 0x1300, 0x00000000 }, /* REGION_BASE_LOW_16 */
    { 0x1304, 0x00000000 }, /* REGION_BASE_HIGH_16 */
    { 0x1308, 0x00000000 }, /* REGION_TOP_LOW_16 */
    { 0x130c, 0x00000000 }, /* REGION_TOP_HIGH_16 */
    { 0x1310, 0x00000000 }, /* REGION_ATTRIBUTES_16 */
    { 0x1314, 0x00000000 }, /* REGION_ID_ACCESS_16 */
    { 0x1700, 0x00000000 }, /* CR_UPDATE_CTRL */
    { 0x1704, 0x00000000 }, /* DCG_ENABLE_PREPROC */
    { 0x1800, 0x00000000 }, /* SCR_CONFIG */
    { 0x1804, 0x00000000 }, /* SCR_ACTION */
    { 0x1810, 0x00000000 }, /* SCR_AR_INT_STATUS */
    { 0x1814, 0x00000000 }, /* SCR_INT_CLEAR */
    { 0x1820, 0x00000000 }, /* SCR_AR_FAIL_ADDRESS_LOW */
    { 0x1824, 0x00000000 }, /* SCR_AR_FAIL_ADDRESS_HIGH */
    { 0x182c, 0x00000000 }, /* SCR_AR_FAIL_ID */
    { 0x1830, 0x00000000 }, /* SCR_AW_INT_STATUS */
    { 0x1840, 0x00000000 }, /* SCR_AW_FAIL_ADDRESS_LOW */
    { 0x1844, 0x00000000 }, /* SCR_AW_FAIL_ADDRESS_HIGH */
    { 0x184c, 0x00000000 }, /* SCR_AW_FAIL_ID */
    { 0x1900, 0x00000000 }, /* SCR_REGION_BASE_LOW_0 */
    { 0x1904, 0x00000000 }, /* SCR_REGION_BASE_HIGH_0 */
    { 0x1908, 0x00000000 }, /* SCR_REGION_TOP_LOW_0 */
    { 0x190c, 0x00000000 }, /* SCR_REGION_TOP_HIGH_0 */
    { 0x1910, 0x00000000 }, /* SCR_REGION_ATTRIBUTES_0 */
    { 0x1914, 0x00000000 }, /* SCR_REGION_ID_ACCESS_0 */
    { 0x1920, 0x00000000 }, /* SCR_REGION_BASE_LOW_1 */
    { 0x1924, 0x00000000 }, /* SCR_REGION_BASE_HIGH_1 */
    { 0x1928, 0x00000000 }, /* SCR_REGION_TOP_LOW_1 */
    { 0x192c, 0x00000000 }, /* SCR_REGION_TOP_HIGH_1 */
    { 0x1930, 0x00000000 }, /* SCR_REGION_ATTRIBUTES_1 */
    { 0x1934, 0x00000000 }, /* SCR_REGION_ID_ACCESS_1 */
    { 0x1940, 0x00000000 }, /* SCR_REGION_BASE_LOW_2 */
    { 0x1944, 0x00000000 }, /* SCR_REGION_BASE_HIGH_2 */
    { 0x1948, 0x00000000 }, /* SCR_REGION_TOP_LOW_2 */
    { 0x194c, 0x00000000 }, /* SCR_REGION_TOP_HIGH_2 */
    { 0x1950, 0x00000000 }, /* SCR_REGION_ATTRIBUTES_2 */
    { 0x1954, 0x00000000 }, /* SCR_REGION_ID_ACCESS_2 */
    { 0x1960, 0x00000000 }, /* SCR_REGION_BASE_LOW_3 */
    { 0x1964, 0x00000000 }, /* SCR_REGION_BASE_HIGH_3 */
    { 0x1968, 0x00000000 }, /* SCR_REGION_TOP_LOW_3 */
    { 0x196c, 0x00000000 }, /* SCR_REGION_TOP_HIGH_3 */
    { 0x1970, 0x00000000 }, /* SCR_REGION_ATTRIBUTES_3 */
    { 0x1974, 0x00000000 }, /* SCR_REGION_ID_ACCESS_3 */
    { 0x1980, 0x00000000 }, /* SCR_REGION_BASE_LOW_4 */
    { 0x1984, 0x00000000 }, /* SCR_REGION_BASE_HIGH_4 */
    { 0x1988, 0x00000000 }, /* SCR_REGION_TOP_LOW_4 */
    { 0x198c, 0x00000000 }, /* SCR_REGION_TOP_HIGH_4 */
    { 0x1990, 0x00000000 }, /* SCR_REGION_ATTRIBUTES_4 */
    { 0x1994, 0x00000000 }, /* SCR_REGION_ID_ACCESS_4 */
    { 0x19a0, 0x00000000 }, /* SCR_REGION_BASE_LOW_5 */
    { 0x19a4, 0x00000000 }, /* SCR_REGION_BASE_HIGH_5 */
    { 0x19a8, 0x00000000 }, /* SCR_REGION_TOP_LOW_5 */
    { 0x19ac, 0x00000000 }, /* SCR_REGION_TOP_HIGH_5 */
    { 0x19b0, 0x00000000 }, /* SCR_REGION_ATTRIBUTES_5 */
    { 0x19b4, 0x00000000 }, /* SCR_REGION_ID_ACCESS_5 */
    { 0x19c0, 0x00000000 }, /* SCR_REGION_BASE_LOW_6 */
    { 0x19c4, 0x00000000 }, /* SCR_REGION_BASE_HIGH_6 */
    { 0x19c8, 0x00000000 }, /* SCR_REGION_TOP_LOW_6 */
    { 0x19cc, 0x00000000 }, /* SCR_REGION_TOP_HIGH_6 */
    { 0x19d0, 0x00000000 }, /* SCR_REGION_ATTRIBUTES_6 */
    { 0x19d4, 0x00000000 }, /* SCR_REGION_ID_ACCESS_6 */
    { 0x19e0, 0x00000000 }, /* SCR_REGION_BASE_LOW_7 */
    { 0x19e4, 0x00000000 }, /* SCR_REGION_BASE_HIGH_7 */
    { 0x19e8, 0x00000000 }, /* SCR_REGION_TOP_LOW_7 */
    { 0x19ec, 0x00000000 }, /* SCR_REGION_TOP_HIGH_7 */
    { 0x19f0, 0x00000000 }, /* SCR_REGION_ATTRIBUTES_7 */
    { 0x19f4, 0x00000000 }, /* SCR_REGION_ID_ACCESS_7 */
    { 0x1f00, 0x00000000 }, /* ADDRESS_CTRL0 */
    { 0x1f04, 0x00000000 }, /* ADDRESS_CTRL1 */
    { 0x1f10, 0x00000000 }, /* REGION_START_0 */
    { 0x1f14, 0x0007ffff }, /* REGION_END_0 */
    { 0x1f18, 0x00000000 }, /* REGION_CFG_0 */
    { 0x1f20, 0x00000000 }, /* REGION_START_1 */
    { 0x1f24, 0x0007ffff }, /* REGION_END_1 */
    { 0x1f28, 0x00000000 }, /* REGION_CFG_1 */
    { 0x1f30, 0x00000000 }, /* CHIP_SIZE_0 */
    { 0x1f34, 0x00000000 }, /* CHIP_SIZE_1 */
    { 0x1f58, 0x00000000 }, /* FSECC_CONFIG */
    { 0x1f5c, 0x00000000 }, /* ECC_INT_ENABLE */
    { 0x1f60, 0x00000000 }, /* ECC_INT_STATUS */
    { 0x1f68, 0x00000000 }, /* ECC_OVERRUN_SEC */
    { 0x1f6c, 0x00000000 }, /* ECC_OVERRUN_DED */
    { 0x1f80, 0x00000000 }, /* ECC_SEC_FAIL_ADDRESS0 */
    { 0x1f84, 0x00000000 }, /* ECC_SEC_FAIL_ADDRESS1 */
    { 0x1f8c, 0x00000000 }, /* ECC_SEC_FAIL_ID */
    { 0x1fc0, 0x00000000 }, /* ECC_SEC_CNT */
    { 0x1fc4, 0x00000000 }, /* ECC_SEC_CNT_OVER */
    { 0x1fc8, 0x00000000 }, /* ECC_SEC_CNT_START */
    { 0x1fcc, 0x00000000 }, /* ECC_SEC_CNT_STOP */
    { 0x1fe4, 0x00000000 }, /* FSECC_SEC_FAIL_INFO */
    { 0x1fe8, 0x00000000 }, /* FSECC_DED_FAIL_INFO */
};
static bool dmc_valid(hwaddr off)
{
    /* Stock TCC803x BL1 writes four per-boot random words here after
     * DRAM initialization. Retain them without claiming a cipher effect;
     * the sibling controller does not document these offsets. */
    if ((off >= 0x760 && off <= 0x76c) || off == 0x72c) { return true; }
    for (unsigned i = 0; i < ARRAY_SIZE(dmc_inventory); i++) {
        if (dmc_inventory[i].off == off) { return true; }
    }
    return false;
}
static MemTxResult dmc_read(void *opaque, hwaddr off, uint64_t *value,
                           unsigned size, MemTxAttrs attrs)
{
    MemoryConfig *s = opaque;
    if (!dmc_valid(off)) { return MEMTX_DECODE_ERROR; }
    *value = s->dmc[off / 4];
    return MEMTX_OK;
}
static MemTxResult dmc_write(void *opaque, hwaddr off, uint64_t value,
                            unsigned size, MemTxAttrs attrs)
{
    MemoryConfig *s = opaque;
    if (!dmc_valid(off)) { return MEMTX_DECODE_ERROR; }
    if (off == 0x240 || off == 0x244 || off == 0x248 || off == 0x250) {
        /* Enabling ranks clears earlier hardware responses. */
        s->dmc[off / 4] = value & 0x34070700;
        return MEMTX_OK;
    }
    if (off == 0x25c) {
        static const unsigned control[] = { 0x240, 0x244, 0x248, 0x250 };
        for (unsigned kind = 0; kind < 4; kind++) {
            if (!(value & (1U << kind))) { continue; }
            uint32_t *ctrl = &s->dmc[control[kind] / 4];
            unsigned ranks = (*ctrl >> 28) & 3;
            bool ready = s->dmc[0x50c / 4] & 1;
            for (unsigned bank = 0; bank < 2; bank++) {
                ready &= !!(s->phy[bank][0xb4 / 4] & (1U << 18));
            }
            *ctrl = (*ctrl & ~0x1f) | ranks | (ready ? 0 : 0x10);
            if (!ready || !ranks) { continue; }
            /* Nominal virtual eye: left=32, center=64, right=96 fine
             * steps in both data slices. No analog jitter is simulated. */
            for (unsigned bank = 0; bank < 2; bank++) {
                uint32_t *phy = s->phy[bank];
                if (kind == 0) { phy[0xf0 / 4] = 0x00400040; }
                if (kind == 1 || kind == 3) {
                    unsigned base = kind == 1 ? 0x100 : 0x130;
                    phy[base / 4] = 0x00400040;
                    phy[(base + 0x10) / 4] = 0x00200020;
                    phy[(base + 0x20) / 4] = 0x00600060;
                }
                if (kind == 2) { phy[0] |= 1U << 16; }
            }
        }
        return MEMTX_OK;
    }
    if (off == 0x504) {
        /* Ideal synchronous DFI endpoint: boot initialization completes once;
         * later start assertions quiesce it until start is deasserted.
         * Status is hardware-owned, never copied from the written bit31.
         */
        bool start = value & (1U << 30);
        bool complete = !start || !s->dfi_bootstrapped;
        s->dfi_bootstrapped = true;
        s->dmc[off / 4] = (value & 0x4700ffff) | (complete ? 1U << 31 : 0);
        if (value & (1U << 16)) { s->dmc[off / 4] |= 1U << 20; }
        return MEMTX_OK;
    }
    if (off == 0xc) {
        uint32_t cmd = s->dmc[4 / 4];
        unsigned ranks = (cmd >> 28) & 3, addr = (cmd >> 16) & 255;
        if (!(s->dmc[0x50c / 4] & 1)) { return MEMTX_ERROR; }
        for (unsigned rank = 0; rank < 2; rank++) {
            if (!(ranks & (1U << rank))) { continue; }
            if ((value & 2) && addr != 8) {
                s->mode_register[rank][addr] = cmd & 0xffff;
            }
            if (value & 1) {
                uint32_t data = s->mode_register[rank][addr] & 255;
                s->dmc[8 / 4] = data * 0x01010101U;
            }
        }
        return MEMTX_OK;
    }
    if (off == 0x14) {
        /* Write-only direct-command strobe. The virtual endpoint has no
         * refresh decay, and calibration has no asynchronous DRAM response. */
        return MEMTX_OK;
    }
    if (off == 8 || off == 0x30 || off == 0x72c) { return MEMTX_OK; }
    s->dmc[off / 4] = value;
    return MEMTX_OK;
}
static const MemoryRegionOps dmc_ops = {
    .read_with_attrs = dmc_read, .write_with_attrs = dmc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4, .unaligned = false },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};
static bool config_valid(hwaddr off)
{
    return off <= 0x24 || (off >= 0x30 && off <= 0x44) ||
           (off >= 0x4c && off <= 0x54) || (off >= 0x60 && off <= 0xd4);
}
static MemTxResult config_read(void *opaque, hwaddr off, uint64_t *value,
                               unsigned size, MemTxAttrs attrs)
{
    MemoryConfig *s = opaque;
    if (!config_valid(off)) { return MEMTX_DECODE_ERROR; }
    *value = s->words[off / 4];
    return MEMTX_OK;
}
static MemTxResult config_write(void *opaque, hwaddr off, uint64_t value,
                                unsigned size, MemTxAttrs attrs)
{
    MemoryConfig *s = opaque;
    if (!config_valid(off)) { return MEMTX_DECODE_ERROR; }
    if (off == 0x24 || off == 0xc0) { return MEMTX_OK; }
    if (off == 0x50 || off == 0x64) { s->words[off / 4] &= ~value; }
    else { s->words[off / 4] = value; }
    return MEMTX_OK;
}
static uint64_t init_read(void *opaque, hwaddr off, unsigned size)
{
    return MEMORY_CONFIG(opaque)->init_done;
}
static void init_write(void *opaque, hwaddr off, uint64_t value, unsigned size)
{
    MemoryConfig *s = MEMORY_CONFIG(opaque);
    s->init_done = value & 1;
    qemu_log_mask(LOG_GUEST_ERROR, "DMC0 DRAM_INIT_DONE guest write=%u\n", s->init_done);
}
static uint64_t periclk_read(void *opaque, hwaddr off, unsigned size)
{
    return MEMORY_CONFIG(opaque)->io_periclk;
}
static void periclk_write(void *opaque, hwaddr off, uint64_t value, unsigned size)
{
    MEMORY_CONFIG(opaque)->io_periclk = value;
}
static const MemoryRegionOps periclk_ops = {
    .read = periclk_read, .write = periclk_write, .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4, .unaligned = false },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};
static MemTxResult wrapper_read(void *opaque, hwaddr off, uint64_t *value,
                                 unsigned size, MemTxAttrs attrs)
{
    uint32_t *words = opaque;
    if (!(words[0] & (1U << (off / 4)))) { return MEMTX_DECODE_ERROR; }
    *value = words[1 + off / 4];
    return MEMTX_OK;
}
static MemTxResult wrapper_write(void *opaque, hwaddr off, uint64_t value,
                                  unsigned size, MemTxAttrs attrs)
{
    uint32_t *words = opaque;
    if (!(words[0] & (1U << (off / 4)))) { return MEMTX_DECODE_ERROR; }
    words[1 + off / 4] = value;
    return MEMTX_OK;
}
static const MemoryRegionOps wrapper_ops = {
    .read_with_attrs = wrapper_read, .write_with_attrs = wrapper_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};
static const uint32_t wrapper_valid[] = {
    0x7, 0x1f, 0x3fffff, 3, 1, 0x1ff, 0x6fb7ff, 3, 0xfff, 1
};
/* Arm CoreLink TZC-400 r0p1 (DDI0504C), one filter, 32 address bits and
 * nine regions. The secure-only programming view includes the component ID
 * registers read by OP-TEE's tzc_init(), not just the configuration prefix. */
static bool tzc_valid(hwaddr off)
{
    return off <= 0x14 || (off >= 0x20 && off <= 0x2c) ||
           (off >= 0x100 && off < 0x220 && (off & 0x1f) <= 0x14) ||
           (off >= 0xfd0 && off <= 0xffc && !(off & 3));
}
static bool tzc_id_register(hwaddr off)
{
    return off >= 0xfd0 && off <= 0xffc;
}
static uint32_t tzc_id_value(hwaddr off)
{
    switch (off) {
    case 0xfd0: return 0x04;
    case 0xfd4: case 0xfd8: case 0xfdc: case 0xfec: return 0;
    case 0xfe0: return 0x60;
    case 0xfe4: return 0xb4;
    case 0xfe8: return 0x2b;
    case 0xff0: return 0x0d;
    case 0xff4: return 0xf0;
    case 0xff8: return 0x05;
    case 0xffc: return 0xb1;
    default: g_assert_not_reached();
    }
}
static void tzc_irq_update(MemoryConfig *s, unsigned controller)
{
    uint32_t *words = s->tzc[controller];
    qemu_set_irq(s->tzc_irq[controller],
                 !!(words[0x10 / 4] & 1) && !!(words[1] & 2));
}
static void tzc_dram_filter_update(MemoryConfig *s);
static MemTxResult tzc_read(void *opaque, hwaddr off, uint64_t *value,
                            unsigned size, MemTxAttrs attrs)
{
    if ((!attrs.unspecified && !attrs.secure) || !tzc_valid(off)) {
        return MEMTX_DECODE_ERROR;
    }
    TZCOpaque *bank = opaque;
    *value = tzc_id_register(off) ? tzc_id_value(off) :
             bank->parent->tzc[bank->index][off / 4];
    return MEMTX_OK;
}
static MemTxResult tzc_write(void *opaque, hwaddr off, uint64_t value,
                             unsigned size, MemTxAttrs attrs)
{
    TZCOpaque *bank = opaque;
    MemoryConfig *s = bank->parent;
    unsigned controller = bank->index;
    uint32_t *words = s->tzc[controller];
    if ((!attrs.unspecified && !attrs.secure) || !tzc_valid(off) || size != 4) {
        return MEMTX_DECODE_ERROR;
    }
    if (off == 8) {
        /* With no asynchronous outstanding AXI transactions in this model,
         * open_status follows open_request synchronously. */
        words[2] = (value & 1) * 0x10001;
    } else if (off == 0x14) {
        words[4] &= ~((value & 1) * 0x10101);
        tzc_irq_update(s, controller);
    } else if (off == 4) {
        words[1] = value & 3;
        tzc_irq_update(s, controller);
    } else if (off == 0x0c) {
        words[3] = value & 3;
    } else if (off >= 0x100 && off < 0x220) {
        unsigned region = (off - 0x100) / 0x20;
        switch (off & 0x1f) {
        case 0x00:
            if (region) { words[off / 4] = value & ~0xfffU; }
            break;
        case 0x04:
            if (region) { words[off / 4] = 0; } /* 32-bit build. */
            break;
        case 0x08:
            if (region) { words[off / 4] = value | 0xfffU; }
            break;
        case 0x0c:
            if (region) { words[off / 4] = 0; }
            break;
        case 0x10:
            words[off / 4] = (value & (region ? 0xc0000001 : 0xc0000000)) |
                             (region ? 0 : 1);
            break;
        case 0x14:
            words[off / 4] = value;
            break;
        }
    }
    /* BUILD_CONFIG, INT_STATUS, FAIL_*, region-zero address and ID registers
     * are read-only. Writes complete without changing their values. */
    if (off == 8 || (off >= 0x100 && off < 0x220)) {
        tzc_dram_filter_update(s);
    }
    return MEMTX_OK;
}
static bool tzc_config_accepts(void *opaque, hwaddr off, unsigned size,
                               bool is_write, MemTxAttrs attrs)
{
    return off % size == 0 && size <= 4 && (!is_write || size == 4);
}
static const MemoryRegionOps tzc_ops = {
    .read_with_attrs = tzc_read, .write_with_attrs = tzc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4,
               .unaligned = false, .accepts = tzc_config_accepts },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

static uint64_t tzc_region_address(uint32_t *words, unsigned region, bool top)
{
    unsigned off = 0x100 + region * 0x20 + (top ? 8 : 0);
    return ((uint64_t)words[(off + 4) / 4] << 32) | words[off / 4];
}
/* Return a matching region, or -1 for an enabled-region overlap. Region zero
 * is always enabled and is used only when no enabled higher region matches. */
static int tzc_select_region(uint32_t *words, uint64_t address)
{
    int selected = 0;
    for (unsigned region = 1; region < 9; region++) {
        uint32_t attr = words[(0x100 + region * 0x20 + 0x10) / 4];
        if (!(attr & 1)) { continue; }
        if (address >= tzc_region_address(words, region, false) &&
            address <= tzc_region_address(words, region, true)) {
            if (selected) { return -1; }
            selected = region;
        }
    }
    return selected;
}
static bool tzc_region_access_allowed(uint32_t *words, unsigned region,
                                      bool secure, bool is_write)
{
    uint32_t attr = words[(0x100 + region * 0x20 + 0x10) / 4];
    uint32_t id_access = words[(0x100 + region * 0x20 + 0x14) / 4];

    if (secure) {
        return !!(attr & (is_write ? 1U << 31 : 1U << 30));
    }
    /* NSAID zero is the architectural default. The TCC803x A53 NSAID
     * assignment is not established; no alternate master ID is guessed. */
    return !!(id_access & (is_write ? 1U << 16 : 1U));
}
typedef struct {
    uint64_t start;
    uint64_t end;
} TZCDRAMSpan;
static void tzc_dram_span_add(TZCDRAMSpan *spans, unsigned *count,
                              uint64_t start, uint64_t end)
{
    g_assert(start < end);
    if (*count && spans[*count - 1].end == start) {
        spans[*count - 1].end = end;
        return;
    }
    /* Eight enabled regions have at most nine fully permitted spans. */
    g_assert(*count < 9);
    spans[*count] = (TZCDRAMSpan) { .start = start, .end = end };
    (*count)++;
}
static void tzc_dram_filter_update(MemoryConfig *s)
{
    uint32_t *words = s->tzc[1];

    for (unsigned index = 0; index < ARRAY_SIZE(s->tzc_dram_filter); index++) {
        MemoryRegion *target = s->tzc_dram_target[index];
        if (!target) {
            continue;
        }
        uint64_t size = memory_region_size(target);
        uint64_t cuts[18] = { 0, size };
        unsigned cut_count = 2;
        TZCDRAMSpan spans[9];
        unsigned span_count = 0;
        bool secure_view = index == 1;

        if (words[2] & 1) {
            for (unsigned region = 1; region < 9; region++) {
                if (!(words[(0x100 + region * 0x20 + 0x10) / 4] & 1)) {
                    continue;
                }
                uint64_t base = tzc_region_address(words, region, false);
                uint64_t top = tzc_region_address(words, region, true);
                if (top < base || base >= size) {
                    continue;
                }
                cuts[cut_count++] = base;
                cuts[cut_count++] = MIN(top + 1, size);
            }
            for (unsigned i = 1; i < cut_count; i++) {
                uint64_t cut = cuts[i];
                unsigned j = i;
                while (j && cuts[j - 1] > cut) {
                    cuts[j] = cuts[j - 1];
                    j--;
                }
                cuts[j] = cut;
            }
            unsigned unique = 0;
            for (unsigned i = 0; i < cut_count; i++) {
                if (!unique || cuts[i] != cuts[unique - 1]) {
                    cuts[unique++] = cuts[i];
                }
            }
            cut_count = unique;
            for (unsigned i = 0; i + 1 < cut_count; i++) {
                uint64_t start = cuts[i], end = cuts[i + 1];
                int region;
                if (start == end) {
                    continue;
                }
                region = tzc_select_region(words, start);
                if (region >= 0 &&
                    tzc_region_access_allowed(words, region, secure_view, false) &&
                    tzc_region_access_allowed(words, region, secure_view, true)) {
                    tzc_dram_span_add(spans, &span_count, start, end);
                }
            }
        }

        bool direct = span_count == 1 && spans[0].start == 0 && spans[0].end == size;
        memory_region_transaction_begin();
        memory_region_set_enabled(&s->tzc_dram_filter[index], !direct);
        for (unsigned slot = 0; slot < ARRAY_SIZE(s->tzc_dram_bypass[index]); slot++) {
            memory_region_set_enabled(&s->tzc_dram_bypass[index][slot], false);
        }
        if (!direct) {
            for (unsigned slot = 0; slot < span_count; slot++) {
                MemoryRegion *bypass = &s->tzc_dram_bypass[index][slot];
                memory_region_set_alias_offset(bypass, spans[slot].start);
                memory_region_set_size(bypass, spans[slot].end - spans[slot].start);
                memory_region_set_address(bypass, s->tzc_dram_base[index] + spans[slot].start);
                memory_region_set_enabled(bypass, true);
            }
        }
        memory_region_transaction_commit();
    }
}
static void tzc_debug_stop(void)
{
    qemu_system_debug_request();
    if (current_cpu) { cpu_exit(current_cpu); }
}
static MemTxResult tzc_fail(MemoryConfig *s, unsigned controller, uint64_t address,
                            bool is_write, MemTxAttrs attrs, bool overlap)
{
    uint32_t *words = s->tzc[controller];
    bool first = !(words[0x10 / 4] & 1);
    if (first) {
        words[0x20 / 4] = address;
        words[0x24 / 4] = address >> 32;
        words[0x28 / 4] = (is_write ? 1U << 24 : 0) |
                          (!attrs.unspecified && !attrs.secure ? 1U << 21 : 0) |
                          (!attrs.user ? 1U << 20 : 0);
        words[0x2c / 4] = 0; /* Default NSAID; no distinct A53 ID is established. */
    } else {
        words[0x10 / 4] |= 1U << 8;
    }
    words[0x10 / 4] |= 1 | (overlap ? 1U << 16 : 0);
    tzc_irq_update(s, controller);
    qemu_log_mask(LOG_GUEST_ERROR,
                  "tcc-tzc400: %s address=0x%08" PRIx64 " %s %s action=%u\n",
                  overlap ? "region-overlap" : "permission-denied", address,
                  !attrs.unspecified && !attrs.secure ? "nonsecure" : "secure",
                  is_write ? "write" : "read", words[1] & 3);
    if (overlap) {
        /* The TRM makes the bus response undefined. Stop rather than assigning
         * a permission or inventing a deterministic hardware response. */
        tzc_debug_stop();
        return MEMTX_DECODE_ERROR;
    }
    if (s->pause_violation && (words[1] & 2)) {
        /* This is deliberately the TZCINT path, not a DECERR-only rejection.
         * Latch and report the violation before secure firmware can handle it. */
        tzc_debug_stop();
    }
    return (words[1] & 1) ? MEMTX_DECODE_ERROR : MEMTX_OK;
}
static MemTxResult tzc_dram_access(MemoryConfig *s, unsigned index, hwaddr off,
                                   uint64_t *value, bool is_write,
                                   unsigned size, MemTxAttrs attrs)
{
    uint32_t *words = s->tzc[1];
    uint64_t address = s->tzc_dram_base[index] + off;
    void *ram;
    if (!(words[2] & 1)) {
        /* A closed gate leaves the AXI transaction outstanding. The memory API
         * has no retryable stalled result, so stop instead of fabricating an
         * abort or allowing the access to bypass the firewall. */
        qemu_log_mask(LOG_GUEST_ERROR,
                      "tcc-tzc400: closed-gate access at 0x%08" PRIx64
                      " gate=0x%08x; hardware would leave the transaction outstanding\n",
                      address, words[2]);
        tzc_debug_stop();
        return MEMTX_DECODE_ERROR;
    }
    /* DMC sees DRAM-local addresses: the captured OP-TEE protects
     * 0x0e000000..0x0fdfffff, exactly the DMC-local form of the CPU's
     * 0x2e000000..0x2fdfffff reservation. This is board-map inference,
     * not a rewrite of the guest's region registers. */
    uint64_t dmc_address = address - 0x20000000;
    int region = tzc_select_region(words, dmc_address);
    if (region < 0) {
        MemTxResult result = tzc_fail(s, 1, dmc_address, is_write, attrs, true);
        if (!is_write) { *value = 0; }
        return result;
    }
    bool allowed = tzc_region_access_allowed(words, region,
                                             attrs.unspecified || attrs.secure,
                                             is_write);
    if (!allowed) {
        MemTxResult result = tzc_fail(s, 1, dmc_address, is_write, attrs, false);
        if (!is_write) { *value = 0; }
        return result;
    }
ram_access:
    ram = memory_region_get_ram_ptr(s->tzc_dram_target[index]);
    if (is_write) {
        uint64_t raw = cpu_to_le64(*value);
        memcpy(ram + off, &raw, size);
        MemoryRegion *dirty_region = s->tzc_dram_target[index];
        hwaddr dirty_offset = off;
        while (dirty_region->alias) {
            dirty_offset += dirty_region->alias_offset;
            dirty_region = dirty_region->alias;
        }
        memory_region_set_dirty(dirty_region, dirty_offset, size);
    } else {
        uint64_t raw = 0;
        memcpy(&raw, ram + off, size);
        *value = le64_to_cpu(raw);
    }
    return MEMTX_OK;
}
static MemTxResult tzc_dram_read(void *opaque, hwaddr off, uint64_t *value,
                                 unsigned size, MemTxAttrs attrs)
{
    TZCOpaque *filter = opaque;
    return tzc_dram_access(filter->parent, filter->index, off, value, false, size, attrs);
}
static MemTxResult tzc_dram_write(void *opaque, hwaddr off, uint64_t value,
                                  unsigned size, MemTxAttrs attrs)
{
    TZCOpaque *filter = opaque;
    return tzc_dram_access(filter->parent, filter->index, off, &value, true, size, attrs);
}
static const MemoryRegionOps tzc_dram_ops = {
    .read_with_attrs = tzc_dram_read, .write_with_attrs = tzc_dram_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 8, .unaligned = true },
    .impl = { .min_access_size = 1, .max_access_size = 8, .unaligned = true },
};
void tcc_memory_config_filter_dram(DeviceState *dev, MemoryRegion *view,
                                     MemoryRegion *target, hwaddr base,
                                     unsigned index)
{
    MemoryConfig *s = MEMORY_CONFIG(dev);
    g_assert(index < ARRAY_SIZE(s->tzc_dram_filter));
    g_assert(!s->tzc_dram_target[index] ||
             (s->tzc_dram_target[index] == target && s->tzc_dram_base[index] == base));
    s->tzc_dram_target[index] = target;
    s->tzc_dram_base[index] = base;
    s->tzc_dram_opaque[index] = (TZCOpaque) { .parent = s, .index = index };
    memory_region_init_io(&s->tzc_dram_filter[index], OBJECT(s), &tzc_dram_ops,
                          &s->tzc_dram_opaque[index], "tcc803x.tzc400-dram-filter",
                          memory_region_size(target));
    memory_region_set_enabled(&s->tzc_dram_filter[index], false);
    memory_region_add_subregion_overlap(view, base, &s->tzc_dram_filter[index], 1);
    for (unsigned slot = 0; slot < ARRAY_SIZE(s->tzc_dram_bypass[index]); slot++) {
        char name[64];
        snprintf(name, sizeof(name), "tcc803x.tzc400-dram-bypass-%u-%u", index, slot);
        memory_region_init_alias(&s->tzc_dram_bypass[index][slot], OBJECT(s),
                                 name, target, 0, 1);
        memory_region_set_unmergeable(&s->tzc_dram_bypass[index][slot], true);
        memory_region_set_enabled(&s->tzc_dram_bypass[index][slot], false);
        memory_region_add_subregion_overlap(view, base,
                                            &s->tzc_dram_bypass[index][slot], 2);
    }
    tzc_dram_filter_update(s);
}
static uint64_t gate_read(void *opaque, hwaddr off, unsigned size)
{
    return ((uint32_t *)opaque)[off / 4];
}
static void gate_write(void *opaque, hwaddr off, uint64_t value, unsigned size)
{
    ((uint32_t *)opaque)[off / 4] = value;
}
static const MemoryRegionOps gate_ops = {
    .read = gate_read, .write = gate_write, .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4, .unaligned = false },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};
static const MemoryRegionOps config_ops = {
    .read_with_attrs = config_read, .write_with_attrs = config_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4, .unaligned = false },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};
static const MemoryRegionOps init_ops = {
    .read = init_read, .write = init_write, .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4, .unaligned = false },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};
static void config_reset(DeviceState *dev)
{
    MemoryConfig *s = MEMORY_CONFIG(dev);
    memset(s->words, 0, sizeof(s->words));
    s->init_done = 0;
    /* Part8 table5.1: ACLKMASK and active-low SWRESETn. */
    s->video_config[0] = s->video_config[1] = 0x3f;
    memset(s->maintenance, 0, sizeof(s->maintenance));
    memset(s->bootstrap, 0, sizeof(s->bootstrap));
    memset(s->tzc, 0, sizeof(s->tzc));
    for (unsigned bank = 0; bank < 3; bank++) {
        s->tzc[bank][0] = 0x1f08; /* One filter, 32 address bits, nine regions. */
        s->tzc[bank][0x108 / 4] = 0xffffffff;
        for (unsigned region = 1; region < 9; region++) {
            s->tzc[bank][(0x100 + region * 0x20 + 8) / 4] = 0xfff;
        }
        qemu_set_irq(s->tzc_irq[bank], 0);
    }
    /* Inferred DMC integration profile: the stock early loader accesses DRAM
     * before programming TZC, and the captured OP-TEE never opens the gate.
     * Reset-open plus permissive region zero is the only active-filter profile
     * consistent with both observations; it is not a measured reset claim. */
    s->tzc[1][2] = 0x10001;
    s->tzc[1][0x110 / 4] = 0xc0000001;
    s->tzc[1][0x114 / 4] = 0xffffffff;
    tzc_dram_filter_update(s);
    memset(s->wrapper, 0, sizeof(s->wrapper));
    for (unsigned i = 0; i < 10; i++) { s->wrapper[i][0] = wrapper_valid[i]; }
    memset(s->secure, 0, sizeof(s->secure));
    s->secure[0] = 0x10;
    s->secure[1] = 0x07ff8001;
    s->secure[2] = 0x00202000;
    memset(s->dmc, 0, sizeof(s->dmc));
    memset(s->mode_register, 0, sizeof(s->mode_register));
    /* LPDDR4 MR8 is read-only identification, not reset-zero storage.
     * Micron LPDDR4/4X table 40: density[5:2]=6, x16/channel[7:6]=0
     * describes a 32 Gbit dual-channel rank (4 GiB). Rank 1 is absent.
     * This is the virtual RAM geometry, not a captured board DRAM ID. */
    s->mode_register[0][8] = s->dram_mr8;
    s->dfi_bootstrapped = false;
    for (unsigned i = 0; i < ARRAY_SIZE(dmc_inventory); i++) {
        s->dmc[dmc_inventory[i].off / 4] = dmc_inventory[i].reset;
    }
    memset(s->phy, 0, sizeof(s->phy));
    for (unsigned bank = 0; bank < 2; bank++) {
        for (unsigned i = 0; i < ARRAY_SIZE(phy_inventory); i++) {
            s->phy[bank][phy_inventory[i].off / 4] = phy_inventory[i].reset;
        }
    }
    s->io_periclk = 0xffffff0f;
    for (unsigned i = 0; i < 6; i++) { s->io_gates[i] = 0xffffffff; }
    s->io_gates[1] = s->io_gates[4] = 0xfffffe1f;
    s->io_storage[0] = s->io_storage[1] = 0xffffffff;
    s->io_hclk3 = s->io_reset3 = 0xffffffff;
    for (unsigned off = 0; off <= 0x14; off += 4) { s->words[off / 4] = 0xffffffff; }
    s->words[0x40 / 4] = 0x01055155;
    s->words[0x60 / 4] = 0x11;
    for (unsigned i = 0; i < 8; i++) {
        s->words[0x70 / 4 + i] = i < 5 ? 0xffff1640 + (unsigned[]){0,1,4,5,6}[i] : 0xffff0000;
    }
    s->words[0x90 / 4] = 0x80808080;
    s->words[0x98 / 4] = 0x555;
    s->words[0x9c / 4] = s->words[0xa0 / 4] = 0xffffffff;
    for (unsigned off = 0xa8; off <= 0xb4; off += 4) { s->words[off / 4] = 1; }
    for (unsigned off = 0xc8; off <= 0xd4; off += 4) { s->words[off / 4] = 0x3f3f3f3f; }
}
static int config_post_load(void *opaque, int version_id)
{
    MemoryConfig *s = MEMORY_CONFIG(opaque);
    for (unsigned bank = 0; bank < 3; bank++) {
        tzc_irq_update(s, bank);
    }
    tzc_dram_filter_update(s);
    return 0;
}
static const VMStateDescription config_vmstate = {
    .name = TYPE_MEMORY_CONFIG, .version_id = 1, .minimum_version_id = 1,
    .post_load = config_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(maintenance, MemoryConfig, 4),
        VMSTATE_UINT32_ARRAY(bootstrap, MemoryConfig, 6),
        VMSTATE_UINT32_ARRAY(video_config, MemoryConfig, 2),
        VMSTATE_UINT32_2DARRAY(tzc, MemoryConfig, 3, 0x220 / 4),
        VMSTATE_UINT32_2DARRAY(wrapper, MemoryConfig, 10, 25),
        VMSTATE_UINT16_2DARRAY(mode_register, MemoryConfig, 2, 256),
        VMSTATE_UINT32_ARRAY(secure, MemoryConfig, 6),
        VMSTATE_BOOL(dfi_bootstrapped, MemoryConfig),
        VMSTATE_UINT32_ARRAY(dmc, MemoryConfig, 0x2000 / 4),
        VMSTATE_UINT32_2DARRAY(phy, MemoryConfig, 2, 0xb58 / 4),
        VMSTATE_UINT32_ARRAY(words, MemoryConfig, 0xd8 / 4),
        VMSTATE_UINT32_ARRAY(io_gates, MemoryConfig, 6),
        VMSTATE_UINT32_ARRAY(io_storage, MemoryConfig, 2),
        VMSTATE_UINT32(io_hclk3, MemoryConfig), VMSTATE_UINT32(io_reset3, MemoryConfig),
        VMSTATE_UINT32(io_periclk, MemoryConfig), VMSTATE_UINT32(init_done, MemoryConfig), VMSTATE_END_OF_LIST()
    },
};
static void config_init(Object *obj)
{
    MemoryConfig *s = MEMORY_CONFIG(obj);
    /* Indices 7 and 8 follow the existing configuration windows. */
    memory_region_init_io(&s->regs, obj, &config_ops, s, TYPE_MEMORY_CONFIG, 0xd8);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->regs);
    memory_region_init_io(&s->init_done_reg, obj, &init_ops, s, "tcc803x.dram-init-done", 4);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->init_done_reg);
    memory_region_init_io(&s->io_periclk_reg, obj, &periclk_ops, s, "tcc803x.io-periclk", 4);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->io_periclk_reg);
    memory_region_init_io(&s->io_gate_regs, obj, &gate_ops, s->io_gates, "tcc803x.io-gates", 0x18);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->io_gate_regs);
    memory_region_init_io(&s->io_storage_regs, obj, &gate_ops, s->io_storage, "tcc803x.io-storage-gates", 8);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->io_storage_regs);
    memory_region_init_io(&s->io_hclk3_reg, obj, &gate_ops, &s->io_hclk3, "tcc803x.io-hclk3", 4);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->io_hclk3_reg);
    memory_region_init_io(&s->io_reset3_reg, obj, &gate_ops, &s->io_reset3, "tcc803x.io-reset3", 4);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->io_reset3_reg);
    for (unsigned bank = 0; bank < 2; bank++) {
        memory_region_init_io(&s->phy_regs[bank], obj, &phy_ops, s->phy[bank],
                              "tcc803x.ddr-phy", 0xb58);
        sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->phy_regs[bank]);
    }
    memory_region_init_io(&s->secure_regs, obj, &gate_ops, s->secure,
                          "tcc803x.memory-secure-config", 0x18);
    /* Keep existing DMC region index 9. */
    memory_region_init_io(&s->dmc_regs, obj, &dmc_ops, s, "tcc803x.dram-controller", 0x2000);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->dmc_regs);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->secure_regs);
    /* TCC803x early-loader configuration words at 10ff/11ff/12ff/1aff.
     * Retain configuration readback only. Access-policy enforcement is not
     * established by this model; zero reset is a virtual-board profile. */
    static const unsigned sizes[] = { 0xc, 0x14, 0x58, 8, 4, 0x24, 0x5c, 8, 0x30, 4 };
    for (unsigned i = 0; i < 10; i++) {
        memory_region_init_io(&s->wrapper_regs[i], obj, &wrapper_ops, s->wrapper[i],
                              "tcc803x.wrapper-configuration", sizes[i]);
        sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->wrapper_regs[i]);
    }
    for (unsigned bank = 0; bank < 3; bank++) {
        s->tzc_config_opaque[bank] = (TZCOpaque) { .parent = s, .index = bank };
        memory_region_init_io(&s->tzc_regs[bank], obj, &tzc_ops,
                              &s->tzc_config_opaque[bank],
                              "tcc803x.tzc400-config", 0x1000);
        sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->tzc_regs[bank]);
        sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->tzc_irq[bank]);
    }
    /* AP/CM4 software bootstrap scratch at the TCC803x secure-config bank.
     * Zero does not synthesize the firmware's optional magic/work request. */
    memory_region_init_io(&s->bootstrap_regs, obj, &gate_ops, s->bootstrap,
                          "tcc803x.cm4-bootstrap-scratch", sizeof(s->bootstrap));
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->bootstrap_regs);
    /* Same-SoC BL1 DRAM-maintenance configuration. Retain writes while
     * leaving the undocumented pause acknowledgment inactive. Firmware's
     * bounded timeout handles this incomplete endpoint, rather than a
     * synthesized ready response. */
    for (unsigned i = 0; i < 4; i++) {
        memory_region_init_io(&s->maintenance_regs[i], obj, &gate_ops,
                              &s->maintenance[i], "tcc803x.ddr-maintenance", 4);
        sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->maintenance_regs[i]);
    }
    memory_region_init_io(&s->video_config_regs, obj, &gate_ops,
                          s->video_config, "tcc803x.video-config", 8);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->video_config_regs);

}
static const Property config_properties[] = {
    DEFINE_PROP_UINT8("dram-mr8", MemoryConfig, dram_mr8, 0),
    DEFINE_PROP_BOOL("pause-violation", MemoryConfig, pause_violation, false),
};
static void config_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    device_class_set_legacy_reset(dc, config_reset);
    dc->vmsd = &config_vmstate;
    device_class_set_props(dc, config_properties);
}
static const TypeInfo config_type = {
    .name = TYPE_MEMORY_CONFIG, .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(MemoryConfig), .instance_init = config_init,
    .class_init = config_class_init,
};
static void config_register(void) { type_register_static(&config_type); }
type_init(config_register)
