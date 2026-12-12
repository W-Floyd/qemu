/* SPDX-License-Identifier: GPL-2.0-or-later */
/* VIOC register field masks derived from pinned TOPST headers. */
typedef struct VIOCRegisterMap { uint16_t offset; uint32_t mask; } VIOCRegisterMap;
static const VIOCRegisterMap vioc_disp_map[] = {
    {0x000, 0xfdffffdfu}, /* DCTRL */
    {0x004, 0xffffffffu}, /* DBC */
    {0x008, 0x000000ffu}, /* DCLKDIV */
    {0x00c, 0x01ff3fffu}, /* DHTIME1 */
    {0x010, 0x01ff0fffu}, /* DHTIME2 */
    {0x014, 0xfbff3fffu}, /* DVTIME1 */
    {0x018, 0x01ff01ffu}, /* DVTIME2 */
    {0x01c, 0x003f3fffu}, /* DVTIME3 */
    {0x020, 0x01ff01ffu}, /* DVTIME4 */
    {0x024, 0xc07f00ffu}, /* DEFR */
    {0x028, 0x803f3fffu}, /* DVTIME1_3D */
    {0x02c, 0x01ff01ffu}, /* DVTIME2_3D */
    {0x030, 0xffffffffu}, /* DPOS */
    {0x034, 0x803f3fffu}, /* DVTIME3_3D */
    {0x038, 0x01ff01ffu}, /* DVTIME4_3D */
    {0x03c, 0x80ffffffu}, /* DBLK_VAL */
    {0x040, 0xc0000000u}, /* DDITH */
    {0x044, 0x00ff00ffu}, /* DCPY */
    {0x048, 0x00ff00ffu}, /* DCPC */
    {0x04c, 0x1fff1fffu}, /* DDS */
    {0x050, 0xf000ffffu}, /* DSTATUS */
    {0x054, 0x0000003fu}, /* DIM */
    {0x06c, 0x0000003fu}, /* DALIGN */
    {0x070, 0x01ffffffu}, /* DCENH */
    {0x074, 0x000000ffu}, /* DADVI */
    {0x078, 0x77777777u}, /* DDMAT0 */
    {0x07c, 0x77777777u}, /* DDMAT1 */
};
static const VIOCRegisterMap vioc_rdma_map[] = {
    {0x000, 0xff8fff9fu}, /* RDMACTRL */
    {0x004, 0xffffffffu}, /* RDMAPTS */
    {0x008, 0x1fff1fffu}, /* RDMASIZE */
    {0x00c, 0xffffffffu}, /* RDMABASE0 */
    {0x010, 0xffffffffu}, /* RDMACADDR */
    {0x014, 0xffffffffu}, /* RDMABASE1 */
    {0x018, 0xffffffffu}, /* RDMABASE2 */
    {0x01c, 0xffffffffu}, /* RDMAOFFS */
    {0x020, 0xfff70007u}, /* RDMASCALE */
    {0x024, 0x00ff00ffu}, /* RDMAALPHA */
    {0x028, 0xf01f007fu}, /* RDMASTAT */
    {0x02c, 0x0000007fu}, /* RDMAIRQMSK */
    {0x030, 0xffffffffu}, /* RDMASBASE0 */
    {0x034, 0xffffffffu}, /* RDMA_RBASE0 */
    {0x038, 0xffffffffu}, /* RDMA_RBASE1 */
    {0x03c, 0xffffffffu}, /* RDMA_RBASE2 */
};
static const VIOCRegisterMap vioc_wdma_map[] = {
    {0x000, 0xb9cf779fu}, /* WDMACTRL */
    {0x004, 0x80ff0fffu}, /* WDMARATE */
    {0x008, 0x1fff1fffu}, /* WDMASIZE */
    {0x00c, 0xffffffffu}, /* WDMABASE0 */
    {0x010, 0xffffffffu}, /* WDMACADDR */
    {0x014, 0xffffffffu}, /* WDMABASE1 */
    {0x018, 0xffffffffu}, /* WDMABASE2 */
    {0x01c, 0xffffffffu}, /* WDMAOFFS */
    {0x024, 0xffffffffu}, /* WDMABG */
    {0x028, 0x0000ffffu}, /* WDMAPTS */
    {0x02c, 0x77777777u}, /* WDMADMAT0 */
    {0x030, 0x77777777u}, /* WDMADMAT1 */
    {0x038, 0x8000ffffu}, /* WDMAROLL */
    {0x03c, 0xffffffffu}, /* WDMASBASE */
    {0x040, 0xe00001ffu}, /* WDMAIRQSTS */
    {0x044, 0x000001ffu}, /* WDMAIRQMSK */
};
static const VIOCRegisterMap vioc_vin_map[] = {
    {0x000, 0xbf7f7f7fu}, /* VIN_CTRL */
    {0x004, 0x00f13fffu}, /* VIN_MISC */
    {0x008, 0x000f0fffu}, /* VIN_SYNC_M0 */
    {0x00c, 0x00ffffffu}, /* VIN_SYNC_M1 */
    {0x010, 0xffffffffu}, /* VIN_SIZE */
    {0x014, 0xffffffffu}, /* VIN_OFFS */
    {0x018, 0xffff0000u}, /* VIN_OFFS_INTL */
    {0x01c, 0xffffffffu}, /* VIN_CROP_SIZE */
    {0x020, 0xffffffffu}, /* VIN_CROP_OFFS */
    {0x024, 0x00000001u}, /* VIN_MON_CLR */
    {0x028, 0xffffffffu}, /* VIN_MON_HS */
    {0x02c, 0xffffffffu}, /* VIN_MON_DE */
    {0x030, 0xffffffffu}, /* VIN_MON_LCNT */
    {0x034, 0xffffffffu}, /* VIN_MON_VSCNT */
    {0x038, 0xffffffffu}, /* VIN_MON_VSMAX */
    {0x05c, 0x00000003u}, /* VIN_LUT_CTRL */
    {0x060, 0x800f080fu}, /* VIN_INT */
    {0x400, 0xffffffffu}, /* VIN_LUT_C */
};
