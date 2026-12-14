/*
 * QTest: the mpc5607b machine's SPI EEPROM (eeprom-25xx on DSPI_4 PCS0),
 * driven through the DSPI as the firmware drives it.
 *
 * Copyright (c) 2026 the e200 fork authors.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "libqtest.h"
#include "qobject/qdict.h"

#define DSPI4       0xFFFA0000
#define MCR         (DSPI4 + 0x00)
#define CTAR0       (DSPI4 + 0x0C)
#define PUSHR       (DSPI4 + 0x34)
#define POPR        (DSPI4 + 0x38)

#define MCR_MSTR    0x80000000
#define MCR_PCSIS0  0x00010000
#define MCR_HALT    0x00000001
#define CMD_CONT    0x80000000
#define CMD_PCS0    0x00010000
#define CTAR_8BIT   (7u << 27)

#define EE_SIZE     (32 * 1024)

/* One instruction: chip select held over @n bytes; @in gets the answers */
static void xfer(QTestState *qts, const uint8_t *out, uint8_t *in, int n)
{
    int i;

    for (i = 0; i < n; i++) {
        uint32_t cont = i < n - 1 ? CMD_CONT : 0;

        qtest_writel(qts, PUSHR, cont | CMD_PCS0 | out[i]);
        qtest_clock_step(qts, 30000);
        in[i] = qtest_readl(qts, POPR);
    }
    qtest_clock_step(qts, 30000);
}

static uint8_t rdsr(QTestState *qts)
{
    uint8_t out[2] = { 0x05, 0 }, in[2];

    xfer(qts, out, in, 2);
    return in[1];
}

static void cmd1(QTestState *qts, uint8_t ins)
{
    uint8_t in;

    xfer(qts, &ins, &in, 1);
}

static QTestState *start(const char *drive, bool ro)
{
    g_autofree char *args = drive ?
        g_strdup_printf("-M mpc5607b -drive if=mtd,format=raw,file=%s%s",
                        drive, ro ? ",readonly=on" : "")
        : g_strdup("-M mpc5607b");
    QTestState *qts = qtest_init(args);

    qtest_writel(qts, MCR, MCR_MSTR | MCR_PCSIS0 | MCR_HALT);
    qtest_writel(qts, CTAR0, CTAR_8BIT);
    qtest_writel(qts, MCR, MCR_MSTR | MCR_PCSIS0);
    return qts;
}

static void read_at(QTestState *qts, uint16_t addr, uint8_t *buf, int n)
{
    uint8_t out[3 + 16] = { 0x03, addr >> 8, addr }, in[3 + 16];

    g_assert(n <= 16);
    xfer(qts, out, in, 3 + n);
    memcpy(buf, in + 3, n);
}

static void test_blank_write_read(void)
{
    QTestState *qts = start(NULL, false);
    uint8_t buf[4];
    uint8_t wr[7] = { 0x02, 0x00, 0x3e, 0x11, 0x22, 0x33, 0x44 }, in[7];

    /* Blank, and no write without WEL */
    read_at(qts, 0x003e, buf, 2);
    g_assert_cmphex(buf[0], ==, 0xff);
    xfer(qts, wr, in, 7);
    read_at(qts, 0x003e, buf, 2);
    g_assert_cmphex(buf[0], ==, 0xff);

    /* WREN sets WEL; a write wraps within its 64-byte page, then ends WEL */
    cmd1(qts, 0x06);
    g_assert_cmphex(rdsr(qts), ==, 0x02);
    xfer(qts, wr, in, 7);
    g_assert_cmphex(rdsr(qts), ==, 0x00);
    read_at(qts, 0x003e, buf, 2);
    g_assert_cmphex(buf[0], ==, 0x11);
    g_assert_cmphex(buf[1], ==, 0x22);
    read_at(qts, 0x0000, buf, 2);
    g_assert_cmphex(buf[0], ==, 0x33);
    g_assert_cmphex(buf[1], ==, 0x44);
    read_at(qts, 0x0040, buf, 1);
    g_assert_cmphex(buf[0], ==, 0xff);

    /* WRDI clears WEL; a read runs on past the end of the array */
    cmd1(qts, 0x06);
    cmd1(qts, 0x04);
    g_assert_cmphex(rdsr(qts), ==, 0x00);
    read_at(qts, EE_SIZE - 1, buf, 2);
    g_assert_cmphex(buf[1], ==, 0x33);
    qtest_quit(qts);
}

/* A writable drive keeps what is written; a read-only one only starts it */
static void test_drive(gconstpointer ro)
{
    g_autofree char *path = NULL;
    uint8_t img[EE_SIZE], buf[4], in[5];
    uint8_t wr[5] = { 0x02, 0x10, 0x00, 0xa5, 0x5a };
    int fd = g_file_open_tmp("eeprom-XXXXXX", &path, NULL);
    QTestState *qts;

    memset(img, 0, sizeof(img));
    img[0] = 0xcc;
    img[1] = 0x01;
    g_assert(write(fd, img, sizeof(img)) == sizeof(img));
    close(fd);

    /* The drive's contents, and a write the machine keeps */
    qts = start(path, ro);
    read_at(qts, 0x0000, buf, 2);
    g_assert_cmphex(buf[0], ==, 0xcc);
    g_assert_cmphex(buf[1], ==, 0x01);
    cmd1(qts, 0x06);
    xfer(qts, wr, in, 5);
    read_at(qts, 0x1000, buf, 2);
    g_assert_cmphex(buf[0], ==, 0xa5);
    g_assert_cmphex(buf[1], ==, 0x5a);
    qtest_quit(qts);

    /* Only a writable drive has it on the next start */
    qts = start(path, ro);
    read_at(qts, 0x1000, buf, 2);
    g_assert_cmphex(buf[0], ==, ro ? 0x00 : 0xa5);
    g_assert_cmphex(buf[1], ==, ro ? 0x00 : 0x5a);
    qtest_quit(qts);
    unlink(path);
}

/* "contents": the array as hex, read and written while the machine runs */
static void test_contents(void)
{
    QTestState *qts = start(NULL, false);
    g_autofree char *hex = NULL;
    GString *set = g_string_new(NULL);
    uint8_t buf[2];
    QDict *rsp;
    int i;

    rsp = qtest_qmp(qts, "{ 'execute': 'qom-get', 'arguments': "
                    "{ 'path': '/machine/spi-eeprom', "
                    "'property': 'contents' } }");
    hex = g_strdup(qdict_get_str(rsp, "return"));
    qobject_unref(rsp);
    g_assert_cmpuint(strlen(hex), ==, 2 * EE_SIZE);
    g_assert(g_str_has_prefix(hex, "ffff"));

    for (i = 0; i < EE_SIZE; i++) {
        g_string_append(set, i == 0x123 ? "5a" : "00");
    }
    rsp = qtest_qmp(qts, "{ 'execute': 'qom-set', 'arguments': "
                    "{ 'path': '/machine/spi-eeprom', 'property': 'contents', "
                    "'value': %s } }", set->str);
    g_assert(qdict_haskey(rsp, "return"));
    qobject_unref(rsp);
    read_at(qts, 0x0122, buf, 2);
    g_assert_cmphex(buf[0], ==, 0x00);
    g_assert_cmphex(buf[1], ==, 0x5a);

    /* Not the array's size: refused, the array kept */
    rsp = qtest_qmp(qts, "{ 'execute': 'qom-set', 'arguments': "
                    "{ 'path': '/machine/spi-eeprom', 'property': 'contents', "
                    "'value': 'ff' } }");
    g_assert(qdict_haskey(rsp, "error"));
    qobject_unref(rsp);
    read_at(qts, 0x0123, buf, 1);
    g_assert_cmphex(buf[0], ==, 0x5a);
    g_string_free(set, true);
    qtest_quit(qts);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    qtest_add_func("/mpc5607b-eeprom/blank-write-read", test_blank_write_read);
    qtest_add_data_func("/mpc5607b-eeprom/drive", (void *)false, test_drive);
    qtest_add_data_func("/mpc5607b-eeprom/drive-read-only", (void *)true,
                        test_drive);
    qtest_add_func("/mpc5607b-eeprom/contents", test_contents);
    return g_test_run();
}
