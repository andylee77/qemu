/*
 * QTest testcase for the efuse of the Realtek Wi-Fi parts
 *
 * An RTL8189FS on a T41's SDIO bus is read the way a driver does: one byte
 * at a time of the physical efuse through the WLAN register window, then
 * the packets decoded back into the logical map. The built-in map of the
 * 8188F family is checked (its id, USB ids and MAC), and a synthetic map
 * given as efuse-file, whose id and MAC come out as they went in, with a
 * field across two sections and sections above 15.
 *
 * Copyright (C) 2026 Andrew Lee <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "libqtest.h"
#include "qemu/bitops.h"

#define SDHCI           0x13060000

/* the standard host controller's registers */
#define SD_ARG          0x08
#define SD_CMD          0x0e
#define SD_RESP         0x10
#define SD_POWER        0x29
#define SD_CLOCK        0x2c
#define SD_INT          0x30
#define SD_INT_EN       0x34
#define SD_INT_CMD      BIT(0)

/* function 1 at bit 16 is the chip's WLAN register space */
#define WLAN_REG(r)     (0x10000 | (r))
#define REG_EFUSE_CTRL  0x30
#define EFUSE_FLAG      0x80

#define EFUSE_PHYS      512
#define EFUSE_LOGICAL   512

static uint32_t sd_cmd(QTestState *qts, unsigned cmd, uint32_t arg,
                       unsigned flags)
{
    qtest_writel(qts, SDHCI + SD_INT, 0xffffffff);
    qtest_writel(qts, SDHCI + SD_ARG, arg);
    qtest_writew(qts, SDHCI + SD_CMD, cmd << 8 | flags);
    g_assert_cmphex(qtest_readl(qts, SDHCI + SD_INT) & SD_INT_CMD, ==,
                    SD_INT_CMD);
    return qtest_readl(qts, SDHCI + SD_RESP);
}

static uint8_t sd_io_direct(QTestState *qts, bool write, unsigned fn,
                            unsigned addr, uint8_t val)
{
    return sd_cmd(qts, 52, (uint32_t)write << 31 | fn << 28 | addr << 9 | val,
                  0x02) & 0xff;
}

/* Power the bus and take the card up as a driver does */
static void sdio_enumerate(QTestState *qts)
{
    uint32_t r;

    qtest_writeb(qts, SDHCI + SD_POWER, 0x0f);
    qtest_writel(qts, SDHCI + SD_INT_EN, 0xffffffff);
    qtest_writew(qts, SDHCI + SD_CLOCK, 0x0001);
    g_assert_cmphex(qtest_readw(qts, SDHCI + SD_CLOCK) & 0x2, ==, 0x2);
    qtest_writew(qts, SDHCI + SD_CLOCK, 0x0007);
    sd_cmd(qts, 0, 0, 0);
    sd_cmd(qts, 5, 0, 0x02);
    r = sd_cmd(qts, 5, 0x200000, 0x02);
    g_assert_cmphex(r & BIT(31), ==, BIT(31));
    r = sd_cmd(qts, 3, 0, 0x02);
    sd_cmd(qts, 7, r & 0xffff0000, 0x03);
    sd_io_direct(qts, true, 0, 0x02, 0x02);
    g_assert_cmphex(sd_io_direct(qts, false, 0, 0x03, 0), ==, 0x02);
    sd_io_direct(qts, true, 0, 0x04, 0x02);
    sd_io_direct(qts, true, 0, 0x110, 0x00);
    sd_io_direct(qts, true, 0, 0x111, 0x02);
}

/* One byte of the physical efuse: set the address, clear the flag, read */
static uint8_t efuse_read(QTestState *qts, unsigned addr)
{
    sd_io_direct(qts, true, 1, WLAN_REG(REG_EFUSE_CTRL + 1), addr & 0xff);
    sd_io_direct(qts, true, 1, WLAN_REG(REG_EFUSE_CTRL + 2), addr >> 8);
    sd_io_direct(qts, true, 1, WLAN_REG(REG_EFUSE_CTRL + 3), 0);
    g_assert_cmphex(sd_io_direct(qts, false, 1,
                                 WLAN_REG(REG_EFUSE_CTRL + 3), 0) &
                    EFUSE_FLAG, ==, EFUSE_FLAG);
    return sd_io_direct(qts, false, 1, WLAN_REG(REG_EFUSE_CTRL), 0);
}

/*
 * Read the physical efuse and decode its packets as the Realtek HAL does:
 * a header (section in the high nibble, or, with 0x0f in the low five bits
 * of the first byte, the section split over two bytes) and the words not
 * flagged absent in the low nibble
 */
static void efuse_decode(QTestState *qts, uint8_t *map)
{
    uint8_t phys[EFUSE_PHYS];
    unsigned i = 0;

    for (unsigned a = 0; a < EFUSE_PHYS; a++) {
        phys[a] = efuse_read(qts, a);
    }
    memset(map, 0xff, EFUSE_LOGICAL);
    while (i < EFUSE_PHYS && phys[i] != 0xff) {
        unsigned sec, wden;

        if ((phys[i] & 0x1f) == 0x0f) {
            sec = (phys[i] >> 5) | (phys[i + 1] & 0xf0) >> 1;
            wden = phys[i + 1] & 0x0f;
            i += 2;
        } else {
            sec = phys[i] >> 4;
            wden = phys[i] & 0x0f;
            i++;
        }
        for (unsigned w = 0; w < 4; w++) {
            if (!(wden & BIT(w))) {
                g_assert_cmpuint(i + 2, <=, EFUSE_PHYS);
                g_assert_cmpuint(sec * 8 + w * 2 + 2, <=, EFUSE_LOGICAL);
                map[sec * 8 + w * 2] = phys[i++];
                map[sec * 8 + w * 2 + 1] = phys[i++];
            }
        }
    }
}

/* The plain 8188F family module: the id, the USB ids and the MAC */
static void test_builtin(void)
{
    static const uint8_t mac[6] = { 0x52, 0x54, 0x00, 0x12, 0x34, 0x56 };
    uint8_t want[EFUSE_LOGICAL], got[EFUSE_LOGICAL];
    QTestState *qts;

    qts = qtest_init("-machine ingenic-t41 -device "
                     "rtl8189fs,bus=msc0,mac=52:54:00:12:34:56");
    sdio_enumerate(qts);
    efuse_decode(qts, got);
    memset(want, 0xff, sizeof(want));
    want[0] = 0x29;
    want[1] = 0x81;
    memcpy(want + 0xd0, "\xda\x0b\x79\xf1", 4);
    memcpy(want + 0xd7, mac, sizeof(mac));
    g_assert_cmpmem(got, sizeof(got), want, sizeof(want));
    qtest_quit(qts);
}

/* A dump replaces the map: its id and MAC are the ones the driver reads */
static void test_file(void)
{
    uint8_t want[EFUSE_LOGICAL], got[EFUSE_LOGICAL];
    g_autofree char *path = NULL;
    g_autofree char *cmd = NULL;
    QTestState *qts;
    int fd;

    /*
     * 512 bytes: a MAC across sections 26 and 27, a lone word in section
     * 16 and one in the last section, 63
     */
    memset(want, 0xff, sizeof(want));
    want[0x80] = 0xaa;
    want[0x81] = 0xbb;
    want[0] = 0x29;
    want[1] = 0x81;
    memcpy(want + 0x100, "TP", 2);
    memcpy(want + 0xd7, "\x58\xd8\x12\xfc\x71\xcd", 6);
    memcpy(want + 0x1fe, "\x12\x34", 2);
    fd = g_file_open_tmp("rtl-efuse-XXXXXX", &path, NULL);
    g_assert_cmpint(fd, >=, 0);
    g_assert_true(g_file_set_contents(path, (char *)want, 0x200, NULL));
    close(fd);

    cmd = g_strdup_printf("-machine ingenic-t41 -device "
                          "rtl8189fs,bus=msc0,mac=52:54:00:12:34:56,"
                          "efuse-file=%s", path);
    qts = qtest_init(cmd);
    sdio_enumerate(qts);
    efuse_decode(qts, got);
    g_assert_cmpmem(got, sizeof(got), want, sizeof(want));
    qtest_quit(qts);
    unlink(path);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    if (qtest_has_machine("ingenic-t41") && qtest_has_device("rtl8189fs")) {
        qtest_add_func("rtl-efuse/builtin", test_builtin);
        qtest_add_func("rtl-efuse/file", test_file);
    }
    return g_test_run();
}
