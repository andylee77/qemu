/*
 * QTest testcase for the GC4023's line rate on a T41: the PLL registers
 * 0x061d and 0x061e its driver's table writes tell the table, and with the
 * frame length (0x0340) the frame rate the sensor streams at. Thingino's 30
 * fps table (0x22, 0x78) runs 45000 lines a second whatever the frame
 * length, the unpatched mode 0's (0x21, 0x50) 37500, mode 1's (0x21, 0x6c)
 * 50625, the 20 fps one's (0x21, 0x60) 45000. Other parts' GC4023 keep
 * 45000 whatever the PLL registers (a T20's, here).
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include <math.h>
#include "libqtest.h"
#include "qobject/qdict.h"

#define ISP             0x13300000
#define CPM_CLKGR0      0x10000020
#define CPM_CIMCDR      0x10000090
#define I2C0            0x10050000
#define SECONDS         4

static void write_reg(QTestState *qts, uint16_t reg, uint8_t val)
{
    qtest_writel(qts, I2C0 + 0x10, reg >> 8);
    qtest_writel(qts, I2C0 + 0x10, reg & 0xff);
    qtest_writel(qts, I2C0 + 0x10, 0x200 | val);
}

/* Frames the sensor sends in SECONDS, its table and frame length written */
static uint64_t frames(const char *machine, uint8_t pll1, uint8_t pll2,
                       uint16_t vts)
{
    QTestState *qts = qtest_initf("-machine %s -device image-sensor,"
                                  "mclk-gate=off,id=sens,model=gc4023,"
                                  "bus=i2c0,motion=off", machine);
    QDict *rsp;
    uint64_t n;

    qtest_writel(qts, CPM_CLKGR0, 0);
    qtest_writel(qts, CPM_CIMCDR, 0);
    if (!strcmp(machine, "ingenic-t20")) {
        qtest_writel(qts, ISP + 0x80000 + 0x10, 64);
        qtest_writel(qts, ISP + 0x80000 + 0x14, 64);
        qtest_writel(qts, ISP + 0x80000 + 0xb00, 13 | 1 << 9);
        qtest_writel(qts, ISP + 0x80000 + 0xb04, 64 << 16 | 64);
        qtest_writel(qts, ISP + 0x80000 + 0xb08, 0x400000);
        qtest_writel(qts, ISP + 0x80000 + 0xb20, 64);
        qtest_writel(qts, ISP + 0x80000 + 0xb24, 2);
    } else {
        qtest_writel(qts, ISP + 0x4, 128 << 16 | 64);
    }
    qtest_writel(qts, I2C0 + 0x6c, 0);
    qtest_writel(qts, I2C0 + 0x04, 0x29);
    qtest_writel(qts, I2C0 + 0x6c, 1);
    write_reg(qts, 0x061d, pll1);
    write_reg(qts, 0x061e, pll2);
    write_reg(qts, 0x0342, 0x04);
    write_reg(qts, 0x0343, 0xb0);
    write_reg(qts, 0x0340, vts >> 8);
    write_reg(qts, 0x0341, vts & 0xff);
    /* VIC start */
    qtest_writel(qts, ISP + (strcmp(machine, "ingenic-t20") ? 0x80000 : 0),
                 1);
    qtest_clock_step(qts, 100000000);
    rsp = qtest_qmp(qts, "{'execute': 'qom-get', 'arguments': {"
                    "'path': '/machine/peripheral/sens', "
                    "'property': 'frames'}}");
    n = qdict_get_int(rsp, "return");
    qobject_unref(rsp);
    qtest_clock_step(qts, SECONDS * 1000000000ll);
    rsp = qtest_qmp(qts, "{'execute': 'qom-get', 'arguments': {"
                    "'path': '/machine/peripheral/sens', "
                    "'property': 'frames'}}");
    n = qdict_get_int(rsp, "return") - n;
    qobject_unref(rsp);
    qtest_quit(qts);
    return n;
}

static void check(const char *machine, uint8_t pll1, uint8_t pll2,
                  uint16_t vts, unsigned rate)
{
    double want = (double)rate / vts * SECONDS;
    uint64_t got = frames(machine, pll1, pll2, vts);

    g_test_message("%s %02x %02x vts %u: %" PRIu64 " frames, want %.0f",
                   machine, pll1, pll2, vts, got, want);
    g_assert_cmpfloat(fabs(got - want), <=, 1.5);
}

static void test_t41(void)
{
    /* thingino's 30 fps table: the rate stays over the frame length */
    check("ingenic-t41", 0x22, 0x78, 1500, 45000);
    check("ingenic-t41", 0x22, 0x78, 1800, 45000);
    check("ingenic-t41", 0x22, 0x78, 3000, 45000);
    /* the driver's own, unpatched */
    check("ingenic-t41", 0x21, 0x50, 1875, 37500);
    check("ingenic-t41", 0x21, 0x6c, 2025, 50625);
    check("ingenic-t41", 0x21, 0x60, 2250, 45000);
    check("ingenic-t41", 0x21, 0x60, 3000, 45000);
}

static void test_other_parts(void)
{
    check("ingenic-t20", 0x22, 0x78, 1500, 45000);
    check("ingenic-t20", 0x21, 0x50, 1500, 45000);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    if (qtest_has_machine("ingenic-t41")) {
        qtest_add_func("sensor-line/gc4023-t41", test_t41);
        qtest_add_func("sensor-line/gc4023-other-parts", test_other_parts);
    }
    return g_test_run();
}
