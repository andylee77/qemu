/*
 * QTest testcase for the SigmaStar Infinity6C's IPU engine aperture
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

/*
 * The IPU (DLA) engine aperture reads as zero and ignores writes, so the
 * OEM HAL's read-modify-write of the core control register during
 * power-on completes. The test checks the first and last words of the
 * aperture and the core 0 registers the HAL uses: CoreCtrl at 0x19360000
 * (power, timer, SR-write enable) and the job and done registers at
 * 0x19000000 (the done status at +0x6C). A write is accepted and a read
 * gives zero, so the done bit the HAL reads is never set.
 */

#include "qemu/osdep.h"
#include "libqtest.h"

#define IPU_BASE        0x19000000
#define IPU_SIZE        0x00390000

static void test_ipu_aperture(void)
{
    QTestState *qts = qtest_init("-machine ssc378de -accel tcg");
    /* CoreCtrl +0x08 (0x19360008): Hal_Ipu_PowerOn's RMW target */
    qtest_writel(qts, IPU_BASE + 0x360008, 0xffffffff);
    g_assert_cmphex(qtest_readl(qts, IPU_BASE + 0x360008), ==, 0);
    /* the job registers' block (0x19000000): the done status +0x6C */
    g_assert_cmphex(qtest_readl(qts, IPU_BASE + 0x00000), ==, 0);
    g_assert_cmphex(qtest_readl(qts, IPU_BASE + 0x0006c), ==, 0);
    /* the aperture's first and last words */
    qtest_writel(qts, IPU_BASE, 0x12345678);
    g_assert_cmphex(qtest_readl(qts, IPU_BASE), ==, 0);
    qtest_writel(qts, IPU_BASE + IPU_SIZE - 4, 0x9abcdef0);
    g_assert_cmphex(qtest_readl(qts, IPU_BASE + IPU_SIZE - 4), ==, 0);
    qtest_quit(qts);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    qtest_add_func("/sigmastar-i6c/ipu/aperture", test_ipu_aperture);
    return g_test_run();
}
