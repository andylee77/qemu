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
 * aperture and the core sub-block offsets the HAL uses (CoreCtrl at
 * +0x360000, the done status at +0x000000): a write is accepted and a
 * read gives zero, so the done bit the HAL polls is never set.
 */

#include "qemu/osdep.h"
#include "libqtest.h"

#define IPU_BASE        0x19000000
#define IPU_SIZE        0x00390000

static void test_ipu_aperture(void)
{
    QTestState *qts = qtest_init("-machine ssc378de -accel tcg");
    /* CoreCtrl (+0x360000): the HAL's RMW target in Hal_Ipu_PowerOn */
    qtest_writel(qts, IPU_BASE + 0x360000, 0xffffffff);
    g_assert_cmphex(qtest_readl(qts, IPU_BASE + 0x360000), ==, 0);
    /* core-0 IPU-done / IRQ status (+0): must read 0 so no interrupt */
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
