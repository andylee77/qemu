/*
 * QTest testcase for how a SigmaStar Infinity6C machine is set up
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

/*
 * The DRAM sizes the machine takes and refuses.
 */

#include "qemu/osdep.h"
#include "libqtest.h"
#include "sigmastar-i6c-refused.h"

#define DRAM                0x20000000
#define DRAM_REPEAT_END     0x50000000
#define MIB                 (1024 * 1024)

/* The DRAM repeats at its own size, to the end of the decode */
static void test_dram_size(void)
{
    static const uint32_t good[] = { 1, 4, 64, 256 };
    static const char * const bad[] = {
        "512K", "3M", "192M", "512M", "1G", "2G",
    };

    for (int i = 0; i < ARRAY_SIZE(good); i++) {
        uint32_t size = good[i] * MIB;
        QTestState *qts = qtest_initf("-machine ssc377d -m %uM", good[i]);

        qtest_writel(qts, DRAM + 0x100, 0x11223344);
        qtest_writel(qts, DRAM + size - 4, 0x55667788);
        g_assert_cmphex(qtest_readl(qts, DRAM + size + 0x100), ==,
                        0x11223344);
        g_assert_cmphex(qtest_readl(qts, DRAM + 2 * size - 4), ==,
                        0x55667788);
        g_assert_cmphex(qtest_readl(qts, DRAM_REPEAT_END - 4), ==,
                        0x55667788);
        qtest_writel(qts, DRAM_REPEAT_END - size + 0x100, 0x99aabbcc);
        g_assert_cmphex(qtest_readl(qts, DRAM + 0x100), ==, 0x99aabbcc);
        qtest_quit(qts);
    }
    for (int i = 0; i < ARRAY_SIZE(bad); i++) {
        g_autofree char *args = g_strdup_printf("-machine ssc377d -m %s",
                                                bad[i]);

        i6c_refused(args, "a power of two from 1 to 256 MiB");
    }
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);

    qtest_add_func("sigmastar-i6c/boot/dram-size", test_dram_size);

    return g_test_run();
}
