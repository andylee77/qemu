/*
 * QTest testcase for the SigmaStar Infinity6C's undecoded address ranges
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

/*
 * A few instructions of the test's own, run under TCG from the start of
 * DRAM with the MMU off, write all ones to an address in each range past
 * the RIU window up to DRAM and above the IMI, read it back and leave
 * what they read in DRAM. Every access must complete without an abort
 * and every read give zero. An abort takes the test's own vector, which
 * leaves a fault mark and the DFAR instead.
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "libqtest.h"
#include "qobject/qdict.h"

#define DRAM            0x20000000
#define OUT             (DRAM + 0x1000)
#define DONE            (OUT + 20)
#define DFAR            (OUT + 24)
#define DONE_MAGIC      0xc0de
#define FAULT_MAGIC     0x0bad
#define IMI_LAST        (0xA0000000 + 0x3C000 - 4)
#define RIU_LAST        (0x1F000000 + 0x400000 - 4)

/* the addresses the probe writes and reads, in its order */
static const uint32_t addrs[] = {
    0xC0012E64, /* above the IMI: a vendor kernel's store, MMU off */
    0xFFFFFFFC, /* the top of the map */
    0xA003C000, /* the first word above the IMI */
    0x1F400000, /* the first word past the RIU window */
    0x1FFFFFFC, /* the word below DRAM: a vendor kernel's load */
};

static const uint32_t probe[] = {
    0xea000006, /* b     start */
    0xea000028, /* b     fault                     undefined */
    0xea000027, /* b     fault                     SVC */
    0xea000026, /* b     fault                     prefetch abort */
    0xea000025, /* b     fault                     data abort */
    0xea000024, /* b     fault */
    0xea000023, /* b     fault                     IRQ */
    0xea000022, /* b     fault                     FIQ */
    /* start: */
    0xe3014000, /* movw  r4, #0x1000 */
    0xe3424000, /* movt  r4, #0x2000 */
    0xe3000000, /* movw  r0, #0 */
    0xe3420000, /* movt  r0, #0x2000 */
    0xee0c0f10, /* mcr   p15, 0, r0, c12, c0, 0    VBAR = DRAM */
    0xf57ff06f, /* isb */
    0xe3e01000, /* mvn   r1, #0 */
    0xe3025e64, /* movw  r5, #0x2e64 */
    0xe34c5001, /* movt  r5, #0xc001 */
    0xe5851000, /* str   r1, [r5] */
    0xe5956000, /* ldr   r6, [r5] */
    0xe5846000, /* str   r6, [r4] */
    0xe30f5ffc, /* movw  r5, #0xfffc */
    0xe34f5fff, /* movt  r5, #0xffff */
    0xe5851000, /* str   r1, [r5] */
    0xe5956000, /* ldr   r6, [r5] */
    0xe5846004, /* str   r6, [r4, #4] */
    0xe30c5000, /* movw  r5, #0xc000 */
    0xe34a5003, /* movt  r5, #0xa003 */
    0xe5851000, /* str   r1, [r5] */
    0xe5956000, /* ldr   r6, [r5] */
    0xe5846008, /* str   r6, [r4, #8] */
    0xe3005000, /* movw  r5, #0 */
    0xe3415f40, /* movt  r5, #0x1f40 */
    0xe5851000, /* str   r1, [r5] */
    0xe5956000, /* ldr   r6, [r5] */
    0xe584600c, /* str   r6, [r4, #12] */
    0xe30f5ffc, /* movw  r5, #0xfffc */
    0xe3415fff, /* movt  r5, #0x1fff */
    0xe5851000, /* str   r1, [r5] */
    0xe5956000, /* ldr   r6, [r5] */
    0xe5846010, /* str   r6, [r4, #16] */
    0xe30c00de, /* movw  r0, #0xc0de */
    0xe5840014, /* str   r0, [r4, #20] */
    0xeafffffe, /* 1: b  1b */
    /* fault: */
    0xee161f10, /* mrc   p15, 0, r1, c6, c0, 0     DFAR */
    0xe5841018, /* str   r1, [r4, #24] */
    0xe3000bad, /* movw  r0, #0xbad */
    0xe5840014, /* str   r0, [r4, #20] */
    0xeafffffe, /* 2: b  2b */
};

static void test_gaps(void)
{
    g_autofree char *path = g_strdup_printf("%s/sigmastar-i6c-gap-%d.bin",
                                            g_get_tmp_dir(), getpid());
    uint32_t code[ARRAY_SIZE(probe)];
    QTestState *qts;
    uint32_t done;
    int i;

    for (i = 0; i < ARRAY_SIZE(probe); i++) {
        code[i] = cpu_to_le32(probe[i]);
    }
    g_assert_true(g_file_set_contents(path, (const char *)code, sizeof(code),
                                      NULL));
    qts = qtest_initf("-machine ssc377d -accel tcg -S "
                      "-device loader,file=%s,addr=0x%x,force-raw=on "
                      "-device loader,addr=0x%x,cpu-num=0",
                      path, DRAM, DRAM);
    /* the result words start non-zero, so a read of zero is the probe's */
    for (i = 0; i < ARRAY_SIZE(addrs); i++) {
        qtest_writel(qts, OUT + 4 * i, 0x55555555);
    }
    qobject_unref(qtest_qmp(qts, "{ 'execute': 'cont' }"));
    for (i = 0; i < 1000; i++) {
        done = qtest_readl(qts, DONE);
        if (done == DONE_MAGIC || done == FAULT_MAGIC) {
            break;
        }
        g_usleep(10000);
    }
    if (done == FAULT_MAGIC) {
        g_test_message("abort at 0x%x", qtest_readl(qts, DFAR));
    }
    g_assert_cmphex(done, ==, DONE_MAGIC);
    for (i = 0; i < ARRAY_SIZE(addrs); i++) {
        g_test_message("0x%08x reads 0x%x", addrs[i],
                       qtest_readl(qts, OUT + 4 * i));
        g_assert_cmphex(qtest_readl(qts, OUT + 4 * i), ==, 0);
    }

    /* the ranges stop where the RIU and the IMI end: both still store */
    qtest_writel(qts, IMI_LAST, 0x12345678);
    g_assert_cmphex(qtest_readl(qts, IMI_LAST), ==, 0x12345678);
    g_assert_cmphex(qtest_readl(qts, IMI_LAST + 4), ==, 0);
    qtest_writel(qts, RIU_LAST, 0x1234);
    g_assert_cmphex(qtest_readl(qts, RIU_LAST), ==, 0x1234);

    qtest_quit(qts);
    unlink(path);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    qtest_add_func("/sigmastar-i6c/gap/no-abort", test_gaps);
    return g_test_run();
}
