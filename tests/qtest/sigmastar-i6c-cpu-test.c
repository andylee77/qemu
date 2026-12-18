/*
 * QTest testcase for the SigmaStar Infinity6C's CPU identification
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

/*
 * A few instructions of the test's own, run under TCG from the start of
 * DRAM, read the core's ID registers and leave them in DRAM: MIDR as
 * r1p0, ID_ISAR5 with CRC32 and without AES, SHA1 and SHA2, the core in
 * AArch32 in Secure SVC out of reset, and CNTFRQ at the 6 MHz the
 * counter runs at.
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "libqtest.h"

#define DRAM            0x20000000
#define OUT             (DRAM + 0x1000)
#define DONE_MAGIC      0xc0de

static const uint32_t probe[] = {
    0xee100f10, /* mrc   p15, 0, r0, c0, c0, 0     MIDR */
    0xee101fb2, /* mrc   p15, 0, r1, c0, c2, 5     ID_ISAR5 */
    0xe10f2000, /* mrs   r2, cpsr */
    0xee113f11, /* mrc   p15, 0, r3, c1, c1, 0     SCR */
    0xee1e5f10, /* mrc   p15, 0, r5, c14, c0, 0    CNTFRQ */
    0xe3014000, /* movw  r4, #0x1000 */
    0xe3424000, /* movt  r4, #0x2000 */
    0xe5840000, /* str   r0, [r4] */
    0xe5841004, /* str   r1, [r4, #4] */
    0xe5842008, /* str   r2, [r4, #8] */
    0xe584300c, /* str   r3, [r4, #12] */
    0xe5845010, /* str   r5, [r4, #16] */
    0xe30c00de, /* movw  r0, #0xc0de */
    0xe5840014, /* str   r0, [r4, #20] */
    0xeafffffe, /* 1: b  1b */
};

static void test_cpu_id(void)
{
    g_autofree char *path = g_strdup_printf("%s/sigmastar-i6c-probe-%d.bin",
                                            g_get_tmp_dir(), getpid());
    uint32_t code[ARRAY_SIZE(probe)];
    QTestState *qts;
    uint32_t midr, isar5, cpsr, scr, cntfrq;
    int i;

    for (i = 0; i < ARRAY_SIZE(probe); i++) {
        code[i] = cpu_to_le32(probe[i]);
    }
    g_assert_true(g_file_set_contents(path, (const char *)code, sizeof(code),
                                      NULL));
    qts = qtest_initf("-machine ssc377d -accel tcg "
                      "-device loader,file=%s,addr=0x%x,force-raw=on "
                      "-device loader,addr=0x%x,cpu-num=0",
                      path, DRAM, DRAM);
    for (i = 0; i < 1000 && qtest_readl(qts, OUT + 20) != DONE_MAGIC; i++) {
        g_usleep(10000);
    }
    g_assert_cmphex(qtest_readl(qts, OUT + 20), ==, DONE_MAGIC);

    midr = qtest_readl(qts, OUT);
    isar5 = qtest_readl(qts, OUT + 4);
    cpsr = qtest_readl(qts, OUT + 8);
    scr = qtest_readl(qts, OUT + 12);
    cntfrq = qtest_readl(qts, OUT + 16);

    /* Cortex-A35 r1p0, matched exactly by the vendor kernel */
    g_assert_cmphex(midr, ==, 0x411fd040);
    /* CRC32 1, SEVL 1; AES, SHA1 and SHA2 0 */
    g_assert_cmphex(isar5 >> 16 & 0xf, ==, 1);
    g_assert_cmphex(isar5 >> 4 & 0xfff, ==, 0);
    g_assert_cmphex(isar5, ==, 0x00010001);
    /* AArch32 SVC, Secure */
    g_assert_cmphex(cpsr & 0x1f, ==, 0x13);
    g_assert_cmphex(scr & 1, ==, 0);
    g_assert_cmpuint(cntfrq, ==, 6000000);

    qtest_quit(qts);
    unlink(path);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);

    if (qtest_has_accel("tcg")) {
        qtest_add_func("sigmastar-i6c/cpu-id", test_cpu_id);
    }
    return g_test_run();
}
