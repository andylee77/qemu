/*
 * QTest testcase for UIER writes from both cores of the Ingenic T40/T41
 *
 * The vendor 4.4 ingenic_uart driver keeps UIER in a shadow and takes no
 * lock in its interrupt handler. CPU0 runs the handler's stop_tx and CPU1,
 * which waits to see the shadow change, a writer's start_tx:
 *
 *     CPU0: shadow = 0x15; UIER = 0x15
 *     CPU1:                              shadow = 0x17; UIER = 0x17
 *
 * CPU1's write starts after CPU0's two adjacent stores, so UIER must end
 * at 0x17: at 0x15 the driver's console transmits no more. A T41NQ ends at
 * the older value in 2 of 1.2 million rounds (from userspace, interrupts
 * on). The host can always delay a vCPU thread between the stores, and how
 * often it does is the host's: from a few rounds to a third of them, with
 * the same binary. So order/ prints its count and has no limit. What must
 * not happen is TCG leaving the block to redo the UIER store, which delays
 * it by microseconds each time: no-recompile/ fails on that.
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "libqtest.h"

#define PROG_LOAD       0x80010000
#define MB_PA           0x00400000
#define MB_ROUNDS       0x10
#define MB_BAD          0x14
#define MB_DONE         0x18
#define MB_START        0x1c

#define ROUNDS          20000
#define LOGGED_ROUNDS   100

/* where each core stores to UIER right after the shadow */
#define CPU0_IER        (PROG_LOAD + 0x5c)
#define CPU1_IER        (PROG_LOAD + 0xd4)

static const uint32_t program[] = {
    /* CPU0 */
    0x3c108040,         /* 00: lui s0, 0x8040 */
    0x3c11b003,         /* 04: lui s1, 0xb003 */
    0x00009025,         /* 08: or s2, zero, zero */
    0x8e08001c,         /* 0c: lw t0, 28(s0) */
    0x1100fffe,         /* 10: beq t0, zero, c */
    0x8e140010,         /* 14: lw s4, 16(s0) */
    0x3c088001,         /* 18: lui t0, 0x8001 */
    0x3508009c,         /* 1c: ori t0, t0, 0x9c */
    0x3c09b220,         /* 20: lui t1, 0xb220 */
    0xad280f00,         /* 24: sw t0, 3840(t1) */
    0xad200040,         /* 28: sw zero, 64(t1) */
    0x24080017,         /* 2c: addiu t0, zero, 23 */
    0xa2080000,         /* 30: sb t0, 0(s0) */
    0xae281004,         /* 34: sw t0, 4100(s1) */
    0x8e201004,         /* 38: lw zero, 4100(s1) */
    0x26520001,         /* 3c: addiu s2, s2, 1 */
    0xae120004,         /* 40: sw s2, 4(s0) */
    0x8e080008,         /* 44: lw t0, 8(s0) */
    0x1512fffe,         /* 48: bne t0, s2, 44 */
    0x00000000,         /* 4c: nop */
    0x92080000,         /* 50: lbu t0, 0(s0) */
    0x310800fd,         /* 54: andi t0, t0, 0xfd */
    0xa2080000,         /* 58: sb t0, 0(s0) */
    0xae281004,         /* 5c: sw t0, 4100(s1) */
    0x8e08000c,         /* 60: lw t0, 12(s0) */
    0x1512fffe,         /* 64: bne t0, s2, 60 */
    0x00000000,         /* 68: nop */
    0x8e281004,         /* 6c: lw t0, 4100(s1) */
    0x92090000,         /* 70: lbu t1, 0(s0) */
    0x11090004,         /* 74: beq t0, t1, 88 */
    0x00000000,         /* 78: nop */
    0x8e080014,         /* 7c: lw t0, 20(s0) */
    0x25080001,         /* 80: addiu t0, t0, 1 */
    0xae080014,         /* 84: sw t0, 20(s0) */
    0x1654ffe8,         /* 88: bne s2, s4, 2c */
    0x00000000,         /* 8c: nop */
    0xae120018,         /* 90: sw s2, 24(s0) */
    0x1000ffff,         /* 94: beq zero, zero, 94 */
    0x00000000,         /* 98: nop */
    /* CPU1 */
    0x3c108040,         /* 9c: lui s0, 0x8040 */
    0x3c11b003,         /* a0: lui s1, 0xb003 */
    0x00009025,         /* a4: or s2, zero, zero */
    0x26520001,         /* a8: addiu s2, s2, 1 */
    0x8e080004,         /* ac: lw t0, 4(s0) */
    0x1512fffe,         /* b0: bne t0, s2, ac */
    0x00000000,         /* b4: nop */
    0xae120008,         /* b8: sw s2, 8(s0) */
    0x92080000,         /* bc: lbu t0, 0(s0) */
    0x31090002,         /* c0: andi t1, t0, 0x2 */
    0x1520fffd,         /* c4: bne t1, zero, bc */
    0x00000000,         /* c8: nop */
    0x35080002,         /* cc: ori t0, t0, 0x2 */
    0xa2080000,         /* d0: sb t0, 0(s0) */
    0xae281004,         /* d4: sw t0, 4100(s1) */
    0xae12000c,         /* d8: sw s2, 12(s0) */
    0x1000fff2,         /* dc: beq zero, zero, a8 */
    0x00000000,         /* e0: nop */
};

static char *image(void)
{
    uint8_t img[64 + sizeof(program)] = { 0 };
    char *path;
    int fd = g_file_open_tmp("ingenic-uart-smp-XXXXXX", &path, NULL);

    stl_be_p(img, 0x27051956);
    stl_be_p(img + 12, sizeof(program));
    stl_be_p(img + 16, PROG_LOAD);
    stl_be_p(img + 20, PROG_LOAD);
    img[28] = 5;                        /* Linux */
    img[29] = 5;                        /* MIPS */
    img[30] = 2;                        /* kernel */
    for (unsigned i = 0; i < ARRAY_SIZE(program); i++) {
        stl_le_p(img + 64 + 4 * i, program[i]);
    }
    g_assert(write(fd, img, sizeof(img)) == sizeof(img));
    close(fd);
    return path;
}

static uint32_t run(const char *machine, const char *img, const char *log,
                    uint32_t rounds)
{
    g_autofree char *d = log ? g_strdup_printf("-d exec -D %s -dfilter "
                                               "0x%x+4,0x%x+4", log, CPU0_IER,
                                               CPU1_IER) : g_strdup("");
    QTestState *qts = qtest_initf("-machine %s -smp 2 -m 128 -kernel %s "
                                  "-accel tcg %s", machine, img, d);
    uint32_t bad;

    qtest_writel(qts, MB_PA + MB_ROUNDS, rounds);
    qtest_writel(qts, MB_PA + MB_START, 1);
    for (int t = 0; t < 6000 &&
         qtest_readl(qts, MB_PA + MB_DONE) != rounds; t++) {
        g_usleep(10 * 1000);
    }
    g_assert_cmpuint(qtest_readl(qts, MB_PA + MB_DONE), ==, rounds);
    bad = qtest_readl(qts, MB_PA + MB_BAD);
    qtest_quit(qts);
    return bad;
}

static void test_ier_order(const void *machine)
{
    g_autofree char *img = image();
    uint32_t bad = run(machine, img, NULL, ROUNDS);

    g_test_message("%u of %u rounds left UIER at the older write", bad,
                   ROUNDS);
    unlink(img);
}

static void test_ier_no_recompile(const void *machine)
{
    g_autofree char *img = image();
    g_autofree char *log = NULL;
    g_autofree char *text = NULL;
    int fd = g_file_open_tmp("ingenic-uart-smp-XXXXXX", &log, NULL);

    close(fd);
    run(machine, img, log, LOGGED_ROUNDS);
    g_assert_true(g_file_get_contents(log, &text, NULL, NULL));
    g_assert_null(strstr(text, "cpu_io_recompile"));
    unlink(log);
    unlink(img);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    qtest_add_data_func("ingenic-uart-smp/order/t40", "ingenic-t40",
                        test_ier_order);
    qtest_add_data_func("ingenic-uart-smp/order/t41", "ingenic-t41",
                        test_ier_order);
    qtest_add_data_func("ingenic-uart-smp/no-recompile/t40", "ingenic-t40",
                        test_ier_no_recompile);
    qtest_add_data_func("ingenic-uart-smp/no-recompile/t41", "ingenic-t41",
                        test_ier_no_recompile);
    return g_test_run();
}
