/*
 * QTest testcase for COP2 (MXU3) on the second core of the Ingenic T40 and
 * T41
 *
 * The T40's CPU1 has no COP2: Config1 reads 0xbe67339b against CPU0's
 * 0xbe6733db (C2 clear), and an MXU3 instruction raises Coprocessor
 * Unusable (CE=2) even with Status.CU2 set. CPU0 takes Coprocessor Unusable
 * with CE=2 when CU2 is clear and runs the instruction when it is set. On
 * a T41 both cores behave as CPU0 does. Measured on a T40XP and a T41NQ.
 *
 * CPU0 probes itself, releases CPU1 through the CCU and CPU1 runs the same
 * probe; each stores Config1 and the Cause of the MXU3 instruction with
 * Status.CU2 set and clear.
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "libqtest.h"

#define PROG_LOAD       0x80010000
#define HANDLER         0x80000180
#define MB_VA           0x80400000
#define MB_PA           0x00400000

/* mailbox words: Config1, Cause with CU2 set, Cause with CU2 clear, done */
#define MB_CPU(n)       (16 * (n))
#define MB_C1           0
#define MB_SET          4
#define MB_CLR          8
#define MB_DONE         12
#define MB_CAUSE        0x80    /* where the exception handler leaves Cause */
#define MB_DATA         0x100   /* the MXU3 load's address */
#define DONE_MAGIC      0x600d

#define CCU_PA          0xb2200000
#define CCU_CSRR        0x040
#define CCU_RER         0xf00

#define CFG1_CPU0       0xbe6733dbu
#define CFG1_NO_C2      0xbe67339bu

enum { ZERO = 0, T0 = 8, T1 = 9, T2, T3, S0 = 16, K0 = 26 };

static uint32_t lui(int rt, uint16_t imm)
{
    return 0x3c000000 | rt << 16 | imm;
}

static uint32_t ori(int rt, int rs, uint16_t imm)
{
    return 0x34000000 | rs << 21 | rt << 16 | imm;
}

static uint32_t sw(int rt, int base, uint16_t off)
{
    return 0xac000000 | base << 21 | rt << 16 | off;
}

static uint32_t lw(int rt, int base, uint16_t off)
{
    return 0x8c000000 | base << 21 | rt << 16 | off;
}

static uint32_t beq(int rs, int rt, int16_t off)
{
    return 0x10000000 | rs << 21 | rt << 16 | (uint16_t)off;
}

static uint32_t mfc0(int rt, int rd, int sel)
{
    return 0x40000000 | rt << 16 | rd << 11 | sel;
}

static uint32_t mtc0(int rt, int rd)
{
    return 0x40800000 | rt << 16 | rd << 11;
}

static uint32_t addiu(int rt, int rs, uint16_t imm)
{
    return 0x24000000 | rs << 21 | rt << 16 | imm;
}

#define EHB             0x000000c0
#define ERET            0x42000018
/* an MXU3 256-bit load from the address in $8 */
#define MXU3_LAO        0x71001811

static unsigned emit_probe(uint32_t *code, unsigned k, int cpu)
{
    const uint32_t handler[] = {
        mfc0(K0, 13, 0),
        sw(K0, S0, MB_CAUSE),
        mfc0(K0, 14, 0),
        addiu(K0, K0, 4),
        mtc0(K0, 14),
        EHB,
        ERET,
    };
    unsigned i, pass;

#define I(x) (code[k++] = (x))
#define LI(r, v) do {                           \
        I(lui(r, (v) >> 16));                   \
        I(ori(r, r, (v) & 0xffff));             \
    } while (0)
    if (cpu == 0) {
        /* Status: CU0, CU1 and CU2, the exceptions vector to 0x80000180 */
        I(lui(T1, 0x7000));
        I(mtc0(T1, 12));
        I(EHB);
        LI(T2, HANDLER);
        for (i = 0; i < ARRAY_SIZE(handler); i++) {
            LI(T3, handler[i]);
            I(sw(T3, T2, 4 * i));
        }
    } else {
        I(lui(T1, 0x7000));
        I(mtc0(T1, 12));
        I(EHB);
    }
    LI(S0, MB_VA + MB_CPU(cpu));
    I(mfc0(T1, 16, 1));
    I(sw(T1, S0, MB_C1));
    for (pass = 0; pass < 2; pass++) {
        /* CU2 set first, then clear */
        I(lui(T1, pass ? 0x3000 : 0x7000));
        I(mtc0(T1, 12));
        I(EHB);
        I(sw(ZERO, S0, MB_CAUSE));
        LI(T0, MB_VA + MB_DATA);
        I(MXU3_LAO);
        I(lw(T2, S0, MB_CAUSE));
        I(sw(T2, S0, pass ? MB_CLR : MB_SET));
    }
#undef LI
#undef I
    return k;
}

static char *image(void)
{
    size_t size = 1024;
    g_autofree uint8_t *img = g_malloc0(64 + size);
    uint32_t code[256];
    unsigned k = 0, cpu1, i;
    char *path;
    int fd = g_file_open_tmp("ingenic-t40-cpu1-XXXXXX", &path, NULL);

#define I(x) (code[k++] = (x))
#define LI(r, v) do {                           \
        I(lui(r, (v) >> 16));                   \
        I(ori(r, r, (v) & 0xffff));             \
    } while (0)
    k = emit_probe(code, k, 0);
    /* release CPU1 at its entry, patched below */
    LI(T1, PROG_LOAD);
    LI(T2, CCU_PA + CCU_RER);
    I(sw(T1, T2, 0));
    LI(T2, CCU_PA + CCU_CSRR);
    I(sw(ZERO, T2, 0));
    LI(T1, DONE_MAGIC);
    LI(T2, MB_VA + MB_CPU(0));
    I(sw(T1, T2, MB_DONE));
    I(beq(ZERO, ZERO, -1));
    I(0);
    cpu1 = k;
    k = emit_probe(code, k, 1);
    LI(T1, DONE_MAGIC);
    LI(T2, MB_VA + MB_CPU(1));
    I(sw(T1, T2, MB_DONE));
    I(beq(ZERO, ZERO, -1));
    I(0);
    /* the RER load: the entry of CPU1 */
    for (i = 0; i < k; i++) {
        if (code[i] == lui(T1, PROG_LOAD >> 16) &&
            code[i + 1] == ori(T1, T1, PROG_LOAD & 0xffff)) {
            code[i + 1] = ori(T1, T1, (PROG_LOAD + 4 * cpu1) & 0xffff);
            break;
        }
    }
#undef LI
#undef I
    g_assert(4 * k <= size);
    for (i = 0; i < k; i++) {
        stl_le_p(img + 64 + 4 * i, code[i]);
    }
    stl_be_p(img, 0x27051956);
    stl_be_p(img + 12, size);
    stl_be_p(img + 16, PROG_LOAD);
    stl_be_p(img + 20, PROG_LOAD);
    img[28] = 5;                        /* Linux */
    img[29] = 5;                        /* MIPS */
    img[30] = 2;                        /* kernel */
    g_assert(write(fd, img, 64 + size) == 64 + size);
    close(fd);
    return path;
}

static uint32_t exc_code(uint32_t cause)
{
    return (cause >> 2) & 31;
}

static uint32_t cause_ce(uint32_t cause)
{
    return (cause >> 28) & 3;
}

static void test_cpu1(const void *data)
{
    bool t40 = !strcmp(data, "ingenic-t40");
    g_autofree char *img = image();
    QTestState *qts = qtest_initf("-machine %s -smp 2 -m 128 -kernel %s "
                                  "-accel tcg", (const char *)data, img);
    int t;

    /* either can be the last: CPU0's own mark follows CPU1's release */
    for (t = 0; t < 3000 &&
         (qtest_readl(qts, MB_PA + MB_CPU(0) + MB_DONE) != DONE_MAGIC ||
          qtest_readl(qts, MB_PA + MB_CPU(1) + MB_DONE) != DONE_MAGIC); t++) {
        g_usleep(10 * 1000);
    }
    g_assert_cmphex(qtest_readl(qts, MB_PA + MB_CPU(0) + MB_DONE), ==,
                    DONE_MAGIC);
    g_assert_cmphex(qtest_readl(qts, MB_PA + MB_CPU(1) + MB_DONE), ==,
                    DONE_MAGIC);

    /* CPU0: C2 set, CpU with CE=2 when CU2 is clear, runs when it is set */
    g_assert_cmphex(qtest_readl(qts, MB_PA + MB_CPU(0) + MB_C1), ==,
                    CFG1_CPU0);
    g_assert_cmphex(qtest_readl(qts, MB_PA + MB_CPU(0) + MB_SET), ==, 0);
    t = qtest_readl(qts, MB_PA + MB_CPU(0) + MB_CLR);
    g_assert_cmpuint(exc_code(t), ==, 11);
    g_assert_cmpuint(cause_ce(t), ==, 2);

    if (t40) {
        /* CPU1: no C2, CpU with CE=2 whatever Status.CU2 is */
        g_assert_cmphex(qtest_readl(qts, MB_PA + MB_CPU(1) + MB_C1), ==,
                        CFG1_NO_C2);
        for (int w = MB_SET; w <= MB_CLR; w += MB_CLR - MB_SET) {
            t = qtest_readl(qts, MB_PA + MB_CPU(1) + w);
            g_assert_cmpuint(exc_code(t), ==, 11);
            g_assert_cmpuint(cause_ce(t), ==, 2);
        }
    } else {
        g_assert_cmphex(qtest_readl(qts, MB_PA + MB_CPU(1) + MB_C1), ==,
                        CFG1_CPU0);
        g_assert_cmphex(qtest_readl(qts, MB_PA + MB_CPU(1) + MB_SET), ==, 0);
        t = qtest_readl(qts, MB_PA + MB_CPU(1) + MB_CLR);
        g_assert_cmpuint(exc_code(t), ==, 11);
        g_assert_cmpuint(cause_ce(t), ==, 2);
    }
    qtest_quit(qts);
    unlink(img);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    qtest_add_data_func("ingenic-t40-cpu1/t40", "ingenic-t40", test_cpu1);
    qtest_add_data_func("ingenic-t40-cpu1/t41", "ingenic-t41", test_cpu1);
    return g_test_run();
}
