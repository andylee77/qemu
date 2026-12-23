/*
 * QTest testcase for the SigmaStar Infinity6C's MIU MMU
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

/*
 * Bank 0x1659, main intc line 14. Set up as the MI layer does on the
 * MCF46D: a reset clears the table, entry 0 takes page 0x740, region 8
 * (MIU 0x40000000, 32 KiB pages) passes to region 0, and the MMU is on,
 * CTRL then reading a camera's 0x0301. The CPU reaches the window at
 * 0x60000000 (MIU 0x40000000): a mapped page is the DRAM page the entry
 * names; an unmapped one reads 0, drops writes and raises the invalid
 * access flag and the line until cleared; the first such access while the
 * flag is clear latches its entry (reg 0x14) and, in reg 0x0B bit 8,
 * whether it was a write. Off, the window passes unchanged, above the
 * DRAM's repeat: nothing.
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "libqtest.h"

#define RIU                 0x1F000000
#define REG(bank, r)        (RIU + (bank) * 0x200 + (r) * 4)
#define INTC_IRQ_MASK(k)    REG(0x1009, 0x54 + (k) / 16)
#define SPI_IRQ(k)          (32 + (k))
#define MMU_LINE            14

#define MMU(r)              REG(0x1659, (r))
#define CTRL                0x00
#define RW_ENTRY            0x02
#define W_DATA              0x03
#define R_DATA              0x04
#define VPA_PASS            0x05
#define VPA_REPLACE         0x06
#define IRQ_CTRL            0x08
#define IRQ_FLAG            0x09
#define ACCESS              0x0a
#define INVALID_ID          0x0b
#define INVALID_ENTRY       0x14

#define DRAM                0x20000000
#define WINDOW_CPU          0x60000000
#define PAGE                0x8000

static QTestState *mmu_start(void)
{
    QTestState *qts = qtest_init("-machine ssc377d");

    qtest_irq_intercept_in(qts, "/machine/gic");
    qtest_writew(qts, INTC_IRQ_MASK(MMU_LINE),
                 0xffff & ~(1 << (MMU_LINE % 16)));
    return qts;
}

static void map(QTestState *qts, int entry, uint16_t page)
{
    qtest_writew(qts, MMU(RW_ENTRY), 0x8000 | entry);
    qtest_writew(qts, MMU(W_DATA), page);
    qtest_writew(qts, MMU(ACCESS), 3);
}

static uint16_t entry(QTestState *qts, int n)
{
    qtest_writew(qts, MMU(RW_ENTRY), n);
    qtest_writew(qts, MMU(ACCESS), 3);
    return qtest_readw(qts, MMU(R_DATA));
}

static void mmu_on(QTestState *qts)
{
    qtest_writew(qts, MMU(CTRL), 0x0010);
    g_assert_cmphex(qtest_readw(qts, MMU(CTRL)) & 0x0300, ==, 0x0300);
    map(qts, 0, 0x740);
    qtest_writew(qts, MMU(VPA_PASS), 8);
    qtest_writew(qts, MMU(VPA_REPLACE), 0);
    qtest_writew(qts, MMU(CTRL), 0x0001);
}

static void test_table(void)
{
    QTestState *qts = mmu_start();

    mmu_on(qts);
    g_assert_cmphex(qtest_readw(qts, MMU(CTRL)), ==, 0x0301);
    g_assert_cmphex(entry(qts, 0), ==, 0x740);
    g_assert_cmphex(entry(qts, 1), ==, 0xfff);
    g_assert_cmphex(entry(qts, 4095), ==, 0xfff);
    qtest_quit(qts);
}

static void test_cpu_window(void)
{
    QTestState *qts = mmu_start();

    mmu_on(qts);
    qtest_writel(qts, DRAM + 0x740 * PAGE, 0x11223344);
    g_assert_cmphex(qtest_readl(qts, WINDOW_CPU), ==, 0x11223344);
    qtest_writel(qts, WINDOW_CPU + PAGE - 4, 0xcafef00d);
    g_assert_cmphex(qtest_readl(qts, DRAM + 0x741 * PAGE - 4), ==,
                    0xcafef00d);

    /* A new entry takes effect at once */
    map(qts, 0, 0x741);
    qtest_writel(qts, DRAM + 0x741 * PAGE, 0x55667788);
    g_assert_cmphex(qtest_readl(qts, WINDOW_CPU), ==, 0x55667788);
    qtest_quit(qts);
}

static void test_invalid(void)
{
    QTestState *qts = mmu_start();

    mmu_on(qts);
    g_assert_cmphex(qtest_readw(qts, MMU(IRQ_FLAG)), ==, 0);
    qtest_writel(qts, DRAM + 0x740 * PAGE + PAGE, 0x12345678);
    g_assert_cmphex(qtest_readl(qts, WINDOW_CPU + PAGE), ==, 0);
    g_assert_cmphex(qtest_readw(qts, MMU(IRQ_FLAG)) & 0x0100, ==, 0x0100);
    qtest_clock_step(qts, 1);
    g_assert_true(qtest_get_irq(qts, SPI_IRQ(MMU_LINE)));

    qtest_writew(qts, MMU(IRQ_CTRL), 0x0004);
    g_assert_cmphex(qtest_readw(qts, MMU(IRQ_FLAG)), ==, 0);
    g_assert_false(qtest_get_irq(qts, SPI_IRQ(MMU_LINE)));

    /* Masked, the flag is still set, the line stays low */
    qtest_writew(qts, MMU(IRQ_CTRL), 0x0008);
    qtest_writel(qts, WINDOW_CPU + 2 * PAGE, 0x1);
    g_assert_cmphex(qtest_readw(qts, MMU(IRQ_FLAG)) & 0x0100, ==, 0x0100);
    qtest_clock_step(qts, 1);
    g_assert_false(qtest_get_irq(qts, SPI_IRQ(MMU_LINE)));
    qtest_quit(qts);
}

static void test_latch(void)
{
    QTestState *qts = mmu_start();

    mmu_on(qts);
    g_assert_cmphex(qtest_readw(qts, MMU(INVALID_ENTRY)), ==, 0);
    g_assert_cmphex(qtest_readw(qts, MMU(INVALID_ID)), ==, 0);

    /* A write to entry 0xC00 latches; a later miss does not replace it */
    qtest_writel(qts, WINDOW_CPU + 0xc00 * PAGE + 8, 0x1);
    g_assert_cmphex(qtest_readw(qts, MMU(INVALID_ENTRY)), ==, 0xc00);
    g_assert_cmphex(qtest_readw(qts, MMU(INVALID_ID)), ==, 0x100);
    g_assert_cmphex(qtest_readl(qts, WINDOW_CPU + 7 * PAGE), ==, 0);
    g_assert_cmphex(qtest_readw(qts, MMU(INVALID_ENTRY)), ==, 0xc00);
    g_assert_cmphex(qtest_readw(qts, MMU(INVALID_ID)), ==, 0x100);

    /* Read only */
    qtest_writew(qts, MMU(INVALID_ENTRY), 0x123);
    qtest_writew(qts, MMU(INVALID_ID), 0x0ff);
    g_assert_cmphex(qtest_readw(qts, MMU(INVALID_ENTRY)), ==, 0xc00);
    g_assert_cmphex(qtest_readw(qts, MMU(INVALID_ID)), ==, 0x100);

    /* Cleared, the next miss latches: a read of entry 7 */
    qtest_writew(qts, MMU(IRQ_CTRL), 0x0004);
    g_assert_cmphex(qtest_readl(qts, WINDOW_CPU + 7 * PAGE + 4), ==, 0);
    g_assert_cmphex(qtest_readw(qts, MMU(INVALID_ENTRY)), ==, 7);
    g_assert_cmphex(qtest_readw(qts, MMU(INVALID_ID)), ==, 0);

    /* A mapped page latches nothing */
    qtest_writew(qts, MMU(IRQ_CTRL), 0x0004);
    qtest_writel(qts, WINDOW_CPU, 0x2);
    g_assert_cmphex(qtest_readw(qts, MMU(IRQ_FLAG)), ==, 0);
    g_assert_cmphex(qtest_readw(qts, MMU(INVALID_ENTRY)), ==, 7);

    /* A reset clears the latch */
    qtest_writew(qts, MMU(CTRL), 0x0010);
    g_assert_cmphex(qtest_readw(qts, MMU(INVALID_ENTRY)), ==, 0);
    g_assert_cmphex(qtest_readw(qts, MMU(INVALID_ID)), ==, 0);
    qtest_quit(qts);
}

static void test_off(void)
{
    QTestState *qts = mmu_start();

    /* Off at reset: the window is above the DRAM, and reads 0 */
    g_assert_cmphex(qtest_readw(qts, MMU(CTRL)) & 1, ==, 0);
    qtest_writel(qts, DRAM + 0x740 * PAGE, 0x11223344);
    g_assert_cmphex(qtest_readl(qts, WINDOW_CPU), ==, 0);
    qtest_writel(qts, WINDOW_CPU, 0xdeadbeef);
    g_assert_cmphex(qtest_readl(qts, WINDOW_CPU), ==, 0);
    g_assert_cmphex(qtest_readl(qts, DRAM + 0x740 * PAGE), ==, 0x11223344);
    qtest_quit(qts);
}

/* The page size sets the page, the entry and the region's bits */
static void test_page_size(void)
{
    for (int code = 1; code <= 2; code++) {
        QTestState *qts = mmu_start();
        uint32_t page = PAGE << code;

        qtest_writew(qts, MMU(CTRL), 0x0010);
        map(qts, 0, 0x100);
        map(qts, 1, 0x080);
        qtest_writew(qts, MMU(VPA_PASS), 8 >> code);
        qtest_writew(qts, MMU(VPA_REPLACE), 0);
        qtest_writew(qts, MMU(CTRL), code << 1 | 1);

        qtest_writel(qts, DRAM + 0x100 * page, 0x11223344);
        qtest_writel(qts, DRAM + 0x101 * page - 4, 0x55667788);
        qtest_writel(qts, DRAM + 0x080 * page, 0x99aabbcc);
        g_assert_cmphex(qtest_readl(qts, WINDOW_CPU), ==, 0x11223344);
        g_assert_cmphex(qtest_readl(qts, WINDOW_CPU + page - 4), ==,
                        0x55667788);
        g_assert_cmphex(qtest_readl(qts, WINDOW_CPU + page), ==, 0x99aabbcc);
        g_assert_cmphex(qtest_readw(qts, MMU(IRQ_FLAG)), ==, 0);
        qtest_quit(qts);
    }
}

/* The region that takes the pages: 1 is the upper 128 MiB of a 256 part */
static void test_replace(void)
{
    QTestState *qts = qtest_init("-machine ssc377qe");

    mmu_on(qts);
    qtest_writel(qts, DRAM + 0x740 * PAGE, 0x11223344);
    qtest_writel(qts, DRAM + 0x1740 * PAGE, 0x55667788);
    g_assert_cmphex(qtest_readl(qts, WINDOW_CPU), ==, 0x11223344);
    qtest_writew(qts, MMU(VPA_REPLACE), 1);
    g_assert_cmphex(qtest_readl(qts, WINDOW_CPU), ==, 0x55667788);
    qtest_quit(qts);
}

#define OUT                 (DRAM + 0x00100000)
#define DONE_MAGIC          0xc0de

static const uint32_t again_code[] = {
    0xe3004000, /* movw  r4, #0x0000 */
    0xe3424010, /* movt  r4, #0x2010 */
    0xe30b1200, /* movw  r1, #0xb200 */
    0xe3411f2c, /* movt  r1, #0x1f2c               the MMU */
    0xe3082000, /* movw  r2, #0x8000 */
    0xe3462000, /* movt  r2, #0x6000               entry 1 */
    0xe3a00010, /* mov   r0, #0x10 */
    0xe1c100b0, /* strh  r0, [r1]                  CTRL: reset */
    0xe3a00008, /* mov   r0, #8 */
    0xe1c101b4, /* strh  r0, [r1, #0x14]           VPA_PASS */
    0xe3a00001, /* mov   r0, #1 */
    0xe1c100b0, /* strh  r0, [r1]                  CTRL: on */
    0xe5920000, /* ldr   r0, [r2] */
    0xe1d102b4, /* ldrh  r0, [r1, #0x24]           IRQ_FLAG */
    0xe4840004, /* str   r0, [r4], #4 */
    0xe3a00004, /* mov   r0, #4 */
    0xe1c102b0, /* strh  r0, [r1, #0x20]           IRQ_CTRL: clear */
    0xe1d102b4, /* ldrh  r0, [r1, #0x24] */
    0xe4840004, /* str   r0, [r4], #4 */
    0xe5920000, /* ldr   r0, [r2]                  the same page again */
    0xe1d102b4, /* ldrh  r0, [r1, #0x24] */
    0xe4840004, /* str   r0, [r4], #4 */
    0xe30c00de, /* movw  r0, #0xc0de */
    0xe4840004, /* str   r0, [r4], #4 */
    0xeafffffe, /* 1: b  1b */
};

/*
 * The CPU's own accesses, whose translations its TLB keeps: once the flag
 * is cleared, an access to the page that raised it raises it again
 */
static void test_again(void)
{
    g_autofree char *path = NULL;
    uint32_t code[ARRAY_SIZE(again_code)];
    QTestState *qts;
    int fd = g_file_open_tmp("sigmastar-i6c-mmu-XXXXXX", &path, NULL);

    g_assert_cmpint(fd, >=, 0);
    for (int i = 0; i < ARRAY_SIZE(code); i++) {
        code[i] = cpu_to_le32(again_code[i]);
    }
    g_assert_cmpint(write(fd, code, sizeof(code)), ==, sizeof(code));
    close(fd);
    qts = qtest_initf("-machine ssc377d -accel tcg -bios %s", path);
    for (int i = 0; i < 1000 && qtest_readl(qts, OUT + 12) != DONE_MAGIC;
         i++) {
        g_usleep(10000);
    }
    g_assert_cmphex(qtest_readl(qts, OUT + 12), ==, DONE_MAGIC);
    g_assert_cmphex(qtest_readl(qts, OUT), ==, 0x100);
    g_assert_cmphex(qtest_readl(qts, OUT + 4), ==, 0);
    g_assert_cmphex(qtest_readl(qts, OUT + 8), ==, 0x100);
    qtest_quit(qts);
    unlink(path);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);

    qtest_add_func("/sigmastar-i6c/mmu/table", test_table);
    qtest_add_func("/sigmastar-i6c/mmu/cpu_window", test_cpu_window);
    qtest_add_func("/sigmastar-i6c/mmu/invalid", test_invalid);
    qtest_add_func("/sigmastar-i6c/mmu/latch", test_latch);
    qtest_add_func("/sigmastar-i6c/mmu/off", test_off);
    qtest_add_func("/sigmastar-i6c/mmu/page_size", test_page_size);
    qtest_add_func("/sigmastar-i6c/mmu/replace", test_replace);
    if (qtest_has_accel("tcg")) {
        qtest_add_func("/sigmastar-i6c/mmu/again", test_again);
    }

    return g_test_run();
}
