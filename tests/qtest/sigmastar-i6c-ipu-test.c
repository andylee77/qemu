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
 * gives zero, so the done bit the HAL reads is never set without a job.
 *
 * A job: a write of bit 0 to +0x24 starts it; after the delay (2 ms of
 * virtual time by default) +0x6C bit 0 is set and SPI 85 (main intc IRQ
 * 53) is raised, unless +0x70 bit 0 masks it; a write of bit 0 to +0x74
 * clears both. One done comes per start.
 */

#include "qemu/osdep.h"
#include "libqtest.h"
#include "sigmastar-i6c-migrate.h"

#define IPU_BASE        0x19000000
#define IPU_SIZE        0x00390000
#define IPU_START       (IPU_BASE + 0x24)
#define IPU_DONE        (IPU_BASE + 0x6c)
#define IPU_MASK        (IPU_BASE + 0x70)
#define IPU_CLEAR       (IPU_BASE + 0x74)
#define IPU_SWDISP      (IPU_BASE + 0x4078)

#define RIU             0x1F000000
#define REG(bank, r)    (RIU + (bank) * 0x200 + (r) * 4)
#define INTC_IRQ_MASK(k) REG(0x1009, 0x54 + (k) / 16)
#define SPI_IRQ(k)      (32 + (k))
#define IPU_LINE        53

#define DELAY_NS        2000000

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

static QTestState *ipu_start(void)
{
    QTestState *qts = qtest_init("-machine ssc378de");

    qtest_irq_intercept_in(qts, "/machine/gic");
    qtest_writew(qts, INTC_IRQ_MASK(IPU_LINE),
                 0xffff & ~(1 << (IPU_LINE % 16)));
    return qts;
}

static bool ipu_irq(QTestState *qts)
{
    return qtest_get_irq(qts, SPI_IRQ(IPU_LINE));
}

/* A job ends after the delay, and the clear takes the done back */
static void test_ipu_job(void)
{
    QTestState *qts = ipu_start();

    /* a write without bit 0 starts nothing */
    qtest_writel(qts, IPU_START, 0x2);
    qtest_clock_step(qts, DELAY_NS * 2);
    g_assert_cmphex(qtest_readl(qts, IPU_DONE), ==, 0);
    g_assert_false(ipu_irq(qts));

    /* the driver's read-modify-write of +0x24 */
    qtest_writel(qts, IPU_START, qtest_readl(qts, IPU_START) | 1);
    qtest_clock_step(qts, DELAY_NS - 1);
    g_assert_cmphex(qtest_readl(qts, IPU_DONE), ==, 0);
    g_assert_false(ipu_irq(qts));
    qtest_clock_step(qts, 1);
    g_assert_cmphex(qtest_readl(qts, IPU_DONE), ==, 1);
    g_assert_true(ipu_irq(qts));
    /* the swdisp status and the start read 0 all the while */
    g_assert_cmphex(qtest_readl(qts, IPU_SWDISP), ==, 0);
    g_assert_cmphex(qtest_readl(qts, IPU_START), ==, 0);

    /* the handler's read-modify-write of +0x74 */
    qtest_writel(qts, IPU_CLEAR, qtest_readl(qts, IPU_CLEAR) | 1);
    g_assert_cmphex(qtest_readl(qts, IPU_DONE), ==, 0);
    g_assert_false(ipu_irq(qts));
    g_assert_cmphex(qtest_readl(qts, IPU_CLEAR), ==, 0);

    /* one done per start: a second clear does nothing, no done follows */
    qtest_writel(qts, IPU_CLEAR, 1);
    g_assert_cmphex(qtest_readl(qts, IPU_DONE), ==, 0);
    g_assert_false(ipu_irq(qts));
    qtest_clock_step(qts, DELAY_NS * 4);
    g_assert_cmphex(qtest_readl(qts, IPU_DONE), ==, 0);
    g_assert_false(ipu_irq(qts));
    qtest_quit(qts);
}

/* With +0x70 bit 0 set the done is seen but raises no interrupt */
static void test_ipu_mask(void)
{
    QTestState *qts = ipu_start();

    qtest_writel(qts, IPU_MASK, 1);
    g_assert_cmphex(qtest_readl(qts, IPU_MASK), ==, 1);
    qtest_writel(qts, IPU_START, 1);
    qtest_clock_step(qts, DELAY_NS);
    g_assert_cmphex(qtest_readl(qts, IPU_DONE), ==, 1);
    g_assert_false(ipu_irq(qts));
    /* Hal_Ipu_UnmaskIpuDoneIrq: the pending done raises the line */
    qtest_writel(qts, IPU_MASK, qtest_readl(qts, IPU_MASK) & ~1);
    g_assert_true(ipu_irq(qts));
    qtest_writel(qts, IPU_CLEAR, 1);
    g_assert_false(ipu_irq(qts));
    qtest_quit(qts);
}

/* Two starts give two dones, the second after the first is cleared */
static void test_ipu_two_jobs(void)
{
    QTestState *qts = ipu_start();

    qtest_writel(qts, IPU_START, 1);
    qtest_writel(qts, IPU_START, 1);
    qtest_clock_step(qts, DELAY_NS);
    g_assert_true(ipu_irq(qts));
    qtest_writel(qts, IPU_CLEAR, 1);
    g_assert_false(ipu_irq(qts));
    qtest_clock_step(qts, DELAY_NS);
    g_assert_true(ipu_irq(qts));
    qtest_writel(qts, IPU_CLEAR, 1);
    g_assert_false(ipu_irq(qts));
    qtest_clock_step(qts, DELAY_NS * 4);
    g_assert_false(ipu_irq(qts));
    qtest_quit(qts);
}

/*
 * Saved with a job in progress: it ends after the load, one done for one
 * start, whether its timer was in the stream or not
 */
static void test_ipu_migrate(void)
{
    /* The timer (the delay from 0), then one job pending */
    static const uint8_t at[] = {
        0, 0, 0, 0, 0, 0x1e, 0x84, 0x80, 0, 0, 0, 1,
    };
    static const uint8_t none[8] = { [0 ... 7] = 0xff };
    QTestState *qts = ipu_start();
    g_autofree char *b = NULL;
    char *file;
    gsize len;

    qtest_writel(qts, IPU_START, 1);
    file = i6c_save(qts);
    g_assert_true(g_file_get_contents(file, &b, &len, NULL));
    for (int timer = 1; timer >= 0; timer--) {
        g_assert_true(g_file_set_contents(file, b, len, NULL));
        if (!timer) {
            i6c_patch(file, at, sizeof(at), 0, none, sizeof(none));
        }
        qts = i6c_load(file, "-machine ssc378de", 0);
        g_assert_cmphex(qtest_readl(qts, IPU_DONE), ==, 0);
        qtest_clock_step(qts, DELAY_NS);
        g_assert_cmphex(qtest_readl(qts, IPU_DONE), ==, 1);
        qtest_writel(qts, IPU_CLEAR, 1);
        qtest_clock_step(qts, DELAY_NS * 4);
        g_assert_cmphex(qtest_readl(qts, IPU_DONE), ==, 0);
        qtest_quit(qts);
    }
    g_free(file);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    qtest_add_func("/sigmastar-i6c/ipu/aperture", test_ipu_aperture);
    qtest_add_func("/sigmastar-i6c/ipu/job", test_ipu_job);
    qtest_add_func("/sigmastar-i6c/ipu/mask", test_ipu_mask);
    qtest_add_func("/sigmastar-i6c/ipu/two_jobs", test_ipu_two_jobs);
    qtest_add_func("/sigmastar-i6c/ipu/migrate", test_ipu_migrate);
    return g_test_run();
}
