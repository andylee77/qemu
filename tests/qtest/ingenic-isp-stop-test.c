/*
 * QTest testcase for how the T40's ISP stops and resets
 *
 * tx-isp takes a T40's ISP down at the last close with the sensor still
 * sending: the CSI receiver into reset, the idle request (0x200 bit 0,
 * acknowledged at 0x204 bit 0), 0x24 bit 0 set and cleared, and the clock
 * gated. As T40XPs with a gc4653 have it, the statistics (AE, AWB, ADR,
 * defog and AF) of the frame on its way in are in memory as far as the data
 * had come, with 10 of 15 rows of zones in 600 words of AE's, 4800 of AWB's,
 * 128 of the ADR's, 192 of the defog's and 640 of AF's; nothing is written
 * after the clock is back, and the registers, the buffers' addresses among
 * them, read as out of reset, 0x14010 and 0x14410 0x022d0000.
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/bswap.h"
#include "qemu/timer.h"
#include "libqtest.h"

#define ISP             0x13300000
#define VIC             0x80000
#define CSI             0x10054000
#define CPM_CLKGR0      0x10000020
#define I2C0            0x10050000
#define ISP_GATE        BIT(23)
#define INT_STA         0x40028
#define FRAME_NS        40000000LL      /* fps=25 */
#define LINE_RATE       48000           /* the gc4653's on a T40 */
#define W               2560
#define H               1440
#define POISON          0xa5c3e1f7

/* The statistics' buffers, four of each, as tx-isp sets them up */
typedef struct Stat {
    const char *name;
    uint32_t regs, bufs, step;
    uint32_t full;                      /* the words of a whole frame */
    uint32_t two_thirds;                /* and of 10 of its 15 rows */
} Stat;

enum { AE, HIST, AWB, ADR, DEFOG, AF, NSTATS };

static const Stat stats[NSTATS] = {
    [AE] = { "AE", 0x1902c, 0x01000000, 0x1000, 900, 600 },
    [HIST] = { "AE histogram", 0x1903c, 0x01004000, 0x800, 256, 0 },
    [AWB] = { "AWB", 0x1803c, 0x01010000, 0x8000, 7200, 4800 },
    [ADR] = { "ADR", 0x9514, 0x01030000, 0x1000, 682, 128 },
    [DEFOG] = { "defog", 0xc290, 0x01034000, 0x800, 364, 192 },
    [AF] = { "AF", 0x1a0cc, 0x01038000, 0x1000, 960, 640 },
};

static uint32_t rd(QTestState *qts, uint32_t off)
{
    return qtest_readl(qts, ISP + off);
}

static void wr(QTestState *qts, uint32_t off, uint32_t v)
{
    qtest_writel(qts, ISP + off, v);
}

static void csi(QTestState *qts, bool on)
{
    for (int off = 0x08; off <= 0x10; off += 4) {
        qtest_writel(qts, CSI + off, on);
    }
}

static void poison(QTestState *qts)
{
    g_autofree uint32_t *p = g_new(uint32_t, 0x40000 / 4);

    for (int i = 0; i < 0x40000 / 4; i++) {
        p[i] = cpu_to_le32(POISON);
    }
    qtest_memwrite(qts, 0x01000000, p, 0x40000);
}

/*
 * The words of buffer @n of @t from its start that are not poison; what
 * follows them has to be, and so do the buffer's three neighbours if @alone
 */
static uint32_t written(QTestState *qts, const Stat *t, unsigned n,
                        bool alone)
{
    g_autofree uint32_t *p = g_malloc(t->step * 4);
    uint32_t words = t->step / 4, len = 0;

    qtest_memread(qts, t->bufs, p, t->step * 4);
    while (len < words && le32_to_cpu(p[n * words + len]) != POISON) {
        len++;
    }
    for (uint32_t i = 0; i < words * 4; i++) {
        if (i / words == n ? i % words >= len : alone) {
            g_assert_cmphex(le32_to_cpu(p[i]), ==, POISON);
        }
    }
    return len;
}

static void setup(QTestState *qts)
{
    wr(qts, 0x80, W << 16 | H);
    wr(qts, 0x40020, 0x1ffff);
    for (int s = 0; s < NSTATS; s++) {
        for (int i = 0; i < 4; i++) {
            wr(qts, stats[s].regs + i * 4, stats[s].bufs + i * stats[s].step);
        }
    }
    /* AE and AWB: 15 x 15 zones of 84 x 48 quads */
    for (uint32_t b = 0x18000; b <= 0x19000; b += 0x1000) {
        wr(qts, b + 0x4, 0xf000f000);
        for (int i = 0; i < 4; i++) {
            wr(qts, b + 0x8 + i * 4, 0x54545454);
            wr(qts, b + 0x18 + i * 4, 0x30303030);
        }
    }
    wr(qts, 0x1904c, 0x33);
    wr(qts, 0x1804c, 3);
    wr(qts, 0x19000, 1);
    wr(qts, 0x18000, 1);
    /* the ADR's 4 x 6 zones, defog's 10 x 18, AF's 15 x 15 of 168 x 94 */
    wr(qts, 0x9030, 360 << 16);
    wr(qts, 0x9034, 1080 << 16 | 720);
    wr(qts, 0x9038, H);
    wr(qts, 0x903c, 426 << 16);
    wr(qts, 0x9040, 1278 << 16 | 852);
    wr(qts, 0x9044, 2130 << 16 | 1704);
    wr(qts, 0x9048, W);
    wr(qts, 0x9510, 3);
    wr(qts, 0xc008, 144 << 16 | 142);
    wr(qts, 0xc284, 2);
    wr(qts, 0xc28c, 3);
    wr(qts, 0x1a004, 0xf001f003);
    for (int i = 0; i < 8; i++) {
        wr(qts, 0x1a008 + i * 4, 168 << 16 | 168);
    }
    for (int i = 0; i < 4; i++) {
        wr(qts, 0x1a028 + i * 4, 0x5e5e5e5e);
    }
    wr(qts, 0x1a0dc, 3);
}

/* A sensor its driver leaves sending, over the CSI, with one frame made */
static QTestState *start_on(const char *model)
{
    QTestState *qts = qtest_initf("-machine ingenic-t40 -device image-sensor,"
                                  "model=%s,bus=i2c0,fps=25,motion=off,"
                                  "mclk-gate=off", model);

    qtest_writel(qts, CPM_CLKGR0, 0);
    poison(qts);
    setup(qts);
    csi(qts, true);
    wr(qts, VIC + 0xc, 2);
    wr(qts, VIC, 1);
    return qts;
}

static QTestState *start(void)
{
    return start_on("gc4653");
}

static void test_frame(void)
{
    static const uint32_t last[NSTATS] = {
        [ADR] = 0x9540, [DEFOG] = 0xc2b4,
    };
    QTestState *qts = start();
    uint32_t tag = rd(qts, 0x9544), v;
    unsigned ae = rd(qts, 0x19050) & 3;

    /* a whole frame's sizes, in the first of the buffers or the second */
    g_assert_cmphex(rd(qts, INT_STA) & 0x38, ==, 0x38);
    g_assert_cmpuint(written(qts, &stats[AE], rd(qts, 0x19050) >> 4 & 3, true),
                     ==, stats[AE].full);
    g_assert_cmpuint(written(qts, &stats[HIST], ae, true), ==,
                     stats[HIST].full);
    g_assert_cmpuint(written(qts, &stats[AWB], rd(qts, 0x18050), true), ==,
                     stats[AWB].full);
    g_assert_cmpuint(written(qts, &stats[AF], rd(qts, 0x1a0e0), true), ==,
                     stats[AF].full);
    for (int s = ADR; s <= DEFOG; s++) {
        uint32_t addr = rd(qts, last[s]);

        g_assert_cmpuint(written(qts, &stats[s],
                                 (addr - stats[s].bufs) / stats[s].step, true),
                         ==, stats[s].full);
        v = qtest_readl(qts, addr);
        g_assert_cmphex(v, ==, tag);
        v = qtest_readl(qts, addr + (stats[s].full - 2) * 4);
        g_assert_cmphex(v, ==, tag);
    }
    g_assert_cmphex(rd(qts, 0xc2b0), ==, tag);
    qtest_quit(qts);
}

/* The frame's data end 2/3 in: its rows are there, and nothing follows */
static void test_stop(void)
{
    QTestState *qts = start();
    int64_t span;

    wr(qts, 0x40024, ~0u);
    poison(qts);
    /* the sensor's 1440 lines come at the end of the frame's time */
    span = H * NANOSECONDS_PER_SECOND / LINE_RATE;
    qtest_clock_step(qts, FRAME_NS - span + span * 69 / 100);
    csi(qts, false);
    for (int s = 0; s < NSTATS; s++) {
        uint32_t most = 0;

        for (unsigned n = 0; n < 4; n++) {
            most = MAX(most, written(qts, &stats[s], n, false));
        }
        g_test_message("%s: %u words", stats[s].name, most);
        g_assert_cmpuint(most, ==, stats[s].two_thirds);
    }
    /* no buffer is done with: no bit, and the last one's index stands */
    g_assert_cmphex(rd(qts, INT_STA), ==, 0);

    poison(qts);
    wr(qts, 0x200, 1);
    g_assert_cmphex(rd(qts, 0x204) & 1, ==, 1);
    wr(qts, 0x24, 1);
    wr(qts, 0x24, 0);
    g_assert_cmphex(rd(qts, 0x24), ==, 0);
    qtest_writel(qts, CPM_CLKGR0, ISP_GATE);
    qtest_clock_step(qts, FRAME_NS * 2);
    qtest_writel(qts, CPM_CLKGR0, 0);
    for (int s = 0; s < NSTATS; s++) {
        for (int i = 0; i < 4; i++) {
            g_assert_cmphex(rd(qts, stats[s].regs + i * 4), ==, 0);
        }
    }
    csi(qts, true);
    qtest_clock_step(qts, FRAME_NS * 3);
    for (int s = 0; s < NSTATS; s++) {
        g_assert_cmpuint(written(qts, &stats[s], 0, true), ==, 0);
    }
    g_assert_cmphex(rd(qts, INT_STA) & 0x38, ==, 0);

    /* set up again, it goes on */
    setup(qts);
    qtest_clock_step(qts, FRAME_NS);
    g_assert_cmphex(rd(qts, INT_STA) & 0x38, ==, 0x38);
    qtest_quit(qts);
}

/* With the CSI receiver in reset no frame is on its way in to be cut */
static void test_held(void)
{
    QTestState *qts = start();

    csi(qts, false);
    poison(qts);
    qtest_clock_step(qts, FRAME_NS * 2);
    wr(qts, VIC + 0x1f0, ~0u);
    qtest_clock_step(qts, FRAME_NS * 2);
    g_assert_cmphex(rd(qts, VIC + 0x1e0) & 1, ==, 0);
    csi(qts, true);
    csi(qts, false);
    wr(qts, 0x24, 1);
    for (int s = 0; s < NSTATS; s++) {
        g_assert_cmpuint(written(qts, &stats[s], 0, true), ==, 0);
    }
    qtest_quit(qts);
}

/* A sensor its driver puts in standby first, as an imx307's: none either */
static void test_standby(void)
{
    static const uint32_t stop[] = { 0x30, 0x00, 0x200 | 1 };
    QTestState *qts = start_on("imx307");

    qtest_clock_step(qts, FRAME_NS / 2);
    qtest_writel(qts, I2C0 + 0x6c, 0);
    qtest_writel(qts, I2C0 + 0x04, 0x1a);
    qtest_writel(qts, I2C0 + 0x6c, 1);
    for (int i = 0; i < ARRAY_SIZE(stop); i++) {
        qtest_writel(qts, I2C0 + 0x10, stop[i]);
    }
    poison(qts);
    qtest_clock_step(qts, FRAME_NS / 4);
    csi(qts, false);
    for (int s = 0; s < NSTATS; s++) {
        g_assert_cmpuint(written(qts, &stats[s], 0, true), ==, 0);
    }
    qtest_quit(qts);
}

/* 0x24 bit 0: the registers and a channel's queue go, the VICs' stay */
static void test_reset(void)
{
    static const struct {
        uint32_t off, val;
    } out_of_reset[] = {
        { 0x00000, 0x646a5e40 }, { 0x00020, 0xc7ff1030 },
        { 0x00040, 0x7fc00000 }, { 0x00080, 0 }, { 0x0b020, 0x10000100 },
        { 0x0f000, 0x20191209 }, { 0x14010, 0x022d0000 },
        { 0x14410, 0x022d0000 }, { 0x16008, 0 }, { 0x16134, 0xffffffff },
        { 0x40020, 0 }, { 0x40028, 0 },
    };
    QTestState *qts = start();

    wr(qts, 0x14010, 0xffff0000);
    wr(qts, 0x40, 0x7fd1000d);
    wr(qts, 0x16134, 1);
    wr(qts, 0x16008, 1);
    wr(qts, 0x1616c, 0x02000000);
    wr(qts, 0x16184, 0x02100000);
    wr(qts, VIC + 0x4, W << 16 | H);
    wr(qts, 0x24, 1);
    for (int i = 0; i < ARRAY_SIZE(out_of_reset); i++) {
        g_test_message("0x%05x", out_of_reset[i].off);
        g_assert_cmphex(rd(qts, out_of_reset[i].off), ==, out_of_reset[i].val);
    }
    g_assert_cmphex(rd(qts, VIC + 0x4), ==, W << 16 | H);
    g_assert_cmphex(rd(qts, VIC + 0xc), ==, 2);

    /* the channel has no buffer left, and the VIC still sends frames */
    wr(qts, VIC + 0x1f0, ~0u);
    wr(qts, 0x16100, 64 << 16 | 64);
    wr(qts, 0x16180, 64);
    wr(qts, 0x16198, 64);
    wr(qts, 0x16008, 1);
    qtest_writel(qts, 0x02000000, POISON);
    qtest_clock_step(qts, FRAME_NS * 2);
    g_assert_cmphex(rd(qts, 0x1617c) & 1, ==, 1);
    g_assert_cmphex(qtest_readl(qts, 0x02000000), ==, POISON);
    g_assert_cmphex(rd(qts, VIC + 0x1e0) & 1, ==, 1);
    qtest_quit(qts);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    qtest_add_func("/ingenic-isp-stop/t40/frame", test_frame);
    qtest_add_func("/ingenic-isp-stop/t40/stop", test_stop);
    qtest_add_func("/ingenic-isp-stop/t40/held", test_held);
    qtest_add_func("/ingenic-isp-stop/t40/standby", test_standby);
    qtest_add_func("/ingenic-isp-stop/t40/reset", test_reset);
    return g_test_run();
}
