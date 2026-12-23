/*
 * QTest testcase for a T31's channel crop and front crop while streaming
 * and for what the T21's, T23's and T31's MSCA keeps up with, and the T20's,
 * T30's, T32's, T40's and T41's core and the T40's and T41's MSCA
 *
 * A channel scaled to +0x0 puts out the window +0x28 and +0x2c give of it. The
 * front crop window in 0x9860 (x << 16 | y) and 0x9864 (w << 16 | h) takes
 * that part of the frame the ISP takes (its size at +0x4) and the channel's
 * scaled size shows it whole: a window the size of the channel is 1:1, a
 * smaller one is enlarged. Both are read as each frame reaches the MSCA, so a
 * write between two frames shows in the next.
 *
 * The MSCA keeps up with so many scaled pixels a line of the frame (the
 * scaled size over the window's height, or the frame's) at the ISP clock the
 * guest set in the CPM, and so much enlargement of a front crop window; past
 * that every channel stops and the core raises status bits 10:9 each frame. A
 * front crop window smaller than channel 0 with its scaler off (bit 8 of the
 * channel enable) stops it at any load.
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "libqtest.h"

#define ISP             0x13300000
#define CPM_CLKGR0      0x10000020
#define CPM_CIMCDR      0x10000090
#define I2C0            0x10050000
#define BUF             0x00400000
#define UVBUF           0x00410000
#define CH1             (ISP + 0x9a00)
#define FW              128             /* the frame the ISP takes */
#define FH              64

/* Where a part has what the load tests drive */
typedef struct Part {
    const char *machine;
    uint32_t vic;           /* a write of 1 starts the VIC */
    uint32_t ch_en;         /* the channel enable */
    uint32_t ch;            /* channel 0's registers, 0x100 apart */
    uint32_t size, y, y_stride, uv, uv_stride, done, done_y; /* +, in one */
    uint32_t status;        /* the core's status, +4 clears it */
    uint32_t stall;         /* the bits a stall raises */
    unsigned mpll;          /* MHz */
    uint32_t mpll_reg;      /* CPMPCR for it */
} Part;

static const Part t31 = {
    .machine = "ingenic-t31", .vic = 0xe0000, .ch_en = 0x9804, .ch = 0x9900,
    .size = 0x00, .y = 0x6c, .y_stride = 0x80, .uv = 0x84, .uv_stride = 0x98,
    .done = 0x7c, .done_y = 0x74, .status = 0xb4, .stall = 0x600,
    .mpll = 1200, .mpll_reg = 100u << 20 | 1u << 14 | 2u << 11 | 1u << 8 | 9,
};

static const Part t21 = {
    .machine = "ingenic-t21", .vic = 0x10000, .ch_en = 0x2304, .ch = 0x2400,
    .size = 0x00, .y = 0x6c, .y_stride = 0x80, .uv = 0x84, .uv_stride = 0x98,
    .done = 0x7c, .done_y = 0x74, .status = 0x84, .stall = 0x200,
    /* the T21's PLL register: 24 MHz * 2 * (74 + 1) / (3 + 1) */
    .mpll = 900, .mpll_reg = 74u << 20 | 3u << 14 | 1,
};

static const Part t23 = {
    .machine = "ingenic-t23", .vic = 0xe0000, .ch_en = 0xd040, .ch = 0xd100,
    .size = 0x04, .y = 0x30, .y_stride = 0x40, .uv = 0x50, .uv_stride = 0x60,
    .done = 0x3c, .done_y = 0x38, .status = 0xb4, .stall = 0x600,
    .mpll = 1200, .mpll_reg = 100u << 20 | 1u << 14 | 2u << 11 | 1u << 8 | 9,
};

static const Part *part = &t31;

typedef struct Pic {
    uint8_t y[FW * FH], uv[FW * FH / 2];
} Pic;

static uint64_t frame_ns = 40000000;    /* fps=25 */

static QTestState *start_on(const char *model, unsigned fps)
{
    QTestState *qts = qtest_initf("-machine %s -device "
                                  "image-sensor,"
                                  "mclk-gate=off,model=%s,bus=i2c0,fps=%u,"
                                  "motion=off", part->machine, model, fps);

    frame_ns = 1000000000ull / fps;
    qtest_writel(qts, CPM_CLKGR0, 0);
    qtest_writel(qts, CPM_CIMCDR, 0);
    qtest_writel(qts, ISP + 0x4, FW << 16 | FH);
    qtest_writel(qts, ISP + part->ch_en, 2);
    return qts;
}

static QTestState *start(void)
{
    return start_on("jxq03", 25);
}

/* Channel 1 scaled to w x h, a buffer queued */
static void push(QTestState *qts, uint32_t w, uint32_t h)
{
    qtest_writel(qts, CH1 + 0x00, w << 16 | h);
    qtest_writel(qts, CH1 + 0x80, w);
    qtest_writel(qts, CH1 + 0x98, w);
    qtest_writel(qts, CH1 + 0x6c, BUF);
    qtest_writel(qts, CH1 + 0x84, UVBUF);
}

/* The next frame channel 1 puts out, w x h */
static void frame(QTestState *qts, Pic *p, uint32_t w, uint32_t h, bool first)
{
    if (first) {
        qtest_writel(qts, ISP + 0xe0000, 1);
        if (part == &t31) {
            /* its frame ends a period's 15/16 on, as the next reaches it */
            qtest_clock_step(qts, frame_ns / 16 * 15);
        }
    } else {
        qtest_clock_step(qts, frame_ns);
    }
    g_assert_false(qtest_readl(qts, CH1 + 0x7c) & 1);
    qtest_readl(qts, CH1 + 0x74);
    qtest_memread(qts, BUF, p->y, w * h);
    qtest_memread(qts, UVBUF, p->uv, w * h / 2);
    push(qts, w, h);
}

static void set_fcrop(QTestState *qts, uint32_t x, uint32_t y, uint32_t w,
                      uint32_t h)
{
    qtest_writel(qts, ISP + 0x9860, x << 16 | y);
    qtest_writel(qts, ISP + 0x9864, w << 16 | h);
    qtest_writel(qts, ISP + 0x9804, 0xf0002);
}

static void test_fcrop(void)
{
    QTestState *qts = start();
    Pic full, p;

    push(qts, FW, FH);
    frame(qts, &full, FW, FH, true);

    /* the right half, 1:1, from the next frame on */
    set_fcrop(qts, 64, 0, 64, 64);
    push(qts, 64, 64);
    frame(qts, &p, 64, 64, false);
    for (int y = 0; y < 64; y++) {
        g_assert_cmpmem(p.y + y * 64, 64, full.y + y * FW + 64, 64);
    }

    /* the top left quarter, doubled each way */
    set_fcrop(qts, 0, 0, 64, 32);
    frame(qts, &p, 64, 64, false);
    for (int y = 0; y < 64; y++) {
        for (int x = 0; x < 64; x++) {
            g_assert_cmpuint(p.y[y * 64 + x], ==,
                             full.y[(y / 2) * FW + x]);
        }
    }

    /* the whole frame again */
    set_fcrop(qts, 0, 0, FW, FH);
    push(qts, FW, FH);
    frame(qts, &p, FW, FH, false);
    g_assert_cmpmem(p.y, sizeof(p.y), full.y, sizeof(full.y));
    qtest_quit(qts);
}

static void test_chan_crop(void)
{
    QTestState *qts = start();
    Pic full, p;

    push(qts, FW, FH);
    frame(qts, &full, FW, FH, true);

    /* the channel's window written while streaming: 64x32 at 32,16 */
    qtest_writel(qts, CH1 + 0x28, 32 << 16 | 16);
    qtest_writel(qts, CH1 + 0x2c, 64 << 16 | 32);
    qtest_writel(qts, CH1 + 0x80, 64);
    qtest_writel(qts, CH1 + 0x98, 64);
    qtest_writel(qts, CH1 + 0x6c, BUF);
    qtest_writel(qts, CH1 + 0x84, UVBUF);
    qtest_clock_step(qts, frame_ns);
    qtest_readl(qts, CH1 + 0x74);
    qtest_memread(qts, BUF, p.y, 64 * 32);
    for (int y = 0; y < 32; y++) {
        g_assert_cmpmem(p.y + y * 64, 64, full.y + (16 + y) * FW + 32, 64);
    }

    /* and the front crop under it: the window of the right half */
    set_fcrop(qts, 64, 0, 64, 64);
    qtest_writel(qts, CH1 + 0x00, 64 << 16 | 64);
    qtest_writel(qts, CH1 + 0x28, 0);
    qtest_writel(qts, CH1 + 0x2c, 0);
    qtest_writel(qts, CH1 + 0x80, 64);
    qtest_writel(qts, CH1 + 0x98, 64);
    qtest_writel(qts, CH1 + 0x6c, BUF);
    qtest_writel(qts, CH1 + 0x84, UVBUF);
    qtest_clock_step(qts, frame_ns);
    qtest_readl(qts, CH1 + 0x74);
    qtest_memread(qts, BUF, p.y, 64 * 64);
    for (int y = 0; y < 64; y++) {
        g_assert_cmpmem(p.y + y * 64, 64, full.y + y * FW + 64, 64);
    }
    qtest_quit(qts);
}

#define CPM_CPMPCR      0x10000014
#define CPM_ISPCDR      0x10000080
#define BIG_Y           0x00600000
#define BIG_UV          0x00700000

#define ISP_STATUS      (ISP + part->status)

/* Channel @ch at w x h (@unscaled: channel 0's scaler off): a frame later? */
static bool streams_on(QTestState *qts, unsigned ch, uint32_t w, uint32_t h,
                       bool unscaled)
{
    uint32_t base = ISP + part->ch + ch * 0x100;

    if (part == &t31) {
        /* the buffers left by a frame that stalled: one frame lands a call */
        qtest_writel(qts, base + 0x9c, 1);
        qtest_writel(qts, base + 0xa0, 1);
        qtest_writel(qts, base + 0x9c, 0);
        qtest_writel(qts, base + 0xa0, 0);
    }
    qtest_writel(qts, ISP + part->ch_en, 1u << ch | (unscaled ? 0x100 : 0));
    qtest_writel(qts, ISP_STATUS + 4, 0xffffffff);
    qtest_writel(qts, base + part->size, w << 16 | h);
    qtest_writel(qts, base + part->y_stride, w);
    qtest_writel(qts, base + part->uv_stride, w);
    qtest_writel(qts, base + part->y, BIG_Y);
    qtest_writel(qts, base + part->uv, BIG_UV);
    /* a T31's frame is out a period's 15/16 after it reaches the MSCA */
    qtest_clock_step(qts, part == &t31 ? 2 * frame_ns : frame_ns);
    /*
     * A buffer pushed after a frame started waits for the next frame (a
     * stall shows at once): a frame later
     */
    if ((qtest_readl(qts, base + part->done) & 1) &&
        (qtest_readl(qts, ISP_STATUS) & 0x600) != part->stall) {
        qtest_clock_step(qts, frame_ns / 2);
    }
    if (qtest_readl(qts, base + part->done) & 1) {
        g_assert_cmphex(qtest_readl(qts, ISP_STATUS) & 0x600, ==,
                        part->stall);
        return false;
    }
    qtest_readl(qts, base + part->done_y);
    g_assert_cmphex(qtest_readl(qts, ISP_STATUS) & 0x600, ==, 0);
    return true;
}

static bool streams(QTestState *qts, uint32_t w, uint32_t h, bool unscaled)
{
    return streams_on(qts, unscaled ? 0 : 1, w, h, unscaled);
}

static void set_clock(QTestState *qts, unsigned mhz)
{
    /* the MPLL at the part's rate, which a run with no kernel leaves off */
    qtest_writel(qts, CPM_CPMPCR, part->mpll_reg);
    /* the MPLL over a divider, MPLL (1) as its source, CE */
    qtest_writel(qts, CPM_ISPCDR, 1u << 30 | 1u << 29 |
                 (part->mpll / mhz - 1));
}

static void test_scaler_load(void)
{
    QTestState *qts = start_on("gc2053", 25);

    qtest_writel(qts, ISP + 0xe0000, 1);
    /* 200 MHz, a V3's: AutoZoom's scaled size past 5148 pixels a line */
    g_assert_true(streams(qts, 512, 640, false));
    g_assert_false(streams(qts, 512, 648, false));
    g_assert_true(streams(qts, 512, 640, false));
    /* 120 MHz: 2941 */
    set_clock(qts, 120);
    g_assert_true(streams(qts, 512, 360, false));
    g_assert_false(streams(qts, 512, 368, false));
    /* 240 MHz: 6308 */
    set_clock(qts, 240);
    g_assert_true(streams(qts, 512, 786, false));
    g_assert_false(streams(qts, 512, 790, false));
    /* between the measured clocks, straight: 150 MHz is 3968 */
    set_clock(qts, 150);
    g_assert_true(streams(qts, 512, 496, false));
    g_assert_false(streams(qts, 512, 497, false));
    qtest_quit(qts);
}

static void test_window_load(void)
{
    QTestState *qts = start_on("gc2053", 25);

    qtest_writel(qts, ISP + 0xe0000, 1);
    set_fcrop(qts, 0, 0, FW, 32);
    /* 200 MHz: a window 32 lines high enlarged past 5763 pixels a line */
    g_assert_true(streams(qts, 512, 360, false));
    g_assert_false(streams(qts, 512, 361, false));
    set_clock(qts, 240);
    g_assert_true(streams(qts, 512, 415, false));
    g_assert_false(streams(qts, 512, 417, false));
    set_clock(qts, 120);
    g_assert_true(streams(qts, 512, 195, false));
    g_assert_false(streams(qts, 512, 196, false));
    qtest_quit(qts);
}

/*
 * The limit is a pixel rate: a pixels-a-line one at a GC2053's line rate (1418
 * lines at 30 fps), so a sensor with other lines or rate has its own. A
 * model that gives none has the GC2053's, and the frame rate moves none
 */
static void test_line_rate(void)
{
    /* 25 fps of 1600 lines: 40000 lines a second, 5475 pixels a line at 200 */
    QTestState *qts = start_on("jxq03", 25);

    qtest_writel(qts, ISP + 0xe0000, 1);
    g_assert_true(streams(qts, 512, 684, false));
    g_assert_false(streams(qts, 512, 685, false));
    qtest_quit(qts);

    /* 30 fps of 1125: 33750, 6489 */
    qts = start_on("imx307", 25);
    qtest_writel(qts, ISP + 0xe0000, 1);
    g_assert_true(streams(qts, 512, 811, false));
    g_assert_false(streams(qts, 512, 812, false));
    qtest_quit(qts);

    /* none given: the reference's, 5148 */
    qts = start_on("jxf22", 25);
    qtest_writel(qts, ISP + 0xe0000, 1);
    g_assert_true(streams(qts, 512, 640, false));
    g_assert_false(streams(qts, 512, 648, false));
    qtest_quit(qts);

    /* a GC2053 at 10 fps: the blanking grows, the line rate stays */
    qts = start_on("gc2053", 10);
    qtest_writel(qts, ISP + 0xe0000, 1);
    g_assert_true(streams(qts, 512, 640, false));
    g_assert_false(streams(qts, 512, 648, false));
    qtest_quit(qts);
}

typedef struct SensorReg {
    uint16_t reg;
    uint8_t val;
} SensorReg;

/* Registers written to the sensor at @addr over the first I2C bus */
static void sensor_write(QTestState *qts, uint8_t addr, bool wide,
                         const SensorReg *r, unsigned n)
{
    qtest_writel(qts, I2C0 + 0x6c, 0);
    qtest_writel(qts, I2C0 + 0x04, addr);
    qtest_writel(qts, I2C0 + 0x6c, 1);
    for (unsigned i = 0; i < n; i++) {
        if (wide) {
            qtest_writel(qts, I2C0 + 0x10, r[i].reg >> 8);
        }
        qtest_writel(qts, I2C0 + 0x10, r[i].reg & 0xff);
        qtest_writel(qts, I2C0 + 0x10, 0x200 | r[i].val);
    }
    qtest_clock_step(qts, 3 * frame_ns);
}

/*
 * The tallest channel 1 that streams, 512 wide: its scaled pixels a line fit
 * what the ISP clock does in a line time, so this is inverse to the line rate
 */
static unsigned scaler_edge(QTestState *qts)
{
    unsigned lo = 64, hi = 4096;

    while (hi - lo > 1) {
        unsigned mid = (lo + hi) / 2;

        if (streams(qts, 512, mid, false)) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    return lo;
}

/* the edge in the units of a GC2053's default mode: 42540 lines a second */
static void check_edge(QTestState *qts, unsigned rate)
{
    uint64_t ref = 644ull * 42540, got = (uint64_t)scaler_edge(qts) * rate;

    g_assert_cmpuint(got, >=, ref - ref / 60);
    g_assert_cmpuint(got, <=, ref + ref / 60);
}

/*
 * The line rate follows the mode the guest programs the sensor with, the
 * pixel clock over the line length, and not the frame length: a GC2053's
 * 25 fps mode runs a slower pixel clock than its 30 fps one, a frame rate
 * set by the frame length leaves the line time alone, and an IMX307 at half
 * the line length takes twice the lines
 */
static void test_line_time(void)
{
    static const SensorReg gc_hts[] = { { 0xfe, 0 }, { 0x05, 0x04 },
                                        { 0x06, 0x4c } };
    static const SensorReg gc_30[] = { { 0xf6, 0x44 }, { 0xf7, 0x01 },
                                       { 0xf8, 0x68 }, { 0xf9, 0x40 } };
    static const SensorReg gc_25[] = { { 0xf6, 0x84 }, { 0xf7, 0x11 },
                                       { 0xf8, 0x3c }, { 0xf9, 0x82 } };
    static const SensorReg gc_vts[] = { { 0x41, 0x03 }, { 0x42, 0xe8 } };
    static const SensorReg imx_hmax[] = { { 0x3009, 0x12 }, { 0x301d, 0x11 },
                                          { 0x301c, 0x30 } };
    static const SensorReg imx_half[] = { { 0x301d, 0x08 }, { 0x301c, 0x98 } };
    QTestState *qts = start_on("gc2053", 30);

    qtest_writel(qts, ISP + 0xe0000, 1);
    /* nothing written: the model's rate */
    check_edge(qts, 42540);
    sensor_write(qts, 0x37, false, gc_hts, ARRAY_SIZE(gc_hts));
    sensor_write(qts, 0x37, false, gc_30, ARRAY_SIZE(gc_30));
    check_edge(qts, 42540);
    /* a 1000-line frame (the frame length is not the line time): it stays */
    sensor_write(qts, 0x37, false, gc_vts, ARRAY_SIZE(gc_vts));
    check_edge(qts, 42540);
    /* the 25 fps mode: 1308 lines at 25 */
    sensor_write(qts, 0x37, false, gc_25, ARRAY_SIZE(gc_25));
    check_edge(qts, 32700);
    qtest_quit(qts);

    qts = start_on("imx307", 30);
    qtest_writel(qts, ISP + 0xe0000, 1);
    sensor_write(qts, 0x1a, true, imx_hmax, ARRAY_SIZE(imx_hmax));
    check_edge(qts, 33750);
    sensor_write(qts, 0x1a, true, imx_half, ARRAY_SIZE(imx_half));
    check_edge(qts, 67500);
    qtest_quit(qts);
}

static void test_unscaled(void)
{
    QTestState *qts = start();

    qtest_writel(qts, ISP + 0xe0000, 1);
    /* a window as wide as the channel, the channel unscaled: it goes */
    set_fcrop(qts, 0, 0, 64, 64);
    g_assert_true(streams(qts, 64, 64, true));
    /* a smaller one under an unscaled channel stops it, at a load of 64 */
    g_assert_false(streams(qts, 128, 64, true));
    g_assert_true(streams_on(qts, 0, 128, 64, false));
    /* and no window, none */
    set_fcrop(qts, 0, 0, FW, FH);
    g_assert_true(streams(qts, 128, 64, true));
    qtest_quit(qts);
}

/*
 * A T31's MSCA takes the frame's width, whatever the channel's: a gc4653's
 * 2560 pixels at 1600 lines and 30 fps stream at 133 MHz (0.92) and stall at
 * 120 (1.02), even a channel of a quarter of the frame
 */
static void test_t31_input(void)
{
    QTestState *qts = start_on("gc4653", 30);

    qtest_writel(qts, ISP + 0x4, 2560 << 16 | 1440);
    qtest_writel(qts, ISP + 0xe0000, 1);
    set_clock(qts, 133);
    g_assert_true(streams(qts, 640, 360, false));
    set_clock(qts, 120);
    g_assert_false(streams(qts, 640, 360, false));
    qtest_quit(qts);
}

/*
 * The T21's: the vendor driver's ISP at 900 MHz over a divider, scaled sizes
 * past what the clock keeps up with at an ov2735b's 1595 lines at 25 fps; a
 * sensor with another line rate has its own, a frame rate none
 */
static void test_t21_load(void)
{
    QTestState *qts;

    part = &t21;
    qts = start_on("ov2735b", 25);
    qtest_writel(qts, ISP + part->vic, 1);
    set_clock(qts, 180);
    /* 4467 pixels a line of the 64 the frame has: 512 x 558 at most */
    g_assert_true(streams_on(qts, 0, 512, 558, false));
    g_assert_false(streams_on(qts, 0, 512, 559, false));
    set_clock(qts, 90);
    g_assert_true(streams_on(qts, 0, 512, 269, false));
    g_assert_false(streams_on(qts, 0, 512, 270, false));
    set_clock(qts, 225);
    g_assert_true(streams_on(qts, 0, 512, 701, false));
    g_assert_false(streams_on(qts, 0, 512, 702, false));
    /* below the first measured clock, scaled off it: 1822 at 75 MHz */
    set_clock(qts, 75);
    g_assert_true(streams_on(qts, 0, 512, 227, false));
    g_assert_false(streams_on(qts, 0, 512, 228, false));
    qtest_quit(qts);

    /* a jxf23's 1350 lines at 25 fps: 5277 at 180 MHz */
    qts = start_on("jxf23", 10);
    qtest_writel(qts, ISP + part->vic, 1);
    set_clock(qts, 180);
    g_assert_true(streams_on(qts, 0, 512, 659, false));
    g_assert_false(streams_on(qts, 0, 512, 660, false));
    qtest_quit(qts);

    /* an os02b10's 1361 lines at 25 fps: 5235 */
    qts = start_on("os02b10", 25);
    qtest_writel(qts, ISP + part->vic, 1);
    set_clock(qts, 180);
    g_assert_true(streams_on(qts, 0, 512, 654, false));
    g_assert_false(streams_on(qts, 0, 512, 655, false));
    qtest_quit(qts);
    part = &t31;
}

/*
 * A T21's MSCA takes the frame's width, whatever the channel's: an
 * ov2735b's 1920 pixels at 1595 lines and 25 fps stream at 82 MHz (0.94) and
 * stall at 75 (1.02), a channel of a third of the frame too
 */
static void test_t21_input(void)
{
    QTestState *qts;

    part = &t21;
    qts = start_on("ov2735b", 25);
    qtest_writel(qts, ISP + 0x4, 1920 << 16 | 1080);
    qtest_writel(qts, ISP + part->vic, 1);
    set_clock(qts, 82);
    g_assert_true(streams_on(qts, 0, 640, 360, false));
    set_clock(qts, 75);
    g_assert_false(streams_on(qts, 0, 640, 360, false));
    qtest_quit(qts);
    part = &t31;
}

/*
 * The T23's: scaled sizes under the frame source (no AutoZoom: the open
 * driver stalls on the first enlargement) have a limit of their own at the
 * ISP clock, a front crop window in 0xd090 and 0xd094 a lower one, both at
 * an sc2336's 1440 lines at 25 fps, which an os02n10's 1109 lines at 30
 * fps scale to their own
 */
static void test_t23_load(void)
{
    QTestState *qts;

    part = &t23;
    qts = start_on("os02n10", 25);
    qtest_writel(qts, ISP + part->vic, 1);
    set_clock(qts, 200);
    /* 4967 * 36000 / 33270 = 5374 pixels a line of the 64 the frame has */
    g_assert_true(streams_on(qts, 0, 512, 671, false));
    g_assert_false(streams_on(qts, 0, 512, 672, false));
    /* measured raw: frame start with the stall bits, no frame done */
    g_assert_cmphex(qtest_readl(qts, ISP_STATUS) & 0x3600, ==, 0x1600);
    /* a window 32 lines high: 3494 * 36000 / 33270 = 3780 */
    qtest_writel(qts, ISP + 0xd090, 0);
    qtest_writel(qts, ISP + 0xd094, FW << 16 | 32);
    g_assert_true(streams_on(qts, 0, 512, 236, false));
    g_assert_false(streams_on(qts, 0, 512, 237, false));
    /* 100 MHz: 2474 scaled the same, 2677 */
    qtest_writel(qts, ISP + 0xd094, FW << 16 | FH);
    set_clock(qts, 100);
    g_assert_true(streams_on(qts, 0, 512, 334, false));
    g_assert_false(streams_on(qts, 0, 512, 335, false));
    qtest_quit(qts);
    part = &t31;
}

/*
 * The T23N's slowest clocks, 75 to 100 MHz, at 1080p and the table's own
 * line rate (a sensor with none, as an os02b10, takes it): the scaler keeps
 * up with 26 pixels a line a MHz there, so an unscaled 1080p streams at 75
 * MHz and a channel enlarged past 1980 does not, nor a front crop window
 * past 1950
 */
static void test_t23_low(void)
{
    QTestState *qts;

    part = &t23;
    qts = start_on("os02b10", 25);
    qtest_writel(qts, ISP + 0x4, 1920 << 16 | 1080);
    qtest_writel(qts, ISP + part->vic, 1);
    set_clock(qts, 75);
    g_assert_true(streams_on(qts, 0, 1920, 1080, false));
    g_assert_true(streams_on(qts, 0, 1944, 1088, false));
    g_assert_false(streams_on(qts, 0, 1960, 1104, false));
    set_clock(qts, 80);
    g_assert_true(streams_on(qts, 0, 1992, 1128, false));
    g_assert_false(streams_on(qts, 0, 2016, 1136, false));
    /* 85.7 MHz, 92.3 MHz: the divider's 13 and 12 */
    set_clock(qts, 85);
    g_assert_true(streams_on(qts, 0, 2056, 1152, false));
    g_assert_false(streams_on(qts, 0, 2072, 1168, false));
    set_clock(qts, 92);
    g_assert_true(streams_on(qts, 0, 2096, 1184, false));
    g_assert_false(streams_on(qts, 0, 2120, 1200, false));
    set_clock(qts, 100);
    g_assert_true(streams_on(qts, 0, 2176, 1224, false));
    g_assert_false(streams_on(qts, 0, 2176, 1232, false));
    /* a front crop window at 75 MHz: 1080p over 1072 lines is 1934 */
    set_clock(qts, 75);
    qtest_writel(qts, ISP + 0xd090, 0);
    qtest_writel(qts, ISP + 0xd094, 1904 << 16 | 1072);
    g_assert_true(streams_on(qts, 0, 1920, 1080, false));
    qtest_writel(qts, ISP + 0xd094, 1872 << 16 | 1054);
    g_assert_false(streams_on(qts, 0, 1920, 1080, false));
    /* 75 MHz: width + 4 height under 6113 stalls whatever the height */
    qtest_writel(qts, ISP + 0xd094, 1824 << 16 | 1080);
    g_assert_true(streams_on(qts, 0, 1920, 1080, false));
    qtest_writel(qts, ISP + 0xd094, 1792 << 16 | 1080);
    g_assert_false(streams_on(qts, 0, 1920, 1080, false));
    /* 85.7 MHz: 5831 */
    set_clock(qts, 85);
    qtest_writel(qts, ISP + 0xd094, 1520 << 16 | 1080);
    g_assert_true(streams_on(qts, 0, 1920, 1080, false));
    qtest_writel(qts, ISP + 0xd094, 1500 << 16 | 1080);
    g_assert_false(streams_on(qts, 0, 1920, 1080, false));
    /*
     * 100 MHz: 1600x900 (6/5, enlarged 7/6 or more, 1600 wide) streams and
     * 1648x928 (5360 under 5456) stalls, as 1648x944 and 1664x944 do; 1680x946
     * (5464) and 1296x1040 (5456) stream, 1264x1040 does not
     */
    set_clock(qts, 100);
    qtest_writel(qts, ISP + 0xd094, 1600 << 16 | 900);
    g_assert_true(streams_on(qts, 0, 1920, 1080, false));
    qtest_writel(qts, ISP + 0xd094, 1648 << 16 | 928);
    g_assert_false(streams_on(qts, 0, 1920, 1080, false));
    qtest_writel(qts, ISP + 0xd094, 1664 << 16 | 944);
    g_assert_false(streams_on(qts, 0, 1920, 1080, false));
    qtest_writel(qts, ISP + 0xd094, 1680 << 16 | 946);
    g_assert_true(streams_on(qts, 0, 1920, 1080, false));
    qtest_writel(qts, ISP + 0xd094, 1296 << 16 | 1040);
    g_assert_true(streams_on(qts, 0, 1920, 1080, false));
    qtest_writel(qts, ISP + 0xd094, 1264 << 16 | 1040);
    g_assert_false(streams_on(qts, 0, 1920, 1080, false));
    /* a 7/6 enlargement or more under 1600 wide stalls: 1568x896 */
    qtest_writel(qts, ISP + 0xd094, 1568 << 16 | 896);
    g_assert_false(streams_on(qts, 0, 1920, 1080, false));
    qtest_quit(qts);
    part = &t31;
}

/*
 * The T40's core: the width of its frame times the sensor's line rate over
 * the ISP clock, a gc4653's 1920 lines at 25 fps (48000 a second) and 2560
 * pixels: every frame while that is within 0.90 of the clock, every other
 * one up to 0.98, none past it, each dropped one an overflow (bit 5) in the
 * error bank at 0x40068, acknowledged at 0x40064; the scaler a limit of its
 * own
 */
#define T40_ERR         (ISP + 0x40068)
#define T40_ERR_CLR     (ISP + 0x40064)

static QTestState *t40_start_as(const char *variant, const char *model,
                                unsigned fps, uint32_t w, uint32_t h)
{
    QTestState *qts = qtest_initf("-machine ingenic-t40 -device "
                                  "image-sensor,"
                                  "mclk-gate=off,model=%s,bus=i2c0,fps=%u,"
                                  "motion=off -global "
                                  "ingenic-t40.soc-variant=%s", model, fps,
                                  variant);

    frame_ns = 1000000000ull / fps;
    qtest_writel(qts, CPM_CLKGR0, 0);
    qtest_writel(qts, CPM_CIMCDR, 0);
    qtest_writel(qts, ISP + 0x80, w << 16 | h);
    qtest_writel(qts, ISP + 0x16008, 1);
    qtest_writel(qts, ISP + 0x16100 + 0x80, 64);
    qtest_writel(qts, ISP + 0x16100 + 0x98, 64);
    qtest_writel(qts, ISP + 0x80000, 1);
    qtest_clock_step(qts, frame_ns);
    return qts;
}

static QTestState *t40_start(void)
{
    return t40_start_as("t40xp", "gc4653", 25, 2560, 8);
}

/* The MPLL at 1200 MHz, the ISP divider over it set to @div + 1 */
static void t40_clock(QTestState *qts, unsigned div)
{
    qtest_writel(qts, CPM_CPMPCR, 100u << 20 | 1u << 14 | 2u << 11 | 1u << 8 |
                 9);
    qtest_writel(qts, CPM_ISPCDR, 1u << 30 | 1u << 29 | div);
}

/* Of 16 frames at 25 fps, how many channel 0 put out (a buffer each time) */
static unsigned t40_frames(QTestState *qts, uint32_t w, uint32_t h)
{
    uint32_t base = ISP + 0x16100;
    unsigned got = 0;

    qtest_writel(qts, base, w << 16 | h);
    for (int i = 0; i < 16; i++) {
        qtest_writel(qts, base + 0x6c, BIG_Y);
        qtest_writel(qts, base + 0x84, BIG_UV);
        qtest_clock_step(qts, frame_ns);
        if (!(qtest_readl(qts, base + 0x7c) & 1)) {
            qtest_readl(qts, base + 0x74);
            got++;
        }
    }
    return got;
}

static void test_t40_core(void)
{
    QTestState *qts = t40_start();

    /* 150 MHz: 0.819 */
    t40_clock(qts, 7);
    g_assert_cmpuint(t40_frames(qts, 64, 64), ==, 16);
    g_assert_cmphex(qtest_readl(qts, T40_ERR), ==, 0);
    /* 133 MHz: 0.922, every other frame, each dropped one an overflow */
    t40_clock(qts, 8);
    g_assert_cmpuint(t40_frames(qts, 64, 64), ==, 8);
    g_assert_cmphex(qtest_readl(qts, T40_ERR), ==, 0x20);
    qtest_writel(qts, T40_ERR_CLR, 0x20);
    g_assert_cmphex(qtest_readl(qts, T40_ERR), ==, 0);
    /* 120 MHz: 1.024, none */
    t40_clock(qts, 9);
    g_assert_cmpuint(t40_frames(qts, 64, 64), ==, 0);
    g_assert_cmphex(qtest_readl(qts, T40_ERR), ==, 0x20);
    qtest_quit(qts);
}

/* The scaler: 4163 pixels a line at 200 MHz, over the frame's 1440 lines */
static void test_t40_scaler(void)
{
    QTestState *qts = t40_start();

    t40_clock(qts, 5);
    qtest_writel(qts, ISP + 0x80, 2560 << 16 | 1440);
    g_assert_cmpuint(t40_frames(qts, 2560, 2300), ==, 16);
    g_assert_cmpuint(t40_frames(qts, 2560, 2400), ==, 0);
    g_assert_cmphex(qtest_readl(qts, T40_ERR), ==, 0x20);
    qtest_quit(qts);
}

/*
 * The T41's and the T32's: the core on the clock in CPM 0x80, the MSCA on
 * its own in 0xa8 (T41) or 0x90 (T32). A T41NQ's gc4023 has 1875 lines at 20
 * fps and the core keeps every frame up to a load (width times line rate over
 * the clock) of 0.969, none past it, each dropped one an overflow (bit 5) in
 * the error bank at 0x40068; a T32LQ's core keeps all up to 0.997 (a gc4653
 * here, its 1800 lines at 30 fps, the sc4336p's driver standing by), a dropped
 * one raising bit 9 in its VIC's status.
 */
typedef struct Wide {
    const char *machine, *model;
    const char *extra;      /* more command line */
    uint32_t ch_en, ch, size, y, uv, y_stride, uv_stride, done, done_y;
    uint32_t vic_start, vic_stat;
    uint32_t trig;          /* the registers latched at the next frame */
    uint32_t cim;           /* the sensor clock's divider */
    uint32_t mpll;          /* CPMPCR for the clock the dividers share */
    uint32_t sdr;           /* the MSCA's clock divider */
    uint32_t first_ms;      /* the first frame's latency */
} Wide;

static const Wide t41w = {
    .machine = "ingenic-t41", .model = "gc4023", .ch_en = 0xf0008,
    .ch = 0xf0100, .size = 0x00, .y = 0x6c, .uv = 0x84, .y_stride = 0x80,
    .uv_stride = 0x98, .done = 0x7c, .done_y = 0x74, .vic_start = 0x80000,
    .cim = CPM_CIMCDR, .trig = 0xf0010, .mpll = 0x15d0889d,
    .sdr = 0x10000000 + 0xa8, .first_ms = 135,
};

static const Wide t41lqw = {
    .machine = "ingenic-t41", .model = "gc5603",
    .extra = "-global ingenic-t40.soc-variant=t41lq",
    .ch_en = 0xf0008, .ch = 0xf0100, .size = 0x00, .y = 0x6c, .uv = 0x84,
    .y_stride = 0x80, .uv_stride = 0x98, .done = 0x7c, .done_y = 0x74,
    .vic_start = 0x80000, .cim = CPM_CIMCDR, .trig = 0xf0010,
    .mpll = 0x063008bd, .sdr = 0x10000000 + 0xa8, .first_ms = 135,
};

static const Wide t32w = {
    .machine = "ingenic-t32", .model = "gc4653", .ch_en = 0xf0040,
    .ch = 0xf0100, .size = 0x04, .y = 0x30, .uv = 0x50, .y_stride = 0x40,
    .uv_stride = 0x60, .done = 0x3c, .done_y = 0x38, .vic_start = 0x80010,
    .vic_stat = 0x80000 + 0x1e0,
    .cim = 0x1000007c, .mpll = 100u << 20 | 1u << 14 | 2u << 11 | 1u << 8 | 9,
    .sdr = 0x10000000 + 0x90, .first_ms = 0,
};

static QTestState *wide_start(const Wide *w, uint32_t width, uint32_t height)
{
    QTestState *qts = qtest_initf("-machine %s -device image-sensor,"
                                  "mclk-gate=off,model=%s,"
                                  "bus=i2c0,fps=30,motion=off %s", w->machine,
                                  w->model, w->extra ?: "");

    frame_ns = 1000000000ull / 30;
    qtest_writel(qts, CPM_CLKGR0, 0);
    qtest_writel(qts, w->cim, 0);
    qtest_writel(qts, CPM_CPMPCR, w->mpll);
    qtest_writel(qts, ISP + 0x80, width << 16 | height);
    qtest_writel(qts, ISP + w->ch_en, 1);
    qtest_writel(qts, ISP + w->vic_start, 1);
    qtest_clock_step(qts, frame_ns + w->first_ms * 1000000ull);
    return qts;
}

/* The MPLL (T41NQ 1400 MHz, T32LQ 1200) over @div + 1 on the clock at @reg */
static void wide_clock(QTestState *qts, uint32_t reg, unsigned div)
{
    qtest_writel(qts, reg, 1u << 30 | 1u << 29 | div);
}

/* Of 16 frames, how many channel 0 put out at w x h */
static unsigned wide_frames(QTestState *qts, const Wide *w, uint32_t cw,
                            uint32_t ch)
{
    uint32_t base = ISP + w->ch;
    unsigned got = 0;

    qtest_writel(qts, base + w->size, cw << 16 | ch);
    if (w->trig) {
        qtest_writel(qts, ISP + w->trig, 1);
    }
    qtest_clock_step(qts, frame_ns * 3);
    if (!(qtest_readl(qts, base + w->done) & 1)) {
        qtest_readl(qts, base + w->done_y);
    }
    for (int i = 0; i < 16; i++) {
        qtest_writel(qts, base + w->y_stride, cw);
        qtest_writel(qts, base + w->uv_stride, cw);
        qtest_writel(qts, base + w->y, BIG_Y);
        qtest_writel(qts, base + w->uv, BIG_UV);
        qtest_clock_step(qts, frame_ns);
        if (!(qtest_readl(qts, base + w->done) & 1)) {
            qtest_readl(qts, base + w->done_y);
            got++;
        }
    }
    return got;
}

static void test_t41_core(void)
{
    QTestState *qts = wide_start(&t41w, 2560, 1440);
    uint32_t vic = ISP + t41w.vic_start + 0x1e0;

    /* 100 MHz: 0.96 */
    wide_clock(qts, CPM_ISPCDR, 13);
    g_assert_cmpuint(wide_frames(qts, &t41w, 64, 64), ==, 16);
    g_assert_cmphex(qtest_readl(qts, T40_ERR), ==, 0);
    qtest_quit(qts);

    /* a frame 2610 wide at 100 MHz: 0.979, bit 5 alone */
    qts = wide_start(&t41w, 2610, 1440);
    wide_clock(qts, CPM_ISPCDR, 13);
    g_assert_cmpuint(wide_frames(qts, &t41w, 64, 64), ==, 0);
    g_assert_cmphex(qtest_readl(qts, T40_ERR), ==, 0x20);
    g_assert_cmphex(qtest_readl(qts, vic) & 0x200, ==, 0);
    qtest_writel(qts, T40_ERR_CLR, 0x20);
    /* 93.3 MHz: 1.05, "break frame" and the VIC's FIFO overflow instead */
    wide_clock(qts, CPM_ISPCDR, 14);
    g_assert_cmpuint(wide_frames(qts, &t41w, 64, 64), ==, 0);
    g_assert_cmphex(qtest_readl(qts, T40_ERR), ==, 0x10);
    g_assert_cmphex(qtest_readl(qts, vic) & 0x200, ==, 0x200);
    qtest_quit(qts);
}

/*
 * The MSCA on its own clock: 116.7 MHz gives 3150 scaled pixels a line, 2800
 * to an AutoZoom window (channel 0's input window: its position in 0xf00a0
 * and its size the scaling ratios in 0xf0728 and 0xf071c, the window over the
 * scaled size in 1/16384)
 */
static void test_t41_scaler(void)
{
    QTestState *qts = wide_start(&t41w, 2560, 1440);

    wide_clock(qts, t41w.sdr, 11);
    g_assert_cmpuint(wide_frames(qts, &t41w, 2560, 1700), ==, 16);
    g_assert_cmpuint(wide_frames(qts, &t41w, 2560, 1900), ==, 0);
    g_assert_cmphex(qtest_readl(qts, T40_ERR), ==, 0x20);
    qtest_writel(qts, T40_ERR_CLR, 0x20);

    qtest_writel(qts, ISP + 0xf00a0, 0);
    qtest_writel(qts, ISP + 0xf0728, 1 << 14);
    qtest_writel(qts, ISP + 0xf071c, ((1400 << 14) + 720) / 1440);
    g_assert_cmpuint(wide_frames(qts, &t41w, 2560, 1440), ==, 16);
    qtest_writel(qts, ISP + 0xf071c, ((1300 << 14) + 720) / 1440);
    g_assert_cmpuint(wide_frames(qts, &t41w, 2560, 1440), ==, 0);
    /* a window as big as the frame is none */
    qtest_writel(qts, ISP + 0xf071c, 1 << 14);
    g_assert_cmpuint(wide_frames(qts, &t41w, 2560, 1700), ==, 16);

    /* a channel at half size stalls from 93.3 MHz (1.029) as the 1:1 frame */
    wide_clock(qts, t41w.sdr, 13);
    g_assert_cmpuint(wide_frames(qts, &t41w, 1280, 720), ==, 16);
    wide_clock(qts, t41w.sdr, 14);
    g_assert_cmpuint(wide_frames(qts, &t41w, 1280, 720), ==, 0);
    qtest_quit(qts);
}

/*
 * A T41LQ's MSCA at 300 MHz (MPLL 1200 over 4): 6063 scaled pixels a line, and
 * 4248 to an AutoZoom window; at 150 MHz the 1:1 frame of 2880 pixels is more
 * than it keeps up with, scaled down or not, the core at 240 MHz and at 150
 * as well
 */
static void test_t41lq_scaler(void)
{
    QTestState *qts = wide_start(&t41lqw, 2880, 1620);

    wide_clock(qts, CPM_ISPCDR, 4);
    wide_clock(qts, t41lqw.sdr, 3);
    g_assert_cmpuint(wide_frames(qts, &t41lqw, 2880, 3150), ==, 16);
    g_assert_cmpuint(wide_frames(qts, &t41lqw, 2880, 3500), ==, 0);
    g_assert_cmphex(qtest_readl(qts, T40_ERR), ==, 0x20);
    qtest_writel(qts, T40_ERR_CLR, 0x20);

    qtest_writel(qts, ISP + 0xf00a0, 0);
    qtest_writel(qts, ISP + 0xf0728, 1 << 14);
    qtest_writel(qts, ISP + 0xf071c, ((1150 << 14) + 810) / 1620);
    g_assert_cmpuint(wide_frames(qts, &t41lqw, 2880, 1620), ==, 16);
    qtest_writel(qts, ISP + 0xf071c, ((1050 << 14) + 810) / 1620);
    g_assert_cmpuint(wide_frames(qts, &t41lqw, 2880, 1620), ==, 0);
    qtest_writel(qts, ISP + 0xf071c, 1 << 14);
    qtest_writel(qts, T40_ERR_CLR, 0x20);

    wide_clock(qts, t41lqw.sdr, 7);
    g_assert_cmpuint(wide_frames(qts, &t41lqw, 2880, 1620), ==, 0);
    /* a channel scaled down carries the frame's width, not its own */
    g_assert_cmpuint(wide_frames(qts, &t41lqw, 1440, 810), ==, 0);
    wide_clock(qts, t41lqw.sdr, 5);
    g_assert_cmpuint(wide_frames(qts, &t41lqw, 2880, 1620), ==, 16);
    g_assert_cmpuint(wide_frames(qts, &t41lqw, 1440, 810), ==, 16);

    wide_clock(qts, CPM_ISPCDR, 7);
    g_assert_cmpuint(wide_frames(qts, &t41lqw, 64, 64), ==, 0);
    qtest_quit(qts);
}

static void test_t32_core(void)
{
    QTestState *qts = wide_start(&t32w, 2560, 1440);

    /* 150 MHz: 0.92 of a gc4653's 1800 lines at 30 fps */
    wide_clock(qts, CPM_ISPCDR, 7);
    qtest_writel(qts, ISP + 0x80000 + 0x1f0, 0xffffffff);
    g_assert_cmpuint(wide_frames(qts, &t32w, 64, 64), ==, 16);
    g_assert_cmphex(qtest_readl(qts, ISP + t32w.vic_stat) & 0x200, ==, 0);
    /* the MSCA at 133 MHz stops a channel scaled down as well */
    wide_clock(qts, t32w.sdr, 8);
    g_assert_cmpuint(wide_frames(qts, &t32w, 1280, 720), ==, 0);
    wide_clock(qts, t32w.sdr, 7);
    g_assert_cmpuint(wide_frames(qts, &t32w, 1280, 720), ==, 16);
    /* 133 MHz: 1.037, each dropped frame an error in the VIC's status */
    wide_clock(qts, CPM_ISPCDR, 8);
    g_assert_cmpuint(wide_frames(qts, &t32w, 64, 64), ==, 0);
    g_assert_cmphex(qtest_readl(qts, ISP + t32w.vic_stat) & 0x200, ==, 0x200);
    qtest_quit(qts);
}

/*
 * A T32LQ's MSCA at 300 MHz: about 6350 scaled pixels a line from the frame
 * source's scaler and 5350 to an AutoZoom window at the sc4336p's 45000
 * lines a second, a gc4653's 54000 here taking 5/6 of that (in the
 * channel's own block the window's position is +0x00, the ratios +0x10
 * vertical and +0x14 horizontal); a stall raises the ISP's status bit 5
 * and no VIC error
 */
static void test_t32_scaler(void)
{
    QTestState *qts = wide_start(&t32w, 2560, 1440);
    uint32_t chan = ISP + t32w.ch;

    wide_clock(qts, t32w.sdr, 3);
    g_assert_cmpuint(wide_frames(qts, &t32w, 3600, 2000), ==, 16);
    g_assert_cmpuint(wide_frames(qts, &t32w, 3840, 2160), ==, 0);
    g_assert_cmphex(qtest_readl(qts, ISP + t32w.vic_stat) & 0x200, ==, 0);

    qtest_writel(qts, chan, 0);
    qtest_writel(qts, chan + 0x14, 1 << 14);
    qtest_writel(qts, chan + 0x10, ((900 << 14) + 720) / 1440);
    g_assert_cmpuint(wide_frames(qts, &t32w, 2560, 1440), ==, 16);
    qtest_writel(qts, chan + 0x10, ((800 << 14) + 720) / 1440);
    g_assert_cmpuint(wide_frames(qts, &t32w, 2560, 1440), ==, 0);
    qtest_quit(qts);
}

/* The T40's AutoZoom windows: 4227 pixels a line at 200 MHz */
static void test_t40_window(void)
{
    QTestState *qts = t40_start();

    t40_clock(qts, 5);
    qtest_writel(qts, ISP + 0x80, 2560 << 16 | 1440);
    qtest_writel(qts, ISP + 0x160a0, 0);
    qtest_writel(qts, ISP + 0x160a4, 2560 << 16 | 880);
    g_assert_cmpuint(t40_frames(qts, 2560, 1440), ==, 16);
    qtest_writel(qts, ISP + 0x160a4, 2560 << 16 | 860);
    g_assert_cmpuint(t40_frames(qts, 2560, 1440), ==, 0);
    g_assert_cmphex(qtest_readl(qts, T40_ERR), ==, 0x20);
    qtest_quit(qts);
}

/*
 * A T40NN's core (an imx307's 33750 lines a second over 1920 pixels; the
 * MPLL here 1200 MHz): every other frame at 70.6 MHz (0.918), none at 66.7
 * (0.972) with the overflow alone, the VIC's FIFO overflowing too at 63.2
 * (1.025), and at 60 (1.08) nothing from the core but that
 */
static void test_t40nn_core(void)
{
    QTestState *qts = t40_start_as("t40nn", "imx307", 30, 1920, 1080);
    uint32_t vic = ISP + 0x80000 + 0x1e0;

    t40_clock(qts, 16);
    g_assert_cmpuint(t40_frames(qts, 64, 64), ==, 8);
    g_assert_cmphex(qtest_readl(qts, T40_ERR), ==, 0x20);
    qtest_writel(qts, T40_ERR_CLR, 0x20);
    t40_clock(qts, 17);
    g_assert_cmpuint(t40_frames(qts, 64, 64), ==, 0);
    g_assert_cmphex(qtest_readl(qts, T40_ERR), ==, 0x20);
    g_assert_cmphex(qtest_readl(qts, vic) & 0x200, ==, 0);
    qtest_writel(qts, T40_ERR_CLR, 0x20);
    t40_clock(qts, 18);
    g_assert_cmpuint(t40_frames(qts, 64, 64), ==, 0);
    g_assert_cmphex(qtest_readl(qts, T40_ERR), ==, 0x20);
    g_assert_cmphex(qtest_readl(qts, vic) & 0x200, ==, 0x200);
    qtest_writel(qts, T40_ERR_CLR, 0x20);
    t40_clock(qts, 19);
    g_assert_cmpuint(t40_frames(qts, 64, 64), ==, 0);
    g_assert_cmphex(qtest_readl(qts, T40_ERR), ==, 0);
    g_assert_cmphex(qtest_readl(qts, vic) & 0x200, ==, 0x200);
    qtest_quit(qts);
}

/*
 * A T40NN's MSCA at 200 MHz (an imx307's 33750 lines a second): 6051 scaled
 * pixels a line from the frame source's scaler, 6867 to an AutoZoom window;
 * at 120 MHz (the qtest's MPLL is 1200) 3745 scaled
 */
static void test_t40nn_scaler(void)
{
    QTestState *qts = t40_start_as("t40nn", "imx307", 30, 1920, 1080);

    t40_clock(qts, 5);
    g_assert_cmpuint(t40_frames(qts, 3360, 1890), ==, 16);
    g_assert_cmpuint(t40_frames(qts, 3456, 1944), ==, 0);
    g_assert_cmphex(qtest_readl(qts, T40_ERR), ==, 0x20);
    qtest_writel(qts, T40_ERR_CLR, 0x20);

    qtest_writel(qts, ISP + 0x160a0, 0);
    qtest_writel(qts, ISP + 0x160a4, 1920 << 16 | 304);
    g_assert_cmpuint(t40_frames(qts, 1920, 1080), ==, 16);
    qtest_writel(qts, ISP + 0x160a4, 1920 << 16 | 300);
    g_assert_cmpuint(t40_frames(qts, 1920, 1080), ==, 0);
    qtest_writel(qts, T40_ERR_CLR, 0x20);

    t40_clock(qts, 9);
    qtest_writel(qts, ISP + 0x160a4, 1920 << 16 | 1080);
    g_assert_cmpuint(t40_frames(qts, 2640, 1485), ==, 16);
    g_assert_cmpuint(t40_frames(qts, 2736, 1539), ==, 0);
    qtest_quit(qts);
}

/*
 * The T30's core drops frames silently, none through an interrupt: a
 * T30X's sc4236 at 48000 lines a second, 2048 pixels wide, kept at 111
 * MHz (0.885) and lost at 100 (0.983); a 1920 wide frame at 100 MHz
 * (0.922) loses every other one. The T20's, a jxf23's 33750 lines a second
 * at 1920 pixels, keeps its frames at 76.9 MHz (0.843) and 73 % of them at
 * 71.4 (0.907)
 */
#define CORE            (ISP + 0x80000)
#define DS1             (CORE + 0xc00)
#define BANK(n)         (0x02000000 + (n) * 0x100000)

static QTestState *apical_start(const char *machine, const char *model,
                                uint32_t width)
{
    QTestState *qts = qtest_initf("-machine %s -device image-sensor,"
                                  "mclk-gate=off,model=%s,"
                                  "bus=i2c0,fps=25,motion=off", machine,
                                  model);

    frame_ns = 40000000;
    qtest_writel(qts, CPM_CLKGR0, 0);
    qtest_writel(qts, CORE + 0x10, width);
    qtest_writel(qts, CORE + 0x14, 4);
    for (int i = 0; i < 3; i++) {
        qtest_writel(qts, DS1 + 8 + i * 4, BANK(i));
    }
    qtest_writel(qts, DS1 + 0x1c, 2);
    qtest_writel(qts, DS1 + 0x20, width * 2);
    qtest_writel(qts, DS1 + 0x04, 4 << 16 | width);
    qtest_writel(qts, DS1, 6 | 1u << 9);
    qtest_writel(qts, DS1 + 0x24, 2);
    return qts;
}

/* The frames the writer got in 20, the ISP clock MPLL over a divider */
static unsigned apical_frames(QTestState *qts, uint32_t mpll_reg,
                              unsigned div)
{
    qtest_writel(qts, CPM_CPMPCR, mpll_reg);
    qtest_writel(qts, CPM_ISPCDR, 1u << 30 | 1u << 29 | div);
    qtest_writel(qts, ISP, 1);
    qtest_clock_step(qts, frame_ns * 2);
    uint32_t before = qtest_readl(qts, DS1 + 0x30) & 0xffff;

    qtest_clock_step(qts, frame_ns * 20);
    return (qtest_readl(qts, DS1 + 0x30) & 0xffff) - before;
}

/* 24 MHz * 2 * (124 + 1) / (5 + 1): 1000 MHz, the T30's format; the T20's */
#define PLL_1000        (124u << 20 | 5u << 14 | 1)
#define PLL_1000_T20    (125u << 20 | 3u << 14 | 1u << 11 | 1u << 8 | 1)

static void test_t30_core(void)
{
    QTestState *qts = apical_start("ingenic-t30", "sc4236", 2048);

    g_assert_cmpuint(apical_frames(qts, PLL_1000, 8), ==, 20);
    qtest_quit(qts);
    qts = apical_start("ingenic-t30", "sc4236", 2048);
    g_assert_cmpuint(apical_frames(qts, PLL_1000, 9), ==, 0);
    qtest_quit(qts);
    qts = apical_start("ingenic-t30", "sc4236", 1920);
    g_assert_cmpuint(apical_frames(qts, PLL_1000, 9), ==, 10);
    qtest_quit(qts);
}

/*
 * A T30X's sc4236 at 15 fps (3200 lines at the 48000 a second of its
 * 2500 clock mode, measured: the ISP's frame interrupt came 14.97 times a
 * second): the frames come at the frame length the driver wrote, not at
 * the model's fps, which only caps them
 */
static void test_t30_frame_rate(void)
{
    static const SensorReg mode[] = {
        { 0x36e9, 0x02 }, { 0x36ea, 0x36 }, { 0x36eb, 0x06 },
        { 0x36ec, 0x0e }, { 0x36ed, 0x03 }, { 0x36f9, 0x01 },
        { 0x36fa, 0x8a }, { 0x36fb, 0x00 }, { 0x320c, 0x09 },
        { 0x320d, 0xc4 },
    };
    static const SensorReg vts_15[] = { { 0x320e, 0x0c }, { 0x320f, 0x80 } };
    static const SensorReg vts_25[] = { { 0x320e, 0x07 }, { 0x320f, 0x80 } };
    static const SensorReg vts_30[] = { { 0x320e, 0x06 }, { 0x320f, 0x40 } };
    QTestState *qts = apical_start("ingenic-t30", "sc4236", 2048);

    /* nothing written: the model's 25 */
    g_assert_cmpuint(apical_frames(qts, PLL_1000, 8), ==, 20);
    sensor_write(qts, 0x30, true, mode, ARRAY_SIZE(mode));
    sensor_write(qts, 0x30, true, vts_25, ARRAY_SIZE(vts_25));
    g_assert_cmpuint(apical_frames(qts, PLL_1000, 8), ==, 20);
    /* 30 fps asked of a sensor the model runs at 25 */
    sensor_write(qts, 0x30, true, vts_30, ARRAY_SIZE(vts_30));
    g_assert_cmpuint(apical_frames(qts, PLL_1000, 8), ==, 20);
    /* 15: 12 frames in the 20 frame times of 25 */
    sensor_write(qts, 0x30, true, vts_15, ARRAY_SIZE(vts_15));
    g_assert_cmpuint(apical_frames(qts, PLL_1000, 8), >=, 11);
    g_assert_cmpuint(apical_frames(qts, PLL_1000, 8), <=, 13);
    qtest_quit(qts);
}

/*
 * The frame length a driver writes sets the frame rate on the T31, T23, T40
 * and T41 too. Each sensor's mode and frame lengths are what a board's
 * raptor wrote at its default and at fps = 15 (T31 gc2053 1181 and 2363
 * lines at 1100, T23 sc2336 1440 and 2400 at 2250, T40 imx307 1125 and 2250
 * at 4400, T41 gc5603 1750 and 3500 at 1192, gc4023 1875 and 3375 at 1200,
 * T21 ov2735b 1595 and 1899 in its two modes, T23 jxh63p 750 and 1500 at 960),
 * the frames channel 0 puts out in 24 frame times of 30 counted
 */
static unsigned ch0_frames(QTestState *qts, uint32_t w, uint32_t h)
{
    uint32_t base = ISP + part->ch;
    unsigned got = 0;

    qtest_writel(qts, ISP + part->ch_en, 1);
    qtest_writel(qts, base + part->size, w << 16 | h);
    qtest_writel(qts, base + part->y_stride, w);
    qtest_writel(qts, base + part->uv_stride, w);
    qtest_clock_step(qts, 3 * frame_ns);
    for (int i = 0; i < 24; i++) {
        qtest_writel(qts, base + part->y, BIG_Y);
        qtest_writel(qts, base + part->uv, BIG_UV);
        qtest_clock_step(qts, frame_ns);
        if (!(qtest_readl(qts, base + part->done) & 1)) {
            qtest_readl(qts, base + part->done_y);
            got++;
        }
    }
    return got;
}

#define frames_between(count, lo, hi) do { \
        unsigned n_ = (count); \
        g_assert_cmpuint(n_, >=, lo); \
        g_assert_cmpuint(n_, <=, hi); \
    } while (0)

static void test_vts_frame_rate(void)
{
    static const SensorReg gc_mode[] = {
        { 0xfe, 0 }, { 0x05, 0x04 }, { 0x06, 0x4c }, { 0xf6, 0x44 },
        { 0xf7, 0x01 }, { 0xf8, 0x68 }, { 0xf9, 0x40 },
    };
    static const SensorReg gc_30[] = { { 0x41, 0x04 }, { 0x42, 0x9d } };
    static const SensorReg gc_15[] = { { 0x41, 0x09 }, { 0x42, 0x3b } };
    static const SensorReg sc_mode[] = {
        { 0x36e9, 0x53 }, { 0x36ea, 0x09 }, { 0x36eb, 0x0c },
        { 0x36ec, 0x1c }, { 0x36ed, 0x28 }, { 0x320c, 0x08 },
        { 0x320d, 0xca }, { 0x0100, 0x01 },
    };
    static const SensorReg sc_25[] = { { 0x320e, 0x05 }, { 0x320f, 0xa0 } };
    static const SensorReg sc_15[] = { { 0x320e, 0x09 }, { 0x320f, 0x60 } };
    static const SensorReg imx_mode[] = {
        { 0x3009, 0x12 }, { 0x301d, 0x11 }, { 0x301c, 0x30 },
    };
    static const SensorReg imx_30[] = { { 0x3019, 0x04 }, { 0x3018, 0x65 } };
    static const SensorReg imx_15[] = { { 0x3019, 0x08 }, { 0x3018, 0xca } };
    static const SensorReg gc56_hts[] = { { 0x0342, 0x04 }, { 0x0343, 0xa8 } };
    static const SensorReg gc56_30[] = { { 0x0340, 0x06 }, { 0x0341, 0xd6 } };
    static const SensorReg gc56_15[] = { { 0x0340, 0x0d }, { 0x0341, 0xac } };
    static const SensorReg gc40_hts[] = { { 0x0342, 0x04 }, { 0x0343, 0xb0 } };
    static const SensorReg gc40_20[] = { { 0x0340, 0x07 }, { 0x0341, 0x53 } };
    static const SensorReg gc40_11[] = { { 0x0340, 0x0d }, { 0x0341, 0x2f } };
    static const SensorReg ov27_page0[] = { { 0xfd, 0x00 }, { 0x2f, 0x10 } };
    static const SensorReg ov27_25[] = { { 0xfd, 0x01 }, { 0x0e, 0x06 },
                                         { 0x0f, 0x3b } };
    static const SensorReg ov27_15m[] = { { 0xfd, 0x00 }, { 0x2f, 0x08 } };
    static const SensorReg ov27_15[] = { { 0xfd, 0x01 }, { 0x0e, 0x07 },
                                         { 0x0f, 0x6b } };
    static const SensorReg jxh_mode[] = {
        { 0x0e, 0x11 }, { 0x0f, 0x84 }, { 0x10, 0x24 }, { 0x11, 0x80 },
        { 0x20, 0xc0 }, { 0x21, 0x03 },
    };
    static const SensorReg jxh_30[] = {
        { 0xc0, 0x22 }, { 0xc1, 0xee }, { 0xc2, 0x23 }, { 0xc3, 0x02 },
    };
    static const SensorReg jxh_15[] = {
        { 0xc0, 0x22 }, { 0xc1, 0xdc }, { 0xc2, 0x23 }, { 0xc3, 0x05 },
    };
    static const SensorReg gc46_mode[] = {
        { 0x0324, 0xc8 }, { 0x0326, 0x60 }, { 0x0335, 0x00 },
        { 0x0336, 0x60 }, { 0x0342, 0x05 }, { 0x0343, 0xdc },
    };
    static const SensorReg gc46_25[] = { { 0x0340, 0x07 }, { 0x0341, 0x80 } };
    static const SensorReg gc46_15[] = { { 0x0340, 0x0c }, { 0x0341, 0x80 } };
    QTestState *qts;

    /* a gc4653 keeps its fps here, whatever frame length it is given */
    part = &t31;
    qts = start_on("gc4653", 30);
    qtest_writel(qts, ISP + 0xe0000, 1);
    set_clock(qts, 200);
    sensor_write(qts, 0x29, true, gc46_mode, ARRAY_SIZE(gc46_mode));
    sensor_write(qts, 0x29, true, gc46_25, ARRAY_SIZE(gc46_25));
    frames_between(ch0_frames(qts, 128, 64), 23, 24);
    sensor_write(qts, 0x29, true, gc46_15, ARRAY_SIZE(gc46_15));
    frames_between(ch0_frames(qts, 128, 64), 23, 24);
    qtest_quit(qts);

    qts = start_on("gc2053", 30);
    qtest_writel(qts, ISP + 0xe0000, 1);
    set_clock(qts, 200);
    sensor_write(qts, 0x37, false, gc_mode, ARRAY_SIZE(gc_mode));
    sensor_write(qts, 0x37, false, gc_30, ARRAY_SIZE(gc_30));
    frames_between(ch0_frames(qts, 128, 64), 23, 99);
    sensor_write(qts, 0x37, false, gc_15, ARRAY_SIZE(gc_15));
    frames_between(ch0_frames(qts, 128, 64), 11, 13);
    qtest_quit(qts);

    part = &t21;
    qts = start_on("ov2735b", 25);
    qtest_writel(qts, ISP + part->vic, 1);
    set_clock(qts, 200);
    sensor_write(qts, 0x3c, false, ov27_page0, ARRAY_SIZE(ov27_page0));
    sensor_write(qts, 0x3c, false, ov27_25, ARRAY_SIZE(ov27_25));
    frames_between(ch0_frames(qts, 128, 64), 23, 25);
    sensor_write(qts, 0x3c, false, ov27_15m, ARRAY_SIZE(ov27_15m));
    sensor_write(qts, 0x3c, false, ov27_15, ARRAY_SIZE(ov27_15));
    /* 28485 / 1899: 15 of the 25 */
    frames_between(ch0_frames(qts, 128, 64), 14, 15);
    qtest_quit(qts);

    /* a jxh63p's 750 lines at 25250 a second is 33.7 fps, past the 40 here */
    part = &t23;
    qts = start_on("jxh63p", 40);
    qtest_writel(qts, ISP + part->vic, 1);
    set_clock(qts, 200);
    sensor_write(qts, 0x40, false, jxh_mode, ARRAY_SIZE(jxh_mode));
    sensor_write(qts, 0x40, false, jxh_30, ARRAY_SIZE(jxh_30));
    frames_between(ch0_frames(qts, 128, 64), 19, 21);
    sensor_write(qts, 0x40, false, jxh_15, ARRAY_SIZE(jxh_15));
    frames_between(ch0_frames(qts, 128, 64), 9, 11);
    qtest_quit(qts);

    part = &t23;
    qts = start_on("sc2336", 30);
    qtest_writel(qts, ISP + part->vic, 1);
    set_clock(qts, 200);
    sensor_write(qts, 0x30, true, sc_mode, ARRAY_SIZE(sc_mode));
    sensor_write(qts, 0x30, true, sc_25, ARRAY_SIZE(sc_25));
    /* 36000 / 1440: 25 of the 30 */
    frames_between(ch0_frames(qts, 128, 64), 19, 21);
    sensor_write(qts, 0x30, true, sc_15, ARRAY_SIZE(sc_15));
    frames_between(ch0_frames(qts, 128, 64), 11, 13);
    qtest_quit(qts);
    part = &t31;

    qts = t40_start_as("t40nn", "imx307", 30, 1920, 1080);
    t40_clock(qts, 5);
    sensor_write(qts, 0x1a, true, imx_mode, ARRAY_SIZE(imx_mode));
    sensor_write(qts, 0x1a, true, imx_30, ARRAY_SIZE(imx_30));
    frames_between(t40_frames(qts, 64, 64), 16, 16);
    sensor_write(qts, 0x1a, true, imx_15, ARRAY_SIZE(imx_15));
    frames_between(t40_frames(qts, 64, 64), 7, 9);
    qtest_quit(qts);

    qts = wide_start(&t41lqw, 2880, 1620);
    wide_clock(qts, CPM_ISPCDR, 4);
    wide_clock(qts, t41lqw.sdr, 3);
    sensor_write(qts, 0x31, true, gc56_hts, ARRAY_SIZE(gc56_hts));
    sensor_write(qts, 0x31, true, gc56_30, ARRAY_SIZE(gc56_30));
    frames_between(wide_frames(qts, &t41lqw, 64, 64), 16, 16);
    sensor_write(qts, 0x31, true, gc56_15, ARRAY_SIZE(gc56_15));
    frames_between(wide_frames(qts, &t41lqw, 64, 64), 7, 9);
    qtest_quit(qts);

    /* the driver's 20 fps, and the 11.1 its 15 fps frame length gives */
    qts = wide_start(&t41w, 2560, 1440);
    wide_clock(qts, CPM_ISPCDR, 4);
    wide_clock(qts, t41w.sdr, 3);
    sensor_write(qts, 0x29, true, gc40_hts, ARRAY_SIZE(gc40_hts));
    sensor_write(qts, 0x29, true, gc40_20, ARRAY_SIZE(gc40_20));
    frames_between(wide_frames(qts, &t41w, 64, 64), 10, 11);
    sensor_write(qts, 0x29, true, gc40_11, ARRAY_SIZE(gc40_11));
    frames_between(wide_frames(qts, &t41w, 64, 64), 5, 6);
    qtest_quit(qts);
}

static void test_t20_core(void)
{
    QTestState *qts = apical_start("ingenic-t20", "jxf23", 1920);

    g_assert_cmpuint(apical_frames(qts, PLL_1000_T20, 12), ==, 20);
    qtest_quit(qts);
    qts = apical_start("ingenic-t20", "jxf23", 1920);
    /* 73 %: 14 or 15 of 20, by where the count starts */
    g_assert_cmpuint(apical_frames(qts, PLL_1000_T20, 13), >=, 14);
    g_assert_cmpuint(apical_frames(qts, PLL_1000_T20, 13), <=, 15);
    qtest_quit(qts);
}

/*
 * A T20X's jxf23 under raptor: 1350 lines of 1280 at 25 fps (33750 lines a
 * second, 25.01 frames a second on the board), 2250 at fps = 15 (15.02)
 */
static void test_t20_frame_rate(void)
{
    static const SensorReg mode[] = {
        { 0x0e, 0x11 }, { 0x0f, 0x14 }, { 0x10, 0x48 }, { 0x11, 0x80 },
        { 0x12, 0x00 }, { 0x21, 0x05 }, { 0x20, 0x00 },
    };
    static const SensorReg vts_25[] = { { 0x23, 0x05 }, { 0x22, 0x46 } };
    static const SensorReg vts_15[] = { { 0x23, 0x08 }, { 0x22, 0xca } };
    QTestState *qts = apical_start("ingenic-t20", "jxf23", 1920);

    sensor_write(qts, 0x40, false, mode, ARRAY_SIZE(mode));
    sensor_write(qts, 0x40, false, vts_25, ARRAY_SIZE(vts_25));
    g_assert_cmpuint(apical_frames(qts, PLL_1000_T20, 12), ==, 20);
    sensor_write(qts, 0x40, false, vts_15, ARRAY_SIZE(vts_15));
    g_assert_cmpuint(apical_frames(qts, PLL_1000_T20, 12), >=, 11);
    g_assert_cmpuint(apical_frames(qts, PLL_1000_T20, 12), <=, 13);
    qtest_quit(qts);
}

/*
 * A T10L's ov9712 under raptor: 995 lines of 1688 at 25 fps (24875 lines a
 * second, 24.96 frames a second on the board), 1658 at fps = 15 (15.02)
 */
static void test_t10_frame_rate(void)
{
    static const SensorReg mode[] = {
        { 0x11, 0x01 }, { 0x5c, 0x52 }, { 0x2b, 0x06 }, { 0x2a, 0x98 },
    };
    static const SensorReg vts_25[] = { { 0x3e, 0x03 }, { 0x3d, 0xe3 } };
    static const SensorReg vts_15[] = { { 0x3e, 0x06 }, { 0x3d, 0x7a } };
    QTestState *qts = apical_start("ingenic-t10", "ov9712", 1280);

    qtest_writel(qts, ISP + 0x20, 1);
    sensor_write(qts, 0x30, false, mode, ARRAY_SIZE(mode));
    sensor_write(qts, 0x30, false, vts_25, ARRAY_SIZE(vts_25));
    g_assert_cmpuint(apical_frames(qts, PLL_1000_T20, 12), ==, 20);
    sensor_write(qts, 0x30, false, vts_15, ARRAY_SIZE(vts_15));
    g_assert_cmpuint(apical_frames(qts, PLL_1000_T20, 12), >=, 11);
    g_assert_cmpuint(apical_frames(qts, PLL_1000_T20, 12), <=, 13);
    qtest_quit(qts);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    qtest_add_func("ingenic-isp-zoom/fcrop", test_fcrop);
    qtest_add_func("ingenic-isp-zoom/chan-crop", test_chan_crop);
    qtest_add_func("ingenic-isp-zoom/scaler-load", test_scaler_load);
    qtest_add_func("ingenic-isp-zoom/window-load", test_window_load);
    qtest_add_func("ingenic-isp-zoom/line-rate", test_line_rate);
    qtest_add_func("ingenic-isp-zoom/line-time", test_line_time);
    qtest_add_func("ingenic-isp-zoom/unscaled", test_unscaled);
    qtest_add_func("ingenic-isp-zoom/t31-input", test_t31_input);
    qtest_add_func("ingenic-isp-zoom/t21-input", test_t21_input);
    qtest_add_func("ingenic-isp-zoom/t21-load", test_t21_load);
    qtest_add_func("ingenic-isp-zoom/t23-load", test_t23_load);
    qtest_add_func("ingenic-isp-zoom/t23-low", test_t23_low);
    qtest_add_func("ingenic-isp-zoom/t40-core", test_t40_core);
    qtest_add_func("ingenic-isp-zoom/t40-scaler", test_t40_scaler);
    qtest_add_func("ingenic-isp-zoom/t40-window", test_t40_window);
    qtest_add_func("ingenic-isp-zoom/t40nn-core", test_t40nn_core);
    qtest_add_func("ingenic-isp-zoom/t40nn-scaler", test_t40nn_scaler);
    qtest_add_func("ingenic-isp-zoom/t41-core", test_t41_core);
    qtest_add_func("ingenic-isp-zoom/t41-scaler", test_t41_scaler);
    qtest_add_func("ingenic-isp-zoom/t41lq-scaler", test_t41lq_scaler);
    qtest_add_func("ingenic-isp-zoom/t32-core", test_t32_core);
    qtest_add_func("ingenic-isp-zoom/t32-scaler", test_t32_scaler);
    qtest_add_func("ingenic-isp-zoom/t30-core", test_t30_core);
    qtest_add_func("ingenic-isp-zoom/t30-frame-rate", test_t30_frame_rate);
    qtest_add_func("ingenic-isp-zoom/vts-frame-rate", test_vts_frame_rate);
    qtest_add_func("ingenic-isp-zoom/t20-core", test_t20_core);
    qtest_add_func("ingenic-isp-zoom/t20-frame-rate", test_t20_frame_rate);
    qtest_add_func("ingenic-isp-zoom/t10-frame-rate", test_t10_frame_rate);
    return g_test_run();
}
