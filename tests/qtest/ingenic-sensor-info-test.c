/*
 * QTest testcase for the image sensors' information overlay ("info"): the
 * text, read back from a T20 ISP's 640x360 picture with the font it is
 * drawn in, says the machine, the sensor's mode, the measured frame rate,
 * the exposure and gain the guest writes over I2C, and the frame's number.
 * Outside its box, which is centred on the colour bars' edge with the ramp at
 * every size it fits in there, and with the overlay off, the picture is the
 * one without it, and the AE's histogram is the same either way. The box
 * stands still while the numbers change. The text reads the same over a white
 * picture, from a mirrored and an upside-down input (a T40's second and third
 * sensor), from one that is both (input 3, on a T23) and from a machine saved
 * and loaded. A long pause is not in the frame rate, and a machine that is no
 * known part names the family it is of.
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "libqtest.h"
#include "qobject/qdict.h"
#include "../../ui/vgafont.c"

#define ISP             0x13300000
#define CPM_CLKGR0      0x10000020
#define I2C0            0x10050000
#define T20_CORE        (ISP + 0x80000)
#define T20_WR          (T20_CORE + 0xb00)
#define T20_WR_UV       (T20_WR + 0x80)
#define T20_HIST        (T20_CORE + 0x10000)
#define T30_NCU         0x13090000
#define T30_SCALER      0x130b0000
#define T40_VIC(n)      (ISP + 0x80000 + (n) * 0x10000)
#define T40_MDMA        0x300
#define T23_VIC         (ISP + 0xe0000)
#define BUF             0x00400000
#define W               640
#define H               360
#define SIZE            (W * H * 3 / 2)
#define FRAME_NS        40000000        /* fps=25 */
#define SECOND_NS       1000000000

/* the box at this size, 45 columns and a border, and its text's left */
#define BOX_W           (46 * FONT_WIDTH)
#define BOX_X           ((W - BOX_W) / 2)
#define TEXT            (BOX_X + FONT_WIDTH / 2)
#define TAB             (TEXT + 32 * FONT_WIDTH)
#define BARS_H          (H * 2 / 3)
/* its height with @n lines below the name; its top, whatever their number */
#define BOX_H(n)        ((3 + (n)) * FONT_HEIGHT + FONT_WIDTH)
#define BOX_Y           (BARS_H - BOX_H(3) / 2)

static const char args[] = "-machine ingenic-t20 -device image-sensor,"
                           "mclk-gate=off,id=sens,bus=i2c0,fps=25,motion=off,"
                           "model=sc2336";

static void frame(QTestState *qts, uint8_t *pic)
{
    qtest_clock_step(qts, FRAME_NS);
    qtest_memread(qts, BUF, pic, SIZE);
}

static void sc_write(QTestState *qts, uint16_t reg, uint8_t val)
{
    qtest_writel(qts, I2C0 + 0x6c, 0);
    qtest_writel(qts, I2C0 + 0x04, 0x30);
    qtest_writel(qts, I2C0 + 0x6c, 1);
    qtest_writel(qts, I2C0 + 0x10, reg >> 8);
    qtest_writel(qts, I2C0 + 0x10, reg & 0xff);
    qtest_writel(qts, I2C0 + 0x10, 0x200 | val);
}

/*
 * The ISP takes a frame's picture half its period after its start. From here
 * the frames start 10 ms after each of frame()'s calls, so that one call has
 * the start and the picture of the same frame.
 */
static void stream(QTestState *qts, int w, int h)
{
    qtest_writel(qts, CPM_CLKGR0, 0);
    qtest_writel(qts, T20_CORE + 0x10, w);
    qtest_writel(qts, T20_CORE + 0x14, h);
    for (int i = 0; i < 225; i += 4) {
        qtest_writel(qts, T20_CORE + 0x1e00 + i, 0x01010101);   /* AE */
    }
    qtest_writel(qts, T20_CORE + 0x80, 11 | 9 << 16);   /* slots: AE, AWB */
    qtest_writel(qts, T20_WR, 13 | 1 << 9);             /* NV12, on */
    qtest_writel(qts, T20_WR + 4, h << 16 | w);
    qtest_writel(qts, T20_WR + 8, BUF);
    qtest_writel(qts, T20_WR + 0x20, w);
    qtest_writel(qts, T20_WR + 0x24, 2);
    qtest_writel(qts, T20_WR_UV, 1 << 9);
    qtest_writel(qts, T20_WR_UV + 4, h / 2 << 16 | w);
    qtest_writel(qts, T20_WR_UV + 8, BUF + w * h);
    qtest_writel(qts, T20_WR_UV + 0x20, w);
    qtest_writel(qts, T20_WR_UV + 0x24, 2);
    sc_write(qts, 0x0100, 1);                           /* streaming */
    qtest_writel(qts, ISP, 1);                          /* VIC start */
    qtest_clock_step(qts, FRAME_NS * 2 - FRAME_NS / 4);
}

static QTestState *start_size(const char *extra, int w, int h)
{
    QTestState *qts = qtest_initf("%s%s", args, extra);

    stream(qts, w, h);
    return qts;
}

static QTestState *start(const char *extra)
{
    return start_size(extra, W, H);
}

static void set_info(QTestState *qts, bool on)
{
    qtest_qmp_assert_success(qts, "{ 'execute': 'qom-set', 'arguments': "
                             "{ 'path': '/machine/peripheral/sens', "
                             "'property': 'info', 'value': %i } }", on);
}

/* 300 lines, in halves, and the gain's code: 0x00 1x, 0x08 2x */
static void expose(QTestState *qts, uint8_t gain)
{
    sc_write(qts, 0x3e01, 600 >> 4);
    sc_write(qts, 0x3e02, (600 & 0xf) << 4);
    sc_write(qts, 0x3e07, 0x80);
    sc_write(qts, 0x3e09, gain);
    qtest_clock_step(qts, FRAME_NS * 6);
}

/* The character at (@x, @y), each of the font's pixels @size wide */
static char glyph(const uint8_t *pic, int x, int y, int size)
{
    uint8_t rows[FONT_HEIGHT] = { 0 };

    for (int r = 0; r < FONT_HEIGHT; r++) {
        for (int c = 0; c < FONT_WIDTH; c++) {
            uint8_t v = pic[(y + r * size) * W + x + c * size];

            if (v != 16) {
                g_assert_cmpuint(v, ==, 235);
            }
            rows[r] = rows[r] << 1 | (v == 235);
        }
    }
    for (int c = ' '; c < 0x7f; c++) {
        if (!memcmp(rows, vgafont16 + c * FONT_HEIGHT, FONT_HEIGHT)) {
            return c;
        }
    }
    g_assert_not_reached();
}

/* The text at (@x, @y) begins with @want */
static void text(const uint8_t *pic, int x, int y, int size, const char *want)
{
    g_autofree char *got = g_strdup(want);

    for (int i = 0; got[i]; i++) {
        got[i] = glyph(pic, x + i * size * FONT_WIDTH, y, size);
    }
    g_assert_cmpstr(got, ==, want);
}

/* A line of the smallest text at *@y, which goes on to the next */
static void line(const uint8_t *pic, int *y, const char *want)
{
    text(pic, TEXT, *y, 1, want);
    *y += FONT_HEIGHT;
}

/*
 * The lines that are always there, of a box whose top is @top: the name, the
 * mode and the frame's number, in *@frame
 */
static int head_at(const uint8_t *pic, int top, const char *soc,
                   const char *mode, unsigned *frame)
{
    int y = top + FONT_WIDTH / 2;
    char num[8] = "";

    text(pic, TEXT, y, 3, "Ingenic");
    /* on the same line, two columns on */
    text(pic, TEXT + (7 * 3 + 2) * FONT_WIDTH, y + 12, 2, soc);
    y += 3 * FONT_HEIGHT;
    text(pic, TAB, y, 1, "frame ");
    for (int i = 0; i < 7; i++) {
        num[i] = glyph(pic, TAB + (6 + i) * FONT_WIDTH, y, 1);
    }
    *frame = g_ascii_strtoull(num, NULL, 10);
    line(pic, &y, mode);
    return y;
}

/* The box ends below @n lines */
static void lines_are(const uint8_t *pic, int n)
{
    const uint8_t *end = pic + (BOX_Y + BOX_H(n)) * W + BOX_X + BOX_W - 1;

    g_assert_cmpuint(*(end - W), ==, 16);
    g_assert_cmpuint(*end, !=, 16);
}

static int head(const uint8_t *pic, int n, unsigned *frame)
{
    lines_are(pic, n);
    return head_at(pic, BOX_Y, "T20X", "sc2336 640x360 25 fps  ", frame);
}

static void test_text(void)
{
    QTestState *qts = start(",info=on");
    g_autofree uint8_t *pic = g_malloc(SIZE);
    unsigned n, n1;
    int y;

    /* no second measured yet, no exposure written: neither line is there */
    frame(qts, pic);
    head(pic, 1, &n);
    g_assert_cmpuint(n, >, 0);
    frame(qts, pic);
    head(pic, 1, &n1);
    g_assert_cmpuint(n1, ==, n + 1);

    qtest_clock_step(qts, SECOND_NS);
    expose(qts, 0x00);
    frame(qts, pic);
    y = head(pic, 3, &n1);
    g_assert_cmpuint(n1, ==, n + 1 + 25 + 6 + 1);
    line(pic, &y, "measured 25.00 fps ");
    /* 1440 lines at 25 fps before the guest writes a mode */
    text(pic, TAB, y, 1, "gain 1.00x ");
    line(pic, &y, "exposure 300 lines 8.33 ms ");

    expose(qts, 0x08);
    frame(qts, pic);
    y = head(pic, 3, &n1) + FONT_HEIGHT;
    text(pic, TAB, y, 1, "gain 2.00x ");
    qtest_quit(qts);
}

/* A T30's core, which goes through a frame in steps, tells the size too */
static void test_t30(void)
{
    QTestState *qts = qtest_init("-machine ingenic-t30 -device image-sensor,"
                                 "mclk-gate=off,id=sens,bus=i2c0,fps=25,"
                                 "motion=off,model=sc2336,info=on");
    g_autofree uint8_t *pic = g_malloc(SIZE);
    unsigned n;

    /* out through the noise reducer, off, and the multi-scaler's channel 0 */
    qtest_writel(qts, CPM_CLKGR0, 0);
    qtest_writel(qts, T20_CORE + 0x10, W);
    qtest_writel(qts, T20_CORE + 0x14, H);
    qtest_writel(qts, T30_NCU + 0x02c, H << 16 | W);
    qtest_writel(qts, T30_NCU + 0x00c, 5);
    qtest_writel(qts, T30_NCU + 0x004, 2);
    qtest_writel(qts, T30_SCALER + 0x100, W << 16 | H);
    qtest_writel(qts, T30_SCALER + 0x180, W);
    qtest_writel(qts, T30_SCALER + 0x198, W);
    qtest_writel(qts, T30_SCALER + 0x004, 1);
    qtest_writel(qts, T30_SCALER + 0x16c, BUF);
    qtest_writel(qts, T30_SCALER + 0x184, BUF + W * H);
    qtest_writel(qts, ISP, 1);                          /* VIC start */
    frame(qts, pic);
    head_at(pic, BOX_Y, "T30X", "sc2336 640x360 25 fps  ", &n);
    g_assert_cmpuint(n, >, 0);
    qtest_quit(qts);
}

/*
 * Without "fps" the registers give the rate, above 30 too: an SC4336P's 45000
 * lines a second, 1500 and 750 to a frame
 */
static void test_rate(void)
{
    QTestState *qts = qtest_init("-machine ingenic-t20 -device image-sensor,"
                                 "mclk-gate=off,id=sens,bus=i2c0,motion=off,"
                                 "model=sc4336p,info=on");
    g_autofree uint8_t *pic = g_malloc(SIZE);
    unsigned n;
    int y;

    stream(qts, W, H);
    sc_write(qts, 0x36e9, 0x53);
    sc_write(qts, 0x320c, 2800 >> 8);
    sc_write(qts, 0x320d, 2800 & 0xff);
    for (int fps = 30; fps <= 60; fps += 30) {
        g_autofree char *mode = g_strdup_printf("sc4336p 640x360 %d fps  ",
                                                fps);
        g_autofree char *rate = g_strdup_printf("measured %d.00 fps ", fps);

        sc_write(qts, 0x320e, 45000 / fps >> 8);
        sc_write(qts, 0x320f, 45000 / fps & 0xff);
        qtest_clock_step(qts, 3ll * SECOND_NS);
        qtest_memread(qts, BUF, pic, SIZE);
        y = head_at(pic, BOX_Y, "T20X", mode, &n);
        line(pic, &y, rate);
    }
    qtest_quit(qts);
}

/* @on is @off but in the box at (@x0, @y0), up to (@x1, @y1) */
static void check_box(const uint8_t *on, const uint8_t *off, int w, int h,
                      int x0, int y0, int x1, int y1)
{
    for (int y = 0; y < h * 3 / 2; y++) {
        const uint8_t *a = on + y * w, *b = off + y * w;
        int row = y < h ? y : (y - h) * 2;

        if (row < y0 || row >= y1) {
            g_assert_cmpmem(a, w, b, w);
            continue;
        }
        g_assert_cmpmem(a, x0, b, x0);
        g_assert_cmpmem(a + x1, w - x1, b + x1, w - x1);
        for (int x = x0; x < x1; x++) {
            if (y >= h) {
                g_assert_cmpuint(a[x], ==, 128);
            } else if (a[x] != 235) {
                g_assert_cmpuint(a[x], ==, 16);
            }
        }
    }
}

static void hist_read(QTestState *qts, uint32_t *hist)
{
    for (int i = 0; i < 256; i++) {
        hist[i] = qtest_readl(qts, T20_HIST + i * 4);
    }
}

/* Switched while the machine runs: the box alone comes and goes */
static void test_toggle(void)
{
    QTestState *qts = start("");
    g_autofree uint8_t *off = g_malloc(SIZE);
    g_autofree uint8_t *on = g_malloc(SIZE);
    uint32_t hist[256], hist_on[256];
    unsigned n;

    expose(qts, 0x00);
    frame(qts, off);
    hist_read(qts, hist);
    set_info(qts, true);
    frame(qts, on);
    head(on, 2, &n);
    hist_read(qts, hist_on);
    g_assert_cmpmem(hist, sizeof(hist), hist_on, sizeof(hist_on));
    check_box(on, off, W, H, BOX_X, BOX_Y, BOX_X + BOX_W,
              BOX_Y + BOX_H(2));

    set_info(qts, false);
    frame(qts, on);
    g_assert_cmpmem(on, SIZE, off, SIZE);
    qtest_quit(qts);
}

/* The box is where it was when the numbers get longer or shorter */
static void test_still(void)
{
    QTestState *qts = start("");
    g_autofree uint8_t *off = g_malloc(SIZE);
    g_autofree uint8_t *on = g_malloc(SIZE);
    unsigned n = 0;

    qtest_clock_step(qts, SECOND_NS);
    expose(qts, 0x00);
    frame(qts, off);
    set_info(qts, true);
    /* 2 to 3 digits of the frame's number, 1x to 2x, 300 lines to 7.5 */
    for (int i = 0; n < 110; i++) {
        if (i == 5) {
            sc_write(qts, 0x3e09, 0x08);
        } else if (i == 10) {
            sc_write(qts, 0x3e01, 0);
            sc_write(qts, 0x3e02, 0xf0);
        }
        frame(qts, on);
        head(on, 3, &n);
        /* the picture's exposure moves with the guest's: the box's edges */
        for (int y = BOX_Y; y < BOX_Y + BOX_H(3); y++) {
            g_assert_cmpuint(on[y * W + BOX_X], ==, 16);
            g_assert_cmpuint(on[y * W + BOX_X + BOX_W - 1], ==, 16);
            if (i < 5) {
                g_assert_cmpmem(on + y * W, BOX_X, off + y * W, BOX_X);
                g_assert_cmpmem(on + y * W + BOX_X + BOX_W, BOX_X,
                                off + y * W + BOX_X + BOX_W, BOX_X);
            }
        }
    }
    qtest_quit(qts);
}

/*
 * A pause is not counted in: 20 seconds in standby, then as long with the
 * video input stopped. The rate is left out in it, and after it until the
 * frames of a second give it.
 */
static void test_pause(void)
{
    static const uint8_t pll[] = { 0x53, 0x09, 0x0c, 0x1c, 0x28 };
    QTestState *qts = start(",info=on");
    g_autofree uint8_t *pic = g_malloc(SIZE);
    unsigned n;
    int y;

    qtest_clock_step(qts, SECOND_NS);
    for (int i = 0; i < 2; i++) {
        frame(qts, pic);
        y = head(pic, 2, &n);
        line(pic, &y, "measured 25.00 fps ");

        if (!i) {
            sc_write(qts, 0x0100, 0);
            qtest_clock_step(qts, 20ll * SECOND_NS);
            frame(qts, pic);
            head(pic, 1, &n);
            sc_write(qts, 0x0100, 1);
        } else {
            qtest_writel(qts, ISP, 1 << 2);                 /* VIC stop */
            qtest_clock_step(qts, 20ll * SECOND_NS);
            stream(qts, W, H);
        }
        for (int f = 0; f < 20; f++) {
            frame(qts, pic);
            head(pic, 1, &n);
        }
        qtest_clock_step(qts, FRAME_NS * 10);
    }
    frame(qts, pic);
    y = head(pic, 2, &n);
    line(pic, &y, "measured 25.00 fps ");

    /* a reset starts it again too */
    qtest_system_reset(qts);
    stream(qts, W, H);
    frame(qts, pic);
    head(pic, 1, &n);

    /* frames 1.25 s apart, 45000 lines of 36000 a second, are not a pause */
    for (int i = 0; i < ARRAY_SIZE(pll); i++) {
        sc_write(qts, 0x36e9 + i, pll[i]);
    }
    sc_write(qts, 0x320e, 45000 >> 8);
    sc_write(qts, 0x320f, 45000 & 0xff);
    qtest_clock_step(qts, 10ll * SECOND_NS);
    qtest_memread(qts, BUF, pic, SIZE);
    lines_are(pic, 2);
    y = head_at(pic, BOX_Y, "T20X", "sc2336 640x360 0.8 fps  ", &n);
    line(pic, &y, "measured 0.80 fps ");
    qtest_quit(qts);
}

/* With all of its lines, centred on the bars' edge, at each size */
static void test_sizes(void)
{
    static const struct {
        int w, h;
        int px;                 /* what a font pixel is */
    } size[] = {
        { 3840, 2160, 6 },
        { 1920, 1080, 3 }, { 1280, 720, 2 }, { 1280, 960, 2 },
        { 704, 576, 1 }, { 640, 480, 1 }, { 640, 360, 1 },
        { 368, 156, 1 }, { 720, 1280, 1 },
    };

    for (int i = 0; i < ARRAY_SIZE(size); i++) {
        int w = size[i].w, h = size[i].h, px = size[i].px;
        int x0 = (w - BOX_W * px) / 2;
        int y0 = (h * 2 / 3 - BOX_H(3) * px / 2) & ~1;
        size_t n = w * h * 3 / 2;
        g_autofree uint8_t *off = g_malloc(n);
        g_autofree uint8_t *on = g_malloc(n);
        QTestState *qts = start_size("", w, h);

        qtest_clock_step(qts, SECOND_NS);
        expose(qts, 0x00);
        qtest_clock_step(qts, FRAME_NS);
        qtest_memread(qts, BUF, off, n);
        set_info(qts, true);
        qtest_clock_step(qts, FRAME_NS);
        qtest_memread(qts, BUF, on, n);
        g_assert_cmpint(y0 + BOX_H(3) * px, <=, h);
        g_assert_cmpuint(on[(y0 + 1) * w + x0], ==, 16);
        check_box(on, off, w, h, x0, y0, x0 + BOX_W * px, y0 + BOX_H(3) * px);
        qtest_quit(qts);
    }
}

/*
 * No room for the box around the bars' edge, or for the longest lines: it goes
 * up, whichever lines are there, but not over the stamp, and is cut off at the
 * picture's edges. The name is where it is in a picture that has room, as far
 * as it goes.
 */
static void test_small(void)
{
    static const struct {
        int w, h;
        int x0, y0, x1, y1;
        int lines;              /* below the name */
    } size[] = {
        { 320, 240, 0, 108, 320, 108 + BOX_H(3), 3 },   /* cut in x */
        { 640, 140, BOX_X, 36, BOX_X + BOX_W, 140, 3 },
        { 640, 140, BOX_X, 36, BOX_X + BOX_W, 36 + BOX_H(1), 1 },
        { 640, 96, BOX_X, 10, BOX_X + BOX_W, 96, 3 },   /* in y */
        { 160, 92, 0, 2, 160, 92, 3 },                  /* in both */
        { 240, 1280, 0, 800, 240, 800 + BOX_H(3), 3 },  /* a narrow one */
    };
    g_autofree uint8_t *full = g_malloc(SIZE);
    const int name_h = 3 * FONT_HEIGHT + FONT_WIDTH / 2;
    QTestState *qts = start(",info=on");
    unsigned f;

    qtest_clock_step(qts, SECOND_NS);
    expose(qts, 0x00);
    frame(qts, full);
    head(full, 3, &f);
    qtest_quit(qts);

    for (int i = 0; i < ARRAY_SIZE(size); i++) {
        int w = size[i].w, h = size[i].h, x0 = size[i].x0, y0 = size[i].y0;
        size_t n = w * h * 3 / 2;
        g_autofree uint8_t *off = g_malloc(n);
        g_autofree uint8_t *on = g_malloc(n);

        qts = start_size("", w, h);
        if (size[i].lines == 3) {
            qtest_clock_step(qts, SECOND_NS);
            expose(qts, 0x00);
        }
        qtest_clock_step(qts, FRAME_NS);
        qtest_memread(qts, BUF, off, n);
        set_info(qts, true);
        qtest_clock_step(qts, FRAME_NS);
        qtest_memread(qts, BUF, on, n);
        check_box(on, off, w, h, x0, y0, size[i].x1, size[i].y1);
        for (int y = 0; y < name_h; y++) {
            g_assert_cmpmem(on + (y0 + y) * w + x0, size[i].x1 - x0,
                            full + (BOX_Y + y) * W + BOX_X,
                            size[i].x1 - x0);
        }
        qtest_quit(qts);
    }
}

/* Over white, below a stamp */
static void test_over(void)
{
    static const char *const extra[] = {
        ",info=on,grey=235", ",info=on,stamp=on",
    };
    g_autofree uint8_t *pic = g_malloc(SIZE);
    QTestState *qts;
    unsigned n;
    int y;

    for (int i = 0; i < ARRAY_SIZE(extra); i++) {
        qts = start(extra[i]);
        frame(qts, pic);
        head(pic, 1, &n);
        qtest_quit(qts);
    }

    /* no names: the mode is the first line */
    qts = start(",info=on,vendor=,soc=");
    frame(qts, pic);
    y = BOX_Y + FONT_WIDTH / 2;
    line(pic, &y, "sc2336 640x360 25 fps  ");
    g_assert_cmpuint(pic[(y + FONT_WIDTH / 2) * W + BOX_X], !=, 16);
    qtest_quit(qts);
}

/* The part the machine is; a "qemu" one is its family (not a refused name) */
static void test_names(void)
{
    static const struct {
        const char *machine, *soc;
    } t[] = {
        { "ingenic-t10", "t10" },
        { "ingenic-t20", "t20x" },
        { "ingenic-t20 -global ingenic-t31.soc-variant=T20L", "t20l" },
        { "ingenic-t31 -global ingenic-t31.soc-variant=t31zx", "t31zx" },
        { "ingenic-t31", "t31" },
        { "ingenic-t31 -global ingenic-t31.soc-variant=qemu-t33", "t33" },
        { "ingenic-t21", "t21n" },
        { "ingenic-t23", "t23n" },
        { "ingenic-t30", "t30x" },
        { "ingenic-t32", "t32nq" },
        { "ingenic-t33", "t33n" },
        { "ingenic-t40", "t40n" },
        { "ingenic-t41", "t41nq" },
        { "ingenic-t40 -global ingenic-t40.soc-variant=qemu", "t40" },
        { "ingenic-a1", "a1n" },
    };

    for (int i = 0; i < ARRAY_SIZE(t); i++) {
        QTestState *qts = qtest_initf("-machine %s -device image-sensor,"
                                      "id=sens,bus=i2c0,model=sc2336",
                                      t[i].machine);
        static const char *const prop[] = { "vendor", "soc" };
        const char *want[] = { "Ingenic", t[i].soc };

        for (int p = 0; p < 2; p++) {
            QDict *rsp = qtest_qmp(qts, "{ 'execute': 'qom-get', 'arguments':"
                                   " { 'path': '/machine/peripheral/sens', "
                                   "'property': %s } }", prop[p]);

            g_assert_cmpstr(qdict_get_str(rsp, "return"), ==, want[p]);
            qobject_unref(rsp);
        }
        qtest_quit(qts);
    }
}

/* Input 1 sees the scene mirrored: a T40's second sensor, on VIC 1 */
static void test_mirror(void)
{
    QTestState *qts = qtest_init("-machine ingenic-t40 "
                                 "-device image-sensor,mclk-gate=off,"
                                 "bus=i2c0,fps=25,model=jxq03 "
                                 "-device image-sensor,mclk-gate=off,"
                                 "bus=i2c1,fps=25,model=jxq03,input=1,"
                                 "motion=off,info=on");
    const uint32_t ch = ISP + 0x17200;
    g_autofree uint8_t *pic = g_malloc(SIZE);
    unsigned n;

    qtest_writel(qts, CPM_CLKGR0, 0);
    qtest_writel(qts, ISP + 0x17008, 2);
    qtest_writel(qts, ch, W << 16 | H);
    qtest_writel(qts, ch + 0x80, W);                    /* the strides */
    qtest_writel(qts, ch + 0x98, W);
    qtest_writel(qts, ch + 0x6c, BUF);
    qtest_writel(qts, ch + 0x84, BUF + W * H);
    qtest_writel(qts, T40_VIC(1) + 4, 1920 << 16 | 1080);
    qtest_writel(qts, T40_VIC(1), 1);                   /* VIC start */
    frame(qts, pic);
    head_at(pic, BOX_Y, "T40N", "jxq03 1920x1080 25 fps  ", &n);
    g_assert_cmpuint(n, >, 0);
    /* the ramp from white to dark, short of the stripe at its end */
    g_assert_cmpuint(pic[(H - 1) * W], ==, 234);
    g_assert_cmpuint(pic[(H - 1) * W + W - 20], <, 32);
    qtest_quit(qts);
}

/*
 * A @w x @h raw frame of the sensor on @input, as a VIC stores it: a T40's
 * VIC 2 for input 2, a T23's behind a MIPI switch for input 3
 */
static uint16_t *raw_frame(int input, int w, int h, bool on)
{
    const bool sw = input == 3;
    const uint32_t v = sw ? T23_VIC : T40_VIC(2), size = w * h * 2;
    uint16_t *raw = g_malloc(size);
    QTestState *qts = qtest_initf("-machine %s "
                                  "-device image-sensor,mclk-gate=off,"
                                  "bus=i2c0,fps=25,model=jxq03,input=%d,"
                                  "motion=off,stamp=on,info=%s",
                                  sw ? "ingenic-t23 "
                                  "-global ingenic-t31.mipi-switch=0" :
                                  "ingenic-t40", input, on ? "on" : "off");

    qtest_writel(qts, CPM_CLKGR0, 0);
    for (int i = 0; sw && i < 2; i++) {
        qtest_set_irq_in(qts, "/machine/soc/isp", "mipi-switch", i, 1);
    }
    qtest_writel(qts, v + 0x00c, 3);                    /* DVP */
    qtest_writel(qts, v + 0x010, 0x40000);              /* 12 bits */
    qtest_writel(qts, v + 0x004, w << 16 | h);
    qtest_writel(qts, v + T40_MDMA + 0x08, 1);
    qtest_writel(qts, v + T40_MDMA + 0x04, w << 16 | h);
    qtest_writel(qts, v + T40_MDMA + 0x10, w * 2);
    qtest_writel(qts, v + T40_MDMA + 0x14, w * 2);
    for (int i = 0; i < 5; i++) {
        qtest_writel(qts, v + T40_MDMA + 0x18 + 4 * i, BUF + i * size);
    }
    qtest_writel(qts, v + T40_MDMA, 0x80010020);        /* a frame */
    qtest_writel(qts, v, 1);
    if (sw) {
        /* it waits ten frame times for channels, which are not set up here */
        qtest_clock_step(qts, FRAME_NS * 12);
    }
    qtest_memread(qts, BUF, raw, size);
    qtest_quit(qts);
    return raw;
}

/*
 * Inputs 2 and 3 see it upside down, the ramp at the top: the box is there,
 * centred on the edge of the bars below it, or in a small picture right below
 * the stamp
 */
static void test_flip(void)
{
    static const struct {
        int input, h, top;
        const char *soc;
    } size[] = {
        { 2, H, H / 3 - BOX_H(3) / 2, "T40N" }, { 2, 180, 10, "T40N" },
        { 3, 140, 10, "T23N" },
    };

    for (int i = 0; i < ARRAY_SIZE(size); i++) {
        int h = size[i].h, top = size[i].top;
        g_autofree uint16_t *off = raw_frame(size[i].input, W, h, false);
        g_autofree uint16_t *on = raw_frame(size[i].input, W, h, true);
        g_autofree uint8_t *pic = g_malloc(W * h);
        g_autofree char *mode = g_strdup_printf("jxq03 640x%d 25 fps  ", h);
        unsigned n;

        for (int y = 0; y < h; y++) {
            const uint16_t *a = off + y * W, *b = on + y * W;
            size_t same = (y >= top && y < top + BOX_H(1) ? BOX_X : W) * 2;

            g_assert_cmpmem(a, same, b, same);
            g_assert_cmpmem(a + W - BOX_X, BOX_X * 2, b + W - BOX_X, BOX_X * 2);
        }
        for (int p = 0; p < W * h; p++) {
            pic[p] = on[p] ? 235 : 16;
        }
        head_at(pic, top, size[i].soc, mode, &n);
        g_assert_cmpuint(n, ==, 1);
    }
}

static void wait_status(QTestState *qts, const char *cmd, const char *busy)
{
    for (int i = 0; i < 3000; i++) {
        QDict *rsp = qtest_qmp(qts, "{ 'execute': %s }", cmd);
        const char *st = qdict_get_str(qdict_get_qdict(rsp, "return"),
                                       "status");
        bool done = strcmp(st, busy) && strcmp(st, "setup") &&
                    strcmp(st, "device");

        g_assert_cmpstr(st, !=, "failed");
        qobject_unref(rsp);
        if (done) {
            return;
        }
        g_usleep(10000);
    }
    g_assert_not_reached();
}

/*
 * A machine started without the overlay takes it from the saved one, and
 * measures the rate anew
 */
static void test_migrate(void)
{
    g_autofree char *path = g_strdup_printf("%s/ingenic-sensor-info-%d.state",
                                            g_get_tmp_dir(), getpid());
    g_autofree char *uri = g_strdup_printf("file:%s", path);
    g_autofree uint8_t *pic = g_malloc(SIZE);
    QTestState *src = start(",info=on"), *dst;
    unsigned n;
    int y;

    qtest_clock_step(src, SECOND_NS);
    qtest_qmp_assert_success(src, "{ 'execute': 'stop' }");
    qtest_qmp_assert_success(src, "{ 'execute': 'migrate', 'arguments': "
                             "{ 'uri': %s } }", uri);
    wait_status(src, "query-migrate", "active");
    dst = qtest_initf("%s -incoming %s", args, uri);
    wait_status(dst, "query-status", "inmigrate");
    qtest_qmp_assert_success(dst, "{ 'execute': 'cont' }");
    /* qtest's clock starts at 0 again: on to the saved machine's */
    qtest_clock_step(dst, FRAME_NS * 2 + SECOND_NS);
    frame(dst, pic);
    head(pic, 1, &n);
    qtest_clock_step(dst, SECOND_NS);
    frame(dst, pic);
    y = head(pic, 2, &n);
    line(pic, &y, "measured 25.00 fps ");
    qtest_quit(dst);
    qtest_quit(src);
    unlink(path);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    qtest_add_func("/ingenic-sensor-info/text", test_text);
    qtest_add_func("/ingenic-sensor-info/t30", test_t30);
    qtest_add_func("/ingenic-sensor-info/rate", test_rate);
    qtest_add_func("/ingenic-sensor-info/toggle", test_toggle);
    qtest_add_func("/ingenic-sensor-info/over", test_over);
    qtest_add_func("/ingenic-sensor-info/still", test_still);
    qtest_add_func("/ingenic-sensor-info/pause", test_pause);
    qtest_add_func("/ingenic-sensor-info/sizes", test_sizes);
    qtest_add_func("/ingenic-sensor-info/small", test_small);
    qtest_add_func("/ingenic-sensor-info/names", test_names);
    qtest_add_func("/ingenic-sensor-info/mirror", test_mirror);
    qtest_add_func("/ingenic-sensor-info/flip", test_flip);
    qtest_add_func("/ingenic-sensor-info/migrate", test_migrate);
    return g_test_run();
}
