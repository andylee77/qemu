/*
 * QTest testcase for the ISP core's Bayer order register: a T31's, T23's
 * and T21's 0x008, a T41's and T40's 0x088, a T32's 0x078 (low 5 bits: 0
 * RGGB, 1 BGGR, 2 GRBG, 3 GBRG). The demosaic follows it while streaming:
 * an order that differs from the sensor's puts out what a demosaic in that
 * order makes of the sensor's frame (red and blue swapped, or magenta with
 * the green taken from red and blue samples), and one that agrees leaves
 * the picture as it is. The raw frame before the ISP stays the sensor's.
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "libqtest.h"
#include "qemu/bitops.h"

#define ISP             0x13300000
#define CPM_CLKGR0      0x10000020
#define FW              128
#define FH              64
#define BUF             0x02000000
#define BUF2            0x02800000
#define RAW             0x03000000
#define MDMA            0x300
#define I2C0            0x10050000

typedef struct Part {
    const char *machine, *model;
    uint32_t fsize, ch_en, ch, size, y, uv, y_stride, uv_stride, vic_start;
    uint32_t trig, reg, other;          /* the order's, and one that is not */
    uint32_t base;                      /* the register's bits above its 5 */
    uint32_t en;                        /* what enables the channel; 0: 1 */
    uint32_t other2;                    /* another that holds nothing */
    uint32_t first_ms;
    bool requeue;                       /* a channel takes a buffer given */
                                        /* while frames run */
    int tol;                            /* -1: a T41's stages change the */
                                        /* picture: no exact expectation */
} Part;

static const Part t31 = {
    .machine = "ingenic-t31", .model = "gc2053", .fsize = 0x04,
    .ch_en = 0x9804, .ch = 0x9900, .size = 0x00, .y = 0x6c, .uv = 0x84,
    .y_stride = 0x80, .uv_stride = 0x98, .vic_start = 0xe0000,
    .reg = 0x008, .other = 0, .first_ms = 135, .requeue = true,
};

static const Part t23 = {
    .machine = "ingenic-t23", .model = "gc2053", .fsize = 0x04,
    .ch_en = 0xd040, .ch = 0xd100, .size = 0x04, .y = 0x30, .uv = 0x50,
    .y_stride = 0x40, .uv_stride = 0x60, .vic_start = 0xe0000,
    .reg = 0x008, .other = 0, .first_ms = 135,
};

static const Part t41 = {
    .machine = "ingenic-t41", .model = "gc4023", .fsize = 0x80,
    .ch_en = 0xf0008, .ch = 0xf0100, .size = 0x00, .y = 0x6c, .uv = 0x84,
    .y_stride = 0x80, .uv_stride = 0x98, .vic_start = 0x80000,
    .trig = 0xf0010, .reg = 0x088, .other = 0x008, .base = 0x100,
    .first_ms = 135, .requeue = true, .tol = -1,
};

static const Part t21 = {
    .machine = "ingenic-t21", .model = "gc2053", .fsize = 0x04,
    .ch_en = 0x2304, .ch = 0x2400, .size = 0x00, .y = 0x6c, .uv = 0x84,
    .y_stride = 0x80, .uv_stride = 0x98, .vic_start = 0x10000,
    .reg = 0x008, .other = 0, .first_ms = 135,
};

/* a T32's order is 0x078, with the sample depth's bit 8 over it */
static const Part t32 = {
    .machine = "ingenic-t32", .model = "gc4023", .fsize = 0x80,
    .ch_en = 0xf0040, .ch = 0xf0100, .size = 0x04, .y = 0x30, .uv = 0x50,
    .y_stride = 0x40, .uv_stride = 0x60, .vic_start = 0x80010,
    .reg = 0x078, .other = 0x008, .base = 0x100,
    .first_ms = 135, .requeue = true, .tol = -1,
};

/* a T40's is 0x088, the 12-bit sensor's class over it; 0x008, 0x078 are not */
static const Part t40 = {
    .machine = "ingenic-t40", .model = "gc4023", .ch_en = 0x16008,
    .ch = 0x16200, .en = BIT(1), .size = 0x00, .y = 0x6c, .uv = 0x84,
    .y_stride = 0x80, .uv_stride = 0x98, .vic_start = 0x80000,
    .reg = 0x088, .other = 0x008, .other2 = 0x078, .base = 0x200,
    .first_ms = 135, .requeue = true, .tol = -1,
};

#define NONE    0xffffffffu

typedef struct Reg {
    uint16_t reg;
    uint8_t val;
} Reg;

/* What a run does besides the picture: the sensor's own registers */
typedef struct Opts {
    const char *model, *bayer;      /* NULL: the part's, none given */
    uint32_t addr;                  /* the sensor's I2C address */
    const Reg *pre, *post;          /* written before, and after, the frames */
    unsigned npre, npost;
} Opts;

static void sensor_regs(QTestState *qts, const Opts *o, const Reg *r,
                        unsigned n)
{
    qtest_writel(qts, I2C0 + 0x6c, 0);
    qtest_writel(qts, I2C0 + 0x04, o->addr);
    qtest_writel(qts, I2C0 + 0x6c, 1);
    for (unsigned i = 0; i < n; i++) {
        if (r[i].reg > 0xff) {
            qtest_writel(qts, I2C0 + 0x10, r[i].reg >> 8);
        }
        qtest_writel(qts, I2C0 + 0x10, r[i].reg & 0xff);
        qtest_writel(qts, I2C0 + 0x10, 0x200 | r[i].val);
    }
}

/*
 * One run: @pre are written before the VIC starts, @post after its
 * second frame (NONE: not written). @nv12 gets channel 0's picture, @raw
 * the VIC's raw capture if given (a T31's); @other, if given, is written
 * to the register that is not the order and read back
 */
static void run_with(const Part *p, const Opts *o, uint32_t pre, uint32_t pre2,
                     uint32_t post, uint8_t *nv12, uint16_t *raw,
                     uint32_t *other)
{
    QTestState *qts = qtest_initf("-machine %s -device image-sensor,model=%s,"
                                  "bus=i2c0,fps=30,motion=off,mclk-gate=off%s%s",
                                  p->machine, o->model ?: p->model,
                                  o->bayer ? ",bayer=" : "",
                                  o->bayer ?: "");
    uint64_t frame_ns = 1000000000ull / 30;
    uint32_t chan = ISP + p->ch;

    qtest_writel(qts, CPM_CLKGR0, 0);
    if (p->fsize) {
        qtest_writel(qts, ISP + p->fsize, FW << 16 | FH);
    }
    qtest_writel(qts, ISP + p->ch_en, p->en ?: BIT(0));
    qtest_writel(qts, chan + p->size, FW << 16 | FH);
    qtest_writel(qts, chan + p->y_stride, FW);
    qtest_writel(qts, chan + p->uv_stride, FW);
    qtest_writel(qts, chan + p->y, BUF);
    qtest_writel(qts, chan + p->uv, BUF + FW * FH);
    if (raw) {
        uint32_t v = ISP + p->vic_start;

        qtest_writel(qts, v + 0x00c, 3);            /* DVP */
        qtest_writel(qts, v + 0x010, 0x40000);      /* 12 bits */
        qtest_writel(qts, v + MDMA + 0x08, 1);
        qtest_writel(qts, v + MDMA + 0x04, FW << 16 | FH);
        qtest_writel(qts, v + MDMA + 0x10, FW * 2);
        qtest_writel(qts, v + MDMA + 0x14, FW * 2);
        qtest_writel(qts, v + MDMA + 0x18, RAW);
        qtest_writel(qts, v + MDMA, 0x80ff0020);    /* every frame */
    }
    if (p->trig) {
        qtest_writel(qts, ISP + p->trig, 1);
    }
    if (o->npre) {
        sensor_regs(qts, o, o->pre, o->npre);
    }
    if (pre != NONE) {
        qtest_writel(qts, ISP + p->reg, p->base | pre);
    }
    if (pre2 != NONE) {
        qtest_writel(qts, ISP + p->reg, p->base | pre2);
    }
    if (other) {
        qtest_writel(qts, ISP + p->other, *other);
        *other = qtest_readl(qts, ISP + p->other);
    }
    qtest_writel(qts, ISP + p->vic_start, 1);
    qtest_clock_step(qts, frame_ns * 3 + p->first_ms * 1000000ull);
    if (o->npost) {
        sensor_regs(qts, o, o->post, o->npost);
    }
    if (post != NONE || o->npost) {
        /* the channel took its buffer: the frame after the write needs one */
        if (post != NONE) {
            qtest_writel(qts, ISP + p->reg, p->base | post);
        }
        qtest_writel(qts, chan + p->y, BUF2);
        qtest_writel(qts, chan + p->uv, BUF2 + FW * FH);
        qtest_clock_step(qts, frame_ns * 3);
    }
    qtest_memread(qts, post != NONE || o->npost ? BUF2 : BUF, nv12,
                  FW * FH * 3 / 2);
    if (raw) {
        qtest_memread(qts, RAW, raw, FW * FH * 2);
    }
    qtest_quit(qts);
}

static void run(const Part *p, const char *bayer, uint32_t pre, uint32_t pre2,
                uint32_t post, uint8_t *nv12, uint16_t *raw, uint32_t *other)
{
    Opts o = { .bayer = bayer };

    run_with(p, &o, pre, pre2, post, nv12, raw, other);
}

static int clamp8(int v)
{
    return v < 0 ? 0 : v > 255 ? 255 : v;
}

static int at(const uint8_t *p, int x, int y)
{
    x = x < 0 ? 1 : x >= FW ? FW - 2 : x;
    y = y < 0 ? 1 : y >= FH ? FH - 2 : y;
    return p[y * FW + x];
}

/* The colour of position (x, y) in an order's cell: 0 R, 1 and 2 G, 3 B */
static unsigned site(unsigned order, int x, int y)
{
    return ((y & 1) << 1 | (x & 1)) ^ order;
}

/* The sensor's orders as the model numbers them */
enum { RGGB, GRBG, GBRG, BGGR };

/*
 * What a demosaic in @to makes of the raw frame a sensor in @from sends for
 * @ref: made here from the equations of the picture's colours, a cell's
 * chroma the mean of its four pixels'
 */
static void expect(const uint8_t *ref, unsigned from, unsigned to,
                   uint8_t *want)
{
    uint8_t raw[FW * FH];

    for (int y = 0; y < FH; y++) {
        for (int x = 0; x < FW; x++) {
            const uint8_t *c = ref + FW * FH + (y / 2) * FW;
            int l = 298 * (ref[y * FW + x] - 16);
            int u = c[x & ~1] - 128, v = c[x | 1] - 128;
            unsigned s = site(from, x, y);

            raw[y * FW + x] = clamp8(s == 0 ? (l + 409 * v + 128) >> 8 :
                                     s == 3 ? (l + 516 * u + 128) >> 8 :
                                     (l - 100 * u - 208 * v + 128) >> 8);
        }
    }
    for (int cy = 0; cy < FH; cy += 2) {
        for (int cx = 0; cx < FW; cx += 2) {
            int sr = 0, sg = 0, sb = 0;

            for (int y = cy; y < cy + 2; y++) {
                for (int x = cx; x < cx + 2; x++) {
                    int p = at(raw, x, y);
                    int hor = (at(raw, x - 1, y) + at(raw, x + 1, y)) / 2;
                    int ver = (at(raw, x, y - 1) + at(raw, x, y + 1)) / 2;
                    int diag = (at(raw, x - 1, y - 1) + at(raw, x + 1, y - 1) +
                                at(raw, x - 1, y + 1) +
                                at(raw, x + 1, y + 1)) / 4;
                    int r, g, b;

                    switch (site(to, x, y)) {
                    case 0:
                        r = p; g = (hor + ver) / 2; b = diag;
                        break;
                    case 1:
                        r = hor; g = p; b = ver;
                        break;
                    case 2:
                        r = ver; g = p; b = hor;
                        break;
                    default:
                        r = diag; g = (hor + ver) / 2; b = p;
                        break;
                    }
                    want[y * FW + x] = clamp8(
                        16 + ((66 * r + 129 * g + 25 * b + 128) >> 8));
                    sr += r;
                    sg += g;
                    sb += b;
                }
            }
            sr /= 4;
            sg /= 4;
            sb /= 4;
            want[FW * FH + cy / 2 * FW + cx] = clamp8(
                128 + ((-38 * sr - 74 * sg + 112 * sb + 128) >> 8));
            want[FW * FH + cy / 2 * FW + cx + 1] = clamp8(
                128 + ((112 * sr - 94 * sg - 18 * sb + 128) >> 8));
        }
    }
}

/* A cell of flat chroma in @ref in a bar of the colour @pick, or -1 */
static int flat_cell(const uint8_t *ref, bool (*pick)(int u, int v))
{
    for (int cy = 2; cy < FH / 2 - 2; cy++) {
        for (int cx = 2; cx < FW / 2 - 2; cx++) {
            const uint8_t *c = ref + FW * FH + cy * FW + cx * 2;
            bool flat = true;

            for (int j = -1; j <= 1; j++) {
                for (int i = -1; i <= 1; i++) {
                    flat &= c[j * FW + i * 2] == c[0] &&
                            c[j * FW + i * 2 + 1] == c[1];
                }
            }
            if (flat && pick(c[0], c[1])) {
                return cy * FW + cx * 2;
            }
        }
    }
    return -1;
}

static bool is_red(int u, int v)
{
    return u < 128 && v > 170;
}

static bool is_blue(int u, int v)
{
    return u > 170 && v < 128;
}

static bool is_green(int u, int v)
{
    return u < 110 && v < 110;
}

/* The codes of the register: RGGB 0, BGGR 1, GRBG 2, GBRG 3 */
static const unsigned code_order[4] = { RGGB, BGGR, GRBG, GBRG };

static void check_colours(const uint8_t *ref, const uint8_t *got,
                          unsigned from, unsigned to)
{
    int red = flat_cell(ref, is_red), blue = flat_cell(ref, is_blue);
    int green = flat_cell(ref, is_green);
    /* the greens stay where they are when the orders differ by the pair */
    bool swap = (site(from, 1, 0) == 1 || site(from, 1, 0) == 2) ==
                (site(to, 1, 0) == 1 || site(to, 1, 0) == 2);

    g_assert_cmpint(red, >=, 0);
    g_assert_cmpint(blue, >=, 0);
    g_assert_cmpint(green, >=, 0);
    if (swap) {
        const uint8_t *r = got + FW * FH + red, *b = got + FW * FH + blue;

        g_assert_cmpint(r[0], >, 150);        /* red bar's chroma is blue's */
        g_assert_cmpint(r[1], <, 128);
        g_assert_cmpint(b[0], <, 128);
        g_assert_cmpint(b[1], >, 150);
    } else {
        const uint8_t *g = got + FW * FH + green;

        g_assert_cmpint(g[0], >, 150);        /* green gone magenta */
        g_assert_cmpint(g[1], >, 150);
    }
}

/* Bytes that differ by more than @tol; none if @tol is -1 */
static int near_to(const uint8_t *a, const uint8_t *b, int tol)
{
    int bad = 0;

    if (tol < 0) {
        return 0;
    }
    for (int i = 0; i < FW * FH * 3 / 2; i++) {
        if (abs(a[i] - b[i]) > tol) {
            g_test_message("byte %d (%d,%d): %u, %u", i, i % FW, i / FW, a[i],
                           b[i]);
            bad++;
        }
    }
    return bad;
}

static int same(const uint8_t *a, const uint8_t *b)
{
    return near_to(a, b, 0);
}

static void test_orders(const void *data)
{
    const Part *p = data;
    uint8_t *ref = g_malloc(FW * FH * 3 / 2), *got = g_malloc(FW * FH * 3 / 2);
    uint8_t *want = g_malloc(FW * FH * 3 / 2);

    /* RGGB sensor, the guest never writes: the sensor's picture */
    run(p, "rggb", NONE, NONE, NONE, ref, NULL, NULL);
    /* it writes the sensor's own order: the same bytes */
    run(p, "rggb", 0, NONE, NONE, got, NULL, NULL);
    g_assert_cmpint(same(ref, got), ==, 0);

    for (unsigned code = 1; code < 4; code++) {
        run(p, "rggb", code, NONE, NONE, got, NULL, NULL);
        expect(ref, RGGB, code_order[code], want);
        g_assert_cmpint(near_to(want, got, p->tol), ==, 0);
        g_assert_cmpint(memcmp(ref, got, FW * FH * 3 / 2), !=, 0);
        check_colours(ref, got, RGGB, code_order[code]);
    }

    /* a BGGR sensor and the order its driver writes: nothing moves */
    run(p, "bggr", NONE, NONE, NONE, ref, NULL, NULL);
    run(p, "bggr", 1, NONE, NONE, got, NULL, NULL);
    g_assert_cmpint(same(ref, got), ==, 0);
    run(p, "bggr", 0, NONE, NONE, got, NULL, NULL);
    expect(ref, BGGR, RGGB, want);
    g_assert_cmpint(near_to(want, got, p->tol), ==, 0);

    /* the last write before the frames is the one that counts */
    run(p, "rggb", 1, 0, NONE, got, NULL, NULL);
    run(p, "rggb", NONE, NONE, NONE, ref, NULL, NULL);
    g_assert_cmpint(same(ref, got), ==, 0);

    if (p->requeue) {
        /* the first write may come as frames run, and shows from the next */
        run(p, "rggb", NONE, NONE, 1, got, NULL, NULL);
        expect(ref, RGGB, BGGR, want);
        g_assert_cmpint(near_to(want, got, p->tol), ==, 0);
        check_colours(ref, got, RGGB, BGGR);

        /* and an order that changes as frames run shows as well */
        run(p, "rggb", 0, NONE, 1, got, NULL, NULL);
        expect(ref, RGGB, BGGR, want);
        g_assert_cmpint(near_to(want, got, p->tol), ==, 0);
        /* back to the sensor's own: as it is */
        run(p, "rggb", 1, NONE, 0, got, NULL, NULL);
        g_assert_cmpint(same(ref, got), ==, 0);
    }
    g_free(ref);
    g_free(got);
    g_free(want);
}

/*
 * A sensor whose driver switches the media bus code with its flip: the flip
 * registers the guest has written say which code is the driver's. Written
 * before the frames (a module loaded with shvflip=1) or as they run, the
 * driver's code gives the picture as it is; the other one is a wrong order
 * and shows, as an order the driver does not say does while streaming.
 */
typedef struct FlipCase {
    const Part *p;
    const char *model;
    uint32_t addr;
    Reg regs[2];                /* the flip */
    unsigned nregs;
    unsigned model_order;       /* the sensor's, unflipped */
    unsigned flipped_order;     /* the driver's with the flip */
    unsigned unflipped, flipped, wrong;     /* codes of the register */
    int alt;                    /* a second code a driver says, or -1 */
    Reg on;                     /* what starts the sensor, if it has to */
    unsigned wrong_f;           /* a code no driver says of the flipped one */
} FlipCase;

static const FlipCase flip_jxf37 = {
    &t31, "jxf37", 0x40, { { 0xc0, 0x12 }, { 0xc1, 0x10 } }, 2,
    BGGR, GRBG, 1, 2, 0, -1,
    .wrong_f = 0,
};

static const FlipCase flip_cv2003 = {
    &t41, "cv2003", 0x35, { { 0x3028, 0x03 } }, 1,
    RGGB, BGGR, 0, 1, 2, -1,
    .wrong_f = 2,
};

/* cv8001: 0x3034 bits 1:0, 1 is GRBG */
static const FlipCase flip_cv8001 = {
    &t41, "cv8001", 0x35, { { 0x3034, 0x01 } }, 1,
    RGGB, GRBG, 0, 2, 1, -1,
    .wrong_f = 1,
};

/* jxh62: the same bit as the jxf37's, through 0xc4 and 0xc5 */
static const FlipCase flip_jxh62 = {
    &t31, "jxh62", 0x30, { { 0xc4, 0x12 }, { 0xc5, 0x10 } }, 2,
    BGGR, GRBG, 1, 2, 0, -1,
    .wrong_f = 0,
};

/*
 * os03b10: 0x3f bits 1:0 of page 1, 3 is RGGB; os02g10: the 3.10 driver says
 * GRBG for 3 and the 4.4 one RGGB, and with both in the set the lower, RGGB,
 * is what the picture comes in
 */
static const FlipCase flip_os03b10 = {
    &t31, "os03b10", 0x3c, { { 0xfd, 0x01 }, { 0x3f, 0x03 } }, 2,
    BGGR, RGGB, 1, 0, 2, -1,
    .wrong_f = 2,
};

static const FlipCase flip_os02g10 = {
    &t31, "os02g10", 0x3c, { { 0xfd, 0x01 }, { 0x3f, 0x03 } }, 2,
    BGGR, RGGB, 1, 0, 0, 2,
    .wrong_f = 3,
};

/* os02n10 (a T23's): 0x12 bits 1:0 of page 1, 1 is RGGB */
static const FlipCase flip_os02n10 = {
    &t23, "os02n10", 0x3c, { { 0xfd, 0x01 }, { 0x12, 0x01 } }, 2,
    BGGR, RGGB, 1, 0, 2, -1,
    .wrong_f = 2,
};

/* ov2735b (a T21's and T30's): 0x3f bit 1 of page 1 */
static const FlipCase flip_ov2735b = {
    &t21, "ov2735b", 0x3c, { { 0xfd, 0x01 }, { 0x3f, 0x02 } }, 2,
    BGGR, GRBG, 1, 2, 0, -1,
    .wrong_f = 0,
};

/* gc2023 and jxf22 (T30's drivers), as the table has them */
static const FlipCase flip_gc2023 = {
    &t21, "gc2023", 0x37, { { 0xfe, 0x00 }, { 0x17, 0x02 } }, 2,
    RGGB, GBRG, 0, 3, 1, -1, { 0xf2, 0x0f },
    .wrong_f = 1,
};

static const FlipCase flip_jxf23 = {
    &t21, "jxf23", 0x40, { { 0x12, 0x10 } }, 1,
    BGGR, GRBG, 1, 2, 0, -1, .wrong_f = 0,
};

static const FlipCase flip_jxf22 = {
    &t21, "jxf22", 0x40, { { 0x12, 0x10 } }, 1,
    BGGR, GRBG, 1, 2, 0, -1,
    .wrong_f = 0,
};

/*
 * The jxf37p (T23, T31; also pas0, pas1) flips by 0x12 bit 4 written
 * straight and keeps BGGR, which a jxf37 wired for it must accept
 */
static const FlipCase flip_jxf37p = {
    &t31, "jxf37", 0x40, { { 0x12, 0x10 } }, 1,
    BGGR, GRBG, 1, 1, 0, -1, .wrong_f = 0,
};

static const FlipCase flip_jxf37p_t23 = {
    &t23, "jxf37", 0x40, { { 0x12, 0x10 } }, 1,
    BGGR, GRBG, 1, 1, 0, -1, .wrong_f = 0,
};

/*
 * The os02n10s0 and s1 (the QC5's two sensors) have no flip and say BGGR;
 * their init writes 0x12 on page 3
 */
static const FlipCase flip_os02n10s1 = {
    &t23, "os02n10", 0x3c, { { 0xfd, 0x03 }, { 0x12, 0x41 } }, 2,
    BGGR, BGGR, 1, 1, 2, -1, .wrong_f = 2,
};

static void test_flip(const void *data)
{
    const FlipCase *c = data;
    const Part *p = c->p;
    Opts base = { .model = c->model, .addr = c->addr };
    Opts early = base, live = base;
    uint8_t *ref = g_malloc(FW * FH * 3 / 2), *got = g_malloc(FW * FH * 3 / 2);
    uint8_t *want = g_malloc(FW * FH * 3 / 2);
    Reg early_regs[3];
    unsigned n = 0;

    if (c->on.reg) {
        early_regs[n++] = c->on;
        base.pre = live.pre = &c->on;
        base.npre = live.npre = 1;
    }
    for (unsigned i = 0; i < c->nregs; i++) {
        early_regs[n++] = c->regs[i];
    }
    early.pre = early_regs;
    early.npre = n;
    live.post = c->regs;
    live.npost = c->nregs;

    run_with(p, &base, NONE, NONE, NONE, ref, NULL, NULL);
    run_with(p, &base, c->unflipped, NONE, NONE, got, NULL, NULL);
    g_assert_cmpint(same(ref, got), ==, 0);

    /* flipped before the frames, the driver's flipped code: as it is */
    run_with(p, &early, c->flipped, NONE, NONE, got, NULL, NULL);
    g_assert_cmpint(same(ref, got), ==, 0);
    if (c->alt >= 0) {
        /* the other driver's code for it counts as well */
        run_with(p, &early, c->alt, NONE, NONE, got, NULL, NULL);
        g_assert_cmpint(same(ref, got), ==, 0);
    }
    /* flipped, with the unflipped code: it counts as well */
    run_with(p, &early, c->unflipped, NONE, NONE, got, NULL, NULL);
    g_assert_cmpint(same(ref, got), ==, 0);
    /* flipped, with a code of no driver's: a wrong order */
    run_with(p, &early, c->wrong_f, NONE, NONE, got, NULL, NULL);
    g_assert_cmpint(same(ref, got), !=, 0);
    expect(ref, c->model_order, code_order[c->wrong_f], want);
    g_assert_cmpint(near_to(want, got, p->tol), ==, 0);
    check_colours(ref, got, c->model_order, code_order[c->wrong_f]);

    if (p->requeue) {
        /* the flip and its code as the frames run */
        run_with(p, &live, c->unflipped, NONE, c->flipped, got, NULL, NULL);
        g_assert_cmpint(same(ref, got), ==, 0);
        /* or the flip with the unflipped code kept */
        run_with(p, &live, c->unflipped, NONE, c->unflipped, got, NULL, NULL);
        g_assert_cmpint(same(ref, got), ==, 0);

        /* an order the driver does not say, as the frames run, shows */
        run_with(p, &base, c->unflipped, NONE, c->wrong, got, NULL, NULL);
        g_assert_cmpint(same(ref, got), !=, 0);
        expect(ref, c->model_order, code_order[c->wrong], want);
        g_assert_cmpint(near_to(want, got, p->tol), ==, 0);
        check_colours(ref, got, c->model_order, code_order[c->wrong]);
    } else {
        /* an order the driver does not say, written before the frames */
        run_with(p, &base, c->wrong, NONE, NONE, got, NULL, NULL);
        g_assert_cmpint(same(ref, got), !=, 0);
        expect(ref, c->model_order, code_order[c->wrong], want);
        g_assert_cmpint(near_to(want, got, p->tol), ==, 0);
    }
    g_free(ref);
    g_free(got);
    g_free(want);
}

/*
 * A part whose code goes with its mode (a gc5603's): both orders its
 * driver says count, started in either or changed as frames run; another
 * shows
 */
static void test_unknown(void)
{
    Opts o = { .model = "gc5603" };
    uint8_t *ref = g_malloc(FW * FH * 3 / 2), *got = g_malloc(FW * FH * 3 / 2);

    run_with(&t31, &o, NONE, NONE, NONE, ref, NULL, NULL);
    run_with(&t31, &o, 2, NONE, 1, got, NULL, NULL);
    g_assert_cmpint(same(ref, got), ==, 0);
    run_with(&t31, &o, 1, NONE, NONE, got, NULL, NULL);
    g_assert_cmpint(same(ref, got), ==, 0);
    run_with(&t31, &o, 2, NONE, NONE, got, NULL, NULL);
    g_assert_cmpint(same(ref, got), ==, 0);
    run_with(&t31, &o, 0, NONE, NONE, got, NULL, NULL);
    g_assert_cmpint(same(ref, got), !=, 0);
    run_with(&t31, &o, 2, NONE, 3, got, NULL, NULL);
    g_assert_cmpint(same(ref, got), !=, 0);
    g_free(ref);
    g_free(got);
}

/*
 * A part whose drivers of different families say two orders (a gc13b0's T32
 * drivers say GRBG, the CW080's own is GBRG; a gc5613's T32 and T33 drivers
 * say BGGR, its T41's GRBG): either code is the driver's and leaves the
 * picture as it is, another shows
 */
typedef struct TwoCase {
    const Part *p;
    const char *model;
    uint32_t addr;
    unsigned a, b, wrong;       /* codes of the register */
} TwoCase;

/* both sensors wait for 0x0100 to stream */
static const Reg stream_on = { 0x0100, 0x01 };
static const TwoCase two_gc13b0 = { &t32, "gc13b0", 0x4a, 3, 2, 0 };
static const TwoCase two_gc5613 = { &t32, "gc5613", 0x31, 1, 2, 0 };
/* the os05a10's T30 driver says GRBG on a flip */
static const TwoCase two_os05a10 = { &t21, "os05a10", 0x36, 1, 2, 0 };

static void test_two(const void *data)
{
    const TwoCase *c = data;
    Opts o = { .model = c->model, .addr = c->addr, .pre = &stream_on,
               .npre = 1 };
    uint8_t *ref = g_malloc(FW * FH * 3 / 2), *got = g_malloc(FW * FH * 3 / 2);

    run_with(c->p, &o, NONE, NONE, NONE, ref, NULL, NULL);
    g_assert_cmpint(ref[0], !=, 0);
    run_with(c->p, &o, c->a, NONE, NONE, got, NULL, NULL);
    g_assert_cmpint(same(ref, got), ==, 0);
    run_with(c->p, &o, c->b, NONE, NONE, got, NULL, NULL);
    g_assert_cmpint(same(ref, got), ==, 0);
    run_with(c->p, &o, c->wrong, NONE, NONE, got, NULL, NULL);
    g_assert_cmpint(same(ref, got), !=, 0);
    g_free(ref);
    g_free(got);
}

/* A T31's raw capture, before the ISP, is the sensor's whatever the order */
static void test_raw(void)
{
    uint8_t *a = g_malloc(FW * FH * 3 / 2), *b = g_malloc(FW * FH * 3 / 2);
    uint16_t *ra = g_malloc(FW * FH * 2), *rb = g_malloc(FW * FH * 2);

    run(&t31, "rggb", NONE, NONE, NONE, a, ra, NULL);
    run(&t31, "rggb", 2, NONE, NONE, b, rb, NULL);
    g_assert_cmpint(memcmp(a, b, FW * FH * 3 / 2), !=, 0);
    g_assert_cmpint(memcmp(ra, rb, FW * FH * 2), ==, 0);
    g_assert_cmpint(ra[FW / 2], !=, 0);
    g_free(a);
    g_free(b);
    g_free(ra);
    g_free(rb);
}

/* A register that is not the order reads 0 and changes nothing */
static void test_not_here(const void *data)
{
    const Part *p = data;
    uint8_t *ref = g_malloc(FW * FH * 3 / 2), *got = g_malloc(FW * FH * 3 / 2);
    uint32_t regs[2] = { p->other, p->other2 };

    run(p, "rggb", NONE, NONE, NONE, ref, NULL, NULL);
    for (unsigned i = 0; i < 2 && regs[i]; i++) {
        Part q = *p;
        uint32_t v = 3;

        q.other = regs[i];
        run(&q, "rggb", NONE, NONE, NONE, got, NULL, &v);
        g_assert_cmphex(v, ==, 0);
        g_assert_cmpint(same(ref, got), ==, 0);
    }
    g_free(ref);
    g_free(got);
}

/* What a register of the core keeps of 0xffffffff, and of codes of 4 and up */
typedef struct MaskCase {
    const char *machine;
    uint32_t reg, mask;
} MaskCase;

static const MaskCase mask_t31 = { "ingenic-t31", 0x008, 0x1f };
static const MaskCase mask_t21 = { "ingenic-t21", 0x008, 0x1f };
static const MaskCase mask_t32 = { "ingenic-t32", 0x078, 0x0011131f };
static const MaskCase mask_t32_88 = { "ingenic-t32", 0x088, 0x0011131f };
static const MaskCase mask_t32_08 = { "ingenic-t32", 0x008, 0 };
static const MaskCase mask_t33 = {
    "ingenic-t32 -global ingenic-t31.soc-variant=t33n", 0x078, 0x0011131f,
};
static const MaskCase mask_t40 = { "ingenic-t40", 0x088, 0x0001131f };
static const MaskCase mask_t40_08 = { "ingenic-t40", 0x008, 0 };
static const MaskCase mask_t40_78 = { "ingenic-t40", 0x078, 0 };

/* A T10's, T20's and T30's 0x80018 keeps its low 2 bits; it moves no picture */
static void test_apical(const void *data)
{
    QTestState *qts = qtest_initf("-machine %s -device image-sensor,"
                                  "model=jxf22,bus=i2c0,fps=25", (char *)data);

    qtest_writel(qts, CPM_CLKGR0, 0);
    qtest_writel(qts, ISP + 0x80018, 0xffffffff);
    g_assert_cmphex(qtest_readl(qts, ISP + 0x80018), ==, 3);
    qtest_writel(qts, ISP + 0x80018, 0x100);
    g_assert_cmphex(qtest_readl(qts, ISP + 0x80018), ==, 0);
    qtest_writel(qts, ISP + 0x80018, 2);
    g_assert_cmphex(qtest_readl(qts, ISP + 0x80018), ==, 2);
    qtest_quit(qts);
}

static void test_mask(const void *data)
{
    const MaskCase *c = data;
    QTestState *qts = qtest_initf("-machine %s -device image-sensor,"
                                  "model=gc2053,bus=i2c0,fps=30", c->machine);

    qtest_writel(qts, CPM_CLKGR0, 0);
    qtest_writel(qts, ISP + c->reg, 0xffffffff);
    g_assert_cmphex(qtest_readl(qts, ISP + c->reg), ==, c->mask);
    qtest_writel(qts, ISP + c->reg, 0x200);
    g_assert_cmphex(qtest_readl(qts, ISP + c->reg), ==, c->mask & 0x200);
    qtest_writel(qts, ISP + c->reg, 0x10003);
    g_assert_cmphex(qtest_readl(qts, ISP + c->reg), ==, c->mask & 0x10003);
    qtest_writel(qts, ISP + c->reg, 4);
    g_assert_cmphex(qtest_readl(qts, ISP + c->reg), ==, c->mask & 4);
    qtest_quit(qts);
}

/* A snapshot carries the order, and the guest's say in it */
static void test_migrate(void)
{
    static const char *const m = "-machine ingenic-t31 -device image-sensor,"
                                 "model=gc2053,bus=i2c0,fps=30,bayer=rggb";
    g_autofree char *path = g_strdup_printf("%s/bayer-XXXXXX", g_get_tmp_dir());
    g_autofree char *uri = NULL;
    QTestState *qts;
    int fd = g_mkstemp(path);

    g_assert_cmpint(fd, >=, 0);
    close(fd);
    uri = g_strdup_printf("file:%s", path);
    qts = qtest_init(m);
    qtest_writel(qts, CPM_CLKGR0, 0);
    qtest_writel(qts, ISP + 0x008, 2);
    qtest_qmp_assert_success(qts, "{ 'execute': 'migrate', 'arguments': "
                             "{ 'uri': %s } }", uri);
    qtest_qmp_eventwait(qts, "STOP");
    qtest_quit(qts);
    qts = qtest_initf("%s -incoming defer", m);
    qtest_qmp_assert_success(qts, "{ 'execute': 'migrate-incoming', "
                             "'arguments': { 'uri': %s } }", uri);
    qtest_qmp_eventwait(qts, "RESUME");
    g_assert_cmphex(qtest_readl(qts, ISP + 0x008), ==, 2);
    qtest_quit(qts);
    unlink(path);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    qtest_add_data_func("/ingenic-isp-bayer/t31/orders", &t31, test_orders);
    qtest_add_data_func("/ingenic-isp-bayer/t23/orders", &t23, test_orders);
    qtest_add_data_func("/ingenic-isp-bayer/t41/orders", &t41, test_orders);
    qtest_add_data_func("/ingenic-isp-bayer/t21/orders", &t21, test_orders);
    qtest_add_data_func("/ingenic-isp-bayer/t32/orders", &t32, test_orders);
    qtest_add_data_func("/ingenic-isp-bayer/t40/orders", &t40, test_orders);
    qtest_add_data_func("/ingenic-isp-bayer/t31/flip", &flip_jxf37, test_flip);
    qtest_add_data_func("/ingenic-isp-bayer/t41/flip", &flip_cv2003, test_flip);
    qtest_add_data_func("/ingenic-isp-bayer/t41/flip-cv8001", &flip_cv8001,
                        test_flip);
    qtest_add_data_func("/ingenic-isp-bayer/t31/flip-jxh62", &flip_jxh62,
                        test_flip);
    qtest_add_data_func("/ingenic-isp-bayer/t31/flip-os03b10", &flip_os03b10,
                        test_flip);
    qtest_add_data_func("/ingenic-isp-bayer/t31/flip-os02g10", &flip_os02g10,
                        test_flip);
    qtest_add_data_func("/ingenic-isp-bayer/t23/flip-os02n10", &flip_os02n10,
                        test_flip);
    qtest_add_data_func("/ingenic-isp-bayer/t21/flip-ov2735b", &flip_ov2735b,
                        test_flip);
    qtest_add_data_func("/ingenic-isp-bayer/t21/flip-gc2023", &flip_gc2023,
                        test_flip);
    qtest_add_data_func("/ingenic-isp-bayer/t31/flip-jxf37p", &flip_jxf37p,
                        test_flip);
    qtest_add_data_func("/ingenic-isp-bayer/t23/flip-jxf37p", &flip_jxf37p_t23,
                        test_flip);
    qtest_add_data_func("/ingenic-isp-bayer/t23/flip-os02n10s1",
                        &flip_os02n10s1, test_flip);
    qtest_add_data_func("/ingenic-isp-bayer/t21/flip-jxf23", &flip_jxf23,
                        test_flip);
    qtest_add_data_func("/ingenic-isp-bayer/t21/flip-jxf22", &flip_jxf22,
                        test_flip);
    qtest_add_func("/ingenic-isp-bayer/t31/unknown", test_unknown);
    qtest_add_data_func("/ingenic-isp-bayer/t32/two-gc13b0", &two_gc13b0,
                        test_two);
    qtest_add_data_func("/ingenic-isp-bayer/t32/two-gc5613", &two_gc5613,
                        test_two);
    qtest_add_data_func("/ingenic-isp-bayer/t21/two-os05a10", &two_os05a10,
                        test_two);
    qtest_add_func("/ingenic-isp-bayer/t31/raw", test_raw);
    qtest_add_data_func("/ingenic-isp-bayer/t31/mask", &mask_t31, test_mask);
    qtest_add_data_func("/ingenic-isp-bayer/t21/mask", &mask_t21, test_mask);
    qtest_add_data_func("/ingenic-isp-bayer/t32/mask", &mask_t32, test_mask);
    qtest_add_data_func("/ingenic-isp-bayer/t32/mask-088", &mask_t32_88,
                        test_mask);
    qtest_add_data_func("/ingenic-isp-bayer/t32/mask-008", &mask_t32_08,
                        test_mask);
    qtest_add_data_func("/ingenic-isp-bayer/t33/mask", &mask_t33, test_mask);
    qtest_add_data_func("/ingenic-isp-bayer/t40/mask", &mask_t40, test_mask);
    qtest_add_data_func("/ingenic-isp-bayer/t40/mask-008", &mask_t40_08,
                        test_mask);
    qtest_add_data_func("/ingenic-isp-bayer/t40/mask-078", &mask_t40_78,
                        test_mask);
    qtest_add_data_func("/ingenic-isp-bayer/t20/apical", "ingenic-t20",
                        test_apical);
    qtest_add_data_func("/ingenic-isp-bayer/t30/apical", "ingenic-t30",
                        test_apical);
    qtest_add_data_func("/ingenic-isp-bayer/t41/not-008", &t41, test_not_here);
    qtest_add_data_func("/ingenic-isp-bayer/t40/not-here", &t40, test_not_here);
    qtest_add_data_func("/ingenic-isp-bayer/t32/not-here", &t32, test_not_here);
    qtest_add_func("/ingenic-isp-bayer/t31/migrate", test_migrate);
    return g_test_run();
}
