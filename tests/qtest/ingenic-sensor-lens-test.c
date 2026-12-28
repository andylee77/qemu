/*
 * QTest testcase for the image sensor's lens: the T31's AF statistics, as
 * its tx-isp firmware sets the block up for 1920x1080, are highest with the
 * focus at the best place and fall off to both sides, the best place moves
 * with the zoom and the subject's distance, a lens that does not blur (or
 * none) leaves the picture as it was, a motor driver's positions set the
 * lens, and a saved lens comes up the same
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "libqtest.h"
#include "qobject/qdict.h"
#include "qemu/bswap.h"

#define ISP             0x13300000
#define CPM_CLKGR0      0x10000020
#define W               1920
#define H               1080
#define FRAME_NS        100000000
#define T31_AF          0x01020000
#define BEST_MID        357     /* the focus step sharp at zoom 300, far away */

static void bits_get(const uint32_t *w, unsigned at, unsigned n, uint32_t *v)
{
    *v = 0;
    for (unsigned i = 0; i < n; i++) {
        *v |= ((w[(at + i) / 32] >> ((at + i) % 32)) & 1) << i;
    }
}

static QTestState *start_on(const char *machine, const char *opts)
{
    QTestState *qts = qtest_initf("-machine %s -device "
                                  "image-sensor,mclk-gate=off,model=jxf28,"
                                  "bus=i2c0,id=cam,%s", machine, opts);

    qtest_writel(qts, CPM_CLKGR0, 0);
    qtest_writel(qts, ISP + 0x4, W << 16 | H);
    qtest_writel(qts, ISP + 0xb0, 0xffffffff);
    /* AF: 8 x 8 zones of 238 x 134 from (1, 3) */
    qtest_writel(qts, ISP + 0xb804, 0x80018003);
    for (int i = 0; i < 4; i++) {
        qtest_writel(qts, ISP + 0xb808 + i * 4, 0xeeeeeeee);
        qtest_writel(qts, ISP + 0xb818 + i * 4, 0x86868686);
    }
    qtest_writel(qts, ISP + 0xb828, 0xc8f1);
    for (int i = 0; i < 4; i++) {
        qtest_writel(qts, ISP + 0xb8a8 + i * 4, T31_AF + i * 0x1000);
    }
    qtest_writel(qts, ISP + 0xb8b8, 3);
    qtest_writel(qts, ISP + 0xe0000, 1);            /* VIC start */
    qtest_clock_step(qts, FRAME_NS);
    return qts;
}

static QTestState *start(const char *opts)
{
    return start_on("ingenic-t31", opts);
}

static void set(QTestState *qts, const char *path, const char *prop, int v)
{
    QDict *r = qtest_qmp(qts, "{ 'execute': 'qom-set', 'arguments': { "
                         "'path': %s, 'property': %s, 'value': %d } }",
                         path, prop, v);

    g_assert_false(qdict_haskey(r, "error"));
    qobject_unref(r);
}

static void set64(QTestState *qts, const char *prop, uint32_t v)
{
    QDict *r = qtest_qmp(qts, "{ 'execute': 'qom-set', 'arguments': { "
                         "'path': '/machine/peripheral/cam', 'property': %s, "
                         "'value': %" PRIu32 " } }", prop, v);

    g_assert_false(qdict_haskey(r, "error"));
    qobject_unref(r);
}

static int64_t get(QTestState *qts, const char *path, const char *prop)
{
    QDict *r = qtest_qmp(qts, "{ 'execute': 'qom-get', 'arguments': { "
                         "'path': %s, 'property': %s } }", path, prop);
    QObject *o = qdict_get(r, "return");
    int64_t v = qobject_type(o) == QTYPE_QBOOL ?
                qdict_get_bool(r, "return") : qdict_get_int(r, "return");

    qobject_unref(r);
    return v;
}

/* The last frame's AF buffer, the 64 zones' words */
static void af_words(QTestState *qts, uint32_t *w)
{
    uint32_t i = qtest_readl(qts, ISP + 0xb8bc);

    g_assert_cmpuint(i, <, 4);
    qtest_memread(qts, T31_AF + i * 0x1000, w, 256 * 4);
    for (int k = 0; k < 256; k++) {
        w[k] = le32_to_cpu(w[k]);
    }
}

/* All the zones' four filters' sums, a few frames after the last change */
static uint64_t af_sharp(QTestState *qts)
{
    uint32_t w[256], v;
    uint64_t sum = 0;

    qtest_clock_step(qts, 3 * FRAME_NS);
    af_words(qts, w);
    for (int z = 0; z < 64; z++) {
        for (int f = 0; f < 4; f++) {
            bits_get(w + z * 4, f * 22, 22, &v);
            sum += v;
        }
    }
    return sum;
}

static uint64_t af_at(QTestState *qts, int focus)
{
    set(qts, "/machine/peripheral/cam", "focus", focus);
    return af_sharp(qts);
}

/* The statistics peak at the best place and fall off, both sides */
static void test_peak(void)
{
    QTestState *qts = start("lens=on,texture=40,zoom=300");
    static const int away[] = { 1, 2, 4, 8, 16, 32 };
    uint64_t prev = af_at(qts, BEST_MID), top = prev;

    g_assert_cmpuint(top, >, 0);
    for (int side = -1; side <= 1; side += 2) {
        prev = top;
        for (int i = 0; i < ARRAY_SIZE(away); i++) {
            int f = BEST_MID + side * away[i];
            uint64_t v;

            if (f < 0) {
                break;
            }
            v = af_at(qts, f);
            g_assert_cmpuint(v, <, prev);
            prev = v;
        }
    }
    /* far off, little is left */
    g_assert_cmpuint(prev, <, top / 2);
    qtest_quit(qts);
}


/*
 * Every ISP with an AF block, set up as its firmware sets it for the size:
 * @sharp steps a few frames and sums what the AF zones read, all four
 * filters, or the T10, T20 and T30's contrast
 */
typedef struct AfSoc {
    const char *name;
    QTestState *(*start)(const char *opts);
    uint64_t (*sharp)(QTestState *qts);
} AfSoc;

#define T41_ISP_W       1280
#define T41_ISP_H       720
#define T41_SEC         1000000000LL
#define T41_AF_BUF      0x01000000
#define T32_AF_BUF      0x01000000

static QTestState *start_t23(const char *opts)
{
    return start_on("ingenic-t23", opts);
}

/* A T21's block is the T31's, at 0x900 */
static QTestState *start_t21(const char *opts)
{
    QTestState *qts = qtest_initf("-machine ingenic-t21 -device "
                                  "image-sensor,mclk-gate=off,model=jxq03,"
                                  "bus=i2c0,id=cam,%s", opts);

    qtest_writel(qts, CPM_CLKGR0, 0);
    qtest_writel(qts, ISP + 0x4, W << 16 | H);
    qtest_writel(qts, ISP + 0x904, 0x80018003);
    for (int i = 0; i < 4; i++) {
        qtest_writel(qts, ISP + 0x908 + i * 4, 0xeeeeeeee);
        qtest_writel(qts, ISP + 0x918 + i * 4, 0x86868686);
        qtest_writel(qts, ISP + 0x9a8 + i * 4, T31_AF + i * 0x1000);
    }
    qtest_writel(qts, ISP + 0x928, 0xc8f1);
    qtest_writel(qts, ISP + 0x9b8, 3);
    qtest_writel(qts, ISP + 0x10000, 1);            /* VIC start */
    qtest_clock_step(qts, FRAME_NS);
    return qts;
}

static uint64_t sharp_t21(QTestState *qts)
{
    uint32_t w[256], v;
    uint64_t sum = 0;

    qtest_clock_step(qts, 3 * FRAME_NS);
    qtest_memread(qts, T31_AF + qtest_readl(qts, ISP + 0x9bc) * 0x1000, w,
                  sizeof(w));
    for (int z = 0; z < 64; z++) {
        for (int f = 0; f < 4; f++) {
            bits_get(w, z * 128 + f * 22, 22, &v);
            sum += v;
        }
    }
    return sum;
}

static void t41_wr(QTestState *qts, uint32_t off, uint32_t v)
{
    qtest_writel(qts, ISP + off, v);
}

/* A T40's or T41's, 15 x 15 zones of 84 x 47 of 1280 x 720 */
static QTestState *start_t41_on(const char *machine, const char *model,
                                const char *opts)
{
    QTestState *qts = qtest_initf("-machine %s -device image-sensor,"
                                  "mclk-gate=off,model=%s,bus=i2c0,id=cam,"
                                  "fps=1,%s", machine, model, opts);

    qtest_writel(qts, CPM_CLKGR0,
                 qtest_readl(qts, CPM_CLKGR0) & ~(1u << 23));
    qtest_writel(qts, 0x10000090, qtest_readl(qts, 0x10000090) & ~(1u << 27));
    t41_wr(qts, 0x80, T41_ISP_W << 16 | T41_ISP_H);
    t41_wr(qts, 0x40020, ~0u);
    t41_wr(qts, 0x1a004, 0xf001f003);
    for (int i = 0; i < 8; i++) {
        t41_wr(qts, 0x1a008 + i * 4, 84 << 16 | 84);
    }
    for (int i = 0; i < 4; i++) {
        t41_wr(qts, 0x1a028 + i * 4, 0x2f2f2f2f);
        t41_wr(qts, 0x1a0cc + i * 4, T41_AF_BUF + i * 0x1000);
    }
    t41_wr(qts, 0x1a038, 0xc8f1);
    t41_wr(qts, 0x1a0dc, 0x10103);
    t41_wr(qts, 0x80000, 1);                        /* VIC start */
    qtest_clock_step(qts, T41_SEC + 20000000);
    return qts;
}

static QTestState *start_t41(const char *opts)
{
    return start_t41_on("ingenic-t41", "gc4023", opts);
}

static QTestState *start_t40(const char *opts)
{
    return start_t41_on("ingenic-t40", "gc4653", opts);
}

/* The zones' rows of 17 bytes each, padded to 8 bytes */
static uint64_t sharp_t41(QTestState *qts)
{
    uint32_t w[1024], v;
    uint64_t sum = 0;

    qtest_clock_step(qts, 3 * T41_SEC);
    qtest_memread(qts, T41_AF_BUF + qtest_readl(qts, ISP + 0x1a0e0) * 0x1000,
                  w, sizeof(w));
    for (int y = 0; y < 15; y++) {
        for (int x = 0; x < 15; x++) {
            for (int f = 0; f < 4; f++) {
                bits_get(w + y * 64, x * 136 + f * 23, 23, &v);
                sum += v;
            }
        }
    }
    return sum;
}

/* A T32's, 8 x 8 zones of 160 x 90, in groups of 8 zones of 34 words */
static QTestState *start_t32(const char *opts)
{
    QTestState *qts = qtest_initf("-machine ingenic-t32 -device image-sensor,"
                                  "mclk-gate=off,model=gc4023,bus=i2c0,id=cam,"
                                  "fps=1,%s", opts);

    qtest_writel(qts, CPM_CLKGR0, 0);
    qtest_writel(qts, 0x10000090, 0);
    t41_wr(qts, 0x80, T41_ISP_W << 16 | T41_ISP_H);
    t41_wr(qts, 0x18040, 0x80018003);
    for (int i = 0; i < 4; i++) {
        t41_wr(qts, 0x18044 + i * 4, 160 << 16 | 160);
        t41_wr(qts, 0x18108 + i * 4, T32_AF_BUF + i * 0x1000);
    }
    for (int i = 0; i < 2; i++) {
        t41_wr(qts, 0x18064 + i * 4, 0x5a5a5a5a);
    }
    t41_wr(qts, 0x18074, 0xc8f1);
    t41_wr(qts, 0x18118, 3);
    t41_wr(qts, 0x80010, 1);                        /* VIC start */
    qtest_clock_step(qts, T41_SEC + 20000000);
    return qts;
}

static uint64_t sharp_t32(QTestState *qts)
{
    uint32_t w[1024], v;
    uint64_t sum = 0;

    qtest_clock_step(qts, 3 * T41_SEC);
    qtest_memread(qts, T32_AF_BUF + qtest_readl(qts, ISP + 0x1811c) * 0x1000,
                  w, sizeof(w));
    for (int y = 0; y < 8; y++) {
        for (int x = 0; x < 8; x++) {
            for (int f = 0; f < 4; f++) {
                bits_get(w + 2 + y * 34, x * 128 + f * 23, 23, &v);
                sum += v;
            }
        }
    }
    return sum;
}

#define CORE            (ISP + 0x80000)

/* The Apical cores': 15 x 15 zones, shift 3, threshold 1, mode 1 */
static QTestState *start_apical(const char *machine, uint32_t vic,
                                const char *model, const char *opts)
{
    QTestState *qts = qtest_initf("-machine %s -device image-sensor,"
                                  "mclk-gate=off,bus=i2c0,id=cam,model=%s,%s",
                                  machine, model, opts);

    qtest_writel(qts, CPM_CLKGR0, 0);
    qtest_writel(qts, CORE + 0x10, W);
    qtest_writel(qts, CORE + 0x14, H);
    qtest_writel(qts, CORE + 0x18, 3);
    qtest_writel(qts, CORE + 0x300, 0x1fe);
    qtest_writel(qts, CORE + 0x304, 0x100);
    qtest_writel(qts, CORE + 0x308, 0x100);
    qtest_writel(qts, CORE + 0x30c, 0x1ce);
    qtest_writel(qts, CORE + 0x80, 11 | 9 << 16);
    qtest_writel(qts, CORE + 0x884, 1);
    qtest_writel(qts, CORE + 0x88c, 3);
    qtest_writel(qts, CORE + 0x890, 0x0f0f);
    qtest_writel(qts, CORE + 0x898, 1);
    for (int i = 0; i < 225; i += 4) {
        qtest_writel(qts, CORE + 0x1e00 + i, 0x0f0f0f0f);
    }
    qtest_writel(qts, ISP + vic, 1);                /* VIC start */
    qtest_clock_step(qts, FRAME_NS);
    return qts;
}

static QTestState *start_t20(const char *opts)
{
    return start_apical("ingenic-t20", 0, "jxf22", opts);
}

static QTestState *start_t10(const char *opts)
{
    return start_apical("ingenic-t10", 0x20, "jxh42", opts);
}

static QTestState *start_t30(const char *opts)
{
    return start_apical("ingenic-t30", 0, "jxh62", opts);
}

/* What the 225 zones read in their low halves */
static uint64_t sharp_apical(QTestState *qts)
{
    uint64_t sum = 0;

    qtest_clock_step(qts, 3 * FRAME_NS);
    for (int z = 0; z < 225; z++) {
        sum += qtest_readl(qts, CORE + 0x8e80 + z * 4) & 0xffff;
    }
    return sum;
}

/* One clean peak at the best place, falling off to both sides */
static void check_soc(const AfSoc *soc)
{
    static const int away[] = { 1, 2, 4, 8, 16, 32 };
    QTestState *qts = soc->start("lens=on,texture=40,zoom=300,motion=off");
    uint64_t top, prev, v;
    GString *seen = g_string_new(soc->name);

    set(qts, "/machine/peripheral/cam", "focus", BEST_MID);
    top = soc->sharp(qts);
    g_assert_cmpuint(top, >, 0);
    g_string_append_printf(seen, ": %" PRIu64, top);
    for (int side = -1; side <= 1; side += 2) {
        prev = top;
        for (int i = 0; i < ARRAY_SIZE(away); i++) {
            set(qts, "/machine/peripheral/cam", "focus",
                BEST_MID + side * away[i]);
            v = soc->sharp(qts);
            g_string_append_printf(seen, " %+d:%" PRIu64, side * away[i], v);
            /* the tail of a low-pass can sit on a floor, but never rises */
            if (i < 3) {
                g_assert_cmpuint(v, <, prev);
            } else {
                g_assert_cmpuint(v, <=, prev);
            }
            prev = v;
        }
        g_assert_cmpuint(prev, <, top / 2);
    }
    /* and over the whole travel, no second peak */
    {
        uint64_t sweep[36];
        int top_at = 0;

        g_string_append(seen, "\n  travel:");
        for (int i = 0; i < ARRAY_SIZE(sweep); i++) {
            set(qts, "/machine/peripheral/cam", "focus", i * 20);
            sweep[i] = soc->sharp(qts);
            g_string_append_printf(seen, " %d:%" PRIu64, i * 20, sweep[i]);
            if (sweep[i] > sweep[top_at]) {
                top_at = i;
            }
        }
        /* the place of the peak is one of the steps by the best place */
        g_assert_cmpint(top_at * 20, >=, BEST_MID - 20);
        g_assert_cmpint(top_at * 20, <=, BEST_MID + 20);
        for (int i = 1; i < ARRAY_SIZE(sweep); i++) {
            if (i <= top_at) {
                g_assert_cmpuint(sweep[i], >=,
                                 sweep[i - 1] - sweep[i - 1] / 50);
            } else {
                g_assert_cmpuint(sweep[i], <=,
                                 sweep[i - 1] + sweep[i - 1] / 50);
            }
        }
    }
    g_test_message("%s", seen->str);
    g_string_free(seen, true);
    qtest_quit(qts);
}

static const AfSoc af_socs[] = {
    { "t23", start_t23, af_sharp },
    { "t21", start_t21, sharp_t21 },
    { "t32", start_t32, sharp_t32 },
    { "t40", start_t40, sharp_t41 },
    { "t41", start_t41, sharp_t41 },
    { "t20", start_t20, sharp_apical },
    { "t10", start_t10, sharp_apical },
    { "t30", start_t30, sharp_apical },
};

static void test_socs(const void *data)
{
    check_soc(data);
}

/* The focus step in [@lo, @hi] with the highest statistics */
static int af_argmax(QTestState *qts, int lo, int hi)
{
    uint64_t top = 0;
    int at = lo;

    for (int f = lo; f <= hi; f++) {
        uint64_t v = af_at(qts, f);

        if (v > top) {
            top = v;
            at = f;
        }
    }
    return at;
}

/*
 * The ISP's Bayer order against the sensor's remaps the picture after the
 * lens has blurred it, as a sensor samples the blur and the ISP demosaics
 * the samples. An order that only swaps red and blue keeps the peak; one
 * that puts the greens elsewhere makes a zipper on the coloured bars that
 * no blur takes out, and the statistics have no peak left, as a camera
 * demosaiced wrongly would not.
 */
static void test_remap(void)
{
    QTestState *qts = start("lens=on,texture=40,zoom=300");

    for (int code = 0; code < 4; code++) {
        uint64_t lo, top, hi;

        qtest_writel(qts, ISP + 0x8, code);
        lo = af_at(qts, BEST_MID - 8);
        top = af_at(qts, BEST_MID);
        hi = af_at(qts, BEST_MID + 8);
        g_test_message("order %d: -8 %" PRIu64 " best %" PRIu64 " +8 %"
                       PRIu64, code, lo, top, hi);
        if (code < 2) {
            g_assert_cmpuint(top, >, lo * 3 / 2);
            g_assert_cmpuint(top, >, hi * 3 / 2);
        } else {
            g_assert_cmpuint(top, <, lo * 13 / 10);
            g_assert_cmpuint(top, <, hi * 13 / 10);
        }
    }
    qtest_quit(qts);
}

/* The zoom and the distance move the best place */
static void test_best(void)
{
    QTestState *qts = start("lens=on,texture=40,zoom=300");

    g_assert_cmpint(af_argmax(qts, 345, 370), ==, BEST_MID);
    /* a subject at 1 m wants 9.5 steps more at 9.7 mm */
    set(qts, "/machine/peripheral/cam", "subject-distance", 1000);
    g_assert_cmpint(af_argmax(qts, 350, 380), ==, 367);
    set(qts, "/machine/peripheral/cam", "subject-distance", 0);
    /* half way through the zoom the curve is at 497.6 */
    set(qts, "/machine/peripheral/cam", "zoom", 200);
    g_assert_cmpint(af_argmax(qts, 485, 510), ==, 498);
    qtest_quit(qts);
}

/* No lens, or a lens that does not blur, out of focus: the same bytes */
static void test_unused(void)
{
    QTestState *a = start("texture=40"),
                *b = start("lens=on,lens-blur=0,texture=40,focus=300");
    uint32_t wa[256], wb[256];

    qtest_clock_step(a, 3 * FRAME_NS);
    qtest_clock_step(b, 3 * FRAME_NS);
    af_words(a, wa);
    af_words(b, wb);
    for (int z = 0; z < 64; z++) {
        for (int k = 0; k < 4; k++) {
            /* the tag in the top bits is the frame's: the same frames */
            g_assert_cmphex(wa[z * 4 + k] & 0x3fffffff, ==,
                            wb[z * 4 + k] & 0x3fffffff);
        }
    }
    qtest_quit(b);
    qtest_quit(a);
}

/* A motor driver's positions are the lens' zoom and focus, in steps */
static void test_motor(void)
{
    QTestState *qts = qtest_init("-machine ingenic-t31 "
                                 "-device image-sensor,model=jxf28,"
                                 "bus=i2c0,id=cam "
                                 "-device ms419xx,id=ms,bus=ssi0,cs=0,"
                                 "lens=cam,lens-zoom=0,lens-focus=1");

    g_assert_cmpint(get(qts, "/machine/peripheral/cam", "lens"), ==, 1);
    set(qts, "/machine/peripheral/ms", "position-ab", 64 * 25);
    set(qts, "/machine/peripheral/ms", "position-cd", 64 * 77 + 5);
    g_assert_cmpint(get(qts, "/machine/peripheral/cam", "zoom"), ==, 25);
    g_assert_cmpint(get(qts, "/machine/peripheral/cam", "focus"), ==, 77);
    qtest_quit(qts);
}

/* Two chips, one for the zoom and one for the focus; a reset puts both to 0 */
static void test_two_chips(void)
{
    QTestState *qts = qtest_init("-machine ingenic-t31 "
                                 "-device image-sensor,model=jxf28,"
                                 "bus=i2c0,id=cam,lens=on "
                                 "-device ms419xx,id=a,bus=ssi0,cs=0,"
                                 "lens=cam,lens-zoom=0 "
                                 "-device ms419xx,id=b,bus=ssi0,cs=1,"
                                 "lens=cam,lens-focus=1,lens-step=32");
    char *tree;

    set(qts, "/machine/peripheral/a", "position-ab", 64 * 25);
    set(qts, "/machine/peripheral/a", "position-cd", 64 * 99);
    set(qts, "/machine/peripheral/b", "position-ab", 64 * 98);
    set(qts, "/machine/peripheral/b", "position-cd", 64 * 77);
    /* chip a's axis AB is the zoom, chip b's CD the focus, in b's steps */
    g_assert_cmpint(get(qts, "/machine/peripheral/cam", "zoom"), ==, 25);
    g_assert_cmpint(get(qts, "/machine/peripheral/cam", "focus"), ==, 154);
    tree = qtest_hmp(qts, "info qtree");
    g_assert_nonnull(strstr(tree, "lens-focus = 1"));
    g_free(tree);
    qtest_qmp_assert_success(qts, "{ 'execute': 'system_reset' }");
    qtest_qmp_eventwait(qts, "RESET");
    g_assert_cmpint(get(qts, "/machine/peripheral/b", "position-cd"), ==, 0);
    g_assert_cmpint(get(qts, "/machine/peripheral/cam", "zoom"), ==, 0);
    g_assert_cmpint(get(qts, "/machine/peripheral/cam", "focus"), ==, 0);
    qtest_quit(qts);
}

/* A GPIO stepper's rotor, in steps of "lens-step", is the lens' place */
static void test_stepper(void)
{
    QTestState *qts = qtest_init("-machine ingenic-t31 "
                                 "-device image-sensor,model=jxf28,"
                                 "bus=i2c0,id=cam "
                                 "-device gpio-stepper,id=gs,phase0=54,"
                                 "phase1=53,phase2=52,phase3=51,range=900,"
                                 "lens=cam,lens-axis=focus,lens-step=4");

    g_assert_cmpint(get(qts, "/machine/peripheral/cam", "lens"), ==, 1);
    set(qts, "/machine/peripheral/gs", "position", 4 * 30 + 3);
    g_assert_cmpint(get(qts, "/machine/peripheral/cam", "focus"), ==, 30);
    set(qts, "/machine/peripheral/gs", "position", 0);
    g_assert_cmpint(get(qts, "/machine/peripheral/cam", "focus"), ==, 0);
    qtest_quit(qts);
}

/*
 * Pictures of every tiny size, and values of the lens that no one sets in
 * earnest: nothing breaks (run under the sanitizers to see)
 */
static void test_extremes(void)
{
    static const uint32_t big[] = { 0, 1, 2, 399, 400, 401, 99999,
                                    0x7fffffff, 0x80000000, 0xffffffff };
    QTestState *qts = start("lens=on,texture=40,zoom=300,motion=off");
    static const uint32_t tiny[] = { 0, 1, 2, 3, 5, 7 };
    static const uint32_t wide[][2] = {
        { 1920, 1 }, { 1, 1080 }, { 1919, 3 }
    };
    int n = 0;

    for (int i = 0; i < ARRAY_SIZE(tiny); i++) {
        for (int j = 0; j < ARRAY_SIZE(tiny); j++, n++) {
            qtest_writel(qts, ISP + 0x4, tiny[i] << 16 | tiny[j]);
            set64(qts, "focus", big[n % ARRAY_SIZE(big)]);
            set64(qts, "zoom", big[n * 3 % ARRAY_SIZE(big)]);
            qtest_clock_step(qts, 2 * FRAME_NS);
        }
    }
    for (int i = 0; i < ARRAY_SIZE(wide); i++) {
        qtest_writel(qts, ISP + 0x4, wide[i][0] << 16 | wide[i][1]);
        set64(qts, "focus", 100 * i);
        qtest_clock_step(qts, 2 * FRAME_NS);
    }
    qtest_writel(qts, ISP + 0x4, 3 << 16 | 3);
    for (int i = 0; i < ARRAY_SIZE(big); i++) {
        set64(qts, "focus", big[i]);
        set64(qts, "subject-distance", big[(i + 1) % ARRAY_SIZE(big)]);
        set64(qts, "lens-blur", big[(i + 2) % ARRAY_SIZE(big)]);
        set64(qts, "texture", big[(i + 3) % ARRAY_SIZE(big)]);
        qtest_clock_step(qts, 2 * FRAME_NS);
    }
    qtest_writel(qts, ISP + 0x4, W << 16 | H);
    qtest_clock_step(qts, 2 * FRAME_NS);
    qtest_quit(qts);
}

static void wait_status(QTestState *qts, const char *key, const char *busy)
{
    for (int i = 0; i < 6000; i++) {
        QDict *rsp = qtest_qmp(qts, "{ 'execute': %s }", key);
        QDict *ret = qdict_get_qdict(rsp, "return");
        const char *st = qdict_get_try_str(ret, "status");
        bool done = st && strcmp(st, busy) && strcmp(st, "setup") &&
                    strcmp(st, "device");

        if (done) {
            g_assert_cmpstr(st, !=, "failed");
            qobject_unref(rsp);
            return;
        }
        qobject_unref(rsp);
        g_usleep(10000);
    }
    g_assert_not_reached();
}

static void test_migrate(void)
{
    const char *opts = "-device image-sensor,model=jxf28,bus=i2c0,id=cam,"
                       "lens=on,texture=30,zoom=120,focus=44,"
                       "subject-distance=2500,lens-blur=200";
    g_autofree char *path = g_strdup_printf("%s/lens-migrate-%d.state",
                                            g_get_tmp_dir(), getpid());
    g_autofree char *uri = g_strdup_printf("file:%s", path);
    QTestState *src = qtest_initf("-machine ingenic-t31 %s", opts), *dst;

    qtest_qmp_assert_success(src, "{ 'execute': 'stop' }");
    qtest_qmp_assert_success(src, "{ 'execute': 'migrate', 'arguments': "
                             "{ 'uri': %s } }", uri);
    wait_status(src, "query-migrate", "active");
    /* the destination is told nothing: the lens comes over the wire */
    dst = qtest_initf("-machine ingenic-t31 "
                      "-device image-sensor,model=jxf28,bus=i2c0,id=cam "
                      "-incoming %s", uri);
    wait_status(dst, "query-status", "inmigrate");
    g_assert_cmpint(get(dst, "/machine/peripheral/cam", "lens"), ==, 1);
    g_assert_cmpint(get(dst, "/machine/peripheral/cam", "zoom"), ==, 120);
    g_assert_cmpint(get(dst, "/machine/peripheral/cam", "focus"), ==, 44);
    g_assert_cmpint(get(dst, "/machine/peripheral/cam", "subject-distance"),
                    ==, 2500);
    g_assert_cmpint(get(dst, "/machine/peripheral/cam", "lens-blur"), ==, 200);
    g_assert_cmpint(get(dst, "/machine/peripheral/cam", "texture"), ==, 30);
    qtest_quit(dst);
    qtest_quit(src);
    unlink(path);
}

/* A snapshot of a machine without the link, the motors' places in it, put in */
static void test_migrate_link(void)
{
    const char *dev = "-machine ingenic-t31 -device image-sensor,"
                      "model=jxf28,bus=i2c0,id=cam -device ms419xx,id=ms,"
                      "bus=ssi0,cs=0,range=640";
    g_autofree char *path = g_strdup_printf("%s/lens-link-%d.state",
                                            g_get_tmp_dir(), getpid());
    g_autofree char *uri = g_strdup_printf("file:%s", path);
    QTestState *src = qtest_initf("%s", dev), *dst;

    set(src, "/machine/peripheral/ms", "position-ab", 64 * 5);
    set(src, "/machine/peripheral/ms", "position-cd", 64 * 2 + 9);
    qtest_qmp_assert_success(src, "{ 'execute': 'stop' }");
    qtest_qmp_assert_success(src, "{ 'execute': 'migrate', 'arguments': "
                             "{ 'uri': %s } }", uri);
    wait_status(src, "query-migrate", "active");
    dst = qtest_initf("%s,lens=cam,lens-zoom=0,lens-focus=1 -incoming %s",
                      dev, uri);
    wait_status(dst, "query-status", "inmigrate");
    g_assert_cmpint(get(dst, "/machine/peripheral/cam", "zoom"), ==, 5);
    g_assert_cmpint(get(dst, "/machine/peripheral/cam", "focus"), ==, 2);
    qtest_quit(dst);
    qtest_quit(src);
    unlink(path);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);

    qtest_add_func("sensor-lens/peak", test_peak);
    for (int i = 0; i < ARRAY_SIZE(af_socs); i++) {
        g_autofree char *name = g_strdup_printf("sensor-lens/peak-%s",
                                                af_socs[i].name);

        qtest_add_data_func(name, &af_socs[i], test_socs);
    }
    qtest_add_func("sensor-lens/best", test_best);
    qtest_add_func("sensor-lens/remap", test_remap);
    qtest_add_func("sensor-lens/unused", test_unused);
    qtest_add_func("sensor-lens/extremes", test_extremes);
    qtest_add_func("sensor-lens/motor", test_motor);
    qtest_add_func("sensor-lens/two-chips", test_two_chips);
    qtest_add_func("sensor-lens/stepper", test_stepper);
    qtest_add_func("sensor-lens/migrate", test_migrate);
    qtest_add_func("sensor-lens/migrate-link", test_migrate_link);
    return g_test_run();
}
