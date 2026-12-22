/*
 * QTest testcase for the image sensor's mains flicker: the white bar's
 * luma down the rows of a T20's picture, with an SC2336 at 25 or 30 fps
 * (1440 lines at 25 a second, 36000 lines/s, 4 lines to a row here, at
 * 25 or 24 fps), shows
 * bands at an integration time that is not a whole number of the light's
 * pulses (100 or 120 Hz), none at a whole number, bands that drift between
 * frames by the frame period's remainder, and the picture as it was with
 * the flicker off.
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include <math.h>
#include "libqtest.h"
#include "qobject/qdict.h"

#define ISP             0x13300000
#define CPM_CLKGR0      0x10000020
#define I2C0            0x10050000
#define T20_CORE        (ISP + 0x80000)
#define T20_WR          (T20_CORE + 0xb00)
#define T20_WR_UV       (T20_WR + 0x80)
#define BUF             0x00400000
#define W               64
#define H               360
#define BARS            (H * 2 / 3)     /* rows of the bars, then the ramp */
#define LINE_RATE       36000
#define REF             700             /* the SC2336's reference, lines */

static void qom_set(QTestState *qts, const char *prop, unsigned val)
{
    qtest_qmp_assert_success(qts, "{'execute': 'qom-set', 'arguments': {"
                             "'path': '/machine/peripheral/sens', "
                             "'property': %s, 'value': %d}}", prop, (int)val);
}

static uint64_t frame_ns(unsigned fps)
{
    return 1000000000 / fps;
}

static void write_reg(QTestState *qts, uint16_t reg, uint8_t val)
{
    qtest_writel(qts, I2C0 + 0x10, reg >> 8);
    qtest_writel(qts, I2C0 + 0x10, reg & 0xff);
    qtest_writel(qts, I2C0 + 0x10, 0x200 | val);
}

/* The integration time in lines (the field is in 1/32 lines), at 1x gain */
static void set_lines(QTestState *qts, unsigned lines, unsigned fps)
{
    unsigned it = lines << 5;

    qtest_writel(qts, I2C0 + 0x6c, 0);
    qtest_writel(qts, I2C0 + 0x04, 0x30);
    qtest_writel(qts, I2C0 + 0x6c, 1);
    write_reg(qts, 0x0100, 1);
    write_reg(qts, 0x3e00, it >> 16);
    write_reg(qts, 0x3e01, it >> 8 & 0xff);
    write_reg(qts, 0x3e02, it & 0xf0);
    write_reg(qts, 0x3e09, 0x00);
    write_reg(qts, 0x3e07, 0x80);
    qtest_clock_step(qts, frame_ns(fps) * 4);
}

static QTestState *start(unsigned fps, const char *extra, unsigned lines)
{
    QTestState *qts = qtest_initf("-machine ingenic-t20 -device image-sensor,"
                                  "mclk-gate=off,id=sens,model=sc2336,"
                                  "bus=i2c0,fps=%u,motion=off%s%s", fps,
                                  *extra ? "," : "", extra);

    qtest_writel(qts, CPM_CLKGR0, 0);
    qtest_writel(qts, T20_CORE + 0x10, W);
    qtest_writel(qts, T20_CORE + 0x14, H);
    qtest_writel(qts, T20_WR, 13 | 1 << 9);             /* NV12, on */
    qtest_writel(qts, T20_WR + 4, H << 16 | W);
    qtest_writel(qts, T20_WR + 8, BUF);
    qtest_writel(qts, T20_WR + 0x20, W);
    qtest_writel(qts, T20_WR + 0x24, 2);
    qtest_writel(qts, T20_WR_UV, 1 << 9);
    qtest_writel(qts, T20_WR_UV + 4, H / 2 << 16 | W);
    qtest_writel(qts, T20_WR_UV + 8, BUF + W * H);
    qtest_writel(qts, T20_WR_UV + 0x20, W);
    qtest_writel(qts, T20_WR_UV + 0x24, 2);
    qtest_writel(qts, ISP, 1);                          /* VIC start */
    qtest_clock_step(qts, frame_ns(fps) * 2);
    set_lines(qts, lines, fps);
    return qts;
}

/* The next frame's luma, all of it */
static void frame(QTestState *qts, unsigned fps, uint8_t *luma)
{
    qtest_clock_step(qts, frame_ns(fps));
    qtest_memread(qts, BUF, luma, W * H);
}

/* The white bar's luma down its rows, the next frame's */
static void column(QTestState *qts, unsigned fps, uint8_t *col)
{
    uint8_t luma[W * H];

    frame(qts, fps, luma);
    for (int y = 0; y < BARS; y++) {
        col[y] = luma[y * W + 4];
    }
}

static void spread(const uint8_t *col, int *lo, int *hi)
{
    *lo = 255;
    *hi = 0;
    for (int y = 0; y < BARS; y++) {
        *lo = MIN(*lo, col[y]);
        *hi = MAX(*hi, col[y]);
    }
}

/* the T20 ISP puts the white bar at 180 at the reference exposure */
static int luma_of(double light)
{
    return 16 + lround(164 * pow(MIN(light, 1.0), 1 / 2.2));
}

/* the white bar over a steady light: whole rows alike, to a code */
static void test_steady(const void *data)
{
    unsigned mains = GPOINTER_TO_UINT(data), lines = mains == 50 ? 360 : 300;
    g_autofree char *opt = g_strdup_printf("mains-hz=%u", mains);
    QTestState *qts = start(25, opt, lines);
    uint8_t col[BARS];
    int lo, hi;

    column(qts, 25, col);
    spread(col, &lo, &hi);
    g_test_message("%u Hz, %u lines: %d to %d", mains, lines, lo, hi);
    g_assert_cmpint(hi - lo, <=, 1);
    g_assert_cmpint(abs(lo - luma_of((double)lines / REF)), <=, 1);
    qtest_quit(qts);
}

/*
 * Off the period the bands swing the light by |sinc| of the window's phase
 * either way of its mean: 50 Hz at 500 lines (1.389 periods), 60 Hz at 400
 * (1.333)
 */
static void test_bands(const void *data)
{
    unsigned mains = GPOINTER_TO_UINT(data), lines = mains == 50 ? 500 : 400;
    g_autofree char *opt = g_strdup_printf("mains-hz=%u", mains);
    QTestState *qts = start(25, opt, lines);
    double half = M_PI * (lines / (double)LINE_RATE) * mains * 2;
    double amp = fabs(sin(half) / half);
    double e = (double)lines / REF;
    uint8_t col[BARS];
    int lo, hi;

    column(qts, 25, col);
    spread(col, &lo, &hi);
    g_test_message("%u Hz, %u lines: %d to %d, want %d to %d", mains, lines,
                   lo, hi, luma_of(e * (1 - amp)), luma_of(e * (1 + amp)));
    g_assert_cmpint(hi - lo, >, 10);
    g_assert_cmpint(abs(lo - luma_of(e * (1 - amp))), <=, 2);
    g_assert_cmpint(abs(hi - luma_of(e * (1 + amp))), <=, 2);
    qtest_quit(qts);
}

/* The rows the bands moved up between two frames, 0 to @period */
static int drift(const uint8_t *a, const uint8_t *b, int period)
{
    int best = -1, least = INT_MAX;

    for (int s = 0; s < period; s++) {
        int err = 0;

        for (int y = 0; y < 100; y++) {
            err += abs(b[y] - a[y + s]);
        }
        if (err < least) {
            least = err;
            best = s;
        }
    }
    return best;
}

/*
 * Between frames the bands move by the frame period's remainder of the
 * pulse's period: 40 ms is 4 periods of 100 Hz, 41.7 ms of 100 Hz 4 1/6
 * (60 of the 360 lines, 15 rows), 40 ms of 120 Hz 4 4/5 (60 of 75 rows),
 * 41.7 ms of 120 Hz 5. A frame shorter than the mode's lines would have
 * fewer lines to a row, so none of these are.
 */
static void test_drift(const void *data)
{
    static const struct {
        unsigned mains, fps, lines;
        int rows, period;
    } c[] = {
        { 50, 25, 500, 0, 90 }, { 50, 24, 500, 15, 90 },
        { 60, 25, 400, 60, 75 }, { 60, 24, 400, 0, 75 },
    };
    unsigned i = GPOINTER_TO_UINT(data);
    g_autofree char *opt = g_strdup_printf("mains-hz=%u", c[i].mains);
    QTestState *qts = start(c[i].fps, opt, c[i].lines);
    uint8_t a[BARS], b[BARS];

    column(qts, c[i].fps, a);
    column(qts, c[i].fps, b);
    g_test_message("%u Hz at %u fps: %d rows of %d", c[i].mains, c[i].fps,
                   drift(a, b, c[i].period), c[i].period);
    g_assert_cmpint(drift(a, b, c[i].period), ==, c[i].rows);
    qtest_quit(qts);
}

/* Off, and at depth 0, every byte is the steady picture's; on, and off again */
static void test_off(void)
{
    static uint8_t steady[W * H], zero[W * H], on[W * H], back[W * H];
    QTestState *qts = start(25, "", 500);
    QDict *rsp;

    frame(qts, 25, steady);
    g_test_message("steady frame md5 %s",
                   g_compute_checksum_for_data(G_CHECKSUM_MD5, steady,
                                               sizeof(steady)));
    qom_set(qts, "mains-hz", 50);
    qom_set(qts, "flicker-depth", 0);
    frame(qts, 25, zero);
    qom_set(qts, "flicker-depth", 100);
    frame(qts, 25, on);
    qom_set(qts, "mains-hz", 0);
    frame(qts, 25, back);
    g_assert(!memcmp(steady, zero, sizeof(steady)));
    g_assert(memcmp(steady, on, sizeof(steady)));
    g_assert(!memcmp(steady, back, sizeof(steady)));

    rsp = qtest_qmp(qts, "{'execute': 'qom-set', 'arguments': {"
                    "'path': '/machine/peripheral/sens', "
                    "'property': 'mains-hz', 'value': 55}}");
    g_assert(qdict_haskey(rsp, "error"));
    qobject_unref(rsp);
    rsp = qtest_qmp(qts, "{'execute': 'qom-set', 'arguments': {"
                    "'path': '/machine/peripheral/sens', "
                    "'property': 'flicker-depth', 'value': 101}}");
    g_assert(qdict_haskey(rsp, "error"));
    qobject_unref(rsp);
    qtest_quit(qts);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    if (qtest_has_machine("ingenic-t20")) {
        qtest_add_data_func("sensor-flicker/steady/50", GUINT_TO_POINTER(50),
                            test_steady);
        qtest_add_data_func("sensor-flicker/steady/60", GUINT_TO_POINTER(60),
                            test_steady);
        qtest_add_data_func("sensor-flicker/bands/50", GUINT_TO_POINTER(50),
                            test_bands);
        qtest_add_data_func("sensor-flicker/bands/60", GUINT_TO_POINTER(60),
                            test_bands);
        for (unsigned i = 0; i < 4; i++) {
            g_autofree char *name = g_strdup_printf("sensor-flicker/drift/%u",
                                                    i);

            qtest_add_data_func(name, GUINT_TO_POINTER(i), test_drift);
        }
        qtest_add_func("sensor-flicker/off", test_off);
    }
    return g_test_run();
}
