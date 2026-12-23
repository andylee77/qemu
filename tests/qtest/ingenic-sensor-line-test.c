/*
 * QTest testcases for the GC4023's line rate on a T41: the PLL registers
 * 0x061d and 0x061e its driver's table writes tell the table, and with the
 * frame length (0x0340) the frame rate the sensor streams at. Thingino's 30
 * fps table (0x22, 0x78) runs 45000 lines a second whatever the frame
 * length, the unpatched mode 0's (0x21, 0x50) 37500, mode 1's (0x21, 0x6c)
 * 50625, the 20 fps one's (0x21, 0x60) 45000. Other parts' GC4023 keep
 * 45000 whatever the PLL registers (a T20's, here).
 *
 * And the CV2005's frame rate on a T33: the frame length (VMAX 0x301d:0x301c)
 * over the line rate its PLL registers and line length (HMAX 0x3021:0x3020)
 * give, 54360 lines a second at HMAX 1242 whatever the frame length: 15 fps
 * at VMAX 3624, the driver's mode, and what its set_fps writes for another.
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
#define CPM_CIMCDR      0x10000090
#define I2C0            0x10050000
#define SECONDS         4

static void write_reg(QTestState *qts, unsigned reg_bytes, uint16_t reg,
                      uint8_t val)
{
    if (reg_bytes > 1) {
        qtest_writel(qts, I2C0 + 0x10, reg >> 8);
    }
    qtest_writel(qts, I2C0 + 0x10, reg & 0xff);
    qtest_writel(qts, I2C0 + 0x10, 0x200 | val);
}

typedef struct {
    uint16_t reg;
    uint8_t val;
} Write;

/* The VIC's start; a T32's and T33's control register is 0x10 into it */
static uint32_t vic_start(const char *machine)
{
    return !strcmp(machine, "ingenic-t20") ? 0 :
           !strcmp(machine, "ingenic-t33") ? 0x80010 :
           !strcmp(machine, "ingenic-t21") ? 0x10000 :
           !strcmp(machine, "ingenic-t23") || !strcmp(machine, "ingenic-t31") ?
           0xe0000 : 0x80000;
}

/* Frames the sensor sends in SECONDS, @w written first */
static uint64_t frames_of(const char *machine, const char *model, uint8_t addr,
                          unsigned reg_bytes, const Write *w, unsigned n_w)
{
    QTestState *qts = qtest_initf("-machine %s -device image-sensor,"
                                  "mclk-gate=off,id=sens,model=%s,"
                                  "bus=i2c0,motion=off", machine, model);
    QDict *rsp;
    uint64_t n;

    qtest_writel(qts, CPM_CLKGR0, 0);
    qtest_writel(qts, CPM_CIMCDR, 0);
    if (!strcmp(machine, "ingenic-t20")) {
        qtest_writel(qts, ISP + 0x80000 + 0x10, 64);
        qtest_writel(qts, ISP + 0x80000 + 0x14, 64);
        qtest_writel(qts, ISP + 0x80000 + 0xb00, 13 | 1 << 9);
        qtest_writel(qts, ISP + 0x80000 + 0xb04, 64 << 16 | 64);
        qtest_writel(qts, ISP + 0x80000 + 0xb08, 0x400000);
        qtest_writel(qts, ISP + 0x80000 + 0xb20, 64);
        qtest_writel(qts, ISP + 0x80000 + 0xb24, 2);
    } else {
        qtest_writel(qts, ISP + 0x4, 128 << 16 | 64);
    }
    qtest_writel(qts, I2C0 + 0x6c, 0);
    qtest_writel(qts, I2C0 + 0x04, addr);
    qtest_writel(qts, I2C0 + 0x6c, 1);
    for (unsigned i = 0; i < n_w; i++) {
        write_reg(qts, reg_bytes, w[i].reg, w[i].val);
    }
    qtest_writel(qts, ISP + vic_start(machine), 1);
    qtest_clock_step(qts, 100000000);
    rsp = qtest_qmp(qts, "{'execute': 'qom-get', 'arguments': {"
                    "'path': '/machine/peripheral/sens', "
                    "'property': 'frames'}}");
    n = qdict_get_int(rsp, "return");
    qobject_unref(rsp);
    qtest_clock_step(qts, SECONDS * 1000000000ll);
    rsp = qtest_qmp(qts, "{'execute': 'qom-get', 'arguments': {"
                    "'path': '/machine/peripheral/sens', "
                    "'property': 'frames'}}");
    n = qdict_get_int(rsp, "return") - n;
    qobject_unref(rsp);
    qtest_quit(qts);
    return n;
}

static uint64_t frames(const char *machine, uint8_t pll1, uint8_t pll2,
                       uint16_t vts)
{
    const Write w[] = {
        { 0x061d, pll1 }, { 0x061e, pll2 }, { 0x0342, 0x04 }, { 0x0343, 0xb0 },
        { 0x0340, vts >> 8 }, { 0x0341, vts & 0xff },
    };

    return frames_of(machine, "gc4023", 0x29, 2, w, ARRAY_SIZE(w));
}

static void check(const char *machine, uint8_t pll1, uint8_t pll2,
                  uint16_t vts, unsigned rate)
{
    double want = (double)rate / vts * SECONDS;
    uint64_t got = frames(machine, pll1, pll2, vts);

    g_test_message("%s %02x %02x vts %u: %" PRIu64 " frames, want %.0f",
                   machine, pll1, pll2, vts, got, want);
    g_assert_cmpfloat(fabs(got - want), <=, 1.5);
}

static void test_t41(void)
{
    /* thingino's 30 fps table: the rate stays over the frame length */
    check("ingenic-t41", 0x22, 0x78, 1500, 45000);
    check("ingenic-t41", 0x22, 0x78, 1800, 45000);
    check("ingenic-t41", 0x22, 0x78, 3000, 45000);
    /* the driver's own, unpatched */
    check("ingenic-t41", 0x21, 0x50, 1875, 37500);
    check("ingenic-t41", 0x21, 0x6c, 2025, 50625);
    check("ingenic-t41", 0x21, 0x60, 2250, 45000);
    check("ingenic-t41", 0x21, 0x60, 3000, 45000);
}

static void test_other_parts(void)
{
    check("ingenic-t20", 0x22, 0x78, 1500, 45000);
    check("ingenic-t20", 0x21, 0x50, 1500, 45000);
}

/* The CV2005's init table's PLL and HMAX, then VMAX as the guest sets it */
static void check_cv2005(uint8_t pll, uint16_t hts, uint16_t vts, double want)
{
    const Write w[] = {
        { 0x3808, pll }, { 0x380a, 0x02 },
        { 0x3021, hts >> 8 }, { 0x3020, hts & 0xff },
        { 0x301d, vts >> 8 }, { 0x301c, vts & 0xff },
    };
    uint64_t got = frames_of("ingenic-t33", "cv2005", 0x35, 2, w,
                             ARRAY_SIZE(w));

    g_test_message("cv2005 pll %02x hts %u vts %u: %" PRIu64 " frames, want "
                   "%.0f", pll, hts, vts, got, want * SECONDS);
    g_assert_cmpfloat(fabs(got - want * SECONDS), <=, 1.5);
}

static void test_cv2005(void)
{
    /* the driver's mode: HMAX 1242, VMAX 3624, 15 fps */
    check_cv2005(0x64, 1242, 3624, 15);
    /* set_fps keeps sclk = HMAX x VMAX x 15: VMAX 3624 * 15 / fps */
    check_cv2005(0x64, 1242, 1812, 30);
    check_cv2005(0x64, 1242, 7248, 7.5);
    /* the line rate follows the line length: twice HMAX, half the lines */
    check_cv2005(0x64, 2484, 3624, 7.5);
    /* another PLL is none of the driver's: the "fps" property's 30 stands */
    check_cv2005(0x65, 1242, 3624, 30);
}

/*
 * The models whose frame rate follows the frame length and line length of
 * their drivers' init tables: the registers (high byte first), the values
 * the table writes and the fps they give
 */
typedef struct {
    const char *model, *machine;
    uint8_t addr, reg_bytes;
    uint16_t hts_reg[2], vts_reg[2];
    uint16_t hts, vts;
    double fps;
    bool stream_on;             /* streams while 0x0100 is set */
} Row;

static const Row rows[] = {
    { "sc1a4t", "ingenic-t23", 0x30, 2,
      { 0x320c, 0x320d }, { 0x320e, 0x320f }, 1600, 3000, 15, true },
    { "sc2232", "ingenic-t21", 0x30, 2,
      { 0x320c, 0x320d }, { 0x320e, 0x320f }, 2080, 1500, 25, true },
    { "sc2235", "ingenic-t23", 0x30, 2,
      { 0x320c, 0x320d }, { 0x320e, 0x320f }, 2250, 1440, 25, true },
    { "sc2235", "ingenic-t31", 0x30, 2,
      { 0x320c, 0x320d }, { 0x320e, 0x320f }, 2250, 1440, 25, true },
    { "sc223a", "ingenic-t31", 0x30, 2,
      { 0x320c, 0x320d }, { 0x320e, 0x320f }, 2250, 1440, 25, true },
    { "sc223a", "ingenic-t40", 0x30, 2,
      { 0x320c, 0x320d }, { 0x320e, 0x320f }, 2250, 1440, 25, true },
    { "sc2310", "ingenic-t20", 0x30, 2,
      { 0x320c, 0x320d }, { 0x320e, 0x320f }, 1125, 1440, 25, true },
    { "sc2310", "ingenic-t23", 0x30, 2,
      { 0x320c, 0x320d }, { 0x320e, 0x320f }, 1100, 1125, 30, true },
    { "sc2310", "ingenic-t31", 0x30, 2,
      { 0x320c, 0x320d }, { 0x320e, 0x320f }, 1125, 1440, 25, true },
    { "sc2310", "ingenic-t40", 0x30, 2,
      { 0x320c, 0x320d }, { 0x320e, 0x320f }, 1125, 1440, 25, true },
    { "sc2331", "ingenic-t23", 0x30, 2,
      { 0x320c, 0x320d }, { 0x320e, 0x320f }, 2124, 1130, 30, true },
    { "sc2331", "ingenic-t40", 0x30, 2,
      { 0x320c, 0x320d }, { 0x320e, 0x320f }, 2124, 1130, 30, true },
    { "sc301iot", "ingenic-t23", 0x30, 2,
      { 0x320c, 0x320d }, { 0x320e, 0x320f }, 1125, 1920, 25, true },
    { "sc301iot", "ingenic-t31", 0x30, 2,
      { 0x320c, 0x320d }, { 0x320e, 0x320f }, 1125, 1920, 25, true },
    { "sc5235", "ingenic-t20", 0x30, 2,
      { 0x320c, 0x320d }, { 0x320e, 0x320f }, 1500, 2666, 15, true },
    { "sc5235", "ingenic-t23", 0x30, 2,
      { 0x320c, 0x320d }, { 0x320e, 0x320f }, 1500, 2666, 15, true },
    { "sc5235", "ingenic-t40", 0x30, 2,
      { 0x320c, 0x320d }, { 0x320e, 0x320f }, 1500, 2666, 15, true },
    { "sc835hai", "ingenic-t41", 0x30, 2,
      { 0x320c, 0x320d }, { 0x320e, 0x320f }, 2100, 2400, 25, true },
    { "jxf37", "ingenic-t23", 0x40, 1, { 0x21, 0x20 }, { 0x23, 0x22 },
      1280, 1350, 25 },
    { "jxf37", "ingenic-t31", 0x40, 1, { 0x21, 0x20 }, { 0x23, 0x22 },
      1280, 1350, 25 },
    { "jxf37", "ingenic-t40", 0x40, 1, { 0x21, 0x20 }, { 0x23, 0x22 },
      1280, 1350, 25 },
    { "jxk04", "ingenic-t40", 0x40, 1, { 0x21, 0x20 }, { 0x23, 0x22 },
      800, 1500, 15 },
    { "jxq03", "ingenic-t23", 0x40, 1, { 0x21, 0x20 }, { 0x23, 0x22 },
      900, 1600, 25 },
    { "jxq03", "ingenic-t31", 0x40, 1, { 0x21, 0x20 }, { 0x23, 0x22 },
      900, 1600, 25 },
    { "jxq03", "ingenic-t40", 0x40, 1, { 0x21, 0x20 }, { 0x23, 0x22 },
      900, 1600, 25 },
    { "jxq03p", "ingenic-t23", 0x40, 1, { 0x21, 0x20 }, { 0x23, 0x22 },
      900, 1600, 25 },
    { "jxq03p", "ingenic-t31", 0x40, 1, { 0x21, 0x20 }, { 0x23, 0x22 },
      900, 1600, 25 },
    { "cv8001", "ingenic-t40", 0x35, 2, { 0x302d, 0x302c }, { 0x3029, 0x3028 },
      608, 6604, 20 },
    { "ov2710", "ingenic-t20", 0x36, 2, { 0x380c, 0x380d }, { 0x380e, 0x380f },
      2420, 1324, 25 },
};

static void check_row(const Row *r, unsigned hts_mul)
{
    const Write w[] = {
        { r->hts_reg[0], r->hts * hts_mul >> 8 },
        { r->hts_reg[1], r->hts * hts_mul & 0xff },
        { r->vts_reg[0], r->vts >> 8 }, { r->vts_reg[1], r->vts & 0xff },
        { 0x0100, 1 },
    };
    double want = r->fps / hts_mul * SECONDS;
    uint64_t got = frames_of(r->machine, r->model, r->addr, r->reg_bytes, w,
                             ARRAY_SIZE(w) - !r->stream_on);

    g_test_message("%s on %s hts %u vts %u: %" PRIu64 " frames, want %.1f",
                   r->model, r->machine, r->hts * hts_mul, r->vts, got, want);
    g_assert_cmpfloat(fabs(got - want), <=, 1.5);
}

static void test_rows(void)
{
    for (unsigned i = 0; i < ARRAY_SIZE(rows); i++) {
        if (qtest_has_machine(rows[i].machine)) {
            /* the driver's table, then a line twice as long: half the rate */
            check_row(&rows[i], 1);
            check_row(&rows[i], 2);
        }
    }
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    if (qtest_has_machine("ingenic-t41")) {
        qtest_add_func("sensor-line/gc4023-t41", test_t41);
        qtest_add_func("sensor-line/gc4023-other-parts", test_other_parts);
    }
    if (qtest_has_machine("ingenic-t33")) {
        qtest_add_func("sensor-line/cv2005", test_cv2005);
    }
    qtest_add_func("sensor-line/driver-tables", test_rows);
    return g_test_run();
}
