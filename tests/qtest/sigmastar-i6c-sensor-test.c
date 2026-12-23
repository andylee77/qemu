/*
 * QTest testcase for the SigmaStar Infinity6C boards' image sensors
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

/*
 * Each sensor on MIIC1 of the machine its board has, as the SigmaStar
 * driver sets it up: the GC4653 (ID and rate only) and the IMX335 on an
 * SSC377D, the GC8613 (the gc8613a model) on an SSC378DE, the IMX415 on an
 * SSC378QE and the SC438HAI on an SSC377.
 *
 * - The ID registers the driver reads answer its values over the bus.
 * - With the registers the driver's table leaves that fix the pixel clock
 *   and the line length, the VIF's frames (counted by the ISP) come at the
 *   driver's line rate over the frame length written: its 30 or 25 fps
 *   table value, then the value the driver writes for the board's rate.
 * - The integration time the driver writes, at the reference exposure,
 *   shows the scene as drawn in the ISP's AE statistics (a flat grey of
 *   luma 126 is 56 in linear light); twice the lines doubles it, and a
 *   gain step of the driver's multiplies it by that step's factor.
 */

#include "qemu/osdep.h"
#include <math.h>
#include "libqtest.h"

#define RIU                 0x1F000000
#define REG(bank, r)        (RIU + (bank) * 0x200 + (r) * 4)
#define DRAM                0x20000000

#define VIF(r)              REG(0x1308, (r))
#define ISP(r)              REG(0x1302, (r))
#define ISP1(r)             REG(0x1303, (r))
#define STA(r)              REG(0x131B, (r))
#define ISP_FRM_CNT         0x26
#define AE_MIU              0x00500000

#define MIIC(r)             REG(0x1115, (r))
#define MIIC_CONFIG         0x00
#define MIIC_CMD            0x01
#define MIIC_WDATA          0x02
#define MIIC_RDATA          0x03
#define MIIC_FLAG           0x04
#define WDATA_NACK          0x0100
#define RDATA_TRIGGER       0x0100
#define RDATA_NACK          0x0200

#define MS                  1000000LL
#define SECOND              1000000000LL

/* A picture of 640 x 352, AE blocks of 20 x 11 */
#define PIC_W               640
#define PIC_H               352

typedef struct Reg {
    uint16_t reg;
    uint8_t val;
} Reg;

typedef struct SensorRow {
    const char *name;
    const char *machine;
    const char *model;
    uint8_t addr;
    Reg id[3];
    /* the table's pixel clock and line length, and its start */
    Reg mode[8];
    uint16_t vts_reg[2];        /* high, low */
    uint32_t rate;              /* lines a second, the driver's */
    uint16_t vts[2];            /* the table's, the board rate's */
    /* the integration time's registers, as the driver writes them */
    struct {
        uint16_t reg;
        uint8_t mask;
        uint8_t shift;
    } it[3];
    int frac_bits;
    bool shutter;               /* the field is the frame length less it */
    /* lines at 1x that show the scene as is, 0: no exposure case */
    uint32_t ref;
    Reg gain1[4], gain2[4];     /* 1x, and a step of the driver's table */
    double gain2_f;
} SensorRow;

static const SensorRow rows[] = {
    { "gc4653", "ssc377d", "gc4653", 0x29,
      .id = { { 0x03f0, 0x46 }, { 0x03f1, 0x53 } },
      .mode = { { 0x0324, 0xc8 }, { 0x0326, 0x6c }, { 0x0335, 0x00 },
                { 0x0336, 0x6c }, { 0x0342, 0x06 }, { 0x0343, 0x40 } },
      .vts_reg = { 0x0340, 0x0341 }, .rate = 45000, .vts = { 1500, 1800 } },
    { "imx335", "ssc377d", "imx335", 0x1a,
      .id = { { 0x3003, 0x00 }, { 0x3033, 0x00 } },
      .mode = { { 0x314c, 0xb0 }, { 0x315a, 0x02 }, { 0x3168, 0x8f },
                { 0x316a, 0x7e }, { 0x3a01, 0x01 }, { 0x3034, 0x58 },
                { 0x3035, 0x02 }, { 0x3000, 0x00 } },
      .vts_reg = { 0x3031, 0x3030 }, .rate = 123750, .vts = { 4950, 6188 },
      .it = { { 0x3058, 0xff, 0 }, { 0x3059, 0xff, 8 },
              { 0x305a, 0x0f, 16 } },
      .shutter = true, .ref = 2200,
      .gain1 = { { 0x30e8, 0 }, { 0x30e9, 0 } },
      .gain2 = { { 0x30e8, 20 }, { 0x30e9, 0 } }, .gain2_f = 1.9953 },
    { "gc8613", "ssc378de", "gc8613a", 0x31,
      .id = { { 0x03f0, 0x86 }, { 0x03f2, 0x23 } },
      .mode = { { 0x0114, 0x03 }, { 0x0342, 0x03 }, { 0x0343, 0x20 },
                { 0x0100, 0x09 } },
      .vts_reg = { 0x0340, 0x0341 }, .rate = 67500, .vts = { 2250, 2700 },
      .it = { { 0x0202, 0x3f, 8 }, { 0x0203, 0xff, 0 } }, .ref = 1000,
      .gain1 = { { 0x0614, 0x00 }, { 0x0615, 0x00 }, { 0x00b8, 0x01 },
                 { 0x00b9, 0x00 } },
      .gain2 = { { 0x0614, 0x00 }, { 0x0615, 0x00 }, { 0x00b8, 0x02 },
                 { 0x00b9, 0x10 } }, .gain2_f = 2304 / 1024.0 },
    { "imx415", "ssc378qe", "imx415", 0x1a,
      .id = { { 0x3f12, 0x14 }, { 0x3f13, 0x75 } },
      .mode = { { 0x3033, 0x05 }, { 0x3118, 0xc6 }, { 0x3028, 0x4c },
                { 0x3029, 0x04 }, { 0x3002, 0x00 }, { 0x3000, 0x00 } },
      .vts_reg = { 0x3025, 0x3024 }, .rate = 67500, .vts = { 2250, 2700 },
      .it = { { 0x3050, 0xff, 0 }, { 0x3051, 0xff, 8 },
              { 0x3052, 0x0f, 16 } },
      .shutter = true, .ref = 1000,
      .gain1 = { { 0x3090, 0 }, { 0x3091, 0 } },
      .gain2 = { { 0x3090, 20 }, { 0x3091, 0 } }, .gain2_f = 1.9953 },
    { "sc438hai", "ssc377", "sc438hai", 0x30,
      .id = { { 0x3107, 0xce }, { 0x3108, 0x78 } },
      .mode = { { 0x36e9, 0x44 }, { 0x36ea, 0x0a }, { 0x36eb, 0x0c },
                { 0x36ec, 0x43 }, { 0x36ed, 0xaa }, { 0x320c, 0x07 },
                { 0x320d, 0x53 }, { 0x0100, 0x01 } },
      .vts_reg = { 0x320e, 0x320f }, .rate = 48000, .vts = { 1600, 2400 },
      .it = { { 0x3e00, 0x0f, 16 }, { 0x3e01, 0xff, 8 },
              { 0x3e02, 0xf0, 0 } },
      .frac_bits = 4, .ref = 720,
      .gain1 = { { 0x3e08, 0x00 }, { 0x3e09, 0x20 }, { 0x3e06, 0x00 },
                 { 0x3e07, 0x80 } },
      .gain2 = { { 0x3e08, 0x01 }, { 0x3e09, 0x20 }, { 0x3e06, 0x00 },
                 { 0x3e07, 0x80 } }, .gain2_f = 2 },
};

static void miic_step(QTestState *qts)
{
    g_assert_cmphex(qtest_readw(qts, MIIC(MIIC_FLAG)) & 1, ==, 1);
    qtest_writew(qts, MIIC(MIIC_FLAG), 1);
}

static void miic_start(QTestState *qts)
{
    qtest_writeb(qts, MIIC(MIIC_CMD), 1);
    miic_step(qts);
}

static void miic_stop(QTestState *qts)
{
    qtest_writeb(qts, MIIC(MIIC_CMD) + 1, 1);
    miic_step(qts);
}

static void miic_send(QTestState *qts, uint8_t byte)
{
    qtest_writeb(qts, MIIC(MIIC_WDATA), byte);
    miic_step(qts);
    g_assert_cmphex(qtest_readw(qts, MIIC(MIIC_WDATA)) & WDATA_NACK, ==, 0);
}

/* One register written, as the MI layer writes it: a 3-byte message */
static void sensor_write(QTestState *qts, const SensorRow *r, uint16_t reg,
                         uint8_t val)
{
    miic_start(qts);
    miic_send(qts, r->addr << 1);
    miic_send(qts, reg >> 8);
    miic_send(qts, reg & 0xff);
    miic_send(qts, val);
    miic_stop(qts);
}

/* One register read: the pointer, a repeated START, one byte */
static uint8_t sensor_read(QTestState *qts, const SensorRow *r, uint16_t reg)
{
    miic_start(qts);
    miic_send(qts, r->addr << 1);
    miic_send(qts, reg >> 8);
    miic_send(qts, reg & 0xff);
    miic_start(qts);
    miic_send(qts, r->addr << 1 | 1);
    qtest_writew(qts, MIIC(MIIC_RDATA), RDATA_TRIGGER | RDATA_NACK);
    miic_step(qts);
    miic_stop(qts);
    return qtest_readw(qts, MIIC(MIIC_RDATA)) & 0xff;
}

static void write_regs(QTestState *qts, const SensorRow *r, const Reg *regs,
                       int n)
{
    for (int i = 0; i < n && regs[i].reg; i++) {
        sensor_write(qts, r, regs[i].reg, regs[i].val);
    }
}

static void write_vts(QTestState *qts, const SensorRow *r, uint16_t vts)
{
    sensor_write(qts, r, r->vts_reg[0], vts >> 8);
    sensor_write(qts, r, r->vts_reg[1], vts & 0xff);
}

static int64_t frame_ns(const SensorRow *r, uint16_t vts)
{
    return vts * SECOND / r->rate;
}

static QTestState *sensor_start(const SensorRow *r)
{
    QTestState *qts = qtest_initf("-machine %s -device image-sensor,"
                                  "model=%s,bus=i2c1,grey=126,motion=off",
                                  r->machine, r->model);

    qtest_writew(qts, VIF(0x00), 0x8000);
    qtest_writew(qts, ISP(0x00), 1);
    qtest_writew(qts, ISP1(0x30), PIC_W - 1);
    qtest_writew(qts, ISP1(0x31), PIC_H - 1);
    qtest_writew(qts, STA(0x02), 0x1111);
    qtest_writew(qts, STA(0x03), 5);
    qtest_writew(qts, STA(0x08), AE_MIU >> 4 & 0xffff);
    qtest_writew(qts, STA(0x09), AE_MIU >> 20);
    qtest_writew(qts, STA(0x30), PIC_W / 32 - 1);
    qtest_writew(qts, STA(0x31), PIC_H / 32 - 1);

    qtest_writew(qts, MIIC(MIIC_CONFIG), 1);
    qtest_writew(qts, MIIC(MIIC_CONFIG), 0);
    return qts;
}

/* The table's mode and its frame length, then frames until they flow */
static void sensor_mode(QTestState *qts, const SensorRow *r)
{
    write_regs(qts, r, r->mode, ARRAY_SIZE(r->mode));
    write_vts(qts, r, r->vts[0]);
    /* The frame clock looks for the sensor 100 ms after reset */
    qtest_clock_step(qts, 101 * MS + 2 * frame_ns(r, r->vts[0]));
}

/* Frames the ISP counts in @ns */
static unsigned frames_in(QTestState *qts, int64_t ns)
{
    qtest_writew(qts, ISP(ISP_FRM_CNT), 0x8000);
    qtest_clock_step(qts, ns);
    return qtest_readw(qts, ISP(ISP_FRM_CNT)) & 0x7f;
}

static void test_id(const void *opaque)
{
    const SensorRow *r = opaque;
    QTestState *qts = sensor_start(r);

    for (int i = 0; i < ARRAY_SIZE(r->id) && r->id[i].reg; i++) {
        g_assert_cmphex(sensor_read(qts, r, r->id[i].reg), ==, r->id[i].val);
    }
    qtest_quit(qts);
}

static void test_rate(const void *opaque)
{
    const SensorRow *r = opaque;
    QTestState *qts = sensor_start(r);

    sensor_mode(qts, r);
    for (int i = 0; i < 2; i++) {
        unsigned want = 2 * r->rate / r->vts[i], got;

        write_vts(qts, r, r->vts[i]);
        qtest_clock_step(qts, 2 * frame_ns(r, r->vts[i]));
        got = frames_in(qts, 2 * SECOND);
        g_test_message("%s, %u lines: %u frames in 2 s", r->name, r->vts[i],
                       got);
        g_assert_cmpint(abs((int)got - (int)want), <=, 1);
    }
    qtest_quit(qts);
}

/* Every AE record's R, G, B and Y equal; returns their value */
static int ae_flat(QTestState *qts)
{
    uint8_t ae[0x1000];

    qtest_memread(qts, DRAM + AE_MIU, ae, sizeof(ae));
    for (int i = 0; i < sizeof(ae); i++) {
        g_assert_cmpuint(ae[i], ==, ae[0]);
    }
    return ae[0];
}

/* @lines of integration and a gain, then frames for both to land */
static int expose(QTestState *qts, const SensorRow *r, uint32_t lines,
                  const Reg *gain)
{
    uint32_t field = r->shutter ? r->vts[0] - lines : lines;

    field <<= r->frac_bits;
    for (int i = 0; i < ARRAY_SIZE(r->it) && r->it[i].reg; i++) {
        sensor_write(qts, r, r->it[i].reg,
                     field >> r->it[i].shift & r->it[i].mask);
    }
    write_regs(qts, r, gain, 4);
    qtest_clock_step(qts, 4 * frame_ns(r, r->vts[0]));
    return ae_flat(qts);
}

static void test_exposure(const void *opaque)
{
    const SensorRow *r = opaque;
    QTestState *qts = sensor_start(r);
    int v1, v2, vg;

    sensor_mode(qts, r);
    v1 = expose(qts, r, r->ref, r->gain1);
    g_assert_cmpint(v1, ==, 56);
    v2 = expose(qts, r, 2 * r->ref, r->gain1);
    g_assert_cmpint(abs(v2 - 2 * v1), <=, 2);
    vg = expose(qts, r, r->ref, r->gain2);
    g_assert_cmpint(abs(vg - (int)lround(v1 * r->gain2_f)), <=, 2);
    g_test_message("%s: AE %d at the reference, %d at twice it, %d at "
                   "%.3fx gain", r->name, v1, v2, vg, r->gain2_f);
    qtest_quit(qts);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);

    for (int i = 0; i < ARRAY_SIZE(rows); i++) {
        static const struct {
            const char *what;
            void (*fn)(const void *);
        } tests[] = {
            { "id", test_id },
            { "rate", test_rate },
            { "exposure", test_exposure },
        };

        for (int j = 0; j < ARRAY_SIZE(tests); j++) {
            g_autofree char *path =
                g_strdup_printf("/sigmastar-i6c/sensor/%s/%s", rows[i].name,
                                tests[j].what);

            if (tests[j].fn == test_exposure && !rows[i].ref) {
                continue;
            }
            qtest_add_data_func(path, &rows[i], tests[j].fn);
        }
    }
    return g_test_run();
}
