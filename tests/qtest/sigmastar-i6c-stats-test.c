/*
 * QTest testcase for the SigmaStar Infinity6C ISP's 3A statistics
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

/*
 * A GC4653 on MIIC1 sends 2560 x 1440 frames, through the VIF to the ISP,
 * set up as the MI layer leaves them on a camera: the statistics bank
 * (0x131B) with AE, AWB and both histogram windows on, taps 5, 4 and 5,
 * AE blocks of 80 x 45, AWB and histogram grids of 128 x 90 blocks of
 * 20 x 16, histogram window 0 the whole grid. At each frame's end the
 * ISP writes the statistics of the sensor's picture there, in linear
 * light with 255 the full scale.
 *
 * A flat grey of luma 126 is R = G = B = 128 in the picture, 56 in linear
 * light: every AE record is 56, 56, 56, 56, the AWB's carry the sensor's
 * raw response (R 144/256, B 105/256 of G: 31, 56, 23), every histogram
 * block is in bin 28. Twice the integration time, or twice the gain,
 * written to the sensor over I2C, doubles the values, until they clip at
 * 255. The histogram's bins sum to the blocks in its window. A write to
 * the sensor lands on the same frame with the scaler drawing the picture
 * too as without it. The sensor's "info" text is in the scaler's picture,
 * the machine's names first, and in none of the statistics.
 */

#include "qemu/osdep.h"
#include "libqtest.h"
#include "../../ui/vgafont.c"

#define RIU                 0x1F000000
#define REG(bank, r)        (RIU + (bank) * 0x200 + (r) * 4)
#define DRAM                0x20000000

#define VIF(r)              REG(0x1308, (r))
#define ISP(r)              REG(0x1302, (r))
#define ISP1(r)             REG(0x1303, (r))
#define STA(r)              REG(0x131B, (r))
#define PORT1(r)            REG(0x1254, (r))

#define AE_MIU              0x00500000
#define AWB_MIU             (AE_MIU + 0x1000)
#define HIST_MIU            (AE_MIU + 0x9700)
#define AE_MIU2             0x00600000
#define SCL_MIU             0x00700000
#define AWB_SIZE            (128 * 90 * 3)

#define MIIC(r)             REG(0x1115, (r))
#define MIIC_CONFIG         0x00
#define MIIC_CMD            0x01
#define MIIC_WDATA          0x02
#define MIIC_FLAG           0x04
#define GC4653_ADDR         0x29
#define IMX_ADDR            0x1a

#define MS                  1000000LL
#define FRAME               33333333LL      /* 30 frames a second */

static QTestState *stats_start_model(const char *model,
                                     const char *sensor_opts)
{
    QTestState *qts = qtest_initf("-machine ssc377d "
                                  "-device image-sensor,model=%s,"
                                  "bus=i2c1%s", model, sensor_opts);

    qtest_writew(qts, VIF(0x00), 0x8000);
    qtest_writew(qts, ISP(0x00), 1);
    qtest_writew(qts, ISP1(0x30), 2559);
    qtest_writew(qts, ISP1(0x31), 1439);

    qtest_writew(qts, STA(0x02), 0x1111);
    qtest_writew(qts, STA(0x03), 5);
    qtest_writew(qts, STA(0x04), 4);
    qtest_writew(qts, STA(0x05), 5);
    qtest_writew(qts, STA(0x08), AE_MIU >> 4 & 0xffff);
    qtest_writew(qts, STA(0x09), AE_MIU >> 20);
    qtest_writew(qts, STA(0x0a), AWB_MIU >> 4 & 0xffff);
    qtest_writew(qts, STA(0x0b), AWB_MIU >> 20);
    qtest_writew(qts, STA(0x0c), HIST_MIU >> 4 & 0xffff);
    qtest_writew(qts, STA(0x0d), HIST_MIU >> 20);
    qtest_writew(qts, STA(0x30), 79);
    qtest_writew(qts, STA(0x31), 44);
    qtest_writew(qts, STA(0x40), 19);
    qtest_writew(qts, STA(0x41), 15);
    qtest_writew(qts, STA(0x42), 127);
    qtest_writew(qts, STA(0x43), 89);
    qtest_writew(qts, STA(0x48), 3);
    qtest_writew(qts, STA(0x49), 1);
    qtest_writew(qts, STA(0x61), 19);
    qtest_writew(qts, STA(0x62), 15);
    qtest_writew(qts, STA(0x63), 127);
    qtest_writew(qts, STA(0x64), 89);
    qtest_writew(qts, STA(0x6a), 127);
    qtest_writew(qts, STA(0x6c), 89);

    qtest_writew(qts, MIIC(MIIC_CONFIG), 1);
    qtest_writew(qts, MIIC(MIIC_CONFIG), 0);

    /* The frame clock looks for the sensor 100 ms after reset */
    qtest_clock_step(qts, 101 * MS + 2 * FRAME);
    return qts;
}

static QTestState *stats_start(const char *sensor_opts)
{
    return stats_start_model("gc4653", sensor_opts);
}

static void miic_step(QTestState *qts)
{
    g_assert_cmphex(qtest_readw(qts, MIIC(MIIC_FLAG)) & 1, ==, 1);
    qtest_writew(qts, MIIC(MIIC_FLAG), 1);
}

/* One register of the sensor at @addr written, as its driver writes it */
static void sensor_write_at(QTestState *qts, uint8_t addr, uint16_t reg,
                            uint8_t val)
{
    const uint8_t bytes[] = { addr << 1, reg >> 8, reg & 0xff, val };

    qtest_writeb(qts, MIIC(MIIC_CMD), 1);
    miic_step(qts);
    for (int i = 0; i < ARRAY_SIZE(bytes); i++) {
        qtest_writeb(qts, MIIC(MIIC_WDATA), bytes[i]);
        miic_step(qts);
        g_assert_cmphex(qtest_readw(qts, MIIC(MIIC_WDATA)) & 0x100, ==, 0);
    }
    qtest_writeb(qts, MIIC(MIIC_CMD) + 1, 1);
    miic_step(qts);
}

static void sensor_write(QTestState *qts, uint16_t reg, uint8_t val)
{
    sensor_write_at(qts, GC4653_ADDR, reg, val);
}

/* The integration time in lines, the gain in 1/64ths, then frames to land */
static void expose(QTestState *qts, uint16_t lines, uint16_t gain64)
{
    sensor_write(qts, 0x0202, lines >> 8);
    sensor_write(qts, 0x0203, lines & 0xff);
    sensor_write(qts, 0x02b8, gain64 >> 6);
    sensor_write(qts, 0x02b9, gain64 & 0x3f);
    qtest_clock_step(qts, 4 * FRAME);
}

/* Every AE record's R, G, B and Y equal to @v; returns v */
static int ae_flat(QTestState *qts, uint32_t miu)
{
    uint8_t ae[0x1000];

    qtest_memread(qts, DRAM + miu, ae, sizeof(ae));
    for (int i = 0; i < sizeof(ae); i++) {
        g_assert_cmpuint(ae[i], ==, ae[0]);
    }
    return ae[0];
}

/* A window's 128 bins, u16 little-endian */
static void hist_read(QTestState *qts, uint32_t miu, uint16_t *h)
{
    uint8_t b[256];

    qtest_memread(qts, DRAM + miu, b, sizeof(b));
    for (int i = 0; i < 128; i++) {
        h[i] = b[2 * i] | b[2 * i + 1] << 8;
    }
}

/* The bins' sum; @bin the last bin with a count */
static uint32_t hist_sum(QTestState *qts, uint32_t miu, int *bin)
{
    uint16_t h[128];
    uint32_t sum = 0;

    hist_read(qts, miu, h);
    for (int i = 0; i < 128; i++) {
        sum += h[i];
        if (bin && h[i]) {
            *bin = i;
        }
    }
    return sum;
}

static void test_flat(void)
{
    QTestState *qts = stats_start(",grey=126,motion=off");
    g_autofree uint8_t *awb = g_malloc(AWB_SIZE);
    int bin = -1;

    g_assert_cmpint(ae_flat(qts, AE_MIU), ==, 56);

    qtest_memread(qts, DRAM + AWB_MIU, awb, AWB_SIZE);
    for (int i = 0; i < AWB_SIZE; i += 3) {
        g_assert_cmpuint(awb[i], ==, 31);
        g_assert_cmpuint(awb[i + 1], ==, 56);
        g_assert_cmpuint(awb[i + 2], ==, 23);
    }
    g_assert_cmpuint(qtest_readb(qts, DRAM + AWB_MIU + AWB_SIZE), ==, 0);

    g_assert_cmpuint(hist_sum(qts, HIST_MIU, &bin), ==, 128 * 90);
    g_assert_cmpint(bin, ==, 28);
    /* Window 1: one block at the origin */
    g_assert_cmpuint(hist_sum(qts, HIST_MIU + 0x100, &bin), ==, 1);
    g_assert_cmpint(bin, ==, 28);

    /* A new base takes the next frame's */
    qtest_writew(qts, STA(0x08), AE_MIU2 >> 4 & 0xffff);
    qtest_writew(qts, STA(0x09), AE_MIU2 >> 20);
    qtest_clock_step(qts, FRAME);
    g_assert_cmpint(ae_flat(qts, AE_MIU2), ==, 56);
    qtest_quit(qts);
}

static void test_exposure(void)
{
    QTestState *qts = stats_start(",grey=126,motion=off");
    int v1, v2, v4;

    /* 1100 lines at 1x: the picture as drawn */
    expose(qts, 1100, 64);
    v1 = ae_flat(qts, AE_MIU);
    g_assert_cmpint(v1, ==, 56);

    expose(qts, 2200, 64);
    v2 = ae_flat(qts, AE_MIU);
    g_assert_cmpint(abs(v2 - 2 * v1), <=, 2);

    /* The same from the gain */
    expose(qts, 1100, 128);
    g_assert_cmpint(ae_flat(qts, AE_MIU), ==, v2);

    expose(qts, 4400, 64);
    v4 = ae_flat(qts, AE_MIU);
    g_assert_cmpint(abs(v4 - 4 * v1), <=, 3);
    g_test_message("AE value at 1x, 2x, 4x the exposure: %d, %d, %d",
                   v1, v2, v4);

    /* Clipped at the full scale */
    expose(qts, 8800, 64);
    g_assert_cmpint(ae_flat(qts, AE_MIU), ==, 255);

    /* And back */
    expose(qts, 550, 64);
    g_assert_cmpint(abs(ae_flat(qts, AE_MIU) - v1 / 2), <=, 1);
    qtest_quit(qts);
}

/*
 * The IMX335's and the IMX415's gain code past its range: the picture is at
 * the full scale, as at the highest gain, and does not wrap to black
 */
static void test_gain_limit(void)
{
    static const struct {
        const char *model;
        uint16_t reg, max;      /* the gain code: low byte, then high */
        uint16_t vmax, shr;     /* low bytes of the frame length, shutter */
        uint16_t lines, dark;   /* a frame, and those before the shutter */
    } t[] = {
        { "imx335", 0x30e8, 0x7ff, 0x3030, 0x3058, 4950, 2750 },
        { "imx415", 0x3090, 0x1ff, 0x3024, 0x3050, 2250, 1250 },
    };

    for (int i = 0; i < ARRAY_SIZE(t); i++) {
        const uint16_t code[] = { 0, 240, 0x1ba, 0x1c9, t[i].max };
        QTestState *qts = stats_start_model(t[i].model,
                                            ",grey=126,motion=off");

        sensor_write_at(qts, IMX_ADDR, t[i].vmax, t[i].lines & 0xff);
        sensor_write_at(qts, IMX_ADDR, t[i].vmax + 1, t[i].lines >> 8);
        sensor_write_at(qts, IMX_ADDR, t[i].shr, t[i].dark & 0xff);
        sensor_write_at(qts, IMX_ADDR, t[i].shr + 1, t[i].dark >> 8);
        sensor_write_at(qts, IMX_ADDR, 0x3000, 0);
        for (int k = 0; k < ARRAY_SIZE(code); k++) {
            int v;

            sensor_write_at(qts, IMX_ADDR, t[i].reg, code[k] & 0xff);
            sensor_write_at(qts, IMX_ADDR, t[i].reg + 1, code[k] >> 8);
            qtest_clock_step(qts, 6 * FRAME);
            v = ae_flat(qts, AE_MIU);
            g_test_message("%s: code 0x%x, AE %d", t[i].model, code[k], v);
            if (code[k]) {
                g_assert_cmpint(v, ==, 255);
            } else {
                g_assert_cmpint(v, <, 255);
            }
        }
        qtest_quit(qts);
    }
}

/* The scaler's port 1 writes @w x @h to SCL_MIU, luma alone */
static void scl_port1(QTestState *qts, uint16_t w, uint16_t h)
{
    qtest_writew(qts, ISP(0x03), 1);
    qtest_writew(qts, PORT1(0x02), w / 16);
    qtest_writew(qts, PORT1(0x03), h);
    qtest_writew(qts, PORT1(0x05), w);
    qtest_writew(qts, PORT1(0x06), SCL_MIU >> 4 & 0xffff);
    qtest_writew(qts, PORT1(0x07), SCL_MIU >> 20);
    qtest_writew(qts, PORT1(0x00), 0x11);
}

/* The AE values of @n frames from a doubled gain on, the scaler on or off */
static void latch_run(bool scl, uint8_t *ae, int n)
{
    QTestState *qts = stats_start(",grey=126,motion=off");

    /* The scaler sees fewer frames than the sensor has sent */
    qtest_clock_step(qts, 10 * FRAME);
    if (scl) {
        scl_port1(qts, 640, 352);
    }
    expose(qts, 1100, 64);
    sensor_write(qts, 0x02b8, 2);
    for (int i = 0; i < n; i++) {
        ae[i] = ae_flat(qts, AE_MIU);
        qtest_clock_step(qts, FRAME);
    }
    if (scl) {
        g_assert_cmpuint(qtest_readb(qts, DRAM + SCL_MIU), !=, 0);
    }
    qtest_quit(qts);
}

static void test_latch(void)
{
    uint8_t off[6], on[6];

    latch_run(false, off, ARRAY_SIZE(off));
    latch_run(true, on, ARRAY_SIZE(on));
    g_assert_cmpuint(off[0], ==, 56);
    g_assert_cmpuint(off[5], >, 100);
    g_assert_cmpmem(on, sizeof(on), off, sizeof(off));
}

/* @want in the 640 x 360 picture @luma at (@x0, @y), @size to a font pixel */
static void text_is(const uint8_t *luma, int x0, int y, int size,
                    const char *want)
{
    for (int i = 0; want[i]; i++) {
        for (int r = 0; r < FONT_HEIGHT; r++) {
            uint8_t row = vgafont16[want[i] * FONT_HEIGHT + r];

            for (int c = 0; c < FONT_WIDTH; c++) {
                int x = x0 + (i * FONT_WIDTH + c) * size;

                g_assert_cmpuint(luma[(y + r * size) * 640 + x], ==,
                                 row & 0x80 >> c ? 235 : 16);
            }
        }
    }
}

static void test_info(void)
{
    QTestState *qts = stats_start(",grey=126,motion=off,info=on");
    g_autofree uint8_t *luma = g_malloc(640 * 360);
    g_autofree uint8_t *awb = g_malloc(AWB_SIZE);
    int bin;

    scl_port1(qts, 640, 360);
    qtest_clock_step(qts, 2 * FRAME);
    qtest_memread(qts, DRAM + SCL_MIU, luma, 640 * 360);
    /* its box is centred on row 240, where the bars end in a picture */
    text_is(luma, 140, 192, 3, "SigmaStar");
    text_is(luma, 140 + 29 * FONT_WIDTH, 192 + 12, 2, "SSC377D");
    text_is(luma, 140, 192 + 48, 1, "gc4653 2560x1440 30 fps");

    g_assert_cmpint(ae_flat(qts, AE_MIU), ==, 56);
    g_assert_cmpuint(hist_sum(qts, HIST_MIU, &bin), ==, 128 * 90);
    g_assert_cmpint(bin, ==, 28);
    qtest_memread(qts, DRAM + AWB_MIU, awb, AWB_SIZE);
    for (int i = 0; i < AWB_SIZE; i++) {
        g_assert_cmpuint(awb[i], ==, awb[i % 3]);
    }
    qtest_quit(qts);
}

static void test_histogram(void)
{
    QTestState *qts = stats_start("");
    uint8_t ae[0x1000];
    uint16_t h[128];
    bool spread = false;
    int nonzero = 0;

    /* The bars: window 0 the whole grid, window 1 10 x 5 blocks */
    qtest_writew(qts, STA(0x6d), 4);
    qtest_writew(qts, STA(0x6e), 9);
    qtest_writew(qts, STA(0x6f), 60);
    qtest_writew(qts, STA(0x70), 4);
    qtest_clock_step(qts, FRAME);

    g_assert_cmpuint(hist_sum(qts, HIST_MIU, NULL), ==, 128 * 90);
    g_assert_cmpuint(hist_sum(qts, HIST_MIU + 0x100, NULL), ==, 10 * 5);
    hist_read(qts, HIST_MIU, h);
    for (int i = 0; i < 128; i++) {
        nonzero += h[i] != 0;
    }
    g_assert_cmpint(nonzero, >, 8);

    qtest_memread(qts, DRAM + AE_MIU, ae, sizeof(ae));
    for (int i = 0; i < sizeof(ae); i += 4) {
        spread |= ae[i] != ae[i + 2];
    }
    g_assert_true(spread);
    qtest_quit(qts);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);

    qtest_add_func("/sigmastar-i6c/stats/flat", test_flat);
    qtest_add_func("/sigmastar-i6c/stats/exposure", test_exposure);
    qtest_add_func("/sigmastar-i6c/stats/gain_limit", test_gain_limit);
    qtest_add_func("/sigmastar-i6c/stats/latch", test_latch);
    qtest_add_func("/sigmastar-i6c/stats/info", test_info);
    qtest_add_func("/sigmastar-i6c/stats/histogram", test_histogram);

    return g_test_run();
}
