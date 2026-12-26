/*
 * QTest testcase for the Ingenic A1 VDE (video display engine)
 *
 * The mixer's reset matrix, the shadow latch bits, the frame interrupt
 * at the timing's rate (and the half frame's), INTP clear and enable, the
 * latch, and the console: the layers' order, their alpha and colour keys, V0's
 * crop and zoom, as an A1N shows them.
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "libqtest.h"
#include "qobject/qdict.h"

#define VDE             0x13300000
#define V_SHADOW0       0x010
#define V_SHADOW1       0x014
#define V_RST           0x030
#define V_MODULE_EN     0x040
#define V_LAYER_EN      0x044
#define V_V0_SIZE       0x050
#define V_V0_FMT        0x080
#define V_V0_AREA_X     0x084
#define V_V0_AREA_Y     0x088
#define V_V0_WIN        0x0f0
#define V_V1_WIN        0x590
#define V_M_FMT         0x5e0
#define V_M_ADDR        0x5e4
#define V_M_STRIDE      0x5e8
#define V_M_POS         0x5ec
#define V_M_SIZE        0x5f0
#define V_G_FMT         0x624
#define V_G_ADDR        0x63c
#define V_G_STRIDE      0x640
#define V_STOP_ON       0x10000
#define V_STOP_STATE    0x1000c
#define V_MIXER_EN      0x20004
#define V_BG0           0x20008
#define V_CROP_SIZE     0x2000c
#define V_CROP_START    0x20010
#define V_ZOOM_SIZE     0x20014
#define V_ZOOM_RATIO    0x20018
#define V_ZOOM_FLAGS    0x2001c
#define V_ZOOM_CG       0x20028
#define V_ZOOM_RAM_V    0x20030
#define V_ZOOM_RAM_H    0x20034
#define V_ALPHA_VALUE   0x202bc
#define V_CSC           0x202a0
#define V_DSC_ENABLE    0x30000
#define V_DSC_SIZE      0x30010
#define V_DSC_TOTAL     0x30020
#define V_DSC_VDE       0x30038
#define V_INTP_EN0      0x60020
#define V_INTP_CLR0     0x60024
#define V_INTP_INFO0    0x60028

#define CPM_CLKGR0      0x10000030
#define GATE_VDE        (1u << 28)

#define W               128
#define H               64
#define NV12            0x01000000
#define GFB             0x01100000
#define V1BUF           0x01200000
#define MBUF            0x01300000

#define V0              0x0001
#define V1              0x0010
#define G               0x0100
#define M               0x1000

static uint32_t rd(QTestState *qts, uint32_t off)
{
    return qtest_readl(qts, VDE + off);
}

static void wr(QTestState *qts, uint32_t off, uint32_t v)
{
    qtest_writel(qts, VDE + off, v);
}

/* The VDE's clock gate is shut at power-on; the driver opens it */
static QTestState *vde_init_args(const char *args)
{
    QTestState *qts = qtest_initf("-machine ingenic-a1 %s", args);

    qtest_writel(qts, CPM_CLKGR0,
                 qtest_readl(qts, CPM_CLKGR0) & ~GATE_VDE);
    return qts;
}

static QTestState *vde_init(void)
{
    return vde_init_args("");
}

/* 720p60's timing out of HDMI, the module on */
static void vde_start(QTestState *qts, uint32_t w, uint32_t h,
                      uint32_t htotal, uint32_t vtotal)
{
    wr(qts, V_DSC_SIZE, h << 16 | w);
    wr(qts, V_DSC_TOTAL, vtotal << 16 | htotal);
    wr(qts, V_MODULE_EN, 1);
    wr(qts, V_DSC_ENABLE, 0x10);
}

/* Latch everything: all groups' bits, and a frame's end */
static void latch(QTestState *qts)
{
    wr(qts, V_SHADOW0, ~0u);
    wr(qts, V_SHADOW1, ~0u);
    qtest_clock_step(qts, 17000000);
    g_assert_cmphex(rd(qts, V_SHADOW0), ==, 0);
}

/* A colour key that is off, as the drivers write it, and the alpha's mode */
static void key_off(QTestState *qts, int layer, unsigned mode, unsigned galpha)
{
    if (layer == G) {
        wr(qts, 0x202c0, 0xffff0000 | galpha << 8);
        wr(qts, 0x202c4, 0xffffffff);
        wr(qts, 0x202d0, 0);
        wr(qts, 0x202d4, mode << 16);
        wr(qts, 0x202d8, 0x00ffff00);
    } else {
        wr(qts, 0x202c8, 0xffff0000 | galpha);
        wr(qts, 0x202cc, 0xffffffff);
        wr(qts, 0x202dc, 0);
        wr(qts, 0x202e0, mode << 16);
        wr(qts, 0x202e4, 0x00ffff00);
    }
}

typedef struct Shot {
    gchar *ppm;
    unsigned w, h, hdr;
} Shot;

static void shot(QTestState *qts, Shot *sh)
{
    g_autofree char *path = g_strdup_printf("%s/a1vde-XXXXXX.ppm",
                                            g_get_tmp_dir());
    int fd = g_mkstemp(path);
    unsigned max;
    gsize len;
    QDict *rsp;

    g_assert(fd >= 0);
    close(fd);
    rsp = qtest_qmp(qts, "{'execute': 'screendump', 'arguments': "
                    "{'filename': %s, 'device': 'vde'}}", path);
    qobject_unref(rsp);
    g_assert(g_file_get_contents(path, &sh->ppm, &len, NULL));
    unlink(path);
    g_assert_cmpint(sscanf(sh->ppm, "P6 %u %u %u %n", &sh->w, &sh->h, &max,
                           &sh->hdr), ==, 3);
}

/* The pixel as 0xrrggbb */
static uint32_t at(const Shot *sh, unsigned x, unsigned y)
{
    const uint8_t *p = (uint8_t *)sh->ppm + sh->hdr + (y * sh->w + x) * 3;

    return p[0] << 16 | p[1] << 8 | p[2];
}

/* A picture as latched now, one pixel of it */
static uint32_t pixel(QTestState *qts, unsigned x, unsigned y)
{
    Shot sh;
    uint32_t v;

    shot(qts, &sh);
    v = at(&sh, x, y);
    g_free(sh.ppm);
    return v;
}

/* An NV12 window of one luma value and neutral chroma, V0's or V1's first */
static void grey_window(QTestState *qts, int layer, uint32_t buf, uint8_t luma,
                        unsigned x, unsigned y, unsigned w, unsigned h)
{
    uint32_t win = layer == V0 ? V_V0_WIN : V_V1_WIN;

    qtest_memset(qts, buf, luma, w * h);
    qtest_memset(qts, buf + w * h, 128, w * h / 2);
    wr(qts, win + (layer == V0 ? 0 : 4), y << 16 | x);
    wr(qts, win + (layer == V0 ? 4 : 0), h << 16 | w);
    wr(qts, win + 0x8, buf);
    wr(qts, win + 0xc, w);
    wr(qts, win + 0x10, buf + w * h);
    wr(qts, win + 0x14, w);
}

/* A black background and a screen of W x H with V0 fit to it */
static QTestState *screen_init_args(const char *args)
{
    QTestState *qts = vde_init_args(args);

    wr(qts, V_DSC_SIZE, H << 16 | W);
    wr(qts, V_DSC_TOTAL, 750 << 16 | 1650);
    wr(qts, V_MODULE_EN, 1);
    wr(qts, V_BG0, 0x808000);
    wr(qts, V_V0_SIZE, H << 16 | W);
    wr(qts, V_CROP_SIZE, H << 16 | W);
    wr(qts, V_ZOOM_SIZE, H << 16 | W);
    wr(qts, V_V0_FMT, 0);
    wr(qts, V_G_FMT, 0);
    wr(qts, V_G_ADDR, GFB);
    wr(qts, V_G_STRIDE, W * 4);
    key_off(qts, G, 1, 0);
    key_off(qts, M, 1, 0);
    wr(qts, V_DSC_ENABLE, 0x10);
    return qts;
}

static QTestState *screen_init(void)
{
    return screen_init_args("");
}

static void test_regs(void)
{
    QTestState *qts = vde_init();

    /* The BT.709 matrix, as an A1N reads it */
    g_assert_cmphex(rd(qts, V_CSC), ==, 0x400);
    g_assert_cmphex(rd(qts, V_CSC + 4), ==, 0x0400064d);
    g_assert_cmphex(rd(qts, V_CSC + 8), ==, 0x3e213f40);
    g_assert_cmphex(rd(qts, V_CSC + 12), ==, 0x076c0400);
    wr(qts, V_BG0, 0x808000);
    g_assert_cmphex(rd(qts, V_BG0), ==, 0x808000);
    /* DMA_STOP_STATE reads 1; TOP_RST clears DMA_STOP_ON and reads 0 */
    g_assert_cmpuint(rd(qts, V_STOP_STATE), ==, 1);
    wr(qts, V_STOP_ON, 1);
    wr(qts, V_RST, 1);
    g_assert_cmpuint(rd(qts, V_STOP_ON), ==, 0);
    g_assert_cmpuint(rd(qts, V_STOP_STATE), ==, 1);
    g_assert_cmpuint(rd(qts, V_RST), ==, 0);
    /* A word stored at an odd address lands byte by byte */
    qtest_writeb(qts, VDE + V_BG0 + 1, 0x55);
    g_assert_cmphex(rd(qts, V_BG0), ==, 0x805500);
    /* TOP_RST also drops the output enable */
    wr(qts, V_DSC_ENABLE, 0x10);
    wr(qts, V_RST, 1);
    g_assert_cmphex(rd(qts, V_DSC_ENABLE), ==, 0);
    /* No frame runs: latch requests add up and stay, until the module starts */
    wr(qts, V_SHADOW0, 1);
    wr(qts, V_SHADOW0, 2);
    wr(qts, V_SHADOW0, 0);
    g_assert_cmphex(rd(qts, V_SHADOW0), ==, 3);
    wr(qts, V_MODULE_EN, 1);
    g_assert_cmphex(rd(qts, V_SHADOW0), ==, 0);
    wr(qts, V_SHADOW1, 0x80000001);
    wr(qts, V_MODULE_EN, 0);
    g_assert_cmphex(rd(qts, V_SHADOW1), ==, 0x80000001);
    qtest_quit(qts);
}

/* With the clock gate shut every word reads 0 and takes no write */
static void test_gate(void)
{
    QTestState *qts = qtest_init("-machine ingenic-a1");

    g_assert(qtest_readl(qts, CPM_CLKGR0) & GATE_VDE);
    g_assert_cmphex(rd(qts, 0), ==, 0);
    g_assert_cmphex(rd(qts, V_CSC), ==, 0);
    g_assert_cmphex(rd(qts, V_DSC_TOTAL), ==, 0);
    wr(qts, V_BG0, 0x123456);
    qtest_writel(qts, CPM_CLKGR0, qtest_readl(qts, CPM_CLKGR0) & ~GATE_VDE);
    g_assert_cmphex(rd(qts, 0), ==, 0x20210731);
    g_assert_cmphex(rd(qts, 4), ==, 0x11111111);
    g_assert_cmphex(rd(qts, V_BG0), ==, 0x00808000);
    qtest_quit(qts);
}

static void test_reset_values(void)
{
    QTestState *qts = vde_init();
    static const struct {
        uint32_t off, val;
    } rv[] = {
        { 0x050, 0x04380780 }, { 0x054, 0x04380780 }, { 0x058, 0x04380780 },
        { 0x05c, 0x00200020 }, { 0x044, 0 },
        { 0x080, 0x00200001 }, { 0x084, 0x07800000 }, { 0x088, 0x04380000 },
        { 0x800, 0x07800000 }, { 0x804, 0x04380000 }, { 0x80c, 0x20 },
        { 0x818, 0x08000004 }, { 0x820, 0x07800000 }, { 0x824, 0x04380000 },
        { 0x82c, 0x20 }, { 0x838, 0x08000004 }, { 0x844, 0x02001001 },
        { 0x848, 0x100 }, { 0x84c, 0x01000000 },
        { 0x10004, 2 }, { 0x10008, 1 }, { 0x1000c, 1 },
        { 0x20004, 0x14015000 }, { 0x20008, 0x00808000 },
        { 0x2000c, 0x01e00280 }, { 0x20014, 0x01e00280 },
        { 0x20018, 0x40004000 }, { 0x20024, 0x8080 },
        { 0x20040, 0x80fffff9 }, { 0x20044, 0x83fefdd9 },
        { 0x20048, 0x835fdf4b }, { 0x2004c, 0x8378fe5a },
        { 0x202b4, 0x8000 }, { 0x202b8, 0xff00ff00 }, { 0x202bc, 0xff00ff00 },
        { 0x202d0, 0x00ff00ff }, { 0x202d4, 0xff }, { 0x202d8, 0xff },
        { 0x202dc, 0x00ff00ff }, { 0x202e0, 0xff }, { 0x202e4, 0xff },
        { 0x20300, 0x01e00280 }, { 0x20304, 0x40004000 }, { 0x20310, 0x8080 },
        { 0x20330, 0x8123d9b5 }, { 0x20334, 0x819dfa2b },
        { 0x20338, 0x83de0a56 },
        { 0x30000, 0 }, { 0x30010, 0x04380780 }, { 0x30020, 0x04650898 },
        { 0x30024, 0x002d0001 }, { 0x30028, 0x00060001 },
        { 0x3002c, 0x002d0001 }, { 0x30030, 0x00060001 },
        { 0x30034, 0x084100c1 }, { 0x30038, 0x0462002a }, { 0x30040, 0x76c },
        { 0x30044, 0x3025 }, { 0x30050, 0x02dc00da }, { 0x30054, 0x3f8b004a },
        { 0x30058, 0x02003e75 }, { 0x3005c, 0x3e2f0200 }, { 0x30060, 0x3fd1 },
        { 0x30064, 0x80000000 }, { 0x30068, 0xff00ff00 }, { 0x30090, 1 },
        { 0x10098, 0xf1 }, { 0x10100, 0x00ff0300 }, { 0x10120, 0x03000000 },
        { 0x10200, 1 }, { 0x10210, 0x01900100 }, { 0x10214, 0x320 },
        { 0x10228, 0x01000080 }, { 0x1022c, 0x1f4 }, { 0x10240, 0x3333 },
        { 0x10280, 0x3ff }, { 0x200d8, 0x0408175e }, { 0x200dc, 0x765a3300 },
        { 0x20200, 0x3ff }, { 0x20218, 0x04000400 }, { 0x2033c, 0x812fec4f },
        { 0x30100, 0x05dc0500 }, { 0x30104, 0x708 }, { 0x30110, 0x03c00010 },
        { 0x300a4, 0x210 }, { 0x300ac, 0x210 }, { 0x60000, 0 },
    };

    for (unsigned i = 0; i < ARRAY_SIZE(rv); i++) {
        g_assert_cmphex(rd(qts, rv[i].off), ==, rv[i].val);
    }
    qtest_quit(qts);
}

/* The bits a register keeps of all ones written; the read-only ones keep 0 */
static void test_keep(void)
{
    QTestState *qts = vde_init();
    static const struct {
        uint32_t off, mask;
    } k[] = {
        { 0x050, ~0u }, { 0x05c, ~0u }, { 0x080, 0xffff0007 },
        { 0x084, ~0u }, { 0x088, ~0u }, { 0x10004, 3 }, { 0x10008, ~0u },
        { 0x040, 1 }, { 0x580, 7 }, { 0x590, ~0u }, { 0x59c, 0xffff },
        { 0x5a4, 0xffff }, { 0x5e0, 0x111f }, { 0x5e8, 0xffff },
        { 0x624, 0x1f }, { 0x638, 0xfdbcffff }, { 0x640, ~0u },
        { 0x0fc, 0xffff }, { 0x104, 0xffff }, { 0x10c, 0 }, { 0x128, 0 },
        { 0x8c, 0 }, { 0x60, 0 }, { 0x5f4, 0 }, { 0x700 - 4, 0 },
        { 0x10098, 0xf1 }, { 0x10100, 0x00ff0311 }, { 0x10120, 0xf3ff0307 },
        { 0x10214, 0xffff }, { 0x10240, 0x7777 }, { 0x10284, 0 },
        { 0x2001c, 0x01001111 }, { 0x20224, 0x3fff3fff },
        { 0x20254, 0x7fff0001 }, { 0x20400 - 4, 0 },
        { 0x30000, 0x11111 }, { 0x30040, 0xfff }, { 0x30044, 0x71ff },
        { 0x30050, 0x3fff3fff }, { 0x30060, 0x3fff }, { 0x30090, 1 },
        { 0x300a4, 0x333 }, { 0x30100, 0x0fff0fff }, { 0x30110, 0x0fff0011 },
        { 0x30048, 0 }, { 0x60000, 0x1f }, { 0x60020, ~0u },
        { 0x6002c, ~0u }, { 0x60070, 0 },
        { 0x20004, 0x17055557 }, { 0x20008, ~0u }, { 0x2000c, ~0u },
        { 0x20014, ~0u }, { 0x20018, ~0u }, { 0x20024, 0xf1ffffff },
        { 0x202a0, 0x3fff3fff }, { 0x202a4, 0x3fff3fff },
        { 0x202a8, 0x3fff3fff }, { 0x202ac, 0x3fff3fff },
        { 0x202b4, ~0u }, { 0x202b8, ~0u }, { 0x202bc, ~0u },
        { 0x202d0, 0x11ff11ff }, { 0x202d4, 0x000311ff },
        { 0x30020, ~0u }, { 0x30024, ~0u }, { 0x30034, ~0u },
        { 0x30038, ~0u }, { 0x30064, ~0u }, { 0x30068, ~0u },
    };
    static const uint32_t ro[] = { 0x800, 0x804, 0x844, 0x84c, 0x1000c,
                                   0x20040, 0x20330 };

    for (unsigned i = 0; i < ARRAY_SIZE(k); i++) {
        wr(qts, k[i].off, ~0u);
        g_assert_cmphex(rd(qts, k[i].off), ==, k[i].mask);
        wr(qts, k[i].off, 0);
        g_assert_cmphex(rd(qts, k[i].off), ==, 0);
    }
    for (unsigned i = 0; i < ARRAY_SIZE(ro); i++) {
        uint32_t before = rd(qts, ro[i]);

        wr(qts, ro[i], ~0u);
        g_assert_cmphex(rd(qts, ro[i]), ==, before);
    }
    /* The layer enable keeps nothing until the module is on */
    wr(qts, V_LAYER_EN, ~0u);
    g_assert_cmphex(rd(qts, V_LAYER_EN), ==, 0);
    wr(qts, V_MODULE_EN, 1);
    wr(qts, V_LAYER_EN, ~0u);
    g_assert_cmphex(rd(qts, V_LAYER_EN), ==, 0x11111);
    qtest_quit(qts);
}

static void test_frames(void)
{
    QTestState *qts = vde_init();

    vde_start(qts, 1280, 720, 1650, 750);
    /* A status bit sets only where its enable is set */
    qtest_clock_step(qts, 17000000);
    g_assert_cmphex(rd(qts, V_INTP_INFO0), ==, 0);
    wr(qts, V_INTP_EN0, 0x10000001);
    g_assert_cmphex(rd(qts, V_INTP_INFO0), ==, 0);
    wr(qts, V_SHADOW0, 0x11);
    g_assert_cmphex(rd(qts, V_SHADOW0), ==, 0x11);
    /* Nothing at half a frame of 1/60 s; bits 0 and 28 come at the end */
    qtest_clock_step(qts, 8400000);
    g_assert_cmphex(rd(qts, V_INTP_INFO0), ==, 0);
    qtest_clock_step(qts, 8400000);
    g_assert_cmphex(rd(qts, V_INTP_INFO0), ==, 0x10000001);
    g_assert_cmphex(rd(qts, V_SHADOW0), ==, 0);
    wr(qts, V_INTP_CLR0, ~0u);
    g_assert_cmphex(rd(qts, V_INTP_INFO0), ==, 0);
    /* The frame's other events: bits 1 to 3 and 24 to 31 */
    wr(qts, V_INTP_EN0, ~0u);
    qtest_clock_step(qts, 18000000);
    g_assert_cmphex(rd(qts, V_INTP_INFO0), ==, 0xff00000f);
    wr(qts, V_INTP_CLR0, ~0u);
    wr(qts, V_INTP_EN0, 0);
    /* 2640 by 1125 is taken for 1080p50: 20 ms */
    wr(qts, V_DSC_ENABLE, 0);
    vde_start(qts, 1920, 1080, 2640, 1125);
    wr(qts, V_INTP_EN0, 1);
    qtest_clock_step(qts, 15000000);
    g_assert_cmphex(rd(qts, V_INTP_INFO0) & 1, ==, 0);
    qtest_clock_step(qts, 6000000);
    g_assert_cmphex(rd(qts, V_INTP_INFO0) & 1, ==, 1);
    qtest_quit(qts);
}

/* An A1N's order within a frame: 0, 28 to 31, 1 to 3, then 24 to 27 */
static void test_phases(void)
{
    QTestState *qts = vde_init();
    const int64_t frame = 16666666;
    /* 750 lines; vde_st resets to 42 */
    const int64_t line = frame / 750;
    int64_t t = 0;

#define AT(when, want) do { \
        qtest_clock_step(qts, (when) - t); \
        t = (when); \
        g_assert_cmphex(rd(qts, V_INTP_INFO0), ==, (want)); \
    } while (0)

    vde_start(qts, 1280, 720, 1650, 750);
    wr(qts, V_INTP_EN0, ~0u);
    AT(frame - 160000, 0);
    AT(frame - 140000, 0x00000001);
    AT(frame - 120000, 0xf0000001);
    AT(frame - 1000, 0xf0000001);
    AT(frame + 1000, 0xf000000f);
    AT(frame + 42 * line - 1000, 0xf000000f);
    AT(frame + 42 * line + 1000, 0xff00000f);
    wr(qts, V_INTP_CLR0, ~0u);
    /* The late step follows vde_st */
    wr(qts, V_DSC_VDE, 0x0300000a);
    AT(2 * frame + 10 * line - 1000, 0xf000000f);
    AT(2 * frame + 10 * line + 1000, 0xff00000f);
    qtest_quit(qts);
}

static void test_console(void)
{
    QTestState *qts = screen_init();
    g_autofree uint8_t *y = g_malloc(32 * 16);
    g_autofree uint8_t *uv = g_malloc(32 * 8);
    uint32_t px[4] = { 0x00ff0000, 0x0000ff00, 0x000000ff, 0x00ffffff };
    Shot sh;

    /* A 32x16 NV12 window at (8, 4): Y 255, U and V 128 is white */
    memset(y, 255, 32 * 16);
    memset(uv, 128, 32 * 8);
    qtest_memwrite(qts, NV12, y, 32 * 16);
    qtest_memwrite(qts, NV12 + 32 * 16, uv, 32 * 8);
    /*
     * A second NV12 window at (64, 24), 16x16, Y 128: the first four
     * chroma lines (luma lines 0 to 7) are neutral, the next four V 255,
     * so luma line 6 is grey and line 12 red
     */
    memset(y, 128, 16 * 16);
    memset(uv, 128, 16 * 8);
    for (int i = 16 * 4 + 1; i < 16 * 8; i += 2) {
        uv[i] = 255;
    }
    qtest_memwrite(qts, NV12 + 0x1000, y, 16 * 16);
    qtest_memwrite(qts, NV12 + 0x1000 + 16 * 16, uv, 16 * 8);
    wr(qts, 0x110, 24 << 16 | 64);
    wr(qts, 0x114, 16 << 16 | 16);
    wr(qts, 0x118, NV12 + 0x1000);
    wr(qts, 0x11c, 16);
    wr(qts, 0x120, NV12 + 0x1000 + 16 * 16);
    wr(qts, 0x124, 16);
    /* What vo.ko writes for NV12: V0 keeps no bit of the low byte but 2:0 */
    wr(qts, V_V0_FMT, 0x400000);
    wr(qts, 0xf0, 4 << 16 | 8);
    wr(qts, 0xf4, 16 << 16 | 32);
    wr(qts, 0xf8, NV12);
    wr(qts, 0xfc, 32);
    wr(qts, 0x100, NV12 + 32 * 16);
    wr(qts, 0x104, 32);
    /* G: ARGB8888, four opaque pixels (alpha 0) and the rest not there */
    qtest_memset(qts, GFB, 0xff, W * H * 4);
    qtest_memwrite(qts, GFB, px, sizeof(px));
    wr(qts, V_LAYER_EN, V0 | G);
    latch(qts);
    shot(qts, &sh);
    g_assert_cmpuint(sh.w, ==, W);
    g_assert_cmpuint(sh.h, ==, H);
    g_assert_cmphex(at(&sh, 0, 0), ==, 0xff0000);
    g_assert_cmphex(at(&sh, 1, 0), ==, 0x00ff00);
    g_assert_cmphex(at(&sh, 2, 0), ==, 0x0000ff);
    g_assert_cmphex(at(&sh, 3, 0), ==, 0xffffff);
    /* The window's white, and the black around it */
    g_assert_cmphex(at(&sh, 8 + 10, 4 + 3), ==, 0xffffff);
    g_assert_cmphex(at(&sh, 40, 4 + 3), ==, 0);
    g_assert_cmphex(at(&sh, 8 + 10, 30), ==, 0);
    /* The chroma of luma line 6 is chroma line 3, of line 12 line 6 */
    g_assert_cmphex(at(&sh, 64 + 4, 24 + 6), ==, 0x808080);
    g_assert_cmphex(at(&sh, 64 + 4, 24 + 12) >> 16, ==, 255);
    g_assert_cmphex(at(&sh, 64 + 4, 24 + 12) >> 8 & 0xff, <, 100);
    g_free(sh.ppm);
    qtest_quit(qts);
}

/* From the bottom to the top V0, V1, G and M (measured on an A1N) */
static void test_stack(void)
{
    static const struct {
        uint32_t layers, want;
    } c[] = {
        { 0, 0 }, { V0, 0x404040 }, { V1, 0x808080 }, { V0 | V1, 0x808080 },
        { V0 | G, 0x0000ff }, { V0 | V1 | G, 0x0000ff },
        { V0 | V1 | M, 0x00ff00 }, { V0 | V1 | G | M, 0x00ff00 },
        { G | M, 0x00ff00 }, { V0, 0x404040 },
    };
    QTestState *qts = screen_init();
    uint32_t blue[4] = { 0xff, 0xff, 0xff, 0xff };
    uint32_t green[4] = { 0xff00, 0xff00, 0xff00, 0xff00 };

    grey_window(qts, V0, NV12, 0x40, 0, 0, 16, 16);
    grey_window(qts, V1, V1BUF, 0x80, 0, 0, 16, 16);
    qtest_memset(qts, GFB, 0xff, W * H * 4);
    qtest_memwrite(qts, GFB, blue, sizeof(blue));
    qtest_memwrite(qts, MBUF, green, sizeof(green));
    wr(qts, V_M_FMT, 0);
    wr(qts, V_M_ADDR, MBUF);
    wr(qts, V_M_STRIDE, 16);
    wr(qts, V_M_POS, 0);
    wr(qts, V_M_SIZE, 1 << 16 | 4);
    for (unsigned i = 0; i < ARRAY_SIZE(c); i++) {
        wr(qts, V_LAYER_EN, c[i].layers);
        latch(qts);
        g_assert_cmphex(pixel(qts, 1, 0), ==, c[i].want);
    }
    /* V0 shows where G is transparent, and only there */
    wr(qts, V_LAYER_EN, V0 | G);
    latch(qts);
    g_assert_cmphex(pixel(qts, 4, 0), ==, 0x404040);
    g_assert_cmphex(pixel(qts, 3, 0), ==, 0x0000ff);
    qtest_quit(qts);
}

/*
 * Alpha is inverted and straight: (255 - a) / 255 of the pixel and a / 255 of
 * what is below it. By mode 0 it is the global one, 1 the pixel's, 2 both,
 * 3 none.
 */
static void test_alpha(void)
{
    static const uint8_t alphas[8] = {
        0, 1, 0x40, 0x80, 0xc0, 0xe0, 0xfe, 255,
    };
    QTestState *qts = screen_init();
    uint32_t px[8];

    grey_window(qts, V0, NV12, 100, 0, 0, 16, 16);
    for (int i = 0; i < 8; i++) {
        px[i] = cpu_to_le32((uint32_t)alphas[i] << 24 | 0xc80a32);
    }
    qtest_memwrite(qts, GFB, px, sizeof(px));
    qtest_memwrite(qts, MBUF, px, sizeof(px));
    wr(qts, V_M_FMT, 0);
    wr(qts, V_M_ADDR, MBUF);
    wr(qts, V_M_STRIDE, 32);
    wr(qts, V_M_POS, 0);
    wr(qts, V_M_SIZE, 1 << 16 | 8);
    for (int layer = G; layer <= M; layer <<= 4) {
        wr(qts, V_LAYER_EN, V0 | layer);
        for (unsigned mode = 0; mode < 4; mode++) {
            for (unsigned g = 0; g <= 255; g += 51) {
                Shot sh;

                key_off(qts, layer, mode, g);
                latch(qts);
                shot(qts, &sh);
                for (int i = 0; i < 8; i++) {
                    unsigned a = mode == 0 ? g : mode == 1 ? alphas[i] :
                                 mode == 2 ? (alphas[i] * g + 127) / 255 : 0;
                    unsigned rgb = at(&sh, i, 0);

                    for (int c = 0; c < 3; c++) {
                        int over = 0xc80a32 >> (8 * c) & 0xff;
                        int want = (over * (255 - a) + 100 * a + 127) / 255;

                        g_assert_cmpint(rgb >> (8 * c) & 0xff, ==, want);
                    }
                }
                g_free(sh.ppm);
            }
        }
    }
    qtest_quit(qts);
}

/* 0x202bc has the alpha of a clear and of a set alpha bit (measured) */
static void test_alpha_1555(void)
{
    QTestState *qts = screen_init();
    uint16_t px[2] = { cpu_to_le16(0x001f), cpu_to_le16(0x801f) };

    grey_window(qts, V0, NV12, 100, 0, 0, 16, 16);
    qtest_memwrite(qts, GFB, px, sizeof(px));
    wr(qts, V_G_FMT, 12);
    wr(qts, V_G_STRIDE, W * 2);
    wr(qts, V_LAYER_EN, V0 | G);
    /* as it resets, a set bit is transparent */
    g_assert_cmphex(rd(qts, V_ALPHA_VALUE), ==, 0xff00ff00);
    latch(qts);
    g_assert_cmphex(pixel(qts, 0, 0), ==, 0x0000ff);
    g_assert_cmphex(pixel(qts, 1, 0), ==, 0x646464);
    wr(qts, V_ALPHA_VALUE, 0x00ff00ff);
    latch(qts);
    g_assert_cmphex(pixel(qts, 0, 0), ==, 0x646464);
    g_assert_cmphex(pixel(qts, 1, 0), ==, 0x0000ff);
    qtest_quit(qts);
}

/* The colour key: what an A1N hid and what it did not */
static void test_key(void)
{
    static const struct {
        uint32_t para[5];
        uint32_t px;
        bool keyed;
    } c[] = {
        /* blue with an X of 0, exactly */
        { { 0, 0xffff0000, 0x00ff00ff, 0x000000ff, 0xff }, 0x000000ff, true },
        { { 0, 0xffff0000, 0x00ff00ff, 0x000000ff, 0xff }, 0x000000fe, false },
        { { 0, 0xffff0000, 0x00ff00ff, 0x000000ff, 0xff }, 0x000001ff, false },
        { { 0, 0xffff0000, 0x00ff00ff, 0x000000ff, 0xff }, 0x010000ff, false },
        { { 0, 0xffff0000, 0x00ff00ff, 0x000000ff, 0xff }, 0xff0000ff, false },
        /* with no mask on it, any X */
        { { 0, 0xffff0000, 0x00ff00ff, 0x000000ff, 0 }, 0xff0000ff, true },
        /* the state a boot loader leaves: black with an X of 0 */
        { { 0, 0, 0x00ff00ff, 0x000000ff, 0x100000ff }, 0x00000000, true },
        { { 0, 0, 0x00ff00ff, 0x000000ff, 0x100000ff }, 0xff000000, false },
        { { 0, 0, 0x00ff00ff, 0x000000ff, 0x100000ff }, 0x00000001, false },
        /* off */
        { { 0xffff0000, ~0u, 0, 0, 0x00ffff00 }, 0x00000000, false },
        { { 0xffff0000, ~0u, 0, 0, 0x00ffff00 }, 0xffffffff, false },
    };
    static const uint32_t regs[2][5] = {
        { 0x202c0, 0x202c4, 0x202d0, 0x202d4, 0x202d8 },
        { 0x202c8, 0x202cc, 0x202dc, 0x202e0, 0x202e4 },
    };
    QTestState *qts = screen_init();
    uint16_t blue[2] = { cpu_to_le16(0x001f), cpu_to_le16(0x801f) };

    grey_window(qts, V0, NV12, 100, 0, 0, 16, 16);
    wr(qts, V_M_FMT, 0);
    wr(qts, V_M_ADDR, MBUF);
    wr(qts, V_M_STRIDE, 8);
    wr(qts, V_M_POS, 0);
    wr(qts, V_M_SIZE, 1 << 16 | 1);
    for (int m = 0; m < 2; m++) {
        wr(qts, V_LAYER_EN, V0 | (m ? M : G));
        for (unsigned i = 0; i < ARRAY_SIZE(c); i++) {
            for (int k = 0; k < 5; k++) {
                wr(qts, regs[m][k], c[i].para[k]);
            }
            qtest_writel(qts, m ? MBUF : GFB, c[i].px);
            latch(qts);
            g_assert_cmphex(pixel(qts, 0, 0), ==,
                            c[i].keyed ? 0x646464 : c[i].px & 0xffffff);
        }
    }
    /* XRGB1555, blue under masks of 0xf8, either alpha bit */
    qtest_memwrite(qts, GFB, blue, sizeof(blue));
    wr(qts, V_LAYER_EN, V0 | G);
    wr(qts, V_G_FMT, 12);
    wr(qts, 0x202c0, 0);
    wr(qts, 0x202c4, 0xf8f80000);
    wr(qts, 0x202d0, 0x00f800f8);
    wr(qts, 0x202d4, 0x000000f8);
    wr(qts, 0x202d8, 0x10000000);
    latch(qts);
    g_assert_cmphex(pixel(qts, 0, 0), ==, 0x646464);
    g_assert_cmphex(pixel(qts, 1, 0), ==, 0x646464);
    qtest_quit(qts);
}

/*
 * M: its address loses bits 2:0, the right and the lower edge cut it, and a
 * position left of the screen does not wrap to the right one
 */
static void test_cursor(void)
{
    QTestState *qts = screen_init();
    uint32_t px[8 * 8];

    for (int i = 0; i < 64; i++) {
        px[i] = cpu_to_le32(0x010203 * (i + 1));
    }
    qtest_memwrite(qts, MBUF, px, sizeof(px));
    wr(qts, V_M_FMT, 0);
    wr(qts, V_M_ADDR, MBUF + 12);
    wr(qts, V_M_STRIDE, 32);
    wr(qts, V_M_POS, 5 << 16 | 10);
    wr(qts, V_M_SIZE, 4 << 16 | 4);
    wr(qts, V_LAYER_EN, M);
    latch(qts);
    g_assert_cmphex(pixel(qts, 10, 5), ==, 0x010203 * 3);
    g_assert_cmphex(pixel(qts, 13, 8), ==, 0x010203 * (24 + 3 + 3));
    g_assert_cmphex(pixel(qts, 14, 8), ==, 0);
    wr(qts, V_M_ADDR, MBUF);
    wr(qts, V_M_SIZE, 8 << 16 | 8);
    wr(qts, V_M_POS, (H - 3) << 16 | (W - 2));
    latch(qts);
    g_assert_cmphex(pixel(qts, W - 1, H - 1), ==, 0x010203 * (16 + 2));
    g_assert_cmphex(pixel(qts, 0, H - 1), ==, 0);
    g_assert_cmphex(pixel(qts, 0, 0), ==, 0);
    wr(qts, V_M_POS, 0xfffc);
    latch(qts);
    g_assert_cmphex(pixel(qts, 0, 0), ==, 0);
    g_assert_cmphex(pixel(qts, W - 1, 0), ==, 0);
    qtest_quit(qts);
}

/*
 * The engine shows what a latch gave it. TOP_LAYER_EN and MIXER_ENABLE read
 * back that, so the second of two that change a bit each from what they read
 * undoes the first (measured); other registers read back the last write.
 */
static void test_latch(void)
{
    QTestState *qts = screen_init();
    uint32_t mixer = rd(qts, V_MIXER_EN);

    qtest_writel(qts, GFB, 0x0000ff);
    qtest_writel(qts, GFB + 0x1000, 0x00ff00);
    grey_window(qts, V0, NV12, 100, 16, 0, 16, 16);
    wr(qts, V_LAYER_EN, G);
    wr(qts, V_MIXER_EN, mixer | 1);
    g_assert_cmphex(rd(qts, V_LAYER_EN), ==, 0);
    g_assert_cmphex(rd(qts, V_MIXER_EN), ==, mixer);
    g_assert_cmphex(pixel(qts, 0, 0), ==, 0);
    /* a frame's end alone changes nothing, nor does another group's bit */
    qtest_clock_step(qts, 17000000);
    wr(qts, V_SHADOW0, 1 << 8 | 1 << 16);
    qtest_clock_step(qts, 17000000);
    g_assert_cmphex(rd(qts, V_LAYER_EN), ==, 0);
    wr(qts, V_SHADOW0, 1);
    g_assert_cmphex(rd(qts, V_LAYER_EN), ==, 0);
    qtest_clock_step(qts, 17000000);
    g_assert_cmphex(rd(qts, V_LAYER_EN), ==, G);
    g_assert_cmphex(rd(qts, V_MIXER_EN), ==, mixer | 1);
    g_assert_cmphex(pixel(qts, 0, 0), ==, 0x0000ff);
    /* read, change, write, twice in one frame: the first is lost */
    wr(qts, V_LAYER_EN, rd(qts, V_LAYER_EN) | V0);
    wr(qts, V_LAYER_EN, rd(qts, V_LAYER_EN) | M);
    latch(qts);
    g_assert_cmphex(rd(qts, V_LAYER_EN), ==, G | M);
    /* G's address reads back at once and shows after the latch */
    wr(qts, V_G_ADDR, GFB + 0x1000);
    g_assert_cmphex(rd(qts, V_G_ADDR), ==, GFB + 0x1000);
    g_assert_cmphex(pixel(qts, 0, 0), ==, 0x0000ff);
    /* bit 4 does as well as bit 0 */
    wr(qts, V_SHADOW0, 0x10);
    qtest_clock_step(qts, 17000000);
    g_assert_cmphex(pixel(qts, 0, 0), ==, 0x00ff00);
    /* a window has its own bit, and reads back what it latched */
    wr(qts, V_LAYER_EN, V0);
    latch(qts);
    g_assert_cmphex(pixel(qts, 16, 0), ==, 0x646464);
    wr(qts, V_V0_WIN, 8);
    g_assert_cmphex(rd(qts, V_V0_WIN), ==, 16);
    wr(qts, V_SHADOW0, 1 | 1 << 17);
    qtest_clock_step(qts, 17000000);
    g_assert_cmphex(pixel(qts, 8, 0), ==, 0);
    wr(qts, V_SHADOW0, 1 << 16);
    qtest_clock_step(qts, 17000000);
    g_assert_cmphex(pixel(qts, 8, 0), ==, 0x646464);
    qtest_quit(qts);
}

/*
 * Without the zoom V0 shows whatever its crop and zoom size are, but with
 * v0-size-check; with it they have to fit. The area cuts it.
 */
static void test_crop(void)
{
    QTestState *qts = screen_init();

    grey_window(qts, V0, NV12, 100, 0, 0, 64, 48);
    wr(qts, V_LAYER_EN, V0);
    latch(qts);
    g_assert_cmphex(pixel(qts, 0, 0), ==, 0x646464);
    wr(qts, V_CROP_SIZE, 480 << 16 | 640);
    wr(qts, V_ZOOM_SIZE, 480 << 16 | 640);
    latch(qts);
    g_assert_cmphex(pixel(qts, 0, 0), ==, 0x646464);
    wr(qts, V_MIXER_EN, 0x14015501);
    latch(qts);
    g_assert_cmphex(pixel(qts, 0, 0), ==, 0);
    wr(qts, V_MIXER_EN, 0x14015401);
    wr(qts, V_CROP_SIZE, H << 16 | W);
    wr(qts, V_ZOOM_SIZE, H << 16 | W);
    wr(qts, V_V0_AREA_X, 40 << 16 | 8);
    wr(qts, V_V0_AREA_Y, 20 << 16 | 4);
    latch(qts);
    g_assert_cmphex(pixel(qts, 8, 4), ==, 0x646464);
    g_assert_cmphex(pixel(qts, 39, 19), ==, 0x646464);
    g_assert_cmphex(pixel(qts, 7, 4), ==, 0);
    g_assert_cmphex(pixel(qts, 8, 3), ==, 0);
    g_assert_cmphex(pixel(qts, 40, 19), ==, 0);
    g_assert_cmphex(pixel(qts, 39, 20), ==, 0);
    qtest_quit(qts);
}

/* v0-size-check: the zoom size the screen's, the crop V0's own size */
static void test_size_check(void)
{
    static const struct {
        uint32_t layer, crop, zoom;
        bool shows;
    } c[] = {
        { H << 16 | W, H << 16 | W, H << 16 | W, true },
        { H << 16 | W, 480 << 16 | 640, 480 << 16 | 640, false },
        { H << 16 | W, 480 << 16 | 640, H << 16 | W, false },
        { 48 << 16 | 64, 48 << 16 | 64, 48 << 16 | 64, false },
        { 48 << 16 | 64, 48 << 16 | 64, H << 16 | W, true },
    };

    for (int on = 0; on < 2; on++) {
        QTestState *qts = screen_init_args(on ?
            "-global ingenic-a1-vde.v0-size-check=on" : "");

        grey_window(qts, V0, NV12, 100, 0, 0, 64, 48);
        wr(qts, V_LAYER_EN, V0);
        for (unsigned i = 0; i < ARRAY_SIZE(c); i++) {
            wr(qts, V_V0_SIZE, c[i].layer);
            wr(qts, V_CROP_SIZE, c[i].crop);
            wr(qts, V_ZOOM_SIZE, c[i].zoom);
            latch(qts);
            g_assert_cmphex(pixel(qts, 0, 0), ==,
                            c[i].shows || !on ? 0x646464 : 0);
        }
        qtest_quit(qts);
    }
}

/* Four taps for a position in 512ths of a pixel, up to half of one */
static void zoom_taps(unsigned pos, unsigned salt, int tap[4])
{
    tap[0] = -(int)(pos * (salt + 1) / 8);
    tap[3] = -(int)(pos * salt / 16);
    tap[2] = pos * 4;
    tap[1] = 2048 - tap[0] - tap[2] - tap[3];
}

static void zoom_table(QTestState *qts, uint32_t port, unsigned salt)
{
    wr(qts, port, 1u << 31);
    for (unsigned i = 0; i <= 256; i++) {
        int t[4];

        zoom_taps(i, salt, t);
        wr(qts, port, (t[1] & 0x1fff) << 16 | (t[0] & 0x1fff));
        wr(qts, port, (t[3] & 0x1fff) << 16 | (t[2] & 0x1fff));
    }
}

static int zoom_ref(const uint8_t *p, int stride, int n, unsigned step,
                    unsigned o, unsigned salt)
{
    unsigned pos = step * o, row = ((pos & 0x3fff) + 16) >> 5;
    int t[4], v = 1024;

    zoom_taps(row > 256 ? 512 - row : row, salt, t);
    for (int k = 0; k < 4; k++) {
        int i = MIN(MAX((int)(pos >> 14) - 1 + k, 0), n - 1);

        v += t[row > 256 ? 3 - k : k] * p[i * stride];
    }
    v >>= 11;
    return MIN(MAX(v, 0), 255);
}

static void zoom_case(QTestState *qts, unsigned cw, unsigned ch, unsigned cx,
                      unsigned cy)
{
    unsigned hs = (cw << 14) / W, vs = (ch << 14) / H;
    uint8_t luma[W * H], mid[W];
    Shot sh;

    for (unsigned i = 0; i < W * H; i++) {
        luma[i] = (i * 2654435761u) >> 24;
    }
    grey_window(qts, V0, NV12, 0, 0, 0, W, H);
    qtest_memwrite(qts, NV12, luma, sizeof(luma));
    wr(qts, V_V0_SIZE, ch << 16 | cw);
    wr(qts, V_CROP_SIZE, ch << 16 | cw);
    wr(qts, V_CROP_START, cy << 16 | cx);
    wr(qts, V_ZOOM_RATIO, hs << 16 | vs);
    wr(qts, V_ZOOM_FLAGS, (cw < W) << 12 | (ch < H) << 8);
    wr(qts, V_MIXER_EN, 0x14015501);
    wr(qts, V_LAYER_EN, V0);
    latch(qts);
    shot(qts, &sh);
    for (unsigned y = 0; y < H; y++) {
        for (unsigned x = 0; x < cw; x++) {
            mid[x] = zoom_ref(luma + cy * W + cx + x, W, ch, vs, y, 1);
        }
        for (unsigned x = 0; x < W; x++) {
            g_assert_cmphex(at(&sh, x, y), ==,
                            0x010101 * zoom_ref(mid, 1, cw, hs, x, 2));
        }
    }
    g_free(sh.ppm);
}

/*
 * V0's crop zoomed to the screen: by 2, by unlike ratios, by 8 both ways, not
 * at all in one direction, and from a crop off the corner
 */
static void test_zoom(void)
{
    QTestState *qts = screen_init();

    wr(qts, V_ZOOM_CG, 0);
    zoom_table(qts, V_ZOOM_RAM_V, 1);
    zoom_table(qts, V_ZOOM_RAM_H, 2);
    wr(qts, V_ZOOM_CG, 1);
    zoom_case(qts, W / 2, H / 2, 0, 0);
    zoom_case(qts, 100, 22, 0, 0);
    zoom_case(qts, W / 8, H / 8, 0, 0);
    zoom_case(qts, W, H / 4, 0, 0);
    zoom_case(qts, 40, 30, 37, 11);
    qtest_quit(qts);
}

/*
 * More than 8 times: the latch never comes, the picture stays, the output
 * underflows at each frame's end and the mixer is done with none. TOP_RST
 * does not help; the machine's reset stands for the power switch.
 */
static void test_stall(void)
{
    QTestState *qts = screen_init();

    zoom_table(qts, V_ZOOM_RAM_V, 1);
    zoom_table(qts, V_ZOOM_RAM_H, 2);
    grey_window(qts, V0, NV12, 100, 0, 0, 64, 48);
    wr(qts, V_LAYER_EN, V0);
    latch(qts);
    g_assert_cmphex(pixel(qts, 0, 0), ==, 0x646464);
    wr(qts, V_INTP_EN0, ~0u);
    wr(qts, V_INTP_EN0 + 0x10, 1);
    wr(qts, V_V0_SIZE, 7 << 16 | 16);
    wr(qts, V_CROP_SIZE, 7 << 16 | 16);
    wr(qts, V_MIXER_EN, 0x14015501);
    latch(qts);
    wr(qts, V_INTP_CLR0, ~0u);
    qtest_memset(qts, NV12, 50, 64 * 48);
    wr(qts, V_LAYER_EN, 0);
    wr(qts, V_SHADOW0, 1);
    for (int i = 0; i < 3; i++) {
        qtest_clock_step(qts, 17000000);
        g_assert_cmphex(rd(qts, V_SHADOW0), ==, 1);
        g_assert_cmphex(rd(qts, V_LAYER_EN), ==, V0);
        g_assert_cmphex(rd(qts, V_INTP_INFO0) & 0xf, ==, 0xe);
        g_assert_cmphex(rd(qts, V_INTP_INFO0 + 0x10), ==, 1);
        g_assert_cmphex(pixel(qts, 0, 0), ==, 0x646464);
        wr(qts, V_INTP_CLR0 + 0x10, 1);
        g_assert_cmphex(rd(qts, V_INTP_INFO0 + 0x10), ==, 0);
    }
    wr(qts, V_RST, 1);
    wr(qts, V_CROP_SIZE, H << 16 | W);
    wr(qts, V_MIXER_EN, 0x14015401);
    wr(qts, V_DSC_ENABLE, 0x10);
    wr(qts, V_SHADOW0, 1);
    qtest_clock_step(qts, 34000000);
    g_assert_cmphex(rd(qts, V_SHADOW0), ==, 1);
    qtest_system_reset(qts);
    qtest_writel(qts, CPM_CLKGR0,
                 qtest_readl(qts, CPM_CLKGR0) & ~GATE_VDE);
    vde_start(qts, W, H, 1650, 750);
    wr(qts, V_SHADOW0, 1);
    qtest_clock_step(qts, 17000000);
    g_assert_cmphex(rd(qts, V_SHADOW0), ==, 0);
    qtest_quit(qts);
}

/* Sizes of all kinds in the registers: no picture, or one, but QEMU lives */
static void test_hostile(void)
{
    static const uint32_t v[] = {
        0, 1, 0x00010001, 0x0001ffff, 0xffff0001, 0xffffffff, 0x7fff7fff,
        H << 16 | W, (H - 1) << 16 | (W + 1), 0x10001000,
    };
    static const uint32_t regs[] = {
        V_V0_SIZE, V_CROP_SIZE, V_CROP_START, V_ZOOM_SIZE, V_ZOOM_RATIO,
        V_V0_AREA_X, V_V0_AREA_Y, V_V0_WIN, V_V0_WIN + 4, V_V0_WIN + 0xc,
        V_V1_WIN, V_V1_WIN + 4, V_G_STRIDE, V_G_FMT, V_M_FMT, V_M_ADDR,
        V_M_STRIDE, V_M_POS, V_M_SIZE, V_DSC_SIZE,
    };
    QTestState *qts = screen_init();
    uint32_t x = 1;

    grey_window(qts, V0, NV12, 100, 0, 0, W, H);
    grey_window(qts, V1, V1BUF, 200, 3, 3, 16, 16);
    for (int i = 0; i < 400; i++) {
        for (unsigned k = 0; k < ARRAY_SIZE(regs); k++) {
            x = x * 1103515245 + 12345;
            if (x >> 28 < 5) {
                wr(qts, regs[k], v[(x >> 16) % ARRAY_SIZE(v)]);
            }
        }
        /* the largest screens only now and then: they take a while */
        if (i % 20) {
            wr(qts, V_DSC_SIZE, H << 16 | W);
        }
        wr(qts, V_MIXER_EN, 0x14015401 | (i & 1) << 8);
        wr(qts, V_LAYER_EN, 0x1111);
        if (i & 2) {
            /* what applies at once, with no frame to look at it before */
            wr(qts, V_DSC_ENABLE, 0);
            wr(qts, V_DSC_ENABLE, 0x10);
        } else {
            wr(qts, V_SHADOW0, ~0u);
            qtest_clock_step(qts, 17000000);
        }
        pixel(qts, 0, 0);
        if (i % 8 == 7) {
            qtest_system_reset(qts);
            qtest_writel(qts, CPM_CLKGR0,
                         qtest_readl(qts, CPM_CLKGR0) & ~GATE_VDE);
            vde_start(qts, W, H, 1650, 750);
        }
    }
    qtest_quit(qts);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    qtest_add_func("ingenic-a1-vde/gate", test_gate);
    qtest_add_func("ingenic-a1-vde/reset-values", test_reset_values);
    qtest_add_func("ingenic-a1-vde/keep", test_keep);
    qtest_add_func("ingenic-a1-vde/regs", test_regs);
    qtest_add_func("ingenic-a1-vde/frames", test_frames);
    qtest_add_func("ingenic-a1-vde/phases", test_phases);
    qtest_add_func("ingenic-a1-vde/console", test_console);
    qtest_add_func("ingenic-a1-vde/stack", test_stack);
    qtest_add_func("ingenic-a1-vde/alpha", test_alpha);
    qtest_add_func("ingenic-a1-vde/alpha-1555", test_alpha_1555);
    qtest_add_func("ingenic-a1-vde/key", test_key);
    qtest_add_func("ingenic-a1-vde/cursor", test_cursor);
    qtest_add_func("ingenic-a1-vde/latch", test_latch);
    qtest_add_func("ingenic-a1-vde/crop", test_crop);
    qtest_add_func("ingenic-a1-vde/size-check", test_size_check);
    qtest_add_func("ingenic-a1-vde/zoom", test_zoom);
    qtest_add_func("ingenic-a1-vde/stall", test_stall);
    qtest_add_func("ingenic-a1-vde/hostile", test_hostile);
    return g_test_run();
}
