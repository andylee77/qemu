/*
 * QTest testcase for the Ingenic A1 IPU
 *
 * Descriptors are built in RAM the way the vendor libimp builds them: four
 * header words, then register writes as a (count << 16 | register) word and
 * its values, ended by a write of 1 to 0x1010. The chain is started through
 * +0x14 and +0x10; its end sets STATUS to 3, IIP raw bit 0 and INTC source
 * 46.
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include <math.h>
#include <pthread.h>
#include <sched.h>
#include "qemu/bswap.h"
#include "libqtest.h"

#define IPU             0x13080000
#define CPM_CLKGR0      0x10000030
#define GATE_IPU        (1u << 29)
#define INTC_ISR1       0x12300020      /* sources 32 to 63 */
#define GO              0x10
#define CHAIN           0x14
#define STATUS          0x20
#define STATUS_CLR      0x24
#define RESET           0x40
#define IIP_RAW         0x1014
#define IIP_CLR         0x1018
#define IIP_MASK        0x101c
#define STATUS_MASK     0x2c
#define RESET2          0x1024
#define IDLE            0x5c
#define REG_FG          0x1060
#define REG_OT          0x10a0

#define DESC            0x00700000
#define SRC             0x00800000
#define SRC_UV          0x00810000
#define DST             0x00900000
#define DST_UV          0x00910000

#define T_ARGB8888      4
#define T_ARGB1555      6
#define T_NV12          8
#define PIXEL_ALPHA     0x100           /* INFO2 */
#define ALPHA_LIMIT     0x8000          /* OT's INFO, as libimp has it */
#define INFO(type, order) (1u << 31 | (order) << 20 | (type) << 16 | 0xff)

typedef struct Desc {
    uint32_t words[512];
    unsigned n;
} Desc;

static void desc_begin(Desc *d, uint32_t op)
{
    d->n = 4;
    d->words[0] = op;
    d->words[1] = 0xffffffff;
    d->words[2] = 0;
    d->words[3] = 0;
}

static void desc_regs(Desc *d, uint32_t reg, unsigned count,
                      const uint32_t *v)
{
    d->words[d->n++] = count << 16 | reg;
    for (unsigned i = 0; i < count; i++) {
        d->words[d->n++] = v[i];
    }
}

static void desc_kick(Desc *d)
{
    uint32_t one = 1;

    desc_regs(d, 0x1010, 1, &one);
}

static void desc_put(Desc *d, QTestState *qts, uint32_t addr)
{
    d->words[0] |= (d->n - 4) << 16;
    qtest_memwrite(qts, addr, d->words, d->n * 4);
}

/* The IPU's clock gate (CPM CLKGR0 bit 29) is shut at power-on */
static QTestState *ipu_boot(void)
{
    QTestState *qts = qtest_init("-machine ingenic-a1");

    qtest_writel(qts, CPM_CLKGR0, qtest_readl(qts, CPM_CLKGR0) & ~GATE_IPU);
    return qts;
}

/* The driver unmasks the interrupt; the reset value of +0x2c is 3 */
static QTestState *ipu_init(void)
{
    QTestState *qts = ipu_boot();

    qtest_writel(qts, IPU + STATUS_MASK, 0);
    return qts;
}

static void ipu_go(QTestState *qts, uint32_t addr)
{
    qtest_writel(qts, IPU + CHAIN, addr);
    qtest_writel(qts, IPU + GO, 1);
}

static void ipu_wait_done(QTestState *qts)
{
    g_assert_cmphex(qtest_readl(qts, IPU + STATUS), ==, 0);
    qtest_clock_step(qts, 100000000);
    g_assert_cmphex(qtest_readl(qts, IPU + STATUS), ==, 3);
}

static void ipu_ack(QTestState *qts)
{
    qtest_writel(qts, IPU + STATUS_CLR, 3);
    qtest_writel(qts, IPU + IIP_CLR, 1);
    g_assert_cmphex(qtest_readl(qts, IPU + STATUS), ==, 0);
    g_assert_cmphex(qtest_readl(qts, IPU + IIP_RAW), ==, 0);
}

/* A chain of one job: FG and OT surfaces, no scaler */
static void job_fg_ot(Desc *d, uint32_t op, uint32_t w, uint32_t h,
                      uint32_t src, uint32_t sstride, uint32_t sinfo,
                      uint32_t dst, uint32_t dstride, uint32_t dinfo)
{
    uint32_t fg[7] = { w << 16 | h, src, 0, sstride, sinfo, PIXEL_ALPHA, 0 };
    uint32_t ot[5] = { w << 16 | h, dst, 0, dstride, dinfo | ALPHA_LIMIT };

    desc_begin(d, op);
    desc_regs(d, REG_FG, 7, fg);
    desc_regs(d, REG_OT, 5, ot);
    desc_kick(d);
}

/* Gated, every register reads 0 and takes no write; open, the version */
static void test_gate(void)
{
    QTestState *qts = qtest_init("-machine ingenic-a1");

    g_assert(qtest_readl(qts, CPM_CLKGR0) & GATE_IPU);
    g_assert_cmphex(qtest_readl(qts, IPU), ==, 0);
    g_assert_cmphex(qtest_readl(qts, IPU + STATUS_MASK), ==, 0);
    g_assert_cmphex(qtest_readl(qts, IPU + 0x1040), ==, 0);
    qtest_writel(qts, IPU + 0x1040, 0x12345678);
    qtest_writel(qts, CPM_CLKGR0, qtest_readl(qts, CPM_CLKGR0) & ~GATE_IPU);
    g_assert_cmphex(qtest_readl(qts, IPU), ==, 0x20210708);
    g_assert_cmphex(qtest_readl(qts, IPU + STATUS_MASK), ==, 3);
    g_assert_cmphex(qtest_readl(qts, IPU + 0x1040), ==, 0x028001e0);
    qtest_quit(qts);
}

static void test_reset(void)
{
    QTestState *qts = ipu_boot();
    static const struct {
        uint32_t reg, val;
    } rv[] = {
        { 0x00, 0x20210708 }, { 0x2c, 3 }, { 0x80, 0x00140120 },
        { 0x84, 0 }, { 0xfc, 0 }, { 0x1000, 0x20210708 },
        { 0x1040, 0x028001e0 }, { 0x1044, 0 }, { 0x1050, 0xff },
        { 0x1054, 0xff }, { 0x1060, 0x028001e0 }, { 0x1070, 0xff },
        { 0x1074, 0xff }, { 0x1080, 0x028001e0 }, { 0x10a0, 0x028001e0 },
        { 0x10b0, 0xff }, { 0x10d0, 0x80100000 }, { 0x10d4, 0 },
        { 0x10fc, 0 }, { 0x1110, 0 }, { 0x1114, 0x4000 }, { 0x1118, 0x4000 },
        { 0x1120, 0x8080 }, { 0x1140, 0x028001e0 }, { 0x1144, 0xff },
        { 0x5c, 0 },
    };

    for (unsigned i = 0; i < ARRAY_SIZE(rv); i++) {
        g_assert_cmphex(qtest_readl(qts, IPU + rv[i].reg), ==, rv[i].val);
    }
    qtest_writel(qts, IPU + RESET2, 1);
    qtest_writel(qts, IPU + RESET, 1);
    g_assert_cmphex(qtest_readl(qts, IPU + RESET), ==, 0);
    g_assert_cmphex(qtest_readl(qts, IPU + RESET2), ==, 0);
    g_assert_cmphex(qtest_readl(qts, IPU + STATUS), ==, 0);
    g_assert_cmphex(qtest_readl(qts, IPU + IIP_RAW), ==, 0);
    qtest_writel(qts, IPU + IIP_MASK, 0xf);
    g_assert_cmphex(qtest_readl(qts, IPU + IIP_MASK), ==, 0xf);
    /* +0x40 clears +0x101c, keeps +0x14 and +0x2c (measured on an A1N) */
    qtest_writel(qts, IPU + CHAIN, 0x12345678);
    qtest_writel(qts, IPU + STATUS_MASK, 0);
    qtest_writel(qts, IPU + RESET, 1);
    g_assert_cmphex(qtest_readl(qts, IPU + IIP_MASK), ==, 0);
    g_assert_cmphex(qtest_readl(qts, IPU + CHAIN), ==, 0x12345678);
    g_assert_cmphex(qtest_readl(qts, IPU + STATUS_MASK), ==, 0);
    qtest_quit(qts);
}

/* The CPM words the IPU's driver sets: IPUMCDR stores, SRBC0's stop acks */
static void test_cpm(void)
{
    QTestState *qts = ipu_boot();

    g_assert_cmphex(qtest_readl(qts, 0x100000bc), ==, 0);
    qtest_writel(qts, 0x100000bc, 0x80000001);
    g_assert_cmphex(qtest_readl(qts, 0x100000bc), ==, 0x80000001);
    g_assert_cmphex(qtest_readl(qts, 0x100000f0), ==, 0);
    qtest_writel(qts, 0x100000f0, 0x00200000);
    g_assert_cmphex(qtest_readl(qts, 0x100000f0), ==, 0x00300000);
    qtest_writel(qts, 0x100000f0, 0);
    qtest_writel(qts, 0x100000f0, 0x00400000);
    g_assert_cmphex(qtest_readl(qts, 0x100000f0), ==, 0x00400000);
    qtest_quit(qts);
}

/* Write all ones, read what a register keeps, then zero */
static void test_keep(void)
{
    QTestState *qts = ipu_boot();
    static const struct {
        uint32_t reg, mask;
    } k[] = {
        { 0x14, ~0u }, { 0x2c, ~0u }, { 0x101c, ~0u }, { 0x1040, ~0u },
        { 0x1044, ~0u }, { 0x104c, ~0u }, { 0x1060, ~0u }, { 0x10a0, ~0u },
        { 0x10c0, ~0u }, { 0x10c4, ~0u }, { 0x1050, 0xc2ffffff },
        { 0x10c8, 0x80000001 }, { 0x10d0, 0xffff0003 },
        { 0x10d4, 0x3fff3fff }, { 0x1108, 0x80000fff },
        { 0x1110, 0x01011111 }, { 0x1114, 0x001fffff },
    };

    for (unsigned i = 0; i < ARRAY_SIZE(k); i++) {
        qtest_writel(qts, IPU + k[i].reg, ~0u);
        g_assert_cmphex(qtest_readl(qts, IPU + k[i].reg), ==, k[i].mask);
        qtest_writel(qts, IPU + k[i].reg, 0);
        g_assert_cmphex(qtest_readl(qts, IPU + k[i].reg), ==, 0);
    }
    qtest_quit(qts);
}

/* +0x1024 clears nothing; +0x40 and +0x1020 restore the reset values */
static void test_resets(void)
{
    QTestState *qts = ipu_boot();
    static const uint32_t regs[] = { 0x1040, 0x1060 };

    for (unsigned r = 0; r < 3; r++) {
        uint32_t reg = r == 0 ? RESET2 : r == 1 ? RESET : 0x1020;

        for (unsigned i = 0; i < ARRAY_SIZE(regs); i++) {
            qtest_writel(qts, IPU + regs[i], 0x12345678);
        }
        qtest_writel(qts, IPU + reg, 1);
        g_assert_cmphex(qtest_readl(qts, IPU + reg), ==, 0);
        for (unsigned i = 0; i < ARRAY_SIZE(regs); i++) {
            g_assert_cmphex(qtest_readl(qts, IPU + regs[i]), ==,
                            r == 0 ? 0x12345678 : 0x028001e0);
        }
        g_assert_cmphex(qtest_readl(qts, IPU + 0x1000), ==, 0x20210708);
    }
    qtest_quit(qts);
}

static void test_copy_argb(void)
{
    QTestState *qts = ipu_init();
    enum { W = 13, H = 9, SS = 64, DS = 80 };
    uint8_t src[SS * H], dst[DS * H], want[DS * H], got[DS * H];
    Desc d;

    for (unsigned i = 0; i < sizeof(src); i++) {
        src[i] = i * 7 + 3;
    }
    memset(dst, 0xa5, sizeof(dst));
    memcpy(want, dst, sizeof(want));
    for (int y = 0; y < H; y++) {
        memcpy(want + y * DS, src + y * SS, W * 4);
    }
    qtest_memwrite(qts, SRC, src, sizeof(src));
    qtest_memwrite(qts, DST, dst, sizeof(dst));
    job_fg_ot(&d, 2, W, H, SRC, SS, INFO(T_ARGB8888, 0),
              DST, DS, INFO(T_ARGB8888, 0));
    desc_put(&d, qts, DESC);
    ipu_go(qts, DESC);
    g_assert_cmphex(qtest_readl(qts, INTC_ISR1) >> 14 & 1, ==, 0);
    ipu_wait_done(qts);
    g_assert_cmphex(qtest_readl(qts, INTC_ISR1) >> 14 & 1, ==, 1);
    qtest_memread(qts, DST, got, sizeof(got));
    g_assert(!memcmp(got, want, sizeof(got)));
    ipu_ack(qts);
    g_assert_cmphex(qtest_readl(qts, INTC_ISR1) >> 14 & 1, ==, 0);
    qtest_quit(qts);
}

/*
 * A negative stride goes up from the address given, the last row's: a flip,
 * as libimp's overturn does it (its CRC on an A1N is this result's)
 */
static void test_copy_flip(void)
{
    QTestState *qts = ipu_init();
    enum { W = 10, H = 6, S = 32 };
    uint8_t src[S * H], got[S * H], want[S * H];
    Desc d;

    for (unsigned i = 0; i < sizeof(src); i++) {
        src[i] = i * 11 + 5;
    }
    memset(want, 0, sizeof(want));
    for (int y = 0; y < H; y++) {
        memcpy(want + y * S, src + (H - 1 - y) * S, W * 2);
    }
    qtest_memwrite(qts, SRC, src, sizeof(src));
    memset(got, 0, sizeof(got));
    qtest_memwrite(qts, DST, got, sizeof(got));
    job_fg_ot(&d, 5, W, H, SRC + (H - 1) * S, (uint16_t)-S,
              INFO(T_ARGB1555, 0), DST, S, INFO(T_ARGB1555, 0));
    desc_put(&d, qts, DESC);
    ipu_go(qts, DESC);
    ipu_wait_done(qts);
    qtest_memread(qts, DST, got, sizeof(got));
    g_assert(!memcmp(got, want, sizeof(got)));
    qtest_quit(qts);
}

static void test_copy_nv12(void)
{
    QTestState *qts = ipu_init();
    enum { W = 16, H = 8, S = 32 };
    uint8_t y[S * H], uv[S * H / 2], gy[S * H], guv[S * H / 2];
    Desc d;
    uint32_t fg[7] = { W << 16 | H, SRC, SRC_UV, (S << 16) | S,
                       INFO(T_NV12, 0) | 1u << 30, PIXEL_ALPHA, 0 };
    uint32_t ot[5] = { W << 16 | H, DST, DST_UV, (S << 16) | S,
                       INFO(T_NV12, 0) | 1u << 30 };

    for (unsigned i = 0; i < sizeof(y); i++) {
        y[i] = i * 3;
    }
    for (unsigned i = 0; i < sizeof(uv); i++) {
        uv[i] = i * 5 + 1;
    }
    memset(gy, 0, sizeof(gy));
    memset(guv, 0, sizeof(guv));
    qtest_memwrite(qts, SRC, y, sizeof(y));
    qtest_memwrite(qts, SRC_UV, uv, sizeof(uv));
    qtest_memwrite(qts, DST, gy, sizeof(gy));
    qtest_memwrite(qts, DST_UV, guv, sizeof(guv));
    desc_begin(&d, 2);
    desc_regs(&d, REG_FG, 7, fg);
    desc_regs(&d, REG_OT, 5, ot);
    desc_kick(&d);
    desc_put(&d, qts, DESC);
    ipu_go(qts, DESC);
    ipu_wait_done(qts);
    qtest_memread(qts, DST, gy, sizeof(gy));
    qtest_memread(qts, DST_UV, guv, sizeof(guv));
    for (int r = 0; r < H; r++) {
        g_assert(!memcmp(gy + r * S, y + r * S, W));
    }
    for (int r = 0; r < H / 2; r++) {
        g_assert(!memcmp(guv + r * S, uv + r * S, W));
    }
    g_assert_cmphex(guv[S * H / 2 - 1], ==, 0);
    qtest_quit(qts);
}


static void run_job(QTestState *qts, Desc *d)
{
    desc_put(d, qts, DESC);
    ipu_go(qts, DESC);
    ipu_wait_done(qts);
}

/* A constant FG (INFO bit 25) fills OT's rectangle with INFO3 */
static void test_fill(void)
{
    QTestState *qts = ipu_init();
    enum { W = 12, H = 5, S = 64 };
    uint8_t got[S * H], want[S * H];
    uint32_t fg[7] = { 0, 0, 0, 0, INFO(3, 0) | 1u << 25, 0x100, 0xfd00 };
    uint32_t ot[5] = { W << 16 | H, DST, 0, S, INFO(T_ARGB1555, 0) };
    Desc d;

    memset(want, 0x55, sizeof(want));
    for (int y = 0; y < H; y++) {
        for (int x = 0; x < W; x++) {
            want[y * S + x * 2] = 0x00;
            want[y * S + x * 2 + 1] = 0xfd;
        }
    }
    memset(got, 0x55, sizeof(got));
    qtest_memwrite(qts, DST, got, sizeof(got));
    desc_begin(&d, 3);
    desc_regs(&d, REG_FG, 7, fg);
    desc_regs(&d, REG_OT, 5, ot);
    desc_kick(&d);
    run_job(qts, &d);
    qtest_memread(qts, DST, got, sizeof(got));
    g_assert(!memcmp(got, want, sizeof(got)));
    qtest_quit(qts);
}

/* OT bit 28 turns each row round, a pixel at a time */
static void test_mirror(void)
{
    QTestState *qts = ipu_init();
    enum { W = 9, H = 4, S = 48 };
    uint8_t src[S * H], got[S * H], want[S * H];
    Desc d;

    for (unsigned i = 0; i < sizeof(src); i++) {
        src[i] = i * 13 + 7;
    }
    memset(want, 0, sizeof(want));
    for (int y = 0; y < H; y++) {
        for (int x = 0; x < W; x++) {
            memcpy(want + y * S + x * 4, src + y * S + (W - 1 - x) * 4, 4);
        }
    }
    qtest_memwrite(qts, SRC, src, sizeof(src));
    memset(got, 0, sizeof(got));
    qtest_memwrite(qts, DST, got, sizeof(got));
    job_fg_ot(&d, 6, W, H, SRC, S, INFO(T_ARGB8888, 0), DST, S,
              INFO(T_ARGB8888, 0) | 1u << 28);
    run_job(qts, &d);
    qtest_memread(qts, DST, got, sizeof(got));
    g_assert(!memcmp(got, want, sizeof(got)));
    qtest_quit(qts);
}

/* A one pixel wide NV12 picture has no chroma pair to turn round */
static void test_mirror_narrow(void)
{
    QTestState *qts = ipu_init();
    const uint8_t y[4] = { 11, 12, 13, 14 }, uv[4] = { 0xee, 0xee, 0xee, 0xee };
    uint8_t gy[4], guv[4];
    uint32_t fg[7] = { 1 << 16 | 4, SRC, SRC_UV, 1 << 16 | 1,
                       INFO(T_NV12, 0) | 1u << 30, PIXEL_ALPHA, 0 };
    uint32_t ot[5] = { 1 << 16 | 4, DST, DST_UV, 1 << 16 | 1,
                       INFO(T_NV12, 0) | 1u << 30 | 1u << 28 };
    Desc d;

    qtest_memwrite(qts, SRC, y, sizeof(y));
    qtest_memset(qts, DST, 0, sizeof(y));
    qtest_memwrite(qts, DST_UV, uv, sizeof(uv));
    desc_begin(&d, 2);
    desc_regs(&d, REG_FG, 7, fg);
    desc_regs(&d, REG_OT, 5, ot);
    desc_kick(&d);
    run_job(qts, &d);
    qtest_memread(qts, DST, gy, sizeof(gy));
    qtest_memread(qts, DST_UV, guv, sizeof(guv));
    g_assert(!memcmp(gy, y, sizeof(y)));
    g_assert(!memcmp(guv, uv, sizeof(uv)));
    qtest_quit(qts);
}

/*
 * A chain of 40 copies is run in pieces of a microsecond of the host's time:
 * the BQL is let go between descriptors. Nothing the guest sees differs:
 * running until the chain's time is up, a second GO and a stop in the middle
 * change nothing, a reset drops it
 */
enum { CH_N = 40, CH_W = 64, CH_H = 64, CH_STEP = 0x4000 };

static QTestState *chain_init(void)
{
    QTestState *qts = qtest_init("-machine ingenic-a1 "
                                 "-global ingenic-a1-ipu.x-slice-us=1");
    uint8_t px[CH_W * CH_H * 4];

    qtest_writel(qts, CPM_CLKGR0, qtest_readl(qts, CPM_CLKGR0) & ~GATE_IPU);
    qtest_writel(qts, IPU + STATUS_MASK, 0);
    for (unsigned i = 0; i < sizeof(px); i++) {
        px[i] = i * 7 + 3;
    }
    qtest_memwrite(qts, SRC, px, sizeof(px));
    for (unsigned k = 0; k < CH_N; k++) {
        Desc d;
        uint32_t fg[7] = { CH_W << 16 | CH_H, SRC, 0, CH_W * 4,
                           INFO(T_ARGB8888, 0), PIXEL_ALPHA, 0 };
        uint32_t ot[5] = { CH_W << 16 | CH_H, DST + k * CH_STEP, 0, CH_W * 4,
                           INFO(T_ARGB8888, 0) | ALPHA_LIMIT };

        desc_begin(&d, 2);
        desc_regs(&d, REG_FG, 7, fg);
        desc_regs(&d, REG_OT, 5, ot);
        desc_kick(&d);
        d.words[1] = k + 1 < CH_N ? DESC + (k + 1) * 0x400 : 0xffffffff;
        desc_put(&d, qts, DESC + k * 0x400);
    }
    return qts;
}

static void chain_check(QTestState *qts)
{
    uint8_t want[CH_W * CH_H * 4], got[CH_W * CH_H * 4];

    qtest_memread(qts, SRC, want, sizeof(want));
    for (unsigned k = 0; k < CH_N; k++) {
        qtest_memread(qts, DST + k * CH_STEP, got, sizeof(got));
        g_assert(!memcmp(got, want, sizeof(got)));
    }
}

static void chain_wait(QTestState *qts)
{
    for (int i = 0; i < 100 && qtest_readl(qts, IPU + STATUS) != 3; i++) {
        qtest_clock_step(qts, 10000000);
    }
    g_assert_cmphex(qtest_readl(qts, IPU + STATUS), ==, 3);
    g_assert_cmphex(qtest_readl(qts, IPU + IDLE), ==, 0x000d0000 | CH_N);
}

static void test_chain_pieces(void)
{
    QTestState *qts = chain_init();

    ipu_go(qts, DESC);
    /* running, and a second GO with another chain does not start it */
    g_assert_cmphex(qtest_readl(qts, IPU + IDLE), ==, 0x000d0000);
    ipu_go(qts, DESC + 5 * 0x400);
    chain_wait(qts);
    chain_check(qts);
    qtest_quit(qts);
}

static void test_chain_stop(void)
{
    QTestState *qts = chain_init();

    ipu_go(qts, DESC);
    qtest_qmp_assert_success(qts, "{'execute': 'stop'}");
    /* the whole chain is in memory before a snapshot could be taken */
    chain_check(qts);
    qtest_qmp_assert_success(qts, "{'execute': 'cont'}");
    chain_wait(qts);
    qtest_quit(qts);
}

static void test_chain_reset(void)
{
    QTestState *qts = chain_init();

    ipu_go(qts, DESC);
    qtest_writel(qts, IPU + RESET, 1);
    g_assert_cmphex(qtest_readl(qts, IPU + IDLE), ==, 0);
    for (int i = 0; i < 20; i++) {
        qtest_clock_step(qts, 10000000);
    }
    g_assert_cmphex(qtest_readl(qts, IPU + STATUS), ==, 0);
    /* and the block takes a chain again */
    ipu_go(qts, DESC);
    chain_wait(qts);
    qtest_quit(qts);
}

/* CLIP: INFO bit 0 keeps the box, clear keeps all but it */
static void clip_case(bool inside)
{
    QTestState *qts = ipu_init();
    enum { W = 16, H = 10, S = 32, CX = 4, CY = 2, CW = 6, CH = 5 };
    uint8_t src[S * H], got[S * H], want[S * H];
    uint32_t clip[3] = { CX << 16 | CY, CW << 16 | CH, 1u << 31 | inside };
    Desc d;

    for (unsigned i = 0; i < sizeof(src); i++) {
        src[i] = i * 3 + 1;
    }
    memset(want, 0x77, sizeof(want));
    for (int y = 0; y < H; y++) {
        for (int x = 0; x < W; x++) {
            bool in = x >= CX && x < CX + CW && y >= CY && y < CY + CH;

            if (in == inside) {
                memcpy(want + y * S + x * 2, src + y * S + x * 2, 2);
            }
        }
    }
    qtest_memwrite(qts, SRC, src, sizeof(src));
    memset(got, 0x77, sizeof(got));
    qtest_memwrite(qts, DST, got, sizeof(got));
    job_fg_ot(&d, 7, W, H, SRC, S, INFO(T_ARGB1555, 0), DST, S,
              INFO(T_ARGB1555, 0));
    d.n--;
    d.n--;
    desc_regs(&d, 0x10c0, 3, clip);
    desc_kick(&d);
    run_job(qts, &d);
    qtest_memread(qts, DST, got, sizeof(got));
    g_assert(!memcmp(got, want, sizeof(got)));
    qtest_quit(qts);
}

static void test_clip_inside(void)
{
    clip_case(true);
}

static void test_clip_outside(void)
{
    clip_case(false);
}

/* The scaler's table: bilinear, 513 phases of eight taps, each summing 2048 */
static void put_bilinear_table(QTestState *qts, uint32_t addr)
{
    uint16_t tab[513 * 8] = { 0 };

    for (int p = 0; p <= 512; p++) {
        tab[p * 8 + 3] = 2048 - 4 * p;
        tab[p * 8 + 4] = 4 * p;
    }
    qtest_memwrite(qts, addr, tab, sizeof(tab));
}

#define TAB_V   (DESC + 0x1000)         /* descriptor word 2 */
#define TAB_H   (DESC + 0x4000)         /* and word 3 */

/*
 * A table of eight taps with no symmetry, another one for each salt. The
 * part reads rows 0 to 256 only: those above hold 512 on every tap.
 */
static void make_table(int16_t (*tab)[8], unsigned salt)
{
    for (int p = 0; p <= 512; p++) {
        int sum = 0;

        for (int k = 0; k < 8; k++) {
            tab[p][k] = p > 256 ? 512 : ((p * (k + 3) + salt * k) % 97) - 40;
            sum += tab[p][k];
        }
        if (p <= 256) {
            tab[p][3 + salt % 2] += 2048 - sum;
        }
    }
}

static void put_table(QTestState *qts, uint32_t addr, int16_t (*tab)[8])
{
    uint16_t t[513 * 8];

    for (int i = 0; i < 513 * 8; i++) {
        t[i] = cpu_to_le16(tab[i / 8][i % 8] & 0x3fff);
    }
    qtest_memwrite(qts, addr, t, sizeof(t));
}

/* Output o of one line, n pixels stride bytes apart, as an A1N makes it */
static uint8_t ref_scale(int16_t (*tab)[8], unsigned step, unsigned o,
                         const uint8_t *line, int n, int stride)
{
    unsigned pos = step * o, row = ((pos & 0x3fff) + 16) >> 5;
    int i0 = pos >> 14, sum = 1024;

    for (int k = 0; k < 8; k++) {
        int w = row > 256 ? tab[512 - row][7 - k] : tab[row][k];

        sum += w * line[MIN(MAX(i0 - 3 + k, 0), n - 1) * stride];
    }
    sum >>= 11;
    return sum < 0 ? 0 : sum > 255 ? 255 : sum;
}

static void resize_job(QTestState *qts, unsigned sw, unsigned sh,
                       unsigned sstride, unsigned dw, unsigned dh,
                       unsigned dstride)
{
    uint32_t sc[6] = { 0x10011, (sw << 14) / dw, (sh << 14) / dh, 0, 0, 0 };
    uint32_t fg[7] = { sw << 16 | sh, SRC, 0, sstride, INFO(T_ARGB8888, 0),
                       PIXEL_ALPHA, 0 };
    uint32_t ot[5] = { dw << 16 | dh, DST, 0, dstride, INFO(T_ARGB8888, 0) };
    Desc d;

    desc_begin(&d, 4 | 0x30);
    d.words[2] = TAB_V;
    d.words[3] = TAB_H;
    desc_regs(&d, REG_FG, 7, fg);
    desc_regs(&d, REG_OT, 5, ot);
    desc_regs(&d, 0x1110, 6, sc);
    desc_kick(&d);
    run_job(qts, &d);
}

static void resize_case(unsigned sw, unsigned sh, unsigned dw, unsigned dh)
{
    QTestState *qts = ipu_init();
    uint8_t *src = g_malloc(sw * sh * 4), *want = g_malloc(dw * dh * 4);
    uint8_t *mid = g_malloc(sw * dh * 4), *got = g_malloc(dw * dh * 4);
    unsigned hs = (sw << 14) / dw, vs = (sh << 14) / dh;
    int16_t th[513][8], tv[513][8];

    make_table(tv, 5);
    make_table(th, 18);
    for (unsigned i = 0; i < sw * sh * 4; i++) {
        src[i] = i * 37 + (i >> 3) * 5;
    }
    for (unsigned y = 0; y < dh; y++) {
        for (unsigned x = 0; x < sw * 4; x++) {
            mid[y * sw * 4 + x] = ref_scale(tv, vs, y, src + x, sh, sw * 4);
        }
        for (unsigned x = 0; x < dw * 4; x++) {
            want[y * dw * 4 + x] = ref_scale(th, hs, x / 4,
                                             mid + y * sw * 4 + x % 4, sw, 4);
        }
    }
    qtest_memwrite(qts, SRC, src, sw * sh * 4);
    put_table(qts, TAB_V, tv);
    put_table(qts, TAB_H, th);
    resize_job(qts, sw, sh, sw * 4, dw, dh, dw * 4);
    qtest_memread(qts, DST, got, dw * dh * 4);
    g_assert_cmpmem(got, dw * dh * 4, want, dw * dh * 4);
    qtest_quit(qts);
    g_free(src);
    g_free(want);
    g_free(mid);
    g_free(got);
}

static void test_resize_half(void)
{
    resize_case(32, 16, 16, 8);
}

static void test_resize_up(void)
{
    resize_case(13, 7, 29, 17);
}

static void test_resize_odd(void)
{
    resize_case(40, 30, 23, 11);
}

/* Unlike ratios: down one way and up the other */
static void test_resize_unlike(void)
{
    resize_case(48, 10, 16, 37);
    resize_case(9, 40, 35, 13);
}

/*
 * The table libimp makes for a reduction by ratio tenths: a Lanczos curve
 * over the distance, normalised row by row into one array, so that rows
 * that share a distance overwrite each other's taps, as on the part
 */
static void make_vendor_table(int16_t (*tab)[8], unsigned ratio)
{
    static int raw[2049], cf[2049];
    double scale = MAX(ratio / 10.0, 1.2);

    raw[0] = 1535;
    for (int n = 1; n <= 2048; n++) {
        double x = n / (512.0 * scale);
        double v = 1535.0 * 2 * sin(G_PI * x / 2) * sin(G_PI * x) /
                   (G_PI * G_PI * x * x);

        raw[n] = v < 0 ? v - 0.5 : v + 0.5;
    }
    for (int p = 0; p <= 512; p++) {
        int s = 0;

        for (int k = -3; k <= 4; k++) {
            s += raw[abs(k * 512 - p)];
        }
        for (int k = -3; k <= 4; k++) {
            int d = abs(k * 512 - p), v = raw[d] * 2048;

            cf[d] = (v < 0 ? v - s / 2 : v + s / 2) / s;
        }
    }
    for (int p = 0; p <= 512; p++) {
        for (int k = 0; k < 8; k++) {
            tab[p][k] = cf[abs((k - 3) * 512 - p)];
        }
    }
}

static uint32_t crc_of(const uint8_t *p, size_t n)
{
    uint32_t c = ~0u;

    while (n--) {
        c ^= *p++;
        for (int k = 0; k < 8; k++) {
            c = c >> 1 ^ (c & 1 ? 0xedb88320 : 0);
        }
    }
    return ~c;
}

/* Four resizes with libimp's tables: the CRCs of their results on an A1N */
static void test_resize_a1n(void)
{
    static const struct {
        uint16_t sw, sh, dw, dh, dstride;
        uint32_t bytes;
        uint8_t ratio;
        uint32_t crc;
    } c[] = {
        { 256, 128, 128, 64, 1024, 256 * 128 * 4, 13, 0x3fcfc081 },
        { 128, 64, 256, 128, 1024, 256 * 128 * 4, 5, 0x6037c6f5 },
        { 640, 360, 213, 120, 2560, 640 * 360 * 4, 13, 0x1a52b434 },
        { 640, 360, 400, 225, 2560, 640 * 360 * 4, 13, 0x0192d81e },
    };
    QTestState *qts = ipu_init();
    size_t n = 640 * 360 * 4;
    g_autofree uint8_t *px = g_malloc(n);
    int16_t tab[513][8];

    for (unsigned i = 0; i < n / 4; i++) {
        stl_le_p(px + i * 4, (uint32_t)(i * 37 & 0xff) << 24 |
                 (i % 640 & 0xff) << 16 | (i / 640 & 0xff) << 8 | (i * 7 & 0xff));
    }
    qtest_memwrite(qts, SRC, px, n);
    for (unsigned i = 0; i < ARRAY_SIZE(c); i++) {
        make_vendor_table(tab, c[i].ratio);
        put_table(qts, TAB_V, tab);
        put_table(qts, TAB_H, tab);
        qtest_memset(qts, DST, 0, c[i].bytes);
        resize_job(qts, c[i].sw, c[i].sh, c[i].sw * 4, c[i].dw, c[i].dh,
                   c[i].dstride);
        qtest_memread(qts, DST, px, c[i].bytes);
        g_assert_cmphex(crc_of(px, c[i].bytes), ==, c[i].crc);
        ipu_ack(qts);
    }
    qtest_quit(qts);
}

/* 65536 times a cubic kernel (a = -1/2) at u / 65536 pixels */
static int64_t cubic(uint32_t u)
{
    int64_t u2 = (uint64_t)u * u >> 16, u3 = u2 * u >> 16;

    if (u >= 2 << 16) {
        return 0;
    }
    return u < 1 << 16 ? (3 * u3 - 5 * u2) / 2 + (1 << 16) :
                         (5 * u2 - u3 - 8 * (int64_t)u + (4 << 16)) / 2;
}

/* The table a mainline driver makes for src pixels to dst: that kernel */
static void make_cubic_table(int16_t (*tab)[8], unsigned src, unsigned dst)
{
    for (int p = 0; p <= 512; p++) {
        int64_t w[8], sum = 0;
        int big = 0, rest = 2048;

        for (int k = 0; k < 8; k++) {
            uint64_t d = abs((k - 3) * 512 - p) * 128;

            w[k] = cubic(src > dst ? d * dst / src : d);
            sum += w[k];
            big = w[k] > w[big] ? k : big;
        }
        for (int k = 0; k < 8; k++) {
            tab[p][k] = (w[k] * 4096 + sum) / (sum * 2);
            rest -= tab[p][k];
        }
        if (p == 256 && big == 3) {
            tab[p][3] += rest / 2;
            tab[p][4] += rest - rest / 2;
        } else {
            tab[p][big] += rest;
        }
    }
}

/*
 * Seven jobs run on an A1N one by one, and the CRCs of what it wrote, row
 * padding (0xcd before the job) included: 24-bit pixels out and in, a scale
 * with unlike ratios and tables, and the alpha of sources that have none
 */
static void test_silicon(void)
{
    static const struct {
        const char *name;
        uint8_t stype, sorder, sbpp, dtype, dorder, dbpp;
        uint16_t sw, sh, dw, dh;
        uint32_t src_crc, crc;
    } c[] = {
        { "rgb24-dst", 4, 0, 4, 0, 5, 3, 64, 48, 64, 48,
          0xd99fedf4, 0x4de43143 },
        { "bgr24-dst", 4, 0, 4, 0, 0, 3, 64, 48, 64, 48,
          0xd99fedf4, 0x23141877 },
        { "rgb24-src", 0, 5, 3, 4, 0, 4, 64, 48, 64, 48,
          0x23141877, 0xfa929598 },
        { "bgr24-src", 0, 0, 3, 4, 0, 4, 64, 48, 64, 48,
          0x23141877, 0x9ae8a765 },
        { "scale-unlike", 4, 0, 4, 4, 0, 4, 100, 60, 37, 90,
          0x17171733, 0x4dbf52fc },
        { "rgb888-alpha", 0, 0, 3, 4, 0, 4, 64, 48, 64, 48,
          0x23141877, 0x9ae8a765 },
        { "rgb565-alpha", 1, 0, 2, 4, 0, 4, 64, 48, 64, 48,
          0x45288b57, 0x4bf968c2 },
    };
    QTestState *qts = ipu_init();
    g_autofree uint8_t *px = g_malloc(32768);
    int16_t tab[513][8];

    for (unsigned i = 0; i < ARRAY_SIZE(c); i++) {
        bool scale = c[i].sw != c[i].dw;
        unsigned ss = ROUND_UP(c[i].sw * c[i].sbpp, 4);
        unsigned ds = ROUND_UP(c[i].dw * c[i].dbpp, 4);
        uint32_t one = 1;
        uint32_t fg[7] = { c[i].sw << 16 | c[i].sh, SRC, 0, ss,
                           INFO(c[i].stype, c[i].sorder), PIXEL_ALPHA, 0 };
        uint32_t ot[5] = { c[i].dw << 16 | c[i].dh, DST, 0, ds,
                           INFO(c[i].dtype, c[i].dorder) | ALPHA_LIMIT };
        uint32_t sc[6] = { 0x11, (c[i].sw << 14) / c[i].dw,
                           (c[i].sh << 14) / c[i].dh, 0, 0x8080, 0 };
        Desc d;

        for (unsigned y = 0; y < c[i].sh; y++) {
            for (unsigned x = 0; x < ss; x++) {
                unsigned k = x % c[i].sbpp;

                px[y * ss + x] = x / c[i].sbpp * (7 + k) + y * (3 + 2 * k) +
                                 k * 31;
            }
        }
        g_assert_cmphex(crc_of(px, ss * c[i].sh), ==, c[i].src_crc);
        qtest_memwrite(qts, SRC, px, ss * c[i].sh);
        qtest_memset(qts, DST, 0xcd, ds * c[i].dh);
        desc_begin(&d, scale ? 0x3e : 0xd);
        if (scale) {
            make_cubic_table(tab, c[i].sh, c[i].dh);
            put_table(qts, TAB_V, tab);
            make_cubic_table(tab, c[i].sw, c[i].dw);
            put_table(qts, TAB_H, tab);
            d.words[2] = TAB_V;
            d.words[3] = TAB_H;
        }
        desc_regs(&d, 0x1020, 1, &one);
        desc_regs(&d, REG_FG, 7, fg);
        desc_regs(&d, REG_OT, 5, ot);
        if (scale) {
            desc_regs(&d, 0x1110, 6, sc);
        }
        desc_kick(&d);
        run_job(qts, &d);
        qtest_memread(qts, DST, px, ds * c[i].dh);
        g_test_message("%s", c[i].name);
        g_assert_cmphex(crc_of(px, ds * c[i].dh), ==, c[i].crc);
        ipu_ack(qts);
    }
    qtest_quit(qts);
}

/* Two bilinear passes at half the size read every second pixel as it is */
static void test_resize_every_second(void)
{
    QTestState *qts = ipu_init();
    uint8_t src[8 * 4 * 4], got[4 * 2 * 4];
    uint32_t sc[6] = { 0x10011, 0x8000, 0x8000, 0, 0, 0 };
    uint32_t fg[7] = { 8 << 16 | 4, SRC, 0, 32, INFO(T_ARGB8888, 0),
                       PIXEL_ALPHA, 0 };
    uint32_t ot[5] = { 4 << 16 | 2, DST, 0, 16, INFO(T_ARGB8888, 0) };
    Desc d;

    for (unsigned i = 0; i < sizeof(src); i++) {
        src[i] = i * 29;
    }
    qtest_memwrite(qts, SRC, src, sizeof(src));
    put_bilinear_table(qts, TAB_H);
    put_bilinear_table(qts, TAB_V);
    desc_begin(&d, 4 | 0x30);
    d.words[2] = TAB_H;
    d.words[3] = TAB_V;
    desc_regs(&d, REG_FG, 7, fg);
    desc_regs(&d, REG_OT, 5, ot);
    desc_regs(&d, 0x1110, 6, sc);
    desc_kick(&d);
    run_job(qts, &d);
    qtest_memread(qts, DST, got, sizeof(got));
    for (int y = 0; y < 2; y++) {
        for (int x = 0; x < 4; x++) {
            for (int c = 0; c < 4; c++) {
                g_assert_cmpint(got[(y * 4 + x) * 4 + c], ==,
                                src[(2 * y * 8 + 2 * x) * 4 + c]);
            }
        }
    }
    qtest_quit(qts);
}

/* The default conversions libimp programs: BT.709, full range */
static const uint32_t csc_yuv2rgb[6] = {
    0x80000002, 0x00000400, 0x3f400400, 0x076c0400, 0x3e21064d, 0x00000000,
};
static const uint32_t csc_rgb2yuv[6] = {
    0x80000001, 0x02dc00da, 0x3e753f8b, 0x3e2f0200, 0x0200004a, 0x00003fd1,
};

static uint8_t clamp_u8(int v)
{
    return v < 0 ? 0 : v > 255 ? 255 : v;
}

/* NV12 to ARGB1555 through the YUV to RGB matrix */
static void test_csc_nv12_rgb(void)
{
    QTestState *qts = ipu_init();
    enum { W = 16, H = 8 };
    uint8_t y[W * H], uv[W * H / 2];
    uint16_t got[W * H];
    uint32_t fg[7] = { W << 16 | H, SRC, SRC_UV, W << 16 | W,
                       INFO(T_NV12, 0) | 1u << 30, PIXEL_ALPHA, 0 };
    uint32_t ot[5] = { W << 16 | H, DST, 0, W * 2, INFO(T_ARGB1555, 0) };
    Desc d;

    for (unsigned i = 0; i < sizeof(y); i++) {
        y[i] = i * 7 + 20;
    }
    for (unsigned i = 0; i < sizeof(uv); i++) {
        uv[i] = i * 11 + 60;
    }
    qtest_memwrite(qts, SRC, y, sizeof(y));
    qtest_memwrite(qts, SRC_UV, uv, sizeof(uv));
    desc_begin(&d, 8);
    desc_regs(&d, REG_FG, 7, fg);
    desc_regs(&d, REG_OT, 5, ot);
    desc_regs(&d, 0x10d0, 6, csc_yuv2rgb);
    desc_kick(&d);
    run_job(qts, &d);
    qtest_memread(qts, DST, got, sizeof(got));
    for (int r = 0; r < H; r++) {
        for (int x = 0; x < W; x++) {
            int yy = y[r * W + x];
            int cb = uv[(r / 2) * W + (x & ~1)] - 128;
            int cr = uv[(r / 2) * W + (x & ~1) + 1] - 128;
            int rr = clamp_u8(yy + ((1613 * cr + 512) >> 10));
            int gg = clamp_u8(yy + ((-192 * cb - 479 * cr + 512) >> 10));
            int bb = clamp_u8(yy + ((1900 * cb + 512) >> 10));
            uint16_t want = 0x8000 | (rr >> 3) << 10 | (gg >> 3) << 5 | bb >> 3;

            g_assert_cmphex(GUINT16_FROM_LE(got[r * W + x]), ==, want | 0x8000);
        }
    }
    qtest_quit(qts);
}

/* ARGB8888 to NV12: the Y plane and the chroma of each block's first pixel */
static void test_csc_rgb_nv12(void)
{
    QTestState *qts = ipu_init();
    enum { W = 8, H = 4 };
    uint8_t src[W * H * 4], y[W * H], uv[W * H / 2];
    uint32_t fg[7] = { W << 16 | H, SRC, 0, W * 4, INFO(T_ARGB8888, 0),
                       PIXEL_ALPHA, 0 };
    uint32_t ot[5] = { W << 16 | H, DST, DST_UV, W << 16 | W,
                       INFO(T_NV12, 0) | 1u << 30 };
    Desc d;

    for (unsigned i = 0; i < sizeof(src); i++) {
        src[i] = i * 19 + 3;
    }
    qtest_memwrite(qts, SRC, src, sizeof(src));
    desc_begin(&d, 8);
    desc_regs(&d, REG_FG, 7, fg);
    desc_regs(&d, REG_OT, 5, ot);
    desc_regs(&d, 0x10d0, 6, csc_rgb2yuv);
    desc_kick(&d);
    run_job(qts, &d);
    qtest_memread(qts, DST, y, sizeof(y));
    qtest_memread(qts, DST_UV, uv, sizeof(uv));
    for (int r = 0; r < H; r++) {
        for (int x = 0; x < W; x++) {
            const uint8_t *p = src + (r * W + x) * 4;
            int rr = p[2], gg = p[1], bb = p[0];
            int yy = clamp_u8((218 * rr + 732 * gg + 74 * bb + 512) >> 10);

            g_assert_cmpint(y[r * W + x], ==, yy);
            if (!(r & 1) && !(x & 1)) {
                int cb = clamp_u8(((-117 * rr - 395 * gg + 512 * bb + 512)
                                   >> 10) + 128);
                int cr = clamp_u8(((512 * rr - 465 * gg - 47 * bb + 512)
                                   >> 10) + 128);

                g_assert_cmpint(uv[(r / 2) * W + x], ==, cb);
                g_assert_cmpint(uv[(r / 2) * W + x + 1], ==, cr);
            }
        }
    }
    qtest_quit(qts);
}

#define REG_BK          0x1040
#define REG_OSD         0x1108

/* The blend counts in 256ths, and 255 as all of them */
static int part(int v)
{
    return v + (v == 255);
}

/* FG over BK: SRCOVER with the global alpha of FG, and the explicit modes */
static void blend_case(uint32_t cmd, uint32_t m1, uint32_t m2, int alpha)
{
    QTestState *qts = ipu_init();
    enum { W = 8, H = 4 };
    uint8_t fgp[W * H * 4], bgp[W * H * 4], got[W * H * 4];
    uint32_t bk[7] = { W << 16 | H, SRC + 0x1000, 0, W * 4,
                       INFO(T_ARGB8888, 0),
                       PIXEL_ALPHA, 0 };
    uint32_t fg[7] = { W << 16 | H, SRC, 0, W * 4, INFO(T_ARGB8888, 0),
                       2 << 8 | alpha, 0 };
    uint32_t ot[5] = { W << 16 | H, DST, 0, W * 4, INFO(T_ARGB8888, 0) };
    uint32_t osd = 1u << 31 | m2 << 8 | m1 << 4 | cmd;
    Desc d;

    for (unsigned i = 0; i < sizeof(fgp); i++) {
        fgp[i] = i * 23 + 9;
        bgp[i] = i * 41 + 200;
    }
    qtest_memwrite(qts, SRC, fgp, sizeof(fgp));
    qtest_memwrite(qts, SRC + 0x1000, bgp, sizeof(bgp));
    desc_begin(&d, 10);
    desc_regs(&d, REG_BK, 7, bk);
    desc_regs(&d, REG_FG, 7, fg);
    desc_regs(&d, REG_OT, 5, ot);
    desc_regs(&d, REG_OSD, 1, &osd);
    desc_kick(&d);
    run_job(qts, &d);
    qtest_memread(qts, DST, got, sizeof(got));
    for (unsigned i = 0; i < sizeof(got); i += 4) {
        for (int c = 0; c < 4; c++) {
            /* byte 3 is A, 2 R, 1 G, 0 B */
            int a2 = alpha;
            int p1 = bgp[i + c], p2 = c == 3 ? a2 : fgp[i + c];
            int f1 = cmd == 3 ? 255 - a2 : m1 == 1 ? 255 : 0;
            int f2 = cmd == 3 || m2 == 1 ? 255 : 0;
            int want = MIN((part(p1) * part(f1) + part(p2) * part(f2) + 128)
                           >> 8, 255);

            g_assert_cmpint(got[i + c], ==, want);
        }
    }
    qtest_quit(qts);
}

static void test_blend_over(void)
{
    blend_case(3, 0, 0, 0x80);
}

/*
 * libimp's source over with the pixels' alpha, as an A1N ran it: pictures of
 * a benchmark, then all pairs of the two alphas and of the two colours. The
 * CRCs are of what the part wrote.
 */
static void test_blend_silicon(void)
{
    static const struct {
        const char *name;
        unsigned h;
        uint32_t bk_crc, fg_crc, crc;
    } c[] = {
        { "benchmark", 128, 0x05012850, 0x172f45c8, 0x6b22edff },
        { "alphas", 256, 0xb8fbd2de, 0x870310d1, 0x80a43e84 },
        { "colours", 256, 0xdef836f2, 0xdfb7fd27, 0x1b5abfd6 },
    };
    enum { W = 256 };
    const uint32_t bkat = 0x00a00000;
    QTestState *qts = ipu_init();
    g_autofree uint8_t *bk = g_malloc(W * 256 * 4);
    g_autofree uint8_t *fg = g_malloc(W * 256 * 4);

    for (unsigned n = 0; n < ARRAY_SIZE(c); n++) {
        unsigned size = W * c[n].h * 4;
        uint32_t rbk[7] = { W << 16 | c[n].h, bkat, 0, W * 4, 0x80040000,
                            0x1ff, 0 };
        uint32_t rfg[7] = { W << 16 | c[n].h, SRC, 0, W * 4, 0x800400ff,
                            0x1ff, 0 };
        uint32_t ot[5] = { W << 16 | c[n].h, DST, 0, W * 4, 0x800480ff };
        uint32_t one = 1, zero = 0, osd = 0x80000003;
        Desc d;

        for (uint32_t i = 0; i < size / 4; i++) {
            uint32_t x = i % W, y = i / W, b, f;

            if (n == 0) {
                b = (i * 37 & 0xff) << 24 | (i % 640 & 0xff) << 16 |
                    (i / 640 & 0xff) << 8 | (i * 7 & 0xff);
                f = 0xff000000 | i * 2654435761u >> 8;
            } else if (n == 1) {
                b = y << 24 | 0x0040c0;
                f = x << 24 | 0xff8010;
            } else {
                b = 0xff000000 | y * 0x010101;
                f = 0x5a000000 | x * 0x010101;
            }
            stl_le_p(bk + i * 4, b);
            stl_le_p(fg + i * 4, f);
        }
        if (n == 0) {
            /* what the benchmark's case before it leaves in the buffer */
            for (unsigned i = 0; i < 8192; i++) {
                fg[i] = 16 + i * 3 % 220;
            }
            for (unsigned i = 0; i < 4096; i++) {
                fg[8192 + i] = 64 + i * 5 % 128;
            }
        }
        g_test_message("%s", c[n].name);
        g_assert_cmphex(crc_of(bk, size), ==, c[n].bk_crc);
        g_assert_cmphex(crc_of(fg, size), ==, c[n].fg_crc);
        qtest_memwrite(qts, bkat, bk, size);
        qtest_memwrite(qts, SRC, fg, size);
        desc_begin(&d, 0xa);
        desc_regs(&d, 0x1020, 1, &one);
        desc_regs(&d, REG_BK, 7, rbk);
        desc_regs(&d, REG_FG, 7, rfg);
        desc_regs(&d, REG_OT, 5, ot);
        desc_regs(&d, 0x10cc, 1, &zero);
        desc_regs(&d, REG_OSD, 1, &osd);
        desc_kick(&d);
        run_job(qts, &d);
        qtest_memread(qts, DST, bk, size);
        g_assert_cmphex(crc_of(bk, size), ==, c[n].crc);
        ipu_ack(qts);
    }
    qtest_quit(qts);
}

static void test_blend_add(void)
{
    blend_case(0, 1, 1, 0xff);
}

/* Each descriptor starts by clearing the job registers: no stale clip box */
static void test_regs_cleared(void)
{
    QTestState *qts = ipu_init();
    enum { W = 16, H = 4, S = 32 };
    uint8_t src[S * H], got[S * H];
    uint32_t clip[3] = { 4 << 16 | 1, 3 << 16 | 2, 1u << 31 | 1 };
    uint32_t one = 1;
    Desc d;

    for (unsigned i = 0; i < sizeof(src); i++) {
        src[i] = i * 5 + 3;
    }
    qtest_memwrite(qts, SRC, src, sizeof(src));
    memset(got, 0x77, sizeof(got));
    qtest_memwrite(qts, DST, got, sizeof(got));
    job_fg_ot(&d, 7, W, H, SRC, S, INFO(T_ARGB1555, 0), DST, S,
              INFO(T_ARGB1555, 0));
    d.n -= 2;
    desc_regs(&d, 0x10c0, 3, clip);
    desc_kick(&d);
    d.words[1] = DESC + 0x400;
    desc_put(&d, qts, DESC);
    desc_begin(&d, 2);
    desc_regs(&d, 0x1020, 1, &one);
    {
        uint32_t fg[7] = { W << 16 | H, SRC, 0, S, INFO(T_ARGB1555, 0),
                           PIXEL_ALPHA, 0 };
        uint32_t ot[5] = { W << 16 | H, DST + 0x1000, 0, S,
                           INFO(T_ARGB1555, 0) | ALPHA_LIMIT };

        desc_regs(&d, REG_FG, 7, fg);
        desc_regs(&d, REG_OT, 5, ot);
    }
    desc_kick(&d);
    desc_put(&d, qts, DESC + 0x400);
    ipu_go(qts, DESC);
    ipu_wait_done(qts);
    qtest_memread(qts, DST + 0x1000, got, sizeof(got));
    g_assert(!memcmp(got, src, sizeof(got)));
    qtest_quit(qts);
}

/* Two descriptors linked by the next address run one after the other */
static void test_chain(void)
{
    QTestState *qts = ipu_init();
    uint8_t a[64], b[64], got[64];
    Desc d;

    memset(a, 0x11, sizeof(a));
    memset(b, 0x22, sizeof(b));
    qtest_memwrite(qts, SRC, a, sizeof(a));
    qtest_memwrite(qts, SRC + 0x1000, b, sizeof(b));
    job_fg_ot(&d, 2, 8, 2, SRC, 32, INFO(T_ARGB8888, 0), DST, 32,
              INFO(T_ARGB8888, 0));
    d.words[1] = DESC + 0x400;
    desc_put(&d, qts, DESC);
    job_fg_ot(&d, 2, 8, 2, SRC + 0x1000, 32, INFO(T_ARGB8888, 0),
              DST + 0x1000, 32, INFO(T_ARGB8888, 0));
    desc_put(&d, qts, DESC + 0x400);
    ipu_go(qts, DESC);
    ipu_wait_done(qts);
    qtest_memread(qts, DST, got, sizeof(got));
    g_assert_cmphex(got[0], ==, 0x11);
    qtest_memread(qts, DST + 0x1000, got, sizeof(got));
    g_assert_cmphex(got[0], ==, 0x22);
    qtest_quit(qts);
}

/*
 * A finished job reads STATUS 3 and IIP raw bit 0, the low half of +0x5c is
 * 0 while it runs and the number of descriptors after it, and the IRQ drops
 * once both are cleared (all measured on an A1N, which sets IIP raw bit 0
 * about 1 us before STATUS; here they come together so that the driver's
 * handler never finds STATUS clear)
 */
static void test_done_bits(void)
{
    QTestState *qts = ipu_init();
    uint8_t px[64];
    Desc d;

    memset(px, 0x5a, sizeof(px));
    qtest_memwrite(qts, SRC, px, sizeof(px));
    job_fg_ot(&d, 2, 8, 2, SRC, 32, INFO(T_ARGB8888, 0), DST, 32,
              INFO(T_ARGB8888, 0));
    desc_put(&d, qts, DESC);
    g_assert_cmphex(qtest_readl(qts, IPU + IDLE), ==, 0);
    ipu_go(qts, DESC);
    g_assert_cmphex(qtest_readl(qts, IPU + IDLE), ==, 0x000d0000);
    g_assert_cmphex(qtest_readl(qts, IPU + GO), ==, 0);
    g_assert_cmphex(qtest_readl(qts, IPU + IIP_RAW), ==, 0);
    ipu_wait_done(qts);
    g_assert_cmphex(qtest_readl(qts, IPU + IDLE), ==, 0x000d0001);
    g_assert_cmphex(qtest_readl(qts, IPU + IIP_RAW), ==, 1);
    qtest_writel(qts, IPU + STATUS_CLR, 3);
    g_assert_cmphex(qtest_readl(qts, INTC_ISR1) >> 14 & 1, ==, 0);
    qtest_quit(qts);
}

/*
 * A job lasts the longer of its output and its source rows: 1.665 ns per
 * output pixel (an upscale) or 1.11 ns per source pixel (a downscale), plus
 * 1 us (rates measured on an A1N, the 1 us assumed)
 */
static void job_time_case(unsigned sw, unsigned sh, unsigned dw, unsigned dh,
                          int64_t before_ns, int64_t after_ns)
{
    QTestState *qts = ipu_init();
    unsigned hs = (sw << 14) / dw, vs = (sh << 14) / dh;
    uint32_t sc[6] = { 0x10011, hs, vs, 0, 0, 0 };
    uint32_t fg[7] = { sw << 16 | sh, SRC, 0, sw * 4, INFO(T_ARGB8888, 0),
                       PIXEL_ALPHA, 0 };
    uint32_t ot[5] = { dw << 16 | dh, DST, 0, dw * 4, INFO(T_ARGB8888, 0) };
    Desc d;

    put_bilinear_table(qts, TAB_H);
    put_bilinear_table(qts, TAB_V);
    desc_begin(&d, 4 | 0x30);
    d.words[2] = TAB_H;
    d.words[3] = TAB_V;
    desc_regs(&d, REG_FG, 7, fg);
    desc_regs(&d, REG_OT, 5, ot);
    desc_regs(&d, 0x1110, 6, sc);
    desc_kick(&d);
    desc_put(&d, qts, DESC);
    ipu_go(qts, DESC);
    qtest_clock_step(qts, before_ns);
    g_assert_cmphex(qtest_readl(qts, IPU + STATUS), ==, 0);
    qtest_clock_step(qts, after_ns - before_ns);
    g_assert_cmphex(qtest_readl(qts, IPU + STATUS), ==, 3);
    qtest_quit(qts);
}

static void test_job_time(void)
{
    /* 256x128 out: 54.6 us; 32768 source pixels: 36.4 us */
    job_time_case(128, 64, 256, 128, 50000, 60000);
    job_time_case(256, 128, 32, 16, 30000, 40000);
}

/*
 * A user that dies mid-job leaves the job running: the next user's first
 * wait ends with the job's own done (STATUS 3, once), not at once. On an
 * A1N that wait returned 3.8 to 5 ms after the 1080p job it found running.
 */
static void test_stale_job(void)
{
    QTestState *qts = ipu_init();
    uint32_t sc[6] = { 0x10011, (128 << 14) / 256, (64 << 14) / 128, 0, 0, 0 };
    uint32_t fg[7] = { 128 << 16 | 64, SRC, 0, 128 * 4, INFO(T_ARGB8888, 0),
                       PIXEL_ALPHA, 0 };
    uint32_t ot[5] = { 256 << 16 | 128, DST, 0, 256 * 4, INFO(T_ARGB8888, 0) };
    Desc d;

    put_bilinear_table(qts, TAB_H);
    put_bilinear_table(qts, TAB_V);
    desc_begin(&d, 4 | 0x30);
    d.words[2] = TAB_H;
    d.words[3] = TAB_V;
    desc_regs(&d, REG_FG, 7, fg);
    desc_regs(&d, REG_OT, 5, ot);
    desc_regs(&d, 0x1110, 6, sc);
    desc_kick(&d);
    desc_put(&d, qts, DESC);
    ipu_go(qts, DESC);
    /* the new user finds it busy, and a GO of its own changes nothing */
    qtest_clock_step(qts, 20000);
    g_assert_cmphex(qtest_readl(qts, IPU + IDLE), ==, 0x000d0000);
    g_assert_cmphex(qtest_readl(qts, IPU + STATUS), ==, 0);
    ipu_go(qts, DESC);
    qtest_clock_step(qts, 20000);
    g_assert_cmphex(qtest_readl(qts, IPU + STATUS), ==, 0);
    qtest_clock_step(qts, 20000);
    g_assert_cmphex(qtest_readl(qts, IPU + STATUS), ==, 3);
    g_assert_cmphex(qtest_readl(qts, IPU + IIP_RAW), ==, 1);
    qtest_writel(qts, IPU + STATUS_CLR, 3);
    qtest_writel(qts, IPU + IIP_CLR, 1);
    g_assert_cmphex(qtest_readl(qts, IPU + STATUS), ==, 0);
    qtest_clock_step(qts, 100000);
    g_assert_cmphex(qtest_readl(qts, IPU + STATUS), ==, 0);
    qtest_quit(qts);
}

/*
 * The types of 24 bits, in memory low byte first: RGB888 has no alpha field,
 * ARGB8565 one of 8 bits. order is the code of INFO bits 23:20.
 */
static const struct {
    uint8_t type, order;
} fmt24[] = {
    { 0, 0 }, { 0, 5 }, { 0, 8 }, { 0, 13 },
    { 5, 0 }, { 5, 5 }, { 5, 8 }, { 5, 13 },
};

static void put24(uint8_t *o, unsigned type, unsigned order, uint32_t argb)
{
    unsigned a = argb >> 24, r = argb >> 16 & 0xff, g = argb >> 8 & 0xff;
    unsigned b = argb & 0xff;
    uint32_t v;

    if (order == 5 || order == 13) {
        unsigned t = r;

        r = b;
        b = t;
    }
    if (type == 0) {
        v = r << 16 | g << 8 | b;
    } else {
        v = (r >> 3) << 11 | (g >> 2) << 5 | b >> 3;
        v = order < 8 ? a << 16 | v : v << 8 | a;
    }
    o[0] = v;
    o[1] = v >> 8;
    o[2] = v >> 16;
}

/* What a 24-bit pixel made of argb gives in ARGB8888 */
static uint32_t back24(unsigned type, uint32_t argb)
{
    unsigned r = argb >> 16 & 0xff, g = argb >> 8 & 0xff, b = argb & 0xff;

    if (type == 0) {
        return argb;
    }
    return ((r & 0xf8) | r >> 5) << 16 | ((g & 0xfc) | g >> 6) << 8 |
           (b & 0xf8) | b >> 5;
}

/* ARGB8888 to each 24-bit type and back; the colours are compared */
static void test_fmt24(void)
{
    QTestState *qts = ipu_init();
    enum { W = 11, H = 3, S4 = 64, S3 = 52 };
    uint8_t src[S4 * H], got[S4 * H], packed[S3 * H], want[S3 * H];
    Desc d;

    for (unsigned i = 0; i < sizeof(src); i++) {
        src[i] = i * 41 + 13;
    }
    for (unsigned k = 0; k < ARRAY_SIZE(fmt24); k++) {
        unsigned type = fmt24[k].type, order = fmt24[k].order;

        memset(want, 0x5a, sizeof(want));
        for (int y = 0; y < H; y++) {
            for (int x = 0; x < W; x++) {
                put24(want + y * S3 + x * 3, type, order,
                      ldl_le_p(src + y * S4 + x * 4));
            }
        }
        memset(packed, 0x5a, sizeof(packed));
        qtest_memwrite(qts, SRC, src, sizeof(src));
        qtest_memwrite(qts, DST, packed, sizeof(packed));
        job_fg_ot(&d, 8, W, H, SRC, S4, INFO(T_ARGB8888, 0), DST, S3,
                  INFO(type, order));
        run_job(qts, &d);
        qtest_memread(qts, DST, packed, sizeof(packed));
        for (unsigned i = 0; i < sizeof(want); i++) {
            /* the alpha byte's value is not this test's */
            if (type == 5 && i % S3 < W * 3 &&
                i % S3 % 3 == (order < 8 ? 2 : 0)) {
                want[i] = packed[i];
            }
        }
        g_assert_cmpmem(packed, sizeof(packed), want, sizeof(want));
        g_assert_cmphex(qtest_readl(qts, IPU + IIP_RAW), ==, 1);
        ipu_ack(qts);

        qtest_memwrite(qts, SRC_UV, want, sizeof(want));
        job_fg_ot(&d, 8, W, H, SRC_UV, S3, INFO(type, order), DST_UV, S4,
                  INFO(T_ARGB8888, 0));
        run_job(qts, &d);
        qtest_memread(qts, DST_UV, got, sizeof(got));
        for (int y = 0; y < H; y++) {
            for (int x = 0; x < W; x++) {
                uint32_t p = ldl_le_p(src + y * S4 + x * 4);

                g_assert_cmphex(ldl_le_p(got + y * S4 + x * 4) & 0xffffff, ==,
                                back24(type, p) & 0xffffff);
            }
        }
        ipu_ack(qts);
    }
    qtest_quit(qts);
}

/*
 * ARGB8888 of each channel order to each: a V4L2 driver's conversions, which
 * an A1N does right. The bytes in memory of order 0 are B G R A, of 5
 * R G B A, of 8 A B G R and of 13 A R G B.
 */
static void test_order(void)
{
    static const uint8_t order[4] = { 0, 5, 8, 13 };
    /* where R, G, B and A lie */
    static const uint8_t at[4][4] = {
        { 2, 1, 0, 3 }, { 0, 1, 2, 3 }, { 3, 2, 1, 0 }, { 1, 2, 3, 0 },
    };
    QTestState *qts = ipu_init();
    uint8_t src[32], got[32];

    for (unsigned i = 0; i < sizeof(src); i++) {
        src[i] = i * 53 + 7;
    }
    qtest_memwrite(qts, SRC, src, sizeof(src));
    for (int from = 0; from < 4; from++) {
        for (int to = 0; to < 4; to++) {
            Desc d;

            job_fg_ot(&d, 8, 4, 2, SRC, 16, INFO(T_ARGB8888, order[from]),
                      DST, 16, INFO(T_ARGB8888, order[to]));
            run_job(qts, &d);
            qtest_memread(qts, DST, got, sizeof(got));
            for (unsigned i = 0; i < sizeof(src); i += 4) {
                for (int c = 0; c < 4; c++) {
                    g_assert_cmphex(got[i + at[to][c]], ==,
                                    src[i + at[from][c]]);
                }
            }
            ipu_ack(qts);
        }
    }
    qtest_quit(qts);
}

/* NV12 to each 24-bit type, the job of a video player: grey stays grey */
static void test_nv12_fmt24(void)
{
    QTestState *qts = ipu_init();
    enum { W = 16, H = 4 };
    uint8_t y[W * H], uv[W * H / 2], got[W * H * 3], want[3];
    Desc d;

    for (unsigned i = 0; i < sizeof(y); i++) {
        y[i] = i * 4;
    }
    memset(uv, 128, sizeof(uv));
    qtest_memwrite(qts, SRC, y, sizeof(y));
    qtest_memwrite(qts, SRC_UV, uv, sizeof(uv));
    for (unsigned k = 0; k < ARRAY_SIZE(fmt24); k++) {
        unsigned type = fmt24[k].type, order = fmt24[k].order;
        unsigned a = type == 5 ? (order < 8 ? 2 : 0) : 3;
        uint32_t fg[7] = { W << 16 | H, SRC, SRC_UV, W << 16 | W,
                           INFO(T_NV12, 0) | 1u << 30, PIXEL_ALPHA, 0 };
        uint32_t ot[5] = { W << 16 | H, DST, 0, W * 3, INFO(type, order) };

        desc_begin(&d, 8);
        desc_regs(&d, REG_FG, 7, fg);
        desc_regs(&d, REG_OT, 5, ot);
        desc_regs(&d, 0x10d0, 6, csc_yuv2rgb);
        desc_kick(&d);
        run_job(qts, &d);
        qtest_memread(qts, DST, got, sizeof(got));
        for (unsigned i = 0; i < W * H; i++) {
            put24(want, type, order, y[i] * 0x010101);
            for (unsigned c = 0; c < 3; c++) {
                if (c != a) {
                    g_assert_cmphex(got[i * 3 + c], ==, want[c]);
                }
            }
        }
        ipu_ack(qts);
    }
    qtest_quit(qts);
}

/* The chain never ends: busy, no interrupt, until +0x40; then all is well */
static void check_endless(QTestState *qts)
{
    uint8_t px[64];
    Desc d;

    ipu_go(qts, DESC);
    qtest_clock_step(qts, 100000000000ll);
    g_assert_cmphex(qtest_readl(qts, IPU + STATUS), ==, 0);
    g_assert_cmphex(qtest_readl(qts, IPU + IDLE), ==, 0x000d0000);
    g_assert_cmphex(qtest_readl(qts, INTC_ISR1) >> 14 & 1, ==, 0);
    qtest_writel(qts, IPU + RESET, 1);
    g_assert_cmphex(qtest_readl(qts, IPU + IDLE), ==, 0);
    job_fg_ot(&d, 2, 8, 2, SRC, 32, INFO(T_ARGB8888, 0), DST, 32,
              INFO(T_ARGB8888, 0));
    desc_put(&d, qts, DESC + 0x800);
    memset(px, 0x3c, sizeof(px));
    qtest_memwrite(qts, SRC, px, sizeof(px));
    ipu_go(qts, DESC + 0x800);
    ipu_wait_done(qts);
    g_assert_cmphex(qtest_readl(qts, DST), ==, 0x3c3c3c3c);
    ipu_ack(qts);
}

static void test_endless(void)
{
    QTestState *qts = ipu_init();
    Desc d;

    /* a descriptor that is its own next */
    job_fg_ot(&d, 2, 8, 2, SRC, 32, INFO(T_ARGB8888, 0), DST, 32,
              INFO(T_ARGB8888, 0));
    d.words[1] = DESC;
    desc_put(&d, qts, DESC);
    check_endless(qts);

    /* three that lead into a loop of three */
    for (unsigned i = 0; i < 6; i++) {
        desc_begin(&d, 2);
        d.words[1] = DESC + 0x20 * (i < 5 ? i + 1 : 3);
        desc_put(&d, qts, DESC + 0x20 * i);
    }
    check_endless(qts);

    /* one of 240 fills of 4096x4096: more work than a chain may have */
    {
        uint32_t fg[7] = { 0, 0, 0, 0, INFO(4, 0) | 1u << 25, 0x100, 0 };
        uint32_t ot[5] = { 4096u << 16 | 4096, 0x1f000000, 0, 0,
                           INFO(T_ARGB8888, 0) };

        desc_begin(&d, 3);
        desc_regs(&d, REG_FG, 7, fg);
        desc_regs(&d, REG_OT, 5, ot);
        for (int i = 0; i < 240; i++) {
            desc_kick(&d);
        }
        desc_put(&d, qts, DESC);
        check_endless(qts);
    }
    qtest_quit(qts);
}

/* A chain of 256, longer than the 64 rectangles libimp's jobs were seen with */
static void test_long_chain(void)
{
    QTestState *qts = ipu_init();
    uint32_t want[256];
    uint32_t got[256];

    for (unsigned i = 0; i < 256; i++) {
        Desc d;

        want[i] = cpu_to_le32(0x01010101 * i);
        job_fg_ot(&d, 2, 1, 1, SRC + 4 * i, 4, INFO(T_ARGB8888, 0),
                  DST + 4 * i, 4, INFO(T_ARGB8888, 0));
        if (i < 255) {
            d.words[1] = DESC + 0x80 * (i + 1);
        }
        desc_put(&d, qts, DESC + 0x80 * i);
    }
    qtest_memwrite(qts, SRC, want, sizeof(want));
    ipu_go(qts, DESC);
    ipu_wait_done(qts);
    qtest_memread(qts, DST, got, sizeof(got));
    g_assert_cmpmem(got, sizeof(got), want, sizeof(want));
    g_assert_cmphex(qtest_readl(qts, IPU + IDLE), ==, 0x000d0100);
    qtest_quit(qts);
}

/*
 * The alpha of a conversion: with INFO2 bits 9:8 = 1 the pixel's, 0 for
 * NV12, which has none, and 0 for all if they are 0. A one-bit alpha is set
 * from the value in OT's INFO bits 15:8 on. All seen on an A1N, but the
 * last with a limit of 0 only.
 */
static void test_alpha(void)
{
    static const uint32_t px[4] = { 0x00112233, 0x7f445566, 0x80778899,
                                    0xffaabbcc };
    QTestState *qts = ipu_init();
    uint32_t src[4], got[4];
    uint16_t got16[4];

    for (int i = 0; i < 4; i++) {
        src[i] = cpu_to_le32(px[i]);
    }
    qtest_memwrite(qts, SRC, src, sizeof(src));
    for (int mode = 0; mode < 2; mode++) {
        uint32_t fg[7] = { 4 << 16 | 1, SRC, 0, 16, INFO(T_ARGB8888, 0),
                           mode << 8, 0 };
        uint32_t ot[5] = { 4 << 16 | 1, DST, 0, 16, INFO(T_ARGB8888, 0) };
        Desc d;

        desc_begin(&d, 8);
        desc_regs(&d, REG_FG, 7, fg);
        desc_regs(&d, REG_OT, 5, ot);
        desc_kick(&d);
        run_job(qts, &d);
        qtest_memread(qts, DST, got, sizeof(got));
        for (int i = 0; i < 4; i++) {
            g_assert_cmphex(le32_to_cpu(got[i]), ==,
                            mode ? px[i] : px[i] & 0xffffff);
        }
        ipu_ack(qts);
    }
    for (int limit = 0; limit <= 0x80; limit += 0x80) {
        uint32_t fg[7] = { 4 << 16 | 1, SRC, 0, 16, INFO(T_ARGB8888, 0),
                           PIXEL_ALPHA, 0 };
        uint32_t ot[5] = { 4 << 16 | 1, DST, 0, 8,
                           INFO(T_ARGB1555, 0) | limit << 8 };
        Desc d;

        desc_begin(&d, 8);
        desc_regs(&d, REG_FG, 7, fg);
        desc_regs(&d, REG_OT, 5, ot);
        desc_kick(&d);
        run_job(qts, &d);
        qtest_memread(qts, DST, got16, sizeof(got16));
        for (int i = 0; i < 4; i++) {
            g_assert_cmpint(le16_to_cpu(got16[i]) >> 15, ==,
                            px[i] >> 24 >= limit);
        }
        ipu_ack(qts);
    }
    {
        uint32_t fg[7] = { 4 << 16 | 1, SRC, SRC, 16 << 16 | 16,
                           INFO(T_NV12, 0) | 1u << 30, PIXEL_ALPHA, 0 };
        uint32_t ot[5] = { 4 << 16 | 1, DST, 0, 16, INFO(T_ARGB8888, 0) };
        Desc d;

        desc_begin(&d, 8);
        desc_regs(&d, REG_FG, 7, fg);
        desc_regs(&d, REG_OT, 5, ot);
        desc_regs(&d, 0x10d0, 6, csc_yuv2rgb);
        desc_kick(&d);
        run_job(qts, &d);
        qtest_memread(qts, DST, got, sizeof(got));
        for (int i = 0; i < 4; i++) {
            g_assert_cmphex(le32_to_cpu(got[i]) >> 24, ==, 0);
        }
    }
    qtest_quit(qts);
}

/* A copy within one surface is memmove()'s, whichever way it goes */
static void test_overlap(void)
{
    static const int moves[5][2] = {
        { 0, 1 }, { 0, -1 }, { 1, 0 }, { -1, 0 }, { 1, 1 },
    };
    enum { W = 32, H = 16 };
    QTestState *qts = ipu_init();
    uint32_t src[W * H], want[W * H], got[W * H];

    for (unsigned i = 0; i < W * H; i++) {
        src[i] = i * 2654435761u;
    }
    for (unsigned m = 0; m < ARRAY_SIZE(moves); m++) {
        int dx = moves[m][0], dy = moves[m][1];
        int sx = dx < 0, sy = dy < 0;
        int from = sy * W + sx, to = (sy + dy) * W + sx + dx;
        Desc d;

        memcpy(want, src, sizeof(want));
        for (int y = 0; y < H - 1; y++) {
            memcpy(want + to + y * W, src + from + y * W, (W - 1) * 4);
        }
        qtest_memwrite(qts, SRC, src, sizeof(src));
        job_fg_ot(&d, 2, W - 1, H - 1, SRC + from * 4, W * 4,
                  INFO(T_ARGB8888, 0), SRC + to * 4, W * 4,
                  INFO(T_ARGB8888, 0) | 1u << 26);
        run_job(qts, &d);
        qtest_memread(qts, SRC, got, sizeof(got));
        g_assert_cmpmem(got, sizeof(got), want, sizeof(want));
        ipu_ack(qts);
    }
    qtest_quit(qts);
}

static uint32_t rnd(uint32_t *x)
{
    *x = *x * 1103515245 + 12345;
    return *x >> 12;
}

/*
 * What a guest may write by mistake: sizes, types, strides and addresses
 * of all kinds, with and without the scaler, the blend, the mirror and the
 * clip box. QEMU has to live, and the block to do a good job after it.
 */
static void test_hostile(void)
{
    QTestState *qts = ipu_init();
    static const uint16_t dims[] = {
        0, 1, 2, 3, 7, 8, 15, 64, 127, 4096, 4097, 0x7fff, 0xffff,
    };
    static const uint32_t addrs[] = {
        SRC, SRC + 1, DST, 0, 0x0ffffff0, 0x1ffffffc, 0x7fffffff, 0xfffffff0,
        IPU, IPU + 0x1000,
    };
    static const uint32_t strides[] = {
        0, 1, 64, 0x7fff, 0x8000, 0xffff, 0xffc0ffc0, 0x00400040, 0x80008000,
    };
    uint32_t x = 1;
    uint8_t px[64];
    Desc d;

#define RND(n)  (rnd(&x) % (n))
#define PICK(a) (a)[RND(ARRAY_SIZE(a))]
    for (int i = 0; i < 600; i++) {
        uint32_t p[3][7], sc[6], clip[3], csc[6], osd;

        for (int k = 0; k < 3; k++) {
            /* few that are large both ways: each takes the host a while */
            uint32_t w = PICK(dims), h = PICK(dims);

            if (w * h > 1000000 && w <= 4096 && h <= 4096) {
                h = 5;
            }
            p[k][0] = w << 16 | h;
            p[k][1] = PICK(addrs);
            p[k][2] = PICK(addrs);
            p[k][3] = PICK(strides);
            p[k][4] = 1u << 31 | RND(16) << 20 | RND(16) << 16 | RND(65536) |
                      RND(2) << 28 | (RND(8) == 0) << 25;
            p[k][5] = RND(1024);
            p[k][6] = rnd(&x);
        }
        if (i & 1) {
            /* more of these get past the checks */
            p[2][0] = p[1][0];
            p[0][0] = p[1][0];
        }
        sc[0] = RND(4) * 0x11;
        sc[1] = PICK(strides);
        sc[2] = RND(1u << 18);
        sc[3] = sc[4] = sc[5] = 0;
        clip[0] = PICK(dims) << 16 | PICK(dims);
        clip[1] = PICK(dims) << 16 | PICK(dims);
        clip[2] = RND(4) << 30 | RND(2);
        for (int k = 0; k < 6; k++) {
            csc[k] = rnd(&x) << 12 | RND(4096);
        }
        osd = RND(2) << 31 | RND(4096);
        desc_begin(&d, RND(64));
        d.words[2] = PICK(addrs);
        d.words[3] = PICK(addrs);
        desc_regs(&d, 0x1040, 7, p[0]);
        desc_regs(&d, REG_FG, 7, p[1]);
        desc_regs(&d, REG_OT, 5, p[2]);
        desc_regs(&d, 0x10c0, 3, clip);
        desc_regs(&d, 0x10d0, 6, csc);
        desc_regs(&d, 0x1108, 1, &osd);
        desc_regs(&d, 0x1110, 6, sc);
        desc_kick(&d);
        desc_put(&d, qts, DESC);
        ipu_go(qts, DESC);
        qtest_clock_step(qts, 100000000);
        g_assert_cmphex(qtest_readl(qts, IPU + STATUS), ==, 3);
        qtest_writel(qts, IPU + STATUS_CLR, 3);
        qtest_writel(qts, IPU + IIP_CLR, 0xf);
    }
#undef PICK
#undef RND
    qtest_writel(qts, IPU + 0x1020, 1);
    memset(px, 0x3c, sizeof(px));
    qtest_memwrite(qts, SRC, px, sizeof(px));
    job_fg_ot(&d, 2, 8, 2, SRC, 32, INFO(T_ARGB8888, 0), DST, 32,
              INFO(T_ARGB8888, 0));
    run_job(qts, &d);
    g_assert_cmphex(qtest_readl(qts, DST), ==, 0x3c3c3c3c);
    qtest_quit(qts);
}

/* The program runs at 0x80010000 with the IPU's gate open and a host clock */
static QTestState *guest_init(const uint32_t *code, unsigned n,
                              unsigned host_delay_ms, char **path)
{
    g_autofree uint8_t *img = g_malloc0(64 + 4 * n);
    int fd = g_file_open_tmp("ingenic-a1-ipu-XXXXXX", path, NULL);
    QTestState *qts;

    stl_be_p(img, 0x27051956);
    stl_be_p(img + 12, 4 * n);
    stl_be_p(img + 16, 0x80010000);
    stl_be_p(img + 20, 0x80010000);
    img[28] = 5;                        /* Linux */
    img[29] = 5;                        /* MIPS */
    img[30] = 2;                        /* kernel */
    for (unsigned i = 0; i < n; i++) {
        stl_le_p(img + 64 + 4 * i, code[i]);
    }
    g_assert(write(fd, img, 64 + 4 * n) == 64 + 4 * n);
    close(fd);
    qts = qtest_initf("-machine ingenic-a1 -accel tcg -kernel %s "
                      "-global ingenic-a1-ipu.x-host-delay-ms=%u",
                      *path, host_delay_ms);
    qtest_writel(qts, CPM_CLKGR0, qtest_readl(qts, CPM_CLKGR0) & ~GATE_IPU);
    return qts;
}

/*
 * With the guest's clock the host's (TCG), a host that takes 300 ms over a
 * job of 55 us, in the guest's write of GO: the write takes the guest no
 * time to speak of, and the job is done in its own. The guest times both by
 * the 24 MHz OST.
 */
static void test_slow_host(void)
{
    static const uint32_t code[] = {
        0x3c10a040,     /* 00: lui s0, 0xa040 */
        0x8e080000,     /* 04: lw t0, 0(s0) */
        0x1100fffe,     /* 08: beqz t0, 04 */
        0x00000000,     /* 0c: nop */
        0x3c11b308,     /* 10: lui s1, 0xb308 */
        0x3c12b200,     /* 14: lui s2, 0xb200 */
        0x240b0001,     /* 18: li t3, 1 */
        0x8e480010,     /* 1c: lw t0, 16(s2) */
        0xae2b0010,     /* 20: sw t3, 16(s1) */
        0x8e490010,     /* 24: lw t1, 16(s2) */
        0x8e2a0020,     /* 28: lw t2, 32(s1) */
        0x1140fffe,     /* 2c: beqz t2, 28 */
        0x00000000,     /* 30: nop */
        0x8e4a0010,     /* 34: lw t2, 16(s2) */
        0x01284823,     /* 38: subu t1, t1, t0 */
        0x01485023,     /* 3c: subu t2, t2, t0 */
        0xae090004,     /* 40: sw t1, 4(s0) */
        0xae0a0008,     /* 44: sw t2, 8(s0) */
        0x1000ffff,     /* 48: b 48 */
        0x00000000,     /* 4c: nop */
    };
    g_autofree char *path = NULL;
    const uint32_t mb = 0x00400000;
    uint32_t go, done = 0;
    QTestState *qts;
    Desc d;

    qts = guest_init(code, ARRAY_SIZE(code), 300, &path);
    job_fg_ot(&d, 2, 256, 128, SRC, 1024, INFO(T_ARGB8888, 0),
              DST, 1024, INFO(T_ARGB8888, 0));
    desc_put(&d, qts, DESC);
    qtest_writel(qts, IPU + CHAIN, DESC);
    qtest_writel(qts, mb, 1);
    for (int i = 0; i < 5000 && !done; i++) {
        g_usleep(1000);
        done = qtest_readl(qts, mb + 8);
    }
    go = qtest_readl(qts, mb + 4);
    g_test_message("GO %u us, done after %u us", go / 24, done / 24);
    g_assert_cmpuint(done / 24, >=, 54);
    g_assert_cmpuint(go / 24, <, 100000);
    g_assert_cmpuint(done / 24, <, 150000);
    qtest_quit(qts);
    unlink(path);
}

#ifdef CONFIG_LINUX
#define BUSY_THREADS    8

static void *busy_main(void *opaque)
{
    bool *stop = opaque;

    while (!qatomic_read(stop)) {
    }
    return NULL;
}

/*
 * One host CPU for QEMU's threads and eight busy ones: a job of 55 us takes
 * the guest 4 to 8 ms, on average over 50 of them, and 56 to 83 with the
 * done on the main loop's timer and the cores' waits for the CPU counted.
 */
static uint32_t busy_host_us(void)
{
    static const uint32_t code[] = {
        0x3c10a040,     /* 00: lui s0, 0xa040 */
        0x8e080000,     /* 04: lw t0, 0(s0) */
        0x1100fffe,     /* 08: beqz t0, 04 */
        0x00000000,     /* 0c: nop */
        0x3c11b308,     /* 10: lui s1, 0xb308 */
        0x3c12b200,     /* 14: lui s2, 0xb200 */
        0x240b0001,     /* 18: li t3, 1 */
        0x24130032,     /* 1c: li s3, 50 */
        0x0000a025,     /* 20: or s4, zero, zero */
        0x8e480010,     /* 24: lw t0, 16(s2) */
        0xae2b0010,     /* 28: sw t3, 16(s1) */
        0x8e2a0020,     /* 2c: lw t2, 32(s1) */
        0x1140fffe,     /* 30: beqz t2, 2c */
        0x00000000,     /* 34: nop */
        0x8e490010,     /* 38: lw t1, 16(s2) */
        0xae2a0024,     /* 3c: sw t2, 36(s1) */
        0x01284823,     /* 40: subu t1, t1, t0 */
        0x0289a021,     /* 44: addu s4, s4, t1 */
        0x2673ffff,     /* 48: addiu s3, s3, -1 */
        0x1660fff5,     /* 4c: bnez s3, 24 */
        0x00000000,     /* 50: nop */
        0xae140008,     /* 54: sw s4, 8(s0) */
        0x1000ffff,     /* 58: b 58 */
        0x00000000,     /* 5c: nop */
    };
    g_autofree char *path = NULL;
    pthread_t busy[BUSY_THREADS];
    const uint32_t mb = 0x00400000;
    cpu_set_t all, one;
    bool stop = false;
    uint32_t done = 0;
    QTestState *qts;
    int cpu = CPU_SETSIZE - 1;
    Desc d;

    g_assert(!sched_getaffinity(0, sizeof(all), &all));
    /* the last one: ingenic-a1-vc8000d-test, run beside this, has the first */
    while (!CPU_ISSET(cpu, &all)) {
        cpu--;
    }
    CPU_ZERO(&one);
    CPU_SET(cpu, &one);
    g_assert(!sched_setaffinity(0, sizeof(one), &one));
    qts = guest_init(code, ARRAY_SIZE(code), 0, &path);
    job_fg_ot(&d, 2, 256, 128, SRC, 1024, INFO(T_ARGB8888, 0),
              DST, 1024, INFO(T_ARGB8888, 0));
    desc_put(&d, qts, DESC);
    qtest_writel(qts, IPU + CHAIN, DESC);
    for (int i = 0; i < BUSY_THREADS; i++) {
        g_assert(!pthread_create(&busy[i], NULL, busy_main, &stop));
    }
    g_assert(!sched_setaffinity(0, sizeof(all), &all));
    qtest_writel(qts, mb, 1);
    for (int i = 0; i < 6000 && !done; i++) {
        g_usleep(10 * 1000);
        done = qtest_readl(qts, mb + 8);
    }
    qatomic_set(&stop, true);
    for (int i = 0; i < BUSY_THREADS; i++) {
        pthread_join(busy[i], NULL);
    }
    g_test_message("a job: %u us", done / 24 / 50);
    g_assert_cmpuint(done / 24 / 50, >=, 54);
    qtest_quit(qts);
    unlink(path);
    return done / 24 / 50;
}

/* The best of three: other tests may have that CPU as well */
static void test_busy_host(void)
{
    uint32_t us = UINT32_MAX;

    for (int i = 0; i < 3 && us >= 20000; i++) {
        us = MIN(us, busy_host_us());
    }
    g_assert_cmpuint(us, <, 20000);
}
#endif

/* A job the model does not run (a mismatch of sizes) raises an error bit */
static void test_bad_job(void)
{
    QTestState *qts = ipu_init();
    Desc d;
    uint32_t fg[7] = { 8 << 16 | 8, SRC, 0, 64, INFO(T_ARGB8888, 0),
                       PIXEL_ALPHA, 0 };
    uint32_t ot[5] = { 4 << 16 | 4, DST, 0, 64, INFO(T_ARGB1555, 0) };

    desc_begin(&d, 2);
    desc_regs(&d, REG_FG, 7, fg);
    desc_regs(&d, REG_OT, 5, ot);
    desc_kick(&d);
    desc_put(&d, qts, DESC);
    ipu_go(qts, DESC);
    ipu_wait_done(qts);
    g_assert_cmphex(qtest_readl(qts, IPU + IIP_RAW), ==, 5);
    qtest_writel(qts, IPU + IIP_CLR, 5);
    g_assert_cmphex(qtest_readl(qts, IPU + IIP_RAW), ==, 0);
    qtest_quit(qts);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);

    qtest_add_func("ingenic/a1-ipu/gate", test_gate);
    qtest_add_func("ingenic/a1-ipu/reset", test_reset);
    qtest_add_func("ingenic/a1-ipu/cpm", test_cpm);
    qtest_add_func("ingenic/a1-ipu/keep", test_keep);
    qtest_add_func("ingenic/a1-ipu/resets", test_resets);
    qtest_add_func("ingenic/a1-ipu/copy-argb", test_copy_argb);
    qtest_add_func("ingenic/a1-ipu/copy-flip", test_copy_flip);
    qtest_add_func("ingenic/a1-ipu/copy-nv12", test_copy_nv12);
    qtest_add_func("ingenic/a1-ipu/fill", test_fill);
    qtest_add_func("ingenic/a1-ipu/mirror", test_mirror);
    qtest_add_func("ingenic/a1-ipu/chain-pieces", test_chain_pieces);
    qtest_add_func("ingenic/a1-ipu/chain-stop", test_chain_stop);
    qtest_add_func("ingenic/a1-ipu/chain-reset", test_chain_reset);
    qtest_add_func("ingenic/a1-ipu/mirror-narrow", test_mirror_narrow);
    qtest_add_func("ingenic/a1-ipu/clip-inside", test_clip_inside);
    qtest_add_func("ingenic/a1-ipu/clip-outside", test_clip_outside);
    qtest_add_func("ingenic/a1-ipu/resize-every-second",
                   test_resize_every_second);
    qtest_add_func("ingenic/a1-ipu/resize-half", test_resize_half);
    qtest_add_func("ingenic/a1-ipu/resize-up", test_resize_up);
    qtest_add_func("ingenic/a1-ipu/resize-odd", test_resize_odd);
    qtest_add_func("ingenic/a1-ipu/resize-unlike", test_resize_unlike);
    qtest_add_func("ingenic/a1-ipu/resize-a1n", test_resize_a1n);
    qtest_add_func("ingenic/a1-ipu/silicon", test_silicon);
    qtest_add_func("ingenic/a1-ipu/csc-nv12-rgb", test_csc_nv12_rgb);
    qtest_add_func("ingenic/a1-ipu/csc-rgb-nv12", test_csc_rgb_nv12);
    qtest_add_func("ingenic/a1-ipu/blend-over", test_blend_over);
    qtest_add_func("ingenic/a1-ipu/blend-add", test_blend_add);
    qtest_add_func("ingenic/a1-ipu/blend-silicon", test_blend_silicon);
    qtest_add_func("ingenic/a1-ipu/regs-cleared", test_regs_cleared);
    qtest_add_func("ingenic/a1-ipu/chain", test_chain);
    qtest_add_func("ingenic/a1-ipu/done-bits", test_done_bits);
    qtest_add_func("ingenic/a1-ipu/job-time", test_job_time);
    qtest_add_func("ingenic/a1-ipu/stale-job", test_stale_job);
    qtest_add_func("ingenic/a1-ipu/fmt24", test_fmt24);
    qtest_add_func("ingenic/a1-ipu/order", test_order);
    qtest_add_func("ingenic/a1-ipu/nv12-fmt24", test_nv12_fmt24);
    qtest_add_func("ingenic/a1-ipu/endless", test_endless);
    qtest_add_func("ingenic/a1-ipu/long-chain", test_long_chain);
    qtest_add_func("ingenic/a1-ipu/alpha", test_alpha);
    qtest_add_func("ingenic/a1-ipu/overlap", test_overlap);
    qtest_add_func("ingenic/a1-ipu/hostile", test_hostile);
    qtest_add_func("ingenic/a1-ipu/slow-host", test_slow_host);
#ifdef CONFIG_LINUX
    qtest_add_func("ingenic/a1-ipu/busy-host", test_busy_host);
#endif
    qtest_add_func("ingenic/a1-ipu/bad-job", test_bad_job);
    return g_test_run();
}
