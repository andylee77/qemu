/*
 * QTest testcase for the Ingenic TCU's channels and flag mask
 *
 * TMR out of reset as each part reads it, and the channels each part has: a
 * T31X takes writes to channel 3's registers and reads 0 from channel 4's
 * and 7's after writing them, and TMSR and TMCR move only the bits it has.
 * Where TMR has bit 24, HFLAGW, a watchdog ping (TCSR bit 10, the counter
 * clear) sets TFR's bit 24, as a T41NQ's does. The OST counts while TER's
 * bit 15 is set, TSR's clear and OSTCSR picks a clock, and holds
 * otherwise; TFR's bit 15 sets where its count meets OSTDR, as at U-Boot's
 * start of it from 0 with OSTDR 0. The T32's,
 * T41's and A1's channels read TDFR 0 out of reset, as at their bootroms.
 *
 * A channel's PWM output as a T31X's pad shows it at U-Boot: TDFR + 1
 * ticks a period, INITL from 0 to TDHR and the other level above, set by
 * the matches (the half one as the count leaves TDHR) and moved by nothing
 * else; INITL with PWM_EN clear. TECR without SD runs on to the full match
 * and halts at 0, with SD it freezes, as TSSR does. TER and TSR drop
 * writes.
 *
 * The watchdog resets the chip as TCNT counts up to TDR (the T21 manual):
 * on a T21N, T23N, T30X, T31X and T40N at U-Boot a TDR written below the
 * count waits for the 16-bit counter to wrap; a T32LQ, T33L and T41NQ reset
 * at their next count, which on a T33L a clear written straight after
 * prevents and on a T32LQ does not. TSSR's WDTS stops the count (not a
 * T32LQ's), TSCR's starts it again, and a TCSR that picks no clock leaves
 * it standing.
 * RTC_EN counts EXCLK/512 (a T31X, T33L, T40N and T41NQ against wall
 * time). The T32's and T33's TCNT takes no write, and their TCSR has no
 * EXTAL input. A T32LQ has channels 0 to 3 only, as the T31X does.
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/host-utils.h"
#include "libqtest.h"
#include "qobject/qdict.h"

#define TCU             0x10002000
#define CPM_RSR         0x10000008
#define TCU_TER         0x10
#define TCU_TESR        0x14
#define TCU_TECR        0x18
#define TCU_TFR         0x20
#define TCU_OST_CNTL    0xe4
#define TCU_OST_CSR     0xec
#define TCU_TFSR        0x24
#define TCU_TFCR        0x28
#define TCU_TMR         0x30
#define TCU_TMSR        0x34
#define TCU_TMCR        0x38
#define TCU_TSR         0x1c
#define TCU_TSSR        0x2c
#define TCU_TSCR        0x3c
#define TCU_TDFR(n)     (0x40 + (n) * 0x10)
#define TCU_TDHR(n)     (0x44 + (n) * 0x10)
#define TCU_TCNT(n)     (0x48 + (n) * 0x10)
#define TCU_TCSR(n)     (0x4c + (n) * 0x10)

#define TICK            21845334        /* RTC (EXCLK/512) over 1024, up */
/* n of those ticks, to the ns */
#define TICKS_NS(n)     ((n) * 1024ull * 1000000000 / 46875)
#define CSR_SLOW        (1u << 1 | 5u << 3)
/* EXT at /1024 with the enables a T32LQ's, T41NQ's and A1's counts on */
#define CSR_GATED       (1u << 16 | 1u << 2 | 5u << 3)
/* EXT (EXTAL, 24 MHz) over 1024, as the T41 has no RTC_EN; to the ns, up */
#define CSR_EXT         (1u << 2 | 5u << 3)
#define TICK_EXT        42667
#define CSR_PWM_EN      (1u << 7)
#define CSR_INITL       (1u << 8)
#define CSR_SD          (1u << 9)

typedef struct {
    const char *part;
    const char *machine;
    const char *soc;            /* the device with the soc-variant property */
    uint32_t tmr;
    unsigned channels;          /* 0: as many as tmr has */
    bool set_only;              /* TFR and TMR take no direct write */
} TcuCase;

static const TcuCase cases[] = {
    { "t10l", "ingenic-t10", "ingenic-t31", 0x000f800f },
    { "t20x", "ingenic-t20", "ingenic-t31", 0x000f800f },
    { "t21n", "ingenic-t21", "ingenic-t31", 0x00ff80ff },
    { "t23n", "ingenic-t23", "ingenic-t31", 0x000f800f },
    { "t30x", "ingenic-t30", "ingenic-t31", 0x00ff80ff },
    { "t31x", "ingenic-t31", "ingenic-t31", 0x000f800f },
    /* a T32LQ's TMR has the bits of eight channels, four of them there */
    { "t32lq", "ingenic-t32", "ingenic-t31", 0x01ff80ff, 4, true },
    { "t32nq", "ingenic-t32", "ingenic-t31", 0x01ff80ff, 4, true },
    /* the Pro is not measured: it keeps the model's eight */
    { "t32prozl", "ingenic-t32", "ingenic-t31", 0x01ff80ff },
    { "t40n", "ingenic-t40", "ingenic-t40", 0x00ff80ff },
    { "t41lq", "ingenic-t41", "ingenic-t40", 0x01ff80ff },
    { "a1n", "ingenic-a1", "ingenic-a1", 0x01ff80ff },
};

static void test_case(const void *data)
{
    const TcuCase *c = data;
    QTestState *qts = qtest_initf("-machine %s -global %s.soc-variant=%s",
                                  c->machine, c->soc, c->part);
    unsigned channels = c->channels ? c->channels : ctz32(~c->tmr);

    g_assert_cmphex(qtest_readl(qts, TCU + TCU_TMR), ==, c->tmr);
    qtest_writel(qts, TCU + TCU_TMCR, 0xffffffff);
    g_assert_cmphex(qtest_readl(qts, TCU + TCU_TMR), ==, 0);
    qtest_writel(qts, TCU + TCU_TMSR, 0xffffffff);
    g_assert_cmphex(qtest_readl(qts, TCU + TCU_TMR), ==, c->tmr);

    /* TDFR out of reset: 0 on the T32, T41 and A1, which have bit 24 */
    g_assert_cmphex(qtest_readl(qts, TCU + TCU_TDFR(0)), ==,
                    c->tmr & 1u << 24 ? 0 : 0xffff);
    for (unsigned n = 0; n < 8; n++) {
        uint32_t want = n < channels ? 0x1234 + n : 0;

        qtest_writel(qts, TCU + TCU_TDFR(n), 0x1234 + n);
        qtest_writel(qts, TCU + TCU_TDHR(n), 0x1234 + n);
        g_assert_cmphex(qtest_readl(qts, TCU + TCU_TDFR(n)), ==, want);
        g_assert_cmphex(qtest_readl(qts, TCU + TCU_TDHR(n)), ==, want);
    }
    qtest_writel(qts, TCU + TCU_TESR, 0xff);
    g_assert_cmphex(qtest_readl(qts, TCU + TCU_TER), ==, (1u << channels) - 1);
    qtest_writel(qts, TCU + TCU_TECR, 0xff);
    g_assert_cmphex(qtest_readl(qts, TCU + TCU_TER), ==, 0);
    /* a channel the part lacks cannot be stopped either */
    qtest_writel(qts, TCU + TCU_TSSR, 0xff);
    g_assert_cmphex(qtest_readl(qts, TCU + TCU_TSR) & 0xff, ==,
                    (1u << channels) - 1);
    qtest_writel(qts, TCU + TCU_TSCR, 0xff);
    g_assert_cmphex(qtest_readl(qts, TCU + TCU_TSR) & 0xff, ==, 0);

    if (c->set_only) {
        /* read at a U-Boot prompt: only TMSR moves TMR, only TFSR sets TFR */
        qtest_writel(qts, TCU + TCU_TMR, 0);
        g_assert_cmphex(qtest_readl(qts, TCU + TCU_TMR), ==, c->tmr);
        qtest_writel(qts, TCU + TCU_TMCR, 0xffffffff);
        qtest_writel(qts, TCU + TCU_TMR, 0xffffffff);
        g_assert_cmphex(qtest_readl(qts, TCU + TCU_TMR), ==, 0);
        qtest_writel(qts, TCU + TCU_TMSR, 0xffffffff);
        qtest_writel(qts, TCU + TCU_TFSR, 0xffffffff);
        g_assert_cmphex(qtest_readl(qts, TCU + TCU_TFR), ==,
                        c->tmr & ~(1u << 24));
        qtest_writel(qts, TCU + TCU_TFR, 0);
        g_assert_cmphex(qtest_readl(qts, TCU + TCU_TFR), ==,
                        c->tmr & ~(1u << 24));
    }
    qtest_writel(qts, TCU + TCU_TFCR, 0xffffffff);
    qtest_writel(qts, TCU + TCU_TSCR, 1u << 16);
    qtest_writel(qts, TCU + 0x0c, 0x1a | 1 << 10);     /* WDT TCSR */
    g_assert_cmphex(qtest_readl(qts, TCU + TCU_TFR), ==, c->tmr & 1u << 24);
    qtest_quit(qts);
}

/*
 * A channel on EXT at /1 counts: the 8-channel T21 and T30 kernels put the
 * clocksource on channels 6 and 7 that way (TCSR 0x0004, TDFR 0xffff), with
 * channel 1 on EXT/64 beside it
 */
static void test_undivided(void)
{
    static const char *const machines[] = { "ingenic-t21", "ingenic-t30" };

    for (int i = 0; i < ARRAY_SIZE(machines); i++) {
        QTestState *qts = qtest_initf("-machine %s", machines[i]);

        qtest_writel(qts, TCU + TCU_TSSR, 0x3f);
        for (unsigned n = 6; n < 8; n++) {
            qtest_writel(qts, TCU + TCU_TCSR(n), 0x0004);
            qtest_writel(qts, TCU + TCU_TDFR(n), 0xffff);
            qtest_writel(qts, TCU + TCU_TCNT(n), 0);
        }
        qtest_writel(qts, TCU + TCU_TCSR(1), 0x001c);
        qtest_writel(qts, TCU + TCU_TDFR(1), 0xffff);
        qtest_writel(qts, TCU + TCU_TCNT(1), 0);
        qtest_writel(qts, TCU + TCU_TSCR, 0xc2);
        qtest_writel(qts, TCU + TCU_TESR, 0xc2);
        g_assert_cmphex(qtest_readl(qts, TCU + TCU_TSR) & 0xff, ==, 0x3d);
        qtest_clock_step(qts, 100000);
        g_assert_cmpuint(qtest_readl(qts, TCU + TCU_TCNT(6)), ==, 2400);
        g_assert_cmpuint(qtest_readl(qts, TCU + TCU_TCNT(7)), ==, 2400);
        g_assert_cmpuint(qtest_readl(qts, TCU + TCU_TCNT(1)), ==, 37);
        qtest_quit(qts);
    }
}

static void test_ost(void)
{
    QTestState *qts = qtest_init("-machine ingenic-t31");
    uint32_t a, b;

    qtest_clock_step(qts, 1000000);
    a = qtest_readl(qts, TCU + TCU_OST_CNTL);
    qtest_clock_step(qts, 1000000);
    g_assert_cmphex(qtest_readl(qts, TCU + TCU_OST_CNTL), ==, a);

    qtest_writel(qts, TCU + TCU_OST_CSR, 0x800c);       /* as U-Boot sets it */
    qtest_clock_step(qts, 1000000);
    g_assert_cmphex(qtest_readl(qts, TCU + TCU_OST_CNTL), ==, a);
    qtest_writel(qts, TCU + TCU_TESR, 1u << 15);
    g_assert_cmphex(qtest_readl(qts, TCU + TCU_TER) & 1u << 15, ==, 1u << 15);
    qtest_clock_step(qts, 1000000);                     /* 1 ms: 6000 ticks */
    b = qtest_readl(qts, TCU + TCU_OST_CNTL);
    g_assert_cmpuint(b - a, ==, 6000);

    qtest_writel(qts, TCU + TCU_TECR, 1u << 15);
    qtest_clock_step(qts, 1000000);
    g_assert_cmphex(qtest_readl(qts, TCU + TCU_OST_CNTL), ==, b);

    /* U-Boot's start: count and OSTDR 0, then enable; the flag sets */
    qtest_writel(qts, TCU + TCU_TFCR, 1u << 15);
    qtest_writel(qts, TCU + TCU_OST_CNTL, 0);
    qtest_writel(qts, TCU + TCU_TESR, 1u << 15);
    g_assert_cmphex(qtest_readl(qts, TCU + TCU_TFR) & 1u << 15, ==, 1u << 15);
    /* cleared, it stays so until the count meets OSTDR again */
    qtest_writel(qts, TCU + TCU_TFCR, 1u << 15);
    qtest_clock_step(qts, 1000000);
    g_assert_cmphex(qtest_readl(qts, TCU + TCU_TFR) & 1u << 15, ==, 0);
    qtest_writel(qts, TCU + 0xe0, 9000);                /* OSTDR, 1.5 ms */
    qtest_clock_step(qts, 1000000);
    g_assert_cmphex(qtest_readl(qts, TCU + TCU_TFR) & 1u << 15, ==, 1u << 15);
    /* a stopped OST holds */
    qtest_writel(qts, TCU + 0x2c, 1u << 15);           /* TSSR */
    a = qtest_readl(qts, TCU + TCU_OST_CNTL);
    qtest_clock_step(qts, 1000000);
    g_assert_cmphex(qtest_readl(qts, TCU + TCU_OST_CNTL), ==, a);
    qtest_quit(qts);
}

static uint64_t qom_uint(QTestState *qts, const char *path, const char *prop)
{
    QDict *r = qtest_qmp(qts, "{ 'execute': 'qom-get', 'arguments': "
                         "{ 'path': %s, 'property': %s } }", path, prop);
    uint64_t v;

    g_assert(qdict_haskey(r, "return"));
    v = qdict_get_int(r, "return");
    qobject_unref(r);
    return v;
}

static unsigned level(QTestState *qts)
{
    return qom_uint(qts, "/machine/soc/tcu", "pwm0-level");
}

/* Channel 0 at TDFR 8 and TDHR 3 from 0, half a tick in */
static void run(QTestState *qts, uint32_t csr)
{
    qtest_writel(qts, TCU + TCU_TCSR(0), csr);
    qtest_writel(qts, TCU + TCU_TDFR(0), 8);
    qtest_writel(qts, TCU + TCU_TDHR(0), 3);
    qtest_writel(qts, TCU + TCU_TCNT(0), 0);
    qtest_writel(qts, TCU + TCU_TFCR, 0x10001);
    qtest_writel(qts, TCU + TCU_TCSR(0), csr | CSR_PWM_EN);
    qtest_writel(qts, TCU + TCU_TESR, 1);
    qtest_clock_step(qts, TICK / 2);
}

/*
 * The OST counts the clock OSTCSR picks through its prescaler, as a T20X
 * does at U-Boot: EXT at /1 24.0 MHz, /4 6.0, /16 1.50, /64 0.375, /256
 * 0.0937 and /1024 0.0234; codes 6 and 7 count at /1; RTC is EXTAL/512
 * (46.8 kHz) and PCK the PCLK (100.2 MHz). A change of OSTCSR while it
 * counts keeps the count and goes on at the new rate.
 */
static void test_ost_clocks(void)
{
    static const struct {
        uint32_t csr;
        uint32_t ticks;                         /* in 10 ms */
    } rates[] = {
        { 0x8004, 240000 }, { 0x800c, 60000 }, { 0x8014, 15000 },
        { 0x801c, 3750 }, { 0x8024, 937 }, { 0x802c, 234 },
        { 0x8034, 240000 }, { 0x803c, 240000 },
        { 0x8002, 468 }, { 0x8001, 1000000 },
    };
    QTestState *qts = qtest_init("-machine ingenic-t20");
    uint32_t a, b;

    for (size_t i = 0; i < G_N_ELEMENTS(rates); i++) {
        qtest_writel(qts, TCU + TCU_TECR, 1u << 15);
        qtest_writel(qts, TCU + TCU_OST_CSR, rates[i].csr);
        qtest_writel(qts, TCU + TCU_TESR, 1u << 15);
        a = qtest_readl(qts, TCU + TCU_OST_CNTL);
        qtest_clock_step(qts, 10000000);
        b = qtest_readl(qts, TCU + TCU_OST_CNTL);
        g_assert_cmpuint(b - a, ==, rates[i].ticks);
    }

    /* /1 for 1 ms, then /16 for 1 ms with no stop between */
    qtest_writel(qts, TCU + TCU_TECR, 1u << 15);
    qtest_writel(qts, TCU + TCU_OST_CSR, 0x8004);
    qtest_writel(qts, TCU + TCU_TESR, 1u << 15);
    a = qtest_readl(qts, TCU + TCU_OST_CNTL);
    qtest_clock_step(qts, 1000000);
    qtest_writel(qts, TCU + TCU_OST_CSR, 0x8014);
    qtest_clock_step(qts, 1000000);
    b = qtest_readl(qts, TCU + TCU_OST_CNTL);
    g_assert_cmpuint(b - a, ==, 24000 + 1500);
    qtest_quit(qts);
}

static void test_pwm(void)
{
    QTestState *qts = qtest_init("-machine ingenic-t31");

    for (unsigned initl = 0; initl < 2; initl++) {
        uint32_t csr = CSR_SLOW | (initl ? CSR_INITL : 0);

        qtest_writel(qts, TCU + TCU_TCSR(0), csr);
        g_assert_cmpuint(level(qts), ==, initl);
        run(qts, csr);
        for (unsigned i = 0; i < 18; i++) {
            uint32_t tfr = qtest_readl(qts, TCU + TCU_TFR);

            g_assert_cmpuint(qtest_readl(qts, TCU + TCU_TCNT(0)), ==, i % 9);
            g_assert_cmpuint(level(qts), ==, (i % 9 > 3) ^ initl);
            g_assert_cmphex(tfr & 1u << 16, ==, i >= 4 ? 1u << 16 : 0);
            g_assert_cmphex(tfr & 1, ==, i >= 9);
            qtest_clock_step(qts, TICK);
        }
        g_assert_cmpuint(qom_uint(qts, "/machine/soc/tcu", "pwm0-period-ns"),
                         ==, TICKS_NS(9));
        g_assert_cmpuint(qom_uint(qts, "/machine/soc/tcu", "pwm0-high-ns"),
                         ==, TICKS_NS(initl ? 4 : 5));
        qtest_writel(qts, TCU + TCU_TCSR(0), csr | CSR_SD | CSR_PWM_EN);
        qtest_writel(qts, TCU + TCU_TECR, 1);
    }

    /* stopped at a count above TDHR: TCNT and INITL writes move nothing */
    run(qts, CSR_SLOW | CSR_SD);
    qtest_clock_step(qts, 5 * TICK);
    qtest_writel(qts, TCU + TCU_TECR, 1);
    g_assert_cmpuint(level(qts), ==, 1);
    qtest_writel(qts, TCU + TCU_TCNT(0), 1);
    g_assert_cmpuint(level(qts), ==, 1);
    qtest_writel(qts, TCU + TCU_TCSR(0),
                 CSR_SLOW | CSR_SD | CSR_PWM_EN | CSR_INITL);
    g_assert_cmpuint(level(qts), ==, 1);
    /* PWM_EN clear: INITL */
    qtest_writel(qts, TCU + TCU_TCSR(0), CSR_SLOW | CSR_SD);
    g_assert_cmpuint(level(qts), ==, 0);

    /* TDHR past TDFR: INITL throughout, no half match */
    run(qts, CSR_SLOW);
    qtest_writel(qts, TCU + TCU_TDHR(0), 10);
    qtest_writel(qts, TCU + TCU_TFCR, 0x10001);
    for (unsigned i = 0; i < 12; i++) {
        g_assert_cmpuint(level(qts), ==, 0);
        qtest_clock_step(qts, TICK);
    }
    g_assert_cmphex(qtest_readl(qts, TCU + TCU_TFR) & 0x10001, ==, 1);
    g_assert_cmpuint(qom_uint(qts, "/machine/soc/tcu", "pwm0-period-ns"), ==,
                     0);
    qtest_quit(qts);
}

static void test_stop(void)
{
    QTestState *qts = qtest_init("-machine ingenic-t31");

    /* TECR without SD: on to the full match, then 0 at INITL */
    run(qts, CSR_SLOW);
    qtest_clock_step(qts, 5 * TICK);
    qtest_writel(qts, TCU + TCU_TECR, 1);
    g_assert_cmphex(qtest_readl(qts, TCU + TCU_TER) & 1, ==, 0);
    qtest_clock_step(qts, 3 * TICK);
    g_assert_cmpuint(qtest_readl(qts, TCU + TCU_TCNT(0)), ==, 8);
    g_assert_cmpuint(level(qts), ==, 1);
    qtest_clock_step(qts, TICK);
    g_assert_cmpuint(qtest_readl(qts, TCU + TCU_TCNT(0)), ==, 0);
    g_assert_cmpuint(level(qts), ==, 0);
    qtest_clock_step(qts, 4 * TICK);
    g_assert_cmpuint(qtest_readl(qts, TCU + TCU_TCNT(0)), ==, 0);
    qtest_writel(qts, TCU + TCU_TESR, 1);
    qtest_clock_step(qts, 4 * TICK);
    g_assert_cmpuint(qtest_readl(qts, TCU + TCU_TCNT(0)), ==, 4);
    g_assert_cmpuint(level(qts), ==, 1);

    /* with SD: frozen at once, and TESR carries on */
    run(qts, CSR_SLOW | CSR_SD);
    qtest_clock_step(qts, 5 * TICK);
    qtest_writel(qts, TCU + TCU_TECR, 1);
    qtest_clock_step(qts, 10 * TICK);
    g_assert_cmpuint(qtest_readl(qts, TCU + TCU_TCNT(0)), ==, 5);
    g_assert_cmpuint(level(qts), ==, 1);
    qtest_writel(qts, TCU + TCU_TESR, 1);
    qtest_clock_step(qts, 4 * TICK);
    g_assert_cmpuint(qtest_readl(qts, TCU + TCU_TCNT(0)), ==, 0);
    g_assert_cmpuint(level(qts), ==, 0);

    /* TSSR freezes, TSCR carries on; TER and TSR drop writes */
    qtest_clock_step(qts, 6 * TICK);
    qtest_writel(qts, TCU + TCU_TSSR, 1);
    qtest_clock_step(qts, 10 * TICK);
    g_assert_cmpuint(qtest_readl(qts, TCU + TCU_TCNT(0)), ==, 6);
    g_assert_cmpuint(level(qts), ==, 1);
    qtest_writel(qts, TCU + TCU_TSR, 0);
    qtest_writel(qts, TCU + TCU_TER, 0);
    g_assert_cmphex(qtest_readl(qts, TCU + TCU_TSR) & 1, ==, 1);
    g_assert_cmphex(qtest_readl(qts, TCU + TCU_TER) & 1, ==, 1);
    qtest_writel(qts, TCU + TCU_TSCR, 1);
    qtest_clock_step(qts, 3 * TICK);
    g_assert_cmpuint(qtest_readl(qts, TCU + TCU_TCNT(0)), ==, 0);
    qtest_quit(qts);
}

/* The half match's interrupt, as the count leaves TDHR */
static void test_irq(void)
{
    QTestState *qts = qtest_init("-machine ingenic-t31");

    qtest_irq_intercept_out_named(qts, "/machine/soc/tcu", "sysbus-irq");
    qtest_writel(qts, TCU + TCU_TMCR, 1u << 16);
    run(qts, CSR_SLOW);
    qtest_clock_step(qts, 3 * TICK);
    g_assert_false(qtest_get_irq(qts, 0));
    qtest_clock_step(qts, TICK);
    g_assert_true(qtest_get_irq(qts, 0));
    qtest_writel(qts, TCU + TCU_TFCR, 1u << 16);
    g_assert_false(qtest_get_irq(qts, 0));
    qtest_clock_step(qts, 8 * TICK);
    g_assert_false(qtest_get_irq(qts, 0));
    qtest_clock_step(qts, TICK);
    g_assert_true(qtest_get_irq(qts, 0));
    qtest_quit(qts);
}

/*
 * The INTC line a full match raises: a T31X's pends INTC 25 (IRQ_TCU2) for
 * every channel, the half match too and nothing on 26 or 27, which the
 * T10 to T30 kernels chain their demux from, and the T40's too; the T32,
 * T33 and T41 use 27
 */
static void test_intc_line(void)
{
    static const struct {
        const char *machine;
        unsigned line;
        uint32_t csr;
    } parts[] = {
        { "ingenic-t10", 25, CSR_SLOW }, { "ingenic-t20", 25, CSR_SLOW },
        { "ingenic-t21", 25, CSR_SLOW }, { "ingenic-t23", 25, CSR_SLOW },
        { "ingenic-t30", 25, CSR_SLOW }, { "ingenic-t31", 25, CSR_SLOW },
        { "ingenic-t32", 27, CSR_GATED }, { "ingenic-t33", 27, CSR_SLOW },
        { "ingenic-t40", 25, CSR_SLOW }, { "ingenic-t41", 27, CSR_GATED },
    };

    for (int i = 0; i < ARRAY_SIZE(parts); i++) {
        for (unsigned half = 0; half < 2; half++) {
            QTestState *qts = qtest_initf("-machine %s", parts[i].machine);

            qtest_writel(qts, TCU + TCU_TMCR, 1u << (half ? 16 : 0));
            run(qts, parts[i].csr);
            qtest_clock_step(qts, 12 * TICK);
            g_assert_cmphex(qtest_readl(qts, 0x10001000), ==,
                            1u << parts[i].line);
            qtest_quit(qts);
        }
    }
}

/*
 * A channel's prescaler, as a T31X's and a T41NQ's channels count EXTAL
 * against the kernel's clocksource: /1, /4, /16, /64, /256 and /1024 for
 * codes 0 to 5, /2 for 6 and 7. Bit 16 is what a T41 needs to count.
 */
static void test_prescale(void)
{
    static const uint32_t counts[8] = {     /* in 1 ms */
        24000, 6000, 1500, 375, 93, 23, 12000, 12000,
    };
    static const char *const machines[] = { "ingenic-t31", "ingenic-t41" };

    for (int i = 0; i < ARRAY_SIZE(machines); i++) {
        QTestState *qts = qtest_initf("-machine %s", machines[i]);

        for (unsigned code = 0; code < 8; code++) {
            qtest_writel(qts, TCU + TCU_TECR, 1);
            qtest_writel(qts, TCU + TCU_TSCR, 1);
            qtest_writel(qts, TCU + TCU_TCSR(0),
                         1u << 16 | code << 3 | 1u << 2);
            qtest_writel(qts, TCU + TCU_TDFR(0), 0xffff);
            qtest_writel(qts, TCU + TCU_TCNT(0), 0);
            qtest_writel(qts, TCU + TCU_TESR, 1);
            qtest_clock_step(qts, 1000000);
            g_assert_cmpuint(qtest_readl(qts, TCU + TCU_TCNT(0)), ==,
                             counts[code]);
        }
        qtest_quit(qts);
    }
}

/* Channel 0 on EXT/1024, TDFR 8 and TDHR 3, from @cnt, half a tick in */
static void run_from(QTestState *qts, uint32_t csr, uint32_t cnt)
{
    qtest_writel(qts, TCU + TCU_TECR, 1);
    qtest_writel(qts, TCU + TCU_TSCR, 1);
    qtest_writel(qts, TCU + TCU_TCSR(0), csr);
    qtest_writel(qts, TCU + TCU_TDFR(0), 8);
    qtest_writel(qts, TCU + TCU_TDHR(0), 3);
    qtest_writel(qts, TCU + TCU_TCNT(0), cnt);
    qtest_writel(qts, TCU + TCU_TFCR, 0x10001);
    qtest_writel(qts, TCU + TCU_TESR, 1);
    qtest_clock_step(qts, TICK_EXT / 2);
}

static void tick_until(QTestState *qts, uint32_t cnt, uint32_t flags)
{
    qtest_clock_step(qts, TICK_EXT);
    g_assert_cmphex(qtest_readl(qts, TCU + TCU_TCNT(0)), ==, cnt);
    g_assert_cmphex(qtest_readl(qts, TCU + TCU_TFR) & 0x10001, ==, flags);
}

/*
 * A count above TDFR runs on to 0xffff and rolls to 0 with no match, then
 * wraps at TDFR, as on a T31X and a T41NQ
 */
static void test_above(void)
{
    static const char *const machines[] = { "ingenic-t31", "ingenic-t41" };

    for (int i = 0; i < ARRAY_SIZE(machines); i++) {
        QTestState *qts = qtest_initf("-machine %s", machines[i]);

        run_from(qts, CSR_GATED, 0xfffd);
        g_assert_cmphex(qtest_readl(qts, TCU + TCU_TCNT(0)), ==, 0xfffd);
        tick_until(qts, 0xfffe, 0);
        tick_until(qts, 0xffff, 0);
        tick_until(qts, 0, 0);
        for (unsigned n = 1; n <= 8; n++) {
            tick_until(qts, n, n > 3 ? 0x10000 : 0);
        }
        tick_until(qts, 0, 0x10001);
        qtest_quit(qts);
    }
}

/*
 * A T41NQ's TCSR bit 23: the count passes TDFR, its full match as it
 * leaves it, and stands at 0xffff, a match each tick with TDFR 0xffff; a
 * TCNT write lands, and with the bit cleared the count rolls on to 0 and
 * wraps at TDFR again. A T31X's bit reads 0 and does nothing. A T32LQ's
 * reads back, but nothing shows it holds there, so its count wraps.
 */
static void test_hold(void)
{
    const uint32_t csr = CSR_GATED;
    QTestState *qts = qtest_init("-machine ingenic-t41");

    run_from(qts, csr, 0);
    tick_until(qts, 1, 0);
    qtest_writel(qts, TCU + TCU_TCSR(0), csr | 1u << 23);
    g_assert_cmphex(qtest_readl(qts, TCU + TCU_TCSR(0)) & 1u << 23, ==,
                    1u << 23);
    for (unsigned n = 2; n <= 8; n++) {
        tick_until(qts, n, n > 3 ? 0x10000 : 0);
    }
    tick_until(qts, 9, 0x10001);
    tick_until(qts, 10, 0x10001);

    /* a TCNT write lands; at 0xffff it stands, with no match */
    qtest_writel(qts, TCU + TCU_TCNT(0), 0xfffe);
    qtest_writel(qts, TCU + TCU_TFCR, 0x10001);
    g_assert_cmphex(qtest_readl(qts, TCU + TCU_TCNT(0)), ==, 0xfffe);
    tick_until(qts, 0xffff, 0);
    tick_until(qts, 0xffff, 0);
    tick_until(qts, 0xffff, 0);

    /* standing at TDFR 0xffff, the full match comes back each tick */
    qtest_writel(qts, TCU + TCU_TDFR(0), 0xffff);
    tick_until(qts, 0xffff, 1);
    qtest_writel(qts, TCU + TCU_TFCR, 1);
    tick_until(qts, 0xffff, 1);

    /* cleared: on to 0, then wrapping at TDFR */
    qtest_writel(qts, TCU + TCU_TDFR(0), 8);
    qtest_writel(qts, TCU + TCU_TCSR(0), csr);
    qtest_writel(qts, TCU + TCU_TFCR, 0x10001);
    g_assert_cmphex(qtest_readl(qts, TCU + TCU_TCSR(0)) & 1u << 23, ==, 0);
    tick_until(qts, 0, 0);
    for (unsigned n = 1; n <= 8; n++) {
        tick_until(qts, n, n > 3 ? 0x10000 : 0);
    }
    tick_until(qts, 0, 0x10001);
    qtest_quit(qts);

    qts = qtest_init("-machine ingenic-t31");
    run_from(qts, CSR_EXT | 1u << 23, 0);
    g_assert_cmphex(qtest_readl(qts, TCU + TCU_TCSR(0)) & 1u << 23, ==, 0);
    for (unsigned n = 1; n <= 8; n++) {
        tick_until(qts, n, n > 3 ? 0x10000 : 0);
    }
    tick_until(qts, 0, 0x10001);
    qtest_quit(qts);

    qts = qtest_init("-machine ingenic-t32");
    run_from(qts, CSR_GATED | 1u << 23, 0);
    g_assert_cmphex(qtest_readl(qts, TCU + TCU_TCSR(0)) & 1u << 23, ==,
                    1u << 23);
    for (unsigned n = 1; n <= 8; n++) {
        tick_until(qts, n, n > 3 ? 0x10000 : 0);
    }
    tick_until(qts, 0, 0x10001);
    qtest_quit(qts);
}

/* A channel at 24 MHz keeps count past the 768 s where ns times Hz wraps */
static void test_long(void)
{
    QTestState *qts = qtest_init("-machine ingenic-t31");

    qtest_writel(qts, TCU + TCU_TCSR(0), 1u << 2);
    qtest_writel(qts, TCU + TCU_TDFR(0), 0xffff);
    qtest_writel(qts, TCU + TCU_TCNT(0), 0);
    qtest_writel(qts, TCU + TCU_TESR, 1);
    qtest_clock_step(qts, 1000000000000ll);         /* 1000 s */
    g_assert_cmpuint(qtest_readl(qts, TCU + TCU_TCNT(0)), ==,
                     24000000000ull % 0x10000);
    qtest_quit(qts);
}

/*
 * A write to a stopped channel (its TSR bit set) is lost, and the same one
 * after TSCR lands: all four registers on a T31X and T40XP, TCNT alone on a
 * T32LQ, T41NQ and A1. The T21 to T30 and T40N parts are unmeasured and
 * keep every write.
 */
static void test_stop_drops(void)
{
    static const struct {
        const char *args;
        unsigned dropped;       /* bit 0 TDFR, 1 TDHR, 2 TCNT, 3 TCSR */
    } parts[] = {
        { "-machine ingenic-t31", 0xf },
        { "-machine ingenic-t40 -global ingenic-t40.soc-variant=t40xp", 0xf },
        { "-machine ingenic-t32", 0x4 },
        { "-machine ingenic-t41", 0x4 },
        { "-machine ingenic-a1", 0x4 },
        { "-machine ingenic-t21", 0 },
        { "-machine ingenic-t40", 0 },
    };

    for (int i = 0; i < ARRAY_SIZE(parts); i++) {
        QTestState *qts = qtest_init(parts[i].args);
        static const uint32_t val[] = { 0x1234, 0x2345, 0x77, 0x4 };

        qtest_writel(qts, TCU + TCU_TSSR, 1 << 3);
        for (unsigned r = 0; r < 4; r++) {
            uint32_t was = qtest_readl(qts, TCU + TCU_TDFR(3) + 4 * r);
            uint32_t want = (parts[i].dropped >> r & 1) ? was : val[r];

            qtest_writel(qts, TCU + TCU_TDFR(3) + 4 * r, val[r]);
            g_assert_cmphex(qtest_readl(qts, TCU + TCU_TDFR(3) + 4 * r), ==,
                            want);
        }
        qtest_writel(qts, TCU + TCU_TSCR, 1 << 3);
        for (unsigned r = 0; r < 4; r++) {
            qtest_writel(qts, TCU + TCU_TDFR(3) + 4 * r, val[r]);
            g_assert_cmphex(qtest_readl(qts, TCU + TCU_TDFR(3) + 4 * r), ==,
                            val[r]);
        }
        qtest_quit(qts);
    }
}

/* What channel 3 counts in 1 ms with @csr, EXT at /1 being 24000 */
static uint32_t chn_counts(QTestState *qts, uint32_t csr)
{
    qtest_writel(qts, TCU + TCU_TECR, 1 << 3);
    qtest_writel(qts, TCU + TCU_TSCR, 1 << 3);
    qtest_writel(qts, TCU + TCU_TCSR(3), csr);
    qtest_writel(qts, TCU + TCU_TDFR(3), 0xffff);
    qtest_writel(qts, TCU + TCU_TCNT(3), 0);
    qtest_writel(qts, TCU + TCU_TESR, 1 << 3);
    qtest_clock_step(qts, 1000000);
    return qtest_readl(qts, TCU + TCU_TCNT(3));
}

/*
 * A T32LQ's, T41NQ's and A1's TCSR holds bits 2 to 23 and counts only with
 * bit 16 set and bit 15 clear: bit 14 with bit 11 and a prescaler, or
 * neither of them, or bit 11 at /1. A T31X's and T40XP's holds bits 0 to 9
 * and 11, and counts with bit 11 clear. Elsewhere EXT_EN alone counts.
 */
static void test_tcsr_gate(void)
{
    static const struct {
        const char *args;
        uint32_t mask;
        bool gated;
        bool b11stops;
    } parts[] = {
        { "-machine ingenic-t32", 0x00fffffc, true, false },
        { "-machine ingenic-t41", 0x00fffffc, true, false },
        { "-machine ingenic-a1", 0x00fffffc, true, false },
        { "-machine ingenic-t40 -global ingenic-t40.soc-variant=t40xp",
          0x00000bff, false, true },
        { "-machine ingenic-t31", 0x00000bff, false, true },
        { "-machine ingenic-t21", 0xffff, false, false },
    };
    const uint32_t ext = 1u << 2, pre4 = 1u << 3;

    for (int i = 0; i < ARRAY_SIZE(parts); i++) {
        QTestState *qts = qtest_init(parts[i].args);
        bool g = parts[i].gated;

        qtest_writel(qts, TCU + TCU_TSCR, 1 << 3);
        qtest_writel(qts, TCU + TCU_TCSR(3), 0xffffffff);
        g_assert_cmphex(qtest_readl(qts, TCU + TCU_TCSR(3)), ==,
                        parts[i].mask);
        qtest_writel(qts, TCU + TCU_TCSR(3), 0);

        g_assert_cmpuint(chn_counts(qts, ext), ==, g ? 0 : 24000);
        g_assert_cmpuint(chn_counts(qts, ext | 1u << 16), ==, 24000);
        g_assert_cmpuint(chn_counts(qts, ext | 1u << 11 | 1u << 16), ==,
                         parts[i].b11stops ? 0 : 24000);
        if (g) {
            g_assert_cmpuint(chn_counts(qts, ext | 1u << 11 | 1u << 15 |
                                        1u << 16), ==, 0);
            g_assert_cmpuint(chn_counts(qts, ext | pre4 | 1u << 11 | 1u << 16),
                             ==, 0);
            g_assert_cmpuint(chn_counts(qts, ext | pre4 | 1u << 14 | 1u << 16),
                             ==, 0);
            g_assert_cmpuint(chn_counts(qts, ext | 1u << 14 | 1u << 11 |
                                        1u << 16), ==, 0);
            g_assert_cmpuint(chn_counts(qts, ext | pre4 | 1u << 14 |
                                        1u << 11 | 1u << 16), ==, 6000);
            g_assert_cmpuint(chn_counts(qts, ext | pre4 | 1u << 16), ==, 6000);
        }
        qtest_quit(qts);
    }
}

/* The watchdog, 1 ms on the 24 MHz clock: run to its match */
static QTestState *wdt_expire(const char *extra)
{
    QTestState *qts = qtest_initf("-machine ingenic-t31 %s", extra);
    qtest_writel(qts, TCU + TCU_TSCR, 1u << 16);   /* WDTS: clock on */

    qtest_writel(qts, TCU + 0x0c, 1 << 2);         /* WDT TCSR: EXCLK */
    qtest_writel(qts, TCU + 0x00, 24000);          /* WDT TDR */
    qtest_writel(qts, TCU + 0x04, 1);              /* WDT TCER: on */
    qtest_clock_step(qts, 2000000);
    return qts;
}

/* A reset unless -action says otherwise, which then leaves it running */
static void test_wdt(void)
{
    QTestState *qts = wdt_expire("");

    qtest_qmp_eventwait(qts, "RESET");
    qtest_quit(qts);

    qts = wdt_expire("-action watchdog=none");
    qtest_qmp_eventwait(qts, "WATCHDOG");
    g_assert_cmphex(qtest_readl(qts, TCU + 0x00), ==, 24000);
    qtest_quit(qts);
}

/* The watchdog on EXCLK/1, TDR 0xffff, run for 1 ms: 24000 counts */
static QTestState *wdt_count_on(const char *machine)
{
    QTestState *qts = qtest_initf("-machine %s", machine);
    qtest_writel(qts, TCU + TCU_TSCR, 1u << 16);   /* WDTS: clock on */

    qtest_writel(qts, TCU + 0x0c, 1 << 2);         /* WDT TCSR: EXCLK */
    qtest_writel(qts, TCU + 0x00, 0xffff);         /* WDT TDR */
    qtest_writel(qts, TCU + 0x04, 1);              /* WDT TCER: on */
    qtest_clock_step(qts, 1000000);
    g_assert_cmpuint(qtest_readl(qts, TCU + 0x08), ==, 24000);
    return qts;
}

static QTestState *wdt_count(void)
{
    return wdt_count_on("ingenic-t31");
}

/* The watchdog on RTC_EN/1, TDR 0xffff, run for 10 ms: @counts counts */
static QTestState *wdt_rtc_on(const char *machine, uint32_t counts)
{
    QTestState *qts = qtest_initf("-machine %s", machine);
    qtest_writel(qts, TCU + TCU_TSCR, 1u << 16);   /* WDTS: clock on */

    qtest_writel(qts, TCU + 0x0c, 1 << 1);         /* WDT TCSR: RTC */
    qtest_writel(qts, TCU + 0x00, 0xffff);         /* WDT TDR */
    qtest_writel(qts, TCU + 0x04, 1);              /* WDT TCER: on */
    qtest_clock_step(qts, 10000000);
    g_assert_cmpuint(qtest_readl(qts, TCU + 0x08), ==, counts);
    return qts;
}

/*
 * A T32's: reset at its next count once TDR is written below it, a clear
 * written straight after too late, as a T32LQ's is at U-Boot
 */
static void test_wdt_above(void)
{
    QTestState *qts = wdt_rtc_on("ingenic-t32", 468);

    qtest_writel(qts, TCU + 0x00, 300);
    qtest_writel(qts, TCU + 0x0c, 1 << 1 | 1 << 10);
    qtest_clock_step(qts, 100000);
    qtest_qmp_eventwait(qts, "RESET");
    qtest_quit(qts);
}

/*
 * A T33's, as a T33L's at U-Boot: reset at its next count once TDR is below
 * it, but a clear written straight after lands first, as its vendor kernel
 * relies on at its start of the watchdog. TCNT takes no write and TCSR has
 * no EXTAL input, as on a T32.
 */
static void test_wdt_t33(void)
{
    QTestState *qts = wdt_rtc_on("ingenic-t33", 468);

    qtest_writel(qts, TCU + 0x08, 0);              /* ignored */
    g_assert_cmpuint(qtest_readl(qts, TCU + 0x08), ==, 468);
    qtest_writel(qts, TCU + 0x00, 300);
    qtest_writel(qts, TCU + 0x0c, 1 << 1 | 1 << 10);
    qtest_clock_step(qts, 1000000);
    g_assert_cmpuint(qtest_readl(qts, TCU + 0x04), ==, 1);
    g_assert_cmpuint(qtest_readl(qts, TCU + 0x08), ==, 46);
    qtest_writel(qts, TCU + 0x0c, 1 << 2 | 1 << 1);
    g_assert_cmphex(qtest_readl(qts, TCU + 0x0c), ==, 1 << 1);
    qtest_writel(qts, TCU + 0x00, 10);
    qtest_clock_step(qts, 100000);
    qtest_qmp_eventwait(qts, "RESET");
    qtest_quit(qts);
}

/* RTC_EN counts EXCLK/512 on each family: 10 ms of a T31, T33 and T41 */
static void test_wdt_rtc(void)
{
    static const struct {
        const char *machine;
        uint32_t counts;
    } parts[] = {
        { "ingenic-t31", 468 }, { "ingenic-t33", 468 }, { "ingenic-t41", 468 },
    };

    for (int i = 0; i < ARRAY_SIZE(parts); i++) {
        QTestState *qts = qtest_initf("-machine %s", parts[i].machine);

        qtest_writel(qts, TCU + TCU_TSCR, 1u << 16);
        qtest_writel(qts, TCU + 0x0c, 1 << 1);     /* WDT TCSR: RTC */
        qtest_writel(qts, TCU + 0x00, 0xffff);
        qtest_writel(qts, TCU + 0x04, 1);
        qtest_clock_step(qts, 10000000);
        g_assert_cmpuint(qtest_readl(qts, TCU + 0x08), ==, parts[i].counts);
        qtest_quit(qts);
    }
}

/* A channel on RTC_EN counts EXCLK/512, as a T20X's, T31X's and T40N's */
static void test_chn_rtc(void)
{
    static const char *const machines[] = { "ingenic-t31", "ingenic-t40" };

    for (int i = 0; i < ARRAY_SIZE(machines); i++) {
        QTestState *qts = qtest_initf("-machine %s", machines[i]);

        qtest_writel(qts, TCU + TCU_TSCR, 1 << 3);
        qtest_writel(qts, TCU + TCU_TCSR(3), 1 << 1);  /* RTC, /1 */
        qtest_writel(qts, TCU + TCU_TDFR(3), 0xffff);
        qtest_writel(qts, TCU + TCU_TDHR(3), 0xffff);
        qtest_writel(qts, TCU + TCU_TCNT(3), 0);
        qtest_writel(qts, TCU + TCU_TESR, 1 << 3);
        qtest_clock_step(qts, 10000000);
        g_assert_cmpuint(qtest_readl(qts, TCU + TCU_TCNT(3)), ==, 468);
        qtest_quit(qts);
    }
}

/*
 * TCER cleared: a T31's and T40's count runs on (only the reset is off),
 * a T32's stands
 */
static void test_wdt_tcer(void)
{
    static const struct {
        const char *machine;
        uint32_t after;
    } parts[] = {
        { "ingenic-t31", 937 }, { "ingenic-t40", 937 }, { "ingenic-t32", 468 },
        { "ingenic-t41", 937 },
    };

    for (int i = 0; i < ARRAY_SIZE(parts); i++) {
        QTestState *qts = wdt_rtc_on(parts[i].machine, 468);

        qtest_writel(qts, TCU + 0x04, 0);
        qtest_clock_step(qts, 10000000);
        g_assert_cmpuint(qtest_readl(qts, TCU + 0x08), ==, parts[i].after);
        qtest_quit(qts);
    }
}

/*
 * RSR: 0x1 from power-on; a watchdog reset adds 0x2 and keeps the rest,
 * which stays until written clear, as a T20X, T31X and T40N read it
 */
static void test_wdt_rsr(void)
{
    static const char *const machines[] = { "ingenic-t31", "ingenic-t40" };

    for (int i = 0; i < ARRAY_SIZE(machines); i++) {
        QTestState *qts = qtest_initf("-machine %s", machines[i]);

        g_assert_cmphex(qtest_readl(qts, CPM_RSR), ==, 1);
        for (int k = 0; k < 2; k++) {
            qtest_writel(qts, TCU + TCU_TSCR, 1u << 16);
            qtest_writel(qts, TCU + 0x0c, 1 << 1);   /* WDT TCSR: RTC */
            qtest_writel(qts, TCU + 0x00, 10);
            qtest_writel(qts, TCU + 0x08, 0);
            qtest_writel(qts, TCU + 0x04, 1);
            qtest_clock_step(qts, 1000000);
            qtest_qmp_eventwait(qts, "RESET");
            g_assert_cmphex(qtest_readl(qts, CPM_RSR), ==, k ? 2 : 3);
            qtest_writel(qts, CPM_RSR, 0);
        }
        qtest_quit(qts);
    }
}

/* A TDR below the count: no reset until the counter wraps round to it */
static void test_wdt_wrap(void)
{
    QTestState *qts = wdt_count();

    qtest_writel(qts, TCU + 0x00, 1000);
    qtest_clock_step(qts, 1600000);                /* to 62400 */
    g_assert_cmpuint(qtest_readl(qts, TCU + 0x04), ==, 1);
    g_assert_cmpuint(qtest_readl(qts, TCU + 0x08), ==, 62400);
    qtest_clock_step(qts, 200000);                 /* past 0xffff to 1000 */
    qtest_qmp_eventwait(qts, "RESET");
    qtest_quit(qts);
}

/*
 * TSR out of reset has only WDTS set on every part measured, read at a
 * U-Boot prompt after two cold boots; the T30, T33 and T40N are unmeasured
 */
static void test_tsr_reset(void)
{
    static const struct {
        const char *args;
        uint32_t tsr;
    } parts[] = {
        { "-machine ingenic-t31", 1u << 16 },
        { "-machine ingenic-t20", 1u << 16 },
        { "-machine ingenic-t21", 1u << 16 },
        { "-machine ingenic-t32", 1u << 16 },
        { "-machine ingenic-t41", 1u << 16 },
        { "-machine ingenic-a1", 1u << 16 },
        { "-machine ingenic-t40 -global ingenic-t40.soc-variant=t40xp",
          1u << 16 },
        { "-machine ingenic-t30", 0 },
        { "-machine ingenic-t33", 0 },
        { "-machine ingenic-t40", 0 },
    };

    for (int i = 0; i < ARRAY_SIZE(parts); i++) {
        QTestState *qts = qtest_init(parts[i].args);

        g_assert_cmphex(qtest_readl(qts, TCU + TCU_TSR), ==, parts[i].tsr);
        if (parts[i].tsr) {
            qtest_writel(qts, TCU + TCU_TSCR, 1u << 16);
            g_assert_cmphex(qtest_readl(qts, TCU + TCU_TSR), ==, 0);
        }
        qtest_quit(qts);
    }
}

/*
 * With WDTS set a T21N, T23N or T31X drops writes to TDR, TCSR and TCER (a
 * clock-off watchdog, tried at a U-Boot prompt); a T41NQ takes them
 */
static void test_wdt_wdts_writes(void)
{
    static const struct {
        const char *machine;
        bool drops;
    } parts[] = {
        { "ingenic-t21", true },
        { "ingenic-t23", true },
        { "ingenic-t31", true },
        { "ingenic-t41", false },
    };

    for (int i = 0; i < ARRAY_SIZE(parts); i++) {
        QTestState *qts = qtest_initf("-machine %s", parts[i].machine);

        qtest_writel(qts, TCU + 0x0c, 0x1a);
        qtest_writel(qts, TCU + 0x00, 0x3000);
        qtest_writel(qts, TCU + 0x04, 1);
        g_assert_cmphex(qtest_readl(qts, TCU + 0x00), ==,
                        parts[i].drops ? 0 : 0x3000);
        g_assert_cmphex(qtest_readl(qts, TCU + 0x04), ==, !parts[i].drops);
        g_assert_cmphex(qtest_readl(qts, TCU + 0x0c), ==,
                        parts[i].drops ? 0 : 0x1a);
        qtest_writel(qts, TCU + TCU_TSCR, 1u << 16);
        qtest_writel(qts, TCU + 0x04, 0);
        qtest_writel(qts, TCU + 0x0c, 0x1a);
        qtest_writel(qts, TCU + 0x00, 0x3000);
        qtest_writel(qts, TCU + TCU_TSSR, 1u << 16);
        qtest_writel(qts, TCU + 0x00, 0x1234);
        g_assert_cmphex(qtest_readl(qts, TCU + 0x00), ==,
                        parts[i].drops ? 0x3000 : 0x1234);
        qtest_quit(qts);
    }
}

/* WDTS stops the count where it is; TCSR without a clock does too */
static void test_wdt_stop(void)
{
    QTestState *qts = wdt_count();

    qtest_writel(qts, TCU + TCU_TSSR, 1u << 16);
    g_assert_cmphex(qtest_readl(qts, TCU + TCU_TSR) & 1u << 16, ==, 1u << 16);
    qtest_clock_step(qts, 5000000);                /* past TDR, if it ran */
    g_assert_cmpuint(qtest_readl(qts, TCU + 0x08), ==, 24000);
    qtest_writel(qts, TCU + TCU_TSCR, 1u << 16);
    g_assert_cmphex(qtest_readl(qts, TCU + TCU_TSR) & 1u << 16, ==, 0);
    qtest_clock_step(qts, 1000000);
    g_assert_cmpuint(qtest_readl(qts, TCU + 0x08), ==, 48000);
    qtest_writel(qts, TCU + 0x0c, 0);
    qtest_clock_step(qts, 5000000);
    g_assert_cmpuint(qtest_readl(qts, TCU + 0x08), ==, 48000);
    g_assert_cmpuint(qtest_readl(qts, TCU + 0x04), ==, 1);
    qtest_quit(qts);
}

/*
 * A T32's WDTS stops nothing: the count runs on, and its vendor kernel's
 * restart (TCER off, a clear, TDR 0x100, RTC_EN/64, TCER on) resets the
 * chip with WDTS still set, as a T32LQ's does
 */
static void test_wdt_t32_wdts(void)
{
    QTestState *qts = wdt_rtc_on("ingenic-t32", 468);

    qtest_writel(qts, TCU + TCU_TSSR, 1u << 16);
    g_assert_cmphex(qtest_readl(qts, TCU + TCU_TSR) & 1u << 16, ==, 1u << 16);
    qtest_clock_step(qts, 10000000);
    g_assert_cmpuint(qtest_readl(qts, TCU + 0x08), >, 900);  /* ran on */
    qtest_writel(qts, TCU + 0x04, 0);
    qtest_writel(qts, TCU + 0x0c, 1 << 10);
    qtest_writel(qts, TCU + 0x00, 0x100);
    qtest_writel(qts, TCU + 0x0c, 3 << 3 | 1 << 1);
    qtest_writel(qts, TCU + 0x04, 1);
    g_assert_cmphex(qtest_readl(qts, TCU + TCU_TSR) & 1u << 16, ==, 1u << 16);
    qtest_clock_step(qts, 400000000);
    qtest_qmp_eventwait(qts, "RESET");
    qtest_quit(qts);
}

/* A T41's watchdog on RTC_EN/64, run 1 s and fed (TCSR bit 10) */
static QTestState *t41_wdt_fed(void)
{
    QTestState *qts = qtest_init("-machine ingenic-t41");

    qtest_writel(qts, TCU + TCU_TSCR, 1u << 16);
    qtest_writel(qts, TCU + 0x00, 0xffff);
    qtest_writel(qts, TCU + 0x0c, 3 << 3 | 1 << 1);
    qtest_writel(qts, TCU + 0x04, 1);
    qtest_clock_step(qts, 1000000000);
    qtest_writel(qts, TCU + 0x0c, 3 << 3 | 1 << 1 | 1 << 10);
    return qts;
}

/* The vendor kernel's restart: its watchdog stop, then jz_wdt_restart's */
static void t41_wdt_restart(QTestState *qts, bool tdr)
{
    qtest_writel(qts, TCU + 0x04, 0);
    qtest_writel(qts, TCU + TCU_TSSR, 1u << 16);
    qtest_writel(qts, TCU + 0x04, 0);
    qtest_writel(qts, TCU + 0x0c, 1 << 10);
    if (tdr) {
        qtest_writel(qts, TCU + 0x00, 0x100);
    }
    qtest_writel(qts, TCU + 0x0c, 3 << 3 | 1 << 1);
    qtest_writel(qts, TCU + 0x04, 1);
}

/*
 * As a T41NQ: after the restart's TDR write the count runs on from where
 * the stop held it (its clear dropped, TCNT reading the held count), so
 * the reset comes 0x100 counts after the last feed: 200 ms after it, 150 ms
 * after the restart; 1 s after it, at the next count
 */
static void test_wdt_wdts(void)
{
    QTestState *qts = t41_wdt_fed();

    qtest_clock_step(qts, 200000000);
    t41_wdt_restart(qts, true);
    g_assert_cmpuint(qtest_readl(qts, TCU + 0x08), ==, 146);
    qtest_clock_step(qts, 100000000);
    g_assert_cmpuint(qtest_readl(qts, TCU + 0x04), ==, 1);
    g_assert_cmpuint(qtest_readl(qts, TCU + 0x08), ==, 146);
    qtest_clock_step(qts, 60000000);
    qtest_qmp_eventwait(qts, "RESET");
    qtest_quit(qts);

    qts = t41_wdt_fed();
    qtest_clock_step(qts, 1000000000);
    t41_wdt_restart(qts, true);
    qtest_clock_step(qts, 2000000);
    qtest_qmp_eventwait(qts, "RESET");
    qtest_quit(qts);
}

/*
 * Without a TDR write WDTS holds a T41's count, and the clear written
 * meanwhile lands as TSCR lets the clock run (a T41NQ at U-Boot)
 */
static void test_wdt_wdts_held(void)
{
    QTestState *qts = t41_wdt_fed();

    qtest_clock_step(qts, 1000000000);
    t41_wdt_restart(qts, false);
    qtest_clock_step(qts, 1000000000);
    g_assert_cmpuint(qtest_readl(qts, TCU + 0x04), ==, 1);
    g_assert_cmpuint(qtest_readl(qts, TCU + 0x08), ==, 732);
    qtest_writel(qts, TCU + 0x04, 0);
    qtest_writel(qts, TCU + TCU_TSCR, 1u << 16);
    g_assert_cmpuint(qtest_readl(qts, TCU + 0x08), ==, 0);
    qtest_clock_step(qts, 1000000000);
    g_assert_cmpuint(qtest_readl(qts, TCU + 0x08), ==, 732);
    qtest_quit(qts);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);

    for (int i = 0; i < ARRAY_SIZE(cases); i++) {
        g_autofree char *path = g_strdup_printf("ingenic-tcu/%s",
                                                cases[i].part);
        qtest_add_data_func(path, &cases[i], test_case);
    }
    qtest_add_func("ingenic-tcu/tcsr-gate", test_tcsr_gate);
    qtest_add_func("ingenic-tcu/stop-drops", test_stop_drops);
    qtest_add_func("ingenic-tcu/undivided", test_undivided);
    qtest_add_func("ingenic-tcu/ost", test_ost);
    qtest_add_func("ingenic-tcu/ost-clocks", test_ost_clocks);
    qtest_add_func("ingenic-tcu/pwm", test_pwm);
    qtest_add_func("ingenic-tcu/stop", test_stop);
    qtest_add_func("ingenic-tcu/irq", test_irq);
    qtest_add_func("ingenic-tcu/intc-line", test_intc_line);
    qtest_add_func("ingenic-tcu/long", test_long);
    qtest_add_func("ingenic-tcu/prescale", test_prescale);
    qtest_add_func("ingenic-tcu/above", test_above);
    qtest_add_func("ingenic-tcu/hold", test_hold);
    qtest_add_func("ingenic-tcu/wdt", test_wdt);
    qtest_add_func("ingenic-tcu/wdt-wrap", test_wdt_wrap);
    qtest_add_func("ingenic-tcu/wdt-stop", test_wdt_stop);
    qtest_add_func("ingenic-tcu/tsr-reset", test_tsr_reset);
    qtest_add_func("ingenic-tcu/wdt-wdts-writes", test_wdt_wdts_writes);
    qtest_add_func("ingenic-tcu/wdt-above", test_wdt_above);
    qtest_add_func("ingenic-tcu/wdt-t33", test_wdt_t33);
    qtest_add_func("ingenic-tcu/wdt-rtc", test_wdt_rtc);
    qtest_add_func("ingenic-tcu/chn-rtc", test_chn_rtc);
    qtest_add_func("ingenic-tcu/wdt-tcer", test_wdt_tcer);
    qtest_add_func("ingenic-tcu/wdt-rsr", test_wdt_rsr);
    qtest_add_func("ingenic-tcu/wdt-wdts", test_wdt_wdts);
    qtest_add_func("ingenic-tcu/wdt-wdts-held", test_wdt_wdts_held);
    qtest_add_func("ingenic-tcu/wdt-t32-wdts", test_wdt_t32_wdts);
    return g_test_run();
}
