/*
 * QTest testcase for the SigmaStar Infinity6C's audio capture DMA (BACH)
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

/*
 * The capture engine WDMA1 in bank 0x1502 (main intc IRQ 42, GIC SPI 74),
 * with the MIU MMU off (MIU addresses are the DRAM's offsets), driven as
 * the vendor driver drives it: the ring's address and size, the threshold
 * of one period plus the 64-byte local buffer, the init pulse, then the
 * enable. In virtual time the level rises at the rate field's rate, 4
 * bytes a frame (2 in the mono mode); it is read through the latch bit,
 * counting the local buffer; each toggle of the trigger bit takes WR_SIZE
 * from it. The flags follow the level: the trigger flag at or above the
 * threshold, the underrun flag at or below its threshold, the full flag
 * from a full ring to its clear. The interrupt rises when the level
 * reaches the threshold with its enables set, and drops as the handler
 * turns the enable off. A 1 kHz tone reaches the ring sample by sample,
 * in both channels. The codec's other registers store what is written.
 */

#include "qemu/osdep.h"
#include <math.h>
#include "qemu/bswap.h"
#include "libqtest.h"
#include "sigmastar-i6c-migrate.h"

#define RIU                 0x1F000000
#define REG(bank, r)        (RIU + (bank) * 0x200 + (r) * 4)
#define INTC_IRQ_MASK(k)    REG(0x1009, 0x54 + (k) / 16)
#define SPI_IRQ(k)          (32 + (k))
#define BACH_LINE           42

/* By the vendor's 8-bit offsets */
#define BACH(off8)          (RIU + 0x1502 * 0x200 + (off8) * 2)
#define BANK2(off8)         (RIU + 0x1503 * 0x200 + (off8) * 2)
#define RATE                0x02
#define DMA_CTRL            0x80
#define FLAGS               0x90
#define WR_CTRL             0x92
#define WR_BASE_HI          0x94
#define WR_BUF_SIZE         0x96
#define WR_TRIG_SIZE        0x98
#define WR_OVERRUN          0x9a
#define WR_UNDERRUN         0x9c
#define WR_LEVEL            0x9e
#define MONO                0xee
#define INT_EN              0x0e

#define WR_ENABLE           0x8000
#define WR_INIT             0x4000
#define WR_TRIG             0x2000
#define WR_LATCH            0x1000
#define TRIG_INT_EN         0x4000
#define FULL_FLAG_CLR       0x0200
#define FL_UNDERRUN         0x0001
#define FL_TRIG             0x0002
#define FL_FULL             0x0020
#define FL_LOCALBUF         0x0040

#define DRAM                0x20000000
#define RING                0x00100000
#define MS                  1000000

/* The rate field as the driver leaves it: the init's 0xFF88, both fields */
static uint16_t rate_bits(int code)
{
    return (0xff88 & ~0x0f00) | code << 8 | code << 10;
}

/* SetPhyAddr, the threshold of one 20 ms period, Reset, then Enable */
static void open_ring(QTestState *qts, uint32_t size, int code,
                      uint32_t period)
{
    qtest_writew(qts, BACH(RATE), rate_bits(code));
    qtest_writew(qts, BACH(WR_CTRL), RING >> 4 & 0xfff);
    qtest_writew(qts, BACH(WR_BASE_HI), RING >> 16);
    qtest_writew(qts, BACH(WR_BUF_SIZE), size / 16);
    qtest_writew(qts, BACH(WR_TRIG_SIZE), period / 16);
    qtest_writew(qts, BACH(WR_OVERRUN), (period + 64) / 16);
    qtest_writew(qts, BACH(WR_CTRL), (RING >> 4 & 0xfff) | WR_INIT);
    qtest_writew(qts, BACH(WR_CTRL), RING >> 4 & 0xfff);
    qtest_writew(qts, BACH(WR_CTRL), (RING >> 4 & 0xfff) | WR_ENABLE);
}

/* GetLevelCnt: the raw count through the latch bit */
static uint16_t level_raw(QTestState *qts)
{
    uint16_t c = qtest_readw(qts, BACH(WR_CTRL));
    uint16_t v;

    qtest_writew(qts, BACH(WR_CTRL), c | WR_LATCH);
    v = qtest_readw(qts, BACH(WR_LEVEL));
    qtest_writew(qts, BACH(WR_CTRL), c);
    return v;
}

/* The bytes in the ring, as the driver reckons them */
static uint32_t level_bytes(QTestState *qts)
{
    uint16_t raw = level_raw(qts);

    return raw < 4 ? 0 : (raw - 4) * 16;
}

/* TrigLevelCnt: the trigger bit toggled */
static void trig(QTestState *qts)
{
    qtest_writew(qts, BACH(WR_CTRL),
                 qtest_readw(qts, BACH(WR_CTRL)) ^ WR_TRIG);
}

static void test_regs(void)
{
    QTestState *qts = qtest_init("-machine ssc377d");
    static const struct {
        uint32_t addr;
        uint16_t v;
    } store[] = {
        { BACH(0x4a), 0x0078 },             /* DPGA 1 */
        { BACH(0x52), 0x00c4 },             /* DPGA 2 */
        { BANK2(0x1c), 0x0002 },            /* the ADC path mux */
        { BANK2(0x96), 0xf4c7 },            /* the channel mux */
        { BANK2(0x9c), 0x00ff },
        { REG(0x1504, 0x10), 0x1234 },
        { REG(0x1505, 0x29), 0x8798 },
        { REG(0x1034, 0x03), 0x0000 },      /* analog power */
        { REG(0x1034, 0x06), 0x0055 },      /* ADC gains */
        { REG(0x1034, 0x08), 0x003c },      /* microphone amplifiers */
    };

    /* As a camera reads them before the driver's first open */
    g_assert_cmphex(qtest_readw(qts, BACH(RATE)), ==, 0x0080);
    g_assert_cmphex(qtest_readw(qts, BACH(FLAGS)), ==, 0x001f);
    g_assert_cmphex(qtest_readw(qts, BACH(WR_LEVEL)), ==, 0);
    g_assert_cmphex(qtest_readw(qts, BANK2(INT_EN)), ==, 0);

    for (int i = 0; i < ARRAY_SIZE(store); i++) {
        qtest_writew(qts, store[i].addr, store[i].v);
        g_assert_cmphex(qtest_readw(qts, store[i].addr), ==, store[i].v);
    }
    /* HalBachWriteRegByte: one byte of a register */
    qtest_writeb(qts, BACH(RATE), 0x88);
    qtest_writeb(qts, BACH(RATE) + 1, 0xff);
    g_assert_cmphex(qtest_readw(qts, BACH(RATE)), ==, 0xff88);
    /* The flags and the level are read only */
    qtest_writew(qts, BACH(FLAGS), 0xffff);
    qtest_writew(qts, BACH(WR_LEVEL), 0xffff);
    g_assert_cmphex(qtest_readw(qts, BACH(FLAGS)), ==, 0x001f);
    g_assert_cmphex(qtest_readw(qts, BACH(WR_LEVEL)), ==, 0);
    qtest_quit(qts);
}

/* 100 ms of each rate: 4 bytes a frame, 2 in the mono mode */
static void test_rate(void)
{
    static const uint32_t hz[] = { 8000, 16000, 32000, 48000 };

    for (int code = 0; code < 4; code++) {
        for (int mono = 0; mono < 2; mono++) {
            QTestState *qts = qtest_init("-machine ssc377d");
            uint32_t fb = mono ? 2 : 4;

            qtest_writew(qts, BACH(MONO), mono ? 0x4000 : 0);
            open_ring(qts, 0x10000, code, hz[code] / 50 * fb);
            g_assert_cmpuint(level_bytes(qts), ==, 0);
            qtest_clock_step(qts, 50 * MS);
            g_assert_cmpuint(level_bytes(qts), ==, hz[code] / 20 * fb);
            qtest_clock_step(qts, 50 * MS);
            g_assert_cmpuint(level_bytes(qts), ==, hz[code] / 10 * fb);
            /* Disabled, the level holds */
            qtest_writew(qts, BACH(WR_CTRL),
                         qtest_readw(qts, BACH(WR_CTRL)) & ~WR_ENABLE);
            qtest_clock_step(qts, 50 * MS);
            g_assert_cmpuint(level_bytes(qts), ==, hz[code] / 10 * fb);
            qtest_quit(qts);
        }
    }
}

static void test_level(void)
{
    QTestState *qts = qtest_init("-machine ssc377d");
    uint16_t raw;

    /* 16 kHz, 320 frames a period: 1280 bytes, the threshold 1344 */
    open_ring(qts, 0x10000, 1, 1280);
    g_assert_cmphex(qtest_readw(qts, BACH(FLAGS)), ==, 0x001c | FL_UNDERRUN);
    qtest_clock_step(qts, 2 * MS);
    /* 128 bytes in the ring and the local buffer's 64 */
    g_assert_cmpuint(level_raw(qts), ==, 12);
    g_assert_cmphex(qtest_readw(qts, BACH(FLAGS)), ==, 0x001c);

    /* A frame short of the period: just below the threshold */
    qtest_clock_step(qts, 18 * MS - 62500);
    raw = level_raw(qts);
    g_assert_cmpuint(raw, ==, 83);
    g_assert_cmphex(qtest_readw(qts, BACH(FLAGS)), ==, 0x001c);
    /* With the latch bit clear 0x9E keeps the count last latched */
    qtest_clock_step(qts, 5 * MS + 62500);
    g_assert_cmpuint(qtest_readw(qts, BACH(WR_LEVEL)), ==, raw);
    g_assert_cmpuint(level_bytes(qts), ==, 1600);
    g_assert_cmphex(qtest_readw(qts, BACH(FLAGS)), ==, 0x001c | FL_TRIG);

    /* Each toggle takes one period; the trigger flag drops by itself */
    trig(qts);
    g_assert_cmpuint(level_bytes(qts), ==, 320);
    g_assert_cmphex(qtest_readw(qts, BACH(FLAGS)), ==, 0x001c);
    qtest_clock_step(qts, 60 * MS);
    g_assert_cmpuint(level_bytes(qts), ==, 320 + 3840);
    trig(qts);
    trig(qts);
    trig(qts);
    g_assert_cmpuint(level_bytes(qts), ==, 320);
    /* Never below empty */
    trig(qts);
    g_assert_cmpuint(level_bytes(qts), ==, 0);
    g_assert_cmpuint(level_raw(qts), ==, 4);

    /* The init pulse empties the ring and starts it again */
    qtest_clock_step(qts, 10 * MS);
    qtest_writew(qts, BACH(WR_CTRL),
                 qtest_readw(qts, BACH(WR_CTRL)) | WR_INIT);
    qtest_writew(qts, BACH(WR_CTRL),
                 qtest_readw(qts, BACH(WR_CTRL)) & ~WR_INIT);
    g_assert_cmpuint(level_raw(qts), ==, 0);
    g_assert_cmphex(qtest_readw(qts, BACH(FLAGS)), ==, 0x001c | FL_UNDERRUN);
    qtest_clock_step(qts, 10 * MS);
    g_assert_cmpuint(level_bytes(qts), ==, 640);
    qtest_quit(qts);
}

static void test_full(void)
{
    QTestState *qts = qtest_init("-machine ssc377d");

    /* A ring of 256 bytes fills in 64 frames, 4 ms at 16 kHz */
    open_ring(qts, 0x100, 1, 0x40);
    qtest_clock_step(qts, 3 * MS);
    g_assert_cmphex(qtest_readw(qts, BACH(FLAGS)) & FL_FULL, ==, 0);
    qtest_clock_step(qts, 2 * MS);
    g_assert_cmphex(qtest_readw(qts, BACH(FLAGS)) & (FL_FULL | FL_LOCALBUF),
                    ==, FL_FULL);
    g_assert_cmpuint(level_bytes(qts), ==, 0x100);
    /* Held until its clear, then set again while the ring stays full */
    trig(qts);
    g_assert_cmphex(qtest_readw(qts, BACH(FLAGS)) & FL_FULL, ==, FL_FULL);
    qtest_writew(qts, BACH(DMA_CTRL), FULL_FLAG_CLR);
    qtest_writew(qts, BACH(DMA_CTRL), 0);
    g_assert_cmphex(qtest_readw(qts, BACH(FLAGS)) & FL_FULL, ==, 0);
    qtest_clock_step(qts, 2 * MS);
    g_assert_cmphex(qtest_readw(qts, BACH(FLAGS)) & FL_FULL, ==, FL_FULL);
    qtest_quit(qts);
}

/*
 * A byte write acts with the bits it holds: the flag's clear and the ring's
 * init, left set in the other half, do not act again
 */
static void test_byte_write(void)
{
    QTestState *qts = qtest_init("-machine ssc377d");

    open_ring(qts, 0x100, 1, 0x40);
    qtest_writew(qts, BACH(DMA_CTRL), FULL_FLAG_CLR);
    qtest_writew(qts, BACH(WR_CTRL),
                 qtest_readw(qts, BACH(WR_CTRL)) | WR_INIT);
    qtest_clock_step(qts, 5 * MS);
    g_assert_cmphex(qtest_readw(qts, BACH(FLAGS)) & FL_FULL, ==, FL_FULL);
    qtest_writeb(qts, BACH(DMA_CTRL), 0);
    g_assert_cmphex(qtest_readw(qts, BACH(FLAGS)) & FL_FULL, ==, FL_FULL);
    qtest_writeb(qts, BACH(WR_CTRL), RING >> 4 & 0xff);
    g_assert_cmphex(qtest_readw(qts, BACH(FLAGS)) & FL_FULL, ==, FL_FULL);
    /* Their own half does */
    qtest_writeb(qts, BACH(WR_CTRL) + 1,
                 qtest_readb(qts, BACH(WR_CTRL) + 1));
    g_assert_cmphex(qtest_readw(qts, BACH(FLAGS)) & FL_FULL, ==, 0);
    qtest_quit(qts);
}

/*
 * The mono mode turned off after an odd number of frames: the ring's end is
 * then half a frame off, and the capture still goes round it
 */
static void test_mono_change(void)
{
    QTestState *qts = qtest_init("-machine ssc377d");

    /* 16 kHz, a ring of 256 bytes, 65 frames of 2 bytes */
    qtest_writew(qts, BACH(MONO), 0x4000);
    open_ring(qts, 0x100, 1, 0x40);
    qtest_clock_step(qts, 65 * 62500 + 1);
    g_assert_cmpuint(level_bytes(qts), ==, 65 * 2 & ~15);
    qtest_writew(qts, BACH(MONO), 0);
    for (int i = 0; i < 20; i++) {
        trig(qts);
        trig(qts);
        qtest_clock_step(qts, 2 * MS);
        g_assert_cmphex(qtest_readw(qts, BACH(FLAGS)) & FL_FULL, ==, 0);
        g_assert_cmpuint(level_bytes(qts), >=, 0x70);
    }
    qtest_quit(qts);
}

static void test_irq(void)
{
    QTestState *qts = qtest_init("-machine ssc377d");

    qtest_irq_intercept_in(qts, "/machine/gic");
    qtest_writew(qts, INTC_IRQ_MASK(BACH_LINE),
                 0xffff & ~(1 << (BACH_LINE % 16)));

    /* Without the top enable (HalAudMainInit's) the line stays low */
    open_ring(qts, 0x10000, 1, 1280);
    qtest_writew(qts, BACH(DMA_CTRL), TRIG_INT_EN | 0x0014);
    qtest_clock_step(qts, 30 * MS);
    g_assert_cmphex(qtest_readw(qts, BACH(FLAGS)) & FL_TRIG, ==, FL_TRIG);
    g_assert_false(qtest_get_irq(qts, SPI_IRQ(BACH_LINE)));

    /* DrvAudStartDma: ClearInt, Enable, IntEnable(trigger) */
    qtest_writew(qts, BANK2(INT_EN), 0x0002);
    qtest_writew(qts, BACH(DMA_CTRL), 0x0014);
    open_ring(qts, 0x10000, 1, 1280);
    qtest_writew(qts, BACH(DMA_CTRL), 0x0014 | FULL_FLAG_CLR);
    qtest_writew(qts, BACH(DMA_CTRL), 0x0014);
    qtest_writew(qts, BACH(DMA_CTRL), 0x0014 | TRIG_INT_EN);
    g_assert_false(qtest_get_irq(qts, SPI_IRQ(BACH_LINE)));

    for (int period = 0; period < 5; period++) {
        /* One period's bytes less a frame: not yet */
        qtest_clock_step(qts, 20 * MS - 62500);
        g_assert_false(qtest_get_irq(qts, SPI_IRQ(BACH_LINE)));
        /* At the threshold, without a register read */
        qtest_clock_step(qts, 62500 + 1);
        g_assert_true(qtest_get_irq(qts, SPI_IRQ(BACH_LINE)));
        /* The handler: IntEnable(trigger 0, boundary 1) */
        qtest_writew(qts, BACH(DMA_CTRL), 0x0014 | 0x0800);
        g_assert_false(qtest_get_irq(qts, SPI_IRQ(BACH_LINE)));
        /* The read: one period taken, the trigger enabled again */
        trig(qts);
        qtest_writew(qts, BACH(DMA_CTRL), 0x0014 | TRIG_INT_EN);
        g_assert_false(qtest_get_irq(qts, SPI_IRQ(BACH_LINE)));
    }
    /* The full flag with its enable raises it too */
    qtest_writew(qts, BACH(DMA_CTRL), 0x0014 | 0x0800);
    qtest_clock_step(qts, 1100 * MS);
    g_assert_true(qtest_get_irq(qts, SPI_IRQ(BACH_LINE)));
    qtest_writew(qts, BACH(DMA_CTRL), 0x0014);
    g_assert_false(qtest_get_irq(qts, SPI_IRQ(BACH_LINE)));
    qtest_quit(qts);
}

static void test_tone(void)
{
    QTestState *qts = qtest_init("-machine ssc377d "
                                 "-global sstar-bach.mic=tone:1000:-6");
    double amp = 32767 * pow(10, -6 / 20.0);
    int16_t pcm[640 * 2];
    int peak = 0;

    open_ring(qts, 0x10000, 1, 1280);
    qtest_clock_step(qts, 40 * MS);
    g_assert_cmpuint(level_bytes(qts), ==, 2560);
    qtest_memread(qts, DRAM + RING, pcm, sizeof(pcm));
    for (int i = 0; i < 640; i++) {
        long want = lrint(amp * sin(2 * M_PI * 1000 * i / 16000.0));
        int16_t l = le16_to_cpu(pcm[2 * i]);
        int16_t r = le16_to_cpu(pcm[2 * i + 1]);

        g_assert_cmpint(labs(l - want), <=, 1);
        g_assert_cmpint(l, ==, r);
        peak = MAX(peak, l);
    }
    /* 16 samples a cycle: the peak at sample 4 of each */
    g_assert_cmpint(peak, >=, lrint(amp) - 1);
    qtest_quit(qts);
}

/*
 * Saved while it captures: the level rises on after the load, whether the
 * timer was in the stream or not. A state no machine saves is refused
 */
static void test_migrate(void)
{
    /* The last registers, then level (1280), written, wpos, full, latched */
    static const uint8_t at[] = {
        0x5a, 0x01, 0x5a, 0x02, 0x00, 0x00, 0x05, 0x00,
    };
    /* running, rate, t0, frames and the timer follow */
    enum { WRITTEN = 8, RUN = WRITTEN + 11, RATE_OFF = RUN + 1,
           T0 = RATE_OFF + 4, FRAMES = T0 + 8, TIMER = FRAMES + 8 };
    static const struct {
        size_t off;
        uint8_t b[4];
    } bad[] = {
        { WRITTEN, { 0, 0, 0, 65 } },
        { RATE_OFF, { 0, 0, 0, 0 } },
        { RATE_OFF, { 0, 0, 0x1f, 0x40 } },     /* 8000, not the register's */
        { T0, { 0x80, 0, 0, 0 } },
        { FRAMES, { 0x7f, 0xff, 0xff, 0xff } },
    };
    static const uint8_t none[8] = { [0 ... 7] = 0xff };
    QTestState *qts = qtest_init("-machine ssc377d");
    g_autofree char *b = NULL;
    int64_t now;
    char *file;
    gsize len;

    qtest_writew(qts, BANK2(0xfc), 0x5a01);
    qtest_writew(qts, BANK2(0xfe), 0x5a02);
    open_ring(qts, 0x10000, 1, 1280);
    now = qtest_clock_step(qts, 20 * MS);
    g_assert_cmpuint(level_bytes(qts), ==, 1280);
    file = i6c_save(qts);
    g_assert_true(g_file_get_contents(file, &b, &len, NULL));

    for (int i = 0; i < ARRAY_SIZE(bad); i++) {
        i6c_patch(file, at, sizeof(at), bad[i].off, bad[i].b, 4);
        i6c_load_fails(file, "-machine ssc377d");
        g_assert_true(g_file_set_contents(file, b, len, NULL));
    }
    for (int timer = 1; timer >= 0; timer--) {
        g_assert_true(g_file_set_contents(file, b, len, NULL));
        if (!timer) {
            i6c_patch(file, at, sizeof(at), TIMER, none, sizeof(none));
        }
        qts = i6c_load(file, "-machine ssc377d", now);
        qtest_irq_intercept_in(qts, "/machine/gic");
        qtest_writew(qts, INTC_IRQ_MASK(BACH_LINE),
                     0xffff & ~(1 << (BACH_LINE % 16)));
        qtest_writew(qts, BANK2(INT_EN), 0x0002);
        g_assert_cmpuint(level_bytes(qts), ==, 1280);
        trig(qts);
        qtest_writew(qts, BACH(DMA_CTRL), 0x0014 | TRIG_INT_EN);
        g_assert_false(qtest_get_irq(qts, SPI_IRQ(BACH_LINE)));
        qtest_clock_step(qts, 20 * MS + 1);
        g_assert_true(qtest_get_irq(qts, SPI_IRQ(BACH_LINE)));
        g_assert_cmpuint(level_bytes(qts), ==, 1280);
        qtest_quit(qts);
    }
    g_free(file);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);

    qtest_add_func("/sigmastar-i6c/audio/regs", test_regs);
    qtest_add_func("/sigmastar-i6c/audio/rate", test_rate);
    qtest_add_func("/sigmastar-i6c/audio/level", test_level);
    qtest_add_func("/sigmastar-i6c/audio/full", test_full);
    qtest_add_func("/sigmastar-i6c/audio/byte_write", test_byte_write);
    qtest_add_func("/sigmastar-i6c/audio/mono_change", test_mono_change);
    qtest_add_func("/sigmastar-i6c/audio/irq", test_irq);
    qtest_add_func("/sigmastar-i6c/audio/tone", test_tone);
    qtest_add_func("/sigmastar-i6c/audio/migrate", test_migrate);

    return g_test_run();
}
