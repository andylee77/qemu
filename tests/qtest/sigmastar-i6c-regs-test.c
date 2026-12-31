/*
 * QTest testcase for the SigmaStar Infinity6C's registers
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

/*
 * As the ssc377d machine has them, with no firmware: the chip ID and boot
 * strap, the RIU's access widths, byte writes of registers that a written 1
 * clears, the L3 bridge's flush status, the CPU
 * PLL's done bit and boot word, the USB PHY's calibration, the chip reset
 * key, and the registers it leaves alone; the GPIO pads' input levels;
 * the PM ISP port's ready bits; the main intc's masks, polarities and FIQ
 * latches as they reach the GIC; the PM timers' counts, wrap and
 * interrupt; the watchdog's count, its reset and its stop; UART0's
 * transmitter and its URDMA engine's.
 */

#include "qemu/osdep.h"
#include "libqtest.h"

#define RIU                 0x1F000000
#define REG(bank, r)        (RIU + (bank) * 0x200 + (r) * 4)

#define PMPOR(r)            REG(0x0006, (r))
#define PMTOP_ID            REG(0x001e, 0x00)
#define PMTOP_REV           REG(0x001e, 0x67)
#define DIDKEY_STRAP        REG(0x0038, 0x70)
#define MAILBOX_0           REG(0x1004, 0x00)
#define MAILBOX_PARTNAME    REG(0x1004, 0x0f)
#define L3_FLUSH_CTRL       REG(0x1022, 0x05)
#define L3_FLUSH_STATUS     REG(0x1022, 0x10)
#define CPUPLL_POSTDIV      REG(0x1032, 0x19)
#define CPUPLL_LPF_STATUS   REG(0x1032, 0x5d)
#define CPUPLL_BOOT_LO      REG(0x1032, 0x60)
#define CPUPLL_BOOT_HI      REG(0x1032, 0x61)
#define MIU_DDR_SIZE        REG(0x1659, 0x0d)
#define UTMI_CAL            REG(0x1421, 0x1e)
#define PM_SLEEP_RESET      REG(0x000e, 0x2e)
#define PADGPIO(r)          REG(0x103e, (r))
#define PM_ISP(r)           REG(0x0008, (r))
#define BDMA0(r)            REG(0x1002, (r))
#define FCIE(r)             REG(0x1410, (r))

#define INTC(r)             REG(0x1009, (r))
#define FIQ_MASK            0x44
#define FIQ_POL             0x48
#define FIQ_CLR             0x4c
#define IRQ_MASK            0x54
#define IRQ_POL             0x58

#define SPI_IRQ(k)          (32 + (k))
#define SPI_FIQ(k)          (160 + (k))
#define FIQ_INPUT(k)        (128 + (k))

#define WDT(r)              REG(0x0030, (r))
#define TMR(i, r)           REG(0x0030, 0x10 * ((i) + 1) + (r))
#define TMR_CTRL            0
#define TMR_HIT             1
#define TMR_MAX_L           2
#define TMR_MAX_H           3
#define TMR_CNT_L           4
#define TMR_CNT_H           5
#define TMR_DIV             6
#define CTRL_EN             0x0001
#define CTRL_TRIG           0x0002
#define CTRL_INT_EN         0x0100

#define UART0               0x1F221000
#define UART_THR            0x00
#define UART_LCR            0x18
#define UART_LSR            0x28

#define MS                  1000000LL

static QTestState *start(const char *extra)
{
    return qtest_initf("-machine ssc377d %s", extra ? extra : "");
}

/* Watch the GIC's SPI inputs */
static QTestState *start_gic_watch(const char *extra)
{
    QTestState *qts = start(extra);

    qtest_irq_intercept_in(qts, "/machine/gic");
    return qts;
}

static void test_chip_id(void)
{
    QTestState *qts = start(NULL);

    g_assert_cmphex(qtest_readw(qts, PMTOP_ID), ==, 0x00f9);
    g_assert_cmphex(qtest_readw(qts, PMTOP_REV), ==, 0x0000);
    g_assert_cmphex(qtest_readw(qts, DIDKEY_STRAP), ==, 0x0a02);
    /* QFN88 */
    g_assert_cmphex(qtest_readw(qts, MAILBOX_PARTNAME), ==, 0x0000);
    /* 128 MiB: 2^(20 + 7) */
    g_assert_cmphex(qtest_readw(qts, MIU_DDR_SIZE), ==, 7);
    qtest_quit(qts);

    qts = start("-m 64M");
    g_assert_cmphex(qtest_readw(qts, MIU_DDR_SIZE), ==, 6);
    qtest_quit(qts);
}

/* The parts: their DRAM size code and package (bits 12:11, 1 = QFN128) */
static void test_parts(void)
{
    static const struct {
        const char *machine;
        uint16_t ddr_size;
        uint16_t partname;
    } parts[] = {
        { "ssc377", 6, 0x0000 },
        { "ssc377d", 7, 0x0000 },
        { "ssc377de", 7, 0x0800 },
        { "ssc377qe", 8, 0x0800 },
        { "ssc378de", 7, 0x0800 },
        { "ssc378qe", 8, 0x0800 },
    };

    for (int i = 0; i < ARRAY_SIZE(parts); i++) {
        QTestState *qts = qtest_initf("-machine %s", parts[i].machine);

        g_assert_cmphex(qtest_readw(qts, MIU_DDR_SIZE), ==,
                        parts[i].ddr_size);
        g_assert_cmphex(qtest_readw(qts, MAILBOX_PARTNAME), ==,
                        parts[i].partname);
        g_assert_cmphex(qtest_readw(qts, PMTOP_ID), ==, 0x00f9);
        qtest_quit(qts);
    }
}

/* 16-bit registers in 4-byte slots: byte, half and word accesses */
static void test_riu_widths(void)
{
    QTestState *qts = start(NULL);

    g_assert_cmphex(qtest_readl(qts, PMTOP_ID), ==, 0x000000f9);
    g_assert_cmphex(qtest_readb(qts, PMTOP_ID), ==, 0xf9);
    g_assert_cmphex(qtest_readb(qts, PMTOP_ID + 1), ==, 0x00);

    qtest_writew(qts, MAILBOX_0, 0xbeeb);
    g_assert_cmphex(qtest_readl(qts, MAILBOX_0), ==, 0x0000beeb);
    g_assert_cmphex(qtest_readb(qts, MAILBOX_0), ==, 0xeb);
    g_assert_cmphex(qtest_readb(qts, MAILBOX_0 + 1), ==, 0xbe);
    qtest_writeb(qts, MAILBOX_0 + 1, 0x12);
    g_assert_cmphex(qtest_readw(qts, MAILBOX_0), ==, 0x12eb);
    /* A 32-bit write takes bits 15:0; bits 31:16 are a mask */
    qtest_writel(qts, MAILBOX_0, 0xffff5678);
    g_assert_cmphex(qtest_readl(qts, MAILBOX_0), ==, 0x00005678);
    qtest_writew(qts, MAILBOX_0 + 2, 0xaaaa);
    g_assert_cmphex(qtest_readw(qts, MAILBOX_0 + 2), ==, 0);
    g_assert_cmphex(qtest_readw(qts, MAILBOX_0), ==, 0x5678);
    qtest_quit(qts);
}

/* A byte write clears the status bits in its own byte, no others */
static void test_riu_w1c(void)
{
    QTestState *qts = start(NULL);

    /* BDMA channel 0, a pattern fill: done and interrupt */
    qtest_writew(qts, BDMA0(0x02), 0x4024);
    qtest_writew(qts, BDMA0(0x03), 0x0002);
    qtest_writew(qts, BDMA0(0x07), 0x0010);
    qtest_writew(qts, BDMA0(0x08), 0x0040);
    qtest_writew(qts, BDMA0(0x00), 1);
    g_assert_cmphex(qtest_readw(qts, BDMA0(0x01)), ==, 0x000c);
    qtest_writeb(qts, BDMA0(0x01) + 1, 0);
    g_assert_cmphex(qtest_readw(qts, BDMA0(0x01)), ==, 0x000c);
    qtest_writeb(qts, BDMA0(0x01), 0x08);
    g_assert_cmphex(qtest_readw(qts, BDMA0(0x01)), ==, 0x0004);

    /* The SD host with no card: CMD8 gets no response */
    qtest_writew(qts, FCIE(0x20), 0x0048);
    qtest_writew(qts, FCIE(0x0a), 0x0505);
    qtest_writew(qts, FCIE(0x0c), 0x0046);
    g_assert_cmphex(qtest_readw(qts, FCIE(0x00)), ==, 0x0006);
    g_assert_cmphex(qtest_readw(qts, FCIE(0x0d)) & 0x3f, ==, 0x0008);
    qtest_writeb(qts, FCIE(0x00) + 1, 0);
    qtest_writeb(qts, FCIE(0x0d) + 1, 0xff);
    g_assert_cmphex(qtest_readw(qts, FCIE(0x00)), ==, 0x0006);
    g_assert_cmphex(qtest_readw(qts, FCIE(0x0d)) & 0x3f, ==, 0x0008);
    qtest_writeb(qts, FCIE(0x00), 0x02);
    qtest_writeb(qts, FCIE(0x0d), 0x08);
    g_assert_cmphex(qtest_readw(qts, FCIE(0x00)), ==, 0x0004);
    g_assert_cmphex(qtest_readw(qts, FCIE(0x0d)) & 0x3f, ==, 0);

    /* TIMER0's hit */
    qtest_writew(qts, TMR(0, TMR_MAX_L), 120);
    qtest_writew(qts, TMR(0, TMR_MAX_H), 0);
    qtest_writew(qts, TMR(0, TMR_CTRL), CTRL_TRIG);
    qtest_clock_step(qts, MS);
    g_assert_cmphex(qtest_readw(qts, TMR(0, TMR_HIT)), ==, 1);
    qtest_writeb(qts, TMR(0, TMR_HIT) + 1, 0);
    g_assert_cmphex(qtest_readw(qts, TMR(0, TMR_HIT)), ==, 1);
    qtest_writeb(qts, TMR(0, TMR_HIT), 1);
    g_assert_cmphex(qtest_readw(qts, TMR(0, TMR_HIT)), ==, 0);
    /* A byte of any other register leaves its other byte */
    qtest_writeb(qts, TMR(0, TMR_DIV), 0x34);
    qtest_writeb(qts, TMR(0, TMR_DIV) + 1, 0x12);
    g_assert_cmphex(qtest_readw(qts, TMR(0, TMR_DIV)), ==, 0x1234);
    qtest_quit(qts);
}

/* The flush the kernels run on every barrier finds its done bit */
static void test_l3_flush(void)
{
    QTestState *qts = start(NULL);

    qtest_writew(qts, L3_FLUSH_CTRL, 0x10);
    qtest_writew(qts, L3_FLUSH_CTRL, 0x11);
    g_assert_cmphex(qtest_readw(qts, L3_FLUSH_CTRL), ==, 0x11);
    g_assert_cmphex(qtest_readw(qts, L3_FLUSH_STATUS) & 0x1000, ==, 0x1000);
    qtest_writew(qts, L3_FLUSH_STATUS, 0);
    g_assert_cmphex(qtest_readw(qts, L3_FLUSH_STATUS), ==, 0x7f00);
    qtest_quit(qts);
}

/* The vendor clock driver's rate is nonzero and its change completes */
static void test_cpu_pll(void)
{
    QTestState *qts = start(NULL);
    uint32_t word = qtest_readw(qts, CPUPLL_BOOT_LO) |
                    (qtest_readw(qts, CPUPLL_BOOT_HI) & 0xff) << 16;

    g_assert_cmphex(word, ==, 0x451eb8);
    g_assert_cmphex(qtest_readw(qts, CPUPLL_POSTDIV), ==, 1);
    g_assert_cmphex(qtest_readw(qts, CPUPLL_LPF_STATUS) & 1, ==, 1);
    qtest_writew(qts, CPUPLL_LPF_STATUS, 0);
    g_assert_cmphex(qtest_readw(qts, CPUPLL_LPF_STATUS) & 1, ==, 1);
    qtest_quit(qts);
}

/* The USB PHY's calibration completes, which the vendor kernel waits on */
static void test_utmi_cal(void)
{
    QTestState *qts = start(NULL);

    qtest_writew(qts, UTMI_CAL, 0x0001);
    qtest_writew(qts, UTMI_CAL, 0x0000);
    g_assert_cmphex(qtest_readw(qts, UTMI_CAL) & 0x0002, ==, 0x0002);
    qtest_quit(qts);
}

/* PM_SLEEP reg 0x2E: the key 0x79 resets the chip, other values do not */
static void test_chip_reset(void)
{
    QTestState *qts = start(NULL);

    qtest_writew(qts, MAILBOX_0, 0x1234);
    qtest_writew(qts, PM_SLEEP_RESET, 0x00ff);
    g_assert_cmphex(qtest_readw(qts, MAILBOX_0), ==, 0x1234);
    for (int r = 0; r < 6; r++) {
        g_assert_cmphex(qtest_readw(qts, PMPOR(r)), ==, 0);
        qtest_writew(qts, PMPOR(r), 0x5a00 + r);
    }
    qtest_writeb(qts, PM_SLEEP_RESET, 0x79);
    qtest_qmp_eventwait(qts, "RESET");
    g_assert_cmphex(qtest_readw(qts, MAILBOX_0), ==, 0);
    /* The PMPOR registers survive it */
    for (int r = 0; r < 6; r++) {
        g_assert_cmphex(qtest_readw(qts, PMPOR(r)), ==, 0x5a00 + r);
    }
    qtest_quit(qts);
}

static const char *const part_names[] = {
    "ssc377", "ssc377d", "ssc377de", "ssc377qe", "ssc378de", "ssc378qe",
};

/*
 * Pad n's input is bit 0 of PADGPIO register n for pads 0 to 23 and of
 * register n + 1 for the PM pads 24 to 41; an undriven pad reads high.
 * Pads 42 to 81, registers 0x31 to 0x58, have no input line here.
 */
static void test_pads(void)
{
    for (int i = 0; i < ARRAY_SIZE(part_names); i++) {
        QTestState *qts = qtest_initf("-machine %s", part_names[i]);

        for (unsigned r = 0; r <= 0x2a; r++) {
            g_assert_cmphex(qtest_readw(qts, PADGPIO(r)) & 1, ==,
                            r != 0x18);
        }
        g_assert_cmphex(qtest_readw(qts, PADGPIO(0x2b)), ==, 0);
        /* PAD_PM_GPIO4, pad 30: the input bit ignores writes */
        qtest_writew(qts, PADGPIO(0x1f), 0x0004);
        g_assert_cmphex(qtest_readw(qts, PADGPIO(0x1f)), ==, 0x0005);
        qtest_set_irq_in(qts, "/machine/riu", "pad-in", 30, 0);
        g_assert_cmphex(qtest_readw(qts, PADGPIO(0x1f)), ==, 0x0004);
        g_assert_cmphex(qtest_readw(qts, PADGPIO(0x1e)) & 1, ==, 1);
        g_assert_cmphex(qtest_readw(qts, PADGPIO(0x20)) & 1, ==, 1);
        qtest_set_irq_in(qts, "/machine/riu", "pad-in", 30, 1);
        g_assert_cmphex(qtest_readw(qts, PADGPIO(0x1f)), ==, 0x0005);
        /* PAD_PM_LED1, pad 41 */
        qtest_set_irq_in(qts, "/machine/riu", "pad-in", 41, 0);
        g_assert_cmphex(qtest_readw(qts, PADGPIO(0x2a)) & 1, ==, 0);
        /* Pads 42 to 81: high with the output off, else the output level */
        for (unsigned r = 0x31; r <= 0x58; r++) {
            qtest_writew(qts, PADGPIO(r), 0x0004);
            g_assert_cmphex(qtest_readw(qts, PADGPIO(r)), ==, 0x0005);
            qtest_writew(qts, PADGPIO(r), 0x0002);
            g_assert_cmphex(qtest_readw(qts, PADGPIO(r)), ==, 0x0003);
            qtest_writew(qts, PADGPIO(r), 0x0001);
            g_assert_cmphex(qtest_readw(qts, PADGPIO(r)), ==, 0x0000);
        }
        g_assert_cmphex(qtest_readw(qts, PADGPIO(0x59)), ==, 0);
        qtest_quit(qts);
    }
}

/*
 * The PM ISP port answers the vendor restart's status read at once: data
 * ready, flash not busy. The restart then reaches the reset key.
 */
static void test_pm_isp(void)
{
    QTestState *qts = start(NULL);

    qtest_writew(qts, MAILBOX_0, 0x1234);
    qtest_writew(qts, PM_ISP(0x00), 0xaaaa);
    qtest_writew(qts, PM_ISP(0x01), 0x0005);
    qtest_writew(qts, PM_ISP(0x0c), 0x0001);
    g_assert_cmphex(qtest_readw(qts, PM_ISP(0x15)) & 1, ==, 1);
    g_assert_cmphex(qtest_readw(qts, PM_ISP(0x05)) & 1, ==, 0);
    qtest_writew(qts, PM_ISP(0x05), 0x0003);
    g_assert_cmphex(qtest_readw(qts, PM_ISP(0x05)), ==, 0x0002);
    g_assert_cmphex(qtest_readw(qts, PM_ISP(0x00)), ==, 0xaaaa);
    qtest_writeb(qts, PM_SLEEP_RESET, 0x79);
    qtest_qmp_eventwait(qts, "RESET");
    g_assert_cmphex(qtest_readw(qts, MAILBOX_0), ==, 0);
    g_assert_cmphex(qtest_readw(qts, PM_ISP(0x15)) & 1, ==, 1);
    qtest_quit(qts);
}

static void test_intc_reset(void)
{
    QTestState *qts = start(NULL);

    for (unsigned r = 0x40; r < 0x80; r++) {
        bool ones = r == 0x44 || r == 0x45 || (r >= 0x54 && r <= 0x57) ||
                    r == 0x64 || r == 0x65 || (r >= 0x74 && r <= 0x77);

        g_assert_cmphex(qtest_readw(qts, INTC(r)), ==, ones ? 0xffff : 0);
    }
    qtest_quit(qts);
}

/* IRQ lines pass levels through mask and polarity to SPI 32 + k */
static void test_intc_irq(void)
{
    QTestState *qts = start_gic_watch(NULL);

    /* UART0, line 34 */
    qtest_set_irq_in(qts, "/machine/intc", NULL, 34, 1);
    g_assert_false(qtest_get_irq(qts, SPI_IRQ(34)));
    qtest_writew(qts, INTC(IRQ_MASK + 2), 0xffff & ~(1 << 2));
    g_assert_true(qtest_get_irq(qts, SPI_IRQ(34)));
    qtest_set_irq_in(qts, "/machine/intc", NULL, 34, 0);
    g_assert_false(qtest_get_irq(qts, SPI_IRQ(34)));
    /* Active low: a low input drives the SPI */
    qtest_writew(qts, INTC(IRQ_POL + 2), 1 << 2);
    g_assert_true(qtest_get_irq(qts, SPI_IRQ(34)));
    qtest_writew(qts, INTC(IRQ_POL + 2), 0);
    g_assert_false(qtest_get_irq(qts, SPI_IRQ(34)));

    /* The vendor's bit-operation store: value low, changed bits high */
    qtest_set_irq_in(qts, "/machine/intc", NULL, 2, 1);
    qtest_writel(qts, INTC(IRQ_MASK), 0x0004fffb);
    g_assert_cmphex(qtest_readw(qts, INTC(IRQ_MASK)), ==, 0xfffb);
    g_assert_true(qtest_get_irq(qts, SPI_IRQ(2)));
    g_assert_false(qtest_get_irq(qts, SPI_IRQ(34)));
    qtest_quit(qts);
}

/* FIQ lines latch an edge until cleared, to SPI 160 + k */
static void test_intc_fiq(void)
{
    QTestState *qts = start_gic_watch(NULL);

    qtest_writew(qts, INTC(FIQ_MASK), 0xffff & ~(1 << 2));
    qtest_set_irq_in(qts, "/machine/intc", NULL, FIQ_INPUT(2), 1);
    qtest_set_irq_in(qts, "/machine/intc", NULL, FIQ_INPUT(2), 0);
    g_assert_true(qtest_get_irq(qts, SPI_FIQ(2)));
    g_assert_cmphex(qtest_readw(qts, INTC(FIQ_CLR)), ==, 0);
    /* Masked, the request holds but does not reach the GIC */
    qtest_writew(qts, INTC(FIQ_MASK), 0xffff);
    g_assert_false(qtest_get_irq(qts, SPI_FIQ(2)));
    qtest_writew(qts, INTC(FIQ_MASK), 0xffff & ~(1 << 2));
    g_assert_true(qtest_get_irq(qts, SPI_FIQ(2)));
    qtest_writew(qts, INTC(FIQ_CLR), 1 << 2);
    g_assert_false(qtest_get_irq(qts, SPI_FIQ(2)));

    /* Line 24 in the second register; falling edge with polarity set */
    qtest_writew(qts, INTC(FIQ_MASK + 1), 0xffff & ~(1 << 8));
    qtest_writew(qts, INTC(FIQ_POL + 1), 1 << 8);
    qtest_set_irq_in(qts, "/machine/intc", NULL, FIQ_INPUT(24), 1);
    g_assert_false(qtest_get_irq(qts, SPI_FIQ(24)));
    qtest_set_irq_in(qts, "/machine/intc", NULL, FIQ_INPUT(24), 0);
    g_assert_true(qtest_get_irq(qts, SPI_FIQ(24)));
    qtest_writew(qts, INTC(FIQ_CLR + 1), 1 << 8);
    g_assert_false(qtest_get_irq(qts, SPI_FIQ(24)));

    /* A reset drops a request that was held */
    qtest_set_irq_in(qts, "/machine/intc", NULL, FIQ_INPUT(2), 1);
    qtest_set_irq_in(qts, "/machine/intc", NULL, FIQ_INPUT(2), 0);
    g_assert_true(qtest_get_irq(qts, SPI_FIQ(2)));
    qtest_system_reset(qts);
    qtest_writew(qts, INTC(FIQ_MASK), 0xffff & ~(1 << 2));
    g_assert_false(qtest_get_irq(qts, SPI_FIQ(2)));
    qtest_quit(qts);
}

static uint32_t tmr_count(QTestState *qts, int i)
{
    uint32_t lo = qtest_readw(qts, TMR(i, TMR_CNT_L));

    return lo | qtest_readw(qts, TMR(i, TMR_CNT_H)) << 16;
}

static void test_timer_reset(void)
{
    QTestState *qts = start(NULL);

    for (int i = 0; i < 3; i++) {
        g_assert_cmphex(qtest_readw(qts, TMR(i, TMR_CTRL)), ==, 0);
        g_assert_cmphex(qtest_readw(qts, TMR(i, TMR_HIT)), ==, 0);
        g_assert_cmphex(qtest_readw(qts, TMR(i, TMR_MAX_L)), ==, 0xffff);
        g_assert_cmphex(qtest_readw(qts, TMR(i, TMR_MAX_H)), ==, 0xffff);
        g_assert_cmphex(tmr_count(qts, i), ==, 0);
        g_assert_cmphex(qtest_readw(qts, TMR(i, TMR_DIV)), ==, 0);
    }
    qtest_quit(qts);
}

/* 12 MHz, free-running, over from 0 after MAX */
static void test_timer_wrap(void)
{
    QTestState *qts = start(NULL);

    qtest_writew(qts, TMR(0, TMR_CTRL), CTRL_EN);
    qtest_clock_step(qts, MS);
    g_assert_cmpuint(tmr_count(qts, 0), ==, 12000);
    /* The read of the low half holds the high half for the next read */
    qtest_clock_step(qts, 4 * MS);
    g_assert_cmphex(qtest_readw(qts, TMR(0, TMR_CNT_L)), ==, 60000);
    qtest_clock_step(qts, MS);
    g_assert_cmphex(qtest_readw(qts, TMR(0, TMR_CNT_H)), ==, 0);
    g_assert_cmpuint(tmr_count(qts, 0), ==, 72000);

    /* MAX 11999: one hit a millisecond */
    qtest_writew(qts, TMR(1, TMR_MAX_L), 11999);
    qtest_writew(qts, TMR(1, TMR_MAX_H), 0);
    qtest_writew(qts, TMR(1, TMR_CTRL), CTRL_EN);
    qtest_clock_step(qts, MS / 2);
    g_assert_cmpuint(tmr_count(qts, 1), ==, 6000);
    g_assert_cmphex(qtest_readw(qts, TMR(1, TMR_HIT)) & 1, ==, 0);
    qtest_clock_step(qts, MS);
    g_assert_cmpuint(tmr_count(qts, 1), ==, 6000);
    g_assert_cmphex(qtest_readw(qts, TMR(1, TMR_HIT)) & 1, ==, 1);
    qtest_writew(qts, TMR(1, TMR_HIT), 1);
    g_assert_cmphex(qtest_readw(qts, TMR(1, TMR_HIT)) & 1, ==, 0);

    /* DIV 11: 1 MHz */
    qtest_writew(qts, TMR(2, TMR_DIV), 11);
    qtest_writew(qts, TMR(2, TMR_CTRL), CTRL_EN);
    qtest_clock_step(qts, MS);
    g_assert_cmpuint(tmr_count(qts, 2), ==, 1000);

    /* Stopped, the count reads 0 */
    qtest_writew(qts, TMR(0, TMR_CTRL), 0);
    g_assert_cmpuint(tmr_count(qts, 0), ==, 0);
    qtest_quit(qts);
}

/* One-shot: count to MAX and hold */
static void test_timer_oneshot(void)
{
    QTestState *qts = start(NULL);

    qtest_writew(qts, TMR(0, TMR_MAX_L), 1200);
    qtest_writew(qts, TMR(0, TMR_MAX_H), 0);
    qtest_writew(qts, TMR(0, TMR_CTRL), CTRL_TRIG);
    qtest_clock_step(qts, MS);
    g_assert_cmpuint(tmr_count(qts, 0), ==, 1200);
    g_assert_cmphex(qtest_readw(qts, TMR(0, TMR_HIT)) & 1, ==, 1);
    /* Setting EN clears TRIG and starts over */
    qtest_writew(qts, TMR(0, TMR_CTRL), CTRL_EN | CTRL_TRIG);
    g_assert_cmphex(qtest_readw(qts, TMR(0, TMR_CTRL)), ==, CTRL_EN);
    g_assert_cmphex(qtest_readw(qts, TMR(0, TMR_HIT)) & 1, ==, 0);
    qtest_quit(qts);
}

/* A hit with the interrupt enabled reaches the GIC through FIQ 0 */
static void test_timer_irq(void)
{
    QTestState *qts = start_gic_watch(NULL);

    qtest_writew(qts, INTC(FIQ_MASK), 0xffff & ~(1 << 0 | 1 << 3));
    qtest_writew(qts, TMR(0, TMR_MAX_L), 11999);
    qtest_writew(qts, TMR(0, TMR_MAX_H), 0);
    qtest_writew(qts, TMR(0, TMR_CTRL), CTRL_EN);
    qtest_clock_step(qts, 2 * MS);
    g_assert_false(qtest_get_irq(qts, SPI_FIQ(0)));

    qtest_writew(qts, TMR(0, TMR_CTRL), CTRL_EN | CTRL_INT_EN);
    qtest_clock_step(qts, MS / 2);
    g_assert_false(qtest_get_irq(qts, SPI_FIQ(0)));
    qtest_clock_step(qts, MS);
    g_assert_true(qtest_get_irq(qts, SPI_FIQ(0)));
    qtest_writew(qts, INTC(FIQ_CLR), 1 << 0);
    g_assert_false(qtest_get_irq(qts, SPI_FIQ(0)));
    qtest_clock_step(qts, MS);
    g_assert_true(qtest_get_irq(qts, SPI_FIQ(0)));

    /* TIMER2 is FIQ line 3 */
    qtest_writew(qts, TMR(2, TMR_MAX_L), 120);
    qtest_writew(qts, TMR(2, TMR_MAX_H), 0);
    qtest_writew(qts, TMR(2, TMR_CTRL), CTRL_TRIG | CTRL_INT_EN);
    qtest_clock_step(qts, MS);
    g_assert_true(qtest_get_irq(qts, SPI_FIQ(3)));
    qtest_quit(qts);
}

static uint32_t wdt_count(QTestState *qts)
{
    return qtest_readw(qts, WDT(6)) | qtest_readw(qts, WDT(7)) << 16;
}

/* The watchdog counts from its last kick and resets the chip at MAX */
static void test_wdt(void)
{
    QTestState *qts = start("-action watchdog=none");

    g_assert_cmphex(qtest_readw(qts, WDT(2)), ==, 0x0900);
    g_assert_cmphex(wdt_count(qts), ==, 0);
    /* 10 s, as the vendor driver's default */
    qtest_writew(qts, WDT(0), 1);
    qtest_writew(qts, WDT(5), 120000000 >> 16);
    qtest_writew(qts, WDT(4), 120000000 & 0xffff);
    qtest_clock_step(qts, 1000 * MS);
    g_assert_cmpuint(wdt_count(qts), ==, 12000000);
    qtest_writew(qts, WDT(0), 1);
    g_assert_cmpuint(wdt_count(qts), ==, 0);
    g_assert_cmphex(qtest_readw(qts, WDT(0)), ==, 0);
    qtest_clock_step(qts, 9000 * MS);
    g_assert_cmphex(qtest_readw(qts, WDT(2)), ==, 0x0900);
    qtest_clock_step(qts, 1001 * MS);
    g_assert_cmphex(qtest_readw(qts, WDT(2)), ==, 0x0901);

    /* Off with both halves 0 */
    qtest_writew(qts, WDT(4), 0);
    qtest_writew(qts, WDT(5), 0);
    g_assert_cmphex(wdt_count(qts), ==, 0);
    qtest_quit(qts);
}

/* 60 s, as the OEM app sets it: MAX_H, then MAX_L, as the vendor start */
static void wdt_start_60s(QTestState *qts)
{
    qtest_writew(qts, WDT(0), 1);
    qtest_writew(qts, WDT(5), 720000000 >> 16);
    qtest_writew(qts, WDT(4), 720000000 & 0xffff);
}

/*
 * The vendor stop, CLR 0 then MAX_H 0 then MAX_L 0, half a second after a
 * kick: the half-written MAX (0x5400) is below the count, and no reset
 * follows, then or later.
 */
static void test_wdt_stop(void)
{
    QTestState *qts = start("-action watchdog=none");

    wdt_start_60s(qts);
    qtest_clock_step(qts, 5000 * MS);
    qtest_writew(qts, WDT(0), 1);
    qtest_clock_step(qts, 500 * MS);
    g_assert_cmpuint(wdt_count(qts), ==, 6000000);
    qtest_writew(qts, WDT(0), 0);
    qtest_writew(qts, WDT(5), 0);
    g_assert_cmphex(qtest_readw(qts, WDT(4)), ==, 0x5400);
    qtest_clock_step(qts, 1 * MS);
    g_assert_cmphex(qtest_readw(qts, WDT(2)), ==, 0x0900);
    qtest_writew(qts, WDT(4), 0);
    g_assert_cmpuint(wdt_count(qts), ==, 0);
    qtest_clock_step(qts, 400000 * MS);
    g_assert_cmphex(qtest_readw(qts, WDT(2)), ==, 0x0900);
    qtest_quit(qts);
}

/*
 * A timeout left below the count matches once the 32-bit count wraps:
 * 2^32 + 0x5400 counts from the kick, 357.91 s
 */
static void test_wdt_below(void)
{
    QTestState *qts = start("-action watchdog=none");

    wdt_start_60s(qts);
    qtest_clock_step(qts, 1000 * MS);
    qtest_writew(qts, WDT(5), 0);
    qtest_clock_step(qts, 356000 * MS);
    g_assert_cmphex(qtest_readw(qts, WDT(2)), ==, 0x0900);
    qtest_clock_step(qts, 2000 * MS);
    g_assert_cmphex(qtest_readw(qts, WDT(2)), ==, 0x0901);
    qtest_quit(qts);
}

/* An expiry with the default action resets the machine; bit 0 survives */
static void test_wdt_expiry_reset(void)
{
    QTestState *qts = start(NULL);

    qtest_writew(qts, MAILBOX_0, 0x1234);
    wdt_start_60s(qts);
    qtest_clock_step(qts, 59999 * MS);
    g_assert_cmphex(qtest_readw(qts, MAILBOX_0), ==, 0x1234);
    qtest_clock_step(qts, 2 * MS);
    qtest_qmp_eventwait(qts, "RESET");
    g_assert_cmphex(qtest_readw(qts, MAILBOX_0), ==, 0);
    g_assert_cmphex(qtest_readw(qts, WDT(2)), ==, 0x0901);
    /* The reset stops the watchdog */
    g_assert_cmphex(qtest_readw(qts, WDT(4)), ==, 0);
    g_assert_cmphex(qtest_readw(qts, WDT(5)), ==, 0);
    qtest_quit(qts);
}

/* UART0: a 16550 with its registers 8 bytes apart */
static void test_uart_tx(void)
{
    g_autofree char *path = g_strdup_printf("%s/sigmastar-i6c-uart-%d.txt",
                                            g_get_tmp_dir(), getpid());
    g_autofree char *args = g_strdup_printf("-serial file:%s", path);
    g_autofree char *out = NULL;
    QTestState *qts = start(args);
    const char *msg = "I6C\n";
    gsize len;

    g_assert_cmphex(qtest_readl(qts, UART0 + UART_LSR) & 0x60, ==, 0x60);
    qtest_writel(qts, UART0 + UART_LCR, 0x03);
    g_assert_cmphex(qtest_readl(qts, UART0 + UART_LCR), ==, 0x03);
    for (const char *p = msg; *p; p++) {
        qtest_writel(qts, UART0 + UART_THR, *p);
    }
    /* Byte stores, as the vendor kernel makes them */
    qtest_writeb(qts, UART0 + UART_THR, '!');
    qtest_quit(qts);

    g_assert_true(g_file_get_contents(path, &out, &len, NULL));
    g_assert_cmpstr(out, ==, "I6C\n!");
    unlink(path);
}

#define URDMA0(r)           REG(0x1107, (r))
#define URDMA_CTRL_MODE     0x0002
#define URDMA_CTRL_TX_EN    0x0004
#define URDMA_TX_INTR_CLR   0x0100
#define URDMA_TX_INTR_EN    0x0200
#define URDMA_TX_PENDING    0x8000
#define RING                0x20100000      /* bus address 0x00100000 */

/* UART0's URDMA sends its ring up to tx_buf_wptr and raises IRQ line 35 */
static void test_urdma_tx(void)
{
    g_autofree char *path = g_strdup_printf("%s/sigmastar-i6c-urdma-%d.txt",
                                            g_get_tmp_dir(), getpid());
    g_autofree char *args = g_strdup_printf("-serial file:%s", path);
    g_autofree char *out = NULL;
    QTestState *qts = start_gic_watch(args);
    gsize len;

    qtest_memwrite(qts, RING, "abcdefgh", 8);
    qtest_writew(qts, INTC(IRQ_MASK + 2), 0xffff & ~(1 << 3));
    qtest_writew(qts, URDMA0(0x02), 0x0010);
    qtest_writew(qts, URDMA0(0x03), 0x0000);
    qtest_writew(qts, URDMA0(0x04), 1);         /* 8 bytes */
    qtest_writew(qts, URDMA0(0x00), URDMA_CTRL_MODE | URDMA_CTRL_TX_EN);
    qtest_writew(qts, URDMA0(0x0d), URDMA_TX_INTR_EN);

    /* First transfer after reset: indices 0 to 2 */
    qtest_writew(qts, URDMA0(0x06), 2);
    g_assert_cmphex(qtest_readw(qts, URDMA0(0x05)), ==, 2);
    g_assert_cmphex(qtest_readw(qts, URDMA0(0x0d)), ==,
                    URDMA_TX_PENDING | URDMA_TX_INTR_EN);
    g_assert_true(qtest_get_irq(qts, SPI_IRQ(35)));
    qtest_writew(qts, URDMA0(0x0d), URDMA_TX_INTR_CLR | URDMA_TX_INTR_EN);
    g_assert_false(qtest_get_irq(qts, SPI_IRQ(35)));
    /* Then from the one after rptr, around the ring: 3 to 7 and 0 to 1 */
    qtest_writew(qts, URDMA0(0x06), 1);
    g_assert_cmphex(qtest_readw(qts, URDMA0(0x05)), ==, 1);
    qtest_quit(qts);

    g_assert_true(g_file_get_contents(path, &out, &len, NULL));
    g_assert_cmpstr(out, ==, "abcdefghab");
    unlink(path);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);

    qtest_add_func("sigmastar-i6c/chip-id", test_chip_id);
    qtest_add_func("sigmastar-i6c/parts", test_parts);
    qtest_add_func("sigmastar-i6c/riu-widths", test_riu_widths);
    qtest_add_func("sigmastar-i6c/riu-w1c", test_riu_w1c);
    qtest_add_func("sigmastar-i6c/l3-flush", test_l3_flush);
    qtest_add_func("sigmastar-i6c/cpu-pll", test_cpu_pll);
    qtest_add_func("sigmastar-i6c/utmi-cal", test_utmi_cal);
    qtest_add_func("sigmastar-i6c/chip-reset", test_chip_reset);
    qtest_add_func("sigmastar-i6c/pads", test_pads);
    qtest_add_func("sigmastar-i6c/pm-isp", test_pm_isp);
    qtest_add_func("sigmastar-i6c/intc/reset", test_intc_reset);
    qtest_add_func("sigmastar-i6c/intc/irq", test_intc_irq);
    qtest_add_func("sigmastar-i6c/intc/fiq", test_intc_fiq);
    qtest_add_func("sigmastar-i6c/timer/reset", test_timer_reset);
    qtest_add_func("sigmastar-i6c/timer/wrap", test_timer_wrap);
    qtest_add_func("sigmastar-i6c/timer/oneshot", test_timer_oneshot);
    qtest_add_func("sigmastar-i6c/timer/irq", test_timer_irq);
    qtest_add_func("sigmastar-i6c/wdt", test_wdt);
    qtest_add_func("sigmastar-i6c/wdt/stop", test_wdt_stop);
    qtest_add_func("sigmastar-i6c/wdt/below", test_wdt_below);
    qtest_add_func("sigmastar-i6c/wdt/expiry-reset", test_wdt_expiry_reset);
    qtest_add_func("sigmastar-i6c/uart/tx", test_uart_tx);
    qtest_add_func("sigmastar-i6c/uart/urdma-tx", test_urdma_tx);

    return g_test_run();
}
