/*
 * QTest testcase for the SigmaStar Infinity6C's RTC (RTCPWC)
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

/*
 * PM bank 0x0034, main intc line 8 (GIC SPI 40), no firmware, on the
 * virtual clock. Everything goes through the ISO handshake the drivers
 * use: the domain starts set from -rtc base (SW0 0xBABE, the base, the
 * counter from 0) and the counter follows the clock; the time is set
 * (base, counter reset, SW0, SW1) and read back; the ack rises on
 * ISO_TRIG and falls on ISO_EN_CLR; an alarm raises the line when the
 * counter reaches it and INT_CLR lowers it. Saved and loaded, the counter
 * goes on from where it was, and the alarm comes at its count.
 */

#include "qemu/osdep.h"
#include "libqtest.h"
#include "sigmastar-i6c-migrate.h"

#define RIU                 0x1F000000
#define REG(bank, r)        (RIU + (bank) * 0x200 + (r) * 4)
#define INTC_IRQ_MASK(k)    REG(0x1009, 0x54 + (k) / 16)
#define SPI_IRQ(k)          (32 + (k))
#define RTC_LINE            8

#define RTC(r)              REG(0x0034, (r))
#define FLAG0               0x00
#define FLAG1               0x01
#define WRDATA_L            0x04
#define WRDATA_H            0x05
#define ALARM_STS           0x08
#define RDDATA_L            0x09
#define RDDATA_H            0x0a
#define CNT_UPDATING        0x0b
#define CNT_L               0x0c
#define CNT_H               0x0d
#define CNT_RD_TRIG         0x0e
#define STATE2              0x13
#define ISO_TRIG            0x30
#define ISO_EN_ACK          0x31
#define ISO_EN_CLR          0x32
#define SW2                 0x41

#define F0_BASE_WR          0x0002
#define F0_BASE_RD          0x0004
#define F0_CNT_RST_WR       0x0008
#define F0_ALARM_WR         0x0010
#define F0_SW0_WR           0x0020
#define F0_SW1_WR           0x0040
#define F0_SW0_RD           0x0080
#define F0_SW1_RD           0x0100
#define F0_SW2_WR           0x0200
#define F1_CNT_RD           0x0001
#define F1_ALARM_RD         0x0002
#define F1_ALARM_EN         0x0004
#define F1_INT_CLR          0x0008

#define BASE_2026_12_18     1797552000u
#define SEC                 1000000000LL
#define RTC_ARGS            "-machine ssc377d " \
                            "-rtc base=2026-12-18T00:00:00,clock=vm"

static QTestState *rtc_start(void)
{
    QTestState *qts = qtest_init(RTC_ARGS);

    qtest_irq_intercept_in(qts, "/machine/gic");
    qtest_writew(qts, INTC_IRQ_MASK(RTC_LINE),
                 0xffff & ~(1 << (RTC_LINE % 16)));
    return qts;
}

/* One command: the flag set, the handshake, the flag cleared */
static void cmd(QTestState *qts, int flag_reg, uint16_t flag, uint32_t wr)
{
    qtest_writew(qts, RTC(WRDATA_L), wr);
    qtest_writew(qts, RTC(WRDATA_H), wr >> 16);
    qtest_writew(qts, RTC(flag_reg), flag);
    qtest_writew(qts, RTC(ISO_TRIG), 1);
    g_assert_cmphex(qtest_readw(qts, RTC(ISO_EN_ACK)), ==, 1);
    g_assert_cmphex(qtest_readw(qts, RTC(ISO_TRIG)), ==, 0);
    qtest_writew(qts, RTC(ISO_EN_CLR), 1);
    g_assert_cmphex(qtest_readw(qts, RTC(ISO_EN_ACK)), ==, 0);
    qtest_writew(qts, RTC(flag_reg), flag_reg == FLAG1 ?
                 qtest_readw(qts, RTC(FLAG1)) & F1_ALARM_EN : 0);
}

static uint32_t rddata(QTestState *qts, int flag_reg, uint16_t flag)
{
    cmd(qts, flag_reg, flag, 0);
    return qtest_readw(qts, RTC(RDDATA_L)) |
           qtest_readw(qts, RTC(RDDATA_H)) << 16;
}

static uint32_t counter(QTestState *qts)
{
    cmd(qts, FLAG1, F1_CNT_RD, 0);
    qtest_writew(qts, RTC(CNT_RD_TRIG), 1);
    g_assert_cmphex(qtest_readw(qts, RTC(CNT_UPDATING)), ==, 0);
    return qtest_readw(qts, RTC(CNT_L)) | qtest_readw(qts, RTC(CNT_H)) << 16;
}

static void test_time(void)
{
    QTestState *qts = rtc_start();
    uint32_t t = 0x6b24847b;

    g_assert_cmphex(qtest_readw(qts, RTC(STATE2)) & 2, ==, 2);

    /* Set from -rtc base: the drivers' marks, the base, the counter */
    g_assert_cmphex(rddata(qts, FLAG0, F0_SW0_RD), ==, 0xbabe);
    g_assert_cmphex(rddata(qts, FLAG0, F0_BASE_RD), ==, BASE_2026_12_18);
    g_assert_cmphex(rddata(qts, FLAG0, F0_SW1_RD), ==,
                    BASE_2026_12_18 & 0xffff);
    g_assert_cmpuint(counter(qts), ==, 0);
    qtest_clock_step(qts, 5 * SEC);
    g_assert_cmpuint(counter(qts), ==, 5);

    /* Set the time as the drivers do, then read it back */
    cmd(qts, FLAG0, F0_BASE_WR, t);
    cmd(qts, FLAG0, F0_CNT_RST_WR, 0);
    cmd(qts, FLAG0, F0_SW0_WR, 0xbabe);
    cmd(qts, FLAG0, F0_SW1_WR, t & 0xffff);
    g_assert_cmphex(rddata(qts, FLAG0, F0_BASE_RD), ==, t);
    g_assert_cmphex(rddata(qts, FLAG0, F0_SW1_RD), ==, t & 0xffff);
    g_assert_cmpuint(counter(qts), ==, 0);
    qtest_clock_step(qts, 3 * SEC);
    g_assert_cmpuint(counter(qts), ==, 3);

    /* SW2 reads back without a command */
    cmd(qts, FLAG0, F0_SW2_WR, 0x1234);
    g_assert_cmphex(qtest_readw(qts, RTC(SW2)), ==, 0x1234);

    /* A chip reset leaves the domain running */
    qtest_system_reset(qts);
    g_assert_cmphex(rddata(qts, FLAG0, F0_BASE_RD), ==, t);
    g_assert_cmpuint(counter(qts), ==, 3);
    qtest_quit(qts);
}

static void test_alarm(void)
{
    QTestState *qts = rtc_start();
    uint32_t now;

    qtest_clock_step(qts, 10 * SEC);
    now = counter(qts);
    cmd(qts, FLAG0, F0_ALARM_WR, now + 2);
    g_assert_cmphex(rddata(qts, FLAG1, F1_ALARM_RD), ==, now + 2);
    cmd(qts, FLAG1, F1_ALARM_EN, 0);
    g_assert_cmphex(qtest_readw(qts, RTC(ALARM_STS)), ==, 1);

    qtest_clock_step(qts, SEC);
    g_assert_false(qtest_get_irq(qts, SPI_IRQ(RTC_LINE)));
    qtest_clock_step(qts, SEC);
    g_assert_true(qtest_get_irq(qts, SPI_IRQ(RTC_LINE)));
    g_assert_cmphex(qtest_readw(qts, RTC(ALARM_STS)), ==, 3);

    cmd(qts, FLAG1, F1_ALARM_EN | F1_INT_CLR, 0);
    g_assert_false(qtest_get_irq(qts, SPI_IRQ(RTC_LINE)));
    g_assert_cmphex(qtest_readw(qts, RTC(ALARM_STS)), ==, 1);

    /* An alarm already past does not fire */
    cmd(qts, FLAG0, F0_ALARM_WR, now);
    qtest_clock_step(qts, 5 * SEC);
    g_assert_false(qtest_get_irq(qts, SPI_IRQ(RTC_LINE)));
    qtest_quit(qts);
}

static void test_migrate(void)
{
    QTestState *qts = rtc_start();

    cmd(qts, FLAG0, F0_BASE_WR, 0x6b24847b);
    qtest_clock_step(qts, 100 * SEC);
    cmd(qts, FLAG0, F0_ALARM_WR, 130);
    cmd(qts, FLAG1, F1_ALARM_EN, 0);

    /* The new machine's clock is at 0 */
    qts = i6c_migrate(qts, RTC_ARGS);
    qtest_irq_intercept_in(qts, "/machine/gic");
    g_assert_cmpuint(counter(qts), ==, 100);
    g_assert_cmphex(rddata(qts, FLAG0, F0_BASE_RD), ==, 0x6b24847b);
    cmd(qts, FLAG1, F1_ALARM_EN, 0);
    qtest_clock_step(qts, 29 * SEC);
    g_assert_cmpuint(counter(qts), ==, 129);
    cmd(qts, FLAG1, F1_ALARM_EN, 0);
    g_assert_false(qtest_get_irq(qts, SPI_IRQ(RTC_LINE)));
    qtest_clock_step(qts, SEC);
    g_assert_true(qtest_get_irq(qts, SPI_IRQ(RTC_LINE)));
    qtest_quit(qts);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);

    qtest_add_func("sigmastar-i6c/rtc/time", test_time);
    qtest_add_func("sigmastar-i6c/rtc/alarm", test_alarm);
    qtest_add_func("sigmastar-i6c/rtc/migrate", test_migrate);
    return g_test_run();
}
