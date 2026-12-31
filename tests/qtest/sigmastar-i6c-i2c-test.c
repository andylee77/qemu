/*
 * QTest testcase for the SigmaStar Infinity6C's I2C masters (MIIC)
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

/*
 * MIIC1 (bank 0x1115) with a GC4653 image sensor on it, stepped as the
 * vendor driver steps it: START, the address, the register pointer, a
 * repeated START, the bytes read with the master's ACK and NACK, STOP.
 * Each step completes at once and sets the flag and its status bit; an
 * address nobody answers is NACKed; the shared line (main intc IRQ 36)
 * follows the flag while the interrupt is enabled; the reset bit ends an
 * open transfer; and the slave hears of the master's NACK.
 */

#include "qemu/osdep.h"
#include "libqtest.h"

#define RIU                 0x1F000000
#define REG(bank, r)        (RIU + (bank) * 0x200 + (r) * 4)
#define INTC_IRQ_MASK(k)    REG(0x1009, 0x54 + (k) / 16)
#define SPI_IRQ(k)          (32 + (k))
#define MIIC_LINE           36

#define MIIC(r)             REG(0x1115, (r))
#define CONFIG              0x00
#define CMD                 0x01
#define WDATA               0x02
#define RDATA               0x03
#define FLAG                0x04
#define STATUS              0x05

#define CFG_RST             0x0001
#define CFG_ENINT           0x0004
#define WDATA_NACK          0x0100
#define RDATA_TRIGGER       0x0100
#define RDATA_NACK          0x0200
#define ST_START            0x0100
#define ST_STOP             0x0200
#define ST_RECV             0x0400
#define ST_SENT             0x0800

#define GC4653_ADDR         0x29

static QTestState *i2c_start(void)
{
    QTestState *qts = qtest_init("-machine ssc377d "
                                 "-device image-sensor,model=gc4653,"
                                 "bus=i2c1");

    qtest_irq_intercept_in(qts, "/machine/gic");
    qtest_writew(qts, INTC_IRQ_MASK(MIIC_LINE),
                 0xffff & ~(1 << (MIIC_LINE % 16)));
    qtest_writew(qts, MIIC(CONFIG), CFG_RST);
    qtest_writew(qts, MIIC(CONFIG), 0);
    return qts;
}

/* One step done: its status bit with the flag; the flag cleared */
static void done(QTestState *qts, uint16_t status)
{
    g_assert_cmphex(qtest_readw(qts, MIIC(FLAG)) & 1, ==, 1);
    g_assert_cmphex(qtest_readw(qts, MIIC(STATUS)) & status, ==, status);
    qtest_writew(qts, MIIC(FLAG), 1);
    g_assert_cmphex(qtest_readw(qts, MIIC(FLAG)) & 1, ==, 0);
    g_assert_cmphex(qtest_readw(qts, MIIC(STATUS)) & 0x0f00, ==, 0);
}

static void start(QTestState *qts)
{
    qtest_writeb(qts, MIIC(CMD), 1);
    g_assert_cmphex(qtest_readw(qts, MIIC(CMD)), ==, 0);
    done(qts, ST_START);
}

static void stop(QTestState *qts)
{
    qtest_writeb(qts, MIIC(CMD) + 1, 1);
    done(qts, ST_STOP);
}

/* A byte sent; true if the slave ACKed it */
static bool miic_send(QTestState *qts, uint8_t byte)
{
    qtest_writeb(qts, MIIC(WDATA), byte);
    done(qts, ST_SENT);
    return !(qtest_readw(qts, MIIC(WDATA)) & WDATA_NACK);
}

static uint8_t miic_recv(QTestState *qts, bool last)
{
    qtest_writew(qts, MIIC(RDATA), RDATA_TRIGGER | (last ? RDATA_NACK : 0));
    done(qts, ST_RECV);
    return qtest_readw(qts, MIIC(RDATA)) & 0xff;
}

static void test_read_id(void)
{
    QTestState *qts = i2c_start();

    start(qts);
    g_assert_true(miic_send(qts, GC4653_ADDR << 1));
    g_assert_true(miic_send(qts, 0x03));
    g_assert_true(miic_send(qts, 0xf0));
    start(qts);
    g_assert_true(miic_send(qts, GC4653_ADDR << 1 | 1));
    g_assert_cmphex(miic_recv(qts, false), ==, 0x46);
    g_assert_cmphex(miic_recv(qts, true), ==, 0x53);
    stop(qts);
    qtest_quit(qts);
}

static void test_write_read(void)
{
    QTestState *qts = i2c_start();

    /* The frame length, as the driver sets it */
    start(qts);
    g_assert_true(miic_send(qts, GC4653_ADDR << 1));
    g_assert_true(miic_send(qts, 0x03));
    g_assert_true(miic_send(qts, 0x40));
    g_assert_true(miic_send(qts, 0x07));
    g_assert_true(miic_send(qts, 0x08));
    stop(qts);

    start(qts);
    g_assert_true(miic_send(qts, GC4653_ADDR << 1));
    g_assert_true(miic_send(qts, 0x03));
    g_assert_true(miic_send(qts, 0x40));
    start(qts);
    g_assert_true(miic_send(qts, GC4653_ADDR << 1 | 1));
    g_assert_cmphex(miic_recv(qts, false), ==, 0x07);
    g_assert_cmphex(miic_recv(qts, true), ==, 0x08);
    stop(qts);
    qtest_quit(qts);
}

static void test_nack(void)
{
    QTestState *qts = i2c_start();

    start(qts);
    g_assert_false(miic_send(qts, 0x30 << 1));
    stop(qts);

    /* The bus is free again: the sensor answers */
    start(qts);
    g_assert_true(miic_send(qts, GC4653_ADDR << 1));
    stop(qts);
    qtest_quit(qts);
}

static void test_irq(void)
{
    QTestState *qts = i2c_start();

    /* No interrupt until it is enabled */
    qtest_writeb(qts, MIIC(CMD), 1);
    g_assert_false(qtest_get_irq(qts, SPI_IRQ(MIIC_LINE)));
    qtest_writew(qts, MIIC(CONFIG), CFG_ENINT);
    g_assert_true(qtest_get_irq(qts, SPI_IRQ(MIIC_LINE)));
    qtest_writew(qts, MIIC(FLAG), 1);
    g_assert_false(qtest_get_irq(qts, SPI_IRQ(MIIC_LINE)));

    qtest_writeb(qts, MIIC(CMD) + 1, 1);
    g_assert_true(qtest_get_irq(qts, SPI_IRQ(MIIC_LINE)));
    qtest_writew(qts, MIIC(FLAG), 1);
    g_assert_false(qtest_get_irq(qts, SPI_IRQ(MIIC_LINE)));
    qtest_quit(qts);
}

/* The reset bit clears the status and ends the transfer that was open */
static void test_reset(void)
{
    QTestState *qts = i2c_start();

    start(qts);
    g_assert_true(miic_send(qts, GC4653_ADDR << 1));
    qtest_writeb(qts, MIIC(WDATA), 0x03);
    g_assert_cmphex(qtest_readw(qts, MIIC(STATUS)) & ST_SENT, ==, ST_SENT);
    qtest_writew(qts, MIIC(CONFIG), CFG_RST);
    g_assert_cmphex(qtest_readw(qts, MIIC(STATUS)), ==, 0);
    qtest_writew(qts, MIIC(CONFIG), 0);
    qtest_writew(qts, MIIC(FLAG), 1);

    /* With no START since, no slave takes the byte */
    g_assert_false(miic_send(qts, 0xf0));
    qtest_quit(qts);
}

/*
 * The slave is told of the master's NACK on the last byte, and only of
 * that one. The sensor does nothing with it, so this looks at the I2C
 * core's trace events
 */
static void test_recv_nack(void)
{
    g_autofree char *log = NULL, *text = NULL;
    const char *nack;
    QTestState *qts;
    int fd = g_file_open_tmp("sigmastar-i6c-i2c-XXXXXX", &log, NULL);

    g_assert_cmpint(fd, >=, 0);
    close(fd);
    qts = qtest_initf("-machine ssc377d "
                      "-device image-sensor,model=gc4653,bus=i2c1 "
                      "-trace i2c_event -trace i2c_recv -D %s", log);
    start(qts);
    g_assert_true(miic_send(qts, GC4653_ADDR << 1 | 1));
    miic_recv(qts, false);
    miic_recv(qts, true);
    stop(qts);
    qtest_quit(qts);

    g_assert_true(g_file_get_contents(log, &text, NULL, NULL));
    unlink(log);
    if (!strstr(text, "i2c_recv")) {
        g_test_skip("this build's trace events do not go to the log");
        return;
    }
    nack = strstr(text, "nack");
    g_assert_nonnull(nack);
    g_assert_true(g_strrstr(text, "nack") == nack);
    g_assert_null(strstr(nack, "i2c_recv"));
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);

    qtest_add_func("/sigmastar-i6c/i2c/read_id", test_read_id);
    qtest_add_func("/sigmastar-i6c/i2c/write_read", test_write_read);
    qtest_add_func("/sigmastar-i6c/i2c/nack", test_nack);
    qtest_add_func("/sigmastar-i6c/i2c/irq", test_irq);
    qtest_add_func("/sigmastar-i6c/i2c/reset", test_reset);
    qtest_add_func("/sigmastar-i6c/i2c/recv_nack", test_recv_nack);

    return g_test_run();
}
