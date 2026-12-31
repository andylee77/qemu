/*
 * QTest testcase for the SigmaStar Infinity6C's UART0
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

/*
 * UART0 on a socket, no firmware. In PIO mode a byte from the line shows
 * in LSR, RFL and RBR and raises the UART's interrupt (main intc line 34,
 * GIC SPI 66) when IER asks for it, with the RX data or the character
 * timeout indication in IIR; at the RX trigger the line waits for a
 * read. Bytes the line does not take show in TFL and USR. In URDMA mode
 * the received bytes go to the RX ring instead: rx_buf_wptr names the last
 * one, the ring wraps, and the timeout and threshold interrupts (line 35,
 * SPI 67) set and clear.
 */

#include "qemu/osdep.h"
#include "qemu/sockets.h"
#include "qapi/error.h"
#include "libqtest.h"

#define RIU                 0x1F000000
#define REG(bank, r)        (RIU + (bank) * 0x200 + (r) * 4)

#define INTC_IRQ_MASK(k)    REG(0x1009, 0x54 + (k) / 16)
#define SPI_IRQ(k)          (32 + (k))
#define UART_LINE           34
#define URDMA_LINE          35

#define UART0               0x1F221000
#define UART_RBR            0x00
#define UART_THR            0x00
#define UART_IER            0x08
#define UART_IIR            0x10
#define UART_FCR            0x10
#define UART_LCR            0x18
#define UART_LSR            0x28
#define UART_USR            0x38
#define UART_TFL            0x40
#define UART_RFL            0x48
#define USR_TFNF            0x02
#define USR_TFE             0x04
#define IER_RDI             0x01
#define LSR_DR              0x01
#define IIR_ID              0x0f
#define IIR_RX_DATA         0x04
#define IIR_RX_TIMEOUT      0x0c
#define IIR_NONE            0x01

#define URDMA0(r)           REG(0x1107, (r))
#define URDMA_CTRL          0x00
#define URDMA_THRESHOLD     0x01
#define URDMA_RX_BASE_H     0x08
#define URDMA_RX_BASE_L     0x09
#define URDMA_RX_SIZE       0x0a
#define URDMA_RX_WPTR       0x0b
#define URDMA_RX_TIMEOUT    0x0c
#define URDMA_INTR          0x0d
#define CTRL_MODE           0x0002
#define CTRL_RX_EN          0x0008
#define CTRL_RX_SW_RST      0x0080
#define INTR_RX_CLR         0x0001
#define INTR_TO_EN          0x0002
#define INTR_TH_EN          0x0004
#define INTR_TO             0x0010
#define INTR_TH             0x0020
#define INTR_RX_PENDING     0x0080
#define RING                0x20100000      /* bus address 0x00100000 */

#define MS                  1000000LL

typedef struct {
    QTestState *qts;
    char *path;
    int fd;
} Line;

static void line_open(Line *l)
{
    l->path = g_strdup_printf("%s/sigmastar-i6c-uart-%d.sock",
                              g_get_tmp_dir(), getpid());
    l->qts = qtest_initf("-machine ssc377d "
                         "-chardev socket,id=s0,path=%s,server=on,wait=off "
                         "-serial chardev:s0", l->path);
    l->fd = unix_connect(l->path, &error_abort);
    qtest_irq_intercept_in(l->qts, "/machine/gic");
}

static void line_close(Line *l)
{
    close(l->fd);
    unlink(l->path);
    g_free(l->path);
    qtest_quit(l->qts);
}

static void line_send(Line *l, const char *text)
{
    size_t len = strlen(text);

    g_assert_cmpint(write(l->fd, text, len), ==, len);
}

/* Wait for QEMU to take the line's bytes: until @addr's 16 bits match */
static void wait_reg(Line *l, uint64_t addr, uint16_t mask, uint16_t want)
{
    for (int i = 0; i < 5000; i++) {
        if ((qtest_readw(l->qts, addr) & mask) == want) {
            return;
        }
        g_usleep(1000);
    }
    g_assert_cmphex(qtest_readw(l->qts, addr) & mask, ==, want);
}

/* PIO: the bytes in the RX FIFO, with the RX data interrupt */
static void test_pio_rx(void)
{
    Line l;

    line_open(&l);
    qtest_writew(l.qts, INTC_IRQ_MASK(UART_LINE),
                 0xffff & ~(1 << (UART_LINE % 16)));
    qtest_writel(l.qts, UART0 + UART_LCR, 0x03);
    qtest_writel(l.qts, UART0 + UART_FCR, 0x07);   /* trigger: 1 byte */
    g_assert_cmphex(qtest_readl(l.qts, UART0 + UART_IIR) & IIR_ID, ==,
                    IIR_NONE);

    /*
     * With IER clear the byte waits and the line stays low. At the RX
     * trigger the core takes no more from the line until it is read.
     */
    line_send(&l, "ok");
    wait_reg(&l, UART0 + UART_LSR, LSR_DR, LSR_DR);
    g_assert_cmphex(qtest_readl(l.qts, UART0 + UART_RFL), ==, 1);
    g_assert_false(qtest_get_irq(l.qts, SPI_IRQ(UART_LINE)));

    qtest_writel(l.qts, UART0 + UART_IER, IER_RDI);
    g_assert_true(qtest_get_irq(l.qts, SPI_IRQ(UART_LINE)));
    g_assert_cmphex(qtest_readl(l.qts, UART0 + UART_IIR) & IIR_ID, ==,
                    IIR_RX_DATA);
    g_assert_cmphex(qtest_readl(l.qts, UART0 + UART_RBR), ==, 'o');
    /* The read lets the second byte in, with its interrupt */
    wait_reg(&l, UART0 + UART_RFL, 0xff, 1);
    g_assert_true(qtest_get_irq(l.qts, SPI_IRQ(UART_LINE)));
    g_assert_cmphex(qtest_readl(l.qts, UART0 + UART_RBR), ==, 'k');
    g_assert_cmphex(qtest_readl(l.qts, UART0 + UART_LSR) & LSR_DR, ==, 0);
    g_assert_cmphex(qtest_readl(l.qts, UART0 + UART_RFL), ==, 0);
    g_assert_false(qtest_get_irq(l.qts, SPI_IRQ(UART_LINE)));

    /* Under the RX trigger, the character timeout reports the byte */
    qtest_writel(l.qts, UART0 + UART_FCR, 0x47);
    line_send(&l, "x");
    wait_reg(&l, UART0 + UART_RFL, 0xff, 1);
    g_assert_false(qtest_get_irq(l.qts, SPI_IRQ(UART_LINE)));
    qtest_clock_step(l.qts, 10 * MS);
    g_assert_true(qtest_get_irq(l.qts, SPI_IRQ(UART_LINE)));
    g_assert_cmphex(qtest_readl(l.qts, UART0 + UART_IIR) & IIR_ID, ==,
                    IIR_RX_TIMEOUT);
    g_assert_cmphex(qtest_readl(l.qts, UART0 + UART_RBR), ==, 'x');
    g_assert_false(qtest_get_irq(l.qts, SPI_IRQ(UART_LINE)));
    line_close(&l);
}

static void urdma_rx_setup(Line *l, uint16_t threshold)
{
    qtest_writew(l->qts, INTC_IRQ_MASK(URDMA_LINE),
                 0xffff & ~(1 << (URDMA_LINE % 16)));
    qtest_writew(l->qts, URDMA0(URDMA_CTRL), CTRL_MODE | CTRL_RX_SW_RST);
    qtest_writew(l->qts, URDMA0(URDMA_CTRL), CTRL_MODE);
    qtest_writew(l->qts, URDMA0(URDMA_RX_BASE_H), 0x0010);
    qtest_writew(l->qts, URDMA0(URDMA_RX_BASE_L), 0x0000);
    qtest_writew(l->qts, URDMA0(URDMA_RX_SIZE), 1);      /* 8 bytes */
    qtest_writew(l->qts, URDMA0(URDMA_THRESHOLD), threshold);
    qtest_writew(l->qts, URDMA0(URDMA_RX_TIMEOUT), 0xf);
    qtest_writew(l->qts, URDMA0(URDMA_INTR), INTR_TO_EN | INTR_TH_EN);
    qtest_writew(l->qts, URDMA0(URDMA_CTRL), CTRL_MODE | CTRL_RX_EN);
}

static void urdma_rx_clear(Line *l)
{
    qtest_writew(l->qts, URDMA0(URDMA_INTR),
                 INTR_RX_CLR | INTR_TO_EN | INTR_TH_EN);
    g_assert_cmphex(qtest_readw(l->qts, URDMA0(URDMA_INTR)), ==,
                    INTR_TO_EN | INTR_TH_EN);
    g_assert_false(qtest_get_irq(l->qts, SPI_IRQ(URDMA_LINE)));
}

/* URDMA: the bytes land in the ring, with the timeout interrupt */
static void test_urdma_rx(void)
{
    char ring[8];
    Line l;

    line_open(&l);
    urdma_rx_setup(&l, 0x500);

    line_send(&l, "abc");
    wait_reg(&l, URDMA0(URDMA_RX_WPTR), 0xffff, 2);
    qtest_memread(l.qts, RING, ring, 3);
    g_assert_cmpmem(ring, 3, "abc", 3);
    /* The UART core sees nothing */
    g_assert_cmphex(qtest_readl(l.qts, UART0 + UART_LSR) & LSR_DR, ==, 0);

    /*
     * The line goes idle: the timeout interrupt, after rx_timeout + 1
     * character times (no divisor set: 9600 baud, about 17 ms)
     */
    g_assert_false(qtest_get_irq(l.qts, SPI_IRQ(URDMA_LINE)));
    qtest_clock_step(l.qts, 10 * MS);
    g_assert_false(qtest_get_irq(l.qts, SPI_IRQ(URDMA_LINE)));
    qtest_clock_step(l.qts, 10 * MS);
    g_assert_cmphex(qtest_readw(l.qts, URDMA0(URDMA_INTR)), ==,
                    INTR_RX_PENDING | INTR_TO | INTR_TO_EN | INTR_TH_EN);
    g_assert_true(qtest_get_irq(l.qts, SPI_IRQ(URDMA_LINE)));
    urdma_rx_clear(&l);

    /* Around the ring: indices 3 to 7, then 0 and 1 */
    line_send(&l, "defghij");
    wait_reg(&l, URDMA0(URDMA_RX_WPTR), 0xffff, 1);
    qtest_memread(l.qts, RING, ring, 8);
    g_assert_cmpmem(ring, 8, "ijcdefgh", 8);
    line_close(&l);
}

/* The threshold interrupt, and input held while RX is off */
static void test_urdma_threshold(void)
{
    char ring[8];
    Line l;

    line_open(&l);
    urdma_rx_setup(&l, 4);

    line_send(&l, "1234");
    wait_reg(&l, URDMA0(URDMA_RX_WPTR), 0xffff, 3);
    g_assert_cmphex(qtest_readw(l.qts, URDMA0(URDMA_INTR)) &
                    (INTR_RX_PENDING | INTR_TH), ==,
                    INTR_RX_PENDING | INTR_TH);
    g_assert_true(qtest_get_irq(l.qts, SPI_IRQ(URDMA_LINE)));
    qtest_clock_step(l.qts, 100 * MS);
    urdma_rx_clear(&l);

    /* URDMA mode with RX off: the byte waits on the line */
    qtest_writew(l.qts, URDMA0(URDMA_CTRL), CTRL_MODE);
    line_send(&l, "5");
    for (int i = 0; i < 50; i++) {
        g_usleep(1000);
        g_assert_cmphex(qtest_readw(l.qts, URDMA0(URDMA_RX_WPTR)), ==, 3);
    }
    g_assert_cmphex(qtest_readl(l.qts, UART0 + UART_LSR) & LSR_DR, ==, 0);
    qtest_writew(l.qts, URDMA0(URDMA_CTRL), CTRL_MODE | CTRL_RX_EN);
    wait_reg(&l, URDMA0(URDMA_RX_WPTR), 0xffff, 4);
    qtest_memread(l.qts, RING + 4, ring, 1);
    g_assert_cmphex(ring[0], ==, '5');
    /* One byte since the clear: the threshold is four from there */
    g_assert_cmphex(qtest_readw(l.qts, URDMA0(URDMA_INTR)) & INTR_TH, ==, 0);
    line_send(&l, "678");
    wait_reg(&l, URDMA0(URDMA_RX_WPTR), 0xffff, 7);
    g_assert_cmphex(qtest_readw(l.qts, URDMA0(URDMA_INTR)) & INTR_TH, ==,
                    INTR_TH);

    /* Out of URDMA mode the UART core takes the input again */
    qtest_writew(l.qts, URDMA0(URDMA_CTRL), 0);
    qtest_writel(l.qts, UART0 + UART_FCR, 0x07);
    line_send(&l, "9");
    wait_reg(&l, UART0 + UART_LSR, LSR_DR, LSR_DR);
    g_assert_cmphex(qtest_readl(l.qts, UART0 + UART_RBR), ==, '9');
    g_assert_cmphex(qtest_readw(l.qts, URDMA0(URDMA_RX_WPTR)), ==, 7);
    line_close(&l);
}

#ifndef _WIN32
/*
 * PIO transmit: with a line that takes no more, the bytes wait in the TX
 * FIFO, TFL counts them and USR's FIFO empty bit is 0; read, the line
 * takes them and both say empty again
 */
static void test_pio_tx(void)
{
    int fd[2], buf = 4096;
    unsigned sent = 0, got = 0, tfl;
    QTestState *qts;
    uint8_t b[4096];

    g_assert_cmpint(socketpair(PF_UNIX, SOCK_STREAM, 0, fd), ==, 0);
    g_assert_cmpint(setsockopt(fd[1], SOL_SOCKET, SO_SNDBUF, &buf,
                               sizeof(buf)), ==, 0);
    qts = qtest_initf("-machine ssc377d -chardev socket,id=s0,fd=%d "
                      "-serial chardev:s0", fd[1]);
    close(fd[1]);
    qtest_writel(qts, UART0 + UART_LCR, 0x03);
    qtest_writel(qts, UART0 + UART_FCR, 0x01);
    g_assert_cmphex(qtest_readl(qts, UART0 + UART_USR), ==,
                    USR_TFNF | USR_TFE);
    g_assert_cmpuint(qtest_readl(qts, UART0 + UART_TFL), ==, 0);

    /* One byte is held by the core; the next ones stay in the FIFO */
    while (!qtest_readl(qts, UART0 + UART_TFL)) {
        qtest_writel(qts, UART0 + UART_THR, sent++ & 0xff);
        g_assert_cmpuint(sent, <, 1 << 20);
    }
    for (int i = 0; i < 4; i++) {
        qtest_writel(qts, UART0 + UART_THR, sent++ & 0xff);
    }
    tfl = qtest_readl(qts, UART0 + UART_TFL);
    g_assert_cmpuint(tfl, ==, 5);
    g_assert_cmphex(qtest_readl(qts, UART0 + UART_USR), ==, USR_TFNF);
    while (tfl++ < 16) {
        qtest_writel(qts, UART0 + UART_THR, sent++ & 0xff);
    }
    g_assert_cmpuint(qtest_readl(qts, UART0 + UART_TFL), ==, 16);
    g_assert_cmphex(qtest_readl(qts, UART0 + UART_USR), ==, 0);

    while (got < sent) {
        ssize_t n = read(fd[0], b, sizeof(b));

        g_assert_cmpint(n, >, 0);
        for (ssize_t i = 0; i < n; i++) {
            g_assert_cmphex(b[i], ==, (got + i) & 0xff);
        }
        got += n;
    }
    g_assert_cmpuint(qtest_readl(qts, UART0 + UART_TFL), ==, 0);
    g_assert_cmphex(qtest_readl(qts, UART0 + UART_USR), ==,
                    USR_TFNF | USR_TFE);
    qtest_quit(qts);
    close(fd[0]);
}
#endif

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);

    qtest_add_func("sigmastar-i6c/uart/pio-rx", test_pio_rx);
#ifndef _WIN32
    qtest_add_func("sigmastar-i6c/uart/pio-tx", test_pio_tx);
#endif
    qtest_add_func("sigmastar-i6c/uart/urdma-rx", test_urdma_rx);
    qtest_add_func("sigmastar-i6c/uart/urdma-threshold",
                   test_urdma_threshold);

    return g_test_run();
}
