/*
 * QTest testcase for the SigmaStar Infinity6C's EMAC and PHY
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

/*
 * The EMAC on a stream socket, no firmware. The PHY's link bits read the
 * same over MAN frames and through its own registers; a frame sent from
 * a DRAM buffer leaves on the socket with TCOM; a frame from the socket
 * lands in the RX ring with its FCS, its descriptor done, RCOM and the
 * interrupt (main intc line 19, GIC SPI 51); a frame with no free
 * descriptor gives RBNA; the RX-delay interrupt raises the line with
 * every ISR bit masked, and frames wait while it is in use and off; a
 * byte read clears the byte it returns alone; and a frame to another
 * station is dropped, unless CFG takes them all.
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/iov.h"
#include <glib/gstdio.h>
#include "libqtest.h"

#define RIU                 0x1F000000
#define REG(bank, r)        (RIU + (bank) * 0x200 + (r) * 4)
#define INTC_IRQ_MASK(k)    REG(0x1009, 0x54 + (k) / 16)
#define SPI_IRQ(k)          (32 + (k))
#define EMAC_LINE           19

/* Register X: the 32-bit view at 2X, the RIU view's halves at 2X, 2X + 4 */
#define X32(x)              (0x1F343C00 + 2 * (x))
#define RIU_LO(x)           (0x1F2A2000 + 2 * (x))
#define RIU_HI(x)           (0x1F2A2000 + 2 * (x) + 4)
#define PHY(n)              (0x1F2A3000 + 4 * (n))

#define EMAC_CTL            0x00
#define EMAC_CFG            0x04
#define EMAC_SR             0x08
#define EMAC_TAR            0x0c
#define EMAC_TCR            0x10
#define EMAC_TSR            0x14
#define EMAC_RBQP           0x18
#define EMAC_RSR            0x20
#define EMAC_ISR            0x24
#define EMAC_IER            0x28
#define EMAC_IDR            0x2c
#define EMAC_IMR            0x30
#define EMAC_MAN            0x34
#define EMAC_SA1L           0x98
#define EMAC_SA1H           0x9c
#define EMAC_J104           0x104
#define EMAC_J108           0x108

#define CTL_RE              0x04
#define CTL_TE              0x08
#define CFG_CAF             0x10
#define SR_IDLE             0x04
#define TSR_COMP            0x20
#define RSR_REC             0x02
#define RSR_BNA             0x08
#define INT_RCOM            0x02
#define INT_RBNA            0x04
#define INT_TCOM            0x80
#define J104_RX_DELAY       0x80
#define J104_HI_ONE_FRAME   0x01
#define J108_PENDING        0x8000

#define MAN_READ(phy, reg)  (0x60020000 | (phy) << 23 | (reg) << 18)
#define MAN_WRITE(phy, reg, v) (0x50020000 | (phy) << 23 | (reg) << 18 | (v))

#define DRAM                0x20000000
#define TX_BUF              0x00200000      /* bus addresses */
#define RX_RING             0x00300000
#define RX_BUF(i)           (0x00310000 + (i) * 0x600)
#define DESC_DONE           0x01
#define DESC_WRAP           0x02
#define RXS_LEN             0x7ff
#define RXS_BROADCAST       0x80000000u
#define RXS_UNICAST         0x20000000u

typedef struct {
    QTestState *qts;
    int fd[2];
} Net;

static void net_open_args(Net *n, const char *args)
{
    g_assert_cmpint(socketpair(PF_UNIX, SOCK_STREAM, 0, n->fd), ==, 0);
    n->qts = qtest_initf("-machine ssc377d -nic socket,fd=%d %s", n->fd[1],
                         args);
    qtest_irq_intercept_in(n->qts, "/machine/gic");
    qtest_writew(n->qts, INTC_IRQ_MASK(EMAC_LINE),
                 0xffff & ~(1 << (EMAC_LINE % 16)));
}

static void net_open(Net *n)
{
    net_open_args(n, "");
}

static void net_close(Net *n)
{
    close(n->fd[0]);
    close(n->fd[1]);
    qtest_quit(n->qts);
}

static uint32_t emac_read(Net *n, unsigned x)
{
    return qtest_readl(n->qts, X32(x));
}

static void emac_write(Net *n, unsigned x, uint32_t v)
{
    qtest_writel(n->qts, X32(x), v);
}

static bool emac_irq(Net *n)
{
    return qtest_get_irq(n->qts, SPI_IRQ(EMAC_LINE));
}

/* The PHY: link bits over MAN and in its registers; no other address */
static void test_phy(void)
{
    Net n;
    uint32_t man;

    net_open(&n);
    g_assert_cmphex(emac_read(&n, EMAC_SR) & SR_IDLE, ==, SR_IDLE);

    emac_write(&n, EMAC_MAN, MAN_READ(0, 1));
    man = emac_read(&n, EMAC_MAN);
    g_assert_cmphex(man & 0xffff, ==, 0x78ed);
    g_assert_cmphex(man >> 16, ==, 0x6006);
    g_assert_cmphex(qtest_readw(n.qts, PHY(1)), ==, 0x78ed);
    emac_write(&n, EMAC_MAN, MAN_READ(0, 5));
    g_assert_cmphex(emac_read(&n, EMAC_MAN) & 0xffff, ==, 0xc5e1);
    emac_write(&n, EMAC_MAN, MAN_READ(0, 0));
    g_assert_cmphex(emac_read(&n, EMAC_MAN) & 0xffff, ==, 0x3100);

    /* A restart of negotiation ends at once; a write reads back */
    emac_write(&n, EMAC_MAN, MAN_WRITE(0, 0, 0x3300));
    g_assert_cmphex(qtest_readw(n.qts, PHY(0)), ==, 0x3100);
    qtest_writew(n.qts, PHY(4), 0x01e1);
    emac_write(&n, EMAC_MAN, MAN_READ(0, 4));
    g_assert_cmphex(emac_read(&n, EMAC_MAN) & 0xffff, ==, 0x01e1);

    /* The same frame through the RIU view's halves */
    qtest_writew(n.qts, RIU_LO(EMAC_MAN), 0);
    qtest_writew(n.qts, RIU_HI(EMAC_MAN), MAN_READ(0, 1) >> 16);
    g_assert_cmphex(qtest_readw(n.qts, RIU_LO(EMAC_MAN)), ==, 0x78ed);

    emac_write(&n, EMAC_MAN, MAN_READ(1, 1));
    g_assert_cmphex(emac_read(&n, EMAC_MAN) & 0xffff, ==, 0xffff);
    net_close(&n);
}

/* TX: the frame at TAR leaves on the line, less its FCS with NCRC */
static void test_tx(void)
{
    uint8_t frame[64], got[64];
    uint32_t len;
    Net n;

    net_open(&n);
    for (int i = 0; i < sizeof(frame); i++) {
        frame[i] = i;
    }
    qtest_memwrite(n.qts, DRAM + TX_BUF, frame, sizeof(frame));
    emac_write(&n, EMAC_IER, INT_TCOM);
    emac_write(&n, EMAC_CTL, CTL_TE);
    g_assert_false(emac_irq(&n));
    emac_write(&n, EMAC_TAR, TX_BUF);
    emac_write(&n, EMAC_TCR, sizeof(frame) | 0x8000);

    g_assert_cmpint(recv(n.fd[0], &len, 4, 0), ==, 4);
    g_assert_cmpint(ntohl(len), ==, sizeof(frame) - 4);
    g_assert_cmpint(recv(n.fd[0], got, sizeof(frame) - 4, 0), ==,
                    sizeof(frame) - 4);
    g_assert_cmpmem(got, sizeof(frame) - 4, frame, sizeof(frame) - 4);

    g_assert_true(emac_irq(&n));
    g_assert_cmphex(emac_read(&n, EMAC_TSR) & TSR_COMP, ==, TSR_COMP);
    g_assert_cmphex(emac_read(&n, EMAC_ISR), ==, INT_TCOM);
    g_assert_false(emac_irq(&n));
    g_assert_cmphex(emac_read(&n, EMAC_ISR), ==, 0);
    net_close(&n);
}

/* The Ethernet FCS, sent low byte first */
static uint32_t fcs(const uint8_t *p, size_t len)
{
    uint32_t c = 0xffffffff;

    while (len--) {
        c ^= *p++;
        for (int i = 0; i < 8; i++) {
            c = c >> 1 ^ (c & 1 ? 0xedb88320 : 0);
        }
    }
    return ~c;
}

static void line_send(Net *n, const uint8_t *frame, uint32_t len)
{
    uint32_t be = htonl(len);
    struct iovec iov[] = {
        { .iov_base = &be, .iov_len = sizeof(be) },
        { .iov_base = (void *)frame, .iov_len = len },
    };

    g_assert_cmpint(iov_send(n->fd[0], iov, 2, 0, sizeof(be) + len), ==,
                    sizeof(be) + len);
}

static uint32_t desc_word(Net *n, int i, int w)
{
    return qtest_readl(n->qts, DRAM + RX_RING + 8 * i + 4 * w);
}

/* Wait for the main loop to deliver the frame */
static void wait_desc_done(Net *n, int i)
{
    for (int t = 0; t < 5000 && !(desc_word(n, i, 0) & DESC_DONE); t++) {
        g_usleep(1000);
    }
    g_assert_cmphex(desc_word(n, i, 0) & DESC_DONE, ==, DESC_DONE);
}

static void rx_ring_setup(Net *n)
{
    qtest_writel(n->qts, DRAM + RX_RING, RX_BUF(0));
    qtest_writel(n->qts, DRAM + RX_RING + 8, RX_BUF(1) | DESC_WRAP);
    /* RBQP through the RIU view's two halves */
    qtest_writew(n->qts, RIU_LO(EMAC_RBQP), RX_RING & 0xffff);
    qtest_writew(n->qts, RIU_HI(EMAC_RBQP), RX_RING >> 16);
    g_assert_cmphex(emac_read(n, EMAC_RBQP), ==, RX_RING);
    emac_write(n, EMAC_IER, INT_RCOM | INT_RBNA);
    emac_write(n, EMAC_CTL, CTL_RE);
}

/* RX: a broadcast and a unicast frame into the ring, then no room */
static void test_rx(void)
{
    uint8_t frame[100], got[104];
    uint32_t sa1l, sa1h, status;
    Net n;

    net_open(&n);
    rx_ring_setup(&n);
    memset(frame, 0xff, 6);
    for (int i = 6; i < sizeof(frame); i++) {
        frame[i] = i;
    }

    line_send(&n, frame, sizeof(frame));
    wait_desc_done(&n, 0);
    status = desc_word(&n, 0, 1);
    g_assert_cmpint(status & RXS_LEN, ==, sizeof(frame) + 4);
    g_assert_cmphex(status & RXS_BROADCAST, ==, RXS_BROADCAST);
    qtest_memread(n.qts, DRAM + RX_BUF(0), got, sizeof(got));
    g_assert_cmpmem(got, sizeof(frame), frame, sizeof(frame));
    g_assert_cmphex(ldl_le_p(got + sizeof(frame)), ==,
                    fcs(frame, sizeof(frame)));
    g_assert_true(emac_irq(&n));
    g_assert_cmphex(emac_read(&n, EMAC_RSR) & RSR_REC, ==, RSR_REC);
    g_assert_cmphex(emac_read(&n, EMAC_ISR), ==, INT_RCOM);
    g_assert_false(emac_irq(&n));

    /* To the station address the NIC was given */
    sa1l = emac_read(&n, EMAC_SA1L);
    sa1h = emac_read(&n, EMAC_SA1H);
    stl_le_p(frame, sa1l);
    stw_le_p(frame + 4, sa1h);
    g_assert_cmphex(frame[0], ==, 0x52);
    line_send(&n, frame, sizeof(frame));
    wait_desc_done(&n, 1);
    g_assert_cmphex(desc_word(&n, 1, 0), ==,
                    RX_BUF(1) | DESC_WRAP | DESC_DONE);
    g_assert_cmphex(desc_word(&n, 1, 1) & RXS_UNICAST, ==, RXS_UNICAST);
    g_assert_cmphex(emac_read(&n, EMAC_ISR), ==, INT_RCOM);

    /* The ring wrapped to descriptor 0, still software's */
    line_send(&n, frame, sizeof(frame));
    for (int t = 0; t < 5000 && !emac_irq(&n); t++) {
        g_usleep(1000);
    }
    g_assert_cmphex(emac_read(&n, EMAC_ISR), ==, INT_RBNA);
    g_assert_cmphex(emac_read(&n, EMAC_RSR) & RSR_BNA, ==, RSR_BNA);
    emac_write(&n, EMAC_RSR, RSR_BNA | RSR_REC);
    g_assert_cmphex(emac_read(&n, EMAC_RSR), ==, 0);
    net_close(&n);
}

/* The RX-delay interrupt: the line with every ISR bit masked */
static void test_rx_delay(void)
{
    uint8_t frame[60];
    Net n;

    net_open(&n);
    rx_ring_setup(&n);
    emac_write(&n, EMAC_IDR, 0xffffffff);
    g_assert_cmphex(emac_read(&n, EMAC_IMR), ==, 0xffffffff);
    /* JULIAN is reached through the RIU view only */
    qtest_writew(n.qts, RIU_LO(EMAC_J104), J104_RX_DELAY);

    memset(frame, 0xff, sizeof(frame));
    line_send(&n, frame, sizeof(frame));
    wait_desc_done(&n, 0);
    g_assert_true(emac_irq(&n));
    g_assert_cmphex(qtest_readw(n.qts, RIU_LO(EMAC_J108)), ==,
                    J108_PENDING | 1);
    g_assert_false(emac_irq(&n));
    g_assert_cmphex(qtest_readw(n.qts, RIU_LO(EMAC_J108)), ==, 0);
    net_close(&n);
}

static void assert_held(Net *n, int i)
{
    for (int t = 0; t < 200; t++) {
        g_usleep(1000);
        g_assert_cmphex(desc_word(n, i, 0) & DESC_DONE, ==, 0);
    }
    g_assert_false(emac_irq(n));
}

/*
 * Software that uses the RX-delay interrupt has it off while it empties the
 * ring: a frame then waits, and lands and interrupts once it is on again.
 * With the interrupt not in use, a frame lands and sets nothing pending.
 */
static void test_rx_delay_off(void)
{
    uint8_t frame[60];
    Net n;

    net_open(&n);
    rx_ring_setup(&n);
    emac_write(&n, EMAC_IDR, 0xffffffff);
    memset(frame, 0xff, sizeof(frame));

    line_send(&n, frame, sizeof(frame));
    wait_desc_done(&n, 0);
    g_assert_cmphex(qtest_readw(n.qts, RIU_LO(EMAC_J108)), ==, 0);
    qtest_writel(n.qts, DRAM + RX_RING, RX_BUF(0));

    qtest_writew(n.qts, RIU_LO(EMAC_J104) + 4, J104_HI_ONE_FRAME);
    line_send(&n, frame, sizeof(frame));
    assert_held(&n, 1);

    qtest_writew(n.qts, RIU_LO(EMAC_J104), J104_RX_DELAY);
    wait_desc_done(&n, 1);
    g_assert_true(emac_irq(&n));
    g_assert_cmphex(qtest_readw(n.qts, RIU_LO(EMAC_J108)), ==,
                    J108_PENDING | 1);
    g_assert_false(emac_irq(&n));

    /* The receiver off and on does not end the wait; no longer in use does */
    qtest_writel(n.qts, DRAM + RX_RING + 8, RX_BUF(1) | DESC_WRAP);
    qtest_writew(n.qts, RIU_LO(EMAC_J104), 0);
    line_send(&n, frame, sizeof(frame));
    assert_held(&n, 0);
    emac_write(&n, EMAC_CTL, 0);
    emac_write(&n, EMAC_CTL, CTL_RE);
    assert_held(&n, 0);
    qtest_writew(n.qts, RIU_LO(EMAC_J104) + 4, 0);
    wait_desc_done(&n, 0);

    /* Nor does a frame wait for software that uses RCOM */
    qtest_writel(n.qts, DRAM + RX_RING, RX_BUF(0));
    emac_write(&n, EMAC_IER, INT_RCOM);
    qtest_writew(n.qts, RIU_LO(EMAC_J104) + 4, J104_HI_ONE_FRAME);
    line_send(&n, frame, sizeof(frame));
    wait_desc_done(&n, 1);
    net_close(&n);
}

/*
 * A snapshot's load while a frame waits: the frame is gone, and the next one
 * lands and interrupts
 */
static void test_rx_delay_loadvm(void)
{
    g_autofree char *disk = NULL, *args = NULL, *said = NULL;
    uint8_t frame[60];
    Net n;
    int fd;

    if (!have_qemu_img()) {
        g_test_skip("no qemu-img for the snapshot's image");
        return;
    }
    fd = g_file_open_tmp("sigmastar-i6c-net-XXXXXX", &disk, NULL);
    g_assert_cmpint(fd, >=, 0);
    close(fd);
    g_assert_true(mkimg(disk, "qcow2", 8));
    args = g_strdup_printf("-drive if=none,id=d,format=qcow2,file=%s", disk);
    net_open_args(&n, args);
    rx_ring_setup(&n);
    emac_write(&n, EMAC_IDR, 0xffffffff);
    qtest_writew(n.qts, RIU_LO(EMAC_J104) + 4, J104_HI_ONE_FRAME);
    qtest_writew(n.qts, RIU_LO(EMAC_J104), J104_RX_DELAY);
    said = qtest_hmp(n.qts, "savevm on");
    g_assert_cmpstr(said, ==, "");

    qtest_writew(n.qts, RIU_LO(EMAC_J104), 0);
    memset(frame, 0xff, sizeof(frame));
    line_send(&n, frame, sizeof(frame));
    assert_held(&n, 0);
    g_free(said);
    said = qtest_hmp(n.qts, "loadvm on");
    g_assert_cmpstr(said, ==, "");
    assert_held(&n, 0);

    line_send(&n, frame, sizeof(frame));
    wait_desc_done(&n, 0);
    g_assert_true(emac_irq(&n));
    net_close(&n);
    g_unlink(disk);
}

/* A byte read of a register that clears on a read clears that byte */
static void test_narrow_read(void)
{
    uint8_t frame[64] = { 0 };
    Net n;

    net_open(&n);
    emac_write(&n, EMAC_IER, INT_TCOM);
    emac_write(&n, EMAC_CTL, CTL_TE);
    emac_write(&n, EMAC_TAR, TX_BUF);
    emac_write(&n, EMAC_TCR, sizeof(frame));
    g_assert_true(emac_irq(&n));
    g_assert_cmphex(qtest_readb(n.qts, RIU_LO(EMAC_ISR) + 1), ==, 0);
    g_assert_cmphex(qtest_readw(n.qts, RIU_LO(EMAC_ISR) + 2), ==, 0);
    g_assert_cmphex(qtest_readw(n.qts, RIU_HI(EMAC_ISR)), ==, 0);
    g_assert_true(emac_irq(&n));
    g_assert_cmphex(qtest_readb(n.qts, RIU_LO(EMAC_ISR)), ==, INT_TCOM);
    g_assert_false(emac_irq(&n));
    g_assert_cmphex(emac_read(&n, EMAC_ISR), ==, 0);

    rx_ring_setup(&n);
    qtest_writew(n.qts, RIU_LO(EMAC_J104), J104_RX_DELAY);
    memset(frame, 0xff, 6);
    line_send(&n, frame, sizeof(frame));
    wait_desc_done(&n, 0);
    g_assert_cmphex(qtest_readb(n.qts, RIU_LO(EMAC_J108)), ==, 1);
    g_assert_cmphex(qtest_readb(n.qts, RIU_LO(EMAC_J108) + 1), ==,
                    J108_PENDING >> 8);
    g_assert_cmphex(qtest_readw(n.qts, RIU_LO(EMAC_J108)), ==, 0);
    net_close(&n);
}

/* A frame to another station: dropped, unless CFG takes them all */
static void test_rx_filter(void)
{
    uint8_t other[60] = { 0x02, 0x11, 0x22, 0x33, 0x44, 0x55 };
    uint8_t bcast[60];
    Net n;

    net_open(&n);
    rx_ring_setup(&n);
    memset(bcast, 0xff, sizeof(bcast));
    line_send(&n, other, sizeof(other));
    line_send(&n, bcast, sizeof(bcast));
    wait_desc_done(&n, 0);
    g_assert_cmphex(desc_word(&n, 0, 1), ==, RXS_BROADCAST | 64);
    g_assert_cmphex(desc_word(&n, 1, 0) & DESC_DONE, ==, 0);

    emac_write(&n, EMAC_CFG, CFG_CAF);
    line_send(&n, other, sizeof(other));
    wait_desc_done(&n, 1);
    g_assert_cmphex(desc_word(&n, 1, 1), ==, RXS_UNICAST | 64);
    net_close(&n);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);

    qtest_add_func("sigmastar-i6c/emac/phy", test_phy);
    qtest_add_func("sigmastar-i6c/emac/tx", test_tx);
    qtest_add_func("sigmastar-i6c/emac/rx", test_rx);
    qtest_add_func("sigmastar-i6c/emac/rx-delay", test_rx_delay);
    qtest_add_func("sigmastar-i6c/emac/rx-delay-off", test_rx_delay_off);
    qtest_add_func("sigmastar-i6c/emac/rx-delay-loadvm",
                   test_rx_delay_loadvm);
    qtest_add_func("sigmastar-i6c/emac/narrow-read", test_narrow_read);
    qtest_add_func("sigmastar-i6c/emac/rx-filter", test_rx_filter);

    return g_test_run();
}
