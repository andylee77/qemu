/*
 * QTest testcase for the SigmaStar Infinity6C's USB host
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

/*
 * The UTMI PHY (bank 0x1421) and the EHCI's RIU view (bank 0x1424, main
 * intc line 31, GIC SPI 63), no firmware, with a USB storage device on
 * the port. The PHY's calibration ends on CA_START; the capability
 * registers read in 16-bit halves; a 32-bit register takes effect on
 * its high half's write; HCRESET clears itself, RUN starts the
 * controller and HCHalted follows; the device shows connected at high
 * speed (PORTSC at 0x30, the bus monitor's speed at 0x40) with its port
 * change in USBSTS; the frame list's rollover raises the interrupt,
 * which clearing USBSTS lowers; the glue's registers from 0x80 hold
 * what is written. A low half written as two bytes, in either order and
 * with a save between them, takes effect whole; a high half alone changes
 * no low half.
 */

#include "qemu/osdep.h"
#include "libqtest.h"
#include "sigmastar-i6c-migrate.h"

#define RIU                 0x1F000000
#define REG(bank, r)        (RIU + (bank) * 0x200 + (r) * 4)
#define INTC_IRQ_MASK(k)    REG(0x1009, 0x54 + (k) / 16)
#define SPI_IRQ(k)          (32 + (k))
#define UHC_LINE            31

#define UTMI_CAL            REG(0x1421, 0x1e)
#define CA_START            0x0001
#define CA_END              0x0002

/* EHCI offset x: bits 15:0 at RIU register x / 2, bits 31:16 at x / 2 + 1 */
#define UHC_LO(x)           REG(0x1424, (x) / 2)
#define UHC_HI(x)           REG(0x1424, (x) / 2 + 1)
#define CAPLENGTH           0x00
#define HCSPARAMS           0x04
#define USBCMD              0x10
#define USBSTS              0x14
#define USBINTR             0x18
#define FRINDEX             0x1c
#define ASYNCLISTADDR       0x28
#define PORTSC              0x30
#define BMCS                0x40
#define GLUE_MIU            0x80

#define CMD_RUN             0x0001
#define CMD_HCRESET         0x0002
#define CMD_ITC_HI          0x0008      /* USBCMD bits 23:16, high half */
#define STS_PCD             0x0004
#define STS_FLR             0x0008
#define STS_HALTED          0x1000
#define PORT_CCS            0x0001
#define PORT_CSC            0x0002
#define PORT_PPOWER         0x1000

static uint32_t ehci_rd(QTestState *qts, int x)
{
    return qtest_readw(qts, UHC_LO(x)) | qtest_readw(qts, UHC_HI(x)) << 16;
}

static void ehci_wr(QTestState *qts, int x, uint32_t v)
{
    qtest_writew(qts, UHC_LO(x), v);
    qtest_writew(qts, UHC_HI(x), v >> 16);
}

static void test_utmi_cal(void)
{
    QTestState *qts = qtest_init("-machine ssc377d");

    g_assert_cmphex(qtest_readw(qts, UTMI_CAL), ==, 0);
    qtest_writew(qts, UTMI_CAL, CA_START);
    qtest_writew(qts, UTMI_CAL, 0);
    g_assert_cmphex(qtest_readw(qts, UTMI_CAL) & CA_END, ==, CA_END);
    g_assert_cmphex(qtest_readw(qts, UTMI_CAL) >> 4, ==, 0x69a);
    qtest_quit(qts);
}

static void test_ehci(void)
{
    QTestState *qts = qtest_init("-machine ssc377d "
                                 "-blockdev driver=null-co,node-name=u,"
                                 "size=1048576 -device usb-storage,drive=u");

    qtest_irq_intercept_in(qts, "/machine/gic");
    qtest_writew(qts, INTC_IRQ_MASK(UHC_LINE),
                 0xffff & ~(1 << (UHC_LINE % 16)));

    /* CAPLENGTH 0x10, HCIVERSION 1.00, one port */
    g_assert_cmphex(qtest_readw(qts, UHC_LO(CAPLENGTH)) & 0xff, ==, 0x10);
    g_assert_cmphex(qtest_readw(qts, UHC_HI(CAPLENGTH)), ==, 0x0100);
    g_assert_cmphex(ehci_rd(qts, HCSPARAMS) & 0xf, ==, 1);

    /* Reset: HCRESET clears itself, the controller is halted */
    ehci_wr(qts, USBCMD, CMD_ITC_HI << 16 | CMD_HCRESET);
    g_assert_cmphex(ehci_rd(qts, USBCMD) & CMD_HCRESET, ==, 0);
    g_assert_cmphex(ehci_rd(qts, USBSTS) & STS_HALTED, ==, STS_HALTED);

    /* The low half alone does not start it; the high half's write does */
    ehci_wr(qts, USBINTR, STS_FLR);
    qtest_writew(qts, UHC_LO(USBCMD), CMD_RUN);
    g_assert_cmphex(ehci_rd(qts, USBSTS) & STS_HALTED, ==, STS_HALTED);
    qtest_writew(qts, UHC_HI(USBCMD), CMD_ITC_HI);
    g_assert_cmphex(ehci_rd(qts, USBCMD) & CMD_RUN, ==, CMD_RUN);
    g_assert_cmphex(ehci_rd(qts, USBSTS) & STS_HALTED, ==, 0);

    /* The device is on the port at high speed */
    g_assert_cmphex(ehci_rd(qts, PORTSC) & PORT_CCS, ==, PORT_CCS);
    g_assert_cmphex((ehci_rd(qts, BMCS) >> 9) & 3, ==, 2);
    qtest_clock_step(qts, 10 * 1000 * 1000);
    g_assert_cmphex(ehci_rd(qts, USBSTS) & STS_PCD, ==, STS_PCD);
    g_assert_false(qtest_get_irq(qts, SPI_IRQ(UHC_LINE)));

    /* 1024 frames on, the rollover interrupts; clearing it ends that */
    qtest_clock_step(qts, 1100 * 1000 * 1000);
    g_assert_cmphex(ehci_rd(qts, USBSTS) & STS_FLR, ==, STS_FLR);
    g_assert_true(qtest_get_irq(qts, SPI_IRQ(UHC_LINE)));

    /* A byte clears the bits written in it, and with one high half only */
    qtest_writeb(qts, UHC_LO(USBSTS) + 1, 0);
    qtest_writew(qts, UHC_HI(USBSTS), 0);
    g_assert_cmphex(ehci_rd(qts, USBSTS) & (STS_FLR | STS_PCD), ==,
                    STS_FLR | STS_PCD);
    qtest_writeb(qts, UHC_LO(USBSTS), STS_FLR);
    qtest_writeb(qts, UHC_LO(USBSTS) + 1, 0);
    qtest_writew(qts, UHC_HI(USBSTS), 0);
    g_assert_cmphex(ehci_rd(qts, USBSTS) & (STS_FLR | STS_PCD), ==, STS_PCD);
    qtest_clock_step(qts, 1100 * 1000 * 1000);
    qtest_writew(qts, UHC_HI(USBSTS), 0);
    g_assert_cmphex(ehci_rd(qts, USBSTS) & (STS_FLR | STS_PCD), ==,
                    STS_FLR | STS_PCD);
    g_assert_cmphex(ehci_rd(qts, PORTSC) & PORT_CSC, ==, PORT_CSC);
    qtest_writeb(qts, UHC_LO(PORTSC) + 1, PORT_PPOWER >> 8);
    qtest_writew(qts, UHC_HI(PORTSC), 0);
    g_assert_cmphex(ehci_rd(qts, PORTSC) & PORT_CSC, ==, PORT_CSC);
    qtest_writeb(qts, UHC_LO(PORTSC), PORT_CSC);
    qtest_writeb(qts, UHC_LO(PORTSC) + 1, PORT_PPOWER >> 8);
    qtest_writew(qts, UHC_HI(PORTSC), 0);
    g_assert_cmphex(ehci_rd(qts, PORTSC) & (PORT_CSC | PORT_PPOWER), ==,
                    PORT_PPOWER);

    /* The same with the byte that clears written last */
    qtest_writeb(qts, UHC_LO(USBSTS) + 1, 0);
    qtest_writeb(qts, UHC_LO(USBSTS), STS_FLR);
    qtest_writew(qts, UHC_HI(USBSTS), 0);
    g_assert_cmphex(ehci_rd(qts, USBSTS) & (STS_FLR | STS_PCD), ==, STS_PCD);
    qtest_clock_step(qts, 1100 * 1000 * 1000);
    g_assert_true(qtest_get_irq(qts, SPI_IRQ(UHC_LINE)));
    ehci_wr(qts, USBSTS, STS_FLR | STS_PCD);
    g_assert_cmphex(ehci_rd(qts, USBSTS) & (STS_FLR | STS_PCD), ==, 0);
    g_assert_false(qtest_get_irq(qts, SPI_IRQ(UHC_LINE)));

    /* Stop: halted again */
    ehci_wr(qts, USBCMD, CMD_ITC_HI << 16);
    qtest_clock_step(qts, 10 * 1000 * 1000);
    g_assert_cmphex(ehci_rd(qts, USBSTS) & STS_HALTED, ==, STS_HALTED);

    /* The glue's MIU settings hold what is written, half by half */
    qtest_writew(qts, UHC_LO(GLUE_MIU), 0x8f00);
    g_assert_cmphex(ehci_rd(qts, GLUE_MIU), ==, 0x00008f00);
    qtest_writew(qts, UHC_HI(GLUE_MIU), 0x1000);
    g_assert_cmphex(ehci_rd(qts, GLUE_MIU), ==, 0x10008f00);
    qtest_quit(qts);
}

/* A low half of two byte writes: the second keeps the first */
static void test_ehci_bytes(void)
{
    QTestState *qts = qtest_init("-machine ssc377d");
    uint32_t index;

    qtest_writeb(qts, UHC_LO(ASYNCLISTADDR), 0x40);
    qtest_writeb(qts, UHC_LO(ASYNCLISTADDR) + 1, 0x50);
    g_assert_cmphex(ehci_rd(qts, ASYNCLISTADDR), ==, 0);
    qtest_writew(qts, UHC_HI(ASYNCLISTADDR), 0x0020);
    g_assert_cmphex(ehci_rd(qts, ASYNCLISTADDR), ==, 0x00205040);

    qtest_writeb(qts, UHC_LO(ASYNCLISTADDR) + 1, 0x60);
    qtest_writeb(qts, UHC_LO(ASYNCLISTADDR), 0x80);
    qtest_writew(qts, UHC_HI(ASYNCLISTADDR), 0x0030);
    g_assert_cmphex(ehci_rd(qts, ASYNCLISTADDR), ==, 0x00306080);

    /* Nothing is held now: a byte's other one is the register's, here 0 */
    ehci_wr(qts, USBCMD, CMD_ITC_HI << 16 | CMD_HCRESET);
    g_assert_cmphex(ehci_rd(qts, ASYNCLISTADDR), ==, 0);
    qtest_writeb(qts, UHC_LO(ASYNCLISTADDR), 0x40);
    qtest_writew(qts, UHC_HI(ASYNCLISTADDR), 0x0020);
    g_assert_cmphex(ehci_rd(qts, ASYNCLISTADDR), ==, 0x00200040);

    /* A high half alone leaves the low half as a reset left it */
    ehci_wr(qts, USBCMD, CMD_ITC_HI << 16 | CMD_HCRESET);
    qtest_writew(qts, UHC_HI(ASYNCLISTADDR), 0x0030);
    g_assert_cmphex(ehci_rd(qts, ASYNCLISTADDR), ==, 0x00300000);

    /* So a byte of USBCMD's high half does not reset once more */
    ehci_wr(qts, USBCMD, CMD_ITC_HI << 16 | CMD_HCRESET);
    ehci_wr(qts, ASYNCLISTADDR, 0x00205040);
    qtest_writeb(qts, UHC_HI(USBCMD), 0x01);
    g_assert_cmphex(ehci_rd(qts, USBCMD) >> 16, ==, 0x01);
    g_assert_cmphex(ehci_rd(qts, ASYNCLISTADDR), ==, 0x00205040);

    /* A machine reset drops the bytes that are held */
    qtest_writeb(qts, UHC_LO(ASYNCLISTADDR), 0xc0);
    qtest_writeb(qts, UHC_LO(FRINDEX), 0);
    qtest_system_reset(qts);
    qtest_writeb(qts, UHC_LO(ASYNCLISTADDR) + 1, 0x50);
    qtest_writew(qts, UHC_HI(ASYNCLISTADDR), 0x0020);
    g_assert_cmphex(ehci_rd(qts, ASYNCLISTADDR), ==, 0x00205000);

    /* So the frame index, counted since, keeps its byte not written */
    ehci_wr(qts, USBINTR, STS_FLR);
    ehci_wr(qts, USBCMD, CMD_ITC_HI << 16 | CMD_RUN);
    qtest_clock_step(qts, 200 * 1000 * 1000);
    ehci_wr(qts, USBCMD, CMD_ITC_HI << 16);
    qtest_clock_step(qts, 10 * 1000 * 1000);
    index = ehci_rd(qts, FRINDEX);
    g_assert_cmphex(index & 0xff00, !=, 0);
    qtest_writeb(qts, UHC_LO(FRINDEX), 0);
    qtest_writew(qts, UHC_HI(FRINDEX), 0);
    g_assert_cmphex(ehci_rd(qts, FRINDEX), ==, index & 0xff00);

    /* A save between the two bytes keeps it */
    qtest_writeb(qts, UHC_LO(ASYNCLISTADDR), 0x40);
    qts = i6c_migrate(qts, "-machine ssc377d");
    g_assert_cmphex(ehci_rd(qts, ASYNCLISTADDR), ==, 0x00205000);
    qtest_writeb(qts, UHC_LO(ASYNCLISTADDR) + 1, 0x70);
    qtest_writew(qts, UHC_HI(ASYNCLISTADDR), 0x0020);
    g_assert_cmphex(ehci_rd(qts, ASYNCLISTADDR), ==, 0x00207040);
    qtest_quit(qts);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);

    qtest_add_func("sigmastar-i6c/usb/utmi-cal", test_utmi_cal);
    qtest_add_func("sigmastar-i6c/usb/ehci", test_ehci);
    qtest_add_func("sigmastar-i6c/usb/ehci-bytes", test_ehci_bytes);
    return g_test_run();
}
