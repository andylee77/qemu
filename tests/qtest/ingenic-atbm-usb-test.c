/*
 * QTest testcase for the AltoBeam ATBM6012B on USB and what a reset of the
 * machine does to it
 *
 * The test is the A1's DWC2 host driver with atbm6012b's eyes on the chip:
 * it reads the chip version, lets the CPU go the way the driver does and
 * takes the startup indication off bulk IN. The chip has a supply of its
 * own on the cameras it sits in. By default a reset of the machine resets
 * its firmware with it; with keep-state=on the firmware keeps running, so
 * the next boot's first read of bulk IN is what it queued before, and the
 * startup indication names the mailbox the driver's shutdown handshake
 * uses, which stops the firmware as it does when the module is removed.
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "libqtest.h"
#include "qemu/bitops.h"
#include "qemu/bswap.h"
#include "hw/usb/dwc2-regs.h"

#define USB_DIR_OUT                 0x00
#define USB_DIR_IN                  0x80
#define USB_TYPE_VENDOR             0x40
#define USB_ENDPOINT_XFER_CONTROL   0
#define USB_ENDPOINT_XFER_BULK      2
#define USB_REQ_SET_ADDRESS         0x05
#define USB_REQ_SET_CONFIGURATION   0x09

#define OTG             0x13640000      /* the A1's OTG1 */
#define SETUP_BUF       0x01000000
#define DATA_BUF        0x01001000

/* apollo_usb.c's vendor requests */
#define VENDOR_HW_READ      0
#define VENDOR_HW_WRITE     1
#define VENDOR_HW_RESET     6
#define VENDOR_EP0_CMD      7
#define HW_HOLD_CPU         BIT(0)

#define CHIP_VERSION_ADDR   0x0acc017c
#define CPU_CTRL_ADDR       0x16101000
#define CPU_HOLD            BIT(8)

#define WSM_STARTUP_IND     0x0801
/* the startup indication: header, 20 bytes, the label, then the config */
#define CONFIG_MBOX         (4 + 20 + 128 + 8)

#define MBOX_STOP           0x87690121
#define MBOX_STOPPED        0x87690122
#define MBOX_ADDR           0x09000200

#define ARGS    "-machine ingenic-a1 -netdev user,id=w0 " \
                "-device atbm6012b,bus=usb-bus.1,port=1,netdev=w0," \
                "ssid=thingino,psk=thingino123"

typedef struct {
    QTestState *qts;
} Host;

static uint32_t reg_r(Host *h, uint32_t off)
{
    return qtest_readl(h->qts, OTG + off);
}

static void reg_w(Host *h, uint32_t off, uint32_t val)
{
    qtest_writel(h->qts, OTG + off, val);
}

/* One transfer on channel 0; returns the bytes moved */
static unsigned xfer(Host *h, unsigned addr, unsigned ep, unsigned type,
                     bool in, unsigned pid, uint32_t dma, unsigned len)
{
    unsigned mps = type == USB_ENDPOINT_XFER_BULK ? 512 : 64;
    unsigned pkts = len ? DIV_ROUND_UP(len, mps) : 1;
    uint32_t hcint = 0;

    reg_w(h, HCINT(0), 0xffffffff);
    reg_w(h, HCTSIZ(0), len | (pkts << TSIZ_PKTCNT_SHIFT) |
                        (pid << TSIZ_SC_MC_PID_SHIFT));
    reg_w(h, HCDMA(0), dma);
    reg_w(h, HCCHAR(0), mps | (ep << HCCHAR_EPNUM_SHIFT) |
                        (in ? HCCHAR_EPDIR : 0) |
                        (type << HCCHAR_EPTYPE_SHIFT) |
                        (addr << HCCHAR_DEVADDR_SHIFT) | HCCHAR_CHENA);
    for (int i = 0; i < 5000; i++) {
        hcint = reg_r(h, HCINT(0));
        if (hcint & (HCINTMSK_XFERCOMPL | HCINTMSK_STALL | HCINTMSK_XACTERR)) {
            break;
        }
        qtest_clock_step(h->qts, 1000000);
    }
    g_assert_cmphex(hcint & (HCINTMSK_STALL | HCINTMSK_XACTERR), ==, 0);
    g_assert_cmphex(hcint & HCINTMSK_XFERCOMPL, ==, HCINTMSK_XFERCOMPL);
    return len - (reg_r(h, HCTSIZ(0)) & TSIZ_XFERSIZE_MASK);
}

/* A control transfer; returns the data stage's bytes */
static int ctrl(Host *h, unsigned addr, uint8_t rt, uint8_t req, uint16_t val,
                uint16_t idx, uint16_t len, uint8_t *data)
{
    uint8_t setup[8] = { rt, req };
    bool in = rt & USB_DIR_IN;
    unsigned n = 0;

    stw_le_p(setup + 2, val);
    stw_le_p(setup + 4, idx);
    stw_le_p(setup + 6, len);
    qtest_memwrite(h->qts, SETUP_BUF, setup, 8);
    xfer(h, addr, 0, USB_ENDPOINT_XFER_CONTROL, false, TSIZ_SC_MC_PID_SETUP,
         SETUP_BUF, 8);
    if (len) {
        if (!in) {
            qtest_memwrite(h->qts, DATA_BUF, data, len);
        }
        n = xfer(h, addr, 0, USB_ENDPOINT_XFER_CONTROL, in,
                 TSIZ_SC_MC_PID_DATA1, DATA_BUF, len);
        if (in) {
            qtest_memread(h->qts, DATA_BUF, data, n);
        }
    }
    xfer(h, addr, 0, USB_ENDPOINT_XFER_CONTROL, !in || !len,
         TSIZ_SC_MC_PID_DATA1, DATA_BUF, 0);
    return in ? n : 0;
}

/* The way atbm_usb_hw_read_port, _write_port and the reset command go */
static uint32_t chip_r(Host *h, uint32_t addr)
{
    uint8_t d[4];

    g_assert_cmpint(ctrl(h, 1, USB_DIR_IN | USB_TYPE_VENDOR, VENDOR_HW_READ,
                         addr & 0xffff, addr >> 16, 4, d), ==, 4);
    return ldl_le_p(d);
}

static void chip_w(Host *h, uint32_t addr, uint32_t v)
{
    uint8_t d[4];

    stl_le_p(d, v);
    ctrl(h, 1, USB_DIR_OUT | USB_TYPE_VENDOR, VENDOR_HW_WRITE,
         addr & 0xffff, addr >> 16, 4, d);
}

static void chip_req(Host *h, uint8_t req, uint16_t val)
{
    ctrl(h, 1, USB_DIR_OUT | USB_TYPE_VENDOR, req, val, 0, 0, NULL);
}

/* Reset the port the chip sits on and give it address 1 */
static void enumerate(Host *h)
{
    uint8_t d[8];

    for (int i = 0; i < 100 && !(reg_r(h, HPRT0) & HPRT0_CONNSTS); i++) {
        qtest_clock_step(h->qts, 1000000);
    }
    g_assert(reg_r(h, HPRT0) & HPRT0_CONNSTS);
    reg_w(h, HPRT0, HPRT0_PWR | HPRT0_RST);
    reg_w(h, HPRT0, HPRT0_PWR);
    g_assert(reg_r(h, HPRT0) & HPRT0_ENA);
    g_assert_cmpint(ctrl(h, 0, USB_DIR_OUT, USB_REQ_SET_ADDRESS, 1, 0, 0, d),
                    ==, 0);
    g_assert_cmpint(ctrl(h, 1, USB_DIR_OUT, USB_REQ_SET_CONFIGURATION, 1, 0, 0,
                         d), ==, 0);
}

static Host *boot(const char *extra)
{
    Host *h = g_new0(Host, 1);

    h->qts = qtest_initf(ARGS "%s", extra);
    enumerate(h);
    return h;
}

/* What the driver does to start the firmware: hold the CPU, then let go */
static void cpu_run(Host *h)
{
    chip_w(h, CPU_CTRL_ADDR, CPU_HOLD);
    chip_w(h, CPU_CTRL_ADDR, 0);
    qtest_clock_step(h->qts, 100000000);
}

/* The next message on bulk IN, with its length; 0 if the chip has none */
static unsigned bulk_in(Host *h, uint8_t *buf, unsigned len)
{
    uint32_t hcint = 0;

    reg_w(h, HCINT(0), 0xffffffff);
    reg_w(h, HCTSIZ(0), len | (DIV_ROUND_UP(len, 512) << TSIZ_PKTCNT_SHIFT) |
                        (TSIZ_SC_MC_PID_DATA0 << TSIZ_SC_MC_PID_SHIFT));
    reg_w(h, HCDMA(0), DATA_BUF);
    reg_w(h, HCCHAR(0), 512 | (1 << HCCHAR_EPNUM_SHIFT) | HCCHAR_EPDIR |
                        (USB_ENDPOINT_XFER_BULK << HCCHAR_EPTYPE_SHIFT) |
                        (1 << HCCHAR_DEVADDR_SHIFT) | HCCHAR_CHENA);
    for (int i = 0; i < 50; i++) {
        hcint = reg_r(h, HCINT(0));
        if (hcint & HCINTMSK_XFERCOMPL) {
            unsigned n = len - (reg_r(h, HCTSIZ(0)) & TSIZ_XFERSIZE_MASK);

            qtest_memread(h->qts, DATA_BUF, buf, n);
            return n;
        }
        qtest_clock_step(h->qts, 1000000);
    }
    /* it NAKed the whole time: nothing to read; give the channel up */
    g_assert_cmphex(hcint & HCINTMSK_NAK, ==, HCINTMSK_NAK);
    reg_w(h, HCCHAR(0), reg_r(h, HCCHAR(0)) | HCCHAR_CHENA | HCCHAR_CHDIS);
    qtest_clock_step(h->qts, 1000000);
    return 0;
}

static void startup_ind(const uint8_t *m, unsigned n)
{
    g_assert_cmpuint(n, >=, CONFIG_MBOX + 16);
    g_assert_cmpuint(lduw_le_p(m), ==, n);
    g_assert_cmphex(lduw_le_p(m + 2) & 0x1fff, ==, WSM_STARTUP_IND);
}

/* The driver's atbm_usb_fw_sync: the magic word, the doorbell, the answer */
static void handshake(Host *h)
{
    chip_w(h, MBOX_ADDR, MBOX_STOP);
    chip_req(h, VENDOR_EP0_CMD, 0);
}

static void test_mailbox_default(void)
{
    Host *h = boot("");
    uint8_t m[512];
    unsigned n;

    g_assert_cmphex(chip_r(h, CHIP_VERSION_ADDR), ==, 0x49);
    cpu_run(h);
    n = bulk_in(h, m, sizeof(m));
    startup_ind(m, n);
    /* no mailbox given: the driver skips the handshake */
    g_assert_cmphex(ldl_le_p(m + CONFIG_MBOX), ==, 0);
    handshake(h);
    g_assert_cmphex(chip_r(h, MBOX_ADDR + 4), ==, 0);
    qtest_quit(h->qts);
    g_free(h);
}

static void test_mailbox_keep(void)
{
    Host *h = boot(",keep-state=on");
    uint8_t m[512];
    unsigned n;

    cpu_run(h);
    n = bulk_in(h, m, sizeof(m));
    startup_ind(m, n);
    g_assert_cmphex(ldl_le_p(m + CONFIG_MBOX), ==, MBOX_ADDR);
    /* the answer comes with the doorbell, not with the word */
    chip_w(h, MBOX_ADDR, MBOX_STOP);
    g_assert_cmphex(chip_r(h, MBOX_ADDR + 4), ==, 0);
    chip_req(h, VENDOR_EP0_CMD, 0);
    g_assert_cmphex(chip_r(h, MBOX_ADDR + 4), ==, MBOX_STOPPED);
    /* the firmware stopped: it says nothing more */
    g_assert_cmpuint(bulk_in(h, m, sizeof(m)), ==, 0);
    qtest_quit(h->qts);
    g_free(h);
}

/* The firmware went down with the machine */
static void test_reset_default(void)
{
    Host *h = boot("");
    uint8_t m[512];

    cpu_run(h);
    qtest_system_reset(h->qts);
    enumerate(h);
    g_assert_cmpuint(bulk_in(h, m, sizeof(m)), ==, 0);
    qtest_quit(h->qts);
    g_free(h);
}

/* The firmware ran on: what it queued before the reset is read first */
static void test_reset_keep(void)
{
    Host *h = boot(",keep-state=on");
    uint8_t m[512];
    unsigned n;

    cpu_run(h);
    qtest_system_reset(h->qts);
    enumerate(h);
    n = bulk_in(h, m, sizeof(m));
    startup_ind(m, n);
    g_assert_cmphex(ldl_le_p(m + CONFIG_MBOX), ==, MBOX_ADDR);
    /* the driver holds the CPU and starts it again: a new indication */
    g_assert_cmpuint(bulk_in(h, m, sizeof(m)), ==, 0);
    chip_req(h, VENDOR_HW_RESET, HW_HOLD_CPU);
    cpu_run(h);
    n = bulk_in(h, m, sizeof(m));
    startup_ind(m, n);
    qtest_quit(h->qts);
    g_free(h);
}

/* ... unless the handshake stopped it first */
static void test_reset_keep_stopped(void)
{
    Host *h = boot(",keep-state=on");
    uint8_t m[512];

    cpu_run(h);
    handshake(h);
    qtest_system_reset(h->qts);
    enumerate(h);
    g_assert_cmpuint(bulk_in(h, m, sizeof(m)), ==, 0);
    g_assert_cmphex(chip_r(h, MBOX_ADDR + 4), ==, MBOX_STOPPED);
    /* a restart clears the answer, so the next handshake is a new one */
    chip_req(h, VENDOR_HW_RESET, HW_HOLD_CPU);
    cpu_run(h);
    g_assert_cmphex(chip_r(h, MBOX_ADDR + 4), ==, 0);
    qtest_quit(h->qts);
    g_free(h);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    if (!qtest_has_machine("ingenic-a1") || !qtest_has_device("atbm6012b")) {
        return g_test_run();
    }
    qtest_add_func("atbm-usb/mailbox/default", test_mailbox_default);
    qtest_add_func("atbm-usb/mailbox/keep", test_mailbox_keep);
    qtest_add_func("atbm-usb/reset/default", test_reset_default);
    qtest_add_func("atbm-usb/reset/keep", test_reset_keep);
    qtest_add_func("atbm-usb/reset/keep-stopped", test_reset_keep_stopped);
    return g_test_run();
}
