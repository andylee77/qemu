/*
 * QTest testcase for the Ralink RT5370 USB Wi-Fi
 *
 * The test is the A1's DWC2 host driver with rt2800usb's eyes on the chip:
 * it enumerates the device and reads its descriptors, reads the chip
 * revision and the EEPROM through the eFuse registers, downloads the
 * firmware and sends the MCU a command, tunes to the access point's
 * channel through the RF registers and takes its beacons off bulk IN. An
 * open network is joined with the frames mac80211 sends (probe, authenticate,
 * associate) and an ARP request carried to the user network and its reply
 * back, with the TX status each frame leaves in TX_STA_FIFO; a protected
 * frame the chip has no key for is lost. The machine is then saved and
 * loaded with the chip in the state it was left in.
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "libqtest.h"
#include "qemu/bitops.h"
#include "qemu/bswap.h"
#include "qobject/qdict.h"
#include "hw/usb/dwc2-regs.h"

#define USB_DIR_OUT                 0x00
#define USB_DIR_IN                  0x80
#define USB_TYPE_VENDOR             0x40
#define USB_ENDPOINT_XFER_CONTROL   0
#define USB_ENDPOINT_XFER_BULK      2
#define USB_REQ_SET_ADDRESS         0x05
#define USB_REQ_GET_DESCRIPTOR      0x06
#define USB_REQ_SET_CONFIGURATION   0x09

#define OTG             0x13640000      /* the A1's OTG1 */
#define SETUP_BUF       0x01000000
#define DATA_BUF        0x01001000

/* rt2x00usb.h */
#define USB_DEVICE_MODE     1
#define USB_MULTI_WRITE     6
#define USB_MULTI_READ      7
#define USB_EEPROM_READ     9
#define USB_MODE_FIRMWARE   8
#define USB_MODE_AUTORUN    17

/* rt2800.h */
#define PBF_SYS_CTRL        0x0400
#define HOST_CMD_CSR        0x0404
#define EFUSE_CTRL          0x0580
#define EFUSE_DATA0         0x0590
#define MAC_CSR0            0x1000
#define MAC_SYS_CTRL        0x1004
#define MAC_ADDR_DW0        0x1008
#define MAC_BSSID_DW0       0x1010
#define BBP_CSR_CFG         0x101c
#define RF_CSR_CFG          0x0500
#define TX_STA_FIFO         0x1718
#define H2M_MAILBOX_CSR     0x7010
#define FIRMWARE_IMAGE_BASE 0x3000
#define MAC_WCID_BASE       0x1800

#define STA_MAC     "52:54:00:12:34:56"
static const uint8_t sta[6] = { 0x52, 0x54, 0x00, 0x12, 0x34, 0x56 };
static const uint8_t bssid[6] = { 0x52, 0x54, 0x00, 0x00, 0x00, 0x01 };
static const uint8_t bcast[6] = { 0xff, 0xff, 0xff, 0xff, 0xff, 0xff };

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

/* The way rt2x00usb_register_read and _multiwrite go over the wire */
static uint32_t rt_r(Host *h, uint16_t off)
{
    uint8_t d[4];

    g_assert_cmpint(ctrl(h, 1, USB_DIR_IN | USB_TYPE_VENDOR, USB_MULTI_READ,
                         0, off, 4, d), ==, 4);
    return ldl_le_p(d);
}

static void rt_w(Host *h, uint16_t off, uint32_t v)
{
    uint8_t d[4];

    stl_le_p(d, v);
    ctrl(h, 1, USB_DIR_OUT | USB_TYPE_VENDOR, USB_MULTI_WRITE, 0, off, 4, d);
}

static void rt_wbuf(Host *h, uint16_t off, const uint8_t *d, unsigned len)
{
    for (unsigned i = 0; i < len; i += 64) {
        ctrl(h, 1, USB_DIR_OUT | USB_TYPE_VENDOR, USB_MULTI_WRITE, 0, off + i,
             MIN(64, len - i), (uint8_t *)d + i);
    }
}

/* A result shows after the frame has had its time on the air */
static uint32_t txsta_r(Host *h)
{
    qtest_clock_step(h->qts, 3000000);
    return rt_r(h, TX_STA_FIFO);
}

/* The RF and BBP ports, as rt2800_rfcsr_write and rt2800_bbp_read use them */
static void rf_w(Host *h, unsigned reg, uint8_t v)
{
    rt_w(h, RF_CSR_CFG, v | reg << 8 | BIT(16) | BIT(17));
    g_assert_cmphex(rt_r(h, RF_CSR_CFG) & BIT(17), ==, 0);
}

static uint8_t rf_r(Host *h, unsigned reg)
{
    rt_w(h, RF_CSR_CFG, reg << 8 | BIT(17));
    g_assert_cmphex(rt_r(h, RF_CSR_CFG) & BIT(17), ==, 0);
    return rt_r(h, RF_CSR_CFG) & 0xff;
}

static uint8_t bbp_r(Host *h, unsigned reg)
{
    rt_w(h, BBP_CSR_CFG, reg << 8 | BIT(16) | BIT(17) | BIT(19));
    g_assert_cmphex(rt_r(h, BBP_CSR_CFG) & BIT(17), ==, 0);
    return rt_r(h, BBP_CSR_CFG) & 0xff;
}

/* rf_vals_3x: channel 1 to 13 are N 241 + (ch - 1) / 2, K 2 or 7 */
static void set_channel(Host *h, unsigned ch)
{
    rf_w(h, 8, 241 + (ch - 1) / 2);
    rf_w(h, 9, (ch & 1) ? 2 : 7);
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

    h->qts = qtest_initf("-machine ingenic-a1 -netdev user,id=w0 "
                         "-device rt5370,bus=usb-bus.1,port=1,mac=" STA_MAC
                         ",bssid=52:54:00:00:00:01,ssid=lab,channel=6"
                         ",netdev=w0%s", extra);
    enumerate(h);
    return h;
}

static void bulk_out(Host *h, unsigned ep, const uint8_t *d, unsigned len)
{
    qtest_memwrite(h->qts, DATA_BUF, d, len);
    g_assert_cmpuint(xfer(h, 1, ep, USB_ENDPOINT_XFER_BULK, false,
                          TSIZ_SC_MC_PID_DATA0, DATA_BUF, len), ==, len);
}

/*
 * A frame as rt2800usb sends it: TXINFO, TXWI, the header, the L2 pad
 * after one that is not a multiple of 4 bytes, the body, a pad to 4 and
 * the 4 bytes that end the transfer
 */
static void tx_frame(Host *h, const uint8_t *f, unsigned len, unsigned hdr,
                     unsigned wcid, bool ack, unsigned pid, unsigned mcs)
{
    uint8_t buf[2048] = { };
    unsigned pad = (-hdr) & 3, n = 16 + hdr + pad + (len - hdr);

    stl_le_p(buf, ROUND_UP(n, 4));
    stl_le_p(buf + 4, mcs << 16);
    stl_le_p(buf + 8, ack | wcid << 8 | len << 16 | pid << 28);
    memcpy(buf + 20, f, hdr);
    memcpy(buf + 20 + hdr + pad, f + hdr, len - hdr);
    bulk_out(h, 1, buf, 4 + ROUND_UP(n, 4) + 4);
}

typedef struct {
    uint8_t f[2048];
    unsigned len;               /* the frame, without the pad */
    uint32_t rxwi[4], rxd;
} Rx;

/* The next unit on bulk IN 1 that @want accepts, parsed */
static void rx_frame(Host *h, bool (*want)(const Rx *), Rx *rx)
{
    for (int tries = 0; tries < 400; tries++) {
        uint8_t u[4096];
        unsigned n = xfer(h, 1, 1, USB_ENDPOINT_XFER_BULK, true,
                          TSIZ_SC_MC_PID_DATA0, DATA_BUF, sizeof(u));
        unsigned len, hdr, pad;

        qtest_memread(h->qts, DATA_BUF, u, n);
        g_assert_cmpuint(n, >=, 4 + 16 + 4 + 4);
        len = ldl_le_p(u);
        g_assert_cmpuint(n, ==, 4 + len + 4 + 4);
        for (int i = 0; i < 4; i++) {
            rx->rxwi[i] = ldl_le_p(u + 4 + 4 * i);
        }
        rx->rxd = ldl_le_p(u + 4 + len);
        rx->len = extract32(rx->rxwi[0], 16, 12);
        /* a 4 byte header (a control frame) is not the case here */
        hdr = (lduw_le_p(u + 20) & 0x0c) == 0x08 &&
              (lduw_le_p(u + 20) & 0x80) ? 26 : 24;
        pad = rx->rxd & BIT(14) ? 4 - (hdr & 3) : 0;
        memcpy(rx->f, u + 20, hdr);
        memcpy(rx->f + hdr, u + 20 + hdr + pad, rx->len - hdr);
        if (want(rx)) {
            return;
        }
    }
    g_assert_not_reached();
}

static bool is_beacon(const Rx *rx)
{
    return lduw_le_p(rx->f) == 0x0080;
}

static bool is_probe_resp(const Rx *rx)
{
    return lduw_le_p(rx->f) == 0x0050;
}

static bool is_auth(const Rx *rx)
{
    return lduw_le_p(rx->f) == 0x00b0;
}

static bool is_assoc_resp(const Rx *rx)
{
    return lduw_le_p(rx->f) == 0x0010;
}

static bool is_data(const Rx *rx)
{
    return (lduw_le_p(rx->f) & 0x0c) == 0x08;
}

static void mgmt_hdr(uint8_t *f, uint16_t fc, const uint8_t *da)
{
    stw_le_p(f, fc);
    memcpy(f + 4, da, 6);
    memcpy(f + 10, sta, 6);
    memcpy(f + 16, bssid, 6);
}

/* What rt2800 does before the radio carries a frame */
static void radio_up(Host *h)
{
    static const uint8_t zero[4096];
    uint8_t d[4];

    /* autorun detect: wValue is the mode, the answer's low bits 2 for yes */
    g_assert_cmpint(ctrl(h, 1, USB_DIR_IN | USB_TYPE_VENDOR, USB_DEVICE_MODE,
                         USB_MODE_AUTORUN, 0, 4, d), ==, 4);
    g_assert_cmpuint(ldl_le_p(d) & 3, !=, 2);
    g_assert_cmphex(rt_r(h, PBF_SYS_CTRL) & BIT(7), ==, 0);
    /* a firmware's 4 KiB, 64 bytes a request; the content is not looked at */
    rt_wbuf(h, FIRMWARE_IMAGE_BASE, zero, sizeof(zero));
    ctrl(h, 1, USB_DIR_OUT | USB_TYPE_VENDOR, USB_DEVICE_MODE,
         USB_MODE_FIRMWARE, 0, 0, d);
    g_assert_cmphex(rt_r(h, PBF_SYS_CTRL) & BIT(7), ==, BIT(7));

    /* rt2800_mcu_request: owner, token and arguments, then the command */
    rt_w(h, H2M_MAILBOX_CSR, 0x01000000 | 0xff << 16 | 2 << 8 | 1);
    rt_w(h, HOST_CMD_CSR, 0x72);
    g_assert_cmphex(rt_r(h, H2M_MAILBOX_CSR) & 0xff000000, ==, 0);

    rt_w(h, MAC_SYS_CTRL, 0x0c);
    rt_w(h, MAC_ADDR_DW0, ldl_le_p(sta));
    rt_w(h, MAC_ADDR_DW0 + 4, lduw_le_p(sta + 4));
    rt_w(h, MAC_BSSID_DW0, ldl_le_p(bssid));
    rt_w(h, MAC_BSSID_DW0 + 4, lduw_le_p(bssid + 4));
}

static void test_probe(const void *data)
{
    Host *h = boot("");
    uint8_t d[18], cfg[80], ee[512];
    unsigned eps = 0;

    g_assert_cmpint(ctrl(h, 1, USB_DIR_IN, USB_REQ_GET_DESCRIPTOR, 0x0100, 0,
                         18, d), ==, 18);
    g_assert_cmphex(lduw_le_p(d + 8), ==, 0x148f);
    g_assert_cmphex(lduw_le_p(d + 10), ==, 0x5370);

    /* one interface, one bulk IN and six bulk OUT, as the driver maps them */
    g_assert_cmpint(ctrl(h, 1, USB_DIR_IN, USB_REQ_GET_DESCRIPTOR, 0x0200, 0,
                         sizeof(cfg), cfg), ==, 9 + 9 + 7 * 7);
    for (int i = 18; i < 9 + 9 + 7 * 7; i += 7) {
        g_assert_cmphex(cfg[i + 1], ==, 5);
        g_assert_cmphex(cfg[i + 3], ==, USB_ENDPOINT_XFER_BULK);
        g_assert_cmpuint(cfg[i + 2] & 0x7f, ==, eps ? eps : 1);
        g_assert_cmpuint(!!(cfg[i + 2] & 0x80), ==, !eps);
        eps++;
    }
    g_assert_cmpuint(eps, ==, 7);

    /* rt2800_probe_rt: RT5390, revision 0502 */
    g_assert_cmphex(rt_r(h, MAC_CSR0), ==, 0x53900502);
    /* rt2800_efuse_detect */
    g_assert_cmphex(rt_r(h, EFUSE_CTRL) & BIT(31), ==, BIT(31));
    /* rt2800_read_eeprom_efuse: 16 bytes a kick, the first in DATA3 */
    for (unsigned i = 0; i < 256; i += 8) {
        rt_w(h, EFUSE_CTRL, i << 17 | BIT(30));
        g_assert_cmphex(rt_r(h, EFUSE_CTRL) & BIT(30), ==, 0);
        for (int k = 0; k < 4; k++) {
            stl_le_p(ee + 2 * i + 4 * k, rt_r(h, EFUSE_DATA0 + 12 - 4 * k));
        }
    }
    g_assert_cmphex(lduw_le_p(ee), ==, 0x5370);         /* EEPROM_CHIP_ID */
    g_assert(!memcmp(ee + 4, sta, 6));                  /* EEPROM_MAC_ADDR_0 */
    g_assert_cmphex(lduw_le_p(ee + 2 * 0x1a), ==, 0x0011);
    g_assert_cmphex(lduw_le_p(ee + 2 * 0x1b) & 0x0100, ==, 0x0100);
    g_assert_cmpint(ctrl(h, 1, USB_DIR_IN | USB_TYPE_VENDOR, USB_EEPROM_READ,
                         0, 0, sizeof(ee), ee), ==, sizeof(ee));
    qtest_quit(h->qts);
    g_free(h);
}

static void test_firmware(const void *data)
{
    Host *h = boot("");

    radio_up(h);
    /* the BBP answers the driver's wait (not 0, not 0xff), keeps writes */
    g_assert_cmphex(bbp_r(h, 0), !=, 0);
    g_assert_cmphex(bbp_r(h, 0), !=, 0xff);
    rt_w(h, BBP_CSR_CFG, 105 << 8 | 0x3c | BIT(17) | BIT(19));
    g_assert_cmphex(bbp_r(h, 105), ==, 0x3c);
    rf_w(h, 17, 0x5a);
    g_assert_cmphex(rf_r(h, 17), ==, 0x5a);
    /* the TX status FIFO has nothing to say */
    g_assert_cmphex(txsta_r(h) & 1, ==, 0);
    qtest_quit(h->qts);
    g_free(h);
}

static void test_scan(const void *data)
{
    Host *h = boot(",psk=passphrase1");
    Rx rx;
    uint8_t probe[24 + 2 + 10] = { };
    const uint8_t *ie;

    radio_up(h);
    set_channel(h, 6);
    rx_frame(h, is_beacon, &rx);
    g_assert(!memcmp(rx.f + 16, bssid, 6) || rx.f[16] != 0);
    g_assert(rx.rxd & BIT(6));                          /* RXD_BROADCAST */
    g_assert_cmpuint(extract32(rx.rxwi[0], 0, 8), ==, 0xff);
    ie = rx.f + 24 + 12;
    g_assert_cmpuint(ie[0], ==, 0);
    g_assert_cmpuint(ie[1], ==, 3);
    g_assert(!memcmp(ie + 2, "lab", 3));
    /* WLAN capability: privacy, so the beacon carries the RSN element */
    g_assert_cmphex(lduw_le_p(rx.f + 24 + 10) & BIT(4), ==, BIT(4));
    /* the RSSI the driver converts to -45 dBm: -12 - RSSI0 */
    g_assert_cmpuint(extract32(rx.rxwi[2], 0, 8), ==, 33);

    /* a probe request with the wildcard SSID, from the station */
    mgmt_hdr(probe, 0x0040, bcast);
    memcpy(probe + 16, bcast, 6);
    probe[24] = 0;
    probe[25] = 0;
    tx_frame(h, probe, 26, 24, 0xff, false, 1, 0);
    rx_frame(h, is_probe_resp, &rx);
    g_assert(!memcmp(rx.f + 4, sta, 6));
    g_assert(!memcmp(rx.f + 24 + 12 + 2, "lab", 3));
    /* the broadcast probe wanted no ack, and the chip says it went */
    g_assert_cmphex(txsta_r(h), ==,
                    1 | 1 << 1 | 1 << 5 | 0xff << 8);
    g_assert_cmphex(txsta_r(h) & 1, ==, 0);
    qtest_quit(h->qts);
    g_free(h);
}

static void join(Host *h)
{
    uint8_t f[64] = { };
    Rx rx;
    unsigned n;

    radio_up(h);
    set_channel(h, 6);

    mgmt_hdr(f, 0x00b0, bssid);
    stw_le_p(f + 24, 0);        /* open system */
    stw_le_p(f + 26, 1);        /* transaction 1 */
    tx_frame(h, f, 30, 24, 0xff, true, 2, 0);
    rx_frame(h, is_auth, &rx);
    g_assert_cmphex(lduw_le_p(rx.f + 24 + 2), ==, 2);
    g_assert_cmphex(lduw_le_p(rx.f + 24 + 4), ==, 0);
    g_assert_cmphex(rx.rxd & BIT(4), ==, BIT(4));       /* to me */
    g_assert_cmphex(rx.rxd & BIT(7), ==, BIT(7));       /* my BSS */
    g_assert_cmphex(txsta_r(h), ==,
                    1 | 2 << 1 | 1 << 5 | 1 << 7 | 0xff << 8);

    memset(f, 0, sizeof(f));
    mgmt_hdr(f, 0x0000, bssid);
    stw_le_p(f + 24, 0x0431);   /* capability: ESS, short preamble */
    stw_le_p(f + 26, 10);       /* listen interval */
    f[28] = 0;
    f[29] = 3;
    memcpy(f + 30, "lab", 3);
    n = 33;
    tx_frame(h, f, n, 24, 0xff, true, 3, 0);
    rx_frame(h, is_assoc_resp, &rx);
    g_assert_cmphex(lduw_le_p(rx.f + 24 + 2), ==, 0);
    g_assert_cmphex(txsta_r(h) & 1, ==, 1);
}

/* An ARP request for the user network's gateway, QoS data to the AP */
static void arp_request(Host *h, unsigned pid)
{
    uint8_t f[26 + 8 + 28] = { };
    uint8_t *p = f;

    stw_le_p(p, 0x0088 | 0x0100);       /* QoS data, to DS */
    memcpy(p + 4, bssid, 6);
    memcpy(p + 10, sta, 6);
    memcpy(p + 16, bcast, 6);
    p += 26;
    memcpy(p, "\xaa\xaa\x03\x00\x00\x00\x08\x06", 8);
    p += 8;
    stw_be_p(p, 1);                     /* Ethernet */
    stw_be_p(p + 2, 0x0800);
    p[4] = 6;
    p[5] = 4;
    stw_be_p(p + 6, 1);                 /* request */
    memcpy(p + 8, sta, 6);
    p[14] = 10;
    p[17] = 15;
    p[16] = 2;
    p[15] = 0;
    p[24] = 10;
    p[27] = 2;
    p[26] = 2;
    p[25] = 0;
    tx_frame(h, f, sizeof(f), 26, 0xff, true, pid, 7);
}

static void test_traffic(const void *data)
{
    Host *h = boot("");
    Rx rx;

    join(h);
    arp_request(h, 4);
    rx_frame(h, is_data, &rx);
    /* from the AP to the station, three addresses, LLC/SNAP, ARP reply */
    g_assert_cmphex(lduw_le_p(rx.f) & 0x0300, ==, 0x0200);
    g_assert(!memcmp(rx.f + 4, sta, 6));
    g_assert_cmphex(rx.rxd & BIT(1), ==, BIT(1));       /* RXD_DATA */
    g_assert(!memcmp(rx.f + 24, "\xaa\xaa\x03\x00\x00\x00\x08\x06", 8));
    g_assert_cmphex(lduw_be_p(rx.f + 24 + 8 + 6), ==, 2);       /* reply */
    g_assert(!memcmp(rx.f + 24 + 8 + 14, "\x0a\x00\x02\x02", 4));
    /* the request's TX status: the QoS header needed an L2 pad */
    g_assert_cmphex(txsta_r(h) & 1, ==, 1);
    qtest_quit(h->qts);
    g_free(h);
}

/*
 * TX_STA_FIFO holds 16 results: with it full the chip takes no more
 * frames (the bulk OUT is NAKed) until the driver reads one
 */
static void test_txfull(const void *data)
{
    Host *h = boot("");
    uint8_t probe[26] = { };
    uint8_t buf[2048] = { };
    uint32_t hcint = 0;
    unsigned n, left;

    radio_up(h);
    set_channel(h, 6);
    mgmt_hdr(probe, 0x0040, bcast);
    memcpy(probe + 16, bcast, 6);
    for (unsigned i = 0; i < 16; i++) {
        tx_frame(h, probe, 26, 24, 0xff, false, 1 + i % 15, 0);
    }
    /* the 17th, on channel 1 so the control reads can go on channel 0 */
    n = 16 + 24 + 2;
    stl_le_p(buf, ROUND_UP(n, 4));
    stl_le_p(buf + 8, 26 << 16 | 0xff << 8 | 1 << 28);
    memcpy(buf + 20, probe, 26);
    n = 4 + ROUND_UP(n, 4) + 4;
    qtest_memwrite(h->qts, DATA_BUF + 0x2000, buf, n);
    reg_w(h, HCINT(1), 0xffffffff);
    reg_w(h, HCTSIZ(1), n | (1 << TSIZ_PKTCNT_SHIFT) |
                        (TSIZ_SC_MC_PID_DATA0 << TSIZ_SC_MC_PID_SHIFT));
    reg_w(h, HCDMA(1), DATA_BUF + 0x2000);
    reg_w(h, HCCHAR(1), 512 | (1 << HCCHAR_EPNUM_SHIFT) |
                        (USB_ENDPOINT_XFER_BULK << HCCHAR_EPTYPE_SHIFT) |
                        (1 << HCCHAR_DEVADDR_SHIFT) | HCCHAR_CHENA);
    for (int i = 0; i < 20; i++) {
        qtest_clock_step(h->qts, 1000000);
    }
    hcint = reg_r(h, HCINT(1));
    g_assert_cmphex(hcint & HCINTMSK_NAK, ==, HCINTMSK_NAK);
    g_assert_cmphex(hcint & HCINTMSK_XFERCOMPL, ==, 0);
    /* a result read makes room */
    g_assert_cmphex(txsta_r(h) & 1, ==, 1);
    for (int i = 0; i < 5000 && !(reg_r(h, HCINT(1)) & HCINTMSK_XFERCOMPL);
         i++) {
        qtest_clock_step(h->qts, 1000000);
    }
    g_assert_cmphex(reg_r(h, HCINT(1)) & HCINTMSK_XFERCOMPL, ==,
                    HCINTMSK_XFERCOMPL);
    /* 15 left of the first 16, and the 17th's: all there, none lost */
    for (left = 0; txsta_r(h) & 1; left++) {
    }
    g_assert_cmpuint(left, ==, 16);
    qtest_quit(h->qts);
    g_free(h);
}

static void test_nokey(const void *data)
{
    Host *h = boot("");
    Rx rx;
    uint8_t f[26 + 8 + 28] = { };

    join(h);
    /* the AP saw nothing: a protected frame needs the key the WCID names */
    memcpy(f, "\x88\x41", 2);
    memcpy(f + 4, bssid, 6);
    memcpy(f + 10, sta, 6);
    memcpy(f + 16, bcast, 6);
    tx_frame(h, f, sizeof(f), 26, 0, true, 5, 7);
    g_assert_cmphex(txsta_r(h), ==,
                    1 | 5 << 1 | 1 << 7 | 0 << 8 | 7 << 16);
    /* and what came before it still answers */
    arp_request(h, 6);
    rx_frame(h, is_data, &rx);
    g_assert_cmphex(txsta_r(h) & 1, ==, 1);
    qtest_quit(h->qts);
    g_free(h);
}

static void wait_status(QTestState *qts, const char *key, const char *busy)
{
    for (int i = 0; i < 6000; i++) {
        QDict *rsp = qtest_qmp(qts, "{ 'execute': %s }", key);
        QDict *ret = qdict_get_qdict(rsp, "return");
        const char *st = qdict_get_try_str(ret, "status");
        bool done = st && strcmp(st, busy) && strcmp(st, "setup") &&
                    strcmp(st, "device");

        if (done) {
            g_assert_cmpstr(st, !=, "failed");
            qobject_unref(rsp);
            return;
        }
        qobject_unref(rsp);
        g_usleep(10000);
    }
    g_assert_not_reached();
}

static void test_migrate(const void *data)
{
    const char *cmd = "-machine ingenic-a1 -netdev user,id=w0 "
                      "-device rt5370,bus=usb-bus.1,port=1,mac=" STA_MAC
                      ",bssid=52:54:00:00:00:01,ssid=lab,channel=6,netdev=w0";
    g_autofree char *path = g_strdup_printf("%s/rt5370-migrate-%d.state",
                                            g_get_tmp_dir(), getpid());
    g_autofree char *uri = g_strdup_printf("file:%s", path);
    Host src = { }, dst = { };
    Rx rx;

    src.qts = qtest_init(cmd);
    enumerate(&src);
    join(&src);
    arp_request(&src, 7);
    rx_frame(&src, is_data, &rx);
    rf_w(&src, 20, 0xa5);
    qtest_qmp_assert_success(src.qts, "{ 'execute': 'stop' }");
    qtest_qmp_assert_success(src.qts, "{ 'execute': 'migrate', 'arguments': "
                             "{ 'uri': %s } }", uri);
    wait_status(src.qts, "query-migrate", "active");

    dst.qts = qtest_initf("%s -incoming %s", cmd, uri);
    wait_status(dst.qts, "query-status", "inmigrate");
    qtest_qmp_assert_success(dst.qts, "{ 'execute': 'cont' }");
    /* the device kept its address, firmware, registers and the AP's state */
    g_assert_cmphex(rt_r(&dst, MAC_CSR0), ==, 0x53900502);
    g_assert_cmphex(rt_r(&dst, PBF_SYS_CTRL) & BIT(7), ==, BIT(7));
    g_assert_cmphex(rt_r(&dst, MAC_ADDR_DW0), ==, ldl_le_p(sta));
    g_assert_cmphex(rf_r(&dst, 20), ==, 0xa5);
    /* the join survived: the station can still send to the user network */
    arp_request(&dst, 8);
    rx_frame(&dst, is_data, &rx);
    g_assert(!memcmp(rx.f + 4, sta, 6));

    qtest_quit(dst.qts);
    qtest_quit(src.qts);
    unlink(path);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    if (!qtest_has_machine("ingenic-a1") || !qtest_has_device("rt5370")) {
        return g_test_run();
    }
    qtest_add_data_func("rt5370/probe", NULL, test_probe);
    qtest_add_data_func("rt5370/firmware", NULL, test_firmware);
    qtest_add_data_func("rt5370/scan", NULL, test_scan);
    qtest_add_data_func("rt5370/traffic", NULL, test_traffic);
    qtest_add_data_func("rt5370/txfull", NULL, test_txfull);
    qtest_add_data_func("rt5370/nokey", NULL, test_nokey);
    qtest_add_data_func("rt5370/migrate", NULL, test_migrate);
    return g_test_run();
}
