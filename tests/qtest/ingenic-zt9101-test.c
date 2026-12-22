/*
 * QTest testcase for the ZTop ZT9101 USB Wi-Fi
 *
 * The test is the A1's DWC2 host driver with the vendor driver's eyes on
 * the chip: it enumerates either version, powers it on through its
 * registers, downloads both firmware images (one with a wrong checksum
 * first) and waits for the MCU to say it runs, then talks to it in
 * commands: version, eFuse, channel, MAC and BSSID, keys. It hears the
 * access point's beacons through the BSSID filter, joins an open network
 * with the frames the driver sends (probe, authenticate, associate),
 * carries an ARP request to the user network and its reply back, sees a
 * frame it has no key for lost, and beacons for a client to join. The
 * machine is then saved and loaded with the chip in the state it was in.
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

/* usb_ctrl_read and usb_ctrl_write: the register in wValue */
#define REQ_REG         5
#define REG_MCU         0x94
#define REG_PWR         0xac
#define REG_FINISH      0x3e8
#define REG_INT         0x3f0

#define EP_IN           1
#define EP_MGMT         2
#define EP_DATA         3

#define TYPE_CMD        0
#define TYPE_FW         1
#define TYPE_DATA       3

#define CMD_READ_VERSION    0x01
#define CMD_SET_HWREG       0x1c
#define CMD_GET_HWREG       0x1d
#define CMD_GET_CHNLBW_MODE 0x43
#define CMD_CHNLBW_MODE     0x48
#define CMD_FW_INIT         0x4b
#define CMD_SET_BSSID       0x55
#define CMD_SET_BCN         0x56
#define CMD_SET_OP_MODE     0x58
#define CMD_SET_MLME_SITE   0x5b
#define CMD_SEC_WRITE_CAM   0x68
#define CMD_CHECK_TXBUFF    0x6c
#define CMD_EFUSE_GET       0xaf

#define STA_MAC     "52:54:00:12:34:56"
#define ZT_ARGS     "bus=usb-bus.1,port=1,mac=" STA_MAC \
                    ",bssid=52:54:00:00:00:01,ssid=lab,channel=6,netdev=w0"
static const uint8_t sta[6] = { 0x52, 0x54, 0x00, 0x12, 0x34, 0x56 };
static const uint8_t bssid[6] = { 0x52, 0x54, 0x00, 0x00, 0x00, 0x01 };
static const uint8_t bcast[6] = { 0xff, 0xff, 0xff, 0xff, 0xff, 0xff };

typedef struct {
    QTestState *qts;
    bool v30;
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

static uint32_t zt_r(Host *h, uint16_t addr, unsigned len)
{
    uint8_t d[4] = { };

    g_assert_cmpint(ctrl(h, 1, USB_DIR_IN | USB_TYPE_VENDOR, REQ_REG, addr, 0,
                         len, d), ==, len);
    return ldl_le_p(d);
}

static void zt_w(Host *h, uint16_t addr, unsigned len, uint32_t v)
{
    uint8_t d[4];

    stl_le_p(d, v);
    ctrl(h, 1, USB_DIR_OUT | USB_TYPE_VENDOR, REQ_REG, addr, 0, len, d);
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

static Host *boot(bool v30, const char *extra)
{
    Host *h = g_new0(Host, 1);

    h->v30 = v30;
    h->qts = qtest_initf("-machine ingenic-a1 -netdev user,id=w0 "
                         "-device zt9101," ZT_ARGS ",version=%d%s",
                         v30 ? 30 : 20, extra);
    enumerate(h);
    return h;
}

static void down(Host *h)
{
    qtest_quit(h->qts);
    g_free(h);
}

static void bulk_out(Host *h, unsigned ep, const uint8_t *d, unsigned len)
{
    qtest_memwrite(h->qts, DATA_BUF, d, len);
    g_assert_cmpuint(xfer(h, 1, ep, USB_ENDPOINT_XFER_BULK, false,
                          TSIZ_SC_MC_PID_DATA0, DATA_BUF, len), ==, len);
}

static uint16_t xor16(const uint8_t *p, unsigned words)
{
    uint16_t sum = 0;

    for (unsigned i = 0; i < words; i++) {
        sum ^= lduw_le_p(p + 2 * i);
    }
    return sum;
}

/* io_txdesc_chksum: over the 18 bytes before it */
static void send_desc(Host *h, unsigned ep, uint8_t *buf, unsigned len)
{
    stl_le_p(buf + 8, (ldl_le_p(buf + 8) & 0xffff0000) | len);
    stw_le_p(buf + 18, xor16(buf, 9));
    bulk_out(h, ep, buf, 20 + len);
}

static unsigned bulk_in(Host *h, uint8_t *u, unsigned max)
{
    unsigned n = xfer(h, 1, EP_IN, USB_ENDPOINT_XFER_BULK, true,
                      TSIZ_SC_MC_PID_DATA0, DATA_BUF, max);

    qtest_memread(h->qts, DATA_BUF, u, n);
    return n;
}

/* power_on, then zt_hw_mcu_disable and zt_hw_mcu_enable */
static void power_on(Host *h)
{
    g_assert_cmphex(zt_r(h, REG_PWR, 1) & 0x10, ==, 0);
    zt_w(h, REG_PWR, 1, 0x00);
    zt_w(h, REG_PWR, 1, 0x01);
    g_assert_cmphex(zt_r(h, REG_PWR, 1) & 0x10, ==, 0x10);
    zt_w(h, REG_MCU, 1, zt_r(h, REG_MCU, 1) & 0x18);
    zt_w(h, REG_MCU, 1, zt_r(h, REG_MCU, 1) | 0x06);
    /* "efuse setting error" */
    g_assert_cmphex(zt_r(h, 0xf4, 1) & 1, ==, 0);
}

/*
 * hif_write_firmware: 488 byte blocks, the last ending in the checksum;
 * the status the chip answers with. @bad breaks the image's checksum (2)
 * or a descriptor's (1).
 */
static unsigned fw_load(Host *h, unsigned which, unsigned len, unsigned bad)
{
    g_autofree uint8_t *fw = g_malloc0(len);
    uint8_t buf[512], u[4096];
    unsigned n;

    for (unsigned i = 0; i < len; i++) {
        fw[i] = i * 7 + (i >> 8) + which;
    }
    for (unsigned off = 0; off < len; off += n) {
        bool last = len - off <= 488;

        n = last ? len - off : 488;
        memset(buf, 0, sizeof(buf));
        stl_le_p(buf, TYPE_FW | (off ? 0 : BIT(11)) | (last ? BIT(10) : 0) |
                      which << 12 | BIT(18));
        memcpy(buf + 20, fw + off, n);
        if (last) {
            stl_le_p(buf + 20 + n, xor16(fw, len / 2) ^ (bad == 2));
        }
        stl_le_p(buf + 8, n + (last ? 4 : 0));
        stw_le_p(buf + 18, xor16(buf, 9) ^ (bad == 1 && !off));
        bulk_out(h, EP_DATA, buf, 20 + n + (last ? 4 : 0));
    }
    g_assert_cmpuint(bulk_in(h, u, sizeof(u)), ==, 20);
    g_assert_cmpuint(u[0] & 3, ==, TYPE_FW);
    g_assert_cmpuint(lduw_le_p(u + 4) & 0x3fff, ==, 4);
    return u[16];
}

/* zt_hw_mcu_startup and fwdl_cmd_get_status: whether the MCU answers */
static bool mcu_start(Host *h)
{
    zt_w(h, REG_MCU, 1, zt_r(h, REG_MCU, 1) | 0x01);
    zt_w(h, REG_FINISH, 4, 0x12345678);
    zt_w(h, REG_INT, 1, 1);
    return zt_r(h, REG_FINISH, 4) == 0x55;
}

/* hif_write_cmd; frames heard meanwhile are passed over, as it does */
static void command(Host *h, uint32_t cmd, const uint32_t *a, unsigned n,
                    uint8_t *r, unsigned rn)
{
    uint8_t buf[512] = { }, u[4096];

    stl_le_p(buf, TYPE_CMD | BIT(18));
    stl_le_p(buf + 20, cmd);
    stl_le_p(buf + 24, n);
    stl_le_p(buf + 28, rn);
    for (unsigned i = 0; i < n; i++) {
        stl_le_p(buf + 32 + 4 * i, a[i]);
    }
    send_desc(h, EP_DATA, buf, 12 + 4 * n);
    for (int tries = 0; tries < 200; tries++) {
        unsigned len = bulk_in(h, u, sizeof(u));

        if ((u[0] & 3) == TYPE_CMD) {
            /* zt_rx_cmd_check */
            g_assert_cmpuint(len, ==, 16 + (lduw_le_p(u + 4) & 0x3fff));
            g_assert_cmpuint(len, ==, 16 + 8 + 4 * rn);
            if (rn) {
                memcpy(r, u + 24, 4 * rn);
            }
            return;
        }
    }
    g_assert_not_reached();
}

#define CMD(_h, _cmd, ...)                                              \
    do {                                                                \
        const uint32_t _a[] = { __VA_ARGS__ };                          \
                                                                        \
        command(_h, _cmd, _a, ARRAY_SIZE(_a), NULL, 0);                 \
    } while (0)

static uint32_t command1(Host *h, uint32_t cmd, uint32_t a)
{
    uint8_t r[4];

    command(h, cmd, &a, 1, r, 1);
    return ldl_le_p(r);
}

/* What zt_hw_info_set_default_cfg does before the radio carries a frame */
static void radio_up(Host *h)
{
    power_on(h);
    g_assert_cmpuint(fw_load(h, 0, 2000, 0), ==, 0);
    g_assert_cmpuint(fw_load(h, 1, 976 + 4, 0), ==, 0);
    g_assert(mcu_start(h));
    CMD(h, CMD_FW_INIT, 8, sta[0], sta[1], sta[2], sta[3], sta[4], sta[5],
        0, 0);
}

static void set_channel(Host *h, unsigned ch)
{
    CMD(h, CMD_CHNLBW_MODE, 0, ch, 0, 0, 1, 1, 1);
}

typedef struct {
    uint8_t f[2048];
    unsigned len;
    uint32_t rxd[6];
    uint8_t phy[32];
} Rx;

/* The next frame of frame control @fc: zt_rx_get_pkt_len_and_check_valid */
static void rx_frame(Host *h, uint16_t mask, uint16_t fc, Rx *rx)
{
    for (int tries = 0; tries < 400; tries++) {
        uint8_t u[4096];
        unsigned n = bulk_in(h, u, sizeof(u));

        g_assert_cmpuint(u[0] & 3, ==, TYPE_DATA);
        for (int i = 0; i < 6; i++) {
            rx->rxd[i] = ldl_le_p(u + 4 * i);
        }
        g_assert_cmpuint(extract32(rx->rxd[0], 14, 4), ==, 4);
        g_assert_cmpuint(extract32(rx->rxd[0], 2, 8), ==, 0);
        rx->len = extract32(rx->rxd[1], 0, 14);
        g_assert_cmpuint(n, ==, 24 + 32 + rx->len);
        g_assert_cmphex(rx->rxd[5] >> 16, ==, h->v30 ? xor16(u, 11) : 0);
        memcpy(rx->phy, u + 24, 32);
        memcpy(rx->f, u + 56, rx->len);
        if ((lduw_le_p(rx->f) & mask) == fc) {
            g_assert_cmpuint(extract32(rx->rxd[4], 0, 12), ==,
                             lduw_le_p(rx->f + 22) >> 4);
            return;
        }
    }
    g_assert_not_reached();
}

static void mgmt_hdr(uint8_t *f, uint16_t fc, const uint8_t *da)
{
    stw_le_p(f, fc);
    memcpy(f + 4, da, 6);
    memcpy(f + 10, sta, 6);
    memcpy(f + 16, bssid, 6);
}

/* nic_mgmt_frame_xmit, or with @dw3 a data frame or a beacon */
static void tx_frame(Host *h, unsigned ep, const uint8_t *f, unsigned len,
                     uint32_t dw3)
{
    uint8_t buf[2048] = { };

    stl_le_p(buf, TYPE_DATA | BIT(18));
    stl_le_p(buf + 8, BIT(16));
    stl_le_p(buf + 12, dw3);
    memcpy(buf + 20, f, len);
    send_desc(h, ep, buf, len);
}

#define DW3_MGMT        (2 << 11 | BIT(15))
#define DW3_BEACON      (1 << 11 | BIT(14) | BIT(15))
#define DW3_AES         (3 << 3)

static void test_probe(const void *data)
{
    Host *h = boot(data != NULL, "");
    uint8_t d[18], cfg[80];

    g_assert_cmpint(ctrl(h, 1, USB_DIR_IN, USB_REQ_GET_DESCRIPTOR, 0x0100, 0,
                         18, d), ==, 18);
    g_assert_cmphex(lduw_le_p(d + 8), ==, 0x350b);
    g_assert_cmphex(lduw_le_p(d + 10), ==, h->v30 ? 0x9106 : 0x9101);

    /* one vendor interface, bulk IN 1, bulk OUT 2 and 3 */
    g_assert_cmpint(ctrl(h, 1, USB_DIR_IN, USB_REQ_GET_DESCRIPTOR, 0x0200, 0,
                         sizeof(cfg), cfg), ==, 39);
    g_assert_cmphex(cfg[9 + 4], ==, 3);
    g_assert(!memcmp(cfg + 9 + 5, "\xff\xff\xff", 3));
    g_assert_cmphex(cfg[18 + 2], ==, 0x81);
    g_assert_cmphex(cfg[25 + 2], ==, 0x02);
    g_assert_cmphex(cfg[32 + 2], ==, 0x03);
    down(h);
}

static void test_firmware(const void *data)
{
    Host *h = boot(data != NULL, "");
    uint8_t r[53 * 4];
    uint32_t a;

    power_on(h);
    g_assert(!mcu_start(h));
    /* a checksum wrong in the image, in a descriptor, then neither */
    g_assert_cmpuint(fw_load(h, 0, 2000, 2), ==, 2);
    g_assert_cmpuint(fw_load(h, 0, 2000, 1), ==, 1);
    g_assert_cmpuint(fw_load(h, 0, 2000, 0), ==, 0);
    /* one image is not enough */
    g_assert(!mcu_start(h));
    g_assert_cmpuint(fw_load(h, 1, 980, 0), ==, 0);
    g_assert(mcu_start(h));

    g_assert_cmpuint(command1(h, CMD_READ_VERSION, h->v30), ==,
                     h->v30 ? 30 : 20);
    /* zt_mcu_efuse_get: the data is after the first byte */
    a = 1;
    command(h, CMD_EFUSE_GET, &a, 1, r, 53);
    g_assert(!memcmp(r + 1, sta, 6));
    a = 2;
    command(h, CMD_EFUSE_GET, &a, 1, r, 53);
    g_assert_cmphex(lduw_le_p(r + 1), ==, 0x350b);
    a = 8;
    command(h, CMD_EFUSE_GET, &a, 1, r, 53);
    g_assert_cmphex(r[1], ==, 0xff);
    g_assert_cmpuint(command1(h, CMD_CHECK_TXBUFF, 0) & 0xff, ==, 1);

    /* power_off: the firmware goes with the power */
    a = zt_r(h, REG_PWR, 4) | BIT(22);
    zt_w(h, REG_PWR, 4, a);
    zt_w(h, REG_PWR, 4, a &= ~BIT(11));
    zt_w(h, REG_PWR, 4, a &= ~BIT(10));
    g_assert_cmphex(zt_r(h, REG_PWR, 4) & BIT(11), ==, 0);
    zt_w(h, REG_PWR, 4, a | BIT(10));
    g_assert_cmphex(zt_r(h, REG_PWR, 4) & BIT(11), ==, BIT(11));
    zt_w(h, REG_PWR, 1, 0);
    power_on(h);
    g_assert(!mcu_start(h));
    down(h);
}

static void test_scan(const void *data)
{
    Host *h = boot(data != NULL, ",psk=passphrase1");
    uint8_t probe[26] = { }, r[12];
    Rx rx;

    radio_up(h);
    CMD(h, CMD_SET_MLME_SITE, 1, 0, 0, 8, 0, 0x01000000, 0);
    set_channel(h, 6);
    command(h, CMD_GET_CHNLBW_MODE, NULL, 0, r, 3);
    g_assert_cmpuint(ldl_le_p(r), ==, 6);
    rx_frame(h, 0xffff, 0x0080, &rx);
    g_assert(!memcmp(rx.f + 16, bssid, 6));
    g_assert(!memcmp(rx.f + 24 + 12, "\x00\x03lab", 5));
    g_assert_cmphex(lduw_le_p(rx.f + 24 + 10) & BIT(4), ==, BIT(4));
    /* a CCK frame, and what cal_ant_cck_rssi_pwr makes -40 dBm of */
    g_assert_cmpuint(extract32(rx.rxd[2], 0, 7), ==, 0);
    g_assert_cmphex(rx.phy[3], ==, 0x31);

    mgmt_hdr(probe, 0x0040, bcast);
    memcpy(probe + 16, bcast, 6);
    tx_frame(h, EP_MGMT, probe, 26, DW3_MGMT | BIT(14));
    rx_frame(h, 0xffff, 0x0050, &rx);
    g_assert(!memcmp(rx.f + 4, sta, 6));

    /* with the filter on and another BSSID, the beacons stop */
    CMD(h, CMD_SET_BSSID, 0, 2, 0, 0, 0, 0, 9);
    CMD(h, CMD_SET_MLME_SITE, 0, 0, 0, 8, 0, 0x01000000, 0);
    for (int i = 0; i < 400; i++) {
        qtest_clock_step(h->qts, 1000000);
    }
    tx_frame(h, EP_MGMT, probe, 26, DW3_MGMT | BIT(14));
    rx_frame(h, 0, 0, &rx);
    g_assert_cmphex(lduw_le_p(rx.f), ==, 0x0050);
    down(h);
}

static void join(Host *h)
{
    uint8_t f[64] = { };
    Rx rx;

    radio_up(h);
    set_channel(h, 6);
    CMD(h, CMD_SET_BSSID, 0, bssid[0], bssid[1], bssid[2], bssid[3], bssid[4],
        bssid[5]);

    mgmt_hdr(f, 0x00b0, bssid);
    stw_le_p(f + 26, 1);        /* open system, transaction 1 */
    tx_frame(h, EP_MGMT, f, 30, DW3_MGMT);
    rx_frame(h, 0xffff, 0x00b0, &rx);
    g_assert_cmphex(lduw_le_p(rx.f + 24 + 2), ==, 2);
    g_assert_cmphex(lduw_le_p(rx.f + 24 + 4), ==, 0);

    memset(f, 0, sizeof(f));
    mgmt_hdr(f, 0x0000, bssid);
    stw_le_p(f + 24, 0x0431);   /* capability: ESS, short preamble */
    stw_le_p(f + 26, 10);       /* listen interval */
    memcpy(f + 28, "\x00\x03lab", 5);
    tx_frame(h, EP_MGMT, f, 33, DW3_MGMT);
    rx_frame(h, 0xffff, 0x0010, &rx);
    g_assert_cmphex(lduw_le_p(rx.f + 24 + 2), ==, 0);
}

/*
 * An ARP request for the user network's gateway: in the clear, or with
 * @aes behind a CCMP header for the chip to encrypt
 */
static void arp_request(Host *h, bool aes)
{
    uint8_t f[26 + 8 + 8 + 28] = { };
    uint8_t *p = f;

    stw_le_p(p, 0x0188 | (aes ? 0x4000 : 0));   /* QoS data, to DS */
    memcpy(p + 4, bssid, 6);
    memcpy(p + 10, sta, 6);
    memcpy(p + 16, bcast, 6);
    p += 26;
    if (aes) {
        p[0] = 1;
        p[3] = 0x20;
        p += 8;
    }
    memcpy(p, "\xaa\xaa\x03\x00\x00\x00\x08\x06", 8);
    p += 8;
    memcpy(p, "\x00\x01\x08\x00\x06\x04\x00\x01", 8);
    memcpy(p + 8, sta, 6);
    memcpy(p + 14, "\x0a\x00\x02\x0f", 4);
    memcpy(p + 24, "\x0a\x00\x02\x02", 4);
    tx_frame(h, EP_DATA, f, p + 28 - f, aes ? DW3_AES : 0);
}

static void arp_reply(Host *h)
{
    Rx rx;

    rx_frame(h, 0x000c, 0x0008, &rx);
    g_assert_cmphex(lduw_le_p(rx.f) & 0x0300, ==, 0x0200);
    g_assert(!memcmp(rx.f + 4, sta, 6));
    g_assert(!memcmp(rx.f + 24, "\xaa\xaa\x03\x00\x00\x00\x08\x06", 8));
    g_assert_cmphex(lduw_be_p(rx.f + 24 + 8 + 6), ==, 2);       /* reply */
    g_assert(!memcmp(rx.f + 24 + 8 + 14, "\x0a\x00\x02\x02", 4));
    /* OFDM, and the gain and power the driver reads -40 dBm from */
    g_assert_cmpuint(extract32(rx.rxd[2], 0, 7), ==, 0x0b);
    g_assert_cmpuint((rx.phy[0] & 0x3f) * 2 - 110 + 40, ==, 0);
    g_assert_cmpuint((rx.phy[2] >> 1) - 110 + 40, ==, 0);
}

static void test_traffic(const void *data)
{
    Host *h = boot(data != NULL, "");

    join(h);
    arp_request(h, false);
    arp_reply(h);
    down(h);
}

/* A frame for the AES engine needs a key, and the receiver's */
static void test_nokey(const void *data)
{
    Host *h = boot(data != NULL, "");
    uint32_t cam[28] = { 4, 4, 0, 1, 0, 0 };
    Rx rx;

    join(h);
    /* no more beacons, so what comes next is an answer */
    CMD(h, CMD_SET_BSSID, 0, 2, 0, 0, 0, 0, 9);
    for (int pass = 0; pass < 2; pass++) {
        arp_request(h, true);
        for (int i = 0; i < 6; i++) {
            cam[6 + i] = bssid[i];
        }
        cam[12] = 0x55;         /* the second time round: a wrong key */
        command(h, CMD_SEC_WRITE_CAM, cam, ARRAY_SIZE(cam), NULL, 0);
    }
    arp_request(h, false);
    arp_reply(h);
    /* one reply to three requests */
    arp_request(h, false);
    rx_frame(h, 0, 0, &rx);
    g_assert_cmphex(lduw_be_p(rx.f + 24 + 8 + 6), ==, 2);
    down(h);
}

/* An access point: a beacon downloaded and let out brings a client */
static void test_ap(const void *data)
{
    Host *h = boot(data != NULL, ",client-netdev=c0,"
                   "client-mac=52:55:ac:10:00:fa -netdev user,id=c0");
    uint8_t f[128] = { };
    Rx rx;

    radio_up(h);
    CMD(h, CMD_SET_OP_MODE, 3, 0, 0xaa, 0x01000000, 0);
    set_channel(h, 1);
    CMD(h, CMD_SET_HWREG, 9, 0);
    g_assert_cmpuint(command1(h, CMD_GET_HWREG, 9), ==, 0);
    mgmt_hdr(f, 0x0080, bcast);
    memcpy(f + 16, sta, 6);
    stw_le_p(f + 32, 100);
    stw_le_p(f + 34, 0x0001);
    memcpy(f + 36, "\x00\x06portal", 8);
    tx_frame(h, EP_MGMT, f, 44, DW3_BEACON);
    g_assert_cmpuint(command1(h, CMD_GET_HWREG, 9), ==, 1);
    CMD(h, CMD_SET_BCN, 1, 0);
    rx_frame(h, 0xffff, 0x00b0, &rx);
    g_assert(!memcmp(rx.f + 4, sta, 6));
    g_assert(!memcmp(rx.f + 10, "\x52\x55\xac\x10\x00\xfa", 6));

    /* the driver restarts a chip that hears nobody, and keeps its beacon */
    zt_w(h, REG_PWR, 1, 0);
    radio_up(h);
    set_channel(h, 1);
    CMD(h, CMD_SET_BCN, 1, 0);
    rx_frame(h, 0xffff, 0x00b0, &rx);
    g_assert(!memcmp(rx.f + 4, sta, 6));
    down(h);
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
                      "-device zt9101," ZT_ARGS;
    g_autofree char *path = g_strdup_printf("%s/zt9101-migrate-%d.state",
                                            g_get_tmp_dir(), getpid());
    g_autofree char *uri = g_strdup_printf("file:%s", path);
    Host src = { }, dst = { };

    src.qts = qtest_init(cmd);
    enumerate(&src);
    join(&src);
    arp_request(&src, false);
    arp_reply(&src);
    zt_w(&src, 0x200, 4, 0xa5a55a5a);
    qtest_qmp_assert_success(src.qts, "{ 'execute': 'stop' }");
    qtest_qmp_assert_success(src.qts, "{ 'execute': 'migrate', 'arguments': "
                             "{ 'uri': %s } }", uri);
    wait_status(src.qts, "query-migrate", "active");

    dst.qts = qtest_initf("%s -incoming %s", cmd, uri);
    wait_status(dst.qts, "query-status", "inmigrate");
    qtest_qmp_assert_success(dst.qts, "{ 'execute': 'cont' }");
    /* the registers, the running firmware, its channel, MAC and the join */
    g_assert_cmphex(zt_r(&dst, 0x200, 4), ==, 0xa5a55a5a);
    g_assert_cmphex(zt_r(&dst, REG_PWR, 1) & 0x10, ==, 0x10);
    g_assert_cmpuint(command1(&dst, CMD_READ_VERSION, 0), ==, 20);
    arp_request(&dst, false);
    arp_reply(&dst);

    qtest_quit(dst.qts);
    qtest_quit(src.qts);
    unlink(path);
}

int main(int argc, char **argv)
{
    static const struct {
        const char *name;
        void (*fn)(const void *data);
    } tests[] = {
        { "probe", test_probe },
        { "firmware", test_firmware },
        { "scan", test_scan },
        { "traffic", test_traffic },
        { "nokey", test_nokey },
        { "ap", test_ap },
    };

    g_test_init(&argc, &argv, NULL);
    if (!qtest_has_machine("ingenic-a1") || !qtest_has_device("zt9101")) {
        return g_test_run();
    }
    for (int i = 0; i < ARRAY_SIZE(tests); i++) {
        g_autofree char *v20 = g_strdup_printf("zt9101/v20/%s", tests[i].name);
        g_autofree char *v30 = g_strdup_printf("zt9101/v30/%s", tests[i].name);

        qtest_add_data_func(v20, NULL, tests[i].fn);
        qtest_add_data_func(v30, "v30", tests[i].fn);
    }
    qtest_add_data_func("zt9101/migrate", NULL, test_migrate);
    return g_test_run();
}
