/*
 * QTest testcase for the AltoBeam ATBM6041 and ATBM6441 SDIO Wi-Fi
 *
 * The card sits on a T41's SDHCI, which the test drives as a driver does:
 * the SDIO enumeration, then function 1's host interface registers, with
 * the chip's memory behind them and a queue of WSM messages each way. The
 * Hera parts' own (IoT) firmware starts at power-on, behind four messages
 * their drivers take for debris, and answers in its own dialect: a join
 * with an SSID and a key, a scan, the keep-alive check. The 6441 adds its
 * MCU: the UART frames, the PIR line, and the line that wakes the SoC for
 * the reasons the host asked to hear of. The 6461 is the 6441's successor on
 * a T23: its driver sends the Wi-Fi 6 header and talks to the RTOS beside
 * the Wi-Fi firmware through a general command.
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include <glib/gstdio.h>
#include <sys/un.h>
#include "libqtest.h"
#include "qemu/bitops.h"
#include "qemu/bswap.h"
#include "qobject/qdict.h"

#define SDHCI           0x13060000

/* the standard host controller's registers */
#define SD_BLKSIZE      0x04
#define SD_BLKCNT       0x06
#define SD_ARG          0x08
#define SD_XFER         0x0c
#define SD_CMD          0x0e
#define SD_RESP         0x10
#define SD_DATA         0x20
#define SD_POWER        0x29
#define SD_CLOCK        0x2c
#define SD_INT          0x30
#define SD_INT_EN       0x34
#define SD_INT_CMD      BIT(0)
#define SD_INT_XFER     BIT(1)
#define SD_INT_RDY_RD   BIT(5)
#define SD_INT_RDY_WR   BIT(4)

#define XFER_READ       0x10
#define XFER_BLKCNT     0x02
#define XFER_MULTI      0x20

/* function 1's registers, at four bytes each */
#define HIF_CONFIG      0x00
#define HIF_CONTROL     0x04
#define HIF_QUEUE       0x08
#define HIF_AHB_DPORT   0x0c
#define HIF_SRAM_BASE   0x10
#define HIF_SRAM_DPORT  0x14
#define CONFIG_CPU_RESET BIT(14)
#define CONFIG_IRQ      (BIT(16) | BIT(17))

#define CHIP_VERSION    0x0acc017c
#define XMITED          0x09000100

#define WSM_STARTUP     0x0801
#define WSM_EVENT       0x0805

#define TX_ALIGN        256

/* the header of a message from the host: 8 bytes, 32 for the 6461's driver */
static size_t tx_hdr = 8;

#define RTOS_MAGIC      0xacaccacaU
#define WSM_CUSTOMER    0x0038
#define WSM_CUSTOMER_SZ 532

static uint32_t sd_cmd(QTestState *qts, unsigned cmd, uint32_t arg,
                       unsigned flags)
{
    qtest_writel(qts, SDHCI + SD_INT, 0xffffffff);
    qtest_writel(qts, SDHCI + SD_ARG, arg);
    qtest_writew(qts, SDHCI + SD_CMD, cmd << 8 | flags);
    g_assert_cmphex(qtest_readl(qts, SDHCI + SD_INT) & SD_INT_CMD, ==,
                    SD_INT_CMD);
    return qtest_readl(qts, SDHCI + SD_RESP);
}

static uint8_t sd_io_direct(QTestState *qts, bool write, unsigned fn,
                            unsigned addr, uint8_t val)
{
    return sd_cmd(qts, 52, (uint32_t)write << 31 | fn << 28 | addr << 9 | val,
                  0x02) & 0xff;
}

/*
 * CMD53 through the buffer data port, a word at a time: in byte mode up to
 * 512 bytes, in 512-byte blocks for more
 */
static void sd_io_extended(QTestState *qts, bool write, unsigned addr,
                           uint8_t *buf, size_t len)
{
    bool blocks = len > 512;
    unsigned count = blocks ? len / 512 : len & 0x1ff;
    uint32_t rdy = write ? SD_INT_RDY_WR : SD_INT_RDY_RD;
    uint32_t arg = (uint32_t)write << 31 | 1 << 28 | (uint32_t)blocks << 27 |
                   BIT(26) | addr << 9 | count;

    g_assert_true(!blocks || len % 512 == 0);
    qtest_writew(qts, SDHCI + SD_BLKSIZE, blocks ? 512 : len);
    qtest_writew(qts, SDHCI + SD_BLKCNT, blocks ? count : 1);
    qtest_writew(qts, SDHCI + SD_XFER, (write ? 0 : XFER_READ) |
                 (blocks ? XFER_BLKCNT | XFER_MULTI : 0));
    qtest_writel(qts, SDHCI + SD_INT, 0xffffffff);
    qtest_writel(qts, SDHCI + SD_ARG, arg);
    qtest_writew(qts, SDHCI + SD_CMD, 53 << 8 | 0x22);
    for (size_t i = 0; i < len; i += 4) {
        if (!(i % 512)) {
            g_assert_cmphex(qtest_readl(qts, SDHCI + SD_INT) & rdy, ==, rdy);
        }
        if (write) {
            qtest_writel(qts, SDHCI + SD_DATA, ldl_le_p(buf + i));
        } else {
            stl_le_p(buf + i, qtest_readl(qts, SDHCI + SD_DATA));
        }
    }
    g_assert_cmphex(qtest_readl(qts, SDHCI + SD_INT) & SD_INT_XFER, ==,
                    SD_INT_XFER);
}

static uint32_t hif_read(QTestState *qts, unsigned reg)
{
    uint8_t b[4];

    sd_io_extended(qts, false, reg, b, 4);
    return ldl_le_p(b);
}

static void hif_write(QTestState *qts, unsigned reg, uint32_t val)
{
    uint8_t b[4];

    stl_le_p(b, val);
    sd_io_extended(qts, true, reg, b, 4);
}

static uint32_t chip_read(QTestState *qts, uint32_t addr)
{
    hif_write(qts, HIF_SRAM_BASE, addr);
    return hif_read(qts, HIF_AHB_DPORT);
}

/* Power the bus and take the card up as a driver does */
static void sdio_enumerate(QTestState *qts)
{
    uint32_t r;

    qtest_writeb(qts, SDHCI + SD_POWER, 0x0f);
    qtest_writel(qts, SDHCI + SD_INT_EN, 0xffffffff);
    qtest_writew(qts, SDHCI + SD_CLOCK, 0x0001);
    g_assert_cmphex(qtest_readw(qts, SDHCI + SD_CLOCK) & 0x2, ==, 0x2);
    qtest_writew(qts, SDHCI + SD_CLOCK, 0x0007);
    sd_cmd(qts, 0, 0, 0);
    sd_cmd(qts, 5, 0, 0x02);
    r = sd_cmd(qts, 5, 0x200000, 0x02);
    g_assert_cmphex(r & BIT(31), ==, BIT(31));
    r = sd_cmd(qts, 3, 0, 0x02);
    sd_cmd(qts, 7, r & 0xffff0000, 0x03);
    /* vendor 0x007a, from the CIS the driver reads; enable function 1 */
    sd_io_direct(qts, true, 0, 0x02, 0x02);
    g_assert_cmphex(sd_io_direct(qts, false, 0, 0x03, 0), ==, 0x02);
    sd_io_direct(qts, true, 0, 0x04, 0x02);
    /* function 1 moves blocks of 512 bytes: FBR 0x110 */
    sd_io_direct(qts, true, 0, 0x110, 0x00);
    sd_io_direct(qts, true, 0, 0x111, 0x02);
}

/* Hold the CPU and let go of it as the 60xx drivers do, or not at all */
/* what QEMU's user network leases: 10.0.2.15/24 by 10.0.2.2, DNS 10.0.2.3 */
static const uint8_t slirp_lease[16] = {
    10, 0, 2, 15, 255, 255, 255, 0, 10, 0, 2, 2, 10, 0, 2, 3,
};

static void irq_enable(QTestState *qts)
{
    hif_write(qts, HIF_CONFIG, CONFIG_IRQ);
}

typedef struct Msg {
    uint16_t id;
    uint8_t body[2048];
    size_t len;
} Msg;

/* The next message from the chip, its length from CONTROL */
static bool msg_pop(QTestState *qts, Msg *m)
{
    uint32_t ctl = hif_read(qts, HIF_CONTROL);
    unsigned words = (ctl & 0xfff) | (ctl >> 14 & 3) << 12;
    uint8_t buf[2048];
    size_t len;

    if (!words) {
        return false;
    }
    len = ROUND_UP(words * 2 + 2, TX_ALIGN);
    sd_io_extended(qts, false, HIF_QUEUE, buf, len > 512 ? ROUND_UP(len, 512)
                                                         : len);
    m->len = lduw_le_p(buf) - 4;
    m->id = lduw_le_p(buf + 2) & 0x1fff;
    memcpy(m->body, buf + 4, MIN(m->len, sizeof(m->body)));
    return true;
}

/* A message for the chip: a header ending in the length and id, the body */
static void msg_push(QTestState *qts, uint16_t id, const void *body,
                     size_t len)
{
    uint8_t buf[2048] = {};
    size_t total = ROUND_UP(tx_hdr + len, TX_ALIGN);

    g_assert_cmpuint(total, <=, sizeof(buf));
    stw_le_p(buf + tx_hdr - 4, tx_hdr + len);
    stw_le_p(buf + tx_hdr - 2, id);
    memcpy(buf + tx_hdr, body, len);
    sd_io_extended(qts, true, HIF_QUEUE, buf, total > 512 ? ROUND_UP(total, 512)
                                                          : total);
}

/* Take the debris and the startup indication the IoT firmware begins with */
static void iot_startup(QTestState *qts, Msg *m)
{
    qtest_clock_step(qts, 500 * 1000000LL);
    for (int i = 0; i < 4; i++) {
        g_assert_true(msg_pop(qts, m));
        g_assert_cmphex(m->id, ==, 0);
    }
    g_assert_true(msg_pop(qts, m));
    g_assert_cmphex(m->id, ==, WSM_STARTUP);
    /* the firmware's version tells the driver which sleep it has */
    g_assert_cmpuint(lduw_le_p(m->body + 18), ==, 14000);
    g_assert_false(msg_pop(qts, m));
}

static void request(QTestState *qts, Msg *m, uint16_t id, const void *body,
                    size_t len)
{
    msg_push(qts, id, body, len);
    g_assert_true(msg_pop(qts, m));
    g_assert_cmphex(m->id, ==, id | 0x400);
}

/* A request whose answer the host leaves in the queue */
static void request_nopop(QTestState *qts, uint16_t id, const void *body,
                          size_t len)
{
    msg_push(qts, id, body, len);
}

static void test_ids(const void *data)
{
    QTestState *qts = qtest_initf("-machine ingenic-t41 "
                                  "-device %s,bus=msc0", (const char *)data);

    sdio_enumerate(qts);
    g_assert_cmphex(chip_read(qts, CHIP_VERSION) & 0xff, ==, 0x64);
    qtest_quit(qts);
}

/* The 6461: a stock chip's version, 0xb3 */
static void test_ids_6461(const void *data)
{
    QTestState *qts = qtest_init("-machine ingenic-t41 "
                                 "-device atbm6461,bus=msc0");

    sdio_enumerate(qts);
    g_assert_cmphex(chip_read(qts, CHIP_VERSION) & 0xff, ==, 0xb3);
    qtest_quit(qts);
}

/*
 * The 6041 with its 60xx driver holds the CPU, downloads firmware and lets
 * go: no debris, the other firmware's version, its dialect
 */
/* The 6461 has the IoT firmware of the Hera parts behind the wider header */
static void test_6461_startup(const void *data)
{
    QTestState *qts = qtest_init("-machine ingenic-t41 "
                                 "-device atbm6461,bus=msc0");
    uint8_t cfg[2];
    Msg m;

    tx_hdr = 32;
    sdio_enumerate(qts);
    irq_enable(qts);
    iot_startup(qts, &m);
    stw_le_p(cfg, 167);
    request(qts, &m, 0x0002, cfg, 2);
    g_assert_cmpuint(m.len, ==, 167);
    tx_hdr = 8;
    qtest_quit(qts);
}

/* A command to the RTOS: its id and payload in the 532 bytes of a request */
static void rtos(QTestState *qts, Msg *m, uint32_t id, const void *payload,
                 size_t len)
{
    uint8_t req[WSM_CUSTOMER_SZ] = {};
    uint32_t crc = ~0;

    stl_le_p(req, RTOS_MAGIC);
    stl_le_p(req + 4, id);
    if (len) {
        memcpy(req + 16, payload, len);
    }
    /* the zlib CRC, without its last inversion */
    for (size_t i = 0; i < len; i++) {
        crc ^= req[16 + i];
        for (int b = 0; b < 8; b++) {
            crc = crc & 1 ? crc >> 1 ^ 0xedb88320 : crc >> 1;
        }
    }
    stl_le_p(req + 8, crc);
    stl_le_p(req + 12, len);
    request(qts, m, WSM_CUSTOMER, req, sizeof(req));
    g_assert_cmpuint(m->len, ==, WSM_CUSTOMER_SZ);
    g_assert_cmphex((uint32_t)ldl_le_p(m->body), ==, RTOS_MAGIC);
    g_assert_cmpuint(ldl_le_p(m->body + 4), ==, id);
    /* the return code */
    g_assert_cmpuint(ldl_le_p(m->body + 12), ==, 0);
}

static void test_6461_rtos(const void *data)
{
    QTestState *qts = qtest_init("-machine ingenic-t41 "
                                 "-device atbm6461,bus=msc0,battery=87,"
                                 "battery-mv=3950,charging=true");
    uint8_t v[4];
    Msg m;

    tx_hdr = 32;
    sdio_enumerate(qts);
    irq_enable(qts);
    iot_startup(qts, &m);

    /* the count the driver reads starts at the buffers, then follows it */
    g_assert_cmpuint(chip_read(qts, XMITED), ==, 16);
    rtos(qts, &m, 0x24, NULL, 0);
    g_assert_cmpuint(chip_read(qts, XMITED), ==, 17);
    g_assert_cmpuint(ldl_le_p(m.body + 16), ==, 5);
    g_assert_cmpstr((char *)m.body + 20, ==, "qemu");
    rtos(qts, &m, 0x1a, NULL, 0);
    g_assert_cmpuint(ldl_le_p(m.body + 16), ==, 12);
    g_assert_cmpuint(ldl_le_p(m.body + 20), ==, 87);
    g_assert_cmpuint(ldl_le_p(m.body + 24), ==, 3950);
    g_assert_cmpuint(ldl_le_p(m.body + 28), ==, 1);
    /* a setting is read back */
    stl_le_p(v, 600);
    rtos(qts, &m, 0x45, v, 4);
    g_assert_cmpuint(ldl_le_p(m.body + 16), ==, 0);
    rtos(qts, &m, 0x44, NULL, 0);
    g_assert_cmpuint(ldl_le_p(m.body + 16), ==, 4);
    g_assert_cmpuint(ldl_le_p(m.body + 20), ==, 600);
    tx_hdr = 8;
    qtest_quit(qts);
}

/* The RTOS joins the access point itself, for a key it was given */
static void test_6461_connect(const void *data)
{
    QTestState *qts = qtest_init("-machine ingenic-t41 -netdev user,id=w0 "
                                 "-device atbm6461,bus=msc0,ssid=lab,"
                                 "psk=passphrase1,netdev=w0");
    uint8_t c[108] = {};
    Msg m;

    tx_hdr = 32;
    sdio_enumerate(qts);
    irq_enable(qts);
    iot_startup(qts, &m);

    stl_le_p(c, 1);
    strcpy((char *)c + 4, "lab");
    strcpy((char *)c + 40, "passphrase1");
    rtos(qts, &m, 0x02, c, sizeof(c));
    qtest_clock_step(qts, 200 * 1000000LL);
    g_assert_true(msg_pop(qts, &m));
    g_assert_cmphex(m.id, ==, WSM_EVENT);
    g_assert_cmpuint(ldl_le_p(m.body), ==, 1);
    g_assert_cmpstr((char *)m.body + 4, ==, "lab");
    g_assert_cmpmem(m.body + 4 + 44, 12, slirp_lease, 12);

    /* a key that is not the access point's is refused */
    strcpy((char *)c + 40, "wrong-key-1");
    rtos(qts, &m, 0x02, c, sizeof(c));
    qtest_clock_step(qts, 200 * 1000000LL);
    g_assert_true(msg_pop(qts, &m));
    g_assert_cmpuint(ldl_le_p(m.body), ==, 14);
    tx_hdr = 8;
    qtest_quit(qts);
}

static void test_download(const void *data)
{
    QTestState *qts = qtest_initf("-machine ingenic-t41 -device atbm6041,"
                                  "bus=msc0");
    uint8_t fw[4] = { 1, 2, 3, 4 }, cfg[2] = {};
    Msg m;

    sdio_enumerate(qts);
    hif_write(qts, HIF_CONFIG, CONFIG_CPU_RESET);
    hif_write(qts, HIF_SRAM_BASE, 0x00010000);
    sd_io_extended(qts, true, HIF_SRAM_DPORT, fw, sizeof(fw));
    hif_write(qts, HIF_CONFIG, CONFIG_IRQ);
    qtest_clock_step(qts, 500 * 1000000LL);
    g_assert_true(msg_pop(qts, &m));
    g_assert_cmphex(m.id, ==, WSM_STARTUP);
    g_assert_cmpuint(lduw_le_p(m.body + 18), ==, 15000);
    g_assert_false(msg_pop(qts, &m));
    /* 0x0003 is a generic request here, not a join: the answer echoes it */
    request(qts, &m, 0x0003, cfg, 2);
    g_assert_cmpuint(m.len, ==, 256);
    qtest_quit(qts);
}

/*
 * The ATBM6162S of a Pan v4, as its driver logs it: chip
 * version 0x30 (Oceanus), firmwareExCap 2 (Wi-Fi 6, no BLE 5), and the
 * efuse data version 5, dcxo 0x38, gains 5, 6, 6, Tj 0x25, supply 0, then
 * the MAC. The byte before them, "specific", is not logged: assumed 0.
 */
static void test_6162s(void)
{
    QTestState *qts = qtest_init("-machine ingenic-t41 -device atbm6162s,"
                                 "bus=msc0,mac=02:00:00:62:16:2e");
    static const uint8_t efuse[] = { 0, 5, 0x38, 5, 6, 6, 0x25, 0, 0,
                                     0x02, 0x00, 0x00, 0x62, 0x16, 0x2e };
    uint8_t fw[4] = { 1, 2, 3, 4 }, mib[2];
    Msg m;

    tx_hdr = 32;
    sdio_enumerate(qts);
    g_assert_cmphex(chip_read(qts, CHIP_VERSION) & 0xff, ==, 0x30);
    hif_write(qts, HIF_CONFIG, CONFIG_CPU_RESET);
    hif_write(qts, HIF_SRAM_BASE, 0x00010000);
    sd_io_extended(qts, true, HIF_SRAM_DPORT, fw, sizeof(fw));
    hif_write(qts, HIF_CONFIG, CONFIG_IRQ);
    qtest_clock_step(qts, 500 * 1000000LL);
    g_assert_true(msg_pop(qts, &m));
    g_assert_cmphex(m.id, ==, WSM_STARTUP);
    g_assert_cmphex(ldl_le_p(m.body + 168), ==, 2);
    stw_le_p(mib, 0x103c);
    request(qts, &m, 0x0005, mib, 2);
    g_assert_cmpmem(m.body + 8, sizeof(efuse), efuse, sizeof(efuse));
    tx_hdr = 8;
    qtest_quit(qts);
}

/*
 * The BLE host's HCI commands travel in one WSM request the driver sends
 * without waiting for a confirm; the controller answers each with a command
 * complete in message 0x904, and nothing else: a confirm of the request id
 * would find no command pending in the driver (Wyze Bulb Cam, every 10 s)
 */
static void test_6062s_ble(void)
{
    QTestState *qts = qtest_init("-machine ingenic-t41 -device atbm6062s,"
                                 "bus=msc0,mac=02:00:00:60:62:01");
    static const uint8_t reset[] = { 1, 0x03, 0x0c, 0 };
    static const uint8_t addr[] = { 1, 0x09, 0x10, 0 };
    static const uint8_t bogus[] = { 1, 0x55, 0x55, 0 };
    uint8_t fw[4] = { 1, 2, 3, 4 };
    Msg m;

    tx_hdr = 32;
    sdio_enumerate(qts);
    hif_write(qts, HIF_CONFIG, CONFIG_CPU_RESET);
    hif_write(qts, HIF_SRAM_BASE, 0x00010000);
    sd_io_extended(qts, true, HIF_SRAM_DPORT, fw, sizeof(fw));
    hif_write(qts, HIF_CONFIG, CONFIG_IRQ);
    qtest_clock_step(qts, 500 * 1000000LL);
    g_assert_true(msg_pop(qts, &m));
    g_assert_cmphex(m.id, ==, WSM_STARTUP);

    msg_push(qts, 0x09c0, reset, sizeof(reset));
    g_assert_true(msg_pop(qts, &m));
    g_assert_cmphex(m.id, ==, 0x0904);
    g_assert_cmpuint(m.len, ==, 7);
    g_assert_cmpmem(m.body, 7,
                    ((uint8_t[]){ 0x04, 0x0e, 4, 1, 3, 0x0c, 0 }), 7);
    g_assert_false(msg_pop(qts, &m));

    msg_push(qts, 0x09c0, addr, sizeof(addr));
    g_assert_true(msg_pop(qts, &m));
    g_assert_cmphex(m.id, ==, 0x0904);
    g_assert_cmpuint(m.len, ==, 13);
    g_assert_cmpmem(m.body + 7, 6,
                    ((uint8_t[]){ 0x01, 0x62, 0x60, 0x00, 0x00, 0x02 }), 6);
    g_assert_false(msg_pop(qts, &m));

    msg_push(qts, 0x09c0, bogus, sizeof(bogus));
    g_assert_true(msg_pop(qts, &m));
    g_assert_cmphex(m.body[6], ==, 1);
    g_assert_false(msg_pop(qts, &m));
    tx_hdr = 8;
    qtest_quit(qts);
}

/*
 * The firmware joins, takes a lease from the network behind the access
 * point, and only then tells the host, with the lease in the event
 */
static void test_join(const void *data)
{
    QTestState *qts = qtest_initf("-machine ingenic-t41 -netdev user,id=w0 "
                                  "-device %s,bus=msc0,ssid=lab,"
                                  "psk=passphrase1,netdev=w0",
                                  (const char *)data);
    uint8_t join[108] = {};
    uint8_t cfg[2];
    Msg m;

    sdio_enumerate(qts);
    irq_enable(qts);
    iot_startup(qts, &m);

    /* the config the host reads: not connected */
    stw_le_p(cfg, 128);
    request(qts, &m, 0x0002, cfg, 2);
    g_assert_cmpuint(m.len, ==, 128);
    g_assert_cmpuint(m.body[10], ==, 0);

    /* the right key joins, in an event the driver reads the link from */
    join[7] = 3;
    memcpy(join + 8, "lab", 3);
    join[40] = 4;
    join[41] = 11;
    memcpy(join + 44, "passphrase1", 11);
    request(qts, &m, 0x0003, join, sizeof(join));
    qtest_clock_step(qts, 200 * 1000000LL);
    g_assert_true(msg_pop(qts, &m));
    g_assert_cmphex(m.id, ==, WSM_EVENT);
    g_assert_cmpuint(ldl_le_p(m.body), ==, 1);
    g_assert_cmpstr((char *)m.body + 4, ==, "lab");
    g_assert_cmpuint(m.body[4 + 32], ==, 3);
    /* struct HostConnectEvent: the address, the mask, the gateway, DNS */
    g_assert_cmpmem(m.body + 4 + 44, 16, slirp_lease, 16);
    g_assert_cmpuint(ldl_le_p(m.body + 4 + 60), ==, 0);
    g_assert_false(msg_pop(qts, &m));
    request(qts, &m, 0x0002, cfg, 2);
    g_assert_cmpuint(m.body[10], ==, 1);
    g_assert_cmpmem(m.body + 32 + 44, 12, slirp_lease, 12);

    /* the wrong one does not */
    join[44] = 'P';
    request(qts, &m, 0x0003, join, sizeof(join));
    qtest_clock_step(qts, 200 * 1000000LL);
    g_assert_true(msg_pop(qts, &m));
    g_assert_cmpuint(ldl_le_p(m.body), ==, 14);
    g_assert_cmpuint(m.body[4], ==, 1);
    qtest_quit(qts);
}

/*
 * The firmware reports in once after power. The I/O reset a host starts
 * its enumeration with (RES, CCCR 0x06 bit 3) does not restart it: what
 * the host had not read yet is still there, and nothing comes twice. A
 * machine reset is a power cycle.
 */
static void test_startup_once(const void *data)
{
    QTestState *qts = qtest_initf("-machine ingenic-t41 "
                                  "-device %s,bus=msc0", (const char *)data);
    Msg m;

    sdio_enumerate(qts);
    irq_enable(qts);
    qtest_clock_step(qts, 500 * 1000000LL);
    for (int i = 0; i < 2; i++) {
        g_assert_true(msg_pop(qts, &m));
        g_assert_cmphex(m.id, ==, 0);
    }

    sd_io_direct(qts, true, 0, 0x06, 0x08);
    sdio_enumerate(qts);
    irq_enable(qts);
    qtest_clock_step(qts, 500 * 1000000LL);
    for (int i = 0; i < 2; i++) {
        g_assert_true(msg_pop(qts, &m));
        g_assert_cmphex(m.id, ==, 0);
    }
    g_assert_true(msg_pop(qts, &m));
    g_assert_cmphex(m.id, ==, WSM_STARTUP);
    g_assert_false(msg_pop(qts, &m));

    qtest_system_reset(qts);
    sdio_enumerate(qts);
    irq_enable(qts);
    iot_startup(qts, &m);
    qtest_quit(qts);
}

/*
 * The host's word that its network is up, and data for the firmware's
 * application, are taken without an answer; the request after them is
 * answered as ever
 */
static void test_no_confirm(const void *data)
{
    QTestState *qts = qtest_initf("-machine ingenic-t41 "
                                  "-device %s,bus=msc0", (const char *)data);
    bool wide = !strcmp(data, "atbm6461");
    uint8_t body[16] = {};
    uint8_t cfg[2];
    Msg m;

    tx_hdr = wide ? 32 : 8;
    sdio_enumerate(qts);
    irq_enable(qts);
    iot_startup(qts, &m);

    msg_push(qts, 0x003d, body, 4);
    g_assert_false(msg_pop(qts, &m));
    msg_push(qts, 0x0028, body, sizeof(body));
    g_assert_false(msg_pop(qts, &m));
    qtest_clock_step(qts, 100 * 1000000LL);
    g_assert_false(msg_pop(qts, &m));

    stw_le_p(cfg, 128);
    request(qts, &m, 0x0002, cfg, 2);
    g_assert_cmpuint(m.len, ==, 128);
    tx_hdr = 8;
    qtest_quit(qts);
}

/*
 * The driver may fill as many input buffers as the startup indication
 * counts, and learns of the ones the firmware has posted again from an
 * event: one for each third of them, with the count since power-on. A
 * buffer is posted when its request's answer has been read, or at once
 * when there is none. A host that reads the count itself turns the event
 * off in its host config.
 */
static void test_input_chan(const void *data)
{
    QTestState *qts = qtest_initf("-machine ingenic-t41 "
                                  "-device %s,bus=msc0", (const char *)data);
    uint8_t hostcfg[20] = {};
    uint8_t body[4] = {};
    uint8_t cfg[2];
    Msg m;

    sdio_enumerate(qts);
    irq_enable(qts);
    qtest_clock_step(qts, 500 * 1000000LL);
    for (int i = 0; i < 4; i++) {
        g_assert_true(msg_pop(qts, &m));
    }
    g_assert_true(msg_pop(qts, &m));
    g_assert_cmphex(m.id, ==, WSM_STARTUP);
    g_assert_cmpuint(lduw_le_p(m.body), ==, 32);

    stw_le_p(cfg, 128);
    for (int i = 0; i < 9; i++) {
        request(qts, &m, 0x0002, cfg, 2);
        g_assert_cmpuint(m.body[16], ==, 32);
        g_assert_false(msg_pop(qts, &m));
    }
    /* the tenth: 32 at power-on and ten since */
    request(qts, &m, 0x0002, cfg, 2);
    g_assert_true(msg_pop(qts, &m));
    g_assert_cmphex(m.id, ==, WSM_EVENT);
    g_assert_cmpuint(m.len, ==, 508);
    g_assert_cmpuint(ldl_le_p(m.body), ==, 3);
    g_assert_cmpuint(ldl_le_p(m.body + 4), ==, 42);

    /* requests without an answer count as they are taken */
    for (int i = 0; i < 9; i++) {
        msg_push(qts, 0x003d, body, sizeof(body));
        g_assert_false(msg_pop(qts, &m));
    }
    msg_push(qts, 0x0028, body, sizeof(body));
    g_assert_true(msg_pop(qts, &m));
    g_assert_cmphex(m.id, ==, WSM_EVENT);
    g_assert_cmpuint(ldl_le_p(m.body), ==, 3);
    g_assert_cmpuint(ldl_le_p(m.body + 4), ==, 52);

    /* MSG_F0_EVENT_TXCFM_CANCEL in the first word of flags */
    stl_le_p(hostcfg + 4, 1);
    request(qts, &m, 0x0005, hostcfg, sizeof(hostcfg));
    for (int i = 0; i < 12; i++) {
        request(qts, &m, 0x0002, cfg, 2);
        g_assert_false(msg_pop(qts, &m));
    }
    qtest_quit(qts);
}

/*
 * No DHCP server behind the access point: the link is up, as the config
 * shows, but the host hears of no connection while the firmware asks on
 */
static void test_join_no_lease(const void *data)
{
    QTestState *qts = qtest_initf("-machine ingenic-t41 "
                                  "-device %s,bus=msc0,ssid=lab,"
                                  "psk=passphrase1", (const char *)data);
    uint8_t join[108] = {};
    uint8_t cfg[2];
    Msg m;

    sdio_enumerate(qts);
    irq_enable(qts);
    iot_startup(qts, &m);

    join[7] = 3;
    memcpy(join + 8, "lab", 3);
    join[40] = 4;
    join[41] = 11;
    memcpy(join + 44, "passphrase1", 11);
    request(qts, &m, 0x0003, join, sizeof(join));
    qtest_clock_step(qts, 10000 * 1000000LL);
    g_assert_false(msg_pop(qts, &m));
    stw_le_p(cfg, 128);
    request(qts, &m, 0x0002, cfg, 2);
    g_assert_cmpuint(m.body[10], ==, 1);
    g_assert_cmpuint(ldl_le_p(m.body + 32 + 44), ==, 0);
    qtest_quit(qts);
}

static void test_scan(const void *data)
{
    QTestState *qts = qtest_initf("-machine ingenic-t41 "
                                  "-device %s,bus=msc0,ssid=lab,"
                                  "psk=passphrase1,channel=11",
                                  (const char *)data);
    uint8_t state[2], scan[4] = {};
    uint8_t info[8 + 47 * 30] = {};
    Msg m;

    sdio_enumerate(qts);
    irq_enable(qts);
    iot_startup(qts, &m);

    request(qts, &m, 0x000a, scan, sizeof(scan));
    stw_le_p(state, 8);
    request(qts, &m, 0x0029, state, 2);
    g_assert_cmpuint(m.body[4], ==, 1);
    qtest_clock_step(qts, 300 * 1000000LL);
    request(qts, &m, 0x0029, state, 2);
    g_assert_cmpuint(m.body[4], ==, 0);

    request(qts, &m, 0x000b, info, sizeof(info));
    g_assert_cmpuint(lduw_le_p(m.body + 4), ==, 1);
    g_assert_cmpstr((char *)m.body + 8, ==, "lab");
    g_assert_cmpuint(m.body[8 + 40], ==, 11);
    /* RSN and encrypted */
    g_assert_cmphex(m.body[8 + 41], ==, 0x44);
    qtest_quit(qts);
}

/* A host that sleeps and asked to be woken by the PIR is told why */
static void test_wake(const void *data)
{
    g_autofree char *dir = g_dir_make_tmp("atbm-XXXXXX", NULL);
    g_autofree char *sock = g_build_filename(dir, "uart", NULL);
    QTestState *qts = qtest_initf("-machine ingenic-t41 "
                                  "-chardev socket,id=u0,path=%s,server=on,"
                                  "wait=off "
                                  "-device %s,id=w,bus=msc0,chardev=u0,"
                                  "battery=64,battery-mv=3900",
                                  sock, (const char *)data);
    uint8_t ps[12] = {}, ev[8] = {}, alive[16] = {};
    uint8_t rx[16];
    uint8_t req[4] = { 0x7b, 0x04, 0x45, 0xc5 };
    struct sockaddr_un addr = { .sun_family = AF_UNIX };
    int fd = socket(AF_UNIX, SOCK_STREAM, 0);
    Msg m;
    ssize_t n;

    g_assert(fd >= 0);
    g_strlcpy(addr.sun_path, sock, sizeof(addr.sun_path));
    g_assert(connect(fd, (struct sockaddr *)&addr, sizeof(addr)) == 0);
    qtest_irq_intercept_out_named(qts, "/machine/peripheral/w", "wake");

    sdio_enumerate(qts);
    irq_enable(qts);
    iot_startup(qts, &m);

    /* the app's power info request, answered over the UART */
    g_assert_cmpint(write(fd, req, sizeof(req)), ==, sizeof(req));
    qtest_clock_step(qts, 10 * 1000000LL);
    n = read(fd, rx, sizeof(rx));
    g_assert_cmpint(n, ==, 16);
    g_assert_cmphex(rx[0], ==, 0x7b);
    g_assert_cmpuint(rx[1], ==, 16);
    g_assert_cmphex(rx[2], ==, 0x45);
    g_assert_cmpuint(rx[4], ==, 64);
    g_assert_cmpuint(lduw_le_p(rx + 7), ==, 3900);
    g_assert_cmphex(rx[15], ==, (uint8_t)~(0x7b ^ 16 ^ 0x45 ^ 64 ^
                                           (3900 & 0xff) ^ (3900 >> 8)));

    /* awake, motion is reported but wakes no one */
    qtest_set_irq_in(qts, "/machine/peripheral/w", "pir", 0, 1);
    qtest_clock_step(qts, 10 * 1000000LL);
    n = read(fd, rx, 4);
    g_assert_cmpint(n, ==, 4);
    g_assert_cmphex(rx[2], ==, 0x03);
    g_assert_cmphex(rx[3], ==, 0x83);
    qtest_set_irq_in(qts, "/machine/peripheral/w", "pir", 0, 0);
    g_assert_false(qtest_get_irq(qts, 0));

    /* light sleep, with all the reasons to wake allowed */
    stl_le_p(ev + 4, 0x0f);
    request(qts, &m, 0x0037, ev, sizeof(ev));
    stl_le_p(ps + 8, 2);
    request(qts, &m, 0x0008, ps, sizeof(ps));
    qtest_set_irq_in(qts, "/machine/peripheral/w", "pir", 0, 1);
    g_assert_true(qtest_get_irq(qts, 0));
    g_assert_true(msg_pop(qts, &m));
    g_assert_cmphex(m.id, ==, WSM_EVENT);
    g_assert_cmpuint(ldl_le_p(m.body), ==, 12);
    g_assert_cmpuint(m.body[4], ==, 0);
    qtest_set_irq_in(qts, "/machine/peripheral/w", "pir", 0, 0);

    /* the host's first word lowers the line; sleep again, with a keep-alive */
    request(qts, &m, 0x0002, ps, 2);
    g_assert_false(qtest_get_irq(qts, 0));
    stl_le_p(alive + 8, 1);
    stl_le_p(alive + 12, 2);
    request(qts, &m, 0x003a, alive, sizeof(alive));
    g_assert_cmpuint(ldl_le_p(m.body + 4), ==, 2121);
    stl_le_p(ps + 8, 2);
    request(qts, &m, 0x0008, ps, sizeof(ps));
    /* the link was never joined: two periods unanswered wake the host */
    qtest_clock_step(qts, 2500 * 1000000LL);
    g_assert_true(qtest_get_irq(qts, 0));
    g_assert_true(msg_pop(qts, &m));
    g_assert_cmpuint(ldl_le_p(m.body), ==, 12);
    g_assert_cmpuint(m.body[4], ==, 3);

    close(fd);
    qtest_quit(qts);
    g_remove(sock);
    g_rmdir(dir);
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

/*
 * Save mid-traffic and load into a second QEMU: the join's event, which the
 * host has not read, is still queued, the link is up, a scan under way
 * finishes, and the count of messages taken goes on from where it was.
 */
static void test_migrate(const void *data)
{
    g_autofree char *cmd = g_strdup_printf(
        "-machine ingenic-t41 -netdev user,id=w0 "
        "-device %s,bus=msc0,ssid=lab,psk=passphrase1,channel=11,netdev=w0",
        (const char *)data);
    g_autofree char *path = g_strdup_printf("%s/atbm-migrate-%d.state",
                                            g_get_tmp_dir(), getpid());
    g_autofree char *uri = g_strdup_printf("file:%s", path);
    uint8_t join[108] = {}, scan[4] = {}, state[2], cfg[2];
    QTestState *src, *dst;
    uint32_t xmited;
    Msg m;

    src = qtest_init(cmd);
    sdio_enumerate(src);
    irq_enable(src);
    iot_startup(src, &m);
    join[7] = 3;
    memcpy(join + 8, "lab", 3);
    join[40] = 4;
    join[41] = 11;
    memcpy(join + 44, "passphrase1", 11);
    request(src, &m, 0x0003, join, sizeof(join));
    qtest_clock_step(src, 200 * 1000000LL);
    /* the join's event is unread, and a scan is running */
    request_nopop(src, 0x000a, scan, sizeof(scan));
    xmited = chip_read(src, XMITED);

    qtest_qmp_assert_success(src, "{ 'execute': 'stop' }");
    qtest_qmp_assert_success(src, "{ 'execute': 'migrate', 'arguments': "
                             "{ 'uri': %s } }", uri);
    wait_status(src, "query-migrate", "active");

    dst = qtest_initf("%s -incoming %s", cmd, uri);
    wait_status(dst, "query-status", "inmigrate");
    g_assert_cmpuint(chip_read(dst, XMITED), ==, xmited);

    /* the queue comes out in order: the join's event, the scan's answer */
    g_assert_true(msg_pop(dst, &m));
    g_assert_cmphex(m.id, ==, WSM_EVENT);
    g_assert_cmpuint(ldl_le_p(m.body), ==, 1);
    g_assert_cmpstr((char *)m.body + 4, ==, "lab");
    g_assert_true(msg_pop(dst, &m));
    g_assert_cmphex(m.id, ==, 0x0400 | 0x000a);

    stw_le_p(cfg, 128);
    request(dst, &m, 0x0002, cfg, 2);
    g_assert_cmpuint(m.body[10], ==, 1);
    g_assert_cmpmem(m.body + 32 + 44, 12, slirp_lease, 12);
    /* the scan timer was carried with its deadline */
    qtest_qmp_assert_success(dst, "{ 'execute': 'cont' }");
    /* qtest's clock starts at 0 in each QEMU: a deadline is further off */
    stw_le_p(state, 8);
    request(dst, &m, 0x0029, state, 2);
    g_assert_cmpuint(m.body[4], ==, 1);
    qtest_clock_step(dst, 3000 * 1000000LL);
    request(dst, &m, 0x0029, state, 2);
    g_assert_cmpuint(m.body[4], ==, 0);

    qtest_quit(dst);
    qtest_quit(src);
    unlink(path);
}

/*
 * The RTOS's master watchdog. The SoC's reset shows in its SD host, whose
 * power register goes back to 0.
 */
#define WDT_MS          12000
#define MS              1000000LL

static QTestState *wdt_start(const char *opts, Msg *m)
{
    QTestState *qts = qtest_initf("-machine ingenic-t41 "
                                  "-device atbm6461,bus=msc0%s", opts);

    tx_hdr = 32;
    sdio_enumerate(qts);
    irq_enable(qts);
    iot_startup(qts, m);
    return qts;
}

static void wdt_expect_reset(QTestState *qts, bool reset)
{
    for (int tries = 0; tries < (reset ? 5000 : 50); tries++) {
        if (!qtest_readb(qts, SDHCI + SD_POWER)) {
            g_assert_true(reset);
            return;
        }
        g_usleep(1000);
    }
    g_assert_false(reset);
}

/* Nothing stops it: the SoC is reset at the period, and again a period on */
static void test_6461_wdt_expire(const void *data)
{
    Msg m;
    QTestState *qts = wdt_start("", &m);

    qtest_clock_set(qts, (WDT_MS - 100) * MS);
    wdt_expect_reset(qts, false);
    qtest_clock_set(qts, (WDT_MS + 100) * MS);
    wdt_expect_reset(qts, true);

    qtest_writeb(qts, SDHCI + SD_POWER, 0x0f);
    qtest_clock_set(qts, (2 * WDT_MS - 100) * MS);
    wdt_expect_reset(qts, false);
    qtest_clock_set(qts, (2 * WDT_MS + 100) * MS);
    wdt_expect_reset(qts, true);
    tx_hdr = 8;
    qtest_quit(qts);
}

/* 0x13 stops it, a feed does not start it, 0x12 starts it from then */
static void test_6461_wdt_disable(const void *data)
{
    Msg m;
    QTestState *qts = wdt_start("", &m);

    rtos(qts, &m, 0x13, NULL, 0);
    rtos(qts, &m, 0x15, NULL, 0);
    qtest_clock_set(qts, 40000 * MS);
    wdt_expect_reset(qts, false);
    rtos(qts, &m, 0x12, NULL, 0);
    qtest_clock_set(qts, (40000 + WDT_MS - 100) * MS);
    wdt_expect_reset(qts, false);
    qtest_clock_set(qts, (40000 + WDT_MS + 100) * MS);
    wdt_expect_reset(qts, true);
    tx_hdr = 8;
    qtest_quit(qts);
}

/* 0x14 gives the period in seconds and 0x15 feeds a running one */
static void test_6461_wdt_feed(const void *data)
{
    Msg m;
    QTestState *qts = wdt_start("", &m);
    uint8_t v[4];

    stl_le_p(v, 5);
    rtos(qts, &m, 0x14, v, 4);
    qtest_clock_set(qts, 4500 * MS);
    rtos(qts, &m, 0x15, NULL, 0);
    qtest_clock_set(qts, 9400 * MS);
    wdt_expect_reset(qts, false);
    qtest_clock_set(qts, 9600 * MS);
    wdt_expect_reset(qts, true);
    tx_hdr = 8;
    qtest_quit(qts);
}

/*
 * The chip does not see the SoC reboot: the watchdog runs on to its
 * deadline, and one that was stopped stays stopped
 */
static void test_6461_wdt_soc_reset(const void *data)
{
    Msg m;
    QTestState *qts = wdt_start("", &m);

    qtest_clock_set(qts, 5000 * MS);
    qtest_system_reset(qts);
    qtest_writeb(qts, SDHCI + SD_POWER, 0x0f);
    qtest_clock_set(qts, (WDT_MS - 100) * MS);
    wdt_expect_reset(qts, false);
    qtest_clock_set(qts, (WDT_MS + 100) * MS);
    wdt_expect_reset(qts, true);

    sdio_enumerate(qts);
    irq_enable(qts);
    iot_startup(qts, &m);
    rtos(qts, &m, 0x13, NULL, 0);
    qtest_system_reset(qts);
    qtest_writeb(qts, SDHCI + SD_POWER, 0x0f);
    qtest_clock_set(qts, 60000 * MS);
    wdt_expect_reset(qts, false);
    tx_hdr = 8;
    qtest_quit(qts);
}

/* A SoC with its own supply is left alone and finds the firmware restarted */
static void test_6461_wdt_ignore(const void *data)
{
    Msg m;
    QTestState *qts = wdt_start(",on-chip-reset=ignore", &m);

    for (int i = 1; i <= 2; i++) {
        qtest_clock_set(qts, (i * WDT_MS - 100) * MS);
        g_assert_false(msg_pop(qts, &m));
        qtest_clock_set(qts, i * WDT_MS * MS);
        wdt_expect_reset(qts, false);
        g_assert_cmphex(hif_read(qts, HIF_CONFIG) & CONFIG_IRQ, ==, 0);
        irq_enable(qts);
        iot_startup(qts, &m);
    }
    tx_hdr = 8;
    qtest_quit(qts);

    /* and no period is no watchdog */
    qts = wdt_start(",mcu-wdt-ms=0", &m);
    qtest_clock_set(qts, 60000 * MS);
    wdt_expect_reset(qts, false);
    tx_hdr = 8;
    qtest_quit(qts);
}

/* The deadline and the period a command gave go with the machine */
static void test_6461_wdt_migrate(const void *data)
{
    const char *cmd = "-machine ingenic-t41 -device atbm6461,bus=msc0";
    g_autofree char *path = g_strdup_printf("%s/atbm-wdt-%d.state",
                                            g_get_tmp_dir(), getpid());
    g_autofree char *uri = g_strdup_printf("file:%s", path);
    QTestState *src, *dst;
    uint8_t v[4];
    Msg m;

    src = wdt_start("", &m);
    stl_le_p(v, 20);
    rtos(src, &m, 0x14, v, 4);
    qtest_qmp_assert_success(src, "{ 'execute': 'stop' }");
    qtest_qmp_assert_success(src, "{ 'execute': 'migrate', 'arguments': "
                             "{ 'uri': %s } }", uri);
    wait_status(src, "query-migrate", "active");

    dst = qtest_initf("%s -incoming %s", cmd, uri);
    wait_status(dst, "query-status", "inmigrate");
    qtest_qmp_assert_success(dst, "{ 'execute': 'cont' }");
    /* qtest's clock starts at 0 in each QEMU: the deadline is 20.5 s */
    qtest_clock_set(dst, 20400 * MS);
    wdt_expect_reset(dst, false);
    /* a feed takes the period that came with it */
    rtos(dst, &m, 0x15, NULL, 0);
    qtest_clock_set(dst, 40300 * MS);
    wdt_expect_reset(dst, false);
    qtest_clock_set(dst, 40500 * MS);
    wdt_expect_reset(dst, true);

    tx_hdr = 8;
    qtest_quit(dst);
    qtest_quit(src);
    unlink(path);
}

/*
 * The ATBM6031X's BLE controller, driven as the driver's BLE host does: HCI
 * packets in WSM request 0x900 on link 3 (0x9c0 on the wire), the answers
 * to commands in 0x904, events and ACL data in 0x903, each body led by the
 * HCI packet type.
 */
#define BLE_QEMU        "-machine ingenic-t41 -device atbm6031x,bus=msc0," \
                        "mac=02:00:00:60:31:01"
#define BLE_QEMU_6062S  "-machine ingenic-t41 -device atbm6062s,bus=msc0," \
                        "mac=02:00:00:60:62:01"
/*
 * The chip under test: its MAC's second octet, and whether its driver waits
 * for a confirm of each HCI packet
 */
static const char *ble_qemu = BLE_QEMU;
static uint8_t ble_chip = 0x31;
static bool ble_cnf = true;
static const uint8_t improv_uuid[16] = {
    0x00, 0x80, 0x26, 0x78, 0x74, 0x27, 0x63, 0x46,
    0x72, 0x22, 0x28, 0x62, 0x68, 0x77, 0x46, 0x00,
};
#define HANDLE          0x0001

static void ble_boot(QTestState *qts)
{
    uint8_t fw[4] = { 1, 2, 3, 4 };
    Msg m;

    sdio_enumerate(qts);
    hif_write(qts, HIF_CONFIG, CONFIG_CPU_RESET);
    hif_write(qts, HIF_SRAM_BASE, 0x00010000);
    sd_io_extended(qts, true, HIF_SRAM_DPORT, fw, sizeof(fw));
    hif_write(qts, HIF_CONFIG, CONFIG_IRQ);
    qtest_clock_step(qts, 500 * 1000000LL);
    g_assert_true(msg_pop(qts, &m));
    g_assert_cmphex(m.id, ==, WSM_STARTUP);
}

static QTestState *ble_start(const char *opts)
{
    QTestState *qts = qtest_initf("%s%s", ble_qemu, opts);

    ble_boot(qts);
    return qts;
}

/* The ATBM6062S: a Wi-Fi 6 driver, wide headers, no confirm for a packet */
static QTestState *ble6_start(const char *opts)
{
    ble_qemu = BLE_QEMU_6062S;
    ble_chip = 0x62;
    ble_cnf = false;
    tx_hdr = 32;
    return ble_start(opts);
}

static void ble6_quit(QTestState *qts)
{
    tx_hdr = 8;
    ble_qemu = BLE_QEMU;
    ble_chip = 0x31;
    ble_cnf = true;
    qtest_quit(qts);
}

/*
 * A packet for the controller. This driver waits for a confirm of the
 * request id with 0x400 set, with a status of 0, before it sends another.
 */
static void ble_push(QTestState *qts, const void *pkt, size_t n)
{
    Msg c;

    msg_push(qts, 0x09c0, pkt, n);
    if (!ble_cnf) {
        return;
    }
    g_assert_true(msg_pop(qts, &c));
    g_assert_cmphex(c.id, ==, 0x0dc0);
    g_assert_cmpuint(c.len, ==, 4);
    g_assert_cmpuint(ldl_le_p(c.body), ==, 0);
}

/* An HCI command, and the one message that answers it */
static void hci(QTestState *qts, Msg *m, uint16_t op, const void *par,
                size_t n, uint16_t id)
{
    uint8_t cmd[4 + 64] = { 1 };

    stw_le_p(cmd + 1, op);
    cmd[3] = n;
    memcpy(cmd + 4, par, n);
    ble_push(qts, cmd, 4 + n);
    g_assert_true(msg_pop(qts, m));
    g_assert_cmphex(m->id, ==, id);
}

/*
 * A command complete with status 0 and nothing else in the queue: the
 * packet type, 0x0e, the length, one credit, the opcode, the status, the
 * return parameters at m->body + 7
 */
static void hci_ok(QTestState *qts, Msg *m, uint16_t op, const void *par,
                   size_t n, size_t rlen)
{
    Msg extra;

    hci(qts, m, op, par, n, 0x0904);
    g_assert_cmpuint(m->len, ==, 7 + rlen);
    g_assert_cmpuint(m->body[0], ==, 4);
    g_assert_cmpuint(m->body[1], ==, 0x0e);
    g_assert_cmpuint(m->body[2], ==, 4 + rlen);
    g_assert_cmpuint(m->body[3], ==, 1);
    g_assert_cmphex(lduw_le_p(m->body + 4), ==, op);
    g_assert_cmpuint(m->body[6], ==, 0);
    g_assert_false(msg_pop(qts, &extra));
}

/* A command the controller refuses: the status, and nothing after it */
static void hci_refused(QTestState *qts, uint16_t op, const void *par, size_t n,
                        uint8_t status)
{
    Msg m, extra;

    hci(qts, &m, op, par, n, 0x0904);
    g_assert_cmphex(lduw_le_p(m.body + 4), ==, op);
    g_assert_cmpuint(m.body[6], ==, status);
    g_assert_false(msg_pop(qts, &extra));
}

/* The efuse bits the driver tells the die by, and the plain 6031's none */
static void test_6031x_ids(const void *data)
{
    QTestState *qts = qtest_initf("-machine ingenic-t41 -device %s,bus=msc0",
                                  (const char *)data);
    bool x = !strcmp(data, "atbm6031x");
    uint32_t bytes[20];

    sdio_enumerate(qts);
    hif_write(qts, HIF_CONFIG, CONFIG_CPU_RESET);
    for (int i = 0; i < 20; i++) {
        hif_write(qts, HIF_SRAM_BASE, 0x16b00000);
        hif_write(qts, HIF_AHB_DPORT, i << 8);
        bytes[i] = chip_read(qts, 0x16b00004);
    }
    /* bit 9 is set on the X, bit 153 clear on both */
    g_assert_cmpuint((bytes[1] >> 1) & 1, ==, x);
    g_assert_cmpuint((bytes[19] >> 1) & 1, ==, 0);
    g_assert_cmphex(chip_read(qts, 0x0acc017c), ==, 0x49);
    qtest_quit(qts);
}

/* Without the BLE die a request 0x900 is the generic one: a confirm */
static void test_6031_no_ble(void)
{
    QTestState *qts = qtest_init("-machine ingenic-t41 -device atbm6031,"
                                 "bus=msc0");
    static const uint8_t reset[] = { 1, 0x03, 0x0c, 0 };
    Msg m;

    ble_boot(qts);
    msg_push(qts, 0x09c0, reset, sizeof(reset));
    g_assert_true(msg_pop(qts, &m));
    g_assert_cmphex(m.id, ==, 0x05c0);
    qtest_quit(qts);
}

/*
 * What NimBLE's start-up sends (ble_hs_startup_go), in its order, and what
 * each is answered
 */
static void test_6031x_ble_start(void)
{
    QTestState *qts = ble_start("");
    static const uint8_t mask[8] = { 0x90, 0x80, 0x00, 0x02, 0x00, 0x80, 0x00,
                                     0x20 };
    static const uint8_t mask2[8] = { 0, 0, 0x80 };
    static const uint8_t lemask[8] = { 0xff, 0x0f, 0x0f };
    uint8_t bad[3] = {};
    Msg m;

    hci_ok(qts, &m, 0x0c03, NULL, 0, 0);
    hci_ok(qts, &m, 0x1001, NULL, 0, 8);
    /* HCI version 5.0 (9), manufacturer 0xffff */
    g_assert_cmpuint(m.body[7], ==, 9);
    g_assert_cmpuint(lduw_le_p(m.body + 7 + 4), ==, 0xffff);
    hci_ok(qts, &m, 0x1003, NULL, 0, 8);
    /* LE supported, BR/EDR not: what the host tests */
    g_assert_cmphex(m.body[7 + 4] & 0x60, ==, 0x60);
    hci_ok(qts, &m, 0x0c01, mask, sizeof(mask), 0);
    hci_ok(qts, &m, 0x0c63, mask2, sizeof(mask2), 0);
    hci_ok(qts, &m, 0x2001, lemask, sizeof(lemask), 0);
    hci_ok(qts, &m, 0x2002, NULL, 0, 3);
    g_assert_cmpuint(lduw_le_p(m.body + 7), ==, 251);
    g_assert_cmpuint(m.body[9], ==, 8);
    hci_ok(qts, &m, 0x2003, NULL, 0, 8);
    g_assert_cmpuint(m.body[7], ==, 1);
    hci_ok(qts, &m, 0x1009, NULL, 0, 6);
    g_assert_cmpmem(m.body + 7, 6,
                    ((uint8_t[]){ 0x01, 0x31, 0x60, 0x00, 0x00, 0x02 }), 6);
    /* a parameter of the wrong size, and a command it does not know */
    hci_refused(qts, 0x0c01, bad, sizeof(bad), 0x12);
    hci_refused(qts, 0x2001, bad, sizeof(bad), 0x12);
    hci_refused(qts, 0x55aa, NULL, 0, 0x01);
    qtest_quit(qts);
}

/* The legacy advertising commands, and the state they leave */
static void test_6031x_ble_adv(void)
{
    QTestState *qts = ble_start("");
    uint8_t rnd[6] = { 1, 2, 3, 4, 5, 0xc6 };
    uint8_t param[15] = { 0x80, 0x00, 0x80, 0x00 };
    uint8_t data[32] = { 3, 2, 1, 6 };
    uint8_t on = 1, off = 0, two = 2;
    Msg m;

    hci_ok(qts, &m, 0x2005, rnd, sizeof(rnd), 0);
    hci_ok(qts, &m, 0x2006, param, sizeof(param), 0);
    hci_ok(qts, &m, 0x2008, data, sizeof(data), 0);
    hci_ok(qts, &m, 0x2009, data, sizeof(data), 0);
    hci_ok(qts, &m, 0x200a, &on, 1, 0);
    hci_ok(qts, &m, 0x200a, &off, 1, 0);
    hci_refused(qts, 0x200a, &two, 1, 0x12);
    hci_refused(qts, 0x2006, &on, 1, 0x12);
    data[0] = 32;
    hci_refused(qts, 0x2008, data, sizeof(data), 0x12);
    hci_refused(qts, 0x2009, data, sizeof(data), 0x12);
    hci_refused(qts, 0x2005, &on, 1, 0x12);
    qtest_quit(qts);
}

/* The host's ACL packet carrying an ATT PDU, as NimBLE sends one */
static void host_att(QTestState *qts, const uint8_t *att, unsigned n)
{
    uint8_t p[1 + 4 + 4 + 260] = { 2 };

    stw_le_p(p + 1, HANDLE);
    stw_le_p(p + 3, 4 + n);
    stw_le_p(p + 5, n);
    stw_le_p(p + 7, 4);
    memcpy(p + 9, att, n);
    ble_push(qts, p, 9 + n);
}

/* The controller's credit back for it, then the phone's next PDU */
static void phone_next(QTestState *qts, Msg *m, uint8_t want, unsigned n)
{
    g_assert_true(msg_pop(qts, m));
    g_assert_cmphex(m->id, ==, 0x0903);
    /* number of completed packets: the one connection, one packet */
    g_assert_cmpmem(m->body, 8, ((uint8_t[]){ 4, 0x13, 5, 1, HANDLE, 0, 1, 0 }),
                    8);
    g_assert_true(msg_pop(qts, m));
    g_assert_cmphex(m->id, ==, 0x0903);
    g_assert_cmpuint(m->body[0], ==, 2);
    g_assert_cmphex(lduw_le_p(m->body + 1), ==, HANDLE | 0x2000);
    g_assert_cmpuint(lduw_le_p(m->body + 3), ==, 4 + n);
    g_assert_cmpuint(lduw_le_p(m->body + 5), ==, n);
    g_assert_cmpuint(lduw_le_p(m->body + 7), ==, 4);
    g_assert_cmphex(m->body[9], ==, want);
}

/* The host side answers the phone with a canned ATT PDU */
static void answer(QTestState *qts, Msg *m, const uint8_t *att, unsigned n,
                   uint8_t want, unsigned want_n)
{
    host_att(qts, att, n);
    phone_next(qts, m, want, want_n);
}

/*
 * The host, with the Improv service, advertising; a phone connects, finds
 * the service, subscribes, writes the Wi-Fi settings and leaves when the
 * state says provisioned
 */
/* LE events beyond the enhanced connection's, in the mask's first byte */
static uint8_t le_mask0;

static void ble_adv_on(QTestState *qts, Msg *m)
{
    const uint8_t lemask[8] = { le_mask0, 2 };      /* enhanced connection */
    static const uint8_t evmask[8] = { 0x10 };      /* disconnection */
    uint8_t data[32] = { 21, 2, 1, 6, 17, 7 };
    uint8_t param[15] = {};
    uint8_t on = 1;

    memcpy(data + 6, improv_uuid, sizeof(improv_uuid));
    hci_ok(qts, m, 0x0c01, evmask, sizeof(evmask), 0);
    hci_ok(qts, m, 0x2001, lemask, sizeof(lemask), 0);
    hci_ok(qts, m, 0x2006, param, sizeof(param), 0);
    hci_ok(qts, m, 0x2008, data, sizeof(data), 0);
    hci_ok(qts, m, 0x200a, &on, 1, 0);
}

/* The phone connects: the event, the first ATT request */
static void ble_connected(QTestState *qts, Msg *m)
{
    /* the phone takes 500 ms; a loaded clock starts over: further off */
    qtest_clock_step(qts, 1500 * 1000000LL);
    g_assert_true(msg_pop(qts, m));
    g_assert_cmphex(m->id, ==, 0x0903);
    /* LE meta, enhanced connection complete: peripheral, the phone's address */
    g_assert_cmpuint(m->body[1], ==, 0x3e);
    g_assert_cmpuint(m->body[2], ==, 31);
    g_assert_cmpuint(m->body[3], ==, 0x0a);
    g_assert_cmpuint(m->body[4], ==, 0);
    g_assert_cmpuint(lduw_le_p(m->body + 5), ==, HANDLE);
    g_assert_cmpuint(m->body[7], ==, 1);
    g_assert_cmpmem(m->body + 9, 6,
                    ((uint8_t[]){ 0x02, ble_chip, 0x60, 0x00, 0x00, 0x02 }), 6);
    g_assert_cmpuint(lduw_le_p(m->body + 27), ==, 24);
    g_assert_cmpuint(lduw_le_p(m->body + 31), ==, 200);
    g_assert_true(msg_pop(qts, m));
    g_assert_cmphex(m->id, ==, 0x0903);
    g_assert_cmpuint(m->body[0], ==, 2);
    g_assert_cmphex(lduw_le_p(m->body + 1), ==, HANDLE | 0x2000);
    /* an exchange of MTUs, with 247 */
    g_assert_cmpmem(m->body + 9, 3, ((uint8_t[]){ 0x02, 0xf7, 0x00 }), 3);
}

static void test_6031x_ble_phone(void)
{
    QTestState *qts = ble_start(",ble-phone-ssid=lab,"
                                "ble-phone-psk=passphrase1");
    static const uint8_t mtu_rsp[] = { 0x03, 0xf7, 0x00 };
    /* GAP, in a response of its own as 16-bit UUIDs are, then the service */
    static const uint8_t group_gap[] = {
        0x11, 6, 0x01, 0x00, 0x05, 0x00, 0x00, 0x18
    };
    uint8_t group_rsp[6 + 16] = { 0x11, 20, 0x10, 0x00, 0x20, 0x00 };
    uint8_t chars[2 + 5 * 21] = { 0x09, 21 };
    static const uint8_t not_found_chr[] = { 0x01, 0x08, 0x1e, 0x00, 0x0a };
    static const uint8_t cccd_rsp[] = {
        0x09, 4, 0x13, 0, 0, 0, 0x16, 0, 0, 0, 0x1b, 0, 0, 0
    };
    static const uint8_t not_found_dsc[] = { 0x01, 0x08, 0x1c, 0x00, 0x0a };
    static const uint8_t write_rsp[] = { 0x13 };
    static const uint8_t provisioned[] = { 0x1b, 0x12, 0x00, 0x04 };
    /* declaration, value handle and the characteristic's number per UUID */
    static const uint16_t decl[5] = { 0x11, 0x14, 0x17, 0x19, 0x1c };
    Msg m;
    int i;

    memcpy(group_rsp + 6, improv_uuid, sizeof(improv_uuid));
    ble_adv_on(qts, &m);
    ble_connected(qts, &m);

    answer(qts, &m, mtu_rsp, sizeof(mtu_rsp), 0x10, 7);
    /* all primary services, from handle 1 */
    g_assert_cmpmem(m.body + 10, 6,
                    ((uint8_t[]){ 1, 0, 0xff, 0xff, 0x00, 0x28 }), 6);
    answer(qts, &m, group_gap, sizeof(group_gap), 0x10, 7);
    g_assert_cmphex(lduw_le_p(m.body + 10), ==, 6);
    answer(qts, &m, group_rsp, sizeof(group_rsp), 0x08, 7);
    /* the service's range, characteristic declarations */
    g_assert_cmpmem(m.body + 10, 6,
                    ((uint8_t[]){ 0x10, 0, 0x20, 0, 0x03, 0x28 }), 6);
    for (i = 0; i < 5; i++) {
        uint8_t *e = chars + 2 + i * 21;

        stw_le_p(e, decl[i]);
        e[2] = 0x1a;
        stw_le_p(e + 3, decl[i] + 1);
        memcpy(e + 5, improv_uuid, 16);
        e[5] = i + 1;
    }
    /* the host's reply fills the MTU: 107 bytes, one packet */
    answer(qts, &m, chars, sizeof(chars), 0x08, 7);
    g_assert_cmphex(lduw_le_p(m.body + 10), ==, 0x1d);
    answer(qts, &m, not_found_chr, sizeof(not_found_chr), 0x08, 7);
    /* the descriptors: the client characteristic configuration */
    g_assert_cmpmem(m.body + 10, 6,
                    ((uint8_t[]){ 0x10, 0, 0x20, 0, 0x02, 0x29 }), 6);
    answer(qts, &m, cccd_rsp, sizeof(cccd_rsp), 0x08, 7);
    answer(qts, &m, not_found_dsc, sizeof(not_found_dsc), 0x12, 5);
    g_assert_cmpmem(m.body + 10, 4, ((uint8_t[]){ 0x13, 0, 1, 0 }), 4);
    answer(qts, &m, write_rsp, 1, 0x12, 5);
    g_assert_cmpmem(m.body + 10, 4, ((uint8_t[]){ 0x16, 0, 1, 0 }), 4);
    answer(qts, &m, write_rsp, 1, 0x12, 5);
    g_assert_cmpmem(m.body + 10, 4, ((uint8_t[]){ 0x1b, 0, 1, 0 }), 4);
    /* the Wi-Fi settings: command 1, ssid "lab", the key, the sum */
    answer(qts, &m, write_rsp, 1, 0x12, 22);
    g_assert_cmpmem(m.body + 10, 2, ((uint8_t[]){ 0x18, 0 }), 2);
    g_assert_cmpuint(m.body[12], ==, 1);
    g_assert_cmpuint(m.body[13], ==, 2 + 3 + 11);
    g_assert_cmpuint(m.body[14], ==, 3);
    g_assert_cmpmem(m.body + 15, 3, "lab", 3);
    g_assert_cmpuint(m.body[18], ==, 11);
    g_assert_cmpmem(m.body + 19, 11, "passphrase1", 11);
    {
        uint8_t sum = 0;

        for (i = 12; i < 30; i++) {
            sum += m.body[i];
        }
        g_assert_cmpuint(m.body[30], ==, sum);
    }

    /* the write is answered, the state turns to provisioned: it leaves */
    host_att(qts, write_rsp, 1);
    g_assert_true(msg_pop(qts, &m));
    g_assert_cmpuint(m.body[1], ==, 0x13);
    host_att(qts, provisioned, sizeof(provisioned));
    g_assert_true(msg_pop(qts, &m));
    g_assert_cmpuint(m.body[1], ==, 0x13);
    g_assert_true(msg_pop(qts, &m));
    /* disconnection complete: the remote user ended it */
    g_assert_cmpmem(m.body, 7, ((uint8_t[]){ 4, 5, 4, 0, HANDLE, 0, 0x13 }), 7);
    g_assert_false(msg_pop(qts, &m));
    qtest_quit(qts);
}

/* No phone configured: nothing connects, advertising or not */
static void test_6031x_ble_no_phone(void)
{
    QTestState *qts = ble_start("");
    Msg m;

    ble_adv_on(qts, &m);
    qtest_clock_step(qts, 5000 * 1000000LL);
    g_assert_false(msg_pop(qts, &m));
    qtest_quit(qts);
}

/* The host ends a connection, and a reset forgets it without a word */
static void test_6031x_ble_disconnect(void)
{
    QTestState *qts = ble_start(",ble-phone-ssid=lab");
    uint8_t param[3] = { HANDLE, 0, 0x13 };
    static const uint8_t att[] = { 0x13 };
    Msg m, extra;

    ble_adv_on(qts, &m);
    ble_connected(qts, &m);
    /* a handle that is not the connection's, and a parameter too short */
    param[0] = 0x44;
    hci(qts, &m, 0x0406, param, sizeof(param), 0x0904);
    g_assert_cmpmem(m.body, 7, ((uint8_t[]){ 4, 0x0f, 4, 2, 1, 6, 4 }), 7);
    hci(qts, &m, 0x0406, param, 2, 0x0904);
    g_assert_cmpmem(m.body, 7, ((uint8_t[]){ 4, 0x0f, 4, 0x12, 1, 6, 4 }), 7);
    /* the remote features, which NimBLE asks for on a connection */
    param[0] = 0x44;
    hci(qts, &m, 0x2016, param, 2, 0x0904);
    g_assert_cmpmem(m.body, 7,
                    ((uint8_t[]){ 4, 0x0f, 4, 2, 1, 0x16, 0x20 }), 7);
    param[0] = HANDLE;
    hci(qts, &m, 0x2016, param, 2, 0x0904);
    g_assert_cmpmem(m.body, 7,
                    ((uint8_t[]){ 4, 0x0f, 4, 0, 1, 0x16, 0x20 }), 7);
    /* the mask the test set asks for the enhanced connection event only */
    g_assert_false(msg_pop(qts, &extra));
    /* the connection's: a status, then the event, the host's own reason */
    param[0] = HANDLE;
    hci(qts, &m, 0x0406, param, sizeof(param), 0x0904);
    g_assert_cmpmem(m.body, 7, ((uint8_t[]){ 4, 0x0f, 4, 0, 1, 6, 4 }), 7);
    g_assert_true(msg_pop(qts, &m));
    g_assert_cmphex(m.id, ==, 0x0903);
    g_assert_cmpmem(m.body, 7, ((uint8_t[]){ 4, 5, 4, 0, HANDLE, 0, 0x16 }), 7);
    g_assert_false(msg_pop(qts, &extra));
    /* ACL for a link that is gone is dropped: no credit back */
    host_att(qts, att, sizeof(att));
    g_assert_false(msg_pop(qts, &extra));
    qtest_quit(qts);
}

/* The remote features, asked for as NimBLE does on a connection */
static void test_6031x_ble_features(void)
{
    QTestState *qts = ble_start(",ble-phone-ssid=lab");
    uint8_t param[2] = { HANDLE, 0 };
    Msg m;

    /* LE read remote features complete is subevent 4: bit 3 */
    le_mask0 = 0x08;
    ble_adv_on(qts, &m);
    ble_connected(qts, &m);
    hci(qts, &m, 0x2016, param, sizeof(param), 0x0904);
    g_assert_cmpmem(m.body, 7,
                    ((uint8_t[]){ 4, 0x0f, 4, 0, 1, 0x16, 0x20 }), 7);
    g_assert_true(msg_pop(qts, &m));
    g_assert_cmphex(m.id, ==, 0x0903);
    g_assert_cmpuint(m.len, ==, 15);
    g_assert_cmpmem(m.body, 9,
                    ((uint8_t[]){ 4, 0x3e, 12, 4, 0, HANDLE, 0, 1, 0 }), 9);
    g_assert_false(msg_pop(qts, &m));
    le_mask0 = 0;
    qtest_quit(qts);
}

static void test_6031x_ble_reset(void)
{
    QTestState *qts = ble_start(",ble-phone-ssid=lab");
    static const uint8_t att[] = { 0x13 };
    Msg m, extra;

    ble_adv_on(qts, &m);
    ble_connected(qts, &m);
    hci_ok(qts, &m, 0x0c03, NULL, 0, 0);
    host_att(qts, att, sizeof(att));
    g_assert_false(msg_pop(qts, &extra));
    /* advertising went with it: the phone has nothing to connect to */
    qtest_clock_step(qts, 5000 * 1000000LL);
    g_assert_false(msg_pop(qts, &extra));
    qtest_quit(qts);
}

/*
 * Save with the phone's connection still to come, and again with its
 * discovery half done: the other side goes on from there.
 */
static void test_6031x_ble_migrate(const void *data)
{
    bool mid = GPOINTER_TO_INT(data);
    g_autofree char *path = g_strdup_printf("%s/atbm-ble-migrate-%d.state",
                                            g_get_tmp_dir(), getpid());
    g_autofree char *uri = g_strdup_printf("file:%s", path);
    static const uint8_t mtu_rsp[] = { 0x03, 0xf7, 0x00 };
    static const uint8_t group_gap[] = {
        0x11, 6, 0x01, 0x00, 0x05, 0x00, 0x00, 0x18
    };
    const char *opts = ",ble-phone-ssid=lab,ble-phone-psk=passphrase1";
    QTestState *src, *dst;
    Msg m;

    src = ble_start(opts);
    ble_adv_on(src, &m);
    if (mid) {
        ble_connected(src, &m);
        answer(src, &m, mtu_rsp, sizeof(mtu_rsp), 0x10, 7);
    }
    qtest_qmp_assert_success(src, "{ 'execute': 'stop' }");
    qtest_qmp_assert_success(src, "{ 'execute': 'migrate', 'arguments': "
                             "{ 'uri': %s } }", uri);
    wait_status(src, "query-migrate", "active");
    dst = qtest_initf("%s%s -incoming %s", ble_qemu, opts, uri);
    wait_status(dst, "query-status", "inmigrate");
    qtest_qmp_assert_success(dst, "{ 'execute': 'cont' }");
    if (mid) {
        /* the phone is waiting for the group; the host answers it */
        answer(dst, &m, group_gap, sizeof(group_gap), 0x10, 7);
        g_assert_cmphex(lduw_le_p(m.body + 10), ==, 6);
    } else {
        ble_connected(dst, &m);
    }
    qtest_quit(dst);
    qtest_quit(src);
    unlink(path);
}

/*
 * The stock Wyze Bulb Cam's BLE host on the ATBM6062S: its start-up in its
 * own order and with its own values, then its advertising and the scan
 * set-up it repeats. No packet is confirmed; each gets one answer.
 */
static void test_6062s_ble_start(void)
{
    QTestState *qts = ble6_start("");
    static const uint8_t mask[8] = { 0x90, 0x80, 0x00, 0x02, 0x00, 0x80, 0x00,
                                     0x20 };
    static const uint8_t mask2[8] = { 0, 0, 0x80 };
    static const uint8_t lemask[8] = { 0x7f, 0x1e, 0x0f };
    static const uint8_t adv[32] = {
        0x18, 0x02, 0x01, 0x06, 0x06, 0x09, 'H', 'L', '_', 'B', 'C',
        0x0d, 0xff, 0x70, 0x08, 0x0b, 0x01, 0x80, 1, 2, 3, 4, 5, 6, 0, 2
    };
    static const uint8_t advp[15] = { 0x80, 0, 0x80, 0, 0, 0, 0, 0, 0, 0, 0,
                                      0, 0, 0x07, 0 };
    static const uint8_t name[15] = { 0x0e, 'w', 'y', 'z', 'e', '-', 'l', 'i',
                                      'g', 'h', 't', 'b', 'u', 'l', 'b' };
    static const uint8_t scanp[7] = { 1, 0xa0, 0, 0x32, 0, 0, 0 };
    static const uint8_t scan_on[2] = { 1, 0 };
    static const uint8_t scan_off[2] = { 0, 0 };
    uint8_t one = 1, zero = 0, vend = 0x0e;
    uint8_t ident[39] = { 1, 1, 2, 3, 4, 5, 6 };
    uint8_t bad[7];
    Msg m;

    hci_ok(qts, &m, 0x0c03, NULL, 0, 0);
    hci_ok(qts, &m, 0x1001, NULL, 0, 8);
    hci_ok(qts, &m, 0x1003, NULL, 0, 8);
    hci_ok(qts, &m, 0x0c01, mask, sizeof(mask), 0);
    hci_ok(qts, &m, 0x0c63, mask2, sizeof(mask2), 0);
    hci_ok(qts, &m, 0x2001, lemask, sizeof(lemask), 0);
    hci_ok(qts, &m, 0x2002, NULL, 0, 3);
    hci_ok(qts, &m, 0x2003, NULL, 0, 8);
    hci_ok(qts, &m, 0x1009, NULL, 0, 6);
    g_assert_cmpmem(m.body + 7, 6,
                    ((uint8_t[]){ 0x01, 0x62, 0x60, 0x00, 0x00, 0x02 }), 6);
    /* address resolution off, advertising off, its vendor commands */
    hci_ok(qts, &m, 0x202d, &zero, 1, 0);
    hci_ok(qts, &m, 0x2029, NULL, 0, 0);
    hci_ok(qts, &m, 0x2027, ident, sizeof(ident), 0);
    /* its privacy mode: device mode for the device it just listed */
    ident[7] = 1;
    hci_ok(qts, &m, 0x204e, ident, 8, 0);
    ident[1] = 2;
    hci_refused(qts, 0x204e, ident, 8, 0x02);
    ident[1] = 1;
    hci_refused(qts, 0x204e, ident, 7, 0x12);
    hci_ok(qts, &m, 0x200a, &zero, 1, 0);
    hci_ok(qts, &m, 0xff01, &vend, 1, 0);
    hci_ok(qts, &m, 0x2008, adv, sizeof(adv), 0);
    hci_ok(qts, &m, 0x2006, advp, sizeof(advp), 0);
    hci_ok(qts, &m, 0x200a, &one, 1, 0);
    /* the loop: its vendor command, then the scan parameters */
    for (int i = 0; i < 3; i++) {
        hci_ok(qts, &m, 0xff05, name, sizeof(name), 0);
        hci_ok(qts, &m, 0x200b, scanp, sizeof(scanp), 0);
    }
    /* resolution cannot change while advertising */
    hci_refused(qts, 0x202d, &one, 1, 0x0c);
    hci_refused(qts, 0x2029, &one, 1, 0x12);
    /* parameters that are out of range, a window larger than the interval */
    memcpy(bad, scanp, sizeof(bad));
    bad[3] = 0xa1;
    hci_refused(qts, 0x200b, bad, sizeof(bad), 0x12);
    memcpy(bad, scanp, sizeof(bad));
    bad[0] = 2;
    hci_refused(qts, 0x200b, bad, sizeof(bad), 0x12);
    hci_refused(qts, 0x200b, scanp, 5, 0x12);
    /* scanning on: the parameters are fixed until it is off */
    hci_ok(qts, &m, 0x200c, scan_on, sizeof(scan_on), 0);
    hci_refused(qts, 0x200b, scanp, sizeof(scanp), 0x0c);
    hci_refused(qts, 0x200c, &one, 1, 0x12);
    hci_ok(qts, &m, 0x200c, scan_off, sizeof(scan_off), 0);
    hci_ok(qts, &m, 0x200b, scanp, sizeof(scanp), 0);
    /* a reset turns the lot off */
    hci_ok(qts, &m, 0x0c03, NULL, 0, 0);
    hci_ok(qts, &m, 0x202d, &one, 1, 0);
    /* the list: eight entries, no duplicate, remove what is there */
    hci_ok(qts, &m, 0x202d, &zero, 1, 0);
    hci_ok(qts, &m, 0x202a, NULL, 0, 1);
    g_assert_cmpuint(m.body[7], ==, 8);
    hci_ok(qts, &m, 0x2027, ident, sizeof(ident), 0);
    hci_refused(qts, 0x2027, ident, sizeof(ident), 0x12);
    hci_ok(qts, &m, 0x2028, ident, 7, 0);
    hci_refused(qts, 0x2028, ident, 7, 0x02);
    for (int i = 0; i < 8; i++) {
        ident[1] = i + 1;
        hci_ok(qts, &m, 0x2027, ident, sizeof(ident), 0);
    }
    ident[1] = 9;
    hci_refused(qts, 0x2027, ident, sizeof(ident), 0x07);
    hci_refused(qts, 0x2027, ident, 7, 0x12);
    hci_ok(qts, &m, 0x2029, NULL, 0, 0);
    hci_ok(qts, &m, 0x2027, ident, sizeof(ident), 0);
    ble6_quit(qts);
}

/*
 * A phone that connects to a device with no Improv service, as the stock
 * firmware's advertising has none, finds the GAP service only, and leaves:
 * once
 */
static void test_6062s_ble_phone(void)
{
    QTestState *qts = ble6_start(",ble-phone-ssid=lab");
    static const uint8_t evmask[8] = { 0x10 };
    static const uint8_t lemask[8] = { 0, 2 };
    static const uint8_t mtu_rsp[] = { 0x03, 0xf7, 0x00 };
    static const uint8_t group_gap[] = {
        0x11, 6, 0x01, 0x00, 0x05, 0x00, 0x00, 0x18
    };
    static const uint8_t not_found[] = { 0x01, 0x10, 0x06, 0x00, 0x0a };
    uint8_t adv[32] = { 6, 2, 1, 6, 2, 9, 'x' };
    uint8_t param[15] = {};
    uint8_t on = 1;
    Msg m;

    hci_ok(qts, &m, 0x0c01, evmask, sizeof(evmask), 0);
    hci_ok(qts, &m, 0x2001, lemask, sizeof(lemask), 0);
    hci_ok(qts, &m, 0x2006, param, sizeof(param), 0);
    hci_ok(qts, &m, 0x2008, adv, sizeof(adv), 0);
    hci_ok(qts, &m, 0x200a, &on, 1, 0);
    ble_connected(qts, &m);
    answer(qts, &m, mtu_rsp, sizeof(mtu_rsp), 0x10, 7);
    answer(qts, &m, group_gap, sizeof(group_gap), 0x10, 7);
    g_assert_cmphex(lduw_le_p(m.body + 10), ==, 6);
    host_att(qts, not_found, sizeof(not_found));
    g_assert_true(msg_pop(qts, &m));
    g_assert_cmpuint(m.body[1], ==, 0x13);
    g_assert_true(msg_pop(qts, &m));
    g_assert_cmpmem(m.body, 7, ((uint8_t[]){ 4, 5, 4, 0, HANDLE, 0, 0x13 }), 7);
    g_assert_false(msg_pop(qts, &m));
    /* advertising again: the phone is done with this device */
    hci_ok(qts, &m, 0x200a, &on, 1, 0);
    qtest_clock_step(qts, 5000 * 1000000LL);
    g_assert_false(msg_pop(qts, &m));
    ble6_quit(qts);
}

/* Scanning and the resolving list survive a save and a load */
static void test_6062s_ble_migrate(void)
{
    g_autofree char *path = g_strdup_printf("%s/atbm-ble6-migrate-%d.state",
                                            g_get_tmp_dir(), getpid());
    g_autofree char *uri = g_strdup_printf("file:%s", path);
    static const uint8_t scanp[7] = { 1, 0xa0, 0, 0x32, 0, 0, 0 };
    static const uint8_t scan_on[2] = { 1, 0 };
    static const uint8_t scan_off[2] = { 0, 0 };
    uint8_t one = 1;
    uint8_t ident[39] = { 1, 1, 2, 3, 4, 5, 6 };
    QTestState *src, *dst;
    Msg m;

    src = ble6_start("");
    hci_ok(src, &m, 0x2027, ident, sizeof(ident), 0);
    hci_ok(src, &m, 0x200b, scanp, sizeof(scanp), 0);
    hci_ok(src, &m, 0x200c, scan_on, sizeof(scan_on), 0);
    qtest_qmp_assert_success(src, "{ 'execute': 'stop' }");
    qtest_qmp_assert_success(src, "{ 'execute': 'migrate', 'arguments': "
                             "{ 'uri': %s } }", uri);
    wait_status(src, "query-migrate", "active");
    dst = qtest_initf("%s -incoming %s", ble_qemu, uri);
    wait_status(dst, "query-status", "inmigrate");
    qtest_qmp_assert_success(dst, "{ 'execute': 'cont' }");
    /* still scanning there: no new parameters, and no resolution change */
    hci_refused(dst, 0x200b, scanp, sizeof(scanp), 0x0c);
    hci_refused(dst, 0x202d, &one, 1, 0x0c);
    hci_ok(dst, &m, 0x200c, scan_off, sizeof(scan_off), 0);
    hci_refused(dst, 0x2027, ident, sizeof(ident), 0x12);
    hci_ok(dst, &m, 0x202d, &one, 1, 0);
    qtest_quit(dst);
    ble6_quit(src);
    unlink(path);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);

    if (!qtest_has_machine("ingenic-t41") ||
        !qtest_has_device("atbm6041") || !qtest_has_device("atbm6441") ||
        !qtest_has_device("atbm6461")) {
        return g_test_run();
    }
    if (qtest_has_device("atbm6162s")) {
        qtest_add_func("atbm/6162s/efuse", test_6162s);
    }
    if (qtest_has_device("atbm6062s")) {
        qtest_add_func("atbm/6062s/ble", test_6062s_ble);
        qtest_add_func("atbm/6062s/ble/start", test_6062s_ble_start);
        qtest_add_func("atbm/6062s/ble/phone", test_6062s_ble_phone);
        qtest_add_func("atbm/6062s/ble/migrate", test_6062s_ble_migrate);
    }
    if (qtest_has_device("atbm6031x")) {
        qtest_add_data_func("atbm/6031x/ids", "atbm6031x", test_6031x_ids);
        qtest_add_data_func("atbm/6031/ids", "atbm6031", test_6031x_ids);
        qtest_add_func("atbm/6031/no-ble", test_6031_no_ble);
        qtest_add_func("atbm/6031x/ble/start", test_6031x_ble_start);
        qtest_add_func("atbm/6031x/ble/adv", test_6031x_ble_adv);
        qtest_add_func("atbm/6031x/ble/phone", test_6031x_ble_phone);
        qtest_add_func("atbm/6031x/ble/no-phone", test_6031x_ble_no_phone);
        qtest_add_func("atbm/6031x/ble/disconnect", test_6031x_ble_disconnect);
        qtest_add_func("atbm/6031x/ble/features", test_6031x_ble_features);
        qtest_add_func("atbm/6031x/ble/reset", test_6031x_ble_reset);
        qtest_add_data_func("atbm/6031x/ble/migrate/connect",
                            GINT_TO_POINTER(0), test_6031x_ble_migrate);
        qtest_add_data_func("atbm/6031x/ble/migrate/discover",
                            GINT_TO_POINTER(1), test_6031x_ble_migrate);
    }
    qtest_add_data_func("atbm/6041/ids", "atbm6041", test_ids);
    qtest_add_data_func("atbm/6041/join", "atbm6041", test_join);
    qtest_add_data_func("atbm/6041/scan", "atbm6041", test_scan);
    qtest_add_data_func("atbm/6041/download", "atbm6041", test_download);
    qtest_add_data_func("atbm/6041/migrate", "atbm6041", test_migrate);
    qtest_add_data_func("atbm/6041/no-confirm", "atbm6041", test_no_confirm);
    qtest_add_data_func("atbm/6041/input-chan", "atbm6041", test_input_chan);
    qtest_add_data_func("atbm/6441/ids", "atbm6441", test_ids);
    qtest_add_data_func("atbm/6441/startup-once", "atbm6441",
                        test_startup_once);
    qtest_add_data_func("atbm/6441/no-confirm", "atbm6441", test_no_confirm);
    qtest_add_data_func("atbm/6441/input-chan", "atbm6441", test_input_chan);
    qtest_add_data_func("atbm/6441/join", "atbm6441", test_join);
    qtest_add_data_func("atbm/6441/join-no-lease", "atbm6441",
                        test_join_no_lease);
    qtest_add_data_func("atbm/6441/scan", "atbm6441", test_scan);
    qtest_add_data_func("atbm/6441/wake", "atbm6441", test_wake);
    qtest_add_data_func("atbm/6461/ids", "atbm6461", test_ids_6461);
    qtest_add_data_func("atbm/6461/startup", "atbm6461", test_6461_startup);
    qtest_add_data_func("atbm/6461/rtos", "atbm6461", test_6461_rtos);
    qtest_add_data_func("atbm/6461/connect", "atbm6461", test_6461_connect);
    qtest_add_data_func("atbm/6461/no-confirm", "atbm6461", test_no_confirm);
    qtest_add_data_func("atbm/6461/wdt/expire", "atbm6461",
                        test_6461_wdt_expire);
    qtest_add_data_func("atbm/6461/wdt/disable", "atbm6461",
                        test_6461_wdt_disable);
    qtest_add_data_func("atbm/6461/wdt/feed", "atbm6461", test_6461_wdt_feed);
    qtest_add_data_func("atbm/6461/wdt/soc-reset", "atbm6461",
                        test_6461_wdt_soc_reset);
    qtest_add_data_func("atbm/6461/wdt/ignore", "atbm6461",
                        test_6461_wdt_ignore);
    qtest_add_data_func("atbm/6461/wdt/migrate", "atbm6461",
                        test_6461_wdt_migrate);
    return g_test_run();
}
