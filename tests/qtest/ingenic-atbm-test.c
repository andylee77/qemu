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
    g_assert_cmpuint(m.len, ==, 6);
    g_assert_cmpmem(m.body, 6, ((uint8_t[]){ 0x0e, 4, 1, 3, 0x0c, 0 }), 6);
    g_assert_false(msg_pop(qts, &m));

    msg_push(qts, 0x09c0, addr, sizeof(addr));
    g_assert_true(msg_pop(qts, &m));
    g_assert_cmphex(m.id, ==, 0x0904);
    g_assert_cmpuint(m.len, ==, 12);
    g_assert_cmpmem(m.body + 6, 6,
                    ((uint8_t[]){ 0x01, 0x62, 0x60, 0x00, 0x00, 0x02 }), 6);
    g_assert_false(msg_pop(qts, &m));

    msg_push(qts, 0x09c0, bogus, sizeof(bogus));
    g_assert_true(msg_pop(qts, &m));
    g_assert_cmphex(m.body[5], ==, 1);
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
