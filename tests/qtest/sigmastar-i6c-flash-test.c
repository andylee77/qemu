/*
 * QTest testcase for the SigmaStar Infinity6C's serial flash and BDMA
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

/*
 * The ssc377d machine with a scratch flash image and no firmware: the
 * SPI NOR's RDID (from the image's SNI, from the flash-jedec property,
 * and from the image's size), its SFDP, reads, programs and erases
 * through FSP fires; BDMA from the flash to DRAM and to the IMI, from
 * DRAM to the FSP's outside write buffer (started after the fire, and
 * before it; channels and fires given up), a pattern fill and a copy;
 * the CPU read window. A SPI NAND image (SNI at offset 0): its ID, page
 * reads through the cache, programs and erases. The boot ROM's copy of
 * the IPL into the IMI.
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "libqtest.h"
#include "sigmastar-i6c-migrate.h"
#include "sigmastar-i6c-refused.h"

#define RIU                 0x1F000000
#define REG(bank, r)        (RIU + (bank) * 0x200 + (r) * 4)

#define FSP(r)              REG(0x0016, (r))
#define FSP_WBF0            0x60
#define FSP_RBF0            0x65
#define FSP_WSIZE           0x6a
#define FSP_RSIZE           0x6b
#define FSP_CTRL            0x6c
#define CTRL_SECOND_CMD     0x8000
#define FSP_TRIGGER         0x6d
#define FSP_DONE            0x6e
#define FSP_CLEAR_DONE      0x6f
#define FSP_WBF10           0x70
#define FSP_OUTSIDE_SIZE    0x78
#define FSP_OUTSIDE_CTRL    0x79

#define QSPI(r)             REG(0x0017, (r))
#define QSPI_CS             0x0a
#define CS_SW_EN            0x01
#define CS_SW_HIGH          0x02

/* Channels 0 to 3 are group 0, 4 to 7 group 1 */
#define BDMA(ch, r)         (REG((ch) < 4 ? 0x1002 : 0x100b, 0) + \
                             ((ch) & 3) * 0x80 + (r) * 4)
#define BDMA_CTRL           0x00
#define BDMA_STATUS         0x01
#define BDMA_SEL            0x02
#define BDMA_MISC           0x03
#define BDMA_SRC_L          0x04
#define BDMA_SRC_H          0x05
#define BDMA_DST_L          0x06
#define BDMA_DST_H          0x07
#define BDMA_SIZE_L         0x08
#define BDMA_SIZE_H         0x09
#define BDMA_PATTERN_L      0x0a
#define BDMA_PATTERN_H      0x0b
#define BDMA_BUSY           0x02
#define BDMA_DONE           0x08
#define BDMA_INT            0x04

#define WINDOW              0x14000000
#define DRAM                0x20000000
#define IMI                 0xA0000000
#define SPI_IRQ(k)          (32 + (k))
#define INTC_IRQ_MASK(k)    REG(0x1009, 0x54 + (k) / 16)

#define IMAGE_SIZE          (1024 * 1024)
#define SNI_OFF             0x9000
#define IPL_SIZE            0x8d80

static uint32_t le32(const void *p)
{
    return ldl_le_p(p);
}

static uint32_t crc32_le(const uint8_t *p, size_t len)
{
    uint32_t crc = 0xffffffff;

    while (len--) {
        crc ^= *p++;
        for (int k = 0; k < 8; k++) {
            crc = crc & 1 ? (crc >> 1) ^ 0xedb88320 : crc >> 1;
        }
    }
    return ~crc;
}

/* A NOR image: an IPL header, an SNI naming @id (none if NULL), a ramp */
static char *make_nor_image(const uint8_t *id, int id_len)
{
    g_autofree uint8_t *img = g_malloc(IMAGE_SIZE);
    char *path;
    int fd = g_file_open_tmp("i6c-flash-XXXXXX", &path, NULL);

    g_assert(fd >= 0);
    for (int i = 0; i < IMAGE_SIZE; i++) {
        img[i] = i * 7 + (i >> 8);
    }
    memset(img, 0, 16);
    stl_le_p(img, 0xea00000a);
    memcpy(img + 4, "IPL_", 4);
    stw_le_p(img + 8, IPL_SIZE);
    memset(img + SNI_OFF, 0, 0x140);
    if (id) {
        uint8_t *sni = img + SNI_OFF;

        memcpy(sni, "MSTARSEMIUSFDCIS", 16);
        sni[0x10] = id_len;
        memcpy(sni + 0x11, id, id_len);
        stl_le_p(sni + 0x12c, crc32_le(sni, 0x12c));
    }
    g_assert(write(fd, img, IMAGE_SIZE) == IMAGE_SIZE);
    close(fd);
    return path;
}

/* A SPI NAND image: 2048 + 64 byte pages, 64 per block, 16 blocks */
#define NAND_PAGE           2048
#define NAND_SPARE          64
#define NAND_PPB            64
#define NAND_BLOCKS         16
#define NAND_SIZE           (NAND_PAGE * NAND_PPB * NAND_BLOCKS)

static uint8_t nand_byte(uint32_t off)
{
    return off * 3 + (off >> 11);
}

/* Its SNI says it has @blocks */
static char *make_nand_image_sni(uint16_t blocks)
{
    static const uint8_t id[] = { 0xc8, 0xd1 };
    g_autofree uint8_t *img = g_malloc(NAND_SIZE);
    char *path;
    int fd = g_file_open_tmp("i6c-nand-XXXXXX", &path, NULL);

    g_assert(fd >= 0);
    for (int i = 0; i < NAND_SIZE; i++) {
        img[i] = nand_byte(i);
    }
    memset(img, 0, 0x200);
    memcpy(img, "MSTARSEMIUSFDCIS", 16);
    img[0x10] = sizeof(id);
    memcpy(img + 0x11, id, sizeof(id));
    stw_le_p(img + 0x20, NAND_SPARE);
    stw_le_p(img + 0x22, NAND_PAGE);
    stw_le_p(img + 0x24, NAND_PPB);
    stw_le_p(img + 0x26, blocks);
    stl_le_p(img + 0x1dc, crc32_le(img, 0x1dc));
    g_assert(write(fd, img, NAND_SIZE) == NAND_SIZE);
    close(fd);
    return path;
}

static char *make_nand_image(void)
{
    return make_nand_image_sni(NAND_BLOCKS);
}

static QTestState *start_flash(const char *path, const char *machine_opts)
{
    return qtest_initf("-machine ssc377d%s "
                       "-drive if=mtd,format=raw,file=%s",
                       machine_opts ? machine_opts : "", path);
}

/* One FSP fire: @nout bytes out, then @nin bytes in */
static void fsp_fire(QTestState *qts, const uint8_t *out, int nout,
                     uint8_t *in, int nin)
{
    qtest_writew(qts, FSP(FSP_CTRL), 0x0007);
    for (int k = 0; k < nout; k++) {
        uint64_t reg = k < 10 ? FSP(FSP_WBF0 + k / 2) : FSP(FSP_WBF10 +
                                                          (k - 10) / 2);
        qtest_writeb(qts, reg + (k & 1), out[k]);
    }
    qtest_writew(qts, FSP(FSP_WSIZE), nout);
    qtest_writew(qts, FSP(FSP_RSIZE), nin);
    qtest_writew(qts, FSP(FSP_TRIGGER), 1);
    g_assert_cmphex(qtest_readw(qts, FSP(FSP_DONE)) & 1, ==, 1);
    for (int k = 0; k < nin; k++) {
        in[k] = qtest_readb(qts, FSP(FSP_RBF0 + k / 2) + (k & 1));
    }
    qtest_writew(qts, FSP(FSP_CLEAR_DONE), 1);
    qtest_writew(qts, FSP(FSP_WSIZE), 0);
    qtest_writew(qts, FSP(FSP_RSIZE), 0);
    g_assert_cmphex(qtest_readw(qts, FSP(FSP_DONE)) & 1, ==, 0);
}

static void sw_cs(QTestState *qts, bool select)
{
    qtest_writeb(qts, QSPI(QSPI_CS), CS_SW_EN | (select ? 0 : CS_SW_HIGH));
}

/* A command under the software chip select, in fires of 15 and 10 */
static void nor_cmd(QTestState *qts, const uint8_t *out, int nout,
                    uint8_t *in, int nin)
{
    sw_cs(qts, true);
    while (nout) {
        int n = MIN(nout, 15);

        fsp_fire(qts, out, n, NULL, 0);
        out += n;
        nout -= n;
    }
    while (nin) {
        int n = MIN(nin, 10);

        fsp_fire(qts, NULL, 0, in, n);
        in += n;
        nin -= n;
    }
    sw_cs(qts, false);
}

static void nor_read(QTestState *qts, uint32_t addr, uint8_t *buf, int len)
{
    uint8_t cmd[] = { 0x0b, addr >> 16, addr >> 8, addr, 0 };

    nor_cmd(qts, cmd, sizeof(cmd), buf, len);
}

static void nor_wren(QTestState *qts)
{
    uint8_t wren = 0x06;

    nor_cmd(qts, &wren, 1, NULL, 0);
}

static void check_rdid(const char *machine_opts, const uint8_t *sni_id,
                       int sni_len, const uint8_t *want)
{
    g_autofree char *path = make_nor_image(sni_id, sni_len);
    QTestState *qts = start_flash(path, machine_opts);
    uint8_t rdid = 0x9f, id[3];

    /* Without the software chip select, one fire is one command */
    fsp_fire(qts, &rdid, 1, id, 3);
    g_assert_cmpmem(id, 3, want, 3);
    qtest_quit(qts);
    unlink(path);
}

static void test_rdid(void)
{
    static const uint8_t gd[] = { 0xc8, 0x40, 0x18 };
    static const uint8_t xmc[] = { 0x20, 0x40, 0x18 };
    static const uint8_t winbond[] = { 0xef, 0x40, 0x18 };

    /* From the image's SNI */
    check_rdid(NULL, gd, 3, gd);
    /* The property wins over the SNI */
    check_rdid(",flash-jedec=0x204018", gd, 3, xmc);
    /* Neither: a part of the image's size, 16 MiB */
    check_rdid(NULL, NULL, 0, winbond);
}

/* JESD216B: the header, then the basic flash parameter table */
static void test_sfdp(void)
{
    g_autofree char *path = make_nor_image(NULL, 0);
    QTestState *qts = start_flash(path, NULL);
    uint8_t cmd[] = { 0x5a, 0, 0, 0, 0 };
    uint8_t t[0x50];

    nor_cmd(qts, cmd, sizeof(cmd), t, sizeof(t));
    g_assert_cmpmem(t, 4, "SFDP", 4);
    g_assert_cmphex(t[4], ==, 6);           /* minor */
    g_assert_cmphex(t[5], ==, 1);           /* major */
    g_assert_cmphex(t[6], ==, 0);           /* one parameter header */
    g_assert_cmphex(t[8], ==, 0x00);        /* basic flash parameters */
    g_assert_cmphex(t[11], ==, 16);         /* DWORDs */
    g_assert_cmphex(le32(t + 12) & 0xffffff, ==, 0x10);
    /* DWORD 1: 4 KiB erase with 0x20; DWORD 2: 128 Mbit */
    g_assert_cmphex(t[0x10] & 3, ==, 1);
    g_assert_cmphex(t[0x11], ==, 0x20);
    g_assert_cmphex(le32(t + 0x14), ==, 128 * 1024 * 1024 - 1);
    qtest_quit(qts);
    unlink(path);
}

static void test_read_program_erase(void)
{
    g_autofree char *path = make_nor_image(NULL, 0);
    QTestState *qts = start_flash(path, NULL);
    uint8_t buf[32], rdsr = 0x05, sr;
    uint8_t pp[4 + 8] = { 0x02, 0x00, 0x21, 0xfc,
                          0x00, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77 };
    uint8_t low[] = { 0x02, 0x00, 0x23, 0x00, 0x0f };
    uint8_t se[] = { 0x20, 0x00, 0x21, 0x00 };
    g_autofree gchar *file = NULL;
    gsize len;

    /* Fast read through FSP fires matches the image */
    nor_read(qts, 0x1234, buf, sizeof(buf));
    for (int i = 0; i < sizeof(buf); i++) {
        uint32_t a = 0x1234 + i;

        g_assert_cmphex(buf[i], ==, (uint8_t)(a * 7 + (a >> 8)));
    }

    /* Erase the 4 KiB at 0x2100, with WEL set and then cleared */
    nor_wren(qts);
    nor_cmd(qts, &rdsr, 1, &sr, 1);
    g_assert_cmphex(sr & 3, ==, 2);
    nor_cmd(qts, se, sizeof(se), NULL, 0);
    nor_cmd(qts, &rdsr, 1, &sr, 1);
    g_assert_cmphex(sr & 3, ==, 0);
    nor_read(qts, 0x2000, buf, sizeof(buf));
    for (int i = 0; i < sizeof(buf); i++) {
        g_assert_cmphex(buf[i], ==, 0xff);
    }

    /* Program 8 bytes from 0x21FC: the page wraps after 4 */
    nor_wren(qts);
    nor_cmd(qts, pp, sizeof(pp), NULL, 0);
    nor_read(qts, 0x21f8, buf, 8);
    g_assert_cmphex(le32(buf), ==, 0xffffffff);
    g_assert_cmphex(le32(buf + 4), ==, 0x33221100);
    nor_read(qts, 0x2100, buf, 4);
    g_assert_cmphex(le32(buf), ==, 0x77665544);

    /* A program only clears bits: 0x0f, then 0xf0 over it, is 0 */
    nor_wren(qts);
    nor_cmd(qts, low, sizeof(low), NULL, 0);
    nor_read(qts, 0x2300, buf, 2);
    g_assert_cmphex(buf[0], ==, 0x0f);
    low[4] = 0xf0;
    nor_wren(qts);
    nor_cmd(qts, low, sizeof(low), NULL, 0);
    nor_read(qts, 0x2300, buf, 2);
    g_assert_cmphex(buf[0], ==, 0x00);
    g_assert_cmphex(buf[1], ==, 0xff);

    /* Without WREN a program changes nothing */
    pp[4] = 0x00;
    pp[1] = 0x00;
    pp[2] = 0x22;
    pp[3] = 0x00;
    nor_cmd(qts, pp, sizeof(pp), NULL, 0);
    nor_read(qts, 0x2200, buf, 4);
    g_assert_cmphex(le32(buf), ==, 0xffffffff);

    /* The window reads the flash too */
    g_assert_cmphex(qtest_readl(qts, WINDOW + 0x21fc), ==, 0x33221100);
    g_assert_cmphex(qtest_readb(qts, WINDOW + 0x1234), ==,
                    (uint8_t)(0x1234 * 7 + 0x12));
    qtest_quit(qts);

    /* The writes reached the image */
    g_assert_true(g_file_get_contents(path, &file, &len, NULL));
    g_assert_cmpuint(len, ==, IMAGE_SIZE);
    g_assert_cmphex(le32(file + 0x21fc), ==, 0x33221100);
    g_assert_cmphex(le32(file + 0x2100), ==, 0x77665544);
    g_assert_cmphex((uint8_t)file[0x2fff], ==, 0xff);
    g_assert_cmphex((uint8_t)file[0x3000], ==, (uint8_t)(0x3000 * 7 + 0x30));
    unlink(path);
}

/*
 * The extended address register picks the 16 MiB of a 32 MiB part that
 * the 3-byte commands reach; the part's reset takes it and the write
 * enable back, when the enable opcode comes straight before.
 */
static void test_nor_ear_reset(void)
{
    uint8_t wrear[] = { 0xc5, 0x01 }, rdsr = 0x05, sr;
    uint8_t rsten = 0x66, rst = 0x99, low = 0x5a, high = 0xa5, got;
    g_autofree char *path = NULL;
    int fd = g_file_open_tmp("i6c-flash-XXXXXX", &path, NULL);
    QTestState *qts;

    g_assert(fd >= 0);
    g_assert_cmpint(ftruncate(fd, 32 * 1024 * 1024), ==, 0);
    g_assert_cmpint(lseek(fd, 0x123456, SEEK_SET), ==, 0x123456);
    g_assert_cmpint(write(fd, &low, 1), ==, 1);
    g_assert_cmpint(lseek(fd, 0x1123456, SEEK_SET), ==, 0x1123456);
    g_assert_cmpint(write(fd, &high, 1), ==, 1);
    close(fd);
    qts = start_flash(path, NULL);

    nor_read(qts, 0x123456, &got, 1);
    g_assert_cmphex(got, ==, low);
    nor_wren(qts);
    nor_cmd(qts, wrear, sizeof(wrear), NULL, 0);
    nor_read(qts, 0x123456, &got, 1);
    g_assert_cmphex(got, ==, high);

    /* The reset opcode by itself does nothing */
    nor_wren(qts);
    nor_cmd(qts, &rst, 1, NULL, 0);
    nor_cmd(qts, &rdsr, 1, &sr, 1);
    g_assert_cmphex(sr & 3, ==, 2);
    nor_read(qts, 0x123456, &got, 1);
    g_assert_cmphex(got, ==, high);

    nor_cmd(qts, &rsten, 1, NULL, 0);
    nor_cmd(qts, &rst, 1, NULL, 0);
    nor_cmd(qts, &rdsr, 1, &sr, 1);
    g_assert_cmphex(sr & 3, ==, 0);
    nor_read(qts, 0x123456, &got, 1);
    g_assert_cmphex(got, ==, low);
    qtest_quit(qts);
    unlink(path);
}

static void bdma_start(QTestState *qts, int ch, uint16_t sel, uint16_t misc,
                       uint32_t src, uint32_t dst, uint32_t size)
{
    qtest_writew(qts, BDMA(ch, BDMA_STATUS), 0x1c);
    qtest_writew(qts, BDMA(ch, BDMA_SEL), sel);
    qtest_writew(qts, BDMA(ch, BDMA_MISC), misc);
    qtest_writew(qts, BDMA(ch, BDMA_SRC_L), src);
    qtest_writew(qts, BDMA(ch, BDMA_SRC_H), src >> 16);
    qtest_writew(qts, BDMA(ch, BDMA_DST_L), dst);
    qtest_writew(qts, BDMA(ch, BDMA_DST_H), dst >> 16);
    qtest_writew(qts, BDMA(ch, BDMA_SIZE_L), size);
    qtest_writew(qts, BDMA(ch, BDMA_SIZE_H), size >> 16);
    qtest_writew(qts, BDMA(ch, BDMA_CTRL), 1);
}

static void bdma_wait(QTestState *qts, int ch)
{
    g_assert_cmphex(qtest_readw(qts, BDMA(ch, BDMA_STATUS)) & BDMA_DONE, ==,
                    BDMA_DONE);
    qtest_writew(qts, BDMA(ch, BDMA_STATUS), BDMA_DONE);
    g_assert_cmphex(qtest_readw(qts, BDMA(ch, BDMA_STATUS)) & BDMA_DONE, ==,
                    0);
}

/* The vendor IPL's read: channel 0, source SPI, destination port 0 */
static void test_bdma_flash(void)
{
    g_autofree char *path = make_nor_image(NULL, 0);
    QTestState *qts = start_flash(path, NULL);
    uint8_t buf[0x100];

    qtest_irq_intercept_in(qts, "/machine/gic");
    /* Unmask main intc IRQ 40, BDMA group 0 */
    qtest_writew(qts, INTC_IRQ_MASK(40), 0xffff & ~(1 << (40 % 16)));

    /* QSPI: 0x6B with 8 dummy clocks, then flash 0x10000 to DRAM */
    qtest_writew(qts, QSPI(0x7d), 0x1000);
    qtest_writew(qts, QSPI(0x70), 0x17);
    qtest_writew(qts, QSPI(0x72), 0x0a);
    sw_cs(qts, true);
    bdma_start(qts, 0, 0x4035, 0x0000, 0x10000, 0x00100000, sizeof(buf));
    bdma_wait(qts, 0);
    sw_cs(qts, false);
    qtest_memread(qts, DRAM + 0x00100000, buf, sizeof(buf));
    for (int i = 0; i < sizeof(buf); i++) {
        uint32_t a = 0x10000 + i;

        g_assert_cmphex(buf[i], ==, (uint8_t)(a * 7 + (a >> 8)));
    }
    g_assert_false(qtest_get_irq(qts, SPI_IRQ(40)));

    /* The same to the IMI (port 0 selects the IMI), with an interrupt */
    bdma_start(qts, 0, 0x4035, 0x2002, 0x10000, 0x00008000, sizeof(buf));
    g_assert_true(qtest_get_irq(qts, SPI_IRQ(40)));
    g_assert_cmphex(qtest_readw(qts, BDMA(0, BDMA_STATUS)) & BDMA_INT, ==,
                    BDMA_INT);
    qtest_writew(qts, BDMA(0, BDMA_STATUS), BDMA_INT | BDMA_DONE);
    g_assert_false(qtest_get_irq(qts, SPI_IRQ(40)));
    g_assert_cmphex(qtest_readl(qts, IMI + 0x8000), ==,
                    le32(buf));
    g_assert_cmphex(qtest_readl(qts, IMI + 0x80fc), ==,
                    le32(buf + 0xfc));
    qtest_quit(qts);
    unlink(path);
}

/* A fill, then a copy, on channels 1 and 2; group 1 too */
static void test_bdma_fill_copy(void)
{
    QTestState *qts = qtest_init("-machine ssc377d");

    qtest_writew(qts, BDMA(1, BDMA_PATTERN_L), 0x5678);
    qtest_writew(qts, BDMA(1, BDMA_PATTERN_H), 0x1234);
    bdma_start(qts, 1, 0x4024, 0x0000, 0, 0x00200000, 0x40);
    bdma_wait(qts, 1);
    g_assert_cmphex(qtest_readl(qts, DRAM + 0x00200000), ==, 0x12345678);
    g_assert_cmphex(qtest_readl(qts, DRAM + 0x0020003c), ==, 0x12345678);
    g_assert_cmphex(qtest_readl(qts, DRAM + 0x00200040), ==, 0);

    bdma_start(qts, 2, 0x4140, 0x0000, 0x00200000, 0x00300010, 0x20);
    bdma_wait(qts, 2);
    g_assert_cmphex(qtest_readl(qts, DRAM + 0x0030001c), ==, 0x12345678);
    g_assert_cmphex(qtest_readl(qts, DRAM + 0x00300030), ==, 0);

    /* Group 1, at bank 0x100B */
    qtest_writew(qts, REG(0x100b, 0x0a), 0xbeef);
    qtest_writew(qts, REG(0x100b, 0x0b), 0xdead);
    qtest_writew(qts, REG(0x100b, 0x02), 0x4024);
    qtest_writew(qts, REG(0x100b, 0x06), 0x0000);
    qtest_writew(qts, REG(0x100b, 0x07), 0x0040);
    qtest_writew(qts, REG(0x100b, 0x08), 0x10);
    qtest_writew(qts, REG(0x100b, 0x00), 1);
    g_assert_cmphex(qtest_readw(qts, REG(0x100b, 0x01)) & BDMA_DONE, ==,
                    BDMA_DONE);
    g_assert_cmphex(qtest_readl(qts, DRAM + 0x00400000), ==, 0xdeadbeef);
    qtest_quit(qts);
}

/*
 * A copy of 1 MiB goes on after the write that starts it: busy, with no
 * done or interrupt bit, until its last byte
 */
#define LONG_SRC            0x00800000
#define LONG_DST            0x00a00000
#define LONG_LEN            (1024 * 1024)

static void long_copy_start(QTestState *qts, const uint8_t *data)
{
    qtest_memwrite(qts, DRAM + LONG_SRC, data, LONG_LEN);
    qtest_memset(qts, DRAM + LONG_DST, 0, LONG_LEN + 1);
    bdma_start(qts, 0, 0x4140, 0x0002, LONG_SRC, LONG_DST, LONG_LEN);
    g_assert_cmphex(qtest_readw(qts, BDMA(0, BDMA_STATUS)), ==, BDMA_BUSY);
    g_assert_cmphex(qtest_readb(qts, DRAM + LONG_DST + LONG_LEN / 4), ==, 0);
}

static void long_copy_check(QTestState *qts, const uint8_t *data)
{
    g_autofree uint8_t *got = g_malloc(LONG_LEN);

    qtest_clock_step(qts, 100 * 1000 * 1000);
    g_assert_cmphex(qtest_readw(qts, BDMA(0, BDMA_STATUS)), ==,
                    BDMA_DONE | BDMA_INT);
    qtest_memread(qts, DRAM + LONG_DST, got, LONG_LEN);
    g_assert_cmpmem(got, LONG_LEN, data, LONG_LEN);
    g_assert_cmphex(qtest_readb(qts, DRAM + LONG_DST + LONG_LEN), ==, 0);
    qtest_writew(qts, BDMA(0, BDMA_STATUS), BDMA_DONE | BDMA_INT);
}

static void long_copy_dropped(QTestState *qts)
{
    qtest_clock_step(qts, 100 * 1000 * 1000);
    g_assert_cmphex(qtest_readw(qts, BDMA(0, BDMA_STATUS)), ==, 0);
    g_assert_cmphex(qtest_readb(qts, DRAM + LONG_DST + LONG_LEN - 1), ==, 0);
}

static void test_bdma_long(void)
{
    QTestState *qts = qtest_init("-machine ssc377d");
    g_autofree uint8_t *data = g_malloc(LONG_LEN);

    for (int i = 0; i < LONG_LEN; i++) {
        data[i] = (i * 5 + (i >> 12)) | 1;
    }
    long_copy_start(qts, data);
    long_copy_check(qts, data);
    /* A write of the status register's other byte is no 1 to its bits */
    long_copy_start(qts, data);
    qtest_writeb(qts, BDMA(0, BDMA_STATUS) + 1, 0);
    long_copy_check(qts, data);

    /* The stop bit, a 1 to the busy bit and a reset give it up */
    long_copy_start(qts, data);
    qtest_writew(qts, BDMA(0, BDMA_CTRL), 0x10);
    long_copy_dropped(qts);
    long_copy_start(qts, data);
    qtest_writew(qts, BDMA(0, BDMA_STATUS), BDMA_BUSY);
    long_copy_dropped(qts);
    long_copy_start(qts, data);
    qtest_system_reset(qts);
    long_copy_dropped(qts);

    /* A new trigger starts over; another channel's does not disturb it */
    long_copy_start(qts, data);
    bdma_start(qts, 0, 0x4140, 0x0002, LONG_SRC, LONG_DST + 0x200000, 0x40);
    g_assert_cmphex(qtest_readw(qts, BDMA(0, BDMA_STATUS)), ==,
                    BDMA_DONE | BDMA_INT);
    qtest_writew(qts, BDMA(0, BDMA_STATUS), BDMA_DONE | BDMA_INT);
    long_copy_dropped(qts);
    long_copy_start(qts, data);
    bdma_start(qts, 1, 0x4140, 0, LONG_SRC, LONG_DST + 0x200000, 0x40);
    bdma_wait(qts, 1);
    long_copy_check(qts, data);

    /* Saved in the middle, it goes on in the machine that loads it */
    long_copy_start(qts, data);
    qts = i6c_migrate(qts, "-machine ssc377d");
    g_assert_cmphex(qtest_readw(qts, BDMA(0, BDMA_STATUS)), ==, BDMA_BUSY);
    qtest_clock_step(qts, 1000 * 1000 * 1000);
    long_copy_check(qts, data);
    qtest_quit(qts);
}

/* A page program whose data comes from DRAM through BDMA */
static void test_bdma_program(void)
{
    g_autofree char *path = make_nor_image(NULL, 0);
    QTestState *qts = start_flash(path, NULL);
    uint8_t se[] = { 0x20, 0x04, 0x00, 0x00 };
    uint8_t pp[] = { 0x02, 0x04, 0x00, 0x00 };
    uint8_t data[64], buf[64];

    for (int i = 0; i < sizeof(data); i++) {
        data[i] = 0xa0 ^ i;
    }
    qtest_memwrite(qts, DRAM + 0x00500000, data, sizeof(data));
    nor_wren(qts);
    nor_cmd(qts, se, sizeof(se), NULL, 0);
    nor_wren(qts);

    sw_cs(qts, true);
    fsp_fire(qts, pp, sizeof(pp), NULL, 0);
    /* Send nothing from the WBF, and 64 bytes from outside */
    qtest_writew(qts, FSP(FSP_CTRL), 0x0007);
    qtest_writew(qts, FSP(FSP_OUTSIDE_CTRL), 0x1000);
    qtest_writew(qts, FSP(FSP_OUTSIDE_SIZE), sizeof(data) + 1);
    qtest_writew(qts, FSP(FSP_WSIZE), 0);
    qtest_writew(qts, FSP(FSP_RSIZE), 0);
    qtest_writew(qts, FSP(FSP_TRIGGER), 1);
    g_assert_cmphex(qtest_readw(qts, FSP(FSP_DONE)) & 1, ==, 0);
    bdma_start(qts, 0, 0x2b40, 0x0000, 0x00500000, 0, sizeof(data));
    bdma_wait(qts, 0);
    g_assert_cmphex(qtest_readw(qts, FSP(FSP_DONE)) & 1, ==, 1);
    qtest_writew(qts, FSP(FSP_CLEAR_DONE), 1);
    qtest_writew(qts, FSP(FSP_OUTSIDE_CTRL), 0);
    qtest_writew(qts, FSP(FSP_OUTSIDE_SIZE), 0);
    sw_cs(qts, false);

    nor_read(qts, 0x040000, buf, sizeof(buf));
    g_assert_cmpmem(buf, sizeof(buf), data, sizeof(data));
    qtest_quit(qts);
    unlink(path);
}

/*
 * The same with the channel started first: it stays busy until a fire
 * takes its bytes. The fire carries the command and address in the WBF,
 * with the outside data in place of byte 4.
 */
static void test_bdma_program_early(void)
{
    g_autofree char *path = make_nor_image(NULL, 0);
    QTestState *qts = start_flash(path, NULL);
    uint8_t se[] = { 0x20, 0x04, 0x00, 0x00 };
    uint8_t pp[] = { 0x02, 0x04, 0x00, 0x20 };
    uint8_t data[68], buf[68];

    qtest_irq_intercept_in(qts, "/machine/gic");
    qtest_writew(qts, INTC_IRQ_MASK(40), 0xffff & ~(1 << (40 % 16)));
    for (int i = 0; i < sizeof(data); i++) {
        data[i] = 0x35 ^ i;
    }
    qtest_memwrite(qts, DRAM + 0x00500000, data, sizeof(data));
    nor_wren(qts);
    nor_cmd(qts, se, sizeof(se), NULL, 0);

    nor_wren(qts);
    sw_cs(qts, true);
    qtest_writew(qts, FSP(FSP_CTRL), 0x0007);
    bdma_start(qts, 0, 0x2b41, 0x0002, 0x00500000, 0, sizeof(data));
    g_assert_cmphex(qtest_readw(qts, BDMA(0, BDMA_STATUS)), ==, BDMA_BUSY);
    g_assert_false(qtest_get_irq(qts, 32 + 40));
    for (int k = 0; k < sizeof(pp); k++) {
        qtest_writeb(qts, FSP(FSP_WBF0 + k / 2) + (k & 1), pp[k]);
    }
    qtest_writew(qts, FSP(FSP_OUTSIDE_CTRL), 0x1004);
    qtest_writew(qts, FSP(FSP_OUTSIDE_SIZE), sizeof(data) + 1);
    qtest_writew(qts, FSP(FSP_WSIZE), sizeof(pp));
    qtest_writew(qts, FSP(FSP_RSIZE), 0);
    qtest_writew(qts, FSP(FSP_TRIGGER), 1);
    g_assert_cmphex(qtest_readw(qts, FSP(FSP_DONE)) & 1, ==, 1);
    g_assert_cmphex(qtest_readw(qts, BDMA(0, BDMA_STATUS)), ==,
                    BDMA_DONE | BDMA_INT);
    g_assert_true(qtest_get_irq(qts, 32 + 40));
    qtest_writew(qts, BDMA(0, BDMA_STATUS), BDMA_DONE | BDMA_INT);
    g_assert_false(qtest_get_irq(qts, 32 + 40));
    qtest_writew(qts, FSP(FSP_CLEAR_DONE), 1);
    qtest_writew(qts, FSP(FSP_OUTSIDE_CTRL), 0);
    qtest_writew(qts, FSP(FSP_OUTSIDE_SIZE), 0);
    sw_cs(qts, false);

    nor_read(qts, 0x040020, buf, sizeof(buf));
    g_assert_cmpmem(buf, sizeof(buf), data, sizeof(data));
    nor_read(qts, 0x040000, buf, 0x20);
    for (int i = 0; i < 0x20; i++) {
        g_assert_cmphex(buf[i], ==, 0xff);
    }
    qtest_quit(qts);
    unlink(path);
}

/*
 * Transfers and fires given up. Each case programs one page at PROG_ADDR
 * with the 64 bytes at NEW_DATA; the bytes at OLD_DATA belong to a
 * channel given up and must not reach the flash.
 */
#define PROG_ADDR           0x040000
#define PROG_LEN            64
#define OLD_DATA            0x00500000
#define NEW_DATA            0x00600000

static QTestState *start_program(const char *path, const char *log)
{
    g_autofree char *opts = log ? g_strdup_printf(" -d guest_errors -D %s", log)
                                : g_strdup("");
    QTestState *qts = qtest_initf("-machine ssc377d "
                                  "-drive if=mtd,format=raw,file=%s%s",
                                  path, opts);

    for (int i = 0; i < 3 * PROG_LEN; i++) {
        qtest_writeb(qts, DRAM + OLD_DATA + i, 0x0f);
        qtest_writeb(qts, DRAM + NEW_DATA + i, 0x35 ^ i);
    }
    return qts;
}

/* Erase, enable the write and leave the chip select to the FSP */
static void program_prepare(QTestState *qts)
{
    uint8_t se[] = { 0x20, PROG_ADDR >> 16, 0x00, 0x00 };

    nor_wren(qts);
    nor_cmd(qts, se, sizeof(se), NULL, 0);
    nor_wren(qts);
    qtest_writeb(qts, QSPI(QSPI_CS), CS_SW_HIGH);
}

static void bdma_start_fsp(QTestState *qts, int ch, uint32_t src, uint32_t len)
{
    bdma_start(qts, ch, 0x2b41, 0x0000, src, 0, len);
}

static void check_bdma_status(QTestState *qts, int ch, uint16_t want)
{
    g_assert_cmphex(qtest_readw(qts, BDMA(ch, BDMA_STATUS)), ==, want);
}

static bool fsp_done(QTestState *qts)
{
    return qtest_readw(qts, FSP(FSP_DONE)) & 1;
}

/* The program command and address, then PROG_LEN outside bytes */
static void program_fire(QTestState *qts)
{
    uint8_t pp[] = { 0x02, PROG_ADDR >> 16, 0x00, 0x00 };

    for (int k = 0; k < sizeof(pp); k++) {
        qtest_writeb(qts, FSP(FSP_WBF0 + k / 2) + (k & 1), pp[k]);
    }
    qtest_writew(qts, FSP(FSP_OUTSIDE_CTRL), 0x1000 | sizeof(pp));
    qtest_writew(qts, FSP(FSP_OUTSIDE_SIZE), PROG_LEN + 1);
    qtest_writew(qts, FSP(FSP_WSIZE), sizeof(pp));
    qtest_writew(qts, FSP(FSP_RSIZE), 0);
    qtest_writew(qts, FSP(FSP_TRIGGER), 1);
}

static void program_end(QTestState *qts)
{
    qtest_writew(qts, FSP(FSP_CLEAR_DONE), 1);
    qtest_writew(qts, FSP(FSP_OUTSIDE_CTRL), 0);
    qtest_writew(qts, FSP(FSP_OUTSIDE_SIZE), 0);
}

/* The fire has finished, and the page holds NEW_DATA */
static void program_check(QTestState *qts)
{
    uint8_t want[PROG_LEN + 1], buf[PROG_LEN + 1];

    g_assert_true(fsp_done(qts));
    program_end(qts);
    qtest_memread(qts, DRAM + NEW_DATA, want, PROG_LEN);
    want[PROG_LEN] = 0xff;      /* erased, and no byte more sent */
    nor_read(qts, PROG_ADDR, buf, sizeof(buf));
    g_assert_cmpmem(buf, sizeof(buf), want, sizeof(want));
}

/* A stopped channel feeds no fire, and can be started again */
static void test_bdma_stop(void)
{
    g_autofree char *path = make_nor_image(NULL, 0);
    QTestState *qts = start_program(path, NULL);
    uint16_t ctrl;

    program_prepare(qts);
    bdma_start_fsp(qts, 0, OLD_DATA, PROG_LEN);
    check_bdma_status(qts, 0, BDMA_BUSY);
    qtest_writew(qts, BDMA(0, BDMA_CTRL), 0x10);
    check_bdma_status(qts, 0, 0);
    program_fire(qts);
    g_assert_false(fsp_done(qts));
    bdma_start_fsp(qts, 1, NEW_DATA, PROG_LEN);
    check_bdma_status(qts, 1, BDMA_DONE);
    check_bdma_status(qts, 0, 0);
    program_check(qts);

    /* The trigger as a read-modify-write, as the vendor's bitfields do */
    program_prepare(qts);
    qtest_writew(qts, BDMA(0, BDMA_SRC_H), NEW_DATA >> 16);
    ctrl = qtest_readw(qts, BDMA(0, BDMA_CTRL));
    qtest_writew(qts, BDMA(0, BDMA_CTRL), ctrl | 1);
    check_bdma_status(qts, 0, BDMA_BUSY);
    program_fire(qts);
    check_bdma_status(qts, 0, BDMA_DONE);
    program_check(qts);

    /* That done bit goes with the next start, not with its end */
    program_prepare(qts);
    qtest_writew(qts, BDMA(0, BDMA_CTRL), 1);
    check_bdma_status(qts, 0, BDMA_BUSY);
    program_fire(qts);
    check_bdma_status(qts, 0, BDMA_DONE);
    program_check(qts);
    qtest_quit(qts);
    unlink(path);
}

/* A start clears the done bit of the transfer before it */
static void test_bdma_stale_done(void)
{
    g_autofree char *path = make_nor_image(NULL, 0);
    QTestState *qts = start_program(path, NULL);

    bdma_start(qts, 0, 0x4140, 0x0000, OLD_DATA, 0x00700000, 0x10);
    check_bdma_status(qts, 0, BDMA_DONE);
    program_prepare(qts);
    qtest_writew(qts, BDMA(0, BDMA_SEL), 0x2b41);
    qtest_writew(qts, BDMA(0, BDMA_SRC_H), NEW_DATA >> 16);
    qtest_writew(qts, BDMA(0, BDMA_SIZE_L), PROG_LEN);
    qtest_writew(qts, BDMA(0, BDMA_CTRL), 1);
    check_bdma_status(qts, 0, BDMA_BUSY);
    program_fire(qts);
    check_bdma_status(qts, 0, BDMA_DONE);
    program_check(qts);
    qtest_quit(qts);
    unlink(path);
}

/* Clearing a held channel's busy bit gives its transfer up */
static void test_bdma_busy_clear(void)
{
    g_autofree char *path = make_nor_image(NULL, 0);
    QTestState *qts = start_program(path, NULL);

    program_prepare(qts);
    bdma_start_fsp(qts, 0, OLD_DATA, PROG_LEN);
    qtest_writew(qts, BDMA(0, BDMA_STATUS), BDMA_BUSY);
    check_bdma_status(qts, 0, 0);
    program_fire(qts);
    g_assert_false(fsp_done(qts));
    bdma_start_fsp(qts, 1, NEW_DATA, PROG_LEN);
    check_bdma_status(qts, 0, 0);
    program_check(qts);
    qtest_quit(qts);
    unlink(path);
}

/* A held channel gives way to a new start on another, in either group */
static void test_bdma_new_start(void)
{
    static const int chans[][2] = { { 0, 1 }, { 0, 4 }, { 6, 2 }, { 5, 7 } };
    g_autofree char *path = make_nor_image(NULL, 0);
    QTestState *qts = start_program(path, NULL);

    for (int i = 0; i < ARRAY_SIZE(chans); i++) {
        int old = chans[i][0], new = chans[i][1];

        program_prepare(qts);
        bdma_start_fsp(qts, old, OLD_DATA, PROG_LEN);
        check_bdma_status(qts, old, BDMA_BUSY);
        bdma_start_fsp(qts, new, NEW_DATA, PROG_LEN);
        check_bdma_status(qts, old, 0);
        check_bdma_status(qts, new, BDMA_BUSY);
        program_fire(qts);
        check_bdma_status(qts, new, BDMA_DONE);
        program_check(qts);
    }
    qtest_quit(qts);
    unlink(path);
}

/* And to the FSP's reset bit, for a fire that comes before the start */
static void test_bdma_fsp_reset(void)
{
    g_autofree char *path = make_nor_image(NULL, 0);
    QTestState *qts = start_program(path, NULL);

    for (int old = 0; old < 8; old += 4) {
        program_prepare(qts);
        bdma_start_fsp(qts, old, OLD_DATA, PROG_LEN);
        qtest_writew(qts, FSP(FSP_CTRL), 0x0007);
        check_bdma_status(qts, old, 0);
        program_fire(qts);
        g_assert_false(fsp_done(qts));
        bdma_start_fsp(qts, 1, NEW_DATA, PROG_LEN);
        program_check(qts);
    }
    qtest_quit(qts);
    unlink(path);
}

/* A channel longer than the fire: held for the next, and logged once */
static void test_bdma_leftover(void)
{
    g_autofree char *path = make_nor_image(NULL, 0);
    g_autofree char *log = g_strconcat(path, ".log", NULL);
    g_autofree char *text = NULL;
    QTestState *qts = start_program(path, log);
    const char *msg;

    program_prepare(qts);
    bdma_start_fsp(qts, 0, NEW_DATA, 3 * PROG_LEN);
    g_assert_true(!g_file_get_contents(log, &text, NULL, NULL) ||
                  !strstr(text, "bytes left"));
    for (int i = 0; i < 3; i++) {
        check_bdma_status(qts, 0, BDMA_BUSY);
        program_fire(qts);
        g_assert_true(fsp_done(qts));
        program_end(qts);
    }
    check_bdma_status(qts, 0, BDMA_DONE);
    qtest_quit(qts);

    g_free(text);
    g_assert_true(g_file_get_contents(log, &text, NULL, NULL));
    msg = strstr(text, "bytes left");
    g_assert_nonnull(msg);
    g_assert_nonnull(strstr(text, "channel 0: 128 of 192 bytes left"));
    g_assert_null(strstr(msg + 1, "bytes left"));
    unlink(log);
    unlink(path);
}

/* A fire given up while it waits takes no byte of the next program */
static void test_fire_given_up(void)
{
    g_autofree char *path = make_nor_image(NULL, 0);
    QTestState *qts = start_program(path, NULL);

    /* By the FSP's reset bit */
    program_prepare(qts);
    program_fire(qts);
    g_assert_false(fsp_done(qts));
    qtest_writew(qts, FSP(FSP_CTRL), 0x0007);
    g_assert_false(fsp_done(qts));
    bdma_start_fsp(qts, 0, NEW_DATA, PROG_LEN);
    check_bdma_status(qts, 0, BDMA_BUSY);
    program_end(qts);
    program_prepare(qts);
    bdma_start_fsp(qts, 0, NEW_DATA, PROG_LEN);
    program_fire(qts);
    check_bdma_status(qts, 0, BDMA_DONE);
    program_check(qts);

    /* Not by a write of the other byte, with that bit still set */
    program_prepare(qts);
    program_fire(qts);
    g_assert_cmphex(qtest_readw(qts, FSP(FSP_CTRL)), ==, 0x0007);
    qtest_writeb(qts, FSP(FSP_CTRL) + 1, 0);
    bdma_start_fsp(qts, 0, NEW_DATA, PROG_LEN);
    check_bdma_status(qts, 0, BDMA_DONE);
    program_check(qts);

    /* By turning the outside data off, with no reset after it */
    program_prepare(qts);
    program_fire(qts);
    qtest_writew(qts, FSP(FSP_OUTSIDE_CTRL), 0);
    qtest_writew(qts, FSP(FSP_OUTSIDE_SIZE), 0);
    bdma_start_fsp(qts, 0, NEW_DATA, PROG_LEN);
    check_bdma_status(qts, 0, BDMA_BUSY);
    qtest_writew(qts, BDMA(0, BDMA_CTRL), 0x10);

    /*
     * By a new trigger: an RDID is a new command, not more of the old
     * one. The outside data stays on, for a command the fire has not.
     */
    program_prepare(qts);
    program_fire(qts);
    qtest_writew(qts, FSP(FSP_OUTSIDE_CTRL), 0x1100);
    qtest_writeb(qts, FSP(FSP_WBF0), 0x9f);
    qtest_writew(qts, FSP(FSP_WSIZE), 1);
    qtest_writew(qts, FSP(FSP_RSIZE), 3);
    qtest_writew(qts, FSP(FSP_TRIGGER), 1);
    g_assert_true(fsp_done(qts));
    g_assert_cmphex(qtest_readl(qts, FSP(FSP_RBF0)), ==, 0x40ef);
    g_assert_cmphex(qtest_readb(qts, FSP(FSP_RBF0 + 1)), ==, 0x18);
    qtest_quit(qts);
    unlink(path);
}

/* The page in the image and in the array: the first bytes, then erased */
static void check_page(QTestState *qts, const char *path, int len)
{
    uint8_t want[PROG_LEN], buf[PROG_LEN];
    g_autofree char *file = NULL;

    memset(want, 0xff, sizeof(want));
    qtest_memread(qts, DRAM + NEW_DATA, want, len);
    g_assert_true(g_file_get_contents(path, &file, NULL, NULL));
    g_assert_cmpmem(file + PROG_ADDR, PROG_LEN, want, PROG_LEN);
    nor_read(qts, PROG_ADDR, buf, sizeof(buf));
    g_assert_cmpmem(buf, sizeof(buf), want, sizeof(want));
}

/*
 * A reset in the middle of a page program: the bytes that the part had by
 * then are in the array and in the image
 */
static void test_program_reset(void)
{
    g_autofree char *path = make_nor_image(NULL, 0);
    QTestState *qts = start_program(path, NULL);

    program_prepare(qts);
    program_fire(qts);
    bdma_start_fsp(qts, 0, NEW_DATA, PROG_LEN / 4);
    g_assert_false(fsp_done(qts));
    qtest_system_reset(qts);
    check_page(qts, path, PROG_LEN / 4);

    /* Under the software chip select too */
    program_prepare(qts);
    qtest_writeb(qts, QSPI(QSPI_CS), CS_SW_EN);
    program_fire(qts);
    bdma_start_fsp(qts, 0, NEW_DATA, PROG_LEN / 2);
    qtest_system_reset(qts);
    check_page(qts, path, PROG_LEN / 2);
    qtest_quit(qts);
    unlink(path);
}

/* Once migrated, the image is the other machine's: no reset writes it */
static void test_program_reset_migrated(void)
{
    g_autofree char *path = make_nor_image(NULL, 0);
    g_autofree char *state = g_strconcat(path, ".state", NULL);
    g_autofree char *uri = g_strdup_printf("file:%s", state);
    g_autofree char *file = NULL;
    QTestState *qts = start_program(path, NULL);

    program_prepare(qts);
    program_fire(qts);
    bdma_start_fsp(qts, 0, NEW_DATA, PROG_LEN / 4);
    qtest_qmp_assert_success(qts, "{ 'execute': 'migrate', 'arguments': "
                             "{ 'uri': %s } }", uri);
    i6c_wait_status(qts, "query-migrate", "completed");
    qtest_system_reset(qts);
    qtest_quit(qts);
    g_assert_true(g_file_get_contents(path, &file, NULL, NULL));
    g_assert_cmphex(le32(file + PROG_ADDR), ==, 0xffffffff);
    unlink(state);
    unlink(path);
}

/* RDSR, then the program with its outside bytes as a second command */
static void program_fire_second(QTestState *qts)
{
    qtest_writew(qts, FSP(FSP_WBF0), 0x0205);
    qtest_writew(qts, FSP(FSP_WBF0 + 1), PROG_ADDR >> 16);
    qtest_writew(qts, FSP(FSP_WBF0 + 2), 0);
    qtest_writew(qts, FSP(FSP_CTRL), 0x0007 | CTRL_SECOND_CMD);
    qtest_writew(qts, FSP(FSP_OUTSIDE_CTRL), 0x1104);
    qtest_writew(qts, FSP(FSP_OUTSIDE_SIZE), PROG_LEN + 1);
    qtest_writew(qts, FSP(FSP_WSIZE), 0x0041);
    qtest_writew(qts, FSP(FSP_RSIZE), 0x0001);
    qtest_writew(qts, FSP(FSP_TRIGGER), 1);
    g_assert_cmphex(qtest_readb(qts, FSP(FSP_RBF0)), ==, 0x02);
    g_assert_false(fsp_done(qts));
}

/*
 * The second command is turned off while the fire waits in it. The program
 * still ends, and the part takes the next opcode as one.
 */
static void test_fire_second_off(void)
{
    g_autofree char *path = make_nor_image(NULL, 0);
    QTestState *qts = start_program(path, NULL);
    uint8_t rdid = 0x9f, id[3], want[PROG_LEN], buf[PROG_LEN];

    program_prepare(qts);
    program_fire_second(qts);
    qtest_writew(qts, FSP(FSP_CTRL), 0x0005);
    bdma_start_fsp(qts, 0, NEW_DATA, PROG_LEN);
    check_bdma_status(qts, 0, BDMA_DONE);
    g_assert_true(fsp_done(qts));
    program_end(qts);
    fsp_fire(qts, &rdid, 1, id, 3);
    g_assert_cmphex(id[0] << 16 | id[1] << 8 | id[2], ==, 0xef4018);
    qtest_memread(qts, DRAM + NEW_DATA, want, PROG_LEN);
    nor_read(qts, PROG_ADDR, buf, PROG_LEN);
    g_assert_cmpmem(buf, PROG_LEN, want, PROG_LEN);
    qtest_quit(qts);
    unlink(path);
}

/* A fire held for its outside bytes is saved, and ends after the load */
static void test_fire_migrate(void)
{
    g_autofree char *path = make_nor_image(NULL, 0);
    g_autofree char *args = g_strdup_printf(
        "-machine ssc377d -drive if=mtd,format=raw,file=%s", path);
    QTestState *qts = start_program(path, NULL);

    program_prepare(qts);
    program_fire(qts);
    /* A quarter of its bytes come before, the rest after */
    bdma_start_fsp(qts, 0, NEW_DATA, PROG_LEN / 4);
    check_bdma_status(qts, 0, BDMA_DONE);
    g_assert_false(fsp_done(qts));
    qts = i6c_migrate(qts, args);
    g_assert_false(fsp_done(qts));
    bdma_start_fsp(qts, 0, NEW_DATA + PROG_LEN / 4, PROG_LEN * 3 / 4);
    check_bdma_status(qts, 0, BDMA_DONE);
    program_check(qts);

    /* And with the channel started first and held */
    program_prepare(qts);
    bdma_start_fsp(qts, 0, NEW_DATA, PROG_LEN);
    check_bdma_status(qts, 0, BDMA_BUSY);
    qts = i6c_migrate(qts, args);
    check_bdma_status(qts, 0, BDMA_BUSY);
    program_fire(qts);
    check_bdma_status(qts, 0, BDMA_DONE);
    program_check(qts);

    /* Two commands, held in the second: the first, RDSR, is not run again */
    program_prepare(qts);
    program_fire_second(qts);
    qts = i6c_migrate(qts, args);
    bdma_start_fsp(qts, 0, NEW_DATA, PROG_LEN);
    check_bdma_status(qts, 0, BDMA_DONE);
    g_assert_cmphex(qtest_readb(qts, FSP(FSP_RBF0)), ==, 0x02);
    program_check(qts);
    qtest_quit(qts);
    unlink(path);
}

/* A saved state whose held fire points outside its buffers is refused */
static void test_fire_bad_state(void)
{
    /* Its fields after the two register banks */
    static const struct {
        int off;
        uint32_t good, bad;
    } f[] = {
        { 0, PROG_LEN, 0x1000 },        /* the outside bytes due */
        { 5, 0, 3 },                    /* the command it goes on in */
        { 5, 0, 0xffffffff },
        { 9, 5, 17 },                   /* the byte */
        { 9, 5, 0x80000000 },
        { 9, 5, 5 },                    /* as saved: it loads */
    };
    static const char name[] = "\x09sstar-fsp";
    g_autofree char *path = make_nor_image(NULL, 0);
    g_autofree char *state = NULL, *data = NULL, *uri = NULL;
    QTestState *qts = start_program(path, NULL);
    char *p;
    gsize len;

    program_prepare(qts);
    program_fire(qts);
    state = i6c_save(qts);
    uri = g_strdup_printf("file:%s", state);
    g_assert_true(g_file_get_contents(state, &data, &len, NULL));
    p = i6c_find(data, len, name, strlen(name));
    /* The name, the instance and version, then two banks of 0x80 */
    p += strlen(name) + 8 + 2 * 0x100;

    for (int i = 0; i < ARRAY_SIZE(f); i++) {
        g_assert_cmphex(ldl_be_p(p + f[i].off), ==, f[i].good);
        stl_be_p(p + f[i].off, f[i].bad);
        g_assert_true(g_file_set_contents(state, data, len, NULL));
        qts = qtest_initf("-machine ssc377d -incoming defer "
                          "-drive if=mtd,format=raw,file=%s", path);
        qtest_qmp_assert_success(qts, "{ 'execute': 'migrate-incoming', "
                                 "'arguments': { 'uri': %s, "
                                 "'exit-on-error': false } }", uri);
        i6c_wait_status(qts, "query-migrate",
                        f[i].good == f[i].bad ? "completed" : "failed");
        qtest_quit(qts);
        stl_be_p(p + f[i].off, f[i].good);
    }
    unlink(state);
    unlink(path);
}

static void nand_page_read(QTestState *qts, uint32_t page)
{
    uint8_t cmd[] = { 0x13, page >> 16, page >> 8, page };
    uint8_t st[] = { 0x0f, 0xc0 }, status;

    nor_cmd(qts, cmd, sizeof(cmd), NULL, 0);
    nor_cmd(qts, st, sizeof(st), &status, 1);
    g_assert_cmphex(status, ==, 0);
}

static void nand_read_cache(QTestState *qts, uint8_t op, int dummy,
                            uint16_t col, uint8_t *buf, int len)
{
    uint8_t cmd[7] = { op, col >> 8, col };

    nor_cmd(qts, cmd, 3 + dummy, buf, len);
}

static void check_nand_page(const uint8_t *buf, uint32_t page, uint16_t col,
                            int len)
{
    for (int i = 0; i < len; i++) {
        uint32_t c = col + i;
        uint8_t want = c < NAND_PAGE ? nand_byte(page * NAND_PAGE + c) : 0xff;

        g_assert_cmphex(buf[i], ==, want);
    }
}

/* The SNI's ID, and page reads through the cache by every path */
static void test_nand_read(void)
{
    g_autofree char *path = make_nand_image();
    QTestState *qts = start_flash(path, NULL);
    uint8_t rst = 0xff, rdid[] = { 0x9f, 0x00 }, id[3];
    uint8_t buf[0x100];

    nor_cmd(qts, &rst, 1, NULL, 0);
    nor_cmd(qts, rdid, sizeof(rdid), id, sizeof(id));
    g_assert_cmphex(id[0], ==, 0xc8);
    g_assert_cmphex(id[1], ==, 0xd1);

    nand_page_read(qts, 70);
    nand_read_cache(qts, 0x03, 1, 0x10, buf, 20);
    check_nand_page(buf, 70, 0x10, 20);
    nand_read_cache(qts, 0x6b, 1, 0x7f8, buf, 16);
    check_nand_page(buf, 70, 0x7f8, 16);
    nand_read_cache(qts, 0xeb, 4, 0x100, buf, 4);
    check_nand_page(buf, 70, 0x100, 4);

    /* The hardware read path takes the column: BDMA and the window */
    sw_cs(qts, true);
    bdma_start(qts, 0, 0x4035, 0x0000, 0x40, 0x00100000, sizeof(buf));
    bdma_wait(qts, 0);
    sw_cs(qts, false);
    qtest_memread(qts, DRAM + 0x00100000, buf, sizeof(buf));
    check_nand_page(buf, 70, 0x40, sizeof(buf));
    g_assert_cmphex(qtest_readl(qts, WINDOW + 0x200), ==,
                    nand_byte(70 * NAND_PAGE + 0x200) |
                    nand_byte(70 * NAND_PAGE + 0x201) << 8 |
                    nand_byte(70 * NAND_PAGE + 0x202) << 16 |
                    (uint32_t)nand_byte(70 * NAND_PAGE + 0x203) << 24);
    qtest_quit(qts);
    unlink(path);
}

/* Erase a block, program a page, read it back from the cache and file */
static void test_nand_program_erase(void)
{
    g_autofree char *path = make_nand_image();
    QTestState *qts = start_flash(path, NULL);
    uint8_t wren = 0x06, st[] = { 0x0f, 0xc0 }, status;
    uint8_t erase[] = { 0xd8, 0x00, 0x00, 0x81 };
    uint8_t load[2 + 3 + 8] = { 0x02, 0x00, 0x20 };
    uint8_t exec[] = { 0x10, 0x00, 0x00, 0x83 };
    uint8_t buf[8], data[8] = { 1, 2, 3, 4, 5, 6, 7, 8 };
    g_autofree char *file = NULL;
    gsize len;

    /* Without write enable the erase fails */
    nor_cmd(qts, erase, sizeof(erase), NULL, 0);
    nor_cmd(qts, st, sizeof(st), &status, 1);
    g_assert_cmphex(status, ==, 0x04);

    /* E_FAIL stays until the next erase */
    nor_cmd(qts, &wren, 1, NULL, 0);
    nor_cmd(qts, st, sizeof(st), &status, 1);
    g_assert_cmphex(status, ==, 0x06);
    nor_cmd(qts, erase, sizeof(erase), NULL, 0);
    nor_cmd(qts, st, sizeof(st), &status, 1);
    g_assert_cmphex(status, ==, 0);
    nand_page_read(qts, 0x83);
    nand_read_cache(qts, 0x0b, 1, 0x20, buf, sizeof(buf));
    for (int i = 0; i < sizeof(buf); i++) {
        g_assert_cmphex(buf[i], ==, 0xff);
    }

    nor_cmd(qts, &wren, 1, NULL, 0);
    memcpy(load + 3, data, sizeof(data));
    nor_cmd(qts, load, 3 + sizeof(data), NULL, 0);
    nor_cmd(qts, exec, sizeof(exec), NULL, 0);
    nor_cmd(qts, st, sizeof(st), &status, 1);
    g_assert_cmphex(status, ==, 0);
    nand_page_read(qts, 0x83);
    nand_read_cache(qts, 0x03, 1, 0x1e, buf, sizeof(buf));
    g_assert_cmphex(buf[0], ==, 0xff);
    g_assert_cmphex(buf[1], ==, 0xff);
    g_assert_cmpmem(buf + 2, 6, data, 6);

    /* The same page again, not erased: a program only clears bits */
    nor_cmd(qts, &wren, 1, NULL, 0);
    memset(load + 3, 0x06, sizeof(data));
    nor_cmd(qts, load, 3 + sizeof(data), NULL, 0);
    nor_cmd(qts, exec, sizeof(exec), NULL, 0);
    nand_page_read(qts, 0x83);
    nand_read_cache(qts, 0x03, 1, 0x20, buf, sizeof(buf));
    for (int i = 0; i < sizeof(buf); i++) {
        data[i] &= 0x06;
        g_assert_cmphex(buf[i], ==, data[i]);
    }
    qtest_quit(qts);

    /* The page reached the image; the next page is untouched */
    g_assert_true(g_file_get_contents(path, &file, &len, NULL));
    g_assert_cmpuint(len, ==, NAND_SIZE);
    g_assert_cmpmem(file + 0x83 * NAND_PAGE + 0x20, 8, data, 8);
    g_assert_cmphex((uint8_t)file[0x84 * NAND_PAGE], ==, 0xff);
    g_assert_cmphex((uint8_t)file[0xbf * NAND_PAGE + 0x7ff], ==, 0xff);
    g_assert_cmphex((uint8_t)file[0xc0 * NAND_PAGE], ==,
                    nand_byte(0xc0 * NAND_PAGE));
    unlink(path);
}

/*
 * A part of over 1 GiB is refused. 32769 blocks of 128 KiB are 4 GiB and
 * one block, which 32 bits cut to a part the size of a block.
 */
static void test_nand_size(void)
{
    static const uint16_t blocks[] = { 8193, 32769, 65535 };

    for (int i = 0; i < ARRAY_SIZE(blocks); i++) {
        g_autofree char *path = make_nand_image_sni(blocks[i]);
        g_autofree char *args = g_strdup_printf(
            "-machine ssc377d -drive if=mtd,format=raw,file=%s", path);

        i6c_refused(args, "the most is 1024 MiB");
        unlink(path);
    }
}

static void image_resize(const char *path, off_t size)
{
    int fd = open(path, O_WRONLY);

    g_assert_cmpint(fd, >=, 0);
    g_assert_cmpint(ftruncate(fd, size), ==, 0);
    close(fd);
}

/* An image larger than its part is refused, not cut */
static void test_image_size(void)
{
    g_autofree char *nor = make_nor_image(NULL, 0);
    g_autofree char *nand = make_nand_image();
    g_autofree char *nor_args = g_strdup_printf(
        "-machine ssc377d -drive if=mtd,format=raw,file=%s", nor);
    g_autofree char *nand_args = g_strdup_printf(
        "-machine ssc377d -drive if=mtd,format=raw,file=%s", nand);
    QTestState *qts;

    image_resize(nor, 64 * 1024 * 1024);
    qts = qtest_init(nor_args);
    qtest_quit(qts);
    image_resize(nor, 64 * 1024 * 1024 + 512);
    i6c_refused(nor_args, "the most a SPI NOR has here is 64 MiB");
    unlink(nor);

    image_resize(nand, NAND_SIZE + 512);
    i6c_refused(nand_args, "its SNI gives a SPI NAND of 2 MiB");
    unlink(nand);
}

/* With a flash image and no firmware, reset copies the IPL to the IMI */
static void test_rom_ipl(void)
{
    g_autofree char *path = make_nor_image(NULL, 0);
    QTestState *qts = start_flash(path, NULL);

    g_assert_cmphex(qtest_readl(qts, IMI), ==, 0xea00000a);
    g_assert_cmphex(qtest_readl(qts, IMI + 4), ==, 0x5f4c5049);
    g_assert_cmphex(qtest_readb(qts, IMI + IPL_SIZE - 1), ==,
                    (uint8_t)((IPL_SIZE - 1) * 7 + ((IPL_SIZE - 1) >> 8)));
    g_assert_cmphex(qtest_readb(qts, IMI + IPL_SIZE), ==, 0);
    qtest_quit(qts);
    unlink(path);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);

    qtest_add_func("sigmastar-i6c/nor/rdid", test_rdid);
    qtest_add_func("sigmastar-i6c/nor/sfdp", test_sfdp);
    qtest_add_func("sigmastar-i6c/nor/read-program-erase",
                   test_read_program_erase);
    qtest_add_func("sigmastar-i6c/nor/ear-reset", test_nor_ear_reset);
    qtest_add_func("sigmastar-i6c/bdma/flash", test_bdma_flash);
    qtest_add_func("sigmastar-i6c/bdma/fill-copy", test_bdma_fill_copy);
    qtest_add_func("sigmastar-i6c/bdma/long", test_bdma_long);
    qtest_add_func("sigmastar-i6c/bdma/program", test_bdma_program);
    qtest_add_func("sigmastar-i6c/bdma/program-early",
                   test_bdma_program_early);
    qtest_add_func("sigmastar-i6c/bdma/stop", test_bdma_stop);
    qtest_add_func("sigmastar-i6c/bdma/stale-done", test_bdma_stale_done);
    qtest_add_func("sigmastar-i6c/bdma/busy-clear", test_bdma_busy_clear);
    qtest_add_func("sigmastar-i6c/bdma/new-start", test_bdma_new_start);
    qtest_add_func("sigmastar-i6c/bdma/fsp-reset", test_bdma_fsp_reset);
    qtest_add_func("sigmastar-i6c/bdma/leftover", test_bdma_leftover);
    qtest_add_func("sigmastar-i6c/bdma/fire-given-up", test_fire_given_up);
    qtest_add_func("sigmastar-i6c/bdma/program-reset", test_program_reset);
    qtest_add_func("sigmastar-i6c/bdma/program-reset-migrated",
                   test_program_reset_migrated);
    qtest_add_func("sigmastar-i6c/bdma/fire-second-off", test_fire_second_off);
    qtest_add_func("sigmastar-i6c/bdma/fire-migrate", test_fire_migrate);
    qtest_add_func("sigmastar-i6c/bdma/fire-bad-state", test_fire_bad_state);
    qtest_add_func("sigmastar-i6c/nand/read", test_nand_read);
    qtest_add_func("sigmastar-i6c/nand/program-erase",
                   test_nand_program_erase);
    qtest_add_func("sigmastar-i6c/nand/size", test_nand_size);
    qtest_add_func("sigmastar-i6c/flash/image-size", test_image_size);
    qtest_add_func("sigmastar-i6c/rom/ipl", test_rom_ipl);

    return g_test_run();
}
