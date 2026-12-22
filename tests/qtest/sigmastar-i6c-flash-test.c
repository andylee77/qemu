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
 * before it), a pattern fill and a copy; the CPU read window. A SPI
 * NAND image (SNI at offset 0): its ID, page reads through the cache,
 * programs and erases. The boot ROM's copy of the IPL into the IMI.
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "libqtest.h"

#define RIU                 0x1F000000
#define REG(bank, r)        (RIU + (bank) * 0x200 + (r) * 4)

#define FSP(r)              REG(0x0016, (r))
#define FSP_WBF0            0x60
#define FSP_RBF0            0x65
#define FSP_WSIZE           0x6a
#define FSP_RSIZE           0x6b
#define FSP_CTRL            0x6c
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

#define BDMA(ch, r)         (REG(0x1002, 0) + (ch) * 0x80 + (r) * 4)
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

static char *make_nand_image(void)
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
    stw_le_p(img + 0x26, NAND_BLOCKS);
    stl_le_p(img + 0x1dc, crc32_le(img, 0x1dc));
    g_assert(write(fd, img, NAND_SIZE) == NAND_SIZE);
    close(fd);
    return path;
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
    qtest_writew(qts, REG(0x1009, 0x54 + 40 / 16), 0xffff & ~(1 << (40 % 16)));
    for (int i = 0; i < sizeof(data); i++) {
        data[i] = 0x35 ^ i;
    }
    qtest_memwrite(qts, DRAM + 0x00500000, data, sizeof(data));
    nor_wren(qts);
    nor_cmd(qts, se, sizeof(se), NULL, 0);

    /* A stopped channel gives its bytes to no fire */
    bdma_start(qts, 0, 0x2b41, 0x0000, 0x00600000, 0, sizeof(data));
    g_assert_cmphex(qtest_readw(qts, BDMA(0, BDMA_STATUS)), ==, BDMA_BUSY);
    qtest_writew(qts, BDMA(0, BDMA_CTRL), 0x10);
    g_assert_cmphex(qtest_readw(qts, BDMA(0, BDMA_STATUS)), ==, 0);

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
    qtest_add_func("sigmastar-i6c/bdma/flash", test_bdma_flash);
    qtest_add_func("sigmastar-i6c/bdma/fill-copy", test_bdma_fill_copy);
    qtest_add_func("sigmastar-i6c/bdma/program", test_bdma_program);
    qtest_add_func("sigmastar-i6c/bdma/program-early",
                   test_bdma_program_early);
    qtest_add_func("sigmastar-i6c/nand/read", test_nand_read);
    qtest_add_func("sigmastar-i6c/nand/program-erase",
                   test_nand_program_erase);
    qtest_add_func("sigmastar-i6c/rom/ipl", test_rom_ipl);

    return g_test_run();
}
