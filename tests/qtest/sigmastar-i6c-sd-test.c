/*
 * QTest testcase for the SigmaStar Infinity6C's FCIE SD host
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

/*
 * FCIE IP 1 (bank 0x1410, main intc line 54, GIC SPI 86) with a card
 * image whose blocks hold known bytes, no firmware. Card detect reads
 * low on pad 22; a command goes out from the CFIFO with its response
 * back there and CMD_END, and the interrupt follows the enables; the
 * card is brought up and two blocks are read by DMA, then by an ADMA
 * table, then one is written and read back. A write of several blocks
 * ends as the vendor driver ends it: CMD12 by itself, then the busy
 * detection turned on, which raises BUSY_END. With no card, the pad
 * reads high and a command ends with CMD_NORSP and ERR_STS.
 */

#include "qemu/osdep.h"
#include "libqtest.h"

#define RIU                 0x1F000000
#define REG(bank, r)        (RIU + (bank) * 0x200 + (r) * 4)
#define INTC_IRQ_MASK(k)    REG(0x1009, 0x54 + (k) / 16)
#define SPI_IRQ(k)          (32 + (k))
#define FCIE_LINE           54
#define CDZ_PAD             REG(0x103e, 22)

#define FCIE(r)             REG(0x1410, (r))
#define MIE_EVENT           0x00
#define MIE_INT_EN          0x01
#define DMA_ADDR_L          0x03
#define DMA_ADDR_H          0x04
#define DMA_LEN_L           0x05
#define DMA_LEN_H           0x06
#define JOB_BLK_CNT         0x08
#define BLK_SIZE            0x09
#define CMD_RSP_SIZE        0x0a
#define SD_MODE             0x0b
#define SD_CTL              0x0c
#define SD_STS              0x0d
#define CFIFO               0x20
#define FCIE_RST            0x3f

#define EV_DATA_END         0x01
#define EV_CMD_END          0x02
#define EV_ERR_STS          0x04
#define EV_BUSY_END         0x10
#define CTL_RSP_EN          0x0002
#define CTL_CMD_EN          0x0004
#define CTL_DTRX_EN         0x0008
#define CTL_JOB_DIR         0x0010
#define CTL_ADMA_EN         0x0020
#define CTL_JOB_START       0x0040
#define CTL_BUSY_DET_ON     0x0100
#define STS_CMD_NORSP       0x0008
#define STS_DAT0            0x0100

#define DRAM                0x20000000
#define BUF                 0x00400000      /* bus addresses */
#define ADMA_TABLE          0x00410000
#define CARD_SIZE           (1 * 1024 * 1024)
#define BLK                 512

static char *card_path;

static QTestState *sd_start(bool card)
{
    QTestState *qts;

    if (card) {
        qts = qtest_initf("-machine ssc377d "
                          "-drive if=sd,format=raw,file=%s", card_path);
    } else {
        qts = qtest_init("-machine ssc377d");
    }
    qtest_irq_intercept_in(qts, "/machine/gic");
    qtest_writew(qts, INTC_IRQ_MASK(FCIE_LINE),
                 0xffff & ~(1 << (FCIE_LINE % 16)));
    return qts;
}

static uint8_t cfifo_byte(QTestState *qts, int i)
{
    return qtest_readw(qts, FCIE(CFIFO + i / 2)) >> ((i & 1) * 8);
}

/* One job; returns MIE_EVENT, then clears it */
static uint16_t sd_job(QTestState *qts, int cmd, uint32_t arg, int rsp,
                       uint16_t ctl)
{
    uint16_t ev;

    qtest_writew(qts, FCIE(CFIFO), (arg >> 24) << 8 | 0x40 | cmd);
    qtest_writew(qts, FCIE(CFIFO + 1), (arg & 0xff00) | (arg >> 16 & 0xff));
    qtest_writew(qts, FCIE(CFIFO + 2), arg & 0xff);
    qtest_writew(qts, FCIE(CMD_RSP_SIZE), 5 << 8 | rsp);
    qtest_writew(qts, FCIE(SD_CTL), ctl | CTL_CMD_EN |
                 (rsp ? CTL_RSP_EN : 0));
    qtest_writew(qts, FCIE(SD_CTL), ctl | CTL_CMD_EN |
                 (rsp ? CTL_RSP_EN : 0) | CTL_JOB_START);
    g_assert_cmphex(qtest_readw(qts, FCIE(SD_CTL)) & CTL_JOB_START, ==, 0);
    ev = qtest_readw(qts, FCIE(MIE_EVENT));
    qtest_writew(qts, FCIE(MIE_EVENT), ev);
    return ev;
}

static uint32_t rsp_status(QTestState *qts)
{
    return cfifo_byte(qts, 1) << 24 | cfifo_byte(qts, 2) << 16 |
           cfifo_byte(qts, 3) << 8 | cfifo_byte(qts, 4);
}

/* Up to the transfer state; returns the RCA */
static uint16_t sd_card_up(QTestState *qts)
{
    uint32_t ocr;
    uint16_t rca;
    int i;

    g_assert_cmphex(sd_job(qts, 0, 0, 0, 0), ==, EV_CMD_END);
    g_assert_cmphex(sd_job(qts, 8, 0x1aa, 5, 0), ==, EV_CMD_END);
    g_assert_cmphex(cfifo_byte(qts, 0), ==, 8);
    g_assert_cmphex(rsp_status(qts), ==, 0x1aa);
    for (i = 0; i < 10; i++) {
        sd_job(qts, 55, 0, 5, 0);
        g_assert_cmphex(sd_job(qts, 41, 0x40300000, 5, 0), ==, EV_CMD_END);
        ocr = rsp_status(qts);
        if (ocr & 0x80000000) {
            break;
        }
    }
    g_assert_cmphex(ocr & 0x80000000, ==, 0x80000000);
    g_assert_cmphex(sd_job(qts, 2, 0, 16, 0), ==, EV_CMD_END);
    g_assert_cmphex(cfifo_byte(qts, 0), ==, 0x3f);
    g_assert_cmphex(sd_job(qts, 3, 0, 5, 0), ==, EV_CMD_END);
    rca = rsp_status(qts) >> 16;
    g_assert_cmphex(sd_job(qts, 7, rca << 16, 5, 0), ==, EV_CMD_END);
    sd_job(qts, 16, BLK, 5, 0);
    return rca;
}

static void check_blocks(QTestState *qts, uint32_t first, int count)
{
    g_autofree uint8_t *got = g_malloc(count * BLK);

    qtest_memread(qts, DRAM + BUF, got, count * BLK);
    for (int i = 0; i < count * BLK; i++) {
        g_assert_cmphex(got[i], ==, (uint8_t)((first + i / BLK) * 7 + i % BLK));
    }
}

static void test_card(void)
{
    QTestState *qts = sd_start(true);
    uint16_t ev;

    g_assert_cmphex(qtest_readw(qts, CDZ_PAD) & 1, ==, 0);
    g_assert_cmphex(qtest_readw(qts, FCIE(SD_STS)) & STS_DAT0, ==, STS_DAT0);

    /* The soft reset reports itself held, then released */
    qtest_writew(qts, FCIE(FCIE_RST), 0);
    g_assert_cmphex(qtest_readw(qts, FCIE(FCIE_RST)), ==, 0x000e);
    qtest_writew(qts, FCIE(FCIE_RST), 1);
    g_assert_cmphex(qtest_readw(qts, FCIE(FCIE_RST)), ==, 0x0001);

    /* CMD_END raises the line once enabled; a W1C lowers it */
    qtest_writew(qts, FCIE(MIE_INT_EN), EV_CMD_END);
    qtest_writew(qts, FCIE(CMD_RSP_SIZE), 5 << 8);
    qtest_writew(qts, FCIE(CFIFO), 0x40);
    qtest_writew(qts, FCIE(SD_CTL), CTL_CMD_EN | CTL_JOB_START);
    g_assert_true(qtest_get_irq(qts, SPI_IRQ(FCIE_LINE)));
    qtest_writew(qts, FCIE(MIE_EVENT), EV_CMD_END);
    g_assert_false(qtest_get_irq(qts, SPI_IRQ(FCIE_LINE)));
    qtest_writew(qts, FCIE(MIE_INT_EN), 0);

    sd_card_up(qts);

    /* A 1 MiB card is standard capacity: arguments are byte addresses */

    /* CMD18 from block 3, two blocks by DMA */
    qtest_writew(qts, FCIE(DMA_ADDR_L), BUF & 0xffff);
    qtest_writew(qts, FCIE(DMA_ADDR_H), BUF >> 16);
    qtest_writew(qts, FCIE(DMA_LEN_L), 2 * BLK);
    qtest_writew(qts, FCIE(DMA_LEN_H), 0);
    qtest_writew(qts, FCIE(JOB_BLK_CNT), 2);
    qtest_writew(qts, FCIE(BLK_SIZE), BLK);
    ev = sd_job(qts, 18, 3 * BLK, 5, CTL_DTRX_EN);
    g_assert_cmphex(ev, ==, EV_CMD_END | EV_DATA_END);
    sd_job(qts, 12, 0, 5, 0);
    check_blocks(qts, 3, 2);

    /* CMD17 of block 9 through a one-entry ADMA table */
    qtest_writel(qts, DRAM + ADMA_TABLE, 1 << 16 | 1);
    qtest_writel(qts, DRAM + ADMA_TABLE + 4, BUF);
    qtest_writel(qts, DRAM + ADMA_TABLE + 8, BLK);
    qtest_writel(qts, DRAM + ADMA_TABLE + 12, 0);
    qtest_writew(qts, FCIE(DMA_ADDR_L), ADMA_TABLE & 0xffff);
    qtest_writew(qts, FCIE(DMA_ADDR_H), ADMA_TABLE >> 16);
    qtest_writew(qts, FCIE(DMA_LEN_L), 0x10);
    qtest_writew(qts, FCIE(JOB_BLK_CNT), 1);
    ev = sd_job(qts, 17, 9 * BLK, 5, CTL_DTRX_EN | CTL_ADMA_EN);
    g_assert_cmphex(ev, ==, EV_CMD_END | EV_DATA_END);
    check_blocks(qts, 9, 1);

    /* CMD24 of block 1 with block 9's bytes, then read back */
    qtest_writew(qts, FCIE(DMA_ADDR_L), BUF & 0xffff);
    qtest_writew(qts, FCIE(DMA_ADDR_H), BUF >> 16);
    qtest_writew(qts, FCIE(DMA_LEN_L), BLK);
    g_assert_cmphex(sd_job(qts, 24, 1 * BLK, 5, 0), ==, EV_CMD_END);
    qtest_writew(qts, FCIE(SD_CTL), CTL_DTRX_EN | CTL_JOB_DIR);
    qtest_writew(qts, FCIE(SD_CTL), CTL_DTRX_EN | CTL_JOB_DIR |
                 CTL_JOB_START);
    g_assert_cmphex(qtest_readw(qts, FCIE(MIE_EVENT)), ==, EV_DATA_END);
    qtest_writew(qts, FCIE(MIE_EVENT), EV_DATA_END);
    qtest_memset(qts, DRAM + BUF, 0, BLK);
    ev = sd_job(qts, 17, 1 * BLK, 5, CTL_DTRX_EN);
    g_assert_cmphex(ev, ==, EV_CMD_END | EV_DATA_END);
    check_blocks(qts, 9, 1);
    qtest_quit(qts);
}

/*
 * CMD25 of two blocks from a two-entry ADMA table, stopped with CMD12.
 * The busy detection is set on its own once the command is done, with no
 * job started.
 */
static void test_write_stop(void)
{
    QTestState *qts = sd_start(true);
    uint8_t data[2 * BLK], got[2 * BLK];
    uint16_t ctl, ev;

    for (int i = 0; i < sizeof(data); i++) {
        data[i] = 0x5a ^ (i * 3);
    }
    sd_card_up(qts);
    qtest_memwrite(qts, DRAM + BUF, data, BLK);
    qtest_memwrite(qts, DRAM + BUF + 0x2000, data + BLK, BLK);
    for (int i = 0; i < 2; i++) {
        qtest_writel(qts, DRAM + ADMA_TABLE + i * 16, 1 << 16 | i);
        qtest_writel(qts, DRAM + ADMA_TABLE + i * 16 + 4, BUF + i * 0x2000);
        qtest_writel(qts, DRAM + ADMA_TABLE + i * 16 + 8, BLK);
        qtest_writel(qts, DRAM + ADMA_TABLE + i * 16 + 12, 0);
    }
    qtest_writew(qts, FCIE(DMA_ADDR_L), ADMA_TABLE & 0xffff);
    qtest_writew(qts, FCIE(DMA_ADDR_H), ADMA_TABLE >> 16);
    qtest_writew(qts, FCIE(DMA_LEN_L), 0x10);
    qtest_writew(qts, FCIE(DMA_LEN_H), 0);
    qtest_writew(qts, FCIE(JOB_BLK_CNT), 1);
    qtest_writew(qts, FCIE(BLK_SIZE), BLK);
    g_assert_cmphex(sd_job(qts, 25, 20 * BLK, 5, CTL_JOB_DIR | CTL_ADMA_EN),
                    ==, EV_CMD_END);
    qtest_writew(qts, FCIE(SD_CTL), CTL_DTRX_EN | CTL_JOB_DIR | CTL_ADMA_EN |
                 CTL_JOB_START);
    g_assert_cmphex(qtest_readw(qts, FCIE(MIE_EVENT)), ==, EV_DATA_END);
    qtest_writew(qts, FCIE(MIE_EVENT), EV_DATA_END);

    g_assert_cmphex(sd_job(qts, 12, 0, 5, 0), ==, EV_CMD_END);
    g_assert_cmphex(qtest_readw(qts, FCIE(MIE_EVENT)), ==, 0);
    qtest_writew(qts, FCIE(MIE_INT_EN), EV_BUSY_END);
    g_assert_false(qtest_get_irq(qts, SPI_IRQ(FCIE_LINE)));
    ctl = qtest_readw(qts, FCIE(SD_CTL));
    qtest_writew(qts, FCIE(SD_CTL), ctl | CTL_BUSY_DET_ON);
    g_assert_cmphex(qtest_readw(qts, FCIE(MIE_EVENT)), ==, EV_BUSY_END);
    g_assert_true(qtest_get_irq(qts, SPI_IRQ(FCIE_LINE)));
    /* A W1C clears it, and turning the detection off leaves it clear */
    qtest_writew(qts, FCIE(MIE_EVENT), EV_BUSY_END);
    qtest_writew(qts, FCIE(SD_CTL), ctl);
    g_assert_cmphex(qtest_readw(qts, FCIE(MIE_EVENT)), ==, 0);
    g_assert_false(qtest_get_irq(qts, SPI_IRQ(FCIE_LINE)));
    qtest_writew(qts, FCIE(MIE_INT_EN), 0);

    qtest_writew(qts, FCIE(DMA_ADDR_L), BUF & 0xffff);
    qtest_writew(qts, FCIE(DMA_ADDR_H), BUF >> 16);
    qtest_writew(qts, FCIE(DMA_LEN_L), 2 * BLK);
    qtest_writew(qts, FCIE(JOB_BLK_CNT), 2);
    ev = sd_job(qts, 18, 20 * BLK, 5, CTL_DTRX_EN);
    g_assert_cmphex(ev, ==, EV_CMD_END | EV_DATA_END);
    sd_job(qts, 12, 0, 5, 0);
    qtest_memread(qts, DRAM + BUF, got, sizeof(got));
    g_assert_cmpmem(got, sizeof(got), data, sizeof(data));
    qtest_quit(qts);
}

static void test_no_card(void)
{
    QTestState *qts = sd_start(false);

    g_assert_cmphex(qtest_readw(qts, CDZ_PAD) & 1, ==, 1);
    g_assert_cmphex(sd_job(qts, 8, 0x1aa, 5, 0), ==,
                    EV_CMD_END | EV_ERR_STS);
    g_assert_cmphex(qtest_readw(qts, FCIE(SD_STS)) & STS_CMD_NORSP, ==,
                    STS_CMD_NORSP);
    qtest_writew(qts, FCIE(SD_STS), STS_CMD_NORSP);
    g_assert_cmphex(qtest_readw(qts, FCIE(SD_STS)) & STS_CMD_NORSP, ==, 0);
    qtest_quit(qts);
}

int main(int argc, char **argv)
{
    g_autofree uint8_t *data = g_malloc(CARD_SIZE);
    int fd, ret;

    /* Block b, byte i: b * 7 + i, low byte */
    for (int i = 0; i < CARD_SIZE; i++) {
        data[i] = (i / BLK) * 7 + i % BLK;
    }
    fd = g_file_open_tmp("sigmastar-i6c-sd-XXXXXX", &card_path, NULL);
    g_assert(fd >= 0);
    g_assert_cmpint(write(fd, data, CARD_SIZE), ==, CARD_SIZE);
    close(fd);

    g_test_init(&argc, &argv, NULL);
    qtest_add_func("sigmastar-i6c/sd/card", test_card);
    qtest_add_func("sigmastar-i6c/sd/write-stop", test_write_stop);
    qtest_add_func("sigmastar-i6c/sd/no-card", test_no_card);
    ret = g_test_run();

    unlink(card_path);
    g_free(card_path);
    return ret;
}
