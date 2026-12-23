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
 *
 * A long job goes on after the write that starts it, up to its DATA_END;
 * a reset, a new job and a migration may come in the middle. One whose card
 * is taken out, one that runs past the card's end, an ADMA table with no
 * last entry in its 128 and a job of over 65535 blocks end with the data
 * timeout.
 */

#include "qemu/osdep.h"
#include "libqtest.h"
#include "sigmastar-i6c-migrate.h"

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
#define EV_CARD_CHANGE      0x40
#define CTL_RSP_EN          0x0002
#define CTL_CMD_EN          0x0004
#define CTL_DTRX_EN         0x0008
#define CTL_JOB_DIR         0x0010
#define CTL_ADMA_EN         0x0020
#define CTL_JOB_START       0x0040
#define CTL_BUSY_DET_ON     0x0100
#define STS_DAT_WR_TOUT     0x0004
#define STS_CMD_NORSP       0x0008
#define STS_DAT_RD_TOUT     0x0020
#define STS_ERRORS          0x003f
#define STS_DAT0            0x0100

#define DRAM                0x20000000
#define BUF                 0x00400000      /* bus addresses */
#define ADMA_TABLE          0x00600000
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

static void sd_dma(QTestState *qts, uint32_t addr, uint32_t len,
                   uint16_t blocks)
{
    qtest_writew(qts, FCIE(DMA_ADDR_L), addr & 0xffff);
    qtest_writew(qts, FCIE(DMA_ADDR_H), addr >> 16);
    qtest_writew(qts, FCIE(DMA_LEN_L), len & 0xffff);
    qtest_writew(qts, FCIE(DMA_LEN_H), len >> 16);
    qtest_writew(qts, FCIE(JOB_BLK_CNT), blocks);
    qtest_writew(qts, FCIE(BLK_SIZE), BLK);
}

static void adma_entry(QTestState *qts, int i, uint32_t addr, uint32_t len,
                       bool last)
{
    qtest_writel(qts, DRAM + ADMA_TABLE + i * 16, last);
    qtest_writel(qts, DRAM + ADMA_TABLE + i * 16 + 4, addr);
    qtest_writel(qts, DRAM + ADMA_TABLE + i * 16 + 8, len);
    qtest_writel(qts, DRAM + ADMA_TABLE + i * 16 + 12, 0);
}

static uint8_t cfifo_byte(QTestState *qts, int i)
{
    return qtest_readw(qts, FCIE(CFIFO + i / 2)) >> ((i & 1) * 8);
}

/* One job, which may go on after this; returns MIE_EVENT, then clears it */
static uint16_t sd_job_start(QTestState *qts, int cmd, uint32_t arg, int rsp,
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
    ev = qtest_readw(qts, FCIE(MIE_EVENT));
    qtest_writew(qts, FCIE(MIE_EVENT), ev);
    return ev;
}

static bool sd_running(QTestState *qts)
{
    return qtest_readw(qts, FCIE(SD_CTL)) & CTL_JOB_START;
}

/* One job, over at once */
static uint16_t sd_job(QTestState *qts, int cmd, uint32_t arg, int rsp,
                       uint16_t ctl)
{
    uint16_t ev = sd_job_start(qts, cmd, arg, rsp, ctl);

    g_assert_false(sd_running(qts));
    return ev;
}

/* The rest of a long job; returns MIE_EVENT, then clears it */
static uint16_t sd_job_wait(QTestState *qts)
{
    uint16_t ev;

    for (int i = 0; sd_running(qts); i++) {
        g_assert_cmphex(qtest_readw(qts, FCIE(MIE_EVENT)), ==, 0);
        g_assert_cmpint(i, <, 100);
        qtest_clock_step(qts, 100 * 1000 * 1000);
    }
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

/* CMD18 of the card's second 512 KiB, the most the vendor's driver asks */
#define LONG_LEN            (512 * 1024)
#define LONG_BLOCKS         (LONG_LEN / BLK)
#define LONG_FIRST          1024

static void long_read_start(QTestState *qts)
{
    qtest_memset(qts, DRAM + BUF, 0xee, LONG_LEN);
    sd_dma(qts, BUF, LONG_LEN, LONG_BLOCKS);
    g_assert_cmphex(sd_job_start(qts, 18, LONG_FIRST * BLK, 5, CTL_DTRX_EN),
                    ==, EV_CMD_END);
    g_assert_true(sd_running(qts));
    /* The start and no more */
    check_blocks(qts, LONG_FIRST, 1);
    g_assert_cmphex(qtest_readb(qts, DRAM + BUF + LONG_LEN / 8), ==, 0xee);
}

static void check_dropped(QTestState *qts)
{
    qtest_clock_step(qts, 1000 * 1000 * 1000);
    g_assert_false(sd_running(qts));
    g_assert_cmphex(qtest_readw(qts, FCIE(MIE_EVENT)), ==, 0);
    g_assert_cmphex(qtest_readb(qts, DRAM + BUF + LONG_LEN - 1), ==, 0xee);
}

static void test_long(void)
{
    QTestState *qts = sd_start(true);
    uint16_t ctl;

    sd_card_up(qts);
    qtest_writew(qts, FCIE(MIE_INT_EN), EV_DATA_END);
    long_read_start(qts);
    g_assert_false(qtest_get_irq(qts, SPI_IRQ(FCIE_LINE)));
    /* The job has its address and length; JOB_START set again is no new one */
    sd_dma(qts, 0x00800000, BLK, 1);
    ctl = qtest_readw(qts, FCIE(SD_CTL));
    qtest_writew(qts, FCIE(SD_CTL), ctl);
    qtest_clock_step(qts, 1000 * 1000 * 1000);
    g_assert_true(qtest_get_irq(qts, SPI_IRQ(FCIE_LINE)));
    g_assert_cmphex(sd_job_wait(qts), ==, EV_DATA_END);
    g_assert_false(qtest_get_irq(qts, SPI_IRQ(FCIE_LINE)));
    check_blocks(qts, LONG_FIRST, LONG_BLOCKS);
    sd_job(qts, 12, 0, 5, 0);
    qtest_writew(qts, FCIE(MIE_INT_EN), 0);

    /* JOB_START cleared: the job is given up, and the next one runs */
    long_read_start(qts);
    qtest_writew(qts, FCIE(SD_CTL), 0);
    check_dropped(qts);
    sd_job(qts, 12, 0, 5, 0);
    sd_dma(qts, BUF, BLK, 1);
    g_assert_cmphex(sd_job(qts, 17, 7 * BLK, 5, CTL_DTRX_EN), ==,
                    EV_CMD_END | EV_DATA_END);
    check_blocks(qts, 7, 1);

    /* A new job on the heels of one that runs */
    long_read_start(qts);
    g_assert_cmphex(sd_job(qts, 12, 0, 5, 0), ==, EV_CMD_END);
    check_dropped(qts);

    /* The host's own reset, then the machine's */
    long_read_start(qts);
    qtest_writew(qts, FCIE(FCIE_RST), 0);
    qtest_writew(qts, FCIE(FCIE_RST), 1);
    check_dropped(qts);
    sd_job(qts, 12, 0, 5, 0);
    long_read_start(qts);
    qtest_system_reset(qts);
    check_dropped(qts);
    qtest_quit(qts);
}

/* A job written over one that runs is not started, and that is logged */
static void test_job_over(void)
{
    g_autofree char *log = g_strconcat(card_path, ".log", NULL);
    g_autofree char *text = NULL;
    QTestState *qts = qtest_initf("-machine ssc377d "
                                  "-drive if=sd,format=raw,file=%s "
                                  "-d guest_errors -D %s", card_path, log);
    const char *msg;
    uint16_t ctl;

    sd_card_up(qts);
    long_read_start(qts);
    ctl = qtest_readw(qts, FCIE(SD_CTL));
    qtest_writew(qts, FCIE(SD_CTL), ctl | CTL_BUSY_DET_ON);
    qtest_writeb(qts, FCIE(SD_CTL) + 1, 0);
    g_assert_true(!g_file_get_contents(log, &text, NULL, NULL) ||
                  !strstr(text, "while a job runs"));
    g_free(text);
    qtest_writew(qts, FCIE(CFIFO), 0x4d);       /* CMD13 */
    qtest_writew(qts, FCIE(SD_CTL), CTL_CMD_EN | CTL_RSP_EN | CTL_JOB_START);
    g_assert_cmphex(sd_job_wait(qts), ==, EV_DATA_END);
    check_blocks(qts, LONG_FIRST, LONG_BLOCKS);
    qtest_quit(qts);
    g_assert_true(g_file_get_contents(log, &text, NULL, NULL));
    msg = strstr(text, "SD_CTL 0x0046 while a job runs");
    g_assert_nonnull(msg);
    g_assert_null(strstr(msg + 1, "SD_CTL"));
    unlink(log);
}

static void test_migrate(void)
{
    g_autofree char *args = g_strdup_printf(
        "-machine ssc377d -drive if=sd,format=raw,file=%s", card_path);
    QTestState *qts = sd_start(true);

    sd_card_up(qts);
    long_read_start(qts);
    qts = i6c_migrate(qts, args);
    g_assert_true(sd_running(qts));
    g_assert_cmphex(sd_job_wait(qts), ==, EV_DATA_END);
    check_blocks(qts, LONG_FIRST, LONG_BLOCKS);
    qtest_quit(qts);
}

/* The error a job ended with, cleared */
static uint16_t sd_error(QTestState *qts)
{
    uint16_t sts = qtest_readw(qts, FCIE(SD_STS)) & STS_ERRORS;

    qtest_writew(qts, FCIE(SD_STS), sts);
    return sts;
}

static void test_card_end(void)
{
    const uint32_t first = CARD_SIZE / BLK - 8;
    QTestState *qts = sd_start(true);
    uint8_t got[BLK];

    sd_card_up(qts);
    /* The card's last eight blocks, in one job */
    sd_dma(qts, BUF, 8 * BLK, 8);
    g_assert_cmphex(sd_job(qts, 18, first * BLK, 5, CTL_DTRX_EN), ==,
                    EV_CMD_END | EV_DATA_END);
    check_blocks(qts, first, 8);
    sd_job(qts, 12, 0, 5, 0);

    /* Eight more than it has: they come, then the read times out */
    qtest_memset(qts, DRAM + BUF, 0xee, 16 * BLK);
    sd_dma(qts, BUF, 16 * BLK, 16);
    g_assert_cmphex(sd_job(qts, 18, first * BLK, 5, CTL_DTRX_EN), ==,
                    EV_CMD_END | EV_DATA_END | EV_ERR_STS);
    g_assert_cmphex(sd_error(qts), ==, STS_DAT_RD_TOUT);
    check_blocks(qts, first, 8);
    qtest_memread(qts, DRAM + BUF + 8 * BLK, got, BLK);
    for (int i = 0; i < BLK; i++) {
        g_assert_cmphex(got[i], ==, 0xee);
    }
    sd_job(qts, 12, 0, 5, 0);

    /* The same to the card, as the driver does it, in two jobs */
    sd_dma(qts, BUF, 16 * BLK, 16);
    g_assert_cmphex(sd_job(qts, 25, first * BLK, 5, CTL_JOB_DIR), ==,
                    EV_CMD_END);
    qtest_writew(qts, FCIE(SD_CTL), CTL_DTRX_EN | CTL_JOB_DIR |
                 CTL_JOB_START);
    g_assert_cmphex(sd_job_wait(qts), ==, EV_DATA_END | EV_ERR_STS);
    g_assert_cmphex(sd_error(qts), ==, STS_DAT_WR_TOUT);
    sd_job(qts, 12, 0, 5, 0);

    /* The card is fit for use after it */
    sd_dma(qts, BUF, BLK, 1);
    g_assert_cmphex(sd_job(qts, 17, 3 * BLK, 5, CTL_DTRX_EN), ==,
                    EV_CMD_END | EV_DATA_END);
    check_blocks(qts, 3, 1);
    qtest_quit(qts);
}

/* The card is taken out while a long job runs */
static void test_eject(void)
{
    for (int write = 0; write < 2; write++) {
        QTestState *qts = sd_start(true);

        sd_card_up(qts);
        if (write) {
            /* The bytes the card has there already */
            g_autofree uint8_t *data = g_malloc(LONG_LEN);

            for (int i = 0; i < LONG_LEN; i++) {
                data[i] = (LONG_FIRST + i / BLK) * 7 + i % BLK;
            }
            qtest_memwrite(qts, DRAM + BUF, data, LONG_LEN);
            sd_dma(qts, BUF, LONG_LEN, LONG_BLOCKS);
            g_assert_cmphex(sd_job_start(qts, 25, LONG_FIRST * BLK, 5,
                                         CTL_DTRX_EN | CTL_JOB_DIR), ==,
                            EV_CMD_END);
            g_assert_true(sd_running(qts));
        } else {
            long_read_start(qts);
        }
        qtest_qmp_assert_success(qts, "{ 'execute': 'eject', 'arguments': "
                                 "{ 'device': 'sd0', 'force': true } }");
        g_assert_cmphex(qtest_readw(qts, CDZ_PAD) & 1, ==, 1);
        qtest_writew(qts, FCIE(MIE_EVENT), EV_CARD_CHANGE);
        g_assert_cmphex(sd_job_wait(qts), ==, EV_DATA_END | EV_ERR_STS);
        g_assert_cmphex(sd_error(qts), ==, write ? STS_DAT_WR_TOUT :
                                                   STS_DAT_RD_TOUT);
        if (!write) {
            /* Nothing that the card did not send */
            g_assert_cmphex(qtest_readb(qts, DRAM + BUF + LONG_LEN - 1), ==,
                            0xee);
        }
        g_assert_cmphex(sd_job(qts, 12, 0, 5, 0), ==,
                        EV_CMD_END | EV_ERR_STS);
        g_assert_cmphex(sd_error(qts), ==, STS_CMD_NORSP);
        qtest_quit(qts);
    }
}

/* A card of over 2 GiB is addressed in blocks: its end is where it was */
static void test_card_end_large(void)
{
    const uint32_t first = (4ULL * 1024 * 1024 * 1024) / BLK - 8;
    QTestState *qts = qtest_init("-machine ssc377d -drive if=sd,"
                                 "driver=null-co,read-zeroes=on,size=4G");

    sd_card_up(qts);
    qtest_memset(qts, DRAM + BUF, 0xee, 16 * BLK);
    sd_dma(qts, BUF, 16 * BLK, 16);
    g_assert_cmphex(sd_job(qts, 18, first, 5, CTL_DTRX_EN), ==,
                    EV_CMD_END | EV_DATA_END | EV_ERR_STS);
    g_assert_cmphex(sd_error(qts), ==, STS_DAT_RD_TOUT);
    g_assert_cmphex(qtest_readb(qts, DRAM + BUF + 8 * BLK - 1), ==, 0);
    g_assert_cmphex(qtest_readb(qts, DRAM + BUF + 8 * BLK), ==, 0xee);
    sd_job(qts, 12, 0, 5, 0);
    qtest_quit(qts);
}

/*
 * SEND_STATUS between a command and its data leaves the card's end where
 * the command put it. With APP_CMD before it, the same number is
 * SD_STATUS, whose 64 bytes no end cuts.
 */
static void test_status(void)
{
    const uint32_t first = CARD_SIZE / BLK - 8;
    QTestState *qts = sd_start(true);
    uint16_t rca = sd_card_up(qts);

    sd_dma(qts, BUF, 16 * BLK, 16);
    g_assert_cmphex(sd_job(qts, 25, first * BLK, 5, CTL_JOB_DIR), ==,
                    EV_CMD_END);
    g_assert_cmphex(sd_job(qts, 13, rca << 16, 5, 0), ==, EV_CMD_END);
    qtest_writew(qts, FCIE(SD_CTL), CTL_DTRX_EN | CTL_JOB_DIR |
                 CTL_JOB_START);
    g_assert_cmphex(sd_job_wait(qts), ==, EV_DATA_END | EV_ERR_STS);
    g_assert_cmphex(sd_error(qts), ==, STS_DAT_WR_TOUT);
    sd_job(qts, 12, 0, 5, 0);

    sd_dma(qts, BUF, 64, 1);
    sd_job(qts, 55, rca << 16, 5, 0);
    g_assert_cmphex(sd_job(qts, 13, 0, 5, CTL_DTRX_EN), ==,
                    EV_CMD_END | EV_DATA_END);
    qtest_quit(qts);
}

/*
 * A command that a card sending blocks does not expect, or SEND_STATUS,
 * before their data: whatever the data is then, QEMU goes on
 */
static void test_read_upset(void)
{
    static const uint8_t cmds[] = { 13, 17, 9, 55 };
    QTestState *qts = sd_start(true);
    uint16_t rca = sd_card_up(qts);

    for (int i = 0; i < ARRAY_SIZE(cmds); i++) {
        sd_dma(qts, BUF, 100, 1);
        g_assert_cmphex(sd_job(qts, 18, 0, 5, CTL_DTRX_EN), ==,
                        EV_CMD_END | EV_DATA_END);
        sd_job(qts, cmds[i], cmds[i] == 17 ? 0 : rca << 16, 5, 0);
        sd_dma(qts, BUF, 4 * BLK, 4);
        qtest_writew(qts, FCIE(SD_CTL), CTL_DTRX_EN | CTL_JOB_START);
        g_assert_cmphex(sd_job_wait(qts) & EV_DATA_END, ==, EV_DATA_END);
        sd_error(qts);
        sd_job(qts, 12, 0, 5, 0);
        sd_error(qts);

        sd_job(qts, 18, 0, 5, 0);
        sd_job(qts, cmds[i], cmds[i] == 17 ? 0 : rca << 16, 5, 0);
        qtest_writew(qts, FCIE(SD_CTL), CTL_DTRX_EN | CTL_JOB_START);
        g_assert_cmphex(sd_job_wait(qts) & EV_DATA_END, ==, EV_DATA_END);
        sd_error(qts);
        sd_job(qts, 12, 0, 5, 0);
        sd_error(qts);
    }
    /* The card is fit for use after it */
    sd_dma(qts, BUF, BLK, 1);
    g_assert_cmphex(sd_job(qts, 17, 3 * BLK, 5, CTL_DTRX_EN), ==,
                    EV_CMD_END | EV_DATA_END);
    check_blocks(qts, 3, 1);
    qtest_quit(qts);
}

/* A saved job that no job can be is refused */
static void test_bad_state(void)
{
    static const char name[] = "\x0asstar-fcie";
    /* The name, the instance and version, the registers, the card's end */
    const size_t at = strlen(name) + 8 + 3 * 0x80 * 2 + 8;
    static const struct {
        int off, len;
        uint8_t bad[8];
    } f[] = {
        { 0, 8, { 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff } },
                                        /* the timer: not set */
        { 8, 1, { 0 } },                /* running: not, with it set */
        { 16, 4, { 0, 0, 0, 0x81 } },   /* the table's 129th entry */
        { 28, 4, { 0x01, 0xff, 0xfe, 0x01 } },  /* the bytes it may move */
    };
    g_autofree char *args = g_strdup_printf(
        "-machine ssc377d -drive if=sd,format=raw,file=%s", card_path);
    g_autofree char *path = NULL, *good = NULL;
    QTestState *qts = sd_start(true);
    gsize len;

    sd_card_up(qts);
    long_read_start(qts);
    path = i6c_save(qts);
    g_assert_true(g_file_get_contents(path, &good, &len, NULL));
    for (int i = 0; i < ARRAY_SIZE(f); i++) {
        i6c_patch(path, name, strlen(name), at + f[i].off, f[i].bad, f[i].len);
        i6c_load_fails(path, args);
        g_assert_true(g_file_set_contents(path, good, len, NULL));
    }
    /* As it was saved, it loads */
    qts = i6c_load(path, args, 0);
    g_assert_true(sd_running(qts));
    qtest_quit(qts);
}

/* DMA_LEN 0 takes the length from the blocks; a table ends at its last */
static void test_lengths(void)
{
    QTestState *qts = sd_start(true);

    sd_card_up(qts);
    qtest_memset(qts, DRAM + BUF, 0xee, 4 * BLK);
    sd_dma(qts, BUF, 0, 3);
    g_assert_cmphex(sd_job(qts, 18, 5 * BLK, 5, CTL_DTRX_EN), ==,
                    EV_CMD_END | EV_DATA_END);
    check_blocks(qts, 5, 3);
    g_assert_cmphex(qtest_readb(qts, DRAM + BUF + 3 * BLK), ==, 0xee);
    sd_job(qts, 12, 0, 5, 0);

    qtest_memset(qts, DRAM + BUF, 0xee, 4 * BLK);
    adma_entry(qts, 0, BUF, BLK, false);
    adma_entry(qts, 1, BUF + BLK, BLK, true);
    adma_entry(qts, 2, BUF + 2 * BLK, BLK, true);
    sd_dma(qts, ADMA_TABLE, 0x10, 1);
    g_assert_cmphex(sd_job(qts, 18, 5 * BLK, 5, CTL_DTRX_EN | CTL_ADMA_EN),
                    ==, EV_CMD_END | EV_DATA_END);
    check_blocks(qts, 5, 2);
    g_assert_cmphex(qtest_readb(qts, DRAM + BUF + 2 * BLK), ==, 0xee);
    sd_job(qts, 12, 0, 5, 0);

    /* No last entry: the table's 128 are done, then the data times out */
    qtest_memset(qts, DRAM + BUF, 0xee, 130 * BLK);
    for (int i = 0; i < 129; i++) {
        adma_entry(qts, i, BUF + i * BLK, BLK, false);
    }
    g_assert_cmphex(sd_job_start(qts, 18, 100 * BLK, 5,
                                 CTL_DTRX_EN | CTL_ADMA_EN), ==, EV_CMD_END);
    g_assert_cmphex(sd_job_wait(qts), ==, EV_DATA_END | EV_ERR_STS);
    g_assert_cmphex(sd_error(qts), ==, STS_DAT_RD_TOUT);
    check_blocks(qts, 100, 128);
    g_assert_cmphex(qtest_readb(qts, DRAM + BUF + 128 * BLK), ==, 0xee);
    sd_job(qts, 12, 0, 5, 0);

    /* 128 entries with nothing in them end the same way, at once */
    for (int i = 0; i < 128; i++) {
        adma_entry(qts, i, BUF, 0, false);
    }
    g_assert_cmphex(sd_job(qts, 18, 0, 5, CTL_DTRX_EN | CTL_ADMA_EN), ==,
                    EV_CMD_END | EV_DATA_END | EV_ERR_STS);
    g_assert_cmphex(sd_error(qts), ==, STS_DAT_RD_TOUT);
    qtest_quit(qts);
}

/* 65535 blocks are the most a job moves, whatever its length says */
static void test_job_max(void)
{
    g_autofree char *path = NULL;
    int fd = g_file_open_tmp("sigmastar-i6c-sd-XXXXXX", &path, NULL);
    QTestState *qts;

    g_assert(fd >= 0);
    g_assert_cmpint(ftruncate(fd, 64 * 1024 * 1024), ==, 0);
    close(fd);
    qts = qtest_initf("-machine ssc377d -drive if=sd,format=raw,file=%s",
                      path);
    sd_card_up(qts);
    qtest_memset(qts, DRAM + BUF, 0xee, 0xffff * BLK + 1);
    sd_dma(qts, BUF, 48 * 1024 * 1024, 1);
    g_assert_cmphex(sd_job_start(qts, 18, 0, 5, CTL_DTRX_EN), ==,
                    EV_CMD_END);
    g_assert_cmphex(sd_job_wait(qts), ==, EV_DATA_END | EV_ERR_STS);
    g_assert_cmphex(sd_error(qts), ==, STS_DAT_RD_TOUT);
    g_assert_cmphex(qtest_readb(qts, DRAM + BUF + 0xffff * BLK - 1), ==, 0);
    g_assert_cmphex(qtest_readb(qts, DRAM + BUF + 0xffff * BLK), ==, 0xee);
    qtest_quit(qts);
    unlink(path);
}

/* The busy detection of a job with data and no command */
static void test_busy_data(void)
{
    QTestState *qts = sd_start(true);

    sd_card_up(qts);
    sd_dma(qts, BUF, BLK, 1);
    g_assert_cmphex(sd_job(qts, 24, 30 * BLK, 5, CTL_JOB_DIR), ==,
                    EV_CMD_END);
    qtest_writew(qts, FCIE(SD_CTL), CTL_DTRX_EN | CTL_JOB_DIR |
                 CTL_BUSY_DET_ON | CTL_JOB_START);
    g_assert_cmphex(sd_job_wait(qts), ==, EV_DATA_END | EV_BUSY_END);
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
    qtest_add_func("sigmastar-i6c/sd/long", test_long);
    qtest_add_func("sigmastar-i6c/sd/job-over", test_job_over);
    qtest_add_func("sigmastar-i6c/sd/migrate", test_migrate);
    qtest_add_func("sigmastar-i6c/sd/eject", test_eject);
    qtest_add_func("sigmastar-i6c/sd/card-end", test_card_end);
    qtest_add_func("sigmastar-i6c/sd/card-end-large", test_card_end_large);
    qtest_add_func("sigmastar-i6c/sd/status", test_status);
    qtest_add_func("sigmastar-i6c/sd/read-upset", test_read_upset);
    qtest_add_func("sigmastar-i6c/sd/bad-state", test_bad_state);
    qtest_add_func("sigmastar-i6c/sd/lengths", test_lengths);
    qtest_add_func("sigmastar-i6c/sd/job-max", test_job_max);
    qtest_add_func("sigmastar-i6c/sd/busy-data", test_busy_data);
    qtest_add_func("sigmastar-i6c/sd/no-card", test_no_card);
    ret = g_test_run();

    unlink(card_path);
    g_free(card_path);
    return ret;
}
