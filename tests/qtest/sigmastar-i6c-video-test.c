/*
 * QTest testcase for the SigmaStar Infinity6C's video input path
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

/*
 * A GC4653 on MIIC1 sets the frame clock (30 frames a second before the
 * guest writes its frame length). The VIF (bank 0x1308, line 57), the
 * ISP (bank 0x1302, line 25) and the scaler (banks 0x1210-0x1211, line
 * 20) are set up as the MI layer leaves them: VIF channel 0 enabled,
 * en_isp and isp2sc_en set, the frame start and frame done sources
 * unmasked. Each frame then raises the frame start in all three, then
 * the frame's end (VIF source 1, ISP output done, scaler frame done),
 * counts in the ISP's frame counters, and completes a CMDQ wait on
 * SC_LV_TRIG0. A disabled VIF channel or ISP stops the frames there.
 *
 * At a frame's end the scaler writes the sensor's picture, NV12, into
 * each enabled output port's luma and chroma blocks (bank 0x1253 + port,
 * each block's enable in its reg 0x00) with the block's pitch, the ring
 * port and a frame port alike (a ring shallower than the frame gets the
 * frame's lines round it; a port is the ring by bit 15 of block 0's reg
 * 0x00 or of its reg 0x19), and the ISP its AE statistics (bank
 * 0x131B) of the same picture: 32 x 32 records of R, G, B and their luma.
 * With the MIU MMU off, MIU addresses are the DRAM's offsets.
 */

#include "qemu/osdep.h"
#include "libqtest.h"
#include "sigmastar-i6c-migrate.h"

#define RIU                 0x1F000000
#define REG(bank, r)        (RIU + (bank) * 0x200 + (r) * 4)
#define FIELD(bank, r)      ((bank) * 0x80 + (r))
#define INTC_IRQ_MASK(k)    REG(0x1009, 0x54 + (k) / 16)
#define SPI_IRQ(k)          (32 + (k))

#define VIF_LINE            57
#define ISP_LINE            25
#define SCL_LINE            20

#define VIF(r)              REG(0x1308, (r))
#define VIF_CTRL            0x00
#define VIF_MASK            0x60
#define VIF_CLR             0x6a
#define VIF_FINAL           0x70
#define VIF_RAW             0x75

#define ISP(r)              REG(0x1302, (r))
#define ISP_EN              0x00
#define ISP_2SC             0x03
#define ISP_INMASK          0x0e
#define ISP_FRM_CNT         0x26
#define ISP_MASK(n)         (0x28 + 4 * ((n) - 1))
#define ISP_CLR(n)          (0x2a + 4 * ((n) - 1))
#define ISP_FINAL(n)        (0x2b + 4 * ((n) - 1))
#define ISP_RAW(n)          (0x48 + (n) - 1)
#define G1_BUSY             0x0200
#define G1_IDLE             0x0400
#define G1_VSYNC            0x1000
#define G2_OUTPUT_DONE      0x4000

#define SCL_TOP(r)          REG(0x1210, (r))
#define SCL_IRQ(r)          REG(0x1211, (r))
#define SCL_TRIG_MASK       0x20
#define SCL_TRIG_STATUS     0x21
#define SCL_LOCK            0x10
#define SCL_CLEAR           0x40
#define SCL_MASK            0x43
#define SCL_STATUS          0x49

#define CMDQ(r)             REG(0x1120, (r))
#define DRAM                0x20000000
#define RING_MIU            0x00100000
#define JOB                 0x121E
#define FENCE               0x58

#define PORT(p, r)          REG(0x1253 + (p), (r))
#define PORT_EN             0x11
#define OUT_Y               0x00400000
#define OUT_C               0x00410000
#define OUT_W               64
#define OUT_H               32
#define OUT_PITCH           128

#define STA(r)              REG(0x131B, (r))
#define AE_MIU              0x00500000

#define MS                  1000000LL
#define FRAME               33333333LL      /* 30 frames a second */

#define VIDEO_ARGS          "-machine ssc377d " \
                            "-device image-sensor,model=gc4653,bus=i2c1"

static QTestState *video_start_opts(const char *sensor_opts)
{
    QTestState *qts = qtest_initf(VIDEO_ARGS "%s", sensor_opts);

    qtest_irq_intercept_in(qts, "/machine/gic");
    qtest_writew(qts, INTC_IRQ_MASK(SCL_LINE),
                 0xffff & ~(1 << (SCL_LINE % 16) | 1 << (ISP_LINE % 16)));
    qtest_writew(qts, INTC_IRQ_MASK(VIF_LINE),
                 0xffff & ~(1 << (VIF_LINE % 16)));

    qtest_writew(qts, VIF(VIF_CTRL), 0x8000);
    qtest_writew(qts, VIF(VIF_MASK), 0xfffc);
    qtest_writew(qts, ISP(ISP_EN), 1);
    qtest_writew(qts, ISP(ISP_2SC), 1);
    qtest_writew(qts, ISP(ISP_MASK(1)), 0xffff & ~G1_VSYNC);
    qtest_writew(qts, ISP(ISP_MASK(2)), 0xffff & ~G2_OUTPUT_DONE);
    qtest_writew(qts, SCL_IRQ(SCL_MASK), 0xfffa);
    qtest_writew(qts, SCL_TOP(SCL_TRIG_MASK), 0x00fb);
    return qts;
}

static QTestState *video_start(void)
{
    return video_start_opts("");
}

static void clear_all(QTestState *qts)
{
    qtest_writew(qts, VIF(VIF_CLR), 0x000f);
    qtest_writew(qts, ISP(ISP_CLR(1)), 0xffff);
    qtest_writew(qts, ISP(ISP_CLR(2)), 0xffff);
    qtest_writew(qts, SCL_IRQ(SCL_CLEAR), 0xffff);
    qtest_writew(qts, SCL_TOP(SCL_TRIG_STATUS), 0xff00);
}

static void test_frame(void)
{
    QTestState *qts = video_start();

    /* The frame clock looks for the sensor 100 ms after reset */
    qtest_clock_step(qts, 101 * MS);
    g_assert_cmphex(qtest_readw(qts, VIF(VIF_RAW)), ==, 0x0001);
    g_assert_cmphex(qtest_readw(qts, VIF(VIF_FINAL)), ==, 0x0001);
    g_assert_true(qtest_get_irq(qts, SPI_IRQ(VIF_LINE)));
    g_assert_cmphex(qtest_readw(qts, ISP(ISP_FINAL(1))), ==,
                    G1_VSYNC | G1_BUSY);
    g_assert_cmphex(qtest_readw(qts, ISP(ISP_RAW(1))) & (G1_BUSY | G1_IDLE),
                    ==, G1_BUSY);
    g_assert_true(qtest_get_irq(qts, SPI_IRQ(ISP_LINE)));
    g_assert_cmphex(qtest_readw(qts, SCL_IRQ(SCL_STATUS)), ==, 0x0001);
    g_assert_cmphex(qtest_readw(qts, SCL_TOP(SCL_TRIG_STATUS)) & 0xff, ==,
                    0x01);
    g_assert_true(qtest_get_irq(qts, SPI_IRQ(SCL_LINE)));
    g_assert_cmphex(qtest_readw(qts, ISP(ISP_FRM_CNT)), ==, 0x0001);

    clear_all(qts);
    g_assert_false(qtest_get_irq(qts, SPI_IRQ(VIF_LINE)));
    g_assert_false(qtest_get_irq(qts, SPI_IRQ(ISP_LINE)));
    g_assert_false(qtest_get_irq(qts, SPI_IRQ(SCL_LINE)));

    /* The frame's end, four fifths of a frame in */
    qtest_clock_step(qts, 30 * MS);
    g_assert_cmphex(qtest_readw(qts, VIF(VIF_RAW)), ==, 0x0002);
    g_assert_true(qtest_get_irq(qts, SPI_IRQ(VIF_LINE)));
    g_assert_cmphex(qtest_readw(qts, ISP(ISP_FINAL(2))), ==, G2_OUTPUT_DONE);
    g_assert_cmphex(qtest_readw(qts, ISP(ISP_RAW(1))) & (G1_BUSY | G1_IDLE),
                    ==, G1_IDLE);
    g_assert_true(qtest_get_irq(qts, SPI_IRQ(ISP_LINE)));
    g_assert_cmphex(qtest_readw(qts, ISP(ISP_FRM_CNT)), ==, 0x0101);
    g_assert_cmphex(qtest_readw(qts, SCL_IRQ(SCL_STATUS)), ==, 0x0004);
    g_assert_cmphex(qtest_readw(qts, SCL_TOP(SCL_TRIG_STATUS)) & 0xff, ==,
                    0x04);
    g_assert_true(qtest_get_irq(qts, SPI_IRQ(SCL_LINE)));

    /* The scaler's top status clears by the bits named in 15:8 */
    qtest_writew(qts, SCL_TOP(SCL_TRIG_STATUS), 0x0400);
    g_assert_cmphex(qtest_readw(qts, SCL_TOP(SCL_TRIG_STATUS)), ==, 0);
    qtest_quit(qts);
}

static void test_rate(void)
{
    QTestState *qts = video_start();
    uint16_t cnt;

    qtest_clock_step(qts, 101 * MS);
    qtest_writew(qts, ISP(ISP_FRM_CNT), 0x8000);
    g_assert_cmphex(qtest_readw(qts, ISP(ISP_FRM_CNT)), ==, 0);
    qtest_clock_step(qts, 30 * FRAME);
    cnt = qtest_readw(qts, ISP(ISP_FRM_CNT));
    g_assert_cmpuint(cnt & 0x7f, ==, 30);
    g_assert_cmpuint(cnt >> 8, ==, 30);
    qtest_quit(qts);
}

static void test_gates(void)
{
    QTestState *qts = video_start();

    /* The input mask's status follows its bit */
    qtest_writew(qts, ISP(ISP_INMASK), 1);
    g_assert_cmphex(qtest_readw(qts, ISP(ISP_INMASK)), ==, 0x0101);
    qtest_writew(qts, ISP(ISP_INMASK), 0);
    g_assert_cmphex(qtest_readw(qts, ISP(ISP_INMASK)), ==, 0);

    /* No ISP: the VIF counts frames, the rest sees none */
    qtest_writew(qts, ISP(ISP_EN), 0);
    qtest_clock_step(qts, 101 * MS + 2 * FRAME);
    g_assert_cmphex(qtest_readw(qts, VIF(VIF_RAW)), ==, 0x0003);
    g_assert_cmphex(qtest_readw(qts, ISP(ISP_FRM_CNT)), ==, 0);
    g_assert_cmphex(qtest_readw(qts, ISP(ISP_FINAL(1))), ==, 0);
    g_assert_cmphex(qtest_readw(qts, SCL_IRQ(SCL_STATUS)), ==, 0);

    /* No VIF channel: nothing at all */
    qtest_writew(qts, ISP(ISP_EN), 1);
    qtest_writew(qts, VIF(VIF_CTRL), 0);
    clear_all(qts);
    qtest_clock_step(qts, 3 * FRAME);
    g_assert_cmphex(qtest_readw(qts, VIF(VIF_RAW)), ==, 0);
    g_assert_cmphex(qtest_readw(qts, ISP(ISP_FRM_CNT)), ==, 0);
    g_assert_false(qtest_get_irq(qts, SPI_IRQ(VIF_LINE)));
    qtest_quit(qts);
}

/* A sensor mask's status, bit 15, follows its bit 0 in every bank */
static void test_sensor_mask(void)
{
    QTestState *qts = qtest_init("-machine ssc377d");

    for (int b = 0x1308; b <= 0x130a; b++) {
        for (int r = 0x08; r <= 0x09; r++) {
            g_assert_cmphex(qtest_readw(qts, REG(b, r)), ==, 0);
            qtest_writew(qts, REG(b, r), 0x0001);
            g_assert_cmphex(qtest_readw(qts, REG(b, r)), ==, 0x8001);
            qtest_writew(qts, REG(b, r), 0x8002);
            g_assert_cmphex(qtest_readw(qts, REG(b, r)), ==, 0x0002);
        }
        for (int r = 0x0a; r <= 0x0b; r++) {
            qtest_writew(qts, REG(b, r), 0x0001);
            g_assert_cmphex(qtest_readw(qts, REG(b, r)), ==, 0x0001);
        }
    }
    qtest_quit(qts);
}

/* The encoders' ring locks reset to 0 */
static void test_ring_locks(void)
{
    QTestState *qts = qtest_init("-machine ssc377d");

    g_assert_cmphex(qtest_readw(qts, SCL_IRQ(SCL_LOCK)), ==, 0);
    qtest_writew(qts, SCL_IRQ(SCL_LOCK), 0x00ff);
    g_assert_cmphex(qtest_readw(qts, SCL_IRQ(SCL_LOCK)), ==, 0x00ff);
    qtest_system_reset(qts);
    g_assert_cmphex(qtest_readw(qts, SCL_IRQ(SCL_LOCK)), ==, 0);
    qtest_quit(qts);
}

static void test_cmdq_trigger(void)
{
    QTestState *qts = video_start();
    uint32_t end = RING_MIU + 0x1000 - 16;

    /* A job as the MI layer gives it: wait for SC_LV_TRIG0, then a fence */
    qtest_writel(qts, DRAM + RING_MIU, 0x0000ff7f);
    qtest_writel(qts, DRAM + RING_MIU + 4, 0x20000000);
    qtest_writel(qts, DRAM + RING_MIU + 8, 0x00420000);
    qtest_writel(qts, DRAM + RING_MIU + 12, 0x10000000 | FIELD(JOB, FENCE));
    qtest_writew(qts, CMDQ(0x04), RING_MIU >> 4 & 0xffff);
    qtest_writew(qts, CMDQ(0x05), RING_MIU >> 20);
    qtest_writew(qts, CMDQ(0x06), end >> 4 & 0xffff);
    qtest_writew(qts, CMDQ(0x07), end >> 20);
    qtest_writew(qts, CMDQ(0x02), 0x0004);
    /* The longest timeout, about 2.5 s: the reset value's is 10 ms */
    qtest_writew(qts, CMDQ(0x28), 0xffff);
    qtest_writew(qts, CMDQ(0x29), 0xff0f);
    qtest_writew(qts, CMDQ(0x31), 0);
    qtest_writew(qts, CMDQ(0x31), 1);
    qtest_writew(qts, CMDQ(0x08), (RING_MIU + 16) >> 4 & 0xffff);
    qtest_writew(qts, CMDQ(0x09), (RING_MIU + 16) >> 20);
    qtest_writew(qts, CMDQ(0x03), 0x0002);

    qtest_clock_step(qts, 101 * MS);
    g_assert_cmphex(qtest_readw(qts, REG(JOB, FENCE)), ==, 0);

    /* Masked in the scaler's top bank, frame done does not reach CMDQ */
    qtest_writew(qts, SCL_TOP(SCL_TRIG_MASK), 0x00ff);
    qtest_clock_step(qts, FRAME);
    g_assert_cmphex(qtest_readw(qts, REG(JOB, FENCE)), ==, 0);

    qtest_writew(qts, SCL_TOP(SCL_TRIG_MASK), 0x00fb);
    qtest_clock_step(qts, FRAME);
    g_assert_cmphex(qtest_readw(qts, REG(JOB, FENCE)), ==, 0x0042);
    qtest_quit(qts);
}

static void port_block(QTestState *qts, int k, uint32_t addr, int lines)
{
    int r = k * 0x20;

    qtest_writew(qts, PORT(0, r + 0x02), OUT_PITCH / 16);
    qtest_writew(qts, PORT(0, r + 0x03), lines);
    qtest_writew(qts, PORT(0, r + 0x05), OUT_W);
    qtest_writew(qts, PORT(0, r + 0x06), addr >> 4 & 0xffff);
    qtest_writew(qts, PORT(0, r + 0x07), addr >> 20);
}

static void test_output(void)
{
    QTestState *qts = video_start();
    uint8_t row[OUT_PITCH];
    bool any = false;

    port_block(qts, 0, OUT_Y, OUT_H);
    port_block(qts, 1, OUT_C, OUT_H / 2);
    qtest_memset(qts, DRAM + OUT_Y, 0xaa, OUT_PITCH * OUT_H);
    qtest_memset(qts, DRAM + OUT_C, 0xaa, OUT_PITCH * OUT_H);

    /* Not enabled: nothing written */
    qtest_clock_step(qts, 101 * MS + FRAME);
    qtest_memread(qts, DRAM + OUT_Y, row, OUT_PITCH);
    g_assert_cmpuint(row[0], ==, 0xaa);

    /* Enabled: each line's width, not the pitch's rest */
    qtest_writew(qts, PORT(0, 0x00), 0x8000 | PORT_EN);
    qtest_writew(qts, PORT(0, 0x20), 0x8000 | PORT_EN);
    qtest_clock_step(qts, FRAME);
    for (int y = 0; y < OUT_H; y++) {
        qtest_memread(qts, DRAM + OUT_Y + y * OUT_PITCH, row, OUT_PITCH);
        for (int x = 0; x < OUT_W; x++) {
            any |= row[x] != 0xaa;
        }
        g_assert_cmpuint(row[OUT_W], ==, 0xaa);
        g_assert_cmpuint(row[OUT_PITCH - 1], ==, 0xaa);
    }
    g_assert_true(any);
    any = false;
    for (int y = 0; y < OUT_H / 2; y++) {
        qtest_memread(qts, DRAM + OUT_C + y * OUT_PITCH, row, OUT_PITCH);
        for (int x = 0; x < OUT_W; x++) {
            any |= row[x] != 0xaa;
        }
        g_assert_cmpuint(row[OUT_W], ==, 0xaa);
    }
    g_assert_true(any);
    qtest_memread(qts, DRAM + OUT_C + OUT_H / 2 * OUT_PITCH, row, OUT_PITCH);
    g_assert_cmpuint(row[0], ==, 0xaa);
    qtest_quit(qts);
}

#define ISP1(r)             REG(0x1303, (r))
#define CMDQ_MASK1          0x54
#define CMDQ_CLR1           0x56
#define CMDQ_FINAL1         0x57
#define DMA_DONE            0x8000
#define IDLE_RAW            0x1000
#define DMA_BANK            0x134E
#define SCL_IN              0x1251
#define SCL_PORT_MEM        0x06
#define SCL_START           0x50
#define MEM_TRIG_MASK       0x28
#define MEM_TRIG_STATUS     0x29
#define MEM_MASK            0x57
#define MEM_LINE            59
#define MEM_Y               0x00600000
#define MEM_C               0x00610000

/* Block @k of @bank, laid out as an output port's */
static void mem_block(QTestState *qts, int bank, int k, uint32_t addr, int w,
                      int lines)
{
    int r = k * 0x20;

    qtest_writew(qts, REG(bank, r + 0x02), OUT_PITCH / 16);
    qtest_writew(qts, REG(bank, r + 0x03), lines);
    qtest_writew(qts, REG(bank, r + 0x05), w);
    qtest_writew(qts, REG(bank, r + 0x06), addr >> 4 & 0xffff);
    qtest_writew(qts, REG(bank, r + 0x07), addr >> 20);
}

static void mem_enable(QTestState *qts, int bank, uint16_t en)
{
    qtest_writew(qts, REG(bank, 0x00), en);
    qtest_writew(qts, REG(bank, 0x20), en);
}

/* The plane at @addr is as it was filled, with 0xaa */
static void mem_untouched(QTestState *qts, uint32_t addr)
{
    uint8_t plane[OUT_PITCH * OUT_H];

    qtest_memread(qts, DRAM + addr, plane, sizeof(plane));
    for (int i = 0; i < sizeof(plane); i++) {
        g_assert_cmphex(plane[i], ==, 0xaa);
    }
}

/* The ISP's idle flag for CMDQ is the state, not a latch */
static void test_isp_idle(void)
{
    QTestState *qts = video_start();

    g_assert_cmphex(qtest_readw(qts, ISP1(CMDQ_FINAL1)), ==, IDLE_RAW);
    qtest_clock_step(qts, 101 * MS);
    g_assert_cmphex(qtest_readw(qts, ISP1(CMDQ_FINAL1)), ==, 0);
    qtest_clock_step(qts, 30 * MS);
    g_assert_cmphex(qtest_readw(qts, ISP1(CMDQ_FINAL1)), ==, IDLE_RAW);
    qtest_quit(qts);
}

/* The ISP's DMA writes a frame while enabled, and says so to CMDQ */
static void test_isp_dma(void)
{
    QTestState *qts = video_start();
    uint8_t row[OUT_PITCH];
    bool any = false;

    mem_block(qts, DMA_BANK, 0, MEM_Y, OUT_W, OUT_H);
    mem_block(qts, DMA_BANK, 1, MEM_C, OUT_W, OUT_H / 2);
    qtest_memset(qts, DRAM + MEM_Y, 0xaa, OUT_PITCH * OUT_H);
    qtest_memset(qts, DRAM + MEM_C, 0xaa, OUT_PITCH * OUT_H);
    qtest_clock_step(qts, 101 * MS + FRAME);
    g_assert_cmphex(qtest_readw(qts, ISP(CMDQ_FINAL1)), ==, 0);
    g_assert_cmphex(qtest_readb(qts, DRAM + MEM_Y), ==, 0xaa);

    mem_enable(qts, DMA_BANK, 1);
    qtest_clock_step(qts, FRAME);
    g_assert_cmphex(qtest_readw(qts, ISP(CMDQ_FINAL1)), ==, DMA_DONE);
    for (int y = 0; y < OUT_H; y++) {
        qtest_memread(qts, DRAM + MEM_Y + y * OUT_PITCH, row, OUT_PITCH);
        any |= row[0] != 0xaa || row[OUT_W - 1] != 0xaa;
        g_assert_cmphex(row[OUT_W], ==, 0xaa);
    }
    g_assert_true(any);
    any = false;
    for (int y = 0; y < OUT_H / 2; y++) {
        qtest_memread(qts, DRAM + MEM_C + y * OUT_PITCH, row, OUT_PITCH);
        any |= row[0] != 0xaa || row[OUT_W - 1] != 0xaa;
    }
    g_assert_true(any);
    g_assert_cmphex(qtest_readb(qts, DRAM + MEM_Y + OUT_H * OUT_PITCH), ==, 0);
    g_assert_cmphex(qtest_readb(qts, DRAM + MEM_C + OUT_W), ==, 0xaa);
    g_assert_cmphex(qtest_readb(qts, DRAM + MEM_C + OUT_H / 2 * OUT_PITCH),
                    ==, 0xaa);

    /* The clear is W1C and reads 0; the final status is read-only */
    qtest_writew(qts, ISP(CMDQ_FINAL1), 0);
    g_assert_cmphex(qtest_readw(qts, ISP(CMDQ_FINAL1)), ==, DMA_DONE);
    qtest_writew(qts, ISP(CMDQ_CLR1), DMA_DONE);
    g_assert_cmphex(qtest_readw(qts, ISP(CMDQ_CLR1)), ==, 0);
    g_assert_cmphex(qtest_readw(qts, ISP(CMDQ_FINAL1)), ==, 0);
    mem_enable(qts, DMA_BANK, 0);
    qtest_clock_step(qts, FRAME);
    g_assert_cmphex(qtest_readw(qts, ISP(CMDQ_FINAL1)), ==, 0);

    /* Block 1 alone: no frame to memory and no done */
    qtest_memset(qts, DRAM + MEM_Y, 0xaa, OUT_PITCH * OUT_H);
    qtest_memset(qts, DRAM + MEM_C, 0xaa, OUT_PITCH * OUT_H);
    qtest_writew(qts, REG(DMA_BANK, 0x20), 1);
    qtest_clock_step(qts, FRAME);
    g_assert_cmphex(qtest_readw(qts, ISP(CMDQ_FINAL1)), ==, 0);
    mem_untouched(qts, MEM_Y);
    mem_untouched(qts, MEM_C);

    /* Block 0 alone: each line of the luma and the done, and no chroma */
    qtest_writew(qts, REG(DMA_BANK, 0x20), 0);
    qtest_writew(qts, REG(DMA_BANK, 0x00), 1);
    qtest_clock_step(qts, FRAME);
    g_assert_cmphex(qtest_readw(qts, ISP(CMDQ_FINAL1)), ==, DMA_DONE);
    for (int y = 0; y < OUT_H; y++) {
        qtest_memread(qts, DRAM + MEM_Y + y * OUT_PITCH, row, OUT_PITCH);
        g_assert_true(row[0] != 0xaa || row[OUT_W - 1] != 0xaa);
    }
    mem_untouched(qts, MEM_C);
    qtest_writew(qts, ISP(CMDQ_CLR1), DMA_DONE);

    /* Too wide: done, and nothing written */
    mem_block(qts, DMA_BANK, 0, MEM_Y, 0xfffe, OUT_H);
    mem_block(qts, DMA_BANK, 1, MEM_C, 0xfffe, OUT_H / 2);
    mem_enable(qts, DMA_BANK, 1);
    qtest_memset(qts, DRAM + MEM_Y, 0xaa, OUT_PITCH);
    qtest_clock_step(qts, FRAME);
    g_assert_cmphex(qtest_readw(qts, ISP(CMDQ_FINAL1)), ==, DMA_DONE);
    for (int x = 0; x < OUT_PITCH; x++) {
        g_assert_cmphex(qtest_readb(qts, DRAM + MEM_Y + x), ==, 0xaa);
    }
    qtest_quit(qts);
}

/*
 * The vendor's two jobs for a frame through memory: engine 0 waits for the
 * ISP to be idle, turns its DMA on and waits for the frame; engine 3 has
 * instance 2 scale it from there and waits for that. One at a time here.
 */
static void ring_start(QTestState *qts, int bank, const uint32_t (*cmd)[2],
                       int n)
{
    uint32_t end = RING_MIU + 0x1000 - 16;

    for (int i = 0; i < n; i++) {
        qtest_writel(qts, DRAM + RING_MIU + i * 8, cmd[i][1]);
        qtest_writel(qts, DRAM + RING_MIU + i * 8 + 4, cmd[i][0]);
    }
    qtest_writew(qts, REG(bank, 0x04), RING_MIU >> 4 & 0xffff);
    qtest_writew(qts, REG(bank, 0x05), RING_MIU >> 20);
    qtest_writew(qts, REG(bank, 0x06), end >> 4 & 0xffff);
    qtest_writew(qts, REG(bank, 0x07), end >> 20);
    qtest_writew(qts, REG(bank, 0x02), 0x0004);
    qtest_writew(qts, REG(bank, 0x28), 0xffff);
    qtest_writew(qts, REG(bank, 0x29), 0xff0f);
    qtest_writew(qts, REG(bank, 0x31), 0);
    qtest_writew(qts, REG(bank, 0x31), 1);
    qtest_writew(qts, REG(bank, 0x08), (RING_MIU + n * 8) >> 4 & 0xffff);
    qtest_writew(qts, REG(bank, 0x09), (RING_MIU + n * 8) >> 20);
    qtest_writew(qts, REG(bank, 0x03), 0x0002);
}

static void test_isp_dma_job(void)
{
    static const uint32_t job[][2] = {
        { 0x30000000 | FIELD(0x1303, CMDQ_FINAL1), IDLE_RAW << 16 | 0xefff },
        { 0x10000000 | FIELD(DMA_BANK, 0x00), 0x00010000 },
        { 0x20000000, 0xfffe },
        { 0x10000000 | FIELD(DMA_BANK, 0x00), 0x00000000 },
        { 0x10000000 | FIELD(JOB, FENCE), 0x00420000 },
        { 0, 0xffff },
    };
    QTestState *qts = video_start();

    mem_block(qts, DMA_BANK, 0, MEM_Y, OUT_W, OUT_H);
    /* Slot 0 on ISP0_GP_INT0, and frames before the job */
    qtest_writew(qts, CMDQ(0x60), 0x0101);
    qtest_clock_step(qts, 101 * MS + FRAME);
    ring_start(qts, 0x1120, job, ARRAY_SIZE(job));
    g_assert_cmphex(qtest_readw(qts, REG(DMA_BANK, 0x00)), ==, 0);

    /* That frame ends, and the job waits for the next one's end */
    qtest_clock_step(qts, 28 * MS);
    g_assert_cmphex(qtest_readw(qts, REG(DMA_BANK, 0x00)), ==, 1);
    g_assert_cmphex(qtest_readw(qts, REG(JOB, FENCE)), ==, 0);

    /* Masked, the frame's end does not reach the job */
    qtest_writew(qts, ISP(CMDQ_MASK1), 0xffff);
    qtest_clock_step(qts, FRAME);
    g_assert_cmphex(qtest_readw(qts, ISP(CMDQ_FINAL1)), ==, DMA_DONE);
    g_assert_cmphex(qtest_readw(qts, REG(JOB, FENCE)), ==, 0);
    qtest_writew(qts, ISP(CMDQ_MASK1), 0x7fff);
    qtest_clock_step(qts, FRAME);
    g_assert_cmphex(qtest_readw(qts, REG(JOB, FENCE)), ==, 0x0042);
    qtest_quit(qts);
}

/* With the DMA off, a frame's end gives each of the ISP's sources but one */
static void test_isp_events(void)
{
    static const uint32_t job[][2] = {
        { 0x20000000, 0xfffe },
        { 0x10000000 | FIELD(JOB, FENCE), 0x00420000 },
    };

    for (int src = 0; src <= 6; src++) {
        QTestState *qts = video_start();

        qtest_writew(qts, CMDQ(0x60), 0x3f00 | src);
        ring_start(qts, 0x1120, job, ARRAY_SIZE(job));
        qtest_clock_step(qts, 101 * MS);
        g_assert_cmphex(qtest_readw(qts, REG(JOB, FENCE)), ==, 0);
        qtest_clock_step(qts, FRAME);
        g_assert_cmphex(qtest_readw(qts, REG(JOB, FENCE)), ==,
                        src == 1 ? 0 : 0x0042);
        qtest_quit(qts);
    }
}

/* Instance 2 scales a frame in memory to its own ports, and no other's */
static void mem_setup(QTestState *qts)
{
    qtest_writew(qts, INTC_IRQ_MASK(MEM_LINE),
                 0xffff & ~(1 << (MEM_LINE % 16)));
    qtest_writew(qts, SCL_IRQ(MEM_MASK), 0xffef);
    qtest_writew(qts, SCL_TOP(MEM_TRIG_MASK), 0x00fb);

    /* Left half dark, right half bright; one chroma */
    for (int y = 0; y < OUT_H; y++) {
        qtest_memset(qts, DRAM + MEM_Y + y * OUT_PITCH, 0x20, OUT_W / 2);
        qtest_memset(qts, DRAM + MEM_Y + y * OUT_PITCH + OUT_W / 2, 0xe0,
                     OUT_W / 2);
    }
    for (int y = 0; y < OUT_H / 2; y++) {
        for (int x = 0; x < OUT_W; x++) {
            qtest_writeb(qts, DRAM + MEM_C + y * OUT_PITCH + x,
                         x & 1 ? 0x70 : 0x50);
        }
    }
    mem_block(qts, SCL_IN, 0, MEM_Y, OUT_W, OUT_H);
    mem_block(qts, SCL_IN, 1, MEM_C, OUT_W, OUT_H / 2);
    mem_enable(qts, SCL_IN, PORT_EN);

    /* Port 1 at half the size */
    mem_block(qts, 0x1254, 0, OUT_Y, OUT_W / 2, OUT_H / 2);
    mem_block(qts, 0x1254, 1, OUT_C, OUT_W / 2, OUT_H / 4);
    mem_enable(qts, 0x1254, PORT_EN);
    qtest_memset(qts, DRAM + OUT_Y, 0xaa, OUT_PITCH * OUT_H);
    qtest_memset(qts, DRAM + OUT_C, 0xaa, OUT_PITCH * OUT_H);
}

static void check_scaled(QTestState *qts)
{
    uint8_t row[OUT_PITCH];

    for (int y = 0; y < OUT_H / 2; y++) {
        qtest_memread(qts, DRAM + OUT_Y + y * OUT_PITCH, row, OUT_PITCH);
        g_assert_cmphex(row[0], ==, 0x20);
        g_assert_cmphex(row[OUT_W / 4 - 1], ==, 0x20);
        g_assert_cmphex(row[OUT_W / 4], ==, 0xe0);
        g_assert_cmphex(row[OUT_W / 2 - 1], ==, 0xe0);
        g_assert_cmphex(row[OUT_W / 2], ==, 0xaa);
    }
    for (int y = 0; y < OUT_H / 4; y++) {
        qtest_memread(qts, DRAM + OUT_C + y * OUT_PITCH, row, OUT_PITCH);
        for (int x = 0; x < OUT_W / 2; x++) {
            g_assert_cmphex(row[x], ==, x & 1 ? 0x70 : 0x50);
        }
    }
    g_assert_cmphex(qtest_readb(qts, DRAM + OUT_Y + OUT_H / 2 * OUT_PITCH),
                    ==, 0xaa);
}

static void test_scl_mem(void)
{
    /* No sensor: only the picture in memory */
    QTestState *qts = qtest_init("-machine ssc377d");

    qtest_irq_intercept_in(qts, "/machine/gic");
    mem_setup(qts);

    /* Only port 0 is on memory: the frame ends, port 1 gets nothing */
    qtest_writew(qts, SCL_TOP(SCL_PORT_MEM), 0x0001);
    qtest_writew(qts, SCL_TOP(SCL_START), 1);
    g_assert_cmphex(qtest_readw(qts, SCL_TOP(SCL_START)), ==, 0);
    qtest_clock_step(qts, 10 * MS);
    g_assert_cmphex(qtest_readw(qts, SCL_TOP(MEM_TRIG_STATUS)), ==, 0x05);
    g_assert_cmphex(qtest_readb(qts, DRAM + OUT_Y), ==, 0xaa);
    qtest_writew(qts, SCL_TOP(MEM_TRIG_STATUS), 0xff00);
    qtest_writew(qts, SCL_IRQ(SCL_CLEAR), 0xffff);
    g_assert_false(qtest_get_irq(qts, SPI_IRQ(MEM_LINE)));

    /* Without bit 0, no start */
    qtest_writew(qts, SCL_TOP(SCL_PORT_MEM), 0x0002);
    qtest_writew(qts, SCL_TOP(SCL_START), 0x0100);
    qtest_clock_step(qts, 10 * MS);
    g_assert_cmphex(qtest_readw(qts, SCL_TOP(MEM_TRIG_STATUS)), ==, 0);

    qtest_writew(qts, SCL_TOP(SCL_START), 1);
    g_assert_cmphex(qtest_readw(qts, SCL_TOP(MEM_TRIG_STATUS)), ==, 0x01);
    g_assert_cmphex(qtest_readb(qts, DRAM + OUT_Y), ==, 0xaa);
    qtest_clock_step(qts, 10 * MS);
    g_assert_cmphex(qtest_readw(qts, SCL_TOP(MEM_TRIG_STATUS)), ==, 0x05);
    g_assert_cmphex(qtest_readw(qts, SCL_IRQ(SCL_STATUS)), ==, 0x0010);
    g_assert_true(qtest_get_irq(qts, SPI_IRQ(MEM_LINE)));
    check_scaled(qts);

    /* An input that is off: the frame still ends, nothing is written */
    qtest_memset(qts, DRAM + OUT_Y, 0xaa, OUT_PITCH * OUT_H);
    mem_enable(qts, SCL_IN, 0);
    qtest_writew(qts, SCL_TOP(MEM_TRIG_STATUS), 0xff00);
    qtest_writew(qts, SCL_TOP(SCL_START), 1);
    qtest_clock_step(qts, 10 * MS);
    g_assert_cmphex(qtest_readw(qts, SCL_TOP(MEM_TRIG_STATUS)), ==, 0x05);
    g_assert_cmphex(qtest_readb(qts, DRAM + OUT_Y), ==, 0xaa);

    /* The same for one that is too wide */
    mem_block(qts, SCL_IN, 0, MEM_Y, 0xfffe, OUT_H);
    mem_block(qts, SCL_IN, 1, MEM_C, 0xfffe, OUT_H / 2);
    mem_enable(qts, SCL_IN, PORT_EN);
    qtest_writew(qts, SCL_TOP(MEM_TRIG_STATUS), 0xff00);
    qtest_writew(qts, SCL_TOP(SCL_START), 1);
    qtest_clock_step(qts, 10 * MS);
    g_assert_cmphex(qtest_readw(qts, SCL_TOP(MEM_TRIG_STATUS)), ==, 0x05);
    g_assert_cmphex(qtest_readb(qts, DRAM + OUT_Y), ==, 0xaa);

    /* A reset drops a frame under way */
    qtest_writew(qts, SCL_TOP(SCL_START), 1);
    qtest_system_reset(qts);
    qtest_clock_step(qts, 10 * MS);
    g_assert_cmphex(qtest_readw(qts, SCL_TOP(MEM_TRIG_STATUS)), ==, 0);
    qtest_quit(qts);
}

/* A port on memory gets none of instance 0's frames */
static void test_scl_mem_port(void)
{
    QTestState *qts = video_start();

    mem_setup(qts);
    qtest_writew(qts, SCL_TOP(SCL_PORT_MEM), 0x0002);
    qtest_clock_step(qts, 101 * MS + FRAME);
    g_assert_cmphex(qtest_readw(qts, SCL_IRQ(SCL_STATUS)) & 4, ==, 4);
    g_assert_cmphex(qtest_readb(qts, DRAM + OUT_Y), ==, 0xaa);
    qtest_writew(qts, SCL_TOP(SCL_START), 1);
    qtest_clock_step(qts, 5 * MS);
    check_scaled(qts);
    qtest_quit(qts);
}

/*
 * A job on engine 3 waits for SC_LV_TRIG2. What slot 2 latched from its
 * reset source, the ISP's, before it was given that does not count
 */
static void test_scl_mem_job(void)
{
    static const uint32_t job[][2] = {
        { 0x10000000 | FIELD(0x1210, SCL_START), 0x0001fffe },
        { 0x20000000, 0xfffb },
        { 0x10000000 | FIELD(JOB, FENCE), 0x00420000 },
        { 0, 0xffff },
    };
    QTestState *qts = video_start();

    mem_setup(qts);
    qtest_writew(qts, SCL_TOP(SCL_PORT_MEM), 0x0002);
    qtest_clock_step(qts, 101 * MS + FRAME);
    qtest_writew(qts, CMDQ(0x61), 0x0309);
    ring_start(qts, 0x1125, job, ARRAY_SIZE(job));
    qtest_clock_step(qts, 1 * MS);
    g_assert_cmphex(qtest_readw(qts, REG(JOB, FENCE)), ==, 0);
    qtest_clock_step(qts, 5 * MS);
    g_assert_cmphex(qtest_readw(qts, REG(JOB, FENCE)), ==, 0x0042);
    check_scaled(qts);

    /* Masked in the top bank, the frame's end does not reach the job */
    qtest_writew(qts, REG(JOB, FENCE), 0);
    qtest_writew(qts, SCL_TOP(MEM_TRIG_MASK), 0x00ff);
    ring_start(qts, 0x1125, job, ARRAY_SIZE(job));
    qtest_clock_step(qts, 6 * MS);
    g_assert_cmphex(qtest_readw(qts, REG(JOB, FENCE)), ==, 0);
    qtest_writew(qts, SCL_TOP(MEM_TRIG_MASK), 0x00fb);
    qtest_writew(qts, SCL_TOP(SCL_START), 1);
    qtest_clock_step(qts, 6 * MS);
    g_assert_cmphex(qtest_readw(qts, REG(JOB, FENCE)), ==, 0x0042);

    /* A slot given the source it has keeps what it latched */
    qtest_writew(qts, REG(JOB, FENCE), 0);
    qtest_writew(qts, SCL_TOP(SCL_START), 1);
    qtest_clock_step(qts, 6 * MS);
    qtest_writew(qts, CMDQ(0x61), 0x0309);
    ring_start(qts, 0x1125, job + 1, ARRAY_SIZE(job) - 1);
    qtest_clock_step(qts, 1 * MS);
    g_assert_cmphex(qtest_readw(qts, REG(JOB, FENCE)), ==, 0x0042);
    qtest_quit(qts);
}

/* A frame from memory under way goes on in the machine loaded */
static void test_scl_mem_migrate(void)
{
    QTestState *qts = qtest_init("-machine ssc377d");
    int64_t now;
    char *file;

    mem_setup(qts);
    qtest_writew(qts, SCL_TOP(SCL_PORT_MEM), 0x0002);
    qtest_writew(qts, SCL_TOP(SCL_START), 1);
    now = qtest_clock_step(qts, 2 * MS);
    file = i6c_save(qts);
    qts = i6c_load(file, "-machine ssc377d", now);
    g_assert_cmphex(qtest_readw(qts, SCL_TOP(MEM_TRIG_STATUS)), ==, 0x01);
    qtest_clock_step(qts, 5 * MS);
    g_assert_cmphex(qtest_readw(qts, SCL_TOP(MEM_TRIG_STATUS)), ==, 0x05);
    check_scaled(qts);
    qtest_quit(qts);
    g_free(file);
}

/*
 * A state of the scaler's version 1, which has no timer: its start register
 * was storage, and reads 0 once loaded
 */
static void test_scl_old_state(void)
{
    static const char head[] = "sstar-scl\0\0\0\0\0\0\0\2";
    static const uint8_t last[] = { 0x5a, 0x03, 0x5a, 0x04 };
    static const uint8_t start[] = { 0x5a, 0x05 };
    static const uint8_t v1 = 1;
    /* after the last registers: pending, frames, the timer */
    enum { TIMER = 4 + 8 + 8 };
    QTestState *qts = qtest_init("-machine ssc377d");
    g_autofree char *b = NULL;
    char *file, *p;
    gsize len;

    mem_setup(qts);
    qtest_writew(qts, SCL_TOP(SCL_PORT_MEM), 0x0002);
    qtest_writew(qts, SCL_TOP(SCL_START), 0x5a04);
    qtest_writew(qts, SCL_IRQ(0x7e), 0x5a03);
    qtest_writew(qts, SCL_IRQ(0x7f), 0x5a04);
    file = i6c_save(qts);
    i6c_patch(file, head, sizeof(head) - 1, sizeof(head) - 2, &v1, 1);
    g_assert_true(g_file_get_contents(file, &b, &len, NULL));
    p = i6c_find(b, len, last, sizeof(last));
    /* the start register, 0x50 of the bank before: set its bit 0 */
    p -= (0x7e + 0x80 - SCL_START) * 2;
    g_assert_cmphex(p[0], ==, start[0]);
    p[1] = start[1];
    p += (0x7e + 0x80 - SCL_START) * 2 + TIMER;
    memmove(p, p + 8, b + len - p - 8);
    g_assert_true(g_file_set_contents(file, b, len - 8, NULL));

    qts = i6c_load(file, "-machine ssc377d", 0);
    g_assert_cmphex(qtest_readw(qts, SCL_TOP(SCL_START)), ==, 0x5a04);
    g_assert_cmphex(qtest_readb(qts, DRAM + OUT_Y), ==, 0xaa);
    qtest_writew(qts, SCL_TOP(SCL_START), 1);
    qtest_clock_step(qts, 6 * MS);
    check_scaled(qts);
    qtest_quit(qts);
    g_free(file);
}

/*
 * A frame port (port 1, reg 0x00 without bit 15): written while the
 * job's enables are set, left alone once they are cleared
 */
static void test_frame_port(void)
{
    QTestState *qts = video_start();
    uint8_t row[OUT_PITCH];
    bool any = false;

    for (int k = 0; k < 2; k++) {
        uint32_t addr = k ? OUT_C : OUT_Y;
        int r = k * 0x20;

        qtest_writew(qts, PORT(1, r + 0x02), OUT_PITCH / 16);
        qtest_writew(qts, PORT(1, r + 0x03), k ? OUT_H / 2 : OUT_H);
        qtest_writew(qts, PORT(1, r + 0x04), OUT_PITCH / 16);
        qtest_writew(qts, PORT(1, r + 0x05), OUT_W);
        qtest_writew(qts, PORT(1, r + 0x06), addr >> 4 & 0xffff);
        qtest_writew(qts, PORT(1, r + 0x07), addr >> 20);
        qtest_writew(qts, PORT(1, r + 0x00), PORT_EN);
    }
    qtest_memset(qts, DRAM + OUT_Y, 0xaa, OUT_PITCH * OUT_H);
    qtest_memset(qts, DRAM + OUT_C, 0xaa, OUT_PITCH * OUT_H);
    qtest_clock_step(qts, 101 * MS + FRAME);
    for (int y = 0; y < OUT_H; y++) {
        qtest_memread(qts, DRAM + OUT_Y + y * OUT_PITCH, row, OUT_PITCH);
        for (int x = 0; x < OUT_W; x++) {
            any |= row[x] != 0xaa;
        }
        g_assert_cmpuint(row[OUT_W], ==, 0xaa);
    }
    g_assert_true(any);
    qtest_memread(qts, DRAM + OUT_C, row, OUT_PITCH);
    g_assert_cmpuint(row[0], !=, 0xaa);

    /* The next job gives the port no buffer */
    qtest_writew(qts, PORT(1, 0x00), 0);
    qtest_writew(qts, PORT(1, 0x20), 0);
    qtest_memset(qts, DRAM + OUT_Y, 0xaa, OUT_PITCH * OUT_H);
    qtest_memset(qts, DRAM + OUT_C, 0xaa, OUT_PITCH * OUT_H);
    qtest_clock_step(qts, 2 * FRAME);
    qtest_memread(qts, DRAM + OUT_Y, row, OUT_PITCH);
    g_assert_cmpuint(row[0], ==, 0xaa);
    qtest_memread(qts, DRAM + OUT_C, row, OUT_PITCH);
    g_assert_cmpuint(row[0], ==, 0xaa);
    qtest_quit(qts);
}

/* Port 1's luma block at @w x @h, no chroma */
static void size_port(QTestState *qts, int w, int h)
{
    qtest_writew(qts, PORT(1, 0x02), DIV_ROUND_UP(w, 16));
    qtest_writew(qts, PORT(1, 0x03), h);
    qtest_writew(qts, PORT(1, 0x05), w);
    qtest_writew(qts, PORT(1, 0x06), OUT_Y >> 4 & 0xffff);
    qtest_writew(qts, PORT(1, 0x07), OUT_Y >> 20);
    qtest_writew(qts, PORT(1, 0x00), PORT_EN);
}

/*
 * A port at the largest size is written, one past it either way is not,
 * and the frames go on
 */
static void test_size_limit(void)
{
    QTestState *qts = video_start();
    static const struct {
        int w, h;
        bool written;
    } t[] = {
        { 8194, 16, false }, { 16, 8194, false }, { 65534, 65534, false },
        { 8192, 16, true }, { 16, 8192, true },
    };

    qtest_clock_step(qts, 101 * MS);
    for (int i = 0; i < ARRAY_SIZE(t); i++) {
        size_port(qts, t[i].w, t[i].h);
        qtest_memset(qts, DRAM + OUT_Y, 0xaa, 64);
        clear_all(qts);
        qtest_clock_step(qts, FRAME);
        g_assert_cmphex(qtest_readw(qts, SCL_IRQ(SCL_STATUS)) & 4, ==, 4);
        if (t[i].written) {
            g_assert_cmphex(qtest_readb(qts, DRAM + OUT_Y), !=, 0xaa);
        } else {
            g_assert_cmphex(qtest_readb(qts, DRAM + OUT_Y), ==, 0xaa);
        }
    }
    qtest_quit(qts);
}

/*
 * A picture narrower than the sensor's moving object, a sixth of the
 * lines: the object is cut to the picture
 */
static void test_narrow_object(void)
{
    QTestState *qts = video_start_opts(",object=on");

    size_port(qts, 2, 2000);
    qtest_memset(qts, DRAM + OUT_Y, 0xaa, 2000 * 16);
    qtest_clock_step(qts, 101 * MS + FRAME);
    g_assert_cmphex(qtest_readb(qts, DRAM + OUT_Y), !=, 0xaa);
    g_assert_cmphex(qtest_readb(qts, DRAM + OUT_Y + 1999 * 16), !=, 0xaa);
    qtest_quit(qts);
}

/*
 * A ring shallower than the frame (port 0, bit 15): 8 lines of luma below
 * the chroma block, 4 of chroma below block 2. The frame's lines go round
 * it, the last ones last, and nothing past either ring is written
 */
#define RING_Y              0x00700000
#define RING_C              (RING_Y + 8 * OUT_PITCH)
#define RING_SIDE           (RING_C + 4 * OUT_PITCH)
#define NARROW              0x00780000

/* Port 1, a frame port of the ring's frame size, for the lines to compare */
static void ring_frame_port(QTestState *qts)
{
    for (int k = 0; k < 2; k++) {
        uint32_t addr = k ? OUT_C : OUT_Y;
        int r = k * 0x20;

        qtest_writew(qts, PORT(1, r + 0x02), OUT_PITCH / 16);
        qtest_writew(qts, PORT(1, r + 0x03), k ? OUT_H / 2 : OUT_H);
        qtest_writew(qts, PORT(1, r + 0x05), OUT_W);
        qtest_writew(qts, PORT(1, r + 0x06), addr >> 4 & 0xffff);
        qtest_writew(qts, PORT(1, r + 0x07), addr >> 20);
        qtest_writew(qts, PORT(1, r + 0x00), PORT_EN);
    }
}

/* After a frame: the ring holds the frame's last lines, and no more */
static void ring_check(QTestState *qts)
{
    uint8_t row[OUT_PITCH], want[OUT_PITCH];

    qtest_memset(qts, DRAM + RING_Y, 0xaa, 32 * OUT_PITCH);
    qtest_clock_step(qts, 101 * MS + FRAME);

    for (int r = 0; r < 8; r++) {
        qtest_memread(qts, DRAM + RING_Y + r * OUT_PITCH, row, OUT_W);
        qtest_memread(qts, DRAM + OUT_Y + (OUT_H - 8 + r) * OUT_PITCH, want,
                      OUT_W);
        g_assert_cmpmem(row, OUT_W, want, OUT_W);
    }
    for (int r = 0; r < 4; r++) {
        qtest_memread(qts, DRAM + RING_C + r * OUT_PITCH, row, OUT_W);
        qtest_memread(qts, DRAM + OUT_C + (OUT_H / 2 - 4 + r) * OUT_PITCH,
                      want, OUT_W);
        g_assert_cmpmem(row, OUT_W, want, OUT_W);
    }
    for (int r = 0; r < 20; r++) {
        qtest_memread(qts, DRAM + RING_SIDE + r * OUT_PITCH, row,
                      OUT_PITCH);
        for (int x = 0; x < OUT_PITCH; x++) {
            g_assert_cmpuint(row[x], ==, 0xaa);
        }
    }
}

static void test_ring(void)
{
    QTestState *qts = video_start();

    port_block(qts, 0, RING_Y, OUT_H);
    port_block(qts, 1, RING_C, OUT_H / 2);
    qtest_writew(qts, PORT(0, 0x46), RING_SIDE >> 4 & 0xffff);
    qtest_writew(qts, PORT(0, 0x47), RING_SIDE >> 20);
    qtest_writew(qts, PORT(0, 0x00), 0x8000 | PORT_EN);
    qtest_writew(qts, PORT(0, 0x20), 0x8000 | PORT_EN);
    ring_frame_port(qts);
    ring_check(qts);
    qtest_quit(qts);
}

/*
 * Chroma blocks half as wide as the luma, on a frame port and on the ring:
 * each line is the left half of the frame's own chroma line
 */
static void test_narrow_chroma(void)
{
    QTestState *qts = video_start();
    uint8_t row[OUT_W], want[OUT_W];

    /* Port 0 the ring, whole; port 1 the frame; port 2 as port 1, narrow */
    port_block(qts, 0, RING_Y, OUT_H);
    port_block(qts, 1, RING_Y + OUT_H * OUT_PITCH, OUT_H / 2);
    qtest_writew(qts, PORT(0, 0x25), OUT_W / 2);
    qtest_writew(qts, PORT(0, 0x00), 0x8000 | PORT_EN);
    qtest_writew(qts, PORT(0, 0x20), 0x8000 | PORT_EN);
    ring_frame_port(qts);
    for (int k = 0; k < 2; k++) {
        uint32_t addr = NARROW + k * OUT_H * OUT_PITCH;
        int r = k * 0x20;

        qtest_writew(qts, PORT(2, r + 0x02), OUT_PITCH / 16);
        qtest_writew(qts, PORT(2, r + 0x03), k ? OUT_H / 2 : OUT_H);
        qtest_writew(qts, PORT(2, r + 0x05), k ? OUT_W / 2 : OUT_W);
        qtest_writew(qts, PORT(2, r + 0x06), addr >> 4 & 0xffff);
        qtest_writew(qts, PORT(2, r + 0x07), addr >> 20);
        qtest_writew(qts, PORT(2, r + 0x00), PORT_EN);
    }
    qtest_memset(qts, DRAM + RING_Y, 0xaa, 2 * OUT_H * OUT_PITCH);
    qtest_memset(qts, DRAM + NARROW, 0xaa, 2 * OUT_H * OUT_PITCH);
    qtest_clock_step(qts, 101 * MS + FRAME);

    for (int y = 0; y < OUT_H / 2; y++) {
        qtest_memread(qts, DRAM + OUT_C + y * OUT_PITCH, want, OUT_W);
        memset(want + OUT_W / 2, 0xaa, OUT_W / 2);
        qtest_memread(qts, DRAM + RING_Y + (OUT_H + y) * OUT_PITCH, row,
                      OUT_W);
        g_assert_cmpmem(row, OUT_W, want, OUT_W);
        qtest_memread(qts, DRAM + NARROW + (OUT_H + y) * OUT_PITCH, row,
                      OUT_W);
        g_assert_cmpmem(row, OUT_W, want, OUT_W);
    }
    qtest_quit(qts);
}

/*
 * The same ring marked as the other HAL marks it: reg 0x00 bit 15 clear,
 * each block's reg 0x19 bit 15 set with its ring length (0x18, 0x19 bits
 * 7:0) and its last 16-byte slot (0x1C, 0x1D), all >> 4, and no block 2
 * address: the chroma ends at its own length
 */
static void ring_block(QTestState *qts, int k, uint32_t addr, uint32_t len)
{
    int r = k * 0x20;
    uint32_t last = addr + len - 16;

    qtest_writew(qts, PORT(0, r + 0x18), len >> 4 & 0xffff);
    qtest_writew(qts, PORT(0, r + 0x19), 0x8000 | (len >> 20 & 0xff));
    qtest_writew(qts, PORT(0, r + 0x1c), last >> 4 & 0xffff);
    qtest_writew(qts, PORT(0, r + 0x1d), last >> 20);
    qtest_writew(qts, PORT(0, r + 0x00), PORT_EN);
}

static void test_ring_flag(void)
{
    QTestState *qts = video_start();

    port_block(qts, 0, RING_Y, OUT_H);
    port_block(qts, 1, RING_C, OUT_H / 2);
    ring_block(qts, 0, RING_Y, RING_C - RING_Y);
    ring_block(qts, 1, RING_C, RING_SIDE - RING_C);
    ring_frame_port(qts);
    ring_check(qts);
    qtest_quit(qts);
}

/*
 * A frame port (port 2) through the MIU MMU with every second page mapped,
 * its rows a quarter of a page apart, the first across a page's end: the
 * mapped parts are port 1's picture, the rest is written nowhere
 */
#define MMU(r)              REG(0x1659, (r))
#define WINDOW              0x40000000
#define PAGE                0x8000
#define FAR_OUT             0x01000000
#define FAR_PITCH           0x2000

static void test_unmapped(void)
{
    QTestState *qts = video_start();
    uint32_t at = PAGE - OUT_W / 2, addr = WINDOW + at;

    qtest_writew(qts, MMU(0x00), 0x0010);
    for (int n = 0; n < 10; n += 2) {
        qtest_writew(qts, MMU(0x02), 0x8000 | n);
        qtest_writew(qts, MMU(0x03), FAR_OUT / PAGE + n);
        qtest_writew(qts, MMU(0x0a), 3);
    }
    qtest_writew(qts, MMU(0x05), WINDOW / PAGE / 4096);
    qtest_writew(qts, MMU(0x00), 0x0001);
    ring_frame_port(qts);
    qtest_writew(qts, PORT(2, 0x02), FAR_PITCH / 16);
    qtest_writew(qts, PORT(2, 0x03), OUT_H);
    qtest_writew(qts, PORT(2, 0x05), OUT_W);
    qtest_writew(qts, PORT(2, 0x06), addr >> 4 & 0xffff);
    qtest_writew(qts, PORT(2, 0x07), addr >> 20);
    qtest_writew(qts, PORT(2, 0x00), PORT_EN);
    qtest_memset(qts, DRAM + FAR_OUT, 0xaa, 10 * PAGE);
    qtest_clock_step(qts, 101 * MS + FRAME);

    g_assert_cmphex(qtest_readw(qts, MMU(0x09)), ==, 0x100);
    for (int y = 0; y < OUT_H; y++) {
        uint8_t row[OUT_W], want[OUT_W];

        qtest_memread(qts, DRAM + OUT_Y + y * OUT_PITCH, want, OUT_W);
        for (int x = 0; x < OUT_W; x++) {
            if ((at + y * FAR_PITCH + x) / PAGE & 1) {
                want[x] = 0xaa;
            }
        }
        qtest_memread(qts, DRAM + FAR_OUT + at + y * FAR_PITCH, row, OUT_W);
        g_assert_cmpmem(row, OUT_W, want, OUT_W);
    }
    qtest_quit(qts);
}

static void test_statistics(void)
{
    QTestState *qts = video_start();
    uint8_t ae[0x1000];
    bool varies = false;

    qtest_writew(qts, STA(0x08), AE_MIU >> 4 & 0xffff);
    qtest_writew(qts, STA(0x09), AE_MIU >> 20);
    qtest_writew(qts, STA(0x03), 5);
    qtest_writew(qts, STA(0x30), 7);
    qtest_writew(qts, STA(0x31), 7);
    qtest_memset(qts, DRAM + AE_MIU, 0, sizeof(ae) + 16);

    /* AE off: nothing */
    qtest_clock_step(qts, 101 * MS + FRAME);
    qtest_memread(qts, DRAM + AE_MIU, ae, sizeof(ae));
    g_assert_cmpuint(ae[0], ==, 0);

    /* On: the bars' blocks, each with the luma of its colours */
    qtest_writew(qts, STA(0x02), 0x1111);
    qtest_clock_step(qts, FRAME);
    qtest_memread(qts, DRAM + AE_MIU, ae, sizeof(ae));
    for (int i = 0; i < sizeof(ae); i += 4) {
        int y = (299 * ae[i] + 587 * ae[i + 1] + 114 * ae[i + 2] + 500) /
                1000;

        g_assert_cmpint(abs(ae[i + 3] - y), <=, 1);
        varies |= ae[i + 3] != ae[3];
    }
    g_assert_true(varies);
    g_assert_cmpuint(qtest_readb(qts, DRAM + AE_MIU + sizeof(ae)), ==, 0);
    qtest_quit(qts);
}

/*
 * Saved in the middle of a frame: it ends when it would have, and the next
 * ones follow. Without the frame clock's timer in the stream the clock
 * starts again. A state no machine saves is refused
 */
static void test_migrate(void)
{
    /* The last registers of the VIF and of the scaler */
    static const uint8_t vif[] = { 0x5a, 0x01, 0x5a, 0x02 };
    static const uint8_t scl[] = { 0x5a, 0x03, 0x5a, 0x04 };
    /* the VIF: pending[3], frame_no, mid_frame, frame_due, the timer */
    enum { DUE = 4 + 3 * 2 + 8 + 1, TIMER = DUE + 8 };
    static const uint8_t none[8] = { [0 ... 7] = 0xff };
    QTestState *qts = video_start();
    g_autofree char *b = NULL;
    int64_t now;
    char *file;
    gsize len;

    qtest_writew(qts, REG(0x130A, 0x7e), 0x5a01);
    qtest_writew(qts, REG(0x130A, 0x7f), 0x5a02);
    qtest_writew(qts, SCL_IRQ(0x7e), 0x5a03);
    qtest_writew(qts, SCL_IRQ(0x7f), 0x5a04);
    now = qtest_clock_step(qts, 101 * MS);
    g_assert_cmphex(qtest_readw(qts, VIF(VIF_RAW)), ==, 0x0001);
    clear_all(qts);
    file = i6c_save(qts);
    g_assert_true(g_file_get_contents(file, &b, &len, NULL));

    i6c_patch(file, vif, sizeof(vif), DUE, none, sizeof(none));
    i6c_load_fails(file, VIDEO_ARGS);
    g_assert_true(g_file_set_contents(file, b, len, NULL));
    i6c_patch(file, scl, sizeof(scl), 4, none, 2);
    i6c_load_fails(file, VIDEO_ARGS);

    g_assert_true(g_file_set_contents(file, b, len, NULL));
    qts = i6c_load(file, VIDEO_ARGS, now);
    g_assert_cmphex(qtest_readw(qts, VIF(VIF_RAW)), ==, 0);
    qtest_clock_step(qts, 20 * MS);
    g_assert_cmphex(qtest_readw(qts, VIF(VIF_RAW)), ==, 0);
    qtest_clock_step(qts, 10 * MS);
    g_assert_cmphex(qtest_readw(qts, VIF(VIF_RAW)), ==, 0x0002);
    g_assert_cmphex(qtest_readw(qts, SCL_IRQ(SCL_STATUS)), ==, 0x0004);
    g_assert_cmphex(qtest_readw(qts, ISP(ISP_FRM_CNT)), ==, 0x0101);
    qtest_clock_step(qts, 30 * FRAME);
    g_assert_cmphex(qtest_readw(qts, ISP(ISP_FRM_CNT)), ==, 0x1f1f);
    qtest_quit(qts);

    g_assert_true(g_file_set_contents(file, b, len, NULL));
    i6c_patch(file, vif, sizeof(vif), TIMER, none, sizeof(none));
    qts = i6c_load(file, VIDEO_ARGS, now);
    qtest_clock_step(qts, 200 * MS);
    g_assert_cmphex(qtest_readw(qts, VIF(VIF_RAW)), ==, 0x0003);
    qtest_quit(qts);
    g_free(file);
}

/*
 * The machine saved in @b, loaded in one whose clock is at @now: its timers
 * that were due before come late, as with a host that was busy
 */
static QTestState *load_late(const char *b, gsize len, int64_t now)
{
    QTestState *qts = qtest_init(VIDEO_ARGS " -incoming defer");
    g_autofree char *file = NULL, *uri = NULL;
    int fd = g_file_open_tmp("sigmastar-i6c-video-XXXXXX", &file, NULL);

    g_assert_cmpint(fd, >=, 0);
    close(fd);
    g_assert_true(g_file_set_contents(file, b, len, NULL));
    qtest_clock_set(qts, now);
    uri = g_strdup_printf("file:%s", file);
    qtest_qmp_assert_success(qts, "{ 'execute': 'migrate-incoming',"
                             " 'arguments': { 'uri': %s } }", uri);
    i6c_wait_status(qts, "query-status", "paused");
    qtest_qmp_assert_success(qts, "{ 'execute': 'cont' }");
    unlink(file);
    return qts;
}

/* Step to @t, clear what came until then, and give the VIF's sources */
static uint16_t vif_until(QTestState *qts, int64_t t)
{
    uint16_t raw;

    qtest_clock_set(qts, t);
    raw = qtest_readw(qts, VIF(VIF_RAW));
    clear_all(qts);
    return raw;
}

/*
 * The frame clock seen to late: the frames after that come when they would
 * have, and those missed altogether do not come in a burst
 */
static void test_late(void)
{
    const int64_t first = 100 * MS;             /* the first frame begins */
    QTestState *qts = video_start();
    g_autofree char *b = NULL, *file = NULL;
    int64_t t = first + FRAME;                  /* the second */
    gsize len;

    qtest_clock_set(qts, first + 30 * MS);
    g_assert_cmphex(qtest_readw(qts, VIF(VIF_RAW)), ==, 0x0003);
    g_assert_cmphex(qtest_readw(qts, ISP(ISP_FRM_CNT)), ==, 0x0101);
    clear_all(qts);
    file = i6c_save(qts);
    g_assert_true(g_file_get_contents(file, &b, &len, NULL));
    unlink(file);

    /* 10 ms late: its end and the next frame are on time */
    qts = load_late(b, len, t + 10 * MS);
    g_assert_cmphex(vif_until(qts, t + 11 * MS), ==, 0x0001);
    g_assert_cmphex(vif_until(qts, t + 26 * MS), ==, 0);
    g_assert_cmphex(vif_until(qts, t + 27 * MS), ==, 0x0002);
    g_assert_cmphex(vif_until(qts, t + 33 * MS), ==, 0);
    g_assert_cmphex(vif_until(qts, t + 34 * MS), ==, 0x0001);
    g_assert_cmphex(qtest_readw(qts, ISP(ISP_FRM_CNT)), ==, 0x0203);
    qtest_quit(qts);

    /* 32 ms late: the start and the end are not at once */
    qts = load_late(b, len, t + 32 * MS);
    g_assert_cmphex(vif_until(qts, t + 38 * MS), ==, 0x0001);
    g_assert_cmphex(vif_until(qts, t + 39 * MS), ==, 0x0003);
    g_assert_cmphex(vif_until(qts, t + 61 * MS), ==, 0x0002);
    g_assert_cmphex(vif_until(qts, t + 66 * MS), ==, 0);
    g_assert_cmphex(vif_until(qts, t + 67 * MS), ==, 0x0001);
    qtest_quit(qts);

    /* 100 frames and 10 ms late: one frame, then the next at its time */
    t += 100 * FRAME;
    qts = load_late(b, len, t + 10 * MS);
    g_assert_cmphex(vif_until(qts, t + 11 * MS), ==, 0x0001);
    g_assert_cmphex(qtest_readw(qts, ISP(ISP_FRM_CNT)), ==, 0x0102);
    g_assert_cmphex(vif_until(qts, t + 27 * MS), ==, 0x0002);
    g_assert_cmphex(vif_until(qts, t + 33 * MS), ==, 0);
    g_assert_cmphex(vif_until(qts, t + 34 * MS), ==, 0x0001);
    g_assert_cmphex(qtest_readw(qts, ISP(ISP_FRM_CNT)), ==, 0x0203);
    qtest_quit(qts);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);

    qtest_add_func("/sigmastar-i6c/video/frame", test_frame);
    qtest_add_func("/sigmastar-i6c/video/rate", test_rate);
    qtest_add_func("/sigmastar-i6c/video/gates", test_gates);
    qtest_add_func("/sigmastar-i6c/video/sensor_mask", test_sensor_mask);
    qtest_add_func("/sigmastar-i6c/video/ring_locks", test_ring_locks);
    qtest_add_func("/sigmastar-i6c/video/cmdq_trigger", test_cmdq_trigger);
    qtest_add_func("/sigmastar-i6c/video/output", test_output);
    qtest_add_func("/sigmastar-i6c/video/isp_idle", test_isp_idle);
    qtest_add_func("/sigmastar-i6c/video/isp_dma", test_isp_dma);
    qtest_add_func("/sigmastar-i6c/video/isp_dma_job", test_isp_dma_job);
    qtest_add_func("/sigmastar-i6c/video/isp_events", test_isp_events);
    qtest_add_func("/sigmastar-i6c/video/scl_mem", test_scl_mem);
    qtest_add_func("/sigmastar-i6c/video/scl_mem_port", test_scl_mem_port);
    qtest_add_func("/sigmastar-i6c/video/scl_mem_job", test_scl_mem_job);
    qtest_add_func("/sigmastar-i6c/video/scl_mem_migrate",
                   test_scl_mem_migrate);
    qtest_add_func("/sigmastar-i6c/video/scl_old_state",
                   test_scl_old_state);
    qtest_add_func("/sigmastar-i6c/video/frame_port", test_frame_port);
    qtest_add_func("/sigmastar-i6c/video/size_limit", test_size_limit);
    qtest_add_func("/sigmastar-i6c/video/narrow_object", test_narrow_object);
    qtest_add_func("/sigmastar-i6c/video/migrate", test_migrate);
    qtest_add_func("/sigmastar-i6c/video/late", test_late);
    qtest_add_func("/sigmastar-i6c/video/ring", test_ring);
    qtest_add_func("/sigmastar-i6c/video/narrow_chroma", test_narrow_chroma);
    qtest_add_func("/sigmastar-i6c/video/ring_flag", test_ring_flag);
    qtest_add_func("/sigmastar-i6c/video/statistics", test_statistics);
    qtest_add_func("/sigmastar-i6c/video/unmapped", test_unmapped);

    return g_test_run();
}
