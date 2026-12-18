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
 */

#include "qemu/osdep.h"
#include "libqtest.h"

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
#define SCL_CLEAR           0x40
#define SCL_MASK            0x43
#define SCL_STATUS          0x49

#define CMDQ(r)             REG(0x1120, (r))
#define DRAM                0x20000000
#define RING_MIU            0x00100000
#define JOB                 0x121E
#define FENCE               0x58

#define MS                  1000000LL
#define FRAME               33333333LL      /* 30 frames a second */

static QTestState *video_start(void)
{
    QTestState *qts = qtest_init("-machine ssc377d "
                                 "-device image-sensor,model=gc4653,"
                                 "bus=i2c1");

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

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);

    qtest_add_func("/sigmastar-i6c/video/frame", test_frame);
    qtest_add_func("/sigmastar-i6c/video/rate", test_rate);
    qtest_add_func("/sigmastar-i6c/video/gates", test_gates);
    qtest_add_func("/sigmastar-i6c/video/cmdq_trigger", test_cmdq_trigger);

    return g_test_run();
}
