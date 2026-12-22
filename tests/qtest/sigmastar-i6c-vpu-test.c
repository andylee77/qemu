/*
 * QTest testcase for the SigmaStar Infinity6C encoder's host interface
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

/*
 * The WAVE521 host registers at 0x1F34D000, taken through the vendor
 * driver's bring-up: the configuration words, the bus quiesce over FIO
 * (the status reads idle), the reset, the boot (INIT_VPU), the version
 * query and a register-path command, and the command ring's doorbell.
 *
 * Then pictures, with the MIU MMU off (MIU addresses are the DRAM's
 * offsets): the bridge's base, the ring of INIT_VPU's 0x16C, an AVC
 * instance of 96x64 with a GOP of 2, and ENC_PIC commands in the ring.
 * Each is coded into its bitstream buffer as H.264 Annex B (SPS, PPS and
 * an IDR slice, then a P slice, then an IDR again), its result block
 * written (the tag, success, the read and write pointers, the byte count,
 * the NAL type) and reason bit 8 raised on line 26 with the instance in
 * 0x1E8, until the host ends the interrupt. A second instance of 48x32
 * named a 96x64 source in another buffer is the cascade: it gets the
 * first instance's picture, scaled, and so it does when that picture is
 * 96x48 (its buffer's lines rounded up to 32). A command with no
 * bitstream buffer gets no picture.
 *
 * An HEVC instance (CREATE_INSTANCE's standard 1) is answered the same way
 * in H.265 Annex B: its first picture is an IDR (IDR_W_RADL) after the
 * VPS, SPS and PPS, its second a P picture (TRAIL_R) alone, and its
 * header-only ENC_PIC through the registers gives the VPS, SPS and PPS.
 * At 96x60 the size is not of whole 8x8 blocks, and it is still coded.
 */

#include "qemu/osdep.h"
#include "libqtest.h"

#define VPU(off)            (0x1F34D000 + (off))
#define VCPU_CUR_PC         0x004
#define FIO_CTRL            0x020
#define FIO_DATA            0x024
#define RESET_REQ           0x050
#define RESET_STATUS        0x054
#define REMAP_CORE_START    0x06c
#define BUSY_STATUS         0x070
#define RET_VPU_CONFIG0     0x098
#define RET_VPU_CONFIG1     0x09c
#define COMMAND             0x100
#define QUERY_OPTION        0x104
#define RET_SUCCESS         0x108
#define RET_FAIL_REASON     0x10c
#define RET_PRODUCT         0x120
#define RET_SEQ_OK          0x1dc
#define RING_RD             0x1f4
#define RING_WR             0x1f8
#define VINT_REASON_CLR     0x034
#define VINT_CLEAR          0x03c
#define VPU_INT_STS         0x044
#define VINT_ENABLE         0x048
#define VINT_REASON         0x04c
#define INST_INFO           0x110
#define INST_PIC_DONE       0x1e8

#define RIU                 0x1F000000
#define REG(bank, r)        (RIU + (bank) * 0x200 + (r) * 4)
#define INTC_IRQ_MASK(k)    REG(0x1009, 0x54 + (k) / 16)
#define SPI_IRQ(k)          (32 + (k))
#define VPU_LINE            26
#define BRIDGE_BASE         REG(0x162a, 0x06)

/* MIU addresses: the base at 16 MiB, buffers as offsets from it */
#define DRAM                0x20000000
#define BASE                0x01000000
#define RING                0x00100000
#define RESULT0             0x00200000
#define RESULT1             0x00200100
#define BS0                 0x00300000
#define BS1                 0x00340000
#define SRC                 0x02000000      /* not base-relative */
#define CASC                0x02800000
#define W                   96
#define H                   64

static uint32_t fio_read(QTestState *qts, uint32_t addr)
{
    qtest_writel(qts, VPU(FIO_CTRL), addr);
    g_assert_cmphex(qtest_readl(qts, VPU(FIO_CTRL)) & 0x80000000, !=, 0);
    return qtest_readl(qts, VPU(FIO_DATA));
}

static void fio_write(QTestState *qts, uint32_t addr, uint32_t data)
{
    qtest_writel(qts, VPU(FIO_DATA), data);
    qtest_writel(qts, VPU(FIO_CTRL), addr | 0x10000);
    g_assert_cmphex(qtest_readl(qts, VPU(FIO_CTRL)) & 0x80000000, !=, 0);
}

static void command(QTestState *qts, uint32_t cmd)
{
    qtest_writel(qts, VPU(BUSY_STATUS), 1);
    qtest_writel(qts, VPU(COMMAND), cmd);
    g_assert_cmphex(qtest_readl(qts, VPU(BUSY_STATUS)), ==, 0);
    g_assert_cmphex(qtest_readl(qts, VPU(RET_SUCCESS)), ==, 1);
    g_assert_cmphex(qtest_readl(qts, VPU(RET_FAIL_REASON)), ==, 0);
}

static void test_bring_up(void)
{
    QTestState *qts = qtest_init("-machine ssc377d");

    g_assert_cmphex(qtest_readl(qts, VPU(RET_VPU_CONFIG0)), ==, 0x004f0908);
    g_assert_cmphex(qtest_readl(qts, VPU(RET_VPU_CONFIG1)), ==, 0xc8e18003);
    g_assert_cmphex(qtest_readl(qts, VPU(VCPU_CUR_PC)), ==, 0);

    /* The backbone's bus quiesce, then the reset */
    fio_write(qts, 0x8e10, 7);
    g_assert_cmphex(fio_read(qts, 0x8e14), ==, 0x3f);
    g_assert_cmphex(fio_read(qts, 0x88f4), ==, 0x3f);
    g_assert_cmphex(fio_read(qts, 0x8e10), ==, 7);
    qtest_writel(qts, VPU(RESET_REQ), 0x0fffffff);
    g_assert_cmphex(qtest_readl(qts, VPU(RESET_STATUS)), ==, 0);
    qtest_writel(qts, VPU(RESET_REQ), 0);

    /* The boot: the core runs */
    qtest_writel(qts, VPU(BUSY_STATUS), 1);
    qtest_writel(qts, VPU(COMMAND), 1);
    qtest_writel(qts, VPU(REMAP_CORE_START), 1);
    g_assert_cmphex(qtest_readl(qts, VPU(BUSY_STATUS)), ==, 0);
    g_assert_cmphex(qtest_readl(qts, VPU(RET_SUCCESS)), ==, 1);
    g_assert_cmphex(qtest_readl(qts, VPU(VCPU_CUR_PC)), !=, 0);

    /* GET_VPU_INFO */
    qtest_writel(qts, VPU(QUERY_OPTION), 0);
    command(qts, 0x4000);
    g_assert_cmphex(qtest_readl(qts, VPU(RET_PRODUCT)), ==, 0x5210);

    /* CREATE_INSTANCE, then GetSeqInfo */
    command(qts, 0x8);
    qtest_writel(qts, VPU(QUERY_OPTION), 0x40);
    command(qts, 0x4000);
    g_assert_cmphex(qtest_readl(qts, VPU(RET_SEQ_OK)), ==, 1);

    /* The ring's doorbell is taken at once */
    qtest_writel(qts, VPU(RING_WR), 2);
    g_assert_cmphex(qtest_readl(qts, VPU(RING_RD)), ==, 2);
    qtest_quit(qts);
}

static void ring_cmd_std(QTestState *qts, int std, int slot, uint32_t inst,
                         uint32_t bs, uint32_t bs_size, uint32_t y,
                         uint32_t tag)
{
    uint64_t a = DRAM + BASE + RING + slot * 0x100;

    for (int i = 0; i < 0x100; i += 4) {
        qtest_writel(qts, a + i, 0);
    }
    qtest_writel(qts, a + 0x00, 0x100);               /* ENC_PIC */
    qtest_writel(qts, a + 0x10, std << 16 | inst);
    qtest_writel(qts, a + 0x18, bs);
    qtest_writel(qts, a + 0x1c, bs_size);
    qtest_writel(qts, a + 0x48, y);
    qtest_writel(qts, a + 0x4c, y + W * H);
    qtest_writel(qts, a + 0x54, W << 16 | W);
    qtest_writel(qts, a + 0xc0, tag);
}

static void ring_cmd(QTestState *qts, int slot, uint32_t inst,
                     uint32_t bs, uint32_t bs_size, uint32_t y, uint32_t tag)
{
    ring_cmd_std(qts, 3, slot, inst, bs, bs_size, y, tag);
}

/* Wait for the picture's interrupt; false if none comes */
static bool wait_done(QTestState *qts)
{
    for (int i = 0; i < 2000; i++) {
        if (qtest_readl(qts, VPU(VPU_INT_STS))) {
            return true;
        }
        g_usleep(5000);
    }
    return false;
}

/*
 * End the interrupt. With another picture in the queue its interrupt may
 * be up again before the next access, so nothing is read here
 */
static void ack_irq(QTestState *qts)
{
    qtest_writel(qts, VPU(INST_PIC_DONE), 0x00ffffff);
    qtest_writel(qts, VPU(VINT_REASON_CLR), 0x100);
    qtest_writel(qts, VPU(VINT_CLEAR), 1);
}

/* End the interrupt of the last picture queued: it stays down */
static void end_irq(QTestState *qts)
{
    ack_irq(qts);
    g_assert_cmphex(qtest_readl(qts, VPU(VPU_INT_STS)), ==, 0);
    g_assert_false(qtest_get_irq(qts, SPI_IRQ(VPU_LINE)));
}

/* The NAL unit types in @len bytes of Annex B at MIU @bs, in order */
static int nal_types(QTestState *qts, uint32_t bs, uint32_t len,
                     uint8_t *types, int max)
{
    g_autofree uint8_t *b = g_malloc(len);
    int n = 0;

    qtest_memread(qts, DRAM + BASE + bs, b, len);
    g_assert_cmphex(b[0] << 24 | b[1] << 16 | b[2] << 8 | b[3], ==, 1);
    for (uint32_t i = 0; i + 4 < len && n < max; i++) {
        if (!b[i] && !b[i + 1] && b[i + 2] == 1) {
            types[n++] = b[i + 3] & 0x1f;
            i += 2;
        }
    }
    return n;
}

/* Instance 0 of standard @std at W by @h; its source W by H all the same */
static QTestState *enc_start_std(int std, int h)
{
    QTestState *qts = qtest_init("-machine ssc377d");

    qtest_irq_intercept_in(qts, "/machine/gic");
    qtest_writew(qts, INTC_IRQ_MASK(VPU_LINE),
                 0xffff & ~(1 << (VPU_LINE % 16)));
    qtest_writew(qts, BRIDGE_BASE, BASE >> 20);
    g_assert_cmphex(qtest_readw(qts, BRIDGE_BASE), ==, BASE >> 20);

    /* The boot, the ring in its parameters */
    qtest_writel(qts, VPU(0x16c), RING);
    qtest_writel(qts, VPU(0x170), 0x1000);
    command(qts, 1);
    qtest_writel(qts, VPU(VINT_ENABLE), 0xbd40);

    /* Instance 0: CREATE_INSTANCE, then the size and the GOP */
    qtest_writel(qts, VPU(INST_INFO), std << 16);
    qtest_writel(qts, VPU(0x14c), RESULT0);
    qtest_writel(qts, VPU(0x150), 0x100);
    command(qts, 0x8);
    qtest_writel(qts, VPU(0x11c), h << 16 | W);
    qtest_writel(qts, VPU(0x150), 2);
    command(qts, 0x200);

    /* The source: a ramp in luma, grey chroma */
    for (int y = 0; y < H; y++) {
        uint8_t row[W];

        for (int x = 0; x < W; x++) {
            row[x] = 16 + x + y;
        }
        qtest_memwrite(qts, DRAM + SRC + y * W, row, W);
    }
    qtest_memset(qts, DRAM + SRC + W * H, 128, W * H / 2);
    return qts;
}

static QTestState *enc_start_h(int h)
{
    return enc_start_std(3, h);
}

static QTestState *enc_start(void)
{
    return enc_start_h(H);
}

static void check_picture(QTestState *qts, uint32_t result, uint32_t bs,
                          uint32_t tag, int nal, bool headers)
{
    uint64_t r = DRAM + BASE + result;
    uint32_t len;
    uint8_t types[8];
    int n;

    g_assert_true(wait_done(qts));
    g_assert_cmphex(qtest_readl(qts, VPU(VINT_REASON)) & 0x100, ==, 0x100);
    g_assert_true(qtest_get_irq(qts, SPI_IRQ(VPU_LINE)));
    g_assert_cmphex(qtest_readl(qts, r + 0x00), ==, tag);
    g_assert_cmphex(qtest_readl(qts, r + 0x04) & 0xff, ==, 0);
    g_assert_cmphex(qtest_readl(qts, r + 0x08), ==, 1);
    g_assert_cmphex(qtest_readl(qts, r + 0xdc), ==, 1);
    g_assert_cmphex(qtest_readl(qts, r + 0x5c), ==, nal);
    len = qtest_readl(qts, r + 0x4c);
    g_assert_cmpuint(len, >, 5);
    g_assert_cmphex(qtest_readl(qts, r + 0x14), ==, bs);
    g_assert_cmphex(qtest_readl(qts, r + 0x18), ==, bs + len);
    n = nal_types(qts, bs, len, types, ARRAY_SIZE(types));
    if (headers) {
        g_assert_cmpint(n, ==, 3);
        g_assert_cmpint(types[0], ==, 7);
        g_assert_cmpint(types[1], ==, 8);
        g_assert_cmpint(types[2], ==, nal);
    } else {
        g_assert_cmpint(n, ==, 1);
        g_assert_cmpint(types[0], ==, nal);
    }
}

static void test_pictures(void)
{
    QTestState *qts = enc_start();

    /* An IDR with its SPS and PPS */
    ring_cmd(qts, 0, 0, BS0, 0x10000, SRC, 0x51);
    qtest_writel(qts, VPU(RING_WR), 1);
    g_assert_cmphex(qtest_readl(qts, VPU(RING_RD)), ==, 1);
    check_picture(qts, RESULT0, BS0, 0x51, 5, true);
    g_assert_cmphex(qtest_readl(qts, VPU(INST_PIC_DONE)), ==, 0x01ffff00);

    /* A P picture waits for the interrupt's end */
    ring_cmd(qts, 1, 0, BS0 + 0x1000, 0x10000, SRC, 0x52);
    qtest_writel(qts, VPU(RING_WR), 2);
    g_usleep(100000);
    g_assert_cmphex(qtest_readl(qts, DRAM + BASE + RESULT0), ==, 0x51);
    ack_irq(qts);
    check_picture(qts, RESULT0, BS0 + 0x1000, 0x52, 1, false);
    end_irq(qts);

    /* The GOP of 2: an IDR again */
    ring_cmd(qts, 2, 0, BS0 + 0x2000, 0x10000, SRC, 0x53);
    qtest_writel(qts, VPU(RING_WR), 3);
    check_picture(qts, RESULT0, BS0 + 0x2000, 0x53, 5, true);
    end_irq(qts);

    /* No bitstream buffer: no picture */
    ring_cmd(qts, 3, 0, 0xc0100000, 0, SRC, 0x54);
    qtest_writel(qts, VPU(RING_WR), 4);
    g_assert_true(wait_done(qts));
    g_assert_cmphex(qtest_readl(qts, DRAM + BASE + RESULT0), ==, 0x54);
    g_assert_cmphex(qtest_readl(qts, DRAM + BASE + RESULT0 + 0x4c), ==, 0);
    end_irq(qts);

    /* The stream goes on with a P picture */
    ring_cmd(qts, 4, 0, BS0 + 0x3000, 0x10000, SRC, 0x55);
    qtest_writel(qts, VPU(RING_WR), 5);
    check_picture(qts, RESULT0, BS0 + 0x3000, 0x55, 1, false);
    end_irq(qts);
    qtest_quit(qts);
}

static void cascade(int h)
{
    QTestState *qts = enc_start_h(h);
    uint8_t row[W];

    /* Instance 1: 48x32, its source a 96x64 frame in its own buffer */
    qtest_writel(qts, VPU(INST_INFO), 0x30001);
    qtest_writel(qts, VPU(0x14c), RESULT1);
    qtest_writel(qts, VPU(0x150), 0x100);
    command(qts, 0x8);
    qtest_writel(qts, VPU(0x11c), (H / 2) << 16 | W / 2);
    qtest_writel(qts, VPU(0x150), 25);
    command(qts, 0x200);

    ring_cmd(qts, 0, 0, BS0, 0x10000, SRC, 0x61);
    ring_cmd(qts, 1, 1, BS1, 0x10000, CASC, 0x62);
    qtest_writel(qts, VPU(RING_WR), 2);
    check_picture(qts, RESULT0, BS0, 0x61, 5, true);
    ack_irq(qts);
    check_picture(qts, RESULT1, BS1, 0x62, 5, true);
    g_assert_cmphex(qtest_readl(qts, VPU(INST_PIC_DONE)), ==, 0x01ffff01);
    end_irq(qts);

    /* The cascade's buffer holds instance 0's picture */
    qtest_memread(qts, DRAM + CASC + 10 * W, row, W);
    g_assert_cmpuint(row[0], ==, 16 + 10);
    g_assert_cmpuint(row[W - 1], ==, 16 + W - 1 + 10);
    qtest_quit(qts);
}

static void test_cascade(void)
{
    cascade(H);
}

/*
 * The first picture's lines not a multiple of 32: the cascade's buffer
 * has them rounded up, and still gets that picture
 */
static void test_cascade_aligned(void)
{
    cascade(H - 16);
}

/* The H.265 NAL unit types in @len bytes of Annex B at MIU @bs, in order */
static int hevc_nal_types(QTestState *qts, uint32_t bs, uint32_t len,
                          uint8_t *types, int max)
{
    g_autofree uint8_t *b = g_malloc(len);
    int n = 0;

    qtest_memread(qts, DRAM + BASE + bs, b, len);
    g_assert_cmphex(b[0] << 24 | b[1] << 16 | b[2] << 8 | b[3], ==, 1);
    for (uint32_t i = 0; i + 5 < len && n < max; i++) {
        if (!b[i] && !b[i + 1] && b[i + 2] == 1) {
            types[n++] = b[i + 3] >> 1 & 0x3f;
            i += 2;
        }
    }
    return n;
}

/* A done H.265 picture: its result block, and its NAL units' types */
static int hevc_picture(QTestState *qts, uint32_t bs, uint32_t tag, int nal,
                        uint8_t *types, int max)
{
    uint64_t r = DRAM + BASE + RESULT0;
    uint32_t len;

    g_assert_true(wait_done(qts));
    g_assert_cmphex(qtest_readl(qts, VPU(VINT_REASON)) & 0x100, ==, 0x100);
    g_assert_true(qtest_get_irq(qts, SPI_IRQ(VPU_LINE)));
    g_assert_cmphex(qtest_readl(qts, VPU(INST_PIC_DONE)), ==, 0x01ffff00);
    g_assert_cmphex(qtest_readl(qts, r + 0x00), ==, tag);
    g_assert_cmphex(qtest_readl(qts, r + 0x08), ==, 1);
    g_assert_cmphex(qtest_readl(qts, r + 0xdc), ==, 1);
    g_assert_cmphex(qtest_readl(qts, r + 0x5c), ==, nal);
    len = qtest_readl(qts, r + 0x4c);
    g_assert_cmpuint(len, >, 6);
    g_assert_cmphex(qtest_readl(qts, r + 0x14), ==, bs);
    g_assert_cmphex(qtest_readl(qts, r + 0x18), ==, bs + len);
    return hevc_nal_types(qts, bs, len, types, max);
}

static void hevc(int h)
{
    QTestState *qts = enc_start_std(1, h);
    uint8_t types[8];
    int n;

    /* The header-only ENC_PIC: VPS, SPS and PPS */
    qtest_writel(qts, VPU(INST_INFO), 0x10000);
    qtest_writel(qts, VPU(0x118), BS1);
    qtest_writel(qts, VPU(0x11c), 0x1000);
    command(qts, 0x100);
    g_assert_cmphex(qtest_readl(qts, VPU(0x12c)), ==, 0xfffffffd);
    n = hevc_nal_types(qts, BS1, qtest_readl(qts, VPU(0x14c)), types,
                       ARRAY_SIZE(types));
    g_assert_cmpint(n, ==, 3);
    g_assert_cmpint(types[0], ==, 32);
    g_assert_cmpint(types[1], ==, 33);
    g_assert_cmpint(types[2], ==, 34);

    /* An IDR after the VPS, SPS and PPS */
    ring_cmd_std(qts, 1, 0, 0, BS0, 0x10000, SRC, 0x71);
    qtest_writel(qts, VPU(RING_WR), 1);
    n = hevc_picture(qts, BS0, 0x71, 19, types, ARRAY_SIZE(types));
    g_assert_cmpint(n, ==, 4);
    g_assert_cmpint(types[0], ==, 32);
    g_assert_cmpint(types[1], ==, 33);
    g_assert_cmpint(types[2], ==, 34);
    g_assert_cmpint(types[3], ==, 19);
    end_irq(qts);

    /* Then a P picture alone */
    ring_cmd_std(qts, 1, 1, 0, BS0 + 0x1000, 0x10000, SRC, 0x72);
    qtest_writel(qts, VPU(RING_WR), 2);
    n = hevc_picture(qts, BS0 + 0x1000, 0x72, 1, types, ARRAY_SIZE(types));
    g_assert_cmpint(n, ==, 1);
    g_assert_cmpint(types[0], ==, 1);
    end_irq(qts);
    qtest_quit(qts);
}

static void test_hevc(void)
{
    hevc(H);
}

/* A size not of whole 8x8 blocks */
static void test_hevc_crop(void)
{
    hevc(H - 4);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);

    qtest_add_func("/sigmastar-i6c/vpu/bring_up", test_bring_up);
    qtest_add_func("/sigmastar-i6c/vpu/pictures", test_pictures);
    qtest_add_func("/sigmastar-i6c/vpu/cascade", test_cascade);
    qtest_add_func("/sigmastar-i6c/vpu/cascade_aligned",
                   test_cascade_aligned);
    qtest_add_func("/sigmastar-i6c/vpu/hevc", test_hevc);
    qtest_add_func("/sigmastar-i6c/vpu/hevc_crop", test_hevc_crop);

    return g_test_run();
}
