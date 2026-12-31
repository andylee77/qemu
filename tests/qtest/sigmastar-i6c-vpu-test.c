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
 * 0x1E8, until the host ends the interrupt. A command with no bitstream
 * buffer gets no picture.
 *
 * A second instance of 48x32 whose command names the first as the one it
 * is cascaded from (0x144 bits 31:24) codes the first one's picture,
 * scaled: the stream is byte for byte that of the same instance given the
 * first one's buffer. One that names none codes its own buffer, whatever
 * its size. Neither buffer is written.
 *
 * An HEVC instance (CREATE_INSTANCE's standard 1) is answered the same way
 * in H.265 Annex B: its first picture is an IDR (IDR_W_RADL) after the
 * VPS, SPS and PPS, its second a P picture (TRAIL_R) alone, and its
 * header-only ENC_PIC through the registers gives the VPS, SPS and PPS.
 * At 96x60 the size is not of whole 8x8 blocks: it is still coded, and the
 * SPS's conformance window has the 4 lines to cut.
 *
 * Built with libavcodec, an IDR and a P picture of each standard are
 * decoded, at 96x64 and at 96x60, and compared with their sources.
 */

#include "qemu/osdep.h"
#include <math.h>
#ifdef HAVE_LIBAVCODEC
#include <libavcodec/avcodec.h>
#endif
#include "libqtest.h"
#include "sigmastar-i6c-migrate.h"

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
#define NO_CASCADE          0xffff0000      /* 0x144: from none, to none */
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

    /* No ring given: nothing is taken */
    qtest_writel(qts, VPU(RING_WR), 2);
    g_assert_cmphex(qtest_readl(qts, VPU(RING_RD)), ==, 0);

    /* The ring's doorbell is taken at once; commands of 0 do nothing */
    qtest_writel(qts, VPU(0x170), 0x1000);
    command(qts, 1);
    qtest_writel(qts, VPU(RING_WR), 2);
    g_assert_cmphex(qtest_readl(qts, VPU(RING_RD)), ==, 2);
    g_assert_cmphex(qtest_readl(qts, VPU(VPU_INT_STS)), ==, 0);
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
    qtest_writel(qts, a + 0x44, NO_CASCADE | slot);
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
static void enc_bring_up(QTestState *qts, int std, int h)
{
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

}

static QTestState *enc_start_std(int std, int h)
{
    QTestState *qts = qtest_init("-machine ssc377d");

    qtest_irq_intercept_in(qts, "/machine/gic");
    enc_bring_up(qts, std, h);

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

/* A done picture: its result block and its stream, but not the line */
static void check_picture_regs(QTestState *qts, uint32_t result, uint32_t bs,
                               uint32_t tag, int nal, bool headers)
{
    uint64_t r = DRAM + BASE + result;
    uint32_t len;
    uint8_t types[8];
    int n;

    g_assert_true(wait_done(qts));
    g_assert_cmphex(qtest_readl(qts, VPU(VINT_REASON)) & 0x100, ==, 0x100);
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

static void check_picture(QTestState *qts, uint32_t result, uint32_t bs,
                          uint32_t tag, int nal, bool headers)
{
    check_picture_regs(qts, result, bs, tag, nal, headers);
    g_assert_true(qtest_get_irq(qts, SPI_IRQ(VPU_LINE)));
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

/*
 * A full ring: 15 commands, then 15 more with none of the first ended.
 * The device holds 16 and the one in the core, so the read index stops at
 * the first slot it has not taken, goes on as pictures end, and every
 * command is answered, in order
 */
static void test_full_ring(void)
{
    QTestState *qts = enc_start();
    uint32_t rd = 0;
    int slot = 0, sent = 0;

    for (int done = 0; done < 30; done++) {
        /* As the driver: a slot is written while the ring is not full */
        for (;;) {
            rd = qtest_readl(qts, VPU(RING_RD));
            if (sent == 30 || (slot + 1) % 16 == rd) {
                break;
            }
            ring_cmd(qts, slot, 0, BS0 + slot * 0x1000, 0x1000, SRC,
                     0x100 + sent++);
            slot = (slot + 1) % 16;
            qtest_writel(qts, VPU(RING_WR), slot);
        }
        if (!done) {
            /* All 30 are sent now: 17 taken, 13 waiting in the ring */
            g_assert_cmpint(sent, ==, 30);
            g_assert_cmpuint(rd, ==, 17 % 16);
        }
        g_assert_true(wait_done(qts));
        g_assert_cmphex(qtest_readl(qts, DRAM + BASE + RESULT0), ==,
                        0x100 + done);
        g_assert_cmpuint(qtest_readl(qts, DRAM + BASE + RESULT0 + 0x4c), >,
                         0);
        ack_irq(qts);
    }
    g_assert_cmphex(qtest_readl(qts, VPU(RING_RD)), ==, 30 % 16);
    g_usleep(100000);
    g_assert_cmphex(qtest_readl(qts, VPU(VPU_INT_STS)), ==, 0);
    qtest_quit(qts);
}

/* A picture of noise, which keeps the core busy for a while */
#define BIG_W               1920
#define BIG_H               1088
#define BIG_BS              0x00800000
#define BIG_BS_SIZE         0x00800000

/* Instance 0 at that size */
static void big_size(QTestState *qts)
{
    qtest_writel(qts, VPU(INST_INFO), 3 << 16);
    qtest_writel(qts, VPU(0x11c), BIG_H << 16 | BIG_W);
    qtest_writel(qts, VPU(0x150), 25);
    command(qts, 0x200);
}

static QTestState *enc_start_big(void)
{
    QTestState *qts = enc_start();
    size_t n = BIG_W * BIG_H * 3 / 2;
    g_autofree uint8_t *noise = g_malloc(n);
    GRand *rand = g_rand_new_with_seed(1);

    for (size_t i = 0; i < n; i++) {
        noise[i] = g_rand_int(rand) >> 24;
    }
    g_rand_free(rand);
    qtest_bufwrite(qts, DRAM + SRC, noise, n);
    big_size(qts);
    return qts;
}

static void ring_cmd_big(QTestState *qts, int slot, uint32_t tag)
{
    uint64_t a = DRAM + BASE + RING + slot * 0x100;

    ring_cmd(qts, slot, 0, BIG_BS, BIG_BS_SIZE, SRC, tag);
    qtest_writel(qts, a + 0x4c, SRC + BIG_W * BIG_H);
    qtest_writel(qts, a + 0x54, BIG_W << 16 | BIG_W);
}

/*
 * Saved while a picture is in the core and another waits in the queue: the
 * first is done before the save, the second after the load, an IDR as the
 * coder's reference is not saved
 */
static void test_migrate(void)
{
    QTestState *qts = enc_start_big();
    char *file;

    ring_cmd_big(qts, 0, 0x81);
    ring_cmd_big(qts, 1, 0x82);
    qtest_writel(qts, VPU(RING_WR), 2);
    qtest_qmp_assert_success(qts, "{ 'execute': 'stop' }");
    file = i6c_save(qts);
    qts = i6c_load(file, "-machine ssc377d", 0);
    g_free(file);
    qtest_irq_intercept_in(qts, "/machine/gic");

    check_picture_regs(qts, RESULT0, BIG_BS, 0x81, 5, true);
    ack_irq(qts);
    check_picture(qts, RESULT0, BIG_BS, 0x82, 5, true);
    end_irq(qts);
    ring_cmd_big(qts, 2, 0x83);
    qtest_writel(qts, VPU(RING_WR), 3);
    check_picture(qts, RESULT0, BIG_BS, 0x83, 1, false);
    end_irq(qts);
    qtest_quit(qts);
}

/* A state no machine saves is refused, and not used */
static void test_bad_state(void)
{
    /* pc 0x1000 | ring | ring_size | queue[16][64] | q_head | queued | inst */
    static const uint8_t at[] = {
        0x00, 0x00, 0x10, 0x00, 0x00, 0x10, 0x00, 0x00, 0x00, 0x00, 0x10, 0x00,
    };
    /*
     * an instance: used (a byte), std, result (64 bits), result_size, width,
     * height, gop, target, qp
     */
    enum { Q = sizeof(at) + 16 * 256, INST = Q + 8, SIZE = INST + 17 };
    static const struct {
        size_t off;
        uint8_t be32[4];
    } bad[] = {
        { Q, { 0x00, 0x10, 0x00, 0x00 } },          /* q_head */
        { Q, { 0, 0, 0, 16 } },
        { Q + 4, { 0, 0, 0, 17 } },                 /* queued */
        { SIZE, { 0, 0, 0, 8 } },          /* width */
        { SIZE, { 0, 0, 0x20, 0x02 } },
        { SIZE, { 0, 0, 0, 0 } },          /* and a height */
        { SIZE + 4, { 0, 0, 0, 65 } },         /* height */
        { SIZE + 4, { 0, 0, 0, 0 } },
        { SIZE + 16, { 0, 0, 0, 52 } },
        { SIZE + 16, { 0xff, 0xff, 0xff, 0xff } },
    };
    QTestState *qts = enc_start();
    char *file = i6c_save(qts);

    for (int i = 0; i < ARRAY_SIZE(bad); i++) {
        g_autofree char *b = NULL;
        gsize len;

        g_assert_true(g_file_get_contents(file, &b, &len, NULL));
        i6c_patch(file, at, sizeof(at), bad[i].off, bad[i].be32, 4);
        i6c_load_fails(file, "-machine ssc377d");
        g_assert_true(g_file_set_contents(file, b, len, NULL));
    }
    qts = i6c_load(file, "-machine ssc377d", 0);
    g_free(file);
    qtest_quit(qts);
}

/*
 * A reset while a picture is in the core: it is dropped, with no interrupt
 * and nothing written, and the next bring-up's first picture is coded
 */
static void test_reset(void)
{
    QTestState *qts = enc_start_big();

    for (int i = 0; i < 3; i++) {
        if (i) {
            enc_bring_up(qts, 3, H);
            big_size(qts);
        }
        qtest_writel(qts, DRAM + BASE + BIG_BS, 0xaaaaaaaa);
        ring_cmd_big(qts, 0, 0x90);
        qtest_writel(qts, VPU(RING_WR), 1);
        qtest_system_reset(qts);
        g_assert_cmphex(qtest_readl(qts, VPU(RING_RD)), ==, 0);
        g_assert_cmphex(qtest_readl(qts, VPU(VPU_INT_STS)), ==, 0);

        /* This picture waits for the dropped one's worker */
        enc_bring_up(qts, 3, H);
        ring_cmd(qts, 0, 0, BS0, 0x10000, SRC, 0x91);
        qtest_writel(qts, VPU(RING_WR), 1);
        check_picture(qts, RESULT0, BS0, 0x91, 5, true);
        end_irq(qts);
        g_assert_cmphex(qtest_readl(qts, DRAM + BASE + BIG_BS), ==,
                        0xaaaaaaaa);
        qtest_system_reset(qts);
    }
    qtest_quit(qts);
}

/* The times a picture was coded, from the trace events in @log */
static int passes(const char *log)
{
    g_autofree char *text = NULL;
    int n = 0;

    if (g_file_get_contents(log, &text, NULL, NULL)) {
        for (char *p = text; (p = strstr(p, "sstar_vpu_pass ")); p++) {
            n++;
        }
    }
    return n;
}

/*
 * A picture too big for its buffer by far takes five passes. One that a
 * reset or the end of its instance drops after the first ends with the
 * pass it is in: at most one more, and the next picture's own
 */
static void test_dropped(void)
{
    QTestState *qts = enc_start_big();
    g_autofree char *log = NULL, *cmd = NULL, *help = NULL;
    int fd = g_file_open_tmp("sigmastar-i6c-vpu-XXXXXX", &log, NULL), slot = 0;

    g_assert_cmpint(fd, >=, 0);
    close(fd);
    cmd = g_strdup_printf("logfile %s", log);
    g_free(qtest_hmp(qts, "%s", cmd));
    help = qtest_hmp(qts, "log trace:sstar_vpu_pass");
    if (*help) {
        g_test_skip("this build's trace events do not go to the log");
        goto out;
    }

    for (int i = 0; i < 2; i++) {
        int n = passes(log);

        ring_cmd_big(qts, slot, 0xd0);
        qtest_writel(qts, DRAM + BASE + RING + slot * 0x100 + 0x1c, 100);
        slot++;
        qtest_writel(qts, VPU(RING_WR), slot);
        for (int k = 0; passes(log) == n; k++) {
            g_assert_cmpint(k, <, 12000);
            g_usleep(5000);
        }

        if (i) {
            qtest_writel(qts, VPU(INST_INFO), 3 << 16);
            command(qts, 0x20);                     /* DESTROY_INSTANCE */
        } else {
            qtest_system_reset(qts);
            slot = 0;
        }
        n = passes(log);
        enc_bring_up(qts, 3, H);
        ring_cmd(qts, slot, 0, BS0, 0x10000, SRC, 0xd1);
        slot++;
        qtest_writel(qts, VPU(RING_WR), slot);
        check_picture(qts, RESULT0, BS0, 0xd1, 5, true);
        end_irq(qts);
        g_assert_cmpint(passes(log), <=, n + 2);
        big_size(qts);
    }
out:
    qtest_quit(qts);
    unlink(log);
}

/*
 * An instance destroyed, or made anew, while its picture is in the core:
 * the picture is dropped, with no interrupt and nothing written, and the
 * instance that takes the number codes its own
 */
static void test_recreate(void)
{
    QTestState *qts = enc_start_big();
    int slot = 0;

    for (int i = 0; i < 4; i++) {
        qtest_writel(qts, DRAM + BASE + BIG_BS, 0xaaaaaaaa);
        ring_cmd_big(qts, slot, 0xa0);
        slot++;
        qtest_writel(qts, VPU(RING_WR), slot);
        if (i & 1) {
            qtest_writel(qts, VPU(INST_INFO), 3 << 16);
            command(qts, 0x20);
        }
        enc_bring_up(qts, 3, H);
        ring_cmd(qts, slot, 0, BS0, 0x10000, SRC, 0xb0 + i);
        slot++;
        qtest_writel(qts, VPU(RING_WR), slot);
        check_picture(qts, RESULT0, BS0, 0xb0 + i, 5, true);
        end_irq(qts);
        g_assert_cmphex(qtest_readl(qts, DRAM + BASE + BIG_BS), ==,
                        0xaaaaaaaa);
        ring_cmd(qts, slot, 0, BS0, 0x10000, SRC, 0xc0 + i);
        slot++;
        qtest_writel(qts, VPU(RING_WR), slot);
        check_picture(qts, RESULT0, BS0, 0xc0 + i, 1, false);
        end_irq(qts);
        big_size(qts);
    }
    qtest_quit(qts);
}

/* Instance 1: AVC, 48x32 */
static void second_instance(QTestState *qts)
{
    qtest_writel(qts, VPU(INST_INFO), 0x30001);
    qtest_writel(qts, VPU(0x14c), RESULT1);
    qtest_writel(qts, VPU(0x150), 0x100);
    command(qts, 0x8);
    qtest_writel(qts, VPU(0x11c), (H / 2) << 16 | W / 2);
    qtest_writel(qts, VPU(0x150), 25);
    command(qts, 0x200);
}

/* 0x144's cascade of the command in @slot: from instance @prev to @next */
static void link_cmd(QTestState *qts, int slot, uint8_t prev, uint8_t next)
{
    qtest_writel(qts, DRAM + BASE + RING + slot * 0x100 + 0x44,
                 (uint32_t)prev << 24 | next << 16 | slot);
}

/*
 * The first picture's stream of instance 1, whose source is at @src and
 * which is cascaded from instance @prev, behind a picture of instance 0
 * that goes on to @next (behind none if @first is false)
 */
static uint32_t second_stream(int h, bool first, uint8_t next, uint8_t prev,
                              uint32_t src, uint8_t *out, uint32_t max)
{
    QTestState *qts = enc_start_h(h);
    g_autofree uint8_t *before = g_malloc(W * H * 3 / 2);
    g_autofree uint8_t *after = g_malloc(W * H * 3 / 2);
    uint32_t len;
    int slot = 0;

    /* The second buffer, of the first's size: a flat dark grey */
    qtest_memset(qts, DRAM + CASC, 40, W * H);
    qtest_memset(qts, DRAM + CASC + W * H, 128, W * H / 2);
    qtest_memread(qts, DRAM + CASC, before, W * H * 3 / 2);
    second_instance(qts);

    if (first) {
        ring_cmd(qts, slot, 0, BS0, 0x10000, SRC, 0x61);
        link_cmd(qts, slot++, 0xff, next);
    }
    ring_cmd(qts, slot, 1, BS1, 0x10000, src, 0x62);
    link_cmd(qts, slot++, prev, 0xff);
    qtest_writel(qts, VPU(RING_WR), slot);
    if (first) {
        check_picture(qts, RESULT0, BS0, 0x61, 5, true);
        ack_irq(qts);
    }
    g_assert_true(wait_done(qts));
    g_assert_cmphex(qtest_readl(qts, VPU(INST_PIC_DONE)), ==, 0x01ffff01);
    len = qtest_readl(qts, DRAM + BASE + RESULT1 + 0x4c);
    g_assert_cmpuint(len, <=, max);
    if (len) {
        check_picture(qts, RESULT1, BS1, 0x62, 5, true);
    }
    qtest_memread(qts, DRAM + BASE + BS1, out, len);
    end_irq(qts);

    qtest_memread(qts, DRAM + CASC, after, W * H * 3 / 2);
    g_assert_cmpmem(after, W * H * 3 / 2, before, W * H * 3 / 2);
    qtest_quit(qts);
    return len;
}

/* The second stream of a cascade is the first instance's picture */
static void test_cascade(void)
{
    uint8_t casc[4096], want[4096];
    uint32_t len = second_stream(H, true, 1, 0, CASC, casc, sizeof(casc));
    uint32_t n = second_stream(H, false, 0xff, 0xff, SRC, want, sizeof(want));

    g_assert_cmpmem(casc, len, want, n);

    /* Before the first instance has a picture there is none */
    g_assert_cmpuint(second_stream(H, false, 0xff, 0, CASC, casc,
                                   sizeof(casc)), ==, 0);
}

/*
 * Two instances with a source each of one size, no cascade: the second's
 * stream is its own source's, and the same where the first's picture is
 * shorter by less than 32 lines
 */
static void test_two_sources(void)
{
    uint8_t own[4096], want[4096], casc[4096];
    uint32_t len = second_stream(H, true, 0xff, 0xff, CASC, own, sizeof(own));
    uint32_t n = second_stream(H, false, 0xff, 0xff, CASC, want,
                               sizeof(want));
    uint32_t c = second_stream(H, true, 1, 0, CASC, casc, sizeof(casc));

    g_assert_cmpmem(own, len, want, n);
    g_assert_false(len == c && !memcmp(own, casc, len));
    len = second_stream(H - 16, true, 0xff, 0xff, CASC, own, sizeof(own));
    g_assert_cmpmem(own, len, want, n);
}

/* The scaler's output ports, and what makes frames for them */
#define PORT(p, r)          REG(0x1253 + (p), (r))
#define RING_MARK           0x8000      /* reg 0x00: the port is the ring */
#define RING_LINES          16
#define FRAME_NS            33333333LL

/* Port @p at W by H, its luma and chroma at @y and @c; block 2 at @end */
static void scl_port(QTestState *qts, int p, uint16_t ctrl, uint32_t y,
                     uint32_t c, uint32_t end)
{
    uint32_t addr[] = { y, c, end };

    for (int k = 0; k < 3; k++) {
        int r = k * 0x20;

        qtest_writew(qts, PORT(p, r + 0x02), W / 16);
        qtest_writew(qts, PORT(p, r + 0x03), k ? H / 2 : H);
        qtest_writew(qts, PORT(p, r + 0x05), W);
        qtest_writew(qts, PORT(p, r + 0x06), addr[k] >> 4 & 0xffff);
        qtest_writew(qts, PORT(p, r + 0x07), addr[k] >> 20);
        qtest_writew(qts, PORT(p, r + 0x00), k < 2 ? ctrl : 0);
    }
}

/* The scaler's ring at SRC, @lines deep */
static void scl_ring(QTestState *qts, int lines)
{
    scl_port(qts, 0, RING_MARK | 0x11, SRC, SRC + W * lines,
             SRC + W * lines * 3 / 2);
}

static QTestState *scl_start(void)
{
    QTestState *qts = qtest_init("-machine ssc377d "
                                 "-device image-sensor,model=gc4653,bus=i2c1");

    qtest_irq_intercept_in(qts, "/machine/gic");
    enc_bring_up(qts, 3, H);
    qtest_writew(qts, REG(0x1308, 0x00), 0x8000);       /* the VIF */
    qtest_writew(qts, REG(0x1302, 0x00), 1);            /* the ISP */
    qtest_writew(qts, REG(0x1302, 0x03), 1);
    return qts;
}

/* The first picture's stream, from the source at SRC */
static uint32_t src_stream(QTestState *qts, uint8_t *out, uint32_t max)
{
    uint32_t len;

    ring_cmd(qts, 0, 0, BS0, 0x10000, SRC, 0x31);
    qtest_writel(qts, VPU(RING_WR), 1);
    check_picture(qts, RESULT0, BS0, 0x31, 5, true);
    len = qtest_readl(qts, DRAM + BASE + RESULT0 + 0x4c);
    g_assert_cmpuint(len, <=, max);
    qtest_memread(qts, DRAM + BASE + BS0, out, len);
    end_irq(qts);
    qtest_quit(qts);
    return len;
}

/*
 * The scaler's ring as the source: the frame reaches the encoder whole,
 * from a ring of 16 lines too, and after a job has cleared the enables. The
 * stream is a frame port's of that frame
 */
static void test_ring_source(void)
{
    static const int lines[] = { H, RING_LINES };
    uint8_t want[8192], got[8192];
    QTestState *qts = scl_start();
    uint32_t len, n;

    scl_port(qts, 0, 0x11, SRC, SRC + W * H, 0);
    qtest_clock_step(qts, 101000000 + FRAME_NS);
    len = src_stream(qts, want, sizeof(want));
    for (int i = 0; i < ARRAY_SIZE(lines); i++) {
        qts = scl_start();
        scl_ring(qts, lines[i]);
        qtest_clock_step(qts, 101000000 + FRAME_NS);
        qtest_writew(qts, PORT(0, 0x00), RING_MARK);
        qtest_writew(qts, PORT(0, 0x20), RING_MARK);
        n = src_stream(qts, got, sizeof(got));
        g_assert_cmpmem(got, n, want, len);
    }
}

/* What becomes of the ring at SRC before the guest's picture is there */
enum { NO_RING, RING_IDLE, RING_OFF, RING_TO_FRAME, RING_MOVED, RING_RESET,
       RING_WAYS };

static uint32_t own_stream(int way, int lines, uint8_t *out, uint32_t max)
{
    QTestState *qts = scl_start();

    if (way != NO_RING) {
        scl_ring(qts, lines);
    }
    qtest_clock_step(qts, 101000000 + FRAME_NS);
    switch (way) {
    case RING_IDLE:
        /* a job without a buffer: the enables go, the ring's mark stays */
        qtest_writew(qts, PORT(0, 0x00), RING_MARK);
        qtest_writew(qts, PORT(0, 0x20), RING_MARK);
        break;
    case RING_OFF:
        qtest_writew(qts, PORT(0, 0x00), 0);
        qtest_writew(qts, PORT(0, 0x20), 0);
        break;
    case RING_TO_FRAME:
        scl_port(qts, 0, 0x11, SRC, SRC + W * H, 0);
        qtest_clock_step(qts, FRAME_NS);
        qtest_writew(qts, PORT(0, 0x00), 0);
        qtest_writew(qts, PORT(0, 0x20), 0);
        break;
    case RING_MOVED:
        scl_port(qts, 0, RING_MARK | 0x11, CASC, CASC + W * lines, 0);
        break;
    case RING_RESET:
        qtest_system_reset(qts);
        enc_bring_up(qts, 3, H);
        break;
    }
    qtest_clock_step(qts, FRAME_NS);
    qtest_memset(qts, DRAM + SRC, 200, W * H);
    qtest_memset(qts, DRAM + SRC + W * H, 128, W * H / 2);
    return src_stream(qts, out, max);
}

/*
 * The guest's own picture where the scaler's ring once was is coded as it
 * is in memory, whatever became of the ring
 */
static void test_ring_gone(void)
{
    uint8_t want[8192], got[8192];
    uint32_t len = own_stream(NO_RING, H, want, sizeof(want));

    for (int way = NO_RING + 1; way < RING_WAYS; way++) {
        for (int lines = RING_LINES; lines <= H; lines += H - RING_LINES) {
            uint32_t n = own_stream(way, lines, got, sizeof(got));

            g_test_message("way %d, %d lines: %u bytes", way, lines, n);
            g_assert_cmpmem(got, n, want, len);
        }
    }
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

/* The RBSP bits of a NAL unit, the escapes taken out */
typedef struct Rbsp {
    uint8_t b[256];
    unsigned n, pos;
} Rbsp;

static uint32_t rbsp_bits(Rbsp *r, unsigned n)
{
    uint32_t v = 0;

    while (n--) {
        g_assert_cmpuint(r->pos, <, r->n * 8);
        v = v << 1 | (r->b[r->pos / 8] >> (7 - r->pos % 8) & 1);
        r->pos++;
    }
    return v;
}

static uint32_t rbsp_ue(Rbsp *r)
{
    unsigned zeros = 0;

    while (!rbsp_bits(r, 1)) {
        zeros++;
    }
    return (1u << zeros) - 1 + rbsp_bits(r, zeros);
}

/* The SPS in the stream at @bs: the coded size and the lines cut from it */
static void check_hevc_sps(QTestState *qts, uint32_t bs, uint32_t len, int h)
{
    g_autofree uint8_t *b = g_malloc(len);
    int coded = ROUND_UP(h, 8);
    Rbsp r = { };
    uint32_t i = 0;

    qtest_memread(qts, DRAM + BASE + bs, b, len);
    while (b[i] || b[i + 1] || b[i + 2] != 1 || (b[i + 3] >> 1 & 0x3f) != 33) {
        g_assert_cmpuint(++i + 5, <, len);
    }
    for (i += 5; i < len && r.n < sizeof(r.b); i++) {
        if (b[i] == 3 && !b[i - 1] && !b[i - 2]) {
            continue;
        }
        r.b[r.n++] = b[i];
    }
    rbsp_bits(&r, 8);                   /* the VPS, sub-layers, nesting */
    rbsp_bits(&r, 32);                  /* profile_tier_level(), 96 bits */
    rbsp_bits(&r, 32);
    rbsp_bits(&r, 32);
    g_assert_cmpuint(rbsp_ue(&r), ==, 0);       /* the SPS's number */
    g_assert_cmpuint(rbsp_ue(&r), ==, 1);       /* 4:2:0 */
    g_assert_cmpuint(rbsp_ue(&r), ==, W);
    g_assert_cmpuint(rbsp_ue(&r), ==, coded);
    g_assert_cmpuint(rbsp_bits(&r, 1), ==, coded != h);
    if (coded != h) {
        /* the window's offsets, in chroma samples */
        g_assert_cmpuint(rbsp_ue(&r), ==, 0);
        g_assert_cmpuint(rbsp_ue(&r), ==, 0);
        g_assert_cmpuint(rbsp_ue(&r), ==, 0);
        g_assert_cmpuint(rbsp_ue(&r), ==, (coded - h) / 2);
    }
}

/* The idr_pic_id of the first IDR slice in the @len bytes at @bs */
static uint32_t idr_pic_id(QTestState *qts, uint32_t bs, uint32_t len)
{
    g_autofree uint8_t *b = g_malloc(len);
    Rbsp r = { };
    uint32_t i = 0;

    qtest_memread(qts, DRAM + BASE + bs, b, len);
    while (b[i] || b[i + 1] || b[i + 2] != 1 || (b[i + 3] & 0x1f) != 5) {
        g_assert_cmpuint(++i + 4, <, len);
    }
    for (i += 4; i < len && r.n < 16; i++) {
        if (b[i] == 3 && !b[i - 1] && !b[i - 2]) {
            continue;
        }
        r.b[r.n++] = b[i];
    }
    g_assert_cmpuint(rbsp_ue(&r), ==, 0);       /* first_mb_in_slice */
    g_assert_cmpuint(rbsp_ue(&r), ==, 7);       /* slice_type: I */
    g_assert_cmpuint(rbsp_ue(&r), ==, 0);       /* the PPS */
    g_assert_cmpuint(rbsp_bits(&r, 8), ==, 0);  /* frame_num */
    return rbsp_ue(&r);
}

/* Code the source into @size bytes at BS0; the stream's length and NAL type */
static uint32_t code_into(QTestState *qts, int std, int *slot, uint32_t size,
                          int *nal)
{
    uint64_t r = DRAM + BASE + RESULT0;
    uint32_t tag = 0x700 + *slot, len;

    qtest_memset(qts, DRAM + BASE + BS0, 0xaa, 0x10000);
    ring_cmd_std(qts, std, *slot, 0, BS0, size, SRC, tag);
    *slot += 1;
    qtest_writel(qts, VPU(RING_WR), *slot);
    g_assert_true(wait_done(qts));
    g_assert_cmphex(qtest_readl(qts, r), ==, tag);
    len = qtest_readl(qts, r + 0x4c);
    *nal = qtest_readl(qts, r + 0x5c);
    g_assert_cmphex(qtest_readl(qts, r + 0x18), ==, BS0 + len);
    /* no picture: the reconstruction's index is negative */
    g_assert_cmphex(qtest_readl(qts, r + 0x2c), ==, len ? 0 : 0xffffffff);
    g_assert_cmphex(qtest_readb(qts, DRAM + BASE + BS0 + len), ==, 0xaa);
    end_irq(qts);
    return len;
}

/* A luma of noise at SRC, another with each call */
static void noise_source(QTestState *qts, GRand *rand)
{
    uint8_t noise[W * H];

    for (int i = 0; i < sizeof(noise); i++) {
        noise[i] = g_rand_int(rand) >> 24;
    }
    qtest_memwrite(qts, DRAM + SRC, noise, sizeof(noise));
}

/*
 * A picture too big for its buffer: a coarser one that fits, an IDR as its
 * reference is not the last sent; with no room even for that, no picture,
 * and an IDR after it, for the same reason. Each H.264 IDR has another
 * idr_pic_id than the one before
 */
static void small_buffer(int std)
{
    QTestState *qts = enc_start_std(std, H);
    int idr = std == 1 ? 19 : 5, slot = 0, nal;
    GRand *rand = g_rand_new_with_seed(2);
    uint32_t len, whole, id = 0;

    noise_source(qts, rand);
    qtest_writel(qts, VPU(INST_INFO), std << 16);
    qtest_writel(qts, VPU(0x11c), H << 16 | W);
    qtest_writel(qts, VPU(0x150), 0);           /* no IDR of its own */
    command(qts, 0x200);

    whole = code_into(qts, std, &slot, 0x10000, &nal);
    g_assert_cmpuint(whole, >, 0);
    g_assert_cmpint(nal, ==, idr);
    if (std == 3) {
        id = idr_pic_id(qts, BS0, whole);
    }
    g_assert_cmpuint(code_into(qts, std, &slot, 0x10000, &nal), >, 0);
    g_assert_cmpint(nal, ==, 1);

    noise_source(qts, rand);
    len = code_into(qts, std, &slot, whole / 2, &nal);
    g_assert_cmpuint(len, >, 0);
    g_assert_cmpuint(len, <=, whole / 2);
    g_assert_cmpint(nal, ==, idr);
    if (std == 3) {
        g_assert_cmpuint(idr_pic_id(qts, BS0, len), !=, id);
        id = idr_pic_id(qts, BS0, len);
    }
    g_assert_cmpuint(code_into(qts, std, &slot, 0x10000, &nal), >, 0);
    g_assert_cmpint(nal, ==, 1);

    noise_source(qts, rand);
    g_assert_cmpuint(code_into(qts, std, &slot, 40, &nal), ==, 0);
    len = code_into(qts, std, &slot, 0x10000, &nal);
    g_assert_cmpuint(len, >, 0);
    g_assert_cmpint(nal, ==, idr);
    if (std == 3) {
        g_assert_cmpuint(idr_pic_id(qts, BS0, len), !=, id);
    }
    g_assert_cmpuint(code_into(qts, std, &slot, 0x10000, &nal), >, 0);
    g_assert_cmpint(nal, ==, 1);
    g_rand_free(rand);
    qtest_quit(qts);
}

static void test_small_buffer(void)
{
    small_buffer(3);
    small_buffer(1);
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
    check_hevc_sps(qts, BS1, qtest_readl(qts, VPU(0x14c)), h);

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

#ifdef HAVE_LIBAVCODEC
/* The PSNR in dB of the @n bytes at @a and @b */
static double psnr(const uint8_t *a, const uint8_t *b, int n)
{
    double sse = 0;

    for (int i = 0; i < n; i++) {
        sse += (a[i] - b[i]) * (a[i] - b[i]);
    }
    return sse ? 10 * log10(255.0 * 255.0 * n / sse) : 99;
}

/* Picture @k's source: waves in each plane that move from one to the next */
static void draw(uint8_t *nv12, int k)
{
    for (int y = 0; y < H; y++) {
        for (int x = 0; x < W; x++) {
            nv12[y * W + x] = 128 + 70 * sin((x + 3 * k) / 9.0) *
                              cos((y + k) / 7.0);
        }
    }
    for (int y = 0; y < H / 2; y++) {
        for (int x = 0; x < W / 2; x++) {
            nv12[(H + y) * W + 2 * x] = 128 + 60 * sin((x + k) / 11.0);
            nv12[(H + y) * W + 2 * x + 1] = 128 + 60 * cos((y - k) / 8.0);
        }
    }
}

/* An IDR and a P picture of standard @std at W by @h, decoded */
static void decode(int std, int h)
{
    QTestState *qts = enc_start_std(std, h);
    const AVCodec *codec = avcodec_find_decoder(std == 1 ? AV_CODEC_ID_HEVC :
                                                           AV_CODEC_ID_H264);
    AVCodecContext *ctx = avcodec_alloc_context3(codec);
    AVPacket *pkt = av_packet_alloc();
    AVFrame *fr = av_frame_alloc();
    uint8_t src[2][W * H * 3 / 2];
    int got = 0;

    g_assert_nonnull(codec);
    ctx->thread_count = 1;
    ctx->err_recognition = AV_EF_EXPLODE;
    g_assert_cmpint(avcodec_open2(ctx, codec, NULL), ==, 0);
    for (int k = 0; k < 2; k++) {
        uint32_t bs = BS0 + k * 0x10000, len;

        draw(src[k], k);
        qtest_memwrite(qts, DRAM + SRC, src[k], sizeof(src[k]));
        ring_cmd_std(qts, std, k, 0, bs, 0x10000, SRC, 0xa0 + k);
        qtest_writel(qts, VPU(RING_WR), k + 1);
        g_assert_true(wait_done(qts));
        len = qtest_readl(qts, DRAM + BASE + RESULT0 + 0x4c);
        g_assert_cmpuint(len, >, 0);
        g_assert_cmpint(av_new_packet(pkt, len), ==, 0);
        qtest_memread(qts, DRAM + BASE + bs, pkt->data, len);
        end_irq(qts);
        g_assert_cmpint(avcodec_send_packet(ctx, pkt), ==, 0);
        av_packet_unref(pkt);
        if (k) {
            avcodec_send_packet(ctx, NULL);     /* and what it holds back */
        }
        while (avcodec_receive_frame(ctx, fr) == 0) {
            uint8_t y[W * H], uv[W * H / 2];

            g_assert_cmpint(got, <, 2);
            g_assert_cmpint(fr->width, ==, W);
            g_assert_cmpint(fr->height, ==, h);
            g_assert_cmpint(fr->pict_type, ==, got ? AV_PICTURE_TYPE_P :
                                                     AV_PICTURE_TYPE_I);
            for (int r = 0; r < h; r++) {
                memcpy(y + r * W, fr->data[0] + r * fr->linesize[0], W);
            }
            for (int i = 0; i < W / 2 * (h / 2); i++) {
                int r = i / (W / 2), c = i % (W / 2);

                uv[2 * i] = fr->data[1][r * fr->linesize[1] + c];
                uv[2 * i + 1] = fr->data[2][r * fr->linesize[2] + c];
            }
            g_test_message("picture %d: luma %.1f dB, chroma %.1f dB", got,
                           psnr(y, src[got], W * h),
                           psnr(uv, src[got] + W * H, W * h / 2));
            g_assert_cmpfloat(psnr(y, src[got], W * h), >, 36);
            g_assert_cmpfloat(psnr(uv, src[got] + W * H, W * h / 2), >, 36);
            got++;
            av_frame_unref(fr);
        }
    }
    g_assert_cmpint(got, ==, 2);
    av_frame_free(&fr);
    av_packet_free(&pkt);
    avcodec_free_context(&ctx);
    qtest_quit(qts);
}

static void test_decode_h264(void)
{
    decode(3, H);
    decode(3, H - 4);
}

static void test_decode_hevc(void)
{
    decode(1, H);
    decode(1, H - 4);
}
#endif

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);

    qtest_add_func("/sigmastar-i6c/vpu/bring_up", test_bring_up);
    qtest_add_func("/sigmastar-i6c/vpu/pictures", test_pictures);
    qtest_add_func("/sigmastar-i6c/vpu/full_ring", test_full_ring);
    qtest_add_func("/sigmastar-i6c/vpu/migrate", test_migrate);
    qtest_add_func("/sigmastar-i6c/vpu/bad_state", test_bad_state);
    qtest_add_func("/sigmastar-i6c/vpu/reset", test_reset);
    qtest_add_func("/sigmastar-i6c/vpu/dropped", test_dropped);
    qtest_add_func("/sigmastar-i6c/vpu/recreate", test_recreate);
    qtest_add_func("/sigmastar-i6c/vpu/small_buffer", test_small_buffer);
    qtest_add_func("/sigmastar-i6c/vpu/cascade", test_cascade);
    qtest_add_func("/sigmastar-i6c/vpu/two_sources", test_two_sources);
    qtest_add_func("/sigmastar-i6c/vpu/ring_source", test_ring_source);
    qtest_add_func("/sigmastar-i6c/vpu/ring_gone", test_ring_gone);
    qtest_add_func("/sigmastar-i6c/vpu/hevc", test_hevc);
    qtest_add_func("/sigmastar-i6c/vpu/hevc_crop", test_hevc_crop);
#ifdef HAVE_LIBAVCODEC
    qtest_add_func("/sigmastar-i6c/vpu/decode_h264", test_decode_h264);
    qtest_add_func("/sigmastar-i6c/vpu/decode_hevc", test_decode_hevc);
#endif

    return g_test_run();
}
