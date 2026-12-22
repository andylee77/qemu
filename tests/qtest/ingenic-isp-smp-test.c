/*
 * QTest testcase for one core of a T40 or T41 reading a device while the
 * other core's write to it takes long
 *
 * On the chip both accesses are made. QEMU refuses a second access to a
 * device while one is under way, which the guest takes as a bus error, so
 * that a write must not let the BQL go before it is done. These would, in
 * the time an ISP frame takes:
 *
 * - the start of a T40's VIC, whose first frame comes at once: the other
 *   core reads the VIC's interrupt mask, as the vendor driver's handler does;
 * - the ISP's clock coming back on a T41, with a frame of its own: the CPM's
 *   gate word;
 * - a job of the T41's encoders on a picture over IVDC, which waits for the
 *   frame under way: the encoder's registers;
 * - an SD card's block, whose read runs QEMU's bottom halves on the vCPU's
 *   thread, a frame that is due among them: the SD controller's registers.
 *
 * CPU0 makes a list of register writes, over and over, and CPU1 reads one
 * register all the time. An exception on either leaves its cause.
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "libqtest.h"

#define PROG_LOAD       0x80010000
#define PROG_EXC        (PROG_LOAD + 0x90)
#define MB_PA           0x00400000
#define MB_CAUSE        0x00            /* an exception's, bit 0 set */
#define MB_ROUNDS       0x04            /* CPU0's, asked for */
#define MB_DONE         0x08            /* and made */
#define MB_READS        0x0c            /* CPU1's */
#define MB_REG          0x10            /* the register it reads */
#define MB_GO           0x14
#define MB_EPC          0x18
#define MB_SPIN         0x1c            /* CPU0's wait between rounds */
#define MB_LIST         0x100           /* register, value; 0 ends it */

#define CPM_CLKGR0      0x10000020
#define ISP_GATE        (1u << 23)
#define ISP             0x13300000
#define VIC             (ISP + 0x80000)
#define AVPU_JPEG       0x13102000
#define HELIX           0x13280000
#define SDHC            0x13060000
#define CH_BUF          0x03000000
#define TABLES          0x00500000
#define LIST            0x00600000
#define STREAM          0x01000000
#define OVER_IVDC       (1u << 31)

#define W               1920
#define H               1080

static const uint32_t program[] = {
    /* CPU0 */
    0x3c10a040,         /* 00: lui s0, 0xa040 */
    0x40806000,         /* 04: mtc0 zero, c0_status */
    0x8e080014,         /* 08: lw t0, 20(s0) */
    0x1100fffe,         /* 0c: beqz t0, 8 */
    0x8e140004,         /* 10: lw s4, 4(s0) */
    0x3c088001,         /* 14: lui t0, 0x8001 */
    0x35080070,         /* 18: ori t0, t0, 0x70 */
    0x3c09b220,         /* 1c: lui t1, 0xb220 */
    0xad280f00,         /* 20: sw t0, 3840(t1) */
    0xad200040,         /* 24: sw zero, 64(t1) */
    0x8e08000c,         /* 28: lw t0, 12(s0) */
    0x1100fffe,         /* 2c: beqz t0, 28 */
    0x00009025,         /* 30: or s2, zero, zero */
    0x26110100,         /* 34: addiu s1, s0, 256 */
    0x8e280000,         /* 38: lw t0, 0(s1) */
    0x11000004,         /* 3c: beqz t0, 50 */
    0x8e290004,         /* 40: lw t1, 4(s1) */
    0xad090000,         /* 44: sw t1, 0(t0) */
    0x1000fffb,         /* 48: b 38 */
    0x26310008,         /* 4c: addiu s1, s1, 8 */
    0x8e08001c,         /* 50: lw t0, 28(s0) */
    0x1500ffff,         /* 54: bnez t0, 54 */
    0x2508ffff,         /* 58: addiu t0, t0, -1 */
    0x26520001,         /* 5c: addiu s2, s2, 1 */
    0x1654fff4,         /* 60: bne s2, s4, 34 */
    0xae120008,         /* 64: sw s2, 8(s0) */
    0x1000ffff,         /* 68: b 68 */
    0x00000000,         /* 6c: nop */
    /* CPU1 */
    0x3c10a040,         /* 70: lui s0, 0xa040 */
    0x40806000,         /* 74: mtc0 zero, c0_status */
    0x8e110010,         /* 78: lw s1, 16(s0) */
    0x00009025,         /* 7c: or s2, zero, zero */
    0x8e200000,         /* 80: lw zero, 0(s1) */
    0x26520001,         /* 84: addiu s2, s2, 1 */
    0x1000fffd,         /* 88: b 80 */
    0xae12000c,         /* 8c: sw s2, 12(s0) */
    /* an exception on either */
    0x3c1aa040,         /* 90: lui k0, 0xa040 */
    0x401b7000,         /* 94: mfc0 k1, c0_epc */
    0xaf5b0018,         /* 98: sw k1, 24(k0) */
    0x401b6800,         /* 9c: mfc0 k1, c0_cause */
    0x377b0001,         /* a0: ori k1, k1, 1 */
    0xaf5b0000,         /* a4: sw k1, 0(k0) */
    0x1000ffff,         /* a8: b a8 */
    0x00000000,         /* ac: nop */
};

/* The general exception vector: to PROG_EXC */
static const uint32_t vector[] = {
    0x3c1a8001,         /* lui k0, 0x8001 */
    0x375a0090,         /* ori k0, k0, 0x90 */
    0x03400008,         /* jr k0 */
    0x00000000,         /* nop */
};

typedef struct Case {
    const char *name, *machine, *model;
    void (*setup)(QTestState *qts, uint32_t *at);
    uint32_t reads;                     /* what CPU1 reads */
    uint32_t rounds;
    const char *args;
} Case;

static char *image(void)
{
    uint8_t img[64 + sizeof(program)] = { 0 };
    char *path;
    int fd = g_file_open_tmp("ingenic-isp-smp-XXXXXX", &path, NULL);

    QEMU_BUILD_BUG_ON(PROG_EXC != PROG_LOAD + sizeof(program) - 0x20);
    stl_be_p(img, 0x27051956);
    stl_be_p(img + 12, sizeof(program));
    stl_be_p(img + 16, PROG_LOAD);
    stl_be_p(img + 20, PROG_LOAD);
    img[28] = 5;                        /* Linux */
    img[29] = 5;                        /* MIPS */
    img[30] = 2;                        /* kernel */
    for (unsigned i = 0; i < ARRAY_SIZE(program); i++) {
        stl_le_p(img + 64 + 4 * i, program[i]);
    }
    g_assert(write(fd, img, sizeof(img)) == sizeof(img));
    close(fd);
    return path;
}

/* One more write for CPU0's list */
static void add(QTestState *qts, uint32_t *at, uint32_t reg, uint32_t val)
{
    qtest_writel(qts, *at, reg | 0xa0000000);
    qtest_writel(qts, *at + 4, val);
    *at += 8;
}

static void t40_channel(QTestState *qts)
{
    qtest_writel(qts, ISP + 0x16008, 1);
    qtest_writel(qts, ISP + 0x16100, W << 16 | H);
    qtest_writel(qts, ISP + 0x16180, W);
    qtest_writel(qts, ISP + 0x16198, W);
}

static void t40_start(QTestState *qts, uint32_t *at)
{
    t40_channel(qts);
    add(qts, at, VIC, 2);
    add(qts, at, ISP + 0x1616c, CH_BUF);
    add(qts, at, ISP + 0x16184, CH_BUF + W * H);
    add(qts, at, VIC, 1);
}

static uint32_t sd_cmd(QTestState *qts, uint32_t arg, unsigned index,
                       unsigned resp)
{
    qtest_writel(qts, SDHC + 0x08, arg);
    qtest_writel(qts, SDHC + 0x0c, (index << 8 | resp) << 16);
    return qtest_readl(qts, SDHC + 0x10);
}

/* Frames from the timer, and a block read by PIO a round, left unread */
static void t40_sd(QTestState *qts, uint32_t *at)
{
    uint32_t rca;

    qtest_writel(qts, SDHC + 0x28, 0xf00);
    qtest_writel(qts, SDHC + 0x2c, 7);
    sd_cmd(qts, 0, 0, 0);
    sd_cmd(qts, 0x1aa, 8, 2);
    for (int i = 0; i < 200; i++) {
        sd_cmd(qts, 0, 55, 2);
        if (sd_cmd(qts, 0x40ff8000, 41, 2) & 0x80000000) {
            break;
        }
        g_usleep(10 * 1000);
    }
    sd_cmd(qts, 0, 2, 1);
    rca = sd_cmd(qts, 0, 3, 2) & 0xffff0000;
    sd_cmd(qts, rca, 7, 3);
    g_assert_cmpuint(sd_cmd(qts, 512, 16, 2) >> 9 & 15, ==, 4); /* tran */
    qtest_writel(qts, SDHC + 0x04, 1 << 16 | 512);

    t40_channel(qts);
    add(qts, at, ISP + 0x161a4, 1);             /* the last frame, taken */
    add(qts, at, ISP + 0x161a8, 1);
    add(qts, at, ISP + 0x1616c, CH_BUF);
    add(qts, at, ISP + 0x16184, CH_BUF + W * H);
    add(qts, at, SDHC + 0x2c, 1u << 26 | 7);    /* drop the last block */
    add(qts, at, SDHC + 0x08, 0);
    add(qts, at, SDHC + 0x0c, (17u << 8 | 0x22) << 16 | 0x10);
    qtest_writel(qts, VIC, 1);
}

/* Frames from the timer, channel 0 on */
static void t41_frames(QTestState *qts, uint32_t *at)
{
    qtest_writel(qts, ISP + 0x40, 1u << 20);
    qtest_writel(qts, ISP + 0x1000, 1);
    qtest_writel(qts, ISP + 0xf0008, 1);
    qtest_writel(qts, VIC + 0x80, W << 16 | H);
    qtest_writel(qts, ISP + 0xf0100, W << 16 | H);
    qtest_writel(qts, ISP + 0xf0180, W);
    qtest_writel(qts, ISP + 0xf0198, W);
    add(qts, at, ISP + 0xf016c, CH_BUF);
    add(qts, at, ISP + 0xf0184, CH_BUF + W * H);
    add(qts, at, ISP + 0xf0010, 1);
    qtest_writel(qts, VIC, 1);
}

static void t41_clock(QTestState *qts, uint32_t *at)
{
    t41_frames(qts, at);
    add(qts, at, CPM_CLKGR0, ISP_GATE);
    add(qts, at, CPM_CLKGR0, 0);
}

static void t41_avpu(QTestState *qts, uint32_t *at)
{
    t41_frames(qts, at);
    qtest_memset(qts, TABLES, 1, 0x200);
    qtest_writel(qts, AVPU_JPEG + 0x40, 1);
    qtest_writel(qts, AVPU_JPEG + 0x44, 63 << 16 | 63);
    qtest_writel(qts, AVPU_JPEG + 0x58, TABLES);
    qtest_writel(qts, AVPU_JPEG + 0x60, STREAM);
    qtest_writel(qts, AVPU_JPEG + 0x70, 0x100000);
    qtest_writel(qts, AVPU_JPEG + 0x74, 64);
    qtest_writel(qts, AVPU_JPEG + 0x78, 64);
    qtest_writel(qts, AVPU_JPEG + 0x80, OVER_IVDC);
    add(qts, at, AVPU_JPEG + 0x18, 1);
}

static void t41_helix(QTestState *qts, uint32_t *at)
{
    static const uint32_t list[][2] = {
        { 0x20004, 3 << 16 | 3 },       /* 64x64 */
        { 0x20010, OVER_IVDC },
        { 0x30004, 1 },
        { 0x3000c, STREAM },
        { 0x30028, 15 },
        { 0x20000, 0x400b },            /* JPEG, go */
    };

    t41_frames(qts, at);
    for (unsigned i = 0; i < ARRAY_SIZE(list); i++) {
        qtest_writel(qts, LIST + 8 * i, list[i][1]);
        qtest_writel(qts, LIST + 8 * i + 4, 1u << 31 |
                     (i == ARRAY_SIZE(list) - 1) << 30 |
                     (0x80000 + list[i][0]));
    }
    add(qts, at, HELIX + 0x84, LIST | 1);
}

static void test_smp(const void *data)
{
    const Case *c = data;
    g_autofree char *img = image();
    QTestState *qts = qtest_initf("-machine %s -smp 2 -m 128 -kernel %s "
                                  "-accel tcg "
                                  "-device image-sensor,model=%s,bus=i2c0 "
                                  "-global ingenic-isp.x-frame-bh=on "
                                  "-global ingenic-isp.x-pass-delay-ms=5 %s",
                                  c->machine, img, c->model, c->args ?: "");
    uint32_t at = MB_PA + MB_LIST, cause = 0, done = 0;

    qtest_writel(qts, CPM_CLKGR0, 0);
    for (unsigned i = 0; i < ARRAY_SIZE(vector); i++) {
        qtest_writel(qts, 0x180 + 4 * i, vector[i]);
    }
    c->setup(qts, &at);
    qtest_writel(qts, MB_PA + MB_REG, c->reads | 0xa0000000);
    qtest_writel(qts, MB_PA + MB_ROUNDS, c->rounds);
    qtest_writel(qts, MB_PA + MB_SPIN, 1000000);
    qtest_writel(qts, MB_PA + MB_GO, 1);
    for (int t = 0; t < 6000 && !cause && done != c->rounds; t++) {
        g_usleep(10 * 1000);
        done = qtest_readl(qts, MB_PA + MB_DONE);
        cause = qtest_readl(qts, MB_PA + MB_CAUSE);
    }
    if (cause) {
        g_test_message("round %u: exception %u at 0x%08x", done,
                       (cause >> 2) & 31, qtest_readl(qts, MB_PA + MB_EPC));
    }
    g_assert_cmphex(cause, ==, 0);
    g_assert_cmpuint(done, ==, c->rounds);
    g_assert_cmpuint(qtest_readl(qts, MB_PA + MB_READS), >, c->rounds);
    qtest_quit(qts);
    unlink(img);
}

static const Case cases[] = {
    { "vic-start/t40", "ingenic-t40", "jxq03", t40_start, VIC + 0x1e8, 20 },
    { "clock/t41", "ingenic-t41", "gc4023", t41_clock, CPM_CLKGR0, 40 },
    { "ivdc-avpu/t41", "ingenic-t41", "gc4023", t41_avpu, 0x13100014, 200 },
    { "ivdc-helix/t41", "ingenic-t41", "gc4023", t41_helix, HELIX + 0x34,
      200 },
    /* a frame comes due in a read once in some hundred rounds */
    { "sd-read/t40", "ingenic-t40", "jxq03", t40_sd, SDHC + 0x24, 3000,
      "-drive if=sd,driver=null-co,size=64M,latency-ns=1000000" },
};

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    for (unsigned i = 0; i < ARRAY_SIZE(cases); i++) {
        g_autofree char *path = g_strdup_printf("ingenic-isp-smp/%s",
                                                cases[i].name);

        qtest_add_data_func(path, &cases[i], test_smp);
    }
    return g_test_run();
}
