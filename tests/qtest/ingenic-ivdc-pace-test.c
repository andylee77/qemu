/*
 * QTest testcase for the T23's frame pacing: its IVDC holding a frame's
 * lines for its encoder, and a frame behind a MIPI switch waiting for the
 * dual-sensor driver to set the channels up
 *
 * The T23's Helix driver cancels a job that starts more than 500 lines
 * behind the ISP; the model's Helix codes in host time, so on the T23 a
 * frame's lines past the IVDC's RAM (none on a T23) wait for an encoder to
 * take it and go from then. A frame nobody takes overflows 50 ms after its
 * start (when the driver would cancel its job) rather than as the UV ring
 * fills, and the ISP holds the next frame until the guest has cleared the
 * overflow.
 *
 * Behind a MIPI switch the dual-sensor driver enables or disables each
 * channel for the next sensor, writing its Y push FIFO clear, after it
 * queues its buffer: VIC 0 holds the next frame until all three are set
 * up, or ten frame times after the last was served, and the frame goes out
 * on the channels enabled as it goes. A host that stops QEMU for longer than
 * that (its virtual clock running on) does not use the hold up: the frame let
 * go then, before the guest ran, had a 7.4 T23 kernel's tx-isp clear the
 * buffer it queued next, run out of list nodes and oops. Nor does a host
 * that keeps the guest's CPU alone from running, for up to 10 s, or a guest
 * that has interrupts off all that time, still in its handler.
 *
 * Status bit 28 is raised by each line the ISP sends: cleared, it comes
 * back with the next line, and stays clear through the vertical blank.
 *
 * On the T32 and T33, channel 0's IVDC frame leaves a done entry the
 * driver's frame interrupt reads. The silicon's handler is done with a
 * frame long before the next, which a TCG guest's is not: a frame that
 * came while it ran had its done and interrupt cleared unread, and the
 * channel stopped for good ("the last not read"). VIC 0 holds the next
 * frame until that entry is read, or four frame times.
 *
 * A T32LQ's main scaled from its sensor's frame (1080p from 1440p) put out
 * no frame under direct_mode=1, as the raptor team's silicon runs showed:
 * the model's channel 0 starts no IVDC frame then and keeps its buffers.
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "libqtest.h"

#define ISP             0x13300000
#define ISP_CH_EN       (ISP + 0xd040)
#define ISP_CH0         (ISP + 0xd100)
#define ISP_VIC         (ISP + 0xe0000)
#define IVDC            0x13200000
#define IVDC_ISP_SIZE   (IVDC + 0x10)
#define IVDC_DDR_LINES  (IVDC + 0x30)
#define IVDC_INT_EN     (IVDC + 0x40)
#define IVDC_INT_STA    (IVDC + 0x44)
#define IVDC_INT_CLR    (IVDC + 0x54)
#define IVDC_VPU0_START (IVDC + 0x70)
#define IVDC_DDR_WR     (IVDC + 0x208)
#define T32_ISP_CH_EN   (ISP + 0xf0040)
#define T32_ISP_CH0     (ISP + 0xf0100)
#define T32_ISP_VIC     (ISP + 0x80010)
#define T32_ISP_STATS_SIZE (ISP + 0x80)
#define T32_VIC_STA     (ISP + 0x801e0)
#define T32_VIC_CLR     (ISP + 0x801f0)
#define T32_IVDC        0x13100000
#define CPM_CLKGR0      0x10000020
#define CPM_CLKGR1      0x10000028
#define CPM_VPUCDR      0x10000030
#define CPM_CIMCDR      0x10000090
#define FRAME_NS        40000000        /* fps=25 */
#define MS              1000000
#define LINES           1080
#define HOLD_NS         50000000        /* the driver's limit for a job */

#define INT_DDR_UV_OVF  (1u << 1)
#define INT_FRM_DONE    (1u << 16)
#define INT_FRM_START   (1u << 17)
#define INT_VPU_ACK_TO  (1u << 24)
#define INT_LINE        (1u << 28)

/* Give channel 0 the IVDC's addresses for the next frame */
static void push_ivdc(QTestState *qts)
{
    qtest_writel(qts, ISP_CH0 + 0x04, 1920 << 16 | LINES);
    qtest_writel(qts, ISP_CH0 + 0x30, 0x80000000);
    qtest_writel(qts, ISP_CH0 + 0x50, 0x81000000);
}

/* The ring's Y write line */
static uint32_t ring_line(QTestState *qts)
{
    return (qtest_readl(qts, IVDC_DDR_WR) >> 16) & 0x7fff;
}

static uint32_t take_status(QTestState *qts)
{
    uint32_t sta = qtest_readl(qts, IVDC_INT_STA);

    qtest_writel(qts, IVDC_INT_CLR, sta);
    return sta;
}

static void test_hold(void)
{
    QTestState *qts = qtest_init("-machine ingenic-t23 -device image-sensor,"
                                 "model=jxq03,bus=i2c0,fps=25");
    uint32_t line;

    qtest_writel(qts, CPM_CLKGR0, 0);
    qtest_writel(qts, CPM_CLKGR1, 0);
    qtest_writel(qts, IVDC_ISP_SIZE, LINES << 16);
    qtest_writel(qts, IVDC_DDR_LINES, 480 << 16 | 960);
    qtest_writel(qts, IVDC_INT_EN, 0xffffffff);
    qtest_writel(qts, ISP_CH_EN, 1);
    push_ivdc(qts);
    qtest_writel(qts, ISP_VIC, 1);      /* the first frame, at once */
    g_assert_cmphex(take_status(qts) & INT_FRM_START, ==, INT_FRM_START);
    qtest_readl(qts, ISP_CH0 + 0x38);   /* pop its done entry */

    /* untaken, past where the UV ring would have overflowed: no lines */
    qtest_clock_step(qts, 30 * MS);
    g_assert_cmpuint(ring_line(qts), ==, 0);
    g_assert_cmphex(take_status(qts) & INT_DDR_UV_OVF, ==, 0);

    /* taken: its lines go from now, over three quarters of a frame */
    qtest_writel(qts, IVDC_VPU0_START, 1);
    push_ivdc(qts);
    qtest_clock_step(qts, 5 * MS);
    line = ring_line(qts);
    g_assert_cmpuint(line, >=, 170);
    g_assert_cmpuint(line, <=, 190);
    g_assert_cmphex(take_status(qts) & INT_FRM_DONE, ==, 0);

    /* the next frame comes on time, and the one taken ends as it starts */
    qtest_clock_step(qts, 6 * MS);
    g_assert_cmphex(take_status(qts) & (INT_FRM_DONE | INT_FRM_START), ==,
                    INT_FRM_DONE | INT_FRM_START);
    qtest_readl(qts, ISP_CH0 + 0x38);

    /*
     * One nobody takes overflows 50 ms after its start, and the ISP holds
     * the next frame until the guest has cleared the overflow
     */
    push_ivdc(qts);
    qtest_clock_step(qts, HOLD_NS - 2 * MS);
    g_assert_cmphex(take_status(qts) & (INT_DDR_UV_OVF | INT_FRM_START), ==,
                    0);
    qtest_clock_step(qts, 3 * MS);
    g_assert_cmphex(qtest_readl(qts, IVDC_INT_STA) &
                    (INT_DDR_UV_OVF | INT_VPU_ACK_TO | INT_FRM_START), ==,
                    INT_DDR_UV_OVF | INT_VPU_ACK_TO);
    qtest_clock_step(qts, 10 * MS);
    g_assert_cmphex(qtest_readl(qts, IVDC_INT_STA) & INT_FRM_START, ==, 0);
    take_status(qts);
    qtest_clock_step(qts, 2 * MS);
    g_assert_cmphex(take_status(qts) & (INT_DDR_UV_OVF | INT_FRM_START), ==,
                    INT_FRM_START);
    qtest_quit(qts);
}

static void test_line_event(void)
{
    QTestState *qts = qtest_init("-machine ingenic-t23 -device image-sensor,"
                                 "model=jxq03,bus=i2c0,fps=25");

    qtest_writel(qts, CPM_CLKGR0, 0);
    qtest_writel(qts, CPM_CLKGR1, 0);
    qtest_writel(qts, IVDC_ISP_SIZE, LINES << 16);
    qtest_writel(qts, ISP_CH_EN, 1);
    push_ivdc(qts);
    qtest_writel(qts, ISP_VIC, 1);
    qtest_clock_step(qts, MS);
    g_assert_cmphex(qtest_readl(qts, IVDC_INT_STA) & INT_LINE, ==, INT_LINE);
    qtest_writel(qts, IVDC_INT_CLR, INT_LINE);
    g_assert_cmphex(qtest_readl(qts, IVDC_INT_STA) & INT_LINE, ==, 0);
    qtest_clock_step(qts, MS / 10);
    g_assert_cmphex(qtest_readl(qts, IVDC_INT_STA) & INT_LINE, ==, INT_LINE);

    /* the frame's lines take three quarters of it: then the blank */
    qtest_clock_step(qts, 31 * MS);
    qtest_writel(qts, IVDC_INT_CLR, INT_LINE);
    qtest_clock_step(qts, 2 * MS);
    g_assert_cmphex(qtest_readl(qts, IVDC_INT_STA) & INT_LINE, ==, 0);
    qtest_quit(qts);
}

/* Serve VIC 0's interrupts and set channel 0 up for the next frame */
static void serve(QTestState *qts, bool set_up)
{
    qtest_writel(qts, ISP_VIC + 0x1f0, 0xffffffff);
    qtest_writel(qts, ISP_CH0 + 0x04, 64 << 16 | 64);
    qtest_writel(qts, ISP_CH0 + 0x40, 64);
    qtest_writel(qts, ISP_CH0 + 0x60, 64);
    qtest_writel(qts, ISP_CH0 + 0x30, 0x00400000);
    qtest_writel(qts, ISP_CH0 + 0x50, 0x00401000);
    if (set_up) {
        for (int n = 0; n < 3; n++) {
            qtest_writel(qts, ISP_CH0 + n * 0x100 + 0x44, 0);
        }
    }
}

/* Whether channel 0 put a frame out; if so, read it */
static bool took(QTestState *qts)
{
    if (qtest_readl(qts, ISP_CH0 + 0x3c) & 1) {
        return false;
    }
    qtest_readl(qts, ISP_CH0 + 0x38);
    return true;
}

/* The dual-sensor driver has VIC 0 flip the switch itself, from the frame on */
#define ISP_VIC_SWITCH  (ISP_VIC + 0x200)
#define BUF_Y           0x00400000
#define BARS            64

static void switch_hold(QTestState *qts)
{
    qtest_writel(qts, CPM_CLKGR0, 0);
    qtest_writel(qts, CPM_CLKGR1, 0);
    qtest_writel(qts, ISP_CH_EN, 1);
    serve(qts, true);
    qtest_writel(qts, ISP_VIC, 1);      /* its first frame a frame time on */
    qtest_clock_step(qts, FRAME_NS - MS);
    g_assert_false(took(qts));
    qtest_clock_step(qts, 2 * MS);
    g_assert_true(took(qts));

    /* not set up: ten frame times after the serving */
    serve(qts, false);
    qtest_clock_step(qts, 11 * FRAME_NS - 2 * MS);
    g_assert_false(took(qts));
    qtest_clock_step(qts, 2 * MS);
    g_assert_true(took(qts));

    /* set up late: at once */
    serve(qts, false);
    qtest_clock_step(qts, FRAME_NS + 10 * MS);
    g_assert_false(took(qts));
    for (int n = 0; n < 3; n++) {
        qtest_writel(qts, ISP_CH0 + n * 0x100 + 0x44, 0);
    }
    qtest_clock_step(qts, 2 * MS);
    g_assert_true(took(qts));
}

/* The host stops QEMU for @ns: the clock jumps, no timer runs meanwhile */
static void host_stall(QTestState *qts, int64_t ns)
{
    qtest_qmp_assert_success(qts, "{ 'execute': 'stop' }");
    qtest_clock_step(qts, ns);
    qtest_qmp_assert_success(qts, "{ 'execute': 'cont' }");
}

static void test_switch_stall(void)
{
    QTestState *qts = qtest_init("-machine ingenic-t23 "
                                 "-device image-sensor,model=jxq03,bus=i2c0,"
                                 "fps=25 -device image-sensor,model=jxq03,"
                                 "bus=i2c0,address=0x32,input=1,fps=25");

    qtest_writel(qts, CPM_CLKGR0, 0);
    qtest_writel(qts, CPM_CLKGR1, 0);
    qtest_writel(qts, ISP_CH_EN, 1);
    qtest_writel(qts, ISP_VIC_SWITCH, 0x80010001);
    serve(qts, true);
    qtest_writel(qts, ISP_VIC, 1);
    qtest_clock_step(qts, FRAME_NS + MS);
    g_assert_true(took(qts));

    /* served, the next frame waiting for the channels as the host stalls */
    serve(qts, false);
    qtest_clock_step(qts, FRAME_NS + 10 * MS);
    host_stall(qts, 20 * (int64_t)FRAME_NS);
    qtest_clock_step(qts, 10 * MS);
    g_assert_false(took(qts));

    /* the guest goes on and sets them up: the frame goes at once */
    for (int n = 0; n < 3; n++) {
        qtest_writel(qts, ISP_CH0 + n * 0x100 + 0x44, 0);
    }
    qtest_clock_step(qts, 2 * MS);
    g_assert_true(took(qts));
    qtest_quit(qts);
}

/* VIC 0 looks on every ms, and the guest's CPU gets no time to serve it */
static void test_switch_starved(void)
{
    QTestState *qts = qtest_init("-machine ingenic-t23 "
                                 "-global ingenic-isp.x-cpu-away=on "
                                 "-device image-sensor,model=jxq03,bus=i2c0,"
                                 "fps=25 -device image-sensor,model=jxq03,"
                                 "bus=i2c0,address=0x32,input=1,fps=25");

    qtest_writel(qts, CPM_CLKGR0, 0);
    qtest_writel(qts, CPM_CLKGR1, 0);
    qtest_writel(qts, ISP_CH_EN, 1);
    qtest_writel(qts, ISP_VIC_SWITCH, 0x80010001);
    serve(qts, true);
    qtest_writel(qts, ISP_VIC, 1);
    qtest_clock_step(qts, FRAME_NS + MS);
    g_assert_true(took(qts));

    /* past the ten frame times, and once set up the frame goes at once */
    serve(qts, false);
    qtest_clock_step(qts, 30 * (int64_t)FRAME_NS);
    g_assert_false(took(qts));
    for (int n = 0; n < 3; n++) {
        qtest_writel(qts, ISP_CH0 + n * 0x100 + 0x44, 0);
    }
    qtest_clock_step(qts, 2 * MS);
    g_assert_true(took(qts));

    /* never set up: 10 s, then the ten frame times */
    serve(qts, false);
    qtest_clock_step(qts, 10000 * (int64_t)MS + 9 * (int64_t)FRAME_NS);
    g_assert_false(took(qts));
    qtest_clock_step(qts, 3 * (int64_t)FRAME_NS);
    g_assert_true(took(qts));
    qtest_quit(qts);
}

#define PROG            0x80010000
#define PROG_STATUS     0x00500000      /* what the program puts in Status */

/* A kernel that keeps CP0 Status at the word at PROG_STATUS */
static char *status_kernel(void)
{
    static const uint32_t code[] = {
        0x3c108050,                     /* lui s0, 0x8050 */
        0x8e080000,                     /* lw t0, 0(s0) */
        0x40886000,                     /* mtc0 t0, Status */
        0x000000c0,                     /* ehb */
        0x1000fffc,                     /* b the lw */
        0x00000000,                     /* nop */
    };
    uint8_t img[64 + sizeof(code)] = { 0 };
    char *path;
    int fd = g_file_open_tmp("ingenic-ivdc-pace-XXXXXX", &path, NULL);

    stl_be_p(img, 0x27051956);
    stl_be_p(img + 12, sizeof(code));
    stl_be_p(img + 16, PROG);
    stl_be_p(img + 20, PROG);
    img[28] = 5;                        /* Linux */
    img[29] = 5;                        /* MIPS */
    img[30] = 2;                        /* kernel */
    for (unsigned i = 0; i < ARRAY_SIZE(code); i++) {
        stl_le_p(img + 64 + 4 * i, code[i]);
    }
    g_assert(write(fd, img, sizeof(img)) == sizeof(img));
    close(fd);
    return path;
}

/* Whether a frame comes within @ms of the host's time */
static bool took_within(QTestState *qts, int ms)
{
    for (int64_t end = g_get_monotonic_time() + ms * 1000;
         g_get_monotonic_time() < end; g_usleep(5000)) {
        if (took(qts)) {
            return true;
        }
    }
    return false;
}

/*
 * The guest's CPU runs, on the host's clock: as long as it has interrupts
 * off the channels may still be set up, and then the ten frame times count
 */
static void test_switch_masked(void)
{
    g_autofree char *img = status_kernel();
    QTestState *qts = qtest_initf("-machine ingenic-t23 -accel tcg "
                                  "-kernel %s "
                                  "-device image-sensor,model=jxq03,bus=i2c0,"
                                  "fps=25 -device image-sensor,model=jxq03,"
                                  "bus=i2c0,address=0x32,input=1,fps=25", img);

    qtest_writel(qts, CPM_CLKGR0, 0);
    qtest_writel(qts, CPM_CLKGR1, 0);
    /* MPLL / 3, as the vendor loader has it: the reset value stalls the SoC */
    qtest_writel(qts, CPM_VPUCDR, 0x60000002);
    qtest_writel(qts, ISP_CH_EN, 1);
    qtest_writel(qts, ISP_VIC_SWITCH, 0x80010001);
    serve(qts, true);
    qtest_writel(qts, ISP_VIC, 1);
    g_assert_true(took_within(qts, 20000));

    /* interrupts off (IE clear, then EXL set): 25 frame times each */
    serve(qts, false);
    g_assert_false(took_within(qts, 1000));
    qtest_writel(qts, PROG_STATUS, 0x3);
    g_assert_false(took_within(qts, 1000));
    /* on */
    qtest_writel(qts, PROG_STATUS, 0x1);
    g_assert_true(took_within(qts, 20000));

    /* off again, and set up: at once */
    qtest_writel(qts, PROG_STATUS, 0);
    serve(qts, false);
    g_assert_false(took_within(qts, 1000));
    for (int n = 0; n < 3; n++) {
        qtest_writel(qts, ISP_CH0 + n * 0x100 + 0x44, 0);
    }
    g_assert_true(took_within(qts, 5000));
    qtest_quit(qts);
    unlink(img);
}

static void test_switch(void)
{
    QTestState *qts = qtest_init("-machine ingenic-t23 "
                                 "-global ingenic-t31.mipi-switch=7 "
                                 "-device image-sensor,model=jxq03,bus=i2c0,"
                                 "fps=25 -device image-sensor,model=jxq03,"
                                 "bus=i2c0,address=0x32,input=1,fps=25");

    switch_hold(qts);
    qtest_quit(qts);
}

/*
 * Two sensors on a T23 need no switch GPIO given: its one VIC can only see
 * the second through one, and the dual-sensor driver has the VIC flip it.
 * Without that the VIC took the first sensor's frames only, the driver's
 * per-sensor buffer lists got crossed and every stream froze after a few
 * frames ("vb is null")
 */
static void test_switch_auto(void)
{
    QTestState *qts = qtest_init("-machine ingenic-t23 "
                                 "-device image-sensor,model=jxq03,bus=i2c0,"
                                 "fps=25 -device image-sensor,model=jxq03,"
                                 "bus=i2c0,address=0x32,input=1,fps=25");

    qtest_writel(qts, ISP_VIC_SWITCH, 0x80010001);
    switch_hold(qts);
    qtest_quit(qts);
}

/* A frame's first row of luma */
static void row(QTestState *qts, uint8_t *y)
{
    qtest_memread(qts, BUF_Y, y, BARS);
}

/* Frames alternate sensors: input 1's picture is input 0's mirrored */
static void test_switch_turns(void)
{
    QTestState *qts = qtest_init("-machine ingenic-t23 "
                                 "-device image-sensor,model=jxq03,bus=i2c0,"
                                 "fps=25 -device image-sensor,model=jxq03,"
                                 "bus=i2c0,address=0x32,input=1,fps=25");
    uint8_t f[4][BARS];

    qtest_writel(qts, CPM_CLKGR0, 0);
    qtest_writel(qts, CPM_CLKGR1, 0);
    qtest_writel(qts, ISP_CH_EN, 1);
    qtest_writel(qts, ISP_VIC_SWITCH, 0x80010001);
    serve(qts, true);
    qtest_writel(qts, ISP_VIC, 1);
    for (int i = 0; i < 4; i++) {
        qtest_clock_step(qts, FRAME_NS + 2 * MS);
        g_assert_true(took(qts));
        row(qts, f[i]);
        serve(qts, true);
    }
    /* a bar's edge samples, which the picture's dither leaves alone */
    for (int x = 7; x < BARS; x += 8) {
        g_assert_cmpint(f[0][x], ==, f[2][x]);
        g_assert_cmpint(f[1][x], ==, f[3][x]);
        g_assert_cmpint(f[0][x], ==, f[1][BARS - 1 - x]);
    }
    g_assert_cmpint(f[0][7], !=, f[1][7]);
    qtest_quit(qts);
}

/* Whether a frame has started on the T32's IVDC since the last call */
static bool t32_frame(QTestState *qts)
{
    uint32_t sta = qtest_readl(qts, T32_IVDC + 0x44);

    qtest_writel(qts, T32_IVDC + 0x54, sta);
    return sta & INT_FRM_START;
}

static void t32_push(QTestState *qts, uint32_t size)
{
    qtest_writel(qts, T32_ISP_CH0 + 0x04, size);
    qtest_writel(qts, T32_ISP_CH0 + 0x30, 0x80000000);
    qtest_writel(qts, T32_ISP_CH0 + 0x50, 0x81000000);
}

static void test_t32_serve(void)
{
    QTestState *qts = qtest_init("-machine ingenic-t32 -device image-sensor,"
                                 "model=jxq03,bus=i2c0,fps=25");

    qtest_writel(qts, CPM_CLKGR0, 0);
    qtest_writel(qts, CPM_CLKGR1, 0);
    qtest_writel(qts, CPM_CIMCDR, 0);
    qtest_writel(qts, T32_IVDC + 0x10, 64 << 16);
    qtest_writel(qts, T32_IVDC + 0x40, 0xffffffff);
    qtest_writel(qts, T32_ISP_CH_EN, 1);
    for (int i = 0; i < 3; i++) {
        t32_push(qts, 64 << 16 | 64);
    }
    qtest_writel(qts, T32_ISP_VIC, 1);
    qtest_clock_step(qts, FRAME_NS);
    g_assert_true(t32_frame(qts));

    /* an encoder takes each; the driver has not read the done entry */
    qtest_writel(qts, T32_IVDC + 0x70, 1);
    qtest_clock_step(qts, FRAME_NS + 4 * MS);
    g_assert_false(t32_frame(qts));
    qtest_clock_step(qts, 2 * FRAME_NS);
    g_assert_false(t32_frame(qts));

    /* read: the held frame goes at once */
    qtest_readl(qts, T32_ISP_CH0 + 0x38);
    qtest_clock_step(qts, 2 * MS);
    g_assert_true(t32_frame(qts));

    /* four frame times at most, for a guest that never reads: the frame */
    /* then comes, and is dropped with the last one's done unread */
    qtest_writel(qts, T32_IVDC + 0x70, 1);
    qtest_writel(qts, T32_VIC_CLR, 0x11);
    qtest_clock_step(qts, 3 * FRAME_NS);
    g_assert_cmphex(qtest_readl(qts, T32_VIC_STA) & 1, ==, 0);
    qtest_clock_step(qts, 2 * FRAME_NS);
    g_assert_cmphex(qtest_readl(qts, T32_VIC_STA) & 1, ==, 1);
    g_assert_false(t32_frame(qts));
    qtest_quit(qts);
}

static void test_t32_scaled(void)
{
    QTestState *qts = qtest_init("-machine ingenic-t32 -device image-sensor,"
                                 "model=jxq03,bus=i2c0,fps=25");

    qtest_writel(qts, CPM_CLKGR0, 0);
    qtest_writel(qts, CPM_CLKGR1, 0);
    qtest_writel(qts, CPM_CIMCDR, 0);
    qtest_writel(qts, T32_IVDC + 0x10, 64 << 16);
    qtest_writel(qts, T32_IVDC + 0x40, 0xffffffff);
    qtest_writel(qts, T32_ISP_STATS_SIZE, 64 << 16 | 64);
    qtest_writel(qts, T32_ISP_CH_EN, 1);
    for (int i = 0; i < 3; i++) {
        t32_push(qts, 32 << 16 | 32);
    }
    qtest_writel(qts, T32_ISP_VIC, 1);
    qtest_writel(qts, T32_IVDC + 0x70, 1);
    qtest_clock_step(qts, 5 * FRAME_NS);
    g_assert_false(t32_frame(qts));
    g_assert_cmphex(qtest_readl(qts, T32_ISP_CH0 + 0x3c) & 1, ==, 1);

    /* the frame's own size: it goes out, from the buffers still queued */
    qtest_writel(qts, T32_ISP_CH0 + 0x04, 64 << 16 | 64);
    qtest_clock_step(qts, 2 * FRAME_NS);
    g_assert_true(t32_frame(qts));
    qtest_quit(qts);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    qtest_add_func("ingenic-ivdc-pace/t23/line-event", test_line_event);
    qtest_add_func("/ingenic-ivdc-pace/t23/hold", test_hold);
    qtest_add_func("/ingenic-ivdc-pace/t23/switch", test_switch);
    qtest_add_func("/ingenic-ivdc-pace/t23/switch-auto", test_switch_auto);
    qtest_add_func("/ingenic-ivdc-pace/t23/switch-turns", test_switch_turns);
    qtest_add_func("/ingenic-ivdc-pace/t23/switch-stall", test_switch_stall);
    qtest_add_func("/ingenic-ivdc-pace/t23/switch-starved",
                   test_switch_starved);
    qtest_add_func("/ingenic-ivdc-pace/t23/switch-masked",
                   test_switch_masked);
    qtest_add_func("/ingenic-ivdc-pace/t32/serve", test_t32_serve);
    qtest_add_func("/ingenic-ivdc-pace/t32/scaled", test_t32_scaled);
    return g_test_run();
}
