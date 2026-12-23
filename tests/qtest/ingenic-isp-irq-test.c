/*
 * QTest testcase for when a T31's and a T41's ISP and VIC raise their
 * interrupts
 *
 * As a T31X (gc2053, 1080p at 30 fps) raises them, timed from user space
 * against /proc/interrupts over 120 frames: the VIC's interrupt (isp-w02)
 * once a frame, as it takes the frame in, and the core's frame start 0.53
 * to 0.79 ms after it; the frame's statistics, channel dones and frame
 * end as 6 to 9 interrupts of the core (isp-m0) within about 165 us at
 * its end, 1.8 to 2.1 ms before the next frame's VIC interrupt. tx-isp
 * serves every one of its blocks from either line, so a VIC bit raised
 * with the core's is cleared before the VIC's line is taken. The model
 * raises the end's bits together: their order and spacing inside the
 * 165 us were not seen.
 *
 * Copyright (C) 2026 Andy <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "libqtest.h"
#include "qobject/qdict.h"

#define ISP             0x13300000
#define CPM_CLKGR0      0x10000020
#define INT_STA         0x0b4
#define INT_CLR         0x0b8
#define CH_EN           0x9804
#define CH0             0x9900
#define VIC_CTRL        0xe0000
#define VIC_STA         0xe01e0
#define VIC_CLR         0xe01f0
#define FRAME_NS        40000000        /* fps=25 */
#define END_NS          (FRAME_NS / 16 * 15)
#define US              1000
#define MS              1000000
#define BUF             0x00400000
#define AE_BUF          0x01030000
#define AWB_BUF         0x01080000      /* 4 buffers of 4 KiB */

#define FRAME_START     (1u << 12)
#define FRAME_END       (1u << 13)
#define CH0_DONE        (1u << 0)
#define AE_ZONES        (1u << 26)
#define AE_HIST         (1u << 27)
#define AWB             (1u << 30)

static QTestState *start(void)
{
    QTestState *qts = qtest_init("-machine ingenic-t31 -device image-sensor,"
                                 "model=jxq03,bus=i2c0,fps=25");

    qtest_writel(qts, CPM_CLKGR0, 0);
    qtest_writel(qts, ISP + 0x4, 1920 << 16 | 1080);
    /* AE: its zones and histogram */
    qtest_writel(qts, ISP + 0xa004, 0xf001f001);
    for (int i = 0; i < 4; i++) {
        qtest_writel(qts, ISP + 0xa008 + i * 4, 0x40404040);
        qtest_writel(qts, ISP + 0xa018 + i * 4, 0x24242424);
    }
    qtest_writel(qts, ISP + 0xa02c, AE_BUF);
    qtest_writel(qts, ISP + 0xa03c, AE_BUF + 0x1000);
    qtest_writel(qts, ISP + 0xa000, 1);
    /* AWB */
    qtest_writel(qts, ISP + 0xb004, 15u << 28 | 1 << 16 | 15 << 12 | 1);
    for (int i = 0; i < 4; i++) {
        qtest_writel(qts, ISP + 0xb008 + i * 4, 0x40404040);
        qtest_writel(qts, ISP + 0xb018 + i * 4, 0x24242424);
        qtest_writel(qts, ISP + 0xb03c + i * 4, AWB_BUF + i * 0x1000);
    }
    qtest_writel(qts, ISP + 0xb038, 1 << 16 | 240 << 8 | 9);
    qtest_writel(qts, ISP + 0xb04c, 3);
    qtest_writel(qts, ISP + 0xb000, 1);
    /* channel 0, 64x64, one buffer */
    qtest_writel(qts, ISP + CH0 + 0x00, 64 << 16 | 64);
    qtest_writel(qts, ISP + CH0 + 0x80, 64);
    qtest_writel(qts, ISP + CH0 + 0x98, 64);
    qtest_writel(qts, ISP + CH0 + 0x6c, BUF);
    qtest_writel(qts, ISP + CH0 + 0x84, BUF + 0x1000);
    qtest_writel(qts, ISP + CH_EN, 1);
    return qts;
}

static uint32_t sta(QTestState *qts)
{
    return qtest_readl(qts, ISP + INT_STA);
}

/*
 * The VIC's bit as it takes the frame in, the core's frame start a few
 * lines on, the statistics not before the frame's end
 */
static void test_start(void)
{
    QTestState *qts = start();

    qtest_writel(qts, ISP + VIC_CTRL, 1);
    g_assert_cmphex(qtest_readl(qts, ISP + VIC_STA) & 1, ==, 1);
    g_assert_cmphex(sta(qts), ==, 0);
    qtest_clock_step(qts, 2 * MS);
    g_assert_cmphex(sta(qts), ==, FRAME_START);
    qtest_clock_step(qts, END_NS - 2 * MS - US);
    g_assert_cmphex(sta(qts), ==, FRAME_START);
    qtest_quit(qts);
}

/*
 * The frame's end: the statistics, the channel's done and the frame end
 * together, none of them before it
 */
static void test_end(void)
{
    QTestState *qts = start();

    qtest_writel(qts, ISP + VIC_CTRL, 1);
    qtest_clock_step(qts, 2 * MS);
    qtest_writel(qts, ISP + INT_CLR, sta(qts));
    qtest_writel(qts, ISP + VIC_CLR, 1);
    qtest_clock_step(qts, END_NS - 2 * MS - US);
    g_assert_cmphex(sta(qts), ==, 0);
    qtest_clock_step(qts, US);
    g_assert_cmphex(sta(qts), ==, AE_ZONES | AE_HIST | AWB | CH0_DONE |
                                  FRAME_END);
    qtest_writel(qts, ISP + INT_CLR, sta(qts));
    /* the next frame: the VIC's bit first, again */
    qtest_clock_step(qts, FRAME_NS - END_NS);
    g_assert_cmphex(qtest_readl(qts, ISP + VIC_STA) & 1, ==, 1);
    g_assert_cmphex(sta(qts), ==, 0);
    qtest_quit(qts);
}

static void wait_status(QTestState *qts, const char *key, const char *busy)
{
    for (int i = 0; i < 6000; i++) {
        QDict *rsp = qtest_qmp(qts, "{ 'execute': %s }", key);
        QDict *ret = qdict_get_qdict(rsp, "return");
        const char *st = qdict_get_try_str(ret, "status");
        bool done = st && strcmp(st, busy) && strcmp(st, "setup") &&
                    strcmp(st, "device");

        if (done) {
            g_assert_cmpstr(st, !=, "failed");
            qobject_unref(rsp);
            return;
        }
        qobject_unref(rsp);
        g_usleep(10000);
    }
    g_assert_not_reached();
}

/*
 * Saved while the frame start waits: the loading QEMU raises it, and not
 * at once
 */
static void test_migrate(void)
{
    g_autofree char *path = g_strdup_printf("%s/ingenic-isp-irq-%d.state",
                                            g_get_tmp_dir(), getpid());
    g_autofree char *uri = g_strdup_printf("file:%s", path);
    QTestState *src = start(), *dst;

    qtest_writel(src, ISP + VIC_CTRL, 1);
    qtest_clock_step(src, 100 * US);
    g_assert_cmphex(sta(src), ==, 0);
    qtest_qmp_assert_success(src, "{ 'execute': 'stop' }");
    qtest_qmp_assert_success(src, "{ 'execute': 'migrate', 'arguments': "
                             "{ 'uri': %s } }", uri);
    wait_status(src, "query-migrate", "active");

    dst = qtest_initf("-machine ingenic-t31 -device image-sensor,"
                      "model=jxq03,bus=i2c0,fps=25 -incoming %s", uri);
    wait_status(dst, "query-status", "inmigrate");
    qtest_qmp_assert_success(dst, "{ 'execute': 'cont' }");
    g_assert_cmphex(sta(dst), ==, 0);
    qtest_clock_step(dst, 2 * MS);
    g_assert_cmphex(sta(dst), ==, FRAME_START);

    qtest_quit(dst);
    qtest_quit(src);
    unlink(path);
}

/*
 * A T41's frame, as polled on a T41NQ (gc4023) and a T41LQ (gc5603), both
 * at 30 fps: the driver's handler finds the core's bits in seven steps and
 * the VIC's in two
 */
#define T41_SIZE        (2560 << 16 | 1440)
#define T41_FIRST       (135 * MS)
#define T41_FRAME       (50 * MS)       /* fps=20 */
#define T41_A           0x40020         /* the core's enable, clear, status */
#define T41_B           0x400a0         /* its modules' done */
#define T41_C           0x400b0         /* its DMAs' */
#define T41_VIC         0x80000
#define T41_AE          (1u << 4 | 1u << 5)
#define T41_LCE         (1u << 8)       /* on at reset */
#define T41_START       (1u << 20)
#define T41_STEP_WAIT   (2 * MS)

static QTestState *t41_start(const char *args)
{
    QTestState *qts = qtest_initf("-machine ingenic-t41 -device image-sensor,"
                                  "model=gc4023,bus=i2c0,fps=20 %s", args);

    qtest_writel(qts, CPM_CLKGR0, 0);
    qtest_writel(qts, 0x10000090, qtest_readl(qts, 0x10000090) & ~(1u << 27));
    qtest_writel(qts, ISP + 0x80, T41_SIZE);
    qtest_writel(qts, ISP + T41_VIC + 0x4, T41_SIZE);
    /* AE */
    qtest_writel(qts, ISP + 0x19004, 0xf001f001);
    for (int i = 0; i < 4; i++) {
        qtest_writel(qts, ISP + 0x19008 + i * 4, 0x40404040);
        qtest_writel(qts, ISP + 0x19018 + i * 4, 0x24242424);
    }
    qtest_writel(qts, ISP + 0x1902c, AE_BUF);
    qtest_writel(qts, ISP + 0x1903c, AE_BUF + 0x1000);
    qtest_writel(qts, ISP + 0x19000, 1);
    /* channel 0, 64x64, one buffer */
    qtest_writel(qts, ISP + 0xf0100, 64 << 16 | 64);
    qtest_writel(qts, ISP + 0xf012c, 64 << 16 | 64);
    qtest_writel(qts, ISP + 0xf0180, 64);
    qtest_writel(qts, ISP + 0xf0198, 64);
    qtest_writel(qts, ISP + 0xf0010, 1);
    qtest_writel(qts, ISP + 0xf0008, 1);
    qtest_writel(qts, ISP + 0x40, 1u << 20);    /* no lens correction */
    qtest_writel(qts, ISP + 0x1000, 1);
    /* as tx-isp enables them */
    qtest_writel(qts, ISP + T41_VIC + 0x1e8, 0);
    qtest_writel(qts, ISP + T41_A, 0xfffeffff);
    qtest_writel(qts, ISP + T41_B, ~0u);
    qtest_writel(qts, ISP + T41_C, 0x3f);
    qtest_writel(qts, ISP + T41_VIC, 1);
    return qts;
}

/* The buffer again, its done read */
static void t41_push(QTestState *qts)
{
    qtest_readl(qts, ISP + 0xf0174);
    qtest_readl(qts, ISP + 0xf018c);
    qtest_writel(qts, ISP + 0xf016c, BUF);
    qtest_writel(qts, ISP + 0xf0184, BUF + 0x1000);
}

typedef struct T41Step {
    uint32_t a, b, c, vic;
    int64_t at;
} T41Step;

/* A word's status, acknowledged as the driver does */
static uint32_t t41_ack(QTestState *qts, uint32_t word)
{
    uint32_t v = qtest_readl(qts, ISP + word + 8);

    qtest_writel(qts, ISP + word + 4, v);
    return v;
}

static bool t41_serve(QTestState *qts, T41Step *st)
{
    st->vic = qtest_readl(qts, ISP + T41_VIC + 0x1e0);
    qtest_writel(qts, ISP + T41_VIC + 0x1f0, st->vic);
    st->a = t41_ack(qts, T41_A);
    st->b = t41_ack(qts, T41_B);
    st->c = t41_ack(qts, T41_C);
    return st->a || st->b || st->c || st->vic;
}

/* Serves for @ns, looking every 10 us; what each look that found bits had */
static unsigned t41_run(QTestState *qts, int64_t ns, T41Step *st, unsigned max)
{
    unsigned n = 0;

    for (int64_t t = 0; t < ns; t += 10 * US) {
        g_assert_cmpuint(n, <, max);
        if (t41_serve(qts, &st[n])) {
            st[n++].at = t;
        }
        qtest_clock_step(qts, 10 * US);
    }
    return n;
}

static T41Step t41_all(const T41Step *st, unsigned n)
{
    T41Step all = { 0 };

    for (unsigned i = 0; i < n; i++) {
        all.a |= st[i].a;
        all.b |= st[i].b;
        all.c |= st[i].c;
        all.vic |= st[i].vic;
    }
    return all;
}

static void t41_check(const T41Step *st, unsigned n)
{
    static const T41Step want[] = {
        { .a = T41_AE },
        { .b = 0x3800013e, .vic = 1 },
        { .a = T41_LCE, .b = 0x4403fec0, .c = 0xd },
        { .a = 1, .b = 0x82fc0000 & 0x7effffff },
        { .vic = 1 << 4 },
        { .b = 1 },
        { .a = T41_START },
    };

    for (unsigned i = 0; i < n; i++) {
        g_assert_cmphex(st[i].a, ==, want[i].a);
        g_assert_cmphex(st[i].b, ==, want[i].b);
        g_assert_cmphex(st[i].c, ==, want[i].c);
        g_assert_cmphex(st[i].vic, ==, want[i].vic);
    }
    /* the frame done some 0.6 ms on, its last bits before the next's start */
    g_assert_cmpint(st[1].at - st[0].at, >, 500 * US);
    g_assert_cmpint(st[1].at - st[0].at, <, 1000 * US);
    g_assert_cmpint(st[3].at - st[1].at, <, 400 * US);
}

static void test_t41_steps(void)
{
    QTestState *qts = t41_start("");
    T41Step st[16];

    /* the first frame's starts come with it: none came before */
    t41_push(qts);
    qtest_clock_step(qts, T41_FIRST);
    g_assert_true(t41_serve(qts, &st[0]));
    g_assert_cmphex(st[0].a, ==, T41_AE | T41_START);
    g_assert_cmphex(st[0].b, ==, 1);
    g_assert_cmphex(st[0].vic, ==, 1 << 4);
    t41_run(qts, T41_FRAME - 20 * US, st, ARRAY_SIZE(st));

    for (int f = 0; f < 3; f++) {
        t41_push(qts);
        t41_check(st, t41_run(qts, T41_FRAME, st, ARRAY_SIZE(st)));
    }
    qtest_quit(qts);
}

/* A step waits for the last one to be served, but not for ever */
static void test_t41_unserved(void)
{
    QTestState *qts = t41_start("");
    T41Step st, last[16];

    qtest_clock_step(qts, T41_FIRST);
    t41_run(qts, T41_FRAME - 10 * US, last, ARRAY_SIZE(last));
    qtest_clock_step(qts, 100 * US);
    g_assert_cmphex(qtest_readl(qts, ISP + T41_A + 8), ==, T41_AE);
    qtest_clock_step(qts, MS);
    g_assert_cmphex(qtest_readl(qts, ISP + T41_VIC + 0x1e0), ==, 0);
    /* seven waits, and the sensor's blanking */
    qtest_clock_step(qts, 7 * T41_STEP_WAIT + 14 * MS);
    g_assert_true(t41_serve(qts, &st));
    g_assert_cmphex(st.a, ==, T41_AE | T41_LCE | T41_START);
    g_assert_cmphex(st.b, ==, 0x7effffff);
    g_assert_cmphex(st.c, ==, 0xd);
    g_assert_cmphex(st.vic, ==, 0x11);
    qtest_quit(qts);
}

/* A VIC stopped in a frame's steps raises no more of them */
static void test_t41_stop(void)
{
    QTestState *qts = t41_start("");
    T41Step st[16];

    qtest_clock_step(qts, T41_FIRST);
    g_assert_true(t41_serve(qts, &st[0]));
    qtest_writel(qts, ISP + T41_VIC, 1 << 1);           /* reset */
    g_assert_cmpuint(t41_run(qts, 15 * MS, st, ARRAY_SIZE(st)), ==, 0);
    qtest_quit(qts);
}

/*
 * The handler of one frame still at work in the next's passes, when the
 * BQL is out: its acknowledgements of the modules' and DMAs' words take
 * effect at once, and none of them is made again after the frame's own bits
 */
static void test_ack_in_pass(const void *data)
{
    bool t41 = data;
    QTestState *qts;
    T41Step st, run[16];
    QDict *rsp;

    if (t41) {
        qts = t41_start("-global ingenic-isp.x-poke="
                        "0x400a4=0xffffffff,0x400b4=0xffffffff");
        qtest_clock_step(qts, T41_FIRST + 5 * MS);
    } else {
        qts = qtest_init("-machine ingenic-t40 -device image-sensor,"
                         "model=jxq03,bus=i2c0,fps=20 -global ingenic-isp."
                         "x-poke=0x400a4=0xffffffff");
        qtest_writel(qts, CPM_CLKGR0, 0);
        qtest_writel(qts, ISP + 0x80, 1920 << 16 | 1080);
        qtest_writel(qts, ISP + 0x19004, 0xf001f001);
        for (int i = 0; i < 4; i++) {
            qtest_writel(qts, ISP + 0x19008 + i * 4, 0x40404040);
            qtest_writel(qts, ISP + 0x19018 + i * 4, 0x24242424);
        }
        qtest_writel(qts, ISP + 0x1902c, AE_BUF);
        qtest_writel(qts, ISP + 0x1903c, AE_BUF + 0x1000);
        qtest_writel(qts, ISP + 0x19000, 1);
        qtest_writel(qts, ISP + T41_B, ~0u);
        qtest_writel(qts, ISP + T41_VIC, 1);
    }
    /* unserved until the next frame's passes */
    qtest_clock_step(qts, T41_FRAME - (t41 ? 4 * MS : 0));
    rsp = qtest_qmp(qts, "{'execute': 'qom-get', 'arguments': {'path': "
                    "'/machine/soc/isp', 'property': 'x-poke-passes'}}");
    g_assert_cmpint(qdict_get_int(rsp, "return"), >, 0);
    qobject_unref(rsp);
    t41_serve(qts, &st);
    if (t41) {
        /* the last frame's are gone, its own are to come */
        g_assert_cmphex(st.b, ==, 0);
        g_assert_cmphex(st.c, ==, 0);
        st = t41_all(run, t41_run(qts, 20 * MS, run, ARRAY_SIZE(run)));
        g_assert_cmphex(st.b, ==, 0x7effffff);
        g_assert_cmphex(st.c, ==, 0xd);
    } else {
        g_assert_cmphex(st.b, ==, 1u << 25 | 1u << 27 | 1u << 29);
    }
    qtest_quit(qts);
}

/* Saved between two steps: the loading QEMU goes on with the next */
static void test_t41_migrate(void)
{
    g_autofree char *path = g_strdup_printf("%s/ingenic-isp-irq-t41-%d.state",
                                            g_get_tmp_dir(), getpid());
    g_autofree char *uri = g_strdup_printf("file:%s", path);
    QTestState *src = t41_start(""), *dst;
    T41Step st[16], all;
    unsigned n;

    qtest_clock_step(src, T41_FIRST);
    g_assert_true(t41_serve(src, st));
    qtest_qmp_assert_success(src, "{ 'execute': 'stop' }");
    qtest_qmp_assert_success(src, "{ 'execute': 'migrate', 'arguments': "
                             "{ 'uri': %s } }", uri);
    wait_status(src, "query-migrate", "active");

    dst = qtest_initf("-machine ingenic-t41 -device image-sensor,"
                      "model=gc4023,bus=i2c0,fps=20 -incoming %s", uri);
    wait_status(dst, "query-status", "inmigrate");
    qtest_qmp_assert_success(dst, "{ 'execute': 'cont' }");
    /* qtest's clock starts at 0 again */
    qtest_clock_step(dst, T41_FIRST);
    g_assert_false(t41_serve(dst, st));
    n = t41_run(dst, 15 * MS, st, ARRAY_SIZE(st));
    g_assert_cmpuint(n, ==, 6);
    all = t41_all(st, n);
    g_assert_cmphex(all.a, ==, T41_LCE | T41_START);
    g_assert_cmphex(all.b, ==, 0x7effffff);
    g_assert_cmphex(all.c, ==, 0xd);
    g_assert_cmphex(all.vic, ==, 0x11);

    qtest_quit(dst);
    qtest_quit(src);
    unlink(path);
}

/*
 * The LCE's two banks fill in turn, one still unread not again. Handed back
 * in the next frames' passes, as above, bank 0 is free for the third frame
 */
static void test_lce_bank_in_pass(void)
{
    QTestState *qts = t41_start("-global ingenic-isp.x-poke=0xe010=1");

    qtest_clock_step(qts, T41_FIRST + 5 * MS);
    g_assert_cmphex(qtest_readl(qts, ISP + 0xe014) & 0x101, ==, 0x001);
    qtest_clock_step(qts, T41_FRAME);
    g_assert_cmphex(qtest_readl(qts, ISP + 0xe014) & 0x101, ==, 0x100);
    qtest_clock_step(qts, T41_FRAME);
    g_assert_cmphex(qtest_readl(qts, ISP + 0xe014) & 0x101, ==, 0x101);
    qtest_quit(qts);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    qtest_add_func("/ingenic-isp-irq/t31/start", test_start);
    qtest_add_func("/ingenic-isp-irq/t31/end", test_end);
    qtest_add_func("/ingenic-isp-irq/t31/migrate", test_migrate);
    qtest_add_func("/ingenic-isp-irq/t41/steps", test_t41_steps);
    qtest_add_func("/ingenic-isp-irq/t41/unserved", test_t41_unserved);
    qtest_add_func("/ingenic-isp-irq/t41/stop", test_t41_stop);
    qtest_add_func("/ingenic-isp-irq/t41/migrate", test_t41_migrate);
    qtest_add_data_func("/ingenic-isp-irq/t41/ack-in-pass", (void *)true,
                        test_ack_in_pass);
    qtest_add_data_func("/ingenic-isp-irq/t40/ack-in-pass", NULL,
                        test_ack_in_pass);
    qtest_add_func("/ingenic-isp-irq/t41/lce-bank-in-pass",
                   test_lce_bank_in_pass);
    return g_test_run();
}
