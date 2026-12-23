/*
 * QTest testcase for the SigmaStar Infinity6C's command queues (CMDQ)
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

/*
 * Engine 0 (bank 0x1120, group A, main intc line 17) in ring mode, its
 * ring in DRAM at MIU 0x00100000 with the MIU MMU off. Its commands
 * write RIU storage in the scaler's job bank 0x121E, as the MI layer's
 * jobs do: plain and masked writes, a poll, a wait on the trigger bus
 * that an event completes, a wait that times out, and the idle and
 * timeout status with the line. Saved while it runs or waits, it goes on
 * after the load.
 */

#include "qemu/osdep.h"
#include "libqtest.h"
#include "sigmastar-i6c-migrate.h"

#define RIU                 0x1F000000
#define REG(bank, r)        (RIU + (bank) * 0x200 + (r) * 4)
#define FIELD(bank, r)      ((bank) * 0x80 + (r))
#define INTC_IRQ_MASK(k)    REG(0x1009, 0x54 + (k) / 16)
#define SPI_IRQ(k)          (32 + (k))
#define CMDQ_LINE           17

#define CMDQ(r)             REG(0x1120, (r))
#define CMDQ1(r)            REG(0x1123, (r))
#define MODE                0x02
#define TRIGGER             0x03
#define START_L             0x04
#define END_L               0x06
#define WP_L                0x08
#define RP_L                0x0a
#define TIMEOUT_L           0x28
#define TIMEOUT_H           0x29
#define RESET               0x31
#define ERR_CMD_H           0x3d
#define FINAL               0x44
#define RAW                 0x45
#define MASK                0x47
#define CLEAR               0x48

#define STS_TIMEOUT         0x0100
#define STS_IDLE            0x0800

#define JOB                 0x121E
#define FENCE               0x58
#define DONE                0x59

#define DRAM                0x20000000
#define RING_MIU            0x00100000
#define RING_SIZE           0x1000

#define WRITE(f, v, keep)   (0x10000000ULL << 32 | (uint64_t)(f) << 32 | \
                             (uint32_t)(v) << 16 | (keep))
#define POLL_EQ(f, v, keep) (0x30000000ULL << 32 | (uint64_t)(f) << 32 | \
                             (uint32_t)(v) << 16 | (keep))
#define WAIT(slots)         (0x20000000ULL << 32 | (~(slots) & 0xffff))
#define NOP                 0ULL

typedef struct {
    QTestState *qts;
    uint32_t wp;            /* MIU address of the next command */
} Ring;

static void ring_init(Ring *r)
{
    QTestState *qts = qtest_init("-machine ssc377d");

    r->qts = qts;
    r->wp = RING_MIU;
    qtest_irq_intercept_in(qts, "/machine/gic");
    qtest_writew(qts, INTC_IRQ_MASK(CMDQ_LINE),
                 0xffff & ~(1 << (CMDQ_LINE % 16)));
    qtest_writew(qts, CMDQ(START_L), RING_MIU >> 4 & 0xffff);
    qtest_writew(qts, CMDQ(START_L + 1), RING_MIU >> 20);
    qtest_writew(qts, CMDQ(END_L),
                 (RING_MIU + RING_SIZE - 16) >> 4 & 0xffff);
    qtest_writew(qts, CMDQ(END_L + 1), (RING_MIU + RING_SIZE - 16) >> 20);
    qtest_writew(qts, CMDQ(MODE), 0x0004);
    qtest_writew(qts, CMDQ(RESET), 0);
    qtest_writew(qts, CMDQ(RESET), 1);
    qtest_writew(qts, CMDQ(WP_L), RING_MIU >> 4 & 0xffff);
    qtest_writew(qts, CMDQ(WP_L + 1), RING_MIU >> 20);
}

/* Commands are word0 then word1; the write pointer moves by 16 bytes */
static void ring_put(Ring *r, uint64_t cmd)
{
    qtest_writel(r->qts, DRAM + r->wp, cmd);
    qtest_writel(r->qts, DRAM + r->wp + 4, cmd >> 32);
    r->wp += 8;
}

static void ring_kick(Ring *r)
{
    if (r->wp & 8) {
        ring_put(r, NOP);
    }
    qtest_writew(r->qts, CMDQ(WP_L), r->wp >> 4 & 0xffff);
    qtest_writew(r->qts, CMDQ(WP_L + 1), r->wp >> 20);
    qtest_writew(r->qts, CMDQ(TRIGGER), 0x0002);
    qtest_clock_step(r->qts, 1);
}

static uint32_t rp(Ring *r)
{
    return (qtest_readw(r->qts, CMDQ(RP_L)) |
            qtest_readw(r->qts, CMDQ(RP_L + 1)) << 16) << 4;
}

static uint16_t job(Ring *r, int reg)
{
    return qtest_readw(r->qts, REG(JOB, reg));
}

static void test_write(void)
{
    Ring r;

    ring_init(&r);
    qtest_writew(r.qts, REG(JOB, DONE), 0x00ff);
    ring_put(&r, WRITE(FIELD(JOB, FENCE), 0x1234, 0));
    ring_put(&r, WRITE(FIELD(JOB, DONE), 0xab00, 0x00ff));
    ring_put(&r, POLL_EQ(FIELD(JOB, FENCE), 0x1234, 0));
    ring_kick(&r);
    g_assert_cmphex(job(&r, FENCE), ==, 0x1234);
    g_assert_cmphex(job(&r, DONE), ==, 0xabff);
    g_assert_cmphex(rp(&r), ==, r.wp);
    g_assert_cmphex(qtest_readw(r.qts, CMDQ(RAW)) & STS_IDLE, ==, STS_IDLE);

    /* Idle raises the line once unmasked */
    g_assert_false(qtest_get_irq(r.qts, SPI_IRQ(CMDQ_LINE)));
    qtest_writew(r.qts, CMDQ(MASK), 0xffff & ~STS_IDLE);
    g_assert_true(qtest_get_irq(r.qts, SPI_IRQ(CMDQ_LINE)));
    g_assert_cmphex(qtest_readw(r.qts, CMDQ(FINAL)), ==, STS_IDLE);
    qtest_writew(r.qts, CMDQ(MASK), 0xffff);
    g_assert_false(qtest_get_irq(r.qts, SPI_IRQ(CMDQ_LINE)));
    qtest_quit(r.qts);
}

static void test_wait(void)
{
    Ring r;

    ring_init(&r);
    /* Slot 3 is routed to source 3 (ISP0_GP_INT2) at reset */
    ring_put(&r, WAIT(1 << 3));
    ring_put(&r, WRITE(FIELD(JOB, FENCE), 0x5678, 0));
    ring_kick(&r);
    qtest_clock_step(r.qts, 1000000);
    g_assert_cmphex(job(&r, FENCE), ==, 0);
    g_assert_cmphex(qtest_readw(r.qts, CMDQ(RAW)) & STS_IDLE, ==, 0);

    qtest_set_irq_in(r.qts, "/machine/cmdq", "event", 3, 1);
    qtest_set_irq_in(r.qts, "/machine/cmdq", "event", 3, 0);
    qtest_clock_step(r.qts, 1);
    g_assert_cmphex(job(&r, FENCE), ==, 0x5678);
    g_assert_cmphex(rp(&r), ==, r.wp);
    g_assert_cmphex(qtest_readw(r.qts, CMDQ(RAW)) & STS_IDLE, ==, STS_IDLE);

    /* The event was consumed: the next wait holds */
    ring_put(&r, WAIT(1 << 3));
    ring_put(&r, WRITE(FIELD(JOB, FENCE), 0x9abc, 0));
    ring_kick(&r);
    g_assert_cmphex(job(&r, FENCE), ==, 0x5678);
    qtest_quit(r.qts);
}

static void test_timeout(void)
{
    Ring r;

    ring_init(&r);
    /* 432 ticks of 4 cycles at 432 MHz: 4 us */
    qtest_writew(r.qts, CMDQ(TIMEOUT_L), 432);
    qtest_writew(r.qts, CMDQ(TIMEOUT_H), 0x0100);
    ring_put(&r, WAIT(1 << 5));
    ring_put(&r, WRITE(FIELD(JOB, FENCE), 0x1111, 0));
    ring_kick(&r);
    qtest_clock_step(r.qts, 3000);
    g_assert_cmphex(qtest_readw(r.qts, CMDQ(RAW)) & STS_TIMEOUT, ==, 0);
    qtest_clock_step(r.qts, 2000);
    g_assert_cmphex(qtest_readw(r.qts, CMDQ(RAW)) & STS_TIMEOUT, ==,
                    STS_TIMEOUT);
    g_assert_cmphex(qtest_readw(r.qts, CMDQ(ERR_CMD_H)) & 0xff, ==, 0x20);
    /* Halted at the wait */
    g_assert_cmphex(job(&r, FENCE), ==, 0);
    g_assert_cmphex(rp(&r), ==, RING_MIU);

    qtest_writew(r.qts, CMDQ(MASK), 0xffff & ~STS_TIMEOUT);
    g_assert_true(qtest_get_irq(r.qts, SPI_IRQ(CMDQ_LINE)));
    qtest_writew(r.qts, CMDQ(CLEAR), STS_TIMEOUT);
    g_assert_false(qtest_get_irq(r.qts, SPI_IRQ(CMDQ_LINE)));

    /* A soft reset takes it back to the ring's start */
    qtest_writew(r.qts, CMDQ(RESET), 0);
    qtest_writew(r.qts, CMDQ(RESET), 1);
    g_assert_cmphex(rp(&r), ==, RING_MIU);
    g_assert_cmphex(qtest_readw(r.qts, CMDQ(RAW)) & STS_IDLE, ==, STS_IDLE);
    qtest_quit(r.qts);
}

/* A command that puts its own engine in reset leaves it at the start */
static void test_self_reset(void)
{
    Ring r;

    ring_init(&r);
    ring_put(&r, WRITE(FIELD(0x1120, RESET), 0, 0));
    ring_put(&r, WRITE(FIELD(JOB, DONE), 0x2222, 0));
    ring_kick(&r);
    g_assert_cmphex(job(&r, DONE), ==, 0);
    g_assert_cmphex(rp(&r), ==, RING_MIU);
    g_assert_cmphex(qtest_readw(r.qts, CMDQ(RAW)) & STS_IDLE, ==, STS_IDLE);

    qtest_writew(r.qts, CMDQ(RESET), 1);
    r.wp = RING_MIU;
    ring_put(&r, WRITE(FIELD(JOB, FENCE), 0x7777, 0));
    ring_kick(&r);
    g_assert_cmphex(job(&r, FENCE), ==, 0x7777);
    g_assert_cmphex(rp(&r), ==, r.wp);
    qtest_quit(r.qts);
}

/* Held in reset the engine does not start, nor when it is let go */
static void test_start_in_reset(void)
{
    Ring r;

    ring_init(&r);
    qtest_writew(r.qts, CMDQ(RESET), 0);
    ring_put(&r, WRITE(FIELD(JOB, FENCE), 0x4242, 0));
    ring_kick(&r);
    g_assert_cmphex(job(&r, FENCE), ==, 0);
    g_assert_cmphex(rp(&r), ==, RING_MIU);
    qtest_writew(r.qts, CMDQ(RESET), 1);
    qtest_clock_step(r.qts, 1);
    g_assert_cmphex(job(&r, FENCE), ==, 0);
    qtest_writew(r.qts, CMDQ(TRIGGER), 0x0002);
    qtest_clock_step(r.qts, 1);
    g_assert_cmphex(job(&r, FENCE), ==, 0x4242);
    qtest_quit(r.qts);
}

static void wait_fence(Ring *r, uint16_t v)
{
    for (int i = 0; i < 2000 && job(r, FENCE) != v; i++) {
        g_usleep(5000);
    }
    g_assert_cmphex(job(r, FENCE), ==, v);
}

/*
 * Saved while engine 0 runs, on a ring whose write pointer it never meets,
 * and engine 1 holds at a wait: after the load the one still runs the
 * commands of its ring, and the other reaches its timeout
 */
static void test_migrate(void)
{
    const uint32_t start1 = 0x00200000;
    QTestState *qts;
    int64_t now;
    char *file;
    Ring r;

    ring_init(&r);
    qts = r.qts;
    qtest_writew(qts, CMDQ1(START_L), start1 >> 4 & 0xffff);
    qtest_writew(qts, CMDQ1(START_L + 1), start1 >> 20);
    qtest_writew(qts, CMDQ1(END_L), (start1 + RING_SIZE - 16) >> 4 & 0xffff);
    qtest_writew(qts, CMDQ1(END_L + 1), (start1 + RING_SIZE - 16) >> 20);
    qtest_writew(qts, CMDQ1(MODE), 0x0004);
    qtest_writew(qts, CMDQ1(TIMEOUT_L), 432);
    qtest_writew(qts, CMDQ1(TIMEOUT_H), 0x0100);
    qtest_writew(qts, CMDQ1(RESET), 0);
    qtest_writew(qts, CMDQ1(RESET), 1);
    qtest_writel(qts, DRAM + start1, (uint32_t)WAIT(1 << 5));
    qtest_writel(qts, DRAM + start1 + 4, WAIT(1 << 5) >> 32);
    qtest_writew(qts, CMDQ1(WP_L), (start1 + 16) >> 4 & 0xffff);
    qtest_writew(qts, CMDQ1(WP_L + 1), (start1 + 16) >> 20);
    qtest_writew(qts, CMDQ1(TRIGGER), 0x0002);

    /* Engine 0: a ring of one slot, the write pointer past it */
    qtest_writew(qts, CMDQ(END_L), RING_MIU >> 4 & 0xffff);
    qtest_writew(qts, CMDQ(END_L + 1), RING_MIU >> 20);
    ring_put(&r, WRITE(FIELD(JOB, FENCE), 0x1111, 0));
    ring_put(&r, NOP);
    r.wp += 0x100;
    ring_kick(&r);
    wait_fence(&r, 0x1111);
    r.wp = RING_MIU;
    ring_put(&r, WRITE(FIELD(JOB, FENCE), 0x2222, 0));
    wait_fence(&r, 0x2222);

    now = qtest_clock_step(qts, 1000);
    file = i6c_save(qts);
    r.qts = qts = i6c_load(file, "-machine ssc377d", now);
    g_free(file);
    r.wp = RING_MIU;
    ring_put(&r, WRITE(FIELD(JOB, FENCE), 0x3333, 0));
    wait_fence(&r, 0x3333);
    g_assert_cmphex(qtest_readw(qts, CMDQ(RAW)) & STS_IDLE, ==, 0);

    g_assert_cmphex(qtest_readw(qts, CMDQ1(RAW)) & STS_TIMEOUT, ==, 0);
    qtest_clock_step(qts, 5000);
    g_assert_cmphex(qtest_readw(qts, CMDQ1(RAW)) & STS_TIMEOUT, ==,
                    STS_TIMEOUT);
    qtest_quit(qts);
}

/* A state no machine saves is refused */
static void test_bad_state(void)
{
    /* Engine 0's last registers, then its state */
    static const uint8_t at[] = { 0x5a, 0x01, 0x5a, 0x02 };
    static const uint8_t bad[][4] = {
        { 0, 0, 0, 5 },             /* none */
        { 0, 0, 0, 2 },             /* a wait at a null command */
        { 0, 0, 0, 3 },             /* a poll at a null command */
        { 0xff, 0xff, 0xff, 0xff },
    };
    char *file;
    Ring r;

    ring_init(&r);
    qtest_writew(r.qts, CMDQ(0x7e), 0x5a01);
    qtest_writew(r.qts, CMDQ(0x7f), 0x5a02);
    file = i6c_save(r.qts);
    for (int i = 0; i < ARRAY_SIZE(bad); i++) {
        i6c_patch(file, at, sizeof(at), sizeof(at), bad[i], 4);
        i6c_load_fails(file, "-machine ssc377d");
    }
    g_unlink(file);
    g_free(file);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);

    qtest_add_func("/sigmastar-i6c/cmdq/write", test_write);
    qtest_add_func("/sigmastar-i6c/cmdq/wait", test_wait);
    qtest_add_func("/sigmastar-i6c/cmdq/timeout", test_timeout);
    qtest_add_func("/sigmastar-i6c/cmdq/self_reset", test_self_reset);
    qtest_add_func("/sigmastar-i6c/cmdq/start_in_reset",
                   test_start_in_reset);
    qtest_add_func("/sigmastar-i6c/cmdq/migrate", test_migrate);
    qtest_add_func("/sigmastar-i6c/cmdq/bad_state", test_bad_state);

    return g_test_run();
}
