/*
 * QTest testcase for the Ingenic A1 VC8000D video decoder's register protocol
 *
 * The sequencer's identity, a command buffer run the way the kernel arms
 * it (WREG to the decoder core, its enable bit, RREG of the status back to
 * DRAM, a JMP with no target ready), the status and exe-address registers
 * and the interrupt, and the post-processor's output geometry on a picture
 * that fails to decode (mid-grey); a job's time in guest time, and with the
 * vCPUs run the threads that keep it on a slow host. Runs with or without
 * libavcodec.
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include <pthread.h>
#include <sched.h>
#include "qemu/bswap.h"
#include "libqtest.h"
#include "qobject/qdict.h"

#define VDEC            0x13100000
#define VCMD            (VDEC + 0x0000)
#define DEC             (VDEC + 0x1000)
#define CACHE           (VDEC + 0x2000)
#define RAM             0x01000000
#define STATUS          (RAM + 0x1000)

#define OP_WREG(n, reg)     (0x08000000 | ((n) << 16) | (reg))
#define OP_RREG(n, reg)     (0xb0000000 | ((n) << 16) | (reg))
#define OP_STALL(mask)      (0x48000000 | (mask))
#define OP_JMP              0xc8000000
#define OP_END              0x10000000
#define JMP_GO              (1 << 26)   /* the next buffer is ready */
#define JMP_IRQ             (1 << 25)

/* VCMD + 0x44 */
#define IRQ_END             0x01
#define IRQ_BUSERR          0x02
#define IRQ_CMDERR          0x08
#define IRQ_ABORT           0x10
#define IRQ_JMP             0x40

#define WORK_STATE(qts)     (qtest_readl(qts, VCMD + 0x3c) & 7)

static void put(QTestState *qts, uint32_t addr, const uint32_t *w, int n)
{
    for (int i = 0; i < n; i++) {
        qtest_writel(qts, addr + 4 * i, w[i]);
    }
}

static void test_identity(void)
{
    QTestState *qts = qtest_init("-machine ingenic-a1");

    g_assert_cmphex(qtest_readl(qts, VCMD) >> 16, ==, 0x4342);
    g_assert_cmphex(qtest_readl(qts, DEC) >> 16, ==, 0x8001);
    g_assert_cmphex(qtest_readl(qts, DEC + 0x4d4), ==, 0x1f87);
    g_assert_cmphex(qtest_readl(qts, VCMD), ==, 0x43421200);
    /* before the first start (measured on an A1N under U-Boot) */
    g_assert_cmphex(qtest_readl(qts, VCMD + 0x04), ==, 0x20200618);
    g_assert_cmphex(qtest_readl(qts, VCMD + 0x08), ==, 0);
    g_assert_cmphex(qtest_readl(qts, VCMD + 0x38), ==, 0);
    g_assert_cmphex(qtest_readl(qts, VCMD + 0x3c), ==, 0x00400000);
    g_assert_cmphex(qtest_readl(qts, VCMD + 0x40), ==, 0x20);
    g_assert_cmphex(qtest_readl(qts, VCMD + 0x44), ==, 0);
    g_assert_cmphex(qtest_readl(qts, VCMD + 0x4c), ==, 0x80008000);
    g_assert_cmphex(qtest_readl(qts, VCMD + 0x5c), ==, 0x00100000);
    g_assert_cmphex(qtest_readl(qts, VCMD + 0x6c), ==, 0);
    /* after vdec.ko's init has run a buffer once, to the JMP at its end */
    qtest_writel(qts, RAM, OP_JMP | JMP_IRQ);
    qtest_writel(qts, VCMD + 0x50, RAM);
    qtest_writel(qts, VCMD + 0x40, 0x01);
    g_assert_cmphex(qtest_readl(qts, VCMD + 0x0c), ==, 1);
    g_assert_cmphex(qtest_readl(qts, VCMD + 0x10), ==, 0xca000000);
    g_assert_cmphex(qtest_readl(qts, VCMD + 0x28), ==, 0xc9);
    g_assert_cmphex(qtest_readl(qts, VCMD + 0x3c), ==, 0x00400073);
    g_assert_cmphex(qtest_readl(qts, CACHE), ==, 0x5000);
    /* the configuration words and the ID are read-only */
    qtest_writel(qts, DEC, 0);
    qtest_writel(qts, DEC + 0xc8, 0);
    g_assert_cmphex(qtest_readl(qts, DEC) >> 16, ==, 0x8001);
    g_assert_cmphex(qtest_readl(qts, DEC + 0xc8), ==, 0x00101000);
    /* the rest of the core is plain storage */
    qtest_writel(qts, DEC + 0x20, 0x12345678);
    g_assert_cmphex(qtest_readl(qts, DEC + 0x20), ==, 0x12345678);
    qtest_writel(qts, CACHE + 4, 0x55);
    g_assert_cmphex(qtest_readl(qts, CACHE + 4), ==, 0x55);
    qtest_quit(qts);
}

static void test_chain(void)
{
    QTestState *qts = qtest_init("-machine ingenic-a1");
    /*
     * decoder regs 0 and 1 with DEC_E, a stall on the core's interrupt,
     * the status read back, an INT-less JMP whose target is not ready
     */
    const uint32_t buf[] = {
        OP_WREG(2, 0x1000), 0, 0x1,
        0,
        OP_STALL(0x100), 0,
        OP_RREG(2, 0x1000), STATUS, 0, 0,
        OP_JMP, 0, 0, 7,
    };
    uint32_t st;

    qtest_irq_intercept_in(qts, "/machine/soc/intc");
    put(qts, RAM, buf, ARRAY_SIZE(buf));
    qtest_writel(qts, VCMD + 0x48, 0xffff00ff);
    qtest_writel(qts, VCMD + 0x40, 0x20);
    qtest_writel(qts, VCMD + 0x50, RAM);
    qtest_writel(qts, VCMD + 0x58, ARRAY_SIZE(buf) / 2);
    qtest_writel(qts, VCMD + 0x64, 0xffffffff);
    qtest_writel(qts, VCMD + 0x40, 0x01);

    /* the stall takes time: nothing past it has run yet */
    g_assert_cmphex(qtest_readl(qts, VCMD + 0x44), ==, 0);
    g_assert_false(qtest_get_irq(qts, 42));
    g_assert_cmphex(qtest_readl(qts, STATUS), ==, 0);
    qtest_clock_step(qts, 1000000);

    g_assert_cmphex(qtest_readl(qts, VCMD + 0x44), ==, IRQ_JMP);
    g_assert_cmphex(qtest_readl(qts, VCMD + 0x50), ==, RAM + 40);
    g_assert_true(qtest_get_irq(qts, 42));
    /* status read back: ID, then a finished core: IRQ and ready, not enabled */
    g_assert_cmphex(qtest_readl(qts, STATUS) >> 16, ==, 0x8001);
    st = qtest_readl(qts, STATUS + 4);
    g_assert_cmphex(st & 0x1101, ==, 0x1100);

    /* write-1-clear, interrupt drops */
    qtest_writel(qts, VCMD + 0x44, IRQ_JMP);
    g_assert_cmphex(qtest_readl(qts, VCMD + 0x44), ==, 0);
    g_assert_false(qtest_get_irq(qts, 42));
    qtest_quit(qts);
}

/* Run n words at RAM, with a count of buffers that are ready */
static void run(QTestState *qts, const uint32_t *w, int n, uint32_t ready)
{
    put(qts, RAM, w, n);
    qtest_writel(qts, VCMD + 0x48, 0xff);
    qtest_writel(qts, VCMD + 0x50, RAM);
    qtest_writel(qts, VCMD + 0x58, n / 2);
    qtest_writel(qts, VCMD + 0x60, ready);
    qtest_writel(qts, VCMD + 0x64, 0xffffffff);
    qtest_writel(qts, VCMD + 0x40, 0x01);
}

/* The status, the state word, the last command's address, 0x0c and 0x40 */
#define CHECK(qts, st, state, at, count, ctrl) do {                         \
        g_assert_cmphex(qtest_readl(qts, VCMD + 0x44), ==, st);             \
        g_assert_cmphex(qtest_readl(qts, VCMD + 0x3c), ==, state);          \
        g_assert_cmphex(qtest_readl(qts, VCMD + 0x50), ==, at);             \
        g_assert_cmphex(qtest_readl(qts, VCMD + 0x0c), ==, count);          \
        g_assert_cmphex(qtest_readl(qts, VCMD + 0x40), ==, ctrl);           \
        g_assert(qtest_get_irq(qts, 42) == ((st) != 0));                    \
    } while (0)

#define IDLE                0x00400000
#define WAITS               0x00400073
#define STALLS              0x00400082

/*
 * How a chain ends, as an A1N reads it. Every buffer reads the registers
 * back to memory first, as vdec.ko's do; the last command is at + 0x20.
 */
static void test_ends(void)
{
    QTestState *qts = qtest_init("-machine ingenic-a1");
    uint32_t buf[] = {
        OP_RREG(1, 0x68), STATUS, 0, 0,
        OP_RREG(27, 0), STATUS + 0x100, 0, 0,
        OP_JMP, 0, 0, 0,
    };
    const uint32_t at = RAM + 0x20, irq = JMP_IRQ;

    qtest_irq_intercept_in(qts, "/machine/soc/intc");
    for (int i = 0; i < 2; i++) {
        /* a JMP not ready, without and with the interrupt bit */
        qtest_writel(qts, VCMD + 0x40, 2);
        CHECK(qts, 0, IDLE, 0, 0, 0);
        g_assert_cmphex(qtest_readl(qts, VCMD + 0x48), ==, 0);
        g_assert_cmphex(qtest_readl(qts, VCMD + 0x60), ==, 0);
        g_assert_cmphex(qtest_readl(qts, VCMD + 0x68), ==, 0);
        buf[8] = OP_JMP | (i ? irq : 0);
        run(qts, buf, ARRAY_SIZE(buf), 1);
        CHECK(qts, IRQ_JMP, WAITS, at, 1, 1);
        qtest_writel(qts, VCMD + 0x44, IRQ_JMP);
        CHECK(qts, 0, WAITS, at, 1, 1);
        /* a count that says there is more, and there is not */
        qtest_writel(qts, VCMD + 0x60, 2);
        CHECK(qts, IRQ_CMDERR, IDLE, at, 1, 0);
        qtest_writel(qts, VCMD + 0x44, IRQ_CMDERR);
        /* too late now */
        qtest_writel(qts, RAM + 0x20, OP_JMP | JMP_GO);
        qtest_writel(qts, VCMD + 0x60, 3);
        CHECK(qts, 0, IDLE, at, 1, 0);

        /* two buffers */
        qtest_writel(qts, VCMD + 0x40, 2);
        buf[8] = OP_JMP;
        put(qts, RAM + 0x100, buf, ARRAY_SIZE(buf));
        buf[8] = OP_JMP | JMP_GO | (i ? irq : 0);
        buf[9] = RAM + 0x100;
        buf[11] = 8;
        run(qts, buf, ARRAY_SIZE(buf), 2);
        CHECK(qts, IRQ_JMP, WAITS, at + 0x100, 2, 1);
        g_assert_cmphex(qtest_readl(qts, VCMD + 0x68), ==, 8);
        g_assert_cmphex(qtest_readl(qts, STATUS), ==, 8);

        /* linked before it is counted: a ready JMP is waited at too */
        qtest_writel(qts, VCMD + 0x40, 2);
        run(qts, buf, ARRAY_SIZE(buf), 1);
        CHECK(qts, IRQ_JMP, WAITS, at, 1, 1);
        qtest_writel(qts, VCMD + 0x60, 2);
        CHECK(qts, IRQ_JMP, WAITS, at + 0x100, 2, 1);
        qtest_writel(qts, VCMD + 0x60, 3);
        CHECK(qts, IRQ_JMP | IRQ_CMDERR, IDLE, at + 0x100, 2, 0);
    }
    /* an END; a word 0, which is no command */
    qtest_writel(qts, VCMD + 0x40, 2);
    buf[8] = OP_END;
    run(qts, buf, ARRAY_SIZE(buf), 1);
    CHECK(qts, IRQ_END, IDLE, at, 1, 0);
    qtest_writel(qts, VCMD + 0x40, 2);
    buf[8] = 0;
    run(qts, buf, ARRAY_SIZE(buf), 1);
    CHECK(qts, IRQ_CMDERR, IDLE, at, 0, 0);
    /* stopped as it waits: the status stays, and the stop's is added */
    qtest_writel(qts, VCMD + 0x40, 2);
    buf[8] = OP_JMP;
    run(qts, buf, ARRAY_SIZE(buf), 1);
    qtest_writel(qts, VCMD + 0x40, 0);
    CHECK(qts, IRQ_JMP | IRQ_ABORT, IDLE, at, 1, 0);
    /* and a reset */
    qtest_writel(qts, VCMD + 0x40, 2);
    CHECK(qts, 0, IDLE, 0, 0, 0);
    qtest_quit(qts);
}

/*
 * vdec.ko never starts the sequencer again while it works: it fills in the
 * JMP the sequencer waits at and raises the count of ready buffers
 */
static void test_resume(void)
{
    QTestState *qts = qtest_init("-machine ingenic-a1");
    const uint32_t buf[] = { OP_JMP, 0, 0, 4 };
    const uint32_t next[] = {
        OP_RREG(1, 0x1000), STATUS, 0, 0,
        OP_JMP, 0, 0, 6,
    };
    const uint32_t link[] = { OP_JMP | JMP_GO, RAM + 0x100, 0, 5 };
    const uint32_t irq[] = { OP_JMP | JMP_IRQ, RAM + 0x200, 0, 4 };

    qtest_irq_intercept_in(qts, "/machine/soc/intc");
    run(qts, buf, ARRAY_SIZE(buf), 1);
    qtest_writel(qts, VCMD + 0x44, IRQ_JMP);
    put(qts, RAM + 0x100, next, ARRAY_SIZE(next));
    put(qts, RAM, link, ARRAY_SIZE(link));
    qtest_clock_step(qts, 1000000);
    qtest_writel(qts, VCMD + 0x60, 1);
    CHECK(qts, 0, WAITS, RAM, 1, 1);
    g_assert_cmphex(qtest_readl(qts, STATUS), ==, 0);
    qtest_writel(qts, VCMD + 0x60, 2);
    CHECK(qts, IRQ_JMP, WAITS, RAM + 0x110, 2, 1);
    g_assert_cmphex(qtest_readl(qts, STATUS) >> 16, ==, 0x8001);
    g_assert_cmphex(qtest_readl(qts, VCMD + 0x68), ==, 5);

    qtest_writel(qts, RAM + 0x200, OP_STALL(0x100));
    /* one with the interrupt bit does not interrupt again as it is taken */
    qtest_writel(qts, VCMD + 0x40, 2);
    run(qts, irq, ARRAY_SIZE(irq), 1);
    CHECK(qts, IRQ_JMP, WAITS, RAM, 1, 1);
    qtest_writel(qts, VCMD + 0x44, IRQ_JMP);
    qtest_writel(qts, RAM, OP_JMP | JMP_GO | JMP_IRQ);
    qtest_writel(qts, VCMD + 0x60, 2);
    CHECK(qts, 0, STALLS, RAM + 0x200, 1, 1);
    qtest_quit(qts);
}

/*
 * A JMP with the interrupt bit interrupts as the chain goes on, one without
 * does not: read on an A1N as the next buffer stalls. The stall waits for
 * the core's status register, for ever while that is 0, and not at all with
 * an old job's still in it.
 */
static void test_jump_irq(void)
{
    QTestState *qts = qtest_init("-machine ingenic-a1");

    qtest_irq_intercept_in(qts, "/machine/soc/intc");
    for (int i = 0; i < 2; i++) {
        const uint32_t buf[] = {
            OP_JMP | JMP_GO | (i ? JMP_IRQ : 0), RAM + 0x10, 0, 5,
            OP_STALL(0x100), 0,
            OP_JMP, 0, 0, 6,
        };

        qtest_writel(qts, DEC + 4, 0);
        qtest_writel(qts, VCMD + 0x40, 2);
        run(qts, buf, ARRAY_SIZE(buf), 2);
        qtest_clock_step(qts, 1000000000);
        CHECK(qts, i ? IRQ_JMP : 0, STALLS, RAM + 0x10, 1, 1);

        qtest_writel(qts, VCMD + 0x40, 2);
        qtest_writel(qts, VCMD + 0x64, 0xffffffff);
        qtest_writel(qts, DEC + 4, 0x1100);
        run(qts, buf, ARRAY_SIZE(buf), 2);
        CHECK(qts, IRQ_JMP, WAITS, RAM + 0x18, 2, 1);
        qtest_writel(qts, VCMD + 0x44, IRQ_JMP);
    }
    qtest_quit(qts);
}

/*
 * A stop leaves a stall as it is, and at its end the next command is read:
 * a word 0 is an error, as on an A1N. That another gives the stop's bit and
 * is not run is assumed.
 */
static void test_stop_in_stall(void)
{
    QTestState *qts = qtest_init("-machine ingenic-a1");

    qtest_irq_intercept_in(qts, "/machine/soc/intc");
    for (int i = 0; i < 2; i++) {
        const uint32_t buf[] = {
            OP_WREG(1, 0x1004), 1,
            OP_STALL(0x100), 0,
            i ? OP_RREG(1, 0x1000) : 0, STATUS, 0, 0,
            OP_JMP, 0, 0, 6,
        };

        qtest_writel(qts, VCMD + 0x40, 2);
        run(qts, buf, ARRAY_SIZE(buf), 1);
        qtest_writel(qts, VCMD + 0x40, 0);
        CHECK(qts, 0, STALLS, RAM + 8, 0, 0);
        qtest_clock_step(qts, 1000000);
        CHECK(qts, i ? IRQ_ABORT : IRQ_CMDERR, IDLE, RAM + 0x10, 0, 0);
        g_assert_cmphex(qtest_readl(qts, STATUS), ==, 0);
    }
    qtest_quit(qts);
}

/* A buffer where there is no memory */
static void test_bus_error(void)
{
    QTestState *qts = qtest_init("-machine ingenic-a1");
    const uint32_t buf[] = { OP_JMP | JMP_GO, 0x40000000, 0, 5 };

    run(qts, buf, ARRAY_SIZE(buf), 2);
    g_assert_cmphex(qtest_readl(qts, VCMD + 0x44), ==, IRQ_BUSERR);
    g_assert_cmphex(WORK_STATE(qts), ==, 0);
    qtest_quit(qts);
}

/* The core's own interrupt reaches the line unless 0x64 keeps it back */
static void test_core_gate(void)
{
    QTestState *qts = qtest_init("-machine ingenic-a1");
    const uint32_t buf[] = {
        OP_WREG(1, 0x1004), 1,
        OP_JMP, 0, 0, 4,
    };

    qtest_irq_intercept_in(qts, "/machine/soc/intc");
    run(qts, buf, ARRAY_SIZE(buf), 1);
    g_assert_cmphex(qtest_readl(qts, DEC + 4) & 0x100, ==, 0x100);
    qtest_writel(qts, VCMD + 0x44, IRQ_JMP);
    g_assert_false(qtest_get_irq(qts, 42));
    qtest_writel(qts, VCMD + 0x40, 2);
    g_assert_cmphex(qtest_readl(qts, VCMD + 0x64), ==, 0);
    g_assert_cmphex(qtest_readl(qts, VCMD + 0x44), ==, 0);
    g_assert_true(qtest_get_irq(qts, 42));
    qtest_writel(qts, VCMD + 0x64, 0xffffffff);
    g_assert_false(qtest_get_irq(qts, 42));
    qtest_writel(qts, VCMD + 0x64, 0xfffffeff);
    g_assert_true(qtest_get_irq(qts, 42));
    qtest_writel(qts, VCMD + 0x64, 0x100);
    g_assert_false(qtest_get_irq(qts, 42));
    qtest_writel(qts, VCMD + 0x64, 0);
    g_assert_true(qtest_get_irq(qts, 42));
    qtest_writel(qts, DEC + 4, 0);
    g_assert_false(qtest_get_irq(qts, 42));
    qtest_quit(qts);
}

/* A snapshot of a sequencer that waits at a JMP: it goes on after the load */
static void test_resume_snapshot(void)
{
    g_autofree char *path = NULL, *uri = NULL, *args = NULL;
    const uint32_t buf[] = { OP_JMP, 0, 0, 4 };
    const uint32_t next[] = { OP_JMP, 0, 0, 6 };
    const uint32_t link[] = { OP_JMP | JMP_GO, RAM + 0x100, 0, 5 };
    QTestState *qts = qtest_init("-machine ingenic-a1");
    int fd = g_file_open_tmp("ingenic-a1-vdec-XXXXXX", &path, NULL);

    close(fd);
    run(qts, buf, ARRAY_SIZE(buf), 1);
    qtest_writel(qts, VCMD + 0x44, IRQ_JMP);
    uri = g_strdup_printf("file:%s", path);
    qtest_qmp_assert_success(qts, "{'execute': 'migrate',"
                             " 'arguments': {'uri': %s}}", uri);
    qtest_qmp_eventwait(qts, "STOP");
    for (int i = 0; i < 1000; i++) {
        QDict *r = qtest_qmp_assert_success_ref(qts,
                                                "{'execute': 'query-migrate'}");
        bool ok = !g_strcmp0(qdict_get_try_str(r, "status"), "completed");

        qobject_unref(r);
        if (ok) {
            break;
        }
        g_usleep(10 * 1000);
    }
    qtest_quit(qts);

    args = g_strdup_printf("-machine ingenic-a1 -incoming %s", uri);
    qts = qtest_init(args);
    qtest_qmp_eventwait(qts, "RESUME");
    g_assert_cmphex(WORK_STATE(qts), ==, 3);
    g_assert_cmphex(qtest_readl(qts, VCMD + 0x44), ==, 0);
    put(qts, RAM + 0x100, next, ARRAY_SIZE(next));
    put(qts, RAM, link, ARRAY_SIZE(link));
    qtest_writel(qts, VCMD + 0x60, 2);
    g_assert_cmphex(qtest_readl(qts, VCMD + 0x68), ==, 5);
    g_assert_cmphex(qtest_readl(qts, VCMD + 0x44), ==, IRQ_JMP);
    qtest_quit(qts);
    unlink(path);
}

/*
 * The kernel links the next job's buffer onto a running chain and fills it
 * while the sequencer is still in the stall of the job before: the buffer is
 * read when the sequencer gets to it, not when the chain starts. A model
 * that read it at the start would run the empty buffer, or half a job, and
 * write the core's registers to an address the kernel has not set yet.
 */
static void test_chain_filled_late(void)
{
    QTestState *qts = qtest_init("-machine ingenic-a1");
    const uint32_t job1[] = {
        OP_WREG(1, 0x1004), 1,
        OP_STALL(0x100), 0,
        OP_JMP | JMP_GO, RAM + 0x100, 0, 5,
    };
    const uint32_t job2[] = {
        OP_RREG(1, 0x1000), STATUS, 0, 0,
        OP_JMP, 0, 0, 6,
    };

    put(qts, RAM, job1, ARRAY_SIZE(job1));
    qtest_writel(qts, VCMD + 0x48, 0xffff00ff);
    qtest_writel(qts, VCMD + 0x50, RAM);
    qtest_writel(qts, VCMD + 0x58, ARRAY_SIZE(job1) / 2);
    qtest_writel(qts, VCMD + 0x60, 2);
    qtest_writel(qts, VCMD + 0x40, 0x01);

    put(qts, RAM + 0x100, job2, ARRAY_SIZE(job2));
    qtest_clock_step(qts, 1000000);

    g_assert_cmphex(qtest_readl(qts, STATUS) >> 16, ==, 0x8001);
    g_assert_cmphex(qtest_readl(qts, VCMD + 0x44), ==, IRQ_JMP);
    g_assert_cmphex(qtest_readl(qts, VCMD + 0x50), ==, RAM + 0x100 + 16);
    g_assert_cmphex(qtest_readl(qts, VCMD + 0x68), ==, 5);
    qtest_quit(qts);
}

/*
 * A status address the kernel has not filled in yet is waited for, not
 * written to: the dump would land on the exception vectors at physical 0.
 * The sequencer runs the command once the address is there, or as it
 * stands after 100 ms.
 */
static void test_unpatched_status(void)
{
    QTestState *qts = qtest_init("-machine ingenic-a1");
    const uint32_t buf[] = {
        OP_RREG(1, 0x1000), 0, 0, 0,
        OP_JMP, 0, 0, 4,
    };

    put(qts, RAM, buf, ARRAY_SIZE(buf));
    qtest_writel(qts, 0, 0x12345678);
    qtest_writel(qts, VCMD + 0x48, 0xffff00ff);
    qtest_writel(qts, VCMD + 0x50, RAM);
    qtest_writel(qts, VCMD + 0x58, ARRAY_SIZE(buf) / 2);
    qtest_writel(qts, VCMD + 0x40, 0x01);

    qtest_clock_step(qts, 1000000);
    g_assert_cmphex(qtest_readl(qts, 0), ==, 0x12345678);
    g_assert_cmphex(qtest_readl(qts, VCMD + 0x44), ==, 0);

    qtest_writel(qts, RAM + 4, STATUS);
    qtest_clock_step(qts, 1000000);
    g_assert_cmphex(qtest_readl(qts, 0), ==, 0x12345678);
    g_assert_cmphex(qtest_readl(qts, STATUS) >> 16, ==, 0x8001);
    g_assert_cmphex(qtest_readl(qts, VCMD + 0x44), ==, IRQ_JMP);
    qtest_quit(qts);
}

static void test_unpatched_status_gives_up(void)
{
    QTestState *qts = qtest_init("-machine ingenic-a1");
    const uint32_t buf[] = {
        OP_RREG(1, 0x1000), 0, 0, 0,
        OP_JMP, 0, 0, 4,
    };

    put(qts, RAM, buf, ARRAY_SIZE(buf));
    qtest_writel(qts, 0, 0x12345678);
    qtest_writel(qts, VCMD + 0x48, 0xffff00ff);
    qtest_writel(qts, VCMD + 0x50, RAM);
    qtest_writel(qts, VCMD + 0x58, ARRAY_SIZE(buf) / 2);
    qtest_writel(qts, VCMD + 0x40, 0x01);

    qtest_clock_step(qts, 99000000);
    g_assert_cmphex(qtest_readl(qts, VCMD + 0x44), ==, 0);
    qtest_clock_step(qts, 2000000);
    g_assert_cmphex(qtest_readl(qts, 0) >> 16, ==, 0x8001);
    g_assert_cmphex(qtest_readl(qts, VCMD + 0x44), ==, IRQ_JMP);
    qtest_quit(qts);
}

/* A picture job over a stream with nothing to decode: buffer empty, no hang */
static void test_empty_stream(void)
{
    QTestState *qts = qtest_init("-machine ingenic-a1");
    const uint32_t buf[] = {
        OP_WREG(1, 0x100c), 0x7800000c, /* H.264 mode, as the library sets it */
        OP_WREG(1, 0x1018), 64,
        OP_WREG(1, 0x12a4), RAM + 0x2000,
        OP_WREG(1, 0x1408), 0x1000,
        OP_WREG(1, 0x140c), 0,
        OP_WREG(1, 0x1004), 1,
        OP_RREG(1, 0x1004), STATUS, 0, 0,
        OP_RREG(1, 0x12a4), STATUS + 4, 0, 0,
        OP_JMP, 0, 0, 3,
    };

    put(qts, RAM, buf, ARRAY_SIZE(buf));
    qtest_writel(qts, VCMD + 0x48, 0xffff00ff);
    qtest_writel(qts, VCMD + 0x50, RAM);
    qtest_writel(qts, VCMD + 0x58, ARRAY_SIZE(buf) / 2);
    qtest_writel(qts, VCMD + 0x40, 0x01);

    g_assert_cmphex(qtest_readl(qts, VCMD + 0x44), ==, IRQ_JMP);
    /* IRQ and buffer empty, the enable bit self-clears, all 64 bytes read */
    g_assert_cmphex(qtest_readl(qts, STATUS) & 0x5101, ==, 0x4100);
    g_assert_cmphex(qtest_readl(qts, STATUS + 4), ==, RAM + 0x2040);
    qtest_quit(qts);
}

/* A bitstream in the making */
typedef struct Bits {
    uint8_t d[2048];
    unsigned n;
} Bits;

static void put_bits(Bits *b, unsigned n, uint32_t v)
{
    while (n--) {
        if (!(b->n & 7)) {
            b->d[b->n / 8] = 0;
        }
        b->d[b->n / 8] |= (v >> n & 1) << (7 - (b->n & 7));
        b->n++;
    }
}

static void put_ue(Bits *b, uint32_t v)
{
    unsigned len = 32 - clz32(v + 1);

    put_bits(b, len - 1, 0);
    put_bits(b, len, v + 1);
}

static void put_nal(Bits *b, uint8_t header)
{
    put_bits(b, 32, 1);
    put_bits(b, 8, header);
}

static void put_end(Bits *b)
{
    put_bits(b, 1, 1);
    put_bits(b, -b->n & 7, 0);
}

/* Byte i of the picture test_tiles decodes; none is 0 to 3 */
static uint8_t tiles_px(unsigned i)
{
    return 16 + i * 29 % 220;
}

/* A 32x32 IDR picture of I_PCM macroblocks, its NV12 bytes tiles_px() */
static unsigned pcm_stream(Bits *b)
{
    b->n = 0;
    put_nal(b, 0x67);
    put_bits(b, 24, 0x42000a);          /* baseline, level 1 */
    put_ue(b, 0);
    put_ue(b, 0);                       /* frame_num: 4 bits */
    put_ue(b, 2);                       /* no picture order count */
    put_ue(b, 1);
    put_bits(b, 1, 0);
    put_ue(b, 1);
    put_ue(b, 1);
    put_bits(b, 4, 0xc);                /* frames, direct 8x8, no crop, VUI */
    put_end(b);
    put_nal(b, 0x68);
    put_ue(b, 0);
    put_ue(b, 0);
    put_bits(b, 2, 0);                  /* CAVLC */
    put_ue(b, 0);
    put_ue(b, 0);
    put_ue(b, 0);
    put_bits(b, 3, 0);
    put_ue(b, 0);
    put_ue(b, 0);
    put_ue(b, 0);
    put_bits(b, 3, 0);
    put_end(b);
    put_nal(b, 0x65);
    put_ue(b, 0);
    put_ue(b, 7);                       /* I */
    put_ue(b, 0);
    put_bits(b, 4, 0);
    put_ue(b, 0);
    put_bits(b, 2, 0);
    put_ue(b, 0);
    for (unsigned mb = 0; mb < 4; mb++) {
        unsigned x = mb % 2 * 16, y = mb / 2 * 16;

        put_ue(b, 25);
        put_bits(b, -b->n & 7, 0);
        for (unsigned i = 0; i < 256; i++) {
            put_bits(b, 8, tiles_px((y + i / 16) * 32 + x + i % 16));
        }
        for (unsigned i = 0; i < 128; i++) {
            put_bits(b, 8, tiles_px(1024 + (y / 2 + i % 64 / 8) * 32 + x +
                                    i % 8 * 2 + i / 64));
        }
    }
    put_end(b);
    return b->n / 8;
}

/*
 * CPU writes instead of the sequencer: the core's enable bit starts the job,
 * line 42 comes with bit 8 of its control register and goes with it, and
 * register 169 has the end of the stream, to the byte. An A1N does the same.
 */
static void test_direct(void)
{
    QTestState *qts = qtest_init("-machine ingenic-a1");
    const uint8_t strm[] = { 0, 0, 0, 1, 0x65, 0x88, 0x84, 9, 9, 9, 9, 9, 9 };

    qtest_irq_intercept_in(qts, "/machine/soc/intc");
    qtest_memwrite(qts, RAM + 0x100000, strm, sizeof(strm));
    qtest_writel(qts, VCMD + 0x40, 2);
    qtest_writel(qts, VCMD + 0x40, 0);
    qtest_writel(qts, VCMD + 0x48, 0);
    qtest_writel(qts, VCMD + 0x64, 0);
    for (int i = 0; i < 2; i++) {
        qtest_writel(qts, DEC + 4 * 3, 0x0fu << 27);
        qtest_writel(qts, DEC + 4 * 4, 80 << 19 | 46 << 6 | 1);
        qtest_writel(qts, DEC + 4 * 5, 0);
        qtest_writel(qts, DEC + 4 * 6, sizeof(strm));
        qtest_writel(qts, DEC + 4 * 65, RAM + 0x200000);
        qtest_writel(qts, DEC + 4 * 99, RAM + 0x600000);
        qtest_writel(qts, DEC + 4 * 169, RAM + 0x100000);
        qtest_writel(qts, DEC + 4 * 258, 64);
        qtest_writel(qts, DEC + 4 * 259, 0);
        qtest_writel(qts, RAM + 0x200000, 0);
        g_assert_false(qtest_get_irq(qts, 42));
        qtest_writel(qts, DEC + 4, 1);
        qtest_clock_step(qts, 5000000);
        g_assert_true(qtest_get_irq(qts, 42));
        g_assert_cmphex(qtest_readl(qts, DEC + 4), ==, 0x1100);
        g_assert_cmphex(qtest_readl(qts, RAM + 0x200000), ==, 0x80808080);
        g_assert_cmphex(qtest_readl(qts, DEC + 4 * 169), ==,
                        RAM + 0x100000 + sizeof(strm));
        qtest_writel(qts, DEC + 4, 0);
        g_assert_false(qtest_get_irq(qts, 42));
        /* the sequencer had no part in it */
        g_assert_cmphex(qtest_readl(qts, VCMD + 0x44), ==, 0);
        g_assert_cmphex(WORK_STATE(qts), ==, 0);
    }
    qtest_quit(qts);
}

/*
 * With compression off (register 3 bit 8) the picture lies in memory as NV12
 * in tiles of 4x4 bytes, a row of them every so many bytes as register 314
 * says. Without libavcodec it is grey, and only its place is looked at.
 */
static void test_tiles(void)
{
    QTestState *qts = qtest_init("-machine ingenic-a1");
    static const uint32_t strides[2][2] = { { 128, 128 }, { 160, 144 } };
    g_autofree Bits *b = g_new(Bits, 1);
    unsigned len = pcm_stream(b);
    uint8_t got[2][8 * 160];

    qtest_memwrite(qts, RAM + 0x100000, b->d, len);
    for (int i = 0; i < 2; i++) {
        qtest_memset(qts, RAM + 0x200000, 0xee, sizeof(got[0]));
        qtest_memset(qts, RAM + 0x600000, 0xee, sizeof(got[1]));
        qtest_writel(qts, DEC + 4 * 3, 0x0fu << 27 | 1 << 8);
        qtest_writel(qts, DEC + 4 * 4, 4 << 19 | 4 << 6 | 1);
        qtest_writel(qts, DEC + 4 * 6, len);
        qtest_writel(qts, DEC + 4 * 65, RAM + 0x200000);
        qtest_writel(qts, DEC + 4 * 99, RAM + 0x600000);
        qtest_writel(qts, DEC + 4 * 169, RAM + 0x100000);
        qtest_writel(qts, DEC + 4 * 258, 0x1000);
        qtest_writel(qts, DEC + 4 * 314, strides[i][0] << 16 | strides[i][1]);
        qtest_writel(qts, DEC + 4, 1);
        qtest_clock_step(qts, 5000000);
        g_assert_cmphex(qtest_readl(qts, DEC + 4), ==, 0x1100);
        qtest_memread(qts, RAM + 0x200000, got[0], sizeof(got[0]));
        qtest_memread(qts, RAM + 0x600000, got[1], sizeof(got[1]));
        for (int p = 0; p < 2; p++) {
            unsigned stride = strides[i][p];

            for (unsigned n = 0; n < sizeof(got[0]); n++) {
                unsigned row = n / stride, at = n % stride;
                unsigned x = at / 16 * 4 + at % 4;
                unsigned y = row * 4 + at % 16 / 4;
                uint8_t want = tiles_px(p * 1024 + y * 32 + x);

                if (row >= (p ? 4 : 8) || at >= 128) {
                    want = 0xee;
                } else if (got[0][0] == 0x80) {
                    want = 0x80;
                }
                g_assert_cmphex(got[p][n], ==, want);
            }
        }
    }
    qtest_quit(qts);
}

/*
 * A junk slice that no decoder accepts completes as a mid-grey picture;
 * the post-processor's unit 1 is programmed as libimp does for a table-less
 * downscale and its output buffers are checked for what it writes and, from
 * the sentinels, for what it leaves alone. inv is the ratios, out / in in
 * 16 bits rounded up, across then down.
 */
#define PP1             (DEC + 4 * 0x156)
#define PP_LUMA_BUF     (RAM + 0x10000)
#define PP_CHROMA_BUF   (RAM + 0x20000)
#define PP_SENTINEL     0xee

/* both axes' scale modes, bits 26:25 and 24:23 of +8: 2 is a downscale */
static uint32_t pp_modes = (2 << 25) | (2 << 23);

static void pp_job(QTestState *qts, uint32_t pic, uint32_t crop, uint32_t src,
                   uint32_t out, uint32_t pitch, uint32_t inv, bool nv21)
{
    const uint8_t strm[] = { 0, 0, 0, 1, 0x65, 0x88, 0x84, 0, 0, 0, 0, 0 };
    const uint32_t buf[] = {
        OP_WREG(1, 0x100c), 0x7800000f,
        OP_WREG(1, 0x1010), pic,
        OP_WREG(1, 0x1018), sizeof(strm),
        OP_WREG(1, 0x12a4), RAM + 0x2000,
        OP_WREG(1, 0x1104), RAM + 0x30000,
        OP_WREG(1, 0x118c), RAM + 0x38000,
        OP_WREG(1, 0x1408), 0x1000,
        OP_WREG(1, 0x140c), 0,
        OP_WREG(1, 0x1004), 1,
        OP_JMP, 0, 0, 3,
    };

    qtest_memwrite(qts, RAM + 0x2000, strm, sizeof(strm));
    qtest_memset(qts, PP_LUMA_BUF, PP_SENTINEL, 0x4000);
    qtest_memset(qts, PP_CHROMA_BUF, PP_SENTINEL, 0x4000);
    qtest_writel(qts, PP1 + 0, 1 | (nv21 ? 2 : 0));
    qtest_writel(qts, PP1 + 4 * 2, pp_modes);
    qtest_writel(qts, PP1 + 4 * 4, inv);
    qtest_writel(qts, PP1 + 4 * 6, PP_LUMA_BUF);
    qtest_writel(qts, PP1 + 4 * 8, PP_CHROMA_BUF);
    qtest_writel(qts, PP1 + 4 * 9, pitch);
    qtest_writel(qts, PP1 + 4 * 10, crop);
    qtest_writel(qts, PP1 + 4 * 11, src);
    qtest_writel(qts, PP1 + 4 * 12, out);
    put(qts, RAM, buf, ARRAY_SIZE(buf));
    qtest_writel(qts, VCMD + 0x48, 0xffff00ff);
    qtest_writel(qts, VCMD + 0x50, RAM);
    qtest_writel(qts, VCMD + 0x58, ARRAY_SIZE(buf) / 2);
    qtest_writel(qts, VCMD + 0x40, 0x01);
    g_assert_cmphex(qtest_readl(qts, VCMD + 0x44), ==, IRQ_JMP);
}

/* rows x cols of v at the buffer, pitch bytes a row, and nothing else */
static void pp_check(QTestState *qts, uint32_t addr, unsigned cols,
                     unsigned rows, unsigned pitch, uint8_t v)
{
    uint8_t row[0x100];

    for (unsigned y = 0; y < 0x4000 / pitch; y++) {
        qtest_memread(qts, addr + y * pitch, row, pitch);
        for (unsigned x = 0; x < pitch; x++) {
            g_assert_cmphex(row[x], ==,
                            y < rows && x < cols ? v : PP_SENTINEL);
        }
    }
}

static void test_pp_downscale(void)
{
    QTestState *qts = qtest_init("-machine ingenic-a1");

    /* 64x64 to 24x16 whole picture, a non-integer ratio in x */
    pp_job(qts, (8 << 19) | (8 << 6), 0, (32 << 16) | 32, (24 << 16) | 16,
           (64 << 16) | 64, 0x60004000, false);
    pp_check(qts, PP_LUMA_BUF, 24, 16, 64, 0x80);
    pp_check(qts, PP_CHROMA_BUF, 24, 8, 64, 0x80);
    qtest_quit(qts);
}

/*
 * A scale mode of 3 is no downscale and has no filter table: filter taps
 * for it do not send the unit to a table that was never read
 */
static void test_pp_mode3(void)
{
    QTestState *qts = qtest_init("-machine ingenic-a1");

    pp_modes = (3 << 25) | (3 << 23);
    qtest_writel(qts, DEC + 4 * 0x1b9, 9 | 9 << 12);
    pp_job(qts, (8 << 19) | (8 << 6), 0, (32 << 16) | 32, (24 << 16) | 16,
           (64 << 16) | 64, 0x60004000, false);
    pp_modes = (2 << 25) | (2 << 23);
    qtest_quit(qts);
}

/*
 * A table for the first axis that reads and taps that make none for the
 * second: the first one's filter is let go once
 */
static void test_pp_badtaps(void)
{
    QTestState *qts = qtest_init("-machine ingenic-a1");

    qtest_writel(qts, DEC + 4 * 0x1b9, 9 | 4 << 12);
    qtest_writel(qts, DEC + 4 * 0x1bb, RAM + 0x40000);
    pp_job(qts, (8 << 19) | (8 << 6), 0, (32 << 16) | 32, (24 << 16) | 16,
           (64 << 16) | 64, 0x60004000, false);
    qtest_quit(qts);
}

static void test_pp_crop(void)
{
    QTestState *qts = qtest_init("-machine ingenic-a1");

    /* the 32x32 window at 16,16 to 16x16, NV21 order */
    pp_job(qts, (8 << 19) | (8 << 6), (8 << 16) | 8, (16 << 16) | 16,
           (16 << 16) | 16, (32 << 16) | 32, 0x80008000, true);
    pp_check(qts, PP_LUMA_BUF, 16, 16, 32, 0x80);
    pp_check(qts, PP_CHROMA_BUF, 16, 8, 32, 0x80);
    qtest_quit(qts);
}

/*
 * An A1N's output for a 640x360 picture of 128, 20:1: the products' cut
 * bits show, and so do the columns of 64 samples the unit works in. The
 * digits are the bytes less 120.
 */
static void test_pp_box(void)
{
    static const char *const silicon[] = {
        "88868868878878888886886887888888",
        "88868868878878888886886887887888",
        "88868868878878888886886887887888",
        "77767767777777777776776777777777",
        "77767767777777777776776777777777",
        "77767767777777777776776777778777",
        "77767767777777777776776777777777",
        "77767767777777777776776777777777",
        "77767767777777777776776777777777",
        "77767767777777777776776777777777",
        "77767767777777777776776777778777",
        "77767767777777777776776777777777",
        "77767767777777777776776777777777",
        "77767767777777777776776777777777",
        "77767767777777777776776777777777",
        "77767767777777777776776777778777",
        "88868868878878888886886887887888",
        "88868868878878888886886887887888",
        "88778866778866888877886677886688",
        "88778866778866888877886677886688",
        "88778866778866888877886677886688",
        "77777766777766777777776677776677",
        "77777766777766777777776677776677",
        "77777766777766777777776677776677",
        "77777766777766777777776677776677",
        "77777766777766777777776677776677",
        "77777766777766777777776677776677",
    };
    QTestState *qts = qtest_init("-machine ingenic-a1");
    uint8_t row[32];

    G_STATIC_ASSERT(ARRAY_SIZE(silicon) == 18 + 9);
    pp_job(qts, (80 << 19) | (45 << 6), 0, (320 << 16) | 180,
           (32 << 16) | 18, (32 << 16) | 32, 0x0ccd0ccd, false);
    for (unsigned y = 0; y < ARRAY_SIZE(silicon); y++) {
        qtest_memread(qts, y < 18 ? PP_LUMA_BUF + y * 32 :
                      PP_CHROMA_BUF + (y - 18) * 32, row, sizeof(row));
        for (unsigned x = 0; x < sizeof(row); x++) {
            row[x] -= 120 - '0';
        }
        g_assert_cmpmem(row, sizeof(row), silicon[y], sizeof(row));
    }
    qtest_quit(qts);
}

/*
 * A grey picture of width/8 and height/8 in pic (bits 4:0: references), its
 * window len bytes of a junk slice, and a stall for its end
 */
static void job_start(QTestState *qts, uint32_t mode, uint32_t pic,
                      uint32_t len)
{
    const uint8_t h264[] = { 0, 0, 0, 1, 0x65, 0x88, 0x84 };
    const uint8_t hevc[] = { 0, 0, 0, 1, 0x02, 0x01, 0x80 };
    const uint32_t buf[] = {
        OP_WREG(1, 0x100c), mode << 27,
        OP_WREG(1, 0x1010), pic,
        OP_WREG(1, 0x1018), len,
        OP_WREG(1, 0x12a4), RAM + 0x100000,
        OP_WREG(1, 0x1104), RAM + 0x200000,
        OP_WREG(1, 0x118c), RAM + 0x600000,
        OP_WREG(1, 0x1408), 0x80000,
        OP_WREG(1, 0x140c), 0,
        OP_WREG(1, 0x1004), 1,
        OP_STALL(0x100), 0,
        OP_RREG(1, 0x1004), STATUS, 0, 0,
        OP_JMP, 0, 0, 3,
    };

    qtest_writel(qts, RAM + 0x200000, 0);
    qtest_writel(qts, STATUS, 0);
    qtest_memwrite(qts, RAM + 0x100000, mode == 0x0f ? h264 : hevc, 7);
    put(qts, RAM, buf, ARRAY_SIZE(buf));
    qtest_writel(qts, VCMD + 0x48, 0xffff00ff);
    qtest_writel(qts, VCMD + 0x50, RAM);
    qtest_writel(qts, VCMD + 0x58, ARRAY_SIZE(buf) / 2);
    qtest_writel(qts, VCMD + 0x64, 0xffffffff);
    qtest_writel(qts, VCMD + 0x40, 0x01);
}

static bool job_done(QTestState *qts)
{
    return qtest_readl(qts, VCMD + 0x44) == IRQ_JMP;
}

/* The picture and the registers are there with the interrupt; clears it */
static void job_check(QTestState *qts)
{
    g_assert_true(job_done(qts));
    g_assert_true(qtest_get_irq(qts, 42));
    g_assert_cmphex(qtest_readl(qts, STATUS), ==, 0x1100);
    g_assert_cmphex(qtest_readl(qts, RAM + 0x200000), ==, 0x80808080);
    qtest_writel(qts, VCMD + 0x44, IRQ_JMP);
    g_assert_false(qtest_get_irq(qts, 42));
}

#define PIC(w, h, p)    ((w) / 8 << 19 | (h) / 8 << 6 | (p))

/* A job takes the time measured on an A1N, in guest time */
static void test_job_time(void)
{
    static const struct {
        uint32_t mode, pic, len;
        int64_t ns;
    } jobs[] = {
        { 0x0f, PIC(640, 368, 1), 7000, 497889 },
        { 0x0f, PIC(640, 368, 1), 84200, 1128280 },
        { 0x0c, PIC(640, 360, 1), 7000, 459878 },
        { 0x0c, PIC(640, 360, 0), 89800, 1472720 },
        { 0x0c, PIC(1920, 1080, 1), 60000, 4138905 },
        { 0x0c, PIC(1920, 1080, 0), 141800, 3545856 },
        /* two references make no intra picture of it */
        { 0x0c, PIC(1920, 1080, 2), 60000, 4138905 },
    };
    QTestState *qts = qtest_init("-machine ingenic-a1");

    qtest_irq_intercept_in(qts, "/machine/soc/intc");
    for (unsigned i = 0; i < ARRAY_SIZE(jobs); i++) {
        job_start(qts, jobs[i].mode, jobs[i].pic, jobs[i].len);
        qtest_clock_step(qts, jobs[i].ns - 1);
        g_assert_false(job_done(qts));
        qtest_clock_step(qts, 1);
        job_check(qts);
    }
    qtest_quit(qts);

    /* off, the mean of them, whatever the job */
    qts = qtest_init("-machine ingenic-a1 "
                     "-global ingenic-a1-vc8000d.silicon-time=off");
    qtest_irq_intercept_in(qts, "/machine/soc/intc");
    job_start(qts, 0x0c, PIC(1920, 1080, 1), 60000);
    qtest_clock_step(qts, 543999);
    g_assert_false(job_done(qts));
    qtest_clock_step(qts, 1);
    job_check(qts);
    qtest_quit(qts);
}

/*
 * vdec.ko closes a killed process: it clears the start bit under the job
 * and waits for the idle state, then starts the sequencer on what is left.
 * The job's chain goes no further.
 */
static void test_halt(void)
{
    QTestState *qts = qtest_init("-machine ingenic-a1");
    const uint32_t next[] = {
        OP_JMP, 0, 0, 7,
    };

    qtest_irq_intercept_in(qts, "/machine/soc/intc");
    g_assert_cmphex(qtest_readl(qts, VCMD + 0x3c) & 7, ==, 0);
    job_start(qts, 0x0f, PIC(640, 368, 1), 7000);
    g_assert_cmphex(qtest_readl(qts, VCMD + 0x3c) & 7, !=, 0);
    qtest_clock_step(qts, 100000);
    qtest_writel(qts, VCMD + 0x40, 0x20);
    g_assert_cmphex(qtest_readl(qts, VCMD + 0x3c) & 7, ==, 2);
    qtest_clock_step(qts, 100000000);
    g_assert_cmphex(qtest_readl(qts, VCMD + 0x3c) & 7, ==, 0);
    g_assert_cmphex(qtest_readl(qts, STATUS), ==, 0);
    g_assert_cmphex(qtest_readl(qts, VCMD + 0x44), ==, IRQ_ABORT);
    g_assert_true(qtest_get_irq(qts, 42));
    qtest_writel(qts, VCMD + 0x44, IRQ_ABORT);
    g_assert_false(qtest_get_irq(qts, 42));
    /* stopped once more, there is nothing to stop */
    qtest_writel(qts, VCMD + 0x40, 0x20);
    g_assert_cmphex(qtest_readl(qts, VCMD + 0x44), ==, 0);

    put(qts, RAM + 0x800, next, ARRAY_SIZE(next));
    qtest_writel(qts, VCMD + 0x50, RAM + 0x800);
    qtest_writel(qts, VCMD + 0x40, 0x21);
    g_assert_cmphex(qtest_readl(qts, VCMD + 0x3c) & 7, ==, 3);
    g_assert_cmphex(qtest_readl(qts, VCMD + 0x44), ==, IRQ_JMP);
    qtest_quit(qts);
}

/*
 * libimp ends a job with a stall on the cache channel too, after it shuts
 * it: the job takes its time, and the channel 8 us more
 */
static void test_cache_stall(void)
{
    QTestState *qts = qtest_init("-machine ingenic-a1");
    const uint32_t buf[] = {
        OP_WREG(1, 0x100c), 0,
        OP_WREG(1, 0x1004), 1,
        OP_STALL(0x100), 0,
        OP_WREG(1, 0x2020), 0,
        OP_STALL(0x400), 0,
        OP_JMP, 0, 0, 7,
    };

    put(qts, RAM, buf, ARRAY_SIZE(buf));
    qtest_writel(qts, VCMD + 0x50, RAM);
    qtest_writel(qts, VCMD + 0x40, 0x01);
    qtest_clock_step(qts, 543999);
    g_assert_cmphex(qtest_readl(qts, VCMD + 0x44), ==, 0);
    qtest_clock_step(qts, 1);
    g_assert_cmphex(qtest_readl(qts, VCMD + 0x44), ==, 0);
    qtest_clock_step(qts, 7999);
    g_assert_cmphex(qtest_readl(qts, VCMD + 0x44), ==, 0);
    qtest_clock_step(qts, 1);
    g_assert_cmphex(qtest_readl(qts, VCMD + 0x44), ==, IRQ_JMP);
    qtest_quit(qts);
}

/*
 * CPU0 runs the chain and waits for its end, over and over, and keeps how
 * long that takes by the 24 MHz OST. CPU1 reads a register of the decoder
 * all the time. An exception on either leaves its cause.
 */
#define PROG_LOAD       0x80010000
#define MB_PA           0x00400000
#define MB_CAUSE        0x00
#define MB_ROUNDS       0x04
#define MB_DONE         0x08
#define MB_READS        0x0c
#define MB_TIME         0x10
#define MB_GO           0x14
#define MB_EPC          0x18

static const uint32_t program[] = {
    /* CPU0 */
    0x3c10a040,         /* 00: lui s0, 0xa040 */
    0x40806000,         /* 04: mtc0 zero, c0_status */
    0x8e080014,         /* 08: lw t0, 20(s0) */
    0x1100fffe,         /* 0c: beqz t0, 08 */
    0x8e140004,         /* 10: lw s4, 4(s0) */
    0x3c088001,         /* 14: lui t0, 0x8001 */
    0x35080084,         /* 18: ori t0, t0, 0x84 */
    0x3c09b220,         /* 1c: lui t1, 0xb220 */
    0xad280f00,         /* 20: sw t0, 3840(t1) */
    0xad200040,         /* 24: sw zero, 64(t1) */
    0x8e08000c,         /* 28: lw t0, 12(s0) */
    0x1100fffe,         /* 2c: beqz t0, 28 */
    0x00009025,         /* 30: or s2, zero, zero */
    0x3c11b310,         /* 34: lui s1, 0xb310 */
    0x24130001,         /* 38: li s3, 1 */
    0x24150040,         /* 3c: li s5, 0x40 */
    0x3c16b200,         /* 40: lui s6, 0xb200 */
    0x3c0a0100,         /* 44: lui t2, 0x100 */
    0x8ed70010,         /* 48: lw s7, 16(s6) */
    0xae2a0050,         /* 4c: sw t2, 80(s1) */
    0xae330040,         /* 50: sw s3, 64(s1) */
    0x8e280044,         /* 54: lw t0, 68(s1) */
    0x1515fffe,         /* 58: bne t0, s5, 54 */
    0x00000000,         /* 5c: nop */
    0x26520001,         /* 60: addiu s2, s2, 1 */
    0x1654fff9,         /* 64: bne s2, s4, 4c */
    0xae350044,         /* 68: sw s5, 68(s1) */
    0x8ec80010,         /* 6c: lw t0, 16(s6) */
    0x01174023,         /* 70: subu t0, t0, s7 */
    0xae080010,         /* 74: sw t0, 16(s0) */
    0xae120008,         /* 78: sw s2, 8(s0) */
    0x1000ffff,         /* 7c: b 7c */
    0x00000000,         /* 80: nop */
    /* CPU1 */
    0x3c10a040,         /* 84: lui s0, 0xa040 */
    0x40806000,         /* 88: mtc0 zero, c0_status */
    0x3c11b310,         /* 8c: lui s1, 0xb310 */
    0x00009025,         /* 90: or s2, zero, zero */
    0x8e201000,         /* 94: lw zero, 4096(s1) */
    0x26520001,         /* 98: addiu s2, s2, 1 */
    0x1000fffd,         /* 9c: b 94 */
    0xae12000c,         /* a0: sw s2, 12(s0) */
};

/* The general exception vector */
static const uint32_t vector[] = {
    0x3c1aa040,         /* lui k0, 0xa040 */
    0x401b7000,         /* mfc0 k1, c0_epc */
    0xaf5b0018,         /* sw k1, 24(k0) */
    0x401b6800,         /* mfc0 k1, c0_cause */
    0x377b0001,         /* ori k1, k1, 1 */
    0xaf5b0000,         /* sw k1, 0(k0) */
    0x1000ffff,         /* b . */
    0x00000000,         /* nop */
};

/* The guest's clock is the host's here, and the decoder has its threads */
static QTestState *thread_init(const char *prop, unsigned val, char **path)
{
    uint8_t img[64 + sizeof(program)] = { 0 };
    int fd = g_file_open_tmp("ingenic-a1-vdec-XXXXXX", path, NULL);
    QTestState *qts;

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
    qts = qtest_initf("-machine ingenic-a1 -smp 2 -accel tcg -kernel %s "
                      "-global ingenic-a1-vc8000d.%s=%u", *path, prop, val);
    for (unsigned i = 0; i < ARRAY_SIZE(vector); i++) {
        qtest_writel(qts, 0x180 + 4 * i, vector[i]);
    }
    qtest_irq_intercept_in(qts, "/machine/soc/intc");
    return qts;
}

static void thread_wait(QTestState *qts)
{
    for (int i = 0; i < 20000 && !job_done(qts); i++) {
        g_usleep(500);
    }
}

/*
 * A host that takes 20 ms over a job of 0.5: to the guest it takes less than
 * 10, and neither core's accesses fail meanwhile
 */
static void test_thread_smp(void)
{
    const unsigned rounds = 50;
    g_autofree char *img = NULL;
    QTestState *qts = thread_init("x-host-delay-ms", 20, &img);
    uint32_t cause = 0, done = 0, time;

    /* fills in the buffer and the registers, and runs it once */
    job_start(qts, 0x0f, PIC(640, 368, 1), 7000);
    thread_wait(qts);
    job_check(qts);
    qtest_writel(qts, MB_PA + MB_ROUNDS, rounds);
    qtest_writel(qts, MB_PA + MB_GO, 1);
    for (int t = 0; t < 6000 && !cause && done != rounds; t++) {
        g_usleep(10 * 1000);
        done = qtest_readl(qts, MB_PA + MB_DONE);
        cause = qtest_readl(qts, MB_PA + MB_CAUSE);
    }
    time = qtest_readl(qts, MB_PA + MB_TIME);
    g_test_message("cause 0x%x at 0x%x, %u rounds, %u us each", cause,
                   qtest_readl(qts, MB_PA + MB_EPC), done,
                   time / 24 / rounds);
    g_assert_cmphex(cause, ==, 0);
    g_assert_cmpuint(done, ==, rounds);
    g_assert_cmpuint(time / 24 / rounds, >=, 497);
    g_assert_cmpuint(time / 24 / rounds, <, 10000);
    g_assert_cmpuint(qtest_readl(qts, MB_PA + MB_READS), >, rounds);
    qtest_quit(qts);
    unlink(img);
}

/*
 * A chain of 16 jobs of 498 us whose ends the host comes to 400 us late: the
 * guest has it after 8 ms and one delay, not 16 of them
 */
static void test_thread_late(void)
{
    const uint32_t buf[] = {
        OP_WREG(1, 0x100c), 0x0fu << 27,
        OP_WREG(1, 0x1010), PIC(640, 368, 1),
        OP_WREG(1, 0x1018), 7000,
        OP_WREG(1, 0x12a4), RAM + 0x100000,
        OP_WREG(1, 0x1104), RAM + 0x200000,
        OP_WREG(1, 0x118c), RAM + 0x600000,
        OP_WREG(1, 0x1408), 0x80000,
        OP_WREG(1, 0x140c), 0,
        OP_WREG(1, 0x1004), 1,
        OP_STALL(0x100), 0,
    };
    const unsigned jobs = 16, rounds = 20;
    g_autofree char *img = NULL;
    QTestState *qts = thread_init("x-late-us", 400, &img);
    uint32_t done = 0, time;

    for (unsigned i = 0; i < jobs; i++) {
        uint32_t at = RAM + 0x100 * i;
        const uint32_t jmp[] = {
            OP_JMP | (i < jobs - 1 ? JMP_GO : 0), at + 0x100, 0, i + 1,
        };

        put(qts, at, buf, ARRAY_SIZE(buf));
        put(qts, at + sizeof(buf), jmp, ARRAY_SIZE(jmp));
    }
    qtest_writel(qts, VCMD + 0x60, INT32_MAX);
    qtest_writel(qts, MB_PA + MB_ROUNDS, rounds);
    qtest_writel(qts, MB_PA + MB_GO, 1);
    for (int t = 0; t < 6000 && done != rounds; t++) {
        g_usleep(10 * 1000);
        done = qtest_readl(qts, MB_PA + MB_DONE);
    }
    time = qtest_readl(qts, MB_PA + MB_TIME) / 24 / rounds;
    g_test_message("%u chains, %u us each", done, time);
    g_assert_cmphex(qtest_readl(qts, MB_PA + MB_CAUSE), ==, 0);
    g_assert_cmpuint(done, ==, rounds);
    g_assert_cmpuint(time, >=, jobs * 497);
    g_assert_cmpuint(time, <, jobs * (497 + 300));
    qtest_quit(qts);
    unlink(img);
}

#ifdef CONFIG_LINUX
#define BUSY_THREADS    8

static void *busy_main(void *opaque)
{
    bool *stop = opaque;

    while (!qatomic_read(stop)) {
    }
    return NULL;
}

/*
 * One host CPU for QEMU's threads and eight busy ones: the guest's clock
 * leaves out what its cores wait for the CPU. A round takes 16 to 21 ms, and
 * 51 to 60 with the waits counted (measured on a 2.1 GHz x86 host).
 */
static uint32_t busy_host_us(void)
{
    const unsigned rounds = 200;
    g_autofree char *img = NULL;
    pthread_t busy[BUSY_THREADS];
    uint32_t cause = 0, done = 0, time;
    cpu_set_t all, one;
    bool stop = false;
    QTestState *qts;
    int cpu = 0;

    g_assert(!sched_getaffinity(0, sizeof(all), &all));
    while (!CPU_ISSET(cpu, &all)) {
        cpu++;
    }
    CPU_ZERO(&one);
    CPU_SET(cpu, &one);
    g_assert(!sched_setaffinity(0, sizeof(one), &one));
    qts = thread_init("x-host-delay-ms", 0, &img);
    job_start(qts, 0x0f, PIC(640, 368, 1), 7000);
    thread_wait(qts);
    job_check(qts);
    for (int i = 0; i < BUSY_THREADS; i++) {
        g_assert(!pthread_create(&busy[i], NULL, busy_main, &stop));
    }
    g_assert(!sched_setaffinity(0, sizeof(all), &all));

    qtest_writel(qts, MB_PA + MB_ROUNDS, rounds);
    qtest_writel(qts, MB_PA + MB_GO, 1);
    for (int t = 0; t < 6000 && !cause && done != rounds; t++) {
        g_usleep(10 * 1000);
        done = qtest_readl(qts, MB_PA + MB_DONE);
        cause = qtest_readl(qts, MB_PA + MB_CAUSE);
    }
    qatomic_set(&stop, true);
    for (int i = 0; i < BUSY_THREADS; i++) {
        pthread_join(busy[i], NULL);
    }
    time = qtest_readl(qts, MB_PA + MB_TIME);
    g_test_message("cause 0x%x, %u rounds, %u us each", cause, done,
                   time / 24 / rounds);
    g_assert_cmphex(cause, ==, 0);
    g_assert_cmpuint(done, ==, rounds);
    g_assert_cmpuint(time / 24 / rounds, >=, 497);
    qtest_quit(qts);
    unlink(img);
    return time / 24 / rounds;
}

/* The best of three: other tests may have that CPU as well */
static void test_thread_busy_host(void)
{
    uint32_t us = UINT32_MAX;

    for (int i = 0; i < 3 && us >= 35000; i++) {
        us = MIN(us, busy_host_us());
    }
    g_assert_cmpuint(us, <, 35000);
}
#endif

/*
 * A stop with a job in flight has it done, in RAM, and the chain goes on
 * after cont; the clock runs again for the next job
 */
static void test_thread_stop(void)
{
    g_autofree char *img = NULL;
    QTestState *qts = thread_init("x-host-delay-ms", 200, &img);

    for (int i = 0; i < 3; i++) {
        job_start(qts, 0x0f, PIC(640, 368, 1), 7000);
        g_usleep(i * 50 * 1000);
        g_assert_cmphex(qtest_readl(qts, RAM + 0x200000), ==, 0);
        qtest_qmp_assert_success(qts, "{'execute': 'stop'}");
        g_assert_cmphex(qtest_readl(qts, RAM + 0x200000), ==, 0x80808080);
        g_usleep(50 * 1000);
        g_assert_false(job_done(qts));
        qtest_qmp_assert_success(qts, "{'execute': 'cont'}");
        thread_wait(qts);
        job_check(qts);
    }
    qtest_quit(qts);
    unlink(img);
}

/* A reset drops the job in flight, and lets go of the clock */
static void test_thread_reset(void)
{
    g_autofree char *img = NULL;
    QTestState *qts = thread_init("x-host-delay-ms", 100, &img);

    for (int i = 0; i < 3; i++) {
        job_start(qts, 0x0f, PIC(640, 368, 1), 7000);
        g_usleep(i * 25 * 1000);
        qtest_system_reset(qts);
        g_usleep(150 * 1000);
        g_assert_cmphex(qtest_readl(qts, VCMD + 0x44), ==, 0);
        g_assert_cmphex(qtest_readl(qts, RAM + 0x200000), ==, 0);
        job_start(qts, 0x0f, PIC(640, 368, 1), 7000);
        thread_wait(qts);
        job_check(qts);
    }
    qtest_quit(qts);
    unlink(img);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    qtest_add_func("ingenic-a1-vc8000d/identity", test_identity);
    qtest_add_func("ingenic-a1-vc8000d/chain", test_chain);
    qtest_add_func("ingenic-a1-vc8000d/ends", test_ends);
    qtest_add_func("ingenic-a1-vc8000d/resume", test_resume);
    qtest_add_func("ingenic-a1-vc8000d/resume-snapshot", test_resume_snapshot);
    qtest_add_func("ingenic-a1-vc8000d/jump-irq", test_jump_irq);
    qtest_add_func("ingenic-a1-vc8000d/stop-in-stall", test_stop_in_stall);
    qtest_add_func("ingenic-a1-vc8000d/bus-error", test_bus_error);
    qtest_add_func("ingenic-a1-vc8000d/core-gate", test_core_gate);
    qtest_add_func("ingenic-a1-vc8000d/chain-filled-late",
                   test_chain_filled_late);
    qtest_add_func("ingenic-a1-vc8000d/unpatched-status",
                   test_unpatched_status);
    qtest_add_func("ingenic-a1-vc8000d/unpatched-status-gives-up",
                   test_unpatched_status_gives_up);
    qtest_add_func("ingenic-a1-vc8000d/empty-stream", test_empty_stream);
    qtest_add_func("ingenic-a1-vc8000d/pp-mode3", test_pp_mode3);
    qtest_add_func("ingenic-a1-vc8000d/pp-badtaps", test_pp_badtaps);
    qtest_add_func("ingenic-a1-vc8000d/direct", test_direct);
    qtest_add_func("ingenic-a1-vc8000d/tiles", test_tiles);
    qtest_add_func("ingenic-a1-vc8000d/pp-downscale", test_pp_downscale);
    qtest_add_func("ingenic-a1-vc8000d/pp-crop", test_pp_crop);
    qtest_add_func("ingenic-a1-vc8000d/pp-box", test_pp_box);
    qtest_add_func("ingenic-a1-vc8000d/job-time", test_job_time);
    qtest_add_func("ingenic-a1-vc8000d/halt", test_halt);
    qtest_add_func("ingenic-a1-vc8000d/cache-stall", test_cache_stall);
    qtest_add_func("ingenic-a1-vc8000d/thread/smp", test_thread_smp);
    qtest_add_func("ingenic-a1-vc8000d/thread/late", test_thread_late);
#ifdef CONFIG_LINUX
    qtest_add_func("ingenic-a1-vc8000d/thread/busy-host",
                   test_thread_busy_host);
#endif
    qtest_add_func("ingenic-a1-vc8000d/thread/stop", test_thread_stop);
    qtest_add_func("ingenic-a1-vc8000d/thread/reset", test_thread_reset);
    return g_test_run();
}
