/*
 * QTest testcase for the SigmaStar Infinity6C's IPU
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

/*
 * The IPU (DLA) engine aperture at 0x19000000 reads as zero and ignores
 * writes but for the job's registers, so the OEM HAL's read-modify-write
 * of the core control register during power-on completes. The test checks
 * the first and last words of the aperture and the core 0 registers the
 * HAL uses.
 *
 * A job: a write of bit 0 to +0x24 starts it; when its network is computed
 * and its time has passed (43 ms of virtual time by default) its outputs
 * are in the DRAM, +0x6C bit 0 is set and SPI 85 (main intc IRQ 53) is
 * raised, unless +0x70 bit 0 masks it; a write of bit 0 to +0x74 clears
 * both. A second start, a 1 to +0x00 and a reset drop a job in progress. A
 * job that can not be run ends the same way, its outputs untouched.
 *
 * The networks computed are sigmastar-i6c-ipu-net.h's, through the MIU MMU
 * and without it. The bytes around the outputs must stay as they were.
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/units.h"
#include <glib/gstdio.h>
#include "libqtest.h"
#include "sigmastar-i6c-ipu-net.h"
#include "sigmastar-i6c-migrate.h"

#define IPU_BASE        0x19000000
#define IPU_SIZE        0x00390000
#define IPU_DROP        (IPU_BASE + 0x00)
#define IPU_STREAM      (IPU_BASE + 0x0c)
#define IPU_STREAM_SIZE (IPU_BASE + 0x10)
#define IPU_START       (IPU_BASE + 0x24)
#define IPU_DONE        (IPU_BASE + 0x6c)
#define IPU_MASK        (IPU_BASE + 0x70)
#define IPU_CLEAR       (IPU_BASE + 0x74)
#define IPU_CYCLES      (IPU_BASE + 0x308)
#define IPU_SWDISP      (IPU_BASE + 0x4078)
#define IPU_BR(n)       (IPU_BASE + 0x10600 + (n) * 4)
#define IPU_TABLE       (IPU_BASE + 0x340004)
#define IPU_TABLE_SIZE  (IPU_BASE + 0x340008)
#define IPU_TABLE_CTRL  (IPU_BASE + 0x340010)

#define RIU             0x1F000000
#define REG(bank, r)    (RIU + (bank) * 0x200 + (r) * 4)
#define INTC_IRQ_MASK(k) REG(0x1009, 0x54 + (k) / 16)
#define SPI_IRQ(k)      (32 + (k))
#define IPU_LINE        53

/* The MIU MMU: 32 KiB pages, MIU 0x40000000 and up */
#define MMU(r)          REG(0x1659, (r))
#define MMU_PAGE        0x8000
#define MMU_WINDOW      0x40000000

#define DRAM            0x20000000

#define DELAY_US        43000
#define DELAY_NS        (DELAY_US * 1000LL)

/* Where the tests put a job, as MIU addresses */
#define NET             0x01000000
#define VAR             0x01100000
#define PICTURE         0x01200000
#define OUTPUT(n)       (0x01300000 + (n) * 0x1000)

#define FILL            0xa5
/* A word of the first network that nothing looks at, near its stream's end */
#define NET_SPARE_WORD  0xc10
/* The byte with the code of its transpose, packed */
#define NET_TURN_CODE   0xb84
#define AROUND          256     /* bytes looked at before and after */

static void test_ipu_aperture(void)
{
    QTestState *qts = qtest_init("-machine ssc378de -accel tcg");
    /* CoreCtrl +0x08 (0x19360008): Hal_Ipu_PowerOn's RMW target */
    qtest_writel(qts, IPU_BASE + 0x360008, 0xffffffff);
    g_assert_cmphex(qtest_readl(qts, IPU_BASE + 0x360008), ==, 0);
    /* the job registers' block (0x19000000): the done status +0x6C */
    g_assert_cmphex(qtest_readl(qts, IPU_BASE + 0x00000), ==, 0);
    g_assert_cmphex(qtest_readl(qts, IPU_BASE + 0x0006c), ==, 0);
    /* the aperture's first and last words */
    qtest_writel(qts, IPU_BASE, 0x12345678);
    g_assert_cmphex(qtest_readl(qts, IPU_BASE), ==, 0);
    qtest_writel(qts, IPU_BASE + IPU_SIZE - 4, 0x9abcdef0);
    g_assert_cmphex(qtest_readl(qts, IPU_BASE + IPU_SIZE - 4), ==, 0);
    /* what a start takes reads back, by bytes too; a reset clears it */
    qtest_writel(qts, IPU_STREAM, 0x01234567);
    qtest_writeb(qts, IPU_STREAM + 1, 0x89);
    g_assert_cmphex(qtest_readl(qts, IPU_STREAM), ==, 0x01238967);
    g_assert_cmphex(qtest_readw(qts, IPU_STREAM + 2), ==, 0x0123);
    qtest_writel(qts, IPU_BR(0), 0x11);
    qtest_writel(qts, IPU_BR(7), 0x77);
    g_assert_cmphex(qtest_readl(qts, IPU_BR(0)), ==, 0x11);
    g_assert_cmphex(qtest_readl(qts, IPU_BR(7)), ==, 0x77);
    qtest_system_reset(qts);
    g_assert_cmphex(qtest_readl(qts, IPU_STREAM), ==, 0);
    g_assert_cmphex(qtest_readl(qts, IPU_BR(7)), ==, 0);
    qtest_quit(qts);
}

static void irq_setup(QTestState *qts)
{
    qtest_writew(qts, INTC_IRQ_MASK(IPU_LINE),
                 0xffff & ~(1 << (IPU_LINE % 16)));
}

static QTestState *ipu_start_args(const char *args)
{
    QTestState *qts = qtest_initf("-machine ssc378de %s", args);

    qtest_irq_intercept_in(qts, "/machine/gic");
    irq_setup(qts);
    return qts;
}

static QTestState *ipu_start(void)
{
    return ipu_start_args("");
}

static bool ipu_irq(QTestState *qts)
{
    return qtest_get_irq(qts, SPI_IRQ(IPU_LINE));
}

/* A job ends after the delay, and the clear takes the done back */
static void test_ipu_job(void)
{
    QTestState *qts = ipu_start();

    /* a write without bit 0 starts nothing */
    qtest_writel(qts, IPU_START, 0x2);
    qtest_clock_step(qts, DELAY_NS * 2);
    g_assert_cmphex(qtest_readl(qts, IPU_DONE), ==, 0);
    g_assert_false(ipu_irq(qts));

    /* the driver's read-modify-write of +0x24 */
    qtest_writel(qts, IPU_START, qtest_readl(qts, IPU_START) | 1);
    qtest_clock_step(qts, DELAY_NS - 1);
    g_assert_cmphex(qtest_readl(qts, IPU_DONE), ==, 0);
    g_assert_false(ipu_irq(qts));
    qtest_clock_step(qts, 1);
    g_assert_cmphex(qtest_readl(qts, IPU_DONE), ==, 1);
    g_assert_true(ipu_irq(qts));
    /* the swdisp status and the start read 0 all the while */
    g_assert_cmphex(qtest_readl(qts, IPU_SWDISP), ==, 0);
    g_assert_cmphex(qtest_readl(qts, IPU_START), ==, 0);
    /* the cycles of 43 ms at 400 MHz */
    g_assert_cmpuint(qtest_readl(qts, IPU_CYCLES), ==, DELAY_US * 400);
    g_assert_cmpuint(qtest_readl(qts, IPU_CYCLES + 4), ==, 0);

    /* the handler's read-modify-write of +0x74 */
    qtest_writel(qts, IPU_CLEAR, qtest_readl(qts, IPU_CLEAR) | 1);
    g_assert_cmphex(qtest_readl(qts, IPU_DONE), ==, 0);
    g_assert_false(ipu_irq(qts));
    g_assert_cmphex(qtest_readl(qts, IPU_CLEAR), ==, 0);

    /* a start takes the done of the job before with it */
    qtest_writel(qts, IPU_START, 1);
    qtest_clock_step(qts, DELAY_NS);
    g_assert_true(ipu_irq(qts));
    qtest_writel(qts, IPU_START, 1);
    g_assert_cmphex(qtest_readl(qts, IPU_DONE), ==, 0);
    g_assert_false(ipu_irq(qts));
    qtest_clock_step(qts, DELAY_NS);
    g_assert_cmphex(qtest_readl(qts, IPU_DONE), ==, 1);
    qtest_writel(qts, IPU_CLEAR, 1);

    /* one done per start: a second clear does nothing, no done follows */
    qtest_writel(qts, IPU_CLEAR, 1);
    g_assert_cmphex(qtest_readl(qts, IPU_DONE), ==, 0);
    g_assert_false(ipu_irq(qts));
    qtest_clock_step(qts, DELAY_NS * 4);
    g_assert_cmphex(qtest_readl(qts, IPU_DONE), ==, 0);
    g_assert_false(ipu_irq(qts));
    qtest_quit(qts);
}

/* With +0x70 bit 0 set the done is seen but raises no interrupt */
static void test_ipu_mask(void)
{
    QTestState *qts = ipu_start();

    qtest_writel(qts, IPU_MASK, 1);
    g_assert_cmphex(qtest_readl(qts, IPU_MASK), ==, 1);
    qtest_writel(qts, IPU_START, 1);
    qtest_clock_step(qts, DELAY_NS);
    g_assert_cmphex(qtest_readl(qts, IPU_DONE), ==, 1);
    g_assert_false(ipu_irq(qts));
    /* Hal_Ipu_UnmaskIpuDoneIrq: the pending done raises the line */
    qtest_writel(qts, IPU_MASK, qtest_readl(qts, IPU_MASK) & ~1);
    g_assert_true(ipu_irq(qts));
    qtest_writel(qts, IPU_CLEAR, 1);
    g_assert_false(ipu_irq(qts));
    qtest_quit(qts);
}

/* A log of @what, a "-d" item or a "-trace" pattern */
typedef struct Log {
    char *path, *args;
} Log;

static Log log_new(const char *what)
{
    Log log = { };
    int fd = g_file_open_tmp("sigmastar-i6c-ipu-XXXXXX", &log.path, NULL);

    g_assert_cmpint(fd, >=, 0);
    close(fd);
    log.args = g_strdup_printf("%s -D %s", what, log.path);
    return log;
}

static void log_free(Log *log)
{
    g_unlink(log->path);
    g_free(log->path);
    g_free(log->args);
}

/* The lines that say @what */
static int log_lines(const Log *log, const char *what)
{
    g_autofree char *text = NULL;
    int n = 0;

    g_assert_true(g_file_get_contents(log->path, &text, NULL, NULL));
    for (char *p = text; (p = strstr(p, what)); p++) {
        n++;
    }
    return n;
}

/* A network, a picture and room for the outputs */

/* @n rows of @hex into @p */
static void unhex(uint8_t *p, const IpuHex *hex, size_t n)
{
    for (size_t i = 0; i < n; i++) {
        for (size_t j = 0; hex[i].hex[j * 2]; j++) {
            p[hex[i].at + j] = g_ascii_xdigit_value(hex[i].hex[j * 2]) << 4 |
                               g_ascii_xdigit_value(hex[i].hex[j * 2 + 1]);
        }
    }
}

/* The CPU's address of a MIU address, in the MIU MMU's window or not */
static uint32_t cpu(uint32_t miu)
{
    return miu + DRAM;
}

static uint8_t *net_bytes(const IpuTestNet *t)
{
    uint8_t *net = g_malloc0(NET_MAX_SIZE);

    if (t->table == NET_TABLE) {
        unhex(net, section0_hex, ARRAY_SIZE(section0_hex));
    }
    unhex(net, t->hex, t->rows);
    return net;
}

static void put_net_of(QTestState *qts, uint32_t at, const IpuTestNet *t)
{
    g_autofree uint8_t *net = net_bytes(t);
    uint8_t pic[NET_PICTURE_SIZE];

    if (t->table == NET_TABLE) {
        unhex(pic, picture_hex, ARRAY_SIZE(picture_hex));
    } else {
        unhex(pic, square_hex, ARRAY_SIZE(square_hex));
    }
    qtest_memwrite(qts, cpu(at + NET), net, t->size);
    qtest_memwrite(qts, cpu(at + PICTURE), pic, sizeof(pic));
}

static void put_net(QTestState *qts, uint32_t at)
{
    put_net_of(qts, at, &net_first);
}

static void put_outputs(QTestState *qts, uint32_t at)
{
    for (int i = 0; i < NET_OUTPUTS; i++) {
        qtest_memset(qts, cpu(at + OUTPUT(i) - AROUND), FILL,
                     net_output_size[i] + 2 * AROUND);
    }
}

/* The registers of a job, as the driver sets them */
static void put_regs_of(QTestState *qts, uint32_t at, const IpuTestNet *t)
{
    qtest_writel(qts, IPU_TABLE, (at + NET + t->table) >> 4);
    qtest_writel(qts, IPU_TABLE_SIZE, t->table_size >> 4);
    qtest_writel(qts, IPU_TABLE_CTRL, 1);
    qtest_writel(qts, IPU_BR(0), (at + NET + NET_SECTION0) >> 4);
    qtest_writel(qts, IPU_BR(1), (at + VAR) >> 4);
    qtest_writel(qts, IPU_BR(2), (at + VAR) >> 4);
    qtest_writel(qts, IPU_BR(4), (at + PICTURE) >> 4);
    for (int i = 0; i < NET_OUTPUTS; i++) {
        qtest_writel(qts, IPU_BR(5 + i), (at + OUTPUT(i)) >> 4);
    }
    qtest_writel(qts, IPU_STREAM, (at + NET + t->stream) >> 4);
    qtest_writel(qts, IPU_STREAM_SIZE, t->stream_size >> 4);
}

static void put_regs(QTestState *qts, uint32_t at)
{
    put_regs_of(qts, at, &net_first);
}

static void put_job(QTestState *qts, uint32_t at)
{
    put_net(qts, at);
    put_outputs(qts, at);
    put_regs(qts, at);
}

static void start(QTestState *qts)
{
    qtest_writel(qts, IPU_DROP, 1);
    qtest_writel(qts, IPU_DROP, 0);
    qtest_writel(qts, IPU_START, 1);
}

/* The job's time has passed; its result can take a little longer */
static void wait_done(QTestState *qts)
{
    for (int i = 0; i < 30000 && !qtest_readl(qts, IPU_DONE); i++) {
        g_usleep(1000);
    }
    g_assert_cmphex(qtest_readl(qts, IPU_DONE), ==, 1);
    g_assert_true(ipu_irq(qts));
    qtest_writel(qts, IPU_CLEAR, 1);
    g_assert_cmphex(qtest_readl(qts, IPU_DONE), ==, 0);
    g_assert_false(ipu_irq(qts));
}

static void run_job(QTestState *qts)
{
    start(qts);
    qtest_clock_step(qts, DELAY_NS - 1);
    /* the time is not over, whatever the worker has done */
    g_usleep(2000);
    g_assert_cmphex(qtest_readl(qts, IPU_DONE), ==, 0);
    qtest_clock_step(qts, 1);
    wait_done(qts);
}

static bool all_fill(const uint8_t *p, size_t n)
{
    for (size_t i = 0; i < n; i++) {
        if (p[i] != FILL) {
            return false;
        }
    }
    return true;
}

/* Output @i has been written with @md5's bytes, or (NULL) not at all */
static void check_output_of(QTestState *qts, uint32_t at, int i,
                            uint32_t size, const char *md5)
{
    g_autofree uint8_t *p = g_malloc(size + 2 * AROUND);

    qtest_memread(qts, cpu(at + OUTPUT(i) - AROUND), p, size + 2 * AROUND);
    g_assert_true(all_fill(p, AROUND));
    g_assert_true(all_fill(p + AROUND + size, AROUND));
    if (md5) {
        g_autofree char *sum = g_compute_checksum_for_data(G_CHECKSUM_MD5,
                                                           p + AROUND, size);

        g_assert_cmpstr(sum, ==, md5);
    } else {
        g_assert_true(all_fill(p + AROUND, size));
    }
}

static void check_output(QTestState *qts, uint32_t at, int i, const char *md5)
{
    check_output_of(qts, at, i, net_output_size[i], md5);
}

static void check_outputs(QTestState *qts, uint32_t at)
{
    int16_t v[8][8];

    qtest_memread(qts, cpu(at + OUTPUT(0)), v, sizeof(v));
    for (int y = 0; y < 8; y++) {
        for (int x = 0; x < 8; x++) {
            g_assert_cmpint((int16_t)le16_to_cpu(v[y][x]), ==,
                            net_output0[y][x]);
        }
    }
    for (int i = 0; i < NET_OUTPUTS; i++) {
        check_output(qts, at, i, net_first.md5[i]);
    }
}

static void check_untouched(QTestState *qts, uint32_t at)
{
    for (int i = 0; i < NET_OUTPUTS; i++) {
        check_output(qts, at, i, NULL);
    }
}

/* The network's outputs, to the byte, and again after another picture */
static void test_ipu_net(void)
{
    QTestState *qts = ipu_start();
    uint8_t grey[NET_PICTURE_SIZE];
    uint8_t other[128], out[128];

    put_job(qts, 0);
    run_job(qts);
    check_outputs(qts, 0);

    memset(grey, 0x80, sizeof(grey));
    qtest_memwrite(qts, cpu(PICTURE), grey, sizeof(grey));
    put_outputs(qts, 0);
    qtest_memread(qts, cpu(OUTPUT(0)), out, sizeof(out));
    run_job(qts);
    qtest_memread(qts, cpu(OUTPUT(0)), other, sizeof(other));
    g_assert_cmpint(memcmp(out, other, sizeof(out)), !=, 0);

    put_job(qts, 0);
    run_job(qts);
    check_outputs(qts, 0);

    /* the same network as the newer compiler writes it, and back */
    put_net_of(qts, 0, &net_newer);
    put_outputs(qts, 0);
    put_regs_of(qts, 0, &net_newer);
    run_job(qts);
    for (int i = 0; i < NET_OUTPUTS; i++) {
        check_output(qts, 0, i, net_newer.md5[i]);
    }
    put_job(qts, 0);
    run_job(qts);
    check_outputs(qts, 0);
    qtest_quit(qts);
}

/*
 * The smaller networks: one with the page table changed in the middle of a
 * layer and spare rows across two planes, one whose record is taken before
 * anyone else needs its page, and one that must be refused
 */
static void test_ipu_net_tiles(void)
{
    static const IpuTestNet *const nets[] = {
        &net_spare, &net_early, &net_unclear,
    };
    Log log = log_new("-d unimp");
    QTestState *qts = ipu_start_args(log.args);

    for (int n = 0; n < ARRAY_SIZE(nets); n++) {
        const IpuTestNet *t = nets[n];

        put_net_of(qts, 0, t);
        for (int i = 0; i < NET_OUTPUTS; i++) {
            qtest_memset(qts, cpu(OUTPUT(i) - AROUND), FILL,
                         t->output_size[i] + 2 * AROUND);
        }
        put_regs_of(qts, 0, t);
        run_job(qts);
        for (int i = 0; i < NET_OUTPUTS; i++) {
            check_output_of(qts, 0, i, t->output_size[i], t->md5[i]);
        }
        g_assert_cmpint(log_lines(&log, "sstar-ipu:"), ==,
                        t == &net_unclear);
    }
    g_assert_cmpint(log_lines(&log, "a tensor of two possible layouts"), ==,
                    1);
    qtest_quit(qts);
    log_free(&log);
}

/* The picture is taken at the start: what comes after does not count */
static void test_ipu_taken(void)
{
    QTestState *qts = ipu_start();

    put_job(qts, 0);
    run_job(qts);
    put_outputs(qts, 0);
    start(qts);
    qtest_memset(qts, cpu(PICTURE), 0, NET_PICTURE_SIZE);
    qtest_writel(qts, IPU_BR(5), OUTPUT(8) >> 4);
    qtest_clock_step(qts, DELAY_NS);
    wait_done(qts);
    check_outputs(qts, 0);
    qtest_quit(qts);
}

static void map(QTestState *qts, uint32_t miu, uint16_t page)
{
    qtest_writew(qts, MMU(0x02), 0x8000 | (miu - MMU_WINDOW) / MMU_PAGE);
    qtest_writew(qts, MMU(0x03), page);
    qtest_writew(qts, MMU(0x0a), 3);
}

static void mmu_on(QTestState *qts)
{
    qtest_writew(qts, MMU(0x00), 0x0010);
    qtest_writew(qts, MMU(0x05), MMU_WINDOW >> 27);
    qtest_writew(qts, MMU(0x06), 0);
    qtest_writew(qts, MMU(0x00), 0x0001);
}

/*
 * Every buffer in the window, each across a page's end, and the DRAM pages
 * behind them neither in order nor side by side
 */
static void test_ipu_mmu(void)
{
    /* 0x...8000 less so many bytes, so that a page ends in the buffer */
    const uint32_t at = MMU_WINDOW + MMU_PAGE - 0x40;
    const uint32_t buf[] = { NET, VAR, PICTURE, OUTPUT(0) };
    QTestState *qts = ipu_start();
    uint16_t page = 0x900;
    uint8_t b[4];

    mmu_on(qts);
    for (int i = 0; i < ARRAY_SIZE(buf); i++) {
        map(qts, MMU_WINDOW + buf[i], page);
        map(qts, MMU_WINDOW + buf[i] + MMU_PAGE, page - 0x20);
        page -= 3;
    }
    put_job(qts, at);
    /* it is through the table that the buffers are in one piece */
    qtest_memread(qts, DRAM + 0x900 * MMU_PAGE + MMU_PAGE - 0x40, b, 4);
    g_assert_cmphex(ldl_le_p(b), ==, 0x000d0000);
    qtest_memread(qts, DRAM + 0x901 * MMU_PAGE, b, 4);
    g_assert_cmphex(ldl_le_p(b), ==, 0);
    run_job(qts);
    check_outputs(qts, at);

    /* an output with a page that is not mapped: none is written */
    put_outputs(qts, at);
    map(qts, MMU_WINDOW + OUTPUT(0) + MMU_PAGE, 0xfff);
    run_job(qts);
    map(qts, MMU_WINDOW + OUTPUT(0) + MMU_PAGE, page + 3 - 0x20);
    check_untouched(qts, at);
    run_job(qts);
    check_outputs(qts, at);
    qtest_quit(qts);
}

/*
 * What can not be run: the outputs stay, the done comes, one line is
 * logged a network, and the network runs again when it is put right
 */
static void test_ipu_refused(void)
{
    static const struct {
        const char *why;
        uint32_t at;
        uint8_t len;
        uint8_t is[24], to[24];
        bool said;      /* the line has been logged for this network */
    } bad[] = {
        /* the stream: a packet longer than it, bits that are no code */
        { "a packet's length", 0xc08, 1, { 0x21 }, { 0xf1 } },
        { "bits that are no code", 0x530, 4,
          { 0x19, 0xc0, 0x07, 0x50 }, { 0x03, 0xc0, 0x07, 0x80 } },
        /* its last chunk of another kind, or past the end; another end */
        { "a chunk that is not known", 0xc00, 4,
          { 3, 0, 0, 0 }, { 3, 0, 0, 0x40 } },
        { "a chunk that is not known", 0xc00, 4,
          { 3, 0, 0, 0 }, { 4, 0, 0, 0 } },
        { "a stream without the known end", 0xc2c, 4,
          { 1, 0, 0, 0 }, { 2, 0, 0, 0 } },
        /* the transpose's unit packet is one of a unit not known */
        { "an operator that is not known", NET_TURN_CODE, 1,
          { 0xfb }, { 0xff } },
        /* the page table: page 2 past 16 MiB, or without an entry */
        { "an entry of the page table", 0x50c, 2, { 0, 0 }, { 0, 8 } },
        { "a page that has no entry", 0x50c, 2, { 0, 0 }, { 0xff, 0xff } },
        /* no record; the first or the second with another number */
        { "no page table", 0x500, 24,
          { 4, 0, 0, 0, 4, 0, 0, 0, 1, 0, 0, 0,
            0, 0, 1, 0, 1, 0, 1, 0, 1, 0, 3, 0 }, { 0 } },
        { "a record of the page table out of order", 0x502, 1, { 0 }, { 1 } },
        { "a record of the page table out of order", 0x512, 1, { 1 }, { 2 } },
        /* the last word is not 0 */
        { "words after the page table's last record", 0x51e, 2,
          { 0, 0 }, { 0, 1 } },
        /* a run of none, one too long */
        { "a run of the page table", 0x514, 1, { 1 }, { 0 } },
        { "a run of the page table", 0x514, 1, { 1 }, { 2 } },
        { "a run of the page table", 0x506, 2, { 0, 0 }, { 0xfd, 0xff } },
        /* also if what follows does not end the table */
        { "a run of the page table", 0x514, 10,
          { 1, 0, 3, 0 }, { 2, 0, 3, 0, 0, 0, 0, 0, 0xff, 0xff } },
        /* a record and a run past the end, a record for a page not there */
        { "a page table past its end", 0x510, 6,
          { 1, 0, 1, 0, 1, 0 }, { 5, 0, 1, 0, 5, 0 } },
        { "a page table past its end", 0x510, 6,
          { 1, 0, 1, 0, 1, 0 }, { 4, 0, 1, 0, 3, 0 } },
        { "a record for a page that has no entry", 0x516, 2,
          { 3, 0 }, { 4, 0 } },
        /* the tables: a first shift of 32, a second of 48 */
        { "a shift", 0x020, 1, { 7 }, { 32 } },
        { "a shift", 0x028, 1, { 15 }, { 48 }, true },
    };
    g_autofree uint8_t *net = net_bytes(&net_first);
    Log log = log_new("-d unimp");
    QTestState *qts = ipu_start_args(log.args);

    for (int i = 0; i < ARRAY_SIZE(bad); i++) {
        int lines = log_lines(&log, bad[i].why) + !bad[i].said;
        int all = log_lines(&log, "sstar-ipu:") + !bad[i].said;

        put_job(qts, 0);
        g_assert_cmpmem(net + bad[i].at, bad[i].len, bad[i].is, bad[i].len);
        qtest_memwrite(qts, cpu(NET + bad[i].at), bad[i].to, bad[i].len);
        for (int n = 0; n < 3; n++) {
            run_job(qts);
            check_untouched(qts, 0);
        }
        g_assert_cmpint(log_lines(&log, bad[i].why), ==, lines);
        g_assert_cmpint(log_lines(&log, "sstar-ipu:"), ==, all);
        put_net(qts, 0);
        run_job(qts);
        check_outputs(qts, 0);
    }
    qtest_quit(qts);
    log_free(&log);
}

/*
 * Registers that name no job that can be run. One line a reason for those
 * that name no network, and one in all for the network, whose weights,
 * picture and output are not there in turn
 */
static void test_ipu_refused_regs(void)
{
    static const struct {
        uint32_t reg, value;
    } bad[] = {
        { IPU_TABLE_CTRL, 0 },
        { IPU_TABLE_SIZE, 0 },
        { IPU_TABLE_SIZE, (128 * KiB >> 4) + 1 },
        { IPU_STREAM_SIZE, 0 },
        { IPU_STREAM_SIZE, (4 * MiB >> 4) + 1 },
        /* past what the DRAM's repeats answer, and past 4 GiB */
        { IPU_STREAM, 0x04000000 },
        { IPU_TABLE, 0xffffffff },
        { IPU_BR(0), 0x04000000 },
        { IPU_BR(4), 0x04000000 },
        { IPU_BR(7), 0x04000000 },
    };
    Log log = log_new("-d unimp");
    QTestState *qts = ipu_start_args(log.args);

    for (int i = 0; i < ARRAY_SIZE(bad); i++) {
        put_job(qts, 0);
        qtest_writel(qts, bad[i].reg, bad[i].value);
        for (int n = 0; n < 3; n++) {
            run_job(qts);
            check_untouched(qts, 0);
        }
        put_regs(qts, 0);
        run_job(qts);
        check_outputs(qts, 0);
    }
    g_assert_cmpint(log_lines(&log, "sstar-ipu:"), ==, 5);
    qtest_quit(qts);
    log_free(&log);
}

/*
 * A broken network is logged also if the job that it was read for is gone by
 * then. Each round has a new one, whose second start comes a little later
 * than in the round before: at some time between the end of the reading and
 * the device's notice of it
 */
static void test_ipu_refused_dropped(void)
{
    enum { ROUNDS = 400 };
    Log log = log_new("-d unimp");
    QTestState *qts = ipu_start_args(log.args);
    g_autofree uint8_t *net = net_bytes(&net_first);

    put_job(qts, 0);
    /* its transpose is a packet of a unit that is not known */
    net[NET_TURN_CODE] = 0xff;
    for (int i = 0; i < ROUNDS; i++) {
        stl_le_p(net + NET_SPARE_WORD, i);
        qtest_memwrite(qts, cpu(NET), net, net_first.size);
        qtest_writel(qts, IPU_START, 1);
        g_usleep(i * 5);
        qtest_writel(qts, IPU_START, 1);
        qtest_clock_step(qts, DELAY_NS);
        wait_done(qts);
        g_assert_cmpint(log_lines(&log, "an operator that is not known"), ==,
                        i + 1);
    }
    check_untouched(qts, 0);
    qtest_quit(qts);
    log_free(&log);
}

/* A second start, or the drop alone, takes the place of the job before */
static void test_ipu_restart(void)
{
    QTestState *qts = ipu_start();

    put_job(qts, 0);
    /* the first job's outputs are elsewhere, and stay untouched */
    qtest_writel(qts, IPU_BR(5), OUTPUT(8) >> 4);
    qtest_memset(qts, cpu(OUTPUT(8)), FILL, net_output_size[0]);
    qtest_writel(qts, IPU_START, 1);
    qtest_clock_step(qts, DELAY_NS / 2);
    put_regs(qts, 0);
    qtest_writel(qts, IPU_START, 1);
    qtest_clock_step(qts, DELAY_NS - 1);
    g_usleep(2000);
    g_assert_cmphex(qtest_readl(qts, IPU_DONE), ==, 0);
    qtest_clock_step(qts, 1);
    wait_done(qts);
    check_outputs(qts, 0);
    g_assert_cmphex(qtest_readl(qts, cpu(OUTPUT(8))), ==, 0x01010101u * FILL);
    /* one done for the two */
    qtest_clock_step(qts, DELAY_NS * 4);
    g_usleep(2000);
    g_assert_cmphex(qtest_readl(qts, IPU_DONE), ==, 0);

    put_outputs(qts, 0);
    qtest_writel(qts, IPU_START, 1);
    qtest_writel(qts, IPU_DROP, 1);
    qtest_writel(qts, IPU_DROP, 0);
    qtest_clock_step(qts, DELAY_NS * 4);
    g_usleep(20000);
    g_assert_cmphex(qtest_readl(qts, IPU_DONE), ==, 0);
    check_untouched(qts, 0);

    /* many starts at once, the last one counts */
    for (int i = 0; i < 50; i++) {
        start(qts);
    }
    qtest_clock_step(qts, DELAY_NS);
    wait_done(qts);
    check_outputs(qts, 0);
    qtest_quit(qts);
}

/* A packed chunk that ends the stream, with more codes than bits */
static void test_ipu_codes(void)
{
    Log log = log_new("-d unimp");
    QTestState *qts = ipu_start_args(log.args);
    g_autofree uint8_t *net = net_bytes(&net_first);
    uint8_t *stream = net + NET_STREAM;
    uint32_t at = 0, last = 0, end = 0;

    /* the packed chunks have 0x80 in their first word's last byte */
    while (at < NET_STREAM_SIZE) {
        uint32_t w = ldl_le_p(stream + at);

        g_assert_cmpuint(w & 0xffffff, >, 0);
        if (w >> 24 == 0x80) {
            last = at;
            end = at + (w & 0xffffff) * 16;
        }
        at += (w & 0xffffff) * 16;
        if (end && at < NET_STREAM_SIZE && !ldl_le_p(stream + at)) {
            break;
        }
    }
    g_assert_cmpuint(end, >, 0);
    put_job(qts, 0);
    /* its count of values: all that its bits can be, of one bit each */
    stl_le_p(stream + last + 4, (end - last - 16) * 8);
    qtest_memwrite(qts, cpu(NET + NET_STREAM), stream, end);
    qtest_writel(qts, IPU_STREAM_SIZE, end >> 4);
    run_job(qts);
    check_untouched(qts, 0);
    g_assert_cmpint(log_lines(&log, "bits that are no code"), ==, 1);
    qtest_quit(qts);
    log_free(&log);
}

static void test_ipu_reset(void)
{
    QTestState *qts = ipu_start();

    put_job(qts, 0);
    start(qts);
    qtest_system_reset(qts);
    qtest_clock_step(qts, DELAY_NS * 4);
    g_usleep(20000);
    g_assert_cmphex(qtest_readl(qts, IPU_DONE), ==, 0);
    g_assert_false(ipu_irq(qts));
    check_untouched(qts, 0);

    irq_setup(qts);
    put_regs(qts, 0);
    run_job(qts);
    check_outputs(qts, 0);
    qtest_quit(qts);
}

/* A stopped machine's DRAM and registers stay, whatever the worker does */
static void test_ipu_stop(void)
{
    QTestState *qts = ipu_start();

    put_job(qts, 0);
    start(qts);
    qtest_clock_step(qts, DELAY_NS - 1);
    qtest_qmp_assert_success(qts, "{ 'execute': 'stop' }");
    g_usleep(50000);
    qtest_clock_step(qts, 1);
    g_assert_cmphex(qtest_readl(qts, IPU_DONE), ==, 0);
    check_untouched(qts, 0);
    qtest_qmp_assert_success(qts, "{ 'execute': 'cont' }");
    wait_done(qts);
    check_outputs(qts, 0);

    /*
     * Stopped with the time over and the result, most times, still to
     * come: whatever there is at the stop is there until the machine runs
     */
    for (int i = 0; i < 40; i++) {
        uint8_t other = i;
        bool done;

        put_outputs(qts, 0);
        /* that word makes it another network, to be read */
        qtest_memwrite(qts, cpu(NET + NET_SPARE_WORD), &other, 1);
        start(qts);
        qtest_clock_step(qts, DELAY_NS);
        qtest_qmp_assert_success(qts, "{ 'execute': 'stop' }");
        done = qtest_readl(qts, IPU_DONE);
        g_usleep(5000);
        g_assert_cmphex(qtest_readl(qts, IPU_DONE), ==, done);
        if (!done) {
            check_untouched(qts, 0);
        }
        qtest_qmp_assert_success(qts, "{ 'execute': 'cont' }");
        wait_done(qts);
        check_outputs(qts, 0);
    }
    qtest_quit(qts);
}

/*
 * A snapshot's load takes the machine back to a job in progress. The result
 * that there was at the load is another job's, whose picture came later
 */
static void test_ipu_loadvm(void)
{
    g_autofree char *disk = NULL, *args = NULL, *said = NULL;
    uint8_t grey[NET_PICTURE_SIZE];
    QTestState *qts;
    int fd;

    if (!have_qemu_img()) {
        g_test_skip("no qemu-img for the snapshot's image");
        return;
    }
    fd = g_file_open_tmp("sigmastar-i6c-ipu-XXXXXX", &disk, NULL);
    g_assert_cmpint(fd, >=, 0);
    close(fd);
    g_assert_true(mkimg(disk, "qcow2", 8));
    args = g_strdup_printf("-drive if=none,id=d,format=qcow2,file=%s", disk);
    qts = ipu_start_args(args);

    put_job(qts, 0);
    run_job(qts);
    put_outputs(qts, 0);
    start(qts);
    said = qtest_hmp(qts, "savevm job");
    g_assert_cmpstr(said, ==, "");
    memset(grey, 0x80, sizeof(grey));
    qtest_memwrite(qts, cpu(PICTURE), grey, sizeof(grey));
    start(qts);
    qtest_clock_step(qts, DELAY_NS / 2);
    /* the worker is through with the grey one long before */
    g_usleep(100000);
    g_free(said);
    said = qtest_hmp(qts, "loadvm job");
    g_assert_cmpstr(said, ==, "");
    check_untouched(qts, 0);
    qtest_clock_step(qts, DELAY_NS);
    wait_done(qts);
    check_outputs(qts, 0);
    qtest_quit(qts);
    g_unlink(disk);
}

/*
 * Saved with a job in progress: it starts over after the load, from the
 * registers its start took, one done for one start, whether its time had
 * passed or not
 */
static void test_ipu_migrate(void)
{
    /* The timer (the delay from 0), a job running, no done, no mask */
    uint8_t at[11] = { [8] = 1 };
    static const uint8_t none[8] = { [0 ... 7] = 0xff };
    QTestState *qts = ipu_start();
    g_autofree char *b = NULL;
    char *file;
    gsize len;

    stq_be_p(at, DELAY_NS);
    put_job(qts, 0);
    start(qts);
    for (int i = 0; i < NET_OUTPUTS; i++) {
        qtest_writel(qts, IPU_BR(5 + i), OUTPUT(8) >> 4);
    }
    file = i6c_save(qts);
    g_assert_true(g_file_get_contents(file, &b, &len, NULL));
    for (int timer = 1; timer >= 0; timer--) {
        g_assert_true(g_file_set_contents(file, b, len, NULL));
        if (!timer) {
            i6c_patch(file, at, sizeof(at), 0, none, sizeof(none));
        }
        qts = i6c_load(file, "-machine ssc378de", 0);
        qtest_irq_intercept_in(qts, "/machine/gic");
        /* raise the line anew: it can have been before the intercept */
        qtest_writel(qts, IPU_MASK, 1);
        qtest_writel(qts, IPU_MASK, 0);
        if (timer) {
            g_usleep(20000);
            g_assert_cmphex(qtest_readl(qts, IPU_DONE), ==, 0);
            check_untouched(qts, 0);
            qtest_clock_step(qts, DELAY_NS);
        }
        wait_done(qts);
        check_outputs(qts, 0);
        g_assert_cmphex(qtest_readl(qts, IPU_BR(5)), ==, OUTPUT(8) >> 4);
        qtest_clock_step(qts, DELAY_NS * 4);
        g_assert_cmphex(qtest_readl(qts, IPU_DONE), ==, 0);
        qtest_quit(qts);
    }
    g_free(file);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    qtest_add_func("/sigmastar-i6c/ipu/aperture", test_ipu_aperture);
    qtest_add_func("/sigmastar-i6c/ipu/job", test_ipu_job);
    qtest_add_func("/sigmastar-i6c/ipu/mask", test_ipu_mask);
    qtest_add_func("/sigmastar-i6c/ipu/net", test_ipu_net);
    qtest_add_func("/sigmastar-i6c/ipu/net_tiles", test_ipu_net_tiles);
    qtest_add_func("/sigmastar-i6c/ipu/taken", test_ipu_taken);
    qtest_add_func("/sigmastar-i6c/ipu/mmu", test_ipu_mmu);
    qtest_add_func("/sigmastar-i6c/ipu/refused", test_ipu_refused);
    qtest_add_func("/sigmastar-i6c/ipu/refused_regs", test_ipu_refused_regs);
    qtest_add_func("/sigmastar-i6c/ipu/refused_dropped",
                   test_ipu_refused_dropped);
    qtest_add_func("/sigmastar-i6c/ipu/restart", test_ipu_restart);
    qtest_add_func("/sigmastar-i6c/ipu/codes", test_ipu_codes);
    qtest_add_func("/sigmastar-i6c/ipu/reset", test_ipu_reset);
    qtest_add_func("/sigmastar-i6c/ipu/stop", test_ipu_stop);
    qtest_add_func("/sigmastar-i6c/ipu/loadvm", test_ipu_loadvm);
    qtest_add_func("/sigmastar-i6c/ipu/migrate", test_ipu_migrate);
    return g_test_run();
}
