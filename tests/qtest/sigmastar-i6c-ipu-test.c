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
 * More networks, good and bad, are put together by sigmastar-i6c-ipu-asm.h,
 * which works out their values from the operators' definitions.
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/units.h"
#include <glib/gstdio.h>
#include "libqtest.h"
#include "sigmastar-i6c-ipu-asm.h"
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

/* How many different lines it has */
static unsigned log_reasons(const Log *log)
{
    g_autofree char *text = NULL;
    g_auto(GStrv) line = NULL;
    g_autoptr(GHashTable) seen = g_hash_table_new(g_str_hash, g_str_equal);

    g_assert_true(g_file_get_contents(log->path, &text, NULL, NULL));
    line = g_strsplit(text, "\n", -1);
    for (char **l = line; *l; l++) {
        g_hash_table_add(seen, *l);
    }
    return g_hash_table_size(seen);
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

/* Networks of the assembler */

#define MADE_SECTION0   0x01400000
#define MADE_STREAM     0x01600000
#define MADE_TABLE      0x01780000
#define MADE_PICTURE    0x01790000
#define MADE_OUTPUT(n)  (0x017a0000 + (n) * 0x20000)

#define MADE_W          16
#define MADE_H          12
#define MADE_PITCH      24
#define MADE_PIC_SIZE   (MADE_PITCH * MADE_H * 3 / 2)

static void made_picture(uint8_t *p, unsigned seed)
{
    for (unsigned i = 0; i < MADE_PIC_SIZE; i++) {
        p[i] = (i * 37 + i / 7 * seed * 91) ^ seed;
    }
}

/*
 * A layer that writes where @port or, with that NULL, @t says, so that what
 * follows can read it: with the bytes of the first layer's output in
 * net_with(), again and again. That is read whole, so output 2 takes it
 */
static const Tens made_a = { .w = 8, .h = 6, .c = 8, .e = 1, .gap = 3 };

static void put_written(Net *net, const Port *port, const Tens *t)
{
    Port rd = tens_port(&made_a, 0, 8);
    Port wr = { .base = 7, .len = 8 * 6 * 8 };

    put_layer(net);
    put_port(net, PORT_READ(0), &rd);
    put_port(net, PORT_WRITE(1), &wr);
    for (int c0 = 0; c0 < (port ? 1 : t->c); c0 += 16) {
        wr = port ? *port : tens_values(t, c0, MIN(16, t->c - c0));
        wr.m = 1;
        wr.elen = 8 * 6 * 8;
        wr.egap[0] = -wr.elen;
        put_port(net, PORT_WRITE(1), &wr);
    }
}

/* @t in a place of its own, and written */
static Tens written(Net *net, Tens t)
{
    tens_place(net, &t);
    tens_free(&t);
    put_written(net, NULL, &t);
    return t;
}

/* The stream of a job of @net alone */
static void put_stream(QTestState *qts, const Net *net)
{
    g_autofree uint8_t *stream = NULL;
    uint32_t len;

    stream = net_stream(net, &len);
    g_assert_cmpuint(len, <=, MADE_TABLE - MADE_STREAM);
    qtest_memwrite(qts, cpu(MADE_STREAM), stream, len);
    qtest_writel(qts, IPU_STREAM_SIZE, len >> 4);
}

/* The bytes and registers of a job of @net, whose picture is @pic */
static void put_made(QTestState *qts, const Net *net, const uint8_t *pic)
{
    uint8_t table[TABLE_SIZE];

    net_page_table(net, table);
    qtest_memwrite(qts, cpu(MADE_SECTION0), net->sec, SEC_SIZE);
    qtest_memwrite(qts, cpu(MADE_TABLE), table, sizeof(table));
    qtest_memwrite(qts, cpu(MADE_PICTURE), pic, MADE_PIC_SIZE);
    qtest_writel(qts, IPU_TABLE, MADE_TABLE >> 4);
    qtest_writel(qts, IPU_TABLE_SIZE, sizeof(table) >> 4);
    qtest_writel(qts, IPU_TABLE_CTRL, 1);
    qtest_writel(qts, IPU_BR(0), MADE_SECTION0 >> 4);
    qtest_writel(qts, IPU_BR(4), MADE_PICTURE >> 4);
    for (int i = 0; i < 3; i++) {
        qtest_writel(qts, IPU_BR(5 + i), MADE_OUTPUT(i) >> 4);
    }
    qtest_writel(qts, IPU_STREAM, MADE_STREAM >> 4);
    put_stream(qts, net);
}

static void fill_made(QTestState *qts)
{
    for (int i = 0; i < 3; i++) {
        qtest_memset(qts, cpu(MADE_OUTPUT(i)), FILL, 0x1000);
    }
}

/* The outputs are @net's, and nothing is written after them */
static void check_made(QTestState *qts, const Net *net)
{
    for (int i = 0; i < 3; i++) {
        uint32_t len = net->out[i]->len;
        g_autofree uint8_t *p = g_malloc(len + 1);

        qtest_memread(qts, cpu(MADE_OUTPUT(i)), p, len + 1);
        g_assert_cmpmem(p, len, net->out[i]->data, len);
        if (len < 0x1000) {
            g_assert_cmphex(p[len], ==, FILL);
        }
    }
}

static void check_made_untouched(QTestState *qts)
{
    uint8_t p[0x1000];

    for (int i = 0; i < 3; i++) {
        qtest_memread(qts, cpu(MADE_OUTPUT(i)), p, sizeof(p));
        g_assert_true(all_fill(p, sizeof(p)));
    }
}

static const Tens made_input = { .w = MADE_W, .h = MADE_H, .c = 3 };

/* The first layer: @out of @c channels from the picture */
static void made_first(Net *net, const uint8_t *pic, Tens *out)
{
    Conv first = {
        .kernel = KERNEL_3X3, .stride = 2, .pad = 15, .hi = 255,
        .picture = pic, .pitch = MADE_PITCH,
    };

    net_conv(net, &first, &made_input, out);
}

/*
 * What the first network has not: a 3x3 of 8 inputs at a time and 4 left
 * over, a 1x1 of 32 at a time and 12 left over, in tiles, and a hole in the
 * page table
 */
static void test_ipu_made(void)
{
    QTestState *qts = ipu_start();
    uint8_t pic[MADE_PIC_SIZE];
    Tens a = { .c = 44, .e = 1, .plane = true, .row_gap = 4 };
    Tens b = { .c = 44, .e = 1, .gap = 3 };
    Tens c = { .c = 12, .e = 1, .gap = 2, .row_gap = 4 };
    Conv three = { .kernel = KERNEL_3X3, .stride = 1, .pad = 15, .hi = 255,
                   .rows = 3, .cols = 3 };
    Conv one = { .kernel = KERNEL_1X1_32, .stride = 1, .hi = 255,
                 .rows = 4 };
    Net *net = net_new(1);

    made_picture(pic, 1);
    made_first(net, pic, &a);
    net_conv(net, &three, &a, &b);
    net_conv(net, &one, &b, &c);
    net_copy_out(net, &a, 0, false, false);
    net_copy_out(net, &c, 1, false, true);
    net_copy_out(net, &b, 2, false, false);
    fill_made(qts);
    put_made(qts, net, pic);
    for (int i = 0; i < 3; i++) {
        run_job(qts);
        check_made(qts, net);
        fill_made(qts);
    }
    tens_free(&a);
    tens_free(&b);
    tens_free(&c);
    net_free(net);
    qtest_quit(qts);
}

/*
 * A record of the page table is taken at its command, whoever uses its page
 * before and after. First it comes late: another tensor is written to the
 * page, and read, while the page still has its old entry, and the tensor at
 * the new one is read. Then it comes early: nobody else uses the page, and
 * its next reader finds what lies at the new entry
 */
static void test_ipu_pages(void)
{
    QTestState *qts = ipu_start();
    uint8_t pic[MADE_PIC_SIZE];
    Conv one = { .kernel = KERNEL_1X1, .stride = 1, .hi = 255, .rows = 3 };

    made_picture(pic, 1);
    for (int early = 0; early < 2; early++) {
        Tens a = { .c = 16, .e = 1, .plane = true, .row_gap = 4 };
        Tens kept = { .c = 8, .e = 1, .gap = 3 }, b = kept, c = kept, d = kept;
        Net *net = net_new(1);
        unsigned pk = 100, pb = 101;
        const uint16_t to_kept[][2] = { { pb, pk } };

        made_first(net, pic, &a);
        net->var_len = pk * 8192;
        net_conv(net, &one, &a, &kept);
        net->var_len = pb * 8192;
        net_conv(net, &one, &a, &b);
        if (early) {
            put_record(net, 1, to_kept);
            tens_free(&b);
            b.v = kept.v;
            net_copy_out(net, &b, 0, false, false);
            b.v = NULL;
        } else {
            net->var_len = pb * 8192;
            net_conv(net, &one, &a, &c);
            net_copy_out(net, &kept, 0, false, false);
            net_copy_out(net, &c, 1, false, false);
            put_record(net, 1, to_kept);
        }
        net->var_len = pb * 8192;
        net_conv(net, &one, &a, &d);
        net_copy_out(net, &d, 2, false, false);
        fill_made(qts);
        put_made(qts, net, pic);
        run_job(qts);
        check_made(qts, net);
        tens_free(&a);
        tens_free(&kept);
        tens_free(&b);
        tens_free(&c);
        tens_free(&d);
        net_free(net);
    }
    qtest_quit(qts);
}

/*
 * A tensor through the scratch memory, and out of it in two loops: the even
 * pixels, and then the odd ones
 */
static void test_ipu_scratch(void)
{
    QTestState *qts = ipu_start();
    uint8_t pic[MADE_PIC_SIZE];
    Tens a = { .c = 16, .e = 1, .plane = true, .row_gap = 4 };
    Net *net = net_new(1);
    Port rd, wr = { .base = 5 };
    uint32_t pixels;

    made_picture(pic, 1);
    made_first(net, pic, &a);
    pixels = a.w * a.h;
    g_assert_cmpuint(pixels % 2, ==, 0);
    rd = tens_port(&a, 0, 16);
    wr.len = pixels * 16;
    put_layer(net);
    put_port(net, PORT_READ(0), &rd);
    put_port(net, PORT_WRITE(1), &(Port) { .addr = SCRATCH, .len = wr.len });
    port_engine(&wr, 0, 16, 2, (const uint32_t[]) { pixels / 2 },
                (const int32_t[]) { 32, 16 });
    put_port(net, PORT_SCRATCH, &wr);
    for (uint32_t i = 0; i < pixels; i++) {
        uint32_t from = i * 2 % pixels + i * 2 / pixels;

        for (int c = 0; c < 16; c++) {
            uint8_t v = a.v[from * 16 + c];

            g_byte_array_append(net->out[0], &v, 1);
        }
    }
    fill_made(qts);
    put_made(qts, net, pic);
    run_job(qts);
    check_made(qts, net);
    tens_free(&a);
    net_free(net);
    qtest_quit(qts);
}

/* A pool in tiles of 48 channels and of what is left, 16 */
static void test_ipu_pool(void)
{
    QTestState *qts = ipu_start();
    uint8_t pic[MADE_PIC_SIZE];
    Tens a = { .c = 64, .e = 1, .plane = true, .row_gap = 4 };
    Tens b = { .c = 64, .e = 1, .plane = true, .row_gap = 18 };
    Net *net = net_new(1);

    net->newer = true;
    made_picture(pic, 1);
    made_first(net, pic, &a);
    net_pool(net, &a, 3, 3, 0x01010101, &b);
    net_copy_out(net, &b, 0, false, false);
    net_copy_out(net, &a, 1, false, false);
    fill_made(qts);
    put_made(qts, net, pic);
    run_job(qts);
    check_made(qts, net);
    tens_free(&a);
    tens_free(&b);
    net_free(net);
    qtest_quit(qts);
}

/*
 * Records in the middle of a layer. The last pixel of b lies on two pages.
 * The first slice of b's reader has the pixel's first half, on the first page,
 * and reads on, past b, on the second, which is elsewhere then; for the next
 * slice, the pixel's other half, it is back. Once b is read its first page
 * goes elsewhere too, until the layer is done
 */
static void test_ipu_past(void)
{
    QTestState *qts = ipu_start();
    uint8_t pic[MADE_PIC_SIZE];
    Tens a = { .c = 16, .e = 1, .plane = true, .row_gap = 4 };
    Tens b = { .c = 8, .e = 1, .gap = 3 };
    Tens c = { .c = 8, .e = 1, .gap = 3 };
    Conv one = { .kernel = KERNEL_1X1, .stride = 1, .hi = 255 };
    Net *net = net_new(1);
    const uint16_t moved[][2] = { { 11, 201 }, { 11, 11 }, { 10, 200 } };

    made_picture(pic, 1);
    made_first(net, pic, &a);
    /* 5 rows of 8 pixels of 11 bytes, 7 pixels and 4 channels */
    net->var_len = 11 * 8192 - 521;
    net_conv(net, &one, &a, &b);
    net->var_len = 12 * 8192;
    one.slice = 4;
    one.spare = 1;
    one.moved = moved;
    net_conv(net, &one, &b, &c);
    put_record(net, 1, (const uint16_t[][2]) { { 10, 10 } });
    net_copy_out(net, &c, 1, false, false);
    net_copy_out(net, &b, 2, false, false);
    fill_made(qts);
    put_made(qts, net, pic);
    run_job(qts);
    check_made(qts, net);
    tens_free(&a);
    tens_free(&b);
    tens_free(&c);
    net_free(net);
    qtest_quit(qts);
}

/*
 * Reads of a tensor in planes that run on into the next plane, in ports
 * that divide by the planes and in ports that do not; and planes that,
 * taken 16 channels at a time, are also pixels that lie on each other: of a
 * tensor that a layer wrote, and of one that a copy did
 */
static void test_ipu_planes(void)
{
    QTestState *qts = ipu_start();
    uint8_t pic[MADE_PIC_SIZE];

    made_picture(pic, 1);
    for (int ports = 0; ports <= 3; ports++) {
        Tens a = { .c = 48, .e = 1, .plane = true, .row_gap = 4 };
        Tens b = { .c = 32, .e = 1, .plane = true };
        Tens c = { .c = 8, .e = 1, .gap = 3 };
        Tens same = { .c = 32, .e = 1, .plane = true };
        Tens d = { .c = 8, .e = 1, .gap = 3 };
        Conv three = { .kernel = KERNEL_3X3, .stride = 1, .pad = 15,
                       .hi = 255, .rows = 3, .spare = ports > 0,
                       .ports = ports };
        Conv one = { .kernel = KERNEL_1X1, .stride = 1, .hi = 255,
                     .slice = 16 };
        Net *net = net_new(1 + ports);

        made_first(net, pic, &a);
        net_conv(net, &three, &a, &b);
        net_conv(net, &one, &b, &c);
        net_copy(net, &b, &same);
        net_conv(net, &one, &same, &d);
        net_copy_out(net, &c, 0, false, false);
        net_copy_out(net, &b, 1, false, false);
        net_copy_out(net, ports ? &a : &d, 2, false, false);
        fill_made(qts);
        put_made(qts, net, pic);
        run_job(qts);
        check_made(qts, net);
        tens_free(&a);
        tens_free(&b);
        tens_free(&c);
        tens_free(&same);
        tens_free(&d);
        net_free(net);
    }
    qtest_quit(qts);
}

/* An ADD in tiles of 16 channels and of the 8 left, 8 at a time */
static void test_ipu_add(void)
{
    QTestState *qts = ipu_start();
    uint8_t pic[MADE_PIC_SIZE];

    made_picture(pic, 1);
    for (int newer = 0; newer < 2; newer++) {
        Tens a = { .c = 16, .e = 1, .plane = true, .row_gap = 4 };
        Tens b = { .c = 24, .e = 1, .row_gap = 4 };
        Tens c = { .c = 24, .e = 1, .plane = true, .row_gap = 18 };
        Conv one = { .kernel = KERNEL_1X1, .stride = 1, .hi = 255 };
        Conv sum = {
            .kernel = KERNEL_1X1, .stride = 1, .hi = newer ? 32767 : 255,
            .rows = 4, .add = &b,
        };
        Net *net = net_new(1);

        net->newer = newer;
        if (newer) {
            sum.scale = (Add) ADD_THREE(20000, 9000, 15);
        } else {
            sum.scale = (Add) ADD_SUM(20000, 9000);
        }
        made_first(net, pic, &a);
        net_conv(net, &one, &a, &b);
        net_conv(net, &sum, &a, &c);
        net_copy_out(net, &c, 0, false, false);
        net_copy_out(net, &b, 1, false, false);
        net_copy_out(net, &a, 2, false, false);
        fill_made(qts);
        put_made(qts, net, pic);
        run_job(qts);
        check_made(qts, net);
        tens_free(&a);
        tens_free(&b);
        tens_free(&c);
        net_free(net);
    }
    qtest_quit(qts);
}

/* Networks of chance, of every operator, layout and width */
static void test_ipu_random(void)
{
    QTestState *qts = ipu_start();

    /*
     * No seed here gives a tensor that is refused as it can be read in two
     * ways. In 366 the writer tells which it is
     */
    for (int seed = 1; seed <= 25; seed++) {
        int s = seed <= 24 ? seed : 366;
        uint8_t pic[MADE_PIC_SIZE];
        Net *net;

        made_picture(pic, s);
        net = net_random_new(s, pic, MADE_W, MADE_H, MADE_PITCH);
        fill_made(qts);
        put_made(qts, net, pic);
        run_job(qts);
        check_made(qts, net);
        net_free(net);
    }
    qtest_quit(qts);
}

/*
 * Bad networks: each is a good one but for what @make puts into it, and
 * most have a good twin that is as near to the limit as can be
 */

/* A copy that reads @read, and passes on the 32 bytes that @was names */
static void copy_port(Net *net, Port read, Port was)
{
    Port write = { .base = 5, .len = 32 };

    put_written(net, &was, NULL);
    put_layer(net);
    put_port(net, PORT_READ(0), &read);
    put_port(net, PORT_WRITE(1), &write);
}

static void copy_at(Net *net, uint32_t addr, bool bad)
{
    copy_port(net, (Port) { .base = 2, .addr = addr + bad, .len = 32 },
              (Port) { .base = 2, .addr = addr, .len = 32 });
}

static void make_above(Net *net, bool bad)
{
    copy_at(net, SEC_ADDR + SEC_SIZE - 32, bad);
}

/* The page between those of the variable buffer and section 0 */
static void make_page_hole(Net *net, bool bad)
{
    copy_at(net, SEC_ADDR - 8192 - 32, bad);
}

/* Behind base 1, which is the variable buffer in the models known */
static void make_base(Net *net, bool bad)
{
    copy_port(net, (Port) { .base = bad ? 1 : 2, .len = 32 },
              (Port) { .base = 2, .len = 32 });
}

static void make_below(Net *net, bool bad)
{
    copy_port(net, (Port) { .base = 2, .addr = 16, .len = 16, .n = 1,
                            .cnt = { 2 }, .gap = { bad ? -33 : -32 } },
              (Port) { .base = 2, .len = 32 });
}

static void make_move(Net *net, bool bad)
{
    /* 2 MiB, all from the first 128 bytes and to the engine's */
    copy_port(net, (Port) { .base = 2, .len = 128, .n = 2,
                            .cnt = { 128, bad ? 129 : 128 },
                            .gap = { -128, -128 },
                            .m = 1, .elen = 128, .egap = { -128 } },
              (Port) { .base = 2, .len = 32 });
}

#define HAND_BLOCKS     12      /* of the engine's memory, on either side */

/* A 1x1 layer of @in -> @out in tiles put one by one */
typedef struct Hand {
    const Tens *in;
    Tens *out;
    bool no_read;               /* the next job's */
    bool add;                   /* an ADD comes after it, and then its write */
} Hand;

static uint32_t hand_weights(Net *net)
{
    uint8_t w[128] = { 1, 2, 3 };

    return put_weights(net, w, sizeof(w));
}

/* The layer, whose lists of the engine's blocks have @to_in and @to_out */
static void hand_open(Net *net, Hand *l, const Tens *in, Tens *out, int oc,
                      unsigned to_in, unsigned to_out)
{
    int16_t bias[17] = { };
    uint16_t mult[17] = { };
    uint8_t shift[17] = { };

    *l = (Hand) { in, out };
    out->w = in->w;
    out->h = in->h;
    out->c = oc;
    out->e = 1;
    out->gap = 3;
    tens_place(net, out);
    put_layer(net);
    put_lists(net, to_in, to_out);
    put_table(net, oc, bias, mult, shift, shift, 0, 0);
}

static void hand_new(Net *net, Hand *l, const Tens *in, Tens *out, int oc)
{
    hand_open(net, l, in, out, oc, HAND_BLOCKS, HAND_BLOCKS);
}

/* A slice of @ci inputs from @c on for outputs @o0 on, and its read */
static void hand_job(Net *net, const Hand *l, int y, int h, int c, int ci,
                     int o0, int co, uint32_t place, bool last)
{
    Job j = {
        .kernel = KERNEL_1X1, .ci = ci, .co = co, .o0 = o0, .place = place,
        .w = l->in->w, .h = h, .hi = 255, .last = last, .more = c > 0,
        .wide = l->add,
    };

    if (!l->no_read) {
        put_planes(net, PORT_INPUT, l->in,
                   &(Box) { 0, j.w, y, h, c, ci }, 0, 0, 0);
    }
    put_engine(net, &j);
    if (last && !l->add) {
        put_planes(net, PORT_RESULT, l->out,
                   &(Box) { 0, j.w, y, h, o0, co }, 0, 0, 0);
    }
}

/* Inputs of the hand-made layers */
static const Tens hand_shape = { .w = 8, .h = 6, .c = 16, .e = 1, .gap = 5 };

/* The second tile's weights are the first's, or come from elsewhere */
static void make_twice(Net *net, bool bad)
{
    Tens in = written(net, hand_shape), out = { };
    Hand l;
    uint32_t place;

    hand_new(net, &l, &in, &out, 8);
    place = hand_weights(net);
    hand_job(net, &l, 0, 3, 0, 16, 0, 8, place, true);
    if (bad) {
        hand_job(net, &l, 3, 3, 0, 8, 0, 8, hand_weights(net), false);
        hand_job(net, &l, 3, 3, 8, 8, 0, 8, hand_weights(net), true);
    } else {
        hand_job(net, &l, 3, 3, 0, 16, 0, 8, place, true);
    }
    tens_free(&out);
}

/* Outputs 8 to 15 are of all inputs, or of half of them */
static void make_missing(Net *net, bool bad)
{
    Tens in = written(net, hand_shape), out = { };
    Hand l;

    hand_new(net, &l, &in, &out, 16);
    hand_job(net, &l, 0, 6, 0, 16, 0, 8, hand_weights(net), true);
    hand_job(net, &l, 0, 6, 0, bad ? 8 : 16, 8, 8, hand_weights(net), true);
    tens_free(&out);
}

/* Three tiles of outputs 0 to 7, and the @n at @tile of outputs 8 to 15 */
static void hand_tiles(Net *net, const int (*tile)[2], int n)
{
    static const int all[][2] = { { 0, 2 }, { 2, 2 }, { 4, 2 } };
    Tens in = written(net, hand_shape), out = { };
    Hand l;
    uint32_t place[2];

    hand_new(net, &l, &in, &out, 16);
    place[0] = hand_weights(net);
    place[1] = hand_weights(net);
    for (int i = 0; i < 3; i++) {
        hand_job(net, &l, all[i][0], all[i][1], 0, 16, 0, 8, place[0], true);
    }
    for (int i = 0; i < n; i++) {
        hand_job(net, &l, tile[i][0], tile[i][1], 0, 16, 8, 8, place[1],
                 true);
    }
    tens_free(&out);
}

static void make_hole(Net *net, bool bad)
{
    static const int tile[][2] = { { 4, 2 }, { 0, 2 }, { 2, 2 } };

    hand_tiles(net, tile, bad ? 2 : 3);
}

/* As many values as the tensor has, but not each once */
static void make_overlap(Net *net, bool bad)
{
    static const int tile[][2] = { { 0, 2 }, { 1, 2 }, { 4, 2 } };
    static const int good[][2] = { { 0, 2 }, { 2, 2 }, { 4, 2 } };

    hand_tiles(net, bad ? tile : good, 3);
}

/* Three tiles, the middle one's input not read, and what it is not said */
static void make_lost_input(Net *net, bool bad)
{
    Tens in = written(net, hand_shape), out = { };
    Hand l;
    uint32_t place;

    hand_new(net, &l, &in, &out, 8);
    place = hand_weights(net);
    for (int i = 0; i < 3; i++) {
        l.no_read = bad && i == 1;
        hand_job(net, &l, i * 2, 2, 0, 16, 0, 8, place, true);
    }
    tens_free(&out);
}

/* A resize in three tiles, or the first one twice and no middle one */
static void make_lost_resize(Net *net, bool bad)
{
    Tens in = written(net, hand_shape);
    Tens out = { .w = 16, .h = 12, .c = 16, .e = 1 };

    tens_place(net, &out);
    put_layer(net);
    put_resize(net, &in, &out, 0, 6);
    put_resize(net, &in, &out, bad ? 0 : 6, 6);
    put_resize(net, &in, &out, 12, 4);
    tens_free(&out);
}

/* Whether a packet that starts with @w is one of @h, however long it is */
static bool is_packet(uint32_t w, uint32_t h)
{
    uint32_t vary = 15 << 23;

    if (h >> 30 == 3) {
        vary |= extract32(h, 7, 1) ? 1 << 12 : 1 << 22;     /* a half */
    } else if (h == UNIT_SUM) {
        vary |= 1 << 17;
    }
    return w == h || !((w ^ h) & ~vary);
}

/* The last packet that starts with @h, and where the one after it starts */
static uint32_t *last_packet(Net *net, uint32_t h, unsigned *next)
{
    uint32_t *found = NULL;

    for (unsigned at = 0; at < net->w->len;) {
        uint32_t *w = &g_array_index(net->w, uint32_t, at);

        at += 1 + extract32(w[0], 4, 24);
        if (is_packet(w[1], h)) {
            found = w;
            *next = at;
        }
    }
    g_assert_nonnull(found);
    return found;
}

/* The picture in three tiles, or the first one's twice and no middle one */
static void picture_up(Net *net, int up)
{
    Conv v = { .kernel = KERNEL_3X3, .stride = 1, .hi = 255, .rows = 4,
               .blind = true, .picture = net->sec, .pitch = MADE_PITCH };
    Tens in = { .w = MADE_W, .h = MADE_H, .c = 3 }, out = { .c = 8, .e = 1 };
    uint32_t len = net->w->len;

    net_conv(net, &v, &in, &out);
    if (up) {
        unsigned next;
        uint32_t end = net->w->len, *w;

        /* the last read but one: its rows are 4 to 9 */
        last_packet(net, PORT_PICTURE, &next);
        g_array_set_size(net->w, next - 13);
        w = last_packet(net, PORT_PICTURE, &next);
        g_assert_cmpuint(next, >, len);
        w[3] -= up * MADE_PITCH;
        w[5] += up / 2 * MADE_PITCH;
        g_array_set_size(net->w, end);
    }
    tens_free(&out);
}

static void make_lost_picture(Net *net, bool bad)
{
    picture_up(net, bad * 4);
}

/* The rows that it then lacks, its neighbours have; its job wants its own */
static void make_picture_row(Net *net, bool bad)
{
    picture_up(net, bad * 2);
}

static void make_conv(Net *net, const Conv *v, Tens in, Tens out)
{
    in = written(net, in);
    net_conv(net, v, &in, &out);
    tens_free(&out);
}

static const Tens some_out = { .c = 8, .e = 1, .gap = 2 };

/* As ever, but for a load that is 32 bytes short */
static void make_short(Net *net, bool bad)
{
    make_conv(net, &(Conv) { .kernel = KERNEL_3X3, .stride = 1, .hi = 255,
                             .blind = true, .short_load = bad ? 32 : 0 },
              hand_shape, some_out);
}

static void make_table(Net *net, bool bad)
{
    make_conv(net, &(Conv) { .kernel = KERNEL_3X3, .stride = 1, .hi = 255,
                             .blind = true, .short_table = bad ? 2 : 0 },
              hand_shape, some_out);
}

static void make_table_gap(Net *net, bool bad)
{
    make_conv(net, &(Conv) { .kernel = KERNEL_3X3, .stride = 1, .hi = 255,
                             .blind = true, .table_gap = bad ? 2 : 0 },
              hand_shape, some_out);
}

/* Lists of all blocks that the engine has, or of one more */
static void blocks_all(Net *net, unsigned to_in, unsigned to_out)
{
    Tens in = written(net, hand_shape), out = { };
    Hand l;

    hand_open(net, &l, &in, &out, 8, to_in, to_out);
    hand_job(net, &l, 0, 6, 0, 16, 0, 8, hand_weights(net), true);
    tens_free(&out);
}

static void make_blocks_in(Net *net, bool bad)
{
    blocks_all(net, ENGINE_SIZE / 0x2000 + bad, HAND_BLOCKS);
}

static void make_blocks_out(Net *net, bool bad)
{
    blocks_all(net, HAND_BLOCKS, ENGINE_SIZE / 0x2000 + bad);
}

static void make_blocks_none(Net *net, bool bad)
{
    unsigned next;

    blocks_all(net, HAND_BLOCKS, HAND_BLOCKS);
    if (bad) {
        last_packet(net, OUT_LIST(HAND_BLOCKS), &next)[2] = 0;
    }
}

/* A kernel of three rows has its inputs in three banks */
static void blocks_rows(Net *net, int more)
{
    net->more[0] = more;
    make_conv(net, &(Conv) { .kernel = KERNEL_3X3, .stride = 1, .hi = 255,
                             .blind = true }, hand_shape, some_out);
}

static void make_blocks_rows_1(Net *net, bool bad)
{
    blocks_rows(net, bad ? 1 : 0);
}

static void make_blocks_rows_2(Net *net, bool bad)
{
    blocks_rows(net, bad ? 2 : 0);
}

/* One of 32 inputs at a time in two, but for the last with 16 or less */
static void make_blocks_planes(Net *net, bool bad)
{
    Tens in = hand_shape;

    in.c = bad ? 32 : 16;
    net->more[0] = 1;
    make_conv(net, &(Conv) { .kernel = KERNEL_1X1_32, .stride = 1, .hi = 255,
                             .blind = true }, in, some_out);
}

/* Results of 2 bytes a value are in two, but for 8 channels or less */
static void make_blocks_halves(Net *net, bool bad)
{
    net->more[1] = 1;
    make_conv(net, &(Conv) { .kernel = KERNEL_1X1, .stride = 1, .lo = -32767,
                             .hi = 32767, .blind = true },
              hand_shape, (Tens) { .c = bad ? 16 : 8, .e = 2 });
}

/* The sums of an ADD on @c channels, with @more blocks than its four */
static void blocks_sums(Net *net, int c, int more)
{
    static const Add a = ADD_SUM(9000, 7000);
    Tens b = written(net, (Tens) {
        .w = 8, .h = 6, .c = c, .e = 1, .gap = 3,
    });
    Conv v = { .kernel = KERNEL_1X1, .stride = 1, .hi = 255, .blind = true,
               .add = &b, .scale = a };

    net->more[1] = more;
    make_conv(net, &v, hand_shape, (Tens) { .c = c, .e = 1 });
}

/* They go past two blocks */
static void make_blocks_sums(Net *net, bool bad)
{
    blocks_sums(net, 16, bad ? -2 : 0);
}

/* They fit, but the second half of the blocks is not where they are read */
static void make_blocks_sums_less(Net *net, bool bad)
{
    blocks_sums(net, 16, bad ? -1 : 0);
}

static void make_blocks_sums_more(Net *net, bool bad)
{
    blocks_sums(net, 16, bad ? 2 : 0);
}

/* On 8 channels, in the second block, but there is only one */
static void make_blocks_sums_8(Net *net, bool bad)
{
    blocks_sums(net, 8, bad ? -3 : 0);
}

/* A write of 4 bytes to @addr in the bank of @list, which is written before */
static void blocks_again(Net *net, uint32_t list, uint32_t addr)
{
    const uint32_t w[] = { 0xf0000021, 0x10030000 | addr, 0x01010101 };
    unsigned next;

    blocks_all(net, HAND_BLOCKS, HAND_BLOCKS);
    last_packet(net, list, &next);
    g_array_insert_vals(net->w, next, w, ARRAY_SIZE(w));
}

/* It ends before the list, or in it */
static void make_blocks_below(Net *net, bool bad)
{
    blocks_again(net, OUT_LIST(HAND_BLOCKS), bad ? 0xf7e : 0xf7c);
}

/* It begins behind the longest list, or in it */
static void make_blocks_inside(Net *net, bool bad)
{
    blocks_again(net, IN_LIST(HAND_BLOCKS), bad ? 0xd82 : 0xdb8);
}

/*
 * A picture of 120 rows in three banks, 40 lines of 256 bytes in each: they
 * have the room for them, or 8 KiB
 */
static void make_picture_bank(Net *net, bool bad)
{
    static const uint8_t weights[288];
    const int16_t bias[8] = { };
    const uint16_t mult[8] = { };
    const uint8_t shift[8] = { };
    uint32_t bank = bad ? 0x2000 : 0x4000;
    Tens in = { .w = 64, .h = 120, .c = 3 }, out;
    Job j = {
        .kernel = KERNEL_3X3, .picture = true, .ci = 3, .co = 8, .w = in.w,
        .h = in.h, .hi = 255, .last = true, .bank = bank,
    };

    out = (Tens) { .w = in.w - 2, .h = in.h - 2, .c = 8, .e = 1, .gap = 3 };
    tens_place(net, &out);
    put_layer(net);
    put_lists(net, bank / 0x2000 * 3, 16);
    put_colour(net);
    put_table(net, 8, bias, mult, shift, shift, 0, 0);
    j.place = put_weights(net, weights, sizeof(weights));
    put_picture(net, &(Picture) {
        .pitch = in.w, .height = in.h, .w = in.w, .h = in.h, .bank = bank,
        .loops = 1,
    });
    put_engine(net, &j);
    put_planes(net, PORT_RESULT, &out,
               &(Box) { 0, out.w, 0, out.h, 0, 8 }, 0, 0, 0);
    tens_free(&out);
}

/*
 * The picture in three tiles, one below the other or side by side. The second
 * is read from an even row and column on, or from an odd one that is left out
 */
static void picture_odd(Net *net, bool down, bool bad)
{
    static const uint8_t weights[288];
    static const uint8_t size[2][2][3] = {
        { { 4, 6, 4 }, { 4, 5, 5 } }, { { 4, 4, 2 }, { 4, 5, 1 } },
    };
    const int16_t bias[8] = { };
    const uint16_t mult[8] = { };
    const uint8_t shift[8] = { };
    Tens out = {
        .w = MADE_W - 2, .h = MADE_H - 2, .c = 8, .e = 1, .gap = 3,
    };
    uint32_t place;

    tens_place(net, &out);
    put_layer(net);
    put_lists(net, 0x8000 / 0x2000 * 3, 16);
    put_colour(net);
    put_table(net, 8, bias, mult, shift, shift, 0, 0);
    place = put_weights(net, weights, sizeof(weights));
    for (int i = 0, at = 0; i < 3; i++) {
        int n = size[down][bad][i];
        Box b = { down ? 0 : at, down ? out.w : n,
                  down ? at : 0, down ? n : out.h, 0, 8 };
        Job j = {
            .kernel = KERNEL_3X3, .picture = true, .ci = 3, .co = 8,
            .w = b.w + 2, .h = b.h + 2, .hi = 255, .last = true,
            .place = place, .bank = 0x8000,
        };
        bool odd = (at + n) % 2 && !(at % 2);

        put_picture(net, &(Picture) {
            .pitch = MADE_PITCH, .height = MADE_H, .x = b.x + (!down && odd),
            .y = b.y + (down && odd), .w = j.w, .h = j.h, .bank = j.bank,
            .loops = 1,
        });
        if (odd) {
            unsigned next;
            uint32_t *w = last_packet(net, PORT_PICTURE, &next);

            /* one row or column up, but the same colours */
            w[3] -= down ? MADE_PITCH : 1;
            w[5] -= !down;
        }
        put_engine(net, &j);
        put_planes(net, PORT_RESULT, &out, &b, 0, 0, 0);
        at += n;
    }
    tens_free(&out);
}

static void make_picture_odd_row(Net *net, bool bad)
{
    picture_odd(net, true, bad);
}

static void make_picture_odd_column(Net *net, bool bad)
{
    picture_odd(net, false, bad);
}

/* A picture's rows in two reads, the second from row 6 on, or from row 3 */
static void make_picture_odd_part(Net *net, bool bad)
{
    Tens in = { .w = MADE_W, .h = MADE_H, .c = 3 }, out = some_out;
    Conv v = { .kernel = KERNEL_3X3, .stride = 1, .hi = 255, .blind = true,
               .picture = net->sec, .pitch = MADE_PITCH };
    Net *two = net_new(1);
    unsigned next, len;
    uint32_t *w;

    net_conv(net, &v, &in, &out);
    for (int i = 0; i < 2; i++) {
        /* of the bad ones a row more, from an even one on */
        int y = i * (bad ? 2 : 6), h = bad ? 4 + i * 6 : 6;

        put_picture(two, &(Picture) {
            .pitch = MADE_PITCH, .height = MADE_H, .w = MADE_W, .y = y, .h = h,
            .row = i * (bad ? 3 : 6), .loops = 1, .bank = 0x8000,
        });
    }
    w = (uint32_t *)two->w->data;
    len = two->w->len / 2;
    if (bad) {
        /* without that row, but with the same colours */
        w[6] -= 1 << 14;
        w[len + 6] -= 1 << 14;
        w[len + 3] += MADE_PITCH;
        w[len + 5] -= MADE_PITCH;
    }
    last_packet(net, PORT_PICTURE, &next);
    memcpy(&g_array_index(net->w, uint32_t, next - len), w, len * 4);
    g_array_insert_vals(net->w, next, w + len, len);
    net_free(two);
    tens_free(&out);
}

/* The colours' words once more, after the jobs of the layer that needs them */
static void make_colour_late(Net *net, bool bad)
{
    Tens in = { .w = MADE_W, .h = MADE_H, .c = 3 }, out = some_out;
    Conv v = { .kernel = KERNEL_3X3, .stride = 1, .hi = 255, .blind = true,
               .picture = net->sec, .pitch = MADE_PITCH };

    net_conv(net, &v, &in, &out);
    if (bad) {
        put_colour(net);
    }
    tens_free(&out);
}

/* A table's parts have 2,048 bytes a run, and then 1,024: of 1,024 outputs */
static void make_table_long(Net *net, bool bad)
{
    make_conv(net, &(Conv) { .kernel = KERNEL_1X1, .stride = 1, .hi = 255,
                             .blind = true },
              (Tens) { .w = 4, .h = 3, .c = 16, .e = 1, .gap = 5 },
              (Tens) { .c = bad ? 1040 : 1024, .e = 1, .gap = 3 });
}

/* The lists before a layer's first port, or once more between its jobs */
static void make_blocks_late(Net *net, bool bad)
{
    Tens in = written(net, hand_shape), out = { };
    Hand l;
    uint32_t place;

    hand_new(net, &l, &in, &out, 8);
    place = hand_weights(net);
    hand_job(net, &l, 0, 3, 0, 16, 0, 8, place, true);
    if (bad) {
        put_lists(net, HAND_BLOCKS, HAND_BLOCKS);
    }
    hand_job(net, &l, 3, 3, 0, 16, 0, 8, place, true);
    tens_free(&out);
}

/* A layer of the picture, with another tile that is of another tensor */
static void make_mixed(Net *net, bool bad)
{
    Conv v = { .kernel = KERNEL_3X3, .stride = 1, .hi = 255, .blind = true,
               .picture = net->sec, .pitch = MADE_PITCH };
    Tens in = { .w = MADE_W, .h = MADE_H, .c = 3, .e = 1, .gap = 5 };
    Tens out = some_out;
    Job j = {
        .kernel = KERNEL_3X3, .picture = true, .ci = 3, .co = 8, .w = MADE_W,
        .h = MADE_H, .hi = 255, .last = true, .bank = 0x8000,
    };

    net_conv(net, &v, &in, &out);
    if (bad) {
        put_banks(net, &in, &(Box) { 0, in.w, 0, in.h, 0, 3 }, &j, in.h, 0,
                  false);
        put_engine(net, &j);
        put_planes(net, PORT_RESULT, &out,
                   &(Box) { 0, out.w, 0, out.h, 0, 8 }, 0, 0, 0);
    }
    tens_free(&out);
}

static void make_groups(Net *net, bool bad)
{
    Tens out = some_out;

    out.c = bad ? 10 : 12;
    make_conv(net, &(Conv) { .kernel = KERNEL_3X3, .stride = 1, .hi = 255,
                             .blind = true }, hand_shape, out);
}

static void make_inputs(Net *net, bool bad)
{
    Tens in = hand_shape;

    in.c = bad ? 14 : 12;
    make_conv(net, &(Conv) { .kernel = KERNEL_3X3, .stride = 1, .hi = 255,
                             .blind = true }, in, some_out);
}

/* The picture's rows once, or in a second loop */
static void picture_loops(Net *net, unsigned loops, uint32_t again,
                          int32_t gap)
{
    Tens in = { .w = MADE_W, .h = MADE_H, .c = 3 }, out = some_out;
    Conv v = { .kernel = KERNEL_3X3, .stride = 1, .hi = 255, .blind = true,
               .picture = net->sec, .pitch = MADE_PITCH };
    Net *one = net_new(1);
    unsigned next;

    /* its read, and that alone, once more in the other form */
    net_conv(net, &v, &in, &out);
    put_picture(one, &(Picture) {
        .pitch = MADE_PITCH, .height = MADE_H, .w = MADE_W, .h = MADE_H,
        .loops = loops, .again = again, .gap = gap, .bank = 0x8000,
    });
    memcpy(last_packet(net, PORT_PICTURE, &next), one->w->data,
           one->w->len * 4);
    net_free(one);
    tens_free(&out);
}

static void make_loop(Net *net, bool bad)
{
    picture_loops(net, bad ? 0 : 1, 0, 0);
}

static void make_loop_again(Net *net, bool bad)
{
    picture_loops(net, 2, bad ? 2 : 1, 0);
}

static void make_loop_gap(Net *net, bool bad)
{
    picture_loops(net, 2, 1, bad ? 1 : 0);
}

static const Tens some_operand = { .w = 8, .h = 6, .c = 8, .e = 1, .gap = 3 };

/*
 * A layer with an ADD whose steps @put writes; with @lost the middle tile has
 * the operand of the first
 */
static void hand_add(Net *net, void (*put)(Net *net, const Add *a, int tile),
                     bool lost)
{
    static const Add a = ADD_THREE(9000, 7000, 15);
    Tens in = written(net, hand_shape), out = { };
    Tens operand = written(net, some_operand);
    Hand l;
    uint32_t place;

    hand_new(net, &l, &in, &out, 8);
    l.add = true;
    place = hand_weights(net);
    for (int i = 0; i < 3; i++) {
        Box b = { 0, 8, i * 2, 2, 0, 8 }, from = b;

        from.y = lost && i == 1 ? 0 : from.y;
        hand_job(net, &l, i * 2, 2, 0, 16, 0, 8, place, true);
        put_planes(net, PORT_OPERAND, &operand, &from, 0, 0, 0);
        put(net, &a, i);
        put_planes(net, PORT_SUM, &out, &b, 0, 0, 0);
    }
    tens_free(&out);
}

/* Steps for a tile of 8x2 */
static void add_from(Net *net, const Add *a, int from, int to)
{
    put_add(net, a, from, to, 8 * 2, 0, 0);
}

static void add_steps(Net *net, const Add *a, int tile)
{
    add_from(net, a, 0, 3);
}

static void add_no_first(Net *net, const Add *a, int tile)
{
    add_from(net, a, 1, 3);
}

static void add_no_middle(Net *net, const Add *a, int tile)
{
    add_from(net, a, 0, 1);
    add_from(net, a, 2, 3);
}

static void add_no_last(Net *net, const Add *a, int tile)
{
    add_from(net, a, 0, tile == 2 ? 2 : 3);
}

static void add_no_last_first(Net *net, const Add *a, int tile)
{
    add_from(net, a, 0, tile ? 3 : 2);
}

static void add_wide(Net *net, const Add *a, int tile)
{
    Add b = *a;

    b.m3 = 0x10000;
    add_from(net, &b, 0, 3);
}

static void add_other(Net *net, const Add *a, int tile)
{
    Add b = *a;

    b.k3 -= tile;
    add_from(net, &b, 0, 3);
}

/* The same registers, but another unit's code */
static void add_code(Net *net, const Add *a, int tile)
{
    add_from(net, a, 0, 3);
    g_array_index(net->w, uint32_t, net->w->len - 6) =
        (UNIT_OPERAND ^ 0x18) | 5 << 23;
}

/* All steps, and a pool's packet as pools have it */
static void add_pool(Net *net, const Add *a, int tile)
{
    add_from(net, a, 0, 3);
    PACKET(net, UNIT_POOL, 0, 0, 0x4000);
}

#define MAKE_ADD(what)                                                    \
    static void make_##what(Net *net, bool bad)                           \
    {                                                                     \
        hand_add(net, bad ? what : add_steps, false);                     \
    }

MAKE_ADD(add_no_first)
MAKE_ADD(add_no_middle)
MAKE_ADD(add_no_last)
MAKE_ADD(add_no_last_first)
MAKE_ADD(add_wide)
MAKE_ADD(add_other)
MAKE_ADD(add_code)
MAKE_ADD(add_pool)

static void make_lost_operand(Net *net, bool bad)
{
    hand_add(net, add_steps, bad);
}

/* The steps are there, and nothing is read for them */
static void make_add_alone(Net *net, bool bad)
{
    static const Add a = ADD_SUM(9000, 7000);
    Tens in = written(net, hand_shape), out = { };
    Hand l;

    hand_new(net, &l, &in, &out, 8);
    l.add = bad;
    hand_job(net, &l, 0, 6, 0, 16, 0, 8, hand_weights(net), true);
    if (bad) {
        put_planes(net, PORT_SUM, &out, &(Box) { 0, 8, 0, 6, 0, 8 }, 0, 0, 0);
        add_from(net, &a, 0, 3);
    }
    tens_free(&out);
}

/* 40 channels in one packet of the unit, or in two */
static void make_units(Net *net, bool bad)
{
    Tens in = { .w = 4, .h = 4, .c = 40, .e = 1, .gap = 3 }, out = in;

    in = written(net, in);
    in.v = g_new0(int, 4 * 4 * 40);
    net->newer = true;
    net_resize(net, &in, 0, &out);
    if (bad) {
        uint32_t w[11];
        unsigned next;

        memcpy(w, last_packet(net, UNIT_RESIZE_N, &next), sizeof(w));
        g_array_insert_vals(net->w, next, w, ARRAY_SIZE(w));
    }
    tens_free(&in);
    tens_free(&out);
}

/* A resize with a packet a plane, or without the second one's */
static void lost_plane(Net *net, int c, bool bad)
{
    Tens in = { .w = 4, .h = 4, .c = c, .e = 1, .gap = 3 }, out = in;

    in = written(net, in);
    in.v = g_new0(int, 4 * 4 * c);
    net_resize(net, &in, 0, &out);
    if (bad) {
        unsigned next, at;

        at = last_packet(net, UNIT_RESIZE, &next) - (uint32_t *)net->w->data;
        g_array_remove_range(net->w, at, next - at);
    }
    tens_free(&in);
    tens_free(&out);
}

static void make_lost_plane(Net *net, bool bad)
{
    lost_plane(net, 32, bad);
}

static void make_lost_plane_part(Net *net, bool bad)
{
    lost_plane(net, 24, bad);
}

/* A record of the page table, and its command or not */
static void make_no_command(Net *net, bool bad)
{
    put_record(net, 1, (const uint16_t[][2]) { { 200, 0 } });
    if (bad) {
        g_array_set_size(net->w, net->w->len - 2);
    }
}

/* One command more than the table has records, or none too many */
static void make_no_record(Net *net, bool bad)
{
    put_record(net, 1, (const uint16_t[][2]) { { 200, 0 } });
    if (bad) {
        put_take(net, net->records + 1);
    }
}

/* That packet with @n registers more, all 0 */
static void more_registers(Net *net, uint32_t h, unsigned n)
{
    const uint32_t zero[8] = { };
    unsigned next;
    uint32_t *w = last_packet(net, h, &next);

    g_assert_cmpuint(n, <=, ARRAY_SIZE(zero));
    w[0] += n << 4;
    if (extract32(w[1 + (h == ENGINE)], 23, 4)) {
        w[1 + (h == ENGINE)] += n << 23;
    }
    g_array_insert_vals(net->w, next, zero, n);
}

/* A sum of two jobs, and the first one's packet writes the clamp too */
static void clamp_early(Net *net, bool named, bool bad)
{
    Tens in = hand_shape, out = { };
    unsigned next;
    uint32_t *w;
    Hand l;

    in.c = 32;
    in = written(net, in);
    hand_new(net, &l, &in, &out, 8);
    hand_job(net, &l, 0, 6, 0, 16, 0, 8, hand_weights(net), false);
    more_registers(net, ENGINE, named + bad);
    if (named) {
        /* the same with a mask that names registers 0 to 6 or 7 */
        w = last_packet(net, ENGINE, &next);
        w[2] = deposit32(w[2], 23, 4, 0);
        memmove(w + 4, w + 3, (7 + bad) * 4);
        w[3] = (7u + bad) << 27 | (bad ? 0xff : 0x7f);
    }
    hand_job(net, &l, 0, 6, 16, 16, 0, 8, hand_weights(net), true);
    tens_free(&out);
}

static void make_clamp(Net *net, bool bad)
{
    clamp_early(net, false, bad);
}

static void make_clamp_named(Net *net, bool bad)
{
    clamp_early(net, true, bad);
}

/* A table's load of 24 bytes that says it is whole 16 */
static void make_table_bits(Net *net, bool bad)
{
    unsigned next;

    make_conv(net, &(Conv) { .kernel = KERNEL_1X1, .stride = 1, .hi = 255,
                             .blind = true }, hand_shape,
              (Tens) { .c = 6, .e = 1, .gap = 2 });
    last_packet(net, PORT_TABLE, &next)[2] ^= bad << 11;
}

/* The first tile, which is not at place 0, and its job name the other half */
static void make_first_half(Net *net, bool bad)
{
    Tens in = written(net, hand_shape), out = { };
    Box all = { 0, 8, 0, 6, 0, 16 };
    Job j = {
        .kernel = KERNEL_1X1, .ci = 16, .co = 8, .w = 8, .h = 6, .hi = 255,
        .last = true, .from = 0x1000,
    };
    unsigned next;
    Hand l;

    hand_new(net, &l, &in, &out, 8);
    j.place = hand_weights(net);
    put_planes(net, PORT_INPUT, &in, &all, j.from, 0, 0);
    put_engine(net, &j);
    last_packet(net, PORT_INPUT, &next)[1] ^= bad << 22;
    last_packet(net, ENGINE, &next)[2] ^= bad << 12;
    all.c = 8;
    put_planes(net, PORT_RESULT, &out, &all, 0, 0, 0);
    tens_free(&out);
}

/* Results of 2 bytes whose job says that they are of 1 */
static void make_narrow(Net *net, bool bad)
{
    unsigned next;

    make_conv(net, &(Conv) { .kernel = KERNEL_1X1, .stride = 1, .lo = -32767,
                             .hi = 32767, .blind = true }, hand_shape,
              (Tens) { .c = 8, .e = 2, .gap = 2 });
    last_packet(net, ENGINE, &next)[3 + 6] ^= bad * (3 << 29);
}

/* A write, or an ADD, that comes before the layer's only job */
static void before_job(Net *net, bool add, bool bad)
{
    static const Add a = ADD_SUM(9000, 7000);
    Tens in = written(net, hand_shape), out = { };
    Tens operand = written(net, some_operand);
    Box all = { 0, 8, 0, 6, 0, 8 };
    Hand l;

    hand_new(net, &l, &in, &out, 8);
    if (bad && add) {
        put_planes(net, PORT_OPERAND, &operand, &all, 0, 0, 0);
        put_add(net, &a, 0, 3, 8 * 6, 0, 0);
    } else if (bad) {
        put_planes(net, PORT_RESULT, &out, &all, 0, 0, 0);
    }
    hand_job(net, &l, 0, 6, 0, 16, 0, 8, hand_weights(net), true);
    tens_free(&out);
}

static void make_write_first(Net *net, bool bad)
{
    before_job(net, false, bad);
}

static void make_add_first(Net *net, bool bad)
{
    before_job(net, true, bad);
}

/* The other form of the older resize, in both tiles or in the second alone */
static void make_resize_code(Net *net, bool bad)
{
    Tens in = written(net, (Tens) { .w = 8, .h = 8, .c = 16, .e = 1 });
    Tens out = { .c = 16, .e = 1 };
    bool other = !bad;

    in.v = g_new0(int, in.w * in.h * in.c);
    net_resize(net, &in, 8, &out);
    for (unsigned at = 0; at < net->w->len;) {
        uint32_t *w = &g_array_index(net->w, uint32_t, at);

        at += 1 + extract32(w[0], 4, 24);
        if (is_packet(w[1], UNIT_RESIZE)) {
            w[1] |= other << 18;
            w[2 + 7] ^= other << 16;
        } else if (is_packet(w[1], PORT_RESIZED)) {
            w[1] |= other << 8;
            other = true;
        }
    }
    tens_free(&in);
    tens_free(&out);
}

/* Packets with one register more than those of any known stream name */
static void make_registers(Net *net, uint32_t h, unsigned n)
{
    static const Add a = ADD_SUM(9000, 7000);
    Tens in = written(net, hand_shape), out = { }, sum = { };
    Conv v = { .kernel = KERNEL_1X1, .stride = 1, .hi = 255, .blind = true };

    out.c = sum.c = 8;
    out.e = sum.e = 1;
    net_conv(net, &v, &in, &out);
    v.add = &out;
    v.scale = a;
    net_conv(net, &v, &in, &sum);
    more_registers(net, h, n);
    tens_free(&out);
    tens_free(&sum);
}

static void make_register(Net *net, bool bad)
{
    make_registers(net, ENGINE, bad);
}

static void make_weight_register(Net *net, bool bad)
{
    make_registers(net, PORT_WEIGHTS, bad);
}

static void make_add_register(Net *net, bool bad)
{
    make_registers(net, UNIT_SUM, bad);
}

/* A step whose packet names its registers one by one, and one too many */
static void add_named(Net *net, const Add *a, int tile)
{
    add_from(net, a, 0, 2);
    PACKET(net, UNIT_RESULT, 2u << 27 | 1 << 0 | 1 << 4,
           0x00030000 | (uint32_t)a->k3 << 26 | 8 * 2, a->m3);
}

static void add_named_past(Net *net, const Add *a, int tile)
{
    add_from(net, a, 0, 2);
    PACKET(net, UNIT_RESULT, 3u << 27 | 1 << 0 | 1 << 4 | 1 << 5,
           0x00030000 | (uint32_t)a->k3 << 26 | 8 * 2, a->m3, 0);
}

static void make_named(Net *net, bool bad)
{
    hand_add(net, bad ? add_named_past : add_named, false);
}

/* A pool, a resize or a transpose of a tensor that no layer computed */
static void one_unit(Net *net, uint32_t h)
{
    Tens in = written(net, (Tens) { .w = 8, .h = 8, .c = 16, .e = 1 });
    Tens out = { .c = 16, .e = 1 };

    in.v = g_new0(int, in.w * in.h * in.c);
    if (h == UNIT_TURN) {
        net_copy_out(net, &in, 0, true, false);
    } else if (h == UNIT_RESIZE || h == UNIT_RESIZE_N) {
        net_resize(net, &in, 0, &out);
    } else {
        net_pool(net, &in, 3, 3, 0x01010101, &out);
    }
    tens_free(&in);
    tens_free(&out);
}

/* The pools name registers 0 to 7 */
static void make_pool_register(Net *net, bool bad)
{
    one_unit(net, UNIT_POOL);
    more_registers(net, UNIT_POOL, bad);
}

static void make_pool_n_register(Net *net, bool bad)
{
    net->newer = true;
    one_unit(net, UNIT_POOL_N);
    more_registers(net, UNIT_POOL_N, bad);
}

/* The resizes name 0 to 8 */
static void make_resize_register(Net *net, bool bad)
{
    one_unit(net, UNIT_RESIZE);
    more_registers(net, UNIT_RESIZE, bad);
}

/*
 * A transpose that names register 7 or 8 beside its own. The pool before it
 * leaves a 25 in register 1, which the transpose does not name
 */
static void make_turn_register(Net *net, bool bad)
{
    unsigned next;
    uint32_t *w;

    net->newer = true;
    one_unit(net, UNIT_POOL_N);
    one_unit(net, UNIT_TURN);
    more_registers(net, UNIT_TURN, 1);
    w = last_packet(net, UNIT_TURN, &next);
    w[2] = 3u << 27 | 1 << 0 | 1 << 2 | 1 << (bad ? 8 : 7);
}

/*
 * A unit that has one code of two: @code makes it the other, whose reads
 * have @to flipped in where they go, and bits @flip of the packet's word @at
 * change
 */
static void odd_word(Net *net, uint32_t h, uint32_t code, uint32_t read,
                     uint32_t to, unsigned at, uint32_t flip)
{
    unsigned next;
    uint32_t *w;

    one_unit(net, h);
    last_packet(net, read, &next)[1] ^= to << 16;
    if (h == UNIT_RESIZE) {
        last_packet(net, PORT_RESIZED, &next)[1] |= 1 << 8;
    }
    w = last_packet(net, h, &next);
    w[1] ^= code;
    if (h == UNIT_RESIZE) {
        w[2 + 7] ^= 0x18000;
    }
    w[2 + at] ^= flip;
}

/* Two codes that the assembler does not write */
#define CODE_RESIZE     (0x18ac ^ 0x1cac)
#define CODE_TURN       ((0x00d3 ^ 0x01d3) | 1 << 18)

/* The newer one of the two resizes that have a packet a plane */
static void odd_resize(Net *net, unsigned at, uint32_t flip)
{
    odd_word(net, UNIT_RESIZE, UNIT_RESIZE ^ UNIT_RESIZE_N ^ CODE_RESIZE,
             PORT_RESIZE, 0x31 ^ 0x21, at, flip);
}

static void make_odd_resize_1(Net *net, bool bad)
{
    odd_resize(net, 1, bad);
}

static void make_odd_resize_5(Net *net, bool bad)
{
    odd_resize(net, 5, bad);
}

static void odd_turn(Net *net, unsigned at, uint32_t flip)
{
    odd_word(net, UNIT_TURN, CODE_TURN, PORT_READ(0), 0x05 ^ 0x01, at, flip);
    last_packet(net, PORT_WRITE(1), &at)[1] |= 1 << 8;
}

/* A transpose's words are the names of its registers, 0 and 2 */
static void make_odd_turn_0(Net *net, bool bad)
{
    odd_turn(net, 1, bad);
}

static void make_odd_turn_2(Net *net, bool bad)
{
    odd_turn(net, 2, bad);
}

/* The bit of a first convolution, in a job of 3x3 alone or of 3 inputs alone */
static void first_bit(Net *net, int kernel, int ci, int co, bool bad)
{
    Tens in = hand_shape, out = some_out;
    unsigned next;

    in.c = ci;
    out.c = co;
    make_conv(net, &(Conv) { .kernel = kernel, .stride = 1, .hi = 255,
                             .blind = true }, in, out);
    if (bad) {
        last_packet(net, ENGINE, &next)[3] |= 1 << 2;
    }
}

static void make_first_bit_3x3(Net *net, bool bad)
{
    first_bit(net, KERNEL_3X3, 4, 8, bad);
}

static void make_first_bit_1x1(Net *net, bool bad)
{
    first_bit(net, KERNEL_1X1, 3, 8, bad);
}

static void make_first_bit_depth(Net *net, bool bad)
{
    first_bit(net, KERNEL_DEPTH, 3, 3, bad);
}

/* A copy's write with code @code, which its read that goes @to has or not */
static void copy_code(Net *net, bool turn, uint32_t to, uint32_t code)
{
    Tens t = written(net, (Tens) { .w = 8, .h = 8, .c = 16, .e = 1 });
    unsigned next;

    t.v = g_new0(int, t.w * t.h * t.c);
    net_copy_out(net, &t, 0, turn, false);
    last_packet(net, PORT_READ(0), &next)[1] ^= (to ^ 0x01) << 16;
    last_packet(net, PORT_WRITE(1), &next)[1] |= code << 8;
    tens_free(&t);
}

static void make_turn_code(Net *net, bool bad)
{
    copy_code(net, true, 0x01, bad);
}

static void make_copy_code(Net *net, bool bad)
{
    copy_code(net, false, 0x0d, bad ? 2 : 3);
}

/* A port's packet that says no more than which port it is */
static void make_no_registers(Net *net, bool bad)
{
    if (bad) {
        PACKET(net, PORT_READ(0));
    }
}

/* Packets with a word too many */
static void make_long(Net *net, bool bad)
{
    PACKET(net, 0x40000200, 0x38040000);
    if (!bad) {
        g_array_set_size(net->w, net->w->len - 3);
    }
}

/* A setup write of one half word that has something in the other */
static void make_setup_half(Net *net, bool bad)
{
    PACKET(net, 0x10010000, 1 | bad << 16);
}

/* And one of an odd number of bytes */
static void make_setup_odd(Net *net, bool bad)
{
    PACKET(net, bad ? 0x10020000 : 0x10030000, 1);
}

static void make_setup(Net *net, bool bad)
{
    PACKET(net, 0x10030000, 0, 0);
    if (!bad) {
        g_array_set_size(net->w, net->w->len - 4);
        PACKET(net, 0x10030000, 0);
    }
}

/* Two commands in the order of their records, or not */
static void make_order(Net *net, bool bad)
{
    put_record(net, 1, (const uint16_t[][2]) { { 200, 0 } });
    put_record(net, 1, (const uint16_t[][2]) { { 201, 0 } });
    if (bad) {
        uint32_t *w = &g_array_index(net->w, uint32_t, net->w->len - 4);

        w[1] = TAKE_RECORD(2);
        w[3] = TAKE_RECORD(1);
    }
}

/* A command of another kind, or one with bits that only vary */
static void make_command(Net *net, bool bad)
{
    put_record(net, 1, (const uint16_t[][2]) { { 200, 0 } });
    g_array_index(net->w, uint32_t, net->w->len - 1) ^= bad ? 0x40 : 0x3ff00;
}

/* The table is taken in the first layer, or only after the last */
static void make_no_entry(Net *net, bool bad)
{
    if (bad) {
        g_assert_cmphex(g_array_index(net->w, uint32_t, 4), ==,
                        TAKE_RECORD(0));
        g_array_remove_range(net->w, 3, 2);
        put_take(net, 0);
    }
}

/* A record for the one page that the table has no entry for */
static void make_no_page(Net *net, bool bad)
{
    put_record(net, 1, (const uint16_t[][2]) {
        { bad ? VAR_PAGES : SEC_PAGE, 0 },
    });
    make_conv(net, &(Conv) { .kernel = KERNEL_1X1, .stride = 1, .hi = 255,
                             .blind = true }, hand_shape, some_out);
}

/* The largest table, and a record in each of 100 or 130 layers */
static void make_tables(Net *net, bool bad)
{
    uint32_t len = net->var_len;

    net->high_page = 0xffff;
    sec_new_page(net);
    for (int i = 0; i < (bad ? 130 : 100); i++) {
        put_record(net, 1, (const uint16_t[][2]) { { SEC_PAGE, 0 } });
        net->var_len = len;
        make_conv(net, &(Conv) { .kernel = KERNEL_1X1, .stride = 1, .hi = 255,
                                 .blind = true }, hand_shape, some_out);
    }
}

static void make_page_twice(Net *net, bool bad)
{
    put_record(net, bad ? 2 : 1, (const uint16_t[][2]) {
        { SEC_PAGE, 0 }, { SEC_PAGE, 0 },
    });
    make_conv(net, &(Conv) { .kernel = KERNEL_1X1, .stride = 1, .hi = 255,
                             .blind = true }, hand_shape, some_out);
}

/* The two pages of an output, in two places or in one */
static void make_alias(Net *net, bool bad)
{
    Tens in = written(net, (Tens) { .w = 16, .h = 16, .c = 16, .e = 1 });
    Tens out = { .c = 64, .e = 1, .gap = 2 };

    put_record(net, 1, (const uint16_t[][2]) { { 101, bad ? 100 : 110 } });
    net->var_len = 100 * 8192;
    net_conv(net, &(Conv) { .kernel = KERNEL_1X1, .stride = 1, .hi = 255,
                            .blind = true }, &in, &out);
    tens_free(&out);
}

/* The input's page changes before its first read, or between two */
static void make_page_change(Net *net, bool bad)
{
    const uint16_t moved[][2] = { { 100, 101 } };
    Tens in = hand_shape, out = { };
    Hand l;
    uint32_t place;

    in.addr = 101 * 8192;
    put_written(net, NULL, &in);
    in.addr = 100 * 8192;
    hand_new(net, &l, &in, &out, 8);
    place = hand_weights(net);
    for (int i = 0; i < 2; i++) {
        if (i == bad) {
            put_record(net, 1, moved);
        }
        hand_job(net, &l, i * 3, 3, 0, 16, 0, 8, place, true);
    }
    tens_free(&out);
}

/* A slice of 16 channels, or of 17 */
static void make_depth(Net *net, bool bad)
{
    Tens in = hand_shape, out = { };
    Hand l;
    int c = bad ? 17 : 16;
    Job j = {
        .kernel = KERNEL_DEPTH, .pad = 15, .ci = c, .co = c, .w = in.w,
        .h = in.h, .hi = 255, .last = true,
        .bank = HAND_BLOCKS / 3 * 0x2000,
    };

    in.c = c;
    in = written(net, in);
    hand_new(net, &l, &in, &out, c);
    put_weights(net, net->sec, 32 * 9);
    put_banks(net, &in, &(Box) { 0, in.w, 0, in.h, 0, c }, &j, in.h, 0, false);
    put_engine(net, &j);
    put_planes(net, PORT_RESULT, &out,
               &(Box) { 0, out.w, 0, out.h, 0, c }, 0, 0, 0);
    tens_free(&out);
}

/* 32 channels side by side without a gap: planes or pixels */
static void make_layouts(Net *net, bool bad)
{
    Tens in = hand_shape;

    in.c = 32;
    in.gap = bad ? 0 : 1;
    make_conv(net, &(Conv) { .kernel = KERNEL_1X1, .stride = 1, .hi = 255,
                             .blind = true }, in, some_out);
}

/* The last pixel of a row reaches past the row's end, into the next one */
static void make_row_pitch(Net *net, bool bad)
{
    make_conv(net, &(Conv) { .kernel = KERNEL_1X1, .stride = 1, .hi = 255,
                             .blind = true },
              (Tens) { .w = 8, .h = 6, .c = 8, .e = 1, .gap = 12,
                       .row_gap = bad ? -10 : 0 }, some_out);
}

/* The last row of a plane reaches past the plane's end */
static void make_plane_pitch(Net *net, bool bad)
{
    make_conv(net, &(Conv) { .kernel = KERNEL_1X1, .stride = 1, .hi = 255,
                             .blind = true },
              (Tens) { .w = 8, .h = 6, .c = 32, .e = 1, .plane = true,
                       .row_gap = 16, .plane_gap = bad ? -8 : 0 }, some_out);
}

/*
 * A row and a spare one of two planes, in a port a plane, or in one for the
 * rows and one for the spare: this can also be one row, whose second plane
 * is where the first one's spare row is
 */
static void make_across(Net *net, bool bad)
{
    make_conv(net, &(Conv) { .kernel = KERNEL_3X3, .stride = 1, .pad = 15,
                             .hi = 255, .blind = true, .spare = 1,
                             .ports = bad ? 0 : 3, .across = bad },
              (Tens) { .w = 8, .h = 1, .c = 32, .e = 1, .plane = true,
                       .row_gap = 16, .plane_gap = 200 }, some_out);
}

/* The same bytes of an output, whose writer it does not have to go by */
static void make_out_layouts(Net *net, bool bad)
{
    make_conv(net, &(Conv) { .kernel = KERNEL_1X1, .stride = 1, .hi = 255,
                             .blind = true }, hand_shape,
              (Tens) { .c = 32, .e = 1, .gap = bad ? 0 : 1 });
}

/*
 * One row in two planes, a tile each. As pixels they would be one longer row
 * of 32 channels, in which each pixel lies half on the next
 */
static void make_one_row(Net *net, bool bad)
{
    Tens in = { .w = 8, .h = 1, .c = 32, .e = 1, .plane = true,
                .plane_gap = bad ? -16 : 16 };
    Tens out = { .c = 32, .e = 1, .plane = true, .plane_gap = 16 };

    if (bad) {
        tens_place(net, &in);
        tens_free(&in);
        put_written(net, &(Port) {
            .base = 2, .addr = in.addr, .len = 2 * 8 * 16 - 16,
        }, NULL);
    } else {
        in = written(net, in);
    }
    net_conv(net, &(Conv) { .kernel = KERNEL_DEPTH, .stride = 1, .pad = 15,
                            .hi = 255, .blind = true }, &in, &out);
    tens_free(&out);
}

/*
 * A tensor of 2 bytes a value, or a copy of it, read as one of 1 byte: its
 * other half passes as spare rows
 */
static void read_width(Net *net, bool copy, bool bad)
{
    Tens in = written(net, hand_shape), some = some_out;
    Tens a = { .c = 8, .e = bad ? 2 : 1 }, b = a, *from = &a;

    net_conv(net, &(Conv) { .kernel = KERNEL_1X1, .stride = 1,
                            .hi = bad ? 32767 : 255, .blind = true },
             &in, &a);
    if (copy) {
        net_copy(net, &a, &b);
        from = &b;
    }
    from->e = 1;
    net_conv(net, &(Conv) { .kernel = KERNEL_1X1, .stride = 1, .hi = 255,
                            .blind = true, .spare = bad },
             from, &some);
    tens_free(&a);
    tens_free(&b);
    tens_free(&some);
}

static void make_width(Net *net, bool bad)
{
    read_width(net, false, bad);
}

/* An ADD's operand of 2 bytes a value, which no known network has */
static void make_width_operand(Net *net, bool bad)
{
    Tens in = written(net, hand_shape), out = some_out;
    Tens a = { .c = 8, .e = bad ? 2 : 1, .row_gap = 4 };

    net_conv(net, &(Conv) { .kernel = KERNEL_1X1, .stride = 1,
                            .hi = bad ? 32767 : 255, .blind = true },
             &in, &a);
    net_conv(net, &(Conv) { .kernel = KERNEL_1X1, .stride = 1, .hi = 255,
                            .blind = true, .add = &a,
                            .scale = ADD_SUM(9000, 7000) }, &in, &out);
    tens_free(&a);
    tens_free(&out);
}

static void make_width_copy(Net *net, bool bad)
{
    read_width(net, true, bad);
}

/*
 * A copy puts two tensors side by side, @wide the second of which has 2
 * bytes a value, in half as many channels: the bytes are those of 12
 * channels of 1 byte all the same. The second is written and read first with
 * @wide_first
 */
static Tens join_widths(Net *net, bool wide, bool wide_first)
{
    Tens in = written(net, hand_shape);
    Tens a = { .c = 4, .e = 1 };
    Tens b = { .c = wide ? 4 : 8, .e = wide ? 2 : 1 };
    Tens out = { .w = in.w, .h = in.h, .c = 12, .e = 1 };

    for (int i = 0; i < 2; i++) {
        bool second = i != wide_first;

        net_conv(net, &(Conv) { .kernel = KERNEL_1X1, .stride = 1,
                                .hi = second && wide ? 32767 : 255,
                                .blind = true }, &in, second ? &b : &a);
    }
    tens_place(net, &out);
    put_layer(net);
    for (int i = 0; i < 2; i++) {
        bool second = i != wide_first;
        Port rd = second ? tens_values(&b, 0, b.c) : tens_values(&a, 0, 4);
        Port wr = second ? tens_values(&out, 4, 8) : tens_values(&out, 0, 4);

        put_port(net, PORT_READ(0), &rd);
        put_port(net, PORT_WRITE(1), &wr);
    }
    tens_free(&a);
    tens_free(&b);
    return out;
}

static void read_joined(Net *net, Tens *t)
{
    Tens some = some_out;

    net_conv(net, &(Conv) { .kernel = KERNEL_1X1, .stride = 1, .hi = 255,
                            .blind = true }, t, &some);
    tens_free(&some);
    tens_free(t);
}

static void make_joined(Net *net, bool bad)
{
    Tens t = join_widths(net, bad, true);

    read_joined(net, &t);
}

static void make_joined_wide_last(Net *net, bool bad)
{
    Tens t = join_widths(net, bad, false);

    read_joined(net, &t);
}

/* Copied once more, which has no need of the width, and then read or not */
static void make_joined_copy(Net *net, bool bad)
{
    Tens t = join_widths(net, true, true), u = { .c = 12, .e = 1 };

    net_copy(net, &t, &u);
    tens_free(&t);
    if (bad) {
        read_joined(net, &u);
    } else {
        net_copy_out(net, &u, 0, false, false);
        tens_free(&u);
    }
}

/* A copy of 6 rows, or a layer's read, of which @wrote have been written */
static void read_rows(Net *net, int wrote, bool copy)
{
    Tens in = hand_shape;

    in.h = wrote;
    in = written(net, in);
    net->var_len += 4096;
    in.h = 6;
    if (copy) {
        in.v = g_new0(int, in.w * in.h * in.c);
        net_copy_out(net, &in, 0, false, false);
        tens_free(&in);
    } else {
        Tens out = some_out;

        net_conv(net, &(Conv) { .kernel = KERNEL_1X1, .stride = 1, .hi = 255,
                                .blind = true }, &in, &out);
        tens_free(&out);
    }
}

static void make_copy_unwritten(Net *net, bool bad)
{
    read_rows(net, bad ? 4 : 6, true);
}

static void make_conv_unwritten(Net *net, bool bad)
{
    read_rows(net, bad ? 4 : 6, false);
}

static void make_copy_part(Net *net, bool bad)
{
    read_rows(net, bad ? 7 : 6, true);
}

static void make_conv_part(Net *net, bool bad)
{
    read_rows(net, bad ? 7 : 6, false);
}

/* All of it is written, but some bytes since by another layer */
static void make_written_over(Net *net, bool bad)
{
    Tens in = written(net, hand_shape);
    Port over = { .base = 2, .len = 16, .addr = in.addr + bad * 21 * 9 };

    if (!bad) {
        over.addr = net->var_len;
    }
    put_written(net, &over, NULL);
    in.v = g_new0(int, in.w * in.h * in.c);
    net_copy_out(net, &in, 0, false, false);
    tens_free(&in);
}

/*
 * Planes of 4 channels between the values of a tensor: the 12 bytes after
 * each 4 go over these
 */
static void make_padding_over(Net *net, bool bad)
{
    Tens in = written(net, (Tens) { .w = 8, .h = 6, .c = 8, .e = 1, .gap = 8 });
    Tens from = written(net, hand_shape);
    Tens over = { .c = 4, .e = 1, .plane = true };
    Conv v = { .kernel = KERNEL_1X1, .stride = 1, .hi = 255, .blind = true };
    uint32_t end = net->var_len;

    if (bad) {
        net->var_len = in.addr + 8;
    }
    net_conv(net, &v, &from, &over);
    net->var_len = ROUND_UP(MAX(net->var_len, end), 64);
    in.v = g_new0(int, in.w * in.h * in.c);
    net_copy_out(net, &in, 0, false, false);
    tens_free(&in);
    tens_free(&over);
}

/* An operand of an ADD that no layer wrote */
static void make_operand_unwritten(Net *net, bool bad)
{
    static const Add a = ADD_SUM(9000, 7000);
    Tens in = hand_shape, b = { .w = 8, .h = 6, .c = 8, .e = 1, .gap = 3 };
    Conv v = { .kernel = KERNEL_1X1, .stride = 1, .hi = 255, .blind = true,
               .add = &b, .scale = a };

    if (bad) {
        tens_place(net, &b);
        tens_free(&b);
    } else {
        b = written(net, b);
    }
    make_conv(net, &v, in, some_out);
}

/* A copy of 64 bytes out of the engine's memory, or the scratch */
static void copy_unread(Net *net, uint32_t len, bool scratch)
{
    Port rd = { .base = 2, .len = len }, wr = { .base = 5, .len = 64 };

    rd.addr = ROUND_UP(net->var_len, 64);
    put_written(net, &rd, NULL);
    put_layer(net);
    put_port(net, PORT_READ(0), &rd);
    if (scratch) {
        put_port(net, PORT_WRITE(1), &(Port) { .addr = SCRATCH, .len = len });
    }
    put_port(net, scratch ? PORT_SCRATCH : PORT_WRITE(1), &wr);
}

static void make_unread(Net *net, bool bad)
{
    copy_unread(net, bad ? 32 : 64, false);
}

static void make_scratch_unread(Net *net, bool bad)
{
    copy_unread(net, bad ? 32 : 64, true);
}

/*
 * 6 rows of 8 values of 2 bytes, turned: then 8 of 6. In one run they have
 * the 4 bytes after each row that nothing was read to
 */
static void make_turn_unread(Net *net, bool bad)
{
    Port rd = { .base = 2, .addr = ROUND_UP(net->var_len, 64), .len = 96 };
    Port wr = { .base = 5, .len = 96, .m = !bad, .elen = 12, .egap = { 4 } };

    put_written(net, &rd, NULL);
    put_layer(net);
    put_port(net, PORT_READ(0), &rd);
    put_turn(net, 96);
    put_port(net, PORT_WRITE(1), &wr);
}

/* Two reads and a write that names the place of both, or of the second */
static void make_copy_places(Net *net, bool bad)
{
    Port rd = { .base = 2, .addr = ROUND_UP(net->var_len, 64), .len = 128 };

    put_written(net, &rd, NULL);
    put_layer(net);
    rd.len = 64;
    put_port(net, PORT_TO(0, bad ? 0x01 : 0x05), &rd);
    rd.addr += 64;
    rd.eng = 64;
    put_port(net, PORT_TO(1, 0x05), &rd);
    put_port(net, PORT_WRITE(1) | 1 << 8, &(Port) { .base = 5, .len = 128 });
}

/* 64 bytes at the end of the scratch memory, or half of them past it */
static void make_scratch_past(Net *net, bool bad)
{
    Port rd = { .base = 2, .addr = ROUND_UP(net->var_len, 64), .len = 64 };

    put_written(net, &rd, NULL);
    put_layer(net);
    put_port(net, PORT_READ(0), &rd);
    put_port(net, PORT_WRITE(1), &(Port) {
        .addr = SCRATCH + SCRATCH_SIZE - 64 + bad * 32, .len = 64,
    });
    put_port(net, PORT_WRITE(1), &(Port) { .base = 5, .len = 64 });
}

/* The same out of it */
static void make_scratch_end(Net *net, bool bad)
{
    uint32_t end = SCRATCH_SIZE - 64;
    Port rd = { .base = 2, .addr = ROUND_UP(net->var_len, 64), .len = 64 };

    put_written(net, &rd, NULL);
    put_layer(net);
    put_port(net, PORT_READ(0), &rd);
    put_port(net, PORT_WRITE(1), &(Port) { .addr = SCRATCH + end, .len = 64 });
    put_port(net, PORT_SCRATCH, &(Port) {
        .base = 5, .eng = end + bad * 32, .len = 64,
    });
}

/* The last bytes of the engine's memory, or 32 past its end */
static void make_engine_end(Net *net, bool bad)
{
    uint32_t end = 0x38000 - 64 + bad * 32;
    Port rd = { .base = 2, .addr = ROUND_UP(net->var_len, 64), .len = 64 };

    put_written(net, &rd, NULL);
    rd.eng = end;
    put_layer(net);
    put_port(net, PORT_READ(0), &rd);
    put_port(net, PORT_WRITE(1), &(Port) { .base = 5, .eng = end, .len = 64 });
}

/*
 * A layer of two tiles, the second's jobs with @what done to the weights
 * before them
 */
enum { AGAIN_PLACE, AGAIN_ADDR, AGAIN_OVER, AGAIN_PAGE, AGAIN_NONE };

static void weights_again(Net *net, int what, bool bad)
{
    static const uint8_t w[256] = { 1, 2, 3 };
    Tens in = written(net, hand_shape), out = { };
    uint32_t place, addr, len = 128;
    unsigned page = sec_new_page(net);
    Hand l;

    hand_new(net, &l, &in, &out, 8);
    addr = SEC_ADDR + net->sec_len;
    if (what == AGAIN_PAGE) {
        /* the table is on the page too, as a slice's weights are */
        g_assert_cmpuint(addr / 8192, ==, page);
    }
    place = put_weights(net, w, sizeof(w));
    if (what == AGAIN_NONE) {
        place += bad ? sizeof(w) : sizeof(w) - len;
    }
    hand_job(net, &l, 0, 3, 0, 16, 0, 8, place, true);
    switch (what) {
    case AGAIN_PLACE:
        /* the same bytes at another place, which the job names, or not */
        put_load(net, addr, 4096, len);
        place = bad ? 4096 : place;
        break;
    case AGAIN_ADDR:
        put_load(net, addr + bad * 32, place, len);
        break;
    case AGAIN_OVER:
        put_load(net, addr, place + (bad ? len - 32 : len), 32);
        break;
    case AGAIN_PAGE:
        put_record(net, 1, (const uint16_t[][2]) {
            { page, bad ? 0 : page - SEC_PAGE },
        });
        put_load(net, addr, place, len);
        break;
    }
    hand_job(net, &l, 3, 3, 0, 16, 0, 8, place, true);
    tens_free(&out);
}

#define MAKE_AGAIN(name, what)                                            \
    static void make_again_##name(Net *net, bool bad)                     \
    {                                                                     \
        weights_again(net, what, bad);                                    \
    }

MAKE_AGAIN(place, AGAIN_PLACE)
MAKE_AGAIN(addr, AGAIN_ADDR)
MAKE_AGAIN(over, AGAIN_OVER)
MAKE_AGAIN(page, AGAIN_PAGE)
MAKE_AGAIN(none, AGAIN_NONE)

/* 512 MiB in all, or a little more, in loads of 1 MiB that nothing uses */
static void make_moved(Net *net, bool bad)
{
    Tens in = written(net, hand_shape), out = { };
    Hand l;
    uint32_t place;

    hand_new(net, &l, &in, &out, 8);
    place = hand_weights(net);
    for (int i = 0; i < (bad ? 512 : 511); i++) {
        put_load(net, 0, 1 << 19, 1023 * KiB);
    }
    /* what is left of the 512 MiB, less what the good one's others move */
    put_load(net, 0, 1 << 19, 511 * KiB);
    hand_job(net, &l, 0, 6, 0, 16, 0, 8, place, true);
    tens_free(&out);
}

/*
 * Nearly a million bytes with a gap after each, written once and read three
 * times, and then small layers: each has its place among the bytes to find
 */
static void make_steps(Net *net, bool bad)
{
    Port bytes = {
        .base = 2, .len = 1, .n = 2, .cnt = { 256, 253 }, .gap = { 1, 1 },
    };
    Port small = { .base = 2, .addr = ROUND_UP(net->var_len, 64), .len = 32 };
    uint32_t from = small.addr + 64;

    for (int l = 0; l < 4; l++) {
        if (l) {
            put_layer(net);
        } else {
            put_written(net, &small, NULL);
        }
        for (int i = 0; i < 15; i++) {
            bytes.addr = from + i * 130000;
            bytes.m = l ? 0 : 1;
            bytes.elen = 8 * 6 * 8;
            bytes.egap[0] = -bytes.elen;
            put_port(net, l ? PORT_READ(0) : PORT_WRITE(1), &bytes);
        }
    }
    for (int i = 0; i < (bad ? 440 : 100); i++) {
        put_written(net, &small, NULL);
    }
}

/* @n times the same layer of 240x240 */
static void layers_again(Net *net, Conv v, int c, int n)
{
    Tens in = { .w = 240, .h = 240, .c = c, .e = 1, .plane = true };
    uint32_t at;

    v.hi = 255;
    v.stride = 1;
    v.blind = true;
    in = written(net, in);
    at = net->var_len;
    for (int i = 0; i < n; i++) {
        Tens out = { .c = v.kernel == KERNEL_DEPTH ? c : 1, .e = 1,
                     .plane = true };

        net->var_len = at;
        net_conv(net, &v, &in, &out);
        tens_free(&out);
    }
}

/* The places of a depthwise layer take as long as many multiplications */
static void make_place_work(Net *net, bool bad)
{
    layers_again(net, (Conv) { .kernel = KERNEL_DEPTH, .pad = 15 }, 16,
                 bad ? 66 : 4);
}

/* A layer of one output has few multiplications, but as much to load */
static void make_input_work(Net *net, bool bad)
{
    layers_again(net, (Conv) { .kernel = KERNEL_1X1 }, 16, bad ? 200 : 4);
}

/* A depthwise layer of half the memory, and a second half for its output */
static void make_depth_work(Net *net, bool bad)
{
    Tens in = { .w = 240, .h = 240, .c = 16, .e = 1, .plane = true };

    make_conv(net, &(Conv) { .kernel = KERNEL_DEPTH, .stride = 1, .pad = 15,
                             .hi = 255, .blind = true }, in,
              (Tens) { .c = 16, .e = 1, .plane = true });
}

/* 1.8 G multiplications in a layer, or 2.3 G */
static void make_work(Net *net, bool bad)
{
    make_conv(net, &(Conv) { .kernel = KERNEL_3X3, .stride = 1, .pad = 15,
                             .hi = 255, .blind = true },
              (Tens) { .w = 64, .h = bad ? 40 : 32, .c = 256, .e = 1,
                       .row_gap = 64 },
              (Tens) { .c = 384, .e = 1, .row_gap = 64 });
}

/* On few channels a pool takes much longer than as many multiplications */
static void make_pool_work(Net *net, bool bad)
{
    Tens in = { .w = 128, .h = 112, .c = 8, .e = 1 };
    uint32_t at;

    in = written(net, in);
    in.v = g_new0(int, in.w * in.h * in.c);
    at = net->var_len;
    for (int i = 0; i < (bad ? 80 : 1); i++) {
        Tens out = { .e = 1 };

        net->var_len = at;
        net_pool(net, &in, 15, 15, 0x07070707, &out);
        tens_free(&out);
    }
    tens_free(&in);
}

/* Runs of single bytes, as many as a network can have, or more */
static void make_runs(Net *net, bool bad)
{
    Port write = { .base = 5, .len = 32 };
    Port was = { .base = 2, .len = 1, .n = 1, .cnt = { 32 }, .gap = { 1 } };

    put_written(net, &was, NULL);
    put_layer(net);
    for (int i = 0; i < (bad ? 65 : 64); i++) {
        put_port(net, PORT_READ(0), &(Port) {
            .base = 2, .len = 1, .n = 2, .cnt = { 256, 255 },
            .gap = { 1, 1 },
        });
    }
    put_port(net, PORT_WRITE(1), &write);
}

/* The tiles of a layer, and the engine's side of what they move */

/* A layer in tiles of 4 rows, and @flip in register @r of its last @h */
static void tiled(Net *net, Conv v, uint32_t h, unsigned r, uint32_t flip)
{
    unsigned next;

    v.stride = 1;
    v.hi = 255;
    v.blind = true;
    v.rows = 4;
    make_conv(net, &v, (Tens) { .w = 8, .h = 12, .c = 16, .e = 1, .gap = 5 },
              some_out);
    last_packet(net, h, &next)[(h == ENGINE ? 3 : 2) + r] ^= flip;
}

#define ONE     (Conv) { .kernel = KERNEL_1X1 }
#define THREE   (Conv) { .kernel = KERNEL_3X3, .pad = 15, .cols = 4 }

/* A depthwise job has an output for each input, and names none */
static void make_depth_outputs(Net *net, bool bad)
{
    unsigned next;

    make_conv(net, &(Conv) { .kernel = KERNEL_DEPTH, .stride = 1, .pad = 15,
                             .hi = 255, .blind = true }, hand_shape,
              (Tens) { .c = hand_shape.c, .e = 1 });
    last_packet(net, ENGINE, &next)[3] |= bad ? 7 << 18 : 0;
}

/* The last tile has its padding above, not below */
static void make_other_edge(Net *net, bool bad)
{
    tiled(net, THREE, ENGINE, 2, bad ? 1 << 24 | 1 << 28 : 0);
}

/* A read, a job's output and a write that are 16 bytes off in the engine */
static void make_read_place(Net *net, bool bad)
{
    tiled(net, ONE, PORT_INPUT, 2, bad * 16);
}

static void make_read_place_rows(Net *net, bool bad)
{
    tiled(net, THREE, PORT_INPUT, 2, bad * 16);
}

static void make_job_place(Net *net, bool bad)
{
    tiled(net, ONE, ENGINE, 5, bad << 15);
}

static void make_write_place(Net *net, bool bad)
{
    tiled(net, ONE, PORT_RESULT, 2, bad * 16);
}

static void make_job_flags(Net *net, bool bad)
{
    tiled(net, ONE, ENGINE, 6, bad ? 3 << 29 : 0);
}

/* Weights in runs on the engine's side; the length of one is 0 */
static void make_weight_runs(Net *net, bool bad)
{
    tiled(net, ONE, PORT_WEIGHTS, 0, bad << 8);
}

/* A layer over its input, or a row below it: then its tiles read their own */
static void make_in_place(Net *net, bool bad)
{
    Tens in = written(net, (Tens) { .w = 16, .h = 12, .c = 16, .e = 1 });
    Tens out = { .c = 16, .e = 1 };
    Conv v = { .kernel = KERNEL_1X1, .stride = 1, .hi = 255, .rows = 4,
               .blind = true };

    net->var_len = in.addr + (bad ? 16 * 16 : 0);
    net_conv(net, &v, &in, &out);
    net->var_len = ROUND_UP(in.addr + 16 * 16 * 13, 64);
    tens_free(&out);
}

/* A copy that reads what it has just written, or what was there before it */
static void make_own_copy(Net *net, bool bad)
{
    Port from = { .base = 2, .addr = net->var_len, .len = 128 };
    Port to = from, out = { .base = 5, .len = 128 };

    to.addr += 128;
    net->var_len += 256;
    put_written(net, &from, NULL);
    put_written(net, &to, NULL);
    put_layer(net);
    if (!bad) {
        put_port(net, PORT_READ(0), &to);
        put_port(net, PORT_WRITE(1), &out);
    }
    put_port(net, PORT_READ(0), &from);
    put_port(net, PORT_WRITE(1), &to);
    if (bad) {
        put_port(net, PORT_READ(0), &to);
        put_port(net, PORT_WRITE(1), &out);
    }
}

/* Two reads for a tile below a row of padding, the second over the first */
static void make_reads_over(Net *net, bool bad)
{
    Conv v = { .kernel = KERNEL_3X3, .stride = 1, .pad = 15, .hi = 255,
               .blind = true };
    unsigned next;

    make_conv(net, &v, hand_shape, some_out);
    if (bad) {
        last_packet(net, PORT_INPUT, &next)[2 + 2] = 0;
    }
}

/* The last tile's two ports, the second one's place first and @up from it */
static void ports_swap(Net *net, uint32_t up)
{
    unsigned last, next;
    uint32_t len = net->w->len, *a, *b;

    b = last_packet(net, PORT_INPUT, &last);
    g_array_set_size(net->w, last - 13);
    a = last_packet(net, PORT_INPUT, &next);
    g_array_set_size(net->w, len);
    g_assert_cmpuint(next, ==, last - 13);
    g_assert_cmpuint(a[3], <, b[3]);
    b[3] = a[3];
    a[3] += up;
}

/* A tile of 32 channels, each half of them where the other's place is */
static void make_ports_order(Net *net, bool bad)
{
    make_conv(net, &(Conv) { .kernel = KERNEL_1X1, .stride = 1,
                             .hi = 255, .blind = true, .ports = 3 },
              (Tens) { .w = 8, .h = 6, .c = 32, .e = 1, .gap = 5 }, some_out);
    if (bad) {
        ports_swap(net, 16);
    }
}

/* Two rows and then four, or the last two and then the first four */
static void make_rows_order(Net *net, bool bad)
{
    make_conv(net, &(Conv) { .kernel = KERNEL_3X3, .stride = 1, .pad = 15,
                             .hi = 255, .blind = true }, hand_shape, some_out);
    if (bad) {
        ports_swap(net, 4 * hand_shape.w * (hand_shape.c + hand_shape.gap));
    }
}

/* A tile that is read column by column: the same bytes in another order */
static void make_loops_order(Net *net, bool bad)
{
    const int pixel = hand_shape.c + hand_shape.gap;
    const int row = hand_shape.w * pixel;
    unsigned next, pos = 20;

    make_conv(net, &(Conv) { .kernel = KERNEL_1X1, .stride = 1,
                             .hi = 255, .blind = true }, hand_shape, some_out);
    if (bad) {
        uint32_t *w = last_packet(net, PORT_INPUT, &next) + 5;

        /* two counts of 14 bits and two gaps of 29 */
        w[0] &= MAKE_64BIT_MASK(0, 20);
        w[1] = w[2] = 0;
        w[3] &= ~MAKE_64BIT_MASK(0, 10);
        put_bits(w, &pos, 6, 14);
        put_bits(w, &pos, 8, 14);
        put_bits(w, &pos, row - 16, 29);
        put_bits(w, &pos, pixel - 5 * row - 16, 29);
    }
}

/* An ADD in tiles, its operand 16 bytes off or without its second half */
static void tiled_add(Net *net, bool off, bool half)
{
    static const Add a = ADD_SUM(9000, 7000);
    Tens in = written(net, (Tens) { .w = 8, .h = 12, .c = 16, .e = 1 });
    Tens b = { .c = 16, .e = 1, .plane = true }, out = b;
    Conv v = { .kernel = KERNEL_1X1, .stride = 1, .hi = 255, .rows = 4,
               .blind = true };
    unsigned next;

    net_conv(net, &v, &in, &b);
    v.add = &b;
    v.scale = a;
    net_conv(net, &v, &in, &out);
    if (off) {
        last_packet(net, PORT_OPERAND, &next)[2 + 2] = 16;
    }
    if (half) {
        /* a read of the operand and three steps, before the last write */
        unsigned end, at;

        last_packet(net, UNIT_RESULT, &end);
        at = last_packet(net, PORT_OPERAND, &next) -
             (uint32_t *)net->w->data;
        g_array_remove_range(net->w, at, end - at);
    }
    tens_free(&b);
    tens_free(&out);
}

static void make_operand_place(Net *net, bool bad)
{
    tiled_add(net, bad, false);
}

static void make_half_add(Net *net, bool bad)
{
    tiled_add(net, false, bad);
}

/* The pool's and the resize's input, and which way a pool is padded */
static void unit_word(Net *net, uint32_t unit, uint32_t h, unsigned r,
                      uint32_t flip)
{
    unsigned next;

    one_unit(net, unit);
    last_packet(net, h, &next)[2 + r] ^= flip;
}

static void make_pool_place(Net *net, bool bad)
{
    unit_word(net, UNIT_POOL, PORT_POOL, 2, bad * 16);
}

static void make_pool_pads(Net *net, bool bad)
{
    unit_word(net, UNIT_POOL, UNIT_POOL, 7, bad ? 0x0101 ^ 0x0002 : 0);
}

static void make_resize_place(Net *net, bool bad)
{
    unit_word(net, UNIT_RESIZE, PORT_RESIZE, 2, bad * 16);
}

/* A network with @make's layer or layers at its end, and an output */
static Net *net_with(const uint8_t *pic, void (*make)(Net *, bool), bool bad)
{
    Net *net = net_new(1);
    Tens a = { .c = 8, .e = 1, .gap = 3 };

    made_first(net, pic, &a);
    net_copy_out(net, &a, 1, false, false);
    make(net, bad);
    tens_free(&a);
    return net;
}

static void test_ipu_hostile(void)
{
    static const struct {
        const char *why;
        void (*make)(Net *net, bool bad);
    } bad[] = {
        { "a port's address", make_above },
        { "a port's address", make_below },
        { "a page that has no entry", make_page_hole },
        { "a port's base", make_base },
        { "the bytes a port moves", make_move },
        { "too many runs", make_runs },
        { "a weight slice past its load", make_short },
        { "a convolution's table", make_table },
        { "a convolution's table", make_table_gap },
        { "a convolution's table", make_table_long },
        { "a convolution's lists of the engine's blocks", make_blocks_in },
        { "a convolution's lists of the engine's blocks", make_blocks_out },
        { "a convolution's lists of the engine's blocks", make_blocks_none },
        { "a convolution's lists of the engine's blocks", make_blocks_rows_1 },
        { "a convolution's lists of the engine's blocks", make_blocks_rows_2 },
        { "a convolution's lists of the engine's blocks", make_blocks_planes },
        { "a convolution's lists of the engine's blocks", make_blocks_halves },
        { "a convolution's lists of the engine's blocks", make_blocks_sums },
        { "a convolution's lists of the engine's blocks",
          make_blocks_sums_less },
        { "a convolution's lists of the engine's blocks",
          make_blocks_sums_more },
        { "a convolution's lists of the engine's blocks", make_blocks_sums_8 },
        { "a list of blocks that is not written from its start",
          make_blocks_below },
        { "a list of blocks that is not written from its start",
          make_blocks_inside },
        { "a picture's read from an odd row or column on",
          make_picture_odd_row },
        { "a picture's read from an odd row or column on",
          make_picture_odd_column },
        { "a picture's read from an odd row or column on",
          make_picture_odd_part },
        { "a picture's place in the engine", make_picture_bank },
        { "a colour conversion in the middle of a layer", make_colour_late },
        { "a read of what no layer wrote", make_padding_over },
        { "a port's packet that is not as the known ones", make_copy_places },
        { "a list of blocks in the middle of a layer", make_blocks_late },
        { "a packet without registers", make_no_registers },
        { "a picture with other reads", make_mixed },
        { "a 3x3 slice's outputs that are not groups of 4", make_groups },
        { "a 3x3 slice's inputs that are not groups of 4", make_inputs },
        { "a depthwise slice's channels", make_depth },
        { "a picture's loops", make_loop },
        { "a picture's loops", make_loop_again },
        { "a picture's loops", make_loop_gap },
        { "an ADD without one of its steps", make_add_no_first },
        { "an ADD without one of its steps", make_add_no_middle },
        { "an ADD without one of its steps", make_add_no_last },
        { "a port's packet that is not as the known ones",
          make_add_no_last_first },
        { "a port's packet that is not as the known ones", make_add_alone },
        { "an ADD's scale", make_add_wide },
        { "an ADD of two scales", make_add_other },
        { "an operator that is not known", make_add_code },
        { "an operator that is not known", make_add_pool },
        { "packets of a unit that are not one a plane", make_units },
        { "packets of a unit that are not one a plane", make_lost_plane },
        { "packets of a unit that are not one a plane", make_lost_plane_part },
        { "a record of the page table without its command", make_no_command },
        { "a command for a record that the page table has not",
          make_no_record },
        { "a command for a record out of order", make_order },
        { "a command that is not known", make_command },
        { "a page that has no entry", make_no_entry },
        { "a clamp of a job that does not end its sum", make_clamp },
        { "a clamp of a job that does not end its sum", make_clamp_named },
        { "a setup write's length", make_setup_half },
        { "a setup write's length", make_setup_odd },
        { "a convolution's table", make_table_bits },
        { "a port's packet that is not as the known ones", make_first_half },
        { "a job's results of another width", make_narrow },
        { "a write before a job", make_write_first },
        { "an ADD without an operand or an output", make_add_first },
        { "a port's packet that is not as the known ones", make_resize_code },
        { "a register that is not known", make_register },
        { "a register that is not known", make_weight_register },
        { "a register that is not known", make_add_register },
        { "a register that is not known", make_named },
        { "a register that is not known", make_pool_register },
        { "a register that is not known", make_pool_n_register },
        { "a register that is not known", make_resize_register },
        { "a register that is not known", make_turn_register },
        { "a unit's packet that is not as the known ones", make_odd_resize_1 },
        { "a unit's packet that is not as the known ones", make_odd_resize_5 },
        { "a unit's packet that is not as the known ones", make_odd_turn_0 },
        { "a unit's packet that is not as the known ones", make_odd_turn_2 },
        { "an engine's packet that is not as the known ones",
          make_first_bit_3x3 },
        { "an engine's packet that is not as the known ones",
          make_first_bit_1x1 },
        { "an engine's packet that is not as the known ones",
          make_first_bit_depth },
        { "an engine's packet that is not as the known ones",
          make_depth_outputs },
        { "a port's packet that is not as the known ones", make_turn_code },
        { "a port's packet that is not as the known ones", make_copy_code },
        { "a packet's length", make_long },
        { "a setup write's length", make_setup },
        { "a record for a page that has no entry", make_no_page },
        { "too many changes of the page table", make_tables },
        { "a page twice in a record", make_page_twice },
        { "a layer that writes a byte twice", make_alias },
        { "a tensor whose pages change in its layer", make_page_change },
        { "a tensor of two possible layouts", make_layouts },
        { "a tensor of two possible layouts", make_across },
        { "a tensor of two possible layouts", make_out_layouts },
        { "a tensor of no known layout", make_one_row },
        { "a tensor of another width than was written", make_width },
        { "a tensor of another width than was written", make_width_copy },
        { "a tensor of another width than was written", make_width_operand },
        { "a tensor that a copy joined of two widths", make_joined },
        { "a tensor that a copy joined of two widths", make_joined_wide_last },
        { "a tensor that a copy joined of two widths", make_joined_copy },
        { "a tensor of no known layout", make_row_pitch },
        { "a tensor of no known layout", make_plane_pitch },
        { "a read of what no layer wrote", make_copy_unwritten },
        { "a read of what no layer wrote", make_conv_unwritten },
        { "a read of what no layer wrote", make_operand_unwritten },
        { "a read of a part of what a layer wrote", make_copy_part },
        { "a read of a part of what a layer wrote", make_conv_part },
        { "a read of a part of what a layer wrote", make_written_over },
        { "a copy of bytes that it did not read", make_unread },
        { "a copy of bytes that it did not read", make_scratch_unread },
        { "a copy of bytes that it did not read", make_turn_unread },
        { "a port's address", make_scratch_past },
        { "a copy past the engine's memory", make_scratch_end },
        { "a copy past the engine's memory", make_engine_end },
        { "a slice met again with other weights", make_again_place },
        { "a slice met again with other weights", make_again_addr },
        { "weights whose pages change in their layer", make_again_page },
        { "weights with others loaded over them", make_again_over },
        { "weights that were not loaded", make_again_none },
        { "too many bytes moved", make_moved },
        { "too long to read", make_steps },
        { "a weight given twice", make_twice },
        { "a weight not given", make_missing },
        { "a tensor that is not all read", make_lost_input },
        { "a tensor that is not all read", make_lost_operand },
        { "a tensor that is not all read", make_lost_resize },
        { "a picture that is not all read", make_lost_picture },
        { "a job of another part of the picture", make_picture_row },
        { "an output that is not all written", make_hole },
        { "an output written twice", make_overlap },
        { "a job's padding that is not that of its place", make_other_edge },
        { "a job whose input is not in the engine", make_read_place },
        { "a job whose input is not in the engine", make_read_place_rows },
        { "a write from another place in the engine", make_job_place },
        { "a write from another place in the engine", make_write_place },
        { "jobs of a layer that differ in register 6", make_job_flags },
        { "a weight load in pieces for the engine", make_weight_runs },
        { "a tile of bytes that its layer wrote before", make_in_place },
        { "a copy of bytes that its layer wrote before", make_own_copy },
        { "a tile's reads that lie on each other", make_reads_over },
        { "a tile that is not moved in order", make_ports_order },
        { "a tile that is not moved in order", make_rows_order },
        { "a tile that is not moved in order", make_loops_order },
        { "an ADD whose operand is not in the engine", make_operand_place },
        { "an ADD without some of its channels", make_half_add },
        { "a pool whose input is not in the engine", make_pool_place },
        { "a pool with uneven padding", make_pool_pads },
        { "a resize whose input is not in the engine", make_resize_place },
        { "too much to compute", make_work },
        { "too much to compute", make_pool_work },
        { "too much to compute", make_place_work },
        { "too much to compute", make_input_work },
    };
    Log log = log_new("-d unimp");
    QTestState *qts = ipu_start_args(log.args);
    uint8_t pic[MADE_PIC_SIZE], got[0x100];

    made_picture(pic, 1);
    for (int i = 0; i < ARRAY_SIZE(bad); i++) {
        for (int is_bad = 0; is_bad < 2; is_bad++) {
            Net *net = net_with(pic, bad[i].make, is_bad);
            int why = log_lines(&log, bad[i].why) + is_bad;
            int all = log_lines(&log, "sstar-ipu:") + is_bad;

            fill_made(qts);
            g_test_message("%s: %s", bad[i].why, is_bad ? "bad" : "good");
            put_made(qts, net, pic);
            run_job(qts);
            if (is_bad) {
                check_made_untouched(qts);
            } else {
                qtest_memread(qts, cpu(MADE_OUTPUT(1)), got, sizeof(got));
                g_assert_cmpmem(got, sizeof(got), net->out[1]->data,
                                sizeof(got));
            }
            g_assert_cmpint(log_lines(&log, bad[i].why), ==, why);
            g_assert_cmpint(log_lines(&log, "sstar-ipu:"), ==, all);
            net_free(net);
        }
    }
    qtest_quit(qts);
    log_free(&log);
}

/* A network with every kind of packet, as either compiler writes them */
static Net *net_fields(const uint8_t *pic, bool newer)
{
    Net *net = net_new(1);
    Tens a = { .c = 16, .e = 1, .plane = true, .row_gap = 4 }, b = a, c = a;
    Tens d = { .c = 8, .e = 1, .gap = 3 }, e = d, f = { .c = 8, .e = 2 };
    Conv one = { .kernel = KERNEL_1X1, .stride = 1, .hi = 255 }, sum = one;
    Conv deep = { .kernel = KERNEL_DEPTH, .stride = 1, .pad = 15, .hi = 255 };
    Conv wide = { .kernel = KERNEL_3X3, .stride = 2, .pad = 15,
                  .lo = -32767, .hi = 32767 };

    net->newer = newer;
    made_first(net, pic, &a);
    net_conv(net, &deep, &a, &b);
    net_pool(net, &b, 3, 3, 0x01010101, &c);
    net_conv(net, &one, &c, &d);
    sum.add = &d;
    sum.hi = newer ? 32767 : 255;
    sum.scale = newer ? (Add) ADD_THREE(20000, 9000, 15) :
                        (Add) ADD_SUM(20000, 9000);
    net_conv(net, &sum, &c, &e);
    tens_free(&b);
    b = (Tens) { .c = 8, .e = 1, .gap = 3 };
    net_resize(net, &e, 6, &b);
    wide.stride = 1;
    net_conv(net, &wide, &e, &f);
    net_copy_out(net, &f, 0, f.w * f.h % 8 == 0, false);
    net_copy_out(net, &b, 1, false, false);
    net_copy_out(net, &a, 2, false, false);
    tens_free(&a);
    tens_free(&b);
    tens_free(&c);
    tens_free(&d);
    tens_free(&e);
    tens_free(&f);
    return net;
}

/*
 * What has one value in all known streams must have it, and what varies in
 * them without a known meaning changes nothing
 */
static void test_ipu_fields(void)
{
    static const char port[] = "a port's packet that is not as the known ones";
    static const char engine[] =
        "an engine's packet that is not as the known ones";
    static const char unit[] = "a unit's packet that is not as the known ones";
    static const char kind[] = "a packet of a kind that is not known";
    static const char step[] = "the place or the size of an ADD's step";
    static const char pool[] = "a pool's fields of its tile's size";
    static const char rows[] = "a job's weights of another size";
    static const char count[] = "a packet that says another length";
    static const char table[] = "a convolution's table";
    static const char half[] = "a job of another half of the engine";
    static const char sum[] = "a sum's packet that is not of its place";
    static const char blocks[] = "a convolution's lists of the engine's blocks";
    static const char colour[] = "a colour conversion that is not known";
    static const char resize[] =
        "a resize's fields of its tile's size and place";
    static const struct {
        const char *why;        /* NULL if it is to run */
        uint32_t h;             /* the packet that starts with it */
        int at;                 /* the word of it: 1 is its register 0 */
        uint32_t flip;
        bool newer;
    } field[] = {
        /* the first job, and its picture's read before it */
        { engine, ENGINE, 1, 1 << 0 },
        { engine, ENGINE, 1, 1 << 20 },
        { engine, ENGINE, 1, 1u << 31 },
        { engine, ENGINE, 2, 1 << 2 },      /* a first convolution's */
        { engine, ENGINE, 2, 1 << 3 },
        { engine, ENGINE, 2, 1 << 4 },
        { engine, ENGINE, 2, 1 << 12 },
        { engine, ENGINE, 2, 1 << 24 },
        { engine, ENGINE, 4, 1 << 17 },
        { engine, ENGINE, 4, 1u << 31 },
        { engine, ENGINE, 5, 1 << 21 },
        { engine, ENGINE, 5, 1 << 22 },
        { engine, ENGINE, 6, 1 << 0 },
        { engine, ENGINE, 6, 1 << 5 },
        { engine, ENGINE, 6, 3 << 15 },     /* the stride, one way */
        { engine, ENGINE, 6, 1 << 20 },
        { engine, ENGINE, 6, 1 << 25 },
        { engine, ENGINE, 6, 1u << 31 },
        { engine, ENGINE, 7, 1 << 0 },
        { engine, ENGINE, 7, 1 << 14 },
        { rows, ENGINE, 8, 1 << 0 },
        { rows, ENGINE, 8, 1 << 5 },
        { rows, ENGINE, 8, 1 << 10 },
        { rows, ENGINE, 8, 1 << 19 },
        { engine, ENGINE, 8, 1 << 28 },
        { engine, ENGINE, 8, 1u << 31 },
        { count, ENGINE, 1, 1 << 23 },
        { half, ENGINE, 1, 1 << 12 },
        { half, ENGINE, 1, 1 << 17 },
        { half, ENGINE, 1, 1 << 22 },
        { "a picture's place in the engine", ENGINE, 3, 1 },
        { "the size of a job's plane", ENGINE, 4, 1 },
        { "a job that says it is another slice of the sum",
          ENGINE, 6, 1 << 30 },
        { "a write from another place in the engine",
          ENGINE, 7, 1 << 15 },
        { "a job's results of another width", ENGINE, 8, 3 << 29 },
        { "a job's results of another width", ENGINE, 8, 1 << 29 },
        { port, PORT_PICTURE, 0, 1 << 0 },
        { port, PORT_PICTURE, 0, 1 << 8 },
        { port, PORT_PICTURE, 0, 1 << 13 },
        { port, PORT_PICTURE, 0, 1 << 16 },
        { port, PORT_PICTURE, 0, 1 << 17 },
        { port, PORT_PICTURE, 0, 1 << 21 },
        { count, PORT_PICTURE, 0, 1 << 24 },
        { port, PORT_PICTURE, 1, 1 << 1 },
        { port, PORT_PICTURE, 1, 1 << 11 },
        { port, PORT_PICTURE, 1, 1 << 16 },     /* the picture's 7 */
        { port, PORT_PICTURE, 1, 1 << 19 },
        { port, PORT_PICTURE, 1, 1 << 27 },
        { port, PORT_PICTURE, 1, 1u << 31 },
        { port, PORT_PICTURE, 2, 1 << 29 },
        { "a picture's loops", PORT_PICTURE, 4, 1 << 20 },
        { "a picture's loops", PORT_PICTURE, 4, 1 << 25 },
        { count, PORT_PICTURE, 0, 1 << 23 },
        { port, PORT_PICTURE, 0, 1 << 22 },
        { port, PORT_PICTURE, 1, 1 << 0 },
        { port, PORT_PICTURE, 1, 1 << 4 },
        { port, PORT_INPUT, 0, 1 << 22 },
        { port, PORT_INPUT, 1, 1 << 0 },
        { port, PORT_INPUT, 1, 1 << 4 },
        { "a picture's tile", PORT_PICTURE, 1, 1 << 20 },
        { "a picture's tile", PORT_PICTURE, 1, 1 << 22 },
        { "a picture's place in the engine", PORT_PICTURE, 3, 16 },
        /* a convolution's, with and without an ADD, out of the scratch too */
        { port, PORT_RESULT, 0, 15 << 8 },
        { port, PORT_RESULT, 0, 13 << 8 },
        { port, PORT_RESULT, 0, 11 << 8 },
        { port, PORT_RESULT, 0, 1 << 18 },
        { port, PORT_RESULT, 0, 1 << 13 },
        { port, PORT_RESULT, 0, 1 << 22 },
        { port, PORT_RESULT, 1, 1 << 4 },
        { port, PORT_RESULT, 1, 1 << 12 },
        { port, PORT_RESULT, 1, 1 << 20 },
        { port, PORT_RESULT, 1, 1 << 28 },
        { count, PORT_RESULT, 0, 1 << 23 },
        { port, PORT_RESULT, 0, 1 << 12 },
        { port, PORT_RESULT, 1, 1 << 0 },
        { port, PORT_SUM, 0, 1 << 12 },
        { port, PORT_SUM, 1, 1 << 0 },
        { port, PORT_POOL, 0, 1 << 22 },
        { port, PORT_POOL, 1, 1 << 0 },
        { port, PORT_RESIZE, 0, 1 << 22 },
        { port, PORT_RESIZE, 1, 1 << 0 },
        { port, PORT_RESIZED, 0, 1 << 12 },
        { port, PORT_RESIZED, 1, 1 << 0 },
        { port, PORT_READ(0), 0, 1 << 22 },
        { port, PORT_READ(0), 1, 1 << 0 },
        { port, PORT_SUM, 0, 13 << 8 },
        { port, PORT_SUM, 0, 6 << 8 },
        { port, PORT_RESIZED, 0, 14 << 8 },
        { port, PORT_RESIZED, 0, 1 << 8 },
        /* a pool's is the first of this kind, then come the copies' */
        { port, PORT_WRITE(1), 0, 1 << 8 },
        { port, PORT_WRITE(1), 0, 4 << 8 },
        { port, PORT_WRITE(1), 0, 15 << 8 },
        { port, PORT_TABLE, 0, 1 << 16 },
        { port, PORT_TABLE, 0, 0x35 << 16 ^ 0x21 << 16 },
        { port, PORT_TABLE, 1, 1 << 4 },
        { table, PORT_TABLE, 1, 1 << 12 },
        { NULL, PORT_TABLE, 1, 1 << 11 },
        { port, PORT_WEIGHTS, 0, 0x35 << 16 ^ 0x21 << 16 },
        { port, PORT_WEIGHTS, 1, 1 << 0 },
        { port, PORT_WEIGHTS, 1, 1 << 10 },
        { port, PORT_WEIGHTS, 1, 1 << 16 },
        { table, PORT_WEIGHTS, 3, 1 << 20 },
        { port, PORT_WEIGHTS, 0, 1 << 22 },
        { port, PORT_OPERAND, 0, 1 << 19 },
        { port, PORT_OPERAND_N, 0, 1 << 22, true },
        { port, PORT_OPERAND_N, 1, 1 << 0, true },
        { port, PORT_OPERAND_N, 0, 1 << 19, true },
        /* the other units, in either compiler's form */
        { unit, UNIT_OPERAND, 0, 1 << 18 },
        { unit, UNIT_OPERAND, 1, 1 << 9 },
        { unit, UNIT_OPERAND, 2, 1 },
        { unit, UNIT_OPERAND, 3, 1 << 28 },
        { count, UNIT_OPERAND, 0, 1 << 23 },
        { step, UNIT_OPERAND, 1, 1 },
        { step, UNIT_OPERAND, 3, 1 << 27 },
        { unit, UNIT_OPERAND_N, 1, 1 << 18, true },
        { unit, UNIT_OPERAND_N, 0, 1 << 18, true },
        { unit, UNIT_OPERAND_N, 2, 1, true },
        { unit, UNIT_OPERAND_N, 3, 1 << 26, true },
        { count, UNIT_OPERAND_N, 0, 1 << 23, true },
        { step, UNIT_OPERAND_N, 1, 1 << 8, true },
        { step, UNIT_OPERAND_N, 3, 1 << 27, true },
        { unit, UNIT_SUM, 0, 1 << 16 },
        { unit, UNIT_SUM, 0, 1 << 22 },
        { unit, UNIT_SUM, 1, 1 << 16 },
        { unit, UNIT_SUM, 2, 1 << 25 },
        { unit, UNIT_SUM, 3, 1 },
        { unit, UNIT_SUM, 4, 1 },
        { sum, UNIT_SUM, 0, 1 << 17 },
        { count, UNIT_SUM, 0, 1 << 23 },
        { count, UNIT_SUM, 0, 1 << 25 },
        { step, UNIT_SUM, 1, 1 },
        { step, UNIT_SUM, 2, 1 << 23 },
        { step, UNIT_SUM, 2, 1 << 24 },
        { unit, UNIT_RESULT, 1, 1 << 16 },
        { unit, UNIT_RESULT, 1, 1u << 31 },
        { count, UNIT_RESULT, 0, 1 << 23 },
        { unit, UNIT_RESULT, 2, 1 },
        { unit, UNIT_RESULT, 3, 1 << 27 },
        { unit, UNIT_RESULT, 4, 1 },
        { step, UNIT_RESULT, 1, 1 },
        { step, UNIT_RESULT, 3, 1 << 28 },
        { unit, UNIT_POOL, 0, 1 << 16 },
        { unit, UNIT_POOL, 0, 1 << 22 },
        { unit, UNIT_POOL, 1, 1 },
        { unit, UNIT_POOL, 2, 1 },
        { unit, UNIT_POOL, 3, 1 },
        { pool, UNIT_POOL, 4, 1 },
        { pool, UNIT_POOL, 4, 1 << 16 },
        { pool, UNIT_POOL, 6, 1 },
        { pool, UNIT_POOL, 7, 1 },
        { unit, UNIT_POOL_N, 0, 1 << 22, true },
        { unit, UNIT_POOL_N, 1, 1 << 17, true },
        { unit, UNIT_POOL_N, 3, 1 << 16, true },
        { pool, UNIT_POOL_N, 2, 1, true },
        { unit, UNIT_RESIZE, 0, 1 << 16 },
        { unit, UNIT_RESIZE, 0, 1 << 22 },
        { unit, UNIT_RESIZE, 2, 1 },
        { unit, UNIT_RESIZE, 6, 1 },
        { port, UNIT_RESIZE, 0, 1 << 18 },
        { resize, UNIT_RESIZE, 1, 1 << 29 },
        { resize, UNIT_RESIZE, 5, 1 },
        { resize, UNIT_RESIZE, 5, 1 << 16 },
        { resize, UNIT_RESIZE, 9, 1 },
        { resize, UNIT_RESIZE, 8, 1 << 15 },
        { resize, UNIT_RESIZE, 8, 1 },
        { unit, UNIT_RESIZE_N, 0, 1 << 18, true },
        { unit, UNIT_RESIZE_N, 2, 1, true },
        { unit, UNIT_RESIZE_N, 6, 1, true },
        { unit, UNIT_TURN, 0, 1 << 22 },
        { count, UNIT_TURN, 0, 1 << 25 },
        { unit, UNIT_TURN, 2, 1 << 16 },
        { unit, UNIT_TURN, 3, 1 },
        { unit, UNIT_TURN, 3, 1 << 15 },
        { "a transpose of more or less than was read",
          UNIT_TURN, 3, 1 << 17 },
        /* two more codes, each with a bit that comes with it */
        { port, UNIT_RESIZE_N, 0, CODE_RESIZE, true },
        { unit, UNIT_RESIZE_N, 0, CODE_RESIZE | 1 << 22, true },
        { port, UNIT_TURN, 0, CODE_TURN },
        { unit, UNIT_TURN, 0, 0x00d3 ^ 0x01d3 },
        { unit, UNIT_TURN, 0, CODE_TURN | 1 << 22 },
        /* the lists of the engine's blocks, and the colours' six words */
        { blocks, 0x10170d80, 1, 0x0101 },
        { "a setup write's length", 0x10170d80, 0, 4 << 16 },
        { "a setup write's length", 0x10170d80, 0, 1 << 16 },
        { colour, 0x1017c008, 1, 1 },
        { colour, 0x1017c008, 3, 1 << 31 },
        { colour, 0x1017c008, 6, 1 << 16 },
        /* the layers' markers, and packets of other kinds */
        { kind, 0x78000201, 0, 1 << 8 },
        { kind, 0x78000201, 0, 1 << 18 },
        { NULL, 0x78000201, 0, 0x3e0f0 },
        { NULL, 0x78000201, 1, 5 },
        { NULL, 0x71300000, 0, 1 << 24 },
        { NULL, 0x71300000, 0, 1 << 25 },
        { kind, 0x71300000, 0, 3 << 24 },
        { kind, 0x71300000, 0, 0x71300000 ^ 0x50000000 },
        { kind, 0x71300000, 0, 0x71300000 ^ 0x30000000 },
        { kind, 0x71300000, 0, 0x71300000 ^ 0x00000001 },
        { kind, 0x71300000, 0, 0x71300000 ^ 0x60000000 },
        { kind, 0x71300000, 0, 0x71300000 ^ 0x48000000 },
        { kind, 0x71300000, 0, 0x71300000 ^ 0x18000000 },
        /* the word that opens it */
        { "a word that opens no packet", 0x71300000, -1, 4 },
        { "a word that opens no packet", 0x71300000, -1, 1u << 31 },
        { "a command that is not known", 0x71300000, -1, 2 },
    };
    Log log = log_new("-d unimp");
    QTestState *qts = ipu_start_args(log.args);
    uint8_t pic[MADE_PIC_SIZE];

    made_picture(pic, 1);
    for (int i = 0; i < ARRAY_SIZE(field); i++) {
        const char *why = field[i].why;
        Net *net = net_fields(pic, field[i].newer);
        int all = log_lines(&log, "sstar-ipu:") + !!why;
        int lines = why ? log_lines(&log, why) + 1 : 0;
        uint32_t *w;
        unsigned at = 0;

        PACKET(net, 0x71300000);
        w = (uint32_t *)net->w->data;
        while (!is_packet(w[at + 1], field[i].h)) {
            at += 1 + extract32(w[at], 4, 24);
            g_assert_cmpuint(at, <, net->w->len);
        }
        w[at + 1 + field[i].at] ^= field[i].flip;
        g_test_message("packet 0x%x word %d ^ 0x%x: %s", field[i].h,
                       field[i].at, field[i].flip, why ?: "runs");
        fill_made(qts);
        if (!i || field[i].newer != field[i - 1].newer) {
            put_made(qts, net, pic);
        } else {
            put_stream(qts, net);
        }
        run_job(qts);
        if (why) {
            check_made_untouched(qts);
            g_assert_cmpint(log_lines(&log, why), ==, lines);
        } else {
            check_made(qts, net);
        }
        g_assert_cmpint(log_lines(&log, "sstar-ipu:"), ==, all);
        net_free(net);
    }
    qtest_quit(qts);
    log_free(&log);
}

/*
 * Networks made at random with one bit changed, each refused by a check of its
 * own: the seed, the number of the packet, the word of it, and the bit
 */
static void test_ipu_flipped(void)
{
    static const struct {
        int seed, packet, word;
        uint32_t flip;
        const char *why;
    } bad[] = {
        { 1, 0, 1, 0x80000000, "a port that is not known" },
        { 1, 9, 2, 0x200, "a count of 0" },
        { 1, 9, 2, 0x2000000, "a weight port's direction or base" },
        { 1, 9, 4, 0x1, "a convolution's table" },
        { 1, 9, 4, 0x2, "a convolution's table" },
        { 1, 9, 6, 0x100, "a convolution's table" },
        { 1, 9, 6, 0x200, "a convolution's table" },
        { 1, 11, 4, 0x1, "a weight load's place or length" },
        { 1, 12, 2, 0x800000, "a read of an output" },
        { 1, 12, 3, 0x10, "the picture's size" },
        { 1, 12, 3, 0x2000000, "the picture's chroma" },
        { 1, 12, 5, 0x4000000, "a picture's tile" },
        { 1, 12, 5, 0x40000000, "the picture's pitch" },
        { 1, 12, 6, 0x20, "a picture's tile" },
        { 1, 13, 5, 0x10000, "a job's padding that is not that of its place" },
        { 1, 13, 5, 0x1000000,
          "a job's padding that is not that of its place" },
        { 1, 13, 6, 0x10, "a job's size" },
        { 1, 13, 8, 0x8000, "a write from another place in the engine" },
        { 1, 13, 8, 0x200000, "a write from another place in the engine" },
        { 1, 13, 10, 0x8000, "a clamp" },
        { 1, 14, 4, 0x2000, "a write from past the engine's blocks" },
        { 1, 14, 6, 0x8000, "too many runs" },
        { 1, 25, 2, 0x100, "a read past the engine's memory" },
        { 1, 27, 4, 0x2000, "a job whose input is not in the engine" },
        { 1, 27, 5, 0x1, "the size of a job's plane" },
        { 1, 27, 5, 0x10000, "an output tile that is not written" },
        { 1, 27, 5, 0x100000,
          "a job's padding that is not that of its place" },
        { 1, 27, 5, 0x10000000,
          "a job's padding that is not that of its place" },
        { 1, 27, 8, 0x8000, "a job's place for its output" },
        { 1, 45, 5, 0x10000, "a 1x1 kernel with padding" },
        { 1, 91, 3, 0x10, "an output of another size than its input's" },
        { 1, 94, 3, 0x20, "a convolution's input" },
        { 1, 133, 1, 0x1, "an operator that is not known" },
        { 1, 134, 2, 0x800000, "a write to the input" },
        { 2, 9, 4, 0x1, "a convolution's table" },
        { 2, 9, 4, 0x2, "a convolution's table" },
        { 2, 9, 6, 0x100, "a convolution's table" },
        { 2, 9, 6, 0x200, "a convolution's table" },
        { 2, 10, 2, 0x20, "a weight load in pieces" },
        { 2, 16, 2, 0x40, "a tile's channels" },
        { 2, 16, 3, 0x10, "a resize by other than 2" },
        { 2, 17, 4, 0x8, "a tile's size" },
        { 2, 19, 3, 0x10, "a resize of another tile's input" },
        { 3, 8, 4, 0x1, "a convolution's table" },
        { 3, 8, 4, 0x2, "a convolution's table" },
        { 3, 8, 6, 0x100, "a convolution's table" },
        { 3, 8, 6, 0x200, "a convolution's table" },
        { 3, 13, 5, 0x100000,
          "a job's padding that is not that of its place" },
        { 3, 13, 5, 0x10000000,
          "a job's padding that is not that of its place" },
        { 3, 17, 5, 0x10000, "a job's padding that is not that of its place" },
        { 3, 17, 6, 0x4, "a tile smaller than the kernel" },
        { 3, 27, 3, 0x1, "a picture of two pitches" },
        { 3, 28, 5, 0x1000000,
          "a job's padding that is not that of its place" },
        { 3, 30, 3, 0x2, "a job of another part of the picture" },
        { 3, 33, 3, 0x2, "a job of another part of the picture" },
        { 4, 8, 4, 0x1, "a convolution's table" },
        { 4, 8, 4, 0x2, "a convolution's table" },
        { 4, 8, 6, 0x100, "a convolution's table" },
        { 4, 8, 6, 0x200, "a convolution's table" },
        { 5, 8, 4, 0x1, "a convolution's table" },
        { 5, 8, 4, 0x2, "a convolution's table" },
        { 5, 8, 6, 0x100, "a convolution's table" },
        { 5, 8, 6, 0x200, "a convolution's table" },
        { 5, 14, 3, 0x2, "a job of another part of the picture" },
        { 5, 14, 3, 0x4, "a job of another part of the picture" },
        { 5, 110, 6, 0x1, "a job of more than its output needs" },
        { 5, 110, 6, 0x800, "a job of more than its output needs" },
        { 6, 8, 4, 0x1, "a convolution's table" },
        { 6, 8, 4, 0x2, "a convolution's table" },
        { 6, 8, 6, 0x100, "a convolution's table" },
        { 6, 8, 6, 0x200, "a convolution's table" },
        { 8, 17, 7, 0x10000, "a pool's kernel" },
        { 8, 17, 7, 0x20000, "a pool's output size" },
        { 8, 17, 8, 0x10000, "a pool's stride" },
        { 8, 18, 5, 0x1, "a pool's or a resize's channels" },
        { 8, 203, 7, 0x10000, "a pool of two kernels" },
        { 11, 17, 4, 0x1, "a tile of two shapes" },
        { 13, 37, 10, 0x80000000, "an ADD's operand" },
        { 14, 26, 3, 0x200000, "a sum of slices of two outputs" },
        { 14, 26, 8, 0x8000, "a job's place for its output" },
    };
    Log log = log_new("-d unimp");
    QTestState *qts = ipu_start_args(log.args);
    uint8_t pic[MADE_PIC_SIZE];
    Net *net = NULL;

    for (int i = 0; i < ARRAY_SIZE(bad); i++) {
        int lines = log_lines(&log, bad[i].why);
        uint32_t *w, at = 0;

        if (!i || bad[i].seed != bad[i - 1].seed) {
            made_picture(pic, bad[i].seed);
            net = net_random_new(bad[i].seed, pic, MADE_W, MADE_H,
                                 MADE_PITCH);
            put_made(qts, net, pic);
        }
        w = (uint32_t *)net->w->data;
        for (int k = 0; k < bad[i].packet; k++) {
            at += 1 + extract32(w[at], 4, 24);
        }
        g_test_message("%s: seed %d, packet %d, word %d", bad[i].why,
                       bad[i].seed, bad[i].packet, bad[i].word);
        w[at + bad[i].word] ^= bad[i].flip;
        fill_made(qts);
        put_stream(qts, net);
        run_job(qts);
        check_made_untouched(qts);
        g_assert_cmpint(log_lines(&log, bad[i].why), ==, lines + 1);
        w[at + bad[i].word] ^= bad[i].flip;
        if (i + 1 == ARRAY_SIZE(bad) || bad[i].seed != bad[i + 1].seed) {
            net_free(net);
        }
    }
    qtest_quit(qts);
    log_free(&log);
}

/* Every operator, in tiles, planes and slices */
static Net *net_tiles(const uint8_t *pic, bool newer)
{
    Net *net = net_new(1);
    Tens a = { .c = 16, .e = 1, .plane = true, .row_gap = 4 }, b = a;
    Tens c = { .c = 32, .e = 1, .plane = true, .row_gap = 4 };
    Tens d = c, e = c, f = c;
    Tens g = { .c = 8, .e = 2 };
    Conv rows = { .kernel = KERNEL_3X3, .stride = 1, .pad = 15, .hi = 255,
                  .rows = 3, .cols = 4 };
    Conv deep = rows, one = { .kernel = KERNEL_1X1, .stride = 1, .hi = 255,
                              .rows = 4, .slice = 16 };
    Conv sum = one, wide = one;

    net->newer = newer;
    made_first(net, pic, &a);
    deep.kernel = KERNEL_DEPTH;
    net_conv(net, &deep, &a, &b);
    net_conv(net, &rows, &b, &c);
    net_pool(net, &c, 3, 3, 0x01010101, &d);
    net_conv(net, &one, &d, &e);
    sum.add = &c;
    sum.slice = 0;
    sum.hi = newer ? 32767 : 255;
    sum.scale = newer ? (Add) ADD_THREE(20000, 9000, 15) :
                        (Add) ADD_SUM(20000, 9000);
    net_conv(net, &sum, &e, &f);
    tens_free(&d);
    d = (Tens) { .c = 32, .e = 1, .gap = 8 };
    net_resize(net, &f, 6, &d);
    wide.lo = -32767;
    wide.hi = 32767;
    wide.slice = 0;
    net_conv(net, &wide, &f, &g);
    net_copy_out(net, &g, 0, g.w * g.h % 8 == 0, false);
    net_copy_out(net, &d, 1, false, false);
    net_copy_out(net, &a, 2, false, false);
    tens_free(&a);
    tens_free(&b);
    tens_free(&c);
    tens_free(&d);
    tens_free(&e);
    tens_free(&f);
    tens_free(&g);
    return net;
}

typedef struct Packet {
    uint32_t at, words;
    int layer;
} Packet;

/* The packets that move or compute, each with the layer that it is in */
static GArray *net_packets(const Net *net)
{
    GArray *a = g_array_new(false, false, sizeof(Packet));
    const uint32_t *w = (const uint32_t *)net->w->data;
    int layer = 0;

    for (uint32_t at = 0; at < net->w->len;) {
        Packet p = { at, 1 + extract32(w[at], 4, 24), layer };
        uint32_t h = w[at + 1];

        if ((h & 0xfffc1f0f) == 0x78000201) {
            layer++;
        } else if (extract32(w[at], 0, 4) == 1 &&
                   (h >> 30 == 3 || h >> 27 == 0x10 || h == ENGINE)) {
            g_array_append_val(a, p);
        }
        at += p.words;
    }
    return a;
}

/* Run @net: whether it is refused, and if not, whether its outputs changed */
static void run_other(QTestState *qts, const Net *net, bool *refused,
                      bool *changed)
{
    *refused = true;
    *changed = false;
    fill_made(qts);
    put_stream(qts, net);
    run_job(qts);
    for (int i = 0; i < 3; i++) {
        uint32_t len = net->out[i]->len;
        g_autofree uint8_t *p = g_malloc(len);

        qtest_memread(qts, cpu(MADE_OUTPUT(i)), p, len);
        *refused &= all_fill(p, len);
        *changed |= memcmp(p, net->out[i]->data, len) != 0;
    }
}

/*
 * The addresses of two like packets of a layer exchanged, in the memory or in
 * the engine, or a packet left out: that is refused, or, where a copy or a
 * weight load can be meant so, gives other outputs
 */
static void test_ipu_exchange(void)
{
    Log log = log_new("-d unimp");
    QTestState *qts = ipu_start_args(log.args);
    uint8_t pic[MADE_PIC_SIZE];
    bool refused, changed;

    made_picture(pic, 1);
    for (int newer = 0; newer < 2; newer++) {
        Net *net = net_tiles(pic, newer);
        g_autoptr(GArray) list = net_packets(net);
        const Packet *p = (const Packet *)list->data;
        uint32_t *w = (uint32_t *)net->w->data;

        put_made(qts, net, pic);
        run_other(qts, net, &refused, &changed);
        g_assert_false(refused || changed);
        for (int i = 0; i < list->len; i++) {
            g_autofree uint32_t *was = g_memdup2(w + p[i].at, p[i].words * 4);
            uint32_t h = was[1];

            /* a packet of the same length that sets nothing */
            for (int k = 1; k < p[i].words; k++) {
                w[p[i].at + k] = 0;
            }
            w[p[i].at + 1] = 0x71300000;
            w[p[i].at] = 0xf0000011;
            for (int k = 2; k + 1 < p[i].words; k += 2) {
                w[p[i].at + k] = 0xf0000011;
                w[p[i].at + k + 1] = 0x71300000;
            }
            if (p[i].words % 2) {
                w[p[i].at + p[i].words - 3] = 0xf0000021;
                w[p[i].at + p[i].words - 2] = 0x10030000;
                w[p[i].at + p[i].words - 1] = 0;
            }
            run_other(qts, net, &refused, &changed);
            if (!refused && !changed) {
                g_error("packet %d, 0x%08x, left out: not seen", i, h);
            }
            memcpy(w + p[i].at, was, p[i].words * 4);
            run_other(qts, net, &refused, &changed);
            g_assert_false(refused || changed);

            for (int j = i + 1; j < list->len && p[j].layer == p[i].layer;
                 j++) {
                if (w[p[j].at + 1] != h || h >> 30 != 3) {
                    continue;
                }
                for (int r = 3; r <= 4; r++) {
                    uint32_t *x = &w[p[i].at + r], *y = &w[p[j].at + r];
                    uint32_t a = *x, b = *y;

                    if (a == b) {
                        continue;
                    }
                    *x = b;
                    *y = a;
                    run_other(qts, net, &refused, &changed);
                    if (!refused && !changed) {
                        g_error("packets %d and %d, 0x%08x, word %d "
                                "exchanged: not seen", i, j, h, r);
                    }
                    *x = a;
                    *y = b;
                }
            }
        }
        run_other(qts, net, &refused, &changed);
        g_assert_false(refused || changed);
        net_free(net);
    }
    /* each refusal is for what was done, not for a stream in pieces */
    g_assert_cmpint(log_lines(&log, "a word that opens no packet"), ==, 0);
    g_assert_cmpint(log_reasons(&log), >, 10);
    qtest_quit(qts);
    log_free(&log);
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

/*
 * A drop and a reset that find the worker in the middle of its work: it
 * stops there, and the next job is right. @make's layer takes long to
 * @what, and is the last; the first round comes @from us after the start, and
 * each a little later than the one before, until the job is done by then
 */
static void drop_at_work(const char *what, void (*make)(Net *, bool),
                         const char *stopped, int from, int step)
{
    Log log = log_new("-trace sstar_ipu_*");
    QTestState *qts = ipu_start_args(log.args);
    uint8_t pic[MADE_PIC_SIZE];
    int seen[2] = { }, late = 0, us = from;
    Net *net;

    made_picture(pic, 1);
    net = net_with(pic, make, false);
    put_job(qts, 0);
    run_job(qts);
    if (!log_lines(&log, "job started")) {
        g_test_skip("no trace in the log");
        goto out;
    }
    for (int i = 0; i < 100 && (seen[0] < 5 || seen[1] < 5); i++) {
        int reset = i & 1, n = log_lines(&log, stopped);
        int computed = log_lines(&log, "computed 1 in");

        put_made(qts, net, pic);
        fill_made(qts);
        start(qts);
        qtest_clock_step(qts, DELAY_NS);
        g_usleep(us);
        us += reset ? step + us / 16 : 0;
        if (qtest_readl(qts, IPU_DONE)) {
            qtest_writel(qts, IPU_CLEAR, 1);
            us = from;
            continue;
        }
        if (reset) {
            qtest_system_reset(qts);
            irq_setup(qts);
        } else {
            qtest_writel(qts, IPU_DROP, 1);
        }
        /* the other network's job waits for the worker */
        put_job(qts, 0);
        run_job(qts);
        check_outputs(qts, 0);
        check_made_untouched(qts);
        g_assert_cmphex(qtest_readl(qts, IPU_DONE), ==, 0);
        seen[reset] += log_lines(&log, stopped) - n;
        /* that of the other network, and one that did not stop */
        late += log_lines(&log, "computed 1 in") - computed - 1;
    }
    g_test_message("%s: stopped by a drop %d, by a reset %d, not stopped %d",
                   what, seen[0], seen[1], late);
    g_assert_cmpint(late * 2, <, seen[0] + seen[1]);
    g_assert_cmpint(seen[0], >, 0);
    g_assert_cmpint(seen[1], >, 0);
out:
    net_free(net);
    qtest_quit(qts);
    log_free(&log);
}

static void test_ipu_drop_reading(void)
{
    drop_at_work("read", make_runs, "read 0:", 10000, 2000);
}

static void test_ipu_drop_running(void)
{
    drop_at_work("compute", make_work, "computed 0 in", 10000, 2000);
}

static void test_ipu_drop_depthwise(void)
{
    drop_at_work("compute", make_depth_work, "computed 0 in", 1000, 200);
}

/* A machine reset: no done, no output, and the next job runs */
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
    uint8_t pic[MADE_PIC_SIZE], got[0x100];
    Net *net;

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

    /* A network that is known and takes long: the result comes in the stop */
    made_picture(pic, 1);
    net = net_with(pic, make_work, false);
    put_made(qts, net, pic);
    run_job(qts);
    fill_made(qts);
    start(qts);
    qtest_clock_step(qts, DELAY_NS);
    qtest_qmp_assert_success(qts, "{ 'execute': 'stop' }");
    g_usleep(500000);
    g_assert_cmphex(qtest_readl(qts, IPU_DONE), ==, 0);
    check_made_untouched(qts);
    qtest_qmp_assert_success(qts, "{ 'execute': 'cont' }");
    wait_done(qts);
    qtest_memread(qts, cpu(MADE_OUTPUT(1)), got, sizeof(got));
    g_assert_cmpmem(got, sizeof(got), net->out[1]->data, sizeof(got));
    net_free(net);
    qtest_quit(qts);
}

/*
 * A broken network whose reading ends while the machine is stopped: nobody
 * looks at what came of it before the machine goes on, and then one line says
 * what is wrong with it
 */
static void test_ipu_refused_stopped(void)
{
    Log log = log_new("-d unimp -trace sstar_ipu_net");
    QTestState *qts = ipu_start_args(log.args);
    uint8_t pic[MADE_PIC_SIZE];
    bool stopped = false;
    Net *net;

    made_picture(pic, 1);
    /* one that takes long to read, with its fault at the end */
    net = net_with(pic, make_runs, false);
    PACKET(net, 0x50000000);
    for (int i = 0; i < 50 && !stopped; i++) {
        int lines, reads;

        /* a job of another network in between, so that this one is read */
        put_job(qts, 0);
        run_job(qts);
        lines = log_lines(&log, "sstar-ipu:");
        reads = log_lines(&log, "sstar_ipu_net");
        put_made(qts, net, pic);
        fill_made(qts);
        start(qts);
        qtest_qmp_assert_success(qts, "{ 'execute': 'stop' }");
        /* there is no trace in some builds' logs */
        for (int ms = 0; ms < (reads ? 30000 : 500) &&
             log_lines(&log, "sstar_ipu_net") == reads; ms += 10) {
            g_usleep(10000);
        }
        /* on a busy host the reading can end before the stop comes */
        stopped = log_lines(&log, "sstar-ipu:") == lines;
        qtest_qmp_assert_success(qts, "{ 'execute': 'cont' }");
        qtest_clock_step(qts, DELAY_NS);
        wait_done(qts);
        g_assert_cmpint(log_lines(&log, "sstar-ipu:"), ==, lines + 1);
        check_made_untouched(qts);
    }
    g_assert_true(stopped);
    g_assert_cmpint(log_lines(&log, "a packet of a kind that is not known"),
                    ==, log_lines(&log, "sstar-ipu:"));
    net_free(net);
    qtest_quit(qts);
    log_free(&log);
}

/*
 * While the machine is stopped its DRAM is not read either: a picture that
 * comes then is the one that counts, for a job started then, and for one
 * whose network, which takes long to read, was read then
 */
static void test_ipu_stop_read(void)
{
    QTestState *qts = ipu_start();
    uint8_t pic[MADE_PIC_SIZE], old[MADE_PIC_SIZE];
    Net *net;

    made_picture(old, 2);
    made_picture(pic, 1);
    net = net_with(pic, make_runs, false);
    for (int stopped = 0; stopped < 2; stopped++) {
        uint8_t got[0x100];

        /* a job of another network in between, so that this one is read */
        put_job(qts, 0);
        run_job(qts);
        put_made(qts, net, old);
        fill_made(qts);
        if (stopped) {
            qtest_qmp_assert_success(qts, "{ 'execute': 'stop' }");
        }
        qtest_writel(qts, IPU_START, 1);
        if (!stopped) {
            qtest_qmp_assert_success(qts, "{ 'execute': 'stop' }");
        }
        g_usleep(300000);
        put_made(qts, net, pic);
        qtest_qmp_assert_success(qts, "{ 'execute': 'cont' }");
        qtest_clock_step(qts, DELAY_NS);
        wait_done(qts);
        qtest_memread(qts, cpu(MADE_OUTPUT(1)), got, sizeof(got));
        g_assert_cmpmem(got, sizeof(got), net->out[1]->data, sizeof(got));
    }
    net_free(net);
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
    qtest_add_func("/sigmastar-i6c/ipu/made", test_ipu_made);
    qtest_add_func("/sigmastar-i6c/ipu/pages", test_ipu_pages);
    qtest_add_func("/sigmastar-i6c/ipu/scratch", test_ipu_scratch);
    qtest_add_func("/sigmastar-i6c/ipu/pool", test_ipu_pool);
    qtest_add_func("/sigmastar-i6c/ipu/past", test_ipu_past);
    qtest_add_func("/sigmastar-i6c/ipu/planes", test_ipu_planes);
    qtest_add_func("/sigmastar-i6c/ipu/add", test_ipu_add);
    qtest_add_func("/sigmastar-i6c/ipu/random", test_ipu_random);
    qtest_add_func("/sigmastar-i6c/ipu/hostile", test_ipu_hostile);
    qtest_add_func("/sigmastar-i6c/ipu/flipped", test_ipu_flipped);
    qtest_add_func("/sigmastar-i6c/ipu/exchange", test_ipu_exchange);
    qtest_add_func("/sigmastar-i6c/ipu/codes", test_ipu_codes);
    qtest_add_func("/sigmastar-i6c/ipu/fields", test_ipu_fields);
    qtest_add_func("/sigmastar-i6c/ipu/drop_reading", test_ipu_drop_reading);
    qtest_add_func("/sigmastar-i6c/ipu/drop_running", test_ipu_drop_running);
    qtest_add_func("/sigmastar-i6c/ipu/drop_depthwise",
                   test_ipu_drop_depthwise);
    qtest_add_func("/sigmastar-i6c/ipu/reset", test_ipu_reset);
    qtest_add_func("/sigmastar-i6c/ipu/stop", test_ipu_stop);
    qtest_add_func("/sigmastar-i6c/ipu/refused_stopped",
                   test_ipu_refused_stopped);
    qtest_add_func("/sigmastar-i6c/ipu/stop_read", test_ipu_stop_read);
    qtest_add_func("/sigmastar-i6c/ipu/loadvm", test_ipu_loadvm);
    qtest_add_func("/sigmastar-i6c/ipu/migrate", test_ipu_migrate);
    return g_test_run();
}
