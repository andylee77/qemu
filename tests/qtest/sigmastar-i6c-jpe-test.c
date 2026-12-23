/*
 * QTest testcase for the SigmaStar Infinity6C's JPEG encoder (JPE)
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

/*
 * The JPE's registers at bank 0x1232 (main intc IRQ 29), with the MIU MMU
 * off (MIU addresses are the DRAM's offsets). A 64x32 NV12 picture with
 * its quantisation tables in memory is coded into an output buffer: the
 * scan and EOI from OUT_START on, the bytes before it left alone; at the
 * end reg 0x00 bit 0 clears, IRQ_STATUS bit 0 raises the interrupt until
 * it is cleared, regs 0x63-0x68 hold OUT_START, the last 16-byte unit and
 * the byte count, and the result record at reg 0x60's address holds 0x07
 * over the status, the start, the end, the count twice, and three words of
 * 0. 4:2:2 and 4:2:0
 * scans of a picture whose chroma varies by row differ. An output buffer
 * too small gets nothing and status bit 4. The buffer is the one given at
 * the start. A reset drops the picture in progress, and the one started
 * after it is coded, with one of them at work at a time. A CMDQ job
 * waiting on JPE0_TRIG (group B slot 0) goes on when the picture is done.
 */

#include "qemu/osdep.h"
#include "libqtest.h"
#include "sigmastar-i6c-migrate.h"

#define RIU                 0x1F000000
#define REG(bank, r)        (RIU + (bank) * 0x200 + (r) * 4)
#define FIELD(bank, r)      ((bank) * 0x80 + (r))
#define INTC_IRQ_MASK(k)    REG(0x1009, 0x54 + (k) / 16)
#define SPI_IRQ(k)          (32 + (k))
#define JPE_LINE            29

#define JPE_BANK            0x1232
#define JPE(r)              REG(JPE_BANK, (r))
#define CTRL                0x00
#define WIDTH               0x01
#define HEIGHT              0x02
#define MODE                0x03
#define IN_Y                0x08
#define IN_C                0x0a
#define Y_PITCH             0x0c
#define C_PITCH             0x0d
#define IRQ_MASK            0x20
#define IRQ_CLR             0x21
#define IRQ_STATUS          0x22
#define IRQ_MASK2           0x28
#define IRQ_CLR2            0x29
#define QTABLE              0x40
#define OUT_ROOM            0x49
#define OUTBUF_CTRL         0x50
#define OUT_START           0x51
#define OUT_END             0x53
#define RECORD              0x60
#define RES_START           0x63
#define RES_END             0x65
#define RES_COUNT           0x67

#define DONE                0x0001
#define OFLOW               0x0010

#define DRAM                0x20000000
#define SRC                 0x00400000
#define TABLES              0x00500000
#define REC                 0x00500100
#define OUT                 0x00600000
#define ROOM                0x280
#define OUT_SIZE            0x10000
#define W                   64
#define H                   32

/* CMDQ engine 4 (group B), its trigger bus slot 0 on JPE0_TRIG */
#define CMDQ4(r)            REG(0x1126, (r))
#define RING_MIU            0x00100000
#define RING_SIZE           0x1000
#define WRITE(f, v, keep)   (0x10000000ULL << 32 | (uint64_t)(f) << 32 | \
                             (uint32_t)(v) << 16 | (keep))
#define WAIT(slots)         (0x20000000ULL << 32 | (~(slots) & 0xffff))
#define NOP                 0ULL
#define DUMMY               0x78
#define JPE0_TRIG           12

static void set_addr(QTestState *qts, int reg, uint64_t a)
{
    qtest_writew(qts, JPE(reg), a >> 4 & 0xffff);
    qtest_writew(qts, JPE(reg + 1), a >> 20);
}

static uint32_t get32(QTestState *qts, int reg)
{
    return qtest_readw(qts, JPE(reg)) |
           (uint32_t)qtest_readw(qts, JPE(reg + 1)) << 16;
}

static QTestState *jpe_start(void)
{
    QTestState *qts = qtest_init("-machine ssc377d");
    uint8_t qt[0x100];

    qtest_irq_intercept_in(qts, "/machine/gic");
    qtest_writew(qts, INTC_IRQ_MASK(JPE_LINE),
                 0xffff & ~(1 << (JPE_LINE % 16)));

    /* The source: a ramp in luma, chroma changing by row */
    for (int y = 0; y < H; y++) {
        uint8_t row[W];

        for (int x = 0; x < W; x++) {
            row[x] = 16 + x * 2 + y;
        }
        qtest_memwrite(qts, DRAM + SRC + y * W, row, W);
    }
    for (int y = 0; y < H / 2; y++) {
        qtest_memset(qts, DRAM + SRC + W * H + y * W, 64 + y * 8, W);
    }
    /* The tables: luma then chroma, zigzag order */
    for (int i = 0; i < sizeof(qt); i++) {
        qt[i] = i < 64 ? 4 + i / 4 : 8 + (i - 64) / 4;
    }
    qtest_memwrite(qts, DRAM + TABLES, qt, sizeof(qt));

    qtest_memset(qts, DRAM + OUT, 0xaa, OUT_SIZE);
    qtest_writew(qts, JPE(WIDTH), W);
    qtest_writew(qts, JPE(HEIGHT), H);
    set_addr(qts, IN_Y, SRC);
    set_addr(qts, IN_C, SRC + W * H);
    qtest_writew(qts, JPE(Y_PITCH), W / 16);
    qtest_writew(qts, JPE(C_PITCH), W / 16);
    qtest_writew(qts, JPE(IRQ_MASK), 0);
    qtest_writew(qts, JPE(IRQ_MASK2), 0x3e);
    qtest_writew(qts, JPE(QTABLE), 1);
    set_addr(qts, QTABLE + 1, TABLES);
    qtest_writew(qts, JPE(OUT_ROOM), ROOM);
    qtest_writew(qts, JPE(OUTBUF_CTRL), 1);
    set_addr(qts, OUT_START, OUT + ROOM);
    set_addr(qts, OUT_END, OUT + OUT_SIZE - 16);
    qtest_writew(qts, JPE(RECORD), 1);
    set_addr(qts, RECORD + 1, REC);
    return qts;
}

/* The reset pulse, the interrupt state cleared, then the start */
static void fire(QTestState *qts, uint16_t mode)
{
    qtest_writew(qts, JPE(IRQ_CLR), 0x1f);
    qtest_writew(qts, JPE(IRQ_CLR2), 0x1f);
    qtest_writew(qts, JPE(MODE), mode);
    qtest_writew(qts, JPE(CTRL), 0x0000);
    qtest_writew(qts, JPE(CTRL), 0x0002);
    qtest_writew(qts, JPE(CTRL), 0x0003);
}

/* Wait for the picture's end; the status, 0 if none comes */
static uint16_t wait_end(QTestState *qts)
{
    for (int i = 0; i < 2000; i++) {
        uint16_t st = qtest_readw(qts, JPE(IRQ_STATUS));

        if (st) {
            return st;
        }
        g_usleep(5000);
    }
    return 0;
}

/* The picture's bytes: no marker but stuffing inside, EOI at the end */
static uint32_t check_scan(QTestState *qts)
{
    uint32_t len = get32(qts, RES_COUNT);
    g_autofree uint8_t *b = g_malloc(len);
    uint8_t room[ROOM];

    g_assert_cmpuint(len, >, 2);
    g_assert_cmpuint(len, <, OUT_SIZE - ROOM);
    qtest_memread(qts, DRAM + OUT + ROOM, b, len);
    for (uint32_t i = 0; i + 2 < len; i++) {
        if (b[i] == 0xff) {
            g_assert_cmphex(b[i + 1], ==, 0);
        }
    }
    g_assert_cmphex(b[len - 2], ==, 0xff);
    g_assert_cmphex(b[len - 1], ==, 0xd9);
    g_assert_cmphex(qtest_readb(qts, DRAM + OUT + ROOM + len), ==, 0xaa);
    qtest_memread(qts, DRAM + OUT, room, ROOM);
    for (int i = 0; i < ROOM; i++) {
        g_assert_cmphex(room[i], ==, 0xaa);
    }
    return len;
}

static void test_regs(void)
{
    QTestState *qts = qtest_init("-machine ssc377d");

    qtest_writew(qts, JPE(0x45), 0x1234);
    g_assert_cmphex(qtest_readw(qts, JPE(0x45)), ==, 0x1234);
    qtest_writew(qts, JPE(IRQ_CLR), 0x1f);
    g_assert_cmphex(qtest_readw(qts, JPE(IRQ_CLR)), ==, 0);
    g_assert_cmphex(qtest_readw(qts, JPE(IRQ_STATUS)), ==, 0);
    /* Out of reset, not started */
    qtest_writew(qts, JPE(CTRL), 0x00f2);
    g_assert_cmphex(qtest_readw(qts, JPE(CTRL)), ==, 0x00f2);
    qtest_quit(qts);
}

static void test_picture(void)
{
    QTestState *qts = jpe_start();
    uint32_t len, rec[8];

    qtest_memset(qts, DRAM + REC, 0xff, sizeof(rec));
    fire(qts, 0x0010);
    g_assert_cmphex(wait_end(qts), ==, DONE);
    g_assert_true(qtest_get_irq(qts, SPI_IRQ(JPE_LINE)));
    g_assert_cmphex(qtest_readw(qts, JPE(CTRL)), ==, 0x0002);

    len = check_scan(qts);
    g_assert_cmphex(get32(qts, RES_START), ==, (OUT + ROOM) >> 4);
    g_assert_cmphex(get32(qts, RES_END), ==, (OUT + ROOM + len - 1) >> 4);

    for (int i = 0; i < ARRAY_SIZE(rec); i++) {
        rec[i] = qtest_readl(qts, DRAM + REC + i * 4);
    }
    g_assert_cmphex(rec[0], ==, 0x07000000 | DONE);
    g_assert_cmphex(rec[1], ==, (OUT + ROOM) >> 4);
    g_assert_cmphex(rec[2], ==, (OUT + ROOM + len - 1) >> 4);
    g_assert_cmpuint(rec[3], ==, len);
    g_assert_cmpuint(rec[4], ==, len);
    g_assert_cmphex(rec[5], ==, 0);
    g_assert_cmphex(rec[6], ==, 0);
    g_assert_cmphex(rec[7], ==, 0);

    /* Masked, then cleared */
    qtest_writew(qts, JPE(IRQ_MASK), 0x3f);
    g_assert_false(qtest_get_irq(qts, SPI_IRQ(JPE_LINE)));
    qtest_writew(qts, JPE(IRQ_MASK), 0);
    g_assert_true(qtest_get_irq(qts, SPI_IRQ(JPE_LINE)));
    qtest_writew(qts, JPE(IRQ_CLR), DONE);
    g_assert_cmphex(qtest_readw(qts, JPE(IRQ_STATUS)), ==, 0);
    g_assert_false(qtest_get_irq(qts, SPI_IRQ(JPE_LINE)));
    qtest_quit(qts);
}

static void test_sampling(void)
{
    QTestState *qts = jpe_start();
    uint32_t len422, len420;

    fire(qts, 0x0010);
    g_assert_cmphex(wait_end(qts), ==, DONE);
    len422 = check_scan(qts);

    qtest_memset(qts, DRAM + OUT, 0xaa, OUT_SIZE);
    fire(qts, 0x0000);
    g_assert_cmphex(wait_end(qts), ==, DONE);
    len420 = check_scan(qts);
    /* twice the chroma blocks */
    g_assert_cmpuint(len422, >, len420);
    qtest_quit(qts);
}

/* Code what the registers give; the scan is @out */
static uint32_t scan(QTestState *qts, uint16_t mode, uint16_t start,
                     uint8_t *out, uint32_t max)
{
    uint32_t len;

    qtest_memset(qts, DRAM + OUT, 0xaa, OUT_SIZE);
    qtest_writew(qts, JPE(IRQ_CLR), 0x1f);
    qtest_writew(qts, JPE(MODE), mode);
    qtest_writew(qts, JPE(CTRL), 0x0002);
    qtest_writew(qts, JPE(CTRL), start);
    g_assert_cmphex(wait_end(qts), ==, DONE);
    len = check_scan(qts);
    g_assert_cmpuint(len, <=, max);
    qtest_memread(qts, DRAM + OUT + ROOM, out, len);
    return len;
}

/* NV21 is NV12 with each chroma pair the other way round */
static void test_nv21(void)
{
    QTestState *qts = jpe_start();
    uint8_t want[8192], got[8192];

    for (int mode = 0; mode <= 0x10; mode += 0x10) {
        uint32_t len, n;

        for (int vu = 0; vu < 2; vu++) {
            for (int y = 0; y < H / 2; y++) {
                uint8_t row[W];

                for (int x = 0; x < W; x += 2) {
                    row[x + vu] = 40 + 2 * x + y;
                    row[x + !vu] = 200 - x - 4 * y;
                }
                qtest_memwrite(qts, DRAM + SRC + W * H + y * W, row, W);
            }
            if (!vu) {
                len = scan(qts, mode, 0x0003, want, sizeof(want));
                n = scan(qts, mode, 0x000b, got, sizeof(got));
                g_assert_false(n == len && !memcmp(got, want, len));
            } else {
                n = scan(qts, mode, 0x000b, got, sizeof(got));
                g_assert_cmpmem(got, n, want, len);
            }
        }
    }
    qtest_quit(qts);
}

/*
 * The tables are in zigzag order: of a picture with one frequency across,
 * the second, whose coefficient is under half of 255, a step of 1 at
 * zigzag place 5 keeps it, and at 2, which that is in natural order, not
 */
static void test_table_order(void)
{
    static const uint8_t wave[8] = { 140, 133, 123, 116, 116, 123, 133, 140 };
    QTestState *qts = jpe_start();
    uint8_t row[W], flat[8192], got[8192], qt[128];
    uint32_t len, n;

    qtest_memset(qts, DRAM + SRC, 128, W * H * 3 / 2);
    memset(qt, 255, sizeof(qt));
    qtest_memwrite(qts, DRAM + TABLES, qt, sizeof(qt));
    len = scan(qts, 0, 0x0003, flat, sizeof(flat));

    for (int x = 0; x < W; x++) {
        row[x] = wave[x % 8];
    }
    for (int y = 0; y < H; y++) {
        qtest_memwrite(qts, DRAM + SRC + y * W, row, W);
    }
    for (int k = 1; k < 64; k++) {
        qt[k] = 1;
        qtest_memwrite(qts, DRAM + TABLES, qt, sizeof(qt));
        qt[k] = 255;
        n = scan(qts, 0, 0x0003, got, sizeof(got));
        if (k == 5) {
            g_assert_cmpuint(n, >, len);
        } else {
            g_assert_cmpmem(got, n, flat, len);
        }
    }
    qtest_quit(qts);
}

/*
 * Coding 4:2:2, a chroma row serves two luma rows: with the chroma changing
 * every 4 rows each 8 lines of the picture have one of their own. The scan
 * of the first 8 is that of a picture all of the first chroma, and each
 * shorter picture's scan is the start of a longer one's
 */
static void test_422_rows(void)
{
    QTestState *qts = jpe_start();
    uint8_t s[5][8192], one[8192];
    uint32_t len[5], n;

    qtest_memset(qts, DRAM + SRC, 128, W * H);
    qtest_memset(qts, DRAM + SRC + W * H, 40, W * H / 2);
    for (int k = 1; k <= 4; k++) {
        qtest_writew(qts, JPE(HEIGHT), 8 * k);
        n = scan(qts, 0x0010, 0x0003, one, sizeof(one));
        qtest_memset(qts, DRAM + SRC + W * (H + 4 * (k - 1)), 40 * k, 4 * W);
        len[k] = scan(qts, 0x0010, 0x0003, s[k], sizeof(s[k]));
        if (k == 1) {
            g_assert_cmpmem(s[k], len[k], one, n);
        } else {
            g_assert_false(len[k] == n && !memcmp(s[k], one, n));
            /* but for the last byte's padding and the EOI */
            g_assert_cmpuint(len[k], >, len[k - 1]);
            g_assert_cmpint(memcmp(s[k], s[k - 1], len[k - 1] - 3), ==, 0);
        }
    }
    qtest_quit(qts);
}

static void test_overflow(void)
{
    QTestState *qts = jpe_start();

    /* After one that fits, whose results are not this one's */
    fire(qts, 0x0010);
    g_assert_cmphex(wait_end(qts), ==, DONE);
    set_addr(qts, OUT_START, OUT + ROOM + 0x4000);
    set_addr(qts, OUT_END, OUT + ROOM + 0x4000);
    fire(qts, 0x0010);
    g_assert_cmphex(wait_end(qts), ==, OFLOW);
    g_assert_true(qtest_get_irq(qts, SPI_IRQ(JPE_LINE)));
    g_assert_cmphex(qtest_readb(qts, DRAM + OUT + ROOM + 0x4000), ==, 0xaa);
    g_assert_cmphex(get32(qts, RES_START), ==, (OUT + ROOM + 0x4000) >> 4);
    g_assert_cmphex(get32(qts, RES_END), ==, (OUT + ROOM + 0x4000) >> 4);
    g_assert_cmpuint(get32(qts, RES_COUNT), ==, 0);
    g_assert_cmphex(qtest_readl(qts, DRAM + REC), ==, 0x07000000 | OFLOW);
    g_assert_cmphex(qtest_readl(qts, DRAM + REC + 4), ==,
                    (OUT + ROOM + 0x4000) >> 4);
    g_assert_cmpuint(qtest_readl(qts, DRAM + REC + 12), ==, 0);
    qtest_quit(qts);
}

/* The MIU MMU: entry @n of the window at MIU 0x40000000 is @page */
#define MMU(r)              REG(0x1659, (r))
#define WINDOW              0x40000000
#define PAGE                0x8000
#define FAR_SRC             0x01000000
#define FAR_PITCH           0x2000      /* four rows a page */

static void mmu_map(QTestState *qts, int n, uint16_t page)
{
    qtest_writew(qts, MMU(0x02), 0x8000 | n);
    qtest_writew(qts, MMU(0x03), page);
    qtest_writew(qts, MMU(0x0a), 3);
}

/*
 * The scan of a picture whose rows lie FAR_PITCH apart through the window,
 * the first across a page's end, with every second page mapped (@holes),
 * or all of them on a source of 0 where the others would be
 */
static uint32_t far_scan(bool holes, uint8_t *out, uint32_t max)
{
    QTestState *qts = jpe_start();
    uint32_t at = PAGE - W / 2, len;

    qtest_writew(qts, MMU(0x00), 0x0010);
    for (int n = 0; n < 16; n++) {
        if (!(n & 1) || !holes) {
            mmu_map(qts, n, (FAR_SRC / PAGE) + n);
        }
    }
    qtest_writew(qts, MMU(0x05), WINDOW / PAGE / 4096);
    qtest_writew(qts, MMU(0x00), 0x0001);
    for (int y = 0; y < H + H / 2; y++) {
        uint8_t row[W];

        for (int x = 0; x < W; x++) {
            uint32_t a = at + y * FAR_PITCH + x;

            row[x] = (a / PAGE) & 1 ? (holes ? 0xee : 0) : 40 + 3 * x + y;
        }
        qtest_memwrite(qts, DRAM + FAR_SRC + at + y * FAR_PITCH, row, W);
    }
    set_addr(qts, IN_Y, WINDOW + at);
    set_addr(qts, IN_C, WINDOW + at + H * FAR_PITCH);
    qtest_writew(qts, JPE(Y_PITCH), FAR_PITCH / 16);
    qtest_writew(qts, JPE(C_PITCH), FAR_PITCH / 16);
    fire(qts, 0);
    g_assert_cmphex(wait_end(qts), ==, DONE);
    g_assert_cmphex(qtest_readw(qts, MMU(0x09)), ==, holes ? 0x100 : 0);
    len = check_scan(qts);
    g_assert_cmpuint(len, <=, max);
    qtest_memread(qts, DRAM + OUT + ROOM, out, len);
    qtest_quit(qts);
    return len;
}

/* A source on pages that lead nowhere in part reads 0 there */
static void test_unmapped(void)
{
    uint8_t got[8192], want[8192];
    uint32_t n = far_scan(true, got, sizeof(got));
    uint32_t len = far_scan(false, want, sizeof(want));

    g_assert_cmpmem(got, n, want, len);
}

/* A picture of noise, which keeps the JPE busy for a while */
#define BIG                 2048
#define BIG_SRC             0x02000000
#define BIG_OUT             0x03000000
#define BIG_OUT_SIZE        0x01000000

static QTestState *jpe_start_big(void)
{
    QTestState *qts = jpe_start();
    size_t n = BIG * BIG * 3 / 2;
    g_autofree uint8_t *noise = g_malloc(n);
    GRand *rand = g_rand_new_with_seed(1);

    for (size_t i = 0; i < n; i++) {
        noise[i] = g_rand_int(rand) >> 24;
    }
    g_rand_free(rand);
    qtest_bufwrite(qts, DRAM + BIG_SRC, noise, n);
    qtest_writew(qts, JPE(WIDTH), BIG);
    qtest_writew(qts, JPE(HEIGHT), BIG);
    set_addr(qts, IN_Y, BIG_SRC);
    set_addr(qts, IN_C, BIG_SRC + BIG * BIG);
    qtest_writew(qts, JPE(Y_PITCH), BIG / 16);
    qtest_writew(qts, JPE(C_PITCH), BIG / 16);
    set_addr(qts, OUT_START, BIG_OUT);
    set_addr(qts, OUT_END, BIG_OUT + BIG_OUT_SIZE - 16);
    return qts;
}

/* The output buffer is the one the registers gave at the start */
static void test_output_at_start(void)
{
    QTestState *qts = jpe_start_big();

    qtest_writel(qts, DRAM + BIG_OUT, 0);
    fire(qts, 0x0010);
    set_addr(qts, OUT_START, OUT);
    set_addr(qts, OUT_END, OUT + OUT_SIZE - 16);
    g_assert_cmphex(wait_end(qts), ==, DONE);
    g_assert_cmphex(get32(qts, RES_START), ==, BIG_OUT >> 4);
    g_assert_cmphex(qtest_readl(qts, DRAM + BIG_OUT), !=, 0);
    g_assert_cmphex(qtest_readb(qts, DRAM + OUT), ==, 0xaa);
    qtest_quit(qts);
}

#ifdef CONFIG_LINUX
/* QEMU's resident memory in MiB */
static long rss_mib(QTestState *qts)
{
    g_autofree char *path = g_strdup_printf("/proc/%d/status",
                                            (int)qtest_pid(qts));
    g_autofree char *text = NULL;
    const char *line;
    long kib;

    g_assert_true(g_file_get_contents(path, &text, NULL, NULL));
    line = strstr(text, "VmRSS:");
    g_assert_nonnull(line);
    g_assert_cmpint(sscanf(line, "VmRSS: %ld", &kib), ==, 1);
    return kib >> 10;
}
#endif

/*
 * A reset drops the picture in progress. The starts after it are answered
 * by the last one's picture alone, and what the dropped ones hold does not
 * pile up: 8 MiB of source each
 */
static void test_dropped(void)
{
    QTestState *qts = jpe_start_big();
    int n = 80;
#ifdef CONFIG_LINUX
    long rss = rss_mib(qts);
#endif

    for (int i = 0; i < n; i++) {
        fire(qts, 0x0010);
    }
#ifdef CONFIG_LINUX
    /* room for a sanitizer's quarantine, 256 MiB */
    g_assert_cmpint(rss_mib(qts) - rss, <, n * 8 * 5 / 8);
#endif
    /* The last: a small picture, whose stream only it has */
    qtest_writew(qts, JPE(WIDTH), W);
    qtest_writew(qts, JPE(HEIGHT), H);
    set_addr(qts, OUT_START, OUT + ROOM);
    set_addr(qts, OUT_END, OUT + OUT_SIZE - 16);
    qtest_writel(qts, DRAM + BIG_OUT, 0);
    fire(qts, 0x0010);
    g_assert_cmphex(wait_end(qts), ==, DONE);
    check_scan(qts);
    g_assert_cmphex(qtest_readl(qts, DRAM + BIG_OUT), ==, 0);
    qtest_writew(qts, JPE(IRQ_CLR), DONE);
    g_usleep(100000);
    g_assert_cmphex(qtest_readw(qts, JPE(IRQ_STATUS)), ==, 0);
    qtest_quit(qts);
}

/*
 * Saved while a picture is in progress: it is done before the save, and the
 * loaded machine has its end and its stream, the same one twice
 */
static void test_migrate(void)
{
    QTestState *qts = jpe_start_big();
    g_autofree uint8_t *want = NULL, *got = NULL;
    uint32_t len;
    char *file;

    fire(qts, 0x0010);
    g_assert_cmphex(wait_end(qts), ==, DONE);
    len = get32(qts, RES_COUNT);
    want = g_malloc(len);
    got = g_malloc(len);
    qtest_bufread(qts, DRAM + BIG_OUT, want, len);
    qtest_memset(qts, DRAM + BIG_OUT, 0, len);

    fire(qts, 0x0010);
    qtest_qmp_assert_success(qts, "{ 'execute': 'stop' }");
    g_assert_cmphex(qtest_readw(qts, JPE(IRQ_STATUS)), ==, DONE);
    file = i6c_save(qts);
    qts = i6c_load(file, "-machine ssc377d", 0);
    g_free(file);
    g_assert_cmphex(qtest_readw(qts, JPE(IRQ_STATUS)), ==, DONE);
    g_assert_cmpuint(get32(qts, RES_COUNT), ==, len);
    qtest_bufread(qts, DRAM + BIG_OUT, got, len);
    g_assert_cmpmem(got, len, want, len);

    fire(qts, 0x0010);
    g_assert_cmphex(wait_end(qts), ==, DONE);
    qtest_quit(qts);
}

/* A status no machine saves is refused */
static void test_bad_state(void)
{
    /* The last registers, then the two statuses */
    static const uint8_t at[] = { 0x5a, 0x01, 0x5a, 0x02 };
    static const uint8_t bad[] = { 0x00, 0x40 };
    QTestState *qts = qtest_init("-machine ssc377d");
    char *file;

    qtest_writew(qts, JPE(0x7e), 0x5a01);
    qtest_writew(qts, JPE(0x7f), 0x5a02);
    file = i6c_save(qts);
    i6c_patch(file, at, sizeof(at), sizeof(at), bad, sizeof(bad));
    i6c_load_fails(file, "-machine ssc377d");
    g_unlink(file);
    g_free(file);
}

/* Give CMDQ engine 4 the @n commands at @cmds and start it */
static void cmdq_run(QTestState *qts, const uint64_t *cmds, int n)
{
    uint32_t wp = RING_MIU;

    qtest_writew(qts, CMDQ4(0x04), RING_MIU >> 4 & 0xffff);
    qtest_writew(qts, CMDQ4(0x05), RING_MIU >> 20);
    qtest_writew(qts, CMDQ4(0x06), (RING_MIU + RING_SIZE - 16) >> 4 & 0xffff);
    qtest_writew(qts, CMDQ4(0x07), (RING_MIU + RING_SIZE - 16) >> 20);
    qtest_writew(qts, CMDQ4(0x02), 0x0004);
    qtest_writew(qts, CMDQ4(0x31), 0);
    qtest_writew(qts, CMDQ4(0x31), 1);
    for (int i = 0; i < n; i++, wp += 8) {
        qtest_writel(qts, DRAM + wp, cmds[i]);
        qtest_writel(qts, DRAM + wp + 4, cmds[i] >> 32);
    }
    qtest_writew(qts, CMDQ4(0x08), wp >> 4 & 0xffff);
    qtest_writew(qts, CMDQ4(0x09), wp >> 20);
    qtest_writew(qts, CMDQ4(0x03), 0x0002);
}

static void test_cmdq(void)
{
    QTestState *qts = jpe_start();
    const uint64_t cmds[] = {
        WAIT(1 << 0),
        WRITE(FIELD(0x1126, DUMMY), 0x5a5a, 0),
    };

    qtest_writew(qts, CMDQ4(0x60), 0x0100 | JPE0_TRIG);
    cmdq_run(qts, cmds, ARRAY_SIZE(cmds));
    qtest_clock_step(qts, 1);
    g_assert_cmphex(qtest_readw(qts, CMDQ4(DUMMY)), ==, 0);

    fire(qts, 0x0010);
    g_assert_cmphex(wait_end(qts), ==, DONE);
    qtest_clock_step(qts, 1);
    g_assert_cmphex(qtest_readw(qts, CMDQ4(DUMMY)), ==, 0x5a5a);
    qtest_quit(qts);
}

/*
 * The trigger is a picture's own: one that overflows gives none, with the
 * end of the picture before it still set in the status
 */
static void test_cmdq_overflow(void)
{
    QTestState *qts = jpe_start();
    const uint64_t cmds[] = {
        WAIT(1 << 0),
        WRITE(FIELD(0x1126, DUMMY), 0x0001, 0),
        WAIT(1 << 0),
        WRITE(FIELD(0x1126, DUMMY), 0x0002, 0),
    };

    qtest_writew(qts, CMDQ4(0x60), 0x0100 | JPE0_TRIG);
    cmdq_run(qts, cmds, ARRAY_SIZE(cmds));
    fire(qts, 0x0010);
    g_assert_cmphex(wait_end(qts), ==, DONE);
    qtest_clock_step(qts, 1);
    g_assert_cmphex(qtest_readw(qts, CMDQ4(DUMMY)), ==, 1);

    qtest_writew(qts, JPE(IRQ_CLR), 0x1f);
    set_addr(qts, OUT_END, OUT + ROOM);
    qtest_writew(qts, JPE(CTRL), 0x0003);
    g_assert_cmphex(wait_end(qts), ==, OFLOW);
    qtest_clock_step(qts, 1);
    g_assert_cmphex(qtest_readw(qts, CMDQ4(DUMMY)), ==, 1);

    /* The next that is done has its own, the status never cleared */
    qtest_writew(qts, JPE(IRQ_CLR), 0x1f);
    set_addr(qts, OUT_END, OUT + OUT_SIZE - 16);
    qtest_writew(qts, JPE(CTRL), 0x0003);
    g_assert_cmphex(wait_end(qts), ==, DONE);
    qtest_clock_step(qts, 1);
    g_assert_cmphex(qtest_readw(qts, CMDQ4(DUMMY)), ==, 2);
    qtest_quit(qts);
}

/*
 * A queue of 40 resets and starts of a large picture, each a copy of it:
 * the machine answers between them, not only when all are run
 */
static void test_cmdq_turns(void)
{
    QTestState *qts = jpe_start();
    uint64_t cmds[120];
    uint32_t end = (RING_MIU + sizeof(cmds)) >> 4 & 0xffff, rp;
    int between = 0;

    for (int i = 0; i < ARRAY_SIZE(cmds); i++) {
        cmds[i] = WRITE(FIELD(JPE_BANK, CTRL), i % 3 ? 1 + i % 3 : 0, 0);
    }
    qtest_writew(qts, JPE(WIDTH), 4096);
    qtest_writew(qts, JPE(HEIGHT), 4096);
    qtest_writew(qts, JPE(Y_PITCH), 4096 / 16);
    qtest_writew(qts, JPE(C_PITCH), 4096 / 16);
    cmdq_run(qts, cmds, ARRAY_SIZE(cmds));
    do {
        rp = qtest_readw(qts, CMDQ4(0x0a));
        between += rp != (RING_MIU >> 4 & 0xffff) && rp != end;
    } while (rp != end);
    g_assert_cmpint(between, >, 0);
    g_assert_cmphex(wait_end(qts), !=, 0);
    qtest_quit(qts);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);

    qtest_add_func("/sigmastar-i6c/jpe/regs", test_regs);
    qtest_add_func("/sigmastar-i6c/jpe/picture", test_picture);
    qtest_add_func("/sigmastar-i6c/jpe/sampling", test_sampling);
    qtest_add_func("/sigmastar-i6c/jpe/nv21", test_nv21);
    qtest_add_func("/sigmastar-i6c/jpe/table_order", test_table_order);
    qtest_add_func("/sigmastar-i6c/jpe/422_rows", test_422_rows);
    qtest_add_func("/sigmastar-i6c/jpe/overflow", test_overflow);
    qtest_add_func("/sigmastar-i6c/jpe/output_at_start",
                   test_output_at_start);
    qtest_add_func("/sigmastar-i6c/jpe/dropped", test_dropped);
    qtest_add_func("/sigmastar-i6c/jpe/migrate", test_migrate);
    qtest_add_func("/sigmastar-i6c/jpe/bad_state", test_bad_state);
    qtest_add_func("/sigmastar-i6c/jpe/cmdq", test_cmdq);
    qtest_add_func("/sigmastar-i6c/jpe/cmdq_overflow", test_cmdq_overflow);
    qtest_add_func("/sigmastar-i6c/jpe/cmdq_turns", test_cmdq_turns);
    qtest_add_func("/sigmastar-i6c/jpe/unmapped", test_unmapped);

    return g_test_run();
}
