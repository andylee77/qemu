/*
 * QTest testcase for the Ingenic A1 VC8000D decoding pictures from slices
 * alone
 *
 * A stateless driver puts one picture's slices in a buffer, without
 * parameter sets, and names the references by address. Two short generated
 * clips (an H.264 one with B pictures and temporal direct prediction, an
 * HEVC one) are run that way: in order, with the picture buffers changing
 * at every picture, two streams at once, after a reset that costs the
 * decoder its pictures, and with garbage for registers, tables and slice
 * headers. Needs libavcodec.
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "libqtest.h"
#include "qobject/qdict.h"
#include "ingenic-a1-vc8000d-slices-data.h"

#define VDEC            0x13100000
#define VCMD            (VDEC + 0x0000)
#define DEC             (VDEC + 0x1000)
#define RAM             0x01000000
#define W               32
#define H               32
#define NV12            (W * H * 3 / 2)
#define POOL            6

typedef struct Clip {
    bool hevc;
    const uint8_t *data;
    const unsigned *off;
    const struct SlRegs *regs;
    unsigned row;               /* entries in a picture's register rows */
    const int32_t (*poc)[34];
    const char *const *md5;
    unsigned n;
} Clip;

static const Clip clips[3] = {
    {
        false, t264_data, t264_off, &t264_regs[0][0],
        sizeof(t264_regs[0]) / sizeof(t264_regs[0][0]), t264_poc, t264_md5, 5
    }, {
        true, t265_data, t265_off, &t265_regs[0][0],
        sizeof(t265_regs[0]) / sizeof(t265_regs[0][0]), NULL, t265_md5, 5
    }, {
        true, t265m_data, t265m_off, &t265m_regs[0][0],
        sizeof(t265m_regs[0]) / sizeof(t265m_regs[0][0]), NULL, t265m_md5, 5
    },
};

/* One stream's guest memory: its pictures, the stream buffers, the output */
typedef struct Strm {
    const Clip *c;
    uint32_t pool;              /* base of its picture buffers */
    uint32_t buf;               /* base of its stream buffers */
    uint32_t tab;
    uint32_t pp;
    unsigned lum[3], chr[3];    /* the buffer a slot is in */
    unsigned next;              /* the pool's next buffer */
    bool rotate;
} Strm;

static void strm_init(Strm *s, const Clip *c, unsigned which, bool rotate)
{
    unsigned i;

    s->c = c;
    s->pool = RAM + 0x400000 + which * 0x100000;
    s->buf = RAM + 0x80000 + which * 0x40000;
    s->tab = RAM + 0x70000 + which * 0x2000;
    s->pp = RAM + 0x200000 + which * 0x10000;
    s->rotate = rotate;
    for (i = 0; i < 3; i++) {
        s->lum[i] = i;
        s->chr[i] = i;
    }
    s->next = 3;
}

static uint32_t luma_at(const Strm *s, unsigned buf)
{
    return s->pool + buf * 0x4000;
}

static uint32_t chroma_at(const Strm *s, unsigned buf)
{
    return s->pool + 0x80000 + buf * 0x4000;
}

static void wreg(QTestState *qts, unsigned reg, uint32_t v)
{
    qtest_writel(qts, DEC + 4 * reg, v);
}

static void dec_setup(QTestState *qts)
{
    qtest_writel(qts, VCMD + 0x40, 2);
    qtest_writel(qts, VCMD + 0x40, 0);
    qtest_writel(qts, VCMD + 0x48, 0);
    qtest_writel(qts, VCMD + 0x64, 0);
}

/*
 * Picture n of the stream, its registers as the clip's table says. The
 * buffer the picture lands in changes with each picture when the stream
 * rotates; the pictures it names keep theirs.
 */
static void job_regs(QTestState *qts, Strm *s, unsigned n, unsigned bufno)
{
    const Clip *c = s->c;
    const struct SlRegs *r = c->regs + n * c->row;
    unsigned i, len = c->off[n + 1] - c->off[n];
    uint32_t at = s->buf + bufno % 4 * 0x10000;

    for (i = 0; i < 16; i++) {
        wreg(qts, 67 + 2 * i, 0);
        wreg(qts, 99 + 2 * i, 0);
    }
    if (s->rotate) {
        /* a new buffer for the picture this job makes */
        for (i = 0; r[i].reg; i++) {
            if (r[i].reg == 65) {
                s->lum[r[i].val] = s->next % POOL;
            }
            if (r[i].reg == 99 && r[i].kind == 2) {
                s->chr[r[i].val] = s->next % POOL;
            }
        }
        s->next++;
    }
    for (i = 0; r[i].reg; i++) {
        uint32_t v = r[i].val;

        if (r[i].kind == 1) {
            v = luma_at(s, s->lum[v]);
        } else if (r[i].kind == 2) {
            v = chroma_at(s, s->chr[v]);
        }
        wreg(qts, r[i].reg, v);
    }
    qtest_memwrite(qts, at, c->data + c->off[n], len);
    wreg(qts, 6, len);
    wreg(qts, 169, at);
    wreg(qts, 258, 0x10000);
    wreg(qts, 259, 0);
    wreg(qts, 342, 1);
    wreg(qts, 348, s->pp);
    wreg(qts, 350, s->pp + 0x800);
    if (!c->hevc) {
        int32_t tab[1024] = { 0 };
        uint8_t raw[4096];

        for (i = 0; i < 34; i++) {
            tab[920 + i] = c->poc[n][i];
        }
        for (i = 0; i < 1024; i++) {
            stl_le_p(raw + 4 * i, tab[i]);
        }
        qtest_memwrite(qts, s->tab, raw, sizeof(raw));
        wreg(qts, 175, s->tab);
    }
}

/* Start the job in the registers; false if it did not end as ready */
static bool job_run(QTestState *qts)
{
    bool ok;

    qtest_writel(qts, DEC + 4, 1);
    qtest_clock_step(qts, 100000000);
    ok = (qtest_readl(qts, DEC + 4) & 0x1100) == 0x1100;
    qtest_writel(qts, DEC + 4, 0);
    return ok;
}

static void job_pic(QTestState *qts, const Strm *s, uint8_t *out)
{
    qtest_memread(qts, s->pp, out, W * H);
    qtest_memread(qts, s->pp + 0x800, out + W * H, W * H / 2);
}

static void check_md5(const uint8_t *pic, const char *want)
{
    g_autofree char *got = g_compute_checksum_for_data(G_CHECKSUM_MD5, pic,
                                                       NV12);

    g_assert_cmpstr(got, ==, want);
}

static bool have_avcodec(void)
{
#ifdef CONFIG_INGENIC_VDEC_AVCODEC
    return true;
#else
    g_test_skip("no libavcodec");
    return false;
#endif
}

static void run_job(QTestState *qts, Strm *s, unsigned n, unsigned bufno,
                    bool check)
{
    uint8_t pic[NV12];

    job_regs(qts, s, n, bufno);
    g_assert_true(job_run(qts));
    if (check) {
        job_pic(qts, s, pic);
        check_md5(pic, s->c->md5[n]);
    }
}

/* Every picture of a clip, as ffmpeg decodes the whole clip */
static void test_chain(const void *data)
{
    const Clip *c = data;
    QTestState *qts;
    Strm s;

    if (!have_avcodec()) {
        return;
    }
    qts = qtest_init("-machine ingenic-a1");
    dec_setup(qts);
    strm_init(&s, c, 0, false);
    for (unsigned n = 0; n < c->n; n++) {
        run_job(qts, &s, n, n, true);
    }
    qtest_quit(qts);
}

/* The same, with a buffer nobody has used for each picture */
static void test_rotate(const void *data)
{
    const Clip *c = data;
    QTestState *qts;
    Strm s;

    if (!have_avcodec()) {
        return;
    }
    qts = qtest_init("-machine ingenic-a1");
    dec_setup(qts);
    strm_init(&s, c, 0, true);
    for (unsigned n = 0; n < c->n; n++) {
        run_job(qts, &s, n, n, true);
    }
    qtest_quit(qts);
}

/* Both clips, a picture of one and a picture of the other, and again */
static void test_interleave(void)
{
    QTestState *qts;
    Strm s[2];

    if (!have_avcodec()) {
        return;
    }
    qts = qtest_init("-machine ingenic-a1");
    dec_setup(qts);
    strm_init(&s[0], &clips[0], 0, true);
    strm_init(&s[1], &clips[1], 1, true);
    for (unsigned n = 0; n < 5; n++) {
        run_job(qts, &s[0], n, n, true);
        run_job(qts, &s[1], n, n, true);
    }
    qtest_quit(qts);
}

/* Two copies of one clip run in step: neither takes the other's pictures */
static void test_twins(void)
{
    QTestState *qts;
    Strm s[2];

    if (!have_avcodec()) {
        return;
    }
    qts = qtest_init("-machine ingenic-a1");
    dec_setup(qts);
    strm_init(&s[0], &clips[0], 0, false);
    strm_init(&s[1], &clips[0], 1, false);
    for (unsigned n = 0; n < 5; n++) {
        run_job(qts, &s[0], n, n, true);
        run_job(qts, &s[1], n, n, true);
    }
    qtest_quit(qts);
}

/*
 * The sequencer's reset between jobs leaves the decoder's pictures alone
 */
static void test_core_reset(const void *data)
{
    const Clip *c = data;
    QTestState *qts;
    Strm s;

    if (!have_avcodec()) {
        return;
    }
    qts = qtest_init("-machine ingenic-a1");
    dec_setup(qts);
    strm_init(&s, c, 0, false);
    for (unsigned n = 0; n < c->n; n++) {
        run_job(qts, &s, n, n, true);
        dec_setup(qts);
    }
    qtest_quit(qts);
}

/*
 * A reset costs the decoder its pictures; they are still in guest memory.
 * An H.264 picture that refers to two such pictures comes out as it
 * should, the references made from their tiles. HEVC has no way to put a
 * picture in, the picture is made from what the decoder invents: it ends
 * all the same.
 */
static void test_lost(const void *data)
{
    const Clip *c = data;
    QTestState *qts;
    Strm s;
    uint8_t pic[NV12];
    unsigned last = c->hevc ? 2 : 4;

    if (!have_avcodec()) {
        return;
    }
    qts = qtest_init("-machine ingenic-a1");
    dec_setup(qts);
    strm_init(&s, c, 0, false);
    run_job(qts, &s, 0, 0, true);
    run_job(qts, &s, 1, 1, true);
    qtest_system_reset(qts);
    dec_setup(qts);
    job_regs(qts, &s, last, 2);
    g_assert_true(job_run(qts));
    job_pic(qts, &s, pic);
    if (!c->hevc) {
        check_md5(pic, c->md5[last]);
    }
    qtest_quit(qts);
}

/*
 * A snapshot between two pictures: the machine it loads in has no decoder.
 * H.264 goes on as after a reset, the pictures read from guest memory;
 * HEVC ends the job with what the decoder invents.
 */
static void test_snapshot(const void *data)
{
    const Clip *c = data;
    g_autofree char *path = NULL, *uri = NULL, *args = NULL;
    QTestState *qts;
    Strm s;
    uint8_t pic[NV12];
    unsigned last = c->hevc ? 2 : 4;
    int fd;

    if (!have_avcodec()) {
        return;
    }
    fd = g_file_open_tmp("ingenic-a1-vdec-XXXXXX", &path, NULL);
    close(fd);
    qts = qtest_init("-machine ingenic-a1");
    dec_setup(qts);
    strm_init(&s, c, 0, false);
    run_job(qts, &s, 0, 0, true);
    run_job(qts, &s, 1, 1, true);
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
    job_regs(qts, &s, last, 2);
    g_assert_true(job_run(qts));
    job_pic(qts, &s, pic);
    if (!c->hevc) {
        check_md5(pic, c->md5[last]);
    }
    qtest_quit(qts);
    unlink(path);
}

/*
 * A job's ring is the buffer's size, and what a stateless driver leaves in
 * it before the window is whatever it held: parameter set start codes with
 * nothing of a stream behind them (seen in a guest, one run in eight) do not
 * make the slices a stream with parameter sets
 */
static void test_ring_tail(const void *data)
{
    const Clip *c = data;
    static const uint8_t junk[] = {
        0, 0, 1, 0x47, 0, 0, 0, 0x1f, 0x2a, 0, 0, 0x1c, 0x2a, 0, 0, 0x1e,
        0x2a, 0, 0, 0x2e, 0xff, 0xff, 0, 0, 0, 1, 0x28, 0, 0, 0, 0xd8, 0xff,
        0xff, 0
    };
    QTestState *qts;
    Strm s;
    uint8_t pic[NV12];

    if (!have_avcodec()) {
        return;
    }
    qts = qtest_init("-machine ingenic-a1");
    dec_setup(qts);
    strm_init(&s, c, 0, false);
    for (unsigned n = 0; n < c->n; n++) {
        job_regs(qts, &s, n, n);
        qtest_memwrite(qts, s.buf + n % 4 * 0x10000 + 0x10000 - 0x400, junk,
                       sizeof(junk));
        g_assert_true(job_run(qts));
        job_pic(qts, &s, pic);
        check_md5(pic, c->md5[n]);
    }
    qtest_quit(qts);
}

/*
 * A snapshot before the first picture, with its registers written, or with
 * its job started and not ended: the machine it loads in decodes the whole
 * clip, every picture as ffmpeg does
 */
typedef struct EarlyCase {
    const Clip *c;
    unsigned stage;             /* 0 nothing yet, 1 registers, 2 started */
} EarlyCase;

static void test_snapshot_early(const void *data)
{
    const EarlyCase *e = data;
    const Clip *c = e->c;
    g_autofree char *path = NULL, *uri = NULL, *args = NULL;
    QTestState *qts;
    Strm s;
    uint8_t pic[NV12];
    unsigned n, first = 0;
    int fd;

    if (!have_avcodec()) {
        return;
    }
    fd = g_file_open_tmp("ingenic-a1-vdec-XXXXXX", &path, NULL);
    close(fd);
    qts = qtest_init("-machine ingenic-a1");
    dec_setup(qts);
    strm_init(&s, c, 0, false);
    if (e->stage >= 1) {
        job_regs(qts, &s, 0, 0);
    }
    if (e->stage >= 2) {
        qtest_writel(qts, DEC + 4, 1);
    }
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
    if (e->stage == 2) {
        /* the job that was running ends in the machine that loaded it */
        qtest_clock_step(qts, 100000000);
        g_assert_cmphex(qtest_readl(qts, DEC + 4) & 0x1100, ==, 0x1100);
        qtest_writel(qts, DEC + 4, 0);
        job_pic(qts, &s, pic);
        g_test_message("picture 0 after the load");
        check_md5(pic, c->md5[0]);
        first = 1;
    }
    for (n = first; n < c->n; n++) {
        g_test_message("picture %u", n);
        run_job(qts, &s, n, n, true);
    }
    qtest_quit(qts);
    unlink(path);
}

/*
 * Register, table and slice values of no sense end every job and leave the
 * machine as it was
 */
static void test_garbage(const void *data)
{
    const Clip *c = data;
    QTestState *qts;
    Strm s;
    GRand *rnd = g_rand_new_with_seed(c->hevc ? 7 + c->n : 11);
    uint8_t junk[4096];

    if (!have_avcodec()) {
        return;
    }
    qts = qtest_init("-machine ingenic-a1");
    dec_setup(qts);
    strm_init(&s, c, 0, false);
    for (unsigned k = 0; k < 60; k++) {
        unsigned n = k % c->n, i;
        uint8_t *slice = g_memdup2(c->data + c->off[n],
                                   c->off[n + 1] - c->off[n]);
        unsigned len = c->off[n + 1] - c->off[n];

        job_regs(qts, &s, n, k);
        /* mutate: registers, the table, the slice bytes */
        for (i = 0; i < 1 + k % 5; i++) {
            unsigned reg = g_rand_int_range(rnd, 3, 60);

            if (reg != 6 && reg != 169 && reg != 258 && reg != 259) {
                wreg(qts, reg, g_rand_int(rnd));
            }
        }
        for (i = 0; i < 4096; i++) {
            junk[i] = g_rand_int(rnd);
        }
        if (k % 3 == 0) {
            qtest_memwrite(qts, s.tab, junk, sizeof(junk));
        }
        for (i = 0; i < 1 + k % 7; i++) {
            slice[g_rand_int_range(rnd, 0, len)] ^= 1 << (k % 8);
        }
        qtest_memwrite(qts, s.buf + k % 4 * 0x10000, slice, len);
        qtest_writel(qts, DEC + 4, 1);
        qtest_clock_step(qts, 100000000);
        qtest_writel(qts, DEC + 4, 0);
        g_free(slice);
    }
    /* still there, and still right */
    qtest_system_reset(qts);
    dec_setup(qts);
    strm_init(&s, c, 0, false);
    for (unsigned n = 0; n < c->n; n++) {
        run_job(qts, &s, n, n, true);
    }
    g_rand_free(rnd);
    qtest_quit(qts);
}

/*
 * A slice header whose extension length is the 32-bit ue(v) it can be ends
 * the job at once: the length drove a loop that wrote a byte a time
 */
static void test_ext_len(void)
{
    /*
     * IDR_W_RADL, first slice, pps 0, I, qp delta 0, the loop filter flag,
     * then the extension length 0x1fffffff (29 zeros, 1, 29 bits), the
     * alignment and a byte of data
     */
    static const uint8_t slice[] = {
        0x00, 0x00, 0x01, 0x26, 0x01, 0xaf, 0x00, 0x00, 0x00, 0x04, 0x00,
        0x00, 0x00, 0x10, 0x80, 0x00, 0x00, 0x80,
    };
    QTestState *qts;
    Strm s;
    uint8_t px[16];

    qts = qtest_init("-machine ingenic-a1");
    dec_setup(qts);
    strm_init(&s, &clips[1], 0, false);
    job_regs(qts, &s, 0, 0);
    wreg(qts, 7, 0x2000000 | 0x40);
    qtest_memwrite(qts, s.buf, slice, sizeof(slice));
    wreg(qts, 6, sizeof(slice));
    g_assert_true(job_run(qts));
    /* the job is refused: a grey picture */
    qtest_memread(qts, luma_at(&s, 0), px, sizeof(px));
    for (unsigned i = 0; i < sizeof(px); i++) {
        g_assert_cmphex(px[i], ==, 0x80);
    }
    qtest_quit(qts);
}

/*
 * Rows that are no multiple of eight (the part takes any multiple of four)
 * leave the last tile row of the chroma plane short: what is missing is
 * grey, and nothing past the picture is read
 */
static void test_odd_rows(void)
{
    QTestState *qts;
    Strm s;
    uint8_t line[W * 4];

    qts = qtest_init("-machine ingenic-a1");
    dec_setup(qts);
    strm_init(&s, &clips[1], 0, false);
    job_regs(qts, &s, 0, 0);
    wreg(qts, 20, (W / 4) << 16 | 20 / 4);
    g_assert_true(job_run(qts));
    /* chroma has 10 rows: the tile row at row 8 holds 8, 9 and two more */
    qtest_memread(qts, chroma_at(&s, 0) + 2 * 0x80, line, sizeof(line));
    for (unsigned t = 0; t < W / 4; t++) {
        for (unsigned i = 8; i < 16; i++) {
            g_assert_cmphex(line[16 * t + i], ==, 0x80);
        }
    }
    qtest_quit(qts);
}

/*
 * An SPS of a stream with its own parameter sets that has 32 zero bits where
 * a ue(v) is: the decoder takes it as it is, no shift of 32 on the way
 */
static void test_sps_zeros(void)
{
    static const uint8_t win[] = {
        0, 0, 1, 0x42, 0x01, 0, 0, 3, 0, 0, 3, 0, 0, 3, 0, 0, 3, 0, 0, 3, 0, 0,
        3, 0, 0, 3, 0, 0, 3, 0, 0, 3, 0, 0, 3, 0x80,
        0, 0, 1, 0x44, 0x01, 0xc0,
        0, 0, 1, 0x26, 0x01, 0xaf, 0x80,
    };
    QTestState *qts;
    Strm s;

    if (!have_avcodec()) {
        return;
    }
    qts = qtest_init("-machine ingenic-a1");
    dec_setup(qts);
    strm_init(&s, &clips[1], 0, false);
    job_regs(qts, &s, 0, 0);
    qtest_memwrite(qts, s.buf, win, sizeof(win));
    wreg(qts, 6, sizeof(win));
    g_assert_true(job_run(qts));
    qtest_quit(qts);
}

/* A picture of no size ends the job all the same, grey and of no bytes */
static void test_empty_picture(void)
{
    QTestState *qts;
    Strm s;

    qts = qtest_init("-machine ingenic-a1");
    dec_setup(qts);
    strm_init(&s, &clips[1], 0, false);
    job_regs(qts, &s, 0, 0);
    wreg(qts, 4, 0);
    wreg(qts, 20, 0);
    g_assert_true(job_run(qts));
    qtest_quit(qts);
}

/* What the host holds for the decoders of 4096x4096 pictures is bounded */
static long rss_kb(QTestState *qts)
{
    g_autofree char *path = g_strdup_printf("/proc/%d/status", qtest_pid(qts));
    g_autofree char *buf = NULL;
    const char *p;

    if (!g_file_get_contents(path, &buf, NULL, NULL)) {
        return -1;
    }
    p = strstr(buf, "VmRSS:");
    return p ? atol(p + 6) : -1;
}

static void test_decoder_memory(void)
{
    QTestState *qts;
    Strm s;
    long rss;

    if (!have_avcodec()) {
        return;
    }
    qts = qtest_init("-machine ingenic-a1 -m 1024");
    dec_setup(qts);
    strm_init(&s, &clips[0], 0, false);
    /* 40 pictures of their own, none of them a reference of another */
    for (unsigned i = 0; i < 40; i++) {
        job_regs(qts, &s, 0, 0);
        wreg(qts, 20, (4096 / 4) << 16 | 4096 / 4);
        wreg(qts, 4, (4096 / 8) << 19 | (4096 / 8) << 6 | 1);
        wreg(qts, 65, RAM + 0x10000000 + i * 0x1000);
        wreg(qts, 99, RAM + 0x10800000 + i * 0x1000);
        qtest_writel(qts, DEC + 4, 1);
        qtest_clock_step(qts, 1000000000);
        qtest_writel(qts, DEC + 4, 0);
    }
    rss = rss_kb(qts);
    /* 32 decoders of that size held 1.4 GB */
    g_assert_cmpint(rss, <, 1000 * 1024);
    qtest_quit(qts);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    qtest_add_data_func("ingenic-a1-vc8000d-slices/h264/chain", &clips[0],
                        test_chain);
    qtest_add_data_func("ingenic-a1-vc8000d-slices/hevc/chain", &clips[1],
                        test_chain);
    qtest_add_data_func("ingenic-a1-vc8000d-slices/hevc-tmvp/chain",
                        &clips[2], test_chain);
    qtest_add_data_func("ingenic-a1-vc8000d-slices/h264/rotate", &clips[0],
                        test_rotate);
    qtest_add_data_func("ingenic-a1-vc8000d-slices/hevc/rotate", &clips[1],
                        test_rotate);
    qtest_add_data_func("ingenic-a1-vc8000d-slices/hevc-tmvp/rotate",
                        &clips[2], test_rotate);
    qtest_add_func("ingenic-a1-vc8000d-slices/interleave", test_interleave);
    qtest_add_func("ingenic-a1-vc8000d-slices/twins", test_twins);
    qtest_add_data_func("ingenic-a1-vc8000d-slices/h264/core-reset",
                        &clips[0], test_core_reset);
    qtest_add_data_func("ingenic-a1-vc8000d-slices/hevc/core-reset",
                        &clips[1], test_core_reset);
    qtest_add_data_func("ingenic-a1-vc8000d-slices/hevc-tmvp/core-reset",
                        &clips[2], test_core_reset);
    qtest_add_data_func("ingenic-a1-vc8000d-slices/h264/lost", &clips[0],
                        test_lost);
    qtest_add_data_func("ingenic-a1-vc8000d-slices/hevc/lost", &clips[1],
                        test_lost);
    qtest_add_data_func("ingenic-a1-vc8000d-slices/hevc-tmvp/lost",
                        &clips[2], test_lost);
    qtest_add_data_func("ingenic-a1-vc8000d-slices/h264/garbage", &clips[0],
                        test_garbage);
    qtest_add_data_func("ingenic-a1-vc8000d-slices/h264/snapshot",
                        &clips[0], test_snapshot);
    qtest_add_data_func("ingenic-a1-vc8000d-slices/hevc/garbage", &clips[1],
                        test_garbage);
    qtest_add_data_func("ingenic-a1-vc8000d-slices/hevc/snapshot",
                        &clips[1], test_snapshot);
    qtest_add_data_func("ingenic-a1-vc8000d-slices/hevc-tmvp/garbage",
                        &clips[2], test_garbage);
    qtest_add_data_func("ingenic-a1-vc8000d-slices/hevc-tmvp/snapshot",
                        &clips[2], test_snapshot);
    qtest_add_data_func("ingenic-a1-vc8000d-slices/h264/ring-tail",
                        &clips[0], test_ring_tail);
    qtest_add_data_func("ingenic-a1-vc8000d-slices/hevc/ring-tail",
                        &clips[1], test_ring_tail);
    for (int st = 0; st < 3; st++) {
        static EarlyCase ec[2][3];
        char *name;

        for (int k = 0; k < 2; k++) {
            if (k && st == 2) {
                continue;       /* HEVC takes no reference from memory */
            }
            ec[k][st] = (EarlyCase){ &clips[k], st };
            name = g_strdup_printf("ingenic-a1-vc8000d-slices/%s/snapshot-%s",
                                   k ? "hevc" : "h264",
                                   st == 0 ? "idle" : st == 1 ? "regs" :
                                   "started");
            qtest_add_data_func(name, &ec[k][st], test_snapshot_early);
            g_free(name);
        }
    }
    qtest_add_func("ingenic-a1-vc8000d-slices/hevc/ext-len", test_ext_len);
    qtest_add_func("ingenic-a1-vc8000d-slices/hevc/odd-rows", test_odd_rows);
    qtest_add_func("ingenic-a1-vc8000d-slices/hevc/sps-zeros",
                   test_sps_zeros);
    qtest_add_func("ingenic-a1-vc8000d-slices/hevc/empty-picture",
                   test_empty_picture);
    qtest_add_func("ingenic-a1-vc8000d-slices/h264/memory",
                   test_decoder_memory);
    return g_test_run();
}
