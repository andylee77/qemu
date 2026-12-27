/*
 * Ingenic A1 VC8000D: the post-processor
 *
 * Two output units sit behind the decoder: each takes a window of the
 * picture the core just decoded, scales it to the size libimp's channel
 * attributes ask for and writes it as NV12 or NV21 to its own buffers.
 * libimp's PPSetRegs programs them in the core's register file: unit 0 at
 * word 0x140 and unit 1 at 0x156, a channel using the unit its number
 * differs from.
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/log.h"
#include "system/address-spaces.h"
#include "ingenic-a1-vc8000d-codec.h"
#include "trace.h"

#define PP_UNITS        2
#define PP_BASE         0x140
#define PP_STRIDE       0x16        /* words between the units */

/* register offsets inside a unit, in words */
#define PP_CTRL         0
#define PP_FMT          1
#define PP_SCALE_V      2
#define PP_SCALE_H      3
#define PP_SCALE_INV    4
#define PP_LUMA         6
#define PP_CHROMA       8
#define PP_PITCH        9
#define PP_CROP_POS     10
#define PP_SRC_SIZE     11
#define PP_OUT_SIZE     12

#define PP_E            BIT(0)
#define PP_CR_FIRST     BIT(1)
#define PP_TILED        BIT(3)

#define SCALE_NONE      0
#define SCALE_UP        1
#define SCALE_DOWN      2

#define MAX_PP_DIM      4096

/* a unit's scaling, one axis */
typedef struct PpAxis {
    unsigned mode;          /* SCALE_* */
    bool cubic;             /* an upscale's horizontal axis */
    unsigned k;             /* whole source samples per output sample */
    unsigned inv;           /* the step's fraction, 16 bits */
    unsigned taps;          /* a downscale's filter length, 0: no table */
    int32_t *coef;          /* 17 phases of stride words, read from guest RAM */
    int32_t *rev;           /* the same, each phase's taps in reverse order */
    unsigned stride;
} PpAxis;

/* a plane of samples: d[y * stride + x * step] */
typedef struct PpPlane {
    const uint8_t *d;
    unsigned w, h, stride, step;
} PpPlane;

static uint8_t clamp8(int64_t v)
{
    return v < 0 ? 0 : v > 255 ? 255 : v;
}

/*
 * A downscale without a table is a box filter: every source sample carries
 * the weight inv (out / in in 16 bits, rounded up by libimp), an output
 * takes samples until it has 65536, and the sample that goes past is split
 * between two outputs. A span is n samples from i: w0 for the first, w1 for
 * the last, inv for those between.
 */
typedef struct PpSpan {
    unsigned i, n;
    uint32_t w0, w1;
} PpSpan;

static PpSpan *pp_box(unsigned inv, unsigned n_in, unsigned n_out)
{
    PpSpan *s = g_new0(PpSpan, n_out);
    unsigned x;

    for (x = 0; inv && x < n_out; x++) {
        uint64_t lo = (uint64_t)x << 16, hi = lo + 65536;
        uint64_t i = lo / inv, j = (hi - 1) / inv;

        if (i >= n_in) {
            break;
        }
        s[x].i = i;
        s[x].w0 = (i + 1) * inv - lo;
        s[x].w1 = hi - j * inv;
        if (j >= n_in) {
            j = n_in - 1;
            s[x].w1 = inv;
        }
        s[x].n = j - i + 1;
    }
    return s;
}

static inline uint32_t pp_span_sum(const PpSpan *s, uint32_t inv,
                                   const uint8_t *in, size_t step)
{
    const uint8_t *p = in + s->i * step;
    uint32_t mid = 0;
    unsigned k;

    if (s->n < 2) {
        return s->n ? s->w0 * p[0] : 0;
    }
    for (k = 1; k < s->n - 1; k++) {
        mid += p[k * step];
    }
    return s->w0 * p[0] + inv * mid + s->w1 * p[k * step];
}

/*
 * Resample n_in samples to n_out, reading in(i) and writing out(x).
 * Upscale: source position x * inv (16.16, inv the register's (in-1) /
 * (out-1)), phase in 32nds; horizontally Catmull-Rom, vertically a
 * blend of two samples by 3f^2 - 2f^3: both read off a bench unit's
 * output, which this matches in 99.7 percent of bytes. Downscale, as
 * measured on a bench A1N: an 8-bit-per-pass separable polyphase filter
 * whose coefficients libimp builds in RAM; output sample x is centred on
 * source position (x + 0.5) * step - 0.5, step being the whole part and
 * the 16-bit fraction the registers hold (in / out when there is no
 * whole part), the fraction of the
 * position in 32nds picks the phase and the table holds 17 of them, used
 * as stored for the upper half of the fraction and reversed for the lower.
 * Without a table see pp_plane_box; next to an upscaled axis the box is
 * taken here in one part, which is not measured.
 */
static void pp_line(const PpAxis *a, unsigned n_in, unsigned n_out,
                    const uint8_t *in, size_t in_step, uint8_t *out,
                    size_t out_step)
{
    unsigned x, k;

    if (a->mode == SCALE_NONE) {
        for (x = 0; x < n_out; x++) {
            out[x * out_step] = in[MIN(x, n_in - 1) * in_step];
        }
    } else if (a->mode == SCALE_UP) {
        for (x = 0; x < n_out; x++) {
            uint64_t p = (uint64_t)x * a->inv;
            unsigned i = p >> 16;
            double f = ((p >> 11) & 31) / 32.0, v;

            if (a->cubic) {
                /* Catmull-Rom */
                double w0 = f * (-0.5 + f * (1.0 - 0.5 * f));
                double w1 = 1.0 + f * f * (-2.5 + 1.5 * f);
                double w2 = f * (0.5 + f * (2.0 - 1.5 * f));
                double w3 = f * f * (-0.5 + 0.5 * f);

                v = w0 * in[MIN(MAX(i, 1) - 1, n_in - 1) * in_step] +
                    w1 * in[MIN(i, n_in - 1) * in_step] +
                    w2 * in[MIN(i + 1, n_in - 1) * in_step] +
                    w3 * in[MIN(i + 2, n_in - 1) * in_step];
            } else {
                double t = f * f * (3 - 2 * f);

                v = (1 - t) * in[MIN(i, n_in - 1) * in_step] +
                    t * in[MIN(i + 1, n_in - 1) * in_step];
            }
            out[x * out_step] = clamp8(v + 0.5);
        }
    } else if (!a->taps) {
        PpSpan *box = pp_box(a->inv, n_in, n_out);

        for (x = 0; x < n_out; x++) {
            out[x * out_step] = (pp_span_sum(&box[x], a->inv, in, in_step) +
                                 32768) >> 16;
        }
        g_free(box);
    } else {
        unsigned n = a->taps - 1;
        uint64_t step = a->k ? ((uint64_t)a->k << 16) + a->inv :
                        ((uint64_t)n_in << 16) / n_out;

        for (x = 0; x < n_out; x++) {
            int64_t pos = (int64_t)(((2 * (uint64_t)x + 1) * step) >> 1) -
                          32768;
            int64_t i = pos >> 16, acc = 0;
            unsigned q = ((pos & 0xffff) >> 11);
            const int32_t *c = a->coef + (q >= 16 ? q - 16 : 16 - q) *
                               a->stride;

            for (k = 0; k < n; k++) {
                int64_t at = i - (n / 2 - 1) + k;

                at = at < 0 ? 0 : at > (int64_t)n_in - 1 ? n_in - 1 : at;
                acc += (int64_t)(q >= 16 ? c[k] : c[n - 1 - k]) *
                       in[at * in_step];
            }
            out[x * out_step] = clamp8((acc + 32768) >> 16);
        }
    }
}

/* One plane through both axes into dst (ow x oh, dst_stride bytes a row) */
static void pp_plane_generic(const PpAxis *h, const PpAxis *v,
                             const PpPlane *p, unsigned ow, unsigned oh,
                             uint8_t *dst, size_t dst_stride, size_t dst_step)
{
    uint8_t *mid = g_malloc((size_t)ow * p->h);
    uint8_t *col = g_malloc(p->h), *res = g_malloc(oh);
    unsigned x, y;

    for (y = 0; y < p->h; y++) {
        pp_line(h, p->w, ow, p->d + (size_t)y * p->stride, p->step,
                mid + (size_t)y * ow, 1);
    }
    for (x = 0; x < ow; x++) {
        for (y = 0; y < p->h; y++) {
            col[y] = mid[(size_t)y * ow + x];
        }
        pp_line(v, p->h, oh, col, 1, res, 1);
        for (y = 0; y < oh; y++) {
            dst[y * dst_stride + x * dst_step] = res[y];
        }
    }
    g_free(mid);
    g_free(col);
    g_free(res);
}

/*
 * A downscale with a filter table needs, for every output sample, the first
 * source sample it reads and the phase's taps (reversed for the lower half
 * of the fraction); both are the same for every row or column, so they are
 * worked out once per plane
 */
typedef struct PpTap {
    int64_t at;
    const int32_t *c;
} PpTap;

static bool pp_tapped(const PpAxis *a)
{
    return a->mode == SCALE_DOWN && a->taps;
}

static PpTap *pp_taps(const PpAxis *a, unsigned n_in, unsigned n_out)
{
    unsigned n = a->taps - 1, x;
    uint64_t step = a->k ? ((uint64_t)a->k << 16) + a->inv :
                    ((uint64_t)n_in << 16) / n_out;
    PpTap *t = g_new(PpTap, n_out);

    for (x = 0; x < n_out; x++) {
        int64_t pos = (int64_t)(((2 * (uint64_t)x + 1) * step) >> 1) - 32768;
        unsigned q = ((pos & 0xffff) >> 11);

        t[x].at = (pos >> 16) - (n / 2 - 1);
        t[x].c = (q >= 16 ? a->coef : a->rev) +
                 (q >= 16 ? q - 16 : 16 - q) * a->stride;
    }
    return t;
}

static int64_t pp_tap_at(const PpAxis *a, const PpTap *t, unsigned k,
                         unsigned n_in)
{
    int64_t at = t->at + k;

    return at < 0 ? 0 : at > (int64_t)n_in - 1 ? n_in - 1 : at;
}

/* A plane with both axes tapped: the same sums as pp_line, row by row */
static void pp_plane_taps(const PpAxis *h, const PpAxis *v, const PpPlane *p,
                          unsigned ow, unsigned oh, uint8_t *dst,
                          size_t dst_stride, size_t dst_step)
{
    PpTap *ht = pp_taps(h, p->w, ow), *vt = pp_taps(v, p->h, oh);
    unsigned nh = h->taps - 1, nv = v->taps - 1, x, y, k;
    uint8_t *mid = g_malloc((size_t)ow * p->h);
    int64_t *acc = g_new(int64_t, ow);

    for (y = 0; y < p->h; y++) {
        const uint8_t *in = p->d + (size_t)y * p->stride;
        uint8_t *out = mid + (size_t)y * ow;

        for (x = 0; x < ow; x++) {
            const int32_t *c = ht[x].c;
            int64_t sum = 0;

            if (ht[x].at >= 0 && ht[x].at + nh <= p->w) {
                const uint8_t *s = in + ht[x].at * p->step;

                for (k = 0; k < nh; k++) {
                    sum += (int64_t)c[k] * s[k * p->step];
                }
            } else {
                for (k = 0; k < nh; k++) {
                    sum += (int64_t)c[k] *
                           in[pp_tap_at(h, &ht[x], k, p->w) * p->step];
                }
            }
            out[x] = clamp8((sum + 32768) >> 16);
        }
    }
    for (y = 0; y < oh; y++) {
        const int32_t *c = vt[y].c;

        memset(acc, 0, ow * sizeof(*acc));
        for (k = 0; k < nv; k++) {
            const uint8_t *m = mid + pp_tap_at(v, &vt[y], k, p->h) * ow;

            for (x = 0; x < ow; x++) {
                acc[x] += (int64_t)c[k] * m[x];
            }
        }
        for (x = 0; x < ow; x++) {
            dst[y * dst_stride + x * dst_step] = clamp8((acc[x] + 32768) >> 16);
        }
    }
    g_free(ht);
    g_free(vt);
    g_free(mid);
    g_free(acc);
}

/*
 * The unit works through the picture in columns of 64 luma samples. An
 * output whose box crosses into the next column is made of separate parts,
 * one from each column, and the parts are added at the end.
 */
#define PP_COLUMN       64

typedef struct PpPart {
    unsigned x;                 /* the output it belongs to */
    PpSpan s;
} PpPart;

/* Leave in the spans what each output takes from its last column */
static PpPart *pp_split(PpSpan *s, unsigned n_out, uint32_t inv,
                        unsigned column, unsigned origin, unsigned *n_parts)
{
    GArray *parts = g_array_new(false, false, sizeof(PpPart));
    unsigned x;

    for (x = 0; x < n_out; x++) {
        while (s[x].n) {
            unsigned next = column - (s[x].i + origin) % column;
            PpPart p = { .x = x, .s = s[x] };

            if (next >= s[x].n) {
                break;
            }
            p.s.n = next;
            p.s.w1 = inv;
            g_array_append_val(parts, p);
            s[x].i += next;
            s[x].n -= next;
            s[x].w0 = s[x].n > 1 ? inv : s[x].w1;
        }
    }
    *n_parts = parts->len;
    return (PpPart *)g_array_free(parts, false);
}

static bool pp_boxed(const PpAxis *a)
{
    return a->mode == SCALE_DOWN && !a->taps;
}

/*
 * A plane with a table-less downscale in one axis or both and nothing else.
 * The arithmetic is an A1N's, every byte of 160 million at 40 sizes up to
 * 80:1, H.264 and HEVC: rows first. An output's last (mostly only) part
 * leaves the row pass rounded to 8 bits, and the column pass sums its
 * products cut to 3 fraction bits and rounds. An earlier part leaves the
 * row pass cut to 8 fraction bits, and the column pass sums its products
 * cut to 6, over all earlier parts, and rounds that sum by itself. Without
 * a column pass the earlier parts' sum is cut to 8 bits. The first column
 * begins at the picture's left edge; no crop was measured (libimp gives
 * the unit without a table none).
 */
static void pp_plane_box(const PpAxis *h, const PpAxis *v, const PpPlane *p,
                         unsigned ow, unsigned oh, uint8_t *dst,
                         size_t dst_stride, size_t dst_step,
                         unsigned column, unsigned origin)
{
    PpSpan *hs = NULL, *vs = NULL;
    PpPart *parts = NULL;
    uint8_t *row = g_malloc(ow);
    uint32_t *acc = g_new(uint32_t, ow), *early_acc;
    uint16_t *early;
    unsigned n_parts = 0, have = UINT_MAX, x, y, k, e;

    if (pp_boxed(h)) {
        hs = pp_box(h->inv, p->w, ow);
        parts = pp_split(hs, ow, h->inv, column, origin, &n_parts);
    }
    if (pp_boxed(v)) {
        vs = pp_box(v->inv, p->h, oh);
    }
    early = g_new(uint16_t, n_parts);
    early_acc = g_new(uint32_t, n_parts);

    for (y = 0; y < oh; y++) {
        const PpSpan one = { .i = MIN(y, p->h - 1), .n = 1 };
        const PpSpan *s = vs ? &vs[y] : &one;
        uint8_t *out = dst + y * dst_stride;

        memset(acc, 0, ow * sizeof(*acc));
        if (n_parts) {
            memset(early_acc, 0, n_parts * sizeof(*early_acc));
        }
        for (k = 0; k < s->n; k++) {
            uint32_t w = k == 0 ? s->w0 : k == s->n - 1 ? s->w1 : v->inv;

            /* two outputs can share a source row */
            if (have != s->i + k) {
                const uint8_t *in = p->d + (size_t)(s->i + k) * p->stride;

                have = s->i + k;
                for (x = 0; x < ow; x++) {
                    row[x] = hs ? (pp_span_sum(&hs[x], h->inv, in, p->step) +
                                   32768) >> 16 :
                             in[MIN(x, p->w - 1) * p->step];
                }
                for (e = 0; e < n_parts; e++) {
                    early[e] = pp_span_sum(&parts[e].s, h->inv, in,
                                           p->step) >> 8;
                }
            }
            if (!vs) {
                break;
            }
            for (x = 0; x < ow; x++) {
                acc[x] += (w * row[x]) >> 13;
            }
            for (e = 0; e < n_parts; e++) {
                early_acc[e] += (w * early[e]) >> 18;
            }
        }

        for (x = 0; x < ow; x++) {
            out[x * dst_step] = vs ? (acc[x] + 4) >> 3 : row[x];
        }
        for (e = 0; e < n_parts; ) {
            uint32_t sum = vs ? 32 : 0;

            x = parts[e].x;
            for (; e < n_parts && parts[e].x == x; e++) {
                sum += vs ? early_acc[e] : early[e] >> 2;
            }
            out[x * dst_step] = MIN(out[x * dst_step] + (sum >> 6), 255);
        }
    }
    g_free(hs);
    g_free(vs);
    g_free(parts);
    g_free(row);
    g_free(acc);
    g_free(early);
    g_free(early_acc);
}

/* column and origin: the unit's columns in the plane's samples */
static void pp_plane(const PpAxis *h, const PpAxis *v, const PpPlane *p,
                     unsigned ow, unsigned oh, uint8_t *dst,
                     size_t dst_stride, size_t dst_step,
                     unsigned column, unsigned origin)
{
    if (pp_tapped(h) && pp_tapped(v)) {
        pp_plane_taps(h, v, p, ow, oh, dst, dst_stride, dst_step);
    } else if ((pp_boxed(h) && (pp_boxed(v) || v->mode == SCALE_NONE)) ||
               (pp_boxed(v) && h->mode == SCALE_NONE)) {
        pp_plane_box(h, v, p, ow, oh, dst, dst_stride, dst_step, column,
                     origin);
    } else {
        pp_plane_generic(h, v, p, ow, oh, dst, dst_stride, dst_step);
    }
}

static bool pp_axis_load(IngenicA1Vc8000dState *s, PpAxis *a, unsigned mode,
                         unsigned k, unsigned inv, unsigned taps,
                         uint32_t base, unsigned skip, bool horizontal)
{
    unsigned i, words;

    a->mode = mode;
    a->cubic = horizontal;
    a->k = k;
    a->inv = inv;
    /* the filter is the table's: a mode that is none of the three has none */
    a->taps = mode == SCALE_DOWN ? taps : 0;
    a->coef = NULL;
    a->rev = NULL;
    if (mode != SCALE_DOWN || !taps) {
        return true;
    }
    if (taps < 5 || taps > 33 || !(taps & 1)) {
        return false;
    }
    a->stride = 4 * ((taps + 3) / 4);
    words = 17 * a->stride;
    a->coef = g_new(int32_t, words);
    if (address_space_read(s->as, base + skip * 4,
                           MEMTXATTRS_UNSPECIFIED, a->coef,
                           words * 4) != MEMTX_OK) {
        g_free(a->coef);
        a->coef = NULL;
        return false;
    }
    a->rev = g_new(int32_t, words);
    for (i = 0; i < words; i++) {
        a->coef[i] = le32_to_cpu(a->coef[i]);
    }
    for (i = 0; i < 17; i++) {
        for (unsigned t = 0; t < taps - 1; t++) {
            a->rev[i * a->stride + t] =
                a->coef[i * a->stride + taps - 2 - t];
        }
    }
    return true;
}

/* One unit's work on one picture: planned and stored with the BQL */
typedef struct PpUnit {
    bool run;
    unsigned u, cx, cy, sw, sh, ow, oh, lpitch, cpitch;
    bool cr_first;
    uint32_t luma, chroma;      /* the output buffers */
    PpAxis ah, av;
    uint8_t *y, *uv;
} PpUnit;

struct Vc8000dPp {
    PpUnit unit[PP_UNITS];
    unsigned w, h;              /* the decoded picture */
};

static void pp_unit_plan(IngenicA1Vc8000dState *s, PpUnit *p, unsigned u,
                         unsigned w, unsigned h)
{
    const uint32_t *dec = s->dec;
    const uint32_t *r = &dec[PP_BASE + u * PP_STRIDE];
    /* filter registers: tap counts, then the table base two words on */
    const uint32_t *t = &s->dec[u ? 0x1b9 : 0x1b6];
    uint32_t table = t[2];

    p->u = u;
    p->cx = extract32(r[PP_CROP_POS], 16, 13) * 2;
    p->cy = extract32(r[PP_CROP_POS], 0, 13) * 2;
    p->sw = extract32(r[PP_SRC_SIZE], 16, 16) * 2;
    p->sh = extract32(r[PP_SRC_SIZE], 0, 16) * 2;
    p->ow = extract32(r[PP_OUT_SIZE], 16, 16);
    p->oh = extract32(r[PP_OUT_SIZE], 0, 16);
    p->lpitch = extract32(r[PP_PITCH], 16, 16);
    p->cpitch = extract32(r[PP_PITCH], 0, 16);
    p->cr_first = r[PP_CTRL] & PP_CR_FIRST;
    p->luma = r[PP_LUMA];
    p->chroma = r[PP_CHROMA];

    if (!(r[PP_CTRL] & PP_E)) {
        return;
    }
    if (r[PP_CTRL] & PP_TILED || extract32(r[PP_CTRL], 11, 2)) {
        qemu_log_mask(LOG_UNIMP, "ingenic-a1-vc8000d: PP unit %u output "
                      "format 0x%08x\n", u, r[PP_CTRL]);
        return;
    }
    if (!p->ow || !p->oh || p->ow > MAX_PP_DIM || p->oh > MAX_PP_DIM) {
        return;
    }
    if (!p->sw || !p->sh) {
        p->sw = MIN(w, p->ow);
        p->sh = MIN(h, p->oh);
    }
    if (p->cx + p->sw > w || p->cy + p->sh > h) {
        qemu_log_mask(LOG_GUEST_ERROR, "ingenic-a1-vc8000d: PP window "
                      "%ux%u at %u,%u outside the %ux%u picture\n",
                      p->sw, p->sh, p->cx, p->cy, w, h);
        return;
    }
    if (!pp_axis_load(s, &p->ah, extract32(r[PP_SCALE_V], 25, 2),
                      extract32(dec[0x1b5], u ? 8 : 24, 8),
                      extract32(r[PP_SCALE_INV], 16, 16),
                      extract32(t[0], 0, 12), table, 0, true) ||
        !pp_axis_load(s, &p->av, extract32(r[PP_SCALE_V], 23, 2),
                      extract32(dec[0x1b5], u ? 0 : 16, 8),
                      extract32(r[PP_SCALE_INV], 0, 16),
                      extract32(t[0], 12, 12), table,
                      p->ah.coef ? 17 * p->ah.stride : 0, false)) {
        qemu_log_mask(LOG_GUEST_ERROR, "ingenic-a1-vc8000d: PP unit %u: no "
                      "filter table\n", u);
        g_free(p->ah.coef);
        g_free(p->ah.rev);
        g_free(p->av.coef);
        g_free(p->av.rev);
        p->ah.coef = p->ah.rev = p->av.coef = p->av.rev = NULL;
        return;
    }
    p->run = true;
}

Vc8000dPp *vc8000d_pp_plan(IngenicA1Vc8000dState *s, unsigned w, unsigned h)
{
    Vc8000dPp *pp = g_new0(Vc8000dPp, 1);
    unsigned u;

    pp->w = w;
    pp->h = h;
    for (u = 0; u < PP_UNITS; u++) {
        pp_unit_plan(s, &pp->unit[u], u, w, h);
    }
    return pp;
}

void vc8000d_pp_compute(Vc8000dPp *pp, const uint8_t *nv12)
{
    unsigned w = pp->w, h = pp->h, u;

    for (u = 0; u < PP_UNITS; u++) {
        PpUnit *p = &pp->unit[u];
        PpPlane luma, chroma;

        if (!p->run) {
            continue;
        }
        luma = (PpPlane){ nv12 + (size_t)p->cy * w + p->cx, p->sw, p->sh,
                          w, 1 };
        chroma = (PpPlane){ nv12 + (size_t)w * h + (size_t)(p->cy / 2) * w +
                            p->cx, p->sw / 2, p->sh / 2, w, 2 };
        p->y = g_malloc0((size_t)p->oh * MAX(p->lpitch, p->ow));
        p->uv = g_malloc0((size_t)(p->oh / 2) * MAX(p->cpitch, p->ow));
        pp_plane(&p->ah, &p->av, &luma, p->ow, p->oh, p->y, p->lpitch, 1,
                 PP_COLUMN, p->cx);
        pp_plane(&p->ah, &p->av, &chroma, p->ow / 2, p->oh / 2,
                 p->uv + p->cr_first, p->cpitch, 2, PP_COLUMN / 2, p->cx / 2);
        chroma.d++;
        pp_plane(&p->ah, &p->av, &chroma, p->ow / 2, p->oh / 2,
                 p->uv + !p->cr_first, p->cpitch, 2, PP_COLUMN / 2, p->cx / 2);
    }
}

void vc8000d_pp_store(IngenicA1Vc8000dState *s, Vc8000dPp *pp)
{
    unsigned u, j;

    for (u = 0; u < PP_UNITS; u++) {
        PpUnit *p = &pp->unit[u];

        if (!p->run || !p->y) {
            continue;
        }
        for (j = 0; j < p->oh; j++) {
            address_space_write(s->as, p->luma + (size_t)j * p->lpitch,
                                MEMTXATTRS_UNSPECIFIED,
                                p->y + (size_t)j * p->lpitch, p->ow);
        }
        for (j = 0; j < p->oh / 2; j++) {
            address_space_write(s->as, p->chroma + (size_t)j * p->cpitch,
                                MEMTXATTRS_UNSPECIFIED,
                                p->uv + (size_t)j * p->cpitch, p->ow);
        }
        trace_ingenic_a1_vc8000d_pp(u, p->sw, p->sh, p->ow, p->oh, p->luma);
    }
}

void vc8000d_pp_free(Vc8000dPp *pp)
{
    unsigned u;

    if (!pp) {
        return;
    }
    for (u = 0; u < PP_UNITS; u++) {
        g_free(pp->unit[u].ah.coef);
        g_free(pp->unit[u].ah.rev);
        g_free(pp->unit[u].av.coef);
        g_free(pp->unit[u].av.rev);
        g_free(pp->unit[u].y);
        g_free(pp->unit[u].uv);
    }
    g_free(pp);
}
