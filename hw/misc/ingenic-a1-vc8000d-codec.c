/*
 * Ingenic A1 VC8000D: the picture decoding behind the register model
 *
 * The software stack (VeriSilicon's DWL, in libimp) programs one picture
 * per run: the stream buffer and the bit the data starts at, the
 * picture's size and its output and reference addresses. The hardware
 * walks the NAL units from there, decodes every slice of the picture,
 * writes it to the output address and leaves the address behind the bytes it
 * took in the stream address register: start and length together, in all of
 * 288 pictures an A1N was given one at a time. This file does the same with
 * libavcodec when it is built in, and with a mid-grey picture when it is not.
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/bitops.h"
#include "qemu/units.h"
#include "qapi/error.h"
#include "migration/blocker.h"
#include <zlib.h>
#include "system/address-spaces.h"
#include "ingenic-a1-vc8000d-codec.h"
#include "ingenic-a1-vc8000d-slice.h"
#ifdef CONFIG_INGENIC_VDEC_AVCODEC
#include "ingenic-a1-vc8000d-avc.h"
#endif
#include "trace.h"

/* decoding modes, swreg3[31:27] */
#define MODE_H264       0x0f
#define MODE_HEVC       0x0c

/* swreg1 completion flags */
#define DEC_IRQ         BIT(8)
#define DEC_RDY         BIT(12)
#define DEC_BUF_EMPTY   BIT(14)

/* H.264 job registers, in words */
#define R_MODE          3
#define MODE_PLAIN_REF  BIT(8)  /* reference pictures are not compressed */
#define R_PICSIZE       4       /* [31:19] width/8, [18:6] height/8 */
#define R_STRM_BIT      5       /* [31:25] start bit */
#define R_STRM_LEN      6
#define R_OUT           0x41    /* the picture's luma base */
#define R_OUT_CHROMA    0x63
#define R_STRM_BASE     0xa9    /* the ring's base, then the read position */
#define R_RING_SIZE     0x102
#define R_RING_OFFSET   0x103
#define R_REF_STRIDE    0x13a   /* luma [31:16], chroma [15:0] */

#define MAX_STREAM      (8 * MiB)
#define MAX_DIM         4096

/* A stream's decoder state; the stream is found by its ring's address */
typedef struct StreamCtx {
    uint32_t base;
#ifdef CONFIG_INGENIC_VDEC_AVCODEC
    Vc8000dAvc *avc;
#endif
    GByteArray *ps[3];  /* VPS (HEVC), SPS, PPS */
    bool hevc;
    uint64_t used;
    bool slices;        /* fed by slices alone: sl is its view of the stream */
    SliceState sl;
    uint64_t cost;      /* pixels its decoder may hold, see ctx_budget() */
} StreamCtx;

#define MAX_STREAMS     32
#define LOOKBACK        8192
/*
 * What all the decoders together may hold: pictures of a decoder's size, as
 * many as its table and the output queue can name. Sixteen 1920x1088
 * streams and two 3840x2160 ones are 900M, a 4096x4096 one 302M.
 */
#define CTX_PICS        SLICE_PICS
#define CTX_BUDGET      (1ull << 30)
/* the parameter sets of any real stream are under 2 KiB */
#define PS_MAX          (16 * KiB)

struct Vc8000dCodec {
    IngenicA1Vc8000dState *s;
    StreamCtx ctx[MAX_STREAMS];
    uint64_t clock;
    Error *blocker;     /* libavcodec holds the pictures, not guest RAM */
};

struct Vc8000dJob {
    Vc8000dCodec *c;
    StreamCtx *x;
    bool hevc;
    bool ok;            /* the decoder gave a picture */
    uint32_t base, ring, off, len, out, out_uv;
    uint32_t ref_stride;    /* of the tiles; 0: raster */
    unsigned w, h, nslices;
    size_t end;
    bool planned;       /* all is a stream of our own, plan holds its table */
    bool nodec;         /* slices that could not be taken: grey */
    SlicePlan plan;
    GByteArray *all;
    uint8_t *img;       /* the picture, NV12 */
    uint32_t crc_y, crc_uv;
    Vc8000dPp *pp;
};

typedef struct Nal {
    size_t start;       /* of the 00 00 [00] 01 prefix */
    size_t data;        /* first byte after the prefix: the NAL header */
    size_t end;         /* where the next prefix starts, or the buffer's end */
} Nal;

static void slice_ctx_free(StreamCtx *x)
{
    if (x->slices) {
        slice_state_clear(&x->sl);
        x->slices = false;
    }
}

/* The decoder of x forgotten: what it has made stays in guest memory */
static void ctx_drop(StreamCtx *x)
{
#ifdef CONFIG_INGENIC_VDEC_AVCODEC
    vc8000d_avc_close(x->avc);
    x->avc = NULL;
#endif
    slice_ctx_free(x);
    for (unsigned i = 0; i < 3; i++) {
        if (x->ps[i]) {
            g_byte_array_free(x->ps[i], true);
            x->ps[i] = NULL;
        }
    }
    x->cost = 0;
    x->used = 0;
}

/*
 * x is to decode w x h pictures: the least recently used of the others go
 * until all fit. None is in a job, as the one in flight is the only one
 * that could use one and jobs are planned with none in flight.
 */
static void ctx_budget(Vc8000dCodec *c, StreamCtx *x, unsigned w, unsigned h)
{
    uint64_t total;

    x->cost = (uint64_t)w * h * CTX_PICS;
    for (;;) {
        StreamCtx *old = NULL;
        unsigned i;

        total = 0;
        for (i = 0; i < MAX_STREAMS; i++) {
            StreamCtx *y = &c->ctx[i];

            total += y->cost;
            if (y != x && y->cost && (!old || y->used < old->used)) {
                old = y;
            }
        }
        if (total <= CTX_BUDGET || !old) {
            return;
        }
        ctx_drop(old);
    }
}

Vc8000dCodec *vc8000d_codec_new(IngenicA1Vc8000dState *s)
{
    Vc8000dCodec *c = g_new0(Vc8000dCodec, 1);

    c->s = s;
    return c;
}

void vc8000d_codec_reset(Vc8000dCodec *c)
{
    unsigned i, j;

    for (i = 0; i < MAX_STREAMS; i++) {
        StreamCtx *x = &c->ctx[i];

#ifdef CONFIG_INGENIC_VDEC_AVCODEC
        vc8000d_avc_close(x->avc);
        x->avc = NULL;
#endif
        for (j = 0; j < 3; j++) {
            if (x->ps[j]) {
                g_byte_array_set_size(x->ps[j], 0);
            }
        }
        x->used = 0;
        slice_ctx_free(x);
    }
    if (c->blocker) {
        migrate_del_blocker(&c->blocker);
    }
}

static StreamCtx *ctx_get(Vc8000dCodec *c, uint32_t base)
{
    StreamCtx *x, *old = &c->ctx[0];
    unsigned i;

    for (i = 0; i < MAX_STREAMS; i++) {
        x = &c->ctx[i];
        if (x->ps[0] && x->base == base) {
            x->used = ++c->clock;
            return x;
        }
        if (x->used < old->used) {
            old = x;
        }
    }
    x = old;
#ifdef CONFIG_INGENIC_VDEC_AVCODEC
    vc8000d_avc_close(x->avc);
    x->avc = NULL;
#endif
    slice_ctx_free(x);
    for (i = 0; i < 3; i++) {
        if (!x->ps[i]) {
            x->ps[i] = g_byte_array_new();
        }
        g_byte_array_set_size(x->ps[i], 0);
    }
    x->base = base;
    x->used = ++c->clock;
    return x;
}

/* n bytes of the ring from offset off, wrapping at its end */
static void ring_read(AddressSpace *as, uint32_t base, uint32_t ring,
                      uint32_t off, uint8_t *dst, size_t n)
{
    if (!ring) {
        address_space_read(as, base + off, MEMTXATTRS_UNSPECIFIED, dst, n);
        return;
    }
    off %= ring;
    if (off + n > ring) {
        uint32_t first = ring - off;

        address_space_read(as, base + off, MEMTXATTRS_UNSPECIFIED, dst, first);
        address_space_read(as, base, MEMTXATTRS_UNSPECIFIED, dst + first,
                           n - first);
    } else {
        address_space_read(as, base + off, MEMTXATTRS_UNSPECIFIED, dst, n);
    }
}

/* The next NAL's prefix at or after from; false when there is none */
static bool nal_next(const uint8_t *b, size_t len, size_t from, Nal *n)
{
    size_t i;

    for (i = from; i + 3 <= len; i++) {
        if (b[i + 2] > 1) {
            /* no prefix starts at i, i + 1 or i + 2 */
            i += 2;
            continue;
        }
        if (b[i] == 0 && b[i + 1] == 0 && b[i + 2] == 1) {
            size_t j, st = i;

            while (st > from && b[st - 1] == 0) {
                st--;
            }
            n->start = st;
            n->data = i + 3;
            for (j = n->data; j + 3 <= len; j++) {
                if (b[j + 2] > 1) {
                    j += 2;
                } else if (b[j] == 0 && b[j + 1] == 0 && b[j + 2] == 1) {
                    break;
                }
            }
            n->end = j + 3 <= len ? j : len;
            while (n->end > n->data && b[n->end - 1] == 0 && j + 3 <= len) {
                n->end--;
            }
            n->end = n->end < n->data ? n->data : n->end;
            return true;
        }
    }
    return false;
}

/* first_mb_in_slice, ue(v), of the slice whose NAL header is at p */
static unsigned first_mb(const uint8_t *p, size_t avail)
{
    unsigned zeros = 0, v = 0, i;
    size_t bit = 0, nbits = avail * 8;

    while (bit < nbits && !((p[bit >> 3] >> (7 - (bit & 7))) & 1)) {
        zeros++;
        bit++;
    }
    if (zeros > 24 || bit + zeros >= nbits) {
        return 0;
    }
    bit++;
    for (i = 0; i < zeros; i++, bit++) {
        v = (v << 1) | ((p[bit >> 3] >> (7 - (bit & 7))) & 1);
    }
    return (1u << zeros) - 1 + v;
}

static void put_nal(GByteArray *a, const uint8_t *b, const Nal *n)
{
    static const uint8_t sc[4] = { 0, 0, 0, 1 };

    g_byte_array_append(a, sc, 4);
    g_byte_array_append(a, b + n->data, n->end - n->data);
}

static uint8_t *nv12_grey(unsigned w, unsigned h)
{
    size_t n = (size_t)w * h * 3 / 2;
    uint8_t *img = g_malloc(MAX(n, 1));

    memset(img, 0x80, n);
    return img;
}

#ifdef CONFIG_INGENIC_VDEC_AVCODEC
/* The picture as NV12, w x h of coded macroblocks */
static uint8_t *nv12_pack(const Vc8000dPicture *pic, unsigned w, unsigned h)
{
    uint8_t *img = g_malloc0((size_t)w * h * 3 / 2);
    uint8_t *uv = img + (size_t)w * h;
    unsigned x, y, cw = MIN(w, pic->width), ch = MIN(h, pic->height);

    for (y = 0; y < ch; y++) {
        memcpy(img + (size_t)y * w, pic->data[0] + (size_t)y * pic->linesize[0],
               cw);
    }
    for (y = 0; y < ch / 2; y++) {
        const uint8_t *cb = pic->data[1] + (size_t)y * pic->linesize[1];
        const uint8_t *cr = pic->data[2] + (size_t)y * pic->linesize[2];

        for (x = 0; x < cw / 2; x++) {
            uv[(size_t)y * w + 2 * x] = cb[x];
            uv[(size_t)y * w + 2 * x + 1] = cr[x];
        }
    }
    return img;
}
#endif

/* What differs between the two bitstreams' NAL units */
typedef struct NalKind {
    unsigned hdr;                               /* NAL header bytes */
    unsigned (*type)(const uint8_t *nal);
    bool (*is_slice)(unsigned type);
    int (*param)(unsigned type);                /* index into ps[], or -1 */
    bool (*first)(const uint8_t *nal, size_t avail);    /* starts a picture */
} NalKind;

static unsigned h264_type(const uint8_t *nal)
{
    return nal[0] & 0x1f;
}

static bool h264_is_slice(unsigned type)
{
    return type == 1 || type == 5;
}

static int h264_param(unsigned type)
{
    return type == 7 ? 1 : type == 8 ? 2 : -1;
}

static bool h264_first(const uint8_t *nal, size_t avail)
{
    return first_mb(nal + 1, avail - 1) == 0;
}

static unsigned hevc_type(const uint8_t *nal)
{
    return (nal[0] >> 1) & 0x3f;
}

static bool hevc_is_slice(unsigned type)
{
    return type < 32;
}

static int hevc_param(unsigned type)
{
    return type >= 32 && type <= 34 ? type - 32 : -1;
}

/* first_slice_segment_in_pic_flag, the first bit after the NAL header */
static bool hevc_first(const uint8_t *nal, size_t avail)
{
    return avail > 2 && (nal[2] & 0x80);
}

static const NalKind h264_kind = {
    1, h264_type, h264_is_slice, h264_param, h264_first,
};

static const NalKind hevc_kind = {
    2, hevc_type, hevc_is_slice, hevc_param, hevc_first,
};

/* The parameter sets of the AU the slices at off belong to */
static void learn_params(Vc8000dCodec *c, StreamCtx *x, const NalKind *k,
                         uint32_t base, uint32_t ring, uint32_t off)
{
    uint32_t back = ring ? MIN(LOOKBACK, ring) : MIN(LOOKBACK, off);
    uint8_t *b = g_malloc(back + 4);
    size_t cur = 0;
    Nal n;

    ring_read(c->s->as, base, ring, ring ? off + ring - back : off - back, b,
              back);
    while (nal_next(b, back, cur, &n)) {
        int p = n.data + k->hdr <= n.end ? k->param(k->type(b + n.data)) : -1;

        if (p >= 0 && n.end - n.data <= PS_MAX) {
            g_byte_array_set_size(x->ps[p], 0);
            put_nal(x->ps[p], b, &n);
        }
        cur = n.end;
    }
    g_free(b);
}

void vc8000d_job_free(Vc8000dJob *j)
{
    slice_plan_clear(&j->plan);
    g_byte_array_free(j->all, true);
    g_free(j->img);
    vc8000d_pp_free(j->pp);
    g_free(j);
}

void vc8000d_job_compute(Vc8000dJob *j)
{
    size_t n = (size_t)j->w * j->h;

#ifdef CONFIG_INGENIC_VDEC_AVCODEC
    StreamCtx *x = j->x;

    if (j->planned && j->plan.reopen) {
        vc8000d_avc_close(x->avc);
        x->avc = NULL;
    }
    if (j->nslices && !j->nodec && !x->avc) {
        x->avc = vc8000d_avc_open(j->hevc);
        if (j->planned && !j->hevc) {
            vc8000d_avc_capture(x->avc);
        }
    }
    if (j->nslices && !j->nodec && x->avc) {
        Vc8000dPicture pic;

        if (j->planned && j->plan.pre) {
            unsigned i;

            for (i = 0; i < j->plan.pre->len; i++) {
                GByteArray *g = g_ptr_array_index(j->plan.pre, i);

                vc8000d_avc_feed(x->avc, g->data, g->len);
            }
        }
        j->ok = vc8000d_avc_decode(x->avc, j->all->data, j->all->len, &pic);
        if (j->ok) {
            j->img = nv12_pack(&pic, j->w, j->h);
        }
    }
#endif
    if (j->nslices && !j->img) {
        j->img = nv12_grey(j->w, j->h);
    }
    if (j->img) {
        j->crc_y = crc32(0, j->img, n);
        j->crc_uv = crc32(0, j->img + n, n / 2);
        vc8000d_pp_compute(j->pp, j->img);
    }
}

/*
 * A plane of rows of w bytes as the part writes a picture that is not
 * compressed: 4x4 bytes after 4x4 bytes, a row of them every stride bytes
 */
static void tiles_store(AddressSpace *as, uint32_t addr, uint32_t stride,
                        const uint8_t *img, unsigned w, unsigned rows)
{
    g_autofree uint8_t *line = g_malloc((size_t)w * 4);

    for (unsigned y = 0; y < rows; y += 4) {
        const uint8_t *src = img + (size_t)y * w;

        for (unsigned x = 0; x < w; x += 4) {
            for (unsigned k = 0; k < 4; k++) {
                /* a picture whose rows are no multiple of four has grey */
                if (y + k < rows) {
                    memcpy(line + 4 * x + 4 * k, src + k * w + x, 4);
                } else {
                    memset(line + 4 * x + 4 * k, 0x80, 4);
                }
            }
        }
        address_space_write(as, addr + (hwaddr)(y / 4) * stride,
                            MEMTXATTRS_UNSPECIFIED, line, (size_t)w * 4);
    }
}

void vc8000d_job_finish(Vc8000dJob *j)
{
    IngenicA1Vc8000dState *s = j->c->s;
    uint32_t *r = s->dec;

    if (j->nslices) {
        size_t n = (size_t)j->w * j->h;

        if (!j->ok) {
#ifdef CONFIG_INGENIC_VDEC_AVCODEC
            StreamCtx *x = j->x;

            if (x->avc) {
                qemu_log_mask(LOG_GUEST_ERROR, "ingenic-a1-vc8000d: no "
                              "picture for the job at 0x%x, %u bytes, %u "
                              "slices, parameter sets %u/%u/%u bytes\n",
                              j->base + j->off, j->len, j->nslices,
                              x->ps[0]->len, x->ps[1]->len, x->ps[2]->len);
            } else
#endif
            if (!s->warned_nodec) {
                qemu_log_mask(LOG_UNIMP, "ingenic-a1-vc8000d: no libavcodec, "
                              "pictures are grey\n");
                s->warned_nodec = true;
            }
        }
        if (j->ref_stride) {
            tiles_store(s->as, j->out, j->ref_stride >> 16, j->img, j->w,
                        j->h);
            tiles_store(s->as, j->out_uv, j->ref_stride & 0xffff, j->img + n,
                        j->w, j->h / 2);
        } else {
            address_space_write(s->as, j->out, MEMTXATTRS_UNSPECIFIED, j->img,
                                n);
            address_space_write(s->as, j->out_uv, MEMTXATTRS_UNSPECIFIED,
                                j->img + n, n / 2);
        }
        if (j->ok) {
            trace_ingenic_a1_vc8000d_pic(j->out, j->w, j->h, j->crc_y,
                                         j->crc_uv);
        }
        vc8000d_pp_store(s, j->pp);
        if (j->planned) {
            slice_commit(&j->x->sl, &j->plan);
        }
        r[1] |= DEC_RDY;
    } else {
        r[1] |= DEC_BUF_EMPTY;
    }
    if (j->ring) {
        r[R_STRM_BASE] = j->base + (j->off + j->end) % j->ring;
    } else {
        r[R_STRM_BASE] = j->base + j->off + j->end;
    }
}

/*
 * Whether a NAL found where parameter sets would be is one: the ring before
 * a job's window is whatever the buffer held before, and a stateless
 * driver's ring has the stream only in the window
 */
static bool param_plausible(const NalKind *k, const uint8_t *nal, size_t len)
{
    static const uint8_t profiles[] = { 44, 66, 77, 83, 86, 88, 100, 110, 118,
                                        122, 128, 134, 135, 138, 139, 244 };

    if (len < k->hdr + 1) {
        return false;
    }
    if (k->hdr == 2) {
        /* forbidden bit, layer id and temporal id plus 1 */
        return !(nal[0] & 0x81) && !(nal[1] & 0xf8) && (nal[1] & 7);
    }
    if ((nal[0] & 0x80) || !(nal[0] & 0x60)) {
        return false;
    }
    if ((nal[0] & 0x1f) == 7) {
        return len >= 4 && nal[3] &&
               memchr(profiles, nal[1], sizeof(profiles));
    }
    return true;
}

/* The parameter sets of the job's view: the ring before it and its window */
static bool has_params(Vc8000dCodec *c, const NalKind *k, uint32_t base,
                       uint32_t ring, uint32_t off, const uint8_t *win,
                       size_t len)
{
    uint32_t back = ring ? MIN(LOOKBACK, ring) : MIN(LOOKBACK, off);
    g_autofree uint8_t *lb = g_malloc(back + 4);
    unsigned seen = 0, pass;
    Nal n;

    ring_read(c->s->as, base, ring, ring ? off + ring - back : off - back, lb,
              back);
    for (pass = 0; pass < 2; pass++) {
        const uint8_t *b = pass ? win : lb;
        size_t l = pass ? len : back, cur = 0;

        while (nal_next(b, l, cur, &n)) {
            int p = n.data + k->hdr <= n.end ? k->param(k->type(b + n.data)) :
                                               -1;

            if (p >= 0 && !param_plausible(k, b + n.data, n.end - n.data)) {
                p = -1;
            }
            if (p >= 0) {
                seen |= 1u << p;
            }
            cur = n.end;
        }
    }
    return (seen & 6) == 6;
}

static void slice_mem_read(void *opaque, uint32_t addr, void *dst, size_t len)
{
    memset(dst, 0, len);
    address_space_read(opaque, addr, MEMTXATTRS_UNSPECIFIED, dst, len);
}

/* The decoder a slices-only job belongs to: the one that has its references */
static StreamCtx *slice_ctx_pick(Vc8000dCodec *c, bool hevc,
                                 const uint32_t *r)
{
    StreamCtx *best = NULL, *old = &c->ctx[0], *x;
    int score = 0;
    unsigned i;

    for (i = 0; i < MAX_STREAMS; i++) {
        x = &c->ctx[i];
        if (x->slices && x->hevc == hevc) {
            int sc = slice_score(&x->sl, r, hevc);

            if (sc > score) {
                score = sc;
                best = x;
            }
        }
        if (x->used < old->used) {
            old = x;
        }
    }
    if (!best) {
        /* a picture without references: the decoder that made its buffer */
        for (i = 0; i < MAX_STREAMS; i++) {
            x = &c->ctx[i];
            if (x->slices && x->hevc == hevc && slice_owns(&x->sl, r, hevc)) {
                best = x;
                break;
            }
        }
    }
    if (!best) {
        best = old;
#ifdef CONFIG_INGENIC_VDEC_AVCODEC
        vc8000d_avc_close(best->avc);
        best->avc = NULL;
#endif
        slice_ctx_free(best);
        for (i = 0; i < 3; i++) {
            if (!best->ps[i]) {
                best->ps[i] = g_byte_array_new();
            }
            g_byte_array_set_size(best->ps[i], 0);
        }
        best->base = ~0u;
        best->hevc = hevc;
        best->slices = true;
        slice_state_init(&best->sl);
        best->sl.hevc = hevc;
    }
    best->used = ++c->clock;
    return best;
}

static Vc8000dJob *picture_job(Vc8000dCodec *c, bool hevc)
{
    const NalKind *k = hevc ? &hevc_kind : &h264_kind;
    IngenicA1Vc8000dState *s = c->s;
    uint32_t *r = s->dec;
    uint32_t base = r[R_STRM_BASE];
    uint32_t ring = r[R_RING_SIZE];
    unsigned skip = extract32(r[R_STRM_BIT], 25, 7) / 8;
    uint32_t off = ring ? (r[R_RING_OFFSET] + skip) % ring : skip;
    uint32_t len = MIN(r[R_STRM_LEN], MAX_STREAM);
    unsigned w = extract32(r[R_PICSIZE], 19, 13) * 8;
    unsigned h = extract32(r[R_PICSIZE], 6, 13) * 8;
    StreamCtx *x;
    GByteArray *pkt = g_byte_array_new();
    bool sliced = false;
    Vc8000dJob *j;
    uint8_t *b;
    size_t cur = 0, end;
    unsigned nslices = 0, i;
    Nal n;

    len = len > skip ? len - skip : 0;
    if (w > MAX_DIM || h > MAX_DIM) {
        qemu_log_mask(LOG_GUEST_ERROR, "ingenic-a1-vc8000d: %ux%u picture\n",
                      w, h);
        r[1] |= DEC_BUF_EMPTY;
        g_byte_array_free(pkt, true);
        return NULL;
    }
    b = g_malloc(len + 4);
    ring_read(s->as, base, ring, off, b, len);
    if (!has_params(c, k, base, ring, off, b, len)) {
        /* a ring of its own that libimp filled before has them already */
        x = NULL;
        for (i = 0; i < MAX_STREAMS; i++) {
            if (c->ctx[i].ps[0] && !c->ctx[i].slices &&
                c->ctx[i].base == base && c->ctx[i].ps[1]->len &&
                c->ctx[i].ps[2]->len) {
                x = &c->ctx[i];
            }
        }
        sliced = !x;
    }
    if (sliced) {
        x = slice_ctx_pick(c, hevc, r);
    } else {
        x = ctx_get(c, base);
        if (x->hevc != hevc) {
#ifdef CONFIG_INGENIC_VDEC_AVCODEC
            vc8000d_avc_close(x->avc);
            x->avc = NULL;
#endif
            x->hevc = hevc;
        }
        learn_params(c, x, k, base, ring, off);
    }
    end = len;
    while (nal_next(b, len, cur, &n)) {
        unsigned type;
        int p;

        if (n.data + k->hdr > n.end) {
            cur = n.end;
            continue;
        }
        type = k->type(b + n.data);
        p = k->param(type);
        trace_ingenic_a1_vc8000d_nal(type, n.start, n.data, n.end);
        if (p >= 0 && n.end - n.data <= PS_MAX) {
            g_byte_array_set_size(x->ps[p], 0);
            put_nal(x->ps[p], b, &n);
        }
        if (k->is_slice(type)) {
            if (nslices && k->first(b + n.data, n.end - n.data)) {
                end = n.start;
                break;
            }
            put_nal(pkt, b, &n);
            nslices++;
        } else if (nslices && (p >= 0 || type == (hevc ? 35 : 9) ||
                               type == (hevc ? 39 : 6))) {
            end = n.start;
            break;
        }
        cur = n.end;
    }
    trace_ingenic_a1_vc8000d_job(hevc ? MODE_HEVC : MODE_H264, base + off, len,
                                 r[R_OUT]);

    j = g_new0(Vc8000dJob, 1);
    j->c = c;
    j->x = x;
    j->hevc = hevc;
    j->base = base;
    j->ring = ring;
    j->off = off;
    j->len = len;
    j->out = r[R_OUT];
    j->out_uv = r[R_OUT_CHROMA];
    /* libimp has them compressed, in a form nobody reads: raster will do */
    j->ref_stride = r[R_MODE] & MODE_PLAIN_REF ? r[R_REF_STRIDE] : 0;
    j->all = g_byte_array_new();
    if (sliced && nslices) {
        if (slice_plan(&x->sl, r, hevc, b, len, slice_mem_read, s->as,
                       &j->plan)) {
            j->planned = true;
            nslices = j->plan.slices;
            end = j->plan.end;
            w = j->plan.w;
            h = j->plan.h;
            g_byte_array_append(j->all, j->plan.pkt->data, j->plan.pkt->len);
            if (j->plan.hazard) {
                qemu_log_mask(LOG_GUEST_ERROR, "ingenic-a1-vc8000d: the job "
                              "at 0x%x takes motion vectors from a picture "
                              "the decoder lacks: the picture will differ "
                              "from the core's\n", j->out);
            }
            if (j->plan.missing) {
                qemu_log_mask(LOG_GUEST_ERROR, "ingenic-a1-vc8000d: %u "
                              "reference(s) of the job at 0x%x are not in "
                              "the decoder\n", j->plan.missing, j->out);
            }
        } else {
            j->nodec = true;
        }
    }
    j->w = w;
    j->h = h;
    j->nslices = nslices;
    if (nslices) {
        ctx_budget(c, x, w, h);
    }
    j->end = end;
    if (nslices) {
        j->pp = vc8000d_pp_plan(s, w, h);
        if (!sliced) {
            for (i = 0; i < 3; i++) {
                g_byte_array_append(j->all, x->ps[i]->data, x->ps[i]->len);
            }
            g_byte_array_append(j->all, pkt->data, pkt->len);
        }
    }
    g_byte_array_free(pkt, true);
    g_free(b);

#ifdef CONFIG_INGENIC_VDEC_AVCODEC
    /*
     * A decoder fed slices alone is not missed in a snapshot: its pictures
     * are in guest memory and its table is rebuilt from the registers.
     */
    if (nslices && !sliced && !c->blocker) {
        error_setg(&c->blocker, "ingenic-a1-vc8000d: a decoder holds the "
                   "reference pictures");
        if (migrate_add_blocker(&c->blocker, NULL) < 0) {
            error_free(c->blocker);
            c->blocker = NULL;
        }
    }
#endif
    return j;
}

Vc8000dJob *vc8000d_job_new(IngenicA1Vc8000dState *s)
{
    Vc8000dCodec *c = s->codec;

    s->dec[1] &= ~(DEC_RDY | DEC_BUF_EMPTY);
    switch (s->dec[R_MODE] >> 27) {
    case MODE_H264:
        return picture_job(c, false);
    case MODE_HEVC:
        return picture_job(c, true);
    default:
        {
            unsigned i;

            for (i = 0; i < VC8000D_DEC_WORDS; i++) {
                if (s->dec[i]) {
                    trace_ingenic_a1_vc8000d_reg(i, s->dec[i]);
                }
            }
        }
        qemu_log_mask(LOG_UNIMP, "ingenic-a1-vc8000d: decoding mode 0x%x\n",
                      s->dec[R_MODE] >> 27);
        s->dec[1] |= DEC_RDY;
    }
    return NULL;
}
