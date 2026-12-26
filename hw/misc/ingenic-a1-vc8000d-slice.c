/*
 * Ingenic A1 VC8000D: pictures from slices alone
 *
 * The core reads a slice header itself, from the bit the registers name,
 * and takes what it can't read from registers: the lengths of the fields it
 * skips (frame_num, picture order count, the reference marking), the
 * parameter sets' flags and the reference lists. libavcodec has none of
 * that, so every job gets a stream of our own: parameter sets written
 * from the registers, the slice headers read with those lengths and written
 * again for those parameter sets, the slice data behind the header copied
 * byte for byte.
 *
 * What the registers hold is mainline's G2 (HEVC) layout with
 * the A1's differences. Where a field's place or meaning is a conclusion
 * from recordings of an A1N's jobs, and not from mainline's driver, a comment
 * says so.
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/bitops.h"
#include "ingenic-a1-vc8000d-slice.h"

#define MAX_SLICES      256

/* RBSP bit reader; reading past the end sets err and gives zeros */
typedef struct BR {
    const uint8_t *d;
    size_t nbits, pos;
    bool err;
} BR;

static unsigned br_u(BR *b, unsigned n)
{
    unsigned v = 0;

    while (n--) {
        if (b->pos >= b->nbits) {
            b->err = true;
            return 0;
        }
        v = (v << 1) | ((b->d[b->pos >> 3] >> (7 - (b->pos & 7))) & 1);
        b->pos++;
    }
    return v;
}

static unsigned br_ue(BR *b)
{
    unsigned zeros = 0;

    while (!br_u(b, 1)) {
        if (b->err || ++zeros > 31) {
            b->err = true;
            return 0;
        }
    }
    return zeros ? ((1u << zeros) - 1 + br_u(b, zeros)) : 0;
}

static int br_se(BR *b)
{
    unsigned v = br_ue(b);

    return (v & 1) ? (int)((v + 1) >> 1) : -(int)(v >> 1);
}

/* RBSP bit writer */
typedef struct BW {
    GByteArray *a;
    size_t n;
} BW;

static void bw_bit(BW *w, unsigned bit)
{
    if (!(w->n & 7)) {
        guint8 z = 0;

        g_byte_array_append(w->a, &z, 1);
    }
    w->a->data[w->n >> 3] |= (bit & 1) << (7 - (w->n & 7));
    w->n++;
}

static void bw_u(BW *w, unsigned n, uint32_t v)
{
    while (n--) {
        bw_bit(w, v >> n);
    }
}

static void bw_ue(BW *w, uint32_t v)
{
    unsigned n = 0;

    v++;
    while ((v >> n) > 1) {
        n++;
    }
    bw_u(w, n, 0);
    bw_u(w, n + 1, v);
}

static void bw_se(BW *w, int v)
{
    bw_ue(w, v > 0 ? 2 * v - 1 : -2 * v);
}

/* the bits of r from from to to, copied */
static void bw_copy(BW *w, const BR *r, size_t from, size_t to)
{
    for (; from < to; from++) {
        bw_bit(w, (r->d[from >> 3] >> (7 - (from & 7))) & 1);
    }
}

static void bw_trailing(BW *w)
{
    bw_bit(w, 1);
    while (w->n & 7) {
        bw_bit(w, 0);
    }
}

/* Annex B NAL: start code, header bytes, the RBSP with emulation prevention */
static void nal_put(GByteArray *out, const uint8_t *hdr, unsigned nhdr,
                    const uint8_t *rbsp, size_t n)
{
    static const uint8_t sc[4] = { 0, 0, 0, 1 };
    unsigned zeros = 0;
    size_t i;

    g_byte_array_append(out, sc, 4);
    g_byte_array_append(out, hdr, nhdr);
    for (i = 0; i < n; i++) {
        if (zeros >= 2 && rbsp[i] <= 3) {
            static const uint8_t e = 3;

            g_byte_array_append(out, &e, 1);
            zeros = 0;
        }
        g_byte_array_append(out, &rbsp[i], 1);
        zeros = rbsp[i] ? 0 : zeros + 1;
    }
}

/* The RBSP of the NAL payload p, len bytes (after the NAL header) */
static GByteArray *rbsp_of(const uint8_t *p, size_t len)
{
    GByteArray *a = g_byte_array_sized_new(len);
    size_t i;

    for (i = 0; i < len; i++) {
        if (i >= 2 && p[i] == 3 && !p[i - 1] && !p[i - 2] && i + 1 < len + 1) {
            /* 00 00 03 xx: the 03 is not data (also at the very end) */
            continue;
        }
        g_byte_array_append(a, &p[i], 1);
    }
    return a;
}

typedef struct Nal {
    size_t data, end;   /* the NAL header, the byte after the last */
} Nal;

/* The NAL units of win, found by their start codes */
static unsigned nals_find(const uint8_t *b, size_t len, Nal *nal, unsigned max)
{
    unsigned n = 0;
    size_t i = 0;

    while (i + 3 <= len && n < max) {
        size_t j;

        if (b[i] || b[i + 1] || b[i + 2] != 1) {
            i++;
            continue;
        }
        for (j = i + 3; j + 3 <= len; j++) {
            if (!b[j] && !b[j + 1] && b[j + 2] == 1) {
                break;
            }
        }
        nal[n].data = i + 3;
        nal[n].end = j + 3 <= len ? j : len;
        while (nal[n].end > nal[n].data && !b[nal[n].end - 1] &&
               j + 3 <= len) {
            nal[n].end--;
        }
        n++;
        i = j;
    }
    return n;
}

void slice_state_init(SliceState *st)
{
    memset(st, 0, sizeof(*st));
    st->sps = g_byte_array_new();
    st->pps = g_byte_array_new();
}

void slice_state_clear(SliceState *st)
{
    if (st->sps) {
        g_byte_array_free(st->sps, true);
    }
    if (st->pps) {
        g_byte_array_free(st->pps, true);
    }
    memset(st, 0, sizeof(*st));
}

void slice_plan_clear(SlicePlan *pl)
{
    if (pl->pkt) {
        g_byte_array_free(pl->pkt, true);
    }
    if (pl->sps) {
        g_byte_array_free(pl->sps, true);
    }
    if (pl->pps) {
        g_byte_array_free(pl->pps, true);
    }
    memset(pl, 0, sizeof(*pl));
}

static int sext(unsigned v, unsigned bits)
{
    return sextract32(v, 0, bits);
}

static unsigned ceil_log2(unsigned v)
{
    unsigned n = 0;

    while ((1u << n) < v) {
        n++;
    }
    return n;
}

/* ---- HEVC (G2 layout, the A1's differences by recordings of an A1N) ---- */

#define HV_DPB          16
#define HV_REG_LIST     14      /* three entries a word: list 0 low, list 1 */
#define HV_REG_POC      46      /* 8-bit differences, four a word, 0 high */
#define HV_REG_LT       38      /* [15:0], entry 0 in bit 15 as the G2 */
#define HV_REG_REF      67      /* luma, then +2 each; chroma 34 words on */
#define HV_REG_OUT      65

typedef struct HevcPs {
    unsigned w, h, nref;
    unsigned log2_ctb, log2_min_cb, log2_min_tb, log2_max_tb;
    unsigned depth_inter, depth_intra;
    bool scaling, amp, sao, pcm, pcm_lf_off, tmvp, strong, sign_hide;
    bool cabac_init, dep_slices, ext_hdr, wpred, wbi, tiles, wpp, list_mod;
    bool cu_qpd, const_intra, tskip, bypass, slice_chqp, dbk_ctrl;
    bool dbk_override, dbk_off, lf_slices, lf_tiles;
    unsigned extra_bits, qpd_depth, init_qp, tile_cols, tile_rows;
    unsigned pcm_min, pcm_max, pcm_bd_y, pcm_bd_c, merge_lvl;
    int cb_off, cr_off, beta, tc;
    unsigned ref0, ref1, skip;
} HevcPs;

static void hevc_regs(const uint32_t *r, HevcPs *p)
{
    /* reg 4 counts minimum coding blocks; reg 20 4x4 blocks, as the G2 */
    p->w = extract32(r[20], 16, 12) * 4;
    p->h = extract32(r[20], 0, 12) * 4;
    p->nref = extract32(r[4], 0, 5);
    p->scaling = extract32(r[5], 24, 1);
    p->cb_off = sext(extract32(r[5], 19, 5), 5);
    p->cr_off = sext(extract32(r[5], 14, 5), 5);
    p->sign_hide = extract32(r[5], 12, 1);
    p->tmvp = extract32(r[5], 11, 1);
    p->qpd_depth = extract32(r[5], 5, 6);
    p->cu_qpd = extract32(r[5], 4, 1);
    p->cabac_init = extract32(r[7], 31, 1);
    p->wpred = extract32(r[7], 28, 1);
    p->wbi = extract32(r[7], 26, 2) != 0;
    p->lf_slices = extract32(r[7], 25, 1);
    p->lf_tiles = extract32(r[7], 24, 1);
    p->amp = extract32(r[7], 23, 1);
    p->sao = extract32(r[7], 22, 1);
    p->pcm_lf_off = extract32(r[7], 21, 1);
    p->slice_chqp = extract32(r[7], 20, 1);
    p->dep_slices = extract32(r[7], 19, 1);
    p->dbk_override = extract32(r[7], 18, 1);
    p->strong = extract32(r[7], 17, 1);
    p->beta = sext(extract32(r[7], 12, 5), 5);
    p->tc = sext(extract32(r[7], 7, 5), 5);
    p->ext_hdr = extract32(r[7], 6, 1);
    p->extra_bits = extract32(r[7], 3, 3);
    p->const_intra = extract32(r[8], 31, 1);
    p->dbk_ctrl = extract32(r[8], 30, 1);
    p->pcm_bd_y = extract32(r[8], 12, 4);
    p->pcm_bd_c = extract32(r[8], 8, 4);
    p->ref1 = extract32(r[9], 19, 5);
    p->ref0 = extract32(r[9], 14, 5);
    p->skip = extract32(r[9], 0, 14);
    p->tile_cols = extract32(r[10], 17, 7);
    p->tile_rows = extract32(r[10], 12, 5);
    p->tiles = extract32(r[10], 1, 1);
    p->wpp = extract32(r[10], 0, 1);
    p->log2_min_cb = extract32(r[12], 13, 3);
    p->log2_ctb = extract32(r[12], 10, 3);
    p->pcm_min = extract32(r[12], 7, 3);
    p->pcm_max = extract32(r[12], 4, 3);
    p->pcm = extract32(r[12], 3, 1);
    p->tskip = extract32(r[12], 2, 1);
    p->bypass = extract32(r[12], 1, 1);
    p->list_mod = extract32(r[12], 0, 1);
    p->init_qp = extract32(r[13], 24, 7);
    p->log2_min_tb = extract32(r[13], 13, 3);
    p->log2_max_tb = extract32(r[13], 10, 3);
    p->depth_intra = extract32(r[13], 7, 3);
    p->depth_inter = extract32(r[13], 4, 3);
    p->merge_lvl = extract32(r[13], 0, 4);
    /* the deblocking filter off for the whole picture */
    p->dbk_off = extract32(r[3], 14, 1);
}

static void hevc_ptl(BW *w)
{
    bw_u(w, 2, 0);              /* profile space */
    bw_u(w, 1, 0);              /* tier */
    bw_u(w, 5, 1);              /* Main */
    bw_u(w, 32, 0x60000000);
    bw_u(w, 4, 0x9);            /* progressive, frame only */
    bw_u(w, 32, 0);
    bw_u(w, 12, 0);
    bw_u(w, 8, 153);            /* level 5.1 */
}

/* Parameter sets as NAL units, VPS and SPS into vs, the PPS into pp */
static void hevc_psets(const HevcPs *p, GByteArray *vs, GByteArray *pp)
{
    uint8_t hdr[2];
    GByteArray *a;
    BW w;

    a = g_byte_array_new();
    w = (BW){ a, 0 };
    bw_u(&w, 4, 0);
    bw_u(&w, 2, 3);
    bw_u(&w, 6, 0);
    bw_u(&w, 3, 0);
    bw_u(&w, 1, 1);
    bw_u(&w, 16, 0xffff);
    hevc_ptl(&w);
    bw_u(&w, 1, 1);
    bw_ue(&w, 15);
    bw_ue(&w, 0);
    bw_ue(&w, 0);
    bw_u(&w, 6, 0);
    bw_ue(&w, 0);
    bw_u(&w, 1, 0);
    bw_u(&w, 1, 0);
    bw_trailing(&w);
    hdr[0] = 32 << 1;
    hdr[1] = 1;
    nal_put(vs, hdr, 2, a->data, a->len);
    g_byte_array_free(a, true);

    a = g_byte_array_new();
    w = (BW){ a, 0 };
    bw_u(&w, 4, 0);
    bw_u(&w, 3, 0);
    bw_u(&w, 1, 1);
    hevc_ptl(&w);
    bw_ue(&w, 0);
    bw_ue(&w, 1);
    bw_ue(&w, p->w);
    bw_ue(&w, p->h);
    bw_u(&w, 1, 0);
    bw_ue(&w, 0);
    bw_ue(&w, 0);
    bw_ue(&w, 12);              /* 16 bits of picture order count */
    bw_u(&w, 1, 1);
    bw_ue(&w, 15);
    bw_ue(&w, 0);               /* no reordering: a picture at once */
    bw_ue(&w, 0);
    bw_ue(&w, p->log2_min_cb - 3);
    bw_ue(&w, p->log2_ctb - p->log2_min_cb);
    bw_ue(&w, p->log2_min_tb - 2);
    bw_ue(&w, p->log2_max_tb - p->log2_min_tb);
    bw_ue(&w, p->depth_inter);
    bw_ue(&w, p->depth_intra);
    bw_u(&w, 1, p->scaling);
    if (p->scaling) {
        bw_u(&w, 1, 0);         /* the default lists */
    }
    bw_u(&w, 1, p->amp);
    bw_u(&w, 1, p->sao);
    bw_u(&w, 1, p->pcm);
    if (p->pcm) {
        bw_u(&w, 4, p->pcm_bd_y - 1);
        bw_u(&w, 4, p->pcm_bd_c - 1);
        bw_ue(&w, p->pcm_min - 3);
        bw_ue(&w, p->pcm_max - p->pcm_min);
        bw_u(&w, 1, p->pcm_lf_off);
    }
    bw_ue(&w, 0);               /* no sets here: every slice has its own */
    bw_u(&w, 1, 1);             /* long-term pictures, all in the slice */
    bw_ue(&w, 0);
    /*
     * Always on: register 5 bit 11 is the SPS's flag but 0 in an IDR job,
     * where the SPS is first written, and a changed SPS costs the decoder
     * its pictures. Each slice header then says what the stream did.
     */
    bw_u(&w, 1, 1);
    bw_u(&w, 1, p->strong);
    bw_u(&w, 1, 0);
    bw_u(&w, 1, 0);
    bw_trailing(&w);
    hdr[0] = 33 << 1;
    nal_put(vs, hdr, 2, a->data, a->len);
    g_byte_array_free(a, true);

    a = g_byte_array_new();
    w = (BW){ a, 0 };
    bw_ue(&w, 0);
    bw_ue(&w, 0);
    bw_u(&w, 1, p->dep_slices);
    bw_u(&w, 1, 0);
    bw_u(&w, 3, p->extra_bits);
    bw_u(&w, 1, p->sign_hide);
    bw_u(&w, 1, p->cabac_init);
    bw_ue(&w, p->ref0 - 1);
    bw_ue(&w, p->ref1 - 1);
    bw_se(&w, (int)p->init_qp - 26);
    bw_u(&w, 1, p->const_intra);
    bw_u(&w, 1, p->tskip);
    bw_u(&w, 1, p->cu_qpd);
    if (p->cu_qpd) {
        bw_ue(&w, p->qpd_depth);
    }
    bw_se(&w, p->cb_off);
    bw_se(&w, p->cr_off);
    bw_u(&w, 1, p->slice_chqp);
    bw_u(&w, 1, p->wpred);
    bw_u(&w, 1, p->wbi);
    bw_u(&w, 1, p->bypass);
    bw_u(&w, 1, p->tiles);
    bw_u(&w, 1, p->wpp);
    if (p->tiles) {
        bw_ue(&w, p->tile_cols - 1);
        bw_ue(&w, p->tile_rows - 1);
        bw_u(&w, 1, 1);
        bw_u(&w, 1, p->lf_tiles);
    }
    bw_u(&w, 1, p->lf_slices);
    bw_u(&w, 1, p->dbk_ctrl);
    if (p->dbk_ctrl) {
        bw_u(&w, 1, p->dbk_override);
        bw_u(&w, 1, p->dbk_off);
        if (!p->dbk_off) {
            bw_se(&w, p->beta);
            bw_se(&w, p->tc);
        }
    }
    bw_u(&w, 1, 0);
    bw_u(&w, 1, 1);             /* lists_modification_present: ours, always */
    bw_ue(&w, p->merge_lvl - 2);
    bw_u(&w, 1, p->ext_hdr);
    bw_u(&w, 1, 0);
    bw_trailing(&w);
    hdr[0] = 34 << 1;
    nal_put(pp, hdr, 2, a->data, a->len);
    g_byte_array_free(a, true);
}

typedef struct HvEnt {
    uint32_t luma, chroma;
    int diff;
    bool lt, used, in, known, fits;
} HvEnt;

static bool hv_slice_type(const HevcPs *p, const uint8_t *nal, size_t len,
                          unsigned *type, bool *first)
{
    GByteArray *rb = rbsp_of(nal + 2, len - 2);
    BR b = { rb->data, rb->len * 8, 0, false };
    unsigned nt = (nal[0] >> 1) & 0x3f;
    bool dep = false;

    *first = br_u(&b, 1);
    if (nt >= 16 && nt <= 23) {
        br_u(&b, 1);
    }
    br_ue(&b);
    if (!*first) {
        if (p->dep_slices) {
            dep = br_u(&b, 1);
        }
        br_u(&b, ceil_log2(((p->w + (1u << p->log2_ctb) - 1) >>
                            p->log2_ctb) *
                           ((p->h + (1u << p->log2_ctb) - 1) >>
                            p->log2_ctb)));
    }
    *type = 2;
    if (!dep) {
        br_u(&b, p->extra_bits);
        *type = br_ue(&b);
    }
    g_byte_array_free(rb, true);
    return !b.err && *type <= 2;
}

/* The table's picture at addr, or NULL */
static const SlicePic *tab_find(const SliceState *st, uint32_t addr)
{
    unsigned i;

    for (i = 0; i < st->n; i++) {
        if (st->pic[i].luma == addr) {
            return &st->pic[i];
        }
    }
    return NULL;
}

static void hv_entries(const uint32_t *r, HvEnt *e)
{
    unsigned i;

    for (i = 0; i < HV_DPB; i++) {
        e[i] = (HvEnt){
            .luma = r[HV_REG_REF + 2 * i],
            .chroma = r[HV_REG_REF + 34 + 2 * i],
            .diff = (int8_t)(r[HV_REG_POC + i / 4] >> (24 - 8 * (i % 4))),
            .lt = (r[HV_REG_LT] >> (HV_DPB - 1 - i)) & 1,
        };
    }
}

static unsigned hv_list(const uint32_t *r, unsigned list, unsigned k)
{
    return (r[HV_REG_LIST + k / 3] >> (10 * (k % 3) + 5 * list)) & 31;
}

bool slice_owns(const SliceState *st, const uint32_t *r, bool hevc)
{
    return st->hevc == hevc && tab_find(st, r[HV_REG_OUT]);
}

int slice_score(const SliceState *st, const uint32_t *r, bool hevc)
{
    unsigned i, hits = 0;
    int cur = 0;
    bool have = false;

    if (st->hevc != hevc) {
        return 0;
    }
    for (i = 0; i < HV_DPB; i++) {
        uint32_t a = r[HV_REG_REF + 2 * i];
        int d = (int8_t)(r[HV_REG_POC + i / 4] >> (24 - 8 * (i % 4)));
        const SlicePic *t;

        if (!a || !d || a == r[HV_REG_OUT]) {
            continue;
        }
        t = tab_find(st, a);
        if (!t) {
            continue;
        }
        if (have && cur != t->poc + d) {
            continue;
        }
        cur = t->poc + d;
        have = true;
        hits++;
    }
    return hits;
}

typedef struct HvPic {
    HevcPs p;
    HvEnt e[HV_DPB];
    int cur;
    unsigned ntemp;
    int temp0[HV_DPB], temp1[HV_DPB];  /* entry numbers, the lists' cycle */
    unsigned t_before, t_after, t_lt;
    int32_t pocs[HV_DPB];
} HvPic;

/* The slice's header, rewritten into w; the data's first byte in *data */
static bool hv_header(const uint32_t *r, HvPic *pc, const uint8_t *nal,
                      size_t len, BW *w, size_t *data, GByteArray **rbsp,
                      bool *hazard)
{
    const HevcPs *p = &pc->p;
    unsigned nt = (nal[0] >> 1) & 0x3f;
    bool irap = nt >= 16 && nt <= 23, idr = nt == 19 || nt == 20;
    GByteArray *rb = rbsp_of(nal + 2, len - 2);
    BR b = { rb->data, rb->len * 8, 0, false };
    unsigned type = 2, act0 = 0, act1 = 0, i, ctbs, sao_l = 0, sao_c = 0;
    unsigned col_idx;
    unsigned ntot = pc->t_before + pc->t_after + pc->t_lt;
    bool first, dep = false, tmvp = false, col_l0 = true, dbk_dis = p->dbk_off;
    size_t mark;

    first = br_u(&b, 1);
    bw_u(w, 1, first);
    if (irap) {
        bw_u(w, 1, br_u(&b, 1));
    }
    br_ue(&b);
    bw_ue(w, 0);
    ctbs = ((p->w + (1u << p->log2_ctb) - 1) >> p->log2_ctb) *
           ((p->h + (1u << p->log2_ctb) - 1) >> p->log2_ctb);
    if (!first) {
        if (p->dep_slices) {
            dep = br_u(&b, 1);
            bw_u(w, 1, dep);
        }
        i = br_u(&b, ceil_log2(ctbs));
        bw_u(w, ceil_log2(ctbs), i);
    }
    if (!dep) {
        i = br_u(&b, p->extra_bits);
        bw_u(w, p->extra_bits, i);
        type = br_ue(&b);
        bw_ue(w, type);
        if (type > 2) {
            goto bad;
        }
        if (!idr) {
            unsigned sk = p->skip;
            int s0 = 0, s1 = 0;
            unsigned lt_n = 0, ii;

            if (sk > b.nbits - b.pos) {
                goto bad;
            }
            b.pos += sk;
            if (p->tmvp) {
                tmvp = br_u(&b, 1);
            }
            bw_u(w, 16, pc->cur & 0xffff);
            bw_u(w, 1, 0);
            /* the sets: negatives nearest first, then positives */
            for (i = 0; i < HV_DPB; i++) {
                s0 += pc->e[i].in && !pc->e[i].lt && pc->e[i].diff > 0;
                s1 += pc->e[i].in && !pc->e[i].lt && pc->e[i].diff < 0;
                lt_n += pc->e[i].in && pc->e[i].lt;
            }
            bw_ue(w, s0);
            bw_ue(w, s1);
            for (ii = 0; ii < 2; ii++) {
                int last = 0;
                unsigned k;

                for (k = 0; k < (ii ? s1 : s0); k++) {
                    int best = -1, bd = 1 << 30;

                    for (i = 0; i < HV_DPB; i++) {
                        const HvEnt *e = &pc->e[i];
                        int d = ii ? -e->diff : e->diff;

                        if (e->in && !e->lt && d > last && d < bd &&
                            (ii ? e->diff < 0 : e->diff > 0)) {
                            bd = d;
                            best = i;
                        }
                    }
                    bw_ue(w, bd - last - 1);
                    bw_u(w, 1, pc->e[best].used);
                    last = bd;
                }
            }
            bw_ue(w, lt_n);
            for (i = 0; i < HV_DPB; i++) {
                if (pc->e[i].in && pc->e[i].lt) {
                    bw_u(w, 16, pc->pocs[i] & 0xffff);
                    bw_u(w, 1, pc->e[i].used);
                    bw_u(w, 1, 0);
                }
            }
            bw_u(w, 1, tmvp);
        }
        if (p->sao) {
            sao_l = br_u(&b, 1);
            sao_c = br_u(&b, 1);
            bw_u(w, 1, sao_l);
            bw_u(w, 1, sao_c);
        }
        if (type != 2) {
            unsigned lists = type == 0 ? 2 : 1, l;
            unsigned fin[2][HV_DPB] = { { 0 } };

            act0 = p->ref0;
            act1 = p->ref1;
            if (br_u(&b, 1)) {
                act0 = br_ue(&b) + 1;
                if (type == 0) {
                    act1 = br_ue(&b) + 1;
                }
            }
            if (act0 > HV_DPB || act1 > HV_DPB || !act0 ||
                (type == 0 && !act1)) {
                goto bad;
            }
            bw_u(w, 1, 1);
            bw_ue(w, act0 - 1);
            if (type == 0) {
                bw_ue(w, act1 - 1);
            }
            for (l = 0; l < lists; l++) {
                unsigned n = l ? act1 : act0, k;
                bool mod = false;
                unsigned ent[HV_DPB] = { 0 };

                if (p->list_mod && ntot > 1) {
                    mod = br_u(&b, 1);
                    for (k = 0; mod && k < n; k++) {
                        ent[k] = br_u(&b, ceil_log2(ntot));
                    }
                }
                for (k = 0; k < n; k++) {
                    fin[l][k] = hv_list(r, l, mod ? ent[k] : k);
                }
            }
            if (ntot > 1) {
                for (l = 0; l < lists; l++) {
                    unsigned n = l ? act1 : act0, k, m;
                    const int *tmp = l ? pc->temp1 : pc->temp0;

                    bw_u(w, 1, 1);
                    for (k = 0; k < n; k++) {
                        unsigned v = 0;

                        for (m = 0; m < ntot; m++) {
                            if (tmp[m] == fin[l][k]) {
                                v = m;
                            }
                        }
                        bw_u(w, ceil_log2(ntot), v);
                    }
                }
            }
            if (type == 0) {
                bw_u(w, 1, br_u(&b, 1));
            }
            if (p->cabac_init) {
                bw_u(w, 1, br_u(&b, 1));
            }
            if (tmvp) {
                if (type == 0) {
                    col_l0 = br_u(&b, 1);
                    bw_u(w, 1, col_l0);
                }
                col_idx = 0;
                if ((col_l0 && act0 > 1) || (!col_l0 && act1 > 1)) {
                    col_idx = br_ue(&b);
                    bw_ue(w, col_idx);
                }
                /* its motion vectors are what a decoder that made it has */
                if (col_idx < (col_l0 ? act0 : act1) &&
                    !pc->e[fin[col_l0 || type != 0 ? 0 : 1][col_idx] &
                           (HV_DPB - 1)].fits) {
                    *hazard = true;
                }
            }
            if ((p->wpred && type == 1) || (p->wbi && type == 0)) {
                unsigned ll;

                mark = b.pos;
                br_ue(&b);
                br_se(&b);
                for (ll = 0; ll < lists; ll++) {
                    unsigned n = ll ? act1 : act0, k, fl = 0, fc = 0;

                    for (k = 0; k < n; k++) {
                        fl |= br_u(&b, 1) << k;
                    }
                    for (k = 0; k < n; k++) {
                        fc |= br_u(&b, 1) << k;
                    }
                    for (k = 0; k < n; k++) {
                        if ((fl >> k) & 1) {
                            br_se(&b);
                            br_se(&b);
                        }
                        if ((fc >> k) & 1) {
                            br_se(&b);
                            br_se(&b);
                            br_se(&b);
                            br_se(&b);
                        }
                    }
                }
                bw_copy(w, &b, mark, b.pos);
            }
            mark = b.pos;
            br_ue(&b);
            bw_copy(w, &b, mark, b.pos);
        }
        mark = b.pos;
        br_se(&b);
        if (p->slice_chqp) {
            br_se(&b);
            br_se(&b);
        }
        bw_copy(w, &b, mark, b.pos);
        if (p->dbk_ctrl && p->dbk_override) {
            bool ov = br_u(&b, 1);

            bw_u(w, 1, ov);
            if (ov) {
                dbk_dis = br_u(&b, 1);
                bw_u(w, 1, dbk_dis);
                if (!dbk_dis) {
                    mark = b.pos;
                    br_se(&b);
                    br_se(&b);
                    bw_copy(w, &b, mark, b.pos);
                }
            }
        }
        if (p->lf_slices && (sao_l || sao_c || !dbk_dis)) {
            bw_u(w, 1, br_u(&b, 1));
        }
    }
    if (p->tiles || p->wpp) {
        unsigned n = br_ue(&b), bits;

        bw_ue(w, n);
        if (n > 4096) {
            goto bad;
        }
        if (n) {
            bits = br_ue(&b);
            bw_ue(w, bits);
            if (bits > 31) {
                goto bad;
            }
            for (i = 0; i < n; i++) {
                bw_u(w, bits + 1, br_u(&b, bits + 1));
            }
        }
    }
    if (p->ext_hdr) {
        unsigned n = br_ue(&b);

        bw_ue(w, n);
        for (i = 0; i < n; i++) {
            bw_u(w, 8, br_u(&b, 8));
        }
    }
    if (b.err || !br_u(&b, 1)) {
        goto bad;
    }
    while (b.pos & 7) {
        if (br_u(&b, 1)) {
            goto bad;
        }
    }
    if (b.err) {
        goto bad;
    }
    bw_trailing(w);
    *data = b.pos >> 3;
    *rbsp = rb;
    return true;
bad:
    g_byte_array_free(rb, true);
    return false;
}

static bool hevc_plan(SliceState *st, const uint32_t *r, const uint8_t *win,
                      size_t len, SlicePlan *pl)
{
    HvPic pc = { 0 };
    HevcPs *p = &pc.p;
    Nal nal[MAX_SLICES], sl[MAX_SLICES];
    unsigned n, ns = 0, i, k, j, nt, votes[HV_DPB] = { 0 };
    bool any_p = false, any_b = false, have_cur = false;
    GByteArray *vs = g_byte_array_new(), *pp = g_byte_array_new();
    uint32_t out = r[HV_REG_OUT];
    int cands[HV_DPB], ncand = 0;
    unsigned ents[HV_DPB * 2], nused = 0;

    hevc_regs(r, p);
    if (!p->w || !p->h || p->w > 4096 || p->h > 4096 || p->log2_ctb < 4 ||
        p->log2_ctb > 6 || p->log2_min_cb < 3 || p->log2_min_cb > p->log2_ctb ||
        p->log2_min_tb < 2 || p->log2_max_tb < p->log2_min_tb ||
        p->log2_max_tb > 5 || !p->ref0 || !p->ref1 || p->merge_lvl < 2 ||
        p->init_qp > 51 || (p->pcm && (p->pcm_min < 3 ||
        p->pcm_max < p->pcm_min || p->pcm_max > 5 || !p->pcm_bd_y ||
        !p->pcm_bd_c)) || (p->tiles && (!p->tile_cols || !p->tile_rows))) {
        qemu_log_mask(LOG_GUEST_ERROR, "ingenic-a1-vc8000d: HEVC job "
                      "registers out of range\n");
        goto fail;
    }
    n = nals_find(win, len, nal, MAX_SLICES);
    pl->end = len;
    for (i = 0; i < n; i++) {
        const uint8_t *d = win + nal[i].data;
        unsigned t;
        bool first;

        if (nal[i].end < nal[i].data + 3) {
            continue;
        }
        nt = (d[0] >> 1) & 0x3f;
        if (nt > 21 || (nt > 9 && nt < 16)) {
            if (ns) {
                pl->end = nal[i].data - 3;
                while (pl->end && !win[pl->end - 1]) {
                    pl->end--;
                }
                break;
            }
            continue;
        }
        if (!hv_slice_type(p, d, nal[i].end - nal[i].data, &t, &first)) {
            goto bad;
        }
        if (ns && first) {
            pl->end = nal[i].data - 3;
            break;
        }
        sl[ns++] = nal[i];
        any_p |= t == 1;
        any_b |= t == 0;
    }
    if (!ns) {
        goto fail;
    }
    pl->slices = ns;
    pl->w = p->w;
    pl->h = p->h;
    nt = (win[sl[0].data] >> 1) & 0x3f;

    hv_entries(r, pc.e);
    /* The pictures the slices use: those the lists name */
    for (k = 0; k < HV_DPB; k++) {
        unsigned lst;

        for (lst = 0; lst < 2; lst++) {
            if ((lst == 0 && (any_p || any_b)) || (lst == 1 && any_b)) {
                unsigned e = hv_list(r, lst, k);

                if (e < HV_DPB && pc.e[e].diff && pc.e[e].luma &&
                    pc.e[e].luma != out) {
                    pc.e[e].used = true;
                }
            }
        }
    }
    for (i = 0; i < HV_DPB; i++) {
        const SlicePic *t = tab_find(st, pc.e[i].luma);

        pc.e[i].known = t && pc.e[i].diff;
        if (pc.e[i].used && t) {
            cands[ncand++] = t->poc + pc.e[i].diff;
        }
    }
    /* the picture order count most references agree on, the first of them */
    for (i = 0; i < (unsigned)ncand; i++) {
        for (k = 0; k < (unsigned)ncand; k++) {
            votes[i] += cands[i] == cands[k];
        }
    }
    {
        unsigned best = 0;

        for (i = 1; i < (unsigned)ncand; i++) {
            if (votes[i] > votes[best]) {
                best = i;
            }
        }
        if (ncand) {
            pc.cur = cands[best];
            have_cur = true;
        }
    }
    if (nt == 19 || nt == 20) {
        pc.cur = 0;
    } else if (!have_cur) {
        pc.cur = st->n ? st->poc + 1 : 64;
    }
    if (nt == 19 || nt == 20) {
        for (i = 0; i < HV_DPB; i++) {
            pc.e[i].used = false;
            pc.e[i].known = false;
        }
    }
    /* in the sets: the used ones, then the others the table has right */
    for (i = 0; i < HV_DPB; i++) {
        HvEnt *e = &pc.e[i];
        const SlicePic *t = tab_find(st, e->luma);
        bool fits = t && t->poc == pc.cur - e->diff;

        pc.pocs[i] = pc.cur - e->diff;
        e->fits = fits;
        if (!e->diff || !e->luma || e->luma == out) {
            continue;
        }
        if (e->used) {
            e->in = true;
            if (!fits) {
                pl->missing++;
            }
        } else if (fits) {
            e->in = true;
        }
    }
    /* the same picture order count twice: the later entry goes */
    for (i = 0; i < HV_DPB; i++) {
        for (k = 0; k < i; k++) {
            if (pc.e[i].in && pc.e[k].in && pc.pocs[i] == pc.pocs[k]) {
                pc.e[i].in = false;
                pc.e[i].used = false;
            }
        }
    }
    /* the order of the pictures a slice uses: before, after, long-term */
    for (i = 0; i < 3; i++) {
        for (k = 0; k < HV_DPB; k++) {
            HvEnt *e = &pc.e[k];
            bool pick = e->in && e->used &&
                        (i == 0 ? (!e->lt && e->diff > 0) :
                         i == 1 ? (!e->lt && e->diff < 0) : e->lt);

            if (pick) {
                ents[nused++] = (i << 8) | k;
            }
        }
    }
    {
        unsigned a, b2, cnt[3] = { 0, 0, 0 };

        /* closest first within the groups */
        for (a = 0; a < nused; a++) {
            for (b2 = a + 1; b2 < nused; b2++) {
                unsigned ga = ents[a] >> 8, gb = ents[b2] >> 8;
                int da = abs(pc.e[ents[a] & 255].diff);
                int db = abs(pc.e[ents[b2] & 255].diff);

                if (ga == gb && ga < 2 && db < da) {
                    unsigned tmp = ents[a];

                    ents[a] = ents[b2];
                    ents[b2] = tmp;
                }
            }
        }
        for (a = 0; a < nused; a++) {
            cnt[ents[a] >> 8]++;
        }
        pc.t_before = cnt[0];
        pc.t_after = cnt[1];
        pc.t_lt = cnt[2];
        for (a = 0; a < nused; a++) {
            pc.temp0[a] = ents[a] & 255;
        }
        j = 0;
        for (a = 0; a < cnt[1]; a++) {
            pc.temp1[j++] = ents[cnt[0] + a] & 255;
        }
        for (a = 0; a < cnt[0]; a++) {
            pc.temp1[j++] = ents[a] & 255;
        }
        for (a = 0; a < cnt[2]; a++) {
            pc.temp1[j++] = ents[cnt[0] + cnt[1] + a] & 255;
        }
    }

    hevc_psets(p, vs, pp);
    pl->sps = vs;
    pl->pps = pp;
    vs = pp = NULL;
    pl->pkt = g_byte_array_new();
    g_byte_array_append(pl->pkt, pl->sps->data, pl->sps->len);
    g_byte_array_append(pl->pkt, pl->pps->data, pl->pps->len);
    pl->reopen = st->sps->len && (st->sps->len != pl->sps->len ||
                                  memcmp(st->sps->data, pl->sps->data,
                                         pl->sps->len));
    for (i = 0; i < ns; i++) {
        GByteArray *hw = g_byte_array_new(), *rb;
        BW w = { hw, 0 };
        size_t data;

        if (!hv_header(r, &pc, win + sl[i].data, sl[i].end - sl[i].data, &w,
                       &data, &rb, &pl->hazard)) {
            g_byte_array_free(hw, true);
            goto bad;
        }
        g_byte_array_append(hw, rb->data + data, rb->len - data);
        nal_put(pl->pkt, win + sl[i].data, 2, hw->data, hw->len);
        g_byte_array_free(hw, true);
        g_byte_array_free(rb, true);
    }
    /* the table once this picture is made */
    pl->cur = (SlicePic){ .luma = out, .chroma = r[HV_REG_OUT + 34],
                          .poc = pc.cur };
    pl->n = 0;
    pl->pic[pl->n++] = pl->cur;
    for (i = 0; i < HV_DPB; i++) {
        if (pc.e[i].in && pl->n < SLICE_PICS) {
            pl->pic[pl->n++] = (SlicePic){ .luma = pc.e[i].luma,
                                           .chroma = pc.e[i].chroma,
                                           .poc = pc.pocs[i],
                                           .lt = pc.e[i].lt };
        }
    }
    return true;
bad:
    qemu_log_mask(LOG_GUEST_ERROR, "ingenic-a1-vc8000d: HEVC slice header "
                  "does not fit the registers\n");
fail:
    if (vs) {
        g_byte_array_free(vs, true);
    }
    if (pp) {
        g_byte_array_free(pp, true);
    }
    return false;
}

bool slice_plan(SliceState *st, const uint32_t *r, bool hevc,
                const uint8_t *win, size_t len, SliceMemRead rd, void *opaque,
                SlicePlan *pl)
{
    memset(pl, 0, sizeof(*pl));
    if (!hevc) {
        return false;
    }
    return hevc_plan(st, r, win, len, pl);
}

void slice_commit(SliceState *st, SlicePlan *pl)
{
    unsigned i;

    if (pl->reopen) {
        st->n = 0;
    }
    g_byte_array_set_size(st->sps, 0);
    g_byte_array_append(st->sps, pl->sps->data, pl->sps->len);
    for (i = 0; i < pl->n; i++) {
        st->pic[i] = pl->pic[i];
    }
    st->n = pl->n;
    st->poc = pl->cur.poc;
}
