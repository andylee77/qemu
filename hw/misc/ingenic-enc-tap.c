/*
 * Ingenic encoders' stream tap: each encoded stream as a file a player follows
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/error-report.h"
#ifdef CONFIG_LINUX
#include <sys/ioctl.h>
#endif
#include "qemu/units.h"
#include "hw/core/boards.h"
#include "system/address-spaces.h"
#include "system/memory.h"
#include "hw/misc/ingenic-enc-tap.h"
#include "trace.h"

/* The bytes of libimp's headers looked at before the data: a chosen bound */
#define TAP_PRE             1024
/* The header of a slice itself is short; farther is not its start code */
#define TAP_SLICE_HDR_MAX   160
/* The slice data's bytes searched for, chosen */
#define TAP_PATTERN         24
/* Guest time between looks at memory, and to a dropped picture: chosen */
#define TAP_POLL_NS         (2 * SCALE_MS)
#define TAP_DROP_NS         (8 * NANOSECONDS_PER_SECOND)
/* The wait for libimp's EOI after a JPEG scan, then it is added: chosen */
#define TAP_GRACE_NS        (50 * SCALE_MS)
/* The grain of the written-memory bitmap, and places kept: chosen */
#define TAP_PAGE            4096
#define TAP_CANDS           16
/* Pictures of one stream waiting for libimp, at most: chosen */
#define TAP_QUEUE_MAX       256
/* Looks at a copy that is not whole before it is passed by: chosen */
#define TAP_SHORT_LOOKS     4

/* A place in memory where a picture's data may be */
typedef struct TapCand {
    hwaddr at;
    uint32_t hash;              /* of the headers at the last look */
    bool seen;
    int short_looks;            /* looks with the data not whole */
} TapCand;

typedef struct TapAu {
    char *name;
    uint64_t stream;
    IngenicEncTapCodec codec;
    uint32_t width, height;
    GByteArray *data;           /* the core's */
    bool rbsp, header_after;
    bool known;                 /* its place is the device's: no search */
    int64_t t0;                 /* the job ended */
    GArray *cands;              /* places it may be, TapCand */
    uint8_t *snap;              /* the bytes before the data at the job's end */
    size_t snaplen;
    uint8_t pattern[TAP_PATTERN];
    size_t plen;
    int why;
    uint32_t poff;              /* the pattern's offset in the data */
    GArray *frags;              /* the pages after the first, as found */
    hwaddr frags_of;            /* the place those belong to */
} TapAu;

typedef struct TapStream {
    char *name;
    uint64_t key;
    IngenicEncTapCodec codec;
    uint32_t width, height;
    int idx;
    int fd;
    bool fifo, synced, started;
    int sub_layers;             /* H.265: the SPS's, 0 until one is seen */
    uint64_t pps_ids;           /* H.265: the ids of the PPSs seen */
} TapStream;

static void tap_au_free(TapAu *a)
{
    g_free(a->name);
    g_free(a->snap);
    if (a->frags) {
        g_array_free(a->frags, true);
    }
    g_array_free(a->cands, true);
    g_byte_array_unref(a->data);
    g_free(a);
}

/*
 * Add libimp's 03 bytes to slice data; @zeros are the zeros that end what
 * precedes
 */
static void tap_escape(GByteArray *out, const uint8_t *p, size_t n, int zeros)
{
    static const uint8_t epb = 3;

    for (size_t i = 0; i < n; i++) {
        if (zeros >= 2 && p[i] <= 3) {
            g_byte_array_append(out, &epb, 1);
            zeros = 0;
        }
        g_byte_array_append(out, &p[i], 1);
        zeros = p[i] ? 0 : zeros + 1;
    }
}

static const uint8_t *tap_find_bytes(const uint8_t *h, size_t hl,
                                     const uint8_t *n, size_t nl)
{
    while (hl >= nl) {
        const uint8_t *p = memchr(h, n[0], hl - nl + 1);

        if (!p) {
            return NULL;
        }
        if (!memcmp(p, n, nl)) {
            return p;
        }
        hl -= p + 1 - h;
        h = p + 1;
    }
    return NULL;
}

/*
 * The runs of RAM written since the last look, in bytes from its start, each
 * widened by what a pattern can straddle
 */
typedef struct TapRun {
    hwaddr at;
    size_t len;
} TapRun;

static void tap_dirty(IngenicEncTap *t)
{
    MemoryRegion *ram = current_machine->ram;
    hwaddr size = current_machine->ram_size;
    DirtyBitmapSnapshot *snap = memory_region_snapshot_and_clear_dirty(
        ram, 0, size, DIRTY_MEMORY_VGA);
    hwaddr start = 0;
    bool in_run = false;

    if (!t->runs) {
        t->runs = g_array_new(false, false, sizeof(TapRun));
    }
    g_array_set_size(t->runs, 0);
    for (hwaddr at = 0; at <= size; at += TAP_PAGE) {
        bool dirty = at < size &&
                     memory_region_snapshot_get_dirty(ram, snap, at, TAP_PAGE);

        if (dirty && !in_run) {
            start = at;
        }
        if (!dirty && in_run) {
            TapRun r = { .at = start, .len = at - start };

            g_array_append_val(t->runs, r);
        }
        in_run = dirty;
    }
    g_free(snap);
}

/* Add to @a's candidates the places in the written runs holding its pattern */
static void tap_collect(const IngenicEncTap *t, TapAu *a)
{
    const uint8_t *ram = memory_region_get_ram_ptr(current_machine->ram);
    hwaddr size = current_machine->ram_size;

    for (guint i = 0; i < t->runs->len && a->cands->len < TAP_CANDS; i++) {
        const TapRun *r = &g_array_index(t->runs, TapRun, i);
        hwaddr from = r->at >= a->plen ? r->at - a->plen + 1 : 0;
        hwaddr to = MIN(r->at + r->len + a->plen - 1, size);
        const uint8_t *h = ram + from, *hit;

        while (to - from >= a->plen &&
               (hit = tap_find_bytes(h, to - from, a->pattern, a->plen))) {
            TapCand c = { .at = hit - ram - a->poff };

            bool have = false;

            for (guint k = 0; k < a->cands->len; k++) {
                have |= g_array_index(a->cands, TapCand, k).at == c.at;
            }
            if (c.at < size && !have) {
                g_array_append_val(a->cands, c);
            }
            from = hit - ram + 1;
            h = ram + from;
        }
    }
}

static int tap_nal_type(IngenicEncTapCodec c, const uint8_t *p, size_t left)
{
    if (c == INGENIC_TAP_H264) {
        return left >= 1 && !(p[0] & 0x80) ? p[0] & 0x1f : -1;
    }
    return left >= 2 && !(p[0] & 0x81) && !(p[1] & 0xf8) && (p[1] & 7)
           ? (p[0] >> 1) & 0x3f : -1;
}

static bool tap_is_slice(IngenicEncTapCodec c, int t)
{
    return c == INGENIC_TAP_H264 ? t == 1 || t == 5
                                 : (t >= 0 && t <= 9) || (t >= 16 && t <= 21);
}

static bool tap_is_idr(IngenicEncTapCodec c, int t)
{
    return c == INGENIC_TAP_H264 ? t == 5 : t >= 16 && t <= 21;
}

static bool tap_is_params(IngenicEncTapCodec c, int t)
{
    return c == INGENIC_TAP_H264 ? t == 7 || t == 8 : t >= 32 && t <= 34;
}

typedef struct TapBits {
    const uint8_t *p;
    size_t nbits, pos;
} TapBits;

static uint32_t tap_bits_u(TapBits *b, int n)
{
    uint32_t v = 0;

    while (n--) {
        v = v << 1 | (b->pos < b->nbits &&
                      (b->p[b->pos / 8] >> (7 - b->pos % 8) & 1));
        b->pos++;
    }
    return v;
}

static uint32_t tap_bits_ue(TapBits *b)
{
    int zeros = 0;

    while (zeros < 32 && b->pos < b->nbits && !tap_bits_u(b, 1)) {
        zeros++;
    }
    return ((1u << zeros) - 1) + (zeros ? tap_bits_u(b, zeros) : 0);
}

/*
 * The H.265 SPS's sub-layer count and the PPSs' ids in the parameter sets
 * @h (@n bytes), added to @sub (when one is there) and @pps
 */
static void tap_hevc_params(const uint8_t *h, size_t n, int *sub,
                            uint64_t *pps)
{
    for (size_t q = 0; q + 5 < n; q++) {
        int t = (h[q + 3] >> 1) & 0x3f;

        if (h[q] || h[q + 1] || h[q + 2] != 1 || (t != 33 && t != 34)) {
            continue;
        }
        if (t == 33) {
            *sub = ((h[q + 5] >> 1) & 7) + 1;
        } else {
            TapBits b = { .p = h + q + 5, .nbits = (n - q - 5) * 8 };
            uint32_t id = tap_bits_ue(&b);

            if (id < 64) {
                *pps |= 1ull << id;
            }
        }
    }
}

/*
 * Whether the H.265 slice NAL at @p (header first, @left bytes) can be what
 * libimp wrote for @s: the first slice of its picture, a temporal id the
 * stream's SPS has (0 before it is seen), a PPS id its PPSs carry (below 64
 * before they are seen). @params are the parameter sets just before it.
 * libimp may write the slice header after it copies the data, and the bytes
 * the buffer held before can pass the NAL header test alone (a stale start
 * code): a look at them is of a header not yet written.
 */
static bool tap_hevc_slice_ok(const TapStream *s, const uint8_t *params,
                              size_t plen, const uint8_t *p, size_t left)
{
    TapBits b = { .p = p + 2, .nbits = left > 2 ? (left - 2) * 8 : 0 };
    int t = (p[0] >> 1) & 0x3f, sub = s->sub_layers;
    uint64_t pps = s->pps_ids;
    uint32_t id;

    tap_hevc_params(params, plen, &sub, &pps);
    if (left < 3 || (p[1] & 7) - 1 >= (sub ?: 1) || !tap_bits_u(&b, 1)) {
        return false;
    }
    if (t >= 16 && t <= 23) {
        tap_bits_u(&b, 1);              /* no_output_of_prior_pics_flag */
    }
    id = tap_bits_ue(&b);               /* slice_pic_parameter_set_id */
    return id < 64 && (!pps || pps >> id & 1);
}

/* The last start code in pre[0..n) with a NAL header after it, or -1 */
static ssize_t tap_last_sc(const uint8_t *pre, ssize_t n)
{
    for (ssize_t p = n - 4; p >= 0; p--) {
        if (pre[p + 2] == 1 && !pre[p + 1] && !pre[p]) {
            return p;
        }
    }
    return -1;
}

/* A NAL has no three zeros in a row: such a gap is the buffer's, not its */
static bool tap_zero_gap(const uint8_t *p, size_t n)
{
    for (size_t i = 0; i + 2 < n; i++) {
        if (!p[i] && !p[i + 1] && !p[i + 2]) {
            return true;
        }
    }
    return false;
}

/*
 * Where libimp's bytes begin in pre[0..n), the data following: its slice
 * NAL's start code, and for an IDR slice the parameter sets before it. -1
 * when what precedes the data is not a slice header.
 */
static ssize_t tap_header_start(const TapStream *st, IngenicEncTapCodec c,
                                const uint8_t *pre, size_t n, bool *idr,
                                bool *params)
{
    ssize_t p = tap_last_sc(pre, n), sp = p;
    int t;

    if (p < 0 || n - p > TAP_SLICE_HDR_MAX) {
        return -1;
    }
    t = tap_nal_type(c, pre + p + 3, n - p - 3);
    if (!tap_is_slice(c, t)) {
        return -1;
    }
    *idr = tap_is_idr(c, t);
    *params = false;
    while (*idr) {
        ssize_t q = tap_last_sc(pre, p);

        if (q < 0 || !tap_is_params(c, tap_nal_type(c, pre + q + 3,
                                                    p - q - 3)) ||
            tap_zero_gap(pre + q + 3, p - q - 3)) {
            break;
        }
        *params = true;
        p = q;
    }
    if (c == INGENIC_TAP_H265 &&
        !tap_hevc_slice_ok(st, pre + p, sp - p, pre + sp + 3, n - sp - 3)) {
        return -1;
    }
    return p > 0 && !pre[p - 1] ? p - 1 : p;
}

/* A JPEG file's start: the SOI before the SOS that ends the bytes ahead */
static ssize_t tap_jpeg_start(const uint8_t *pre, size_t n)
{
    ssize_t sos = -1;

    for (ssize_t p = n - 2; p >= 0 && p >= (ssize_t)n - 32; p--) {
        if (pre[p] == 0xff && pre[p + 1] == 0xda) {
            sos = p;
            break;
        }
    }
    if (sos < 0) {
        return -1;
    }
    for (ssize_t p = sos - 2; p >= 0; p--) {
        if (pre[p] == 0xff && pre[p + 1] == 0xd8 && pre[p + 2] == 0xff) {
            return p;
        }
    }
    return -1;
}

static TapStream *tap_stream(IngenicEncTap *t, const TapAu *a)
{
    for (GList *l = t->streams; l; l = l->next) {
        TapStream *s = l->data;

        if (s->key == a->stream && s->codec == a->codec &&
            s->width == a->width && s->height == a->height &&
            !strcmp(s->name, a->name)) {
            return s;
        }
    }
    TapStream *s = g_new0(TapStream, 1);

    s->name = g_strdup(a->name);
    s->key = a->stream;
    s->codec = a->codec;
    s->width = a->width;
    s->height = a->height;
    s->idx = -1;
    s->fd = -1;
    t->streams = g_list_append(t->streams, s);
    return s;
}

static void tap_open(IngenicEncTap *t, TapStream *s)
{
    static const char *const ext[] = { "h264", "h265", "mjpg", "mjpg" };
    g_autofree char *base = NULL;
    g_autofree char *path = NULL;
#ifndef _WIN32
    struct stat st;
#endif
    int n = 0;

    for (GList *l = t->streams; l; l = l->next) {
        const TapStream *o = l->data;

        n += o != s && o->idx >= 0 && !strcmp(o->name, s->name);
    }
    s->idx = n;
    base = g_strdup_printf("%s-%d.%s", s->name, s->idx, ext[s->codec]);
    path = g_build_filename(t->dir, base, NULL);
#ifndef _WIN32
    /* a FIFO made beforehand (Windows has none) */
    if (!stat(path, &st) && S_ISFIFO(st.st_mode)) {
        s->fd = open(path, O_WRONLY | O_NONBLOCK);
        s->fifo = true;
        if (s->fd >= 0) {
#ifdef CONFIG_LINUX
            fcntl(s->fd, F_SETPIPE_SZ, 1 * MiB);
#endif
            s->synced = false;
        }
        return;
    }
#endif
    g_mkdir_with_parents(t->dir, 0755);
    s->fd = open(path, O_WRONLY | O_CREAT | O_TRUNC | O_BINARY, 0644);
    if (s->fd < 0) {
        warn_report("%s: stream tap: %s: %s", s->name, path, strerror(errno));
    }
    s->fifo = false;
}

static void tap_write(IngenicEncTap *t, TapStream *s, const uint8_t *p,
                      size_t n, bool key)
{
    if (s->fd < 0) {
        tap_open(t, s);
        if (s->fd < 0) {
            return;
        }
    }
    if (s->fifo) {
        if (!key && !s->synced) {
            return;
        }
#ifdef CONFIG_LINUX
        /* a full pipe would split the picture: drop it, resume at an IDR */
        int unread = 0;
        int room = fcntl(s->fd, F_GETPIPE_SZ);

        if (room > 0 && !ioctl(s->fd, FIONREAD, &unread) &&
            n > (size_t)(room - unread)) {
            s->synced = false;
            trace_ingenic_enc_tap_drop(s->name, s->idx, n, 0);
            return;
        }
#endif
    }
    while (n) {
        ssize_t r = write(s->fd, p, n);

        if (r < 0) {
            if (errno == EINTR) {
                continue;
            }
            if (s->fifo && errno == EPIPE) {
                close(s->fd);
                s->fd = -1;
            }
            s->synced = false;
            return;
        }
        p += r;
        n -= r;
    }
    if (s->fifo) {
        s->synced = true;
    }
}

/* Write @a's picture with the headers @hdr, @data after them */
static void tap_emit(IngenicEncTap *t, TapAu *a, const uint8_t *hdr,
                     size_t hlen, const uint8_t *data, size_t dlen,
                     const uint8_t *tail, size_t tlen, bool key)
{
    TapStream *s = tap_stream(t, a);
    g_autofree uint8_t *buf = g_malloc(hlen + dlen + tlen);

    memcpy(buf, hdr, hlen);
    memcpy(buf + hlen, data, dlen);
    if (tlen) {
        memcpy(buf + hlen + dlen, tail, tlen);
    }
    trace_ingenic_enc_tap_emit(a->name, s->idx, hlen, dlen + tlen, key,
                               (qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) - a->t0) /
                               SCALE_MS);
    tap_write(t, s, buf, hlen + dlen + tlen, key);
}

enum { TAP_DONE, TAP_WAIT, TAP_DROP };

/* Why a picture is not out yet, for the drop trace */
enum {
    WHY_NOT_FOUND = 1,      /* its data is nowhere in memory */
    WHY_MOVED,              /* what was found there changed */
    WHY_NO_HEADER,          /* no slice NAL's start code before it */
    WHY_STALE_HEADER,       /* the headers are the last picture's */
    WHY_UNSTABLE,           /* the headers changed between looks */
    WHY_SHORT,              /* memory holds only part of the data */
    WHY_OVERTAKEN,          /* a later picture of the stream is there */
};

static int tap_late(const TapAu *a, int64_t now)
{
    return now - a->t0 > TAP_DROP_NS ? TAP_DROP : TAP_WAIT;
}

/* FNV-1a: enough to tell two looks at libimp's headers apart */
static uint32_t tap_hash(const uint8_t *p, size_t n)
{
    uint32_t h = 2166136261u;

    while (n--) {
        h = (h ^ *p++) * 16777619u;
    }
    return h;
}

enum { CAND_DEAD, CAND_WAIT, CAND_READY };

/* The page start in RAM that has @want (@n bytes), or HWADDR_MAX */
static hwaddr tap_find_page(const uint8_t *want, size_t n)
{
    const uint8_t *ram = memory_region_get_ram_ptr(current_machine->ram);
    hwaddr size = current_machine->ram_size;

    for (hwaddr p = 0; p + n <= size; p += TAP_PAGE) {
        if (!memcmp(ram + p, want, n)) {
            return p;
        }
    }
    return HWADDR_MAX;
}

enum { GATHER_SHORT, GATHER_OK, GATHER_WAIT };

/*
 * Read the data of @a placed at @c into @mem and say if it is @esc (@elen
 * bytes). A guest that copies into a user-space ring has the picture in pages
 * that are not next to each other in RAM: where one page is whole and the
 * next one is not what follows, the next is the page that starts with what
 * does, found by looking at the start of every page (once; it is kept) and
 * waited for if it is not written yet.
 */
static int tap_gather(TapAu *a, const TapCand *c, const uint8_t *esc,
                      size_t elen, uint8_t *mem)
{
    hwaddr at = c->at;
    size_t pos = 0;
    guint frag = 0;

    if (a->frags_of != c->at && a->frags) {
        g_array_set_size(a->frags, 0);
    }
    a->frags_of = c->at;
    for (;;) {
        size_t chunk = MIN(elen - pos, TAP_PAGE - (at & (TAP_PAGE - 1)));
        size_t n;
        uint8_t head[TAP_PATTERN];

        address_space_read(&address_space_memory, at, MEMTXATTRS_UNSPECIFIED,
                           mem + pos, chunk);
        if (memcmp(mem + pos, esc + pos, chunk)) {
            if (a->frags && frag && frag <= a->frags->len) {
                g_array_set_size(a->frags, frag - 1);
            }
            return GATHER_SHORT;
        }
        pos += chunk;
        at += chunk;
        if (pos >= elen) {
            address_space_read(&address_space_memory, at,
                               MEMTXATTRS_UNSPECIFIED, mem + elen, 2);
            return GATHER_OK;
        }
        if (a->known) {
            continue;
        }
        /* at a page start: the next page of the data, here or elsewhere */
        n = MIN(elen - pos, (size_t)TAP_PATTERN);
        address_space_read(&address_space_memory, at, MEMTXATTRS_UNSPECIFIED,
                           head, n);
        if (memcmp(head, esc + pos, n)) {
            hwaddr next = a->frags && frag < a->frags->len ?
                          g_array_index(a->frags, hwaddr, frag) :
                          tap_find_page(esc + pos, n);

            if (next == HWADDR_MAX) {
                return GATHER_WAIT;
            }
            at = next;
        }
        if (!a->frags) {
            a->frags = g_array_new(false, false, sizeof(hwaddr));
        }
        if (frag >= a->frags->len) {
            g_array_append_val(a->frags, at);
        }
        frag++;
    }
}

/*
 * Whether the H.264 PPS NAL @p (header byte first, trailing zeros off) has
 * its rbsp_trailing_bits: a stop bit after the fields every PPS has. A
 * PPS with slice groups is taken as whole, as it is not parsed.
 */
static bool tap_pps_whole(const uint8_t *p, size_t n)
{
    TapBits b = { .p = p + 1, .nbits = (n - 1) * 8 };
    size_t last;
    int bit;

    if (n < 2) {
        return false;
    }
    tap_bits_ue(&b);                    /* pic_parameter_set_id */
    tap_bits_ue(&b);                    /* seq_parameter_set_id */
    tap_bits_u(&b, 2);                  /* entropy coding, bottom field POC */
    if (tap_bits_ue(&b)) {              /* num_slice_groups_minus1 */
        return true;
    }
    tap_bits_ue(&b);                    /* num_ref_idx_l0_default_active */
    tap_bits_ue(&b);                    /* num_ref_idx_l1_default_active */
    tap_bits_u(&b, 3);                  /* weighted_pred, weighted_bipred */
    tap_bits_ue(&b);                    /* pic_init_qp */
    tap_bits_ue(&b);                    /* pic_init_qs */
    tap_bits_ue(&b);                    /* chroma_qp_index_offset */
    /* deblocking control, constrained intra, redundant_pic_cnt */
    tap_bits_u(&b, 3);
    if (b.pos > b.nbits) {
        return false;
    }
    last = n - 2;
    for (bit = 0; bit < 8 && !(p[1 + last] >> bit & 1); bit++) {
    }
    return last * 8 + 7 - bit >= b.pos;
}

/* Whether the SPS in @hdr is of a profile with the PPS extension */
static bool tap_high_profile(const uint8_t *hdr, size_t hlen)
{
    static const uint8_t high[] = { 100, 110, 122, 244, 44, 83, 86, 118, 128,
                                    138, 139, 134, 135 };

    for (size_t q = 0; q + 4 < hlen; q++) {
        if (!hdr[q] && !hdr[q + 1] && hdr[q + 2] == 1 &&
            (hdr[q + 3] & 31) == 7) {
            return memchr(high, hdr[q + 4], sizeof(high));
        }
    }
    return false;
}

/*
 * libimp lays an IDR picture's SPS and PPS out before its slice header and
 * writes the PPS's last byte, the High profile extension, a while after
 * the job: a look in between finds a PPS cut short, which no client of
 * libimp ever gets. Whether the PPS in @hdr is one.
 */
static bool tap_pps_cut(const uint8_t *hdr, size_t hlen)
{
    if (!tap_high_profile(hdr, hlen)) {
        return false;
    }
    for (size_t q = 0; q + 4 < hlen; q++) {
        size_t e, te;

        if (hdr[q] || hdr[q + 1] || hdr[q + 2] != 1 ||
            (hdr[q + 3] & 31) != 8) {
            continue;
        }
        for (e = q + 4;
             e + 2 < hlen && (hdr[e] || hdr[e + 1] || hdr[e + 2] != 1); e++) {
        }
        e = e + 2 < hlen ? e : hlen;
        for (te = e; te > q + 4 && !hdr[te - 1]; te--) {
        }
        return !tap_pps_whole(hdr + q + 3, te - (q + 3));
    }
    return false;
}

/* Whether the bytes at one of @a's places are its picture, with headers */
static int tap_eval(IngenicEncTap *t, TapAu *a, TapCand *c, int64_t now)
{
    g_autoptr(GByteArray) esc = g_byte_array_new();
    g_autofree uint8_t *mem = NULL;
    uint8_t pre[TAP_PRE], got[TAP_PATTERN];
    const uint8_t *hdr;
    size_t hlen;
    TapStream *s = tap_stream(t, a);
    bool video = a->codec == INGENIC_TAP_H264 || a->codec == INGENIC_TAP_H265;
    size_t n, elen;
    ssize_t start;
    bool idr = false, params = false;
    uint32_t hash;
    int zeros = 0;

    address_space_read(&address_space_memory, c->at + a->poff,
                       MEMTXATTRS_UNSPECIFIED, got, a->plen);
    if (memcmp(got, a->pattern, a->plen)) {
        a->why = WHY_MOVED;
        return a->known ? CAND_WAIT : CAND_DEAD;
    }
    n = MIN(c->at, TAP_PRE);
    address_space_read(&address_space_memory, c->at - n,
                       MEMTXATTRS_UNSPECIFIED, pre, n);
    start = video ? tap_header_start(s, a->codec, pre, n, &idr, &params)
                  : tap_jpeg_start(pre, n);
    if (start < 0) {
        /* libimp's bytes are not there yet, or this is another copy */
        a->why = WHY_NO_HEADER;
        return CAND_WAIT;
    }
    /* the new headers differ from the old at least in the picture count */
    if (a->header_after && a->snap &&
        !memcmp(a->snap, pre, MIN(n, a->snaplen))) {
        a->why = WHY_STALE_HEADER;
        return CAND_WAIT;
    }
    hash = tap_hash(pre + start, n - start);
    if ((!a->known || a->header_after) && !(c->seen && c->hash == hash)) {
        /* libimp may still be writing: wait for two looks alike */
        c->seen = true;
        c->hash = hash;
        a->why = WHY_UNSTABLE;
        return CAND_WAIT;
    }
    elen = a->data->len;
    if (video && a->rbsp) {
        for (size_t i = n; i > 0 && zeros < 2 && !pre[i - 1]; i--) {
            zeros++;
        }
        tap_escape(esc, a->data->data, a->data->len, zeros);
        elen = esc->len;
    } else {
        g_byte_array_append(esc, a->data->data, a->data->len);
    }
    mem = g_malloc0(elen + 2);
    switch (tap_gather(a, c, esc->data, elen, mem)) {
    case GATHER_WAIT:
        a->why = WHY_SHORT;
        return CAND_WAIT;
    case GATHER_SHORT:
        /*
         * libimp copies the data in pieces: what is not yet there is waited
         * for a few looks; a copy that stays short (a ring of slots too
         * small for the picture) is not the stream's
         */
        a->why = WHY_SHORT;
        return ++c->short_looks > TAP_SHORT_LOOKS && !a->known ? CAND_DEAD
                                                               : CAND_WAIT;
    case GATHER_OK:
        break;
    }
    hdr = pre + start;
    hlen = n - start;
    if (a->codec == INGENIC_TAP_H265 && params) {
        tap_hevc_params(hdr, hlen, &s->sub_layers, &s->pps_ids);
    }
    if (a->codec == INGENIC_TAP_H264 && params && tap_pps_cut(hdr, hlen)) {
        a->why = WHY_UNSTABLE;
        return CAND_WAIT;
    }
    if (a->codec == INGENIC_TAP_JPEG_SCAN) {
        static const uint8_t eoi[2] = { 0xff, 0xd9 };

        if (memcmp(mem + elen, eoi, 2) && now - a->t0 < TAP_GRACE_NS) {
            return CAND_WAIT;
        }
        tap_emit(t, a, hdr, hlen, esc->data, elen, eoi, 2, true);
    } else {
        /* the first picture a player can start on carries the parameter sets */
        if (video && !s->started && !params) {
            return CAND_READY;
        }
        s->started = true;
        tap_emit(t, a, hdr, hlen, esc->data, elen, NULL, 0, !video || idr);
    }
    return CAND_READY;
}

/* Try to complete a picture from guest memory */
static int tap_try(IngenicEncTap *t, TapAu *a, int64_t now)
{
    if (a->codec == INGENIC_TAP_JPEG) {
        tap_emit(t, a, NULL, 0, a->data->data, a->data->len, NULL, 0, true);
        return TAP_DONE;
    }
    a->why = WHY_NOT_FOUND;
    for (guint i = 0; i < a->cands->len; ) {
        TapCand *c = &g_array_index(a->cands, TapCand, i);

        switch (tap_eval(t, a, c, now)) {
        case CAND_READY:
            return TAP_DONE;
        case CAND_DEAD:
            g_array_remove_index(a->cands, i);
            break;
        default:
            i++;
        }
    }
    return tap_late(a, now);
}

static void tap_drop(IngenicEncTap *t, const TapAu *a, const TapStream *s)
{
    if (t->drops++ < 8 || !(t->drops % 64)) {
        warn_report("%s: stream tap: libimp's bytes for a picture never "
                    "showed up in memory (%u dropped)", a->name, t->drops);
    }
    trace_ingenic_enc_tap_drop(a->name, s->idx, a->data->len, a->why);
}

static void tap_poll(void *opaque)
{
    IngenicEncTap *t = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    GList *l = g_queue_peek_head_link(t->queue);

    /* every picture looks in what the guest wrote since the last poll */
    tap_dirty(t);
    for (GList *k = l; k; k = k->next) {
        TapAu *a = k->data;

        if (!a->known) {
            tap_collect(t, a);
        }
    }
    while (l) {
        TapAu *a = l->data;
        GList *next = l->next;
        TapStream *s = tap_stream(t, a);
        int r = tap_try(t, a, now);

        if (r == TAP_WAIT) {
            l = next;
            continue;
        }
        if (r == TAP_DONE) {
            /* libimp copies in order: older pictures not there never will be */
            for (GList *k = g_queue_peek_head_link(t->queue); k != l; ) {
                TapAu *o = k->data;
                GList *kn = k->next;

                if (tap_stream(t, o) == s) {
                    o->why = WHY_OVERTAKEN;
                    tap_drop(t, o, s);
                    g_queue_delete_link(t->queue, k);
                    tap_au_free(o);
                }
                k = kn;
            }
        } else {
            tap_drop(t, a, s);
        }
        g_queue_delete_link(t->queue, l);
        tap_au_free(a);
        l = next;
    }
    if (!g_queue_is_empty(t->queue)) {
        timer_mod(t->timer, now + TAP_POLL_NS);
    }
}

/* Keep a stream nobody takes from piling up: the oldest picture goes */
static void tap_trim(IngenicEncTap *t, const TapAu *n)
{
    guint same = 0;
    GList *oldest = NULL;

    for (GList *l = g_queue_peek_head_link(t->queue); l; l = l->next) {
        const TapAu *a = l->data;

        if (a->stream == n->stream && a->codec == n->codec &&
            a->width == n->width && a->height == n->height &&
            !strcmp(a->name, n->name)) {
            oldest = oldest ?: l;
            same++;
        }
    }
    if (same >= TAP_QUEUE_MAX) {
        TapAu *a = oldest->data;

        trace_ingenic_enc_tap_drop(a->name, -1, a->data->len, WHY_NOT_FOUND);
        t->drops++;
        g_queue_delete_link(t->queue, oldest);
        tap_au_free(a);
    }
}

void ingenic_enc_tap_au(IngenicEncTap *t, const IngenicEncTapAu *au)
{
    TapAu *a;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    bool video = au->codec == INGENIC_TAP_H264 || au->codec == INGENIC_TAP_H265;

    if (!ingenic_enc_tap_on(t) || !au->len) {
        return;
    }
    if (!t->queue) {
        /* RAM tells which of its pages are written only if asked to */
        memory_region_set_log(current_machine->ram, true, DIRTY_MEMORY_VGA);
        t->queue = g_queue_new();
        t->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, tap_poll, t);
    }
    a = g_new0(TapAu, 1);
    a->name = g_strdup(au->name);
    a->stream = au->stream;
    a->codec = au->codec;
    a->width = au->width;
    a->height = au->height;
    a->data = g_byte_array_append(g_byte_array_new(), au->data, au->len);
    a->rbsp = au->rbsp;
    a->header_after = au->header_after;
    a->t0 = now;
    a->cands = g_array_new(false, false, sizeof(TapCand));
    if (au->codec != INGENIC_TAP_JPEG) {
        g_autoptr(GByteArray) e = g_byte_array_new();
        size_t n = MIN(au->len, 2 * TAP_PATTERN);

        if (video && au->rbsp) {
            tap_escape(e, au->data, n, 0);
        } else {
            g_byte_array_append(e, au->data, n);
        }
        /* a run of 0 or ff matches everywhere in memory: start past it */
        while (a->poff + TAP_PATTERN < e->len &&
               (e->data[a->poff] == 0 || e->data[a->poff] == 0xff)) {
            a->poff++;
        }
        a->plen = MIN(TAP_PATTERN, e->len - a->poff);
        memcpy(a->pattern, e->data + a->poff, a->plen);
        if (au->at != INGENIC_TAP_FIND) {
            TapCand c = { .at = au->at, .seen = !au->header_after };

            a->known = true;
            g_array_append_val(a->cands, c);
        }
        if (au->at != INGENIC_TAP_FIND && au->header_after) {
            a->snaplen = MIN((hwaddr)TAP_PRE, au->at);
            a->snap = g_malloc(a->snaplen);
            address_space_read(&address_space_memory, au->at - a->snaplen,
                               MEMTXATTRS_UNSPECIFIED, a->snap, a->snaplen);
        }
    }
    if (g_queue_is_empty(t->queue)) {
        /* what was written while no picture waited is of no use */
        tap_dirty(t);
    }
    tap_trim(t, a);
    g_queue_push_tail(t->queue, a);
    tap_poll(t);
}
