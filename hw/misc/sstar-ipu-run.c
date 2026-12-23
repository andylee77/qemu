/*
 * SigmaStar Infinity6C IPU: the arithmetic of a network
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

/*
 * The layers that sstar-ipu-net.c read, computed whole and one after the
 * other, in integers. Five detectors gave a camera's outputs to the bit, on
 * four pictures each: four of the compiler S1.0.1, one of them with
 * depthwise convolutions and the engine's scratch memory, and one of S1.0.9,
 * whose ADD has two steps more. So did one of them with two records of its
 * page table exchanged, on one picture. No other network was compared.
 */

#include "qemu/osdep.h"
#include "qemu/atomic.h"
#include "qemu/bswap.h"
#include "sstar-ipu-int.h"

/*
 * The memories of a run. They are 0 before the first run, and later ones find
 * in them what the run before left
 */
static void net_alloc(SStarIpuNet *net)
{
    for (unsigned i = 0; i < net->num_layers; i++) {
        const Layer *l = &net->layer[i];

        if (l->op == OP_CONV) {
            net->feature_len = MAX(net->feature_len, (size_t)(l->h + 2) *
                                   (l->w + 2) * ROUND_UP(l->c, VEC));
        } else if (l->op != OP_COPY) {
            net->feature_len = MAX(net->feature_len,
                                   (size_t)l->h * l->w * l->c);
        }
        if (l->has_add) {
            net->operand_len = MAX(net->operand_len,
                                   (size_t)l->oh * l->ow * l->oc);
        }
    }
    net->feature = g_new0(int16_t, net->feature_len + 1);
    net->operand = g_new0(int16_t, net->operand_len + 1);
    net->var = g_malloc0(net->var_len + 1);
    net->engine = g_malloc0(ENGINE_MEM);
    net->scratch = g_malloc0(SCRATCH_MEM);
    for (unsigned o = 0; o < SSTAR_IPU_OUTPUTS; o++) {
        net->output[o] = g_malloc0(net->output_len[o]);
    }
}

/* The weights and tables */

/* @len bytes from @off of load @d, out of section 0 */
static void load_bytes(const SStarIpuNet *net, const Layer *l, const Load *d,
                       uint32_t off, uint8_t *p, uint32_t len)
{
    while (len) {
        uint32_t at = d->addr % PAGE_SIZE + off;
        uint32_t n = MIN(len, PAGE_SIZE - at % PAGE_SIZE);
        unsigned page = l->pages[d->page + at / PAGE_SIZE];

        memcpy(p, net->section0 + page * PAGE_SIZE + at % PAGE_SIZE, n);
        off += n;
        p += n;
        len -= n;
    }
}

static bool load_layer(SStarIpuNet *net, Layer *l, const bool *cancel)
{
    unsigned taps = l->kernel == K_1X1 ? 1 : 9;
    uint32_t outs = l->kernel == K_DEPTHWISE ? 1 : l->oc;
    size_t n = (size_t)outs * taps * ROUND_UP(l->c, VEC);
    g_autofree uint8_t *t = g_malloc(l->oc * TABLE_BYTES);

    g_free(l->weight);
    l->weight = g_new0(int16_t, n);
    for (unsigned i = 0; i < l->num_slices; i++) {
        const Slice *s = &l->slice[i];
        g_autofree uint8_t *src = NULL;

        if (qatomic_read(cancel)) {
            net->loaded = false;
            return false;
        }
        src = g_malloc(s->bytes);
        load_bytes(net, l, &l->load[s->load], s->off, src, s->bytes);
        sstar_ipu_slice_walk(l, s, src);
    }

    load_bytes(net, l, &l->table[0], 0, t, l->table[0].len);
    load_bytes(net, l, &l->table[1], 0, t + l->table[0].len,
               l->table[1].len);
    l->bias = g_renew(int32_t, l->bias, l->oc);
    l->mult = g_renew(int32_t, l->mult, l->oc);
    l->s1 = g_renew(uint8_t, l->s1, l->oc);
    l->s2 = g_renew(uint8_t, l->s2, l->oc);
    for (uint32_t o = 0; o < l->oc; o++) {
        l->bias[o] = (int16_t)lduw_le_p(t + o * 2);
        l->mult[o] = lduw_le_p(t + (l->oc + o) * 2);
        l->s1[o] = t[l->oc * 4 + o];
        l->s2[o] = t[l->oc * 5 + o];
        if (l->s1[o] > MAX_S1 || l->s2[o] > MAX_S2) {
            net->data_err = "a shift";
            net->err_layer = l->index;
            return false;
        }
    }
    return true;
}

/* Take @section0 over; the weights are read again only if it changed */
static bool load_section0(SStarIpuNet *net, uint8_t *section0,
                          const bool *cancel)
{
    if (net->loaded && (!net->section0_len ||
                        !memcmp(net->section0, section0,
                                net->section0_len))) {
        g_free(section0);
        return !net->data_err;
    }
    g_free(net->section0);
    net->section0 = section0;
    net->loaded = true;
    net->data_err = NULL;
    for (unsigned i = 0; i < net->num_layers; i++) {
        Layer *l = &net->layer[i];

        if (l->op == OP_CONV && !load_layer(net, l, cancel)) {
            return false;
        }
    }
    return true;
}

/* The variable buffer, through the page table as it is for layer @l */

static void var_copy(SStarIpuNet *net, const Layer *l, int64_t addr,
                     uint8_t *p, uint32_t len, bool write)
{
    while (len) {
        uint32_t n = MIN(len, PAGE_SIZE - addr % PAGE_SIZE);
        uint8_t *v = net->var + l->entry[addr / PAGE_SIZE] * PAGE_SIZE +
                     addr % PAGE_SIZE;

        if (write) {
            memcpy(v, p, n);
        } else {
            memcpy(p, v, n);
        }
        addr += n;
        p += n;
        len -= n;
    }
}

/* Row @y of a tensor as values, @cs apart from pixel to pixel */
static void load_row(SStarIpuNet *net, const Layer *l, const Tensor *t,
                     uint32_t y, int16_t *dst, uint32_t cs)
{
    uint32_t step = t->plane ? PLANE_C : t->c;
    uint8_t buf[MAX_W * PLANE_C * 2];

    for (uint32_t c0 = 0; c0 < t->c; c0 += step) {
        uint32_t nc = MIN(step, t->c - c0);
        int64_t at = t->base + y * t->row + c0 / PLANE_C * t->pl;
        uint32_t len = nc * t->e;
        /* as many pixels as the buffer holds */
        uint32_t some = t->pixel ? (sizeof(buf) - len) / t->pixel + 1 : 1;

        if (len > sizeof(buf) / 2 || t->pixel > sizeof(buf) / 2) {
            some = 1;
        }
        for (uint32_t x0 = 0; x0 < t->w; x0 += some) {
            uint32_t nx = MIN(some, t->w - x0);

            var_copy(net, l, at + x0 * t->pixel, buf,
                     (nx - 1) * t->pixel + len, false);
            for (uint32_t x = 0; x < nx; x++) {
                const uint8_t *p = buf + x * t->pixel;
                int16_t *d = dst + (size_t)(x0 + x) * cs + c0;

                if (t->e == 1) {
                    for (uint32_t c = 0; c < nc; c++) {
                        d[c] = p[c];
                    }
                } else {
                    for (uint32_t c = 0; c < nc; c++) {
                        d[c] = lduw_le_p(p + c * 2);
                    }
                }
            }
        }
    }
}

/* The other way; what lies between the values stays */
static void store_row(SStarIpuNet *net, const Layer *l, const Tensor *t,
                      uint32_t y, const int16_t *src)
{
    uint32_t step = t->plane ? PLANE_C : t->c;
    uint8_t buf[MAX_C * 2];

    for (uint32_t c0 = 0; c0 < t->c; c0 += step) {
        uint32_t nc = MIN(step, t->c - c0);
        int64_t at = t->base + y * t->row + c0 / PLANE_C * t->pl;

        for (uint32_t x = 0; x < t->w; x++) {
            const int16_t *s = src + (size_t)x * t->c + c0;

            if (t->e == 1) {
                for (uint32_t c = 0; c < nc; c++) {
                    buf[c] = s[c];
                }
            } else {
                for (uint32_t c = 0; c < nc; c++) {
                    stw_le_p(buf + c * 2, s[c]);
                }
            }
            var_copy(net, l, at + x * t->pixel, buf, nc * t->e, true);
        }
    }
}

/* The arithmetic */

/*
 * The one loop that takes the time. GCC before 12 does not vectorise at -O2
 * by itself, and is then about four times slower
 */
#if defined(__GNUC__) && !defined(__clang__) && __GNUC__ < 12
#define DOT_OPT     __attribute__((optimize("tree-vectorize")))
#else
#define DOT_OPT
#endif

/* The sum of @n products, @n a multiple of VEC */
static DOT_OPT int32_t dot(const int16_t *a, const int16_t *b, uint32_t n)
{
    int32_t sum = 0;

    for (uint32_t i = 0; i < n; i++) {
        sum += a[i] * b[i];
    }
    return sum;
}

/* One output value from its sum @acc: halves away from 0, then up */
static int32_t scale(const Layer *l, uint32_t o, int32_t acc)
{
    unsigned s1 = l->s1[o], s2 = l->s2[o];
    int64_t v = acc;

    if (s1) {
        v = (ABS(v) + (1LL << (s1 - 1))) >> s1;
        v = acc < 0 ? -v : v;
    }
    /* the sum with the bias has 17 bits and is not cut to 16 */
    v = (v + l->bias[o]) * l->mult[o];
    if (s2) {
        v = (v + (1LL << (s2 - 1))) >> s2;
    }
    return MIN(MAX(v, l->lo), l->hi);
}

/* floor(@v / 2^@k + 1/2) */
static inline int64_t round_shift(int64_t v, unsigned k)
{
    return (v + (1LL << k >> 1)) >> k;
}

/*
 * The convolution's result @z and the operand @v added. The compiler S1.0.1
 * has 1 and 0 in the first and the last step; with S1.0.9 a camera's outputs
 * need these roundings. They do not tell how the last step rounds a half, as
 * none comes up, nor how the others round a negative one
 */
static inline int16_t add(const AddScale *a, int32_t z, int32_t v)
{
    int64_t n = round_shift((int64_t)v * a->m0, a->k0);

    if (a->clamp) {
        n = MIN(MAX(n, a->lo), a->hi);
    }
    n = round_shift((int64_t)z * a->m1 + n * a->m2, a->k1);
    n = round_shift(n * a->m3, a->k3);
    return MIN(MAX(n, 0), 255);
}

/*
 * The picture's row @y as red, green and blue. The factors are those of all
 * streams this device reads. They have them as words for blue, green and red:
 * bits 31-16 of the first are V's and bits 15-0 U's, bits 15-0 of the second
 * are Y's, each a sign and 15 bits of size
 */
static void picture_row(const Layer *l, const uint8_t *pic, uint32_t y,
                        int16_t *dst, uint32_t cs)
{
    const uint8_t *py = pic + (size_t)y * l->pitch;
    const uint8_t *pc = pic + l->chroma + (size_t)(y / 2) * l->pitch;

    for (uint32_t x = 0; x < l->w; x++) {
        int32_t u = pc[x / 2 * 2] - 128, v = pc[x / 2 * 2 + 1] - 128;

        for (int j = 0; j < 3; j++) {
            static const int32_t fv[] = { 0x3268, -0x0ef8, 0 };
            static const int32_t fu[] = { 0, -0x0600, 0x3b60 };
            /* the rounding is a camera's: 4224, not 4096, of 8192 */
            int32_t n = (0x2000 * py[x] + fv[j] * v + fu[j] * u +
                         4224) >> 13;

            dst[x * cs + j] = MIN(MAX(n, 0), 255);
        }
    }
}

static bool run_conv(SStarIpuNet *net, const Layer *l, const uint8_t *picture,
                     const bool *cancel)
{
    uint32_t cs = ROUND_UP(l->c, VEC);
    size_t row = (size_t)(l->w + 2) * cs;
    unsigned grow = l->kernel == K_1X1 ? 0 : 1;
    g_autofree int16_t *out = g_new(int16_t, (size_t)l->ow * l->oc);
    g_autofree int32_t *acc = g_new(int32_t, cs);

    /* the input with a border of zeros all around */
    memset(net->feature, 0, row * (l->h + 2) * sizeof(int16_t));
    for (uint32_t y = 0; y < l->h; y++) {
        int16_t *d = net->feature + (y + 1) * row + cs;

        if (l->picture) {
            picture_row(l, picture, y, d, cs);
        } else {
            load_row(net, l, &l->in, y, d, cs);
        }
    }
    if (l->has_add) {
        for (uint32_t y = 0; y < l->oh; y++) {
            load_row(net, l, &l->add, y,
                     net->operand + (size_t)y * l->ow * l->oc, l->oc);
        }
    }

    for (uint32_t y = 0; y < l->oh; y++) {
        /* the kernel's first tap */
        const int16_t *in = net->feature +
            (size_t)(y * l->stride + 1 - (grow ? l->top : 0)) * row +
            (size_t)(1 - (grow ? l->left : 0)) * cs;

        if (l->kernel == K_DEPTHWISE) {
            for (uint32_t x = 0; x < l->ow; x++) {
                const int16_t *p = in + (size_t)x * l->stride * cs;

                if (qatomic_read(cancel)) {
                    return false;
                }
                memset(acc, 0, cs * sizeof(*acc));
                for (unsigned t = 0; t < 9; t++) {
                    const int16_t *a = p + t / 3 * row + t % 3 * cs;
                    const int16_t *w = l->weight + t * cs;

                    for (uint32_t c = 0; c < cs; c++) {
                        acc[c] += a[c] * w[c];
                    }
                }
                for (uint32_t o = 0; o < l->oc; o++) {
                    out[x * l->oc + o] = scale(l, o, acc[o]);
                }
            }
        } else {
            uint32_t n = grow ? 3 * cs : cs;
            size_t taps = grow ? 9 * cs : cs;

            for (uint32_t o = 0; o < l->oc; o++) {
                const int16_t *w = l->weight + o * taps;

                if (qatomic_read(cancel)) {
                    return false;
                }
                for (uint32_t x = 0; x < l->ow; x++) {
                    const int16_t *p = in + (size_t)x * l->stride * cs;
                    int32_t sum = dot(p, w, n);

                    if (grow) {
                        sum += dot(p + row, w + n, n);
                        sum += dot(p + 2 * row, w + 2 * n, n);
                    }
                    out[(size_t)x * l->oc + o] = scale(l, o, sum);
                }
            }
        }
        if (l->has_add) {
            const int16_t *v = net->operand + (size_t)y * l->ow * l->oc;

            for (size_t i = 0; i < (size_t)l->ow * l->oc; i++) {
                out[i] = add(&l->scale, out[i], v[i]);
            }
        }
        store_row(net, l, &l->out, y, out);
    }
    return true;
}

static void load_all(SStarIpuNet *net, const Layer *l)
{
    for (uint32_t y = 0; y < l->h; y++) {
        load_row(net, l, &l->in, y,
                 net->feature + (size_t)y * l->w * l->c, l->c);
    }
}

static bool run_pool(SStarIpuNet *net, const Layer *l, const bool *cancel)
{
    g_autofree int16_t *out = g_new(int16_t, (size_t)l->ow * l->c);

    load_all(net, l);
    for (uint32_t y = 0; y < l->oh; y++) {
        if (qatomic_read(cancel)) {
            return false;
        }
        memset(out, 0, (size_t)l->ow * l->c * sizeof(*out));
        for (unsigned k = 0; k < l->kh; k++) {
            int64_t iy = (int64_t)y + k - l->top;

            if (iy < 0 || iy >= l->h) {
                continue;
            }
            for (uint32_t x = 0; x < l->ow; x++) {
                int16_t *d = out + (size_t)x * l->c;
                int64_t from = MAX((int64_t)x - l->left, 0);
                int64_t to = MIN((int64_t)x - l->left + l->kw, l->w);

                for (int64_t ix = from; ix < to; ix++) {
                    const int16_t *s = net->feature +
                                       (iy * l->w + ix) * l->c;

                    for (uint32_t c = 0; c < l->c; c++) {
                        d[c] = MAX(d[c], s[c]);
                    }
                }
            }
        }
        store_row(net, l, &l->out, y, out);
    }
    return true;
}

static void run_resize(SStarIpuNet *net, const Layer *l)
{
    g_autofree int16_t *out = g_new(int16_t, (size_t)l->ow * l->c);
    uint32_t fy = l->oh / l->h, fx = l->ow / l->w;

    load_all(net, l);
    for (uint32_t y = 0; y < l->oh; y++) {
        const int16_t *s = net->feature + (size_t)(y / fy) * l->w * l->c;

        for (uint32_t x = 0; x < l->ow; x++) {
            memcpy(out + (size_t)x * l->c, s + (size_t)(x / fx) * l->c,
                   l->c * sizeof(*out));
        }
        store_row(net, l, &l->out, y, out);
    }
}

/* Copy @p's bytes to where @d's memory side puts them, or from there */
static void desc_copy(SStarIpuNet *net, const Layer *l, const Desc *d,
                      uint8_t *p, bool write)
{
    uint32_t len = d->mem.len;

    for (uint32_t k = 0; k < d->bytes; k += len) {
        uint32_t left;
        int64_t a = side_at(&d->mem, k, &left);

        if (d->space == SP_VAR) {
            var_copy(net, l, a, p + k, len, write);
        } else {
            /* only written to */
            memcpy((d->space == SP_SCRATCH ? net->scratch :
                    net->output[d->output]) + a, p + k, len);
        }
    }
}

/*
 * Reads into the engine's memory and writes out of it, in the stream's order.
 * None reads what the layer wrote
 */
static bool run_copy(SStarIpuNet *net, const Layer *l, const bool *cancel)
{
    g_autofree uint8_t *buf = g_malloc(MAX_MOVE);

    for (unsigned i = 0; i < l->num_steps; i++) {
        const Step *s = &l->step[i];
        const Desc *d = &s->d;
        bool read = s->kind == ST_READ;
        uint8_t *mem = d->scratch ? net->scratch : net->engine;

        if (qatomic_read(cancel)) {
            return false;
        }
        if (s->kind == ST_TURN) {
            sstar_ipu_turn(net->engine, 2);
            continue;
        }
        if (read) {
            desc_copy(net, l, d, buf, false);
        }
        for (uint32_t k = 0, left; k < d->bytes; k += left) {
            int64_t a = side_at(&d->eng, k, &left);

            left = MIN(left, d->bytes - k);
            if (read) {
                memcpy(mem + a, buf + k, left);
            } else {
                memcpy(buf + k, mem + a, left);
            }
        }
        if (!read) {
            desc_copy(net, l, d, buf, true);
        }
    }
    return true;
}

bool sstar_ipu_net_run(SStarIpuNet *net, uint8_t *section0,
                       const uint8_t *picture, const bool *cancel)
{
    if (net->err) {
        g_free(section0);
        return false;
    }
    if (!net->var) {
        net_alloc(net);
    }
    if (!load_section0(net, section0, cancel)) {
        return false;
    }
    /*
     * The memories need no clearing: no layer reads what none wrote in this
     * run, and a copy passes on only what it has read itself
     */
    for (unsigned i = 0; i < net->num_layers; i++) {
        const Layer *l = &net->layer[i];

        if (qatomic_read(cancel)) {
            return false;
        }
        switch (l->op) {
        case OP_CONV:
            if (!run_conv(net, l, picture, cancel)) {
                return false;
            }
            break;
        case OP_POOL:
            if (!run_pool(net, l, cancel)) {
                return false;
            }
            break;
        case OP_RESIZE:
            run_resize(net, l);
            break;
        case OP_COPY:
            if (!run_copy(net, l, cancel)) {
                return false;
            }
            break;
        case OP_NONE:
            break;
        }
    }
    return true;
}

const uint8_t *sstar_ipu_net_output(const SStarIpuNet *net, unsigned i,
                                    const SStarIpuRange **ranges,
                                    unsigned *n)
{
    *n = net->output_ranges[i]->len;
    *ranges = (const SStarIpuRange *)net->output_ranges[i]->data;
    return net->output[i];
}
