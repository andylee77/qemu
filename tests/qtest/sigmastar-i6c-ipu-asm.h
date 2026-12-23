/*
 * Networks for the SigmaStar Infinity6C's IPU, made from their definition
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

/*
 * An assembler of command streams, and on top of it a maker of networks:
 * net_conv() and its like take a layer's operator and tensors, write the
 * layer's packets and weights as the engine's formats want them, and work
 * out the layer's values from the operator's definition. A test compares
 * those with what the device made of the bytes.
 *
 * Two versions of the vendor's compiler write some layers in two ways; with
 * @newer set a network is written as the later one does.
 *
 * The page table: pages 0 to VAR_PAGES - 1 are the variable buffer's own,
 * then comes one without an entry, and page SEC_PAGE + n is page n of
 * section 0. put_record() has it changed where the stream then is.
 *
 * Fields that have one value in all known streams have it here too.
 */

#ifndef SIGMASTAR_I6C_IPU_ASM_H
#define SIGMASTAR_I6C_IPU_ASM_H

#include "qemu/bitops.h"
#include "qemu/bswap.h"
#include "qemu/host-utils.h"

#define VAR_PAGES       256
#define SEC_PAGES       128
#define SEC_PAGE        (VAR_PAGES + 1)
#define SEC_ADDR        (SEC_PAGE * 8192)
#define SEC_SIZE        (SEC_PAGES * 8192)

typedef struct Net {
    GArray *w;                  /* the command words */
    uint8_t sec[SEC_SIZE];
    uint32_t sec_len;
    uint32_t var_len;
    uint32_t rng;
    uint32_t place;             /* in the weight buffer */
    GByteArray *out[3];         /* what the outputs will hold */
    bool newer;
    uint16_t record[1024];      /* those of the page table after the first */
    unsigned record_len, records;
    bool open;                  /* there is a layer, so the table is taken */
    bool no_table;              /* do not take it */
    unsigned high_page;         /* one more page in the table, if not 0 */
    /* the halves of the engine's memories, see put_move() */
    bool loaded, filled, written;           /* what the layer has done */
    bool weights, input, tile, result;      /* the last turn's half */
    uint8_t weights_at[1 << 15], input_at[1 << 14];     /* and at a place */
    unsigned reads;             /* @w where the next job's begin, or 0 */
    int more[2];                /* blocks in the lists of put_lists() */
} Net;

/* A port's descriptor: runs of @len bytes in @n loops, and on its side */
typedef struct Port {
    uint8_t base;
    bool table;
    uint32_t addr, eng, len;
    unsigned n;
    uint32_t cnt[3];
    int32_t gap[3];
    unsigned m;
    uint32_t elen, ecnt[2];
    int32_t egap[3];
    bool turn;                  /* for a transpose */
} Port;

/* A job of the engine; @pad: left 1, right 2, top 4, bottom 8 */
typedef struct Job {
    uint8_t kernel, pad, stride;
    bool picture;
    uint32_t ci, co, place, w, h, o0;
    int16_t lo, hi;
    bool last;
    bool more;                  /* the slice is not the first of its sum */
    bool wide;                  /* the results are of 2 bytes, or for an ADD */
    uint32_t from, to;          /* bytes of the engine's memory */
    uint32_t bank;              /* from one bank there to the next */
} Job;

#define KERNEL_1X1      0           /* blocks of 16 inputs */
#define KERNEL_1X1_32   1
#define KERNEL_DEPTH    2
#define KERNEL_3X3      3

/* For register 0. put_packet() has the number of words in its place */
#define PORT_MODE       (1 << 26)

/* bits 21-16 say where a read goes, and a copy's write whose bytes it has */
#define PORT_TO(p, to)  (0xc000e004 | (p) << 27 | (p) << 8 | (to) << 16)
#define PORT_READ(p)    PORT_TO(p, 0x01)    /* a copy's */
#define PORT_INPUT      (PORT_TO(1, 0x35) | PORT_MODE)  /* a convolution's */
#define PORT_PICTURE    (PORT_TO(0, 0x35) | PORT_MODE)
#define PORT_POOL       (PORT_TO(0, 0x05) | PORT_MODE)
#define PORT_POOL_N     (PORT_TO(0, 0x35) | PORT_MODE)
#define PORT_RESIZE     (PORT_TO(0, 0x21) | PORT_MODE)
#define PORT_WRITE(p)   (0xc015e084 + ((p) << 27 | (p) << 18))
/* a convolution's, without an ADD and with one */
#define PORT_RESULT     (PORT_WRITE(1) | PORT_MODE | 0xf00)
#define PORT_SUM        (PORT_WRITE(1) | 0x200)
#define PORT_RESIZED    (PORT_WRITE(1) | PORT_MODE | 0xe00)
#define PORT_RESIZED_N  (PORT_WRITE(1) | PORT_MODE | 0xf00)
#define PORT_POOLED_N   (PORT_WRITE(1) | 0xf00)
#define PORT_WEIGHTS    PORT_TO(3, 0x21)
#define PORT_TABLE      PORT_TO(3, 0x35)    /* its first part */
#define PORT_SCRATCH    (PORT_WRITE(1) | 0x400) /* out of the scratch */
#define SCRATCH         0xf0040000          /* that memory, as an address */
#define SCRATCH_SIZE    0x10000
#define PORT_OPERAND    PORT_TO(0, 0x05)
#define PORT_OPERAND_N  PORT_TO(0, 0x0d)    /* the newer one's */

#define ENGINE          0x20000000
#define UNIT_OPERAND    0x800c01a8          /* the steps of an ADD */
#define UNIT_OPERAND_N  0x800c03b0
#define UNIT_SUM        0x8001e320
#define UNIT_RESULT     0x800800a8
#define UNIT_POOL       0x8000015b
#define UNIT_POOL_N     0x803c0d5b
#define UNIT_RESIZE     0x803808ac
#define UNIT_RESIZE_N   0x807c18ac
#define UNIT_TURN       0x800000d3

/*
 * The engine's memory. A pixel's up to 16 channels, a plane's, have a slot of
 * 16 bytes, and planes lie one after the other or in turn in two banks; the
 * rows for a kernel of three are in three banks in turn. The outputs of a job
 * are put behind its inputs here
 */
#define ENGINE_SIZE     0x38000
#define ENGINE_OUT      0x18000
#define SUM_BANK        0x4000      /* from 8 channels of a sum to the next */

/* A record's command, and what follows a stream's last packet */
#define TAKE_RECORD(n)  (0x80380024 | (n) << 23 | 0x3ff << 8)

static uint32_t net_random(Net *net, uint32_t below)
{
    net->rng ^= net->rng << 13;
    net->rng ^= net->rng >> 17;
    net->rng ^= net->rng << 5;
    return net->rng % below;
}

static Net *net_new(uint32_t seed)
{
    Net *net = g_new0(Net, 1);

    net->w = g_array_new(false, false, 4);
    net->rng = seed * 2654435761u | 1;
    for (int i = 0; i < 3; i++) {
        net->out[i] = g_byte_array_new();
    }
    return net;
}

static void net_free(Net *net)
{
    g_array_unref(net->w);
    for (int i = 0; i < 3; i++) {
        g_byte_array_unref(net->out[i]);
    }
    g_free(net);
}

/* The packets */

/*
 * A packet of a port, a unit or the engine says how many words it has for the
 * registers, or 0 if the first is a mask that names them
 */
static void put_packet(Net *net, const uint32_t *w, unsigned n)
{
    uint32_t open = 0xf0000001 | n << 4;
    unsigned at = net->w->len + 1, count = w[0] == ENGINE ? 1 : 0;

    g_array_append_val(net->w, open);
    g_array_append_vals(net->w, w, n);
    if (w[0] == ENGINE || w[0] >> 30 == 3 || w[0] >> 27 == 0x10) {
        uint32_t *h = &g_array_index(net->w, uint32_t, at + count);

        n -= count + 1;
        w += count + 1;
        *h = deposit32(*h, 23, 4, n && (w[0] >> 27 != n - 1 ||
                                        ctpop32(w[0] << 5) != n - 1) ? n : 0);
    }
}

#define PACKET(net, ...)                                                  \
    put_packet(net, (const uint32_t[]) { __VA_ARGS__ },                   \
               sizeof((const uint32_t[]) { __VA_ARGS__ }) / 4)

/* The table's record @n is taken here */
static void put_take(Net *net, unsigned n)
{
    const uint32_t w[] = { 0xf0000013, TAKE_RECORD(n) };

    g_array_append_vals(net->w, w, ARRAY_SIZE(w));
}

/*
 * The engine's side of a port: runs of @len bytes from @addr on in @m loops,
 * each with its step from start to start. The last loop has as many as the
 * port's bytes need, and the others @cnt
 */
static void port_engine(Port *p, uint32_t addr, uint32_t len, unsigned m,
                        const uint32_t *cnt, const int32_t *step)
{
    int32_t last = 0;

    p->eng = addr;
    p->elen = len;
    p->m = m;
    for (unsigned i = 0; i < m; i++) {
        p->egap[i] = step[i] - last - (int32_t)len;
        if (i + 1 < m) {
            p->ecnt[i] = cnt[i];
            last += step[i] * ((int32_t)cnt[i] - 1);
        }
    }
}

static void put_layer(Net *net)
{
    PACKET(net, 0x78000201, 0);
    net->place = 0;
    net->reads = 0;
    net->loaded = net->filled = false;
    net->input = net->result = false;
    net->written = net->tile = true;
    if (!net->open && !net->no_table) {
        put_take(net, 0);
    }
    net->open = true;
}

static void put_bits(uint32_t *r, unsigned *pos, uint32_t v, unsigned n)
{
    for (unsigned i = 0; i < n; i++, ++*pos) {
        r[*pos / 32] |= extract32(v, i, 1) << (*pos % 32);
    }
}

/*
 * The packet @w of a port. The engine's memories for weights, tiles and
 * results are filled in turns, and a bit says which of two halves a turn is:
 * 0 for the first one and for what begins at place 0, else the other one than
 * before. A resize's is that of its tile's number, a copy's is 1 if it is not
 * at place 0, and a transpose's 0. An input's place is known with its job
 * only, see input_half()
 */
static void put_move(Net *net, uint32_t *w, unsigned n, bool turn)
{
    bool write = extract32(w[0], 7, 1), mode = w[0] & PORT_MODE;
    unsigned to = extract32(w[0], 16, 6);
    bool half = w[3] && !turn;

    if (extract32(w[0], 27, 3) >= 3) {
        half = !extract32(w[1], 3, 1) && net->loaded && w[3] && !net->weights;
        if (!extract32(w[1], 3, 1)) {
            uint32_t from = w[3] / 32, len = extract32(w[4], 0, 20);

            net->loaded = true;
            net->weights = half;
            for (uint32_t i = from; i < from + DIV_ROUND_UP(len, 32) &&
                 i < ARRAY_SIZE(net->weights_at); i++) {
                net->weights_at[i] = half;
            }
        }
    } else {
        w[1] |= mode;
        if (mode && write) {
            half = net->result;
        } else if (mode && to == 0x35) {
            half = false;
            net->reads = net->reads ?: net->w->len;
        } else if (mode && (to & ~0x10) == 0x21) {
            net->tile ^= net->written;
            net->written = false;
            half = net->result = net->tile;
        }
        net->written |= write;
    }
    w[0] |= half << (write ? 12 : 22);
    put_packet(net, w, n);
}

static void put_port(Net *net, uint32_t h, const Port *p)
{
    bool scratch = p->addr >= SCRATCH;
    /* an output's address has bit 28, a write to the scratch other modes */
    uint32_t w[12] = {
        h | (scratch ? 0x3d0000 : 0),
        p->base << 23 | p->m << 8 | p->n << 5 | p->table << 3 |
        (extract32(h, 27, 3) < 3 ? 0x1800 : !p->table ? 0x1811 :
         1 | !!(p->len % 32) << 12 | (p->len % 16 || !net->newer) << 11) |
        (scratch ? 7 << 27 : 0),
        p->addr | (p->base >= 4 ? 1 << 28 : 0), p->eng,
    };
    unsigned pos = 0;

    put_bits(w + 4, &pos, p->len, 20);
    for (unsigned i = 0; i < p->n; i++) {
        put_bits(w + 4, &pos, p->cnt[i], 14);
    }
    for (unsigned i = 0; i < p->n; i++) {
        put_bits(w + 4, &pos, p->gap[i], 29);
    }
    put_bits(w + 4, &pos, p->elen, 20);
    for (unsigned i = 0; i + 1 < p->m; i++) {
        put_bits(w + 4, &pos, p->ecnt[i], 14);
    }
    for (unsigned i = 0; i < p->m; i++) {
        put_bits(w + 4, &pos, p->egap[i], 21);
    }
    /* the ports 3 and 4 have 5 registers */
    put_move(net, w, extract32(h, 27, 3) < 3 ? ARRAY_SIZE(w) : 6, p->turn);
}

/* The picture's colour conversion, the same in all streams this device reads */
static void put_colour(Net *net)
{
    PACKET(net, 0x10000000 | 23 << 16 | 0xc008, 0x80003b60, 0x22502000,
           0x8ef88600, 0x4a7c2000, 0x32688000, 0x26cc2000);
}

/*
 * The lists of the engine's blocks of 8 KiB that a convolution has, @in for
 * its input and @out for its results. Only their numbers count
 */
#define IN_LIST(n)      (0x10000d80 | ((n) * 2 - 1) << 16)
#define OUT_LIST(n)     (0x10000f80 | ((n) * 2 - 1) << 16)

static void put_lists(Net *net, unsigned in, unsigned out)
{
    for (int i = 0; i < 2; i++) {
        unsigned n = (i ? out : in) + net->more[i], words = DIV_ROUND_UP(n, 2);
        uint32_t w[2 + ENGINE_SIZE / 0x2000 / 2];

        g_assert(n && words < ARRAY_SIZE(w));
        w[0] = i ? OUT_LIST(n) : IN_LIST(n);
        for (unsigned k = 0; k < words; k++) {
            w[1 + k] = k == n / 2 ? 0x0101 : 0x01010101;
        }
        PACKET(net, 0x40000000 | (i ? 47 : 45));
        put_packet(net, w, 1 + words);
    }
    PACKET(net, 0x40000000);
}

/*
 * A read of an NV12 picture of @height rows: @h rows of @w pixels from @x, @y
 * on. What it has too many as the picture is in pairs of columns and rows,
 * the engine leaves out. The rows are the first of @loops, and @again and
 * @gap are a second one's. They go to the banks from @row on, padding counted
 */
typedef struct Picture {
    uint32_t pitch, height;
    uint32_t x, y, w, h, row, from, bank;
    unsigned loops;
    uint32_t again;
    int32_t gap;
} Picture;

static void put_picture(Net *net, const Picture *t)
{
    uint32_t x = t->x & ~1, y = t->y & ~1;
    uint32_t len = t->w * 4, run = ROUND_UP(t->w, 2);
    unsigned m = t->row % 3 ? 1 : 2;
    uint32_t p[12] = {
        PORT_PICTURE,
        4 << 23 | (t->y & 1) << 22 | (t->x & 1) << 20 | 7 << 16 | 0x1800 |
        m << 8 | t->loops << 5,
        1 << 28 | (y * t->pitch + x),
    };
    Port e;
    unsigned pos = 0;

    g_assert_cmpuint((t->x + t->w) % 2 + (t->y + t->h) % 2, ==, 0);
    port_engine(&e, 0, len, m, (const uint32_t[]) { 3, 0 }, (const int32_t[]) {
        t->bank, ROUND_UP(len, 16), 0,
    });
    p[3] = t->from + t->row % 3 * t->bank +
           t->row / 3 * ROUND_UP(len, 16);
    put_bits(p + 4, &pos, t->pitch * (t->height - y + y / 2), 20);
    pos = 26;
    put_bits(p + 4, &pos, run, 20);
    put_bits(p + 4, &pos, ROUND_UP(t->h, 2), 14);
    if (t->loops > 1) {
        put_bits(p + 4, &pos, t->again, 14);
    }
    put_bits(p + 4, &pos, t->pitch - run, 29);
    if (t->loops > 1) {
        put_bits(p + 4, &pos, t->gap, 29);
    }
    put_bits(p + 4, &pos, e.elen, 20);
    if (m > 1) {
        put_bits(p + 4, &pos, e.ecnt[0], 14);
    }
    for (unsigned i = 0; i < m; i++) {
        put_bits(p + 4, &pos, e.egap[i], 21);
    }
    put_move(net, p, ARRAY_SIZE(p), false);
}

/* The turn of the @len bytes that the reads before it brought, by names */
static void put_turn(Net *net, uint32_t len)
{
    PACKET(net, UNIT_TURN, 2u << 27 | 1 << 0 | 1 << 2, 0x610000,
           DIV_ROUND_UP(len, 128) * 2 << 16);
}

/* A row in the engine's memory, and a plane there, in slots */
static uint32_t job_line(const Job *j)
{
    return j->picture ? ROUND_UP(DIV_ROUND_UP(j->w, 4), 2) :
           j->kernel & 2 ? ROUND_UP(j->w, 2) : j->w;
}

static uint32_t job_plane(const Job *j)
{
    uint32_t h = j->h + (j->pad >> 2 & 1);

    return job_line(j) * (j->kernel & 2 ? DIV_ROUND_UP(h, 3) : j->h);
}

/*
 * The sizes of the weights, in rows of 32 bytes less 1: those of a whole
 * block of inputs by outputs, of the inputs that are left over, of what is
 * left of both, and of the outputs left over. 31 stands for none
 */
static uint32_t job_sizes(const Job *j)
{
    static const uint8_t in[] = { 16, 32, 16, 8 }, out[] = { 16, 8, 1, 4 };
    bool first = j->kernel == KERNEL_3X3 && j->ci == 3;
    int taps = j->kernel & 2 ? 9 : 1;
    int bi = in[j->kernel], bo = first ? 8 : out[j->kernel];
    int co = j->kernel == KERNEL_DEPTH ? 1 : j->co;
    int ri = j->ci % bi ? pow2ceil(j->ci % bi) : 0, ro = co % bo;
    int i = j->ci < bi ? ri : bi, o = co < bo ? ro : bo;

    if (j->kernel == KERNEL_DEPTH) {
        ro = 1;
    }
#define ROWS(i, o) ((i) && (o) ? DIV_ROUND_UP(taps * (i) * (o), 32) - 1 : 31)
    return ROWS(i, o) | ROWS(ri, o) << 5 | ROWS(ri, ro) << 10 |
           ROWS(i, ro) << 15;
#undef ROWS
}

/*
 * The half that the reads for job @j take, whose input is from slot @from on.
 * Another bit says that a kernel of three goes over it, but for the picture
 */
static void input_half(Net *net, const Job *j, uint32_t from)
{
    bool rows = j->kernel & 2 && !j->picture;

    net->input = net->filled && from && !net->input;
    net->filled = true;
    net->input_at[from] = net->input;
    for (unsigned i = net->reads; i < net->w->len;) {
        uint32_t *w = &g_array_index(net->w, uint32_t, i);

        if (w[1] >> 30 == 3 && extract32(w[1], 16, 6) == 0x35 &&
            extract32(w[1], 27, 3) < 3) {
            w[1] |= net->input << 22;
            w[2] |= rows << 4;
        }
        i += 1 + extract32(w[0], 4, 24);
    }
    net->reads = 0;
}

static void put_engine(Net *net, const Job *j)
{
    int stride = j->stride ?: 1;
    bool three = j->kernel == KERNEL_3X3 && j->ci == 3;
    /* only the picture's rows and planes of a 1x1 kernel start at any slot */
    uint32_t unit = j->kernel & 2 && !j->picture ? 32 : 16;
    uint32_t from = j->from / unit;

    if (net->reads) {
        input_half(net, j, from);
    }
    if (j->last && net->written) {
        net->result = j->to;
        net->written = false;
    }
    /* only the last job of a sum has a clamp */
    put_packet(net, (const uint32_t[]) {
        ENGINE, 0x803d0d0c | j->last << 7 | net->result << 22 |
        net->weights_at[j->place / 32 % ARRAY_SIZE(net->weights_at)] << 17 |
        net->input_at[from] << 12,
        j->kernel | three << 2 | 1 << 3 | (j->ci - 1) << 5 |
        (j->kernel == KERNEL_DEPTH ? 0 : (j->co - 1) << 18),
        j->place / 32 << 14 | from,
        (j->pad & 1) << 16 | (j->pad >> 1 & 1) << 20 |
        (j->pad >> 2 & 1) << 24 | (uint32_t)(j->pad >> 3) << 28 |
        job_plane(j),
        j->w | j->h << 11 | 1 << 21,
        0x02100001 | stride << 10 | stride << 15 | j->more << 30,
        (j->last ? j->to / 16 : 0) << 15,
        j->wide * (3 << 29) | 1 << 28 | j->o0 / 8 << 20 | job_sizes(j),
        (uint32_t)j->lo << 16 | (uint16_t)j->hi,
    }, j->last ? 10 : 9);
}

/* Bytes into section 0; returns their address in the page table */
static uint32_t put_section0(Net *net, const void *p, uint32_t len)
{
    uint32_t at = net->sec_len;

    g_assert_cmpuint(at + len, <=, SEC_SIZE);
    memcpy(net->sec + at, p, len);
    net->sec_len = ROUND_UP(at + len, 32);
    return SEC_ADDR + at;
}

/*
 * A table of @n outputs, in its two reads: the first @less bytes short, the
 * second from @gap bytes further on
 */
static void put_table(Net *net, unsigned n, const int16_t *bias,
                      const uint16_t *mult, const uint8_t *s1,
                      const uint8_t *s2, unsigned less, unsigned gap)
{
    g_autofree uint8_t *t = g_malloc(n * 6);
    Port p = { .table = true, .len = n * 4 - less };

    for (unsigned i = 0; i < n; i++) {
        stw_le_p(t + i * 2, bias[i]);
        stw_le_p(t + (n + i) * 2, mult[i]);
        t[n * 4 + i] = s1[i];
        t[n * 5 + i] = s2[i];
    }
    p.addr = put_section0(net, t, n * 6);
    /* two runs, whose place has what a run lacks to whole slots above it */
    port_engine(&p, (-(n * 2) % 16) << 20, n * 2, 1, NULL,
                (const int32_t[]) { 2048 });
    put_port(net, PORT_TABLE, &p);
    p.addr += p.len + gap;
    p.len = n * 2;
    port_engine(&p, 0x1000 | (-n % 16) << 20, n, 1, NULL,
                (const int32_t[]) { 1024 });
    put_port(net, PORT_WEIGHTS, &p);
}

/* Weights into the weight buffer; returns their place */
static uint32_t put_weights(Net *net, const void *p, uint32_t len)
{
    Port port = {
        .addr = put_section0(net, p, len), .eng = net->place, .len = len,
    };

    put_port(net, PORT_WEIGHTS, &port);
    net->place += ROUND_UP(len, 32);
    return port.eng;
}

/* Weights that are in section 0 already, at @addr, to @place */
static void put_load(Net *net, uint32_t addr, uint32_t place, uint32_t len)
{
    put_port(net, PORT_WEIGHTS, &(Port) {
        .addr = addr, .eng = place, .len = len,
    });
}

/*
 * The stream, in raw chunks: what all streams end with is in one of its own,
 * as in the vendor's, behind packets that do nothing and fill the one before
 * it. Or, with the newer form, all is in one that zeros fill
 */
static uint8_t *net_stream(const Net *net, uint32_t *len)
{
    static const uint32_t fill[] = {
        0xf0000021, 0x10030000, 0, 0xf0000011, 0x71300000,
    };
    static const uint32_t end[] = {
        2, 0xf0000021, 0x40000200, 0x38040000,
        0x40000000, 0x40000022, 0x38340000, 0x00000001,
    };
    static const uint32_t zero[3];
    static const struct {
        uint8_t from, n;
    } use[4] = { { 0, 0 }, { 0, 5 }, { 3, 2 }, { 0, 3 } };
    g_autoptr(GArray) w = g_array_new(false, false, 4);
    uint32_t units = 0;
    uint8_t *p;

    g_array_append_val(w, units);
    g_array_append_vals(w, net->w->data, net->w->len);
    if (net->newer) {
        g_array_append_vals(w, end + 1, ARRAY_SIZE(end) - 1);
        g_array_append_vals(w, zero, -w->len % 4);
        units = w->len / 4;
    } else {
        unsigned left = -w->len % 4;

        g_array_append_vals(w, fill + use[left].from, use[left].n);
        units = w->len / 4;
        g_array_append_vals(w, end, ARRAY_SIZE(end));
    }
    g_assert_cmpuint(w->len % 4, ==, 0);
    g_array_index(w, uint32_t, 0) = units;
    *len = w->len * 4;
    p = g_malloc(*len);
    for (unsigned i = 0; i < w->len; i++) {
        stl_le_p(p + i * 4, g_array_index(w, uint32_t, i));
    }
    return p;
}

#define TABLE_SIZE      ROUND_UP((9 + VAR_PAGES + SEC_PAGES + 1024) * 2, 16)

static uint8_t *put_run(uint8_t *p, unsigned n, unsigned page, unsigned entry)
{
    stw_le_p(p, n);
    stw_le_p(p + 2, page);
    for (unsigned i = 0; i < n; i++) {
        stw_le_p(p + 4 + i * 2, entry + i);
    }
    return p + 4 + n * 2;
}

static void net_page_table(const Net *net, uint8_t *p)
{
    memset(p, 0, TABLE_SIZE);
    stw_le_p(p, VAR_PAGES + SEC_PAGES + !!net->high_page);
    p = put_run(p + 4, VAR_PAGES, 0, 0);
    p = put_run(p, SEC_PAGES, SEC_PAGE, 0);
    if (net->high_page) {
        p = put_run(p, 1, net->high_page, 0);
    }
    for (unsigned i = 0; i < net->record_len; i++) {
        stw_le_p(p + i * 2, net->record[i]);
    }
}

/* One more record: @n pages, each its number and its new entry, taken here */
static void put_record(Net *net, unsigned n, const uint16_t (*page)[2])
{
    uint16_t *p = net->record + net->record_len;

    net->record_len += 2 + n * 3;
    g_assert_cmpuint(net->record_len, <=, ARRAY_SIZE(net->record));
    *p++ = n;
    *p++ = ++net->records;
    put_take(net, net->records);
    for (unsigned i = 0; i < n; i++) {
        *p++ = 1;
        *p++ = page[i][0];
        *p++ = page[i][1];
    }
}

/* What comes next into section 0 starts a page; returns its number */
static unsigned sec_new_page(Net *net)
{
    net->sec_len = ROUND_UP(net->sec_len, 8192);
    return SEC_PAGE + net->sec_len / 8192;
}

/* The networks */

/* A tensor, and the values that it is to have */
typedef struct Tens {
    int w, h, c;
    bool plane;                 /* of 16 channels, else pixels */
    int e;                      /* bytes a value */
    int gap, row_gap;           /* bytes after a pixel, and after a row */
    int plane_gap;              /* and after a plane */
    uint32_t addr;
    int *v;
} Tens;

static int *tens_at(const Tens *t, int y, int x, int c)
{
    return &t->v[(y * t->w + x) * t->c + c];
}

static int tens_row(const Tens *t)
{
    return (t->plane ? 16 * t->e : t->c * t->e + t->gap) * t->w + t->row_gap;
}

static int tens_plane(const Tens *t)
{
    return tens_row(t) * t->h + t->plane_gap;
}

/* A part of a tensor */
typedef struct Box {
    int x, w, y, h, c0, c;
} Box;

/* It, as a port moves it; of planes, whole ones */
static Port tens_box(const Tens *t, const Box *b)
{
    Port p = {
        .base = 2, .n = 2, .addr = t->addr + b->y * tens_row(t),
    };
    int pixel = t->plane ? 16 * t->e : t->c * t->e + t->gap;

    p.addr += b->x * pixel;
    if (t->plane) {
        p.addr += b->c0 / 16 * tens_plane(t);
        p.len = b->w * pixel;
        p.cnt[0] = b->h;
        p.gap[0] = tens_row(t) - b->w * pixel;
        p.cnt[1] = DIV_ROUND_UP(b->c, 16);
        p.gap[1] = p.gap[0] + tens_plane(t) - b->h * tens_row(t);
    } else {
        p.addr += b->c0 * t->e;
        p.len = b->c * t->e;
        p.cnt[0] = b->w;
        p.gap[0] = pixel - p.len;
        p.cnt[1] = b->h;
        p.gap[1] = p.gap[0] + tens_row(t) - b->w * pixel;
        if (!p.gap[0]) {
            /* a row in one piece */
            p.len *= b->w;
            p.cnt[0] = b->h;
            p.gap[0] = p.gap[1];
            p.cnt[1] = 1;
        }
    }
    return p;
}

/* Channels @c0 to @c0 + @c - 1 of @h rows from @y on */
static Port tens_rows(const Tens *t, int c0, int c, int y, int h)
{
    return tens_box(t, &(Box) { 0, t->w, y, h, c0, c });
}

static Port tens_port(const Tens *t, int c0, int c)
{
    return tens_rows(t, c0, c, 0, t->h);
}

/*
 * A move of part @b of @t whose planes are a slot a pixel in the engine's
 * memory, from @eng on: one after the other, or in turn there and @bank
 * further on. With 2 @ports one has the first row of each plane and one the
 * others, with 3 there is one a plane
 */
static void put_planes(Net *net, uint32_t h, const Tens *t, const Box *b,
                       uint32_t eng, uint32_t bank, int ports)
{
    int32_t area = b->w * b->h * 16;
    int unit = t->plane ? 16 : MIN(b->c, 16);
    int planes = DIV_ROUND_UP(b->c, 16);
    /* pixels with a rest, or an odd number of planes in two banks */
    bool apart = ports == 3 ||
                 (!t->plane && (b->c % 16 || (bank && planes % 2)));
    Port p;

    if (planes > 1 && apart) {
        for (int i = 0; i < planes; i++) {
            Box one = *b;

            one.c0 += i * 16;
            one.c = MIN(16, b->c - i * 16);
            put_planes(net, h, t, &one, eng + (bank ? i / 2 * area +
                                               i % 2 * bank : i * area),
                       0, 0);
        }
        return;
    }
    if (planes <= 2 && ports == 2) {
        /* two ports of two planes are taken for one a plane */
        ports = 0;
    }
    for (int i = 0; i < (ports == 2 && b->h > 1 ? 2 : 1); i++) {
        Box part = *b;
        uint32_t at = eng;

        if (ports == 2) {
            part.y += i;
            part.h = i ? b->h - 1 : 1;
            at += i * b->w * 16;
        }
        p = tens_box(t, &part);
        if (t->plane) {
            port_engine(&p, at, part.h * b->w * 16, bank ? 2 : 1,
                        (const uint32_t[]) { 2 }, (const int32_t[]) {
                bank ?: area, area,
            });
        } else if (planes == 1) {
            port_engine(&p, at, unit, 1, NULL, (const int32_t[]) { 16 });
        } else if (bank) {
            port_engine(&p, at, 16, 3, (const uint32_t[]) { 2, planes / 2 },
                        (const int32_t[]) { bank, area, 16 });
        } else {
            port_engine(&p, at, 16, 2, (const uint32_t[]) { planes },
                        (const int32_t[]) { area, 16 });
        }
        put_port(net, h, &p);
    }
}

/*
 * A write of part @b of @t, of 2 bytes a value: a slot has 8 channels, and
 * those from the 9th on are @bank further on
 */
static void put_halves(Net *net, uint32_t h, const Tens *t, const Box *b,
                       uint32_t eng, uint32_t bank)
{
    for (int i = 0; i < b->c; i += 16, eng += b->w * b->h * 16) {
        int c = t->plane ? 16 : MIN(16, b->c - i);
        Box one = *b;

        if (c == 16) {
            Port p;

            one.c0 += i;
            one.c = 16;
            p = tens_box(t, &one);
            port_engine(&p, eng, 16, 2, (const uint32_t[]) { 2 },
                        (const int32_t[]) { bank, 16 });
            put_port(net, h, &p);
            continue;
        }
        for (int j = 0; j < c; j += 8) {
            Port p;

            one.c0 = b->c0 + i + j;
            one.c = MIN(8, c - j);
            p = tens_box(t, &one);
            port_engine(&p, eng + (j ? bank : 0), one.c * 2, 1, NULL,
                        (const int32_t[]) { 16 });
            put_port(net, h, &p);
        }
    }
}

static void tens_place(Net *net, Tens *t)
{
    Port p = tens_port(t, 0, t->c);
    uint32_t len = (p.len + MAX(p.gap[0], 0)) * p.cnt[0] * p.cnt[1] +
                   (abs(t->row_gap) + 1 + abs(t->plane_gap)) * p.cnt[1];

    t->addr = net->var_len;
    net->var_len = ROUND_UP(net->var_len + len, 64);
    g_assert_cmpuint(net->var_len, <=, VAR_PAGES * 8192);
    t->v = g_new0(int, (size_t)t->w * t->h * t->c);
}

static void tens_free(Tens *t)
{
    g_free(t->v);
    t->v = NULL;
}

/*
 * An ADD: the operand times @m0 by 2^@k0 (kept within @most both ways, if
 * that is not 0) times @m2 and the result times @m1, together by 2^@k1, and
 * that times @m3 by 2^@k3
 */
typedef struct Add {
    int m0, k0, most;
    int m1, m2, k1;
    int m3, k3;
} Add;

/* The first compiler's, whose sum alone has a scale; the newer one's */
#define ADD_SUM(a, b)       { 1, 0, 0, (a), (b), 15, 1, 0 }
#define ADD_THREE(a, b, k)  { 16448, 7, 32767, (a), (b), (k), 32641, 22 }

/* A convolution, by its definition */
typedef struct Conv {
    int kernel;                 /* of the job */
    int stride, pad;
    int slice;                  /* inputs a slice, 0 for as many as go */
    int rows, cols;             /* outputs a tile, 0 for as many as go */
    int lo, hi;
    const Tens *add;
    Add scale;
    const uint8_t *picture;     /* NV12, the chroma after the last row */
    int pitch;
    /* for streams that are to be refused, or take long */
    bool blind;                 /* do not work out the values */
    int short_load, short_table, table_gap;
    /* a page and its new entry before each job and after the last, or 0s */
    const uint16_t (*moved)[2];
    bool spare;                 /* read rows more, to fill up the banks */
    int ports;                  /* as in put_planes() */
    bool across;                /* a port a row, across the planes */
} Conv;

/* The weights of a slice in the order of the engine's weight buffer */
static uint32_t pack_weights(uint8_t *p, const Conv *v, const int8_t *w,
                             int c, int o0, int co, int c0, int ci)
{
    bool first = v->picture != NULL;
    uint32_t n = 0;

#define W(o, t, i) w[((o) * (v->kernel & 2 ? 9 : 1) + (t)) * c + (i)]
    if (v->kernel == KERNEL_DEPTH) {
        for (int t = 0; t < 9; t++) {
            for (int i = 0; i < pow2ceil(ci); i++) {
                p[n++] = i < ci ? W(0, t, c0 + i) : 0x55;
            }
        }
    } else if (v->kernel != KERNEL_3X3) {
        int block = v->kernel == KERNEL_1X1_32 ? 32 : 16;

        for (int o = o0; o < o0 + co; o += 256 / block) {
            for (int b = c0; b < c0 + ci; b += block) {
                int nb = MIN(block, c0 + ci - b);

                for (int k = o; k < MIN(o + 256 / block, o0 + co); k++) {
                    for (int i = 0; i < pow2ceil(nb); i++) {
                        p[n++] = i < nb ? W(k, 0, b + i) : 0x55;
                    }
                }
                n = ROUND_UP(n, 32);
            }
        }
    } else if (first) {
        for (int o = o0; o < o0 + co; o++) {
            for (int t = 0; t < 9; t++) {
                for (int i = 0; i < 4; i++) {
                    p[n++] = i < ci ? W(o, t, c0 + i) : 0x55;
                }
            }
        }
    } else {
        for (int o = o0; o < o0 + co; o += 4) {
            for (int b = c0; b < c0 + ci; b += 8) {
                int nb = MIN(8, c0 + ci - b);

                for (int k = o; k < MIN(o + 4, o0 + co); k++) {
                    for (int t = 0; t < 9; t++) {
                        for (int i = 0; i < nb; i++) {
                            p[n++] = W(k, t, b + i);
                        }
                    }
                }
                if (nb < 8) {
                    n = ROUND_UP(n, 32);
                }
            }
        }
    }
#undef W
    return ROUND_UP(n, 32);
}

/*
 * The steps @from to @to - 1 of an ADD, for channels 8 * @n on of a tile of
 * @area pixels whose sum is at @place
 */
static void put_add(Net *net, const Add *a, int from, int to, uint32_t area,
                    uint32_t place, uint32_t n)
{
    for (int i = from; i < to; i++) {
        switch (i) {
        case 0:
            PACKET(net, net->newer ? UNIT_OPERAND_N : UNIT_OPERAND,
                   0x02040000 | a->k0 << 19 | area, 0, n << 27,
                   a->most ? (uint32_t)-a->most << 16 | a->most : 0, a->m0);
            break;
        case 1:
            PACKET(net, UNIT_SUM | !!place << 17,
                   0x02070000 | a->k1 << 19 | area,
                   (place + n * SUM_BANK) << 10, 0, 0,
                   (uint32_t)a->m1 << 16 | a->m2);
            break;
        case 2:
            PACKET(net, UNIT_RESULT,
                   0x00030000 | (uint32_t)a->k3 << 26 | area, 0, n << 28, 0,
                   a->m3);
            break;
        }
    }
}

/*
 * The reads of @rows rows for job @j with a kernel of three, from part @b of
 * @t: a row is in the bank after that of the row before, the padding's too.
 * After a row of padding the first two have a port of their own
 */
static void put_banks(Net *net, const Tens *t, const Box *b, const Job *j,
                      int rows, int ports, bool across)
{
    uint32_t line = job_line(j) * 16, plane = job_plane(j) * 16;
    int planes = DIV_ROUND_UP(b->c, 16), top = j->pad >> 2 & 1;
    /*
     * A port can have all planes if their rows fill the banks. But two ports
     * of two planes are taken for one a plane
     */
    bool whole = t->plane && ports != 3 && (rows + top) % 3 == 0 &&
                 (across || planes != 2 || !top);

    for (int i = 0; i < (whole ? 1 : planes); i++) {
        Box part = *b;
        int c = whole ? b->c : MIN(16, b->c - i * 16);

        part.c0 += i * 16;
        part.c = c;
        for (int y = 0; y < rows; y += part.h) {
            int row = y + top, n = whole ? planes : 1;
            uint32_t at = j->from + i * plane + row % 3 * j->bank +
                          row / 3 * line;
            Port p;

            part.y = b->y + y;
            part.h = row % 3 ? MIN(across ? 1 : 2, rows - y) : rows - y;
            p = tens_box(t, &part);
            if (!t->plane && c < 16) {
                port_engine(&p, at, c, 3, (const uint32_t[]) {
                    b->w, row % 3 ? 2 : 3,
                }, (const int32_t[]) { 16, j->bank, line });
            } else if (row % 3) {
                port_engine(&p, at, b->w * 16, 2,
                            (const uint32_t[]) { part.h },
                            (const int32_t[]) { j->bank, plane });
            } else {
                port_engine(&p, at, b->w * 16, 1 + (part.h > 3 || n > 1) +
                            (n > 1), (const uint32_t[]) {
                    3, DIV_ROUND_UP(part.h, 3),
                }, (const int32_t[]) { j->bank, line, plane });
            }
            put_port(net, PORT_INPUT, &p);
        }
    }
}

/* The reads of job @j: @v's input @in from @x, @y and channel @c0 on */
static void put_input(Net *net, const Conv *v, const Tens *in, const Job *j,
                      int x, int y, int c0)
{
    Box b = { x, j->w, y, j->h, c0, j->ci };
    int top = j->pad >> 2 & 1, rows = j->h;

    if (v->picture) {
        Picture p = {
            .pitch = v->pitch, .height = in->h, .x = x, .y = y, .w = j->w,
            .h = top ? 2 : j->h, .row = top, .from = j->from,
            .bank = j->bank,
            .loops = net->newer ? 2 : 1, .again = 1,
        };

        put_picture(net, &p);
        if (top) {
            p.y += 2;
            p.h = j->h - 2;
            p.row = 3;
            put_picture(net, &p);
        }
    } else if (j->kernel & 2) {
        if (v->spare) {
            rows = QEMU_ALIGN_UP(j->h + top, 3) - top;
        }
        put_banks(net, in, &b, j, rows, v->ports, v->across);
    } else {
        put_planes(net, PORT_INPUT, in, &b, j->from,
                   j->kernel == KERNEL_1X1_32 && j->ci > 16 ? j->bank : 0,
                   v->ports);
    }
}

static void put_moved(Net *net, const Conv *v, unsigned k)
{
    if (v->moved && v->moved[k][0]) {
        put_record(net, 1, &v->moved[k]);
    }
}

static int conv_in(const Conv *v, const Tens *in, int y, int x, int c)
{
    if (y < 0 || y >= in->h || x < 0 || x >= in->w) {
        return 0;
    }
    if (v->picture) {
        /* red, green and blue from NV12, as the six words say */
        static const int fu[] = { 0, -1536, 15200 }, fv[] = { 12904, -3832, 0 };
        const uint8_t *uv = v->picture + (in->h + y / 2) * v->pitch +
                            x / 2 * 2;
        int n = 8192 * v->picture[y * v->pitch + x] + fu[c] * (uv[0] - 128) +
                fv[c] * (uv[1] - 128) + 4224;

        return MIN(MAX(n, 0) >> 13, 255);
    }
    return *tens_at(in, y, x, c);
}

/* floor(@n / 2^@s) with halves up */
static int64_t round_up(int64_t n, int s)
{
    int64_t d = 1LL << s;

    n = s ? n + d / 2 : n;
    return n >= 0 ? n / d : -((-n + d - 1) / d);
}

/* The size of @n places after the kernel, with @pad places more */
static int conv_size(const Conv *v, int n, int pad)
{
    return (n + pad - (v->kernel & 2 ? 3 : 1)) / v->stride + 1;
}

/* The bytes that @planes planes of the input of @j take of a bank */
static uint32_t conv_room(const Job *j, int planes)
{
    if (j->kernel == KERNEL_1X1_32) {
        planes = DIV_ROUND_UP(planes, 2);
    }
    return planes * job_plane(j) * 16;
}

/* @v's padding, less or more of it at the far sides so that all is used */
static int conv_pad(const Conv *v, int w, int h)
{
    int left = v->pad & 1, top = v->pad >> 2 & 1;

    return left | ((w + left - 3) & 1) << 1 | top << 2 |
           ((h + top - 3) & 1) << 3;
}

/*
 * The layer @in -> @out, whose size and address this sets; its weights are
 * random. The picture's tensor @in has a size but no values
 */
static void net_conv(Net *net, const Conv *v, const Tens *in, Tens *out)
{
    bool depth = v->kernel == KERNEL_DEPTH;
    int taps = v->kernel & 2 ? 9 : 1, side = v->kernel & 2 ? 3 : 1;
    int left = v->pad & 1, right = v->pad >> 1 & 1;
    int top = v->pad >> 2 & 1, bottom = v->pad >> 3;
    int oc, outs, group, slice = v->slice ?: 128;
    bool alone;                 /* a slice of outputs is a tile */
    g_autofree int8_t *w = NULL;
    g_autofree int64_t *acc = NULL;
    g_autofree int16_t *bias = NULL;
    g_autofree uint16_t *mult = NULL;
    g_autofree uint8_t *s1 = NULL, *s2 = NULL, *p = NULL;
    g_autoptr(GArray) place = NULL;
    int rows, cols;
    uint32_t bank, half = 0, to;
    Job all;

    out->w = conv_size(v, in->w, left + right);
    out->h = conv_size(v, in->h, top + bottom);
    tens_place(net, out);
    oc = out->c;
    outs = depth ? 1 : oc;
    slice = depth ? 16 : MIN(slice, in->c);
    w = g_new(int8_t, outs * taps * in->c);
    for (int i = 0; i < outs * taps * in->c; i++) {
        w[i] = net_random(net, 256) - 128;
    }
    bias = g_new0(int16_t, oc);
    mult = g_new0(uint16_t, oc);
    s1 = g_new0(uint8_t, oc);
    s2 = g_new0(uint8_t, oc);
    acc = g_new0(int64_t, out->w * out->h);
    for (int o = 0; o < oc && !v->blind; o++) {
        int64_t most = 0;

        for (int y = 0; y < out->h; y++) {
            for (int x = 0; x < out->w; x++) {
                int64_t sum = 0;

                for (int t = 0; t < taps; t++) {
                    int iy = y * v->stride - top + t / side;
                    int ix = x * v->stride - left + t % side;

                    for (int c = depth ? o : 0;
                         c < (depth ? o + 1 : in->c); c++) {
                        sum += conv_in(v, in, iy, ix, c) *
                               w[((depth ? 0 : o) * taps + t) * in->c + c];
                    }
                }
                acc[y * out->w + x] = sum;
                most = MAX(most, ABS(sum));
            }
        }
        /* shifts that bring the values to the clamp's size */
        s1[o] = MAX(64 - clz64(most) - (v->hi > 255 ? 13 : 8), 0);
        s2[o] = 14 + net_random(net, 2);
        bias[o] = net_random(net, 101) - 20;
        mult[o] = 16385 + net_random(net, 16371);
        for (int i = 0; i < out->w * out->h; i++) {
            int64_t z = round_up(ABS(acc[i]), s1[o]);

            z = round_up(((acc[i] < 0 ? -z : z) + bias[o]) * mult[o], s2[o]);
            z = MIN(MAX(z, v->lo), v->hi);
            if (v->add) {
                const Add *a = &v->scale;
                int64_t n = round_up((int64_t)v->add->v[i * oc + o] * a->m0,
                                     a->k0);

                n = a->most ? MIN(MAX(n, -a->most), a->most) : n;
                z = round_up(z * a->m1 + n * a->m2, a->k1);
                z = MIN(MAX(round_up(z * a->m3, a->k3), 0), 255);
            }
            out->v[i * oc + o] = z;
        }
    }

    /* tiles that the engine has the room for */
    alone = v->add || out->e == 2;
    group = depth || v->add ? 16 : 64;
    rows = v->rows ?: out->h;
    cols = v->cols ?: out->w;
    for (;; rows--) {
        Job j = {
            .kernel = v->kernel, .picture = v->picture, .pad = 4,
            .w = MIN((cols - 1) * v->stride + side, in->w),
            .h = MIN((rows - 1) * v->stride + side, in->h),
        };
        uint32_t size = rows * cols * ROUND_UP(alone ? MIN(oc, group) : oc,
                                               16);

        g_assert_cmpint(rows, >, 0);
        if (conv_room(&j, DIV_ROUND_UP(slice, 16)) <=
            (v->kernel ? 0x8000 : ENGINE_OUT) &&
            size <= (v->add ? SUM_BANK : out->e == 2 ? 0x8000 : 0x20000) &&
            (!v->add || rows * cols < 512)) {
            break;
        }
    }
    bank = 0x4000 + net_random(net, 3) * 0x2000;
    all = (Job) { .kernel = v->kernel, .pad = 4, .w = in->w, .h = in->h };
    if (v->picture || conv_room(&all, DIV_ROUND_UP(in->c, 16)) > bank) {
        bank = 0x8000;
    }
    if (v->kernel == KERNEL_1X1) {
        bank = ENGINE_OUT / 2;  /* its planes are in one piece */
    }
    if (out->e == 2) {
        half = rows * cols * ROUND_UP(MIN(oc, group), 16) <= 0x6000 &&
               net_random(net, 2) ? 0x6000 : 0x8000;
    }
    to = net_random(net, 4) * 0x400;
    if (v->add) {
        to = net_random(net, 2) * 0x2000;
    } else if (out->e == 2 &&
               to + rows * cols * ROUND_UP(MIN(oc, group), 16) > half) {
        to = 0;
    }

    put_layer(net);
    put_lists(net, bank / 0x2000 * (v->kernel & 2 ? 3 : 2),
              v->add ? 4 : out->e == 2 ? half / 0x2000 * 2 :
              DIV_ROUND_UP(to + rows * cols * ROUND_UP(oc, 16), 0x2000));
    if (v->picture) {
        put_colour(net);
    }
    put_table(net, oc, bias, mult, s1, s2, v->short_table, v->table_gap);
    p = g_malloc(256 * 1024);
    place = g_array_new(false, false, 4);
    for (int y0 = 0; y0 < out->h; y0 += rows) {
        for (int x0 = 0; x0 < out->w; x0 += cols) {
            /* the tile, its input, and the padding it still has */
            Box b = {
                x0, MIN(cols, out->w - x0), y0, MIN(rows, out->h - y0), 0, oc,
            };
            int x = x0 * v->stride - left, y = y0 * v->stride - top;
            int x1 = x + (b.w - 1) * v->stride + side;
            int y1 = y + (b.h - 1) * v->stride + side;
            Job j = {
                .kernel = v->kernel, .stride = v->stride,
                .pad = (x < 0) | (x1 > in->w) << 1 | (y < 0) << 2 |
                       (y1 > in->h) << 3,
                .picture = v->picture, .lo = v->lo, .hi = v->hi,
                .bank = bank, .wide = v->add || out->e == 2,
            };
            unsigned k = 0;
            bool keep;

            g_assert_cmpint(y0 + b.h < out->h || y1 >= in->h, ==, true);
            g_assert_cmpint(x0 + b.w < out->w || x1 >= in->w, ==, true);
            x = MAX(x, 0);
            y = MAX(y, 0);
            j.w = MIN(x1, in->w) - x;
            j.h = MIN(y1, in->h) - y;
            /* the inputs stay for the other outputs, if all fit */
            keep = !depth && conv_room(&j, DIV_ROUND_UP(in->c, 16)) <=
                             (v->kernel ? bank : ENGINE_OUT) &&
                   (slice >= in->c || slice % (v->kernel ? 32 : 16) == 0);
            for (int o0 = 0; o0 < oc; o0 += group) {
                j.o0 = o0;
                j.co = MIN(oc - o0, group);
                j.to = alone ? to : to + o0 * b.w * b.h;
                for (int c0 = depth ? o0 : 0;
                     c0 < (depth ? o0 + 1 : in->c); c0 += slice, k++) {
                    j.ci = MIN(slice, in->c - c0);
                    j.last = depth || c0 + j.ci == in->c;
                    j.more = !depth && c0;
                    j.from = keep ? conv_room(&j, c0 / 16) : 0;
                    if (k == place->len) {
                        uint32_t n = pack_weights(p, v, w, in->c, o0, j.co,
                                                  c0, j.ci);

                        n = put_weights(net, p, n - v->short_load);
                        g_array_append_val(place, n);
                    }
                    j.place = g_array_index(place, uint32_t, k);
                    put_moved(net, v, k);
                    if (!keep || !o0) {
                        put_input(net, v, in, &j, x, y, c0);
                    }
                    put_engine(net, &j);
                }
                if (!alone) {
                    continue;
                }
                b.c0 = o0;
                b.c = j.co;
                for (int n = 0; v->add && n * 8 < j.co; n++) {
                    put_planes(net, net->newer ? PORT_OPERAND_N :
                                                 PORT_OPERAND,
                               v->add, &b, 0, 0, 0);
                    put_add(net, &v->scale, 0, 3, b.w * b.h, to, n);
                }
                if (v->add) {
                    put_planes(net, PORT_SUM, out, &b, 0, 0, 0);
                } else {
                    put_halves(net, PORT_RESULT, out, &b, to, half);
                }
            }
            put_moved(net, v, k);
            if (!alone) {
                put_planes(net, PORT_RESULT, out, &b, to, 0, 0);
            }
        }
    }
}

/* Max pool; @pad has left, right, top and bottom in a byte each */
static void net_pool(Net *net, const Tens *in, int kw, int kh, uint32_t pad,
                     Tens *out)
{
    int left = pad & 0xff, top = pad >> 16 & 0xff;

    out->w = in->w + left + (pad >> 8 & 0xff) - kw + 1;
    out->h = in->h + top + (pad >> 24) - kh + 1;
    out->c = in->c;
    tens_place(net, out);
    for (int y = 0; y < out->h; y++) {
        for (int x = 0; x < out->w; x++) {
            for (int c = 0; c < in->c; c++) {
                int most = 0;

                for (int iy = MAX(y - top, 0);
                     iy < MIN(y - top + kh, in->h); iy++) {
                    for (int ix = MAX(x - left, 0);
                         ix < MIN(x - left + kw, in->w); ix++) {
                        most = MAX(most, *tens_at(in, iy, ix, c));
                    }
                }
                *tens_at(out, y, x, c) = most;
            }
        }
    }
    /* the fields hold the tile's size over again, for even padding */
    g_assert(left == (int)(pad >> 8 & 0xff) && top == (int)(pad >> 24));
    put_layer(net);
    for (int c0 = 0, c; c0 < in->c; c0 += c) {
        /* the newer one has more channels in a tile */
        c = MIN(net->newer ? 48 : 16, in->c - c0);
        g_assert_cmpint(in->w * in->h * ROUND_UP(c, 16), <=, ENGINE_SIZE);
        put_planes(net, net->newer ? PORT_POOL_N : PORT_POOL, in, &(Box) {
            0, in->w, 0, in->h, c0, c,
        }, 0, 0, 0);
        PACKET(net, net->newer ? UNIT_POOL_N : UNIT_POOL,
               net->newer ? 0x20000 : 0, net->newer ? in->w : 0,
               net->newer ? 0x14000 : 0x4000,
               (in->h - 1 - top) << 16 | in->w * in->h, in->h << 16 | in->w,
               (uint32_t)kh << 24 | kw << 16 | (in->w - 1 - left),
               0x01010000 | in->h << 8 | in->w, pad);
        put_planes(net, net->newer ? PORT_POOLED_N : PORT_WRITE(1), out,
                   &(Box) { 0, out->w, 0, out->h, c0, c }, 0, 0, 0);
    }
}

/*
 * @w columns of a resize to twice the size, from @x on. The input has a column
 * more than they need, if there is one. There is a packet a plane, or a tile
 */
static void put_resize(Net *net, const Tens *in, const Tens *out, int x, int w)
{
    int from = x / 2, to = MIN(DIV_ROUND_UP(x + w, 2) + 1, in->w);
    uint32_t area = (to - from) * in->h, area_out = w * out->h;
    uint32_t place = net->newer ? 0x1000 << 16 | 0x500 : 0;
    int planes = DIV_ROUND_UP(in->c, 16);

    put_planes(net, PORT_RESIZE, in, &(Box) {
        from, to - from, 0, in->h, 0, in->c,
    }, (place & 0xffff) * 16, 0, 0);
    for (int k = 0; k < (net->newer ? 1 : planes); k++) {
        PACKET(net, net->newer ? UNIT_RESIZE_N : UNIT_RESIZE,
               x % 2 * 0x20000000, 0, out->h << 16 | w,
               in->h << 16 | (to - from),
               place + (k * area_out << 16 | k * area), 0x20000000,
               0x20000000, net->newer ? planes << 18 | 0x3279e : 0x6279e,
               net->newer && planes > 1 ? area : 0);
    }
    put_planes(net, net->newer ? PORT_RESIZED_N : PORT_RESIZED, out, &(Box) {
        x, w, 0, out->h, 0, in->c,
    }, (place >> 16) * 16, 0, 0);
}

/* Each place twice, both ways, in tiles of @cols columns, or in one */
static void net_resize(Net *net, const Tens *in, int cols, Tens *out)
{
    out->w = in->w * 2;
    out->h = in->h * 2;
    out->c = in->c;
    tens_place(net, out);
    for (int y = 0; y < out->h; y++) {
        for (int x = 0; x < out->w; x++) {
            for (int c = 0; c < in->c; c++) {
                *tens_at(out, y, x, c) = *tens_at(in, y / 2, x / 2, c);
            }
        }
    }
    cols = cols ?: out->w;
    put_layer(net);
    for (int x = 0; x < out->w; x += cols) {
        put_resize(net, in, out, x, MIN(cols, out->w - x));
    }
}

/* Up to 16 channels of @t from @c0 on, as pixels: no padding with them */
static Port tens_values(const Tens *t, int c0, int c)
{
    int pixel = (t->plane ? 16 : t->c) * t->e + t->gap;
    Port p = {
        .base = 2, .len = c * t->e, .n = 2, .cnt = { t->w, t->h },
        .gap = { pixel - c * t->e, pixel - c * t->e + t->row_gap },
        .addr = t->addr + (t->plane ? c0 / 16 * tens_plane(t) :
                           c0 * t->e),
    };

    if (!p.gap[0]) {
        /* a row in one piece */
        p.len *= t->w;
        p.n = 1;
        p.cnt[0] = t->h;
        p.gap[0] = t->row_gap;
    }
    return p;
}

/* @in to another place and layout, which is all that a copy knows of it */
static void net_copy(Net *net, const Tens *in, Tens *out)
{
    out->w = in->w;
    out->h = in->h;
    tens_place(net, out);
    memcpy(out->v, in->v, (size_t)in->w * in->h * in->c * sizeof(*in->v));
    put_layer(net);
    for (int c0 = 0; c0 < in->c; c0 += 16) {
        int c = MIN(16, in->c - c0);
        Port rd = tens_values(in, c0, c), wr = tens_values(out, c0, c);

        put_port(net, PORT_READ(0), &rd);
        put_port(net, PORT_WRITE(1), &wr);
    }
}

/*
 * All of @in to output @o in its own order, the gaps left out. With @turn
 * every 8x8 values of 2 bytes are transposed on the way, with @apart the
 * bytes do not lie side by side in the engine's memory
 */
static void net_copy_out(Net *net, const Tens *in, int o, bool turn, bool apart)
{
    /* a last plane of fewer channels has a port of its own */
    int rest = in->plane ? in->c % 16 : 0, full = in->c - rest;
    Port rd = tens_port(in, 0, full), last = tens_values(in, full, rest);
    Port wr = { .base = 5 + o, .n = 0 };
    int nc = in->plane ? 16 : in->c;
    uint32_t len = in->w * in->h * in->c * in->e;
    g_autofree uint8_t *b = g_malloc0(ROUND_UP(len, 128));
    uint8_t *p = b;

    g_assert_cmpuint(len, <=, 0x38000 / 3);
    for (int c0 = 0; c0 < in->c; c0 += nc) {
        for (int i = 0; i < in->w * in->h; i++) {
            for (int c = c0; c < MIN(c0 + nc, in->c); c++, p += in->e) {
                int v = in->v[i * in->c + c];

                if (in->e == 2) {
                    stw_le_p(p, v);
                } else {
                    *p = v;
                }
            }
        }
    }
    put_layer(net);
    apart &= !rest;
    last.turn = turn;
    if (apart) {
        rd.m = wr.m = 1;
        rd.elen = wr.elen = 48;
        rd.egap[0] = wr.egap[0] = 80;
    }
    if (full) {
        put_port(net, PORT_READ(0), &rd);
    }
    if (rest) {
        last.eng = in->w * in->h * full * in->e;
        put_port(net, PORT_READ(1), &last);
    }
    if (turn) {
        g_autofree uint8_t *was = g_memdup2(b, len);

        /* what is not a whole block would take in what lies after it */
        g_assert(!apart && len % 128 == 0);
        for (uint32_t i = 0; i < len / 2; i++) {
            int block = i & ~63, row = i / 8 % 8, column = i % 8;

            memcpy(b + i * 2, was + (block + column * 8 + row) * 2, 2);
        }
        put_turn(net, len);
    }
    /* in two runs, as an output need not be written at once */
    wr.len = len / 2;
    if (wr.len) {
        wr.n = 1;
        wr.cnt[0] = 2;
        put_port(net, PORT_WRITE(1), &wr);
    }
    if (len % 2) {
        wr = (Port) { .base = 5 + o, .addr = len - 1, .len = 1,
                      .eng = apart ? (len - 1) / 48 * 128 + (len - 1) % 48 :
                             len - 1 };
        put_port(net, PORT_WRITE(1), &wr);
    }
    g_byte_array_set_size(net->out[o], 0);
    g_byte_array_append(net->out[o], b, len);
}

/* Up to @most channels, mostly in the groups of 4 that a 3x3 kernel takes */
static int channels_random(Net *net, int most)
{
    int c = 1 + net_random(net, most);

    return net_random(net, 4) ? ROUND_UP(c, 4) : c;
}

/* A tensor's layout by chance, such that no other reading of it holds */
static Tens tens_random(Net *net, int c, int e)
{
    Tens t = { .c = c, .e = e, .plane = net_random(net, 2) };

    t.row_gap = 4 + net_random(net, 3) * 14;
    if (!t.plane) {
        t.gap = c % 16 && e == 1 && net_random(net, 2) ? 0 :
                2 + net_random(net, 4);
    }
    return t;
}

/* A network of chance on a @w x @h picture whose luma is @luma */
static Net *net_random_new(uint32_t seed, const uint8_t *luma, int w, int h,
                           int pitch)
{
    Net *net = net_new(seed);
    Tens t[8] = { { .w = w, .h = h, .c = 3 } };
    Conv first = {
        .kernel = KERNEL_3X3, .stride = 1 + net_random(net, 2),
        .hi = 255, .picture = luma, .pitch = pitch,
    };
    unsigned n = 2, layers = 2 + net_random(net, 4);

    net->newer = net_random(net, 2);
    if (net->newer) {
        put_layer(net);
    }
    /* a tile of the picture ends at a pair of columns and of rows */
    if (first.stride == 2) {
        first.pad = 5 << net_random(net, 2);
    } else {
        first.pad = net_random(net, 2) * net_random(net, 16);
    }
    if (first.pad == (first.stride == 2 ? 5 : 0)) {
        first.rows = net_random(net, 4) * 2;
        first.cols = net_random(net, 4) * 2;
    }
    t[1] = tens_random(net, channels_random(net, 64), 1);
    net_conv(net, &first, &t[0], &t[1]);
    for (; n < 2 + layers; n++) {
        const Tens *in = &t[n - 1];
        unsigned what = net_random(net, 8);

        /* the pool and the resize count channels by their bytes */
        if (what == 0 && !(in->plane && in->c % 16)) {
            /* the output is of the input's size */
            int kw = 1 + net_random(net, 3) * 2;
            int kh = 1 + net_random(net, 3) * 2;

            t[n] = tens_random(net, in->c, 1);
            t[n].plane &= in->c % 16 == 0;
            t[n].gap = t[n].plane ? 0 : 3;
            net_pool(net, in, kw, kh, kw / 2 * 0x101 |
                     (uint32_t)kh / 2 * 0x1010000, &t[n]);
        } else if (what == 1 && !(in->plane && in->c % 16) && in->w < 20) {
            t[n] = tens_random(net, in->c, 1);
            t[n].plane &= in->c % 16 == 0;
            t[n].gap = t[n].plane ? 0 : 3;
            net_resize(net, in, net_random(net, 2) * (5 + net_random(net, 9)),
                       &t[n]);
        } else if (what == 2) {
            t[n] = tens_random(net, in->c, 1);
            net_copy(net, in, &t[n]);
        } else {
            Conv v = {
                .kernel = net_random(net, 4),
                .stride = 1, .pad = net_random(net, 16),
                .slice = net_random(net, 2) ? 16 * (1 + net_random(net, 8)) :
                         0,
                .hi = 255,
            };

            if (v.kernel == KERNEL_3X3 && in->c % 4) {
                v.kernel = net_random(net, 2);
            }
            if (!(v.kernel & 2)) {
                v.pad = 0;
            }
            if (in->w < 5 || in->h < 5) {
                v.pad = v.kernel & 2 ? 15 : 0;
            } else if (net_random(net, 2) &&
                       (v.kernel & 2 || (in->w % 2 && in->h % 2))) {
                /* the kernel's last place ends where the input does */
                v.stride = 2;
                if (v.kernel & 2) {
                    v.pad = conv_pad(&v, in->w, in->h);
                }
            }
            /*
             * Tiles of rows and of columns; one of a single row can have two
             * readings. A 1x1 kernel's do not have all rows with a stride
             */
            if (v.kernel & 2 || v.stride == 1) {
                if (net_random(net, 2)) {
                    v.rows = conv_size(&v, in->h, (v.pad >> 2 & 1) +
                                       (v.pad >> 3)) / 2;
                    v.rows = v.rows > 1 ? v.rows : 0;
                }
                if (!net_random(net, 3)) {
                    v.cols = conv_size(&v, in->w, (v.pad & 1) +
                                       (v.pad >> 1 & 1)) / 2;
                    v.cols = v.cols > 1 ? v.cols : 0;
                }
            }
            /* rows that go on into the next plane are read twice */
            v.spare = v.kernel & 2 && net_random(net, 2);
            v.ports = in->plane ? net_random(net, 4) : 0;
            t[n] = tens_random(net, v.kernel == KERNEL_DEPTH ? in->c :
                               channels_random(net, 130), 1);
            if (v.kernel == KERNEL_3X3) {
                t[n].c = ROUND_UP(t[n].c, 4);
            }
            net_conv(net, &v, in, &t[n]);
            if (n + 1 < 2 + layers && net_random(net, 2)) {
                /* the same again, with the first one's outputs added */
                Conv u = v;

                u.add = &t[n];
                u.scale = (Add) ADD_SUM(6000 + net_random(net, 20000),
                                        6000 + net_random(net, 20000));
                if (net->newer) {
                    u.hi = 32767;
                    u.scale = (Add) ADD_THREE(u.scale.m1, u.scale.m2,
                                              14 + net_random(net, 2));
                }
                t[n + 1] = tens_random(net, t[n].c, 1);
                net_conv(net, &u, in, &t[n + 1]);
                n++;
            }
        }
    }
    /* one of 2 bytes a value, turned over if it goes out in whole blocks */
    if (n < ARRAY_SIZE(t)) {
        Conv v = {
            .kernel = net_random(net, 2), .stride = 1, .lo = -32767,
            .hi = 32767,
        };

        t[n] = tens_random(net, 1 + net_random(net, 40), 2);
        net_conv(net, &v, &t[n - 1], &t[n]);
        n++;
    }
    for (int o = 0; o < 3; o++) {
        const Tens *in = &t[MAX((int)n - 1 - o, 1)];
        uint32_t len = in->w * in->h * in->c * in->e;
        bool turn = in->e == 2 && len % 128 == 0;

        if (len > 0x38000 / 3) {
            in = &t[1];
            turn = false;
        }
        net_copy_out(net, in, o, turn, !turn && net_random(net, 2));
    }
    for (unsigned i = 0; i < n; i++) {
        tens_free(&t[i]);
    }
    return net;
}

#endif /* SIGMASTAR_I6C_IPU_ASM_H */
