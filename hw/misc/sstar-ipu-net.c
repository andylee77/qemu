/*
 * SigmaStar Infinity6C IPU: the network in a command stream
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

/*
 * The engine runs a stream of packets that write the registers of its
 * units: the memory ports, the convolution engine and the pool, resize and
 * transpose unit. This file reads such a stream back into layers, which
 * sstar-ipu-run.c computes, for the streams of the vendor's compilers
 * S1.0.1 and S1.0.9. They differ in values of the same fields, so nothing
 * here asks which of them it was:
 *
 *   stream   chunks, raw or packed with a 4-bit code -> command words
 *   words    packets -> register writes; a marker opens a layer
 *   layer    its port, engine and unit packets in order, each with the
 *            registers as they stand -> one operator, its tensors
 *   tensor   no register names its shape or layout: both are found from
 *            the addresses its tiles are moved to or from
 *
 * The weights, the tables and the feature tensors are behind the engine's
 * own page table, 8 KiB pages: ports 3 and 4 reach section 0 of the model
 * through it, the feature ports the variable buffer. The table is a list of
 * records: the first has all pages, each later one gives some of them new
 * entries. A record is taken where the stream has the command for it, whatever
 * else goes on there.
 *
 * A layer is computed whole, from the hull of its tiles, and not tile by
 * tile. That is the same only if the tiles agree with the hull, so that is
 * checked: each output tile has the input, the padding, the operand and the
 * place in the engine's memory that belong to it, and none needs bytes that
 * its layer wrote over before they were read. Known networks do write over
 * their input, but only where no later tile needs it. The ports of a tile
 * must move its values in order, by channels and then rows. What a read brings
 * beyond that, such as rows that no job uses, is let be.
 *
 * A stream can hold anything, so every value is checked before its use,
 * and a stream that is not understood is refused as a whole: a layer
 * guessed wrong gives a picture full of objects that are not there. A field
 * that has one value in all known streams must have it, and one that is known
 * to follow from others must do so, except for the few listed below, which
 * may not be all. What the reading costs is counted too, and at an end after
 * about a second.
 *
 * These vary in the known streams, and are read past, as their meaning is
 * not known (H is the first word of a packet, R0 its unit's register 0):
 *
 *   chunks       of one with a code: word 1 bits 27-8, words 2 to 17 bits
 *                27-16 and 13-8, words 18 to 23; of a packed one: the bits
 *                after its last code
 *   markers      H bits 17-13 and 7-4; the layer's number
 *   words        one-word packets 0x70, 0x71 and 0x73; the setup banks'
 *                numbers and contents, but for the colour conversion and how
 *                many blocks a convolution's lists have. Those have to be
 *                enough, and to share out among the banks; more are let be,
 *                but for an ADD of more than 8 channels
 *   commands     bits 17-8 of a record's
 *   ports        what the registers hold past a descriptor's last field, the
 *                length of the engine's side of one without loops there too;
 *                R0 bit 11 of a table that is whole 16 bytes
 *   resize       H bit 18 of the first kind, which bit 8 of its writes repeats
 *   transpose    R1 and R3 to R7, which no packet of one writes
 *   engine       R7, the clamp, in a job that does not end its sum; no packet
 *                of such a job writes it
 *
 * These hold in all known streams, and are not checked:
 *
 *   weights      every byte that a load brings is in a slice
 *   resize       the tiles in the first half of the engine's memory have the
 *                unit's code 0x08ac, the others 0x1cac or 0x18ac
 *   copy         a write names the place that the reads of its bytes went to;
 *                it is held against the latest reads only. No port names a
 *                byte of the engine's memory twice, and every byte read is
 *                written. A byte that no read brought is refused where it
 *                goes to the buffer or an output, not where it goes to the
 *                scratch memory; nor is a byte there that is written twice
 *
 * A convolution that lost some of its tiles reads as one with a smaller
 * output. So a layer may only read bytes that a layer before it wrote, and
 * of each such layer all of them. Two cases pass all the same: the missing
 * rows hold another tensor, whole, which looks like a concatenation; or all
 * that follows reads the smaller tensor too, which is then a smaller network.
 * And a network is refused that takes a part of a tensor on purpose, or
 * copies the padding of a tensor on.
 */

#include "qemu/osdep.h"
#include "qemu/atomic.h"
#include "qemu/bitmap.h"
#include "qemu/bitops.h"
#include "qemu/bswap.h"
#include "qemu/host-utils.h"
#include "sstar-ipu-int.h"

#define NUM_REGS            27          /* of a register file */
#define PORT_REGS           11          /* those a port's descriptor is in */
#define WEIGHT_REGS         5           /* and one of the ports 3 and 4 */
#define ADD_REGS            5           /* of a unit for an ADD */
#define ENGINE_REGS         8
#define POOL_REGS           8           /* of a pool's or a transpose's */
#define NUM_PORTS           5

/* The limits of a stream, each above what a known network needs */
#define MAX_WORDS           (1024 * 1024)
#define MAX_STEPS           (1u << 29)  /* of the reading, under 1 ns each */
#define MAX_LAYERS          512
#define MAX_EVENTS          65536       /* of a layer */
#define MAX_PORTS           64          /* that move one tile */
#define MAX_TILES           4096        /* of a tensor in a layer */
#define MAX_BYTES           (16 * 1024 * 1024)  /* a memory, a tensor */
#define MAX_MOVED           (512 * 1024 * 1024) /* by all descriptors */
#define MAX_DESC_RUNS       65536       /* of a descriptor, a side */
#define MAX_RUNS            (4 * 1024 * 1024)   /* of all, both sides */
#define MAX_LAYER_COPY      (16 * 1024 * 1024)  /* bytes copies move */
#define MAX_COPY            (256 * 1024 * 1024)
#define MAX_COPY_STEPS      65536       /* of all layers */
#define MAX_RANGES          65536
#define MAX_RECORDS         256         /* a command's number has 8 bits */
#define MAX_LAYER_JOBS      4096
#define MAX_JOBS            65536
#define MAX_LAYER_LOADS     1024        /* and slices */
#define MAX_LOADS           16384
#define MAX_H               1024
#define MAX_LAYER_WORK      (1ULL << 31)    /* multiplications and more */
#define MAX_WORK            (1ULL << 34)
/* What else a run does, in multiplications that take as long */
#define VALUE_COST          128         /* a value, in or out */
#define DEPTH_PLACE_COST    512         /* a depthwise output's place */
#define POOL_COST           6           /* a comparison */
#define POOL_PLACE_COST     24          /* a place of a kernel */
#define MAX_POOL            15

/* The engine's memory: a pixel's up to 16 channels of a plane have a slot */
#define SLOT                16
#define SLOTS               (ENGINE_MEM / SLOT)
#define ADD_BANK            0x4000      /* a sum's next 8 channels */
#define TABLE_PLACE         0x1000      /* of the shifts */

#define WIDTH_MIXED         0xff        /* values of 1 byte and of 2 */

#define SCRATCH_ADDR        0xf0040000u

/* A word that opens @n words more: a packet, or a command */
#define OPEN_PACKET         0xf0000001u
#define OPEN_COMMAND        0xf0000003u

/* The command that takes a record of the page table, bits 30-23 its number */
#define RECORD_MASK         0x807c00ff
#define RECORD_COMMAND      0x80380024

/* The first word of a packet */
#define H_MARKER_MASK       0xfffc1f0f
#define H_MARKER            0x78000201
#define H_ENGINE            0x20000000
#define H_RESIZE            0x0c        /* bits 4-0 alone: its registers */
#define RESIZE_STEP         0x20000000  /* half a pixel of the input */

/* The other units' operations, H bits 15-0 */
#define H_POOL_A            0x015b
#define H_POOL_B            0x0d5b
#define H_RESIZE_A          0x08ac
#define H_RESIZE_B          0x1cac
#define H_RESIZE_C          0x18ac
#define H_TURN_A            0x00d3
#define H_TURN_B            0x01d3
#define H_OPERAND_A         0x01a8      /* the three steps of an ADD */
#define H_OPERAND_B         0x03b0
#define H_SUM               0xe320
#define H_RESULT            0x00a8

/* The colour conversion's six words in setup bank 0 */
#define COLOUR_ADDR         0xc008
#define COLOUR_WORDS        6

/* The lists of the engine's blocks that a convolution has, in setup banks */
#define IN_LIST_BANK        45
#define IN_LIST_ADDR        0x0d80
#define OUT_LIST_BANK       47
#define OUT_LIST_ADDR       0x0f80
#define BLOCK               0x2000

/* Where in the engine a read goes, H bits 21-16; a copy's go to 4 places */
#define TO_COPY(n)          ((n) * 4 + 1)
#define TO_OPERAND_A        0x05
#define TO_OPERAND_B        0x0d
#define TO_POOL             0x05
#define TO_WEIGHTS          0x21        /* and a resize's input */
#define TO_RESIZE           0x31        /* that of one of them */
#define TO_INPUT            0x35        /* and a table's first part */

static const char port_why[] =
    "a port's packet that is not as the known ones";
static const char blocks_why[] =
    "a convolution's lists of the engine's blocks";

enum { EV_READ, EV_WRITE, EV_ENGINE, EV_UNIT, EV_RECORD };

typedef struct Event {
    uint8_t kind;
    uint8_t port;
    uint32_t h, u;
    uint32_t r[NUM_REGS];
    Desc d;                     /* a port's */
} Event;

/*
 * The bytes one group of ports moves for one tile, as ascending runs that
 * do not touch: start in bits 63:32, end in 31:0
 */
typedef struct Runs {
    uint64_t *r;
    uint32_t n;
    uint64_t bytes;
} Runs;

/* Such runs as they are found, in no order */
typedef struct RunList {
    uint64_t *run;
    uint32_t len, max;
} RunList;

typedef struct Tile {
    uint32_t w, h, c, c0;
    uint32_t x, y;              /* in the tensor, once that is known */
    const Desc *d[MAX_PORTS];
    unsigned nd;
    unsigned parts;             /* 1, or one a plane */
    Runs *part;
    uint32_t rows;
} Tile;

/* The page table's records: each a number of changes */
typedef struct Change {
    uint16_t page, entry;
} Change;

typedef struct Record {
    uint32_t first, n;          /* in the changes */
} Record;

#define NO_ENTRY            0xffff

/* A page in the course of the network */
typedef struct Page {
    uint32_t tensor;            /* the last layer with a tensor on it, + 1 */
    uint16_t entry;             /* that this tensor has */
    uint16_t load_entry;        /* that this layer's weights have */
    uint32_t load;              /* the last layer with weights on it, + 1 */
} Page;

/* A tensor's bytes */
typedef struct Extent {
    int64_t lo, hi;
} Extent;

/* Bytes of the variable buffer, [lo, hi), and the layer that wrote them last */
typedef struct Owned {
    uint32_t lo, hi, owner;
} Owned;

/*
 * 16 bytes of the engine's memory: the address that the first of them came
 * from, how many came one after the other from there on, whether the layer
 * had written over one of them before, and the tile that they were read for
 */
typedef struct Slot {
    uint32_t at;
    uint8_t len;
    bool over;
    uint16_t turn;
} Slot;

/* Reading a stream */
typedef struct Reader {
    SStarIpuNet *net;
    const bool *cancel;
    bool dropped;               /* @cancel was seen set */
    uint32_t *word;
    uint32_t num_words;
    uint32_t rd[NUM_PORTS][NUM_REGS], wr[NUM_PORTS][NUM_REGS];
    uint32_t engine[NUM_REGS];  /* the resize unit's too */
    uint32_t unit[NUM_REGS];
    uint32_t bank;
    uint8_t colour[COLOUR_WORDS * 4];
    /* the engine's memory that the layer has, its input's and its results' */
    uint32_t in_mem, out_mem;
    bool busy;                  /* it has moved or computed something */
    GArray *event;              /* Event, the layer's */
    GArray *layer;              /* Layer */
    unsigned index;             /* the layer's */
    unsigned all_layers;
    /* used up so far */
    uint64_t steps, runs, moved, copy, weights, work;
    uint32_t copy_steps, jobs, loads, slices;
    /* the page table in the course of the network */
    GArray *change;             /* Change */
    GArray *record;             /* Record */
    uint32_t commands;          /* those met for the records */
    uint32_t next_record;
    uint16_t *now;              /* the entries */
    bool changed;               /* since they were last kept for a layer */
    GArray *kept;               /* Change, back to a tensor's entries */
    Page *page;
    /* what each layer so far wrote to the variable buffer */
    int64_t (*wrote)[2];
    uint8_t width[MAX_LAYERS];  /* and of how many bytes a value */
    uint32_t written[MAX_LAYERS];   /* and how many bytes */
    GArray *owned;              /* Owned, ascending, none on another */
    RunList used, put;          /* that this layer reads, and writes */
    /* where in the variable buffer a copy's bytes come from, + 1 */
    uint32_t *from;
    /* what the layer has moved to the engine: its input, and an operand */
    Slot *slot;
    uint16_t turn;              /* counts the engine's and units' packets */
    unsigned long *over;        /* bytes the layer has written so far */
    bool over_page[MAX_BYTES / PAGE_SIZE];      /* and the pages with such */
} Reader;

/*
 * Note the check that failed; the first one stands. Always false, for the
 * caller to return
 */
static bool fail(Reader *r, const char *why)
{
    if (!r->net->err) {
        r->net->err = why;
        r->net->err_layer = r->index;
    }
    return false;
}

/*
 * The reading takes @n steps more. False if that is too many, or if nobody
 * waits for the network any more
 */
static bool steps(Reader *r, uint64_t n)
{
    r->steps += n;
    if (qatomic_read(r->cancel)) {
        r->dropped = true;
        return fail(r, "dropped");
    }
    return r->steps <= MAX_STEPS ? true : fail(r, "too long to read");
}

/* The stream's chunks */

typedef struct Code {
    uint8_t len, value;
} Code;

/* A raw chunk that holds the code of the packed ones after it */
static bool code_table(const uint8_t *p, uint32_t units)
{
    if (units != 6 || extract32(ldl_le_p(p + 4), 28, 4) != 1 ||
        extract32(ldl_le_p(p + 4), 0, 8) != 4 ||
        ldl_le_p(p + 8) != 0x10004000) {
        return false;
    }
    for (int i = 3; i <= 17; i++) {
        if (extract32(ldl_le_p(p + i * 4), 14, 2) != 3) {
            return false;
        }
    }
    return true;
}

/* What each 8 bits to come begin with: the shortest code that fits */
static bool read_code(Reader *r, const uint8_t *p, Code code[256])
{
    memset(code, 0, 256 * sizeof(*code));
    for (int v = 0; v < 16; v++) {
        uint32_t w = ldl_le_p(p + 8 + v * 4);
        unsigned len = w >> 28, bits = w & 0xff;

        if (len < 1 || len > 8) {
            return fail(r, "a code's length");
        }
        for (unsigned i = 0; i < 256; i++) {
            if (extract32(i, 0, len) == bits &&
                (!code[i].len || len < code[i].len)) {
                code[i] = (Code) { len, v };
            }
        }
    }
    return true;
}

static bool unpack_chunk(Reader *r, const uint8_t *p, uint32_t units,
                         const Code code[256])
{
    uint32_t n = ldl_le_p(p + 4);
    uint64_t bits = (uint64_t)(units * 4 - 2) * 32;
    uint64_t pos = 0;
    uint32_t word = 0;

    if (n % 8 || n > bits) {
        return fail(r, "a packed chunk's length");
    }
    if (n / 8 > MAX_WORDS - r->num_words) {
        return fail(r, "too many command words");
    }
    p += 8;
    for (uint32_t i = 0; i < n; i++) {
        uint32_t at = pos / 8;
        const Code *c;
        unsigned v;

        if (pos >= bits) {
            return fail(r, "bits that are no code");
        }
        v = p[at];
        if (at + 1 < bits / 8) {
            v |= p[at + 1] << 8;
        }
        c = &code[(v >> (pos % 8)) & 0xff];
        if (!c->len || c->len > bits - pos) {
            return fail(r, "bits that are no code");
        }
        pos += c->len;
        word |= (uint32_t)c->value << (i % 8 * 4);
        if (i % 8 == 7) {
            r->word[r->num_words++] = word;
            word = 0;
        }
    }
    return true;
}

static bool unpack(Reader *r)
{
    const uint8_t *p = r->net->stream;
    uint32_t left = r->net->stream_len / 16;
    Code code[256];
    bool have_code = false;

    r->word = g_new(uint32_t, MAX_WORDS);
    while (left) {
        uint32_t w = ldl_le_p(p), units = w & 0xffffff;

        if (!units || units > left || (w >> 24 && w >> 24 != 0x80)) {
            return fail(r, "a chunk that is not known");
        }
        if (!steps(r, units * 32)) {
            return false;
        }
        if (w >> 24) {
            if (!have_code) {
                return fail(r, "a packed chunk without a code");
            }
            if (!unpack_chunk(r, p, units, code)) {
                return false;
            }
        } else if (code_table(p, units)) {
            if (!read_code(r, p, code)) {
                return false;
            }
            have_code = true;
        } else {
            if (units * 4 - 1 > MAX_WORDS - r->num_words) {
                return fail(r, "too many command words");
            }
            for (uint32_t i = 1; i < units * 4; i++) {
                r->word[r->num_words++] = ldl_le_p(p + i * 4);
            }
        }
        p += units * 16;
        left -= units;
    }
    return true;
}

/* A port's descriptor */

/* The next @n bits of registers 3 to 10; false past their end */
static bool take(const uint32_t *r, unsigned *pos, unsigned n, uint32_t *v)
{
    unsigned i = 3 + *pos / 32, sh = *pos % 32;
    uint64_t two;

    if (*pos + n > 256) {
        return false;
    }
    two = r[i] | (uint64_t)(i < 10 ? r[i + 1] : 0) << 32;
    *v = extract64(two, sh, n);
    *pos += n;
    return true;
}

static bool take_signed(const uint32_t *r, unsigned *pos, unsigned n,
                        int64_t *v)
{
    uint32_t u;

    if (!take(r, pos, n, &u)) {
        return false;
    }
    *v = sextract32(u, 0, n);
    return true;
}

/*
 * The steps of the loops from the gaps, each from the end of what came
 * before to the next start, and the bytes reached, [@lo, @hi). The counts
 * multiply to at most MAX_MOVE, so nothing here comes near 64 bits
 */
static void side_steps(Side *s, const int64_t *gap, int64_t *lo, int64_t *hi)
{
    int64_t last = 0;

    *lo = s->addr;
    *hi = s->addr + s->len;
    for (unsigned i = 0; i < s->n; i++) {
        int64_t reach;

        s->step[i] = last + s->len + gap[i];
        reach = s->step[i] * (s->cnt[i] - 1);
        last += reach;
        if (reach < 0) {
            *lo += reach;
        } else {
            *hi += reach;
        }
    }
}

/*
 * The engine's side of a descriptor that moves @bytes, from bit @pos of the
 * registers on. The outermost count is what the bytes need
 */
static bool read_engine_side(Reader *r, const uint32_t *reg, unsigned pos,
                             uint32_t bytes, Desc *d)
{
    unsigned m = extract32(reg[0], 8, 2);
    int64_t gap[3], lo, hi;
    uint32_t len, runs;

    if (!take(reg, &pos, 20, &len)) {
        return fail(r, "a descriptor too long");
    }
    d->eng = (Side) {
        .addr = reg[2], .len = m && len ? MIN(len, bytes) : bytes,
    };
    runs = DIV_ROUND_UP(bytes, d->eng.len);
    r->runs += runs;
    if (runs > MAX_DESC_RUNS || r->runs > MAX_RUNS) {
        return fail(r, "too many runs");
    }
    if (!m || !len) {
        return true;
    }
    d->eng.n = m;
    for (unsigned i = 0; i < m; i++) {
        uint32_t cnt = runs;

        if (i < m - 1) {
            if (!take(reg, &pos, 14, &cnt)) {
                return fail(r, "a descriptor too long");
            }
            if (!cnt) {
                return fail(r, "a count of 0");
            }
        }
        /* a loop the bytes do not fill is as long as they are */
        d->eng.cnt[i] = MIN(cnt, runs);
        runs = DIV_ROUND_UP(runs, d->eng.cnt[i]);
    }
    for (unsigned i = 0; i < m; i++) {
        if (!take_signed(reg, &pos, 21, &gap[i])) {
            return fail(r, "a descriptor too long");
        }
    }
    side_steps(&d->eng, gap, &lo, &hi);
    return true;
}

/* NV12: the chroma's distance, and the luma's rows in one loop or in two */
static bool read_picture(Reader *r, const uint32_t *reg, Desc *d)
{
    unsigned pos = 0, n = extract32(reg[0], 5, 2);
    uint32_t run, zero = 0, again = 1;
    int64_t gap = 0, gap2 = 0;

    if (n != 1 && n != 2) {
        return fail(r, "a picture's loops");
    }
    take(reg, &pos, 20, &d->chroma);
    take(reg, &pos, 6, &zero);
    take(reg, &pos, 20, &run);
    take(reg, &pos, 14, &d->rows);
    if (n == 2) {
        take(reg, &pos, 14, &again);
    }
    take_signed(reg, &pos, 29, &gap);
    if (n == 2) {
        take_signed(reg, &pos, 29, &gap2);
    }
    if (zero || again != 1 || gap2) {
        return fail(r, "a picture's loops");
    }
    d->pitch = run + gap;
    if (d->space != SP_PICTURE) {
        return fail(r, "a picture that is not the input");
    }
    if (!run || !d->rows || d->pitch < run || d->pitch > MAX_BYTES) {
        return fail(r, "the picture's pitch");
    }
    /* one that starts at an odd column or row leaves out the one before it */
    d->skip_x = extract32(reg[0], 20, 1);
    d->skip_y = extract32(reg[0], 22, 1);
    if (d->rows > MAX_H || run > MAX_W || run <= d->skip_x ||
        d->rows <= d->skip_y) {
        return fail(r, "a picture's tile");
    }
    d->picture = true;
    d->mem = (Side) { .addr = d->mem.addr, .len = run };
    d->bytes = run;
    d->lo = d->mem.addr;
    d->hi = d->lo + run;
    /* each pixel comes as 4 bytes */
    return read_engine_side(r, reg, pos, (run - d->skip_x) *
                            (d->rows - d->skip_y) * 4, d);
}

static bool read_desc(Reader *r, uint32_t h, const uint32_t *reg, bool write,
                      unsigned port, Desc *d)
{
    unsigned base = extract32(reg[0], 23, 3);
    unsigned n = extract32(reg[0], 5, 2);
    int64_t gap[3], end;
    uint64_t bytes, mem_runs;
    unsigned pos = 0;

    memset(d, 0, sizeof(*d));
    d->table = extract32(reg[0], 3, 1);
    d->scratch = write && extract32(h, 8, 4) == 4;
    if (reg[1] >> 16 == SCRATCH_ADDR >> 16) {
        if (!write) {
            return fail(r, "a read at the scratch memory's address");
        }
        if (base) {
            return fail(r, "a port's base");
        }
        d->space = SP_SCRATCH;
        d->mem.addr = reg[1] - SCRATCH_ADDR;
        end = SCRATCH_MEM;
    } else if (base >= 4) {
        d->space = base == 4 ? SP_PICTURE : SP_OUTPUT;
        d->output = base == 4 ? 0 : base - 5;
        d->mem.addr = extract32(reg[1], 0, 28);
        end = MAX_BYTES;
    } else {
        d->space = port >= 3 ? SP_SECTION0 : SP_VAR;
        if (base != (port >= 3 ? 0 : 2)) {
            return fail(r, "a port's base");
        }
        d->mem.addr = reg[1];
        end = (int64_t)r->net->num_pages * PAGE_SIZE;
    }
    if (port >= 3 && (write || d->space != SP_SECTION0)) {
        return fail(r, "a weight port's direction or base");
    }
    if (d->space == SP_PICTURE && write) {
        return fail(r, "a write to the input");
    }
    if (d->space == SP_OUTPUT && !write) {
        return fail(r, "a read of an output");
    }
    if (extract32(reg[0], 16, 3)) {
        return read_picture(r, reg, d);
    }

    take(reg, &pos, 20, &d->mem.len);
    d->mem.n = n;
    bytes = d->mem.len;
    for (unsigned i = 0; i < n; i++) {
        take(reg, &pos, 14, &d->mem.cnt[i]);
        bytes *= d->mem.cnt[i];
        if (bytes > MAX_MOVE) {
            break;
        }
    }
    if (!bytes || bytes > MAX_MOVE) {
        return fail(r, "the bytes a port moves");
    }
    d->bytes = bytes;
    mem_runs = bytes / d->mem.len;
    for (unsigned i = 0; i < n; i++) {
        take_signed(reg, &pos, 29, &gap[i]);
    }
    side_steps(&d->mem, gap, &d->lo, &d->hi);
    if (d->lo < 0 || d->hi > end) {
        return fail(r, "a port's address");
    }

    if (mem_runs > MAX_DESC_RUNS) {
        return fail(r, "too many runs");
    }
    r->runs += mem_runs;
    r->moved += bytes;
    if (r->moved > MAX_MOVED) {
        return fail(r, "too many bytes moved");
    }
    return read_engine_side(r, reg, pos, bytes, d);
}

/* The bytes of the engine's side that @d reaches, for a copy */
static void eng_reach(const Desc *d, int64_t *lo, int64_t *hi)
{
    *lo = d->eng.addr;
    *hi = d->eng.addr + d->eng.len;
    for (unsigned i = 0; i < d->eng.n; i++) {
        int64_t reach = d->eng.step[i] * (d->eng.cnt[i] - 1);

        *lo += MIN(reach, 0);
        *hi += MAX(reach, 0);
    }
}

/* A side's bytes in their order: where the next ones are, and how many */
typedef struct Walk {
    const Side *s;
    int64_t at;
    uint32_t left;
    uint32_t i[3];
} Walk;

static Walk walk_start(const Side *s)
{
    return (Walk) { .s = s, .at = s->addr, .left = s->len };
}

static void walk_on(Walk *w, uint32_t n)
{
    const Side *s = w->s;

    w->at += n;
    w->left -= n;
    if (w->left) {
        return;
    }
    w->at -= s->len;
    w->left = s->len;
    for (unsigned j = 0; j < s->n; j++) {
        if (++w->i[j] < s->cnt[j]) {
            w->at += s->step[j];
            return;
        }
        w->at -= s->step[j] * (s->cnt[j] - 1);
        w->i[j] = 0;
    }
}

/* The bytes of a tile */

#define RUN_STEPS           32          /* to list, sort and look at a run */
#define ROW_STEPS           8           /* of a tile, beside its pixels */

/* Merge the ascending @a and @b, which ends at @end, into @to */
static void merge_runs(uint64_t *to, const uint64_t *a, const uint64_t *b,
                       const uint64_t *end)
{
    const uint64_t *mid = b;

    while (a < mid && b < end) {
        *to++ = *a <= *b ? *a++ : *b++;
    }
    memcpy(to, a, (mid - a) * sizeof(*to));
    memcpy(to + (mid - a), b, (end - b) * sizeof(*to));
}

/*
 * Sort the @n runs at @r. They come as stretches that ascend, one after
 * the other, and most times few: a port's, a tensor's
 */
static void sort_runs(uint64_t *r, uint32_t n)
{
    g_autoptr(GArray) at = g_array_new(false, false, sizeof(uint32_t));
    g_autofree uint64_t *other = NULL;
    uint64_t *from = r, *to;
    uint32_t *start, num;

    for (uint32_t i = 0; i < n; i++) {
        if (!i || r[i - 1] > r[i]) {
            g_array_append_val(at, i);
        }
    }
    num = at->len;
    if (num < 2) {
        return;
    }
    g_array_append_val(at, n);
    start = (uint32_t *)at->data;
    other = g_new(uint64_t, n);
    for (to = other; num > 1; num = DIV_ROUND_UP(num, 2)) {
        uint64_t *was = from;

        for (uint32_t i = 0; i < num; i += 2) {
            uint32_t mid = start[i + 1], end = start[MIN(i + 2, num)];

            merge_runs(to + start[i], from + start[i], from + mid,
                       from + end);
            start[i / 2] = start[i];
        }
        start[DIV_ROUND_UP(num, 2)] = n;
        from = to;
        to = was;
    }
    if (from != r) {
        memcpy(r, from, n * sizeof(*r));
    }
}

/* Sort the @n runs at @r and join those that touch; returns how many */
static uint32_t join_runs(uint64_t *r, uint32_t n)
{
    uint32_t out = 0;

    sort_runs(r, n);
    for (uint32_t i = 1; i < n; i++) {
        if (r[i] >> 32 <= (uint32_t)r[out]) {
            if ((uint32_t)r[i] > (uint32_t)r[out]) {
                r[out] = deposit64(r[out], 0, 32, (uint32_t)r[i]);
            }
        } else {
            r[++out] = r[i];
        }
    }
    return n ? out + 1 : 0;
}

static uint32_t num_runs(const Desc *d)
{
    return d->bytes / d->mem.len;
}

/*
 * The runs of @len bytes of @d from its byte @k on, in its own order; how
 * many
 */
static uint32_t put_runs(uint64_t *r, const Desc *d, uint32_t k,
                         uint32_t len)
{
    uint32_t n = 0;

    if (!k) {
        Walk walk = walk_start(&d->mem);

        for (; len; len -= MIN(len, d->mem.len)) {
            r[n++] = (uint64_t)walk.at << 32 |
                     (uint32_t)(walk.at + MIN(len, d->mem.len));
            walk_on(&walk, d->mem.len);
        }
        return n;
    }
    for (uint32_t end = k + len, left; k < end; k += left) {
        int64_t a = side_at(&d->mem, k, &left);

        left = MIN(left, end - k);
        r[n++] = (uint64_t)a << 32 | (uint32_t)(a + left);
    }
    return n;
}

static void runs_free(Tile *t)
{
    for (unsigned i = 0; i < t->parts; i++) {
        g_free(t->part[i].r);
    }
    g_free(t->part);
    t->part = NULL;
    t->parts = 0;
}

/*
 * Whether tile @t can be taken in @parts parts: of as many ports each, or
 * if the ports do not divide by them, of as many bytes of each port
 */
static bool tile_divides(const Tile *t, unsigned parts)
{
    if (t->nd % parts) {
        for (unsigned i = 0; i < t->nd; i++) {
            if (t->d[i]->bytes % parts) {
                return false;
            }
        }
    }
    return true;
}

/* The runs of tile @t in @parts parts, by which it divides */
static bool tile_runs(Reader *r, Tile *t, unsigned parts)
{
    bool whole = t->nd % parts == 0;
    unsigned nd = whole ? t->nd / parts : t->nd;

    runs_free(t);
    t->part = g_new0(Runs, parts);
    t->parts = parts;
    for (unsigned p = 0; p < parts; p++) {
        const Desc **d = whole ? &t->d[p * nd] : t->d;
        Runs *o = &t->part[p];
        uint32_t runs = 0;

        for (unsigned i = 0; i < nd; i++) {
            runs += whole ? num_runs(d[i]) :
                    d[i]->bytes / parts / d[i]->mem.len + 2;
        }
        if (!steps(r, (uint64_t)runs * RUN_STEPS)) {
            return false;
        }
        o->r = g_new(uint64_t, runs);
        for (unsigned i = 0; i < nd; i++) {
            uint32_t len = d[i]->bytes / (whole ? 1 : parts);

            o->n += put_runs(o->r + o->n, d[i], whole ? 0 : p * len, len);
        }
        o->n = join_runs(o->r, o->n);
        for (uint32_t i = 0; i < o->n; i++) {
            o->bytes += (uint32_t)o->r[i] - (o->r[i] >> 32);
        }
    }
    return true;
}

/* The @k'th of the addresses of @o, in ascending order */
static int64_t runs_at(const Runs *o, uint64_t k)
{
    for (uint32_t i = 0; i < o->n; i++) {
        uint32_t len = (uint32_t)o->r[i] - (o->r[i] >> 32);

        if (k < len) {
            return (o->r[i] >> 32) + k;
        }
        k -= len;
    }
    g_assert_not_reached();
}

/* A tensor from its tiles */

/* A pitch is open (-1) until a tile gives it, and the same in each */
static bool pitch(int64_t *p, int64_t v)
{
    if (*p == -1) {
        *p = v;
    }
    return v > 0 && *p == v;
}

/* Whether @o is @rows rows of @w units of @unit bytes in @planes planes */
static bool same_runs(Reader *r, const Runs *o, int64_t a, const Tensor *t,
                      uint32_t unit, uint32_t w, uint32_t rows,
                      unsigned planes)
{
    uint32_t i = 0;
    int64_t start = a, end = a;

    /* units without a gap between them are one */
    if (t->pixel == unit) {
        unit *= w;
        w = 1;
    }
    for (unsigned p = 0; p < planes; p++) {
        for (uint32_t y = 0; y < rows; y++) {
            if (!steps(r, w + ROW_STEPS)) {
                return false;
            }
            for (uint32_t x = 0; x < w; x++) {
                int64_t at = a + p * t->pl + y * t->row + x * t->pixel;

                if (at < end) {
                    return false;
                }
                if (at > end) {
                    if (i == o->n || o->r[i] >> 32 != start ||
                        (uint32_t)o->r[i] != end) {
                        return false;
                    }
                    i++;
                    start = at;
                }
                end = at + unit;
            }
        }
    }
    return i + 1 == o->n && o->r[i] >> 32 == start &&
           (uint32_t)o->r[i] == end;
}

/*
 * Where tile @l is in @t. False if that is no whole number of rows and
 * pixels
 */
static bool tile_place(const Tile *l, const Tensor *t, int64_t *x,
                       int64_t *y)
{
    int64_t rel = runs_at(&l->part[0], 0) - t->base;

    *x = *y = 0;
    rel -= t->plane ? l->c0 / PLANE_C * t->pl : (int64_t)l->c0 * t->e;
    if (rel < 0) {
        return false;
    }
    if (t->row) {
        *y = rel / t->row;
        rel %= t->row;
    }
    if (t->pixel) {
        *x = rel / t->pixel;
        rel %= t->pixel;
    }
    return !rel;
}

/*
 * Read the tiles as a tensor of @e bytes a value, in planes or in pixels.
 * With @spare a tile may have more rows than it says. False if the reading
 * does not give back every address of every tile
 */
static bool try_reading(Reader *r, Tile *tile, unsigned nt, bool plane,
                        unsigned e, bool spare, Tensor *t)
{
    uint32_t c_min = UINT32_MAX, c_next = UINT32_MAX;
    int64_t next = 0, pixel, line;

    *t = (Tensor) {
        .plane = plane, .e = e,
        .base = INT64_MAX, .row = -1, .pixel = -1, .pl = -1,
    };
    for (unsigned i = 0; i < nt; i++) {
        Tile *l = &tile[i];
        uint32_t unit = plane ? PLANE_C * e : l->c * e;
        unsigned planes = plane ? DIV_ROUND_UP(l->c, PLANE_C) : 1;

        /* finding the pitches goes through a tile's runs a few times */
        for (unsigned p = 0; p < l->parts; p++) {
            if (!steps(r, l->part[p].n * 4)) {
                return false;
            }
        }
        if (l->parts > 1) {
            if (planes != l->parts) {
                return false;
            }
            planes = 1;
        }
        for (unsigned p = 0; p < l->parts; p++) {
            const Runs *o = &l->part[p];
            uint64_t row = (uint64_t)unit * l->w;
            uint64_t rows = o->bytes / (row * planes);
            int64_t a = runs_at(o, 0);

            if (o->bytes % (row * planes) || rows > MAX_H + PLANE_C ||
                (spare ? rows < l->h : rows != l->h) ||
                (p && rows != l->rows)) {
                return false;
            }
            l->rows = rows;
            if ((l->w > 1 && !pitch(&t->pixel, runs_at(o, unit) - a)) ||
                (rows > 1 && !pitch(&t->row, runs_at(o, row) - a)) ||
                (planes > 1 && !pitch(&t->pl, runs_at(o, row * rows) - a)) ||
                (p && !pitch(&t->pl, a - runs_at(&l->part[p - 1], 0)))) {
                return false;
            }
            t->base = MIN(t->base, a);
        }
        c_min = MIN(c_min, l->c0);
    }
    if (c_min) {
        return false;
    }
    if (plane) {
        if (t->pixel == -1) {
            t->pixel = PLANE_C * e;
        }
        if (t->pixel != PLANE_C * e) {
            return false;
        }
        /* no tile over two planes: the first tile of a later one tells */
        for (unsigned i = 0; i < nt; i++) {
            if (tile[i].c0 % PLANE_C) {
                return false;
            }
            if (tile[i].c0 && tile[i].c0 < c_next) {
                c_next = tile[i].c0;
                next = runs_at(&tile[i].part[0], 0);
            }
        }
        if (t->pl == -1 && c_next != UINT32_MAX) {
            unsigned planes = c_next / PLANE_C;

            if (next <= t->base || (next - t->base) % planes) {
                return false;
            }
            t->pl = (next - t->base) / planes;
        }
    }
    /* a pitch still open is of a side of length 1 */
    t->row = MAX(t->row, 0);
    t->pixel = MAX(t->pixel, 0);
    t->pl = MAX(t->pl, 0);
    for (unsigned i = 0; i < nt; i++) {
        const Tile *l = &tile[i];
        uint32_t unit = plane ? PLANE_C * e : l->c * e;
        unsigned planes = plane ? DIV_ROUND_UP(l->c, PLANE_C) : 1;
        int64_t x, y;

        if (!tile_place(l, t, &x, &y) || x + l->w > MAX_W ||
            y + l->h > MAX_H || l->c0 + l->c > MAX_C) {
            return false;
        }
        for (unsigned p = 0; p < l->parts; p++) {
            int64_t a = t->base + y * t->row + x * t->pixel +
                        (plane ? (l->c0 / PLANE_C + p) * t->pl :
                         (int64_t)l->c0 * e);

            if (!same_runs(r, &l->part[p], a, t, unit, l->w, l->rows,
                           l->parts > 1 ? 1 : planes)) {
                return false;
            }
        }
        t->w = MAX(t->w, x + l->w);
        t->h = MAX(t->h, y + l->h);
        t->c = MAX(t->c, l->c0 + l->c);
    }
    /* no pixel, row or plane of all the tiles together lies on another */
    pixel = t->w > 1 ? t->pixel : (plane ? PLANE_C : t->c) * e;
    line = t->h > 1 ? t->row : t->w * pixel;
    return (plane || pixel >= (int64_t)t->c * e) && line >= t->w * pixel &&
           (!plane || t->c <= PLANE_C || t->pl >= t->h * line);
}

/* Whether two readings name the same bytes for every value */
static bool same_tensor(const Tensor *a, const Tensor *b)
{
    return a->e == b->e && a->w == b->w && a->h == b->h && a->c == b->c &&
           a->base == b->base &&
           (a->w == 1 || a->pixel == b->pixel) &&
           (a->h == 1 || a->row == b->row) &&
           (a->c <= PLANE_C || (a->plane == b->plane && a->pl == b->pl));
}

/* The bytes from a tensor's base to its last value's end */
static int64_t tensor_bytes(const Tensor *t)
{
    int64_t last = (t->h - 1) * t->row + (t->w - 1) * t->pixel;

    if (t->plane) {
        /* a plane has all its 16 channels */
        return last + (t->c - 1) / PLANE_C * t->pl + PLANE_C * t->e;
    }
    return last + t->c * t->e;
}

/* The layer that wrote the tensor at @addr last, MAX_LAYERS if none did */
static uint32_t owner_of(const Reader *r, int64_t addr)
{
    for (unsigned i = r->index; i-- > 0;) {
        if (addr >= r->wrote[i][0] && addr < r->wrote[i][1]) {
            return i;
        }
    }
    return MAX_LAYERS;
}

/*
 * Whether @t is laid out as its writer, layer @owner, has it. A copy has no
 * layout of its own
 */
static bool as_written(const Reader *r, uint32_t owner, const Tensor *t)
{
    for (unsigned i = r->layer->len; i-- > 0;) {
        const Layer *l = &g_array_index(r->layer, Layer, i);
        const Tensor *o = &l->out;

        if (l->index == owner) {
            /* up to 16 channels of a plane lie as those of a pixel do */
            return l->op != OP_COPY && t->e == o->e &&
                   (t->plane == o->plane || t->c <= PLANE_C) &&
                   (t->w == 1 || t->pixel == o->pixel) &&
                   (t->h == 1 || t->row == o->row) &&
                   (t->c <= PLANE_C || t->pl == o->pl);
        }
    }
    return false;
}

/* A part of a tensor of @size values each way, x, y and channels: [lo, hi) */
typedef struct Box {
    uint32_t lo[3], hi[3];
} Box;

/*
 * Whether the @n boxes at @box leave no hole in @size, and with @twice cover
 * no value twice either: @hole and @twice say so. Their edges cut @size into
 * cells, each of which a box has or has not as a whole
 */
static bool no_hole(Reader *r, const Box *box, unsigned n,
                    const uint32_t size[3], const char *hole,
                    const char *twice)
{
    /* for each axis, where an edge is, then how many are before a place */
    g_autofree uint16_t *cells = g_new0(uint16_t, (size_t)size[0] + size[1] +
                                                  size[2] + 3);
    uint16_t *cell[3] = { cells, cells + size[0] + 1,
                          cells + size[0] + 1 + size[1] + 1 };
    g_autofree bool *seen = NULL;
    uint32_t num[3];
    uint64_t left;

    for (unsigned a = 0; a < 3; a++) {
        if (!steps(r, n + size[a])) {
            return false;
        }
        cell[a][0] = cell[a][size[a]] = 1;
        for (unsigned i = 0; i < n; i++) {
            cell[a][box[i].lo[a]] = cell[a][box[i].hi[a]] = 1;
        }
        num[a] = 0;
        for (uint32_t i = 0; i <= size[a]; i++) {
            uint32_t edge = cell[a][i];

            cell[a][i] = num[a];
            num[a] += edge;
        }
        num[a]--;
    }
    left = (uint64_t)num[0] * num[1] * num[2];
    if (!steps(r, left)) {
        return false;
    }
    seen = g_new0(bool, left);
    for (unsigned i = 0; i < n; i++) {
        uint32_t lo[3], hi[3];

        for (unsigned a = 0; a < 3; a++) {
            lo[a] = cell[a][box[i].lo[a]];
            hi[a] = cell[a][box[i].hi[a]];
        }
        if (!steps(r, (uint64_t)(hi[0] - lo[0] + 1) * (hi[1] - lo[1] + 1) *
                      (hi[2] - lo[2] + 1))) {
            return false;
        }
        for (uint32_t c = lo[2]; c < hi[2]; c++) {
            for (uint32_t y = lo[1]; y < hi[1]; y++) {
                bool *row = seen + ((size_t)c * num[1] + y) * num[0];

                for (uint32_t x = lo[0]; x < hi[0]; x++) {
                    if (row[x] && twice) {
                        return fail(r, twice);
                    }
                    left -= !row[x];
                    row[x] = true;
                }
            }
        }
    }
    return left ? fail(r, hole) : true;
}

/*
 * Whether the ports of @l move the values of @t in order: by channels, then
 * rows. A reading only knows which bytes they move all together
 */
static bool in_order(const Tile *l, const Tensor *t)
{
    int64_t last[2] = { -1, -1 };

    for (unsigned i = 0; i < l->nd; i++) {
        const Side *s = &l->d[i]->mem;
        int64_t rel = (int64_t)s->addr - t->base, end = s->len, c = 0, y = 0;

        for (unsigned j = 0; j < s->n; j++) {
            if (s->cnt[j] > 1 && s->step[j] < end) {
                return false;
            }
            end += s->step[j] * (s->cnt[j] - 1);
        }
        if (t->plane && t->pl) {
            c = rel / t->pl;
            rel %= t->pl;
        }
        if (t->row) {
            y = rel / t->row;
            rel %= t->row;
        }
        if (!t->plane) {
            c = t->pixel ? rel % t->pixel : rel;
        }
        if (c < last[0] || (c == last[0] && y <= last[1])) {
            return false;
        }
        last[0] = c;
        last[1] = y;
    }
    return true;
}

/*
 * The tiles make up all of the tensor. A read may have a part of it again,
 * and some known ones do
 */
static bool all_there(Reader *r, GArray *tiles, const Tensor *t, bool read)
{
    Tile *tile = (Tile *)tiles->data;
    g_autofree Box *box = g_new(Box, tiles->len);

    for (unsigned i = 0; i < tiles->len; i++) {
        Tile *l = &tile[i];
        int64_t x, y;

        if (!in_order(l, t) || !tile_place(l, t, &x, &y)) {
            return fail(r, "a tile that is not moved in order");
        }
        l->x = x;
        l->y = y;
        box[i] = (Box) {
            { x, y, l->c0 }, { x + l->w, y + l->h, l->c0 + l->c },
        };
    }
    return no_hole(r, box, tiles->len, (uint32_t[]) { t->w, t->h, t->c },
                   read ? "a tensor that is not all read" :
                          "an output that is not all written",
                   read ? NULL : "an output written twice");
}

/* The readings of the tiles as a tensor that hold, each of them once */
typedef struct Readings {
    Tensor t[6];
    unsigned n;
} Readings;

/*
 * Add the readings of the tiles as they lie in their parts now. The width
 * is @e, or either if that is 0. False only for a failure
 */
static bool add_readings(Reader *r, GArray *tiles, bool pixels, bool spare,
                         unsigned e, Readings *all)
{
    for (int i = pixels ? 0 : 2; i < 4; i++) {
        unsigned size = (i & 1) + 1, same = 0;
        Tensor one;

        if (e && e != size) {
            continue;
        }
        if (!try_reading(r, (Tile *)tiles->data, tiles->len, i >> 1, size,
                         spare, &one)) {
            if (r->net->err) {
                return false;
            }
            continue;
        }
        while (same < all->n && !same_tensor(&all->t[same], &one)) {
            same++;
        }
        if (same == all->n) {
            all->t[all->n++] = one;
        }
    }
    return true;
}

/*
 * The one tensor the tiles can be, or a failure. Its values are of @e
 * bytes, 0 if not known; tiles that are @read are of the width that their
 * writer has, and if two readings are left, of its layout.
 *
 * With @spare a tile may have more rows than it says, which run on into the
 * next plane. So a tile of more than one plane is also taken apart, a part
 * a plane
 */
static bool find_tensor(Reader *r, GArray *tiles, bool read, bool spare,
                        unsigned e, Tensor *t)
{
    Tile *tile = (Tile *)tiles->data;
    unsigned nt = tiles->len;
    bool planes = false, divides = true;
    Readings all = { };
    int64_t base = INT64_MAX;
    uint32_t owner;

    if (!nt) {
        return fail(r, "a tensor without tiles");
    }
    for (unsigned i = 0; i < nt; i++) {
        if (!tile_runs(r, &tile[i], 1)) {
            return false;
        }
        base = MIN(base, runs_at(&tile[i].part[0], 0));
        if (spare && tile[i].c > PLANE_C) {
            planes = true;
            divides &= tile_divides(&tile[i],
                                    DIV_ROUND_UP(tile[i].c, PLANE_C));
        }
    }
    owner = owner_of(r, base);
    if (read && owner < MAX_LAYERS && r->width[owner]) {
        if (r->width[owner] == WIDTH_MIXED) {
            return fail(r, "a tensor that a copy joined of two widths");
        }
        if (e && e != r->width[owner]) {
            return fail(r, "a tensor of another width than was written");
        }
        e = r->width[owner];
    }
    if (!add_readings(r, tiles, true, spare, e, &all)) {
        return false;
    }
    if (planes && divides) {
        for (unsigned i = 0; i < nt; i++) {
            if (!tile_runs(r, &tile[i], DIV_ROUND_UP(tile[i].c, PLANE_C))) {
                return false;
            }
        }
        if (!add_readings(r, tiles, false, spare, e, &all)) {
            return false;
        }
    }
    if (!all.n) {
        return fail(r, "a tensor of no known layout");
    }
    if (read && all.n > 1) {
        unsigned n = 0;

        for (unsigned i = 0; i < all.n; i++) {
            if (as_written(r, owner, &all.t[i])) {
                all.t[n++] = all.t[i];
            }
        }
        all.n = n;
    }
    if (all.n != 1) {
        return fail(r, "a tensor of two possible layouts");
    }
    *t = all.t[0];
    if (tensor_bytes(t) > MAX_BYTES ||
        (uint64_t)t->w * t->h * ROUND_UP(t->c, VEC) * t->e > MAX_BYTES) {
        return fail(r, "a tensor's size");
    }
    return all_there(r, tiles, t, read);
}

static void tile_clear(void *p)
{
    runs_free(p);
}

static GArray *tiles_new(void)
{
    GArray *a = g_array_new(false, true, sizeof(Tile));

    g_array_set_clear_func(a, tile_clear);
    return a;
}

/* A group of ports that move one tile */
typedef struct Group {
    const Desc *d[MAX_PORTS];
    unsigned nd;
} Group;

static bool group_add(Reader *r, Group *g, const Desc *d, bool picture)
{
    if (g->nd == MAX_PORTS) {
        return fail(r, "too many ports of a tile");
    }
    if (d->space != SP_VAR && !(picture && d->picture)) {
        return fail(r, "a tensor that is not in the variable buffer");
    }
    g->d[g->nd++] = d;
    return true;
}

static bool add_tile(Reader *r, GArray *tiles, Group *g, uint32_t w,
                     uint32_t h, uint32_t c, uint32_t c0)
{
    Tile t = { .w = w, .h = h, .c = c, .c0 = c0, .nd = g->nd };

    if (!w || !h || !c || w > MAX_W || h > MAX_H || c0 + c > MAX_C) {
        return fail(r, "a tile's size");
    }
    if (tiles->len == MAX_TILES) {
        return fail(r, "too many tiles");
    }
    memcpy(t.d, g->d, g->nd * sizeof(g->d[0]));
    g->nd = 0;
    g_array_append_val(tiles, t);
    return true;
}

/*
 * @n weights of a slice in one row, from byte @pos on: output @o, tap @t
 * and the inputs from @c on, the slice's own numbers. With @src they go to
 * the layer's weights; in any case @end is brought to where they end
 */
static void slice_row(const Layer *l, const Slice *s, const uint8_t *src,
                      uint32_t o, unsigned t, uint32_t c, uint32_t n,
                      uint32_t pos, uint32_t *end)
{
    if (src) {
        unsigned taps = l->kernel == K_1X1 ? 1 : 9;
        size_t row = (size_t)(l->kernel == K_DEPTHWISE ? 0 : s->o0 + o) *
                     taps + t;
        int16_t *w = l->weight + row * ROUND_UP(l->c, VEC) + s->c0 + c;

        assert(pos + n <= s->bytes);
        for (uint32_t i = 0; i < n; i++) {
            w[i] = (int8_t)src[pos + i];
        }
    }
    *end = MAX(*end, pos + n);
}

/*
 * Go through the weights of a slice in their order. Without @src this only
 * counts their bytes, which it returns: the one walk that also reads them
 */
uint32_t sstar_ipu_slice_walk(const Layer *l, const Slice *s,
                              const uint8_t *src)
{
    uint32_t pos = 0, end = 0;

    if (l->kernel == K_DEPTHWISE) {
        for (unsigned t = 0; t < 9; t++) {
            slice_row(l, s, src, 0, t, 0, s->ci, t * pow2ceil(s->ci), &end);
        }
    } else if (l->kernel == K_1X1) {
        uint32_t outs = 256 / s->block;

        for (uint32_t o0 = 0; o0 < s->co; o0 += outs) {
            for (uint32_t c = 0; c < s->ci; c += s->block) {
                uint32_t nc = MIN(s->block, s->ci - c);

                for (uint32_t o = o0; o < MIN(o0 + outs, s->co); o++) {
                    slice_row(l, s, src, o, 0, c, nc, pos, &end);
                    pos += pow2ceil(nc);
                }
                pos = ROUND_UP(pos, 32);
            }
        }
    } else if (s->first) {
        for (uint32_t o = 0; o < s->co; o++) {
            for (unsigned t = 0; t < 9; t++) {
                slice_row(l, s, src, o, t, 0, s->ci, 36 * o + 4 * t, &end);
            }
        }
    } else {
        for (uint32_t o0 = 0; o0 < s->co; o0 += 4) {
            /* 8 inputs at a time, then those left over */
            for (uint32_t c = 0; c < s->ci; c += 8) {
                uint32_t nc = MIN(8, s->ci - c);

                for (uint32_t o = o0; o < MIN(o0 + 4, s->co); o++) {
                    for (unsigned t = 0; t < 9; t++) {
                        slice_row(l, s, src, o, t, c, nc, pos, &end);
                        pos += nc;
                    }
                }
                if (nc < 8) {
                    pos = ROUND_UP(pos, 32);
                }
            }
        }
    }
    return ROUND_UP(end, 32);
}

/* The page table */

static bool read_table(Reader *r)
{
    SStarIpuNet *net = r->net;
    uint32_t n = net->table_len / 2, at = 0;
    g_autofree uint32_t *last = NULL;

#define ENTRY(i) lduw_le_p(net->table + (i) * 2)
    /* a record: its pages, its number, and runs until they have the pages */
    while (at + 2 <= n && ENTRY(at)) {
        Record one = { r->change->len, ENTRY(at) };
        uint32_t left = one.n;

        if (ENTRY(at + 1) != r->record->len) {
            return fail(r, "a record of the page table out of order");
        }
        if (r->record->len == MAX_RECORDS) {
            return fail(r, "too many records of the page table");
        }
        for (at += 2; left;) {
            uint32_t run, first;

            if (at + 2 > n) {
                return fail(r, "a page table past its end");
            }
            run = ENTRY(at);
            first = ENTRY(at + 1);
            at += 2;
            if (!run || run > left || first + run > UINT16_MAX + 1) {
                return fail(r, "a run of the page table");
            }
            if (run > n - at) {
                return fail(r, "a page table past its end");
            }
            for (uint32_t i = 0; i < run; i++) {
                Change c = { first + i, ENTRY(at + i) };

                g_array_append_val(r->change, c);
                if (!r->record->len) {
                    net->num_pages = MAX(net->num_pages, first + i + 1);
                }
            }
            at += run;
            left -= run;
        }
        g_array_append_val(r->record, one);
    }
    /* a record of no pages is the list's end, and only 0 comes after it */
    for (; at < n; at++) {
        if (ENTRY(at)) {
            return fail(r, "words after the page table's last record");
        }
    }
#undef ENTRY
    if (!r->record->len) {
        return fail(r, "no page table");
    }

    r->now = g_new(uint16_t, net->num_pages);
    memset(r->now, 0xff, net->num_pages * sizeof(*r->now));
    r->page = g_new0(Page, net->num_pages);
    last = g_new0(uint32_t, net->num_pages);
    for (unsigned i = 0; i < r->record->len; i++) {
        const Record *one = &g_array_index(r->record, Record, i);

        for (uint32_t j = 0; j < one->n; j++) {
            const Change *c = &g_array_index(r->change, Change,
                                             one->first + j);

            if (c->page >= net->num_pages) {
                return fail(r, "a record for a page that has no entry");
            }
            if (last[c->page] == i + 1) {
                return fail(r, "a page twice in a record");
            }
            last[c->page] = i + 1;
        }
    }
    return true;
}

/* The command for the next record: its pages have their new entries now */
static bool take_record(Reader *r)
{
    const Record *one = &g_array_index(r->record, Record, r->next_record);

    if (!steps(r, one->n)) {
        return false;
    }
    for (uint32_t i = 0; i < one->n; i++) {
        const Change *c = &g_array_index(r->change, Change, one->first + i);
        const Page *p = &r->page[c->page];

        if (r->next_record && r->now[c->page] == NO_ENTRY) {
            return fail(r, "a record for a page that has no entry");
        }
        if (p->tensor == r->index + 1) {
            Change back = { c->page, p->entry };

            g_array_append_val(r->kept, back);
        }
        r->now[c->page] = c->entry;
    }
    r->changed = true;
    r->next_record++;
    return true;
}

static bool page_entry(Reader *r, uint32_t e, bool var)
{
    if (e == NO_ENTRY) {
        return fail(r, "a page that has no entry");
    }
    if (e >= MAX_BYTES / PAGE_SIZE) {
        return fail(r, "an entry of the page table");
    }
    if (var) {
        r->net->var_len = MAX(r->net->var_len, (e + 1) * PAGE_SIZE);
    }
    return true;
}

/*
 * A port event uses its pages, as the table stands now. For a feature port
 * @t are the @nt tensors that the layer moves in its direction; bytes that
 * are of none are read past a tensor
 */
static bool use_pages(Reader *r, const Desc *d, const Extent *t, unsigned nt)
{
    uint32_t runs = num_runs(d);
    Walk walk = walk_start(&d->mem);

    if (d->space != SP_SECTION0 && d->space != SP_VAR) {
        return true;
    }
    if (!steps(r, ((uint64_t)runs + d->bytes / PAGE_SIZE) * RUN_STEPS)) {
        return false;
    }
    for (uint32_t i = 0; i < runs; i++) {
        int64_t at = walk.at, end = at + d->mem.len;

        while (at < end) {
            uint32_t page = at / PAGE_SIZE;
            int64_t to = MIN(end, (page + 1LL) * PAGE_SIZE);
            Page *p = &r->page[page];
            uint16_t e = r->now[page];
            bool tensor = false;

            if (!page_entry(r, e, d->space == SP_VAR)) {
                return false;
            }
            for (unsigned j = 0; j < nt; j++) {
                tensor |= at < t[j].hi && to > t[j].lo;
            }
            /* neither change has been seen in a model, nor is modelled */
            if (d->space == SP_SECTION0) {
                if (p->load == r->index + 1 && p->load_entry != e) {
                    return fail(r, "weights whose pages change in their "
                                "layer");
                }
                p->load = r->index + 1;
                p->load_entry = e;
            } else if (tensor) {
                if (p->tensor == r->index + 1 && p->entry != e) {
                    return fail(r, "a tensor whose pages change in its "
                                "layer");
                }
                p->tensor = r->index + 1;
                p->entry = e;
            }
            at = to;
        }
        walk_on(&walk, d->mem.len);
    }
    return true;
}

/* The pages of section 0 that a load reads, as the table stands now */
static void load_pages(Reader *r, Load *l, GArray *pages)
{
    uint32_t addr = l->addr, len = l->len;

    l->page = pages->len;
    while (len) {
        uint32_t n = MIN(len, PAGE_SIZE - addr % PAGE_SIZE);
        unsigned phys = r->now[addr / PAGE_SIZE];
        SStarIpuRange range = { phys * PAGE_SIZE + addr % PAGE_SIZE, n };

        g_array_append_val(pages, phys);
        g_array_append_val(r->net->section0_ranges, range);
        addr += n;
        len -= n;
    }
}

/* Every page of a tensor has an entry, a tile on it or not */
static bool tensor_pages(Reader *r, const Layer *l, const Tensor *t)
{
    int64_t end = t->base + tensor_bytes(t);

    if (end > (int64_t)r->net->num_pages * PAGE_SIZE) {
        return fail(r, "a tensor's address");
    }
    for (int64_t p = t->base / PAGE_SIZE; p <= (end - 1) / PAGE_SIZE; p++) {
        if (!page_entry(r, l->entry[p], true)) {
            return false;
        }
    }
    return true;
}

/*
 * Which layer wrote what. A layer reads only bytes that one wrote, and all
 * that this one wrote: rows that no tile brought would else be read as 0, or
 * as what an older tensor left there. By their places behind the page table
 */

#define PIECE_STEPS         16          /* to follow a run, or an owner */

/* A run that goes on from one of the last @back, or is one of its own */
static void add_run(RunList *a, uint32_t lo, uint32_t len, unsigned back)
{
    for (uint32_t i = 1; i <= back && i <= a->len; i++) {
        if ((uint32_t)a->run[a->len - i] == lo) {
            a->run[a->len - i] += len;
            return;
        }
    }
    if (a->len == a->max) {
        a->max = MAX(a->max * 2, 1024);
        a->run = g_renew(uint64_t, a->run, a->max);
    }
    a->run[a->len++] = (uint64_t)lo << 32 | (lo + len);
}

/* A copy goes on with a few runs in turn, a channel or a plane each */
#define COPY_RUNS           8

/* The bytes that @t's values are in, and with @pad a last plane's padding */
static bool tensor_runs(Reader *r, const Layer *l, const Tensor *t, bool pad,
                        RunList *a)
{
    uint32_t planes = t->plane ? DIV_ROUND_UP(t->c, PLANE_C) : 1;

    for (uint32_t p = 0; p < planes; p++) {
        uint32_t c = !t->plane ? t->c : pad ? PLANE_C :
                     MIN(PLANE_C, t->c - p * PLANE_C);
        uint32_t unit = c * t->e, w = t->w;

        if (w > 1 && t->pixel == unit) {
            unit *= w;
            w = 1;
        }
        for (uint32_t y = 0; y < t->h; y++) {
            if (!steps(r, ((uint64_t)w + unit / PAGE_SIZE) * PIECE_STEPS)) {
                return false;
            }
            for (uint32_t x = 0; x < w; x++) {
                int64_t at = t->base + y * t->row + x * t->pixel +
                             (p ? p * t->pl : 0);

                for (uint32_t left = unit, n; left; left -= n, at += n) {
                    n = MIN(left, PAGE_SIZE - at % PAGE_SIZE);
                    add_run(a, l->entry[at / PAGE_SIZE] * PAGE_SIZE +
                            at % PAGE_SIZE, n, 1);
                }
            }
        }
    }
    return true;
}

/* The layer writes the @n bytes at @at, as its page table stands */
static void note_written(Reader *r, const uint16_t *entry, int64_t at,
                         uint32_t n)
{
    for (uint32_t m; n; n -= m, at += m) {
        uint32_t e = entry[at / PAGE_SIZE];

        m = MIN(n, PAGE_SIZE - at % PAGE_SIZE);
        if (e < ARRAY_SIZE(r->over_page)) {
            bitmap_set(r->over, e * PAGE_SIZE + at % PAGE_SIZE, m);
            r->over_page[e] = true;
        }
    }
}

/* Whether it has written one of these */
static bool is_written(const Reader *r, int64_t at, uint32_t n)
{
    return at >= 0 && r->over_page[at / PAGE_SIZE] &&
           find_next_bit(r->over, at + n, at) < at + n;
}

/* A layer starts: it has written nothing, and the engine has nothing of it */
static bool start_tiles(Reader *r)
{
    if (!steps(r, SLOTS)) {
        return false;
    }
    for (unsigned i = 0; i < ARRAY_SIZE(r->over_page); i++) {
        if (r->over_page[i]) {
            bitmap_clear(r->over, i * PAGE_SIZE, PAGE_SIZE);
            r->over_page[i] = false;
        }
    }
    memset(r->slot, 0, SLOTS * 2 * sizeof(*r->slot));
    return true;
}

/*
 * Follow one port event of a copy through the engine's memory, as run_copy()
 * moves its bytes
 */
static bool copy_runs(Reader *r, const Step *s)
{
    const Desc *d = &s->d;
    uint32_t *eng = r->from + (d->scratch ? ENGINE_MEM : 0);
    uint32_t *scratch = r->from + ENGINE_MEM;
    Walk at = walk_start(&d->mem), side = walk_start(&d->eng);
    g_autofree uint32_t *was = NULL;

    if (!steps(r, ((uint64_t)num_runs(d) + d->bytes / d->eng.len +
                   d->bytes / PAGE_SIZE) * PIECE_STEPS + d->bytes)) {
        return false;
    }
    if (s->kind == ST_WRITE && d->space == SP_SCRATCH && d->scratch) {
        eng = was = g_memdup2(eng, SCRATCH_MEM * sizeof(*eng));
    }
    for (uint32_t k = 0, n; k < d->bytes; k += n) {
        int64_t addr = at.at, mem = addr;
        uint32_t *e = eng + side.at;

        n = MIN(MIN(at.left, side.left), d->bytes - k);
        if (d->space == SP_VAR) {
            n = MIN(n, PAGE_SIZE - mem % PAGE_SIZE);
        }
        walk_on(&at, n);
        walk_on(&side, n);
        if (d->space == SP_VAR) {
            mem = r->now[mem / PAGE_SIZE] * PAGE_SIZE + mem % PAGE_SIZE;
        }
        if (s->kind == ST_READ && is_written(r, mem, n)) {
            return fail(r, "a copy of bytes that its layer wrote before");
        }
        if (s->kind == ST_READ) {
            for (uint32_t i = 0; i < n; i++) {
                e[i] = mem + i + 1;
            }
            continue;
        }
        if (d->space == SP_SCRATCH) {
            memcpy(scratch + mem, e, n * sizeof(*e));
            continue;
        }
        for (uint32_t i = 0, m; i < n; i += m) {
            for (m = 1; i + m < n && e[i + m] == e[i] + m; m++) {
                /* one run */
            }
            if (!e[i]) {
                return fail(r, "a copy of bytes that it did not read");
            }
            if (m < n && !steps(r, PIECE_STEPS)) {
                return false;
            }
            add_run(&r->used, e[i] - 1, m, COPY_RUNS);
        }
        if (d->space == SP_VAR) {
            add_run(&r->put, mem, n, COPY_RUNS);
            note_written(r, r->now, addr, n);
        }
    }
    return true;
}

/*
 * A transpose of a copy, whose reads reach up to byte @end of the engine's
 * memory: it says how many 64 bytes to turn, two for a block. What lies past
 * them is not turned, and not passed on here
 */
static bool copy_turn(Reader *r, const Event *e, int64_t end)
{
    uint32_t n = DIV_ROUND_UP(end, 128) * 128;

    if (e->r[2] >> 16 != n / 64) {
        return fail(r, "a transpose of more or less than was read");
    }
    if (!steps(r, ENGINE_MEM)) {
        return false;
    }
    sstar_ipu_turn(r->from, sizeof(*r->from) * 2);
    memset(r->from + n, 0, (ENGINE_MEM - n) * sizeof(*r->from));
    return true;
}

/* The first of the owned that ends after @at */
static uint32_t owned_from(const GArray *owned, uint32_t at)
{
    uint32_t lo = 0, hi = owned->len;

    while (lo < hi) {
        uint32_t mid = (lo + hi) / 2;

        if (g_array_index(owned, Owned, mid).hi > at) {
            hi = mid;
        } else {
            lo = mid + 1;
        }
    }
    return lo;
}

/*
 * All that the layer reads, @r->used, has writers and is all of theirs. A
 * @copy passes on the width of their values
 */
static bool check_used(Reader *r, bool copy)
{
    const Owned *o = (const Owned *)r->owned->data;
    uint64_t *run = r->used.run;
    uint32_t got[MAX_LAYERS] = { };
    uint32_t n, i, first;

    if (!steps(r, (uint64_t)r->used.len * PIECE_STEPS)) {
        return false;
    }
    n = join_runs(run, r->used.len);
    i = first = n ? owned_from(r->owned, run[0] >> 32) : 0;
    for (uint32_t j = 0; j < n; j++) {
        uint32_t at = run[j] >> 32, end = run[j];

        while (at < end) {
            uint32_t to;

            while (i < r->owned->len && o[i].hi <= at) {
                i++;
            }
            if (i == r->owned->len || o[i].lo > at) {
                return fail(r, "a read of what no layer wrote");
            }
            to = MIN(end, o[i].hi);
            got[o[i].owner] += to - at;
            at = to;
        }
    }
    for (unsigned j = 0; j < r->index; j++) {
        if (got[j] && got[j] != r->written[j]) {
            return fail(r, "a read of a part of what a layer wrote");
        }
        if (copy && got[j]) {
            uint8_t *width = &r->width[r->index];

            *width = !*width || *width == r->width[j] ? r->width[j] :
                                                        WIDTH_MIXED;
        }
    }
    return steps(r, (i - first) * PIECE_STEPS);
}

/*
 * The layer is the last to write the bytes of @put, and writes each once. If
 * they are its @padding, nobody has them any more
 */
static bool own_put(Reader *r, RunList *put, bool padding)
{
    const Owned *o = (const Owned *)r->owned->data;
    uint64_t *run = put->run;
    uint32_t n, first, i, at = 0;
    uint64_t bytes = 0, written = 0;
    g_autoptr(GArray) now = NULL;

    if (!put->len) {
        return true;
    }
    if (!steps(r, (uint64_t)put->len * PIECE_STEPS + r->owned->len)) {
        return false;
    }
    for (uint32_t j = 0; j < put->len; j++) {
        bytes += (uint32_t)run[j] - (run[j] >> 32);
    }
    n = join_runs(run, put->len);
    i = first = owned_from(r->owned, run[0] >> 32);
    now = g_array_new(false, false, sizeof(Owned));
    for (uint32_t j = 0; j <= n; j++) {
        /* what lies between the run before, which ends at @at, and this */
        uint32_t lo = j < n ? run[j] >> 32 : UINT32_MAX;

        for (; i < r->owned->len && o[i].lo < lo; i++) {
            Owned left = { MAX(o[i].lo, at), MIN(o[i].hi, lo), o[i].owner };

            if (j == n && o[i].lo >= at) {
                /* nothing from here on is changed */
                break;
            }
            if (left.lo < left.hi) {
                g_array_append_val(now, left);
            }
            if (o[i].hi > lo) {
                break;
            }
        }
        if (j < n) {
            Owned one = { lo, run[j], r->index };

            if (!padding) {
                g_array_append_val(now, one);
            }
            written += one.hi - one.lo;
            at = one.hi;
        }
    }
    if (written != bytes) {
        return fail(r, "a layer that writes a byte twice");
    }
    if (!steps(r, (uint64_t)(i - first) * PIECE_STEPS)) {
        return false;
    }
    g_array_remove_range(r->owned, first, i - first);
    g_array_insert_vals(r->owned, first, now->data, now->len);
    r->written[r->index] = written;
    return true;
}

static Extent tensor_extent(const Tensor *t)
{
    return (Extent) { t->base, t->base + tensor_bytes(t) };
}

/*
 * Go through the layer's port events in order, for the page table. The
 * weights are read as it stands at each load, and a tensor as it stood at
 * the tensor's own events, whatever reads past another do to it in between
 */
static bool layer_pages(Reader *r, Layer *l)
{
    SStarIpuNet *net = r->net;
    GArray *pages;
    unsigned nl = 0, nt = 0, ns = 0, reads = 0;
    bool ok = true;
    int64_t lo = INT64_MAX, hi = 0;
    int64_t end = 0;            /* of what was read since the last write */
    bool whole = l->op == OP_COPY;
    Extent read[2], write;

    if (!whole) {
        if (!l->picture) {
            read[reads++] = tensor_extent(&l->in);
        }
        if (l->has_add) {
            read[reads++] = tensor_extent(&l->add);
        }
        write = tensor_extent(&l->out);
    } else {
        if (!steps(r, ENGINE_MEM + SCRATCH_MEM) || !start_tiles(r)) {
            return false;
        }
        memset(r->from, 0, (ENGINE_MEM + SCRATCH_MEM) * sizeof(*r->from));
    }
    pages = g_array_new(false, false, sizeof(unsigned));
    for (unsigned i = 0; i < r->event->len && ok; i++) {
        const Event *e = &g_array_index(r->event, Event, i);
        Extent own = { e->d.lo, e->d.hi };

        if (e->kind == EV_RECORD) {
            ok = take_record(r);
            continue;
        }
        if (e->kind == EV_WRITE) {
            if (e->d.space == SP_VAR) {
                lo = MIN(lo, e->d.lo);
                hi = MAX(hi, e->d.hi);
            }
            ok = use_pages(r, &e->d, whole ? &own : &write, 1);
        } else if (e->kind == EV_READ && e->d.space == SP_SECTION0) {
            ok = use_pages(r, &e->d, NULL, 0);
            if (ok) {
                load_pages(r, e->d.table ? &l->table[nt++] : &l->load[nl++],
                           pages);
            }
        } else if (e->kind == EV_READ) {
            ok = whole ? use_pages(r, &e->d, &own, 1) :
                 use_pages(r, &e->d, read, reads);
        } else if (whole) {
            ok = copy_turn(r, e, end);
        }
        if (whole && e->kind == EV_READ) {
            int64_t from, to;

            eng_reach(&l->step[ns].d, &from, &to);
            end = MAX(end, to);
        } else {
            end = 0;
        }
        if (ok && whole && e->kind != EV_UNIT) {
            ok = copy_runs(r, &l->step[ns]);
        }
        ns++;
    }
    r->wrote[r->index][0] = lo;
    r->wrote[r->index][1] = hi;
    r->width[r->index] = whole ? 0 : l->out.e;
    l->num_pages = pages->len;
    l->pages = (unsigned *)g_array_free(pages, false);
    if (!ok) {
        return false;
    }
    if (r->changed) {
        uint16_t *t;

        if ((net->tables->len + 1) * (uint64_t)net->num_pages * sizeof(*t) >
            MAX_BYTES) {
            return fail(r, "too many changes of the page table");
        }
        t = g_memdup2(r->now, net->num_pages * sizeof(*t));
        g_ptr_array_add(net->tables, t);
        for (unsigned i = 0; i < r->kept->len; i++) {
            const Change *c = &g_array_index(r->kept, Change, i);

            t[c->page] = c->entry;
        }
        r->changed = r->kept->len;
        g_array_set_size(r->kept, 0);
    }
    l->entry = g_ptr_array_index(net->tables, net->tables->len - 1);
    if (!whole && ((!l->picture && (!tensor_pages(r, l, &l->in) ||
                                    !tensor_runs(r, l, &l->in, false,
                                                 &r->used))) ||
                   (l->has_add && (!tensor_pages(r, l, &l->add) ||
                                   !tensor_runs(r, l, &l->add, false,
                                                &r->used))) ||
                   !tensor_pages(r, l, &l->out) ||
                   !tensor_runs(r, l, &l->out, false, &r->put))) {
        return false;
    }
    if (!check_used(r, whole)) {
        return false;
    }
    /* a write brings a last plane whole */
    if (!whole && l->out.plane && l->out.c % PLANE_C) {
        r->used.len = 0;
        if (!tensor_runs(r, l, &l->out, true, &r->used) ||
            !own_put(r, &r->used, true)) {
            return false;
        }
    }
    return own_put(r, &r->put, false);
}

/*
 * The engine's side of the tiles
 *
 * Shapes and addresses in memory make a tensor of a layer's tiles, and the
 * device computes it whole. That is right only if the tiles say the same: each
 * output tile is computed from the input that belongs to it. So the layer's
 * packets are gone through once more in their order, with what the engine's
 * memory holds at each: a slot of 16 bytes there keeps the address its bytes
 * came from, and a job must find those of its own tile where the known streams
 * have them. A tile that was read for one job may serve later ones.
 *
 * The device reads all of a layer's input before it writes. The stream does
 * so tile for tile, and often writes over bytes of the input; so no job may
 * need bytes that the layer had written before they were read.
 */

/* The address of a value of @t; @c counts from the start of a plane */
static int64_t value_at(const Tensor *t, uint32_t x, uint32_t y, uint32_t c)
{
    int64_t at = t->base + y * t->row + x * t->pixel;

    return t->plane ? at + c / PLANE_C * t->pl + c % PLANE_C * t->e :
                      at + (int64_t)c * t->e;
}

/* Where byte @at of the variable buffer is for the layer; -1 for nowhere */
static int64_t behind_page(const Layer *l, int64_t at)
{
    uint32_t e = l->entry[at / PAGE_SIZE];

    return e < MAX_BYTES / PAGE_SIZE ? e * PAGE_SIZE + at % PAGE_SIZE : -1;
}

/* The steps to go through a descriptor's pieces */
static uint64_t piece_steps(const Desc *d)
{
    return ((uint64_t)num_runs(d) + d->bytes / d->eng.len +
            d->bytes / PAGE_SIZE) * PIECE_STEPS + d->bytes / SLOT * 4;
}

/* A read of a tile to the slots at @slot */
static bool fill_slots(Reader *r, const Layer *l, const Desc *d, Slot *slot,
                       uint32_t room)
{
    Walk from = walk_start(&d->mem), eng = walk_start(&d->eng);
    int64_t lo, hi;

    eng_reach(d, &lo, &hi);
    if (lo < 0 || hi > room) {
        return fail(r, "a read past the engine's memory");
    }
    if (!steps(r, piece_steps(d))) {
        return false;
    }
    for (uint32_t k = 0, n; k < d->bytes; k += n) {
        int64_t mem = from.at, to = eng.at;
        bool over;

        n = MIN(MIN(from.left, eng.left), d->bytes - k);
        n = MIN(n, PAGE_SIZE - mem % PAGE_SIZE);
        walk_on(&from, n);
        walk_on(&eng, n);
        over = is_written(r, behind_page(l, mem), n);
        for (uint32_t i = 0, m; i < n; i += m) {
            Slot *s = &slot[(to + i) / SLOT];
            unsigned at = (to + i) % SLOT;

            m = MIN(n - i, SLOT - at);
            if (!at) {
                if (s->len && s->turn == r->turn) {
                    return fail(r, "a tile's reads that lie on each other");
                }
                *s = (Slot) { mem + i, m, over, r->turn };
            } else if (s->len == at && s->at + at == mem + i) {
                s->len += m;
                s->over |= over;
            } else {
                *s = (Slot) { };
            }
        }
    }
    return true;
}

/* @n slots from @i on hold @len bytes each, @step apart from @at on */
static bool slots_hold(Reader *r, const Slot *slot, uint64_t i, uint32_t n,
                       int64_t at, int64_t step, uint32_t len,
                       const char *why)
{
    if (i + n > SLOTS) {
        return fail(r, why);
    }
    for (uint32_t x = 0; x < n; x++, at += step) {
        const Slot *s = &slot[i + x];

        if (s->at != at || s->len < len) {
            return fail(r, why);
        }
        if (s->over) {
            return fail(r, "a tile of bytes that its layer wrote before");
        }
    }
    return true;
}

/*
 * The slots of a tile in planes one after the other: of @t, @c channels from
 * @c0 on
 */
static bool planes_hold(Reader *r, const Slot *slot, uint64_t at,
                        const Tensor *t, const Tile *l, const char *why)
{
    if (!steps(r, (uint64_t)l->w * l->h * DIV_ROUND_UP(l->c, PLANE_C))) {
        return false;
    }
    for (uint32_t c = 0; c < l->c; c += PLANE_C) {
        for (uint32_t y = 0; y < l->h; y++, at += l->w) {
            if (!slots_hold(r, slot, at, l->w,
                            value_at(t, l->x, l->y + y, l->c0 + c), t->pixel,
                            MIN(PLANE_C, l->c - c) * t->e, why)) {
                return false;
            }
        }
    }
    return true;
}

/*
 * A write of output tile @l, whose result lies from byte @from of the engine's
 * memory on: planes of a slot a pixel, or for values of 2 bytes two halves of
 * a plane in two banks. They have the first @room bytes
 */
static bool write_tile(Reader *r, const Layer *l, const Desc *d,
                       const Tile *t, int64_t from, uint32_t room)
{
    const Tensor *o = &l->out;
    Walk to = walk_start(&d->mem), eng = walk_start(&d->eng);
    uint32_t area = t->w * t->h;
    uint32_t c_end = o->plane ? ROUND_UP(t->c, PLANE_C) : t->c;
    int64_t end = (int64_t)DIV_ROUND_UP(t->c, PLANE_C) * area * SLOT;
    int64_t lo, hi;
    static const char why[] = "a write from another place in the engine";

    eng_reach(d, &lo, &hi);
    if (lo < 0 || hi > room) {
        return fail(r, "a write from past the engine's blocks");
    }
    if (!steps(r, piece_steps(d))) {
        return false;
    }
    for (uint32_t k = 0, n; k < d->bytes; k += n) {
        uint32_t half = 0;
        int64_t mem = to.at, at = eng.at - from;

        n = MIN(MIN(to.left, eng.left), d->bytes - k);
        walk_on(&to, n);
        walk_on(&eng, n);
        if (at >= end && o->e == 2) {
            at -= room / BLOCK / 2 * BLOCK;
            half = 1;
        }
        for (uint32_t i = 0, m; i < n; i += m, at += m) {
            uint32_t s = at / SLOT, b = at % SLOT, x, c;

            m = MIN(n - i, SLOT - b);
            if (at < 0 || at + m > end || b % o->e || m % o->e) {
                return fail(r, why);
            }
            x = s % area;
            c = s / area * PLANE_C + half * (SLOT / 2) + b / o->e;
            if (c + m / o->e > c_end ||
                mem + i != value_at(o, t->x + x % t->w, t->y + x / t->w,
                                    t->c0 + c)) {
                return fail(r, why);
            }
        }
        note_written(r, l->entry, mem, n);
    }
    return true;
}

/* Bytes of an output, runs of @a from @from on, that a layer writes once */
static bool output_runs(Reader *r, GArray *a, uint32_t from)
{
    uint64_t *run = (uint64_t *)a->data + from, bytes = 0;
    uint32_t n = a->len - from;

    if (!n) {
        return true;
    }
    for (uint32_t i = 0; i < n; i++) {
        bytes += (uint32_t)run[i] - (run[i] >> 32);
    }
    n = join_runs(run, n);
    for (uint32_t i = 0; i < n; i++) {
        bytes -= (uint32_t)run[i] - (run[i] >> 32);
    }
    g_array_set_size(a, from + n);
    return !bytes || fail(r, "a layer that writes a byte twice");
}

/* The operators */

/* The input is NV12: where it is, and its colours' conversion */
static bool conv_picture(Reader *r, Layer *l, GArray *tiles)
{
    Tile *tile = (Tile *)tiles->data;
    g_autofree Box *box = g_new(Box, tiles->len);
    uint32_t w = 0, h = 0;
    uint64_t end;

    for (unsigned i = 0; i < tiles->len; i++) {
        Tile *t = &tile[i];
        const Desc *d = t->d[0];
        uint32_t x, y, rows = 0;
        bool odd = false;
        int64_t chroma;

        /* only a picture's descriptor has a pitch */
        for (unsigned j = 0; j < t->nd; j++) {
            if (!t->d[j]->picture) {
                return fail(r, "a picture with other reads");
            }
        }
        x = d->mem.addr % d->pitch;
        y = d->mem.addr / d->pitch;
        t->x = x + d->skip_x;
        t->y = y + d->skip_y;
        chroma = d->mem.addr + d->chroma - y / 2 * d->pitch - x / 2 * 2;

        /* its rows, in order, in one piece or in two */
        if (t->nd > 2) {
            return fail(r, "a picture's tile");
        }
        for (unsigned j = 0; j < t->nd; j++) {
            const Desc *p = t->d[j];
            uint32_t py = p->mem.addr / d->pitch;

            if (p->pitch != d->pitch || p->mem.len != ROUND_UP(t->w, 2) ||
                p->mem.addr != d->mem.addr + rows * d->pitch ||
                p->skip_x != d->skip_x || (j && p->skip_y) ||
                p->mem.addr + p->chroma - py / 2 * d->pitch - x / 2 * 2 !=
                chroma) {
                return fail(r, "a picture's tile");
            }
            odd = odd || x % 2 || py % 2;
            rows += p->rows;
        }
        if (t->c != 3 || t->c0) {
            return fail(r, "a picture's channels");
        }
        if (rows != ROUND_UP(t->h, 2) || d->skip_x != t->w % 2 ||
            d->skip_y != t->h % 2) {
            return fail(r, "a picture's tile");
        }
        if (i && (l->pitch != d->pitch || l->chroma != chroma)) {
            return fail(r, "a picture of two pitches");
        }
        if (chroma < 0 || chroma > MAX_BYTES) {
            return fail(r, "the picture's chroma");
        }
        /* which pixels would then share a colour is not known */
        if (odd) {
            return fail(r, "a picture's read from an odd row or column on");
        }
        l->pitch = d->pitch;
        l->chroma = chroma;
        w = MAX(w, x + t->w);
        h = MAX(h, y + t->h);
        box[i] = (Box) {
            { x, y }, { x + ROUND_UP(t->w, 2), y + ROUND_UP(t->h, 2), 1 },
        };
    }
    w = ROUND_UP(w, 2);
    h = ROUND_UP(h, 2);
    end = MAX((uint64_t)(h - 1) * l->pitch + w,
              l->chroma + (uint64_t)(h / 2 - 1) * l->pitch + w);
    if (w > MAX_W || h > MAX_H || w > l->pitch || end > MAX_BYTES) {
        return fail(r, "the picture's size");
    }
    for (unsigned i = 0; i < tiles->len; i++) {
        /* one at an odd place reads a column or a row past the last */
        box[i].hi[0] = MIN(box[i].hi[0], w);
        box[i].hi[1] = MIN(box[i].hi[1], h);
    }
    if (!no_hole(r, box, tiles->len, (uint32_t[]) { w, h, 1 },
                 "a picture that is not all read", NULL)) {
        return false;
    }
    for (unsigned i = 0; i < COLOUR_WORDS; i++) {
        /* what picture_row() computes */
        static const uint32_t known[COLOUR_WORDS] = {
            0x80003b60, 0x22502000, 0x8ef88600, 0x4a7c2000, 0x32688000,
            0x26cc2000,
        };

        if (ldl_le_p(r->colour + i * 4) != known[i]) {
            return fail(r, "a colour conversion that is not known");
        }
    }
    if (l->c != 3) {
        return fail(r, "a picture's channels");
    }
    l->picture = true;
    l->w = w;
    l->h = h;
    r->net->picture_len = MAX(r->net->picture_len, end);
    return true;
}

/*
 * Count a layer's work of @cost multiplications, or what takes as long. Each
 * value that it loads or stores has a cost of its own beside them
 */
static bool add_work(Reader *r, const Layer *l, uint64_t cost)
{
    uint64_t out = (uint64_t)l->ow * l->oh * l->oc;
    uint64_t in = (uint64_t)l->w * l->h * l->c + (l->has_add ? out : 0);

    cost += (in + out) * VALUE_COST;
    r->work += cost;
    if (cost > MAX_LAYER_WORK || r->work > MAX_WORK) {
        return fail(r, "too much to compute");
    }
    return true;
}

/* Each weight is given once, in a slice that one load holds */
static bool conv_weights(Reader *r, Layer *l, GArray *slices)
{
    unsigned taps = l->kernel == K_1X1 ? 1 : 9;
    uint32_t outs = l->kernel == K_DEPTHWISE ? 1 : l->oc;
    uint32_t cs = ROUND_UP(l->c, VEC);
    uint64_t places = (uint64_t)l->ow * l->oh * outs * taps;
    uint64_t cost = places * cs, given = 0;     /* the run pads the channels */
    g_autofree uint8_t *seen = NULL;

    r->weights += (uint64_t)outs * cs * taps;
    if (r->weights > MAX_BYTES) {
        return fail(r, "too many weights");
    }
    r->net->mults += places * l->c;
    if (l->kernel == K_DEPTHWISE) {
        cost += (uint64_t)l->ow * l->oh * DEPTH_PLACE_COST;
    }
    if (!add_work(r, l, cost)) {
        return false;
    }
    if (!steps(r, (uint64_t)outs * l->c * 2)) {
        return false;
    }
    seen = g_malloc0((size_t)outs * l->c);
    for (unsigned i = 0; i < slices->len; i++) {
        const Slice *s = &g_array_index(slices, Slice, i);
        uint32_t no = l->kernel == K_DEPTHWISE ? 1 : s->co;

        if (!steps(r, (uint64_t)no * s->ci * taps)) {
            return false;
        }
        for (uint32_t o = 0; o < no; o++) {
            uint32_t at = l->kernel == K_DEPTHWISE ? 0 : s->o0 + o;

            for (uint32_t c = 0; c < s->ci; c++) {
                if (seen[(size_t)at * l->c + s->c0 + c]++) {
                    return fail(r, "a weight given twice");
                }
            }
        }
        given += (uint64_t)no * s->ci;
    }
    if (given != (uint64_t)outs * l->c) {
        return fail(r, "a weight not given");
    }
    return true;
}

/* A job of a convolution, as far as its tile goes */
typedef struct Job {
    uint32_t w, h, ow, oh;
    uint32_t c0, ci, o0, co;
    uint32_t place, size, to;   /* the input, its planes, the output */
    unsigned k;                 /* the kernel's code */
    bool left, right, top, bottom, last;
    bool reads;                 /* it has reads of its own */
    unsigned load;              /* the one of its weights */
    unsigned out;               /* the output tile */
} Job;

/* What the jobs of a convolution have in common, and its tiles */
typedef struct Conv {
    GArray *job;                /* Job */
    unsigned chain;             /* the first of those to the next last one */
    GArray *in, *add, *out;     /* Tile */
    GArray *slices;             /* Slice */
    GArray *loads;              /* Load */
    Group reads, adds, writes;
    bool open;                  /* the last of @out is not yet written */
    bool started, clamped, added;
    unsigned step;              /* of the ADD's three, the next */
    uint32_t c0;
    unsigned parts;             /* of the table */
    unsigned flags;             /* register 6, bits 30 and 29 */
    unsigned to;                /* where the ADD's reads go */
} Conv;

/*
 * The weights of a job's slice: the last load to its place in the weight
 * buffer has them all, and none after it has put others over a part of them.
 * The jobs of the other tiles name the slice again; it is the same one, so
 * it must be found where it was, and come from where it came
 */
static bool job_weights(Reader *r, const Layer *l, Conv *v, Slice *s)
{
    const Load *load = (const Load *)v->loads->data, *d;
    unsigned i, k = v->loads->len;

    for (i = 0; i < v->slices->len; i++) {
        const Slice *o = &g_array_index(v->slices, Slice, i);

        if (o->o0 == s->o0 && o->co == s->co && o->c0 == s->c0 &&
            o->ci == s->ci && o->block == s->block) {
            s->bytes = o->bytes;
            break;
        }
    }
    if (!s->bytes) {
        if (!steps(r, (uint64_t)s->co * s->ci * 9)) {
            return false;
        }
        s->bytes = sstar_ipu_slice_walk(l, s, NULL);
    }
    while (k-- > 0) {
        if (load[k].place < (uint64_t)s->place + s->bytes &&
            s->place < (uint64_t)load[k].place + load[k].len) {
            break;
        }
    }
    if (k == UINT_MAX) {
        return fail(r, "weights that were not loaded");
    }
    d = &load[k];
    if (s->place < d->place) {
        return fail(r, "weights with others loaded over them");
    }
    s->load = k;
    s->off = s->place - d->place;
    if (s->bytes > d->len - s->off) {
        return fail(r, "a weight slice past its load");
    }
    if (i < v->slices->len) {
        const Slice *o = &g_array_index(v->slices, Slice, i);

        if (o->place != s->place ||
            load[o->load].addr + o->off != d->addr + s->off) {
            return fail(r, "a slice met again with other weights");
        }
        return true;
    }
    if (v->slices->len == MAX_LAYER_LOADS || r->slices++ == MAX_LOADS) {
        return fail(r, "too many weight slices");
    }
    g_array_append_val(v->slices, *s);
    return true;
}

/*
 * A job names the size of its weights, in register 6 bits 19-0. They come in
 * blocks of some inputs by some outputs, and the last ones each way can be
 * smaller. The fields are the rows of 32 bytes, less 1, of a whole block, of
 * one of the last inputs, of the last of both, and of one of the last outputs
 */
static uint32_t block_rows(unsigned kernel, bool wide, uint32_t ci,
                           uint32_t co)
{
    /* the picture has 4 bytes a place, and twice the outputs */
    uint32_t bi = kernel == K_3X3 ? 8 : wide ? 32 : 16;
    uint32_t bo = kernel == K_3X3 ? (ci < 4 ? 8 : 4) : wide ? 8 : 16;
    uint32_t i[2] = { MIN(ci, bi), ci % bi }, o[2] = { MIN(co, bo), co % bo };
    uint32_t rows[4];

    if (kernel == K_DEPTHWISE) {
        o[0] = o[1] = 1;
    }
    for (int k = 0; k < 4; k++) {
        uint32_t ni = i[k == 1 || k == 2], no = o[k >= 2];

        rows[k] = !ni || !no ? 31 :
                  DIV_ROUND_UP((kernel == K_1X1 ? 1 : 9) * pow2ceil(ni) * no,
                               32) - 1;
    }
    return rows[0] | rows[1] << 5 | rows[2] << 10 | rows[3] << 15;
}

static bool conv_job(Reader *r, Layer *l, Conv *v, const Event *e)
{
    const uint32_t *f = e->r;
    unsigned k = extract32(f[0], 0, 2);
    unsigned kernel = k == 3 ? K_3X3 : k == 2 ? K_DEPTHWISE : K_1X1;
    uint32_t ci = extract32(f[0], 5, 7) + 1;
    uint32_t co = kernel == K_DEPTHWISE ? ci : extract32(f[0], 18, 6) + 1;
    uint32_t place = extract32(f[1], 14, 18) * 32;
    bool left = extract32(f[2], 16, 1), right = extract32(f[2], 20, 1);
    bool top = extract32(f[2], 24, 1), bottom = extract32(f[2], 28, 1);
    uint32_t w = extract32(f[3], 0, 11), h = extract32(f[3], 11, 10);
    unsigned stride = extract32(f[4], 10, 5);
    uint32_t o0 = extract32(f[6], 20, 8) * 8;
    bool last = extract32(e->u, 7, 1);
    uint32_t ow, oh;
    Job job;
    Slice s = {
        .o0 = o0, .co = co, .ci = ci, .place = place,
        .block = k & 1 ? 32 : 16,
        .first = kernel == K_3X3 && ci == 3,
    };

    if (v->job->len == MAX_LAYER_JOBS || r->jobs++ == MAX_JOBS) {
        return fail(r, "too many jobs");
    }
    if (!steps(r, (v->slices->len + v->loads->len) * 2)) {
        return false;
    }
    if (stride != 1 && stride != 2) {
        return fail(r, "a stride");
    }
    /*
     * The orders of the weights are known for these shapes only: a first
     * convolution of red, green and blue, and else whole groups of 4 outputs
     * and of 4 inputs
     */
    if (extract32(f[6], 0, 20) != block_rows(kernel, k & 1, ci, co)) {
        return fail(r, "a job's weights of another size");
    }
    if (kernel == K_3X3 && !s.first && co % 4) {
        return fail(r, "a 3x3 slice's outputs that are not groups of 4");
    }
    if (kernel == K_3X3 && !s.first && ci % 4) {
        return fail(r, "a 3x3 slice's inputs that are not groups of 4");
    }
    if (v->started && (l->kernel != kernel || l->stride != stride)) {
        return fail(r, "jobs of two kernels or strides");
    }
    if (kernel == K_1X1 && (left || right || top || bottom)) {
        return fail(r, "a 1x1 kernel with padding");
    }
    if (kernel == K_DEPTHWISE) {
        v->c0 = o0;
        if (ci > PLANE_C) {
            return fail(r, "a depthwise slice's channels");
        }
    }
    s.c0 = v->c0;
    if (!w || !h || h > MAX_H || o0 + co > MAX_C || s.c0 + ci > MAX_C) {
        return fail(r, "a job's size");
    }
    v->started = true;
    l->kernel = kernel;
    l->stride = stride;
    l->left |= left;
    l->right |= right;
    l->top |= top;
    l->bottom |= bottom;
    l->c = MAX(l->c, s.c0 + ci);
    l->oc = MAX(l->oc, o0 + co);

    if (!job_weights(r, l, v, &s)) {
        return false;
    }

    /* the output, without what the kernel needs around it */
    if (kernel == K_1X1) {
        ow = DIV_ROUND_UP(w, stride);
        oh = DIV_ROUND_UP(h, stride);
    } else {
        if (w + left + right < 3 || h + top + bottom < 3) {
            return fail(r, "a tile smaller than the kernel");
        }
        ow = (w + left + right - 3) / stride + 1;
        oh = (h + top + bottom - 3) / stride + 1;
    }
    job = (Job) {
        .w = w, .h = h, .ow = ow, .oh = oh,
        .c0 = s.c0, .ci = ci, .o0 = o0, .co = co,
        .place = extract32(f[1], 0, 14), .size = extract32(f[2], 0, 16),
        .to = extract32(f[5], 15, 17) * SLOT, .k = k,
        .left = left, .right = right, .top = top, .bottom = bottom,
        .last = last, .reads = v->reads.nd, .load = s.load,
    };
    /* a job says that it goes on with the sum of the one before */
    if (extract32(f[4], 30, 1) != (v->job->len > v->chain)) {
        return fail(r, "a job that says it is another slice of the sum");
    }
    if (v->job->len > v->chain) {
        const Job *p = &g_array_index(v->job, Job, v->job->len - 1);

        /* slices of the input that are summed up are of one output */
        if (p->o0 != o0 || p->co != co || p->ow != ow || p->oh != oh ||
            kernel == K_DEPTHWISE) {
            return fail(r, "a sum of slices of two outputs");
        }
    }
    if (!last && job.to) {
        return fail(r, "a job's place for its output");
    }
    if (v->job->len && extract32(f[6], 29, 2) != v->flags) {
        return fail(r, "jobs of a layer that differ in register 6");
    }
    v->flags = extract32(f[6], 29, 2);
    g_array_append_val(v->job, job);
    if (last) {
        int32_t lo = sextract32(f[7], 16, 16), hi = sextract32(f[7], 0, 16);
        Tile *t = v->open ? &g_array_index(v->out, Tile, v->out->len - 1) :
                  NULL;

        if (lo > hi || (v->clamped && (l->lo != lo || l->hi != hi))) {
            return fail(r, "a clamp");
        }
        v->clamped = true;
        l->lo = lo;
        l->hi = hi;
        if (t && t->c0 + t->c == o0 && t->w == ow && t->h == oh) {
            t->c += co;
        } else {
            Group none = { };

            if (v->open) {
                return fail(r, "an output tile that is not written");
            }
            if (!add_tile(r, v->out, &none, ow, oh, co, o0)) {
                return false;
            }
            v->open = true;
            v->writes.nd = 0;
        }
        for (; v->chain < v->job->len; v->chain++) {
            g_array_index(v->job, Job, v->chain).out = v->out->len - 1;
        }
    }
    if (v->reads.nd &&
        !add_tile(r, v->in, &v->reads, w, h, ci, s.c0)) {
        return false;
    }
    v->c0 = last ? 0 : v->c0 + ci;
    return true;
}

/*
 * A packet of an ADD, one of three a tile: the operand is brought to the
 * sum's scale, added to the convolution's result, and the sum is brought to
 * the output's scale
 */
static bool conv_add(Reader *r, Layer *l, Conv *v, const Event *e)
{
    const uint32_t *f = e->r;
    AddScale a = l->scale;
    unsigned step;

    switch (e->h & 0xffff) {
    case H_OPERAND_A:
    case H_OPERAND_B:
        step = 0;
        if (v->to != ((e->h & 0xffff) == H_OPERAND_A ? TO_OPERAND_A :
                                                       TO_OPERAND_B)) {
            return fail(r, port_why);
        }
        a.m0 = f[4];
        a.k0 = extract32(f[0], 19, 4);
        a.lo = sextract32(f[3], 16, 16);
        a.hi = sextract32(f[3], 0, 16);
        a.clamp = f[3];
        break;
    case H_SUM:
        step = 1;
        a.m1 = f[4] >> 16;
        a.m2 = f[4] & 0xffff;
        a.k1 = extract32(f[0], 19, 4);
        break;
    case H_RESULT:
        step = 2;
        a.m3 = f[4];
        a.k3 = extract32(f[0], 26, 5);
        break;
    default:
        return fail(r, "an operator that is not known");
    }
    if (step != v->step) {
        return fail(r, "an ADD without one of its steps");
    }
    /* wider ones are not known, and the products would not fit 64 bits */
    if (a.m0 > UINT16_MAX || a.m3 > UINT16_MAX || a.lo > a.hi) {
        return fail(r, "an ADD's scale");
    }
    if (v->added && memcmp(&a, &l->scale, sizeof(a))) {
        return fail(r, "an ADD of two scales");
    }
    l->scale = a;
    if (step == 0) {
        const Tile *t;

        if (!v->adds.nd || !v->open) {
            return fail(r, "an ADD without an operand or an output");
        }
        t = &g_array_index(v->out, Tile, v->out->len - 1);
        if (!add_tile(r, v->add, &v->adds, t->w, t->h, t->c, t->c0)) {
            return false;
        }
    }
    v->step = (step + 1) % 3;
    v->added |= !v->step;
    return true;
}

/*
 * The table goes to the engine in two parts, each of two runs of a value for
 * each output, the runs at a place of their own. How many bytes a run lacks to
 * whole slots stands above the place
 */
static bool table_place(const Event *e, unsigned part)
{
    const Desc *d = &e->d;
    uint32_t run = d->bytes / 2, place = part ? TABLE_PLACE : 0;
    uint32_t step = part ? 1024 : 2048;

    /* bit 12 says that the load ends in a part of 32 bytes, 11 of 16 */
    return extract32(e->r[0], 12, 1) == !!(d->bytes % 32) &&
           (d->bytes % 16 == 0 || extract32(e->r[0], 11, 1)) &&
           d->eng.n == 1 && d->eng.len == run && run <= step &&
           d->eng.step[0] == step &&
           d->eng.addr == (place | (-run % SLOT) << 20);
}

static bool conv_event(Reader *r, Layer *l, Conv *v, const Event *e)
{
    const Desc *d = &e->d;
    Tile *t;

    switch (e->kind) {
    case EV_READ:
        if (d->space == SP_SECTION0) {
            Load load = {
                .addr = d->mem.addr, .len = d->bytes, .place = e->r[2],
            };

            if (extract32(e->h, 16, 6) !=
                (d->table && !v->parts ? TO_INPUT : TO_WEIGHTS)) {
                return fail(r, port_why);
            }
            if (d->mem.n) {
                return fail(r, "a weight load in pieces");
            }
            if (!d->table) {
                if (extract32(e->r[0], 8, 2)) {
                    return fail(r, "a weight load in pieces for the engine");
                }
                /* a table's has more than the place from bit 20 on */
                if (load.place >> 20 || load.place % 32 || load.len % 32) {
                    return fail(r, "a weight load's place or length");
                }
                if (v->loads->len == MAX_LAYER_LOADS ||
                    r->loads++ == MAX_LOADS) {
                    return fail(r, "too many weight loads");
                }
                g_array_append_val(v->loads, load);
                return true;
            }
            if (v->parts == ARRAY_SIZE(l->table) || v->job->len ||
                !table_place(e, v->parts)) {
                return fail(r, "a convolution's table");
            }
            l->table[v->parts++] = load;
            return true;
        }
        switch (extract32(e->h, 16, 6)) {
        case TO_INPUT:
            return group_add(r, &v->reads, d, true);
        case TO_OPERAND_A:
        case TO_OPERAND_B:
            if (v->adds.nd && v->to != extract32(e->h, 16, 6)) {
                break;
            }
            v->to = extract32(e->h, 16, 6);
            return group_add(r, &v->adds, d, false);
        }
        return fail(r, port_why);
    case EV_ENGINE:
        return conv_job(r, l, v, e);
    case EV_UNIT:
        return conv_add(r, l, v, e);
    case EV_WRITE:
        if (!v->out->len || v->job->len > v->chain) {
            return fail(r, "a write before a job");
        }
        t = &g_array_index(v->out, Tile, v->out->len - 1);
        if (t->nd == MAX_PORTS || d->space != SP_VAR) {
            return fail(r, "a convolution's write");
        }
        if (extract32(e->h, 8, 4) != (v->added ? 2 : 15)) {
            return fail(r, port_why);
        }
        t->d[t->nd++] = d;
        v->open = false;
        return true;
    case EV_RECORD:
        return true;
    }
    g_assert_not_reached();
}

static bool conv_finish(Reader *r, Layer *l, Conv *v)
{
    unsigned grow, e;

    if (v->step) {
        return fail(r, "an ADD without one of its steps");
    }
    if (v->open || v->reads.nd || v->adds.nd || !v->clamped ||
        v->c0) {
        return fail(r, "a convolution that does not end");
    }
    if (v->in->len && g_array_index(v->in, Tile, 0).d[0]->picture) {
        if (!conv_picture(r, l, v->in)) {
            return false;
        }
    } else {
        for (unsigned i = 0; i < v->in->len; i++) {
            const Tile *t = &g_array_index(v->in, Tile, i);

            for (unsigned j = 0; j < t->nd; j++) {
                if (t->d[j]->picture) {
                    return fail(r, "a picture with other reads");
                }
            }
        }
        if (!find_tensor(r, v->in, true, true, 1, &l->in)) {
            return false;
        }
        if (l->in.c != l->c) {
            return fail(r, "a convolution's input");
        }
        l->w = l->in.w;
        l->h = l->in.h;
    }
    /*
     * 1 byte holds 0 to 255, so a wider clamp is of 2, if no ADD comes after
     * it. That a narrow one is of 1 is so in the streams seen
     */
    e = !v->add->len && (l->lo < 0 || l->hi > 255) ? 2 : 1;
    if (!find_tensor(r, v->out, false, false, e, &l->out)) {
        return false;
    }
    l->ow = l->out.w;
    l->oh = l->out.h;
    grow = l->kernel == K_1X1 ? 1 : 3;
    if (l->out.c != l->oc ||
        l->w + l->left + l->right < grow ||
        l->h + l->top + l->bottom < grow ||
        l->ow != (l->w + l->left + l->right - grow) / l->stride + 1 ||
        l->oh != (l->h + l->top + l->bottom - grow) / l->stride + 1) {
        return fail(r, "an output of another size than its input's");
    }
    if (l->kernel == K_DEPTHWISE && l->oc != l->c) {
        return fail(r, "a depthwise layer's channels");
    }
    if (v->add->len) {
        l->has_add = true;
        if (!find_tensor(r, v->add, true, false, 1, &l->add)) {
            return false;
        }
        if (l->add.w != l->ow || l->add.h != l->oh || l->add.c != l->oc ||
            l->lo < 0) {
            return fail(r, "an ADD's operand");
        }
    }
    for (unsigned i = 0; i < v->slices->len; i++) {
        if (g_array_index(v->slices, Slice, i).first != l->picture) {
            return fail(r, "a picture that no first convolution reads, or "
                        "one of another tensor");
        }
    }
    l->num_loads = v->loads->len;
    l->load = g_memdup2(v->loads->data, v->loads->len * sizeof(Load));
    if (!conv_weights(r, l, v->slices)) {
        return false;
    }
    l->num_slices = v->slices->len;
    l->slice = g_memdup2(v->slices->data, v->slices->len * sizeof(Slice));
    /* one read of the biases and the multipliers, one of the shifts */
    if (v->parts != 2 || l->table[0].len != l->oc * 4 ||
        l->table[1].len != l->oc * 2 ||
        l->table[1].addr != l->table[0].addr + l->table[0].len) {
        return fail(r, "a convolution's table");
    }
    return true;
}

/* The rows of the picture for job @j, one after the other in three banks */
static bool picture_holds(Reader *r, const Job *j, const Tile *t)
{
    uint32_t bank = r->in_mem / BLOCK / 3 * BLOCK;
    uint32_t len = j->w * 4, y = j->top;
    static const char why[] = "a picture's place in the engine";

    if (j->size != ROUND_UP(DIV_ROUND_UP(len, SLOT), 2) *
                   DIV_ROUND_UP(j->h + j->top, 3)) {
        return fail(r, "the size of a job's plane");
    }
    for (unsigned i = 0; i < t->nd; i++) {
        const Desc *d = t->d[i];
        uint32_t rows = d->rows - d->skip_y, left;

        if (!steps(r, rows)) {
            return false;
        }
        for (uint32_t k = 0; k < rows; k++, y++) {
            uint32_t at = j->place * SLOT + y / 3 * ROUND_UP(len, SLOT);

            if (d->eng.len != len ||
                side_at(&d->eng, k * len, &left) != at + y % 3 * bank ||
                at + len > bank) {
                return fail(r, why);
            }
        }
    }
    return true;
}

/*
 * The engine's memory holds the input of job @j from pixel @x0, @y0 on. A 1x1
 * kernel has planes of a slot a pixel, one after the other; if it takes 32
 * channels at a time, every other plane is in a second bank. A kernel of 3
 * rows has three banks: each row, those of the padding counted too, is in the
 * bank after that of the row before, and the lines there are of an even number
 * of slots
 */
static bool job_holds(Reader *r, const Layer *l, const Job *j, uint32_t x0,
                      uint32_t y0)
{
    bool rows = j->k & 2;
    uint32_t line = rows ? ROUND_UP(j->w, 2) : j->w;
    uint32_t size = line * (rows ? DIV_ROUND_UP(j->h + j->top, 3) : j->h);
    unsigned planes = rows ? 1 : (j->k & 1) + 1;    /* side by side in banks */
    uint32_t bank = r->in_mem / BLOCK / (rows ? 3 : 2) * BLOCK;

    if (j->size != size) {
        return fail(r, "the size of a job's plane");
    }
    if (!steps(r, (uint64_t)DIV_ROUND_UP(j->ci, PLANE_C) * j->h * j->w)) {
        return false;
    }
    for (uint32_t p = 0; p * PLANE_C < j->ci; p++) {
        uint32_t len = MIN(PLANE_C, j->ci - p * PLANE_C);

        for (uint32_t y = 0; y < j->h; y++) {
            uint32_t b = rows ? (y + j->top) % 3 : p % planes;
            uint64_t i = j->place * (rows ? 2 : 1) + p / planes * size +
                         (rows ? (y + j->top) / 3 : y) * line;
            int64_t at = value_at(&l->in, x0, y0 + y, j->c0 + p * PLANE_C);

            if (!slots_hold(r, r->slot, i + b * bank / SLOT, j->w, at,
                            l->in.pixel, len,
                            "a job whose input is not in the engine")) {
                return false;
            }
        }
    }
    return true;
}

/*
 * The input of job @j belongs to its output tile @o, and is there. A padding
 * flag stands for a tile at that edge of the picture, and only there
 */
static bool job_tile(Reader *r, const Layer *l, const Job *j, const Tile *o,
                     const Tile *own)
{
    uint32_t grow = j->k & 2 ? 3 : 1;
    int64_t x = (int64_t)o->x * l->stride - l->left;
    int64_t y = (int64_t)o->y * l->stride - l->top;
    int64_t x_end = x + (j->ow - 1) * l->stride + grow;
    int64_t y_end = y + (j->oh - 1) * l->stride + grow;

    if (j->left != (x < 0) || j->right != (x_end > l->w) ||
        j->top != (y < 0) || j->bottom != (y_end > l->h)) {
        return fail(r, "a job's padding that is not that of its place");
    }
    x = MAX(x, 0);
    y = MAX(y, 0);
    if (j->w != MIN(x_end, l->w) - x || j->h != MIN(y_end, l->h) - y) {
        return fail(r, "a job of more than its output needs");
    }
    if (!l->picture) {
        return job_holds(r, l, j, x, y);
    }
    if (!own || own->x != x || own->y != y) {
        return fail(r, "a job of another part of the picture");
    }
    return picture_holds(r, j, own);
}

/*
 * A step of an ADD, for the 8 channels of tile @o from 8 * @n on: the operand
 * is there, from the start on, and the convolution's result, of 2 bytes a
 * value, from where the job puts it
 */
static bool add_place(Reader *r, const Layer *l, const Event *e, const Job *j,
                      const Tile *o, unsigned n)
{
    const uint32_t *f = e->r;
    uint32_t r1 = 0, r2 = 0;

    switch (e->h & 0xffff) {
    case H_SUM:
        r1 = (j->to + n * ADD_BANK) << 10;
        if (extract32(e->h, 17, 1) != !!j->to) {
            return fail(r, "a sum's packet that is not of its place");
        }
        /*
         * The results' second 8 channels begin with the second half of the
         * blocks. That is where the sum looks for them if there are four
         */
        if (j->to + n * ADD_BANK + o->w * o->h * SLOT > r->out_mem ||
            (n && r->out_mem != 2 * ADD_BANK)) {
            return fail(r, blocks_why);
        }
        break;
    case H_RESULT:
        r2 = n << 28;
        break;
    default:
        r2 = n << 27;
        if (!planes_hold(r, r->slot + SLOTS, 0, &l->add, o,
                         "an ADD whose operand is not in the engine")) {
            return false;
        }
    }
    if (n > 1 || extract32(f[0], 0, 9) != o->w * o->h || f[1] != r1 ||
        f[2] != r2) {
        return fail(r, "the place or the size of an ADD's step");
    }
    return true;
}

/* The output of job @j, a slice of tile @o, whose first job is @first */
static bool job_result(Reader *r, const Layer *l, const Job *j, const Tile *o,
                       const Job *first)
{
    uint32_t c = j->o0 - o->c0;

    if (l->kernel != K_DEPTHWISE && j->c0 + j->ci != l->c) {
        return fail(r, "a sum of slices that are not all of the input");
    }
    if (c && (c % PLANE_C || l->has_add || l->out.e != 1)) {
        return fail(r, "an output tile of slices that is not known");
    }
    return j->to == first->to + c * o->w * o->h ? true :
           fail(r, "a job's place for its output");
}

/*
 * The lists of blocks have as many as the banks of job @j need: three for a
 * kernel of 3 rows, two for more than one plane at a time, and two for
 * results of 2 bytes a value with more than 8 channels
 */
static bool job_blocks(Reader *r, const Layer *l, const Job *j)
{
    unsigned banks = j->k & 2 ? 3 : j->k & 1 && j->ci > PLANE_C ? 2 : 1;

    return !(r->in_mem / BLOCK % banks) &&
           (l->out.e == 1 || j->co <= SLOT / 2 || !(r->out_mem / BLOCK % 2)) ?
           true : fail(r, blocks_why);
}

/* The tiles of a convolution, each with its job's input and output */
static bool conv_tiles(Reader *r, const Layer *l, const Conv *v)
{
    const Job *j = (const Job *)v->job->data, *first = NULL;
    const Tile *in = (const Tile *)v->in->data, *o = NULL;
    unsigned adds = 0;
    bool ok = start_tiles(r);

    for (unsigned i = 0; i < r->event->len && ok; i++) {
        const Event *e = &g_array_index(r->event, Event, i);

        r->turn += e->kind == EV_ENGINE || e->kind == EV_UNIT;
        switch (e->kind) {
        case EV_READ:
            if (e->d.space == SP_VAR) {
                bool add = extract32(e->h, 16, 6) != TO_INPUT;

                ok = fill_slots(r, l, &e->d, r->slot + (add ? SLOTS : 0),
                                add ? ENGINE_MEM : r->in_mem);
            }
            break;
        case EV_ENGINE:
            o = &g_array_index(v->out, Tile, j->out);
            ok = job_blocks(r, l, j) &&
                 job_tile(r, l, j, o, j->reads ? in++ : NULL);
            if (ok && j->last) {
                if (!first || first->out != j->out) {
                    first = j;
                    adds = 0;
                }
                ok = job_result(r, l, j, o, first);
            }
            j++;
            break;
        case EV_UNIT:
            ok = add_place(r, l, e, first, o, adds++ / 3);
            break;
        case EV_WRITE:
            if (l->has_add && adds != DIV_ROUND_UP(o->c, 8) * 3) {
                ok = fail(r, "an ADD without some of its channels");
            }
            ok = ok && write_tile(r, l, &e->d, o, l->has_add ? 0 : first->to,
                                  r->out_mem);
            break;
        }
    }
    return ok;
}

/*
 * The engine's memories for weights, tiles and results are filled in turns,
 * so that a load can run while a job works on the other half. A bit of what
 * is loaded, read and written says which half it is, and the job that uses it
 * says the same. It is 0 for the first turn and for what is at place 0, and
 * else changes with every turn. Two more bits of a port tell a tile of the
 * convolution's from an operand, and one that a kernel of three goes over
 */
static bool conv_halves(Reader *r, const Layer *l, const Conv *v)
{
    const Job *j = (const Job *)v->job->data, *first = NULL;
    bool rows = l->kernel != K_1X1 && !l->picture;
    uint8_t load[MAX_LAYER_LOADS], tile[1 << 14] = { };
    bool weights = false, input = false, result = false, open = false;
    bool turn = false;
    unsigned loads = 0;

    if (v->flags != (l->has_add || l->out.e == 2 ? 3 : 0)) {
        return fail(r, "a job's results of another width");
    }
    for (unsigned i = 0; i < r->event->len; i++) {
        const Event *e = &g_array_index(r->event, Event, i);
        bool half = extract32(e->h, e->kind == EV_WRITE ? 12 : 22, 1);
        unsigned mode = e->r[0] & 0x11, want = 0;

        switch (e->kind) {
        case EV_READ:
            if (e->d.space == SP_SECTION0) {
                if (!e->d.table) {
                    weights = loads && e->r[2] && !weights;
                    load[loads++] = weights;
                }
                if (half != (weights && !e->d.table)) {
                    return fail(r, port_why);
                }
                continue;
            }
            if (extract32(e->h, 16, 6) == TO_INPUT) {
                if (!open) {
                    input = turn && j->place && !input;
                    turn = true;
                    tile[j->place] = input;
                    open = true;
                }
                want = rows << 4 | 1;
            }
            if (half != (want && input) || mode != want) {
                return fail(r, port_why);
            }
            break;
        case EV_ENGINE:
            if (j->last) {
                first = first && first->out == j->out ? first : j;
                result = first->to;
            }
            if (extract32(e->u, 17, 1) != load[j->load] ||
                extract32(e->u, 12, 1) != tile[j->place] ||
                extract32(e->u, 22, 1) != result) {
                return fail(r, "a job of another half of the engine");
            }
            open = false;
            j++;
            break;
        case EV_WRITE:
            if (half != (result && !l->has_add) || mode != !l->has_add) {
                return fail(r, port_why);
            }
            break;
        }
    }
    return true;
}

static bool read_conv(Reader *r, Layer *l)
{
    Conv v = {
        .job = g_array_new(false, true, sizeof(Job)),
        .in = tiles_new(), .add = tiles_new(), .out = tiles_new(),
        .slices = g_array_new(false, false, sizeof(Slice)),
        .loads = g_array_new(false, false, sizeof(Load)),
    };
    bool ok = true;

    if (!r->in_mem || !r->out_mem || r->in_mem > ENGINE_MEM ||
        r->out_mem > ENGINE_MEM) {
        fail(r, blocks_why);
        ok = false;
    }
    l->op = OP_CONV;
    for (unsigned i = 0; i < r->event->len && ok; i++) {
        ok = conv_event(r, l, &v, &g_array_index(r->event, Event, i));
    }
    ok = ok && conv_finish(r, l, &v) && layer_pages(r, l) &&
         conv_tiles(r, l, &v) && conv_halves(r, l, &v);
    g_array_unref(v.job);
    g_array_unref(v.in);
    g_array_unref(v.add);
    g_array_unref(v.out);
    g_array_unref(v.slices);
    g_array_unref(v.loads);
    return ok;
}

/* The channels of a tile of one byte a value, from its bytes */
static bool tile_channels(Reader *r, Tile *t)
{
    uint64_t area = (uint64_t)t->w * t->h;

    if (!tile_runs(r, t, 1)) {
        return false;
    }
    if (t->part[0].bytes % area ||
        t->part[0].bytes / area > MAX_C - t->c0) {
        return fail(r, "a tile's channels");
    }
    t->c = t->part[0].bytes / area;
    return true;
}

/*
 * Whether two packets of the resize unit name the same tile: there is one a
 * tile, or one a plane, and then they differ in the plane's place in the
 * engine's memory (register 4)
 */
static bool same_unit(const Event *a, const Event *b)
{
    return a->r[2] == b->r[2] && a->r[3] == b->r[3] && a->r[6] == b->r[6];
}

/*
 * Reads, the unit with @units packets, writes: a tile of the input and one
 * of the output
 */
static bool pool_group(Reader *r, Layer *l, const Event *unit,
                       unsigned units, Group *rd, Group *wr, GArray *in,
                       GArray *out)
{
    const uint32_t *f = unit->r;
    uint32_t c0 = 0;
    uint32_t h = f[4] >> 16, w = f[4] & 0xffff;
    uint32_t oh = h, ow = w;

    if (!rd->nd || !wr->nd) {
        return fail(r, "a tile without its reads or writes");
    }
    if (l->op == OP_POOL) {
        uint8_t kh = f[5] >> 24, kw = f[5] >> 16;
        uint8_t pad[4] = { f[7], f[7] >> 8, f[7] >> 16, f[7] >> 24 };

        /* a pool's tiles follow each other in channels */
        if (in->len) {
            const Tile *t = &g_array_index(in, Tile, in->len - 1);

            c0 = t->c0 + t->c;
        }
        if (f[6] >> 24 != 1 || extract32(f[6], 16, 8) != 1) {
            return fail(r, "a pool's stride");
        }
        if (!kw || !kh || kw > MAX_POOL || kh > MAX_POOL ||
            pad[0] >= kw || pad[1] >= kw || pad[2] >= kh || pad[3] >= kh) {
            return fail(r, "a pool's kernel");
        }
        if (in->len && (l->kw != kw || l->kh != kh || l->left != pad[0] ||
                        l->right != pad[1] || l->top != pad[2] ||
                        l->bottom != pad[3])) {
            return fail(r, "a pool of two kernels");
        }
        l->kw = kw;
        l->kh = kh;
        l->left = pad[0];
        l->right = pad[1];
        l->top = pad[2];
        l->bottom = pad[3];
    } else {
        oh = f[2] >> 16;
        ow = f[2] & 0xffff;
        h = f[3] >> 16;
        w = f[3] & 0xffff;
        if (f[6] != RESIZE_STEP) {
            return fail(r, "a resize of another kind");
        }
    }
    if (!add_tile(r, in, rd, w, h, 1, c0) ||
        !add_tile(r, out, wr, ow, oh, 1, c0) ||
        !tile_channels(r, &g_array_index(in, Tile, in->len - 1)) ||
        !tile_channels(r, &g_array_index(out, Tile, out->len - 1))) {
        return false;
    }
    /* a resize's packet says how many planes it does */
    if (l->op == OP_POOL ? units != 1 :
        units * (f[7] >> 18) !=
        DIV_ROUND_UP(g_array_index(in, Tile, in->len - 1).c, PLANE_C)) {
        return fail(r, "packets of a unit that are not one a plane");
    }
    return true;
}

static bool pool_finish(Reader *r, Layer *l, GArray *in, GArray *out)
{
    if (!find_tensor(r, in, true, false, 1, &l->in) ||
        !find_tensor(r, out, false, false, 1, &l->out)) {
        return false;
    }
    l->w = l->in.w;
    l->h = l->in.h;
    l->c = l->oc = l->in.c;
    l->ow = l->out.w;
    l->oh = l->out.h;
    if (l->out.c != l->c) {
        return fail(r, "a pool's or a resize's channels");
    }
    if (l->op == OP_RESIZE) {
        return l->oh != l->h * 2 || l->ow != l->w * 2 ?
               fail(r, "a resize by other than 2") :
               add_work(r, l, 0);
    }
    if (l->w + l->left + l->right + 1 != l->ow + l->kw ||
        l->h + l->top + l->bottom + 1 != l->oh + l->kh) {
        return fail(r, "a pool's output size");
    }
    return add_work(r, l, (uint64_t)l->ow * l->oh * l->kw * l->kh *
                          (l->c * POOL_COST + POOL_PLACE_COST));
}

/* A pool's packet has the size of its tile, all of the picture, over again */
static bool pool_place(Reader *r, const Layer *l, const Event *e,
                       const Tile *in, const Tile *out)
{
    const uint32_t *f = e->r;
    bool one = (e->h & 0xffff) == H_POOL_A;     /* the older compiler's */

    if (in->w != l->w || in->h != l->h || out->w != l->ow ||
        out->h != l->oh || (one && in->c > PLANE_C)) {
        return fail(r, "a pool's tile that is not known");
    }
    /* which of two sides the fields take is not known */
    if (l->left != l->right || l->top != l->bottom) {
        return fail(r, "a pool with uneven padding");
    }
    if (f[1] != (one ? 0 : in->w) ||
        f[3] != ((in->h - 1 - l->top) << 16 | in->w * in->h) ||
        extract32(f[5], 0, 16) != in->w - 1 - l->left ||
        extract32(f[6], 0, 16) != (in->h << 8 | in->w)) {
        return fail(r, "a pool's fields of its tile's size");
    }
    return planes_hold(r, r->slot, 0, &l->in, in,
                       "a pool whose input is not in the engine");
}

/*
 * Packet @n of a resize's tile. The older compiler has one for each plane, the
 * other one a tile. A tile's first column is one of two that are the same
 * input's; the tile has one input column more than it needs, if there is one
 */
static bool resize_place(Reader *r, const Layer *l, const Event *e,
                         const Tile *in, const Tile *out, unsigned n)
{
    const uint32_t *f = e->r;
    unsigned code = e->h & 0xffff;
    bool planes = code == H_RESIZE_B ||
                  (code == H_RESIZE_A && !extract32(e->h, 18, 1));
    uint32_t count = planes ? 1 : DIV_ROUND_UP(in->c, PLANE_C);
    uint32_t form = code == H_RESIZE_B ? 0x3a79e : planes ? 0x2279e : 0x3279e;
    uint32_t area = in->w * in->h, x = out->x / 2;
    uint32_t x_end = DIV_ROUND_UP(out->x + out->w, 2) + 1;
    uint32_t place = planes ? (n * out->w * out->h) << 16 | n * area : f[4];

    if (in->x != x || in->x + in->w != MIN(x_end, l->w) ||
        in->h != l->h || out->h != l->oh) {
        return fail(r, "a resize of another tile's input");
    }
    if (f[0] != out->x % 2 * RESIZE_STEP || f[4] != place ||
        f[7] != (count << 18 | form) || f[8] != (count > 1 ? area : 0) ||
        (!planes && n)) {
        return fail(r, "a resize's fields of its tile's size and place");
    }
    return n ? true :
           planes_hold(r, r->slot, extract32(place, 0, 16), &l->in, in,
                       "a resize whose input is not in the engine");
}

/* The tiles of a pool or a resize: reads, its unit's packets, and writes */
static bool pool_tiles(Reader *r, const Layer *l, const Tile *in,
                       const Tile *out)
{
    unsigned units = 0;
    uint32_t from = 0;
    bool wrote = false, ok = start_tiles(r);

    for (unsigned i = 0; i < r->event->len && ok; i++) {
        const Event *e = &g_array_index(r->event, Event, i);

        if (e->kind == EV_RECORD) {
            continue;
        }
        r->turn += e->kind == EV_UNIT;
        if (wrote && e->kind != EV_WRITE) {
            wrote = false;
            units = 0;
            in++;
            out++;
        }
        if (e->kind == EV_READ) {
            ok = fill_slots(r, l, &e->d, r->slot, ENGINE_MEM);
        } else if (e->kind == EV_WRITE) {
            ok = write_tile(r, l, &e->d, out, from, ENGINE_MEM);
            wrote = true;
        } else if (l->op == OP_POOL) {
            ok = pool_place(r, l, e, in, out);
        } else {
            from = units ? from : (e->r[4] >> 16) * SLOT;
            ok = resize_place(r, l, e, in, out, units++);
        }
    }
    return ok;
}

static bool read_pool(Reader *r, Layer *l, Op op)
{
    GArray *in = tiles_new(), *out = tiles_new();
    const Event *unit = NULL;
    Group rd = { }, wr = { };
    unsigned units = 0;
    bool ok = true;

    l->op = op;
    for (unsigned i = 0; i < r->event->len && ok; i++) {
        const Event *e = &g_array_index(r->event, Event, i);

        if (e->kind == EV_RECORD) {
            continue;
        }
        if (wr.nd && e->kind != EV_WRITE) {
            ok = pool_group(r, l, unit, units, &rd, &wr, in, out);
            unit = NULL;
            units = 0;
        }
        if (!ok) {
            break;
        }
        if (e->kind == EV_UNIT) {
            ok = !unit || same_unit(unit, e) ||
                 fail(r, "a tile of two shapes");
            unit = e;
            units++;
        } else if (e->kind == EV_READ) {
            ok = unit ? fail(r, "a read after its unit") :
                 group_add(r, &rd, &e->d, false);
        } else {
            ok = unit ? group_add(r, &wr, &e->d, false) :
                 fail(r, "a write before its unit");
        }
    }
    if (ok) {
        ok = unit ? pool_group(r, l, unit, units, &rd, &wr, in, out) :
             fail(r, "a tile without its unit");
    }
    ok = ok && pool_finish(r, l, in, out) && layer_pages(r, l) &&
         pool_tiles(r, l, (const Tile *)in->data, (const Tile *)out->data);
    g_array_unref(in);
    g_array_unref(out);
    return ok;
}

static bool read_copy(Reader *r, Layer *l)
{
    uint64_t copy = 0;
    uint32_t had[SSTAR_IPU_OUTPUTS];

    for (unsigned o = 0; o < SSTAR_IPU_OUTPUTS; o++) {
        had[o] = r->net->output_ranges[o]->len;
    }
    l->op = OP_COPY;
    r->copy_steps += r->event->len;
    if (r->copy_steps > MAX_COPY_STEPS) {
        return fail(r, "too many copies");
    }
    l->step = g_new0(Step, r->event->len);
    for (unsigned i = 0; i < r->event->len; i++) {
        const Event *e = &g_array_index(r->event, Event, i);
        const Desc *d = &e->d;
        int64_t lo, hi;
        Step *s;

        if (e->kind == EV_RECORD) {
            continue;
        }
        s = &l->step[l->num_steps++];
        if (e->kind == EV_UNIT) {
            s->kind = ST_TURN;
            copy += ENGINE_MEM;
            continue;
        }
        if (d->space == SP_SECTION0 || d->space == SP_PICTURE) {
            return fail(r, "a copy of the model or the picture");
        }
        s->kind = e->kind == EV_READ ? ST_READ : ST_WRITE;
        s->d = *d;
        copy += d->bytes;
        eng_reach(&s->d, &lo, &hi);
        if (lo < 0 || hi > (d->scratch ? SCRATCH_MEM : ENGINE_MEM)) {
            return fail(r, "a copy past the engine's memory");
        }
        if (d->space == SP_OUTPUT) {
            GArray *a = r->net->output_ranges[d->output];
            uint32_t runs = num_runs(d);

            g_array_set_size(a, a->len + runs);
            put_runs(&g_array_index(a, uint64_t, a->len - runs), d, 0,
                     d->bytes);
            if (!steps(r, (uint64_t)runs * RUN_STEPS)) {
                return false;
            }
        }
    }
    r->copy += copy;
    if (copy > MAX_LAYER_COPY || r->copy > MAX_COPY) {
        return fail(r, "too many bytes copied");
    }
    for (unsigned o = 0; o < SSTAR_IPU_OUTPUTS; o++) {
        if (!output_runs(r, r->net->output_ranges[o], had[o])) {
            return false;
        }
    }
    return layer_pages(r, l);
}

static void layer_free(void *p)
{
    Layer *l = p;

    g_free(l->load);
    g_free(l->slice);
    g_free(l->pages);
    g_free(l->weight);
    g_free(l->bias);
    g_free(l->mult);
    g_free(l->s1);
    g_free(l->s2);
    g_free(l->step);
}

/*
 * Where the reads of a unit's packet @h go, and what its writes have as a
 * code in bits 11-8 of their first words, as a mask
 */
static uint32_t unit_codes(uint32_t h, unsigned *to)
{
    switch (h & 0xffff) {
    case H_POOL_A:
        *to = TO_POOL;
        return 1 << 0;
    case H_POOL_B:
        *to = TO_INPUT;
        return 1 << 15;
    case H_RESIZE_A:
        *to = TO_WEIGHTS;
        return 1 << (14 + extract32(h, 18, 1));
    case H_RESIZE_B:
        *to = TO_RESIZE;
        return 1 << 15;
    case H_RESIZE_C:
        *to = TO_WEIGHTS;
        return 1 << 15;
    case H_TURN_A:
        *to = TO_COPY(0);
        return 1 << 0;
    default:
        *to = TO_COPY(1);
        return 1 << 1;
    }
}

/*
 * The ports of a layer that is no convolution name the places that go with
 * its unit's packets. A @copy without one has the number of the reads' place
 * in the write, or a 4 if that comes from the scratch memory; reads to two
 * places before a write are not known. A bit says which half of the engine's
 * memory it is: a @resize's tiles take them in turn, a copy names the first
 * for what begins at place 0
 */
static bool port_codes(Reader *r, bool copy, bool pool, bool resize)
{
    unsigned place = 0, want, tiles = 0;
    uint32_t codes = 0, first = 0;
    bool ok = true;

    for (unsigned i = 0; i < r->event->len && ok; i++) {
        const Event *e = &g_array_index(r->event, Event, i);
        unsigned to = extract32(e->h, 16, 6), mode = e->r[0] & 0x11;
        bool half = copy ? e->r[2] : resize && !(tiles % 2);

        if (e->kind == EV_READ) {
            if (copy) {
                ok = to % 4 == 1 && to <= TO_COPY(3) &&
                     (!place || place == to);
                place = to;
                codes = 1 << to / 4 | 1 << 4;
            } else {
                ok = !place || place == to;
                tiles += !place;
                half = resize && !(tiles % 2);
                place = to;
            }
            ok = ok && mode == (pool || resize) &&
                 extract32(e->h, 22, 1) == half;
        } else if (e->kind == EV_UNIT) {
            codes = unit_codes(e->h, &want);
            ok = place == want;
            if ((e->h & 0xffff) == H_RESIZE_A) {
                ok = ok && (!first || first == codes);
                first = codes;
            }
        } else if (e->kind == EV_WRITE) {
            ok = codes >> extract32(e->h, 8, 4) & 1 && mode == resize &&
                 extract32(e->h, 12, 1) == half;
            place = 0;
        }
    }
    return ok || fail(r, port_why);
}

/*
 * The events of a layer are all there: which operator they are. The codes of
 * the writes are those that this operator's have in the known streams; 4 is
 * a write out of the scratch memory
 */
static bool end_layer(Reader *r)
{
    Layer *l;
    bool engine = false, ports = false, none = true, ok = true;
    unsigned turns = 0, pools = 0, resizes = 0, others = 0;

    for (unsigned i = 0; i < r->event->len; i++) {
        const Event *e = &g_array_index(r->event, Event, i);

        if (e->kind == EV_RECORD) {
            continue;
        }
        none = false;
        if (e->kind == EV_ENGINE) {
            engine = true;
        } else if (e->kind != EV_UNIT) {
            ports = true;
        } else {
            switch (e->h & 0xffff) {
            case H_TURN_A:
            case H_TURN_B:
                turns++;
                break;
            case H_RESIZE_A:
            case H_RESIZE_B:
            case H_RESIZE_C:
                resizes++;
                break;
            case H_POOL_A:
            case H_POOL_B:
                pools++;
                break;
            default:
                others++;
            }
        }
    }
    r->wrote[r->index][0] = INT64_MAX;
    r->wrote[r->index][1] = 0;
    r->used.len = 0;
    r->put.len = 0;
    if (none) {
        for (unsigned i = 0; i < r->event->len && ok; i++) {
            ok = take_record(r);
        }
        g_array_set_size(r->event, 0);
        return ok;
    }
    g_array_set_size(r->layer, r->layer->len + 1);
    l = &g_array_index(r->layer, Layer, r->layer->len - 1);
    l->index = r->index;
    if (engine) {
        ok = read_conv(r, l);
    } else if (others || !ports || !!turns + !!pools + !!resizes > 1) {
        ok = fail(r, "an operator that is not known");
    } else {
        ok = port_codes(r, !turns && !pools && !resizes, pools, resizes) &&
             (pools ? read_pool(r, l, OP_POOL) :
              resizes ? read_pool(r, l, OP_RESIZE) : read_copy(r, l));
    }
    g_array_set_size(r->event, 0);
    return ok;
}

/* The packets */

#define EVENT_STEPS         64          /* to keep one, and look at it later */

/* A word that is @value but for the bits @any, which are not looked at here */
typedef struct Field {
    uint32_t any, value;
} Field;

#define ANY                 { UINT32_MAX, 0 }
#define NUM_FIELDS          9
#define H_ANY               0x07800000  /* the count of a packet's words */
#define UNIT_ANY            0x07c21080  /* of the engine's second word */
#define UNIT_WORD           0x803d0d0c

/* The registers as all known streams have them; those left out are 0 */
static const Field engine_form[ENGINE_REGS] = {
    { 0x00fc0fe7, 0x00000008 }, ANY, { 0x1111ffff },
    { 0x001fffff, 0x00200000 }, { 0x400ffc00, 0x02100001 },
    { 0xffff8000 }, { 0x6fffffff, 0x10000000 }, ANY,
};

/*
 * How many registers a unit's packets may name. What others left in the rest
 * is not its own, nor in those here that no packet of a transpose names
 */
static const struct {
    uint32_t h, any;            /* the first word */
    unsigned regs;
    Field reg[NUM_FIELDS];
} unit_form[] = {
    { 0x80080000 | H_RESULT, 0, ADD_REGS, {
        { 0x7c0001ff, 0x00030000 }, { }, { 0x10000000 }, { }, ANY,
    } },
    { 0x800c0000 | H_OPERAND_A, 0, ADD_REGS, {
        { 0x007801ff, 0x02040000 }, { }, { 0x08000000 }, ANY, ANY,
    } },
    { 0x800c0000 | H_OPERAND_B, 0, ADD_REGS, {
        { 0x007801ff, 0x02040000 }, { }, { 0x08000000 }, ANY, ANY,
    } },
    { 0x80010000 | H_SUM, 0x00020000, ADD_REGS, {
        { 0x007801ff, 0x02070000 }, { 0x01800000 }, { }, { }, ANY,
    } },
    { 0x80000000 | H_POOL_A, 0, POOL_REGS, {
        [2] = { 0, 0x00004000 }, [3 ... 7] = ANY,
    } },
    { 0x803c0000 | H_POOL_B, 0, POOL_REGS, {
        [0] = { 0, 0x00020000 }, [1] = ANY, [2] = { 0, 0x00014000 },
        [3 ... 7] = ANY,
    } },
    { 0x80380000 | H_RESIZE_A, 0x00040000, NUM_FIELDS, {
        [0] = ANY, [2 ... 4] = ANY, [5 ... 6] = { 0, RESIZE_STEP },
        [7 ... 8] = ANY,
    } },
    { 0x807c0000 | H_RESIZE_B, 0, NUM_FIELDS, {
        [0] = ANY, [2 ... 4] = ANY, [5 ... 6] = { 0, RESIZE_STEP },
        [7 ... 8] = ANY,
    } },
    { 0x807c0000 | H_RESIZE_C, 0, NUM_FIELDS, {
        [0] = ANY, [2 ... 4] = ANY, [5 ... 6] = { 0, RESIZE_STEP },
        [7 ... 8] = ANY,
    } },
    { 0x80000000 | H_TURN_A, 0, POOL_REGS, {
        [0] = { 0, 0x00610000 }, [1] = ANY, [2] = { 0xffff0000 },
        [3 ... 7] = ANY,
    } },
    { 0x80040000 | H_TURN_B, 0, POOL_REGS, {
        [0] = { 0, 0x00610000 }, [1] = ANY, [2] = { 0xffff0000 },
        [3 ... 7] = ANY,
    } },
};

static bool field_is(uint32_t word, Field f)
{
    return (word & ~f.any) == f.value;
}

static bool regs_are(Reader *r, const uint32_t *reg, const Field *form,
                     unsigned num, const char *why)
{
    for (unsigned i = 0; i < num; i++) {
        if (!field_is(reg[i], form[i])) {
            return fail(r, why);
        }
    }
    return true;
}

static bool port_fields(Reader *r, const Event *e)
{
    bool scratch = e->r[1] >> 16 == SCRATCH_ADDR >> 16;
    unsigned picture = extract32(e->r[0], 16, 3);
    unsigned place = scratch ? 0x3d : 0x15 + 4 * e->port;
    Field h = { H_ANY, 0xc000e004 | e->port << 27 };
    Field r0 = { 0x03800361, 0x00001800 };      /* the loops, the base */

    if (e->kind == EV_WRITE) {
        h.any |= 0x1f00;
        h.value |= place << 16 | 0x80;
        r0.value |= scratch ? 7u << 27 : 0;
    } else {
        h.any |= 0x007c0000;
        h.value |= 1 << 16 | e->port << 8;
        r0.any |= 0x10;
    }
    if (e->port >= 3) {
        bool table = extract32(e->r[0], 3, 1);

        r0 = (Field) { 0x03800368 | (table ? 0x1800 : 0),
                       0x00000001 | (table ? 0 : 0x1810) };
    } else if (picture) {
        r0.any |= 0x00500000;
        r0.value |= 7 << 16;
    }
    if (!field_is(e->h, h) || !field_is(e->r[0], r0) ||
        (e->port < 3 && !scratch && extract32(e->r[0], 25, 1) &&
         e->r[1] >> 28 != 1)) {
        return fail(r, port_why);
    }
    return true;
}

/*
 * What has the same value in all known streams must have it here too: it may
 * be a mode of the hardware's, and nothing says what another value does
 */
static bool known_fields(Reader *r, const Event *e)
{
    if (e->kind == EV_ENGINE) {
        static const char why[] =
            "an engine's packet that is not as the known ones";

        /*
         * The stride is there for both ways, a bit says that the job is a
         * first convolution's, and a depthwise one names no outputs
         */
        if (!field_is(e->u, (Field) { UNIT_ANY, UNIT_WORD }) ||
            extract32(e->r[0], 2, 1) != (extract32(e->r[0], 0, 2) == 3 &&
                                         extract32(e->r[0], 5, 7) == 3 - 1) ||
            (extract32(e->r[0], 0, 2) == 2 && extract32(e->r[0], 18, 6)) ||
            extract32(e->r[4], 10, 5) != extract32(e->r[4], 15, 5)) {
            return fail(r, why);
        }
        return regs_are(r, e->r, engine_form, ENGINE_REGS, why);
    }
    if (e->kind != EV_UNIT) {
        return port_fields(r, e);
    }
    for (unsigned i = 0; i < ARRAY_SIZE(unit_form); i++) {
        if (((e->h ^ unit_form[i].h) & 0xffff) == 0) {
            static const char why[] =
                "a unit's packet that is not as the known ones";

            if (!field_is(e->h, (Field) { H_ANY | unit_form[i].any,
                                          unit_form[i].h })) {
                return fail(r, why);
            }
            return regs_are(r, e->r, unit_form[i].reg, unit_form[i].regs, why);
        }
    }
    return fail(r, "an operator that is not known");
}

/* The registers that a unit's packets name in the known streams */
static unsigned unit_regs(uint32_t h)
{
    for (unsigned i = 0; i < ARRAY_SIZE(unit_form); i++) {
        if (((h ^ unit_form[i].h) & 0xffff) == 0) {
            return unit_form[i].regs;
        }
    }
    return NUM_FIELDS;
}

/*
 * Write a packet's @n words from @p into the register file @f, of which @num
 * are known. @count is what the packet says: how many words there are for the
 * registers from 0 on, or 0 if the first one is a mask of those it names
 */
static bool write_regs(Reader *r, unsigned count, uint32_t *f,
                       const uint32_t *p, uint32_t n, unsigned num)
{
    if (!n) {
        return fail(r, "a packet without registers");
    }
    if (!count && p[0] >> 27 == n - 1 &&
        ctpop32(extract32(p[0], 0, NUM_REGS)) == n - 1) {
        for (uint32_t mask = extract32(*p++, 0, NUM_REGS); mask;
             mask &= mask - 1, p++) {
            if (ctz32(mask) >= num) {
                return fail(r, "a register that is not known");
            }
            f[ctz32(mask)] = *p;
        }
        return true;
    }
    if (n > num) {
        return fail(r, "a register that is not known");
    }
    if (count != n) {
        return fail(r, "a packet that says another length");
    }
    memcpy(f, p, n * sizeof(*f));
    return true;
}

/* A list of blocks of the engine's memory: half words, up to a 0 */
static uint32_t list_mem(const uint32_t *p, unsigned len)
{
    unsigned n = 0;

    while (n < len / 2 && extract32(p[n / 2], n % 2 * 16, 16)) {
        n++;
    }
    return n * BLOCK;
}

/*
 * A write to a setup bank, of which two things are known: the bytes of the
 * colour conversion, and how many blocks the lists of a convolution have
 */
static bool bank_write(Reader *r, uint32_t h, const uint32_t *p, uint32_t n)
{
    unsigned len = extract32(h, 16, 8) + 1, addr = extract32(h, 0, 16);
    bool in = r->bank == IN_LIST_BANK;
    unsigned list = in ? IN_LIST_ADDR : OUT_LIST_ADDR;

    /* they are of half words */
    if (n != DIV_ROUND_UP(len, 4) || len % 2 ||
        (len % 4 && p[n - 1] >> 16)) {
        return fail(r, "a setup write's length");
    }
    if ((in || r->bank == OUT_LIST_BANK) && addr + len > list &&
        addr < list + ENGINE_MEM / BLOCK * 2) {
        if (addr != list) {
            return fail(r,
                        "a list of blocks that is not written from its start");
        }
        if (r->busy) {
            return fail(r, "a list of blocks in the middle of a layer");
        }
        *(in ? &r->in_mem : &r->out_mem) = list_mem(p, len);
    }
    if (r->bank) {
        return true;
    }
    for (unsigned i = 0; i < len; i++) {
        unsigned at = addr + i - COLOUR_ADDR;

        if (addr + i >= COLOUR_ADDR && at < sizeof(r->colour)) {
            if (r->busy) {
                return fail(r, "a colour conversion in the middle of a layer");
            }
            r->colour[at] = p[i / 4] >> (i % 4 * 8);
        }
    }
    return true;
}

static bool add_event(Reader *r, const Event *e)
{
    if (r->event->len == MAX_EVENTS) {
        return fail(r, "too many packets in a layer");
    }
    g_array_append_vals(r->event, e, 1);
    return true;
}

static bool read_packet(Reader *r, const uint32_t *p, uint32_t n)
{
    uint32_t h = p[0];
    Event e = { .h = h };
    uint32_t *f;
    unsigned skip = 1, num = ENGINE_REGS;

    if (h >> 30 == 3) {
        bool write = extract32(h, 7, 1);

        e.port = extract32(h, 27, 3);
        if (e.port >= NUM_PORTS) {
            return fail(r, "a port that is not known");
        }
        e.kind = write ? EV_WRITE : EV_READ;
        f = write ? r->wr[e.port] : r->rd[e.port];
        num = e.port < 3 ? PORT_REGS : WEIGHT_REGS;
    } else if (h == H_ENGINE) {
        if (n < 2) {
            return fail(r, "an engine packet without its unit word");
        }
        e.kind = EV_ENGINE;
        e.u = p[1];
        skip = 2;
        f = r->engine;
    } else if (h >> 27 == 0x10) {
        e.kind = EV_UNIT;
        num = unit_regs(h);
        f = extract32(h, 0, 5) == H_RESIZE ? r->engine : r->unit;
    } else {
        if (h >> 24 == 0x10) {
            return bank_write(r, h, p + 1, n - 1);
        }
        if (h >> 24 == 0x40) {
            r->bank = extract32(h, 0, 24);
        } else if (h >> 24 != 0x70 && h >> 24 != 0x71 && h >> 24 != 0x73) {
            return fail(r, "a packet of a kind that is not known");
        }
        return n == 1 ? true : fail(r, "a packet's length");
    }
    if (!write_regs(r, extract32(p[skip - 1], 23, 4), f, p + skip, n - skip,
                    num)) {
        return false;
    }
    /* what register 7 then holds is an earlier job's clamp */
    if (h == H_ENGINE && !extract32(e.u, 7, 1) &&
        (extract32(e.u, 23, 4) ? n - skip > 7 : extract32(p[skip], 7, 1))) {
        return fail(r, "a clamp of a job that does not end its sum");
    }
    if (!r->all_layers) {
        return fail(r, "a packet before the first layer");
    }
    if (!steps(r, EVENT_STEPS)) {
        return false;
    }
    memcpy(e.r, f, num * sizeof(*f));
    r->busy = true;
    return known_fields(r, &e) &&
           (e.kind > EV_WRITE ||
            read_desc(r, h, f, e.kind == EV_WRITE, e.port, &e.d)) &&
           add_event(r, &e);
}

/*
 * A command, of which one is known: to take a record of the page table. The
 * known streams have one for each record, in their order. Whether the hardware
 * looks at the number is not known, nor what bits 17-8 of the word are
 */
static bool read_command(Reader *r, const uint32_t *p, uint32_t n)
{
    if (n != 1 || (p[0] & RECORD_MASK) != RECORD_COMMAND) {
        return fail(r, "a command that is not known");
    }
    if (r->commands == r->record->len) {
        return fail(r, "a command for a record that the page table has not");
    }
    if (extract32(p[0], 23, 8) != r->commands++) {
        return fail(r, "a command for a record out of order");
    }
    if (!r->all_layers) {
        return fail(r, "a packet before the first layer");
    }
    return steps(r, EVENT_STEPS) && add_event(r, &(Event) { EV_RECORD });
}

/*
 * What all known streams end with: a packet, and four words that are none.
 * Zeros may fill the last chunk's last 16 bytes
 */
static const uint32_t stream_end[] = {
    OPEN_PACKET | 2 << 4, 0x40000200, 0x38040000,
    0x40000000, 0x40000022, 0x38340000, 0x00000001,
};

static bool read_packets(Reader *r)
{
    const uint32_t *p = r->word, *end = r->word + r->num_words;

    for (int i = 0; i < 3 && end > p && !end[-1]; i++) {
        end--;
    }
    if (end - p < ARRAY_SIZE(stream_end) ||
        memcmp(end - ARRAY_SIZE(stream_end), stream_end,
               sizeof(stream_end))) {
        return fail(r, "a stream without the known end");
    }
    end -= ARRAY_SIZE(stream_end);
    while (p < end) {
        uint32_t w = *p++, n = extract32(w, 4, 24);
        bool command = (w & ~0x0ffffff0) == OPEN_COMMAND;

        if (!command && (w & ~0x0ffffff0) != OPEN_PACKET) {
            return fail(r, "a word that opens no packet");
        }
        if (!n || n > end - p) {
            return fail(r, "a packet's length");
        }
        if (command) {
            if (!read_command(r, p, n)) {
                return false;
            }
        } else if ((p[0] & H_MARKER_MASK) == H_MARKER && n == 2) {
            if (r->all_layers && !end_layer(r)) {
                return false;
            }
            if (r->all_layers == MAX_LAYERS) {
                return fail(r, "too many layers");
            }
            r->index = r->all_layers++;
            r->in_mem = r->out_mem = 0;
            r->busy = false;
        } else if (!read_packet(r, p, n)) {
            return false;
        }
        p += n;
    }
    if (!r->all_layers) {
        return fail(r, "no layer");
    }
    if (!end_layer(r)) {
        return false;
    }
    return r->net->picture_len ? true : fail(r, "no layer with a picture");
}

static int cmp_range(const void *a, const void *b)
{
    const SStarIpuRange *x = a, *y = b;

    return x->off < y->off ? -1 : x->off > y->off;
}

/* What the net reads and writes outside, now that all layers are known */
static bool read_outside(Reader *r)
{
    SStarIpuNet *net = r->net;
    GArray *a = net->section0_ranges;
    SStarIpuRange *p = (SStarIpuRange *)a->data;
    unsigned n = 0;

    if (a->len) {
        qsort(p, a->len, sizeof(*p), cmp_range);
    }
    for (unsigned i = 0; i < a->len; i++) {
        if (n && p[i].off <= p[n - 1].off + p[n - 1].len) {
            p[n - 1].len = MAX(p[n - 1].len,
                               p[i].off + p[i].len - p[n - 1].off);
        } else {
            p[n++] = p[i];
        }
    }
    g_array_set_size(a, n);
    net->section0_len = n ? p[n - 1].off + p[n - 1].len : 0;

    for (unsigned o = 0; o < SSTAR_IPU_OUTPUTS; o++) {
        GArray *runs = net->output_ranges[o];
        uint64_t *u = (uint64_t *)runs->data;
        GArray *out = g_array_new(false, false, sizeof(SStarIpuRange));

        n = join_runs(u, runs->len);
        for (unsigned i = 0; i < n && n <= MAX_RANGES; i++) {
            SStarIpuRange one = { u[i] >> 32, (uint32_t)u[i] - (u[i] >> 32) };

            net->output_len[o] = one.off + one.len;
            g_array_append_val(out, one);
        }
        g_array_unref(runs);
        net->output_ranges[o] = out;
        if (n > MAX_RANGES) {
            return fail(r, "an output in too many pieces");
        }
    }
    return true;
}

SStarIpuNet *sstar_ipu_net_new(uint8_t *stream, uint32_t stream_len,
                               uint8_t *table, uint32_t table_len,
                               const bool *cancel)
{
    SStarIpuNet *net = g_new0(SStarIpuNet, 1);
    Reader r = { .net = net, .cancel = cancel };

    assert(stream_len <= SSTAR_IPU_STREAM_MAX);
    assert(table_len >= SSTAR_IPU_TABLE_MIN &&
           table_len <= SSTAR_IPU_TABLE_MAX);
    net->stream = stream;
    net->stream_len = stream_len;
    net->table = table;
    net->table_len = table_len;
    net->section0_ranges = g_array_new(false, false, sizeof(SStarIpuRange));
    for (unsigned o = 0; o < SSTAR_IPU_OUTPUTS; o++) {
        net->output_ranges[o] = g_array_new(false, false, sizeof(uint64_t));
    }
    r.event = g_array_new(false, true, sizeof(Event));
    r.layer = g_array_new(false, true, sizeof(Layer));
    r.change = g_array_new(false, false, sizeof(Change));
    r.record = g_array_new(false, false, sizeof(Record));
    r.kept = g_array_new(false, false, sizeof(Change));
    net->tables = g_ptr_array_new_with_free_func(g_free);
    r.wrote = g_malloc0(MAX_LAYERS * sizeof(*r.wrote));
    r.owned = g_array_new(false, false, sizeof(Owned));
    r.from = g_new(uint32_t, ENGINE_MEM + SCRATCH_MEM);
    r.slot = g_new(Slot, SLOTS * 2);
    r.over = bitmap_new(MAX_BYTES);
    if (read_table(&r) && unpack(&r) && read_packets(&r) &&
        read_outside(&r)) {
        if (r.commands != r.record->len) {
            r.index = r.all_layers - 1;
            fail(&r, "a record of the page table without its command");
        }
    }
    net->num_layers = r.layer->len;
    net->all_layers = r.all_layers;
    net->layer = (Layer *)g_array_free(r.layer, false);
    g_array_unref(r.event);
    g_free(r.wrote);
    g_array_unref(r.owned);
    g_free(r.used.run);
    g_free(r.put.run);
    g_free(r.from);
    g_free(r.slot);
    g_free(r.over);
    g_free(r.word);
    g_array_unref(r.change);
    g_array_unref(r.record);
    g_array_unref(r.kept);
    g_free(r.now);
    g_free(r.page);
    if (r.dropped) {
        /* half a network is none */
        sstar_ipu_net_free(net);
        return NULL;
    }
    return net;
}

void sstar_ipu_net_free(SStarIpuNet *net)
{
    if (!net) {
        return;
    }
    for (unsigned i = 0; i < net->num_layers; i++) {
        layer_free(&net->layer[i]);
    }
    g_free(net->layer);
    g_free(net->stream);
    g_free(net->table);
    g_ptr_array_unref(net->tables);
    g_free(net->section0);
    g_array_unref(net->section0_ranges);
    for (unsigned o = 0; o < SSTAR_IPU_OUTPUTS; o++) {
        g_free(net->output[o]);
        g_array_unref(net->output_ranges[o]);
    }
    g_free(net->var);
    g_free(net->engine);
    g_free(net->scratch);
    g_free(net->feature);
    g_free(net->operand);
    g_free(net);
}

bool sstar_ipu_net_matches(const SStarIpuNet *net,
                           const uint8_t *stream, uint32_t stream_len,
                           const uint8_t *table, uint32_t table_len)
{
    return net->stream_len == stream_len && net->table_len == table_len &&
           !memcmp(net->stream, stream, stream_len) &&
           !memcmp(net->table, table, table_len);
}

const char *sstar_ipu_net_error(const SStarIpuNet *net, unsigned *layer)
{
    *layer = net->err_layer;
    return net->err ? net->err : net->data_err;
}

bool sstar_ipu_net_broken(const SStarIpuNet *net)
{
    return net->err != NULL;
}

void sstar_ipu_net_size(const SStarIpuNet *net, unsigned *layers,
                        uint64_t *mults)
{
    *layers = net->all_layers;
    *mults = net->mults;
}

const SStarIpuRange *sstar_ipu_net_section0(const SStarIpuNet *net,
                                            unsigned *n, uint32_t *size)
{
    *n = net->section0_ranges->len;
    *size = net->section0_len;
    return (const SStarIpuRange *)net->section0_ranges->data;
}

uint32_t sstar_ipu_net_picture(const SStarIpuNet *net)
{
    return net->picture_len;
}
