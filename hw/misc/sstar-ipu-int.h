/*
 * SigmaStar Infinity6C IPU: a network between its reader and its arithmetic
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_SSTAR_IPU_INT_H
#define HW_MISC_SSTAR_IPU_INT_H

#include "hw/misc/sstar-ipu-net.h"

#define PAGE_SIZE           8192

/* Limits that size a buffer; the others are the reader's own */
#define MAX_MOVE            (2 * 1024 * 1024)   /* bytes, a descriptor's */
#define MAX_W               2048
#define MAX_C               4096
#define MAX_S1              31
#define MAX_S2              47

#define ENGINE_MEM          0x38000     /* the engine's own memory */
#define SCRATCH_MEM         0x10000     /* not confirmed on silicon */

#define PLANE_C             16          /* channels of a plane */
#define VEC                 8           /* channels are padded to this */

/* A table: bias and multiplier of 2 bytes, two shifts of 1, an output */
#define TABLE_BYTES         6

enum { SP_SECTION0, SP_VAR, SP_SCRATCH, SP_PICTURE, SP_OUTPUT };

/* One side of a descriptor: runs of @len bytes in up to 3 nested loops */
typedef struct Side {
    int64_t addr;
    uint32_t len;
    unsigned n;
    uint32_t cnt[3];
    int64_t step[3];
} Side;

/* A port's descriptor */
typedef struct Desc {
    uint8_t space;
    uint8_t output;
    bool table;
    bool scratch;               /* a write that takes its bytes there */
    bool picture;
    Side mem, eng;
    uint32_t bytes;
    int64_t lo, hi;             /* what it reaches in memory, [lo, hi) */
    uint32_t chroma, rows;      /* a picture's */
    bool skip_x, skip_y;
    int64_t pitch;
} Desc;

typedef struct Tensor {
    bool plane;                 /* planes of 16 channels, else pixels */
    uint8_t e;                  /* bytes a value */
    uint32_t w, h, c;
    int64_t base, row, pixel, pl;
} Tensor;

typedef enum { OP_NONE, OP_CONV, OP_POOL, OP_RESIZE, OP_COPY } Op;

enum { K_1X1, K_3X3, K_DEPTHWISE };

/* A load of the weight buffer, or a part of the table */
typedef struct Load {
    uint32_t addr, len, place;
    unsigned page;              /* its pages, from here in the pages */
} Load;

typedef struct Slice {
    uint32_t o0, co, c0, ci;
    uint32_t place;             /* in the weight buffer */
    uint8_t block;              /* a 1x1's input block */
    uint8_t lane;
    bool first;                 /* the first convolution's order */
    unsigned load;
    uint32_t off, bytes;
} Slice;

/* One step of a copy or a transpose */
typedef struct Step {
    enum { ST_READ, ST_WRITE, ST_TURN } kind;
    Desc d;
} Step;

/*
 * An ADD's three steps, each a multiplier and a shift: the operand (m0, k0,
 * and a clamp to @lo to @hi if there is one), the sum of the convolution's
 * result (m1) and of that (m2, k1), and the output (m3, k3)
 */
typedef struct AddScale {
    uint32_t m0, m1, m2, m3;
    uint32_t k0, k1, k3;
    uint32_t clamp;
    int32_t lo, hi;
} AddScale;

typedef struct Layer {
    Op op;
    unsigned index;
    uint32_t w, h, c;           /* in; a pool's too */
    uint32_t ow, oh, oc;
    Tensor in, out, add;
    const uint16_t *entry;      /* the page table, for the tensors */
    uint8_t kernel, stride;
    uint8_t left, right, top, bottom;
    bool has_add, picture;
    int32_t lo, hi;
    AddScale scale;
    /* a picture's */
    uint32_t pitch, chroma;
    /* a convolution's weights, and once they are read what they give */
    Load *load;
    unsigned num_loads;
    Slice *slice;
    unsigned num_slices;
    Load table[2];              /* bias and multiplier; the shifts */
    unsigned *pages;            /* of section 0, for each load's pages */
    unsigned num_pages;
    int16_t *weight;            /* output, tap, channel (padded) */
    int32_t *bias, *mult;
    uint8_t *s1, *s2;
    uint8_t kw, kh;             /* a pool's */
    Step *step;
    unsigned num_steps;
} Layer;

struct SStarIpuNet {
    uint8_t *stream, *table;
    uint32_t stream_len, table_len;
    const char *err;            /* the stream's */
    const char *data_err;       /* the weights' */
    unsigned err_layer;

    GPtrArray *tables;          /* the page table as it is for a layer */
    uint32_t num_pages;
    Layer *layer;
    unsigned num_layers;
    unsigned all_layers;        /* those with nothing to do among them */
    uint64_t mults;

    uint8_t *section0;
    uint32_t section0_len;
    GArray *section0_ranges;    /* SStarIpuRange */
    bool loaded;
    uint32_t picture_len;
    uint32_t var_len;
    uint8_t *output[SSTAR_IPU_OUTPUTS];
    uint32_t output_len[SSTAR_IPU_OUTPUTS];
    GArray *output_ranges[SSTAR_IPU_OUTPUTS];

    /* a run's memories */
    uint8_t *var, *engine, *scratch;
    int16_t *feature, *operand;
    size_t feature_len, operand_len;
};

/* The address of byte @k, and the bytes from there to its run's end */
static inline int64_t side_at(const Side *s, uint32_t k, uint32_t *left)
{
    uint32_t i = k / s->len, b = k % s->len;
    int64_t a = s->addr + b;

    *left = s->len - b;
    for (unsigned j = 0; j < s->n; j++) {
        a += s->step[j] * (i % s->cnt[j]);
        i /= s->cnt[j];
    }
    return a;
}

/*
 * The transpose unit: every block of 8 x 8 values of 2 bytes about its
 * diagonal, in all of the engine's memory. @size is what stands for a value
 * at @p: its bytes, or what else is kept of them
 */
static inline void sstar_ipu_turn(void *p, size_t size)
{
    uint8_t *v = p, t[8];

    assert(size <= sizeof(t));
    for (uint32_t b = 0; b < ENGINE_MEM / 2; b += 64, v += 64 * size) {
        for (int i = 0; i < 8; i++) {
            for (int j = 0; j < i; j++) {
                uint8_t *x = v + (i * 8 + j) * size;
                uint8_t *y = v + (j * 8 + i) * size;

                memcpy(t, x, size);
                memcpy(x, y, size);
                memcpy(y, t, size);
            }
        }
    }
}

/*
 * Go through the weights of a slice in their order: put those of @src in
 * place, or with NULL only count their bytes, which are returned
 */
uint32_t sstar_ipu_slice_walk(const Layer *l, const Slice *s,
                              const uint8_t *src);

#endif /* HW_MISC_SSTAR_IPU_INT_H */
