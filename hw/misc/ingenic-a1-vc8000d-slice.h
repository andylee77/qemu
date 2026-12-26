/*
 * Ingenic A1 VC8000D: pictures from slices alone
 *
 * A stateless driver gives the core one picture's slices without parameter
 * sets and names its references by address. This turns such a job into a
 * stream of our own for libavcodec: parameter sets written from the
 * registers, every slice header read with the lengths and flags the registers
 * give and written anew, the slice data behind it as they are.
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_INGENIC_A1_VC8000D_SLICE_H
#define HW_MISC_INGENIC_A1_VC8000D_SLICE_H

#define SLICE_PICS      18

/* What a decoder made at an address, under the numbers of our own stream */
typedef struct SlicePic {
    uint32_t luma;
    uint32_t chroma;
    int32_t poc;
    uint32_t fnum;      /* H.264: frame_num of our stream */
    uint32_t rfn;       /* H.264: the one the driver names it by */
    bool lt;
} SlicePic;

/* One decoder's view of its stream */
typedef struct SliceState {
    bool hevc;
    GByteArray *sps;    /* the parameter sets the decoder has been given */
    GByteArray *pps;
    SlicePic pic[SLICE_PICS];
    unsigned n;
    int32_t poc;        /* of the last picture */
    uint32_t fnum;
} SliceState;

/* Guest memory, for the tables and the reference pictures */
typedef void (*SliceMemRead)(void *opaque, uint32_t addr, void *dst,
                             size_t len);

typedef struct SlicePlan {
    GByteArray *pkt;    /* parameter sets and the slices */
    GPtrArray *pre;     /* pictures to put in first, GByteArray each */
    bool reopen;        /* the parameter sets differ: a new decoder */
    SlicePic pic[SLICE_PICS];   /* the table once the picture is made */
    unsigned n;
    SlicePic cur;
    unsigned missing;   /* references the decoder doesn't have */
    unsigned put_in;    /* of them made from guest memory */
    bool hazard;        /* temporal motion from a picture put in */
    unsigned slices;
    unsigned w, h;      /* of the picture */
    uint32_t fnum;      /* H.264: the last reference's frame_num, ours */
    size_t end;         /* where the picture's slices end in the window */
    GByteArray *sps, *pps;
} SlicePlan;

void slice_state_init(SliceState *st);
void slice_state_clear(SliceState *st);

/*
 * How well a job's references fit a decoder: the number of its references
 * the table has with the picture order count the others agree on.
 */
bool slice_owns(const SliceState *st, const uint32_t *r, bool hevc);
int slice_score(const SliceState *st, const uint32_t *r, bool hevc);

/*
 * Plan the job whose registers are r and whose window holds the slices.
 * False when the registers or a header can't be taken (the reason is in the
 * log). The plan holds no reference to the state until slice_commit().
 */
bool slice_plan(SliceState *st, const uint32_t *r, bool hevc,
                const uint8_t *win, size_t len, SliceMemRead rd, void *opaque,
                SlicePlan *pl);
void slice_commit(SliceState *st, SlicePlan *pl);
void slice_plan_clear(SlicePlan *pl);

#endif
