/*
 * Ingenic A1 VC8000D: the picture decoding behind the register model
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_INGENIC_A1_VC8000D_CODEC_H
#define HW_MISC_INGENIC_A1_VC8000D_CODEC_H

#include "hw/misc/ingenic-a1-vc8000d.h"

Vc8000dCodec *vc8000d_codec_new(IngenicA1Vc8000dState *s);

/* Drop every stream's decoder state (a reset) */
void vc8000d_codec_reset(Vc8000dCodec *c);

/*
 * One picture's decode, in three steps: vc8000d_job_new() copies the core's
 * registers and the stream, vc8000d_job_compute() touches neither guest RAM
 * nor the device, so that any thread can run it without the BQL, and
 * vc8000d_job_finish() writes the picture and reports in the registers. One
 * job at a time: they share the streams' decoders. NULL when the registers
 * hold no job for libavcodec; they report it.
 */
typedef struct Vc8000dJob Vc8000dJob;

Vc8000dJob *vc8000d_job_new(IngenicA1Vc8000dState *s);
void vc8000d_job_compute(Vc8000dJob *j);
void vc8000d_job_finish(Vc8000dJob *j);
void vc8000d_job_free(Vc8000dJob *j);

/* The post-processor units' work on a decoded NV12 picture, w x h */
typedef struct Vc8000dPp Vc8000dPp;

Vc8000dPp *vc8000d_pp_plan(IngenicA1Vc8000dState *s, unsigned w, unsigned h);
void vc8000d_pp_compute(Vc8000dPp *pp, const uint8_t *nv12);
void vc8000d_pp_store(IngenicA1Vc8000dState *s, Vc8000dPp *pp);
void vc8000d_pp_free(Vc8000dPp *pp);

#endif
