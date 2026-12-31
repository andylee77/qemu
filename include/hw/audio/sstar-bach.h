/*
 * SigmaStar Infinity6C audio codec (BACH): the capture DMA
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_AUDIO_SSTAR_BACH_H
#define HW_AUDIO_SSTAR_BACH_H

#include "hw/core/sysbus.h"
#include "hw/audio/ingenic-mic.h"
#include "qemu/audio.h"
#include "qom/object.h"

#define TYPE_SSTAR_BACH "sstar-bach"
OBJECT_DECLARE_SIMPLE_TYPE(SStarBachState, SSTAR_BACH)

/* Banks 0x1502 and 0x1503: 16-bit registers in 4-byte slots */
#define SSTAR_BACH_BANKS        2
#define SSTAR_BACH_NUM_REGS     (SSTAR_BACH_BANKS * 0x80)
#define SSTAR_BACH_IOSIZE       (SSTAR_BACH_NUM_REGS * 4)

struct SStarBachState {
    /*< private >*/
    SysBusDevice parent_obj;
    /*< public >*/

    MemoryRegion iomem;
    qemu_irq irq;               /* main intc IRQ 42, GIC SPI 74 */
    QEMUTimer *timer;
    MemoryRegion *miu;          /* the MIU MMU's view, for the ring */
    AddressSpace miu_as;

    AudioBackend *audio_be;
    char *mic;                  /* "tone[:Hz]", a WAV file, or the audiodev */
    IngenicMic mic_src;

    uint16_t regs[SSTAR_BACH_NUM_REGS];

    /* The capture engine (WDMA1) */
    uint32_t level;             /* bytes in the ring not yet taken */
    uint32_t written;           /* bytes written since WR_INIT, up to 64 */
    uint32_t wpos;              /* the next write's offset in the ring */
    bool full;                  /* WR_FULL_FLAG, until its clear */
    uint16_t latched;           /* the level count as last latched */

    /* The frame clock: frames since t0, at rate Hz */
    bool running;
    uint32_t rate;
    int64_t t0;
    uint64_t frames;
};

#endif /* HW_AUDIO_SSTAR_BACH_H */
