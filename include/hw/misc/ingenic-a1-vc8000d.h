/*
 * Ingenic A1 VC8000D video decoder
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_INGENIC_A1_VC8000D_H
#define HW_MISC_INGENIC_A1_VC8000D_H

#include "hw/core/sysbus.h"
#include "qemu/thread.h"
#include "qemu/timer.h"
#include "qom/object.h"

#define TYPE_INGENIC_A1_VC8000D "ingenic-a1-vc8000d"
OBJECT_DECLARE_SIMPLE_TYPE(IngenicA1Vc8000dState, INGENIC_A1_VC8000D)

#define INGENIC_A1_VC8000D_IOSIZE   0x100000

#define VC8000D_VCMD_BASE       0x0000
#define VC8000D_VCMD_SIZE       0x70
#define VC8000D_DEC_BASE        0x1000
#define VC8000D_DEC_WORDS       0x300
#define VC8000D_CACHE_BASE      0x2000
#define VC8000D_CACHE_WORDS     0x100

typedef struct Vc8000dCodec Vc8000dCodec;
typedef struct Vc8000dJob Vc8000dJob;

struct IngenicA1Vc8000dState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    AddressSpace *as;

    uint32_t vcmd[VC8000D_VCMD_SIZE / 4];
    uint32_t dec[VC8000D_DEC_WORDS];
    uint32_t cache[VC8000D_CACHE_WORDS];

    /* properties */
    uint32_t vcmd_version;
    uint32_t dec_id;
    uint32_t build_id;

    Vc8000dCodec *codec;
    bool warned_nodec;
    bool vcmd_latched;          /* the capability words are visible */
    QEMUTimer *timer;           /* the job's, or the stall's, time is up */
    bool stalled;
    unsigned patch_waits;       /* retries of an unfilled status address */
    uint64_t resume;            /* the command after the stall */

    /*
     * With silicon-time and a clock that runs with the host's: the job is
     * decoded on job_thread, without the BQL, and due_thread watches its
     * time, holds the guest's clock past it and completes it
     */
    bool silicon_time;
    uint32_t host_delay_ms;     /* tests: the host decodes this slowly */
    int64_t due;                /* the job's end in guest time, or 0 */
    Vc8000dJob *job;            /* in flight on job_thread */
    bool job_done;              /* the host has done it (atomic) */
    bool time_up;               /* the timer came */
    bool holding;               /* and the guest's clock waits */
    AioContext *due_ctx;        /* NULL: all in the caller, the main loop */
    QEMUBH *due_bh;
    QemuThread due_thread;
    QemuThread job_thread;
    QemuSemaphore job_wake;
    QemuEvent job_event;        /* set with job_done */
    QemuMutex due_lock;         /* the timer's callback has no BQL */
    bool armed;                 /* under due_lock */
    bool held;                  /* under due_lock: due_bh is to take it */
};

#endif
