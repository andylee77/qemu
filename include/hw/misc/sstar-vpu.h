/*
 * SigmaStar Infinity6C video encoder's host interface (Wave5 family)
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_SSTAR_VPU_H
#define HW_MISC_SSTAR_VPU_H

#include "hw/core/sysbus.h"
#include "hw/misc/sstar-scl.h"
#include "qom/object.h"

#define TYPE_SSTAR_VPU "sstar-vpu"
OBJECT_DECLARE_SIMPLE_TYPE(SStarVpuState, SSTAR_VPU)

#define SSTAR_VPU_IOSIZE        0x800
#define SSTAR_VPU_NUM_FIO       8
/* The bridge and glue, bank 0x162A: 16-bit RIU registers */
#define SSTAR_VPU_BRIDGE_REGS   0x80
#define SSTAR_VPU_BRIDGE_IOSIZE (SSTAR_VPU_BRIDGE_REGS * 4)
#define SSTAR_VPU_BRIDGE_BASE   0x06    /* the buffer base in MiB */
#define SSTAR_VPU_INSTANCES     8
#define SSTAR_VPU_RING_SLOTS    16

typedef struct IngenicAvpuH264 IngenicAvpuH264;
typedef struct IngenicAvpuHevc IngenicAvpuHevc;

/* An encoder instance (a channel), from CREATE_INSTANCE */
typedef struct SStarVpuInst {
    bool used;
    uint32_t std;               /* 1 HEVC, 3 AVC */
    uint64_t result;            /* its result block, MIU */
    uint32_t result_size;
    uint32_t width, height;     /* from ENC_SET_PARAM */
    uint32_t gop;               /* pictures from an IDR to the next */
    uint32_t target;            /* bytes a picture, for the rate */
    int32_t qp;
    uint32_t pics;              /* pictures done */
    uint32_t since_idr;         /* pictures since the last IDR, 0: none */
    uint32_t idr_id;
    IngenicAvpuH264 *coder;     /* an AVC instance's */
    IngenicAvpuHevc *hevc;      /* an HEVC instance's */
    uint32_t hevc_w, hevc_h;    /* the size @hevc codes */
    /* Its last source, NV12, for the instance cascaded from it, or NULL */
    uint8_t *casc;
    uint32_t casc_w, casc_h;
} SStarVpuInst;

struct SStarVpuState {
    /*< private >*/
    SysBusDevice parent_obj;
    /*< public >*/

    MemoryRegion iomem;
    MemoryRegion bridge_mem;
    qemu_irq irq;
    MemoryRegion *miu;          /* the MIU MMU's view, for every buffer */
    AddressSpace miu_as;
    SStarSclState *scl;         /* the scaler whose ring feeds channel 0 */
    QEMUBH *kick_bh;

    uint32_t regs[SSTAR_VPU_IOSIZE / 4];
    uint16_t bridge[SSTAR_VPU_BRIDGE_REGS];
    /* The FIO registers the driver writes, by address */
    uint32_t fio_addr[SSTAR_VPU_NUM_FIO];
    uint32_t fio_data[SSTAR_VPU_NUM_FIO];
    uint32_t pc;                /* VCPU_CUR_PC, moving once started */
    uint32_t ring, ring_size;   /* the command ring, base-relative */

    /* Ring commands taken and not yet run, oldest at q_head */
    uint32_t queue[SSTAR_VPU_RING_SLOTS][64];
    uint32_t q_head, queued;
    SStarVpuInst inst[SSTAR_VPU_INSTANCES];

    /* The picture in the core, on a worker thread */
    void *job;                  /* the worker's, one dropped by a reset too */
    bool busy;                  /* it is not dropped */
    uint32_t gen;               /* a job of another generation is dropped */
    const void *busy_coder;     /* its instance's coder, either kind */
    bool busy_orphan;           /* its instance went: drop the result */
};

#endif /* HW_MISC_SSTAR_VPU_H */
