/*
 * SigmaStar Infinity6C scaler (SCL): its top and interrupt banks
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_SSTAR_SCL_H
#define HW_MISC_SSTAR_SCL_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_SSTAR_SCL "sstar-scl"
OBJECT_DECLARE_SIMPLE_TYPE(SStarSclState, SSTAR_SCL)

/* Banks 0x1210 (top) and 0x1211 (interrupts) */
#define SSTAR_SCL_NUM_BANKS     2
#define SSTAR_SCL_NUM_REGS      0x80
#define SSTAR_SCL_IOSIZE        (SSTAR_SCL_NUM_BANKS * SSTAR_SCL_NUM_REGS * 4)
#define SSTAR_SCL_INSTANCES     4
#define SSTAR_SCL_PORTS         4

/* One plane of the ring as the scaler last filled it */
typedef struct SStarSclRing {
    uint64_t addr;
    uint32_t pitch, width, lines;
    uint32_t depth;             /* line y went to ring line y modulo this */
} SStarSclRing;

struct SStarSclState {
    /*< private >*/
    SysBusDevice parent_obj;
    /*< public >*/

    MemoryRegion iomem;
    qemu_irq irq[SSTAR_SCL_INSTANCES];
    qemu_irq trig[SSTAR_SCL_INSTANCES];     /* SC_LV_TRIG0-3, to CMDQ */

    /* Where the output ports write, and the RIU their blocks are in */
    MemoryRegion *miu;
    MemoryRegion *bus;
    uint64_t riu_base;
    AddressSpace miu_as;
    AddressSpace bus_as;

    uint16_t regs[SSTAR_SCL_NUM_BANKS][SSTAR_SCL_NUM_REGS];
    uint64_t pending;           /* the 48 interrupt sources */
    uint64_t frames;            /* frames instance 0 has finished */
    QEMUTimer *mem_timer;       /* instance 2 is on a frame from memory */

    /* The ring port's last frame, NV12, and where it went: luma, chroma */
    uint8_t *ring_pic;
    uint32_t ring_w, ring_h;
    SStarSclRing ring[2];
};

/*
 * The frame the scaler last put in its ring to the encoder, if the ring's
 * luma starts at @y_addr and the ring still holds that frame's last lines:
 * NV12, *w by *h, until the next frame's end
 */
bool sstar_scl_ring_picture(SStarSclState *s, uint64_t y_addr, uint32_t *w,
                            uint32_t *h, const uint8_t **pic);

#endif /* HW_MISC_SSTAR_SCL_H */
