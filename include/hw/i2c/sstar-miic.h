/*
 * SigmaStar Infinity6C MIIC I2C master
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_I2C_SSTAR_MIIC_H
#define HW_I2C_SSTAR_MIIC_H

#include "hw/core/sysbus.h"
#include "hw/i2c/i2c.h"
#include "qom/object.h"

#define TYPE_SSTAR_MIIC "sstar-miic"
OBJECT_DECLARE_SIMPLE_TYPE(SStarMiicState, SSTAR_MIIC)

/* One RIU bank */
#define SSTAR_MIIC_NUM_REGS     0x80
#define SSTAR_MIIC_IOSIZE       (SSTAR_MIIC_NUM_REGS * 4)

struct SStarMiicState {
    /*< private >*/
    SysBusDevice parent_obj;
    /*< public >*/

    MemoryRegion iomem;
    qemu_irq irq;
    I2CBus *bus;

    uint16_t regs[SSTAR_MIIC_NUM_REGS];
    bool started;               /* a START not yet followed by its address */
    bool open;                  /* a slave was addressed and not stopped */
    bool reading;               /* the open transfer reads from the slave */
};

#endif /* HW_I2C_SSTAR_MIIC_H */
