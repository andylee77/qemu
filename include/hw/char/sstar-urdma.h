/*
 * SigmaStar UART DMA engine (URDMA), as the Infinity6C has it
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_CHAR_SSTAR_URDMA_H
#define HW_CHAR_SSTAR_URDMA_H

#include "chardev/char-fe.h"
#include "hw/core/sysbus.h"
#include "hw/char/serial-mm.h"
#include "qom/object.h"

#define TYPE_SSTAR_URDMA "sstar-urdma"
OBJECT_DECLARE_SIMPLE_TYPE(SStarUrdmaState, SSTAR_URDMA)

#define SSTAR_URDMA_NUM_REGS    0x80
#define SSTAR_URDMA_IOSIZE      (SSTAR_URDMA_NUM_REGS * 4)

struct SStarUrdmaState {
    /*< private >*/
    SysBusDevice parent_obj;
    /*< public >*/

    MemoryRegion iomem;
    qemu_irq irq;
    SerialMM *uart;             /* the UART core whose line it drives */
    uint64_t dram_base;         /* CPU address of bus address 0 */

    uint16_t regs[SSTAR_URDMA_NUM_REGS];
    bool tx_first;              /* no transfer since the TX reset */
    bool rx_first;              /* no byte received since the RX reset */
    uint32_t rx_count;          /* bytes since the RX status was cleared */
    QEMUTimer *rx_timer;        /* the RX timeout */

    /* The UART core's input handlers, used when URDMA mode is off */
    IOCanReadHandler *core_can_read;
    IOReadHandler *core_read;
    IOEventHandler *core_event;
    BackendChangeHandler *core_be_change;
    void *core_opaque;
};

#endif /* HW_CHAR_SSTAR_URDMA_H */
