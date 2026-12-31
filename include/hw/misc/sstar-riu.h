/*
 * SigmaStar RIU register bus: 16-bit registers in 4-byte slots
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_SSTAR_RIU_H
#define HW_MISC_SSTAR_RIU_H

#include "exec/hwaddr.h"
#include "qemu/bitops.h"
#include "hw/core/sysbus.h"
#include "qom/object.h"

/*
 * Register r of a bank sits at byte r * 4. A 16-bit or 32-bit access at
 * the slot takes the whole register (bits 31:16 read 0); a byte access
 * at +0 or +1 takes its low or high byte. Bytes +2 and +3 read 0 and
 * ignore writes.
 */
#define SSTAR_RIU_REG(addr)     ((addr) >> 2)

static inline uint64_t sstar_riu_slot_read(uint16_t reg, hwaddr addr,
                                           unsigned size)
{
    unsigned byte = addr & 3;

    if (byte >= 2) {
        return 0;
    }
    if (size == 1) {
        return (reg >> (byte * 8)) & 0xff;
    }
    return reg;
}

/*
 * The new value of a register after a write. A 32-bit write takes bits
 * 15:0; its bits 31:16 (the vendor's bit-operation mask) are ignored, as
 * bits 15:0 already hold the complete value.
 *
 * A byte write takes the other byte from @reg. Where a written 1 clears a
 * bit or starts something, pass 0 for it: the bits read as 1 in the byte
 * not written would act too.
 */
static inline uint16_t sstar_riu_slot_write(uint16_t reg, hwaddr addr,
                                            unsigned size, uint64_t value)
{
    unsigned byte = addr & 3;

    if (byte >= 2) {
        return reg;
    }
    if (size == 1) {
        return deposit32(reg, byte * 8, 8, value);
    }
    return value;
}

#define TYPE_SSTAR_RIU "sstar-riu"
OBJECT_DECLARE_SIMPLE_TYPE(SStarRiuState, SSTAR_RIU)

/* Banks 0x0000 to 0x1FFF, 128 registers each */
#define SSTAR_RIU_NUM_BANKS     0x2000
#define SSTAR_RIU_BANK_REGS     0x80
#define SSTAR_RIU_NUM_REGS      (SSTAR_RIU_NUM_BANKS * SSTAR_RIU_BANK_REGS)
#define SSTAR_RIU_SIZE          (SSTAR_RIU_NUM_REGS * 4)
/*
 * GPIO pads 0 to 41, whose input level the machine drives: pads 0 to 23
 * at PADGPIO registers 0x00-0x17, the PM pads 24 to 41 at 0x19-0x2A
 */
#define SSTAR_RIU_NUM_PAD_IN    42

struct SStarRiuState {
    /*< private >*/
    SysBusDevice parent_obj;
    /*< public >*/

    MemoryRegion iomem;
    uint64_t dram_size;         /* the part's DRAM, for the MIU registers */
    uint32_t package;           /* 0: QFN88, 1: QFN128 */

    uint64_t pad_in;            /* levels of pads 0-41, bit n pad n */
    uint16_t regs[SSTAR_RIU_NUM_REGS];
};

#endif /* HW_MISC_SSTAR_RIU_H */
