/*
 * SigmaStar UART DMA engine (URDMA), as the Infinity6C has it
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

/*
 * Each UART has a URDMA beside it that sends bytes from a ring in DRAM
 * and fills another with what it receives. Its rings are given by bus
 * address, DRAM's CPU address less 0x20000000, and their sizes in units
 * of 8 bytes. Registers, 16 bits each in the RIU's 4-byte slots:
 *
 *   0x00  bit 0 sw_rst, bit 1 urdma_mode, bit 2 tx_urdma_en,
 *         bit 3 rx_urdma_en, bit 6 tx_sw_rst, bit 7 rx_sw_rst;
 *         bits 12 and 13 tx_busy, rx_busy (read 0)
 *   0x02, 0x03   TX ring base, bits 31:16 and 15:0
 *   0x04  TX ring size; 0x05 tx_buf_rptr (RO); 0x06 tx_buf_wptr
 *   0x08, 0x09   RX ring base; 0x0A RX ring size; 0x0B rx_buf_wptr (RO)
 *   0x0D  bit 8 tx_intr_clr (write 1), bit 9 tx_intr_en,
 *         bit 15 tx_mcu_intr (RO); bits 0 to 7 the RX side's
 *   0x14  TX ring base bits 35:32
 *
 * TX: in URDMA mode with TX enabled, a write of tx_buf_wptr sends the
 * ring's bytes up to and including that index: from index 0 for the
 * first transfer after a reset, else from the one after tx_buf_rptr.
 * tx_buf_rptr then equals tx_buf_wptr, and tx_mcu_intr sets; the line
 * is raised while it and tx_intr_en are set. The bytes leave at once.
 *
 * RX is not modelled: rx_buf_wptr stays 0 and no RX interrupt is raised.
 * The other registers hold what is written.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "chardev/char-fe.h"
#include "hw/char/sstar-urdma.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/misc/sstar-riu.h"
#include "migration/vmstate.h"
#include "system/address-spaces.h"
#include "system/dma.h"

#define REG_CTRL            0x00
#define REG_TX_BASE_H       0x02
#define REG_TX_BASE_L       0x03
#define REG_TX_SIZE         0x04
#define REG_TX_RPTR         0x05
#define REG_TX_WPTR         0x06
#define REG_RX_WPTR         0x0b
#define REG_INTR            0x0d
#define REG_TX_BASE_MSB     0x14

#define CTRL_SW_RST         BIT(0)
#define CTRL_MODE           BIT(1)
#define CTRL_TX_EN          BIT(2)
#define CTRL_TX_SW_RST      BIT(6)
#define CTRL_RX_SW_RST      BIT(7)
#define CTRL_BUSY           (BIT(12) | BIT(13))

#define INTR_RX_CLR         BIT(0)
#define INTR_TX_CLR         BIT(8)
#define INTR_TX_EN          BIT(9)
#define INTR_TX_PENDING     BIT(15)
#define INTR_RO             (BIT(4) | BIT(5) | BIT(7) | INTR_TX_PENDING)
#define INTR_W1C            (INTR_RX_CLR | INTR_TX_CLR)

#define SIZE_MASK           0x1fff

static void urdma_update_irq(SStarUrdmaState *s)
{
    uint16_t intr = s->regs[REG_INTR];

    qemu_set_irq(s->irq, (intr & INTR_TX_PENDING) && (intr & INTR_TX_EN));
}

static void urdma_tx_reset(SStarUrdmaState *s)
{
    s->regs[REG_TX_RPTR] = 0;
    s->tx_first = true;
}

static void urdma_rx_reset(SStarUrdmaState *s)
{
    s->regs[REG_RX_WPTR] = 0;
}

static void urdma_tx(SStarUrdmaState *s)
{
    uint32_t size = (s->regs[REG_TX_SIZE] & SIZE_MASK) * 8;
    uint64_t base = ((uint64_t)(s->regs[REG_TX_BASE_MSB] & 0xf) << 32 |
                     (uint32_t)s->regs[REG_TX_BASE_H] << 16 |
                     s->regs[REG_TX_BASE_L]) + s->dram_base;
    uint32_t wptr = s->regs[REG_TX_WPTR];
    uint32_t idx, n;
    uint8_t *buf;

    if ((s->regs[REG_CTRL] & (CTRL_MODE | CTRL_TX_EN)) !=
        (CTRL_MODE | CTRL_TX_EN)) {
        return;
    }
    if (!size || wptr >= size) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: write pointer 0x%x past a ring "
                      "of 0x%x bytes\n", __func__, wptr, size);
        return;
    }
    if (s->tx_first) {
        idx = 0;
    } else if (wptr == s->regs[REG_TX_RPTR]) {
        return;
    } else {
        idx = (s->regs[REG_TX_RPTR] + 1) % size;
    }
    n = (wptr + size - idx) % size + 1;
    buf = g_malloc(n);
    for (uint32_t i = 0; i < n; i++) {
        dma_memory_read(&address_space_memory, base + (idx + i) % size,
                        &buf[i], 1, MEMTXATTRS_UNSPECIFIED);
    }
    qemu_chr_fe_write_all(&s->uart->serial.chr, buf, n);
    g_free(buf);

    s->tx_first = false;
    s->regs[REG_TX_RPTR] = wptr;
    s->regs[REG_INTR] |= INTR_TX_PENDING;
}

static uint64_t sstar_urdma_read(void *opaque, hwaddr addr, unsigned size)
{
    SStarUrdmaState *s = SSTAR_URDMA(opaque);

    return sstar_riu_slot_read(s->regs[SSTAR_RIU_REG(addr)], addr, size);
}

static void sstar_urdma_write(void *opaque, hwaddr addr, uint64_t value,
                              unsigned size)
{
    SStarUrdmaState *s = SSTAR_URDMA(opaque);
    unsigned r = SSTAR_RIU_REG(addr);
    uint16_t v = sstar_riu_slot_write(s->regs[r], addr, size, value);

    switch (r) {
    case REG_CTRL:
        s->regs[r] = v & ~CTRL_BUSY;
        if (v & (CTRL_SW_RST | CTRL_TX_SW_RST)) {
            urdma_tx_reset(s);
        }
        if (v & (CTRL_SW_RST | CTRL_RX_SW_RST)) {
            urdma_rx_reset(s);
        }
        break;
    case REG_TX_RPTR:
    case REG_RX_WPTR:
        break;
    case REG_TX_WPTR:
        s->regs[r] = v;
        urdma_tx(s);
        break;
    case REG_INTR:
        if (v & INTR_TX_CLR) {
            s->regs[r] &= ~INTR_TX_PENDING;
        }
        s->regs[r] = (s->regs[r] & INTR_RO) | (v & ~(INTR_RO | INTR_W1C));
        break;
    default:
        s->regs[r] = v;
        break;
    }
    urdma_update_irq(s);
}

static const MemoryRegionOps sstar_urdma_ops = {
    .read = sstar_urdma_read,
    .write = sstar_urdma_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

static void sstar_urdma_reset_hold(Object *obj, ResetType type)
{
    SStarUrdmaState *s = SSTAR_URDMA(obj);

    memset(s->regs, 0, sizeof(s->regs));
    urdma_tx_reset(s);
    urdma_rx_reset(s);
    qemu_irq_lower(s->irq);
}

static void sstar_urdma_realize(DeviceState *dev, Error **errp)
{
    SStarUrdmaState *s = SSTAR_URDMA(dev);

    if (!s->uart) {
        error_setg(errp, "'uart' link not set");
        return;
    }
}

static void sstar_urdma_init(Object *obj)
{
    SStarUrdmaState *s = SSTAR_URDMA(obj);

    memory_region_init_io(&s->iomem, obj, &sstar_urdma_ops, s,
                          TYPE_SSTAR_URDMA, SSTAR_URDMA_IOSIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
}

static const VMStateDescription vmstate_sstar_urdma = {
    .name = TYPE_SSTAR_URDMA,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT16_ARRAY(regs, SStarUrdmaState, SSTAR_URDMA_NUM_REGS),
        VMSTATE_BOOL(tx_first, SStarUrdmaState),
        VMSTATE_END_OF_LIST()
    }
};

static const Property sstar_urdma_props[] = {
    DEFINE_PROP_LINK("uart", SStarUrdmaState, uart, TYPE_SERIAL_MM,
                     SerialMM *),
    DEFINE_PROP_UINT64("dram-base", SStarUrdmaState, dram_base, 0x20000000),
};

static void sstar_urdma_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    ResettableClass *rc = RESETTABLE_CLASS(oc);

    dc->realize = sstar_urdma_realize;
    dc->vmsd = &vmstate_sstar_urdma;
    device_class_set_props(dc, sstar_urdma_props);
    rc->phases.hold = sstar_urdma_reset_hold;
}

static const TypeInfo sstar_urdma_type_info = {
    .name = TYPE_SSTAR_URDMA,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(SStarUrdmaState),
    .instance_init = sstar_urdma_init,
    .class_init = sstar_urdma_class_init,
};

static void sstar_urdma_register_types(void)
{
    type_register_static(&sstar_urdma_type_info);
}

type_init(sstar_urdma_register_types)
