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
 *   0x01  bits 11:0 intr_threshold, RX bytes for the threshold interrupt
 *   0x08, 0x09   RX ring base; 0x0A RX ring size; 0x0B rx_buf_wptr (RO)
 *   0x0C  bits 3:0 rx_timeout
 *   0x0D  bit 0 rx_intr_clr (write 1), bit 1 rx_intr1_en (timeout),
 *         bit 2 rx_intr2_en (threshold), bits 4 and 5 rx_intr1 and
 *         rx_intr2 (RO), bit 7 rx_mcu_intr (RO); bit 8 tx_intr_clr
 *         (write 1), bit 9 tx_intr_en, bit 15 tx_mcu_intr (RO)
 *   0x14, 0x15   TX and RX ring base bits 35:32
 *
 * TX: in URDMA mode with TX enabled, a write of tx_buf_wptr sends the
 * ring's bytes up to and including that index: from index 0 for the
 * first transfer after a reset, else from the one after tx_buf_rptr.
 * tx_buf_rptr then equals tx_buf_wptr, and tx_mcu_intr sets; the line
 * is raised while it and tx_intr_en are set. The bytes leave at once.
 *
 * RX: in URDMA mode the UART's received bytes go to the RX ring, not to
 * its RX FIFO. With RX enabled each byte is stored at the index after
 * rx_buf_wptr, or at index 0 for the first byte after a reset, and
 * rx_buf_wptr then names it. The engine has no read pointer, so a full
 * ring is overwritten and input never waits. The threshold interrupt
 * sets once intr_threshold bytes have come since the last clear; the
 * timeout interrupt sets when the line has been idle for rx_timeout + 1
 * character times after a byte. Each sets only while enabled; either
 * sets rx_mcu_intr, and rx_intr_clr clears all three. In URDMA mode with
 * RX off, input waits. Out of URDMA mode, input goes to the UART core.
 *
 * The line is raised while rx_mcu_intr is set, or tx_mcu_intr and
 * tx_intr_en are. The other registers hold what is written.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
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
#define REG_THRESHOLD       0x01
#define REG_RX_BASE_H       0x08
#define REG_RX_BASE_L       0x09
#define REG_RX_SIZE         0x0a
#define REG_RX_WPTR         0x0b
#define REG_RX_TIMEOUT      0x0c
#define REG_INTR            0x0d
#define REG_TX_BASE_MSB     0x14
#define REG_RX_BASE_MSB     0x15

#define CTRL_SW_RST         BIT(0)
#define CTRL_MODE           BIT(1)
#define CTRL_TX_EN          BIT(2)
#define CTRL_RX_EN          BIT(3)
#define CTRL_TX_SW_RST      BIT(6)
#define CTRL_RX_SW_RST      BIT(7)
#define CTRL_BUSY           (BIT(12) | BIT(13))

#define INTR_RX_CLR         BIT(0)
#define INTR_RX_TO_EN       BIT(1)
#define INTR_RX_TH_EN       BIT(2)
#define INTR_RX_TO          BIT(4)
#define INTR_RX_TH          BIT(5)
#define INTR_RX_PENDING     BIT(7)
#define INTR_RX_STATUS      (INTR_RX_TO | INTR_RX_TH | INTR_RX_PENDING)
#define INTR_TX_CLR         BIT(8)
#define INTR_TX_EN          BIT(9)
#define INTR_TX_PENDING     BIT(15)
#define INTR_RO             (INTR_RX_STATUS | INTR_TX_PENDING)
#define INTR_W1C            (INTR_RX_CLR | INTR_TX_CLR)

#define SIZE_MASK           0x1fff
#define THRESHOLD_MASK      0x0fff
#define RX_TIMEOUT_MASK     0x000f

/* A character time when the UART core has none: 10 bits at 115200 */
#define CHAR_TIME_NS        86806

static void urdma_update_irq(SStarUrdmaState *s)
{
    uint16_t intr = s->regs[REG_INTR];

    qemu_set_irq(s->irq, (intr & INTR_RX_PENDING) ||
                         ((intr & INTR_TX_PENDING) && (intr & INTR_TX_EN)));
}

static void urdma_tx_reset(SStarUrdmaState *s)
{
    s->regs[REG_TX_RPTR] = 0;
    s->tx_first = true;
}

static void urdma_rx_reset(SStarUrdmaState *s)
{
    s->regs[REG_RX_WPTR] = 0;
    s->regs[REG_INTR] &= ~INTR_RX_STATUS;
    s->rx_first = true;
    s->rx_count = 0;
    timer_del(s->rx_timer);
}

static bool urdma_mode(SStarUrdmaState *s)
{
    return s->regs[REG_CTRL] & CTRL_MODE;
}

static bool urdma_rx_on(SStarUrdmaState *s)
{
    return (s->regs[REG_CTRL] & (CTRL_MODE | CTRL_RX_EN)) ==
           (CTRL_MODE | CTRL_RX_EN);
}

/* Set an RX status bit if its enable is on: not confirmed on silicon */
static void urdma_rx_status(SStarUrdmaState *s, uint16_t en, uint16_t bit)
{
    if (s->regs[REG_INTR] & en) {
        s->regs[REG_INTR] |= bit | INTR_RX_PENDING;
    }
}

static void urdma_rx_timeout(void *opaque)
{
    SStarUrdmaState *s = opaque;

    urdma_rx_status(s, INTR_RX_TO_EN, INTR_RX_TO);
    urdma_update_irq(s);
}

static void urdma_rx(SStarUrdmaState *s, const uint8_t *buf, int len)
{
    uint32_t size = (s->regs[REG_RX_SIZE] & SIZE_MASK) * 8;
    uint64_t base = ((uint64_t)(s->regs[REG_RX_BASE_MSB] & 0xf) << 32 |
                     (uint32_t)s->regs[REG_RX_BASE_H] << 16 |
                     s->regs[REG_RX_BASE_L]) + s->dram_base;
    uint32_t threshold = s->regs[REG_THRESHOLD] & THRESHOLD_MASK;
    int64_t char_ns = s->uart->serial.char_transmit_time;

    if (!size) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: %d bytes received with no RX "
                      "ring set\n", __func__, len);
        return;
    }
    for (int i = 0; i < len; i++) {
        uint32_t idx = s->rx_first ? 0 : (s->regs[REG_RX_WPTR] + 1) % size;

        dma_memory_write(&address_space_memory, base + idx, &buf[i], 1,
                         MEMTXATTRS_UNSPECIFIED);
        s->regs[REG_RX_WPTR] = idx;
        s->rx_first = false;
        s->rx_count++;
    }
    /* A threshold of 0 never fires: not confirmed on silicon */
    if (threshold && s->rx_count >= threshold) {
        urdma_rx_status(s, INTR_RX_TH_EN, INTR_RX_TH);
    }
    if (char_ns <= 0) {
        char_ns = CHAR_TIME_NS;
    }
    timer_mod(s->rx_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
              char_ns * ((s->regs[REG_RX_TIMEOUT] & RX_TIMEOUT_MASK) + 1));
    urdma_update_irq(s);
}

/*
 * The URDMA sits between the console's character device and the UART
 * core: in URDMA mode it takes the input, otherwise it hands it on.
 */
static int urdma_can_read(void *opaque)
{
    SStarUrdmaState *s = opaque;

    if (!urdma_mode(s)) {
        return s->core_can_read ? s->core_can_read(s->core_opaque) : 0;
    }
    return urdma_rx_on(s) ? 256 : 0;
}

static void urdma_read(void *opaque, const uint8_t *buf, int len)
{
    SStarUrdmaState *s = opaque;

    if (!urdma_mode(s)) {
        if (s->core_read) {
            s->core_read(s->core_opaque, buf, len);
        }
        return;
    }
    if (urdma_rx_on(s)) {
        urdma_rx(s, buf, len);
    }
}

static void urdma_event(void *opaque, QEMUChrEvent event)
{
    SStarUrdmaState *s = opaque;

    if (s->core_event) {
        s->core_event(s->core_opaque, event);
    }
}

static int urdma_be_change(void *opaque);

static void urdma_take_input(SStarUrdmaState *s)
{
    CharFrontend *fe = &s->uart->serial.chr;

    if (!qemu_chr_fe_backend_connected(fe)) {
        return;
    }
    s->core_can_read = fe->chr_can_read;
    s->core_read = fe->chr_read;
    s->core_event = fe->chr_event;
    s->core_be_change = fe->chr_be_change;
    s->core_opaque = fe->opaque;
    qemu_chr_fe_set_handlers(fe, urdma_can_read, urdma_read, urdma_event,
                             urdma_be_change, s, NULL, true);
}

static int urdma_be_change(void *opaque)
{
    SStarUrdmaState *s = opaque;
    int ret = 0;

    /* The core sets its own handlers again; take them back */
    if (s->core_be_change) {
        ret = s->core_be_change(s->core_opaque);
    }
    urdma_take_input(s);
    return ret;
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
        /* The input may go somewhere else now, or may flow again */
        qemu_chr_fe_accept_input(&s->uart->serial.chr);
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
        if (v & INTR_RX_CLR) {
            s->regs[r] &= ~INTR_RX_STATUS;
            s->rx_count = 0;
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
    s->rx_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, urdma_rx_timeout, s);
    urdma_take_input(s);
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
        VMSTATE_BOOL(rx_first, SStarUrdmaState),
        VMSTATE_UINT32(rx_count, SStarUrdmaState),
        VMSTATE_TIMER_PTR(rx_timer, SStarUrdmaState),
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
