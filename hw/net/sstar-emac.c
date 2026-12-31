/*
 * SigmaStar Infinity6C EMAC with its internal 10/100 PHY
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

/*
 * A 10/100 MAC with the AT91 register set (CTL, CFG, SR, TAR, TCR, TSR,
 * RBQP, RSR, ISR, IER, IDR, IMR, MAN, SA1 to SA4) at offsets below 0x100,
 * and the vendor's "JULIAN" registers from 0x100. Software reaches the
 * 32-bit register at offset X two ways:
 *
 *   RIU view (0x1F2A2000)   bits 15:0 at 2X, bits 31:16 at 2X + 4,
 *                           in the low half of each 4-byte slot
 *   X32 view (0x1F343C00)   the whole register at 2X, for X below 0x100
 *
 * RX: a ring of 8-byte descriptors at RBQP. Word 0 is the buffer's bus
 * address with bit 0 (done, the buffer is software's) and bit 1 (wrap,
 * the last descriptor); word 1 the status, bits 10:0 the length with the
 * 4-byte FCS. A frame goes to the next descriptor whose done bit is
 * clear; its status, then the done bit, are written and RCOM is set. If
 * the descriptor is software's the frame is dropped with RBNA.
 *
 * TX: a write of TCR sends TCR[10:0] bytes from the bus address in TAR,
 * less the 4 FCS bytes the buffer holds when TCR bit 15 (NCRC) is set,
 * and sets TCOM. The frame leaves at once.
 *
 * ISR is cleared by reading. IMR is 1 for a masked bit; IER clears its
 * bits, IDR sets them. The line is high while an unmasked ISR bit is
 * set, or while JULIAN 0x104 bit 7 (the RX-delay interrupt) and JULIAN
 * 0x108 bit 15 (its pending bit) are both set. A frame counts there, and
 * sets the pending bit, only while the interrupt is on: with it off, the
 * hardware stores the frame and says nothing until a later one comes with
 * it on again. On a wire a later one usually comes soon. Here a whole TCP
 * window comes at once, so frames wait outside while software that uses
 * this interrupt has it off.
 *
 * The PHY's IEEE registers are 16 bits each at 0x1F2A3000 + 4n; MAN
 * frames reach the same PHY at address 0. It reports a 100 Mbit/s
 * full-duplex link with negotiation complete whenever the network
 * backend's link is up. Bus addresses are CPU addresses less 0x20000000.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/misc/sstar-riu.h"
#include "hw/net/sstar-emac.h"
#include "migration/vmstate.h"
#include "net/eth.h"
#include "system/address-spaces.h"
#include "system/dma.h"
#include <zlib.h>

#define R_CTL           0x00
#define R_CFG           0x04
#define R_SR            0x08
#define R_TAR           0x0c
#define R_TCR           0x10
#define R_TSR           0x14
#define R_RBQP          0x18
#define R_RSR           0x20
#define R_ISR           0x24
#define R_IER           0x28
#define R_IDR           0x2c
#define R_IMR           0x30
#define R_MAN           0x34
#define R_STAT_FIRST    0x40
#define R_STAT_LAST     0x84
#define R_SA1L          0x98
#define R_SA1H          0x9c
#define R_SA4H          0xb4
#define R_TXQUEUE_CNT   0xd8
#define R_J104          0x104
#define R_J108          0x108
#define R_J148          0x148

#define CTL_RE          BIT(2)
#define CTL_TE          BIT(3)
#define CTL_CSR         BIT(5)

#define CFG_CAF         BIT(4)
#define CFG_NBC         BIT(5)

/* SR: bit 2 (IDLE) a management frame has ended; bit 0 reads 1 */
#define SR_VALUE        0x00000005

#define TCR_LEN         0x7ff
#define TCR_NCRC        BIT(15)

/* TSR idle: IDLE, BNQ, TBNQ, FBNQ and the four FIFO idle bits */
#define TSR_IDLE_BITS   0x00001f98
#define TSR_COMP        BIT(5)
#define TSR_W1C         0x00000067

#define RSR_REC         BIT(1)
#define RSR_BNA         BIT(3)
#define RSR_W1C         0x0000000f

#define INT_RCOM        BIT(1)
#define INT_RBNA        BIT(2)
#define INT_TCOM        BIT(7)

#define MAN_DATA        0x0000ffff
#define MAN_REGA(v)     extract32((v), 18, 5)
#define MAN_PHYA(v)     extract32((v), 23, 5)
#define MAN_RW(v)       extract32((v), 28, 2)
#define MAN_WRITE       1
#define MAN_READ        2

#define J104_RX_DELAY   BIT(7)
#define J104_RX_FRAMES  0x00ff0000  /* frames to an interrupt */
#define J108_PENDING    BIT(15)
#define J108_COUNT      0x00ff
#define J148_TXQ_COUNT  0x007f

#define DESC_DONE       BIT(0)
#define DESC_WRAP       BIT(1)
#define DESC_ADDR       0xfffffffc
#define RXS_UNICAST     BIT(29)
#define RXS_MULTICAST   BIT(30)
#define RXS_BROADCAST   BIT(31)

/* Each RX buffer holds 0x600 bytes: the frame, then its 4-byte FCS */
#define RXD_BUF_BYTES   0x600
/* A ring with no wrap bit is taken to end here */
#define RXD_RING_LIMIT  4096
#define FCS_LEN         4

/* PHY */
#define MII_BMCR        0
#define MII_BMSR        1
#define MII_ANAR        4
#define MII_ANLPAR      5
#define BMCR_RESET      BIT(15)
#define BMCR_ANRESTART  BIT(9)
#define BMCR_DEFAULT    0x3100      /* 100 Mbit/s, negotiation, full duplex */
#define BMSR_LINK       0x78ed      /* link up, negotiation complete */
#define BMSR_NOLINK     0x78c9
#define ANAR_DEFAULT    0x0de1
#define ANLPAR_LINK     0xc5e1      /* a partner with 100 full duplex */
#define PHY_ADDR        0

/*
 * The RX-delay interrupt is in use, in place of RCOM and with a number of
 * frames set, and off, as while a driver empties the ring
 */
static bool emac_rx_held(SStarEmacState *s)
{
    uint32_t j104 = s->regs[R_J104 / 4];

    return (j104 & J104_RX_FRAMES) && !(j104 & J104_RX_DELAY) &&
           (s->imr & INT_RCOM);
}

static void emac_update_irq(SStarEmacState *s)
{
    bool rx_delay = (s->regs[R_J104 / 4] & J104_RX_DELAY) &&
                    (s->regs[R_J108 / 4] & J108_PENDING);

    qemu_set_irq(s->irq, (s->isr & ~s->imr) || rx_delay);
}

static bool emac_link_up(SStarEmacState *s)
{
    return !qemu_get_queue(s->nic)->link_down;
}

static void phy_reset(SStarEmacState *s)
{
    memset(s->phy, 0, sizeof(s->phy));
    s->phy[MII_BMCR] = BMCR_DEFAULT;
    s->phy[MII_ANAR] = ANAR_DEFAULT;
}

static uint16_t phy_read(SStarEmacState *s, unsigned n)
{
    switch (n) {
    case MII_BMSR:
        return emac_link_up(s) ? BMSR_LINK : BMSR_NOLINK;
    case MII_ANLPAR:
        return emac_link_up(s) ? ANLPAR_LINK : 0;
    default:
        return n < SSTAR_EMAC_PHY_REGS ? s->phy[n] : 0;
    }
}

static void phy_write(SStarEmacState *s, unsigned n, uint16_t v)
{
    switch (n) {
    case MII_BMCR:
        if (v & BMCR_RESET) {
            phy_reset(s);
            return;
        }
        /* Negotiation ends at once */
        s->phy[n] = v & ~BMCR_ANRESTART;
        break;
    case MII_BMSR:
        /* Read-only; the vendor sets bit 2 before each read */
        break;
    default:
        if (n < SSTAR_EMAC_PHY_REGS) {
            s->phy[n] = v;
        }
        break;
    }
}

/* A management frame: the PHY answers at address 0, nothing elsewhere */
static uint32_t emac_man(SStarEmacState *s, uint32_t v)
{
    unsigned phya = MAN_PHYA(v), rega = MAN_REGA(v);

    switch (MAN_RW(v)) {
    case MAN_READ:
        /* not confirmed on silicon: no PHY at other addresses */
        v = (v & ~MAN_DATA) |
            (phya == PHY_ADDR ? phy_read(s, rega) : MAN_DATA);
        break;
    case MAN_WRITE:
        if (phya == PHY_ADDR) {
            phy_write(s, rega, v & MAN_DATA);
        }
        break;
    }
    return v;
}

static void emac_transmit(SStarEmacState *s)
{
    uint32_t len = s->regs[R_TCR / 4] & TCR_LEN;
    uint8_t buf[TCR_LEN + 1];

    if (!(s->regs[R_CTL / 4] & CTL_TE) || !len) {
        return;
    }
    dma_memory_read(&address_space_memory, s->regs[R_TAR / 4] + s->dram_base,
                    buf, len, MEMTXATTRS_UNSPECIFIED);
    if ((s->regs[R_TCR / 4] & TCR_NCRC) && len > FCS_LEN) {
        len -= FCS_LEN;
    }
    qemu_send_packet(qemu_get_queue(s->nic), buf, len);
    s->tsr |= TSR_COMP;
    s->isr |= INT_TCOM;
    emac_update_irq(s);
}

static uint32_t emac_reg_read(SStarEmacState *s, hwaddr off, uint32_t mask)
{
    uint32_t v;

    if (off >= R_STAT_FIRST && off <= R_STAT_LAST) {
        return 0;
    }
    switch (off) {
    case R_SR:
        return SR_VALUE;
    case R_TSR:
        return TSR_IDLE_BITS | s->tsr;
    case R_ISR:
        v = s->isr;
        s->isr &= ~mask;
        emac_update_irq(s);
        return v;
    case R_IMR:
        return s->imr;
    case R_TXQUEUE_CNT:
        return 0;
    case R_J108:
        /* not confirmed on silicon: clear on read */
        v = s->regs[off / 4];
        s->regs[off / 4] &= ~mask;
        emac_update_irq(s);
        return v;
    case R_J148:
        /* The new TX queue is always empty */
        return s->regs[off / 4] & ~J148_TXQ_COUNT;
    default:
        return s->regs[off / 4];
    }
}

/* A write of the bits in @mask; @last is true once the register is whole */
static void emac_reg_write(SStarEmacState *s, hwaddr off, uint32_t value,
                           uint32_t mask, bool last)
{
    uint32_t *r = &s->regs[off / 4];
    uint32_t old = *r;
    bool held = emac_rx_held(s);

    if (off >= R_STAT_FIRST && off <= R_STAT_LAST) {
        return;
    }
    switch (off) {
    case R_SR:
    case R_ISR:
    case R_IMR:
    case R_TXQUEUE_CNT:
    case R_J108:
        return;
    case R_TSR:
        s->tsr &= ~(value & mask & TSR_W1C);
        return;
    case R_RSR:
        *r &= ~(value & mask & RSR_W1C);
        return;
    case R_IER:
        s->imr &= ~(value & mask);
        break;
    case R_IDR:
        s->imr |= value & mask;
        break;
    default:
        *r = (old & ~mask) | (value & mask);
        break;
    }

    switch (off) {
    case R_CTL:
        *r &= ~CTL_CSR;
        if ((*r & CTL_RE) && !(old & CTL_RE)) {
            qemu_flush_queued_packets(qemu_get_queue(s->nic));
        }
        break;
    case R_TCR:
        if (mask & TCR_LEN) {
            emac_transmit(s);
        }
        break;
    case R_RBQP:
        s->rx_idx = 0;
        break;
    case R_MAN:
        if (last) {
            *r = emac_man(s, *r);
        }
        break;
    }
    if (held && !emac_rx_held(s)) {
        qemu_flush_queued_packets(qemu_get_queue(s->nic));
    }
    emac_update_irq(s);
}

/* RIU view: the 16-bit half of register 2 * (addr / 8) * 4 */
static uint64_t emac_riu_read(void *opaque, hwaddr addr, unsigned size)
{
    SStarEmacState *s = SSTAR_EMAC(opaque);
    unsigned r = SSTAR_RIU_REG(addr);
    hwaddr off = (r >> 1) * 4;
    unsigned shift = (r & 1) * 16;
    uint32_t mask = 0xffffu << shift;
    uint16_t half;

    /* A register that clears on a read loses only the bits returned */
    if ((addr & 3) >= 2) {
        return 0;
    }
    if (size == 1) {
        mask = 0xffu << (shift + (addr & 1) * 8);
    }
    half = emac_reg_read(s, off, mask) >> shift;
    return sstar_riu_slot_read(half, addr, size);
}

static void emac_riu_write(void *opaque, hwaddr addr, uint64_t value,
                           unsigned size)
{
    SStarEmacState *s = SSTAR_EMAC(opaque);
    unsigned r = SSTAR_RIU_REG(addr);
    hwaddr off = (r >> 1) * 4;
    unsigned shift = (r & 1) * 16;
    uint16_t half = s->regs[off / 4] >> shift;
    uint32_t mask;

    if ((addr & 3) >= 2) {
        return;
    }
    if (size == 1) {
        mask = 0xffu << (shift + (addr & 1) * 8);
    } else {
        mask = 0xffffu << shift;
    }
    half = sstar_riu_slot_write(half, addr, size, value);
    /* The vendor writes the low half first: the high half completes it */
    emac_reg_write(s, off, (uint32_t)half << shift, mask, r & 1);
}

static const MemoryRegionOps emac_riu_ops = {
    .read = emac_riu_read,
    .write = emac_riu_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

/*
 * X32 view: register X at 2X. Not confirmed on silicon: the words at
 * 2X + 4 read 0, and from 0x200 up the view holds what is written.
 */
static uint64_t emac_x32_read(void *opaque, hwaddr addr, unsigned size)
{
    SStarEmacState *s = SSTAR_EMAC(opaque);

    if (addr >= 0x200) {
        return s->x32_hi[(addr - 0x200) / 4];
    }
    if (addr & 4) {
        return 0;
    }
    return emac_reg_read(s, addr / 2, UINT32_MAX);
}

static void emac_x32_write(void *opaque, hwaddr addr, uint64_t value,
                           unsigned size)
{
    SStarEmacState *s = SSTAR_EMAC(opaque);

    if (addr >= 0x200) {
        s->x32_hi[(addr - 0x200) / 4] = value;
        return;
    }
    if (addr & 4) {
        return;
    }
    emac_reg_write(s, addr / 2, value, UINT32_MAX, true);
}

static const MemoryRegionOps emac_x32_ops = {
    .read = emac_x32_read,
    .write = emac_x32_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static uint64_t emac_phy_read(void *opaque, hwaddr addr, unsigned size)
{
    SStarEmacState *s = SSTAR_EMAC(opaque);

    return sstar_riu_slot_read(phy_read(s, SSTAR_RIU_REG(addr)), addr, size);
}

static void emac_phy_write(void *opaque, hwaddr addr, uint64_t value,
                           unsigned size)
{
    SStarEmacState *s = SSTAR_EMAC(opaque);
    unsigned n = SSTAR_RIU_REG(addr);

    if ((addr & 3) >= 2) {
        return;
    }
    phy_write(s, n, sstar_riu_slot_write(s->phy[n], addr, size, value));
}

static const MemoryRegionOps emac_phy_ops = {
    .read = emac_phy_read,
    .write = emac_phy_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

/* Unicast to SA1 to SA4, broadcast unless NBC, any multicast, or all */
static uint32_t emac_rx_filter(SStarEmacState *s, const uint8_t *buf)
{
    uint32_t cfg = s->regs[R_CFG / 4];

    if (is_broadcast_ether_addr(buf)) {
        return (cfg & (CFG_NBC | CFG_CAF)) == CFG_NBC ? 0 : RXS_BROADCAST;
    }
    if (is_multicast_ether_addr(buf)) {
        /* not confirmed on silicon: the hash is not checked */
        return RXS_MULTICAST;
    }
    for (int i = 0; i < 4; i++) {
        uint32_t lo = s->regs[(R_SA1L + 8 * i) / 4];
        uint32_t hi = s->regs[(R_SA1H + 8 * i) / 4];

        if (ldl_le_p(buf) == lo && lduw_le_p(buf + 4) == (hi & 0xffff)) {
            return RXS_UNICAST;
        }
    }
    return cfg & CFG_CAF ? RXS_UNICAST : 0;
}

static bool emac_can_receive(NetClientState *nc)
{
    SStarEmacState *s = qemu_get_nic_opaque(nc);

    return (s->regs[R_CTL / 4] & CTL_RE) && !emac_rx_held(s);
}

static ssize_t emac_receive(NetClientState *nc, const uint8_t *buf,
                            size_t size)
{
    SStarEmacState *s = qemu_get_nic_opaque(nc);
    uint8_t rxbuf[RXD_BUF_BYTES];
    size_t fill = sizeof(rxbuf);
    uint64_t desc;
    uint32_t w0, flags, len;

    if (!(s->regs[R_CTL / 4] & CTL_RE) || size < ETH_HLEN) {
        return size;
    }
    if (emac_rx_held(s)) {
        return 0;       /* a flush does not ask emac_can_receive() */
    }
    flags = emac_rx_filter(s, buf);
    if (!flags) {
        return size;
    }
    /* A short frame is padded to 60 bytes; a long one is cut to fit */
    if (!eth_pad_short_frame(rxbuf, &fill, buf, size)) {
        fill = MIN(size, RXD_BUF_BYTES - FCS_LEN);
        memcpy(rxbuf, buf, fill);
    }
    /* The FCS follows the frame and the length counts it */
    stl_le_p(rxbuf + fill, crc32(0, rxbuf, fill));
    len = fill + FCS_LEN;

    desc = s->regs[R_RBQP / 4] + 8ULL * s->rx_idx + s->dram_base;
    dma_memory_read(&address_space_memory, desc, &w0, 4,
                    MEMTXATTRS_UNSPECIFIED);
    w0 = le32_to_cpu(w0);
    if (w0 & DESC_DONE) {
        s->isr |= INT_RBNA;
        s->regs[R_RSR / 4] |= RSR_BNA;
        emac_update_irq(s);
        return size;
    }
    dma_memory_write(&address_space_memory, (w0 & DESC_ADDR) + s->dram_base,
                     rxbuf, len, MEMTXATTRS_UNSPECIFIED);
    flags = cpu_to_le32(flags | len);
    dma_memory_write(&address_space_memory, desc + 4, &flags, 4,
                     MEMTXATTRS_UNSPECIFIED);
    w0 = cpu_to_le32(w0 | DESC_DONE);
    dma_memory_write(&address_space_memory, desc, &w0, 4,
                     MEMTXATTRS_UNSPECIFIED);
    s->rx_idx = (le32_to_cpu(w0) & DESC_WRAP) ? 0
                : (s->rx_idx + 1) % RXD_RING_LIMIT;

    s->isr |= INT_RCOM;
    s->regs[R_RSR / 4] |= RSR_REC;
    if (s->regs[R_J104 / 4] & J104_RX_DELAY) {
        /*
         * A camera waits for J104_RX_FRAMES of them (not confirmed on
         * silicon but for 1) or for a time, bits 31:24 at about 0.15 ms a
         * count; here every frame counts
         */
        uint32_t j108 = s->regs[R_J108 / 4];

        s->regs[R_J108 / 4] = (j108 & ~J108_COUNT) | J108_PENDING |
                              ((j108 + 1) & J108_COUNT);
    }
    emac_update_irq(s);
    return size;
}

static void emac_set_link_status(NetClientState *nc)
{
    /* The PHY's registers follow the link; no interrupt */
}

static NetClientInfo emac_net_info = {
    .type = NET_CLIENT_DRIVER_NIC,
    .size = sizeof(NICState),
    .can_receive = emac_can_receive,
    .receive = emac_receive,
    .link_status_changed = emac_set_link_status,
};

static void sstar_emac_reset_hold(Object *obj, ResetType type)
{
    SStarEmacState *s = SSTAR_EMAC(obj);
    const uint8_t *mac = s->conf.macaddr.a;

    /* not confirmed on silicon: reset values 0 but these */
    memset(s->regs, 0, sizeof(s->regs));
    memset(s->x32_hi, 0, sizeof(s->x32_hi));
    s->regs[R_SA1L / 4] = ldl_le_p(mac);
    s->regs[R_SA1H / 4] = lduw_le_p(mac + 4);
    s->isr = 0;
    s->imr = UINT32_MAX;
    s->tsr = 0;
    s->rx_idx = 0;
    phy_reset(s);
    qemu_irq_lower(s->irq);
    /*
     * A frame refused in emac_receive() stops the queue until a flush, and
     * the state that a snapshot's load brings after this may never do one
     */
    qemu_flush_queued_packets(qemu_get_queue(s->nic));
}

static void sstar_emac_realize(DeviceState *dev, Error **errp)
{
    SStarEmacState *s = SSTAR_EMAC(dev);

    qemu_macaddr_default_if_unset(&s->conf.macaddr);
    s->nic = qemu_new_nic(&emac_net_info, &s->conf, TYPE_SSTAR_EMAC,
                          dev->id, &dev->mem_reentrancy_guard, s);
    qemu_format_nic_info_str(qemu_get_queue(s->nic), s->conf.macaddr.a);
}

static void sstar_emac_init(Object *obj)
{
    SStarEmacState *s = SSTAR_EMAC(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->riu_io, obj, &emac_riu_ops, s,
                          TYPE_SSTAR_EMAC ".riu", SSTAR_EMAC_RIU_SIZE);
    memory_region_init_io(&s->x32_io, obj, &emac_x32_ops, s,
                          TYPE_SSTAR_EMAC ".x32", SSTAR_EMAC_X32_SIZE);
    memory_region_init_io(&s->phy_io, obj, &emac_phy_ops, s,
                          TYPE_SSTAR_EMAC ".phy", SSTAR_EMAC_PHY_SIZE);
    sysbus_init_mmio(sbd, &s->riu_io);
    sysbus_init_mmio(sbd, &s->x32_io);
    sysbus_init_mmio(sbd, &s->phy_io);
    sysbus_init_irq(sbd, &s->irq);
}

static const VMStateDescription vmstate_sstar_emac = {
    .name = TYPE_SSTAR_EMAC,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, SStarEmacState, SSTAR_EMAC_NUM_REGS),
        VMSTATE_UINT32_ARRAY(x32_hi, SStarEmacState, SSTAR_EMAC_X32_HI_REGS),
        VMSTATE_UINT32(isr, SStarEmacState),
        VMSTATE_UINT32(imr, SStarEmacState),
        VMSTATE_UINT32(tsr, SStarEmacState),
        VMSTATE_UINT32(rx_idx, SStarEmacState),
        VMSTATE_UINT16_ARRAY(phy, SStarEmacState, SSTAR_EMAC_PHY_REGS),
        VMSTATE_END_OF_LIST()
    }
};

static const Property sstar_emac_props[] = {
    DEFINE_NIC_PROPERTIES(SStarEmacState, conf),
    DEFINE_PROP_UINT64("dram-base", SStarEmacState, dram_base, 0x20000000),
};

static void sstar_emac_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    ResettableClass *rc = RESETTABLE_CLASS(oc);

    dc->realize = sstar_emac_realize;
    dc->vmsd = &vmstate_sstar_emac;
    device_class_set_props(dc, sstar_emac_props);
    set_bit(DEVICE_CATEGORY_NETWORK, dc->categories);
    rc->phases.hold = sstar_emac_reset_hold;
}

static const TypeInfo sstar_emac_type_info = {
    .name = TYPE_SSTAR_EMAC,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(SStarEmacState),
    .instance_init = sstar_emac_init,
    .class_init = sstar_emac_class_init,
};

static void sstar_emac_register_types(void)
{
    type_register_static(&sstar_emac_type_info);
}

type_init(sstar_emac_register_types)
