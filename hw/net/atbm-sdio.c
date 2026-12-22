/*
 * AltoBeam ATBM60xx Wi-Fi on SDIO
 *
 * Function 1's host interface registers: configuration and control, the
 * message queue, and ports onto the chip memory through an address
 * register. The firmware behind them is atbm-wifi.c.
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "hw/sd/sdio.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "migration/vmstate.h"
#include "system/runstate.h"
#include "atbm-wifi.h"
#include "trace.h"

#define TYPE_ATBM_SDIO "atbm-sdio"
OBJECT_DECLARE_TYPE(AtbmSdioState, AtbmSdioClass, ATBM_SDIO)

/*
 * Host interface registers, at function 1 address (register * 4); bits
 * 6-12 carry a buffer id the driver rotates through on queue transfers
 */
enum {
    HIF_CONFIG,
    HIF_CONTROL,
    HIF_QUEUE,
    HIF_AHB_DPORT,
    HIF_SRAM_BASE,
    HIF_SRAM_DPORT,
    HIF_TSET_GEN,
    HIF_FRAME_OUT,
    HIF_NREGS,
};

#define CONFIG_AHB_PFETCH       BIT(11)
#define CONFIG_APB_PFETCH       BIT(13)
#define CONFIG_CPU_RESET        BIT(14)
#define CONFIG_IRQ_ENABLE       (BIT(16) | BIT(17))

#define CONTROL_WUP             BIT(12)
#define CONTROL_RDY             BIT(13)

/* the driver packs several messages into a transfer, 256-byte aligned */
#define TX_ALIGN                256

typedef struct AtbmSdioChip {
    const char *name;
    const char *desc;
    uint16_t device;
    uint8_t func_class;
    uint8_t chip_id;
    bool wifi6;
    bool ble;
    bool ble_cnf;
    uint8_t efuse_index;
    uint8_t efuse;
    uint32_t excap;
    uint8_t trims[9];
    bool wide_hdr;
    bool xmit_offset;
    bool rtos;
    bool hera;
    bool iot_only;
    bool mcu;
} AtbmSdioChip;

struct AtbmSdioClass {
    SDIOCardClass parent_class;
    ResettablePhases parent_phases;

    const AtbmSdioChip *chip;
};

/*
 * AresB, Hera (the 6041; its driver is the 6031's, taking chip versions
 * 0x64 and 0x65 as HERA), then the Wi-Fi 6 dies Cronus and Oceanus. The
 * ATBM6162S in a Wyze Pan v4 enumerates as 007a:6011 with function class
 * 0, the only ID its vendor's driver and thingino's bind.
 */
static const AtbmSdioChip atbm_sdio_chips[] = {
    {
        .name = "atbm6031", .desc = "AltoBeam ATBM6031 SDIO Wi-Fi",
        .device = 0x6011, .func_class = 0x07, .chip_id = 0x49,
    }, {
        /*
         * The 6031X die: the driver tells it by efuse bit 9 set and bit 153
         * clear (fwio.c atbm_check_aresLite_type), and then starts the BLE
         * host when it loaded the combined firmware
         */
        .name = "atbm6031x", .desc = "AltoBeam ATBM6031X SDIO Wi-Fi and BLE",
        .device = 0x6011, .func_class = 0x07, .chip_id = 0x49,
        .ble = true, .ble_cnf = true, .efuse_index = 1, .efuse = BIT(1),
    }, {
        .name = "atbm6041", .desc = "AltoBeam ATBM6041 SDIO Wi-Fi",
        .device = 0x6011, .func_class = 0x07, .chip_id = 0x64,
        .hera = true,
    }, {
        .name = "atbm6441", .desc = "AltoBeam ATBM6441 SDIO Wi-Fi and MCU",
        .device = 0x6011, .func_class = 0x07, .chip_id = 0x64,
        .hera = true, .iot_only = true, .mcu = true,
    }, {
        .name = "atbm6461", .desc = "AltoBeam ATBM6461 SDIO Wi-Fi and MCU",
        .device = 0x6011, .func_class = 0x07, .chip_id = 0xb3,
        .hera = true, .iot_only = true, .wide_hdr = true, .xmit_offset = true,
        .rtos = true,
    }, {
        .name = "atbm6062s", .desc = "AltoBeam ATBM6062S SDIO Wi-Fi",
        .device = 0x6051, .func_class = 0x07, .chip_id = 0x5a,
        .wifi6 = true,
    }, {
        .name = "atbm6162s", .desc = "AltoBeam ATBM6162S SDIO Wi-Fi",
        .device = 0x6011, .func_class = 0x00, .chip_id = 0x30,
        .wifi6 = true, .excap = 2,
        /*
         * efuse_headr as a Pan v4's driver logs it: version 5,
         * dcxo_trim 0x38, delta gains 5, 6, 6, Tj_room 0x25, bias trim 0,
         * supply select 0; the leading "specific" byte is not logged (0)
         */
        .trims = { 0, 5, 0x38, 5, 6, 6, 0x25, 0, 0 },
    },
};

struct AtbmSdioState {
    SDIOCard parent_obj;

    AtbmCore core;
    uint32_t reg[HIF_NREGS];
    /* "ignore" or "soc-reset": what the 6461's own reboot does to the SoC */
    char *on_chip_reset;
    bool soc_reset;
};

static void atbm_sdio_update_irq(AtbmCore *c)
{
    AtbmSdioState *s = container_of(c, AtbmSdioState, core);

    sdio_card_set_irq(SDIO_CARD(s), 1, atbm_core_peek(c) &&
                      (s->reg[HIF_CONFIG] & CONFIG_IRQ_ENABLE));
}

/* CONTROL: the next message's length, in 16-bit words, split 14:13 / 11:0 */
static uint32_t atbm_sdio_control(AtbmSdioState *s)
{
    GByteArray *m = atbm_core_peek(&s->core);
    uint32_t words = m ? (m->len + 1) / 2 : 0;

    return s->reg[HIF_CONTROL] | (words & 0x0fff) | ((words >> 12) & 3) << 14;
}

/*
 * The host reads the next message padded to its transfer, whose last
 * 16 bits carry CONTROL again: the length of the one after
 */
static void atbm_sdio_pop(AtbmSdioState *s, uint8_t *buf, size_t len)
{
    GByteArray *m = atbm_core_pop(&s->core);

    trace_atbm_queue_read(len, atbm_sdio_control(s));
    memset(buf, 0, len);
    if (m) {
        memcpy(buf, m->data, MIN(m->len, len));
        g_byte_array_unref(m);
    }
    if (len >= 2) {
        stw_le_p(buf + len - 2, atbm_sdio_control(s));
    }
    atbm_sdio_update_irq(&s->core);
}

/*
 * Messages from the host, each on a TX_ALIGN boundary: a flag word, then
 * the length and id. The Wi-Fi 6 drivers put 24 more bytes before those.
 */
static void atbm_sdio_take(AtbmSdioState *s, const uint8_t *buf, size_t len)
{
    size_t hdr = s->core.wide_hdr ? 32 : 8;
    size_t off, mlen;

    trace_atbm_queue_write(len);

    for (off = 0; off + hdr <= len; off += ROUND_UP(mlen, TX_ALIGN)) {
        mlen = lduw_le_p(buf + off + hdr - 4);
        if (mlen < hdr || off + mlen > len) {
            break;
        }
        atbm_core_wsm(&s->core, lduw_le_p(buf + off + hdr - 2),
                      buf + off + hdr, mlen - hdr);
    }
}

/* The data ports: bytes from the address in SRAM_BASE onwards */
static void atbm_sdio_mem_read(AtbmSdioState *s, uint8_t *buf, size_t len)
{
    uint32_t base = s->reg[HIF_SRAM_BASE];

    for (size_t i = 0; i < len; i++) {
        uint32_t a = base + i;

        buf[i] = atbm_core_read32(&s->core, a & ~3) >> (8 * (a & 3));
    }
    trace_atbm_mem_read(base, len, len >= 4 ? ldl_le_p(buf) : buf[0]);
}

static void atbm_sdio_mem_write(AtbmSdioState *s, const uint8_t *buf,
                                size_t len)
{
    uint32_t base = s->reg[HIF_SRAM_BASE];

    trace_atbm_mem_write(base, len, len >= 4 ? ldl_le_p(buf) : buf[0]);
    if (len == 4 && !(base & 3)) {
        atbm_core_write32(&s->core, base, ldl_le_p(buf));
        return;
    }
    for (size_t i = 0; i < len; i++) {
        uint32_t a = base + i;
        uint32_t w = atbm_core_read32(&s->core, a & ~3);
        unsigned sh = 8 * (a & 3);

        atbm_core_write32(&s->core, a & ~3,
                          (w & ~(0xffu << sh)) | buf[i] << sh);
    }
}

static void atbm_sdio_reg_write(AtbmSdioState *s, unsigned reg, uint32_t val)
{
    uint32_t old = s->reg[reg];

    trace_atbm_reg_write(reg, val);
    switch (reg) {
    case HIF_CONFIG:
        /* a prefetch is done as soon as it is asked for */
        s->reg[reg] = val & ~(CONFIG_AHB_PFETCH | CONFIG_APB_PFETCH);
        if (!(old & CONFIG_CPU_RESET) && (val & CONFIG_CPU_RESET)) {
            atbm_core_hold(&s->core);
        } else if ((old & CONFIG_CPU_RESET) && !(val & CONFIG_CPU_RESET)) {
            atbm_core_run(&s->core);
        }
        atbm_sdio_update_irq(&s->core);
        break;
    case HIF_CONTROL:
        /* asked to wake, the device is ready at once */
        s->reg[reg] = val & CONTROL_WUP ? CONTROL_WUP | CONTROL_RDY
                                        : old & CONTROL_RDY;
        break;
    default:
        s->reg[reg] = val;
        break;
    }
}

static uint32_t atbm_sdio_reg_read(AtbmSdioState *s, unsigned reg)
{
    uint32_t val = reg == HIF_CONTROL ? atbm_sdio_control(s) : s->reg[reg];

    trace_atbm_reg_read(reg, val);
    return val;
}

static void atbm_sdio_read(SDIOCard *card, unsigned fn, uint32_t addr,
                           bool incr, uint8_t *buf, size_t len)
{
    AtbmSdioState *s = ATBM_SDIO(card);
    unsigned reg = (addr & 0x1f) >> 2;

    switch (reg) {
    case HIF_QUEUE:
        atbm_sdio_pop(s, buf, len);
        return;
    case HIF_AHB_DPORT:
    case HIF_SRAM_DPORT:
        atbm_sdio_mem_read(s, buf, len);
        return;
    }
    for (size_t i = 0; i < len; i++) {
        uint32_t a = (addr & 0x1f) + (incr ? i : 0);

        buf[i] = atbm_sdio_reg_read(s, (a >> 2) % HIF_NREGS) >> (8 * (a & 3));
    }
}

static void atbm_sdio_write(SDIOCard *card, unsigned fn, uint32_t addr,
                            bool incr, const uint8_t *buf, size_t len)
{
    AtbmSdioState *s = ATBM_SDIO(card);
    unsigned reg = (addr & 0x1f) >> 2;
    uint32_t val;

    switch (reg) {
    case HIF_QUEUE:
        atbm_sdio_take(s, buf, len);
        return;
    case HIF_AHB_DPORT:
    case HIF_SRAM_DPORT:
        atbm_sdio_mem_write(s, buf, len);
        return;
    }
    if (len >= 4 && !(addr & 3)) {
        atbm_sdio_reg_write(s, reg, ldl_le_p(buf));
        return;
    }
    /* a CMD52 writes one byte of a register */
    for (size_t i = 0; i < len; i++) {
        uint32_t a = (addr & 0x1f) + (incr ? i : 0);
        unsigned r = (a >> 2) % HIF_NREGS, sh = 8 * (a & 3);

        val = (s->reg[r] & ~(0xffu << sh)) | buf[i] << sh;
        atbm_sdio_reg_write(s, r, val);
    }
}

/*
 * A Hera part's own firmware is up shortly after power: a host that
 * downloads firmware holds the CPU first, which cancels this
 */
static void atbm_sdio_power_on(AtbmSdioState *s)
{
    if (s->core.hera) {
        atbm_core_run(&s->core);
    }
}

/*
 * The host resets the I/O side of the card (RES in the CCCR), as Linux
 * does before it enumerates one. The other chips come out of it with the
 * CPU held, to wait for firmware. A Hera part's own firmware is not
 * restarted by it: the IoT firmware sends its startup indication once,
 * when it brings the interface up for a host it woke (HIF_sdio_setup() in
 * its SDK), and the host finds that one after the reset.
 */
static void atbm_sdio_io_reset(SDIOCard *card)
{
    AtbmSdioState *s = ATBM_SDIO(card);

    memset(s->reg, 0, sizeof(s->reg));
    if (!s->core.hera) {
        atbm_core_hold(&s->core);
    }
    atbm_sdio_update_irq(&s->core);
}

/*
 * The 6461's RTOS rebooted the chip (its master watchdog). On the camera
 * the pad that holds the SoC's supply falls with the chip, so the SoC
 * starts over too, which resets this card with the rest. A SoC that keeps
 * its power sees the firmware start again: the interface's registers at
 * their reset values and a new startup indication.
 */
static void atbm_sdio_chip_reset(AtbmCore *c)
{
    AtbmSdioState *s = container_of(c, AtbmSdioState, core);

    if (s->soc_reset) {
        qemu_system_reset_request(SHUTDOWN_CAUSE_GUEST_RESET);
        return;
    }
    memset(s->reg, 0, sizeof(s->reg));
    atbm_core_hold(c);
    atbm_sdio_power_on(s);
}

/* Power on */
static void atbm_sdio_reset_hold(Object *obj, ResetType type)
{
    AtbmSdioClass *ac = ATBM_SDIO_GET_CLASS(obj);
    AtbmSdioState *s = ATBM_SDIO(obj);

    if (ac->parent_phases.hold) {
        ac->parent_phases.hold(obj, type);
    }
    atbm_core_hold(&s->core);
    atbm_sdio_power_on(s);
}

static void atbm_sdio_realize(DeviceState *dev, Error **errp)
{
    AtbmSdioState *s = ATBM_SDIO(dev);

    if (!s->on_chip_reset || !strcmp(s->on_chip_reset, "soc-reset")) {
        s->soc_reset = true;
    } else if (strcmp(s->on_chip_reset, "ignore")) {
        error_setg(errp, "\"on-chip-reset\" is ignore or soc-reset, not "
                   "\"%s\"", s->on_chip_reset);
        return;
    }
    if (atbm_core_realize(&s->core, errp)) {
        if (s->core.mcu) {
            atbm_mcu_realize(&s->core);
        }
        if (s->core.rtos) {
            atbm_rtos_boot(&s->core);
        }
        atbm_sdio_power_on(s);
    }
}

static void atbm_sdio_unrealize(DeviceState *dev)
{
    AtbmSdioState *s = ATBM_SDIO(dev);

    if (s->core.mcu) {
        atbm_mcu_unrealize(&s->core);
    }
    atbm_core_unrealize(&s->core);
}

static void atbm_sdio_init(Object *obj)
{
    AtbmSdioState *s = ATBM_SDIO(obj);
    const AtbmSdioChip *chip = ATBM_SDIO_GET_CLASS(obj)->chip;

    s->core.dev = DEVICE(obj);
    s->core.notify = atbm_sdio_update_irq;
    s->core.chip_reset = atbm_sdio_chip_reset;
    s->core.chip_id = chip->chip_id;
    s->core.wifi6 = chip->wifi6;
    s->core.ble = chip->wifi6 || chip->ble;
    s->core.ble_cnf = chip->ble_cnf;
    s->core.efuse[chip->efuse_index] = chip->efuse;
    s->core.excap = chip->excap;
    memcpy(s->core.trims, chip->trims, sizeof(s->core.trims));
    s->core.rtos = chip->rtos;
    s->core.xmit_offset = chip->xmit_offset;
    s->core.wide_hdr = chip->wifi6 || chip->wide_hdr;
    s->core.hera = chip->hera;
    s->core.iot_only = chip->iot_only;
    atbm_core_init(&s->core);
    if (chip->mcu) {
        atbm_mcu_init(&s->core);
    }
}

static void atbm_sdio_finalize(Object *obj)
{
    AtbmSdioState *s = ATBM_SDIO(obj);

    if (s->core.mcu) {
        atbm_mcu_finalize(&s->core);
    }
    atbm_core_finalize(&s->core);
}

static const Property atbm_sdio_props[] = {
    DEFINE_ATBM_PROPERTIES(AtbmSdioState, core),
    /* what the 6441's MCU shows the SoC: its UART and the battery it reports */
    DEFINE_PROP_CHR("chardev", AtbmSdioState, core.uart),
    DEFINE_PROP_UINT8("battery", AtbmSdioState, core.battery, 100),
    DEFINE_PROP_UINT16("battery-mv", AtbmSdioState, core.battery_mv, 4100),
    DEFINE_PROP_BOOL("charging", AtbmSdioState, core.charging, false),
    /* the 6461's master watchdog: its period, and what its expiry does */
    DEFINE_PROP_UINT32("mcu-wdt-ms", AtbmSdioState, core.mcu_wdt_ms, 12000),
    DEFINE_PROP_STRING("on-chip-reset", AtbmSdioState, on_chip_reset),
};

static const VMStateDescription atbm_sdio_vmstate = {
    .name = TYPE_ATBM_SDIO,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_SDIO_CARD(parent_obj, AtbmSdioState),
        VMSTATE_UINT32_ARRAY(reg, AtbmSdioState, HIF_NREGS),
        VMSTATE_ATBM_CORE(core, AtbmSdioState),
        VMSTATE_END_OF_LIST()
    },
};

static void atbm_sdio_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    ResettableClass *rc = RESETTABLE_CLASS(oc);
    SDIOCardClass *sc = SDIO_CARD_CLASS(oc);

    dc->realize = atbm_sdio_realize;
    dc->unrealize = atbm_sdio_unrealize;
    resettable_class_set_parent_phases(rc, NULL, atbm_sdio_reset_hold, NULL,
                                       &ATBM_SDIO_CLASS(oc)->parent_phases);
    dc->vmsd = &atbm_sdio_vmstate;
    device_class_set_props(dc, atbm_sdio_props);
    set_bit(DEVICE_CATEGORY_NETWORK, dc->categories);

    sc->vendor = 0x007a;
    sc->num_funcs = 1;
    sc->max_blksz = 512;
    sc->read = atbm_sdio_read;
    sc->write = atbm_sdio_write;
    sc->io_reset = atbm_sdio_io_reset;
}

static void atbm_sdio_chip_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    SDIOCardClass *sc = SDIO_CARD_CLASS(oc);
    const AtbmSdioChip *chip = data;

    ATBM_SDIO_CLASS(oc)->chip = chip;
    dc->desc = chip->desc;
    sc->device = chip->device;
    sc->func_class = chip->func_class;
}

static void atbm_sdio_register_types(void)
{
    static const TypeInfo atbm_sdio_info = {
        .name           = TYPE_ATBM_SDIO,
        .parent         = TYPE_SDIO_CARD,
        .instance_size  = sizeof(AtbmSdioState),
        .instance_init  = atbm_sdio_init,
        .instance_finalize = atbm_sdio_finalize,
        .class_size     = sizeof(AtbmSdioClass),
        .class_init     = atbm_sdio_class_init,
        .abstract       = true,
    };

    type_register_static(&atbm_sdio_info);
    for (size_t i = 0; i < ARRAY_SIZE(atbm_sdio_chips); i++) {
        const TypeInfo ti = {
            .name       = atbm_sdio_chips[i].name,
            .parent     = TYPE_ATBM_SDIO,
            .class_init = atbm_sdio_chip_class_init,
            .class_data = &atbm_sdio_chips[i],
        };

        type_register_static(&ti);
    }
}

type_init(atbm_sdio_register_types)
