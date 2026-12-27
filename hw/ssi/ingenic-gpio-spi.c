/*
 * SPI bus bit-banged on pads of an Ingenic GPIO controller
 *
 * What a vendor driver does on plain GPIOs when a chip's SPI is wired to
 * pads that are no SSI controller's (a lens driver on PB27 to PB30), the
 * counterpart of ingenic-gpio-i2c. "clk", "mosi", "miso" and "cs" are the
 * GPIO numbers (port * 32 + pad); "miso" and "cs" may be left out. The bus
 * is named after the device's id, or gpio-spi<clk> without one, and takes
 * devices with bus=.
 *
 * "mode" is the SPI mode (CPOL << 1 | CPHA); a bit is taken from MOSI on
 * the edge that mode samples on, rising for modes 0 and 3. Bytes go MSB
 * first, or LSB first with "lsb-first". A byte is exchanged with the
 * devices when its eighth bit is in, and the reply goes out on MISO from
 * the next bit on, one bit on each sampling edge: a slave that loads its
 * output register once a byte is complete, as RuiMeng's lens drivers do,
 * which put the first data bit on SOUT while the last command bit is
 * clocked. The bit count restarts at each edge of "cs", whose active level
 * is high with "cs-high" and low otherwise; clock edges while it is
 * inactive are ignored. "cs-invert" gives the devices the opposite level to
 * the pad's, for a board that inverts the line. MISO is driven only while
 * the chip is selected and idles high.
 *
 * The pins go to the SoC's GPIO controller: the one linked as "gpio", or
 * the only one there is.
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/module.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/sysbus.h"
#include "hw/gpio/ingenic-gpio.h"
#include "hw/ssi/ssi.h"
#include "migration/vmstate.h"
#include "qom/object.h"
#include "trace.h"

#define TYPE_INGENIC_GPIO_SPI "ingenic-gpio-spi"
OBJECT_DECLARE_SIMPLE_TYPE(IngenicGpioSpiState, INGENIC_GPIO_SPI)

enum { PAD_CLK, PAD_MOSI, PAD_CS };

struct IngenicGpioSpiState {
    DeviceState parent_obj;

    SSIBus *bus;
    DeviceState *gpio;
    qemu_irq miso_pull;
    int32_t clk, mosi, miso, cs;
    uint32_t mode;
    bool cs_high, cs_invert, lsb_first;

    bool clk_level, mosi_level, cs_level;
    uint8_t nbits, in, out;
};

static bool spi_selected(const IngenicGpioSpiState *s)
{
    return s->cs < 0 || s->cs_level == s->cs_high;
}

/* The level the devices' chip select lines get */
static bool spi_cs_for_devices(const IngenicGpioSpiState *s)
{
    bool level = s->cs < 0 ? s->cs_high : s->cs_level;

    return level != s->cs_invert;
}

static void spi_push_cs(IngenicGpioSpiState *s)
{
    BusChild *kid;
    bool level = spi_cs_for_devices(s);

    QTAILQ_FOREACH(kid, &BUS(s->bus)->children, sibling) {
        SSIPeripheral *p = SSI_PERIPHERAL(kid->child);

        if (p->spc->cs_polarity != SSI_CS_NONE) {
            qemu_set_irq(qdev_get_gpio_in_named(kid->child, SSI_GPIO_CS, 0),
                         level);
        }
    }
}

static void spi_present(IngenicGpioSpiState *s)
{
    bool level = true;

    if (s->miso_pull && spi_selected(s)) {
        level = extract32(s->out, s->lsb_first ? s->nbits : 7 - s->nbits, 1);
    }
    if (s->miso_pull) {
        qemu_set_irq(s->miso_pull, level);
    }
}

static void spi_sample(IngenicGpioSpiState *s)
{
    if (s->lsb_first) {
        s->in |= s->mosi_level << s->nbits;
    } else {
        s->in = s->in << 1 | s->mosi_level;
    }
    if (++s->nbits == 8) {
        spi_push_cs(s);
        s->out = ssi_transfer(s->bus, s->in);
        trace_ingenic_gpio_spi_byte(s->in, s->out);
        s->nbits = 0;
        s->in = 0;
    }
    spi_present(s);
}

static void spi_pads(void *opaque, int line, int level)
{
    IngenicGpioSpiState *s = opaque;
    bool sample_rising = !((s->mode >> 1) ^ (s->mode & 1));

    switch (line) {
    case PAD_MOSI:
        s->mosi_level = level;
        break;
    case PAD_CS:
        if (!!level != s->cs_level) {
            s->cs_level = level;
            s->nbits = 0;
            s->in = 0;
            s->out = 0;
            spi_push_cs(s);
            spi_present(s);
        }
        break;
    case PAD_CLK:
        if (!!level != s->clk_level) {
            s->clk_level = level;
            if (spi_selected(s) && !!level == sample_rising) {
                spi_sample(s);
            }
        }
        break;
    }
}

static void spi_realize(DeviceState *dev, Error **errp)
{
    IngenicGpioSpiState *s = INGENIC_GPIO_SPI(dev);
    g_autofree char *name = NULL;
    int32_t pin[3] = { s->clk, s->mosi, s->cs };
    bool ambiguous;
    uint32_t pins;

    if (!s->gpio) {
        Object *o = object_resolve_path_type("", TYPE_INGENIC_GPIO,
                                             &ambiguous);

        if (!o || ambiguous) {
            error_setg(errp, "no single Ingenic GPIO controller: "
                       "set the gpio link");
            return;
        }
        s->gpio = DEVICE(o);
    }
    if (!object_dynamic_cast(OBJECT(s->gpio), TYPE_INGENIC_GPIO)) {
        error_setg(errp, "gpio is not an %s", TYPE_INGENIC_GPIO);
        return;
    }
    pins = INGENIC_GPIO(s->gpio)->nr_ports * 32;
    if (s->clk < 0 || s->mosi < 0 || s->clk >= pins || s->mosi >= pins ||
        s->miso >= (int32_t)pins || s->cs >= (int32_t)pins ||
        s->clk == s->mosi || s->clk == s->miso || s->clk == s->cs ||
        s->mosi == s->miso || s->mosi == s->cs ||
        (s->miso >= 0 && s->miso == s->cs)) {
        error_setg(errp, "clk and mosi are GPIOs under %u; miso and cs are "
                   "too or left out; no two are the same", pins);
        return;
    }
    if (s->mode > 3) {
        error_setg(errp, "mode is 0 to 3");
        return;
    }

    name = dev->id ? g_strdup(dev->id) : g_strdup_printf("gpio-spi%d", s->clk);
    s->bus = ssi_create_bus(dev, name);

    qdev_init_gpio_in_named(dev, spi_pads, "pads", 3);
    for (int i = 0; i < 3; i++) {
        if (pin[i] >= 0) {
            qdev_connect_gpio_out_named(s->gpio, "pad", pin[i],
                                        qdev_get_gpio_in_named(dev, "pads",
                                                               i));
        }
    }
    if (s->miso >= 0) {
        s->miso_pull = qdev_get_gpio_in_named(s->gpio, "pull", s->miso);
    }
    /* a pad nothing drives reads high */
    s->clk_level = s->mosi_level = s->cs_level = true;
    spi_present(s);
}

static const Property spi_props[] = {
    DEFINE_PROP_LINK("gpio", IngenicGpioSpiState, gpio, TYPE_DEVICE,
                     DeviceState *),
    DEFINE_PROP_INT32("clk", IngenicGpioSpiState, clk, -1),
    DEFINE_PROP_INT32("mosi", IngenicGpioSpiState, mosi, -1),
    DEFINE_PROP_INT32("miso", IngenicGpioSpiState, miso, -1),
    DEFINE_PROP_INT32("cs", IngenicGpioSpiState, cs, -1),
    DEFINE_PROP_UINT32("mode", IngenicGpioSpiState, mode, 0),
    DEFINE_PROP_BOOL("cs-high", IngenicGpioSpiState, cs_high, false),
    DEFINE_PROP_BOOL("cs-invert", IngenicGpioSpiState, cs_invert, false),
    DEFINE_PROP_BOOL("lsb-first", IngenicGpioSpiState, lsb_first, false),
};

static const VMStateDescription vmstate_gpio_spi = {
    .name = TYPE_INGENIC_GPIO_SPI,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_BOOL(clk_level, IngenicGpioSpiState),
        VMSTATE_BOOL(mosi_level, IngenicGpioSpiState),
        VMSTATE_BOOL(cs_level, IngenicGpioSpiState),
        VMSTATE_UINT8(nbits, IngenicGpioSpiState),
        VMSTATE_UINT8(in, IngenicGpioSpiState),
        VMSTATE_UINT8(out, IngenicGpioSpiState),
        VMSTATE_END_OF_LIST()
    },
};

static void spi_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->desc = "SPI bus on Ingenic GPIO pads";
    dc->realize = spi_realize;
    dc->bus_type = TYPE_SYSTEM_BUS;
    dc->vmsd = &vmstate_gpio_spi;
    device_class_set_props(dc, spi_props);
    set_bit(DEVICE_CATEGORY_MISC, dc->categories);
}

static const TypeInfo spi_info = {
    .name = TYPE_INGENIC_GPIO_SPI,
    .parent = TYPE_DEVICE,
    .instance_size = sizeof(IngenicGpioSpiState),
    .class_init = spi_class_init,
};

static void spi_register_types(void)
{
    type_register_static(&spi_info);
}

type_init(spi_register_types)
