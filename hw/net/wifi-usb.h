/*
 * What the USB Wi-Fi chip models of the Ralink lineage (MT7601U, RT5370)
 * have in common: the bulk pipes, the access point on the air and the
 * chip's own BSS, none of which depends on a register map
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_NET_WIFI_USB_H
#define HW_NET_WIFI_USB_H

#include "net/net.h"
#include "hw/usb/usb.h"
#include "hw/net/wifi-ap.h"
#include "hw/net/wifi-client.h"
#include "wifi-vmstate.h"

#define WIFI_USB_OUTS           6
#define WIFI_USB_RX_QUEUE_MAX   64
#define WIFI_USB_BEACON_MS      102

typedef struct WifiUsb WifiUsb;

typedef struct WifiUsbOps {
    /*
     * A frame heard on the channel the chip is tuned to, from the access
     * point or from the client of the chip's own BSS; @protected says the
     * air carried it encrypted
     */
    void (*rx)(void *opaque, const uint8_t *frame, size_t len,
               bool protected);
    /* One bulk OUT transfer of endpoint index @ep, whole */
    void (*out)(void *opaque, unsigned ep, uint8_t *data, size_t len);
    /*
     * The bytes a transfer on @ep is to carry, from what has arrived, or
     * 0 while that is not known; a short packet ends it as well
     */
    size_t (*out_len)(void *opaque, const uint8_t *data, size_t len);
    /* Every beacon interval, after the access point's beacon was heard */
    void (*tick)(void *opaque);
} WifiUsbOps;

struct WifiUsb {
    /* the device's properties */
    NICConf conf;
    NICConf client_conf;

    NICState *nic;
    WifiAP ap;
    NICState *client_nic;
    WifiClient client;
    QEMUTimer *beacon;

    uint8_t channel;
    uint64_t ptk_pn, gtk_pn;    /* the AP's packet numbers, as sent */

    /* the chip's own BSS, as its beacon names it */
    bool bcn;
    MACAddr bcn_bssid;
    uint8_t bcn_ssid[32];
    uint8_t bcn_ssid_len;

    GByteArray *out[WIFI_USB_OUTS];
    GQueue rx;                  /* units for bulk IN 0 */
    GQueue rsp;                 /* units for bulk IN 1 */
    GByteArray *in[2];          /* the transfer each IN endpoint is giving */
    uint32_t in_off[2];

    const WifiUsbOps *ops;
    void *opaque;
};

extern const VMStateDescription vmstate_wifi_usb;

/* The checks a load needs and the flush that lets the backends flow */
int wifi_usb_post_load(WifiUsb *wu);

#define VMSTATE_WIFI_USB(_f, _s)                                        \
    VMSTATE_STRUCT(_f, _s, 0, vmstate_wifi_usb, WifiUsb)

void wifi_usb_init(WifiUsb *wu, const WifiUsbOps *ops, void *opaque);
void wifi_usb_finalize(WifiUsb *wu);
/* The NICs, the access point and the client; the timer runs from here */
bool wifi_usb_realize(WifiUsb *wu, DeviceState *dev, Error **errp);
void wifi_usb_unrealize(WifiUsb *wu);
/* Bus reset: the pipes drained, the channel back to 1, the BSS gone */
void wifi_usb_reset(WifiUsb *wu);
/* Tune to @ch (1 to 14); the access point is heard at once on its own */
void wifi_usb_set_channel(WifiUsb *wu, unsigned ch);

/*
 * A frame the chip sends: to the client when it is from the chip's own
 * BSS, else to the access point if the chip is on its channel
 */
void wifi_usb_tx(WifiUsb *wu, const uint8_t *frame, size_t len);

/*
 * The chip's own BSS: @frame of @len is the beacon in its buffer, @gen
 * says beaconing is on; a beacon that names a BSS brings the client up
 */
void wifi_usb_bss_update(WifiUsb *wu, const uint8_t *frame, size_t len,
                         bool gen);

/* Room for another unit for bulk IN 0 */
bool wifi_usb_rx_room(WifiUsb *wu);
/* Queue a unit for bulk IN 0 or 1 */
void wifi_usb_rx_push(WifiUsb *wu, GByteArray *unit);
void wifi_usb_rsp_push(WifiUsb *wu, GByteArray *unit);

/* The USB side: a packet for bulk OUT index @i, or for bulk IN 0 or 1 */
void wifi_usb_out(WifiUsb *wu, USBPacket *p, unsigned i, size_t max);
void wifi_usb_in(WifiUsb *wu, USBPacket *p, unsigned i);

#endif
