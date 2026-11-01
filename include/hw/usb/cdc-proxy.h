/*
 * USB CDC-ACM host proxy: exposes the bulk data path of an attached
 * CDC gadget to a QEMU chardev.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 * See the COPYING file in the top-level directory.
 *
 * TYPE_CDC_PROXY is a minimal, in-process USB host: it owns one root
 * port, enumerates whatever device is attached to it (bus reset,
 * GET_DESCRIPTOR, SET_ADDRESS, SET_CONFIGURATION and the CDC
 * SET_CONTROL_LINE_STATE request), and then pumps the first bulk OUT
 * and bulk IN endpoints it finds in the active configuration. Bytes
 * written to the chardev are sent as bulk OUT packets; completed bulk
 * IN packets are written back to the chardev. The gadget side can be
 * any USB CDC-ACM device model; this proxy plays the role of the PC's
 * host stack so an external application talking to the chardev's
 * socket or pipe is the peer on the other end of the emulated cable.
 *
 * Usage: the machine wires the gadget onto this device's bus and
 * connects a chardev (see the stm32n6570-dk "cdc-socket" property).
 */
#ifndef HW_USB_CDC_PROXY_H
#define HW_USB_CDC_PROXY_H

#include "hw/core/sysbus.h"
#include "chardev/char.h"
#include "chardev/char-fe.h"
#include "hw/usb/usb.h"

#define TYPE_CDC_PROXY "cdc-proxy"
OBJECT_DECLARE_SIMPLE_TYPE(CdcProxyState, CDC_PROXY)

#define CDC_PROXY_MTU         64
#define CDC_PROXY_MAX_EP      16

/* Enumeration request table entry (SETUP packet fields). */
typedef struct CdcProxyReq {
    uint8_t bmRequestType;
    uint8_t bRequest;
    uint16_t wValue;
    uint16_t wIndex;
    uint16_t wLength;
} CdcProxyReq;

struct CdcProxyState {
    SysBusDevice parent_obj;

    USBBus bus;
    USBPort uports[2];
    USBDevice *gadget;

    CharFrontend chr;

    /* enumeration state machine */
    int enum_step;          /* index into enum_reqs, -1 = done/idle */
    bool enum_reset_done;
    int ctrl_stage;         /* 0 SETUP, 1 DATA, 2 STATUS */
    int ctrl_got;           /* data stage bytes completed so far */
    bool ctrl_busy;

    /* bulk pumps */
    bool configured;
    /* bytes of configuration descriptor retained in ctrl_data */
    unsigned cfg_len;
    unsigned bulk_out_ep, bulk_in_ep;
    bool in_busy;
    /* IN bytes staged in in_buf awaiting a chardev that refused them:
     * range [flush_off, flush_len); flush_len == 0 means nothing pending */
    int flush_off;
    int flush_len;
    bool out_busy;
    int out_len;            /* bytes staged in out_buf */

    USBPacket ctrl_p, in_p, out_p;
    uint8_t setup_buf[8];
    uint8_t ctrl_data[512];
    uint8_t in_buf[CDC_PROXY_MTU];
    uint8_t out_buf[CDC_PROXY_MTU];
    uint64_t pkt_id;

    QEMUTimer *enum_timer;
    QEMUTimer *in_timer;
    QEMUTimer *out_timer;
};

#endif /* HW_USB_CDC_PROXY_H */
