/*
 * USB CDC-ACM host proxy: chardev <-> bulk endpoints of an attached
 * CDC gadget. See cdc-proxy.h for the contract.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 * See the COPYING file in the top-level directory.
 */

#include "qemu/osdep.h"
#include "qemu/error-report.h"
#include "qemu/timer.h"
#include "qemu/log.h"
#include "chardev/char-fe.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/sysbus.h"
#include "hw/usb/usb.h"
#include "qemu/bswap.h"
#include "hw/core/qdev-properties-system.h"
#include "migration/vmstate.h"
#include "hw/usb/cdc-proxy.h"

/* CDC class requests this proxy issues (usb-cdc.h spec values). */
#define CDC_SET_CONTROL_LINE_STATE  0x22

/* ns delays for the enumeration state machine */
#define ENUM_STEP_NS        (2 * SCALE_MS)
#define ENUM_RETRY_NS       (100 * SCALE_MS)
#define RESET_SETTLE_NS     (50 * SCALE_MS)
#define PUMP_IDLE_NS        (1 * SCALE_MS)
#define PUMP_NAK_NS         (10 * SCALE_MS)
#define PUMP_STALL_NS       (200 * SCALE_MS)

/*
 * The enumeration every CDC-ACM host performs. Data direction is read
 * from the bmRequestType DIR bit; zero-length transfers run
 * SETUP followed by the opposite-direction status stage.
 */
static const CdcProxyReq enum_reqs[] = {
    { USB_DIR_IN,  USB_REQ_GET_DESCRIPTOR, 0x0100, 0, 18 }, /* device    */
    { USB_DIR_OUT, USB_REQ_SET_ADDRESS,    4,      0, 0 },
    { USB_DIR_IN,  USB_REQ_GET_DESCRIPTOR, 0x0200, 0, 255 }, /* config   */
    { USB_DIR_OUT, USB_REQ_SET_CONFIGURATION, 1,   0, 0 },
    { USB_DIR_OUT | USB_TYPE_CLASS, CDC_SET_CONTROL_LINE_STATE, 3, 0, 0 },
};

static void cdc_proxy_ctrl_start(CdcProxyState *s);
static void cdc_proxy_kick_in(CdcProxyState *s);
static void cdc_proxy_kick_out(CdcProxyState *s);
static void cdc_proxy_ctrl_done(CdcProxyState *s, int status, int actual);
static void cdc_proxy_find_bulk_eps(CdcProxyState *s,
                                    const uint8_t *cfg, unsigned len);

static void cdc_proxy_timer_mod(QEMUTimer *t, int64_t delay)
{
    timer_mod(t, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + delay);
}

static bool cdc_proxy_inflight(USBPacket *p)
{
    return p->state == USB_PACKET_QUEUED || p->state == USB_PACKET_ASYNC;
}

static void cdc_proxy_cancel(USBPacket *p)
{
    if (cdc_proxy_inflight(p)) {
        usb_cancel_packet(p);
    }
    usb_packet_cleanup(p);
    usb_packet_init(p);
}

/* ------------------------------------------------------------------
 * enumeration
 * ------------------------------------------------------------------
 */

static void cdc_proxy_enum_begin(CdcProxyState *s)
{
    s->enum_step = 0;
    s->enum_reset_done = false;
    s->configured = false;
    cdc_proxy_cancel(&s->ctrl_p);
    cdc_proxy_cancel(&s->in_p);
    cdc_proxy_cancel(&s->out_p);
    s->in_busy = false;
    s->out_busy = false;
    s->out_len = 0;
    timer_del(s->in_timer);
    timer_del(s->out_timer);
    cdc_proxy_timer_mod(s->enum_timer, RESET_SETTLE_NS);
}

/* one control packet per stage, strictly sequential */
static void cdc_proxy_ctrl_submit(CdcProxyState *s, int pid,
                                  const uint8_t *data, int len)
{
    USBEndpoint *ep0 = usb_ep_get(s->gadget, USB_TOKEN_SETUP, 0);
    USBPacket *p = &s->ctrl_p;

    usb_packet_setup(p, pid, ep0, 0, ++s->pkt_id, false, false);
    if (len > 0) {
        usb_packet_addbuf(p, (void *)data, len);
    }
    s->ctrl_busy = true;
    usb_handle_packet(s->gadget, p);
    if (p->status != USB_RET_ASYNC) {
        s->ctrl_busy = false;
        cdc_proxy_ctrl_done(s, p->status, p->actual_length);
    }
}

/* continue after ctrl_p completed with p->status */
static void cdc_proxy_ctrl_done(CdcProxyState *s, int status, int actual)
{
    const CdcProxyReq *req;
    bool dir_in;

    if (s->enum_step < 0 || s->enum_step >= ARRAY_SIZE(enum_reqs)) {
        return;
    }
    req = &enum_reqs[s->enum_step];
    dir_in = !!(req->bmRequestType & USB_DIR_IN);

    if (status != USB_RET_SUCCESS) {
        /* the guest driver may not be ready; retry the whole request */
        cdc_proxy_cancel(&s->ctrl_p);
        if (status != USB_RET_NAK) {
            qemu_log_mask(LOG_UNIMP,
                          "cdc-proxy: req %d stage %d status %d, retrying\n",
                          s->enum_step, s->ctrl_stage, status);
        }
        cdc_proxy_timer_mod(s->enum_timer,
                            status == USB_RET_NAK ? PUMP_NAK_NS
                                                  : ENUM_RETRY_NS);
        return;
    }

    switch (s->ctrl_stage) {
    case 0: /* SETUP acked */
        if (req->wLength > 0) {
            s->ctrl_stage = 1;
            s->ctrl_got = 0;
            if (!dir_in) {
                /* OUT data stage: payload is in ctrl_data */
                cdc_proxy_ctrl_submit(s, USB_TOKEN_OUT, s->ctrl_data,
                                      req->wLength);
                return;
            }
            cdc_proxy_ctrl_submit(s, USB_TOKEN_IN, s->ctrl_data,
                                  req->wLength);
            return;
        }
        s->ctrl_stage = 2;
        cdc_proxy_ctrl_submit(s, dir_in ? USB_TOKEN_OUT : USB_TOKEN_IN,
                              NULL, 0);
        return;
    case 1: /* one data-stage packet completed */
        if (dir_in) {
            s->ctrl_got += actual;
            if (s->ctrl_got < req->wLength && actual > 0) {
                cdc_proxy_ctrl_submit(s, USB_TOKEN_IN,
                                      s->ctrl_data + s->ctrl_got,
                                      req->wLength - s->ctrl_got);
                return;
            }
        } else {
            s->ctrl_got = req->wLength;
        }
        s->ctrl_stage = 2;
        cdc_proxy_ctrl_submit(s, dir_in ? USB_TOKEN_OUT : USB_TOKEN_IN,
                              NULL, 0);
        return;
    default: /* status stage done: next request */
        if (req->bRequest == USB_REQ_GET_DESCRIPTOR &&
            (req->wValue >> 8) == USB_DT_CONFIG) {
            /* ctrl_data keeps the descriptor until enumeration ends;
             * ctrl_got is re-zeroed by every later request */
            s->cfg_len = s->ctrl_got;
        }
        cdc_proxy_cancel(&s->ctrl_p);
        s->enum_step++;
        if (s->enum_step >= (int)ARRAY_SIZE(enum_reqs)) {
            s->enum_step = -1;
            s->configured = true;
            cdc_proxy_find_bulk_eps(s, s->ctrl_data, s->cfg_len);
            error_report("cdc-proxy: %s enumerated, CDC data bridge live",
                         usb_device_get_product_desc(s->gadget));
            cdc_proxy_kick_in(s);
            /* can_read() said "no" until the device was configured; the
             * chardev core stopped polling the frontend. Wake it. */
            qemu_chr_fe_accept_input(&s->chr);
            cdc_proxy_kick_out(s);
            return;
        }
        cdc_proxy_timer_mod(s->enum_timer, ENUM_STEP_NS);
        return;
    }
}

/* timer edge: begin the request at enum_step from its SETUP stage */
static void cdc_proxy_ctrl_start(CdcProxyState *s)
{
    const CdcProxyReq *req;

    if (!s->gadget || !s->gadget->attached) {
        return;
    }
    if (!s->enum_reset_done) {
        usb_device_reset(s->gadget);
        s->enum_reset_done = true;
        cdc_proxy_timer_mod(s->enum_timer, ENUM_STEP_NS);
        return;
    }
    if (s->enum_step < 0) {
        return;
    }
    req = &enum_reqs[s->enum_step];
    s->setup_buf[0] = req->bmRequestType;
    s->setup_buf[1] = req->bRequest;
    s->setup_buf[2] = req->wValue & 0xff;
    s->setup_buf[3] = req->wValue >> 8;
    s->setup_buf[4] = req->wIndex & 0xff;
    s->setup_buf[5] = req->wIndex >> 8;
    s->setup_buf[6] = req->wLength & 0xff;
    s->setup_buf[7] = req->wLength >> 8;
    s->ctrl_stage = 0;
    s->ctrl_got = 0;
    cdc_proxy_ctrl_submit(s, USB_TOKEN_SETUP, s->setup_buf, 8);
}

/* ------------------------------------------------------------------
 * bulk pumps
 * ------------------------------------------------------------------
 */

/*
 * Push staged IN bytes to the chardev. Socket-family backends accept
 * only part of a write (or none at -EAGAIN); the remainder stays in
 * in_buf and is retried from the IN timer, so no device->host byte is
 * ever dropped. kick_in must not refill in_buf while a flush is live.
 */
static void cdc_proxy_flush(CdcProxyState *s)
{
    while (s->flush_off < s->flush_len) {
        int ret = qemu_chr_fe_write(&s->chr,
                                    s->in_buf + s->flush_off,
                                    s->flush_len - s->flush_off);

        if (ret <= 0) {
            return;     /* backend busy: retry on the next IN tick */
        }
        s->flush_off += ret;
    }
    s->flush_off = 0;
    s->flush_len = 0;
}

/* hand freshly received IN payload to the chardev */
static void cdc_proxy_stage_flush(CdcProxyState *s, int actual)
{
    s->flush_off = 0;
    s->flush_len = actual;
    cdc_proxy_flush(s);
}

static void cdc_proxy_kick_in(CdcProxyState *s)
{
    USBEndpoint *ep;
    USBPacket *p = &s->in_p;

    if (!s->configured || s->in_busy || !s->gadget) {
        return;
    }
    if (s->flush_len) {
        cdc_proxy_flush(s);
        if (s->flush_len) {
            cdc_proxy_timer_mod(s->in_timer, PUMP_IDLE_NS);
            return;
        }
    }
    ep = usb_ep_get(s->gadget, USB_TOKEN_IN, s->bulk_in_ep);
    if (!ep) {
        return;
    }
    s->in_busy = true;
    usb_packet_setup(p, USB_TOKEN_IN, ep, 0, ++s->pkt_id, false, false);
    usb_packet_addbuf(p, s->in_buf, sizeof(s->in_buf));
    usb_handle_packet(s->gadget, p);
    if (p->status != USB_RET_ASYNC) {
        int status = p->status, actual = p->actual_length;

        s->in_busy = false;
        usb_packet_cleanup(p);
        usb_packet_init(p);
        if (status == USB_RET_SUCCESS) {
            if (actual > 0) {
                cdc_proxy_stage_flush(s, actual);
            }
            cdc_proxy_timer_mod(s->in_timer, PUMP_IDLE_NS);
        } else if (status == USB_RET_NAK) {
            cdc_proxy_timer_mod(s->in_timer, PUMP_NAK_NS);
        } else {
            cdc_proxy_timer_mod(s->in_timer, PUMP_STALL_NS);
        }
    }
}

static void cdc_proxy_in_done(CdcProxyState *s, int status, int actual)
{
    s->in_busy = false;
    usb_packet_cleanup(&s->in_p);
    usb_packet_init(&s->in_p);
    if (status == USB_RET_SUCCESS) {
        if (actual > 0) {
            cdc_proxy_stage_flush(s, actual);
        }
        cdc_proxy_timer_mod(s->in_timer, PUMP_IDLE_NS);
    } else if (status == USB_RET_NAK) {
        cdc_proxy_timer_mod(s->in_timer, PUMP_NAK_NS);
    } else {
        cdc_proxy_timer_mod(s->in_timer, PUMP_STALL_NS);
    }
}

static void cdc_proxy_kick_out(CdcProxyState *s)
{
    USBEndpoint *ep;
    USBPacket *p = &s->out_p;

    if (!s->configured || s->out_busy || s->out_len <= 0 || !s->gadget) {
        return;
    }
    ep = usb_ep_get(s->gadget, USB_TOKEN_OUT, s->bulk_out_ep);
    if (!ep) {
        return;
    }
    s->out_busy = true;
    usb_packet_setup(p, USB_TOKEN_OUT, ep, 0, ++s->pkt_id, false, false);
    usb_packet_addbuf(p, s->out_buf, s->out_len);
    usb_handle_packet(s->gadget, p);
    if (p->status != USB_RET_ASYNC) {
        int status = p->status;

        s->out_busy = false;
        usb_packet_cleanup(p);
        usb_packet_init(p);
        if (status == USB_RET_SUCCESS) {
            s->out_len = 0;
            cdc_proxy_timer_mod(s->out_timer, PUMP_IDLE_NS);
        } else if (status == USB_RET_NAK) {
            cdc_proxy_timer_mod(s->out_timer, PUMP_NAK_NS);
        } else {
            cdc_proxy_timer_mod(s->out_timer, PUMP_STALL_NS);
        }
    }
}

static void cdc_proxy_out_done(CdcProxyState *s, int status)
{
    s->out_busy = false;
    usb_packet_cleanup(&s->out_p);
    usb_packet_init(&s->out_p);
    if (status == USB_RET_SUCCESS) {
        s->out_len = 0;
        cdc_proxy_timer_mod(s->out_timer, PUMP_IDLE_NS);
        /* room in out_buf again: resume socket reads */
        qemu_chr_fe_accept_input(&s->chr);
    } else if (status == USB_RET_NAK) {
        cdc_proxy_timer_mod(s->out_timer, PUMP_NAK_NS);
    } else {
        cdc_proxy_timer_mod(s->out_timer, PUMP_STALL_NS);
    }
}

/* ------------------------------------------------------------------
 * chardev glue
 * ------------------------------------------------------------------
 */

static int cdc_proxy_can_read(void *opaque)
{
    CdcProxyState *s = opaque;

    if (!s->configured || s->out_busy || s->out_len > 0) {
        return 0;
    }
    return CDC_PROXY_MTU;
}

static void cdc_proxy_read(void *opaque, const uint8_t *buf, int size)
{
    CdcProxyState *s = opaque;

    if (size <= 0 || size > CDC_PROXY_MTU) {
        return;
    }
    memcpy(s->out_buf, buf, size);
    s->out_len = size;
    cdc_proxy_kick_out(s);
}

static void cdc_proxy_event(void *opaque, QEMUChrEvent event)
{
    CdcProxyState *s = opaque;

    if (event == CHR_EVENT_OPENED && s->gadget && s->enum_step < 0 &&
        !s->configured) {
        /* fresh connection: re-enumerate so the device state is clean */
        cdc_proxy_enum_begin(s);
    }
}

/* ------------------------------------------------------------------
 * USB host side (port ops)
 * ------------------------------------------------------------------
 */

/*
 * Pick the data-pipe endpoints out of the configuration descriptor the
 * enumeration just fetched, the way a real host does: walk the descriptor
 * block and take the first bulk OUT and bulk IN endpoint. (CDC ACM also
 * carries a notification interrupt endpoint; the transfer-type filter
 * skips it.)
 */
static void cdc_proxy_find_bulk_eps(CdcProxyState *s,
                                    const uint8_t *cfg, unsigned len)
{
    unsigned off = 0;

    s->bulk_out_ep = 0;
    s->bulk_in_ep = 0;
    while (off + 2 <= len) {
        const uint8_t *d = cfg + off;

        if (d[0] < 2 || off + d[0] > len) {
            break;
        }

        if (d[0] >= 7 && d[1] == USB_DT_ENDPOINT &&
            (d[3] & 0x03 /* bmAttributes xfer-type mask */) ==
            USB_ENDPOINT_XFER_BULK) {
            if (d[2] & USB_DIR_IN) {
                if (!s->bulk_in_ep) {
                    s->bulk_in_ep = d[2] & 0x0f;
                }
            } else if (!s->bulk_out_ep) {
                s->bulk_out_ep = d[2] & 0x0f;
            }
        }
        off += d[0];
    }
    if (!s->bulk_out_ep || !s->bulk_in_ep) {
        error_report("cdc-proxy: %s config has no bulk OUT/IN pair "
                     "(got %u/%u from %u bytes)",
                     usb_device_get_product_desc(s->gadget),
                     s->bulk_out_ep, s->bulk_in_ep, len);
    }
}

static void cdc_proxy_attach(USBPort *port)
{
    CdcProxyState *s = port->opaque;
    USBDevice *dev = port->dev;

    error_report("cdc-proxy: %s connected, starting enumeration",
                 usb_device_get_product_desc(dev));
    s->gadget = dev;
    cdc_proxy_enum_begin(s);
}

static void cdc_proxy_detach(USBPort *port)
{
    CdcProxyState *s = port->opaque;

    s->gadget = NULL;
    s->configured = false;
    s->enum_step = -1;
    timer_del(s->enum_timer);
    timer_del(s->in_timer);
    timer_del(s->out_timer);
    cdc_proxy_cancel(&s->ctrl_p);
    cdc_proxy_cancel(&s->in_p);
    cdc_proxy_cancel(&s->out_p);
    s->in_busy = s->out_busy = false;
    s->out_len = 0;
    s->flush_off = s->flush_len = 0;
}

static void cdc_proxy_wakeup(USBPort *port)
{
}

static void cdc_proxy_complete(USBPort *port, USBPacket *packet)
{
    CdcProxyState *s = port->opaque;

    if (packet == &s->ctrl_p) {
        cdc_proxy_ctrl_done(s, packet->status, packet->actual_length);
    } else if (packet == &s->in_p) {
        cdc_proxy_in_done(s, packet->status, packet->actual_length);
    } else if (packet == &s->out_p) {
        cdc_proxy_out_done(s, packet->status);
    } else {
        g_assert_not_reached();
    }
}

static void cdc_proxy_child_detach(USBPort *port, USBDevice *child)
{
}

static USBPortOps cdc_proxy_port_ops = {
    .attach        = cdc_proxy_attach,
    .detach        = cdc_proxy_detach,
    .child_detach  = cdc_proxy_child_detach,
    .wakeup        = cdc_proxy_wakeup,
    .complete      = cdc_proxy_complete,
};

static USBBusOps cdc_proxy_bus_ops = {
};

/* ------------------------------------------------------------------
 * timers
 * ------------------------------------------------------------------
 */

static void cdc_proxy_enum_tick(void *opaque)
{
    CdcProxyState *s = opaque;

    if (!s->gadget || !s->gadget->attached) {
        return;
    }
    cdc_proxy_ctrl_start(s);
}

static void cdc_proxy_in_tick(void *opaque)
{
    cdc_proxy_kick_in((CdcProxyState *)opaque);
}

static void cdc_proxy_out_tick(void *opaque)
{
    cdc_proxy_kick_out((CdcProxyState *)opaque);
}

/* ------------------------------------------------------------------
 * device lifecycle
 * ------------------------------------------------------------------
 */

static void cdc_proxy_reset_exit(Object *obj, ResetType type)
{
    CdcProxyState *s = CDC_PROXY(obj);

    if (s->gadget && s->gadget->attached) {
        cdc_proxy_enum_begin(s);
    }
}

static void cdc_proxy_realize(DeviceState *dev, Error **errp)
{
    CdcProxyState *s = CDC_PROXY(dev);

    usb_bus_new(&s->bus, sizeof(s->bus), &cdc_proxy_bus_ops, dev);
    /* Two ports: usb_claim_port() auto-plugs a usb-hub in front of the
     * first device on a single-port bus; with two, the gadget claims
     * port 0 directly. Port 1 stays empty (no hotplug in the demo). */
    usb_register_port(&s->bus, &s->uports[0], s, 0, &cdc_proxy_port_ops,
                      USB_SPEED_MASK_FULL);
    usb_register_port(&s->bus, &s->uports[1], s, 1, &cdc_proxy_port_ops,
                      USB_SPEED_MASK_FULL);
    s->uports[0].dev = NULL;
    if (!qemu_chr_fe_backend_connected(&s->chr)) {
        error_setg(errp, "cdc-proxy: missing chardev backend");
        return;
    }
    qemu_chr_fe_set_handlers(&s->chr, cdc_proxy_can_read, cdc_proxy_read,
                             cdc_proxy_event, NULL, s, NULL, true);

    usb_packet_init(&s->ctrl_p);
    usb_packet_init(&s->in_p);
    usb_packet_init(&s->out_p);
    s->enum_step = -1;
    s->enum_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, cdc_proxy_enum_tick, s);
    s->in_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, cdc_proxy_in_tick, s);
    s->out_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, cdc_proxy_out_tick, s);
}

static const VMStateDescription vmstate_cdc_proxy = {
    .name = "cdc-proxy",
    .unmigratable = 1,
};

static const Property cdc_proxy_properties[] = {
    DEFINE_PROP_CHR("chardev", CdcProxyState, chr),
};

static void cdc_proxy_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->realize = cdc_proxy_realize;
    dc->vmsd = &vmstate_cdc_proxy;
    device_class_set_props(dc, cdc_proxy_properties);
    dc->user_creatable = false; /* machine wires gadget + chardev */
    rc->phases.exit = cdc_proxy_reset_exit;
}

static const TypeInfo cdc_proxy_types[] = {
    {
        .name          = TYPE_CDC_PROXY,
        .parent        = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(CdcProxyState),
        .class_init    = cdc_proxy_class_init,
    },
};

DEFINE_TYPES(cdc_proxy_types)
