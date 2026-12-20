/*
 * STM32N6 USB OTG (Synopsys DWC2) device-mode controller (gadget)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 * See the COPYING file in the top-level directory.
 *
 * Two objects, split the way hw/usb/aspeed-udc.c splits its controller
 * from the USB device it presents on a host controller's bus:
 *
 * TYPE_STM32N6_UDC ("stm32n6-udc") is the SysBus device: the DWC2 core in
 * its STM32N6 device-mode configuration, MMIO 0x10000 bytes at the SoC
 * base (USB1: NS 0x48040000 behind the machine's secure alias), one named
 * level IRQ output "irq" and the "fifo-depth" property (DFIFO size in
 * 32-bit words). Register offsets follow USB_OTG_*TypeDef in the ST CMSIS
 * device header (stm32n657xx.h), which matches TinyUSB
 * src/portable/synopsys/dwc2/dwc2_type.h and hw/usb/dwc2-regs.h.
 *
 * It keeps every register semantic the driver-bring-up shell
 * (hw/misc/stm32n6_usb.c) established and extends the shell with the data
 * path: a shared Rx FIFO with the GRXSTSP status-queue pop protocol,
 * per-endpoint Tx FIFOs behind the DFIFO windows, NAK/STALL handshakes,
 * USBRST/ENUMDNE on bus reset, and the endpoint interrupt aggregation
 * (DxEPINT -> DAINT -> GINTSTS.IEPINT/OEPINT -> IRQ).
 *
 * Endpoint 0 is not an ordinary endpoint: QEMU's USB core emulates the
 * control pipe itself (hw/usb/core.c do_token_setup/do_token_in/do_token_out
 * call USBDeviceClass.handle_control and never handle_data for endpoint 0),
 * so the SETUP packet is captured in handle_control for the driver to pop
 * out of the Rx FIFO, and the two data stages are carried by the core's
 * control buffer. DFIFO(0) is bidirectional as in hardware: writes there go
 * to EP0's Tx FIFO, reads pop the shared Rx FIFO.
 *
 * The Tx FIFO of an endpoint is written one 32-bit word at a time through
 * its DFIFO window and only becomes transmittable as whole words, because
 * the core has no other way to know how much of a packet is in the FIFO.
 *
 * TYPE_STM32N6_UDC_GADGET ("stm32n6-udc-gadget") is the TYPE_USB_DEVICE
 * that the machine wires onto a DWC2 host controller's bus: the guest
 * closes its own USB loop, this core being the gadget and TYPE_DWC2_USB
 * the host. USBDeviceClass.handle_data turns host tokens into exactly what
 * the DWC2 core does on the wire (Rx FIFO pushes with RXFLVL, Tx FIFO
 * pops, NAK/STALL/ACK) and the guest gadget driver (TinyUSB dcd_dwc2.c)
 * answers through the MMIO interface. The gadget is connected to the host
 * bus only while DCTL.SDIS is clear (usb_device_attach/detach), like the
 * ASPEED UDC pull-up model.
 *
 * Neither object has a vmstate description (same migration stance as
 * aspeed-udc); live migration of an attached gadget is not supported.
 */

#ifndef HW_USB_STM32N6_UDC_H
#define HW_USB_STM32N6_UDC_H

#include "hw/core/sysbus.h"
#include "hw/usb/usb.h"

#define TYPE_STM32N6_UDC "stm32n6-udc"
#define TYPE_STM32N6_UDC_GADGET "stm32n6-udc-gadget"

OBJECT_DECLARE_SIMPLE_TYPE(Stm32n6UdcState, STM32N6_UDC)
OBJECT_DECLARE_SIMPLE_TYPE(Stm32n6UdcGadget, STM32N6_UDC_GADGET)

/* Named level IRQ output of the DWC2 core. */
#define STM32N6_UDC_IRQ_NAME "irq"

#define STM32N6_UDC_MMIO_SIZE 0x10000

/* Default DFIFO depth in 32-bit words (N6 OTG_HS: 1024). */
#define STM32N6_UDC_FIFO_DEPTH_DEFAULT 1024
/* The FIFO window ends at the MMIO size: depth <= (0x10000 - 0x1000) / 4 */
#define STM32N6_UDC_FIFO_DEPTH_MAX \
    ((STM32N6_UDC_MMIO_SIZE - 0x1000) / 4)

/* Register storage: the whole 0x000..0xFFF window below the FIFO area. */
#define STM32N6_UDC_REG_WORDS (0x1000 / 4)

/* Number of endpoints implemented by the core (GHWCFG2.num_dev_ep + 1). */
#define STM32N6_UDC_EP_COUNT 16

/*
 * Bytes of Tx-FIFO data an endpoint can hold. This bounds DTXFSTS as well;
 * the driver's per-endpoint allocation comes from DIEPTXF[n], which the
 * model reports through the same cap.
 */
#define STM32N6_UDC_EP_TX_BYTES 1024

/* Rx status queue depth (GRXSTSP entries waiting to be popped). */
#define STM32N6_UDC_RXSTS_ENTRIES 64

/* DFIFO window geometry inside the MMIO region. */
#define STM32N6_UDC_DFIFO_BASE 0x1000
#define STM32N6_UDC_DFIFO_STRIDE 0x1000

/* EP0 maximum packet size for this core (FS PHY: 64 bytes). */
#define STM32N6_UDC_EP0_MPS 64

/**
 * struct Stm32n6UdcEP - per-endpoint, per-direction core state.
 *
 * The buffered (slave-mode) datapath state the DWC2 core keeps per
 * endpoint direction; the DxEPCTL/DxEPINT/DxPTSIZ register values
 * themselves live in Stm32n6UdcState::regs.
 */
typedef struct Stm32n6UdcEP {
    /* Tx FIFO (IN direction): committed packet bytes, oldest first */
    uint8_t txbuf[STM32N6_UDC_EP_TX_BYTES];
    unsigned tx_head;
    unsigned tx_count;
    /* partial packet being written through the DFIFO window */
    uint8_t tx_pend[4];
    unsigned tx_pend_bytes;

    /* host packet deferred (USB_RET_ASYNC) until this EP is ready */
    USBPacket *park;
} Stm32n6UdcEP;

/**
 * struct Stm32n6UdcRxSts - one GRXSTSP status-queue entry.
 */
typedef struct Stm32n6UdcRxSts {
    uint32_t word;
    uint8_t action;
} Stm32n6UdcRxSts;

enum {
    STM32N6_UDC_RXSTS_ACT_NONE = 0,
    STM32N6_UDC_RXSTS_ACT_SETUP_DONE,
    STM32N6_UDC_RXSTS_ACT_OUT_DONE,
};

/**
 * struct Stm32n6UdcGadget - gadget device presented on a host bus.
 */
struct Stm32n6UdcGadget {
    USBDevice parent_obj;

    /* owning controller, set through the "udc" link property */
    Stm32n6UdcState *udc;
};

/**
 * struct Stm32n6UdcState - STM32N6 USB OTG device-mode controller.
 */
struct Stm32n6UdcState {
    SysBusDevice parent_obj;

    MemoryRegion mmio;

    uint32_t fifo_depth;       /* DFIFO size in 32-bit words */
    uint32_t regs[STM32N6_UDC_REG_WORDS];

    /* gadget USB device bound to this controller ("usbgadget" link) */
    Stm32n6UdcGadget *usbgadget;

    qemu_irq irq;

    /* shared Rx FIFO (bytes) and its GRXSTSP status queue */
    uint8_t *rxfifo;
    unsigned rx_head;
    unsigned rx_count;
    /* bytes made readable by popped status words */
    unsigned rx_granted;
    /* partial-word state of the Rx FIFO window (byte reads of a tail) */
    hwaddr rx_word_addr;
    unsigned rx_word_keep;
    /* bytes accepted into the FIFO not yet consumed by a read or discarded */
    unsigned rx_expected;
    Stm32n6UdcRxSts *rxsts;
    unsigned rxsts_head;
    unsigned rxsts_count;

    Stm32n6UdcEP ep[STM32N6_UDC_EP_COUNT][2];   /* [ep][0: IN, 1: OUT] */

    /*
     * EP0 bookkeeping. The control-transfer state machine itself is
     * hw/usb/core.c's (the core emulates the control pipe and never calls
     * USBDeviceClass.handle_data for endpoint 0), so this is only what the
     * core model needs on top: the SETUP transaction held back until the
     * guest driver has taken the request out of the Rx FIFO, the number of
     * IN data-stage bytes mirrored out of EP0's Tx FIFO into the core's
     * control buffer, and the number of OUT data-stage bytes collected back
     * out of that buffer into the shared Rx FIFO (delivered one armed EP0
     * packet at a time, with DOEPTSIZ0 decremented as each packet goes in).
     */
    USBPacket *ep0_packet;
    unsigned ep0_mirrored;
    /* set when the last drained EP0 IN packet was short (ends an IN
     * data stage regardless of the host-requested length) */
    bool ep0_in_short;
    unsigned ep0_out_injected;
};

#endif /* HW_USB_STM32N6_UDC_H */
