/*
 * STM32N6 USB OTG (Synopsys DWC2) device-mode controller (gadget)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 * See the COPYING file in the top-level directory.
 *
 * This model replaces the STM32N6 USB register shell (hw/misc/stm32n6_usb.c)
 * with a functional DWC2 core in device mode. It has two faces, split the
 * way hw/usb/aspeed-udc.c splits its controller from the USB device it
 * presents on a host controller's bus:
 *
 *  - a SysBus device (TYPE_STM32N6_UDC) exposing the DWC2 register map,
 *    the DFIFO windows, the shared Rx FIFO pop protocol (GRXSTSR/GRXSTSP),
 *    the endpoint interrupt aggregation and the level "irq" output that
 *    the guest gadget driver sees;
 *  - a TYPE_USB_DEVICE child (TYPE_STM32N6_UDC_GADGET) that the machine
 *    realizes on a DWC2 host controller's bus (hw/usb/hcd-dwc2.c), so the
 *    guest closes its own USB loop: the same VM runs the gadget driver and
 *    the host driver, with this core as the device side of the cable.
 *
 * The guest-visible contract is TinyUSB's DWC2 device driver
 * (src/portable/synopsys/dwc2/dcd_dwc2.c, dwc2_common.c, dwc2_type.h).
 * Every register semantic the shell established is preserved:
 *
 *  - GRSTCTL.AHBIDL reads 1 (dwc2_common.c reset_core() spins on it before
 *    and after the soft reset); a write with CSRST performs the core soft
 *    reset synchronously and CSRST never reads back set, which is the
 *    pre-v4.20a "while (CSRST)" branch reset_core() takes for the
 *    GSNPSID this model reports. CSRSTDONE (bit 29) is set by that reset
 *    and is write-1-to-clear, for the v4.20a branch. RXFFLSH and TXFFLSH
 *    never read back set, so dfifo_flush_rx()/dfifo_flush_tx() fall
 *    through, and they do flush the modelled FIFOs.
 *  - The FIFO size registers (GRXFSIZ, GNPTXFSIZ, HPTXFSIZ, DIEPTXF[]) keep
 *    their contents across CSRST; the FIFO payloads do not.
 *  - GINTSTS/GOTGINT/DxEPINT are write-1-to-clear status. GINTSTS bit 28
 *    (STOPSCLK; the ST CMSIS header labels this position CIDSCHG) mirrors
 *    PCGCTL.STOPCLK, is not clearable and is not an interrupt source.
 *  - GSNPSID reads 0x4F54203A (check_dwc2()'s ID check passes, the 0x203A
 *    revision selects the self-clearing-CSRST branch of reset_core(), and
 *    it is not the v3.10a core that handle_rxflvl_irq() quirk-applies to).
 *    GHWCFG1 reads 0, GHWCFG2 0x0F002310, whose hs_phy_type 0 sends
 *    dwc2_core_init() down its dedicated-full-speed-PHY path and whose
 *    num_dev_ep 8 makes dcd_dwc2.c compute ep_count 9, so the driver
 *    scans EP0..EP8 (the model carries 16 endpoint slots). GHWCFG3
 *    reports the "fifo-depth" property, which dfifo_device_init() sizes
 *    the DFIFO from. GHWCFG4 0x24004000 declares no descriptor DMA, so
 *    the driver uses the slave (buffered) path this model implements.
 *  - The interrupt line is (GINTSTS | composed) & ~STOPSCLK & GINTMSK,
 *    gated by GAHBCFG.GINT.
 *
 * The data path adds the following, each item because a specific guest or
 * host code path depends on it:
 *
 *  - Shared Rx FIFO with the GRXSTSP status queue. A SETUP or OUT packet
 *    accepted from the bus is written into the Rx FIFO together with the
 *    status words the driver expects (SETUPRX+SETUPDONE, OUTRX+OUTDONE),
 *    and RXFLVL is composed from the queue being non-empty, which is what
 *    lets dcd_int_handler() drain it with "do { ... } while (RXFLVL)".
 *    GRXSTSP pops, GRXSTSR peeks. Popping the *RX/OUTRX status word is what
 *    makes that packet's payload readable through the DFIFO window, exactly
 *    like the core's FIFO pop pointer; a DFIFO read past the granted data
 *    must not steal the next packet's bytes. Reads through DFIFO(0) consume
 *    FIFO payload and return that space to the FIFO, as do discards with the
 *    status words, so a driver that has read a packet never finds the Rx
 *    FIFO permanently full.
 *  - Each endpoint's Tx FIFO is reached through DFIFO(epnum), which is
 *    where epin_write_tx_fifo() writes (dwc2->fifo[epnum]); reads of that
 *    window drain it. DFIFO(0) is bidirectional in hardware: writes go to
 *    EP0's Tx FIFO (Tx FIFO 0), reads pop the shared Rx FIFO. A packet is
 *    only transmitted once the whole packet is in the FIFO; DTXFSTS reports
 *    the free words epin_write_tx_fifo() gates itself on.
 *  - OUT packets are accepted only when the armed transfer can take them
 *    and the whole packet fits the Rx FIFO (otherwise they are NAKed, not
 *    truncated). A host transaction spanning several wire packets is split
 *    into MPS-sized chunks, each with an OUTRX status word and one PKTCNT
 *    count consumed; OUTDONE (and the transfer-complete interrupt) is only
 *    pushed when the last chunk ends the transfer, either because PKTCNT
 *    reached zero or the chunk was shorter than MPS, including a ZLP.
 *  - EP0 OUT data is delivered to the driver one armed EP0 packet at a time
 *    (MPS-sized chunks), with DOEPTSIZ0's XFERSIZE/PKTCNT decremented before
 *    the corresponding OUTRX/OUTDONE status words can be popped, matching
 *    the one-packet-per-arm scheduling of TinyUSB's control endpoint.
 *  - IN tokens are answered from the Tx FIFO as hardware would answer them,
 *    and are held back (USB_RET_ASYNC, which the DWC2 host model parks)
 *    until the driver has written the packet; periodic endpoints are NAKed
 *    instead, because the USB core forbids deferring them. DIEPINT.XFERCOMPL
 *    is raised when the armed packet count reaches zero or a short packet
 *    goes out; DIEPINT.TXFE is raised when an armed endpoint runs dry,
 *    masked per endpoint by DIEPEMPMSK, which is the only way a transfer
 *    larger than a Tx FIFO gets refilled (epin_write_tx_fifo() writes one
 *    packet at a time and dcd_dwc2.c never enables DIEPMSK.TXFEM).
 *  - SNAK sets NAKSTS and, for IN, raises DIEPINT.IN_EPDISABLED_INEFFECTIVE
 *    (INEPNE) at once: edpt_disable() spins on it with no bus traffic at
 *    all. EPDIS raises DxEPINT.EPDISD for the same reason. DCTL.SGONAK
 *    raises GINTSTS bit 7 and DCTL.CGONAK clears it, which is the other
 *    unbounded spin loop in edpt_disable()'s OUT branch.
 *  - DCTL.SDIS drives usb_device_attach()/usb_device_detach() in the shape
 *    of aspeed_udc_set_pullup(), and the host's port reset reaches the
 *    gadget as handle_reset, which latches GINTSTS.USBRST and
 *    GINTSTS.ENUMDONE; DSTS.EnumSpd reports the dedicated-48 MHz-FS
 *    encoding that handle_enum_done() maps to TUSB_SPEED_FULL.
 *
 * EP0 is not modelled as an ordinary endpoint, because QEMU's USB core
 * emulates the control pipe itself: usb_handle_packet() routes every EP0
 * token through core.c's do_token_setup()/do_token_in()/do_token_out(),
 * which own the control-transfer state machine and its data buffer, and
 * uc->handle_data is never called for endpoint 0. So the SETUP packet is
 * captured in handle_control (into the Rx FIFO, for the driver to pop), the
 * EP0 IN data stage is mirrored out of EP0's Tx FIFO into the core's
 * control buffer as the driver writes it, and the EP0 OUT data stage is
 * collected back out of that buffer, since core.c has already accepted it on
 * the device's behalf by the time the status phase calls the class again.
 * The deferred SETUP transaction is completed once the driver has expressed
 * the whole control transfer (armed EP0 OUT, armed a zero-length EP0 IN, or
 * stalled EP0), which is the point at which the driver would have had the
 * request on real hardware; the host simply waits one interrupt longer.
 *
 * Known limitations: no DMA (the guest runs the slave path), no SOF,
 * suspend, resume or disconnect events, no isochronous data (isochronous
 * endpoints are NAKed), no data-toggle or frame-number modelling, and no
 * vmstate description (the aspeed-udc stance).
 */

#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/log.h"
#include "qemu/error-report.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/registerfields.h"
#include "hw/usb/dwc2-regs.h"
#include "hw/usb/stm32n6_udc.h"

/* Index into Stm32n6UdcState::ep[ep][] */
#define EP_DIR_IN  0
#define EP_DIR_OUT 1

/* Core identity and capability constants (see the file header comment) */
#define USB_GSNPSID_VALUE       0x4F54203A
#define USB_GHWCFG2_VALUE       0x0F002310
#define USB_GHWCFG4_VALUE       0x24004000
#define USB_GHWCFG3_SIZES       0x68

/*
 * Smallest Rx FIFO the core accepts packets into. The driver sizes GRXFSIZ
 * from the endpoint descriptors, but a SETUP packet must always fit; this is
 * the databook's setup-space-plus-one-packet minimum.
 */
#define USB_RXFIFO_MIN_WORDS    16

/* The Rx status word Byte Count field is 11 bits wide */
#define USB_RXSTS_MAX_BYTES     (0x7ff & ~(uint32_t)3)

/* GRSTCTL (USB_OTG_GRSTCTL_* in the ST CMSIS header) */
FIELD(USB_GRSTCTL, CSRST, 0, 1);
FIELD(USB_GRSTCTL, RXFFLSH, 4, 1);
FIELD(USB_GRSTCTL, TXFFLSH, 5, 1);
FIELD(USB_GRSTCTL, TXFNUM, 6, 5);
FIELD(USB_GRSTCTL, CSRSTDONE, 29, 1);
FIELD(USB_GRSTCTL, DMAREQ, 30, 1);

/* GAHBCFG */
FIELD(USB_GAHBCFG, GINT, 0, 1);

/* GINTSTS bit 28: STOPSCLK clock-gating status (see file header) */
FIELD(USB_GINTSTS, STOPSCLK, 28, 1);

/* GINTSTS bits composed from live state; they ignore writes and W1C */
FIELD(USB_GINTSTS_C, RXFLVL, 4, 1);
FIELD(USB_GINTSTS_C, GOUTNAKEFF, 7, 1);
FIELD(USB_GINTSTS_C, IEPINT, 18, 1);
FIELD(USB_GINTSTS_C, OEPINT, 19, 1);
FIELD(USB_GINTSTS_C, STOPCLK, 28, 1);

/* PCGCTL */
FIELD(USB_PCGCTL, STOPCLK, 0, 1);

/* DCTL: SDIS and the NAK status are state, the four NAK bits are strobes */
FIELD(USB_DCTL, SDIS, 1, 1);
FIELD(USB_DCTL, GONSTS, 3, 1);
FIELD(USB_DCTL, SGINAK, 7, 1);
FIELD(USB_DCTL, CGINAK, 8, 1);
FIELD(USB_DCTL, SGONAK, 9, 1);
FIELD(USB_DCTL, CGONAK, 10, 1);

/* DSTS enumerated speed (read-only, composed) */
FIELD(USB_DSTS_C, ENUMSPD, 1, 2);

/*
 * DxEPCTL, matching dwc2_depctl_t in dwc2_type.h: mps is bits 0..10 (only
 * the low two bits select EP0's size), then active, data0/data1, NAK status,
 * endpoint type, stall, Tx FIFO number and the CNAK/SNAK/EPDIS/EPENA bits.
 */
FIELD(USB_DEPCTL, MPSIZ0, 0, 2);
FIELD(USB_DEPCTL, NAKSTS, 17, 1);
FIELD(USB_DEPCTL, STALL, 21, 1);
FIELD(USB_DEPCTL, CNAK, 26, 1);
FIELD(USB_DEPCTL, SNAK, 27, 1);
FIELD(USB_DEPCTL, SD0PID, 28, 2);
FIELD(USB_DEPCTL, EPDIS, 30, 1);
FIELD(USB_DEPCTL, EPENA, 31, 1);

/* DxEPINT bits this model raises (shared by the IN and OUT layouts) */
FIELD(USB_DEPINT, XFRC, 0, 1);
FIELD(USB_DEPINT, EPDISD, 1, 1);
FIELD(USB_DEPINT, SETUP, 3, 1);
FIELD(USB_DEPINT, INEPNE, 6, 1);
FIELD(USB_DEPINT, TXFE, 7, 1);
FIELD(USB_DEPINT, STPKTRX, 15, 1);

/* DxPTSIZ: the general (non-EP0) layout */
FIELD(USB_DEPTSIZ, XFERSIZE, 0, 19);
FIELD(USB_DEPTSIZ, PKTCNT, 19, 10);

/* DIEPTSIZ0 / DOEPTSIZ0 */
FIELD(USB_DEPTSIZ0, XFERSIZE, 0, 7);
FIELD(USB_DEPTSIZ0, PKTCNT, 19, 1);
FIELD(USB_DEPTSIZ0, SUPCNT, 29, 2);

/* Tx FIFO size registers (GNPTXFSIZ, HPTXFSIZ, DPTXFSIZN) */
FIELD(USB_TXFSIZ, TXSA, 0, 16);
FIELD(USB_TXFSIZ, TXFD, 16, 16);

/* GRXSTS status words pushed into the Rx status queue */
FIELD(USB_GRXSTS, EPNUM, 0, 4);
FIELD(USB_GRXSTS, BYTCNT, 4, 11);
FIELD(USB_GRXSTS, PKTSTS, 17, 4);

static uint32_t stm32n6_udc_reg(Stm32n6UdcState *s, hwaddr off)
{
    return s->regs[off / 4];
}

static void stm32n6_udc_reg_set(Stm32n6UdcState *s, hwaddr off, uint32_t v)
{
    s->regs[off / 4] = v;
}

static USBDevice *stm32n6_udc_udev(Stm32n6UdcState *s)
{
    return s->usbgadget ? USB_DEVICE(s->usbgadget) : NULL;
}

static Stm32n6UdcEP *stm32n6_udc_ep(Stm32n6UdcState *s, unsigned ep,
                                    unsigned dir)
{
    assert(ep < STM32N6_UDC_EP_COUNT && dir < 2);
    return &s->ep[ep][dir];
}

/*
 * Endpoint register blocks: IN EPn at DIEPCTL(n), OUT EPn at DOEPCTL(n),
 * with CTL/INT/TSIZ/TXFSTS at +0x00/+0x08/+0x10/+0x18 in both.
 */
#define R_CTL    (DIEPCTL(0) % 0x20)
#define R_INT    (DIEPINT(0) % 0x20)
#define R_TSIZ   (DIEPTSIZ(0) % 0x20)
#define R_TXFSTS (DTXFSTS(0) % 0x20)

static bool stm32n6_udc_ep_decode(hwaddr addr, unsigned *ep,
                                  unsigned *dir, unsigned *reg)
{
    const hwaddr span = STM32N6_UDC_EP_COUNT * 0x20;
    hwaddr off;

    if (addr >= DIEPCTL(0) && addr < DIEPCTL(0) + span) {
        off = addr - DIEPCTL(0);
        *dir = EP_DIR_IN;
    } else if (addr >= DOEPCTL(0) && addr < DOEPCTL(0) + span) {
        off = addr - DOEPCTL(0);
        *dir = EP_DIR_OUT;
    } else {
        return false;
    }
    *ep = off / 0x20;
    *reg = off % 0x20;
    return true;
}

static hwaddr stm32n6_udc_ep_reg(unsigned ep, unsigned dir, unsigned reg)
{
    assert(ep < STM32N6_UDC_EP_COUNT && reg < 0x20);
    if (dir == EP_DIR_IN) {
        return DIEPCTL(0) + ep * 0x20 + reg;
    }
    return DOEPCTL(0) + ep * 0x20 + reg;
}

static uint32_t stm32n6_udc_ep_ctl(Stm32n6UdcState *s, unsigned ep,
                                   unsigned dir)
{
    return stm32n6_udc_reg(s, stm32n6_udc_ep_reg(ep, dir, R_CTL));
}

static uint32_t stm32n6_udc_ep_int(Stm32n6UdcState *s, unsigned ep,
                                   unsigned dir)
{
    return stm32n6_udc_reg(s, stm32n6_udc_ep_reg(ep, dir, R_INT));
}

static void stm32n6_udc_update_irq(Stm32n6UdcState *s);
static void stm32n6_udc_ep_in_service(Stm32n6UdcState *s, unsigned ep);
static void stm32n6_udc_ep0_out_sync(Stm32n6UdcState *s);
static void stm32n6_udc_ep0_setup_delivered(Stm32n6UdcState *s);

/* ------------------------------------------------------------------
 * Endpoint interrupt aggregation
 *
 * DxEPINT -> DAINT -> (DxEPMSK, DAINTMSK) -> GINTSTS.IEPINT/OEPINT ->
 * (GINTMSK, GAHBCFG.GINT) -> irq. DAINT and the IEPINT/OEPINT/RXFLVL/
 * GOUTNAKEFF/STOPSCLK GINTSTS bits are composed, so they clear by clearing
 * the endpoint interrupt source, which is what the comment above
 * dcd_dwc2.c handle_ep_irq() describes.
 *
 * DIEPINT.TXFE is the exception: dcd_dwc2.c enables it per endpoint through
 * DIEPEMPMSK and never sets DIEPMSK.TXFEM, so DIEPEMPMSK is what admits it.
 * ------------------------------------------------------------------
 */

static bool stm32n6_udc_epint(Stm32n6UdcState *s, unsigned dir)
{
    uint32_t daintmsk = stm32n6_udc_reg(s, DAINTMSK);
    uint32_t empmsk = stm32n6_udc_reg(s, DIEPEMPMSK);
    uint32_t depmsk;
    uint32_t allowed = 0;
    unsigned n;

    /*
     * DxEPMSK gates interrupt *types*, not endpoints: XFRCM is bit 0,
     * EPDISM bit 1, STUPM bit 3 (OUT) / INEPNMM bit 6, TXFEM bit 7 (IN,
     * though dcd_dwc2.c refills through DIEPEMPMSK instead). The
     * per-endpoint gate is DAINTMSK alone.
     */
    if (dir == EP_DIR_IN) {
        depmsk = stm32n6_udc_reg(s, DIEPMSK);
        if (depmsk & BIT(0)) {
            allowed |= R_USB_DEPINT_XFRC_MASK;
        }
        if (depmsk & BIT(1)) {
            allowed |= R_USB_DEPINT_EPDISD_MASK;
        }
        if (depmsk & BIT(6)) {
            allowed |= R_USB_DEPINT_INEPNE_MASK;
        }
        if (depmsk & BIT(7)) {
            allowed |= R_USB_DEPINT_TXFE_MASK;
        }
    } else {
        depmsk = stm32n6_udc_reg(s, DOEPMSK);
        if (depmsk & BIT(0)) {
            allowed |= R_USB_DEPINT_XFRC_MASK;
        }
        if (depmsk & BIT(1)) {
            allowed |= R_USB_DEPINT_EPDISD_MASK;
        }
        if (depmsk & BIT(3)) {
            allowed |= R_USB_DEPINT_SETUP_MASK |
                       R_USB_DEPINT_STPKTRX_MASK;
        }
    }
    for (n = 0; n < STM32N6_UDC_EP_COUNT; n++) {
        uint32_t intbits = stm32n6_udc_ep_int(s, n, dir);
        unsigned bit = dir == EP_DIR_IN ? n : n + 16;

        if (!(daintmsk & BIT(bit))) {
            continue;
        }
        if (dir == EP_DIR_IN && (empmsk & BIT(n))) {
            intbits |= R_USB_DEPINT_TXFE_MASK;
        }
        if (intbits & allowed) {
            return true;
        }
    }
    return false;
}

static uint32_t stm32n6_udc_gint_composed(Stm32n6UdcState *s)
{
    uint32_t v = 0;

    if (s->rxsts_count) {
        v |= R_USB_GINTSTS_C_RXFLVL_MASK;
    }
    if (stm32n6_udc_reg(s, DCTL) & R_USB_DCTL_GONSTS_MASK) {
        v |= R_USB_GINTSTS_C_GOUTNAKEFF_MASK;
    }
    if (stm32n6_udc_epint(s, EP_DIR_IN)) {
        v |= R_USB_GINTSTS_C_IEPINT_MASK;
    }
    if (stm32n6_udc_epint(s, EP_DIR_OUT)) {
        v |= R_USB_GINTSTS_C_OEPINT_MASK;
    }
    if (stm32n6_udc_reg(s, PCGCTL) & R_USB_PCGCTL_STOPCLK_MASK) {
        v |= R_USB_GINTSTS_C_STOPCLK_MASK;
    }
    return v;
}

static void stm32n6_udc_update_irq(Stm32n6UdcState *s)
{
    uint32_t pending = (stm32n6_udc_reg(s, GINTSTS) |
                        stm32n6_udc_gint_composed(s)) &
                       ~R_USB_GINTSTS_STOPSCLK_MASK;
    bool level = (pending & stm32n6_udc_reg(s, GINTMSK)) &&
                 (stm32n6_udc_reg(s, GAHBCFG) &
                  R_USB_GAHBCFG_GINT_MASK);
    qemu_set_irq(s->irq, level);
}

static void stm32n6_udc_ep_raise(Stm32n6UdcState *s, unsigned ep,
                                 unsigned dir, uint32_t bits)
{
    hwaddr off = stm32n6_udc_ep_reg(ep, dir, R_INT);

    stm32n6_udc_reg_set(s, off, stm32n6_udc_reg(s, off) | bits);
    stm32n6_udc_update_irq(s);
}

/* ------------------------------------------------------------------
 * Endpoint transfer state
 * ------------------------------------------------------------------
 */

static unsigned stm32n6_udc_ep_mps(Stm32n6UdcState *s, unsigned ep,
                                   unsigned dir)
{
    uint32_t ctl = stm32n6_udc_ep_ctl(s, ep, dir);

    if (ep == 0) {
        /* EP0 uses the 2-bit MPSIZ selector: 64/32/16/8 */
        switch (FIELD_EX32(ctl, USB_DEPCTL, MPSIZ0)) {
        case 0:
            return 64;
        case 1:
            return 32;
        case 2:
            return 16;
        default:
            return 8;
        }
    }
    return ctl & DXEPCTL_MPS_MASK;
}

/* Is the endpoint enabled with packets armed, and how many bytes? */
static bool stm32n6_udc_ep_armed(Stm32n6UdcState *s, unsigned ep,
                                 unsigned dir, unsigned *pktn,
                                 uint32_t *xfer)
{
    uint32_t v;

    if (!(stm32n6_udc_ep_ctl(s, ep, dir) &
          R_USB_DEPCTL_EPENA_MASK)) {
        return false;
    }
    v = stm32n6_udc_reg(s, stm32n6_udc_ep_reg(ep, dir, R_TSIZ));
    if (ep == 0) {
        *pktn = FIELD_EX32(v, USB_DEPTSIZ0, PKTCNT);
        *xfer = FIELD_EX32(v, USB_DEPTSIZ0, XFERSIZE);
    } else {
        *pktn = FIELD_EX32(v, USB_DEPTSIZ, PKTCNT);
        *xfer = FIELD_EX32(v, USB_DEPTSIZ, XFERSIZE);
    }
    return *pktn != 0;
}

static void stm32n6_udc_ep_set_tsiz(Stm32n6UdcState *s, unsigned ep,
                                    unsigned dir, unsigned pktn,
                                    uint32_t xfer)
{
    hwaddr off = stm32n6_udc_ep_reg(ep, dir, R_TSIZ);
    uint32_t v = stm32n6_udc_reg(s, off);

    if (ep == 0) {
        v = FIELD_DP32(v, USB_DEPTSIZ0, PKTCNT, pktn);
        v = FIELD_DP32(v, USB_DEPTSIZ0, XFERSIZE, xfer);
    } else {
        v = FIELD_DP32(v, USB_DEPTSIZ, PKTCNT, pktn);
        v = FIELD_DP32(v, USB_DEPTSIZ, XFERSIZE, xfer);
    }
    stm32n6_udc_reg_set(s, off, v);
}

/* Words this endpoint's Tx FIFO can hold, as the driver sized it */
static unsigned stm32n6_udc_tx_depth(Stm32n6UdcState *s, unsigned ep)
{
    uint32_t fs;

    if (ep == 0) {
        fs = stm32n6_udc_reg(s, GNPTXFSIZ);
    } else if (ep <= 15) {
        fs = stm32n6_udc_reg(s, DPTXFSIZN(ep));
    } else {
        fs = 0;
    }
    return MIN(FIELD_EX32(fs, USB_TXFSIZ, TXFD),
               STM32N6_UDC_EP_TX_BYTES / 4);
}

static void stm32n6_udc_ep_drop(Stm32n6UdcState *s, unsigned ep,
                                unsigned dir)
{
    Stm32n6UdcEP *e = stm32n6_udc_ep(s, ep, dir);

    /*
     * Drop the buffered payload of an endpoint (flush/disable). A held
     * transaction is not part of the FIFO payload: silicon NAKs it until
     * the endpoint is armed again, so it is kept and answered then.
     */
    e->tx_head = 0;
    e->tx_count = 0;
    e->tx_pend_bytes = 0;
}

/* ------------------------------------------------------------------
 * Shared Rx FIFO and the GRXSTSP status queue
 * ------------------------------------------------------------------
 */

static unsigned stm32n6_udc_rx_cap(Stm32n6UdcState *s)
{
    return s->fifo_depth * 4;
}

static unsigned stm32n6_udc_rx_limit(Stm32n6UdcState *s)
{
    unsigned words = MAX(stm32n6_udc_reg(s, GRXFSIZ),
                         USB_RXFIFO_MIN_WORDS);

    return MIN(words * 4, stm32n6_udc_rx_cap(s));
}

/* Bytes of Rx FIFO a new packet can still be written into */
static unsigned stm32n6_udc_rx_free(Stm32n6UdcState *s)
{
    unsigned limit = stm32n6_udc_rx_limit(s);

    if (s->rx_expected >= limit) {
        return 0;
    }
    return limit - s->rx_expected;
}

static void stm32n6_udc_rx_write(Stm32n6UdcState *s, const uint8_t *src,
                                 unsigned n)
{
    unsigned cap = stm32n6_udc_rx_cap(s);
    unsigned pos = (s->rx_head + s->rx_count) % cap;
    unsigned first = MIN(n, cap - pos);

    if (n == 0) {
        return;
    }
    assert(s->rx_count + n <= cap);
    memcpy(s->rxfifo + pos, src, first);
    if (n > first) {
        memcpy(s->rxfifo, src + first, n - first);
    }
    s->rx_count += n;
    s->rx_expected += n;
}

/* Copy the payload of an accepted host OUT packet into the Rx FIFO */
static void stm32n6_udc_rx_from_pkt(Stm32n6UdcState *s, USBPacket *p,
                                    unsigned n)
{
    uint8_t buf[256];
    unsigned done = 0;

    while (done < n) {
        unsigned chunk = MIN(n - done, (unsigned)sizeof(buf));

        usb_packet_copy(p, buf, chunk);
        stm32n6_udc_rx_write(s, buf, chunk);
        done += chunk;
    }
}

static void stm32n6_udc_rx_push(Stm32n6UdcState *s, unsigned ep,
                                unsigned bytes, unsigned sts,
                                uint8_t action)
{
    uint32_t word = 0;
    unsigned idx;

    if (s->rxsts_count == STM32N6_UDC_RXSTS_ENTRIES) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: Rx status queue full\n",
                      __func__);
        return;
    }
    word = FIELD_DP32(word, USB_GRXSTS, EPNUM, ep);
    word = FIELD_DP32(word, USB_GRXSTS, BYTCNT, bytes);
    word = FIELD_DP32(word, USB_GRXSTS, PKTSTS, sts);

    idx = (s->rxsts_head + s->rxsts_count) % STM32N6_UDC_RXSTS_ENTRIES;
    s->rxsts[idx].word = word;
    s->rxsts[idx].action = action;
    s->rxsts_count++;
    stm32n6_udc_update_irq(s);
}

static void stm32n6_udc_rx_flush(Stm32n6UdcState *s)
{
    s->rx_head = 0;
    s->rx_count = 0;
    s->rx_granted = 0;
    s->rx_expected = 0;
    s->rx_word_addr = ~0;
    s->rx_word_keep = 0;
    s->rxsts_head = 0;
    s->rxsts_count = 0;
}

/*
 * Drop queued status words and the payload they own. Unread data always
 * starts at the FIFO read pointer, so granted and unread bytes shrink
 * together with the discarded region.
 */
static void stm32n6_udc_rx_discard(Stm32n6UdcState *s, unsigned bytes,
                                   unsigned entries)
{
    unsigned cap = stm32n6_udc_rx_cap(s);

    assert(bytes <= s->rx_count);
    s->rx_head = (s->rx_head + bytes) % cap;
    s->rx_count -= bytes;
    s->rx_expected = s->rx_expected > bytes ? s->rx_expected - bytes : 0;
    s->rx_granted = s->rx_granted > bytes ? s->rx_granted - bytes : 0;
    s->rxsts_head = (s->rxsts_head + entries) % STM32N6_UDC_RXSTS_ENTRIES;
    s->rxsts_count -= entries;
}

/*
 * Discard the OUT packets nobody consumed, keeping any SETUP pair behind
 * them. A new SETUP aborts the previous control transfer (dcd_dwc2.c says
 * so at the top of its SETUP handling), and the driver reads the DFIFO
 * window expecting that SETUP's eight bytes, so an unread OUT payload in
 * front of it has to leave the FIFO or the setup payload would be misread.
 */
static void stm32n6_udc_rx_drop_out(Stm32n6UdcState *s)
{
    unsigned i, e, bytes = 0, total = s->rxsts_count;

    if (total == 0) {
        return;
    }
    for (i = 0; i < total; i++) {
        unsigned sts;

        e = (s->rxsts_head + i) % STM32N6_UDC_RXSTS_ENTRIES;
        sts = FIELD_EX32(s->rxsts[e].word, USB_GRXSTS, PKTSTS);
        if (sts == GRXSTS_PKTSTS_SETUPRX || sts == GRXSTS_PKTSTS_SETUPDONE) {
            break;
        }
        if (sts == GRXSTS_PKTSTS_OUTRX) {
            /* payload bytes are stored contiguously, not word-padded */
            bytes += FIELD_EX32(s->rxsts[e].word, USB_GRXSTS, BYTCNT);
        }
    }
    if (i == total) {
        stm32n6_udc_rx_flush(s);
        return;
    }
    stm32n6_udc_rx_discard(s, bytes, i);
}

/*
 * Complete the transfer a popped OUTDONE status word stands for: the host
 * packet was already acknowledged on the bus when it was accepted into the
 * Rx FIFO, so there is nothing to report back to the host here; raising
 * DOEPINT.XFERCOMPL is what handle_rxflvl_irq() clears as it pops.
 */
static void stm32n6_udc_grxstsp_pop(Stm32n6UdcState *s)
{
    Stm32n6UdcRxSts *ent;
    unsigned sts, ep, bytes;
    uint8_t action;

    if (s->rxsts_count == 0) {
        return;
    }
    ent = &s->rxsts[s->rxsts_head];
    s->rxsts_head = (s->rxsts_head + 1) % STM32N6_UDC_RXSTS_ENTRIES;
    s->rxsts_count--;

    sts = FIELD_EX32(ent->word, USB_GRXSTS, PKTSTS);
    ep = FIELD_EX32(ent->word, USB_GRXSTS, EPNUM);
    bytes = FIELD_EX32(ent->word, USB_GRXSTS, BYTCNT);
    action = ent->action;
    stm32n6_udc_update_irq(s);

    switch (sts) {
    case GRXSTS_PKTSTS_SETUPRX:
    case GRXSTS_PKTSTS_OUTRX:
        /* the pop makes this packet readable through the DFIFO window */
        s->rx_granted += ROUND_UP(bytes, 4);
        break;
    case GRXSTS_PKTSTS_SETUPDONE:
        if (action == STM32N6_UDC_RXSTS_ACT_SETUP_DONE) {
            /*
             * dcd_dwc2.c clears SETUP and STPKTRX as it pops this word, so
             * raising both is what makes its DOEPINT read non-zero.
             */
            stm32n6_udc_ep_raise(s, 0, EP_DIR_OUT,
                                 R_USB_DEPINT_SETUP_MASK |
                                 R_USB_DEPINT_STPKTRX_MASK);
            /* the driver has now seen the request: answer the host */
            stm32n6_udc_ep0_setup_delivered(s);
        }
        break;
    case GRXSTS_PKTSTS_OUTDONE:
        if (action == STM32N6_UDC_RXSTS_ACT_OUT_DONE) {
            stm32n6_udc_ep_raise(s, ep, EP_DIR_OUT,
                                 R_USB_DEPINT_XFRC_MASK);
        }
        break;
    default:
        break;
    }
}

/* ------------------------------------------------------------------
 * IN direction
 * ------------------------------------------------------------------
 */

static void stm32n6_udc_tx_pop(Stm32n6UdcState *s, Stm32n6UdcEP *e,
                               uint8_t *dst, unsigned n)
{
    if (e->tx_head + n <= STM32N6_UDC_EP_TX_BYTES) {
        memcpy(dst, e->txbuf + e->tx_head, n);
    } else {
        unsigned first = STM32N6_UDC_EP_TX_BYTES - e->tx_head;

        memcpy(dst, e->txbuf + e->tx_head, first);
        memcpy(dst + first, e->txbuf, n - first);
    }
    e->tx_head = (e->tx_head + n) % STM32N6_UDC_EP_TX_BYTES;
    e->tx_count -= n;
}

/*
 * Take the packet this endpoint would put on the wire next, popping it from
 * the Tx FIFO and retiring one armed packet. Returns false when nothing can
 * be transmitted yet: the endpoint is not enabled or armed, a partial
 * packet is still being written through the DFIFO window, or the driver has
 * not finished writing the packet the armed transfer describes (the core
 * knows the packet length from the transfer size and never transmits a
 * short FIFO underrun; it NAKs and asks for more through DIEPINT.TXFE).
 * *done reports that the transfer ends with this packet, which is when
 * XFERCOMPL is raised.
 */
static bool stm32n6_udc_ep_in_take(Stm32n6UdcState *s, unsigned ep,
                                   uint8_t *buf, unsigned *len, bool *done)
{
    Stm32n6UdcEP *e = stm32n6_udc_ep(s, ep, EP_DIR_IN);
    unsigned mps = stm32n6_udc_ep_mps(s, ep, EP_DIR_IN);
    unsigned pktn, need;
    uint32_t xfer;

    if (!stm32n6_udc_ep_armed(s, ep, EP_DIR_IN, &pktn, &xfer)) {
        return false;
    }
    if (e->tx_pend_bytes != 0) {
        return false;
    }
    need = MIN(xfer, mps);
    if (e->tx_count < need) {
        return false;
    }
    if (need) {
        stm32n6_udc_tx_pop(s, e, buf, need);
    }
    stm32n6_udc_ep_set_tsiz(s, ep, EP_DIR_IN, pktn - 1, xfer - need);
    *done = pktn == 1 || need < mps;
    if (*done) {
        /* the core realigns the Tx FIFO to the word boundary at the end
         * of a transfer: whatever padded the last packet is discarded */
        e->tx_head = 0;
        e->tx_count = 0;
    }
    *len = need;
    return true;
}

/*
 * Complete a host IN token that was held back because the endpoint had
 * nothing to send. Called from the guest's MMIO side only: a packet handed
 * to the USB core may not be completed from within its own handler.
 */
static void stm32n6_udc_ep_in_service(Stm32n6UdcState *s, unsigned ep)
{
    Stm32n6UdcEP *e = stm32n6_udc_ep(s, ep, EP_DIR_IN);
    USBPacket *p = e->park;
    USBDevice *udev = stm32n6_udc_udev(s);
    uint8_t buf[STM32N6_UDC_EP_TX_BYTES];
    unsigned len;
    bool done;

    if (!p) {
        return;
    }
    if (stm32n6_udc_ep_ctl(s, ep, EP_DIR_IN) &
        R_USB_DEPCTL_STALL_MASK) {
        e->park = NULL;
        p->status = USB_RET_STALL;
        usb_packet_complete(udev, p);
        return;
    }
    if (!stm32n6_udc_ep_in_take(s, ep, buf, &len, &done)) {
        return;
    }
    if (done) {
        stm32n6_udc_ep_raise(s, ep, EP_DIR_IN,
                             R_USB_DEPINT_XFRC_MASK);
    }
    e->park = NULL;
    usb_packet_copy(p, buf, len);
    p->status = USB_RET_SUCCESS;
    usb_packet_complete(udev, p);
}

static void stm32n6_udc_ep_in_stall_release(Stm32n6UdcState *s, unsigned ep)
{
    Stm32n6UdcEP *e = stm32n6_udc_ep(s, ep, EP_DIR_IN);
    USBPacket *p = e->park;
    USBDevice *udev = stm32n6_udc_udev(s);

    if (!p) {
        return;
    }
    /*
     * The guest has just set STALL on an endpoint holding an armed-but-dry
     * IN token (parked as USB_RET_ASYNC): answer that transaction with
     * STALL and release the park so the host channel retires instead of
     * remaining in flight. This runs from the guest's MMIO write callback,
     * not from inside the token handler, so completing the packet is safe
     * here.
     */
    e->park = NULL;
    p->status = USB_RET_STALL;
    usb_packet_complete(udev, p);
}

/* A host IN token that could not be answered is only deferrable on
 * control and bulk endpoints: the USB core rejects async periodic
 * transfers, so those get a NAK and the host retries the token. */
static bool stm32n6_udc_token_deferrable(USBPacket *p)
{
    return p->ep->type == USB_ENDPOINT_XFER_CONTROL ||
           p->ep->type == USB_ENDPOINT_XFER_BULK;
}

static void stm32n6_udc_handle_in(Stm32n6UdcState *s, unsigned ep,
                                  USBPacket *p)
{
    Stm32n6UdcEP *e = stm32n6_udc_ep(s, ep, EP_DIR_IN);
    uint8_t buf[STM32N6_UDC_EP_TX_BYTES];
    unsigned len;
    bool done;
    uint32_t ctlv = stm32n6_udc_ep_ctl(s, ep, EP_DIR_IN);

    if (ctlv & R_USB_DEPCTL_STALL_MASK) {
        p->status = USB_RET_STALL;
        return;
    }
    if (ctlv & R_USB_DEPCTL_NAKSTS_MASK) {
        /* the driver has the endpoint NAK'd: the core answers NAK
         * whatever is buffered */
        p->status = USB_RET_NAK;
        return;
    }
    if (!stm32n6_udc_ep_in_take(s, ep, buf, &len, &done)) {
        unsigned pktn;
        uint32_t xfer;

        if (stm32n6_udc_ep_armed(s, ep, EP_DIR_IN, &pktn, &xfer) &&
            e->tx_count == 0 && e->tx_pend_bytes == 0) {
            /* armed and dry: this is what refills the Tx FIFO */
            stm32n6_udc_ep_raise(s, ep, EP_DIR_IN,
                                 R_USB_DEPINT_TXFE_MASK);
        }
        if (!stm32n6_udc_token_deferrable(p)) {
            p->status = USB_RET_NAK;
            return;
        }
        e->park = p;
        p->status = USB_RET_ASYNC;
        return;
    }
    if (done) {
        stm32n6_udc_ep_raise(s, ep, EP_DIR_IN,
                             R_USB_DEPINT_XFRC_MASK);
    }
    usb_packet_copy(p, buf, len);
    p->status = USB_RET_SUCCESS;
}

/* ------------------------------------------------------------------
 * OUT direction
 * ------------------------------------------------------------------
 */

/*
 * Check that this host OUT packet can be accepted and report the payload
 * bytes the core takes: the driver must have armed a transfer with room
 * for it (the payload is clamped to the armed transfer size), and the
 * whole packet must fit the shared Rx FIFO, or the core NAKs it instead
 * of ACKing a truncated packet. A zero-length packet is a valid armed
 * packet (ZLP) and is accepted with zero payload bytes.
 */
static bool stm32n6_udc_rx_accept(Stm32n6UdcState *s, USBPacket *p,
                                  unsigned ep, unsigned *pktn,
                                  uint32_t *xfer, unsigned *bytes)
{
    unsigned size = usb_packet_size(p);

    if (!stm32n6_udc_ep_armed(s, ep, EP_DIR_OUT, pktn, xfer)) {
        return false;
    }
    if (size > stm32n6_udc_rx_free(s)) {
        return false;
    }
    *bytes = MIN(size, (unsigned)*xfer);
    return true;
}

static void stm32n6_udc_handle_out(Stm32n6UdcState *s, unsigned ep,
                                   USBPacket *p)
{
    uint32_t ctl = stm32n6_udc_ep_ctl(s, ep, EP_DIR_OUT);
    unsigned pktn, bytes, done, chunk, chunks, mps;
    uint32_t xfer;
    bool ends;

    if (ctl & R_USB_DEPCTL_STALL_MASK) {
        p->status = USB_RET_STALL;
        return;
    }
    if (stm32n6_udc_reg(s, DCTL) & R_USB_DCTL_GONSTS_MASK) {
        /* global OUT NAK is in effect: the core accepts nothing */
        p->status = USB_RET_NAK;
        return;
    }
    if (!stm32n6_udc_rx_accept(s, p, ep, &pktn, &xfer, &bytes)) {
        /* not armed, NAKed by the driver, or out of Rx FIFO space */
        p->status = USB_RET_NAK;
        return;
    }
    /*
     * The core acknowledges the packet and queues it for the driver. One
     * host transaction can carry more than one wire packet (hcd-dwc2.c
     * sends the whole transaction at once above 1536 bytes), so the accepted
     * payload is split the way the wire would have carried it: each wire
     * packet consumes one PKTCNT count and gets its own OUTRX status word,
     * and the driver reads the Rx FIFO one max-packet-sized piece at a
     * time. Only the packet that ends the transfer (count reaches zero or
     * the last chunk is shorter than MPS, including a ZLP) gets OUTDONE,
     * which is what raises DOEPINT.XFERCOMPL.
     */
    mps = stm32n6_udc_ep_mps(s, ep, EP_DIR_OUT);
    if (mps == 0 || mps > USB_RXSTS_MAX_BYTES) {
        mps = USB_RXSTS_MAX_BYTES;
    }
    chunks = 0;
    done = 0;
    chunk = 0;
    if (bytes == 0) {
        /* zero-length packet: one wire packet, and it ends the transfer */
        stm32n6_udc_rx_push(s, ep, 0, GRXSTS_PKTSTS_OUTRX,
                            STM32N6_UDC_RXSTS_ACT_NONE);
        chunks = 1;
    } else {
        for (;;) {
            chunk = MIN(bytes - done, mps);
            stm32n6_udc_rx_from_pkt(s, p, chunk);
            stm32n6_udc_rx_push(s, ep, chunk, GRXSTS_PKTSTS_OUTRX,
                                STM32N6_UDC_RXSTS_ACT_NONE);
            done += chunk;
            chunks++;
            if (done == bytes) {
                break;
            }
        }
    }
    ends = chunk < mps || chunks >= pktn;
    stm32n6_udc_ep_set_tsiz(s, ep, EP_DIR_OUT,
                            chunks < pktn ? pktn - chunks : 0,
                            xfer > bytes ? xfer - bytes : 0);
    if (ends) {
        stm32n6_udc_rx_push(s, ep, chunk, GRXSTS_PKTSTS_OUTDONE,
                            STM32N6_UDC_RXSTS_ACT_OUT_DONE);
        stm32n6_udc_ep_raise(s, ep, EP_DIR_OUT,
                             R_USB_DEPINT_XFRC_MASK);
    }
    p->status = USB_RET_SUCCESS;
}

/* ------------------------------------------------------------------
 * EP0 control transfers
 *
 * QEMU's USB core emulates the control pipe (hw/usb/core.c do_token_*), so
 * this model sees EP0 through USBDeviceClass.handle_control only: the SETUP
 * packet, and the status stage of an OUT-type transfer. The data stages are
 * carried by the core's own control-transfer buffer, which the driver's EP0
 * FIFO writes and the core's OUT acceptance both feed; see the file header.
 * ------------------------------------------------------------------
 */

static void stm32n6_udc_ep0_finish(Stm32n6UdcState *s, int status,
                                   uint32_t len)
{
    USBDevice *udev = stm32n6_udc_udev(s);
    USBPacket *p = s->ep0_packet;

    if (!p) {
        return;
    }
    s->ep0_packet = NULL;
    s->ep0_mirrored = 0;
    s->ep0_in_short = false;
    p->status = status;
    if (status == USB_RET_SUCCESS) {
        /*
         * The core shortens the IN data stage to what the device actually
         * reported, which is how a descriptor shorter than the host asked
         * for ends with a short packet.
         */
        p->actual_length = len;
    }
    usb_generic_async_ctrl_complete(udev, p);
}

/*
 * Mirror everything the driver has put into EP0's Tx FIFO into the core's
 * control buffer, and keep the deferred SETUP transaction parked until the
 * driver has armed the whole data stage. Each mirrored packet gets its
 * XFERCOMPL, which is what makes edpt_schedule_packets() queue the next
 * EP0 packet; the transfer is over when the driver arms EP0 OUT for the
 * status stage.
 */
static void stm32n6_udc_ep0_mirror(Stm32n6UdcState *s)
{
    USBDevice *udev = stm32n6_udc_udev(s);
    uint8_t buf[STM32N6_UDC_EP0_MPS];
    unsigned len;
    bool done;

    if (!s->ep0_packet) {
        return;
    }
    if (udev->setup_buf[0] & USB_DIR_IN) {
        /*
         * Mirror everything the driver has written, not just the packet
         * the SETUP transaction is parked on: the core serves the host's
         * IN tokens straight out of its control buffer and only advances
         * setup_index once the whole stage is present, while the driver
         * arms EP0 one 64-byte packet at a time (ep0_pending). Gating the
         * mirror on a parked packet would strand every packet after the
         * first at the 64-byte FIFO boundary.
         */
        while (s->ep0_mirrored < MIN((unsigned)udev->setup_len,
                                     sizeof(udev->data_buf)) &&
               stm32n6_udc_ep_in_take(s, 0, buf, &len, &done)) {
            if (s->ep0_mirrored + len > sizeof(udev->data_buf)) {
                len = sizeof(udev->data_buf) - s->ep0_mirrored;
            }
            memcpy(udev->data_buf + s->ep0_mirrored, buf, len);
            s->ep0_mirrored += len;
            if (len < STM32N6_UDC_EP0_MPS) {
                s->ep0_in_short = true;
            }
            if (done) {
                stm32n6_udc_ep_raise(s, 0, EP_DIR_IN,
                                     R_USB_DEPINT_XFRC_MASK);
            }
        }
        stm32n6_udc_ep0_setup_delivered(s);
    }
}

/*
 * Deliver the EP0 OUT bytes the core has already accepted on the device's
 * behalf into the shared Rx FIFO, so the guest gadget driver receives them
 * through the normal RXFLVL path. The core gives a device no data-stage
 * callback, so this runs when the driver arms EP0 OUT and again when the
 * status phase calls the class, by which point all the data has arrived.
 */
static void stm32n6_udc_ep0_out_sync(Stm32n6UdcState *s)
{
    USBDevice *udev = stm32n6_udc_udev(s);
    unsigned pktn, xfer, avail, mps, chunk;
    uint32_t xfer32;

    if (!udev || (udev->setup_buf[0] & USB_DIR_IN)) {
        /*
         * An armed EP0 OUT on an IN-type transfer is the status packet
         * being cleaned up or a duplicate poll, never new payload;
         * injecting a data event would hand the class phantom bytes for a
         * finished request and wedge its control state machine.
         */
        return;
    }
    if (!stm32n6_udc_ep_armed(s, 0, EP_DIR_OUT, &pktn, &xfer32)) {
        /* no armed EP0 OUT packet: nothing to deliver yet */
        return;
    }
    xfer = xfer32;
    avail = MIN((unsigned)udev->setup_index, sizeof(udev->data_buf));
    if (avail <= s->ep0_out_injected) {
        /*
         * No unconsumed payload: the data stage is over and already
         * delivered, or the host has not sent anything yet. This is the
         * only case to skip; setup_index == setup_len must still deliver
         * when bytes remain un-injected.
         */
        return;
    }
    mps = stm32n6_udc_ep_mps(s, 0, EP_DIR_OUT);
    if (mps == 0 || mps > USB_RXSTS_MAX_BYTES) {
        mps = USB_RXSTS_MAX_BYTES;
    }
    /*
     * EP0 can only have one packet armed at a time (TinyUSB schedules one
     * MPS-sized packet per arm, and only one packet for a <=64-byte
     * request), so deliver one packet-sized chunk and emit one
     * OUTRX/OUTDONE pair for it. DOEPTSIZ0 is decremented before the status
     * words can be popped, which is what makes the driver's byte-count
     * adjustment in RX_DATA report the bytes actually delivered.
     */
    chunk = MIN(avail - s->ep0_out_injected, mps);
    chunk = MIN(chunk, (unsigned)xfer);
    if (chunk == 0 ||
        s->rxsts_count > STM32N6_UDC_RXSTS_ENTRIES - 2 ||
        stm32n6_udc_rx_free(s) < ROUND_UP(chunk, 4)) {
        return;
    }
    stm32n6_udc_rx_write(s, udev->data_buf + s->ep0_out_injected, chunk);
    s->ep0_out_injected += chunk;
    stm32n6_udc_ep_set_tsiz(s, 0, EP_DIR_OUT, pktn - 1, xfer - chunk);
    stm32n6_udc_rx_push(s, 0, chunk, GRXSTS_PKTSTS_OUTRX,
                        STM32N6_UDC_RXSTS_ACT_NONE);
    stm32n6_udc_rx_push(s, 0, 0, GRXSTS_PKTSTS_OUTDONE,
                        STM32N6_UDC_RXSTS_ACT_OUT_DONE);
}

/*
 * The deferred SETUP transaction is answered once the driver has expressed
 * the transfer: EP0 armed for the status stage or for a zero-length IN, or
 * EP0 stalled. Until then the host waits, exactly as it would behind a core
 * whose driver has not taken the request out of the Rx FIFO yet.
 */
static void stm32n6_udc_ep0_setup_delivered(Stm32n6UdcState *s)
{
    USBDevice *udev = stm32n6_udc_udev(s);

    if (!s->ep0_packet) {
        /*
         * OUT-type transfers have no parked SETUP transaction: this is the
         * driver finishing the data stage, so mirror the payload the core
         * accepted into the driver's EP0 Rx FIFO and let the driver's own
         * completion release the parked status IN.
         */
        stm32n6_udc_ep0_out_sync(s);
        stm32n6_udc_ep_in_service(s, 0);
        return;
    }
    if (stm32n6_udc_ep_ctl(s, 0, EP_DIR_IN) & R_USB_DEPCTL_STALL_MASK) {
        stm32n6_udc_ep0_finish(s, USB_RET_STALL, 0);
        return;
    }
    if (udev->setup_buf[0] & USB_DIR_IN) {
        /*
         * The stage ends when the driver has sent everything it has:
         * silicon ends an IN stage on the driver's short (or zero
         * length) packet, whatever the host asked for. Waiting for the
         * host's wLength instead would strand every request that
         * answers with less than wLength (e.g. GET_DESCRIPTOR with a
         * wLength larger than the descriptor). Still wait for whole
         * packets: with EP0's 64-byte Tx FIFO the driver arms one
         * packet at a time, and finishing on the first full packet
         * would let the core truncate the stage to it.
         */
        if (!s->ep0_in_short &&
            s->ep0_mirrored < MIN((unsigned)udev->setup_len,
                                  sizeof(udev->data_buf))) {
            /* the driver has armed the data stage but not filled it yet */
            return;
        }
        /*
         * The data stage is served by the core out of the mirrored buffer;
         * report what the driver wrote so the stage ends on a short packet.
         */
        stm32n6_udc_ep0_finish(s, USB_RET_SUCCESS, s->ep0_mirrored);
    } else {
        stm32n6_udc_ep0_finish(s, USB_RET_SUCCESS, udev->setup_len);
    }
}

/* EP0 arming may complete the deferred SETUP or a held status packet */
static void stm32n6_udc_ep0_service(Stm32n6UdcState *s)
{
    stm32n6_udc_ep0_mirror(s);
    stm32n6_udc_ep0_out_sync(s);
    if (s->ep0_packet) {
        unsigned pktn;
        uint32_t xfer;
        uint32_t ctl = stm32n6_udc_ep_ctl(s, 0, EP_DIR_OUT);

        if (stm32n6_udc_ep_armed(s, 0, EP_DIR_OUT, &pktn, &xfer) ||
            (ctl & R_USB_DEPCTL_STALL_MASK)) {
            /* status stage of an IN transfer, or a stalled EP0 */
            stm32n6_udc_ep0_setup_delivered(s);
        } else if (stm32n6_udc_ep_armed(s, 0, EP_DIR_IN, &pktn, &xfer) &&
                   xfer == 0) {
            /* zero-length IN: this SETUP has no data stage */
            stm32n6_udc_ep0_setup_delivered(s);
        }
    } else {
        /* an OUT-type transfer is completing: release a parked status IN */
        stm32n6_udc_ep_in_service(s, 0);
    }
}

/* ------------------------------------------------------------------
 * Guest-visible register side effects
 * ------------------------------------------------------------------
 */

static void stm32n6_udc_ep_disable(Stm32n6UdcState *s, unsigned ep,
                                   unsigned dir)
{
    hwaddr coff = stm32n6_udc_ep_reg(ep, dir, R_CTL);
    uint32_t ctl = stm32n6_udc_reg(s, coff);
    USBPacket *held = NULL;

    stm32n6_udc_reg_set(s, coff,
                        ctl & ~R_USB_DEPCTL_EPENA_MASK);
    if (dir == EP_DIR_IN) {
        /*
         * Disabling the endpoint only stops it from answering: the host's
         * held IN token is NAK'd by silicon, not stalled, and is answered
         * normally once the driver arms the endpoint again (tinyusb does
         * exactly this disable-then-rearm dance around every EP0 IN
         * completion, so a stall here would kill the next status stage).
         */
        held = stm32n6_udc_ep(s, ep, EP_DIR_IN)->park;
    } else if (ep == 0 && s->ep0_packet) {
        /* the driver gave up on the request: fail it */
        stm32n6_udc_ep0_setup_delivered(s);
    }
    if (dir == EP_DIR_OUT) {
        stm32n6_udc_rx_drop_out(s);
    }
    stm32n6_udc_ep_drop(s, ep, dir);
    if (dir == EP_DIR_IN) {
        stm32n6_udc_ep(s, ep, EP_DIR_IN)->park = held;
    }
    /* edpt_disable() spins on this bit, so it must not need bus traffic */
    stm32n6_udc_ep_raise(s, ep, dir, R_USB_DEPINT_EPDISD_MASK);
}

static void stm32n6_udc_ep_write(Stm32n6UdcState *s, unsigned ep,
                                 unsigned dir, unsigned reg, uint32_t val)
{
    hwaddr coff = stm32n6_udc_ep_reg(ep, dir, R_CTL);
    hwaddr ioff = stm32n6_udc_ep_reg(ep, dir, R_INT);
    const uint32_t keep = R_USB_DEPCTL_NAKSTS_MASK;
    const uint32_t strobes = R_USB_DEPCTL_CNAK_MASK |
                             R_USB_DEPCTL_SNAK_MASK |
                             R_USB_DEPCTL_EPDIS_MASK |
                             R_USB_DEPCTL_SD0PID_MASK;
    uint32_t stored;

    if (reg == R_CTL) {
        stored = val & ~strobes;
        stored = (stored & ~keep) | (stm32n6_udc_reg(s, coff) & keep);
        if (val & R_USB_DEPCTL_SNAK_MASK) {
            stored |= R_USB_DEPCTL_NAKSTS_MASK;
            if (dir == EP_DIR_IN) {
                /* edpt_disable() polls for the NAK having taken effect */
                stm32n6_udc_reg_set(s, ioff,
                                    stm32n6_udc_reg(s, ioff) |
                                    R_USB_DEPINT_INEPNE_MASK);
            }
        }
        if (val & R_USB_DEPCTL_CNAK_MASK) {
            stored &= ~R_USB_DEPCTL_NAKSTS_MASK;
        }
        stm32n6_udc_reg_set(s, coff, stored);
        if (val & R_USB_DEPCTL_STALL_MASK) {
            if (dir == EP_DIR_IN) {
                stm32n6_udc_ep_in_stall_release(s, ep);
            }
            if (ep == 0) {
                /* the driver rejected the control request */
                stm32n6_udc_ep0_setup_delivered(s);
            }
        }
        if (val & R_USB_DEPCTL_EPDIS_MASK) {
            stm32n6_udc_ep_disable(s, ep, dir);
            return;
        }
        if (dir == EP_DIR_IN) {
            if (ep == 0) {
                stm32n6_udc_ep0_service(s);
            } else {
                stm32n6_udc_ep_in_service(s, ep);
            }
        } else if (ep == 0) {
            stm32n6_udc_ep0_service(s);
        } else {
            stm32n6_udc_ep0_out_sync(s);
        }
        return;
    }

    if (reg == R_INT) {
        /* write-1-to-clear, including INEPNE, TXFE, SETUP and STPKTRX */
        stm32n6_udc_reg_set(s, ioff, stm32n6_udc_reg(s, ioff) & ~val);
        stm32n6_udc_update_irq(s);
        return;
    }

    if (reg == R_TSIZ) {
        uint32_t v = val;

        if (ep == 0) {
            /* DOEPTSIZ0's STUPCNT field survives the driver's writes */
            uint32_t old = stm32n6_udc_reg(s,
                                           stm32n6_udc_ep_reg(ep, dir, reg));

            v = (old & R_USB_DEPTSIZ0_SUPCNT_MASK) | val;
        }
        stm32n6_udc_reg_set(s, stm32n6_udc_ep_reg(ep, dir, reg), v);
        if (dir == EP_DIR_IN) {
            if (ep == 0) {
                stm32n6_udc_ep0_service(s);
            } else {
                stm32n6_udc_ep_in_service(s, ep);
            }
        }
        return;
    }

    if (dir == EP_DIR_OUT && reg == R_TXFSTS) {
        /* no Tx FIFO status in the OUT endpoint block */
        return;
    }
    stm32n6_udc_reg_set(s, stm32n6_udc_ep_reg(ep, dir, reg), val);
}

/* ------------------------------------------------------------------
 * Reset, connect/disconnect
 * ------------------------------------------------------------------
 */

static void stm32n6_udc_state_reset(Stm32n6UdcState *s)
{
    unsigned ep;

    /* a control transfer that never completed is simply failed */
    stm32n6_udc_ep0_finish(s, USB_RET_STALL, 0);
    for (ep = 0; ep < STM32N6_UDC_EP_COUNT; ep++) {
        Stm32n6UdcEP *e = stm32n6_udc_ep(s, ep, EP_DIR_IN);

        if (e->park) {
            USBPacket *p = e->park;

            e->park = NULL;
            p->status = USB_RET_STALL;
            usb_packet_complete(stm32n6_udc_udev(s), p);
        }
        stm32n6_udc_ep_drop(s, ep, EP_DIR_IN);
        stm32n6_udc_ep_drop(s, ep, EP_DIR_OUT);
    }
    stm32n6_udc_rx_flush(s);
    s->ep0_mirrored = 0;
    s->ep0_in_short = false;
    s->ep0_out_injected = 0;
    /* real silicon boots soft-disconnected; drivers pull the bus in by
     * clearing DCTL.SDIS, which the pullup edge only sees from here */
    stm32n6_udc_reg_set(s, DCTL, FIELD_EX32(1, USB_DCTL, SDIS));
}

static void stm32n6_udc_core_reset(Stm32n6UdcState *s)
{
    uint32_t keep[] = {
        stm32n6_udc_reg(s, GRXFSIZ),
        stm32n6_udc_reg(s, GNPTXFSIZ),
        stm32n6_udc_reg(s, HPTXFSIZ),
    };
    uint32_t dieptxf[15];
    unsigned n;

    for (n = 0; n < ARRAY_SIZE(dieptxf); n++) {
        dieptxf[n] = stm32n6_udc_reg(s, DPTXFSIZN(n + 1));
    }

    memset(s->regs, 0, sizeof(s->regs));
    stm32n6_udc_state_reset(s);

    /* the FIFO size registers keep their contents across CSRST */
    stm32n6_udc_reg_set(s, GRXFSIZ, keep[0]);
    stm32n6_udc_reg_set(s, GNPTXFSIZ, keep[1]);
    stm32n6_udc_reg_set(s, HPTXFSIZ, keep[2]);
    for (n = 0; n < ARRAY_SIZE(dieptxf); n++) {
        stm32n6_udc_reg_set(s, DPTXFSIZN(n + 1), dieptxf[n]);
    }

    /* the reset is complete by the time the write returns */
    stm32n6_udc_reg_set(s, GRSTCTL, R_USB_GRSTCTL_CSRSTDONE_MASK);
    stm32n6_udc_update_irq(s);
}

static void stm32n6_udc_txflush(Stm32n6UdcState *s, unsigned fnum)
{
    unsigned ep, first, last;

    if (fnum == 0x10) {
        /* TxFifoNum 0x10 flushes every Tx FIFO */
        first = 0;
        last = STM32N6_UDC_EP_COUNT;
    } else if (fnum < STM32N6_UDC_EP_COUNT) {
        first = fnum;
        last = fnum + 1;
    } else {
        return;
    }
    for (ep = first; ep < last; ep++) {
        /*
         * A TxFIFO flush discards buffered payload only: a held IN token
         * is NAK'd by silicon until the endpoint is armed again, not
         * stalled. dcd_edpt_xfer() flushes the FIFO of the endpoint it is
         * about to arm, which may well be holding the next status token.
         */
        stm32n6_udc_ep_drop(s, ep, EP_DIR_IN);
    }
}

/* Connect/disconnect the gadget device from the host bus */
static void stm32n6_udc_pullup(Stm32n6UdcState *s, bool on)
{
    USBDevice *udev = stm32n6_udc_udev(s);
    Error *err = NULL;
    if (!udev) {
        /* no gadget device bound to this controller */
        return;
    }
    if (!udev->port) {
        /* not attached to a host controller bus */
        return;
    }
    if (on && !udev->attached) {
        usb_device_attach(udev, &err);
        if (err) {
            warn_report_err(err);
        }
    } else if (!on && udev->attached) {
        stm32n6_udc_state_reset(s);
        usb_device_detach(udev);
        stm32n6_udc_update_irq(s);
    }
}

/* ------------------------------------------------------------------
 * MMIO
 * ------------------------------------------------------------------
 */

static uint64_t stm32n6_udc_fifo_read(void *opaque, hwaddr addr,
                                      unsigned size)
{
    Stm32n6UdcState *s = opaque;
    unsigned chan = (addr - STM32N6_UDC_DFIFO_BASE) /
                    STM32N6_UDC_DFIFO_STRIDE;
    Stm32n6UdcEP *e;
    uint32_t w = 0;
    unsigned i;

    if (chan >= STM32N6_UDC_EP_COUNT) {
        return 0;
    }
    if (chan == 0) {
        /*
         * The Rx FIFO window pops one word per access - whatever its
         * width, and only for status words the driver has already popped
         * off GRXSTSP: data whose status word is still queued must stay
         * behind the read pointer. The tail of a short packet is read
         * with byte accesses (tu_hwfifo_read()), and silicon still
         * consumes the whole word each time, so the remainder of a
         * partially consumed word must stay available at its lane.
         */
        unsigned take = MIN(4u, MIN(s->rx_granted, s->rx_count));
        unsigned pos = addr - STM32N6_UDC_DFIFO_BASE;
        unsigned keep;

        if (s->rx_word_addr != pos) {
            s->rx_word_addr = pos;
            s->rx_word_keep = 0;
        }
        keep = s->rx_word_keep;
        for (i = keep; i < keep + size; i++) {
            if (i < 4) {
                unsigned idx = (s->rx_head + i) % stm32n6_udc_rx_cap(s);

                w |= (uint32_t)s->rxfifo[idx] << (8 * i);
            }
        }
        s->rx_word_keep = keep + size;
        if (s->rx_word_keep >= 4) {
            unsigned consumed = MIN(s->rx_count, 4u);

            s->rx_word_keep = 0;
            s->rx_word_addr = ~0;
            s->rx_head = (s->rx_head + 4) % stm32n6_udc_rx_cap(s);
            s->rx_count -= consumed;
            s->rx_granted = s->rx_granted > 4 ? s->rx_granted - 4 : 0;
            /* a read frees the FIFO bytes it consumed */
            s->rx_expected = s->rx_expected > consumed ?
                             s->rx_expected - consumed : 0;
        }
        (void)take;
        return w >> (8 * keep);
    }

    e = stm32n6_udc_ep(s, chan, EP_DIR_IN);
    if (e->tx_count < 4) {
        return 0;
    }
    for (i = 0; i < 4; i++) {
        unsigned idx = (e->tx_head + i) % STM32N6_UDC_EP_TX_BYTES;

        w |= (uint32_t)e->txbuf[idx] << (8 * i);
    }
    e->tx_head = (e->tx_head + 4) % STM32N6_UDC_EP_TX_BYTES;
    e->tx_count -= 4;
    return w;
}


/* A full word has been written through an endpoint's Tx FIFO window */
static void stm32n6_udc_tx_commit(Stm32n6UdcState *s, unsigned ep)
{
    Stm32n6UdcEP *e = stm32n6_udc_ep(s, ep, EP_DIR_IN);
    unsigned pos = (e->tx_head + e->tx_count) % STM32N6_UDC_EP_TX_BYTES;

    e->tx_pend_bytes = 0;
    if (e->tx_count + 4 > stm32n6_udc_tx_depth(s, ep) * 4) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "%s: EP%u Tx FIFO overflow, word dropped\n",
                      __func__, ep);
        return;
    }
    if (pos + 4 <= STM32N6_UDC_EP_TX_BYTES) {
        memcpy(e->txbuf + pos, e->tx_pend, 4);
    } else {
        unsigned first = STM32N6_UDC_EP_TX_BYTES - pos;

        memcpy(e->txbuf + pos, e->tx_pend, first);
        memcpy(e->txbuf, e->tx_pend + first, 4 - first);
    }
    e->tx_count += 4;
    if (ep == 0) {
        stm32n6_udc_ep0_service(s);
    } else {
        stm32n6_udc_ep_in_service(s, ep);
    }
}

static void stm32n6_udc_fifo_write(void *opaque, hwaddr addr,
                                   uint64_t value, unsigned size)
{
    Stm32n6UdcState *s = opaque;
    unsigned chan = (addr - STM32N6_UDC_DFIFO_BASE) /
                    STM32N6_UDC_DFIFO_STRIDE;
    Stm32n6UdcEP *e;

    if (chan >= STM32N6_UDC_EP_COUNT) {
        return;
    }
    /* DFIFO(n) writes go to endpoint n's Tx FIFO; DFIFO(0) is EP0's. A
     * size-byte write carries that many payload bytes; drivers pack the
     * final partial word of a packet into a full 32-bit write, and the
     * core realigns at the end of the transfer. */
    e = stm32n6_udc_ep(s, chan, EP_DIR_IN);
    for (unsigned i = 0; i < size; i++) {
        e->tx_pend[e->tx_pend_bytes++] = value >> (8 * i);
        if (e->tx_pend_bytes == 4) {
            stm32n6_udc_tx_commit(s, chan);
        }
    }
}

static uint64_t stm32n6_udc_read(void *opaque, hwaddr addr, unsigned size)
{
    Stm32n6UdcState *s = opaque;
    unsigned ep, dir, reg;

    if (addr >= STM32N6_UDC_DFIFO_BASE) {
        return stm32n6_udc_fifo_read(opaque, addr, size);
    }

    switch (addr) {
    case GRSTCTL:
        /* reset and flush requests self-clear; AHB idle always wins */
        return (stm32n6_udc_reg(s, GRSTCTL) &
                ~(R_USB_GRSTCTL_CSRST_MASK |
                  R_USB_GRSTCTL_RXFFLSH_MASK |
                  R_USB_GRSTCTL_TXFFLSH_MASK)) |
               GRSTCTL_AHBIDLE;
    case GINTSTS:
        return stm32n6_udc_reg(s, GINTSTS) | stm32n6_udc_gint_composed(s);
    case GRXSTSR:
        if (s->rxsts_count) {
            return s->rxsts[s->rxsts_head].word;
        }
        return 0;
    case GRXSTSP:
        {
            uint32_t w = 0;

            if (s->rxsts_count) {
                w = s->rxsts[s->rxsts_head].word;
            }
            stm32n6_udc_grxstsp_pop(s);
            return w;
        }
    case DAINT:
        {
            uint32_t d = 0;
            unsigned n;

            for (n = 0; n < STM32N6_UDC_EP_COUNT; n++) {
                if (stm32n6_udc_ep_int(s, n, EP_DIR_IN)) {
                    d |= BIT(n);
                }
                if (stm32n6_udc_ep_int(s, n, EP_DIR_OUT)) {
                    d |= BIT(16 + n);
                }
            }
            return d;
        }
    case DSTS:
        /* dedicated full-speed PHY at 48 MHz, no suspend state modelled */
        return FIELD_DP32(0, USB_DSTS_C, ENUMSPD, DSTS_ENUMSPD_FS48);
    case GSNPSID:
        return USB_GSNPSID_VALUE;
    case GHWCFG1:
        return 0;
    case GHWCFG2:
        return USB_GHWCFG2_VALUE;
    case GHWCFG3:
        return ((uint32_t)s->fifo_depth << GHWCFG3_DFIFO_DEPTH_SHIFT) |
               USB_GHWCFG3_SIZES;
    case GHWCFG4:
        return USB_GHWCFG4_VALUE;
    case GNPTXSTS:
    case HPTXSTS:
        /* device mode: the host Tx FIFO queues read empty */
        return 0;
    }

    if (stm32n6_udc_ep_decode(addr, &ep, &dir, &reg)) {
        if (dir == EP_DIR_IN && reg == R_TXFSTS) {
            Stm32n6UdcEP *e = stm32n6_udc_ep(s, ep, EP_DIR_IN);
            unsigned depth = stm32n6_udc_tx_depth(s, ep) * 4;
            unsigned used = e->tx_count + e->tx_pend_bytes;
            unsigned free = depth > used ? depth - used : 0;

            return free / 4;
        }
        if (dir == EP_DIR_OUT && reg == R_TXFSTS) {
            return 0;
        }
    }
    return stm32n6_udc_reg(s, addr);
}

static void stm32n6_udc_write(void *opaque, hwaddr addr, uint64_t value,
                              unsigned size)
{
    Stm32n6UdcState *s = opaque;
    uint32_t v = value;
    unsigned ep, dir, reg;

    if (addr >= STM32N6_UDC_DFIFO_BASE) {
        stm32n6_udc_fifo_write(opaque, addr, value, size);
        return;
    }

    switch (addr) {
    case GRSTCTL:
        {
            uint32_t old = stm32n6_udc_reg(s, GRSTCTL);

            if (v & R_USB_GRSTCTL_CSRST_MASK) {
                stm32n6_udc_core_reset(s);
                return;
            }
            if (v & R_USB_GRSTCTL_RXFFLSH_MASK) {
                stm32n6_udc_rx_flush(s);
            }
            if (v & R_USB_GRSTCTL_TXFFLSH_MASK) {
                stm32n6_udc_txflush(s, FIELD_EX32(v, USB_GRSTCTL, TXFNUM));
            }
            /*
             * CSRSTDONE is write-1-to-clear, the reset and flush request
             * bits never read back set, and TXFNUM and DMAREQ take the
             * written value.
             */
            stm32n6_udc_reg_set(s, GRSTCTL,
                                (old & R_USB_GRSTCTL_CSRSTDONE_MASK
                                 & ~v) |
                                (v & (R_USB_GRSTCTL_TXFNUM_MASK |
                                      R_USB_GRSTCTL_DMAREQ_MASK)));
        }
        break;
    case GOTGINT:
    case GINTSTS:
        /* write-1-to-clear status; composed bits ignore writes */
        stm32n6_udc_reg_set(s, addr, stm32n6_udc_reg(s, addr) & ~v);
        break;
    case DCTL:
        {
            bool was = stm32n6_udc_reg(s, DCTL) & R_USB_DCTL_SDIS_MASK;
            uint32_t stored = v & ~(R_USB_DCTL_SGINAK_MASK |
                                    R_USB_DCTL_CGINAK_MASK |
                                    R_USB_DCTL_SGONAK_MASK |
                                    R_USB_DCTL_CGONAK_MASK);

            if (v & R_USB_DCTL_SGONAK_MASK) {
                stored |= R_USB_DCTL_GONSTS_MASK;
            }
            if (v & R_USB_DCTL_CGONAK_MASK) {
                stored &= ~R_USB_DCTL_GONSTS_MASK;
            }
            stm32n6_udc_reg_set(s, addr, stored);
            if (was && !(stored & R_USB_DCTL_SDIS_MASK)) {
                stm32n6_udc_pullup(s, true);
            } else if (!was &&
                       (stored & R_USB_DCTL_SDIS_MASK)) {
                stm32n6_udc_pullup(s, false);
            }
        }
        break;
    case DCFG:
        stm32n6_udc_reg_set(s, addr, v);
        {
            USBDevice *udev = stm32n6_udc_udev(s);

            if (udev) {
                /* the host controller routes tokens by udev->addr */
                udev->addr = (v & DCFG_DEVADDR_MASK) >> DCFG_DEVADDR_SHIFT;
            }
        }
        break;
    case DSTS:
    case DAINT:
    case GNPTXSTS:
    case HPTXSTS:
    case GSNPSID:
    case GHWCFG1:
    case GHWCFG2:
    case GHWCFG3:
    case GHWCFG4:
        /* read-only status and configuration: writes are dropped */
        return;
    default:
        if (stm32n6_udc_ep_decode(addr, &ep, &dir, &reg)) {
            stm32n6_udc_ep_write(s, ep, dir, reg, v);
        } else {
            stm32n6_udc_reg_set(s, addr, v);
        }
        break;
    }

    stm32n6_udc_update_irq(s);
}

static const MemoryRegionOps stm32n6_udc_ops = {
    .read = stm32n6_udc_read,
    .write = stm32n6_udc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = {
        .min_access_size = 4,
        .max_access_size = 4,
        .unaligned = false,
    },
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
        .unaligned = false,
    },
};

/* ------------------------------------------------------------------
 * SysBus device
 * ------------------------------------------------------------------
 */

static void stm32n6_udc_reset_hold(Object *obj, ResetType type)
{
    Stm32n6UdcState *s = STM32N6_UDC(obj);

    memset(s->regs, 0, sizeof(s->regs));
    stm32n6_udc_state_reset(s);
    stm32n6_udc_update_irq(s);

    /*
     * A machine reset drops the gadget connection; the guest re-attaches
     * when its driver clears DCTL.SDIS during initialisation.
     */
    if (s->usbgadget) {
        USBDevice *udev = USB_DEVICE(s->usbgadget);

        if (udev->port && udev->attached) {
            usb_device_detach(udev);
        }
    }
}

static void stm32n6_udc_realize(DeviceState *dev, Error **errp)
{
    Stm32n6UdcState *s = STM32N6_UDC(dev);

    if (s->fifo_depth == 0 || s->fifo_depth > STM32N6_UDC_FIFO_DEPTH_MAX) {
        error_setg(errp, "%s: fifo-depth must be 1..%d", TYPE_STM32N6_UDC,
                   STM32N6_UDC_FIFO_DEPTH_MAX);
        return;
    }
    s->rxfifo = g_new0(uint8_t, s->fifo_depth * 4);
    s->rxsts = g_new0(Stm32n6UdcRxSts, STM32N6_UDC_RXSTS_ENTRIES);
}

static void stm32n6_udc_finalize(Object *obj)
{
    Stm32n6UdcState *s = STM32N6_UDC(obj);

    g_free(s->rxfifo);
    g_free(s->rxsts);
}

static const Property stm32n6_udc_properties[] = {
    DEFINE_PROP_UINT32("fifo-depth", Stm32n6UdcState, fifo_depth,
                       STM32N6_UDC_FIFO_DEPTH_DEFAULT),
};

static void stm32n6_udc_init(Object *obj)
{
    Stm32n6UdcState *s = STM32N6_UDC(obj);

    memory_region_init_io(&s->mmio, obj, &stm32n6_udc_ops, s,
                          TYPE_STM32N6_UDC, STM32N6_UDC_MMIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mmio);
    qdev_init_gpio_out_named(DEVICE(obj), &s->irq, STM32N6_UDC_IRQ_NAME, 1);
    /*
     * Bound from the gadget's realize, which necessarily runs after
     * the controller is realized: settable at any time (aspeed-udc
     * does the same).
     */
    object_property_add_link(obj, "usbgadget", TYPE_STM32N6_UDC_GADGET,
                             (Object **)&s->usbgadget,
                             object_property_allow_set_link, 0);
}

static void stm32n6_udc_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    device_class_set_props(dc, stm32n6_udc_properties);
    dc->realize = stm32n6_udc_realize;
    dc->desc = "STM32N6 USB OTG core (DWC2 device-mode controller)";
    rc->phases.hold = stm32n6_udc_reset_hold;
}

/* ------------------------------------------------------------------
 * USB gadget device: the bus side of the core
 *
 * These callbacks run in the context of the DWC2 host controller. They
 * produce exactly what the core would put on the wire for the token: accept
 * and acknowledge, STALL, NAK, or hold the packet back for the guest gadget
 * driver to answer from an interrupt.
 * ------------------------------------------------------------------
 */

static void stm32n6_udc_gadget_handle_attach(USBDevice *udev)
{
    stm32n6_udc_state_reset(STM32N6_UDC_GADGET(udev)->udc);
}

static void stm32n6_udc_gadget_handle_reset(USBDevice *udev)
{
    Stm32n6UdcState *s = STM32N6_UDC_GADGET(udev)->udc;

    stm32n6_udc_reg_set(s, DCFG, 0);
    stm32n6_udc_state_reset(s);

    /*
     * dcd_dwc2.c resets its endpoint state on USBRST and reads the
     * negotiated speed on ENUMDONE; both are latched here so the guest
     * cannot miss either edge (the host holds reset far longer than the
     * guest can take to answer the interrupt).
     */
    stm32n6_udc_reg_set(s, GINTSTS,
                        stm32n6_udc_reg(s, GINTSTS) | GINTSTS_USBRST |
                        GINTSTS_ENUMDONE);
    stm32n6_udc_update_irq(s);
}

static void stm32n6_udc_gadget_handle_control(USBDevice *udev, USBPacket *p,
                                              int request, int value,
                                              int index, int length,
                                              uint8_t *data)
{
    Stm32n6UdcState *s = STM32N6_UDC_GADGET(udev)->udc;
    Stm32n6UdcEP *e = stm32n6_udc_ep(s, 0, EP_DIR_IN);
    unsigned bytes;

    if (p->pid != USB_TOKEN_SETUP && p->pid != USB_TOKEN_IN) {
        p->status = USB_RET_STALL;
        return;
    }
    if (p->pid == USB_TOKEN_IN) {
        /*
         * Status stage of an OUT-type transfer: hw/usb/core.c runs
         * usb_device_handle_control() from do_token_in at SETUP_STATE_ACK
         * and from no other place for these requests. The driver already
         * saw the SETUP at its own transaction, so there is nothing to
         * deliver here beyond the core-side effect of SET_ADDRESS and the
         * OUT payload the core accepted on the driver's behalf. Answer the
         * status the way silicon would once the driver has armed EP0 IN;
         * hold the token only while the driver is still on its way.
         */
        if (s->rxsts_count <= STM32N6_UDC_RXSTS_ENTRIES - 4 &&
            stm32n6_udc_rx_free(s) >= ROUND_UP(sizeof(udev->setup_buf), 4)) {
            stm32n6_udc_rx_write(s, udev->setup_buf,
                                 sizeof(udev->setup_buf));
            stm32n6_udc_rx_push(s, 0, sizeof(udev->setup_buf),
                                GRXSTS_PKTSTS_SETUPRX,
                                STM32N6_UDC_RXSTS_ACT_NONE);
            stm32n6_udc_rx_push(s, 0, 0, GRXSTS_PKTSTS_SETUPDONE,
                                STM32N6_UDC_RXSTS_ACT_SETUP_DONE);
        }
        if ((udev->setup_buf[0] & (USB_TYPE_MASK | USB_RECIP_MASK)) == 0 &&
            udev->setup_buf[1] == USB_REQ_SET_ADDRESS) {
            udev->addr = value;
        }
        stm32n6_udc_ep0_out_sync(s);
        if (stm32n6_udc_ep_ctl(s, 0, EP_DIR_IN) &
            R_USB_DEPCTL_STALL_MASK) {
            p->status = USB_RET_STALL;
            return;
        }
        if (stm32n6_udc_ep_ctl(s, 0, EP_DIR_IN) &
            R_USB_DEPCTL_EPENA_MASK) {
            /* the driver armed the status packet already: answer now */
            if (e->park) {
                /*
                 * A transaction parked for an earlier token: its host
                 * channel is gone (the hcd cancels through
                 * gadget_cancel_packet), and a packet may never be
                 * completed from inside this callback anyway.
                 */
                e->park = NULL;
            }
            p->status = USB_RET_SUCCESS;
            return;
        }
        if (e->park) {
            /* stale status transaction of an abandoned transfer */
            e->park->status = USB_RET_STALL;
            usb_packet_complete(udev, e->park);
        }
        e->park = p;
        p->status = USB_RET_ASYNC;
        return;
    }

    /* a SETUP aborts whatever the previous control transfer left behind */
    stm32n6_udc_ep0_finish(s, USB_RET_STALL, 0);
    if (e->park) {
        e->park->status = USB_RET_STALL;
        usb_packet_complete(udev, e->park);
        e->park = NULL;
    }
    stm32n6_udc_rx_drop_out(s);
    s->ep0_mirrored = 0;
    s->ep0_in_short = false;
    s->ep0_out_injected = 0;
    /*
     * Silicon flushes EP0's IN data phase the moment a new SETUP is
     * captured: a status-ZLP or partial-data arm left over from the
     * previous transfer must not linger, or the mirror would drain it
     * as the first packet of this request and inject a stale
     * XFERCOMPL (and with it a bogus "transfer complete" event) into
     * the driver's brand-new control transfer.
     */
    stm32n6_udc_ep_set_tsiz(s, 0, EP_DIR_IN, 0, 0);
    e->tx_head = 0;
    e->tx_count = 0;
    e->tx_pend_bytes = 0;

    bytes = sizeof(udev->setup_buf);
    if (stm32n6_udc_rx_free(s) < bytes ||
        s->rxsts_count > STM32N6_UDC_RXSTS_ENTRIES - 2) {
        p->status = USB_RET_NAK;
        return;
    }
    /*
     * SETUP is accepted whatever the EP0 OUT armed or NAK state is; up to
     * three may be captured back to back and only the last is delivered,
     * which is what the driver's single setup buffer models.
     */
    stm32n6_udc_rx_write(s, udev->setup_buf, bytes);
    stm32n6_udc_rx_push(s, 0, bytes, GRXSTS_PKTSTS_SETUPRX,
                        STM32N6_UDC_RXSTS_ACT_NONE);
    stm32n6_udc_rx_push(s, 0, 0, GRXSTS_PKTSTS_SETUPDONE,
                        STM32N6_UDC_RXSTS_ACT_SETUP_DONE);
    /* the driver may already be holding a status packet */
    stm32n6_udc_ep_in_service(s, 0);

    if ((request >> 8) == 0 && (request & 0xff) == USB_REQ_SET_ADDRESS) {
        /*
         * The request reaches the guest driver while the device still
         * answers at its old address and nothing else in the core adopts the
         * new one, so apply it as this transfer completes; the host's next
         * transaction has to find the device by it (aspeed-udc.c does the
         * same for its gadget).
         */
        udev->addr = value;
    }
    if (!(udev->setup_buf[0] & USB_DIR_IN)) {
        /*
         * The core acknowledges a SETUP packet as soon as the payload has
         * reached the Rx FIFO and then runs the data and status stages
         * itself, so the transaction need not wait for the guest driver.
         */
        return;
    }
    /*
     * An IN data stage cannot be answered before the driver has put the
     * payload into EP0's Tx FIFO, so hold the transaction until the driver
     * has armed the status stage or stalled the endpoint: the host simply
     * stalls behind this transaction, as it would behind a core whose
     * driver has not been scheduled yet.
     */
    s->ep0_packet = p;
    p->status = USB_RET_ASYNC;
}

static void stm32n6_udc_gadget_handle_data(USBDevice *udev, USBPacket *p)
{
    Stm32n6UdcState *s = STM32N6_UDC_GADGET(udev)->udc;
    unsigned ep = p->ep->nr;

    /*
     * The control endpoint never reaches handle_data: hw/usb/core.c runs
     * the control pipe through handle_control and its own state machine.
     */
    if (ep == 0 || ep >= STM32N6_UDC_EP_COUNT) {
        p->status = USB_RET_STALL;
        return;
    }
    if (p->ep->type == USB_ENDPOINT_XFER_ISOC) {
        /* isochronous data is not modelled */
        p->status = USB_RET_NAK;
        return;
    }
    if (!udev->attached) {
        p->status = USB_RET_NAK;
        return;
    }
    if (p->pid == USB_TOKEN_OUT) {
        stm32n6_udc_handle_out(s, ep, p);
    } else {
        stm32n6_udc_handle_in(s, ep, p);
    }
}

static void stm32n6_udc_gadget_cancel_packet(USBDevice *udev, USBPacket *p)
{
    Stm32n6UdcState *s = STM32N6_UDC_GADGET(udev)->udc;
    unsigned ep;

    if (s->ep0_packet == p) {
        s->ep0_packet = NULL;
    }
    for (ep = 0; ep < STM32N6_UDC_EP_COUNT; ep++) {
        if (s->ep[ep][EP_DIR_IN].park == p) {
            s->ep[ep][EP_DIR_IN].park = NULL;
        }
    }
}

static void stm32n6_udc_gadget_realize(USBDevice *udev, Error **errp)
{
    Stm32n6UdcGadget *dev = STM32N6_UDC_GADGET(udev);

    if (!dev->udc) {
        error_setg(errp, "%s: 'udc' link is not set",
                   TYPE_STM32N6_UDC_GADGET);
        return;
    }
    /* bind this gadget to its controller through the link property */
    object_property_set_link(OBJECT(dev->udc), "usbgadget", OBJECT(dev),
                             &error_abort);

    /* the N6 core drives its dedicated full-speed PHY on USB1 */
    udev->auto_attach = 0;
    udev->speed = USB_SPEED_FULL;
    udev->speedmask = USB_SPEED_MASK_FULL;
}

static void stm32n6_udc_gadget_unrealize(USBDevice *udev)
{
    Stm32n6UdcGadget *dev = STM32N6_UDC_GADGET(udev);

    if (dev->udc && dev->udc->usbgadget == dev) {
        object_property_set_link(OBJECT(dev->udc), "usbgadget", NULL,
                                 &error_abort);
    }
}

static const Property stm32n6_udc_gadget_properties[] = {
    DEFINE_PROP_LINK("udc", Stm32n6UdcGadget, udc, TYPE_STM32N6_UDC,
                     Stm32n6UdcState *),
};

static void stm32n6_udc_gadget_class_init(ObjectClass *klass,
                                          const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    USBDeviceClass *uc = USB_DEVICE_CLASS(klass);

    dc->desc = "STM32N6 DWC2 gadget device";
    uc->product_desc = "STM32N6 DWC2 gadget";
    uc->realize = stm32n6_udc_gadget_realize;
    uc->unrealize = stm32n6_udc_gadget_unrealize;
    uc->handle_attach = stm32n6_udc_gadget_handle_attach;
    uc->handle_reset = stm32n6_udc_gadget_handle_reset;
    uc->handle_control = stm32n6_udc_gadget_handle_control;
    uc->handle_data = stm32n6_udc_gadget_handle_data;
    uc->cancel_packet = stm32n6_udc_gadget_cancel_packet;
    device_class_set_props(dc, stm32n6_udc_gadget_properties);
}

static const TypeInfo stm32n6_udc_types[] = {
    {
        .name          = TYPE_STM32N6_UDC,
        .parent        = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(Stm32n6UdcState),
        .instance_init = stm32n6_udc_init,
        .instance_finalize = stm32n6_udc_finalize,
        .class_init    = stm32n6_udc_class_init,
    },
    {
        .name          = TYPE_STM32N6_UDC_GADGET,
        .parent        = TYPE_USB_DEVICE,
        .instance_size = sizeof(Stm32n6UdcGadget),
        .class_init    = stm32n6_udc_gadget_class_init,
    },
};

DEFINE_TYPES(stm32n6_udc_types)
