/*
 * STM32N6 USB OTG (Synopsys DWC2) device-mode register shell + HS PHYC
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 * See the COPYING file in the top-level directory.
 *
 * Two devices, both register shells: driver init sequences (STM32Cube
 * HAL/LL, TinyUSB dwc2 dcd) must complete without hanging; the USB
 * data path and host-side operation are OUT OF SCOPE and not modelled
 * (no traffic is ever generated, no interrupt is ever raised).
 *
 * TYPE_STM32N6_USB: DWC2 core in its STM32N6 configuration. Register
 * offsets follow USB_OTG_GlobalTypeDef / USB_OTG_DeviceTypeDef /
 * USB_OTG_INEndpointTypeDef / USB_OTG_OUTEndpointTypeDef in the ST CMSIS
 * device header (stm32n657xx.h), which matches the layout used by
 * TinyUSB (src/portable/synopsys/dwc2/dwc2_type.h).
 *
 * Global registers (0x000 .. 0x3FF):
 *   GOTGCTL    0x000  OTG control                  (plain RW)
 *   GOTGINT    0x004  OTG interrupt status         (W1C, never set)
 *   GAHBCFG    0x008  AHB configuration            (plain RW, bit 0 GINT
 *                                                   gates the IRQ line)
 *   GUSBCFG    0x00C  USB configuration            (plain RW)
 *   GRSTCTL    0x010  core reset: AHBIDL reads 1, CSRST self-clears and
 *                                                   resets the register
 *                                                   file (see below),
 *                                                   CSRSTDONE set by a
 *                                                   CSRST write, W1C,
 *                                                   RXFFLSH / TXFFLSH
 *                                                   never read back set
 *   GINTSTS    0x014  interrupt status             (W1C, never set; bit
 *                                                   28 STOPSCLK mirrors
 *                                                   PCGCTL.STOPCLK)
 *   GINTMSK    0x018  interrupt mask               (plain RW)
 *   GRXSTSR    0x01C  Rx status read               (reads 0, no traffic)
 *   GRXSTSP    0x020  Rx status read & pop         (reads 0, no traffic)
 *   GRXFSIZ    0x024  Rx FIFO size                  (plain RW, survives
 *                                                   core soft reset)
 *   GNPTXFSIZ  0x028  non-periodic Tx FIFO size    (plain RW, survives
 *                                                   core soft reset)
 *   HNPTXSTS   0x02C  Tx status                    (reads 0, no traffic)
 *   GCCFG      0x038  general core configuration   (plain RW)
 *   GUID       0x03C  user ID                      (plain RW)
 *   GSNPSID    0x040  core ID                      (RO, 0x4F54203A)
 *   GHWCFG1    0x044  HW config 1                  (RO, 0: all EPs
 *                                                   bidirectional)
 *   GHWCFG2    0x048  HW config 2                  (RO, model choice,
 *                                                   see the .c file)
 *   GHWCFG3    0x04C  HW config 3                  (RO, dfifo depth from
 *                                                   the "fifo-depth"
 *                                                   property)
 *   GHWCFG4    0x050  HW config 4                  (RO, no descriptor
 *                                                   DMA: the driver must
 *                                                   take the buffered
 *                                                   path)
 *   GLPMCFG    0x054, GPWRDN 0x058, GDFIFOCFG 0x05C, GADPCTL 0x060
 *                                                   (plain RW)
 *   HPTXFSIZ   0x100, DIEPTXF[15] 0x104..0x13C     (plain RW, survive
 *                                                   core soft reset)
 *
 * Device registers (0x800 .. 0x8FF): plain RW, except
 *   DSTS       0x808  device status                (plain RW, reads 0)
 *   DAINT      0x818  all-endpoint interrupt       (reads 0)
 *
 * Endpoint registers: IN EPn at 0x900 + 0x20 * n, OUT EPn at
 * 0xB00 + 0x20 * n (n = 0..15), plain RW, except
 *   DIEPINT    +0x08  IN endpoint interrupt        (W1C, never set)
 *   DTXFSTS    +0x18  Tx FIFO status               (reads 0, no traffic)
 *   DOEPINT    +0x08  OUT endpoint interrupt       (W1C, never set)
 *
 * PCGCTL       0xE00  clock gating control         (RW; STOPCLK mirrors
 *                                                   into GINTSTS bit 28)
 * PCGCTL1      0xE04  clock gating control 1       (plain RW)
 *
 * FIFO window (0x1000 .. 0x1000 + fifo-depth * 4): plain RW words; above
 * the configured depth reads return 0 and writes are dropped. The rest
 * of the 0x10000 window (host block 0x400 .. 0x6FF and the gaps) is
 * reserved space backed by plain RW storage.
 *
 * Core soft reset (GRSTCTL.CSRST): clears every core and device register
 * to its reset value (0), except that GRSTCTL itself only self-clears
 * the request bits, the FIFO size registers (GRXFSIZ, GNPTXFSIZ,
 * HPTXFSIZ, DIEPTXF[15]) keep their contents and the FIFO data window
 * is untouched.
 *
 * The named irq output "irq" (level) is driven from
 * GINTSTS & GINTMSK gated by GAHBCFG.GINT; because no event source is
 * modelled the status register can never collect a set bit and the line
 * stays low.
 *
 * TYPE_STM32N6_USBPHYC: USB_HS PHY controller, USB_PHY_GlobalTypeDef in
 * the CMSIS header:
 *   USBPHYC_CR      0x000  PHY control             (plain RW)
 *   USBPHYC_TRIM1CR 0x004  PHY trimming 1          (plain RW)
 *   USBPHYC_TRIM2CR 0x008  PHY trimming 2          (plain RW)
 * The CMSIS bit definitions for these registers (USB_USBPHYC_CR_*) are
 * control bits only: the IP declares no PLL-lock / ready status bit to
 * force, so every bit simply reads back what was written, which is what
 * the BSP sequence (set FSEL, CMN, OTGDISABLE, enable) expects.
 */

#ifndef HW_MISC_STM32N6_USB_H
#define HW_MISC_STM32N6_USB_H

#include "hw/core/sysbus.h"

#define TYPE_STM32N6_USB "stm32n6-usb"
#define TYPE_STM32N6_USBPHYC "stm32n6-usb-phyc"

OBJECT_DECLARE_SIMPLE_TYPE(Stm32n6UsbState, STM32N6_USB)
OBJECT_DECLARE_SIMPLE_TYPE(Stm32n6UsbPhycState, STM32N6_USBPHYC)

/* Named level IRQ output of the DWC2 core shell. */
#define STM32N6_USB_IRQ_NAME "irq"

#define STM32N6_USB_MMIO_SIZE 0x10000
#define STM32N6_USBPHYC_MMIO_SIZE 0x100

/* Default FIFO depth in 32-bit words (N6 OTG_HS: 1024). */
#define STM32N6_USB_FIFO_DEPTH_DEFAULT 1024
/* The FIFO window ends at the MMIO size: depth <= (0x10000 - 0x1000) / 4 */
#define STM32N6_USB_FIFO_DEPTH_MAX \
    ((STM32N6_USB_MMIO_SIZE - 0x1000) / 4)

/* Register storage: the whole 0x000..0xFFF window below the FIFO area. */
#define STM32N6_USB_REG_WORDS (0x1000 / 4)

/* Global registers */
#define STM32N6_USB_GOTGCTL       0x000
#define STM32N6_USB_GOTGINT       0x004
#define STM32N6_USB_GAHBCFG       0x008
#define STM32N6_USB_GUSBCFG       0x00C
#define STM32N6_USB_GRSTCTL       0x010
#define STM32N6_USB_GINTSTS       0x014
#define STM32N6_USB_GINTMSK       0x018
#define STM32N6_USB_GRXSTSR       0x01C
#define STM32N6_USB_GRXSTSP       0x020
#define STM32N6_USB_GRXFSIZ       0x024
#define STM32N6_USB_GNPTXFSIZ     0x028
#define STM32N6_USB_HNPTXSTS      0x02C
#define STM32N6_USB_GCCFG         0x038
#define STM32N6_USB_GUID          0x03C
#define STM32N6_USB_GSNPSID       0x040
#define STM32N6_USB_GHWCFG1       0x044
#define STM32N6_USB_GHWCFG2       0x048
#define STM32N6_USB_GHWCFG3       0x04C
#define STM32N6_USB_GHWCFG4       0x050
#define STM32N6_USB_GDFIFOCFG     0x05C
#define STM32N6_USB_HPTXFSIZ      0x100
#define STM32N6_USB_DIEPTXF       0x104
#define STM32N6_USB_DIEPTXF_LAST  0x13C

/* Device registers */
#define STM32N6_USB_DCFG          0x800
#define STM32N6_USB_DCTL          0x804
#define STM32N6_USB_DSTS          0x808
#define STM32N6_USB_DAINT         0x818

/* Endpoint register blocks, per-endpoint offsets within the stride */
#define STM32N6_USB_EPIN_BASE     0x900
#define STM32N6_USB_EPOUT_BASE    0xB00
#define STM32N6_USB_EP_STRIDE     0x20
#define STM32N6_USB_EP_COUNT      16
#define STM32N6_USB_DIEPCTL       0x00
#define STM32N6_USB_DIEPINT       0x08
#define STM32N6_USB_DIEPTSIZ      0x10
#define STM32N6_USB_DTXFSTS       0x18
#define STM32N6_USB_DOEPCTL       0x00
#define STM32N6_USB_DOEPINT       0x08

/* Clock gating */
#define STM32N6_USB_PCGCTL        0xE00

/* FIFO window */
#define STM32N6_USB_FIFO_BASE     0x1000

struct Stm32n6UsbState {
    SysBusDevice parent_obj;

    MemoryRegion mmio;

    uint32_t fifo_depth;
    uint32_t regs[STM32N6_USB_REG_WORDS];
    uint32_t *fifo;

    qemu_irq irq;
};

typedef struct Stm32n6UsbPhycState {
    SysBusDevice parent_obj;

    MemoryRegion mmio;

    uint32_t cr;
    uint32_t trim1cr;
    uint32_t trim2cr;
} Stm32n6UsbPhycState;

#endif
