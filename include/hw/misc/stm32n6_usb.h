/*
 * STM32N6 USB HS PHY controller
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 * See the COPYING file in the top-level directory.
 *
 * The DWC2 OTG cores live in hw/usb/stm32n6_udc.c (device side) and
 * hw/usb/hcd-dwc2.c (host side); this header only covers the PHY block.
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

#define TYPE_STM32N6_USBPHYC "stm32n6-usb-phyc"

OBJECT_DECLARE_SIMPLE_TYPE(Stm32n6UsbPhycState, STM32N6_USBPHYC)

#define STM32N6_USBPHYC_MMIO_SIZE 0x100

typedef struct Stm32n6UsbPhycState {
    SysBusDevice parent_obj;

    MemoryRegion mmio;

    uint32_t cr;
    uint32_t trim1cr;
    uint32_t trim2cr;
} Stm32n6UsbPhycState;

#endif /* HW_MISC_STM32N6_USB_H */
