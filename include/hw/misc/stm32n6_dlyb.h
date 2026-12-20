/*
 * STM32N6 DLYB (variable delay block for the SDMMC receive path)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * One reusable instance models DLYBSD1 (paired with SDMMC1) or DLYBSD2
 * (paired with SDMMC2) per RM0486 chapter 31, table 234. The register layout
 * follows DLYB_TypeDef in the ST CMSIS device header (stm32n657xx.h) inside a
 * 0x400 MMIO window:
 *
 *   0x000 CFG      reset 0x00400000  DLL_ANTIGLITCH_EN, DLL_BYP_CMD[4:0],
 *                                    DLL_BYP_EN, RX_TAP_SEL[5:0], DLL_EN
 *   0x004 STATUS   reset 0x00000002  RX_TAP_SEL_ACK, DLL_LOCK (read-only)
 *
 * 0x400 is the smallest neighbour distance on AHB5 (DLYBSD2 at +0x6C00 is
 * followed by SDMMC1 at +0x7000, DLYBSD1 at +0x8000 by DCMI at +0x8400).
 *
 * Model scope (see hw/misc/stm32n6_dlyb.c): the CFG shell is plain R/W over
 * its writable fields, the RM's reserved fields keep their reset value, and
 * STATUS is composed from the enable bits. Ready semantics never spin:
 *   - DLL_LOCK: indicates the DLL is locked to the input frequency. In lock
 *     mode (DLL_BYP_EN = 0) it is asserted once DLL_EN = 1 (the model reports
 *     the lock as ready without simulating the lock delay); in bypass /
 *     pure-delay mode (DLL_BYP_EN = 1) the hardware runs no lock sequence, so
 *     DLL_LOCK stays 0. A reserved DLL_BYP_CMD = 0 in bypass mode also leaves
 *     DLL_LOCK = 0.
 *   - RX_TAP_SEL_ACK: always asserted. A tap selection takes effect
 *     immediately (the delay line is not simulated), matching the reset value.
 * Units: RX_TAP_SEL is a tap count, 1/32 of the dll_clk period in lock mode
 * (0..31 taps, bit 5 of the field selecting 32 taps per RM table 235); in
 * bypass mode the delay per tap is set by DLL_BYP_CMD (1..23 pass gates,
 * 24 delay cells each) and is not a fraction of the clock period.
 *
 * No GPIOs: the DLYB has no interrupt (RM ch. 31 defines none). The RM names
 * RCC_MISCRSTR.SDMMCxDLLRST as the reset source, but the machine's RCC model
 * only stores those reset bits and does not wire them to the DLYB device, so
 * the device reset (CFG -> 0x00400000) is the reset this model applies. The
 * TX delay line is not connected to anything on this part
 * ("tx_ip_clk / tx_op_clk: not used", RM table 235) and is not modelled; the
 * dll_clk / rx_ip_clk input clocks and the delayed rx_op_clk (FB_CLK into the
 * SDMMC) are clock signals, not pads: CLKCR.SELCLKRX = 10 in TYPE_STM32N6_SDMMC
 * selects the tuned feedback clock path in the guest's view.
 *
 * Qdev properties for machine integrators:
 *   "instance"  uint8, default 1  - 1 = DLYBSD1 (SDMMC1), 2 = DLYBSD2 (SDMMC2)
 */

#ifndef HW_MISC_STM32N6_DLYB_H
#define HW_MISC_STM32N6_DLYB_H

#include "hw/core/sysbus.h"

#define TYPE_STM32N6_DLYB "stm32n6-dlyb"
OBJECT_DECLARE_SIMPLE_TYPE(Stm32n6DlybState, STM32N6_DLYB)

#define STM32N6_DLYB_MMIO_SIZE  0x400

/* Register offsets and reset values from DLYB_TypeDef / RM table 237. */
#define STM32N6_DLYB_CFG        0x00
#define STM32N6_DLYB_STATUS     0x04
#define STM32N6_DLYB_CFG_RESET     0x00400000
#define STM32N6_DLYB_STATUS_RESET  0x00000002

struct Stm32n6DlybState {
    SysBusDevice parent_obj;

    MemoryRegion mmio;

    /* CFG register; bits 31:23 and 15:7 are reserved, reset value preserved */
    uint32_t cfg;

    /* 1 = DLYBSD1, 2 = DLYBSD2 (see the "instance" property) */
    uint8_t instance;
};

#endif /* HW_MISC_STM32N6_DLYB_H */
