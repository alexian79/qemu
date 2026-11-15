/*
 * STM32N6 voltage reference buffer (VREFBUF)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 * See the COPYING file in the top-level directory.
 *
 * The register layout follows VREFBUF_TypeDef in the ST CMSIS device
 * header (stm32n657xx.h) and RM0486 chapter 34.
 *
 *   CSR  0x00  control and status   reset 0x00000002 (HIZ set: external
 *                voltage reference mode is the hardware default)
 *                bit 0    ENVR  buffer enable
 *                bit 1    HIZ   VREF+ high impedance
 *                bit 3    VRR   buffer ready
 *                bits 6:4 VRS   scale select (000 = 1.21 V, 001 = 1.5 V)
 *   CCR  0x04  calibration control  reset 0x00000000
 *                bits 5:0 TRIM   trimming code
 *
 * Modelled ready behaviour (so HAL's "wait for VRR" poll loop always
 * terminates): a CSR write with ENVR = 1 and HIZ = 0 (internal voltage
 * reference mode) sets VRR immediately and it stays set until reset.
 * Buffer-off (ENVR = 0) and hold mode (ENVR = 1, HIZ = 1, where the RM
 * disables VRR detection and keeps the last state) never change VRR.
 *
 * Scope: purely a register shell. No analog behaviour: the TRIM reload
 * from OTP on reset or VRS change is not modelled (TRIM is plain RW,
 * reset 0), and no voltage is propagated to consumers. No interrupts.
 */

#ifndef HW_MISC_STM32N6_VREFBUF_H
#define HW_MISC_STM32N6_VREFBUF_H

#include "hw/core/sysbus.h"

#define TYPE_STM32N6_VREFBUF "stm32n6-vrefbuf"
OBJECT_DECLARE_SIMPLE_TYPE(Stm32n6VrefbufState, STM32N6_VREFBUF)

/* MMIO window: the CMSIS VREFBUF_TypeDef ends at 0x008. */
#define STM32N6_VREFBUF_MMIO_SIZE 0x100

#define STM32N6_VREFBUF_CSR 0x00
#define STM32N6_VREFBUF_CCR 0x04

#define STM32N6_VREFBUF_CSR_ENVR (1U << 0)
#define STM32N6_VREFBUF_CSR_HIZ  (1U << 1)
#define STM32N6_VREFBUF_CSR_VRR  (1U << 3)
#define STM32N6_VREFBUF_CSR_VRS  (7U << 4)

#define STM32N6_VREFBUF_CCR_TRIM 0x3FU

#define STM32N6_VREFBUF_CSR_RESET STM32N6_VREFBUF_CSR_HIZ

struct Stm32n6VrefbufState {
    /*< private >*/
    SysBusDevice parent_obj;

    /*< public >*/
    MemoryRegion mmio;

    uint32_t csr;
    uint32_t ccr;
};

#endif /* HW_MISC_STM32N6_VREFBUF_H */
