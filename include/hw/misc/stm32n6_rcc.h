/*
 * STM32N6 reset and clock control (RCC)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 * See the COPYING file in the top-level directory.
 *
 * The register layout follows RCC_TypeDef in the ST CMSIS device header
 * (stm32n657xx.h), spanning offsets 0x0000 .. 0x17D0.
 *
 * The model is a register shell whose only job is that real STM32Cube
 * HAL/LL and tinyusb init code completes instead of spinning on clock
 * status:
 *
 *  - every register of the RCC_TypeDef span is a plain RW word; a write
 *    to any offset of the window is accepted;
 *  - the clock-ready flags read as 1 no matter what was written, so any
 *    HAL/LL "wait until ready" loop terminates on its first read. The
 *    flags are the RCC_SR_*RDY bits (SR, 0x0004) and the ready interrupt
 *    flags RCC_CIFR_*RDYF (CIFR, 0x0128), both OR'ed in at read time;
 *  - the set / clear alias banks behave like the hardware: CSR (0x0800)
 *    sets and CCR (0x1000) clears the CR (0x0000) enable bits, STOPCCR
 *    (0x1008) clears STOPCR (0x0008), and every *SR status bank (0x0A08
 *    ..) ORs into its *R control bank (0x0208 ..) while every *CR clear
 *    bank (0x1208 ..) clears it; the alias registers themselves read 0;
 *  - no busy bit exists in the CMSIS RCC bit definitions, so nothing
 *    polls for a transition to 0;
 *  - the QDIVR / SACLKDIVR / SPDIDIVR dividers are not modelled and the
 *    produced clock frequencies are undefined: nothing derived from the
 *    configuration is computed, only the termination of the polling
 *    loops matters.
 *
 * The "irq" output is wired but never asserted: the model generates no
 * clock-security or ready-transition events.
 */

#ifndef HW_MISC_STM32N6_RCC_H
#define HW_MISC_STM32N6_RCC_H

#include "hw/core/sysbus.h"

#define TYPE_STM32N6_RCC "stm32n6-rcc"
OBJECT_DECLARE_SIMPLE_TYPE(Stm32n6RccState, STM32N6_RCC)

/* Named output GPIO array: "irq[0]" (level, never asserted). */
#define STM32N6_RCC_IRQ_NAME "irq"

/*
 * MMIO window: covers the last register of RCC_TypeDef (PUBCFGCR5 at
 * 0x17D0) with the remainder of a 4 KiB page rounded up generously.
 */
#define STM32N6_RCC_MMIO_SIZE 0x1800

struct Stm32n6RccState {
    /*< private >*/
    SysBusDevice parent_obj;

    /*< public >*/
    MemoryRegion mmio;
    uint32_t regs[STM32N6_RCC_MMIO_SIZE / 4];
    qemu_irq irq;
};

#endif /* HW_MISC_STM32N6_RCC_H */
