/*
 * STM32N6 extended interrupts and event controller (EXTI)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 * See the COPYING file in the top-level directory.
 */

/*
 * The register layout is taken from the STMicroelectronics CMSIS device
 * header Include/stm32n657xx.h (EXTI_TypeDef), which is the ground truth
 * for this machine model: three 32-bit banks at 0x00/0x20/0x40
 * (RTSR/FTSR/SWIER/RPR/FPR/SECCFGR/PRIVCFGR per bank), EXTICR1..4 at
 * 0x60..0x6C, LOCKR at 0x70 and IMR/EMR bank pairs at
 * 0x80/0x90/0xA0.
 */

#ifndef HW_MISC_STM32N6_EXTI_H
#define HW_MISC_STM32N6_EXTI_H

#include "hw/core/sysbus.h"

#define TYPE_STM32N6_EXTI "stm32n6-exti"
OBJECT_DECLARE_SIMPLE_TYPE(Stm32n6ExtiState, STM32N6_EXTI)

/*
 * MMIO window. RM0486 maps EXTI at 0x46025000..0x460253FF (a 0x400 slot);
 * the CMSIS EXTI_TypeDef ends at 0x0A4 (EMR3). The model covers that 0x400
 * slot; accesses to the former 0x400..0xFFF reserved tail are rejected
 * rather than backed by storage.
 */
#define STM32N6_EXTI_MMIO_SIZE 0x400

/*
 * Event inputs. RM0486 table 138 defines 73 usable event lines whose
 * EXTI index is spread over 0..77 (indexes 16, 59, 67, 75, 76 and 78..95
 * are reserved). The device exposes one input line per register bit -
 * line index == EXTI event index == bit position in RTSRx/FTSRx/IMRx -
 * so a machine integrator wires a producer to the EXTI index named in
 * the reference manual without any remapping table. Inputs whose index
 * is reserved, and inputs of direct events (which have no EXTI pending
 * flag by construction), never set a flag.
 */
#define STM32N6_EXTI_NUM_INPUTS 96
#define STM32N6_EXTI_IN_NAME "in"

/*
 * EXTI_EXTICRx (GPIO port selection for lines 0..15) is stored as four
 * 8-bit port-code fields per register (bits 7:0, 15:8, 23:16, 31:24) so
 * configuration reads back, but it never steers an input: line "in" n is
 * the already-muxed event for EXTI index n, so port selection stays the
 * machine's job.
 */

/*
 * Interrupt outputs: one line per configurable event that has its own
 * NVIC interrupt, matching CMSIS EXTI0_IRQn..EXTI15_IRQn (20..35). Output
 * line n (n = 0..15) is level-sensitive and asserted while a pending flag
 * for event n is unmasked: ((EXTI_RPR1 | EXTI_FPR1) >> n) & (EXTI_IMR1 >>
 * n) & 1. Event indexes 16..95 are direct events (or reserved) and drive
 * no output here - their interrupt stays in the producing peripheral.
 */
#define STM32N6_EXTI_NUM_IRQS 16
#define STM32N6_EXTI_IRQ_NAME "irq"

struct Stm32n6ExtiState {
    /*< private >*/
    SysBusDevice parent_obj;

    /*< public >*/
    MemoryRegion mmio;
    qemu_irq irq[STM32N6_EXTI_NUM_IRQS];

    /* raw register storage indexed by (offset / 4) */
    uint32_t regs[STM32N6_EXTI_MMIO_SIZE / 4];

    /* last level seen on each event input, one bit per EXTI index */
    uint32_t in_level[STM32N6_EXTI_NUM_INPUTS / 32];
};

#endif /* HW_MISC_STM32N6_EXTI_H */
