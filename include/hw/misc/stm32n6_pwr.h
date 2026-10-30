/*
 * STM32N6 power controller (PWR)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 * See the COPYING file in the top-level directory.
 */

#ifndef HW_MISC_STM32N6_PWR_H
#define HW_MISC_STM32N6_PWR_H

#include "hw/core/sysbus.h"

#define TYPE_STM32N6_PWR "stm32n6-pwr"
OBJECT_DECLARE_SIMPLE_TYPE(Stm32n6PwrState, STM32N6_PWR)

/* Named output GPIO array: "irq[0]" (level, never asserted). */
#define STM32N6_PWR_IRQ_NAME "irq"

/* MMIO window: the CMSIS PWR_TypeDef ends at 0x074. */
#define STM32N6_PWR_MMIO_SIZE 0x800

struct Stm32n6PwrState {
    /*< private >*/
    SysBusDevice parent_obj;

    /*< public >*/
    MemoryRegion mmio;
    uint32_t regs[STM32N6_PWR_MMIO_SIZE / 4];
    qemu_irq irq;
};

#endif /* HW_MISC_STM32N6_PWR_H */
