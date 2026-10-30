/*
 * STM32N6 GPIO (General Purpose Input/Output)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 * See the COPYING file in the top-level directory.
 */

/*
 * The register layout is taken from the STMicroelectronics CMSIS device
 * header Include/stm32n657xx.h (GPIO_TypeDef), which is the ground truth
 * for this machine model.
 */

#ifndef HW_GPIO_STM32N6_GPIO_H
#define HW_GPIO_STM32N6_GPIO_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_STM32N6_GPIO "stm32n6-gpio"
OBJECT_DECLARE_SIMPLE_TYPE(Stm32n6GpioState, STM32N6_GPIO)

#define STM32N6_GPIO_NUM_PINS 16

struct Stm32n6GpioState {
    SysBusDevice parent_obj;

    MemoryRegion mmio;

    /* GPIO registers */
    uint32_t moder;
    uint32_t otyper;
    uint32_t ospeedr;
    uint32_t pupdr;
    uint32_t idr;
    uint32_t odr;
    /* last value written to BSRR (the register itself is write-through) */
    uint32_t bsrr;
    uint32_t lckr;
    uint32_t afrl;
    uint32_t afrh;
    uint32_t brr;
    uint32_t seccfgr;
    uint32_t privcfgr;
    uint32_t rcfglockr;
    uint32_t delayrl;
    uint32_t delayrh;
    uint32_t advcfgl;
    uint32_t advcfgr;

    /* GPIO registers reset values */
    uint32_t moder_reset;
    uint32_t ospeedr_reset;
    uint32_t pupdr_reset;

    /*
     * Level of the pins driven externally through the device anonymous
     * input GPIO lines, one bit per pin. Only the bits of the pins
     * configured in input mode (MODER = 0b00) reach IDR.
     */
    uint32_t input_level;

    /*
     * Optional clock input: accepted and migrated for board wiring
     * compatibility, the model is not timing sensitive.
     */
    Clock *clk;

    qemu_irq output[STM32N6_GPIO_NUM_PINS];
};

#endif
