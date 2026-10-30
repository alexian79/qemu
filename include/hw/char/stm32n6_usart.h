/*
 * STM32N6 USART (Universal Synchronous Asynchronous Receiver Transmitter)
 *
 * Copyright (c) 2026 QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 * See the COPYING file in the top-level directory.
 *
 * Register map follows USART_TypeDef in the ST CMSIS header
 * stm32n657xx.h. The model is a functional subset, not bit-exact: see
 * hw/char/stm32n6_usart.c for the modeled semantics.
 */

#ifndef HW_STM32N6_USART_H
#define HW_STM32N6_USART_H

#include "hw/core/sysbus.h"
#include "chardev/char-fe.h"
#include "qom/object.h"

#define TYPE_STM32N6_USART "stm32n6-usart"
OBJECT_DECLARE_SIMPLE_TYPE(Stm32n6UsartState, STM32N6_USART)

struct Stm32n6UsartState {
    SysBusDevice parent_obj;

    MemoryRegion mmio;

    /* Register storage, one field per USART_TypeDef member (stm32n657xx.h) */
    uint32_t cr1;    /* USART_CR1:   0x00 per stm32n657xx.h */
    uint32_t cr2;    /* USART_CR2:   0x04 per stm32n657xx.h */
    uint32_t cr3;    /* USART_CR3:   0x08 per stm32n657xx.h */
    uint32_t brr;    /* USART_BRR:   0x0C per stm32n657xx.h */
    uint32_t gtpr;   /* USART_GTPR:  0x10 per stm32n657xx.h */
    uint32_t rtor;   /* USART_RTOR:  0x14 per stm32n657xx.h */
    uint32_t rqr;    /* USART_RQR:   0x18 per stm32n657xx.h */
    uint32_t isr;    /* USART_ISR:   0x1C per stm32n657xx.h */
    uint32_t icr;    /* USART_ICR:   0x20 per stm32n657xx.h */
    uint32_t rdr;    /* USART_RDR:   0x24 per stm32n657xx.h */
    uint32_t tdr;    /* USART_TDR:   0x28 per stm32n657xx.h */
    uint32_t presc;  /* USART_PRESC: 0x2C per stm32n657xx.h */

    CharFrontend chr;
    qemu_irq irq;
};

#endif /* HW_STM32N6_USART_H */
