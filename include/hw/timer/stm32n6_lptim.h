/*
 * STM32N6 LPTIM (low-power timer)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * The register layout follows LPTIM_TypeDef in the ST CMSIS device header
 * (stm32n657xx.h):
 *
 *   ISR    0x00  interrupt/status (read-only; cleared via ICR)
 *   ICR    0x04  interrupt flag clear (write-1-to-clear; reads 0)
 *   DIER   0x08  interrupt/DMA enable (RW)
 *   CFGR   0x0C  configuration (RW; PRESC honoured, see limitations)
 *   CR     0x10  control (ENABLE RW; SNGSTRT/CNTSTRT/COUNTRST/RSTARE
 *                      self-clearing)
 *   CCR1   0x14  compare 1 (16-bit RW)
 *   ARR    0x18  autoreload (16-bit RW)
 *   CNT    0x1C  counter (lazy 16-bit up-counter; writes accepted only
 *                      while counting is not active, i.e. before
 *                      SNGSTRT/CNTSTRT or after a single mode completed)
 *   0x20         reserved (guest-error log, reads 0)
 *   CFGR2  0x24  configuration 2 (RW, store-only)
 *   RCR    0x28  repetition (RW, store-only; REPOK set on write)
 *   CCMR1  0x2C  capture/compare mode (RW, store-only)
 *   0x30         reserved (guest-error log, reads 0)
 *   CCR2   0x34  compare 2 (RW, store-only)
 *
 * Limitations (documented behaviour of this model):
 *   - Up-counting only; WAVE / WAVPOL produce no output pin (the LPTIM
 *     output compare pin is NOT modelled: this device drives only its
 *     interrupt line) and are logged once as unimplemented while the
 *     counter keeps running from "clk-hz".
 *   - CKSEL (external clock select), COUNTMODE (external counter clock),
 *     ENC (encoder mode) and TRIGSEL/TRIGEN (trigger start) are not
 *     modelled: logged once, counter still runs from "clk-hz".
 *   - Compare: while CC1IE is set and CC1IF is clear the compare event
 *     re-asserts every cycle (period-wide event grid); the hardware
 *     quirk "no CC1 event in the tick that matches ARR" is modelled.
 *   - The repetition counter (RCR) does not gate ARRM/CC1 events; REPOK
 *     is set immediately on an RCR write and the gap is logged once.
 *   - CC2, CC1OF/CC2OF and the DMA request enables (CC1DE/UEDE/CC2DE)
 *     are store-only.
 *
 * QOM interface for machine integrators:
 *   TYPE_STM32N6_LPTIM ("stm32n6-lptim"), sysbus device.
 *   Properties:
 *     "clk-hz" (uint32, default 32768): the selected kernel clock
 *       CK_LPTIM in Hz; the CFGR.PRESC divider (/1../128) is applied on
 *       top of it.
 *   GPIO outputs:
 *     "irq" (named output, single line, level): asserted while
 *       (ISR & DIER & IRQ_MASK) != 0 where IRQ_MASK covers the interrupt
 *       enables (CC1..CC2, CC1O/CC2O, CMP2OK, DIEROK), excluding the DMA
 *       request enable bits. Created with
 *       qdev_init_gpio_out_named(dev, &s->irq, "irq", 1); connect with
 *       qdev_connect_gpio_out_named(dev, "irq", 0, nvic_in). No channel
 *       / output-compare pads are driven by this model.
 */

#ifndef HW_TIMER_STM32N6_LPTIM_H
#define HW_TIMER_STM32N6_LPTIM_H

#include "hw/core/sysbus.h"
#include "qemu/timer.h"

#define TYPE_STM32N6_LPTIM "stm32n6-lptim"
typedef struct Stm32n6LptimState Stm32n6LptimState;
DECLARE_INSTANCE_CHECKER(Stm32n6LptimState, STM32N6_LPTIM,
                         TYPE_STM32N6_LPTIM)

/* Named output GPIO line: "irq" (single level-sensitive line). */
#define STM32N6_LPTIM_IRQ_NAME "irq"

#define STM32N6_LPTIM_MMIO_SIZE 0x400

/* Registers, offsets from LPTIM_TypeDef in stm32n657xx.h */
#define STM32N6_LPTIM_ISR    0x00
#define STM32N6_LPTIM_ICR    0x04
#define STM32N6_LPTIM_DIER   0x08
#define STM32N6_LPTIM_CFGR   0x0C
#define STM32N6_LPTIM_CR     0x10
#define STM32N6_LPTIM_CCR1   0x14
#define STM32N6_LPTIM_ARR    0x18
#define STM32N6_LPTIM_CNT    0x1C
/* 0x20 reserved */
#define STM32N6_LPTIM_CFGR2  0x24
#define STM32N6_LPTIM_RCR    0x28
#define STM32N6_LPTIM_CCMR1  0x2C
/* 0x30 reserved */
#define STM32N6_LPTIM_CCR2   0x34

struct Stm32n6LptimState {
    SysBusDevice parent_obj;

    MemoryRegion mmio;
    QEMUTimer *timer;
    qemu_irq irq;

    uint32_t clk_hz;

    uint32_t isr;
    uint32_t dier;
    uint32_t cfgr;
    uint32_t cr;
    uint32_t ccr1;
    uint32_t arr;
    uint32_t cfgr2;
    uint32_t rcr;
    uint32_t ccmr1;
    uint32_t ccr2;

    /*
     * Lazy counter state: cnt = frozen_cnt while not running, else
     * (base_cnt + elapsed_ticks(clk_hz / presc)) modulo (arr + 1).
     */
    int64_t base_ns;
    uint32_t base_cnt;
    uint32_t frozen_cnt;
    bool counting;      /* SNGSTRT/CNTSTRT armed and not yet stopped */
    bool continuous;    /* CNTSTRT: wrap at ARR; else stop at ARRM */
    /*
     * Event deadlines in A-frame ticks (counter-coordinate since
     * base_ns, see stm32n6_lptim.c): ARR matches land on A % period
     * == ARR, compare events on A % period == CCR1. The rebase on a
     * fired event shifts the frame by a multiple of period, so the
     * pending deadlines stay valid across snapshots modulo that
     * phase-preserving shift.
     */
    uint64_t arrm_deadline;
    uint64_t cc1_deadline;
    bool cc1_armed;    /* cc1_deadline refers to a live CC1 wake-up */
    bool cc1_pending;  /* CC1 tick deferred behind a same-wake ARRM */

    /* one-shot LOG_UNIMP latches for the not-modelled configurations */
    bool unimp_wave_logged;
    bool unimp_clk_logged;
    bool unimp_trig_logged;
    bool unimp_rep_logged;
};

#endif /* HW_TIMER_STM32N6_LPTIM_H */
