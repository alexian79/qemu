/*
 * STM32N6 general-purpose / advanced-control timer (TIMx)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * The register layout follows TIM_TypeDef in the ST CMSIS device header
 * (stm32n657xx.h): the classic TIMx register block at 0x00..0x44, the N6
 * extensions CCR5/CCR6/CCMR3/DTR2/ECR/TISEL/AF1/AF2 at 0x48..0x64, and
 * DCR/DMAR at 0x3DC/0x3E0 inside a 0x1000 MMIO region.
 *
 * Model scope (see hw/timer/stm32n6_tim.c for the behavioural contract):
 *   - prescaler + up/down counter with lazy virtual-time evaluation,
 *   - update events (UIF/UIE, UDIS/URS/OPM/ARPE, EGR.UG),
 *   - capture/compare channels: OC modes 0/1/2/6/7 with CCER polarity,
 *     CCxIF/CCxIE interrupts and per-channel output level GPIOs,
 *   - CR2/SMCR/BDTR/RCR and the N6 extension registers are plain R/W.
 *
 * GPIO outputs (all named, connect with qdev_connect_gpio_out_named):
 *   "irq"  4 interrupt lines.
 *          advanced ("advanced"=on): 0=BRK (never auto-raised: no break
 *          input is modelled), 1=UP (update), 2=TRG_COM (unused, never
 *          raised), 3=CC (capture/compare flags).
 *          non-advanced: only line 0 is used functionally; every interrupt
 *          source (update and CC) raises line 0, lines 1..3 stay low.
 *          Level semantics: asserted while (SR & DIER-masked active
 *          sources) != 0.
 *   "ch"   4 channel output-compare level lines, CH1..CH4 (index 0..3).
 *          Unused channels (beyond "channels") and disabled outputs stay
 *          low. Level is a pure function of (CNT, CCRx, OC mode, CCER
 *          polarity/enable, BDTR.MOE for advanced timers), recomputed at
 *          every event evaluation (counter events and register writes).
 *
 * Qdev properties for machine integrators:
 *   "channels"  uint8,  default 4   - C/C channels used, 0..4
 *   "wide32"    bool,   default false - true: 32-bit CNT/ARR (TIM2/TIM5)
 *   "advanced"  bool,   default false - true: advanced-control (TIM1/TIM8)
 *   "clk-hz"    uint32, default 24000000 - timer kernel clock in Hz
 */

#ifndef HW_TIMER_STM32N6_TIM_H
#define HW_TIMER_STM32N6_TIM_H

#include "hw/core/sysbus.h"

#define TYPE_STM32N6_TIM "stm32n6-tim"
OBJECT_DECLARE_SIMPLE_TYPE(Stm32n6TimState, STM32N6_TIM)

/* Named output GPIO arrays. */
#define STM32N6_TIM_IRQ_NAME "irq"
#define STM32N6_TIM_CH_NAME  "ch"

/* "irq" line indices (advanced-control routing). */
#define STM32N6_TIM_IRQ_BRK      0
#define STM32N6_TIM_IRQ_UP       1
#define STM32N6_TIM_IRQ_TRG_COM  2
#define STM32N6_TIM_IRQ_CC       3

#define STM32N6_TIM_IRQ_COUNT  4
#define STM32N6_TIM_CH_COUNT   4

/*
 * Must be <= 0x400: on STM32N6 several timers sit at 0x400 stride
 * (e.g. TIM3/TIM4), a larger region would shadow neighbours.
 */
#define STM32N6_TIM_MMIO_SIZE  0x400

/* Registers, offsets from TIM_TypeDef in stm32n657xx.h */
#define STM32N6_TIM_CR1    0x00
#define STM32N6_TIM_CR2    0x04
#define STM32N6_TIM_SMCR   0x08
#define STM32N6_TIM_DIER   0x0C
#define STM32N6_TIM_SR     0x10
#define STM32N6_TIM_EGR    0x14
#define STM32N6_TIM_CCMR1  0x18
#define STM32N6_TIM_CCMR2  0x1C
#define STM32N6_TIM_CCER   0x20
#define STM32N6_TIM_CNT    0x24
#define STM32N6_TIM_PSC    0x28
#define STM32N6_TIM_ARR    0x2C
#define STM32N6_TIM_RCR    0x30
#define STM32N6_TIM_CCR1   0x34
#define STM32N6_TIM_CCR4   0x40
#define STM32N6_TIM_BDTR   0x44
/* N6 extensions (TIM_TypeDef continues past BDTR) */
#define STM32N6_TIM_CCR5   0x48
#define STM32N6_TIM_CCR6   0x4C
#define STM32N6_TIM_CCMR3  0x50
#define STM32N6_TIM_DTR2   0x54
#define STM32N6_TIM_ECR    0x58
#define STM32N6_TIM_TISEL  0x5C
#define STM32N6_TIM_AF1    0x60
#define STM32N6_TIM_AF2    0x64
/* Burst DMA, top of the region */
#define STM32N6_TIM_DCR    0x3DC
#define STM32N6_TIM_DMAR   0x3E0

struct Stm32n6TimState {
    SysBusDevice parent_obj;

    MemoryRegion mmio;
    QEMUTimer *timer;

    /* qdev properties */
    uint32_t clk_hz;
    uint8_t channels;
    bool wide32;
    bool advanced;

    /*
     * bitmap of channels whose "ch" line is wired to an edge consumer
     * (motor plant, pad route): the timer then arms for OC edge ticks
     * even with CCxIE clear
     */
    uint32_t live_outputs;

    /* register file (CNT reads compute, EGR reads 0; not stored) */
    uint32_t cr1, cr2, smcr, dier;
    uint32_t sr;
    uint32_t ccmr[3];           /* CCMR1 0x18, CCMR2 0x1C, CCMR3 0x50 */
    uint32_t ccer;
    uint32_t psc, arr, rcr;
    uint32_t ccr[6];            /* CCR1..CCR4, CCR5, CCR6 */
    uint32_t bdtr, dtr2, ecr, tisel, af1, af2;
    uint32_t dcr, dmar;

    /*
     * shadow (ARPE) copies actually driving the counter; PSC holds the
     * register value, the divider is psc_active + 1
     */
    uint32_t arr_active, psc_active;

    /*
     * Lazy counter state: at virtual time base_ns the counter read
     * base_cnt and the prescaler had consumed base_rem input ticks
     * towards the next counter step (0 <= base_rem <= psc_active).
     * CNT reads use exact floor division from these. last_eval_cnt is
     * the counter value at the previous event evaluation (compare-match
     * crossing detection).
     */
    int64_t base_ns;
    uint32_t base_cnt;
    uint32_t base_rem;
    uint32_t last_eval_cnt;

    /*
     * URS bookkeeping: a software-sourced update (EGR.UG) with URS set
     * sets UIF but never raises the update interrupt until UIF is
     * cleared by the guest
     */
    bool ui_suppress;

    /*
     * deliver a compare match equal to last_eval_cnt: set after the
     * counter is repositioned (CNT write / EGR.UG / CEN start), cleared
     * by every evaluation
     */
    bool eval_inclusive;

    /*
     * first unimplemented/reserved offset seen, for the one-shot
     * LOG_GUEST_ERROR report
     */
    hwaddr logged_offset;

    /* last emitted level of each "ch" line */
    bool out_level[STM32N6_TIM_CH_COUNT];

    /* last level seen on each external "ti" capture input */
    bool ti_level[STM32N6_TIM_CH_COUNT];

    qemu_irq irq[STM32N6_TIM_IRQ_COUNT];
    qemu_irq ch[STM32N6_TIM_CH_COUNT];
};

#endif
