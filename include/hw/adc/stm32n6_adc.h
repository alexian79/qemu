/*
 * STM32N6 analog-to-digital converter (ADC1/ADC2, H7/G0-generation IP)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * The register layout follows ADC_TypeDef in the ST CMSIS device header
 * (stm32n657xx.h) and the SVD: the per-ADC block at 0x00..0xD4 plus the
 * common block (CSR/CCR/CDR/CDR2) at 0x300..0x314, which physically
 * lives in the ADC1 window only; ADC2's copy of that window reads 0.
 *
 * Model scope (see hw/adc/stm32n6_adc.c for the behavioural contract):
 *   - enable handshake (ADEN/ADRDY, ADDIS) and held calibration
 *     mode (RM0486 32.4.8: ADCAL set with ADEN=1 and held; CALFACT
 *     writable only inside it; calibration conversions report a
 *     zero-offset code plus the CALADDOS offset so the procedure
 *     converges),
 *   - sequencer of up to 16 channels with virtual-time conversion
 *     timing (sampling + SAR phases in half-ADC-cycles of clk-hz),
 *   - immediate (EXTEN=00) and GPIO hardware-triggered starts
 *     (single "exttrg" line; EXTEN 01/10/11 = rising/falling/both;
 *     ADSTART stays armed across EOS in single hardware-trigger mode;
 *     SWTRIG never triggers, SMPTRIG mode is not modelled),
 *   - regular-group oversampling (ROVSE with OVSR ratio, OVSS right
 *     shift with nearest rounding, LSHIFT left shift; 22-bit sum;
 *     LSHIFT also applies to non-oversampled results),
 *   - regular data register FIFO (8 levels when OVRMOD=0; overwrite
 *     when OVRMOD=1),
 *   - minimal injected group: JADSTART converts JL+1 entries into
 *     JDR1..4 at once (instantaneous, SW-trigger-only, no queue;
 *     JADSTART self-clears for JEXTEN=00 and on JADSTP; reading a JDR
 *     clears JEOC),
 *   - internal channels VREFINT/VBAT/4/VDDCORE/VREF+ with fixed codes
 *     gated by CCR.VREFEN / CCR.VBATEN / OR.OP2,
 *   - level interrupt output "irq" = (ISR & IER) != 0.
 *
 * Not modelled (behaves disabled, logged once): DMA (DMNGT != 0), dual
 * mode (CCR.DUAL != 0), discontinuous modes, injected queue and its
 * external triggers (JEXTEN), injected oversampling, JAUTO, analog
 * watchdogs, differential mode (DIFSEL), TROVS/SMPTRIG/BULB, gain
 * compensation (GCOMP stored), offset correction application (OFCFGRy
 * POSOFF/USAT/SSAT/OFFSET_CH and OFRy OFFSET are stored).
 *
 * Qdev properties for machine integrators:
 *   "clk-hz"   uint32, default 24000000 - ADC kernel clock in Hz
 *   "instance" uint8,  default 1        - 1 = master ADC1 (owns the
 *              common block), 2 = slave ADC2
 * The machine pairs the two instances by assigning Stm32n6AdcState.peer
 * on both right after realize (CSR slave-flag image and the common CCR
 * internal-channel gates); leaving it NULL degrades to no peer mirror.
 *
 * GPIO inputs: 20 analog lines "ain0".."ain19" (one line each; a value
 * of n on line k presents n/65535 of full scale on external channel k)
 * plus one "exttrg" line standing in for the selected regular external
 * trigger (EXTSEL is not decoded).
 *
 * GPIO output "irq": regular/injected interrupt line, asserted while
 * (ISR & IER) != 0.
 */

#ifndef HW_ADC_STM32N6_ADC_H
#define HW_ADC_STM32N6_ADC_H

#include "hw/core/sysbus.h"

#define TYPE_STM32N6_ADC "stm32n6-adc"
OBJECT_DECLARE_SIMPLE_TYPE(Stm32n6AdcState, STM32N6_ADC)

#define STM32N6_ADC_MMIO_SIZE   0x400
#define STM32N6_ADC_AIN_COUNT   20
#define STM32N6_ADC_JDR_COUNT   4
#define STM32N6_ADC_DR_FIFO_DEPTH 8

/* Per-ADC registers, offsets from ADC_TypeDef in stm32n657xx.h */
#define STM32N6_ADC_ISR      0x000
#define STM32N6_ADC_IER      0x004
#define STM32N6_ADC_CR       0x008
#define STM32N6_ADC_CFGR1    0x00C
#define STM32N6_ADC_CFGR2    0x010
#define STM32N6_ADC_SMPR1    0x014
#define STM32N6_ADC_SMPR2    0x018
#define STM32N6_ADC_PCSEL    0x01C
#define STM32N6_ADC_SQR1     0x030
#define STM32N6_ADC_SQR2     0x034
#define STM32N6_ADC_SQR3     0x038
#define STM32N6_ADC_SQR4     0x03C
#define STM32N6_ADC_DR       0x040
#define STM32N6_ADC_JSQR     0x04C
#define STM32N6_ADC_OFCFGR1  0x050
#define STM32N6_ADC_OFCFGR4  0x05C
#define STM32N6_ADC_OFR1     0x060
#define STM32N6_ADC_OFR4     0x06C
#define STM32N6_ADC_GCOMP    0x070
#define STM32N6_ADC_JDR1     0x080
#define STM32N6_ADC_JDR4     0x08C
#define STM32N6_ADC_AWD2CR   0x0A0
#define STM32N6_ADC_AWD3CR   0x0A4
#define STM32N6_ADC_AWD1LTR  0x0A8
#define STM32N6_ADC_AWD1HTR  0x0AC
#define STM32N6_ADC_AWD2LTR  0x0B0
#define STM32N6_ADC_AWD2HTR  0x0B4
#define STM32N6_ADC_AWD3LTR  0x0B8
#define STM32N6_ADC_AWD3HTR  0x0BC
#define STM32N6_ADC_DIFSEL   0x0C0
#define STM32N6_ADC_CALFACT  0x0C4
#define STM32N6_ADC_OR       0x0D0
/* Common block: ADC1 window only */
#define STM32N6_ADC_CSR      0x300
#define STM32N6_ADC_CCR      0x308
#define STM32N6_ADC_CDR      0x30C
#define STM32N6_ADC_CDR2     0x310

/* Internal channel numbers (SQRx/JSQRx field values) */
#define STM32N6_ADC_CH_VBAT    16
#define STM32N6_ADC_CH_INTREF  17
#define STM32N6_ADC_CH_VREFP   19

typedef struct AdcAinLine {
    Stm32n6AdcState *s;
    uint8_t channel;
} AdcAinLine;

/**
 * struct Stm32n6AdcState - register and sequencer state of one ADC
 *
 * @mmio: MMIO region covering the per-ADC block and the common block
 * @irq: interrupt output, asserted while (isr & ier) != 0
 * @clk_hz: ADC kernel clock in Hz (conversion timing)
 * @instance: 1 = master (owns CSR/CCR/CDR), 2 = slave
 * @peer: the other ADC of the pair, or NULL; wired by the machine
 *     right after realize (plain pointer, not a qdev link: the CSR
 *     image is only read from MMIO, never during device setup)
 * @isr..@or_: the ADC registers (RVs per the model contract; CR resets
 *     with DEEPPWD set, CFGR1 resets 0x80000000 (JQDIS=1), GCOMP
 *     resets 0x1000, the watchdog high thresholds reset to full scale)
 * @ccr: common CCR, stored by the master instance only
 * @ain: last value presented on each analog line, 16-bit domain
 * @ain_lines: per-line opaque allocations, freed at instance finalize
 * @dr_fifo: regular DR FIFO storage (OVRMOD=0)
 * @dr_fifo_head: index of the oldest entry in dr_fifo
 * @dr_fifo_count: number of valid entries in dr_fifo
 * @enable_timer: one-shot ADRDY delay after ADEN
 * @conv_timer: regular sequencer phase timer (sampling then SAR)
 * @reg_active: a regular sequence is converting
 * @reg_armed: ADSTART is armed, waiting for an "exttrg" edge
 * @exttrg_level: last level seen on the "exttrg" input line
 * @reg_phase: 0 = sampling phase, 1 = SAR phase
 * @reg_idx: index of the entry now converting in the snapshot
 * @reg_len: number of entries in the running sequence snapshot
 * @reg_sq: channel number of each entry in the running snapshot
 * @ovs_acc: regular oversampling accumulator (sum of RES-width codes)
 * @ovs_left: oversampling conversions left to sum for this entry
 * @logged_unimp: features already reported through LOG_UNIMP
 *
 * Reset clears registers and sequencer state but deliberately keeps
 * the externally driven GPIO input state (ain and exttrg_level).
 */
struct Stm32n6AdcState {
    /* <private> */
    SysBusDevice parent_obj;

    /* <public> */
    MemoryRegion mmio;
    qemu_irq irq;

    uint32_t clk_hz;
    uint8_t instance;
    Stm32n6AdcState *peer;

    uint32_t isr;
    uint32_t ier;
    uint32_t cr;
    uint32_t cfgr1;
    uint32_t cfgr2;
    uint32_t smpr1;
    uint32_t smpr2;
    uint32_t pcsel;
    uint32_t sqr1;
    uint32_t sqr2;
    uint32_t sqr3;
    uint32_t sqr4;
    uint32_t dr;
    uint32_t dr_fifo[STM32N6_ADC_DR_FIFO_DEPTH];
    uint8_t dr_fifo_head;
    uint8_t dr_fifo_count;
    uint32_t jsqr;
    uint32_t ofcfgr1;
    uint32_t ofcfgr2;
    uint32_t ofcfgr3;
    uint32_t ofcfgr4;
    uint32_t ofr1;
    uint32_t ofr2;
    uint32_t ofr3;
    uint32_t ofr4;
    uint32_t gcomp;
    uint32_t jdr[STM32N6_ADC_JDR_COUNT];
    uint32_t awd2cr;
    uint32_t awd3cr;
    uint32_t awd1ltr;
    uint32_t awd1htr;
    uint32_t awd2ltr;
    uint32_t awd2htr;
    uint32_t awd3ltr;
    uint32_t awd3htr;
    uint32_t difsel;
    uint32_t calfact;
    uint32_t or_;
    uint32_t ccr;

    uint16_t ain[STM32N6_ADC_AIN_COUNT];
    AdcAinLine *ain_lines[STM32N6_ADC_AIN_COUNT];

    QEMUTimer *enable_timer;
    QEMUTimer *conv_timer;

    bool reg_active;
    bool reg_armed;
    bool exttrg_level;
    uint8_t reg_phase;
    uint8_t reg_idx;
    uint8_t reg_len;
    uint8_t reg_sq[16];
    uint32_t ovs_acc;
    uint16_t ovs_left;

    uint32_t logged_unimp;
};

#endif /* HW_ADC_STM32N6_ADC_H */
