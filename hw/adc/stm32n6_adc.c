/*
 * STM32N6 analog-to-digital converter (ADC1/ADC2, H7/G0-generation IP)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Model of one STM32N6 ADC converter block. Register offsets, bit
 * positions and reset values follow ADC_TypeDef and the ADC_*_Pos
 * macros of the ST CMSIS device header stm32n657xx.h (SVD-authoritative
 * where the RM0486 prose differs: RES and EXTSEL live in CFGR1, and
 * CFGR1 resets to 0x80000000 (JQDIS=1)). See the header file for the
 * model scope.
 *
 * Conversion timing runs on QEMU_CLOCK_VIRTUAL: every conversion
 * spends a sampling phase (SMPRx bits of its channel) and a SAR phase
 * (RES-dependent), counted in half-ADC-cycles and converted to ns
 * against clk-hz with muldiv64(); one timer drives the phase state
 * machine and the sequence advances inside its callback. The analog
 * mux is resolved at each sampling-phase start.
 *
 * Documented simplifications beyond the unimplemented list in the
 * header: internal channels return fixed codes and never need the
 * startup times the datasheets attach to them; DEEPPWD only gates the
 * ADEN/ADCAL handshake (setting it with a sequence running does not
 * tear the run down); conversion results are reduced to the RES width
 * (the fixed internal codes are 16-bit-domain, so at 12-bit RES
 * VREFINT reads 1502 as the datasheet table implies), then aligned by
 * OVSS right-shift-with-rounding (oversampling only) and LSHIFT left
 * shift; OVRMOD=0 keeps an 8-deep DR FIFO and OVRMOD=1 overwrites DR;
 * calibration conversions return a zero-offset code plus the CALADDOS
 * offset; SWTRIG belongs to the unmodelled SMPTRIG mode and never
 * starts a conversion.
 */

#include "qemu/osdep.h"
#include "qemu/host-utils.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "qemu/units.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/registerfields.h"
#include "migration/vmstate.h"
#include "qapi/error.h"
#include "hw/adc/stm32n6_adc.h"

/*
 * Bit positions per the ADC_*_Pos macros of stm32n657xx.h. Fields
 * without modelled behaviour are named only where the model inspects
 * them; the rest of each register is stored raw.
 */
FIELD(ADC_ISR, ADRDY, 0, 1);
FIELD(ADC_ISR, EOSMP, 1, 1);
FIELD(ADC_ISR, EOC, 2, 1);
FIELD(ADC_ISR, EOS, 3, 1);
FIELD(ADC_ISR, OVR, 4, 1);
FIELD(ADC_ISR, JEOC, 5, 1);
FIELD(ADC_ISR, JEOS, 6, 1);

FIELD(ADC_CR, ADEN, 0, 1);
FIELD(ADC_CR, ADDIS, 1, 1);
FIELD(ADC_CR, ADSTART, 2, 1);
FIELD(ADC_CR, JADSTART, 3, 1);
FIELD(ADC_CR, ADSTP, 4, 1);
FIELD(ADC_CR, JADSTP, 5, 1);
FIELD(ADC_CR, DEEPPWD, 29, 1);
FIELD(ADC_CR, ADCALDIF, 30, 1);
FIELD(ADC_CR, ADCAL, 31, 1);

/* ISR[10:0]: every flag of this block (AWD1..3 are bits 9..7) */
#define ISR_ALL_FLAGS  0x7ffu

/*
 * Stored CR bits: the enable/start requests and mode bits the model
 * keeps across operations. ADCAL is held calibration mode (RM0486
 * 32.4.8): set with ADEN=1, conversions run under it, software
 * clears it. CR_BUSY blocks a new ADEN or ADCAL request; conversions
 * and their start bits are unaffected by ADCAL.
 */
#define CR_BUSY        (R_ADC_CR_ADEN_MASK | R_ADC_CR_ADCAL_MASK | \
                        R_ADC_CR_ADSTART_MASK | R_ADC_CR_JADSTART_MASK)

FIELD(ADC_CFGR1, DMNGT, 0, 2);
FIELD(ADC_CFGR1, RES, 2, 2);
FIELD(ADC_CFGR1, EXTEN, 10, 2);
FIELD(ADC_CFGR1, OVRMOD, 12, 1);
FIELD(ADC_CFGR1, CONT, 13, 1);
FIELD(ADC_CFGR1, DISCEN, 16, 1);
FIELD(ADC_CFGR1, JDISCEN, 20, 1);
FIELD(ADC_CFGR1, AWD1EN, 23, 1);
FIELD(ADC_CFGR1, JAWD1EN, 24, 1);
FIELD(ADC_CFGR1, JAUTO, 25, 1);
FIELD(ADC_CFGR1, JQDIS, 31, 1);

FIELD(ADC_CFGR2, ROVSE, 0, 1);
FIELD(ADC_CFGR2, JOVSE, 1, 1);
FIELD(ADC_CFGR2, OVSS, 5, 4);
FIELD(ADC_CFGR2, TROVS, 9, 1);
FIELD(ADC_CFGR2, BULB, 13, 1);
FIELD(ADC_CFGR2, SWTRIG, 14, 1);
FIELD(ADC_CFGR2, SMPTRIG, 15, 1);
FIELD(ADC_CFGR2, OVSR, 16, 10);
FIELD(ADC_CFGR2, LSHIFT, 28, 4);

FIELD(ADC_CALFACT, CALFACT_S, 0, 9);
FIELD(ADC_CALFACT, CALFACT_D, 16, 9);
FIELD(ADC_CALFACT, CALADDOS, 31, 1);

FIELD(ADC_SQR1, L, 0, 4);

FIELD(ADC_JSQR, JL, 0, 2);
FIELD(ADC_JSQR, JEXTEN, 7, 2);

FIELD(ADC_OFCFGR, POSOFF, 24, 1);
FIELD(ADC_OFCFGR, USAT, 25, 1);
FIELD(ADC_OFCFGR, SSAT, 26, 1);
FIELD(ADC_OFCFGR, OFFSET_CH, 27, 5);

FIELD(ADC_OFR, OFFSET, 0, 22);
FIELD(ADC_GCOMP, GCOMP, 31, 1);

FIELD(ADC_OR, OP2, 2, 1);

FIELD(ADC_CCR, DUAL, 0, 5);
FIELD(ADC_CCR, VREFEN, 22, 1);
FIELD(ADC_CCR, VBATEN, 24, 1);

/* PCSEL and DIFSEL cover channels 0..19; AWD high thresholds saturate */
#define ADC_CHSEL_MASK  0x1fffffu
#define AWD_HTR_RV      0x3fffffu

/*
 * Features reported through LOG_UNIMP at most once per instance; the
 * log names the bit so the missing feature is identifiable.
 */
#define ADC_F_DMA        BIT(0)
#define ADC_F_DUAL       BIT(1)
#define ADC_F_DISC       BIT(2)
#define ADC_F_JDISC      BIT(3)
#define ADC_F_JQ         BIT(4)
#define ADC_F_JAUTO      BIT(5)
#define ADC_F_AWD        BIT(6)
#define ADC_F_JEXTEN     BIT(7)
#define ADC_F_JOVSE      BIT(8)
#define ADC_F_DIFSEL     BIT(9)
#define ADC_F_TROVS      BIT(10)
#define ADC_F_SMPTRIG    BIT(11)
#define ADC_F_BULB       BIT(12)
#define ADC_F_OFCFGR     BIT(13)
#define ADC_F_SWTRIG     BIT(14)
#define ADC_F_GCOMP      BIT(15)

/* internal channel fixed codes (16-bit domain at the mux output) */
#define CH_VREFINT_CODE  24046  /* ADC1 ch17: VREFINT = 1210 mV */
#define CH_VBATQ_CODE    16383  /* ADC2 ch16: VBAT/4 = 825 mV */
#define CH_VDDCORE_CODE  17873  /* ADC2 ch17: VDDCORE = 900 mV */
#define CH_VREFP_CODE    UINT16_MAX

/* ADEN -> ADRDY delay */
#define ADC_STARTUP_NS   (1 * SCALE_US)
/*
 * Calibration-mode conversion codes: the zero-offset base is 0 for
 * single-ended and 0x7FF for differential calibration; CALADDOS adds
 * the analog positive offset of about 256 (RM0486 32.4.8).
 */
#define ADC_CAL_ZERO_S   0
#define ADC_CAL_ZERO_D   0x7ff
#define ADC_CAL_ADDOS    256

/* SAR conversion length in half-ADC-cycles, per RES code */
static const uint32_t adc_sar_halfcycles[4] = { 27, 23, 17, 13 };
/* RES code -> result width in bits */
static const uint8_t adc_res_bits[4] = { 12, 10, 8, 6 };
/* SMPx code -> sampling time in half-ADC-cycles */
static const uint32_t adc_smp_halfcycles[8] = {
    3, 5, 13, 23, 47, 93, 493, 2999,
};


static void stm32n6_adc_update_irq(Stm32n6AdcState *s)
{
    qemu_set_irq(s->irq, (s->isr & s->ier) != 0);
}

static void stm32n6_adc_set_flags(Stm32n6AdcState *s, uint32_t flags)
{
    s->isr |= flags;
    stm32n6_adc_update_irq(s);
}

static void stm32n6_adc_clear_flags(Stm32n6AdcState *s, uint32_t flags)
{
    s->isr &= ~flags;
    stm32n6_adc_update_irq(s);
}

/* report an unimplemented feature at most once per instance */
static void stm32n6_adc_unimp(Stm32n6AdcState *s, uint32_t feature)
{
    if (s->logged_unimp & feature) {
        return;
    }
    s->logged_unimp |= feature;
    qemu_log_mask(LOG_UNIMP, "%s: unimplemented ADC feature bit %d\n",
                  __func__, ctz32(feature));
}

/* half-cycles of the kernel clock -> ns of virtual time */
static int64_t stm32n6_adc_halfcycles_ns(const Stm32n6AdcState *s,
                                         uint32_t halfcycles)
{
    /* a cycle is two half-cycles: 5e8 ns * 2^-1 stays in uint32 range */
    return (int64_t)muldiv64((uint64_t)halfcycles * 500000000ULL, 1,
                             s->clk_hz);
}

/* the CCR gates physically live in the ADC12 common block (owned by instance 1) */
static uint32_t stm32n6_adc_ccr(const Stm32n6AdcState *s)
{
    if (s->instance == 1) {
        return s->ccr;
    }
    return s->peer ? s->peer->ccr : 0;
}

/*
 * Analog mux at sampling-phase start. All channels 0..19 are real
 * (LL encodes IN0 as SQ value 0; there is no "no channel" code).
 * Internal channels are decoded instance-aware against their enables
 * (an internal channel selected while its gate is off converts 0);
 * external channels pass the last value driven on their "ainN" line
 * while PCSEL enables the pin.
 */
static uint32_t stm32n6_adc_mux(const Stm32n6AdcState *s, uint8_t ch)
{
    if (ch > 19) {
        return 0;
    }
    if (ch == STM32N6_ADC_CH_VREFP) {
        return CH_VREFP_CODE;
    }
    if (ch == STM32N6_ADC_CH_INTREF) {
        if (s->instance == 1) {
            return FIELD_EX32(stm32n6_adc_ccr(s), ADC_CCR, VREFEN) ?
                   CH_VREFINT_CODE : 0;
        }
        return FIELD_EX32(s->or_, ADC_OR, OP2) ? CH_VDDCORE_CODE : 0;
    }
    if (ch == STM32N6_ADC_CH_VBAT && s->instance == 2) {
        return FIELD_EX32(stm32n6_adc_ccr(s), ADC_CCR, VBATEN) ?
               CH_VBATQ_CODE : 0;
    }
    return (s->pcsel & BIT(ch)) ? s->ain[ch] : 0;
}

/* sample time (half-cycles) configured for one channel */
static uint32_t stm32n6_adc_smp(const Stm32n6AdcState *s, uint8_t ch)
{
    uint32_t word = (ch >= 10 && ch <= 19) ? s->smpr2 : s->smpr1;
    unsigned shift = (ch % 10) * 3;

    return adc_smp_halfcycles[(word >> shift) & 7];
}

/*
 * SQk fields (stm32n657xx.h ADC_SQRy_SQk_Pos): SQR1 holds SQ1..SQ4 at
 * bit 6*(i+1) after the L field in bits 3:0; SQR2/SQR3/SQR4 each start
 * at bit 0 with a 6-bit stride (SQR2: SQ5..SQ9, SQR3: SQ10..SQ14,
 * SQR4: SQ15..SQ16).
 */
static uint8_t stm32n6_adc_sq(const Stm32n6AdcState *s, unsigned k)
{
    const uint32_t words[4] = { s->sqr1, s->sqr2, s->sqr3, s->sqr4 };
    unsigned i = k - 1;
    unsigned reg;
    unsigned shift;

    if (i < 4) {
        reg = 0;
        shift = 6 * (i + 1);
    } else {
        unsigned j = i - 4;

        reg = 1 + j / 5;
        shift = 6 * (j % 5);
    }
    return (words[reg] >> shift) & 0x1f;
}

/* snapshot reg_len = L+1 sequence entries from SQR1..SQR4 */
static void stm32n6_adc_load_sequence(Stm32n6AdcState *s)
{
    int i;

    s->reg_len = FIELD_EX32(s->sqr1, ADC_SQR1, L) + 1;
    for (i = 0; i < s->reg_len; i++) {
        s->reg_sq[i] = stm32n6_adc_sq(s, i + 1);
    }
}

/* begin the sampling phase of the current sequence entry */
static void stm32n6_adc_start_sample(Stm32n6AdcState *s)
{
    s->reg_phase = 0;
    timer_mod(s->conv_timer,
              qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
              stm32n6_adc_halfcycles_ns(s,
                  stm32n6_adc_smp(s, s->reg_sq[s->reg_idx])));
}

/* launch one full sequence run (an ADSTART, SWTRIG or edge event) */
static void stm32n6_adc_start_sequence(Stm32n6AdcState *s)
{
    stm32n6_adc_load_sequence(s);
    s->reg_idx = 0;
    s->ovs_acc = 0;
    s->ovs_left = 0;
    s->reg_active = true;
    s->cr |= R_ADC_CR_ADSTART_MASK;
    stm32n6_adc_start_sample(s);
}

/* discard the regular run and its trigger arming (ADSTP path) */
static void stm32n6_adc_stop_regular(Stm32n6AdcState *s)
{
    timer_del(s->conv_timer);
    s->reg_active = false;
    s->reg_armed = false;
    s->cr &= ~R_ADC_CR_ADSTART_MASK;
}

/*
 * Result placement into DR. With OVRMOD=0 DR is an 8-level FIFO: a new
 * result is appended while there is room, and an overrun (OVR) discards
 * it once the FIFO is full. With OVRMOD=1 the FIFO is disabled and the
 * latest result overwrites DR, raising OVR when the previous data was
 * still unread (EOC set).
 */
static void stm32n6_adc_store_result(Stm32n6AdcState *s, uint32_t result)
{
    unsigned tail;

    if (FIELD_EX32(s->cfgr1, ADC_CFGR1, OVRMOD)) {
        if (s->isr & R_ADC_ISR_EOC_MASK) {
            stm32n6_adc_set_flags(s, R_ADC_ISR_OVR_MASK);
        }
        s->dr = result;
        s->dr_fifo_head = 0;
        s->dr_fifo_count = 0;
        stm32n6_adc_set_flags(s, R_ADC_ISR_EOC_MASK);
        return;
    }

    if (s->dr_fifo_count >= STM32N6_ADC_DR_FIFO_DEPTH) {
        stm32n6_adc_set_flags(s, R_ADC_ISR_OVR_MASK);
        return;
    }
    tail = (s->dr_fifo_head + s->dr_fifo_count) %
           STM32N6_ADC_DR_FIFO_DEPTH;
    s->dr_fifo[tail] = result;
    s->dr_fifo_count++;
    if (s->dr_fifo_count == 1) {
        s->dr = result;
    }
    stm32n6_adc_set_flags(s, R_ADC_ISR_EOC_MASK);
}

/*
 * Oversampled result: the accumulator holds up to 22 bits of RES-width
 * sums. OVSS right-shifts it with nearest rounding (OVSS=0 leaves it
 * untouched) and LSHIFT then left-shifts the final result.
 */
static uint32_t stm32n6_adc_ovs_result(const Stm32n6AdcState *s)
{
    uint32_t ovss = FIELD_EX32(s->cfgr2, ADC_CFGR2, OVSS);
    uint32_t lshift = FIELD_EX32(s->cfgr2, ADC_CFGR2, LSHIFT);
    uint32_t sum = s->ovs_acc;

    if (ovss) {
        sum = (sum + (1u << (ovss - 1))) >> ovss;
    }
    return sum << lshift;
}

/*
 * The SAR phase of entry reg_idx completed. In calibration mode the
 * converted value is the measured zero offset: differential calibration
 * is centred on 0x7FF, single-ended on 0, and CALADDOS adds the analog
 * positive offset of about 256 so the RM0486 software procedure
 * converges.
 */
static void stm32n6_adc_convert_done(Stm32n6AdcState *s)
{
    bool calibrating = s->cr & R_ADC_CR_ADCAL_MASK;
    uint32_t result;

    if (calibrating) {
        bool dif = FIELD_EX32(s->cr, ADC_CR, ADCALDIF);
        bool addos = FIELD_EX32(s->calfact, ADC_CALFACT, CALADDOS);

        result = (dif ? ADC_CAL_ZERO_D : ADC_CAL_ZERO_S) +
                 (addos ? ADC_CAL_ADDOS : 0);
        stm32n6_adc_store_result(s, result);
    } else {
        uint8_t res_shift = 16 - adc_res_bits[FIELD_EX32(s->cfgr1,
                                                         ADC_CFGR1, RES)];
        uint32_t sample = stm32n6_adc_mux(s, s->reg_sq[s->reg_idx]) >>
                          res_shift;

        if (FIELD_EX32(s->cfgr2, ADC_CFGR2, ROVSE)) {
            uint32_t osr = FIELD_EX32(s->cfgr2, ADC_CFGR2, OVSR) + 1;

            if (s->ovs_left == 0) {
                s->ovs_acc = sample;
                s->ovs_left = (uint16_t)(osr - 1);
            } else {
                s->ovs_acc += sample;
                s->ovs_left--;
            }
            if (s->ovs_left > 0) {
                stm32n6_adc_start_sample(s);
                return;
            }
            result = stm32n6_adc_ovs_result(s);
        } else {
            result = sample << FIELD_EX32(s->cfgr2, ADC_CFGR2, LSHIFT);
        }
        stm32n6_adc_store_result(s, result);
    }

    s->reg_idx++;
    s->ovs_left = 0;
    if (s->reg_idx < s->reg_len) {
        stm32n6_adc_start_sample(s);
        return;
    }
    /* end of sequence */
    stm32n6_adc_set_flags(s, R_ADC_ISR_EOS_MASK);
    if (FIELD_EX32(s->cfgr1, ADC_CFGR1, CONT)) {
        s->reg_idx = 0;
        stm32n6_adc_start_sample(s);
        return;
    }
    s->reg_active = false;
    timer_del(s->conv_timer);
    /*
     * RM0486 32.4.17: in single hardware-trigger mode ADSTART is not
     * deasserted at EOS; only software-trigger single mode clears it
     * (ADSTP clears both paths in stm32n6_adc_stop_regular()).
     */
    if (FIELD_EX32(s->cfgr1, ADC_CFGR1, EXTEN) == 0) {
        s->reg_armed = false;
        s->cr &= ~R_ADC_CR_ADSTART_MASK;
    } else {
        s->reg_armed = true;
    }
}

static void stm32n6_adc_conv_tick(void *opaque)
{
    Stm32n6AdcState *s = opaque;

    if (s->reg_phase == 0) {
        /* the sampling phase just ended; the SAR conversion starts */
        stm32n6_adc_set_flags(s, R_ADC_ISR_EOSMP_MASK);
        s->reg_phase = 1;
        timer_mod(s->conv_timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                  stm32n6_adc_halfcycles_ns(s,
                      adc_sar_halfcycles[FIELD_EX32(s->cfgr1, ADC_CFGR1,
                                                    RES)]));
        return;
    }
    stm32n6_adc_convert_done(s);
}

/* ADEN -> ADRDY */
static void stm32n6_adc_enable_tick(void *opaque)
{
    Stm32n6AdcState *s = opaque;

    stm32n6_adc_set_flags(s, R_ADC_ISR_ADRDY_MASK);
}

/*
 * ADSTART handling (RM0486 EXTEN semantics): EXTEN=00 disables the
 * hardware trigger and runs the full sequence at once; EXTEN=01/10/11
 * arm it for a rising/falling/any "exttrg" edge (the EXTSEL value is
 * not decoded: one line stands in for whichever trigger is selected).
 */
static void stm32n6_adc_fire_regular(Stm32n6AdcState *s)
{
    if (FIELD_EX32(s->cfgr1, ADC_CFGR1, DMNGT)) {
        stm32n6_adc_unimp(s, ADC_F_DMA);
    }
    if (FIELD_EX32(s->cfgr1, ADC_CFGR1, DISCEN)) {
        stm32n6_adc_unimp(s, ADC_F_DISC);
    }
    if (FIELD_EX32(s->cfgr1, ADC_CFGR1, AWD1EN) ||
        FIELD_EX32(s->cfgr1, ADC_CFGR1, JAWD1EN) || s->awd2cr ||
        s->awd3cr) {
        stm32n6_adc_unimp(s, ADC_F_AWD);
    }
    if (s->difsel & ADC_CHSEL_MASK) {
        stm32n6_adc_unimp(s, ADC_F_DIFSEL);
    }
    if (FIELD_EX32(s->cfgr2, ADC_CFGR2, TROVS)) {
        stm32n6_adc_unimp(s, ADC_F_TROVS);
    }
    if (stm32n6_adc_ccr(s) & R_ADC_CCR_DUAL_MASK) {
        stm32n6_adc_unimp(s, ADC_F_DUAL);
    }
    if (FIELD_EX32(s->gcomp, ADC_GCOMP, GCOMP)) {
        stm32n6_adc_unimp(s, ADC_F_GCOMP);
    }

    switch (FIELD_EX32(s->cfgr1, ADC_CFGR1, EXTEN)) {
    case 0:
        stm32n6_adc_start_sequence(s);
        break;
    case 1:
    case 2:
    case 3:
        s->reg_armed = true;
        s->cr |= R_ADC_CR_ADSTART_MASK;
        break;
    default:
        g_assert_not_reached();
    }
}

/* the injected group completes instantly at JADSTART (model scope) */
static void stm32n6_adc_run_injected(Stm32n6AdcState *s)
{
    uint8_t jlen = FIELD_EX32(s->jsqr, ADC_JSQR, JL) + 1;
    uint8_t res_shift = 16 - adc_res_bits[FIELD_EX32(s->cfgr1, ADC_CFGR1,
                                                      RES)];
    uint32_t jexten = FIELD_EX32(s->jsqr, ADC_JSQR, JEXTEN);
    int i;

    if (jexten) {
        stm32n6_adc_unimp(s, ADC_F_JEXTEN);
    }
    if (FIELD_EX32(s->cfgr2, ADC_CFGR2, JOVSE)) {
        stm32n6_adc_unimp(s, ADC_F_JOVSE);
    }
    if (FIELD_EX32(s->cfgr1, ADC_CFGR1, JDISCEN)) {
        stm32n6_adc_unimp(s, ADC_F_JDISC);
    }
    if (FIELD_EX32(s->cfgr1, ADC_CFGR1, JAUTO)) {
        stm32n6_adc_unimp(s, ADC_F_JAUTO);
    }
    if (FIELD_EX32(s->cfgr1, ADC_CFGR1, JQDIS)) {
        stm32n6_adc_unimp(s, ADC_F_JQ);
    }
    if (FIELD_EX32(s->gcomp, ADC_GCOMP, GCOMP)) {
        stm32n6_adc_unimp(s, ADC_F_GCOMP);
    }
    s->cr |= R_ADC_CR_JADSTART_MASK;
    for (i = 0; i < jlen; i++) {
        uint8_t sq = (s->jsqr >> (9 + i * 6)) & 0x1f;

        s->jdr[i] = stm32n6_adc_mux(s, sq) >> res_shift;
        stm32n6_adc_set_flags(s, R_ADC_ISR_JEOC_MASK);
    }
    stm32n6_adc_set_flags(s, R_ADC_ISR_JEOS_MASK);
    /* RM0486 32.4.17: software injected trigger self-clears JADSTART */
    if (!jexten) {
        s->cr &= ~R_ADC_CR_JADSTART_MASK;
    }
}

/*
 * CR write: ADCEN/ADCAL requests, start/stop commands and the mode
 * bits. ADCAL is calibration mode held until cleared (RM0486 32.4.8);
 * ADSTART self-clears at end of software-triggered single sequence,
 * EXTEN=00 starts instantly. ADSTP and JADSTP have priority over the
 * start requests in the same word. The rs request bits (ADEN, ADSTART,
 * JADSTART) are stored only by their accepted branches.
 */
static void stm32n6_adc_write_cr(Stm32n6AdcState *s, uint32_t v)
{
    bool deeppwd = v & R_ADC_CR_DEEPPWD_MASK;

    if (v & R_ADC_CR_ADSTP_MASK) {
        stm32n6_adc_stop_regular(s);
    }
    if (v & R_ADC_CR_JADSTP_MASK) {
        /* injected runs complete instantly: discard the start request */
        s->cr &= ~R_ADC_CR_JADSTART_MASK;
    }
    if (v & R_ADC_CR_ADCAL_MASK) {
        /*
         * calibration mode: needs the ADC enabled, held until the
         * software clears it (RM0486 32.4.8)
         */
        if (!FIELD_EX32(s->cr, ADC_CR, ADEN)) {
            qemu_log_mask(LOG_GUEST_ERROR, "%s: ADCAL without ADEN\n",
                          __func__);
        } else if ((s->cr | v) & (R_ADC_CR_ADSTART_MASK |
                                  R_ADC_CR_JADSTART_MASK)) {
            qemu_log_mask(LOG_GUEST_ERROR, "%s: ADCAL with a start set\n",
                          __func__);
        } else {
            s->cr |= R_ADC_CR_ADCAL_MASK;
        }
    }
    if (v & R_ADC_CR_ADEN_MASK) {
        /* ADEN is accepted only from the fully disabled state */
        if ((v & ~(R_ADC_CR_ADEN_MASK | R_ADC_CR_DEEPPWD_MASK)) ||
            (s->cr & CR_BUSY)) {
            qemu_log_mask(LOG_GUEST_ERROR, "%s: ADEN with busy CR 0x%08x\n",
                          __func__, v);
        } else if (deeppwd) {
            qemu_log_mask(LOG_GUEST_ERROR, "%s: ADEN with DEEPPWD=1\n",
                          __func__);
        } else if (!FIELD_EX32(s->cr, ADC_CR, ADEN)) {
            s->cr |= R_ADC_CR_ADEN_MASK;
            timer_mod(s->enable_timer,
                      qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                      ADC_STARTUP_NS);
        }
    }
    if (v & R_ADC_CR_ADDIS_MASK) {
        if (!FIELD_EX32(s->cr, ADC_CR, ADEN)) {
            qemu_log_mask(LOG_GUEST_ERROR, "%s: ADDIS while ADEN=0\n",
                          __func__);
        } else if ((s->cr | v) & (R_ADC_CR_ADSTART_MASK |
                                  R_ADC_CR_JADSTART_MASK)) {
            qemu_log_mask(LOG_GUEST_ERROR, "%s: ADDIS with a start set\n",
                          __func__);
        } else {
            timer_del(s->enable_timer);
            stm32n6_adc_stop_regular(s);
            s->cr &= ~(R_ADC_CR_ADEN_MASK | R_ADC_CR_ADCAL_MASK |
                        R_ADC_CR_JADSTART_MASK);
            s->isr = 0;
            stm32n6_adc_update_irq(s);
        }
    }
    if ((v & R_ADC_CR_ADSTART_MASK) && !(v & R_ADC_CR_ADSTP_MASK)) {
        if (!FIELD_EX32(s->cr, ADC_CR, ADEN)) {
            qemu_log_mask(LOG_GUEST_ERROR, "%s: ADSTART without ADEN\n",
                          __func__);
        } else if (!s->reg_active) {
            stm32n6_adc_fire_regular(s);
        }
    }
    if ((v & R_ADC_CR_JADSTART_MASK) && !(v & R_ADC_CR_JADSTP_MASK)) {
        if (!FIELD_EX32(s->cr, ADC_CR, ADEN)) {
            qemu_log_mask(LOG_GUEST_ERROR, "%s: JADSTART without ADEN\n",
                          __func__);
        } else {
            stm32n6_adc_run_injected(s);
        }
    }

    /*
     * Access properties (RM0486 CR table): ADEN/ADSTART/JADSTART are
     * "rs", so a write of 0 does not clear them; the accepted branches
     * above are the only places a request bit becomes set, so rejected
     * or overridden requests are never stored. ADCAL follows the
     * 32.4.8 software procedure: an explicit write without ADCAL
     * clears it unless a conversion is running. DEEPPWD and ADCALDIF
     * are read-write only from the fully disabled state (the write
     * keeps their old value otherwise); entering deep power-down
     * drops the request bits with the power domain.
     */
    if (!(v & (R_ADC_CR_ADCAL_MASK | R_ADC_CR_ADSTART_MASK |
               R_ADC_CR_JADSTART_MASK)) && !s->reg_active) {
        s->cr &= ~R_ADC_CR_ADCAL_MASK;
    }
    if (s->cr & (R_ADC_CR_ADCAL_MASK | R_ADC_CR_ADEN_MASK)) {
        if ((v ^ s->cr) & (R_ADC_CR_DEEPPWD_MASK | R_ADC_CR_ADCALDIF_MASK)) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "%s: power CR write while enabled\n", __func__);
        }
    } else {
        s->cr = (s->cr & ~(R_ADC_CR_DEEPPWD_MASK | R_ADC_CR_ADCALDIF_MASK)) |
                (v & (R_ADC_CR_DEEPPWD_MASK | R_ADC_CR_ADCALDIF_MASK));
        if (s->cr & R_ADC_CR_DEEPPWD_MASK) {
            s->cr &= ~(R_ADC_CR_ADEN_MASK | R_ADC_CR_ADCAL_MASK |
                       R_ADC_CR_ADSTART_MASK | R_ADC_CR_JADSTART_MASK);
        }
    }
}

/*
 * CFGR2 write: ROVSE oversampling in sum mode is the modelled mode
 * (TROVS, SMPTRIG and BULB behave disabled). SWTRIG is writable only
 * for the SMPTRIG sampling-time-control mode; that mode is not
 * modelled, so a SWTRIG write is rejected and never triggers.
 */
static void stm32n6_adc_write_cfgr2(Stm32n6AdcState *s, uint32_t v)
{
    s->cfgr2 = v & ~R_ADC_CFGR2_SWTRIG_MASK;

    if (FIELD_EX32(v, ADC_CFGR2, TROVS)) {
        stm32n6_adc_unimp(s, ADC_F_TROVS);
    }
    if (FIELD_EX32(v, ADC_CFGR2, SMPTRIG)) {
        stm32n6_adc_unimp(s, ADC_F_SMPTRIG);
    }
    if (FIELD_EX32(v, ADC_CFGR2, BULB)) {
        stm32n6_adc_unimp(s, ADC_F_BULB);
    }
    if ((v & R_ADC_CFGR2_SWTRIG_MASK) &&
        !(s->logged_unimp & ADC_F_SWTRIG)) {
        s->logged_unimp |= ADC_F_SWTRIG;
        qemu_log_mask(LOG_GUEST_ERROR, "%s: SWTRIG without SMPTRIG "
                      "(sampling-time control not modelled): ignored\n",
                      __func__);
    }
}

static uint64_t stm32n6_adc_common_read(Stm32n6AdcState *s, hwaddr addr)
{
    if (s->instance != 1) {
        /* the common block physically lives in the ADC1 window only */
        qemu_log_mask(LOG_UNIMP, "%s: common read 0x%" HWADDR_PRIx
                      " in the ADC2 window\n", __func__, addr);
        return 0;
    }
    switch (addr) {
    case STM32N6_ADC_CSR:
        return s->isr | (s->peer ? s->peer->isr << 16 : 0);
    case STM32N6_ADC_CCR:
        return s->ccr;
    case STM32N6_ADC_CDR:
    case STM32N6_ADC_CDR2:
        /* dual mode is not modelled: the combined registers stay 0 */
        return 0;
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "%s: bad common read at 0x%"
                      HWADDR_PRIx "\n", __func__, addr);
        return 0;
    }
}

static uint64_t stm32n6_adc_read(void *opaque, hwaddr addr, unsigned size)
{
    Stm32n6AdcState *s = STM32N6_ADC(opaque);

    if (addr >= 0x300 && addr <= 0x314) {
        return stm32n6_adc_common_read(s, addr);
    }
    switch (addr) {
    case STM32N6_ADC_ISR:
        return s->isr;
    case STM32N6_ADC_IER:
        return s->ier;
    case STM32N6_ADC_CR:
        return s->cr;
    case STM32N6_ADC_CFGR1:
        return s->cfgr1;
    case STM32N6_ADC_CFGR2:
        return s->cfgr2;
    case STM32N6_ADC_SMPR1:
        return s->smpr1;
    case STM32N6_ADC_SMPR2:
        return s->smpr2;
    case STM32N6_ADC_PCSEL:
        return s->pcsel;
    case STM32N6_ADC_SQR1:
        return s->sqr1;
    case STM32N6_ADC_SQR2:
        return s->sqr2;
    case STM32N6_ADC_SQR3:
        return s->sqr3;
    case STM32N6_ADC_SQR4:
        return s->sqr4;
    case STM32N6_ADC_DR: {
        uint32_t result = s->dr;

        /*
         * RM0486 32.4.23: reading DR clears EOC, and EOC is raised
         * again while the OVRMOD=0 FIFO is not emptied.
         */
        if (s->dr_fifo_count > 0) {
            s->dr_fifo_head = (s->dr_fifo_head + 1) %
                              STM32N6_ADC_DR_FIFO_DEPTH;
            s->dr_fifo_count--;
            if (s->dr_fifo_count > 0) {
                s->dr = s->dr_fifo[s->dr_fifo_head];
            }
        }
        stm32n6_adc_clear_flags(s, R_ADC_ISR_EOC_MASK);
        if (s->dr_fifo_count > 0) {
            stm32n6_adc_set_flags(s, R_ADC_ISR_EOC_MASK);
        }
        return result;
    }
    case STM32N6_ADC_JSQR:
        return s->jsqr;
    case STM32N6_ADC_OFCFGR1:
        return s->ofcfgr1;
    case STM32N6_ADC_OFCFGR1 + 4:
        return s->ofcfgr2;
    case STM32N6_ADC_OFCFGR1 + 8:
        return s->ofcfgr3;
    case STM32N6_ADC_OFCFGR4:
        return s->ofcfgr4;
    case STM32N6_ADC_OFR1:
        return s->ofr1;
    case STM32N6_ADC_OFR1 + 4:
        return s->ofr2;
    case STM32N6_ADC_OFR1 + 8:
        return s->ofr3;
    case STM32N6_ADC_OFR4:
        return s->ofr4;
    case STM32N6_ADC_GCOMP:
        return s->gcomp;
    case STM32N6_ADC_JDR1:
        /* reading a JDR clears JEOC (RM0486 32.4.23) */
        stm32n6_adc_clear_flags(s, R_ADC_ISR_JEOC_MASK);
        return s->jdr[0];
    case STM32N6_ADC_JDR1 + 4:
        stm32n6_adc_clear_flags(s, R_ADC_ISR_JEOC_MASK);
        return s->jdr[1];
    case STM32N6_ADC_JDR1 + 8:
        stm32n6_adc_clear_flags(s, R_ADC_ISR_JEOC_MASK);
        return s->jdr[2];
    case STM32N6_ADC_JDR4:
        stm32n6_adc_clear_flags(s, R_ADC_ISR_JEOC_MASK);
        return s->jdr[3];
    case STM32N6_ADC_AWD2CR:
        return s->awd2cr;
    case STM32N6_ADC_AWD3CR:
        return s->awd3cr;
    case STM32N6_ADC_AWD1LTR:
        return s->awd1ltr;
    case STM32N6_ADC_AWD1HTR:
        return s->awd1htr;
    case STM32N6_ADC_AWD2LTR:
        return s->awd2ltr;
    case STM32N6_ADC_AWD2HTR:
        return s->awd2htr;
    case STM32N6_ADC_AWD3LTR:
        return s->awd3ltr;
    case STM32N6_ADC_AWD3HTR:
        return s->awd3htr;
    case STM32N6_ADC_DIFSEL:
        return s->difsel;
    case STM32N6_ADC_CALFACT:
        return s->calfact;
    case STM32N6_ADC_OR:
        return s->or_;
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "%s: bad read at 0x%"
                      HWADDR_PRIx "\n", __func__, addr);
        return 0;
    }
}

static void stm32n6_adc_common_write(Stm32n6AdcState *s, hwaddr addr,
                                     uint32_t v)
{
    if (s->instance != 1) {
        qemu_log_mask(LOG_UNIMP, "%s: common write 0x%" HWADDR_PRIx
                      " in the ADC2 window\n", __func__, addr);
        return;
    }
    switch (addr) {
    case STM32N6_ADC_CSR:
        /* the flag image is read-only: only ISR clears its bits */
        break;
    case STM32N6_ADC_CCR:
        if (v & R_ADC_CCR_DUAL_MASK) {
            stm32n6_adc_unimp(s, ADC_F_DUAL);
        }
        s->ccr = v;
        break;
    case STM32N6_ADC_CDR:
    case STM32N6_ADC_CDR2:
        /* read-only while dual mode is not modelled */
        break;
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "%s: bad common write at 0x%"
                      HWADDR_PRIx "\n", __func__, addr);
        return;
    }
    stm32n6_adc_update_irq(s);
}

static void stm32n6_adc_note_ofr(Stm32n6AdcState *s, uint32_t v)
{
    if (FIELD_EX32(v, ADC_OFR, OFFSET)) {
        stm32n6_adc_unimp(s, ADC_F_OFCFGR);
    }
}

static void stm32n6_adc_write_ofcfgr(Stm32n6AdcState *s, hwaddr addr,
                                     uint32_t v)
{
    uint32_t reg = (addr - STM32N6_ADC_OFCFGR1) / 4;

    switch (reg) {
    case 0:
        s->ofcfgr1 = v;
        break;
    case 1:
        s->ofcfgr2 = v;
        break;
    case 2:
        s->ofcfgr3 = v;
        break;
    default:
        s->ofcfgr4 = v;
        break;
    }
    if (FIELD_EX32(v, ADC_OFCFGR, OFFSET_CH) ||
        FIELD_EX32(v, ADC_OFCFGR, POSOFF) ||
        FIELD_EX32(v, ADC_OFCFGR, USAT) ||
        FIELD_EX32(v, ADC_OFCFGR, SSAT)) {
        stm32n6_adc_unimp(s, ADC_F_OFCFGR);
    }
}

static void stm32n6_adc_write(void *opaque, hwaddr addr, uint64_t value,
                              unsigned size)
{
    Stm32n6AdcState *s = STM32N6_ADC(opaque);
    uint32_t v = (uint32_t)value;

    if (addr >= 0x300 && addr <= 0x314) {
        stm32n6_adc_common_write(s, addr, v);
        return;
    }
    switch (addr) {
    case STM32N6_ADC_ISR:
        /* write-1-to-clear flags */
        stm32n6_adc_clear_flags(s, v & ISR_ALL_FLAGS);
        break;
    case STM32N6_ADC_IER:
        s->ier = v & ISR_ALL_FLAGS;
        stm32n6_adc_update_irq(s);
        break;
    case STM32N6_ADC_CR:
        stm32n6_adc_write_cr(s, v);
        break;
    case STM32N6_ADC_CFGR1:
        s->cfgr1 = v;
        break;
    case STM32N6_ADC_CFGR2:
        stm32n6_adc_write_cfgr2(s, v);
        break;
    case STM32N6_ADC_SMPR1:
        s->smpr1 = v;
        break;
    case STM32N6_ADC_SMPR2:
        s->smpr2 = v;
        break;
    case STM32N6_ADC_PCSEL:
        s->pcsel = v & ADC_CHSEL_MASK;
        break;
    case STM32N6_ADC_SQR1:
        s->sqr1 = v;
        break;
    case STM32N6_ADC_SQR2:
        s->sqr2 = v;
        break;
    case STM32N6_ADC_SQR3:
        s->sqr3 = v;
        break;
    case STM32N6_ADC_SQR4:
        s->sqr4 = v;
        break;
    case STM32N6_ADC_DR:
        /* DMNGT != 0 (DMA) is not modelled; DR is plain storage */
        s->dr = v;
        if (s->dr_fifo_count > 0) {
            s->dr_fifo[s->dr_fifo_head] = v;
        }
        break;
    case STM32N6_ADC_JSQR:
        s->jsqr = v;
        break;
    case STM32N6_ADC_OFCFGR1:
    case STM32N6_ADC_OFCFGR1 + 4:
    case STM32N6_ADC_OFCFGR1 + 8:
    case STM32N6_ADC_OFCFGR4:
        stm32n6_adc_write_ofcfgr(s, addr, v);
        break;
    case STM32N6_ADC_OFR1:
        s->ofr1 = v;
        stm32n6_adc_note_ofr(s, v);
        break;
    case STM32N6_ADC_OFR1 + 4:
        s->ofr2 = v;
        stm32n6_adc_note_ofr(s, v);
        break;
    case STM32N6_ADC_OFR1 + 8:
        s->ofr3 = v;
        stm32n6_adc_note_ofr(s, v);
        break;
    case STM32N6_ADC_OFR4:
        s->ofr4 = v;
        stm32n6_adc_note_ofr(s, v);
        break;
    case STM32N6_ADC_GCOMP:
        s->gcomp = v;
        if (FIELD_EX32(v, ADC_GCOMP, GCOMP)) {
            stm32n6_adc_unimp(s, ADC_F_GCOMP);
        }
        break;
    case STM32N6_ADC_JDR1:
    case STM32N6_ADC_JDR1 + 4:
    case STM32N6_ADC_JDR1 + 8:
    case STM32N6_ADC_JDR4:
        /* conversion results: writes have no effect */
        break;
    case STM32N6_ADC_AWD2CR:
        s->awd2cr = v;
        if (v) {
            stm32n6_adc_unimp(s, ADC_F_AWD);
        }
        break;
    case STM32N6_ADC_AWD3CR:
        s->awd3cr = v;
        if (v) {
            stm32n6_adc_unimp(s, ADC_F_AWD);
        }
        break;
    case STM32N6_ADC_AWD1LTR:
        s->awd1ltr = v;
        break;
    case STM32N6_ADC_AWD1HTR:
        s->awd1htr = v;
        break;
    case STM32N6_ADC_AWD2LTR:
        s->awd2ltr = v;
        break;
    case STM32N6_ADC_AWD2HTR:
        s->awd2htr = v;
        break;
    case STM32N6_ADC_AWD3LTR:
        s->awd3ltr = v;
        break;
    case STM32N6_ADC_AWD3HTR:
        s->awd3htr = v;
        break;
    case STM32N6_ADC_DIFSEL:
        s->difsel = v & ADC_CHSEL_MASK;
        if (v & ADC_CHSEL_MASK) {
            stm32n6_adc_unimp(s, ADC_F_DIFSEL);
        }
        break;
    case STM32N6_ADC_CALFACT:
        /*
         * RM0486: factors are writable only in calibration mode with
         * the ADC enabled and no conversion running
         */
        if ((s->cr & (R_ADC_CR_ADEN_MASK | R_ADC_CR_ADCAL_MASK)) !=
            (R_ADC_CR_ADEN_MASK | R_ADC_CR_ADCAL_MASK) ||
            (s->cr & (R_ADC_CR_ADSTART_MASK | R_ADC_CR_JADSTART_MASK))) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "%s: CALFACT write outside calibration mode\n",
                          __func__);
            break;
        }
        s->calfact = v;
        break;
    case STM32N6_ADC_OR:
        s->or_ = v;
        break;
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "%s: bad write at 0x%"
                      HWADDR_PRIx "\n", __func__, addr);
        break;
    }
}

static const MemoryRegionOps stm32n6_adc_ops = {
    .read = stm32n6_adc_read,
    .write = stm32n6_adc_write,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
    .endianness = DEVICE_LITTLE_ENDIAN,
};

/*
 * Analog input line: a value n on "ainN" presents n/65535 of full
 * scale on external channel N.
 */
static void adc_ain_cb(void *opaque, int n, int level)
{
    AdcAinLine *line = opaque;

    if (n == 0) {
        line->s->ain[line->channel] = (uint16_t)MIN(level, UINT16_MAX);
    }
}

/*
 * Regular external trigger. One line stands in for the hardware
 * trigger of the configured EXTSEL (not decoded): while ADSTART is
 * armed (EXTEN!=00), a polarity-matching edge runs one full sequence.
 * EXTEN=01 rising, 10 falling, 11 any edge. ADSTART survives to the
 * end of the sequence; with CONT the run restarts on the next edge.
 */
static void stm32n6_adc_exttrg_cb(void *opaque, int n, int level)
{
    Stm32n6AdcState *s = STM32N6_ADC(opaque);
    bool high = level;
    uint32_t exten = FIELD_EX32(s->cfgr1, ADC_CFGR1, EXTEN);

    if (n != 0 || high == s->exttrg_level) {
        return;
    }
    s->exttrg_level = high;

    if (!s->reg_armed || s->reg_active) {
        return;
    }
    switch (exten) {
    case 1:
        if (!high) {
            return;
        }
        break;
    case 2:
        if (high) {
            return;
        }
        break;
    case 3:
        break;
    default:
        return;
    }
    stm32n6_adc_start_sequence(s);
}

static void stm32n6_adc_reset(DeviceState *dev)
{
    Stm32n6AdcState *s = STM32N6_ADC(dev);

    timer_del(s->enable_timer);
    timer_del(s->conv_timer);

    s->isr = 0;
    s->ier = 0;
    s->cr = R_ADC_CR_DEEPPWD_MASK;
    s->cfgr1 = R_ADC_CFGR1_JQDIS_MASK;
    s->cfgr2 = 0;
    s->smpr1 = 0;
    s->smpr2 = 0;
    s->pcsel = 0;
    s->sqr1 = 0;
    s->sqr2 = 0;
    s->sqr3 = 0;
    s->sqr4 = 0;
    s->dr = 0;
    memset(s->dr_fifo, 0, sizeof(s->dr_fifo));
    s->dr_fifo_head = 0;
    s->dr_fifo_count = 0;
    s->jsqr = 0;
    s->ofcfgr1 = 0;
    s->ofcfgr2 = 0;
    s->ofcfgr3 = 0;
    s->ofcfgr4 = 0;
    s->ofr1 = 0;
    s->ofr2 = 0;
    s->ofr3 = 0;
    s->ofr4 = 0;
    s->gcomp = 0x1000;
    s->jdr[0] = 0;
    s->jdr[1] = 0;
    s->jdr[2] = 0;
    s->jdr[3] = 0;
    s->awd2cr = 0;
    s->awd3cr = 0;
    s->awd1ltr = 0;
    s->awd1htr = AWD_HTR_RV;
    s->awd2ltr = 0;
    s->awd2htr = AWD_HTR_RV;
    s->awd3ltr = 0;
    s->awd3htr = AWD_HTR_RV;
    s->difsel = 0;
    s->calfact = 0;
    s->or_ = 0;
    s->ccr = 0;

    /* externally driven GPIO input state (ain, exttrg_level) survives reset */
    s->reg_active = false;
    s->reg_armed = false;
    s->reg_phase = 0;
    s->reg_idx = 0;
    s->reg_len = 0;
    s->ovs_acc = 0;
    s->ovs_left = 0;
    memset(s->reg_sq, 0, sizeof(s->reg_sq));
}

static const Property stm32n6_adc_properties[] = {
    DEFINE_PROP_UINT32("clk-hz", Stm32n6AdcState, clk_hz, 24000000),
    DEFINE_PROP_UINT8("instance", Stm32n6AdcState, instance, 1),
};

static const VMStateDescription vmstate_stm32n6_adc = {
    .name = "stm32n6-adc",
    .version_id = 2,
    .minimum_version_id = 2,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(isr, Stm32n6AdcState),
        VMSTATE_UINT32(ier, Stm32n6AdcState),
        VMSTATE_UINT32(cr, Stm32n6AdcState),
        VMSTATE_UINT32(cfgr1, Stm32n6AdcState),
        VMSTATE_UINT32(cfgr2, Stm32n6AdcState),
        VMSTATE_UINT32(smpr1, Stm32n6AdcState),
        VMSTATE_UINT32(smpr2, Stm32n6AdcState),
        VMSTATE_UINT32(pcsel, Stm32n6AdcState),
        VMSTATE_UINT32(sqr1, Stm32n6AdcState),
        VMSTATE_UINT32(sqr2, Stm32n6AdcState),
        VMSTATE_UINT32(sqr3, Stm32n6AdcState),
        VMSTATE_UINT32(sqr4, Stm32n6AdcState),
        VMSTATE_UINT32(dr, Stm32n6AdcState),
        VMSTATE_UINT32_ARRAY(dr_fifo, Stm32n6AdcState,
                             STM32N6_ADC_DR_FIFO_DEPTH),
        VMSTATE_UINT8(dr_fifo_head, Stm32n6AdcState),
        VMSTATE_UINT8(dr_fifo_count, Stm32n6AdcState),
        VMSTATE_UINT32(jsqr, Stm32n6AdcState),
        VMSTATE_UINT32(ofcfgr1, Stm32n6AdcState),
        VMSTATE_UINT32(ofcfgr2, Stm32n6AdcState),
        VMSTATE_UINT32(ofcfgr3, Stm32n6AdcState),
        VMSTATE_UINT32(ofcfgr4, Stm32n6AdcState),
        VMSTATE_UINT32(ofr1, Stm32n6AdcState),
        VMSTATE_UINT32(ofr2, Stm32n6AdcState),
        VMSTATE_UINT32(ofr3, Stm32n6AdcState),
        VMSTATE_UINT32(ofr4, Stm32n6AdcState),
        VMSTATE_UINT32(gcomp, Stm32n6AdcState),
        VMSTATE_UINT32_ARRAY(jdr, Stm32n6AdcState, STM32N6_ADC_JDR_COUNT),
        VMSTATE_UINT32(awd2cr, Stm32n6AdcState),
        VMSTATE_UINT32(awd3cr, Stm32n6AdcState),
        VMSTATE_UINT32(awd1ltr, Stm32n6AdcState),
        VMSTATE_UINT32(awd1htr, Stm32n6AdcState),
        VMSTATE_UINT32(awd2ltr, Stm32n6AdcState),
        VMSTATE_UINT32(awd2htr, Stm32n6AdcState),
        VMSTATE_UINT32(awd3ltr, Stm32n6AdcState),
        VMSTATE_UINT32(awd3htr, Stm32n6AdcState),
        VMSTATE_UINT32(difsel, Stm32n6AdcState),
        VMSTATE_UINT32(calfact, Stm32n6AdcState),
        VMSTATE_UINT32(or_, Stm32n6AdcState),
        VMSTATE_UINT32(ccr, Stm32n6AdcState),
        VMSTATE_UINT16_ARRAY(ain, Stm32n6AdcState, STM32N6_ADC_AIN_COUNT),
        VMSTATE_BOOL(reg_active, Stm32n6AdcState),
        VMSTATE_BOOL(reg_armed, Stm32n6AdcState),
        VMSTATE_BOOL(exttrg_level, Stm32n6AdcState),
        VMSTATE_UINT8(reg_phase, Stm32n6AdcState),
        VMSTATE_UINT8(reg_idx, Stm32n6AdcState),
        VMSTATE_UINT8(reg_len, Stm32n6AdcState),
        VMSTATE_UINT8_ARRAY(reg_sq, Stm32n6AdcState, 16),
        VMSTATE_UINT32(ovs_acc, Stm32n6AdcState),
        VMSTATE_UINT16(ovs_left, Stm32n6AdcState),
        VMSTATE_UINT32(logged_unimp, Stm32n6AdcState),
        VMSTATE_TIMER_PTR(enable_timer, Stm32n6AdcState),
        VMSTATE_TIMER_PTR(conv_timer, Stm32n6AdcState),
        VMSTATE_END_OF_LIST()
    }
};

static void stm32n6_adc_init(Object *obj)
{
    DeviceState *dev = DEVICE(obj);
    Stm32n6AdcState *s = STM32N6_ADC(obj);
    int i;

    memory_region_init_io(&s->mmio, obj, &stm32n6_adc_ops, s,
                          "stm32n6.adc", STM32N6_ADC_MMIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mmio);

    qdev_init_gpio_out_named(dev, &s->irq, "irq", 1);
    for (i = 0; i < STM32N6_ADC_AIN_COUNT; i++) {
        AdcAinLine *line = g_new(AdcAinLine, 1);
        g_autofree char *n = g_strdup_printf("ain%d", i);

        line->s = s;
        line->channel = i;
        s->ain_lines[i] = line;
        qdev_init_gpio_in_named_with_opaque(dev, adc_ain_cb, line, n, 1);
    }
    qdev_init_gpio_in_named(dev, stm32n6_adc_exttrg_cb, "exttrg", 1);
}

static void stm32n6_adc_realize(DeviceState *dev, Error **errp)
{
    Stm32n6AdcState *s = STM32N6_ADC(dev);

    if (s->clk_hz == 0) {
        error_setg(errp, "clk-hz must be nonzero");
        return;
    }
    if (s->instance != 1 && s->instance != 2) {
        error_setg(errp, "instance must be 1 (ADC1) or 2 (ADC2)");
        return;
    }
    s->enable_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL,
                                   stm32n6_adc_enable_tick, s);
    s->conv_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL,
                                 stm32n6_adc_conv_tick, s);
}

static void stm32n6_adc_finalize(Object *obj)
{
    Stm32n6AdcState *s = STM32N6_ADC(obj);
    int i;

    if (s->enable_timer) {
        timer_del(s->enable_timer);
        timer_free(s->enable_timer);
    }
    if (s->conv_timer) {
        timer_del(s->conv_timer);
        timer_free(s->conv_timer);
    }
    for (i = 0; i < STM32N6_ADC_AIN_COUNT; i++) {
        g_free(s->ain_lines[i]);
        s->ain_lines[i] = NULL;
    }
}

static void stm32n6_adc_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->desc = "STM32N6 ADC (ADC1/ADC2)";
    dc->vmsd = &vmstate_stm32n6_adc;
    dc->realize = stm32n6_adc_realize;
    device_class_set_props(dc, stm32n6_adc_properties);
    device_class_set_legacy_reset(dc, stm32n6_adc_reset);
}

static const TypeInfo stm32n6_adc_types[] = {
    {
        .name          = TYPE_STM32N6_ADC,
        .parent        = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(Stm32n6AdcState),
        .instance_init = stm32n6_adc_init,
        .instance_finalize = stm32n6_adc_finalize,
        .class_init    = stm32n6_adc_class_init,
    },
};

DEFINE_TYPES(stm32n6_adc_types)
