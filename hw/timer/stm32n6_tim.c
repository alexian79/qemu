/*
 * STM32N6 general-purpose / advanced-control timer (TIMx)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Model of the classic ST TIMx IP as found on STM32N6 (TIM1/TIM2/TIM5/TIM8
 * family). Register offsets and bit positions follow TIM_TypeDef and the
 * TIM_*_Pos macros of the ST CMSIS device header stm32n657xx.h.
 *
 * Counter model: the counter runs on QEMU_CLOCK_VIRTUAL and is evaluated
 * lazily. State is (base_ns, base_cnt, base_rem): at virtual time base_ns
 * the counter read base_cnt and the prescaler had consumed base_rem input
 * ticks towards the next counter increment (the counter clock is
 * clk_hz / (PSC + 1)). CNT reads use exact floor division through
 * muldiv64(). A QEMUTimer is armed only when an enabled interrupt source
 * has a future event (the next update wrap with UIE set, or the next
 * compare match of a channel with CCxIE set); nothing spins.
 *
 * Implemented behaviour:
 *  - CR1: CEN (start/stop with counter continuity), UDIS (no UIF on update
 *    events), URS (a software-sourced update sets UIF but never raises
 *    the update interrupt until UIF is cleared), OPM (one-pulse: the
 *    counter stops on the next counter-driven update event), ARPE (ARR
 *    and PSC reload from their preload registers on update events).
 *    DIR selects down counting; CMS is stored but center-aligned mode is
 *    not modelled.
 *  - Up counting wraps ARR->0, down counting wraps 0->ARR; update events
 *    fire on every wrap. CNT/ARR/PSC are 16-bit unless "wide32".
 *  - EGR: write-only event register, reads 0. UG generates an immediate
 *    update event and restarts the counter from 0. CCxG sets CCxIF (and,
 *    for a channel configured as input capture, latches the counter into
 *    CCRx unless the flag is already set). COMG/TG/BG/B2G generate
 *    nothing (no break / trigger / commutation sources are modelled).
 *  - SR: flag bits, write-0-to-clear (F2-style: sr &= value, HAL model).
 *  - DIER: UIE and CCxIE drive the "irq" outputs; level semantics are
 *    "asserted while (SR & DIER-masked active sources) != 0". The DMA
 *    enables and COMIE/TIE/BIE are stored but never raise anything.
 *  - OC modes 0 (frozen), 1 (active on match), 2 (inactive on match),
 *    6 (PWM1), 7 (PWM2); modes 3-5 behave as frozen. The channel output
 *    level is a pure function of (CNT, CCRx, mode, CCER enable/polarity,
 *    BDTR.MOE for advanced timers) and is emitted on the "ch" GPIO lines
 *    when it changes at an event evaluation.
 *  - Input capture: a channel with CCxS != 0 is a capture channel.
 *    The external "ti" input line n drives channel n's TI directly
 *    (no input filters, no TI selection mux, complementary inputs not
 *    modelled): an edge of the CCxP-selected polarity while CEN runs
 *    latches CNT into CCRx and sets CCxIF, once per flag. The
 *    internal compare grid never captures.
 *  - CR2, SMCR, BDTR, RCR, CCR5/CCR6, CCMR3, DTR2, ECR, TISEL, AF1/AF2,
 *    DCR and DMAR are plain R/W store-only registers.
 *
 * Interrupt routing ("irq" named outputs, see the header): advanced
 * timers split BRK(0)/UP(1)/TRG_COM(2)/CC(3); non-advanced timers raise
 * every source on line 0 only. BRK and TRG_COM are never auto-raised
 * because no break input, trigger or commutation event is modelled.
 */

#include "qemu/osdep.h"
#include "qemu/host-utils.h"
#include "qemu/log.h"
#include "qemu/main-loop.h"
#include "qemu/module.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/resettable.h"
#include "migration/vmstate.h"
#include "hw/timer/stm32n6_tim.h"

/*
 * Bit positions per the TIM_*_Pos macros of stm32n657xx.h. Only fields
 * with modelled behaviour are named; the rest is stored raw.
 */
#define CR1_CEN       BIT(0)
#define CR1_UDIS      BIT(1)
#define CR1_URS       BIT(2)
#define CR1_OPM       BIT(3)
#define CR1_DIR       BIT(4)
#define CR1_CMS_MASK  (3u << 5)
#define CR1_ARPE      BIT(7)

#define DIER_UIE      BIT(0)
#define CCxIE(n)      BIT(1 + (n))

#define SR_UIF        BIT(0)
#define SR_CCxIF(n)   BIT(1 + (n))
/* UIF + CC1IF..CC4IF: the only flags this model ever sets */
#define SR_FLAGS      (SR_UIF | 0x1eu)

#define EGR_UG        BIT(0)
#define EGR_CCxG(n)   BIT(1 + (n))
/* events with modelled behaviour: UG + CCxG for four channels */
#define EGR_EVENTS    (EGR_UG | 0x1eu)

/* field extraction for channel n (0..3) inside a CCMR word */
#define CCxS(c, n)    (((c) >> (((n) & 1) * 8 + 0)) & 3u)
#define OCxM(c, n)    (((c) >> (((n) & 1) * 8 + 4)) & 7u)

#define CCxE(n)       BIT((n) * 4)
#define CCxP(n)       BIT((n) * 4 + 1)

#define BDTR_MOE      BIT(15)

/* implemented TIM_OCxM values */
#define OC_MODE_FROZEN    0
#define OC_MODE_ACTIVE    1
#define OC_MODE_INACTIVE  2
#define OC_MODE_PWM1      6
#define OC_MODE_PWM2      7

static void stm32n6_tim_recompute_irq(Stm32n6TimState *s);
static void stm32n6_tim_schedule(Stm32n6TimState *s);

static bool stm32n6_tim_is_capture(Stm32n6TimState *s, int ch)
{
    return CCxS(s->ccmr[ch < 2 ? 0 : 1], ch) != 0;
}

static uint32_t stm32n6_tim_cnt_mask(Stm32n6TimState *s)
{
    return s->wide32 ? UINT32_MAX : 0xffffu;
}

/* counter period: counts 0..arr_active inclusive */
static uint64_t stm32n6_tim_period(Stm32n6TimState *s)
{
    return (uint64_t)s->arr_active + 1;
}

/* prescaler divider: one counter step per psc_active + 1 input ticks */
static uint64_t stm32n6_tim_divider(Stm32n6TimState *s)
{
    return (uint64_t)s->psc_active + 1;
}

/* input ticks (prescaler clock) elapsed between base_ns and now */
static uint64_t stm32n6_tim_elapsed_ticks(Stm32n6TimState *s, int64_t now)
{
    uint32_t clk = MAX(s->clk_hz, 1u);

    return muldiv64((uint64_t)(now - s->base_ns), clk, 1000000000ULL);
}

static uint64_t stm32n6_tim_ticks_to_ns(Stm32n6TimState *s, uint64_t ticks)
{
    uint32_t clk = MAX(s->clk_hz, 1u);

    return muldiv64(ticks, 1000000000ULL, clk);
}

/*
 * Exact counter value at `now` (floor division through the prescaler),
 * without delivering events.
 */
static uint32_t stm32n6_tim_get_cnt(Stm32n6TimState *s, int64_t now)
{
    uint64_t p = stm32n6_tim_period(s);
    uint64_t steps;

    if (!(s->cr1 & CR1_CEN)) {
        return s->base_cnt;
    }
    steps = (s->base_rem + stm32n6_tim_elapsed_ticks(s, now)) /
            stm32n6_tim_divider(s) % p;
    if (s->cr1 & CR1_DIR) {
        return (uint32_t)(((uint64_t)s->base_cnt + (p - steps)) % p);
    }
    return (uint32_t)(((uint64_t)s->base_cnt + steps) % p);
}

/*
 * Update event. Reloads the ARPE preload registers when enabled, sets
 * UIF unless UDIS, and implements URS: a software-sourced update (EGR.UG)
 * with URS set flags the event but never drives the interrupt line until
 * UIF is cleared. OPM stops the counter on counter-driven updates.
 */
static void stm32n6_tim_update_event(Stm32n6TimState *s, bool from_counter)
{
    if (s->cr1 & CR1_ARPE) {
        s->arr_active = s->arr & stm32n6_tim_cnt_mask(s);
        s->psc_active = s->psc & stm32n6_tim_cnt_mask(s);
        if (s->base_cnt > s->arr_active) {
            s->base_cnt = s->arr_active;
            s->last_eval_cnt = s->base_cnt;
            s->eval_inclusive = false;
        }
    }
    if (!(s->cr1 & CR1_UDIS)) {
        s->sr |= SR_UIF;
    }
    s->ui_suppress = !from_counter && (s->cr1 & CR1_URS);
    if (from_counter && (s->cr1 & CR1_OPM)) {
        s->cr1 &= ~CR1_CEN;
    }
}

/*
 * Capture/compare event on channel ch: a capture channel latches the
 * counter (once per flag: hardware does not overwrite an unread latch),
 * a compare channel raises CCxIF. The latch value is the counter at
 * evaluation time, not at the exact match tick (simplification).
 */
static void stm32n6_tim_cc_event(Stm32n6TimState *s, int ch, int64_t now)
{
    if (stm32n6_tim_is_capture(s, ch)) {
        if (!(s->sr & SR_CCxIF(ch))) {
            s->ccr[ch] = stm32n6_tim_get_cnt(s, now) &
                         stm32n6_tim_cnt_mask(s);
            s->sr |= SR_CCxIF(ch);
        }
    } else {
        s->sr |= SR_CCxIF(ch);
    }
}

/*
 * Set the channel flag if CCRx lies in the counter walk v0 -> v1
 * (monotone, direction implied by the order). `inclusive` allows a match
 * exactly at v0 (used once after the counter is repositioned, so a
 * re-visit of the parked value is not reported twice per cycle).
 * Only interrupt-capable matches are tracked: capture channels latch
 * on their TI input, channels with CCxIE clear are invisible to the
 * guest (no DMA modelled) and CCR > ARR never matches.
 */
static void stm32n6_tim_crossing_flags(Stm32n6TimState *s, int ch,
                                       int64_t now,
                                       uint32_t v0, uint32_t v1,
                                       bool inclusive)
{
    uint64_t ccr = s->ccr[ch] & stm32n6_tim_cnt_mask(s);
    bool hit;

    if (stm32n6_tim_is_capture(s, ch) ||
        !(s->dier & CCxIE(ch)) || ccr > s->arr_active) {
        return;
    }
    if (v0 <= v1) {             /* up walk */
        hit = inclusive ? (ccr >= v0 && ccr <= v1)
                        : (ccr > v0  && ccr <= v1);
    } else {                    /* down walk */
        hit = inclusive ? (ccr <= v0 && ccr >= v1)
                        : (ccr <  v0 && ccr >= v1);
    }
    if (hit) {
        stm32n6_tim_cc_event(s, ch, now);
    }
}

/*
 * Advance the lazy counter to `now`, delivering at most one update wrap
 * (the wrap boundary value is committed at its exact virtual time; the
 * caller reschedules and the next evaluation continues from there). All
 * register writes that can move the counter or its event set call this
 * first, so no crossing is ever skipped.
 */
static void stm32n6_tim_catch_up(Stm32n6TimState *s, int64_t now)
{
    int64_t entry_base_ns = s->base_ns;
    uint64_t p = stm32n6_tim_period(s);
    uint64_t d = stm32n6_tim_divider(s);
    uint64_t ticks, total, steps, wrap_steps, wrap_ticks;
    uint32_t boundary, new_cnt;
    int ch;

    if (!(s->cr1 & CR1_CEN) || now <= s->base_ns) {
        return;
    }

    ticks = stm32n6_tim_elapsed_ticks(s, now);
    total = (uint64_t)s->base_rem + ticks;
    steps = total / d;
    if (steps == 0) {
        return;
    }

    /*
     * counter steps until the next wrap transition, from base_cnt:
     * up:   ... ARR -> 0 wraps after (p - cnt) steps
     * down: ... 0 -> ARR wraps after (cnt + 1) steps
     */
    wrap_steps = (s->cr1 & CR1_DIR) ? (uint64_t)s->base_cnt + 1
                                    : p - s->base_cnt;

    if (steps >= wrap_steps) {
        boundary = (s->cr1 & CR1_DIR) ? 0 : s->arr_active;

        for (ch = 0; ch < s->channels && ch < STM32N6_TIM_CH_COUNT; ch++) {
            stm32n6_tim_crossing_flags(s, ch, now, s->last_eval_cnt,
                                       boundary, s->eval_inclusive);
        }
        wrap_ticks = wrap_steps * d;            /* input ticks at wrap */
        stm32n6_tim_update_event(s, true);

        s->base_ns = (int64_t)((uint64_t)now -
                               stm32n6_tim_ticks_to_ns(s, total - wrap_ticks));
        if (s->base_ns <= entry_base_ns) {
            /* clock too fast for nanosecond resolution: stay monotone */
            s->base_ns = entry_base_ns + 1;
        }
        /*
         * The wrap consumed the step reaching the boundary value: the
         * counter reloads to the other end (0 up / ARR down), exactly as
         * hardware latches CNT at the update event. Parking base_cnt at
         * boundary instead would make the next wrap arrive one step
         * later and storm UIF once per timer tick.
         */
        s->base_cnt = (s->cr1 & CR1_DIR) ? s->arr_active : 0;
        s->base_rem = 0;
        s->last_eval_cnt = s->base_cnt;
        s->eval_inclusive = true;

        stm32n6_tim_recompute_irq(s);
        stm32n6_tim_schedule(s);
        return;
    }

    new_cnt = (s->cr1 & CR1_DIR)
        ? (uint32_t)(((uint64_t)s->base_cnt + (p - steps)) % p)
        : (uint32_t)(((uint64_t)s->base_cnt + steps) % p);

    for (ch = 0; ch < s->channels && ch < STM32N6_TIM_CH_COUNT; ch++) {
        stm32n6_tim_crossing_flags(s, ch, now, s->last_eval_cnt,
                                   new_cnt, s->eval_inclusive);
    }

    s->base_rem = (uint32_t)(total % d);
    s->base_cnt = new_cnt;
    s->base_ns = now;
    s->last_eval_cnt = new_cnt;
    s->eval_inclusive = false;

    stm32n6_tim_recompute_irq(s);
    /* the caller reschedules (ARR/PSC may have just changed) */
}

/*
 * Output level: pure function of (CNT, CCRx, OC mode, CCER, MOE).
 * Disabled outputs and frozen/forced-mode outputs read low; PWM1 is
 * active while CNT < CCR, PWM2 while CNT >= CCR; active/inactive-on-
 * match are modelled level-wise as CNT == CCR (hardware latches the edge
 * until the next evaluation; at event granularity this is equivalent).
 */
static bool stm32n6_tim_out_level(Stm32n6TimState *s, int ch, uint32_t cnt)
{
    uint32_t mode = OCxM(s->ccmr[ch < 2 ? 0 : 1], ch);
    uint64_t ccr = s->ccr[ch] & stm32n6_tim_cnt_mask(s);
    bool active;

    if (!(s->ccer & CCxE(ch))) {
        return false;
    }
    if (s->advanced && !(s->bdtr & BDTR_MOE)) {
        return false;
    }

    switch (mode) {
    case OC_MODE_ACTIVE:
        active = (cnt == ccr);
        break;
    case OC_MODE_INACTIVE:
        active = (cnt != ccr);
        break;
    case OC_MODE_PWM1:
        active = (cnt < ccr);
        break;
    case OC_MODE_PWM2:
        active = (cnt >= ccr);
        break;
    default:
        active = false;
        break;
    }
    if (s->ccer & CCxP(ch)) {
        active = !active;
    }
    return active;
}

static void stm32n6_tim_emit_outputs(Stm32n6TimState *s)
{
    int ch;

    for (ch = 0; ch < STM32N6_TIM_CH_COUNT; ch++) {
        bool level = false;

        if (ch < s->channels) {
            level = stm32n6_tim_out_level(s, ch, s->base_cnt);
        }
        if (level != s->out_level[ch]) {
            s->out_level[ch] = level;
            qemu_set_irq(s->ch[ch], level);
        }
    }
}

/*
 * "irq" lines are level: asserted while (SR & DIER-masked active
 * sources) != 0. Advanced timers route UP (UIF/UIE) to line 1 and CC
 * (CCxIF/CCxIE) to line 3; non-advanced timers raise every source on
 * line 0. BRK and TRG_COM are never raised (no break, trigger or
 * commutation event is modelled). Also re-emits the channel output
 * levels, since every event evaluation ends here.
 */
static void stm32n6_tim_recompute_irq(Stm32n6TimState *s)
{
    bool up = (s->sr & SR_UIF) && (s->dier & DIER_UIE) && !s->ui_suppress;
    bool cc = false;
    int ch;

    for (ch = 0; ch < s->channels && ch < STM32N6_TIM_CH_COUNT; ch++) {
        if ((s->sr & SR_CCxIF(ch)) && (s->dier & CCxIE(ch))) {
            cc = true;
        }
    }

    if (s->advanced) {
        qemu_set_irq(s->irq[STM32N6_TIM_IRQ_UP], up);
        qemu_set_irq(s->irq[STM32N6_TIM_IRQ_CC], cc);
    } else {
        qemu_set_irq(s->irq[STM32N6_TIM_IRQ_BRK], up || cc);
    }

    stm32n6_tim_emit_outputs(s);
}

/*
 * Would this channel's "ch" level actually toggle with the present
 * configuration? (PWM mode, enabled output, MOE released on advanced
 * timers)
 */
static bool stm32n6_tim_live_ch(Stm32n6TimState *s, int ch)
{
    uint32_t mode = OCxM(s->ccmr[ch < 2 ? 0 : 1], ch);

    if (!(s->ccer & CCxE(ch)) ||
        (s->advanced && !(s->bdtr & BDTR_MOE))) {
        return false;
    }
    return mode == OC_MODE_PWM1 || mode == OC_MODE_PWM2;
}

/*
 * External capture input "ti"[n]: line n is the TI input of channel n
 * directly. A CCxP-selected polarity edge while the counter runs
 * latches CNT into CCRx via cc_event(); an edge arriving while the
 * previous latch is still unread is dropped (hardware would flag an
 * overrun; not modelled).
 */
static void stm32n6_tim_ti_irq(void *opaque, int n, int level)
{
    Stm32n6TimState *s = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    bool rising = level != 0;

    if (n >= s->channels || n >= STM32N6_TIM_CH_COUNT) {
        return;
    }
    if (s->ti_level[n] == rising) {
        return;
    }
    s->ti_level[n] = rising;
    if (!(s->cr1 & CR1_CEN) || !stm32n6_tim_is_capture(s, n)) {
        return;
    }
    if (rising != (bool)(s->ccer & CCxP(n))) {
        stm32n6_tim_cc_event(s, n, now);
        stm32n6_tim_recompute_irq(s);
    }
}

/*
 * Arm the virtual timer for the earliest future event that has an
 * observer: the next update wrap when UIE is set (or when a live-wired
 * PWM output needs the wrap edge), and the next compare tick of a
 * channel whose CCxIE is set or whose "ch" line is live-wired while
 * the level truly toggles (0 < CCR <= ARR). Deadlines that round below
 * 1 ns of virtual time are clamped to now + 1; with product clock
 * rates (a tick is never shorter than a nanosecond for sane clk-hz)
 * this is never observable.
 */
static void stm32n6_tim_schedule(Stm32n6TimState *s)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    int64_t when = -1;
    bool live_wrap = false;
    int ch;

    if (!(s->cr1 & CR1_CEN)) {
        timer_del(s->timer);
        return;
    }

    for (ch = 0; ch < s->channels && ch < STM32N6_TIM_CH_COUNT; ch++) {
        if ((s->live_outputs & BIT(ch)) &&
            !stm32n6_tim_is_capture(s, ch) && stm32n6_tim_live_ch(s, ch)) {
            live_wrap = true;
        }
    }

    if ((s->dier & DIER_UIE) || live_wrap) {
        uint64_t p = stm32n6_tim_period(s);
        uint64_t d = stm32n6_tim_divider(s);
        uint64_t wrap_steps = (s->cr1 & CR1_DIR) ? (uint64_t)s->base_cnt + 1
                                                 : p - s->base_cnt;
        int64_t t = now + (int64_t)stm32n6_tim_ticks_to_ns(
                              s, wrap_steps * d - s->base_rem);

        when = MAX(t, now + 1);
    }

    for (ch = 0; ch < s->channels && ch < STM32N6_TIM_CH_COUNT; ch++) {
        uint64_t p = stm32n6_tim_period(s);
        uint64_t d = stm32n6_tim_divider(s);
        uint64_t ccr = s->ccr[ch] & stm32n6_tim_cnt_mask(s);
        bool edge = ccr > 0 && ccr <= s->arr_active &&
                    !stm32n6_tim_is_capture(s, ch);
        bool irq_need = edge && (s->dier & CCxIE(ch));
        bool live_need = (s->live_outputs & BIT(ch)) && edge &&
                         stm32n6_tim_live_ch(s, ch);
        uint64_t steps;
        int64_t t;

        if (!irq_need && !live_need) {
            continue;
        }
        /* steps until CNT == CCR, excluding a match at the parked value */
        if (s->cr1 & CR1_DIR) {
            steps = (s->base_cnt >= ccr) ? s->base_cnt - ccr
                                         : p - (ccr - s->base_cnt);
        } else {
            steps = (ccr > s->base_cnt) ? ccr - s->base_cnt
                                        : p - (s->base_cnt - ccr);
        }
        if (steps == 0) {
            /* sitting on the match value: fire on the next cycle visit */
            steps = p;
        }
        t = now + (int64_t)stm32n6_tim_ticks_to_ns(
                      s, steps * d + d - s->base_rem);
        when = (when >= 0) ? MIN(when, MAX(t, now + 1)) : MAX(t, now + 1);
    }

    if (when < 0) {
        timer_del(s->timer);
    } else {
        timer_mod(s->timer, when);
    }
}

static void stm32n6_tim_tick(void *opaque)
{
    Stm32n6TimState *s = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    stm32n6_tim_catch_up(s, now);
    if (timer_pending(s->timer)) {
        /* the wrap path in catch_up() already rescheduled */
        return;
    }
    stm32n6_tim_schedule(s);
}

/*
 * Reserved/unknown offsets report a guest error once per offset (the
 * first occurrence), then stay quiet; reads return 0, writes are
 * ignored.
 */
static void stm32n6_tim_log_bad_offset(Stm32n6TimState *s, hwaddr offset,
                                       bool is_write)
{
    if (s->logged_offset == offset) {
        return;
    }
    s->logged_offset = offset;
    qemu_log_mask(LOG_GUEST_ERROR, "%s: bad %s offset 0x%" HWADDR_PRIx "\n",
                  __func__, is_write ? "write" : "read", offset);
}

static uint64_t stm32n6_tim_read(void *opaque, hwaddr offset, unsigned size)
{
    Stm32n6TimState *s = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    switch (offset) {
    case STM32N6_TIM_CR1:   return s->cr1;
    case STM32N6_TIM_CR2:   return s->cr2;
    case STM32N6_TIM_SMCR:  return s->smcr;
    case STM32N6_TIM_DIER:  return s->dier;
    case STM32N6_TIM_SR:
        stm32n6_tim_catch_up(s, now);
        return s->sr;
    case STM32N6_TIM_EGR:
        return 0;             /* event register reads as zero */
    case STM32N6_TIM_CCMR1: return s->ccmr[0];
    case STM32N6_TIM_CCMR2: return s->ccmr[1];
    case STM32N6_TIM_CCER:  return s->ccer;
    case STM32N6_TIM_CNT:
        stm32n6_tim_catch_up(s, now);
        return stm32n6_tim_get_cnt(s, now);
    case STM32N6_TIM_PSC:   return s->psc;
    case STM32N6_TIM_ARR:   return s->arr;
    case STM32N6_TIM_RCR:   return s->rcr;
    case STM32N6_TIM_CCR1:
    case STM32N6_TIM_CCR1 + 4:
    case STM32N6_TIM_CCR1 + 8:
    case STM32N6_TIM_CCR1 + 12:
        /*
         * compare channels read the register, capture channels read the
         * latch: both live in ccr[]
         */
        return s->ccr[(offset - STM32N6_TIM_CCR1) / 4];
    case STM32N6_TIM_BDTR:  return s->bdtr;
    case STM32N6_TIM_CCR5:  return s->ccr[4];
    case STM32N6_TIM_CCR6:  return s->ccr[5];
    case STM32N6_TIM_CCMR3: return s->ccmr[2];
    case STM32N6_TIM_DTR2:  return s->dtr2;
    case STM32N6_TIM_ECR:   return s->ecr;
    case STM32N6_TIM_TISEL: return s->tisel;
    case STM32N6_TIM_AF1:   return s->af1;
    case STM32N6_TIM_AF2:   return s->af2;
    case STM32N6_TIM_DCR:   return s->dcr;
    case STM32N6_TIM_DMAR:  return s->dmar;
    default:
        stm32n6_tim_log_bad_offset(s, offset, false);
        return 0;
    }
}

static void stm32n6_tim_write(void *opaque, hwaddr offset,
                              uint64_t val64, unsigned size)
{
    Stm32n6TimState *s = opaque;
    uint32_t value = (uint32_t)val64;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    switch (offset) {
    case STM32N6_TIM_CR1: {
        bool was_running = s->cr1 & CR1_CEN;

        stm32n6_tim_catch_up(s, now);
        if ((s->cr1 ^ value) & CR1_URS) {
            s->ui_suppress = false;
        }
        s->cr1 = value;
        if (!(value & CR1_ARPE)) {
            /* shadow tracks the preload register directly */
            s->arr_active = s->arr & stm32n6_tim_cnt_mask(s);
            s->psc_active = s->psc & stm32n6_tim_cnt_mask(s);
        }
        if (!was_running && (value & CR1_CEN)) {
            s->base_ns = now;
            s->base_rem = 0;
            s->last_eval_cnt = s->base_cnt;
            s->eval_inclusive = true;
        }
        stm32n6_tim_recompute_irq(s);
        stm32n6_tim_schedule(s);
        return;
    }
    case STM32N6_TIM_CR2:
        s->cr2 = value;
        return;
    case STM32N6_TIM_SMCR:
        s->smcr = value;
        return;
    case STM32N6_TIM_DIER:
        stm32n6_tim_catch_up(s, now);
        s->dier = value;
        stm32n6_tim_recompute_irq(s);
        stm32n6_tim_schedule(s);
        return;
    case STM32N6_TIM_SR:
        /* write-0-to-clear on the flag bits (F2-style, matches HAL) */
        if ((s->sr & SR_UIF) && !(value & SR_UIF)) {
            s->ui_suppress = false;
        }
        s->sr &= value & SR_FLAGS;
        stm32n6_tim_recompute_irq(s);
        return;
    case STM32N6_TIM_EGR: {
        int ch;

        value &= EGR_EVENTS;
        stm32n6_tim_catch_up(s, now);
        for (ch = 0; ch < s->channels && ch < STM32N6_TIM_CH_COUNT; ch++) {
            if (value & EGR_CCxG(ch)) {
                stm32n6_tim_cc_event(s, ch, now);
            }
        }
        if (value & EGR_UG) {
            stm32n6_tim_update_event(s, false);
            /* the counter restarts from zero */
            s->base_cnt = 0;
            s->base_rem = 0;
            s->base_ns = now;
            s->last_eval_cnt = 0;
            s->eval_inclusive = true;
        }
        stm32n6_tim_recompute_irq(s);
        stm32n6_tim_schedule(s);
        return;
    }
    case STM32N6_TIM_CCMR1:
    case STM32N6_TIM_CCMR2: {
        int idx = (offset == STM32N6_TIM_CCMR2) ? 1 : 0;

        stm32n6_tim_catch_up(s, now);
        s->ccmr[idx] = value;
        stm32n6_tim_recompute_irq(s);
        stm32n6_tim_schedule(s);
        return;
    }
    case STM32N6_TIM_CCER:
        stm32n6_tim_catch_up(s, now);
        s->ccer = value;
        stm32n6_tim_recompute_irq(s);
        stm32n6_tim_schedule(s);
        return;
    case STM32N6_TIM_CNT:
        stm32n6_tim_catch_up(s, now);
        s->base_cnt = value & stm32n6_tim_cnt_mask(s);
        if (s->base_cnt > s->arr_active) {
            s->base_cnt = s->arr_active;
        }
        s->base_rem = 0;
        s->base_ns = now;
        s->last_eval_cnt = s->base_cnt;
        s->eval_inclusive = true;
        stm32n6_tim_recompute_irq(s);
        stm32n6_tim_schedule(s);
        return;
    case STM32N6_TIM_PSC:
        stm32n6_tim_catch_up(s, now);
        s->psc = value & stm32n6_tim_cnt_mask(s);
        if (!(s->cr1 & CR1_ARPE)) {
            s->psc_active = s->psc;
        }
        stm32n6_tim_schedule(s);
        return;
    case STM32N6_TIM_ARR:
        stm32n6_tim_catch_up(s, now);
        s->arr = value & stm32n6_tim_cnt_mask(s);
        if (!(s->cr1 & CR1_ARPE)) {
            s->arr_active = s->arr;
            if (s->base_cnt > s->arr_active) {
                s->base_cnt = s->arr_active;
                s->last_eval_cnt = s->base_cnt;
                s->eval_inclusive = false;
            }
        }
        stm32n6_tim_schedule(s);
        return;
    case STM32N6_TIM_RCR:
        s->rcr = value;
        return;
    case STM32N6_TIM_CCR1:
    case STM32N6_TIM_CCR1 + 4:
    case STM32N6_TIM_CCR1 + 8:
    case STM32N6_TIM_CCR1 + 12: {
        int ch = (offset - STM32N6_TIM_CCR1) / 4;

        stm32n6_tim_catch_up(s, now);
        s->ccr[ch] = value & stm32n6_tim_cnt_mask(s);
        stm32n6_tim_recompute_irq(s);
        stm32n6_tim_schedule(s);
        return;
    }
    case STM32N6_TIM_BDTR:
        stm32n6_tim_catch_up(s, now);
        s->bdtr = value;
        stm32n6_tim_recompute_irq(s);
        stm32n6_tim_schedule(s);
        return;
    case STM32N6_TIM_CCR5:
        s->ccr[4] = value;
        return;
    case STM32N6_TIM_CCR6:
        s->ccr[5] = value;
        return;
    case STM32N6_TIM_CCMR3:
        s->ccmr[2] = value;
        return;
    case STM32N6_TIM_DTR2:
        s->dtr2 = value;
        return;
    case STM32N6_TIM_ECR:
        s->ecr = value;
        return;
    case STM32N6_TIM_TISEL:
        s->tisel = value;
        return;
    case STM32N6_TIM_AF1:
        s->af1 = value;
        return;
    case STM32N6_TIM_AF2:
        s->af2 = value;
        return;
    case STM32N6_TIM_DCR:
        s->dcr = value;
        return;
    case STM32N6_TIM_DMAR:
        s->dmar = value;
        return;
    default:
        stm32n6_tim_log_bad_offset(s, offset, true);
        return;
    }
}

static const MemoryRegionOps stm32n6_tim_ops = {
    .read = stm32n6_tim_read,
    .write = stm32n6_tim_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
        .unaligned = false,
    },
};

static void stm32n6_tim_reset_hold(Object *obj, ResetType type)
{
    Stm32n6TimState *s = STM32N6_TIM(obj);
    int i;

    timer_del(s->timer);

    s->cr1 = s->cr2 = s->smcr = s->dier = 0;
    s->sr = 0;
    s->ccmr[0] = s->ccmr[1] = s->ccmr[2] = 0;
    s->ccer = 0;
    s->psc = 0;
    s->arr = 0;
    s->rcr = 0;
    for (i = 0; i < 6; i++) {
        s->ccr[i] = 0;
    }
    s->bdtr = 0;
    s->dtr2 = s->ecr = s->tisel = s->af1 = s->af2 = 0;
    s->dcr = s->dmar = 0;

    s->arr_active = 0;
    s->psc_active = 0;
    s->base_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    s->base_cnt = 0;
    s->base_rem = 0;
    s->last_eval_cnt = 0;
    s->ui_suppress = false;
    s->eval_inclusive = false;
    s->logged_offset = UINT64_MAX;   /* sentinel: no bad offset logged yet */

    for (i = 0; i < STM32N6_TIM_IRQ_COUNT; i++) {
        qemu_set_irq(s->irq[i], 0);
    }
    for (i = 0; i < STM32N6_TIM_CH_COUNT; i++) {
        s->out_level[i] = false;
        qemu_set_irq(s->ch[i], 0);
    }
}

static const VMStateDescription vmstate_stm32n6_tim = {
    .name = TYPE_STM32N6_TIM,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (VMStateField[]) {
        VMSTATE_UINT32(cr1, Stm32n6TimState),
        VMSTATE_UINT32(cr2, Stm32n6TimState),
        VMSTATE_UINT32(smcr, Stm32n6TimState),
        VMSTATE_UINT32(dier, Stm32n6TimState),
        VMSTATE_UINT32(sr, Stm32n6TimState),
        VMSTATE_UINT32_ARRAY(ccmr, Stm32n6TimState, 3),
        VMSTATE_UINT32(ccer, Stm32n6TimState),
        VMSTATE_UINT32(psc, Stm32n6TimState),
        VMSTATE_UINT32(arr, Stm32n6TimState),
        VMSTATE_UINT32(rcr, Stm32n6TimState),
        VMSTATE_UINT32_ARRAY(ccr, Stm32n6TimState, 6),
        VMSTATE_UINT32(bdtr, Stm32n6TimState),
        VMSTATE_UINT32(dtr2, Stm32n6TimState),
        VMSTATE_UINT32(ecr, Stm32n6TimState),
        VMSTATE_UINT32(tisel, Stm32n6TimState),
        VMSTATE_UINT32(af1, Stm32n6TimState),
        VMSTATE_UINT32(af2, Stm32n6TimState),
        VMSTATE_UINT32(dcr, Stm32n6TimState),
        VMSTATE_UINT32(dmar, Stm32n6TimState),
        VMSTATE_UINT32(arr_active, Stm32n6TimState),
        VMSTATE_UINT32(psc_active, Stm32n6TimState),
        VMSTATE_INT64(base_ns, Stm32n6TimState),
        VMSTATE_UINT32(base_cnt, Stm32n6TimState),
        VMSTATE_UINT32(base_rem, Stm32n6TimState),
        VMSTATE_UINT32(last_eval_cnt, Stm32n6TimState),
        VMSTATE_BOOL(ui_suppress, Stm32n6TimState),
        VMSTATE_BOOL(eval_inclusive, Stm32n6TimState),
        VMSTATE_BOOL_ARRAY(out_level, Stm32n6TimState,
                           STM32N6_TIM_CH_COUNT),
        VMSTATE_BOOL_ARRAY(ti_level, Stm32n6TimState,
                           STM32N6_TIM_CH_COUNT),
        VMSTATE_UINT32(live_outputs, Stm32n6TimState),
        VMSTATE_TIMER_PTR(timer, Stm32n6TimState),
        VMSTATE_END_OF_LIST()
    }
};

static const Property stm32n6_tim_properties[] = {
    DEFINE_PROP_UINT8("channels", Stm32n6TimState, channels, 4),
    DEFINE_PROP_BOOL("wide32", Stm32n6TimState, wide32, false),
    DEFINE_PROP_BOOL("advanced", Stm32n6TimState, advanced, false),
    DEFINE_PROP_UINT32("clk-hz", Stm32n6TimState, clk_hz, 24000000),
    DEFINE_PROP_UINT32("live-outputs", Stm32n6TimState, live_outputs, 0),
};

static void stm32n6_tim_init(Object *obj)
{
    Stm32n6TimState *s = STM32N6_TIM(obj);

    memory_region_init_io(&s->mmio, obj, &stm32n6_tim_ops, s,
                          TYPE_STM32N6_TIM, STM32N6_TIM_MMIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mmio);
    qdev_init_gpio_out_named(DEVICE(obj), s->irq, STM32N6_TIM_IRQ_NAME,
                             STM32N6_TIM_IRQ_COUNT);
    qdev_init_gpio_out_named(DEVICE(obj), s->ch, STM32N6_TIM_CH_NAME,
                             STM32N6_TIM_CH_COUNT);
    qdev_init_gpio_in_named(DEVICE(obj), stm32n6_tim_ti_irq, "ti",
                            STM32N6_TIM_CH_COUNT);
}

static void stm32n6_tim_realize(DeviceState *dev, Error **errp)
{
    Stm32n6TimState *s = STM32N6_TIM(dev);

    s->channels = MIN(s->channels, (uint8_t)STM32N6_TIM_CH_COUNT);
    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, stm32n6_tim_tick, s);
}
static void stm32n6_tim_finalize(Object *obj)
{
    Stm32n6TimState *s = STM32N6_TIM(obj);

    if (s->timer) {
        timer_del(s->timer);
        timer_free(s->timer);
    }
}


static void stm32n6_tim_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->desc = "STM32N6 general-purpose / advanced-control timer";
    dc->vmsd = &vmstate_stm32n6_tim;
    dc->realize = stm32n6_tim_realize;
    device_class_set_props(dc, stm32n6_tim_properties);
    rc->phases.hold = stm32n6_tim_reset_hold;
}

static const TypeInfo stm32n6_tim_info = {
    .name = TYPE_STM32N6_TIM,
    .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(Stm32n6TimState),
        .instance_init = stm32n6_tim_init,
        .instance_finalize = stm32n6_tim_finalize,
        .class_init = stm32n6_tim_class_init,
};

static void stm32n6_tim_register_types(void)
{
    type_register_static(&stm32n6_tim_info);
}

type_init(stm32n6_tim_register_types)
