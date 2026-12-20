/*
 * STM32N6 LPTIM (low-power timer)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Model of the STM32N6 LPTIM IP (LPTIM1..LPTIM5 share this block).
 * Register offsets and bit positions follow LPTIM_TypeDef and the
 * LPTIM_*_Pos macros in the ST CMSIS device header stm32n657xx.h.
 *
 * Counting model
 * --------------
 * The 16-bit up-counter is derived lazily from QEMU_CLOCK_VIRTUAL:
 * base_ns / base_cnt record the counter value at a reference instant and
 * CNT reads compute floor(elapsed_ticks) modulo (ARR + 1). The counter
 * ticks at clk-hz divided by the CFGR.PRESC prescaler (/1../128).
 *
 * Counting is armed by CR.SNGSTRT (single: stops at the ARR match) or
 * CR.CNTSTRT (continuous: wraps at ARR); CR.ENABLE gates the block.
 * A QEMUTimer is armed to the next ARRM / CC1 event only while that
 * event can raise an interrupt (or wake in single mode), so idle
 * continuous counting with no interrupts enabled never schedules work.
 *
 * Documented simplifications
 * --------------------------
 *  - CKSEL / COUNTMODE (external clock and counter clock), ENC (encoder
 *    mode) and TRIGSEL / TRIGEN (triggered start) are not modelled: the
 *    counter still runs from clk-hz; each unsupported configuration is
 *    logged once (LOG_GUEST_ERROR).
 *  - WAVE / WAVPOL drive no output pin: this device has no channel
 *    output, only the "irq" line. Logged once.
 *  - The repetition counter does not gate events: an RCR write sets
 *    ISR.REPOK immediately and the gap is logged once. ARROK / CMP1OK /
 *    REPOK / DIEROK acknowledge their register writes immediately
 *    (synchronous model, like the XSPI TCF shortcut).
 *  - CR.RSTARE (reset-after-read) is accepted and ignored.
 *  - The "no CC1 event in the tick that matches ARR" quirk appears as
 *    CCR1 >= ARR never producing a compare event (the counter never
 *    passes CCR1 before the ARR tick).
 *  - Interrupts set flags and drive the level IRQ line; the DMA request
 *    enables (CC1DE / UEDE / CC2DE) are stored but produce no requests.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "qemu/host-utils.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/registerfields.h"
#include "migration/vmstate.h"
#include "hw/timer/stm32n6_lptim.h"

/*
 * Bit fields, positions from the LPTIM_*_Pos macros in stm32n657xx.h.
 * The CMSIS LPTIM bit map has no SINC/CMEN/DMEN/CONT/UPDEN fields; the
 * STM32N6 IP uses ENABLE + SNGSTRT/CNTSTRT for the run modes instead.
 */
FIELD(LPTIM_ISR, CC1IF, 0, 1);
FIELD(LPTIM_ISR, ARRM, 1, 1);
FIELD(LPTIM_ISR, EXTTRIG, 2, 1);
FIELD(LPTIM_ISR, CMP1OK, 3, 1);
FIELD(LPTIM_ISR, ARROK, 4, 1);
FIELD(LPTIM_ISR, UP, 5, 1);
FIELD(LPTIM_ISR, DOWN, 6, 1);
FIELD(LPTIM_ISR, UE, 7, 1);
FIELD(LPTIM_ISR, REPOK, 8, 1);
FIELD(LPTIM_ISR, CC2IF, 9, 1);
FIELD(LPTIM_ISR, CC1OF, 12, 1);
FIELD(LPTIM_ISR, CC2OF, 13, 1);
FIELD(LPTIM_ISR, CMP2OK, 19, 1);
FIELD(LPTIM_ISR, DIEROK, 24, 1);

FIELD(LPTIM_DIER, CC1IE, 0, 1);
FIELD(LPTIM_DIER, ARRMIE, 1, 1);
FIELD(LPTIM_DIER, EXTTRIGIE, 2, 1);
FIELD(LPTIM_DIER, CMP1OKIE, 3, 1);
FIELD(LPTIM_DIER, ARROKIE, 4, 1);
FIELD(LPTIM_DIER, UPIE, 5, 1);
FIELD(LPTIM_DIER, DOWNIE, 6, 1);
FIELD(LPTIM_DIER, UEIE, 7, 1);
FIELD(LPTIM_DIER, REPOKIE, 8, 1);
FIELD(LPTIM_DIER, CC2IE, 9, 1);
FIELD(LPTIM_DIER, CC1OIE, 12, 1);
FIELD(LPTIM_DIER, CC2OIE, 13, 1);
FIELD(LPTIM_DIER, CC1DE, 16, 1);
FIELD(LPTIM_DIER, CMP2OKIE, 19, 1);
FIELD(LPTIM_DIER, UEDE, 23, 1);
FIELD(LPTIM_DIER, CC2DE, 25, 1);
FIELD(LPTIM_DIER, DIEROKIE, 26, 1);

FIELD(LPTIM_CFGR, CKSEL, 0, 1);
FIELD(LPTIM_CFGR, CKPOL, 1, 2);
FIELD(LPTIM_CFGR, CKFLT, 3, 2);
FIELD(LPTIM_CFGR, TRGFLT, 6, 2);
FIELD(LPTIM_CFGR, PRESC, 9, 3);
FIELD(LPTIM_CFGR, TRIGSEL, 13, 3);
FIELD(LPTIM_CFGR, TRIGEN, 17, 2);
FIELD(LPTIM_CFGR, TIMOUT, 19, 1);
FIELD(LPTIM_CFGR, WAVE, 20, 1);
FIELD(LPTIM_CFGR, WAVPOL, 21, 1);
FIELD(LPTIM_CFGR, PRELOAD, 22, 1);
FIELD(LPTIM_CFGR, COUNTMODE, 23, 1);
FIELD(LPTIM_CFGR, ENC, 24, 1);

FIELD(LPTIM_CR, ENABLE, 0, 1);
FIELD(LPTIM_CR, SNGSTRT, 1, 1);
FIELD(LPTIM_CR, CNTSTRT, 2, 1);
FIELD(LPTIM_CR, COUNTRST, 3, 1);
FIELD(LPTIM_CR, RSTARE, 4, 1);

FIELD(LPTIM_CCR1, CCR1, 0, 16);
FIELD(LPTIM_ARR, ARR, 0, 16);
FIELD(LPTIM_CNT, CNT, 0, 16);
FIELD(LPTIM_RCR, REP, 0, 8);

/* Write-1-to-clear mask for ICR (mirror of the ISR flags above). */
#define LPTIM_ISR_ALL (R_LPTIM_ISR_CC1IF_MASK | R_LPTIM_ISR_ARRM_MASK | \
                       R_LPTIM_ISR_EXTTRIG_MASK | R_LPTIM_ISR_CMP1OK_MASK | \
                       R_LPTIM_ISR_ARROK_MASK | R_LPTIM_ISR_UP_MASK | \
                       R_LPTIM_ISR_DOWN_MASK | R_LPTIM_ISR_UE_MASK | \
                       R_LPTIM_ISR_REPOK_MASK | R_LPTIM_ISR_CC2IF_MASK | \
                       R_LPTIM_ISR_CC1OF_MASK | R_LPTIM_ISR_CC2OF_MASK | \
                       R_LPTIM_ISR_CMP2OK_MASK | R_LPTIM_ISR_DIEROK_MASK)

/* DIER: the enable bits that drive the IRQ line (DE bits are DMA). */
#define LPTIM_DIER_IRQ_MASK (R_LPTIM_DIER_CC1IE_MASK | \
                             R_LPTIM_DIER_ARRMIE_MASK | \
                             R_LPTIM_DIER_EXTTRIGIE_MASK | \
                             R_LPTIM_DIER_CMP1OKIE_MASK | \
                             R_LPTIM_DIER_ARROKIE_MASK | \
                             R_LPTIM_DIER_UPIE_MASK | \
                             R_LPTIM_DIER_DOWNIE_MASK | \
                             R_LPTIM_DIER_UEIE_MASK | \
                             R_LPTIM_DIER_REPOKIE_MASK | \
                             R_LPTIM_DIER_CC2IE_MASK | \
                             R_LPTIM_DIER_CC1OIE_MASK | \
                             R_LPTIM_DIER_CC2OIE_MASK | \
                             R_LPTIM_DIER_CMP2OKIE_MASK | \
                             R_LPTIM_DIER_DIEROKIE_MASK)

#define LPTIM_COUNTER_MASK 0xFFFFU

static bool stm32n6_lptim_is_enabled(Stm32n6LptimState *s)
{
    return FIELD_EX32(s->cr, LPTIM_CR, ENABLE) != 0;
}

/*
 * CFGR.PRESC divider: 0b000 -> /1 .. 0b110 -> /64, 0b111 -> /128
 * (classic LPTIM prescaler table; 0b111 is /128, not /256).
 */
static uint64_t stm32n6_lptim_prescaler(Stm32n6LptimState *s)
{
    uint64_t p = FIELD_EX32(s->cfgr, LPTIM_CFGR, PRESC);

    return p == 7 ? 128 : (1u << p);
}

/* Counter ticks elapsed between two virtual-clock instants. */
static uint64_t stm32n6_lptim_ticks_between(Stm32n6LptimState *s,
                                            int64_t from_ns, int64_t to_ns)
{
    int64_t elapsed = to_ns - from_ns;

    if (elapsed <= 0 || s->clk_hz == 0) {
        return 0;
    }
    return muldiv64((uint64_t)elapsed, s->clk_hz, 1000000000ULL);
}

static uint32_t stm32n6_lptim_period(Stm32n6LptimState *s)
{
    return s->arr + 1;    /* counts 0..ARR inclusive: period is ARR + 1 */
}

/* Current counter value (materialises nothing). */
static uint32_t stm32n6_lptim_cur_cnt(Stm32n6LptimState *s, int64_t now)
{
    uint64_t cur;

    if (!s->counting) {
        return s->frozen_cnt & LPTIM_COUNTER_MASK;
    }
    cur = s->base_cnt +
          stm32n6_lptim_ticks_between(s, s->base_ns, now) /
          stm32n6_lptim_prescaler(s);
    return (uint32_t)(cur % stm32n6_lptim_period(s));
}

/*
 * Fold elapsed ticks into (frozen_cnt, counting): after a freeze the
 * counter reads frozen_cnt and time no longer advances it.
 */
static bool stm32n6_lptim_freeze(Stm32n6LptimState *s, int64_t now)
{
    bool was_counting = s->counting;

    if (s->counting) {
        s->frozen_cnt = stm32n6_lptim_cur_cnt(s, now);
        s->counting = false;
    }
    return was_counting;
}

/* Keep a frozen counter value inside the current ARR window. */
static void stm32n6_lptim_clamp_frozen(Stm32n6LptimState *s)
{
    if (s->frozen_cnt > s->arr) {
        s->frozen_cnt = s->arr;
    }
}

/* (Re)start counting from the current counter value at time now. */
static void stm32n6_lptim_resume(Stm32n6LptimState *s, int64_t now)
{
    s->base_ns = now;
    s->base_cnt = s->frozen_cnt;
    s->counting = true;
}

static void stm32n6_lptim_update_irq(Stm32n6LptimState *s)
{
    qemu_set_irq(s->irq, (s->isr & s->dier & LPTIM_DIER_IRQ_MASK) != 0);
}

static void stm32n6_lptim_schedule(Stm32n6LptimState *s);

/*
 * Lazy counter bookkeeping:
 *   cur = s->base_cnt + (virtual ns since s->base_ns) / ticks_per_cnt
 * is a running counter-coordinate ("A-frame"); the CNT value is
 * cur % period. ARR matches happen on the tick where CNT == ARR,
 * compare events where CNT == CCR1, so both grids are congruences on
 * the A-frame. Deadlines are A-frame ticks; time_from_a() converts.
 * The counter is rebased onto each fired event: the frame origin
 * slides forward by a multiple of period, so every pending A-frame
 * deadline (a congruence class mod period) stays valid across the
 * shift and CNT == cur % period keeps holding.
 */
static int64_t stm32n6_lptim_time_from_a(Stm32n6LptimState *s, uint64_t a)
{
    uint64_t presc = stm32n6_lptim_prescaler(s);
    uint64_t delta = (a > s->base_cnt) ? a - s->base_cnt : 0;

    return s->base_ns + muldiv64(delta * presc, 1000000000ULL, s->clk_hz);
}

static void stm32n6_lptim_tick(void *opaque)
{
    Stm32n6LptimState *s = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    uint64_t period = stm32n6_lptim_period(s);
    uint64_t cur;
    uint64_t ev;
    bool arrm_due;
    bool cc1_due;

    if (!stm32n6_lptim_is_enabled(s) || !s->counting || s->clk_hz == 0) {
        return;
    }

    cur = s->base_cnt + stm32n6_lptim_ticks_between(s, s->base_ns, now)
                          / stm32n6_lptim_prescaler(s);
    /*
     * The deadline time (not the floored counter value) is what the
     * timer was armed with: ns-per-tick truncation can make cur lag
     * one tick behind its deadline at the exact wake instant, and a
     * cur-based due-test would misfire the wake as spurious.
     */
    arrm_due = stm32n6_lptim_time_from_a(s, s->arrm_deadline) <= now;
    cc1_due = s->cc1_armed &&
              stm32n6_lptim_time_from_a(s, s->cc1_deadline) <= now;

    /*
     * CCR1 < ARR whenever CC1 is armed, so both grids never coincide
     * on one tick. An overdue ARR (its flag is observable by polling
     * even with ARRMIE off) always fires first; a compare tick that
     * is still ahead of it is deferred one wake via cc1_pending.
     * (CCR1 >= ARR never fires: the counter never passes CCR1 -- the
     * stub of the "no compare event in the ARR tick" quirk.)
     */
    if (arrm_due) {
        /* ARR match (+ UP): the counter reaches ARR on this tick. */
        s->isr |= R_LPTIM_ISR_ARRM_MASK | R_LPTIM_ISR_UP_MASK;
        if (!s->continuous) {
            /* Single mode: counting stops, CNT frozen at ARR. */
            s->frozen_cnt = s->arr;
            s->counting = false;
        }
        ev = s->arrm_deadline;
        s->cc1_pending = s->counting && cc1_due
                         && s->cc1_deadline > ev;
    } else if (cc1_due) {
        s->isr |= R_LPTIM_ISR_CC1IF_MASK;
        s->cc1_armed = false;
        ev = s->cc1_deadline;
    } else {
        ev = cur;   /* spurious wake: just rebase */
    }

    /*
     * Rebase onto the event tick: the frame slides forward by
     * ev - (ev % period), a multiple of period, so every pending
     * deadline (each a congruence class mod period) keeps pointing
     * at its next occurrence and CNT == cur % period still holds.
     */
    if (ev > 0) {
        uint64_t shift = ev - ev % period;

        s->base_ns = stm32n6_lptim_time_from_a(s, ev);
        s->base_cnt = ev % period;
        s->arrm_deadline = (s->arrm_deadline > shift)
                               ? s->arrm_deadline - shift : 0;
        if (s->cc1_armed) {
            s->cc1_deadline = (s->cc1_deadline > shift)
                                  ? s->cc1_deadline - shift : 0;
        }
    }
    stm32n6_lptim_update_irq(s);
    stm32n6_lptim_schedule(s);
}

/*
 * Arm the wake-up timer for the next event the guest can observe:
 * ARRM (whenever it can signal, and always in single mode so the
 * counter stops) and CC1 (when CC1IE is set, CC1IF is clear and
 * CCR1 < ARR). Events that cannot raise an interrupt are not
 * scheduled at all; the CNT read is self-service.
 *
 * A compare whose pass tick the counter has already crossed (the
 * usual enable-after-start ordering, and the state right after a
 * fire) aims at the next cycle: the line re-asserts one period after
 * the fire when the guest clears the flag immediately, matching the
 * hardware's per-cycle re-fire.
 */
static void stm32n6_lptim_schedule(Stm32n6LptimState *s)
{
    uint64_t period = stm32n6_lptim_period(s);
    uint64_t cur;
    uint64_t curcnt;
    uint64_t cycle;              /* A-frame tick where CNT is 0 */
    uint64_t wake;
    bool arrm_armed = false;
    bool keep_cc1;

    s->cc1_armed = false;
    keep_cc1 = s->cc1_pending;
    s->cc1_pending = false;
    if (!stm32n6_lptim_is_enabled(s) || !s->counting || s->clk_hz == 0) {
        timer_del(s->timer);
        return;
    }

    cur = s->base_cnt + stm32n6_lptim_ticks_between(s, s->base_ns,
                qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL))
                          / stm32n6_lptim_prescaler(s);
    curcnt = cur % period;
    cycle = cur - curcnt;

    /*
     * CNT == cur mod period, so the tick where CNT reaches v is
     * cycle + v. ARR tick strictly in the future covers re-arm right
     * after a fire and a pending, unacknowledged ARRM the same way.
     */
    s->arrm_deadline = cycle + s->arr;
    if (s->arrm_deadline <= cur) {
        s->arrm_deadline += period;
    }
    if (!s->continuous || (s->dier & R_LPTIM_DIER_ARRMIE_MASK)) {
        arrm_armed = true;
    }

    if (s->dier & R_LPTIM_DIER_CC1IE_MASK) {
        if (!(s->isr & R_LPTIM_ISR_CC1IF_MASK) && s->ccr1 < s->arr) {
            if (keep_cc1 && s->cc1_deadline >= cur) {
                /* Compare tick deferred behind a same-wake ARR fire. */
                s->cc1_armed = true;
            } else {
                uint64_t pass = cycle + s->ccr1;
                s->cc1_deadline = (curcnt < s->ccr1) ? pass
                                                      : pass + period;
                s->cc1_armed = true;
            }
        }
    }

    if (!arrm_armed && !s->cc1_armed) {
        timer_del(s->timer);
        return;
    }
    wake = s->arrm_deadline;
    if (s->cc1_armed && (!arrm_armed || s->cc1_deadline < wake)) {
        wake = s->cc1_deadline;
    }
    /*
     * icount quantum > 1 LPTIM tick ns can wake us early; re-arming at
     * the same timestamp would livelock the virtual timer loop.
     */
    timer_mod(s->timer,
              MAX(stm32n6_lptim_time_from_a(s, wake),
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 1));
}

/* One-shot LOG_GUEST_ERROR notes for configurations we do not model. */
static void stm32n6_lptim_log_unimp(Stm32n6LptimState *s, uint32_t cfgr)
{
    if (FIELD_EX32(cfgr, LPTIM_CFGR, WAVE)) {
        if (!s->unimp_wave_logged) {
            s->unimp_wave_logged = true;
            qemu_log_mask(LOG_GUEST_ERROR, "%s: WAVE mode not modelled "
                          "(no output pin), counting continues from "
                          "clk-hz\n", __func__);
        }
    }
    if (FIELD_EX32(cfgr, LPTIM_CFGR, CKSEL)
            || FIELD_EX32(cfgr, LPTIM_CFGR, COUNTMODE)
            || FIELD_EX32(cfgr, LPTIM_CFGR, ENC)) {
        if (!s->unimp_clk_logged) {
            s->unimp_clk_logged = true;
            qemu_log_mask(LOG_GUEST_ERROR, "%s: CKSEL/COUNTMODE/ENC not "
                          "modelled, counting continues from clk-hz\n",
                          __func__);
        }
    }
    if (FIELD_EX32(cfgr, LPTIM_CFGR, TRIGEN)
            || FIELD_EX32(cfgr, LPTIM_CFGR, TRIGSEL)) {
        if (!s->unimp_trig_logged) {
            s->unimp_trig_logged = true;
            qemu_log_mask(LOG_GUEST_ERROR, "%s: TRIGSEL/TRIGEN not "
                          "modelled, counting continues from clk-hz\n",
                          __func__);
        }
    }
}

static void stm32n6_lptim_write(void *opaque, hwaddr addr, uint64_t value64,
                                unsigned size)
{
    Stm32n6LptimState *s = opaque;
    uint32_t value = (uint32_t)value64;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    switch (addr) {
    case STM32N6_LPTIM_ISR:
        /* Read-only status: writes have no effect. */
        return;
    case STM32N6_LPTIM_ICR:
        /* Write-1-to-clear of the flags. */
        s->isr &= ~(value & LPTIM_ISR_ALL);
        stm32n6_lptim_update_irq(s);
        stm32n6_lptim_schedule(s);
        return;
    case STM32N6_LPTIM_DIER:
        s->dier = value;
        /* Synchronous model: the DIER update acknowledges immediately. */
        s->isr |= R_LPTIM_ISR_DIEROK_MASK;
        stm32n6_lptim_update_irq(s);
        stm32n6_lptim_schedule(s);
        return;
    case STM32N6_LPTIM_CFGR:
        stm32n6_lptim_log_unimp(s, value);
        {
            bool was_counting = stm32n6_lptim_freeze(s, now);

            s->cfgr = value;
            stm32n6_lptim_clamp_frozen(s);
            if (was_counting) {
                stm32n6_lptim_resume(s, now);
            }
        }
        stm32n6_lptim_schedule(s);
        return;
    case STM32N6_LPTIM_CR: {
        bool was_enabled = stm32n6_lptim_is_enabled(s);
        bool was_counting = stm32n6_lptim_freeze(s, now);

        if (!was_enabled && FIELD_EX32(value, LPTIM_CR, ENABLE)) {
            /* Synchronous model: the update event is immediate. */
            s->isr |= R_LPTIM_ISR_UE_MASK;
        }
        if (!FIELD_EX32(value, LPTIM_CR, ENABLE)) {
            s->counting = false;
        }
        s->cr = value & R_LPTIM_CR_ENABLE_MASK;   /* strt/rst self-clear */
        if (was_enabled && FIELD_EX32(value, LPTIM_CR, COUNTRST)) {
            s->frozen_cnt = 0;
        }
        if (stm32n6_lptim_is_enabled(s)) {
            if (FIELD_EX32(value, LPTIM_CR, SNGSTRT)) {
                s->continuous = false;
                stm32n6_lptim_resume(s, now);
            } else if (FIELD_EX32(value, LPTIM_CR, CNTSTRT)) {
                s->continuous = true;
                stm32n6_lptim_resume(s, now);
            } else if (was_counting) {
                stm32n6_lptim_resume(s, now);
            }
        }
        stm32n6_lptim_update_irq(s);
        stm32n6_lptim_schedule(s);
        return;
    }
    case STM32N6_LPTIM_CCR1:
        /* Store; the compare-ready flag acknowledges immediately. */
        s->ccr1 = FIELD_DP32(0, LPTIM_CCR1, CCR1, value);
        s->isr |= R_LPTIM_ISR_CMP1OK_MASK;
        stm32n6_lptim_update_irq(s);
        stm32n6_lptim_schedule(s);
        return;
    case STM32N6_LPTIM_ARR:
        {
            bool was_counting = stm32n6_lptim_freeze(s, now);

            s->arr = FIELD_DP32(0, LPTIM_ARR, ARR, value);
            stm32n6_lptim_clamp_frozen(s);
            if (was_counting) {
                stm32n6_lptim_resume(s, now);
            }
        }
        s->isr |= R_LPTIM_ISR_ARROK_MASK;
        stm32n6_lptim_update_irq(s);
        stm32n6_lptim_schedule(s);
        return;
    case STM32N6_LPTIM_CNT:
        if (!stm32n6_lptim_is_enabled(s)) {
            qemu_log_mask(LOG_GUEST_ERROR, "%s: CNT write while "
                          "disabled\n", __func__);
            return;
        }
        if (s->counting) {
            /* CNT is only writable while counting is not active. */
            return;
        }
        s->frozen_cnt = FIELD_DP32(0, LPTIM_CNT, CNT, value);
        stm32n6_lptim_clamp_frozen(s);
        return;
    case STM32N6_LPTIM_CFGR2:
        s->cfgr2 = value;
        return;
    case STM32N6_LPTIM_RCR:
        s->rcr = FIELD_DP32(0, LPTIM_RCR, REP, value);
        s->isr |= R_LPTIM_ISR_REPOK_MASK;
        if (!s->unimp_rep_logged) {
            s->unimp_rep_logged = true;
            qemu_log_mask(LOG_GUEST_ERROR, "%s: RCR stored, repetition "
                          "event counting not modelled (REPOK set "
                          "immediately)\n", __func__);
        }
        stm32n6_lptim_update_irq(s);
        return;
    case STM32N6_LPTIM_CCMR1:
        s->ccmr1 = value;
        return;
    case STM32N6_LPTIM_CCR2:
        s->ccr2 = value;
        return;
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "%s: bad write at 0x%"
                      HWADDR_PRIx "\n", __func__, addr);
        return;
    }
}

static uint64_t stm32n6_lptim_read(void *opaque, hwaddr addr, unsigned size)
{
    Stm32n6LptimState *s = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    switch (addr) {
    case STM32N6_LPTIM_ISR:
        return s->isr;
    case STM32N6_LPTIM_ICR:
        return 0;
    case STM32N6_LPTIM_DIER:
        return s->dier;
    case STM32N6_LPTIM_CFGR:
        return s->cfgr;
    case STM32N6_LPTIM_CR:
        return s->cr;   /* SNGSTRT/CNTSTRT/COUNTRST/RSTARE read as 0 */
    case STM32N6_LPTIM_CCR1:
        return s->ccr1;
    case STM32N6_LPTIM_ARR:
        return s->arr;
    case STM32N6_LPTIM_CNT:
        if (!stm32n6_lptim_is_enabled(s)) {
            return 0;
        }
        return stm32n6_lptim_cur_cnt(s, now);
    case STM32N6_LPTIM_CFGR2:
        return s->cfgr2;
    case STM32N6_LPTIM_RCR:
        return s->rcr;
    case STM32N6_LPTIM_CCMR1:
        return s->ccmr1;
    case STM32N6_LPTIM_CCR2:
        return s->ccr2;
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "%s: bad read at 0x%"
                      HWADDR_PRIx "\n", __func__, addr);
        return 0;
    }
}

static const MemoryRegionOps stm32n6_lptim_ops = {
    .read = stm32n6_lptim_read,
    .write = stm32n6_lptim_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = {
        .min_access_size = 4,
        .max_access_size = 4,
        .unaligned = false,
    },
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
        .unaligned = false,
    },
};

static void stm32n6_lptim_reset_hold(Object *obj, ResetType type)
{
    Stm32n6LptimState *s = STM32N6_LPTIM(obj);

    timer_del(s->timer);
    s->isr = 0;
    s->dier = 0;
    s->cfgr = 0;
    s->cr = 0;
    s->ccr1 = 0;
    s->arr = 0;
    s->cfgr2 = 0;
    s->rcr = 0;
    s->ccmr1 = 0;
    s->ccr2 = 0;
    s->base_ns = 0;
    s->base_cnt = 0;
    s->frozen_cnt = 0;
    s->counting = false;
    s->continuous = false;
    s->arrm_deadline = 0;
    s->cc1_deadline = 0;
    s->cc1_armed = false;
    s->cc1_pending = false;
    qemu_set_irq(s->irq, false);
    /* The one-shot unimplemented-configuration notes survive reset. */
}

static int stm32n6_lptim_pre_save(void *opaque)
{
    Stm32n6LptimState *s = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    bool was_counting;

    timer_del(s->timer);
    was_counting = stm32n6_lptim_freeze(s, now);
    if (was_counting) {
        /* Preserve the running state; post_load re-arms from this frame. */
        s->base_cnt = s->frozen_cnt;
        s->base_ns = now;
        s->counting = true;
    }
    return 0;
}

static int stm32n6_lptim_post_load(void *opaque, int version_id)
{
    Stm32n6LptimState *s = opaque;

    stm32n6_lptim_update_irq(s);
    stm32n6_lptim_schedule(s);
    return 0;
}

static const VMStateDescription vmstate_stm32n6_lptim = {
    .name = TYPE_STM32N6_LPTIM,
    .version_id = 1,
    .minimum_version_id = 1,
    .pre_save = stm32n6_lptim_pre_save,
    .post_load = stm32n6_lptim_post_load,
    .fields = (VMStateField[]) {
        VMSTATE_UINT32(isr, Stm32n6LptimState),
        VMSTATE_UINT32(dier, Stm32n6LptimState),
        VMSTATE_UINT32(cfgr, Stm32n6LptimState),
        VMSTATE_UINT32(cr, Stm32n6LptimState),
        VMSTATE_UINT32(ccr1, Stm32n6LptimState),
        VMSTATE_UINT32(arr, Stm32n6LptimState),
        VMSTATE_UINT32(cfgr2, Stm32n6LptimState),
        VMSTATE_UINT32(rcr, Stm32n6LptimState),
        VMSTATE_UINT32(ccmr1, Stm32n6LptimState),
        VMSTATE_UINT32(ccr2, Stm32n6LptimState),
        VMSTATE_INT64(base_ns, Stm32n6LptimState),
        VMSTATE_UINT32(base_cnt, Stm32n6LptimState),
        VMSTATE_UINT32(frozen_cnt, Stm32n6LptimState),
        /*
         * The timer and its deadline bookkeeping are deliberately not
         * migrated: pre_save freezes the counter and post_load re-arms
         * the QEMUTimer from the restored lazy state.
         */
        VMSTATE_BOOL(counting, Stm32n6LptimState),
        VMSTATE_BOOL(continuous, Stm32n6LptimState),
        VMSTATE_END_OF_LIST()
    }
};

static const Property stm32n6_lptim_properties[] = {
    DEFINE_PROP_UINT32("clk-hz", Stm32n6LptimState, clk_hz, 32768),
};

static void stm32n6_lptim_finalize(Object *obj)
{
    Stm32n6LptimState *s = STM32N6_LPTIM(obj);

    if (s->timer) {
        timer_del(s->timer);
        timer_free(s->timer);
    }
}

static void stm32n6_lptim_init(Object *obj)
{
    Stm32n6LptimState *s = STM32N6_LPTIM(obj);

    memory_region_init_io(&s->mmio, obj, &stm32n6_lptim_ops, s,
                          TYPE_STM32N6_LPTIM, STM32N6_LPTIM_MMIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mmio);
    qdev_init_gpio_out_named(DEVICE(obj), &s->irq, STM32N6_LPTIM_IRQ_NAME,
                             1);
    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, stm32n6_lptim_tick, s);
}

static void stm32n6_lptim_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->desc = "STM32N6 LPTIM (low-power timer)";
    device_class_set_props(dc, stm32n6_lptim_properties);
    dc->vmsd = &vmstate_stm32n6_lptim;
    rc->phases.hold = stm32n6_lptim_reset_hold;
}

static const TypeInfo stm32n6_lptim_info = {
    .name = TYPE_STM32N6_LPTIM,
    .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(Stm32n6LptimState),
        .instance_init = stm32n6_lptim_init,
        .instance_finalize = stm32n6_lptim_finalize,
        .class_init = stm32n6_lptim_class_init,

};

static void stm32n6_lptim_register_types(void)
{
    type_register_static(&stm32n6_lptim_info);
}

type_init(stm32n6_lptim_register_types)
