/*
 * STM32N6 WWDG (window watchdog)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Model of the STM32N6 window watchdog. Register offsets and bit positions
 * follow WWDG_TypeDef / WWDG_*_Pos in the ST CMSIS device header
 * stm32n657xx.h. The 7-bit down-counter runs on QEMU_CLOCK_VIRTUAL with a
 * time base of clk_hz / 4096 / 2^WDGTB, evaluated lazily on register
 * access with a single QEMUTimer armed for the next event (early wakeup at
 * 0x40, then reset at underflow).
 *
 * Documented model decisions:
 *  - The counter only counts while WDGA is set; WDGA can never be cleared
 *    except by a device reset. Writing CR while running refreshes the
 *    counter to T[6:0] (the T bits are still stored while stopped; a write
 *    that also sets WDGA starts the counter with the written T value).
 *  - Window violation: a CR refresh write or a CFR write taken while the
 *    live counter is above the W window resets the device immediately. The
 *    RM0486 behaviour is a reset shortly after; immediate is the safe
 *    approximation.
 *  - Early wakeup: when the counter reaches 0x40 the model sets SR.EWIF;
 *    the "irq" line follows EWIF while CFR.EWI is set. Underflow is the
 *    next tick below 0x40, so a guest gets one tick to observe the
 *    wakeup before the reset lands.
 *  - Underflow: decrementing below 0x40 (the 0x40 -> 0x3F boundary)
 *    calls qemu_system_reset_request(SHUTDOWN_CAUSE_GUEST_RESET); the
 *    counter then clamps at 0x40.
 *  - SR: the CMSIS map for this IP defines only EWIF at bit 0 (there is
 *    no AF bit); the reset flag is therefore not modelled. SR.EWIF is set on
 *    the early-wakeup event and cleared by a write to SR with 0 in bit 0
 *    (write-clear semantics of the family: SR = written & EWIF, the model
 *    clears on any write).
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
#include "system/runstate.h"
#include "hw/watchdog/stm32n6_wwdg.h"

FIELD(WWDG_CR, T, 0, 7);
FIELD(WWDG_CR, WDGA, 7, 1);
FIELD(WWDG_CFR, W, 0, 7);
FIELD(WWDG_CFR, EWI, 9, 1);
FIELD(WWDG_CFR, WDGTB, 11, 3);
FIELD(WWDG_SR, EWIF, 0, 1);

#define WWDG_T_MIN   0x40   /* counter clamps here; underflow => reset */

/* WDGTB 0..3 = /1 /2 /4 /8; 4..7 are reserved, treated as 8. */
static uint32_t stm32n6_wwdg_prescaler(Stm32n6WwdgState *s)
{
    static const uint32_t div[4] = { 1, 2, 4, 8 };
    uint32_t wdtb = FIELD_EX32(s->cfr, WWDG_CFR, WDGTB);

    return wdtb < ARRAY_SIZE(div) ? div[wdtb] : 8;
}

/* One time-base tick in ns: 4096 * prescaler / clk_hz. */
static int64_t stm32n6_wwdg_tick_ns(Stm32n6WwdgState *s)
{
    if (s->clk_hz == 0) {
        return INT64_MAX / 2;
    }
    return muldiv64(4096ULL * stm32n6_wwdg_prescaler(s), 1000000000ULL,
                    s->clk_hz);
}

static uint64_t stm32n6_wwdg_elapsed_ticks(Stm32n6WwdgState *s, int64_t now)
{
    int64_t tns = stm32n6_wwdg_tick_ns(s);

    if (now <= s->base_ns) {
        return 0;
    }
    return (uint64_t)(now - s->base_ns) / (uint64_t)tns;
}

/* Live counter, clamped at 0x40 (below that the device has reset). */
static uint32_t stm32n6_wwdg_get_cnt(Stm32n6WwdgState *s, int64_t now)
{
    uint64_t elapsed = stm32n6_wwdg_elapsed_ticks(s, now);

    if (!s->active) {
        return s->counter;
    }
    return elapsed + WWDG_T_MIN >= s->base_cnt
           ? WWDG_T_MIN : s->base_cnt - (uint32_t)elapsed;
}

static void stm32n6_wwdg_update_irq(Stm32n6WwdgState *s)
{
    qemu_set_irq(s->irq, s->ewif && FIELD_EX32(s->cfr, WWDG_CFR, EWI));
}

static void stm32n6_wwdg_reschedule(Stm32n6WwdgState *s, int64_t now)
{
    uint32_t cnt = stm32n6_wwdg_get_cnt(s, now);
    int64_t tns = stm32n6_wwdg_tick_ns(s);
    int64_t deadline;

    if (!s->active) {
        timer_del(s->timer);
        return;
    }

    /* Underflow (cnt -> 0x3F) is the hard deadline. */
    deadline = now + (int64_t)(cnt - WWDG_T_MIN + 1) * tns;

    if (!s->ewif && cnt > WWDG_T_MIN) {
        int64_t ew = now + (int64_t)(cnt - WWDG_T_MIN) * tns;
        if (ew < deadline) {
            deadline = ew;
        }
    }

    timer_mod(s->timer, deadline);
}

/*
 * Bring the counter state up to date: flag the early wakeup at 0x40,
 * request a reset on underflow, then re-arm the timer. Called before
 * every register access and from the timer callback.
 */
static void stm32n6_wwdg_update(Stm32n6WwdgState *s, int64_t now)
{
    uint64_t elapsed;
    uint64_t to_floor;

    if (!s->active) {
        return;
    }

    elapsed = stm32n6_wwdg_elapsed_ticks(s, now);
    if (elapsed == 0) {
        return;
    }

    if (s->base_cnt <= WWDG_T_MIN) {
        /* Started or reloaded below the floor: immediate underflow. */
        s->base_cnt = WWDG_T_MIN;
        s->base_ns = now;
        if (!s->ewif) {
            s->ewif = R_WWDG_SR_EWIF_MASK;
            stm32n6_wwdg_update_irq(s);
        }
        timer_del(s->timer);
        qemu_system_reset_request(SHUTDOWN_CAUSE_GUEST_RESET);
        return;
    }
    to_floor = s->base_cnt - WWDG_T_MIN;
    if (elapsed > to_floor) {
        /* Passed 0x40 on the way down: underflow reset. */
        s->base_cnt = WWDG_T_MIN;
        s->base_ns = now;
        if (!s->ewif) {
            s->ewif = R_WWDG_SR_EWIF_MASK;
            stm32n6_wwdg_update_irq(s);
        }
        timer_del(s->timer);
        qemu_system_reset_request(SHUTDOWN_CAUSE_GUEST_RESET);
        return;
    }
    if (elapsed == to_floor) {
        /*
         * Landed exactly on 0x40: raise the early wakeup; the reset
         * follows one tick later (0x40 -> 0x3F), so a guest polling or
         * interrupting on EWIF gets a tick to observe it.
         */
        s->base_cnt = WWDG_T_MIN;
        s->base_ns = now;
        if (!s->ewif) {
            s->ewif = R_WWDG_SR_EWIF_MASK;
            stm32n6_wwdg_update_irq(s);
        }
        stm32n6_wwdg_reschedule(s, now);
        return;
    }

    s->base_cnt -= (uint32_t)elapsed;
    s->base_ns = now;

    if (s->base_cnt == WWDG_T_MIN && !s->ewif) {
        s->ewif = R_WWDG_SR_EWIF_MASK;
        stm32n6_wwdg_update_irq(s);
    }

    stm32n6_wwdg_reschedule(s, now);
}

static void stm32n6_wwdg_tick(void *opaque)
{
    Stm32n6WwdgState *s = opaque;

    stm32n6_wwdg_update(s, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
}

static bool stm32n6_wwdg_window_check(Stm32n6WwdgState *s, uint32_t cnt,
                                      const char *op)
{
    uint32_t win = FIELD_EX32(s->cfr, WWDG_CFR, W);

    if (s->active && cnt > win) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: %s with counter %u above "
                      "window %u: reset request\n", __func__, op, cnt, win);
        qemu_system_reset_request(SHUTDOWN_CAUSE_GUEST_RESET);
        return true;
    }
    return false;
}

static uint64_t stm32n6_wwdg_read(void *opaque, hwaddr addr, unsigned size)
{
    Stm32n6WwdgState *s = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    stm32n6_wwdg_update(s, now);

    switch (addr) {
    case STM32N6_WWDG_CR:
        return FIELD_DP32(0, WWDG_CR, T, stm32n6_wwdg_get_cnt(s, now)) |
               (s->active ? R_WWDG_CR_WDGA_MASK : 0);
    case STM32N6_WWDG_CFR:
        return s->cfr;
    case STM32N6_WWDG_SR:
        return s->ewif;
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "%s: bad read at 0x%"
                      HWADDR_PRIx "\n", __func__, addr);
        return 0;
    }
}

static void stm32n6_wwdg_write(void *opaque, hwaddr addr, uint64_t value,
                               unsigned size)
{
    Stm32n6WwdgState *s = opaque;
    uint32_t v = (uint32_t)value;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    stm32n6_wwdg_update(s, now);

    switch (addr) {
    case STM32N6_WWDG_CR:
        if (s->active) {
            uint32_t t = FIELD_EX32(v, WWDG_CR, T);

            /*
             * Refresh: the hardware tests the *live* counter against the
             * window before accepting T; a reload above the window is
             * fatal and the new value is not loaded.
             */
            if (stm32n6_wwdg_window_check(s, stm32n6_wwdg_get_cnt(s, now),
                                          "CR refresh")) {
                return;
            }
            s->counter = t;
            s->base_cnt = t;
            s->base_ns = now;
            stm32n6_wwdg_reschedule(s, now);
        } else {
            s->counter = FIELD_EX32(v, WWDG_CR, T);
            if (v & R_WWDG_CR_WDGA_MASK) {
                s->active = true;
                s->base_cnt = s->counter;
                s->base_ns = now;
                stm32n6_wwdg_reschedule(s, now);
            }
        }
        return;
    case STM32N6_WWDG_CFR:
        s->cfr = v & (R_WWDG_CFR_W_MASK | R_WWDG_CFR_EWI_MASK |
                      R_WWDG_CFR_WDGTB_MASK);
        /* A new window below the running counter is fatal. */
        stm32n6_wwdg_window_check(s, stm32n6_wwdg_get_cnt(s, now),
                                  "CFR window");
        stm32n6_wwdg_update_irq(s);
        stm32n6_wwdg_reschedule(s, now);
        return;
    case STM32N6_WWDG_SR:
        /* Write-clear of EWIF (family semantics: SR = write & EWIF). */
        s->ewif = 0;
        stm32n6_wwdg_update_irq(s);
        return;
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "%s: bad write at 0x%"
                      HWADDR_PRIx "\n", __func__, addr);
        return;
    }
}

static const MemoryRegionOps stm32n6_wwdg_ops = {
    .read = stm32n6_wwdg_read,
    .write = stm32n6_wwdg_write,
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

static void stm32n6_wwdg_reset_hold(Object *obj, ResetType type)
{
    Stm32n6WwdgState *s = STM32N6_WWDG(obj);

    timer_del(s->timer);
    s->active = false;
    s->counter = 0x7f;   /* CR reset value: T = 0x7F, WDGA clear */
    s->cfr = 0;
    s->ewif = 0;
    s->base_cnt = 0x7f;
    s->base_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    qemu_set_irq(s->irq, false);
}

static int stm32n6_wwdg_post_load(void *opaque, int version_id)
{
    Stm32n6WwdgState *s = opaque;

    stm32n6_wwdg_reschedule(s, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
    stm32n6_wwdg_update_irq(s);
    return 0;
}

static const VMStateDescription vmstate_stm32n6_wwdg = {
    .name = TYPE_STM32N6_WWDG,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = stm32n6_wwdg_post_load,
    .fields = (VMStateField[]) {
        VMSTATE_BOOL(active, Stm32n6WwdgState),
        VMSTATE_UINT32(counter, Stm32n6WwdgState),
        VMSTATE_UINT32(cfr, Stm32n6WwdgState),
        VMSTATE_UINT32(ewif, Stm32n6WwdgState),
        VMSTATE_UINT32(base_cnt, Stm32n6WwdgState),
        VMSTATE_INT64(base_ns, Stm32n6WwdgState),
        VMSTATE_TIMER_PTR(timer, Stm32n6WwdgState),
        VMSTATE_END_OF_LIST()
    }
};

static void stm32n6_wwdg_init(Object *obj)
{
    Stm32n6WwdgState *s = STM32N6_WWDG(obj);

    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, stm32n6_wwdg_tick, s);

    memory_region_init_io(&s->mmio, obj, &stm32n6_wwdg_ops, s,
                          TYPE_STM32N6_WWDG, STM32N6_WWDG_MMIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mmio);
    qdev_init_gpio_out_named(DEVICE(obj), &s->irq,
                             STM32N6_WWDG_IRQ_NAME, 1);
}

static void stm32n6_wwdg_finalize(Object *obj)
{
    Stm32n6WwdgState *s = STM32N6_WWDG(obj);

    timer_del(s->timer);
    timer_free(s->timer);
}

static const Property stm32n6_wwdg_properties[] = {
    DEFINE_PROP_UINT32("clk-hz", Stm32n6WwdgState, clk_hz, 24000000),
};

static void stm32n6_wwdg_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->desc = "STM32N6 WWDG (window watchdog)";
    dc->vmsd = &vmstate_stm32n6_wwdg;
    device_class_set_props(dc, stm32n6_wwdg_properties);
    rc->phases.hold = stm32n6_wwdg_reset_hold;
}

static const TypeInfo stm32n6_wwdg_info = {
    .name = TYPE_STM32N6_WWDG,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(Stm32n6WwdgState),
    .instance_init = stm32n6_wwdg_init,
    .instance_finalize = stm32n6_wwdg_finalize,
    .class_init = stm32n6_wwdg_class_init,
};

static void stm32n6_wwdg_register_types(void)
{
    type_register_static(&stm32n6_wwdg_info);
}

type_init(stm32n6_wwdg_register_types)
