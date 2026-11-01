/*
 * STM32N6 IWDG (independent watchdog)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Model of the STM32N6 independent watchdog. Register offsets and bit
 * positions follow IWDG_TypeDef / IWDG_*_Pos in the ST CMSIS device header
 * stm32n657xx.h. The 12-bit down-counter runs on QEMU_CLOCK_VIRTUAL at
 * lsi_hz / prescaler and is evaluated lazily: the value is recomputed on
 * every register access and a single QEMUTimer is armed for the next event
 * (early wakeup, then timeout).
 *
 * Documented model decisions:
 *  - KR keys: 0xCCCC starts the watchdog (it can never be stopped
 *    again: SR.ONF stays set for the life of the QEMU process),
 *    0xAAAA reloads the counter from RLR. The lock re-arms as soon as a
 *    PR or RLR write completes (hardware also re-arms after the RLR write;
 *    WINR keeps the same simplification). Writes to unknown KR values are
 *    ignored by the hardware; here they also log a guest error and drop
 *    the unlock.
 *  - Window: WINR < 0xFFF enables window checking. A 0xAAAA reload taken
 *    while the counter is above WINR is a window violation: this model
 *    rejects the reload and requests the system reset immediately (the
 *    RM0486 behaviour is a reset shortly after; immediate is the safe
 *    approximation).
 *  - Early wakeup: with EWCR.EWIE set, when the counter drops to or below
 *    EWCR.EWIT the model sets SR.EWIF and raises "irq" once per countdown
 *    interval (re-armed by a reload). EWIF is only cleared by a write to
 *    ICR with EWIC set.
 *  - SR.PVU/RVU/WVU/EWU always read 0: prescaler/reload/window/EWIT
 *    updates are instant in this model.
 *  - EWCR is writable only while the watchdog is stopped (ONF clear);
 *    a write attempt while running is dropped with a guest error, which
 *    avoids retroactively firing an early-wakeup event whose threshold
 *    instant has already passed.
 *  - Timeout (counter reaches 0) calls qemu_system_reset_request(
 *    SHUTDOWN_CAUSE_GUEST_RESET). The counter then reads 0 until the
 *    next reload.
 *  - Reset: on real silicon the IWDG (backup domain, LSI clocked) keeps
 *    running through a system reset; only power-on clears it. QEMU
 *    delivers guest-initiated and startup resets to devices as the same
 *    RESET_TYPE_COLD, so this model preserves running state across all
 *    in-process resets (snapshot load still restores defaults). A fresh
 *    QEMU process is the power-on: defaults are applied in
 *    instance_init.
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
#include "hw/watchdog/stm32n6_iwdg.h"

/* Keys written to KR (bits [15:0]). */
#define IWDG_KEY_START   0xcccc
#define IWDG_KEY_RELOAD  0xaaaa
#define IWDG_KEY_ENABLE  0x5555

FIELD(IWDG_PR, PR, 0, 4);
FIELD(IWDG_RLR, RL, 0, 12);
FIELD(IWDG_SR, PVU, 0, 1);
FIELD(IWDG_SR, RVU, 1, 1);
FIELD(IWDG_SR, WVU, 2, 1);
FIELD(IWDG_SR, EWU, 3, 1);
FIELD(IWDG_SR, ONF, 8, 1);
FIELD(IWDG_SR, EWIF, 15, 1);
FIELD(IWDG_WINR, WIN, 0, 12);
FIELD(IWDG_EWCR, EWIT, 0, 12);
FIELD(IWDG_EWCR, EWIE, 15, 1);
FIELD(IWDG_ICR, EWIC, 15, 1);

#define IWDG_RL_MAX     0xfff
#define IWDG_WIN_FULL   0xfff

/*
 * PR 0..7 = /4../256; values 6 and 7 both divide by 256, and the field is
 * 4 bits wide with 8..15 documented as reserved: treat them as 256 too.
 */
static uint32_t stm32n6_iwdg_prescaler(Stm32n6IwdgState *s)
{
    static const uint32_t div[6] = { 4, 8, 16, 32, 64, 128 };
    uint32_t pr = FIELD_EX32(s->regs[STM32N6_IWDG_PR >> 2], IWDG_PR, PR);

    return pr < ARRAY_SIZE(div) ? div[pr] : 256;
}

static int64_t stm32n6_iwdg_ticks_to_ns(Stm32n6IwdgState *s, uint64_t ticks)
{
    return muldiv64(ticks, 1000000000ULL, s->lsi_hz) *
           stm32n6_iwdg_prescaler(s);
}

static uint64_t stm32n6_iwdg_elapsed_ticks(Stm32n6IwdgState *s, int64_t now)
{
    if (now <= s->base_ns || s->lsi_hz == 0) {
        return 0;
    }
    return muldiv64((uint64_t)(now - s->base_ns), s->lsi_hz,
                    1000000000ULL) / stm32n6_iwdg_prescaler(s);
}

static uint32_t stm32n6_iwdg_get_cnt(Stm32n6IwdgState *s, int64_t now)
{
    uint64_t elapsed = stm32n6_iwdg_elapsed_ticks(s, now);

    return elapsed >= s->base_cnt ? 0 : s->base_cnt - (uint32_t)elapsed;
}

static void stm32n6_iwdg_update_irq(Stm32n6IwdgState *s)
{
    bool on = (s->sr & R_IWDG_SR_EWIF_MASK) &&
              FIELD_EX32(s->regs[STM32N6_IWDG_EWCR >> 2], IWDG_EWCR, EWIE);

    qemu_set_irq(s->irq, on);
}

static void stm32n6_iwdg_reschedule(Stm32n6IwdgState *s, int64_t now)
{
    uint32_t cnt = stm32n6_iwdg_get_cnt(s, now);
    int64_t deadline;

    if (!s->running || cnt == 0) {
        timer_del(s->timer);
        return;
    }

    /* Timeout is the hard deadline. */
    deadline = now + stm32n6_iwdg_ticks_to_ns(s, cnt);

    if (FIELD_EX32(s->regs[STM32N6_IWDG_EWCR >> 2], IWDG_EWCR, EWIE) &&
        !s->ewif_fired && !(s->sr & R_IWDG_SR_EWIF_MASK)) {
        uint32_t ewit = FIELD_EX32(s->regs[STM32N6_IWDG_EWCR >> 2],
                                   IWDG_EWCR, EWIT);
        if (cnt > ewit) {
            int64_t ew = now +
                stm32n6_iwdg_ticks_to_ns(s, (uint64_t)(cnt - ewit));
            if (ew < deadline) {
                deadline = ew;
            }
        }
    }

    timer_mod(s->timer, deadline);
}

/*
 * Bring the counter state up to date, fire the early wakeup if its
 * threshold has been crossed, request a reset on timeout, then re-arm the
 * timer. Called before every register access and from the timer callback.
 */
static void stm32n6_iwdg_update(Stm32n6IwdgState *s, int64_t now)
{
    uint64_t elapsed;

    if (!s->running) {
        return;
    }

    elapsed = stm32n6_iwdg_elapsed_ticks(s, now);
    if (elapsed == 0) {
        return;
    }

    if (elapsed >= s->base_cnt) {
        s->base_cnt = 0;
    } else {
        s->base_cnt -= (uint32_t)elapsed;
    }
    s->base_ns = now;

    if (FIELD_EX32(s->regs[STM32N6_IWDG_EWCR >> 2], IWDG_EWCR, EWIE) &&
        !s->ewif_fired && !(s->sr & R_IWDG_SR_EWIF_MASK) &&
        s->base_cnt <= FIELD_EX32(s->regs[STM32N6_IWDG_EWCR >> 2],
                                  IWDG_EWCR, EWIT)) {
        s->ewif_fired = true;
        s->sr |= R_IWDG_SR_EWIF_MASK;
        stm32n6_iwdg_update_irq(s);
    }

    if (s->base_cnt == 0) {
        timer_del(s->timer);
        if (!s->reset_fired) {
            s->reset_fired = true;
            qemu_system_reset_request(SHUTDOWN_CAUSE_GUEST_RESET);
        }
        return;
    }

    stm32n6_iwdg_reschedule(s, now);
}

static void stm32n6_iwdg_tick(void *opaque)
{
    Stm32n6IwdgState *s = opaque;

    stm32n6_iwdg_update(s, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
}

static void stm32n6_iwdg_reload(Stm32n6IwdgState *s, int64_t now)
{
    uint32_t cnt = stm32n6_iwdg_get_cnt(s, now);
    uint32_t win = FIELD_EX32(s->regs[STM32N6_IWDG_WINR >> 2], IWDG_WINR,
                              WIN);

    if (win != IWDG_WIN_FULL && cnt > win) {
        /*
         * Window violation: the reload is not taken and the watchdog
         * resets the device. Immediate, see the file header.
         */
        qemu_log_mask(LOG_GUEST_ERROR, "%s: window violation (cnt %u > "
                      "win %u): reset request\n", __func__, cnt, win);
        qemu_system_reset_request(SHUTDOWN_CAUSE_GUEST_RESET);
        return;
    }

    s->base_cnt = FIELD_EX32(s->regs[STM32N6_IWDG_RLR >> 2], IWDG_RLR, RL);
    s->base_ns = now;
    s->ewif_fired = false;
    s->reset_fired = false;
    stm32n6_iwdg_reschedule(s, now);
}

static void stm32n6_iwdg_start(Stm32n6IwdgState *s, int64_t now)
{
    if (s->running) {
        return;
    }
    s->running = true;
    s->sr |= R_IWDG_SR_ONF_MASK;
    s->base_cnt = FIELD_EX32(s->regs[STM32N6_IWDG_RLR >> 2], IWDG_RLR, RL);
    s->base_ns = now;
    s->ewif_fired = false;
    s->reset_fired = false;
    stm32n6_iwdg_reschedule(s, now);
}

static void stm32n6_iwdg_rebase(Stm32n6IwdgState *s, int64_t now)
{
    if (!s->running) {
        return;
    }
    s->base_cnt = stm32n6_iwdg_get_cnt(s, now);
    s->base_ns = now;
    stm32n6_iwdg_reschedule(s, now);
}

static uint64_t stm32n6_iwdg_read(void *opaque, hwaddr addr, unsigned size)
{
    Stm32n6IwdgState *s = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    stm32n6_iwdg_update(s, now);

    switch (addr) {
    case STM32N6_IWDG_KR:
    case STM32N6_IWDG_ICR:
        /* Write-only registers. */
        return 0;
    case STM32N6_IWDG_SR:
        /* PVU/RVU/WVU/EWU: updates are instant, so never busy. */
        return s->sr;
    case STM32N6_IWDG_PR:
    case STM32N6_IWDG_RLR:
    case STM32N6_IWDG_WINR:
    case STM32N6_IWDG_EWCR:
        return s->regs[addr >> 2];
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "%s: bad read at 0x%"
                      HWADDR_PRIx "\n", __func__, addr);
        return 0;
    }
}

static void stm32n6_iwdg_write(void *opaque, hwaddr addr, uint64_t value,
                               unsigned size)
{
    Stm32n6IwdgState *s = opaque;
    uint32_t v = (uint32_t)value;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    stm32n6_iwdg_update(s, now);

    switch (addr) {
    case STM32N6_IWDG_KR:
        switch (v & 0xffff) {
        case IWDG_KEY_START:
            stm32n6_iwdg_start(s, now);
            break;
        case IWDG_KEY_ENABLE:
            s->unlocked = true;
            break;
        case IWDG_KEY_RELOAD:
            if (!s->running) {
                qemu_log_mask(LOG_GUEST_ERROR, "%s: reload key while "
                              "stopped\n", __func__);
                break;
            }
            stm32n6_iwdg_reload(s, now);
            break;
        default:
            qemu_log_mask(LOG_GUEST_ERROR, "%s: bad KR key 0x%04x\n",
                          __func__, v & 0xffff);
            s->unlocked = false;
            break;
        }
        return;
    case STM32N6_IWDG_PR:
        if (!s->unlocked) {
            qemu_log_mask(LOG_GUEST_ERROR, "%s: PR write while locked\n",
                          __func__);
            return;
        }
        s->regs[addr >> 2] = v & R_IWDG_PR_PR_MASK;
        s->unlocked = false;
        /* The prescaler takes effect at once: re-anchor the countdown. */
        stm32n6_iwdg_rebase(s, now);
        return;
    case STM32N6_IWDG_RLR:
        if (!s->unlocked) {
            qemu_log_mask(LOG_GUEST_ERROR, "%s: RLR write while locked\n",
                          __func__);
            return;
        }
        s->regs[addr >> 2] = v & R_IWDG_RLR_RL_MASK;
        s->unlocked = false;
        /* Hardware applies the reload at once; match that. */
        s->base_cnt = FIELD_EX32(v, IWDG_RLR, RL);
        if (s->running) {
            s->base_ns = now;
            s->ewif_fired = false;
            stm32n6_iwdg_reschedule(s, now);
        }
        return;
    case STM32N6_IWDG_WINR:
        if (!s->unlocked) {
            qemu_log_mask(LOG_GUEST_ERROR, "%s: WINR write while locked\n",
                          __func__);
            return;
        }
        s->regs[addr >> 2] = v & R_IWDG_WINR_WIN_MASK;
        /* WINR does not consume the unlock in this model. */
        return;
    case STM32N6_IWDG_EWCR:
        if (s->running) {
            qemu_log_mask(LOG_GUEST_ERROR, "%s: EWCR write while running\n",
                          __func__);
            return;
        }
        s->regs[addr >> 2] = v & (R_IWDG_EWCR_EWIT_MASK |
                                  R_IWDG_EWCR_EWIE_MASK);
        stm32n6_iwdg_update_irq(s);
        return;
    case STM32N6_IWDG_SR:
        /* Status register: writes have no effect. */
        return;
    case STM32N6_IWDG_ICR:
        if (v & R_IWDG_ICR_EWIC_MASK) {
            s->sr &= ~R_IWDG_SR_EWIF_MASK;
            stm32n6_iwdg_update_irq(s);
        }
        return;
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "%s: bad write at 0x%"
                      HWADDR_PRIx "\n", __func__, addr);
        return;
    }
}

static const MemoryRegionOps stm32n6_iwdg_ops = {
    .read = stm32n6_iwdg_read,
    .write = stm32n6_iwdg_write,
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

static void stm32n6_iwdg_set_defaults(Stm32n6IwdgState *s)
{
    timer_del(s->timer);
    s->running = false;
    s->unlocked = false;
    s->ewif_fired = false;
    s->reset_fired = false;
    s->sr = 0;
    /* Hardware reset values: PR 0 (/4), RLR 0xFFF, WINR 0xFFF, EWCR 0. */
    s->regs[STM32N6_IWDG_PR >> 2] = 0;
    s->regs[STM32N6_IWDG_RLR >> 2] = IWDG_RL_MAX;
    s->regs[STM32N6_IWDG_WINR >> 2] = IWDG_WIN_FULL;
    s->regs[STM32N6_IWDG_EWCR >> 2] = 0;
    s->base_cnt = IWDG_RL_MAX;
    s->base_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    qemu_set_irq(s->irq, false);
}

static void stm32n6_iwdg_reset_hold(Object *obj, ResetType type)
{
    Stm32n6IwdgState *s = STM32N6_IWDG(obj);

    /*
     * Keep running through system resets (see header): real IWDG
     * survives them. Only a snapshot load rolls the device back.
     */
    if (type == RESET_TYPE_SNAPSHOT_LOAD) {
        stm32n6_iwdg_set_defaults(s);
    }
}

static int stm32n6_iwdg_post_load(void *opaque, int version_id)
{
    Stm32n6IwdgState *s = opaque;

    stm32n6_iwdg_reschedule(s, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
    stm32n6_iwdg_update_irq(s);
    return 0;
}

static const VMStateDescription vmstate_stm32n6_iwdg = {
    .name = TYPE_STM32N6_IWDG,
    .version_id = 2,
    .minimum_version_id = 1,
    .post_load = stm32n6_iwdg_post_load,
    .fields = (VMStateField[]) {
        VMSTATE_BOOL(running, Stm32n6IwdgState),
        VMSTATE_BOOL(unlocked, Stm32n6IwdgState),
        VMSTATE_BOOL(ewif_fired, Stm32n6IwdgState),
        VMSTATE_BOOL_V(reset_fired, Stm32n6IwdgState, 2),
        VMSTATE_UINT32_ARRAY(regs, Stm32n6IwdgState,
                             STM32N6_IWDG_REG_COUNT),
        VMSTATE_UINT32(sr, Stm32n6IwdgState),
        VMSTATE_UINT32(base_cnt, Stm32n6IwdgState),
        VMSTATE_INT64(base_ns, Stm32n6IwdgState),
        VMSTATE_TIMER_PTR(timer, Stm32n6IwdgState),
        VMSTATE_END_OF_LIST()
    }
};

static void stm32n6_iwdg_init(Object *obj)
{
    Stm32n6IwdgState *s = STM32N6_IWDG(obj);

    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, stm32n6_iwdg_tick, s);

    memory_region_init_io(&s->mmio, obj, &stm32n6_iwdg_ops, s,
                          TYPE_STM32N6_IWDG, STM32N6_IWDG_MMIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mmio);
    qdev_init_gpio_out_named(DEVICE(obj), &s->irq,
                             STM32N6_IWDG_IRQ_NAME, 1);
    stm32n6_iwdg_set_defaults(s);
}

static void stm32n6_iwdg_finalize(Object *obj)
{
    Stm32n6IwdgState *s = STM32N6_IWDG(obj);

    timer_del(s->timer);
    timer_free(s->timer);
}

static const Property stm32n6_iwdg_properties[] = {
    DEFINE_PROP_UINT32("lsi-hz", Stm32n6IwdgState, lsi_hz, 32000),
};

static void stm32n6_iwdg_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->desc = "STM32N6 IWDG (independent watchdog)";
    dc->vmsd = &vmstate_stm32n6_iwdg;
    device_class_set_props(dc, stm32n6_iwdg_properties);
    rc->phases.hold = stm32n6_iwdg_reset_hold;
}

static const TypeInfo stm32n6_iwdg_info = {
    .name = TYPE_STM32N6_IWDG,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(Stm32n6IwdgState),
    .instance_init = stm32n6_iwdg_init,
    .instance_finalize = stm32n6_iwdg_finalize,
    .class_init = stm32n6_iwdg_class_init,
};

static void stm32n6_iwdg_register_types(void)
{
    type_register_static(&stm32n6_iwdg_info);
}

type_init(stm32n6_iwdg_register_types)
