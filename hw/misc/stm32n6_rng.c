/*
 * STM32N6 true random number generator (RNG)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 * See the COPYING file in the top-level directory.
 *
 * See include/hw/misc/stm32n6_rng.h for the modelled register map and
 * semantics (RM0486 chapter 47).
 */

#include "qemu/osdep.h"
#include "qemu/guest-random.h"
#include "qemu/timer.h"
#include "hw/core/irq.h"
#include "hw/core/sysbus.h"
#include "migration/vmstate.h"

#include "hw/misc/stm32n6_rng.h"

static void stm32n6_rng_update_irq(Stm32n6RngState *s)
{
    bool ready = s->fifo_count > 0;
    bool level = (s->cr & STM32N6_RNG_CR_IE) &&
                 (ready || (s->sr & STM32N6_RNG_SR_RC_W0));

    qemu_set_irq(s->irq, level);
}

static void stm32n6_rng_fill(void *opaque)
{
    Stm32n6RngState *s = STM32N6_RNG(opaque);
    uint32_t i;

    for (i = 0; i < STM32N6_RNG_FIFO_DEPTH; i++) {
        qemu_guest_getrandom_nofail(&s->fifo[i], sizeof(s->fifo[i]));
    }
    s->fifo_head = 0;
    s->fifo_count = STM32N6_RNG_FIFO_DEPTH;
    stm32n6_rng_update_irq(s);
}

/* Arm the conditioning round while the generator is enabled and idle. */
static void stm32n6_rng_arm(Stm32n6RngState *s)
{
    if ((s->cr & STM32N6_RNG_CR_RNGEN) && s->fifo_count == 0) {
        timer_mod(s->fill_timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                  STM32N6_RNG_FILL_NS);
    }
}

/* CONDRST=1: clear SR flags, drain the FIFO, restart initialization. */
static void stm32n6_rng_cond_reset(Stm32n6RngState *s)
{
    timer_del(s->fill_timer);
    s->sr &= ~(STM32N6_RNG_SR_DRDY | STM32N6_RNG_SR_CECS |
               STM32N6_RNG_SR_SECS | STM32N6_RNG_SR_CEIS |
               STM32N6_RNG_SR_SEIS);
    s->fifo_head = 0;
    s->fifo_count = 0;
    stm32n6_rng_update_irq(s);
    stm32n6_rng_arm(s);
}

static uint64_t stm32n6_rng_read(void *opaque, hwaddr offset,
                                 unsigned size)
{
    Stm32n6RngState *s = STM32N6_RNG(opaque);
    uint32_t val;

    switch (offset) {
    case STM32N6_RNG_CR:
        return s->cr;
    case STM32N6_RNG_SR:
        return s->sr | (s->fifo_count > 0 ? STM32N6_RNG_SR_DRDY : 0);
    case STM32N6_RNG_DR:
        if (s->fifo_count == 0) {
            /* "When data is not ready (DRDY = 0) RNG_DR returns zero" */
            return 0;
        }
        val = s->fifo[s->fifo_head];
        s->fifo_head = (s->fifo_head + 1) % STM32N6_RNG_FIFO_DEPTH;
        if (--s->fifo_count == 0) {
            /* buffer drained: DRDY drops, next round starts if enabled */
            stm32n6_rng_update_irq(s);
            stm32n6_rng_arm(s);
        }
        return val;
    case STM32N6_RNG_NSCR:
        return s->nscr;
    case STM32N6_RNG_HTCR:
        return s->htcr;
    default:
        return 0;
    }
}

static void stm32n6_rng_write_cr(Stm32n6RngState *s, uint32_t v)
{
    bool cond = v & STM32N6_RNG_CR_CONDRST;
    bool was_enabled = s->cr & STM32N6_RNG_CR_RNGEN;
    uint32_t cfg_mask = STM32N6_RNG_CR_CONFIG_MSK;

    /* CLKDIV and CED are writable only while RNGEN=0. */
    if (s->cr & STM32N6_RNG_CR_RNGEN) {
        cfg_mask &= ~(STM32N6_RNG_CR_CLKDIV_MASK | STM32N6_RNG_CR_CED);
    }
    /* Configuration bits [29:4]: only latched by a write that sets
     * CONDRST=1 while CONFIGLOCK was still 0 (pre-write lock value). */
    if (cond && !(s->cr & STM32N6_RNG_CR_CONFIGLOCK)) {
        s->cr = (s->cr & ~cfg_mask) | (v & cfg_mask);
    }
    s->cr &= ~STM32N6_RNG_CR_CONDRST;
    if (cond) {
        s->cr |= STM32N6_RNG_CR_CONDRST;
    }
    /* IE and RNGEN are always writable; CONFIGLOCK is set-once */
    s->cr = (s->cr & ~(STM32N6_RNG_CR_IE | STM32N6_RNG_CR_RNGEN)) |
            (v & (STM32N6_RNG_CR_IE | STM32N6_RNG_CR_RNGEN));
    if (v & STM32N6_RNG_CR_CONFIGLOCK) {
        s->cr |= STM32N6_RNG_CR_CONFIGLOCK;
    }

    if (cond) {
        stm32n6_rng_cond_reset(s);
    } else if (!was_enabled && (s->cr & STM32N6_RNG_CR_RNGEN)) {
        /* RNGEN 0 -> 1: initialization then first sample batch */
        stm32n6_rng_arm(s);
    } else if (was_enabled && !(s->cr & STM32N6_RNG_CR_RNGEN)) {
        /* RNGEN 1 -> 0: RNG clock gated, no new rounds; FIFO stays */
        timer_del(s->fill_timer);
    }
    stm32n6_rng_update_irq(s);
}

static void stm32n6_rng_write(void *opaque, hwaddr offset, uint64_t value,
                              unsigned size)
{
    Stm32n6RngState *s = STM32N6_RNG(opaque);
    uint32_t v = (uint32_t)value;

    switch (offset) {
    case STM32N6_RNG_CR:
        stm32n6_rng_write_cr(s, v);
        return;
    case STM32N6_RNG_SR:
        /* SEIS / CEIS are rc_w0: writing 0 clears, writing 1 has no
         * effect; DRDY, SECS and CECS are read-only status bits */
        s->sr &= ~(STM32N6_RNG_SR_RC_W0 & ~v);
        stm32n6_rng_update_irq(s);
        return;
    case STM32N6_RNG_DR:
        /* read-only data register: writes are ignored */
        return;
    case STM32N6_RNG_NSCR:
        if (!(s->cr & STM32N6_RNG_CR_CONFIGLOCK)) {
            s->nscr = v;
        }
        return;
    case STM32N6_RNG_HTCR:
        if (!(s->cr & STM32N6_RNG_CR_CONFIGLOCK)) {
            s->htcr = v;
        }
        return;
    default:
        return;
    }
}

static const MemoryRegionOps stm32n6_rng_ops = {
    .read = stm32n6_rng_read,
    .write = stm32n6_rng_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
        .unaligned = false,
    },
    .impl = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

static void stm32n6_rng_init(Object *obj)
{
    Stm32n6RngState *s = STM32N6_RNG(obj);

    s->fill_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, stm32n6_rng_fill, s);
    qdev_init_gpio_out_named(DEVICE(obj), &s->irq,
                             STM32N6_RNG_IRQ_NAME, 1);

    memory_region_init_io(&s->mmio, obj, &stm32n6_rng_ops, s,
                          TYPE_STM32N6_RNG, STM32N6_RNG_MMIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mmio);
}

static void stm32n6_rng_finalize(Object *obj)
{
    Stm32n6RngState *s = STM32N6_RNG(obj);

    if (s->fill_timer) {
        timer_del(s->fill_timer);
        timer_free(s->fill_timer);
    }
}

static int stm32n6_rng_post_load(void *opaque, int version_id)
{
    Stm32n6RngState *s = STM32N6_RNG(opaque);

    stm32n6_rng_update_irq(s);
    return 0;
}

static const VMStateDescription vmstate_stm32n6_rng = {
    .name = TYPE_STM32N6_RNG,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = stm32n6_rng_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(cr, Stm32n6RngState),
        VMSTATE_UINT32(sr, Stm32n6RngState),
        VMSTATE_UINT32(nscr, Stm32n6RngState),
        VMSTATE_UINT32(htcr, Stm32n6RngState),
        VMSTATE_UINT32_ARRAY(fifo, Stm32n6RngState,
                             STM32N6_RNG_FIFO_DEPTH),
        VMSTATE_UINT32(fifo_head, Stm32n6RngState),
        VMSTATE_UINT32(fifo_count, Stm32n6RngState),
        VMSTATE_TIMER_PTR(fill_timer, Stm32n6RngState),
        VMSTATE_END_OF_LIST(),
    },
};

static void stm32n6_rng_reset_hold(Object *obj, ResetType type)
{
    Stm32n6RngState *s = STM32N6_RNG(obj);

    timer_del(s->fill_timer);
    s->cr = STM32N6_RNG_CR_RESET;
    s->sr = 0;
    s->nscr = STM32N6_RNG_NSCR_RESET;
    s->htcr = STM32N6_RNG_HTCR_RESET;
    s->fifo_head = 0;
    s->fifo_count = 0;
    qemu_set_irq(s->irq, false);
}

static void stm32n6_rng_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->desc = "STM32N6 true random number generator";
    dc->vmsd = &vmstate_stm32n6_rng;
    rc->phases.hold = stm32n6_rng_reset_hold;
}

static const TypeInfo stm32n6_rng_types[] = {
    {
        .name = TYPE_STM32N6_RNG,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(Stm32n6RngState),
        .instance_init = stm32n6_rng_init,
        .instance_finalize = stm32n6_rng_finalize,
        .class_init = stm32n6_rng_class_init,
    },
};

DEFINE_TYPES(stm32n6_rng_types)
