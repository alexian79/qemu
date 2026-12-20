/*
 * STM32N6 digital temperature sensor controller (DTS)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 * See the COPYING file in the top-level directory.
 *
 * See include/hw/misc/stm32n6_dts.h for the modelled register map, the
 * "ts0-temp"/"ts1-temp" properties and the alarm/IRQ semantics
 * (RM0486 chapter 33).
 */

#include "qemu/osdep.h"
#include "qemu/timer.h"
#include "hw/core/irq.h"
#include "hw/core/sysbus.h"
#include "migration/vmstate.h"
#include "qapi/visitor.h"

#include "hw/misc/stm32n6_dts.h"

/* PVT common registers */
#define DTS_PVTREG_LOCKR    0x010
#define DTS_PVTLOCK_SR      0x014
#define DTS_PVTTMR_CR       0x020
#define DTS_PVTTMR_SR       0x024
#define DTS_PVT_IER         0x040
#define DTS_PVTIRQTRMASKR   0x050
#define DTS_TS_MR           0x054
#define DTS_PVTTR_SR        0x060
#define DTS_PVT_TS_ISR      0x064
#define DTS_PVTTMRRAW_ISR   0x070
#define DTS_TSRAW_ISR       0x074
#define DTS_TSCCLKSYNTHR    0x080
#define DTS_TSCSDIFDISABLER 0x084
#define DTS_TSCSDIF_SR      0x088
#define DTS_TSCSDIF_CR      0x08C
#define DTS_TSCSDIFHALTR    0x090
#define DTS_TSCSDIF_CFGR    0x094
#define DTS_TSCSMPL_CR      0x0A0
#define DTS_TSCSDIFSMPLCLRR 0x0A4
#define DTS_TSCSMPLCNTR     0x0A8

/* per-TS registers, at STM32N6_DTS_TS_BASE + STM32N6_DTS_TS_STRIDE * n */
#define DTS_TS_IER          0x00
#define DTS_TS_ISR          0x04
#define DTS_TS_ICR          0x08
#define DTS_TSIRQTESTR      0x0C
#define DTS_TSSDIFRDATAR    0x10
#define DTS_TSSDIFDONER     0x14
#define DTS_TSSDIFDATAR     0x18
#define DTS_TSALARMA_CFGR   0x20
#define DTS_TSALARMB_CFGR   0x24
#define DTS_TSHLSAMPLER     0x28
#define DTS_TSHILORESETR    0x2C

/* event/enable/clear bit positions in TS_IER / TS_ISR / TS_ICR */
#define DTS_TS_IRQ_FAULT    (1U << 0)
#define DTS_TS_IRQ_DONE     (1U << 1)
#define DTS_TS_IRQ_ALARMA   (1U << 3)
#define DTS_TS_IRQ_ALARMB   (1U << 4)

#define DTS_TS_IRQ_ALL \
    (DTS_TS_IRQ_FAULT | DTS_TS_IRQ_DONE | DTS_TS_IRQ_ALARMA | \
     DTS_TS_IRQ_ALARMB)

/* PVT_IER / mask bits */
#define DTS_TMR_IRQ_ENABLE  (1U << 0)
#define DTS_TS_IRQ_ENABLE   (1U << 1)

/* TSCSDIF_CR fields */
#define DTS_SDIF_PROG       (1U << 31)
#define DTS_SDIF_WRN        (1U << 27)
#define DTS_SDIF_ADDR_MSK   (0x7U << 24)
#define DTS_SDIF_WDATA_MSK  0x00FFFFFFU

/* TSCSMPL_CR fields */
#define DTS_SMPL_CTR_DISABLE (1U << 0)
#define DTS_SMPL_CTR_HOLD    (1U << 1)
#define DTS_SMPL_DISCARD     (1U << 2)

/* PVTTMR_CR / SR fields */
#define DTS_TMR_DELAY_MSK    0x0000FFFFU
#define DTS_TMR_RUN          (1U << 16)
#define DTS_TMR_BUSY         (1U << 0)
#define DTS_TMR_DONE         (1U << 1)

/* PVTREG_LOCKR software unlock key (RM0486 PVT register lock) */
#define DTS_PVTREG_UNLOCK_KEY 0x1ACCE551U

static uint32_t *dts_reg(Stm32n6DtsState *s, hwaddr offset)
{
    return &s->regs[offset / 4];
}

static bool dts_ts_inhibited(Stm32n6DtsState *s, unsigned ts)
{
    uint32_t inh = *dts_reg(s, DTS_TSCSDIF_CFGR) & 3;

    return inh == 3 || (inh == 1 && ts == 0) || (inh == 2 && ts == 1);
}

static bool dts_ts_masked(Stm32n6DtsState *s, unsigned ts)
{
    return (*dts_reg(s, DTS_TS_MR) >> ts) & 1;
}

static bool dts_ts_raw_irq(Stm32n6DtsState *s, unsigned ts)
{
    hwaddr base = STM32N6_DTS_TS_BASE + STM32N6_DTS_TS_STRIDE * ts;
    uint32_t isr = *dts_reg(s, base + DTS_TS_ISR) & DTS_TS_IRQ_ALL;
    uint32_t ier = *dts_reg(s, base + DTS_TS_IER) & DTS_TS_IRQ_ALL;

    return (isr & ier) != 0;
}

static void dts_update_irq(Stm32n6DtsState *s)
{
    bool ts_irq = false;
    bool tmr_irq;
    unsigned n;

    if (*dts_reg(s, DTS_PVT_IER) & DTS_TS_IRQ_ENABLE) {
        for (n = 0; n < STM32N6_DTS_NTSENS; n++) {
            if (dts_ts_raw_irq(s, n) && !dts_ts_masked(s, n)) {
                ts_irq = true;
                break;
            }
        }
    }
    tmr_irq = (*dts_reg(s, DTS_PVT_IER) & DTS_TMR_IRQ_ENABLE) &&
              s->tmr_done &&
              !(*dts_reg(s, DTS_PVTIRQTRMASKR) & 1);

    qemu_set_irq(s->irq, ts_irq || tmr_irq);
}

/* Evaluate one alarm per RM0486 33.3.5 hysteresis semantics. */
static void dts_eval_alarm(Stm32n6DtsState *s, unsigned ts, unsigned idx,
                           uint32_t cfg)
{
    uint16_t thresh = cfg >> 16;
    uint16_t hyst = cfg & 0xFFFF;
    uint16_t sample = s->sample[ts] & 0xFFFF;
    bool rising, fire;

    if (thresh == hyst) {
        /* alarm disabled: leave the armed state untouched */
        return;
    }
    rising = thresh > hyst;
    if (rising) {
        if (sample <= hyst) {
            s->alarm_armed[ts][idx] = true;
        }
        fire = s->alarm_armed[ts][idx] && sample >= thresh;
    } else {
        if (sample >= hyst) {
            s->alarm_armed[ts][idx] = true;
        }
        fire = s->alarm_armed[ts][idx] && sample <= thresh;
    }
    if (fire) {
        hwaddr base = STM32N6_DTS_TS_BASE + STM32N6_DTS_TS_STRIDE * ts;

        s->alarm_armed[ts][idx] = false;
        *dts_reg(s, base + DTS_TS_ISR) |=
            idx ? DTS_TS_IRQ_ALARMB : DTS_TS_IRQ_ALARMA;
    }
}

/*
 * One sample conversion on sensor @ts using the current property value:
 * update the data registers, done flag, hi/lo tracker and sample
 * counter, evaluate both alarms. SMPL_DISCARD suppresses data recovery
 * (and alarm evaluation) but not the sample counter.
 */
static void dts_run_sample(Stm32n6DtsState *s, unsigned ts)
{
    hwaddr base = STM32N6_DTS_TS_BASE + STM32N6_DTS_TS_STRIDE * ts;
    uint32_t hilo = *dts_reg(s, base + DTS_TSHLSAMPLER);
    uint16_t val = s->sample[ts] & 0xFFFF;
    uint32_t smpl_cr = *dts_reg(s, DTS_TSCSMPL_CR);

    if (!(smpl_cr & DTS_SMPL_DISCARD)) {
        *dts_reg(s, base + DTS_TSSDIFRDATAR) = val;
        s->slave_regs[ts][STM32N6_DTS_SDATS_DR] =
            val | STM32N6_DTS_SDATS_DR_DONE;
        *dts_reg(s, base + DTS_TSSDIFDONER) |= 1;
        *dts_reg(s, base + DTS_TS_ISR) |= DTS_TS_IRQ_DONE;

        if (val > (uint16_t)(hilo >> 16)) {
            hilo = (hilo & 0x0000FFFF) | ((uint32_t)val << 16);
        }
        if (val < (uint16_t)hilo) {
            hilo = (hilo & 0xFFFF0000) | val;
        }
        *dts_reg(s, base + DTS_TSHLSAMPLER) = hilo;

        dts_eval_alarm(s, ts, 0, *dts_reg(s, base + DTS_TSALARMA_CFGR));
        dts_eval_alarm(s, ts, 1, *dts_reg(s, base + DTS_TSALARMB_CFGR));
    }
    if (!(smpl_cr & DTS_SMPL_CTR_DISABLE)) {
        if (!((smpl_cr & DTS_SMPL_CTR_HOLD) && s->smpl_count == 0xFFFF)) {
            s->smpl_count = (s->smpl_count + 1) & 0xFFFF;
        }
    }
    dts_update_irq(s);
}

/* Execute a TSCSDIF_CR.SDIF_PROG transfer on every non-inhibited TS. */
static void dts_sdif_program(Stm32n6DtsState *s, uint32_t v)
{
    uint32_t addr = (v & DTS_SDIF_ADDR_MSK) >> 24;
    bool wrn = v & DTS_SDIF_WRN;
    uint32_t data = v & DTS_SDIF_WDATA_MSK;
    unsigned ts;

    /* SDIF_LOCK makes the interface write-only: reads are ignored */
    if (s->sdif_lock && !wrn) {
        return;
    }
    if (addr != STM32N6_DTS_SDATS_CR &&
        addr != STM32N6_DTS_SDATS_CFGR &&
        addr != STM32N6_DTS_SDATS_DR &&
        addr != STM32N6_DTS_SDATS_TIMERR) {
        return;
    }
    for (ts = 0; ts < STM32N6_DTS_NTSENS; ts++) {
        hwaddr base = STM32N6_DTS_TS_BASE + STM32N6_DTS_TS_STRIDE * ts;

        if (dts_ts_inhibited(s, ts)) {
            continue;
        }
        if (wrn) {
            if (addr == STM32N6_DTS_SDATS_CR) {
                s->slave_regs[ts][addr] = data &
                    STM32N6_DTS_SDATS_CR_WMASK;
                if (data & STM32N6_DTS_TS_AUTO) {
                    s->sdif_lock = true;
                }
                if (data & (STM32N6_DTS_TS_RUN_ONCE |
                            STM32N6_DTS_TS_RUN_CONT)) {
                    dts_run_sample(s, ts);
                }
            } else {
                s->slave_regs[ts][addr] = data;
            }
            *dts_reg(s, base + DTS_TSSDIFRDATAR) = data;
        } else {
            *dts_reg(s, base + DTS_TSSDIFRDATAR) =
                s->slave_regs[ts][addr];
            if (addr == STM32N6_DTS_SDATS_DR) {
                s->slave_regs[ts][addr] &=
                    ~STM32N6_DTS_SDATS_DR_DONE;
            }
        }
    }
    dts_update_irq(s);
}

static void dts_tmr_expired(void *opaque)
{
    Stm32n6DtsState *s = STM32N6_DTS(opaque);

    s->tmr_done = true;
    dts_update_irq(s);
}

static uint64_t stm32n6_dts_read(void *opaque, hwaddr offset,
                                 unsigned size)
{
    Stm32n6DtsState *s = STM32N6_DTS(opaque);

    if (offset >= STM32N6_DTS_TS_BASE &&
        offset < STM32N6_DTS_TS_BASE +
                 STM32N6_DTS_TS_STRIDE * STM32N6_DTS_NTSENS) {
        hwaddr off = (offset - STM32N6_DTS_TS_BASE) %
                     STM32N6_DTS_TS_STRIDE;
        unsigned ts = (offset - STM32N6_DTS_TS_BASE) /
                      STM32N6_DTS_TS_STRIDE;
        hwaddr base = STM32N6_DTS_TS_BASE + STM32N6_DTS_TS_STRIDE * ts;

        switch (off) {
        case DTS_TS_ISR:
            return *dts_reg(s, base + DTS_TS_ISR) & DTS_TS_IRQ_ALL;
        case DTS_TS_IER:
            return *dts_reg(s, base + DTS_TS_IER) & DTS_TS_IRQ_ALL;
        case DTS_TS_ICR:
            return 0;
        case DTS_TSSDIFDONER:
            return *dts_reg(s, base + DTS_TSSDIFDONER) & 1;
        case DTS_TSSDIFDATAR:
            /* read clears SDIF_SMPL_DONE (RM0486 SDIFDATAR note) */
            *dts_reg(s, base + DTS_TSSDIFDONER) &= ~1U;
            return s->sample[ts] & 0xFFFF;
        case DTS_TSHILORESETR:
            return 0;
        default:
            return *dts_reg(s, offset);
        }
    }

    switch (offset) {
    case DTS_PVTLOCK_SR:
        return s->lock ? 1 : 0;
    case DTS_PVTTMR_SR:
        return (timer_pending(s->tmr) ? DTS_TMR_BUSY : 0) |
               (s->tmr_done ? DTS_TMR_DONE : 0);
    case DTS_PVTTR_SR:
        return (s->tmr_done &&
                !(*dts_reg(s, DTS_PVTIRQTRMASKR) & 1)) ? 1 : 0;
    case DTS_PVT_TS_ISR: {
        uint32_t v = 0;
        unsigned n;

        for (n = 0; n < STM32N6_DTS_NTSENS; n++) {
            if (dts_ts_raw_irq(s, n) && !dts_ts_masked(s, n)) {
                v |= 1U << n;
            }
        }
        return v;
    }
    case DTS_PVTTMRRAW_ISR:
        return s->tmr_done ? 1 : 0;
    case DTS_TSRAW_ISR: {
        uint32_t v = 0;
        unsigned n;

        for (n = 0; n < STM32N6_DTS_NTSENS; n++) {
            if (dts_ts_raw_irq(s, n)) {
                v |= 1U << n;
            }
        }
        return v;
    }
    case DTS_TSCSDIF_SR:
        return s->sdif_lock ? 2 : 0;
    case DTS_TSCSDIF_CR:
        /* SDIF_PROG is self-clearing and never reads back as 1 */
        return *dts_reg(s, DTS_TSCSDIF_CR) & ~DTS_SDIF_PROG;
    case DTS_TSCSDIFHALTR:
    case DTS_TSCSDIFSMPLCLRR:
        return 0;
    case DTS_TSCSMPLCNTR:
        return s->smpl_count;
    default:
        return *dts_reg(s, offset);
    }
}

static void stm32n6_dts_write_ts(Stm32n6DtsState *s, hwaddr off,
                                 unsigned ts, uint32_t v)
{
    hwaddr base = STM32N6_DTS_TS_BASE + STM32N6_DTS_TS_STRIDE * ts;

    switch (off) {
    case DTS_TS_IER:
        *dts_reg(s, base + off) = v & DTS_TS_IRQ_ALL;
        dts_update_irq(s);
        return;
    case DTS_TSALARMA_CFGR:
    case DTS_TSALARMB_CFGR:
        *dts_reg(s, base + off) = v;
        dts_update_irq(s);
        return;
    case DTS_TSIRQTESTR:
        /* rw: the value is kept and a set bit raises the event flag */
        *dts_reg(s, base + off) = v & DTS_TS_IRQ_ALL;
        *dts_reg(s, base + DTS_TS_ISR) |= (v & DTS_TS_IRQ_ALL);
        dts_update_irq(s);
        return;
    case DTS_TS_ICR:
        *dts_reg(s, base + DTS_TS_ISR) &= ~(v & DTS_TS_IRQ_ALL);
        dts_update_irq(s);
        return;
    case DTS_TSHILORESETR:
        if (v & 2) {
            /* SMPL_HI_CLR */
            *dts_reg(s, base + DTS_TSHLSAMPLER) &= 0x0000FFFF;
        }
        if (v & 1) {
            /* SMPL_LO_SET */
            *dts_reg(s, base + DTS_TSHLSAMPLER) |= 0x0000FFFF;
        }
        return;
    default:
        /* ISR sticky, data/done registers read-only, reserved ignored */
        return;
    }
}

static void stm32n6_dts_write(void *opaque, hwaddr offset, uint64_t value,
                              unsigned size)
{
    Stm32n6DtsState *s = STM32N6_DTS(opaque);
    uint32_t v = (uint32_t)value;

    /* software lock: everything from the IRQ block down is frozen */
    if (s->lock && offset >= DTS_PVT_IER) {
        return;
    }

    if (offset >= STM32N6_DTS_TS_BASE &&
        offset < STM32N6_DTS_TS_BASE +
                 STM32N6_DTS_TS_STRIDE * STM32N6_DTS_NTSENS) {
        hwaddr off = (offset - STM32N6_DTS_TS_BASE) %
                     STM32N6_DTS_TS_STRIDE;
        unsigned ts = (offset - STM32N6_DTS_TS_BASE) /
                      STM32N6_DTS_TS_STRIDE;

        stm32n6_dts_write_ts(s, off, ts, v);
        return;
    }

    switch (offset) {
    case DTS_PVTREG_LOCKR:
        *dts_reg(s, offset) = v;
        if (v == DTS_PVTREG_UNLOCK_KEY) {
            s->lock = false;
        } else if (v != 0) {
            s->lock = true;
        }
        return;
    case DTS_PVTTMR_CR:
        *dts_reg(s, offset) = v & (DTS_TMR_DELAY_MSK | DTS_TMR_RUN);
        if (v & DTS_TMR_RUN) {
            s->tmr_done = false;
            timer_mod(s->tmr,
                      qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                      (v & DTS_TMR_DELAY_MSK) + 1);
        } else {
            timer_del(s->tmr);
        }
        dts_update_irq(s);
        return;
    case DTS_TSCSDIF_CR:
        /* SDIF_PROG strobes the transfer and self-clears */
        *dts_reg(s, offset) = v & 0x0FFFFFFFU;
        if (v & DTS_SDIF_PROG) {
            dts_sdif_program(s, v);
        }
        return;
    case DTS_TSCSDIFHALTR:
        if (v & 1) {
            s->sdif_lock = false;
        }
        return;
    case DTS_TSCSDIFSMPLCLRR:
        if (v & 1) {
            s->smpl_count = 0;
        }
        return;
    case DTS_PVT_IER:
        *dts_reg(s, offset) = v & (DTS_TMR_IRQ_ENABLE |
                                   DTS_TS_IRQ_ENABLE);
        dts_update_irq(s);
        return;
    case DTS_PVTIRQTRMASKR:
        *dts_reg(s, offset) = v & 1U;
        dts_update_irq(s);
        return;
    case DTS_TS_MR:
        *dts_reg(s, offset) = v & 3U;
        dts_update_irq(s);
        return;
    case DTS_TSCCLKSYNTHR:
        *dts_reg(s, offset) = v & 0x010FFFFFU;
        return;
    case DTS_TSCSDIFDISABLER:
        *dts_reg(s, offset) = v & 3U;
        return;
    case DTS_TSCSDIF_CFGR:
        *dts_reg(s, offset) = v & 3U;
        dts_update_irq(s);
        return;
    case DTS_TSCSMPL_CR:
        *dts_reg(s, offset) = v & (DTS_SMPL_CTR_DISABLE |
                                   DTS_SMPL_CTR_HOLD |
                                   DTS_SMPL_DISCARD);
        return;
    default:
        return;
    }
}

static const MemoryRegionOps stm32n6_dts_ops = {
    .read = stm32n6_dts_read,
    .write = stm32n6_dts_write,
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

/*
 * QOM property backed by the opaque pointer: the temperature counter
 * value (TS_DATA[15:0]) reported by TS0/TS1. A write produces one
 * immediate sample on that sensor (data registers, done flag, hi/lo,
 * sample counter, alarms and "irq" are updated).
 */
static void dts_get_temp(Object *obj, Visitor *v, const char *name,
                         void *opaque, Error **errp)
{
    Stm32n6DtsState *s = STM32N6_DTS(obj);
    int ts = GPOINTER_TO_INT(opaque);
    uint32_t value = s->sample[ts];

    visit_type_uint32(v, name, &value, errp);
}

static void dts_set_temp(Object *obj, Visitor *v, const char *name,
                         void *opaque, Error **errp)
{
    Stm32n6DtsState *s = STM32N6_DTS(obj);
    int ts = GPOINTER_TO_INT(opaque);
    uint32_t value;

    if (!visit_type_uint32(v, name, &value, errp)) {
        return;
    }
    s->sample[ts] = value & 0xFFFF;
    dts_run_sample(s, ts);
}

static void stm32n6_dts_init(Object *obj)
{
    Stm32n6DtsState *s = STM32N6_DTS(obj);

    s->tmr = timer_new_ns(QEMU_CLOCK_VIRTUAL, dts_tmr_expired, s);
    qdev_init_gpio_out_named(DEVICE(obj), &s->irq,
                             STM32N6_DTS_IRQ_NAME, 1);

    object_property_add(obj, STM32N6_DTS_TEMP0_PROP, "uint32",
                        dts_get_temp, dts_set_temp, NULL,
                        GINT_TO_POINTER(0));
    object_property_add(obj, STM32N6_DTS_TEMP1_PROP, "uint32",
                        dts_get_temp, dts_set_temp, NULL,
                        GINT_TO_POINTER(1));

    memory_region_init_io(&s->mmio, obj, &stm32n6_dts_ops, s,
                          TYPE_STM32N6_DTS, STM32N6_DTS_MMIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mmio);
}

static int stm32n6_dts_post_load(void *opaque, int version_id)
{
    Stm32n6DtsState *s = STM32N6_DTS(opaque);

    dts_update_irq(s);
    return 0;
}

static const VMStateDescription vmstate_stm32n6_dts = {
    .name = TYPE_STM32N6_DTS,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = stm32n6_dts_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, Stm32n6DtsState,
                             STM32N6_DTS_MMIO_SIZE / 4),
        VMSTATE_UINT32_ARRAY(sample, Stm32n6DtsState,
                             STM32N6_DTS_NTSENS),
        VMSTATE_UINT32_2DARRAY(slave_regs, Stm32n6DtsState,
                               STM32N6_DTS_NTSENS,
                               STM32N6_DTS_SDATS_NREGS),
        VMSTATE_2DARRAY(alarm_armed, Stm32n6DtsState,
                        STM32N6_DTS_NTSENS, 2, 0, vmstate_info_bool, bool),
        VMSTATE_UINT32(smpl_count, Stm32n6DtsState),
        VMSTATE_BOOL(lock, Stm32n6DtsState),
        VMSTATE_BOOL(sdif_lock, Stm32n6DtsState),
        VMSTATE_BOOL(tmr_done, Stm32n6DtsState),
        VMSTATE_TIMER_PTR(tmr, Stm32n6DtsState),
        VMSTATE_END_OF_LIST(),
    },
};

static void stm32n6_dts_reset_hold(Object *obj, ResetType type)
{
    Stm32n6DtsState *s = STM32N6_DTS(obj);
    unsigned n;

    timer_del(s->tmr);
    memset(s->regs, 0, sizeof(s->regs));
    *dts_reg(s, DTS_TSCCLKSYNTHR) = STM32N6_DTS_TSCCLKSYNTHR_RESET;
    memset(s->sample, 0, sizeof(s->sample));
    memset(s->slave_regs, 0, sizeof(s->slave_regs));
    for (n = 0; n < STM32N6_DTS_NTSENS; n++) {
        s->slave_regs[n][STM32N6_DTS_SDATS_CR] =
            STM32N6_DTS_SDATS_CR_RESET;
        hwaddr base = STM32N6_DTS_TS_BASE + STM32N6_DTS_TS_STRIDE * n;

        /* TSHLSAMPLER reset value 0x0000FFFF (SMPL_HI 0, SMPL_LO all-1) */
        *dts_reg(s, base + DTS_TSHLSAMPLER) = 0x0000FFFF;
        s->alarm_armed[n][0] = true;
        s->alarm_armed[n][1] = true;
    }
    s->smpl_count = 0;
    s->lock = false;
    s->sdif_lock = false;
    s->tmr_done = false;
    qemu_set_irq(s->irq, false);
}

static void stm32n6_dts_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->desc = "STM32N6 digital temperature sensor";
    dc->vmsd = &vmstate_stm32n6_dts;
    rc->phases.hold = stm32n6_dts_reset_hold;
}

static void stm32n6_dts_finalize(Object *obj)
{
    Stm32n6DtsState *s = STM32N6_DTS(obj);

    timer_free(s->tmr);
}

static const TypeInfo stm32n6_dts_types[] = {
    {
        .name = TYPE_STM32N6_DTS,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(Stm32n6DtsState),
        .instance_init = stm32n6_dts_init,
        .instance_finalize = stm32n6_dts_finalize,
        .class_init = stm32n6_dts_class_init,
    },
};

DEFINE_TYPES(stm32n6_dts_types)
