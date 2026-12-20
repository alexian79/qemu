/*
 * STM32N6 extended interrupts and event controller (EXTI)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 * See the COPYING file in the top-level directory.
 *
 * Behavioural contract (RM0486 chapter 25):
 *
 *   - Configurable events (lines 0..15, 20, 21, 39, 40, 51, 54, 56, 66,
 *     68..74) are edge detected on the "in" GPIO line whose index is the
 *     EXTI event index. An enabled rising edge sets RPIF in EXTI_RPRx,
 *     an enabled falling edge sets FPIF in EXTI_FPRx. Both edges may be
 *     enabled at once. Writing 1 to EXTI_SWIERx sets RPIF whatever the
 *     EXTI_RTSR setting; SWIER always reads as zero.
 *   - RPIF/FPIF are clear-on-write-1 (rc_w1). Direct events (RTC/TAMP/
 *     I2C/USART/SPI/LPTIM/wake-up pins, ...) have no EXTI pending flag,
 *     so their inputs are accepted and dropped: the flag lives in the
 *     producing peripheral.
 *   - "irq" has 16 lines, one per configurable event that owns an NVIC
 *     interrupt (CMSIS EXTI0_IRQn..EXTI15_IRQn = 20..35). Output line n is
 *     level-sensitive: asserted while ((RPR1 | FPR1) >> n) & (IMR1 >> n) &
 *     1. Event indexes 16..95 are direct events or reserved and never
 *     drive these outputs; their interrupt stays in the producing
 *     peripheral, as RM0486 25.4.2 requires.
 *   - Status latching is deliberately not gated by EXTI_IMRx (the RM
 *     masks the flag itself when the interrupt is masked): a pending
 *     flag is always recorded so a poll of RPR/FPR terminates, while the
 *     "irq" output stays masked by IMRx as documented.
 *   - EXTI_SECCFGRx / EXTI_PRIVCFGRx bits are stored, and EXTI_LOCKR
 *     GLOCK is write-once and blocks further writes to SECCFGR/PRIVCFGR
 *     and LOCKR. Discarding a write / reading zero per event depending
 *     on the trust level of the *bus transaction* is not modelled: this
 *     machine does not propagate secure/privileged attributes to the
 *     peripheral, so the bits are configuration state only.
 *   - Wake-up requests to PWR, the EVG CPU event path and the EXTI GPIO
 *     output port exti[15:0] are not modelled; power sequencing is out
 *     of scope.
 */

#include "qemu/osdep.h"
#include "hw/core/irq.h"
#include "hw/core/sysbus.h"
#include "qemu/log.h"
#include "migration/vmstate.h"

#include "hw/misc/stm32n6_exti.h"

/* Per-bank register fields (bank base = 0x00 / 0x20 / 0x40). */
#define EXTI_RTSR             0x00
#define EXTI_FTSR             0x04
#define EXTI_SWIER            0x08
#define EXTI_RPR              0x0C
#define EXTI_FPR              0x10
#define EXTI_SECCFGR          0x14
#define EXTI_PRIVCFGR         0x18
#define EXTI_BANK_SIZE        0x20
#define EXTI_BANK_COUNT       (STM32N6_EXTI_NUM_INPUTS / 32)
#define EXTI_BANKS_END        (EXTI_BANK_COUNT * EXTI_BANK_SIZE)

/* I/O port mux selection, four 8-bit port-code fields per register. */
#define EXTI_EXTICR           0x60
#define EXTI_EXTICR_MASK      0xFFFFFFFFU

#define EXTI_LOCKR            0x70
#define EXTI_LOCKR_GLOCK      0x00000001U

/* CPU wake-up interrupt / event mask bank pairs. */
#define EXTI_IMR              0x80
#define EXTI_IMR_BANK_SIZE    0x10
#define EXTI_EMR_OFS          0x04

/* End of the CMSIS EXTI_TypeDef span; the rest of the window is slack. */
#define EXTI_STRUCT_END       0xA8

/*
 * Bits of RTSR/FTSR/SWIER/RPR/FPR that exist per bank: only configurable
 * events have these bits (RM0486 25.7.1..25.7.19).
 *   bank1: lines 0..15, 20, 21
 *   bank2: lines 39, 40, 51, 54, 56
 *   bank3: lines 66, 68..74
 */
static const uint32_t exti_cfg_mask[EXTI_BANK_COUNT] = {
    0x0030FFFFU, 0x01480180U, 0x000007F4U,
};

/*
 * Bits of SECCFGR/PRIVCFGR/IMR/EMR that exist per bank: security-capable
 * event inputs (RM0486 25.7.6/7, 13/14, 20/21, 27..32).
 */
static const uint32_t exti_sec_mask[EXTI_BANK_COUNT] = {
    0xFFFEFFFFU, 0xF7FFFFFFU, 0x000027F7U,
};

static uint32_t *exti_reg(Stm32n6ExtiState *s, hwaddr offset)
{
    return &s->regs[offset / 4];
}

static uint32_t exti_pending(Stm32n6ExtiState *s, unsigned bank,
                             unsigned field)
{
    return *exti_reg(s, bank * EXTI_BANK_SIZE + field);
}

static uint32_t exti_imr(Stm32n6ExtiState *s, unsigned bank)
{
    return *exti_reg(s, EXTI_IMR + bank * EXTI_IMR_BANK_SIZE);
}

static bool stm32n6_exti_is_mask_reg(hwaddr offset)
{
    return offset >= EXTI_IMR &&
           offset < EXTI_IMR + EXTI_BANK_COUNT * EXTI_IMR_BANK_SIZE &&
           (offset % EXTI_IMR_BANK_SIZE) <= EXTI_EMR_OFS;
}

/*
 * EXTI0..EXTI15 interrupt lines (event indexes 0..15, i.e. bank 1 bits
 * 15:0): level asserted while the pending flag of that event is unmasked.
 */
static void stm32n6_exti_update_irq(Stm32n6ExtiState *s)
{
    uint32_t active = (exti_pending(s, 0, EXTI_RPR) |
                       exti_pending(s, 0, EXTI_FPR)) &
                      exti_imr(s, 0) & exti_cfg_mask[0] &
                      ((1U << STM32N6_EXTI_NUM_IRQS) - 1);
    unsigned n;

    for (n = 0; n < STM32N6_EXTI_NUM_IRQS; n++) {
        qemu_set_irq(s->irq[n], (active >> n) & 1);
    }
}

static void stm32n6_exti_set_pending(Stm32n6ExtiState *s, unsigned bank,
                                     uint32_t mask, bool rising)
{
    uint32_t *reg = exti_reg(s, bank * EXTI_BANK_SIZE +
                             (rising ? EXTI_RPR : EXTI_FPR));

    *reg |= mask;
    stm32n6_exti_update_irq(s);
}

static void stm32n6_exti_irq_handler(void *opaque, int n, int level)
{
    Stm32n6ExtiState *s = STM32N6_EXTI(opaque);
    unsigned bank = n / 32;
    uint32_t bit = 1U << (n % 32);
    uint32_t cfg = exti_cfg_mask[bank] & bit;
    uint32_t old = s->in_level[bank];
    bool rising, falling;

    if (level) {
        s->in_level[bank] |= bit;
    } else {
        s->in_level[bank] &= ~bit;
    }

    /*
     * Direct events and reserved indexes carry no EXTI pending flag and
     * produce no wake-up model here, so their edges are dropped.
     */
    if (!cfg) {
        return;
    }

    rising = level && !(old & bit);
    falling = !level && (old & bit);

    if (rising && (*exti_reg(s, bank * EXTI_BANK_SIZE + EXTI_RTSR) & cfg)) {
        stm32n6_exti_set_pending(s, bank, cfg, true);
    }
    if (falling && (*exti_reg(s, bank * EXTI_BANK_SIZE + EXTI_FTSR) & cfg)) {
        stm32n6_exti_set_pending(s, bank, cfg, false);
    }
}

static uint64_t stm32n6_exti_read(void *opaque, hwaddr offset,
                                  unsigned size)
{
    Stm32n6ExtiState *s = STM32N6_EXTI(opaque);
    uint32_t reg;

    if (offset >= STM32N6_EXTI_MMIO_SIZE) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "%s: offset 0x%" HWADDR_PRIx " outside modeled window\n",
                      __func__, offset);
        return 0;
    }
    reg = s->regs[offset / 4];

    if (offset < EXTI_BANKS_END) {
        unsigned bank = offset / EXTI_BANK_SIZE;
        unsigned field = offset % EXTI_BANK_SIZE;

        /* EXTI_SWIERx is self-clearing and always reads as zero. */
        if (field == EXTI_SWIER) {
            return 0;
        }
        if (field == EXTI_SECCFGR || field == EXTI_PRIVCFGR) {
            return reg & exti_sec_mask[bank];
        }
        if (field == EXTI_RTSR || field == EXTI_FTSR ||
            field == EXTI_RPR || field == EXTI_FPR) {
            return reg & exti_cfg_mask[bank];
        }
        return reg;
    }

    if (stm32n6_exti_is_mask_reg(offset)) {
        unsigned bank = (offset - EXTI_IMR) / EXTI_IMR_BANK_SIZE;

        return reg & exti_sec_mask[bank];
    }

    return reg;
}

static void stm32n6_exti_write(void *opaque, hwaddr offset, uint64_t value,
                               unsigned size)
{
    Stm32n6ExtiState *s = STM32N6_EXTI(opaque);
    uint32_t val = (uint32_t)value;

    if (offset >= STM32N6_EXTI_MMIO_SIZE) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "%s: offset 0x%" HWADDR_PRIx " outside modeled window\n",
                      __func__, offset);
        return;
    }

    if (offset < EXTI_BANKS_END) {
        unsigned bank = offset / EXTI_BANK_SIZE;
        unsigned field = offset % EXTI_BANK_SIZE;

        switch (field) {
        case EXTI_RTSR:
        case EXTI_FTSR:
            *exti_reg(s, offset) = val & exti_cfg_mask[bank];
            return;
        case EXTI_SWIER:
            /*
             * A software trigger is a rising edge whatever EXTI_RTSR says;
             * the register itself is not stored.
             */
            val &= exti_cfg_mask[bank];
            if (val) {
                stm32n6_exti_set_pending(s, bank, val, true);
            }
            return;
        case EXTI_RPR:
        case EXTI_FPR:
            /* rc_w1: writing 1 clears the flag. */
            *exti_reg(s, offset) &= ~(val & exti_cfg_mask[bank]);
            stm32n6_exti_update_irq(s);
            return;
        case EXTI_SECCFGR:
        case EXTI_PRIVCFGR:
            if (*exti_reg(s, EXTI_LOCKR) & EXTI_LOCKR_GLOCK) {
                return;
            }
            *exti_reg(s, offset) = val & exti_sec_mask[bank];
            return;
        default:
            *exti_reg(s, offset) = val;
            return;
        }
    }

    if (offset >= EXTI_EXTICR && offset < EXTI_EXTICR + 0x10) {
        *exti_reg(s, offset) = val & EXTI_EXTICR_MASK;
        return;
    }

    if (offset == EXTI_LOCKR) {
        uint32_t *lockr = exti_reg(s, EXTI_LOCKR);

        /* GLOCK is written once after reset and then freezes itself. */
        if (!(*lockr & EXTI_LOCKR_GLOCK)) {
            *lockr = val & EXTI_LOCKR_GLOCK;
        }
        return;
    }

    if (stm32n6_exti_is_mask_reg(offset)) {
        unsigned bank = (offset - EXTI_IMR) / EXTI_IMR_BANK_SIZE;

        *exti_reg(s, offset) = val & exti_sec_mask[bank];
        stm32n6_exti_update_irq(s);
        return;
    }

    if (offset >= EXTI_STRUCT_END) {
        qemu_log_mask(LOG_UNIMP, "%s: unimplemented register offset 0x%"
                      HWADDR_PRIx "\n", __func__, offset);
    }

    *exti_reg(s, offset) = val;
}

static const MemoryRegionOps stm32n6_exti_ops = {
    .read = stm32n6_exti_read,
    .write = stm32n6_exti_write,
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

static void stm32n6_exti_init(Object *obj)
{
    Stm32n6ExtiState *s = STM32N6_EXTI(obj);

    memory_region_init_io(&s->mmio, obj, &stm32n6_exti_ops, s,
                          TYPE_STM32N6_EXTI, STM32N6_EXTI_MMIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mmio);
    qdev_init_gpio_out_named(DEVICE(obj), s->irq, STM32N6_EXTI_IRQ_NAME,
                             STM32N6_EXTI_NUM_IRQS);
    qdev_init_gpio_in_named(DEVICE(obj), stm32n6_exti_irq_handler,
                            STM32N6_EXTI_IN_NAME, STM32N6_EXTI_NUM_INPUTS);
}

static const VMStateDescription vmstate_stm32n6_exti = {
    .name = TYPE_STM32N6_EXTI,
    .version_id = 2,
    .minimum_version_id = 2,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, Stm32n6ExtiState,
                             STM32N6_EXTI_MMIO_SIZE / 4),
        VMSTATE_UINT32_ARRAY(in_level, Stm32n6ExtiState,
                             STM32N6_EXTI_NUM_INPUTS / 32),
        VMSTATE_END_OF_LIST(),
    },
};

static void stm32n6_exti_reset_hold(Object *obj, ResetType type)
{
    Stm32n6ExtiState *s = STM32N6_EXTI(obj);
    unsigned n;

    /* Every EXTI register resets to 0x00000000 (RM0486 table 143). */
    memset(s->regs, 0, sizeof(s->regs));
    memset(s->in_level, 0, sizeof(s->in_level));
    for (n = 0; n < STM32N6_EXTI_NUM_IRQS; n++) {
        qemu_set_irq(s->irq[n], 0);
    }
}

static void stm32n6_exti_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->desc = "STM32N6 extended interrupts and event controller";
    dc->vmsd = &vmstate_stm32n6_exti;
    rc->phases.hold = stm32n6_exti_reset_hold;
}

static const TypeInfo stm32n6_exti_types[] = {
    {
        .name = TYPE_STM32N6_EXTI,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(Stm32n6ExtiState),
        .instance_init = stm32n6_exti_init,
        .class_init = stm32n6_exti_class_init,
    },
};

DEFINE_TYPES(stm32n6_exti_types)
