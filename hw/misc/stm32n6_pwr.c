/*
 * STM32N6 power controller (PWR)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 * See the COPYING file in the top-level directory.
 *
 * Register shell over the CMSIS PWR_TypeDef span (0x000 .. 0x074). Its
 * only purpose is that STM32Cube HAL supply/voltage-scaling sequences
 * complete: every "ready" status flag reads as one so poll loops
 * terminate, everything else is plain read/write storage. No supply
 * monitoring, no power sequencing, no wake-up logic is modelled.
 *
 *   VOSCR  (0x020) VOSRDY (bit 1) and ACTVOSRDY (bit 17) read 1
 *   SVMCR3 (0x03C) USB33RDY (bit 18) reads 1
 *
 * PWR_CR2 PVDO deliberately reads 0: HAL code waits for the supply to
 * be VALID (PVDO == 0), so 0 lets those loops terminate too.
 *
 * The "irq" output is wired but never asserted.
 */

#include "qemu/osdep.h"
#include "hw/core/sysbus.h"
#include "hw/core/qdev-properties.h"
#include "migration/vmstate.h"

#include "hw/misc/stm32n6_pwr.h"

#define PWR_VOSCR           0x020
#define PWR_SVMCR3          0x03C

#define PWR_VOSCR_VOSRDY    (1U << 1)
#define PWR_VOSCR_ACTVOSRDY (1U << 17)
#define PWR_SVMCR3_USB33RDY (1U << 18)

static uint64_t stm32n6_pwr_read(void *opaque, hwaddr offset,
                                 unsigned size)
{
    Stm32n6PwrState *s = STM32N6_PWR(opaque);
    uint64_t val = s->regs[offset / 4];

    switch (offset) {
    case PWR_VOSCR:
        return val | PWR_VOSCR_VOSRDY | PWR_VOSCR_ACTVOSRDY;
    case PWR_SVMCR3:
        return val | PWR_SVMCR3_USB33RDY;
    default:
        return val;
    }
}

static void stm32n6_pwr_write(void *opaque, hwaddr offset, uint64_t value,
                              unsigned size)
{
    Stm32n6PwrState *s = STM32N6_PWR(opaque);

    s->regs[offset / 4] = (uint32_t)value;
}

static const MemoryRegionOps stm32n6_pwr_ops = {
    .read = stm32n6_pwr_read,
    .write = stm32n6_pwr_write,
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

static void stm32n6_pwr_init(Object *obj)
{
    Stm32n6PwrState *s = STM32N6_PWR(obj);

    memory_region_init_io(&s->mmio, obj, &stm32n6_pwr_ops, s,
                          TYPE_STM32N6_PWR, STM32N6_PWR_MMIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mmio);
    qdev_init_gpio_out_named(DEVICE(obj), &s->irq, STM32N6_PWR_IRQ_NAME, 1);
}

static const VMStateDescription vmstate_stm32n6_pwr = {
    .name = TYPE_STM32N6_PWR,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, Stm32n6PwrState,
                             STM32N6_PWR_MMIO_SIZE / 4),
        VMSTATE_END_OF_LIST(),
    },
};

static void stm32n6_pwr_reset_hold(Object *obj, ResetType type)
{
    Stm32n6PwrState *s = STM32N6_PWR(obj);

    memset(s->regs, 0, sizeof(s->regs));
}

static void stm32n6_pwr_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->desc = "STM32N6 power controller";
    dc->vmsd = &vmstate_stm32n6_pwr;
    rc->phases.hold = stm32n6_pwr_reset_hold;
}

static const TypeInfo stm32n6_pwr_types[] = {
    {
        .name = TYPE_STM32N6_PWR,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(Stm32n6PwrState),
        .instance_init = stm32n6_pwr_init,
        .class_init = stm32n6_pwr_class_init,
    },
};

DEFINE_TYPES(stm32n6_pwr_types)
