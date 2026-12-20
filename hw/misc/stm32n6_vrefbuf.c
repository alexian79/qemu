/*
 * STM32N6 voltage reference buffer (VREFBUF)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 * See the COPYING file in the top-level directory.
 *
 * See include/hw/misc/stm32n6_vrefbuf.h for the modelled register map
 * and the VRR ready-flag behaviour (RM0486 chapter 34).
 */

#include "qemu/osdep.h"
#include "hw/core/sysbus.h"
#include "migration/vmstate.h"

#include "hw/misc/stm32n6_vrefbuf.h"

static uint64_t stm32n6_vrefbuf_read(void *opaque, hwaddr offset,
                                     unsigned size)
{
    Stm32n6VrefbufState *s = STM32N6_VREFBUF(opaque);

    switch (offset) {
    case STM32N6_VREFBUF_CSR:
        return s->csr;
    case STM32N6_VREFBUF_CCR:
        return s->ccr & STM32N6_VREFBUF_CCR_TRIM;
    default:
        return 0;
    }
}

static void stm32n6_vrefbuf_write(void *opaque, hwaddr offset,
                                  uint64_t value, unsigned size)
{
    Stm32n6VrefbufState *s = STM32N6_VREFBUF(opaque);
    uint32_t v = (uint32_t)value;

    switch (offset) {
    case STM32N6_VREFBUF_CSR: {
        uint32_t w = v & (STM32N6_VREFBUF_CSR_ENVR |
                          STM32N6_VREFBUF_CSR_HIZ |
                          STM32N6_VREFBUF_CSR_VRS);
        uint32_t mode;

        /* VRS may be programmed only while the buffer is disabled */
        if (s->csr & STM32N6_VREFBUF_CSR_ENVR) {
            w = (w & ~STM32N6_VREFBUF_CSR_VRS) |
                (s->csr & STM32N6_VREFBUF_CSR_VRS);
        }
        /* keep VRR (hold mode keeps the last state per the RM) */
        w |= s->csr & STM32N6_VREFBUF_CSR_VRR;
        mode = w & (STM32N6_VREFBUF_CSR_ENVR | STM32N6_VREFBUF_CSR_HIZ);
        /*
         * Internal voltage reference mode (ENVR=1, HIZ=0): the buffer
         * output is modelled as reaching its level immediately, so the
         * VRR poll in HAL terminates without spinning. Buffer-off
         * (ENVR=0, HIZ=0) clears VRR.
         */
        if (mode == STM32N6_VREFBUF_CSR_ENVR) {
            w |= STM32N6_VREFBUF_CSR_VRR;
        } else if (mode == 0) {
            w &= ~STM32N6_VREFBUF_CSR_VRR;
        }
        s->csr = w;
        return;
    }
    case STM32N6_VREFBUF_CCR:
        s->ccr = v & STM32N6_VREFBUF_CCR_TRIM;
        return;
    default:
        return;
    }
}

static const MemoryRegionOps stm32n6_vrefbuf_ops = {
    .read = stm32n6_vrefbuf_read,
    .write = stm32n6_vrefbuf_write,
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

static void stm32n6_vrefbuf_init(Object *obj)
{
    Stm32n6VrefbufState *s = STM32N6_VREFBUF(obj);

    memory_region_init_io(&s->mmio, obj, &stm32n6_vrefbuf_ops, s,
                          TYPE_STM32N6_VREFBUF, STM32N6_VREFBUF_MMIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mmio);
}

static const VMStateDescription vmstate_stm32n6_vrefbuf = {
    .name = TYPE_STM32N6_VREFBUF,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(csr, Stm32n6VrefbufState),
        VMSTATE_UINT32(ccr, Stm32n6VrefbufState),
        VMSTATE_END_OF_LIST(),
    },
};

static void stm32n6_vrefbuf_reset_hold(Object *obj, ResetType type)
{
    Stm32n6VrefbufState *s = STM32N6_VREFBUF(obj);

    s->csr = STM32N6_VREFBUF_CSR_RESET;
    s->ccr = 0;
}

static void stm32n6_vrefbuf_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->desc = "STM32N6 voltage reference buffer";
    dc->vmsd = &vmstate_stm32n6_vrefbuf;
    rc->phases.hold = stm32n6_vrefbuf_reset_hold;
}

static const TypeInfo stm32n6_vrefbuf_types[] = {
    {
        .name = TYPE_STM32N6_VREFBUF,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(Stm32n6VrefbufState),
        .instance_init = stm32n6_vrefbuf_init,
        .class_init = stm32n6_vrefbuf_class_init,
    },
};

DEFINE_TYPES(stm32n6_vrefbuf_types)
