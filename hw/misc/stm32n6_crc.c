/*
 * STM32N6 cyclic redundancy check calculation unit (CRC)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 * See the COPYING file in the top-level directory.
 *
 * See include/hw/misc/stm32n6_crc.h for the modelled register map and the
 * documented I/O reversal semantics (RM0486 chapter 26).
 */

#include "qemu/osdep.h"
#include "hw/core/sysbus.h"
#include "migration/vmstate.h"

#include "hw/misc/stm32n6_crc.h"

/* CRC width in bits for a POLYSIZE field value. */
static unsigned stm32n6_crc_width(uint32_t cr)
{
    switch ((cr & STM32N6_CRC_CR_POLYSIZE) >> 3) {
    case 0:
        return 32;
    case 1:
        return 16;
    case 2:
        return 8;
    default:
        return 7;
    }
}

/* Reverse the low @n bits of @v (n <= 32). */
static uint32_t stm32n6_crc_rev_bits(uint32_t v, unsigned n)
{
    uint32_t out = 0;
    unsigned i;

    for (i = 0; i < n; i++) {
        out = (out << 1) | ((v >> i) & 1);
    }
    return out;
}

static uint32_t stm32n6_crc_rev_bytes(uint32_t v)
{
    return ((v & 0xFFU) << 24) | ((v & 0xFF00U) << 8) |
           ((v >> 8) & 0xFF00U) | ((v >> 24) & 0xFFU);
}

static uint32_t stm32n6_crc_rev_halfwords(uint32_t v)
{
    return (v >> 16) | (v << 16);
}

/* Reverse the bits of every byte of the low @size bytes of @v. */
static uint32_t stm32n6_crc_rev_bits_by_byte(uint32_t v, unsigned size)
{
    uint32_t out = 0;
    unsigned i;

    for (i = 0; i < size; i++) {
        out |= stm32n6_crc_rev_bits((v >> (i * 8)) & 0xFF, 8) << (i * 8);
    }
    return out;
}

/*
 * Input data preparation (RM0486 26.3.3). @v is the raw right-aligned
 * bus value of @size bytes. Bit-level reversal (RTYPE_IN = 0) is applied
 * inside the written unit so a byte write never invents bits above it.
 */
static uint32_t stm32n6_crc_rev_in(Stm32n6CrcState *s, uint32_t v,
                                   unsigned size)
{
    uint32_t rev = (s->cr & STM32N6_CRC_CR_REV_IN) >> 5;

    if (rev == 0) {
        return v;
    }
    if (s->cr & STM32N6_CRC_CR_RTYPE_IN) {
        /* unit-level: half-word swap / byte swap within the word */
        if (rev == 1) {
            return stm32n6_crc_rev_halfwords(v);
        }
        return rev == 2 ? stm32n6_crc_rev_bytes(v) : v;
    }
    /* bit-level reversal */
    switch (rev) {
    case 1:
        return stm32n6_crc_rev_bits_by_byte(v, size);
    case 2:
        if (size == 1) {
            return v;
        }
        if (size == 2) {
            return stm32n6_crc_rev_bits(v, 16);
        }
        return (stm32n6_crc_rev_bits(v >> 16, 16) << 16) |
               stm32n6_crc_rev_bits(v & 0xFFFF, 16);
    default:
        /* reverse bits of the unit (full word for word writes) */
        return stm32n6_crc_rev_bits(v, size * 8);
    }
}

/* Output data reversal applied on DR reads. */
static uint32_t stm32n6_crc_rev_out(Stm32n6CrcState *s, uint32_t v)
{
    uint32_t rev = (s->cr & STM32N6_CRC_CR_REV_OUT) >> 7;

    if (rev == 0) {
        return v;
    }
    if (s->cr & STM32N6_CRC_CR_RTYPE_OUT) {
        if (rev == 1) {
            return stm32n6_crc_rev_halfwords(v);
        }
        return rev == 2 ? stm32n6_crc_rev_bytes(v) : v;
    }
    /* bit level: only 01 does anything (0x11223344 -> 0x22CC4488) */
    return rev == 1 ? stm32n6_crc_rev_bits(v, 32) : v;
}

/*
 * Feed @nbits bits of @data (MSB of the unit first) into the
 * accumulator: MSB-first serial CRC of the configured width, no final
 * XOR. Matches the documented default polynomial 0x04C11DB7 / init
 * 0xFFFFFFFF computation.
 */
static void stm32n6_crc_feed(Stm32n6CrcState *s, uint32_t data,
                             unsigned nbits)
{
    unsigned width = stm32n6_crc_width(s->cr);
    uint32_t mask = width == 32 ? 0xFFFFFFFFU : ((1U << width) - 1);
    uint32_t pol = s->pol & mask;
    unsigned i;

    for (i = 0; i < nbits; i++) {
        uint32_t bit = (data >> (nbits - 1 - i)) & 1;
        uint32_t out = ((s->dr >> (width - 1)) ^ bit) & 1;

        s->dr = (s->dr << 1) & mask;
        if (out) {
            s->dr ^= pol;
        }
    }
}

static uint64_t stm32n6_crc_read(void *opaque, hwaddr offset,
                                 unsigned size)
{
    Stm32n6CrcState *s = STM32N6_CRC(opaque);

    switch (offset) {
    case STM32N6_CRC_DR: {
        uint32_t val = stm32n6_crc_rev_out(s, s->dr);

        /* right-aligned sub-word reads of the result */
        return size == 4 ? val : val & ((1U << (size * 8)) - 1);
    }
    case STM32N6_CRC_IDR:
        return s->idr;
    case STM32N6_CRC_CR:
        /* RESET is "rs": always reads back as 0 */
        return s->cr & ~STM32N6_CRC_CR_RESET;
    case STM32N6_CRC_INIT:
        return s->init;
    case STM32N6_CRC_POL:
        return s->pol;
    default:
        return 0;
    }
}

static void stm32n6_crc_write(void *opaque, hwaddr offset, uint64_t value,
                              unsigned size)
{
    Stm32n6CrcState *s = STM32N6_CRC(opaque);
    uint32_t v = (uint32_t)value;

    switch (offset) {
    case STM32N6_CRC_DR:
        if (size < 4 && (s->cr & STM32N6_CRC_CR_RTYPE_IN)) {
            /* non-word accesses are ignored when RTYPE_IN is set */
            return;
        }
        stm32n6_crc_feed(s, stm32n6_crc_rev_in(s, v, size), size * 8);
        return;
    case STM32N6_CRC_IDR:
        if (size == 4) {
            s->idr = v;
        }
        return;
    case STM32N6_CRC_CR:
        s->cr = v & ~STM32N6_CRC_CR_RESET;
        if (v & STM32N6_CRC_CR_RESET) {
            s->dr = s->init;
        }
        return;
    case STM32N6_CRC_INIT:
        if (size == 4) {
            s->init = v;
            /* DR is automatically initialized on an INIT write */
            s->dr = v;
        }
        return;
    case STM32N6_CRC_POL:
        if (size == 4) {
            s->pol = v;
        }
        return;
    default:
        /* reserved space: read-only zero */
        return;
    }
}

static const MemoryRegionOps stm32n6_crc_ops = {
    .read = stm32n6_crc_read,
    .write = stm32n6_crc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 1,
        .max_access_size = 4,
        .unaligned = false,
    },
    .impl = {
        .min_access_size = 1,
        .max_access_size = 4,
    },
};

static void stm32n6_crc_init(Object *obj)
{
    Stm32n6CrcState *s = STM32N6_CRC(obj);

    memory_region_init_io(&s->mmio, obj, &stm32n6_crc_ops, s,
                          TYPE_STM32N6_CRC, STM32N6_CRC_MMIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mmio);
}

static const VMStateDescription vmstate_stm32n6_crc = {
    .name = TYPE_STM32N6_CRC,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(dr, Stm32n6CrcState),
        VMSTATE_UINT32(idr, Stm32n6CrcState),
        VMSTATE_UINT32(cr, Stm32n6CrcState),
        VMSTATE_UINT32(init, Stm32n6CrcState),
        VMSTATE_UINT32(pol, Stm32n6CrcState),
        VMSTATE_END_OF_LIST(),
    },
};

static void stm32n6_crc_reset_hold(Object *obj, ResetType type)
{
    Stm32n6CrcState *s = STM32N6_CRC(obj);

    s->dr = STM32N6_CRC_DR_RESET;
    s->idr = 0;
    s->cr = 0;
    s->init = STM32N6_CRC_INIT_RESET;
    s->pol = STM32N6_CRC_POL_RESET;
}

static void stm32n6_crc_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->desc = "STM32N6 CRC calculation unit";
    dc->vmsd = &vmstate_stm32n6_crc;
    rc->phases.hold = stm32n6_crc_reset_hold;
}

static const TypeInfo stm32n6_crc_types[] = {
    {
        .name = TYPE_STM32N6_CRC,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(Stm32n6CrcState),
        .instance_init = stm32n6_crc_init,
        .class_init = stm32n6_crc_class_init,
    },
};

DEFINE_TYPES(stm32n6_crc_types)
