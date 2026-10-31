/*
 * STM32N6 GPIO (General Purpose Input/Output)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 * See the COPYING file in the top-level directory.
 */

/*
 * The register layout is taken from the STMicroelectronics CMSIS device
 * header Include/stm32n657xx.h (GPIO_TypeDef).
 *
 * This is a "not bit-exact" model: only MODER, IDR, ODR and BSRR carry
 * behaviour, every other register simply stores what the guest wrote.
 * In particular, the real hardware BRR also clears ODR bits, LCKR locks
 * the pin configuration and the delay/advanced-configuration registers
 * shape the pin timing: none of that is modelled here.
 *
 * Pins configured in input (MODER = 0b00) or alternate-function
 * (MODER = 0b10) mode read their pad level from the device anonymous
 * input GPIO line of the same index (on real hardware the input
 * monitor is connected in every mode, but output-mode pins are
 * modelled from ODR); the other pins read back the ODR bit. Every ODR
 * change (ODR or BSRR write) is propagated to the device anonymous
 * output GPIO line of the same index.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "hw/gpio/stm32n6_gpio.h"
#include "hw/core/irq.h"
#include "hw/core/clock.h"
#include "hw/core/qdev-clock.h"
#include "hw/core/qdev.h"
#include "hw/core/qdev-properties.h"
#include "migration/vmstate.h"

#define GPIO_MODER      0x00
#define GPIO_OTYPER     0x04
#define GPIO_OSPEEDR    0x08
#define GPIO_PUPDR      0x0C
#define GPIO_IDR        0x10
#define GPIO_ODR        0x14
#define GPIO_BSRR       0x18
#define GPIO_LCKR       0x1C
#define GPIO_AFRL       0x20
#define GPIO_AFRH       0x24
#define GPIO_BRR        0x28
#define GPIO_SECCFGR    0x30
#define GPIO_PRIVCFGR   0x34
#define GPIO_RCFGLOCKR  0x38
#define GPIO_DELAYRL    0x40
#define GPIO_DELAYRH    0x44
#define GPIO_ADVCFGRL   0x48
#define GPIO_ADVCFGRH   0x4C

/* the port drives/reads 16 pins: bits 16..31 of the port registers are reserved */
#define PINS_MASK       0xFFFF

/* MODER pin mode field values for input and alternate function mode */
#define PIN_MODE_INPUT  0x0
#define PIN_MODE_AF     0x2

static bool pin_reads_pad(Stm32n6GpioState *s, unsigned pin)
{
    switch (extract32(s->moder, 2 * pin, 2)) {
    case PIN_MODE_INPUT:
    case PIN_MODE_AF:
        return true;
    default:
        return false;
    }
}

/*
 * Recompute IDR: pins in input or AF mode take the level of the
 * corresponding input line, the other pins read back their ODR bit.
 */
static void update_gpio_idr(Stm32n6GpioState *s)
{
    uint32_t idr = 0;

    for (int i = 0; i < STM32N6_GPIO_NUM_PINS; i++) {
        if (pin_reads_pad(s, i)) {
            if (extract32(s->input_level, i, 1)) {
                idr |= (1 << i);
            }
        } else if (s->odr & (1 << i)) {
            idr |= (1 << i);
        }
    }
    s->idr = idr;
}

/*
 * Drive the output GPIO lines with the new ODR, only the pins whose level
 * changed are pulsed.
 */
static void update_gpio_outputs(Stm32n6GpioState *s, uint32_t old_odr)
{
    for (int i = 0; i < STM32N6_GPIO_NUM_PINS; i++) {
        int old_level = extract32(old_odr, i, 1);
        int new_level = extract32(s->odr, i, 1);

        if (old_level != new_level) {
            qemu_set_irq(s->output[i], new_level);
        }
    }
}

static void set_gpio_odr(Stm32n6GpioState *s, uint32_t odr)
{
    uint32_t old_odr = s->odr;

    s->odr = odr & PINS_MASK;
    if (s->odr != old_odr) {
        update_gpio_outputs(s, old_odr);
    }
    update_gpio_idr(s);
}

static void stm32n6_gpio_reset_hold(Object *obj, ResetType type)
{
    Stm32n6GpioState *s = STM32N6_GPIO(obj);

    uint32_t old_odr = s->odr;

    s->moder = s->moder_reset;
    s->otyper = 0x00000000;
    s->ospeedr = s->ospeedr_reset;
    s->pupdr = s->pupdr_reset;
    s->idr = 0x00000000;
    s->odr = 0x00000000;
    s->bsrr = 0x00000000;
    s->lckr = 0x00000000;
    s->afrl = 0x00000000;
    s->afrh = 0x00000000;
    s->brr = 0x00000000;
    s->seccfgr = 0x00000000;
    s->privcfgr = 0x00000000;
    s->rcfglockr = 0x00000000;
    s->delayrl = 0x00000000;
    s->delayrh = 0x00000000;
    s->advcfgl = 0x00000000;
    s->advcfgr = 0x00000000;

    /* input_level is driven by the external world: it survives reset. */
    update_gpio_idr(s);
    update_gpio_outputs(s, old_odr);
}

static void stm32n6_gpio_set(void *opaque, int line, int level)
{
    Stm32n6GpioState *s = opaque;

    assert(line >= 0 && line < STM32N6_GPIO_NUM_PINS);

    if (level) {
        s->input_level |= (1 << line);
    } else {
        s->input_level &= ~(1 << line);
    }
    update_gpio_idr(s);
}

static void stm32n6_gpio_write(void *opaque, hwaddr addr,
                               uint64_t val64, unsigned int size)
{
    Stm32n6GpioState *s = opaque;

    uint32_t value = val64;

    switch (addr) {
    case GPIO_MODER:
        s->moder = value;
        update_gpio_idr(s);
        return;
    case GPIO_IDR:
        qemu_log_mask(LOG_UNIMP, "%s: GPIO->IDR is read-only\n", __func__);
        return;
    case GPIO_ODR:
        set_gpio_odr(s, value);
        return;
    case GPIO_BSRR: {
        uint32_t bits_to_reset = (value & ~PINS_MASK) >> STM32N6_GPIO_NUM_PINS;
        uint32_t bits_to_set = value & PINS_MASK;
        uint32_t odr = s->odr & PINS_MASK;

        s->bsrr = value;
        /* If both BSx and BRx are set, BSx has priority. */
        odr &= ~bits_to_reset;
        odr |= bits_to_set;
        set_gpio_odr(s, odr);
        return;
    }
    case GPIO_OTYPER:
        s->otyper = value & PINS_MASK;
        return;
    case GPIO_OSPEEDR:
        s->ospeedr = value;
        return;
    case GPIO_PUPDR:
        s->pupdr = value;
        return;
    case GPIO_LCKR:
        qemu_log_mask(LOG_UNIMP,
                      "%s: Locking port bits configuration isn't supported\n",
                      __func__);
        s->lckr = value & PINS_MASK;
        return;
    case GPIO_AFRL:
        s->afrl = value;
        return;
    case GPIO_AFRH:
        s->afrh = value;
        return;
    case GPIO_BRR:
        qemu_log_mask(LOG_UNIMP,
                      "%s: GPIO->BRR doesn't clear the output data\n",
                      __func__);
        s->brr = value & PINS_MASK;
        return;
    case GPIO_SECCFGR:
        s->seccfgr = value & PINS_MASK;
        return;
    case GPIO_PRIVCFGR:
        s->privcfgr = value & PINS_MASK;
        return;
    case GPIO_RCFGLOCKR:
        s->rcfglockr = value & PINS_MASK;
        return;
    case GPIO_DELAYRL:
        s->delayrl = value;
        return;
    case GPIO_DELAYRH:
        s->delayrh = value;
        return;
    case GPIO_ADVCFGRL:
        s->advcfgl = value;
        return;
    case GPIO_ADVCFGRH:
        s->advcfgr = value;
        return;
    default:
        qemu_log_mask(LOG_GUEST_ERROR,
                      "%s: Bad offset 0x%" HWADDR_PRIx "\n", __func__, addr);
        return;
    }
}

static uint64_t stm32n6_gpio_read(void *opaque, hwaddr addr,
                                  unsigned int size)
{
    Stm32n6GpioState *s = opaque;

    switch (addr) {
    case GPIO_MODER:
        return s->moder;
    case GPIO_OTYPER:
        return s->otyper;
    case GPIO_OSPEEDR:
        return s->ospeedr;
    case GPIO_PUPDR:
        return s->pupdr;
    case GPIO_IDR:
        update_gpio_idr(s);
        return s->idr;
    case GPIO_ODR:
        return s->odr;
    case GPIO_BSRR:
        return s->bsrr;
    case GPIO_LCKR:
        return s->lckr;
    case GPIO_AFRL:
        return s->afrl;
    case GPIO_AFRH:
        return s->afrh;
    case GPIO_BRR:
        return s->brr;
    case GPIO_SECCFGR:
        return s->seccfgr;
    case GPIO_PRIVCFGR:
        return s->privcfgr;
    case GPIO_RCFGLOCKR:
        return s->rcfglockr;
    case GPIO_DELAYRL:
        return s->delayrl;
    case GPIO_DELAYRH:
        return s->delayrh;
    case GPIO_ADVCFGRL:
        return s->advcfgl;
    case GPIO_ADVCFGRH:
        return s->advcfgr;
    default:
        qemu_log_mask(LOG_GUEST_ERROR,
                      "%s: Bad offset 0x%" HWADDR_PRIx "\n", __func__, addr);
        return 0;
    }
}

static const MemoryRegionOps stm32n6_gpio_ops = {
    .read = stm32n6_gpio_read,
    .write = stm32n6_gpio_write,
    .endianness = DEVICE_NATIVE_ENDIAN,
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

static void stm32n6_gpio_init(Object *obj)
{
    Stm32n6GpioState *s = STM32N6_GPIO(obj);

    memory_region_init_io(&s->mmio, obj, &stm32n6_gpio_ops, s,
                          TYPE_STM32N6_GPIO, 0x400);

    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mmio);

    qdev_init_gpio_out(DEVICE(obj), s->output, STM32N6_GPIO_NUM_PINS);
    qdev_init_gpio_in(DEVICE(obj), stm32n6_gpio_set, STM32N6_GPIO_NUM_PINS);

    s->clk = qdev_init_clock_in(DEVICE(s), "clk", NULL, s, 0);
}

static const VMStateDescription vmstate_stm32n6_gpio = {
    .name = TYPE_STM32N6_GPIO,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (VMStateField[]){
        VMSTATE_UINT32(moder, Stm32n6GpioState),
        VMSTATE_UINT32(otyper, Stm32n6GpioState),
        VMSTATE_UINT32(ospeedr, Stm32n6GpioState),
        VMSTATE_UINT32(pupdr, Stm32n6GpioState),
        VMSTATE_UINT32(idr, Stm32n6GpioState),
        VMSTATE_UINT32(odr, Stm32n6GpioState),
        VMSTATE_UINT32(bsrr, Stm32n6GpioState),
        VMSTATE_UINT32(lckr, Stm32n6GpioState),
        VMSTATE_UINT32(afrl, Stm32n6GpioState),
        VMSTATE_UINT32(afrh, Stm32n6GpioState),
        VMSTATE_UINT32(brr, Stm32n6GpioState),
        VMSTATE_UINT32(seccfgr, Stm32n6GpioState),
        VMSTATE_UINT32(privcfgr, Stm32n6GpioState),
        VMSTATE_UINT32(rcfglockr, Stm32n6GpioState),
        VMSTATE_UINT32(delayrl, Stm32n6GpioState),
        VMSTATE_UINT32(delayrh, Stm32n6GpioState),
        VMSTATE_UINT32(advcfgl, Stm32n6GpioState),
        VMSTATE_UINT32(advcfgr, Stm32n6GpioState),
        VMSTATE_UINT32(input_level, Stm32n6GpioState),
        VMSTATE_CLOCK(clk, Stm32n6GpioState),
        VMSTATE_END_OF_LIST()
    }
};

static const Property stm32n6_gpio_properties[] = {
    DEFINE_PROP_UINT32("mode-reset", Stm32n6GpioState, moder_reset, 0),
    DEFINE_PROP_UINT32("ospeed-reset", Stm32n6GpioState, ospeedr_reset, 0),
    DEFINE_PROP_UINT32("pupd-reset", Stm32n6GpioState, pupdr_reset, 0),
};

static void stm32n6_gpio_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    device_class_set_props(dc, stm32n6_gpio_properties);
    dc->vmsd = &vmstate_stm32n6_gpio;
    rc->phases.hold = stm32n6_gpio_reset_hold;
}

static const TypeInfo stm32n6_gpio_types[] = {
    {
        .name = TYPE_STM32N6_GPIO,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(Stm32n6GpioState),
        .instance_init = stm32n6_gpio_init,
        .class_init = stm32n6_gpio_class_init,
    },
};

DEFINE_TYPES(stm32n6_gpio_types)
