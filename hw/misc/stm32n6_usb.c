/*
 * STM32N6 USB HS PHY controller
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 * See the COPYING file in the top-level directory.
 *
 * The device-mode OTG cores themselves are modelled in
 * hw/usb/stm32n6_udc.c; this file holds only the shared HS PHY block.
 *
 * USB HS PHY controller: three plain RW registers. The CMSIS header
 * declares no read-only PLL-ready or lock bit in USBPHYC_CR (its bits
 * RETENABLEN1, AUTORSMENB1, CMN, FSEL, OTGDISABLE0, DRVVBUS0 and
 * SELOTGDBG are all control bits), so there is nothing to force to 1:
 * the BSP sequence clearing FSEL then writing
 * OTGDISABLE0 | FSEL=2 | CMN | enable back reads exactly what it wrote.
 */

#include "qemu/osdep.h"
#include "hw/core/sysbus.h"
#include "migration/vmstate.h"
#include "qemu/log.h"

#include "hw/misc/stm32n6_usb.h"

static uint64_t stm32n6_usb_phyc_read(void *opaque, hwaddr addr,
                                      unsigned size)
{
    Stm32n6UsbPhycState *s = opaque;

    switch (addr) {
    case 0x00:
        return s->cr;
    case 0x04:
        return s->trim1cr;
    case 0x08:
        return s->trim2cr;
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "%s: bad read at 0x%"
                      HWADDR_PRIx "\n", __func__, addr);
        return 0;
    }
}

static void stm32n6_usb_phyc_write(void *opaque, hwaddr addr, uint64_t value,
                                   unsigned size)
{
    Stm32n6UsbPhycState *s = opaque;
    uint32_t v = value;

    switch (addr) {
    case 0x00:
        s->cr = v;
        break;
    case 0x04:
        s->trim1cr = v;
        break;
    case 0x08:
        s->trim2cr = v;
        break;
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "%s: bad write at 0x%"
                      HWADDR_PRIx "\n", __func__, addr);
        break;
    }
}

static const MemoryRegionOps stm32n6_usb_phyc_ops = {
    .read = stm32n6_usb_phyc_read,
    .write = stm32n6_usb_phyc_write,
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

static void stm32n6_usb_phyc_reset_hold(Object *obj, ResetType type)
{
    Stm32n6UsbPhycState *s = STM32N6_USBPHYC(obj);

    s->cr = 0;
    s->trim1cr = 0;
    s->trim2cr = 0;
}

static const VMStateDescription vmstate_stm32n6_usb_phyc = {
    .name = TYPE_STM32N6_USBPHYC,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(cr, Stm32n6UsbPhycState),
        VMSTATE_UINT32(trim1cr, Stm32n6UsbPhycState),
        VMSTATE_UINT32(trim2cr, Stm32n6UsbPhycState),
        VMSTATE_END_OF_LIST(),
    },
};

static void stm32n6_usb_phyc_init(Object *obj)
{
    Stm32n6UsbPhycState *s = STM32N6_USBPHYC(obj);

    memory_region_init_io(&s->mmio, obj, &stm32n6_usb_phyc_ops, s,
                          TYPE_STM32N6_USBPHYC, STM32N6_USBPHYC_MMIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mmio);
}

static void stm32n6_usb_phyc_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->desc = "STM32N6 USB HS PHY controller";
    dc->vmsd = &vmstate_stm32n6_usb_phyc;
    rc->phases.hold = stm32n6_usb_phyc_reset_hold;
}

static const TypeInfo stm32n6_usb_types[] = {
    {
        .name = TYPE_STM32N6_USBPHYC,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(Stm32n6UsbPhycState),
        .instance_init = stm32n6_usb_phyc_init,
        .class_init = stm32n6_usb_phyc_class_init,
    },
};

DEFINE_TYPES(stm32n6_usb_types)
