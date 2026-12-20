/*
 * STM32N6 DLYB (variable delay block for the SDMMC receive path)
 *
 * Copyright (c) 2026 QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 * See the COPYING file in the top-level directory.
 *
 * Model of the programmable delay block of RM0486 chapter 31, one instance
 * per SDMMC (DLYBSD1 for SDMMC1, DLYBSD2 for SDMMC2). Offsets, bit positions
 * and reset values follow DLYB_TypeDef and the SDMMC_DLL_* / SDMMC_RX_TAP_SEL
 * macros of the ST CMSIS device header stm32n657xx.h and RM0486 table 237.
 *
 * What is modelled
 * ----------------
 * CFG is read/write over its writable fields only: RM0486 30.5.x / 31.5.1
 * marks bits 31:23 and 15:7 "reserved, must be kept at reset value", so those
 * bits keep the 0x00400000 reset pattern whatever the guest writes. STATUS is
 * read-only and composed:
 *
 *   DLL_LOCK      the DLL is locked to the input frequency. In lock mode
 *                 (DLL_BYP_EN = 0) the model asserts it once DLL_EN = 1 (ready
 *                 semantics without simulating the lock delay); in bypass /
 *                 pure-delay mode (DLL_BYP_EN = 1) the hardware runs no lock
 *                 sequence (RM 31.4.3), so DLL_LOCK stays 0, as it does for
 *                 the reserved bypass command DLL_BYP_CMD = 0.
 *   RX_TAP_SEL_ACK  always set: RX_TAP_SEL is applied immediately, there is no
 *                 delay-line settling state (also the reset value of the bit).
 *
 * There is no timing anywhere in this device: no timer, no clock, no busy
 * window, so no guest poll can spin. DLL_EN, DLL_BYP_EN, DLL_BYP_CMD,
 * DLL_ANTIGLITCH_EN and RX_TAP_SEL are recorded for the guest and for a
 * downstream clock model; the phase they select is not applied to any simulated
 * clock because the DLYB input clock (dll_clk / SDMMC_CK feedback) and its
 * delayed output (FB_CLK, the SDMMC sdmmc_fb_ck receive clock) are not
 * simulated as signals. CLKCR.SELCLKRX = 10 in the SDMMC model is the guest's
 * view of that connection.
 *
 * The TX delay line (tx_ip_clk / tx_op_clk / tx_ph_select) is not connected on
 * this part (RM table 235: "Not used") and is not modelled; there is no
 * TX-phase register in DLYBSD_CFG either.
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "migration/vmstate.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/registerfields.h"
#include "hw/misc/stm32n6_dlyb.h"

/* DLYBSD_CFG: 0x00 per stm32n657xx.h */
REG32(CFG, STM32N6_DLYB_CFG)
    FIELD(CFG, DLL_EN, 0, 1)           /* DLL enable (lock mode) */
    FIELD(CFG, RX_TAP_SEL, 1, 6)       /* RX delay, 1/32 clock period steps */
    FIELD(CFG, DLL_BYP_EN, 16, 1)      /* 0: lock mode, 1: pure delay */
    FIELD(CFG, DLL_BYP_CMD, 17, 5)     /* pass gates activated in bypass mode */
    FIELD(CFG, DLL_ANTIGLITCH_EN, 22, 1)
/* DLYBSD_STATUS: 0x04 per stm32n657xx.h (read-only) */
REG32(STATUS, STM32N6_DLYB_STATUS)
    FIELD(STATUS, DLL_LOCK, 0, 1)
    FIELD(STATUS, RX_TAP_SEL_ACK, 1, 1)

/* Bits the guest may change; everything else keeps the reset pattern. */
#define CFG_WRITABLE_MASK  (R_CFG_DLL_EN_MASK | R_CFG_RX_TAP_SEL_MASK | \
                            R_CFG_DLL_BYP_EN_MASK | R_CFG_DLL_BYP_CMD_MASK | \
                            R_CFG_DLL_ANTIGLITCH_EN_MASK)

static uint32_t stm32n6_dlyb_status(const Stm32n6DlybState *s)
{
    /* RX_TAP_SEL_ACK is the reset value of STATUS (0x00000002): always set */
    uint32_t v = STM32N6_DLYB_STATUS_RESET & R_STATUS_RX_TAP_SEL_ACK_MASK;
    bool bypass = FIELD_EX32(s->cfg, CFG, DLL_BYP_EN) != 0;

    /*
     * RM0486 31.5.2: DLL_LOCK indicates the DLL is locked to the input
     * frequency. That lock sequence exists only in lock mode with DLL_EN = 1;
     * bypass mode runs no lock sequence and DLL_BYP_CMD = 0 is reserved.
     */
    if (!bypass && FIELD_EX32(s->cfg, CFG, DLL_EN)) {
        v |= R_STATUS_DLL_LOCK_MASK;
    }
    return v;
}

static uint64_t stm32n6_dlyb_read(void *opaque, hwaddr addr,
                                  unsigned int size)
{
    Stm32n6DlybState *s = opaque;

    switch (addr) {
    case A_CFG:
        return s->cfg;
    case A_STATUS:
        return stm32n6_dlyb_status(s);
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "%s: bad read offset 0x%"
                      HWADDR_PRIx "\n", __func__, addr);
        return 0;
    }
}

static void stm32n6_dlyb_write(void *opaque, hwaddr addr, uint64_t val64,
                               unsigned int size)
{
    Stm32n6DlybState *s = opaque;
    const uint32_t value = val64;

    switch (addr) {
    case A_CFG:
        /* reserved fields keep their reset value (RM0486 31.5.1) */
        s->cfg = (value & CFG_WRITABLE_MASK) |
                 (STM32N6_DLYB_CFG_RESET & ~CFG_WRITABLE_MASK);
        if ((value & R_CFG_DLL_BYP_EN_MASK) &&
            FIELD_EX32(value, CFG, DLL_BYP_CMD) == 0) {
            /*
             * RM0486 31.4.5: DLL_BYP_CMD = 0 is reserved and must not be used
             * in bypass mode; recorded, it selects no pass gate in hardware.
             */
            qemu_log_mask(LOG_GUEST_ERROR,
                          "%s: bypass mode with DLL_BYP_CMD = 0\n", __func__);
        }
        return;
    case A_STATUS:
        qemu_log_mask(LOG_GUEST_ERROR,
                      "%s: STATUS is read-only\n", __func__);
        return;
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "%s: bad write offset 0x%"
                      HWADDR_PRIx "\n", __func__, addr);
        return;
    }
}

static const MemoryRegionOps stm32n6_dlyb_ops = {
    .read = stm32n6_dlyb_read,
    .write = stm32n6_dlyb_write,
    .endianness = DEVICE_NATIVE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
        .unaligned = false
    },
    .impl = {
        .min_access_size = 4,
        .max_access_size = 4,
        .unaligned = false
    },
};

static void stm32n6_dlyb_reset_hold(Object *obj, ResetType type)
{
    Stm32n6DlybState *s = STM32N6_DLYB(obj);

    /* RM0486 table 237: CFG resets to 0x00400000 (antiglitch logic enabled). */
    s->cfg = STM32N6_DLYB_CFG_RESET;
}

static void stm32n6_dlyb_init(Object *obj)
{
    Stm32n6DlybState *s = STM32N6_DLYB(obj);

    memory_region_init_io(&s->mmio, obj, &stm32n6_dlyb_ops, s,
                          TYPE_STM32N6_DLYB, STM32N6_DLYB_MMIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mmio);
}

static const Property stm32n6_dlyb_properties[] = {
    DEFINE_PROP_UINT8("instance", Stm32n6DlybState, instance, 1),
};

static const VMStateDescription vmstate_stm32n6_dlyb = {
    .name = TYPE_STM32N6_DLYB,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (VMStateField[]) {
        VMSTATE_UINT32(cfg, Stm32n6DlybState),
        VMSTATE_END_OF_LIST()
    }
};

static void stm32n6_dlyb_realize(DeviceState *dev, Error **errp)
{
    Stm32n6DlybState *s = STM32N6_DLYB(dev);

    if (s->instance != 1 && s->instance != 2) {
        error_setg(errp, "%s: 'instance' must be 1 (DLYBSD1) or 2 (DLYBSD2)",
                   TYPE_STM32N6_DLYB);
        return;
    }
}

static void stm32n6_dlyb_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->desc = "STM32N6 DLYB (SDMMC receive-path variable delay block)";
    dc->vmsd = &vmstate_stm32n6_dlyb;
    dc->realize = stm32n6_dlyb_realize;
    device_class_set_props(dc, stm32n6_dlyb_properties);
    rc->phases.hold = stm32n6_dlyb_reset_hold;
}

static const TypeInfo stm32n6_dlyb_types[] = {
    {
        .name           = TYPE_STM32N6_DLYB,
        .parent         = TYPE_SYS_BUS_DEVICE,
        .instance_size  = sizeof(Stm32n6DlybState),
        .instance_init  = stm32n6_dlyb_init,
        .class_init     = stm32n6_dlyb_class_init,
    },
};

DEFINE_TYPES(stm32n6_dlyb_types)
