/*
 * STM32N6 XSPI (extended / octal SPI) external memory controller
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 * See the COPYING file in the top-level directory.
 *
 * Simplified model of the STM32N6 XSPI IP (three instances on the N6:
 * XSPI1 / XSPI2 / XSPI3). Register offsets follow XSPI_TypeDef in the ST
 * CMSIS device header stm32n657xx.h. The model is a register file with a
 * constant status register: it satisfies driver bring-up (configure the
 * device, poll SR, "complete" the transfer) without modelling flash.
 *
 *  - There is no external flash, no FIFO and no memory-mapped window:
 *    every transfer "completes immediately", so SR reads the constant TCF
 *    (transfer complete, BUSY 0, FIFO level 0) and FCR clears nothing that
 *    lasts. DR writes are dropped and DR reads return 0.
 *  - Configuration registers (CCR / TCR / IR / ABR, DCR1..DCR4, the wrap
 *    and write sets, DLR / AR, the polling registers, HLCR and the
 *    calibration block) are plain RW, reset 0.
 *  - CR bit 27 is a model-defined soft reset: a write with the bit set
 *    clears every register except the (constant) SR. The CMSIS CR bit map
 *    has no software-reset field; bit 27 is reserved there.
 *  - Interrupts are never raised: with SR constant, honouring TCIE would
 *    storm the guest, so the "irq" line stays low.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/core/irq.h"
#include "hw/core/registerfields.h"
#include "migration/vmstate.h"
#include "hw/misc/stm32n6_xspi.h"

/*
 * Model extension, not a CMSIS field: CMSIS defines no software reset in
 * XSPI_CR. Bit 27 is reserved in the CMSIS bit map (between NOPREF_AXI at
 * 26 and FMODE at 28) and is taken here as the soft-reset request.
 */
FIELD(XSPI_CR, SOFTRESET, 27, 1);

/* SR is constant: transfer complete + FIFO threshold flag, BUSY/FLEVEL 0. */
FIELD(XSPI_SR, TCF, 1, 1);
FIELD(XSPI_SR, FTF, 2, 1);
#define XSPI_SR_VALUE (R_XSPI_SR_TCF_MASK | R_XSPI_SR_FTF_MASK)

/*
 * True for the offsets of the plain RW registers. SR, FCR and DR have
 * special read/write semantics and are handled by the callers.
 */
static bool stm32n6_xspi_is_rw(hwaddr addr)
{
    switch (addr) {
    case STM32N6_XSPI_CR:
    case STM32N6_XSPI_DCR1:
    case STM32N6_XSPI_DCR2:
    case STM32N6_XSPI_DCR3:
    case STM32N6_XSPI_DCR4:
    case STM32N6_XSPI_DLR:
    case STM32N6_XSPI_AR:
    case STM32N6_XSPI_PSMKR:
    case STM32N6_XSPI_PSMAR:
    case STM32N6_XSPI_PIR:
    case STM32N6_XSPI_CCR:
    case STM32N6_XSPI_TCR:
    case STM32N6_XSPI_IR:
    case STM32N6_XSPI_ABR:
    case STM32N6_XSPI_LPTR:
    case STM32N6_XSPI_WPCCR:
    case STM32N6_XSPI_WPTCR:
    case STM32N6_XSPI_WPIR:
    case STM32N6_XSPI_WPABR:
    case STM32N6_XSPI_WCCR:
    case STM32N6_XSPI_WTCR:
    case STM32N6_XSPI_WIR:
    case STM32N6_XSPI_WABR:
    case STM32N6_XSPI_HLCR:
    case STM32N6_XSPI_CALFCR:
    case STM32N6_XSPI_CALMR:
    case STM32N6_XSPI_CALSOR:
    case STM32N6_XSPI_CALSIR:
        return true;
    default:
        return false;
    }
}

static uint64_t stm32n6_xspi_read(void *opaque, hwaddr addr, unsigned size)
{
    Stm32n6XspiState *s = opaque;

    switch (addr) {
    case STM32N6_XSPI_SR:
        /* Transfers complete immediately: TCF set, BUSY clear. */
        return XSPI_SR_VALUE;
    case STM32N6_XSPI_FCR:
        /* Flag clear register: reads 0. */
        return 0;
    case STM32N6_XSPI_DR:
        /* Receive side of the data register: the FIFO is never filled. */
        return 0;
    default:
        break;
    }

    if (stm32n6_xspi_is_rw(addr)) {
        return s->regs[addr >> 2];
    }
    qemu_log_mask(LOG_GUEST_ERROR, "%s: bad read at 0x%"
                  HWADDR_PRIx "\n", __func__, addr);
    return 0;
}

static void stm32n6_xspi_write(void *opaque, hwaddr addr, uint64_t value,
                               unsigned size)
{
    Stm32n6XspiState *s = opaque;
    uint32_t v = (uint32_t)value;

    switch (addr) {
    case STM32N6_XSPI_CR:
        if (v & R_XSPI_CR_SOFTRESET_MASK) {
            /*
             * Soft reset: everything goes back to reset state; SR is not
             * stored, so the constant read value survives.
             */
            memset(s->regs, 0, sizeof(s->regs));
            return;
        }
        s->regs[STM32N6_XSPI_CR >> 2] = v;
        return;
    case STM32N6_XSPI_SR:
        /* Status register, writes have no effect. */
        return;
    case STM32N6_XSPI_FCR:
        /*
         * Write-1-to-clear of the status flags; SR is constant so the
         * write is accepted but clears nothing that lasts.
         */
        return;
    case STM32N6_XSPI_DR:
        /* Transmit side of the data register: accepted and dropped. */
        return;
    default:
        break;
    }

    if (stm32n6_xspi_is_rw(addr)) {
        s->regs[addr >> 2] = v;
        return;
    }
    qemu_log_mask(LOG_GUEST_ERROR, "%s: bad write at 0x%"
                  HWADDR_PRIx "\n", __func__, addr);
}

static const MemoryRegionOps stm32n6_xspi_ops = {
    .read = stm32n6_xspi_read,
    .write = stm32n6_xspi_write,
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

static void stm32n6_xspi_reset_hold(Object *obj, ResetType type)
{
    Stm32n6XspiState *s = STM32N6_XSPI(obj);

    memset(s->regs, 0, sizeof(s->regs));
    qemu_set_irq(s->irq[0], false);
}

static const VMStateDescription vmstate_stm32n6_xspi = {
    .name = TYPE_STM32N6_XSPI,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, Stm32n6XspiState,
                             STM32N6_XSPI_REG_COUNT),
        VMSTATE_END_OF_LIST()
    }
};

static void stm32n6_xspi_init(Object *obj)
{
    Stm32n6XspiState *s = STM32N6_XSPI(obj);

    memory_region_init_io(&s->mmio, obj, &stm32n6_xspi_ops, s,
                          TYPE_STM32N6_XSPI, STM32N6_XSPI_MMIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mmio);
    qdev_init_gpio_out_named(DEVICE(obj), s->irq, STM32N6_XSPI_IRQ_NAME, 1);
}

static void stm32n6_xspi_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->desc = "STM32N6 XSPI (extended SPI) controller";
    dc->vmsd = &vmstate_stm32n6_xspi;
    rc->phases.hold = stm32n6_xspi_reset_hold;
}

static const TypeInfo stm32n6_xspi_info = {
    .name = TYPE_STM32N6_XSPI,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(Stm32n6XspiState),
    .instance_init = stm32n6_xspi_init,
    .class_init = stm32n6_xspi_class_init,
};

static void stm32n6_xspi_register_types(void)
{
    type_register_static(&stm32n6_xspi_info);
}

type_init(stm32n6_xspi_register_types)
