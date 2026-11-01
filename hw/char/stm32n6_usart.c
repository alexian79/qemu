/*
 * STM32N6 USART (Universal Synchronous Asynchronous Receiver Transmitter)
 *
 * Copyright (c) 2026 QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 * See the COPYING file in the top-level directory.
 *
 * Heavily inspired by the stm32l4x5_usart device by Arnaud Minier and
 * Inès Varhol. The register ground truth is the USART_TypeDef struct in
 * the ST CMSIS header stm32n657xx.h (CR1/CR2/CR3/BRR/GTPR/RTOR/RQR/ISR/
 * ICR/RDR/TDR/PRESC at 0x00..0x2C).
 * This is a functional subset, NOT bit-exact:
 *  - TX is instantaneous: a TDR write pushes the byte to the chardev and
 *    ISR.TXE/ISR.TC are left set forever after ("always ready"); no busy
 *    state, no timers, no FIFO, no baud-rate/char-format propagation.
 *  - RX is a 1-byte holding register: a second byte before the first is
 *    read sets ORE and replaces the stored byte.
 *  - PE/FE/NE/IDLE and all other status flags are never raised (0).
 *  - Registers outside the modeled semantics are plain storage; writes
 *    are accepted and reads return the stored value.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "chardev/char-fe.h"
#include "migration/vmstate.h"
#include "hw/char/stm32n6_usart.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "hw/core/registerfields.h"

/* USART_CR1: 0x00 per stm32n657xx.h */
REG32(CR1, 0x00)
    FIELD(CR1, UE, 0, 1)     /* USART enable */
    FIELD(CR1, UESM, 1, 1)   /* USART enable in Stop mode */
    FIELD(CR1, RE, 2, 1)     /* Receiver enable */
    FIELD(CR1, TE, 3, 1)     /* Transmitter enable */
    FIELD(CR1, RXNEIE, 5, 1) /* RXNE interrupt enable */
/* USART_CR2: 0x04 per stm32n657xx.h (store-only) */
REG32(CR2, 0x04)
/* USART_CR3: 0x08 per stm32n657xx.h (store-only) */
REG32(CR3, 0x08)
/* USART_BRR: 0x0C per stm32n657xx.h (store-only) */
REG32(BRR, 0x0C)
/* USART_GTPR: 0x10 per stm32n657xx.h (store-only) */
REG32(GTPR, 0x10)
/* USART_RTOR: 0x14 per stm32n657xx.h (store-only) */
REG32(RTOR, 0x14)
/* USART_RQR: 0x18 per stm32n657xx.h (store-only) */
REG32(RQR, 0x18)
/* USART_ISR: 0x1C per stm32n657xx.h */
REG32(ISR, 0x1C)
    FIELD(ISR, PE, 0, 1)     /* Parity error (never raised) */
    FIELD(ISR, FE, 1, 1)     /* Framing error (never raised) */
    FIELD(ISR, NE, 2, 1)     /* Noise detected (never raised) */
    FIELD(ISR, ORE, 3, 1)    /* Overrun error */
    FIELD(ISR, IDLE, 4, 1)   /* Idle line detected (never raised) */
    FIELD(ISR, RXNE, 5, 1)   /* Read data register not empty */
    FIELD(ISR, TC, 6, 1)     /* Transmission complete */
    FIELD(ISR, TXE, 7, 1)    /* Transmit data register empty */
    FIELD(ISR, TEACK, 21, 1) /* Transmitter enable acknowledge */
    FIELD(ISR, REACK, 22, 1) /* Receiver enable acknowledge */
    FIELD(ISR, TCBGT, 25, 1) /* Transmission complete before guard time */
/* USART_ICR: 0x20 per stm32n657xx.h */
REG32(ICR, 0x20)
    FIELD(ICR, PECF, 0, 1)     /* Parity error clear flag */
    FIELD(ICR, FECF, 1, 1)     /* Framing error clear flag */
    FIELD(ICR, NECF, 2, 1)     /* Noise detected clear flag */
    FIELD(ICR, ORECF, 3, 1)    /* Overrun error clear flag */
    FIELD(ICR, IDLECF, 4, 1)   /* Idle line detected clear flag */
    FIELD(ICR, TCCF, 6, 1)     /* Transmission complete clear flag */
    FIELD(ICR, TCBGTCF, 7, 1)  /* Transmission complete before guard time
                                * clear flag */
/* USART_RDR: 0x24 per stm32n657xx.h */
REG32(RDR, 0x24)
    FIELD(RDR, RDR, 0, 9)
/* USART_TDR: 0x28 per stm32n657xx.h */
REG32(TDR, 0x28)
    FIELD(TDR, TDR, 0, 9)
/* USART_PRESC: 0x2C per stm32n657xx.h (store-only) */
REG32(PRESC, 0x2C)

static void stm32n6_usart_update_irq(Stm32n6UsartState *s)
{
    /* Level irq: RXNE pending and RXNE interrupt enabled */
    if ((s->isr & R_ISR_RXNE_MASK) && (s->cr1 & R_CR1_RXNEIE_MASK)) {
        qemu_irq_raise(s->irq);
    } else {
        qemu_irq_lower(s->irq);
    }
}

static int stm32n6_usart_can_receive(void *opaque)
{
    Stm32n6UsartState *s = opaque;

    /*
     * Accept only while RX is enabled and the holding register is free;
     * bytes then stay queued on the chardev until CR1.UE|CR1.RE are set
     * (we kick delivery from the CR1 write handler) instead of being
     * silently dropped during early boot.
     */
    if (!(s->cr1 & R_CR1_UE_MASK) || !(s->cr1 & R_CR1_RE_MASK)) {
        return 0;
    }
    if (s->isr & R_ISR_RXNE_MASK) {
        return 0;
    }

    return 1;
}

static void stm32n6_usart_receive(void *opaque, const uint8_t *buf, int size)
{
    Stm32n6UsartState *s = opaque;

    /* CR1.UE (global enable) and CR1.RE gate RX capture */
    if (!((s->cr1 & R_CR1_UE_MASK) && (s->cr1 & R_CR1_RE_MASK))) {
        return;
    }

    if (s->isr & R_ISR_RXNE_MASK) {
        /*
         * A character was received while the previous one has not been
         * read: overrun. We keep it simple and replace the stored byte.
         */
        s->isr |= R_ISR_ORE_MASK;
        s->rdr = *buf;
        qemu_log_mask(LOG_GUEST_ERROR,
                      "%s: overrun, replacing unread byte\n", __func__);
    } else {
        s->rdr = *buf;
        s->isr |= R_ISR_RXNE_MASK;
    }

    stm32n6_usart_update_irq(s);
}

static void stm32n6_usart_reset_hold(Object *obj, ResetType type)
{
    Stm32n6UsartState *s = STM32N6_USART(obj);

    s->cr1 = 0x00000000;
    s->cr2 = 0x00000000;
    s->cr3 = 0x00000000;
    s->brr = 0x00000000;
    s->gtpr = 0x00000000;
    s->rtor = 0x00000000;
    s->rqr = 0x00000000;
    /* Transmitter is never busy: TXE and TC reset ready */
    s->isr = R_ISR_TXE_MASK | R_ISR_TC_MASK;
    s->icr = 0x00000000;
    s->rdr = 0x00000000;
    s->tdr = 0x00000000;
    s->presc = 0x00000000;

    stm32n6_usart_update_irq(s);
}

static uint64_t stm32n6_usart_read(void *opaque, hwaddr addr,
                                   unsigned int size)
{
    Stm32n6UsartState *s = opaque;
    uint64_t retvalue = 0;

    switch (addr) {
    case A_CR1:
        retvalue = s->cr1;
        break;
    case A_CR2:
        retvalue = s->cr2;
        break;
    case A_CR3:
        retvalue = s->cr3;
        break;
    case A_BRR:
        retvalue = s->brr;
        break;
    case A_GTPR:
        retvalue = s->gtpr;
        break;
    case A_RTOR:
        retvalue = s->rtor;
        break;
    case A_RQR:
        retvalue = s->rqr;
        break;
    case A_ISR:
        retvalue = s->isr;
        break;
    case A_ICR:
        /* ICR is a write-only clear register */
        retvalue = 0x00000000;
        break;
    case A_RDR:
        /* Pop the RX holding register */
        retvalue = FIELD_EX32(s->rdr, RDR, RDR);
        s->isr &= ~R_ISR_RXNE_MASK;
        /* Reading RDR also clears the overrun error flag */
        s->isr &= ~R_ISR_ORE_MASK;
        stm32n6_usart_update_irq(s);
        qemu_chr_fe_accept_input(&s->chr);
        break;
    case A_TDR:
        retvalue = FIELD_EX32(s->tdr, TDR, TDR);
        break;
    case A_PRESC:
        retvalue = s->presc;
        break;
    default:
        qemu_log_mask(LOG_GUEST_ERROR,
                      "%s: Bad offset 0x%"HWADDR_PRIx"\n", __func__, addr);
        break;
    }

    return retvalue;
}

static void stm32n6_usart_write(void *opaque, hwaddr addr,
                                uint64_t val64, unsigned int size)
{
    Stm32n6UsartState *s = opaque;
    const uint32_t value = val64;

    switch (addr) {
    case A_CR1:
        s->cr1 = value;
        /* Enable acknowledges are purely combinational on this part. */
        s->isr &= ~(R_ISR_TEACK_MASK | R_ISR_REACK_MASK);
        if (value & R_CR1_UE_MASK) {
            if (value & R_CR1_TE_MASK) {
                s->isr |= R_ISR_TEACK_MASK;
            }
            if (value & R_CR1_RE_MASK) {
                s->isr |= R_ISR_REACK_MASK;
                qemu_chr_fe_accept_input(&s->chr);
            }
        }
        stm32n6_usart_update_irq(s);
        return;
    case A_CR2:
        s->cr2 = value;
        return;
    case A_CR3:
        s->cr3 = value;
        return;
    case A_BRR:
        s->brr = value;
        return;
    case A_GTPR:
        s->gtpr = value;
        return;
    case A_RTOR:
        s->rtor = value;
        return;
    case A_RQR:
        s->rqr = value;
        return;
    case A_ISR:
        qemu_log_mask(LOG_GUEST_ERROR,
                      "%s: ISR is read only !\n", __func__);
        return;
    case A_ICR:
        /*
         * Write-1-to-clear. Only the flags this model can raise are
         * meaningful here (ORE, TCBGT, TC); flags that are never raised
         * (PE/FE/NE/IDLE...) clear nothing.
         */
        if (value & R_ICR_ORECF_MASK) {
            s->isr &= ~R_ISR_ORE_MASK;
        }
        if (value & R_ICR_TCCF_MASK) {
            s->isr &= ~R_ISR_TC_MASK;
        }
        if (value & R_ICR_TCBGTCF_MASK) {
            s->isr &= ~R_ISR_TCBGT_MASK;
        }
        /* We are never busy: TXE/TC stay ready */
        s->isr |= R_ISR_TXE_MASK | R_ISR_TC_MASK;
        stm32n6_usart_update_irq(s);
        return;
    case A_RDR:
        qemu_log_mask(LOG_GUEST_ERROR,
                      "%s: RDR is read only !\n", __func__);
        return;
    case A_TDR:
        s->tdr = value;
        /* RM0486: the TDR write moves data into the shift register only
         * while the transmitter runs: both UE (enable) and TE must be
         * set, otherwise the write is stored but nothing is emitted */
        if ((s->cr1 & (R_CR1_UE_MASK | R_CR1_TE_MASK)) ==
            (R_CR1_UE_MASK | R_CR1_TE_MASK)) {
            uint8_t ch = value & 0xff;

            qemu_chr_fe_write_all(&s->chr, &ch, 1);
        }
        /* TX is instantaneous: we are never busy */
        s->isr |= R_ISR_TXE_MASK | R_ISR_TC_MASK;
        return;
    case A_PRESC:
        s->presc = value;
        return;
    default:
        qemu_log_mask(LOG_GUEST_ERROR,
                      "%s: Bad offset 0x%"HWADDR_PRIx"\n", __func__, addr);
    }
}

static const MemoryRegionOps stm32n6_usart_ops = {
    .read = stm32n6_usart_read,
    .write = stm32n6_usart_write,
    .endianness = DEVICE_NATIVE_ENDIAN,
    .valid = {
        .max_access_size = 4,
        .min_access_size = 4,
        .unaligned = false
    },
    .impl = {
        .max_access_size = 4,
        .min_access_size = 4,
        .unaligned = false
    },
};

static const Property stm32n6_usart_properties[] = {
    DEFINE_PROP_CHR("chardev", Stm32n6UsartState, chr),
};

static void stm32n6_usart_init(Object *obj)
{
    Stm32n6UsartState *s = STM32N6_USART(obj);

    /* Named level irq line for the NVIC (contract: GPIO "irq") */
    qdev_init_gpio_out_named(DEVICE(obj), &s->irq, "irq", 1);

    memory_region_init_io(&s->mmio, obj, &stm32n6_usart_ops, s,
                          TYPE_STM32N6_USART, 0x400);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mmio);
}

static const VMStateDescription vmstate_stm32n6_usart = {
    .name = TYPE_STM32N6_USART,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (VMStateField[]) {
        VMSTATE_UINT32(cr1, Stm32n6UsartState),
        VMSTATE_UINT32(cr2, Stm32n6UsartState),
        VMSTATE_UINT32(cr3, Stm32n6UsartState),
        VMSTATE_UINT32(brr, Stm32n6UsartState),
        VMSTATE_UINT32(gtpr, Stm32n6UsartState),
        VMSTATE_UINT32(rtor, Stm32n6UsartState),
        VMSTATE_UINT32(rqr, Stm32n6UsartState),
        VMSTATE_UINT32(isr, Stm32n6UsartState),
        VMSTATE_UINT32(icr, Stm32n6UsartState),
        VMSTATE_UINT32(rdr, Stm32n6UsartState),
        VMSTATE_UINT32(tdr, Stm32n6UsartState),
        VMSTATE_UINT32(presc, Stm32n6UsartState),
        VMSTATE_END_OF_LIST()
    }
};

static void stm32n6_usart_realize(DeviceState *dev, Error **errp)
{
    Stm32n6UsartState *s = STM32N6_USART(dev);

    qemu_chr_fe_set_handlers(&s->chr, stm32n6_usart_can_receive,
                             stm32n6_usart_receive, NULL, NULL,
                             s, NULL, true);
}

static void stm32n6_usart_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    rc->phases.hold = stm32n6_usart_reset_hold;
    device_class_set_props(dc, stm32n6_usart_properties);
    dc->realize = stm32n6_usart_realize;
    dc->vmsd = &vmstate_stm32n6_usart;
}

static const TypeInfo stm32n6_usart_types[] = {
    {
        .name           = TYPE_STM32N6_USART,
        .parent         = TYPE_SYS_BUS_DEVICE,
        .instance_size  = sizeof(Stm32n6UsartState),
        .instance_init  = stm32n6_usart_init,
        .class_init     = stm32n6_usart_class_init,
    },
};

DEFINE_TYPES(stm32n6_usart_types)
