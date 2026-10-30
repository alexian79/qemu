/*
 * STM32N6 DMA controller (GPDMA1 / HPDMA1 linked-list engine)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 * See the COPYING file in the top-level directory.
 *
 * Model of the STM32N6 DMA IP (two instances on the N6: GPDMA1 and HPDMA1),
 * 16 channels each. Register offsets and bit positions follow the ST CMSIS
 * device header stm32n657xx.h (DMA_TypeDef / DMA_Channel_TypeDef).
 *
 * The engine is deliberately simplified; it moves data for drivers that
 * program a single block, it does not model the DMA timing:
 *
 *  - A transfer runs synchronously inside the CCR write that sets EN: the
 *    block is copied item by item before the write returns. There is no FIFO,
 *    no burst pipelining, no arbitration between channels and no bandwidth
 *    or latency modelling.
 *  - Both sides of a transfer are plain accesses against the system address
 *    space, so a peripheral-side access lands directly on the device register
 *    (e.g. writing USART DR from memory emits characters).
 *  - DMAMUX request routing (CTR2.REQSEL), handshaking (SWREQ / DREQ / BREQ /
 *    PFREQ), trigger modes (TRIGM / TRIGSEL / TRIGPOL) and the transfer
 *    complete event mode (TCEM) are stored but ignored: every transfer is
 *    therefore a copy from CSAR to CDAR, which covers M2M, M2P and P2M alike
 *    since the source is always the read side.
 *  - Block repeat (CBR1.BRC, CBR2) is not implemented: one block per start.
 *    CBR1.BNDT is taken as the number of source bytes, per the CMSIS field
 *    description, rounded up to whole data items.
 *  - Linked-list mode is accepted but truncated: when CLBAR.LBA is non-zero,
 *    the first item structure (laid out like the channel registers, at CLBAR
 *    plus the channel register offset) is fetched from memory and transferred,
 *    CLLR.LA is then ignored and the channel stops with TC set. A failed item
 *    fetch sets ULEF instead of transferring.
 *  - Security and privilege attributes (SECCFGR / PRIVCFGR, CTR1.SSEC / DSEC)
 *    are not enforced; SECCFGR only routes the masked status to MISR vs SMISR.
 *  - Suspension (CCR.SUSP), link step mode, the FIFO level report and the
 *    trigger overrun flag are not modelled; SUSPF and TOF are never set.
 */

#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/bswap.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/registerfields.h"
#include "migration/vmstate.h"
#include "system/address-spaces.h"
#include "system/memory.h"
#include "hw/dma/stm32n6_dma.h"

/* CCR */
FIELD(DMA_CCR, EN, 0, 1);
FIELD(DMA_CCR, RESET, 1, 1);
FIELD(DMA_CCR, SUSP, 2, 1);
FIELD(DMA_CCR, TCIE, 8, 1);
FIELD(DMA_CCR, HTIE, 9, 1);
FIELD(DMA_CCR, DTEIE, 10, 1);
FIELD(DMA_CCR, ULEIE, 11, 1);
FIELD(DMA_CCR, USEIE, 12, 1);
FIELD(DMA_CCR, SUSPIE, 13, 1);
FIELD(DMA_CCR, TOIE, 14, 1);
FIELD(DMA_CCR, LSM, 16, 1);
FIELD(DMA_CCR, LAP, 17, 1);
FIELD(DMA_CCR, PRIO, 22, 2);

/* CSR / CFCR: the flags and their CCR enables share their bit position. */
FIELD(DMA_CSR, IDLEF, 0, 1);
FIELD(DMA_CSR, TCF, 8, 1);
FIELD(DMA_CSR, HTF, 9, 1);
FIELD(DMA_CSR, DTEF, 10, 1);
FIELD(DMA_CSR, ULEF, 11, 1);
FIELD(DMA_CSR, USEF, 12, 1);
FIELD(DMA_CSR, SUSPF, 13, 1);
FIELD(DMA_CSR, TOF, 14, 1);
FIELD(DMA_CSR, FIFOL, 16, 8);

/* CTR1 */
FIELD(DMA_CTR1, SDW_LOG2, 0, 2);
FIELD(DMA_CTR1, SINC, 3, 1);
FIELD(DMA_CTR1, SBL_1, 4, 6);
FIELD(DMA_CTR1, PAM, 11, 2);
FIELD(DMA_CTR1, DDW_LOG2, 16, 2);
FIELD(DMA_CTR1, DINC, 19, 1);
FIELD(DMA_CTR1, DBL_1, 20, 6);

/* CTR2 is store-only (request and trigger selection). */
FIELD(DMA_CTR2, REQSEL, 0, 8);

/* CBR1 */
FIELD(DMA_CBR1, BNDT, 0, 16);
FIELD(DMA_CBR1, BRC, 16, 11);
FIELD(DMA_CBR1, SDEC, 28, 1);
FIELD(DMA_CBR1, DDEC, 29, 1);

/* CTR3 */
FIELD(DMA_CTR3, SAO, 0, 13);
FIELD(DMA_CTR3, DAO, 16, 13);

/* CLBAR */
FIELD(DMA_CLBAR, LBA, 16, 16);

/* CLLR */
FIELD(DMA_CLLR, LA, 2, 14);

/* TCF, HTF, DTEF, ULEF, USEF, SUSPF and TOF */
#define DMA_FLAGS_MASK 0x00007F00

/*
 * The parameters of one block, either taken from the channel registers or
 * from the first linked-list item.
 */
typedef struct STM32N6DmaTransfer {
    uint32_t ctr1;
    uint32_t cbr1;
    uint32_t ctr3;
    uint32_t csar;
    uint32_t cdar;
} STM32N6DmaTransfer;

/* Flags of a channel whose interrupt enable is set: the masked status. */
static uint32_t stm32n6_dma_masked_status(const Stm32n6DmaState *s,
                                          unsigned ch)
{
    const Stm32n6DmaChannel *c = &s->channels[ch];

    return c->csr & c->ccr & DMA_FLAGS_MASK;
}

static uint32_t stm32n6_dma_aggregate_status(const Stm32n6DmaState *s,
                                             bool secure)
{
    uint32_t ret = 0;
    unsigned n;

    for (n = 0; n < s->num_channels; n++) {
        if (stm32n6_dma_masked_status(s, n) &&
            extract32(s->seccfgr, n, 1) == secure) {
            ret |= BIT(n);
        }
    }
    return ret;
}

static void stm32n6_dma_update_irqs(Stm32n6DmaState *s)
{
    unsigned n;

    for (n = 0; n < STM32N6_DMA_MAX_CHANNELS; n++) {
        bool level = n < s->num_channels &&
                     stm32n6_dma_masked_status(s, n) != 0;

        qemu_set_irq(s->irq[n], level);
    }
}

/*
 * Copy one block and return the flags to raise. Any bus error raises DTEF
 * (data transfer error) and abandons the rest of the block.
 */
static uint32_t stm32n6_dma_run_transfer(const STM32N6DmaTransfer *x)
{
    uint32_t flags = 0;
    unsigned src_width = 1u << FIELD_EX32(x->ctr1, DMA_CTR1, SDW_LOG2);
    unsigned dst_width = 1u << FIELD_EX32(x->ctr1, DMA_CTR1, DDW_LOG2);
    uint32_t bndt = FIELD_EX32(x->cbr1, DMA_CBR1, BNDT);
    uint64_t items = (bndt + src_width - 1) / src_width;
    uint64_t src = x->csar, dst = x->cdar;
    uint64_t src_step = 0, dst_step = 0;
    bool src_dec, dst_dec;
    uint64_t i;

    if (FIELD_EX32(x->ctr1, DMA_CTR1, SINC)) {
        src_step = FIELD_EX32(x->ctr3, DMA_CTR3, SAO) ?: src_width;
    }
    if (FIELD_EX32(x->ctr1, DMA_CTR1, DINC)) {
        dst_step = FIELD_EX32(x->ctr3, DMA_CTR3, DAO) ?: dst_width;
    }
    src_dec = FIELD_EX32(x->cbr1, DMA_CBR1, SDEC);
    dst_dec = FIELD_EX32(x->cbr1, DMA_CBR1, DDEC);

    for (i = 0; i < items; i++) {
        uint8_t buf[8] = { 0 };

        if (address_space_read(&address_space_memory, src,
                               MEMTXATTRS_UNSPECIFIED, buf,
                               src_width) != MEMTX_OK) {
            return flags | R_DMA_CSR_DTEF_MASK;
        }
        stn_le_p(buf, dst_width, ldn_le_p(buf, src_width));
        if (address_space_write(&address_space_memory, dst,
                                MEMTXATTRS_UNSPECIFIED, buf,
                                dst_width) != MEMTX_OK) {
            return flags | R_DMA_CSR_DTEF_MASK;
        }
        if (items >= 2 && i + 1 == items / 2) {
            flags |= R_DMA_CSR_HTF_MASK;
        }
        src += src_dec ? -src_step : src_step;
        dst += dst_dec ? -dst_step : dst_step;
    }

    return flags | R_DMA_CSR_TCF_MASK;
}

/*
 * Fetch the first linked-list item at @item_addr. The item layout mirrors the
 * channel register layout, so CTR1 .. CBR2 are seven consecutive words.
 */
static bool stm32n6_dma_fetch_ll_item(hwaddr item_addr, STM32N6DmaTransfer *x)
{
    uint32_t item[7];

    if (address_space_read(&address_space_memory,
                           item_addr + STM32N6_DMA_CTR1,
                           MEMTXATTRS_UNSPECIFIED, item,
                           sizeof(item)) != MEMTX_OK) {
        return false;
    }
    x->ctr1 = le32_to_cpu(item[0]);
    /* item[1] is CTR2, unused by this engine. */
    x->cbr1 = le32_to_cpu(item[2]);
    x->csar = le32_to_cpu(item[3]);
    x->cdar = le32_to_cpu(item[4]);
    x->ctr3 = le32_to_cpu(item[5]);
    /* item[6] is CBR2 (block repeat offsets), unused. */
    return true;
}

static void stm32n6_dma_start(Stm32n6DmaState *s, unsigned ch)
{
    Stm32n6DmaChannel *c = &s->channels[ch];
    STM32N6DmaTransfer x = {
        .ctr1 = c->ctr1,
        .cbr1 = c->cbr1,
        .ctr3 = c->ctr3,
        .csar = c->csar,
        .cdar = c->cdar,
    };

    if (FIELD_EX32(c->clbar, DMA_CLBAR, LBA)) {
        hwaddr item = FIELD_EX32(c->clbar, DMA_CLBAR, LBA) << 16;

        item += STM32N6_DMA_CHANNEL_BASE + ch * STM32N6_DMA_CHANNEL_STRIDE;
        if (!stm32n6_dma_fetch_ll_item(item, &x)) {
            c->csr |= R_DMA_CSR_ULEF_MASK;
            return;
        }
    }

    c->csr |= stm32n6_dma_run_transfer(&x);
}

static void stm32n6_dma_write_ccr(Stm32n6DmaState *s, unsigned ch,
                                  uint32_t value)
{
    Stm32n6DmaChannel *c = &s->channels[ch];
    bool start = !(c->ccr & R_DMA_CCR_EN_MASK) &&
                 (value & R_DMA_CCR_EN_MASK);

    if (value & R_DMA_CCR_RESET_MASK) {
        /* Channel soft reset: drop the configuration and the pending flags. */
        memset(c, 0, sizeof(*c));
        c->csr = R_DMA_CSR_IDLEF_MASK;
        return;
    }

    c->ccr = value;
    if (start) {
        stm32n6_dma_start(s, ch);
        /* EN clears itself once the (synchronous) transfer is over. */
        c->ccr &= ~R_DMA_CCR_EN_MASK;
    }
}

static uint64_t stm32n6_dma_read(void *opaque, hwaddr addr, unsigned size)
{
    Stm32n6DmaState *s = opaque;
    const Stm32n6DmaChannel *c;
    unsigned ch;

    if (addr < STM32N6_DMA_CHANNEL_BASE) {
        switch (addr) {
        case STM32N6_DMA_SECCFGR:
            return s->seccfgr;
        case STM32N6_DMA_PRIVCFGR:
            return s->privcfgr;
        case STM32N6_DMA_RCFGLOCKR:
            return s->rcfglockr;
        case STM32N6_DMA_MISR:
            return stm32n6_dma_aggregate_status(s, false);
        case STM32N6_DMA_SMISR:
            return stm32n6_dma_aggregate_status(s, true);
        default:
            qemu_log_mask(LOG_GUEST_ERROR, "%s: bad read at 0x%"
                          HWADDR_PRIx "\n", __func__, addr);
            return 0;
        }
    }

    addr -= STM32N6_DMA_CHANNEL_BASE;
    ch = addr / STM32N6_DMA_CHANNEL_STRIDE;
    if (ch >= s->num_channels) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: channel %u out of range\n",
                      __func__, ch);
        return 0;
    }
    c = &s->channels[ch];
    switch (addr % STM32N6_DMA_CHANNEL_STRIDE) {
    case STM32N6_DMA_CLBAR:
        return c->clbar;
    case STM32N6_DMA_CCIDCFGR:
        return c->ccidcfgr;
    case STM32N6_DMA_CFCR:
        return 0;
    case STM32N6_DMA_CSR:
        return c->csr;
    case STM32N6_DMA_CCR:
        return c->ccr;
    case STM32N6_DMA_CTR1:
        return c->ctr1;
    case STM32N6_DMA_CTR2:
        return c->ctr2;
    case STM32N6_DMA_CBR1:
        return c->cbr1;
    case STM32N6_DMA_CSAR:
        return c->csar;
    case STM32N6_DMA_CDAR:
        return c->cdar;
    case STM32N6_DMA_CTR3:
        return c->ctr3;
    case STM32N6_DMA_CBR2:
        return c->cbr2;
    case STM32N6_DMA_CLLR:
        return c->cllr;
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "%s: bad channel read at 0x%"
                      HWADDR_PRIx "\n", __func__, addr);
        return 0;
    }
}

static void stm32n6_dma_write(void *opaque, hwaddr addr, uint64_t value,
                              unsigned size)
{
    Stm32n6DmaState *s = opaque;
    Stm32n6DmaChannel *c;
    uint32_t v = (uint32_t)value;
    unsigned ch;

    if (addr < STM32N6_DMA_CHANNEL_BASE) {
        switch (addr) {
        case STM32N6_DMA_SECCFGR:
            s->seccfgr = v;
            break;
        case STM32N6_DMA_PRIVCFGR:
            s->privcfgr = v;
            break;
        case STM32N6_DMA_RCFGLOCKR:
            s->rcfglockr = v;
            break;
        case STM32N6_DMA_MISR:
        case STM32N6_DMA_SMISR:
            /* Read-only status: derived from the channel flags. */
            break;
        default:
            qemu_log_mask(LOG_GUEST_ERROR, "%s: bad write at 0x%"
                          HWADDR_PRIx "\n", __func__, addr);
            return;
        }
        stm32n6_dma_update_irqs(s);
        return;
    }

    addr -= STM32N6_DMA_CHANNEL_BASE;
    ch = addr / STM32N6_DMA_CHANNEL_STRIDE;
    if (ch >= s->num_channels) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: channel %u out of range\n",
                      __func__, ch);
        return;
    }
    c = &s->channels[ch];
    switch (addr % STM32N6_DMA_CHANNEL_STRIDE) {
    case STM32N6_DMA_CLBAR:
        c->clbar = v;
        break;
    case STM32N6_DMA_CCIDCFGR:
        c->ccidcfgr = v;
        break;
    case STM32N6_DMA_CFCR:
        c->csr &= ~(v & DMA_FLAGS_MASK);
        break;
    case STM32N6_DMA_CSR:
        /* Status register, writes have no effect. */
        break;
    case STM32N6_DMA_CCR:
        stm32n6_dma_write_ccr(s, ch, v);
        break;
    case STM32N6_DMA_CTR1:
        c->ctr1 = v;
        break;
    case STM32N6_DMA_CTR2:
        c->ctr2 = v;
        break;
    case STM32N6_DMA_CBR1:
        c->cbr1 = v;
        break;
    case STM32N6_DMA_CSAR:
        c->csar = v;
        break;
    case STM32N6_DMA_CDAR:
        c->cdar = v;
        break;
    case STM32N6_DMA_CTR3:
        c->ctr3 = v;
        break;
    case STM32N6_DMA_CBR2:
        c->cbr2 = v;
        break;
    case STM32N6_DMA_CLLR:
        c->cllr = v;
        break;
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "%s: bad channel write at 0x%"
                      HWADDR_PRIx "\n", __func__, addr);
        return;
    }
    stm32n6_dma_update_irqs(s);
}

static const MemoryRegionOps stm32n6_dma_ops = {
    .read = stm32n6_dma_read,
    .write = stm32n6_dma_write,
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

static void stm32n6_dma_reset_hold(Object *obj, ResetType type)
{
    Stm32n6DmaState *s = STM32N6_DMA(obj);
    unsigned n;

    s->seccfgr = 0;
    s->privcfgr = 0;
    s->rcfglockr = 0;
    for (n = 0; n < STM32N6_DMA_MAX_CHANNELS; n++) {
        memset(&s->channels[n], 0, sizeof(s->channels[n]));
        /* The channel is idle and no flag is pending. */
        s->channels[n].csr = R_DMA_CSR_IDLEF_MASK;
    }
    stm32n6_dma_update_irqs(s);
}

static void stm32n6_dma_realize(DeviceState *dev, Error **errp)
{
    Stm32n6DmaState *s = STM32N6_DMA(dev);

    if (s->num_channels == 0 || s->num_channels > STM32N6_DMA_MAX_CHANNELS) {
        error_setg(errp, "%s: num-channels must be 1..%d", TYPE_STM32N6_DMA,
                   STM32N6_DMA_MAX_CHANNELS);
    }
}

static const Property stm32n6_dma_properties[] = {
    DEFINE_PROP_UINT8("num-channels", Stm32n6DmaState, num_channels,
                      STM32N6_DMA_MAX_CHANNELS),
};

static const VMStateDescription vmstate_stm32n6_dma_channel = {
    .name = TYPE_STM32N6_DMA "/channel",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (VMStateField[]) {
        VMSTATE_UINT32(clbar, Stm32n6DmaChannel),
        VMSTATE_UINT32(ccidcfgr, Stm32n6DmaChannel),
        VMSTATE_UINT32(csr, Stm32n6DmaChannel),
        VMSTATE_UINT32(ccr, Stm32n6DmaChannel),
        VMSTATE_UINT32(ctr1, Stm32n6DmaChannel),
        VMSTATE_UINT32(ctr2, Stm32n6DmaChannel),
        VMSTATE_UINT32(cbr1, Stm32n6DmaChannel),
        VMSTATE_UINT32(csar, Stm32n6DmaChannel),
        VMSTATE_UINT32(cdar, Stm32n6DmaChannel),
        VMSTATE_UINT32(ctr3, Stm32n6DmaChannel),
        VMSTATE_UINT32(cbr2, Stm32n6DmaChannel),
        VMSTATE_UINT32(cllr, Stm32n6DmaChannel),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_stm32n6_dma = {
    .name = TYPE_STM32N6_DMA,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (VMStateField[]) {
        VMSTATE_UINT8(num_channels, Stm32n6DmaState),
        VMSTATE_UINT32(seccfgr, Stm32n6DmaState),
        VMSTATE_UINT32(privcfgr, Stm32n6DmaState),
        VMSTATE_UINT32(rcfglockr, Stm32n6DmaState),
        VMSTATE_STRUCT_ARRAY(channels, Stm32n6DmaState,
                             STM32N6_DMA_MAX_CHANNELS, 1,
                             vmstate_stm32n6_dma_channel,
                             Stm32n6DmaChannel),
        VMSTATE_END_OF_LIST()
    }
};

static void stm32n6_dma_init(Object *obj)
{
    Stm32n6DmaState *s = STM32N6_DMA(obj);

    memory_region_init_io(&s->mmio, obj, &stm32n6_dma_ops, s,
                          TYPE_STM32N6_DMA, STM32N6_DMA_MMIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mmio);
    qdev_init_gpio_out_named(DEVICE(obj), s->irq, STM32N6_DMA_IRQ_NAME,
                             STM32N6_DMA_MAX_CHANNELS);
}

static void stm32n6_dma_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    device_class_set_props(dc, stm32n6_dma_properties);
    dc->realize = stm32n6_dma_realize;
    dc->desc = "STM32N6 DMA controller (GPDMA1 / HPDMA1)";
    dc->vmsd = &vmstate_stm32n6_dma;
    rc->phases.hold = stm32n6_dma_reset_hold;
}

static const TypeInfo stm32n6_dma_info = {
    .name = TYPE_STM32N6_DMA,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(Stm32n6DmaState),
    .instance_init = stm32n6_dma_init,
    .class_init = stm32n6_dma_class_init,
};

static void stm32n6_dma_register_types(void)
{
    type_register_static(&stm32n6_dma_info);
}

type_init(stm32n6_dma_register_types)
