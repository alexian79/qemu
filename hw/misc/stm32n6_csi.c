/*
 * STM32N6 MIPI CSI-2 host interface (simplified, with capture extension)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 * See the COPYING file in the top-level directory.
 *
 * Model of the STM32N6 MIPI CSI-2 host IP. Register offsets follow the ST
 * CMSIS device header stm32n657xx.h (CSI_TypeDef). See the header file for
 * the register map; the short version is that the real block is store-only
 * (no D-PHY, no packet processing, real status bits are never raised), and
 * frames are injected through a QEMU-only capture extension fed by a
 * chardev carrying a simple framed byte stream.
 *
 * The capture extension works as follows: while CAP_CTRL.ENABLE is set,
 * FRAME START records arm the FRAME_START flag, LINE DATA records append
 * their payload into the guest buffer at CAP_ADDR using the system address
 * space, wrapping to the start of the buffer and flagging LINE_OVERFLOW
 * when CAP_SIZE is exhausted, and FRAME END records arm the FRAME_END
 * flag. The counters (frames, lines, bytes) track the current frame and
 * are reset by FRAME START. Without ENABLE every record is dropped
 * silently. The single "irq" output is level-triggered: it is asserted
 * while CAP_CTRL.IRQ_EN is set and FRAME_START or FRAME_END is pending in
 * CAP_STATUS (LINE_OVERFLOW alone never raises the line).
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties-system.h"
#include "hw/core/registerfields.h"
#include "migration/vmstate.h"
#include "chardev/char-fe.h"
#include "system/address-spaces.h"
#include "system/dma.h"
#include "system/memory.h"
#include "hw/misc/stm32n6_csi.h"

/* CAP_CTRL */
FIELD(CSI_CAP_CTRL, ENABLE, 0, 1);
FIELD(CSI_CAP_CTRL, IRQ_EN, 1, 1);

/* CAP_STATUS */
FIELD(CSI_CAP_STATUS, FRAME_START, 0, 1);
FIELD(CSI_CAP_STATUS, FRAME_END, 1, 1);
FIELD(CSI_CAP_STATUS, LINE_OVERFLOW, 2, 1);

#define CSI_CAP_STATUS_W1C (R_CSI_CAP_STATUS_FRAME_START_MASK | \
                            R_CSI_CAP_STATUS_FRAME_END_MASK | \
                            R_CSI_CAP_STATUS_LINE_OVERFLOW_MASK)

static void stm32n6_csi_update_irq(Stm32n6CsiState *s)
{
    bool pending = s->cap_status & (R_CSI_CAP_STATUS_FRAME_START_MASK |
                                    R_CSI_CAP_STATUS_FRAME_END_MASK);
    bool level = pending && FIELD_EX32(s->cap_ctrl, CSI_CAP_CTRL, IRQ_EN);

    qemu_set_irq(s->irq[0], level);
}

/*
 * Append one line payload at the write cursor. On overflow the rest of the
 * frame restarts at the beginning of the buffer: the cursor wraps to 0 and
 * only the part that still fits is written (a payload larger than CAP_SIZE
 * is truncated). CAP_BYTES counts bytes actually written.
 */
static void stm32n6_csi_capture_line(Stm32n6CsiState *s, const uint8_t *buf,
                                     uint32_t len)
{
    uint32_t room;

    s->cap_lines++;
    if ((uint64_t)s->cap_offset + len > s->cap_size) {
        s->cap_status |= R_CSI_CAP_STATUS_LINE_OVERFLOW_MASK;
        s->cap_offset = 0;
    }
    room = MIN(len, s->cap_size - s->cap_offset);
    if (room &&
        dma_memory_write(&address_space_memory,
                         (dma_addr_t)s->cap_addr + s->cap_offset,
                         buf, room, MEMTXATTRS_UNSPECIFIED) != MEMTX_OK) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: capture write to 0x%" PRIx32
                      " failed\n", __func__,
                      s->cap_addr + s->cap_offset);
    } else {
        s->cap_offset += room;
        s->cap_bytes += room;
    }
}

/* Apply one decoded protocol record; events without ENABLE are dropped. */
static void stm32n6_csi_handle_record(Stm32n6CsiState *s, uint8_t tag,
                                      const uint8_t *payload, uint32_t len)
{
    if (!FIELD_EX32(s->cap_ctrl, CSI_CAP_CTRL, ENABLE)) {
        return;
    }

    switch (tag) {
    case STM32N6_CSI_TAG_FRAME_START:
        s->cap_status |= R_CSI_CAP_STATUS_FRAME_START_MASK;
        s->cap_frame++;
        s->cap_lines = 0;
        s->cap_bytes = 0;
        s->cap_offset = 0;
        break;
    case STM32N6_CSI_TAG_FRAME_END:
        s->cap_status |= R_CSI_CAP_STATUS_FRAME_END_MASK;
        break;
    case STM32N6_CSI_TAG_LINE_DATA:
        stm32n6_csi_capture_line(s, payload, len);
        break;
    default:
        g_assert_not_reached();
    }
    stm32n6_csi_update_irq(s);
}

/*
 * Consume every complete record from the staging buffer, keeping a partial
 * tail until the rest of it arrives.
 */
static void stm32n6_csi_parse_stage(Stm32n6CsiState *s)
{
    uint32_t consumed;

    while (s->stage_len > 0) {
        uint8_t tag = s->stage[0];

        if (tag == STM32N6_CSI_TAG_LINE_DATA) {
            uint32_t len;

            if (s->stage_len < STM32N6_CSI_LINE_HEADER_SIZE) {
                break;
            }
            len = lduw_le_p(s->stage + 1);
            if (s->stage_len < STM32N6_CSI_LINE_HEADER_SIZE + len) {
                break;
            }
            stm32n6_csi_handle_record(s, tag,
                                      s->stage + STM32N6_CSI_LINE_HEADER_SIZE,
                                      len);
            consumed = STM32N6_CSI_LINE_HEADER_SIZE + len;
        } else if (tag == STM32N6_CSI_TAG_FRAME_START ||
                   tag == STM32N6_CSI_TAG_FRAME_END) {
            stm32n6_csi_handle_record(s, tag, NULL, 0);
            consumed = 1;
        } else {
            qemu_log_mask(LOG_GUEST_ERROR, "%s: unknown tag 0x%02x, "
                          "resynchronising\n", __func__, tag);
            consumed = 1;
        }
        s->stage_len -= consumed;
        if (s->stage_len > 0) {
            memmove(s->stage, s->stage + consumed, s->stage_len);
        }
    }
}

static int stm32n6_csi_can_receive(void *opaque)
{
    Stm32n6CsiState *s = STM32N6_CSI(opaque);

    if (!qemu_chr_fe_backend_connected(&s->chr)) {
        return 0;
    }
    return (int)(sizeof(s->stage) - s->stage_len);
}

static void stm32n6_csi_receive(void *opaque, const uint8_t *buf, int size)
{
    Stm32n6CsiState *s = STM32N6_CSI(opaque);

    if (size > (int)sizeof(s->stage) - (int)s->stage_len) {
        /*
         * Staging overflow: a record we cannot complete (typically a bogus
         * LINE DATA length) filled the buffer. Drop it all to resynchronise
         * and flag the condition; the input bytes of this chunk are dropped
         * too.
         */
        s->stage_len = 0;
        if (FIELD_EX32(s->cap_ctrl, CSI_CAP_CTRL, ENABLE)) {
            s->cap_status |= R_CSI_CAP_STATUS_LINE_OVERFLOW_MASK;
            stm32n6_csi_update_irq(s);
        }
        return;
    }
    memcpy(s->stage + s->stage_len, buf, size);
    s->stage_len += size;
    stm32n6_csi_parse_stage(s);
}

static uint64_t stm32n6_csi_read(void *opaque, hwaddr addr, unsigned size)
{
    Stm32n6CsiState *s = STM32N6_CSI(opaque);

    if (addr + 4 <= sizeof(s->regs)) {
        return s->regs[addr / 4];
    }
    switch (addr) {
    case STM32N6_CSI_ID0:
        return STM32N6_CSI_ID0_VALUE;
    case STM32N6_CSI_ID0 + 4:
    case STM32N6_CSI_ID0 + 8:
    case STM32N6_CSI_ID0 + 12:
    case STM32N6_CSI_ID4:
        return 0;
    case STM32N6_CSI_PTSR:
        return STM32N6_CSI_PTSR_VALUE;
    case STM32N6_CSI_PRCR:
        return s->phy_prcr;
    case STM32N6_CSI_PMCR:
        return s->phy_pmcr;
    case STM32N6_CSI_PFCR:
        return s->phy_pfcr;
    case STM32N6_CSI_PTCR0:
        return s->phy_ptcr0;
    case STM32N6_CSI_PTCR1:
        return s->phy_ptcr1;
    case STM32N6_CSI_CAP_ADDR:
        return s->cap_addr;
    case STM32N6_CSI_CAP_SIZE:
        return s->cap_size;
    case STM32N6_CSI_CAP_CTRL:
        return s->cap_ctrl;
    case STM32N6_CSI_CAP_STATUS:
        return s->cap_status;
    case STM32N6_CSI_CAP_FRAME:
        return s->cap_frame;
    case STM32N6_CSI_CAP_LINES:
        return s->cap_lines;
    case STM32N6_CSI_CAP_BYTES:
        return s->cap_bytes;
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "%s: bad read at 0x%"
                      HWADDR_PRIx "\n", __func__, addr);
        return 0;
    }
}

static void stm32n6_csi_write(void *opaque, hwaddr addr, uint64_t value,
                              unsigned size)
{
    Stm32n6CsiState *s = STM32N6_CSI(opaque);
    uint32_t v = (uint32_t)value;

    if (addr + 4 <= sizeof(s->regs)) {
        s->regs[addr / 4] = v;
        return;
    }
    switch (addr) {
    case STM32N6_CSI_ID0:
    case STM32N6_CSI_ID0 + 4:
    case STM32N6_CSI_ID0 + 8:
    case STM32N6_CSI_ID0 + 12:
    case STM32N6_CSI_ID4:
        /* Identification registers: read-only. */
        break;
    case STM32N6_CSI_PTSR:
        /* PHY test status: read-only constant, writes have no effect. */
        break;
    case STM32N6_CSI_PRCR:
        s->phy_prcr = v;
        break;
    case STM32N6_CSI_PMCR:
        s->phy_pmcr = v;
        break;
    case STM32N6_CSI_PFCR:
        s->phy_pfcr = v;
        break;
    case STM32N6_CSI_PTCR0:
        s->phy_ptcr0 = v;
        break;
    case STM32N6_CSI_PTCR1:
        s->phy_ptcr1 = v;
        break;
    case STM32N6_CSI_CAP_ADDR:
        s->cap_addr = v;
        break;
    case STM32N6_CSI_CAP_SIZE:
        s->cap_size = v;
        /* keep cap_offset <= cap_size so every later subtraction is
         * non-negative without relying on the capture-line guard */
        if (s->cap_offset > v) {
            s->cap_offset = 0;
        }
        break;
    case STM32N6_CSI_CAP_CTRL:
        s->cap_ctrl = v;
        break;
    case STM32N6_CSI_CAP_STATUS:
        s->cap_status &= ~(v & CSI_CAP_STATUS_W1C);
        break;
    case STM32N6_CSI_CAP_FRAME:
    case STM32N6_CSI_CAP_LINES:
    case STM32N6_CSI_CAP_BYTES:
        /* Read-only counters: writes have no effect. */
        break;
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "%s: bad write at 0x%"
                      HWADDR_PRIx "\n", __func__, addr);
        return;
    }
    stm32n6_csi_update_irq(s);
}

static const MemoryRegionOps stm32n6_csi_ops = {
    .read = stm32n6_csi_read,
    .write = stm32n6_csi_write,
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

static void stm32n6_csi_reset_hold(Object *obj, ResetType type)
{
    Stm32n6CsiState *s = STM32N6_CSI(obj);

    memset(s->regs, 0, sizeof(s->regs));
    s->phy_prcr = 0;
    s->phy_pmcr = 0;
    s->phy_pfcr = 0;
    s->phy_ptcr0 = 0;
    s->phy_ptcr1 = 0;
    s->cap_addr = 0;
    s->cap_size = STM32N6_CSI_DEFAULT_CAP_SIZE;
    s->cap_ctrl = 0;
    s->cap_status = 0;
    s->cap_frame = 0;
    s->cap_lines = 0;
    s->cap_bytes = 0;
    s->cap_offset = 0;
    /* The partial record buffer is dropped; the chardev itself is kept. */
    s->stage_len = 0;
    stm32n6_csi_update_irq(s);
}

static void stm32n6_csi_realize(DeviceState *dev, Error **errp)
{
    Stm32n6CsiState *s = STM32N6_CSI(dev);

    /* The framed capture stream carries no flow control or break events. */
    qemu_chr_fe_set_handlers(&s->chr, stm32n6_csi_can_receive,
                             stm32n6_csi_receive, NULL, NULL, s, NULL, true);
}

static int stm32n6_csi_post_load(void *opaque, int version_id)
{
    Stm32n6CsiState *s = STM32N6_CSI(opaque);

    stm32n6_csi_update_irq(s);
    return 0;
}

static const Property stm32n6_csi_properties[] = {
    DEFINE_PROP_CHR("chr", Stm32n6CsiState, chr),
};

static const VMStateDescription vmstate_stm32n6_csi = {
    .name = TYPE_STM32N6_CSI,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = stm32n6_csi_post_load,
    .fields = (VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, Stm32n6CsiState, STM32N6_CSI_NR_REGS),
        VMSTATE_UINT32(phy_prcr, Stm32n6CsiState),
        VMSTATE_UINT32(phy_pmcr, Stm32n6CsiState),
        VMSTATE_UINT32(phy_pfcr, Stm32n6CsiState),
        VMSTATE_UINT32(phy_ptcr0, Stm32n6CsiState),
        VMSTATE_UINT32(phy_ptcr1, Stm32n6CsiState),
        VMSTATE_UINT32(cap_addr, Stm32n6CsiState),
        VMSTATE_UINT32(cap_size, Stm32n6CsiState),
        VMSTATE_UINT32(cap_ctrl, Stm32n6CsiState),
        VMSTATE_UINT32(cap_status, Stm32n6CsiState),
        VMSTATE_UINT32(cap_frame, Stm32n6CsiState),
        VMSTATE_UINT32(cap_lines, Stm32n6CsiState),
        VMSTATE_UINT32(cap_bytes, Stm32n6CsiState),
        VMSTATE_UINT32(cap_offset, Stm32n6CsiState),
        /*
         * The partial-parse staging buffer is deliberately not migrated:
         * a record split by the migration boundary is dropped and the
         * stream resynchronises on the next FRAME_START or tag byte.
         */
        VMSTATE_END_OF_LIST()
    }
};

static void stm32n6_csi_init(Object *obj)
{
    Stm32n6CsiState *s = STM32N6_CSI(obj);

    memory_region_init_io(&s->mmio, obj, &stm32n6_csi_ops, s,
                          TYPE_STM32N6_CSI, STM32N6_CSI_MMIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mmio);
    qdev_init_gpio_out_named(DEVICE(obj), s->irq, STM32N6_CSI_IRQ_NAME, 1);
}

static void stm32n6_csi_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    device_class_set_props(dc, stm32n6_csi_properties);
    dc->realize = stm32n6_csi_realize;
    dc->desc = "STM32N6 MIPI CSI-2 host (simplified, capture extension)";
    dc->vmsd = &vmstate_stm32n6_csi;
    rc->phases.hold = stm32n6_csi_reset_hold;
}

static const TypeInfo stm32n6_csi_info = {
    .name = TYPE_STM32N6_CSI,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(Stm32n6CsiState),
    .instance_init = stm32n6_csi_init,
    .class_init = stm32n6_csi_class_init,
};

static void stm32n6_csi_register_types(void)
{
    type_register_static(&stm32n6_csi_info);
}

type_init(stm32n6_csi_register_types)
