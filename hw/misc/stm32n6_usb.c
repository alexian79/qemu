/*
 * STM32N6 USB OTG (Synopsys DWC2) device-mode register shell + HS PHYC
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 * See the COPYING file in the top-level directory.
 *
 * Register shells for the driver bring-up sequences of the STM32N6 USB
 * OTG core: the Cube HAL/LL USB code and the TinyUSB DWC2 device stack
 * (hw/bsp/stm32n6/family.c plus dwc2_core_init / dwc2_common.c) must run
 * their init, core reset, FIFO sizing and endpoint disable paths to
 * completion. Only the interactions those polling loops depend on are
 * modelled; there is no USB traffic, so every status queue, FIFO status
 * and endpoint interrupt reads as empty and the IRQ line stays low.
 *
 * Modelled interactions (derived from the polling loops in
 * dwc2_common.c reset_core() and dwc2_stm32 / ll_usb clock handling):
 *  - GRSTCTL.AHBIDL reads 1: the "wait for AHB master idle" spin in
 *    reset_core() falls through.
 *  - A GRSTCTL write with CSRST (bit 0) performs the core soft reset
 *    synchronously: all core and device registers drop to 0 except the
 *    FIFO size registers and the FIFO data window (see core_reset).
 *  - CSRST itself never reads back set (the pre-v4.20a
 *    "while (grstctl & CSRST)" loop exits immediately) and CSRSTDONE
 *    (bit 29) is set by the reset and write-1-to-clear (the v4.20a
 *    "while (!(grstctl & CSRST_DONE))" loop also exits immediately).
 *  - RXFFLSH / TXFFLSH flush requests never read back set, so
 *    dfifo_flush_tx() / dfifo_flush_rx() fall through.
 *  - GINTSTS, GOTGINT, DIEPINT and DOEPINT are W1C status that nothing
 *    ever sets: dcd_init's "write ones to clear" sweeps leave them 0,
 *    so reading with no interrupt state never shows a spurious
 *    interrupt. GINTSTS bit 28 (STOPSCLK, labelled CIDSCHG in the ST
 *    CMSIS header, same position in the DWC2 programming guide) mirrors
 *    PCGCTL.STOPCLK as the ll_usb clock-gating status.
 *  - PCGCTL is plain RW: dwc2_core_init()'s ungating and
 *    dwc2_core_deinit()'s STOPCLK | GATECLK writes need no handshake.
 *  - GSNPSID reads 0x4F54203A so TinyUSB's check_dwc2() ID check
 *    (upper half 0x4F54, DWC2_OTG_ID) passes; revision field 0x203A
 *    selects the pre-v4.20a self-clearing CSRST branch of reset_core().
 *  - GHWCFG2 reads 0x0F000310 (model choice, per the design brief):
 *    op_mode 0, arch 2 (internal DMA), single_point 0, hs_phy_type 0
 *    (the core presents no HS PHY, so the driver takes its full-speed
 *    PHY branch), fs_phy_type 3, the remaining bits being queue-depth
 *    fields. GHWCFG4 declares no descriptor DMA (bit 30 clear), so the
 *    device stack uses the buffered (slave) path.
 *  - DAINT reads 0 and DEACHINT-style aggregation is not generated: the
 *    endpoint-interrupt branch of the IRQ handler is never entered.
 *
 * OUT OF SCOPE: the data path (no packet ever reaches GRXFSIZ-sized
 * FIFOs, so a driver transferring data would spin in
 * epin_write_tx_fifo() / the RXFLVL drain), host mode, enumeration and
 * remote wakeup. The model's purpose is init-sequence survival.
 */

#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/registerfields.h"
#include "migration/vmstate.h"
#include "hw/misc/stm32n6_usb.h"

/* GRSTCTL (USB_OTG_GRSTCTL_* in the CMSIS header) */
FIELD(USB_GRSTCTL, CSRST, 0, 1);
FIELD(USB_GRSTCTL, HSRST, 1, 1);
FIELD(USB_GRSTCTL, FCRST, 2, 1);
FIELD(USB_GRSTCTL, RXFFLSH, 4, 1);
FIELD(USB_GRSTCTL, TXFFLSH, 5, 1);
FIELD(USB_GRSTCTL, TXFNUM, 6, 5);
FIELD(USB_GRSTCTL, CSRSTDONE, 29, 1);
FIELD(USB_GRSTCTL, DMAREQ, 30, 1);
FIELD(USB_GRSTCTL, AHBIDL, 31, 1);

/* GAHBCFG */
FIELD(USB_GAHBCFG, GINT, 0, 1);

/*
 * GINTSTS bit 28: STOPSCLK clock-gating status (the ST CMSIS header
 * labels this position CIDSCHG; the DWC2 databook defines STOPSCLK
 * there for cores without a soft ID pin, which is the case here).
 */
FIELD(USB_GINTSTS, STOPSCLK, 28, 1);

/* PCGCTL */
FIELD(USB_PCGCTL, STOPCLK, 0, 1);

/* GSNPSID: DWC2 core identity, rev field 0x203A (< 4.20a style CSRST). */
#define USB_GSNPSID_VALUE       0x4F54203A
/* GHWCFG2 model choice; see the header comment for the decode. */
#define USB_GHWCFG2_VALUE       0x0F000310
/* GHWCFG4: 9 IN endpoints, 16-bit PHY, no descriptor DMA. */
#define USB_GHWCFG4_VALUE       0x24004000
/* GHWCFG3 size fields: 19-bit xfer counter, 10-bit packet counter. */
#define USB_GHWCFG3_SIZES       0x68

/* The FIFO size registers keep their contents across a core soft reset. */
static void stm32n6_usb_core_reset(Stm32n6UsbState *s)
{
    uint32_t grxfsiz = s->regs[STM32N6_USB_GRXFSIZ / 4];
    uint32_t gnptxfsiz = s->regs[STM32N6_USB_GNPTXFSIZ / 4];
    uint32_t hptxfsiz = s->regs[STM32N6_USB_HPTXFSIZ / 4];
    uint32_t dieptxf[15];
    unsigned n;

    for (n = 0; n < ARRAY_SIZE(dieptxf); n++) {
        dieptxf[n] = s->regs[(STM32N6_USB_DIEPTXF + 4 * n) / 4];
    }

    memset(s->regs, 0, sizeof(s->regs));

    s->regs[STM32N6_USB_GRXFSIZ / 4] = grxfsiz;
    s->regs[STM32N6_USB_GNPTXFSIZ / 4] = gnptxfsiz;
    s->regs[STM32N6_USB_HPTXFSIZ / 4] = hptxfsiz;
    for (n = 0; n < ARRAY_SIZE(dieptxf); n++) {
        s->regs[(STM32N6_USB_DIEPTXF + 4 * n) / 4] = dieptxf[n];
    }

    /* The reset is complete by the time the write returns. */
    s->regs[STM32N6_USB_GRSTCTL / 4] = R_USB_GRSTCTL_CSRSTDONE_MASK;
}

/*
 * The interrupt line is masked status gated by the global interrupt
 * enable. Nothing ever sets a status bit, so this settles at 0; the
 * STOPSCLK mirror is status, not an interrupt, and is excluded.
 */
static void stm32n6_usb_update_irq(Stm32n6UsbState *s)
{
    uint32_t pending = s->regs[STM32N6_USB_GINTSTS / 4] &
                       ~R_USB_GINTSTS_STOPSCLK_MASK;
    bool level = pending & s->regs[STM32N6_USB_GINTMSK / 4] &&
                 s->regs[STM32N6_USB_GAHBCFG / 4] & R_USB_GAHBCFG_GINT_MASK;

    qemu_set_irq(s->irq, level);
}

static bool stm32n6_usb_addr_is_ep(hwaddr addr, unsigned *reg)
{
    hwaddr off;

    if (addr >= STM32N6_USB_EPIN_BASE &&
        addr < STM32N6_USB_EPIN_BASE +
               STM32N6_USB_EP_COUNT * STM32N6_USB_EP_STRIDE) {
        off = addr - STM32N6_USB_EPIN_BASE;
    } else if (addr >= STM32N6_USB_EPOUT_BASE &&
               addr < STM32N6_USB_EPOUT_BASE +
                      STM32N6_USB_EP_COUNT * STM32N6_USB_EP_STRIDE) {
        off = addr - STM32N6_USB_EPOUT_BASE;
    } else {
        return false;
    }
    *reg = off % STM32N6_USB_EP_STRIDE;
    return true;
}

static uint64_t stm32n6_usb_read(void *opaque, hwaddr addr, unsigned size)
{
    Stm32n6UsbState *s = opaque;
    unsigned reg;

    if (addr >= STM32N6_USB_FIFO_BASE) {
        hwaddr off = addr - STM32N6_USB_FIFO_BASE;

        if (off < (hwaddr)s->fifo_depth * 4) {
            return s->fifo[off / 4];
        }
        return 0;
    }

    switch (addr) {
    case STM32N6_USB_GRSTCTL:
        /* Reset and flush requests self-clear; AHB idle always wins. */
        return s->regs[addr / 4] | R_USB_GRSTCTL_AHBIDL_MASK;
    case STM32N6_USB_GINTSTS:
        /* Never-set interrupt state plus the clock-gating mirror. */
        return (s->regs[addr / 4] & ~R_USB_GINTSTS_STOPSCLK_MASK) |
               (s->regs[STM32N6_USB_PCGCTL / 4] & R_USB_PCGCTL_STOPCLK_MASK ?
                R_USB_GINTSTS_STOPSCLK_MASK : 0);
    case STM32N6_USB_GRXSTSR:
    case STM32N6_USB_GRXSTSP:
    case STM32N6_USB_HNPTXSTS:
        /* No traffic: the status queues read empty. */
        return 0;
    case STM32N6_USB_GSNPSID:
        return USB_GSNPSID_VALUE;
    case STM32N6_USB_GHWCFG1:
        return 0;
    case STM32N6_USB_GHWCFG2:
        return USB_GHWCFG2_VALUE;
    case STM32N6_USB_GHWCFG3:
        return (s->fifo_depth << 16) | USB_GHWCFG3_SIZES;
    case STM32N6_USB_GHWCFG4:
        return USB_GHWCFG4_VALUE;
    case STM32N6_USB_DAINT:
        return 0;
    default:
        break;
    }

    if (stm32n6_usb_addr_is_ep(addr, &reg) && reg == STM32N6_USB_DTXFSTS) {
        /* No traffic: the Tx FIFO reports no free space needed. */
        return 0;
    }

    return s->regs[addr / 4];
}

static void stm32n6_usb_write(void *opaque, hwaddr addr, uint64_t value,
                              unsigned size)
{
    Stm32n6UsbState *s = opaque;
    uint32_t v = value;
    unsigned reg;

    if (addr >= STM32N6_USB_FIFO_BASE) {
        hwaddr off = addr - STM32N6_USB_FIFO_BASE;

        if (off < (hwaddr)s->fifo_depth * 4) {
            s->fifo[off / 4] = v;
        }
        return;
    }

    switch (addr) {
    case STM32N6_USB_GRSTCTL:
        if (v & R_USB_GRSTCTL_CSRST_MASK) {
            stm32n6_usb_core_reset(s);
        } else {
            s->regs[addr / 4] &= ~R_USB_GRSTCTL_CSRSTDONE_MASK;
            /*
             * Done flag is write-1-to-clear; the other stored fields
             * (TXFNUM, DMAREQ) take the written value.
             */
            s->regs[addr / 4] = (s->regs[addr / 4] &
                                 R_USB_GRSTCTL_CSRSTDONE_MASK) |
                                (v & (R_USB_GRSTCTL_TXFNUM_MASK |
                                      R_USB_GRSTCTL_DMAREQ_MASK));
        }
        break;
    case STM32N6_USB_GOTGINT:
        /* W1C status: nothing ever sets these, so they stay 0. */
        s->regs[addr / 4] &= ~v;
        break;
    case STM32N6_USB_GINTSTS:
        /* W1C status; the clock-gating mirror bit is not clearable. */
        s->regs[addr / 4] &= ~(v & ~R_USB_GINTSTS_STOPSCLK_MASK);
        break;
    case STM32N6_USB_GRXSTSR:
    case STM32N6_USB_GRXSTSP:
    case STM32N6_USB_HNPTXSTS:
    case STM32N6_USB_GSNPSID:
    case STM32N6_USB_GHWCFG1:
    case STM32N6_USB_GHWCFG2:
    case STM32N6_USB_GHWCFG3:
    case STM32N6_USB_GHWCFG4:
    case STM32N6_USB_DAINT:
        /* Read-only status and configuration: writes are dropped. */
        break;
    default:
        if (stm32n6_usb_addr_is_ep(addr, &reg) &&
            (reg == STM32N6_USB_DTXFSTS || reg == STM32N6_USB_DIEPINT)) {
            /*
             * The Tx FIFO status reads empty and the endpoint W1C
             * status (offset +0x08 in both the IN and OUT blocks) never
             * accumulates: writes are dropped.
             */
            break;
        }
        s->regs[addr / 4] = v;
        break;
    }

    stm32n6_usb_update_irq(s);
}

static const MemoryRegionOps stm32n6_usb_ops = {
    .read = stm32n6_usb_read,
    .write = stm32n6_usb_write,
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

static void stm32n6_usb_reset_hold(Object *obj, ResetType type)
{
    Stm32n6UsbState *s = STM32N6_USB(obj);

    memset(s->regs, 0, sizeof(s->regs));
    stm32n6_usb_update_irq(s);
}

static void stm32n6_usb_realize(DeviceState *dev, Error **errp)
{
    Stm32n6UsbState *s = STM32N6_USB(dev);

    if (s->fifo_depth == 0 || s->fifo_depth > STM32N6_USB_FIFO_DEPTH_MAX) {
        error_setg(errp, "%s: fifo-depth must be 1..%d", TYPE_STM32N6_USB,
                   STM32N6_USB_FIFO_DEPTH_MAX);
        return;
    }
    s->fifo = g_new0(uint32_t, s->fifo_depth);
}

static void stm32n6_usb_finalize(Object *obj)
{
    Stm32n6UsbState *s = STM32N6_USB(obj);

    g_free(s->fifo);
}

static const Property stm32n6_usb_properties[] = {
    DEFINE_PROP_UINT32("fifo-depth", Stm32n6UsbState, fifo_depth,
                       STM32N6_USB_FIFO_DEPTH_DEFAULT),
};

static const VMStateDescription vmstate_stm32n6_usb = {
    .name = TYPE_STM32N6_USB,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (VMStateField[]) {
        VMSTATE_UINT32(fifo_depth, Stm32n6UsbState),
        VMSTATE_UINT32_ARRAY(regs, Stm32n6UsbState,
                             STM32N6_USB_REG_WORDS),
        VMSTATE_VARRAY_UINT32(fifo, Stm32n6UsbState, fifo_depth, 0,
                              vmstate_info_uint32, uint32_t),
        VMSTATE_END_OF_LIST()
    }
};

static void stm32n6_usb_init(Object *obj)
{
    Stm32n6UsbState *s = STM32N6_USB(obj);

    memory_region_init_io(&s->mmio, obj, &stm32n6_usb_ops, s,
                          TYPE_STM32N6_USB, STM32N6_USB_MMIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mmio);
    qdev_init_gpio_out_named(DEVICE(obj), &s->irq, STM32N6_USB_IRQ_NAME, 1);
}

static void stm32n6_usb_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    device_class_set_props(dc, stm32n6_usb_properties);
    dc->realize = stm32n6_usb_realize;
    dc->desc = "STM32N6 USB OTG core (DWC2 device-mode register shell)";
    dc->vmsd = &vmstate_stm32n6_usb;
    rc->phases.hold = stm32n6_usb_reset_hold;
}

static const TypeInfo stm32n6_usb_info = {
    .name = TYPE_STM32N6_USB,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(Stm32n6UsbState),
    .instance_init = stm32n6_usb_init,
    .instance_finalize = stm32n6_usb_finalize,
    .class_init = stm32n6_usb_class_init,
};

/*
 * USB HS PHY controller: three plain RW registers. The CMSIS header
 * declares no read-only PLL-ready or lock bit in USBPHYC_CR (its bits
 * RETENABLEN1, AUTORSMENB1, CMN, FSEL, OTGDISABLE0, DRVVBUS0 and
 * SELOTGDBG are all control bits), so there is nothing to force to 1:
 * the BSP sequence clearing FSEL then writing
 * OTGDISABLE0 | FSEL=2 | CMN | enable back reads exactly what it wrote.
 */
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
    .fields = (VMStateField[]) {
        VMSTATE_UINT32(cr, Stm32n6UsbPhycState),
        VMSTATE_UINT32(trim1cr, Stm32n6UsbPhycState),
        VMSTATE_UINT32(trim2cr, Stm32n6UsbPhycState),
        VMSTATE_END_OF_LIST()
    }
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

static const TypeInfo stm32n6_usb_phyc_info = {
    .name = TYPE_STM32N6_USBPHYC,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(Stm32n6UsbPhycState),
    .instance_init = stm32n6_usb_phyc_init,
    .class_init = stm32n6_usb_phyc_class_init,
};

static void stm32n6_usb_register_types(void)
{
    type_register_static(&stm32n6_usb_info);
    type_register_static(&stm32n6_usb_phyc_info);
}

type_init(stm32n6_usb_register_types)
