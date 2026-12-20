/*
 * STM32N6 Tamper and backup registers (TAMP)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Register offsets, bit positions and reset values follow TAMP_TypeDef
 * and RM0486 section 62 ("Tamper detection and backup registers").
 *
 * Behaviour implemented:
 *  - 32 backup registers BKP0R..BKP31R at 0x100, with the RM0486 62.3.11
 *    access rules layered as:
 *      * CR2.BKBLOCK = 1 or any active tamper flag TAMP1F..TAMP7F set
 *        blocks the whole backup register space (reads return 0, writes
 *        are dropped),
 *      * SECCFGR.BKPRWSEC = n: BKP0..BKP(n-1) need secure access to read
 *        or write,
 *      * SECCFGR.BKPWSEC = m: BKP n..BKP(m-1) need secure access to
 *        write (reads allowed),
 *      * PRIVCFGR.BKPRWPRIV / BKPWPRIV require privileged mode for
 *        read+write / write of the whole backup space (single bits),
 *      * SECCFGR.BHKLOCK = 1 (write-1, released by BKERASE) blocks
 *        BKP0..BKP7,
 *      * CR2.BKERASE write-1: zeroes all backup registers, releases
 *        BHKLOCK, self-clears.
 *  - external tamper inputs "tamp"[0..6] = TAMP_IN1..7 with edge mode
 *    (FLTCR.TAMPFLT == 0: rising for TAMPxTRG = 0, falling for 1) and
 *    level mode (TAMPFLT != 0: reaching the TRG-selected level),
 *    CR1.TAMPxE enable gate, CR2.TAMP1..3MSK flag masking and CR2
 *    TAMPxPOM potential-mode select (protection mode POM = 0 erases the
 *    backup registers on the event),
 *  - IER / SR / MISR / SMISR / SCR flag engine for TAMP1..7 and the
 *    documented ITAMP bits (clearable through SCR; no internal monitor
 *    source ever raises them),
 *  - monotonic counter 1: reads the count, any write increments it
 *    (saturating at 0xFFFFFFFF), gated by CNT1SEC / CNT1PRIV,
 *  - SECCFGR.TAMPSEC / PRIVCFGR.TAMPPRIV read-protection of the control
 *    status space (denied reads return 0, denied writes are dropped:
 *    the RM defines no bus error) and the SECCFGR / PRIVCFGR write
 *    gates, enforced from MemTxAttrs.
 *
 * Documented simplifications:
 *  - Internal tampers (ITAMP1..9, ITAMP11: BOR, PWR glitches, clock
 *    security, temperature, VBAT, active-tamper match...) are modelled
 *    only as flag bits: their enable, mask and clear paths work but no
 *    source ever raises them.
 *  - Active tamper (ATCR1.FLTEN, TAMP_OUTx/TAMP_ALARMx) and the FLTCR
 *    debounce filter timing are stored, never driven; ATOR is a read-only
 *    status register and reads 0.
 *  - CR3 ITAMPxPOM: internal tampers never fire, so the potential-mode
 *    bits there have no observable effect.
 *  - Backup-domain power loss is not modelled: a single reset level is
 *    used, so the counter and backup registers are reset to their
 *    RM0486 table 602 reset values on every QEMU reset (hardware keeps
 *    them across system resets).
 *  - The tamper event "TAMP_OUT" pulse routing (CR1 BKP, RTC TAMPOE) is
 *    not wired; only the two "irq" outputs are observable.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/core/irq.h"
#include "hw/core/resettable.h"
#include "migration/vmstate.h"
#include "exec/memattrs.h"
#include "hw/misc/stm32n6_tamp.h"

/* TAMP_CR1: TAMP1..7E bits 6:0, ITAMP1..9E bits 24:16, ITAMP11E bit 26 */
#define CR1_TAMP_EN       0x0000007fu
#define CR1_ITAMP_EN      0x05ff0000u
#define CR1_WMASK         (CR1_TAMP_EN | CR1_ITAMP_EN)

/* TAMP_CR2 */
#define CR2_TAMP_POM      0x0000007fu   /* 1 = potential mode (no erase) */
#define CR2_TAMP_MSK      (7u << 16)    /* TAMP1..3 flag masking */
#define CR2_BKBLOCK       BIT(22)
#define CR2_BKERASE       BIT(23)       /* write-1 action, reads as 0 */
#define CR2_TAMP_TRG      0x7f000000u   /* TAMP1..7 trigger edge select */
#define CR2_WMASK         (CR2_TAMP_POM | CR2_TAMP_MSK | CR2_BKBLOCK | \
                           CR2_TAMP_TRG)

/* TAMP_CR3: ITAMP1..9 POM bits 8:0, ITAMP11 POM bit 10 */
#define CR3_WMASK         0x000005ffu

/* TAMP_FLTCR (positions per CMSIS): FREQ 2:0, FLT 4:3, PRCH 6:5, PUDIS 7 */
#define FLTCR_TAMPFLT(v)  (((v) >> 3) & 3u)
#define FLTCR_WMASK       0xffu

/* ATCR1: AM 6:0, ATOSEL1..4 15:8, ATCKSEL 19:16, ATPER 26:24,
 * ATOSHARE 30, FLTEN 31 */
#define ATCR1_WMASK       0xc70fff7fu

/* ATCR2: ATOSEL1..7, 3 bits each starting at bit 8 (bits 28:8) */
#define ATCR2_WMASK       0x1fffff00u

/* TAMP_SECCFGR */
#define SEC_TAMPSEC       BIT(31)
#define SEC_BHKLOCK       BIT(30)       /* write-1, released by BKERASE */
#define SEC_BKPWSEC(v)    (((v) >> 16) & 0xffu)
#define SEC_CNT1SEC       BIT(15)
#define SEC_BKPRWSEC(v)   ((v) & 0xffu)
#define SEC_WMASK         (SEC_TAMPSEC | 0x00ff80ffu)

/* TAMP_PRIVCFGR */
#define PRV_TAMPPRIV      BIT(31)
#define PRV_BKPWPRIV      BIT(30)
#define PRV_BKPRWPRIV     BIT(29)
#define PRV_CNT1PRIV      BIT(15)
#define PRV_WMASK         (PRV_TAMPPRIV | PRV_BKPWPRIV | PRV_BKPRWPRIV | \
                           PRV_CNT1PRIV)

/* flag positions shared by IER / SR / MISR / SMISR / SCR */
#define FLAG_TAMP         0x0000007fu   /* TAMP1F..TAMP7F */
#define FLAG_ITAMP        0x05ff0000u   /* ITAMP1..9F, ITAMP11F */
#define FLAG_WMASK        (FLAG_TAMP | FLAG_ITAMP)

#define TAMP_OR_WMASK     BIT(0)        /* VCOREMEN */
#define TAMP_RPCFGR_WMASK BIT(0)        /* RPCFG0 */

static void stm32n6_tamp_update_irq(Stm32n6TampState *s)
{
    uint32_t masked = s->sr & s->ier;

    if (s->seccfgr & SEC_TAMPSEC) {
        qemu_set_irq(s->irq[STM32N6_TAMP_IRQ_NONSECURE], 0);
        qemu_set_irq(s->irq[STM32N6_TAMP_IRQ_SECURE], masked != 0);
    } else {
        qemu_set_irq(s->irq[STM32N6_TAMP_IRQ_NONSECURE], masked != 0);
        qemu_set_irq(s->irq[STM32N6_TAMP_IRQ_SECURE], 0);
    }
}

/*
 * Control and status readout is protected as a block: with SECCFGR
 * .TAMPSEC (nonsecure requester) or PRIVCFGR.TAMPPRIV (unprivileged
 * requester) the registers read as 0 and writes are ignored. SECCFGR,
 * PRIVCFGR and MISR stay readable so the nonsecure interrupt status
 * remains serviceable; SMISR reads follow the same block rule.
 */
static bool stm32n6_tamp_blocked(Stm32n6TampState *s, MemTxAttrs attrs)
{
    return (!attrs.secure && (s->seccfgr & SEC_TAMPSEC)) ||
           (attrs.user && (s->privcfgr & PRV_TAMPPRIV));
}

/* backup register access rules (RM0486 62.3.11) */
static bool stm32n6_tamp_bkp_ok(Stm32n6TampState *s, MemTxAttrs attrs,
                                bool write, unsigned idx)
{
    unsigned rwsec = SEC_BKPRWSEC(s->seccfgr);
    unsigned wsec = SEC_BKPWSEC(s->seccfgr);

    /* any active tamper flag or the manual block kills the whole space */
    if (s->sr & FLAG_TAMP) {
        return false;
    }
    if (s->cr2 & CR2_BKBLOCK) {
        return false;
    }
    if (stm32n6_tamp_blocked(s, attrs)) {
        return false;
    }
    if ((s->seccfgr & SEC_BHKLOCK) && idx < 8) {
        return false;
    }
    if (!attrs.secure && (idx < rwsec || (write && idx < wsec))) {
        return false;
    }
    if (attrs.user &&
        ((s->privcfgr & PRV_BKPRWPRIV) ||
         (write && (s->privcfgr & PRV_BKPWPRIV)))) {
        return false;
    }
    return true;
}

/*
 * Tamper event on input line x (0-based, TAMP(x+1)): masked events are
 * completely discarded (flag stays clear), protection-mode events
 * (TAMPxPOM = 0) also erase the backup registers.
 */
static void stm32n6_tamp_event(Stm32n6TampState *s, unsigned x)
{
    if (x < 3 && (s->cr2 & (BIT(16) << x))) {
        return;
    }
    s->sr |= BIT(x);
    if (!(s->cr2 & (BIT(0) << x))) {
        /* protection mode: erase the backup registers */
        memset(s->bkp, 0, sizeof(s->bkp));
        s->seccfgr &= ~SEC_BHKLOCK;
    }
    stm32n6_tamp_update_irq(s);
}

/* "tamp" input: external tamper pins, edge or level detection */
static void stm32n6_tamp_input_irq(void *opaque, int n, int level)
{
    Stm32n6TampState *s = STM32N6_TAMP(opaque);
    bool trg, active;

    if (n < 0 || n >= STM32N6_TAMP_INPUT_COUNT) {
        return;
    }
    /* TAMPxTRG = 0: active edge rising / active level low;
     * TAMPxTRG = 1: active edge falling / active level high */
    trg = (s->cr2 >> (24 + n)) & 1;
    if (FLTCR_TAMPFLT(s->fltcr) == 0) {
        active = trg ? (level == 0) : (level != 0);
    } else {
        active = trg ? (level != 0) : (level == 0);
    }
    s->tamp_level[n] = level ? 1 : 0;
    if (!(s->cr1 & (BIT(0) << n))) {
        return;   /* disabled input: only the level is tracked */
    }
    if (active) {
        stm32n6_tamp_event(s, n);
    }
}

static uint64_t stm32n6_tamp_read_raw(void *opaque, hwaddr offset,
                                      uint64_t size, MemTxAttrs attrs)
{
    Stm32n6TampState *s = STM32N6_TAMP(opaque);
    uint32_t masked = s->sr & s->ier;

    if (offset >= STM32N6_TAMP_BKP0 &&
        offset < STM32N6_TAMP_BKP0 + 4 * STM32N6_TAMP_BKP_COUNT) {
        unsigned idx = (offset - STM32N6_TAMP_BKP0) / 4;

        return stm32n6_tamp_bkp_ok(s, attrs, false, idx) ? s->bkp[idx] : 0;
    }

    switch (offset) {
    case STM32N6_TAMP_SECCFGR:
        return s->seccfgr;
    case STM32N6_TAMP_PRIVCFGR:
        return s->privcfgr;
    case STM32N6_TAMP_MISR:
        return (s->seccfgr & SEC_TAMPSEC) ? 0 : masked;
    default:
        break;
    }

    if (stm32n6_tamp_blocked(s, attrs)) {
        return 0;
    }
    switch (offset) {
    case STM32N6_TAMP_CR1:
        return s->cr1;
    case STM32N6_TAMP_CR2:
        return s->cr2;
    case STM32N6_TAMP_CR3:
        return s->cr3;
    case STM32N6_TAMP_FLTCR:
        return s->fltcr;
    case STM32N6_TAMP_ATCR1:
        return s->atcr1;
    case STM32N6_TAMP_ATSEEDR:
        return s->atseedr;
    case STM32N6_TAMP_ATOR:
        return s->ator;
    case STM32N6_TAMP_ATCR2:
        return s->atcr2;
    case STM32N6_TAMP_IER:
        return s->ier;
    case STM32N6_TAMP_SR:
        return s->sr & FLAG_WMASK;
    case STM32N6_TAMP_SMISR:
        return (s->seccfgr & SEC_TAMPSEC) ? masked : 0;
    case STM32N6_TAMP_SCR:
        return 0;
    case STM32N6_TAMP_COUNT1R:
        if ((!attrs.secure && (s->seccfgr & SEC_CNT1SEC)) ||
            (attrs.user && (s->privcfgr & PRV_CNT1PRIV))) {
            return 0;
        }
        return s->count1r;
    case STM32N6_TAMP_OR:
        return s->orr;
    case STM32N6_TAMP_RPCFGR:
        return s->rpcfgr;
    default:
        qemu_log_mask(LOG_UNIMP, "%s: unimplemented read at 0x%"
                      HWADDR_PRIx "\n", __func__, offset);
        return 0;
    }
}

static void stm32n6_tamp_write_raw(void *opaque, hwaddr offset,
                                   uint64_t value, unsigned size,
                                   MemTxAttrs attrs)
{
    Stm32n6TampState *s = STM32N6_TAMP(opaque);
    uint32_t v = value;

    if (offset >= STM32N6_TAMP_BKP0 &&
        offset < STM32N6_TAMP_BKP0 + 4 * STM32N6_TAMP_BKP_COUNT) {
        unsigned idx = (offset - STM32N6_TAMP_BKP0) / 4;

        if (!stm32n6_tamp_bkp_ok(s, attrs, true, idx)) {
            qemu_log_mask(LOG_GUEST_ERROR, "%s: BKP%u denied write\n",
                          __func__, idx);
            return;
        }
        s->bkp[idx] = v;
        return;
    }

    switch (offset) {
    case STM32N6_TAMP_SECCFGR:
        if (!attrs.secure) {
            qemu_log_mask(LOG_GUEST_ERROR, "%s: nonsecure SECCFGR write "
                          "dropped\n", __func__);
            return;
        }
        /* BHKLOCK is write-1; BKERASE (or backup-domain reset) clears it */
        s->seccfgr = (v & SEC_WMASK) |
                     ((s->seccfgr | (v & SEC_BHKLOCK)) & SEC_BHKLOCK);
        stm32n6_tamp_update_irq(s);
        return;
    case STM32N6_TAMP_PRIVCFGR:
        if (attrs.user) {
            qemu_log_mask(LOG_GUEST_ERROR, "%s: unprivileged PRIVCFGR "
                          "write dropped\n", __func__);
            return;
        }
        s->privcfgr = v & PRV_WMASK;
        return;
    default:
        break;
    }

    if (stm32n6_tamp_blocked(s, attrs)) {
        return;   /* protected: the write is ignored */
    }
    switch (offset) {
    case STM32N6_TAMP_CR1:
        s->cr1 = v & CR1_WMASK;
        break;
    case STM32N6_TAMP_CR2:
        s->cr2 = v & CR2_WMASK;
        if (v & CR2_BKERASE) {
            /* erase the backup registers, release BHKLOCK, self-clear */
            memset(s->bkp, 0, sizeof(s->bkp));
            s->seccfgr &= ~SEC_BHKLOCK;
        }
        break;
    case STM32N6_TAMP_CR3:
        s->cr3 = v & CR3_WMASK;
        break;
    case STM32N6_TAMP_FLTCR:
        s->fltcr = v & FLTCR_WMASK;
        break;
    case STM32N6_TAMP_ATCR1:
        s->atcr1 = v & ATCR1_WMASK;
        break;
    case STM32N6_TAMP_ATSEEDR:
        s->atseedr = v;   /* SEED[31:0] occupies the full register */
        break;
    case STM32N6_TAMP_ATOR:
        break;            /* read-only status register */
    case STM32N6_TAMP_ATCR2:
        s->atcr2 = v & ATCR2_WMASK;
        break;
    case STM32N6_TAMP_IER:
        s->ier = v & FLAG_WMASK;
        stm32n6_tamp_update_irq(s);
        break;
    case STM32N6_TAMP_SCR:
        s->sr &= ~(v & FLAG_WMASK);
        stm32n6_tamp_update_irq(s);
        break;
    case STM32N6_TAMP_COUNT1R:
        if ((!attrs.secure && (s->seccfgr & SEC_CNT1SEC)) ||
            (attrs.user && (s->privcfgr & PRV_CNT1PRIV))) {
            break;
        }
        /* any write increments the monotonic counter */
        if (s->count1r != UINT32_MAX) {
            s->count1r++;
        }
        break;
    case STM32N6_TAMP_OR:
        s->orr = v & TAMP_OR_WMASK;
        break;
    case STM32N6_TAMP_RPCFGR:
        s->rpcfgr = v & TAMP_RPCFGR_WMASK;
        break;
    case STM32N6_TAMP_SR:
        break;   /* read-only: flags are cleared through SCR */
    case STM32N6_TAMP_MISR:
    case STM32N6_TAMP_SMISR:
        break;   /* read-only registers: writes have no effect */
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "%s: bad write offset 0x%"
                      HWADDR_PRIx "\n", __func__, offset);
        break;
    }
}

/*
 * This tree's MemoryRegionOps contract: MemTxResult with a value
 * out-parameter. Denied secure/privilege accesses are not reported as
 * bus errors: RM0486 defines them as reads-as-zero / dropped writes, so
 * every handled access returns MEMTX_OK.
 */
static MemTxResult stm32n6_tamp_read(void *opaque, hwaddr addr,
                                     uint64_t *data, unsigned size,
                                     MemTxAttrs attrs)
{
    *data = stm32n6_tamp_read_raw(opaque, addr, size, attrs);
    return MEMTX_OK;
}

static MemTxResult stm32n6_tamp_write(void *opaque, hwaddr addr,
                                      uint64_t value, unsigned size,
                                      MemTxAttrs attrs)
{
    stm32n6_tamp_write_raw(opaque, addr, value, size, attrs);
    return MEMTX_OK;
}

static const MemoryRegionOps stm32n6_tamp_ops = {
    .read_with_attrs = stm32n6_tamp_read,
    .write_with_attrs = stm32n6_tamp_write,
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

static void stm32n6_tamp_reset_hold(Object *obj, ResetType type)
{
    Stm32n6TampState *s = STM32N6_TAMP(obj);

    /*
     * Backup-domain registers survive warm resets on hardware; with no
     * VBAT/power-loss model there is a single reset level and everything
     * goes to its RM0486 table 602 reset value.
     */
    s->cr1 = 0;
    s->cr2 = 0;
    s->cr3 = 0;
    s->fltcr = 0;
    s->atcr1 = STM32N6_TAMP_ATCR1_RESET;
    s->atseedr = 0;
    s->ator = 0;
    s->atcr2 = 0;
    s->seccfgr = 0;
    s->privcfgr = 0;
    s->ier = 0;
    s->sr = 0;
    s->count1r = 0;
    s->orr = 0;
    s->rpcfgr = 0;
    memset(s->bkp, 0, sizeof(s->bkp));
    memset(s->tamp_level, 0, sizeof(s->tamp_level));

    stm32n6_tamp_update_irq(s);
}

static int stm32n6_tamp_post_load(void *opaque, int version_id)
{
    Stm32n6TampState *s = opaque;

    stm32n6_tamp_update_irq(s);
    return 0;
}

static const VMStateDescription vmstate_stm32n6_tamp = {
    .name = TYPE_STM32N6_TAMP,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = stm32n6_tamp_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(cr1, Stm32n6TampState),
        VMSTATE_UINT32(cr2, Stm32n6TampState),
        VMSTATE_UINT32(cr3, Stm32n6TampState),
        VMSTATE_UINT32(fltcr, Stm32n6TampState),
        VMSTATE_UINT32(atcr1, Stm32n6TampState),
        VMSTATE_UINT32(atseedr, Stm32n6TampState),
        VMSTATE_UINT32(ator, Stm32n6TampState),
        VMSTATE_UINT32(atcr2, Stm32n6TampState),
        VMSTATE_UINT32(seccfgr, Stm32n6TampState),
        VMSTATE_UINT32(privcfgr, Stm32n6TampState),
        VMSTATE_UINT32(ier, Stm32n6TampState),
        VMSTATE_UINT32(sr, Stm32n6TampState),
        VMSTATE_UINT32(count1r, Stm32n6TampState),
        VMSTATE_UINT32(orr, Stm32n6TampState),
        VMSTATE_UINT32(rpcfgr, Stm32n6TampState),
        VMSTATE_UINT32_ARRAY(bkp, Stm32n6TampState,
                             STM32N6_TAMP_BKP_COUNT),
        VMSTATE_UINT8_ARRAY(tamp_level, Stm32n6TampState,
                            STM32N6_TAMP_INPUT_COUNT),
        VMSTATE_END_OF_LIST()
    }
};

static void stm32n6_tamp_init(Object *obj)
{
    Stm32n6TampState *s = STM32N6_TAMP(obj);

    memory_region_init_io(&s->mmio, obj, &stm32n6_tamp_ops, s,
                          TYPE_STM32N6_TAMP, STM32N6_TAMP_MMIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mmio);
    qdev_init_gpio_out_named(DEVICE(obj), s->irq, STM32N6_TAMP_IRQ_NAME,
                             STM32N6_TAMP_IRQ_COUNT);
    qdev_init_gpio_in_named(DEVICE(obj), stm32n6_tamp_input_irq,
                            STM32N6_TAMP_INPUT_NAME,
                            STM32N6_TAMP_INPUT_COUNT);
}

static void stm32n6_tamp_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->desc = "STM32N6 tamper detection and backup registers (TAMP)";
    dc->vmsd = &vmstate_stm32n6_tamp;
    rc->phases.hold = stm32n6_tamp_reset_hold;
}

static const TypeInfo stm32n6_tamp_types[] = {
    {
        .name = TYPE_STM32N6_TAMP,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(Stm32n6TampState),
        .instance_init = stm32n6_tamp_init,
        .class_init = stm32n6_tamp_class_init,
    },
};

DEFINE_TYPES(stm32n6_tamp_types)
