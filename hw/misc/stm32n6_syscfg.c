/*
 * STM32N6 system configuration controller (SYSCFG)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 * See the COPYING file in the top-level directory.
 *
 * Behavioural contract (RM0486 chapter 16):
 *
 *   - Register shell over the CMSIS SYSCFG_TypeDef span with the RM reset
 *     values applied (table 82). Bits documented as reserved keep their
 *     reset value: a write only updates the documented field mask.
 *   - I/O compensation cells (VDD, VDDIO2..VDDIO5): SYSCFG_xCCCR holds
 *     CS/EN/RAPSRC[3:0]/RANSRC[3:0]. SYSCFG_xCCSR is read-only and is
 *     derived from it: READY is set as long as EN is set (so a
 *     HAL_SYSCFG_CompensationCellCmd() poll terminates on the first read)
 *     and APSRC/ANSRC report the RAPSRC/RANSRC codes, i.e. the cell is
 *     modelled as tracking to the code software just asked for. With
 *     EN = 0 the status register reads 0, matching the reset value.
 *   - SYSCFG_CM55TCMCR CFGDTCMSZ/CFGITCMSZ are write-once and locked
 *     together: the first write to the register takes them and no later
 *     write changes them until reset.
 *   - SYSCFG_CBR break-lock bits (CM55TCML/CM55CACHEL/BKPRAML/PVDEN/
 *     CM55L) are set-only: writing 1 sets them, writing 0 has no effect,
 *     only a reset clears them.
 *   - SYSCFG_CM55PAHBWPR PAHB_ERROR_ACK clears SYSCFG_AHBWP_ERROR_SR.
 *     No AHB write-posting error is ever recorded, so it stays 0.
 *   - SYSCFG_BOOTSR reads the BOOT0/BOOT1 pin values, which this machine
 *     ties low, so the register reads 0. SYSCFG_DEVICEID is read-only and
 *     reports DEV_ID 0x486 (STM32N6x5/x7xx) with the fixed 0x6 field the
 *     RM shows in bits 15:12 and REV_ID 0x1000 (revision A).
 *   - The LOCK* bits (SAU/MPU/DCAIC/TCM-gating/vector-table locks) and
 *     the CBR break routing are stored only: the resources they guard
 *     live in the NVIC, the TCM interface or the timers, outside this
 *     device, so their effect cannot be enforced here.
 *   - Offsets without a documented register (the RM marks them reserved)
 *     are plain storage so legacy sequences do not fault; offsets past the
 *     CMSIS structure log UNIMP and are stored as well.
 */

#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/log.h"
#include "hw/core/sysbus.h"
#include "migration/vmstate.h"

#include "hw/misc/stm32n6_syscfg.h"

#define SYSCFG_BOOTCR             0x000
#define SYSCFG_CM55CR             0x004
#define SYSCFG_CM55TCMCR          0x008
#define SYSCFG_CM55RWMCR          0x00C
#define SYSCFG_INITSVTORCR        0x010
#define SYSCFG_INITNSVTORCR       0x014
#define SYSCFG_CM55RSTCR          0x018
#define SYSCFG_CM55PAHBWPR        0x01C
#define SYSCFG_VENCRAMCR          0x020
#define SYSCFG_POTTAMPRSTCR       0x024
#define SYSCFG_NPUNICQOSCR        0x028
#define SYSCFG_ICNEWRCR           0x034
#define SYSCFG_ICNCGCR            0x038
#define SYSCFG_VDDIO4CCCR         0x044
#define SYSCFG_VDDIO4CCSR         0x048
#define SYSCFG_VDDIO5CCCR         0x04C
#define SYSCFG_VDDIO5CCSR         0x050
#define SYSCFG_VDDIO2CCCR         0x054
#define SYSCFG_VDDIO2CCSR         0x058
#define SYSCFG_VDDIO3CCCR         0x05C
#define SYSCFG_VDDIO3CCSR         0x060
#define SYSCFG_VDDCCCR            0x064
#define SYSCFG_VDDCCSR            0x068
#define SYSCFG_CBR                0x06C
#define SYSCFG_SEC_AIDCR          0x070
#define SYSCFG_FMC_RETIMECR       0x074
#define SYSCFG_NPU_ICNCR          0x078
#define SYSCFG_BOOTSR             0x100
#define SYSCFG_AHBWP_ERROR_SR     0x104
#define SYSCFG_SMPSHDPCR          0x400
#define SYSCFG_SECPRIV_AIDCR      0x800
#define SYSCFG_DEVICEID           0xFF0

/* End of the CMSIS SYSCFG_TypeDef span; the rest of the window is slack. */
#define SYSCFG_STRUCT_END         0xFF4

/* SYSCFG_xCCCR / SYSCFG_xCCSR fields */
#define SYSCFG_CCCR_CS            (1U << 9)
#define SYSCFG_CCCR_EN            (1U << 8)
#define SYSCFG_CCCR_CODE          0x000000FFU
#define SYSCFG_CCCR_MASK          (SYSCFG_CCCR_CS | SYSCFG_CCCR_EN | \
                                   SYSCFG_CCCR_CODE)
#define SYSCFG_CCSR_READY         (1U << 8)

/* SYSCFG_CM55TCMCR: write-once TCM size fields */
#define SYSCFG_CM55TCMCR_SZ       0x000000FFU

/* SYSCFG_CM55PAHBWPR */
#define SYSCFG_PAHB_ERROR_ACK     0x00000001U

/* SYSCFG_CBR: set-only break routing locks */
#define SYSCFG_CBR_STICKY         (BIT(10) | BIT(9) | BIT(8) | BIT(2) | \
                                   BIT(0))

/* SYSCFG_DEVICEID: DEV_ID 0x486, RM reserved field 6, revision A */
#define SYSCFG_DEVICEID_VALUE     0x10006486U

#define SYSCFG_REG_RO             BIT(0)
#define SYSCFG_REG_STICKY         BIT(1)

typedef struct Stm32n6SyscfgReg {
    hwaddr offset;
    uint32_t reset;
    uint32_t mask;
    uint8_t flags;
} Stm32n6SyscfgReg;

static const Stm32n6SyscfgReg stm32n6_syscfg_regs[] = {
    { SYSCFG_BOOTCR,         0x00000000, 0x00000003, 0 },
    { SYSCFG_CM55CR,         0x00000000, 0x003F003F, 0 },
    { SYSCFG_CM55TCMCR,      0x00000087, 0x018700FF, 0 },
    { SYSCFG_CM55RWMCR,      0x00001020, 0x00003FFF, 0 },
    { SYSCFG_INITSVTORCR,    0x18000000, 0xFFFFFF80, 0 },
    { SYSCFG_INITNSVTORCR,   0x08000000, 0xFFFFFF80, 0 },
    { SYSCFG_CM55RSTCR,      0x00000000, 0x00000007, 0 },
    { SYSCFG_CM55PAHBWPR,    0x00000000, 0x00000001, 0 },
    { SYSCFG_VENCRAMCR,      0x00000000, 0x00000001, 0 },
    { SYSCFG_POTTAMPRSTCR,   0x00000000, 0x00000001, 0 },
    { SYSCFG_NPUNICQOSCR,    0x00000000, 0x00FFFFFF, 0 },
    { SYSCFG_ICNEWRCR,       0x00000000, 0x0000000F, 0 },
    { SYSCFG_ICNCGCR,        0x00000000, 0x00000007, 0 },
    { SYSCFG_VDDIO4CCCR,     0x00000078, SYSCFG_CCCR_MASK, 0 },
    { SYSCFG_VDDIO4CCSR,     0x00000000, 0x00000000, SYSCFG_REG_RO },
    { SYSCFG_VDDIO5CCCR,     0x00000078, SYSCFG_CCCR_MASK, 0 },
    { SYSCFG_VDDIO5CCSR,     0x00000000, 0x00000000, SYSCFG_REG_RO },
    { SYSCFG_VDDIO2CCCR,     0x00000078, SYSCFG_CCCR_MASK, 0 },
    { SYSCFG_VDDIO2CCSR,     0x00000000, 0x00000000, SYSCFG_REG_RO },
    { SYSCFG_VDDIO3CCCR,     0x00000078, SYSCFG_CCCR_MASK, 0 },
    { SYSCFG_VDDIO3CCSR,     0x00000000, 0x00000000, SYSCFG_REG_RO },
    { SYSCFG_VDDCCCR,        0x00000078, SYSCFG_CCCR_MASK, 0 },
    { SYSCFG_VDDCCSR,        0x00000000, 0x00000000, SYSCFG_REG_RO },
    { SYSCFG_CBR,            0x00000000, SYSCFG_CBR_STICKY,
        SYSCFG_REG_STICKY },
    { SYSCFG_SEC_AIDCR,      0x00000001, 0x00000007, 0 },
    { SYSCFG_FMC_RETIMECR,   0x00000000, 0x00000007, 0 },
    { SYSCFG_NPU_ICNCR,      0x00000000, 0x00000001, 0 },
    { SYSCFG_BOOTSR,         0x00000000, 0x00000000, SYSCFG_REG_RO },
    { SYSCFG_AHBWP_ERROR_SR, 0x00000000, 0x00000000, SYSCFG_REG_RO },
    { SYSCFG_SMPSHDPCR,      0x00000000, 0x0000000F, 0 },
    { SYSCFG_SECPRIV_AIDCR,  0x00000001, 0x00000007, 0 },
    { SYSCFG_DEVICEID,       SYSCFG_DEVICEID_VALUE, 0x00000000,
        SYSCFG_REG_RO },
};

static const Stm32n6SyscfgReg *stm32n6_syscfg_reg(hwaddr offset)
{
    size_t i;

    for (i = 0; i < ARRAY_SIZE(stm32n6_syscfg_regs); i++) {
        if (stm32n6_syscfg_regs[i].offset == offset) {
            return &stm32n6_syscfg_regs[i];
        }
    }
    return NULL;
}

/*
 * SYSCFG_xCCSR is derived from the control register four bytes below it:
 * not ready and no code while the cell is disabled, ready with the codes
 * software programmed once it is enabled.
 */
static uint32_t stm32n6_syscfg_comp_status(Stm32n6SyscfgState *s,
                                           hwaddr ccsr_offset)
{
    uint32_t cccr = s->regs[(ccsr_offset - 4) / 4];

    if (!(cccr & SYSCFG_CCCR_EN)) {
        return 0;
    }
    return SYSCFG_CCSR_READY | (cccr & SYSCFG_CCCR_CODE);
}

static bool stm32n6_syscfg_is_comp_status(hwaddr offset)
{
    return offset == SYSCFG_VDDIO4CCSR || offset == SYSCFG_VDDIO5CCSR ||
           offset == SYSCFG_VDDIO2CCSR || offset == SYSCFG_VDDIO3CCSR ||
           offset == SYSCFG_VDDCCSR;
}

static uint64_t stm32n6_syscfg_read(void *opaque, hwaddr offset,
                                    unsigned size)
{
    Stm32n6SyscfgState *s = STM32N6_SYSCFG(opaque);

    if (stm32n6_syscfg_is_comp_status(offset)) {
        return stm32n6_syscfg_comp_status(s, offset);
    }

    return s->regs[offset / 4];
}

static void stm32n6_syscfg_write(void *opaque, hwaddr offset, uint64_t value,
                                 unsigned size)
{
    Stm32n6SyscfgState *s = STM32N6_SYSCFG(opaque);
    const Stm32n6SyscfgReg *r = stm32n6_syscfg_reg(offset);
    uint32_t val = (uint32_t)value;
    uint32_t mask = r ? r->mask : 0;
    uint32_t *reg = &s->regs[offset / 4];

    if (!r) {
        if (offset >= SYSCFG_STRUCT_END) {
            qemu_log_mask(LOG_UNIMP, "%s: unimplemented register offset "
                          "0x%" HWADDR_PRIx "\n", __func__, offset);
        }
        *reg = val;
        return;
    }

    if (r->flags & SYSCFG_REG_RO) {
        return;
    }

    if (offset == SYSCFG_CM55TCMCR) {
        /* CFGDTCMSZ/CFGITCMSZ take the first write and then lock; exclude
         * the locked size byte from the generic masked update so it is not
         * cleared by the same write (or by any later write). */
        if (!s->tcm_size_locked) {
            s->tcm_size_locked = true;
            *reg = (*reg & ~SYSCFG_CM55TCMCR_SZ) |
                   (val & SYSCFG_CM55TCMCR_SZ);
        }
        mask &= ~SYSCFG_CM55TCMCR_SZ;
        val &= ~SYSCFG_CM55TCMCR_SZ;
    }

    if (r->flags & SYSCFG_REG_STICKY) {
        *reg |= val & mask;
        return;
    }

    /* reserved bits keep their reset value */
    *reg = (*reg & ~mask) | (val & mask);

    if (offset == SYSCFG_CM55PAHBWPR && (val & SYSCFG_PAHB_ERROR_ACK)) {
        s->regs[SYSCFG_AHBWP_ERROR_SR / 4] = 0;
    }
}

static const MemoryRegionOps stm32n6_syscfg_ops = {
    .read = stm32n6_syscfg_read,
    .write = stm32n6_syscfg_write,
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

static void stm32n6_syscfg_init(Object *obj)
{
    Stm32n6SyscfgState *s = STM32N6_SYSCFG(obj);

    memory_region_init_io(&s->mmio, obj, &stm32n6_syscfg_ops, s,
                          TYPE_STM32N6_SYSCFG, STM32N6_SYSCFG_MMIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mmio);
}

static const VMStateDescription vmstate_stm32n6_syscfg = {
    .name = TYPE_STM32N6_SYSCFG,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, Stm32n6SyscfgState,
                             STM32N6_SYSCFG_MMIO_SIZE / 4),
        VMSTATE_BOOL(tcm_size_locked, Stm32n6SyscfgState),
        VMSTATE_END_OF_LIST(),
    },
};

static void stm32n6_syscfg_reset_hold(Object *obj, ResetType type)
{
    Stm32n6SyscfgState *s = STM32N6_SYSCFG(obj);
    size_t i;

    memset(s->regs, 0, sizeof(s->regs));
    for (i = 0; i < ARRAY_SIZE(stm32n6_syscfg_regs); i++) {
        s->regs[stm32n6_syscfg_regs[i].offset / 4] =
            stm32n6_syscfg_regs[i].reset;
    }
    s->tcm_size_locked = false;
}

static void stm32n6_syscfg_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->desc = "STM32N6 system configuration controller";
    dc->vmsd = &vmstate_stm32n6_syscfg;
    rc->phases.hold = stm32n6_syscfg_reset_hold;
}

static const TypeInfo stm32n6_syscfg_types[] = {
    {
        .name = TYPE_STM32N6_SYSCFG,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(Stm32n6SyscfgState),
        .instance_init = stm32n6_syscfg_init,
        .class_init = stm32n6_syscfg_class_init,
    },
};

DEFINE_TYPES(stm32n6_syscfg_types)
