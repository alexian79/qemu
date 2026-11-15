/*
 * STM32N6 Tamper and backup registers (TAMP)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * The register layout follows TAMP_TypeDef in the ST CMSIS device header
 * (stm32n657xx.h): control/filter/active-tamper registers at 0x00..0x54
 * and the 32 backup registers at 0x100..0x17C.
 *
 * Model scope (see hw/misc/stm32n6_tamp.c for the behavioural contract):
 *   - 32 backup registers with the RM0486 erase/block rules (a set
 *     tamper flag blocks them, BKERASE erases them, the BKPRWSEC /
 *     BKPWSEC secure zones and BHKLOCK gate access),
 *   - 7 external tamper inputs (passive edge/level detection per CR2
 *     TAMPxTRG and FLTCR TAMPFLT) and the internal tamper flag bits
 *     (software-visible: no internal monitor sources are modelled),
 *   - TAMPxMSK masking (flags 1..3), IER/SR/MISR/SMISR/SCR flag engine,
 *   - monotonic counter 1 (increments on any write, saturates),
 *   - SECCFGR / PRIVCFGR security and privilege gating enforced from
 *     MemTxAttrs.
 *   Active tamper mode (ATCR1.FLTEN, TAMP_OUTx driving) and the tamper
 *   filter timing are stored but not functionally modelled.
 *
 * GPIO outputs (all named, connect with qdev_connect_gpio_out_named):
 *   "irq"  2 interrupt lines (RM0486 section 62.5 routes the masked
 *          event flags to the nonsecure or the secure interrupt
 *          depending on SECCFGR.TAMPSEC):
 *            0 = nonsecure TAMP interrupt, high while TAMP_MISR  != 0
 *            1 = secure TAMP interrupt,   high while TAMP_SMISR != 0
 *
 * GPIO inputs (all named, connect with qdev_connect_gpio_in_named):
 *   "tamp" 7 lines: external tamper pins TAMP_IN1..TAMP_IN7.
 *          Input index i (0..6) is tamper input i+1 (signal TAMPx).
 *          A detection event requires CR1.TAMP(i+1)E set; the trigger
 *          is edge-based (FLTCR.TAMPFLT == 00: rising when CR2.TAMPxTRG
 *          == 0, falling when 1) or level-based (TAMPFLT != 00: input
 *          staying at TAMPxTRG-selected level: high when 1, low when 0).
 */

#ifndef HW_MISC_STM32N6_TAMP_H
#define HW_MISC_STM32N6_TAMP_H

#include "hw/core/sysbus.h"

#define TYPE_STM32N6_TAMP "stm32n6-tamp"
OBJECT_DECLARE_SIMPLE_TYPE(Stm32n6TampState, STM32N6_TAMP)

/* Named GPIO arrays. */
#define STM32N6_TAMP_IRQ_NAME  "irq"
#define STM32N6_TAMP_INPUT_NAME "tamp"

/* "irq" line indices. */
#define STM32N6_TAMP_IRQ_NONSECURE 0
#define STM32N6_TAMP_IRQ_SECURE    1

#define STM32N6_TAMP_IRQ_COUNT   2
#define STM32N6_TAMP_INPUT_COUNT 7
#define STM32N6_TAMP_BKP_COUNT   32

/*
 * TAMP sits at APB4+0x4400 (RTC at +0x4000 above it): the region must
 * not exceed 0x400. The CMSIS TAMP_TypeDef ends at 0x17C.
 */
#define STM32N6_TAMP_MMIO_SIZE 0x400

/* Registers, offsets from TAMP_TypeDef in stm32n657xx.h */
#define STM32N6_TAMP_CR1      0x00
#define STM32N6_TAMP_CR2      0x04
#define STM32N6_TAMP_CR3      0x08
#define STM32N6_TAMP_FLTCR    0x0C
#define STM32N6_TAMP_ATCR1    0x10
#define STM32N6_TAMP_ATSEEDR  0x14
#define STM32N6_TAMP_ATOR     0x18
#define STM32N6_TAMP_ATCR2    0x1C
#define STM32N6_TAMP_SECCFGR  0x20
#define STM32N6_TAMP_PRIVCFGR 0x24
#define STM32N6_TAMP_IER      0x2C
#define STM32N6_TAMP_SR       0x30
#define STM32N6_TAMP_MISR     0x34
#define STM32N6_TAMP_SMISR    0x38
#define STM32N6_TAMP_SCR      0x3C
#define STM32N6_TAMP_COUNT1R  0x40
#define STM32N6_TAMP_OR       0x50
#define STM32N6_TAMP_RPCFGR   0x54
#define STM32N6_TAMP_BKP0     0x100

/* ATCR1 backup-domain reset value (RM0486 table 602) */
#define STM32N6_TAMP_ATCR1_RESET 0x00070000

struct Stm32n6TampState {
    /*< private >*/
    SysBusDevice parent_obj;

    /*< public >*/
    MemoryRegion mmio;
    qemu_irq irq[STM32N6_TAMP_IRQ_COUNT];

    uint32_t cr1;
    uint32_t cr2;
    uint32_t cr3;
    uint32_t fltcr;
    uint32_t atcr1;
    uint32_t atseedr;
    uint32_t ator;
    uint32_t atcr2;
    uint32_t seccfgr;
    uint32_t privcfgr;
    uint32_t ier;
    uint32_t sr;
    uint32_t count1r;
    uint32_t orr;
    uint32_t rpcfgr;
    uint32_t bkp[STM32N6_TAMP_BKP_COUNT];

    /* last observed level of each external tamper input (edge detect) */
    uint8_t tamp_level[STM32N6_TAMP_INPUT_COUNT];
};

#endif /* HW_MISC_STM32N6_TAMP_H */
