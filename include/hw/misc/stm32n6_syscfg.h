/*
 * STM32N6 system configuration controller (SYSCFG)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 * See the COPYING file in the top-level directory.
 */

/*
 * The register layout is taken from the STMicroelectronics CMSIS device
 * header Include/stm32n657xx.h (SYSCFG_TypeDef), which is the ground truth
 * for this machine model: the control block at 0x000..0x078, BOOTSR at
 * 0x100, AHBWP_ERROR_SR at 0x104, SYSCFG_SMPSHDPCR at 0x400,
 * SECPRIV_AIDCR at 0x800 and DEVICEID at 0xFF0.
 */

#ifndef HW_MISC_STM32N6_SYSCFG_H
#define HW_MISC_STM32N6_SYSCFG_H

#include "hw/core/sysbus.h"

#define TYPE_STM32N6_SYSCFG "stm32n6-syscfg"
OBJECT_DECLARE_SIMPLE_TYPE(Stm32n6SyscfgState, STM32N6_SYSCFG)

/*
 * MMIO window: covers the whole CMSIS SYSCFG_TypeDef span (DEVICEID ends
 * at 0xFF4) and the 0x1000 window the machine decodes at the SYSCFG base,
 * so no access inside the window faults.
 */
#define STM32N6_SYSCFG_MMIO_SIZE 0x1000

/*
 * GPIO: no named or anonymous input or output lines. RM0486 chapter 16
 * gives SYSCFG no interrupt source (the P-AHB write-posting error is a
 * flag plus a read-only address register, cleared through
 * SYSCFG_CM55PAHBWPR.PAHB_ERROR_ACK) and the BOOT0/BOOT1 pins this device
 * only reports are owned by the machine, which ties them low.
 */

struct Stm32n6SyscfgState {
    /*< private >*/
    SysBusDevice parent_obj;

    /*< public >*/
    MemoryRegion mmio;

    /* raw register storage indexed by (offset / 4) */
    uint32_t regs[STM32N6_SYSCFG_MMIO_SIZE / 4];

    /*
     * SYSCFG_CM55TCMCR CFGDTCMSZ/CFGITCMSZ are write-once bitfields that
     * are locked together by the first write to the register.
     */
    bool tcm_size_locked;
};

#endif /* HW_MISC_STM32N6_SYSCFG_H */
