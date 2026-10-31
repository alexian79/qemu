/*
 * STM32N6 WWDG (window watchdog)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * The register layout follows WWDG_TypeDef in the ST CMSIS device header
 * (stm32n657xx.h):
 *
 *   CR    0x00  control    (WDGA bit7 start-once; T[6:0] counter refresh,
 *                           reset value 0x7F; writes while running refresh
 *                           the counter, WDGA can never be cleared)
 *   CFR   0x04  config     (W[6:0] window, EWI bit9 early-wakeup interrupt
 *                           enable, WDGTB[2:0] bits 11..13 time base)
 *   SR    0x08  status     (EWIF bit0 early-wakeup interrupt flag; write
 *                           clears it)
 *
 * QEMU interface:
 *  + QOM property "clk-hz": WWDG kernel clock frequency in Hz (uint32,
 *    default 24000000). The time base is clk-hz / 4096 / 2^WDGTB.
 *  + sysbus MMIO region 0: the register bank (0x1000 bytes, as mapped).
 *  + named GPIO output "irq" (qdev_init_gpio_out_named, 1 pin): level
 *    interrupt, asserted while SR.EWIF is set; wire it to the NVIC with
 *    qdev_connect_gpio_out_named(dev, "irq", 0, ...).
 *
 * The counter underflow (0x40 -> 0x3F) and any window violation call
 * qemu_system_reset_request(SHUTDOWN_CAUSE_GUEST_RESET) directly; there
 * is no reset output line. See the .c file for the documented model
 * deviations.
 */

#ifndef HW_WATCHDOG_STM32N6_WWDG_H
#define HW_WATCHDOG_STM32N6_WWDG_H

#include "hw/core/sysbus.h"

#define TYPE_STM32N6_WWDG "stm32n6-wwdg"
OBJECT_DECLARE_SIMPLE_TYPE(Stm32n6WwdgState, STM32N6_WWDG)

/* Named output GPIO array: "irq[0]" (level, EWIF). */
#define STM32N6_WWDG_IRQ_NAME "irq"

/* Must be 0x400: WWDG1 at 0x40002C00, next peripheral at 0x40003000. */
#define STM32N6_WWDG_MMIO_SIZE 0x400

/* Registers, offsets from WWDG_TypeDef in stm32n657xx.h */
#define STM32N6_WWDG_CR   0x00
#define STM32N6_WWDG_CFR  0x04
#define STM32N6_WWDG_SR   0x08

struct Stm32n6WwdgState {
    SysBusDevice parent_obj;

    MemoryRegion mmio;
    QEMUTimer *timer;

    uint32_t clk_hz;

    bool active;          /* WDGA, set-once until device reset */
    uint32_t counter;     /* T[6:0] when stopped; base counter when running */
    uint32_t wdga_irq;    /* WDGA mirror kept for vmstate clarity */
    uint32_t cfr;         /* W / EWI / WDGTB */
    uint32_t ewif;        /* SR.EWIF */

    /* Lazy countdown: counter == base_cnt at base_ns (virtual clock ns) */
    uint32_t base_cnt;
    int64_t base_ns;

    qemu_irq irq;
};

#endif
