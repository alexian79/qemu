/*
 * STM32N6 IWDG (independent watchdog)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * The register layout follows IWDG_TypeDef in the ST CMSIS device header
 * (stm32n657xx.h):
 *
 *   KR    0x00  key register          (write-only: 0xCCCC start,
 *                                      0x5555 unlock, 0xAAAA reload)
 *   PR    0x04  prescaler             (RW [3:0] while unlocked; locked
 *                                      out of reset and after each PR/RLR
 *                                      write until the next 0x5555 key)
 *   RLR   0x08  reload value          (RW [11:0], same lock rules)
 *   SR    0x0C  status                (PVU/RVU/WVU/EWU read 0: updates are
 *                                      instant in this model; ONF bit8 =
 *                                      running; EWIF bit15 = early wakeup
 *                                      flag; writes ignored)
 *   WINR  0x10  window value          (RW [11:0], same lock rules; window
 *                                      checking is active once WINR < 0xFFF)
 *   EWCR  0x14  early wakeup config   (EWIT [11:0] threshold, EWIE bit15
 *                                      enable; writable only while the
 *                                      watchdog is stopped)
 *   ICR   0x18  interrupt clear       (write EWIC bit15 clears SR.EWIF;
 *                                      reads 0)
 *
 * QEMU interface:
 *  + QOM property "lsi-hz": LSI clock frequency in Hz feeding the counter
 *    (uint32, default 32000).
 *  + sysbus MMIO region 0: the register bank (0x1000 bytes, as mapped).
 *  + named GPIO output "irq" (qdev_init_gpio_out_named, 1 pin): level
 *    interrupt, asserted while SR.EWIF is set and EWCR.EWIE is enabled;
 *    wire it to the NVIC with qdev_connect_gpio_out_named(dev, "irq", 0, ...).
 *
 * The watchdog timeout itself calls qemu_system_reset_request(
 * SHUTDOWN_CAUSE_GUEST_RESET) directly; there is no reset output line.
 * Once started (KR 0xCCCC) the watchdog cannot be stopped, matching the
 * hardware: SR.ONF stays set for the rest of the machine run (a device
 * reset, i.e. a QEMU system reset, clears it).
 */

#ifndef HW_WATCHDOG_STM32N6_IWDG_H
#define HW_WATCHDOG_STM32N6_IWDG_H

#include "hw/core/sysbus.h"

#define TYPE_STM32N6_IWDG "stm32n6-iwdg"
OBJECT_DECLARE_SIMPLE_TYPE(Stm32n6IwdgState, STM32N6_IWDG)

/* Named output GPIO array: "irq[0]" (level, EWIF & EWIE). */
#define STM32N6_IWDG_IRQ_NAME "irq"

#define STM32N6_IWDG_MMIO_SIZE 0x400

/* Registers, offsets from IWDG_TypeDef in stm32n657xx.h */
#define STM32N6_IWDG_KR    0x00
#define STM32N6_IWDG_PR    0x04
#define STM32N6_IWDG_RLR   0x08
#define STM32N6_IWDG_SR    0x0C
#define STM32N6_IWDG_WINR  0x10
#define STM32N6_IWDG_EWCR  0x14
#define STM32N6_IWDG_ICR   0x18

/* Plain register file (PR / RLR / WINR / EWCR), indexed by (offset >> 2). */
#define STM32N6_IWDG_REG_COUNT (STM32N6_IWDG_EWCR / 4 + 1)

struct Stm32n6IwdgState {
    SysBusDevice parent_obj;

    MemoryRegion mmio;
    QEMUTimer *timer;

    uint32_t lsi_hz;

    /* KR key state / run latch (not part of the register file) */
    bool running;
    bool unlocked;
    bool ewif_fired;
    /* one reset request per underflow: real hardware holds the reset
     * line until reload, QEMU cannot, so repeat requests are latched
     * off and cleared by the next reload/start */
    bool reset_fired;

    uint32_t regs[STM32N6_IWDG_REG_COUNT];

    /* SR: ONF comes from running, EWIF is stored here */
    uint32_t sr;

    /* Lazy countdown: counter == base_cnt at base_ns (virtual clock ns) */
    uint32_t base_cnt;
    int64_t base_ns;

    qemu_irq irq;
};

#endif
