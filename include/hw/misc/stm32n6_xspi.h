/*
 * STM32N6 XSPI (extended / octal SPI) external memory controller
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 * See the COPYING file in the top-level directory.
 *
 * The register layout follows XSPI_TypeDef in the ST CMSIS device header
 * (stm32n657xx.h): a flat 32-bit register file ending at CALSIR (0x228).
 *
 * Register map (all offsets inside the 0x1000 MMIO region):
 *   CR      0x000  control            (RW; bit 27 is a model extension that
 *                                     soft-resets every register except SR:
 *                                     the CMSIS bit map of CR defines no
 *                                     software-reset bit, bit 27 is reserved
 *                                     there, so this is not a CMSIS field)
 *   DCR1    0x008  device config 1    (RW, store-only)
 *   DCR2    0x00C  device config 2    (RW, store-only)
 *   DCR3    0x010  device config 3    (RW, store-only)
 *   DCR4    0x014  device config 4    (RW, store-only)
 *   SR      0x020  status             (reads the constant TCF|FTF: transfers
 *                                     complete immediately, BUSY is 0 and
 *                                     the FIFO level field reads 0; writes
 *                                     ignored)
 *   FCR     0x024  flag clear         (write-1-to-clear; nothing persists
 *                                     because SR is constant; reads 0)
 *   DLR     0x040  data length        (RW, store-only)
 *   AR      0x048  address            (RW, store-only)
 *   DR      0x050  data               (writes accepted and dropped, reads
 *                                     0: there is no FIFO behind it; this is
 *                                     the only data register, the CMSIS
 *                                     struct has no separate TDR / RDR)
 *   PSMKR   0x080  polling status mask(RW, store-only)
 *   PSMAR   0x088  polling status match(RW, store-only)
 *   PIR     0x090  polling interval   (RW, store-only)
 *   CCR     0x100  communication config (RW, store-only)
 *   TCR     0x108  timing config      (RW, store-only)
 *   IR      0x110  instruction        (RW, store-only)
 *   ABR     0x120  alternate bytes    (RW, store-only)
 *   LPTR    0x130  low-power timeout  (RW, store-only)
 *   WPCCR   0x140  wrap comm config   (RW, store-only)
 *   WPTCR   0x148  wrap timing config (RW, store-only)
 *   WPIR    0x150  wrap instruction   (RW, store-only)
 *   WPABR   0x160  wrap alt bytes     (RW, store-only)
 *   WCCR    0x180  write comm config  (RW, store-only)
 *   WTCR    0x188  write timing config(RW, store-only)
 *   WIR     0x190  write instruction  (RW, store-only)
 *   WABR    0x1A0  write alt bytes    (RW, store-only)
 *   HLCR    0x200  HyperBus latency   (RW, store-only)
 *   CALFCR  0x210  full-cycle cal config (RW, store-only)
 *   CALMR   0x218  DLL master cal     (RW, store-only)
 *   CALSOR  0x220  slave output cal   (RW, store-only)
 *   CALSIR  0x228  slave input cal    (RW, store-only)
 *
 * All other offsets in the region read 0 (with a guest-error log) and
 * ignore writes. There is no memory-mapped register (SMEMR) and no trigger
 * register in the CMSIS struct; nothing needs to happen on a "trigger"
 * because SR is constant.
 *
 * The single "irq" output line is never asserted: SR reports only TCF|FTF, the

 * model deliberately raises no interrupts (TCIE cannot storm the guest).
 */

#ifndef HW_MISC_STM32N6_XSPI_H
#define HW_MISC_STM32N6_XSPI_H

#include "hw/core/sysbus.h"

#define TYPE_STM32N6_XSPI "stm32n6-xspi"
OBJECT_DECLARE_SIMPLE_TYPE(Stm32n6XspiState, STM32N6_XSPI)

/* Named output GPIO array: "irq[0]" (level, never asserted). */
#define STM32N6_XSPI_IRQ_NAME "irq"

#define STM32N6_XSPI_MMIO_SIZE 0x1000

/* Registers, offsets from XSPI_TypeDef in stm32n657xx.h */
#define STM32N6_XSPI_CR        0x000
#define STM32N6_XSPI_DCR1      0x008
#define STM32N6_XSPI_DCR2      0x00C
#define STM32N6_XSPI_DCR3      0x010
#define STM32N6_XSPI_DCR4      0x014
#define STM32N6_XSPI_SR        0x020
#define STM32N6_XSPI_FCR       0x024
#define STM32N6_XSPI_DLR       0x040
#define STM32N6_XSPI_AR        0x048
#define STM32N6_XSPI_DR        0x050
#define STM32N6_XSPI_PSMKR     0x080
#define STM32N6_XSPI_PSMAR     0x088
#define STM32N6_XSPI_PIR       0x090
#define STM32N6_XSPI_CCR       0x100
#define STM32N6_XSPI_TCR       0x108
#define STM32N6_XSPI_IR        0x110
#define STM32N6_XSPI_ABR       0x120
#define STM32N6_XSPI_LPTR      0x130
#define STM32N6_XSPI_WPCCR     0x140
#define STM32N6_XSPI_WPTCR     0x148
#define STM32N6_XSPI_WPIR      0x150
#define STM32N6_XSPI_WPABR     0x160
#define STM32N6_XSPI_WCCR      0x180
#define STM32N6_XSPI_WTCR      0x188
#define STM32N6_XSPI_WIR       0x190
#define STM32N6_XSPI_WABR      0x1A0
#define STM32N6_XSPI_HLCR      0x200
#define STM32N6_XSPI_CALFCR    0x210
#define STM32N6_XSPI_CALMR     0x218
#define STM32N6_XSPI_CALSOR    0x220
#define STM32N6_XSPI_CALSIR    0x228

/* Plain RW register file, indexed by (offset >> 2). */
#define STM32N6_XSPI_REG_COUNT (STM32N6_XSPI_CALSIR / 4 + 1)

struct Stm32n6XspiState {
    SysBusDevice parent_obj;

    MemoryRegion mmio;

    uint32_t regs[STM32N6_XSPI_REG_COUNT];

    qemu_irq irq[1];
};

#endif
