/*
 * STM32N6 true random number generator (RNG)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 * See the COPYING file in the top-level directory.
 *
 * The register layout follows RNG_TypeDef in the ST CMSIS device header
 * (stm32n657xx.h) and RM0486 chapter 47.
 *
 *   CR    0x00  control              reset 0x00800D00
 *                 bit 31 CONFIGLOCK  (set-once, cleared only by device
 *                                    reset; while set, writes to the
 *                                    configuration bits [29:4], NSCR and
 *                                    HTCR are ignored)
 *                 bit 30 CONDRST     (rw; a write with CONDRST=1 resets
 *                                    the conditioning logic: SR flags and
 *                                    the output FIFO are cleared)
 *                 bits 27:20 RNG_CONFIG1, 19:16 CLKDIV, 15:13 CONFIG2,
 *                      12 NISTC, 11:8 CONFIG3: taken into account only by
 *                      a write that sets CONDRST=1 with CONFIGLOCK=0
 *                 bit 7 ARDIS, bit 5 CED: same CONDRST gating
 *                 bit 3 IE, bit 2 RNGEN: always writable
 *   SR    0x04  status               reset 0x00000000
 *                 bit 6 SEIS, bit 5 CEIS (rc_w0: cleared by writing 0,
 *                      writing 1 has no effect)
 *                 bits 2 SECS, 1 CECS: health/clock errors are never
 *                      raised by this model (the emulated entropy source
 *                      cannot fail), so they read 0
 *                 bit 0 DRDY: data ready
 *   DR    0x08  data (read-only)     reset 0x00000000
 *                 reads return a fresh 32-bit random word while DRDY=1
 *                 and 0 while DRDY=0; the modelled output FIFO holds four
 *                 words, DRDY drops when the fourth is read
 *   NSCR  0x0C  noise source control reset 0x0003FFFF (EN_OSC1..6)
 *   HTCR  0x10  health test config   reset 0x000072AC
 *
 * Timing: with RNGEN=1 (or after CONDRST), a virtual-time timer models
 * the conditioning round; it fills the FIFO with four fresh random words
 * and sets DRDY after STM32N6_RNG_FILL_NS (the NIST configuration needs
 * four samples per 412 AHB cycles; one AHB cycle is modelled as 1 ns).
 * Refill re-arms after the FIFO drains while RNGEN stays set.
 *
 * NSCR/HTCR writes: the CONDRST same-access latching sequence is not
 * modelled; the values are stored immediately (ignored while
 * CONFIGLOCK=1).
 *
 * GPIOs: one named output "irq" (the rng_it signal, level):
 * asserted while CR.IE=1 and (SR.DRDY | SR.SEIS | SR.CEIS) is set.
 */

#ifndef HW_MISC_STM32N6_RNG_H
#define HW_MISC_STM32N6_RNG_H

#include "hw/core/sysbus.h"

#define TYPE_STM32N6_RNG "stm32n6-rng"
OBJECT_DECLARE_SIMPLE_TYPE(Stm32n6RngState, STM32N6_RNG)

/* MMIO window: the CMSIS RNG_TypeDef ends at 0x014. */
#define STM32N6_RNG_MMIO_SIZE 0x400
/* Named output GPIO: "irq" (level, rng_it). */
#define STM32N6_RNG_IRQ_NAME "irq"

#define STM32N6_RNG_CR   0x000
#define STM32N6_RNG_SR   0x004
#define STM32N6_RNG_DR   0x008
#define STM32N6_RNG_NSCR 0x00C
#define STM32N6_RNG_HTCR 0x010

/* CR bits */
#define STM32N6_RNG_CR_CONFIGLOCK (1U << 31)
#define STM32N6_RNG_CR_CONDRST    (1U << 30)
#define STM32N6_RNG_CR_ARDIS      (1U << 7)
#define STM32N6_RNG_CR_CED        (1U << 5)
#define STM32N6_RNG_CR_IE         (1U << 3)
#define STM32N6_RNG_CR_RNGEN      (1U << 2)
#define STM32N6_RNG_CR_CLKDIV_MASK 0x000F0000U
/* configuration bits gated by CONDRST + CONFIGLOCK (RM: bits [29:4]) */
#define STM32N6_RNG_CR_CONFIG_MSK 0x0FFFFFA0U

/* SR bits */
#define STM32N6_RNG_SR_DRDY  (1U << 0)
#define STM32N6_RNG_SR_CECS  (1U << 1)
#define STM32N6_RNG_SR_SECS  (1U << 2)
#define STM32N6_RNG_SR_CEIS  (1U << 5)
#define STM32N6_RNG_SR_SEIS  (1U << 6)
/* rc_w0 interrupt status bits: cleared by writing 0 */
#define STM32N6_RNG_SR_RC_W0  (STM32N6_RNG_SR_CEIS | STM32N6_RNG_SR_SEIS)

#define STM32N6_RNG_CR_RESET   0x00800D00
#define STM32N6_RNG_NSCR_RESET 0x0003FFFF
#define STM32N6_RNG_HTCR_RESET 0x000072AC

/* conditioning round: four samples per 412 AHB cycles, 1 ns per cycle */
#define STM32N6_RNG_FILL_NS    412
/* modelled output FIFO depth (RM: 4 x 32-bit words) */
#define STM32N6_RNG_FIFO_DEPTH 4

struct Stm32n6RngState {
    /*< private >*/
    SysBusDevice parent_obj;

    /*< public >*/
    MemoryRegion mmio;

    uint32_t cr;
    uint32_t sr;
    uint32_t nscr;
    uint32_t htcr;

    uint32_t fifo[STM32N6_RNG_FIFO_DEPTH];
    uint32_t fifo_head;         /* next word to hand out */
    uint32_t fifo_count;        /* words pending, 0..4 */

    QEMUTimer *fill_timer;

    qemu_irq irq;
};

#endif /* HW_MISC_STM32N6_RNG_H */
