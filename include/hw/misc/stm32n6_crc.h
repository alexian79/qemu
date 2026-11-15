/*
 * STM32N6 cyclic redundancy check calculation unit (CRC)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 * See the COPYING file in the top-level directory.
 *
 * The register layout follows CRC_TypeDef in the ST CMSIS device header
 * (stm32n657xx.h) and RM0486 chapter 26.
 *
 *   DR    0x00  data register      reset 0xFFFFFFFF
 *   IDR   0x04  independent data   reset 0x00000000 (general purpose,
 *                 not affected by the CR RESET bit)
 *   CR    0x08  control            reset 0x00000000
 *                 bit 0    RESET    (write 1: DR <- INIT, self-cleared)
 *                 bits 4:3 POLYSIZE (00 32-bit, 01 16, 10 8, 11 7)
 *                 bits 6:5 REV_IN   (input reversal, see below)
 *                 bits 8:7 REV_OUT  (output reversal, see below)
 *                 bit 9    RTYPE_IN (1: byte/half-word granularity input
 *                                    reversal; sub-word DR writes ignored)
 *                 bit 10   RTYPE_OUT(1: byte/half-word granularity output)
 *   INIT  0x10  initial value      reset 0xFFFFFFFF (a write also reloads
 *                 DR with the new value, RM 26.3.3)
 *   POL   0x14  polynomial         reset 0x04C11DB7 (CRC-32 Ethernet)
 *
 * Computation is a real MSB-first serial CRC over the configured width
 * (low POLYSIZE bits of DR, polynomial from POL masked to the same width):
 * for each input bit, the bit shifted out of the top is XOR-ed back with
 * the polynomial. There is no final XOR; results of a width < 32 read
 * back from the least significant bits of DR.
 *
 * Input reversal (RM table of 0x1A2B3C4D examples):
 *   RTYPE_IN = 0 (bit level): REV_IN 01 reverse bits by byte,
 *                             10 reverse bits by half-word,
 *                             11 reverse bits of the full word
 *   RTYPE_IN = 1 (unit level): REV_IN 01 swap the two half-words,
 *                              10 swap bytes within the word,
 *                              11 no reversal
 * Output reversal (RM table of 0x11223344 examples) applies on DR reads:
 *   RTYPE_OUT = 0: REV_OUT 01 full-word bit reversal, 10/11 no reversal
 *   RTYPE_OUT = 1: REV_OUT 01 swap half-words, 10 swap bytes, 11 none
 *
 * DR accepts word, right-aligned half-word and right-aligned byte
 * accesses when RTYPE_IN = 0 (each feeds 32/16/8 data bits into the
 * calculator); the reversal fields act inside the written unit for
 * sub-word writes. When RTYPE_IN = 1 only word DR writes are processed.
 * All other registers are 32-bit only: sub-word accesses there are
 * silently ignored (reads return the full register word) instead of
 * raising the AHB error real hardware produces, keeping the guest safe.
 *
 * The calculation latency (1..4 HCLK cycles) and the input buffer are
 * not modelled: writes complete immediately, no wait state is visible.
 * There is no interrupt: the CRC unit has none (RM table 144 lists only
 * crc_hclk as an internal signal), so this device has no GPIOs.
 */

#ifndef HW_MISC_STM32N6_CRC_H
#define HW_MISC_STM32N6_CRC_H

#include "hw/core/sysbus.h"

#define TYPE_STM32N6_CRC "stm32n6-crc"
OBJECT_DECLARE_SIMPLE_TYPE(Stm32n6CrcState, STM32N6_CRC)

/* MMIO window: the CMSIS CRC_TypeDef ends at 0x018. */
#define STM32N6_CRC_MMIO_SIZE 0x400

#define STM32N6_CRC_DR   0x00
#define STM32N6_CRC_IDR  0x04
#define STM32N6_CRC_CR   0x08
#define STM32N6_CRC_INIT 0x10
#define STM32N6_CRC_POL  0x14

#define STM32N6_CRC_CR_RESET      (1U << 0)
#define STM32N6_CRC_CR_POLYSIZE   (3U << 3)
#define STM32N6_CRC_CR_REV_IN     (3U << 5)
#define STM32N6_CRC_CR_REV_OUT    (3U << 7)
#define STM32N6_CRC_CR_RTYPE_IN   (1U << 9)
#define STM32N6_CRC_CR_RTYPE_OUT  (1U << 10)

#define STM32N6_CRC_DR_RESET      0xFFFFFFFF
#define STM32N6_CRC_INIT_RESET    0xFFFFFFFF
#define STM32N6_CRC_POL_RESET     0x04C11DB7

struct Stm32n6CrcState {
    /*< private >*/
    SysBusDevice parent_obj;

    /*< public >*/
    MemoryRegion mmio;

    uint32_t dr;     /* CRC accumulator (exposed through DR reads) */
    uint32_t idr;
    uint32_t cr;     /* RESET bit self-clears; rest raw RW */
    uint32_t init;
    uint32_t pol;
};

#endif /* HW_MISC_STM32N6_CRC_H */
