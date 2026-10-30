/*
 * STM32N6 DMA controller (GPDMA1 / HPDMA1 linked-list engine)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 * See the COPYING file in the top-level directory.
 *
 * The register layout follows DMA_TypeDef / DMA_Channel_TypeDef in the ST
 * CMSIS device header (stm32n657xx.h).
 *
 * Controller global registers (0x00 .. 0x10):
 *   SECCFGR    0x00  per-channel secure state   (stored: routes the channel
 *                                                masked status to SMISR/MISR)
 *   PRIVCFGR   0x04  per-channel privilege      (store-only)
 *   RCFGLOCKR  0x08  per-channel config lock    (store-only)
 *   MISR       0x0C  non-secure masked interrupt status   (read-only, derived:
 *                    bit n is set when channel n has a flag set whose matching
 *                    interrupt enable bit is set and SECCFGR.n == 0)
 *   SMISR      0x10  secure masked interrupt status       (read-only, derived)
 *   This IP has no global ISR / IFCR pair: the channel flags live in the
 *   per-channel CSR and are cleared through the per-channel CFCR.
 *
 * Channel registers (base 0x50 + 0x80 * n), offsets relative to that base:
 *   CLBAR      +0x00 linked-list base address  (stored: a non-zero LBA puts
 *                                               the channel in linked-list
 *                                               mode, first item only)
 *   CCIDCFGR   +0x04 channel CID filtering     (store-only)
 *   CFCR       +0x0C flag clear                (write-1-to-clear)
 *   CSR        +0x10 channel flags             (read-only status, IDLEF set
 *                                               while the channel is idle)
 *   CCR        +0x14 control                    (EN starts a synchronous
 *                                               transfer and self-clears,
 *                                               RESET clears the channel,
 *                                               the TCIE / HTIE / DTEIE /
 *                                               ULEIE / USEIE / SUSPIE / TOIE
 *                                               enables gate the IRQ line,
 *                                               SUSP / LSM / LAP / PRIO
 *                                               store-only)
 *   CTR1       +0x40 widths, SINC / DINC        (stored, used by the engine)
 *   CTR2       +0x44 request / trigger select   (store-only)
 *   CBR1       +0x48 BNDT count, SDEC / DDEC    (stored, used by the engine)
 *   CSAR       +0x4C source address             (stored, used by the engine)
 *   CDAR       +0x50 destination address        (stored, used by the engine)
 *   CTR3       +0x54 SAO / DAO address offsets  (stored, used by the engine)
 *   CBR2       +0x58 block-repeat offsets       (store-only)
 *   CLLR       +0x7C next linked-list item      (stored, chain not followed)
 */

#ifndef HW_DMA_STM32N6_DMA_H
#define HW_DMA_STM32N6_DMA_H

#include "hw/core/sysbus.h"

#define TYPE_STM32N6_DMA "stm32n6-dma"
OBJECT_DECLARE_SIMPLE_TYPE(Stm32n6DmaState, STM32N6_DMA)

#define STM32N6_DMA_MAX_CHANNELS 16
/* Named output GPIO array: "irq[0]" .. "irq[15]" (level). */
#define STM32N6_DMA_IRQ_NAME "irq"

/* Controller global registers */
#define STM32N6_DMA_SECCFGR      0x00
#define STM32N6_DMA_PRIVCFGR     0x04
#define STM32N6_DMA_RCFGLOCKR    0x08
#define STM32N6_DMA_MISR         0x0C
#define STM32N6_DMA_SMISR        0x10

/* Channel register block placement */
#define STM32N6_DMA_CHANNEL_BASE   0x50
#define STM32N6_DMA_CHANNEL_STRIDE 0x80
#define STM32N6_DMA_MMIO_SIZE \
    (STM32N6_DMA_CHANNEL_BASE + \
     STM32N6_DMA_MAX_CHANNELS * STM32N6_DMA_CHANNEL_STRIDE)

/* Channel registers, relative to the channel register block */
#define STM32N6_DMA_CLBAR        0x00
#define STM32N6_DMA_CCIDCFGR     0x04
#define STM32N6_DMA_CFCR         0x0C
#define STM32N6_DMA_CSR          0x10
#define STM32N6_DMA_CCR          0x14
/* 0x18 .. 0x3C reserved */
#define STM32N6_DMA_CTR1         0x40
#define STM32N6_DMA_CTR2         0x44
#define STM32N6_DMA_CBR1         0x48
#define STM32N6_DMA_CSAR         0x4C
#define STM32N6_DMA_CDAR         0x50
#define STM32N6_DMA_CTR3         0x54
#define STM32N6_DMA_CBR2         0x58
/* 0x5C .. 0x78 reserved */
#define STM32N6_DMA_CLLR         0x7C

typedef struct Stm32n6DmaChannel {
    uint32_t clbar;
    uint32_t ccidcfgr;
    uint32_t csr;
    uint32_t ccr;
    uint32_t ctr1;
    uint32_t ctr2;
    uint32_t cbr1;
    uint32_t csar;
    uint32_t cdar;
    uint32_t ctr3;
    uint32_t cbr2;
    uint32_t cllr;
} Stm32n6DmaChannel;

struct Stm32n6DmaState {
    SysBusDevice parent_obj;

    MemoryRegion mmio;

    uint8_t num_channels;

    /* Controller global registers */
    uint32_t seccfgr;
    uint32_t privcfgr;
    uint32_t rcfglockr;

    Stm32n6DmaChannel channels[STM32N6_DMA_MAX_CHANNELS];

    qemu_irq irq[STM32N6_DMA_MAX_CHANNELS];
};

#endif
