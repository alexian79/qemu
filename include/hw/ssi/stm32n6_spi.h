/*
 * STM32N6 SPI (Serial Peripheral Interface) controller
 *
 * Copyright (c) 2026 QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 * See the COPYING file in the top-level directory.
 *
 * Register map follows SPI_TypeDef in the ST CMSIS header stm32n657xx.h
 * (CR1/CR2/CFG1/CFG2/IER/SR/IFCR at 0x00..0x18, TXDR 0x20, RXDR 0x30,
 * CRCPOLY/TXCRC/RXCRC/UDRDR/I2SCFGR at 0x40..0x50). The instance
 * differences of RM0486 table 657 (SPI1/2/3/6 vs SPI4/5) are selected by
 * the "instance" property; see hw/ssi/stm32n6_spi.c for the modeled
 * semantics.
 *
 * GPIO outputs (all named, connect with qdev_connect_gpio_out_named):
 *   "irq"  1 level line, asserted while any IER-enabled SR flag is set
 *          and SPE=1 (SPE=0 blocks every pending request except MODF).
 *
 * DMA request lines are NOT exposed: neither the CMSIS device header nor
 * this model's DMA controller defines per-instance SPI request
 * identifiers, so CFG1.TXDMAEN/RXDMAEN are modeled as plain R/W storage
 * (see the scope notes in the .c file).
 *
 * Child SSI bus: "spi" (created with ssi_create_bus()); the controller
 * acts as SSI bus master and runs ssi_transfer() for every data frame it
 * shifts out in master mode.
 *
 * qdev properties for machine integrators:
 *   "instance" uint8, default 1 - SPI instance number 1..6. Instances 4
 *       and 5 use the limited-feature parameters of RM0486 table 657
 *       (8-byte FIFOs, data size capped at 16 bits); the others get
 *       16-byte FIFOs and 32-bit data.
 */

#ifndef HW_SSI_STM32N6_SPI_H
#define HW_SSI_STM32N6_SPI_H

#include "hw/core/sysbus.h"
#include "qemu/typedefs.h"
#include "qom/object.h"

#define TYPE_STM32N6_SPI "stm32n6-spi"
OBJECT_DECLARE_SIMPLE_TYPE(Stm32n6SpiState, STM32N6_SPI)

/*
 * Region size: SPI_TypeDef ends at 0x50, but the bus assigns every SPI
 * instance a 0x400 slot (SPI1 0x..3000, SPI4 0x..3400, SPI2 0x..3800,
 * SPI3 0x..3C00 per stm32n657xx.h), so 0x400 cannot shadow a neighbour.
 */
#define STM32N6_SPI_MMIO_SIZE 0x400

/*
 * FIFO capacity in frames. The RM counts FIFO capacity in bytes
 * (16 x 8-bit for the full-featured instances, 8 x 8-bit for SPI4/5);
 * a data frame consumes 1..4 bytes depending on DSIZE, so the frame
 * capacity is derived at runtime. This is the upper bound (DSIZE <= 8).
 */
#define STM32N6_SPI_FIFO_MAX 16

struct Stm32n6SpiState {
    SysBusDevice parent_obj;

    MemoryRegion mmio;
    /* SSI bus toward the attached peripheral(s) */
    SSIBus *spi;
    /* named "irq" output */
    qemu_irq irq;

    /* qdev property: SPI instance 1..6 */
    uint8_t instance;

    /* Register storage, one field per SPI_TypeDef member */
    uint32_t cr1;      /* 0x00 */
    uint32_t cr2;      /* 0x04 */
    uint32_t cfg1;     /* 0x08 */
    uint32_t cfg2;     /* 0x0C */
    uint32_t ier;      /* 0x10 */
    /*
     * 0x14: only the sticky flags live here (TXTF EOT UDR OVR CRCE TIFRE
     * MODF SUSP TXC). The level-derived flags (RXP TXP DXP RXWNE RXPLVL)
     * and CTSIZE are computed on read from the FIFO occupancy.
     */
    uint32_t sr;
    uint32_t ifcr;     /* 0x18 write-only, reads 0 */
    uint32_t txdr;     /* 0x20 FIFO window, storage unused on push */
    uint32_t rxdr;     /* 0x30 FIFO window */
    uint32_t crcpoly;  /* 0x40 */
    uint32_t txcrc;    /* 0x44 */
    uint32_t rxcrc;    /* 0x48 */
    uint32_t udrdr;    /* 0x4C */
    uint32_t i2scfgr;  /* 0x50 */

    /* Tx/Rx FIFOs: circular queues of whole data frames */
    uint32_t tx_fifo[STM32N6_SPI_FIFO_MAX];
    uint32_t rx_fifo[STM32N6_SPI_FIFO_MAX];
    uint8_t tx_count;   /* frames held */
    uint8_t rx_count;
    uint8_t tx_head;
    uint8_t tx_tail;
    uint8_t rx_head;
    uint8_t rx_tail;
    /* bytes occupied, used against the instance byte capacity */
    uint16_t tx_bytes;
    uint16_t rx_bytes;

    /* Internal transfer bookkeeping (hardware data counter etc.) */
    uint16_t ctsize;         /* CTSIZE: frames remaining in session */
    uint32_t tx_pushed;      /* frames uploaded for this TSIZE session */
    bool session;            /* a CSTART session is armed */
};

#endif /* HW_SSI_STM32N6_SPI_H */
