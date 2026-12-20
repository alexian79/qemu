/*
 * STM32N6 MIPI CSI-2 host interface (simplified, with capture extension)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 * See the COPYING file in the top-level directory.
 *
 * The register layout follows CSI_TypeDef in the ST CMSIS device header
 * (stm32n657xx.h). All real registers are plain RW with reset value 0,
 * including SR0 / SR1 / FCR0 / FCR1: this model never sets real status
 * bits by itself.
 *
 * Real block (0x000 .. 0x118):
 *   CR         0x00  control            (CSIEN, VCxSTART / VCxSTOP)
 *   PCR        0x04  DPHY_RX control    (store-only)
 *   VCxCFGRn   0x10 .. 0x4C  virtual channel 0..3 config 1..4 (store-only)
 *   LBxCFGR    0x50 .. 0x5C  line byte 0..3 config           (store-only)
 *   TIMxCFGR   0x60 .. 0x6C  timer 0..3 config               (store-only)
 *   LMCFGR     0x70  lane merger config        (store-only)
 *   PRGITR     0x74  program interrupt         (store-only)
 *   WDR        0x78  watchdog                  (store-only)
 *   IER0/IER1  0x80 / 0x84  interrupt enable   (store-only)
 *   SR0/SR1    0x90 / 0x94  status              (plain RW, never auto-set)
 *   FCR0/FCR1  0x100 / 0x104 flag clear         (plain RW)
 *   SPDFR      0x110  short packet data field   (plain RW)
 *   ERR1/ERR2  0x114 / 0x118 error registers    (plain RW)
 *   ID0..ID4   0x11C .. 0x12C identification registers
 *              (read-only: ID0 returns STM32N6_CSI_ID0_VALUE, ID1..ID4 0).
 *              The CMSIS header leaves 0x011C onward reserved; the ID block
 *              sits in that gap at the first free offsets after ERR2.
 *
 * PHY block (0x1000 .. 0x1018), the D-PHY_RX control registers:
 *   PRCR       0x1000 PHY reset control      (plain RW)
 *   PMCR       0x1004 PHY mode control       (plain RW)
 *   PFCR       0x1008 PHY frequency control  (plain RW)
 *   PTCR0/PTCR1 0x1010 / 0x1014 PHY test control (plain RW)
 *   PTSR       0x1018 PHY test status (read-only, constant
 *              STM32N6_CSI_PTSR_VALUE = 0xFFFFFFFF: the PHY reports itself
 *              always powered and locked so BSP polling loops terminate)
 *
 * Capture extension block (0x800 .. 0x81C), a QEMU-only interface driven by
 * a framed byte stream on the "chr" chardev backend:
 *   CAP_ADDR     0x800 RW   guest capture buffer base address in the system
 *                           address space
 *   CAP_SIZE     0x804 RW   capture buffer capacity in bytes
 *                           (reset value 65536)
 *   CAP_CTRL     0x808 RW   bit 0 ENABLE: capture incoming frames,
 *                           bit 1 IRQ_EN: gate the "irq" output
 *   CAP_STATUS   0x80C RW1C bit 0 FRAME_START, bit 1 FRAME_END,
 *                           bit 2 LINE_OVERFLOW (capture ran out of CAP_SIZE)
 *   CAP_FRAME    0x810 RO   frames seen since reset
 *   CAP_LINES    0x814 RO   lines in the current frame
 *   CAP_BYTES    0x818 RO   bytes written in the current frame
 *
 * Stream protocol on the chardev (binary, little-endian, records packed
 * back-to-back, one tag byte each):
 *   0x80  frame start
 *   0x81  frame end
 *   0x82  line data: tag byte, u16le length, that many payload bytes
 */

#ifndef HW_MISC_STM32N6_CSI_H
#define HW_MISC_STM32N6_CSI_H

#include "hw/core/sysbus.h"
#include "chardev/char-fe.h"

#define TYPE_STM32N6_CSI "stm32n6-csi"
OBJECT_DECLARE_SIMPLE_TYPE(Stm32n6CsiState, STM32N6_CSI)

#define STM32N6_CSI_MMIO_SIZE 0x2000
/* Named output GPIO array: "irq[0]" (level). */
#define STM32N6_CSI_IRQ_NAME "irq"

/* Real CSI_TypeDef block */
#define STM32N6_CSI_CR         0x000
#define STM32N6_CSI_PCR        0x004
/* 0x008 .. 0x00C reserved */
#define STM32N6_CSI_VC0CFGR1   0x010
#define STM32N6_CSI_VC0CFGR4   0x01C
#define STM32N6_CSI_VC3CFGR4   0x04C
#define STM32N6_CSI_LB0CFGR    0x050
#define STM32N6_CSI_LB3CFGR    0x05C
#define STM32N6_CSI_TIM0CFGR   0x060
#define STM32N6_CSI_TIM3CFGR   0x06C
#define STM32N6_CSI_LMCFGR     0x070
#define STM32N6_CSI_PRGITR     0x074
#define STM32N6_CSI_WDR        0x078
/* 0x07C reserved */
#define STM32N6_CSI_IER0       0x080
#define STM32N6_CSI_IER1       0x084
/* 0x088 .. 0x08C reserved */
#define STM32N6_CSI_SR0        0x090
#define STM32N6_CSI_SR1        0x094
/* 0x098 .. 0x0FC reserved */
#define STM32N6_CSI_FCR0       0x100
#define STM32N6_CSI_FCR1       0x104
/* 0x108 .. 0x10C reserved */
#define STM32N6_CSI_SPDFR      0x110
#define STM32N6_CSI_ERR1       0x114
#define STM32N6_CSI_ERR2       0x118

/* Identification registers (read-only) */
#define STM32N6_CSI_ID0        0x11C
#define STM32N6_CSI_ID4        0x12C
#define STM32N6_CSI_ID0_VALUE  0x00000200

/* Words of plain-RW register state: everything below the ID block */
#define STM32N6_CSI_NR_REGS    (STM32N6_CSI_ID0 / 4)

/* PHY block (D-PHY_RX control registers) */
#define STM32N6_CSI_PRCR       0x1000
#define STM32N6_CSI_PMCR       0x1004
#define STM32N6_CSI_PFCR       0x1008
#define STM32N6_CSI_PTCR0      0x1010
#define STM32N6_CSI_PTCR1      0x1014
#define STM32N6_CSI_PTSR       0x1018
#define STM32N6_CSI_PTSR_VALUE 0xFFFFFFFF

/* Capture extension block */
#define STM32N6_CSI_CAP_ADDR   0x800
#define STM32N6_CSI_CAP_SIZE   0x804
#define STM32N6_CSI_CAP_CTRL   0x808
#define STM32N6_CSI_CAP_STATUS 0x80C
#define STM32N6_CSI_CAP_FRAME  0x810
#define STM32N6_CSI_CAP_LINES  0x814
#define STM32N6_CSI_CAP_BYTES  0x818

#define STM32N6_CSI_DEFAULT_CAP_SIZE 65536

/* Framed stream protocol tags */
#define STM32N6_CSI_TAG_FRAME_START 0x80
#define STM32N6_CSI_TAG_FRAME_END   0x81
#define STM32N6_CSI_TAG_LINE_DATA   0x82
/* Byte length of the LINE DATA record header (tag + u16le length) */
#define STM32N6_CSI_LINE_HEADER_SIZE 3

/* Internal staging buffer for partially received records */
#define STM32N6_CSI_STAGE_SIZE (STM32N6_CSI_LINE_HEADER_SIZE + 0xFFFF)

struct Stm32n6CsiState {
    SysBusDevice parent_obj;

    MemoryRegion mmio;
    CharFrontend chr;

    /* Real CSI registers, indexed by offset / 4 (0x000 .. 0x118) */
    uint32_t regs[STM32N6_CSI_NR_REGS];

    /* PHY block registers (PRCR .. PTCR1; PTSR is read-only constant) */
    uint32_t phy_prcr;
    uint32_t phy_pmcr;
    uint32_t phy_pfcr;
    uint32_t phy_ptcr0;
    uint32_t phy_ptcr1;

    /* Capture extension */
    uint32_t cap_addr;
    uint32_t cap_size;
    uint32_t cap_ctrl;
    uint32_t cap_status;
    uint32_t cap_frame;
    uint32_t cap_lines;
    uint32_t cap_bytes;
    /* Write cursor inside the capture buffer, reset by FRAME_START */
    uint32_t cap_offset;

    /*
     * Record staging: not migrated. A record split across a migration
     * boundary is lost; the next FRAME_START resynchronises the capture.
     */
    uint8_t stage[STM32N6_CSI_STAGE_SIZE];
    uint32_t stage_len;

    qemu_irq irq[1];
};

#endif
