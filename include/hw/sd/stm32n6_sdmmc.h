/*
 * STM32N6 SDMMC (Secure Digital input/output MultiMediaCard interface)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * One reusable controller instance models SDMMC1 or SDMMC2 (RM0486 ch. 30).
 * The register layout follows SDMMC_TypeDef in the ST CMSIS device header
 * (stm32n657xx.h), inside a 0x400 MMIO window:
 *
 *   0x000 POWER      power/state control (PWRCTRL, VSWITCH, VSWITCHEN, DIRPOL)
 *   0x004 CLKCR      clock and bus configuration (CLKDIV, WIDBUS, DDR, ...)
 *   0x008 ARG        command argument
 *   0x00C CMD        command index/type, CPSM enable
 *   0x010 RESPCMD    index of the last received response (RO)
 *   0x014 RESP1      response word 1 (RO)
 *   0x018 RESP2      response word 2 (RO)
 *   0x01C RESP3      response word 3 (RO)
 *   0x020 RESP4      response word 4 (RO)
 *   0x024 DTIMER     data / R1b busy timeout period (SDMMC_CK periods)
 *   0x028 DLEN       data length in bytes
 *   0x02C DCTRL      DPSM control (DTEN, DTDIR, DTMODE, DBLOCKSIZE, FIFORST)
 *   0x030 DCOUNT     remaining data bytes (RO)
 *   0x034 STA        status flags (RO, cleared through ICR)
 *   0x038 ICR        write-1-to-clear flags (WO)
 *   0x03C MASK       interrupt enables
 *   0x040 ACKTIME    boot acknowledgment timeout period
 *   0x044 FIFOTHR    FIFO threshold
 *   0x050 IDMACTRL   IDMA enable / buffer mode
 *   0x054 IDMABSIZE  IDMA buffer size (IDMABNDT * 64 bytes)
 *   0x058 IDMABASER  IDMA buffer base address
 *   0x064 IDMALAR    linked list item offset + ULA/ULS/ABR
 *   0x068 IDMABAR    linked list memory base
 *   0x080 FIFO       FIFO data window (16 aliases 0x080..0x0BC, one port)
 *
 * Behavioural contract (see hw/sd/stm32n6_sdmmc.c): the CPSM/DPSM/IDMA
 * complete synchronously inside the register write that starts them, so a
 * command sequence returns the CPSM to its documented Idle state (CMDSENT,
 * or CMDREND/CCRCFAIL/CTIMEOUT) unless the guest requested WAITPEND or
 * WAITINT: WAITPEND keeps the command Pending until the stream transmit
 * transfer reaches DATACOUNT = 0 (or the guest clears WAITPEND), and WAITINT
 * waits in the CPSM Wait state until the guest clears WAITINT (host-generated
 * response -> CMDREND). A data transfer ends with DBCKEND/DATAEND, or with
 * DHOLD (DTHOLD holds both directions; with IDMAEN = 0 the DPSM stays active
 * until the firmware writes FIFORST). Nothing spins, polls or blocks the
 * QEMU main loop.
 *
 * Card backend: a real SDBus child bus named "sd-bus" (TYPE_SDMMC_BUS below)
 * is attached; any TYPE_SD_CARD / TYPE_EMMC device placed on it drives the
 * command/response and data paths. With no card on the bus the documented
 * cardless outcomes are produced (CTIMEOUT for commands that expect a
 * response, DTIMEOUT for receive transfers, transmit data discarded), so a
 * guest SD stack probes the controller and fails cleanly instead of hanging.
 *
 * GPIO outputs (all named, connect with qdev_connect_gpio_out_named):
 *   "irq"           1 line, the global sdmmc_it interrupt of the instance
 *                   (SDMMC1 -> SDMMC1_IRQn 174, SDMMC2 -> SDMMC2_IRQn 175 in
 *                   CMSIS; one global line per instance, every event flag has
 *                   its own bit in STA/MASK). Level semantics: asserted while
 *                   (STA & MASK) != 0, where STA is the composed status
 *                   (static flags plus the dynamic CPSMACT/DPSMACT/FIFO/BUSYD0
 *                   bits). Flags without a MASK enable bit (TXFIFOF, RXFIFOE,
 *                   CPSMACT, DPSMACT, BUSYD0, IDMATE) never raise it.
 *   "card-inserted" 1 line, card detection from the bus (SDBusClass
 *                   set_inserted callback), level = card present.
 *   "card-read-only" 1 line, write-protect switch from the bus.
 *
 * No GPIO inputs: the model consumes no external lines. The SDMMC_CK output,
 * the direction pads (SDMMC_CDIR/SDMMC_D0DIR/SDMMC_D123DIR), SDMMC_CKIN and
 * the sdmmc_fb_ck receive-clock mux (DLYB output) are not pads in this model:
 * the receive clock selection (CLKCR.SELCLKRX) is stored only.
 *
 * Qdev properties for machine integrators:
 *   "instance"  uint8, default 1  - controller index, 1 = SDMMC1 (+DLYBSD1),
 *                                   2 = SDMMC2 (+DLYBSD2). Only used for
 *                                   logging and bus naming; SDMMC2 has no
 *                                   SDMMC_CKIN / direction pins (RM table 206)
 *                                   and that difference is not modelled.
 *
 * The associated delay block is a separate device, TYPE_STM32N6_DLYB
 * (include/hw/misc/stm32n6_dlyb.h): DLYBSD1 belongs to SDMMC1 and DLYBSD2 to
 * SDMMC2 (RM ch. 31, table 234). The SDMMC model does not reference it; a
 * guest configures both, and CLKCR.SELCLKRX = 10 selects the DLYB output.
 */

#ifndef HW_SD_STM32N6_SDMMC_H
#define HW_SD_STM32N6_SDMMC_H

#include "hw/core/sysbus.h"
#include "hw/sd/sd.h"

#define TYPE_STM32N6_SDMMC "stm32n6-sdmmc"
OBJECT_DECLARE_SIMPLE_TYPE(Stm32n6SdmmcState, STM32N6_SDMMC)

/* SDBus subclass of this controller ("sd-bus" child of the device). */
#define TYPE_STM32N6_SDMMC_BUS "stm32n6-sdmmc-sd-bus"

#define STM32N6_SDMMC_IRQ_NAME       "irq"
#define STM32N6_SDMMC_CARD_INS_NAME  "card-inserted"
#define STM32N6_SDMMC_CARD_RO_NAME   "card-read-only"

#define STM32N6_SDMMC_IRQ_COUNT      1

/*
 * Must be <= 0x400: SDMMC2 (AHB5 + 0x6800) is followed by DLYBSD2 (+0x6C00)
 * and DLYBSD2 by SDMMC1 (+0x7000), so 0x400 is the smallest neighbour
 * distance on AHB5. The register map ends at FIFO 0x0BC.
 */
#define STM32N6_SDMMC_MMIO_SIZE      0x400

/*
 * Transmit/receive FIFO depth, RM0486 section 30.10.16 ("32 entries on 32
 * sequential addresses"). Section 30.10.21 says 16 entries; the 32-entry
 * figure is used here and sets the half-full / half-empty thresholds.
 */
#define STM32N6_SDMMC_FIFO_WORDS     32
#define STM32N6_SDMMC_FIFO_BYTES     (STM32N6_SDMMC_FIFO_WORDS * 4)

struct Stm32n6SdmmcState {
    SysBusDevice parent_obj;

    MemoryRegion mmio;
    SDBus sdbus;

    /* qdev properties */
    uint8_t instance;

    /* register file (STA/DCOUNT/RESP* are composed on read; ICR reads 0) */
    uint32_t power;
    uint32_t clkcr;
    uint32_t arg;
    uint32_t cmd;
    uint32_t respcmd;
    uint32_t resp[4];
    uint32_t dtimer;
    uint32_t dlen;
    uint32_t dctrl;
    uint32_t sta;             /* static flags only (RM: static = 28, 21, 11:0) */
    uint32_t mask;
    uint32_t acktime;
    uint32_t fifothr;
    uint32_t idmactrl;
    uint32_t idmabsize;
    uint32_t idmabaser;
    uint32_t idmalar;
    uint32_t idmabar;

    /* CPSM / DPSM state (the dynamic part of STA) */
    bool cpsm_active;
    bool dpsm_active;
    bool busy_d0;             /* BUSYD0: card busy on SDMMC_D0 (inverted pad) */
    bool stream;              /* DTMODE = eMMC stream: no DBCKEND per block */
    uint32_t data_count;      /* DCOUNT: remaining bytes of the transfer */
    uint32_t block_bytes;     /* decoded DBLOCKSIZE */
    uint32_t block_progress;  /* bytes of the current block, for DBCKEND */

    /*
     * Byte-oriented FIFO view (word accesses, little-endian byte order inside
     * each word, circular buffer of STM32N6_SDMMC_FIFO_BYTES bytes).
     */
    uint8_t fifo[STM32N6_SDMMC_FIFO_BYTES];
    uint32_t fifo_pos;
    uint32_t fifo_count;

    /* address space the IDMA masters into */
    AddressSpace *dma_as;

    /* named GPIO outputs: "irq", "card-inserted", "card-read-only" */
    qemu_irq irq;
    qemu_irq card_inserted;
    qemu_irq card_readonly;
};

#endif /* HW_SD_STM32N6_SDMMC_H */
