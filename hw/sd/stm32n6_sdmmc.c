/*
 * STM32N6 SDMMC (Secure Digital input/output MultiMediaCard interface)
 *
 * Copyright (c) 2026 QEMU contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 * See the COPYING file in the top-level directory.
 *
 * Model of the SD/SDIO/eMMC host controller of RM0486 chapter 30, one
 * instance per controller (SDMMC1 / SDMMC2). Offsets, bit positions and reset
 * values follow SDMMC_TypeDef and the SDMMC_*_Pos macros of the ST CMSIS
 * device header stm32n657xx.h; the semantics follow RM0486 sections 30.5 to
 * 30.10.
 *
 * Card backend
 * ------------
 * The device carries a real SDBus child bus ("sd-bus", TYPE_SDMMC_BUS), so a
 * TYPE_SD_CARD or TYPE_EMMC device attached by the machine drives the
 * command/response and the data paths through sdbus_do_command() /
 * sdbus_read_data() / sdbus_write_data(). With an empty bus every wrapper is
 * null-card safe and the documented cardless outcomes are produced:
 * CTIMEOUT for a command that expects a response, DTIMEOUT for a receive
 * transfer, transmit data consumed and discarded. No card emulation is
 * invented here: an unattached bus never fabricates a response.
 *
 * Timing scope
 * ------------
 * There is no SDMMC_CK cycle-level model (no clock pad, no bus bandwidth).
 * The CPSM, the DPSM and the IDMA therefore complete synchronously inside the
 * register write that starts them, which keeps the state machine contract of
 * the RM while never spinning:
 *   - CPSM: CMD.CPSMEN = 1 leaves the Idle state, the command is issued, and
 *     the CPSM returns to Idle in the same access, clearing CPSMEN and setting
 *     CMDSENT (WAITRESP = 00), CMDREND (response captured) or CTIMEOUT (no
 *     response on the bus). CCRCFAIL is never raised: the attached card model
 *     does not corrupt responses.
 *   - WAITINT (interrupt mode) waits for a card interrupt on real hardware and
 *     disables the command timeout. A model that waits forever is a guest
 *     hang, so the wait ends with CTIMEOUT like any unanswered command.
 *   - DPSM: data moves as soon as it is available. A receive transfer pulls
 *     what the card offers into the FIFO (up to the FIFO depth, refilled
 *     whenever the host pops the FIFO); if the card has nothing to send the
 *     transfer ends with DTIMEOUT (DTIMER does not elapse in simulated time).
 *     A transmit transfer drains the FIFO to the card as it is written.
 *     DBCKEND is set per completed block and DATAEND when DCOUNT reaches 0.
 *   - TXUNDERR and RXOVERR are never raised: observing an underrun or an
 *     overrun requires the card to outrun the host at SDMMC_CK rate. The
 *     receive path simply stops pulling at FIFO full and refills on the next
 *     host read (CLKCR.HWFC_EN is documented as always effective), and a
 *     transmit transfer that gets no FIFO data stays pending until the host
 *     clears DCTRL.DTEN or issues CMDSTOP, as the DPSM does in hardware.
 *   - BUSYD0 is the inverted SDMMC_D0 level sampled after a command response
 *     (RM 30.10.11 bit 20). The QEMU card model keeps its data lines released
 *     and signals busy through its internal state, so BUSYD0 reads 0 and
 *     BUSYD0END is never observed with that card; the flag pair is modelled so
 *     that a bus driver's busy-wait path is exercised, not stalled.
 *
 * Not modelled (stored only, or never raised): the power/clock pads and the
 * 74-clock enable sequence (PWRCTRL does not gate the state machines),
 * PWRSAV/NEGEDGE/BUSSPEED/DDR signalling (only the DDR length truncation of
 * RM 30.10.8 is honoured), SELCLKRX receive-clock selection and the DLYB clock
 * path, Read Wait (RWSTART/RWSTOP/RWMOD), SDIO interrupt signalling (SDIOIT,
 * SDIOEN), boot mode and its ACKTIME / ACKFAIL / ACKTIMEOUT flags,
 * CMDSUSPEND interrupt periods, boot-acknowledge reception (BOOTACKEN), the
 * FIFO threshold (FIFOTHR.THR) and the hardware flow control block gap.
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "system/address-spaces.h"
#include "system/dma.h"
#include "migration/vmstate.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/registerfields.h"
#include "hw/sd/sd.h"
#include "hw/sd/stm32n6_sdmmc.h"

/* SDMMC_POWER: 0x00 per stm32n657xx.h */
REG32(POWER, 0x00)
    FIELD(POWER, PWRCTRL, 0, 2)
    FIELD(POWER, VSWITCH, 2, 1)
    FIELD(POWER, VSWITCHEN, 3, 1)
    FIELD(POWER, DIRPOL, 4, 1)
/* SDMMC_CLKCR: 0x04 per stm32n657xx.h */
REG32(CLKCR, 0x04)
    FIELD(CLKCR, CLKDIV, 0, 10)
    FIELD(CLKCR, PWRSAV, 12, 1)
    FIELD(CLKCR, WIDBUS, 14, 2)
    FIELD(CLKCR, NEGEDGE, 16, 1)
    FIELD(CLKCR, HWFC_EN, 17, 1)
    FIELD(CLKCR, DDR, 18, 1)
    FIELD(CLKCR, BUSSPEED, 19, 1)
    FIELD(CLKCR, SELCLKRX, 20, 2)
/* SDMMC_ARG: 0x08 per stm32n657xx.h (CMDARG[31:0], store-only) */
REG32(ARG, 0x08)
/* SDMMC_CMD: 0x0C per stm32n657xx.h */
REG32(CMD, 0x0C)
    FIELD(CMD, CMDINDEX, 0, 6)
    FIELD(CMD, CMDTRANS, 6, 1)
    FIELD(CMD, CMDSTOP, 7, 1)
    FIELD(CMD, WAITRESP, 8, 2)
    FIELD(CMD, WAITINT, 10, 1)
    FIELD(CMD, WAITPEND, 11, 1)
    FIELD(CMD, CPSMEN, 12, 1)
    FIELD(CMD, DTHOLD, 13, 1)
    FIELD(CMD, BOOTMODE, 14, 1)
    FIELD(CMD, BOOTEN, 15, 1)
    FIELD(CMD, CMDSUSPEND, 16, 1)
/* SDMMC_RESPCMD: 0x10 per stm32n657xx.h (read-only) */
REG32(RESPCMD, 0x10)
    FIELD(RESPCMD, RESPCMD, 0, 6)
/* SDMMC_RESPx: 0x14 .. 0x20 per stm32n657xx.h (read-only) */
REG32(RESP1, 0x14)
REG32(RESP2, 0x18)
REG32(RESP3, 0x1C)
REG32(RESP4, 0x20)
/* SDMMC_DTIMER: 0x24 per stm32n657xx.h (DATATIME[31:0], store-only) */
REG32(DTIMER, 0x24)
/* SDMMC_DLEN: 0x28 per stm32n657xx.h */
REG32(DLEN, 0x28)
    FIELD(DLEN, DATALENGTH, 0, 25)
/* SDMMC_DCTRL: 0x2C per stm32n657xx.h */
REG32(DCTRL, 0x2C)
    FIELD(DCTRL, DTEN, 0, 1)
    FIELD(DCTRL, DTDIR, 1, 1)
    FIELD(DCTRL, DTMODE, 2, 2)
    FIELD(DCTRL, DBLOCKSIZE, 4, 4)
    FIELD(DCTRL, RWSTART, 8, 1)
    FIELD(DCTRL, RWSTOP, 9, 1)
    FIELD(DCTRL, RWMOD, 10, 1)
    FIELD(DCTRL, SDIOEN, 11, 1)
    FIELD(DCTRL, BOOTACKEN, 12, 1)
    FIELD(DCTRL, FIFORST, 13, 1)
/* SDMMC_DCOUNT: 0x30 per stm32n657xx.h (read-only) */
REG32(DCOUNT, 0x30)
    FIELD(DCOUNT, DATACOUNT, 0, 25)
/* SDMMC_STA: 0x34 per stm32n657xx.h (read-only, cleared through ICR) */
REG32(STA, 0x34)
    FIELD(STA, CCRCFAIL, 0, 1)      /* never raised, see the header comment */
    FIELD(STA, DCRCFAIL, 1, 1)      /* never raised */
    FIELD(STA, CTIMEOUT, 2, 1)
    FIELD(STA, DTIMEOUT, 3, 1)
    FIELD(STA, TXUNDERR, 4, 1)      /* never raised, see the header comment */
    FIELD(STA, RXOVERR, 5, 1)       /* never raised */
    FIELD(STA, CMDREND, 6, 1)
    FIELD(STA, CMDSENT, 7, 1)
    FIELD(STA, DATAEND, 8, 1)
    FIELD(STA, DHOLD, 9, 1)
    FIELD(STA, DBCKEND, 10, 1)
    FIELD(STA, DABORT, 11, 1)
    FIELD(STA, DPSMACT, 12, 1)      /* dynamic */
    FIELD(STA, CPSMACT, 13, 1)      /* dynamic */
    FIELD(STA, TXFIFOHE, 14, 1)     /* dynamic */
    FIELD(STA, RXFIFOHF, 15, 1)     /* dynamic */
    FIELD(STA, TXFIFOF, 16, 1)      /* dynamic, no interrupt enable */
    FIELD(STA, RXFIFOF, 17, 1)      /* dynamic */
    FIELD(STA, TXFIFOE, 18, 1)      /* dynamic */
    FIELD(STA, RXFIFOE, 19, 1)      /* dynamic, no interrupt enable */
    FIELD(STA, BUSYD0, 20, 1)       /* dynamic */
    FIELD(STA, BUSYD0END, 21, 1)
    FIELD(STA, SDIOIT, 22, 1)       /* never raised, no SDIO interrupt model */
    FIELD(STA, ACKFAIL, 23, 1)      /* never raised, boot mode not modelled */
    FIELD(STA, ACKTIMEOUT, 24, 1)   /* never raised */
    FIELD(STA, VSWEND, 25, 1)
    FIELD(STA, CKSTOP, 26, 1)
    FIELD(STA, IDMATE, 27, 1)       /* no MASK enable bit in CMSIS: no irq */
    FIELD(STA, IDMABTC, 28, 1)
/* SDMMC_ICR: 0x38 per stm32n657xx.h (write-only, write-1-to-clear) */
REG32(ICR, 0x38)
/* SDMMC_MASK: 0x3C per stm32n657xx.h (interrupt enables) */
REG32(MASK, 0x3C)
/* SDMMC_ACKTIME: 0x40 per stm32n657xx.h (store-only) */
REG32(ACKTIME, 0x40)
/* SDMMC_FIFOTHR: 0x44 per stm32n657xx.h (store-only) */
REG32(FIFOTHR, 0x44)
    FIELD(FIFOTHR, THR, 0, 4)
/* SDMMC_IDMACTRL: 0x50 per stm32n657xx.h */
REG32(IDMACTRL, 0x50)
    FIELD(IDMACTRL, IDMAEN, 0, 1)
    FIELD(IDMACTRL, IDMABMODE, 1, 1)
/* SDMMC_IDMABSIZE: 0x54 per stm32n657xx.h */
REG32(IDMABSIZE, 0x54)
    FIELD(IDMABSIZE, IDMABNDT, 6, 11)
/* SDMMC_IDMABASER: 0x58 per stm32n657xx.h (IDMABASE[31:2], word aligned) */
REG32(IDMABASER, 0x58)
/* SDMMC_IDMALAR: 0x64 per stm32n657xx.h */
REG32(IDMALAR, 0x64)
    FIELD(IDMALAR, IDMALA, 2, 14)
    FIELD(IDMALAR, ABR, 29, 1)
    FIELD(IDMALAR, ULS, 30, 1)
    FIELD(IDMALAR, ULA, 31, 1)
/* SDMMC_IDMABAR: 0x68 per stm32n657xx.h (IDMABA[29:0], word aligned) */
REG32(IDMABAR, 0x68)
/* SDMMC_FIFORx: 0x80 + 4 * x, x = 0..15 per RM0486 30.10.21 (one FIFO port) */
REG32(FIFO, 0x80)
#define A_FIFO_LAST (A_FIFO + 0x3C)

/*
 * RM0486 30.10.11: static flags are bits [28, 21, 11:0] (cleared by ICR only),
 * dynamic flags are bits [20:12] (CPSMACT/DPSMACT/FIFO/BUSYD0, composed from
 * the model state on every STA read).
 */
#define STA_STATIC_MASK   0x1FE00FFF
#define STA_DYNAMIC_MASK  0x001FF000

/* IDMA is moved through this scratch buffer, one chunk at a time. */
#define STM32N6_SDMMC_IDMA_CHUNK 256
/* Linked list walk guard: a malformed/cyclic list must not spin the model. */
#define STM32N6_SDMMC_IDMA_MAX_ITEMS 4096

static bool stm32n6_sdmmc_idma_enabled(const Stm32n6SdmmcState *s)
{
    return FIELD_EX32(s->idmactrl, IDMACTRL, IDMAEN) != 0;
}

/* Composed SDMMC_STA: stored static flags plus the dynamic state bits. */
static uint32_t stm32n6_sdmmc_sta(const Stm32n6SdmmcState *s)
{
    uint32_t v = s->sta & STA_STATIC_MASK;

    if (s->cpsm_active) {
        v |= R_STA_CPSMACT_MASK;
    }
    if (s->dpsm_active) {
        v |= R_STA_DPSMACT_MASK;
    }
    if (s->busy_d0) {
        v |= R_STA_BUSYD0_MASK;
    }
    if (s->fifo_count == 0) {
        v |= R_STA_TXFIFOE_MASK | R_STA_RXFIFOE_MASK;
    }
    if (s->fifo_count == STM32N6_SDMMC_FIFO_BYTES) {
        v |= R_STA_TXFIFOF_MASK | R_STA_RXFIFOF_MASK;
    }
    /* TXFIFOHE: at least half the words can still be written. */
    if (s->fifo_count <= STM32N6_SDMMC_FIFO_BYTES / 2) {
        v |= R_STA_TXFIFOHE_MASK;
    }
    /* RXFIFOHF: at least half the words are in the FIFO. */
    if (s->fifo_count >= STM32N6_SDMMC_FIFO_BYTES / 2) {
        v |= R_STA_RXFIFOHF_MASK;
    }
    return v & (STA_STATIC_MASK | STA_DYNAMIC_MASK);
}

static void stm32n6_sdmmc_update_irq(Stm32n6SdmmcState *s)
{
    /* Level: asserted while any enabled flag is set (RM table 231). */
    qemu_set_irq(s->irq, (stm32n6_sdmmc_sta(s) & s->mask) != 0);
}

static void stm32n6_sdmmc_set_flags(Stm32n6SdmmcState *s, uint32_t flags)
{
    assert((flags & ~STA_STATIC_MASK) == 0);
    s->sta |= flags;
    stm32n6_sdmmc_update_irq(s);
}

/* --- FIFO (word port, little-endian byte order inside each word) -------- */

static void stm32n6_sdmmc_fifo_reset(Stm32n6SdmmcState *s)
{
    s->fifo_pos = 0;
    s->fifo_count = 0;
}

static void stm32n6_sdmmc_fifo_push(Stm32n6SdmmcState *s, const uint8_t *buf,
                                    uint32_t len)
{
    for (uint32_t i = 0; i < len; i++) {
        uint32_t idx = (s->fifo_pos + s->fifo_count) % STM32N6_SDMMC_FIFO_BYTES;
        s->fifo[idx] = buf[i];
        s->fifo_count++;
    }
}

static void stm32n6_sdmmc_fifo_pop(Stm32n6SdmmcState *s, uint8_t *buf,
                                   uint32_t len)
{
    for (uint32_t i = 0; i < len; i++) {
        buf[i] = s->fifo[s->fifo_pos];
        s->fifo_pos = (s->fifo_pos + 1) % STM32N6_SDMMC_FIFO_BYTES;
        s->fifo_count--;
    }
}

/* --- data path ---------------------------------------------------------- */

/*
 * Account len bytes as transferred: decrement DCOUNT and raise DBCKEND on every
 * completed block (RM0486 30.10.11 bit 10). Stream mode has no block
 * boundaries, so it never sets DBCKEND.
 */
static void stm32n6_sdmmc_data_progress(Stm32n6SdmmcState *s, uint32_t len)
{
    assert(len <= s->data_count);
    s->data_count -= len;
    if (s->stream) {
        return;
    }
    s->block_progress += len;
    while (s->block_progress >= s->block_bytes) {
        s->block_progress -= s->block_bytes;
        stm32n6_sdmmc_set_flags(s, R_STA_DBCKEND_MASK);
    }
}

/*
 * Leave the Wait_S / Wait_R / Send / Receive states: the DPSM goes Idle,
 * DTEN is cleared by hardware and so are the self-clearing DCTRL bits
 * (FIFORST on DPSMACT = 0, RWSTOP on leaving the R_W state).
 */
static void stm32n6_sdmmc_data_stop(Stm32n6SdmmcState *s, bool aborted)
{
    s->dpsm_active = false;
    s->dctrl &= ~(R_DCTRL_DTEN_MASK | R_DCTRL_FIFORST_MASK | R_DCTRL_RWSTOP_MASK);
    if (aborted) {
        /* RM0486 30.5.6: a stopped transfer flushes the FIFO. */
        stm32n6_sdmmc_fifo_reset(s);
    }
    stm32n6_sdmmc_update_irq(s);
}

static void stm32n6_sdmmc_data_end(Stm32n6SdmmcState *s)
{
    stm32n6_sdmmc_data_stop(s, false);
    stm32n6_sdmmc_set_flags(s, R_STA_DATAEND_MASK);
}

static void stm32n6_sdmmc_idma_run(Stm32n6SdmmcState *s);

/* DCTRL.DTEN or CMD.CMDTRANS started the DPSM: RM0486 30.10.9 / 30.10.4. */
static void stm32n6_sdmmc_data_start(Stm32n6SdmmcState *s)
{
    uint32_t mode = FIELD_EX32(s->dctrl, DCTRL, DTMODE);
    uint32_t len = FIELD_EX32(s->dlen, DLEN, DATALENGTH);
    uint32_t blk = 1u << FIELD_EX32(s->dctrl, DCTRL, DBLOCKSIZE);

    s->stream = (mode == 2);
    s->block_bytes = blk;
    s->block_progress = 0;

    /* RM0486 30.10.8: DDR truncates the length to a multiple of 2 bytes. */
    if (FIELD_EX32(s->clkcr, CLKCR, DDR) && FIELD_EX32(s->clkcr, CLKCR, WIDBUS)) {
        len &= ~1u;
    }
    /* RM0486 30.10.9: a block transfer truncates to a multiple of the block. */
    if (!s->stream) {
        len -= len % blk;
    }

    s->data_count = len;
    stm32n6_sdmmc_fifo_reset(s);
    s->dpsm_active = true;
}

/*
 * Move everything that is currently movable between the FIFO, the bus and the
 * transfer counters. Called after every FIFO access, after DCTRL / CMD writes
 * and by the IDMA path.
 */
static void stm32n6_sdmmc_data_run(Stm32n6SdmmcState *s)
{
    uint8_t buf[STM32N6_SDMMC_FIFO_BYTES];

    if (!s->dpsm_active) {
        return;
    }
    if (stm32n6_sdmmc_idma_enabled(s)) {
        /* IDMA owns the data path; the FIFO register window is not used. */
        stm32n6_sdmmc_idma_run(s);
        return;
    }

    if (FIELD_EX32(s->dctrl, DCTRL, DTDIR)) {
        /* receive: card to host */
        while (s->data_count > 0) {
            uint32_t space = STM32N6_SDMMC_FIFO_BYTES - s->fifo_count;
            uint32_t chunk = MIN(s->data_count, space);

            if (chunk == 0) {
                /*
                 * FIFO full and the host has not drained it yet: the receive
                 * path holds (hardware flow control), no RXOVERR (see the
                 * file header). Refilled from the FIFO read path.
                 */
                break;
            }
            if (!sdbus_data_ready(&s->sdbus)) {
                /*
                 * Nothing on the bus will answer this transfer: data timeout
                 * (RM0486 30.10.11 bit 3) and the DPSM returns to Idle.
                 */
                stm32n6_sdmmc_data_stop(s, false);
                stm32n6_sdmmc_set_flags(s, R_STA_DTIMEOUT_MASK);
                return;
            }
            sdbus_read_data(&s->sdbus, buf, chunk);
            stm32n6_sdmmc_fifo_push(s, buf, chunk);
            stm32n6_sdmmc_data_progress(s, chunk);
        }
    } else {
        /* transmit: host to card; CMD.DTHOLD holds the DPSM in Wait_S */
        if (s->data_count > 0 && s->fifo_count > 0 &&
            (s->cmd & R_CMD_DTHOLD_MASK)) {
            stm32n6_sdmmc_set_flags(s, R_STA_DHOLD_MASK);
            return;
        }
        while (s->data_count > 0 && s->fifo_count > 0) {
            uint32_t chunk = MIN(s->data_count, MIN(s->fifo_count,
                                                    (uint32_t)sizeof(buf)));
            stm32n6_sdmmc_fifo_pop(s, buf, chunk);
            /* With no card on the bus this consumes and discards the data. */
            sdbus_write_data(&s->sdbus, buf, chunk);
            stm32n6_sdmmc_data_progress(s, chunk);
        }
    }

    if (!s->stream && s->data_count == 0) {
        stm32n6_sdmmc_data_end(s);
    } else {
        stm32n6_sdmmc_update_irq(s);
    }
}

/* --- IDMA (RM0486 30.5.6) ------------------------------------------------ */

static uint32_t stm32n6_sdmmc_be32(const uint8_t *p)
{
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8) | (uint32_t)p[3];
}

/*
 * Transfer len bytes between the bus and the memory buffer at addr.
 * Returns false (having set the matching flag) on DTIMEOUT or IDMATE.
 */
static bool stm32n6_sdmmc_idma_move(Stm32n6SdmmcState *s, hwaddr addr,
                                    uint32_t len, bool receive)
{
    uint8_t buf[STM32N6_SDMMC_IDMA_CHUNK];

    while (len > 0) {
        uint32_t chunk = MIN(len, (uint32_t)sizeof(buf));

        if (receive) {
            if (!sdbus_data_ready(&s->sdbus)) {
                stm32n6_sdmmc_data_stop(s, false);
                stm32n6_sdmmc_set_flags(s, R_STA_DTIMEOUT_MASK);
                return false;
            }
            sdbus_read_data(&s->sdbus, buf, chunk);
            if (dma_memory_write(s->dma_as, addr, buf, chunk,
                                 MEMTXATTRS_UNSPECIFIED) != MEMTX_OK) {
                goto idma_error;
            }
        } else {
            if (dma_memory_read(s->dma_as, addr, buf, chunk,
                                MEMTXATTRS_UNSPECIFIED) != MEMTX_OK) {
                goto idma_error;
            }
            sdbus_write_data(&s->sdbus, buf, chunk);
        }
        stm32n6_sdmmc_data_progress(s, chunk);
        addr += chunk;
        len -= chunk;
    }
    return true;

idma_error:
    /* RM0486 30.5.6: reserved-address access stops further IDMA transfers. */
    stm32n6_sdmmc_data_stop(s, false);
    stm32n6_sdmmc_set_flags(s, R_STA_IDMATE_MASK);
    return false;
}

static void stm32n6_sdmmc_idma_run(Stm32n6SdmmcState *s)
{
    bool receive = FIELD_EX32(s->dctrl, DCTRL, DTDIR) != 0;
    bool linked = FIELD_EX32(s->idmactrl, IDMACTRL, IDMABMODE) != 0;
    uint32_t buf_size = FIELD_EX32(s->idmabsize, IDMABSIZE, IDMABNDT) * 64u;
    uint32_t flags = s->idmalar;
    unsigned items = 0;
    hwaddr addr = s->idmabaser & ~3u;

    if (s->data_count == 0) {
        if (!s->stream) {
            stm32n6_sdmmc_data_end(s);
        }
        return;
    }

    if (linked && buf_size == 0) {
        /* no buffer space can be described: IDMA transfer error */
        stm32n6_sdmmc_data_stop(s, false);
        stm32n6_sdmmc_set_flags(s, R_STA_IDMATE_MASK);
        return;
    }

    while (s->data_count > 0) {
        hwaddr item;
        uint32_t chunk = linked ? MIN(s->data_count, buf_size) : s->data_count;
        uint8_t word[4];

        if (!stm32n6_sdmmc_idma_move(s, addr, chunk, receive)) {
            return;
        }
        if (!linked) {
            break;
        }

        /* one linked list buffer completed (RM0486 30.5.6) */
        if (FIELD_EX32(flags, IDMALAR, ULA)) {
            stm32n6_sdmmc_set_flags(s, R_STA_IDMABTC_MASK);
        }
        if (s->data_count == 0) {
            break;
        }
        if (!(flags & R_IDMALAR_ULA_MASK)) {
            /* list exhausted while SDMMC data remains: transfer error */
            goto ll_error;
        }
        if (!(flags & R_IDMALAR_ABR_MASK)) {
            /* loaded buffer not acknowledged as ready: transfer error */
            goto ll_error;
        }
        if (++items > STM32N6_SDMMC_IDMA_MAX_ITEMS) {
            goto ll_error;
        }

        /*
         * Next item at IDMABA + IDMALA (IDMALA is the word-aligned byte
         * offset, RM0486 30.10.19). The ULS bit of the *current* item says
         * whether the *next* item carries an IDMABSIZE word (3-word item),
         * otherwise the compacted 2-word structure is read.
         */
        item = (s->idmabar & ~3u) + (flags & R_IDMALAR_IDMALA_MASK);
        if (dma_memory_read(s->dma_as, item, word, 4,
                            MEMTXATTRS_UNSPECIFIED) != MEMTX_OK) {
            goto ll_error;
        }
        addr = stm32n6_sdmmc_be32(word) & ~3u;
        if (FIELD_EX32(flags, IDMALAR, ULS)) {
            if (dma_memory_read(s->dma_as, item + 4, word, 4,
                                MEMTXATTRS_UNSPECIFIED) != MEMTX_OK) {
                goto ll_error;
            }
            buf_size = stm32n6_sdmmc_be32(word);
            buf_size = FIELD_EX32(buf_size, IDMABSIZE, IDMABNDT) * 64u;
            item += 8;
        }
        if (dma_memory_read(s->dma_as, item, word, 4,
                            MEMTXATTRS_UNSPECIFIED) != MEMTX_OK) {
            goto ll_error;
        }
        flags = stm32n6_sdmmc_be32(word);
        if (buf_size == 0) {
            goto ll_error;
        }
    }

    if (!s->stream && s->data_count == 0) {
        stm32n6_sdmmc_data_end(s);
    } else {
        stm32n6_sdmmc_update_irq(s);
    }
    return;

ll_error:
    stm32n6_sdmmc_data_stop(s, false);
    stm32n6_sdmmc_set_flags(s, R_STA_IDMATE_MASK);
}

/* --- command path ------------------------------------------------------- */

/*
 * Publish a received response in RESPCMD / RESP1..RESP4 (RM0486 table 232).
 * The bus hands over the response payload big-endian without the frame
 * delimiters: 4 bytes for a short response, 16 bytes for a 136-bit response.
 */
static void stm32n6_sdmmc_capture_response(Stm32n6SdmmcState *s, uint32_t index,
                                          const uint8_t *resp, size_t rlen)
{
    bool long_resp = rlen >= 16;

    s->resp[0] = 0;
    s->resp[1] = 0;
    s->resp[2] = 0;
    s->resp[3] = 0;

    if (long_resp) {
        s->resp[0] = stm32n6_sdmmc_be32(resp);
        s->resp[1] = stm32n6_sdmmc_be32(resp + 4);
        s->resp[2] = stm32n6_sdmmc_be32(resp + 8);
        /* RM0486 table 232: the RESP4 LSB is always 0 (frame end bit). */
        s->resp[3] = stm32n6_sdmmc_be32(resp + 12) & ~1u;
    } else if (rlen >= 4) {
        s->resp[0] = stm32n6_sdmmc_be32(resp);
    } else if (rlen > 0) {
        /* 1- or 2-byte response (SPI mode, not supported by this IP). */
        s->resp[0] = (uint32_t)resp[0] << 24;
        if (rlen >= 2) {
            s->resp[0] |= (uint32_t)resp[1] << 16;
        }
    }

    /*
     * RM0486 30.10.5: a response frame without an index field (the long R2
     * response and the OCR responses R3/R7: CMD8, ACMD41, CMD58) reports
     * 111111b in RESPCMD.
     */
    if (long_resp || index == 8 || index == 41 || index == 58) {
        s->respcmd = FIELD_DP32(0, RESPCMD, RESPCMD, 0x3F);
    } else {
        s->respcmd = FIELD_DP32(0, RESPCMD, RESPCMD, index);
    }
}

/* BUSYD0 / BUSYD0END follow the inverted SDMMC_D0 level after a response. */
static void stm32n6_sdmmc_sample_busy(Stm32n6SdmmcState *s)
{
    bool busy = (sdbus_get_dat_lines(&s->sdbus) & 1) == 0;

    if (busy) {
        s->busy_d0 = true;
        return;
    }
    if (s->busy_d0) {
        s->busy_d0 = false;
        stm32n6_sdmmc_set_flags(s, R_STA_BUSYD0END_MASK);
    }
}

/* CMD.CPSMEN = 1: run the CPSM through Idle -> Send -> Wait -> Idle. */
static void stm32n6_sdmmc_send_command(Stm32n6SdmmcState *s)
{
    SDRequest req;
    uint8_t resp[16] = { 0 };
    uint32_t waitresp = FIELD_EX32(s->cmd, CMD, WAITRESP);
    uint32_t index = FIELD_EX32(s->cmd, CMD, CMDINDEX);
    uint32_t flags = 0;
    bool started_data = false;
    bool transfered;
    size_t rlen;

    /*
     * RM0486 30.10.4 bit 12: with DTEN set no command is transferred and
     * CPSMEN is cleared. RM0486 30.10.8: with CMDTRANS and DATALENGTH = 0
     * neither data nor command is transferred, DTEN and CPSMEN are cleared.
     */
    if (s->dctrl & R_DCTRL_DTEN_MASK) {
        s->cmd &= ~R_CMD_CPSMEN_MASK;
        return;
    }
    if ((s->cmd & R_CMD_CMDTRANS_MASK) &&
        FIELD_EX32(s->dlen, DLEN, DATALENGTH) == 0) {
        s->cmd &= ~R_CMD_CPSMEN_MASK;
        s->dctrl &= ~R_DCTRL_DTEN_MASK;
        return;
    }

    s->cpsm_active = true;

    req.cmd = index;
    req.arg = s->arg;
    req.crc = 0;
    rlen = sdbus_do_command(&s->sdbus, &req, resp, sizeof(resp));

    if (waitresp == 0) {
        flags |= R_STA_CMDSENT_MASK;
        transfered = true;
    } else if (rlen == 0) {
        /* no response on the bus (empty bus, or the card sent nothing) */
        flags |= R_STA_CTIMEOUT_MASK;
        transfered = false;
    } else {
        stm32n6_sdmmc_capture_response(s, index, resp, rlen);
        flags |= R_STA_CMDREND_MASK;
        transfered = true;
    }

    /* CPSMEN is cleared by hardware when the CPSM enters Idle. */
    s->cpsm_active = false;
    s->cmd &= ~R_CMD_CPSMEN_MASK;

    if (transfered) {
        if (s->cmd & R_CMD_CMDSTOP_MASK) {
            if (s->dpsm_active) {
                stm32n6_sdmmc_data_stop(s, true);
                flags |= R_STA_DABORT_MASK;
            }
        } else if (s->cmd & R_CMD_CMDTRANS_MASK) {
            stm32n6_sdmmc_data_start(s);
            started_data = true;
        }
        stm32n6_sdmmc_sample_busy(s);
    }

    s->sta |= flags;
    stm32n6_sdmmc_update_irq(s);

    if (started_data) {
        stm32n6_sdmmc_data_run(s);
    }
}

/* --- MMIO --------------------------------------------------------------- */

static uint64_t stm32n6_sdmmc_read(void *opaque, hwaddr addr,
                                   unsigned int size)
{
    Stm32n6SdmmcState *s = opaque;

    if (addr >= A_FIFO && addr <= A_FIFO_LAST && !(addr & 3)) {
        uint8_t buf[4] = { 0, 0, 0, 0 };
        uint32_t len = MIN(s->fifo_count, (uint32_t)sizeof(buf));
        uint64_t v;

        /*
         * A host read frees FIFO space, so give the waiting receive path a
         * chance to pull the next bytes from the card first.
         */
        stm32n6_sdmmc_data_run(s);
        stm32n6_sdmmc_fifo_pop(s, buf, len);
        v = ((uint64_t)buf[0]) | ((uint64_t)buf[1] << 8) |
            ((uint64_t)buf[2] << 16) | ((uint64_t)buf[3] << 24);
        stm32n6_sdmmc_update_irq(s);
        return v;
    }

    switch (addr) {
    case A_POWER:
        return s->power;
    case A_CLKCR:
        return s->clkcr;
    case A_ARG:
        return s->arg;
    case A_CMD:
        return s->cmd;
    case A_RESPCMD:
        return s->respcmd;
    case A_RESP1:
        return s->resp[0];
    case A_RESP2:
        return s->resp[1];
    case A_RESP3:
        return s->resp[2];
    case A_RESP4:
        return s->resp[3];
    case A_DTIMER:
        return s->dtimer;
    case A_DLEN:
        return s->dlen;
    case A_DCTRL:
        return s->dctrl;
    case A_DCOUNT:
        return FIELD_DP32(0, DCOUNT, DATACOUNT, s->data_count);
    case A_STA:
        return stm32n6_sdmmc_sta(s);
    case A_ICR:
        return 0;
    case A_MASK:
        return s->mask;
    case A_ACKTIME:
        return s->acktime;
    case A_FIFOTHR:
        return s->fifothr;
    case A_IDMACTRL:
        return s->idmactrl;
    case A_IDMABSIZE:
        return s->idmabsize;
    case A_IDMABASER:
        return s->idmabaser & ~3u;
    case A_IDMALAR:
        return s->idmalar;
    case A_IDMABAR:
        return s->idmabar & ~3u;
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "%s: bad read offset 0x%"
                      HWADDR_PRIx "\n", __func__, addr);
        return 0;
    }
}

static void stm32n6_sdmmc_write(void *opaque, hwaddr addr, uint64_t val64,
                                unsigned int size)
{
    Stm32n6SdmmcState *s = opaque;
    const uint32_t value = val64;

    if (addr >= A_FIFO && addr <= A_FIFO_LAST && !(addr & 3)) {
        uint8_t buf[4];

        buf[0] = value & 0xff;
        buf[1] = (value >> 8) & 0xff;
        buf[2] = (value >> 16) & 0xff;
        buf[3] = (value >> 24) & 0xff;
        /*
         * RM0486 30.10.21 restricts FIFO access to DPSMACT = 1; the gating is
         * not enforced (data written early stays in the FIFO and is flushed
         * when the next transfer starts), which keeps a host that fills the
         * FIFO before setting DTEN working.
         */
        if (stm32n6_sdmmc_idma_enabled(s)) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "%s: FIFO write while IDMA owns the data path\n",
                          __func__);
            return;
        }
        if (s->fifo_count + 4 > STM32N6_SDMMC_FIFO_BYTES) {
            /* Transmit FIFO full: the word is dropped (no TXUNDERR model). */
            qemu_log_mask(LOG_GUEST_ERROR, "%s: FIFO write with a full FIFO\n",
                          __func__);
            return;
        }
        stm32n6_sdmmc_fifo_push(s, buf, sizeof(buf));
        stm32n6_sdmmc_data_run(s);
        return;
    }

    switch (addr) {
    case A_POWER: {
        uint32_t cur = FIELD_EX32(s->power, POWER, PWRCTRL);
        uint32_t pwr = FIELD_EX32(value, POWER, PWRCTRL);
        bool vsw_old = FIELD_EX32(s->power, POWER, VSWITCH) != 0;
        bool vsw_new = FIELD_EX32(value, POWER, VSWITCH) != 0;

        /*
         * RM0486 30.10.1: PWRCTRL = 01 does not change the field, and a
         * power-on state (11) latches: further writes are ignored.
         */
        if (cur == 3 || pwr == 1) {
            pwr = cur;
        }
        s->power = value & ~(R_POWER_PWRCTRL_MASK | R_POWER_VSWITCH_MASK);
        s->power = FIELD_DP32(s->power, POWER, PWRCTRL, pwr);
        s->power = FIELD_DP32(s->power, POWER, VSWITCH, vsw_new);

        /* VSWITCH = 01 starts the UHS-I voltage switch critical section. */
        if (!vsw_old && vsw_new) {
            sdbus_set_voltage(&s->sdbus, SD_VOLTAGE_1_8V);
            s->sta |= R_STA_VSWEND_MASK;
            if (FIELD_EX32(s->power, POWER, VSWITCHEN)) {
                s->sta |= R_STA_CKSTOP_MASK;
            }
            stm32n6_sdmmc_update_irq(s);
        } else if (vsw_old && !vsw_new) {
            sdbus_set_voltage(&s->sdbus, SD_VOLTAGE_3_3V);
        }
        return;
    }
    case A_CLKCR:
        if (s->cpsm_active || s->dpsm_active) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "%s: CLKCR written while CPSM/DPSM active\n",
                          __func__);
            return;
        }
        s->clkcr = value;
        return;
    case A_ARG:
        s->arg = value;
        return;
    case A_CMD:
        s->cmd = value;
        if (s->cmd & R_CMD_CPSMEN_MASK) {
            stm32n6_sdmmc_send_command(s);
        }
        return;
    case A_DTIMER:
        if (s->dpsm_active) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "%s: DTIMER written while DPSMACT = 1\n", __func__);
            return;
        }
        s->dtimer = value;
        return;
    case A_DLEN:
        if (s->dpsm_active) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "%s: DLEN written while DPSMACT = 1\n", __func__);
            return;
        }
        s->dlen = value;
        return;
    case A_DCTRL:
        if (s->dpsm_active) {
            /*
             * RM0486 30.10.9: DTEN/DBLOCKSIZE/... may only be written when
             * the DPSM is inactive; FIFORST is the exception (allowed with
             * DPSMACT = 1 while IDMA is off) and clearing DTEN stops the
             * transfer (DTEN = 0 is the host-side abort this model exposes).
             */
            if (!(value & R_DCTRL_DTEN_MASK)) {
                s->dctrl = value;
                stm32n6_sdmmc_data_stop(s, false);
            } else if ((value & R_DCTRL_FIFORST_MASK) &&
                       !stm32n6_sdmmc_idma_enabled(s)) {
                s->dctrl = value;
                stm32n6_sdmmc_fifo_reset(s);
            } else {
                qemu_log_mask(LOG_GUEST_ERROR,
                              "%s: DCTRL restart ignored while DPSMACT = 1\n",
                              __func__);
            }
            return;
        }
        s->dctrl = value;
        if (value & R_DCTRL_DTEN_MASK) {
            stm32n6_sdmmc_data_start(s);
            stm32n6_sdmmc_data_run(s);
        } else {
            stm32n6_sdmmc_fifo_reset(s);
        }
        return;
    case A_ICR:
        /* write-1-to-clear of the static flags (RM0486 30.10.12) */
        s->sta &= ~(value & STA_STATIC_MASK);
        /*
         * Only the static flags are clearable: BUSYD0 (bit 20) is dynamic and
         * follows the SDMMC_D0 level, ICR.BUSYD0ENDC clears the BUSYD0END flag
         * handled by the mask above.
         */
        stm32n6_sdmmc_update_irq(s);
        return;
    case A_MASK:
        s->mask = value;
        stm32n6_sdmmc_update_irq(s);
        return;
    case A_ACKTIME:
        if (s->dpsm_active) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "%s: ACKTIME written while DPSMACT = 1\n", __func__);
            return;
        }
        s->acktime = value;
        return;
    case A_FIFOTHR:
        if (s->dpsm_active) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "%s: FIFOTHR written while DPSMACT = 1\n", __func__);
            return;
        }
        s->fifothr = value;
        return;
    case A_IDMACTRL:
        if (s->dpsm_active) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "%s: IDMACTRL written while DPSMACT = 1\n",
                          __func__);
            return;
        }
        s->idmactrl = value;
        return;
    case A_IDMABSIZE:
        if (s->dpsm_active) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "%s: IDMABSIZE written while DPSMACT = 1\n",
                          __func__);
            return;
        }
        s->idmabsize = value;
        return;
    case A_IDMABASER:
        /* word aligned, and writable while the DPSM runs (RM0486 30.10.18) */
        s->idmabaser = value & ~3u;
        return;
    case A_IDMALAR:
        if (s->dpsm_active) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "%s: IDMALAR written while DPSMACT = 1\n",
                          __func__);
            return;
        }
        s->idmalar = value;
        return;
    case A_IDMABAR:
        if (s->dpsm_active) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "%s: IDMABAR written while DPSMACT = 1\n",
                          __func__);
            return;
        }
        s->idmabar = value & ~3u;
        return;
    case A_RESPCMD:
    case A_RESP1:
    case A_RESP2:
    case A_RESP3:
    case A_RESP4:
    case A_DCOUNT:
    case A_STA:
        qemu_log_mask(LOG_GUEST_ERROR, "%s: write to read-only register 0x%"
                      HWADDR_PRIx "\n", __func__, addr);
        return;
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "%s: bad write offset 0x%"
                      HWADDR_PRIx "\n", __func__, addr);
        return;
    }
}

static const MemoryRegionOps stm32n6_sdmmc_ops = {
    .read = stm32n6_sdmmc_read,
    .write = stm32n6_sdmmc_write,
    .endianness = DEVICE_NATIVE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
        .unaligned = false
    },
    .impl = {
        .min_access_size = 4,
        .max_access_size = 4,
        .unaligned = false
    },
};

/* --- bus / device plumbing ---------------------------------------------- */

static void stm32n6_sdmmc_set_readonly(DeviceState *dev, bool level)
{
    Stm32n6SdmmcState *s = STM32N6_SDMMC(dev);

    qemu_set_irq(s->card_readonly, level);
}

static void stm32n6_sdmmc_set_inserted(DeviceState *dev, bool level)
{
    Stm32n6SdmmcState *s = STM32N6_SDMMC(dev);

    qemu_set_irq(s->card_inserted, level);
}

static void stm32n6_sdmmc_reset_hold(Object *obj, ResetType type)
{
    Stm32n6SdmmcState *s = STM32N6_SDMMC(obj);

    s->power = 0;
    s->clkcr = 0;
    s->arg = 0;
    s->cmd = 0;
    s->respcmd = 0;
    s->resp[0] = 0;
    s->resp[1] = 0;
    s->resp[2] = 0;
    s->resp[3] = 0;
    s->dtimer = 0;
    s->dlen = 0;
    s->dctrl = 0;
    s->sta = 0;
    s->mask = 0;
    s->acktime = 0;
    s->fifothr = 0;
    s->idmactrl = 0;
    s->idmabsize = 0;
    s->idmabaser = 0;
    s->idmalar = 0;
    s->idmabar = 0;

    s->cpsm_active = false;
    s->dpsm_active = false;
    s->busy_d0 = false;
    s->stream = false;
    s->data_count = 0;
    s->block_bytes = 1;
    s->block_progress = 0;
    stm32n6_sdmmc_fifo_reset(s);

    /* reflect the current card state on the detection outputs */
    stm32n6_sdmmc_set_inserted(DEVICE(s), sdbus_get_inserted(&s->sdbus));
    stm32n6_sdmmc_set_readonly(DEVICE(s), sdbus_get_readonly(&s->sdbus));

    stm32n6_sdmmc_update_irq(s);
}

static void stm32n6_sdmmc_init(Object *obj)
{
    DeviceState *dev = DEVICE(obj);
    Stm32n6SdmmcState *s = STM32N6_SDMMC(obj);

    memory_region_init_io(&s->mmio, obj, &stm32n6_sdmmc_ops, s,
                          TYPE_STM32N6_SDMMC, STM32N6_SDMMC_MMIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mmio);

    qdev_init_gpio_out_named(dev, &s->irq, STM32N6_SDMMC_IRQ_NAME,
                             STM32N6_SDMMC_IRQ_COUNT);
    qdev_init_gpio_out_named(dev, &s->card_inserted,
                             STM32N6_SDMMC_CARD_INS_NAME, 1);
    qdev_init_gpio_out_named(dev, &s->card_readonly,
                             STM32N6_SDMMC_CARD_RO_NAME, 1);

    qbus_init(&s->sdbus, sizeof(s->sdbus), TYPE_STM32N6_SDMMC_BUS, dev,
              "sd-bus");
}

static void stm32n6_sdmmc_realize(DeviceState *dev, Error **errp)
{
    Stm32n6SdmmcState *s = STM32N6_SDMMC(dev);

    if (s->instance != 1 && s->instance != 2) {
        error_setg(errp, "%s: 'instance' must be 1 (SDMMC1) or 2 (SDMMC2)",
                           TYPE_STM32N6_SDMMC);
        return;
    }
    s->dma_as = &address_space_memory;
    s->block_bytes = 1;
}

static const Property stm32n6_sdmmc_properties[] = {
    DEFINE_PROP_UINT8("instance", Stm32n6SdmmcState, instance, 1),
};

static const VMStateDescription vmstate_stm32n6_sdmmc = {
    .name = TYPE_STM32N6_SDMMC,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (VMStateField[]) {
        VMSTATE_UINT32(power, Stm32n6SdmmcState),
        VMSTATE_UINT32(clkcr, Stm32n6SdmmcState),
        VMSTATE_UINT32(arg, Stm32n6SdmmcState),
        VMSTATE_UINT32(cmd, Stm32n6SdmmcState),
        VMSTATE_UINT32(respcmd, Stm32n6SdmmcState),
        VMSTATE_UINT32_ARRAY(resp, Stm32n6SdmmcState, 4),
        VMSTATE_UINT32(dtimer, Stm32n6SdmmcState),
        VMSTATE_UINT32(dlen, Stm32n6SdmmcState),
        VMSTATE_UINT32(dctrl, Stm32n6SdmmcState),
        VMSTATE_UINT32(sta, Stm32n6SdmmcState),
        VMSTATE_UINT32(mask, Stm32n6SdmmcState),
        VMSTATE_UINT32(acktime, Stm32n6SdmmcState),
        VMSTATE_UINT32(fifothr, Stm32n6SdmmcState),
        VMSTATE_UINT32(idmactrl, Stm32n6SdmmcState),
        VMSTATE_UINT32(idmabsize, Stm32n6SdmmcState),
        VMSTATE_UINT32(idmabaser, Stm32n6SdmmcState),
        VMSTATE_UINT32(idmalar, Stm32n6SdmmcState),
        VMSTATE_UINT32(idmabar, Stm32n6SdmmcState),
        VMSTATE_BOOL(cpsm_active, Stm32n6SdmmcState),
        VMSTATE_BOOL(dpsm_active, Stm32n6SdmmcState),
        VMSTATE_BOOL(busy_d0, Stm32n6SdmmcState),
        VMSTATE_BOOL(stream, Stm32n6SdmmcState),
        VMSTATE_UINT32(data_count, Stm32n6SdmmcState),
        VMSTATE_UINT32(block_bytes, Stm32n6SdmmcState),
        VMSTATE_UINT32(block_progress, Stm32n6SdmmcState),
        VMSTATE_UINT8_ARRAY(fifo, Stm32n6SdmmcState,
                            STM32N6_SDMMC_FIFO_BYTES),
        VMSTATE_UINT32(fifo_pos, Stm32n6SdmmcState),
        VMSTATE_UINT32(fifo_count, Stm32n6SdmmcState),
        VMSTATE_END_OF_LIST()
    }
};

static void stm32n6_sdmmc_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->desc = "STM32N6 SDMMC (SD/SDIO/eMMC host interface)";
    dc->vmsd = &vmstate_stm32n6_sdmmc;
    dc->realize = stm32n6_sdmmc_realize;
    device_class_set_props(dc, stm32n6_sdmmc_properties);
    rc->phases.hold = stm32n6_sdmmc_reset_hold;
    /* the SD bus and the irq line must be wired by the machine */
    dc->user_creatable = false;
}

static void stm32n6_sdmmc_bus_class_init(ObjectClass *klass, const void *data)
{
    SDBusClass *sbc = SD_BUS_CLASS(klass);

    sbc->set_inserted = stm32n6_sdmmc_set_inserted;
    sbc->set_readonly = stm32n6_sdmmc_set_readonly;
}

static const TypeInfo stm32n6_sdmmc_types[] = {
    {
        .name           = TYPE_STM32N6_SDMMC,
        .parent         = TYPE_SYS_BUS_DEVICE,
        .instance_size  = sizeof(Stm32n6SdmmcState),
        .instance_init  = stm32n6_sdmmc_init,
        .class_init     = stm32n6_sdmmc_class_init,
    },
    {
        .name           = TYPE_STM32N6_SDMMC_BUS,
        .parent         = TYPE_SD_BUS,
        .instance_size  = sizeof(SDBus),
        .class_init     = stm32n6_sdmmc_bus_class_init,
    },
};

DEFINE_TYPES(stm32n6_sdmmc_types)
