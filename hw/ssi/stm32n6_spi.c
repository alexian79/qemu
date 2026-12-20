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
 * Register ground truth: SPI_TypeDef in the ST CMSIS header
 * stm32n657xx.h, RM0486 ch. 67 (SPI). One device models SPI1..SPI6;
 * the "instance" property selects the RM0486 table 657 feature split.
 *
 * Modelled semantics (functional, timing-free):
 *  - The controller is an SSI bus master: in master mode every data
 *    frame produced by the engine is exchanged instantly with the
 *    attached ssi-peripheral through ssi_transfer(). The engine runs
 *    synchronously from the CR1/TXDR/RXDR write and read paths (no
 *    timers, no SCK timing, no MIDI/MSSI delays, CPOL/CPHA/LSBFRST/SP
 *    are configuration storage only).
 *  - Master mode: setting CSTART (or writing TXDR / reading RXDR while
 *    CSTART is set) shifts as many frames as the FIFOs and the TSIZE
 *    hardware counter allow, then stops. TSIZE is sampled at every
 *    CSTART (zero arms an endless transfer) and redundant TXDR writes
 *    beyond TSIZE are discarded. Nothing can spin: TX stops on an empty
 *    TxFIFO (TXP tells the guest; TXC mirrors EOT for TSIZE>0 and is
 *    set/cleared on bus activity for TSIZE=0), RX stops on a full
 *    RxFIFO (OVR raised, or SUSP when MASRX is set; SUSP freezes the
 *    engine until software clears it via SUSPC, after which draining
 *    the RxFIFO lets the pump continue). TSIZE completion raises EOT
 *    (and TXC), clears CSTART, and makes RXP report any residual packet
 *    so a polling driver terminates.
 *  - Slave mode: QEMU SSI has no external clock source, so the engine
 *    never runs in slave mode. The FIFOs still stage TXDR/RXDR
 *    accesses and the occupancy/error flags behave as documented, but
 *    no data is exchanged on the bus (TX stays queued, RX stays empty
 *    and reads as zero).
 *  - Half/full duplex selection via CFG2.COMM + CR1.HDDIR is honoured
 *    by the engine; TX-only never raises OVR, RX-only never raises UDR
 *    (RM0486 67.4.14).
 *  - 4..32-bit frames (DSIZE), per-instance caps (SPI4/5: 8-byte FIFOs,
 *    16-bit frames; TSIZE[15:10], CTSIZE, FTHLV[3:2], CRCPOLY/TXCRC/
 *    RXCRC/UDRDR[31:16] and I2SCFGR masked per RM0486 table 657),
 *    FIFO thresholds (FTHLV), TXP/RXP/DXP/RXWNE/RXPLVL/CTSIZE
 *    occupancy semantics, TSIZE/CTSIZE hardware counter, TXTF, TXC,
 *    EOT, SUSP/CSUSP, OVR, the sticky-flag + IFCR-clear discipline, the
 *    SPE write-protection of CFG1/CFG2/CRCPOLY/UDRDR, IOLOCK/CSTART rs
 *    semantics, the FIFO flush on disable and SPE=0 IRQ blocking
 *    (MODF excepted).
 *  - Data packing: TXDR/RXDR accesses carry floor(access / frame)
 *    frames, lowest byte/halfword first, per RM0486 67.4.12; accesses
 *    narrower than the frame size are accepted (truncated frame)
 *    instead of asserting.
 *  - Registers outside the modelled semantics (CRC engine incl.
 *    TXCRC/RXCRC values and CRCE, I2S/PCM mode incl. I2SMOD, UDR data
 *    replacement, RDY, MODF/TIFRE generation, MBR/BPASS, suspend
 *    bit-trickle) are plain R/W storage or read as zero; CRCE/TIFRE/
 *    MODF/UDR are never raised by hardware here, so only guests that
 *    depend on them will notice.
 *  - DMA request lines are not exposed as GPIOs (no CMSIS-defined
 *    request identifiers, see the header); CFG1.TXDMAEN/RXDMAEN gate
 *    nothing in the model and read back as written.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/bitops.h"
#include "qapi/error.h"
#include "migration/vmstate.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/registerfields.h"
#include "hw/ssi/ssi.h"
#include "hw/ssi/stm32n6_spi.h"

/* SPI_CR1: 0x00 per stm32n657xx.h */
REG32(CR1, 0x00)
    FIELD(CR1, SPE, 0, 1)      /* serial peripheral enable */
    FIELD(CR1, MASRX, 8, 1)    /* master automatic suspension in Rx */
    FIELD(CR1, CSTART, 9, 1)   /* master transfer start */
    FIELD(CR1, CSUSP, 10, 1)   /* master suspend request (reads 0) */
    FIELD(CR1, HDDIR, 11, 1)   /* Rx/Tx direction at half-duplex */
    FIELD(CR1, SSI, 12, 1)     /* internal slave select level */
    FIELD(CR1, CRC33_17, 13, 1)
    FIELD(CR1, RCRCINI, 14, 1)
    FIELD(CR1, TCRCINI, 15, 1)
    FIELD(CR1, IOLOCK, 16, 1)  /* CFG2 write-lock */
/* SPI_CR2: 0x04 per stm32n657xx.h */
REG32(CR2, 0x04)
    FIELD(CR2, TSIZE, 0, 16)
/* SPI_CFG1: 0x08 per stm32n657xx.h */
REG32(CFG1, 0x08)
    FIELD(CFG1, DSIZE, 0, 5)   /* frame size - 1 bits (4..32) */
    FIELD(CFG1, FTHLV, 5, 4)   /* FIFO packet size - 1 frames */
    FIELD(CFG1, UDRCFG, 9, 1)
    FIELD(CFG1, RXDMAEN, 14, 1)
    FIELD(CFG1, TXDMAEN, 15, 1)
    FIELD(CFG1, CRCSIZE, 16, 5)
    FIELD(CFG1, CRCEN, 22, 1)
    FIELD(CFG1, MBR, 28, 3)
    FIELD(CFG1, BPASS, 31, 1)
#define R_CFG1_RESET 0x00070007
/* SPI_CFG2: 0x0C per stm32n657xx.h */
REG32(CFG2, 0x0C)
    FIELD(CFG2, MSSI, 0, 4)
    FIELD(CFG2, MIDI, 4, 4)
    FIELD(CFG2, RDIOM, 13, 1)
    FIELD(CFG2, RDIOP, 14, 1)
    FIELD(CFG2, IOSWP, 15, 1)
    FIELD(CFG2, COMM, 17, 2)   /* 00 full, 01 simplex TX, 10 simplex RX,
                                * 11 half-duplex (HDDIR picks direction)
                                */
    FIELD(CFG2, SP, 19, 3)
    FIELD(CFG2, MASTER, 22, 1)
    FIELD(CFG2, LSBFRST, 23, 1)
    FIELD(CFG2, CPHA, 24, 1)
    FIELD(CFG2, CPOL, 25, 1)
    FIELD(CFG2, SSM, 26, 1)
    FIELD(CFG2, SSIOP, 28, 1)
    FIELD(CFG2, SSOE, 29, 1)
    FIELD(CFG2, SSOM, 30, 1)
    FIELD(CFG2, AFCNTR, 31, 1)
/* SPI_IER: 0x10 per stm32n657xx.h */
REG32(IER, 0x10)
    FIELD(IER, RXPIE, 0, 1)
    FIELD(IER, TXPIE, 1, 1)
    FIELD(IER, DXPIE, 2, 1)
    FIELD(IER, EOTIE, 3, 1)    /* EOT, SUSP and TXC */
    FIELD(IER, TXTFIE, 4, 1)
    FIELD(IER, UDRIE, 5, 1)
    FIELD(IER, OVRIE, 6, 1)
    FIELD(IER, CRCEIE, 7, 1)
    FIELD(IER, TIFREIE, 8, 1)
    FIELD(IER, MODFIE, 9, 1)
/* SPI_SR: 0x14 per stm32n657xx.h */
REG32(SR, 0x14)
    FIELD(SR, RXP, 0, 1)
    FIELD(SR, TXP, 1, 1)
    FIELD(SR, DXP, 2, 1)
    FIELD(SR, EOT, 3, 1)
    FIELD(SR, TXTF, 4, 1)
    FIELD(SR, UDR, 5, 1)
    FIELD(SR, OVR, 6, 1)
    FIELD(SR, CRCE, 7, 1)
    FIELD(SR, TIFRE, 8, 1)
    FIELD(SR, MODF, 9, 1)
    FIELD(SR, SUSP, 11, 1)
    FIELD(SR, TXC, 12, 1)
    FIELD(SR, RXPLVL, 13, 2)
    FIELD(SR, RXWNE, 15, 1)
    FIELD(SR, CTSIZE, 16, 16)
#define R_SR_RESET 0x00001002
/* flags kept in s->sr (RXP/TXP/DXP/RXWNE/RXPLVL/CTSIZE are computed) */
#define R_SR_STICKY (R_SR_EOT_MASK | R_SR_TXTF_MASK | R_SR_UDR_MASK | \
                     R_SR_OVR_MASK | R_SR_CRCE_MASK | R_SR_TIFRE_MASK | \
                     R_SR_MODF_MASK | R_SR_SUSP_MASK | R_SR_TXC_MASK)
/* SPI_IFCR: 0x18 per stm32n657xx.h (write-1-to-clear, reads 0) */
REG32(IFCR, 0x18)
    FIELD(IFCR, EOTC, 3, 1)
    FIELD(IFCR, TXTFC, 4, 1)
    FIELD(IFCR, UDRC, 5, 1)
    FIELD(IFCR, OVRC, 6, 1)
    FIELD(IFCR, CRCEC, 7, 1)
    FIELD(IFCR, TIFREC, 8, 1)
    FIELD(IFCR, MODFC, 9, 1)
    FIELD(IFCR, SUSPC, 11, 1)
/* SPI_TXDR: 0x20 / SPI_RXDR: 0x30 per stm32n657xx.h (FIFO windows) */
REG32(TXDR, 0x20)
REG32(RXDR, 0x30)
/* SPI_CRCPOLY: 0x40 per stm32n657xx.h */
REG32(CRCPOLY, 0x40)
#define R_CRCPOLY_RESET 0x00000107
/* SPI_TXCRC: 0x44 / SPI_RXCRC: 0x48 (CRC engine not modelled: read 0) */
REG32(TXCRC, 0x44)
REG32(RXCRC, 0x48)
/* SPI_UDRDR: 0x4C per stm32n657xx.h */
REG32(UDRDR, 0x4C)
/* SPI_I2SCFGR: 0x50 per stm32n657xx.h */
REG32(I2SCFGR, 0x50)
    FIELD(I2SCFGR, I2SMOD, 0, 1)

/* CFG2.COMM encoding */
#define SPI_COMM_FULL       0
#define SPI_COMM_SIMPLEX_TX 1
#define SPI_COMM_SIMPLEX_RX 2
#define SPI_COMM_HALF       3

static bool spi_limited(Stm32n6SpiState *s)
{
    /* RM0486 table 657: SPI4/SPI5 have the reduced feature set */
    return s->instance == 4 || s->instance == 5;
}

/*
 * Per-instance register field masks (RM0486 CR2/SR/CFG1/CRCPOLY/UDRDR
 * notes): the limited instances reserve TSIZE[15:10], CTSIZE, FTHLV[3:2],
 * DSIZE[4], CRCSIZE[4] and the upper halves of the CRC/UDRDR registers,
 * and have no I2S configuration register.
 */
static uint32_t spi_tsize_mask(Stm32n6SpiState *s)
{
    return spi_limited(s) ? 0x03ffU : 0xffffU;
}

#define SPI_CFG1_VALID_MASK 0xF05FC3FFU
static uint32_t spi_cfg1_mask(Stm32n6SpiState *s)
{
    uint32_t mask = SPI_CFG1_VALID_MASK;

    if (spi_limited(s)) {
        /* DSIZE[4], FTHLV[3:2] and CRCSIZE[4] are reserved */
        mask &= ~(0x00000010U | 0x00000180U | 0x00100000U);
    }
    return mask;
}

static uint32_t spi_cfg1_fixed(Stm32n6SpiState *s)
{
    /* DSIZE[2:0] and CRCSIZE[2:0] are fixed to 1 on limited instances */
    return spi_limited(s) ? (0x00000007U | 0x00070000U) : 0;
}

static uint32_t spi_wide_mask(Stm32n6SpiState *s)
{
    /* CRCPOLY, TXCRC, RXCRC and UDRDR bits 31:16 on limited instances */
    return spi_limited(s) ? 0x0000FFFFU : 0xFFFFFFFFU;
}

static unsigned spi_fifo_capacity(Stm32n6SpiState *s)
{
    return spi_limited(s) ? 8 : 16;
}

static unsigned spi_frame_bits(Stm32n6SpiState *s)
{
    unsigned bits = FIELD_EX32(s->cfg1, CFG1, DSIZE) + 1;
    if (bits < 4) {
        /* DSIZE < 3 ("not used"): clamp to the smallest legal frame */
        bits = 4;
    }
    if (spi_limited(s) && bits > 16) {
        bits = 16;
    }
    return bits;
}

/* FIFO bytes consumed by one frame (RM0486 67.4.12: 1..4 by size class) */
static unsigned spi_frame_bytes(Stm32n6SpiState *s)
{
    return (spi_frame_bits(s) + 7) / 8;
}

static uint32_t spi_frame_mask(Stm32n6SpiState *s)
{
    unsigned bits = spi_frame_bits(s);
    return bits >= 32 ? UINT32_MAX : (uint32_t)MAKE_64BIT_MASK(0, bits);
}

/* configured data packet size in frames (FTHLV + 1) */
static unsigned spi_packet(Stm32n6SpiState *s)
{
    unsigned fthlv = FIELD_EX32(s->cfg1, CFG1, FTHLV);
    if (spi_limited(s)) {
        fthlv &= 3;   /* FTHLV[3:2] reserved on the limited instances */
    }
    return fthlv + 1;
}

static unsigned spi_cap_frames(Stm32n6SpiState *s)
{
    return MIN(spi_fifo_capacity(s) / spi_frame_bytes(s),
               (unsigned)STM32N6_SPI_FIFO_MAX);
}

static void spi_flush(Stm32n6SpiState *s)
{
    s->tx_count = s->rx_count = 0;
    s->tx_head = s->tx_tail = 0;
    s->rx_head = s->rx_tail = 0;
    s->tx_bytes = s->rx_bytes = 0;
}

static bool spi_tx_push(Stm32n6SpiState *s, uint32_t frame)
{
    unsigned fb = spi_frame_bytes(s);
    if (s->tx_count >= spi_cap_frames(s) ||
        s->tx_bytes + fb > spi_fifo_capacity(s)) {
        return false;
    }
    s->tx_fifo[s->tx_tail] = frame;
    s->tx_tail = (s->tx_tail + 1) % STM32N6_SPI_FIFO_MAX;
    s->tx_count++;
    s->tx_bytes += fb;
    return true;
}

static uint32_t spi_tx_pop(Stm32n6SpiState *s)
{
    uint32_t frame = s->tx_fifo[s->tx_head];
    s->tx_head = (s->tx_head + 1) % STM32N6_SPI_FIFO_MAX;
    s->tx_count--;
    s->tx_bytes -= spi_frame_bytes(s);
    return frame;
}

static bool spi_rx_push(Stm32n6SpiState *s, uint32_t frame)
{
    unsigned fb = spi_frame_bytes(s);
    if (s->rx_count >= spi_cap_frames(s) ||
        s->rx_bytes + fb > spi_fifo_capacity(s)) {
        return false;
    }
    s->rx_fifo[s->rx_tail] = frame;
    s->rx_tail = (s->rx_tail + 1) % STM32N6_SPI_FIFO_MAX;
    s->rx_count++;
    s->rx_bytes += fb;
    return true;
}

static uint32_t spi_rx_pop(Stm32n6SpiState *s)
{
    uint32_t frame = s->rx_fifo[s->rx_head];
    s->rx_head = (s->rx_head + 1) % STM32N6_SPI_FIFO_MAX;
    s->rx_count--;
    s->rx_bytes -= spi_frame_bytes(s);
    return frame;
}

/* SPI_SR value: sticky bits + occupancy-derived bits + CTSIZE */
static uint32_t spi_calc_sr(Stm32n6SpiState *s)
{
    unsigned packet = spi_packet(s);
    bool txp = (spi_cap_frames(s) - s->tx_count) >= packet;
    bool rxp = s->rx_count >= packet ||
               ((s->sr & R_SR_EOT_MASK) && s->rx_count > 0);
    uint32_t sr = s->sr & R_SR_STICKY;

    sr |= FIELD_DP32(sr, SR, RXP, rxp);
    sr |= FIELD_DP32(sr, SR, TXP, txp);
    sr |= FIELD_DP32(sr, SR, DXP, txp && rxp);
    sr |= FIELD_DP32(sr, SR, RXWNE, s->rx_bytes >= 4);
    if (s->rx_bytes < 4 && spi_frame_bytes(s) <= 2) {
        sr |= FIELD_DP32(sr, SR, RXPLVL, MIN(s->rx_count, 3));
    }
    if (!spi_limited(s)) {
        sr |= FIELD_DP32(sr, SR, CTSIZE, s->session ? s->ctsize : 0);
    }
    return sr;
}

static void stm32n6_spi_update(Stm32n6SpiState *s);

/*
 * The transfer engine: in master mode shift frames out to the SSI bus
 * as long as the direction, FIFO contents and the TSIZE counter allow
 * it. Runs synchronously; every stop condition is flagged in SR so a
 * polling guest always sees a terminating condition.
 */
static void stm32n6_spi_pump(Stm32n6SpiState *s)
{
    unsigned comm = FIELD_EX32(s->cfg2, CFG2, COMM);
    bool tx_en, rx_en;

    if (!(s->cr1 & R_CR1_SPE_MASK) || !(s->cr1 & R_CR1_CSTART_MASK) ||
        !(s->cfg2 & R_CFG2_MASTER_MASK) ||
        (s->sr & R_SR_SUSP_MASK)) {
        /* disabled, idle, slave mode, or suspended: engine idle */
        stm32n6_spi_update(s);
        return;
    }
    switch (comm) {
    case SPI_COMM_FULL:
        tx_en = rx_en = true;
        break;
    case SPI_COMM_SIMPLEX_TX:
        tx_en = true;
        rx_en = false;
        break;
    case SPI_COMM_SIMPLEX_RX:
        tx_en = false;
        rx_en = true;
        break;
    default: /* SPI_COMM_HALF */
        tx_en = (s->cr1 & R_CR1_HDDIR_MASK) != 0;
        rx_en = !tx_en;
        break;
    }

    while (true) {
        uint32_t out = 0, in;

        if (s->session && s->ctsize == 0) {
            /* hardware data counter done: end of transfer */
            s->sr |= R_SR_EOT_MASK | R_SR_TXC_MASK;
            s->cr1 &= ~R_CR1_CSTART_MASK;
            break;
        }
        if (rx_en && s->rx_count >= spi_cap_frames(s)) {
            /*
             * RxFIFO full. With MASRX the master suspends until the
             * guest drains it (CSTART stays set so the next RXDR read
             * resumes the pump); without MASRX the clock would
             * free-run and the incoming frame is lost: raise OVR.
             */
            if (s->cr1 & R_CR1_MASRX_MASK) {
                s->sr |= R_SR_SUSP_MASK;
            } else {
                s->sr |= R_SR_OVR_MASK;
            }
            break;
        }
        if (tx_en) {
            if (s->tx_count == 0) {
                /* TxFIFO empty: master flow-control stop */
                break;
            }
            out = spi_tx_pop(s);
            if (!s->session) {
                /* TSIZE=0: TXC drops when bus activity starts */
                s->sr &= ~R_SR_TXC_MASK;
            }
        } else if (!rx_en) {
            break;
        }
        in = ssi_transfer(s->spi, out);
        if (rx_en) {
            if (!spi_rx_push(s, in & spi_frame_mask(s))) {
                s->sr |= R_SR_OVR_MASK;
            }
        }
        if (s->session) {
            s->ctsize--;
            if (s->ctsize == 0) {
                s->sr |= R_SR_EOT_MASK | R_SR_TXC_MASK;
                s->cr1 &= ~R_CR1_CSTART_MASK;
                break;
            }
        }
    }
    if (tx_en && s->tx_count == 0 && !s->session) {
        /* TxFIFO drained and bus idle: TXC set (TSIZE = 0 behaviour) */
        s->sr |= R_SR_TXC_MASK;
    }
    stm32n6_spi_update(s);
}

static void stm32n6_spi_update(Stm32n6SpiState *s)
{
    uint32_t sr = spi_calc_sr(s);
    bool level;

    if (!(s->cr1 & R_CR1_SPE_MASK)) {
        /* SPE=0 blocks all pending requests except MODF (RM0486 CR1.SPE) */
        level = ((sr & R_SR_MODF_MASK) && (s->ier & R_IER_MODFIE_MASK));
    } else {
        level =
            ((sr & R_SR_RXP_MASK) && (s->ier & R_IER_RXPIE_MASK)) ||
            ((sr & R_SR_TXP_MASK) && (s->ier & R_IER_TXPIE_MASK)) ||
            ((sr & R_SR_DXP_MASK) && (s->ier & R_IER_DXPIE_MASK)) ||
            ((sr & (R_SR_EOT_MASK | R_SR_SUSP_MASK | R_SR_TXC_MASK)) &&
             (s->ier & R_IER_EOTIE_MASK)) ||
            ((sr & R_SR_TXTF_MASK) && (s->ier & R_IER_TXTFIE_MASK)) ||
            ((sr & R_SR_UDR_MASK) && (s->ier & R_IER_UDRIE_MASK)) ||
            ((sr & R_SR_OVR_MASK) && (s->ier & R_IER_OVRIE_MASK)) ||
            ((sr & R_SR_CRCE_MASK) && (s->ier & R_IER_CRCEIE_MASK)) ||
            ((sr & R_SR_TIFRE_MASK) && (s->ier & R_IER_TIFREIE_MASK)) ||
            ((sr & R_SR_MODF_MASK) && (s->ier & R_IER_MODFIE_MASK));
    }

    qemu_set_irq(s->irq, level);
}

/*
 * Merge a sub-word write into the stored register value (byte-lane
 * granularity; the memory layer splits anything larger or misaligned,
 * so lane + size always fits).
 */
static uint32_t spi_merge(uint32_t cur, hwaddr addr, uint64_t val,
                          unsigned size)
{
    unsigned shift = 8 * (addr & 3);
    uint32_t mask;

    if ((addr & 3) == 0 && size == 4) {
        return (uint32_t)val;
    }
    mask = (uint32_t)MAKE_64BIT_MASK(0, size * 8) << shift;
    return (cur & ~mask) | ((uint32_t)val << shift);
}

static uint64_t spi_extract(uint32_t word, hwaddr addr, unsigned size)
{
    return extract32(word, 8 * (addr & 3), size * 8);
}

static void stm32n6_spi_cr1_write(Stm32n6SpiState *s, uint32_t v)
{
    bool was_spe = (s->cr1 & R_CR1_SPE_MASK) != 0;
    bool was_cstart = (s->cr1 & R_CR1_CSTART_MASK) != 0;
    bool was_iolock = (s->cr1 & R_CR1_IOLOCK_MASK) != 0;
    bool modf = (s->sr & R_SR_MODF_MASK) != 0;
    bool written_iolock = (v & R_CR1_IOLOCK_MASK) != 0;
    bool written_cstart = (v & R_CR1_CSTART_MASK) != 0;
    bool csusp;

    /* While MODF is active SPE reads 0 and cannot be set; MODF also clears
     * IOLOCK. (MODF is never raised by this model, so this is only
     * reachable via SR games.)
     */
    if (modf) {
        v = FIELD_DP32(v, CR1, SPE, 0);
    }

    /* IOLOCK is rs and write-protected while SPE=1: writing 1 sets it,
     * writing 0 has no effect, and it is cleared only by reset or MODF.
     */
    if (modf) {
        v = FIELD_DP32(v, CR1, IOLOCK, 0);
    } else if (was_spe) {
        v = FIELD_DP32(v, CR1, IOLOCK, was_iolock);
    } else {
        v = FIELD_DP32(v, CR1, IOLOCK, was_iolock | written_iolock);
    }
    /* CSUSP is self-clearing and reads as zero */
    csusp = (v & R_CR1_CSUSP_MASK) != 0;
    v = FIELD_DP32(v, CR1, CSUSP, 0);

    /* CSTART is rs and can be set by software only while SPE=1 and no
     * suspension is pending. Writing 0 has no effect; hardware clears it
     * on EOT, CSUSP and disable.
     */
    if (!(v & R_CR1_SPE_MASK)) {
        v = FIELD_DP32(v, CR1, CSTART, 0);
    } else {
        v = FIELD_DP32(v, CR1, CSTART, was_cstart | written_cstart);
        if ((s->sr & R_SR_SUSP_MASK) && !was_cstart) {
            /* a new CSTART set has no effect while SUSP is set; an
             * already-set CSTART (automatic MASRX suspension) stays set
             */
            v = FIELD_DP32(v, CR1, CSTART, 0);
        }
    }

    if (was_spe && !(v & R_CR1_SPE_MASK)) {
        /* disable: state machine reset, FIFOs flushed, RXDR reads zero */
        spi_flush(s);
        s->session = false;
        s->ctsize = 0;
        s->tx_pushed = 0;
        v = FIELD_DP32(v, CR1, CSTART, 0);
        s->sr |= R_SR_TXC_MASK;
    } else if (!was_spe && (v & R_CR1_SPE_MASK)) {
        /* enable: FIFOs flushed, CRC/EOT/OVR/UDR cleared, counter armed;
         * TXC is set at enable only for TSIZE=0 (otherwise it mirrors EOT)
         */
        spi_flush(s);
        s->sr &= ~(R_SR_EOT_MASK | R_SR_CRCE_MASK | R_SR_OVR_MASK |
                   R_SR_UDR_MASK);
        s->ctsize = FIELD_EX32(s->cr2, CR2, TSIZE);
        s->session = s->ctsize != 0;
        s->tx_pushed = 0;
        if (s->session) {
            s->sr &= ~R_SR_TXC_MASK;
        } else {
            s->sr |= R_SR_TXC_MASK;
        }
    }

    s->cr1 = v;

    if (csusp && (s->cr1 & R_CR1_SPE_MASK) &&
        (s->cfg2 & R_CFG2_MASTER_MASK)) {
        s->cr1 &= ~R_CR1_CSTART_MASK;
        s->sr |= R_SR_SUSP_MASK;
    }
    if ((s->cr1 & R_CR1_CSTART_MASK) && !was_cstart) {
        /* TSIZE is sampled at each CSTART; zero arms an endless transfer.
         * Frames already uploaded before CSTART count for this session.
         */
        s->ctsize = FIELD_EX32(s->cr2, CR2, TSIZE);
        s->session = s->ctsize != 0;
        s->tx_pushed = s->session
                           ? MIN((uint32_t)s->tx_count, (uint32_t)s->ctsize)
                           : 0;
        stm32n6_spi_pump(s);
    } else {
        stm32n6_spi_update(s);
    }
}

/* TXDR: push floor(access / frame) frames, lowest lane first */
static void stm32n6_spi_txdr_write(Stm32n6SpiState *s, uint64_t val,
                                   unsigned size)
{
    unsigned fb = spi_frame_bytes(s);
    uint32_t mask = spi_frame_mask(s);
    unsigned n = (fb <= 2 && size >= fb) ? size / fb : 1;
    unsigned i;
    uint32_t tsize = FIELD_EX32(s->cr2, CR2, TSIZE);

    /* FIFOs cannot be accessed while the SPI is disabled */
    if (!(s->cr1 & R_CR1_SPE_MASK)) {
        return;
    }
    for (i = 0; i < n; i++) {
        uint32_t frame = (val >> (i * 8 * fb)) & mask;

        if (s->session && s->tx_pushed >= tsize) {
            /* redundant writes beyond the TSIZE hardware counter are
             * discarded (RM0486 67.4.12) */
            break;
        }
        if (!spi_tx_push(s, frame)) {
            /* TxFIFO full: the write is discarded; this IP defines no
             * error flag for it (UDR is slave-reception scoped)
             */
            break;
        }
        s->tx_pushed++;
    }
    if (s->session && s->tx_pushed >= tsize) {
        /* all TSIZE data uploaded */
        s->sr |= R_SR_TXTF_MASK;
        s->ier &= ~(R_IER_TXPIE_MASK | R_IER_DXPIE_MASK);
    }
    /* TXC is handled by the pump (it mirrors EOT when TSIZE > 0) */
    stm32n6_spi_pump(s);
}

/* RXDR: pop floor(access / frame) frames, lowest lane first */
static uint64_t stm32n6_spi_rxdr_read(Stm32n6SpiState *s, unsigned size)
{
    unsigned fb = spi_frame_bytes(s);
    unsigned n = (fb <= 2 && size >= fb) ? size / fb : 1;
    uint64_t v = 0;
    unsigned i;

    for (i = 0; i < n && s->rx_count; i++) {
        v |= (uint64_t)spi_rx_pop(s) << (i * 8 * fb);
    }
    /* draining the RxFIFO releases master receive flow control */
    stm32n6_spi_pump(s);
    return v;
}

static uint64_t stm32n6_spi_read(void *opaque, hwaddr addr, unsigned size)
{
    Stm32n6SpiState *s = opaque;

    switch (addr & ~3) {
    case A_CR1:
        return spi_extract(s->cr1, addr, size);
    case A_CR2:
        return spi_extract(s->cr2 & spi_tsize_mask(s), addr, size);
    case A_CFG1:
        return spi_extract((s->cfg1 & spi_cfg1_mask(s)) | spi_cfg1_fixed(s),
                           addr, size);
    case A_CFG2:
        return spi_extract(s->cfg2, addr, size);
    case A_IER:
        return spi_extract(s->ier, addr, size);
    case A_SR:
        return spi_extract(spi_calc_sr(s), addr, size);
    case A_IFCR:
        return 0;
    case A_TXDR:
        /* FIFO window: reads return zero (no FIFO pop on TXDR) */
        return 0;
    case A_RXDR:
        return stm32n6_spi_rxdr_read(s, size);
    case A_CRCPOLY:
        return spi_extract(s->crcpoly & spi_wide_mask(s), addr, size);
    case A_TXCRC:
    case A_RXCRC:
        /* CRC engine not modelled: read as zero (upper half reserved on
         * limited instances either way) */
        return 0;
    case A_UDRDR:
        return spi_extract(s->udrdr & spi_wide_mask(s), addr, size);
    case A_I2SCFGR:
        /* reserved for instances without I2S (SPI4/SPI5) */
        if (spi_limited(s)) {
            return 0;
        }
        return spi_extract(s->i2scfgr, addr, size);
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "%s: Bad offset 0x%" HWADDR_PRIx "\n",
                      __func__, addr);
        return 0;
    }
}

static void stm32n6_spi_write(void *opaque, hwaddr addr, uint64_t val64,
                              unsigned size)
{
    Stm32n6SpiState *s = opaque;
    hwaddr base = addr & ~3;

    switch (base) {
    case A_CR1:
        stm32n6_spi_cr1_write(s, spi_merge(s->cr1, addr, val64, size));
        return;
    case A_CR2: {
        uint32_t old_tsize = FIELD_EX32(s->cr2, CR2, TSIZE);
        uint32_t v = spi_merge(s->cr2, addr, val64, size) &
                     spi_tsize_mask(s);
        uint32_t new_tsize = FIELD_EX32(v, CR2, TSIZE);

        s->cr2 = v;
        if (old_tsize != new_tsize && (s->cr1 & R_CR1_SPE_MASK) &&
            !(s->cr1 & R_CR1_CSTART_MASK)) {
            /* TSIZE changed while idle: re-arm the session so pre-CSTART
             * TXDR uploads are still bounded by the new hardware counter
             */
            s->ctsize = new_tsize;
            s->session = s->ctsize != 0;
            s->tx_pushed = s->session
                               ? MIN((uint32_t)s->tx_count,
                                     (uint32_t)s->ctsize)
                               : 0;
        }
        return;
    }
    case A_CFG1:
        if (s->cr1 & R_CR1_SPE_MASK) {
            qemu_log_mask(LOG_GUEST_ERROR, "%s: CFG1 write-protected\n",
                          __func__);
            return;
        }
        s->cfg1 = (spi_merge(s->cfg1, addr, val64, size) &
                   spi_cfg1_mask(s)) | spi_cfg1_fixed(s);
        stm32n6_spi_update(s);
        return;
    case A_CFG2:
        if ((s->cr1 & R_CR1_SPE_MASK) || (s->cr1 & R_CR1_IOLOCK_MASK)) {
            qemu_log_mask(LOG_GUEST_ERROR, "%s: CFG2 write-protected\n",
                          __func__);
            return;
        }
        s->cfg2 = spi_merge(s->cfg2, addr, val64, size);
        stm32n6_spi_update(s);
        return;
    case A_IER:
        s->ier = spi_merge(s->ier, addr, val64, size);
        stm32n6_spi_update(s);
        return;
    case A_SR:
        qemu_log_mask(LOG_GUEST_ERROR, "%s: SR is read only\n", __func__);
        return;
    case A_IFCR: {
        uint32_t v = spi_merge(0, addr, val64, size);
        if (v & R_IFCR_EOTC_MASK) {
            s->sr &= ~R_SR_EOT_MASK;
            if (s->session) {
                /* TXC mirrors EOT (including its clearing) for TSIZE>0 */
                s->sr &= ~R_SR_TXC_MASK;
            }
        }
        if (v & R_IFCR_TXTFC_MASK) {
            s->sr &= ~R_SR_TXTF_MASK;
        }
        if (v & R_IFCR_UDRC_MASK) {
            s->sr &= ~R_SR_UDR_MASK;
        }
        if (v & R_IFCR_OVRC_MASK) {
            s->sr &= ~R_SR_OVR_MASK;
        }
        if (v & R_IFCR_CRCEC_MASK) {
            s->sr &= ~R_SR_CRCE_MASK;
        }
        if (v & R_IFCR_TIFREC_MASK) {
            s->sr &= ~R_SR_TIFRE_MASK;
        }
        if (v & R_IFCR_MODFC_MASK) {
            s->sr &= ~R_SR_MODF_MASK;
        }
        if (v & R_IFCR_SUSPC_MASK) {
            s->sr &= ~R_SR_SUSP_MASK;
            /* clearing SUSP releases an automatic (MASRX) suspension; a
             * software CSUSP already cleared CSTART and stays stopped */
            if ((s->cr1 & R_CR1_SPE_MASK) && (s->cr1 & R_CR1_CSTART_MASK)) {
                stm32n6_spi_pump(s);
                return;
            }
        }
        stm32n6_spi_update(s);
        return;
    }
    case A_TXDR:
        stm32n6_spi_txdr_write(s, val64, size);
        return;
    case A_RXDR:
        /* RM0486: "Writing to the register is ignored" */
        return;
    case A_CRCPOLY:
        if (s->cr1 & R_CR1_SPE_MASK) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "%s: CRCPOLY write-protected\n", __func__);
            return;
        }
        s->crcpoly = spi_merge(s->crcpoly, addr, val64, size) &
                     spi_wide_mask(s);
        return;
    case A_TXCRC:
    case A_RXCRC:
        qemu_log_mask(LOG_GUEST_ERROR, "%s: CRC regs are read only\n",
                      __func__);
        return;
    case A_UDRDR:
        if (s->cr1 & R_CR1_SPE_MASK) {
            qemu_log_mask(LOG_GUEST_ERROR, "%s: UDRDR write-protected\n",
                          __func__);
            return;
        }
        s->udrdr = spi_merge(s->udrdr, addr, val64, size) &
                   spi_wide_mask(s);
        return;
    case A_I2SCFGR:
        /* reserved for instances without I2S (SPI4/SPI5) */
        if (spi_limited(s)) {
            qemu_log_mask(LOG_GUEST_ERROR, "%s: I2SCFGR reserved\n",
                          __func__);
            return;
        }
        s->i2scfgr = spi_merge(s->i2scfgr, addr, val64, size);
        return;
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "%s: Bad offset 0x%" HWADDR_PRIx "\n",
                      __func__, addr);
        return;
    }
}

static const MemoryRegionOps stm32n6_spi_ops = {
    .read = stm32n6_spi_read,
    .write = stm32n6_spi_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 1,
        .max_access_size = 4,
    },
    .impl = {
        .min_access_size = 1,
        .max_access_size = 4,
    },
};

static const Property stm32n6_spi_properties[] = {
    DEFINE_PROP_UINT8("instance", Stm32n6SpiState, instance, 1),
};

static void stm32n6_spi_reset_hold(Object *obj, ResetType type)
{
    Stm32n6SpiState *s = STM32N6_SPI(obj);

    s->cr1 = 0;
    s->cr2 = 0;
    s->cfg1 = R_CFG1_RESET;
    s->cfg2 = 0;
    s->ier = 0;
    /* reset value 0x00001002: TXP and TXC; the level-derived RXP is
     * computed from the (empty) FIFOs on every read instead
     */
    s->sr = R_SR_TXC_MASK;
    s->ifcr = 0;
    s->txdr = 0;
    s->rxdr = 0;
    s->crcpoly = R_CRCPOLY_RESET;
    s->txcrc = 0;
    s->rxcrc = 0;
    s->udrdr = 0;
    s->i2scfgr = 0;
    spi_flush(s);
    s->ctsize = 0;
    s->tx_pushed = 0;
    s->session = false;
    stm32n6_spi_update(s);
}

static void stm32n6_spi_init(Object *obj)
{
    Stm32n6SpiState *s = STM32N6_SPI(obj);

    qdev_init_gpio_out_named(DEVICE(obj), &s->irq, "irq", 1);
    s->spi = ssi_create_bus(DEVICE(obj), "spi");

    memory_region_init_io(&s->mmio, obj, &stm32n6_spi_ops, s,
                          TYPE_STM32N6_SPI, STM32N6_SPI_MMIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mmio);
}

static void stm32n6_spi_realize(DeviceState *dev, Error **errp)
{
    Stm32n6SpiState *s = STM32N6_SPI(dev);

    if (s->instance < 1 || s->instance > 6) {
        error_setg(errp, "%s: 'instance' must be 1..6, got %u",
                   TYPE_STM32N6_SPI, s->instance);
    }
}

static const VMStateDescription vmstate_stm32n6_spi = {
    .name = TYPE_STM32N6_SPI,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (VMStateField[]) {
        VMSTATE_UINT8(instance, Stm32n6SpiState),
        VMSTATE_UINT32(cr1, Stm32n6SpiState),
        VMSTATE_UINT32(cr2, Stm32n6SpiState),
        VMSTATE_UINT32(cfg1, Stm32n6SpiState),
        VMSTATE_UINT32(cfg2, Stm32n6SpiState),
        VMSTATE_UINT32(ier, Stm32n6SpiState),
        VMSTATE_UINT32(sr, Stm32n6SpiState),
        VMSTATE_UINT32(ifcr, Stm32n6SpiState),
        VMSTATE_UINT32(txdr, Stm32n6SpiState),
        VMSTATE_UINT32(rxdr, Stm32n6SpiState),
        VMSTATE_UINT32(crcpoly, Stm32n6SpiState),
        VMSTATE_UINT32(txcrc, Stm32n6SpiState),
        VMSTATE_UINT32(rxcrc, Stm32n6SpiState),
        VMSTATE_UINT32(udrdr, Stm32n6SpiState),
        VMSTATE_UINT32(i2scfgr, Stm32n6SpiState),
        VMSTATE_UINT32_ARRAY(tx_fifo, Stm32n6SpiState,
                             STM32N6_SPI_FIFO_MAX),
        VMSTATE_UINT32_ARRAY(rx_fifo, Stm32n6SpiState,
                             STM32N6_SPI_FIFO_MAX),
        VMSTATE_UINT8(tx_count, Stm32n6SpiState),
        VMSTATE_UINT8(rx_count, Stm32n6SpiState),
        VMSTATE_UINT8(tx_head, Stm32n6SpiState),
        VMSTATE_UINT8(tx_tail, Stm32n6SpiState),
        VMSTATE_UINT8(rx_head, Stm32n6SpiState),
        VMSTATE_UINT8(rx_tail, Stm32n6SpiState),
        VMSTATE_UINT16(tx_bytes, Stm32n6SpiState),
        VMSTATE_UINT16(rx_bytes, Stm32n6SpiState),
        VMSTATE_UINT16(ctsize, Stm32n6SpiState),
        VMSTATE_UINT32(tx_pushed, Stm32n6SpiState),
        VMSTATE_BOOL(session, Stm32n6SpiState),
        VMSTATE_END_OF_LIST()
    }
};

static void stm32n6_spi_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    rc->phases.hold = stm32n6_spi_reset_hold;
    device_class_set_props(dc, stm32n6_spi_properties);
    dc->realize = stm32n6_spi_realize;
    dc->vmsd = &vmstate_stm32n6_spi;
}

static const TypeInfo stm32n6_spi_types[] = {
    {
        .name           = TYPE_STM32N6_SPI,
        .parent         = TYPE_SYS_BUS_DEVICE,
        .instance_size  = sizeof(Stm32n6SpiState),
        .instance_init  = stm32n6_spi_init,
        .class_init     = stm32n6_spi_class_init,
    },
};

DEFINE_TYPES(stm32n6_spi_types)
