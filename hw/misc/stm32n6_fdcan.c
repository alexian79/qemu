/*
 * STM32N6 FDCAN controller (FDCAN1/2/3) and FDCAN clock calibration unit
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 * See the COPYING file in the top-level directory.
 *
 * See include/hw/misc/stm32n6_fdcan.h for the register map and the full
 * behavioural contract. Short version: Bosch M_CAN core with the RM0486
 * ch. 71 register set, message RAM sections implemented in the shared
 * 10 KiB RAM (owned by the FDCAN1 instance), instant "transmission" into
 * internal state (no CAN bus, no arbitration, no error frames), Rx via the
 * stm32n6_fdcan_inject_frame() extension, TTCAN registers store-only.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "migration/vmstate.h"
#include "qapi/error.h"
#include "system/memory.h"
#include "hw/misc/stm32n6_fdcan.h"

/* ------------------------------------------------------------------ */
/* controller register offsets (FDCAN_GlobalTypeDef / TTCAN_TypeDef)    */
/* ------------------------------------------------------------------ */

#define A_CREL     0x000
#define A_ENDN     0x004
#define A_DBTP     0x00C
#define A_TEST     0x010
#define A_RWD      0x014
#define A_CCCR     0x018
#define A_NBTP     0x01C
#define A_TSCC     0x020
#define A_TSCV     0x024
#define A_TOCC     0x028
#define A_TOCV     0x02C
#define A_ECR      0x040
#define A_PSR      0x044
#define A_TDCR     0x048
#define A_IR       0x050
#define A_IE       0x054
#define A_ILS      0x058
#define A_ILE      0x05C
#define A_GFC      0x080
#define A_SIDFC    0x084
#define A_XIDFC    0x088
#define A_XIDAM    0x090
#define A_HPMS     0x094
#define A_NDAT1    0x098
#define A_NDAT2    0x09C
#define A_RXF0C    0x0A0
#define A_RXF0S    0x0A4
#define A_RXF0A    0x0A8
#define A_RXBC     0x0AC
#define A_RXF1C    0x0B0
#define A_RXF1S    0x0B4
#define A_RXF1A    0x0B8
#define A_RXESC    0x0BC
#define A_TXBC     0x0C0
#define A_TXFQS    0x0C4
#define A_TXESC    0x0C8
#define A_TXBRP    0x0CC
#define A_TXBAR    0x0D0
#define A_TXBCR    0x0D4
#define A_TXBTO    0x0D8
#define A_TXBCF    0x0DC
#define A_TXBTIE   0x0E0
#define A_TXBCIE   0x0E4
#define A_TXEFC    0x0F0
#define A_TXEFS    0x0F4
#define A_TXEFA    0x0F8
#define A_TT_FIRST 0x100       /* TTTMC .. TTCSM (18 regs, instance 1) */
#define A_TT_LAST  0x140       /* TTCSM; 0x144..0x2FC is reserved space */
#define A_TTTS     0x300

#define R_CREL_VAL 0x32141218
#define R_ENDN_VAL 0x87654321

/* TT register reset values (RM0486 table 721), index = (offset - 0x100)/4 */
static const uint32_t fdcan_tt_reset[18] = {
    0x00000000,     /* TTTMC */
    0x00000000,     /* TTRMC */
    0x00200000,     /* TTOCF (EGTF) */
    0x00000000,     /* TTMLM */
    0x00000000,     /* TURCF */
    0x00000000,     /* TTOCN */
    0x00000000,     /* TTGTP */
    0x00000000,     /* TTTMK */
    0x00000000,     /* TTIR */
    0x00000000,     /* TTIE */
    0x00000000,     /* TTILS */
    0x00008000,     /* TTOST (GLS) */
    0x00000000,     /* TURNA */
    0x00000000,     /* TTLGT */
    0x00000000,     /* TTCTC */
    0x00000000,     /* TTCPT */
    0x00000000,     /* TTCSM */
    0x00000000,     /* (0x144 gap, reserved) */
};
#define A_TTTS_RST 0x00000003  /* TTTS reset value */

/* CCCR */
#define F_CCCR_INIT  BIT(0)
#define F_CCCR_CCE   BIT(1)
#define F_CCCR_ASM   BIT(2)
#define F_CCCR_CSA   BIT(3)
#define F_CCCR_CSR   BIT(4)
#define F_CCCR_MON   BIT(5)
#define F_CCCR_DAR   BIT(6)
#define F_CCCR_TEST  BIT(7)
#define F_CCCR_FDOE  BIT(8)
#define F_CCCR_BRSE  BIT(9)
#define F_CCCR_PXHD  BIT(12)
#define F_CCCR_EFBI  BIT(13)
#define F_CCCR_TXP   BIT(14)
#define F_CCCR_NISO  BIT(15)
/* CSA is internal (clock-stop acknowledge follows CSR); INIT=0 clears CCE. */
#define M_CCCR_WR    (F_CCCR_INIT | F_CCCR_CCE | F_CCCR_ASM | F_CCCR_CSR | \
                      F_CCCR_MON | F_CCCR_DAR | F_CCCR_TEST | F_CCCR_FDOE | \
                      F_CCCR_BRSE | F_CCCR_PXHD | F_CCCR_EFBI | \
                      F_CCCR_TXP | F_CCCR_NISO)
#define M_CCCR_RD    (M_CCCR_WR | F_CCCR_CSA)

/* IR / IE share the bit positions; ILS uses the same layout. */
#define F_IR_RF0N   BIT(0)
#define F_IR_RF0W   BIT(1)
#define F_IR_RF0F   BIT(2)
#define F_IR_RF0L   BIT(3)
#define F_IR_RF1N   BIT(4)
#define F_IR_RF1W   BIT(5)
#define F_IR_RF1F   BIT(6)
#define F_IR_RF1L   BIT(7)
#define F_IR_HPM    BIT(8)
#define F_IR_TC     BIT(9)
#define F_IR_TCF    BIT(10)
#define F_IR_TFE    BIT(11)
#define F_IR_TEFN   BIT(12)
#define F_IR_TEFW   BIT(13)
#define F_IR_TEFF   BIT(14)
#define F_IR_TEFL   BIT(15)
#define F_IR_TSW    BIT(16)
#define F_IR_MRAF   BIT(17)
#define F_IR_TOO    BIT(18)
#define F_IR_DRX    BIT(19)
#define F_IR_ELO    BIT(22)
#define F_IR_EP     BIT(23)
#define F_IR_EW     BIT(24)
#define F_IR_BO     BIT(25)
#define F_IR_WDI    BIT(26)
#define F_IR_PEA    BIT(27)
#define F_IR_PED    BIT(28)
#define F_IR_ARA    BIT(29)
#define M_IR_ALL    0x3F3FFFFF
#define M_IE_ALL    M_IR_ALL
#define M_ILS_ALL   M_IR_ALL
#define M_ILE_ALL   0x3

/* filter element store/forward actions (SFEC / EFEC) */
#define FE_NONE        0x0
#define FE_ST_FIFO0    0x1
#define FE_ST_FIFO1    0x2
#define FE_ST_BUF      0x3
#define FE_REJECT      0x4
#define FE_HPM_ONLY    0x5
#define FE_HPM_FIFO0   0x6
#define FE_HPM_FIFO1   0x7

/* Rx/Tx element word 0..1 flags (Bosch M_CAN message element layout) */
#define EL_TX_EF     BIT(31)      /* extended frame */
#define EL_TX_BRS    BIT(30)
#define EL_TX_FDF    BIT(29)
#define EL_TX_ID_M   0x1FFFFFFF
#define EL_XTD       BIT(30)      /* Rx element: extended identifier */
#define EL_RTR       BIT(29)
#define EL_RX_FDF    BIT(28)
#define EL_RX_BRS    BIT(27)
#define EL_RX_ESI    BIT(29)

/* read masks for the plain stored registers */
#define M_DBTP   0x0087FFFF
#define M_TSCC   0x000F0003
#define M_TOCC   0xFFFF0003
#define M_TDCR   0x00007F7F
#define M_SIDFC  0x00FFFFFC
#define M_XIDFC  0x00FFFFFC
#define M_XIDAM  0x1FFFFFFF
#define M_RXFxC  0x7F7FFFFC
#define M_RXBC   0x003FFFFC
#define M_RXESC  0x07070777
#define M_TXBC   0xBFFFFFFC
#define M_TXESC  0x00007777
#define M_TXEFC  0x7F7FFFFC
#define M_TXBTIE 0xFFFFFFFF
#define M_TXBCIE 0xFFFFFFFF

/* Tx buffer index field masks (EFBM / TFQM at 31, sizes, TBSA) */
#define TXBC_TFQS(s)  MIN((uint32_t)((s)->txbc >> 24) & 0x3F, 32u)
#define TXBC_NDTB(s)  MIN((uint32_t)((s)->txbc >> 16) & 0x3F, 32u)

/* ------------------------------------------------------------------ */
/* small helpers                                                       */
/* ------------------------------------------------------------------ */

static const unsigned fdcan_dlc_len[16] = {
    0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64
};

static unsigned fdcan_len2dlc(unsigned len)
{
    if (len <= 8) {
        return len;
    }
    if (len <= 12) {
        return 9;
    }
    if (len <= 16) {
        return 10;
    }
    if (len <= 20) {
        return 11;
    }
    if (len <= 24) {
        return 12;
    }
    if (len <= 32) {
        return 13;
    }
    if (len <= 48) {
        return 14;
    }
    return 15;
}

static bool fdcan_init_mode(const Stm32n6FdcanState *s)
{
    return s->cccr & F_CCCR_INIT;
}

/* config registers: writable while CCCR.CCE && CCCR.INIT (RM 71.5) */
static bool fdcan_cfg_write_ok(const Stm32n6FdcanState *s)
{
    return (s->cccr & (F_CCCR_CCE | F_CCCR_INIT)) ==
           (F_CCCR_CCE | F_CCCR_INIT);
}

/* message RAM word address: only bits 15:2 are evaluated (RM 71.4.3) */
static uint32_t fdcan_word_addr(uint32_t v)
{
    return v & 0xFFFC;
}

/* data words for an element carrying `bytes` payload bytes */
static unsigned fdcan_data_words(unsigned bytes)
{
    return bytes ? ((bytes + 3) / 4) : 1;
}

/* does the timestamp word exist in message elements? (TSS = 01) */
static bool fdcan_ts_on(const Stm32n6FdcanState *s)
{
    return (s->tscc & 0x3) == 1;
}

/* Tx/Rx buffer (or FIFO) element size in words (RM figure 961) */
static unsigned fdcan_buf_words(const Stm32n6FdcanState *s, unsigned bytes,
                                uint32_t dbits)
{
    return 3 + fdcan_data_words(bytes) + (fdcan_ts_on(s) ? 1 : 0) +
           (dbits ? 4 : 0);
}

/* Tx event FIFO element size in words */
static unsigned fdcan_evt_words(const Stm32n6FdcanState *s, bool fd_frame)
{
    return 2 + (fd_frame ? 1 : 0) + (fdcan_ts_on(s) ? 1 : 0) +
           (fd_frame ? 4 : 0);
}

static bool fdcan_ram_ok(const Stm32n6FdcanState *s, uint32_t addr,
                         unsigned words)
{
    return s->ram_words &&
           (uint64_t)addr + (uint64_t)words * 4 <=
           (uint64_t)STM32N6_FDCAN_RAM_WORDS * 4;
}

static void fdcan_set_irq_flag(Stm32n6FdcanState *s, uint32_t flags)
{
    s->ir |= flags & M_IR_ALL;
}

static void fdcan_update_irq(Stm32n6FdcanState *s)
{
    uint32_t active = s->ir & s->ie & M_IE_ALL;

    qemu_set_irq(s->irq[0],
                 (active & ~s->ils) != 0 && (s->ile & BIT(0)));
    qemu_set_irq(s->irq[1],
                 (active & s->ils) != 0 && (s->ile & BIT(1)));
}

/* ------------------------------------------------------------------ */
/* timestamp / timeout counters (QEMU_CLOCK_VIRTUAL)                    */
/* ------------------------------------------------------------------ */

/* nominal bit time * timestamp prescaler, in ns; 0 = no time base */
static int64_t fdcan_bit_time_ns(const Stm32n6FdcanState *s)
{
    uint64_t nbrp, seg1, seg2, tcp;

    if (s->ker_clk_hz == 0) {
        return 0;
    }
    nbrp = ((s->nbtp >> 16) & 0x1FF) + 1;
    seg1 = ((s->nbtp >> 8) & 0xFF) + 1;
    seg2 = (s->nbtp & 0x7F) + 1;
    tcp = ((s->tscc >> 16) & 0xF) + 1;
    return (int64_t)(nbrp * (seg1 + seg2 + 1) * tcp * 1000000000ULL /
                     s->ker_clk_hz);
}

static void fdcan_arm_timestamp(Stm32n6FdcanState *s)
{
    int64_t period;

    if (!fdcan_ts_on(s) || s->ker_clk_hz == 0) {
        timer_del(s->ts_timer);
        return;
    }
    period = fdcan_bit_time_ns(s);
    if (period <= 0) {
        timer_del(s->ts_timer);
        return;
    }
    timer_mod(s->ts_timer,
              qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + MAX(period, 1));
}

static void fdcan_ts_tick(void *opaque)
{
    Stm32n6FdcanState *s = opaque;
    bool was_nonzero = s->tsc != 0;

    if (!fdcan_ts_on(s) || s->ker_clk_hz == 0) {
        timer_del(s->ts_timer);
        return;
    }
    s->tsc = (uint16_t)(s->tsc + 1);
    if (s->tsc == 0 && was_nonzero) {
        /* wrap: non-0 -> 0 not caused by a write (RM 71.5.9) */
        fdcan_set_irq_flag(s, F_IR_TSW);
        fdcan_update_irq(s);
    }
    fdcan_arm_timestamp(s);
}

static uint16_t fdcan_tocc_top(const Stm32n6FdcanState *s)
{
    return (uint16_t)(s->tocc >> 16);
}

static void fdcan_arm_timeout(Stm32n6FdcanState *s)
{
    int64_t period;

    if (!(s->tocc & BIT(0)) || (s->tocv & 0xFFFF) == 0) {
        timer_del(s->to_timer);
        return;
    }
    period = fdcan_bit_time_ns(s);
    if (period <= 0) {
        timer_del(s->to_timer);
        return;
    }
    timer_mod(s->to_timer,
              qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + MAX(period, 1));
}

static void fdcan_timeout_reload(Stm32n6FdcanState *s)
{
    if (!(s->tocc & BIT(0))) {
        return;
    }
    s->tocv = fdcan_tocc_top(s);
    fdcan_arm_timeout(s);
}

static void fdcan_to_tick(void *opaque)
{
    Stm32n6FdcanState *s = opaque;

    if (!(s->tocc & BIT(0)) || (s->tocv & 0xFFFF) == 0) {
        timer_del(s->to_timer);
        return;
    }
    s->tocv = (s->tocv - 1) & 0xFFFF;
    if ((s->tocv & 0xFFFF) == 0) {
        fdcan_set_irq_flag(s, F_IR_TOO);
        fdcan_update_irq(s);
        if (((s->tocc >> 1) & 0x3) == 0) {
            /* continuous operation keeps restarting (RM 71.4 timeout) */
            s->tocv = fdcan_tocc_top(s);
        } else {
            /* FIFO-controlled: stopped until reloaded by the FIFO */
            timer_del(s->to_timer);
            return;
        }
    }
    fdcan_arm_timeout(s);
}

/* ------------------------------------------------------------------ */
/* Tx event FIFO                                                       */
/* ------------------------------------------------------------------ */

static unsigned fdcan_ef_size(const Stm32n6FdcanState *s)
{
    return MIN((s->txefc >> 16) & 0x3F, 32u);
}

static void fdcan_event_ack(Stm32n6FdcanState *s, uint32_t gi)
{
    unsigned efs = fdcan_ef_size(s);

    if (efs == 0 || gi >= efs) {
        return;
    }
    s->evt_get = (uint8_t)gi;
    s->evt_fill = (uint8_t)((s->evt_put + efs - gi) % efs);
    if (s->evt_fill < efs) {
        s->tx_ef_full = false;
    }
    if (s->evt_fill != 0) {
        s->tx_ef_lost = false;
    }
    if (((s->tocc >> 1) & 0x3) == 1) {
        fdcan_timeout_reload(s);
    }
    fdcan_update_irq(s);
}

/* record one successful transmission in the Tx event FIFO (RM 71.4) */
static void fdcan_event_put(Stm32n6FdcanState *s, bool ext, bool brs,
                            bool fdf)
{
    unsigned esz = fdcan_evt_words(s, fdf);
    unsigned efs = fdcan_ef_size(s);
    uint32_t efsa = fdcan_word_addr(s->txefc);
    uint32_t wm = (s->txefc >> 24) & 0x7F;
    uint32_t fmt;

    if (efs == 0) {
        /* write attempt to a Tx event FIFO of size 0 */
        s->tx_ef_lost = true;
        fdcan_set_irq_flag(s, F_IR_TEFL);
        fdcan_update_irq(s);
        return;
    }
    if (s->evt_fill >= efs) {
        /* full: oldest element is replaced */
        s->evt_get = (uint8_t)((s->evt_get + 1) % efs);
        s->evt_fill--;
        fdcan_set_irq_flag(s, F_IR_TEFF);
    }
    fmt = (ext ? EL_TX_EF : 0) | (brs ? EL_TX_BRS : 0) | (fdf ? EL_TX_FDF : 0);
    if (fdcan_ram_ok(s, efsa + s->evt_put * 4 * esz, esz)) {
        uint32_t *w = s->ram_words + (efsa >> 2) + s->evt_put * esz;

        w[0] = fmt | (s->tsc & 0x1F);        /* ETS[4:0] */
        w[1] = s->tsc;                       /* EFTS */
        if (fdf) {
            w[2] = s->tsc;                   /* BTS */
        }
    } else {
        fdcan_set_irq_flag(s, F_IR_MRAF);
    }
    s->evt_put = (uint8_t)((s->evt_put + 1) % efs);
    s->evt_fill++;
    if (s->evt_fill >= efs) {
        s->tx_ef_full = true;
        fdcan_set_irq_flag(s, F_IR_TEFF);
    }
    fdcan_set_irq_flag(s, F_IR_TEFN);
    if (wm != 0 && s->evt_fill >= wm) {
        fdcan_set_irq_flag(s, F_IR_TEFW);
    }
    if (((s->tocc >> 1) & 0x3) == 1) {
        fdcan_timeout_reload(s);
    }
    fdcan_update_irq(s);
}

/* ------------------------------------------------------------------ */
/* Tx path: documented Tx FIFO/queue put (TXBAR) / get (instant TX)     */
/* ------------------------------------------------------------------ */

static uint32_t fdcan_tx_index_mask(const Stm32n6FdcanState *s)
{
    uint32_t total = TXBC_NDTB(s) + TXBC_TFQS(s);

    if (total == 0) {
        return 0;
    }
    return total >= 32 ? 0xFFFFFFFFu : ((1u << total) - 1);
}

static void fdcan_tx_process(Stm32n6FdcanState *s)
{
    unsigned esf = (s->txesc >> 24) & 0x3F;
    unsigned esf_bytes = fdcan_dlc_len[esf & 0xF];
    unsigned esz = fdcan_buf_words(s, esf_bytes, esf & 0x30);
    unsigned nfifo = TXBC_TFQS(s);
    uint32_t tbsa = fdcan_word_addr(s->txbc);
    unsigned guard = 64;

    if (fdcan_init_mode(s) || !s->ram_words) {
        return;
    }

    while (s->txbrp && guard--) {
        unsigned buf;
        uint32_t w0;

        if (nfifo == 0) {
            /* dedicated buffers: lowest pending index */
            buf = ctz32(s->txbrp);
        } else {
            buf = s->tx_get;
        }
        if (!(s->txbrp & BIT(buf))) {
            break;
        }
        s->txbrp &= ~BIT(buf);

        if (fdcan_ram_ok(s, tbsa + buf * 4 * esz, esz)) {
            const uint32_t *w = s->ram_words + (tbsa >> 2) + buf * esz;

            w0 = w[0];
            fdcan_event_put(s, (w0 & EL_TX_EF) != 0,
                            (w0 & EL_TX_BRS) != 0,
                            (w0 & EL_TX_FDF) != 0);
        } else {
            /* Tx handler could not read the message RAM: MRAF + ASM */
            fdcan_set_irq_flag(s, F_IR_MRAF);
            s->cccr |= F_CCCR_ASM;
        }
        s->txbto |= BIT(buf);
        fdcan_set_irq_flag(s, F_IR_TC);

        if (nfifo != 0) {
            s->tx_get = (uint8_t)((s->tx_get + 1) % nfifo);
            if (s->tx_get == s->tx_put) {
                fdcan_set_irq_flag(s, F_IR_TFE);
            }
        }
    }
    fdcan_update_irq(s);
}

static void fdcan_tx_cancel(Stm32n6FdcanState *s, uint32_t req)
{
    bool qmode = (s->txbc & BIT(31)) != 0;
    unsigned nfifo = TXBC_TFQS(s);
    uint32_t canc = 0;

    req &= fdcan_tx_index_mask(s);
    if (!req) {
        return;
    }
    if (nfifo != 0 && !qmode) {
        /* FIFO mode: the oldest pending entry and everything behind it
         * leave the FIFO (Bosch M_CAN cancellation semantics).
         */
        if (s->txbrp) {
            uint32_t oldest = ctz32(s->txbrp);
            uint32_t mask = oldest >= 32 ? 0 : (0xFFFFFFFFu << oldest);

            canc = s->txbrp & mask;
            s->txbrp &= ~canc;
            s->tx_get = s->tx_put;
        }
    } else {
        canc = s->txbrp & req;
        s->txbrp &= ~canc;
        if (nfifo != 0 && qmode) {
            while (s->tx_get != s->tx_put && !(s->txbrp & BIT(s->tx_get))) {
                s->tx_get = (uint8_t)((s->tx_get + 1) % nfifo);
            }
        }
    }
    if (canc) {
        s->txbcf |= canc;
        fdcan_set_irq_flag(s, F_IR_TCF);
        if (s->txbrp == 0) {
            fdcan_set_irq_flag(s, F_IR_TFE);
        }
    }
    fdcan_update_irq(s);
}

/* ------------------------------------------------------------------ */
/* Rx path                                                             */
/* ------------------------------------------------------------------ */

static unsigned fdcan_rx_size(const Stm32n6FdcanState *s, int fifo)
{
    return (fifo ? (s->rxf1c >> 16) : (s->rxf0c >> 16)) & 0x7F;
}

/* Rx FIFO acknowledge: the documented get operation (RM 71.5.28) */
static void fdcan_rx_ack(Stm32n6FdcanState *s, int fifo, uint32_t gi)
{
    unsigned size = fdcan_rx_size(s, fifo);

    if (size == 0 || gi >= size) {
        return;
    }
    s->rx_get[fifo] = (uint8_t)gi;
    if (gi == s->rx_put[fifo]) {
        s->rx_fill[fifo] = 0;
        s->rx_full[fifo] = false;
        s->rx_lost[fifo] = false;
    } else {
        s->rx_fill[fifo] = (uint8_t)((s->rx_put[fifo] + size - gi) % size);
        if (s->rx_fill[fifo] != size) {
            s->rx_full[fifo] = false;
        }
        if (s->rx_fill[fifo] != 0) {
            s->rx_lost[fifo] = false;
        }
    }
    if (((s->tocc >> 1) & 0x3) == (fifo ? 3u : 2u) && s->rx_fill[fifo] == 0) {
        fdcan_timeout_reload(s);
    }
    fdcan_update_irq(s);
}

/* store one received element into a Rx FIFO slot or dedicated Rx buffer */
static void fdcan_rx_store(Stm32n6FdcanState *s, int fifo, unsigned bidx,
                           bool ext, bool rtr, bool fdf, bool brs, bool esi,
                           uint32_t id, unsigned dlc, const uint8_t *data,
                           unsigned len)
{
    uint32_t addr, *w;
    unsigned esz, dwords, i;
    bool was_empty;

    if (fifo >= 0) {
        unsigned size = fdcan_rx_size(s, fifo);
        unsigned fds = fifo ? ((s->rxesc >> 4) & 0x7) : (s->rxesc & 0x7);

        was_empty = s->rx_fill[fifo] == 0;
        esz = fdcan_buf_words(s, fdcan_dlc_len[MIN(fds, 7u)], 0);
        if (size == 0) {
            s->rx_lost[fifo] = true;
            fdcan_set_irq_flag(s, fifo ? F_IR_RF1L : F_IR_RF0L);
            fdcan_update_irq(s);
            return;
        }
        addr = fdcan_word_addr(fifo ? s->rxf1c : s->rxf0c) +
               s->rx_put[fifo] * 4 * esz;
        if (s->rx_fill[fifo] >= size) {
            bool f0om = fifo == 0 && (s->rxf0c & BIT(31));

            if (!f0om) {
                s->rx_lost[fifo] = true;
                fdcan_set_irq_flag(s, fifo ? F_IR_RF1L : F_IR_RF0L);
                fdcan_update_irq(s);
                return;
            }
            /* overwrite mode: oldest element is replaced */
            s->rx_get[fifo] = (uint8_t)((s->rx_get[fifo] + 1) % size);
            s->rx_fill[fifo]--;
            s->rx_full[fifo] = false;
        }
    } else {
        unsigned rbs = (s->rxbc >> 16) & 0x3F;
        unsigned rbds = (s->rxesc >> 24) & 0x7;

        if (rbs == 0 || bidx >= rbs) {
            fdcan_set_irq_flag(s, F_IR_MRAF);
            fdcan_update_irq(s);
            return;
        }
        was_empty = false;
        esz = fdcan_buf_words(s, fdcan_dlc_len[MIN(rbds, 7u)], 0);
        addr = fdcan_word_addr(s->rxbc) + bidx * 4 * esz;
    }

    if (!fdcan_ram_ok(s, addr, esz)) {
        fdcan_set_irq_flag(s, F_IR_MRAF);
        fdcan_update_irq(s);
        return;
    }
    w = s->ram_words + (addr >> 2);

    len = MIN(len, 64u);
    dwords = fdcan_data_words(len);
    w[0] = (rtr ? EL_RTR : 0) | (fdf ? EL_RX_FDF : 0) |
           (brs ? EL_RX_BRS : 0) | (esi ? EL_RX_ESI : 0) | (dlc & 0xF);
    w[1] = ext ? ((id & EL_TX_ID_M) << 3) : ((id & 0x7FF) << 21);
    if (fdcan_ts_on(s)) {
        w[2] = s->tsc;
    }
    for (i = 0; i < dwords; i++) {
        unsigned off = (fdcan_ts_on(s) ? 3 : 2) + i;
        unsigned j;
        uint32_t v = 0;

        for (j = 0; j < 4; j++) {
            unsigned k = i * 4 + j;
            if (k < len && data) {
                v |= (uint32_t)data[k] << (8 * j);
            }
        }
        if (off < esz) {
            w[off] = v;
        }
    }

    if (fifo >= 0) {
        unsigned size = fdcan_rx_size(s, fifo);
        uint32_t cfg = fifo ? s->rxf1c : s->rxf0c;
        uint32_t wm = (cfg >> 24) & 0x7F;

        s->rx_put[fifo] = (uint8_t)((s->rx_put[fifo] + 1) % size);
        s->rx_fill[fifo]++;
        if (s->rx_fill[fifo] >= size) {
            s->rx_full[fifo] = true;
            fdcan_set_irq_flag(s, fifo ? F_IR_RF1F : F_IR_RF0F);
        }
        fdcan_set_irq_flag(s, fifo ? F_IR_RF1N : F_IR_RF0N);
        if (wm != 0 && s->rx_fill[fifo] >= wm) {
            fdcan_set_irq_flag(s, fifo ? F_IR_RF1W : F_IR_RF0W);
        }
        if (((s->tocc >> 1) & 0x3) == (fifo ? 3u : 2u) && was_empty) {
            fdcan_timeout_reload(s);
        }
    } else {
        s->ndat[bidx / 32] |= BIT(bidx % 32);
        fdcan_set_irq_flag(s, F_IR_DRX);
    }
    fdcan_update_irq(s);
}

/* decode one standard/extended filter element */
typedef struct {
    uint32_t sfec;
    uint32_t ftf;
    uint32_t id1;
    uint32_t id2;
    uint32_t bidx;
} FdcanFilterEl;

/*
 * Decode one filter element. Standard elements: SFEC[2:0], SFEC2[6:4],
 * SFID1[28:18], SFID2[15:7], SFT[31:30]; extended: EFEC[3:0], EFID1
 * [28:3], EFID2[28:0], EFT[31:30]. SFEC2 is only honoured as 0b100
 * (set HPM flag) when SFEC is 0; other SFEC2 values keep the element
 * disabled (documented simplification).
 */
static void fdcan_filter_get(uint32_t e, bool ext, FdcanFilterEl *el)
{
    if (!ext) {
        el->sfec = e & 0x7;
        if (el->sfec == FE_NONE && ((e >> 4) & 0x7) == FE_HPM_ONLY) {
            el->sfec = FE_HPM_ONLY;
        }
        el->ftf = (e >> 30) & 0x3;
        el->id1 = (e >> 18) & 0x7FF;
        el->id2 = (e >> 7) & 0x7FF;
        el->bidx = e & 0x7F;
    } else {
        el->sfec = e & 0xF;
        el->ftf = (e >> 30) & 0x3;
        el->id1 = (e >> 3) & 0x1FFFFFFF;
        el->id2 = e & 0x1FFFFFFF;
        el->bidx = (e >> 8) & 0x3F;
    }
}

static bool fdcan_filter_match(const FdcanFilterEl *el, uint32_t id)
{
    uint32_t a = MIN(el->id1, el->id2);
    uint32_t b = MAX(el->id1, el->id2);

    switch (el->ftf) {
    case 0:
        return id == el->id1;
    case 1:
    case 2:
        return id == el->id1 || id == el->id2;
    default:
        return id >= a && id <= b;
    }
}

void stm32n6_fdcan_inject_frame(Stm32n6FdcanState *s,
                                const Stm32n6FdcanFrame *f)
{
    unsigned len = MIN(f->data_len, 64u);
    unsigned dlc = fdcan_len2dlc(len);
    uint32_t flsa = fdcan_word_addr(s->sidfc);
    uint32_t flesa = fdcan_word_addr(s->xidfc);
    unsigned list_len = f->ext ? (s->xidfc >> 16) & 0xFF
                               : (s->sidfc >> 16) & 0xFF;
    unsigned n = f->ext ? MIN(list_len, 64u) : MIN(list_len, 128u);
    uint32_t base = f->ext ? flesa : flsa;
    unsigned i;
    FdcanFilterEl el;
    bool matched = false;

    if (fdcan_init_mode(s) || !s->ram_words) {
        return;
    }
    if (f->rtr && (s->gfc & (f->ext ? BIT(0) : BIT(1)))) {
        return;
    }

    el.sfec = FE_NONE;
    el.bidx = 0;
    for (i = 0; i < n; i++) {
        uint32_t e = 0;
        uint32_t id = f->id;

        if (fdcan_ram_ok(s, base + i * 4, 1)) {
            e = s->ram_words[(base >> 2) + i];
        }
        fdcan_filter_get(e, f->ext, &el);
        if (el.sfec == FE_NONE) {
            continue;
        }
        if (f->ext && el.ftf != 3) {
            el.id1 &= s->xidam & 0x1FFFFFFF;
            el.id2 &= s->xidam & 0x1FFFFFFF;
            if (el.ftf == 0) {
                id &= s->xidam & 0x1FFFFFFF;
            }
        }
        if (!fdcan_filter_match(&el, id)) {
            continue;
        }
        matched = true;
        break;
    }

    if (!matched) {
        unsigned an = f->ext ? ((s->gfc >> 2) & 0x3) : ((s->gfc >> 4) & 0x3);

        el.sfec = an == 0 ? FE_ST_FIFO0 :
                  an == 1 ? FE_ST_FIFO1 :
                  an == 2 ? FE_ST_BUF : FE_REJECT;
        el.bidx = 0;
        if (el.sfec == FE_REJECT) {
            return;
        }
    }

    if (el.sfec == FE_REJECT) {
        return;
    }
    if (el.sfec >= FE_HPM_ONLY) {
        /* HPMS reports the matching filter element and the storage
         * indicator; SFEC2-driven pure-HPM elements only raise the flag.
         */
        uint32_t msi = el.sfec == FE_HPM_FIFO0 ? 1 :
                       el.sfec == FE_HPM_FIFO1 ? 2 : 0;
        uint32_t bidx = (el.sfec == FE_ST_BUF || el.sfec == FE_HPM_ONLY)
                        ? (el.bidx & 0x3F)
                        : (el.sfec == FE_HPM_FIFO0
                           ? (uint32_t)(s->rx_put[0] & 0x3F)
                           : (uint32_t)(s->rx_put[1] & 0x3F));

        s->hpms = (f->ext ? BIT(15) : 0) | ((bidx & 0x3F) << 8) |
                  ((msi & 0x3) << 6);
        fdcan_set_irq_flag(s, F_IR_HPM);
        fdcan_update_irq(s);
    }

    switch (el.sfec) {
    case FE_ST_FIFO0:
    case FE_HPM_FIFO0:
        fdcan_rx_store(s, 0, 0, f->ext, f->rtr, f->fdf, f->brs, f->esi,
                       f->id, dlc, f->data, len);
        break;
    case FE_ST_FIFO1:
    case FE_HPM_FIFO1:
        fdcan_rx_store(s, 1, 0, f->ext, f->rtr, f->fdf, f->brs, f->esi,
                       f->id, dlc, f->data, len);
        break;
    case FE_ST_BUF:
        fdcan_rx_store(s, -1, el.bidx, f->ext, f->rtr, f->fdf, f->brs,
                       f->esi, f->id, dlc, f->data, len);
        break;
    default:
        break;
    }
}

/* ------------------------------------------------------------------ */
/* status register computation                                         */
/* ------------------------------------------------------------------ */

static uint32_t fdcan_rxfxs(const Stm32n6FdcanState *s, int fifo)
{
    unsigned size = fdcan_rx_size(s, fifo);
    uint32_t v = 0;

    v |= (s->rx_lost[fifo] ? 1u : 0u) << 25;
    v |= (s->rx_full[fifo] ? 1u : 0u) << 24;
    v |= (uint32_t)(s->rx_fill[fifo] & 0xFF) << 16;
    v |= (size ? (uint32_t)(s->rx_put[fifo] % size) : 0) << 8;
    v |= (size && s->rx_fill[fifo] ? (uint32_t)(s->rx_get[fifo] % size) : 0);
    return v;
}

static uint32_t fdcan_txfqs(const Stm32n6FdcanState *s)
{
    unsigned nfifo = TXBC_TFQS(s);
    unsigned nded = TXBC_NDTB(s);
    unsigned fill = 0;
    uint32_t v;
    unsigned i;

    /* TFFL counts the Tx FIFO/queue portion only (RM 71.5.35) */
    if (nfifo != 0) {
        for (i = nded; i < nded + nfifo && i < 32; i++) {
            if (s->txbrp & BIT(i)) {
                fill++;
            }
        }
    }
    v = (s->txbc & BIT(31)) |                    /* TFQM */
        ((s->txbc >> 24 & 0x3F) << 24) |         /* TFQS */
        ((s->txbc >> 16 & 0x3F) << 16) |         /* NDTB */
        (s->txbc & 0xFFFC);                      /* TBSA */
    v |= (nfifo != 0 && fill >= nfifo) ? BIT(21) : 0;   /* TFQF */
    v |= (uint32_t)(nfifo ? s->tx_put % nfifo : 0) << 16; /* TFQPI */
    v |= (uint32_t)(nfifo ? s->tx_get % nfifo : 0) << 8;  /* TFGI */
    v |= fill & 0x3F;                                     /* TFFL */
    return v;
}

static uint32_t fdcan_txefs(const Stm32n6FdcanState *s)
{
    unsigned efs = fdcan_ef_size(s);
    uint32_t v;

    v = (s->txefc & (BIT(31) | 0x7F000000 | 0x007F0000 | 0xFFFC));
    v |= (s->tx_ef_lost ? 1u : 0u) << 25;
    v |= (s->tx_ef_full ? 1u : 0u) << 24;
    v |= (uint32_t)(s->evt_fill & 0x3F) << 16;
    v |= (efs ? (uint32_t)(s->evt_put % efs) : 0) << 8;
    v |= (efs && s->evt_fill ? (uint32_t)(s->evt_get % efs) : 0);
    return v;
}

/* ------------------------------------------------------------------ */
/* MMIO                                                                */
/* ------------------------------------------------------------------ */

static bool fdcan_is_tt_offset(hwaddr addr)
{
    return addr >= A_TT_FIRST && addr <= A_TT_LAST;
}

static uint64_t stm32n6_fdcan_read(void *opaque, hwaddr addr,
                                   unsigned size)
{
    Stm32n6FdcanState *s = opaque;

    switch (addr) {
    case A_CREL:
        return R_CREL_VAL;
    case A_ENDN:
        return R_ENDN_VAL;
    case A_DBTP:
        return s->dbtp & M_DBTP;
    case A_TEST:
        return s->test;
    case A_RWD:
        return s->rwd;                       /* WDV tracks WDC: no watchdog */
    case A_CCCR:
        return s->cccr & M_CCCR_RD;
    case A_NBTP:
        return s->nbtp;
    case A_TSCC:
        return s->tscc & M_TSCC;
    case A_TSCV:
        if ((s->tscc & 0x3) == 0 || (s->tscc & 0x3) == 3) {
            return 0;
        }
        /* TSS = 10 selects the external (TIM3) timestamp: TIM3 is not
         * wired here, TSCV then reads back the last written value.
         */
        return ((s->tscc & 0x3) == 2) ? (s->tscv & 0xFFFF) : s->tsc;
    case A_TOCC:
        return s->tocc & M_TOCC;
    case A_TOCV:
        return s->tocv & 0xFFFF;
    case A_ECR:
   	{
            uint32_t v = ((uint32_t)s->ecr_cel << 16) & 0x00FF0000;

            s->ecr_cel = 0;                  /* CEL resets on read */
            return v;
        }
    case A_PSR:
        /*
         * No bus model: ACT is idle (or 0 while initializing); every read
         * outside INIT sets LEC/DLEC to "no change" (7) and clears the
         * receive-capture flags (they are never set: nothing is received
         * on a network we do not model, only filtered injections land in
         * the Rx FIFO/buffers and REDL is defined for bus reception).
         */
        if (fdcan_init_mode(s)) {
            return 0x00000007;
        }
        return BIT(3) | 0x7 | 0x700;         /* ACT=Idle, LEC=DLEC=7 */
    case A_TDCR:
        return s->tdcr & M_TDCR;
    case A_IR:
        return s->ir & M_IR_ALL;
    case A_IE:
        return s->ie & M_IE_ALL;
    case A_ILS:
        return s->ils & M_ILS_ALL;
    case A_ILE:
        return s->ile & M_ILE_ALL;
    case A_GFC:
        return s->gfc;
    case A_SIDFC:
        return s->sidfc & M_SIDFC;
    case A_XIDFC:
        return s->xidfc & M_XIDFC;
    case A_XIDAM:
        return s->xidam & M_XIDAM;
    case A_HPMS:
        return s->hpms;
    case A_NDAT1:
        return s->ndat[0];
    case A_NDAT2:
        return s->ndat[1];
    case A_RXF0C:
        return s->rxf0c & M_RXFxC;
    case A_RXF0S:
        return fdcan_rxfxs(s, 0);
    case A_RXF0A:
        return 0;                            /* WO */
    case A_RXBC:
        return s->rxbc & M_RXBC;
    case A_RXF1C:
        return s->rxf1c & M_RXFxC;
    case A_RXF1S:
        return fdcan_rxfxs(s, 1);
    case A_RXF1A:
        return 0;
    case A_RXESC:
        return s->rxesc & M_RXESC;
    case A_TXBC:
        return s->txbc & M_TXBC;
    case A_TXFQS:
        return fdcan_txfqs(s);
    case A_TXESC:
        return s->txesc & M_TXESC;
    case A_TXBRP:
        return s->txbrp;
    case A_TXBAR:
        return 0;                            /* WO */
    case A_TXBCR:
        return 0;                            /* WO, self-clearing */
    case A_TXBTO:
        return s->txbto;
    case A_TXBCF:
        return s->txbcf;
    case A_TXBTIE:
        return s->txbtie;
    case A_TXBCIE:
        return s->txbcie;
    case A_TXEFC:
        return s->txefc & M_TXEFC;
    case A_TXEFS:
        return fdcan_txefs(s);
    case A_TXEFA:
        return 0;
    default:
        break;
    }
    if (s->instance == 1 && fdcan_is_tt_offset(addr)) {
        return s->tt[(addr - A_TT_FIRST) / 4];
    }
    if (s->instance == 1 && addr == A_TTTS) {
        return s->ttts;
    }
    qemu_log_mask(LOG_GUEST_ERROR,
                  "stm32n6_fdcan: bad read offset 0x%" HWADDR_PRIx "\n",
                  addr);
    fdcan_set_irq_flag(s, F_IR_ARA);
    fdcan_update_irq(s);
    return 0;
}

static void stm32n6_fdcan_write(void *opaque, hwaddr addr, uint64_t value,
                                unsigned size)
{
    Stm32n6FdcanState *s = opaque;
    uint32_t v = (uint32_t)value;

    switch (addr) {
    case A_CREL:
    case A_ENDN:
        return;                              /* RO */
    case A_DBTP:
        if (fdcan_cfg_write_ok(s)) {
            s->dbtp = v;
        }
        return;
    case A_TEST:
        if (s->cccr & F_CCCR_TEST) {
            s->test = v;
        } else {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "stm32n6_fdcan: TEST write without CCCR.TEST\n");
        }
        return;
    case A_RWD:
        s->rwd = v;
        return;
    case A_CCCR:
   	{
            bool was_init = fdcan_init_mode(s);
            bool now_init = (v & F_CCCR_INIT) != 0;

            s->cccr = (s->cccr & ~M_CCCR_WR) | (v & M_CCCR_WR);
            if (was_init && !now_init) {
                s->cccr &= ~F_CCCR_CCE;      /* INIT=0 clears CCE */
            }
            /* clock stop request is acknowledged instantly (no bus) */
            if (s->cccr & F_CCCR_CSR) {
                s->cccr |= F_CCCR_CSA;
            } else {
                s->cccr &= ~F_CCCR_CSA;
            }
            if (!(s->cccr & F_CCCR_TEST)) {
                s->test = 0;                 /* TEST register resets */
            }
            fdcan_arm_timestamp(s);
            fdcan_arm_timeout(s);
            if (!now_init) {
                fdcan_tx_process(s);         /* TX engine runs */
            }
            fdcan_update_irq(s);
            return;
        }
    case A_NBTP:
        if (fdcan_cfg_write_ok(s)) {
            s->nbtp = v;
            fdcan_arm_timestamp(s);
            fdcan_arm_timeout(s);
        }
        return;
    case A_TSCC:
        if (fdcan_cfg_write_ok(s)) {
            s->tscc = v;
            fdcan_arm_timestamp(s);
            fdcan_arm_timeout(s);
        }
        return;
    case A_TSCV:
        if ((s->tscc & 0x3) == 2) {
            s->tscv = v & 0xFFFF;           /* external mode: store only */
        } else {
            s->tsc = (uint16_t)v;
            fdcan_arm_timestamp(s);
        }
        return;
    case A_TOCC:
        /* ETOC is writable any time; TOP/TOS need CCE */
        if (fdcan_cfg_write_ok(s)) {
            s->tocc = v;
        } else {
            s->tocc = (s->tocc & ~1u) | (v & 1u);
        }
        fdcan_arm_timeout(s);
        return;
    case A_TOCV:
        s->tocv = v & 0xFFFF;
        fdcan_arm_timeout(s);
        return;
    case A_ECR:
        return;                              /* RO */
    case A_PSR:
        return;                              /* RO */
    case A_TDCR:
        if (fdcan_cfg_write_ok(s)) {
            s->tdcr = v;
        }
        return;
    case A_IR:
        s->ir &= ~(v & M_IR_ALL);            /* write-1-to-clear */
        fdcan_update_irq(s);
        return;
    case A_IE:
        s->ie = v & M_IE_ALL;
        fdcan_update_irq(s);
        return;
    case A_ILS:
        s->ils = v & M_ILS_ALL;
        fdcan_update_irq(s);
        return;
    case A_ILE:
        s->ile = v & M_ILE_ALL;
        fdcan_update_irq(s);
        return;
    case A_GFC:
        s->gfc = v;
        return;
    case A_SIDFC:
        if (fdcan_cfg_write_ok(s)) {
            s->sidfc = v;
        }
        return;
    case A_XIDFC:
        if (fdcan_cfg_write_ok(s)) {
            s->xidfc = v;
        }
        return;
    case A_XIDAM:
        if (fdcan_cfg_write_ok(s)) {
            s->xidam = v;
        }
        return;
    case A_HPMS:
        return;                              /* RO */
    case A_NDAT1:
        s->ndat[0] &= ~v;                    /* w1c */
        return;
    case A_NDAT2:
        s->ndat[1] &= ~v;
        return;
    case A_RXF0C:
        if (fdcan_cfg_write_ok(s)) {
            s->rxf0c = v;
        }
        return;
    case A_RXF0S:
        return;                              /* RO */
    case A_RXF0A:
        fdcan_rx_ack(s, 0, (v >> 8) & 0x3F);
        return;
    case A_RXBC:
        if (fdcan_cfg_write_ok(s)) {
            s->rxbc = v;
        }
        return;
    case A_RXF1C:
        if (fdcan_cfg_write_ok(s)) {
            s->rxf1c = v;
        }
        return;
    case A_RXF1S:
        return;
    case A_RXF1A:
        fdcan_rx_ack(s, 1, (v >> 8) & 0x3F);
        return;
    case A_RXESC:
        if (fdcan_cfg_write_ok(s)) {
            s->rxesc = v;
        }
        return;
    case A_TXBC:
        if (fdcan_cfg_write_ok(s)) {
            s->txbc = v;
        }
        return;
    case A_TXFQS:
        return;                              /* RO */
    case A_TXESC:
        if (fdcan_cfg_write_ok(s)) {
            s->txesc = v;
        }
        return;
    case A_TXBRP:
        return;                              /* RO */
    case A_TXBAR:
        s->txbrp |= v & fdcan_tx_index_mask(s);
        fdcan_tx_process(s);
        return;
    case A_TXBCR:
        /* cancellation request: acts and self-clears */
        fdcan_tx_cancel(s, v);
        return;
    case A_TXBTO:
        s->txbto &= ~v;                      /* w1c */
        return;
    case A_TXBCF:
        s->txbcf &= ~v;                      /* w1c */
        return;
    case A_TXBTIE:
        s->txbtie = v;
        return;
    case A_TXBCIE:
        s->txbcie = v;
        return;
    case A_TXEFC:
        if (fdcan_cfg_write_ok(s)) {
            s->txefc = v;
        }
        return;
    case A_TXEFS:
        return;                              /* RO */
    case A_TXEFA:
        fdcan_event_ack(s, (v >> 8) & 0x3F);
        return;
    default:
        break;
    }
    if (s->instance == 1 && fdcan_is_tt_offset(addr)) {
        s->tt[(addr - A_TT_FIRST) / 4] = v;
        return;
    }
    if (s->instance == 1 && addr == A_TTTS) {
        s->ttts = v;
        return;
    }
    qemu_log_mask(LOG_GUEST_ERROR,
                  "stm32n6_fdcan: bad write offset 0x%" HWADDR_PRIx "\n",
                  addr);
    fdcan_set_irq_flag(s, F_IR_ARA);
    fdcan_update_irq(s);
}

static const MemoryRegionOps stm32n6_fdcan_ops = {
    .read = stm32n6_fdcan_read,
    .write = stm32n6_fdcan_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
        .unaligned = false,
    },
    .impl = {
        .min_access_size = 4,
        .max_access_size = 4,
        .unaligned = false,
    },
};

/* ------------------------------------------------------------------ */
/* device lifecycle                                                    */
/* ------------------------------------------------------------------ */

MemoryRegion *stm32n6_fdcan_message_ram_region(Stm32n6FdcanState *s)
{
    return s->instance == 1 ? &s->ram : NULL;
}

uint32_t *stm32n6_fdcan_message_ram_ptr(Stm32n6FdcanState *s)
{
    return s->instance == 1 ? s->ram_words : NULL;
}

static void stm32n6_fdcan_reset_hold(Object *obj, ResetType type)
{
    Stm32n6FdcanState *s = STM32N6_FDCAN(obj);
    int i;

    timer_del(s->ts_timer);
    timer_del(s->to_timer);

    s->dbtp = 0x00000A33;
    s->test = 0;
    s->rwd = 0;
    s->cccr = 0x00000001;                    /* INIT */
    s->nbtp = 0x06000A03;
    s->tscc = 0;
    s->tscv = 0;
    s->tocc = 0xFFFF0000;
    s->tocv = 0x0000FFFF;
    s->ecr_cel = 0;
    s->ir = 0;
    s->ie = 0;
    s->ils = 0;
    s->ile = 0;
    s->gfc = 0;
    s->sidfc = 0;
    s->xidfc = 0;
    s->xidam = 0x1FFFFFFF;
    s->hpms = 0;
    s->ndat[0] = s->ndat[1] = 0;
    s->rxf0c = 0;
    s->rxbc = 0;
    s->rxf1c = 0;
    s->rxesc = 0;
    s->txbc = 0;
    s->txesc = 0;
    s->txbrp = 0;
    s->txbto = 0;
    s->txbcf = 0;
    s->txbtie = 0;
    s->txbcie = 0;
    s->txefc = 0;
    s->tx_put = s->tx_get = 0;
    s->evt_put = s->evt_get = s->evt_fill = 0;
    s->tx_ef_full = s->tx_ef_lost = false;
    for (i = 0; i < 2; i++) {
        s->rx_put[i] = s->rx_get[i] = s->rx_fill[i] = 0;
        s->rx_full[i] = s->rx_lost[i] = false;
    }
    s->tsc = 0;
    for (i = 0; i < 18; i++) {
        s->tt[i] = fdcan_tt_reset[i];
    }
    s->ttts = A_TTTS_RST;
}

/*
 * Wire a non-master instance (FDCAN2/3) to the RAM owned by FDCAN1.
 * Call with the FDCAN1 device (instance 1) and the target instance
 * before the target is realized; wiring only, never migrated.
 */
void stm32n6_fdcan_share_message_ram(Stm32n6FdcanState *master,
                                     Stm32n6FdcanState *slave)
{
    if (master->instance != 1 || slave->instance == 1) {
        return;
    }
    slave->ram_words = master->ram_words;
}

static bool fdcan_ram_master_needed(void *opaque, int version_id)
{
    const Stm32n6FdcanState *s = opaque;

    /* only the master migrates the shared message RAM contents */
    return s->instance == 1;
}

static const VMStateDescription vmstate_stm32n6_fdcan = {
    .name = TYPE_STM32N6_FDCAN,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (VMStateField[]) {
        VMSTATE_UINT8(instance, Stm32n6FdcanState),
        VMSTATE_UINT32(ker_clk_hz, Stm32n6FdcanState),
        VMSTATE_UINT32(dbtp, Stm32n6FdcanState),
        VMSTATE_UINT32(test, Stm32n6FdcanState),
        VMSTATE_UINT32(rwd, Stm32n6FdcanState),
        VMSTATE_UINT32(cccr, Stm32n6FdcanState),
        VMSTATE_UINT32(nbtp, Stm32n6FdcanState),
        VMSTATE_UINT32(tscc, Stm32n6FdcanState),
        VMSTATE_UINT32(tscv, Stm32n6FdcanState),
        VMSTATE_UINT32(tdcr, Stm32n6FdcanState),
        VMSTATE_UINT32(tocc, Stm32n6FdcanState),
        VMSTATE_UINT32(tocv, Stm32n6FdcanState),
        VMSTATE_UINT32(ecr_cel, Stm32n6FdcanState),
        VMSTATE_UINT32(ir, Stm32n6FdcanState),
        VMSTATE_UINT32(ie, Stm32n6FdcanState),
        VMSTATE_UINT32(ils, Stm32n6FdcanState),
        VMSTATE_UINT32(ile, Stm32n6FdcanState),
        VMSTATE_UINT32(gfc, Stm32n6FdcanState),
        VMSTATE_UINT32(sidfc, Stm32n6FdcanState),
        VMSTATE_UINT32(xidfc, Stm32n6FdcanState),
        VMSTATE_UINT32(xidam, Stm32n6FdcanState),
        VMSTATE_UINT32(hpms, Stm32n6FdcanState),
        VMSTATE_UINT32_ARRAY(ndat, Stm32n6FdcanState, 2),
        VMSTATE_UINT32(rxf0c, Stm32n6FdcanState),
        VMSTATE_UINT32(rxbc, Stm32n6FdcanState),
        VMSTATE_UINT32(rxf1c, Stm32n6FdcanState),
        VMSTATE_UINT32(rxesc, Stm32n6FdcanState),
        VMSTATE_UINT32(txbc, Stm32n6FdcanState),
        VMSTATE_UINT32(txesc, Stm32n6FdcanState),
        VMSTATE_UINT32(txbrp, Stm32n6FdcanState),
        VMSTATE_UINT32(txbto, Stm32n6FdcanState),
        VMSTATE_UINT32(txbcf, Stm32n6FdcanState),
        VMSTATE_UINT32(txbtie, Stm32n6FdcanState),
        VMSTATE_UINT32(txbcie, Stm32n6FdcanState),
        VMSTATE_UINT32(txefc, Stm32n6FdcanState),
        VMSTATE_UINT32_ARRAY(tt, Stm32n6FdcanState, 18),
        VMSTATE_UINT32(ttts, Stm32n6FdcanState),
        VMSTATE_UINT8(tx_put, Stm32n6FdcanState),
        VMSTATE_UINT8(tx_get, Stm32n6FdcanState),
        VMSTATE_UINT8(evt_put, Stm32n6FdcanState),
        VMSTATE_UINT8(evt_get, Stm32n6FdcanState),
        VMSTATE_UINT8(evt_fill, Stm32n6FdcanState),
        VMSTATE_BOOL(tx_ef_full, Stm32n6FdcanState),
        VMSTATE_BOOL(tx_ef_lost, Stm32n6FdcanState),
        VMSTATE_UINT8_ARRAY(rx_put, Stm32n6FdcanState, 2),
        VMSTATE_UINT8_ARRAY(rx_get, Stm32n6FdcanState, 2),
        VMSTATE_UINT8_ARRAY(rx_fill, Stm32n6FdcanState, 2),
        VMSTATE_BOOL_ARRAY(rx_full, Stm32n6FdcanState, 2),
        VMSTATE_BOOL_ARRAY(rx_lost, Stm32n6FdcanState, 2),
        VMSTATE_UINT16(tsc, Stm32n6FdcanState),
        VMSTATE_TIMER_PTR(ts_timer, Stm32n6FdcanState),
        VMSTATE_TIMER_PTR(to_timer, Stm32n6FdcanState),
        /* shared message RAM contents: migrated on the master only;
         * ram_words is the region alias on FDCAN1, a wiring pointer on
         * FDCAN2/3 (never migrated, see stm32n6_fdcan_share_message_ram) */
        VMSTATE_BUFFER_UNSAFE_INFO_TEST(ram_words, Stm32n6FdcanState,
                                        fdcan_ram_master_needed, 0,
                                        vmstate_info_uint32,
                                        STM32N6_FDCAN_RAM_WORDS * 4),
        VMSTATE_END_OF_LIST()
    }
};

static const Property stm32n6_fdcan_properties[] = {
    DEFINE_PROP_UINT8("instance", Stm32n6FdcanState, instance, 1),
    DEFINE_PROP_UINT32("ker-clk-hz", Stm32n6FdcanState, ker_clk_hz, 80000000),
};

static void stm32n6_fdcan_init(Object *obj)
{
    Stm32n6FdcanState *s = STM32N6_FDCAN(obj);

    memory_region_init_io(&s->mmio, obj, &stm32n6_fdcan_ops, s,
                          TYPE_STM32N6_FDCAN, STM32N6_FDCAN_MMIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mmio);
    qdev_init_gpio_out_named(DEVICE(obj), s->irq, STM32N6_FDCAN_IRQ_NAME,
                             STM32N6_FDCAN_IRQ_COUNT);
    /* (no QOM link: message RAM sharing goes through
     * stm32n6_fdcan_share_message_ram(), see the header) */
    s->ts_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, fdcan_ts_tick, s);
    s->to_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, fdcan_to_tick, s);
}

static void stm32n6_fdcan_realize(DeviceState *dev, Error **errp)
{
    Stm32n6FdcanState *s = STM32N6_FDCAN(dev);
    Error *local = NULL;

    if (s->instance < 1 || s->instance > 3) {
        error_setg(errp, "%s: 'instance' must be 1, 2 or 3",
                   TYPE_STM32N6_FDCAN);
        return;
    }
    if (s->instance == 1) {
        /*
         * FDCAN1 owns the shared message RAM block; the machine maps
         * s->ram (exposed by stm32n6_fdcan_message_ram_region()) at the
         * physical shared-RAM base address.
         */
        memory_region_init_ram(&s->ram, OBJECT(dev), "stm32n6-fdcan-ram",
                               STM32N6_FDCAN_RAM_WORDS * 4, &local);
        if (local) {
            error_propagate(errp, local);
            return;
        }
        s->ram_words = memory_region_get_ram_ptr(&s->ram);
    } else if (!s->ram_words) {
        error_setg(errp, "%s: instance %u needs stm32n6_fdcan_share_message_ram() "
                   "with the FDCAN1 device before realize",
                   TYPE_STM32N6_FDCAN, s->instance);
    }
}

static void stm32n6_fdcan_finalize(Object *obj)
{
    Stm32n6FdcanState *s = STM32N6_FDCAN(obj);

    timer_free(s->ts_timer);
    timer_free(s->to_timer);
}

static void stm32n6_fdcan_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->desc = "STM32N6 FDCAN controller (CAN FD, Bosch M_CAN core)";
    dc->vmsd = &vmstate_stm32n6_fdcan;
    dc->realize = stm32n6_fdcan_realize;
    device_class_set_props(dc, stm32n6_fdcan_properties);
    rc->phases.hold = stm32n6_fdcan_reset_hold;
}

/* ------------------------------------------------------------------ */
/* CCU                                                                 */
/* ------------------------------------------------------------------ */

#define C_A_CREL  0x000
#define C_A_CCFG  0x004
#define C_A_CSTAT 0x008
#define C_A_CWD   0x00C
#define C_A_IR    0x010
#define C_A_IE    0x014

#define C_REL_VAL     0x11141218
#define C_CFG_RST     0x00000004            /* TQBT = 4 */
#define C_STAT_RST    0x0203FFFF            /* CALS = Precision */
#define C_IR_CSC      BIT(1)
#define C_IR_CWE      BIT(0)
#define C_M_IR        0x3
#define C_M_IE        0x3
#define C_CFG_SWL     0x000FFFF7            /* everything but SWR */

static void stm32n6_fdcan_ccu_update_irq(Stm32n6FdcanCcuState *s)
{
    qemu_set_irq(s->irq, (s->ir & s->ie & C_M_IE) != 0);
}

static uint64_t stm32n6_fdcan_ccu_read(void *opaque, hwaddr addr,
                                       unsigned size)
{
    Stm32n6FdcanCcuState *s = opaque;

    switch (addr) {
    case C_A_CREL:
        return C_REL_VAL;
    case C_A_CCFG:
        return s->ccfg & C_CFG_SWL;          /* SWR reads 0 */
    case C_A_CSTAT:
        return s->cstat;
    case C_A_CWD:
        return ((s->cwd & 0xFFFF) << 16) | (s->cwd & 0xFFFF); /* WDV = WDC */
    case C_A_IR:
        return s->ir & C_M_IR;
    case C_A_IE:
        return s->ie & C_M_IE;
    default:
        qemu_log_mask(LOG_GUEST_ERROR,
                      "stm32n6_fdcan_ccu: bad read offset 0x%" HWADDR_PRIx
                      "\n", addr);
        return 0;
    }
}

static void stm32n6_fdcan_ccu_write(void *opaque, hwaddr addr, uint64_t value,
                                    unsigned size)
{
    Stm32n6FdcanCcuState *s = opaque;
    uint32_t v = (uint32_t)value;

    switch (addr) {
    case C_A_CREL:
        return;
    case C_A_CCFG:
        s->ccfg &= C_CFG_SWL;
        s->ccfg |= v & C_CFG_SWL;
        if (v & BIT(31)) {
            /* SWR: FSM returns to Not_Calibrated, watchdog value reset;
             * self-clearing (the bit never reads back) */
            s->cstat &= ~0xC0000000u;
            s->cwd &= 0xFFFF;
        }
        return;
    case C_A_CSTAT:
        return;                              /* RO */
    case C_A_CWD:
        s->cwd = v & 0xFFFF;
        return;
    case C_A_IR:
        s->ir &= ~(v & C_M_IR);              /* w1c */
        stm32n6_fdcan_ccu_update_irq(s);
        return;
    case C_A_IE:
        s->ie = v & C_M_IE;
        stm32n6_fdcan_ccu_update_irq(s);
        return;
    default:
        qemu_log_mask(LOG_GUEST_ERROR,
                      "stm32n6_fdcan_ccu: bad write offset 0x%" HWADDR_PRIx
                      "\n", addr);
        return;
    }
}

static const MemoryRegionOps stm32n6_fdcan_ccu_ops = {
    .read = stm32n6_fdcan_ccu_read,
    .write = stm32n6_fdcan_ccu_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
        .unaligned = false,
    },
    .impl = {
        .min_access_size = 4,
        .max_access_size = 4,
        .unaligned = false,
    },
};

static void stm32n6_fdcan_ccu_reset_hold(Object *obj, ResetType type)
{
    Stm32n6FdcanCcuState *s = STM32N6_FDCAN_CCU(obj);

    s->ccfg = C_CFG_RST;
    s->cstat = C_STAT_RST;
    s->cwd = 0;
    s->ir = 0;
    s->ie = 0;
}

static const VMStateDescription vmstate_stm32n6_fdcan_ccu = {
    .name = TYPE_STM32N6_FDCAN_CCU,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (VMStateField[]) {
        VMSTATE_UINT32(ccfg, Stm32n6FdcanCcuState),
        VMSTATE_UINT32(cstat, Stm32n6FdcanCcuState),
        VMSTATE_UINT32(cwd, Stm32n6FdcanCcuState),
        VMSTATE_UINT32(ir, Stm32n6FdcanCcuState),
        VMSTATE_UINT32(ie, Stm32n6FdcanCcuState),
        VMSTATE_END_OF_LIST()
    }
};

static void stm32n6_fdcan_ccu_init(Object *obj)
{
    Stm32n6FdcanCcuState *s = STM32N6_FDCAN_CCU(obj);

    memory_region_init_io(&s->mmio, obj, &stm32n6_fdcan_ccu_ops, s,
                          TYPE_STM32N6_FDCAN_CCU, STM32N6_FDCAN_CCU_MMIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mmio);
    qdev_init_gpio_out_named(DEVICE(obj), &s->irq,
                             STM32N6_FDCAN_CCU_IRQ_NAME, 1);
}

static void stm32n6_fdcan_ccu_class_init(ObjectClass *klass,
                                         const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->desc = "STM32N6 FDCAN clock calibration unit";
    dc->vmsd = &vmstate_stm32n6_fdcan_ccu;
    rc->phases.hold = stm32n6_fdcan_ccu_reset_hold;
}

static const TypeInfo stm32n6_fdcan_types[] = {
    {
        .name           = TYPE_STM32N6_FDCAN,
        .parent         = TYPE_SYS_BUS_DEVICE,
        .instance_size  = sizeof(Stm32n6FdcanState),
        .instance_init  = stm32n6_fdcan_init,
        .instance_finalize = stm32n6_fdcan_finalize,
        .class_init     = stm32n6_fdcan_class_init,
    }, {
        .name           = TYPE_STM32N6_FDCAN_CCU,
        .parent         = TYPE_SYS_BUS_DEVICE,
        .instance_size  = sizeof(Stm32n6FdcanCcuState),
        .instance_init  = stm32n6_fdcan_ccu_init,
        .class_init     = stm32n6_fdcan_ccu_class_init,
    },
};

DEFINE_TYPES(stm32n6_fdcan_types)
