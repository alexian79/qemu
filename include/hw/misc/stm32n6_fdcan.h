/*
 * STM32N6 FDCAN controller (FDCAN1/2/3) and FDCAN clock calibration unit
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 * See the COPYING file in the top-level directory.
 *
 * The register layout follows FDCAN_GlobalTypeDef plus the TTCAN_TypeDef
 * extension block of stm32n657xx.h (controller) and
 * FDCAN_ClockCalibrationUnit_TypeDef (CCU); register offsets and reset
 * values follow RM0486 ch. 71.
 *
 * ======================================================================
 * TYPE_STM32N6_FDCAN — one reusable CAN-FD controller instance
 * ======================================================================
 *
 * Qdev properties:
 *   "instance"  uint8, default 1
 *               1 (FDCAN1, adds the TTCAN register block at 0x100..0x144
 *               and TTTS at 0x300), 2, or 3. FDCAN1 is the message RAM
 *               master: its MMIO object also carries the shared 10 KiB
 *               message RAM MemoryRegion (see the getter below).
 *   "ker-clk-hz" uint32, default 80000000
 *               fdcan_ker_ck frequency in Hz; 0 freezes the timestamp and
 *               timeout counters (no time base is then derivable from the
 *               bit-timing registers).
 * There is no qdev property for the message RAM sharing: the machine
 * wires FDCAN2/FDCAN3 to FDCAN1's RAM with
 * stm32n6_fdcan_share_message_ram() after creating (and realizing)
 * FDCAN1 and before realizing the other instances; realize of an
 * instance 2/3 without that wiring fails.
 *
 * GPIO outputs (named, qdev_connect_gpio_out_named):
 *   "irq"  2 interrupt-line outputs, level semantics
 *          line0 = ((IR & IE & ~ILS) != 0) && ILE.EINT0
 *          line1 = ((IR & IE &  ILS) != 0) && ILE.EINT1
 *          (matching the contract wording "irq"; the machine wires
 *          fdcanN_intr0_it to "irq[0]" and fdcanN_intr1_it to "irq[1]").
 *
 * MMIO region (region 0): 0x400 bytes for every instance, so the TTCAN
 * register at 0x300 decodes on instance 1 (and on instances 2/3 the
 * TT-range accesses decode here and report ARA + guest error, matching
 * their absent CMSIS TTCAN block). Neighbouring windows (FDCAN2 at
 * +0x400, the CCU at +0x800, and the shared RAM at +0x2000 in the
 * physical map) stay untouched.
 *
 * The shared message RAM is NOT inside region 0 (the physical RAM block
 * of the part lives at its own base address and a window starting at
 * FDCAN1 +0x400 would collide with FDCAN2). FDCAN1 exposes it:
 *   stm32n6_fdcan_message_ram_region()  -> region for the machine to map
 *                                          at the shared-RAM base
 *   stm32n6_fdcan_message_ram_ptr()     -> host pointer (10240 bytes,
 *                                          2560 little-endian 32-bit
 *                                          words), for tests/boards
 *   stm32n6_fdcan_share_message_ram()   -> wire FDCAN2/3 to the RAM
 *
 * Model scope:
 *   - No CAN bus, no network, no arbitration, no error framing: a Tx
 *     request "transmits" instantly into internal FIFO state (Tx event
 *     FIFO + status flags + IRQs). Rx frames enter through the
 *     stm32n6_fdcan_inject_frame() QEMU-only extension; nothing arrives
 *     by itself.
 *   - Message RAM sections (filters, Rx FIFOs, Rx buffers, Tx buffers,
 *     Tx event FIFO) live in the shared RAM and follow the Bosch M_CAN
 *     element layouts; configured start addresses are 32-bit word
 *     addresses (only bits 15:2 evaluated, RM 71.4.3) and the controller
 *     reads/writes elements directly.
 *   - Timestamp counter (TSCC.TSS = 01) and timeout counter (TOCC) run on
 *     QEMU_CLOCK_VIRTUAL with the period derived from NBTP/DBTP and TSCC.
 *     TSS = 10 (external TIM3 timestamp) is not fed by TIM3: TSCV reads 0
 *     and writes to TSCV have no impact.
 *   - TTCAN (ISO 11898-4) protocol behaviour is NOT modelled; the TT
 *     configuration registers are masked storage protected by CCE&&INIT,
 *     the status registers are read-only with the documented reset values
 *     (TTTS resets to 0; TTGTP preset is not applied).
 *   - Reserved bits are masked out on write and read (CMSIS/RM field
 *     spans). A write to a reserved offset sets IR.ARA.
 *
 * Controller register map (all 32-bit, offsets from the instance base):
 *   CREL   0x000 RO 0x32141218      NBTP   0x01C RW* 0x06000A03
 *   ENDN   0x004 RO 0x87654321      TSCC   0x020 RW* 0x00000000
 *   DBTP   0x00C RW* 0x00000A33     TSCV   0x024 RW  (write resets internal counter; TSS=10 ignored)
 *   TEST   0x010 RW (CCCR.TEST)     TOCC   0x028 RW* 0xFFFF0000 (all fields protected)
 *   RWD    0x014 RW* 0              TOCV   0x02C RW (presets TOP, live counter)
 *   CCCR   0x018 RW 0x00000001      TDCR   0x048 RW* 0
 *   ECR    0x040 RO (CEL reset-on-read)
 *   PSR    0x044 RO (LEC/DLEC set-to-7 on read, REDL/RBRS/RESI reset)
 *   IR     0x050 w1c                IE     0x054 RW
 *   ILS    0x058 RW                 ILE    0x05C RW (2 bits)
 *   GFC    0x080 RW*                SIDFC  0x084 RW* XIDFC 0x088 RW*
 *   XIDAM  0x090 RW* 0x1FFFFFFF     HPMS   0x094 RO
 *   NDAT1  0x098 w1c                NDAT2  0x09C w1c
 *   RXF0C  0x0A0 RW* RXF0S 0x0A4 RO RXF0A 0x0A8 WO (ack index)
 *   RXBC   0x0AC RW* (RBSA) RXF1C 0x0B0 RW* RXF1S 0x0B4 RO RXF1A 0x0B8 WO
 *   RXESC  0x0BC RW* TXBC   0x0C0 RW* TXFQS 0x0C4 RO TXESC 0x0C8 RW*
 *   TXBRP  0x0CC RO TXBAR   0x0D0 w1s  TXBCR 0x0D4 w1s (self-clearing)
 *   TXBTO  0x0D8 w1c TXBCF  0x0DC w1c  TXBTIE 0x0E0 RW TXBCIE 0x0E4 RW
 *   TXEFC  0x0F0 RW* TXEFS 0x0F4 RO    TXEFA  0x0F8 WO
 *   TT*    0x100..0x144, TTTS 0x300 (instance 1 only; masked R/W config,
 *          read-only status, TTTS reset 0)
 *   * = write-protected: only writable while CCCR.CCE && CCCR.INIT
 *     (RM 71.5; TOCV/TSCV writes and TXBAR/TXBCR follow their own rules).
 */

#ifndef HW_MISC_STM32N6_FDCAN_H
#define HW_MISC_STM32N6_FDCAN_H

#include "hw/core/sysbus.h"
#include "system/memory.h"

#define TYPE_STM32N6_FDCAN "stm32n6-fdcan"
OBJECT_DECLARE_SIMPLE_TYPE(Stm32n6FdcanState, STM32N6_FDCAN)

/* Named output GPIO array: "irq[0]" / "irq[1]" (interrupt lines 0 / 1). */
#define STM32N6_FDCAN_IRQ_NAME "irq"
#define STM32N6_FDCAN_IRQ_COUNT 2

/* MMIO region 0 size (CMSIS controller span incl. the TTCAN block). */
#define STM32N6_FDCAN_MMIO_SIZE        0x400
#define STM32N6_FDCAN_MMIO_SIZE_NO_TT  0x100

/* Shared message RAM: 10 KiB = 2560 x 32-bit words (RM0486 71.4.3). */
#define STM32N6_FDCAN_RAM_WORDS  2560

struct Stm32n6FdcanState {
    SysBusDevice parent_obj;

    MemoryRegion mmio;
    MemoryRegion ram;           /* only initialized on the master (N6 FDCAN1) */
    uint32_t *ram_words;        /* FDCAN1: the RAM above; FDCAN2/3: wired
                                 * to FDCAN1's via share_message_ram() */

    uint8_t instance;           /* 1, 2 or 3 */
    uint32_t ker_clk_hz;

    /* global / configuration register file (raw; reads mask reserved bits) */
    uint32_t dbtp, test, rwd, cccr, nbtp;
    uint32_t tscc, tscv, tdcr, tocc, tocv, ecr_cel;
    uint32_t ir, ie, ils, ile;
    uint32_t gfc, sidfc, xidfc, xidam, hpms;
    uint32_t ndat[2];
    uint32_t rxf0c, rxbc, rxf1c, rxesc;
    uint32_t txbc, txesc, txbrp;
    uint32_t txbto, txbcf, txbtie, txbcie;
    uint32_t txefc;
    uint32_t tt[18];               /* TT* 0x100..0x144 (instance 1) */
    uint32_t ttts;                 /* TTTS 0x300 (instance 1) */

    /* derived FIFO state (put/get indices are not guest-writable) */
    uint8_t tx_put, tx_get;
    uint8_t evt_put, evt_get, evt_fill;
    bool tx_ef_full, tx_ef_lost;
    uint8_t rx_put[2], rx_get[2], rx_fill[2];
    bool rx_full[2], rx_lost[2];
    uint8_t rx_dms;                /* RXF1S.DMS debug message status */
    uint16_t tsc;                  /* timestamp counter */

    QEMUTimer *ts_timer;
    QEMUTimer *to_timer;

    qemu_irq irq[STM32N6_FDCAN_IRQ_COUNT];
};

/*
 * QEMU-only frame injection extension (there is no CAN bus model): the
 * frame goes through acceptance filtering (SIDFC/XIDFC filter lists, GFC
 * non-matching rules) and lands in the Rx FIFO / dedicated Rx buffer
 * chosen by the filter, updating the documented indices, flags and IRQs.
 * A no-op while CCCR.INIT is set (the receiver does not run there).
 * data_len is in bytes (0..64); dlc is derived from it.
 */
typedef struct Stm32n6FdcanFrame {
    bool ext;                      /* extended (29-bit) identifier */
    bool rtr;                      /* remote request */
    bool fdf;                      /* FD format frame */
    bool brs;                      /* bitrate switching */
    bool esi;                      /* error state indicator */
    uint32_t id;                   /* 11-bit or 29-bit identifier */
    const uint8_t *data;
    unsigned data_len;
} Stm32n6FdcanFrame;

void stm32n6_fdcan_inject_frame(Stm32n6FdcanState *s,
                                const Stm32n6FdcanFrame *f);

/*
 * Message RAM accessors. The region/pointer are only backed on the RAM
 * master instance ("instance" = 1); the others return NULL. The machine
 * maps the region at the physical shared-RAM base (outside the 0x400
 * controller windows).
 */
MemoryRegion *stm32n6_fdcan_message_ram_region(Stm32n6FdcanState *s);
uint32_t *stm32n6_fdcan_message_ram_ptr(Stm32n6FdcanState *s);

/*
 * Wire FDCAN2/3 to the message RAM owned by FDCAN1 ("master", instance
 * 1). Call after FDCAN1 is created/realized and before the slave device
 * is realized; wiring only, never migrated.
 */
void stm32n6_fdcan_share_message_ram(Stm32n6FdcanState *master,
                                     Stm32n6FdcanState *slave);

/* ======================================================================
 * TYPE_STM32N6_FDCAN_CCU — FDCAN clock calibration unit
 * ======================================================================
 *
 * MMIO region 0: 0x400 bytes (CMSIS FDCAN_ClockCalibrationUnit_TypeDef
 * span is 0x00..0x18; the rest of the window decodes here and logs).
 *
 * GPIO outputs: "irq" 1 line, level
 *   = ((IR & IE) != 0) (the CCU has a single line; IR is w1c).
 *
 * Register map:
 *   CREL  0x00 RO 0x11141218
 *   CCFG  0x04 RW 0x00000004 (TQBT/BCC/CFL/OCPM/CDIV masked; SWR bit 31:
 *                             writing 1 returns CALS to Not_Calibrated;
 *                             self-clearing)
 *   CSTAT 0x08 RO 0x0203FFFF (CALS = Not_Calibrated (00), TQC = 0x80,
 *                             OCPC = 0x3FFFF; no calibration FSM, no bus:
 *                             the captured values never update)
 *   CWD   0x0C RW 0 (WDV reads WDC: no watchdog counter is running)
 *   IR    0x10 w1c (CSC/CWE are never raised: no calibration clock
 *                    measurement is modelled; they are writable-1-to-clear
 *                    only so a guest cleanup sequence completes)
 *   IE    0x14 RW
 * The protected-write contract of the CCU registers refers to FDCAN1's
 * CCCR.CCE/INIT; the CCU is a separate MMIO device with no side channel to
 * the controller, so it does not gate its own writes (documented
 * simplification). Undocumented bits are stored raw.
 */
#define TYPE_STM32N6_FDCAN_CCU "stm32n6-fdcan-ccu"
OBJECT_DECLARE_SIMPLE_TYPE(Stm32n6FdcanCcuState, STM32N6_FDCAN_CCU)

#define STM32N6_FDCAN_CCU_IRQ_NAME  "irq"
#define STM32N6_FDCAN_CCU_MMIO_SIZE 0x400

struct Stm32n6FdcanCcuState {
    SysBusDevice parent_obj;

    MemoryRegion mmio;

    uint32_t ccfg;
    uint32_t cstat;
    uint32_t cwd;
    uint32_t ir;
    uint32_t ie;

    qemu_irq irq;
};

#endif /* HW_MISC_STM32N6_FDCAN_H */
