/*
 * STM32N6 digital temperature sensor controller (DTS)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 * See the COPYING file in the top-level directory.
 *
 * The register layout follows DTS_TypeDef / DTS_SensorTypeDef in the ST
 * CMSIS device header (stm32n657xx.h) and RM0486 chapter 33. Two
 * temperature sensor instances TS0/TS1 hang off the PVT controller at
 * 0x0C0 + 0x40 * n.
 *
 * PVT common registers:
 *   PVTREG_LOCKR    0x010 RW  any non-zero write other than the unlock
 *                             key 0x1ACCE551 locks the device (sticky);
 *                             writing 0x1ACCE551 unlocks; while locked
 *                             all writes to offsets >= 0x040 are ignored
 *   PVTLOCK_SR      0x014 RO  bit 0 SW_LOCK_STATUS, bit 1 HW_LOCK (0)
 *   PVTTMR_CR       0x020 RW  TMR_DELAY[15:0], bit 16 TMR_RUN: 1 starts
 *                             the power-up timer ((delay + 1) virtual
 *                             ns), 0 stops and clears busy
 *   PVTTMR_SR       0x024 RO  bit 0 TMR_BUSY, bit 1 TMR_DONE
 *   PVT_IER         0x040 RW  bit 0 TMR_IRQ_ENABLE, bit 1 TS_IRQ_ENABLE
 *   PVTIRQTRMASKR   0x050 RW  bit 0 TMR_IRQ_MASK
 *   TS_MR           0x054 RW  bits 1:0 TS1/TS0_IRQ_MASK
 *   PVTTR_SR        0x060 RO  bit 0 timer IRQ status after masking
 *   TS_ISR          0x064 RO  bits 1:0 TS1/TS0 IRQ status after masking
 *   PVTTMRRAW_ISR   0x070 RO  bit 0 timer IRQ raw status
 *   TSRAW_ISR       0x074 RO  bits 1:0 TS raw status ((ISR & IER) != 0)
 *   TSCCLKSYNTHR    0x080 RW  reset 0x00010000 (store-only)
 *   TSCSDIFDISABLER 0x084 RW  store-only
 *   TSCSDIF_SR      0x088 RO  bit 1 SDIF_LOCK (set when a slave SDATS_CR
 *                             TS_AUTO write happens), bit 0 SDIF_BUSY
 *                             (never busy: programming completes inside
 *                             the register write)
 *   TSCSDIF_CR      0x08C RW  bit 31 SDIF_PROG self-clearing; a write
 *                             with PROG=1 executes the SDIF transfer
 *                             immediately (see below)
 *   TSCSDIFHALTR    0x090 W   bit 0 SDIF_STOP self-clearing, releases
 *                             SDIF_LOCK
 *   TSCSDIF_CFGR    0x094 RW  bits 1:0 SDIF_INHIBIT (per-TS programming
 *                             inhibit honoured by SDIF_PROG)
 *   TSCSMPL_CR      0x0A0 RW  SMPL_DISCARD / SMPL_CTR_HOLD /
 *                             SMPL_CTR_DISABLE
 *   TSCSDIFSMPLCLRR 0x0A4 W   write clears the sample counter, reads 0
 *   TSCSMPLCNTR     0x0A8 RO  SMPL_COUNT[15:0]
 *
 * Per-TS registers (n = 0..1, base 0x0C0 + 0x40 * n):
 *   TS_IER          +0x00 RW  IRQ_EN bits: 0 FAULT, 1 DONE, 3 ALARMA,
 *                             4 ALARMB
 *   TS_ISR          +0x04 RW  sticky event flags, same bit positions;
 *                             cleared through TS_ICR
 *   TS_ICR          +0x08 W   write 1 clears the matching TS_ISR bits
 *   TSIRQTESTR      +0x0C RW  force bits: a set bit also sets TS_ISR
 *   TSSDIFRDATAR    +0x10 RO  SDIF_RDATA[23:0]: last SDIF transfer data
 *                             or auto-recovered sample
 *   TSSDIFDONER     +0x14 RO  bit 0 SDIF_SMPL_DONE, cleared by a
 *                             TSSDIFDATAR read
 *   TSSDIFDATAR     +0x18 RO  bit 17 SAMPLE_FAULT (0), bit 16
 *                             SAMPLE_TYPE (0), [15:0] SAMPLE_DATA = the
 *                             sensor temperature counter value
 *   TSALARMA_CFGR   +0x20 RW  [31:16] ALARMA_THRESH, [15:0] HYSTA_THRESH
 *   TSALARMB_CFGR   +0x24 RW  [31:16] ALARMB_THRESH, [15:0] HYSTB_THRESH
 *   TSHLSAMPLER     +0x28 RO  [31:16] SMPL_HI, [15:0] SMPL_LO
 *                             (reset min/max 0x0000 / 0xFFFF)
 *   TSHILORESETR    +0x2C W   bit 1 SMPL_HI_CLR -> hi = 0,
 *                             bit 0 SMPL_LO_SET -> lo = 0xFFFF
 *
 * Temperature value (documented QOM properties):
 *   "ts0-temp" / "ts1-temp"  uint32, low 16 bits = the temperature
 *   counter value (TS_DATA[15:0]) reported by TS0 / TS1. Default 0.
 *   Each property write produces an immediate sample on that sensor:
 *   TSSDIFRDATAR / TSSDIFDATAR updated, SDIF_SMPL_DONE and the DONE
 *   event flag set, hi/lo trackers and the sample counter advanced,
 *   alarms evaluated, "irq" re-evaluated.
 *
 * Alarm / threshold IRQ behaviour (RM0486 33.3.5): an alarm is enabled
 * when ALARM_THRESH != HYST_THRESH. With ALARM_THRESH > HYST_THRESH it
 * is a rising alarm: armed while sample <= HYST_THRESH, triggers when
 * armed and sample >= ALARM_THRESH, then disarms until the sample falls
 * to HYST_THRESH again. With HYST_THRESH > ALARM_THRESH it is a falling
 * alarm: armed while sample >= HYST_THRESH, triggers when armed and
 * sample <= ALARM_THRESH. Both alarms start armed. A trigger sets the
 * sticky IRQ_STATUS_ALARMA/B flag in TS_ISR.
 *
 * GPIOs: one named output "irq" (the dts_it signal, active-high level):
 *   irq = (PVT_IER.TS_IRQ_ENABLE and any unmasked TS (TS_ISR & TS_IER))
 *         or (PVT_IER.TMR_IRQ_ENABLE and timer done and not masked).
 *
 * The SDA serial-bit machinery, clock synthesizer division and trigger
 * inputs are not modelled; a TSCSDIF_CR write with SDIF_PROG executes
 * the programming instantly: writes are stored in the selected slave
 * register (SDATS_CR/CFGR/DR/TIMERR at SDIF_ADDR 0/1/3/5) and mirrored
 * to TSSDIFRDATAR; addr 0 with TS_RUN_ONCE (0x000104) or TS_RUN_CONT
 * (0x000108, the RM's example encodings) runs one sample conversion;
 * TS_AUTO (0x000100) sets SDIF_LOCK.
 */

#ifndef HW_MISC_STM32N6_DTS_H
#define HW_MISC_STM32N6_DTS_H

#include "hw/core/sysbus.h"

#define TYPE_STM32N6_DTS "stm32n6-dts"
OBJECT_DECLARE_SIMPLE_TYPE(Stm32n6DtsState, STM32N6_DTS)

/* MMIO window: covers DTS_TypeDef plus both sensor blocks (to 0x12C). */
#define STM32N6_DTS_MMIO_SIZE 0x200
/* Named output GPIO: "irq" (level, dts_it). */
#define STM32N6_DTS_IRQ_NAME "irq"

/* Per-TS block placement */
#define STM32N6_DTS_TS_BASE    0x0C0
#define STM32N6_DTS_TS_STRIDE  0x040
#define STM32N6_DTS_NTSENS     2

/* Slave SDA registers reached through SDIF (SDIF_ADDR[2:0]) */
#define STM32N6_DTS_SDATS_CR     0
#define STM32N6_DTS_SDATS_CFGR   1
#define STM32N6_DTS_SDATS_DR     3
#define STM32N6_DTS_SDATS_TIMERR 5
#define STM32N6_DTS_SDATS_NREGS  8
/* SDATS_CR control bits (RM0486 table 260 / programming examples) */
#define STM32N6_DTS_TS_PD       0x000001U
#define STM32N6_DTS_TS_RSTN     0x000002U
#define STM32N6_DTS_TS_RUN_ONCE 0x000004U
#define STM32N6_DTS_TS_RUN_CONT 0x000008U
#define STM32N6_DTS_TS_CLOAD    0x000010U
#define STM32N6_DTS_TS_AUTO     0x000100U
#define STM32N6_DTS_TS_STOP     0x000200U
/* Table 259 reset value; persistent bits only (strobes self-clear). */
#define STM32N6_DTS_SDATS_CR_RESET 0x000001U
#define STM32N6_DTS_SDATS_CR_WMASK \
    (STM32N6_DTS_TS_PD | STM32N6_DTS_TS_RSTN | \
     STM32N6_DTS_TS_RUN_CONT | STM32N6_DTS_TS_AUTO)
/* SDATS_DR.TS_DONE (bit 18), set on sample, cleared by SDIF read. */
#define STM32N6_DTS_SDATS_DR_DONE (1U << 18)

/* Documented QOM properties */
#define STM32N6_DTS_TEMP0_PROP "ts0-temp"
#define STM32N6_DTS_TEMP1_PROP "ts1-temp"

/* TSCCLKSYNTHR reset value (RM table 267) */
#define STM32N6_DTS_TSCCLKSYNTHR_RESET 0x00010000

struct Stm32n6DtsState {
    /*< private >*/
    SysBusDevice parent_obj;

    /*< public >*/
    MemoryRegion mmio;

    /* Whole register window, indexed by offset / 4 (plain RW parts) */
    uint32_t regs[STM32N6_DTS_MMIO_SIZE / 4];

    /* Reported temperature counter value per TS (QOM property backed) */
    uint32_t sample[STM32N6_DTS_NTSENS];
    /* Slave SDA register files (SDATS_*), indexed [ts][SDIF_ADDR] */
    uint32_t slave_regs[STM32N6_DTS_NTSENS][STM32N6_DTS_SDATS_NREGS];
    /* Alarm arming state, indexed [ts][0 = alarm A, 1 = alarm B] */
    bool alarm_armed[STM32N6_DTS_NTSENS][2];

    uint32_t smpl_count;        /* DTS_TSCSMPLCNTR */
    bool lock;                  /* DTS_PVTREG_LOCKR */
    bool sdif_lock;             /* TSCSDIF_SR.SDIF_LOCK */
    bool tmr_done;              /* power-up timer expiration */

    QEMUTimer *tmr;

    qemu_irq irq;
};

#endif /* HW_MISC_STM32N6_DTS_H */
