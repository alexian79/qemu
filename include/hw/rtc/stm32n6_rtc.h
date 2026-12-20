/*
 * STM32N6 Real-Time Clock (RTC)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * The register layout follows RTC_TypeDef in the ST CMSIS device header
 * (stm32n657xx.h): the RTC control block at 0x00..0x5C plus the alarm
 * binary registers at 0x70/0x74. Backup registers are NOT part of the
 * STM32N6 RTC: they live in the TAMP device (hw/misc/stm32n6_tamp.h).
 *
 * Model scope (see hw/rtc/stm32n6_rtc.c for the behavioural contract):
 *   - BCD / binary / mixed calendar counters driven lazily from
 *     QEMU_CLOCK_VIRTUAL through the PRER prescalers (ck_apre),
 *   - alarm A/B with field masks, subsecond masks and auto-clear,
 *   - wake-up auto-reload timer (ck_wut per WUCKSEL, 17-bit mode,
 *     WUTOCLR auto-clear),
 *   - smooth calibration register with its frequency factor applied to
 *     the calendar tick, SHIFTR synchronization, ADD1H/SUB1H,
 *   - initialization mode, WPR key unlock, PRIVCFGR / SECCFGR privilege
 *     and security gating (enforced from MemTxAttrs),
 *   - shadow calendar registers with BYPSHAD bypass and the RSF flag,
 *   - timestamp capture (RTC_TS input line), SR/MISR/SMISR/SCR flags.
 *
 * GPIO outputs (all named, connect with qdev_connect_gpio_out_named):
 *   "irq"  2 interrupt lines (RM0486 Table 589/590 route every event
 *          flag either to the nonsecure or to the secure interrupt,
 *          depending on RTC_SECCFGR):
 *            0 = nonsecure RTC interrupt, high while RTC_MISR != 0
 *            1 = secure RTC_S interrupt,  high while RTC_SMISR != 0
 *
 * GPIO inputs (all named, connect with qdev_connect_gpio_in_named):
 *   "ts"   1 line: RTC_TS timestamp pin. A TSEDGE-selected edge while
 *          CR.TSE = 1 saves the calendar into TSTR/TSDR/TSSSR and sets
 *          SR.TSF (or SR.TSOVF if TSF was already set).
 *
 * Qdev properties for machine integrators:
 *   "clk-hz"  uint32, default 32768 - RTCCLK input frequency in Hz
 *             (LSE by default).
 */

#ifndef HW_RTC_STM32N6_RTC_H
#define HW_RTC_STM32N6_RTC_H

#include "hw/core/sysbus.h"
#include "qemu/timer.h"

#define TYPE_STM32N6_RTC "stm32n6-rtc"
OBJECT_DECLARE_SIMPLE_TYPE(Stm32n6RtcState, STM32N6_RTC)

/* Named GPIO arrays. */
#define STM32N6_RTC_IRQ_NAME "irq"
#define STM32N6_RTC_TS_NAME  "ts"

/* "irq" line indices. */
#define STM32N6_RTC_IRQ_NONSECURE 0
#define STM32N6_RTC_IRQ_SECURE    1

#define STM32N6_RTC_IRQ_COUNT 2
#define STM32N6_RTC_TS_COUNT  1

/*
 * RTC sits at APB4+0x4000 with TAMP at APB4+0x4400: the region must not
 * exceed 0x400. The CMSIS RTC_TypeDef ends at 0x74.
 */
#define STM32N6_RTC_MMIO_SIZE 0x400

/* Registers, offsets from RTC_TypeDef in stm32n657xx.h */
#define STM32N6_RTC_TR        0x00
#define STM32N6_RTC_DR        0x04
#define STM32N6_RTC_SSR       0x08
#define STM32N6_RTC_ICSR      0x0C
#define STM32N6_RTC_PRER      0x10
#define STM32N6_RTC_WUTR      0x14
#define STM32N6_RTC_CR        0x18
#define STM32N6_RTC_PRIVCFGR  0x1C
#define STM32N6_RTC_SECCFGR   0x20
#define STM32N6_RTC_WPR       0x24
#define STM32N6_RTC_CALR      0x28
#define STM32N6_RTC_SHIFTR    0x2C
#define STM32N6_RTC_TSTR      0x30
#define STM32N6_RTC_TSDR      0x34
#define STM32N6_RTC_TSSSR     0x38
#define STM32N6_RTC_ALRMAR    0x40
#define STM32N6_RTC_ALRMASSR  0x44
#define STM32N6_RTC_ALRMBR    0x48
#define STM32N6_RTC_ALRMBSSR  0x4C
#define STM32N6_RTC_SR        0x50
#define STM32N6_RTC_MISR      0x54
#define STM32N6_RTC_SMISR     0x58
#define STM32N6_RTC_SCR       0x5C
#define STM32N6_RTC_ALRABINR  0x70
#define STM32N6_RTC_ALRBBINR  0x74

/* Backup-domain reset values that are not all-zero (RM0486 table 591) */
#define STM32N6_RTC_DR_RESET    0x00002101
#define STM32N6_RTC_ICSR_RESET  0x00000007
#define STM32N6_RTC_PRER_RESET  0x007F00FF
#define STM32N6_RTC_WUTR_RESET  0x0000FFFF

/* Calendar subfields kept decoded; TR/DR/SSR are synthesized views. */
typedef struct RtcCal {
    uint8_t sec;    /* 0..59   */
    uint8_t min;    /* 0..59   */
    uint8_t hour;   /* 0..23 (24-hour truth; FMT only changes the view) */
    uint8_t date;   /* 1..31   */
    uint8_t month;  /* 1..12   */
    uint8_t year;   /* 0..99   */
    uint8_t wdu;    /* 1..7 (Monday..Sunday) */
} RtcCal;

struct Stm32n6RtcState {
    /*< private >*/
    SysBusDevice parent_obj;

    /*< public >*/
    MemoryRegion mmio;
    qemu_irq irq[STM32N6_RTC_IRQ_COUNT];

    uint32_t clk_hz;

    /* registers */
    uint32_t icsr;         /* INIT, BIN, BCDU, RSF, SHPF, INITF, RECALPF */
    uint32_t prer;
    uint32_t wutr;
    uint32_t cr;
    uint32_t privcfgr;
    uint32_t seccfgr;
    uint32_t calr;
    uint32_t alrmtime[2];  /* ALRMAR / ALRMBR */
    uint32_t alrssr[2];    /* ALRMASSR / ALRMBSSR (SSCLR, MASKSS) */
    uint32_t alrbinary[2]; /* ALRABINR / ALRBBINR (SS[31:0], low half
                            * is the ALRxA SSR field mirror) */
    uint32_t sr;
    uint32_t tstr, tsdr, tsssr;
    uint32_t shadow_tr, shadow_dr, shadow_ssr;

    /*
     * WPR unlock key state machines, packed into two 4-bit states:
     * bits 3:0 initialization group (INITSEC/INITPRIV), bits 7:4
     * calibration group (CALSEC/CALPRIV). Each state:
     * 0: expect 0xCA, 1: expect 0x53, 2: unlocked.
     */
    uint8_t wpr_state;

    /* calendar counters (backup-domain state, kept across resets here) */
    RtcCal cal;
    bool cal_frozen;       /* reached 99-12-31 23:59:59: counter holds */

    /*
     * Lazy ck_apre tick state: at virtual time ev_ns the SSR down-counter
     * read ss_at_ev. Values between events are pure arithmetic on these;
     * flag events (calendar ticks, alarms, wake-up, shift) are processed
     * strictly in deadline order.
     */
    int64_t ev_ns;
    uint32_t ss_at_ev;
    bool counting;         /* false while INIT is set (counters frozen) */

    /* wake-up auto-reload counter: cnt(t) = wu_cnt - (t - wu_ns)/tick_w */
    int64_t wu_ns;
    uint32_t wu_cnt;

    /* event deadlines (virtual ns, -1 when not armed) */
    int64_t dl_reload;     /* SSR underflow/reload (calendar tick in BCD) */
    int64_t dl_cal;        /* mixed-mode BCDU calendar increment */
    int64_t dl_wu_set;     /* wake-up counter reaches 0: set WUTF */
    int64_t dl_wu_clr;     /* wake-up counter reaches WUTOCLR: clear WUTF */
    int64_t dl_alarm[2];   /* alarm A / B match instant */
    int64_t dl_shpf_clr;   /* shift-pending flag auto-clear */
    int64_t dl_recalpf_clr;/* re-calibration pending flag auto-clear */
    int64_t dl_alraf_clr;  /* ALRAFCLR: alarm A flag auto-clear (1 ck_apre) */
    int64_t dl_alrbf_clr;  /* ALRBFCLR: alarm B flag auto-clear */

    QEMUTimer *timer;
};

#endif /* HW_RTC_STM32N6_RTC_H */
