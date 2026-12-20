/*
 * STM32N6 Real-Time Clock (RTC)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Register offsets, bit positions and reset values follow RTC_TypeDef and
 * RM0486 section 61 ("Real-time clock (RTC)").
 *
 * Counting model
 * --------------
 * The calendar runs on QEMU_CLOCK_VIRTUAL. The ck_apre tick period derives
 * from "clk-hz" (RTCCLK) divided by PREDIV_A + 1, scaled by the smooth
 * calibration factor FCAL = 1 + (512*CALP - CALM) / 2^20. State is the
 * anchor pair (ev_ns, ss_at_ev): at virtual time ev_ns the RTC_SSR
 * down-counter read ss_at_ev; every register access lazily derives SSR
 * and processes due flag events (calendar seconds, alarms, wake-up timer,
 * shift/recalibration pending clears, alarm flag auto-clears) strictly in
 * deadline order, so nothing spins and long idle gaps cost O(events).
 *
 * Behaviour implemented:
 *  - BCD mode (BIN=00): SSR counts PREDIV_S..0 clocked by ck_apre, reload
 *    + 1 Hz calendar increment (sec/min/hour/date/month/year with weekday
 *    and leap years; the calendar freezes at 99-12-31 23:59:59, per RM).
 *  - Binary (BIN=01): 32-bit free-running SSR, reload 0xFFFFFFFF, sets
 *    SR.SSRUF at each reload (not when ALRMASSR.SSCLR reloads the counter
 *    at the alarm binary value). Mixed (BIN=10/11): 32-bit SSR plus a
 *    calendar second every 2^(BCDU+8) ticks.
 *  - Alarm A/B: per-field masks (MSK1..MSK4, WDSEL), AM/PM, subsecond
 *    comparison (MASKSS; 0 = fire at the second increment; binary/mixed
 *    compare against ALRxBINR), ALRAF/ALRBF flags with ALRAFCLR/ALRBFCLR
 *    auto-clear one ck_apre later, ALRAE/ALRBE write gating.
 *  - Wake-up timer: WUTR with WUTOCLR, WUCKSEL clock select (ck_wut =
 *    RTCCLK/16,8,4,2 or the 1 Hz/BCDU calendar clock), 17-bit mode when
 *    WUCKSEL[2:1] = 11 (+0x10000), WUTF set every (WUT + 1) ck_wut
 *    cycles and auto-reloaded.
 *  - SHIFTR synchronization: SUBFS delays SSR, ADD1S advances one second,
 *    SHPF set and auto-cleared, RSF cleared by the shift.
 *  - Calendar initialization mode (INIT/INITF/RSF/INITS), WPR 0xCA/0x53
 *    key unlock of the init and calibration register groups, ADD1H/SUB1H,
 *    FMT/BYPSHAD rules, shadow calendar registers with BYPSHAD bypass,
 *    timestamp capture (TSE/TSEDGE, "ts" input) with TSF/TSOVF.
 *  - PRIVCFGR/SECCFGR write gating enforced from MemTxAttrs (attrs->user,
 *    attrs->secure) and read-protected registers read as 0, per the
 *    RM0486 "no bus error / read as 0" contract. MISR/SMISR split the
 *    masked flags per SECCFGR; the two "irq" lines follow them.
 *
 * Documented simplifications:
 *  - Backup-domain power loss is not modelled: there is a single reset
 *    level and all backup-domain registers keep their reset values.
 *  - The shadow registers are synchronized on every calendar-register
 *    read instead of every RTCCLK period (RSF semantics preserved); the
 *    "SSR/TR read freezes the higher-order shadows until DR is read"
 *    detail is not modelled.
 *  - DBP (PWR) is not consulted: RTC register writes depend only on the
 *    WPR key, privilege and security settings.
 *  - REFCKON reference-clock resynchronization has no RTC_REFIN input:
 *    the bit is stored (logged once) and the calendar keeps ticking from
 *    the prescalers. COE/OSEL/TAMPOE/OUT2EN routing (RTC_OUT1/2,
 *    TAMPALRM) is stored only; this device models no output pins besides
 *    the two "irq" lines. TAMPTS cross-coupling from the TAMP device is
 *    not wired.
 *  - In binary/mixed mode the alarm comparison uses only the binary
 *    subsecond register (the BCD field masks are ignored, as the BCD
 *    calendar is not the alarm time base in that mode).
 *  - An alarm that cannot match within 2 days + 90 s (impossible date
 *    masks) never fires; the re-arm scan is bounded to that window.
 *  - LPCAL only stores: the flag-delay and calibration-window effects are
 *    not modelled. CALW8/CALW16 window selects are stored.
 *  - Sync/ack delays ("around 2 RTCCLK cycles") collapse to zero: flags
 *    such as INITF, WUTWF, RECALPF and SHPF react on the access itself.
 *  - ADD1H/SUB1H wrap the hour field only (23 -> 00, 00: no-op for
 *    SUB1H); the date is not adjusted, as on hardware.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/main-loop.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "qemu/host-utils.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/resettable.h"
#include "migration/vmstate.h"
#include "exec/memattrs.h"
#include "hw/rtc/stm32n6_rtc.h"

#define NS_PER_SEC        1000000000LL
#define CAL_SCALE         1048576LL   /* 2^20, smooth calibration scale */

/* RTC_ICSR */
#define ICSR_RECALPF      BIT(16)
#define ICSR_BCDU_MASK    (7u << 10)
#define ICSR_BCDU_SHIFT   10
#define ICSR_BIN_MASK     (3u << 8)
#define ICSR_BIN_SHIFT    8
#define ICSR_INIT         BIT(7)
#define ICSR_INITF        BIT(6)
#define ICSR_RSF          BIT(5)
#define ICSR_INITS        BIT(4)
#define ICSR_SHPF         BIT(3)
#define ICSR_WUTWF        BIT(2)
#define ICSR_RESERVED     (3u << 0)   /* bits 1:0 read as 1 at reset */
#define ICSR_WRITABLE     (ICSR_INIT | ICSR_BIN_MASK | ICSR_BCDU_MASK)

/* RTC_CR */
#define CR_OUT2EN         BIT(31)
#define CR_ALRBFCLR       BIT(28)
#define CR_ALRAFCLR       BIT(27)
#define CR_TAMPOE         BIT(26)
#define CR_TAMPTS         BIT(25)
#define CR_ITSE           BIT(24)
#define CR_COE            BIT(23)
#define CR_OSEL_MASK      (3u << 21)
#define CR_POL            BIT(20)
#define CR_COSEL          BIT(19)
#define CR_BKP            BIT(18)
#define CR_SUB1H          BIT(17)
#define CR_ADD1H          BIT(16)
#define CR_TSIE           BIT(15)
#define CR_WUTIE          BIT(14)
#define CR_ALRBIE         BIT(13)
#define CR_ALRAIE         BIT(12)
#define CR_TSE            BIT(11)
#define CR_WUTE           BIT(10)
#define CR_ALRBE          BIT(9)
#define CR_ALRAE          BIT(8)
#define CR_SSRUIE         BIT(7)
#define CR_FMT            BIT(6)
#define CR_BYPSHAD        BIT(5)
#define CR_REFCKON        BIT(4)
#define CR_TSEDGE         BIT(3)
#define CR_WUCKSEL_MASK   7u

/* RTC_SR / RTC_MISR / RTC_SMISR share bit positions 6..0 */
#define SR_SSRUF          BIT(6)
#define SR_ITSF           BIT(5)
#define SR_TSOVF          BIT(4)
#define SR_TSF            BIT(3)
#define SR_WUTF           BIT(2)
#define SR_ALRBF          BIT(1)
#define SR_ALRAF          BIT(0)
#define SR_FLAGS          0x7fu

/* RTC_SCR */
#define SCR_CSSRUF        BIT(6)
#define SCR_CITSF         BIT(5)
#define SCR_CTSOVF        BIT(4)
#define SCR_CTSF          BIT(3)
#define SCR_CWUTF         BIT(2)
#define SCR_CALRBF        BIT(1)
#define SCR_CALRAF        BIT(0)

/* RTC_PRER */
#define PRER_PREDIV_A(s)  (((s)->prer >> 16) & 0x7fu)
#define PRER_PREDIV_S(s)  ((s)->prer & 0x7fffu)

/* RTC_WUTR */
#define WUTR_WUTOCLR(v)   ((v) >> 16)
#define WUTR_WUT(v)       ((v) & 0xffffu)

/* RTC_CALR */
#define CALR_CALP         BIT(15)
#define CALR_CALW8        BIT(14)
#define CALR_CALW16       BIT(13)
#define CALR_LPCAL        BIT(12)
#define CALR_CALM_MASK    0x1ffu

/* RTC_ALRMxR */
#define ALRM_MSK4         BIT(31)
#define ALRM_WDSEL        BIT(30)
#define ALRM_DT(v)        (((v) >> 28) & 3u)
#define ALRM_DU(v)        (((v) >> 24) & 0xfu)
#define ALRM_MSK3         BIT(23)
#define ALRM_PM           BIT(22)
#define ALRM_HT(v)        (((v) >> 20) & 3u)
#define ALRM_HU(v)        (((v) >> 16) & 0xfu)
#define ALRM_MSK2         BIT(15)
#define ALRM_MNT(v)       (((v) >> 12) & 7u)
#define ALRM_MNU(v)       (((v) >> 8) & 0xfu)
#define ALRM_MSK1         BIT(7)
#define ALRM_ST(v)        (((v) >> 4) & 7u)
#define ALRM_SU(v)        ((v) & 0xfu)

/* RTC_ALRMxSSR */
#define ALRMSSR_SSCLR     BIT(31)
#define ALRMSSR_MASKSS(v) (((v) >> 24) & 0x3fu)
#define ALRMSSR_SS(v)     ((v) & 0x7fffu)
#define ALRMSSR_WMASK     (ALRMSSR_SSCLR | (0x3fu << 24))

/* RTC_SECCFGR / RTC_PRIVCFGR (bit positions are identical) */
#define CFGR_SEC_GLOBAL   BIT(15)   /* SECCFGR.SEC / PRIVCFGR.PRIV */
#define CFGR_INIT         BIT(14)
#define CFGR_CAL          BIT(13)
#define CFGR_TS           BIT(3)
#define CFGR_WUT          BIT(2)
#define CFGR_ALRB         BIT(1)
#define CFGR_ALRA         BIT(0)
#define CFGR_WMASK        (CFGR_SEC_GLOBAL | CFGR_INIT | CFGR_CAL | \
                           CFGR_TS | CFGR_WUT | CFGR_ALRB | CFGR_ALRA)

#define WPR_KEY1          0xca
#define WPR_KEY2          0x53

/*
 * wpr_state packs two independent 4-bit unlock state machines:
 * bits 3:0 protect the initialization group (INITSEC/INITPRIV), bits
 * 7:4 protect the calibration group (CALSEC/CALPRIV). Each state:
 * 0 = expect 0xCA, 1 = expect 0x53, 2 = unlocked.
 */
#define WPR_INIT_STATE(s) ((s)->wpr_state & 0x0fu)
#define WPR_CAL_STATE(s)  (((s)->wpr_state >> 4) & 0x0fu)

/* Bounded alarm-match lookahead: two days plus calendar margin */
#define ALARM_SCAN_SECONDS (2 * 86400 + 90)

enum RtcProtGroup {
    GRP_ANY = 0,    /* only the global SEC/PRIV bits apply */
    GRP_INIT,
    GRP_CAL,
    GRP_TS,
    GRP_WUT,
    GRP_ALRB,
    GRP_ALRA,
};

static void stm32n6_rtc_rearm(Stm32n6RtcState *s);
static void stm32n6_rtc_recompute(Stm32n6RtcState *s, int64_t now);

static inline int64_t stm32n6_rtc_now(void)
{
    return qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
}

static inline uint32_t stm32n6_rtc_bcd(uint8_t v)
{
    return ((v / 10) << 4) | (v % 10);
}

static inline unsigned stm32n6_rtc_unbcd(uint32_t b)
{
    return ((b >> 4) & 0xf) * 10 + (b & 0xf);
}

/*
 * ck_apre period in ns: RTCCLK / (PREDIV_A + 1), scaled by the smooth
 * calibration factor (RM0486 61.3.16):
 * FCAL = FRTCCLK * (2^20 + 512*CALP - CALM) / 2^20.
 *
 * Robustness: callers divide by this period, so it never returns 0.
 *  - clk_hz = 0 (reset reaching the device before the "clk-hz" property
 *    is applied, or a machine leaving it unset) falls back to the LSE
 *    default of 32768 Hz;
 *  - the calibration term 2^20 + 512*CALP - CALM cannot reach 0 because
 *    CALM <= 511 and CALP is added, not subtracted;
 *  - an "clk-hz" so large that the integer period truncates to 0 is
 *    clamped to 1 ns.
 *
 * The division is done in 128 bits: muldiv64() here takes a 32-bit
 * denominator and hz * (2^20 +/- 512) exceeds UINT32_MAX for any
 * realistic RTCCLK, which would truncate the divisor to a wrong value
 * (or to zero, an integer-division trap).
 */
static int64_t stm32n6_rtc_apre_ns(Stm32n6RtcState *s)
{
    uint32_t hz = s->clk_hz ? s->clk_hz : 32768;
    int64_t off = 0;
    __int128 num;
    uint64_t den;
    int64_t tick;

    /* CALP is ignored while PREDIV_A < 3 (RM0486 61.3.16) */
    if ((s->calr & CALR_CALP) && PRER_PREDIV_A(s) >= 3) {
        off += 512;
    }
    off -= s->calr & CALR_CALM_MASK;

    num = (__int128)NS_PER_SEC * (PRER_PREDIV_A(s) + 1) * CAL_SCALE;
    den = (uint64_t)hz * (uint64_t)(CAL_SCALE + off);
    tick = (int64_t)(num / den);
    return tick > 0 ? tick : 1;
}

static unsigned stm32n6_rtc_bin_mode(Stm32n6RtcState *s)
{
    return (s->icsr & ICSR_BIN_MASK) >> ICSR_BIN_SHIFT;
}

/* One calendar second: BCD = PREDIV_S + 1 ticks, mixed = 2^(BCDU+8). */
static int64_t stm32n6_rtc_calendar_ns(Stm32n6RtcState *s)
{
    int64_t tick = stm32n6_rtc_apre_ns(s);
    unsigned bcdu = (s->icsr & ICSR_BCDU_MASK) >> ICSR_BCDU_SHIFT;

    if (stm32n6_rtc_bin_mode(s) == 0) {
        return tick * (PRER_PREDIV_S(s) + 1);
    }
    return tick << (bcdu + 8);
}

static bool stm32n6_rtc_leap(unsigned year)
{
    return (year % 4) == 0;
}

static unsigned stm32n6_rtc_month_days(Stm32n6RtcState *s, unsigned month)
{
    static const unsigned dim[12] = {
        31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31
    };

    if (month == 2 && stm32n6_rtc_leap(s->cal.year)) {
        return 29;
    }
    return dim[month - 1];
}

static bool stm32n6_rtc_cal_at_max(const RtcCal *c)
{
    return c->year == 99 && c->month == 12 && c->date == 31 &&
           c->hour == 23 && c->min == 59 && c->sec == 59;
}

static void stm32n6_rtc_cal_add1(Stm32n6RtcState *s, RtcCal *c)
{
    if (stm32n6_rtc_cal_at_max(c)) {
        /* the calendar freezes at its maximum value and cannot roll over */
        if (c == &s->cal) {
            s->cal_frozen = true;
        }
        return;
    }
    c->sec++;
    if (c->sec < 60) {
        return;
    }
    c->sec = 0;
    c->min++;
    if (c->min < 60) {
        return;
    }
    c->min = 0;
    c->hour = (c->hour + 1) % 24;
    if (c->hour) {
        return;
    }
    c->wdu = (c->wdu >= 7) ? 1 : c->wdu + 1;
    c->date++;
    if (c->date <= stm32n6_rtc_month_days(s, c->month)) {
        return;
    }
    c->date = 1;
    c->month++;
    if (c->month <= 12) {
        return;
    }
    c->month = 1;
    c->year++;
}

static uint32_t stm32n6_rtc_enc_tr(Stm32n6RtcState *s, const RtcCal *c)
{
    uint8_t h = c->hour;
    uint32_t pm = 0;

    if (s->cr & CR_FMT) {
        pm = (h >= 12) ? BIT(22) : 0;
        h %= 12;
        if (h == 0) {
            h = 12;
        }
    }
    return pm |
           (stm32n6_rtc_bcd(h) << 16) |
           (stm32n6_rtc_bcd(c->min) << 8) |
           (stm32n6_rtc_bcd(c->sec) << 0);
}

static uint32_t stm32n6_rtc_enc_dr(const RtcCal *c)
{
    return (stm32n6_rtc_bcd(c->year) << 16) |
           ((uint32_t)(c->wdu & 7) << 13) |
           (((c->month / 10) & 1) << 12) |
           (stm32n6_rtc_bcd(c->month) << 8) |
           (stm32n6_rtc_bcd(c->date) << 0);
}

static void stm32n6_rtc_dec_tr(Stm32n6RtcState *s, uint32_t tr, RtcCal *c)
{
    unsigned h = stm32n6_rtc_unbcd((tr >> 16) & 0xff);

    if (s->cr & CR_FMT) {
        h %= 12;
        if (tr & BIT(22)) {
            h += 12;
        }
    }
    c->hour = (h > 23) ? 0 : h;
    c->min = stm32n6_rtc_unbcd((tr >> 8) & 0xff);
    c->sec = stm32n6_rtc_unbcd(tr & 0xff);
    if (c->min > 59) {
        c->min = 0;
    }
    if (c->sec > 59) {
        c->sec = 0;
    }
}

static void stm32n6_rtc_dec_dr(uint32_t dr, RtcCal *c)
{
    c->year = stm32n6_rtc_unbcd((dr >> 16) & 0xff);
    c->wdu = (dr >> 13) & 7;
    if (c->wdu == 0) {
        c->wdu = 1;   /* 000 is forbidden on the wire; snap to Monday */
    }
    c->month = ((dr >> 12) & 1) * 10 + stm32n6_rtc_unbcd((dr >> 8) & 0xff);
    c->date = stm32n6_rtc_unbcd(dr & 0xff);
    /* there is no hardware protection against incorrect initialization */
    if (c->month < 1 || c->month > 12) {
        c->month = 1;
    }
    if (c->date < 1 || c->date > 31) {
        c->date = 1;
    }
}

/*
 * Current RTC_SSR display value at virtual time now. Valid while no
 * reload deadline is pending (the event loop keeps that invariant).
 */
static uint64_t stm32n6_rtc_ss_at(Stm32n6RtcState *s, int64_t now)
{
    int64_t k;

    if (!s->counting || now <= s->ev_ns) {
        return s->ss_at_ev;
    }
    k = (now - s->ev_ns) / stm32n6_rtc_apre_ns(s);
    return (k > (int64_t)s->ss_at_ev) ? 0 : s->ss_at_ev - k;
}

static bool stm32n6_rtc_alarm_fields_match(Stm32n6RtcState *s, unsigned idx,
                                           const RtcCal *c)
{
    uint32_t a = s->alrmtime[idx];

    if (!(a & ALRM_MSK1) &&
        stm32n6_rtc_unbcd((ALRM_ST(a) << 4) | ALRM_SU(a)) != c->sec) {
        return false;
    }
    if (!(a & ALRM_MSK2) &&
        stm32n6_rtc_unbcd((ALRM_MNT(a) << 4) | ALRM_MNU(a)) != c->min) {
        return false;
    }
    if (!(a & ALRM_MSK3)) {
        unsigned h = stm32n6_rtc_unbcd((ALRM_HT(a) << 4) | ALRM_HU(a));

        if (s->cr & CR_FMT) {
            h %= 12;
            if (a & ALRM_PM) {
                h += 12;
            }
        }
        if (h != c->hour) {
            return false;
        }
    }
    if (!(a & ALRM_MSK4)) {
        uint32_t dv = (ALRM_DT(a) << 4) | ALRM_DU(a);

        if (a & ALRM_WDSEL) {
            /* WDSEL = 1: DU is the week day, DT[1:0] is don't care */
            if (stm32n6_rtc_unbcd(ALRM_DU(a)) != c->wdu) {
                return false;
            }
        } else if (stm32n6_rtc_unbcd(dv) != c->date) {
            return false;
        }
    }
    return true;
}

/*
 * Next alarm match in BCD mode: scan the bounded second window for a
 * field match, then solve the MASKSS subsecond comparison inside the
 * matching 1 s window. MASKSS == 0 fires on the second increment, so a
 * window that already started cannot re-arm (the boundary is in the past).
 */
static int64_t stm32n6_rtc_dl_alarm_bcd(Stm32n6RtcState *s, unsigned idx,
                                        int64_t now)
{
    unsigned prediv_s = PRER_PREDIV_S(s);
    int64_t tick = stm32n6_rtc_apre_ns(s);
    int64_t period_ns = tick * (prediv_s + 1);
    uint32_t flag = idx ? SR_ALRBF : SR_ALRAF;
    RtcCal tmp = s->cal;
    uint64_t ss_now = stm32n6_rtc_ss_at(s, now);
    int64_t win0 = now - (int64_t)(prediv_s - (uint32_t)ss_now) * tick;
    unsigned maskss = ALRMSSR_MASKSS(s->alrssr[idx]);
    unsigned mask, tgt;
    unsigned k;
    bool frozen;

    /* In BCD mode only SS[14:0] are compared; overflow bit 15 and
     * above are never compared (RM0486 61.6.17) */
    mask = (maskss >= 16) ? 0x7fffu : ((1u << maskss) - 1);
    tgt = ALRMSSR_SS(s->alrbinary[idx]) & mask;
    frozen = stm32n6_rtc_cal_at_max(&tmp);

    for (k = 0; k < ALARM_SCAN_SECONDS; k++) {
        int64_t win = win0 + (int64_t)k * period_ns;
        uint64_t upper;
        bool advanced = false;

        if (k > 0) {
            if (!frozen) {
                stm32n6_rtc_cal_add1(s, &tmp);
                advanced = true;
                if (stm32n6_rtc_cal_at_max(&tmp)) {
                    frozen = true;
                }
            }
        }
        if (!stm32n6_rtc_alarm_fields_match(s, idx, &tmp)) {
            if (frozen) {
                break;   /* calendar frozen at max: fields never change */
            }
            continue;
        }
        if (maskss == 0) {
            if (k == 0) {
                continue;   /* the second increment already happened */
            }
            if (!advanced) {
                break;      /* calendar frozen: seconds unit stops incrementing */
            }
            return win;
        }
        upper = (k == 0) ? ss_now : prediv_s;
        if (upper < tgt) {
            continue;       /* the masked value already passed */
        }
        {
            uint64_t v = upper - ((upper - tgt) & mask);
            int64_t t = win + (int64_t)(prediv_s - v) * tick;

            if (k == 0 && t <= now && (s->sr & flag)) {
                /* this window already armed the flag: look for the next */
                continue;
            }
            return t;
        }
    }
    return -1;
}

/*
 * Next alarm match in binary/mixed mode: compare the free-running SSR
 * against ALRxBINR masked by MASKSS (0: fire at the SSR reload; 1..31:
 * low MASKSS bits; >= 32: all 32 bits).
 */
static int64_t stm32n6_rtc_dl_alarm_bin(Stm32n6RtcState *s, unsigned idx,
                                        int64_t now)
{
    unsigned maskss = ALRMSSR_MASKSS(s->alrssr[idx]);
    uint32_t flag = idx ? SR_ALRBF : SR_ALRAF;
    uint64_t ss_now = stm32n6_rtc_ss_at(s, now);
    uint64_t tgt = s->alrbinary[idx];
    int64_t tick = stm32n6_rtc_apre_ns(s);
    uint64_t delta;

    if (maskss == 0) {
        return s->dl_reload;
    }
    if (maskss >= 32) {
        if (tgt > ss_now) {
            return -1;   /* only reachable after the next 32-bit reload */
        }
        delta = ss_now - tgt;
    } else {
        uint64_t mask = (1ull << maskss) - 1;

        tgt &= mask;
        if (ss_now < tgt) {
            return -1;
        }
        delta = (ss_now - tgt) & mask;
    }
    if (delta == 0 && (s->sr & flag)) {
        /* just fired at this instant: the next match is after the wrap */
        return -1;
    }
    return now + (int64_t)delta * tick;
}

static int64_t stm32n6_rtc_dl_alarm(Stm32n6RtcState *s, unsigned idx,
                                    int64_t now)
{
    uint32_t en = idx ? CR_ALRBE : CR_ALRAE;

    if (!s->counting || !(s->cr & en)) {
        return -1;
    }
    if (stm32n6_rtc_bin_mode(s) == 0) {
        return stm32n6_rtc_dl_alarm_bcd(s, idx, now);
    }
    return stm32n6_rtc_dl_alarm_bin(s, idx, now);
}

/* ck_wut period for the wake-up timer (RM0486 61.3.10). */
static int64_t stm32n6_rtc_wut_tick_ns(Stm32n6RtcState *s)
{
    unsigned sel = s->cr & CR_WUCKSEL_MASK;

    if (sel & 4) {
        /* ck_spre (1 Hz in BCD mode) or the BCDU-selected clock */
        return stm32n6_rtc_calendar_ns(s);
    }
    return muldiv64(stm32n6_rtc_apre_ns(s), 16 >> sel,
                    PRER_PREDIV_A(s) + 1);
}

static uint32_t stm32n6_rtc_wut_reload(Stm32n6RtcState *s)
{
    uint32_t wut = WUTR_WUT(s->wutr);
    unsigned sel = s->cr & CR_WUCKSEL_MASK;

    /* 17-bit mode: WUCKSEL[2:1] == 11 adds 2^16 to the reload value */
    if ((sel & 6) == 6) {
        wut += 0x10000;
    }
    return wut;
}

static bool stm32n6_rtc_alr_ssclr_active(Stm32n6RtcState *s, unsigned idx)
{
    return stm32n6_rtc_bin_mode(s) == 1 &&
           (s->alrssr[idx] & ALRMSSR_SSCLR) &&
           (s->cr & (idx ? CR_ALRBE : CR_ALRAE));
}

/*
 * Highest active SSCLR target not yet passed by the binary counter:
 * the counter reloads to 0xFFFFFFFF one ck_apre after reaching it.
 */
static bool stm32n6_rtc_ssclr_target(Stm32n6RtcState *s, uint32_t ss,
                                     uint32_t *target)
{
    bool found = false;
    uint32_t best = 0;
    unsigned idx;

    for (idx = 0; idx < 2; idx++) {
        uint32_t tgt = s->alrbinary[idx];

        if (!stm32n6_rtc_alr_ssclr_active(s, idx) || tgt > ss) {
            continue;
        }
        if (!found || tgt > best) {
            best = tgt;
            found = true;
        }
    }
    if (found) {
        *target = best;
    }
    return found;
}

static uint32_t stm32n6_rtc_ie_mask(Stm32n6RtcState *s)
{
    uint32_t ie = 0;

    if (s->cr & CR_ALRAIE) {
        ie |= SR_ALRAF;
    }
    if (s->cr & CR_ALRBIE) {
        ie |= SR_ALRBF;
    }
    if (s->cr & CR_WUTIE) {
        ie |= SR_WUTF;
    }
    if (s->cr & CR_TSIE) {
        ie |= SR_TSF | SR_TSOVF | SR_ITSF;
    }
    if (s->cr & CR_SSRUIE) {
        ie |= SR_SSRUF;
    }
    return ie;
}

static uint32_t stm32n6_rtc_secmask(Stm32n6RtcState *s)
{
    if (s->seccfgr & CFGR_SEC_GLOBAL) {
        return SR_FLAGS;
    }
    return ((s->seccfgr & CFGR_ALRA) ? (SR_ALRAF | SR_SSRUF) : 0) |
           ((s->seccfgr & CFGR_ALRB) ? SR_ALRBF : 0) |
           ((s->seccfgr & CFGR_WUT) ? SR_WUTF : 0) |
           ((s->seccfgr & CFGR_TS) ? (SR_TSF | SR_TSOVF | SR_ITSF) : 0);
}

static void stm32n6_rtc_update_irq(Stm32n6RtcState *s)
{
    uint32_t masked = s->sr & stm32n6_rtc_ie_mask(s);
    uint32_t secmask = stm32n6_rtc_secmask(s);

    qemu_set_irq(s->irq[STM32N6_RTC_IRQ_NONSECURE],
                 (masked & ~secmask) != 0);
    qemu_set_irq(s->irq[STM32N6_RTC_IRQ_SECURE], (masked & secmask) != 0);
}

/* Recompute derived deadlines from the anchor state. */
static void stm32n6_rtc_recompute(Stm32n6RtcState *s, int64_t now)
{
    int64_t tick = stm32n6_rtc_apre_ns(s);

    if (s->counting) {
        unsigned bin = stm32n6_rtc_bin_mode(s);
        unsigned bcdu = (s->icsr & ICSR_BCDU_MASK) >> ICSR_BCDU_SHIFT;

        if (bin == 0) {
            s->dl_reload = s->ev_ns + ((int64_t)s->ss_at_ev + 1) * tick;
            s->dl_cal = -1;
        } else {
            uint32_t ssc_target;

            if (stm32n6_rtc_ssclr_target(s, s->ss_at_ev, &ssc_target)) {
                s->dl_reload = s->ev_ns +
                    ((int64_t)(s->ss_at_ev - ssc_target) + 1) * tick;
            } else {
                s->dl_reload = s->ev_ns + ((int64_t)s->ss_at_ev + 1) * tick;
            }
            if (bin >= 2 && !s->cal_frozen) {
                uint32_t q = 1u << (bcdu + 8);
                uint32_t d = s->ss_at_ev % q;

                if (d == 0) {
                    d = q;
                }
                s->dl_cal = s->ev_ns + (int64_t)d * tick;
            } else {
                s->dl_cal = -1;
            }
        }
    } else {
        s->dl_reload = -1;
        s->dl_cal = -1;
    }

    if (s->counting && (s->cr & CR_WUTE)) {
        int64_t wt = stm32n6_rtc_wut_tick_ns(s);
        uint32_t oclr = WUTR_WUTOCLR(s->wutr);
        int64_t cnt = (int64_t)s->wu_cnt + 1; /* WUT + 1 ck_wut cycles */

        s->dl_wu_set = s->wu_ns + cnt * wt;
        s->dl_wu_clr = (oclr > 0 && oclr <= s->wu_cnt) ?
            s->wu_ns + (cnt - (int64_t)oclr) * wt : -1;
    } else {
        s->dl_wu_set = -1;
        s->dl_wu_clr = -1;
    }

    s->dl_alarm[0] = stm32n6_rtc_dl_alarm(s, 0, now);
    s->dl_alarm[1] = stm32n6_rtc_dl_alarm(s, 1, now);
}

static int64_t stm32n6_rtc_min_deadline(Stm32n6RtcState *s)
{
    int64_t d, m = INT64_MAX;
    const int64_t *dl[] = {
        &s->dl_reload, &s->dl_cal, &s->dl_wu_set, &s->dl_wu_clr,
        &s->dl_alarm[0], &s->dl_alarm[1], &s->dl_shpf_clr,
        &s->dl_recalpf_clr, &s->dl_alraf_clr, &s->dl_alrbf_clr,
    };
    unsigned i;

    for (i = 0; i < ARRAY_SIZE(dl); i++) {
        d = *dl[i];
        if (d >= 0 && d < m) {
            m = d;
        }
    }
    return (m == INT64_MAX) ? -1 : m;
}

/* Advance the lazy counter anchor to time t without crossing a reload. */
static void stm32n6_rtc_roll(Stm32n6RtcState *s, int64_t t)
{
    int64_t tick = stm32n6_rtc_apre_ns(s);
    int64_t k;

    if (!s->counting || t <= s->ev_ns) {
        return;
    }
    k = (t - s->ev_ns) / tick;
    if (k > (int64_t)s->ss_at_ev + 1) {
        k = (int64_t)s->ss_at_ev + 1;
    }
    s->ss_at_ev -= (uint32_t)k;
    /*
     * Keep the tick grid phase: ev_ns moves to the last ck_apre boundary
     * at or before t, so ss_at(t) still reads the updated value and the
     * next reload/alarm deadline stays aligned with the original phase.
     */
    s->ev_ns += k * tick;
}

/*
 * Process every event whose deadline has come, in deadline order, up to
 * virtual time 'now'. Must be called before any register access.
 */
static void stm32n6_rtc_process(Stm32n6RtcState *s, int64_t now)
{
    bool flags_changed = false;
    bool progress = true;

    while (progress) {
        int64_t m = stm32n6_rtc_min_deadline(s);

        progress = false;
        if (m < 0 || m > now) {
            break;
        }
        if (s->counting) {
            stm32n6_rtc_roll(s, m);
        }

        /* alarm flags first: they can coincide with the reload tick */
        if (s->dl_alarm[0] >= 0 && s->dl_alarm[0] == m) {
            s->sr |= SR_ALRAF;
            s->dl_alarm[0] = -1;
            if (s->cr & CR_ALRAFCLR) {
                s->dl_alraf_clr = m + stm32n6_rtc_apre_ns(s);
            }
            flags_changed = true;
            progress = true;
        }
        if (s->dl_alarm[1] >= 0 && s->dl_alarm[1] == m) {
            s->sr |= SR_ALRBF;
            s->dl_alarm[1] = -1;
            if (s->cr & CR_ALRBFCLR) {
                s->dl_alrbf_clr = m + stm32n6_rtc_apre_ns(s);
            }
            flags_changed = true;
            progress = true;
        }
        if (s->counting && s->dl_reload >= 0 && s->dl_reload == m) {
            unsigned bin = stm32n6_rtc_bin_mode(s);

            if (bin == 0) {
                stm32n6_rtc_cal_add1(s, &s->cal);
                s->ss_at_ev = PRER_PREDIV_S(s);
            } else {
                bool ssclr = stm32n6_rtc_alr_ssclr_active(s, 0) ||
                             stm32n6_rtc_alr_ssclr_active(s, 1);

                s->ss_at_ev = 0xffffffffu;
                if (!ssclr) {
                    s->sr |= SR_SSRUF;
                    flags_changed = true;
                }
            }
            s->ev_ns = m;
            progress = true;
        }
        if (s->counting && s->dl_cal >= 0 && s->dl_cal == m) {
            stm32n6_rtc_cal_add1(s, &s->cal);
            progress = true;
        }
        if (s->counting && s->dl_wu_set >= 0 && s->dl_wu_set == m) {
            s->sr |= SR_WUTF;
            s->wu_ns = m;
            s->wu_cnt = stm32n6_rtc_wut_reload(s);
            flags_changed = true;
            progress = true;
        }
        if (s->counting && s->dl_wu_clr >= 0 && s->dl_wu_clr == m) {
            s->sr &= ~SR_WUTF;
            s->dl_wu_clr = -1;
            flags_changed = true;
            progress = true;
        }
        if (s->dl_shpf_clr >= 0 && s->dl_shpf_clr == m) {
            s->icsr &= ~ICSR_SHPF;
            s->dl_shpf_clr = -1;
            progress = true;
        }
        if (s->dl_recalpf_clr >= 0 && s->dl_recalpf_clr == m) {
            s->icsr &= ~ICSR_RECALPF;
            s->dl_recalpf_clr = -1;
            progress = true;
        }
        if (s->dl_alraf_clr >= 0 && s->dl_alraf_clr == m) {
            s->sr &= ~SR_ALRAF;
            s->dl_alraf_clr = -1;
            flags_changed = true;
            progress = true;
        }
        if (s->dl_alrbf_clr >= 0 && s->dl_alrbf_clr == m) {
            s->sr &= ~SR_ALRBF;
            s->dl_alrbf_clr = -1;
            flags_changed = true;
            progress = true;
        }

        stm32n6_rtc_recompute(s, m);
        if (flags_changed) {
            stm32n6_rtc_update_irq(s);
            flags_changed = false;
        }
    }
}

static void stm32n6_rtc_advance(Stm32n6RtcState *s)
{
    stm32n6_rtc_process(s, stm32n6_rtc_now());
}

static void stm32n6_rtc_tick(void *opaque)
{
    Stm32n6RtcState *s = STM32N6_RTC(opaque);

    stm32n6_rtc_advance(s);
    stm32n6_rtc_rearm(s);
}

static void stm32n6_rtc_rearm(Stm32n6RtcState *s)
{
    int64_t m = stm32n6_rtc_min_deadline(s);

    if (m < 0) {
        timer_del(s->timer);
    } else {
        timer_mod(s->timer, m);
    }
}

/* ---- protection helpers --------------------------------------------- */

static uint8_t stm32n6_rtc_wpr_next(uint8_t state, uint32_t v)
{
    v &= 0xffu;
    if ((state == 0 || state == 2) && v == WPR_KEY1) {
        return 1;
    }
    if (state == 1 && v == WPR_KEY2) {
        return 2;
    }
    /* an incorrect key reactivates the write protection */
    return 0;
}

static uint32_t stm32n6_rtc_grp_bit(enum RtcProtGroup grp)
{
    switch (grp) {
    case GRP_INIT: return CFGR_INIT;
    case GRP_CAL:  return CFGR_CAL;
    case GRP_TS:   return CFGR_TS;
    case GRP_WUT:  return CFGR_WUT;
    case GRP_ALRB: return CFGR_ALRB;
    case GRP_ALRA: return CFGR_ALRA;
    default:       return 0;
    }
}

/*
 * RM0486 61.3.4/61.3.5: a denied access never faults; a denied write is
 * dropped and a read-protected register reads as 0. exempt_sec /
 * exempt_priv list the registers still readable while the global SEC /
 * PRIV bit is set (reads only: a write always needs the global check).
 */
static bool stm32n6_rtc_access_ok(Stm32n6RtcState *s, MemTxAttrs attrs,
                                  bool write, enum RtcProtGroup grp,
                                  bool exempt_sec, bool exempt_priv)
{
    if (!attrs.secure) {
        if (s->seccfgr & CFGR_SEC_GLOBAL) {
            if (write || !exempt_sec) {
                return false;
            }
        } else if (grp != GRP_ANY && (s->seccfgr & stm32n6_rtc_grp_bit(grp))) {
            return false;
        }
    }
    if (attrs.user) {
        if (s->privcfgr & CFGR_SEC_GLOBAL) {
            if (write || !exempt_priv) {
                return false;
            }
        } else if (grp != GRP_ANY &&
                   (s->privcfgr & stm32n6_rtc_grp_bit(grp))) {
            return false;
        }
    }
    return true;
}

/*
 * Per-bit write mask for RTC_SECCFGR / RTC_PRIVCFGR when the opposite
 * protection configuration denies the access: the global bit protects
 * every field, dedicated bits protect their counterpart field only.
 */
static uint32_t stm32n6_rtc_cfgr_allow(uint32_t prot)
{
    uint32_t allow = CFGR_WMASK;

    if (prot & CFGR_SEC_GLOBAL) {
        return 0;
    }
    if (prot & CFGR_INIT) {
        allow &= ~CFGR_INIT;
    }
    if (prot & CFGR_CAL) {
        allow &= ~CFGR_CAL;
    }
    if (prot & CFGR_TS) {
        allow &= ~CFGR_TS;
    }
    if (prot & CFGR_WUT) {
        allow &= ~CFGR_WUT;
    }
    if (prot & CFGR_ALRB) {
        allow &= ~CFGR_ALRB;
    }
    if (prot & CFGR_ALRA) {
        allow &= ~CFGR_ALRA;
    }
    return allow;
}

/* per-bit SR read protection against the requesting security space */
static uint32_t stm32n6_rtc_sr_deny(Stm32n6RtcState *s, MemTxAttrs attrs)
{
    uint32_t deny = 0;

    if (!attrs.secure) {
        if (s->seccfgr & CFGR_SEC_GLOBAL) {
            return SR_FLAGS;
        }
        deny |= (s->seccfgr & CFGR_ALRA) ? (SR_ALRAF | SR_SSRUF) : 0;
        deny |= (s->seccfgr & CFGR_ALRB) ? SR_ALRBF : 0;
        deny |= (s->seccfgr & CFGR_WUT) ? SR_WUTF : 0;
        deny |= (s->seccfgr & CFGR_TS) ? (SR_TSF | SR_TSOVF | SR_ITSF) : 0;
    }
    if (attrs.user) {
        if (s->privcfgr & CFGR_SEC_GLOBAL) {
            return SR_FLAGS;
        }
        deny |= (s->privcfgr & CFGR_ALRA) ? (SR_ALRAF | SR_SSRUF) : 0;
        deny |= (s->privcfgr & CFGR_ALRB) ? SR_ALRBF : 0;
        deny |= (s->privcfgr & CFGR_WUT) ? SR_WUTF : 0;
        deny |= (s->privcfgr & CFGR_TS) ? (SR_TSF | SR_TSOVF | SR_ITSF) : 0;
    }
    return deny;
}

/* ---- calendar shadow registers -------------------------------------- */

static void stm32n6_rtc_shadow_sync(Stm32n6RtcState *s, int64_t now)
{
    uint64_t ss = stm32n6_rtc_ss_at(s, now);

    s->shadow_ssr = (uint32_t)ss;
    s->shadow_tr = stm32n6_rtc_enc_tr(s, &s->cal);
    s->shadow_dr = stm32n6_rtc_enc_dr(&s->cal);
    /* RSF is held clear while a shift is pending, in bypass mode or
     * while the counters are stopped in initialization mode */
    if (!(s->icsr & ICSR_SHPF) && !(s->cr & CR_BYPSHAD) && s->counting) {
        s->icsr |= ICSR_RSF;
    }
}

/* ---- MMIO ----------------------------------------------------------- */

static uint64_t stm32n6_rtc_read_raw(void *opaque, hwaddr offset,
                                     uint64_t size, MemTxAttrs attrs)
{
    Stm32n6RtcState *s = STM32N6_RTC(opaque);
    int64_t now = stm32n6_rtc_now();
    uint32_t v;

    stm32n6_rtc_advance(s);

    switch (offset) {
    case STM32N6_RTC_TR:
        if (!stm32n6_rtc_access_ok(s, attrs, false, GRP_ANY, true, true)) {
            return 0;
        }
        if (s->cr & CR_BYPSHAD) {
            return stm32n6_rtc_enc_tr(s, &s->cal);
        }
        stm32n6_rtc_shadow_sync(s, now);
        return s->shadow_tr;
    case STM32N6_RTC_DR:
        if (!stm32n6_rtc_access_ok(s, attrs, false, GRP_ANY, true, true)) {
            return 0;
        }
        if (s->cr & CR_BYPSHAD) {
            return stm32n6_rtc_enc_dr(&s->cal);
        }
        stm32n6_rtc_shadow_sync(s, now);
        return s->shadow_dr;
    case STM32N6_RTC_SSR:
        if (!stm32n6_rtc_access_ok(s, attrs, false, GRP_ANY, true, true)) {
            return 0;
        }
        if (s->cr & CR_BYPSHAD) {
            return (uint32_t)stm32n6_rtc_ss_at(s, now);
        }
        stm32n6_rtc_shadow_sync(s, now);
        return s->shadow_ssr;
    case STM32N6_RTC_ICSR:
        if (!stm32n6_rtc_access_ok(s, attrs, false, GRP_ANY, false, false)) {
            return 0;
        }
        v = s->icsr & (ICSR_RECALPF | ICSR_BCDU_MASK | ICSR_BIN_MASK |
                       ICSR_INIT | ICSR_INITF | ICSR_RSF | ICSR_SHPF |
                       ICSR_RESERVED);
        if (s->cal.year != 0) {
            v |= ICSR_INITS;
        }
        if (!(s->cr & CR_WUTE)) {
            v |= ICSR_WUTWF;
        }
        return v;
    case STM32N6_RTC_PRER:
        return stm32n6_rtc_access_ok(s, attrs, false, GRP_ANY, true, true) ?
               s->prer : 0;
    case STM32N6_RTC_WUTR:
        return stm32n6_rtc_access_ok(s, attrs, false, GRP_WUT, false, false) ?
               s->wutr : 0;
    case STM32N6_RTC_CR:
        if (!stm32n6_rtc_access_ok(s, attrs, false, GRP_ANY, false, false)) {
            return 0;
        }
        return s->cr & ~(CR_SUB1H | CR_ADD1H);   /* these read as 0 */
    case STM32N6_RTC_PRIVCFGR:
        return s->privcfgr;
    case STM32N6_RTC_SECCFGR:
        return s->seccfgr;
    case STM32N6_RTC_WPR:
        return 0;
    case STM32N6_RTC_CALR:
        return stm32n6_rtc_access_ok(s, attrs, false, GRP_ANY, true, true) ?
               s->calr : 0;
    case STM32N6_RTC_SHIFTR:
        return 0;                                /* write-only */
    case STM32N6_RTC_TSTR:
        return stm32n6_rtc_access_ok(s, attrs, false, GRP_TS, false, false) ?
               s->tstr : 0;
    case STM32N6_RTC_TSDR:
        return stm32n6_rtc_access_ok(s, attrs, false, GRP_TS, false, false) ?
               s->tsdr : 0;
    case STM32N6_RTC_TSSSR:
        return stm32n6_rtc_access_ok(s, attrs, false, GRP_TS, false, false) ?
               s->tsssr : 0;
    case STM32N6_RTC_ALRMAR:
        return stm32n6_rtc_access_ok(s, attrs, false, GRP_ALRA, false, false) ?
               s->alrmtime[0] : 0;
    case STM32N6_RTC_ALRMASSR:
        if (!stm32n6_rtc_access_ok(s, attrs, false, GRP_ALRA, false, false)) {
            return 0;
        }
        return s->alrssr[0] | (s->alrbinary[0] & 0x7fffu);
    case STM32N6_RTC_ALRMBR:
        return stm32n6_rtc_access_ok(s, attrs, false, GRP_ALRB, false, false) ?
               s->alrmtime[1] : 0;
    case STM32N6_RTC_ALRMBSSR:
        if (!stm32n6_rtc_access_ok(s, attrs, false, GRP_ALRB, false, false)) {
            return 0;
        }
        return s->alrssr[1] | (s->alrbinary[1] & 0x7fffu);
    case STM32N6_RTC_SR:
        return s->sr & SR_FLAGS & ~stm32n6_rtc_sr_deny(s, attrs);
    case STM32N6_RTC_MISR:
        if (!stm32n6_rtc_access_ok(s, attrs, false, GRP_ANY, true, false)) {
            return 0;
        }
        return (s->sr & stm32n6_rtc_ie_mask(s)) & ~stm32n6_rtc_secmask(s);
    case STM32N6_RTC_SMISR:
        if (!stm32n6_rtc_access_ok(s, attrs, false, GRP_ANY, false, false)) {
            return 0;
        }
        return (s->sr & stm32n6_rtc_ie_mask(s)) & stm32n6_rtc_secmask(s);
    case STM32N6_RTC_SCR:
        return 0;                                /* write-only */
    case STM32N6_RTC_ALRABINR:
        if (!stm32n6_rtc_access_ok(s, attrs, false, GRP_ALRA, false, false)) {
            return 0;
        }
        return s->alrbinary[0];
    case STM32N6_RTC_ALRBBINR:
        if (!stm32n6_rtc_access_ok(s, attrs, false, GRP_ALRB, false, false)) {
            return 0;
        }
        return s->alrbinary[1];
    default:
        qemu_log_mask(LOG_UNIMP, "%s: unimplemented read at 0x%"
                      HWADDR_PRIx "\n", __func__, offset);
        return 0;
    }
}

static void stm32n6_rtc_set_init(Stm32n6RtcState *s, bool enter, int64_t now)
{
    if (enter) {
        stm32n6_rtc_roll(s, now);
        s->counting = false;
        s->icsr |= ICSR_INIT | ICSR_INITF;
        s->icsr &= ~ICSR_RSF;
        stm32n6_rtc_recompute(s, now);
    } else {
        unsigned bin = stm32n6_rtc_bin_mode(s);

        /* the counters restart from the shadow register content */
        stm32n6_rtc_dec_tr(s, s->shadow_tr, &s->cal);
        stm32n6_rtc_dec_dr(s->shadow_dr, &s->cal);
        s->cal_frozen = false;
        s->ss_at_ev = (bin == 0) ? PRER_PREDIV_S(s) : 0xffffffffu;
        s->ev_ns = now;
        s->counting = true;
        s->icsr &= ~(ICSR_INIT | ICSR_INITF | ICSR_RSF);
        if (s->cr & CR_WUTE) {
            s->wu_ns = now;
            s->wu_cnt = stm32n6_rtc_wut_reload(s);
        }
        stm32n6_rtc_recompute(s, now);
    }
}

static void stm32n6_rtc_write_raw(void *opaque, hwaddr offset,
                                  uint64_t value, unsigned size,
                                  MemTxAttrs attrs)
{
    Stm32n6RtcState *s = STM32N6_RTC(opaque);
    int64_t now = stm32n6_rtc_now();
    uint32_t v = value;

    stm32n6_rtc_advance(s);

    switch (offset) {
    case STM32N6_RTC_TR:
        if (WPR_INIT_STATE(s) != 2 ||
            !stm32n6_rtc_access_ok(s, attrs, true, GRP_INIT, false, false) ||
            !(s->icsr & ICSR_INITF)) {
            qemu_log_mask(LOG_GUEST_ERROR, "%s: RTC_TR write outside "
                          "unlocked initialization mode\n", __func__);
            break;
        }
        s->shadow_tr = v;
        stm32n6_rtc_dec_tr(s, v, &s->cal);
        break;
    case STM32N6_RTC_DR:
        if (WPR_INIT_STATE(s) != 2 ||
            !stm32n6_rtc_access_ok(s, attrs, true, GRP_INIT, false, false) ||
            !(s->icsr & ICSR_INITF)) {
            qemu_log_mask(LOG_GUEST_ERROR, "%s: RTC_DR write outside "
                          "unlocked initialization mode\n", __func__);
            break;
        }
        s->shadow_dr = v;
        stm32n6_rtc_dec_dr(v, &s->cal);
        break;
    case STM32N6_RTC_SSR:
        break;   /* read-only */
    case STM32N6_RTC_WPR:
        /*
         * The unlock sequence must be written in the privilege/security
         * mode of the group it unlocks; a denied write is ignored
         * without touching the corresponding state machine.
         */
        if (stm32n6_rtc_access_ok(s, attrs, true, GRP_INIT, false, false)) {
            uint8_t st = stm32n6_rtc_wpr_next(WPR_INIT_STATE(s), v);

            s->wpr_state = (s->wpr_state & 0xf0u) | st;
        }
        if (stm32n6_rtc_access_ok(s, attrs, true, GRP_CAL, false, false)) {
            uint8_t st = stm32n6_rtc_wpr_next(WPR_CAL_STATE(s), v);

            s->wpr_state = (s->wpr_state & 0x0fu) | (st << 4);
        }
        break;
    case STM32N6_RTC_ICSR:
        {
            uint32_t cur_init = s->icsr & ICSR_INIT;
            uint32_t old_wr = s->icsr & ICSR_WRITABLE;
            uint32_t wr = v & ICSR_WRITABLE;
            bool can_init = WPR_INIT_STATE(s) == 2 &&
                            stm32n6_rtc_access_ok(s, attrs, true, GRP_INIT,
                                                  false, false);

            if ((old_wr ^ wr) & ICSR_WRITABLE) {
                if (!can_init) {
                    qemu_log_mask(LOG_GUEST_ERROR, "%s: RTC_ICSR "
                                  "protected write dropped\n", __func__);
                    wr = old_wr;
                } else if (!(s->icsr & ICSR_INITF)) {
                    /* BIN/BCDU are programmed in initialization mode */
                    wr = (wr & ICSR_INIT) | (old_wr & ~ICSR_INIT);
                }
            }
            s->icsr = (s->icsr & ~ICSR_WRITABLE) | wr;
            /*
             * RSF: rc_w0 (cleared by a software write of 0), only when
             * the write passes the global SEC/PRIV gate.
             */
            if (!(v & ICSR_RSF) &&
                stm32n6_rtc_access_ok(s, attrs, true, GRP_ANY,
                                       false, false)) {
                s->icsr &= ~ICSR_RSF;
            }
            if ((s->icsr & ICSR_INIT) != cur_init) {
                stm32n6_rtc_set_init(s, s->icsr & ICSR_INIT, now);
            }
        }
        break;
    case STM32N6_RTC_PRER:
        if (WPR_INIT_STATE(s) != 2 ||
            !stm32n6_rtc_access_ok(s, attrs, true, GRP_INIT, false, false) ||
            !(s->icsr & ICSR_INITF)) {
            qemu_log_mask(LOG_GUEST_ERROR, "%s: RTC_PRER write outside "
                          "unlocked initialization mode\n", __func__);
            break;
        }
        s->prer = v & 0x007f7fffu;
        break;
    case STM32N6_RTC_WUTR:
        if (!stm32n6_rtc_access_ok(s, attrs, true, GRP_WUT, false, false)) {
            break;
        }
        if (s->cr & CR_WUTE) {
            qemu_log_mask(LOG_GUEST_ERROR, "%s: RTC_WUTR write while "
                          "WUTWF = 0\n", __func__);
            break;
        }
        s->wutr = v;
        break;
    case STM32N6_RTC_CR:
        {
            bool unlocked = WPR_CAL_STATE(s) == 2;
            uint32_t wute_old = s->cr & CR_WUTE;
            uint32_t alr_old = s->cr & (CR_ALRAE | CR_ALRBE);
            uint32_t allow = ~0u;

            /* per-field security / privilege groups drop denied fields */
            if (!stm32n6_rtc_access_ok(s, attrs, true, GRP_ANY,
                                       false, false)) {
                allow = 0;
            }
            if (!stm32n6_rtc_access_ok(s, attrs, true, GRP_INIT,
                                       false, false)) {
                allow &= ~CR_FMT;
            }
            if (WPR_INIT_STATE(s) != 2) {
                allow &= ~CR_FMT;
            }
            if (!unlocked ||
                !stm32n6_rtc_access_ok(s, attrs, true, GRP_CAL,
                                       false, false)) {
                allow &= ~(CR_SUB1H | CR_ADD1H | CR_REFCKON);
            }
            if (!stm32n6_rtc_access_ok(s, attrs, true, GRP_ALRA,
                                       false, false)) {
                allow &= ~(CR_ALRAE | CR_ALRAIE | CR_ALRAFCLR | CR_SSRUIE);
            }
            if (!stm32n6_rtc_access_ok(s, attrs, true, GRP_ALRB,
                                       false, false)) {
                allow &= ~(CR_ALRBE | CR_ALRBIE | CR_ALRBFCLR);
            }
            if (!stm32n6_rtc_access_ok(s, attrs, true, GRP_WUT,
                                       false, false)) {
                allow &= ~(CR_WUTE | CR_WUTIE | CR_WUCKSEL_MASK);
            }
            if (!stm32n6_rtc_access_ok(s, attrs, true, GRP_TS,
                                       false, false)) {
                allow &= ~(CR_TAMPTS | CR_ITSE | CR_TSE | CR_TSIE |
                           CR_TSEDGE);
            }
            v &= allow;
            if (!(s->icsr & ICSR_INITF)) {
                v &= ~(CR_FMT | CR_REFCKON);   /* initialization-mode bits */
            }
            if ((s->cr & CR_WUTE) && ((v ^ s->cr) & CR_WUCKSEL_MASK)) {
                /* WUCKSEL can change only with WUTE = 0 and WUTWF = 1 */
                v &= ~CR_WUCKSEL_MASK;
            }
            if (!(s->cr & CR_REFCKON) && (v & CR_REFCKON)) {
                qemu_log_mask(LOG_UNIMP, "%s: RTC_REFCKON reference clock "
                              "detection not modelled\n", __func__);
            }
            /* daylight saving: pulse bits, always read as 0 */
            if ((v & CR_ADD1H) && !(v & CR_SUB1H) && s->counting) {
                s->cal.hour = (s->cal.hour + 1) % 24;
            } else if ((v & CR_SUB1H) && s->counting && s->cal.hour != 0) {
                s->cal.hour--;
            }
            s->cr = (s->cr & ~(allow | CR_SUB1H | CR_ADD1H)) |
                    (v & ~(CR_SUB1H | CR_ADD1H));
            if ((wute_old ^ (s->cr & CR_WUTE)) && (s->cr & CR_WUTE)) {
                s->wu_ns = now;
                s->wu_cnt = stm32n6_rtc_wut_reload(s);
            }
            if ((alr_old ^ s->cr) & (CR_ALRAE | CR_ALRBE)) {
                /* alarm reprogram: clear stale pending auto-clears */
                if (!(s->cr & CR_ALRAE)) {
                    s->dl_alraf_clr = -1;
                }
                if (!(s->cr & CR_ALRBE)) {
                    s->dl_alrbf_clr = -1;
                }
            }
        }
        break;
    case STM32N6_RTC_PRIVCFGR:
        {
            uint32_t allow = CFGR_WMASK;

            if (attrs.user) {
                qemu_log_mask(LOG_GUEST_ERROR, "%s: RTC_PRIVCFGR "
                              "unprivileged write dropped\n", __func__);
                break;
            }
            if (!attrs.secure) {
                allow = stm32n6_rtc_cfgr_allow(s->seccfgr);
            }
            s->privcfgr = v & allow;
        }
        stm32n6_rtc_update_irq(s);
        break;
    case STM32N6_RTC_SECCFGR:
        {
            uint32_t allow = CFGR_WMASK;

            if (!attrs.secure) {
                qemu_log_mask(LOG_GUEST_ERROR, "%s: RTC_SECCFGR "
                              "nonsecure write dropped\n", __func__);
                break;
            }
            if (attrs.user) {
                allow = stm32n6_rtc_cfgr_allow(s->privcfgr);
            }
            s->seccfgr = v & allow;
        }
        stm32n6_rtc_update_irq(s);
        break;
    case STM32N6_RTC_CALR:
        {
            int64_t old_tick;

            if (WPR_CAL_STATE(s) != 2 ||
                !stm32n6_rtc_access_ok(s, attrs, true, GRP_CAL,
                                       false, false)) {
                break;
            }
            if (s->icsr & ICSR_RECALPF) {
                qemu_log_mask(LOG_GUEST_ERROR, "%s: RTC_CALR write while "
                              "RECALPF = 1\n", __func__);
                break;
            }
            /*
             * Anchor the lazy counter at the write instant under the old
             * calibration tick before switching to the new one, otherwise
             * the old anchor would be reinterpreted with the new period.
             */
            old_tick = stm32n6_rtc_apre_ns(s);
            stm32n6_rtc_roll(s, now);
            s->calr = v & (CALR_CALP | CALR_CALW8 | CALR_CALW16 | CALR_LPCAL |
                           CALR_CALM_MASK);
            s->icsr |= ICSR_RECALPF;
            /* the new settings are taken into account within 3 ck_apre */
            s->dl_recalpf_clr = now + 3 * old_tick;
        }
        break;
    case STM32N6_RTC_SHIFTR:
        if (WPR_CAL_STATE(s) != 2 ||
            !stm32n6_rtc_access_ok(s, attrs, true, GRP_CAL, false, false)) {
            break;
        }
        if (s->icsr & ICSR_SHPF) {
            break;   /* a shift is already pending */
        }
        if (s->counting) {
            uint32_t subfs = v & 0x7fffu;

            /* anchor at the write instant so ADD1S works on the SSR now */
            stm32n6_rtc_roll(s, now);
            /* adding to the down-counter delays the clock */
            s->ss_at_ev += subfs;
            if ((v & BIT(31)) && stm32n6_rtc_bin_mode(s) == 0) {
                uint32_t period = PRER_PREDIV_S(s) + 1;

                if (s->ss_at_ev >= period) {
                    /* SSR addition crossed a full second: subtract it */
                    s->ss_at_ev -= period;
                } else {
                    /* ADD1S advances the calendar by one second net */
                    stm32n6_rtc_cal_add1(s, &s->cal);
                }
            }
        }
        s->icsr |= ICSR_SHPF;
        s->icsr &= ~ICSR_RSF;   /* wait for RSF again after the shift */
        s->dl_shpf_clr = now + 2 * stm32n6_rtc_apre_ns(s);
        break;
    case STM32N6_RTC_ALRMAR:
    case STM32N6_RTC_ALRMBR:
        {
            unsigned idx = (offset == STM32N6_RTC_ALRMBR);

            if (!stm32n6_rtc_access_ok(s, attrs, true,
                                       idx ? GRP_ALRB : GRP_ALRA,
                                       false, false)) {
                break;
            }
            if (s->cr & (idx ? CR_ALRBE : CR_ALRAE)) {
                qemu_log_mask(LOG_GUEST_ERROR, "%s: alarm write while "
                              "the alarm is enabled\n", __func__);
                break;
            }
            s->alrmtime[idx] = v;
        }
        break;
    case STM32N6_RTC_ALRMASSR:
    case STM32N6_RTC_ALRMBSSR:
        {
            unsigned idx = (offset == STM32N6_RTC_ALRMBSSR);

            if (!stm32n6_rtc_access_ok(s, attrs, true,
                                       idx ? GRP_ALRB : GRP_ALRA,
                                       false, false)) {
                break;
            }
            if (s->cr & (idx ? CR_ALRBE : CR_ALRAE)) {
                qemu_log_mask(LOG_GUEST_ERROR, "%s: alarm subsecond write "
                              "while the alarm is enabled\n", __func__);
                break;
            }
            s->alrssr[idx] = v & ALRMSSR_WMASK;
            s->alrbinary[idx] = (s->alrbinary[idx] & 0xffff8000u) |
                                (v & ALRMSSR_SS(v));
        }
        break;
    case STM32N6_RTC_ALRABINR:
    case STM32N6_RTC_ALRBBINR:
        {
            unsigned idx = (offset == STM32N6_RTC_ALRBBINR);

            if (!stm32n6_rtc_access_ok(s, attrs, true,
                                       idx ? GRP_ALRB : GRP_ALRA,
                                       false, false)) {
                break;
            }
            if (s->cr & (idx ? CR_ALRBE : CR_ALRAE)) {
                qemu_log_mask(LOG_GUEST_ERROR, "%s: alarm binary write "
                              "while the alarm is enabled\n", __func__);
                break;
            }
            s->alrbinary[idx] = v;
        }
        break;
    case STM32N6_RTC_SCR:
        {
            uint32_t okmask = 0;

            if (stm32n6_rtc_access_ok(s, attrs, true, GRP_ALRA,
                                      false, false)) {
                okmask |= SCR_CALRAF | SCR_CSSRUF;
            }
            if (stm32n6_rtc_access_ok(s, attrs, true, GRP_ALRB,
                                      false, false)) {
                okmask |= SCR_CALRBF;
            }
            if (stm32n6_rtc_access_ok(s, attrs, true, GRP_WUT,
                                      false, false)) {
                okmask |= SCR_CWUTF;
            }
            if (stm32n6_rtc_access_ok(s, attrs, true, GRP_TS,
                                      false, false)) {
                okmask |= SCR_CTSF | SCR_CTSOVF | SCR_CITSF;
            }
            v &= okmask;
            if (v & SCR_CALRAF) {
                s->sr &= ~SR_ALRAF;
            }
            if (v & SCR_CALRBF) {
                s->sr &= ~SR_ALRBF;
            }
            if (v & SCR_CWUTF) {
                s->sr &= ~SR_WUTF;
            }
            if (v & SCR_CTSF) {
                s->sr &= ~SR_TSF;
                /* the timestamp registers are cleared with TSF */
                s->tstr = 0;
                s->tsdr = 0;
                s->tsssr = 0;
            }
            if (v & SCR_CTSOVF) {
                s->sr &= ~SR_TSOVF;
            }
            if (v & SCR_CITSF) {
                s->sr &= ~SR_ITSF;
            }
            if (v & SCR_CSSRUF) {
                s->sr &= ~SR_SSRUF;
            }
        }
        break;
    case STM32N6_RTC_TSTR:
    case STM32N6_RTC_TSDR:
    case STM32N6_RTC_TSSSR:
    case STM32N6_RTC_SR:
    case STM32N6_RTC_MISR:
    case STM32N6_RTC_SMISR:
        break;   /* read-only registers: writes have no effect */
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "%s: bad write offset 0x%"
                      HWADDR_PRIx "\n", __func__, offset);
        break;
    }

    stm32n6_rtc_recompute(s, now);
    stm32n6_rtc_update_irq(s);
    stm32n6_rtc_rearm(s);
}

/* "ts" input: RTC_TS timestamp pin, TSEDGE-selected active edge */
static void stm32n6_rtc_ts_irq(void *opaque, int n, int level)
{
    Stm32n6RtcState *s = STM32N6_RTC(opaque);
    int64_t now = stm32n6_rtc_now();
    bool active;

    if (n != 0) {
        return;
    }
    stm32n6_rtc_advance(s);
    active = (s->cr & CR_TSEDGE) ? (level == 0) : (level != 0);
    if (!active || !(s->cr & CR_TSE)) {
        return;
    }
    if (s->sr & SR_TSF) {
        s->sr |= SR_TSOVF;
    } else {
        s->tstr = stm32n6_rtc_enc_tr(s, &s->cal);
        s->tsdr = stm32n6_rtc_enc_dr(&s->cal);
        s->tsssr = (uint32_t)stm32n6_rtc_ss_at(s, now);
        s->sr |= SR_TSF;
    }
    stm32n6_rtc_recompute(s, now);
    stm32n6_rtc_update_irq(s);
    stm32n6_rtc_rearm(s);
}

/*
 * This tree's MemoryRegionOps contract: MemTxResult with a value
 * out-parameter. Denied secure/privilege accesses are not reported as
 * bus errors: RM0486 defines them as reads-as-zero / dropped writes
 * (see the protection helpers), so every handled access returns
 * MEMTX_OK.
 */
static MemTxResult stm32n6_rtc_read(void *opaque, hwaddr addr,
                                    uint64_t *data, unsigned size,
                                    MemTxAttrs attrs)
{
    *data = stm32n6_rtc_read_raw(opaque, addr, size, attrs);
    return MEMTX_OK;
}

static MemTxResult stm32n6_rtc_write(void *opaque, hwaddr addr,
                                     uint64_t value, unsigned size,
                                     MemTxAttrs attrs)
{
    stm32n6_rtc_write_raw(opaque, addr, value, size, attrs);
    return MEMTX_OK;
}

static const MemoryRegionOps stm32n6_rtc_ops = {
    .read_with_attrs = stm32n6_rtc_read,
    .write_with_attrs = stm32n6_rtc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
        .unaligned = false,
    },
    .impl = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

static void stm32n6_rtc_reset_hold(Object *obj, ResetType type)
{
    Stm32n6RtcState *s = STM32N6_RTC(obj);
    int64_t now = stm32n6_rtc_now();

    /*
     * Backup-domain power loss is not modelled: the backup-domain reset
     * values below are applied on every system reset (RM0486: TR, DR and
     * the SSR shadow reset with the system, the calendar and control
     * registers survive; keeping one reset level is the documented
     * simplification).
     */
    s->icsr = ICSR_RESERVED;   /* 0x00000007: WUTWF and reserved bits */
    s->prer = STM32N6_RTC_PRER_RESET;
    s->wutr = STM32N6_RTC_WUTR_RESET;
    s->cr = 0;
    s->privcfgr = 0;
    s->seccfgr = 0;
    s->calr = 0;
    s->alrmtime[0] = 0;
    s->alrmtime[1] = 0;
    s->alrssr[0] = 0;
    s->alrssr[1] = 0;
    s->alrbinary[0] = 0;
    s->alrbinary[1] = 0;
    s->sr = 0;
    s->tstr = 0;
    s->tsdr = 0;
    s->tsssr = 0;
    s->shadow_tr = 0;
    s->shadow_dr = STM32N6_RTC_DR_RESET;
    s->shadow_ssr = 0;
    s->wpr_state = 0;
    s->cal_frozen = false;
    stm32n6_rtc_dec_tr(s, s->shadow_tr, &s->cal);
    stm32n6_rtc_dec_dr(s->shadow_dr, &s->cal);

    s->ev_ns = now;
    s->ss_at_ev = PRER_PREDIV_S(s);
    s->counting = true;
    s->wu_ns = now;
    s->wu_cnt = 0;
    s->dl_reload = -1;
    s->dl_cal = -1;
    s->dl_wu_set = -1;
    s->dl_wu_clr = -1;
    s->dl_alarm[0] = -1;
    s->dl_alarm[1] = -1;
    s->dl_shpf_clr = -1;
    s->dl_recalpf_clr = -1;
    s->dl_alraf_clr = -1;
    s->dl_alrbf_clr = -1;

    timer_del(s->timer);
    stm32n6_rtc_recompute(s, now);
    stm32n6_rtc_update_irq(s);
    stm32n6_rtc_rearm(s);
}

static const VMStateDescription vmstate_stm32n6_rtc_cal = {
    .name = "stm32n6-rtc/cal",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8(sec, RtcCal),
        VMSTATE_UINT8(min, RtcCal),
        VMSTATE_UINT8(hour, RtcCal),
        VMSTATE_UINT8(date, RtcCal),
        VMSTATE_UINT8(month, RtcCal),
        VMSTATE_UINT8(year, RtcCal),
        VMSTATE_UINT8(wdu, RtcCal),
        VMSTATE_END_OF_LIST()
    }
};

static int stm32n6_rtc_pre_save(void *opaque)
{
    Stm32n6RtcState *s = opaque;

    /* fold the lazy counter state up to the current virtual time */
    stm32n6_rtc_advance(s);
    timer_del(s->timer);
    return 0;
}

static int stm32n6_rtc_post_load(void *opaque, int version_id)
{
    Stm32n6RtcState *s = opaque;
    int64_t now = stm32n6_rtc_now();

    stm32n6_rtc_recompute(s, now);
    stm32n6_rtc_update_irq(s);
    stm32n6_rtc_rearm(s);
    return 0;
}

static const VMStateDescription vmstate_stm32n6_rtc = {
    .name = TYPE_STM32N6_RTC,
    .version_id = 2,
    .minimum_version_id = 2,
    .pre_save = stm32n6_rtc_pre_save,
    .post_load = stm32n6_rtc_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(icsr, Stm32n6RtcState),
        VMSTATE_UINT32(prer, Stm32n6RtcState),
        VMSTATE_UINT32(wutr, Stm32n6RtcState),
        VMSTATE_UINT32(cr, Stm32n6RtcState),
        VMSTATE_UINT32(privcfgr, Stm32n6RtcState),
        VMSTATE_UINT32(seccfgr, Stm32n6RtcState),
        VMSTATE_UINT32(calr, Stm32n6RtcState),
        VMSTATE_UINT32_ARRAY(alrmtime, Stm32n6RtcState, 2),
        VMSTATE_UINT32_ARRAY(alrssr, Stm32n6RtcState, 2),
        VMSTATE_UINT32_ARRAY(alrbinary, Stm32n6RtcState, 2),
        VMSTATE_UINT32(sr, Stm32n6RtcState),
        VMSTATE_UINT32(tstr, Stm32n6RtcState),
        VMSTATE_UINT32(tsdr, Stm32n6RtcState),
        VMSTATE_UINT32(tsssr, Stm32n6RtcState),
        VMSTATE_UINT32(shadow_tr, Stm32n6RtcState),
        VMSTATE_UINT32(shadow_dr, Stm32n6RtcState),
        VMSTATE_UINT32(shadow_ssr, Stm32n6RtcState),
        VMSTATE_UINT8(wpr_state, Stm32n6RtcState),
        VMSTATE_STRUCT(cal, Stm32n6RtcState, 0, vmstate_stm32n6_rtc_cal,
                       RtcCal),
        VMSTATE_BOOL(cal_frozen, Stm32n6RtcState),
        VMSTATE_INT64(ev_ns, Stm32n6RtcState),
        VMSTATE_UINT32(ss_at_ev, Stm32n6RtcState),
        VMSTATE_BOOL(counting, Stm32n6RtcState),
        VMSTATE_INT64(wu_ns, Stm32n6RtcState),
        VMSTATE_UINT32(wu_cnt, Stm32n6RtcState),
        VMSTATE_INT64(dl_reload, Stm32n6RtcState),
        VMSTATE_INT64(dl_cal, Stm32n6RtcState),
        VMSTATE_INT64(dl_wu_set, Stm32n6RtcState),
        VMSTATE_INT64(dl_wu_clr, Stm32n6RtcState),
        VMSTATE_INT64_ARRAY(dl_alarm, Stm32n6RtcState, 2),
        VMSTATE_INT64(dl_shpf_clr, Stm32n6RtcState),
        VMSTATE_INT64(dl_recalpf_clr, Stm32n6RtcState),
        VMSTATE_INT64(dl_alraf_clr, Stm32n6RtcState),
        VMSTATE_INT64(dl_alrbf_clr, Stm32n6RtcState),
        VMSTATE_UINT32(clk_hz, Stm32n6RtcState),
        VMSTATE_END_OF_LIST()
    }
};

static const Property stm32n6_rtc_properties[] = {
    DEFINE_PROP_UINT32("clk-hz", Stm32n6RtcState, clk_hz, 32768),
};

static void stm32n6_rtc_init(Object *obj)
{
    Stm32n6RtcState *s = STM32N6_RTC(obj);

    memory_region_init_io(&s->mmio, obj, &stm32n6_rtc_ops, s,
                          TYPE_STM32N6_RTC, STM32N6_RTC_MMIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mmio);
    qdev_init_gpio_out_named(DEVICE(obj), s->irq, STM32N6_RTC_IRQ_NAME,
                             STM32N6_RTC_IRQ_COUNT);
    qdev_init_gpio_in_named(DEVICE(obj), stm32n6_rtc_ts_irq,
                            STM32N6_RTC_TS_NAME, STM32N6_RTC_TS_COUNT);
    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, stm32n6_rtc_tick, s);
}

static void stm32n6_rtc_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->desc = "STM32N6 real-time clock (RTC)";
    device_class_set_props(dc, stm32n6_rtc_properties);
    dc->vmsd = &vmstate_stm32n6_rtc;
    rc->phases.hold = stm32n6_rtc_reset_hold;
}

static const TypeInfo stm32n6_rtc_types[] = {
    {
        .name = TYPE_STM32N6_RTC,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(Stm32n6RtcState),
        .instance_init = stm32n6_rtc_init,
        .class_init = stm32n6_rtc_class_init,
    },
};

DEFINE_TYPES(stm32n6_rtc_types)
