/*
 * STM32N6 I2C controller (I2C1..I2C4)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Model of the ST I2C IP v2 as instantiated four times on STM32N6
 * (RM0486 ch. 63). Register offsets, bit positions and reset values follow
 * I2C_TypeDef and the I2C_*_Pos macros of the ST CMSIS device header
 * stm32n657xx.h.
 *
 * Timing model: nothing here observes SCL/SDA and nothing spins. Each
 * controller phase (START, address byte, data byte, STOP) advances on
 * QEMU_CLOCK_VIRTUAL through a single QEMUTimer, at 9 SCL periods per byte
 * derived from TIMINGR (PRESC/SCLL/SCLH/SDADEL/SCLDEL) and "clk-hz", with a
 * 1 us floor so an unprogrammed TIMINGR still makes progress. Phases in
 * which the real peripheral stretches SCL (waiting for a TXDR write, an
 * RXDR read or an NBYTES reload) simply leave the timer disarmed, so a
 * stalled transfer costs no host cycles; every polled flag therefore has a
 * modeled transition.
 *
 * Controller (master) behaviour implemented:
 *  - CR2.START generates START (or a repeated START: the QEMU bus has no
 *    repeated-start primitive, so the current transaction is closed and the
 *    new one opened). While another transaction holds the bus the START is
 *    postponed and BUSY stays set, re-checked every byte time.
 *  - the address phase (7-bit, or the full 10-bit header/second-byte/
 *    restart sequence) runs in one phase; CR2.START is then cleared by
 *    hardware. A NACK on the address sets NACKF, does not set TXIS and
 *    triggers the automatic STOP, as documented.
 *  - the NBYTES counter drives TXIS/RXNE per byte. On the last received
 *    byte the controller NACKs it before accepting it. When NBYTES reaches
 *    zero: RELOAD sets TCR (stretched until NBYTES is rewritten with a
 *    non-zero value), AUTOEND emits STOP (STOPF), otherwise TC is set
 *    (stretched until software sets START or STOP).
 *  - a NACK on a transmitted byte sets NACKF, suppresses TXIS and sends STOP
 *    automatically.
 *  - CR2 writes with both START and STOP set are a contradictory condition
 *    request: BERR is raised and both bits are dropped (this is the modelled
 *    BERR source). ARLO is raised when a foreign controller tears down the
 *    transaction this controller holds (detected on the next register
 *    access), and the peripheral drops back to target mode. TIMEOUT, PECERR
 *    and ALERT are never set: the SMBus timeout detector, hardware PEC and
 *    SMBALERT are not modelled. OVR comes only from the target paths.
 *
 * Target (slave) behaviour is carried by the embedded
 * "stm32n6-i2c-target" I2C slave on this device's own bus: address match
 * (OAR1 7/10-bit, OAR2 with its mask, general call when GCEN) sets
 * ADDR/DIR/ADDCODE, byte moves fill RXDR / drain TXDR with RXNE/TXE/TXIS,
 * CR2.NACK controls the acknowledge of a received byte, a NACK on a
 * transmitted byte sets NACKF and a STOP sets STOPF. QEMU slaves cannot
 * stretch an external controller's clock, so RXNE/TXNE back-pressure is
 * modeled the way NOSTRETCH=1 hardware behaves: the offending byte is lost
 * and OVR is set.
 *
 * Register access: byte, halfword and word accesses are accepted; a
 * sub-word write is a read-modify-write of the enclosing 32-bit register,
 * so the set-only bits (CR2 START/STOP/NACK/PECBYTE, ISR TXE/TXIS) keep
 * their semantics. ISR BUSY is a live bus observation computed on read.
 */

#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/host-utils.h"
#include "qemu/log.h"
#include "qemu/main-loop.h"
#include "qemu/module.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/resettable.h"
#include "hw/i2c/stm32n6_i2c.h"
#include "migration/vmstate.h"

/* Fallback i2c_ker_ck used when "clk-hz" is programmed to zero. */
#define STM32N6_I2C_DEFAULT_CLK_HZ 24000000
/* Floor for one modeled phase, so TIMINGR = 0 cannot stall the model. */
#define STM32N6_I2C_MIN_PHASE_NS   1000

/*
 * Bit positions per the I2C_*_Pos macros of stm32n657xx.h. Fields without
 * modeled behaviour are stored raw and not named here.
 */
#define CR1_PE          BIT(0)
#define CR1_TXIE        BIT(1)
#define CR1_RXIE        BIT(2)
#define CR1_ADDRIE      BIT(3)
#define CR1_NACKIE      BIT(4)
#define CR1_STOPIE      BIT(5)
#define CR1_TCIE        BIT(6)
#define CR1_ERRIE       BIT(7)
#define CR1_SBC         BIT(16)
#define CR1_NOSTRETCH   BIT(17)
#define CR1_GCEN        BIT(19)
#define CR1_ADDRACLR    BIT(30)
#define CR1_STOPFACLR   BIT(31)

#define CR2_SADD_MASK       0x3ffu
#define CR2_RD_WRN          BIT(10)
#define CR2_ADD10           BIT(11)
#define CR2_HEAD10R         BIT(12)
#define CR2_START           BIT(13)
#define CR2_STOP            BIT(14)
#define CR2_NACK            BIT(15)
#define CR2_NBYTES_SHIFT    16
#define CR2_NBYTES_MASK     0xffu
#define CR2_RELOAD          BIT(24)
#define CR2_AUTOEND         BIT(25)
#define CR2_PECBYTE         BIT(26)
/* writing 0 to these bits has no effect (RM0486 63.9.2) */
#define CR2_STICKY          (CR2_START | CR2_STOP | CR2_NACK | CR2_PECBYTE)

#define OAR1_OA1_MASK       0x3ffu
#define OAR1_OA1MODE        BIT(10)
#define OAR1_OA1EN          BIT(15)
#define OAR2_OA2_SHIFT      1
#define OAR2_OA2_MASK       0x7fu
#define OAR2_OA2MSK_SHIFT   8
#define OAR2_OA2MSK_MASK    0x7u
#define OAR2_OA2EN          BIT(15)

#define ISR_TXE         BIT(0)
#define ISR_TXIS        BIT(1)
#define ISR_RXNE        BIT(2)
#define ISR_ADDR        BIT(3)
#define ISR_NACKF       BIT(4)
#define ISR_STOPF       BIT(5)
#define ISR_TC          BIT(6)
#define ISR_TCR         BIT(7)
#define ISR_BERR        BIT(8)
#define ISR_ARLO        BIT(9)
#define ISR_OVR         BIT(10)
#define ISR_PECERR      BIT(11)
#define ISR_TIMEOUT     BIT(12)
#define ISR_ALERT       BIT(13)
#define ISR_BUSY        BIT(15)
#define ISR_DIR         BIT(16)
#define ISR_ADDCODE_SHIFT 17
#define ISR_ADDCODE_MASK  (0x7fu << ISR_ADDCODE_SHIFT)
/* TXE is the only bit set by the PE = 0 / power-on reset */
#define ISR_RESET       ISR_TXE
/* everything the ERRIE bit gates */
#define ISR_ERRORS      (ISR_BERR | ISR_ARLO | ISR_OVR | ISR_PECERR | \
                         ISR_TIMEOUT | ISR_ALERT)

#define ICR_ADDRCF      BIT(2)
#define ICR_NACKCF      BIT(4)
#define ICR_STOPCF      BIT(5)
#define ICR_BERRCF      BIT(8)
#define ICR_ARLOCF      BIT(9)
#define ICR_OVRCF       BIT(10)
#define ICR_PECCF       BIT(11)
#define ICR_TIMOUTCF    BIT(12)
#define ICR_ALERTCF     BIT(13)
#define ICR_CLEARABLE   (ICR_ADDRCF | ICR_NACKCF | ICR_STOPCF | ICR_BERRCF | \
                         ICR_ARLOCF | ICR_OVRCF | ICR_PECCF | ICR_TIMOUTCF | \
                         ICR_ALERTCF)

/* 10-bit header, 7-bit half: 1111 0 A9 A8 */
#define I2C_10BIT_HEADER(a) (0x78u | (((a) >> 9) & 0x3u))

static void stm32n6_i2c_update_irq(Stm32n6I2cState *s);
static void stm32n6_i2c_sync_target_address(Stm32n6I2cState *s);

static void stm32n6_i2c_raise(Stm32n6I2cState *s, uint32_t flags)
{
    s->isr |= flags;
    stm32n6_i2c_update_irq(s);
}

/*
 * Two interrupt outputs, per the CMSIS I2Cx_EV_IRQn / I2Cx_ER_IRQn split
 * (I2C1..I2C4 event/error IRQs): line 0 carries the event sources TXIS,
 * RXNE, ADDR, NACKF, STOPF, TC and TCR, each gated by its own CR1 enable
 * bit, line 1 carries the error sources gated by ERRIE.
 */
static void stm32n6_i2c_update_irq(Stm32n6I2cState *s)
{
    uint32_t events = 0;

    if (s->cr1 & CR1_TXIE) {
        events |= ISR_TXIS;
    }
    if (s->cr1 & CR1_RXIE) {
        events |= ISR_RXNE;
    }
    if (s->cr1 & CR1_ADDRIE) {
        events |= ISR_ADDR;
    }
    if (s->cr1 & CR1_NACKIE) {
        events |= ISR_NACKF;
    }
    if (s->cr1 & CR1_STOPIE) {
        events |= ISR_STOPF;
    }
    if (s->cr1 & CR1_TCIE) {
        events |= ISR_TC | ISR_TCR;
    }

    qemu_set_irq(s->irq[STM32N6_I2C_IRQ_EVENT], (s->isr & events) != 0);
    qemu_set_irq(s->irq[STM32N6_I2C_IRQ_ERROR],
                 (s->cr1 & CR1_ERRIE) && (s->isr & ISR_ERRORS) ? 1 : 0);
}

/*
 * One SCL period in nanoseconds from TIMINGR: tSCL = (PRESC+1) *
 * (SCLH+1 + SCLL+1 + SDADEL + SCLDEL) kernel-clock periods. The setup and
 * hold fields are folded into the period; the floor keeps every phase
 * observable even with TIMINGR left at its reset value.
 */
static int64_t stm32n6_i2c_scl_ns(const Stm32n6I2cState *s)
{
    uint32_t t = s->timingr;
    uint64_t cycles = (uint64_t)(((t >> 28) & 0xfu) + 1) *
                      (((t >> 8) & 0xffu) + 1 + (t & 0xffu) + 1 +
                       ((t >> 16) & 0xfu) + ((t >> 20) & 0xfu));
    uint32_t hz = s->clk_hz ? s->clk_hz : STM32N6_I2C_DEFAULT_CLK_HZ;
    int64_t ns = muldiv64(cycles, 1000000000, hz);

    return ns < STM32N6_I2C_MIN_PHASE_NS / 9
               ? STM32N6_I2C_MIN_PHASE_NS / 9
               : ns;
}

/* one transferred byte (8 data bits + acknowledge) */
static int64_t stm32n6_i2c_byte_ns(const Stm32n6I2cState *s)
{
    int64_t ns = 9 * stm32n6_i2c_scl_ns(s);

    return ns < STM32N6_I2C_MIN_PHASE_NS ? STM32N6_I2C_MIN_PHASE_NS : ns;
}

static void stm32n6_i2c_arm(Stm32n6I2cState *s, int64_t delay_ns)
{
    timer_mod(s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + delay_ns);
}

static void stm32n6_i2c_release(Stm32n6I2cState *s)
{
    if (s->own_transfer) {
        i2c_end_transfer(s->bus);
        s->own_transfer = false;
    }
}

/* NBYTES of the current cycle exhausted: TCR, automatic STOP, or TC. */
static void stm32n6_i2c_eot(Stm32n6I2cState *s)
{
    if (s->cr2 & CR2_RELOAD) {
        s->phase = STM32N6_I2C_PH_TCR;
        stm32n6_i2c_raise(s, ISR_TCR);
        return;
    }
    if (s->cr2 & CR2_AUTOEND) {
        s->phase = STM32N6_I2C_PH_STOP;
        stm32n6_i2c_arm(s, stm32n6_i2c_scl_ns(s));
        return;
    }
    s->phase = STM32N6_I2C_PH_TC;
    stm32n6_i2c_raise(s, ISR_TC);
}

/* address acknowledged: prime the data phase */
static void stm32n6_i2c_data_begin(Stm32n6I2cState *s)
{
    s->remaining = (s->cr2 >> CR2_NBYTES_SHIFT) & CR2_NBYTES_MASK;

    if (s->remaining == 0) {
        /* NBYTES = 0: address-only transfer, straight to the end handling */
        stm32n6_i2c_eot(s);
        return;
    }
    if (s->cr2 & CR2_RD_WRN) {
        s->phase = STM32N6_I2C_PH_RXDATA;
        stm32n6_i2c_arm(s, stm32n6_i2c_byte_ns(s));
        return;
    }
    if (!(s->isr & ISR_TXE)) {
        /* TXDR was loaded before START: shift that byte out right away */
        s->phase = STM32N6_I2C_PH_TXDATA;
        stm32n6_i2c_arm(s, stm32n6_i2c_byte_ns(s));
        return;
    }
    /* SCL is stretched here until the first byte is written to TXDR */
    s->phase = STM32N6_I2C_PH_TXWAIT;
    stm32n6_i2c_raise(s, ISR_TXIS);
}

/*
 * START + address sequence. QEMU bus operations complete immediately, so
 * the whole multi-byte 10-bit sequence runs here; only the phase latency is
 * modeled. Returns with either the data phase primed or NACKF + STOP armed.
 */
static void stm32n6_i2c_address_phase(Stm32n6I2cState *s)
{
    uint32_t addr = s->cr2 & CR2_SADD_MASK;
    bool nack;

    /* START is cleared by hardware once the address sequence is sent */
    s->cr2 &= ~CR2_START;
    s->own_transfer = true;

    if (!(s->cr2 & CR2_ADD10)) {
        nack = i2c_start_transfer(s->bus, addr & 0x7fu,
                                  (s->cr2 & CR2_RD_WRN) != 0);
    } else if ((s->cr2 & (CR2_RD_WRN | CR2_HEAD10R)) ==
               (CR2_RD_WRN | CR2_HEAD10R)) {
        /* header only, read direction */
        nack = i2c_start_recv(s->bus, I2C_10BIT_HEADER(addr));
    } else {
        nack = i2c_start_send(s->bus, I2C_10BIT_HEADER(addr));
        if (!nack) {
            nack = i2c_send(s->bus, addr & 0xff);
        }
        if (!nack && (s->cr2 & CR2_RD_WRN)) {
            i2c_end_transfer(s->bus);
            nack = i2c_start_recv(s->bus, I2C_10BIT_HEADER(addr));
        }
    }

    if (nack) {
        /*
         * No acknowledge: TXIS stays clear and a STOP follows automatically
         * (RM0486 63.4.7 controller transmitter). Unlike hardware the
         * 10-bit address is not resent in a loop; one attempt is modeled.
         */
        s->phase = STM32N6_I2C_PH_STOP;
        stm32n6_i2c_raise(s, ISR_NACKF);
        stm32n6_i2c_arm(s, stm32n6_i2c_scl_ns(s));
        return;
    }
    stm32n6_i2c_data_begin(s);
}

static void stm32n6_i2c_tx_byte(Stm32n6I2cState *s)
{
    if (i2c_send(s->bus, s->txdr)) {
        s->phase = STM32N6_I2C_PH_STOP;
        stm32n6_i2c_raise(s, ISR_NACKF);
        stm32n6_i2c_arm(s, stm32n6_i2c_scl_ns(s));
        return;
    }
    if (--s->remaining == 0) {
        stm32n6_i2c_eot(s);
        return;
    }
    s->phase = STM32N6_I2C_PH_TXWAIT;
    stm32n6_i2c_raise(s, ISR_TXE | ISR_TXIS);
}

static void stm32n6_i2c_rx_byte(Stm32n6I2cState *s)
{
    s->rxdr = i2c_recv(s->bus);
    if (s->remaining == 1) {
        /* the controller NACKs the last byte preceding STOP or RESTART */
        i2c_nack(s->bus);
    }
    s->remaining--;
    stm32n6_i2c_raise(s, ISR_RXNE);

    if (s->remaining == 0) {
        stm32n6_i2c_eot(s);
        return;
    }
    /* SCL is stretched between the 8th and 9th pulse until RXDR is read */
    s->phase = STM32N6_I2C_PH_RXWAIT;
}

static void stm32n6_i2c_stop_phase(Stm32n6I2cState *s)
{
    s->cr2 &= ~CR2_STOP;
    stm32n6_i2c_release(s);
    s->phase = STM32N6_I2C_PH_NONE;

    if (s->cr1 & CR1_STOPFACLR) {
        /* automatic clear: STOPF remains cleared by hardware */
        stm32n6_i2c_update_irq(s);
    } else {
        stm32n6_i2c_raise(s, ISR_STOPF);
    }
}

/*
 * Arbitration: the QEMU bus has no wired-AND contention detection, but a
 * foreign controller ending the transaction we hold is observable. Detected
 * lazily on register access so a stretch phase still terminates.
 */
static void stm32n6_i2c_bus_watch(Stm32n6I2cState *s)
{
    if (!s->own_transfer || s->phase == STM32N6_I2C_PH_NONE ||
        s->phase == STM32N6_I2C_PH_ADDR || s->phase == STM32N6_I2C_PH_STOP) {
        return;
    }
    if (i2c_bus_busy(s->bus)) {
        return;
    }
    /* the controller switches back to target mode and drops START */
    s->own_transfer = false;
    s->phase = STM32N6_I2C_PH_NONE;
    s->cr2 &= ~CR2_START;
    stm32n6_i2c_raise(s, ISR_ARLO);
}

static void stm32n6_i2c_request_start(Stm32n6I2cState *s)
{
    if (s->cr2 & CR2_RELOAD) {
        /* START has no effect while RELOAD is set (RM0486 63.9.2) */
        return;
    }
    /* setting START clears TC */
    s->isr &= ~ISR_TC;
    if (s->own_transfer) {
        /* repeated START: close the transaction, then open the new one */
        stm32n6_i2c_release(s);
    }
    if (i2c_bus_busy(s->bus)) {
        /* bus held by another controller: wait for it to go idle */
        s->phase = STM32N6_I2C_PH_STARTWAIT;
        stm32n6_i2c_arm(s, stm32n6_i2c_byte_ns(s));
    } else {
        s->phase = STM32N6_I2C_PH_ADDR;
        stm32n6_i2c_arm(s, stm32n6_i2c_scl_ns(s));
    }
    stm32n6_i2c_update_irq(s);
}

static void stm32n6_i2c_request_stop(Stm32n6I2cState *s)
{
    if (s->phase == STM32N6_I2C_PH_NONE && !s->own_transfer) {
        /* STOPF is only flagged when the peripheral is involved */
        s->cr2 &= ~CR2_STOP;
        return;
    }
    /* setting STOP clears TC; a byte in flight is abandoned */
    s->isr &= ~ISR_TC;
    s->phase = STM32N6_I2C_PH_STOP;
    stm32n6_i2c_arm(s, stm32n6_i2c_scl_ns(s));
    stm32n6_i2c_update_irq(s);
}

static void stm32n6_i2c_tick(void *opaque)
{
    Stm32n6I2cState *s = STM32N6_I2C(opaque);

    switch (s->phase) {
    case STM32N6_I2C_PH_STARTWAIT:
        if (i2c_bus_busy(s->bus)) {
            stm32n6_i2c_arm(s, stm32n6_i2c_byte_ns(s));
            return;
        }
        s->phase = STM32N6_I2C_PH_ADDR;
        stm32n6_i2c_arm(s, stm32n6_i2c_scl_ns(s));
        return;
    case STM32N6_I2C_PH_ADDR:
        stm32n6_i2c_address_phase(s);
        return;
    case STM32N6_I2C_PH_TXDATA:
        stm32n6_i2c_tx_byte(s);
        return;
    case STM32N6_I2C_PH_RXDATA:
        stm32n6_i2c_rx_byte(s);
        return;
    case STM32N6_I2C_PH_STOP:
        stm32n6_i2c_stop_phase(s);
        return;
    default:
        /* PH_NONE and the stretch phases never arm the timer */
        return;
    }
}

static void stm32n6_i2c_write_cr1(Stm32n6I2cState *s, uint32_t value)
{
    bool was_enabled = (s->cr1 & CR1_PE) != 0;

    s->cr1 = value;
    if (was_enabled && !(value & CR1_PE)) {
        /* clearing PE resets the state machines and the status bits */
        timer_del(s->timer);
        stm32n6_i2c_release(s);
        s->phase = STM32N6_I2C_PH_NONE;
        s->remaining = 0;
        s->target_active = false;
        s->target_addr10 = false;
        s->target_first_byte = false;
        s->isr = ISR_RESET;
        s->cr2 &= ~(CR2_START | CR2_STOP | CR2_NACK | CR2_PECBYTE);
    }
    stm32n6_i2c_update_irq(s);
}

static void stm32n6_i2c_write_cr2(Stm32n6I2cState *s, uint32_t value)
{
    uint32_t prev = s->cr2;
    bool start = (value & CR2_START) != 0;
    bool stop = (value & CR2_STOP) != 0;

    s->cr2 = (value & ~CR2_STICKY) | (prev & CR2_STICKY);

    if (start && stop) {
        /* contradictory condition request: misplaced START/STOP */
        s->cr2 &= ~(CR2_START | CR2_STOP);
        stm32n6_i2c_raise(s, ISR_BERR);
        return;
    }
    if (!(s->cr1 & CR1_PE)) {
        /* PE = 0 holds the condition bits at their reset value */
        s->cr2 &= ~(CR2_START | CR2_STOP);
        return;
    }
    /*
     * TCR is cleared by hardware when NBYTES is written with a non-zero
     * value; the reload releases the SCL stretch and resumes the transfer.
     */
    if (s->phase == STM32N6_I2C_PH_TCR &&
        ((value >> CR2_NBYTES_SHIFT) & CR2_NBYTES_MASK)) {
        s->isr &= ~ISR_TCR;
        stm32n6_i2c_data_begin(s);
        stm32n6_i2c_update_irq(s);
        return;
    }
    if (start) {
        stm32n6_i2c_request_start(s);
    }
    if (stop) {
        stm32n6_i2c_request_stop(s);
    }
}

static void stm32n6_i2c_write_isr(Stm32n6I2cState *s, uint32_t value)
{
    /*
     * ISR is read-only except for the two software-settable bits:
     * TXE may be written to 1 to flush TXDR, TXIS may be written to 1 only
     * with NOSTRETCH set, to force the event (RM0486 63.9.7).
     */
    if (value & ISR_TXE) {
        if (s->phase == STM32N6_I2C_PH_TXDATA) {
            /* flush: the byte queued for the shift register is dropped */
            timer_del(s->timer);
            s->phase = STM32N6_I2C_PH_TXWAIT;
        }
        s->isr |= ISR_TXE;
    }
    if ((value & ISR_TXIS) && (s->cr1 & CR1_NOSTRETCH)) {
        s->isr |= ISR_TXIS;
    }
    stm32n6_i2c_update_irq(s);
}

static void stm32n6_i2c_write_reg(Stm32n6I2cState *s, hwaddr offset,
                                  uint32_t value)
{
    switch (offset) {
    case STM32N6_I2C_CR1:
        stm32n6_i2c_write_cr1(s, value);
        return;
    case STM32N6_I2C_CR2:
        stm32n6_i2c_write_cr2(s, value);
        return;
    case STM32N6_I2C_OAR1:
        s->oar1 = value;
        /* the QOM address of the target endpoint follows OAR1 */
        stm32n6_i2c_sync_target_address(s);
        return;
    case STM32N6_I2C_OAR2:
        s->oar2 = value;
        return;
    case STM32N6_I2C_TIMINGR:
        s->timingr = value;
        return;
    case STM32N6_I2C_TIMEOUTR:
        s->timeoutr = value;
        return;
    case STM32N6_I2C_ISR:
        stm32n6_i2c_write_isr(s, value);
        return;
    case STM32N6_I2C_ICR:
        /*
         * ADDRCF sits one bit below ADDR; every other clear bit lines up
         * with the ISR flag it clears.
         */
        s->isr &= ~(((value & ICR_ADDRCF) << 1) |
                    (value & (ICR_CLEARABLE & ~ICR_ADDRCF)));
        stm32n6_i2c_update_irq(s);
        return;
    case STM32N6_I2C_PECR:
        s->pecr = value & 0xff;
        return;
    case STM32N6_I2C_RXDR:
        /* read-only register */
        return;
    case STM32N6_I2C_TXDR:
        s->txdr = value & 0xff;
        s->isr &= ~(ISR_TXE | ISR_TXIS);
        if (s->phase == STM32N6_I2C_PH_TXWAIT) {
            s->phase = STM32N6_I2C_PH_TXDATA;
            stm32n6_i2c_arm(s, stm32n6_i2c_byte_ns(s));
        }
        stm32n6_i2c_update_irq(s);
        return;
    default:
        qemu_log_mask(LOG_UNIMP, "stm32n6-i2c%" PRIu8 ": write at 0x%"
                      HWADDR_PRIx " value 0x%08x ignored\n",
                      s->instance, offset, value);
        return;
    }
}

static uint32_t stm32n6_i2c_reg_value(Stm32n6I2cState *s, hwaddr offset)
{
    switch (offset) {
    case STM32N6_I2C_CR1:
        return s->cr1;
    case STM32N6_I2C_CR2:
        return s->cr2;
    case STM32N6_I2C_OAR1:
        return s->oar1;
    case STM32N6_I2C_OAR2:
        return s->oar2;
    case STM32N6_I2C_TIMINGR:
        return s->timingr;
    case STM32N6_I2C_TIMEOUTR:
        return s->timeoutr;
    case STM32N6_I2C_ISR:
        return s->isr;
    case STM32N6_I2C_ICR:
        return 0;
    case STM32N6_I2C_PECR:
        return s->pecr;
    case STM32N6_I2C_RXDR:
        return s->rxdr;
    case STM32N6_I2C_TXDR:
        return s->txdr;
    default:
        return 0;
    }
}

static uint64_t stm32n6_i2c_read(void *opaque, hwaddr offset, unsigned size)
{
    Stm32n6I2cState *s = STM32N6_I2C(opaque);
    hwaddr reg = offset & ~3ULL;
    uint64_t value;

    stm32n6_i2c_bus_watch(s);

    if (offset >= STM32N6_I2C_REG_END) {
        qemu_log_mask(LOG_UNIMP, "stm32n6-i2c%" PRIu8 ": read at 0x%"
                      HWADDR_PRIx " returns 0\n", s->instance, offset);
        return 0;
    }

    if (reg == STM32N6_I2C_ISR) {
        /* BUSY is a live bus observation: our transaction, a pending START
           or any transaction in flight on the bus keeps it set */
        s->isr &= ~ISR_BUSY;
        if (s->own_transfer || s->target_active ||
            s->phase != STM32N6_I2C_PH_NONE || i2c_bus_busy(s->bus)) {
            s->isr |= ISR_BUSY;
        }
    }

    value = stm32n6_i2c_reg_value(s, reg);

    if (reg == STM32N6_I2C_RXDR && (s->isr & ISR_RXNE)) {
        /* RXNE is cleared when RXDR is read; that read releases the
           controller-receiver stretch for the next byte */
        s->isr &= ~ISR_RXNE;
        if (s->phase == STM32N6_I2C_PH_RXWAIT) {
            s->phase = STM32N6_I2C_PH_RXDATA;
            stm32n6_i2c_arm(s, stm32n6_i2c_byte_ns(s));
        }
        stm32n6_i2c_update_irq(s);
    }

    value >>= (offset & 3) * 8;
    return value & MAKE_64BIT_MASK(0, size * 8);
}

static void stm32n6_i2c_write(void *opaque, hwaddr offset, uint64_t value,
                              unsigned size)
{
    Stm32n6I2cState *s = STM32N6_I2C(opaque);
    hwaddr reg = offset & ~3ULL;
    unsigned shift = (offset & 3) * 8;
    uint32_t mask = (uint32_t)MAKE_64BIT_MASK(0, size * 8);

    stm32n6_i2c_bus_watch(s);

    if (offset >= STM32N6_I2C_REG_END) {
        stm32n6_i2c_write_reg(s, offset, (uint32_t)value);
        return;
    }
    if (reg == STM32N6_I2C_RXDR) {
        /* read-only register: no read-modify-write of RXDR either */
        stm32n6_i2c_write_reg(s, reg, 0);
        return;
    }
    /* sub-word writes merge into the enclosing 32-bit register */
    stm32n6_i2c_write_reg(s, reg,
                          (stm32n6_i2c_reg_value(s, reg) &
                           ~(mask << shift)) |
                          (((uint32_t)value << shift) & (mask << shift)));
}

static const MemoryRegionOps stm32n6_i2c_ops = {
    .read = stm32n6_i2c_read,
    .write = stm32n6_i2c_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 1,
        .max_access_size = 4,
        .unaligned = false,
    },
};

/*
 * Target (own-address) side, the "target" child embedded in the controller
 * state (struct declared in the public header). This slave lives on this
 * device's own bus and keeps no state of its own: every callback drives the
 * parent register file. Address matching is fully owned here (OAR1
 * 7/10-bit, OAR2 with OA2MSK, general call) and the device never matches a
 * transaction its own controller holds.
 */

static bool stm32n6_i2c_target_hit(const Stm32n6I2cState *m, uint8_t address)
{
    if (m->oar1 & OAR1_OA1EN) {
        uint32_t oa1 = m->oar1 & OAR1_OA1_MASK;

        if (m->oar1 & OAR1_OA1MODE) {
            /* the QEMU bus only exposes the 7-bit header of a 10-bit
               address, so a 10-bit own address matches on that header */
            if (address == I2C_10BIT_HEADER(oa1)) {
                return true;
            }
        } else if (address == (oa1 & 0x7fu)) {
            return true;
        }
    }
    if (m->oar2 & OAR2_OA2EN) {
        uint32_t oa2 = (m->oar2 >> OAR2_OA2_SHIFT) & OAR2_OA2_MASK;
        uint32_t msk = (m->oar2 >> OAR2_OA2MSK_SHIFT) & OAR2_OA2MSK_MASK;

        if (msk >= 7) {
            /* all bits masked: acknowledge any address (SMBus behaviour) */
            return true;
        }
        if ((address >> msk) == (oa2 >> msk)) {
            return true;
        }
    }
    return false;
}

static bool stm32n6_i2c_target_match(I2CSlave *slave, uint8_t address,
                                     bool broadcast, I2CNodeList *current_devs)
{
    Stm32n6I2cTargetState *t = STM32N6_I2C_TARGET(slave);
    Stm32n6I2cState *m = t->i2c;
    I2CNode *node;

    if (!m || m->own_transfer) {
        /* our own controller owns the bus: never acknowledge ourselves */
        return false;
    }
    if (broadcast) {
        if (!(m->cr1 & CR1_GCEN)) {
            return false;
        }
        m->match_addr = 0;
    } else if (!stm32n6_i2c_target_hit(m, address)) {
        return false;
    } else {
        m->match_addr = address;
    }

    node = g_new(I2CNode, 1);
    node->elt = slave;
    QLIST_INSERT_HEAD(current_devs, node, next);
    return true;
}

static void stm32n6_i2c_target_begin(Stm32n6I2cState *m, bool read_dir)
{
    /*
     * Being addressed while a START is still pending switches the
     * peripheral to target mode and drops START (RM0486 63.4.7).
     */
    if (m->cr2 & CR2_START) {
        m->cr2 &= ~CR2_START;
        if (m->phase == STM32N6_I2C_PH_STARTWAIT ||
            m->phase == STM32N6_I2C_PH_ADDR) {
            timer_del(m->timer);
            m->phase = STM32N6_I2C_PH_NONE;
        }
    }
    m->target_active = true;
    m->target_addr10 = (m->oar1 & OAR1_OA1EN) && (m->oar1 & OAR1_OA1MODE) &&
                       m->match_addr ==
                       I2C_10BIT_HEADER(m->oar1 & OAR1_OA1_MASK);
    m->target_first_byte = read_dir;

    m->isr = (m->isr & ~ISR_ADDCODE_MASK) |
             (m->match_addr << ISR_ADDCODE_SHIFT);
    if (read_dir) {
        m->isr |= ISR_DIR;
    } else {
        m->isr &= ~ISR_DIR;
    }
    /* an address match clears NACK and PECBYTE in CR2 */
    m->cr2 &= ~(CR2_NACK | CR2_PECBYTE);

    if (read_dir && (m->isr & ISR_TXE)) {
        /* target transmitter with an empty TXDR: ask for the first byte
           (a preloaded TXDR is sent as the first byte without TXIS) */
        m->isr |= ISR_TXIS;
    }
    if (m->cr1 & CR1_ADDRACLR) {
        stm32n6_i2c_update_irq(m);
    } else {
        stm32n6_i2c_raise(m, ISR_ADDR);
    }
}

static int stm32n6_i2c_target_event(I2CSlave *slave, enum i2c_event event)
{
    Stm32n6I2cTargetState *t = STM32N6_I2C_TARGET(slave);
    Stm32n6I2cState *m = t->i2c;

    switch (event) {
    case I2C_START_SEND:
    case I2C_START_SEND_ASYNC:
        stm32n6_i2c_target_begin(m, false);
        return 0;
    case I2C_START_RECV:
        stm32n6_i2c_target_begin(m, true);
        return 0;
    case I2C_NACK:
        /* the controller NACKed our byte: release the bus and flag it;
           TXIS is not set on a NACK */
        m->isr &= ~ISR_TXIS;
        stm32n6_i2c_raise(m, ISR_NACKF);
        return 0;
    case I2C_FINISH:
        m->target_active = false;
        m->target_addr10 = false;
        m->target_first_byte = false;
        if (m->cr1 & CR1_STOPFACLR) {
            stm32n6_i2c_update_irq(m);
        } else {
            stm32n6_i2c_raise(m, ISR_STOPF);
        }
        return 0;
    }
    return 0;
}

static int stm32n6_i2c_target_send(I2CSlave *slave, uint8_t data)
{
    Stm32n6I2cTargetState *t = STM32N6_I2C_TARGET(slave);
    Stm32n6I2cState *m = t->i2c;

    if (m->target_addr10) {
        /* second byte of a 10-bit address: consumed by the hardware */
        m->target_addr10 = false;
        return 0;
    }
    if (m->cr2 & CR2_NACK) {
        /* CR2.NACK controls the acknowledge of the received byte */
        m->cr2 &= ~CR2_NACK;
        return -1;
    }
    if (m->isr & ISR_RXNE) {
        /*
         * RXNE back-pressure is modeled as NOSTRETCH behaviour: the byte
         * cannot be taken, it is lost and OVR is set (RM0486 63.4.7).
         */
        stm32n6_i2c_raise(m, ISR_OVR);
        return 0;
    }
    m->rxdr = data;
    stm32n6_i2c_raise(m, ISR_RXNE);
    return 0;
}

static uint8_t stm32n6_i2c_target_recv(I2CSlave *slave)
{
    Stm32n6I2cTargetState *t = STM32N6_I2C_TARGET(slave);
    Stm32n6I2cState *m = t->i2c;

    if (m->isr & ISR_TXE) {
        /* underrun: the stale TXDR content is shifted out (NOSTRETCH) */
        stm32n6_i2c_raise(m, ISR_OVR);
        return (uint8_t)m->txdr;
    }
    if (m->target_first_byte && (m->cr1 & CR1_NOSTRETCH) &&
        (m->isr & ISR_STOPF)) {
        /* a transmission started while STOPF was still set is an underrun */
        stm32n6_i2c_raise(m, ISR_OVR);
    }
    m->target_first_byte = false;
    m->isr |= ISR_TXE;
    stm32n6_i2c_raise(m, ISR_TXIS);
    return (uint8_t)m->txdr;
}

static void stm32n6_i2c_target_init(Object *obj)
{
    Stm32n6I2cTargetState *t = STM32N6_I2C_TARGET(obj);

    /* the parent controller is wired when the controller realises */
    t->i2c = NULL;
}

static void stm32n6_i2c_target_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    I2CSlaveClass *sc = I2C_SLAVE_CLASS(klass);

    dc->desc = "STM32N6 I2C own-address target endpoint";
    dc->vmsd = &vmstate_i2c_slave;
    sc->event = stm32n6_i2c_target_event;
    sc->send = stm32n6_i2c_target_send;
    sc->recv = stm32n6_i2c_target_recv;
    sc->match_and_add = stm32n6_i2c_target_match;
}

static const TypeInfo stm32n6_i2c_target_info = {
    .name = TYPE_STM32N6_I2C_TARGET,
    .parent = TYPE_I2C_SLAVE,
    .instance_size = sizeof(Stm32n6I2cTargetState),
    .instance_init = stm32n6_i2c_target_init,
    .class_init = stm32n6_i2c_target_class_init,
};

/* keep the QOM address of the target in step with OAR1 (migration restore) */
static void stm32n6_i2c_sync_target_address(Stm32n6I2cState *s)
{
    uint32_t oa1 = s->oar1 & OAR1_OA1_MASK;
    uint8_t a7 = (s->oar1 & OAR1_OA1MODE) ? I2C_10BIT_HEADER(oa1)
                                          : (uint8_t)(oa1 & 0x7fu);

    i2c_slave_set_address(I2C_SLAVE(&s->target),
                          (s->oar1 & OAR1_OA1EN) ? a7 : 0);
}

static void stm32n6_i2c_reset_hold(Object *obj, ResetType type)
{
    Stm32n6I2cState *s = STM32N6_I2C(obj);
    int i;

    timer_del(s->timer);
    stm32n6_i2c_release(s);

    s->cr1 = 0;
    s->cr2 = 0;
    s->oar1 = 0;
    s->oar2 = 0;
    s->timingr = 0;
    s->timeoutr = 0;
    s->pecr = 0;
    s->txdr = 0;
    s->rxdr = 0;
    s->isr = ISR_RESET;

    s->phase = STM32N6_I2C_PH_NONE;
    s->remaining = 0;
    s->target_active = false;
    s->target_addr10 = false;
    s->target_first_byte = false;
    s->match_addr = 0;

    stm32n6_i2c_sync_target_address(s);
    for (i = 0; i < STM32N6_I2C_IRQ_COUNT; i++) {
        qemu_set_irq(s->irq[i], 0);
    }
}

/*
 * A controller transaction in flight across a save/load is not restored on
 * the bus (the I2C bus keeps no device list in its state): the first
 * register access after load reports it as an arbitration loss, which is
 * what the guest would see on a bus that dropped the transfer.
 */
static const VMStateDescription vmstate_stm32n6_i2c = {
    .name = TYPE_STM32N6_I2C,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (VMStateField[]) {
        VMSTATE_UINT32(cr1, Stm32n6I2cState),
        VMSTATE_UINT32(cr2, Stm32n6I2cState),
        VMSTATE_UINT32(oar1, Stm32n6I2cState),
        VMSTATE_UINT32(oar2, Stm32n6I2cState),
        VMSTATE_UINT32(timingr, Stm32n6I2cState),
        VMSTATE_UINT32(timeoutr, Stm32n6I2cState),
        VMSTATE_UINT32(isr, Stm32n6I2cState),
        VMSTATE_UINT32(pecr, Stm32n6I2cState),
        VMSTATE_UINT32(txdr, Stm32n6I2cState),
        VMSTATE_UINT32(rxdr, Stm32n6I2cState),
        VMSTATE_UINT32(phase, Stm32n6I2cState),
        VMSTATE_UINT32(remaining, Stm32n6I2cState),
        VMSTATE_BOOL(own_transfer, Stm32n6I2cState),
        VMSTATE_BOOL(target_active, Stm32n6I2cState),
        VMSTATE_BOOL(target_addr10, Stm32n6I2cState),
        VMSTATE_BOOL(target_first_byte, Stm32n6I2cState),
        VMSTATE_UINT32(match_addr, Stm32n6I2cState),
        VMSTATE_TIMER_PTR(timer, Stm32n6I2cState),
        VMSTATE_END_OF_LIST()
    }
};

static const Property stm32n6_i2c_properties[] = {
    DEFINE_PROP_UINT8("instance", Stm32n6I2cState, instance, 1),
    DEFINE_PROP_UINT32("clk-hz", Stm32n6I2cState, clk_hz,
                       STM32N6_I2C_DEFAULT_CLK_HZ),
};

static void stm32n6_i2c_init(Object *obj)
{
    Stm32n6I2cState *s = STM32N6_I2C(obj);

    memory_region_init_io(&s->mmio, obj, &stm32n6_i2c_ops, s,
                          TYPE_STM32N6_I2C, STM32N6_I2C_MMIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mmio);
    qdev_init_gpio_out_named(DEVICE(obj), s->irq, STM32N6_I2C_IRQ_NAME,
                             STM32N6_I2C_IRQ_COUNT);
    object_initialize_child(obj, "target", &s->target,
                            TYPE_STM32N6_I2C_TARGET);
}

static void stm32n6_i2c_realize(DeviceState *dev, Error **errp)
{
    Stm32n6I2cState *s = STM32N6_I2C(dev);

    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, stm32n6_i2c_tick, s);
    s->bus = i2c_init_bus(dev, STM32N6_I2C_BUS_NAME);

    s->target.i2c = s;
    if (!qdev_realize(DEVICE(&s->target), BUS(s->bus), errp)) {
        return;
    }
    stm32n6_i2c_sync_target_address(s);
}

static void stm32n6_i2c_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->desc = "STM32N6 I2C controller";
    dc->vmsd = &vmstate_stm32n6_i2c;
    dc->realize = stm32n6_i2c_realize;
    device_class_set_props(dc, stm32n6_i2c_properties);
    rc->phases.hold = stm32n6_i2c_reset_hold;
}

static const TypeInfo stm32n6_i2c_info = {
    .name = TYPE_STM32N6_I2C,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(Stm32n6I2cState),
    .instance_init = stm32n6_i2c_init,
    .class_init = stm32n6_i2c_class_init,
};

static void stm32n6_i2c_register_types(void)
{
    type_register_static(&stm32n6_i2c_target_info);
    type_register_static(&stm32n6_i2c_info);
}

type_init(stm32n6_i2c_register_types)
