/*
 * STM32N6 I2C controller (I2C1..I2C4)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * The register layout follows I2C_TypeDef in the ST CMSIS device header
 * (stm32n657xx.h): CR1/CR2/OAR1/OAR2/TIMINGR/TIMEOUTR/ISR/ICR/PECR/RXDR/TXDR
 * at 0x00..0x28. The instance block occupies one 0x400 peripheral slot
 * (I2C1/I2C2/I2C3 sit at APB1 +0x5400/+0x5800/+0x5C00, I2C4 at
 * APB4 +0x1C00); accesses above 0x2B are logged and read as zero.
 *
 * One reusable device models any of the four instances; "instance" only
 * selects the number printed in log messages.
 *
 * Model scope (see hw/i2c/stm32n6_i2c.c for the behavioural contract):
 *   - controller (master) mode on a QEMU I2CBus: START / repeated START /
 *     STOP, 7-bit (SADD[7:1]) and 10-bit (11110 A9 A8 header) addressing,
 *     byte-wise TXDR/RXDR moves, the NBYTES/RELOAD/AUTOEND byte counter
 *     with TXIS/RXNE/TC/TCR/STOPF/NACKF; CR2 set-only condition bits are
 *     stored and cleared by hardware, and a START written during an
 *     AUTOEND=0 transfer is deferred to the end of NBYTES,
 *   - target (slave) mode for the enabled own addresses OAR1/OAR2 and the
 *     general call (only while PE=1; OA2MSK excludes reserved addresses)
 *     through an embedded "stm32n6-i2c-target" I2C slave attached to this
 *     device's own bus; target overrun NACKs the lost byte,
 *   - SCL/SDA timing is not wired to pads: bus phases advance on
 *     QEMU_CLOCK_VIRTUAL at the rate derived from TIMINGR and "clk-hz", so
 *     polled flags make forward progress without any busy waiting,
 *   - error flags have modeled sources: BERR on a CR2 write asking for
 *     START and STOP at once, ARLO when another controller ends the
 *     transaction this one holds, OVR from target overrun/underrun,
 *     NACKF on any NACK; being addressed while START is still pending
 *     drops back to target mode and clears START,
 *   - PEC/SMBus (PECEN, PECBYTE, ALERT, SMBHEN/SMBDEN), the timeout
 *     detector (TIMEOUTR) and the noise filters are stored but not
 *     modelled: PECERR, TIMEOUT and ALERT are never set.
 *
 * GPIO outputs (all named, connect with qdev_connect_gpio_out_named):
 *   "irq"  2 interrupt lines, matching the CMSIS I2Cx_EV_IRQn / I2Cx_ER_IRQn
 *          pair (I2C1_EV=100/I2C1_ER=101 ... I2C4_EV=106/I2C4_ER=107):
 *          line 0 STM32N6_I2C_IRQ_EVENT carries the event sources, asserted
 *          while (ISR & event-enables) != 0 with TXIE->TXIS, RXIE->RXNE,
 *          ADDRIE->ADDR, NACKIE->NACKF, STOPIE->STOPF, TCIE->TC|TCR;
 *          line 1 STM32N6_I2C_IRQ_ERROR carries the error sources, asserted
 *          while CR1.ERRIE is set and (ISR &
 *          BERR|ARLO|OVR|PECERR|TIMEOUT|ALERT) != 0 (RM0486 63.9.1).
 *          NACKF is an event source, not an error source.
 *
 * Qdev properties for machine integrators:
 *   "instance"  uint8,  default 1 - instance number (1..4) used in log
 *               messages only; no functional effect.
 *   "clk-hz"    uint32, default 24000000 - i2c_ker_ck in Hz; scales only
 *               the modelled phase durations taken from TIMINGR.
 *
 * Bus: realisation creates the I2CBus named STM32N6_I2C_BUS_NAME. Attach
 * peripherals with
 *   i2c_slave_create_simple(I2C_BUS(qdev_get_child_bus(dev,
 *                               STM32N6_I2C_BUS_NAME)), type, addr)
 * The two interrupt outputs leave only on the named "irq" lines, so the
 * machine connects them with
 *   qdev_connect_gpio_out_named(dev, "irq", STM32N6_I2C_IRQ_EVENT, ev_irq)
 *   qdev_connect_gpio_out_named(dev, "irq", STM32N6_I2C_IRQ_ERROR, er_irq)
 *
 * Child devices (created by this device, realised on its "i2c" bus):
 *   "target" TYPE_STM32N6_I2C_TARGET - the own-address target endpoint.
 */

#ifndef HW_I2C_STM32N6_I2C_H
#define HW_I2C_STM32N6_I2C_H

#include "hw/core/sysbus.h"
#include "hw/i2c/i2c.h"

#define TYPE_STM32N6_I2C "stm32n6-i2c"
OBJECT_DECLARE_SIMPLE_TYPE(Stm32n6I2cState, STM32N6_I2C)

/*
 * Internal I2C slave that carries the STM32N6 target (own address) side of
 * the model. It holds no state of its own: every callback forwards to the
 * parent controller's register file. Machine code never instantiates it.
 */
#define TYPE_STM32N6_I2C_TARGET "stm32n6-i2c-target"
OBJECT_DECLARE_SIMPLE_TYPE(Stm32n6I2cTargetState, STM32N6_I2C_TARGET)

struct Stm32n6I2cTargetState {
    I2CSlave parent_obj;
    Stm32n6I2cState *i2c;      /* the owning controller, wired at realize */
};

/* Named GPIO/bus names. */
#define STM32N6_I2C_IRQ_NAME     "irq"
#define STM32N6_I2C_IRQ_COUNT    2
/* "irq" line indices (CMSIS event / error interrupt routing). */
#define STM32N6_I2C_IRQ_EVENT    0
#define STM32N6_I2C_IRQ_ERROR    1
#define STM32N6_I2C_BUS_NAME     "i2c"

/* One peripheral slot: 0x400 keeps neighbouring instances unshadowed. */
#define STM32N6_I2C_MMIO_SIZE    0x400

/* Registers, offsets from I2C_TypeDef in stm32n657xx.h */
#define STM32N6_I2C_CR1          0x00
#define STM32N6_I2C_CR2          0x04
#define STM32N6_I2C_OAR1         0x08
#define STM32N6_I2C_OAR2         0x0C
#define STM32N6_I2C_TIMINGR      0x10
#define STM32N6_I2C_TIMEOUTR     0x14
#define STM32N6_I2C_ISR          0x18
#define STM32N6_I2C_ICR          0x1C
#define STM32N6_I2C_PECR         0x20
#define STM32N6_I2C_RXDR         0x24
#define STM32N6_I2C_TXDR         0x28
/* last implemented register + 32-bit word */
#define STM32N6_I2C_REG_END      0x2C

/* Controller engine phases; a phase with no armed timer is a stretch. */
enum Stm32n6I2cPhase {
    STM32N6_I2C_PH_NONE = 0,    /* idle, no controller transfer */
    STM32N6_I2C_PH_STARTWAIT,   /* START pending: waiting for a free bus */
    STM32N6_I2C_PH_ADDR,        /* START done, address phase pending */
    STM32N6_I2C_PH_TXWAIT,      /* TXIS set, SCL stretched until TXDR write */
    STM32N6_I2C_PH_TXDATA,      /* TXDR byte being shifted out */
    STM32N6_I2C_PH_RXDATA,      /* a receive byte is being sampled */
    STM32N6_I2C_PH_RXWAIT,      /* RXNE set, SCL stretched until RXDR read */
    STM32N6_I2C_PH_TCR,         /* reload: SCL stretched until NBYTES reload */
    STM32N6_I2C_PH_TC,          /* software end: TC set, waiting for SW */
    STM32N6_I2C_PH_STOP,        /* STOP condition being emitted */
};

struct Stm32n6I2cState {
    SysBusDevice parent_obj;

    MemoryRegion mmio;
    QEMUTimer *timer;
    qemu_irq irq[STM32N6_I2C_IRQ_COUNT];

    I2CBus *bus;                /* the "i2c" bus created at realize */
    Stm32n6I2cTargetState target; /* own-address target endpoint on the bus */

    /*
     * Register file. ICR is write-only (never stored); RXDR is read-only but
     * of course holds the received byte. Undocumented bits are kept raw.
     */
    uint32_t cr1, cr2, oar1, oar2;
    uint32_t timingr, timeoutr;
    uint32_t isr, pecr, rxdr, txdr;

    /* qdev properties */
    uint8_t instance;
    uint32_t clk_hz;

    /* controller (mode) engine */
    uint32_t phase;             /* enum Stm32n6I2cPhase */
    uint32_t remaining;         /* bytes left in the current NBYTES cycle */
    bool own_transfer;          /* this controller holds the bus transaction */
    bool restart_pending;       /* repeated START latched until NBYTES ends */

    /* target (mode) bookkeeping */
    bool target_active;         /* addressed as a target by a controller */
    bool target_addr10;         /* 10-bit header matched, low byte expected */
    bool target_first_byte;     /* next target-transmit byte is the first */
    uint32_t match_addr;        /* address that produced ADDR (ADDCODE) */
};

#endif /* HW_I2C_STM32N6_I2C_H */
