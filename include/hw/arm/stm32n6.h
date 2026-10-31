/*
 * STM32N6 machine family
 *
 * Minimal-but-correct memory map for ST STM32N6 (Cortex-M55) parts as
 * declared in CMSIS device header stm32n657xx.h and RM0486.
 *
 * See the COPYING file in the top-level directory.
 */

#ifndef HW_ARM_STM32N6_H
#define HW_ARM_STM32N6_H

#include "hw/arm/armv7m.h"
#include "hw/core/boards.h"
#include "hw/core/qdev-properties.h"

#define TYPE_STM32N6_MACHINE MACHINE_TYPE_NAME("stm32n6570-dk")
OBJECT_DECLARE_SIMPLE_TYPE(STM32N6MachineState, STM32N6_MACHINE)

#define NUM_N6_GPIOS 8
#define NUM_N6_UARTS 11
#define NUM_N6_NVIC_IRQS 195

struct STM32N6MachineState {
    MachineState parent;

    ARMv7MState armv7m;
    /* CDC socket bridge spec: ":PORT" (TCP server on localhost), "chr:ID"
     * (existing -chardev id), or comma-free qemu_chr_new spec. When set, an
     * in-QEMU CDC host proxy owns the USB1 cable and bridges the tinyusb
     * gadget's bulk endpoints to the chardev (host:mode=none). */
    DeviceState *gpio[NUM_N6_GPIOS];
    char *cdc_socket;
    char *gpio_input_file;
    /*
     * pwm="A0:TIM2:1;B1:TIM5:2" routes OC channel waveforms onto GPIO
     * pads (AF-mode IDR reads the channel); parsed at machine init.
     */
    char *pwm_route;

    /*
     * motor="TIM2:2;TIM3:1;D0;D1" attaches a pwm-motor plant: PWM from
     * the first timer's channel, tach A/B into the second timer's two
     * capture inputs, direction/enable from GPIO port pins (optional).
     */
    char *motor_route;

    /*
     * motor-panel=":5757" attaches the pwm-motor panel chardev:
     * ":PORT" is loopback TCP server sugar, else any qemu_chr_new
     * spec. JSON telemetry out, control commands in.
     */
    char *motor_panel;

    /*
     * transport="TIM2:1;TIM5:1;D0;D1;D2;D3;D4;D5;D6;D7" attaches a
     * sheet-transport plant: PWM channels for the two drive domains,
     * direction/enable GPIO pins per domain, and four GPIO input pins
     * for the progress sensors (all GPIO parts optional).
     */
    char *transport_route;

    /*
     * sheet-panel=":5758" attaches the sheet-transport panel chardev
     * (same sugar as motor-panel; use a websocket:... spec for the
     * HTML front end).
     */
    char *sheet_panel;

    /*
     * ADC1 and ADC2 instances (created unconditionally at machine
     * init); the motor current-sense line feeds channel 0 of both.
     */
    DeviceState *adc[2];
    uint32_t xspi_size[3];
    /*
     * boot-base="0x70000000" moves the CM55 secure vector base away
     * from the default ITCM boot at 0x10000000 (FSBL), e.g. to the
     * XSPI2 XIP window for an SB image.
     */
    uint32_t boot_base;
};

#endif /* HW_ARM_STM32N6_H */
