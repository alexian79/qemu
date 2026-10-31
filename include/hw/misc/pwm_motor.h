/*
 * Generic PWM-driven motor with a slotted tach wheel
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * A plant model, not a register model: an ideal H-bridge feeds a
 * first-order rotational load whose speed tracks the applied PWM duty.
 *
 * Inputs (one line each, wired by the machine or board code):
 *   "pwm"   chopper waveform from a timer output-compare line
 *   "dir"   direction select (high: forward, low: reverse)
 *   "en"    driver enable (low: coast, no applied voltage)
 *
 * Outputs (named "tach", lines A then B):
 *   A       one pulse per slot (2 * slots edges per revolution)
 *   B       offset by a quarter slot: with "dir" high the B edges lead
 *           the A edges; reversing "dir" flips the phase order, so a
 *           quadrature-capable input stage can tell the directions
 *           apart

 * Outputs (named "isen", two identical taps, in addition to "tach"):
 *   isen    16-bit unsigned analog code of one current-sense model,
 *           duplicated on both lines (friction share + load share +
 *           slip-proportional drive current, clamped to full scale,
 *           0 when not driven). Wired by the machine to the ADC1 and
 *           ADC2 input channel 0.
 *
 *
 * Physics: between input changes the applied voltage V is piecewise
 * constant and the speed follows the first-order law
 *
 *   dw/dt = (winf - w) / tau,   winf = rpm_per_volt * V * 2*pi / 60
 *
 * with V = vbus * duty * dir * en. The solution is exponential, so the
 * state is carried in closed form from an anchor (t0, w0, th0): no
 * integration loop runs while nothing happens. Rotor position
 * theta(t) = th0 + winf*dt + (w0 - winf)*tau*(1 - e^-dt/tau) is exact;
 * the time at which theta reaches the next quarter-slot boundary is
 * bracketed and bisected on that closed form (deterministic, ~64
 * bisections), so tach edges are single scheduled timer events and
 * nothing spins while the wheel is at rest or coasting to a stop.
 *
 * When an input flips, the state is frozen exactly at that virtual
 * instant from the closed form and re-anchored; when the wheel crosses
 * a quarter slot the anchor is snapped onto the slot grid, so edge
 * times never accumulate error.
 *
 * Panel interface (optional "chardev" link): newline-delimited JSON in
 * both directions. Commands are objects with any of "manual", "en",
 * "dir", "duty" (0..100), "load" (0..100); telemetry is emitted every
 * 100 ms of virtual time while a client is attached. While "manual"
 * is set the panel replaces the pwm/dir/en inputs with duty/dir/en
 * (load is a per-cent speed droop); an input flip by the guest still
 * only re-anchors the physics, and a panel disconnect returns control
 * to the GPIO inputs.
 *
 * Limitations (documented simplifications): no back-EMF current loop,
 * no Coulomb friction (a coasting wheel decays exponentially and never
 * holds against a load torque), duty is averaged over the chopper
 * period (no current ripple), and the outputs are ideal voltage levels.
 */

#ifndef HW_MISC_PWM_MOTOR_H
#define HW_MISC_PWM_MOTOR_H

#include "chardev/char-fe.h"
#include "hw/core/qdev.h"

#define TYPE_PWM_MOTOR "pwm-motor"

/* number of tach wheel outputs: channel A and channel B */
#define PWM_MOTOR_TACH_LINES 2

/* identical current-sense taps: one per ADC instance */
#define PWM_MOTOR_ISEN_LINES 2

OBJECT_DECLARE_SIMPLE_TYPE(PwmMotorState, PWM_MOTOR)

/**
 * struct PwmMotorState - plant state of the virtual motor
 *
 * @qdev: parent device
 * @tach: tach wheel quadrature outputs: index 0 = A, index 1 = B
 * @isen: current-sense analog outputs, identical taps (16-bit code)
 * @timer: armed for the next quarter-slot crossing (or deleted)
 * @vbus_mv: bus voltage in millivolts
 * @rpm_per_volt: no-load speed slope of the first-order model
 * @tau_us: mechanical time constant in microseconds
 * @slots: tach wheel slot count (pulses per revolution on one channel)
 * @anchor_ns: virtual time of the state anchor
 * @omega0: angular speed at the anchor (rad/s, signed)
 * @theta0: angle at the anchor (rad, always @quarter * quarter slot)
 * @quarter: slot-grid index of the anchor (channel phases are k mod 4)
 * @omega_inf: asymptotic angular speed under the current inputs
 * @pwm_level: last level seen on the "pwm" input
 * @duty_avg: exponentially smoothed pwm level (drive duty applied
 *     to the rotor; tracks a PWM square wave, equals a static level)
 * @duty_ns: virtual time of the last duty averaging update
 * @armed_ns: deadline of the armed quarter-crossing timer
 *     (INT64_MIN when disarmed)
 * @dir_level: last level seen on the "dir" input
 * @en_level: last level seen on the "en" input
 * @a_level: last level emitted on channel A
 * @b_level: last level emitted on channel B
 * @chr: optional panel chardev backend
 * @panel_timer: 100 ms telemetry timer (armed while a client is up)
 * @panel_manual: panel drives en/dir/duty instead of the GPIO inputs
 * @panel_en: panel enable request
 * @panel_dir: panel direction request (high: forward)
 * @panel_duty: panel drive duty, percent
 * @panel_load: panel load, percent of speed droop
 * @a_rises: cumulative rising edges emitted on A
 * @b_rises: cumulative rising edges emitted on B
 * @meas_ns: drive-on accumulation cursor (virtual ns)
 * @win_ns: telemetry measurement window start (virtual ns)
 * @on_ns: time the drive was on inside the window (ns)
 * @win_a: A rise count at the window start
 * @win_b: B rise count at the window start
 * @rx: panel command line assembly buffer
 */
struct PwmMotorState {
    DeviceState qdev;

    qemu_irq tach[PWM_MOTOR_TACH_LINES];
    qemu_irq isen[PWM_MOTOR_ISEN_LINES];
    QEMUTimer *isen_timer;
    int64_t isen_last;
    QEMUTimer *timer;

    uint32_t vbus_mv;
    uint32_t rpm_per_volt;
    uint32_t tau_us;
    uint32_t slots;

    int64_t anchor_ns;
    double omega0;
    double theta0;
    int64_t quarter;
    double omega_inf;

    bool pwm_level;
    double duty_avg;
    int64_t duty_ns;
    int64_t armed_ns;
    bool dir_level;
    bool en_level;
    bool a_level;
    bool b_level;

    CharFrontend chr;
    QEMUTimer *panel_timer;
    bool panel_manual;
    bool panel_en;
    bool panel_dir;
    double panel_duty;
    double panel_load;

    uint64_t a_rises;
    uint64_t b_rises;
    int64_t meas_ns;
    int64_t win_ns;
    int64_t on_ns;
    uint64_t win_a;
    uint64_t win_b;
    GString *rx;
};

#endif /* HW_MISC_PWM_MOTOR_H */
