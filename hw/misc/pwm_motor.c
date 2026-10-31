/*
 * Generic PWM-driven motor with a slotted tach wheel
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Plant model of a motor behind an ideal H-bridge: speed follows the
 * applied voltage with a first-order law, and a slotted wheel on the
 * shaft emits a quadrature tach pair. The full model description,
 * equations and simplifications are documented in
 * include/hw/misc/pwm_motor.h.
 */

#include "qemu/osdep.h"
#include "qemu/timer.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "migration/vmstate.h"
#include "migration/qemu-file-types.h"
#include "qapi/error.h"
#include "hw/misc/pwm_motor.h"

#include <math.h>

#define PI 3.14159265358979323846

static inline double pwm_motor_tau(const PwmMotorState *s)
{
    return (double) s->tau_us / 1e6;
}

static inline double pwm_motor_quarter(const PwmMotorState *s)
{
    return 2.0 * PI / (4.0 * (double)s->slots);
}

/* Signed asymptotic speed for the present input levels. */
static double pwm_motor_omega_inf(const PwmMotorState *s)
{
    double v = 0.0;

    if (s->en_level && s->pwm_level) {
        v = (double) s->vbus_mv / 1e3;
        if (!s->dir_level) {
            v = -v;
        }
    }
    return (double)s->rpm_per_volt * v * 2.0 * PI / 60.0;
}

/* Closed-form rotor angle dt >= 0 seconds past the anchor. */
static double pwm_motor_theta_at(const PwmMotorState *s, double dt)
{
    double tau = pwm_motor_tau(s);
    double e = exp(-dt / tau);

    return s->theta0 + s->omega_inf * dt +
           (s->omega0 - s->omega_inf) * tau * (1.0 - e);
}

/*
 * Re-anchor the closed form at the current virtual instant: evaluate
 * speed and angle now, then adopt them as the new initial condition
 * under the (possibly new) asymptotic speed.
 */
static void pwm_motor_reanchor(PwmMotorState *s)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    double dt = (double) (now - s->anchor_ns) / 1e9;

    if (dt > 0.0) {
        double e = exp(-dt / pwm_motor_tau(s));

        s->theta0 = pwm_motor_theta_at(s, dt);
        s->omega0 = s->omega_inf + (s->omega0 - s->omega_inf) * e;
        s->anchor_ns = now;
    }
    s->omega_inf = pwm_motor_omega_inf(s);
}

/*
 * Emit the quadrature pair for the current slot-grid index: forward
 * (quarter index increasing) visits A=1/B=0, A=1/B=1, A=0/B=1,
 * A=0/B=0, so the B edges lead the A edges; running the wheel
 * backwards visits the states in reverse order.
 */
static void pwm_motor_emit(PwmMotorState *s)
{
    unsigned int phase = (unsigned int)(s->quarter & 3);
    bool a = phase == 0 || phase == 1;
    bool b = phase == 1 || phase == 2;

    if (a != s->a_level) {
        s->a_level = a;
        qemu_set_irq(s->tach[0], a);
    }
    if (b != s->b_level) {
        s->b_level = b;
        qemu_set_irq(s->tach[1], b);
    }
}

/*
 * Solve for the earliest t at which the wheel has travelled target
 * radians past the anchor (target carries the direction of travel),
 * by geometric bracketing and bisection on the closed form. Returns
 * false when the trajectory never gets there: coasting (winf == 0)
 * with a remaining travel shorter than the wheel will still cover.
 */
static bool pwm_motor_cross_time(const PwmMotorState *s, double target,
                                 double *out_dt)
{
    double wref = fabs(s->omega0) > fabs(s->omega_inf) ? fabs(s->omega0)
                                                       : fabs(s->omega_inf);
    double lo = 0.0;
    double hi;
    int i;

    if (target > 0.0 ? (s->omega0 <= 0.0 && s->omega_inf <= 0.0)
                     : (s->omega0 >= 0.0 && s->omega_inf >= 0.0)) {
        return false;   /* never moves towards the target */
    }

    hi = fabs(target) / wref + 10.0 * pwm_motor_tau(s);
    for (i = 0; i < 200; i++) {
        double prog = pwm_motor_theta_at(s, hi) - s->theta0;

        if ((target > 0.0 && prog >= target) ||
            (target < 0.0 && prog <= target)) {
            break;
        }
        hi *= 2.0;
    }
    if (i == 200) {
        return false;   /* asymptotic travel falls short of the slot */
    }

    for (i = 0; i < 64; i++) {
        double mid = (lo + hi) / 2.0;
        double prog = pwm_motor_theta_at(s, mid) - s->theta0;
        bool past = (target > 0.0 && prog >= target) ||
                    (target < 0.0 && prog <= target);

        if (past) {
            hi = mid;
        } else {
            lo = mid;
        }
    }
    *out_dt = hi;
    return true;
}

/* Arm the timer for the next quarter-slot crossing, if one exists. */
static void pwm_motor_schedule(PwmMotorState *s)
{
    int direction;
    double dt;

    if (s->omega0 == 0.0 && s->omega_inf == 0.0) {
        timer_del(s->timer);
        return;
    }
    direction = s->omega0 != 0.0 ? (s->omega0 > 0 ? 1 : -1)
                                 : (s->omega_inf > 0 ? 1 : -1);

    if (!pwm_motor_cross_time(s, direction * pwm_motor_quarter(s), &dt) ||
        dt > 9e9) {
        /* unreachable, or beyond any useful scheduling horizon */
        timer_del(s->timer);
        return;
    }
    timer_mod(s->timer,
              MAX(s->anchor_ns + (int64_t)(dt * 1e9) + 1,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 1));
}

static void pwm_motor_tick(void *opaque)
{
    PwmMotorState *s = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    double dt = (double) (now - s->anchor_ns) / 1e9;

    /*
     * land on the crossing: evaluate, then snap the anchor back onto
     * the slot grid so edge times never accumulate error
     */
    s->theta0 = pwm_motor_theta_at(s, dt);
    s->omega0 = s->omega_inf +
                (s->omega0 - s->omega_inf) * exp(-dt / pwm_motor_tau(s));
    s->anchor_ns = now;

    if (s->omega0 >= 0.0) {
        s->quarter++;
    } else {
        s->quarter--;
    }
    s->theta0 = (double)s->quarter * pwm_motor_quarter(s);

    /*
     * The wheel has no absolute origin, so fold the quarter index by a
     * whole number of quadrature phases (a multiple of four) to keep
     * the theta0 magnitude -- and with it the double resolution --
     * bounded.
     */
    if (s->quarter > (int64_t)8 * s->slots * 1000000) {
        s->quarter -= (int64_t)4 * s->slots * 1000000;
    } else if (s->quarter < -(int64_t)8 * s->slots * 1000000) {
        s->quarter += (int64_t)4 * s->slots * 1000000;
    }

    pwm_motor_emit(s);
    pwm_motor_schedule(s);
}

/*
 * One handler per named input: the GPIO core hands each handler only
 * its own group's line index (always 0 here), so the field to update
 * is fixed per handler.
 */
static void pwm_motor_pwm_input(void *opaque, int n, int level)
{
    PwmMotorState *s = opaque;

    if (n != 0 || s->pwm_level == (bool)level) {
        return;
    }
    s->pwm_level = (bool)level;
    pwm_motor_reanchor(s);
    pwm_motor_schedule(s);
}

static void pwm_motor_dir_input(void *opaque, int n, int level)
{
    PwmMotorState *s = opaque;

    if (n != 0 || s->dir_level == (bool)level) {
        return;
    }
    s->dir_level = (bool)level;
    pwm_motor_reanchor(s);
    pwm_motor_schedule(s);
}

static void pwm_motor_en_input(void *opaque, int n, int level)
{
    PwmMotorState *s = opaque;

    if (n != 0 || s->en_level == (bool)level) {
        return;
    }
    s->en_level = (bool)level;
    pwm_motor_reanchor(s);
    pwm_motor_schedule(s);
}

static void pwm_motor_reset(DeviceState *dev)
{
    PwmMotorState *s = PWM_MOTOR(dev);

    timer_del(s->timer);
    s->anchor_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    s->omega0 = 0.0;
    s->theta0 = 0.0;
    s->quarter = 0;
    s->omega_inf = 0.0;
    s->pwm_level = false;
    s->dir_level = false;
    s->en_level = false;
    s->a_level = false;
    s->b_level = false;
    qemu_set_irq(s->tach[0], 0);
    qemu_set_irq(s->tach[1], 0);
}

static void pwm_motor_realize(DeviceState *dev, Error **errp)
{
    PwmMotorState *s = PWM_MOTOR(dev);

    if (s->slots == 0 || (s->slots & 1)) {
        error_setg(errp, "slots must be a positive even number "
                         "(the quadrature code needs 4 states/slot)");
        return;
    }
    if (s->tau_us == 0) {
        error_setg(errp, "tau-us must be nonzero");
        return;
    }
    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, pwm_motor_tick, s);
    s->anchor_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
}

/*
 * The migration core has no double helper; carry the plant state as
 * the raw IEEE-754 bit pattern.
 */
static int put_double(QEMUFile *f, void *pv, size_t size,
                      const VMStateField *field, JSONWriter *vmdesc)
{
    const double *v = pv;
    uint64_t bits;

    memcpy(&bits, v, sizeof bits);
    qemu_put_be64(f, bits);
    return 0;
}

static int get_double(QEMUFile *f, void *pv, size_t size,
                      const VMStateField *field)
{
    double *v = pv;
    uint64_t bits = qemu_get_be64(f);

    memcpy(v, &bits, sizeof bits);
    return 0;
}

static const VMStateInfo vmstate_info_double = {
    .name = "pwm-motor-double",
    .get  = get_double,
    .put  = put_double,
};

#define VMSTATE_DOUBLE(_field, _state) \
    VMSTATE_SINGLE(_field, _state, 0, vmstate_info_double, double)

static const Property pwm_motor_properties[] = {
    DEFINE_PROP_UINT32("vbus-mv", PwmMotorState, vbus_mv, 12000),
    DEFINE_PROP_UINT32("rpm-per-volt", PwmMotorState, rpm_per_volt, 1000),
    DEFINE_PROP_UINT32("tau-us", PwmMotorState, tau_us, 50000),
    DEFINE_PROP_UINT32("slots", PwmMotorState, slots, 12),
};

static const VMStateDescription vmstate_pwm_motor = {
    .name = "pwm-motor",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_INT64(anchor_ns, PwmMotorState),
        VMSTATE_DOUBLE(omega0, PwmMotorState),
        VMSTATE_DOUBLE(theta0, PwmMotorState),
        VMSTATE_INT64(quarter, PwmMotorState),
        VMSTATE_DOUBLE(omega_inf, PwmMotorState),
        VMSTATE_BOOL(pwm_level, PwmMotorState),
        VMSTATE_BOOL(dir_level, PwmMotorState),
        VMSTATE_BOOL(en_level, PwmMotorState),
        VMSTATE_BOOL(a_level, PwmMotorState),
        VMSTATE_BOOL(b_level, PwmMotorState),
        VMSTATE_TIMER_PTR(timer, PwmMotorState),
        VMSTATE_END_OF_LIST()
    }
};

static void pwm_motor_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = pwm_motor_realize;
    device_class_set_props(dc, pwm_motor_properties);
    dc->vmsd = &vmstate_pwm_motor;
    device_class_set_legacy_reset(dc, pwm_motor_reset);
}

static void pwm_motor_init(Object *obj)
{
    DeviceState *dev = DEVICE(obj);
    PwmMotorState *s = PWM_MOTOR(dev);

    qdev_init_gpio_in_named(dev, pwm_motor_pwm_input, "pwm", 1);
    qdev_init_gpio_in_named(dev, pwm_motor_dir_input, "dir", 1);
    qdev_init_gpio_in_named(dev, pwm_motor_en_input, "en", 1);
    qdev_init_gpio_out_named(dev, s->tach, "tach", PWM_MOTOR_TACH_LINES);
}

static const TypeInfo pwm_motor_types[] = {
    {
        .name          = TYPE_PWM_MOTOR,
        .parent        = TYPE_DEVICE,
        .instance_size = sizeof(PwmMotorState),
        .instance_init = pwm_motor_init,
        .class_init    = pwm_motor_class_init,
    },
};

DEFINE_TYPES(pwm_motor_types)
