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
#include "hw/core/qdev-properties-system.h"
#include "migration/vmstate.h"
#include "migration/qemu-file-types.h"
#include "qapi/error.h"
#include "system/reset.h"
#include "qobject/qdict.h"
#include "qobject/qjson.h"
#include "qobject/qnum.h"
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

/*
 * Duty averaging time constant: far above any sensible PWM period,
 * far below the mechanical time constant, so a PWM square wave on
 * the "pwm" line averages to its duty for the rotor while a static
 * level passes through with only a short soft-start.
 */
#define PWM_MOTOR_DUTY_TAU_NS (5 * SCALE_MS)

/* Advance the exponentially smoothed pwm level to `now`. */
static void pwm_motor_duty_update(PwmMotorState *s, int64_t now)
{
    double dt = (double) (now - s->duty_ns) / 1e9;

    if (dt > 0.0) {
        double alpha = 1.0 - exp(-dt / (PWM_MOTOR_DUTY_TAU_NS / 1e9));
        double level = s->pwm_level ? 1.0 : 0.0;

        s->duty_avg += (level - s->duty_avg) * alpha;
        s->duty_ns = now;
    }
}

/*
 * Signed asymptotic speed for the present drive state: the panel's
 * duty/dir/en win over the GPIO inputs while panel manual mode is on;
 * panel "load" is a per-cent droop of the applied bus voltage.
 */
static double pwm_motor_omega_inf(const PwmMotorState *s)
{
    double v = 0.0;

    if (s->panel_manual) {
        if (s->panel_en && s->panel_duty > 0.0) {
            v = (double) s->vbus_mv / 1e3 * s->panel_duty / 100.0 *
                (1.0 - s->panel_load / 100.0);
            if (!s->panel_dir) {
                v = -v;
            }
        }
    } else if (s->en_level && s->duty_avg > 0.0) {
        v = (double) s->vbus_mv / 1e3 * s->duty_avg;
        if (!s->dir_level) {
            v = -v;
        }
    }
    return (double) s->rpm_per_volt * v * 2.0 * PI / 60.0;
}

static bool pwm_motor_en_eff(const PwmMotorState *s)
{
    return s->panel_manual ? s->panel_en : s->en_level;
}

static bool pwm_motor_dir_eff(const PwmMotorState *s)
{
    return s->panel_manual ? s->panel_dir : s->dir_level;
}

/* True while voltage is actually applied to the winding. */
static bool pwm_motor_drive_on(const PwmMotorState *s)
{
    if (s->panel_manual) {
        return s->panel_en && s->panel_duty > 0.0;
    }
    return s->en_level && s->pwm_level;
}

/* Bank drive-on time up to now; call before any drive-state change. */
static void pwm_motor_measure_tick(PwmMotorState *s)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    pwm_motor_duty_update(s, now);
    if (pwm_motor_drive_on(s)) {
        s->on_ns += now - s->meas_ns;
    }
    s->meas_ns = now;
}

/* Rotor speed evaluated from the anchor at the current instant. */
static double pwm_motor_omega_now(const PwmMotorState *s)
{
    double dt = (double) (qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) -
                          s->anchor_ns) / 1e9;

    return s->omega_inf +
           (s->omega0 - s->omega_inf) * exp(-dt / pwm_motor_tau(s));
}

/*
 * Current-sense model behind the "isen" line: the conduction share
 * gives the applied duty, friction and the panel load contribute a
 * steady component, and any slip between the applied duty and the
 * back-EMF speed contributes a proportional current, clamped to full
 * scale. Undriven reads zero (regeneration is not modelled). The
 * constants are chosen so a stalled full-duty drive saturates the
 * sense, while no-load running sits near its 5 % floor.
 */
static uint32_t pwm_motor_isen_code(const PwmMotorState *s)
{
    double w_sync = (double) s->rpm_per_volt * s->vbus_mv / 1e3 *
                    2.0 * PI / 60.0;
    double duty = 0.0;
    double load = 0.0;
    double slip;
    double i;

    if (pwm_motor_drive_on(s)) {
        duty = s->panel_manual ? s->panel_duty / 100.0 : s->duty_avg;
        load = s->panel_manual ? s->panel_load / 100.0 : 0.0;
    }
    slip = duty;
    if (w_sync > 0.0) {
        slip -= fabs(pwm_motor_omega_now(s)) / w_sync;
    }
    i = 0.05 * duty + 0.45 * load + 0.9 * (slip > 0.0 ? slip : 0.0);
    if (i < 0.0) {
        i = 0.0;
    } else if (i > 1.0) {
        i = 1.0;
    }
    return (uint32_t) (i * 65535.0 + 0.5);
}

static void pwm_motor_reanchor(PwmMotorState *s);

/*
 * The rotor accelerates continuously between drive events -- and the
 * inputs can change without producing any edge at all (a PWM duty of
 * 100 % leaves the line static), so while the drive can still do
 * anything a 1 ms heartbeat runs the full state advance: evolve the
 * rotor, adopt the current duty as asymptote, land crossings, and
 * re-sample the sense line. It goes quiet once undriven and relaxed
 * to zero.
 */
static void pwm_motor_emit_isen(PwmMotorState *s, uint32_t code)
{
    for (unsigned n = 0; n < PWM_MOTOR_ISEN_LINES; n++) {
        if (s->isen[n]) {
            qemu_set_irq(s->isen[n], code);
        }
    }
    s->isen_last = code;
}

static void pwm_motor_isen_tick(void *opaque)
{
    pwm_motor_reanchor(opaque);
}

static void pwm_motor_update_isen(PwmMotorState *s)
{
    uint32_t code = pwm_motor_isen_code(s);

    pwm_motor_emit_isen(s, code);
    if (pwm_motor_drive_on(s) || code != 0 ||
        (s->en_level && s->duty_avg > 1e-3)) {
        timer_mod(s->isen_timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + SCALE_MS);
    }
}

/* Closed-form rotor angle dt >= 0 seconds past the anchor. */
static double pwm_motor_theta_at(const PwmMotorState *s, double dt)
{
    double tau = pwm_motor_tau(s);
    double e = exp(-dt / tau);

    return s->theta0 + s->omega_inf * dt +
           (s->omega0 - s->omega_inf) * tau * (1.0 - e);
}

/* Direction of travel: the anchored speed when it is moving, the
 * asymptotic speed otherwise. */
static int pwm_motor_direction(const PwmMotorState *s)
{
    if (s->omega0 != 0.0) {
        return s->omega0 > 0 ? 1 : -1;
    }
    return s->omega_inf > 0 ? 1 : -1;
}

/* Drop the armed crossing deadline. */
static void pwm_motor_disarm(PwmMotorState *s)
{
    timer_del(s->timer);
    s->armed_ns = INT64_MIN;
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
        s->a_rises += a;
        qemu_set_irq(s->tach[0], a);
    }
    if (b != s->b_level) {
        s->b_level = b;
        s->b_rises += b;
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

/*
 * Land the wheel on the slot grid at virtual time `at`: evaluate the
 * speed to that instant, step the slot-grid index one place in the
 * direction of travel and snap the angle back onto the grid, so edge
 * times never accumulate error. The wheel has no absolute origin, so
 * the quarter index is folded by whole quadrature phases (a multiple
 * of four) to keep the theta0 magnitude -- and with it the double
 * resolution -- bounded.
 */
static void pwm_motor_land(PwmMotorState *s, int64_t at)
{
    double dt = (double) (at - s->anchor_ns) / 1e9;

    s->omega0 = s->omega_inf +
                (s->omega0 - s->omega_inf) * exp(-dt / pwm_motor_tau(s));
    s->anchor_ns = at;
    s->quarter += pwm_motor_direction(s);
    s->theta0 = (double)s->quarter * pwm_motor_quarter(s);
    if (s->quarter > (int64_t)8 * s->slots * 1000000) {
        s->quarter -= (int64_t)4 * s->slots * 1000000;
    } else if (s->quarter < -(int64_t)8 * s->slots * 1000000) {
        s->quarter += (int64_t)4 * s->slots * 1000000;
    }
    pwm_motor_emit(s);
}

/*
 * Arm the timer for the next quarter-slot crossing, if one exists.
 * The closed form is exact, so re-arming from a re-anchor between
 * arming and expiry reproduces the same deadline: a fast PWM square
 * wave re-arms the crossing on every edge without ever pushing it
 * away. If theta0 has already slipped past the next grid point (a
 * delayed crossing callback overtaken by input events), that
 * crossing is landed immediately and the search continues for the
 * one ahead.
 */
static void pwm_motor_arm(PwmMotorState *s)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    int direction;
    double dt;
    double target;

    for (;;) {
        if (s->omega0 == 0.0 && s->omega_inf == 0.0) {
            pwm_motor_disarm(s);
            return;
        }
        direction = pwm_motor_direction(s);
        target = ((double)s->quarter + direction) * pwm_motor_quarter(s)
                 - s->theta0;
        if (direction > 0 ? target < 0.0 : target > 0.0) {
            pwm_motor_land(s, now);
            continue;
        }
        if (!pwm_motor_cross_time(s, target, &dt)) {
            /* asymptotic travel never reaches the next slot */
            pwm_motor_disarm(s);
            return;
        }

        s->armed_ns = s->anchor_ns + (int64_t)(dt * 1e9);
        if (s->armed_ns <= now) {
            s->armed_ns = now + 1;
        }
        timer_mod(s->timer, s->armed_ns);
        return;
    }
}

/*
 * Bring the rotor state up to date at the current instant: land every
 * crossing whose deadline expired while the callback was delayed,
 * evolve the closed form to now, adopt the (possibly new) asymptotic
 * speed and re-arm. This is the single state-advance entry point:
 * input handlers and the crossing timer both funnel through it.
 */
static void pwm_motor_reanchor(PwmMotorState *s)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    double dt;

    pwm_motor_duty_update(s, now);
    while (s->armed_ns != INT64_MIN && s->armed_ns <= now) {
        pwm_motor_land(s, s->armed_ns);
        pwm_motor_arm(s);
    }
    dt = (double) (now - s->anchor_ns) / 1e9;
    if (dt > 0.0) {
        double e = exp(-dt / pwm_motor_tau(s));

        s->theta0 = pwm_motor_theta_at(s, dt);
        s->omega0 = s->omega_inf + (s->omega0 - s->omega_inf) * e;
        s->anchor_ns = now;
    }
    s->omega_inf = pwm_motor_omega_inf(s);
    pwm_motor_arm(s);
    pwm_motor_update_isen(s);
}

static void pwm_motor_tick(void *opaque)
{
    pwm_motor_reanchor(opaque);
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
    pwm_motor_measure_tick(s);
    s->pwm_level = (bool)level;
    pwm_motor_reanchor(s);
}

static void pwm_motor_dir_input(void *opaque, int n, int level)
{
    PwmMotorState *s = opaque;

    if (n != 0 || s->dir_level == (bool)level) {
        return;
    }
    pwm_motor_measure_tick(s);
    s->dir_level = (bool)level;
    pwm_motor_reanchor(s);
}

static void pwm_motor_en_input(void *opaque, int n, int level)
{
    PwmMotorState *s = opaque;

    if (n != 0 || s->en_level == (bool)level) {
        return;
    }
    pwm_motor_measure_tick(s);
    s->en_level = (bool)level;
    pwm_motor_reanchor(s);
}

/*
 * Panel interface: one JSON object per line in; one telemetry object
 * per line out every 100 ms of virtual time while a client is up.
 * Commands carry any of "manual", "en", "dir", "duty", "load"; a
 * disconnect drops manual mode so the GPIO inputs take over again.
 */
static void pwm_motor_panel_send(PwmMotorState *s)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    double dt = (double) (now - s->anchor_ns) / 1e9;
    double omega = s->omega_inf +
                   (s->omega0 - s->omega_inf) * exp(-dt / pwm_motor_tau(s));
    double theta = pwm_motor_theta_at(s, dt);
    double win_s = (double) (now - s->win_ns) / 1e9;
    double deg = fmod(theta, 2.0 * PI) * 180.0 / PI;
    double duty;
    double af = 0.0;
    double bf = 0.0;
    g_autofree char *msg = NULL;

    pwm_motor_measure_tick(s);
    duty = s->panel_manual ? s->panel_duty
                           : (win_s > 0.0 ? 100.0 * (double) s->on_ns /
                             (win_s * 1e9) : 0.0);
    if (win_s > 0.0) {
        af = (double) (s->a_rises - s->win_a) / win_s;
        bf = (double) (s->b_rises - s->win_b) / win_s;
    }
    if (deg < 0.0) {
        deg += 360.0;
    }
    s->win_ns = now;
    s->on_ns = 0;
    s->win_a = s->a_rises;
    s->win_b = s->b_rises;

    pwm_motor_update_isen(s);
    msg = g_strdup_printf(
        "{\"t\":%" PRId64 ",\"rpm\":%.1f,\"deg\":%.1f,\"rev\":%.2f,"
        "\"manual\":%d,\"en\":%d,\"dir\":%d,\"duty\":%.1f,"
        "\"load\":%.1f,\"i\":%.1f,\"a\":%" PRIu64 ",\"b\":%" PRIu64 ","
        "\"af\":%.1f,\"bf\":%.1f,\"A\":%d,\"B\":%d,\"phase\":%u}\n",
        now / 1000000, omega * 60.0 / (2.0 * PI), deg,
        theta / (2.0 * PI), s->panel_manual ? 1 : 0,
        pwm_motor_en_eff(s) ? 1 : 0, pwm_motor_dir_eff(s) ? 1 : 0,
        duty, s->panel_load,
        (double) pwm_motor_isen_code(s) * 100.0 / 65535.0,
        s->a_rises, s->b_rises, af, bf,
        s->a_level ? 1 : 0, s->b_level ? 1 : 0,
        (unsigned int) (s->quarter & 3));
    qemu_chr_fe_write_all(&s->chr, (const uint8_t *) msg, strlen(msg));
}

static void pwm_motor_panel_tick(void *opaque)
{
    PwmMotorState *s = opaque;

    pwm_motor_panel_send(s);
    timer_mod(s->panel_timer,
              qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 100 * SCALE_MS);
}

static bool pwm_motor_qget_bool(const QDict *q, const char *key, bool def)
{
    QObject *o = qdict_get(q, key);
    int64_t i;

    if (!o) {
        return def;
    }
    if (qobject_type(o) == QTYPE_QBOOL) {
        return qdict_get_bool(q, key);
    }
    if (qobject_type(o) == QTYPE_QNUM && qnum_get_try_int(qobject_to(QNum, o),
                                                          &i)) {
        return i != 0;
    }
    return def;
}

static double pwm_motor_qclamp(const QDict *q, const char *key, double def)
{
    QNum *n = qobject_to(QNum, qdict_get(q, key));
    double v = n ? qnum_get_double(n) : def;

    return v < 0.0 ? 0.0 : (v > 100.0 ? 100.0 : v);
}

static void pwm_motor_handle_line(PwmMotorState *s, const char *line)
{
    g_autoptr(QDict) q = NULL;
    QObject *root;

    if (!strcmp(line, "\n") || !strcmp(line, "")) {
        return;
    }
    root = qobject_from_json(line, NULL);
    q = qobject_to(QDict, root);
    if (!q) {
        qobject_unref(root);
        return;
    }

    pwm_motor_measure_tick(s);
    s->panel_manual = pwm_motor_qget_bool(q, "manual", s->panel_manual);
    s->panel_en = pwm_motor_qget_bool(q, "en", s->panel_en);
    s->panel_dir = pwm_motor_qget_bool(q, "dir", s->panel_dir);
    s->panel_duty = pwm_motor_qclamp(q, "duty", s->panel_duty);
    s->panel_load = pwm_motor_qclamp(q, "load", s->panel_load);
    pwm_motor_reanchor(s);
}

static int pwm_motor_chr_can_read(void *opaque)
{
    return 1024;
}

static void pwm_motor_chr_read(void *opaque, const uint8_t *buf, int size)
{
    PwmMotorState *s = opaque;

    for (int i = 0; i < size; i++) {
        if (buf[i] == '\n') {
            pwm_motor_handle_line(s, s->rx->str);
            g_string_truncate(s->rx, 0);
        } else if (buf[i] != '\r' && s->rx->len < 4096) {
            g_string_append_c(s->rx, (char)buf[i]);
        }
    }
}

static void pwm_motor_chr_event(void *opaque, QEMUChrEvent event)
{
    PwmMotorState *s = opaque;

    switch (event) {
    case CHR_EVENT_OPENED:
        timer_mod(s->panel_timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 1);
        break;
    case CHR_EVENT_CLOSED:
        g_string_truncate(s->rx, 0);  /* no partial line for next client */
        timer_del(s->panel_timer);
        if (s->panel_manual) {
            pwm_motor_measure_tick(s);
            s->panel_manual = false;
            pwm_motor_reanchor(s);
        }
        break;
    default:
        break;
    }
}

static void pwm_motor_reset(DeviceState *dev)
{
    PwmMotorState *s = PWM_MOTOR(dev);

    pwm_motor_disarm(s);
    timer_del(s->isen_timer);
    s->isen_last = -1;
    s->anchor_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    s->omega0 = 0.0;
    s->theta0 = 0.0;
    s->quarter = 0;
    s->pwm_level = false;
    s->dir_level = false;
    s->en_level = false;
    s->omega_inf = pwm_motor_omega_inf(s);
    s->a_level = false;
    s->b_level = false;
    s->a_rises = 0;
    s->b_rises = 0;
    s->on_ns = 0;
    s->win_a = 0;
    s->win_b = 0;
    s->meas_ns = s->win_ns = s->anchor_ns;
    s->duty_avg = 0.0;
    s->duty_ns = s->anchor_ns;
    qemu_set_irq(s->tach[0], 0);
    qemu_set_irq(s->tach[1], 0);
    pwm_motor_arm(s);
    pwm_motor_update_isen(s);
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
    s->isen_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, pwm_motor_isen_tick,
                                 s);
    s->panel_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, pwm_motor_panel_tick,
                                  s);
    s->rx = g_string_new("");
    qemu_chr_fe_set_handlers(&s->chr, pwm_motor_chr_can_read,
                             pwm_motor_chr_read, pwm_motor_chr_event,
                             NULL, s, NULL, true);
    s->anchor_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    /*
     * This device is not plugged to a bus (which, as its reset parent,
     * would reset it): register a global reset, as vmcoreinfo does.
     */
    qemu_register_resettable(OBJECT(s));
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
    DEFINE_PROP_CHR("chardev", PwmMotorState, chr),
};

static int pwm_motor_post_load(void *opaque, int version_id)
{
    PwmMotorState *s = opaque;

    if (qemu_chr_fe_backend_connected(&s->chr)) {
        timer_mod(s->panel_timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 1);
    }
    pwm_motor_update_isen(s);
    return 0;
}

static const VMStateDescription vmstate_pwm_motor = {
    .name = "pwm-motor",
    .version_id = 2,
    .minimum_version_id = 2,
    .post_load = pwm_motor_post_load,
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
        VMSTATE_BOOL(panel_manual, PwmMotorState),
        VMSTATE_BOOL(panel_en, PwmMotorState),
        VMSTATE_BOOL(panel_dir, PwmMotorState),
        VMSTATE_DOUBLE(panel_duty, PwmMotorState),
        VMSTATE_DOUBLE(panel_load, PwmMotorState),
        VMSTATE_UINT64(a_rises, PwmMotorState),
        VMSTATE_UINT64(b_rises, PwmMotorState),
        VMSTATE_INT64(meas_ns, PwmMotorState),
        VMSTATE_INT64(win_ns, PwmMotorState),
        VMSTATE_INT64(on_ns, PwmMotorState),
        VMSTATE_UINT64(win_a, PwmMotorState),
        VMSTATE_UINT64(win_b, PwmMotorState),
        VMSTATE_DOUBLE(duty_avg, PwmMotorState),
        VMSTATE_INT64(duty_ns, PwmMotorState),
        VMSTATE_INT64(armed_ns, PwmMotorState),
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
    qdev_init_gpio_out_named(dev, s->isen, "isen", PWM_MOTOR_ISEN_LINES);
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
