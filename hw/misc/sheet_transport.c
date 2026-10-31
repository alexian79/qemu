/*
 * Sheet transport plant model for machine co-simulation.
 *
 * A sheet of media travels along a 1D arc-length path of
 * length-mm millimetres. Five rollers sit at s = k * L / 6; rollers
 * 1-2 belong to drive domain 0 and rollers 3-5 to domain 1. Each
 * domain takes three guest inputs -- a PWM line (its level average is
 * the duty), a direction line and an enable line -- exactly like the
 * PWM motor plant: duty is measured with an exponential average so a
 * static line reads as 0 % or 100 % and a square wave reads as its
 * duty. The panel interlock (pen) ANDs with the guest enable.
 *
 * The sheet is a segment of sheet-len-mm millimetres tracked by its
 * front edge. Force balance per unit mass: every nip pinching the
 * sheet drags it toward that nip's surface speed through a finite
 * traction cap (traction-mm-s2); demand past the cap is slip. A
 * stopped nip is a shorted motor: regen-like drag toward zero
 * (tau-brake-us, brake-mm-s2) that also stiction-holds the media
 * below hold-mm-s. A live nip and a stopped nip pinching at once
 * decelerate the sheet while slip grows at both nips (jam), so the
 * guest must hand domains off while both still grip. A feeder assist
 * carries the presented sheet to the first nip; with no nip under it
 * the sheet coasts against friction.
 *
 * Four through-beam progress sensors report a GPIO level per sensor:
 * active-high sensors read 1 while the sheet blocks the beam,
 * active-low ones read 0. A JSON panel chardev streams telemetry and
 * accepts present/enable/stop/reset commands (see PROTOCOL.md in the
 * printer-transport project).
 *
 * Copyright (c) 2026
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/error-report.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "qemu/main-loop.h"
#include "chardev/char-fe.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "migration/vmstate.h"
#include "migration/qemu-file-types.h"
#include "qapi/error.h"
#include "qobject/qdict.h"
#include "qobject/qjson.h"
#include "qobject/qnum.h"
#include "qobject/qstring.h"
#include "hw/misc/sheet-transport.h"

#include <math.h>

#define ST_ROLLER_S(s, k) ((double) (s)->length_mm * (k + 1) / 6.0)
#define ST_WIN_HALF   3.0     /* sensor beam half width, mm */
#define ST_CONTACT_HALF 10.0  /* roller nip half width, mm */
#define ST_TAU_DUTY   0.005   /* pwm level average, s */
#define ST_FEED_TAU   0.05    /* feeder assist spin-up, s */

static double st_sensor_s(const SheetTransportState *s, int i)
{
    switch (i) {
    case 0:  return 8.0;
    case 1:  return s->length_mm / 3.0;
    case 2:  return 2.0 * s->length_mm / 3.0;
    default: return (double) s->length_mm - 8.0;
    }
}

static int st_domain_of(int roller)
{
    return roller < 2 ? 0 : 1;
}

static double st_surface(const SheetTransportState *s, int roller)
{
    return s->d[st_domain_of(roller)].w * s->roller_r_mm;
}

static bool st_live(const SheetTransportState *s, int dom)
{
    const SheetDomain *d = &s->d[dom];

    if (!s->pen) {
        return false;
    }
    return d->manual || (d->en_level && d->duty_avg > 1e-3);
}

static double st_w_target(const SheetTransportState *s, int dom)
{
    const SheetDomain *d = &s->d[dom];

    if (!s->pen) {
        return 0.0;
    }
    if (d->manual) {
        return d->p_dir * d->p_duty * s->omega_max;
    }
    if (!d->en_level || d->duty_avg <= 1e-3) {
        return 0.0;
    }
    return (d->dir_level ? 1.0 : -1.0) * d->duty_avg * s->omega_max;
}

/* exponential pwm-level averaging; call before reading duty_avg */
static void st_duty_update(SheetTransportState *s, int64_t now_ns)
{
    double dt = (double) (now_ns - s->duty_ns) / 1e9;
    double a;

    if (dt <= 0.0) {
        return;
    }
    a = 1.0 - exp(-dt / ST_TAU_DUTY);
    for (int i = 0; i < 2; i++) {
        s->d[i].duty_avg += ((s->d[i].pwm_level ? 1.0 : 0.0) -
                             s->d[i].duty_avg) * a;
    }
    s->duty_ns = now_ns;
}

static bool st_roller_contact(const SheetTransportState *s, int roller)
{
    double sb = s->s - s->sheet_len_mm;

    return ST_ROLLER_S(s, roller) + ST_CONTACT_HALF > sb &&
           ST_ROLLER_S(s, roller) - ST_CONTACT_HALF < s->s;
}

/* does any roller of this domain pinch the sheet? */
static bool st_domain_contact(const SheetTransportState *s, int dom)
{
    for (int k = 0; k < SHEET_ROLLERS; k++) {
        if (st_domain_of(k) == dom && st_roller_contact(s, k)) {
            return true;
        }
    }
    return false;
}

static double st_clamp(double x, double lim)
{
    return x > lim ? lim : (x < -lim ? -lim : x);
}

/*
 * Surface speed a nip presents to the sheet: the motor surface while the
 * domain is live, else zero -- a stopped PWM driver shorts the windings,
 * so the roller acts as a speed-proportional brake the sheet must drag.
 */
static double st_nip_u(const SheetTransportState *s, int dom)
{
    return st_live(s, dom) ? s->d[dom].w * s->roller_r_mm : 0.0;
}

static void st_emit_sensors(SheetTransportState *s)
{
    uint32_t blocked = 0;

    if (s->present) {
        for (int i = 0; i < SHEET_SENSORS; i++) {
            double se = st_sensor_s(s, i);

            if (s->s > se - ST_WIN_HALF &&
                s->s - s->sheet_len_mm < se + ST_WIN_HALF) {
                blocked |= 1u << i;
            }
        }
    }
    if (blocked == s->blocked) {
        return;
    }
    s->blocked = blocked;
    for (int i = 0; i < SHEET_SENSORS; i++) {
        bool b = blocked & (1u << i);
        uint32_t lvl = s->sensor_ah[i] ? b : !b;

        if (((s->lvl >> i) & 1u) != lvl) {
            s->lvl = (s->lvl & ~(1u << i)) | (lvl << i);
            qemu_set_irq(s->sense[i], (int) lvl);
        }
    }
}

static bool st_active(const SheetTransportState *s)
{
    if (s->present) {
        return true;
    }
    for (int i = 0; i < 2; i++) {
        if (fabs(s->d[i].w) > 1e-3 || st_live(s, i)) {
            return true;
        }
    }
    return false;
}

static void st_wake(SheetTransportState *s)
{
    if (st_active(s) && !timer_pending(s->timer)) {
        timer_mod(s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                  SCALE_MS);
    }
}

/*
 * Sheet force balance, per unit mass (mm/s^2). Every nip pinching the
 * sheet drags it toward that nip's surface speed through a finite
 * traction limit (grip force / mass): demand beyond the limit means the
 * nip slips. A live nip pulls toward the motor surface; a stopped nip
 * brakes toward zero with regen-like drag. When a live and a stopped nip
 * pinch at once the sheet decelerates while slip grows at both nips --
 * exactly the signature the jam detection reports. Stopped nips hold the
 * media below a stiction speed.
 */
static void st_step(SheetTransportState *s, double dt)
{
    bool livec = false;
    bool deadc = false;
    double a = 0.0;

    for (int i = 0; i < 2; i++) {
        double tgt = st_w_target(s, i);

        s->d[i].w += (tgt - s->d[i].w) *
                     (1.0 - exp(-dt / (s->tau_motor_us / 1e6)));
    }
    if (!s->present) {
        return;
    }
    for (int i = 0; i < 2; i++) {
        double f;

        if (!st_domain_contact(s, i)) {
            continue;
        }
        if (st_live(s, i)) {
            livec = true;
            f = (st_nip_u(s, i) - s->v) / (s->tau_grip_us / 1e6);
            a += st_clamp(f, (double) s->traction_mms2);
        } else {
            deadc = true;
            f = -s->v / (s->tau_brake_us / 1e6);
            a += st_clamp(f, (double) s->brake_mms2);
        }
    }
    if (livec || deadc) {
        s->v += a * dt;
        if (!livec && fabs(s->v) < (double) s->hold_mm_s) {
            s->v = 0.0;   /* stopped nips clamp the media: no creep */
        }
    } else if (s->s < ST_ROLLER_S(s, 0) - ST_CONTACT_HALF) {
        /* feeder assist up to the first nip */
        s->v += st_clamp((s->feed_mm_s - s->v) / ST_FEED_TAU, 4000.0) * dt;
    } else {
        s->v *= exp(-dt / (s->tau_coast_us / 1e6));
        if (fabs(s->v) < 2.0) {
            s->v = 0.0;
        }
    }
    s->s += s->v * dt;
    if (s->s < -(double) s->sheet_len_mm) {
        s->s = -(double) s->sheet_len_mm;
    }
    if (s->s - s->sheet_len_mm > st_sensor_s(s, 3) + ST_WIN_HALF) {
        s->present = false;   /* tail cleared the exit sensor: gone */
    }
}

static void st_tick(void *opaque)
{
    SheetTransportState *s = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    st_duty_update(s, now);
    st_step(s, 0.001);
    st_emit_sensors(s);
    if (st_active(s)) {
        timer_mod(s->timer, now + SCALE_MS);
    }
}

static void st_input_pwm(void *opaque, int n, int level)
{
    SheetTransportState *s = opaque;

    st_duty_update(s, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
    s->d[n].pwm_level = level != 0;
    st_wake(s);
}

static void st_input_dir(void *opaque, int n, int level)
{
    SheetTransportState *s = opaque;

    s->d[n].dir_level = level != 0;
    st_wake(s);
}

static void st_input_en(void *opaque, int n, int level)
{
    SheetTransportState *s = opaque;

    s->d[n].en_level = level != 0;
    st_wake(s);
}

/* ---------------- panel --------------------------------------------- */

static const char *st_state_str(const SheetTransportState *s)
{
    if (!s->present) {
        return "IDLE";
    }
    if (s->s - s->sheet_len_mm < 0.0) {
        return "FEED";
    }
    if (s->s <= st_sensor_s(s, 3) + ST_WIN_HALF) {
        return "RUN";
    }
    return "EXIT";
}

static void st_send_cfg(SheetTransportState *s)
{
    GString *g = g_string_new("{\"type\":\"cfg\"");

    g_string_append_printf(g, ",\"L\":%" PRIu32 ",\"sheetLen\":%" PRIu32
                         ",\"rollerR\":%" PRIu32,
                         s->length_mm, s->sheet_len_mm, s->roller_r_mm);
    g_string_append(g, ",\"rollers\":{\"s\":[");
    for (int k = 0; k < SHEET_ROLLERS; k++) {
        g_string_append_printf(g, "%s%.1f", k ? "," : "",
                               ST_ROLLER_S(s, k));
    }
    g_string_append(g, "],\"domain\":[0,0,1,1,1]},\"sensors\":[");
    for (int i = 0; i < SHEET_SENSORS; i++) {
        static const char *nm[SHEET_SENSORS] = { "IN", "S1", "S2", "EXIT" };

        g_string_append_printf(g, "%s{\"s\":%.1f,\"name\":\"%s\","
                               "\"activeHigh\":%s}", i ? "," : "",
                               st_sensor_s(s, i), nm[i],
                               s->sensor_ah[i] ? "true" : "false");
    }
    g_string_append(g, "]}\n");
    qemu_chr_fe_write_all(&s->chr, (const uint8_t *) g->str, g->len);
    g_string_free(g, TRUE);
}

static void st_send_tel(SheetTransportState *s)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    bool cont[2];
    double slip[2];
    double smax = 0.0;
    int livec = 0;
    int deadc = 0;
    GString *g;

    st_duty_update(s, now);
    for (int i = 0; i < 2; i++) {
        cont[i] = s->present && st_domain_contact(s, i);
        slip[i] = cont[i] ? st_nip_u(s, i) - s->v : 0.0;
        if (cont[i]) {
            if (fabs(slip[i]) > smax) {
                smax = fabs(slip[i]);
            }
            if (st_live(s, i)) {
                livec++;
            } else {
                deadc++;
            }
        }
    }
    g = g_string_new("{\"type\":\"tel\"");
    g_string_append_printf(g, ",\"t\":%" PRId64, now - s->start_ns);
    g_string_append_printf(g, ",\"sheet\":{\"present\":%d,\"s\":%.1f,"
                           "\"v\":%.1f,\"slip\":%.1f,\"jam\":%d,\"hold\":%d}",
                           s->present ? 1 : 0, s->s, s->v, smax,
                           livec && deadc && smax > 60.0 ? 1 : 0,
                           s->present && !livec && deadc &&
                           fabs(s->v) < (double) s->hold_mm_s ? 1 : 0);
    g_string_append(g, ",\"rollers\":[");
    for (int k = 0; k < SHEET_ROLLERS; k++) {
        g_string_append_printf(g, "%s{\"w\":%.2f,\"surface\":%.1f}",
                               k ? "," : "",
                               s->d[st_domain_of(k)].w, st_surface(s, k));
    }
    g_string_append(g, "],\"m\":[");
    for (int i = 0; i < 2; i++) {
        const SheetDomain *d = &s->d[i];
        bool live = st_live(s, i);
        double duty = d->manual ? d->p_duty : d->duty_avg;
        bool dir = d->manual ? (d->p_dir > 0) : d->dir_level;

        g_string_append_printf(g, "%s{\"en\":%d,\"dir\":%d,\"duty\":%.3f,"
                               "\"rpm\":%.0f,\"w\":%.2f,\"surface\":%.1f,"
                               "\"contact\":%d,\"slip\":%.1f}",
                               i ? "," : "", live ? 1 : 0, dir ? 1 : -1,
                               duty, d->w * 60.0 / (2.0 * M_PI), d->w,
                               d->w * s->roller_r_mm, cont[i] ? 1 : 0,
                               slip[i]);
    }
    g_string_append(g, "],\"blocked\":[");
    for (int i = 0; i < SHEET_SENSORS; i++) {
        g_string_append_printf(g, "%s%d", i ? "," : "",
                               (int) ((s->blocked >> i) & 1u));
    }
    g_string_append(g, "],\"lvl\":[");
    for (int i = 0; i < SHEET_SENSORS; i++) {
        g_string_append_printf(g, "%s%d", i ? "," : "",
                               (int) ((s->lvl >> i) & 1u));
    }
    g_string_append_printf(g, "],\"pen\":%d,\"state\":\"%s\"}\n",
                           s->pen ? 1 : 0, st_state_str(s));
    qemu_chr_fe_write_all(&s->chr, (const uint8_t *) g->str, g->len);
    g_string_free(g, TRUE);
}

static void st_panel_tick(void *opaque)
{
    SheetTransportState *s = opaque;

    st_send_tel(s);
    timer_mod(s->panel_timer,
              qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 20 * SCALE_MS);
}

static bool st_qbool(const QDict *q, const char *key, bool def)
{
    QObject *o = qdict_get(q, key);

    if (!o) {
        return def;
    }
    if (qobject_type(o) == QTYPE_QBOOL) {
        return qdict_get_bool(q, key);
    }
    {
        int64_t iv;

        if (qobject_type(o) == QTYPE_QNUM && qnum_get_try_int(qobject_to(QNum, o), &iv)) {
            return iv != 0;
        }
    }
    return def;
}

static double st_qnum(const QDict *q, const char *key, double def)
{
    QNum *n = qobject_to(QNum, qdict_get(q, key));

    return n ? qnum_get_double(n) : def;
}

static void st_handle_line(SheetTransportState *s, const char *line)
{
    QObject *root;
    QDict *q;
    const QString *qs;

    if (*line == '\0') {
        return;
    }
    root = qobject_from_json(line, NULL);
    q = qobject_to(QDict, root);
    if (!q) {
        qobject_unref(root);
        return;
    }
    qs = qobject_to(QString, qdict_get(q, "cmd"));
    if (qs) {
        const char *cmd = qstring_get_str(qs);

        if (!strcmp(cmd, "present") && !s->present) {
            s->present = true;
            s->s = 0.0;
            s->v = 0.0;
        } else if (!strcmp(cmd, "en")) {
            s->pen = st_qbool(q, "on", true);
        } else if (!strcmp(cmd, "stop")) {
            s->pen = false;
            for (int i = 0; i < 2; i++) {
                s->d[i].manual = false;
            }
        } else if (!strcmp(cmd, "reset")) {
            s->present = false;
            s->s = 0.0;
            s->v = 0.0;
            for (int i = 0; i < 2; i++) {
                s->d[i].manual = false;
                s->d[i].p_duty = 0.0;
            }
        } else if (!strcmp(cmd, "duty")) {
            int m = (int) st_qnum(q, "m", 0);

            if (m >= 0 && m < 2) {
                s->d[m].manual = true;
                s->d[m].p_duty = st_qnum(q, "v", 0.0);
                if (s->d[m].p_duty < 0.0) {
                    s->d[m].p_duty = 0.0;
                } else if (s->d[m].p_duty > 1.0) {
                    s->d[m].p_duty = 1.0;
                }
            }
        } else if (!strcmp(cmd, "dir")) {
            int m = (int) st_qnum(q, "m", 0);

            if (m >= 0 && m < 2) {
                s->d[m].manual = true;
                s->d[m].p_dir = st_qnum(q, "d", 1) < 0 ? -1.0 : 1.0;
            }
        }
    }
    qobject_unref(root);
    st_emit_sensors(s);
    st_wake(s);
}

static int st_chr_can_read(void *opaque)
{
    return 1024;
}

static void st_chr_read(void *opaque, const uint8_t *buf, int size)
{
    SheetTransportState *s = opaque;
    for (int i = 0; i < size; i++) {
        if (buf[i] == '\n') {
            st_handle_line(s, s->rx->str);
            g_string_truncate(s->rx, 0);
        } else if (buf[i] != '\r' && s->rx->len < 4096) {
            g_string_append_c(s->rx, (char) buf[i]);
        }
    }
}

static void st_chr_event(void *opaque, QEMUChrEvent event)
{
    SheetTransportState *s = opaque;

    switch (event) {
    case CHR_EVENT_OPENED:
        st_send_cfg(s);
        st_send_tel(s);
        timer_mod(s->panel_timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 20 * SCALE_MS);
        break;
    case CHR_EVENT_CLOSED:
        timer_del(s->panel_timer);
        /* a dropped panel gives up any raw drive it commanded */
        for (int i = 0; i < 2; i++) {
            s->d[i].manual = false;
        }
        st_wake(s);
        break;
    default:
        break;
    }
}

/* ---------------- device plumbing ------------------------------------ */

static void st_reset(DeviceState *dev)
{
    SheetTransportState *s = SHEET_TRANSPORT(dev);

    s->present = false;
    s->s = 0.0;
    s->v = 0.0;
    s->pen = true;
    s->blocked = 0;
    s->lvl = 0;
    s->start_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    s->duty_ns = s->start_ns;
    for (int i = 0; i < 2; i++) {
        s->d[i] = (SheetDomain){ .dir_level = true };
    }
    timer_del(s->timer);
    for (int i = 0; i < SHEET_SENSORS; i++) {
        uint32_t lvl = s->sensor_ah[i] ? 0u : 1u;

        s->lvl = (s->lvl & ~(1u << i)) | (lvl << i);
        qemu_set_irq(s->sense[i], (int) lvl);
    }
}

static void st_realize(DeviceState *dev, Error **errp)
{
    SheetTransportState *s = SHEET_TRANSPORT(dev);

    if (s->length_mm < 3 * s->sheet_len_mm) {
        error_setg(errp, "sheet must fit between sensors (need "
                   "length-mm >= 3 * sheet-len-mm)");
        return;
    }
    s->omega_max = s->omega_max_milli / 1000.0;
    s->feed_mm_s = s->feed_mm_s_milli / 1000.0;
    if (s->omega_max <= 0 || s->feed_mm_s <= 0) {
        error_setg(errp, "omega-max-milli and feed-mm-s-milli must be > 0");
        return;
    }
    s->rx = g_string_new("");
    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, st_tick, s);
    s->panel_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, st_panel_tick, s);
    qemu_chr_fe_set_handlers(&s->chr, st_chr_can_read, st_chr_read,
                             st_chr_event, NULL, s, NULL, true);
}

static int st_post_load(void *opaque, int version_id)
{
    SheetTransportState *s = opaque;

    if (qemu_chr_fe_backend_connected(&s->chr)) {
        timer_mod(s->panel_timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 1);
    }
    st_emit_sensors(s);
    st_wake(s);
    return 0;
}

static int put_st_double(QEMUFile *f, void *pv, size_t size,
                         const VMStateField *field, JSONWriter *vmdesc)
{
    const double *v = pv;
    uint64_t bits;

    memcpy(&bits, v, sizeof bits);
    qemu_put_be64(f, bits);
    return 0;
}

static int get_st_double(QEMUFile *f, void *pv, size_t size,
                         const VMStateField *field)
{
    double *v = pv;
    uint64_t bits = qemu_get_be64(f);

    memcpy(v, &bits, sizeof bits);
    return 0;
}

static const VMStateInfo vmstate_info_st_double = {
    .name = "sheet-transport-double",
    .get  = get_st_double,
    .put  = put_st_double,
};

#define VMSTATE_ST_DOUBLE(_field, _state) \
    VMSTATE_SINGLE(_field, _state, 0, vmstate_info_st_double, double)

#define VMSTATE_ST_DOMAIN(_i)                                          \
    VMSTATE_BOOL(d[_i].en_level, SheetTransportState),                 \
    VMSTATE_BOOL(d[_i].dir_level, SheetTransportState),                \
    VMSTATE_BOOL(d[_i].pwm_level, SheetTransportState),                \
    VMSTATE_ST_DOUBLE(d[_i].duty_avg, SheetTransportState),            \
    VMSTATE_ST_DOUBLE(d[_i].w, SheetTransportState),                   \
    VMSTATE_BOOL(d[_i].manual, SheetTransportState),                   \
    VMSTATE_ST_DOUBLE(d[_i].p_duty, SheetTransportState),              \
    VMSTATE_ST_DOUBLE(d[_i].p_dir, SheetTransportState)

static const VMStateDescription vmstate_sheet_transport = {
    .name = "sheet-transport",
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = st_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_BOOL(present, SheetTransportState),
        VMSTATE_ST_DOUBLE(s, SheetTransportState),
        VMSTATE_ST_DOUBLE(v, SheetTransportState),
        VMSTATE_ST_DOMAIN(0),
        VMSTATE_ST_DOMAIN(1),
        VMSTATE_INT64(duty_ns, SheetTransportState),
        VMSTATE_BOOL(pen, SheetTransportState),
        VMSTATE_UINT32(blocked, SheetTransportState),
        VMSTATE_UINT32(lvl, SheetTransportState),
        VMSTATE_INT64(start_ns, SheetTransportState),
        VMSTATE_TIMER_PTR(timer, SheetTransportState),
        VMSTATE_END_OF_LIST()
    }
};

static const Property sheet_transport_properties[] = {
    DEFINE_PROP_UINT32("length-mm", SheetTransportState, length_mm, 300),
    DEFINE_PROP_UINT32("sheet-len-mm", SheetTransportState, sheet_len_mm,
                       90),
    DEFINE_PROP_UINT32("roller-r-mm", SheetTransportState, roller_r_mm, 12),
    DEFINE_PROP_UINT32("tau-motor-us", SheetTransportState, tau_motor_us,
                       40000),
    DEFINE_PROP_UINT32("tau-grip-us", SheetTransportState, tau_grip_us,
                       15000),
    DEFINE_PROP_UINT32("tau-coast-us", SheetTransportState, tau_coast_us,
                       120000),
    DEFINE_PROP_UINT32("tau-brake-us", SheetTransportState, tau_brake_us,
                       25000),
    DEFINE_PROP_UINT32("traction-mm-s2", SheetTransportState, traction_mms2,
                       12000),
    DEFINE_PROP_UINT32("brake-mm-s2", SheetTransportState, brake_mms2,
                       15000),
    DEFINE_PROP_UINT32("hold-mm-s", SheetTransportState, hold_mm_s, 10),
    DEFINE_PROP_UINT32("omega-max-milli", SheetTransportState,
                       omega_max_milli, 100000),
    DEFINE_PROP_UINT32("feed-mm-s-milli", SheetTransportState,
                       feed_mm_s_milli, 130000),
    DEFINE_PROP_BOOL("sensor0-active-high", SheetTransportState,
                     sensor_ah[0], true),
    DEFINE_PROP_BOOL("sensor1-active-high", SheetTransportState,
                     sensor_ah[1], true),
    DEFINE_PROP_BOOL("sensor2-active-high", SheetTransportState,
                     sensor_ah[2], true),
    DEFINE_PROP_BOOL("sensor3-active-high", SheetTransportState,
                     sensor_ah[3], false),
    DEFINE_PROP_CHR("chardev", SheetTransportState, chr),
};

static void sheet_transport_init(Object *obj)
{
    DeviceState *dev = DEVICE(obj);
    SheetTransportState *s = SHEET_TRANSPORT(dev);

    qdev_init_gpio_in_named(dev, st_input_pwm, "pwm", 2);
    qdev_init_gpio_in_named(dev, st_input_dir, "dir", 2);
    qdev_init_gpio_in_named(dev, st_input_en, "en", 2);
    qdev_init_gpio_out_named(dev, s->sense, "sense", SHEET_SENSORS);
}

static void sheet_transport_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = st_realize;
    device_class_set_props(dc, sheet_transport_properties);
    dc->vmsd = &vmstate_sheet_transport;
    device_class_set_legacy_reset(dc, st_reset);
}

static const TypeInfo sheet_transport_types[] = {
    {
        .name          = TYPE_SHEET_TRANSPORT,
        .parent        = TYPE_DEVICE,
        .instance_size = sizeof(SheetTransportState),
        .instance_init = sheet_transport_init,
        .class_init    = sheet_transport_class_init,
    },
};

DEFINE_TYPES(sheet_transport_types)
