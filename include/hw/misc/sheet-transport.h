/*
 * Sheet transport plant model: two driven roller domains moving a
 * 1D sheet along an arc-length path, with four through-beam progress
 * sensors and a JSON panel socket.
 *
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_SHEET_TRANSPORT_H
#define HW_MISC_SHEET_TRANSPORT_H
#include "chardev/char-fe.h"
#include "hw/core/qdev.h"

#define TYPE_SHEET_TRANSPORT "sheet-transport"
OBJECT_DECLARE_SIMPLE_TYPE(SheetTransportState, SHEET_TRANSPORT)

#define SHEET_ROLLERS 5
#define SHEET_SENSORS 4

typedef struct SheetDomain {
    bool en_level;
    bool dir_level;
    bool pwm_level;
    double duty_avg;
    double w;           /* roller angular speed, rad/s */
    bool manual;        /* panel raw duty/dir override */
    double p_duty;
    double p_dir;
} SheetDomain;

struct SheetTransportState {
    DeviceState parent_obj;

    /* geometry / tuning */
    uint32_t length_mm;
    uint32_t sheet_len_mm;
    uint32_t roller_r_mm;
    uint32_t omega_max_milli; /* prop, rad/s * 1000 */
    uint32_t feed_mm_s_milli; /* prop, mm/s * 1000 */
    double omega_max;       /* rad/s at duty 1 */
    double feed_mm_s;
    uint32_t tau_motor_us;
    uint32_t tau_grip_us;
    uint32_t tau_coast_us;
    uint32_t tau_brake_us;      /* stopped-nip regen drag time const */
    uint32_t traction_mms2;     /* live nip accel cap (grip force limit) */
    uint32_t brake_mms2;        /* dead nip brake accel cap */
    uint32_t hold_mm_s;         /* stiction: stopped nips hold below this */
    bool sensor_ah[SHEET_SENSORS];

    /* sheet */
    bool present;
    double s;               /* front edge arc length, mm */
    double v;               /* mm/s */

    SheetDomain d[2];
    int64_t duty_ns;
    bool pen;               /* panel enable interlock */

    uint32_t blocked;       /* sensor bits */
    uint32_t lvl;           /* emitted GPIO levels */

    int64_t start_ns;

    CharFrontend chr;
    GString *rx;
    QEMUTimer *timer;       /* 1 ms physics heartbeat */
    QEMUTimer *panel_timer; /* 20 ms telemetry */

    qemu_irq sense[SHEET_SENSORS];
};

#endif /* HW_MISC_SHEET_TRANSPORT_H */
