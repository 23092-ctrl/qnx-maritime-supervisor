/*
 * Safety core: decides, every control tick, which thrust reaches the motors.
 *
 * Pure C99, no I/O, no allocation, no clock reads: the platform layer (QNX or POSIX) passes
 * the time in. The same code runs on QNX and in the Linux unit tests.
 */
#ifndef QMS_SUPERVISOR_H
#define QMS_SUPERVISOR_H

#include <stdint.h>
#include "protocol.h"

enum sv_state {
    SV_DISARMED = 0,  /* motors off until an operator arms */
    SV_ARMED = 1,     /* captain commands pass, within limits */
    SV_DEGRADED = 2,  /* commands pass, but thrust is capped */
    SV_SAFE_STOP = 3, /* captain lost: motors off, recovers when commands resume */
    SV_ESTOP = 4,     /* emergency stop: latched until an operator resets */
};

enum sv_reason {
    SV_R_CAPTAIN_LOST = 1u << 0,  /* no command within captain_timeout */
    SV_R_NAV_STALE = 1u << 1,     /* no telemetry within nav_timeout */
    SV_R_NO_GPS_FIX = 1u << 2,
    SV_R_OBSTACLE = 1u << 3,      /* sonar echo inside stop range: no forward thrust */
    SV_R_OVERSPEED = 1u << 4,
    SV_R_GEOFENCE = 1u << 5,      /* outside the operating area: may only head back */
    SV_R_CLAMPED = 1u << 6,       /* command beyond limits was clamped */
    SV_R_SLEW = 1u << 7,          /* thrust change rate-limited */
    SV_R_ESTOP = 1u << 8,
    SV_R_DISARMED = 1u << 9,
};

typedef struct {
    uint64_t captain_timeout_ns;
    uint64_t nav_timeout_ns;
    uint64_t recover_ns;        /* commands must flow this long to leave SAFE_STOP */
    float max_thrust;           /* |thrust| limit while ARMED */
    float degraded_thrust;      /* |thrust| limit while DEGRADED */
    float slew_per_s;           /* max thrust change per second */
    float max_speed;            /* m/s */
    float stop_range;           /* m: minimum clearance ahead */
    float stop_time;            /* s: plus this many seconds of travel at the current speed */
    float fence_radius;         /* m around the origin */
} SvConfig;

typedef struct {
    SvConfig cfg;
    uint8_t state;
    uint32_t reasons;

    /* latest inputs */
    float req_left, req_right;
    uint32_t cmd_seq;
    uint64_t cmd_sent_ns;
    uint64_t cmd_rx_ns;       /* 0 = never */
    uint64_t flow_since_ns;   /* start of the current uninterrupted command flow */
    QmsTelemetry nav;
    uint32_t nav_seq;
    uint64_t nav_rx_ns;

    /* output */
    float out_left, out_right;
    uint64_t last_tick_ns;

    /* statistics */
    uint32_t accepted, rejected;
    uint32_t detect_latency_ns;
} Supervisor;

void sv_default_config(SvConfig *cfg);
void sv_init(Supervisor *sv, const SvConfig *cfg);

/* Inputs. Return 1 if accepted, 0 if rejected (bad values, stale or replayed sequence). */
int sv_on_command(Supervisor *sv, const QmsCommand *m, uint64_t now_ns);
int sv_on_telemetry(Supervisor *sv, const QmsTelemetry *m, uint64_t now_ns);

/* Operator actions (resource manager or console). */
void sv_arm(Supervisor *sv, uint64_t now_ns);
void sv_estop(Supervisor *sv);
void sv_reset(Supervisor *sv); /* clears ESTOP into DISARMED */

/* One control tick: evaluates every deadline and rule, updates out_left/out_right. */
void sv_tick(Supervisor *sv, uint64_t now_ns);

const char *sv_state_name(uint8_t state);
/* Writes "captain-lost,obstacle" style text; returns its length. */
int sv_reason_text(uint32_t reasons, char *buf, int len);

#endif
