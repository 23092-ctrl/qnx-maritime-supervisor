#include "supervisor.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define MS 1000000ull

void sv_default_config(SvConfig *cfg)
{
    cfg->captain_timeout_ns = 150 * MS;
    cfg->nav_timeout_ns = 500 * MS;
    cfg->recover_ns = 1000 * MS;
    cfg->max_thrust = 1.0f;
    cfg->degraded_thrust = 0.3f;
    cfg->slew_per_s = 2.0f;
    cfg->max_speed = 3.0f;
    cfg->stop_range = 4.0f;
    cfg->stop_time = 2.0f;
    cfg->fence_radius = 150.0f;
}

void sv_init(Supervisor *sv, const SvConfig *cfg)
{
    memset(sv, 0, sizeof *sv);
    sv->cfg = *cfg;
    sv->state = SV_DISARMED;
    sv->reasons = SV_R_DISARMED;
}

static int finite_in(float v, float lim)
{
    return isfinite(v) && fabsf(v) <= lim;
}

int sv_on_command(Supervisor *sv, const QmsCommand *m, uint64_t now_ns)
{
    /* 1.5: a slightly-too-large request is clamped later; anything wilder is a bug upstream. */
    if (!finite_in(m->left, 1.5f) || !finite_in(m->right, 1.5f) ||
        (sv->cmd_rx_ns && m->h.seq <= sv->cmd_seq)) {
        sv->rejected++;
        return 0;
    }
    if (!sv->cmd_rx_ns || now_ns - sv->cmd_rx_ns > sv->cfg.captain_timeout_ns)
        sv->flow_since_ns = now_ns;
    sv->req_left = m->left;
    sv->req_right = m->right;
    sv->cmd_seq = m->h.seq;
    sv->cmd_sent_ns = m->h.sent_ns;
    sv->cmd_rx_ns = now_ns;
    sv->accepted++;
    return 1;
}

int sv_on_telemetry(Supervisor *sv, const QmsTelemetry *m, uint64_t now_ns)
{
    if (!isfinite(m->x) || !isfinite(m->y) || !isfinite(m->heading) || !isfinite(m->speed) ||
        !isfinite(m->sonar_range) || (sv->nav_rx_ns && m->h.seq <= sv->nav_seq)) {
        sv->rejected++;
        return 0;
    }
    sv->nav = *m;
    sv->nav_seq = m->h.seq;
    sv->nav_rx_ns = now_ns;
    return 1;
}

void sv_arm(Supervisor *sv, uint64_t now_ns)
{
    if (sv->state == SV_DISARMED) {
        sv->state = SV_SAFE_STOP; /* becomes ARMED once the captain's commands are flowing */
        sv->flow_since_ns = now_ns;
    }
}

void sv_estop(Supervisor *sv)
{
    sv->state = SV_ESTOP;
    sv->out_left = sv->out_right = 0.0f;
}

void sv_reset(Supervisor *sv)
{
    if (sv->state == SV_ESTOP)
        sv->state = SV_DISARMED;
}

static float clampf(float v, float lim, uint32_t *reasons)
{
    if (v > lim) { *reasons |= SV_R_CLAMPED; return lim; }
    if (v < -lim) { *reasons |= SV_R_CLAMPED; return -lim; }
    return v;
}

/* Removes net forward thrust but keeps the turn: the boat may still turn or back away. */
static void no_forward(float *l, float *r)
{
    float mean = 0.5f * (*l + *r);
    if (mean > 0.0f) { *l -= mean; *r -= mean; }
}

/* Increases in |thrust| are rate-limited; reductions are immediate. */
static float slew(float out, float target, float step, uint32_t *reasons)
{
    if (out * target <= 0.0f)
        out = 0.0f;
    if (fabsf(target) <= fabsf(out))
        return target;
    float d = target - out;
    if (d > step) { *reasons |= SV_R_SLEW; return out + step; }
    if (d < -step) { *reasons |= SV_R_SLEW; return out - step; }
    return target;
}

static void stop(Supervisor *sv)
{
    sv->out_left = sv->out_right = 0.0f;
}

void sv_tick(Supervisor *sv, uint64_t now_ns)
{
    const SvConfig *c = &sv->cfg;
    float dt = sv->last_tick_ns ? (float)(now_ns - sv->last_tick_ns) * 1e-9f : 0.0f;
    sv->last_tick_ns = now_ns;
    uint32_t why = 0;

    if (sv->state == SV_ESTOP) { sv->reasons = SV_R_ESTOP; stop(sv); return; }
    if (sv->state == SV_DISARMED) { sv->reasons = SV_R_DISARMED; stop(sv); return; }

    /* Captain deadline: motors off at once, no slew. */
    uint64_t deadline = sv->cmd_rx_ns + c->captain_timeout_ns;
    if (!sv->cmd_rx_ns || now_ns > deadline) {
        if (sv->state != SV_SAFE_STOP && sv->cmd_rx_ns)
            sv->detect_latency_ns = (uint32_t)(now_ns - deadline);
        sv->state = SV_SAFE_STOP;
        sv->reasons = SV_R_CAPTAIN_LOST;
        stop(sv);
        return;
    }
    if (sv->state == SV_SAFE_STOP && now_ns - sv->flow_since_ns < c->recover_ns) {
        sv->reasons = SV_R_CAPTAIN_LOST;
        stop(sv);
        return;
    }

    int nav_ok = sv->nav_rx_ns && now_ns - sv->nav_rx_ns <= c->nav_timeout_ns;
    if (!nav_ok) why |= SV_R_NAV_STALE;
    else if (!sv->nav.gps_fix) why |= SV_R_NO_GPS_FIX;
    sv->state = why ? SV_DEGRADED : SV_ARMED;
    float lim = why ? c->degraded_thrust : c->max_thrust;

    float l = clampf(sv->req_left, lim, &why);
    float r = clampf(sv->req_right, lim, &why);

    int block = 0; /* forward thrust forbidden this tick */
    if (nav_ok) {
        const QmsTelemetry *n = &sv->nav;
        /* The boat coasts after thrust is cut, so the stop distance grows with speed. */
        float clearance = c->stop_range + c->stop_time * fmaxf(n->speed, 0.0f);
        if (n->sonar_range >= 0.0f && n->sonar_range < clearance) {
            why |= SV_R_OBSTACLE;
            block = 1;
        }
        if (n->speed > c->max_speed) {
            why |= SV_R_OVERSPEED;
            block = 1;
        }
        float dist = sqrtf(n->x * n->x + n->y * n->y);
        /* Outside the fence, forward thrust only while pointing back towards the origin. */
        if (n->gps_fix && dist > c->fence_radius &&
            cosf(n->heading) * -n->x + sinf(n->heading) * -n->y <= 0.0f) {
            why |= SV_R_GEOFENCE;
            block = 1;
        }
    }
    if (block)
        no_forward(&l, &r);

    float step = c->slew_per_s * dt;
    sv->out_left = slew(sv->out_left, l, step, &why);
    sv->out_right = slew(sv->out_right, r, step, &why);
    /* A motor reversing for a turn is rate-limited; the other must not push forward meanwhile. */
    if (block)
        no_forward(&sv->out_left, &sv->out_right);
    sv->reasons = why;
}

const char *sv_state_name(uint8_t state)
{
    static const char *names[] = {"DISARMED", "ARMED", "DEGRADED", "SAFE_STOP", "ESTOP"};
    return state <= SV_ESTOP ? names[state] : "?";
}

int sv_reason_text(uint32_t reasons, char *buf, int len)
{
    static const char *names[] = {"captain-lost", "nav-stale", "no-gps-fix", "obstacle",
                                  "overspeed", "geofence", "clamped", "slew", "estop", "disarmed"};
    int n = 0;
    buf[0] = '\0';
    for (unsigned i = 0; i < sizeof names / sizeof *names; i++) {
        if (!(reasons & (1u << i)))
            continue;
        int w = snprintf(buf + n, (size_t)(len - n), "%s%s", n ? "," : "", names[i]);
        if (w < 0 || w >= len - n)
            break;
        n += w;
    }
    if (!n)
        n = snprintf(buf, (size_t)len, "-");
    return n;
}
