/* Unit tests for the safety core. Build and run: cmake -B build && cmake --build build && ctest --test-dir build */
#include "supervisor.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define MS 1000000ull
static int failures;

#define CHECK(cond) do { if (!(cond)) { printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); failures++; } } while (0)
#define NEAR(a, b) (fabsf((a) - (b)) < 1e-4f)

static uint32_t seq = 1;

static void cmd(Supervisor *sv, float l, float r, uint64_t t)
{
    QmsCommand m = {{QMS_MAGIC, QMS_COMMAND, {0}, seq++, t}, l, r};
    sv_on_command(sv, &m, t);
}

static void nav(Supervisor *sv, float x, float y, float heading, float speed, float sonar, uint64_t t)
{
    QmsTelemetry m = {{QMS_MAGIC, QMS_TELEMETRY, {0}, seq++, t}, x, y, heading, speed, sonar, 1, {0}};
    sv_on_telemetry(sv, &m, t);
}

/* Arms the supervisor and runs commands + telemetry at 50 Hz with a 1 ms tick until `until`. */
static uint64_t run(Supervisor *sv, float l, float r, uint64_t from, uint64_t until)
{
    uint64_t t = from;
    for (; t < until; t += MS) {
        if (t % (20 * MS) == 0) {
            cmd(sv, l, r, t);
            nav(sv, 0, 0, 0, 1.0f, -1.0f, t);
        }
        sv_tick(sv, t);
    }
    return t;
}

static Supervisor armed(void)
{
    SvConfig c;
    sv_default_config(&c);
    Supervisor sv;
    sv_init(&sv, &c);
    sv_arm(&sv, 0);
    return sv;
}

static void test_disarmed_by_default(void)
{
    SvConfig c;
    sv_default_config(&c);
    Supervisor sv;
    sv_init(&sv, &c);
    cmd(&sv, 1, 1, 0);
    sv_tick(&sv, MS);
    CHECK(sv.state == SV_DISARMED);
    CHECK(sv.out_left == 0 && sv.out_right == 0);
}

static void test_arms_after_steady_commands(void)
{
    Supervisor sv = armed();
    run(&sv, 0.5f, 0.5f, 0, 500 * MS);
    CHECK(sv.state == SV_SAFE_STOP); /* still inside the 1 s recovery window */
    run(&sv, 0.5f, 0.5f, 500 * MS, 2000 * MS);
    CHECK(sv.state == SV_ARMED);
    CHECK(NEAR(sv.out_left, 0.5f) && NEAR(sv.out_right, 0.5f));
}

static void test_captain_lost_stops_within_one_tick(void)
{
    Supervisor sv = armed();
    uint64_t t = run(&sv, 0.8f, 0.8f, 0, 2000 * MS);
    CHECK(sv.state == SV_ARMED);
    uint64_t last = sv.cmd_rx_ns;
    /* captain freezes: keep ticking, no more commands */
    for (; sv.state != SV_SAFE_STOP && t < 3000 * MS; t += MS)
        sv_tick(&sv, t);
    CHECK(sv.state == SV_SAFE_STOP);
    CHECK(sv.out_left == 0 && sv.out_right == 0);
    CHECK(t - MS - last <= sv.cfg.captain_timeout_ns + MS); /* caught at the first tick past the deadline */
    CHECK(sv.detect_latency_ns <= MS);
    CHECK(sv.reasons & SV_R_CAPTAIN_LOST);
}

static void test_recovery_needs_continuous_flow(void)
{
    Supervisor sv = armed();
    uint64_t t = run(&sv, 0.5f, 0.5f, 0, 2000 * MS);
    for (uint64_t end = t + 300 * MS; t < end; t += MS)
        sv_tick(&sv, t);
    CHECK(sv.state == SV_SAFE_STOP);
    t = run(&sv, 0.5f, 0.5f, t, t + 900 * MS);
    CHECK(sv.state == SV_SAFE_STOP);
    run(&sv, 0.5f, 0.5f, t, t + 200 * MS);
    CHECK(sv.state == SV_ARMED);
}

static void test_bad_commands_rejected(void)
{
    Supervisor sv = armed();
    run(&sv, 0.2f, 0.2f, 0, 2000 * MS);
    uint32_t before = sv.rejected;
    cmd(&sv, NAN, 0.1f, 2000 * MS);
    cmd(&sv, 9.0f, 0.1f, 2000 * MS);
    QmsCommand replay = {{QMS_MAGIC, QMS_COMMAND, {0}, sv.cmd_seq, 0}, 1, 1};
    CHECK(sv_on_command(&sv, &replay, 2000 * MS) == 0);
    CHECK(sv.rejected == before + 3);
    CHECK(NEAR(sv.req_left, 0.2f));
}

static void test_obstacle_blocks_forward_but_allows_turn(void)
{
    Supervisor sv = armed();
    uint64_t t = run(&sv, 0.6f, 0.6f, 0, 2000 * MS);
    nav(&sv, 0, 0, 0, 1.0f, 2.0f, t);
    cmd(&sv, 0.6f, 0.2f, t);
    sv_tick(&sv, t);
    CHECK(sv.reasons & SV_R_OBSTACLE);
    CHECK(sv.out_left + sv.out_right <= 1e-6f);
    CHECK(sv.out_left > sv.out_right); /* the turn survives */
}

static void test_nav_stale_degrades(void)
{
    Supervisor sv = armed();
    uint64_t t = run(&sv, 1.0f, 1.0f, 0, 2000 * MS);
    for (uint64_t end = t + 700 * MS; t < end; t += MS) {
        if (t % (20 * MS) == 0)
            cmd(&sv, 1.0f, 1.0f, t);
        sv_tick(&sv, t);
    }
    CHECK(sv.state == SV_DEGRADED);
    CHECK(sv.reasons & SV_R_NAV_STALE);
    CHECK(NEAR(sv.out_left, sv.cfg.degraded_thrust));
}

static void test_geofence_only_allows_heading_home(void)
{
    Supervisor sv = armed();
    uint64_t t = run(&sv, 0.5f, 0.5f, 0, 2000 * MS);
    nav(&sv, 200, 0, 0.0f, 1.0f, -1, t); /* outside, heading further out */
    cmd(&sv, 0.5f, 0.5f, t);
    sv_tick(&sv, t);
    CHECK(sv.reasons & SV_R_GEOFENCE);
    CHECK(sv.out_left <= 0 && sv.out_right <= 0);
    nav(&sv, 200, 0, 3.14159f, 1.0f, -1, t + MS); /* outside, heading home */
    cmd(&sv, 0.5f, 0.5f, t + MS);
    sv_tick(&sv, t + MS);
    CHECK(!(sv.reasons & SV_R_GEOFENCE));
}

static void test_slew_limits_acceleration_not_braking(void)
{
    Supervisor sv = armed();
    uint64_t t = run(&sv, 0.0f, 0.0f, 0, 2000 * MS);
    cmd(&sv, 1.0f, 1.0f, t);
    nav(&sv, 0, 0, 0, 1.0f, -1, t);
    sv_tick(&sv, t + 10 * MS);
    CHECK(sv.out_left <= 2.0f * 0.011f + 1e-6f); /* 2 /s for the 11 ms since the last tick */
    CHECK(sv.reasons & SV_R_SLEW);
    run(&sv, 1.0f, 1.0f, t + 11 * MS, t + 1000 * MS);
    CHECK(NEAR(sv.out_left, 1.0f));
    cmd(&sv, 0.0f, 0.0f, t + 1000 * MS);
    sv_tick(&sv, t + 1001 * MS);
    CHECK(sv.out_left == 0.0f); /* braking is immediate */
}

static void test_estop_latches(void)
{
    Supervisor sv = armed();
    uint64_t t = run(&sv, 0.5f, 0.5f, 0, 2000 * MS);
    sv_estop(&sv);
    t = run(&sv, 0.5f, 0.5f, t, t + 2000 * MS);
    CHECK(sv.state == SV_ESTOP && sv.out_left == 0);
    sv_reset(&sv);
    run(&sv, 0.5f, 0.5f, t, t + 100 * MS);
    CHECK(sv.state == SV_DISARMED); /* reset does not re-arm */
}

static void test_reason_text(void)
{
    char buf[64];
    sv_reason_text(SV_R_CAPTAIN_LOST | SV_R_OBSTACLE, buf, sizeof buf);
    CHECK(strcmp(buf, "captain-lost,obstacle") == 0);
    sv_reason_text(0, buf, sizeof buf);
    CHECK(strcmp(buf, "-") == 0);
}

int main(void)
{
    struct { const char *name; void (*fn)(void); } tests[] = {
        {"disarmed_by_default", test_disarmed_by_default},
        {"arms_after_steady_commands", test_arms_after_steady_commands},
        {"captain_lost_stops_within_one_tick", test_captain_lost_stops_within_one_tick},
        {"recovery_needs_continuous_flow", test_recovery_needs_continuous_flow},
        {"bad_commands_rejected", test_bad_commands_rejected},
        {"obstacle_blocks_forward_but_allows_turn", test_obstacle_blocks_forward_but_allows_turn},
        {"nav_stale_degrades", test_nav_stale_degrades},
        {"geofence_only_allows_heading_home", test_geofence_only_allows_heading_home},
        {"slew_limits_acceleration_not_braking", test_slew_limits_acceleration_not_braking},
        {"estop_latches", test_estop_latches},
        {"reason_text", test_reason_text},
    };
    for (unsigned i = 0; i < sizeof tests / sizeof *tests; i++) {
        int before = failures;
        tests[i].fn();
        printf("%s %s\n", failures == before ? "ok  " : "FAIL", tests[i].name);
    }
    printf("%d failure(s)\n", failures);
    return failures != 0;
}
