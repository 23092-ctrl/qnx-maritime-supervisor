/*
 * Host (Linux) build of the supervisor: the same safety core driven by timerfd + poll.
 * Used for development without a QNX target, and as the Linux baseline the QNX build is
 * compared against. Operator commands come from stdin: arm, estop, reset, stats, status.
 *
 *   maritime-supervisor-posix [captain-host] [tick-us]
 */
#define _GNU_SOURCE
#include "jitter.h"
#include "supervisor.h"

#include <arpa/inet.h>
#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/timerfd.h>
#include <time.h>
#include <unistd.h>

static uint64_t now_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
}

int main(int argc, char **argv)
{
    const char *captain = argc > 1 ? argv[1] : "127.0.0.1";
    long tick_us = argc > 2 ? atol(argv[2]) : 1000;

    int sock = socket(AF_INET, SOCK_DGRAM, 0);
    struct sockaddr_in in = {.sin_family = AF_INET, .sin_port = htons(QMS_PORT_IN),
                             .sin_addr.s_addr = htonl(INADDR_ANY)};
    if (bind(sock, (struct sockaddr *)&in, sizeof in) < 0) { perror("bind"); return 1; }
    struct sockaddr_in out = {.sin_family = AF_INET, .sin_port = htons(QMS_PORT_OUT)};
    inet_pton(AF_INET, captain, &out.sin_addr);

    int tfd = timerfd_create(CLOCK_MONOTONIC, 0);
    struct itimerspec its = {{0, tick_us * 1000}, {0, tick_us * 1000}};
    timerfd_settime(tfd, 0, &its, NULL);

    SvConfig cfg;
    sv_default_config(&cfg);
    Supervisor sv;
    sv_init(&sv, &cfg);

    static Jitter jit; /* same measurement as the QNX build: lateness from the first tick */
    int rephase = 1;
    uint64_t start = now_ns(), next_tick = 0, last_print = 0;
    uint32_t out_seq = 0;
    uint8_t last_state = 0xff;
    fprintf(stderr, "maritime-supervisor (POSIX baseline): udp :%d -> %s:%d, tick %ld us\n",
            QMS_PORT_IN, captain, QMS_PORT_OUT, tick_us);

    struct pollfd fds[3] = {{sock, POLLIN, 0}, {tfd, POLLIN, 0}, {STDIN_FILENO, POLLIN, 0}};
    for (;;) {
        if (poll(fds, 3, -1) < 0)
            continue;
        uint64_t t = now_ns();

        if (fds[0].revents & POLLIN) {
            union { QmsHeader h; QmsCommand c; QmsTelemetry n; } m;
            ssize_t n = recv(sock, &m, sizeof m, 0);
            if (n >= (ssize_t)sizeof m.h && m.h.magic == QMS_MAGIC) {
                if (m.h.type == QMS_COMMAND && n == sizeof m.c) sv_on_command(&sv, &m.c, t);
                else if (m.h.type == QMS_TELEMETRY && n == sizeof m.n) sv_on_telemetry(&sv, &m.n, t);
            }
        }
        if (fds[2].revents & POLLIN) {
            char line[64];
            if (fgets(line, sizeof line, stdin)) {
                if (!strncmp(line, "arm", 3)) { sv_arm(&sv, t); jit_reset(&jit); rephase = 1; }
                else if (!strncmp(line, "stats", 5)) { jit_reset(&jit); rephase = 1; }
                else if (!strncmp(line, "estop", 5)) sv_estop(&sv);
                else if (!strncmp(line, "reset", 5)) sv_reset(&sv);
                else if (!strncmp(line, "status", 6))
                    printf("ticks_since_arm: %llu\ntick_late_us: p50<=%.0f p99<=%.0f p99.9<=%.0f max=%.1f\n"
                           "ticks_late_over_100us: %llu\nticks_late_over_1ms: %llu\n",
                           (unsigned long long)jit.n, jit_quantile(&jit, 0.5) / 1000.0,
                           jit_quantile(&jit, 0.99) / 1000.0, jit_quantile(&jit, 0.999) / 1000.0,
                           jit.max_ns / 1000.0, (unsigned long long)jit_over(&jit, 100000),
                           (unsigned long long)jit_over(&jit, 1000000)), fflush(stdout);
            } else {
                fds[2].fd = -1; /* stdin closed: keep running headless */
            }
        }
        if (fds[1].revents & POLLIN) {
            uint64_t expirations;
            if (read(tfd, &expirations, sizeof expirations) != sizeof expirations)
                continue;
            if (rephase) { next_tick = t; rephase = 0; }
            jit_add(&jit, t > next_tick ? t - next_tick : 0);
            next_tick += expirations * (uint64_t)tick_us * 1000;

            sv_tick(&sv, t);
            QmsOutput o = {{QMS_MAGIC, QMS_OUTPUT, {0}, ++out_seq, t}, sv.out_left, sv.out_right,
                           sv.state, {0}, sv.reasons, sv.cmd_seq, sv.cmd_sent_ns, sv.accepted,
                           sv.rejected, jit.max_ns, sv.detect_latency_ns};
            sendto(sock, &o, sizeof o, 0, (struct sockaddr *)&out, sizeof out);

            if (sv.state != last_state || t - last_print > 1000000000ull) {
                char why[128];
                sv_reason_text(sv.reasons, why, sizeof why);
                fprintf(stderr, "[%8.3f] %-9s L=%+.2f R=%+.2f why=%s jitter_max=%uus detect=%uus\n",
                        (t - start) * 1e-9, sv_state_name(sv.state), sv.out_left, sv.out_right, why,
                        jit.max_ns / 1000, sv.detect_latency_ns / 1000);
                last_state = sv.state;
                last_print = t;
            }
        }
    }
}
