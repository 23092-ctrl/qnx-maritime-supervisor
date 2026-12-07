/*
 * Codelab step 1: a 1 ms periodic tick on QNX 8.0, delivered as a pulse.
 *
 * A timer sends a pulse (a tiny, non-blocking message) to our own channel every millisecond.
 * The thread waits in MsgReceive() and measures the period jitter: how far each interval
 * between two ticks is from 1 ms.
 *
 *   ./01_tick [-p priority]
 */
#include <pthread.h>
#include <sched.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/neutrino.h>
#include <time.h>
#include <unistd.h>

#define TICK_CODE _PULSE_CODE_MINAVAIL
#define PERIOD_NS 1000000ull

static uint64_t now_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
}

int main(int argc, char **argv)
{
    int prio = 10;
    for (int c; (c = getopt(argc, argv, "p:")) != -1;)
        if (c == 'p') prio = atoi(optarg);

    /* 1. Run at a real-time priority with FIFO scheduling. */
    struct sched_param sp = {.sched_priority = prio};
    pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);

    /* 2. A private channel to receive on, and a connection to it for the timer to use. */
    int chid = ChannelCreate(_NTO_CHF_PRIVATE);
    int coid = ConnectAttach(0, 0, chid, _NTO_SIDE_CHANNEL, 0);

    /* 3. A timer whose expiry is a pulse on that connection, every 1 ms. */
    struct sigevent ev;
    SIGEV_PULSE_INIT(&ev, coid, prio, TICK_CODE, 0);
    timer_t timer;
    timer_create(CLOCK_MONOTONIC, &ev, &timer);
    struct itimerspec its = {{0, PERIOD_NS}, {0, PERIOD_NS}};
    timer_settime(timer, 0, &its, NULL);

    /* 4. Receive ticks and measure |interval - 1 ms|. */
    uint64_t prev = 0, worst = 0, sum = 0, n = 0;
    for (;;) {
        struct _pulse pulse;
        if (MsgReceive(chid, &pulse, sizeof pulse, NULL) != 0 || pulse.code != TICK_CODE)
            continue; /* rcvid 0 means a pulse; we expect nothing else */
        uint64_t t = now_ns();
        if (!prev) {
            prev = t;
            continue;
        }
        uint64_t dt = t - prev, jitter = dt > PERIOD_NS ? dt - PERIOD_NS : PERIOD_NS - dt;
        prev = t;
        if (jitter > worst) worst = jitter;
        sum += jitter;
        if (++n % 1000 == 0) {
            printf("priority %2d: %llu ticks, mean jitter %6.1f us, worst %8.1f us\n", prio,
                   (unsigned long long)n, sum / 1000.0 / 1000.0, worst / 1000.0);
            fflush(stdout);
            sum = 0;
            worst = 0;
        }
    }
}
