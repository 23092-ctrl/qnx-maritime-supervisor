/*
 * QNX 8.0 build of the supervisor.
 *
 * One control thread owns the safety core and is the only code that touches it. Everything
 * reaches it as a QNX message or pulse on one private channel, so the core needs no locks:
 *
 *   timer (1 ms, CLOCK_MONOTONIC) --pulse--> control thread  --UDP--> captain (motor output)
 *   UDP receive thread           --MsgSend--> control thread          commands, telemetry
 *   resource manager thread      --MsgSend--> control thread          /dev/maritime-supervisor
 *
 * The control thread runs SCHED_FIFO at high priority, and the channel is created with
 * _NTO_CHF_FIXED_PRIORITY so a low-priority sender cannot drag its priority down.
 *
 *   maritime-supervisor [-c captain-host] [-t tick-us] [-p priority] [-k clock-period-us] [-P]
 *   echo arm > /dev/maritime-supervisor ; cat /dev/maritime-supervisor
 */
#include "jitter.h"
#include "supervisor.h"

#include <arpa/inet.h>
#include <errno.h>
#include <pthread.h>
#include <sched.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/dispatch.h>
#include <sys/iofunc.h>
#include <sys/neutrino.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

#define PULSE_TICK (_PULSE_CODE_MINAVAIL + 0)
#define DEVICE "/dev/maritime-supervisor"

/* Messages on the control channel. Types start above the I/O range so they can never be
 * mistaken for a resource-manager message. */
enum { MSG_UDP = _IO_MAX + 1, MSG_OPERATOR, MSG_STATUS };

typedef struct {
    uint16_t type;
    uint16_t len;
    union { QmsCommand cmd; QmsTelemetry nav; uint8_t raw[64]; } u;
} UdpMsg;

typedef struct {
    uint16_t type;
    char action[16]; /* arm | estop | reset */
} OperatorMsg;

typedef struct { uint16_t type; } StatusMsg;

static int chid, self_coid;
static int sock;
static struct sockaddr_in captain_addr;

static uint64_t now_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
}

static void set_priority(int prio)
{
    struct sched_param sp = {.sched_priority = prio};
    int err = pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
    if (err)
        fprintf(stderr, "pthread_setschedparam(%d): %s\n", prio, strerror(err));
}

/* ---- UDP receive thread: forwards each datagram to the control thread ---- */

static void *udp_thread(void *arg)
{
    int coid = ConnectAttach(0, 0, chid, _NTO_SIDE_CHANNEL, 0);
    set_priority((int)(intptr_t)arg);
    for (;;) {
        UdpMsg m = {.type = MSG_UDP};
        ssize_t n = recv(sock, m.u.raw, sizeof m.u.raw, 0);
        if (n < (ssize_t)sizeof(QmsHeader))
            continue;
        m.len = (uint16_t)n;
        MsgSend(coid, &m, sizeof m, NULL, 0);
    }
    return NULL;
}

/* ---- resource manager: /dev/maritime-supervisor ---- */

static resmgr_connect_funcs_t connect_funcs;
static resmgr_io_funcs_t io_funcs;
static iofunc_attr_t attr;
static int rm_coid;

static int io_read(resmgr_context_t *ctp, io_read_t *msg, RESMGR_OCB_T *ocb)
{
    int status = iofunc_read_verify(ctp, msg, ocb, NULL);
    if (status != EOK)
        return status;
    if ((msg->i.xtype & _IO_XTYPE_MASK) != _IO_XTYPE_NONE)
        return ENOSYS;

    char text[768];
    StatusMsg req = {MSG_STATUS};
    long len = MsgSend(rm_coid, &req, sizeof req, text, sizeof text - 1);
    if (len < 0)
        return errno;

    iofunc_ocb_t *o = (iofunc_ocb_t *)ocb; /* RESMGR_OCB_T is void * unless overridden */
    off_t off = o->offset;
    size_t nbytes = off < len ? (size_t)(len - off) : 0;
    if (nbytes > msg->i.nbytes)
        nbytes = msg->i.nbytes;
    o->offset += nbytes;
    MsgReply(ctp->rcvid, (long)nbytes, text + off, nbytes);
    return _RESMGR_NOREPLY;
}

static int io_write(resmgr_context_t *ctp, io_write_t *msg, RESMGR_OCB_T *ocb)
{
    int status = iofunc_write_verify(ctp, msg, ocb, NULL);
    if (status != EOK)
        return status;
    if ((msg->i.xtype & _IO_XTYPE_MASK) != _IO_XTYPE_NONE)
        return ENOSYS;

    OperatorMsg op = {.type = MSG_OPERATOR};
    size_t n = msg->i.nbytes < sizeof op.action - 1 ? msg->i.nbytes : sizeof op.action - 1;
    if (resmgr_msgget(ctp, op.action, n, sizeof msg->i) < 0)
        return errno;
    op.action[n] = '\0';
    if (MsgSend(rm_coid, &op, sizeof op, NULL, 0) < 0)
        return errno;
    _IO_SET_WRITE_NBYTES(ctp, msg->i.nbytes);
    return EOK;
}

static void *resmgr_thread(void *arg)
{
    set_priority((int)(intptr_t)arg);
    rm_coid = ConnectAttach(0, 0, chid, _NTO_SIDE_CHANNEL, 0);

    dispatch_t *dpp = dispatch_create();
    iofunc_func_init(_RESMGR_CONNECT_NFUNCS, &connect_funcs, _RESMGR_IO_NFUNCS, &io_funcs);
    io_funcs.read = io_read;
    io_funcs.write = io_write;
    iofunc_attr_init(&attr, S_IFCHR | 0666, NULL, NULL);

    resmgr_attr_t rattr;
    memset(&rattr, 0, sizeof rattr);
    rattr.nparts_max = 1;
    rattr.msg_max_size = 2048;
    if (resmgr_attach(dpp, &rattr, DEVICE, _FTYPE_ANY, 0, &connect_funcs, &io_funcs, &attr) == -1) {
        perror("resmgr_attach " DEVICE);
        return NULL;
    }
    dispatch_context_t *ctp = dispatch_context_alloc(dpp);
    for (;;) {
        if ((ctp = dispatch_block(ctp)) == NULL)
            break;
        dispatch_handler(ctp);
    }
    return NULL;
}

/* ---- control thread ---- */

static Jitter jit; /* tick lateness since the last arm */
static int jit_rephase = 1;
static uint64_t clock_period_ns;

static int status_text(const Supervisor *sv, char *buf, int len)
{
    char why[128];
    sv_reason_text(sv->reasons, why, sizeof why);
    return snprintf(buf, (size_t)len,
                    "state: %s\nreasons: %s\nthrust: left=%+.2f right=%+.2f\n"
                    "commands: accepted=%u rejected=%u last_seq=%u\n"
                    "detect_latency_us: %.1f\n"
                    "clock_period_us: %.1f\n"
                    "ticks_since_arm: %llu\n"
                    "tick_late_us: p50<=%.0f p99<=%.0f p99.9<=%.0f max=%.1f\n"
                    "ticks_late_over_100us: %llu\nticks_late_over_1ms: %llu\n",
                    sv_state_name(sv->state), why, sv->out_left, sv->out_right, sv->accepted,
                    sv->rejected, sv->cmd_seq, sv->detect_latency_ns / 1000.0,
                    clock_period_ns / 1000.0, (unsigned long long)jit.n,
                    jit_quantile(&jit, 0.5) / 1000.0, jit_quantile(&jit, 0.99) / 1000.0,
                    jit_quantile(&jit, 0.999) / 1000.0, jit.max_ns / 1000.0,
                    (unsigned long long)jit_over(&jit, 100000), (unsigned long long)jit_over(&jit, 1000000));
}

int main(int argc, char **argv)
{
    const char *captain = "10.0.2.2"; /* the host, seen from a QEMU user-mode guest */
    long tick_us = 1000;
    int prio = 60;
    long clock_us = 0; /* 0: keep the system clock period */
    int precise = 0;   /* -P: TIMER_PRECISE, fire at expiry rather than on the next clock tick.
                        * Off by default: in QEMU it was less stable than the tick-aligned timer. */
    for (int c; (c = getopt(argc, argv, "c:t:p:k:P")) != -1;) {
        if (c == 'c') captain = optarg;
        else if (c == 't') tick_us = atol(optarg);
        else if (c == 'p') prio = atoi(optarg);
        else if (c == 'k') clock_us = atol(optarg);
        else if (c == 'P') precise = 1;
        else { fprintf(stderr, "usage: %s [-c captain-host] [-t tick-us] [-p priority] [-k clock-period-us] [-P]\n", argv[0]); return 2; }
    }

    sock = socket(AF_INET, SOCK_DGRAM, 0);
    struct sockaddr_in in = {.sin_family = AF_INET, .sin_port = htons(QMS_PORT_IN),
                             .sin_addr.s_addr = htonl(INADDR_ANY)};
    if (bind(sock, (struct sockaddr *)&in, sizeof in) < 0) { perror("bind"); return 1; }
    captain_addr = (struct sockaddr_in){.sin_family = AF_INET, .sin_port = htons(QMS_PORT_OUT)};
    inet_pton(AF_INET, captain, &captain_addr.sin_addr);

    chid = ChannelCreate(_NTO_CHF_PRIVATE | _NTO_CHF_FIXED_PRIORITY);
    self_coid = ConnectAttach(0, 0, chid, _NTO_SIDE_CHANNEL, 0);
    if (chid == -1 || self_coid == -1) { perror("channel"); return 1; }
    set_priority(prio);

    /* Periodic timer delivering a pulse at the control thread's priority. */
    struct sigevent ev;
    SIGEV_PULSE_INIT(&ev, self_coid, prio, PULSE_TICK, 0);
    timer_t timer;
    if (timer_create(CLOCK_MONOTONIC, &ev, &timer) == -1) { perror("timer_create"); return 1; }
    struct itimerspec its = {{0, tick_us * 1000}, {0, tick_us * 1000}};

    pthread_t th;
    pthread_create(&th, NULL, udp_thread, (void *)(intptr_t)(prio > 11 ? prio - 10 : 1));
    pthread_create(&th, NULL, resmgr_thread, (void *)(intptr_t)(prio > 21 ? prio - 20 : 1));

    SvConfig cfg;
    sv_default_config(&cfg);
    Supervisor sv;
    sv_init(&sv, &cfg);

    /* Absolute start, so tick k is due exactly at first + k * period and lateness is exact. */
    /* Timers fire on the next clock tick at or after their expiry, so the clock period bounds
     * how late a tick can start. A finer period costs a little more interrupt load. */
    struct _clockperiod cp = {0};
    if (clock_us > 0) {
        cp.nsec = (unsigned long)(clock_us * 1000);
        if (ClockPeriod(CLOCK_REALTIME, &cp, NULL, 0) == -1)
            perror("ClockPeriod (needs root)");
    }
    if (ClockPeriod(CLOCK_REALTIME, NULL, &cp, 0) == 0)
        clock_period_ns = cp.nsec;
    const uint64_t period = (uint64_t)tick_us * 1000;
    uint64_t start = now_ns(), first = start + 10 * period, next_tick = first, last_print = 0;
    uint32_t out_seq = 0;
    uint8_t last_state = 0xff;
    its.it_value.tv_sec = (time_t)(first / 1000000000ull);
    its.it_value.tv_nsec = (long)(first % 1000000000ull);
    /* Without TIMER_PRECISE a timer fires on the first clock tick after it expires, so every
     * control tick starts up to one clock period late. TIMER_PRECISE (QNX 8, needs the
     * HIGH_RESOLUTION_TIMER ability, which root has) programs the timer hardware for the exact
     * expiry instead. */
    if (timer_settime(timer, TIMER_ABSTIME | (precise ? TIMER_PRECISE : 0), &its, NULL) == -1) {
        perror("timer_settime precise; falling back to tick-aligned timer");
        precise = 0;
        timer_settime(timer, TIMER_ABSTIME, &its, NULL);
    }
    printf("maritime-supervisor (QNX): udp :%d -> %s:%d, tick %ld us, priority %d, %s timer, " DEVICE "\n",
           QMS_PORT_IN, captain, QMS_PORT_OUT, tick_us, prio, precise ? "precise" : "tick-aligned");

    for (;;) {
        union { struct _pulse pulse; uint16_t type; UdpMsg udp; OperatorMsg op; StatusMsg st; } m;
        rcvid_t rcvid = MsgReceive(chid, &m, sizeof m, NULL); /* 64-bit on QNX 8: an int truncates it */
        uint64_t t = now_ns();
        if (rcvid == -1)
            continue;

        if (rcvid == 0) { /* pulse */
            if (m.pulse.code != PULSE_TICK)
                continue;
            /* Lateness is measured from the first tick after (re)arming: a tick-aligned timer
             * runs at a fixed phase to the system clock, which is not jitter. */
            if (jit_rephase) { next_tick = t; jit_rephase = 0; }
            jit_add(&jit, t > next_tick ? t - next_tick : 0);
            next_tick += period;
            while (t >= next_tick + period) /* ticks lost in a stall were counted as one late tick */
                next_tick += period;

            sv_tick(&sv, t);
            QmsOutput o = {{QMS_MAGIC, QMS_OUTPUT, {0}, ++out_seq, t}, sv.out_left, sv.out_right,
                           sv.state, {0}, sv.reasons, sv.cmd_seq, sv.cmd_sent_ns, sv.accepted,
                           sv.rejected, jit.max_ns, sv.detect_latency_ns};
            sendto(sock, &o, sizeof o, 0, (struct sockaddr *)&captain_addr, sizeof captain_addr);

            if (sv.state != last_state || t - last_print > 1000000000ull) {
                char why[128];
                sv_reason_text(sv.reasons, why, sizeof why);
                printf("[%8.3f] %-9s L=%+.2f R=%+.2f why=%s jitter_max=%uus detect=%uus\n",
                       (t - start) * 1e-9, sv_state_name(sv.state), sv.out_left, sv.out_right, why,
                       jit.max_ns / 1000, sv.detect_latency_ns / 1000);
                fflush(stdout);
                last_state = sv.state;
                last_print = t;
            }
            continue;
        }

        switch (m.type) {
        case MSG_UDP: {
            const UdpMsg *u = &m.udp;
            const QmsHeader *h = (const QmsHeader *)u->u.raw;
            if (h->magic == QMS_MAGIC) {
                if (h->type == QMS_COMMAND && u->len == sizeof(QmsCommand)) sv_on_command(&sv, &u->u.cmd, t);
                else if (h->type == QMS_TELEMETRY && u->len == sizeof(QmsTelemetry)) sv_on_telemetry(&sv, &u->u.nav, t);
            }
            MsgReply(rcvid, EOK, NULL, 0);
            break;
        }
        case MSG_OPERATOR:
            if (!strncmp(m.op.action, "arm", 3)) { sv_arm(&sv, t); jit_reset(&jit); jit_rephase = 1; }
            else if (!strncmp(m.op.action, "stats", 5)) { jit_reset(&jit); jit_rephase = 1; }
            else if (!strncmp(m.op.action, "estop", 5)) sv_estop(&sv);
            else if (!strncmp(m.op.action, "reset", 5)) sv_reset(&sv);
            else { MsgError(rcvid, EINVAL); break; }
            printf("operator: %.*s", (int)strcspn(m.op.action, "\n"), m.op.action);
            printf("\n");
            MsgReply(rcvid, EOK, NULL, 0);
            break;
        case MSG_STATUS: {
            char text[768];
            int n = status_text(&sv, text, sizeof text);
            MsgReply(rcvid, n, text, (size_t)n);
            break;
        }
        default:
            MsgError(rcvid, ENOSYS);
        }
    }
}
