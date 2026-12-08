/*
 * Codelab exercises, solution: the step 2 watchdog plus
 *   - io_write():     `echo reset > /dev/codelab-wd` clears the counters (exercise 1);
 *   - io_close_ocb(): when the guarded process dies, the kernel closes its file descriptors and
 *                     we get a close message at once: death is seen without waiting for the
 *                     deadline (exercise 2). A process that hangs keeps its descriptor open,
 *                     so the deadline is still needed for that case.
 *
 * Based on step 2, "a watchdog that is a file":
 *
 * One thread, one dispatch loop, three kinds of input on the same channel:
 *   - timer pulses (every 1 ms)            -> on_tick():  check the heartbeat deadline
 *   - custom MSG_BEAT messages             -> on_beat():  a client says "I'm alive"
 *   - read() on /dev/codelab-wd            -> io_read():  status text, so `cat` works
 *
 * Clients open /dev/codelab-wd and MsgSend() heartbeats on the returned file descriptor:
 * on QNX a file descriptor is a message-passing connection to the process that owns the path.
 *
 *   ./02_watchdog [-d deadline-ms] [-p priority] &
 *   ./pet -n 20 -i 50          # 20 heartbeats, 50 ms apart, then silence
 *   cat /dev/codelab-wd
 */
#include <errno.h>
#include <pthread.h>
#include <sched.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/dispatch.h>
#include <sys/iofunc.h>
#include <sys/neutrino.h>
#include <time.h>
#include <unistd.h>

#include "../codelab.h"

static uint64_t deadline_ns = 100 * 1000000ull;
static uint64_t last_beat_ns;      /* 0 until the first heartbeat */
static int expired;
static unsigned beats, expiries;
static uint64_t last_detect_ns;    /* how long after the deadline the last expiry was seen */
static pid_t client_pid;           /* the process sending heartbeats, 0 if none */
static int gone;                   /* its connection was closed */

static uint64_t now_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
}

/* Timer pulse: is the heartbeat overdue? */
static int on_tick(message_context_t *ctp, int code, unsigned flags, void *handle)
{
    (void)ctp, (void)code, (void)flags, (void)handle;
    uint64_t t = now_ns();
    if (last_beat_ns && !expired && !gone && t - last_beat_ns > deadline_ns) {
        expired = 1;
        expiries++;
        last_detect_ns = t - (last_beat_ns + deadline_ns);
        printf("EXPIRED: no heartbeat for %llu ms (seen %.1f us after the deadline)\n",
               (unsigned long long)(deadline_ns / 1000000), last_detect_ns / 1000.0);
        fflush(stdout);
        /* A real system would act here: cut the motors, switch to a backup, ... */
    }
    return 0;
}

/* MSG_BEAT from a client. Reply at once so the client is not kept blocked. */
static int on_beat(message_context_t *ctp, int type, unsigned flags, void *handle)
{
    (void)type, (void)flags, (void)handle;
    last_beat_ns = now_ns();
    beats++;
    if (client_pid != ctp->info.pid) {
        client_pid = ctp->info.pid;
        printf("client %d connected\n", (int)client_pid);
        fflush(stdout);
    }
    if (expired || gone) {
        expired = gone = 0;
        printf("heartbeat back\n");
        fflush(stdout);
    }
    MsgReply(ctp->rcvid, EOK, NULL, 0);
    return 0;
}

/* read() on /dev/codelab-wd: a few lines of status. */
static int io_read(resmgr_context_t *ctp, io_read_t *msg, RESMGR_OCB_T *ocb)
{
    int status = iofunc_read_verify(ctp, msg, ocb, NULL);
    if (status != EOK)
        return status;
    char text[256];
    int len = snprintf(text, sizeof text, "state: %s\nbeats: %u\nexpiries: %u\nlast_detect_us: %.1f\n",
                       !last_beat_ns ? "WAITING" : gone ? "GONE" : expired ? "EXPIRED" : "OK", beats, expiries,
                       last_detect_ns / 1000.0);
    iofunc_ocb_t *o = (iofunc_ocb_t *)ocb;
    size_t off = (size_t)o->offset, n = off < (size_t)len ? (size_t)len - off : 0;
    if (n > msg->i.nbytes)
        n = msg->i.nbytes;
    o->offset += n;
    MsgReply(ctp->rcvid, (long)n, text + off, n);
    return _RESMGR_NOREPLY;
}

/* Exercise 1: write() on /dev/codelab-wd. "reset" clears the counters. */
static int io_write(resmgr_context_t *ctp, io_write_t *msg, RESMGR_OCB_T *ocb)
{
    int status = iofunc_write_verify(ctp, msg, ocb, NULL);
    if (status != EOK)
        return status;
    if ((msg->i.xtype & _IO_XTYPE_MASK) != _IO_XTYPE_NONE)
        return ENOSYS;
    char text[16] = {0};
    size_t n = msg->i.nbytes < sizeof text - 1 ? msg->i.nbytes : sizeof text - 1;
    if (resmgr_msgread(ctp, text, n, sizeof msg->i) == -1)
        return errno;
    if (strncmp(text, "reset", 5) != 0)
        return EINVAL;
    beats = expiries = 0;
    last_detect_ns = 0;
    printf("counters reset\n");
    fflush(stdout);
    _IO_SET_WRITE_NBYTES(ctp, msg->i.nbytes);
    return EOK;
}

/* Exercise 2: a connection to /dev/codelab-wd is closing. When a process exits or is killed,
 * the kernel closes its descriptors for it, so this runs even after kill -9. */
static int io_close_ocb(resmgr_context_t *ctp, void *reserved, RESMGR_OCB_T *ocb)
{
    if (client_pid && ctp->info.pid == client_pid && !gone) {
        gone = 1;
        printf("client %d gone: connection closed %.1f ms after its last heartbeat\n",
               (int)client_pid, (now_ns() - last_beat_ns) / 1e6);
        fflush(stdout);
        client_pid = 0;
        /* A real system would act here too, without waiting for the deadline. */
    }
    return iofunc_close_ocb_default(ctp, reserved, ocb);
}

int main(int argc, char **argv)
{
    int prio = 30;
    for (int c; (c = getopt(argc, argv, "d:p:")) != -1;) {
        if (c == 'd') deadline_ns = (uint64_t)atol(optarg) * 1000000ull;
        else if (c == 'p') prio = atoi(optarg);
    }
    struct sched_param sp = {.sched_priority = prio};
    pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);

    dispatch_t *dpp = dispatch_create();

    /* 1. Own a path: /dev/codelab-wd. read() goes to io_read; everything else is default. */
    static resmgr_connect_funcs_t connect_funcs;
    static resmgr_io_funcs_t io_funcs;
    static iofunc_attr_t attr;
    iofunc_func_init(_RESMGR_CONNECT_NFUNCS, &connect_funcs, _RESMGR_IO_NFUNCS, &io_funcs);
    io_funcs.read = io_read;
    io_funcs.write = io_write;
    io_funcs.close_ocb = io_close_ocb;
    iofunc_attr_init(&attr, S_IFCHR | 0666, NULL, NULL);
    resmgr_attr_t rattr;
    memset(&rattr, 0, sizeof rattr);
    if (resmgr_attach(dpp, &rattr, WD_PATH, _FTYPE_ANY, 0, &connect_funcs, &io_funcs, &attr) == -1) {
        perror("resmgr_attach");
        return 1;
    }

    /* 2. Our own message type on the same channel. */
    message_attach(dpp, NULL, MSG_BEAT, MSG_BEAT, on_beat, NULL);

    /* 3. A pulse code for the timer, and a connection to our own channel to deliver it on. */
    int code = pulse_attach(dpp, MSG_FLAG_ALLOC_PULSE, 0, on_tick, NULL);
    int coid = message_connect(dpp, MSG_FLAG_SIDE_CHANNEL);
    struct sigevent ev;
    SIGEV_PULSE_INIT(&ev, coid, prio, code, 0);
    timer_t timer;
    timer_create(CLOCK_MONOTONIC, &ev, &timer);
    struct itimerspec its = {{0, 1000000}, {0, 1000000}};
    timer_settime(timer, 0, &its, NULL);

    printf("watchdog on %s, deadline %llu ms, priority %d\n", WD_PATH,
           (unsigned long long)(deadline_ns / 1000000), prio);
    fflush(stdout);

    /* 4. One loop handles all three. */
    dispatch_context_t *ctp = dispatch_context_alloc(dpp);
    for (;;) {
        if ((ctp = dispatch_block(ctp)) == NULL)
            return 1;
        dispatch_handler(ctp);
    }
}
