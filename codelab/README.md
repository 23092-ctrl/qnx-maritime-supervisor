# Codelab: a real-time watchdog on QNX 8.0, with no hardware

*Written December 2026 for the QNX Global Hackathon. Every command and output below was run on
QNX SDP 8.0 (x86_64) in QEMU on a Linux laptop.*

You will build a watchdog for a safety-critical process: a program that notices within a
millisecond when the process it guards stops sending heartbeats. You will use the parts of QNX
that make it different from a general-purpose OS:

- **pulses**: tiny non-blocking messages, here delivered by a timer every millisecond;
- **message passing**: `MsgSend` / `MsgReceive` / `MsgReply`;
- **a resource manager**: your watchdog becomes a file, `/dev/codelab-wd`, that `cat` can read;
- **one dispatch loop** that handles all three, in a single thread;
- **priorities**: you will saturate the CPUs and watch the watchdog not care.

The key idea you will see: **on QNX, a file descriptor is a message-passing connection.** A
client opens `/dev/codelab-wd` and sends its heartbeats with `MsgSend()` on that descriptor.

Time: about 45 minutes, most of it the one-time setup.

## What you need

- A Linux host (Ubuntu 22.04/24.04 are officially supported; this was written on Arch Linux).
- A free non-commercial QNX license from [QNX Everywhere](https://qnx.software/en/developers/get-started/qnx-everywhere),
  and **QNX SDP 8.0** installed with the QNX Software Center (default location `~/qnx800`).
- QEMU (`qemu-system-x86_64`) and, for speed, access to `/dev/kvm`.
- The code: [`codelab/`](.) in this repository (`01_tick.c`, `02_watchdog.c`, `pet.c`, `codelab.h`).

> **If the Software Center fails with `SocketTimeoutException: Read timed out`** on a slow link,
> raise the download timeout: in `~/qnx/qnxsoftwarecenter/qnxsoftwarecenter.ini` set
> `...retrieve.readTimeout=180000`, `...retrieve.closeTimeout=180000` and
> `...transport.ecf.retry=10`, restart it, and install again. Files already downloaded are reused.

## Step 0: a QNX target in QEMU

Load the SDP environment. The script is written for **bash**; from zsh, run `bash` first.

```bash
bash
source ~/qnx800/qnxsdp-env.sh
qcc -V          # lists targets; 12.2.0,gcc_ntox86_64 (default)
```

Build a QEMU image with `mkqnximage`, which ships with the SDP. Give it your SSH public key so
you can log in as root:

```bash
mkdir -p ~/qnx-vm && cd ~/qnx-vm
mkqnximage --type=qemu --arch=x86_64 --hostname=boat --ip=dhcp \
           --ssh-ident=$HOME/.ssh/id_ed25519.pub
```

`mkqnximage --run` would boot it, but its script sets up a network **bridge**, which needs root.
QEMU's user-mode networking needs no root at all; boot the same image like this instead:

```bash
qemu-system-x86_64 -enable-kvm -cpu host -smp 2 -m 1G \
    -kernel output/ifs.bin -drive file=output/disk-qemu.vmdk,if=ide \
    -netdev user,id=net0,hostfwd=tcp::2222-:22 -device virtio-net-pci,netdev=net0 \
    -display none -serial file:console.log -daemonize
```

(Without `/dev/kvm` access, replace `-enable-kvm -cpu host` with `-cpu max`; it is slower.)
After a few seconds `console.log` ends with `Startup complete`, and:

```bash
ssh -p 2222 root@localhost uname -a
# QNX boat 8.0.0 2026/10/30-09:10:05EDT x86pc x86_64
```

Build the three programs on the host and copy them over:

```bash
cd codelab && make        # qcc -Vgcc_ntox86_64 -Wall -Wextra -O2 ...
scp -P 2222 01_tick 02_watchdog pet busy-test.sh root@localhost:/tmp/
```

## Step 1: a 1 ms tick, delivered as a pulse

On a general-purpose OS you would sleep in a loop. On QNX you let a **timer send you a pulse**
and wait for it with `MsgReceive()`, the same call that receives every other message, so one
thread can wait for "time passed" and "someone sent me something" at once. Here is the heart of
[`01_tick.c`](01_tick.c):

```c
/* A private channel to receive on, and a connection to it for the timer to use. */
int chid = ChannelCreate(_NTO_CHF_PRIVATE);
int coid = ConnectAttach(0, 0, chid, _NTO_SIDE_CHANNEL, 0);

/* A timer whose expiry is a pulse on that connection, every 1 ms. */
struct sigevent ev;
SIGEV_PULSE_INIT(&ev, coid, prio, TICK_CODE, 0);
timer_create(CLOCK_MONOTONIC, &ev, &timer);
struct itimerspec its = {{0, PERIOD_NS}, {0, PERIOD_NS}};
timer_settime(timer, 0, &its, NULL);

for (;;) {
    struct _pulse pulse;
    if (MsgReceive(chid, &pulse, sizeof pulse, NULL) != 0 || pulse.code != TICK_CODE)
        continue;            /* MsgReceive returns 0 for a pulse */
    /* ... measure |interval - 1 ms| ... */
}
```

Three details matter:

- `SIGEV_PULSE_INIT` takes a **priority**: the pulse is delivered at that priority, so the
  thread that receives it runs at it too.
- The thread itself runs `SCHED_FIFO` (`pthread_setschedparam`), so nothing of lower priority can
  preempt it.
- `_NTO_SIDE_CHANNEL` keeps the connection id out of the file-descriptor range.

Run it for three seconds:

```
# cd /tmp && ./01_tick -p 40
priority 40: 1000 ticks, mean jitter    8.4 us, worst    148.3 us
priority 40: 2000 ticks, mean jitter    9.0 us, worst    164.3 us
priority 40: 3000 ticks, mean jitter    8.3 us, worst    137.7 us
```

*Jitter* is how far each interval between two ticks is from 1 ms. Keep these numbers in mind for step 3.

## Step 2: a watchdog that is a file

Now the watchdog. It must handle three kinds of input, and you will put all of them in **one
thread and one loop**, using the dispatch framework (`sys/dispatch.h`):

| Input | Registered with | Handler |
|---|---|---|
| `read()` on `/dev/codelab-wd` | `resmgr_attach()` | `io_read()`: status text |
| a custom `MSG_BEAT` message | `message_attach()` | `on_beat()`: record the heartbeat |
| the 1 ms timer pulse | `pulse_attach()` | `on_tick()`: check the deadline |

From [`02_watchdog.c`](02_watchdog.c):

```c
dispatch_t *dpp = dispatch_create();

/* 1. Own a path: /dev/codelab-wd. read() goes to io_read; everything else is default. */
iofunc_func_init(_RESMGR_CONNECT_NFUNCS, &connect_funcs, _RESMGR_IO_NFUNCS, &io_funcs);
io_funcs.read = io_read;
iofunc_attr_init(&attr, S_IFCHR | 0666, NULL, NULL);
resmgr_attach(dpp, &rattr, WD_PATH, _FTYPE_ANY, 0, &connect_funcs, &io_funcs, &attr);

/* 2. Our own message type on the same channel. */
message_attach(dpp, NULL, MSG_BEAT, MSG_BEAT, on_beat, NULL);

/* 3. A pulse code for the timer, and a connection to our own channel to deliver it on. */
int code = pulse_attach(dpp, MSG_FLAG_ALLOC_PULSE, 0, on_tick, NULL);
int coid = message_connect(dpp, MSG_FLAG_SIDE_CHANNEL);
SIGEV_PULSE_INIT(&ev, coid, prio, code, 0);
timer_create(CLOCK_MONOTONIC, &ev, &timer);   /* + timer_settime() every 1 ms */

/* 4. One loop handles all three. */
dispatch_context_t *ctp = dispatch_context_alloc(dpp);
for (;;) {
    ctp = dispatch_block(ctp);
    dispatch_handler(ctp);
}
```

`MSG_BEAT` is defined in [`codelab.h`](codelab.h) as `_IO_MAX + 1`: above the range of
resource-manager I/O messages, so the dispatcher can tell them apart.

The handlers are short. A heartbeat records the time and **replies at once**, because
`MsgSend()` blocks the client until the server replies:

```c
static int on_beat(message_context_t *ctp, int type, unsigned flags, void *handle)
{
    last_beat_ns = now_ns();
    beats++;
    /* ... */
    MsgReply(ctp->rcvid, EOK, NULL, 0);
    return 0;
}
```

And each tick compares the time since the last heartbeat with the deadline:

```c
if (last_beat_ns && !expired && t - last_beat_ns > deadline_ns) {
    expired = 1;
    last_detect_ns = t - (last_beat_ns + deadline_ns);
    printf("EXPIRED: ...");
    /* A real system would act here: cut the motors, switch to a backup, ... */
}
```

### The client: MsgSend on a file descriptor

[`pet.c`](pet.c) is the guarded process. It opens the watchdog's path like a file, and sends
its heartbeats as messages **on the file descriptor**:

```c
int fd = open(WD_PATH, O_RDONLY);
beat_t beat = {MSG_BEAT, (uint16_t)getpid()};
for (int i = 0; i < beats; i++) {
    MsgSend(fd, &beat, sizeof beat, NULL, 0);
    usleep(interval_ms * 1000);
}
```

`open()` asked the process manager who owns `/dev/codelab-wd`, and connected to that process's
channel; the descriptor *is* that connection. `read()` and `write()` are just messages with
standard types, so your own types travel the same way.

### Run it

The watchdog runs in the background of the same shell, so its messages appear between the
commands' output:

```
# ./02_watchdog -d 100 &
watchdog on /dev/codelab-wd, deadline 100 ms, priority 30
# cat /dev/codelab-wd
state: WAITING
beats: 0
expiries: 0
last_detect_us: 0.0
# ./pet -n 20 -i 50
pet: sent 20 heartbeats, now going silent
EXPIRED: no heartbeat for 100 ms (seen 1000.0 us after the deadline)
# cat /dev/codelab-wd
state: EXPIRED
beats: 20
expiries: 1
last_detect_us: 1000.0
# ./pet -n 5 -i 20
heartbeat back
pet: sent 5 heartbeats, now going silent
EXPIRED: no heartbeat for 100 ms (seen 986.6 us after the deadline)
```

The watchdog noticed the silence within about a millisecond, with a 1 ms tick.

**Why almost exactly 1 ms, not anywhere between 0 and 1 ms?** QNX timers fire on the system
clock tick (1 ms by default). `pet`'s `usleep()` wakes on a tick, so the last heartbeat
arrives just after a tick; the deadline, exactly 100 ms later, falls just after a tick too;
and the watchdog's own timer sees it on the *next* tick. If you need sub-tick detection, QNX 8
has `TIMER_PRECISE` for `timer_settime()` (it needs the `HIGH_RESOLUTION_TIMER` ability, which
root has). In our QEMU VM it was less stable than the tick-aligned timer, so measure before you
switch.

## Step 3: saturate the CPUs

A watchdog that only works on an idle machine is useless. [`busy-test.sh`](busy-test.sh) runs
`01_tick` while four busy loops (`while :; do :; done`) at priority 10 fill every CPU. Run
the script itself at priority 63, so it can always stop the busy loops:

```
# on -p 63 sh busy-test.sh 40
== 01_tick at priority 40, four busy loops at priority 10
priority 40: 1000 ticks, mean jitter    5.6 us, worst     45.7 us
priority 40: 2000 ticks, mean jitter    6.5 us, worst     22.6 us
priority 40: 3000 ticks, mean jitter    7.0 us, worst     31.5 us
# on -p 63 sh busy-test.sh 10
== 01_tick at priority 10, four busy loops at priority 10
priority 10: 1000 ticks, mean jitter 1620.4 us, worst   7009.5 us
priority 10: 2000 ticks, mean jitter 1731.3 us, worst  10986.2 us
priority 10: 3000 ticks, mean jitter 1744.3 us, worst   7229.1 us
```

| Tick thread | Mean jitter | Worst |
|---|---|---|
| idle machine, priority 40 | 8–9 µs | 138–164 µs |
| busy loops at 10, tick at **40** | 6–7 µs | 23–46 µs |
| busy loops at 10, tick at **10** | 1.6–1.7 ms | 7–11 ms |

Above the load, the tick does not notice it; it was even steadier than on the idle machine
(probably because a busy virtual CPU is never halted and woken up again by the host; we did not verify this). At the same priority, it waits
for round-robin time slices behind the busy loops, and its worst case grows to 11 ms. That
would break a 1 ms watchdog, and it is why safety code runs at a priority above everything it
guards.

> **Careful when you experiment.** Busy loops at the default priority (10) also starve your
> shell and `sshd`. Start them from a script running at a higher priority, as `busy-test.sh` does,
> and keep their process ids so you can kill exactly those (`kill -9 $PIDS`); `slay sh` would
> kill your own shell too.

These numbers come from a virtual machine on a laptop, whose virtual CPUs are ordinary host
threads; on real hardware expect tighter worst cases. The comparison between rows is what this
step shows.

## What you built

A watchdog in one thread with no locks, because every input (timer, client, `cat`) is a message
on one channel, handled one at a time. It is a file, so any tool can inspect it, and any client
can reach it by path. It stays on time under full CPU load because of its priority.

## Going further

- Act on expiry: in [the full project](../README.md) the same structure drives a boat's motors:
  when the AI captain's commands stop, the supervisor cuts thrust within a tick.
- Give each client its own deadline: keep a table keyed by the `id` in `beat_t`, or by
  `ctp->info.pid`.
- Add `io_write()` so `echo reset > /dev/codelab-wd` clears the counters.
- Look up a server by name instead of by path with `name_attach()` / `name_open()`.

## Troubleshooting

| Symptom | Fix |
|---|---|
| `qcc: command not found` after sourcing | Source `qnxsdp-env.sh` from **bash**, not zsh |
| `/dev/codelab-wd: No such file or directory` in `pet` | Start `02_watchdog` first |
| ssh hangs during step 3 | Busy loops at your shell's priority: run them from `on -p 63 sh busy-test.sh` |
| `ClockPeriod` cannot make the tick finer | Setting it returned "Not supported" on QNX 8.0 in our image; see `TIMER_PRECISE` above |
