# QNX Maritime Supervisor

**A real-time safety supervisor for an autonomous rescue boat, on QNX 8.0.** The AI captain proposes;
QNX decides what reaches the motors.

**Demo video (2:41):** https://youtu.be/i7nR6YfdhJ0 · **Codelab:** [a real-time watchdog on QNX 8.0](codelab/README.md)

The boat this was built for is SARA, an autonomous rescue boat whose ROS 2 "AI captain" (YOLO
drowning detection and mission control, running offline on the edge) steers towards a person in the
water. An AI captain can freeze, crash, or command something unsafe. This project moves the last
word on thrust out of the AI stack and into a small QNX process with hard timing: every
millisecond it checks the captain's commands against a set of safety rules and sends the motors
only what is safe.

**New to QNX?** The [codelab](codelab/README.md) builds a smaller version of the same idea step by
step: a watchdog with timer pulses, message passing and a resource manager, in QEMU.

SARA itself stays private; this repository is self-contained. A lightweight 2D simulator and a
stand-in captain play SARA's role, so anyone can build, run and test everything here.

## How it works

```
 AI captain (Linux, ROS 2 / simulator)            QNX 8.0 (QEMU target)
 ┌───────────────────────────────┐   UDP    ┌──────────────────────────────────────────┐
 │ vision, mission, path         │ ───────► │ UDP thread ──MsgSend──┐                  │
 │ thrust commands  50 Hz        │          │ 1 ms timer ──pulse────┼─► control thread │
 │ telemetry (GPS, sonar) 20 Hz  │ ◄─────── │ /dev/maritime-supervisor ─MsgSend──┘  (SCHED_FIFO 60)
 └───────────────────────────────┘ applied  │   cat: status   echo arm|estop|reset   │
            motors ◄── applied thrust only  └──────────────────────────────────────────┘
```

Every tick the supervisor applies these rules, in order:

| Situation | Response |
|---|---|
| Emergency stop | Motors off, latched until an operator resets |
| No captain command for 150 ms (frozen or crashed) | **Safe stop**: motors off at once; resumes only after 1 s of steady commands |
| Telemetry stale (500 ms) or no GPS fix | **Degraded**: thrust capped at 30% |
| Obstacle within 4 m + 2 s of travel at current speed | No forward thrust; turning and reversing still allowed |
| Over speed, or outside the 150 m operating area heading out | No forward thrust |
| Command beyond limits | Clamped to ±100% |
| Thrust increase | Rate-limited (2 /s); reductions are immediate |
| NaN, out-of-range or replayed command | Rejected |

The supervisor reports *why* it limited thrust (`reasons`), so the captain can replan: in the
obstacle scenario the captain turns away when told `obstacle`.

## Where QNX is used

| What | Where |
|---|---|
| One control thread owns the safety core; every input reaches it as a **native message or pulse** on one private channel, so the core needs no locks | `supervisor/src/main_qnx.c`: `main` (`ChannelCreate`, `MsgReceive` loop), `udp_thread` (`MsgSend`) |
| **Periodic timer delivered as a pulse** (`SIGEV_PULSE_INIT`, `timer_create`, absolute `timer_settime`; `TIMER_PRECISE` with `-P`) | `main_qnx.c`: `main` |
| **Real-time priorities**: control thread `SCHED_FIFO` 60, channel `_NTO_CHF_FIXED_PRIORITY` so a low-priority sender cannot lower it | `main_qnx.c`: `set_priority`, `ChannelCreate` |
| **Resource manager** `/dev/maritime-supervisor`: `cat` returns live state and timing statistics, `echo arm/estop/reset/stats` are operator commands, both forwarded to the control thread by message passing | `main_qnx.c`: `resmgr_thread`, `io_read`, `io_write` |
| QNX toolchain (`qcc`, `gcc_ntox86_64`) and QEMU image (`mkqnximage`) | `cmake/qnx-x86_64.cmake`, `scripts/run-qemu.sh` |

The safety rules live in `supervisor/src/supervisor.c`: plain C99 with no I/O, allocation or clock
reads, so the same code is unit-tested on the host and runs on QNX.

## Measured results

QNX 8.0 in QEMU with KVM on a laptop (Intel i5-1135G7), 1 ms control tick. "Late" is how much later
than its due time a tick starts, measured from the first tick so the timer's fixed phase is not
counted (`supervisor/include/jitter.h`).

**Priority isolation.** Four busy loops at priority 10 saturate the CPUs for 20 s (`scripts/load-test.sh`):

| Supervisor | Ticks | p99 late | p99.9 late | Ticks > 1 ms | Max |
|---|---|---|---|---|---|
| QNX, priority 60 | 21,027 | ≤ 10 µs | ≤ 20 µs | 1 | 1.1 ms |
| QNX, priority 60, idle VM (no load), end-to-end run | ~14,000 | ≤ 1.12 ms (p50 ≈ 1.01 ms) | ≤ 1.42 ms | most | 3.9 ms |
| QNX, priority 10 (same as the load) | 21,028 | 8.85 ms | 9.85 ms | 3,052 | 32.8 ms |
| Linux 7.3 host (bare metal), normal priority, one busy loop per CPU (`scripts/load-test-linux.sh`) | 19,922 | 1.96 ms | 3.75 ms | 332 | 5.9 ms |
| Linux 7.3 host (bare metal), `SCHED_FIFO` 60, 4 runs | ~20,500 each | ≤ 10–20 µs | ≤ 10–50 µs | 0 | 25–138 µs |

**Fault isolation** (`scripts/fault-isolation.sh`). While the boat sails, the network stack
`io-sock` (a user-space process on QNX) is killed with `slay -s KILL`. Reported on the serial
console 3 s later:

```
io-sock running: 0  supervisor running: 1
after: state: SAFE_STOP
after: reasons: captain-lost
after: thrust: left=+0.00 right=+0.00
after: detect_latency_us: 743.3
ticks_since_arm: 12019 before, 15074 after   (the 1 ms loop never stopped)
```

The supervisor keeps its schedule, notices that the captain can no longer reach it and stops the
motors within a tick of the deadline. (On the host side the simulated motor controllers also
cut thrust when the supervisor's output stops arriving.)

**What if the supervisor itself dies?** (`scripts/supervisor-kill.sh`). A safety layer must not
become a single point of failure, so the motors do not depend on it staying alive: the motor
controllers apply thrust only while the supervisor's output keeps arriving, and cut it after
100 ms of silence (the timeout that real ESCs implement in firmware; simulated here). And a
supervisor that comes back must not restart the motors on its own. While the boat sails, the
supervisor on QNX is killed with `slay -s KILL` (no cleanup, no last message), restarted 5 s
later, and armed by the operator 5 s after that. Two runs gave the same result:

```
supervisor last heard at      t =  10.03 s  (boat at 2.43 m/s)
motors at zero                t =  10.14 s  (110 ms of silence; fail-safe 100 ms)
speed, motors off (drifting)  1.11 m/s after 1 s, 0.45 m/s after 3 s
restarted supervisor heard    t =  15.23 s  state DISARMED, motors +0.00 +0.00
  motors held at zero for 6.7 s although the captain kept commanding thrust
thrust resumed after arm      t =  21.89 s  state ARMED
```

The 110 ms is the 100 ms timeout plus the simulation's 10 ms step. The restarted process starts
`DISARMED`, and even once armed it waits for 1 s of steady captain commands before it allows
thrust, so neither a crash nor a restart can surprise the people in the water.

**End to end** (simulator on the host, supervisor on QNX): when the captain freezes at 80% thrust,
the supervisor cuts the motors **0.9 ms** after the 150 ms deadline. In the obstacle scenario
the boat stops short, turns, and reaches the person with no collision.

**Caveats, read these before comparing rows.** QNX ran in a virtual machine and Linux on bare
metal, so the rows do not compare the two operating systems: the guest's CPUs are ordinary host
threads, and isolated stalls of up to ~40 ms appeared when the host was busy, which QNX cannot
prevent from inside a VM. Linux with real-time scheduling on bare metal did better than QNX in the
VM. Oddly, the idle VM ran ticks about 1 ms late while the loaded VM ran them on time; our
unverified guess is that an idle virtual CPU halts and is woken through KVM about one clock tick
late, which the busy loops prevent. What the QNX rows do show is that priority alone isolates the control loop from saturating
load (p99 ≤ 10 µs vs 8.85 ms at equal priority) and that the deadline logic reacts within one
tick. Bare-metal QNX figures (e.g. on a Raspberry Pi 5) are future work.

Raw latency is therefore not this project's argument for QNX. The argument is architecture: on
QNX the network stack and drivers are separate user-space processes, so a fault there cannot
take down the safety supervisor, which keeps its deadline and stops the motors; and the same
design can move to QNX OS for Safety for certification.

## Build and run

Tested with **QNX SDP 8.0** (Build 141, non-commercial QNX Everywhere license), target **x86_64 in
QEMU 11.1** with KVM, toolchain **qcc / GCC 12.2.0 (`gcc_ntox86_64`)**, host **Arch Linux**
(Ubuntu 22.04/24.04 are the officially supported hosts). Python 3.10+ (standard library only) for the simulator; `matplotlib` only for `--view`; `pytest`
for the scenario tests.

### 1. Host build and tests (no QNX needed)

```bash
cmake -B build && cmake --build build
ctest --test-dir build          # 11 unit tests of the safety rules
python3 -m pytest tests/        # 8 real-time scenarios against the host build (~4 min)
```

### 2. Build for QNX

```bash
source ~/qnx800/qnxsdp-env.sh   # bash
cmake -B build-qnx -DCMAKE_TOOLCHAIN_FILE=cmake/qnx-x86_64.cmake && cmake --build build-qnx
```

### 3. Create and boot the QNX target

```bash
mkdir -p ~/qnx-vm && cd ~/qnx-vm
mkqnximage --type=qemu --arch=x86_64 --hostname=boat --ip=dhcp --ssh-ident=$HOME/.ssh/id_ed25519.pub
cd - && scripts/run-qemu.sh     # user-mode networking: no root; UDP 47100 and ssh 2222 forwarded
```

### 4. Run the supervisor on QNX

```bash
scp -P 2222 build-qnx/maritime-supervisor scripts/load-test.sh root@localhost:/tmp/
ssh -p 2222 root@localhost
  /tmp/maritime-supervisor &          # options: -t tick-us -p priority -P (TIMER_PRECISE)
  echo arm > /dev/maritime-supervisor
  cat /dev/maritime-supervisor
```

### 5. Sail

```bash
python3 simulator/sim.py --scenario obstacle --view          # captain + boat, supervisor on QNX
python3 simulator/sim.py --scenario captain-freeze --view
python3 simulator/sim.py --scenario obstacle --direct --view # no supervisor: the boat hits it
SUPERVISOR=127.0.0.1 python3 -m pytest tests/test_scenarios.py  # the 8 scenarios against QNX: all pass
```

Scenarios: `nominal`, `captain-freeze`, `runaway`, `obstacle`, `gps-loss`, `garbage`.

### 6. With a ROS 2 boat (SARA)

`adapters/ros2/sara_bridge.py` puts the supervisor between SARA's thruster mixer and the motors.
Remap the mixer's outputs to request topics; the bridge forwards them with `/odom` and the
sonar scan, and publishes only the applied thrust to the motor topics (plus
`/sara/supervisor_state`). If the AI stack stops publishing, the bridge stops forwarding and
the supervisor stops the boat; if the supervisor goes silent, the bridge zeroes the motors.

```bash
source /opt/ros/humble/setup.bash
ros2 run sara_control thruster_mixer --ros-args \
    -p left_topic:=/sara/thrust_request/left -p right_topic:=/sara/thrust_request/right
python3 adapters/ros2/sara_bridge.py --ros-args -p supervisor:=127.0.0.1
```

Tested in a ROS 2 Humble container with published test messages: 200 N requested reaches the
motor topic as 200 N, and drops to 0 N once the requests stop. Not yet run with SARA's full
Gazebo simulation.

## Layout

| Path | Contents |
|---|---|
| `supervisor/include/protocol.h` | UDP wire format (fixed-size, little-endian); mirrored in `simulator/protocol.py` |
| `supervisor/src/supervisor.c` | Safety rules (portable C99) |
| `supervisor/src/main_qnx.c` | QNX 8.0 program: channel, pulses, timer, priorities, resource manager |
| `supervisor/src/main_posix.c` | Linux build of the same core (tests and baseline) |
| `simulator/sim.py` | 2D boat, sonar, GPS, stand-in captain, fault injection, live view |
| `adapters/ros2/sara_bridge.py` | ROS 2 bridge for SARA's thruster mixer, odometry and sonar |
| `tests/` | Unit tests (C) and real-time scenario tests (Python) |
| `codelab/` | Tutorial: a real-time watchdog on QNX 8.0 (pulses, message passing, resource manager) |
| `scripts/` | QEMU launcher, load tests for QNX and Linux, fault-isolation and supervisor-kill tests |

## Limitations

- Measured in a VM, not on boat hardware; see the caveats above.
- On the real boat QNX would drive the motor controllers directly. Here the applied thrust goes
  back over UDP to the simulator, and the simulated motor controllers cut thrust if the
  supervisor goes silent for 100 ms.
- The UDP link is not authenticated; replayed and malformed messages are rejected, forged ones
  with a fresh sequence number are not.
- The captain in the simulator is a simple stand-in for SARA's mission control.

## AI use

Built with Claude Code (Anthropic's Claude Opus), directed, reviewed and tested by the author.

MIT licensed. QNX is a trademark of BlackBerry Limited; this project is not affiliated with or
endorsed by BlackBerry or QNX.
