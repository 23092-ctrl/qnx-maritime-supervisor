# Devpost submission: QNX Maritime Supervisor

## Form fields

- **Project name:** QNX Maritime Supervisor
- **Elevator pitch:** A real-time safety supervisor on QNX 8.0 for an autonomous rescue boat: the AI captain proposes, QNX decides what reaches the motors.
- **Category:** Robotics & Medical
- **Repository:** https://github.com/23092-ctrl/qnx-maritime-supervisor
- **Video:** https://youtu.be/i7nR6YfdhJ0
- **Codelab / tutorial URL (Best Codelab bonus):** https://github.com/23092-ctrl/qnx-maritime-supervisor/blob/main/codelab/README.md
- **Built with:** qnx, c, python, qemu, ros2, cmake
- **Upstream project / pull request:** not applicable (not an Open-Source Ports entry)

---

## Inspiration

SARA is my autonomous rescue boat project: an "AI captain" built on ROS 2 runs an on-board YOLO
model, offline, to detect a person in distress, then steers to them and lowers a recovery basket.
AI software can freeze, crash or ask for something unsafe, and this boat works right next to a
person in the water. I wanted the last word on what reaches the motors to belong to something
small, deterministic and isolated from the AI stack. That is the kind of job QNX is built for.

## What it does

A supervisor process on QNX 8.0 sits between the AI captain and the motors. Every millisecond
it checks the captain's latest commands against safety rules and sends the motors only what is safe:

| Situation | Response |
|---|---|
| No captain command for 150 ms (frozen or crashed) | Safe stop: motors off at once; resumes only after 1 s of steady commands |
| Stale telemetry or no GPS fix | Degraded: thrust capped at 30% |
| Obstacle within 4 m + 2 s of travel at current speed | No forward thrust; turning and reversing still allowed |
| Over speed, or outside the operating area heading out | No forward thrust |
| Command beyond limits / NaN / replayed | Clamped / rejected |
| Emergency stop | Motors off, latched until an operator resets |

It tells the captain *why* it limited thrust, so the captain can replan: in the obstacle
scenario the captain turns away when told `obstacle`.

Operators use it like a file: `cat /dev/maritime-supervisor` shows live state and timing,
`echo arm|estop|reset > /dev/maritime-supervisor` commands it.

The repository also contains a 2D boat simulator with a stand-in captain and fault injection
(captain freeze, runaway command, hidden obstacle, GPS loss, garbage packets), a ROS 2 bridge
for SARA, and a codelab.

## How we built it

- **Safety rules:** `supervisor/src/supervisor.c`, plain C99 with no I/O, allocation or clock reads,
  so the same code is unit-tested on the host and runs on QNX.
- **QNX program:** `supervisor/src/main_qnx.c` (details in "How it uses QNX" below).
- **Protocol:** fixed-size little-endian UDP messages (`supervisor/include/protocol.h`), mirrored
  in Python; no parsing or allocation in the control loop.
- **Target:** QNX SDP 8.0 image built with `mkqnximage`, run in QEMU with KVM and user-mode
  networking (no root needed); `scripts/run-qemu.sh`.
- **Tests:** 11 C unit tests of the rules and 8 real-time scenario tests (simulator ↔ supervisor
  over UDP). All 8 pass against the QNX build in QEMU and against the Linux build in CI.
- **ROS 2:** `adapters/ros2/sara_bridge.py` sits between SARA's thruster mixer and the motor
  topics; tested in SARA's ROS 2 Humble container with test messages (not yet with the full
  Gazebo simulation).

## How it uses QNX (evidence)

| QNX feature | Where |
|---|---|
| One control thread owns the safety core; every input reaches it as a native message or pulse on one private channel (no locks) | `main_qnx.c`: `main` (`ChannelCreate`, `MsgReceive` loop, `MsgReply`), `udp_thread` (`MsgSend`) |
| 1 ms periodic timer delivered as a pulse | `main_qnx.c`: `main` (`SIGEV_PULSE_INIT`, `timer_create`, absolute `timer_settime`, optional `TIMER_PRECISE` with `-P`) |
| Real-time priorities: control thread `SCHED_FIFO` 60; channel `_NTO_CHF_FIXED_PRIORITY` so low-priority senders cannot lower it | `main_qnx.c`: `set_priority`, `ChannelCreate` |
| Resource manager `/dev/maritime-supervisor` (status via `cat`, operator commands via `echo`), forwarded to the control thread by message passing | `main_qnx.c`: `resmgr_thread`, `io_read`, `io_write` |
| QNX toolchain and image | `cmake/qnx-x86_64.cmake` (qcc, `gcc_ntox86_64`), `scripts/run-qemu.sh`, `mkqnximage` |
| Fault isolation of QNX's user-space network stack | `scripts/fault-isolation.sh` |
| Killing the supervisor itself: motors fail safe, a restart does not resume thrust | `scripts/supervisor-kill.sh` |
| Codelab: resource manager `io_close_ocb` detects a guarded process's death at once (the kernel closes its descriptors) | `codelab/solutions/03_watchdog_plus.c` |

## Results (measured on QNX 8.0 in QEMU/KVM, laptop i5-1135G7)

- **Frozen captain:** motors cut 0.2–0.9 ms after the 150 ms deadline (four runs: 177, 401, 768, 866 µs).
- **Fault isolation:** while the boat sails, the network stack `io-sock` is killed. The supervisor
  keeps running (12,019 → 15,074 ticks in 3 s), sees the captain is unreachable and reaches
  SAFE_STOP 743 µs after the deadline.
- **Supervisor killed:** with `kill -9` on the supervisor itself while the boat sails at 2.4 m/s,
  the motor controllers cut thrust 110 ms later (100 ms timeout + 10 ms simulation step). The
  restarted supervisor comes up DISARMED and holds the motors at zero for 6.7 s while the captain
  keeps commanding thrust; thrust returns only after an operator arms it (two identical runs).
- **Priority isolation:** with four busy loops at priority 10 saturating the CPUs for 20 s, the
  1 ms tick at priority 60 had p99 lateness ≤ 10 µs (1 tick over 1 ms out of ~21,000); at equal
  priority, p99 8.85 ms and 3,052 ticks over 1 ms.
- **Honest comparison:** QNX ran in a VM and Linux on bare metal. Linux with `SCHED_FIFO` on bare
  metal had lower worst cases (25–138 µs) than QNX in the VM, so raw latency is not our argument.
  The argument is architecture: drivers and the network stack are user-space processes on QNX,
  so a fault there cannot take down the supervisor, as the io-sock test shows; and the same
  design can move to QNX OS for Safety for certification.

## Build and run (QNX version, target, toolchain)

- **QNX:** SDP 8.0 (Build 141), non-commercial QNX Everywhere license
- **Target:** x86_64 in QEMU 11.1 with KVM (`mkqnximage --type=qemu`)
- **Toolchain:** qcc / GCC 12.2.0 (`gcc_ntox86_64`), CMake toolchain file `cmake/qnx-x86_64.cmake`

```bash
source ~/qnx800/qnxsdp-env.sh   # bash
cmake -B build-qnx -DCMAKE_TOOLCHAIN_FILE=cmake/qnx-x86_64.cmake && cmake --build build-qnx
mkdir -p ~/qnx-vm && (cd ~/qnx-vm && mkqnximage --type=qemu --arch=x86_64 --hostname=boat --ip=dhcp --ssh-ident=$HOME/.ssh/id_ed25519.pub)
scripts/run-qemu.sh
scp -P 2222 build-qnx/maritime-supervisor root@localhost:/tmp/
ssh -p 2222 root@localhost '/tmp/maritime-supervisor & sleep 1; echo arm > /dev/maritime-supervisor'
python3 simulator/sim.py --scenario obstacle --view
```

Full instructions, host build and tests: README.md in the repository.

## Challenges we ran into

- **Measuring honestly.** The first "5 ms jitter" figure was my own measurement bug (the timer's
  fixed phase to the system clock counted as lateness). Measuring from the first tick fixed it.
- **QNX 8 timers.** Setting `ClockPeriod` is not supported on QNX 8.0; `TIMER_PRECISE` exists but
  was less stable in the VM than the tick-aligned timer, so it is an option (`-P`), not the default.
- **The stopping distance.** A fixed 4 m stop range let the boat coast into the obstacle at 2.4 m/s;
  the rule now adds two seconds of travel at the current speed.
- **The simulator's live view** blocked its real-time loop for ~170 ms per frame, long enough to
  trip the 150 ms deadline. It now draws in a separate process.
- **Running in a VM:** isolated stalls of up to ~40 ms appear when the host is busy; we report them.

## Accomplishments that we're proud of

- The fault-isolation test: killing the network stack mid-run does not stop the 1 ms safety loop.
- The safety layer is not a single point of failure: killing the supervisor itself stops the
  motors within 110 ms, and restarting it does not restart them.
- Every number in the README and the video comes from a script in the repository.
- The codelab teaches a QNX idea that is easy to miss: a file descriptor is a message-passing
  connection, so one dispatch loop can serve a resource manager, timer pulses and custom messages.
  Its exercises (with tested solutions) show the other side: when the guarded process dies, the
  kernel closes its descriptors and the watchdog learns it at once, while a hung process is only
  caught by the deadline.

## What we learned

Message passing turns a multi-input real-time program into a single-threaded one with no locks;
priority, not speed, is what keeps a safety loop on time under load; and a VM is fine for
developing on QNX but not for quoting its latency.

## What's next

Run on a Raspberry Pi 5 with QNX 8.0 for bare-metal timing and real motor controllers; run SARA's
full Gazebo simulation through the bridge; authenticate the captain link.

## Notes for the judges

- **New repository, existing boat.** This repository was created during the hackathon. It
  integrates with SARA, an earlier project of mine that stays private; no SARA code is included,
  and everything here builds, runs and tests on its own with the simulator. The video's opening
  clip is existing SARA simulation footage, labelled as such.
- **AI use.** Code, tests, docs and video were written with Claude Code (Anthropic's Claude Opus),
  directed, reviewed and tested by me. Video narration is a synthesized voice (Piper TTS,
  public-domain LJ Speech voice).
- Not affiliated with or endorsed by QNX or BlackBerry.
