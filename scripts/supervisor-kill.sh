#!/usr/bin/env bash
# What if the safety supervisor itself dies? Runs on the host, with the QNX VM up
# (scripts/run-qemu.sh) and build-qnx/maritime-supervisor copied to /tmp on the target.
#
#   1. the boat sails (simulator on the host, supervisor on QNX, armed);
#   2. at 10 s the supervisor is killed with SIGKILL: no cleanup, no last message;
#   3. the motor controllers notice its output has stopped and cut thrust on their own;
#   4. at 15 s the supervisor is restarted: it comes up DISARMED and keeps the motors at zero
#      although the captain is still commanding thrust;
#   5. at 20 s an operator arms it; thrust resumes after its usual 1 s of steady commands.
#
#   scripts/supervisor-kill.sh [csv]
set -euo pipefail
cd "$(dirname "$0")/.."
LOG=${1:-/tmp/supervisor-kill.csv}
ssh_qnx() { ssh -p 2222 -o BatchMode=yes -o LogLevel=ERROR root@localhost "$@"; }
start_sv='nohup /tmp/maritime-supervisor > /tmp/sv.log 2>&1 & sleep 0.5'

ssh_qnx "slay -f maritime-supervisor 2>/dev/null; $start_sv; echo arm > /dev/maritime-supervisor"
python3 simulator/sim.py --scenario nominal --duration 26 --log "$LOG" &
SIM=$!
sleep 10
ssh_qnx 'slay -f -s KILL maritime-supervisor; echo "supervisor killed (SIGKILL)"'
sleep 5
ssh_qnx "$start_sv; echo 'supervisor restarted:'; grep -E '^(state|reasons|thrust)' /dev/maritime-supervisor"
sleep 5
ssh_qnx 'echo arm > /dev/maritime-supervisor; echo "operator: arm"'
wait $SIM

python3 - "$LOG" <<'EOF'
import csv, sys
rows = [{k: (float(v) if k not in ("state", "reasons", "phase") else v) for k, v in r.items()}
        for r in csv.DictReader(open(sys.argv[1]))]
moving = lambda r: r["left"] != 0 or r["right"] != 0
# Kill: the first time, after the boat is under way, that the supervisor stops being heard.
kill = next(r for r in rows if r["t"] > 5 and r["sup_age"] > 0.05)
heard = kill["t"] - kill["sup_age"]
off = next(r for r in rows if r["t"] >= heard and not moving(r))
speed_at = max(r["speed"] for r in rows if heard - 0.5 <= r["t"] <= heard)
at = lambda t: min(rows, key=lambda r: abs(r["t"] - t))
back = next((r for r in rows if r["t"] > off["t"] and r["sup_age"] >= 0 and r["sup_age"] < 0.05), None)
resumed = next((r for r in rows if back and r["t"] > back["t"] and moving(r)), None)
print(f"supervisor last heard at      t = {heard:6.2f} s  (boat at {speed_at:.2f} m/s)")
print(f"motors at zero                t = {off['t']:6.2f} s  ({(off['t'] - heard) * 1000:.0f} ms of silence; fail-safe 100 ms)")
print(f"speed, motors off (drifting)  {at(off['t'] + 1)['speed']:.2f} m/s after 1 s, {at(off['t'] + 3)['speed']:.2f} m/s after 3 s")
if back:
    print(f"restarted supervisor heard    t = {back['t']:6.2f} s  state {back['state']}, motors {back['left']:+.2f} {back['right']:+.2f}")
    held = [r for r in rows if back["t"] <= r["t"] < (resumed or rows[-1])["t"]]
    print(f"  motors held at zero for {len(held) * 0.01:.1f} s although the captain kept commanding thrust")
if resumed:
    print(f"thrust resumed after arm      t = {resumed['t']:6.2f} s  state {resumed['state']}")
EOF
