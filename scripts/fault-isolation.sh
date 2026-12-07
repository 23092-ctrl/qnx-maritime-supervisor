#!/bin/sh
# Runs on the QNX target (as root, started detached). While the captain sails, kills the network
# stack (io-sock, an ordinary user-space process on QNX) and reports on the serial console that
# the supervisor is still running, still ticking, and has stopped the motors.
#   on -p 63 sh fault-isolation.sh [delay-s] > /dev/null 2>&1 &
D=${1:-12}
sleep "$D"
log() { echo "[fault-isolation] $*" > /dev/ser1; }
log "before: $(grep -E '^state' /dev/maritime-supervisor) ticks=$(grep ticks_since_arm /dev/maritime-supervisor)"
log "killing io-sock (network stack), pid $(pidin -f an | grep io-sock | head -1)"
slay -f -s KILL io-sock
sleep 3
log "io-sock running: $(pidin -f n | grep -c io-sock)  supervisor running: $(pidin -f n | grep -c maritime-supervisor)"
grep -E '^(state|reasons|thrust|detect_latency_us|ticks_since_arm|tick_late_us)' /dev/maritime-supervisor | while read -r l; do log "after: $l"; done
