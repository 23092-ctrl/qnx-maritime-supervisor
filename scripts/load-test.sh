#!/bin/sh
# Runs on the QNX target (as root). Measures control-tick lateness while 4 busy loops at
# priority 10 saturate the CPUs, with the supervisor at priority $1 (default 60).
# The script itself runs at priority 63 so it can always stop the busy loops.
#   on -p 63 sh load-test.sh 60 ; on -p 63 sh load-test.sh 10
P=${1:-60}
BIN=${2:-./maritime-supervisor}
slay -f maritime-supervisor >/dev/null 2>&1
$BIN -r -p "$P" > /tmp/sv-load.log 2>&1 &
sleep 1
echo arm > /dev/maritime-supervisor          # also resets the statistics
PIDS=
for i in 1 2 3 4; do on -p 10 sh -c 'while :; do :; done' & PIDS="$PIDS $!"; done
sleep 20
kill -9 $PIDS                                # stop the busy loops before reading
sleep 1
echo "== supervisor priority $P, 4 busy loops at priority 10, 20 s"
grep -E 'ticks_since_arm|tick_late|over' /dev/maritime-supervisor
slay -f maritime-supervisor >/dev/null 2>&1
