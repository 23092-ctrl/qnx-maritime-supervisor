#!/usr/bin/env bash
# Linux baseline of scripts/load-test.sh: control-tick lateness of the host build while one
# busy loop per CPU runs. Pass a command prefix to change the scheduling class, e.g.
#   scripts/load-test-linux.sh                 (normal priority, as the busy loops)
#   sudo scripts/load-test-linux.sh chrt -f 60 (SCHED_FIFO 60, needs root)
set -u
cd "$(dirname "$0")/.."
dir=$(mktemp -d)
mkfifo "$dir/in"
"$@" ./build/maritime-supervisor-posix < "$dir/in" > "$dir/out" 2>/dev/null &
sv=$!
exec 3>"$dir/in"
echo arm >&3
loops=()
for _ in $(seq "$(nproc)"); do (while :; do :; done) & loops+=($!); done
sleep 20
kill "${loops[@]}"
sleep 0.5
echo status >&3
sleep 0.5
echo "== Linux $(uname -r), supervisor: ${*:-normal priority}, $(nproc) busy loops, 20 s"
cat "$dir/out"
exec 3>&-
kill "$sv" 2>/dev/null
rm -rf "$dir"
