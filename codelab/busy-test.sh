#!/bin/sh
# Codelab step 3 helper: 01_tick at priority $1 while 4 busy loops run at priority 10.
cd /tmp
./01_tick -p "$1" > tick.log 2>&1 &
T=$!
PIDS=
for i in 1 2 3 4; do on -p 10 sh -c 'while :; do :; done' & PIDS="$PIDS $!"; done
sleep 3.2
kill -9 $PIDS $T
echo "== 01_tick at priority $1, four busy loops at priority 10"
cat tick.log
