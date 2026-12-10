#!/usr/bin/env bash
# restart only the remote stand-in of the local online copy
for p in $(pgrep -f "remote\.py$"); do kill $p; done
sleep 1
cd /tmp/drone-pi-online && PORT=3421 setsid nohup python3 /mnt/c/dev/drone-pi-control/sim/remote.py > remote.log 2>&1 < /dev/null &
