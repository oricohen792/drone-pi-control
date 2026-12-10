#!/usr/bin/env bash
# Run the online copy on this PC (WSL): ArduPilot SITL + the real server.py + the remote stand-in.
# Exposed at https://pi.16-76-185-174.sslip.io through an ssh reverse tunnel (sim/tunnel.sh, from Windows).
set -u
ROOT=/mnt/c/dev/drone-pi-control
W=/tmp/drone-pi-online; mkdir -p "$W"; cd "$W"
~/ardupilot/build/sitl/bin/arducopter --model + --wipe \
  --defaults ~/ardupilot/Tools/autotest/default_params/copter.parm,$ROOT/test/sitl.parm \
  --home 32.0,34.8,10,0 > sitl.log 2>&1 &
sleep 3
PORT=3421 python3 $ROOT/sim/remote.py > remote.log 2>&1 &
sleep 2
python3 $ROOT/dronepi/server.py --device tcp:127.0.0.1:5762 --port 3420 --enable-flight \
  --upload-url "" --restart-cmd "" --log $W/server.log --flights-dir $W/flights > server.out 2>&1 &
wait
