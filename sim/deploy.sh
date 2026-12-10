#!/usr/bin/env bash
# Online copy of drone-pi on the shared EC2 host: https://pi.16-76-185-174.sslip.io
#   /             the real phone page + server.py (same files as on Gal's Pi), --enable-flight
#   /remote.html  stand-in for Gal's remote (sim/remote.py)
# Behind them: ArduPilot SITL (arducopter, our WSL build + its libs), set up like Gal's drone (test/sitl.parm).
# Usage (from WSL-capable Git Bash): bash sim/deploy.sh
set -euo pipefail
HOST=ec2-user@16.76.185.174
KEY=~/.ssh/kakabot-exchange.pem
cd "$(dirname "$0")/.."
WT=$(cygpath -w "$TEMP" 2>/dev/null || echo "$TEMP")
# 1. ArduPilot SITL bundle (binary + the exact libs it was built against)
wsl -e bash -lc 'rm -rf /tmp/ap && mkdir -p /tmp/ap/lib && cp ~/ardupilot/build/sitl/bin/arducopter /tmp/ap/ &&
  for l in $(ldd ~/ardupilot/build/sitl/bin/arducopter | grep -o "/lib[^ ]*"); do cp -L $l /tmp/ap/lib/; done &&
  cp ~/ardupilot/Tools/autotest/default_params/copter.parm /tmp/ap/'
wsl -e bash -lc "tar -czf \"\$(wslpath '$WT')/drone-pi-sim.tgz\" -C /tmp ap -C /mnt/c/dev drone-pi-control/dronepi drone-pi-control/sim drone-pi-control/test/sitl.parm"
scp -i "$KEY" -q "$TEMP/drone-pi-sim.tgz" sim/*.service sim/drone-pi.caddy "$HOST":/tmp/
ssh -i "$KEY" "$HOST" '
  set -e
  sudo mkdir -p /opt/drone-pi-sim /var/lib/drone-pi-sim && sudo chown ec2-user: /opt/drone-pi-sim /var/lib/drone-pi-sim
  rm -rf /opt/drone-pi-sim/ap /opt/drone-pi-sim/drone-pi-control && tar -xzf /tmp/drone-pi-sim.tgz -C /opt/drone-pi-sim
  [ -x /opt/drone-pi-sim/venv/bin/python ] || python3 -m venv /opt/drone-pi-sim/venv
  /opt/drone-pi-sim/venv/bin/pip -q install pymavlink numpy >/dev/null
  for s in drone-pi-sitl drone-pi-server drone-pi-remote; do sudo install -m 644 /tmp/$s.service /etc/systemd/system/$s.service; done
  sudo install -m 664 -g robotdev /tmp/drone-pi.caddy /etc/caddy/sites/drone-pi.caddy
  sudo systemctl daemon-reload
  sudo systemctl enable drone-pi-sitl drone-pi-server drone-pi-remote >/dev/null 2>&1
  sudo systemctl restart drone-pi-sitl && sleep 2 && sudo systemctl restart drone-pi-remote drone-pi-server
  sudo caddy validate --config /etc/caddy/Caddyfile --adapter caddyfile >/dev/null && sudo systemctl reload caddy
  sleep 6; curl -s -o /dev/null -w "page %{http_code}\n" http://127.0.0.1:3420/; curl -s http://127.0.0.1:3421/remote/state; echo
  free -m | sed -n 2p'
echo "https://pi.16-76-185-174.sslip.io   ·   https://pi.16-76-185-174.sslip.io/remote.html"
