#!/usr/bin/env bash
# Install / update the black-box upload service on the shared EC2 host (port 3410, service drone-flights-upload).
# The Caddy route /api/flights* -> 127.0.0.1:3410 lives in robot-car/deploy/robot.caddy (deploy-web.sh).
set -euo pipefail
HOST=ec2-user@16.76.185.174
KEY=~/.ssh/kakabot-exchange.pem
cd "$(dirname "$0")"
scp -i "$KEY" -q flights-upload.mjs drone-flights-upload.service "$HOST":/tmp/
ssh -i "$KEY" "$HOST" '
  sudo mkdir -p /opt/drone-flights
  sudo install -m 644 /tmp/flights-upload.mjs /opt/drone-flights/flights-upload.mjs
  sudo install -m 644 /tmp/drone-flights-upload.service /etc/systemd/system/drone-flights-upload.service
  sudo systemctl daemon-reload && sudo systemctl enable --now drone-flights-upload && sudo systemctl restart drone-flights-upload
  sleep 1; curl -s http://127.0.0.1:3410/api/flights/health; echo'
