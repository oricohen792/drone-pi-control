#!/usr/bin/env bash
# Expose the local online copy (sim/run_local.sh) at https://pi.16-76-185-174.sslip.io (Caddy -> 3420/3421 on EC2).
exec ssh -i ~/.ssh/kakabot-exchange.pem -N -o ServerAliveInterval=30 -o ExitOnForwardFailure=yes \
  -R 127.0.0.1:3420:127.0.0.1:3420 -R 127.0.0.1:3421:127.0.0.1:3421 ec2-user@16.76.185.174
