#!/usr/bin/env bash
# drone-pi installer for Raspberry Pi 5 (Raspberry Pi OS Bookworm, 64-bit).
# Run once, with the Pi on a home Wi-Fi that has internet:
#   curl -sL <raw url of this file> | bash
# What it does:
#   1. installs git + python3-pymavlink
#   2. enables the UART on GPIO14/15 (/dev/ttyAMA0) and turns off the serial console
#   3. clones/updates this repo to ~/drone-pi-control
#   4. creates the "drone-pi" Wi-Fi hotspot (phone connects to it, page at http://192.168.4.1)
#   5. installs a systemd service so the server starts on every boot (stage 0, read-only)
set -euo pipefail

REPO_URL="${REPO_URL:-https://github.com/oricohen792/drone-pi-control.git}"
DIR="$HOME/drone-pi-control"
SSID="${SSID:-drone-pi}"
WIFI_PASS="${WIFI_PASS:-dronepi123}"

echo "== 1/5 packages"
sudo apt-get update -y
sudo apt-get install -y git python3-pip python3-numpy
sudo apt-get install -y python3-pymavlink || sudo pip3 install --break-system-packages pymavlink

echo "== 2/5 UART (GPIO14 TX pin 8, GPIO15 RX pin 10)"
sudo raspi-config nonint do_serial_cons 1   # no login console on the UART
sudo raspi-config nonint do_serial_hw 0     # UART hardware on
CFG=/boot/firmware/config.txt
grep -q '^dtparam=uart0=on' "$CFG" || echo 'dtparam=uart0=on' | sudo tee -a "$CFG" >/dev/null

echo "== 3/5 code"
if [ -d "$DIR/.git" ]; then git -C "$DIR" pull --ff-only; else git clone "$REPO_URL" "$DIR"; fi

echo "== 4/5 hotspot '$SSID'"
if ! nmcli -t -f NAME con show | grep -qx "$SSID"; then
  sudo nmcli con add type wifi ifname wlan0 con-name "$SSID" autoconnect yes ssid "$SSID" \
    802-11-wireless.mode ap 802-11-wireless.band bg ipv4.method shared ipv4.addresses 192.168.4.1/24 \
    wifi-sec.key-mgmt wpa-psk wifi-sec.psk "$WIFI_PASS"
  # keep the home Wi-Fi as a fallback for updates: hotspot has lower priority
  sudo nmcli con modify "$SSID" connection.autoconnect-priority -10
fi

echo "== 5/5 service"
sudo tee /etc/systemd/system/drone-pi.service >/dev/null <<EOF
[Unit]
Description=drone-pi phone control page
After=network.target

[Service]
User=$USER
WorkingDirectory=$DIR
# phone control on (the switch on the remote decides). Read-only start: add --test-mode
ExecStart=/usr/bin/python3 $DIR/dronepi/server.py --device /dev/ttyAMA0 --baud 921600 --port 80
AmbientCapabilities=CAP_NET_BIND_SERVICE
Restart=always
RestartSec=2

[Install]
WantedBy=multi-user.target
EOF
echo "$USER ALL=(root) NOPASSWD: /usr/bin/systemctl restart drone-pi" | sudo tee /etc/sudoers.d/drone-pi >/dev/null
# the phone page may switch the Pi between the office Wi-Fi and its own network
echo "$USER ALL=(root) NOPASSWD: /usr/bin/nmcli" | sudo tee /etc/sudoers.d/drone-pi-wifi >/dev/null
sudo systemctl daemon-reload
sudo systemctl enable --now drone-pi

cat <<EOF

Done. Reboot once so the UART change takes effect:  sudo reboot
At the field: turn on the hotspot   sudo nmcli con up $SSID
Phone: join Wi-Fi "$SSID" (password $WIFI_PASS), open http://192.168.4.1
Logs: journalctl -u drone-pi -f     (or ~/drone-pi.log)
EOF
