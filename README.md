# drone-pi-control

A phone control page for an ArduPilot drone. The page is served by a Raspberry Pi 5 that sits on the drone.

**Safety model: the remote is always the brake.**
- The remote's mode switch decides who flies. **GUIDED** means the Pi is in control. **ALT_HOLD** or **LOITER** means the pilot flies by hand.
- The Pi never arms, never disarms, and never changes the flight mode. The one exception is LAND, and only when the pilot presses the land button.
- When the switch is not on GUIDED, every button is grey and the Pi refuses all commands.
- If the phone disconnects, the Pi sends a single "hold position" command and then does nothing. It never tries to land on its own.
- **The switch on the remote decides.** Phone commands work only while the remote's mode switch is on Pi (GUIDED); switching back gives the remote control at once. A read-only test mode is optional: the small link at the bottom of the phone page (saved on the Pi), or start the server with `--test-mode`.
- **Black box:** every armed flight is recorded to `~/flights/<date-time>.tlog`. The file holds all MAVLink traffic plus every command the Pi sent. It opens in Mission Planner and MAVExplorer.

## Wiring (Pi 5 ↔ flight controller)
| Pi 5 | FC (a free UART, e.g. TELEM2) |
|---|---|
| pin 8 (GPIO14, TX) | RX |
| pin 10 (GPIO15, RX) | TX |
| pin 6 (GND) | GND |

Power the Pi from a separate 5V/5A BEC. The FC's 5V pad is not enough for it.

ArduPilot parameters for that UART (replace `x` with the port number):
`SERIALx_PROTOCOL=2` (MAVLink2), `SERIALx_BAUD=921`.

Remote: put one switch on `FLTMODE_CH`, with **ALT_HOLD/LOITER** on one side and **GUIDED** on the other.

## Install (once, with the Pi on a home Wi-Fi)
```bash
curl -sL https://raw.githubusercontent.com/oricohen792/drone-pi-control/main/install.sh | bash
sudo reboot
```

## At the field
1. Power on the drone. The Pi starts the `drone-pi` Wi-Fi hotspot by itself. If it doesn't, run `sudo nmcli con up drone-pi`.
2. Join Wi-Fi **drone-pi** from the phone and open **http://192.168.4.1**.
3. **"בדיקה" tab:** every line should be green. That covers phone↔Pi, Pi↔FC, battery, baro, rangefinder, optical flow, position and remote. Flip the switch and check that the mode changes on the page.
4. **"טיסה" tab** (only after flight is enabled):
   1. Arm and take off by hand.
   2. Once the flow has a position, flip the switch to GUIDED.
   3. Use the buttons. Each one moves 0.5 m.
   4. To take over, flip the switch back.

Phone control is on by default. To lock the phone to test mode (buttons shown only), use the link at the bottom of the phone page; the same link turns it back on.

## Test against the ArduPilot simulator (Linux/WSL)
```bash
python3 test/sitl_test.py --arducopter ~/ardupilot/build/sitl/bin/arducopter
```
The test simulates the indoor setup with no GPS, optical flow and a downward rangefinder. It plays the pilot (arms, manual climb, flips the switch) and drives the page's API.
