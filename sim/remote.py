#!/usr/bin/env python3
"""Stand-in for Gal's remote, for the online copy of drone-pi on our server.

Holds the "pilot" MAVLink link to ArduPilot SITL (SERIAL0) and transmits RC
continuously like a real remote: channel 5 is the mode switch (low = ALT_HOLD,
high = GUIDED), channel 3 throttle. Serves remote.html and a tiny API:

  GET  /remote/state                  -> {switch, armed, alt, mode, busy}
  POST /remote {"action": ...}        arm_takeoff | switch_pi | switch_manual | land_disarm
"""
import json
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from pymavlink import mavutil

HERE = os.path.dirname(os.path.abspath(__file__))
PORT = int(os.environ.get("PORT", 3421))
SITL = os.environ.get("SITL", "tcp:127.0.0.1:5760")

R = {"mode_pwm": 1100, "thr": 1000, "arm": None, "alt": 0.0, "armed": False, "mode": None,
     "busy": "", "link": False}
lock = threading.Lock()


def link_loop():
    while True:
        try:
            m = mavutil.mavlink_connection(SITL, source_system=255)  # SYSID_MYGCS: RC override accepted
            m.wait_heartbeat(timeout=30)
            m.mav.request_data_stream_send(1, 1, mavutil.mavlink.MAV_DATA_STREAM_ALL, 5, 1)
            R["link"] = True
            while True:
                while True:
                    x = m.recv_match(blocking=False)
                    if x is None:
                        break
                    t = x.get_type()
                    if t == "HEARTBEAT" and x.get_srcSystem() == 1:
                        R["armed"] = bool(x.base_mode & 128)
                        R["mode"] = mavutil.mode_string_v10(x)
                    elif t == "LOCAL_POSITION_NED":
                        R["alt"] = -x.z
                        R["alt_src"] = "local"
                    elif t == "VFR_HUD" and R.get("alt_src") != "local":
                        R["alt"] = x.alt - 10.0  # home is at 10 m (sim/run_local.sh --home)
                with lock:
                    arm = R["arm"]; R["arm"] = None
                if arm is not None:
                    m.mav.command_long_send(1, 1, mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
                                            1 if arm else 0, 0 if arm else 21196, 0, 0, 0, 0, 0)
                m.mav.rc_channels_override_send(1, 1, 1500, 1500, R["thr"], 1500, R["mode_pwm"], 0, 0, 0)
                time.sleep(0.1)
        except Exception as e:
            R["link"] = False
            print("sitl link:", e, flush=True)
            time.sleep(3)


def arm_takeoff():
    """What Gal does by hand: switch to manual, arm, climb to ~1.2 m, hold."""
    R["busy"] = "מחמש וממריא ידנית..."
    R["mode_pwm"], R["thr"] = 1100, 1000
    time.sleep(0.5)
    for _ in range(8):
        R["arm"] = True
        time.sleep(1.5)
        if R["armed"]:
            break
    if not R["armed"]:
        R["busy"] = "החימוש נכשל – נסה שוב"
        return
    end = time.time() + 15
    R["thr"] = 1750
    while time.time() < end and R["alt"] < 1.2:
        time.sleep(0.1)
    R["thr"] = 1500
    R["busy"] = ""


def land_disarm():
    R["busy"] = "מנחית ידנית..."
    R["mode_pwm"] = 1100
    R["thr"] = 1250
    end = time.time() + 25
    while time.time() < end and R["alt"] > 0.1:
        time.sleep(0.2)
    R["thr"] = 1000
    time.sleep(2)
    R["arm"] = False
    R["busy"] = ""


class H(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def _send(self, code, body, ctype="application/json; charset=utf-8"):
        if not isinstance(body, bytes):
            body = json.dumps(body, ensure_ascii=False).encode()
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path.startswith("/remote/state"):
            return self._send(200, {"switch": "pi" if R["mode_pwm"] > 1500 else "manual", "armed": R["armed"],
                                    "alt": round(R["alt"], 2), "mode": R["mode"], "busy": R["busy"], "link": R["link"]})
        if self.path in ("/remote.html", "/remote"):
            with open(os.path.join(HERE, "remote.html"), "rb") as f:
                return self._send(200, f.read(), "text/html; charset=utf-8")
        self._send(404, {})

    def do_POST(self):
        n = int(self.headers.get("Content-Length") or 0)
        a = json.loads(self.rfile.read(n) or b"{}").get("action")
        if R["busy"] and a not in ("switch_manual",):
            return self._send(200, {"ok": False, "msg": R["busy"]})
        if a == "switch_pi":
            R["mode_pwm"] = 1800
        elif a == "switch_manual":
            R["mode_pwm"] = 1100
            if R["armed"]:
                R["thr"] = 1500  # sticks centred: hover
        elif a == "arm_takeoff":
            if R["armed"]:
                return self._send(200, {"ok": False, "msg": "כבר חמוש"})
            threading.Thread(target=arm_takeoff, daemon=True).start()
        elif a == "land_disarm":
            threading.Thread(target=land_disarm, daemon=True).start()
        else:
            return self._send(400, {"ok": False, "msg": "?"})
        self._send(200, {"ok": True})


if __name__ == "__main__":
    threading.Thread(target=link_loop, daemon=True).start()
    ThreadingHTTPServer(("127.0.0.1", PORT), H).serve_forever()
