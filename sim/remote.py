#!/usr/bin/env python3
"""Stand-in for Gal's remote, for the online copy of drone-pi on our server.

Holds the "pilot" MAVLink link to ArduPilot SITL (SERIAL0) and transmits RC
continuously like a real remote: channel 5 is the mode switch (low = ALT_HOLD,
high = GUIDED), channel 3 throttle. Serves remote.html and a tiny API:

  GET  /remote/state                  -> {switch, armed, alt, mode, busy}
  POST /remote {"action": ...}        arm_takeoff | switch_pi | switch_manual | land_disarm
  POST /remote {"action": "sticks", "roll","pitch","thr","yaw": -1..1}   (mode 2; only with the switch on manual)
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
     "busy": "", "link": False, "x": 0.0, "y": 0.0, "yaw": 0.0,
     "roll": 1500, "pitch": 1500, "yawst": 1500, "stick_t": 0.0}
lock = threading.Lock()
MANUAL_AIR = 1300  # mode switch "remote" once airborne: LOITER (slot 2); on the ground 1100 = ALT_HOLD


def link_loop():
    while True:
        try:
            m = mavutil.mavlink_connection(SITL, source_system=255)  # SYSID_MYGCS: RC override accepted
            m.wait_heartbeat(timeout=30)
            m.mav.request_data_stream_send(1, 1, mavutil.mavlink.MAV_DATA_STREAM_ALL, 5, 1)
            # switch slot 2 = LOITER (stick = gentle speed, lets go = stops in place, like Gal flying indoors)
            for name, val in ((b"FLTMODE2", 5), (b"LOIT_SPEED_MS", 1.5),
                              (b"SIM_SONAR_OFFSET", 0.05)):
                m.mav.param_set_send(1, 1, name, val, mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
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
                        R["x"], R["y"] = x.x, x.y
                        R["alt_src"] = "local"
                    elif t == "PARAM_VALUE":
                        R.setdefault("params", {})[x.param_id] = x.param_value
                    elif t == "ATTITUDE":
                        R["yaw"] = x.yaw
                    elif t == "VFR_HUD" and R.get("alt_src") != "local":
                        R["alt"] = x.alt - 10.0  # home is at 10 m (sim/run_local.sh --home)
                with lock:
                    arm = R["arm"]; R["arm"] = None
                if arm is not None:
                    m.mav.command_long_send(1, 1, mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
                                            1 if arm else 0, 0 if arm else 21196, 0, 0, 0, 0, 0)
                if time.time() - R["stick_t"] > 1.0:  # sticks let go (or page closed): spring back to centre
                    R["roll"] = R["pitch"] = R["yawst"] = 1500
                    if R["armed"] and not R["busy"] and R["mode_pwm"] < 1500:
                        R["thr"] = 1500
                if not R["armed"] and not R["busy"]:
                    R["thr"] = 1000  # motors off on the ground: the pilot's throttle stick rests at the bottom
                m.mav.rc_channels_override_send(1, 1, R["roll"], R["pitch"], R["thr"], R["yawst"], R["mode_pwm"], 0, 0, 0)
                time.sleep(0.1)
        except Exception as e:
            R["link"] = False
            print("sitl link:", e, flush=True)
            time.sleep(3)


def arm_takeoff():
    """What Gal does by hand: switch to manual, arm, climb to ~1.2 m, hold."""
    R["busy"] = "ממריא..."
    R["mode_pwm"], R["thr"] = 1100, 1000
    time.sleep(0.5)
    for _ in range(8):
        R["arm"] = True
        time.sleep(1.5)
        if R["armed"]:
            break
    if not R["armed"]:
        R["busy"] = "ההמראה לא הצליחה – נסה שוב"
        return
    end = time.time() + 15
    R["thr"] = 1750
    while time.time() < end and R["alt"] < 1.2:
        time.sleep(0.1)
    R["thr"] = 1500
    R["mode_pwm"] = MANUAL_AIR
    R["busy"] = ""


def land_disarm():
    R["busy"] = "נוחת..."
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
                                    "alt": round(R["alt"], 2), "mode": R["mode"], "busy": R["busy"], "link": R["link"],
                                    "x": round(R["x"], 2), "y": round(R["y"], 2), "yaw": round(R["yaw"], 3), "params": R.get("params", {})})
        if self.path in ("/remote.html", "/remote"):
            with open(os.path.join(HERE, "remote.html"), "rb") as f:
                return self._send(200, f.read(), "text/html; charset=utf-8")
        self._send(404, {})

    def do_POST(self):
        n = int(self.headers.get("Content-Length") or 0)
        req = json.loads(self.rfile.read(n) or b"{}")
        a = req.get("action")
        if a == "sticks":
            if R["mode_pwm"] > 1500 or R["busy"] or not R["armed"]:
                return self._send(200, {"ok": False})
            pwm = lambda v: int(1500 + 400 * max(-1.0, min(1.0, float(req.get(v) or 0))))
            R["roll"], R["pitch"], R["yawst"], R["thr"] = pwm("roll"), 3000 - pwm("pitch"), pwm("yaw"), pwm("thr")
            R["stick_t"] = time.time()
            return self._send(200, {"ok": True})
        if R["busy"] and a not in ("switch_manual",):
            return self._send(200, {"ok": False, "msg": R["busy"]})
        if a == "switch_pi":
            R["mode_pwm"] = 1800
        elif a == "switch_manual":
            R["mode_pwm"] = MANUAL_AIR if R["armed"] else 1100
            if R["armed"]:
                R["thr"] = 1500  # sticks centred: hover
        elif a == "arm_takeoff":
            if R["armed"]:
                return self._send(200, {"ok": False, "msg": "הרחפן כבר באוויר"})
            threading.Thread(target=arm_takeoff, daemon=True).start()
        elif a == "land_disarm":
            threading.Thread(target=land_disarm, daemon=True).start()
        else:
            return self._send(400, {"ok": False, "msg": "?"})
        self._send(200, {"ok": True})


if __name__ == "__main__":
    threading.Thread(target=link_loop, daemon=True).start()
    ThreadingHTTPServer(("127.0.0.1", PORT), H).serve_forever()
