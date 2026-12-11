#!/usr/bin/env python3
"""drone-pi: phone control page for an ArduPilot drone, served from a Raspberry Pi.

The Pi talks to the flight controller over MAVLink (UART on the real drone,
TCP/UDP for SITL) and serves one web page that the pilot opens on the phone.

Safety model (agreed with the pilot):
  * The remote's mode switch is the brake. The Pi never changes the flight mode
    except LAND, never arms or disarms, and every flight command is refused
    unless the flight controller is in GUIDED (the pilot put it there).
  * Stage 0 (default) is read-only: flight commands are off until the server is
    started with --enable-flight.
  * If the phone stops polling while the Pi is in control, the Pi sends one
    "hold position" and then does nothing. It never tries to land on its own.

Only dependency: pymavlink (stdlib HTTP server, no Flask).
"""
import collections
import gzip
import queue
import argparse
import json
import logging
import math
import os
import subprocess
import threading
import time
import http.client
import re
import shutil
import socket
import ssl
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from pymavlink import mavutil

HERE = os.path.dirname(os.path.abspath(__file__))


class _PinnedHTTPS(http.client.HTTPSConnection):
    """HTTPS to <name>.A-B-C-D.sslip.io straight to A.B.C.D, without asking DNS (the office
    network's DNS answered with another server). The certificate is still checked for the name."""
    def connect(self):
        m = re.search(r"(\d+)-(\d+)-(\d+)-(\d+)\.sslip\.io$", self.host)
        ip = ".".join(m.groups()) if m else self.host
        sock = socket.create_connection((ip, self.port), self.timeout)
        self.sock = self._context.wrap_socket(sock, server_hostname=self.host)


class _PinnedHandler(urllib.request.HTTPSHandler):
    def https_open(self, req):
        return self.do_open(_PinnedHTTPS, req, context=self._context)


_cloud = urllib.request.build_opener(_PinnedHandler(context=ssl.create_default_context()))


CLOUD = {"via": "", "https_err": "", "http_until": 0.0}


def cloud_open(req, timeout):
    """Talk to the black-box server. First HTTPS (straight to the IP, certificate checked).
    If the network breaks that (Gal's office: "hostname mismatch"), fall back to plain HTTP on the
    server's bare IP, and keep using it for 10 minutes before trying HTTPS again.
    Only flight logs and status go this way, never commands."""
    url = req.full_url
    m = re.match(r"https://[^/]*?(\d+)-(\d+)-(\d+)-(\d+)\.sslip\.io(/.*)$", url)
    if time.time() >= CLOUD["http_until"] or not m:
        try:
            r = _cloud.open(req, timeout=timeout)
            CLOUD["via"], CLOUD["https_err"] = "https", ""
            return r
        except Exception as e:
            if not m:
                raise
            CLOUD["https_err"] = str(e)[:160]
            CLOUD["http_until"] = time.time() + 600
    plain = urllib.request.Request("http://%s%s" % (".".join(m.groups()[:4]), m.group(5)),
                                   data=req.data, method=req.get_method(), headers=dict(req.header_items()))
    r = urllib.request.urlopen(plain, timeout=timeout)
    CLOUD["via"] = "http"
    return r
STATIC = os.path.join(HERE, "static")
log = logging.getLogger("dronepi")

# EKF_STATUS_REPORT flags
EKF_ATT, EKF_VEL_H, EKF_VEL_V, EKF_POS_H_REL = 1, 2, 4, 8
EKF_POS_V_ABS, EKF_CONST_POS = 32, 128
EKF_NEEDED = EKF_ATT | EKF_VEL_H | EKF_VEL_V | EKF_POS_H_REL | EKF_POS_V_ABS

# Messages we ask the flight controller to stream, and how fast (Hz)
STREAMS = {   # learning phase: record everything useful, fast (921600 baud has room)
    "HEARTBEAT": 1, "SYS_STATUS": 2, "EXTENDED_SYS_STATE": 1, "BATTERY_STATUS": 2,
    "ATTITUDE": 25, "ATTITUDE_TARGET": 25, "RAW_IMU": 25, "SCALED_IMU2": 10, "VIBRATION": 5,
    "SERVO_OUTPUT_RAW": 25, "RC_CHANNELS": 10, "VFR_HUD": 10,
    "LOCAL_POSITION_NED": 10, "GLOBAL_POSITION_INT": 10, "POSITION_TARGET_LOCAL_NED": 5,
    "NAV_CONTROLLER_OUTPUT": 5, "EKF_STATUS_REPORT": 5,
    "DISTANCE_SENSOR": 10, "RANGEFINDER": 10, "OPTICAL_FLOW": 10, "SCALED_PRESSURE": 5,
    "ESC_TELEMETRY_1_TO_4": 5, "AHRS": 2, "AHRS2": 5, "POWER_STATUS": 1, "MEMINFO": 1,
}

STALE_S = 2.5          # a sensor older than this counts as missing
TAKEOFF_GUARD_S = 8    # motors started from the phone but not off the ground by then -> stop them
NOPOS_CLIMB_S = 30   # takeoff without a ground position: slow climb at most this long waiting for one
NOPOS_RATE = 0.1     # takeoff climb speed, m/s (Gal: 1 m in 10 s), all the way to the takeoff height
NOPOS_THRUST = 0.20  # GUIDED_NOGPS thrust at the start of the ramp (0.5 = hold height, above = climb)
NOPOS_THRUST_MAX = 0.65   # the ramp never goes above this
MODE_GUIDED, MODE_GUIDED_NOGPS = 4, 20
HOME_GROUND_CM = 5    # rangefinder at or under this = still on the floor
HOME_STEADY_M = 0.3   # the floor position counts only if it moved less than this in the 2 s before lift-off
HOME_MAX_M = 8        # never fly 'home' further than this: a jumped position must not send the drone away
ARM_GUARD_S = 10     # motors idling on the ground after ARM, waiting for the takeoff press
STATUS_REPORT_S = 60    # how often the Pi tells the server its version (when it has internet)
VERSION_CHECK_S = 300   # how often the Pi asks GitHub whether a newer version exists
GROUND_REC_MAX_S = 600  # a ground check recording (phone connected, motors off) stops after 10 min
PHONE_TIMEOUT_S = 1.5  # no poll from the phone for this long = disconnected


def pick_home(hist, ground_t):
    """Takeoff point from the positions recorded since arming: ((x, y), from_floor).
    hist = [(time, x, y), ...], last one = now (in the air, position good);
    ground_t = last time the rangefinder read 'on the floor'."""
    now, x, y = hist[-1]
    before = [h for h in hist if h[0] <= ground_t]
    if before and now - ground_t < 6:
        t0, fx, fy = before[-1]
        steady = [h for h in before if h[0] >= t0 - 2]
        spread = max(math.hypot(h[1] - fx, h[2] - fy) for h in steady)
        if t0 - steady[0][0] >= 1 and spread < HOME_STEADY_M and math.hypot(x - fx, y - fy) < 3:
            return (fx, fy), True
    return (x, y), False


class Drone:
    """Owns the MAVLink link, keeps the latest telemetry, sends commands."""

    def __init__(self, device, baud, cfg):
        self.device, self.baud, self.cfg = device, baud, cfg
        self.lock = threading.Lock()
        self.statustext_n = 0  # STATUSTEXT messages seen so far (the list keeps only the last 8)
        self.msgs = {}        # type -> (time, msg)
        self.statustext = []  # last ArduPilot text messages
        self.events = []      # what the Pi did, for the page
        self.requests = []    # every command the phone sent + the answer (shown under the buttons)
        self.mav = None
        self.target = (1, 1)
        self.last_phone = 0.0
        self.phone_was_connected = False
        self.last_move = 0.0
        self.tlog = None      # open black-box file while armed
        self.idle_at = None       # when the recording became idle (disarmed, no phone)
        self.was_armed = False
        self.tlog_t0, self.tlog_flew = 0.0, False
        self.ground_capped = False
        self.home = None      # takeoff point (local x, y), set when the drone arms
        self.pos_hist = collections.deque(maxlen=150)   # (time, x, y) while armed, before the takeoff point is set
        self.ground_t = 0     # last time the rangefinder said "on the floor"
        self.guard_id = 0     # newest motors-on-the-ground guard
        self.version = {}     # {current, latest, behind, what, checked} from version_checker
        self.climbing = False # takeoff from height 0 in progress
        self.check_version_now = False
        self.wifi = {}        # {active, hotspot, on_hotspot}, kept current by a watcher thread
        self.cloud = {}       # last report to the black-box server: {ok, at, msg}
        self.fclog_q = queue.Queue()   # LOG_ENTRY / LOG_DATA from the FC, for fclog_fetcher
        self.fclog_check = True        # look for new FC logs (at start, and after every disarm)
        self.fclog_stop = False        # stop a running download now (someone wants to arm)
        self.fclog = {}                # for the page: {state, msg}
        self.tlog_lock = threading.Lock()   # several threads write to the log
        self.params, self.fw = {}, ""       # FC parameters and firmware version
        self.params_dirty, self.params_t = False, 0.0

    # ---------- link ----------
    def connect(self):
        while True:
            try:
                log.info("connecting to %s", self.device)
                self.mav = mavutil.mavlink_connection(
                    self.device, baud=self.baud,
                    source_system=245, source_component=191)  # onboard computer, not the GCS id
                self._tap_outgoing()
                hb = self.mav.wait_heartbeat(timeout=10)
                if hb is None:
                    raise TimeoutError("no heartbeat")
                self.target = (self.mav.target_system, self.mav.target_component or 1)
                self.event("מחובר לבקר הטיסה (sys %d)" % self.target[0])
                self.request_streams()
                self.request_params()
                return
            except Exception as e:  # keep trying: the FC may still be booting
                log.warning("connect failed: %s", e)
                self.event("מחכה לבקר הטיסה...")
                time.sleep(3)

    def _tap_outgoing(self):
        """Black box: also record every MAVLink message the Pi SENDS (commands, targets, thrust)."""
        orig = self.mav.mav.send

        def send(msg, *a, **k):
            orig(msg, *a, **k)
            try:
                if self.tlog is not None and msg.get_type() != "HEARTBEAT":
                    with self.tlog_lock:
                        if self.tlog is not None:
                            self.tlog.write(int(time.time() * 1e6).to_bytes(8, "big") + bytes(msg.get_msgbuf()))
            except Exception:
                pass
        self.mav.mav.send = send

    def request_params(self):
        """Ask the FC for all its parameters and its firmware version (saved with the flights)."""
        self.params_t = time.time()
        self.mav.mav.param_request_list_send(self.target[0], self.target[1])
        self.mav.mav.command_long_send(self.target[0], self.target[1],
                                       mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE, 0, 148, 0, 0, 0, 0, 0, 0)

    def save_params(self):
        try:
            os.makedirs(self.cfg.flights_dir, exist_ok=True)
            tmp = os.path.join(self.cfg.flights_dir, "params.json.tmp")
            with open(tmp, "w", encoding="utf-8") as f:
                json.dump({"saved": time.strftime("%Y-%m-%d %H:%M:%S"), "count": len(self.params),
                           "firmware": self.fw, "params": dict(sorted(self.params.items()))}, f, indent=0)
            os.replace(tmp, os.path.join(self.cfg.flights_dir, "params.json"))
        except Exception as e:
            log.info("params not saved: %s", e)

    def request_streams(self):
        for name, hz in STREAMS.items():
            msg_id = getattr(mavutil.mavlink, "MAVLINK_MSG_ID_" + name, None)
            if msg_id is None:
                continue
            self.mav.mav.command_long_send(
                self.target[0], self.target[1],
                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                msg_id, int(1e6 / hz), 0, 0, 0, 0, 0)

    def reader(self):
        last_hb_out = last_req = 0.0
        while True:
            now = time.time()
            if now - last_hb_out > 1:  # tell the FC an onboard computer is here
                self.mav.mav.heartbeat_send(
                    mavutil.mavlink.MAV_TYPE_ONBOARD_CONTROLLER,
                    mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
                last_hb_out = now
            if now - last_req > 15:  # re-request in case the FC rebooted
                self.request_streams()
                last_req = now
            self.watchdog(now)
            m = self.mav.recv_match(blocking=True, timeout=0.2)
            if m is None:
                continue
            t = m.get_type()
            if t == "BAD_DATA":
                continue
            if t == "HEARTBEAT" and m.get_srcSystem() != self.target[0]:
                continue  # ignore other GCSs / ourselves
            if t in ("LOG_ENTRY", "LOG_DATA"):      # the FC's own log being downloaded: not part of the recording
                self.fclog_q.put(m)
                continue
            if t == "STATUSTEXT" and m.text.startswith("Arm:") and "ownloading logs" in m.text:
                # the FC refused to arm because of our download: give way at once. ("PreArm: Downloading logs"
                # is only its routine reminder every 30 s; stopping on that would never finish a download.)
                self.fclog_stop = True
            self.record(m)
            if t == "DISTANCE_SENSOR" and self.home is None and m.current_distance <= HOME_GROUND_CM:
                self.ground_t = time.time()          # still on the floor
            if t == "LOCAL_POSITION_NED" and self.home is None and self.armed():
                # the takeoff point is decided at the first moment in the air with a real position
                # (on the ground the position can be garbage: 11/12 it drifted 36 m standing still).
                # By then a manual takeoff has already drifted (11/12 flight 60: 0.93 m), so if the
                # position was steady on the floor we go back to where the drone left it.
                self.pos_hist.append((time.time(), m.x, m.y))
                ds = self.get("DISTANCE_SENSOR")
                if self._ekf_ok() and ds and ds.current_distance >= 30:
                    self.home, floor = pick_home(self.pos_hist, self.ground_t)
                    self.event("נקודת ההמראה נקבעה" + (" (המקום שבו הרחפן עזב את הרצפה)" if floor else " (בגובה 30 ס\"מ)"))
            elif t == "STATUSTEXT" and "started relative aiding" in m.text:
                self.pos_hist.clear()   # the EKF restarted its position: older points mean nothing now
                self.home = None
            if t == "PARAM_VALUE":
                self.params[m.param_id] = round(float(m.param_value), 6)
                self.params_dirty = True
            elif t == "AUTOPILOT_VERSION":
                v = m.flight_sw_version
                self.fw = "%d.%d.%d" % (v >> 24 & 255, v >> 16 & 255, v >> 8 & 255)
                self.params_dirty = True
            if self.params_dirty and now - self.params_t > 8:   # the list has finished arriving
                self.params_dirty = False
                self.params_t = now
                self.save_params()
            with self.lock:
                self.msgs[t] = (time.time(), m)
                if t == "STATUSTEXT":
                    self.statustext_n += 1
                    self.statustext = (self.statustext + [
                        time.strftime("%H:%M:%S ") + m.text])[-8:]
                    log.info("FC: %s", m.text)

    # ---------- black box ----------
    def record(self, m):
        """Write every MAVLink message to a .tlog (the black box).

        One file per session: it starts when the drone arms or when the phone connects
        (a ground check: height, lidar, flow, battery – no motors needed), and stops 10 s
        after the drone is disarmed and the phone is gone. A session that never armed is
        saved as <time>-ground.tlog and capped at GROUND_REC_MAX_S. The .tlog format
        (8-byte usec timestamp + raw packet) opens in Mission Planner, MAVExplorer and pymavlink.
        """
        now = time.time()
        if m.get_type() == "HEARTBEAT" and m.get_srcSystem() == self.target[0]:
            armed = bool(m.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            if armed and not self.was_armed:
                lp = self.get("LOCAL_POSITION_NED")
                self.home = None   # set in the air, once the position is real (see below)
                self.pos_hist.clear(); self.ground_t = 0
            if self.was_armed and not armed:
                self.fclog_check = True             # a flight just ended: its FC log is ready
            self.was_armed = armed
            phone = self.phone_was_connected and now - self.last_phone < PHONE_TIMEOUT_S
            ground_open = phone and not self.ground_capped
            if armed or ground_open:
                self.idle_at = None
                if self.tlog is None:
                    os.makedirs(self.cfg.flights_dir, exist_ok=True)
                    path = os.path.join(self.cfg.flights_dir,
                                        time.strftime("%Y%m%d-%H%M%S") + ".tlog")
                    self.tlog = open(path, "wb")
                    self.tlog_t0, self.tlog_flew = now, False
                    self.event("הקלטה התחילה: " + os.path.basename(path)
                               + ("" if armed else " (בדיקה על הקרקע)"))
                if armed:
                    self.tlog_flew = True
                elif not self.tlog_flew and now - self.tlog_t0 > GROUND_REC_MAX_S:
                    self.ground_capped = True   # until the phone reconnects or the drone arms
                    self._close_tlog()
            elif self.tlog is not None:
                if self.idle_at is None:
                    self.idle_at = now
                elif now - self.idle_at > 10:
                    self._close_tlog()
            if armed:
                self.ground_capped = False
        if self.tlog is not None:
            buf = m.get_msgbuf()
            if buf:
                with self.tlog_lock:
                    self.tlog.write(int(now * 1e6).to_bytes(8, "big") + bytes(buf))

    def _close_tlog(self):
        path = self.tlog.name
        self.tlog.close()
        self.tlog = None
        if not self.tlog_flew:   # ground check only: mark it in the name
            ground = path[:-5] + "-ground.tlog"
            try:
                os.rename(path, ground)
                path = ground
            except OSError:
                pass
        self.event("הקלטה נשמרה: " + os.path.basename(path))

    def record_command(self, text):
        """Mark Pi commands inside the flight log too (as a STATUSTEXT-like line)."""
        if self.tlog is not None:
            msg = self.mav.mav.statustext_encode(6, ("PI: " + text).encode()[:50])
            msg.pack(self.mav.mav)
            with self.tlog_lock:
                self.tlog.write(int(time.time() * 1e6).to_bytes(8, "big") + bytes(msg.get_msgbuf()))

    def log_request(self, cmd, ok, msg):
        """Every request from the phone: kept for the page, appended to requests.jsonl
        (uploaded to the black-box server with the flights) and marked in the flight log."""
        now = time.time()
        row = {"t": round(now, 3), "time": time.strftime("%H:%M:%S", time.localtime(now)),
               "cmd": cmd, "ok": ok, "msg": msg, "mode": self.mode(), "alt": self.rel_alt()}
        with self.lock:
            self.requests = (self.requests + [row])[-30:]
        try:
            os.makedirs(self.cfg.flights_dir, exist_ok=True)
            with open(os.path.join(self.cfg.flights_dir, "requests.jsonl"), "a", encoding="utf-8") as f:
                f.write(json.dumps(row, ensure_ascii=False) + "\n")
            self.record_command("REQ %s %s" % (cmd, "OK" if ok else "REFUSED"))
        except Exception:
            pass

    def event(self, text):
        try:
            self.record_command(text)
        except Exception:
            pass  # never let logging break a command
        log.info(text)
        with self.lock:
            self.events = (self.events + [time.strftime("%H:%M:%S ") + text])[-10:]

    # ---------- telemetry ----------
    def get(self, t):
        with self.lock:
            v = self.msgs.get(t)
        if not v or time.time() - v[0] > STALE_S:
            return None
        return v[1]

    def mode(self):
        hb = self.get("HEARTBEAT")
        if not hb:
            return None
        return mavutil.mode_string_v10(hb)

    def armed(self):
        hb = self.get("HEARTBEAT")
        return bool(hb and hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)

    def landed(self):
        es = self.get("EXTENDED_SYS_STATE")
        if es:
            return es.landed_state in (mavutil.mavlink.MAV_LANDED_STATE_ON_GROUND,
                                       mavutil.mavlink.MAV_LANDED_STATE_UNDEFINED)
        return not self.armed()

    def rel_alt(self):
        g = self.get("GLOBAL_POSITION_INT")
        if g:
            return g.relative_alt / 1000.0
        lp = self.get("LOCAL_POSITION_NED")
        return -lp.z if lp else None

    def state(self):
        hb = self.get("HEARTBEAT")
        ss = self.get("SYS_STATUS")
        hud = self.get("VFR_HUD")
        att = self.get("ATTITUDE")
        lp = self.get("LOCAL_POSITION_NED")
        ds = self.get("DISTANCE_SENSOR")
        of = self.get("OPTICAL_FLOW")
        ekf = self.get("EKF_STATUS_REPORT")
        rc = self.get("RC_CHANNELS")

        ekf_ok = bool(ekf and (ekf.flags & EKF_NEEDED) == EKF_NEEDED
                      and not ekf.flags & EKF_CONST_POS)
        checks = [
            ("phone", "טלפון ↔ Pi", True, "מחובר"),
            ("fc", "Pi ↔ בקר טיסה", hb is not None,
             "heartbeat תקין" if hb else "אין heartbeat"),
            ("battery", "סוללה", bool(ss and ss.voltage_battery > 0),
             "%.1fV %s" % (ss.voltage_battery / 1000.0,
                           ("%d%%" % ss.battery_remaining) if ss.battery_remaining >= 0 else "")
             if ss else "אין נתון"),
            ("baro", "ברומטר (גובה)", hud is not None,
             "%.2f מ'" % hud.alt if hud else "אין נתון"),
            ("range", "ליידר לרצפה (MTF-01)", ds is not None,
             "%.2f מ'" % (ds.current_distance / 100.0) if ds else "אין נתון"),
            ("flow", "אופטיקל פלאו", bool(of and of.quality > 0),
             "איכות %d/255" % of.quality if of else "אין נתון"),
            ("ekf", "מיקום (EKF)", ekf_ok,
             "יש מיקום" if ekf_ok else ("אין מיקום אופקי" if ekf else "אין נתון")),
            ("rc", "שלט", bool(rc and rc.rssi != 0),
             "מחובר" if rc and rc.rssi != 0 else "אין נתון"),
        ]
        mode = self.mode()
        # GUIDED_NOGPS = the Pi's own takeoff from height 0 (before the drone has a position)
        in_guided = mode in ("GUIDED", "GUIDED_NOGPS")
        why = []
        if not self.cfg.enable_flight:
            why.append("מצב בדיקה – הכפתורים מוצגים בלבד")
        if not hb:
            why.append("מחכה לבקר הטיסה")
        elif not in_guided:
            why.append("כדי לשלוט מהטלפון, העבר את המתג בשלט למצב Pi")
        if hb and not ekf_ok:
            why.append("לרחפן עוד אין מיקום על הקרקע – ההמראה מהטלפון תעלה לאט עד שיהיה")
        can_fly = not why
        # takeoff from the ground: the "no position yet" note does not block it – the flight
        # controller decides when the Pi asks it to start (its refusal reason is shown)
        no_pos = "לרחפן עוד אין מיקום על הקרקע – ההמראה מהטלפון תעלה לאט עד שיהיה"
        can_takeoff = bool(hb) and in_guided and self.cfg.enable_flight and self.landed()             and all(w == no_pos for w in why)
        return {
            "time": time.time(),
            "mode": mode, "armed": self.armed(), "landed": self.landed(),
            "in_guided": in_guided, "can_fly": can_fly, "can_takeoff": can_takeoff, "why_not": why,
            "flight_enabled": self.cfg.enable_flight,
            "sim": self.cfg.pi_name == "sim",
            "alt": self.rel_alt(),
            "pos": [round(lp.x, 2), round(lp.y, 2), round(-lp.z, 2)] if lp else None,
            "att": [round(math.degrees(att.roll), 1), round(math.degrees(att.pitch), 1),
                    round(math.degrees(att.yaw), 1)] if att else None,
            "rc": [getattr(rc, "chan%d_raw" % i) for i in range(1, 9)] if rc else None,
            "checks": [{"id": i, "name": n, "ok": ok, "text": t} for i, n, ok, t in checks],
            "statustext": list(self.statustext), "events": list(self.events),
            "requests": list(self.requests),
            "version": self.version,
            "wifi": self.wifi,
            "cloud": self.cloud,
            "fclog": self.fclog,
            "home": [round(self.home[0], 2), round(self.home[1], 2)] if self.home else None,
            "limits": {"step": self.cfg.step, "long_step": self.cfg.long_step, "max_alt": self.cfg.max_alt,
                       "min_alt": self.cfg.min_alt, "takeoff_alt": self.cfg.takeoff_alt},
        }

    # ---------- flight mode (test mode <-> phone control), switched by the pilot on the phone ----------
    def set_flight(self, on):
        """Turn the phone's flight commands on or off. Saved on the Pi, so it survives a restart
        and a software update. Back to test mode only with the motors off."""
        on = bool(on)
        if on == self.cfg.enable_flight:
            return True, "שליטה מהטלפון פעילה" if on else "מצב בדיקה – הכפתורים מוצגים בלבד"
        if not on and self.armed():
            return False, "אפשר לחזור למצב בדיקה רק כשהמנועים כבויים"
        self.cfg.enable_flight = on
        save_settings(self.cfg, {"enable_flight": on})
        self.event("שליטה מהטלפון הופעלה" if on else "חזרה למצב בדיקה")
        return True, "שליטה מהטלפון פעילה" if on else "מצב בדיקה – הכפתורים מוצגים בלבד"

    # ---------- commands ----------
    def phone_poll(self):
        self.last_phone = time.time()
        if not self.phone_was_connected:
            self.phone_was_connected = True
            self.ground_capped = False
            self.check_version_now = True
            self.event("טלפון מחובר")

    def watchdog(self, now):
        if self.phone_was_connected and now - self.last_phone > PHONE_TIMEOUT_S:
            self.phone_was_connected = False
            if self.cfg.enable_flight and self.mode() == "GUIDED" and self.armed():
                self._hold()
                self.event("הקשר עם הטלפון נקטע – הרחפן מרחף במקום")
            else:
                self.event("הקשר עם הטלפון נקטע")

    def _offset(self, fwd, right, down):
        # position offset from the current position, in the drone's body frame
        # position + "keep the heading": without the yaw the controller turns the nose toward the
        # direction of travel (at the slow indoor speed it did so on every step, in the simulator)
        mask = 0b100111111000  # use position and yaw; in a body frame yaw 0 = the current heading
        self.mav.mav.set_position_target_local_ned_send(
            0, self.target[0], self.target[1],
            mavutil.mavlink.MAV_FRAME_BODY_OFFSET_NED, mask,
            fwd, right, down, 0, 0, 0, 0, 0, 0, 0, 0)

    def _slow(self):
        """Indoors: every move the phone asks for is flown slowly (the controller's own cruise speed
        sent the real drone home at 3 m/s and past the point). Sent before each move."""
        for kind, speed in ((1, self.cfg.move_speed), (2, self.cfg.move_speed), (3, self.cfg.move_speed)):
            self.mav.mav.command_long_send(
                self.target[0], self.target[1], mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED, 0,
                kind, speed, -1, 0, 0, 0, 0)          # 1 = ground speed, 2 = climb, 3 = descent

    def _hold(self):
        self._offset(0, 0, 0)

    def _start_motors(self):
        """Ask the FC to start the motors (GUIDED, on the ground). Returns (ok, message)."""
        if self.fclog.get("state") == "downloading":     # the FC does not arm while its log is being downloaded
            self.fclog_stop = True
            time.sleep(1.0)
        n0 = self.statustext_n
        self.mav.mav.command_long_send(
            self.target[0], self.target[1],
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0)
        end = time.time() + 3
        while time.time() < end:
            time.sleep(0.1)
            if self.armed():
                self.event("המנועים הותנעו מהטלפון")
                return True, ""
        new = min(self.statustext_n - n0, len(self.statustext))
        said = " ".join(t[9:] for t in list(self.statustext)[len(self.statustext) - new:]) if new else ""
        if "Position" in said or "position" in said:
            return False, "לרחפן עוד אין מיקום על הקרקע – ההמראה הפעם מהשלט"
        if "Throttle" in said:
            return False, "הבקר מתניע רק כשסטיק הגז בשלט למטה עד הסוף – הורד אותו ונסה שוב"
        return False, "הבקר לא הסכים להתניע את המנועים" + (" (%s)" % said[:60] if said else "")

    def _set_mode(self, mode_id, timeout=2.0):
        want = {MODE_GUIDED: "GUIDED", MODE_GUIDED_NOGPS: "GUIDED_NOGPS"}[mode_id]
        self.mav.mav.set_mode_send(self.target[0],
                                   mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mode_id)
        end = time.time() + timeout
        while time.time() < end:
            if self.mode() == want:
                return True
            time.sleep(0.1)
        return False

    def _ekf_ok(self):
        ekf = self.get("EKF_STATUS_REPORT")
        return bool(ekf and (ekf.flags & EKF_NEEDED) == EKF_NEEDED and not ekf.flags & EKF_CONST_POS)

    def _arm_from_zero(self):
        """No position on the ground (floor sensor too close to read): start the motors in
        GUIDED_NOGPS, which needs no position. Returns (ok, message)."""
        if not self._set_mode(MODE_GUIDED_NOGPS):
            return False, "הבקר לא עבר למצב המראה בלי מיקום (GUIDED_NOGPS)"
        ok, why = self._start_motors()
        if not ok:
            self._set_mode(MODE_GUIDED)
            return False, why
        self.event("המנועים הותנעו בלי מיקום (GUIDED_NOGPS)")
        return True, ""

    def _climb_to_position(self):
        """Takeoff from height 0 without a position: climb gently and level in GUIDED_NOGPS until
        the floor sensor reads and the EKF has a position, then switch to GUIDED and hold.
        No position in time -> LAND. The pilot's switch takes over at any moment."""
        # level, and KEEP THE CURRENT HEADING: q=[1,0,0,0] would mean "turn to north", which made the
        # real drone twist at lift-off (11/12 flights). Heading is read once, before the climb.
        att = self.get("ATTITUDE")
        yaw = att.yaw if att else 0.0
        q = [math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)]
        mask = 0b00000111                       # ignore body rates, use attitude + thrust
        t0 = time.time()
        thrust = min(self.cfg.nopos_thrust, NOPOS_THRUST_MAX)
        lift = None                             # (time, height) when the drone left the ground
        self.climbing = True
        try:
            while time.time() - t0 < NOPOS_CLIMB_S:
                if self.mode() != "GUIDED_NOGPS" or not self.armed():
                    self.event("ההמראה בלי מיקום הופסקה (המתג בשלט או כיבוי)")
                    return
                alt = self.rel_alt()
                ds = self.get("DISTANCE_SENSOR")
                rng = ds.current_distance / 100.0 if ds else 0.0
                if self._ekf_ok() and rng >= 0.3:
                    if self._set_mode(MODE_GUIDED):
                        self._hold()
                        self.event("יש מיקום ב-%.1f מ' – עבר ל-GUIDED" % rng)
                        # finish the climb to the takeoff height at the same slow speed:
                        # velocity target straight up, then hold
                        vmask = 0b110111000111    # use velocity only
                        end = time.time() + (self.cfg.takeoff_alt / max(self.cfg.climb_rate, 0.02)) + 5
                        while time.time() < end:
                            ds = self.get("DISTANCE_SENSOR")
                            h = ds.current_distance / 100.0 if ds else 0.0
                            if h >= self.cfg.takeoff_alt - 0.05:
                                break
                            if self.mode() != "GUIDED" or not self.armed() or time.time() - self.last_move < 0.5:
                                return             # the pilot took over, or a phone command came in
                            self.mav.mav.set_position_target_local_ned_send(
                                0, self.target[0], self.target[1], mavutil.mavlink.MAV_FRAME_LOCAL_NED, vmask,
                                0, 0, 0, 0, 0, -self.cfg.climb_rate, 0, 0, 0, 0, 0)
                            time.sleep(0.2)
                        self._hold()
                        self.event("מרחף בגובה ההמראה")
                        return
                # Gal's takeoff: start low, rise quickly to "hold height" (0.5), then add thrust slowly
                # until the floor sensor shows the drone left the ground; from there follow a slow
                # climb line (NOPOS_RATE) by the height gauge: behind the line -> a bit more thrust,
                # ahead of it -> less
                now = time.time()
                if thrust < 0.5:
                    thrust += 0.01
                elif rng < 0.03:
                    thrust += 0.002
                else:
                    if lift is None:
                        lift = (now, rng)
                        self.event("התרומם – ממשיך בעלייה איטית (%.0f ס\"מ בשנייה)" % (self.cfg.climb_rate * 100))
                    err = lift[1] + self.cfg.climb_rate * (now - lift[0]) - rng
                    thrust += 0.001 if err > 0.02 else -0.002 if err < -0.02 else 0.0
                thrust = max(0.2, min(NOPOS_THRUST_MAX, thrust))
                self.mav.mav.set_attitude_target_send(
                    0, self.target[0], self.target[1], mask, q, 0, 0, 0, thrust)
                time.sleep(0.1)
            # no position: come down
            self.mav.mav.command_long_send(self.target[0], self.target[1],
                                           mavutil.mavlink.MAV_CMD_NAV_LAND, 0, 0, 0, 0, 0, 0, 0, 0)
            self.event("אין מיקום תוך %d שניות – נוחת" % NOPOS_CLIMB_S)
        finally:
            self.climbing = False

    def _stop_motors(self):
        self.mav.mav.command_long_send(
            self.target[0], self.target[1],
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 0, 0, 0, 0, 0, 0, 0)

    def _takeoff_guard(self, secs=TAKEOFF_GUARD_S):
        """Motors started from the phone: if the drone has not left the ground within
        secs, stop the motors (nobody wants props spinning on the ground).
        A newer guard (e.g. takeoff after ARM) replaces an older one."""
        self.guard_id += 1
        my = self.guard_id
        end = time.time() + secs
        while time.time() < end:
            time.sleep(0.2)
            alt = self.rel_alt()
            if my != self.guard_id or not self.armed() or (alt is not None and alt > 0.3):
                return
        if self.armed() and self.mode() in ("GUIDED", "GUIDED_NOGPS") and self.landed():
            self._stop_motors()
            self.event("לא הייתה המראה תוך %d שניות – המנועים כובו" % secs)

    def command(self, cmd, step=None):
        """Returns (ok, message). Refuses anything unsafe.

        step: move distance for forward/back/left/right – the normal step or the long step only.
        """
        st = self.state()
        if cmd in ("stop", "land") and st["mode"] == "GUIDED_NOGPS":
            # still climbing from height 0 without a position: the safe stop is to land
            self.mav.mav.command_long_send(self.target[0], self.target[1],
                                           mavutil.mavlink.MAV_CMD_NAV_LAND, 0, 0, 0, 0, 0, 0, 0, 0)
            self.event("נחיתה (עוד בלי מיקום)")
            return True, "נוחת" if cmd == "land" else "עוד אין מיקום לריחוף – נוחת"
        if cmd == "stop":  # always allowed while the Pi is in control
            if st["mode"] != "GUIDED":
                return False, "השליטה כרגע בשלט – אין צורך לעצור"
            self.last_move = time.time()    # also stops a slow takeoff climb in progress
            self._hold()
            self.event("ריחוף במקום")
            return True, "מרחף במקום"
        if not st["can_fly"] and not (cmd in ("takeoff", "arm", "disarm") and st["can_takeoff"]):
            return False, st["why_not"][0]
        if cmd == "arm":
            # start the motors on the ground (they idle slowly); takeoff is the next press
            if not st["landed"]:
                return False, "הרחפן כבר באוויר 🙂"
            if st["armed"]:
                return True, "המנועים כבר מסתובבים"
            if self._ekf_ok():
                ok, why = self._start_motors()
            else:
                ok, why = self._arm_from_zero()     # no position on the ground: GUIDED_NOGPS
            if not ok:
                return False, why
            threading.Thread(target=self._takeoff_guard, args=(ARM_GUARD_S,), daemon=True).start()
            return True, "המנועים מסתובבים – עכשיו המראה (תוך %d שניות)" % ARM_GUARD_S
        if cmd == "disarm":
            if not st["armed"]:
                return True, "המנועים כבר כבויים"
            if not st["landed"]:
                return False, "הרחפן באוויר – כדי לרדת, לחץ נחיתה"
            self.guard_id += 1
            self._stop_motors()
            self.event("המנועים כובו מהטלפון")
            return True, "המנועים כובו"
        if cmd == "takeoff":
            if not st["landed"]:
                return False, "הרחפן כבר באוויר 🙂"
            if self.climbing:
                return True, "כבר ממריא"
            if not self._ekf_ok() or st["mode"] == "GUIDED_NOGPS":
                # height 0, no position yet (floor sensor too close): climb in GUIDED_NOGPS until
                # the drone has a position, then GUIDED. The switch on the remote takes over anytime.
                if not st["armed"]:
                    ok, why = self._arm_from_zero()
                    if not ok:
                        return False, why
                elif st["mode"] != "GUIDED_NOGPS" and not self._set_mode(MODE_GUIDED_NOGPS):
                    return False, "הבקר לא עבר למצב המראה בלי מיקום"
                self.guard_id += 1                # the climb replaces the ARM guard
                threading.Thread(target=self._climb_to_position, daemon=True).start()
                self.event("המראה מגובה 0 (בלי מיקום) – מטפס עד שיש מיקום")
                return True, "ממריא לאט – עולה למטר בקצב של מטר ב-%d שניות, ואז מרחף" % round(1 / self.cfg.climb_rate)
            if not st["armed"]:
                # from the ground: the Pi starts the motors itself (the switch is already on Pi,
                # so the pilot chose this; switching back to the remote takes over at any moment)
                ok, why = self._start_motors()
                if not ok:
                    return False, why
            self.mav.mav.command_long_send(
                self.target[0], self.target[1],
                mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0,
                0, 0, 0, 0, 0, 0, self.cfg.takeoff_alt)
            self.event("המראה ל-%.1f מ'" % self.cfg.takeoff_alt)
            threading.Thread(target=self._takeoff_guard, daemon=True).start()
            return True, "ממריא ל-%.1f מ'" % self.cfg.takeoff_alt
        if cmd == "land":
            self.mav.mav.command_long_send(
                self.target[0], self.target[1],
                mavutil.mavlink.MAV_CMD_NAV_LAND, 0, 0, 0, 0, 0, 0, 0, 0)
            self.event("נחיתה")
            return True, "נוחת"
        if cmd in ("yaw_left", "yaw_right"):
            if not st["armed"] or st["landed"]:
                return False, "זמין אחרי ההמראה"
            # rotate in place, relative to the current heading; direction -1 = counter-clockwise
            self.mav.mav.command_long_send(
                self.target[0], self.target[1],
                mavutil.mavlink.MAV_CMD_CONDITION_YAW, 0,
                self.cfg.yaw_step, 30, -1 if cmd == "yaw_left" else 1, 1, 0, 0, 0)
            name = "סיבוב שמאלה" if cmd == "yaw_left" else "סיבוב ימינה"
            self.event("%s %d°" % (name, self.cfg.yaw_step))
            return True, name
        if cmd == "home":
            if not st["armed"] or st["landed"]:
                return False, "זמין אחרי ההמראה"
            lp = self.get("LOCAL_POSITION_NED")
            if not self.home or not lp:
                return False, "נקודת ההמראה לא ידועה"
            dist = math.hypot(lp.x - self.home[0], lp.y - self.home[1])
            if dist > HOME_MAX_M:
                return False, "נקודת ההמראה יוצאת %.0f מ' מכאן – המיקום כנראה קפץ, לא חוזר לבד" % dist
            # fly back to the takeoff point at the current height, slowly
            self._slow()
            att = self.get("ATTITUDE")
            mask = 0b100111111000 if att else 0b110111111000   # position + keep the current heading
            self.mav.mav.set_position_target_local_ned_send(
                0, self.target[0], self.target[1], mavutil.mavlink.MAV_FRAME_LOCAL_NED, mask,
                self.home[0], self.home[1], lp.z, 0, 0, 0, 0, 0, 0, att.yaw if att else 0, 0)
            self._slow()   # again AFTER the target: the first target after taking control resets the speed
            self.last_move = time.time()
            self.event("חזרה לנקודת ההמראה (%.1f מ')" % dist)
            return True, "חוזר לנקודת ההמראה (%.1f מ')" % dist
        moves = {"forward": (1, 0, 0), "back": (-1, 0, 0), "left": (0, -1, 0),
                 "right": (0, 1, 0), "up": (0, 0, -1), "down": (0, 0, 1)}
        if cmd in moves:
            if not st["armed"] or st["landed"]:
                return False, "זמין אחרי ההמראה"
            size = self.cfg.step
            if step is not None and cmd not in ("up", "down"):
                try:
                    if abs(float(step) - self.cfg.long_step) < 1e-6:
                        size = self.cfg.long_step
                except (TypeError, ValueError):
                    pass
            f, r, d = (v * size for v in moves[cmd])
            alt = st["alt"]
            if alt is not None and d:
                new_alt = alt - d
                if new_alt > self.cfg.max_alt:
                    return False, "זה הגובה המרבי (%.1f מ')" % self.cfg.max_alt
                if new_alt < self.cfg.min_alt:
                    return False, "זה הגובה הנמוך ביותר (%.1f מ') – כדי לנחות, לחץ נחיתה" % self.cfg.min_alt
            self._slow()
            self._offset(f, r, d)
            self._slow()   # again after the target (see "home")
            self.last_move = time.time()
            names = {"forward": "קדימה", "back": "אחורה", "left": "שמאלה",
                     "right": "ימינה", "up": "למעלה", "down": "למטה"}
            self.event("%s %.1f מ'" % (names[cmd], size))
            return True, names[cmd] if size == self.cfg.step else "%s %.0f מ'" % (names[cmd], size)
        return False, "לא זיהיתי את הפקודה"


def send_requests(cfg):
    """Post the phone-request lines not sent yet (requests.jsonl, offset in requests.sent)."""
    import urllib.request
    src = os.path.join(cfg.flights_dir, "requests.jsonl")
    mark = os.path.join(cfg.flights_dir, "requests.sent")
    try:
        size = os.path.getsize(src)
    except OSError:
        return
    try:
        done = int(open(mark).read().strip() or 0)
    except (OSError, ValueError):
        done = 0
    if size <= done:
        return
    with open(src, "rb") as f:
        f.seek(done)
        body = f.read()
    body = body[:body.rfind(b"\n") + 1]  # whole lines only
    if not body:
        return
    url = cfg.upload_url.rsplit("/", 1)[0] + "/requests?pi=" + cfg.pi_name
    try:
        req = urllib.request.Request(url, data=body, method="POST",
                                     headers={"X-Flight-Key": cfg.upload_key, "Content-Type": "application/x-ndjson"})
        with cloud_open(req, 20) as r:
            if json.loads(r.read()).get("ok"):
                open(mark, "w").write(str(done + len(body)))
    except Exception as e:
        log.info("requests upload later: %s", e)


def add_extras(cfg, tlog, out):
    """Everything else the Pi knows about this session goes up with it: the FC parameters and
    firmware (params.json) and the Pi's own log lines from that time (pi.log)."""
    try:
        pj = os.path.join(cfg.flights_dir, "params.json")
        if os.path.exists(pj):
            shutil.copy(pj, os.path.join(out, "params.json"))
        stamp = os.path.basename(tlog)[:15]                      # 20261211-151026
        start = "%s-%s-%s %s:%s:%s" % (stamp[0:4], stamp[4:6], stamp[6:8], stamp[9:11], stamp[11:13], stamp[13:15])
        end = time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(os.path.getmtime(tlog) + 20))
        lines = []
        with open(cfg.log, encoding="utf-8", errors="replace") as f:
            for line in f:
                if start <= line[:19] <= end:
                    lines.append(line)
        with open(os.path.join(out, "pi.log"), "w", encoding="utf-8") as f:
            f.writelines(lines[-5000:])
    except Exception as e:
        log.info("extras for %s: %s", tlog, e)


def uploader(drone, cfg):
    """After a flight: post each finished .tlog to the black-box server, as recorded.

    The Pi sends only what it recorded (raw.tlog, the FC parameters, its own log). Charts, events
    and the summary are made on the server from the recording, so improving them needs no update here.

    Runs forever; a flight is retried every minute until the Pi has internet
    (e.g. back on the home Wi-Fi). Uploaded files get a '<name>.uploaded' marker.
    """
    import tarfile
    import tempfile
    import urllib.request
    while True:
        time.sleep(30)
        if not cfg.upload_url:
            continue
        send_requests(cfg)
        if drone.armed() or cfg.requests_only:
            continue
        try:
            upload_fclogs(drone, cfg)
        except Exception as e:
            log.info("FC log upload later: %s", e)
        try:
            names = sorted(os.listdir(cfg.flights_dir))
        except FileNotFoundError:
            continue
        for name in names:
            src = os.path.join(cfg.flights_dir, name)
            if not name.endswith(".tlog") or os.path.exists(src + ".uploaded"):
                continue
            if drone.tlog is not None and os.path.abspath(drone.tlog.name) == os.path.abspath(src):
                continue  # still recording
            fid = "gal-" + name[:-5]
            try:
                with tempfile.TemporaryDirectory() as work:
                    if os.path.getsize(src) < 100:
                        raise ValueError("empty log")
                    os.makedirs(os.path.join(work, fid))
                    shutil.copy(src, os.path.join(work, fid, "raw.tlog"))
                    add_extras(cfg, src, os.path.join(work, fid))
                    tgz = os.path.join(work, fid + ".tgz")
                    with tarfile.open(tgz, "w:gz") as tf:
                        tf.add(os.path.join(work, fid), arcname=fid)
                    with open(tgz, "rb") as f:
                        body = f.read()
                req = urllib.request.Request(cfg.upload_url + "?id=" + fid, data=body, method="POST",
                                             headers={"X-Flight-Key": cfg.upload_key,
                                                      "Content-Type": "application/gzip"})
                with cloud_open(req, 120) as r:
                    res = json.loads(r.read())
                if res.get("ok"):
                    open(src + ".uploaded", "w").write(time.strftime("%Y-%m-%d %H:%M:%S"))
                    drone.event("טיסה %s עלתה לשרת" % fid)
                elif res.get("skip"):    # the server found nothing in it
                    open(src + ".uploaded", "w").write("skipped: %s" % res.get("error"))
            except ValueError as e:  # empty/unreadable log: mark so we don't retry forever
                open(src + ".uploaded", "w").write("skipped: %s" % e)
            except Exception as e:
                log.info("upload %s later: %s", fid, e)
                break  # no internet: try again next round


def fclog_fetcher(drone, cfg):
    """The flight controller keeps its own full log on its SD card (hundreds of samples a second,
    the EKF's inner numbers) - far more than it streams to us. After every flight, with the motors
    off, download the new log files as they are (fc-log/<session>__<number>.bin); the uploader sends
    them to the server. Nothing is processed here. Needs LOG_BACKEND_TYPE=1 on the FC.
    The FC does not arm during a download, so any wish to arm stops it at once; it resumes later."""
    d = os.path.join(cfg.flights_dir, "fc-log")
    state_f = os.path.join(d, "seen.json")
    mav = lambda: drone.mav.mav
    def drain():
        while not drone.fclog_q.empty():
            drone.fclog_q.get_nowait()
    def entries():
        drain()
        mav().log_request_list_send(drone.target[0], drone.target[1], 0, 0xffff)
        got, end = {}, time.time() + 4
        while time.time() < end:
            try:
                m = drone.fclog_q.get(timeout=0.5)
            except queue.Empty:
                continue
            if m.get_type() == "LOG_ENTRY" and m.num_logs:
                got[m.id] = m.size
                if len(got) >= m.num_logs:
                    break
        return got
    quiet_since = 0
    while True:
        time.sleep(3)
        try:
            if drone.mav is None or drone.armed() or not drone.fclog_check or cfg.requests_only:
                quiet_since = 0
                continue
            quiet_since = quiet_since or time.time()
            if time.time() - quiet_since < 8:          # let the FC close the file after the motors stop
                continue
            os.makedirs(d, exist_ok=True)
            try:
                seen = json.load(open(state_f))
            except Exception:
                seen = None
            logs = entries()
            if not logs:
                off = drone.params.get("LOG_BACKEND_TYPE") == 0
                drone.fclog = {"state": "none", "msg": "הבקר לא שומר לוג מלא (LOG_BACKEND_TYPE=0)" if off else "אין לוגים בבקר"}
                drone.fclog_check = False
                continue
            if seen is None:                           # first time: what is already on the card is not ours to fetch
                seen = {"%d:%d" % kv: "old" for kv in logs.items()}
                json.dump(seen, open(state_f, "w"))
            todo = sorted(i for i, size in logs.items() if size > 0 and "%d:%d" % (i, size) not in seen)
            tl = sorted(n for n in os.listdir(cfg.flights_dir) if n.endswith(".tlog") and "-ground" not in n)
            session = "gal-" + tl[-1][:-5] if tl else "gal-" + time.strftime("%Y%m%d-%H%M%S")
            drone.fclog_stop = False
            for i in todo:
                size, name = logs[i], "%s__%d.bin" % (session, i)
                part = os.path.join(d, "log%d.part" % i)        # kept when a download is interrupted, and continued
                ofs, last_rx, last_req = 0, time.time(), 0
                # the FC keeps writing to the same log file until it is switched off: if we already have the
                # first part of this log from an earlier flight, copy it and download only what was added
                have = [(int(k.split(":")[1]), v) for k, v in seen.items() if k.split(":")[0] == str(i) and v != "old"]
                have = [(sz, nm) for sz, nm in have if sz < size and os.path.exists(os.path.join(d, nm))
                        and os.path.getsize(os.path.join(d, nm)) == sz]
                if os.path.exists(part) and 0 < os.path.getsize(part) <= size and (not have or os.path.getsize(part) > max(have)[0]):
                    ofs = os.path.getsize(part)                  # an interrupted download of this same log: go on from there
                elif have:
                    ofs, base = max(have)
                    shutil.copy(os.path.join(d, base), part)
                elif os.path.exists(part):
                    os.remove(part)
                drain()
                with open(part, "ab" if ofs else "wb") as f:
                    while ofs < size:
                        if drone.armed() or drone.fclog_stop:
                            break
                        now = time.time()
                        if now - last_req > 2 and now - last_rx > 1.5 or last_req == 0:   # (re)ask from where we are
                            mav().log_request_data_send(drone.target[0], drone.target[1], i, ofs, size - ofs)
                            last_req = now
                        try:
                            m = drone.fclog_q.get(timeout=0.5)
                        except queue.Empty:
                            if time.time() - last_rx > 30:
                                break
                            continue
                        if m.get_type() != "LOG_DATA" or m.id != i:
                            continue
                        if m.ofs != ofs:               # a piece got lost or came twice: ask again from our position
                            if m.ofs > ofs and time.time() - last_req > 0.5:
                                mav().log_request_data_send(drone.target[0], drone.target[1], i, ofs, size - ofs)
                                last_req = time.time()
                            continue
                        if m.count == 0:
                            break
                        f.write(bytes(m.data[:m.count])); ofs += m.count; last_rx = time.time()
                        drone.fclog = {"state": "downloading", "msg": "מוריד את הלוג המלא מהבקר: %d%% (התנעה עוצרת את ההורדה)" % (100 * ofs // size)}
                mav().log_request_end_send(drone.target[0], drone.target[1])
                if ofs < size:                         # stopped: the part stays, the rest comes after the next disarm / in a while
                    drone.fclog = {"state": "waiting", "msg": "הורדת הלוג מהבקר נעצרה – תימשך כשהמנועים כבויים"}
                    break
                os.replace(part, os.path.join(d, name))
                seen["%d:%d" % (i, size)] = name
                json.dump(seen, open(state_f, "w"))
                log.info("FC log %d downloaded: %s (%d bytes)", i, name, size)
                drone.event("הלוג המלא של הבקר (%d) ירד: %.1f מ\"ב" % (i, size / 1e6))
            else:
                drone.fclog_check = False
                if drone.fclog.get("state") != "none" or todo:
                    drone.fclog = {"state": "ok", "msg": "הלוג המלא של הבקר ירד" if todo else ""}
                continue
            time.sleep(20)                             # stopped half way: wait a little, then look again
        except Exception as e:
            log.info("FC log download: %s", e)
            time.sleep(10)


def upload_fclogs(drone, cfg):
    """Send downloaded FC logs to the server, each next to its session. As they are (gzip only)."""
    d = os.path.join(cfg.flights_dir, "fc-log")
    if not os.path.isdir(d):
        return
    for name in sorted(os.listdir(d)):
        src = os.path.join(d, name)
        if not name.endswith(".bin") or os.path.exists(src + ".uploaded"):
            continue
        session, num = name[:-4].split("__")
        with open(src, "rb") as f:
            body = gzip.compress(f.read(), 6)
        req = urllib.request.Request(cfg.upload_url.rsplit("/", 1)[0] + "/fclog?id=%s&log=%s" % (session, num), data=body,
                                     method="POST", headers={"X-Flight-Key": cfg.upload_key, "Content-Type": "application/gzip"})
        with cloud_open(req, 600) as r:
            if json.loads(r.read()).get("ok"):
                open(src + ".uploaded", "w").write(time.strftime("%Y-%m-%d %H:%M:%S"))
                drone.event("הלוג המלא של הבקר עלה לשרת (%s)" % num)


def make_handler(drone, cfg):
    class H(BaseHTTPRequestHandler):
        def log_message(self, fmt, *a):
            pass

        def _send(self, code, body, ctype="application/json; charset=utf-8"):
            if isinstance(body, (dict, list)):
                body = json.dumps(body, ensure_ascii=False).encode()
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path in ("/", "/index.html"):
                with open(os.path.join(STATIC, "index.html"), "rb") as f:
                    return self._send(200, f.read(), "text/html; charset=utf-8")
            if self.path.startswith("/api/state"):
                drone.phone_poll()
                return self._send(200, drone.state())
            self._send(404, {"error": "not found"})

        def do_POST(self):
            n = int(self.headers.get("Content-Length") or 0)
            try:
                data = json.loads(self.rfile.read(n) or b"{}")
            except ValueError:
                data = {}
            if self.path == "/api/cmd":
                drone.phone_poll()
                c = str(data.get("cmd", ""))[:20]
                ok, msg = drone.command(c, data.get("step"))
                drone.log_request(c, ok, msg)
                return self._send(200, {"ok": ok, "msg": msg})
            if self.path == "/api/flight_mode":
                drone.phone_poll()
                ok, msg = drone.set_flight(data.get("on"))
                drone.log_request("flight_on" if data.get("on") else "flight_off", ok, msg)
                return self._send(200, {"ok": ok, "msg": msg})
            if self.path == "/api/wifi":
                if cfg.pi_name == "sim":
                    return self._send(200, {"ok": False, "msg": "זו הסימולציה באינטרנט – אין כאן רשת להחליף"})
                if drone.armed():
                    return self._send(200, {"ok": False, "msg": "אפשר להחליף רשת רק כשהמנועים כבויים"})
                ok, msg = wifi_switch(drone, cfg, data.get("to") == "hotspot")
                return self._send(200, {"ok": ok, "msg": msg})
            if self.path == "/api/update":
                if cfg.pi_name == "sim":
                    return self._send(200, {"ok": False, "msg": "זו הסימולציה באינטרנט – אין כאן מה לעדכן. הרחפן שלך: http://adrone.local (ב-Wi-Fi של המשרד)"})
                if drone.armed():
                    return self._send(200, {"ok": False, "msg": "אפשר לעדכן אחרי הנחיתה"})
                try:
                    r = subprocess.run(["git", "-C", os.path.dirname(HERE), "pull", "--ff-only"],
                                       capture_output=True, text=True, timeout=60)
                except subprocess.TimeoutExpired:
                    return self._send(200, {"ok": False, "msg": "העדכון לא הצליח להגיע לגיטהאב תוך דקה – בדוק שיש ל-Pi אינטרנט"})
                except Exception as e:
                    return self._send(200, {"ok": False, "msg": "העדכון נכשל: %s" % str(e)[:200]})
                try:
                    os.sync()   # the new files must be on the SD card before anyone cuts the power
                except Exception:
                    pass
                out = (r.stdout + r.stderr).strip()[-400:]
                if r.returncode == 0 and cfg.restart_cmd:
                    threading.Timer(1, lambda: os.system(cfg.restart_cmd)).start()
                return self._send(200, {"ok": r.returncode == 0, "msg": out or "אין שינוי"})
            self._send(404, {"error": "not found"})

    return H


def git(*args, timeout=30):
    r = subprocess.run(["git", "-C", os.path.dirname(HERE)] + list(args),
                       capture_output=True, text=True, timeout=timeout)
    if r.returncode != 0:
        raise RuntimeError((r.stderr or r.stdout).strip()[-200:])
    return r.stdout.strip()


def version_checker(drone, cfg):
    """Every few minutes (never while the motors run): fetch GitHub and tell the page whether
    the "עדכון תוכנה" button would bring a newer version. Nothing is installed here."""
    time.sleep(5)
    while True:
        if not drone.armed():
            try:
                cur = git("rev-parse", "--short", "HEAD")
                git("fetch", "--quiet", "origin")
                upstream = git("rev-parse", "--abbrev-ref", "--symbolic-full-name", "@{u}")
                behind = int(git("rev-list", "--count", "HEAD.." + upstream))
                latest = git("rev-parse", "--short", upstream)
                what = git("log", "-1", "--format=%s", upstream)[:90] if behind else ""
                drone.version = {"current": cur, "latest": latest, "behind": behind, "what": what,
                                 "checked": time.strftime("%H:%M")}
            except Exception as e:  # no internet / not a git checkout: say nothing new
                drone.version = dict(drone.version, error=str(e)[:120], checked=time.strftime("%H:%M"))
                log.info("version check: %s", e)
        # next check: every VERSION_CHECK_S, every 60 s while a phone is connected,
        # and right away when a phone connects (so the pilot sees a new version at once)
        drone.check_version_now = False
        t0 = time.time()
        while not drone.check_version_now:
            wait_s = 60 if drone.phone_was_connected else VERSION_CHECK_S
            if time.time() - t0 >= wait_s:
                break
            time.sleep(2)


def status_reporter(drone, cfg):
    """Once a minute, when there is internet: tell the black-box server which software version
    runs here (so the team can see whether Gal's Pi is up to date). Never blocks anything."""
    if not cfg.upload_url:
        return
    url = cfg.upload_url.rsplit("/", 1)[0] + "/status?pi=" + cfg.pi_name
    time.sleep(15)
    while True:
        try:
            v = drone.version
            body = json.dumps({"version": v.get("current"), "latest": v.get("latest"), "behind": v.get("behind"),
                               "checked": v.get("checked"), "flight_enabled": cfg.enable_flight,
                               "armed": drone.armed(), "mode": drone.mode(),
                               "phone": drone.phone_was_connected,
                               "via": CLOUD["via"], "https_err": CLOUD["https_err"]}).encode()
            req = urllib.request.Request(url, data=body, method="POST",
                                         headers={"X-Flight-Key": cfg.upload_key, "Content-Type": "application/json"})
            cloud_open(req, 10).read()
            drone.cloud = {"ok": True, "at": time.strftime("%H:%M"),
                           "msg": "" if CLOUD["via"] == "https" else "דרך עוקפת (HTTP), כי המאובטחת נכשלה ברשת הזאת"}
        except Exception as e:
            drone.cloud = {"ok": False, "at": time.strftime("%H:%M"), "msg": str(e)[:140]}
            log.info("status report later: %s", e)
        time.sleep(STATUS_REPORT_S)


def wifi_active(cfg):
    """Name of the active Wi-Fi connection ('' if unknown). Reading needs no sudo."""
    try:
        r = subprocess.run(["nmcli", "-t", "-f", "NAME,TYPE", "con", "show", "--active"],
                           capture_output=True, text=True, timeout=5)
        for line in r.stdout.splitlines():
            name, _, typ = line.rpartition(":")
            if "wireless" in typ:
                return name
    except Exception:
        pass
    return ""


def wifi_watcher(drone, cfg):
    while True:
        name = wifi_active(cfg)
        drone.wifi = {"active": name, "hotspot": cfg.hotspot, "on_hotspot": bool(name) and name == cfg.hotspot}
        time.sleep(10)


def wifi_switch(drone, cfg, to_hotspot):
    """Move the Pi between the office/home Wi-Fi and its own network (one radio: one at a time).
    Runs a moment after the answer went out, because the phone loses the Pi during the switch.
    If the office Wi-Fi is not found, NetworkManager brings the drone's own network back."""
    cmd = ["sudo", "-n", "nmcli", "con", "up" if to_hotspot else "down", cfg.hotspot]
    try:
        r = subprocess.run(["sudo", "-n", "nmcli", "-v"], capture_output=True, text=True, timeout=5)
        if r.returncode != 0:
            import getpass, shutil
            who = getpass.getuser()
            return False, ("ל-Pi אין הרשאה להחליף רשת מהדף. השירות רץ כמשתמש \"%s\", nmcli ב-%s, sudo ענה: %s\n"
                           "פעם אחת ב-SSH של ה-Pi:\n"
                           "echo \"%s ALL=(root) NOPASSWD: %s\" | sudo tee /etc/sudoers.d/drone-pi-wifi"
                           % (who, shutil.which("nmcli"), (r.stderr or r.stdout).strip()[-120:], who, shutil.which("nmcli") or "/usr/bin/nmcli"))
        r = subprocess.run(["nmcli", "-t", "-f", "NAME", "con", "show"], capture_output=True, text=True, timeout=5)
        if cfg.hotspot not in r.stdout.splitlines():
            return False, "הרשת %s לא מוגדרת על ה-Pi (מריצים שוב את install.sh)" % cfg.hotspot
    except Exception as e:
        return False, "לא הצלחתי לבדוק את הרשת: %s" % str(e)[:80]

    def go():
        drone.event("מחליף רשת: %s" % ("הרשת של הרחפן" if to_hotspot else "רשת המשרד"))
        r = subprocess.run(cmd, capture_output=True, text=True, timeout=40)
        log.info("wifi switch %s: %s %s", cmd[-2:], r.returncode, (r.stdout + r.stderr).strip()[-200:])
    threading.Timer(1.5, go).start()
    if to_hotspot:
        return True, "עובר לרשת של הרחפן. בטלפון: להתחבר ל-Wi-Fi \"%s\" ולפתוח http://192.168.4.1" % cfg.hotspot
    return True, "חוזר לרשת המשרד. בטלפון: לחזור ל-Wi-Fi של המשרד ולפתוח http://adrone.local (כחצי דקה)"


def settings_path(cfg):
    return os.path.join(cfg.flights_dir, "settings.json")


def load_settings(cfg):
    try:
        with open(settings_path(cfg), encoding="utf-8") as f:
            return json.load(f)
    except (OSError, ValueError):
        return {}


def save_settings(cfg, changes):
    data = load_settings(cfg)
    data.update(changes)
    os.makedirs(cfg.flights_dir, exist_ok=True)
    tmp = settings_path(cfg) + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(data, f)
    os.replace(tmp, settings_path(cfg))


def main():
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--device", default="/dev/ttyAMA0",
                   help="MAVLink link: /dev/ttyAMA0 on the Pi, tcp:127.0.0.1:5762 for SITL")
    p.add_argument("--baud", type=int, default=921600)
    p.add_argument("--port", type=int, default=80)
    p.add_argument("--bind", default="0.0.0.0", help="address to listen on (127.0.0.1 behind a proxy)")
    p.add_argument("--enable-flight", action="store_true",
                   help="(default now) flight commands on; the switch on the remote decides who controls")
    p.add_argument("--nopos-thrust", type=float, default=NOPOS_THRUST,
                   help="GUIDED_NOGPS thrust for takeoff from height 0 (0.5 = no climb, 0.62 = gentle climb)")
    p.add_argument("--climb-rate", type=float, default=NOPOS_RATE,
                   help="climb speed of the height-0 takeoff until there is a position, m/s")
    p.add_argument("--hotspot", default="drone-pi", help="name of the Pi's own Wi-Fi network (NetworkManager connection)")
    p.add_argument("--move-speed", type=float, default=0.5,
                   help="speed of every phone move and of return-to-takeoff, m/s")
    p.add_argument("--test-mode", action="store_true",
                   help="start read-only: the buttons are shown but send nothing")
    p.add_argument("--step", type=float, default=0.5, help="move step, m")
    p.add_argument("--long-step", type=float, default=2.0, help="long move step (phone toggle), m")
    p.add_argument("--yaw-step", type=int, default=30, help="rotate step, degrees")
    p.add_argument("--takeoff-alt", type=float, default=1.0, help="takeoff altitude, m")
    p.add_argument("--max-alt", type=float, default=3.0, help="highest allowed up-step, m")
    p.add_argument("--min-alt", type=float, default=0.5, help="lowest allowed down-step, m")
    p.add_argument("--restart-cmd", default="sudo systemctl restart drone-pi",
                   help="command run after a successful update ('' to skip)")
    p.add_argument("--log", default=os.path.expanduser("~/drone-pi.log"))
    p.add_argument("--flights-dir", default=os.path.expanduser("~/flights"),
                   help="black-box .tlog files, one per armed flight")
    p.add_argument("--upload-url", default="https://robot.16-76-185-174.sslip.io/api/flights/upload",
                   help="black-box server ('' to keep flights only on the Pi)")
    p.add_argument("--upload-key", default="drone-pi-upload")
    p.add_argument("--pi-name", default="gal", help="name of this drone in the server's request log")
    p.add_argument("--requests-only", action="store_true", help="upload the request log but not the flights")
    cfg = p.parse_args()
    cfg.enable_flight = not cfg.test_mode
    # the pilot's choice on the phone (test mode / phone control) wins over the command line
    saved = load_settings(cfg)
    if "enable_flight" in saved:
        cfg.enable_flight = bool(saved["enable_flight"])

    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(message)s",
                        handlers=[logging.StreamHandler(), logging.FileHandler(cfg.log)])
    drone = Drone(cfg.device, cfg.baud, cfg)
    drone.event("שרת עלה – %s" % ("פקודות טיסה פעילות" if cfg.enable_flight else "שלב 0, קריאה בלבד"))

    def link():
        while True:
            drone.connect()
            try:
                drone.reader()
            except Exception as e:
                log.exception("link error: %s", e)
                drone.event("החיבור לבקר נפל: %s" % e)
                time.sleep(1)

    threading.Thread(target=link, daemon=True).start()
    threading.Thread(target=uploader, args=(drone, cfg), daemon=True).start()
    threading.Thread(target=fclog_fetcher, args=(drone, cfg), daemon=True).start()
    threading.Thread(target=version_checker, args=(drone, cfg), daemon=True).start()
    threading.Thread(target=status_reporter, args=(drone, cfg), daemon=True).start()
    threading.Thread(target=wifi_watcher, args=(drone, cfg), daemon=True).start()
    srv = ThreadingHTTPServer((cfg.bind, cfg.port), make_handler(drone, cfg))
    log.info("http on :%d", cfg.port)
    srv.serve_forever()


if __name__ == "__main__":
    main()
