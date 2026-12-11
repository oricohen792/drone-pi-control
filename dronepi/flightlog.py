#!/usr/bin/env python3
"""Black box: a drone-pi .tlog -> "flightlog v1" folder, the format our flights.html player reads.

One flight = one folder: meta.json, data.json (uniform 20 Hz channels), paths.json
(top-down path), events.json (what the Pi did + ArduPilot messages), raw.tlog.
Same channel keys as robot-car/tools/flightlog/common.py.

  python3 flightlog.py ~/flights/20261210-151200.tlog --out /tmp/out
"""
import argparse
import json
import math
import os
import shutil

import numpy as np
from pymavlink import mavutil

RATE = 20.0
CHANNELS = {
    "gyro.x": ("Roll rate", "deg/s", "gyro"), "gyro.y": ("Pitch rate", "deg/s", "gyro"), "gyro.z": ("Yaw rate", "deg/s", "gyro"),
    "att.roll": ("Roll", "deg", "att"), "att.pitch": ("Pitch", "deg", "att"), "att.yaw": ("Yaw", "deg", "att"),
    "vel.x": ("Vel X", "m/s", "vel"), "vel.y": ("Vel Y", "m/s", "vel"), "vel.z": ("Vel Z", "m/s", "vel"),
    "pos.x": ("Pos X", "m", "pos"), "pos.y": ("Pos Y", "m", "pos"), "pos.z": ("Pos Z", "m", "pos"),
    "alt": ("Altitude", "m", "alt"),
    "battery.v": ("Voltage", "V", "battery"), "battery.a": ("Current", "A", "current"),
    "rc.roll": ("Stick roll", "%", "rc"), "rc.pitch": ("Stick pitch", "%", "rc"), "rc.yaw": ("Stick yaw", "%", "rc"),
    "rc.throttle": ("Throttle", "%", "throttle"),
    "rssi": ("Link quality", "%", "rssi"),
    "range.down": ("Range down", "m", "range"),
    # learning phase: everything else the Pi can see
    "thr.out": ("Throttle out (FC)", "%", "thrust"), "cmd.thrust": ("Thrust the Pi commanded", "%", "thrust"),
    "tgt.thrust": ("Thrust target (FC)", "%", "thrust"),
    "climb": ("Climb rate", "m/s", "climb"),
    "mot.1": ("Motor 1", "pwm", "motors"), "mot.2": ("Motor 2", "pwm", "motors"),
    "mot.3": ("Motor 3", "pwm", "motors"), "mot.4": ("Motor 4", "pwm", "motors"),
    "tgt.roll": ("Roll target", "deg", "att_target"), "tgt.pitch": ("Pitch target", "deg", "att_target"),
    "tgt.yaw": ("Yaw target", "deg", "att_target"), "cmd.yaw": ("Yaw the Pi commanded", "deg", "att_target"),
    "flow.q": ("Flow quality", "0-255", "flow_q"),
    # ArduPilot's OPTICAL_FLOW message (GCS_Common.cpp send_opticalflow): flow_rate_x/y = what the sensor saw (rad/s),
    # flow_comp_m_x/y = that minus the drone's own rotation from the gyro (rad/s too, despite the field's name)
    "flow.x": ("Flow X (rotation removed)", "rad/s", "flow"), "flow.y": ("Flow Y (rotation removed)", "rad/s", "flow"),
    "flow.raw.x": ("Flow X (as the sensor saw it)", "rad/s", "flow_raw"), "flow.raw.y": ("Flow Y (as the sensor saw it)", "rad/s", "flow_raw"),
    "vibe.x": ("Vibration X", "m/s2", "vibe"), "vibe.y": ("Vibration Y", "m/s2", "vibe"), "vibe.z": ("Vibration Z", "m/s2", "vibe"),
    "ekf.pos": ("EKF has horizontal position", "0/1", "ekf"), "armed": ("Motors armed", "0/1", "ekf"),
}


def _quat_euler(q):
    w, x, y, z = q
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


def write_flight(out, meta, duration, series, extras):
    os.makedirs(out, exist_ok=True)
    t = np.arange(0, duration, 1.0 / RATE)
    cols, chans, stats = {}, [], {}
    for key, (ts, vs) in series.items():
        ts, vs = np.asarray(ts, float), np.asarray(vs, float)
        ok = np.isfinite(ts) & np.isfinite(vs)
        if ok.sum() < 2:
            continue
        v = np.round(np.interp(t, ts[ok], vs[ok]), 3)
        label, unit, group = CHANNELS[key]
        cols[key] = [float(x) for x in v]
        chans.append({"key": key, "label": label, "unit": unit, "group": group})
        stats[key] = {"min": float(v.min()), "max": float(v.max()), "mean": round(float(v.mean()), 3)}
    with open(os.path.join(out, "data.json"), "w") as f:
        json.dump({"rate_hz": RATE, "n": len(t), "cols": cols}, f, separators=(",", ":"))
    for name, obj in extras.items():
        with open(os.path.join(out, name + ".json"), "w", encoding="utf-8") as f:
            json.dump(obj, f, separators=(",", ":"), ensure_ascii=False)
    meta = dict(meta, format="flightlog-v1", rate_hz=RATE, duration_s=round(duration, 3),
                channels=chans, stats=stats, extras=sorted(extras))
    with open(os.path.join(out, "meta.json"), "w", encoding="utf-8") as f:
        json.dump(meta, f, ensure_ascii=False, indent=1)
    return meta


def convert(tlog, out, vehicle="Gal's drone (ArduPilot + Raspberry Pi 5)"):
    mlog = mavutil.mavlink_connection(tlog, dialect="ardupilotmega")
    S = {k: ([], []) for k in CHANNELS}
    path, events = [], []
    t0 = None
    last_mode = None
    last_arm = None

    def add(key, t, v):
        S[key][0].append(t); S[key][1].append(v)

    while True:
        m = mlog.recv_match()
        if m is None:
            break
        typ = m.get_type()
        if typ == "BAD_DATA":
            continue
        ts = getattr(m, "_timestamp", None)
        if ts is None:
            continue
        if t0 is None:
            t0 = ts
        t = ts - t0
        if typ == "ATTITUDE":
            add("att.roll", t, math.degrees(m.roll)); add("att.pitch", t, math.degrees(m.pitch))
            add("att.yaw", t, math.degrees(m.yaw))
            add("gyro.x", t, math.degrees(m.rollspeed)); add("gyro.y", t, math.degrees(m.pitchspeed))
            add("gyro.z", t, math.degrees(m.yawspeed))
        elif typ == "LOCAL_POSITION_NED":
            add("pos.x", t, m.x); add("pos.y", t, m.y); add("pos.z", t, -m.z)
            add("vel.x", t, m.vx); add("vel.y", t, m.vy); add("vel.z", t, -m.vz)
            path.append([round(t, 3), round(m.x, 3), round(m.y, 3)])
        elif typ == "GLOBAL_POSITION_INT":
            add("alt", t, m.relative_alt / 1000.0)
        elif typ == "SYS_STATUS":
            if m.voltage_battery > 0:
                add("battery.v", t, m.voltage_battery / 1000.0)
            if m.current_battery >= 0:
                add("battery.a", t, m.current_battery / 100.0)
        elif typ == "DISTANCE_SENSOR":
            add("range.down", t, m.current_distance / 100.0)
        elif typ == "VFR_HUD":
            add("thr.out", t, m.throttle); add("climb", t, m.climb)
        elif typ == "SERVO_OUTPUT_RAW":
            add("mot.1", t, m.servo1_raw); add("mot.2", t, m.servo2_raw)
            add("mot.3", t, m.servo3_raw); add("mot.4", t, m.servo4_raw)
        elif typ == "ATTITUDE_TARGET":
            r, p_, y = _quat_euler(m.q)
            add("tgt.roll", t, r); add("tgt.pitch", t, p_); add("tgt.yaw", t, y); add("tgt.thrust", t, m.thrust * 100)
        elif typ == "SET_ATTITUDE_TARGET":       # what the Pi itself commanded
            add("cmd.thrust", t, m.thrust * 100); add("cmd.yaw", t, _quat_euler(m.q)[2])
        elif typ == "OPTICAL_FLOW":
            add("flow.q", t, m.quality); add("flow.x", t, m.flow_comp_m_x); add("flow.y", t, m.flow_comp_m_y)
            add("flow.raw.x", t, m.flow_rate_x); add("flow.raw.y", t, m.flow_rate_y)
        elif typ == "VIBRATION":
            add("vibe.x", t, m.vibration_x); add("vibe.y", t, m.vibration_y); add("vibe.z", t, m.vibration_z)
        elif typ == "EKF_STATUS_REPORT":
            add("ekf.pos", t, 1.0 if (m.flags & 8 and not m.flags & 128) else 0.0)
        elif typ == "RC_CHANNELS":
            pct = lambda pwm: (pwm - 1500) / 5.0
            add("rc.roll", t, pct(m.chan1_raw)); add("rc.pitch", t, pct(m.chan2_raw))
            add("rc.throttle", t, (m.chan3_raw - 1000) / 10.0); add("rc.yaw", t, pct(m.chan4_raw))
            if m.rssi not in (0, 255):
                add("rssi", t, m.rssi / 2.54)
        elif typ == "HEARTBEAT" and m.get_srcSystem() == 1:
            arm = bool(m.base_mode & 128)
            add("armed", t, 1.0 if arm else 0.0)
            if arm != last_arm:
                if last_arm is not None:
                    events.append([round(t, 3), "ARMED" if arm else "DISARMED"])
                last_arm = arm
            mode = mavutil.mode_string_v10(m)
            if mode != last_mode:
                events.append([round(t, 3), "mode " + mode])
                last_mode = mode
        elif typ == "STATUSTEXT":
            # read the text bytes from the raw packet: pymavlink decodes char[50] as ASCII and loses
            # the Hebrew (UTF-8) that the Pi writes; a cut last character is dropped
            txt = None
            try:
                buf = bytes(m.get_msgbuf())
                hdr = 10 if buf[0] == 0xFD else 6
                payload = buf[hdr:hdr + buf[1]]           # buf[1] = payload length (zeros trimmed in v2)
                txt = payload[1:51].split(b"\0", 1)[0].decode("utf-8", "ignore")
            except Exception:
                pass
            if not txt:
                txt = m.text if isinstance(m.text, str) else m.text.decode("utf-8", "replace")
            events.append([round(t, 3), txt.rstrip("\x00")])

    if t0 is None:
        raise ValueError("empty log")
    duration = max((v[0][-1] for v in S.values() if v[0]), default=0.0)
    series = {k: v for k, v in S.items() if len(v[0]) >= 2}
    fid = "gal-" + os.path.splitext(os.path.basename(tlog))[0]
    stamp = os.path.splitext(os.path.basename(tlog))[0]
    date = "%s-%s-%s %s:%s" % (stamp[0:4], stamp[4:6], stamp[6:8], stamp[9:11], stamp[11:13]) if len(stamp) >= 13 else None
    pi_cmds = sum(1 for e in events if e[1].startswith("PI: "))
    meta = {
        "id": fid,
        "title": ("Gal's drone – ground check %s" if stamp.endswith("-ground") else "Gal's drone – Pi flight %s")
                 % (date or stamp),
        "summary": ("Ground check on the drone's Raspberry Pi (phone connected, motors off): height, lidar, flow, "
                    "battery. %d Pi commands, %d events." if stamp.endswith("-ground") else
                    "Real flight recorded on the drone's Raspberry Pi (drone-pi). %d Pi commands, %d events. "
                    "Path = ArduPilot local position (optical flow).") % (pi_cmds, len(events)),
        "source": "drone-pi black box (.tlog, MAVLink)",
        "vehicle": vehicle, "date": date,
        "video": None,
        "sensors_short": "ArduPilot EKF (optical flow MTF-01 + baro) · down rangefinder · battery · remote",
        "control": "pilot + Pi (GUIDED)",
        "device": {"log_file": os.path.basename(tlog)},
        # for the sessions grid on flights.html (one row per phone connection / flight)
        "kind": "ground" if stamp.endswith("-ground") else "flight",
        "pi_cmds": pi_cmds,
        "max_alt": round(max(S["alt"][1]), 2) if S["alt"][1] else None,
        "modes": sorted({e[1][5:] for e in events if e[1].startswith("mode ")}),
    }
    extras = {"events": {"note": "t (s), text. 'PI: ' = command from the phone page", "events": events}}
    if len(path) >= 2:
        extras["paths"] = {"note": "x (north), y (east) in metres; ArduPilot local position from optical flow",
                           "baseline": path, "vo": [], "slam": []}
    meta = write_flight(out, meta, duration, series, extras)
    shutil.copy(tlog, os.path.join(out, "raw.tlog"))
    return meta


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("tlog")
    p.add_argument("--out", required=True)
    a = p.parse_args()
    m = convert(a.tlog, a.out)
    print(m["id"], "%.1f s" % m["duration_s"], len(m["channels"]), "channels")
