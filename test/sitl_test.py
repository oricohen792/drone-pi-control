#!/usr/bin/env python3
"""End-to-end test of drone-pi against ArduPilot SITL (run inside WSL/Linux).

Starts arducopter SITL (no GPS, optical flow), starts server.py against it,
then plays the pilot: arms, flips the mode switch to GUIDED via RC override,
and drives the server's HTTP API like the phone page does.

  python3 test/sitl_test.py --arducopter ~/ardupilot/build/sitl/bin/arducopter
"""
import argparse
import json
import math
import os
import shutil
import subprocess
import sys
import tempfile
import threading
import time
import urllib.request

from pymavlink import mavutil

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
PORT = 8099
results = []


def check(name, cond, detail=""):
    results.append((name, bool(cond)))
    print(("PASS " if cond else "FAIL ") + name + ("  " + detail if detail else ""), flush=True)


def api(path, data=None):
    req = urllib.request.Request("http://127.0.0.1:%d%s" % (PORT, path),
                                 data=json.dumps(data).encode() if data is not None else None,
                                 headers={"Content-Type": "application/json"})
    with urllib.request.urlopen(req, timeout=5) as r:
        return json.loads(r.read())


def state():
    return api("/api/state")


def wait(pred, timeout, every=0.3):
    end = time.time() + timeout
    while time.time() < end:
        s = state()
        if pred(s):
            return s
        time.sleep(every)
    return state()


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--arducopter", default=os.path.expanduser("~/ardupilot/build/sitl/bin/arducopter"))
    p.add_argument("--defaults", default=os.path.expanduser("~/ardupilot/Tools/autotest/default_params/copter.parm"))
    p.add_argument("--quick", action="store_true", help="only stage 0 and the height-0 takeoff (about 1.5 min)")
    args = p.parse_args()

    work = tempfile.mkdtemp(prefix="dronepi-sitl-")
    procs = []
    try:
        sitl = subprocess.Popen(
            [args.arducopter, "--model", "+", "--speedup", "1", "--wipe",
             "--defaults", args.defaults + "," + os.path.join(HERE, "sitl.parm"),
             "--home", "32.0,34.8,10,0", "--sim-address", "127.0.0.1"],
            cwd=work, stdout=open(os.path.join(work, "sitl.log"), "w"), stderr=subprocess.STDOUT)
        procs.append(sitl)
        time.sleep(4)

        # the "pilot": a second MAVLink link (SERIAL0, tcp 5760) that arms and moves the RC switch
        pilot = mavutil.mavlink_connection("tcp:127.0.0.1:5760", source_system=255)  # SYSID_MYGCS, so RC override is accepted
        pilot.wait_heartbeat(timeout=30)

        srv = subprocess.Popen(
            [sys.executable, os.path.join(ROOT, "dronepi", "server.py"),
             "--device", "tcp:127.0.0.1:5762", "--port", str(PORT), "--restart-cmd", "",
             "--log", os.path.join(work, "server.log"), "--enable-flight",
             "--flights-dir", os.path.join(work, "flights"), "--upload-url", ""],
            stdout=open(os.path.join(work, "server.out"), "w"), stderr=subprocess.STDOUT)
        procs.append(srv)

        # the "remote": transmits continuously like a real one (SITL drops an override after 3 s)
        sticks = {"mode": 1100, "thr": 1000, "arm": False}
        stop_rc = threading.Event()

        def remote():  # the only thread that touches the pilot link
            while not stop_rc.is_set():
                while True:
                    x = pilot.recv_match(blocking=False)  # drain, or SITL stalls this port
                    if x is None:
                        break
                    if x.get_type() in ("COMMAND_ACK", "STATUSTEXT"):
                        print("   pilot link:", x.get_type(), getattr(x, "text", None) or (x.command, x.result), flush=True)
                if sticks["arm"]:
                    sticks["arm"] = False
                    pilot.mav.command_long_send(pilot.target_system, pilot.target_component,
                                                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0)
                pilot.mav.rc_channels_override_send(pilot.target_system, pilot.target_component,
                                                    1500, 1500, sticks["thr"], 1500, sticks["mode"], 0, 0, 0)
                time.sleep(0.1)
        threading.Thread(target=remote, daemon=True).start()

        # the phone page polls the Pi all the time; the test does the same while the Pi flies the drone
        # (without it the Pi's "phone gone" watchdog stops every slow move after 1.5 s)
        phone = {"on": False}

        def phone_poll():
            while True:
                if phone["on"]:
                    try:
                        state()
                    except Exception:
                        pass
                time.sleep(0.4)
        threading.Thread(target=phone_poll, daemon=True).start()
        procs.append(stop_rc)

        def settle(timeout=15):
            """wait until the drone stops moving (position changes < 2 cm in 1 s)"""
            time.sleep(2)
            prev, end = state()["pos"], time.time() + timeout
            while time.time() < end:
                time.sleep(1)
                cur = state()["pos"]
                if max(abs(a - b) for a, b in zip(cur, prev)) < 0.02:
                    return cur
                prev = cur
            return prev

        def rc(mode_pwm, throttle=1000):
            # ch3 throttle, ch5 mode switch (1100 -> ALT_HOLD, 1800 -> GUIDED)
            sticks["mode"], sticks["thr"] = mode_pwm, throttle

        time.sleep(3)
        s = wait(lambda s: s["checks"][1]["ok"], 30)
        check("stage0: server sees FC heartbeat", s["checks"][1]["ok"])
        check("stage0: mode reported", s["mode"] is not None, str(s["mode"]))
        s = wait(lambda s: all(c["ok"] for c in s["checks"] if c["id"] in ("baro", "range", "flow", "battery")), 30)
        for c in s["checks"]:
            print("   check %-8s %-5s %s" % (c["id"], c["ok"], c["text"]))
        check("stage0: baro/range/flow/battery readable",
              all(c["ok"] for c in s["checks"] if c["id"] in ("baro", "range", "flow", "battery")))

        fdir = os.path.join(work, "flights")
        sys.path.insert(0, os.path.join(ROOT, "dronepi"))
        import flightlog
        if not args.quick:
            # switch on manual (ALT_HOLD): flight commands must be refused
            for _ in range(10):
                rc(1100); time.sleep(0.2)
            s = wait(lambda s: s["mode"] == "ALT_HOLD", 10)
            r = api("/api/cmd", {"cmd": "up"})
            check("refuse commands when switch is not on GUIDED", s["mode"] == "ALT_HOLD" and not r["ok"], r["msg"])
            r = api("/api/cmd", {"cmd": "takeoff"})
            check("takeoff refused while the switch is on the remote", not r["ok"], r["msg"])

            # test mode <-> phone control from the phone page (saved on the Pi)
            r = api("/api/flight_mode", {"on": False})
            s = state()
            r2 = api("/api/cmd", {"cmd": "arm"})
            saved = json.load(open(os.path.join(work, "flights", "settings.json")))
            check("phone switches to test mode: commands refused, saved on the Pi",
                  r["ok"] and not s["flight_enabled"] and not r2["ok"] and "מצב בדיקה" in r2["msg"]
                  and saved.get("enable_flight") is False, "%s / %s" % (r["msg"], r2["msg"]))
            r = api("/api/flight_mode", {"on": True})
            s = state()
            check("phone turns phone control back on", r["ok"] and s["flight_enabled"], r["msg"])

            # the pilot arms and takes off by hand in ALT_HOLD (the Pi never arms)
            for _ in range(8):  # SITL refuses for the first seconds ("Accels inconsistent")
                sticks["arm"] = True
                s = wait(lambda s: s["armed"], 4)
                if s["armed"]:
                    break
            check("pilot armed (ALT_HOLD)", s["armed"])
            end = time.time() + 20
            while time.time() < end:
                rc(1100, 1750); time.sleep(0.2)
                a = state()["alt"]
                if a is not None and a > 1.2:
                    break
            for _ in range(10):
                rc(1100, 1500); time.sleep(0.2)
            s = state()
            check("pilot climbed by hand", s["alt"] and s["alt"] > 1.0, "alt=%s" % s["alt"])

            # in the air, flow gives the EKF a position
            s = wait(lambda s: s["checks"][6]["ok"], 30)
            check("EKF has position from optical flow in the air", s["checks"][6]["ok"], s["checks"][6]["text"])

            # pilot flips the switch to GUIDED: the Pi is now in control
            for _ in range(10):
                rc(1800, 1500); time.sleep(0.2)
            s = wait(lambda s: s["mode"] == "GUIDED", 10)
            check("mode GUIDED after switch", s["mode"] == "GUIDED" and s["can_fly"], "; ".join(s["why_not"]))
            phone["on"] = True
            r = api("/api/cmd", {"cmd": "takeoff"})
            check("takeoff refused while already flying", not r["ok"], r["msg"])
            time.sleep(3)

            for cmd, idx, sign in (("right", 1, +1), ("forward", 0, +1)):
                before = state()["pos"]
                r = api("/api/cmd", {"cmd": cmd})
                after = settle()
                moved = (after[idx] - before[idx]) * sign
                # yaw 0 at home: forward = +x (north), right = +y (east)
                check("%s moves ~0.5 m" % cmd, r["ok"] and 0.3 < moved < 0.8,
                      "moved %.2f m (%s -> %s)" % (moved, before, after))

            before = state()["pos"]
            r = api("/api/cmd", {"cmd": "forward", "step": 2.0})
            after = settle()
            moved = after[0] - before[0]
            check("long step: forward moves ~2 m", r["ok"] and 1.2 < moved < 2.6, "moved %.2f m" % moved)
            r = api("/api/cmd", {"cmd": "forward", "step": 9})
            after2 = settle()
            check("odd step size falls back to 0.5 m", r["ok"] and 0.3 < after2[0] - after[0] < 0.8,
                  "moved %.2f m" % (after2[0] - after[0]))

            # like the real flight: the pilot takes over, then gives control back to the Pi, and the
            # FIRST command after that is "home" (on Gal's drone the speed limit was lost in this case)
            for _ in range(8):
                rc(1100, 1500); time.sleep(0.2)
            wait(lambda s: s["mode"] != "GUIDED", 5)
            for _ in range(8):
                rc(1800, 1500); time.sleep(0.2)
            wait(lambda s: s["mode"] == "GUIDED", 5)
            s = state()
            r = api("/api/cmd", {"cmd": "home"})
            vmax, t_end, prev = 0.0, time.time() + 6, None
            while time.time() < t_end:              # how fast does it fly home?
                q = state()["pos"]; now = time.time()
                if prev:
                    vmax = max(vmax, math.hypot(q[0] - prev[1][0], q[1] - prev[1][1]) / (now - prev[0]))
                prev = (now, q); time.sleep(0.5)
            check("home is flown slowly (limit 0.5 m/s)", 0.15 < vmax < 0.9, "fastest %.2f m/s" % vmax)
            after = settle(25)
            home = s["home"]
            off = math.hypot(after[0] - home[0], after[1] - home[1])
            dist = math.hypot(s["pos"][0] - home[0], s["pos"][1] - home[1])
            # SITL's simulated flow stops every move ~20-25% short (the 0.5 m steps too), so judge it relative
            check("home flies back to the takeoff point", r["ok"] and off < max(0.4, 0.35 * dist) and abs(after[2] - s["pos"][2]) < 0.3,
                  "%s, %.2f m from home %s, alt %.2f -> %.2f" % (r["msg"], off, home, s["pos"][2], after[2]))

            a0 = state()["alt"]
            r = api("/api/cmd", {"cmd": "up"})
            time.sleep(5)
            a1 = state()["alt"]
            check("up climbs ~0.5 m", r["ok"] and 0.3 < a1 - a0 < 0.8, "%.2f -> %.2f" % (a0, a1))

            y0 = state()["att"][2]
            r = api("/api/cmd", {"cmd": "yaw_right"})
            time.sleep(5)
            y1 = state()["att"][2]
            turn = (y1 - y0 + 180) % 360 - 180
            check("yaw_right turns ~30° clockwise", r["ok"] and 20 < turn < 40, "%.1f° -> %.1f° (%.1f°)" % (y0, y1, turn))
            r = api("/api/cmd", {"cmd": "yaw_left"})
            time.sleep(5)
            y2 = state()["att"][2]
            back = (y2 - y1 + 180) % 360 - 180
            check("yaw_left turns ~30° back", r["ok"] and -40 < back < -20, "%.1f°" % back)

            refused, lowest = None, None
            for _ in range(8):  # step down until the min-altitude guard refuses
                r = api("/api/cmd", {"cmd": "down"})
                if not r["ok"]:
                    refused = r
                    break
                time.sleep(5)
                lowest = state()["alt"]
            check("down refused below min alt (0.5 m)", refused is not None and "הנמוך ביותר" in refused["msg"]
                  and (lowest is None or lowest >= 0.45), "lowest %.2f m · %s" % (lowest or -1, refused and refused["msg"]))
            r = api("/api/cmd", {"cmd": "up"}); time.sleep(5)

            # phone disconnect: stop polling for 3 s while moving -> one hold, no landing
            phone["on"] = False
            r = api("/api/cmd", {"cmd": "forward"})
            time.sleep(3)  # nothing polls the server now
            s = state()
            check("phone disconnect -> one hold, still GUIDED and flying",
                  s["mode"] == "GUIDED" and s["alt"] > 0.4 and any("מרחף במקום" in e for e in s["events"]),
                  s["events"][-2] if len(s["events"]) > 1 else "")

            # pilot takes back control with the switch: Pi commands refused at once
            for _ in range(5):
                rc(1100, 1500); time.sleep(0.2)
            s = wait(lambda s: s["mode"] == "ALT_HOLD", 5)
            r = api("/api/cmd", {"cmd": "right"})
            check("switch back to manual -> Pi refused", s["mode"] == "ALT_HOLD" and not r["ok"], r["msg"])

            for _ in range(5):
                rc(1800); time.sleep(0.2)
            wait(lambda s: s["mode"] == "GUIDED", 5)
            r = api("/api/cmd", {"cmd": "land"})
            s = wait(lambda s: not s["armed"] or (s["alt"] is not None and s["alt"] < 0.1), 40)
            check("land", r["ok"] and (s["alt"] is None or s["alt"] < 0.2), "alt=%s mode=%s" % (s["alt"], s["mode"]))
            phone["on"] = False   # the black-box checks below need the phone gone

            # black box: the flight was recorded and converts for the flights player
            s = wait(lambda s: not s["armed"], 20)
            time.sleep(14)  # recording closes 10 s after disarm
            fdir = os.path.join(work, "flights")
            tlogs = sorted(f for f in os.listdir(fdir) if f.endswith(".tlog") and not f.endswith("-ground.tlog")) \
                if os.path.isdir(fdir) else []
            check("black box: one flight .tlog recorded", len(tlogs) == 1, str(tlogs))  # (before the phone-takeoff flight)
            if tlogs:
                sys.path.insert(0, os.path.join(ROOT, "dronepi"))
                import flightlog
                out = os.path.join(work, "converted")
                meta = flightlog.convert(os.path.join(fdir, tlogs[0]), out)
                keys = {c["key"] for c in meta["channels"]}
                ev = json.load(open(os.path.join(out, "events.json"), encoding="utf-8"))["events"]
                check("black box converts: path, alt, range, att + Pi commands",
                      {"pos.x", "alt", "range.down", "att.roll"} <= keys and "paths" in meta["extras"]
                      and any(e[1].startswith("PI: ") for e in ev),
                      "%.0f s, %d channels, %d events" % (meta["duration_s"], len(keys), len(ev)))

            # takeoff from the phone, from the ground: switch on Pi, motors off, long-press takeoff.
            # Either it takes off (the EKF kept a position on the ground) or it is refused and the
            # motors are not left running on the ground.
            for _ in range(5):
                rc(1100, 1000); time.sleep(0.2)
            for _ in range(5):
                rc(1800, 1000); time.sleep(0.2)
            s = wait(lambda s: s["mode"] == "GUIDED", 10)

            # ARM button: motors on, then DISARM (one tap) turns them off
            r = api("/api/cmd", {"cmd": "arm"})
            s = wait(lambda s: s["armed"], 5)
            check("ARM from the phone: motors start on the ground", r["ok"] and s["armed"] and s["landed"], r["msg"])
            r = api("/api/cmd", {"cmd": "disarm"})
            s = wait(lambda s: not s["armed"], 5)
            check("DISARM from the phone: motors stop", r["ok"] and not s["armed"], r["msg"])
            # ARM and no takeoff: the motors do not keep running on the ground
            r = api("/api/cmd", {"cmd": "arm"})
            t0 = time.time()
            s = wait(lambda s: not s["armed"], 25)
            check("ARM without takeoff: motors stop by themselves", r["ok"] and not s["armed"],
                  "stopped after %.0f s" % (time.time() - t0))
            # ARM, then takeoff (Gal's order)
            r = api("/api/cmd", {"cmd": "arm"})
            s = wait(lambda s: s["armed"], 5)
            time.sleep(3)
            r2 = api("/api/cmd", {"cmd": "takeoff"})
            s = wait(lambda s: s["alt"] is not None and s["alt"] > 0.7, 20)
            check("ARM then takeoff: climbs to ~1 m", r["ok"] and r2["ok"] and s["armed"] and 0.7 < s["alt"] < 1.4,
                  "%s / %s, alt=%s" % (r["msg"], r2["msg"], s["alt"]))
            r = api("/api/cmd", {"cmd": "disarm"})
            check("DISARM refused in the air", not r["ok"] and s["armed"], r["msg"])
            api("/api/cmd", {"cmd": "land"})
            s = wait(lambda s: not s["armed"], 40)
            check("land after ARM+takeoff", not s["armed"])
            for _ in range(5):
                rc(1100, 1000); time.sleep(0.2)
            for _ in range(5):
                rc(1800, 1000); time.sleep(0.2)
            s = wait(lambda s: s["mode"] == "GUIDED", 10)

            # takeoff in one press (the motors start by themselves)
            r = api("/api/cmd", {"cmd": "takeoff"})
            print("   phone takeoff from the ground:", r)
            s = wait(lambda s: s["alt"] is not None and s["alt"] > 0.7, 20)
            check("phone takeoff from the ground: motors start, climbs to ~1 m",
                  r["ok"] and s["armed"] and 0.7 < s["alt"] < 1.4, "%s, alt=%s" % (r["msg"], s["alt"]))
            api("/api/cmd", {"cmd": "land"})
            s = wait(lambda s: not s["armed"], 40)
            check("land after phone takeoff", not s["armed"])

        # height 0 like Gal's drone: the floor sensor reads 0 on the ground, so no position there.
        # ARM and takeoff from the phone still work: GUIDED_NOGPS climb until a position, then GUIDED.
        pilot.mav.param_set_send(1, 1, b"SIM_SONAR_OFFSET", 0.0, 9)
        time.sleep(1)
        for _ in range(5):
            rc(1100, 1000); time.sleep(0.2)   # flip the switch away and back: a mode change needs a switch move
        for _ in range(10):
            rc(1800, 1000); time.sleep(0.2)
        ekf_ok = lambda s: next(c["ok"] for c in s["checks"] if c["id"] == "ekf")
        s = wait(lambda s: s["mode"] == "GUIDED" and not ekf_ok(s), 60)   # the EKF drops its position
        print("   height-0 setup:", s["mode"], "ekf_ok=%s" % ekf_ok(s), s["why_not"])
        check("height 0: no position on the ground (like Gal's drone)", not ekf_ok(s), str(s["why_not"]))
        r = api("/api/cmd", {"cmd": "arm"})
        s = wait(lambda s: s["armed"], 5)
        check("height 0: ARM from the phone without a ground position", r["ok"] and s["armed"], r["msg"] + " · " + str(s["mode"]))
        r = api("/api/cmd", {"cmd": "disarm"})
        s = wait(lambda s: not s["armed"], 5)
        check("height 0: DISARM", r["ok"] and not s["armed"], r["msg"])
        r = api("/api/cmd", {"cmd": "takeoff"})
        s = wait(lambda s: s["mode"] == "GUIDED" and s["alt"] is not None and s["alt"] > 0.6, 60)
        time.sleep(4); s = state()
        check("height 0: takeoff from the phone climbs, gets a position, hovers in GUIDED",
              r["ok"] and s["armed"] and s["mode"] == "GUIDED" and 0.6 < (s["alt"] or 0) < 1.6,
              "%s · mode=%s alt=%s" % (r["msg"], s["mode"], s["alt"]))
        r = api("/api/cmd", {"cmd": "forward"})
        check("height 0: after takeoff the phone moves the drone", r["ok"], r["msg"])
        time.sleep(4)
        api("/api/cmd", {"cmd": "land"})
        s = wait(lambda s: not s["armed"], 40)
        check("height 0: land", not s["armed"])
        pilot.mav.param_set_send(1, 1, b"SIM_SONAR_OFFSET", 0.05, 9)

        if not args.quick:
            # ground check: phone connected, motors off -> a short "-ground" recording that converts
            time.sleep(14)  # let the flight recording close
            before = set(os.listdir(fdir))
            t_end = time.time() + 6
            while time.time() < t_end:
                state(); time.sleep(0.3)
            time.sleep(14)  # phone gone -> the recording closes 10 s later
            new_ground = sorted(f for f in set(os.listdir(fdir)) - before if f.endswith("-ground.tlog"))
            ok = False; info = str(new_ground)
            if new_ground:
                meta = flightlog.convert(os.path.join(fdir, new_ground[-1]), os.path.join(work, "ground"))
                keys = {c["key"] for c in meta["channels"]}
                ok = {"alt", "range.down"} <= keys and "ground check" in meta["title"]
                info = "%s, %.0f s, %s" % (new_ground[-1], meta["duration_s"], meta["title"])
            check("ground check recorded while the phone is connected (no motors)", ok, info)

            # the FC's own full log: downloaded by the Pi after the flights, as it is
            fcd = os.path.join(work, "flights", "fc-log")
            wait(lambda s: os.path.isdir(fcd) and any(n.endswith(".bin") for n in os.listdir(fcd)) and (s.get("fclog") or {}).get("state") == "ok", 240)
            bins = sorted(n for n in os.listdir(fcd) if n.endswith(".bin")) if os.path.isdir(fcd) else []
            head = open(os.path.join(fcd, bins[-1]), "rb").read(2) if bins else b""
            size = os.path.getsize(os.path.join(fcd, bins[-1])) if bins else 0
            check("the FC's full log is downloaded after the flight", head == bytes([0xA3, 0x95]) and size > 20000,
                  "%s, last %d bytes, state %s, files %s" % (bins[-1] if bins else "none", size, state().get("fclog"), [(b[-12:], os.path.getsize(os.path.join(fcd, b))) for b in bins]))
            # every file must be a whole log up to its moment: a later one starts with the earlier one
            # (only when the FC went on writing to the same log number; after a download it usually starts a new one)
            same = [b for b in bins if b.split("__")[1] == bins[-1].split("__")[1]]
            if len(same) > 1:
                a = open(os.path.join(fcd, same[0]), "rb").read(); b = open(os.path.join(fcd, same[-1]), "rb").read()
                check("a continued FC log starts with the part downloaded before", len(b) > len(a) and b[:len(a)] == a, "%d -> %d bytes" % (len(a), len(b)))
    finally:
        for pr in procs:
            if isinstance(pr, threading.Event):
                pr.set()
            else:
                pr.terminate()
        for pr in procs:
            if isinstance(pr, threading.Event):
                continue
            try:
                pr.wait(5)
            except Exception:
                pr.kill()
        print("logs in", work)

    n_ok = sum(ok for _, ok in results)
    print("\n%d/%d passed" % (n_ok, len(results)))
    sys.exit(0 if n_ok == len(results) else 1)


if __name__ == "__main__":
    main()
