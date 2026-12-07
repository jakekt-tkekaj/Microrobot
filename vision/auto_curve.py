#!/usr/bin/env python3
"""
Automatic steering (yaw) characterisation + curve test for the magnetic strip, top camera.

All hands-off (ESC/Q or Ctrl-C stops at once; every exit sends "0000"). Every experiment starts by
driving the strip back to --home with closed-loop point-to-point navigation (yaw to aim, roll the
learned distance, re-measure). A keep-out circle round the magnet axis stops any roll that gets too
close (the strip is pulled toward the axis and merges with the dark magnet spot in the image).
Yaw: the bottom servo is a 270-deg positional servo that the firmware centres on every port open, so
yaw 0 = servo centre at each start and the range is +/-135 (commands stay within --yaw-limit). The
last strip position is kept in yaw_state.json (used to escape if the strip starts hidden), the steering model (heading vs yaw, refit
after every straight roll) in steer_model.json.

  1. Heading map: at each --yaws offset (open-loop yaw at 45 deg/s) roll UP for --probe-s, measure the
     rolling direction, then navigate home.
     Gives rolling heading vs commanded yaw (expected slope +/-1 deg/deg) and yaw repeatability.
  2. Curves: hold UP and, part-way through, also hold RIGHT (then LEFT) for --turn-s; logs the x-y path.
     Gives the turn radius / heading-rate response; afterwards the reverse manoeuvre brings the strip back.

  3. Waypoint square (--square mm) around home: the steering + distance models driving a planned path.

  .venv/bin/python auto_curve.py              # real hardware (close gimbal_control*.py and strip_tracker.py first)
  .venv/bin/python auto_curve.py --sim        # synthetic strip

Logs: logs/autocurve_<stamp>_frames.csv, _summary.json, .mp4, _plot.png
"""
import argparse
import csv
import glob
import json
import math
import threading
import time

import cv2
import numpy as np

import strip_tracker as st
from auto_roll import RollModel, HERE, set_pitch_speed
from platform_io import find_arduino, open_camera, cam_backend, boost_priority

CENTER_PREF = False                # pick UP/DOWN so the yaw stays nearest the servo centre (set from --no-center)
YAW_RATE = 45.0                    # deg/s, gimbal_control.py
YAW_HALF = 135.0                   # 270-deg positional servo, firmware clamps 0..270 around a 135 start
C_PATH = (80, 220, 255)


class Keys:
    """Four independent keys, each with its own auto-release timer; state sent at 50 Hz as 'LRUD'."""
    ORDER = "LRUD"

    def __init__(self, dry=False, pitch_pct=75):
        self.until = {k: None for k in self.ORDER}      # None = released, inf = held until released
        self.lock = threading.Lock()
        self.ser = None
        if not dry:
            import serial
            self.ser = serial.Serial(find_arduino(), 115200, timeout=0)
            time.sleep(2.0)
            print("pitch speed:", set_pitch_speed(self.ser, pitch_pct), flush=True)
            for c in ("A020\n", "Y045\n"):                         # firmware v3: 2.0 FS/s spin ramp, 45 deg/s yaw
                self.ser.write(c.encode("ascii")); time.sleep(0.05)
        self.yaw = 0.0                                  # integrated commanded yaw, deg (RIGHT = +)
        self.yaw_rate = YAW_RATE                        # deg/s, firmware v3 "Ynnn"
        self.pitch = pitch_pct / 100.0                  # spin magnitude, firmware v3 "Pnnnn"
        self.cmdq = []
        self.alive = True
        self.t = threading.Thread(target=self._loop, daemon=True)
        self.t.start()

    def state(self):
        now = time.perf_counter()
        with self.lock:
            for k, u in self.until.items():
                if u is not None and now >= u:
                    self.until[k] = None
            return {k: int(self.until[k] is not None) for k in self.ORDER}

    def _loop(self):
        tp = time.perf_counter()
        while self.alive:
            s = self.state()
            now = time.perf_counter()
            self.yaw = min(max(self.yaw + self.yaw_rate * (s["R"] - s["L"]) * (now - tp), -YAW_HALF), YAW_HALF)
            tp = now
            if self.ser:
                with self.lock:
                    q, self.cmdq = self.cmdq, []
                for c in q:
                    self.ser.write(c.encode("ascii"))
                if self.ser.in_waiting:
                    self.ser.read(self.ser.in_waiting)            # discard the board's confirmations
                self.ser.write(("".join(str(s[k]) for k in self.ORDER) + "\n").encode("ascii"))
            time.sleep(0.02)

    def set_pitch(self, frac):
        """firmware v3: spin magnitude (0-1) used while UP/DOWN is held; ramped on the board"""
        frac = float(min(max(frac, 0.0), 1.0))
        if abs(frac - self.pitch) >= 0.01:
            self.pitch = frac
            with self.lock:
                if self.ser: self.cmdq.append(f"P{int(round(frac * 1000)):04d}\n")

    def set_yaw_rate(self, dps):
        dps = float(min(max(round(dps), 5), 90))
        if abs(dps - self.yaw_rate) >= 3:
            self.yaw_rate = dps
            with self.lock:
                if self.ser: self.cmdq.append(f"Y{int(dps):03d}\n")

    def press(self, key, seconds=None):
        with self.lock:
            self.until[key] = math.inf if seconds is None else time.perf_counter() + seconds

    def release(self, key=None):
        with self.lock:
            for k in (self.ORDER if key is None else key):
                self.until[k] = None

    @property
    def active(self):
        return any(self.state().values())

    def close(self):
        self.release()
        time.sleep(0.1)
        self.alive = False
        self.t.join(timeout=1)
        if self.ser:
            self.ser.write(b"0000\n")
            self.ser.flush()
            self.ser.close()


class SimPlant:
    """Synthetic strip: rolls at k mm/s along heading h0 + yaw (UP) / opposite (DOWN)."""

    def __init__(self, keys, mm_per_px, k=(3.2, 4.2), h0=80.0, tau=0.15):
        self.keys, self.s, self.k, self.h0, self.tau = keys, mm_per_px, k, h0, tau
        self.pos = np.array([-3.0, 3.0])
        self.v = 0.0
        self.t = time.perf_counter()

    def read(self):
        now = time.perf_counter()
        dt, self.t = now - self.t, now
        s = self.keys.state()
        d = s["U"] - s["D"]
        sp = getattr(self.keys, "pitch", 0.75) / 0.75                # speed follows the commanded spin (v3)
        self.v += ((self.k[0] if d > 0 else self.k[1]) * d * sp - self.v) * min(1.0, dt / self.tau)
        h = math.radians(self.h0 - self.keys.yaw)
        self.pos += np.array([math.cos(h), math.sin(h)]) * self.v * dt * (1 + np.random.normal(0, 0.03))
        img = np.full((720, 1280, 3), 225, np.uint8)
        c = np.array([640, 360]) + np.array([self.pos[0], -self.pos[1]]) / self.s
        cv2.fillPoly(img, [cv2.boxPoints(((float(c[0]), float(c[1])), (34, 30), 20.0)).astype(np.int32)], (25, 25, 25))
        time.sleep(1 / 30)
        return True, img


def fit_circle(P):
    A = np.column_stack([2 * P[:, 0], 2 * P[:, 1], np.ones(len(P))])
    b = (P ** 2).sum(1)
    (cx, cy, c), *_ = np.linalg.lstsq(A, b, rcond=None)
    r = math.sqrt(max(c + cx * cx + cy * cy, 0))
    return np.array([cx, cy]), r, float(np.sqrt(np.mean((np.linalg.norm(P - [cx, cy], axis=1) - r) ** 2)))


class SteerModel:
    """Rolling heading under UP vs commanded yaw: h = h0 + s*yaw (deg, camera frame), least squares over
    every observed straight roll (map probes and navigation legs), so it keeps learning. DOWN = h + 180."""

    def __init__(self, path):
        self.path = path
        self.pts = json.loads(path.read_text())["points"] if path.exists() else []

    def fit(self):
        """Circular regression: headings wrap at 360, so search the slope, take the circular-mean offset,
        then refine by least squares on the residuals unwrapped around that line."""
        if len(self.pts) < 2:
            return -1.0, 86.0
        P = np.array(self.pts[-60:])
        y, h = P[:, 0], np.radians(P[:, 1])
        best = None
        for s in np.r_[np.linspace(-1.4, -0.6, 81), np.linspace(0.6, 1.4, 81)]:
            r = h - np.radians(s) * y
            o = math.atan2(np.sin(r).mean(), np.cos(r).mean())
            cost = np.sum(1 - np.cos(r - o))
            if best is None or cost < best[0]:
                best = (cost, s, math.degrees(o))
        _, s, o = best
        hd = np.degrees(h)
        hd = hd + 360 * np.round(((s * y + o) - hd) / 360)
        s, o = np.polyfit(y, hd, 1) if np.ptp(y) > 20 else (s, o)
        return float(s), float(o)

    def add(self, yaw, heading_up):
        self.pts.append([round(float(yaw), 2), round(float(heading_up), 2)])
        self.path.write_text(json.dumps({"points": self.pts, "fit": self.fit()}, indent=1))

    def choose(self, heading, yaw_now, limit):
        """(direction, yaw) for a heading: UP or DOWN, with the yaw inside +/-limit (the mapped range,
        where the linear model holds; with |slope| ~ 1 one of the two always fits), nearest yaw_now."""
        s, o = self.fit()
        per = 360.0 / abs(s)
        c = []
        for d in (1, -1):
            hu = heading if d > 0 else heading - 180.0
            y0 = (hu - o) / s
            for n in range(-3, 4):
                y = y0 + n * per
                if abs(y) <= limit:
                    c.append((abs(y) if CENTER_PREF else abs(y - yaw_now), d, y))
        if not c:
            return 1, self.yaw_for(heading, 1, 0.0)
        _, d, y = min(c)
        return d, y

    def yaw_for(self, heading, direction, yaw_now):
        """Commanded yaw that makes `direction` (+1 UP / -1 DOWN) roll along `heading`, nearest to yaw_now."""
        s, o = self.fit()
        hu = heading if direction > 0 else heading - 180.0
        y = (hu - o) / s
        per = 360.0 / abs(s)
        return y + per * round((yaw_now - y) / per)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--probe-s", type=float, default=1.2, help="UP roll per heading probe, s")
    ap.add_argument("--yaws", default="0,45,90,-45,-90,0", help="yaw offsets for the heading map, deg")
    ap.add_argument("--curve-s", type=float, default=5.0, help="UP hold for each curve, s")
    ap.add_argument("--turn-s", type=float, default=4.0, help="time for the 90 deg closed-loop turn, s (the strip turns ~25 deg/s at most)")
    ap.add_argument("--turn-at", type=float, default=0.6, help="start the yaw this long into the curve, s")
    ap.add_argument("--home", default="0,0", help="home point x,y (mm); every experiment starts here")
    ap.add_argument("--square", type=float, default=5.0, help="side of the waypoint square demo, mm (0 = skip)")
    ap.add_argument("--keepout", type=float, default=0.0, help="stop a roll if the strip gets this close to the magnet axis (origin), mm (0 = off; near the axis is fine with the paper cover)")
    ap.add_argument("--edge-margin", type=float, default=90, help="stop the spin when the strip is this close to the camera frame edge (or the ROI), px")
    ap.add_argument("--max-excursion", type=float, default=16.0, help="stop if the strip goes this far from home, mm")
    ap.add_argument("--yaw-limit", type=float, default=100.0, help="never command yaw beyond +/- this (deg)")
    ap.add_argument("--yaw-step", type=float, default=5.0, help="yaw in taps of at most this many deg")
    ap.add_argument("--yaw-pause", type=float, default=0.15, help="pause between yaw taps, s")
    ap.add_argument("--center", dest="center", action="store_true",
                    help="re-centre yaw after homing (only near the dish centre) and prefer yaws near the servo centre")
    ap.add_argument("--center-r", type=float, default=3.0, help="turning the magnet on the spot is allowed only within this radius of the centre, mm")
    ap.add_argument("--max-spot-yaw", type=float, default=30.0, help="largest on-the-spot yaw turn, deg; bigger heading changes are made while spinning")
    ap.add_argument("--return-tol", type=float, default=2.5,
                    help="after a probe/curve, return by reversing the spin; re-home with yaw only if still this far off, mm (0 = always re-home)")
    ap.add_argument("--no-pursuit", dest="pursuit", action="store_false",
                    help="old open-loop moves (yaw, then roll) instead of spin + yaw taps together")
    ap.add_argument("--pitch-speed", type=int, default=40, help="base magnet spin speed, %% of full (slower = finer control)")
    ap.add_argument("--pitch-min", type=float, default=20.0, help="adaptive spin never goes below this, %% of full")
    ap.add_argument("--yaw-rate-move", type=float, default=30.0, help="yaw rate for repositioning taps, deg/s")
    ap.add_argument("--yaw-rate-min", type=float, default=12.0, help="adaptive steering yaw rate floor, deg/s")
    ap.add_argument("--reverse-deg", type=float, default=135.0, help="moving this far off the wanted heading: reverse the spin")
    ap.add_argument("--pursuit-goto", action="store_true",
                    help="also drive point-to-point legs with spin + yaw together (default: aim in taps, then roll)")
    ap.add_argument("--tap-period", type=float, default=0.04, help="closed-loop steering: min time between yaw taps, s")
    ap.add_argument("--steer-gain", type=float, default=0.8, help="closed-loop steering gain (fraction of heading error per tap)")
    ap.add_argument("--deadband", type=float, default=6.0, help="closed-loop steering: ignore heading errors below this, deg")
    ap.add_argument("--axis-offset", type=float, default=90.0,
                    help="assumed rolling dir minus strip principal axis (deg, mod 180) until learned from rolls")
    ap.add_argument("--skip-map", action="store_true")
    ap.add_argument("--skip-curves", action="store_true")
    ap.add_argument("--cam", type=int, default=0)
    ap.add_argument("--sim", action="store_true")
    a = ap.parse_args()
    boost_priority()
    global CENTER_PREF
    CENTER_PREF = a.center

    view = dict(st.load_settings()["top"])
    if a.sim:
        view.update(mm_per_px=0.1, origin=[640, 360], roi=None)
    ys_path = HERE / ("yaw_state_sim.json" if a.sim else "yaw_state.json")
    steer = SteerModel(HERE / ("steer_model_sim.json" if a.sim else "steer_model.json"))
    roll = RollModel()
    keys = Keys(dry=a.sim, pitch_pct=a.pitch_speed)
    TSCALE = 75.0 / a.pitch_speed            # roll/steer models were learned at 75 %; slower spin = longer holds
    # The Arduino resets when the port opens and its firmware then centres the 270-deg yaw servo
    # (yawAngle = 135), so commanded yaw 0 = servo centre at every start; limits are +/-135.
    keys.yaw = 0.0
    cap = SimPlant(keys, view["mm_per_px"]) if a.sim else open_camera(a.cam)
    if not a.sim:
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
    tr = st.Tracker(25)
    stamp = time.strftime("%Y%m%d_%H%M%S") + ("_sim" if a.sim else "")
    base = st.LOGDIR / f"autocurve_{stamp}"
    flog = open(f"{base}_frames.csv", "w", newline="")
    fw = csv.writer(flog)
    fw.writerow(["wall_time", "t", "phase", "L", "R", "U", "D", "yaw_cmd_deg", "found", "x_mm", "y_mm", "goal_x", "goal_y",
                 "strip_axis_deg", "plane_vs_strip_deg", "h_des_deg", "h_meas_deg", "pitch_cmd", "yaw_rate_dps"])
    win = "auto curve"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO)
    home = np.array([float(v) for v in a.home.split(",")])
    S = {"phase": "", "msg": "", "vw": None, "lost": None, "abort": False, "goal": None,
         "axh": [], "axis": None, "h_des": None, "h_meas": None}
    AX = {"off": []}            # learned (rolling heading - strip principal axis), mod 180, from straight rolls

    def wrap180(x):
        return (x + 180.0) % 360.0 - 180.0

    def axmean(vals):
        """circular mean of axis angles (mod 180) via doubled angles"""
        if not vals:
            return None
        c = sum(math.cos(math.radians(2 * v)) for v in vals); s_ = sum(math.sin(math.radians(2 * v)) for v in vals)
        return math.degrees(math.atan2(s_, c)) / 2.0

    def roll_dir():
        """strip rolling direction (mod 180) = axis + learned offset; None until known"""
        if S["axis"] is None:
            return None
        off = axmean(AX["off"]) if len(AX["off"]) >= 2 else a.axis_offset
        return (S["axis"] + off) % 180.0

    def plane_heading():
        sl, o = steer.fit()
        return o + sl * keys.yaw
    trail = []
    t0 = time.perf_counter()
    res = {"heading_map": [], "curves": [], "nav": []}

    def save_yaw():
        ys_path.write_text(json.dumps({"yaw_deg": round(keys.yaw, 2), "last_xy": S.get("last"),
                                       "note": "yaw at exit, for reference only: the Arduino re-centres yaw on every port open"}))

    def stop(msg):
        keys.release()
        S["abort"] = True
        S["msg"] = msg
        print(msg, flush=True)

    def frame():
        ok, img = cap.read()
        if not ok:
            return None
        r = tr.measure(img, view, "top")
        p = None if r["robot"] is None else np.array(r["robot"]["w"], float)
        now = time.perf_counter()
        if p is None:
            S["lost"] = S["lost"] or now
            if now - S["lost"] > (1.5 if keys.active else 5.0):
                stop("STOPPED: strip lost")
        else:
            S["lost"] = None
            S["last"] = [round(float(p[0]), 3), round(float(p[1]), 3)]
            S["axh"].append((now, float(r["robot"]["heading"])))
            S["axh"] = [h for h in S["axh"] if h[0] > now - 0.6]
            S["axis"] = axmean([h[1] for h in S["axh"]])
            trail.append(p)
            del trail[:-900]
            s_ = keys.state()
            px_ = r["robot"]["px"]
            H_, W_ = img.shape[:2]
            roi_ = view.get("roi")
            x0_, y0_, x1_, y1_ = (roi_[0][0], roi_[0][1], roi_[1][0], roi_[1][1]) if roi_ else (0, 0, W_ - 1, H_ - 1)
            near_edge = min(px_[0] - x0_, x1_ - px_[0], px_[1] - y0_, y1_ - px_[1]) < a.edge_margin
            if near_edge and (s_["U"] or s_["D"]) and np.linalg.norm(p - home) > S.get("rh0", 0) + 0.2:
                keys.release("UD")                                   # moving outward near the frame edge: stop
                S["msg"] = "frame limit: strip near the camera edge, spin stopped"
            S["rh0"] = float(np.linalg.norm(p - home))
            if (s_["U"] or s_["D"]) and np.linalg.norm(p) < a.keepout \
                    and np.linalg.norm(p) < S.get("r0", 1e9) - 0.3:      # only stop rolls heading inward
                keys.release("UD")
                S["msg"] = "keep-out: too close to the magnet axis, roll stopped"
            if np.linalg.norm(p - home) > a.max_excursion:
                stop("STOPPED: excursion limit")
        out = st.render(img, r, "top", 2, [], False, False, view, "", 0)
        fr = r["fr"]
        if a.keepout > 0:
            cv2.circle(out, tuple(map(int, fr.to_px(np.zeros(2))[0])), int(a.keepout / view["mm_per_px"]), (90, 90, 200), 1, cv2.LINE_AA)
        H_, W_ = out.shape[:2]
        cv2.rectangle(out, (int(a.edge_margin), int(a.edge_margin)), (int(W_ - a.edge_margin), int(H_ - a.edge_margin)), (90, 90, 200), 1)
        if len(trail) > 1:
            cv2.polylines(out, [fr.to_px(np.array(trail)).astype(np.int32)], False, C_PATH, 2, cv2.LINE_AA)
        if S["goal"] is not None:
            g = tuple(map(int, fr.to_px(S["goal"])[0]))
            cv2.drawMarker(out, g, (90, 200, 90), cv2.MARKER_CROSS, 18, 2)
        s = keys.state()
        lines = [S["phase"], f"yaw (commanded) {keys.yaw:+6.1f} deg   keys " + (" ".join(k for k in "LRUD" if s[k]) or "-")]
        sf = steer.fit()
        lines.append(f"steering model: heading = {sf[1]:.1f} {sf[0]:+.3f} x yaw  ({len(steer.pts)} rolls)")
        rd = roll_dir()
        if rd is not None:
            lines[-1] += f"   strip roll dir {rd:.0f}, magnet plane off by {wrap180(2 * (plane_heading() - rd)) / 2:+.0f} deg"
        for i, t in enumerate(lines):
            st.put(out, t, (12, out.shape[0] - 98 + 24 * i), 0.55, st.C_TEXT)
        if S["msg"]:
            st.put(out, S["msg"], (12, out.shape[0] - 16), 0.6, C_PATH)
        if S["vw"] is None:
            S["vw"] = cv2.VideoWriter(f"{base}.mp4", cv2.VideoWriter_fourcc(*"mp4v"), 15, (out.shape[1], out.shape[0]))
        S["vw"].write(out)
        cv2.imshow(win, out)
        if (cv2.waitKey(1) & 0xFF) in (27, ord("q"), ord("Q")):
            stop("STOPPED by user")
        gl = S["goal"]
        fw.writerow([f"{time.time():.4f}", f"{now - t0:.4f}", S["phase"], s["L"], s["R"], s["U"], s["D"],
                     f"{keys.yaw:.2f}", int(p is not None), "" if p is None else f"{p[0]:.3f}",
                     "" if p is None else f"{p[1]:.3f}", "" if gl is None else f"{gl[0]:.2f}", "" if gl is None else f"{gl[1]:.2f}",
                     "" if S["axis"] is None else f"{S['axis']:.1f}",
                     "" if roll_dir() is None else f"{wrap180(2 * (plane_heading() - roll_dir())) / 2:.1f}",
                     "" if S["h_des"] is None else f"{S['h_des']:.1f}", "" if S["h_meas"] is None else f"{S['h_meas']:.1f}",
                     f"{keys.pitch:.3f}", f"{keys.yaw_rate:.0f}"])
        return p

    def run_until_idle():
        while keys.active and not S["abort"]:
            frame()

    def settle(seconds=0.7, timeout=4.0):
        ts = time.perf_counter()
        buf = []
        while not S["abort"]:
            p = frame()
            if p is not None:
                buf.append((time.perf_counter(), p))
            buf = [b for b in buf if b[0] > time.perf_counter() - seconds]
            el = time.perf_counter() - ts
            if el > seconds and len(buf) >= 3:
                P = np.array([b[1] for b in buf])
                if np.ptp(P, axis=0).max() < 0.6 or el > timeout:
                    return P.mean(0)
            if el > timeout + 3:
                stop("STOPPED: strip not visible")
        return None

    def yaw_to(target):
        """Yaw in small, fast taps (--yaw-step deg each, --yaw-pause s between) instead of one long hold:
        on the 6 Dec rig a long continuous yaw swing jerked the strip before the magnet spun."""
        d = target - keys.yaw
        keys.set_yaw_rate(a.yaw_rate_move)
        while abs(d) > 0.5 and not S["abort"]:
            step = min(abs(d), a.yaw_step)
            keys.press("R" if d > 0 else "L", step / keys.yaw_rate)
            run_until_idle()
            t_p = time.perf_counter()
            while time.perf_counter() - t_p < a.yaw_pause and not S["abort"]:
                frame()
            d = target - keys.yaw
        save_yaw()

    def roll_(direction, seconds):
        """Straight roll at the current yaw; returns (start, end) and teaches the steering model."""
        p0 = settle(0.4, 2.0)
        if p0 is None:
            return None, None
        ax0 = S["axis"]
        S["r0"] = float(np.linalg.norm(p0))
        keys.press("U" if direction > 0 else "D", seconds)
        run_until_idle()
        S["r0"] = 1e9
        p1 = settle()
        if p1 is not None and np.linalg.norm(p1 - p0) > 0.8 and (a.keepout <= 0 or min(np.linalg.norm(p0), np.linalg.norm(p1)) > a.keepout + 1):
            d = p1 - p0
            h = math.degrees(math.atan2(d[1], d[0])) + (0 if direction > 0 else 180)
            steer.add(keys.yaw, h)
            if ax0 is not None and np.linalg.norm(d) > 1.5:
                AX["off"].append((math.degrees(math.atan2(d[1], d[0])) - ax0) % 180.0)
                AX["off"] = AX["off"][-12:]
        return p0, p1

    def align_to_strip(heading_goal=None):
        """Yaw (in taps, nearest the servo centre) so the magnet's spin plane is parallel to the strip's
        rolling direction. Returns the direction (+1 UP / -1 DOWN) that rolls closest to heading_goal."""
        settle(0.4, 2.0)
        rd = roll_dir()
        if rd is None:
            return None
        cands = []
        for hroll in (rd, rd + 180.0):
            d, y = steer.choose(hroll, keys.yaw, a.yaw_limit)
            mv = hroll if d > 0 else hroll + 180.0                    # actual motion heading of that choice
            for dd, mvv in ((d, mv), (-d, mv + 180.0)):
                cost = 0 if heading_goal is None else abs(wrap180(mvv - heading_goal))
                cands.append((cost, abs(y), dd, y, mvv))
        cost, _, d, y, mv = min(cands)
        S["phase"] = f"align magnet plane to strip (roll dir {rd:.0f} deg), yaw {y:+.0f}"
        yaw_to(y)
        return d

    def motion_heading(window=0.45, min_mm=0.35):
        if len(S["tp"]) < 3:
            return None
        tn = S["tp"][-1][0]
        pts = [q for q in S["tp"] if q[0] >= tn - window]
        if len(pts) < 3:
            return None
        dv = pts[-1][1] - pts[0][1]
        if np.linalg.norm(dv) < min_mm:
            return None
        return math.degrees(math.atan2(dv[1], dv[0]))

    def drive(direction, seconds, h_des_fn=None, goal=None, tol=0.7):
        """Spin the magnet (UP/DOWN) and steer with small yaw taps AT THE SAME TIME. Every --tap-period the
        measured motion heading is compared with the wanted heading (toward `goal`, or h_des_fn(t)) and yaw
        is nudged by at most --yaw-step deg. If the strip moves the wrong way (error > --reverse-deg twice
        in a row) the spin is REVERSED instead of turning the magnet on the spot."""
        sl, _ = steer.fit()
        S["tp"] = []; S["h_start"] = None; S["dpath"] = []
        S["r0"] = float(np.linalg.norm(S["last"])) if S.get("last") else 1e9
        spin = "U" if direction > 0 else "D"
        keys.press(spin, seconds)
        ts = time.perf_counter(); t_tap = ts; t_end = ts + seconds; bad = 0; flips = 0; best = 1e9
        base = a.pitch_speed / 100.0; pmin = a.pitch_min / 100.0; boost = 1.0; t_moved = ts
        keys.set_pitch(base)
        while keys.active and not S["abort"]:
            p = frame()
            now = time.perf_counter()
            if p is not None:
                S["tp"].append((now, p.copy()))
                S["tp"] = S["tp"][-40:]
                S["dpath"].append((now - ts, keys.yaw, float(p[0]), float(p[1])))
            t = now - ts
            hd = None
            if goal is not None:
                if p is not None:
                    e = goal - p
                    dn = float(np.linalg.norm(e))
                    best = min(best, dn)
                    if dn <= tol or (dn > best + 1.5 and t > 1.0):   # arrived, or overshooting: stop the spin
                        keys.release("UD")
                        break
                    hd = math.degrees(math.atan2(e[1], e[0]))
            elif h_des_fn is not None:
                hd = h_des_fn(t)
            S["h_des"] = hd
            hm = motion_heading()
            S["h_meas"] = hm
            if hm is not None and S["h_start"] is None:
                S["h_start"] = hm
            # adaptive spin: slow while the heading is off (lets the yaw catch up), slow near the goal,
            # nudge up if the strip stalls
            if hm is not None:
                t_moved = now
            elif now - t_moved > 0.9 and (keys.state()["U"] or keys.state()["D"]):
                boost = min(boost + 0.15, 1.8); t_moved = now
            sc = 1.0
            if hd is not None and hm is not None:
                sc = min(max(1.0 - abs(wrap180(hd - hm)) / 120.0, 0.0), 1.0)
            if goal is not None and p is not None:
                sc *= min(max(float(np.linalg.norm(goal - p)) / 3.0, 0.5), 1.0)
            keys.set_pitch(max(pmin, base * sc) * boost)
            S["pitch"] = keys.pitch
            if hd is None or hm is None or now - t_tap < a.tap_period:
                continue
            err = wrap180(hd - hm)
            if abs(err) > a.reverse_deg and flips < 3:
                bad += 1
                if bad >= 3:                                   # wrong way: reverse the spin, don't turn
                    keys.release("UD")
                    direction = -direction
                    spin = "U" if direction > 0 else "D"
                    keys.press(spin, max(t_end - now, 0.3))
                    S["tp"] = []; bad = 0; flips += 1; t_tap = now + 0.25
                    S["msg"] = f"wrong way: spin reversed ({spin})"
                continue
            bad = 0
            if abs(err) < a.deadband:
                continue
            dyaw = float(np.clip(a.steer_gain * err / sl, -a.yaw_step, a.yaw_step))
            if abs(keys.yaw + dyaw) > a.yaw_limit:
                continue
            keys.set_yaw_rate(min(max(abs(err) * 0.8, a.yaw_rate_min), 45.0))   # adaptive yaw rate
            keys.press("R" if dyaw > 0 else "L", abs(dyaw) / keys.yaw_rate)
            t_tap = now + abs(dyaw) / keys.yaw_rate
        S["r0"] = 1e9
        S["h_des"] = S["h_meas"] = None
        keys.set_pitch(a.pitch_speed / 100.0)
        save_yaw()
        return settle()

    def speed_ratio():
        """T_down / T_up for the same distance (DOWN rolls faster on this rig)."""
        fu, fd = roll.fit(+1), roll.fit(-1)
        return 1.0 if not (fu and fd) else float(np.clip(fu[0] / fd[0], 0.5, 2.0))

    def back_home(p_end):
        """Return by reversing the magnet spin (no yaw turn on the spot); goto() only if still far off."""
        S["phase"] = "return: reverse spin"
        if p_end is not None and a.return_tol > 0:
            p = settle(0.4, 2.0)
            if p is not None and np.linalg.norm(home - p) <= a.return_tol:
                print(f"return: reverse spin left the strip {np.linalg.norm(home - p):.2f} mm from home (no yaw)", flush=True)
                return p
        return goto(home, label="home")

    def goto(goal, tol=0.7, max_legs=8, step=5.0, label="goto"):
        """Point-to-point: turn (yaw) so UP or DOWN points at the goal, whichever needs less yaw,
        roll the model distance (capped at `step`), re-measure, repeat."""
        S["goal"] = np.array(goal, float)
        legs = []
        for leg in range(max_legs):
            if S["abort"]:
                break
            p = settle(0.4, 2.0)
            if p is None:
                break
            e = S["goal"] - p
            dist = float(np.linalg.norm(e))
            if dist <= tol:
                break
            hdg = math.degrees(math.atan2(e[1], e[0]))
            spot_ok = float(np.linalg.norm(p)) < a.center_r            # turning on the spot only near the centre
            if spot_ok and not a.pursuit_goto:
                d, yt = steer.choose(hdg, keys.yaw, a.yaw_limit)
                if abs(yt - keys.yaw) > a.max_spot_yaw:
                    spot_ok = False                                       # no big swings: steer while spinning
            if a.pursuit_goto or not spot_ok:
                hup = plane_heading()
                d = 1 if abs(wrap180(hdg - hup)) <= 90 else -1
                S["phase"] = f"{label}: leg {leg + 1}, {dist:.1f} mm to go, {'UP' if d > 0 else 'DOWN'} + yaw taps together"
                T = 6.0 * TSCALE                     # spin until arrived / overshooting (checked in drive)
                p0 = settle(0.4, 2.0)
                p1 = drive(d, min(max(T, 0.15), 6.0), None, goal=S["goal"], tol=tol)
            else:
                S["phase"] = f"{label}: leg {leg + 1}, {dist:.1f} mm to go, yaw {yt:+.0f}, {'UP' if d > 0 else 'DOWN'}"
                yaw_to(yt)
                T = (roll.hold_for(d, min(dist, step)) or 0.5) * TSCALE
                p0, p1 = roll_(d, min(max(T, 0.08), 2.5 * TSCALE))
            if p1 is None:
                break
            legs.append(dict(leg=leg + 1, start=p0.tolist(), end=p1.tolist(), yaw=round(keys.yaw, 1), dir=d,
                             err_after=round(float(np.linalg.norm(S["goal"] - p1)), 2)))
        p = settle(0.4, 2.0)
        final = None if p is None else float(np.linalg.norm(S["goal"] - p))
        rec = dict(label=label, goal=S["goal"].tolist(), final_err_mm=None if final is None else round(final, 2),
                   legs=len(legs), detail=legs)
        res["nav"].append(rec)
        print(f"{label}: goal ({goal[0]:+.1f}, {goal[1]:+.1f}) reached within {final if final is None else round(final, 2)} mm "
              f"in {len(legs)} legs", flush=True)
        S["goal"] = None
        if a.center and label == "home" and p is not None and np.linalg.norm(p) < a.center_r:
            S["phase"] = "re-centre yaw"
            yaw_to(0.0)
        return p

    try:
        S["phase"] = "settling"
        S["last"] = json.loads(ys_path.read_text()).get("last_xy") if ys_path.exists() else None
        p = settle(1.0)
        if p is None and S["last"] is not None:
            # lost against the magnet spot last time: roll blind away from the magnet axis, then look again
            S["abort"], S["msg"] = False, ""
            last = np.array(S["last"])
            d, yt = steer.choose(math.degrees(math.atan2(last[1], last[0])), keys.yaw, a.yaw_limit)
            S["phase"] = f"escape: strip not visible, blind {'UP' if d > 0 else 'DOWN'} away from the magnet"
            yaw_to(yt)
            keys.press("U" if d > 0 else "D", 0.8)
            while keys.active:
                frame()
            S["abort"], S["lost"] = False, None
            p = settle(1.0)
        if p is None:
            raise SystemExit("strip not found")
        goto(home, label="home")

        if not a.skip_map:
            for yv in [float(v) for v in a.yaws.split(",")]:
                if S["abort"]:
                    break
                S["phase"] = f"heading map: yaw {yv:+.0f}"
                yaw_to(yv)
                p0, p1 = roll_(+1, a.probe_s * TSCALE)
                if p1 is None:
                    break
                d1 = p1 - p0
                rec = dict(yaw_cmd=round(keys.yaw, 2), up_heading=math.degrees(math.atan2(d1[1], d1[0])),
                           up_mm=float(np.linalg.norm(d1)), start=p0.tolist())
                res["heading_map"].append(rec)
                print("map: yaw {yaw_cmd:+6.1f}  UP heading {up_heading:+7.1f} deg ({up_mm:.2f} mm)".format(**rec), flush=True)
                Tb = (roll.hold_for(-1, float(np.linalg.norm(d1))) or a.probe_s * speed_ratio()) * TSCALE
                _, pb = roll_(-1, min(max(Tb, 0.08), 3.0))          # DOWN at the same yaw = retrace
                back_home(pb)

        if not a.skip_curves:
            for side in ("R", "L"):
                if S["abort"]:
                    break
                # align the magnet plane with the strip, start rolling away from the magnet, then follow a
                # heading schedule (straight, turn 90 deg over --turn-s, straight) with spin + yaw together
                away = math.degrees(math.atan2(-home[1], -home[0]))
                d = 1 if abs(wrap180(away - plane_heading())) <= 90 else -1     # no turn on the spot
                p0 = settle(0.6)
                if p0 is None:
                    break
                sign = -1.0 if side == "R" else 1.0          # RIGHT turn = clockwise = heading decreasing
                def sched(t, sign=sign):
                    if S["h_start"] is None:
                        return None                          # first ~0.5 s: measure the free rolling heading
                    u = min(max((t - a.turn_at) / a.turn_s, 0.0), 1.0)
                    return S["h_start"] + sign * 90.0 * u
                S["phase"] = f"curve {side}: {'UP' if d > 0 else 'DOWN'} {a.curve_s:.1f} s, closed-loop turn 90 deg {'RIGHT' if side == 'R' else 'LEFT'}"
                yaw0 = keys.yaw
                pe = drive(d, a.curve_s * TSCALE, sched)
                h_fwd = S.get("h_start")
                path = [(t_, y_ - yaw0, x_, z_) for t_, y_, x_, z_ in S["dpath"]]
                if pe is None:
                    break
                res["curves"].append(dict(side=side, path=path, end=pe.tolist(), start=p0.tolist(), mode="closed-loop"))
                print(f"curve {side}: net {np.linalg.norm(pe - p0):.2f} mm (closed-loop, spin + yaw taps)", flush=True)
                # return: reverse the spin and retrace the schedule backwards (also closed-loop)
                r = (speed_ratio() if d > 0 else 1.0 / speed_ratio()) * TSCALE
                T = a.curve_s * r
                def rsched(t, T=T, r=r, h0=h_fwd, sign=sign):
                    if h0 is None:
                        return None
                    u = min(max((max(T - t, 0.0) / r - a.turn_at) / a.turn_s, 0.0), 1.0)
                    return h0 + sign * 90.0 * u + 180.0
                S["phase"] = f"curve {side}: reverse spin, retrace"
                back_home(drive(-d, T, rsched))

        if a.square > 0 and not S["abort"]:
            h = a.square / 2
            wps = [home + v for v in ([h, h], [-h, h], [-h, -h], [h, -h], [0, 0])]
            for i, w in enumerate(wps):
                if S["abort"]:
                    break
                if a.keepout > 0 and np.linalg.norm(w) < a.keepout + 0.5:
                    print(f"waypoint {i + 1} skipped: inside the magnet keep-out", flush=True)
                    continue
                goto(w, label=f"square waypoint {i + 1}")
        S["phase"] = "done"
        te = time.perf_counter()
        while time.perf_counter() - te < 1.5 and not S["abort"]:
            frame()
    except KeyboardInterrupt:
        stop("STOPPED: Ctrl-C")
    finally:
        keys.close()
        save_yaw()
        flog.close()
        if S["vw"] is not None:
            S["vw"].release()
        if not a.sim:
            cap.release()
        cv2.destroyAllWindows()

    # ------------------------------------------------------------------ analysis
    summ = {"stamp": stamp, "aborted": S["msg"] if S["abort"] else None, "steer_fit": steer.fit(), "steer_n": len(steer.pts)}
    hm = res["heading_map"]
    if len(hm) >= 3:
        y = np.array([h["yaw_cmd"] for h in hm])
        hu = np.degrees(np.unwrap(np.radians([h["up_heading"] for h in hm])))
        slope, off = np.polyfit(y, hu, 1)
        summ["heading_map"] = dict(slope_deg_per_deg=round(float(slope), 3), offset_deg=round(float(off), 2),
                                   rms_resid_deg=round(float(np.sqrt(np.mean((hu - (slope * y + off)) ** 2))), 2),
                                   up_mm_mean=round(float(np.mean([h["up_mm"] for h in hm])), 2))
    cs = []
    for c in res["curves"]:
        P = np.array(c["path"])
        if len(P) < 10:
            continue
        xy = P[:, 2:4]
        seg = np.diff(xy, axis=0)
        ds = np.linalg.norm(seg, axis=1)
        mv = ds > 0.02
        hdg = np.degrees(np.unwrap(np.arctan2(seg[mv, 1], seg[mv, 0])))
        turning = (P[1:, 1][mv] != P[:-1, 1][mv])
        arc = xy[1:][mv][turning] if turning.sum() > 5 else xy
        _, R, rr = fit_circle(arc)
        k = max(min(10, len(hdg) // 4), 1)
        cs.append(dict(side=c["side"], path_mm=round(float(ds.sum()), 2), net_mm=round(float(np.linalg.norm(xy[-1] - xy[0])), 2),
                       heading_change_deg=round(float(np.median(hdg[-k:]) - np.median(hdg[:k])), 1) if len(hdg) > 3 else None,
                       yaw_change_deg=round(float(P[-1, 1]), 1), turn_radius_mm=round(R, 2), circle_rms_mm=round(rr, 3)))
    summ["curves"] = cs
    summ["nav"] = [{k: v for k, v in n.items() if k != "detail"} for n in res["nav"]]
    json.dump(dict(summary=summ, raw=res), open(f"{base}_summary.json", "w"), indent=1, default=float)
    print(json.dumps(summ, indent=1, default=float))

    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(1, 2, figsize=(11, 4.8))
        Pm = np.array(steer.pts)
        if len(Pm):
            sf = steer.fit()
            hh = Pm[:, 1] + 360 * np.round(((sf[0] * Pm[:, 0] + sf[1]) - Pm[:, 1]) / 360)
            ax[0].plot(Pm[:, 0], hh, "o", ms=4, label="observed rolls")
            yy = np.linspace(Pm[:, 0].min(), Pm[:, 0].max(), 10)
            ax[0].plot(yy, sf[0] * yy + sf[1], "k--", lw=.8, label=f"learned: {sf[1]:.0f} {sf[0]:+.2f} x yaw")
            ax[0].set_xlabel("commanded yaw (deg)"); ax[0].set_ylabel("UP rolling heading, camera frame (deg)")
            ax[0].legend(frameon=False); ax[0].set_title("Steering map")
        F = [r for r in csv.DictReader(open(f"{base}_frames.csv")) if r["found"] == "1"]
        ax[1].plot([float(r["x_mm"]) for r in F], [float(r["y_mm"]) for r in F], color="#999", lw=.8, label="strip path")
        for c, col in zip(res["curves"], ("#d62728", "#1f77b4")):
            P = np.array(c["path"])
            if len(P):
                ax[1].plot(P[:, 2], P[:, 3], color=col, lw=2, label=f"curve UP + {'RIGHT' if c['side'] == 'R' else 'LEFT'}")
        for n in res["nav"]:
            ax[1].plot(*n["goal"], "x", color="#2ca02c", ms=8)
        if a.keepout > 0:
            ax[1].add_patch(plt.Circle((0, 0), a.keepout, fill=False, ls=":", color="#555"))
        ax[1].plot(0, 0, "k+", ms=10, label="magnet axis")
        ax[1].set_aspect("equal"); ax[1].set_xlabel("x (mm)"); ax[1].set_ylabel("y (mm)"); ax[1].legend(frameon=False, fontsize=8)
        ax[1].set_title("Paths (x = goals)")
        fig.tight_layout(); fig.savefig(f"{base}_plot.png", dpi=150)
        print("plot:", f"{base}_plot.png")
    except Exception as e:
        print("plot failed:", e)
    print("logs:", f"{base}_frames.csv")


if __name__ == "__main__":
    main()
