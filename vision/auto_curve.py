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

YAW_RATE = 45.0                    # deg/s, gimbal_control.py
YAW_HALF = 135.0                   # 270-deg positional servo, firmware clamps 0..270 around a 135 start
C_PATH = (80, 220, 255)


class Keys:
    """Four independent keys, each with its own auto-release timer; state sent at 50 Hz as 'LRUD'."""
    ORDER = "LRUD"

    def __init__(self, dry=False):
        self.until = {k: None for k in self.ORDER}      # None = released, inf = held until released
        self.lock = threading.Lock()
        self.ser = None
        if not dry:
            import serial
            self.ser = serial.Serial(sorted(glob.glob("/dev/cu.usbmodem*"))[0], 115200, timeout=0)
            time.sleep(2.0)
            set_pitch_speed(self.ser, 75)          # the steering work uses the calibrated 75 % speed
        self.yaw = 0.0                                  # integrated commanded yaw, deg (RIGHT = +)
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
            self.yaw = min(max(self.yaw + YAW_RATE * (s["R"] - s["L"]) * (now - tp), -YAW_HALF), YAW_HALF)
            tp = now
            if self.ser:
                self.ser.write(("".join(str(s[k]) for k in self.ORDER) + "\n").encode("ascii"))
            time.sleep(0.02)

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
        self.v += ((self.k[0] if d > 0 else self.k[1]) * d - self.v) * min(1.0, dt / self.tau)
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
                    c.append((abs(y - yaw_now), d, y))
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
    ap.add_argument("--curve-s", type=float, default=3.0, help="UP hold for each curve, s")
    ap.add_argument("--turn-s", type=float, default=2.0, help="yaw hold during the curve, s (2 s = 90 deg)")
    ap.add_argument("--turn-at", type=float, default=0.6, help="start the yaw this long into the curve, s")
    ap.add_argument("--home", default="-1,8", help="home point x,y (mm); every experiment starts here")
    ap.add_argument("--square", type=float, default=5.0, help="side of the waypoint square demo, mm (0 = skip)")
    ap.add_argument("--keepout", type=float, default=4.5, help="stop a roll if the strip gets this close to the magnet axis (origin), mm")
    ap.add_argument("--max-excursion", type=float, default=16.0, help="stop if the strip goes this far from home, mm")
    ap.add_argument("--yaw-limit", type=float, default=100.0, help="never command yaw beyond +/- this (deg)")
    ap.add_argument("--skip-map", action="store_true")
    ap.add_argument("--skip-curves", action="store_true")
    ap.add_argument("--cam", type=int, default=0)
    ap.add_argument("--sim", action="store_true")
    a = ap.parse_args()

    view = dict(st.load_settings()["top"])
    if a.sim:
        view.update(mm_per_px=0.1, origin=[640, 360], roi=None)
    ys_path = HERE / ("yaw_state_sim.json" if a.sim else "yaw_state.json")
    steer = SteerModel(HERE / ("steer_model_sim.json" if a.sim else "steer_model.json"))
    roll = RollModel()
    keys = Keys(dry=a.sim)
    # The Arduino resets when the port opens and its firmware then centres the 270-deg yaw servo
    # (yawAngle = 135), so commanded yaw 0 = servo centre at every start; limits are +/-135.
    keys.yaw = 0.0
    cap = SimPlant(keys, view["mm_per_px"]) if a.sim else cv2.VideoCapture(a.cam, cv2.CAP_AVFOUNDATION)
    if not a.sim:
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
    tr = st.Tracker(25)
    stamp = time.strftime("%Y%m%d_%H%M%S") + ("_sim" if a.sim else "")
    base = st.LOGDIR / f"autocurve_{stamp}"
    flog = open(f"{base}_frames.csv", "w", newline="")
    fw = csv.writer(flog)
    fw.writerow(["wall_time", "t", "phase", "L", "R", "U", "D", "yaw_cmd_deg", "found", "x_mm", "y_mm", "goal_x", "goal_y"])
    win = "auto curve"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO)
    home = np.array([float(v) for v in a.home.split(",")])
    S = {"phase": "", "msg": "", "vw": None, "lost": None, "abort": False, "goal": None}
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
            trail.append(p)
            del trail[:-900]
            s_ = keys.state()
            if (s_["U"] or s_["D"]) and np.linalg.norm(p) < a.keepout \
                    and np.linalg.norm(p) < S.get("r0", 1e9) - 0.3:      # only stop rolls heading inward
                keys.release("UD")
                S["msg"] = "keep-out: too close to the magnet axis, roll stopped"
            if np.linalg.norm(p - home) > a.max_excursion:
                stop("STOPPED: excursion limit")
        out = st.render(img, r, "top", 2, [], False, False, view, "", 0)
        fr = r["fr"]
        cv2.circle(out, tuple(map(int, fr.to_px(np.zeros(2))[0])), int(a.keepout / view["mm_per_px"]), (90, 90, 200), 1, cv2.LINE_AA)
        if len(trail) > 1:
            cv2.polylines(out, [fr.to_px(np.array(trail)).astype(np.int32)], False, C_PATH, 2, cv2.LINE_AA)
        if S["goal"] is not None:
            g = tuple(map(int, fr.to_px(S["goal"])[0]))
            cv2.drawMarker(out, g, (90, 200, 90), cv2.MARKER_CROSS, 18, 2)
        s = keys.state()
        lines = [S["phase"], f"yaw (commanded) {keys.yaw:+6.1f} deg   keys " + (" ".join(k for k in "LRUD" if s[k]) or "-")]
        sf = steer.fit()
        lines.append(f"steering model: heading = {sf[1]:.1f} {sf[0]:+.3f} x yaw  ({len(steer.pts)} rolls)")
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
                     "" if p is None else f"{p[1]:.3f}", "" if gl is None else f"{gl[0]:.2f}", "" if gl is None else f"{gl[1]:.2f}"])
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
        d = target - keys.yaw
        if abs(d) > 0.5:
            keys.press("R" if d > 0 else "L", abs(d) / YAW_RATE)
            run_until_idle()
        save_yaw()

    def roll_(direction, seconds):
        """Straight roll at the current yaw; returns (start, end) and teaches the steering model."""
        p0 = settle(0.4, 2.0)
        if p0 is None:
            return None, None
        S["r0"] = float(np.linalg.norm(p0))
        keys.press("U" if direction > 0 else "D", seconds)
        run_until_idle()
        S["r0"] = 1e9
        p1 = settle()
        if p1 is not None and np.linalg.norm(p1 - p0) > 0.8 and min(np.linalg.norm(p0), np.linalg.norm(p1)) > a.keepout + 1:
            d = p1 - p0
            h = math.degrees(math.atan2(d[1], d[0])) + (0 if direction > 0 else 180)
            steer.add(keys.yaw, h)
        return p0, p1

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
            d, yt = steer.choose(hdg, keys.yaw, a.yaw_limit)
            S["phase"] = f"{label}: leg {leg + 1}, {dist:.1f} mm to go, yaw {yt:+.0f}, {'UP' if d > 0 else 'DOWN'}"
            yaw_to(yt)
            T = roll.hold_for(d, min(dist, step)) or 0.5
            p0, p1 = roll_(d, min(max(T, 0.08), 2.5))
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
                p0, p1 = roll_(+1, a.probe_s)
                if p1 is None:
                    break
                d1 = p1 - p0
                rec = dict(yaw_cmd=round(keys.yaw, 2), up_heading=math.degrees(math.atan2(d1[1], d1[0])),
                           up_mm=float(np.linalg.norm(d1)), start=p0.tolist())
                res["heading_map"].append(rec)
                print("map: yaw {yaw_cmd:+6.1f}  UP heading {up_heading:+7.1f} deg ({up_mm:.2f} mm)".format(**rec), flush=True)
                goto(home, label="home")

        if not a.skip_curves:
            for side in ("R", "L"):
                if S["abort"]:
                    break
                # start the curve heading away from the magnet: UP along +y at yaw for heading 90
                yaw_to(steer.yaw_for(90.0, +1, keys.yaw))
                S["phase"] = f"curve {side}: UP {a.curve_s:.1f} s, {'RIGHT' if side == 'R' else 'LEFT'} {a.turn_s:.1f} s"
                p0 = settle(0.6)
                if p0 is None:
                    break
                path = []
                yaw0 = keys.yaw
                S["r0"] = float(np.linalg.norm(p0))
                keys.press("U", a.curve_s)
                tstart = time.perf_counter()
                turned = False
                while keys.active and not S["abort"]:
                    if not turned and time.perf_counter() - tstart >= a.turn_at:
                        keys.press(side, a.turn_s)
                        turned = True
                    q = frame()
                    if q is not None:
                        path.append((time.perf_counter() - tstart, keys.yaw - yaw0, *q))
                pe = settle()
                save_yaw()
                if pe is None:
                    break
                res["curves"].append(dict(side=side, path=path, end=pe.tolist(), start=p0.tolist()))
                print(f"curve {side}: net {np.linalg.norm(pe - p0):.2f} mm, yaw {path[-1][1] if path else 0:+.0f} deg", flush=True)
                goto(home, label="home")

        if a.square > 0 and not S["abort"]:
            h = a.square / 2
            wps = [home + v for v in ([h, h], [-h, h], [-h, -h], [h, -h], [0, 0])]
            for i, w in enumerate(wps):
                if S["abort"]:
                    break
                if np.linalg.norm(w) < a.keepout + 0.5:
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
