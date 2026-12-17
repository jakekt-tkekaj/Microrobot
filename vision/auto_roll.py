#!/usr/bin/env python3
"""
Closed-loop "roll to a distance" controller for the magnetic strip (pitch axis only).

The camera (top view, same tracker and calibration as strip_tracker.py) measures the strip; the
controller holds the pitch key (UP/DOWN, the same "LRUD" serial protocol as gimbal_control.py) for a time
computed from the learned speed model, waits for the strip to settle, measures how far it rolled, then
corrects with short timed pulses until the error is within --tol. The feedback acts between holds, not
during them: while a key is held the camera only tracks the strip and triggers the safety stops.
Yaw is never commanded.

Learning: every key hold is a sample (direction, hold time T, distance rolled d, including the coast
after release). Per direction the model d = k*T + c is refit by least squares over all holds so far
(k = rolling speed in mm/s of hold, c = lag/coast offset). The main hold is sized from the model, so the
first-shot error should shrink run by run. The model persists in roll_model.json across sessions.

  .venv/bin/python auto_roll.py --target 20 --runs 6          # alternate +20, -20 mm (returns to start)
  .venv/bin/python auto_roll.py --sim --target 20 --runs 6    # offline test with a synthetic strip

Safety: ESC/Q stops at once; the magnet also stops if the strip is lost for 1.5 s, if it goes more
than --max-excursion mm from the run start, or if a run takes longer than --max-run-s. Every exit path
sends "0000".
"""
import argparse
import csv
import glob
import json
import math
import threading
import time
from pathlib import Path

import cv2
import numpy as np

import strip_tracker as st
from platform_io import find_arduino, open_camera, cam_backend, boost_priority

HERE = Path(__file__).resolve().parent
MODEL = HERE / "roll_model.json"
C_TGT = (80, 220, 255)
C_OK = (90, 200, 90)


# ----------------------------------------------------------------------------- actuator
def set_pitch_speed(ser, pct):
    """gimbal_firmware_v2 only: set the pitch speed to pct % of full ("Snnn\n"); returns the board's
    reply ("SPEED 0.50") or None if there was none (old firmware ignores the command, speed stays 75 %)."""
    for _attempt in range(3):                  # the first command after a port-open reset can be lost
        ser.reset_input_buffer()
        ser.write(f"S{int(round(pct)):03d}\n".encode("ascii"))
        t_end, buf = time.time() + 0.8, b""
        while time.time() < t_end:
            buf += ser.read(ser.in_waiting or 1)
            if b"SPEED" in buf and buf.endswith(b"\n"):
                return buf.decode("ascii", "replace").strip().splitlines()[-1]
    return None


class Gimbal:
    """Sends the 4-key state at 50 Hz from a thread; pulses end on a timer, not on a camera frame."""

    def __init__(self, port=None, dry=False, speed_pct=75):
        self.dry = dry
        self.cmd = "0000"
        self.until = None
        self.lock = threading.Lock()
        self.ser = None
        if not dry:
            import serial
            port = port or find_arduino()
            self.ser = serial.Serial(port, 115200, timeout=0)
            time.sleep(2.0)                       # Uno resets when the port opens
            self.speed_reply = set_pitch_speed(self.ser, speed_pct)
            self.ser.write(b"A999\n"); time.sleep(0.05)      # firmware v3: no spin ramp, same timing as v2 / 5 Dec data
            if self.speed_reply is None and speed_pct != 75:
                raise SystemExit("the board did not confirm the pitch speed: flash control/arduino gimbal_firmware_v2 first")
        self.alive = True
        self.t = threading.Thread(target=self._loop, daemon=True)
        self.t.start()

    def _loop(self):
        while self.alive:
            with self.lock:
                if self.until is not None and time.perf_counter() >= self.until:
                    self.cmd, self.until = "0000", None
                c = self.cmd
            if self.ser:
                self.ser.write((c + "\n").encode("ascii"))
            time.sleep(0.02)

    def hold(self, direction, seconds=None):
        """direction +1 = UP, -1 = DOWN, 0 = stop; optional auto-stop after `seconds`."""
        c = {1: "0010", -1: "0001", 0: "0000"}[direction]
        with self.lock:
            self.cmd = c
            self.until = None if seconds is None else time.perf_counter() + seconds

    @property
    def active(self):
        with self.lock:
            return self.cmd != "0000"

    @property
    def direction(self):
        with self.lock:
            return {"0010": 1, "0001": -1}.get(self.cmd, 0)

    def close(self):
        self.hold(0)
        time.sleep(0.1)
        self.alive = False
        self.t.join(timeout=1)
        if self.ser:
            self.ser.write(b"0000\n")
            self.ser.flush()
            self.ser.close()


# ----------------------------------------------------------------------------- synthetic plant (--sim)
class SimPlant:
    """Strip on a white background: rolls at k mm/s while the servo turns, with spin-up/down lag
    and a little noise, so the whole loop can be tested without hardware."""

    def __init__(self, gimbal, mm_per_px, k=(5.5, 6.0), tau=0.15, noise=0.03):
        self.g, self.s, self.k, self.tau, self.noise = gimbal, mm_per_px, k, tau, noise
        self.pos = np.array([0.0, 0.0])
        self.dir = np.array([math.cos(0.3), math.sin(0.3)])
        self.v = 0.0
        self.t = time.perf_counter()

    def read(self):
        now = time.perf_counter()
        dt, self.t = now - self.t, now
        d = self.g.direction
        v_cmd = (self.k[0] if d > 0 else self.k[1]) * d
        self.v += (v_cmd - self.v) * min(1.0, dt / self.tau)
        self.pos += self.dir * self.v * dt * (1 + np.random.normal(0, self.noise))
        img = np.full((720, 1280, 3), 225, np.uint8)
        c = np.array([640, 360]) + np.array([self.pos[0], -self.pos[1]]) / self.s
        box = cv2.boxPoints(((float(c[0]), float(c[1])), (34, 30), 20.0)).astype(np.int32)
        cv2.fillPoly(img, [box], (25, 25, 25))
        time.sleep(1 / 30)
        return True, img


# ----------------------------------------------------------------------------- model
class RollModel:
    def __init__(self):
        self.dir = None                 # unit vector (world frame) the strip moves under UP
        self.samples = {"1": [], "-1": []}   # [hold_s, distance_mm] per direction (distance >= 0)
        if MODEL.exists():
            d = json.loads(MODEL.read_text())
            self.dir = None if d.get("dir") is None else np.array(d["dir"])
            self.samples = d.get("samples", self.samples)

    def save(self):
        MODEL.write_text(json.dumps({"dir": None if self.dir is None else list(self.dir),
                                     "samples": self.samples, "params": self.params()}, indent=1))

    def fit(self, direction):
        """d = k*T + c by least squares with a ridge prior pulling c toward 0 (lam, in hold-seconds^2),
        so a few holds of similar length cannot produce a wild intercept (seen in session 1: two
        ~3 s holds gave k 0.9 mm/s, c 9 mm). c is also bounded to +/-2 mm."""
        S = np.array(self.samples[str(direction)][-40:])
        if len(S) == 0:
            return None
        T, d = S[:, 0], S[:, 1]
        lam = 4.0
        A = np.array([[T @ T, T.sum()], [T.sum(), len(T) + lam]])
        k, c = np.linalg.solve(A + np.diag([1e-9, 0]), np.array([T @ d, d.sum()]))
        c = float(np.clip(c, -2.0, 2.0))
        k = float(max((T @ (d - c)) / max(T @ T, 1e-9), 0.05))
        return k, c

    def params(self):
        out = {}
        for d in (1, -1):
            f = self.fit(d)
            out["up" if d > 0 else "down"] = None if f is None else {"k_mm_per_s": round(f[0], 3), "c_mm": round(f[1], 3),
                                                                        "n": len(self.samples[str(d)])}
        return out

    def hold_for(self, direction, distance):
        """Hold time to roll `distance` (> 0) in `direction`, or None if the model has no data yet."""
        f = self.fit(direction) or self.fit(-direction)
        if f is None:
            return None
        k, c = f
        return max((distance - c) / k, 0.0)

    def add(self, direction, hold_s, distance):
        self.samples[str(direction)].append([round(hold_s, 4), round(distance, 4)])


# ----------------------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--model-tag", default="", help="use a fresh model file roll_model_sNNN_<tag>.json (e.g. a session date)")
    ap.add_argument("--target", type=float, default=20.0, help="distance per run, mm (+ = the UP direction)")
    ap.add_argument("--runs", type=int, default=6, help="runs; the sign alternates so the strip returns")
    ap.add_argument("--tol", type=float, default=1.0, help="success band, mm")
    ap.add_argument("--max-corrections", type=int, default=6)
    ap.add_argument("--max-excursion", type=float, default=45.0, help="stop if the strip goes this far from the run start, mm")
    ap.add_argument("--max-run-s", type=float, default=60.0)
    ap.add_argument("--probe-s", type=float, default=1.5, help="first-ever hold, used to find the rolling direction")
    ap.add_argument("--cam", type=int, default=0)
    ap.add_argument("--sim", action="store_true", help="synthetic strip, no serial port")
    ap.add_argument("--reset-model", action="store_true")
    ap.add_argument("--pitch-speed", type=int, default=75,
                    help="pitch servo speed, %% of full (needs gimbal_firmware_v2 unless 75); each speed keeps its own model file")
    a = ap.parse_args()
    boost_priority()

    S = st.load_settings()
    view = dict(S["top"])
    if a.sim:
        view.update(mm_per_px=0.1, origin=[640, 360], roi=None)
    if view["mm_per_px"] is None:
        raise SystemExit("Top view is not calibrated: run strip_tracker.py, press C and click two points "
                         "10 mm apart on a ruler on the surface, then run this again.")
    global MODEL
    if a.sim:
        MODEL = HERE / "roll_model_sim.json"
    elif a.pitch_speed != 75:
        MODEL = HERE / f"roll_model_s{a.pitch_speed:03d}.json"     # 75 % keeps roll_model.json (the 12/05 sessions)
    if a.model_tag and not a.sim:
        MODEL = HERE / f"roll_model_s{a.pitch_speed:03d}_{a.model_tag}.json"   # fresh per-session model
    if a.reset_model and MODEL.exists():
        MODEL.unlink()
    model = RollModel()
    base_model = HERE / "roll_model.json"
    if model.dir is None and not a.sim and not a.model_tag and MODEL != base_model and base_model.exists():
        d0 = json.loads(base_model.read_text()).get("dir")     # rolling line is the same at any speed
        model.dir = None if d0 is None else np.array(d0)
    g = Gimbal(dry=a.sim, speed_pct=a.pitch_speed)
    if a.sim:
        cap = SimPlant(g, view["mm_per_px"])
    else:
        cap = open_camera(a.cam)
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
    tr = st.Tracker(25)

    st.LOGDIR.mkdir(exist_ok=True)
    stamp = time.strftime("%Y%m%d_%H%M%S") + ("_sim" if a.sim else "") + ("" if a.pitch_speed == 75 else f"_s{a.pitch_speed:03d}")
    flog = open(st.LOGDIR / f"autoroll_{stamp}_frames.csv", "w", newline="")
    fw = csv.writer(flog)
    fw.writerow(["wall_time", "t", "run", "phase", "cmd", "found", "x_mm", "y_mm", "s_mm", "target_mm"])
    slog = open(st.LOGDIR / f"autoroll_{stamp}_runs.csv", "w", newline="")
    sw = csv.writer(slog)
    sw.writerow(["run", "target_mm", "first_shot_mm", "first_shot_err_mm", "final_mm", "final_err_mm",
                 "corrections", "duration_s", "success", "k_up", "c_up", "k_down", "c_down"])
    vw = None
    win = "auto roll"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO)

    t0 = time.perf_counter()
    state = {"msg": "", "phase": "", "run": 0, "target": 0.0, "p0": None, "s": 0.0}
    history = []                       # final errors, for the on-screen learning curve
    lost_since = None
    abort = [False]

    def frame():
        """Grab, track, draw, log one frame. Returns world position (mm) or None."""
        nonlocal vw, lost_since
        ok, img = cap.read()
        if not ok:
            return None
        r = tr.measure(img, view, "top")
        rb = r["robot"]
        p = None if rb is None else np.array(rb["w"], float)
        now = time.perf_counter()
        if p is None:
            lost_since = lost_since or now
            if g.active and now - lost_since > 1.5:
                g.hold(0)
                abort[0] = True
                state["msg"] = "STOPPED: strip lost"
        else:
            lost_since = None
        s = None
        if p is not None and state["p0"] is not None and model.dir is not None:
            s = float((p - state["p0"]) @ model.dir)
            state["s"] = s
            if abs(s) > a.max_excursion and g.active:
                g.hold(0)
                abort[0] = True
                state["msg"] = "STOPPED: excursion limit"
        out = st.render(img, r, "top", 2, [], False, False, view, "", 0)
        fr = r["fr"]
        if state["p0"] is not None and model.dir is not None:
            p0 = state["p0"]
            a0 = fr.to_px(p0)[0]
            at = fr.to_px(p0 + model.dir * state["target"])[0]
            nrm = np.array([-model.dir[1], model.dir[0]]) * 6
            cv2.line(out, tuple(map(int, fr.to_px(p0 - model.dir * 5)[0])),
                     tuple(map(int, fr.to_px(p0 + model.dir * (state["target"] + 5 * np.sign(state["target"] or 1)))[0])),
                     (150, 150, 150), 1, cv2.LINE_AA)
            for q, col in ((p0, (200, 200, 200)), (p0 + model.dir * state["target"], C_TGT)):
                cv2.line(out, tuple(map(int, fr.to_px(q - nrm)[0])), tuple(map(int, fr.to_px(q + nrm)[0])), col, 2, cv2.LINE_AA)
            put_lines = [f"run {state['run']}/{a.runs}   target {state['target']:+.1f} mm   rolled {state['s']:+.2f} mm   "
                         f"error {state['s'] - state['target']:+.2f} mm",
                         f"{state['phase']}   magnet {'UP' if g.direction > 0 else 'DOWN' if g.direction < 0 else 'stopped'}"]
        else:
            put_lines = [f"{state['phase']}"]
        par = model.params()
        if par["up"]:
            put_lines.append("model  UP {k_mm_per_s:.2f} mm/s {c_mm:+.2f} mm".format(**par["up"]) +
                             ("   DOWN {k_mm_per_s:.2f} mm/s {c_mm:+.2f} mm".format(**par["down"]) if par["down"] else ""))
        y_base = out.shape[0] - 50 - 24 * len(put_lines)
        for i, t in enumerate(put_lines):
            st.put(out, t, (12, y_base + 24 * i), 0.55, st.C_TEXT)
        if history:                               # learning curve: |final first-shot error| per run
            h, w = out.shape[:2]
            W, H = 220, 90
            x0, y0 = w - W - 12, h - H - 12
            out[y0:y0 + H, x0:x0 + W] = (out[y0:y0 + H, x0:x0 + W] * 0.35).astype(np.uint8)
            m = max(max(abs(e) for e in history), a.tol * 2)
            for i, e in enumerate(history):
                xx = x0 + 10 + i * (W - 20) / max(len(history) - 1, 1)
                yy = y0 + H - 12 - abs(e) / m * (H - 30)
                cv2.circle(out, (int(xx), int(yy)), 3, C_OK if abs(e) <= a.tol else C_TGT, -1, cv2.LINE_AA)
            ty = int(y0 + H - 12 - a.tol / m * (H - 30))
            cv2.line(out, (x0 + 6, ty), (x0 + W - 6, ty), (120, 120, 120), 1)
            st.put(out, "first-shot |error| per run (mm)", (x0 + 4, y0 + 13), 0.38, st.C_DIM)
        if state["msg"]:
            st.put(out, state["msg"], (12, out.shape[0] - 16), 0.6, C_TGT)
        if vw is None:
            vw = cv2.VideoWriter(str(st.LOGDIR / f"autoroll_{stamp}.mp4"), cv2.VideoWriter_fourcc(*"mp4v"), 15,
                                 (out.shape[1], out.shape[0]))
        vw.write(out)
        cv2.imshow(win, out)
        k = cv2.waitKey(1) & 0xFF
        if k in (27, ord("q"), ord("Q")):
            g.hold(0)
            abort[0] = True
            state["msg"] = "STOPPED by user"
        fw.writerow([f"{time.time():.4f}", f"{now - t0:.4f}", state["run"], state["phase"], g.direction,
                     int(p is not None), "" if p is None else f"{p[0]:.3f}", "" if p is None else f"{p[1]:.3f}",
                     "" if s is None else f"{s:.3f}", f"{state['target']:.2f}"])
        return p

    def settle(seconds=0.8, still_mm=0.15, timeout=4.0):
        """Wait until the strip stops moving; return its mean position over the last frames."""
        t_start = time.perf_counter()
        buf = []
        while not abort[0]:
            p = frame()
            if p is not None:
                buf.append((time.perf_counter(), p))
            buf = [b for b in buf if b[0] > time.perf_counter() - seconds]
            if time.perf_counter() - t_start > seconds and len(buf) >= 3:
                P = np.array([b[1] for b in buf])
                if np.ptp(P, axis=0).max() < still_mm * 4 or time.perf_counter() - t_start > timeout:
                    return P.mean(0)
        return None

    def timed_hold(direction, seconds):
        """Hold for `seconds` (timer-driven), keep tracking, then settle. Returns end position."""
        g.hold(direction, seconds)
        while g.active and not abort[0]:
            frame()
        return settle()

    try:
        state["phase"] = "settling"
        p = settle(1.0)
        if p is None:
            raise SystemExit("strip not found")
        if model.dir is None or (model.fit(1) is None and model.fit(-1) is None):   # probe: direction + first speed sample
            state["phase"] = f"probe: UP {a.probe_s:.1f} s to find the rolling direction"
            p1 = timed_hold(+1, a.probe_s)
            if p1 is None:
                raise SystemExit("aborted during probe")
            d = p1 - p
            if np.linalg.norm(d) < 0.5:
                raise SystemExit(f"strip moved only {np.linalg.norm(d):.2f} mm in the probe; check the magnet depth")
            model.dir = d / np.linalg.norm(d)
            model.add(+1, a.probe_s, float(np.linalg.norm(d)))
            model.save()
            state["phase"] = "probe: returning"
            tb = model.hold_for(-1, float(np.linalg.norm(d)))
            timed_hold(-1, tb)
            p = settle(1.0)

        for run in range(1, a.runs + 1):
            if abort[0]:
                break
            tgt = a.target if run % 2 else -a.target
            state.update(run=run, target=tgt, p0=p, s=0.0, msg="")
            t_run = time.perf_counter()
            # main hold, sized by the model
            direction = 1 if tgt > 0 else -1
            T = model.hold_for(direction, abs(tgt))
            state["phase"] = f"main hold {T:.2f} s (model)"
            pe = timed_hold(direction, T)
            if pe is None:
                break
            moved = float((pe - p) @ model.dir) * direction
            model.add(direction, T, moved)
            first = float((pe - p) @ model.dir)
            corr = 0
            # corrections
            while not abort[0] and corr < a.max_corrections and time.perf_counter() - t_run < a.max_run_s:
                s_now = float((pe - p) @ model.dir)
                err = tgt - s_now
                if abs(err) <= a.tol:
                    break
                cd = 1 if err > 0 else -1
                Tc = min(max(model.hold_for(cd, abs(err)), 0.05), 3.0)
                corr += 1
                state["phase"] = f"correction {corr}: {'UP' if cd > 0 else 'DOWN'} {Tc:.2f} s for {err:+.2f} mm"
                pn = timed_hold(cd, Tc)
                if pn is None:
                    break
                model.add(cd, Tc, float((pn - pe) @ model.dir) * cd)
                pe = pn
            if pe is None:
                break
            final = float((pe - p) @ model.dir)
            ok = abs(final - tgt) <= a.tol
            history.append(first - tgt)
            model.save()
            par = model.params()
            sw.writerow([run, f"{tgt:.2f}", f"{first:.3f}", f"{first - tgt:+.3f}", f"{final:.3f}", f"{final - tgt:+.3f}",
                         corr, f"{time.perf_counter() - t_run:.2f}", int(ok),
                         *(par["up"][k] if par["up"] else "" for k in ("k_mm_per_s", "c_mm")),
                         *(par["down"][k] if par["down"] else "" for k in ("k_mm_per_s", "c_mm"))])
            slog.flush()
            state["msg"] = (f"run {run}: first shot {first - tgt:+.2f} mm, final {final - tgt:+.2f} mm "
                            f"after {corr} corrections - {'OK' if ok else 'outside tolerance'}")
            print(state["msg"])
            state["phase"] = "settling before next run"
            p = settle(1.0)
            if p is None:
                break
        state["phase"] = "done"
        t_end = time.perf_counter()
        while time.perf_counter() - t_end < 2 and not abort[0]:
            frame()
    finally:
        g.close()
        flog.close()
        slog.close()
        if vw is not None:
            vw.release()
        if not a.sim:
            cap.release()
        cv2.destroyAllWindows()
        print("model:", json.dumps(model.params()))
        print("logs:", st.LOGDIR / f"autoroll_{stamp}_runs.csv")


if __name__ == "__main__":
    main()
