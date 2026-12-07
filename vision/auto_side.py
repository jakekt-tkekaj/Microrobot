#!/usr/bin/env python3
"""
Side-view deformation + rolling recorder (camera beside the dish, looking along the rolling plane).

Hands-off sequence, everything logged with the strip_tracker side-view pipeline (curl, radius,
roundness, body rotation, curvature profile k00..k23, magnet phase) plus a video:

  1. Static field steps: the magnet is stepped in --step-deg increments (short UP pulses) for one turn,
     holding --hold-s after each step, so the strip's equilibrium shape is recorded at known field
     angles (the quasi-static deformation comparison for the simulator).
  2. Rolling at each --speeds value (percent of full pitch speed, needs gimbal_firmware_v2 for any
     value other than 75): UP for --roll-s, pause, DOWN for --roll-s (returns the strip).

Before running: strip_tracker.py --mode side, press C (calibrate 10 mm on a ruler held in the
rolling plane) and G (click two points on the dish surface line); that saves the side view to
settings.json. Close strip_tracker, then:

  .venv/bin/python auto_side.py                         # 75 % only (works with the old firmware)
  .venv/bin/python auto_side.py --speeds 50,75,100      # three actuation conditions (v2 firmware)

ESC/Q stops at once. Output: logs/side_<stamp>.csv (+ .mp4) and logs/side_<stamp>_segments.csv
(one row per step/roll segment: what the magnet did, when, and the mean shape in it).
"""
import argparse
import csv
import time

import cv2
import numpy as np

import strip_tracker as st
from auto_roll import Gimbal
from platform_io import find_arduino, open_camera, cam_backend, boost_priority

RATE_75 = {1: 244.0, -1: 258.0}       # deg/s at 75 % (Hall calibrations 12/05); other speeds: see segments file


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--cam", type=int, default=0)
    ap.add_argument("--step-deg", type=float, default=45.0)
    ap.add_argument("--hold-s", type=float, default=1.5)
    ap.add_argument("--speeds", default="75")
    ap.add_argument("--roll-s", type=float, default=2.0)
    ap.add_argument("--skip-steps", action="store_true")
    a = ap.parse_args()
    boost_priority()

    S = st.load_settings()
    view = dict(S["side"])
    if view["mm_per_px"] is None or view["ground"] is None:
        raise SystemExit("side view not calibrated: run strip_tracker.py --mode side, press C and G first")
    speeds = [int(v) for v in a.speeds.split(",")]
    g = Gimbal(speed_pct=speeds[0])
    print("board:", g.speed_reply or "no speed reply (v1 firmware, 75 % only)", flush=True)
    cap = open_camera(a.cam)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
    tr = st.Tracker(25)
    log = st.Logger()
    seg_rows = []
    state = {"n": 0, "abort": False, "label": ""}
    win = "auto side"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO)
    shapes = []

    def frame():
        ok, img = cap.read()
        if not ok:
            return None
        r = tr.measure(img, view, "side")
        if log.f is None:
            path = log.start("side", True, img.shape, 15)
            print("logging to", path, flush=True)
        state["n"] += 1
        log.write(time.time(), state["n"], "side", r, tr, img)
        out = st.render(img, r, "side", 2, [], True, False, view, state["label"], 0)   # the log video keeps raw frames
        cv2.imshow(win, out)
        if (cv2.waitKey(1) & 0xFF) in (27, ord("q"), ord("Q")):
            g.hold(0)
            state["abort"] = True
        if r["shape"] is not None:
            sh = r["shape"]
            shapes.append((time.time(), abs(np.degrees(sh["curl"])), sh["R"], sh["rad_rms"]))
        return r

    def segment(label, direction, seconds, speed):
        state["label"] = label
        t0 = time.time()
        if direction:
            g.hold(direction, seconds)
            while g.active and not state["abort"]:
                frame()
        t1 = time.time()
        te = t1 + (a.hold_s if direction == 0 or "step" in label else 0.8)
        while time.time() < te and not state["abort"]:
            frame()
        sel = [s for s in shapes if (t1 + 0.3 if "step" in label else t0) <= s[0] <= te]
        m = np.mean([s[1:] for s in sel], axis=0) if sel else [np.nan] * 3
        seg_rows.append([label, direction, f"{seconds:.3f}", speed, f"{t0:.4f}", f"{t1:.4f}", f"{te:.4f}",
                         len(sel), f"{m[0]:.2f}", f"{m[1]:.4f}", f"{m[2]:.4f}"])
        print(f"{label}: {len(sel)} shapes, curl {m[0]:.1f} deg, R {m[1]:.3f}, rad_rms {m[2]:.3f}", flush=True)

    try:
        t_end = time.time() + 1.5
        while time.time() < t_end:
            frame()
        segment("rest (magnet still)", 0, 0.0, speeds[0])
        if not a.skip_steps:
            from auto_roll import set_pitch_speed
            if g.ser and speeds[0] != 75:
                set_pitch_speed(g.ser, 75)
            n = int(round(360 / a.step_deg))
            for i in range(n):
                if state["abort"]:
                    break
                segment(f"step {i + 1}/{n}: magnet +{(i + 1) * a.step_deg:.0f} deg", 1, a.step_deg / RATE_75[1], 75)
        for sp in speeds:
            if state["abort"]:
                break
            if g.ser:
                from auto_roll import set_pitch_speed
                rep = set_pitch_speed(g.ser, sp)
                if rep is None and sp != 75:
                    print(f"speed {sp}% not confirmed by the board (v1 firmware?): skipped", flush=True)
                    continue
            segment(f"roll UP at {sp}%", 1, a.roll_s, sp)
            segment(f"roll DOWN at {sp}%", -1, a.roll_s, sp)
    finally:
        g.close()
        if log.f is not None:
            seg_path = log.path.with_name(log.path.stem + "_segments.csv")
            with open(seg_path, "w", newline="") as f:
                w = csv.writer(f)
                w.writerow(["segment", "direction", "hold_s", "speed_pct", "t_start", "t_release", "t_end",
                            "n_shapes", "curl_deg_mean", "R_mean", "rad_rms_mean"])
                w.writerows(seg_rows)
            print("segments:", seg_path)
            log.f.close()
            if log.vw is not None:
                log.vw.release()
        cap.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
