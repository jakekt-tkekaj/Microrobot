#!/usr/bin/env python3
"""
Pitch servo speed from a gimbal_control_logged.py run.

Protocol: put a tape mark on one cube face. Start gimbal_control_logged.py, hold UP until the mark has
gone round N full turns (10 is good), release exactly when it is back where it started. Then do the
same holding DOWN. Close the controller, then:

  .venv/bin/python calibrate_pitch.py --up-turns 10 --down-turns 10 [logs/input_XXXX.csv]

Prints deg/s for each direction (continuous servos are often asymmetric) and the time per turn.
Pass the UP value to gimbal_control_logged.py --pitch-rate.
"""
import argparse
import csv
import glob
import os

HERE = os.path.dirname(os.path.abspath(__file__))

ap = argparse.ArgumentParser()
ap.add_argument("log", nargs="?")
ap.add_argument("--up-turns", type=float, default=0)
ap.add_argument("--down-turns", type=float, default=0)
a = ap.parse_args()
path = a.log or sorted(glob.glob(os.path.join(HERE, "logs", "input_*.csv")), key=os.path.getmtime)[-1]
rows = list(csv.DictReader(open(path)))
t = [float(r["wall_time"]) for r in rows]
held = {"up": 0.0, "down": 0.0}
for i in range(1, len(rows)):
    dt = t[i] - t[i - 1]
    for k in held:
        if rows[i - 1][k] == "1":
            held[k] += dt
print(os.path.basename(path))
for k, n in (("up", a.up_turns), ("down", a.down_turns)):
    if held[k] == 0:
        print(f"{k:>4}: key never held")
    elif n <= 0:
        print(f"{k:>4}: held {held[k]:.2f} s (pass --{k}-turns N to get a rate)")
    else:
        print(f"{k:>4}: {n:g} turns in {held[k]:.2f} s -> {360 * n / held[k]:.1f} deg/s, {held[k] / n:.3f} s per turn")
