#!/usr/bin/env python3
"""
Join a tracker log (pose_*.csv) with a gimbal input log (input_*.csv) on wall-clock time.

  .venv/bin/python merge_runs.py logs/pose_side_XXXX.csv logs/input_YYYY.csv  [-o merged.csv]

With no arguments it takes the newest pose_* and input_* files in logs/. Each tracker frame gets the
most recent command at or before it (key states, integrated yaw/pitch). Both scripts stamp rows with
time.time() on this Mac, so they share a clock without any extra sync.
"""
import argparse
import glob
import os

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))


def newest(pattern):
    files = sorted(glob.glob(os.path.join(HERE, "logs", pattern)), key=os.path.getmtime)
    if not files:
        raise SystemExit(f"no logs/{pattern}")
    return files[-1]


def read(path):
    with open(path) as f:
        hdr = f.readline().strip().split(",")
        rows = [ln.rstrip("\n").split(",", len(hdr) - 1) for ln in f if ln.strip()]
    return hdr, rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("pose", nargs="?")
    ap.add_argument("inputs", nargs="?")
    ap.add_argument("-o", "--out")
    a = ap.parse_args()
    pose = a.pose or newest("pose_*.csv")
    inp = a.inputs or newest("input_*.csv")
    ph, pr = read(pose)
    ih, ir = read(inp)
    pw = np.array([float(r[ph.index("wall_time")]) for r in pr])
    iw = np.array([float(r[ih.index("wall_time")]) for r in ir])
    j = np.searchsorted(iw, pw, side="right") - 1
    keep = [c for c in ["left", "right", "up", "down", "yaw_deg", "pitch_deg", "pitch_rev", "arduino"] if c in ih]
    out = a.out or pose.replace(".csv", "_merged.csv")
    with open(out, "w") as f:
        f.write(",".join(ph + ["cmd_" + k for k in keep]) + "\n")
        for r, k in zip(pr, j):
            extra = [ir[k][ih.index(c)].replace(",", ";") if k >= 0 else "" for c in keep]
            f.write(",".join(r + extra) + "\n")
    ok = (j >= 0).sum()
    print(f"{os.path.basename(pose)} + {os.path.basename(inp)} -> {out}  ({ok}/{len(pr)} frames have a command)")


if __name__ == "__main__":
    main()
