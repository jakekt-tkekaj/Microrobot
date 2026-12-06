#!/usr/bin/env python3
"""
Calibrate the gimbal's pitch rotation and the TLE493D axis mapping from one run:
Infineon CSV (hold UP ~15 s, pause, hold DOWN ~15 s) + the matching gimbal_control_logged.py input CSV.

  .venv/bin/python hall_calibration.py SENSOR.csv logs/input_XXXX.csv  [--plot out.png]

What it does
  1. Reads the Infineon export (';'-separated, header then Index;Bx;By;Bz...). That export has no
     per-sample timestamps, so time comes from matching the sensor's still/moving segments to the
     key segments in the input log (the rotation itself is the sync marker).
  2. Unwraps the magnet angle and counts turns in each moving segment.
  3. Fits B = c + a cos(t) + b sin(t) to the unclipped samples: |a| = peak radial field (pole facing
     the sensor), |b| = peak tangential field, a x b = pitch axis in the sensor frame.
  4. Rate per direction = turns / key-hold time (independent of the sensor sample rate), plus the
     sensor sample rate implied by the segment lengths.
"""
import argparse
import csv
import math

import numpy as np

FULL_SCALE = 160.0      # TLE493D-W2B6 linear range, mT


def read_infineon(path):
    lines = open(path, encoding="utf-8-sig").read().splitlines()
    k = next(i for i, l in enumerate(lines) if l.startswith("Index"))
    hdr = {l.split(";")[0]: l.split(";")[1] for l in lines[:k] if ";" in l}
    D = np.array([[float(v) for v in l.split(";")[:4]] for l in lines[k + 1:] if l.strip()])
    return D[:, 1:4], hdr


def key_segments(path):
    r = list(csv.DictReader(open(path)))
    w = np.array([float(x["wall_time"]) for x in r])
    st = [("up" if x["up"] == "1" else "down" if x["down"] == "1" else "idle") for x in r]
    segs, s0 = [], 0
    for i in range(1, len(st) + 1):
        if i == len(st) or st[i] != st[s0]:
            segs.append((st[s0], w[s0], w[min(i, len(w) - 1)] - w[s0]))
            s0 = i
    return segs


def fit_ellipse(U, t0):
    t = t0
    for _ in range(8):
        A = np.column_stack([np.ones(len(t)), np.cos(t), np.sin(t)])
        C, *_ = np.linalg.lstsq(A, U, rcond=None)
        c, a, b = C
        cs, *_ = np.linalg.lstsq(np.vstack([a, b]).T, (U - c).T, rcond=None)
        t = np.arctan2(cs[1], cs[0])
    return c, a, b, t


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("sensor")
    ap.add_argument("inputs")
    ap.add_argument("--plot")
    a = ap.parse_args()
    B, hdr = read_infineon(a.sensor)
    keys = [s for s in key_segments(a.inputs) if s[0] != "idle"]

    # magnet angle from the two large components (normalised), then moving / still segments
    rng = np.ptp(B, axis=0)
    big = np.argsort(rng)[-2:]                       # the two components that swing most
    ang = np.unwrap(np.arctan2((B[:, big[0]] - np.median(B[:, big[0]])) / rng[big[0]],
                               (B[:, big[1]] - np.median(B[:, big[1]])) / rng[big[1]]))
    sm = np.convolve(ang, np.ones(101) / 101, "same")
    rate = np.gradient(sm)
    thr = 0.2 * np.median(np.abs(rate[np.abs(rate) > 1e-4]))
    mv = np.abs(rate) > thr
    segs, s = [], 0
    for i in range(1, len(mv) + 1):
        if i == len(mv) or mv[i] != mv[s]:
            if i - s > 300:
                segs.append((bool(mv[s]), s, i))
            s = i
    moving = [g for g in segs if g[0]]
    print(f"sensor: {hdr.get('Sensor name:', '?')}  {len(B)} samples, header time {hdr.get('Date')} {hdr.get('Time')}")
    print("key holds:", ", ".join(f"{k} {d:.2f} s" for k, _, d in keys))

    # turns per moving segment, matched in order to the key holds
    span_samples = moving[-1][2] - moving[0][1]
    span_time = (keys[-1][1] + keys[-1][2]) - keys[0][1]
    fs = span_samples / span_time
    print(f"sensor sample rate (from first hold start to last hold end): {fs:.0f} Hz")
    for (k, _, dur), (_, i0, i1) in zip(keys, moving):
        turns = abs(sm[i1 - 60] - sm[i0 + 60]) / (2 * math.pi)
        print(f"  {k:>4}: {turns:.2f} turns in {dur:.2f} s held -> {turns / dur:.3f} rev/s = {360 * turns / dur:.0f} deg/s"
              f"   (sensor: {(i1 - i0) / fs:.2f} s moving)")

    idx = np.concatenate([np.arange(i0, i1) for _, i0, i1 in moving])
    U = B[idx]
    clip = np.any(np.abs(U) >= FULL_SCALE - 0.5, axis=1)
    print(f"samples at the {FULL_SCALE:.0f} mT limit while turning: {100 * clip.mean():.1f}%")
    c, av, bv, t = fit_ellipse(U[~clip], ang[idx][~clip])
    if np.linalg.norm(bv) > np.linalg.norm(av):
        av, bv = bv, av
    n = np.cross(av, bv)
    n /= np.linalg.norm(n)
    lab = "XYZ"
    print(f"offset (mT): Bx {c[0]:.1f}  By {c[1]:.1f}  Bz {c[2]:.1f}")
    print(f"radial peak |a| = {np.linalg.norm(av):.0f} mT along sensor {np.round(av / np.linalg.norm(av), 3)}"
          f" (mostly {lab[np.argmax(np.abs(av))]})")
    print(f"tangential peak |b| = {np.linalg.norm(bv):.0f} mT along sensor {np.round(bv / np.linalg.norm(bv), 3)}"
          f" (mostly {lab[np.argmax(np.abs(bv))]})")
    print(f"pitch axis in sensor frame: {np.round(n, 3)}  (tilt from sensor {lab[np.argmax(np.abs(n))]}:"
          f" {math.degrees(math.acos(abs(n[np.argmax(np.abs(n))]))):.1f} deg)")
    print(f"radial/tangential ratio {np.linalg.norm(av) / np.linalg.norm(bv):.2f} (2.00 for a point dipole)")

    if a.plot:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        tt = np.arange(len(B)) / fs
        fig, ax = plt.subplots(2, 1, figsize=(10, 6), sharex=True)
        for j, col in zip(range(3), ("#1f77b4", "#ff7f0e", "#2ca02c")):
            ax[0].plot(tt, B[:, j], lw=0.6, color=col, label="B" + "xyz"[j])
        ax[0].axhline(FULL_SCALE, color="k", lw=0.6, ls="--")
        ax[0].axhline(-FULL_SCALE, color="k", lw=0.6, ls="--")
        ax[0].set_ylabel("mT")
        ax[0].legend(loc="upper right", ncol=3, frameon=False)
        ax[1].plot(tt, (sm - sm[0]) / (2 * math.pi), lw=1, color="k")
        ax[1].set_ylabel("magnet turns")
        ax[1].set_xlabel(f"s (at {fs:.0f} Hz)")
        fig.tight_layout()
        fig.savefig(a.plot, dpi=150)
        print("plot:", a.plot)


if __name__ == "__main__":
    main()
