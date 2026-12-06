#!/usr/bin/env python3
"""
Obstacle traversal study (simulation only; rubric: obstacle height h >= 10 x body thickness t).

The robot starts on the flat substrate left of a rigid box obstacle and the magnet (below the
substrate) is driven; success = the robot's centre of mass ends on top of the obstacle
(z_com > h and x within the top face) or past it.

  ../.venv/bin/python obstacle_study.py --sweep          # search depth / speed / start for traversals
  ../.venv/bin/python obstacle_study.py --run CASE.json  # one case, saves the history CSV
  ../.venv/bin/python obstacle_study.py --demo           # the reported study: film strip, MP4, height sweep

Everything is a physics prediction from magnetic force/torque, elasticity, gravity, contact and
friction; the obstacle is just more rigid ground (same Coulomb contact, mu, as the substrate).
"""
import argparse
import itertools
import json
import math
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import magnetic_soft_robot_sim as M

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "obstacle_output")


def run_case(c, T=None, verbose=False):
    kw = {k: v for k, v in c.items() if k in M.DEFAULTS}
    s = M.Sim(**kw)
    h = c["obs_h_mm"]
    x0, x1 = c["obs_x_mm"], c["obs_x_mm"] + c["obs_w_mm"]
    T = T or c.get("T", 8.0)
    traj, frames = [], []
    t_on = t_over = None
    tol = 0.6 * c.get("h_um", 185.0) * 1e-3          # node centre within ~h/2 of a surface = touching it
    for k in range(int(T / 0.02)):
        s.advance(0.02)
        X = s.x * 1e3
        com = X.mean(0)
        frames.append(X.copy())
        traj.append((s.t, com[0], com[1]))
        # on top: every node above the top face, at least one touching it, and all within its x span
        on_top = (X[:, 1].min() > h - 0.05 and X[:, 1].min() < h + tol
                  and X[:, 0].min() > x0 - 0.05 and X[:, 0].max() < x1 + 0.05)
        if t_on is None and on_top:
            t_on = s.t
        if t_on is not None and t_over is None and X[:, 0].min() > x1 and X[:, 1].min() < tol:
            t_over = s.t                                   # back on the substrate beyond the far face
    P = np.array(traj)
    zmax = P[:, 2].max()
    res = dict(case=c, t_on_top=t_on, t_over=t_over, z_com_max_mm=round(float(zmax), 3),
               x_end_mm=round(float(P[-1, 1]), 3), z_end_mm=round(float(P[-1, 2]), 3),
               success=t_on is not None and t_over is not None)
    s._frames = np.array(frames)
    s._traj = P
    if verbose:
        print(json.dumps(res), flush=True)
    return s, res


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--sweep", action="store_true")
    ap.add_argument("--run")
    ap.add_argument("--T", type=float, default=8.0)
    a = ap.parse_args()
    os.makedirs(OUT, exist_ok=True)
    base = dict(L_mm=4.9, w_mm=1.7, h_um=185.0, Br=1.10, mu=1.0, obs_h_mm=1.9, obs_w_mm=8.0, T=a.T)
    if a.sweep:
        rows = []
        for depth, om, ox, x0 in itertools.product([15.0, 25.0, 38.48], [-0.68, -1.5], [-4.0, -2.0], [-7.0]):
            c = dict(base, depth_mm=depth, omega_rev=om, obs_x_mm=ox, x0_mm=x0)
            tic = time.time()
            _, r = run_case(c)
            r["wall_s"] = round(time.time() - tic, 1)
            print(json.dumps({k: r[k] for k in ("success", "t_on_top", "z_com_max_mm", "x_end_mm", "z_end_mm", "wall_s")}),
                  {k: c[k] for k in ("depth_mm", "omega_rev", "obs_x_mm", "x0_mm")}, flush=True)
            rows.append(r)
        json.dump(rows, open(os.path.join(OUT, "sweep.json"), "w"), indent=1, default=float)
    if a.run:
        c = json.load(open(a.run))
        s, r = run_case(c, verbose=True)
        s.save_csv(os.path.join(OUT, os.path.splitext(os.path.basename(a.run))[0] + "_history.csv"))


# ----------------------------------------------------------------------------- demo outputs
DEMO = dict(L_mm=3.7, w_mm=1.5, h_um=185.0, arc_deg=1.0, beta_deg=0.0, Br=1.10, mu=1.0, depth_mm=38.48,
            omega_rev=-0.68, obs_x_mm=-3.0, obs_w_mm=6.0, obs_h_mm=1.9, x0_mm=-7.0, T=4.0)
RING = dict(DEMO, arc_deg=340.0, beta_deg=45.0)      # the provided sample (Hu et al. profile on a 340 deg ring)


def draw(ax, c, X, t, alpha_deg=None, title=None):
    import matplotlib.patches as mp
    h = c["obs_h_mm"]
    ax.add_patch(mp.Rectangle((-30, -1.0), 60, 1.0, color="#cfcfcf", lw=0))
    ax.add_patch(mp.Rectangle((c["obs_x_mm"], 0), c["obs_w_mm"], h, color="#8c8c8c", lw=0))
    ax.plot(X[:, 0], X[:, 1], "-", color="#e07b00", lw=2.2, solid_capstyle="round")
    ax.plot(X[0, 0], X[0, 1], "o", color="white", mec="#e07b00", ms=3)
    ax.annotate("", xy=(c["obs_x_mm"] - 0.4, h), xytext=(c["obs_x_mm"] - 0.4, 0),
                arrowprops=dict(arrowstyle="<->", lw=0.8))
    ax.text(c["obs_x_mm"] - 0.6, h / 2, f"h = {h:.2f} mm\n= {h / (c['h_um'] * 1e-3):.1f} t", ha="right", va="center", fontsize=8)
    ax.text(0.01, 0.97, f"t = {t:.2f} s", transform=ax.transAxes, va="top", fontsize=9)
    ax.set_aspect("equal")
    ax.set_xlim(-9, 9); ax.set_ylim(-1, 6.3)
    ax.set_xlabel("x (mm)"); ax.set_ylabel("z (mm)")
    if title:
        ax.set_title(title, fontsize=10)


def demo():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import cv2
    os.makedirs(OUT, exist_ok=True)
    results = {}
    for name, c in (("tumbler", DEMO), ("ring", RING)):
        s, r = run_case(dict(c))
        results[name] = (s, r)
        print(name, json.dumps({k: r[k] for k in ("success", "t_on_top", "t_over", "x_end_mm")}), flush=True)
        F, P = s._frames, s._traj
        np.savez_compressed(os.path.join(OUT, f"obstacle_{name}_frames.npz"), frames_mm=F, t=P[:, 0], case=json.dumps(c))
    # height sweep (pass/fail table)
    sweep = []
    for name, c in (("tumbler", DEMO), ("ring", RING)):
        for hh in (0.5, 1.0, 1.5, 1.9, 2.5, 3.0, 3.5):
            _, r = run_case(dict(c, obs_h_mm=hh, T=7.0))
            sweep.append(dict(robot=name, h_mm=hh, h_over_t=round(hh / 0.185, 1), success=r["success"],
                              t_on_top=r["t_on_top"], t_over=r["t_over"]))
            print("sweep", sweep[-1], flush=True)
    json.dump(dict(demo_case=DEMO, ring_case=RING, sweep=sweep,
                   demo=results["tumbler"][1], ring=results["ring"][1]), open(os.path.join(OUT, "obstacle_summary.json"), "w"),
              indent=1, default=float)
    # film strip: tumbler
    s, r = results["tumbler"]
    F, P = s._frames, s._traj
    fig, ax = plt.subplots(figsize=(10, 3.6))
    tt = P[:, 0]
    idx = [i for i in range(0, len(F), 4) if tt[i] <= (r["t_over"] or tt[-1]) + 0.6]
    cm = plt.get_cmap("viridis")
    draw(ax, DEMO, F[idx[0]], tt[idx[0]])
    for k, i in enumerate(idx):
        ax.plot(F[i][:, 0], F[i][:, 1], "-", color=cm(k / max(len(idx) - 1, 1)), lw=1.4, alpha=0.9)
    ax.texts[-1].set_text(f"snapshots every 0.08 s, colour = time (0 to {tt[idx[-1]]:.1f} s)")
    ax.set_xlim(-9, 9)
    ax.set_title("SIMULATION: re-magnetised flat sheet tumbles over a 1.9 mm step (h = 10.3 t); magnet 38.5 mm below, 0.68 rev/s", fontsize=9)
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "obstacle_tumbler_filmstrip.png"), dpi=160); plt.close(fig)
    # animations (both robots side by side)
    sr, rr = results["ring"]
    n = min(len(F), len(sr._frames))
    path = os.path.join(OUT, "obstacle_traversal.mp4")
    vw = None
    for i in range(0, n, 2):
        fig, axs = plt.subplots(2, 1, figsize=(8, 6))
        draw(axs[0], DEMO, F[i], tt[i], title="SIMULATION  re-magnetised flat sheet (uniform axial M): tumbles over")
        draw(axs[1], RING, sr._frames[i], tt[i], title="SIMULATION  provided ring robot (Hu profile, 340 deg): blocked")
        fig.tight_layout()
        fig.canvas.draw()
        img = np.asarray(fig.canvas.buffer_rgba())[:, :, :3][:, :, ::-1].copy()
        plt.close(fig)
        if vw is None:
            vw = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*"mp4v"), 25, (img.shape[1], img.shape[0]))
        vw.write(img)
    vw.release()
    print("outputs in", OUT)


if __name__ == "__main__":
    if "--demo" in sys.argv:
        demo()
    else:
        main()
