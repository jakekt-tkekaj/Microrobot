"""Simulator vs the 5 Dec 2026 closed-loop rolls: mm per magnet turn with the caliper-measured strip.
Measured = fitted rolling speed (last row of the session-2 auto_roll log) / Hall-calibrated magnet speed.
Writes compare_results/real_setup_5dec_measured_strip.json and data/figures/sim_vs_real_mm_per_turn.png.
Run: python compare_5dec.py            (--plot redraws from the saved JSON)"""
import csv, json, math, os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
OUT = os.path.join(HERE, "compare_results", "real_setup_5dec_measured_strip.json")
FIG = os.path.join(ROOT, "data", "figures", "sim_vs_real_mm_per_turn.png")
STRIP = dict(L_mm=3.31, w_mm=1.40, h_um=190.0, arc_deg=257.0)     # calipers + side view, 6 Dec
RING_D = 1.47                                                     # side-view mid-stroke diameter, mm
REV = {"up": 0.679, "down": 0.717}                                # Hall-calibrated magnet speed, rev/s

if "--plot" not in sys.argv:
    sys.path.insert(0, HERE)
    import magnetic_soft_robot_sim as M
    last = list(csv.DictReader(open(os.path.join(ROOT, "data", "logs", "autoroll_20261205_172459_runs.csv"))))[-1]
    meas = {d: float(last[f"k_{d}"]) / REV[d] for d in REV}
    res = {"strip": STRIP, "Br": 1.10, "measured_mm_per_turn": meas, "sim": []}
    for depth in (38.4815, 25.0):
        for d, sgn in (("up", 1), ("down", -1)):
            s = M.Sim(depth_mm=depth, Br=1.10, omega_rev=sgn * REV[d], **STRIP)
            s.advance(1.0 + 6.0 / REV[d])                         # 6 whole magnet turns after a 1 s settle
            r = M.rolling_stats(s, t0=1.0)
            res["sim"].append(dict(depth_mm=depth, dir=d, rev_s=REV[d], slip=r["slip_ratio"],
                                   mm_per_turn=abs(r["dx_mm"]) / r["magnet_turns"]))
    json.dump(res, open(OUT, "w"), indent=1, default=float)

res = json.load(open(OUT))
meas = res["measured_mm_per_turn"]
get = lambda depth, key: [next(r[key] for r in res["sim"] if r["depth_mm"] == depth and r["dir"] == d) for d in ("up", "down")]
groups = [[meas["up"], meas["down"]], get(38.4815, "mm_per_turn"), get(25.0, "mm_per_turn")]
slips = [None, get(38.4815, "slip"), get(25.0, "slip")]
for name, g in zip(("measured", "sim 38.48 mm", "sim 25 mm"), groups):
    print(f"{name:13s} UP {g[0]:.3f}  DOWN {g[1]:.3f}  mean {sum(g) / 2:.3f} mm/turn")
print("sim error %: UP {:.1f}  DOWN {:.1f}  mean {:.1f}".format(
    *(100 * (s / m - 1) for s, m in zip(groups[1], groups[0])), 100 * (sum(groups[1]) / sum(groups[0]) - 1)), "slips", slips)

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
fig, ax = plt.subplots(figsize=(7.5, 3.8))
for j, (lab, col) in enumerate((("UP", "#1f77b4"), ("DOWN", "#ff7f0e"))):
    xs = [i + (j - 0.5) * 0.36 for i in range(3)]
    ax.bar(xs, [g[j] for g in groups], 0.34, color=col, label=lab)
    for i, x in enumerate(xs):
        ax.text(x, groups[i][j] / 2, f"{groups[i][j]:.2f}", ha="center", va="center", color="white", fontsize=10)
        if slips[i]:
            ax.text(x, 0.3, f"slip {100 * slips[i][j]:.1f}%", ha="center", color="white", fontsize=8)
circ = math.pi * RING_D
ax.axhline(circ, color="k", ls="--", lw=0.8)
ax.text(2.47, circ + 0.1, f"pure rolling, ring Ø{RING_D} mm", ha="right", fontsize=8)
ax.set_xticks(range(3), ["Measured\n(5 Dec, closed-loop rolls)", "Sim, real depth 38.5 mm", "Sim, 25 mm (for contrast)"])
ax.set_xlim(-0.5, 2.5); ax.set_ylim(0, 7.2); ax.set_ylabel("mm per magnet turn")
ax.set_title("Roll distance per magnet turn: real strip vs simulator (L 3.31 mm, Br 1.10 T)", fontsize=10)
ax.legend(frameon=False, ncol=2, loc="upper right")
fig.tight_layout(); fig.savefig(FIG, dpi=150)
