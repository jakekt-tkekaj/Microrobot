"""Simulator vs the 6 Dec 2026 bench: mm per magnet turn and slip at the three distinct actuation
conditions (phone-video magnet speeds 0.305 / 0.482 / 0.754 rev/s), both directions, for
  - "default_5dec":  L 4.9 mm, w 1.7 mm, h 185 um, arc 340 deg (the geometry used up to 5 Dec)
  - "measured_257":  calipers L 3.31, w 1.40, h 190 um; arc 257 deg (L / pi*D with the side-view mid-stroke D 1.47 mm)
  - "measured_300":  same, arc 300 deg (side-view ring coverage)
Real setup throughout: magnet centre 38.48 mm below the surface, Br 1.10 T, mu 1, level dish.
Writes compare_results/bench_20261206_predictions.json. Run: python predict_bench_20261206.py"""
import json, os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import magnetic_soft_robot_sim as M

GEOMS = {
    "default_5dec": dict(L_mm=4.9, w_mm=1.7, h_um=185.0, arc_deg=340.0),
    "measured_257": dict(L_mm=3.31, w_mm=1.40, h_um=190.0, arc_deg=257.0),
    "measured_300": dict(L_mm=3.31, w_mm=1.40, h_um=190.0, arc_deg=300.0),
}
SPEEDS = (0.305, 0.482, 0.754)
MEASURED = {  # data/bench_20261206/speed_conditions.csv; DOWN uses the DOWN magnet speed (phone video IMG_5581)
    0.305: {"up": 4.810, "down": 4.937}, 0.482: {"up": 4.853, "down": 4.877}, 0.754: {"up": 4.511, "down": 4.807}}

sel = sys.argv[1:] or list(GEOMS)
out = []
for g, geo in ((k, GEOMS[k]) for k in sel):
    for rev in SPEEDS:
        for lab, sgn in (("up", 1), ("down", -1)):
            s = M.Sim(depth_mm=38.4815, Br=1.10, omega_rev=sgn * rev, **geo)
            T = 1.0 + 6.0 / rev                                # 6 whole magnet turns after the 1 s settle (polygon-rolling wobble averages out)
            s.advance(T)
            r = M.rolling_stats(s, t0=1.0)
            mpt = abs(r["dx_mm"]) / r["magnet_turns"]
            meas = MEASURED[rev][lab]
            rec = dict(geometry=g, rev_s=rev, dir=lab, sim_s=round(T, 2), mm_per_turn=round(mpt, 3), mm_per_s=round(mpt * rev, 3),
                       slip=round(r["slip_ratio"], 4), body_rev_per_magnet_rev=round(abs(r["dtheta_rev"]) / r["magnet_turns"], 3),
                       measured_mm_per_turn=meas, err_pct=round(100 * (mpt - meas) / meas, 1))
            out.append(rec)
            print(rec, flush=True)
os.makedirs(os.path.join(HERE, "compare_results"), exist_ok=True)
fn = os.path.join(HERE, "compare_results", "bench_20261206_predictions.json")
old = [r for r in (json.load(open(fn)) if os.path.exists(fn) else []) if r["geometry"] not in sel]
json.dump(old + out, open(fn, "w"), indent=1, default=float)
