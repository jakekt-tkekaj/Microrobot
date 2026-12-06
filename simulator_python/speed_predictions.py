"""Simulator predictions for the bench speed conditions (real setup: depth 38.48 mm, Br 1.10 T,
strip L 4.9 mm / w 1.7 mm / h 185 um). mm per magnet turn and slip vs magnet speed, both directions.
The rev/s for 50 % and 100 % pitch speed are measured on the bench (Hall); this sweep brackets them."""
import json, os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import magnetic_soft_robot_sim as M
out = []
for rev in (0.3, 0.45, 0.68, 0.9, 1.2):
    for lab, sgn in (("up", 1), ("down", -1)):
        s = M.Sim(L_mm=4.9, w_mm=1.7, depth_mm=38.4815, Br=1.10, omega_rev=sgn * rev)
        T = max(4.0, 3.5 / rev)
        s.advance(T); r = M.rolling_stats(s, t0=1.0)
        mpt = abs(r["dx_mm"]) / r["magnet_turns"]
        out.append(dict(rev_s=rev, dir=lab, mm_per_turn=round(mpt, 3), mm_per_s=round(mpt * rev, 3), slip=round(r["slip_ratio"], 4)))
        print(out[-1], flush=True)
json.dump(out, open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "compare", "speed_predictions.json"), "w"), indent=1)
