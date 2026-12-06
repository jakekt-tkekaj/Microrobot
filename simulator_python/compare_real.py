"""Run the simulator at today's real setup and report mm per magnet turn (compare with auto_roll)."""
import sys, os, time, json, itertools
sys.path.insert(0, os.path.dirname(__file__))
import magnetic_soft_robot_sim as M
cases = []
for L, depth, Br, (lab, om) in itertools.product([4.9], [25.0, 40.0], [1.10, 1.45], [("up", 0.679), ("down", -0.717)]):
    s = M.Sim(L_mm=L, w_mm=1.7, depth_mm=depth, Br=Br, omega_rev=om)
    tic = time.time(); s.advance(6.0); r = M.rolling_stats(s, t0=1.0)
    r.update(L=L, depth=depth, Br=Br, dir=lab, omega=om, mm_per_turn=abs(r["dx_mm"]) / max(r["magnet_turns"], 1e-9), wall=time.time() - tic)
    print(json.dumps({k: (round(v, 3) if isinstance(v, float) else v) for k, v in r.items() if k in
          ("L", "depth", "Br", "dir", "mm_per_turn", "dtheta_rev", "magnet_turns", "dx_mm", "slip_ratio", "wall")}), flush=True)
    cases.append(r)
json.dump(cases, open(os.path.join(os.path.dirname(__file__), "compare", "real_setup.json"), "w"), indent=1, default=float)
