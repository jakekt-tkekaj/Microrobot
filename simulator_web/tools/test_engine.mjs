// Regression checks for the browser engine (node tools/test_engine.mjs). Reference values are from the
// Python simulator (compare/real_setup_38p48.json, obstacle_output/obstacle_summary.json, --test suite).
import { MagSim, Autopilot, planeFromYaw } from '../sim_engine.js';
let fails = 0;
const check = (name, ok, info) => { console.log(`[${ok ? 'PASS' : 'FAIL'}] ${name}: ${info}`); if (!ok) fails++; };
const OLD = { L_mm: 4.9, w_mm: 1.7, h_um: 185, arc_deg: 340 };   // geometry the 5 Dec Python references used
const roll = (p, T = 5) => { const s = new MagSim(p); s.advance(1.0); const t0 = s.t; s.advance(T); return s.stats(t0); };

// Python's omega_rev is clockwise-positive, the browser engine's is the opposite, so Python +0.679 = here -0.679
let r = roll({ ...OLD, omega_rev: -0.679, depth_mm: 38.4815, x0_mm: 0, y0_mm: 0, yaw_deg: 0, dt: 3e-6 });
check('real setup, Python case +0.679 rev/s (5.258 mm/turn)', Math.abs(r.mm_per_turn - 5.258) / 5.258 < 0.01, r.mm_per_turn.toFixed(3));
r = roll({ ...OLD, omega_rev: 0.717, depth_mm: 38.4815, x0_mm: 0, y0_mm: 0, yaw_deg: 0, dt: 3e-6 });
check('real setup, Python case -0.717 rev/s (4.924 mm/turn)', Math.abs(r.mm_per_turn - 4.924) / 4.924 < 0.01, r.mm_per_turn.toFixed(3));
r = roll({ omega_rev: 1, depth_mm: 40, Br: 1.45, L_mm: 3.7, w_mm: 1.5, h_um: 185, arc_deg: 340, x0_mm: 0, y0_mm: 0, yaw_deg: 180 }, 3);
check('Hu et al. defaults ~4 mm/turn, slip < 3 %', Math.abs(r.mm_per_turn - 4.0) < 0.3 && r.slip_ratio < 0.03, `${r.mm_per_turn.toFixed(2)} mm/turn, slip ${(100 * r.slip_ratio).toFixed(2)} %`);
const a = roll({ ...OLD, omega_rev: 0.679, x0_mm: 0, y0_mm: 0, yaw_deg: 0, dt: 3e-6 }, 3), b = roll({ ...OLD, omega_rev: 0.679, x0_mm: 0, y0_mm: 0, yaw_deg: 0, dt: 6e-6 }, 3);
check('time step 3 vs 6 us agree to 0.5 %', Math.abs(a.mm_per_turn - b.mm_per_turn) / a.mm_per_turn < 0.005, `${a.mm_per_turn.toFixed(4)} vs ${b.mm_per_turn.toFixed(4)}`);
// measured geometry (calipers 6 Dec: L 3.31, w 1.40, h 190 um, arc 257 = the defaults), 6 whole magnet turns at the
// video-measured 50 % speed 0.754 rev/s; Python (predict_bench_20261206.py): UP 4.407, DOWN 4.366 mm/turn
for (const [lab, w, want] of [['UP', -0.754, 4.407], ['DOWN', 0.754, 4.366]]) {
  const q = roll({ omega_rev: w, depth_mm: 38.4815, x0_mm: 0, y0_mm: 0, yaw_deg: 0 }, 6 / 0.754);
  check(`measured strip (defaults), Python ${lab} 0.754 rev/s (${want} mm/turn)`, Math.abs(q.mm_per_turn - want) / want < 0.01, q.mm_per_turn.toFixed(3));
}
// tilted dish (6 Dec: 2.2 deg along the rolling line), downhill along +s at yaw 0; Python tilt_deg +2.2: UP 4.402 mm/turn
{
  const q = roll({ omega_rev: -0.754, depth_mm: 38.4815, x0_mm: 0, y0_mm: 0, yaw_deg: 0, tilt_deg: 2.2, tilt_dir_deg: 0 }, 6 / 0.754);
  check('tilted dish 2.2 deg, Python UP 0.754 rev/s (4.402 mm/turn)', Math.abs(q.mm_per_turn - 4.402) / 4.402 < 0.01, q.mm_per_turn.toFixed(3));
}
// direction follows the yaw plane
for (const yaw of [-90, 0, 60]) {
  const s = new MagSim({ omega_rev: 0.679, x0_mm: 0, y0_mm: 0, yaw_deg: planeFromYaw(yaw) }); const c0 = s.comWorld(); s.advance(3); const c1 = s.comWorld();
  const h = Math.atan2(c1[1] - c0[1], c1[0] - c0[0]) * 180 / Math.PI, want = planeFromYaw(yaw);
  const e = ((h - want + 540) % 360) - 180;
  check(`UP at yaw ${yaw} rolls toward ${want} deg`, Math.abs(e) < 5, `${h.toFixed(1)} deg`);
}
// obstacle: tumbler over 1.9 mm, ring blocked (Python: on top 1.06 s, over 2.42 s)
for (const [name, extra, want] of [['tumbler', { arc_deg: 1, beta_deg: 0 }, true], ['ring', {}, false]]) {
  const h = 1.9, x0 = -3, x1 = 3;
  const s = new MagSim({ L_mm: 3.7, w_mm: 1.5, h_um: 185, arc_deg: 340, omega_rev: 0.68, x0_mm: -7, y0_mm: 0, yaw_deg: 0, ...extra, obstacles: [{ type: 'box', x0, x1, y0: -10, y1: 10, h }] });
  let ton = null, tover = null; const tol = 0.6 * 0.185;
  for (let k = 0; k < 200; k++) {
    s.advance(0.02); const P = s.nodesWorld(); let xmin = 1e9, xmax = -1e9, zmin = 1e9;
    for (let i = 0; i < s.N; i++) { xmin = Math.min(xmin, P[3 * i] * 1e3); xmax = Math.max(xmax, P[3 * i] * 1e3); zmin = Math.min(zmin, P[3 * i + 2] * 1e3); }
    if (ton === null && zmin > h - 0.05 && zmin < h + tol && xmin > x0 - 0.05 && xmax < x1 + 0.05) ton = s.t;
    if (ton !== null && tover === null && xmin > x1 && zmin < tol) tover = s.t;
  }
  check(`obstacle 1.9 mm (10.3 t): ${name} ${want ? 'crosses' : 'is blocked'}`, (tover !== null) === want, `on top ${ton && ton.toFixed(2)} s, over ${tover && tover.toFixed(2)} s`);
}
// slalom with the autopilot
{
  const cones = [-5, 0, 5].map(cx => ({ type: 'cyl', cx, cy: 6, r: 0.6, h: 3 }));
  const s = new MagSim({ x0_mm: -10, y0_mm: 6, obstacles: cones, yaw_deg: planeFromYaw(86) });
  const ap = new Autopilot(s, [[-7.5, 6], [-5, 8.5], [-2.5, 6], [0, 3.5], [2.5, 6], [5, 8.5], [7.5, 6], [10, 6]], { speed_rev: 0.679 });
  while (!ap.done && s.t < 30) ap.step(0.01);
  check('cone slalom completes', ap.done, `${s.t.toFixed(1)} s`);
}
// lateral pull points to the axis and stays under friction at rest
{
  const s = new MagSim({ omega_rev: 0, x0_mm: 0, y0_mm: 4, yaw_deg: 0 }); s.advance(0.3);
  check('sideways pull toward the axis, held by friction', s.Fy < 0 && Math.abs(s.comWorld()[1] * 1e3 - 4) < 0.05, `Fy ${(s.Fy * 1e6).toFixed(1)} uN, y ${(s.comWorld()[1] * 1e3).toFixed(3)} mm`);
}
console.log(fails ? `${fails} FAILED` : 'all passed');
process.exit(fails ? 1 : 0);
