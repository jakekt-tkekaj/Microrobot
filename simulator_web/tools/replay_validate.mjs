// Replay every logged move on the simulator and compare its displacement with the camera's.
//   node tools/replay_validate.mjs            -> data/replay_validation.json
// A "move" = one UP or DOWN press, from the press until the next press (so it includes the coast).
// Each move is simulated from the robot's measured position at the press, with the recorded yaw and
// press duration and the Hall-calibrated pitch speeds (UP 0.679, DOWN 0.717 rev/s). No fitting.
import { readFileSync, writeFileSync } from 'node:fs';
import { MagSim, planeFromYaw } from '../sim_engine.js';
import { fileURLToPath } from 'node:url';
const here = fileURLToPath(new URL('..', import.meta.url));
const SPEED = { 1: 0.679, [-1]: 0.717 };
const extra = JSON.parse(process.argv[2] || '{}');

function moves(rows) {
  const out = []; let cur = null;
  for (let i = 0; i < rows.length; i++) {
    const [t, x, y, f, d, yaw] = rows[i];
    if (d !== 0 && (i === 0 || rows[i - 1][4] !== d)) { if (cur) { cur.i1 = i - 1; out.push(cur); } cur = { i0: i, dir: d, yaw, tp: 0 }; }
    if (cur && d !== 0 && i + 1 < rows.length) cur.tp += rows[i + 1][0] - t;
  }
  if (cur) { cur.i1 = rows.length - 1; out.push(cur); }
  return out;
}
const lastFound = (rows, i, lo) => { for (let k = i; k >= lo; k--) if (rows[k][3]) return k; return -1; };
const firstFound = (rows, i, hi) => { for (let k = i; k <= hi; k++) if (rows[k][3]) return k; return -1; };

const result = { params: extra, runs: [] };
const ONLY = (process.argv[4] || '').split(',').filter(Boolean);
for (const id of ['steering_map', 'closed_loop', 'steered_20261206']) {
  if (ONLY.length && !ONLY.includes(id)) continue;
  const META = JSON.parse(readFileSync(`${here}data/replay_${id}.json`));
  const R = META.rows;
  // 6 Dec replay: its own steering offset, and the move is driven row by row (yaw and spin speed change during a
  // press: closed-loop curves with spin + yaw together, firmware v3 adaptive spin). 5 Dec runs: unchanged procedure.
  const OFF = META.yaw_offset_deg, rowDriven = Number.isFinite(OFF);
  const ms = moves(R), res = [];
  for (const m of ms) {
    const a = lastFound(R, m.i0, Math.max(0, m.i0 - 5)), b = lastFound(R, m.i1, m.i0 + 1);
    if (a < 0 || b < 0 || R[b][0] - R[m.i0][0] < m.tp + 0.2) continue;   // need a fix before the press and after the coast
    const T = R[b][0] - R[m.i0][0];
    let s, c0, c1;
    if (!rowDriven) {
      s = new MagSim({ ...extra, x0_mm: R[a][1], y0_mm: R[a][2], yaw_deg: planeFromYaw(m.yaw), omega_rev: m.dir * SPEED[m.dir] });
      c0 = s.comWorld();
      s.advance(m.tp); s.p.omega_rev = 0; s.pack(); s.advance(Math.max(0.01, T - m.tp));
      c1 = s.comWorld();
    } else {
      s = new MagSim({ ...extra, x0_mm: R[a][1], y0_mm: R[a][2], yaw_deg: OFF - R[m.i0][5], omega_rev: 0 });
      c0 = s.comWorld();
      for (let k = m.i0; k < b; k++) {
        const r = R[k], dt = R[k + 1][0] - r[0];
        s.setYaw(OFF - r[5]);
        s.p.omega_rev = r[4] * (r.length > 6 ? r[6] : SPEED[r[4] || 1]); s.pack();
        if (dt > 0) s.advance(dt);
      }
      c1 = s.comWorld();
    }
    const real = [R[b][1] - R[a][1], R[b][2] - R[a][2]], sim = [(c1[0] - c0[0]) * 1e3, (c1[1] - c0[1]) * 1e3];
    const dr = Math.hypot(...real), dsim = Math.hypot(...sim);
    const hr = Math.atan2(real[1], real[0]) * 180 / Math.PI, hs = Math.atan2(sim[1], sim[0]) * 180 / Math.PI;
    let dh = ((hs - hr + 540) % 360) - 180;
    const r0 = Math.hypot(R[a][1], R[a][2]);
    res.push({ t: R[m.i0][0], dir: m.dir, yaw: m.yaw, press_s: +m.tp.toFixed(3), start: [R[a][1], R[a][2]], r0_mm: +r0.toFixed(2),
      real_mm: real.map(v => +v.toFixed(3)), sim_mm: sim.map(v => +v.toFixed(3)), real_len: +dr.toFixed(3), sim_len: +dsim.toFixed(3),
      len_err_pct: +(100 * (dsim - dr) / dr).toFixed(1), heading_err_deg: +dh.toFixed(1), endpoint_err_mm: +Math.hypot(sim[0] - real[0], sim[1] - real[1]).toFixed(3) });
    console.log(id, JSON.stringify(res[res.length - 1]));
  }
  const ok = res.filter(r => r.real_len > 1.0);
  const mean = a => a.reduce((x, y) => x + y, 0) / a.length;
  const rms = a => Math.sqrt(mean(a.map(v => v * v)));
  const summ = {
    moves: ok.length, mean_len_err_pct: +mean(ok.map(r => r.len_err_pct)).toFixed(1), mean_abs_len_err_pct: +mean(ok.map(r => Math.abs(r.len_err_pct))).toFixed(1),
    rms_heading_err_deg: +rms(ok.map(r => r.heading_err_deg)).toFixed(1), mean_endpoint_err_mm: +mean(ok.map(r => r.endpoint_err_mm)).toFixed(2),
    mean_real_len_mm: +mean(ok.map(r => r.real_len)).toFixed(2),
    up: { n: ok.filter(r => r.dir > 0).length, mean_len_err_pct: +mean(ok.filter(r => r.dir > 0).map(r => r.len_err_pct)).toFixed(1) },
    down: { n: ok.filter(r => r.dir < 0).length, mean_len_err_pct: +mean(ok.filter(r => r.dir < 0).map(r => r.len_err_pct)).toFixed(1) },
  };
  console.log(id, 'SUMMARY', JSON.stringify(summ));
  result.runs.push({ id, summary: summ, moves: res });
}
writeFileSync(`${here}data/replay_validation${process.argv[3] || ''}.json`, JSON.stringify(result, null, 1));
