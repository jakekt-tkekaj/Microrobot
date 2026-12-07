// sim_host.js — owns one MagSim and drives it in real time from the page's commands.
// Used inside the Web Worker (sim_worker.js) and, if module workers are unavailable, on the page itself.
//
// Commands (all positions in the camera/tracker frame, mm; yaw = gimbal yaw command, deg):
//   {cmd:'init', params, obstacles, dir, gimbal_yaw, schedule?, autopilot?, paused?}
//   {cmd:'replay', params, rows, reanchor}       rows = [t, x, y, found, dir, yaw] from a logged run
//   {cmd:'set', params}    {cmd:'yaw', yaw}    {cmd:'yawHold', sign}   {cmd:'pitch', dir}
//   {cmd:'speed', scale}   {cmd:'pause', on}
// Frames out: {type:'frame', ...} ~30 Hz; {type:'ready'}; {type:'replayEnd'}; {type:'error', msg}
import { MagSim, Autopilot, planeFromYaw, GIMBAL } from './sim_engine.js';

export function createHost(post) {
  let sim = null, ap = null, paused = false, scale = 1.0, dir = 0;
  let speed = { 1: 0.679, [-1]: 0.717 };
  let yawCmd = 0, yawTarget = 0, yawHold = 0;
  let schedule = null, tStart = 0, trail = [], lastTrail = -1;
  let replay = null, baseParams = null, obstacles = [];
  let yawOffset = GIMBAL.YAW_OFFSET, rowSpeed = 0;   // per-replay steering offset; per-row spin speed (rev/s), if logged
  const plane = (y) => yawOffset - y;
  let wallPrev = 0, rtf = 1;
  const FRAME = 1 / 30;

  function frame() {
    const c = sim.comWorld();
    if (sim.t - lastTrail > 0.02) { trail.push([sim.t, c[0] * 1e3, c[1] * 1e3, c[2] * 1e3]); lastTrail = sim.t; }
    const st = sim.stats(Math.max(0, sim.t - 2.0));
    const nodes = sim.nodesWorld(), ang = sim.dipoleAngles();
    post({
      type: 'frame', t: sim.t, nodes, ang, alpha: sim.alpha, plane: sim.p.yaw_deg, yaw: yawCmd, dir,
      omega_rev: sim.p.omega_rev, com: c, Fy: sim.Fy || 0, stats: st, trail: trail.splice(0), dt: sim.dt, rtf,
      params: { depth_mm: sim.p.depth_mm, Br: sim.p.Br, cube_mm: sim.p.cube_mm, w_mm: sim.p.w_mm, h_um: sim.p.h_um, L_mm: sim.p.L_mm },
      autopilot: ap ? { k: ap.k, n: ap.wp.length, done: ap.done } : null,
      replay: replay ? { k: replay.k, t: replayTime(), n: replay.rows.length, moves: replay.moves } : null,
    }, [nodes.buffer, ang.buffer]);
  }

  const replayTime = () => replay.rows[0][0] + (sim.t - tStart);

  function drive() { sim.p.omega_rev = dir * (replay && rowSpeed > 0 ? rowSpeed : speed[dir || 1]); sim.pack(); }

  function slewYaw(T) {        // positional servo: slews toward its commanded angle at its real rate
    if (yawHold) yawTarget = yawHold > 0 ? GIMBAL.YAW_MAX : GIMBAL.YAW_MIN;
    const d = yawTarget - yawCmd, m = GIMBAL.YAW_RATE * T;
    if (Math.abs(d) > 1e-9) { yawCmd += Math.max(-m, Math.min(m, d)); sim.setYaw(plane(yawCmd)); }
  }

  function newSim(p, x0, y0) {
    const t = sim ? sim.t : 0;
    sim = new MagSim({ ...p, x0_mm: x0, y0_mm: y0, yaw_deg: plane(yawCmd), omega_rev: 0, obstacles });
    sim.t = t; sim.resetHistory();
    drive();
  }

  function runSchedule() {
    if (!schedule) return;
    while (schedule.length && schedule[0].t <= sim.t - tStart) {
      const ev = schedule.shift();
      if ('yaw' in ev) yawTarget = ev.yaw;
      if ('dir' in ev) { dir = ev.dir; drive(); }
    }
  }

  function runReplay() {
    const R = replay.rows, tr = replayTime();
    while (replay.k + 1 < R.length && R[replay.k + 1][0] <= tr) {
      replay.k++;
      const r = R[replay.k], prev = R[replay.k - 1];
      yawTarget = r[5];
      if (r.length > 6 && r[6] > 0 && Math.abs(r[6] - rowSpeed) > 0.005) { rowSpeed = r[6]; if (dir) drive(); }
      if (r[4] !== dir) {
        if (r[4] !== 0 && replay.reanchor) {          // new press: restart from the measured position
          let j = replay.k; while (j > 0 && !R[j][3]) j--;
          if (R[j][3]) { const keep = yawCmd; yawCmd = prev[5]; newSim(baseParams, R[j][1], R[j][2]); yawCmd = keep; trail.push(null); replay.moves++; }
        }
        dir = r[4]; drive();
      }
    }
    if (replay.k + 1 >= R.length && !replay.ended) { replay.ended = true; paused = true; post({ type: 'replayEnd' }); }
  }

  let busy = false;
  function loop() {
    const now = performance.now();
    if (!sim || paused || busy) { wallPrev = now; return; }
    busy = true;
    try {
      const target = Math.min(0.1, (now - (wallPrev || now - FRAME * 1000)) / 1000) * scale;
      wallPrev = now;
      const chunk = 0.01, n = Math.max(1, Math.round(target / chunk));
      let done = 0;
      for (let k = 0; k < n && !paused; k++) {
        if (ap) {
          ap.step(chunk);
          yawCmd = ap.yaw; yawTarget = yawCmd; dir = Math.sign(sim.p.omega_rev);
        } else {
          if (replay) runReplay(); else runSchedule();
          slewYaw(chunk); sim.advance(chunk);
        }
        done++;
        if (performance.now() - now > 26) break;   // CPU-bound: fall behind real time instead of freezing
      }
      rtf = target > 0 ? (done * chunk) / (target / scale) : 1;
      frame();
    } catch (err) {
      post({ type: 'error', msg: String((err && err.stack) || err) });
      paused = true;
    }
    busy = false;
  }
  setInterval(loop, FRAME * 1000);

  function handle(m) {
    try {
      if (m.cmd === 'init' || m.cmd === 'replay') {
        const p = { ...m.params };
        if (p.speed_up) speed[1] = p.speed_up;
        if (p.speed_down) speed[-1] = p.speed_down;
        delete p.speed_up; delete p.speed_down;
        obstacles = m.obstacles || [];
        baseParams = p; ap = null; schedule = null; replay = null; yawHold = 0;
        yawOffset = (m.cmd === 'replay' && Number.isFinite(m.yaw_offset)) ? m.yaw_offset : GIMBAL.YAW_OFFSET;
        trail = []; lastTrail = -1; sim = null;
        if (m.cmd === 'init') {
          yawCmd = yawTarget = m.gimbal_yaw || 0; dir = m.dir || 0;
          newSim(p, p.x0_mm ?? 0, p.y0_mm ?? 0);
          schedule = m.schedule ? m.schedule.map(e => ({ ...e })) : null;
          ap = m.autopilot ? new Autopilot(sim, m.autopilot, { speed_rev: speed[1] }) : null;
        } else {
          const R = m.rows; let j = 0; while (j < R.length && !R[j][3]) j++;
          yawCmd = yawTarget = R[0][5]; dir = R[0][4];
          replay = { rows: R, k: 0, reanchor: !!m.reanchor, moves: 0 };
          rowSpeed = R[0].length > 6 ? R[0][6] : 0;
          newSim(p, R[j][1], R[j][2]);
        }
        tStart = sim.t; paused = !!m.paused;
        post({ type: 'ready', dt: sim.dt });
        frame();
      } else if (!sim) {
        return;
      } else if (m.cmd === 'set') {
        const p = {};
        for (const [k, v] of Object.entries(m.params)) if (Number.isFinite(v)) p[k] = v;
        if ('speed_up' in p) { speed[1] = p.speed_up; delete p.speed_up; }
        if ('speed_down' in p) { speed[-1] = p.speed_down; delete p.speed_down; }
        Object.assign(baseParams, p);
        sim.setParams(p); drive();
        if (ap) ap.speed = speed[1];
      } else if (m.cmd === 'yaw') {
        ap = null; schedule = null; replay = null; yawHold = 0;
        yawTarget = Math.max(GIMBAL.YAW_MIN, Math.min(GIMBAL.YAW_MAX, m.yaw));
      } else if (m.cmd === 'yawHold') {
        ap = null; schedule = null; replay = null;
        yawHold = m.sign; if (!m.sign) yawTarget = yawCmd;
      } else if (m.cmd === 'pitch') {
        ap = null; schedule = null; replay = null; dir = m.dir; drive();
      } else if (m.cmd === 'speed') {
        scale = m.scale;
      } else if (m.cmd === 'pause') {
        paused = m.on; wallPrev = performance.now();
      }
    } catch (err) {
      post({ type: 'error', msg: String((err && err.stack) || err) });
    }
  }
  return { handle };
}
