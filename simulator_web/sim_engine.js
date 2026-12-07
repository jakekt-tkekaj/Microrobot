// sim_engine.js — magnetic soft robot simulator, JavaScript port of magnetic_soft_robot_sim.py
// (same physics, same numbers; one addition: penetration push-out is capped at 20 mm/s), extended from the planar x-z model to the gimbal's 3-D workspace.
//
// Physics (unchanged from the validated Python model, see README_magnetic_soft_robot_sim.txt):
//   * cube magnet = k^3 point dipoles (Eq. 1), analytic field gradient
//   * sheet = n rigid-ish segments (axial springs), bending springs toward the rest arc, Kelvin-Voigt damping
//   * one magnetic dipole per joint, programmed profile psi(s) = beta - (arc/L) s in the material frame
//   * magnetic force f = grad(m.B) (Eq. 2) and torque m x B (Eq. 3) applied as segment force couples
//   * gravity, Stokes air drag, self-contact, semi-implicit Euler, impulse contact + Coulomb friction
//   * ground = plane z = 0 united with rigid obstacles (boxes, cylinders), signed-distance contact
//
// 3-D extension (reduced order, "2.5-D"): the magnet's pitch rotation happens in a vertical plane set
// by the gimbal yaw psi_y (unit u = (cos, sin) in the world x-y plane, normal n). The sheet deforms and
// rolls in that plane (full planar physics above, coordinate s along u), and the whole body also has
// one lateral degree of freedom e along n, driven by the lateral magnetic force sum(m . dB/dy) and
// resisted by Coulomb friction (mu x total normal force). When the yaw changes, the plane turns about
// the magnet's vertical axis and the body keeps its world position (its curl plane is assumed to
// follow the field plane, as the measured steering map shows: heading = const - 1.05 x yaw, rms 4 deg).
// World frame: x, y on the substrate (mm in the UI, m inside), z up, substrate top at z = 0.

const MU0 = 4e-7 * Math.PI;
const KMU = 1e-7; // mu0 / 4 pi

export const DEFAULTS = {
  omega_rev: 0.68,      // magnet pitch speed [rev/s], + = robot rolls toward +s (gimbal UP, measured 0.679 rev/s)
  magnet_angle_deg: 0,  // magnet angle offset [deg]
  yaw_deg: 0,           // gimbal yaw [deg]: direction of the magnet's rotation plane in the world x-y plane
  depth_mm: 38.48,      // substrate top -> magnet centre [mm] (measured on our rig)
  magnet_x_mm: 0, magnet_y_mm: 0, // magnet centre in the world x-y plane [mm]
  Br: 1.10,             // remanence [T] (Hall-measured field is ~25 % below N52's 1.45 T)
  cube_mm: 19.05,       // 3/4 in cube
  mag_sub: 2,           // cube split into mag_sub^3 dipoles
  L_mm: 3.31, w_mm: 1.40, h_um: 190, // our strip, calipers 6 Dec 2026 (was 4.9 / 1.7 / 185, inferred); Hu et al.: 3.7 / 1.5 / 185
  E_kPa: 8.45, rho: 1830, M_kA: 62,
  arc_deg: 257,         // rest arc: L / (pi x 1.47 mm side-view ring diameter) = 257 deg (was 340); ~1 = flat sheet
  beta_deg: 45,         // magnetisation phase beta_R (Hu et al.); 0 with a flat sheet = uniform axial M
  mu: 1.0,
  n_seg: 24,
  dt: 6e-6,             // max step [s] (capped at 0.35 x stability limit; 3e-6 and 6e-6 agree to 0.01 %)
  tau_visc: 1e-4,
  x0_mm: -6, y0_mm: 0,  // robot start in the world x-y plane [mm]
  g: 9.81,
  tilt_deg: 0,          // dish tilt [deg] (measured 6 Dec: 2.2 along the rolling line, 0.9 across); the rig sits on
  tilt_dir_deg: 0,      //   the slope, so only gravity's direction changes. tilt_dir = world heading of downhill [deg]
};

function wrap(a) {
  const t = 2 * Math.PI;
  return ((((a + Math.PI) % t) + t) % t) - Math.PI;
}

// s-interval where the line o + s u (world x-y, m) passes through an obstacle footprint (mm), or null
function cutLine(ob, ox, oy, u) {
  if (ob.type === 'box') {
    const lo = [ob.x0 * 1e-3, ob.y0 * 1e-3], hi = [ob.x1 * 1e-3, ob.y1 * 1e-3], o = [ox, oy];
    let s0 = -Infinity, s1 = Infinity;
    for (let d = 0; d < 2; d++) {
      if (Math.abs(u[d]) < 1e-12) { if (o[d] < lo[d] || o[d] > hi[d]) return null; continue; }
      let a = (lo[d] - o[d]) / u[d], b = (hi[d] - o[d]) / u[d]; if (a > b) [a, b] = [b, a];
      s0 = Math.max(s0, a); s1 = Math.min(s1, b);
    }
    return s0 < s1 ? [s0, s1] : null;
  }
  if (ob.type === 'cyl') {
    const cx = ob.cx * 1e-3 - ox, cy = ob.cy * 1e-3 - oy, r = ob.r * 1e-3;
    const sc = cx * u[0] + cy * u[1], dperp = Math.abs(-cx * u[1] + cy * u[0]);
    if (dperp >= r) return null;
    const half = Math.sqrt(r * r - dperp * dperp);
    return [sc - half, sc + half];
  }
  return null;
}

export class MagSim {
  constructor(params = {}) {
    this.p = { ...DEFAULTS, ...params };
    this.obstacles = params.obstacles || [];   // [{type:'box',x0,x1,y0,y1,h} | {type:'cyl',cx,cy,r,h}] in mm
    this.build();
  }

  // ------------------------------------------------------------------ parameters -> solver
  pack() {
    const p = this.p;
    const L = p.L_mm * 1e-3, w = p.w_mm * 1e-3, h = p.h_um * 1e-6;
    const n = p.n_seg | 0, ds = L / n, E = p.E_kPa * 1e3;
    this.ds = ds; this.h = h; this.w = w;
    this.ks = E * w * h / ds;
    this.kb = E * w * h ** 3 / 12 / ds;
    this.cs = this.ks * p.tau_visc;
    this.cb = this.kb * p.tau_visc;
    this.turn0 = (p.arc_deg * Math.PI / 180) / n;
    this.kc = 5 * this.ks; this.cc = this.kc * p.tau_visc;
    this.cair = 3 * Math.PI * 1.8e-5 * w / (n + 1);
    const a = p.cube_mm * 1e-3, k = p.mag_sub | 0;
    this.mmag = p.Br * a ** 3 / MU0 / k ** 3;
    this.cz = -p.depth_mm * 1e-3;
    const g1 = []; for (let i = 0; i < k; i++) g1.push(((i + 0.5) / k - 0.5) * a);
    const q = []; for (const gx of g1) for (const gy of g1) for (const gz of g1) q.push([gx, gy, gz]);
    this.q = q; this.K = q.length;
    this.sp = new Float64Array(this.K * 3); this.sm = new Float64Array(this.K * 3);
    this.omega = 2 * Math.PI * p.omega_rev;  // + rev/s: robot rolls toward +s (Python: -omega_rev CW)
    const m_min = 0.5 * p.rho * w * h * ds;
    const lam_k = 4 * this.ks + 16 * this.kb / ds ** 2;
    const lam_c = 4 * this.cs + 16 * this.cb / ds ** 2;
    this.dtStab = Math.min(2 * Math.sqrt(m_min / lam_k), 2 * m_min / lam_c);
    this.dt = Math.min(p.dt, 0.35 * this.dtStab);
    const yaw = p.yaw_deg * Math.PI / 180;
    this.u = [Math.cos(yaw), Math.sin(yaw)];
    this.nrm = [-Math.sin(yaw), Math.cos(yaw)];
    // gravity on a tilted dish: normal part gn, in-plane part gs (along +s), lateral part ge (along nrm)
    const tilt = (p.tilt_deg || 0) * Math.PI / 180, td = (p.tilt_dir_deg || 0) * Math.PI / 180;
    this.gn = p.g * Math.cos(tilt);
    this.gs = p.g * Math.sin(tilt) * Math.cos(td - yaw);
    this.ge = p.g * Math.sin(tilt) * Math.sin(td - yaw);
  }

  // ------------------------------------------------------------------ geometry
  build() {
    const p = this.p;
    this.pack();
    const n = p.n_seg | 0, N = n + 1, ds = this.ds, L = p.L_mm * 1e-3;
    this.N = N; this.L = L;
    this.x = new Float64Array(N * 2); this.v = new Float64Array(N * 2);
    this.mass = new Float64Array(N); this.mvol = new Float64Array(N); this.psi = new Float64Array(N);
    for (let i = 0; i < N; i++) {
      const wt = (i === 0 || i === N - 1) ? 0.5 : 1;
      const vol = this.w * this.h * ds * wt;
      this.mass[i] = p.rho * vol;
      this.mvol[i] = p.M_kA * 1e3 * vol;
      const marc = p.m_arc_deg ?? p.arc_deg;   // magnetisation wavelength; = arc (Hu profile, uniform M when curled), 0 = uniform along the sheet
      this.psi[i] = p.beta_deg * Math.PI / 180 - (marc * Math.PI / 180) * (i * ds) / L;
    }
    this.Mtot = this.mass.reduce((a, b) => a + b, 0);
    this.phiRest = new Float64Array(n);
    let px = 0, pz = 0;
    for (let e = 0; e < n; e++) {
      const ph = this.turn0 * e; this.phiRest[e] = ph;
      px += ds * Math.cos(ph); pz += ds * Math.sin(ph);
      this.x[2 * (e + 1)] = px; this.x[2 * (e + 1) + 1] = pz;
    }
    this.F = new Float64Array(N * 2); this.Fm = new Float64Array(N * 2); this.tq = new Float64Array(N);
    this.phi = new Float64Array(N - 1); this.om = new Float64Array(N - 1); this.il = new Float64Array(N - 1);
    this.T = new Float64Array(N - 1); this.Fn = new Float64Array(N); this.Ft = new Float64Array(N);
    this.slipN = new Float64Array(N);
    this.alphaRot = this.alphaRot || 0; this.t = 0; this.ghost = null;
    // world placement: lateral offset e and in-plane s of the start point, relative to the magnet axis
    const dx = p.x0_mm * 1e-3 - p.magnet_x_mm * 1e-3, dy = p.y0_mm * 1e-3 - p.magnet_y_mm * 1e-3;
    const s0 = dx * this.u[0] + dy * this.u[1];
    this.e = dx * this.nrm[0] + dy * this.nrm[1]; this.ve = 0;
    // orient: net moment along the local field at the ring centre height
    const R0 = L / (p.arc_deg * Math.PI / 180);
    const [Bx, Bz] = this.fieldAt(s0, R0);
    const M = this.Mnet();
    this.rotateBody(Math.atan2(Bz, Bx) - Math.atan2(M[1], M[0]));
    const c = this.com();
    let zmin = Infinity; for (let i = 0; i < N; i++) zmin = Math.min(zmin, this.x[2 * i + 1]);
    for (let i = 0; i < N; i++) { this.x[2 * i] += s0 - c[0]; this.x[2 * i + 1] += this.h / 2 - zmin; }
    this.relax();
    this.resetHistory();
  }

  rotateBody(ang) {
    const c = this.com(), ca = Math.cos(ang), sa = Math.sin(ang);
    for (let i = 0; i < this.N; i++) {
      const dx = this.x[2 * i] - c[0], dz = this.x[2 * i + 1] - c[1];
      this.x[2 * i] = c[0] + ca * dx - sa * dz; this.x[2 * i + 1] = c[1] + sa * dx + ca * dz;
      const vx = this.v[2 * i], vz = this.v[2 * i + 1];
      this.v[2 * i] = ca * vx - sa * vz; this.v[2 * i + 1] = sa * vx + ca * vz;
    }
  }

  relax(Tmax = 1.0, chunk = 0.01, tol = 1e-9) {
    const cairKeep = this.cair;
    let mm = 0; for (let i = 0; i < this.N; i++) mm += this.mass[i]; mm /= this.N;
    this.cair = mm / 2e-3;
    const n = Math.max(1, Math.floor(chunk / this.dt));
    const old = new Float64Array(this.x.length);
    for (let k = 0; k < Math.floor(Tmax / chunk); k++) {
      old.set(this.x);
      this.runSteps(n, 0.0, true);
      let d = 0; for (let i = 0; i < this.x.length; i++) d = Math.max(d, Math.abs(this.x[i] - old[i]));
      if (d < tol) break;
    }
    this.cair = cairKeep;
    this.v.fill(0); this.ve = 0;
  }

  // ------------------------------------------------------------------ magnet + field
  get alpha() { return this.alphaRot + this.p.magnet_angle_deg * Math.PI / 180; }

  placeSources(alpha) {
    const ca = Math.cos(alpha), sa = Math.sin(alpha), sp = this.sp, sm = this.sm, q = this.q;
    for (let k = 0; k < this.K; k++) {
      sp[3 * k] = q[k][0] * ca - q[k][2] * sa;               // magnet centre at s = 0 of the plane
      sp[3 * k + 1] = q[k][1];
      sp[3 * k + 2] = this.cz + q[k][0] * sa + q[k][2] * ca;
      sm[3 * k] = this.mmag * ca; sm[3 * k + 1] = 0; sm[3 * k + 2] = this.mmag * sa;
    }
  }

  // B (in-plane x=s and z), gradient (xx, xz, zz) and the lateral gradients (xy, zy) at (s, e, z)
  fieldGrad(px, py, pz, out) {
    let Bx = 0, Bz = 0, Gxx = 0, Gxz = 0, Gzz = 0, Gxy = 0, Gzy = 0;
    const sp = this.sp, sm = this.sm;
    for (let k = 0; k < this.K; k++) {
      const rx = px - sp[3 * k], ry = py - sp[3 * k + 1], rz = pz - sp[3 * k + 2];
      const ir2 = 1 / (rx * rx + ry * ry + rz * rz), ir3 = ir2 * Math.sqrt(ir2), ir5 = ir3 * ir2;
      const mx = sm[3 * k], my = sm[3 * k + 1], mz = sm[3 * k + 2];
      const mr = mx * rx + my * ry + mz * rz;
      Bx += KMU * (3 * mr * rx * ir5 - mx * ir3);
      Bz += KMU * (3 * mr * rz * ir5 - mz * ir3);
      const a = 3 * KMU * ir5, b = 5 * mr * ir2;
      Gxx += a * (2 * mx * rx + mr - b * rx * rx);
      Gxz += a * (mx * rz + mz * rx - b * rx * rz);
      Gzz += a * (2 * mz * rz + mr - b * rz * rz);
      Gxy += a * (mx * ry + my * rx - b * rx * ry);
      Gzy += a * (mz * ry + my * rz - b * rz * ry);
    }
    out[0] = Bx; out[1] = Bz; out[2] = Gxx; out[3] = Gxz; out[4] = Gzz; out[5] = Gxy; out[6] = Gzy;
  }

  fieldAt(s, z, alpha) {
    this.placeSources(alpha === undefined ? this.alpha : alpha);
    const o = new Float64Array(7); this.fieldGrad(s, this.e || 0, z, o);
    return [o[0], o[1]];
  }

  // ------------------------------------------------------------------ obstacles in the current plane
  // Each obstacle cut by the robot's vertical plane (line m + s u + e n) gives an s-interval and height.
  planeIntervals(all = false) {
    // The sheet has width w across the plane: an obstacle counts if it cuts any of the lines at
    // lateral offsets e - w/2, e, e + w/2 (union of the cut intervals).
    const out = [];
    const mx = this.p.magnet_x_mm * 1e-3, my = this.p.magnet_y_mm * 1e-3, u = this.u, nn = this.nrm;
    for (let j = 0; j < this.obstacles.length; j++) {
      const ob = this.obstacles[j];
      if (!all && this.ghost && this.ghost.has(j)) continue;
      let s0 = Infinity, s1 = -Infinity;
      for (const off of [-0.5 * this.w, 0, 0.5 * this.w]) {
        const e = this.e + off, ox = mx + e * nn[0], oy = my + e * nn[1];
        const iv = cutLine(ob, ox, oy, u);
        if (iv) { s0 = Math.min(s0, iv[0]); s1 = Math.max(s1, iv[1]); }
      }
      if (s0 < s1) out.push([s0, s1, ob.h * 1e-3, j]);
    }
    return out;
  }

  // signed distance to ground (plane z=0 + obstacle intervals) and outward normal (in-plane s, z)
  groundSdf(px, pz, iv, res) {
    let d = pz, nx = 0, nz = 1;
    for (let j = 0; j < iv.length; j++) {
      const ox0 = iv[j][0], ox1 = iv[j][1], oh = iv[j][2];
      const cx = 0.5 * (ox0 + ox1), hx = 0.5 * (ox1 - ox0), czz = 0.5 * oh, hz = 0.5 * oh;
      const qx = Math.abs(px - cx) - hx, qz = Math.abs(pz - czz) - hz;
      const sx = px >= cx ? 1 : -1, sz = pz >= czz ? 1 : -1;
      let db, bx, bz;
      if (qx > 0 || qz > 0) {
        const ax = qx > 0 ? qx : 0, az = qz > 0 ? qz : 0;
        db = Math.sqrt(ax * ax + az * az); bx = sx * ax / db; bz = sz * az / db;
      } else if (qx > qz) { db = qx; bx = sx; bz = 0; } else { db = qz; bx = 0; bz = sz; }
      if (db < d) { d = db; nx = bx; nz = bz; }
    }
    res[0] = d; res[1] = nx; res[2] = nz;
  }

  // ------------------------------------------------------------------ forces (same as Python compute_forces)
  computeForces() {
    const N = this.N, E = N - 1, x = this.x, v = this.v, F = this.F, T = this.T;
    const phi = this.phi, om = this.om, il = this.il;
    const ds = this.ds, ks = this.ks, kb = this.kb, cs = this.cs, cb = this.cb, turn0 = this.turn0;
    const h = this.h, kc = this.kc, cc = this.cc, g = this.gn, gs = this.gs, cair = this.cair;
    for (let i = 0; i < N; i++) {
      F[2 * i] = -cair * v[2 * i] + this.mass[i] * gs;
      F[2 * i + 1] = -cair * v[2 * i + 1] - this.mass[i] * g;
    }
    for (let e = 0; e < E; e++) {
      const dx = x[2 * e + 2] - x[2 * e], dz = x[2 * e + 3] - x[2 * e + 1];
      const l = Math.sqrt(dx * dx + dz * dz), inv = 1 / l, tx = dx * inv, tz = dz * inv;
      const dvx = v[2 * e + 2] - v[2 * e], dvz = v[2 * e + 3] - v[2 * e + 1];
      phi[e] = Math.atan2(dz, dx); il[e] = inv;
      om[e] = (-tz * dvx + tx * dvz) * inv;
      const f = ks * (l - ds) + cs * (dvx * tx + dvz * tz);
      F[2 * e] += f * tx; F[2 * e + 1] += f * tz; F[2 * e + 2] -= f * tx; F[2 * e + 3] -= f * tz;
      T[e] = 0;
    }
    for (let i = 1; i < N - 1; i++) {
      const d = wrap(phi[i] - phi[i - 1]) - turn0;
      const M = -kb * d - cb * (om[i] - om[i - 1]);
      T[i] += M; T[i - 1] -= M;
    }
    const o = this._fg || (this._fg = new Float64Array(7));
    let Fy = 0;
    for (let i = 0; i < N; i++) {
      let th;
      if (i === 0) th = phi[0]; else if (i === N - 1) th = phi[E - 1]; else th = phi[i - 1] + 0.5 * wrap(phi[i] - phi[i - 1]);
      const a = th + this.psi[i];
      const mux = this.mvol[i] * Math.cos(a), muz = this.mvol[i] * Math.sin(a);
      this.fieldGrad(x[2 * i], this.e, x[2 * i + 1], o);
      const fx = mux * o[2] + muz * o[3], fz = mux * o[3] + muz * o[4];
      const t = mux * o[1] - muz * o[0];
      Fy += mux * o[5] + muz * o[6];
      F[2 * i] += fx; F[2 * i + 1] += fz;
      this.Fm[2 * i] = fx; this.Fm[2 * i + 1] = fz; this.tq[i] = t;
      if (i === 0) T[0] += t; else if (i === N - 1) T[E - 1] += t; else { T[i - 1] += 0.5 * t; T[i] += 0.5 * t; }
    }
    for (let e = 0; e < E; e++) {
      const dx = x[2 * e + 2] - x[2 * e], dz = x[2 * e + 3] - x[2 * e + 1];
      const c = T[e] * il[e] * il[e];
      F[2 * e + 2] += -dz * c; F[2 * e + 3] += dx * c; F[2 * e] -= -dz * c; F[2 * e + 1] -= dx * c;
    }
    for (let i = 0; i < N; i++) for (let j = i + 3; j < N; j++) {
      const dx = x[2 * j] - x[2 * i], dz = x[2 * j + 1] - x[2 * i + 1], d2 = dx * dx + dz * dz;
      if (d2 < h * h && d2 > 1e-24) {
        const d = Math.sqrt(d2), nx = dx / d, nz = dz / d, pen = h - d;
        const vn = (v[2 * j] - v[2 * i]) * nx + (v[2 * j + 1] - v[2 * i + 1]) * nz;
        let f = kc * pen - cc * vn; if (f < 0) f = 0;
        F[2 * j] += f * nx; F[2 * j + 1] += f * nz; F[2 * i] -= f * nx; F[2 * i + 1] -= f * nz;
      }
    }
    this.Fy = Fy + this.Mtot * this.ge;           // + lateral gravity on a tilted dish
  }

  // ------------------------------------------------------------------ integrator (same as Python run_steps)
  runSteps(nsteps, omega, relaxing = false) {
    const N = this.N, x = this.x, v = this.v, dt = this.dt, hh = 0.5 * this.h, mu = this.p.mu;
    const iv = this.planeIntervals(), r = this._sd || (this._sd = new Float64Array(3));
    let slipC = 0;
    for (let i = 0; i < N; i++) { this.Fn[i] = 0; this.Ft[i] = 0; this.slipN[i] = 0; }
    let alpha = this.alpha;
    for (let s = 0; s < nsteps; s++) {
      let sPn = 0, sPv = 0;
      this.placeSources(alpha);
      this.computeForces();
      for (let i = 0; i < N; i++) {
        const m = this.mass[i];
        v[2 * i] += dt * this.F[2 * i] / m; v[2 * i + 1] += dt * this.F[2 * i + 1] / m;
        this.groundSdf(x[2 * i], x[2 * i + 1], iv, r);
        const gap = r[0] - hh, nx = r[1], nz = r[2];
        const vn = v[2 * i] * nx + v[2 * i + 1] * nz;
        if (gap + dt * vn < 0) {
          const vt = gap >= 0 ? -gap / dt : Math.min(-0.2 * gap / dt, 0.02);   // push-out capped at 20 mm/s
          const Pn = m * (vt - vn);
          if (Pn > 0) {
            v[2 * i] += (vt - vn) * nx; v[2 * i + 1] += (vt - vn) * nz;
            const tx = nz, tz = -nx;
            let vs = v[2 * i] * tx + v[2 * i + 1] * tz;
            let Pt = -m * vs;
            if (Math.abs(Pt) > mu * Pn) Pt = vs > 0 ? -mu * Pn : mu * Pn;
            v[2 * i] += Pt / m * tx; v[2 * i + 1] += Pt / m * tz;
            this.Fn[i] += Pn; this.Ft[i] += Pt;
            vs = v[2 * i] * tx + v[2 * i + 1] * tz;
            this.slipN[i] += Math.abs(vs) * dt;
            sPn += Pn; sPv += Pn * Math.abs(vs);
          }
        }
      }
      if (sPn > 0) slipC += sPv / sPn * dt;
      // lateral (out-of-plane) rigid-body motion: magnetic pull vs Coulomb friction on the contacts
      if (!relaxing) {
        this.ve += dt * this.Fy / this.Mtot;
        const Pf = mu * sPn, P = this.Mtot * this.ve;
        if (Math.abs(P) <= Pf) this.ve = 0; else this.ve -= Math.sign(P) * Pf / this.Mtot;
        this.e += dt * this.ve;
      }
      for (let i = 0; i < 2 * N; i++) x[i] += dt * v[i];
      alpha += omega * dt;
    }
    for (let i = 0; i < N; i++) { this.Fn[i] /= nsteps * dt; this.Ft[i] /= nsteps * dt; }
    this.alphaRot = alpha - this.p.magnet_angle_deg * Math.PI / 180;
    return slipC;
  }

  // ------------------------------------------------------------------ controls
  setParams(kw) {
    const rebuild = ['L_mm', 'w_mm', 'h_um', 'arc_deg', 'm_arc_deg', 'beta_deg', 'n_seg', 'rho', 'M_kA', 'x0_mm', 'y0_mm'];
    if (rebuild.some(k => k in kw && kw[k] !== this.p[k])) {
      // rebuild the robot: keep time and magnet angle; stay where it is unless a new start point was given
      const t = this.t, ar = this.alphaRot, w = this.comWorld(), moved = ('x0_mm' in kw && kw.x0_mm !== this.p.x0_mm) || ('y0_mm' in kw && kw.y0_mm !== this.p.y0_mm);
      Object.assign(this.p, kw);
      const keep = [this.p.x0_mm, this.p.y0_mm];
      if (!moved) { this.p.x0_mm = w[0] * 1e3; this.p.y0_mm = w[1] * 1e3; }
      this.alphaRot = ar; this.build(); this.p.x0_mm = keep[0]; this.p.y0_mm = keep[1];
      this.t = t; this.resetHistory();
      return;
    }
    if ('yaw_deg' in kw && kw.yaw_deg !== this.p.yaw_deg) this.setYaw(kw.yaw_deg);
    if ('magnet_x_mm' in kw || 'magnet_y_mm' in kw) {
      const w = this.comWorld();
      Object.assign(this.p, kw); this.pack(); this.reexpress(w);
    }
    Object.assign(this.p, kw); this.pack();
  }

  // yaw: the field plane turns about the magnet's vertical axis; the body keeps its world position
  setYaw(deg) {
    if (Math.abs(deg - this.p.yaw_deg) < 1e-9) return;
    const w = this.comWorld();
    this.p.yaw_deg = deg; this.pack(); this.reexpress(w);
  }

  // obstacles the body overlaps right after a yaw turn (the plane swept through them) are ignored
  // until the body has left them: the reduced model has no sideways collision, so they cannot push it.
  updateGhosts(add) {
    if (!this.obstacles.length) return;
    if (!this.ghost) this.ghost = new Set();
    const iv = this.planeIntervals(true), r = new Float64Array(3);
    for (const it of iv) {
      let inside = false;
      for (let i = 0; i < this.N && !inside; i++) {
        this.groundSdf(this.x[2 * i], this.x[2 * i + 1], [it], r);
        if (r[0] < 0.25 * this.h) inside = true;
      }
      if (add && inside) this.ghost.add(it[3]);
      if (!add && !inside) this.ghost.delete(it[3]);
    }
  }

  reexpress(wcom) {
    const mx = this.p.magnet_x_mm * 1e-3, my = this.p.magnet_y_mm * 1e-3;
    const dx = wcom[0] - mx, dy = wcom[1] - my;
    const sNew = dx * this.u[0] + dy * this.u[1];
    const c = this.com();
    for (let i = 0; i < this.N; i++) this.x[2 * i] += sNew - c[0];
    this.e = dx * this.nrm[0] + dy * this.nrm[1];
    this.ve = 0;
    this.updateGhosts(true);
  }

  advance(T) {
    const nrec = Math.max(1, Math.round(this.recDt / this.dt));
    const nch = Math.max(1, Math.round(T / (nrec * this.dt)));
    for (let k = 0; k < nch; k++) {
      const sc = this.runSteps(nrec, this.omega);
      this.t += nrec * this.dt;
      this.slipAcc += sc;
      if (this.ghost && this.ghost.size) this.updateGhosts(false);
      this.record();
    }
  }

  // ------------------------------------------------------------------ observables
  com() {
    let sx = 0, sz = 0; for (let i = 0; i < this.N; i++) { sx += this.mass[i] * this.x[2 * i]; sz += this.mass[i] * this.x[2 * i + 1]; }
    return [sx / this.Mtot, sz / this.Mtot];
  }
  comWorld() {               // [x, y, z] in m
    const c = this.com(), mx = this.p.magnet_x_mm * 1e-3, my = this.p.magnet_y_mm * 1e-3;
    return [mx + c[0] * this.u[0] + this.e * this.nrm[0], my + c[0] * this.u[1] + this.e * this.nrm[1], c[1]];
  }
  nodesWorld() {             // Float64Array [x,y,z]*N in m
    const out = new Float64Array(this.N * 3), mx = this.p.magnet_x_mm * 1e-3, my = this.p.magnet_y_mm * 1e-3;
    for (let i = 0; i < this.N; i++) {
      const s = this.x[2 * i];
      out[3 * i] = mx + s * this.u[0] + this.e * this.nrm[0];
      out[3 * i + 1] = my + s * this.u[1] + this.e * this.nrm[1];
      out[3 * i + 2] = this.x[2 * i + 1];
    }
    return out;
  }
  dipoleAngles() {
    const out = new Float64Array(this.N), N = this.N;
    const ph = []; for (let e = 0; e < N - 1; e++) ph.push(Math.atan2(this.x[2 * e + 3] - this.x[2 * e + 1], this.x[2 * e + 2] - this.x[2 * e]));
    for (let i = 0; i < N; i++) {
      const th = i === 0 ? ph[0] : i === N - 1 ? ph[N - 2] : ph[i - 1] + 0.5 * wrap(ph[i] - ph[i - 1]);
      out[i] = th + this.psi[i];
    }
    return out;
  }
  Mnet() {
    const a = this.dipoleAngles(); let mx = 0, mz = 0;
    for (let i = 0; i < this.N; i++) { mx += this.mvol[i] * Math.cos(a[i]); mz += this.mvol[i] * Math.sin(a[i]); }
    return [mx, mz];
  }
  bodyAngle() {
    let s = 0, c = 0;
    for (let e = 0; e < this.N - 1; e++) {
      const ph = Math.atan2(this.x[2 * e + 3] - this.x[2 * e + 1], this.x[2 * e + 2] - this.x[2 * e]);
      const d = ph - this.phiRest[e]; s += Math.sin(d); c += Math.cos(d);
    }
    return Math.atan2(s, c);
  }
  resetHistory() {
    this.recDt = 1e-3;
    this.hist = { t: [], x: [], y: [], z: [], s: [], theta: [], slip: [], alpha: [] };
    this.thPrev = this.bodyAngle(); this.thUnw = 0; this.slipAcc = 0;
    this.record();
  }
  record() {
    const H = this.hist, w = this.comWorld(), c = this.com();
    const th = this.bodyAngle(); this.thUnw += wrap(th - this.thPrev); this.thPrev = th;
    H.t.push(this.t); H.x.push(w[0]); H.y.push(w[1]); H.z.push(w[2]); H.s.push(c[0]);
    H.theta.push(this.thUnw); H.slip.push(this.slipAcc); H.alpha.push(this.alpha);
    if (H.t.length > 200000) for (const k in H) H[k] = H[k].filter((_, i) => i % 2 === 1);
  }
  // rolling stats between t0 and now (same definitions as Python rolling_stats)
  stats(t0 = 0) {
    const H = this.hist, i1 = H.t.length - 1;
    let i0 = i1; while (i0 > 0 && H.t[i0 - 1] >= t0) i0--;
    const ds = H.s[i1] - H.s[i0];
    const disp = Math.hypot(H.x[i1] - H.x[i0], H.y[i1] - H.y[i0]);
    const slip = H.slip[i1] - H.slip[i0];
    const turns = Math.abs(H.alpha[i1] - H.alpha[i0]) / (2 * Math.PI);
    const dt = H.t[i1] - H.t[i0];
    return { t_span: dt, ds_mm: ds * 1e3, disp_mm: disp * 1e3, slip_ratio: disp > 0 ? slip / disp : NaN,
             magnet_turns: turns, mm_per_turn: turns > 0.05 ? disp * 1e3 / turns : NaN,
             speed_mm_s: dt > 0 ? disp * 1e3 / dt : NaN, body_rev: (H.theta[i1] - H.theta[i0]) / (2 * Math.PI) };
  }
}

// ------------------------------------------------------------------ gimbal + autopilot
// The real gimbal: yaw servo is positional, 270 deg travel (command -135..+135, 0 = centre at power-up),
// slews ~45 deg/s; pitch servo spins the cube UP (+) or DOWN (-). Measured on the rig: rolling heading
// (camera frame, CCW from +x) = 86 deg - 1.05 x yaw for UP, +180 deg for DOWN (rms 4 deg).
// The simulator's field plane angle is therefore plane = YAW_OFFSET - yaw (slope 1: the field plane turns
// with the servo; the measured 1.05 is within the fit's scatter).
export const GIMBAL = { YAW_OFFSET: 86, YAW_MIN: -135, YAW_MAX: 135, YAW_RATE: 45 };

export function planeFromYaw(yaw) { return GIMBAL.YAW_OFFSET - yaw; }
export function yawFromPlane(plane) { return GIMBAL.YAW_OFFSET - plane; }
function wrapDeg(a) { return ((((a + 180) % 360) + 360) % 360) - 180; }

// Waypoint follower using only the real gimbal's two inputs (yaw angle, UP/DOWN pitch spin).
export class Autopilot {
  constructor(sim, waypoints, { speed_rev = 0.68, tol_mm = 0.8, yawRate = GIMBAL.YAW_RATE, timeout = 15 } = {}) {
    this.timeout = timeout;
    this.sim = sim; this.wp = waypoints.map(p => [...p]); this.k = 0;
    this.speed = Math.abs(speed_rev); this.tol = tol_mm; this.rate = yawRate;
    this.yaw = yawFromPlane(sim.p.yaw_deg); this.dir = 0; this.done = false; this.log = [];
  }
  // choose (yaw, dir) for a desired heading: UP rolls along the plane, DOWN against it
  choose(head) {
    const opts = [];
    for (const dir of [1, -1]) {
      const plane = dir > 0 ? head : head + 180;
      for (const kk of [-1, 0, 1]) {
        const y = wrapDeg(yawFromPlane(plane)) + 360 * kk;
        if (y >= GIMBAL.YAW_MIN && y <= GIMBAL.YAW_MAX) opts.push({ yaw: y, dir, cost: Math.abs(y - this.yaw) + (dir !== this.dir ? 5 : 0) });
      }
    }
    opts.sort((a, b) => a.cost - b.cost);
    return opts[0];
  }
  step(T) {                         // advance the simulation by T seconds under autopilot control
    const s = this.sim;
    if (this.done) { s.p.omega_rev = 0; s.pack(); s.advance(T); return; }
    const c = s.comWorld(), tgt = this.wp[this.k];
    const dx = tgt[0] - c[0] * 1e3, dy = tgt[1] - c[1] * 1e3, dist = Math.hypot(dx, dy);
    if (this.tk === undefined) this.tk = s.t;
    if (dist < this.tol || s.t - this.tk > this.timeout) {      // reached, or give up on it after timeout s
      if (dist >= this.tol) this.skipped = (this.skipped || 0) + 1;
      this.k++; this.tk = s.t; if (this.k >= this.wp.length) { this.done = true; }
      return this.step(T);
    }
    const head = Math.atan2(dy, dx) * 180 / Math.PI;
    const ch = this.choose(head);
    const dy_ = ch.yaw - this.yaw, maxd = this.rate * T;
    this.yaw += Math.max(-maxd, Math.min(maxd, dy_));
    // spin only when the plane is within 25 deg of where we want to go (else turn in place first)
    const aligned = Math.abs(dy_) < 25;
    this.dir = ch.dir;
    s.setYaw(planeFromYaw(this.yaw));
    s.p.omega_rev = aligned ? ch.dir * this.speed : 0; s.pack();
    s.advance(T);
    this.log.push([s.t, this.yaw, s.p.omega_rev, this.k]);
  }
}
