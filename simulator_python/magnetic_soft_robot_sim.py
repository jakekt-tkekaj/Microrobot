#!/usr/bin/env python3
"""
Magnetic soft robot simulator (planar, side view x-z).

Robot : sheet of NdFeB/Ecoflex (Hu et al., Nature 2018) pre-curled into a ring ('C').
        n rigid segments joined by flexible joints; one point dipole per joint
        (programmed magnetization stored in the material frame, rotates with it).
Magnet: 3/4" N52 cube below a rigid substrate, rotated in place about the y axis.
Physics (Abbott et al., Annu. Rev. 2020):
        B  : point-dipole field, Eq.(1), summed over a k^3 sub-dipole lattice of the cube
        f  = grad(m.B)  (analytic field-gradient tensor), Eq.(2)
        tau = m x B, Eq.(3), transmitted to the segments as force couples
        elasticity (stretch + bending to the ring rest curvature, Kelvin-Voigt damping),
        gravity, self-contact, unilateral substrate contact with Coulomb friction
        (Moreau-type velocity/impulse complementarity -> supports at zero gap, true stick/slip).
Nothing prescribes the robot's translation or rotation: only the magnet angle is driven.

Usage:
    python magnetic_soft_robot_sim.py              # interactive GUI
    python magnetic_soft_robot_sim.py --test       # physics validation suite (writes ./sim_output)
    python magnetic_soft_robot_sim.py --headless 4 # run 4 s with defaults, save plots + CSV
    python magnetic_soft_robot_sim.py --snapshot   # render one GUI frame to PNG (no display needed)
"""
import sys, subprocess, importlib, importlib.util, argparse, os, time, math, bisect

# ----------------------------------------------------------------------------- packages
REQUIRED = {"numpy": "numpy", "matplotlib": "matplotlib", "numba": "numba"}


def ensure_packages():
    """pip-install any missing required package into the running interpreter."""
    missing = [pip for mod, pip in REQUIRED.items() if importlib.util.find_spec(mod) is None]
    if missing:
        print("Installing:", " ".join(missing))
        subprocess.check_call([sys.executable, "-m", "pip", "install", *missing])
        importlib.invalidate_caches()


ensure_packages()

import numpy as np
try:
    from numba import njit
    HAVE_NUMBA = True
except Exception:                       # numba unavailable -> pure-python fallback (slow)
    HAVE_NUMBA = False
    def njit(*a, **k):
        return (lambda f: f) if not (a and callable(a[0])) else a[0]
    print("WARNING: numba not available, simulation will be very slow.")

MU0 = 4e-7 * math.pi
KMU = 1e-7                              # mu0 / 4pi

# ----------------------------------------------------------------------------- parameters
# SI internally; UI values in mm / um / kPa / rev/s.
DEFAULTS = dict(
    omega_rev=1.0,       # magnet speed [rev/s]; + = clockwise in the side view
    magnet_angle_deg=0.0,  # magnet magnetization angle offset (CCW from +x) [deg]
    depth_mm=40.0,       # substrate top surface -> magnet centre [mm]
    magnet_x_mm=0.0,     # magnet centre x [mm] (user input; can also follow the robot, see follow)
    follow=False,        # operator mode: magnet x tracks the robot (first-order lag tau_follow)
    tau_follow=0.3,      # [s]
    Br=1.45,             # remanence of N52 [T]
    cube_mm=19.05,       # 3/4 in cube
    mag_sub=2,           # cube discretised into mag_sub^3 point dipoles (1 = single dipole)
    L_mm=3.7, w_mm=1.5, h_um=185.0,    # robot length, width, thickness (Hu et al.)
    E_kPa=8.45,          # Young's modulus (uncertain model input)
    rho=1830.0,          # density Ecoflex+NdFeB 1:1 by mass [kg/m^3]
    M_kA=62.0,           # magnetization magnitude [kA/m] (Hu et al.)
    arc_deg=340.0,       # rest arc of the curled sheet (360 = closed ring; ends must clear thickness h)
    beta_deg=45.0,       # magnetization phase beta_R (Hu et al.)
    mu=1.0,              # robot/substrate Coulomb friction (silicone elastomers on smooth rigid surfaces ~1)
    n_seg=24,            # number of rigid segments
    dt=3e-6,             # max physics step [s]; reduced automatically to 0.35x the stability limit
    tau_visc=1e-4,       # Kelvin-Voigt time of the elastomer [s] (loss tangent ~0.1 at ~150 Hz)
    x0_mm=0.0,           # initial robot x [mm]
    g=9.81,
    tilt_deg=0.0,        # substrate tilt in the rolling plane [deg]; > 0 = downhill toward +x (the rig is level-mounted
                         #   on a slope: only gravity's direction changes, the magnet-substrate geometry does not)
    obs_x_mm=0.0,        # rigid step obstacle (box on the substrate): left face x [mm]
    obs_w_mm=0.0,        #   width along x [mm] (top surface length)
    obs_h_mm=0.0,        #   height [mm]; 0 = no obstacle (flat substrate, the validated default)
)
RAMP_KEYS = {"depth_mm", "Br", "magnet_angle_deg", "magnet_x_mm", "omega_rev"}
RAMP_T = 0.3                                     # [s] GUI magnet moves: like a hand-moved magnet   # magnet pose/strength: changed smoothly in the GUI
REBUILD_KEYS = {"L_mm", "w_mm", "h_um", "arc_deg", "beta_deg", "n_seg", "rho", "M_kA"}

# packed parameter vector indices (passed to the compiled kernel)
(I_DS, I_KS, I_KB, I_CS, I_CB, I_TURN0, I_H, I_KC, I_CC, I_G, I_MMAG,
 I_CX, I_CZ, I_CAIR, I_MU, I_OX0, I_OX1, I_OH, I_GX) = range(19)
NP = 19


# ----------------------------------------------------------------------------- kernels
@njit(cache=True, fastmath=True)
def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


@njit(cache=True, fastmath=True)
def place_sources(alpha, P, q, sp, sm):
    """Positions/moments of the cube's sub-dipoles for magnet angle alpha (rotation about y)."""
    ca, sa = math.cos(alpha), math.sin(alpha)
    for k in range(q.shape[0]):
        sp[k, 0] = P[I_CX] + q[k, 0] * ca - q[k, 2] * sa
        sp[k, 1] = q[k, 1]
        sp[k, 2] = P[I_CZ] + q[k, 0] * sa + q[k, 2] * ca
        sm[k, 0] = P[I_MMAG] * ca
        sm[k, 1] = 0.0
        sm[k, 2] = P[I_MMAG] * sa


@njit(cache=True, fastmath=True)
def field_grad(px, pz, sp, sm):
    """B (x,z) and gradient tensor (xx,xz,zz) at (px,0,pz) from point dipoles, Eq.(1) + analytic d/dr."""
    Bx = Bz = Gxx = Gxz = Gzz = 0.0
    for k in range(sp.shape[0]):
        rx = px - sp[k, 0]; ry = -sp[k, 1]; rz = pz - sp[k, 2]
        ir2 = 1.0 / (rx * rx + ry * ry + rz * rz)
        ir3 = ir2 * math.sqrt(ir2)
        ir5 = ir3 * ir2
        mx = sm[k, 0]; my = sm[k, 1]; mz = sm[k, 2]
        mr = mx * rx + my * ry + mz * rz
        Bx += KMU * (3.0 * mr * rx * ir5 - mx * ir3)
        Bz += KMU * (3.0 * mr * rz * ir5 - mz * ir3)
        a = 3.0 * KMU * ir5
        b = 5.0 * mr * ir2
        Gxx += a * (2.0 * mx * rx + mr - b * rx * rx)
        Gxz += a * (mx * rz + mz * rx - b * rx * rz)
        Gzz += a * (2.0 * mz * rz + mr - b * rz * rz)
    return Bx, Bz, Gxx, Gxz, Gzz


@njit(cache=True, fastmath=True)
def compute_forces(x, v, P, psi, mvol, mass, sp, sm, F, Fm, tq, phi, om, il, T):
    """Total nodal force F (and potential energy). Fm/tq: magnetic force / torque per dipole."""
    N = x.shape[0]; E = N - 1
    ds = P[I_DS]; ks = P[I_KS]; kb = P[I_KB]; cs = P[I_CS]; cb = P[I_CB]
    turn0 = P[I_TURN0]; h = P[I_H]; kc = P[I_KC]; cc = P[I_CC]; g = P[I_G]; cair = P[I_CAIR]; gx = P[I_GX]
    U = 0.0
    for i in range(N):
        F[i, 0] = -cair * v[i, 0]
        F[i, 0] += mass[i] * gx                          # gravity along a tilted substrate (tilt_deg)
        F[i, 1] = -cair * v[i, 1] - mass[i] * g          # gravity
        U += mass[i] * (g * x[i, 1] - gx * x[i, 0])
    # --- segments: axial spring (+damping), angle, angular rate
    for e in range(E):
        dx = x[e + 1, 0] - x[e, 0]; dz = x[e + 1, 1] - x[e, 1]
        l = math.sqrt(dx * dx + dz * dz); inv = 1.0 / l
        tx = dx * inv; tz = dz * inv
        dvx = v[e + 1, 0] - v[e, 0]; dvz = v[e + 1, 1] - v[e, 1]
        phi[e] = math.atan2(dz, dx); il[e] = inv
        om[e] = (-tz * dvx + tx * dvz) * inv
        f = ks * (l - ds) + cs * (dvx * tx + dvz * tz)
        F[e, 0] += f * tx; F[e, 1] += f * tz
        F[e + 1, 0] -= f * tx; F[e + 1, 1] -= f * tz
        U += 0.5 * ks * (l - ds) ** 2
        T[e] = 0.0
    # --- bending at joints toward the ring rest curvature (turn0 per joint)
    for i in range(1, N - 1):
        d = wrap(phi[i] - phi[i - 1]) - turn0
        M = -kb * d - cb * (om[i] - om[i - 1])
        T[i] += M; T[i - 1] -= M
        U += 0.5 * kb * d * d
    # --- magnetic: dipole i at node i, direction = material angle theta_i + programmed psi_i
    for i in range(N):
        if i == 0:
            th = phi[0]
        elif i == N - 1:
            th = phi[E - 1]
        else:
            th = phi[i - 1] + 0.5 * wrap(phi[i] - phi[i - 1])
        a = th + psi[i]
        mux = mvol[i] * math.cos(a); muz = mvol[i] * math.sin(a)
        Bx, Bz, Gxx, Gxz, Gzz = field_grad(x[i, 0], x[i, 1], sp, sm)
        fx = mux * Gxx + muz * Gxz                    # f = grad(m.B)
        fz = mux * Gxz + muz * Gzz
        t = mux * Bz - muz * Bx                       # tau = m x B (about +y, CCW in view)
        F[i, 0] += fx; F[i, 1] += fz
        Fm[i, 0] = fx; Fm[i, 1] = fz; tq[i] = t
        U -= mux * Bx + muz * Bz
        if i == 0:
            T[0] += t
        elif i == N - 1:
            T[E - 1] += t
        else:
            T[i - 1] += 0.5 * t; T[i] += 0.5 * t
    # --- segment torques -> equivalent force couples on the segment end nodes
    for e in range(E):
        dx = x[e + 1, 0] - x[e, 0]; dz = x[e + 1, 1] - x[e, 1]
        c = T[e] * il[e] * il[e]
        F[e + 1, 0] += -dz * c; F[e + 1, 1] += dx * c
        F[e, 0] -= -dz * c; F[e, 1] -= dx * c
    # --- self contact (excluded volume, thickness h) between non-neighbour nodes
    for i in range(N):
        for j in range(i + 3, N):
            dx = x[j, 0] - x[i, 0]; dz = x[j, 1] - x[i, 1]
            d2 = dx * dx + dz * dz
            if d2 < h * h and d2 > 1e-24:
                d = math.sqrt(d2); nx = dx / d; nz = dz / d
                pen = h - d
                vn = (v[j, 0] - v[i, 0]) * nx + (v[j, 1] - v[i, 1]) * nz
                f = kc * pen - cc * vn
                if f < 0.0:
                    f = 0.0
                F[j, 0] += f * nx; F[j, 1] += f * nz
                F[i, 0] -= f * nx; F[i, 1] -= f * nz
                U += 0.5 * kc * pen * pen
    return U


@njit(cache=True, fastmath=True)
def ground_sdf(px, pz, ox0, ox1, oh):
    """Signed distance from (px, pz) to the solid ground = half-space z < 0 united with the box
    [ox0, ox1] x [0, oh] (oh <= 0: no box), and the outward unit normal of the nearest surface."""
    d, nx, nz = pz, 0.0, 1.0
    if oh > 0.0:
        cx = 0.5 * (ox0 + ox1); hx = 0.5 * (ox1 - ox0)
        cz = 0.5 * oh; hz = 0.5 * oh
        qx = abs(px - cx) - hx; qz = abs(pz - cz) - hz
        sx = 1.0 if px >= cx else -1.0; sz = 1.0 if pz >= cz else -1.0
        if qx > 0.0 or qz > 0.0:                 # outside the box
            ax = qx if qx > 0.0 else 0.0; az = qz if qz > 0.0 else 0.0
            db = math.sqrt(ax * ax + az * az)
            bx = sx * ax / db; bz = sz * az / db
        else:                                     # inside: push out through the nearest face
            if qx > qz:
                db = qx; bx = sx; bz = 0.0
            else:
                db = qz; bx = 0.0; bz = sz
        if db < d:
            d, nx, nz = db, bx, bz
    return d, nx, nz


@njit(cache=True, fastmath=True)
def run_steps(x, v, alpha, omega, nsteps, dt, P, psi, mvol, mass, q,
              sp, sm, F, Fm, tq, phi, om, il, T, Fn, Ft, slip):
    """Advance nsteps of semi-implicit Euler + substrate contact impulses.
    Fn/Ft: chunk-averaged normal/friction force per node; slip: |slip distance| per node."""
    N = x.shape[0]
    hh = 0.5 * P[I_H]; mu = P[I_MU]
    slip_c = 0.0                                          # load-weighted contact slip distance
    for i in range(N):
        Fn[i] = 0.0; Ft[i] = 0.0; slip[i] = 0.0
    for s in range(nsteps):
        sPn = 0.0; sPv = 0.0
        place_sources(alpha, P, q, sp, sm)
        compute_forces(x, v, P, psi, mvol, mass, sp, sm, F, Fm, tq, phi, om, il, T)
        for i in range(N):
            m = mass[i]
            v[i, 0] += dt * F[i, 0] / m
            v[i, 1] += dt * F[i, 1] / m
            # unilateral contact with the rigid ground: the z=0 plane, plus an optional box obstacle
            # [OX0, OX1] x [0, OH] (signed distance of the union, normal n, tangent t = (n_z, -n_x)).
            # With no obstacle this is exactly the original plane contact (n = (0, 1), t = (1, 0)).
            d, nx, nz = ground_sdf(x[i, 0], x[i, 1], P[I_OX0], P[I_OX1], P[I_OH])
            gap = d - hh
            vn = v[i, 0] * nx + v[i, 1] * nz
            if gap + dt * vn < 0.0:
                vt = -gap / dt if gap >= 0.0 else -0.2 * gap / dt   # land exactly at gap 0
                Pn = m * (vt - vn)
                if Pn > 0.0:
                    v[i, 0] += (vt - vn) * nx
                    v[i, 1] += (vt - vn) * nz
                    tx = nz; tz = -nx
                    vs = v[i, 0] * tx + v[i, 1] * tz
                    Pt = -m * vs                          # impulse needed to stick
                    if abs(Pt) > mu * Pn:                 # kinetic friction opposes slip
                        Pt = -mu * Pn if vs > 0.0 else mu * Pn
                    v[i, 0] += Pt / m * tx
                    v[i, 1] += Pt / m * tz
                    Fn[i] += Pn; Ft[i] += Pt
                    vs = v[i, 0] * tx + v[i, 1] * tz
                    slip[i] += abs(vs) * dt
                    sPn += Pn; sPv += Pn * abs(vs)
        if sPn > 0.0:
            slip_c += sPv / sPn * dt
        for i in range(N):
            x[i, 0] += dt * v[i, 0]
            x[i, 1] += dt * v[i, 1]
        alpha += omega * dt
    for i in range(N):
        Fn[i] /= nsteps * dt; Ft[i] /= nsteps * dt
    return alpha, slip_c


@njit(cache=True, fastmath=True)
def field_on_grid(X, Z, P, q, alpha):
    """B on a 2-D grid (for field lines / tests)."""
    sp = np.empty((q.shape[0], 3)); sm = np.empty((q.shape[0], 3))
    place_sources(alpha, P, q, sp, sm)
    Bx = np.empty(X.shape); Bz = np.empty(X.shape)
    for i in range(X.shape[0]):
        for j in range(X.shape[1]):
            b = field_grad(X[i, j], Z[i, j], sp, sm)
            Bx[i, j] = b[0]; Bz[i, j] = b[1]
    return Bx, Bz


# ----------------------------------------------------------------------------- simulation
class Sim:
    def __init__(self, **kw):
        self.p = dict(DEFAULTS)
        self.p.update(kw)
        self.rec_dt = 1e-3                      # history sample period [s]
        self.rec_cap = 100_000                  # stored samples before the history is thinned 2x
        self.ramps = {}                         # active parameter ramps {key: (from, to, t0, T)}
        self.build()

    # --- derived quantities ------------------------------------------------
    def _pack(self):
        p = self.p
        L, w, h = p["L_mm"] * 1e-3, p["w_mm"] * 1e-3, p["h_um"] * 1e-6
        n = int(p["n_seg"]); ds = L / n
        E = p["E_kPa"] * 1e3
        P = np.zeros(NP)
        P[I_DS] = ds
        P[I_KS] = E * w * h / ds                 # EA/ds
        P[I_KB] = E * w * h ** 3 / 12.0 / ds     # EI/ds
        P[I_CS] = P[I_KS] * p["tau_visc"]
        P[I_CB] = P[I_KB] * p["tau_visc"]
        P[I_TURN0] = math.radians(p["arc_deg"]) / n
        P[I_H] = h
        P[I_KC] = 5.0 * P[I_KS]
        P[I_CC] = P[I_KC] * p["tau_visc"]
        P[I_G] = p["g"] * math.cos(math.radians(p["tilt_deg"]))      # normal to the substrate
        P[I_GX] = p["g"] * math.sin(math.radians(p["tilt_deg"]))     # along +x (downhill toward +x for tilt > 0)
        a = p["cube_mm"] * 1e-3; k = int(p["mag_sub"])
        P[I_MMAG] = p["Br"] * a ** 3 / MU0 / k ** 3        # moment of each sub-dipole
        P[I_CX] = p["magnet_x_mm"] * 1e-3
        P[I_CZ] = -p["depth_mm"] * 1e-3
        P[I_CAIR] = 3 * math.pi * 1.8e-5 * w / (n + 1)    # Stokes drag in air (tiny)
        P[I_MU] = p["mu"]
        P[I_OX0] = p["obs_x_mm"] * 1e-3
        P[I_OX1] = (p["obs_x_mm"] + p["obs_w_mm"]) * 1e-3
        P[I_OH] = p["obs_h_mm"] * 1e-3 if p["obs_w_mm"] > 0 else 0.0
        g1 = ((np.arange(k) + 0.5) / k - 0.5) * a
        self.q = np.array([[gx, gy, gz] for gx in g1 for gy in g1 for gz in g1])
        self.P = P
        self.omega = -2 * math.pi * p["omega_rev"]       # + rev/s = clockwise = alpha decreasing
        # explicit-integration stability: elastic and Kelvin-Voigt limits of the stiffest node
        rho = p["rho"]; m_min = 0.5 * rho * w * h * ds
        lam_k = 4 * P[I_KS] + 16 * P[I_KB] / ds ** 2          # max stiffness eigenvalue (chain)
        lam_c = 4 * P[I_CS] + 16 * P[I_CB] / ds ** 2          # max damping eigenvalue
        dt_stab = min(2 * math.sqrt(m_min / lam_k), 2 * m_min / lam_c)
        self.dt = min(p["dt"], 0.35 * dt_stab)
        self.dt_stab = dt_stab
        k3 = self.q.shape[0]
        self.sp = np.zeros((k3, 3)); self.sm = np.zeros((k3, 3))

    def rest_shape(self, n, ds, turn0, phi0=0.0):
        phi = phi0 + turn0 * np.arange(n)
        x = np.zeros((n + 1, 2))
        x[1:, 0] = np.cumsum(ds * np.cos(phi)); x[1:, 1] = np.cumsum(ds * np.sin(phi))
        return x, phi

    def build(self, keep_state=False):
        """(Re)create robot geometry. Robot is placed on the substrate, already curled."""
        p = self.p
        keep = keep_state and hasattr(self, "x")
        xc_keep = self.com()[0] if keep else p["x0_mm"] * 1e-3
        th_keep = self.body_angle() if keep else None
        alpha_keep = self.alpha_rot if keep_state and hasattr(self, "alpha_rot") else 0.0
        t_keep = self.t if keep_state and hasattr(self, "t") else 0.0
        self._pack()
        n = int(p["n_seg"]); L = p["L_mm"] * 1e-3; ds = L / n
        h = p["h_um"] * 1e-6; w = p["w_mm"] * 1e-3
        N = n + 1
        self.N = N; self.L = L; self.ds = ds
        self.s = np.arange(N) * ds
        # lumped mass / magnetic volume (end nodes get half a segment)
        wts = np.full(N, 1.0); wts[0] = wts[-1] = 0.5
        vol = w * h * ds * wts
        self.mass = p["rho"] * vol
        self.mvol = p["M_kA"] * 1e3 * vol
        # programmed magnetization in the material frame (Hu et al. single-wavelength profile)
        # psi = beta_R - k0*s with k0 = rest-arc curvature: uniform M in the rest ring (Hu profile at 360 deg)
        self.psi = math.radians(p["beta_deg"]) - math.radians(p["arc_deg"]) * self.s / L
        x, phi = self.rest_shape(n, ds, self.P[I_TURN0])
        self.phi_rest = phi.copy()
        self.x = x; self.v = np.zeros_like(x)
        self.alpha_rot = alpha_keep
        self.t = t_keep
        xc = xc_keep
        if th_keep is not None:      # rebuild: keep the current body orientation
            ang = th_keep
        else:                        # first placement: net moment aligned with the local field
            R0 = self.L / math.radians(p["arc_deg"])
            Bx, Bz = self.field_at(xc, R0)
            ang = math.atan2(Bz, Bx) - math.atan2(*self.Mnet()[::-1])
        self.rotate_body(ang)
        c = self.com()
        self.x[:, 0] += xc - c[0]
        self.x[:, 1] += h / 2 - self.x[:, 1].min()
        # work arrays
        self.F = np.zeros((N, 2)); self.Fm = np.zeros((N, 2)); self.tq = np.zeros(N)
        self.phi = np.zeros(N - 1); self.om = np.zeros(N - 1); self.il = np.zeros(N - 1)
        self.T = np.zeros(N - 1)
        self.Fn = np.zeros(N); self.Ft = np.zeros(N); self.slip = np.zeros(N)
        self.relax(T_max=0.1 if keep_state else 1.0)   # quick re-settle when a UI slider rebuilds
        if keep_state and hasattr(self, "hist"):
            self._th_prev = self.body_angle()           # continue orientation history without a jump
            self.record()
        else:
            self.reset_history()

    def relax(self, T_max=1.0, chunk=0.01, tol=1e-9):
        """Gentle placement: integrate the same dynamics with the magnet held fixed and a
        temporary drag until the robot stops moving (static equilibrium). Time is not advanced."""
        P = self.P.copy()
        P[I_CAIR] = self.mass.mean() / 2e-3            # 2 ms drag time constant
        n = max(1, int(chunk / self.dt))
        for _ in range(int(T_max / chunk)):
            x_old = self.x.copy()
            run_steps(self.x, self.v, self.alpha, 0.0, n, self.dt, P, self.psi, self.mvol, self.mass,
                      self.q, self.sp, self.sm, self.F, self.Fm, self.tq, self.phi, self.om, self.il,
                      self.T, self.Fn, self.Ft, self.slip)
            if np.abs(self.x - x_old).max() < tol:
                break
        self.v[:] = 0.0

    def rotate_body(self, ang):
        c = self.com(); ca, sa = math.cos(ang), math.sin(ang)
        d = self.x - c
        self.x = c + np.c_[ca * d[:, 0] - sa * d[:, 1], sa * d[:, 0] + ca * d[:, 1]]
        self.v = np.c_[ca * self.v[:, 0] - sa * self.v[:, 1], sa * self.v[:, 0] + ca * self.v[:, 1]]

    def set_params(self, ramp=0.0, **kw):
        """Single entry point used by the UI and tests: every value goes into the solver.
        ramp > 0: magnet pose/strength keys (RAMP_KEYS) move linearly to the new value over `ramp`
        seconds of simulated time, as a hand-moved magnet would, instead of jumping in one step."""
        if ramp > 0:
            for k in [k for k in kw if k in RAMP_KEYS]:
                self.ramps[k] = (self.p[k], kw.pop(k), self.t, ramp)
        for k in kw:
            self.ramps.pop(k, None)
        if not kw:
            return
        self.p.update(kw)
        if REBUILD_KEYS & set(kw):
            self.build(keep_state=True)
        else:
            self._pack()

    def _apply_ramps(self):
        """Advance active parameter ramps to the current time."""
        if not self.ramps:
            return
        for k, (v0, v1, t0, T) in list(self.ramps.items()):
            f = min(1.0, max(0.0, (self.t - t0) / T))
            self.p[k] = v0 + (v1 - v0) * f
            if f >= 1.0:
                del self.ramps[k]
        self._pack()

    @property
    def alpha(self):
        return self.alpha_rot + math.radians(self.p["magnet_angle_deg"])

    # --- observables ---------------------------------------------------------
    def com(self):
        return (self.mass[:, None] * self.x).sum(0) / self.mass.sum()

    def edge_angles(self):
        d = np.diff(self.x, axis=0)
        return np.arctan2(d[:, 1], d[:, 0])

    def node_angles(self):
        ph = self.edge_angles()
        th = np.empty(self.N)
        th[0] = ph[0]; th[-1] = ph[-1]
        th[1:-1] = ph[:-1] + 0.5 * ((ph[1:] - ph[:-1] + np.pi) % (2 * np.pi) - np.pi)
        return th

    def dipoles(self):
        a = self.node_angles() + self.psi
        return self.mvol[:, None] * np.c_[np.cos(a), np.sin(a)]

    def Mnet(self):
        return self.dipoles().sum(0)

    def body_angle(self):
        """Mean material rotation relative to the rest configuration (circular mean)."""
        d = self.edge_angles() - self.phi_rest
        return math.atan2(np.sin(d).mean(), np.cos(d).mean())

    def shape_metrics(self):
        """Circularity: rms deviation of joint turn angles from rest (fraction) and
        rms radial deviation from a least-squares circle (fraction of rest radius)."""
        ph = self.edge_angles()
        turn = (np.diff(ph) + np.pi) % (2 * np.pi) - np.pi
        t0 = self.P[I_TURN0]
        turn_err = np.sqrt(np.mean((turn - t0) ** 2)) / t0
        A = np.c_[2 * self.x, np.ones(self.N)]
        b = (self.x ** 2).sum(1)
        cx, cz, c = np.linalg.lstsq(A, b, rcond=None)[0]
        R = math.sqrt(c + cx * cx + cz * cz)
        r = np.hypot(self.x[:, 0] - cx, self.x[:, 1] - cz)
        R0 = self.L / math.radians(self.p["arc_deg"])
        return turn_err, np.sqrt(np.mean((r - R) ** 2)) / R0, R / R0

    def field_at(self, px, pz, alpha=None):
        a = self.alpha if alpha is None else alpha
        place_sources(a, self.P, self.q, self.sp, self.sm)
        b = field_grad(px, pz, self.sp, self.sm)
        return b[0], b[1]

    # --- history ---------------------------------------------------------------
    TRACK = (0.0, 0.25, 0.5, 0.75)   # tracked material points (fraction of L)

    def reset_history(self):
        self.hist = {k: [] for k in ("t", "alpha", "x", "z", "theta", "Fn", "Ft", "ncont",
                                     "slip", "Mang", "Bang", "turn_err", "rad_rms", "contact_x", "Fmz",
                                     "dist", "magx")}
        self.hist["pts"] = []
        self._th_prev = self.body_angle(); self._th_unw = 0.0
        self._slip_acc = 0.0
        self.record()

    def record(self):
        H = self.hist
        c = self.com()
        th = self.body_angle()
        self._th_unw += (th - self._th_prev + np.pi) % (2 * np.pi) - np.pi
        self._th_prev = th
        M = self.Mnet(); Bx, Bz = self.field_at(c[0], c[1])
        cont = self.Fn > 0
        H["t"].append(self.t); H["alpha"].append(self.alpha)
        H["x"].append(c[0]); H["z"].append(c[1]); H["theta"].append(self._th_unw)
        H["Fn"].append(self.Fn.sum()); H["Ft"].append(self.Ft.sum()); H["ncont"].append(int(cont.sum()))
        H["slip"].append(self._slip_acc)
        H["Mang"].append(math.atan2(M[1], M[0])); H["Bang"].append(math.atan2(Bz, Bx))
        te, rr, _ = self.shape_metrics()
        H["turn_err"].append(te); H["rad_rms"].append(rr)
        H["contact_x"].append(float((self.x[cont, 0] * self.Fn[cont]).sum() / self.Fn[cont].sum())
                              if cont.any() else np.nan)
        H["Fmz"].append(self.Fm[:, 1].sum())
        idx = [min(self.N - 1, int(round(f * (self.N - 1)))) for f in self.TRACK]
        H["pts"].append(self.x[idx].copy())
        d = math.hypot(c[0] - H["x"][-2], c[1] - H["z"][-2]) if len(H["x"]) > 1 else 0.0
        H["dist"].append((H["dist"][-1] if H["dist"] else 0.0) + d)     # incremental travel distance
        H["magx"].append(self.p["magnet_x_mm"] * 1e-3)
        if len(H["t"]) > self.rec_cap:          # bounded memory: thin the stored history 2x
            for k in H:
                H[k] = H[k][::-2][::-1]         # keep the newest sample

    def advance(self, T):
        """Advance simulated time T (s), recording history every rec_dt.
        The kernel integrates the magnet angle; the user angle offset is added around the call."""
        nrec = max(1, int(round(self.rec_dt / self.dt)))
        nchunks = max(1, int(round(T / (nrec * self.dt))))
        for _ in range(nchunks):
            self._apply_ramps()
            if self.p["follow"]:          # operator moves the magnet under the robot (lagged, not prescribed)
                k = min(1.0, nrec * self.dt / self.p["tau_follow"])
                self.p["magnet_x_mm"] += k * (self.com()[0] * 1e3 - self.p["magnet_x_mm"])
                self.ramps.pop("magnet_x_mm", None)
                self.P[I_CX] = self.p["magnet_x_mm"] * 1e-3
            off = math.radians(self.p["magnet_angle_deg"])
            a, sc = run_steps(self.x, self.v, self.alpha_rot + off, self.omega, nrec, self.dt,
                          self.P, self.psi, self.mvol, self.mass, self.q,
                          self.sp, self.sm, self.F, self.Fm, self.tq, self.phi,
                          self.om, self.il, self.T, self.Fn, self.Ft, self.slip)
            self.alpha_rot = a - off
            self.t += nrec * self.dt
            self._slip_acc += sc
            self.record()

    def history(self):
        H = {k: np.asarray(v) for k, v in self.hist.items()}
        return H

    def save_csv(self, path):
        H = self.history()
        pts = H["pts"]
        cols = ["t", "alpha", "x", "z", "theta", "Fn", "Ft", "ncont", "slip", "Mang", "Bang",
                "turn_err", "rad_rms", "contact_x", "Fmz", "dist", "magx"]
        data = np.column_stack([H[c] for c in cols] + [pts[:, k, j] for k in range(pts.shape[1]) for j in range(2)])
        hdr = cols + [f"p{int(f*100)}_{a}" for f in self.TRACK for a in "xz"]
        np.savetxt(path, data, delimiter=",", header=",".join(hdr), comments="")


# ----------------------------------------------------------------------------- analysis
def rolling_stats(sim, t0=0.0):
    """Rolling diagnostics after t0. slip_ratio = measured contact slip / COM path length
    (0 = pure rolling, 1 = pure sliding). kin_ratio = |dx| / (perimeter * revolutions)."""
    H = sim.history()
    m = H["t"] >= t0
    x, th = H["x"][m], H["theta"][m]
    dth = th[-1] - th[0]; dx = x[-1] - x[0]
    path = np.abs(np.diff(x)).sum()
    slip = H["slip"][m][-1] - H["slip"][m][0]
    R = sim.L / math.radians(sim.p["arc_deg"])
    return dict(dtheta_rev=dth / (2 * math.pi), dx_mm=dx * 1e3, path_mm=path * 1e3,
                slip_mm=slip * 1e3, slip_ratio=slip / path if path > 0 else float("nan"),
                kin_ratio=abs(dx) / (sim.L * abs(dth) / (2 * math.pi)) if abs(dth) > 1e-9 else float("nan"),
                R_mm=R * 1e3, magnet_turns=abs(H["alpha"][m][-1] - H["alpha"][m][0]) / (2 * math.pi),
                roll_sign_ok=bool(dx * dth < 0),
                max_turn_err=float(H["turn_err"][m].max()), mean_turn_err=float(H["turn_err"][m].mean()),
                max_radial_rms=float(H["rad_rms"][m].max()), mean_radial_rms=float(H["rad_rms"][m].mean()))


# ----------------------------------------------------------------------------- tests
def run_tests(outdir="sim_output"):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    os.makedirs(outdir, exist_ok=True)
    results = []
    log = []

    def check(name, ok, info):
        results.append((name, bool(ok), info))
        line = f"[{'PASS' if ok else 'FAIL'}] {name}: {info}"
        print(line); log.append(line)

    rng = np.random.default_rng(1)
    t_start = time.time()

    # 1. field gradient: analytic vs finite difference; dipole force/torque vs energy
    s = Sim()
    s.set_params(magnet_angle_deg=37.0)
    place_sources(s.alpha, s.P, s.q, s.sp, s.sm)
    px, pz, hstep = 3e-3, 1e-3, 1e-7
    _, _, Gxx, Gxz, Gzz = field_grad(px, pz, s.sp, s.sm)
    bxp, bzp, *_ = field_grad(px + hstep, pz, s.sp, s.sm); bxm, bzm, *_ = field_grad(px - hstep, pz, s.sp, s.sm)
    bxu, bzu, *_ = field_grad(px, pz + hstep, s.sp, s.sm); bxd, bzd, *_ = field_grad(px, pz - hstep, s.sp, s.sm)
    G_fd = np.array([(bxp - bxm), (bzp - bzm), (bzu - bzd)]) / (2 * hstep)
    G_an = np.array([Gxx, Gxz, Gzz])
    err = np.abs(G_fd - G_an).max() / np.abs(G_an).max()
    check("Field gradient analytic vs FD", err < 1e-5, f"rel err {err:.2e}")
    # Gxz from both orderings must agree (curl-free field)
    err2 = abs((bxu - bxd) / (2 * hstep) - Gxz) / abs(Gxz)
    check("Field is curl-free (dBx/dz = dBz/dx)", err2 < 1e-5, f"rel err {err2:.2e}")

    # 2. cube discretisation convergence vs exact on-axis field of a uniformly magnetised block
    a = s.p["cube_mm"] * 1e-3; Br = s.p["Br"]
    def block_axis(z):  # z from top face, K&J / Furlani on-axis formula
        f = lambda zz: math.atan(a * a / (2 * zz * math.sqrt(4 * zz * zz + 2 * a * a)))
        return Br / math.pi * (f(z) - f(z + a))
    line = []
    for k in (1, 2, 3, 4):
        sk = Sim(mag_sub=k, magnet_angle_deg=90.0)
        for d in (15e-3, 25e-3, 40e-3):
            bx, bz = sk.field_at(0.0, -sk.p["depth_mm"] * 1e-3 + d)
            exact = block_axis(d - a / 2)
            line.append((k, d * 1e3, bz, exact, abs(bz - exact) / exact))
    e2 = max(r[4] for r in line if r[0] == 2 and r[1] >= 25)
    e1 = max(r[4] for r in line if r[0] == 1 and r[1] >= 25)
    check("Cube field model (2^3 dipoles) vs exact block, >=25 mm", e2 < 0.02,
          f"max err {e2*100:.2f}% (single dipole {e1*100:.2f}%); "
          + "; ".join(f"k={r[0]} d={r[1]:.0f}mm B={r[2]*1e3:.1f}mT exact={r[3]*1e3:.1f}mT" for r in line if r[0] in (1, 2)))

    # 2b. off-axis: k=2 lattice vs a 20^3 lattice (converged volume integral of the uniform cube)
    ref = Sim(mag_sub=20, magnet_angle_deg=30.0); k2 = Sim(magnet_angle_deg=30.0)
    errs = []
    for px, pz in ((15e-3, 0.5e-3), (-25e-3, 1e-3), (8e-3, -12e-3)):
        b_ref = np.array(ref.field_at(px, pz)); b2 = np.array(k2.field_at(px, pz))
        errs.append(np.linalg.norm(b2 - b_ref) / np.linalg.norm(b_ref))
    check("Cube field model off-axis vs converged 20^3 integration", max(errs) < 0.01,
          "rel err " + ", ".join(f"{e*100:.2f}%" for e in errs) + " at (15,0.5), (-25,1), (8,-12) mm")

    # 3. full force vector = -grad(U) (elastic + magnetic incl. torque couples + gravity + self contact)
    s = Sim(depth_mm=25.0, magnet_angle_deg=20.0)
    s.P[I_CS] = s.P[I_CB] = s.P[I_CC] = s.P[I_CAIR] = 0.0
    s.x += rng.normal(0, 0.02, s.x.shape) * s.ds
    v0 = np.zeros_like(s.x)
    place_sources(s.alpha, s.P, s.q, s.sp, s.sm)
    def U_of(x):
        return compute_forces(x, v0, s.P, s.psi, s.mvol, s.mass, s.sp, s.sm, s.F, s.Fm, s.tq,
                              s.phi, s.om, s.il, s.T)
    U_of(s.x); Fan = s.F.copy()
    Ffd = np.zeros_like(Fan); hstep = 1e-9
    for i in range(s.N):
        for j in range(2):
            xp = s.x.copy(); xp[i, j] += hstep; xm = s.x.copy(); xm[i, j] -= hstep
            Ffd[i, j] = -(U_of(xp) - U_of(xm)) / (2 * hstep)
    err = np.abs(Ffd - Fan).max() / np.abs(Fan).max()
    check("Nodal forces = -dU/dx (elastic+magnetic torque/force+gravity)", err < 1e-4, f"rel err {err:.2e}")

    # 3b. torque alone: rotating one dipole changes m.B at rate tau
    i = s.N // 2
    th = s.node_angles()[i] + s.psi[i]
    Bx, Bz, *_ = field_grad(s.x[i, 0], s.x[i, 1], s.sp, s.sm)
    mB = lambda a: s.mvol[i] * (math.cos(a) * Bx + math.sin(a) * Bz)
    tau_fd = (mB(th + 1e-6) - mB(th - 1e-6)) / 2e-6
    U_of(s.x)
    check("Dipole torque tau = m x B (= d(m.B)/d angle)", abs(tau_fd - s.tq[i]) < 1e-6 * abs(s.tq[i]) + 1e-18,
          f"tau={s.tq[i]:.3e} N m, FD={tau_fd:.3e}")

    # 4. rest shape is stress free & preferred curvature has the right sign
    s = Sim(Br=0.0, g=0.0)
    U_of2 = lambda x: compute_forces(x, np.zeros_like(x), s.P, s.psi, s.mvol, s.mass, s.sp, s.sm,
                                     s.F, s.Fm, s.tq, s.phi, s.om, s.il, s.T)
    place_sources(0.0, s.P, s.q, s.sp, s.sm)
    U_of2(s.x)
    fmax = np.abs(s.F).max()
    check("Rest ring is force-free", fmax < 1e-12, f"max |F| {fmax:.2e} N")
    # flatten test: reduce curvature, energy must increase and restoring forces must re-curl
    n = s.N - 1
    xf, _ = s.rest_shape(n, s.ds, 0.8 * s.P[I_TURN0])
    Uf = U_of2(xf); Fflat = s.F.copy()
    # power of restoring force on a re-curling virtual motion must be positive
    xr, _ = s.rest_shape(n, s.ds, 0.81 * s.P[I_TURN0])
    check("Bending restores preferred ring curvature", Uf > 0 and (Fflat * (xr - xf)).sum() > 0,
          f"U(flattened 20%)={Uf:.2e} J")

    # 5. material-frame magnetization: rigid rotation rotates every dipole with the body
    s = Sim()
    m1 = s.dipoles(); a1 = np.arctan2(m1[:, 1], m1[:, 0])
    s.rotate_body(0.7); s.x += 1e-3
    m2 = s.dipoles(); a2 = np.arctan2(m2[:, 1], m2[:, 0])
    d = (a2 - a1 + np.pi) % (2 * np.pi) - np.pi
    check("Magnetization fixed in material frame", np.abs(d - 0.7).max() < 1e-9,
          f"dipole rotation {d.min():.6f}..{d.max():.6f} rad for body rotation 0.7")
    Mmag = np.linalg.norm(s.Mnet())
    check("Net moment of curled robot (Hu et al. Fig.1 C-shape ~62 uA m^2)", 45e-6 < Mmag < 70e-6,
          f"|M_net| = {Mmag*1e6:.1f} uA m^2")

    # 6. static contact equilibrium without magnet (gravity only)
    s = Sim(Br=0.0, omega_rev=0.0)
    s.advance(0.4)
    H = s.history(); W = s.mass.sum() * s.p["g"]
    late = H["t"] > 0.2
    fn_err = abs(H["Fn"][late].mean() - W) / W
    pen = max(0.0, (s.p["h_um"] * 1e-6 / 2 - s.x[:, 1]).max())
    drift = np.ptp(H["x"][late])
    te = s.shape_metrics()
    # expected gravity sag scale of a soft ring: 12 rho g R^3 / (E h^2)
    R0 = s.L / math.radians(s.p["arc_deg"]); hh = s.p["h_um"] * 1e-6
    sag = 12 * s.p["rho"] * s.p["g"] * R0 ** 3 / (s.p["E_kPa"] * 1e3 * hh ** 2)
    check("Static contact, gravity only: sum Fn = weight", fn_err < 0.01,
          f"sum Fn={H['Fn'][late].mean()*1e6:.3f} uN, weight={W*1e6:.3f} uN, err {fn_err*100:.2f}%")
    check("Static contact: no penetration, no jitter/drift at rest", pen < 1e-7 and drift < 1e-8,
          f"penetration {pen*1e9:.2f} nm, x range over 0.2 s {drift*1e9:.3f} nm, contacts {H['ncont'][-1]}")
    check("Gravity-only shape: elastic sag only, no collapse", te[2] > 0.8 and te[1] < 0.15 and te[0] < 2 * sag,
          f"curvature err {te[0]*100:.1f}% (sag scale 12*rho*g*R^3/(E*h^2) = {sag*100:.1f}%), "
          f"R_fit/R0 {te[2]:.3f}, radial rms {te[1]*100:.1f}%")

    # 7. static equilibrium with stationary magnet: Fn balances weight + magnetic pull
    s = Sim(omega_rev=0.0)
    s.advance(0.4)
    H = s.history(); late = H["t"] > 0.2
    load = W - H["Fmz"][late].mean()
    fn_err = abs(H["Fn"][late].mean() - load) / load
    drift = np.ptp(H["x"][late])
    check("Static contact with magnet: sum Fn = weight + magnetic load, at rest", fn_err < 0.02 and drift < 1e-7,
          f"Fn={H['Fn'][late].mean()*1e6:.2f} uN, W+Fmag={load*1e6:.2f} uN ({load/W:.1f}x weight), "
          f"x range {drift*1e9:.2f} nm")

    # 8. sustained rolling over several magnet rotations
    s = Sim(omega_rev=0.0); s.advance(0.1)
    s.set_params(omega_rev=1.0); t0 = s.t
    tic = time.time(); s.advance(4.0); wall = time.time() - tic
    st = rolling_stats(s, t0)
    H = s.history()
    check("Rolling over 4 magnet turns, magnet in place (>=3 body revolutions)", abs(st["dtheta_rev"]) >= 3.0,
          f"body rotation {st['dtheta_rev']:.2f} rev, magnet {st['magnet_turns']:.2f} rev")
    check("Rolling, not sliding (measured contact slip < 10% of path)",
          st["slip_ratio"] < 0.1 and st["roll_sign_ok"],
          f"contact slip {st['slip_mm']:.3f} mm over path {st['path_mm']:.2f} mm -> slip ratio {st['slip_ratio']:.3f}")
    gap = 2 * st["R_mm"] * math.sin(math.radians(360 - s.p["arc_deg"]) / 2)
    hull = (s.p["L_mm"] + gap) / s.p["L_mm"]
    check("Rolling kinematics: distance per body revolution = rolled perimeter",
          0.95 < st["kin_ratio"] < 1.02 * hull,
          f"|dx|/(L*rev) = {st['kin_ratio']:.3f} (sheet length 1.000, convex hull incl. end gap {hull:.3f})")
    gap_end = np.linalg.norm(s.x[-1] - s.x[0]) / (s.p["h_um"] * 1e-6)
    # a-priori limits: mean curvature error < gravity sag scale; peak < 30% (fixed), which is tighter than
    # the sag scale under the rolling load (weight + magnetic pull, test 7): sag * (W + Fmag) / W
    sag_mag = sag * load / W
    check("Robot keeps its circular shape while rolling (no collapse)",
          st["mean_turn_err"] < sag and st["max_turn_err"] < min(0.30, sag_mag) and st["max_radial_rms"] < 0.15 and H["z"][H["t"] > t0].min() > 0.8 * st["R_mm"] * 1e-3,
          f"radial rms from best-fit circle mean {st['mean_radial_rms']*100:.1f}% / max {st['max_radial_rms']*100:.1f}% of R0; "
          f"joint-curvature error mean {st['mean_turn_err']*100:.1f}% / max {st['max_turn_err']*100:.1f}% "
          f"(limits: mean < gravity sag scale {sag*100:.0f}%, max < 30% fixed; sag scale under magnetic load {sag_mag*100:.0f}%); "
          f"min COM height {H['z'][H['t'] > t0].min()*1e3:.3f} mm (R0 {st['R_mm']:.3f} mm); "
          f"end gap {gap_end:.2f} h (ends stay apart: magnetization programmed for the rest arc)")
    per = []
    for k in range(4):
        m = (H["t"] >= t0 + k) & (H["t"] <= t0 + k + 1)
        per.append((H["x"][m][-1] - H["x"][m][0]) * 1e3)
    check("Progress every magnet rotation (same direction)", all(p * per[0] > 0 and abs(p) > 0.5 * s.p["L_mm"] for p in per),
          "dx per turn [mm]: " + ", ".join(f"{p:.2f}" for p in per))
    check("Magnet CW -> field CCW -> robot rolls CCW, to -x", st["dx_mm"] < 0 and st["dtheta_rev"] > 0,
          f"dtheta {st['dtheta_rev']:.2f} rev, dx {st['dx_mm']:.2f} mm")
    lag = np.degrees((H["Mang"] - H["Bang"] + np.pi) % (2 * np.pi) - np.pi)[H["t"] > t0]
    check("M_net follows B (lag bounded)", np.abs(lag).max() < 90,
          f"lag mean {lag.mean():.1f} deg, max |lag| {np.abs(lag).max():.1f} deg")
    fig = diag_figure(s, "Rolling test (omega = 1 rev/s CW, depth 40 mm)")
    fig.savefig(os.path.join(outdir, "test_rolling_diagnostics.png"), dpi=110); plt.close(fig)
    s.save_csv(os.path.join(outdir, "test_rolling_history.csv"))
    steps = 4.0 / s.dt
    check("Performance (>= 0.8x real time at defaults)", 4.0 / wall > 0.8,
          f"{steps/wall:,.0f} physics steps/s at dt={s.dt*1e6:.2f} us ({4.0/wall:.2f}x real time, numba={HAVE_NUMBA})")

    # 8b. shape error is elastic (scales with compliance): stiffer sheet -> rounder ring
    s = Sim(omega_rev=0.0, E_kPa=50.0); s.advance(0.1); s.set_params(omega_rev=1.0); t0 = s.t; s.advance(1.0)
    stE = rolling_stats(s, t0)
    check("Stiffer sheet (E=50 kPa): less deformation, still rolls",
          stE["mean_turn_err"] < st["mean_turn_err"] and stE["slip_ratio"] < 0.1 and abs(stE["dtheta_rev"]) > 0.9,
          f"curvature err {stE['mean_turn_err']*100:.1f}% vs {st['mean_turn_err']*100:.1f}% at 8.45 kPa, "
          f"dtheta {stE['dtheta_rev']:.2f} rev, slip ratio {stE['slip_ratio']:.3f}")

    # 9. reversal
    s = Sim(omega_rev=0.0); s.advance(0.1); s.set_params(omega_rev=-1.0); t0 = s.t; s.advance(2.0)
    st2 = rolling_stats(s, t0)
    check("Reversed magnet rotation reverses rolling", st2["dx_mm"] > 0 and st2["dtheta_rev"] < 0 and st2["slip_ratio"] < 0.1,
          f"dx {st2['dx_mm']:.2f} mm, dtheta {st2['dtheta_rev']:.2f} rev, slip {st2['slip_ratio']:.3f}")

    # 10. friction dependence: frictionless substrate -> spins but cannot roll
    s = Sim(omega_rev=0.0, mu=0.0); s.advance(0.1); s.set_params(omega_rev=1.0); t0 = s.t; s.advance(2.0)
    st3 = rolling_stats(s, t0)
    check("Frictionless substrate: spins without rolling (contact slides, slip ratio > 0.8)", st3["slip_ratio"] > 0.8,
          f"dtheta {st3['dtheta_rev']:.2f} rev, slip ratio {st3['slip_ratio']:.2f} (info: net dx {st3['dx_mm']:.1f} mm "
          f"is frictionless sliding under the lateral magnetic force; not asserted)")
    s = Sim(omega_rev=0.0, mu=0.3); s.advance(0.1); s.set_params(omega_rev=1.0); t0 = s.t; s.advance(2.0)
    st4 = rolling_stats(s, t0)
    check("Lower friction -> more slip (mu 1.0 / 0.3 / 0)",
          st["slip_ratio"] < st4["slip_ratio"] < st3["slip_ratio"],
          f"slip ratio {st['slip_ratio']:.3f} / {st4['slip_ratio']:.3f} / {st3['slip_ratio']:.3f}")

    # 11. convergence in dt and n_seg (2 magnet turns)
    def roll(**kw):
        s = Sim(omega_rev=0.0, **kw); s.advance(0.1); s.set_params(omega_rev=1.0); t0 = s.t; s.advance(2.0)
        return rolling_stats(s, t0)["dx_mm"]
    base = roll()
    dt0 = Sim().dt
    dthalf = roll(dt=dt0 / 2)
    check(f"Timestep convergence (dt {dt0*1e6:.2f} us vs half)", abs(dthalf - base) / abs(base) < 0.01,
          f"dx {base:.3f} vs {dthalf:.3f} mm")
    n16, n36 = roll(n_seg=16), roll(n_seg=36)
    check("Resolution convergence (n = 16 / 24 / 36)", abs(n36 - base) / abs(base) < 0.05 and abs(n16 - base) / abs(base) < 0.08,
          f"dx {n16:.3f} / {base:.3f} / {n36:.3f} mm")

    # 12. parameter wiring: every UI parameter must change the solver input
    s = Sim(); P0 = s.P.copy(); om0 = s.omega
    s.set_params(mu=0.2); ok = s.P[I_MU] == 0.2
    s.set_params(depth_mm=30); ok &= abs(s.P[I_CZ] + 0.03) < 1e-12
    s.set_params(Br=1.0); ok &= abs(s.P[I_MMAG] / P0[I_MMAG] - 1.0 / 1.45) < 1e-9
    s.set_params(E_kPa=20); ok &= abs(s.P[I_KB] / P0[I_KB] - 20 / 8.45) < 1e-9
    s.set_params(omega_rev=2.0); ok &= abs(s.omega - 2 * om0) < 1e-12
    a0 = s.alpha; s.set_params(magnet_angle_deg=30); ok &= abs(s.alpha - a0 - math.radians(30)) < 1e-12
    s.set_params(L_mm=5.0); ok &= abs(s.L - 5e-3) < 1e-12 and abs(s.P[I_DS] - 5e-3 / s.p["n_seg"]) < 1e-12
    s.set_params(h_um=250); ok &= abs(s.P[I_H] - 250e-6) < 1e-12
    s.set_params(w_mm=2.0); ok &= abs(s.mass.sum() - s.p["rho"] * 5e-3 * 2e-3 * 250e-6) < 1e-15
    check("UI parameters reach the solver", ok, "mu, depth, Br, E, omega, angle, L, h, w")
    # depth effect on behaviour (shallower magnet -> stronger pull)
    sa, sb = Sim(omega_rev=0, depth_mm=30), Sim(omega_rev=0, depth_mm=50)
    sa.advance(0.05); sb.advance(0.05)
    check("Depth changes magnetic load", sa.hist["Fn"][-1] > 2 * sb.hist["Fn"][-1],
          f"Fn at 30 mm {sa.hist['Fn'][-1]*1e6:.1f} uN vs 50 mm {sb.hist['Fn'][-1]*1e6:.1f} uN")

    # 13. GUI-style magnet moves (ramped over RAMP_T) to the slider extremes keep the robot on the substrate
    s = Sim(); s.advance(0.05); zmax = 0.0; ok = True
    for k, v in (("depth_mm", 14.0), ("depth_mm", 80.0), ("Br", 0.0), ("Br", 1.5), ("magnet_angle_deg", 180.0),
                 ("magnet_x_mm", 30.0)):
        for val in (v, DEFAULTS[k]):
            s.set_params(ramp=RAMP_T, **{k: val}); s.advance(RAMP_T + 0.1)
            ok &= bool(np.isfinite(s.x).all()) and abs(s.p[k] - val) < 1e-12 and s.hist["ncont"][-1] > 0
            zmax = max(zmax, max(s.hist["z"][-400:]))
    R0 = s.L / math.radians(s.p["arc_deg"])
    check("Ramped slider moves to extremes: stable, no launch, back in contact", ok and zmax < 2 * R0,
          f"max COM height {zmax*1e3:.3f} mm (R0 {R0*1e3:.3f} mm; the peak is the physical snap-over hop when "
          f"Br is switched back on with M_net misaligned: magnetic torque ~100x the gravity torque)")

    # 14. paused edits apply immediately (no stale parameters) and re-settle the robot
    s = Sim(omega_rev=0.0)
    s.set_params(depth_mm=60.0, Br=0.5, magnet_angle_deg=90.0); s.relax(T_max=0.2)
    ok = (abs(s.P[I_CZ] + 0.06) < 1e-12 and abs(s.P[I_MMAG] / Sim().P[I_MMAG] - 0.5 / 1.45) < 1e-9
          and abs(s.alpha - math.pi / 2) < 1e-12 and np.abs(s.v).max() == 0.0)
    check("Paused magnet edits reach the solver", ok, "depth, Br, angle applied; robot re-settled at rest")

    # 15. geometry rebuild keeps position and orientation (no teleport)
    worst_x = worst_th = 0.0
    for t_reb in (0.3, 1.0, 2.5):                     # at rest-like and mid-roll states
        s = Sim(); s.advance(t_reb)
        c0, th0 = s.com()[0], s.body_angle()
        s.set_params(L_mm=4.0)
        worst_x = max(worst_x, abs(s.com()[0] - c0))
        worst_th = max(worst_th, abs((s.body_angle() - th0 + np.pi) % (2 * np.pi) - np.pi))
    check("Geometry slider rebuild keeps robot pose (L 3.7 -> 4.0 mm, incl. mid-roll)",
          worst_x < 0.1e-3 and worst_th < math.radians(5),
          f"max shift {worst_x*1e6:.1f} um, max rotation {math.degrees(worst_th):.2f} deg (re-settling in the new shape)")

    # 16. sustained rolling, magnet rotating in place (design-doc setup), 12 magnet turns
    s = Sim(); s.advance(12.0); H = s.history()
    st_a = rolling_stats(s, 0.0)
    per = [(H["x"][(H["t"] >= k) & (H["t"] <= k + 1)][-1] - H["x"][(H["t"] >= k) & (H["t"] <= k + 1)][0]) * 1e3
           for k in range(12)]
    check("Sustained rolling, magnet in place: 12 consecutive magnet turns (defaults)",
          all(p_ < -0.5 * s.p["L_mm"] for p_ in per) and st_a["slip_ratio"] < 0.05,
          f"body {st_a['dtheta_rev']:.2f} rev, dx {st_a['dx_mm']:.1f} mm, slip {st_a['slip_ratio']:.3f}; per turn "
          f"{min(per):.2f}..{max(per):.2f} mm")
    # 16b. friction-limited workspace: at mu = 0.6 the lateral pull exceeds mu*N after ~6 turns
    s = Sim(mu=0.6); s.advance(12.0)
    st_b = rolling_stats(s, 8.0)
    check("Sensitivity: mu = 0.6 stalls at the friction limit (physical, see README sweep)",
          st_b["slip_ratio"] > 0.5 and abs(st_b["dx_mm"]) < 2.0,
          f"stall at x = {s.com()[0]*1e3:.1f} mm; after 8 s slip ratio {st_b['slip_ratio']:.2f}")

    # 16c. friction boundary: mu = 0.7 still rolls in place for 12 turns (boundary between 0.6 and 0.7)
    s = Sim(mu=0.7); s.advance(12.0); H = s.history()
    per = [(H["x"][(H["t"] >= k) & (H["t"] <= k + 1)][-1] - H["x"][(H["t"] >= k) & (H["t"] <= k + 1)][0]) * 1e3
           for k in range(12)]
    st_c = rolling_stats(s, 0.0)
    check("Friction boundary: mu = 0.7 rolls in place 12 turns (stall boundary 0.6 < mu* < 0.7 at 40 mm)",
          all(p_ < -0.5 * s.p["L_mm"] for p_ in per) and st_c["slip_ratio"] < 0.05,
          f"dx {st_c['dx_mm']:.1f} mm, slip {st_c['slip_ratio']:.3f}; per turn {min(per):.2f}..{max(per):.2f} mm")

    # 17. long run with the magnet following the robot: sustained rolling over 12 turns
    s = Sim(follow=True); s.advance(12.0)
    st_f = rolling_stats(s, 0.5)
    check("Operator-assisted experiment (magnet x follows robot, not a design-doc setup): 12 turns",
          abs(st_f["dtheta_rev"]) > 11 and st_f["slip_ratio"] < 0.05 and 0.95 < st_f["kin_ratio"] < 1.06,
          f"body {st_f['dtheta_rev']:.2f} rev, dx {st_f['dx_mm']:.1f} mm, slip ratio {st_f['slip_ratio']:.3f}, "
          f"|dx|/(L*rev) {st_f['kin_ratio']:.3f}")

    # 18. bounded history
    s = Sim(); s.rec_cap = 500; s.advance(1.5)
    n = len(s.hist["t"])
    check("History memory is bounded (thinned 2x at cap, newest kept)",
          n <= 501 and abs(s.hist["t"][-1] - s.t) < 1e-12 and all(len(v) == n for v in s.hist.values()),
          f"{n} samples stored for 1.5 s at cap 500")

    # 19. GUI wiring, driven off-screen: debounce, ramps, pause edits, follow, reset
    g, sl, bt, up = run_gui(handles=True)
    click = lambda b: b._observers.process("clicked", None)
    for _ in range(3):
        up(None)
    sl["L_mm"].set_val(4.0); sl["L_mm"].set_val(4.5); L_mid = g.L
    for _ in range(4):
        up(None)
    ok = L_mid == 3.7e-3 and abs(g.L - 4.5e-3) < 1e-12                 # one rebuild after the drag
    sl["depth_mm"].set_val(30.0); up(None); ok &= "depth_mm" in g.ramps     # running: ramped
    for _ in range(80):
        up(None)
    ok &= g.p["depth_mm"] == 30.0
    click(bt["run"]); sl["magnet_angle_deg"].set_val(90.0)                  # paused: immediate
    ok &= abs(g.alpha - g.alpha_rot - math.pi / 2) < 1e-12
    click(bt["run"]); click(bt["follow"])
    for _ in range(60):
        up(None)
    ok &= g.p["follow"] and abs(g.p["magnet_x_mm"] - g.com()[0] * 1e3) < 2.0
    click(bt["reset"]); up(None)
    ok &= abs(g.p["magnet_x_mm"]) < 0.01 and g.t < 0.01
    plt.close("all")
    check("GUI controls drive the solver (debounce, ramps, paused edits, follow, reset)", ok,
          f"L {L_mid*1e3:.1f} -> {g.L*1e3:.1f} mm after drag, depth {g.p['depth_mm']:.0f} mm, "
          f"follow tracks robot, reset t={g.t:.3f} s")

    npass = sum(r[1] for r in results)
    summary = f"{npass}/{len(results)} tests passed in {time.time()-t_start:.1f} s"
    print(summary); log.append(summary)
    with open(os.path.join(outdir, "test_report.txt"), "w") as f:
        f.write("\n".join(log) + "\n")
    return npass == len(results)


# ----------------------------------------------------------------------------- plots
def diag_figure(sim, title=""):
    import matplotlib.pyplot as plt
    H = sim.history(); t = H["t"]
    fig, ax = plt.subplots(2, 3, figsize=(15, 8))
    pts = H["pts"] * 1e3
    for k, f in enumerate(sim.TRACK):
        ax[0, 0].plot(pts[:, k, 0], pts[:, k, 1], lw=0.8, label=f"s = {f:.2f} L")
    ax[0, 0].plot(H["x"] * 1e3, H["z"] * 1e3, "k", lw=1.5, label="COM")
    ax[0, 0].set(title="Points along robot (trajectories)", xlabel="x [mm]", ylabel="z [mm]")
    ax[0, 0].set_aspect("equal", adjustable="datalim"); ax[0, 0].legend(fontsize=7)
    ax[0, 1].plot(t, np.degrees(H["theta"])); ax[0, 1].set(title="Orientation", xlabel="t [s]", ylabel="body angle [deg]")
    ax[0, 2].plot(t, H["x"] * 1e3); ax[0, 2].set(title="Position", xlabel="t [s]", ylabel="x COM [mm]")
    ax[1, 0].plot(t, np.r_[0, np.cumsum(np.hypot(np.diff(H["x"]), np.diff(H["z"])))] * 1e3)
    ax[1, 0].set(title="Travel distance", xlabel="t [s]", ylabel="path length [mm]")
    ax[1, 1].plot(t, H["Fn"] * 1e6, label="sum Fn"); ax[1, 1].plot(t, np.abs(H["Ft"]) * 1e6, label="|sum Ft|")
    ax[1, 1].set(title="Contact forces", xlabel="t [s]", ylabel="uN"); ax[1, 1].legend(fontsize=7)
    ax[1, 2].plot(t, H["slip"] * 1e6, label="cum. slip [um]")
    ax[1, 2].plot(t, H["turn_err"] * 100, label="curvature error [%]")
    ax[1, 2].set(title="Slip & shape", xlabel="t [s]"); ax[1, 2].legend(fontsize=7)
    fig.suptitle(title); fig.tight_layout()
    return fig


# ----------------------------------------------------------------------------- GUI
# Minimal dark theme: one colour per physical quantity, no panel boxes, muted chrome.
THEME = dict(bg="#0f1216", fg="#e6e9ef", dim="#8a93a3", faint="#2b313b", sub="#262c35",
             robot="#f2a65a", field="#6aa8ff", force="#ff6b6b", dipole="#e6e9ef",
             north="#b8645d", south="#5d7fb8", warn="#ffcc66")
PTS_COLORS = ("#f2a65a", "#6aa8ff", "#9bd18b", "#c99be0")
GEOM_KEYS = REBUILD_KEYS | {"E_kPa"}            # applied when the slider is released (debounced)


def run_gui(snapshot=None, frames=60, handles=False):
    """Interactive GUI. snapshot: render `frames` frames off-screen to a PNG.
    handles=True (tests): build off-screen and return (sim, sliders, buttons, update)."""
    import matplotlib
    if snapshot or handles:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.widgets import Slider, Button
    from matplotlib.collections import LineCollection
    from matplotlib.patches import Polygon, Rectangle
    from matplotlib.lines import Line2D
    from matplotlib.animation import FuncAnimation
    T = THEME
    plt.rcParams.update({
        "figure.facecolor": T["bg"], "axes.facecolor": T["bg"], "savefig.facecolor": T["bg"],
        "text.color": T["fg"], "axes.labelcolor": T["dim"], "xtick.color": T["dim"],
        "ytick.color": T["dim"], "axes.edgecolor": T["faint"], "font.size": 8,
        "axes.spines.top": False, "axes.spines.right": False, "axes.titlesize": 9,
        "axes.titlecolor": T["dim"], "axes.titlelocation": "left", "axes.titlepad": 6})

    sim = Sim()
    st = {"run": True, "frame": 0, "speed_ms": 5.0, "pending": {}, "advanced": False, "fscale": 5.0, "rt": 1.0}
    MAXPTS = 3000                                   # max points drawn per graph line
    L0, R0_ = 0.04, 0.96                            # symmetric left/right margins

    fig = plt.figure(figsize=(16, 9.2))
    try:
        fig.canvas.manager.set_window_title("Magnetic soft robot simulator")
    except Exception:
        pass
    fig.text(L0, 0.955, "Magnetic soft robot", fontsize=15, weight="bold")
    fig.text(L0, 0.93, "NdFeB / Ecoflex ring rolled by a rotating N52 cube magnet", color=T["dim"], fontsize=9)

    # ---------------------------------------------------------------- layout (inset from all borders)
    ax_sc = fig.add_axes([L0, 0.50, 0.38, 0.39])       # side view, to scale
    ax_zm = fig.add_axes([0.45, 0.50, 0.30, 0.39])     # close-up following the robot
    ax_rd = fig.add_axes([0.78, 0.50, R0_ - 0.78, 0.39]); ax_rd.axis("off")   # readout
    gw = (R0_ - L0 - 3 * 0.047) / 4
    gx = [fig.add_axes([L0 + i * (gw + 0.047), 0.27, gw, 0.15]) for i in range(4)]
    for a in (ax_sc, ax_zm):
        a.set_aspect("equal")
        for sp_ in a.spines.values():
            sp_.set_visible(False)
        a.tick_params(length=0, labelsize=7)

    # ---------------------------------------------------------------- side view
    ax_sc.set_title("Side view (to scale)")
    ax_sc.add_patch(Rectangle((-400, -3), 800, 3, color=T["sub"], zorder=2))
    ax_sc.add_collection(LineCollection([[(x, 0), (x, -1.2 if x % 10 else -3)] for x in range(-400, 401, 5)],
                                        colors=T["dim"], lw=0.6, zorder=3))      # 5 mm marks (long: 10 mm)
    field_lc = LineCollection([], colors=T["field"], lw=0.5, alpha=0.22, zorder=1)
    ax_sc.add_collection(field_lc)
    mag_n = Polygon(np.zeros((4, 2)), closed=True, color=T["north"], zorder=4)
    mag_s = Polygon(np.zeros((4, 2)), closed=True, color=T["south"], zorder=4)
    ax_sc.add_patch(mag_n); ax_sc.add_patch(mag_s)
    mag_arrow = ax_sc.annotate("", xy=(0, 0), xytext=(0, 0), zorder=5,
                               arrowprops=dict(arrowstyle="-|>", color=T["fg"], lw=1.8))
    robot_sc, = ax_sc.plot([], [], color=T["robot"], lw=2.5, solid_capstyle="round", zorder=6)
    robot_tag = ax_sc.annotate("robot", xy=(0, 0), xytext=(0, 14), textcoords="offset points", ha="center",
                               fontsize=7, color=T["robot"], zorder=6,
                               arrowprops=dict(arrowstyle="-", color=T["robot"], lw=0.6))
    time_txt = ax_sc.text(0.01, 0.99, "", transform=ax_sc.transAxes, va="top", fontsize=11,
                          weight="bold", family="monospace")
    ax_sc.set_xlabel("x  [mm]")
    view = {"cx": 0.0}

    def build_field_lines():
        """Streamlines in the magnet frame (computed once; the field rotates rigidly with the magnet)."""
        f2, a2 = plt.subplots()
        g = np.linspace(-0.09, 0.09, 160)
        X, Z = np.meshgrid(g, g)
        P = sim.P.copy(); P[I_CX] = 0.0; P[I_CZ] = 0.0
        Bx, Bz = field_on_grid(X, Z, P, sim.q, 0.0)
        half = sim.p["cube_mm"] * 1e-3 / 2
        inside = (np.abs(X) < half) & (np.abs(Z) < half)
        Bx[inside] = np.nan; Bz[inside] = np.nan
        segs = a2.streamplot(g * 1e3, g * 1e3, Bx, Bz, density=0.55, broken_streamlines=False).lines.get_segments()
        plt.close(f2)
        return [s_ for s_ in segs if len(s_)]
    flines = build_field_lines()

    # ---------------------------------------------------------------- close-up
    ax_zm.set_title("Robot close-up")
    ax_zm.add_patch(Rectangle((-400, -0.6), 800, 0.6, color=T["sub"], zorder=1))
    mm = np.arange(-400, 400.01, 1.0)
    ax_zm.add_collection(LineCollection([[(x, 0), (x, -0.08)] for x in mm], colors=T["dim"], lw=0.5, zorder=2))
    ax_zm.add_collection(LineCollection([[(x, 0), (x, -0.25)] for x in mm[::5]], colors=T["fg"], lw=1.0, zorder=2))
    for x in mm[::5]:
        ax_zm.text(x, -0.42, f"{x:.0f} mm", ha="center", va="center", fontsize=7, color=T["dim"],
                   clip_on=True, zorder=3)
    ax_zm.set_xticks([]); ax_zm.set_yticks([])
    body_zm, = ax_zm.plot([], [], color=T["robot"], lw=3.5, solid_capstyle="round", zorder=4)
    s0_dot, = ax_zm.plot([], [], "o", ms=4, color=T["fg"], zorder=8)        # material point s = 0
    qv = {}

    def make_quivers():
        """Per-dipole arrows (recreated when the number of joints changes)."""
        for k in ("dip", "frc"):
            if k in qv:
                qv[k].remove()
        z = np.zeros(sim.N)
        kw = dict(scale_units="xy", angles="xy", scale=1)
        qv["dip"] = ax_zm.quiver(z, z, z, z, color=T["dipole"], width=0.003, alpha=0.6, zorder=5, **kw)
        qv["frc"] = ax_zm.quiver(z, z, z, z, color=T["force"], width=0.0035, zorder=6, **kw)
        qv["N"] = sim.N
    make_quivers()
    kw = dict(scale_units="xy", angles="xy", scale=1, zorder=7)
    mnet_q = ax_zm.quiver([0], [0], [0], [0], color=T["robot"], width=0.012, **kw)   # wide, underneath
    b_q = ax_zm.quiver([0], [0], [0], [0], color=T["field"], width=0.005, **kw)
    fscale_txt = ax_zm.text(0.99, 0.99, "", transform=ax_zm.transAxes, ha="right", va="top", fontsize=7, color=T["dim"])
    ax_zm.legend(handles=[Line2D([], [], color=T["force"], lw=2, label="magnetic force"),
                          Line2D([], [], color=T["dipole"], lw=2, label="dipole m"),
                          Line2D([], [], color=T["robot"], lw=2, label="M_net"),
                          Line2D([], [], color=T["field"], lw=2, label="B at robot")],
                 loc="upper center", bbox_to_anchor=(0.5, -0.01), ncol=4, frameon=False, fontsize=7.5,
                 handlelength=1.2, columnspacing=1.2, labelcolor=T["dim"])
    zoom = {"cx": sim.com()[0] * 1e3}

    # ---------------------------------------------------------------- readout
    ax_rd.text(0, 1.0, "Readout", color=T["dim"], fontsize=9, va="top")
    state_txt = ax_rd.text(0, 0.92, "", fontsize=13, weight="bold", va="top", color=T["robot"])
    rows = ["Magnet", "|B| at robot", "Robot speed", "Orientation", "Angle M_net to B", "Slip (last 0.1 s)",
            "Normal force / weight", "Roundness (1 - rms dev.)"]
    vals = []
    for i, lab in enumerate(rows):
        y = 0.80 - i * 0.065
        ax_rd.text(0, y, lab, color=T["dim"], fontsize=8.5, va="top")
        vals.append(ax_rd.text(1, y, "", ha="right", fontsize=8.5, va="top", family="monospace"))
    warn_txt = ax_rd.text(0, 0.24, "", fontsize=7.5, va="top", color=T["warn"])
    ax_strip = fig.add_axes([0.78, 0.50, R0_ - 0.78, 0.055]); ax_strip.axis("off")

    def draw_strip():
        """Programmed magnetization along the unrolled sheet (material frame)."""
        ax_strip.cla(); ax_strip.axis("off")
        s_ = sim.s / sim.L
        ax_strip.plot([0, 1], [0, 0], color=T["faint"], lw=6, solid_capstyle="round")
        for si, ps in zip(s_, sim.psi):
            d = 0.03 * np.array([math.cos(ps), math.sin(ps)])
            ax_strip.annotate("", xy=(si + d[0], d[1]), xytext=(si - d[0], -d[1]),
                              arrowprops=dict(arrowstyle="-|>", color=T["dipole"], lw=1.1, mutation_scale=7))
        ax_strip.set_xlim(-0.03, 1.03); ax_strip.set_ylim(-0.05, 0.05); ax_strip.set_aspect("equal")
        ax_strip.set_title("Magnetization, sheet unrolled  (s = 0 → L)", fontsize=7.5)
    draw_strip()

    # ---------------------------------------------------------------- graphs
    for a, tt, xl in zip(gx, ("Points along robot  [mm]", "Orientation  [deg]", "Position x  [mm]",
                              "Distance travelled  [mm]"), ("x [mm]", "t [s]", "t [s]", "t [s]")):
        a.set_title(tt); a.set_xlabel(xl, fontsize=7); a.tick_params(labelsize=7, length=2)
        a.grid(color=T["faint"], lw=0.5)
    lbl = ("s = 0", "L/4", "L/2", "3L/4")
    pts_lines = [gx[0].plot([], [], lw=0.8, color=c_, label=l_)[0] for c_, l_ in zip(PTS_COLORS, lbl)]
    com_line, = gx[0].plot([], [], color=T["fg"], lw=1.0, label="COM")
    gx[0].legend(loc="upper center", fontsize=6.5, frameon=False, ncol=5, handlelength=0.8, columnspacing=0.8,
                 labelcolor=T["dim"])
    th_line, = gx[1].plot([], [], color=T["robot"], lw=1.2)
    x_line, = gx[2].plot([], [], color=T["field"], lw=1.2, label="robot")
    mx_line, = gx[2].plot([], [], color=T["dim"], lw=0.8, ls="--", label="magnet")
    gx[2].legend(loc="upper right", fontsize=6.5, frameon=False, ncol=2, labelcolor=T["dim"],
                 bbox_to_anchor=(1.0, 1.22))
    d_line, = gx[3].plot([], [], color="#9bd18b", lw=1.2)

    # ---------------------------------------------------------------- controls
    groups = [("Magnet", [("omega_rev", "speed [rev/s], + = CW", -3, 3), ("magnet_angle_deg", "angle [deg]", -180, 180),
                          ("depth_mm", "depth [mm]", 14, 80), ("magnet_x_mm", "x position [mm]", -60, 60),
                          ("Br", "remanence Br [T]", 0.0, 1.5)]),
              ("Robot", [("L_mm", "length [mm]", 2.5, 8.0), ("w_mm", "width [mm]", 0.5, 3.0),
                         ("h_um", "thickness [µm]", 100, 300), ("E_kPa", "Young's modulus [kPa]", 2, 25),
                         ("mu", "friction μ", 0.0, 1.5)]),
              ("Advanced", [("M_kA", "magnetization [kA/m]", 0, 150), ("arc_deg", "rest arc [deg]", 270, 355),
                            ("speed", "playback [sim ms/frame]", 0.5, 20)])]
    sliders, adv_widgets = {}, []
    for gi, (gname, specs) in enumerate(groups):
        x0 = L0 + gi * 0.255
        head = fig.text(x0, 0.205, gname, fontsize=9, color=T["dim"], weight="bold")
        for k, (key, lab, lo, hi) in enumerate(specs):
            y = 0.172 - k * 0.032
            txt = fig.text(x0, y + 0.004, lab, fontsize=8, color=T["fg"])
            axs = fig.add_axes([x0 + 0.105, y, 0.11, 0.016])
            val = st["speed_ms"] if key == "speed" else sim.p[key]
            sl = Slider(axs, "", lo, hi, valinit=val, color=T["field"], track_color=T["faint"], initcolor="none",
                        handle_style={"facecolor": T["fg"], "edgecolor": T["fg"], "size": 7})
            sl.valtext.set_fontsize(8); sl.valtext.set_color(T["fg"])
            sliders[key] = sl
            if gname == "Advanced":
                adv_widgets += [txt, axs]
        if gname == "Advanced":
            adv_widgets.append(head)
    adv_widgets.append(ax_strip)                    # magnetization strip lives with the Advanced settings
    for w_ in adv_widgets:
        w_.set_visible(False)

    def on_change(key):
        def f(val):
            if key == "speed":
                st["speed_ms"] = val
            elif key in GEOM_KEYS:
                st["pending"][key] = (float(val), st["frame"])    # rebuild once the slider rests
            elif st["run"]:
                sim.set_params(ramp=RAMP_T, **{key: float(val)})
            else:                                   # paused: re-pose the magnet and re-settle the robot
                sim.set_params(**{key: float(val)})
                sim.relax(T_max=0.2)
        return f
    for key, sl in sliders.items():
        sl.on_changed(on_change(key))

    def apply_pending():
        """Debounce: apply robot-geometry changes after 3 quiet frames (one rebuild per drag)."""
        ready = {k: v for k, (v, f) in st["pending"].items() if st["frame"] - f >= 3}
        if ready:
            for k in ready:
                del st["pending"][k]
            sim.set_params(**ready)
            if REBUILD_KEYS & set(ready):
                draw_strip()

    bstyle = dict(color=T["faint"], hovercolor="#3a4250")
    bw, bh, bx = 0.15, 0.032, R0_ - 0.15
    b_run = Button(fig.add_axes([bx, 0.172, bw, bh]), "Pause", **bstyle)
    b_fol = Button(fig.add_axes([bx, 0.132, bw, bh]), "Magnet follows robot: off", **bstyle)
    b_rst = Button(fig.add_axes([bx, 0.092, bw, bh]), "Reset", **bstyle)
    b_adv = Button(fig.add_axes([bx, 0.052, bw * 0.48, bh]), "Advanced", **bstyle)
    b_csv = Button(fig.add_axes([bx + bw * 0.52, 0.052, bw * 0.48, bh]), "Export", **bstyle)
    for b in (b_run, b_fol, b_rst, b_adv, b_csv):
        b.label.set_color(T["fg"]); b.label.set_fontsize(8.5)
        for sp_ in b.ax.spines.values():
            sp_.set_visible(False)

    def toggle(_):
        st["run"] = not st["run"]
        b_run.label.set_text("Pause" if st["run"] else "Play")

    def follow(_):
        sim.set_params(follow=not sim.p["follow"])
        b_fol.label.set_text(f"Magnet follows robot: {'on' if sim.p['follow'] else 'off'}")

    def reset(_):
        """Restart from t = 0 with the current slider settings; magnet back to x = 0."""
        sliders["magnet_x_mm"].set_val(0.0)
        sim.ramps.clear(); st["pending"].clear()
        sim.p["x0_mm"] = 0.0
        sim.p["magnet_x_mm"] = 0.0; sim.alpha_rot = 0.0; sim.t = 0.0
        sim.build(); zoom["cx"] = sim.com()[0] * 1e3; view["cx"] = 0.0

    def advanced(_):
        st["advanced"] = not st["advanced"]
        for w_ in adv_widgets:
            w_.set_visible(st["advanced"])

    def export(_):
        os.makedirs("sim_output", exist_ok=True)
        stamp = time.strftime("%Y%m%d_%H%M%S")
        sim.save_csv(f"sim_output/run_{stamp}.csv")
        f2 = diag_figure(sim, "GUI run"); f2.savefig(f"sim_output/run_{stamp}.png", dpi=110); plt.close(f2)
        print(f"saved sim_output/run_{stamp}.csv/.png")
    for b, f in ((b_run, toggle), (b_fol, follow), (b_rst, reset), (b_adv, advanced), (b_csv, export)):
        b.on_clicked(f)

    # ---------------------------------------------------------------- frame update
    def unit(vx, vz, L):
        n_ = math.hypot(vx, vz)
        return (vx / n_ * L, vz / n_ * L) if n_ > 0 else (0.0, 0.0)

    def classify(vx, wrev, sr):
        """Motion state from translation speed, body spin rate and measured slip."""
        if abs(wrev) < 0.05 and abs(vx) < 0.05:
            return "Holding", T["dim"]
        if sr == sr and sr < 0.2:
            return ("← Rolling left" if vx < 0 else "Rolling right →"), T["robot"]
        if abs(vx) < 0.3:
            return "Spinning in place (slipping)", T["warn"]
        return ("← Rolling with slip" if vx < 0 else "Rolling with slip →"), T["warn"]

    def update(_):
        apply_pending()
        if st["run"]:
            tic = time.perf_counter()
            sim.advance(st["speed_ms"] * 1e-3)
            st["rt"] = st["speed_ms"] * 1e-3 / max(time.perf_counter() - tic, 1e-9)   # physics speed
        st["frame"] += 1
        p = sim.p; x = sim.x * 1e3; c = sim.com() * 1e3; dep = p["depth_mm"]; mxp = p["magnet_x_mm"]
        a = sim.alpha; ca, sa = math.cos(a), math.sin(a)
        R = np.array([[ca, -sa], [sa, ca]]); mc = np.array([mxp, -dep])

        # side view: pans to keep the robot in frame; magnet follows angle, depth and x
        lo, hi = min(c[0], mxp - 15) - 15, max(c[0], mxp + 15) + 15      # robot and magnet both in view
        if hi - lo < 90:
            mid = 0.5 * (lo + hi)
            if abs(mid - view["cx"]) > 15:                                 # pan in steps, not every frame
                view["cx"] = mid
            lo, hi = view["cx"] - 45, view["cx"] + 45
        ax_sc.set_xlim(lo, hi); ax_sc.set_ylim(-dep - 14, 10)
        field_lc.set_segments([s_ @ R.T + mc for s_ in flines])
        hc = p["cube_mm"] / 2
        nh = np.array([[0, -hc], [hc, -hc], [hc, hc], [0, hc]])
        mag_n.set_xy(nh @ R.T + mc); mag_s.set_xy((nh * [-1, 1]) @ R.T + mc)
        mag_arrow.set_position((mxp - 0.6 * hc * ca, -dep - 0.6 * hc * sa))
        mag_arrow.xy = (mxp + 0.6 * hc * ca, -dep + 0.6 * hc * sa)
        robot_sc.set_data(x[:, 0], x[:, 1]); robot_tag.xy = (c[0], c[1] + 0.8)
        time_txt.set_text(f"t = {sim.t:.3f} s")

        # close-up: re-centres when the robot leaves the middle
        if abs(c[0] - zoom["cx"]) > 1.0:
            zoom["cx"] += (c[0] - zoom["cx"]) * 0.5
        ax_zm.set_xlim(zoom["cx"] - 2.0, zoom["cx"] + 2.0); ax_zm.set_ylim(-0.55, 1.9)
        body_zm.set_data(x[:, 0], x[:, 1]); s0_dot.set_data([x[0, 0]], [x[0, 1]])
        if qv["N"] != sim.N:
            make_quivers()
        dip = sim.dipoles(); dmax = np.abs(dip).max()
        dl = dip / dmax * 0.14 if dmax > 0 else dip
        qv["dip"].set_offsets(x); qv["dip"].set_UVC(dl[:, 0], dl[:, 1])
        Fm = sim.Fm * 1e6; fmax = np.hypot(Fm[:, 0], Fm[:, 1]).max()     # µN
        # fixed 1-2-5 arrow scale (µN per mm), changed only when arrows get too long or too short
        if fmax > 0 and not (0.08 < fmax / st["fscale"] < 0.6):
            st["fscale"] = next(v for v in (d * 10.0 ** e for e in range(-3, 6) for d in (1, 2, 5))
                                if fmax / v <= 0.45)
        fl = Fm / st["fscale"]
        qv["frc"].set_offsets(x); qv["frc"].set_UVC(fl[:, 0], fl[:, 1])
        fscale_txt.set_text(f"force arrow: 1 mm = {st['fscale']:g} µN")
        M = sim.Mnet(); Bx, Bz = sim.field_at(c[0] * 1e-3, c[1] * 1e-3)
        mnet_q.set_offsets([c]); mnet_q.set_UVC(*[[v] for v in unit(M[0], M[1], 0.45)])
        b_q.set_offsets([c]); b_q.set_UVC(*[[v] for v in unit(Bx, Bz, 0.45)])

        # readout over the last 0.1 s
        H = sim.hist; n = len(H["t"]); k0 = min(n - 1, bisect.bisect_left(H["t"], H["t"][-1] - 0.1))
        vx = wrev = 0.0; sr = float("nan")
        if n > 2 and H["t"][-1] > H["t"][k0]:
            dt_ = H["t"][-1] - H["t"][k0]
            vx = (H["x"][-1] - H["x"][k0]) / dt_ * 1e3
            wrev = (H["theta"][-1] - H["theta"][k0]) / dt_ / (2 * math.pi)
            path = sum(abs(H["x"][i + 1] - H["x"][i]) for i in range(k0, n - 1))
            if path > 1e-7:
                sr = (H["slip"][-1] - H["slip"][k0]) / path
        state, col = classify(vx, wrev, sr)
        state_txt.set_text(state); state_txt.set_color(col)
        lag = math.degrees((math.atan2(M[1], M[0]) - math.atan2(Bz, Bx) + math.pi) % (2 * math.pi) - math.pi)
        _, rad_rms, _ = sim.shape_metrics()
        om = p["omega_rev"]; W = sim.mass.sum() * p["g"]
        vals_now = [f"{'CW' if om > 0 else 'CCW' if om < 0 else 'held'} {abs(om):.2f} rev/s",
                    f"{math.hypot(Bx, Bz)*1e3:.1f} mT", f"{vx:.2f} mm/s",
                    f"{math.degrees(H['theta'][-1]):.0f}°", f"{lag:.1f}°",
                    f"{sr*100:.1f} %" if sr == sr else "-",
                    f"{H['Fn'][-1]*1e6:.1f} / {W*1e6:.1f} µN", f"{(1 - rad_rms)*100:.0f} %"]
        for t_, v in zip(vals, vals_now):
            t_.set_text(v)
        warn_txt.set_text(f"Physics runs at {st['rt']:.2f}x real time (dt = {sim.dt*1e6:.2f} µs)"
                          if st["run"] and st["rt"] < 0.5 else "")

        # graphs (decimated to <= MAXPTS points; slices touch only the drawn samples)
        if st["frame"] % 2 == 0 and n > 1:
            step = max(1, n // MAXPTS)
            t = H["t"][::step]
            pts = np.asarray(H["pts"][::step]) * 1e3
            for k, ln in enumerate(pts_lines):
                ln.set_data(pts[:, k, 0], pts[:, k, 1])
            xs = np.asarray(H["x"][::step]) * 1e3
            com_line.set_data(xs, np.asarray(H["z"][::step]) * 1e3)
            th_line.set_data(t, np.degrees(H["theta"][::step]))
            x_line.set_data(t, xs); mx_line.set_data(t, np.asarray(H["magx"][::step]) * 1e3)
            d_line.set_data(t, np.asarray(H["dist"][::step]) * 1e3)
            for a_ in gx:
                a_.relim(); a_.autoscale_view()
            lo, hi = pts[:, :, 1].min(), pts[:, :, 1].max()
            gx[0].set_ylim(lo - 0.1, hi + 0.6 * (hi - lo) + 0.1)                 # headroom for the legend
        return []

    if handles:
        return sim, sliders, dict(run=b_run, follow=b_fol, reset=b_rst, advanced=b_adv, export=b_csv), update
    if snapshot:
        for _ in range(frames):
            update(None)
        fig.savefig(snapshot, dpi=100)
        print("saved", snapshot)
        return
    anim = FuncAnimation(fig, update, interval=30, cache_frame_data=False)
    plt.show()
    return anim


# ----------------------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--test", action="store_true", help="run the physics validation suite")
    ap.add_argument("--headless", type=float, metavar="SECONDS", help="run without GUI and save results")
    ap.add_argument("--snapshot", nargs="?", const="sim_output/gui_snapshot.png", help="render GUI frames to PNG")
    ap.add_argument("--frames", type=int, default=60)
    a = ap.parse_args()
    if a.test:
        sys.exit(0 if run_tests() else 1)
    if a.headless:
        import matplotlib; matplotlib.use("Agg")
        os.makedirs("sim_output", exist_ok=True)
        s = Sim(); tic = time.time(); s.advance(a.headless)
        print(f"simulated {a.headless} s in {time.time()-tic:.1f} s;", rolling_stats(s))
        s.save_csv("sim_output/headless_history.csv")
        diag_figure(s, "Headless run").savefig("sim_output/headless_diagnostics.png", dpi=110)
        return
    if a.snapshot:
        os.makedirs(os.path.dirname(a.snapshot) or ".", exist_ok=True)
    run_gui(snapshot=a.snapshot, frames=a.frames)


if __name__ == "__main__":
    main()
