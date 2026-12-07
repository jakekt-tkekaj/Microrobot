MAGNETIC SOFT ROBOT SIMULATOR - magnetic_soft_robot_sim.py
==========================================================

Planar (x-z side view) simulation of a ring-curled NdFeB/Ecoflex sheet robot (Hu et al., Nature 2018)
rolled by a 3/4" N52 cube magnet rotating below a rigid substrate. Physics follows the design doc
(Eqs. 1-3, from Abbott et al., Annu. Rev. Control Robot. Auton. Syst. 2020). Only the magnet pose is an
input; the robot's translation and rotation come out of magnetic force/torque, elasticity, inertia,
gravity, contact and friction.

Headline results (defaults, `--test`, 39/39 pass):
  - Magnet rotating in place (design-doc setup), 1 rev/s CW, depth 40 mm, mu 1.0: sustained rolling,
    12 consecutive magnet turns, 47 mm, ~4 mm per turn, measured contact slip 1.1% of path.
  - ASSUMPTION: mu = 1.0 is not measured. It decides the result: at 40 mm the in-place stall boundary is
    0.6 < mu* < 0.7 (mu 0.6 stalls after 6 turns; mu 0.7 rolls 12 turns, slip 2.1%; both are tests).
    Any mu >= 0.7 reproduces sustained in-place rolling. Measure mu for the robot/substrate pair.
    mu = 1.0 accepted by the design owner as the working assumption (2026-12-04).
  - Lower friction or a shallower magnet limits the in-place range (table below); the robot then spins
    in place with slip. This is a physical friction limit, not a model failure.
  - Separate operator-assisted experiment, not the design-doc setup: "Magnet follows robot" keeps the
    magnet under the robot -> 12 turns / 45 mm in 12 s at 1.7% slip.
    In-place workspace (12 s at 1 rev/s; "stall" = first magnet turn with < 0.5 L progress):
      depth   mu 0.6                              mu 1.0 (default)
      25 mm   stalls after 2 turns, x = -6.1 mm   stalls after 4 turns, x = -15.8 mm
      40 mm   stalls after 6 turns, x = -22.8 mm  no stall: 12 turns, -47.4 mm, slip 1.1%
              (mu 0.7 at 40 mm: no stall, 12 turns, -47.1 mm, slip 2.1%)
      60 mm   no stall: 12 turns, -48.4 mm        no stall: 12 turns, -48.3 mm
    The stall happens where the magnet's lateral gradient pull exceeds mu*N; it depends on depth and
    friction (shallow magnet = stronger pull relative to torque), so it is not a fixed fraction of depth.
    The workspace is not bounded by the design: at mu 1.0 the robot keeps rolling (20 turns: -78.6 mm,
    ~2 depths off-axis, field ~1 mT) and leaves the magnet's useful range; the torque/friction balance
    out there is not separately validated.
  - ~1x real time at defaults (1.0-1.1x measured). Stiffer, thicker or shorter robots shrink the stable time step
    (E at its 25 kPa slider cap: dt 1.03 us, ~0.4x real time); the GUI shows the measured physics speed
    whenever it drops below 0.5x real time.


1. RUNNING
----------
  python magnetic_soft_robot_sim.py              interactive GUI
  python magnetic_soft_robot_sim.py --test       validation suite (~100 s); writes ./sim_output/
                                                 test_report.txt, test_rolling_diagnostics.png, test_rolling_history.csv
  python magnetic_soft_robot_sim.py --headless 4 run 4 s at defaults, save CSV + diagnostic plots
  python magnetic_soft_robot_sim.py --snapshot [file.png] --frames N   render the GUI off-screen

The first launch pip-installs missing packages and numba compiles the kernels (~5-10 s, cached in
__pycache__ afterwards). Python 3.10+.


2. PYTHON PACKAGES
------------------
  numpy        arrays, circle fit (lstsq), CSV output
  numba        @njit compilation of the physics kernels (field, forces, contact, integrator). Required for
               practical speed (~3.5e5 steps/s); without it the code falls back to pure Python (very slow).
  matplotlib   GUI (FuncAnimation, Slider/Button widgets, LineCollection, quiver), field-line streamplot,
               diagnostic plots
  stdlib       sys, subprocess, importlib (auto-install), argparse, math, bisect, time, os


3. MODEL
--------
Coordinates: x right, z up, substrate top at z = 0. Angles are CCW in the view (rotation about +y).

3.1 Magnet
  - Cube, side a = 19.05 mm, Br = 1.45 T, moment m = Br a^3/mu0 = 7.98 A m^2, centre (magnet_x, -depth).
  - Field: the cube is split into k^3 point dipoles (mag_sub, default k = 2), each from Eq. (1). A uniformly
    magnetized cube's exterior field is the volume integral of its dipoles, so this converges to the exact
    finite-cube field: 0.15% on-axis vs the analytic block formula (single dipole: 6.6%) and <= 0.17%
    off-axis vs a converged 20^3 integration. mag_sub = 1 is the pure Eq. (1) point-dipole model.
  - Gradient tensor is analytic: dB_i/dx_j = 3k[(m_j r_i + m_i r_j + (m.r) d_ij)/r^5 - 5(m.r) r_i r_j/r^7].
  - Angle alpha(t) = alpha0 - 2 pi omega t (omega > 0 = clockwise, as in the design-doc figure).
    In the y = 0 plane the field is in-plane by symmetry, so the problem is exactly 2-D.
  - Magnet x is a user input (slider). "Magnet follows robot" moves it toward the robot's x with a 0.3 s
    first-order lag, like an operator; the robot's motion is still entirely force-driven.

3.2 Robot discretisation (design doc 2.1 assumptions)
  - n rigid segments (n_seg = 24) between n+1 joints. Segment length ds = L/n.
  - Rest shape: 340 deg arc (nearly closed ring; ends start >= h apart).
  - Mass and magnetic volume lumped at the joints (end joints half). One point dipole per joint.
  - Programmed magnetization in the MATERIAL frame: psi(s) = beta_R - k0 s relative to the local tangent,
    k0 = rest-arc curvature (arc/L), beta_R = 45 deg. This is Hu et al.'s single-wavelength profile
    (k0 = 2 pi/L) programmed for the curled shape actually used, so all dipoles align in the rest ring and
    a uniform field holds that shape rather than bending it (arc = 360 deg reproduces Hu exactly).
    Joint material angle = mean of the two adjacent segment angles, so each dipole rotates with the
    material and is never re-programmed. |M_net| = 63 uA m^2 (Hu et al. Fig. 1: 62 uA m^2).
  - Substrate tilt (tilt_deg, added 2026-12-06): gravity split into a part normal to the substrate and a part
    along +x in the rolling plane (> 0 = downhill toward +x); the magnet-substrate geometry is unchanged (the rig
    sits on the slope). At the rig's measured 2.2 deg it changes mm per turn by ~0.1 % (compare_results/
    tilt_study_20261206.json). Default 0.
  - Friction mu = 1.0 default: an ASSUMPTION (silicone elastomers on smooth rigid substrates are
    commonly mu ~ 1; no measured value for this robot/substrate pair). It was raised from 0.6 after the
    in-place test stalled at 0.6; the boundary 0.6 < mu* < 0.7 is reported and tested. Slider 0-1.5.
  - Defaults (Hu et al.): L = 3.7 mm, w = 1.5 mm, h = 185 um, M = 62 kA/m, rho = 1830 kg/m^3
    (Ecoflex:NdFeB 1:1 by mass), E = 8.45 kPa. E is uncertain and is a slider.

3.3 Forces on each joint
  - Magnetic force  f_i = grad(m_i . B) = (dB/dx) m_i                        Eq. (2)
  - Magnetic torque tau_i = m_i x B (about y)                                 Eq. (3)
    The torque acts on the joint's material angle, is split equally onto the two adjacent segments and
    applied as force couples tau*n/l on each segment's end nodes, so torque reaches the contact through
    the structure. No tangential drive or prescribed motion exists anywhere.
  - Stretch k_s = E w h/ds; bending k_b = E I/ds (I = w h^3/12) toward the preferred turn arc/n.
  - Kelvin-Voigt damping c = k * tau_visc, tau_visc = 0.1 ms (Ecoflex loss tangent ~0.1 near 150 Hz).
    Results are insensitive to it (dx over 2 turns -8.00 / -8.01 / -8.05 mm for 0.2 / 0.1 / 0.05 ms).
  - Gravity; Stokes air drag (negligible); self contact = penalty repulsion between non-neighbour joints
    closer than h (results unchanged for 0.2x-5x penalty stiffness).
  All conservative terms derive from one energy U; the suite checks F = -dU/dx by finite differences
  (1.3e-9), which verifies sign, units and application point of force, torque couples and bending.

3.4 Substrate contact and friction (Moreau-type time stepping)
  v* = v + dt F/m (semi-implicit Euler). Each joint whose gap (z - h/2) would go negative gets a normal
  impulse Pn >= 0 that lands it exactly at zero gap: support without penetration, free lift-off. Coulomb
  friction at impulse level: stick if |m v_x| <= mu Pn, otherwise kinetic friction mu Pn opposes slip.
  Positions then update with the new velocities. Forces = impulses/dt.
  Tracked: contact set, normal and friction force per joint, load-weighted contact slip distance, body
  orientation, contact location, travel distance (all in the CSV).

3.5 Time step
  dt = min(3 us, 0.35 x the explicit stability limit from the chain's largest stiffness and damping
  eigenvalues). Defaults: 3.0 us (dt/2 changes dx by < 0.01%). Stiffer or thinner/shorter robots reduce
  dt automatically (E = 25 kPa -> 1.03 us), so the solver stays stable instead of losing accuracy.

3.6 Placement and parameter changes
  - Start: ring placed with M_net along the local field, then relaxed to static equilibrium with the magnet
    fixed and a temporary drag (time not advanced). Afterwards the dynamics have no artificial damping.
  - Robot-geometry changes rebuild the robot at its current position and orientation and re-settle it
    (re-settling in the new shape moves it by <= 0.5 deg / 22 um, tested at rest and mid-roll).
  - GUI magnet changes (speed, angle, depth, x, Br) are 0.3 s ramps in simulated time while running, like
    a hand-moved magnet; while paused they apply immediately and the robot is re-settled.


4. CODE LAYOUT
--------------
  ensure_packages()      pip-installs numpy / matplotlib / numba if missing
  DEFAULTS, RAMP_KEYS    physical parameters; keys ramped by the GUI
  place_sources()        positions/moments of the cube's sub-dipoles for angle alpha        [numba]
  field_grad()           B and gradient tensor at a point, Eq. (1) + analytic derivative    [numba]
  compute_forces()       all nodal forces + potential energy; per-dipole force Fm, torque tq [numba]
  run_steps()            integrator + contact/friction impulses for n steps                [numba]
  Sim                    _pack (parameters -> solver vector, stable dt), build/relax, set_params (single
                         path for every UI/test change, optional ramp), advance (1 ms chunks, ramps, follow
                         mode, history), observables, bounded history (above 100k samples every other sample
                         is dropped, newest kept: memory stays < ~100 MB, early history gets coarser), save_csv
  rolling_stats()        rolling/slip/shape metrics over a time window
  run_tests()            validation suite (section 6)
  diag_figure()          6-panel diagnostic plot
  run_gui()              GUI (handles=True builds it off-screen for the GUI wiring test)


5. GUI
------
Minimal dark layout: one colour per quantity (orange robot / M_net, blue field, red magnetic force, white
dipoles), no panel frames, symmetric 4% margins.
  Side view (to scale): substrate with marks every 5 mm (long every 10 mm), magnet (N red / S blue, arrow
     = magnetization) that rotates, moves with depth and x, faint field lines, labelled robot. Pans to keep
     the robot in view. Elapsed time top-left.
  Robot close-up (re-centres on the robot): dipole on every joint, magnetic force vector on every dipole at
     a fixed 1-2-5 scale ("1 mm = X uN", so lengths compare across frames), M_net and B at the robot,
     white dot = material point s = 0, 1 mm ticks with 5 mm labels.
  Readout: motion state (Holding / Rolling / Rolling with slip / Spinning in place, from speed, spin rate
     and measured slip), magnet, |B|, speed, orientation, angle(M_net, B), slip over the last 0.1 s, normal
     force / weight, roundness (1 - rms radial deviation from a fitted circle); measured physics speed when below 0.5x real time.
  Graphs (separate): points along robot (x-z paths of s = 0, L/4, L/2, 3L/4 and COM, with legend),
     orientation, x position (robot and magnet), distance travelled. Drawn from <= 3000 points.
  The side view widens/pans to keep both robot and magnet in frame.
  Controls: Magnet (speed [rev/s, + = CW] = the angular-velocity input, angle, depth, x, Br), Robot (L, w,
     h, E, friction mu). "Advanced" reveals magnetization, rest arc, playback speed
     and the magnetization strip of the unrolled sheet.
     Buttons: Pause/Play, Magnet follows robot, Reset (t = 0, current settings, magnet x = 0),
     Advanced, Export (CSV + plots to ./sim_output). Robot sliders apply once the slider rests (debounced).


6. VALIDATION (python magnetic_soft_robot_sim.py --test)  -  39/39 PASS
-----------------------------------------------------------------------
Unit
  - Field gradient analytic vs FD 2e-11; curl-free 2e-11
  - Cube field (k = 2): 0.15% on-axis vs exact block formula; <= 0.17% off-axis vs 20^3 integration
  - F = -dU/dx (elastic + magnetic force + torque couples + gravity) 1.3e-9; tau = d(m.B)/d(angle) exact
  - Rest ring force-free (5e-18 N); bending restores the preferred curvature
  - Magnetization rotates rigidly with the material; |M_net| = 63.4 uA m^2 (Hu: 62)
Contact / statics
  - Gravity only: sum Fn = weight (0.00%), zero penetration, 0.3 nm motion at rest; sag 14% matches the
    soft-ring scale 12 rho g R^3/(E h^2) = 18%
  - Magnet fixed: sum Fn = weight + magnetic pull (73.1 uN = 4.0x weight) to < 0.1%, at rest
Rolling (1 rev/s CW, depth 40 mm)
  - Magnet in place, 4 turns: 4.16 body rev, dx -16.0 mm (-4.02/-3.98/-3.99/-3.95 per turn), slip ratio
    0.012, distance per revolution 1.04 L, M_net lags B by <= 4.7 deg, magnet CW -> robot rolls to -x
  - Magnet in place, 12 turns: 12.3 body rev, -47.4 mm, every turn -3.91..-4.02 mm, slip 0.011
  - Shape: radial rms 6.5% mean / 9.9% max of R0, curvature error 15% mean / 27% max. Limits: mean <
    gravity sag scale 12 rho g R^3/(E h^2) = 18%; max < 30% fixed (the original a-priori limit, tighter
    than the sag scale under the rolling load W + Fmag = 4.0 W, i.e. 72%). Margin on the max is small
    (27 vs 30%); ends stay apart (1.74 h), no collapse. The deviation is elastic (soft 8.45 kPa sheet under gravity + a magnetic pull
    of 4x its weight): E = 50 kPa halves it (7.3%).
  - Reverse omega reverses rolling; mu 1.0 / 0.3 / 0 -> slip 0.012 / 0.41 / 0.98 (rolling needs friction)
  - Sensitivity, mu 0.6: stalls at x = -22.8 mm after ~6 turns, slip 0.63 afterwards (see table)
  - Boundary, mu 0.7: rolls 12 turns in place, -47.1 mm, slip 0.021
  - Frictionless (mu 0): slip 0.98, rolling impossible; the net drift (~185 mm in 2 s, sliding under the
    lateral pull) is a frictionless extreme, reported but not validated. Momentum balance holds per step.
  - Operator-assisted experiment, magnet follows robot, 12 s: 11.5 rev, -44.7 mm, slip 0.028
Numerics / UI
  - dt halved: identical dx (-7.983 mm); n = 16 / 24 / 36: -8.20 / -7.98 / -7.93 mm
  - Performance 3.7e5 steps/s = 1.11x real time at defaults
  - Every UI parameter reaches the solver; depth changes the load; ramped moves to every slider extreme
    stay finite and return to contact (peak hop 0.9 mm when Br is switched back on with M_net misaligned:
    magnetic torque ~100x gravity torque, a physical snap-over); paused edits apply; rebuild keeps pose
    (<= 0.5 deg incl. mid-roll); history bounded; GUI controls driven off-screen (debounce, ramps, pause, follow, reset)


7. DEVELOPMENT LOG
------------------
  it  change                                                        result
  1   first coupled model (impulse contact, energy-consistent        23/25; slip 0.05, 2.09 rev / 2 turns;
      forces, numba)                                                 fail: 4 um drift at rest
  2   static-equilibrium placement (undamped ~220 Hz rocking mode     drift 0.01 nm; 24/27
      was excited by the start state)
  3   measured contact slip replaces kinematic estimate; arc 340      slip 0.014; fail: E = 50 kPa 42% slip
  4   automatic stable dt (Kelvin-Voigt damping was at the explicit   E = 50 kPa slip 0.015, dt-converged;
      limit: dt 2 vs 1 us gave 42% vs 4% slip)                       28/29
  5   relax to true equilibrium                                      29/29
  6   minimalist GUI; slider sweep: instant 40 -> 14 mm depth jump    30/30
      launched the robot -> magnet sliders ramp
  7   independent reviews (2 models). Added: magnet x + follow mode   37/37; 1.06x real time (was 0.53x)
      (12-turn sustained rolling), long-run stall test, motion-state
      classifier, fixed force-arrow scale, paused edits apply,
      rebuild keeps orientation, debounced geometry sliders, slider
      caps (E <= 25 kPa, h 100-300 um, L >= 2.5 mm) + speed warning,
      bounded history, tau_visc 0.1 ms + dt 3 us (converged), 0.3 s
      ramps, off-axis field test, GUI wiring test, legend/layout fixes
  8   review round 2: magnetization programmed for the rest arc       37/37; radial rms 8.2 -> 6.5%,
      (ends no longer forced shut), speed warning from measured       curvature err 17 -> 15%, slip 0.024
      real-time factor, E cap 25 kPa, strip moved to Advanced,
      view keeps robot + magnet, rebuild test mid-roll, follow-mode
      test relabelled as operator-assisted
  9   review round 3: depth x friction sweep of the in-place range;   38/38; in-place 12 turns, slip 1.1%
      default mu 0.6 -> 1.0 (silicone on smooth substrate); 12-turn
      in-place sustained-rolling test; mu = 0.6 stall kept as a
      sensitivity test; shape limits tied to the elastic sag scale
  10  review round 4: mu = 1.0 stated as an assumption; boundary    39/39
      test at mu 0.7 (rolls); shape peak limit fixed at 30%
      (justified vs the magnetic-load sag scale); workspace and
      frictionless notes


8. KNOWN LIMITATIONS / NEXT STEPS
---------------------------------
  - In-place range is friction/depth limited (table in the headline): at 40 mm the boundary is
    0.6 < mu* < 0.7. The default mu = 1.0 is assumed, not measured; it is the input that decides whether
    the design-doc setup rolls. Measure it.
  - Shape peak curvature error 27% vs a 30% limit: small margin; it scales with 1/E, so it hinges on E.
  - Shape: the 8.45 kPa ring deforms ~6.5% (radial rms) under gravity + magnetic load. E is the main
    uncertain input; measure it.
  - 2-D model: no out-of-plane motion, twisting or width effects; extensible elastica.
  - Rigid substrate, contact only at the 24 joints (small ripples in the position/orientation curves; a
    segment-contact model would smooth them), no rolling resistance.
  - Field model validated against analytic/converged cube integrals, not yet against measured field data.
    Use mag_sub = 3-4 closer than ~20 mm from the magnet face.
  - Explicit integration: stiff settings are slower (dt shrinks). An implicit stretch/damping treatment
    would remove this.
  - Fixed 16 x 9.2 in figure; panels scale with the window but very small screens get cramped.
  - Video/pose mapping: history/CSV log COM, orientation, tracked material points, magnet pose and contact
    data on a 1 ms grid; field_on_grid() can generate a dipole plot from a measured magnet pose.


9. OBSTACLE STUDY (added 2026-12-06; simulation only, rubric "h >= 10 t")
--------------------------------------------------------------------------
Model change: the ground can now include a rigid box obstacle on the substrate (parameters obs_x_mm,
obs_w_mm, obs_h_mm; obs_h_mm = 0 = flat, the default). Contact is the same impulse/Coulomb law as
before, applied along the normal of the nearest ground surface (signed distance to the union of
the z < 0 half-space and the box; tangent = normal rotated -90 deg). With no obstacle the new code
reduces exactly to the original plane contact: the validation suite is still 39/39.

Run:  ../.venv/bin/python obstacle_study.py --demo   -> obstacle_output/ (film strip PNG, MP4 of both
      robots, per-frame node positions .npz, obstacle_summary.json with the height sweep)

Setup (all real-setup values): magnet rotating in place 38.48 mm below the surface at 0.68 rev/s
(the gimbal's calibrated pitch speed, sense chosen so the robot moves +x), Br 1.10 T (Hall-measured
field), mu 1.0 on floor and obstacle, robot starts 7 mm left of the magnet axis; obstacle: rigid box,
left face 3 mm left of the axis, 6 mm long, height h.

Result (pass = whole body on the top face, then back on the substrate beyond the far face):
  robot                                            h = 0.5  1.0  1.5  1.9  2.5  3.0  3.5 mm
  provided ring (Hu profile on 340 deg arc,         pass  FAIL FAIL FAIL FAIL FAIL FAIL
    L 3.7 mm, t 185 um)
  same sheet re-magnetised: straight, uniform       pass  pass pass pass pass pass FAIL
    axial M (beta 0, arc 1 deg) -> tumbles
  h = 1.9 mm = 10.3 t: on the top face at 1.06 s, over and down at 2.42 s (demo case).
Why: the ring rolls (stride = its 3.9 mm circumference, radius 0.62 mm) and cannot climb a step much
higher than its radius; it stalls against the wall, pulled toward the magnet axis. The straight
sheet tumbles end over end (stride L = 3.7 mm per half magnet turn): its free end swings up to L
above the pivot and lands on any step lower than about L (fails at 3.5 mm ~ 0.95 L).
Numerical checks (demo case): dt 3 -> 1.5 us, n_seg 24 -> 36, mag_sub 2 -> 3 change the on-top and
over times by <= 3 ms and the end position by <= 0.04 mm; no node penetrates the ground.
Achievable with the supplied setup? The actuation, yes: it is the gimbal's own in-place pitch
rotation at the measured speed and depth. The robot, not as supplied: it needs the sheet magnetised
straight along its length (re-magnetise flat in a uniform field instead of wrapped on the Hu
template), so it is a design proposal, not a test we can run with the provided sample.
