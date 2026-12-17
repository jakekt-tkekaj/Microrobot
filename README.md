# Microrobot

> **Taking over, or a new Claude with no history? Start with [`HANDOFF.md`](HANDOFF.md):** status, the 6 Dec bench plan, what to do next, and the conventions already settled. This repo is the complete project: everything from the original working folder except the Python `.venv` (rebuild it with pip, see "How to run").

Website URL: https://jakekt-tkekaj.github.io/Microrobot/ME491Website.html

ME 491 (Fall 2026, Prof. Tianlu Wang), Topic 1: millimetre-scale magnetic soft robot (Hu et al., *Nature* 2018).
A ring-curled NdFeB/Ecoflex sheet robot rolls on a petri dish, driven by a 3/4" N52 cube magnet on a
2-servo gimbal underneath. This repo holds the website plus everything built so far: the vision
tracker, closed-loop controllers, gimbal control and firmware, the physics simulator, and all the data.

**Deadlines:** presentation with live website demo **12/8** (or 12/10). Report, package, slides and website
link due **12/15, 23:59 HST**. The requirements are in `docs/prj_description.pdf` and the grading in
`docs/prj_rubric.pdf`.

---

## Folder map

| Folder | What is in it |
|---|---|
| `ME491Website.html` | The current website (served by GitHub Pages at the URL above). |
| `simulator_web/` | Browser 3D simulator and testbed twin (three.js): `index.html`, physics in `sim_engine.js`, CAD in `cad/`, replays in `data/`, tests in `tools/`. |
| `simulator_python/` | The physics simulator (Python, numba). Its README covers the model, equations, parameters and validation; `sim_output/test_report.txt` is the validation run. `compare_real.py` runs it at the real setup; `compare_results/` holds the outputs. |
| `vision/` | OpenCV top/side-view tracker and the closed-loop controllers, with their own README. Calibration and learned models are in the `.json` files. |
| `control/` | Keyboard gimbal control (`gimbal_control.py`), a logging version (`gimbal_control_logged.py`), and the Arduino firmware: `arduino/gimbal_firmware.ino` (original) and `arduino/gimbal_firmware_v2/` (adds a run-time pitch speed command, `Snnn`). |
| `data/infineon/` | TLE493D-W2B6 Hall sensor exports (';'-separated, about 990 Hz, no per-sample timestamps). |
| `data/logs/` | Every run log as CSV/JSON (see "Data guide"). |
| `data/videos/experiment/` | Real camera recordings with the tracking overlay. |
| `data/videos/synthetic_tests/` | Controller tests against a synthetic strip. **Not real experiments.** Label them that way on the site. |
| `data/figures/` | Plots and snapshots, ready for the website and slides. |
| `docs/` | Project description, rubric, and the original simulator design doc. |

Test plan and presentation outline (Claude Doc): https://claude.ai/artifact/4cFbZRjCwKxg2rfPNfJvAf

---

## Hardware and coordinates

- **Magnet:** 19.05 mm N52 cube. Its centre is **38.48 mm** below the petri-dish surface.
- **Yaw (bottom servo):** 270° positional servo, at 45°/s while LEFT/RIGHT is held. It steers the rolling direction.
  - The firmware re-centres yaw (135°) every time the serial port opens, so yaw 0 = centre at each script start, and the range is ±135°.
- **Pitch:** continuous servo that spins the cube's N-S axis. This is the simulator's drive angle α(t), held with UP/DOWN.
  - Calibrated with the Hall sensor: **UP 0.679 rev/s (244°/s), DOWN 0.717 rev/s (258°/s)**.
- **Serial protocol:** `"LRUD\n"` key states (for example `0010` = UP) at 115200 baud, about 30–50 Hz.
  - The firmware stops on timeout.
  - An Uno resets when the port opens.
- **Hall sensor:** TLE493D-W2B6 on the gimbal arm, so it co-rotates with yaw and works as a pitch encoder.
  - Mounted 23.21 mm from the magnet centre. It was 17.59 mm, which saturated the ±160 mT range.
  - Axes: Z is radial, Y tangential, X roughly along the pitch axis (tilted 10–14°).
- **Top camera:** USB camera, AVFoundation index 0, 1280×720.
  - Scale is **0.04736 mm/px**.
  - World origin = magnet axis, at pixel (699, 362) (`vision/settings.json`).

## Key measured results so far (2026-12-05)

1. **Closed-loop roll to a distance** (`vision/auto_roll.py`, camera feedback, learns d = k·T + c per direction).
   - Session 2 hit **8/8 runs within ±1 mm** of ±10 mm targets, 7/8 on the first shot. The median first-shot error was 0.24 mm.
   - Learned: **UP 3.21 mm/s = 4.7 mm per magnet turn; DOWN 4.23 mm/s = 5.9 mm per turn.**
   - Files: `data/figures/autoroll_learning_curve.png`, `data/videos/experiment/autoroll_20261205_172459.mp4`.
2. **Simulator vs experiment, rolling distance per magnet turn.**
   - Setup: real depth 38.48 mm; caliper-measured strip (L 3.31 mm, w 1.40 mm, h 190 µm, curl 257°).
   - Simulator: **4.38 mm/turn, 0.5% slip.** Measured: **5.31 mm/turn.** The error is about −18% (UP −7%, DOWN −26%). The earlier −4% used an inferred 4.9 mm strip length.
   - At 25 mm depth the simulator predicts 33–36% slip. Field strength (Br 1.10 vs 1.45 T) made no difference at 38 mm with the old strip values; not re-checked with the measured ones.
   - File: `data/figures/sim_vs_real_mm_per_turn.png`, made by `simulator_python/compare_5dec.py`.
3. **Steering map** (`vision/auto_curve.py`).
   - UP rolling heading = 86° − 1.05 × yaw (camera frame, deg), rms 4°, over yaw −90…+90°. DOWN is +180°.
   - Predicted turning radius while rolling and yawing together: about 3.9 mm.
   - File: `data/figures/steering_map.png`.
4. **The strip is pulled to the magnet axis.** Within about 4 mm of it, yaw alone drags the strip inward. On the black disc over the axis the tracker can't see it. `auto_curve.py` has a keep-out circle for this.
5. **Field measurement.** Measured peaks are 88 mT radial and 45 mT tangential, against 117/59 mT from the exact-cube model at Br 1.45 T. That is **about 25% low**: either Br ≈ 1.10 T, or the Hall point is about 2.5 mm further than CAD says. Files: `data/figures/hall_calibration_test*.png`.
6. **UP/DOWN asymmetry** (4.7 vs 5.9 mm/turn) is not explained by the model. A slightly tilted dish is suspected; check it with a level.

## Data guide (`data/logs/`)

| File pattern | Content |
|---|---|
| `input_*.csv` | Gimbal command log: wall_time, key states, integrated yaw/pitch. Merges with tracker logs on `wall_time` (`vision/merge_runs.py`). |
| `autoroll_*_runs.csv` | One row per closed-loop run: target, first-shot error, final error, corrections, learned k/c. |
| `autoroll_*_frames.csv` | Every camera frame: strip x/y (mm), distance along the rolling line, phase, command. |
| `autocurve_*_frames.csv` / `_summary.json` | Steering experiments: frames with yaw command and keys, plus the analysed summary. The 12/05 17:45 run holds the 7-point steering map. The 17:55 and 17:58 runs failed: the strip was trapped on the magnet disc (yaw-reset bug, now fixed). |
| `*_sim_*` | Synthetic-strip controller tests, **not experiments**. |
| `runs.csv` | Run index for the Hall calibrations (cal1, cal2). |
| `data/infineon/StraightLineTest1/2` | Hall data for cal1/cal2. Match them with `input_20261205_165543.csv` and `input_20261205_171536.csv` using `vision/hall_calibration.py`. |

## How to run

```bash
# vision tools (Python 3.13, macOS; run from a terminal that has camera permission)
cd vision && python -m venv .venv && .venv/bin/pip install -r requirements.txt pyserial matplotlib
.venv/bin/python strip_tracker.py --cam 0 --mode top      # live tracker, H = help
.venv/bin/python auto_roll.py --target 10 --runs 8 --max-excursion 20 --tol 1.0
.venv/bin/python auto_curve.py                             # steering map, curves, waypoint square
.venv/bin/python auto_roll.py --sim                        # no hardware

# simulator
cd simulator_python && pip install -r requirements.txt
python magnetic_soft_robot_sim.py            # interactive GUI (matplotlib)
python magnetic_soft_robot_sim.py --test     # 39-check validation suite, writes sim_output/
python compare_real.py                       # mm per turn at the real setup
```

---

## What still has to be built (from the rubric, 20 points each unless noted)

1. **Browser simulator with a rotatable 3D view: DONE (12/06), see `simulator_web/` and its `README_web.md`.** It ports the physics to JavaScript (same answers as Python to 0.2%), uses the testbed CAD as the 3D scene with the gimbal moving, replays logged rig runs next to the real video, and scores 24 real moves (heading error 3.9° rms, end-point error 0.6–0.8 mm). Serve it with `python3 -m http.server` in `simulator_web/`. Original requirements, kept for reference:
   - visitors can change inputs and see updated predictions: magnet speed (rev/s), depth (mm), yaw (deg), Br (T), L/w/h, E, μ, magnetization profile
   - **actuation controls + a rotatable 3D view** (three.js works well)
   - labeled controls with units, a **reset** button and short instructions
   - a **default example matching an experiment**: depth 38.48 mm, 0.68 rev/s, L ≈ 4.9 mm, w ≈ 1.7 mm, h = 185 µm
   - the stated assumptions and operating limits, with simulated results kept separate from experimental ones

   **Suggested route:** port the model to JavaScript. It is 24 rigid segments with point dipoles on the joints, the cube magnet as 2³ sub-dipoles with an analytic gradient, semi-implicit Euler at 3 µs steps, and impulse contact with Coulomb friction. The kernels are `place_sources`, `field_grad`, `compute_forces` and `run_steps` in `simulator_python/magnetic_soft_robot_sim.py`. The model is planar (x-z), so the 3D view can extrude the chain by width w, and yaw can rotate the rolling plane. Check the port against `python magnetic_soft_robot_sim.py --test`: about 4 mm per turn at 40 mm depth with the defaults, and 5.09 mm/turn with the real-setup parameters.
2. **Obstacle traversal in simulation, h ≥ 10t. DONE in the Python simulator (12/06); the browser version is still to do.** See `simulator_python/README_magnetic_soft_robot_sim.txt` section 9 and `simulator_python/obstacle_output/` (film strip, MP4, frames .npz, summary).
   - Setup: real values throughout (magnet 38.48 mm below, 0.68 rev/s, Br 1.10 T, μ 1).
   - The provided ring robot climbs only 0.5 mm and stalls at 1.0 mm.
   - The same sheet re-magnetised straight, with uniform axial magnetization, tumbles over **1.9 mm = 10.3 t**, and up to 3.0 mm.
   - Numerically converged in dt, n_seg and mag_sub.
   - Achievability: the actuation is the gimbal's own; the robot needs re-magnetising.
   - Still to do: the website needs it as a reproducible example showing h and t. The `.npz` frames can drive a web animation directly.
3. **Validation under ≥3 actuation conditions**, with quantitative errors. We have one condition, rolling at 38.5 mm. Planned: three pitch speeds or depths, steered-rolling curves, and **side-view sheet deformation** (the tracker's side mode gives curl and curvature κ(s)).
4. **Website, 5 sections:** Design, Fabrication, Modeling & simulation, Experiments, Comparison.
   - It must start with an overview, team names and a photo or video.
   - Design needs labeled CAD or drawings with dimensions.
   - Fabrication must explain Hu et al. sample fabrication and magnetization with generated (not hand-drawn) schematics.
   - Include references, source code, design files, team contributions and an AI-use statement, and label AI-generated visuals.
5. **Speed conditions (prediction ready):** `simulator_python/compare_results/speed_predictions.json`. The simulator predicts 5.0–5.4 mm per magnet turn with under 1% slip from 0.3 to 1.2 rev/s, so mm/s should scale with speed. The bench measures this tomorrow at 50/75/100 % pitch speed (`vision/BENCH_2026-12-06.md`).
6. **Report package (12/15):** 8–10 page report, BOM, CAD, fabrication and assembly instructions, data (this repo), AI-use log with reflection.

Note on repo size: `data/videos/` is about 190 MB (largest file 90 MB, under GitHub's 100 MB per-file limit). Use Git LFS, or leave out the synthetic-test videos, if pushes get slow.
