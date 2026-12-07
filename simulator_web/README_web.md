# Browser simulator and testbed twin

`index.html` is the interactive simulator for the website: a 3D view of our testbed (the team's Onshape CAD),
whose gimbal moves with the simulated magnet, plus the robot, the field, and replays of logged rig runs
beside the real camera video.

## Run it

Browsers block JavaScript modules on `file://` pages, so serve the folder:

```bash
cd sim/web && python3 -m http.server 8000      # then open http://localhost:8000
```

On GitHub Pages it works as is: copy the whole folder (keep `cad/` and `data/`) and link to its `index.html`.
three.js loads from unpkg.com, so the page needs internet access.

## Files

| File | What it is |
|---|---|
| `sim_engine.js` | The physics, a port of `magnetic_soft_robot_sim.py` (same model and results; it also caps the contact push-out speed at 20 mm/s), plus the 3D extension and the autopilot. No dependencies; runs in Node and browsers. |
| `sim_host.js`, `sim_worker.js` | Runs the engine in real time in a Web Worker: presets, scripted schedules, replays, keyboard driving. |
| `app.js`, `index.html`, `style.css` | The page: three.js scene, controls, readouts, validation table. |
| `cad/testbed.glb` | The testbed CAD, regrouped into `Fixed`, `Yaw` and `Pitch` nodes and quantized from `cad/testbed_src.gltf` (Onshape export, 18 MB). `cad/testbed.step` is the original STEP. |
| `data/replay_*.json`, `.mp4` | Two logged rig runs (5 Dec 2026): commands and tracked positions, and the top-camera video cropped to the dish and re-timed to the log clock. |
| `data/replay_validation.json` | Per-move comparison of those runs with the simulator. |
| `tools/test_engine.mjs` | Regression checks: Python agreement, step size, steering, obstacle, slalom, sideways pull. |
| `tools/replay_validate.mjs` | Re-runs every logged move on the simulator and writes `data/replay_validation.json`. |
| `tools/make_replays.py` | Builds `data/replay_*` from `ME491_vision/logs`. |

To rebuild the CAD: `tools/build_glb.mjs` needs `npm i @gltf-transform/core @gltf-transform/functions @gltf-transform/extensions meshoptimizer`.

## Frames and conventions

- World frame = the tracker's camera frame: origin on the magnet axis, x right and y up in the top-camera image, z up, mm. The dish surface is z = 0.
- Gimbal yaw command: -135 to +135 deg (270 deg servo, centred at power-up). The magnet spins in a vertical plane at heading 86 deg - yaw (measured steering map: 86 - 1.05 yaw, rms 4 deg). UP rolls the robot along that heading, DOWN the opposite way.
- The CAD is placed by rotating its frame 86 deg about z, so that its pitch plane at yaw 0 matches the measured UP heading. The CAD's dish is replaced with a thin glass dish whose floor top is the measured 38.48 mm above the magnet centre.

## Validation (`node tools/test_engine.mjs`, `node tools/replay_validate.mjs`)

- Same answers as the Python simulator: 5.265 and 4.921 mm per turn against Python's 5.258 and 4.924 (real setup), and the obstacle tumbler on top at 1.06 s and over at 2.40 s (Python 2.42 s).
- 24 logged moves (8 yaw angles, both directions, 1.5 to 3 s presses) re-run from the measured start positions, with nothing fitted:
  - heading error 3.3 to 3.9 deg rms
  - mean distance error -2.7 % (steering map) and -0.8 % (closed loop), mean absolute error 10.8 % (steering map) and 8.5 % (closed loop)
  - mean end-point error 0.6 to 0.8 mm
  - The simulator overshoots UP moves and undershoots DOWN moves in the steering map (+6 % and -12 %). The rig rolls DOWN farther than UP (5.9 vs 4.7 mm per turn), which the model does not explain. A tilted dish is the suspect.

## Update 6 Dec 2026: measured strip geometry
- Defaults now use the caliper-measured strip: L 3.31 mm, w 1.40 mm, h 190 um, rest curl 257 deg (from L and the
  1.47 mm side-view ring diameter). Before: inferred L 4.9 mm, 1.7 mm, 185 um, 340 deg.
- `tools/test_engine.mjs` keeps the Python-agreement checks on the old geometry (pinned) and adds the new one
  (Python `predict_bench_20261206.py`: 4.407 UP / 4.366 DOWN mm/turn at 0.754 rev/s; engine 4.407 / 4.366). 13/13 pass.
- 6 Dec bench (taped dish, three magnet speeds 0.305/0.482/0.754 rev/s from video): sim 4.38-4.51 mm/turn vs rig
  4.51-4.85 UP (-2 to -9 %), 4.81-4.94 DOWN with the filmed DOWN magnet speed (-9 to -10 %).
- 5 Dec replays (`replay_validate.mjs`, bare dish) with the measured strip: mean distance error -15.5 % (steering map)
  and -12.5 % (closed loop); UP -4 to -6 %, DOWN -21 to -28 %; heading rms unchanged 3.3-3.9 deg. The 5 Dec DOWN moves
  went up to 5.9 mm/turn, more than the ring circumference (~4.6 mm): sliding on the bare dish, likely helped by the
  measured 2.2 deg dish tilt (not modelled yet). The old inferred L 4.9 mm had absorbed this.

## Update 6 Dec 2026 (D6): dish tilt
- New inputs `tilt_deg` (slope) and `tilt_dir_deg` (world heading of downhill); the rig sits on the slope, so only
  gravity's direction changes. Python has `tilt_deg` in the rolling plane. Both agree (2.2 deg: UP 4.402 mm/turn).
- Result (`simulator_python/compare_results/tilt_study_20261206.json`): the measured 2.2 deg tilt changes the distance
  per turn by ~0.1 %. Lower friction makes the strip spin in place (less travel), never more. So neither explains the
  5 Dec DOWN moves of up to 5.9 mm/turn; that excess stays open. Default tilt is 0 (direction on the rig not mapped).
- Checks: `node tools/test_engine.mjs` 14/14, `python magnetic_soft_robot_sim.py --test` 39/39.

## Update 6 Dec 2026 (D3): side-view shape
- `simulator_python/side_shape_20261206.py`: rig's held magnet steps re-run on the measured strip, rendered as the side
  camera sees it, measured with the rig's ring-coverage code. Ring radius: mean error 0.0 %, rms 6 %. Curl (camera
  measure): −9 deg mean, rms 28 deg; true model curl 244–279 deg. Body follows the magnet in both (rig 345, sim 434 deg
  over 8 pulses). Figure: `data/bench_20261206/figures/side_shape_sim_vs_rig.png`.

## Update 6 Dec 2026 (D4): third replay, 6 Dec steered run
- `data/replay_steered_20261206.*` (run 025, 16:05): closed-loop curves R/L (spin + yaw together, undone by reversing the
  spin) and the 5 mm waypoint square; firmware v3 adaptive spin. Built by `tools/make_replays.py --only=steered_20261206`
  (needs the source video: set REPLAY_VIDEO_DIR to the folder holding autocurve_20261206_160502.mp4).
- Replay format: optional 7th column `spin_rev_s` (logged pitch command -> rev/s from the 6 Dec phone video) and
  `yaw_offset_deg` (133 on 6 Dec vs 86 on 5 Dec). `sim_host.js` and `replay_validate.mjs` use both; 5 Dec replays unchanged.
  `replay_validate.mjs` drives 6 Dec moves row by row (yaw and spin speed change during a press).
- Result (18 moves): mean distance error -10 % (UP -1.3 %, DOWN -16.9 %), heading rms 13.8 deg, end point 1.49 mm.
  DOWN is short on both days and both surfaces.
- Page preset: "Replay: steered curves + 5 mm square, 6 Dec (real video)". The 3D gimbal now turns with the yaw command
  (was plane - 86, which is the same thing only for the 5 Dec offset).

## Update 6 Dec 2026, 20:15: DOWN magnet speed filmed
- DOWN 0.300 / 0.488 / 0.757 rev/s vs UP 0.305 / 0.482 / 0.754: the same within 2 %. The DOWN shortfall is not a speed
  difference. Rig DOWN mm/turn on the taped dish 4.94 / 4.88 / 4.81 (sim -10 / -9 / -9 %). The 6 Dec replay used the
  same speed table for both directions, so its numbers stand. Open: strip asymmetry (unmeasured magnetisation profile).

## 3D model (reduced order)

The sheet's deformation, rolling and contact are computed in the vertical plane the magnet spins in (the
validated planar model). The plane turns with the yaw servo about the magnet axis, and the body keeps its world
position when it does. The robot also has a rigid sideways degree of freedom: the field's sideways gradient
pulls it toward the axis, and Coulomb friction on its contacts resists that pull. Obstacles are cut by the robot's plane, over its full width, so the robot meets
them only along its direction of travel. If a yaw turn sweeps the plane into an obstacle, that obstacle is
ignored until the robot is clear of it. The page lists the remaining assumptions and limits.
