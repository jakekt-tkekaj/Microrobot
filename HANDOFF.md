# HANDOFF: pick up here (written the night of Fri 5 Dec 2026, HST)

This file is for a Claude (or person) taking over the ME 491 magnetic soft robot project from Owen's
sessions. Read it top to bottom before touching anything. After that, `README.md` is the reference for
the hardware, the data and how to run everything, and `simulator_web/README_web.md` covers the 3D
browser simulator.

**Where we stopped:** all the software is built and pushed (simulator commit `59467e1`), and the website already embeds the simulator. The next step is the
**bench session on Sat 6 Dec**. It collects the data the rubric still needs, then that data gets
analysed and folded into the simulator, website and slides. The presentation is **Mon 8 Dec**.

**Repo completeness (checked Sat 6 Dec, 2 pm HST):** this repo now holds everything from Owen's working folder
except the Python virtualenv (`.venv`, rebuild it with pip, see README "How to run") and a few scratch files.
That means every script, both firmware versions, all calibrations and learned models, the simulators and every log
up to 5 Dec 18:00 HST. **No 6 Dec bench data exists yet.** When the bench runs, new logs land in
`vision/logs/` (see `vision/logs/README.txt`).

### If you are a fresh Claude on another account
You have none of the earlier conversation, project memory or claude.ai artifacts; this file *is* that memory.
Read this file, then `README.md`, then `vision/BENCH_2026-12-06.md`. Don't redo finished work (sections 3 and 7).
Ask the user for what only they know (section 9) instead of guessing.

---

## 1. The project in five lines

- ME 491 (Prof. Tianlu Wang), Topic 1: a mm-scale magnetic soft robot after Hu et al., *Nature* 2018.
- The robot is a 185 µm NdFeB/Ecoflex sheet that is **always curled** into a horseshoe/ring about 1.7 mm across.
  It **never unrolls while the magnet is present** (Owen was firm on this; don't model or present it flat).
- It rolls on a petri dish. A 3/4" N52 cube magnet sits 38.48 mm below the dish surface (magnet centre to surface), on a 2-servo gimbal.
  Pitch (continuous servo) spins the magnet and makes it roll. Yaw (270° positional servo) steers.
- A USB top camera and an OpenCV tracker (`vision/`) give the position, which closes the loop in `auto_roll.py` / `auto_curve.py`.
- The simulators: `simulator_python/` is the reference physics. `simulator_web/` is the browser 3D twin with the testbed CAD and replays of real runs.

## 2. Deadlines

| When | What |
|---|---|
| **Sat 6 Dec** | Bench session (section 4) + analysis of its data (section 5) |
| **Sun 7 Dec** | Website (5 sections) and slides |
| **Mon 8 Dec** (or 10 Dec) | 12 min presentation + 2 min Q&A, **with a live website demo** |
| **Mon 15 Dec, 23:59 HST** | 8–10 page report, package (BOM, CAD, fab/assembly), slides, website link, AI-use log with reflection |

Grading: `docs/prj_rubric.pdf`. Requirements: `docs/prj_description.pdf`.

## 3. Status against the rubric

| Item | State |
|---|---|
| Browser simulator, rotatable 3D, labelled controls with units, reset, experiment default | **Done:** `simulator_web/` |
| Simulated obstacle traversal, h ≥ 10t (t = 185 µm, so h ≥ 1.85 mm) | **Done, with a caveat.** See section 7 |
| Validation under ≥ 3 actuation conditions, with quantitative errors | **Missing.** One condition so far (0.68 rev/s at 38.5 mm). The 6 Dec bench fills this |
| Side-view sheet deformation compared with the simulator | **Missing.** The 6 Dec bench records it (`auto_side.py`) |
| Steered rolling demo | Steering map measured (5 Dec). Curves and the waypoint square **not run yet** (the strip got trapped on the magnet disc) |
| Website with 5 sections (Design, Fabrication, Modeling & simulation, Experiments, Comparison) | **Started:** `ME491Website.html` exists and embeds the simulator. The rest still needs the overview, team names, a photo/video, references, source, design files, contributions and an AI-use statement. AI-generated visuals must be labelled |
| Fabrication + magnetization schematics (generated, not hand-drawn) | Missing |
| Report, BOM, CAD, AI-use log | Missing (the testbed CAD is in `simulator_web/cad/`: `testbed.step`, `testbed.glb`) |

## 4. Tomorrow's bench session (Sat 6 Dec, about 2 h)

The full checklist is `vision/BENCH_2026-12-06.md`. It was written with Owen's paths. **In this repo, read them as:**

| Checklist says | In this repo |
|---|---|
| `~/Desktop/UHM/Spring 2026/ME 481/ME491_vision` | `vision/` (make `vision/.venv` per README "How to run") |
| `~/control/gimbal_control_logged.py` | `control/gimbal_control_logged.py` (it logs to `vision/logs/` unless Owen's folder exists) |
| `~/Documents/Arduino/gimbal_firmware_v2` | `control/arduino/gimbal_firmware_v2/` |
| `~/Documents/Arduino/sketch_nov17a` (old firmware) | `control/arduino/gimbal_firmware.ino` |

**The order, short form:**

0. **Setup.** Plug in the Arduino and power the servos. **Flash firmware v2** (not flashed yet; it adds the `Snnn\n` pitch-speed
   command, which replies `SPEED x.xx`). Check the top-camera calibration in `strip_tracker.py --mode top`: the origin cross should sit on the magnet disc.
   If the camera moved, press C (10 mm on a ruler) and O (origin). Place the strip **about 8 mm from the black disc**, never on it.
1. **Steered rolling:** `auto_curve.py`. It homes the strip, maps steering, rolls two curves, then drives a 5 mm waypoint square. If the strip gets lost, nudge it back and use `--skip-map`.
2. **Three actuation conditions:** `auto_roll.py --pitch-speed 50|75|100 --target 10 --runs 6 --max-excursion 20 --tol 1.0`.
3. **Pitch rev/s at 50 % and 100 %:** run `gimbal_control_logged.py --pitch-speed N --name cal_sNNN` with the Infineon sensor logging on the Windows PC, then run `hall_calibration.py`.
   Without the sensor, skip it, but then mm/turn at the new speeds rests on the servo curve (weaker).
4. **Side view:** move the camera beside the dish, level with its surface, looking along the rolling direction at yaw 0. In `strip_tracker.py --mode side` press C and then G, and quit.
   Then run `auto_side.py --speeds 50,75,100`.
5. **Measurements and photos:**
   - **calipers:** curl outer diameter, width, and the strip's **unrolled length** (most important; the sim assumes L 4.9 mm)
   - the magnet grade
   - a level on the dish along the rolling direction (explains UP vs DOWN)
   - the magnet-top-to-dish distance
   - photos of the rig, gimbal, wiring, the strip next to a ruler, both camera positions
   - phone video of auto_roll / auto_curve for the talk

**Bench rules that bit us before:**
- Run the camera scripts from a **real terminal that has macOS camera permission**. A background shell (e.g. a Claude Bash tool) is denied the camera. Owen ran them in the Claude desktop app's Terminal panel.
- **One program at a time** may hold the camera or the Arduino port. Close `gimbal_control.py` before `auto_*`.
- The Uno **resets every time the serial port opens**, so yaw re-centres to 0 (±135° range) at each script start. That is expected.
- The strip is **pulled to the magnet axis within about 4 mm**. On the black disc it is invisible to the tracker. `auto_curve.py` keeps a keep-out circle.
- If the tracker shows "no lock" after the camera moves, the ROI (key B) is a hard search limit. Clear or redraw it, then click the robot to lock.
- The Infineon export has **no per-sample timestamps** (about 990 Hz inferred), and its header clock is about 75 s off the Mac. `hall_calibration.py` aligns by matching rotation segments to key holds.
  The sensor now sits 23.21 mm from the magnet centre, which no longer clips.

## 5. After the bench: the analysis to do (same day if possible)

New logs land in `vision/logs/`. Copy the ones worth keeping into `data/logs/` (and the videos into `data/videos/experiment/`) before committing.

1. **Speeds (≥ 3 conditions):** for each speed, get mm/s from `autoroll_*_runs.csv`. Divide by rev/s (Hall-measured, or the servo curve) to get mm/turn.
   Compare with `simulator_python/compare_results/speed_predictions.json`. The prediction is 5.0–5.4 mm/turn, < 1 % slip, from 0.3 to 1.2 rev/s, so mm/turn should stay flat with speed.
   Give % error per condition and a plot.
2. **Side view:** `side_*_segments.csv` holds the mean shape per magnet angle (curl, radius, curvature k00..k23). Compare it with the simulator's chain shape at the same magnet angle (run the Python sim at the real setup).
   Report curl angle and radius errors. Also compare the rolling segments at each speed.
3. **Recalibrate geometry from the calipers:** set L (and the curl arc) to the measured values in both simulators and re-run:
   - `node simulator_web/tools/test_engine.mjs` (10 checks; reference values may need updating if the defaults change)
   - `node simulator_web/tools/replay_validate.mjs` (rewrites `data/replay_validation.json`; it takes an extra-params JSON as argv[2])
   - `python simulator_python/compare_real.py`

   A side photo showed a curl of about 280° and 1.66 × 1.77 mm, which suggests L ≈ 3.6 mm. That would make the sim **under-predict by about 12 %** (4.5 mm/turn).
   So the defaults stay at L 4.9 / 340° until calipers say otherwise. Report honestly whichever way it lands.
4. **Steered rolling:** add the new `auto_curve` run to the web twin as a third replay. Add an entry to `RUNS` in `simulator_web/tools/make_replays.py` (it needs ffmpeg and opencv) and a matching option in `app.js` PRESETS.
   Then re-run `replay_validate.mjs`.
5. **Dish tilt:** if the level shows a slope along the rolling direction, it likely explains UP vs DOWN. Measured: UP 4.7, DOWN 5.9 mm/turn in closed loop. In the steering-map replays the sim is +5.9 % on UP and −12.5 % on DOWN.

## 6. Then: website and slides (Sun 7 Dec)

- The website is `ME491Website.html`, served by GitHub Pages at https://jakekt-tkekaj.github.io/Microrobot/ME491Website.html.
- **The simulator is already embedded** (friend's commit `d7f421a`, 5 Dec 22:08). The Simulation section of `ME491Website.html` iframes
  `simulator_web/index.html`, and the accent colour is now #6cbca8. Check it loads at https://jakekt-tkekaj.github.io/Microrobot/simulator_web/
  (static files only; three.js comes from unpkg, so it needs a connection). The site stays `ME491Website.html`: a rename to `index.html` was tried and reverted.
- **The website page is password-protected** (friend's commit `f3c3c0d`, 5 Dec 22:34): `ME491Website.html` is now an
  AES-GCM encrypted blob, so you can't edit its text in place. The plain source and the password are with whoever made
  that commit; ask for them before editing. The previous plain version is in git at `c044587:ME491Website.html`.
  `simulator_web/` is not encrypted and has a `noindex` tag.
- Five sections: Design, Fabrication, Modeling & simulation, Experiments, Comparison.
  - Ready-made figures are in `data/figures/`.
  - The validation table and "Assumptions and limits" text are already written inside `simulator_web/index.html` (reuse them).
- Keep simulated results visibly separate from experimental ones. Videos in `data/videos/synthetic_tests/` are controller tests on a fake strip, **not experiments**. Label them so.
- Slides: 12 minutes. A test plan and presentation outline exist as a Claude Doc on Owen's account (https://claude.ai/artifact/4cFbZRjCwKxg2rfPNfJvAf). It is private to Owen, so ask him to share or export it.
  The same goes for the published simulator artifact (https://claude.ai/artifact/79gdyTG1cXB99fqfcZxwEU). The repo copy is the same thing.

## 7. Key numbers and conventions (don't re-derive these)

- **World frame** = camera/tracker frame, mm. The origin is on the magnet axis, x is right, y is up in the image, and the dish surface is z = 0. Top camera: 0.04736 mm/px, origin pixel (699, 362), 1280×720.
- **Pitch speed:** UP 0.679 rev/s, DOWN 0.717 rev/s at 75 % (Hall-calibrated).
- **Steering:** UP rolling heading = 86° − 1.05 × yaw (deg, camera frame), rms 4°. DOWN is +180°.
  In the web sim the rolling plane is 86 − yaw (`GIMBAL.YAW_OFFSET`). Yaw slews at 45°/s, ±135°.
- **Sign convention:** the Python sim's `omega_rev` is positive clockwise. In the JS engine the same motion is negative. So Python +0.679 = JS −0.679.
- **Sim defaults:** L 4.9 mm, w 1.7 mm, h 185 µm, depth 38.48 mm, Br 1.10 T, curl arc 340°, β 45°, dt 6 µs (agrees with 3 µs to 0.01 %).
- **Sim vs experiment (straight rolling):**
  - Python: 5.26 UP / 4.92 DOWN mm/turn. JS: 5.265 / 4.921.
  - Measured mean 5.31 mm/turn, so the sim is about 4 % low.
  - Br doesn't matter at this depth.
- **Replay validation (24 real moves, nothing fitted to distances):**

  | Data set | Mean distance error | Mean \|error\| | Heading rms | End point |
  |---|---|---|---|---|
  | Steering map | −2.7 % | 10.8 % | 3.9° | 0.63 mm |
  | Closed loop | −0.8 % | 8.5 % | 3.3° | 0.82 mm |

  It is validated only at 38.5 mm depth and 0.68–0.72 rev/s. Say so.
- **Field:** the measured Hall peaks are about 25 % below the Br 1.45 T cube model. Either Br ≈ 1.10 T (now the sim default) or the sensor is about 2.5 mm further than the CAD says.
- **Obstacles (the honest version):**
  - The **curled robot clears steps ≤ 0.8 mm (4.3 t) and is blocked from 1.0 mm** in both simulators.
  - The rubric's 10 t = 1.85 mm step is taller than the curled robot itself (about 1.7 mm).
  - Only a **flat sheet re-magnetised along its length** tumbles over 1.9 mm (10.3 t; up to 3.0 mm). In the web sim this preset is labelled **"Design option, not our robot"**. Present it that way.
  - Details: `simulator_python/README_magnetic_soft_robot_sim.txt` section 9 and `simulator_python/obstacle_output/`.

## 8. Working rules for whoever picks this up

- **This repo belongs to Owen's teammate** (`jakekt-tkekaj/Microrobot` on GitHub). Push to its `main` only. Commit and push when asked, not on your own.
- Keep every file under 100 MB (GitHub's limit). `data/videos/` is already about 190 MB; consider Git LFS before adding much more video.
- Owen's original working folder (`~/Desktop/UHM/Spring 2026/ME 481/ME491_vision/` on his Mac) is the source the repo was copied from. **On a new machine, the repo is the only copy.** Run everything from it.
- Log any AI help as you go (the rubric needs an AI-use log with a reflection). The simulator's "Credits" card already has an AI-assistance note.
- Never present synthetic-strip tests or simulated results as experiments.

## 9. Open questions to ask the team

1. The strip's real unrolled length and curl (calipers). This is the biggest open error source.
2. Is the magnet really N52? The field measures about 25 % low.
3. Does anyone take ME 696 (the refinement requirement)?
4. Is the public GitHub/Pages site OK for hosting the simulator and data?
5. The presentation slot: 8 Dec or 10 Dec?
