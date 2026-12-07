# Bench session, Sun 6 Dec 2026 (Windows bench PC) — EXPERIMENT data

All results here are real rig runs (top USB camera, OpenCV tracker), not simulation.
Built by `bench_windows/extract_20261206.py` from `vision/logs/` and the bench runner logs (`bench_windows/runs/`).

## Conditions (differ from 5 Dec!)
- Dish floor **taped** inside for grip (cold room); a **paper sheet** covers the magnet disc so the strip stays visible
  over the axis (see `SURFACE_NOTES.txt`). Rolling speeds are therefore not directly comparable with the 5 Dec bare-dish data.
- Camera index 0, 1280x720, calibration unchanged from 5 Dec (0.04736 mm/px, origin = magnet axis, checked).
- Firmware: v2 for runs up to 15:53; **v3** (`control/arduino/gimbal_firmware_v3`) from 16:05. `auto_roll.py` turns v3's spin ramp off (`A999`) so roll timing matches v2.
- No Hall sensor: magnet rev/s is not measured; mm/turn needs the side-view magnet phase (C4) or the servo curve.

## C2 — closed-loop roll to ±10 mm, 6 runs per spin command (`speed_conditions.csv`, `figures/speed_vs_spin_command.png`)
| spin cmd | UP mm/s | DOWN mm/s | first shot within ±1 mm | median abs first-shot error |
|---|---|---|---|---|
| 25 % | 1.47 | 1.48 | 6/6 | 0.06 mm |
| 35 % | 2.34 | 2.38 | 4/6 (both fixed by 1 correction) | 0.34 mm |
| 50 % | 3.40 | 3.64 | 6/6 | 0.26 mm |
| 75 % | 3.54 | 3.81 | 6/6 | 0.25 mm |
| 100 % | 3.60 | 3.79 | 6/6 | 0.34 mm |

The rolling speed **saturates above ~50 %** (the continuous servo is near full speed there), so 25 / 35 / 50 % are the
three genuinely different actuation conditions; 75 and 100 % are effectively the same condition as 50 %.

## C1 — steered rolling (`steering_runs.csv`, `figures/steered_rolling_paths.png`)
- Best runs: **022** (home at the magnet centre, closed-loop curves at 50 % spin) and **025** (firmware v3, adaptive spin/yaw):
  5 mm waypoint square, all corners reached within **0.19–0.69 mm**; homing 0.16–0.62 mm.
- Closed-loop curve R (spin + yaw taps together): heading change −67 to −73° for ~85° yaw, turn radius **5.6 mm**,
  circle-fit rms 0.09–0.27 mm. Curve L turned the wrong way / barely (−10 to −48°) in both runs: left turns are weak.
- Run 026 (no on-the-spot turns beyond 3 mm of the centre): yaw while spinning drags the strip **around the magnet axis**
  (orbit) instead of turning it, so point-to-point misses 4–8.5 mm. Team decision: accept that.
- Steering map from all rolls today: UP heading ≈ 133° − 0.96 × yaw (5 Dec: 86° − 1.05 × yaw); same slope, offset ~47° different.

## C4 — side view, run `pose_side_20261206_170700` (`side/`)
- Camera beside the dish looking along the ring axis (open "C" visible); strip ~37 px tall, so the tracker's thinning-based
  curl/curvature is unreliable (stroke ~8 px). Re-analysed with `bench_windows/side_ring_analysis.py`: circle fit to the
  dark ring + angular coverage (curl) + direction of the opening (body rotation). Results in `side/*_ring_segments.csv`.
- Static field steps (magnet +45 deg each, one turn): curl **280–330 deg** (2 of 9 read 360 where the gap blurs shut),
  ring radius (mid-stroke) **0.68–0.83 mm** at **0.0508 mm/px** (ruler stood upright at the strip's position at 17:11,
  mm ticks 19.7 px apart, `side/frame_ruler3.jpg`), i.e. mid-stroke diameter ~1.4–1.65 mm, consistent with the ~1.66 mm
  outer curl seen on 5 Dec.
- The opening turns ~345 deg over one 360 deg magnet turn: the body follows the magnet almost 1:1 (little slip).
- Rolling segments at 25/35/50 %: medians 220–320 deg but IQR 70–100 deg (motion blur) — report medians only.
- The magnet cube is hidden by the base in this view: magnet rev/s still not measured.

## C5 — measurements (team, calipers, 6 Dec 17:37) and photos (`photos/`)
| Quantity | Measured | Simulator default | Note |
|---|---|---|---|
| Strip unrolled length L | **3.31 mm** | 4.9 mm | biggest open error source; the 5 Dec photo estimate was ~3.6 mm |
| Strip width w | **1.40 mm** | 1.7 mm | |
| Strip thickness h | **0.18–0.20 mm** | 0.185 mm | at the limit of the calipers |
| Magnet | **N52 NdFeB cube, 3/4 in (19.05 mm)** | N52 19.05 mm | field still reads ~25 % low (5 Dec Hall data) |
| Side camera height | **3.31 mm** (4.25 − 0.94) | — | camera centre above the dish surface (team-confirmed) |
| Dish tilt | **2.2 deg** along the rolling direction (down toward the camera mounting arm); **0.9 deg** perpendicular | level | g·sin(2.2°) ≈ 0.038 g along the rolling line: candidate cause of the UP/DOWN speed asymmetry |
| Magnet centre → dish surface | **38.48 mm** (repo: `simulator_web/sim_engine.js` depth_mm, CAD_DEPTH 38.4815 in `app.js`, "measured on our rig") | 38.48 mm | ⇒ magnet top face → dish surface = 38.48 − 9.525 = **28.96 mm** (face up, pitch 0); not re-measured with a ruler |

Derived (not measured directly): with L = 3.31 mm and the side-view mid-stroke diameter ~1.47 mm (outer curl ~1.66 mm
minus h), the curl arc is **≈ 256–258 deg**, vs 280–330 deg from the side-view ring coverage and 340 deg in the simulator.
Still open: a ruler check of the ~29 mm magnet-top-to-dish gap would confirm the CAD depth on the built rig (optional).

Photos: `photo1–3` rig with the camera top-down (overhead, servos INJORA 35 kg 360 continuous pitch + DS3245 270 deg yaw),
`photo5, photo7` rig with the camera in the side position (Arduino Uno + breadboard wiring), `photo4, photo6` ruler held in
the magnet's vertical plane above the dish with the curled strip visible.

## Magnet speed (replaces the missing Hall sensor) — `magnet_rev_per_s.csv`, `figures/mm_per_turn_vs_rev_per_s.png`
Phone video (IMG_5580.mov, 18:23, not in the repo — 79 MB) of the cube with blue tape on one face, while
`bench_windows/spin_for_video.py` spun UP for 8 s at each command (`spin_video_timing.csv`). The tape centroid's angle about
the fitted rotation centre was tracked frame by frame (`side/spin_video_tape_angle.csv`), fit rms 5–16 deg.

| spin cmd | magnet rev/s UP | magnet rev/s DOWN | UP mm/turn | DOWN mm/turn |
|---|---|---|---|---|
| 25 % | 0.305 | 0.300 | 4.81 | 4.94 |
| 35 % | 0.482 | 0.488 | 4.85 | 4.88 |
| 50 % | 0.754 | 0.757 | 4.51 | 4.81 |
| 75 % | 0.758 | 0.757 | 4.67 | 5.03 |
| 100 % | 0.762 | 0.756 | 4.72 | 5.02 |

DOWN filmed separately (IMG_5581.mov, 20:09; `bench_windows/spin_video_rate.py` reproduces the UP numbers to 0.001 rev/s).
**The magnet turns at the same speed both ways (within 2 %)**, so the faster DOWN rolling is not a faster DOWN spin:
on the taped dish the strip travels 1–7 % more per turn DOWN than UP.
- The servo saturates at ~0.76 rev/s from 50 % up: **25 / 35 / 50 % are the three distinct actuation conditions** (0.31 / 0.48 / 0.75 rev/s).
- Distance per turn is **flat with speed, ~4.5–4.9 mm**, close to the ring's own circumference (π × 1.47 mm ≈ 4.62 mm): near
  no-slip rolling, consistent with the side view's ~345 deg body rotation per 360 deg magnet turn.
- Caveat: the video was taken ~2 h after the rolls (supply drift possible); 5 Dec Hall gave 0.679 rev/s at 75 %.

## D3 — side-view shape, simulator vs rig (`figures/side_shape_sim_vs_rig.png`, `simulator_python/compare_results/side_shape_20261206.json`)
Same pulse sequence on the measured strip (`simulator_python/side_shape_20261206.py`); the simulated centreline is
rendered at the camera scale with the stroke tuned to the rig's dark area (529 px at rest) and measured with the same
ring-coverage code. 9 held positions (rest + 8 steps):
- **Ring radius:** rig 0.68–0.83 mm (mean 0.741), sim 0.70–0.78 (mean 0.739): mean error 0.0 %, rms 6.3 %.
- **Curl (as the camera measures it):** rig mean 304 deg (7 steps; 2 more read 360 where the gap blurs shut), sim 296 deg:
  mean −9 deg, rms 28 deg. The model's true curl breathes **244–279 deg** with the magnet angle: the camera's blurred stroke
  reads ~30 deg more closed than the real sheet. So the side view's 280–330 deg and the calipers' 257 deg agree.
- **Body rotation:** both follow the magnet: rig 345 deg, sim 434 deg over 8 pulses (each nominally 0.184 s at 0.758 rev/s
  ≈ 50 deg; the servo's spin-up in a short pulse is not measured, so the rig's magnet likely turned less than 400 deg).
  The rig's opening turns the other way in the image because the camera looks from the opposite side (mirrored).

## Follow-up: DOWN magnet speed (20:09)
The DOWN video shows the magnet spins at the same rate both ways (0.300 / 0.488 / 0.757 rev/s vs UP 0.305 / 0.482 / 0.754).
So the DOWN excess (rig 1–7 % more per turn DOWN; simulator, which is nearly symmetric, 9–10 % short on DOWN, 2–9 % on UP)
is **not** a speed difference. On 5 Dec the Hall sensor had read DOWN 5.6 % faster; that day's power supply or servo
may have differed. Remaining candidates: an asymmetry of the strip itself (its magnetisation profile or curl shape is
not mirror-symmetric, and the model's profile is from Hu et al., not measured), or the 2.2 deg tilt acting with
lower friction during the coast (not reproduced in the model).
