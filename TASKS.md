# TASKS: physical rig → web digital simulator (from HANDOFF.md, 6 Dec 2026)

**Status 6 Dec 19:30 HST:** Phases A–C done (C3 replaced by a phone video of the magnet: rev/s at 25–100 %). Phase D: geometry updated to the calipers (D2), speed comparison done (D1), 5 Dec replays re-run (D5 partly). D6 done (tilt modelled in both simulators: ~0.1 % effect, does not explain the 5 Dec DOWN excess). D3 done (side-view radius 0 % mean / 6 % rms, curl within 9 deg on the camera's measure). D4 done (6 Dec steered run as a third replay: UP -1.3 %, DOWN -16.9 %, heading 13.8 deg rms). D7 done 20:10 HST: live page https://jakekt-tkekaj.github.io/Microrobot/simulator_web/ checked in a browser: measured-strip defaults, tilt inputs, 4 replay/rig presets incl. the 6 Dec replay (video synced, sim within ~0.5-1.2 mm early on), new cards, 3-run validation table, no console errors. Phase D complete; open item: DOWN moves under-predicted (~17-28 %) on both days. Results: `data/bench_20261206/README.md`, `simulator_web/README_web.md`.

Goal: collect the bench data the rubric still needs on the physical rig (Phases A–C), then, as a separate
step, use it to update the digital simulator in `simulator_web/` (Phase D).
Presentation with live demo: **Mon 8 Dec**. Report package: **Mon 15 Dec 23:59 HST**.

Paths are relative to the repo root (`C:\Users\fabla\Downloads\ME491_PM3\Microrobot`).
Commands are for **Windows PowerShell** on the bench PC (Claude runs them there via screen control; its
Linux shell can't see the USB camera or the Arduino). **One program at a time** may hold
the camera or the Arduino port.

---

## Phase A — PC setup (≈20 min, before touching hardware)

- [x] A1. Clone repo (done by Claude).
- [x] A2. Port scripts from macOS to Windows (done by Claude, not yet committed): new `vision/platform_io.py`
      picks the DirectShow camera backend and the Arduino COM port automatically. Override the port with
      `$env:ARDUINO_PORT="COM5"` if it picks the wrong one.
- [x] A3. Install Python 3.12/3.13 (python.org, tick "Add to PATH") and the Arduino IDE 2.x.
- [x] A4. Build the vision venv:
      ```powershell
      cd vision
      py -m venv .venv
      .venv\Scripts\pip install -r requirements.txt pyserial matplotlib pygame
      ```
      (If the pinned `opencv-contrib-python` / `numpy` versions fail to install, drop the `==` pins.)
- [x] A5. Smoke test with no hardware: `.venv\Scripts\python auto_roll.py --sim` → a window opens and the
      synthetic strip rolls. Quit with Q.

## Phase B — Hardware bring-up (≈15 min)

- [x] B1. **Camera index.** `.venv\Scripts\python strip_tracker.py --list` saves one frame per index to
      `vision/camera_probe/`. Laptop webcam is usually 0, so the USB camera is likely **1**. Use
      `--cam N` on every script below if it isn't 0.
- [x] B2. **Flash firmware v2** (adds the `Snnn` pitch-speed command): Arduino IDE → open
      `control/arduino/gimbal_firmware_v2/gimbal_firmware_v2.ino` → Board "Arduino Uno" → Port (the COMx
      that appears when you plug in) → Upload. Close the IDE's Serial Monitor afterwards (it holds the port).
- [x] B3. Power the servos. Quick check: `..\vision\.venv\Scripts\python control\gimbal_control.py`
      (run from repo root) — arrows move yaw/pitch. Note: yaw re-centres every time the port opens (expected).
- [x] B4. **Top-camera calibration:** `.venv\Scripts\python strip_tracker.py --cam N --mode top`.
      The origin cross must sit on the magnet disc. If the camera moved (it did — new PC/desk): press **C**
      and click two ruler marks 10 mm apart **on the dish surface**, then **O** and click the magnet axis.
      Press **N** to clear any old ROI. Saved to `vision/settings.json`.
- [x] B5. Place the strip ≈ **8 mm from the black disc**, never on it.

## Phase C — Bench data collection (≈2 h) — full detail in `vision/BENCH_2026-12-06.md`

- [x] C1. **Steered rolling** (rubric: steered demo): `.venv\Scripts\python auto_curve.py --cam N`
      (add `--skip-map` on a rerun). Phone-video it.
- [x] C2. **Three actuation conditions** (rubric: ≥3 conditions):
      ```powershell
      foreach ($s in 50,75,100) { .venv\Scripts\python auto_roll.py --cam N --pitch-speed $s --target 10 --runs 6 --max-excursion 20 --tol 1.0 }
      ```
- [~] C3. SKIPPED (no Hall sensor). **Pitch rev/s at 50 % and 100 %** (Infineon sensor logging on this PC):
      `..\vision\.venv\Scripts\python control\gimbal_control_logged.py --pitch-speed 50 --name cal_s050` (hold UP ~10 s,
      pause, DOWN ~10 s), same for 100. Then
      `.venv\Scripts\python hall_calibration.py SENSOR.csv logs\input_..._cal_s050.csv --plot logs\hall_cal_s050.png`.
      No sensor → skip (analysis falls back to the servo curve; say so in the report).
- [x] C4. **Side view** (rubric: sheet deformation): move camera beside the dish, level with its surface,
      looking along the rolling direction at yaw 0. `strip_tracker.py --cam N --mode side` → **C** (ruler in
      the rolling plane), **G** (two points on the dish line), check curl/radius readouts, **Q**. Then
      `.venv\Scripts\python auto_side.py --cam N --speeds 50,75,100`.
- [x] C5. **Measurements** (biggest open error source = strip length):
  - [x] calipers: strip **unrolled length L**, width w, curl outer diameter
  - [x] magnet grade / part number (is it really N52?)
  - [x] phone level on the dish along the rolling direction (explains UP 4.7 vs DOWN 5.9 mm/turn)
  - [x] ruler: magnet top face → dish surface (checks 38.48 mm centre depth)
- [x] C6. **Photos/video:** full rig, gimbal close-up, Arduino + wiring, strip next to a ruler, both camera
      positions, phone video of auto_roll and auto_curve.
- [x] C7. Copy keepers from `vision/logs/` → `data/logs/`, videos → `data/videos/experiment/`,
      Infineon CSVs → `data/infineon/`. Watch the 100 MB/file GitHub limit.

## Phase D — Fold the physical data into the digital simulator

- [ ] D1. **Speed validation:** per speed, mm/s from `autoroll_*_runs.csv` ÷ rev/s (C3 or servo curve) =
      mm/turn. Compare with `simulator_python/compare_results/speed_predictions.json` (predicts 5.0–5.4
      mm/turn, flat with speed). Table of % error per condition + one plot → `data/figures/`.
- [ ] D2. **Recalibrate geometry** from C5: set L (and curl arc) to the measured values in
      `simulator_web/sim_engine.js` defaults and the Python sim, then re-run:
      ```powershell
      node simulator_web\tools\test_engine.mjs        # 10 checks; update reference values if defaults changed
      node simulator_web\tools\replay_validate.mjs    # rewrites data\replay_validation.json
      py simulator_python\compare_real.py
      ```
      Keep L 4.9 mm / 340° unless calipers say otherwise; report honestly either way (L ≈ 3.6 mm would mean ~12 % under-prediction).
- [ ] D3. **Side-view comparison:** compare `side_*_segments.csv` (curl, radius, k00..k23 per magnet angle)
      with the Python sim's chain shape at the same angles. Report curl-angle and radius errors; add a figure.
- [ ] D4. **New replay in the web twin:** add the C1 `auto_curve` run to `RUNS` in
      `simulator_web/tools/make_replays.py` (needs ffmpeg + opencv), add a matching option to `PRESETS` in
      `simulator_web/app.js`, re-run `replay_validate.mjs`.
- [ ] D5. **Update the validation table + "Assumptions and limits"** inside `simulator_web/index.html` with
      the 3 conditions, side-view errors and new replay. Keep simulated vs experimental visibly separate.
- [ ] D6. **Dish tilt:** if C5 shows a slope, add it to the limits text as the explanation for UP ≠ DOWN.
- [ ] D7. Local check: `cd simulator_web; py -m http.server 8000` → open http://localhost:8000, try every preset/replay, reset button.

## Out of scope for this session
- Website (`ME491Website.html`): not touched here.
- Physical bench work (Phases A–C) and digital-simulator work (Phase D) are kept separate: finish and commit
  the bench data first, then update `simulator_web/` in its own step.

## Open questions for the team
1. Strip unrolled length / curl (C5). 2. Magnet really N52? (field reads ~25 % low)
3. Anyone in ME 696? 4. Public Pages site OK for sim + data? 5. Presentation slot 8 or 10 Dec?
