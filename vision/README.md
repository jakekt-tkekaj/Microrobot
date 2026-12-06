# ME 491 strip tracker

A live OpenCV tracker for the magnetic soft robot (the black strip) and the magnet, seen on a white surface by one USB camera. It logs the pose to CSV so you can compare it with `magnetic_soft_robot_sim.py`.

## Run

```bash
cd "ME491_vision"
.venv/bin/python strip_tracker.py --cam 0
```

- **Camera index.** The USB 2.0 camera is index 0 on this Mac. Index 1 is the FaceTime camera and index 2 is the iPhone (Continuity). `--list` saves one frame from each index to `camera_probe/`.
- **Camera permission.** Run it from the Terminal panel or Terminal.app. Those already have camera access. The background shell does not.
- **Frame rate.** At 1280x720 the camera gives about 15 fps, because USB 2.0 limits it. At `--width 640 --height 480` it gives about 30 fps. Use 720p for the side-view shape and 480p when you care about timing.
- **Offline.** `--video clip.mp4` runs the same pipeline on a recording.

## Keys

| Key | Action |
|---|---|
| click | Lock onto the robot under the cursor. The tracker then follows the nearest blob of similar size, and shows LOST with the last position if it loses it. U unlocks. |
| M | Switch between the top and side view (each view keeps its own calibration) |
| C | Calibrate: click two points `--cal-mm` apart (default 10 mm, 1 cm on a ruler laid **on the surface**) |
| O | Top view: click the origin (for example, over the magnet axis) |
| G | Side view: click two points on the ground surface, left then right. The origin is the first click, x runs along the line and z points up from it. This also corrects camera roll. |
| B / N | Click two corners to set a region of interest, or clear it. The ROI is a hard limit: nothing outside it is searched, so clear it (N) after moving the camera. |
| [ ] / { } | Adjust the robot or magnet threshold, as a fraction of the local white level (defaults 0.45 and 0.80) |
| R | Start or stop CSV logging to `logs/pose_<view>_<time>.csv` |
| V | Also save raw video with the next log, for offline reprocessing |
| D | Switch the display: overlay, mask, or clean (no axes or help, for screen recording) |
| T / P / H / Space / Q | Clear the trail, save a snapshot, toggle help, pause, quit |

Settings are saved to `settings.json`: calibration, origin, ground line, ROI and thresholds for each view.

## What it measures

**Segmentation.** The image is divided by a median-filtered background, so the thresholds are relative to the local white level. This makes them robust to vignetting, glare patches and exposure drift.
- **Robot:** the largest blob darker than `t_robot`.
- **Magnet:** the most compact blob darker than `t_magnet`, ranked by area × solidity × circularity, ignoring blobs that touch the frame edge.

**Top view:**
- Robot centroid (x, y), principal-axis angle and area.
- Magnet centroid.

**Side view:**
- Robot centroid (x, z) in the ground frame.
- Centerline from thinning and the longest skeleton path. It is smoothed twice, then curvature κ(s) is computed along it. s = 0 is the −x end, and κ > 0 means CCW in x-z.
- Total curl angle, visible length L, circle-fit R, and `rad_rms` (rms radial deviation / R, the simulator's roundness metric).
- `body_rot_deg`: the unwrapped direction from the ring centre to the gap between the strip ends, which gives body rotation.
- `magnet_phase_deg`: the unwrapped cube-edge angle. It comes from a square silhouette, so it is only valid mod 90°.
- On screen: the centerline coloured by κ, the fitted circle, and a κ(s) plot in the bottom right.

**Synthetic checks** (340° arc, 5 px stroke, noise):
- R within 1.5%
- L within 2%
- curl within ±3%
- body rotation and magnet phase exact to 0.5°

The per-frame κ(s) noise is 20–40% of the mean, so average it over frames before you compare profiles.

## CSV → simulator mapping

| Tracker column | Simulator column (`save_csv`, SI units) |
|---|---|
| `x` (mm), `y_or_z` (mm) | `x`, `z` (m), ×1000 |
| `body_rot_deg` | `theta` (rad). Same sense, CCW in x-z. Compare increments, not absolute values. |
| `rad_rms` | `rad_rms` |
| `magnet_x` | `magx` |
| `magnet_phase_deg` | `alpha` (mod 90° from the cube's silhouette, so unwrap from a known start) |
| `t` | `t`. Align the two on magnet phase, not on wall-clock time. |

The last three columns are `dist`, `bearing_deg` and `dist_to_magnet`. `dist` is the robot's distance from the origin you set with O or G, `bearing_deg` is its angle from +x, and `dist_to_magnet` is the distance from the robot to the magnet centroid. On screen, a dashed line runs from the origin to the robot with the distance on it.

`k00..k23` holds κ(s) at 24 evenly spaced points along the strip, matching the simulator's 24 segments.

## Approach notes

- **One camera means two separate experiments.** Top and side are recorded sequentially, not simultaneously. Treat them as separate trials with identical inputs (depth, rev/s, start pose), and compare statistics such as mm per turn, slip and shape. Don't fuse them frame by frame.
- **The side view is the primary comparison.** The simulator is planar x-z, so the side view measures everything it predicts: x(t), body rotation, the curvature profile and contact height. The top view only checks the planar assumption: lateral y drift, heading wander, and whether the strip twists.
- **Sync through the magnet, not the clock.** In the side view, the cube's edge angle gives the magnet phase. Put the experiment and the simulator on the same α(t) axis, so motor start lag and frame-rate jitter drop out. If you can see the cube in side view, mark one face so the phase is unambiguous over a full turn, not just mod 90°.
- **Calibrate in the robot's plane.** The magnet is below the surface. In the top view its mm coordinates carry a perspective scale error proportional to depth over camera height. Use the robot's plane for all calibration. The lens also shows visible barrel distortion near the dish edge, so keep the working area near the image centre, or add a checkerboard undistortion step if you need sub-mm accuracy across the field.
- **Glare is the main failure mode** in the top view: the dish reflects the ceiling lights. Use a diffuse light, or a polarizer, or tilt the camera a few degrees. Set an ROI (B) to exclude the dish rim.
- **Resolution budget.** For the side view, frame tightly on the strip and ground. The curvature of a ring only a few tens of px across is noisy. Aim for at least 15 px across the curl diameter.
- **Check the strip size against the simulator.** If the dark disc in the first frame is the 3/4 in magnet, the strip is about 20 mm long. The simulator's default L is 3.7 mm (Hu et al.). Set L, w and h in the simulator to the strip you actually built before comparing.

## Recording the gimbal input

`~/control/gimbal_control_logged.py` works like `gimbal_control.py`, and also writes `logs/input_<time>.csv`:
- key states
- yaw integrated at 45°/s
- pitch, integrated if you pass `--pitch-rate`
- anything the Arduino prints back

Both logs are stamped with `time.time()` on this Mac, so `merge_runs.py` joins them with no other sync. With no arguments it uses the newest pose and input logs.

```bash
python ~/control/gimbal_control_logged.py --pitch-rate <deg/s>
```

```bash
.venv/bin/python merge_runs.py
```

## Robustness

- **Unplugged or stuck camera.** If the camera stops sending frames or repeats the same frame for 2 s, the window shows a warning and the tracker reconnects to the camera.
- **Robot detection.** Blobs larger than 8% of the frame are never taken as the robot.
- **No lock.** Without a lock, the top view takes the most elongated dark blob as the strip, because the magnet is round or square.

## Added 2026-12-06
- `auto_curve.py`: hands-off steering run with the top camera. It does a steering map (rolling heading vs yaw), curves (UP + RIGHT/LEFT), and a waypoint square, using closed-loop point-to-point navigation.
  - It keeps a keep-out circle round the magnet axis: within about 4 mm the strip is pulled onto the dark disc and lost.
  - The steering model is `steer_model.json`, refit after every straight roll. Measured: heading = 86° − 1.05 × yaw.
  - Yaw 0 = servo centre at each start (the firmware re-centres the 270° yaw servo when the port opens).
- `auto_side.py`: side-view recorder. It logs the static shape at 8 magnet angles (45° steps), then rolls UP and DOWN at each `--speeds` value. Output: `logs/pose_side_*.csv`, `_segments.csv`, `.mp4`.
- `--pitch-speed N` (percent of full servo speed) on `auto_roll.py` and `~/control/gimbal_control_logged.py`. It needs `~/Documents/Arduino/gimbal_firmware_v2` (adds the `Snnn\n` speed command). 75 % = the speed of every 12/05 calibration. Each speed keeps its own `roll_model_sNNN.json`.
- `snap.py`: grabs one frame and saves `logs/snap.jpg` (a quick look at the rig).
- `BENCH_2026-12-06.md`: the bench checklist.
