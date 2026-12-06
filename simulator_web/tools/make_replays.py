#!/usr/bin/env python3
"""Package logged rig experiments for the browser twin: command/position JSON + time-true cropped video.

  python tools/make_replays.py        (from sim/web; reads ../../logs, writes data/)

Each replay: rows of [t, x_mm, y_mm, found, dir(+1 UP/-1 DOWN/0), yaw_cmd_deg] in the CAMERA frame
(tracker frame: origin = magnet axis, x right, y up in the image, mm). The video is cropped to the
720 x 720 px square centred on the magnet axis (34.1 mm wide at the dish), scaled to 480 px, and
re-timed so that video time = log time t (the logger wrote frames at its own uneven rate).
"""
import csv, json, os, subprocess, sys, tempfile
import cv2

HERE = os.path.dirname(os.path.abspath(__file__))
# Works in both layouts: the Microrobot repo (simulator_web/ next to vision/ and data/logs/) and the
# original working folder (ME491_vision/sim/web, logs and settings.json three levels up).
_UP2, _UP3 = os.path.join(HERE, "..", ".."), os.path.join(HERE, "..", "..", "..")
_LOG_DIRS = [os.path.join(_UP2, "vision", "logs"), os.path.join(_UP2, "data", "logs"), os.path.join(_UP3, "logs")]
LOGS = next((d for d in _LOG_DIRS if os.path.isdir(d)), _LOG_DIRS[-1])
OUT = os.path.join(HERE, "..", "data")
_SET = [os.path.join(_UP2, "vision", "settings.json"), os.path.join(_UP3, "settings.json")]
S = json.load(open(next((f for f in _SET if os.path.isfile(f)), _SET[-1])))["top"]
MMPX, (OX, OY) = S["mm_per_px"], S["origin"]
HALF = 360

RUNS = [
    dict(id="steering_map", csv="autocurve_20261205_174534_frames.csv", video="autocurve_20261205_174534.mp4", t_max=46.0,
         title="Steering map, 5 Dec 2026 17:45 (UP 1.5 s / DOWN back at yaw 0, +30, +60, +90, 0, -30, -60, -90)"),
    dict(id="closed_loop", csv="autoroll_20261205_172459_frames.csv", video="autoroll_20261205_172459.mp4", t_max=1e9,
         title="Closed-loop rolling to +/-10 mm, 5 Dec 2026 17:24 (8 runs, yaw 0)"),
]


def rows_of(run):
    R = list(csv.DictReader(open(os.path.join(LOGS, run["csv"]))))
    out = []
    for r in R:
        t = float(r["t"])
        if t > run["t_max"]:
            break
        if "cmd" in r:
            d, yaw = int(float(r["cmd"] or 0)), 0.0
        else:
            d = 1 if r["U"] == "1" else (-1 if r["D"] == "1" else 0)
            yaw = float(r["yaw_cmd_deg"] or 0)
        f = r["found"] == "1"
        x = float(r["x_mm"]) if f and r["x_mm"] else None
        y = float(r["y_mm"]) if f and r["y_mm"] else None
        out.append([round(t, 4), x, y, int(f), d, yaw])
    return out


def video_of(run, rows, path):
    cap = cv2.VideoCapture(os.path.join(LOGS, run["video"]))
    tmp = tempfile.mkdtemp()
    lst = []
    for k, r in enumerate(rows):
        ok, img = cap.read()
        if not ok:
            break
        y0, x0 = max(0, OY - HALF), max(0, OX - HALF)
        crop = cv2.copyMakeBorder(img, HALF, HALF, HALF, HALF, cv2.BORDER_CONSTANT)[OY:OY + 2 * HALF, OX:OX + 2 * HALF]
        crop = cv2.resize(crop, (480, 480), interpolation=cv2.INTER_AREA)
        fn = os.path.join(tmp, f"f{k:05d}.jpg")
        cv2.imwrite(fn, crop, [cv2.IMWRITE_JPEG_QUALITY, 90])
        dur = (rows[k + 1][0] - r[0]) if k + 1 < len(rows) else 0.1
        lst.append(f"file '{fn}'\nduration {max(dur, 0.005):.4f}\n")
    lst.append(f"file '{fn}'\n")
    open(os.path.join(tmp, "list.txt"), "w").write("".join(lst))
    t0 = rows[0][0]
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-f", "concat", "-safe", "0", "-i", os.path.join(tmp, "list.txt"),
                    "-vf", f"tpad=start_duration={t0:.4f}:start_mode=clone,fps=20,format=yuv420p", "-c:v", "libx264", "-crf", "27",
                    "-preset", "slow", "-movflags", "+faststart", path], check=True)


def main():
    os.makedirs(OUT, exist_ok=True)
    index = []
    for run in RUNS:
        rows = rows_of(run)
        vid = f"replay_{run['id']}.mp4"
        if "--no-video" not in sys.argv:
            video_of(run, rows, os.path.join(OUT, vid))
        meta = dict(id=run["id"], title=run["title"], source_csv=run["csv"], source_video=run["video"],
                    columns=["t_s", "x_mm", "y_mm", "found", "dir", "yaw_cmd_deg"], frame="camera (tracker) frame, origin = magnet axis",
                    video=vid, video_half_width_mm=HALF * MMPX, mm_per_px=MMPX, rows=rows)
        json.dump(meta, open(os.path.join(OUT, f"replay_{run['id']}.json"), "w"), separators=(",", ":"))
        index.append(dict(id=run["id"], title=run["title"], file=f"replay_{run['id']}.json", n=len(rows), t_end=rows[-1][0]))
        print(run["id"], len(rows), "rows", rows[-1][0], "s")
    json.dump(index, open(os.path.join(OUT, "replays.json"), "w"), indent=1)


if __name__ == "__main__":
    main()
