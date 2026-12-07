"""Collect the 6 Dec 2026 bench data into data/bench_20261206/ (tables, figures, copies of the logs).
Run from anywhere: python bench_windows/extract_20261206.py   (numpy + matplotlib)"""
import csv, glob, json, os, re, shutil, statistics as stt
import numpy as np
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__)); REPO = os.path.dirname(HERE)
LOGS = os.path.join(REPO, "vision", "logs"); RUNS = os.path.join(HERE, "runs")
OUT = os.path.join(REPO, "data", "bench_20261206"); os.makedirs(os.path.join(OUT, "logs"), exist_ok=True)
FIG = os.path.join(OUT, "figures"); os.makedirs(FIG, exist_ok=True)

STEER_NOTES = {   # runner job -> what changed (see bench_windows/runs/*.log)
 "005_autocurve": "first try; strip far from home (-17,-3); default home (-1,8)",
 "011_autocurve": "home (-9,0); open-loop yaw holds, 1.2 s probes; steering map refit with slipping data",
 "013_autocurve": "restart from the axis with the refit (bad) steering model: homing diverged",
 "014_autocurve": "steering model reset to 5 Dec; 2.0 s probes; dish taped",
 "015_autocurve_taps": "yaw in 5 deg taps (0.15 s pause)",
 "016_autocurve_centered": "taps + yaw re-centred after homing",
 "017_autocurve_reverse": "taps + return by reversing the spin (no yaw)",
 "021_curves_closedloop": "closed-loop curves: spin + yaw taps together, 50 % spin",
 "022_curves_center": "home at the magnet centre, no keep-out ring, frame-edge limit, 90 deg over 3.6 s",
 "025_adaptive": "firmware v3 (ramped spin, settable yaw rate); adaptive spin 40 % base / 20 % min, adaptive yaw rate",
 "026_together": "no on-the-spot turns beyond 3 mm of centre: point-to-point by spin + yaw together (orbits the axis)",
}

def runner_map(pattern, key):
    m = {}
    for f in sorted(glob.glob(os.path.join(RUNS, pattern))):
        job = os.path.basename(f)[:-4]
        txt = open(f, errors="replace").read()
        s = re.search(key, txt)
        if s:
            m[job] = s.group(1)
    return m

# ---------------------------------------------------------------- C2: closed-loop rolls per spin speed
speed_rows = []
for job, stamp in runner_map("*roll_s*.log", r"autoroll_(\d{8}_\d{6}(?:_s\d{3})?)_runs\.csv").items():
    pct = int(re.search(r"_s(\d{3})", job).group(1))
    f = os.path.join(LOGS, f"autoroll_{stamp}_runs.csv")
    rows = list(csv.DictReader(open(f)))
    if len(rows) < 3:
        continue
    last = rows[-1]
    fe = [abs(float(r["first_shot_err_mm"])) for r in rows]
    speed_rows.append(dict(job=job, stamp=stamp, spin_pct=pct, runs=len(rows),
                           success=sum(int(r["success"]) for r in rows),
                           first_shot_within_1mm=sum(e <= 1.0 for e in fe),
                           median_abs_first_err_mm=round(stt.median(fe), 3), max_abs_first_err_mm=round(max(fe), 3),
                           up_mm_per_s=float(last["k_up"]), down_mm_per_s=float(last["k_down"])))
    for ext in ("_runs.csv", "_frames.csv"):
        shutil.copy2(os.path.join(LOGS, f"autoroll_{stamp}{ext}"), os.path.join(OUT, "logs"))
speed_rows.sort(key=lambda r: r["spin_pct"])
with open(os.path.join(OUT, "speed_conditions.csv"), "w", newline="") as fh:
    w = csv.DictWriter(fh, list(speed_rows[0].keys())); w.writeheader(); w.writerows(speed_rows)
for f in glob.glob(os.path.join(REPO, "vision", "roll_model_s*_d1206.json")):
    shutil.copy2(f, os.path.join(OUT, "logs"))

fig, ax = plt.subplots(figsize=(6, 4))
x = [r["spin_pct"] for r in speed_rows]
ax.plot(x, [r["up_mm_per_s"] for r in speed_rows], "o-", label="UP")
ax.plot(x, [r["down_mm_per_s"] for r in speed_rows], "s-", label="DOWN")
ax.set_xlabel("pitch servo command (% of full)"); ax.set_ylabel("rolling speed (mm/s)")
ax.set_title("Closed-loop rolling speed vs spin command (6 Dec, experiment)"); ax.set_ylim(bottom=0); ax.grid(alpha=.3); ax.legend()
fig.tight_layout(); fig.savefig(os.path.join(FIG, "speed_vs_spin_command.png"), dpi=150)

# ---------------------------------------------------------------- C1: steering runs
steer_rows = []
for job, stamp in runner_map("*.log", r"autocurve_(\d{8}_\d{6})_frames\.csv").items():
    sj = os.path.join(LOGS, f"autocurve_{stamp}_summary.json")
    rec = dict(job=job, stamp=stamp, note=STEER_NOTES.get(job, ""), aborted="", home_errs_mm="", square_errs_mm="",
               curve_R="", curve_L="")
    if os.path.exists(sj):
        d = json.load(open(sj)); s = d.get("summary", d)
        rec["aborted"] = s.get("aborted") or ""
        nav = s.get("nav", [])
        rec["home_errs_mm"] = " ".join(str(n["final_err_mm"]) for n in nav if n["label"] == "home")
        rec["square_errs_mm"] = " ".join(str(n["final_err_mm"]) for n in nav if n["label"].startswith("square"))
        for c in s.get("curves", []):
            rec["curve_" + c["side"]] = (f"heading {c.get('heading_change_deg')} deg for yaw {c.get('yaw_change_deg')}; "
                                        f"R {c.get('turn_radius_mm')} mm, fit rms {c.get('circle_rms_mm')} mm")
        for ext in ("_summary.json", "_plot.png"):
            shutil.copy2(os.path.join(LOGS, f"autocurve_{stamp}{ext}"), os.path.join(OUT, "logs"))
    shutil.copy2(os.path.join(LOGS, f"autocurve_{stamp}_frames.csv"), os.path.join(OUT, "logs"))
    steer_rows.append(rec)
with open(os.path.join(OUT, "steering_runs.csv"), "w", newline="") as fh:
    w = csv.DictWriter(fh, list(steer_rows[0].keys())); w.writeheader(); w.writerows(steer_rows)

# best steering runs: paths of the closed-loop curves + square
fig, axs = plt.subplots(1, 2, figsize=(11, 5))
for ax, (job, title) in zip(axs, [("022_curves_center", "run 022: 50 % spin"), ("025_adaptive", "run 025: firmware v3, adaptive")]):
    stamp = dict((r["job"], r["stamp"]) for r in steer_rows).get(job)
    if not stamp:
        continue
    rows = list(csv.DictReader(open(os.path.join(LOGS, f"autocurve_{stamp}_frames.csv"))))
    seg = {}
    for r in rows:
        if not r["x_mm"]:
            continue
        ph = r["phase"]
        k = ("curve R" if ph.startswith("curve R:") and "reverse" not in ph else
             "curve L" if ph.startswith("curve L:") and "reverse" not in ph else
             "square" if ph.startswith("square") else "other")
        seg.setdefault(k, []).append((float(r["x_mm"]), float(r["y_mm"])))
    for k, col in (("other", "#bbb"), ("square", "#2a9d8f"), ("curve R", "#d62828"), ("curve L", "#1d4e89")):
        if k in seg:
            P = np.array(seg[k]); ax.plot(P[:, 0], P[:, 1], ".", ms=2, color=col, label=k if k != "other" else "homing / returns")
    h = 2.5
    ax.plot([h, -h, -h, h, h], [h, h, -h, -h, h], "x--", color="#2a9d8f", lw=0.8, label="square waypoints")
    ax.plot(0, 0, "k+", ms=12, label="magnet axis")
    ax.set_aspect("equal"); ax.set_title(title); ax.set_xlabel("x (mm)"); ax.set_ylabel("y (mm)"); ax.grid(alpha=.3); ax.legend(fontsize=7)
fig.suptitle("Steered rolling, top camera (6 Dec 2026, experiment)"); fig.tight_layout()
fig.savefig(os.path.join(FIG, "steered_rolling_paths.png"), dpi=150)

for f in ("SURFACE_NOTES.txt",):
    if os.path.exists(os.path.join(LOGS, f)):
        shutil.copy2(os.path.join(LOGS, f), OUT)
print(json.dumps(speed_rows, indent=1)); print(len(steer_rows), "steering runs"); print("OUT", OUT)
