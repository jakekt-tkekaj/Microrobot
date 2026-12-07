"""Offline side-view ring analysis for small images (strip ~40 px): instead of thinning to a centreline,
fit a circle to the dark ring pixels and measure the fraction of the circle they cover.
  curl_deg  = angular coverage x 360 (36 bins of 10 deg; a bin counts if it holds ring pixels near radius R)
  R_px/R_mm = least-squares circle radius through the ring's mid-stroke (inner+outer edge average)
  gap_dir   = direction of the opening (deg, image frame, 0 = +x, 90 = up) -> body rotation
Usage: python side_ring_analysis.py vision/logs/pose_side_<stamp>  [mm_per_px]
Writes <stem>_ring.csv (per frame) and <stem>_ring_segments.csv (per auto_side segment)."""
import csv, json, math, os, sys
import cv2, numpy as np

stem = sys.argv[1]
HERE = os.path.dirname(os.path.abspath(__file__))
view = json.load(open(os.path.join(HERE, "..", "vision", "settings.json")))["side"]
mmpp = float(sys.argv[2]) if len(sys.argv) > 2 else view["mm_per_px"]
x0, y0, x1, y1 = view["roi"]
rows = list(csv.DictReader(open(stem + ".csv")))
cap = cv2.VideoCapture(stem + ".mp4")
out = []
for i, r in enumerate(rows):
    ok, img = cap.read()
    if not ok:
        break
    g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY).astype(np.float32)
    bg = cv2.medianBlur(g.astype(np.uint8), 51).astype(np.float32) + 1
    dark = ((g / bg) < 0.55).astype(np.uint8)
    roi = np.zeros_like(dark); roi[y0:y1, x0:x1] = 1; dark &= roi
    n, lab, st, cen = cv2.connectedComponentsWithStats(dark, 8)
    rec = dict(t=r["t"], wall_time=r["wall_time"], found=0, cx_mm="", cz_mm="", R_mm="", curl_deg="", gap_dir_deg="")
    if n > 1:
        k = 1 + int(np.argmax(st[1:, cv2.CC_STAT_AREA]))
        if 40 < st[k, cv2.CC_STAT_AREA] < 5000:
            ys, xs = np.nonzero(lab == k)
            P = np.column_stack([xs, ys]).astype(float)
            A = np.column_stack([2 * P[:, 0], 2 * P[:, 1], np.ones(len(P))])
            b = (P ** 2).sum(1)
            cx, cy, c = np.linalg.lstsq(A, b, rcond=None)[0]
            R = math.sqrt(max(c + cx * cx + cy * cy, 1e-9))
            d = np.hypot(P[:, 0] - cx, P[:, 1] - cy)
            band = np.abs(d - R) < max(0.45 * R, 3)
            ang = (np.degrees(np.arctan2(-(P[band, 1] - cy), P[band, 0] - cx)) + 360) % 360
            hist = np.bincount((ang // 10).astype(int), minlength=36)
            occ = hist > max(1, 0.15 * hist.mean())
            curl = occ.sum() * 10.0
            # opening direction: centre of the longest run of empty bins (circular)
            gap = None
            if not occ.all():
                e = np.concatenate([~occ, ~occ]); best = (0, 0); run = 0
                for j, v in enumerate(e):
                    run = run + 1 if v else 0
                    if run > best[0]: best = (run, j)
                gap = ((best[1] - best[0] / 2 + 0.5) * 10) % 360
            gy = y1  # ground row
            rec.update(found=1, cx_mm=round((cx - view["ground"][0][0]) * mmpp, 3), cz_mm=round((gy - cy) * mmpp, 3),
                       R_mm=round(R * mmpp, 4), curl_deg=curl, gap_dir_deg="" if gap is None else round(gap, 1))
    out.append(rec)
with open(stem + "_ring.csv", "w", newline="") as fh:
    w = csv.DictWriter(fh, list(out[0].keys())); w.writeheader(); w.writerows(out)

segs = list(csv.DictReader(open(stem + "_segments.csv")))
res = []
for s in segs:
    t0, t1 = float(s["t_start"]), float(s["t_end"])
    F = [o for o in out if o["found"] and t0 <= float(o["wall_time"]) <= t1]
    cu = [o["curl_deg"] for o in F]; Rr = [o["R_mm"] for o in F]
    gd = [float(o["gap_dir_deg"]) for o in F if o["gap_dir_deg"] != ""]
    res.append(dict(segment=s["segment"], speed_pct=s["speed_pct"], n=len(F),
                    curl_deg_median=round(float(np.median(cu)), 1) if cu else "",
                    curl_deg_iqr=round(float(np.subtract(*np.percentile(cu, [75, 25]))), 1) if cu else "",
                    R_mm_median=round(float(np.median(Rr)), 3) if Rr else "",
                    gap_dir_deg_median=round(float(np.median(gd)), 1) if gd else ""))
with open(stem + "_ring_segments.csv", "w", newline="") as fh:
    w = csv.DictWriter(fh, list(res[0].keys())); w.writeheader(); w.writerows(res)
for r in res:
    print(r)
