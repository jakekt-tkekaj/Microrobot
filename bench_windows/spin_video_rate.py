"""Magnet rev/s from a phone video of the cube (blue tape on one face) while spin_for_video.py runs.
Decoded frames (480 px wide, raw BGR) + pts.txt; finds the taped cube automatically (blue pixels that move),
tracks the tape centroid's angle about the fitted rotation centre, finds the 5 spin bursts from image motion,
and fits rev/s in each (excluding the first/last 0.6 s). Usage: python spin_video_rate.py <dir> <W> <H> [pcts]"""
import sys, numpy as np, cv2
d, W, H = sys.argv[1], int(sys.argv[2]), int(sys.argv[3])
pcts = [int(p) for p in (sys.argv[4] if len(sys.argv) > 4 else "25,35,50,75,100").split(",")]
t = np.array([float(l.split(",")[0]) for l in open(f"{d}/pts.txt")]); N = len(t)
mm = np.memmap(f"{d}/frames.raw", dtype=np.uint8, mode="r", shape=(N, H, W, 3))
def blue(f):
    hsv = cv2.cvtColor(np.ascontiguousarray(f), cv2.COLOR_BGR2HSV)
    return ((hsv[..., 0] > 95) & (hsv[..., 0] < 125) & (hsv[..., 1] > 90) & (hsv[..., 2] > 60))
# ROI: where blue pixels change between frames a second apart (the spinning tape)
acc = np.zeros((H, W), np.float32)
for i in range(0, N - 30, 15):
    acc += blue(mm[i]) ^ blue(mm[i + 30])
ys, xs = np.nonzero(acc > 0.25 * acc.max())
cx0, cy0 = np.median(xs), np.median(ys); half = 85
x0, x1 = int(max(cx0 - half, 0)), int(min(cx0 + half, W)); y0, y1 = int(max(cy0 - half, 0)), int(min(cy0 + half, H))
C = np.full((N, 2), np.nan); mot = np.zeros(N); prev = None
for i in range(N):
    f = np.ascontiguousarray(mm[i, y0:y1, x0:x1])
    b = blue(f).astype(np.uint8)
    n, lab, st, cen = cv2.connectedComponentsWithStats(b)
    if n > 1:
        k = 1 + np.argmax(st[1:, 4])
        if st[k, 4] > 300: C[i] = cen[k]
    g = cv2.cvtColor(f, cv2.COLOR_BGR2GRAY).astype(np.int16)
    mot[i] = 0 if prev is None else np.abs(g - prev).mean(); prev = g
moving = np.convolve(mot, np.ones(31) / 31, "same") > 0.5 * np.percentile(mot, 95)
edges = np.flatnonzero(np.diff(moving.astype(int)))
wins = [(edges[j] + 1, edges[j + 1]) for j in range(0, len(edges) - 1, 2)]
wins = [w for w in wins if t[w[1]] - t[w[0]] > 5][:len(pcts)]
P = np.vstack([C[a:b] for a, b in wins]); P = P[~np.isnan(P[:, 0])]
A = np.column_stack([2 * P[:, 0], 2 * P[:, 1], np.ones(len(P))])
cx, cy, kk = np.linalg.lstsq(A, (P ** 2).sum(1), rcond=None)[0]
ang = np.degrees(np.arctan2(-(C[:, 1] - cy), C[:, 0] - cx))
print(f"ROI x {x0}-{x1} y {y0}-{y1}, centre ({cx:.1f},{cy:.1f}) r {np.sqrt(kk + cx*cx + cy*cy):.1f}")
print("pct,rev_per_s,video_start_s,video_end_s,fit_rms_deg,total_rev")
for (a, b), p in zip(wins, pcts):
    idx = np.arange(a, b + 1); idx = idx[~np.isnan(ang[idx])]
    th = np.degrees(np.unwrap(np.radians(ang[idx]))); tt = t[idx]
    s = (tt > tt[0] + 0.6) & (tt < tt[-1] - 0.6)
    pf = np.polyfit(tt[s], th[s], 1); res = th[s] - np.polyval(pf, tt[s])
    print(f"{p},{pf[0]/360:+.3f},{tt[0]:.2f},{tt[-1]:.2f},{res.std():.1f},{(th[-1]-th[0])/360:+.2f}")
