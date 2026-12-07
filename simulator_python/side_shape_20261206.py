"""D3: side-view shape, simulator vs the 6 Dec bench (auto_side static field steps).

Rig (data/bench_20261206/side/pose_side_20261206_170700*): magnet stepped by short UP pulses (0.184 s at the 75 %
command = 0.758 rev/s from the phone video, i.e. ~50 deg each), held 1.5 s, 8 steps; the side camera (0.0508 mm/px,
looking along the ring axis) recorded the ring. Shape metrics come from bench_windows/side_ring_analysis.py:
circle fit to the dark ring + angular coverage (curl) + direction of the opening (body rotation).

Simulator: the same pulse sequence on the measured strip (L 3.31, w 1.40, h 190 um, arc 257 deg; depth 38.48 mm,
Br 1.10 T). Its centreline is rendered at the camera's scale with a stroke tuned so the rest-shape dark area matches
the rig (529 px), blurred, thresholded and measured by the SAME coverage code, plus the exact curl/radius from the
model's own nodes. Writes compare_results/side_shape_20261206.json and ../data/bench_20261206/figures/side_shape_sim_vs_rig.png
"""
import csv, json, math, os, sys
import numpy as np, cv2
HERE = os.path.dirname(os.path.abspath(__file__)); REPO = os.path.dirname(HERE)
sys.path.insert(0, HERE)
import magnetic_soft_robot_sim as M

MMPP = 0.050761                     # side camera, mm/px at the strip (frame_ruler3.jpg)
PULSE_S, REV_S, HOLD_S = 0.184, 0.758, 1.5
GEO = dict(L_mm=3.31, w_mm=1.40, h_um=190.0, arc_deg=257.0, depth_mm=38.4815, Br=1.10)


def coverage(P):
    """side_ring_analysis.py's measure on a set of dark-pixel coordinates (x right, y down)."""
    A = np.column_stack([2 * P[:, 0], 2 * P[:, 1], np.ones(len(P))])
    cx, cy, c = np.linalg.lstsq(A, (P ** 2).sum(1), rcond=None)[0]
    R = math.sqrt(max(c + cx * cx + cy * cy, 1e-9))
    d = np.hypot(P[:, 0] - cx, P[:, 1] - cy)
    band = np.abs(d - R) < max(0.45 * R, 3)
    ang = (np.degrees(np.arctan2(-(P[band, 1] - cy), P[band, 0] - cx)) + 360) % 360
    hist = np.bincount((ang // 10).astype(int), minlength=36)
    occ = hist > max(1, 0.15 * hist.mean())
    gap = None
    if not occ.all():
        e = np.concatenate([~occ, ~occ]); best = (0, 0); run = 0
        for j, v in enumerate(e):
            run = run + 1 if v else 0
            if run > best[0]: best = (run, j)
        gap = ((best[1] - best[0] / 2 + 0.5) * 10) % 360
    return occ.sum() * 10.0, R, gap


def render(xz_m, stroke_px, blur=1.2):
    """Centreline (m, x right / z up) -> dark-pixel coordinates as the side camera would threshold them."""
    W = H = 120
    pts = np.column_stack([xz_m[:, 0] * 1e3 / MMPP, -xz_m[:, 1] * 1e3 / MMPP])
    pts += np.array([W / 2, H / 2]) - pts.mean(0)
    img = np.full((H, W), 220, np.uint8)
    cv2.polylines(img, [np.round(pts * 16).astype(np.int32)], False, 25, int(round(stroke_px)), cv2.LINE_AA, shift=4)
    img = cv2.GaussianBlur(img, (0, 0), blur)
    ys, xs = np.nonzero(img.astype(np.float32) / 220 < 0.55)
    return np.column_stack([xs, ys]).astype(float)


def node_metrics(x):
    """Exact curl (angle spanned by the chain about its fitted centre) and radius from the model's nodes."""
    A = np.c_[2 * x, np.ones(len(x))]
    cx, cz, c = np.linalg.lstsq(A, (x ** 2).sum(1), rcond=None)[0]
    R = math.sqrt(c + cx * cx + cz * cz)
    a = np.unwrap(np.arctan2(x[:, 1] - cz, x[:, 0] - cx))
    a0, a1 = a[0], a[-1]
    gap_mid = math.degrees((a0 + a1) / 2 + (math.pi if abs(a1 - a0) < 2 * math.pi else 0)) % 360
    return abs(math.degrees(a1 - a0)), R * 1e3, gap_mid


def main():
    s = M.Sim(omega_rev=0.0, **GEO)
    s.advance(1.0)
    # stroke so that the rest shape's dark area matches the rig's 529 px
    target = 529
    strokes = np.arange(3, 16)
    areas = [len(render(s.x, k)) for k in strokes]
    stroke = float(np.interp(target, areas, strokes))
    seq = []
    def snap(label):
        P = render(s.x, stroke)
        cu, Rpx, gap = coverage(P)
        ncu, nR, ngap = node_metrics(s.x)
        seq.append(dict(segment=label, curl_cov_deg=cu, R_cov_mm=round(Rpx * MMPP, 3), gap_dir_deg=gap,
                        curl_nodes_deg=round(ncu, 1), R_nodes_mm=round(nR, 3), gap_nodes_deg=round(ngap, 1),
                        x_mm=round(float(s.com()[0]) * 1e3, 3)))
    snap("rest (magnet still)")
    for k in range(1, 9):
        s.set_params(omega_rev=REV_S); s.advance(PULSE_S)
        s.set_params(omega_rev=0.0); s.advance(HOLD_S)
        snap(f"step {k}/8: magnet +{45 * k} deg")
    rig = list(csv.DictReader(open(os.path.join(REPO, "data", "bench_20261206", "side", "pose_side_20261206_170700_ring_segments.csv"))))
    rig = {r["segment"]: r for r in rig}
    for r in seq:
        q = rig.get(r["segment"], {})
        r.update(rig_curl_deg=float(q.get("curl_deg_median", "nan")), rig_R_mm=float(q.get("R_mm_median", "nan")),
                 rig_gap_dir_deg=float(q.get("gap_dir_deg_median", "nan")))
    out = dict(stroke_px=round(stroke, 2), mm_per_px=MMPP, pulse_s=PULSE_S, rev_s=REV_S, geometry=GEO, steps=seq)
    os.makedirs(os.path.join(HERE, "compare_results"), exist_ok=True)
    json.dump(out, open(os.path.join(HERE, "compare_results", "side_shape_20261206.json"), "w"), indent=1, default=float)
    for r in seq:
        print(r, flush=True)
    return out


if __name__ == "__main__":
    main()
