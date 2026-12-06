#!/usr/bin/env python3
"""
Live OpenCV tracker for the magnetic soft robot (black strip) and its cube magnet on a white background.

One camera, two views (switch with M):
  TOP   x-y centroid (mm), heading, trail; magnet blob seen through the white surface.
  SIDE  x-z centroid (mm) in the ground frame, centerline curvature profile kappa(s), curl angle,
        fitted ring radius and roundness, body rotation from the gap between the strip ends,
        magnet phase from the cube's edges. Columns follow the simulator's x-z plane.

Run:   .venv/bin/python strip_tracker.py --cam 0
       .venv/bin/python strip_tracker.py --list            (save one frame per camera index)
       .venv/bin/python strip_tracker.py --video clip.mp4  (offline, same pipeline)

Keys (also shown with H):
  M  top/side view           C  calibrate: click 2 points --cal-mm apart (per view)
  O  top: click origin       G  side: click 2 points on the ground surface (origin = 1st click)
  B  click 2 corners of ROI  N  clear ROI
  [ ]  robot threshold -/+   { }  magnet threshold -/+
  R  start/stop CSV log      V  toggle raw video saving with the log
  D  display: overlay / mask / clean    T  clear trail    P  snapshot    H  help    Q/Esc  quit
"""
import argparse
import csv
import json
import math
import os
import sys
import time
from collections import deque
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
SETTINGS = HERE / "settings.json"
LOGDIR = HERE / "logs"
N_PROFILE = 24                      # curvature samples logged per frame (matches the sim's 24 segments)

# BGR palette: one colour per quantity, kept sparse for screen recording
C_ROBOT = (0, 170, 255)             # orange
C_MAGNET = (255, 160, 40)           # blue
C_TEXT = (245, 245, 245)
C_DIM = (150, 150, 150)
C_REC = (40, 40, 230)
C_AXIS = (90, 200, 90)

DEFAULT_VIEW = {"mm_per_px": None, "origin": None, "ground": None, "roi": None,
                "t_robot": 0.45, "t_magnet": 0.80}


# ----------------------------------------------------------------------------- settings
def load_settings():
    s = {"top": dict(DEFAULT_VIEW), "side": dict(DEFAULT_VIEW), "mode": "top"}
    if SETTINGS.exists():
        try:
            d = json.loads(SETTINGS.read_text())
            for k in ("top", "side"):
                s[k].update(d.get(k, {}))
            s["mode"] = d.get("mode", "top")
        except (json.JSONDecodeError, OSError):
            print("settings.json unreadable, using defaults")
    return s


def save_settings(s):
    SETTINGS.write_text(json.dumps(s, indent=2))


# ----------------------------------------------------------------------------- segmentation
def flat_field(gray):
    """Divide by the local surface brightness so thresholds are relative to the white surface
    (robust to vignetting, glare patches and exposure drift). Background = median filter on a 1/8
    image with a window ~1/4 of the frame, which ignores dark objects smaller than ~1/8 of the frame."""
    h, w = gray.shape
    small = cv2.resize(gray, (max(w // 8, 8), max(h // 8, 8)), interpolation=cv2.INTER_AREA)
    k = max(3, (min(small.shape) // 4) | 1)
    bg = cv2.medianBlur(small, k)
    bg = cv2.GaussianBlur(bg, (0, 0), k / 4)
    bg = cv2.resize(bg, (w, h), interpolation=cv2.INTER_LINEAR).astype(np.float32)
    return gray.astype(np.float32) / np.maximum(bg, 1.0)


def compactness(mask_bool):
    """Solidity x min/max side of the min-area rectangle: ~0.9-1 for a disc or square face,
    ~0.4 for the strip, low for rims, shadows and streaks."""
    cnts, _ = cv2.findContours(mask_bool.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    c = max(cnts, key=cv2.contourArea)
    a = cv2.contourArea(c)
    hull = cv2.contourArea(cv2.convexHull(c))
    (_, _), (w, h), _ = cv2.minAreaRect(c)
    if a <= 0 or hull <= 0 or max(w, h) <= 0:
        return 0.0
    return (a / hull) * (min(w, h) / max(w, h))


def blobs(mask, min_area):
    n, lab, stats, cent = cv2.connectedComponentsWithStats(mask, connectivity=8)
    out = []
    for i in range(1, n):
        a = stats[i, cv2.CC_STAT_AREA]
        if a >= min_area:
            x, y, w, h = stats[i, :4]
            out.append((a, lab == i, cent[i], (x, y, x + w - 1, y + h - 1)))
    out.sort(key=lambda b: -b[0])
    return out


def segment(frame, view, min_area):
    gray = cv2.GaussianBlur(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), (5, 5), 0)
    ratio = flat_field(gray)
    roi_mask = np.ones(gray.shape, bool)
    if view["roi"]:
        x0, y0, x1, y1 = view["roi"]
        roi_mask[:] = False
        roi_mask[y0:y1, x0:x1] = True
    k3 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
    robot = ((ratio < view["t_robot"]) & roi_mask).astype(np.uint8)
    robot = cv2.morphologyEx(cv2.morphologyEx(robot, cv2.MORPH_OPEN, k3), cv2.MORPH_CLOSE, k3)
    dark = ((ratio < view["t_magnet"]) & roi_mask).astype(np.uint8)
    dark = cv2.morphologyEx(cv2.morphologyEx(dark, cv2.MORPH_OPEN, k3, iterations=2), cv2.MORPH_CLOSE, k3,
                            iterations=2)
    return robot, dark


# ----------------------------------------------------------------------------- frames
class Frame:
    """Pixel <-> world (mm). TOP: x right, y up, origin clicked. SIDE: x along the ground line,
    z up from it, origin at the ground's first click. Without calibration units are px."""

    def __init__(self, view, mode, shape):
        h, w = shape[:2]
        self.s = view["mm_per_px"] or 1.0
        self.cal = view["mm_per_px"] is not None
        self.unit = "mm" if self.cal else "px"
        if mode == "side" and view["ground"]:
            (ax, ay), (bx, by) = view["ground"]
            self.o = np.array([ax, ay], float)
            ex = np.array([bx - ax, by - ay], float)
            ex /= np.linalg.norm(ex) + 1e-12
            if ex[0] < 0:
                ex = -ex
        else:
            self.o = np.array(view["origin"] if view["origin"] else (w / 2, h / 2), float)
            ex = np.array([1.0, 0.0])
        self.ex = ex
        self.ey = np.array([ex[1], -ex[0]])        # image "up", perpendicular to ex

    def to_world(self, pts):
        d = np.atleast_2d(pts).astype(float) - self.o
        return np.column_stack([d @ self.ex, d @ self.ey]) * self.s

    def to_px(self, pts):
        p = np.atleast_2d(pts).astype(float) / self.s
        return self.o + np.outer(p[:, 0], self.ex) + np.outer(p[:, 1], self.ey)


# ----------------------------------------------------------------------------- centerline + curvature
def order_skeleton(sk):
    """Longest geodesic path through a thinned blob (diameter by two BFS passes). A closed loop is
    cut at one pixel first. Returns (N,2) pixel coords (x, y) and whether the strip had two ends."""
    ys, xs = np.nonzero(sk)
    if len(xs) < 5:
        return None, False
    idx = {(x, y): i for i, (x, y) in enumerate(zip(xs, ys))}
    nbr = [[] for _ in xs]
    for i, (x, y) in enumerate(zip(xs, ys)):
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                if (dx or dy) and (x + dx, y + dy) in idx:
                    nbr[i].append(idx[(x + dx, y + dy)])
    deg = np.array([len(n) for n in nbr])
    ends = np.nonzero(deg == 1)[0]
    open_strip = len(ends) >= 2
    removed = -1
    if len(ends) == 0:                       # closed ring: cut at the lowest pixel (contact side)
        removed = int(np.argmax(ys))
        for j in nbr[removed]:
            nbr[j] = [k for k in nbr[j] if k != removed]
        nbr[removed] = []

    def bfs(src):
        dist = np.full(len(xs), -1)
        prev = np.full(len(xs), -1)
        dist[src] = 0
        q = deque([src])
        while q:
            u = q.popleft()
            for v in nbr[u]:
                if dist[v] < 0:
                    dist[v] = dist[u] + 1
                    prev[v] = u
                    q.append(v)
        return dist, prev

    start = int(ends[0]) if len(ends) else int(nbr[removed][0] if nbr[removed] else (0 if removed else 1))
    if removed >= 0:
        start = next((i for i in range(len(xs)) if i != removed and nbr[i]), 0)
    d0, _ = bfs(start)
    a = int(np.argmax(d0))
    d1, prev = bfs(a)
    b = int(np.argmax(d1))
    path = [b]
    while path[-1] != a and prev[path[-1]] >= 0:
        path.append(int(prev[path[-1]]))
    pts = np.column_stack([xs[path], ys[path]]).astype(float)
    return pts, open_strip


def smooth_resample(pts_w, step, sigma_pts=3.0):
    """Arc-length resample a world-frame polyline at `step` and Gaussian-smooth it."""
    seg = np.linalg.norm(np.diff(pts_w, axis=0), axis=1)
    s = np.concatenate([[0], np.cumsum(seg)])
    if s[-1] < 4 * step:
        return None, None
    n = int(s[-1] / step) + 1
    si = np.linspace(0, s[-1], n)
    x = np.interp(si, s, pts_w[:, 0])
    z = np.interp(si, s, pts_w[:, 1])
    k = int(3 * sigma_pts)
    g = np.exp(-0.5 * (np.arange(-k, k + 1) / sigma_pts) ** 2)
    g /= g.sum()

    def sm(v):
        vp = np.concatenate([2 * v[0] - v[k:0:-1], v, 2 * v[-1] - v[-2:-k - 2:-1]])   # odd reflection keeps ends straight
        return np.convolve(vp, g, mode="valid")

    return np.column_stack([sm(x), sm(z)]), si


def curvature(c):
    dx, dz = np.gradient(c[:, 0]), np.gradient(c[:, 1])
    ddx, ddz = np.gradient(dx), np.gradient(dz)
    return (dx * ddz - dz * ddx) / np.maximum((dx * dx + dz * dz) ** 1.5, 1e-12)


def fit_circle(p):
    """Algebraic (Kasa) circle fit. Returns centre, radius, rms radial deviation / R."""
    A = np.column_stack([2 * p[:, 0], 2 * p[:, 1], np.ones(len(p))])
    b = (p ** 2).sum(1)
    sol, *_ = np.linalg.lstsq(A, b, rcond=None)
    c = sol[:2]
    R = math.sqrt(max(sol[2] + c @ c, 1e-12))
    r = np.linalg.norm(p - c, axis=1)
    return c, R, float(np.sqrt(np.mean((r - R) ** 2)) / R)


def side_shape(mask, fr):
    sk = cv2.ximgproc.thinning(mask * 255, thinningType=cv2.ximgproc.THINNING_GUOHALL)
    pts_px, open_strip = order_skeleton(sk > 0)
    if pts_px is None:
        return None
    pts_w = fr.to_world(pts_px)
    if pts_w[0, 0] > pts_w[-1, 0]:          # s = 0 at the left (-x) end, consistent between frames
        pts_w = pts_w[::-1]
    step = fr.s                              # one pixel in world units
    # pass 1 removes the 8-connected pixel staircase; pass 2 re-parameterises by the smoothed arc length
    sig = max(2.5, len(pts_w) / 50)
    c, _ = smooth_resample(pts_w, step, sigma_pts=sig)
    if c is None:
        return None
    c, s = smooth_resample(c, step, sigma_pts=1.0)
    if c is None:
        return None
    kap = curvature(c)
    L = s[-1]
    centre, R, rad_rms = fit_circle(c)
    tang = np.unwrap(np.arctan2(np.gradient(c[:, 1]), np.gradient(c[:, 0])))
    # total turning angle (+ = CCW in x-z). The last ~2 sigma at each end is biased by smoothing and
    # thinning, so take the mean turning rate between those margins and scale it to the full length.
    m = min(int(2 * sig) + 1, len(c) // 4)
    curl = float((tang[-1 - m] - tang[m]) * L / max(s[-1 - m] - s[m], 1e-12))
    # body rotation: direction from the ring centre to the midpoint of the gap between the ends
    gap = 0.5 * (c[0] + c[-1]) - centre
    gap_ang = math.atan2(gap[1], gap[0]) if open_strip else float("nan")
    prof = np.interp(np.linspace(0, L, N_PROFILE), s, kap)
    return dict(c=c, s=s, kap=kap, L=L, R=R, centre=centre, rad_rms=rad_rms, curl=curl,
                gap_ang=gap_ang, profile=prof, open=open_strip)


# ----------------------------------------------------------------------------- per-frame measurement
def blob_pose(mask_bool):
    m = cv2.moments(mask_bool.astype(np.uint8), binaryImage=True)
    if m["m00"] == 0:
        return None
    cx, cy = m["m10"] / m["m00"], m["m01"] / m["m00"]
    ang = 0.5 * math.atan2(2 * m["mu11"], m["mu20"] - m["mu02"])     # principal axis, image frame
    return np.array([cx, cy]), ang, m["m00"]


class Tracker:
    def __init__(self, min_area):
        self.min_area = min_area
        self.mag_phase = None          # unwrapped magnet angle (deg), from cube edges (mod 90)
        self.body_rot = None           # unwrapped body rotation from the gap direction (deg)
        self.lock = None               # last robot centroid (px) when locked
        self._cand = None              # auto-lock candidate and its streak length
        self._cand_n = 0
        self.lock_area = None
        self.lost_frames = 0

    # ---- robot lock: click the robot once; afterwards follow the nearest similar blob frame to frame
    def lock_at(self, pt, robot_m):
        """Lock onto the robot-mask blob under (or nearest to) a click. Returns True on success."""
        bl = blobs(robot_m, self.min_area)
        if not bl:
            return False
        p = np.array(pt, float)

        def dist(b):
            return 0.0 if b[1][int(p[1]), int(p[0])] else float(np.linalg.norm(b[2] - p))

        b = min(bl, key=dist)
        if dist(b) > 40:
            return False
        self.lock = b[2].copy()
        self.lock_area = float(b[0])
        self.lost_frames = 0
        return True

    def _auto_lock(self, b):
        """Lock automatically once the same blob has been picked for 5 frames in a row, so one-frame
        distractors (specks, glare, the magnet) cannot steal the detection afterwards."""
        if self._cand is not None and np.linalg.norm(b[2] - self._cand) < 0.5 * math.sqrt(b[0]) + 3:
            self._cand_n += 1
        else:
            self._cand_n = 1
        self._cand = b[2].copy()
        if self._cand_n >= 5:
            self.lock = b[2].copy()
            self.lock_area = float(b[0])
            self.lost_frames = 0
            self._cand_n = 0

    def unlock(self):
        self._cand, self._cand_n = None, 0
        self.lock = None
        self.lock_area = None
        self.lost_frames = 0

    @staticmethod
    def _shape(b):
        """(solidity, min/max side of the min-area rectangle) of a blob, computed on its bbox crop."""
        x0, y0, x1, y1 = b[3]
        cnts, _ = cv2.findContours(b[1][y0:y1 + 1, x0:x1 + 1].astype(np.uint8), cv2.RETR_EXTERNAL,
                                   cv2.CHAIN_APPROX_SIMPLE)
        c = max(cnts, key=cv2.contourArea)
        a, hull = cv2.contourArea(c), cv2.contourArea(cv2.convexHull(c))
        (_, _), (w, h), _ = cv2.minAreaRect(c)
        if a <= 0 or hull <= 0 or max(w, h) <= 0:
            return 0.0, 0.0
        return a / hull, min(w, h) / max(w, h)

    @staticmethod
    def _elongation(b):
        x0, y0, x1, y1 = b[3]
        cnts, _ = cv2.findContours(b[1][y0:y1 + 1, x0:x1 + 1].astype(np.uint8), cv2.RETR_EXTERNAL,
                                   cv2.CHAIN_APPROX_SIMPLE)
        (_, _), (w, h), _ = cv2.minAreaRect(max(cnts, key=cv2.contourArea))
        return max(w, h) / max(min(w, h), 1.0)

    def _pick_robot(self, rb, mode):
        if not rb:
            if self.lock is not None:
                self.lost_frames += 1
            return None
        if self.lock is not None:
            # nearest blob of similar size; the search radius grows while the lock is lost
            r_max = (6 + 2 * min(self.lost_frames, 30)) * math.sqrt(self.lock_area) + 30
            best, best_cost = None, float("inf")
            for b in rb[:30]:
                ratio = b[0] / self.lock_area
                if not 0.3 < ratio < 3.0:
                    continue
                d = float(np.linalg.norm(b[2] - self.lock))
                if d > r_max:
                    continue
                cost = d / math.sqrt(self.lock_area) + 2.0 * abs(math.log(ratio))
                if cost < best_cost:
                    best, best_cost = b, cost
            if best is None:
                self.lost_frames += 1
                return None
            self.lock = best[2].copy()
            self.lock_area = 0.8 * self.lock_area + 0.2 * best[0]   # follow slow shape/scale changes
            self.lost_frames = 0
            return best
        # no lock, top view: the robot is a solid dark blob (rims, streaks and shadows are not solid).
        # The magnet disc seen from above is also solid and dark, so when there are two or more
        # candidates the largest compact one is taken to be the magnet and dropped.
        if mode == "top":
            H, W = rb[0][1].shape
            good = []
            for b in rb[:12]:
                x0, y0, x1, y1 = b[3]
                if x0 == 0 or y0 == 0 or x1 == W - 1 or y1 == H - 1:
                    continue
                sol, q = self._shape(b)
                if sol >= 0.75:
                    good.append((b, q))
            good.sort(key=lambda g: -g[0][0])
            # drop the disc only if another candidate is a real object (>= 15% of its area), not a speck
            if len(good) >= 2 and good[0][1] > 0.6 and good[1][0][0] >= 0.15 * good[0][0][0]:
                good = good[1:]
            if not good:
                return None
            pick = good[0][0]
            self._auto_lock(pick)
            return pick
        self._auto_lock(rb[0])
        return rb[0]

    def reset_unwrap(self):
        self.mag_phase = None
        self.body_rot = None

    @staticmethod
    def _unwrap(prev, new, period):
        if prev is None or not math.isfinite(new):
            return new if math.isfinite(new) else prev
        d = (new - prev + period / 2) % period - period / 2
        return prev + d

    def measure(self, frame, view, mode):
        robot_m, dark_m = segment(frame, view, self.min_area)
        fr = Frame(view, mode, frame.shape)
        out = {"robot_m": robot_m, "dark_m": dark_m, "fr": fr, "robot": None, "magnet": None, "shape": None}

        H, W = robot_m.shape
        max_area = 0.08 * H * W                     # a blob this big is background, never the robot
        rb = [b for b in blobs(robot_m, self.min_area) if b[0] < max_area]
        db = [b for b in blobs(dark_m, self.min_area * 4) if b[0] < max_area]
        if mode == "side" and view["ground"]:
            above = [b for b in rb if fr.to_world(b[2])[0, 1] > -3 * fr.s]
            below = [b for b in db if fr.to_world(b[2])[0, 1] < 0]
            rb, db = above, below
        robot = self._pick_robot(rb, mode)
        out["lost"] = self.lock is not None and robot is None
        out["locked"] = self.lock is not None
        out["lock_px"] = None if self.lock is None else self.lock.copy()
        if robot is not None:
            # magnet candidates: darker-than-white blobs that are not the robot
            db = [b for b in rb + db if not (b[1] & robot[1]).sum() > 0.2 * min(b[0], robot[0])]
        # the magnet is a compact disc/square: rank by area x compactness, drop blobs on the frame edge
        cand = []
        for b in db[:16]:
            x0, y0, x1, y1 = b[3]
            if x0 == 0 or y0 == 0 or x1 == W - 1 or y1 == H - 1:
                continue
            q = compactness(b[1])
            if q > 0.6:
                cand.append((b[0] * q * q, id(b), b))
        magnet = max(cand)[2] if cand else None

        if robot is not None:
            c, ang, area = blob_pose(robot[1])
            w = fr.to_world(c)[0]
            # heading in world frame (principal axis, mod 180)
            d = np.array([math.cos(ang), math.sin(ang)])
            hd = math.degrees(math.atan2(d @ fr.ey, d @ fr.ex))
            hd = (hd + 90) % 180 - 90
            out["robot"] = dict(px=c, w=w, heading=hd, area=area * fr.s ** 2, mask=robot[1])
            if mode == "side":
                sh = side_shape(robot[1].astype(np.uint8), fr)
                out["shape"] = sh
                if sh and sh["open"]:
                    self.body_rot = self._unwrap(self.body_rot, math.degrees(sh["gap_ang"]), 360.0)
        if magnet is not None:
            c, _, area = blob_pose(magnet[1])
            cnts, _ = cv2.findContours(magnet[1].astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
            cnt = max(cnts, key=cv2.contourArea)
            rect = cv2.minAreaRect(cnt)
            if mode == "side":
                # cube edge angle in the ground frame, mod 90, unwrapped -> magnet phase
                bx = cv2.boxPoints(rect)
                e = bx[1] - bx[0]
                a = math.degrees(math.atan2(e @ fr.ey, e @ fr.ex)) % 90.0
                self.mag_phase = self._unwrap(self.mag_phase, a, 90.0)
            out["magnet"] = dict(px=c, w=fr.to_world(c)[0], area=area * fr.s ** 2, cnt=cnt, rect=rect)
        return out


# ----------------------------------------------------------------------------- drawing
def put(img, txt, org, scale=0.5, col=C_TEXT, th=1):
    """Text on a dimmed backing box, readable on the white surface without outline ghosting."""
    (tw, tht), base = cv2.getTextSize(txt, cv2.FONT_HERSHEY_SIMPLEX, scale, th)
    x, y = org
    x0, y0 = max(x - 4, 0), max(y - tht - 4, 0)
    x1, y1 = min(x + tw + 4, img.shape[1]), min(y + base + 2, img.shape[0])
    if x1 > x0 and y1 > y0:
        img[y0:y1, x0:x1] = (img[y0:y1, x0:x1] * 0.3).astype(np.uint8)
    cv2.putText(img, txt, org, cv2.FONT_HERSHEY_SIMPLEX, scale, col, th, cv2.LINE_AA)


def colour_for_kappa(k, kmax):
    t = float(np.clip(0.5 + 0.5 * k / kmax, 0, 1))
    return tuple(int(v) for v in cv2.applyColorMap(np.uint8([[t * 255]]), cv2.COLORMAP_TURBO)[0, 0])


def draw_axes(img, fr, mode):
    L = 60 * fr.s                               # ~60 px long in either unit
    o = fr.to_px([0, 0])[0]
    px = fr.to_px([L, 0])[0]
    py = fr.to_px([0, L])[0]
    cv2.arrowedLine(img, tuple(map(int, o)), tuple(map(int, px)), C_AXIS, 1, cv2.LINE_AA, tipLength=0.12)
    cv2.arrowedLine(img, tuple(map(int, o)), tuple(map(int, py)), C_AXIS, 1, cv2.LINE_AA, tipLength=0.12)
    put(img, "x", tuple(map(int, px + [4, 4])), 0.4, C_AXIS)
    put(img, "z" if mode == "side" else "y", tuple(map(int, py + [4, -4])), 0.4, C_AXIS)
    if mode == "side" and fr.cal:
        h, w = img.shape[:2]
        a = fr.to_px([-4000, 0])[0]
        b = fr.to_px([4000, 0])[0]
        cv2.line(img, tuple(map(int, a)), tuple(map(int, b)), (110, 110, 110), 1, cv2.LINE_AA)


def draw_profile_inset(img, sh, unit):
    """kappa(s) plot, bottom-right, 230x110 px."""
    h, w = img.shape[:2]
    W, H = 230, 110
    x0, y0 = w - W - 12, h - H - 12
    roi = img[y0:y0 + H, x0:x0 + W]
    roi[:] = (roi * 0.35).astype(np.uint8)
    s, k = sh["s"], sh["kap"]
    kmax = max(1e-9, float(np.percentile(np.abs(k), 98)) * 1.15)
    xs = x0 + 8 + (s / s[-1]) * (W - 16)
    ys = y0 + H / 2 - (k / kmax) * (H / 2 - 18)
    cv2.line(img, (x0 + 8, y0 + H // 2), (x0 + W - 8, y0 + H // 2), (90, 90, 90), 1)
    cv2.polylines(img, [np.column_stack([xs, ys]).astype(np.int32)], False, C_ROBOT, 1, cv2.LINE_AA)
    put(img, f"kappa(s)  +/-{kmax:.2g} 1/{unit}", (x0 + 6, y0 + 13), 0.38, C_DIM)
    put(img, f"s: 0 .. {s[-1]:.1f} {unit}", (x0 + 6, y0 + H - 5), 0.38, C_DIM)


def render(frame, res, mode, disp, trail, rec, help_on, view, msg, fps):
    img = frame.copy()
    fr = res["fr"]
    u = fr.unit
    if disp == 1:                                  # mask view
        m = np.zeros_like(img)
        m[res["dark_m"] > 0] = (90, 60, 20)
        m[res["robot_m"] > 0] = (255, 255, 255)
        img = m
    clean = disp == 2

    if view["roi"]:
        x0, y0, x1, y1 = view["roi"]
        cv2.rectangle(img, (x0, y0), (x1, y1), (80, 220, 255), 1)
    if res.get("lost") and res.get("lock_px") is not None:
        cv2.drawMarker(img, tuple(map(int, res["lock_px"])), (80, 220, 255), cv2.MARKER_SQUARE, 30, 1, cv2.LINE_AA)
    if not clean:
        draw_axes(img, fr, mode)

    mg = res["magnet"]
    if mg is not None:
        cv2.drawContours(img, [mg["cnt"]], -1, C_MAGNET, 1, cv2.LINE_AA)
        c = tuple(map(int, mg["px"]))
        cv2.drawMarker(img, c, C_MAGNET, cv2.MARKER_CROSS, 12, 1, cv2.LINE_AA)

    rb = res["robot"]
    if rb is not None:
        if len(trail) > 1:
            cv2.polylines(img, [np.array(trail, np.int32)], False, (0, 110, 170), 1, cv2.LINE_AA)
        cnts, _ = cv2.findContours(rb["mask"].astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        sh = res["shape"]
        if mode == "side" and sh is not None:
            pts = fr.to_px(sh["c"]).astype(np.int32)
            kmax = max(1e-9, float(np.percentile(np.abs(sh["kap"]), 98)))
            for i in range(len(pts) - 1):
                cv2.line(img, tuple(pts[i]), tuple(pts[i + 1]), colour_for_kappa(sh["kap"][i], kmax), 2, cv2.LINE_AA)
            cv2.circle(img, tuple(pts[0]), 3, (255, 255, 255), -1, cv2.LINE_AA)        # s = 0
            if not clean:
                cc = fr.to_px(sh["centre"])[0]
                cv2.circle(img, tuple(map(int, cc)), int(round(sh["R"] / fr.s)), (120, 120, 120), 1, cv2.LINE_AA)
        else:
            cv2.drawContours(img, cnts, -1, C_ROBOT, 1, cv2.LINE_AA)
        c = tuple(map(int, rb["px"]))
        cv2.circle(img, c, 3, C_ROBOT, -1, cv2.LINE_AA)
        x, y = rb["w"]
        r_o = math.hypot(x, y)
        o_px = tuple(map(int, fr.to_px([0, 0])[0]))
        # dashed line origin -> robot with the distance at its midpoint
        dvec = np.array(c, float) - o_px
        nseg = max(int(np.linalg.norm(dvec) / 8), 1)
        for i in range(0, nseg, 2):
            p0 = np.array(o_px) + dvec * i / nseg
            p1 = np.array(o_px) + dvec * min(i + 1, nseg) / nseg
            cv2.line(img, tuple(map(int, p0)), tuple(map(int, p1)), C_AXIS, 1, cv2.LINE_AA)
        mid = tuple(map(int, np.array(o_px) + dvec / 2 + [6, 14]))
        put(img, f"{r_o:.1f} {u}", mid, 0.45, C_AXIS)
        lab = f"({x:.1f}, {y:.1f}) {u}"
        put(img, lab, (c[0] + 10, c[1] - 10), 0.5, C_ROBOT)

    # top-left HUD: one line per quantity
    lines = []
    if rb is not None:
        x, y = rb["w"]
        lines.append(f"robot  x {x:7.2f}  {'z' if mode == 'side' else 'y'} {y:7.2f} {u}   axis {rb['heading']:6.1f} deg")
        lines.append(f"dist   {math.hypot(x, y):7.2f} {u} from origin   bearing {math.degrees(math.atan2(y, x)):6.1f} deg"
                     + (f"   to magnet {np.linalg.norm(rb['w'] - mg['w']):6.2f} {u}" if mg is not None else ""))
        sh = res["shape"]
        if mode == "side" and sh is not None:
            lines.append(f"shape  L {sh['L']:.2f} {u}  curl {math.degrees(sh['curl']):6.1f} deg  "
                         f"R {sh['R']:.2f} {u}  rad_rms {100 * sh['rad_rms']:.1f}%")
    else:
        lines.append("robot  LOST - searching near last position (click robot to re-lock)" if res.get("lost")
                     else "robot  not found - click on the robot to lock")
    if mg is not None:
        x, y = mg["w"]
        s = f"magnet x {x:7.2f}  {'z' if mode == 'side' else 'y'} {y:7.2f} {u}"
        lines.append(s)
    if not clean:
        hdr = f"{mode.upper()} view   {fps:4.1f} fps   " + \
              (f"{fr.s * 1000:.1f} um/px" if fr.cal else "UNCALIBRATED (C)") + \
              ("   LOCKED" if res.get("locked") else "   auto") + ("   ROI on (N clears)" if view["roi"] else "")
        put(img, hdr, (12, 22), 0.5, C_DIM)
    for i, t in enumerate(lines):
        put(img, t, (12, 46 + 20 * i), 0.5, C_TEXT)
    if mode == "side" and res["shape"] is not None:
        draw_profile_inset(img, res["shape"], u)
    if rec:
        h, w = img.shape[:2]
        cv2.circle(img, (w - 22, 20), 7, C_REC, -1, cv2.LINE_AA)
        put(img, "REC", (w - 62, 25), 0.5, C_REC)
    if msg:
        h = img.shape[0]
        put(img, msg, (12, h - 14), 0.55, (80, 220, 255))
    if help_on:
        help_lines = ["click robot = lock on   U unlock",
                      "M top/side   C calibrate (2 clicks)   O origin (top)   G ground (side, 2 clicks)",
                      "B ROI (2 clicks)   N clear ROI   [ ] robot thr   { } magnet thr",
                      f"R log CSV   V raw video   D display   T clear trail   P snapshot   H help   Q quit",
                      f"thresholds: robot {view['t_robot']:.2f}  magnet {view['t_magnet']:.2f}  (x white level)"]
        y = img.shape[0] - 14 - 20 * len(help_lines) - (22 if msg else 0)
        for i, t in enumerate(help_lines):
            put(img, t, (12, y + 20 * i), 0.45, C_DIM)
    return img


# ----------------------------------------------------------------------------- logging
class Logger:
    def __init__(self):
        self.f = None
        self.w = None
        self.vw = None
        self.t0 = None
        self.path = None

    def start(self, mode, save_video, frame_shape, fps):
        LOGDIR.mkdir(exist_ok=True)
        stamp = time.strftime("%Y%m%d_%H%M%S")
        self.path = LOGDIR / f"pose_{mode}_{stamp}.csv"
        self.f = open(self.path, "w", newline="")
        self.w = csv.writer(self.f)
        hdr = ["t", "wall_time", "frame", "mode", "unit", "found",
               "x", "y_or_z", "axis_deg", "area", "magnet_found", "magnet_x", "magnet_y_or_z", "magnet_phase_deg",
               "L", "curl_deg", "R", "rad_rms", "body_rot_deg"] + [f"k{i:02d}" for i in range(N_PROFILE)] + \
              ["dist", "bearing_deg", "dist_to_magnet"]
        self.w.writerow(hdr)
        self.t0 = None
        if save_video:
            h, w = frame_shape[:2]
            vp = self.path.with_suffix(".mp4")
            self.vw = cv2.VideoWriter(str(vp), cv2.VideoWriter_fourcc(*"mp4v"), max(fps, 1.0), (w, h))
        return self.path

    def write(self, t, n, mode, res, tracker, frame):
        if self.t0 is None:
            self.t0 = t
        rb, mg, sh = res["robot"], res["magnet"], res["shape"]
        nan = ""
        row = [f"{t - self.t0:.4f}", f"{time.time():.4f}", n, mode, res["fr"].unit, int(rb is not None)]
        row += [f"{rb['w'][0]:.4f}", f"{rb['w'][1]:.4f}", f"{rb['heading']:.2f}", f"{rb['area']:.4f}"] if rb else [nan] * 4
        row += [int(mg is not None)]
        row += [f"{mg['w'][0]:.4f}", f"{mg['w'][1]:.4f}"] if mg else [nan] * 2
        row += [f"{tracker.mag_phase:.2f}" if (mode == "side" and tracker.mag_phase is not None and mg) else nan]
        if sh is not None:
            row += [f"{sh['L']:.4f}", f"{math.degrees(sh['curl']):.2f}", f"{sh['R']:.4f}", f"{sh['rad_rms']:.4f}",
                    f"{tracker.body_rot:.2f}" if tracker.body_rot is not None and sh["open"] else nan]
            row += [f"{k:.5f}" for k in sh["profile"]]
        else:
            row += [nan] * (5 + N_PROFILE)
        if rb:
            x, y = rb["w"]
            row += [f"{math.hypot(x, y):.4f}", f"{math.degrees(math.atan2(y, x)):.2f}",
                    f"{np.linalg.norm(rb['w'] - mg['w']):.4f}" if mg else nan]
        else:
            row += [nan] * 3
        self.w.writerow(row)
        if self.vw is not None:
            self.vw.write(frame)

    def stop(self):
        if self.f:
            self.f.close()
        if self.vw is not None:
            self.vw.release()
        p = self.path
        self.f = self.w = self.vw = None
        return p

    @property
    def on(self):
        return self.f is not None


# ----------------------------------------------------------------------------- capture
def open_source(args, fatal=True):
    if args.video:
        cap = cv2.VideoCapture(args.video)
    else:
        backend = cv2.CAP_AVFOUNDATION if sys.platform == "darwin" else cv2.CAP_ANY
        cap = cv2.VideoCapture(args.cam, backend)
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
        cap.set(cv2.CAP_PROP_FPS, args.fps)
    if not cap.isOpened() and fatal:
        sys.exit("Could not open the camera. On macOS allow camera access for the app that runs this script "
                 "(System Settings > Privacy & Security > Camera), then run again. Try --list to find the index.")
    return cap


def list_cameras(n=5):
    out = HERE / "camera_probe"
    out.mkdir(exist_ok=True)
    for i in range(n):
        cap = cv2.VideoCapture(i, cv2.CAP_AVFOUNDATION if sys.platform == "darwin" else cv2.CAP_ANY)
        if not cap.isOpened():
            print(f"[{i}] not available")
            continue
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
        fr = None
        for _ in range(20):
            ok, f = cap.read()
            if ok:
                fr = f
        if fr is not None:
            p = out / f"cam{i}.jpg"
            cv2.imwrite(str(p), fr)
            print(f"[{i}] {fr.shape[1]}x{fr.shape[0]}  -> {p}")
        else:
            print(f"[{i}] opened, no frame")
        cap.release()


# ----------------------------------------------------------------------------- main loop
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--cam", type=int, default=0, help="camera index (see --list)")
    ap.add_argument("--video", help="process a video file instead of the camera")
    ap.add_argument("--list", action="store_true", help="save one frame from each camera index and exit")
    ap.add_argument("--width", type=int, default=1280)
    ap.add_argument("--height", type=int, default=720)
    ap.add_argument("--fps", type=float, default=30)
    ap.add_argument("--cal-mm", type=float, default=10.0,
                    help="distance between the two calibration clicks, mm (default 10 = 1 cm on a ruler on the surface)")
    ap.add_argument("--min-area", type=int, default=25, help="smallest robot blob, px")
    ap.add_argument("--mode", choices=["top", "side"], help="start in this view")
    ap.add_argument("--trail", type=int, default=400, help="trail length, frames")
    ap.add_argument("--frames", type=int, default=0,
                    help="smoke test: run N frames, save logs/selftest.png and a CSV, then exit")
    args = ap.parse_args()

    if args.list:
        list_cameras()
        return

    S = load_settings()
    mode = args.mode or S["mode"]
    cap = open_source(args)
    tracker = Tracker(args.min_area)
    logger = Logger()
    trail = deque(maxlen=args.trail)
    win = "strip tracker"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO)
    clicks = {"need": 0, "pts": [], "what": None}
    disp, help_on, save_video = 0, True, False
    msg, msg_until = "", 0.0
    n = 0
    t_prev, fps = time.perf_counter(), 0.0
    paused = False
    last = None

    lock_click = []

    def on_mouse(ev, x, y, *_):
        if ev == cv2.EVENT_LBUTTONDOWN:
            if clicks["need"]:
                clicks["pts"].append((x, y))
            else:
                lock_click.append((x, y))          # plain click = lock onto the robot there

    cv2.setMouseCallback(win, on_mouse)

    def say(t, dur=3.0):
        nonlocal msg, msg_until
        msg, msg_until = t, time.perf_counter() + dur

    def ask(what, k, text):
        clicks.update(need=k, pts=[], what=what)
        say(text, 1e9)

    if args.frames:
        logger.start(mode + "_selftest", False, (args.height, args.width), args.fps)
    fails, last_sig, same_since, res, img = 0, None, time.perf_counter(), None, None
    while True:
        if args.frames and n >= args.frames:
            LOGDIR.mkdir(exist_ok=True)
            cv2.imwrite(str(LOGDIR / "selftest.png"), img)
            print(f"selftest: {n} frames, {fps:.1f} fps, robot found in last frame: {res['robot'] is not None}")
            break
        if not paused or last is None:
            ok, frame = cap.read()
            now = time.perf_counter()
            stale = False
            if ok and not args.video:
                # a moved/re-plugged USB camera can keep returning the last buffer: detect frozen frames
                sig = frame[::16, ::16].tobytes()
                if sig != last_sig:
                    last_sig, same_since = sig, now
                stale = now - same_since > 2.0
            if not ok or stale:
                if args.video:
                    break
                fails += 1
                blank = np.zeros((args.height, args.width, 3), np.uint8) if last is None else (last * 0.3).astype(np.uint8)
                put(blank, "NO CAMERA SIGNAL - reconnecting..." if not ok else "CAMERA FROZEN - reconnecting...",
                    (30, 60), 0.8, (80, 220, 255), 2)
                cv2.imshow(win, blank)
                if (cv2.waitKey(30) & 0xFF) in (27, ord("q"), ord("Q")):
                    break
                if fails % 30 == 0 or stale:
                    cap.release()
                    cap = open_source(args, fatal=False)
                    same_since = time.perf_counter()
                    print("camera reconnect attempt", fails)
                continue
            fails = 0
            last = frame
            t = time.perf_counter() if not args.video else cap.get(cv2.CAP_PROP_POS_MSEC) / 1000.0
            n += 1
        frame = last
        view = S[mode]
        res = tracker.measure(frame, view, mode)
        if res["robot"] is not None:
            trail.append(tuple(map(int, res["robot"]["px"])))
        if logger.on and not paused:
            logger.write(t, n, mode, res, tracker, frame)

        now = time.perf_counter()
        fps = 0.9 * fps + 0.1 / max(now - t_prev, 1e-3) if fps else 1 / max(now - t_prev, 1e-3)
        t_prev = now
        if msg and now > msg_until:
            msg = ""

        if lock_click:
            pt = lock_click.pop()
            lock_click.clear()
            if tracker.lock_at(pt, res["robot_m"]):
                trail.clear()
                say("locked on robot (U to unlock)")
            else:
                say("no dark blob under the click: click on the robot itself")

        # completed click sequences
        if clicks["need"] and len(clicks["pts"]) >= clicks["need"]:
            p = clicks["pts"]
            w = clicks["what"]
            if w == "cal":
                d = math.dist(p[0], p[1])
                if d > 3:
                    view["mm_per_px"] = args.cal_mm / d
                    say(f"{mode}: {view['mm_per_px'] * 1000:.1f} um/px ({d:.1f} px = {args.cal_mm} mm)")
            elif w == "origin":
                view["origin"] = list(p[0])
                say(f"{mode}: origin set")
            elif w == "ground":
                view["ground"] = [list(p[0]), list(p[1])]
                say("side: ground line set, origin at first click")
            elif w == "roi":
                (x0, y0), (x1, y1) = p
                view["roi"] = [min(x0, x1), min(y0, y1), max(x0, x1), max(y0, y1)]
                say("ROI set")
            clicks.update(need=0, pts=[], what=None)
            save_settings(S)
            trail.clear()
            tracker.reset_unwrap()

        img = render(frame, res, mode, disp, trail, logger.on, help_on, view, msg, fps)
        for q in clicks["pts"]:
            cv2.drawMarker(img, q, (80, 220, 255), cv2.MARKER_TILTED_CROSS, 12, 1, cv2.LINE_AA)
        cv2.imshow(win, img)
        key = cv2.waitKey(1) & 0xFF
        if key == 255:
            continue
        ch = chr(key)
        if key in (27,) or ch in "qQ":
            break
        elif ch in "mM":
            if logger.on:
                say("stop logging (R) before switching view")
            else:
                mode = "side" if mode == "top" else "top"
                tracker.unlock()
                S["mode"] = mode
                save_settings(S)
                trail.clear()
                tracker.reset_unwrap()
                say(f"{mode.upper()} view")
        elif ch in "cC":
            ask("cal", 2, f"calibrate: click two points {args.cal_mm} mm apart")
        elif ch in "oO":
            ask("origin", 1, "click the origin")
        elif ch in "gG":
            if mode != "side":
                say("ground line is for the side view (M)")
            else:
                ask("ground", 2, "click two points on the ground surface, left then right")
        elif ch in "bB":
            ask("roi", 2, "click two corners of the region of interest")
        elif ch in "nN":
            view["roi"] = None
            save_settings(S)
            say("ROI cleared")
        elif ch == "[":
            view["t_robot"] = round(max(0.05, view["t_robot"] - 0.02), 2)
            save_settings(S)
            say(f"robot threshold {view['t_robot']:.2f}")
        elif ch == "]":
            view["t_robot"] = round(min(view["t_magnet"] - 0.02, view["t_robot"] + 0.02), 2)
            save_settings(S)
            say(f"robot threshold {view['t_robot']:.2f}")
        elif ch == "{":
            view["t_magnet"] = round(max(view["t_robot"] + 0.02, view["t_magnet"] - 0.02), 2)
            save_settings(S)
            say(f"magnet threshold {view['t_magnet']:.2f}")
        elif ch == "}":
            view["t_magnet"] = round(min(0.98, view["t_magnet"] + 0.02), 2)
            save_settings(S)
            say(f"magnet threshold {view['t_magnet']:.2f}")
        elif ch in "rR":
            if logger.on:
                p = logger.stop()
                say(f"saved {p.name}")
                print("saved", p)
            else:
                p = logger.start(mode, save_video, frame.shape, args.fps)
                tracker.reset_unwrap()
                say(f"logging -> {p.name}")
        elif ch in "vV":
            save_video = not save_video
            say(f"raw video with log: {'on' if save_video else 'off'} (applies at next R)")
        elif ch in "dD":
            disp = (disp + 1) % 3
            say(["overlay", "mask", "clean"][disp])
        elif ch in "tT":
            trail.clear()
        elif ch in "uU":
            tracker.unlock()
            say("unlocked: auto-detect")
        elif ch in "hH":
            help_on = not help_on
        elif ch in "pP":
            LOGDIR.mkdir(exist_ok=True)
            p = LOGDIR / f"snap_{mode}_{time.strftime('%Y%m%d_%H%M%S')}.png"
            cv2.imwrite(str(p), img)
            say(f"saved {p.name}")
        elif ch == " ":
            paused = not paused

    if logger.on:
        print("saved", logger.stop())
    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
