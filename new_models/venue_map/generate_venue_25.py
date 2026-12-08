#!/usr/bin/env python3
"""Digitize the venue diagram and generate Gazebo world + comparison images."""
from __future__ import annotations

import json
import math
from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from skimage.morphology import skeletonize
from skimage.measure import label, regionprops

ROOT = Path(__file__).resolve().parent
SRC = ROOT / "source.png"
DEBUG = ROOT / "debug"
DEBUG.mkdir(exist_ok=True)
# Prefer Noto CJK on Linux guests; fall back for Mac regenerate hosts.
_FONT_CANDIDATES = (
    "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
    "/System/Library/Fonts/PingFang.ttc",
    "/Library/Fonts/Arial Unicode.ttf",
)
FONT_PATH = next((p for p in _FONT_CANDIDATES if Path(p).exists()), _FONT_CANDIDATES[0])

# ---------------------------------------------------------------------------
# 1. Geometry of painted boxes from the source image
# ---------------------------------------------------------------------------
# Weighted edge centres measured from colour peaks (pixels, y down).
Y_L, Y_R, Y_T, Y_B = 883.044, 1409.991, 299.701, 827.054
Y_CX, Y_CY = (Y_L + Y_R) / 2.0, (Y_T + Y_B) / 2.0
SIDE_PX = (Y_R - Y_L + Y_B - Y_T) / 2.0
SCALE = 25.0 / SIDE_PX  # m / px   (yellow square locked to 25 m)

R_L, R_R, R_T, R_B = 710.060, 1581.641, 174.668, 959.491

# Waiting / control stroke bboxes will be refined below.

def img_to_world(ix, iy):
    return (ix - Y_CX) * SCALE, (Y_CY - iy) * SCALE

def world_to_img(wx, wy):
    return Y_CX + wx / SCALE, Y_CY - wy / SCALE

def load_rgb():
    return np.array(Image.open(SRC).convert("RGB"))

def stroke_center_bbox(mask, name):
    """Return (left, top, right, bottom) at the stroke centre of a rectangle outline."""
    ys, xs = np.where(mask)
    if len(xs) == 0:
        raise RuntimeError(f"no pixels for {name}")
    # For each edge, take the median of pixels near the bbox extreme
    x0, x1, y0, y1 = int(xs.min()), int(xs.max()), int(ys.min()), int(ys.max())
    # left: among pixels with x near x0..x0+8, use mean x of the darkest / mask
    def edge_x(xlo, xhi, ylo, yhi):
        sl = mask[ylo:yhi, xlo:xhi]
        yy, xx = np.where(sl)
        return float(xx.mean() + xlo) if len(xx) else 0.5 * (xlo + xhi)

    def edge_y(xlo, xhi, ylo, yhi):
        sl = mask[ylo:yhi, xlo:xhi]
        yy, xx = np.where(sl)
        return float(yy.mean() + ylo) if len(yy) else 0.5 * (ylo + yhi)

    pad = 10
    left = edge_x(x0, x0 + pad, y0 + pad, y1 - pad)
    right = edge_x(x1 - pad + 1, x1 + 1, y0 + pad, y1 - pad)
    top = edge_y(x0 + pad, x1 - pad, y0, y0 + pad)
    bot = edge_y(x0 + pad, x1 - pad, y1 - pad + 1, y1 + 1)
    return left, top, right, bot


def hsv_masks(rgb):
    r, g, b = rgb[:, :, 0].astype(np.float32) / 255, rgb[:, :, 1].astype(np.float32) / 255, rgb[:, :, 2].astype(np.float32) / 255
    mx = np.maximum(np.maximum(r, g), b)
    mn = np.minimum(np.minimum(r, g), b)
    df = mx - mn
    h = np.zeros_like(mx)
    mask_r = (mx == r) & (df > 0)
    h[mask_r] = ((g - b)[mask_r] / df[mask_r]) % 6
    mask_g = (mx == g) & (df > 0)
    h[mask_g] = ((b - r)[mask_g] / df[mask_g]) + 2
    mask_b = (mx == b) & (df > 0)
    h[mask_b] = ((r - g)[mask_b] / df[mask_b]) + 4
    h *= 60
    s = np.zeros_like(mx)
    s[mx > 0] = df[mx > 0] / mx[mx > 0]
    return h, s, mx


def refine_aux_boxes(rgb):
    h, s, v = hsv_masks(rgb)
    cyan = (h >= 165) & (h <= 200) & (s >= 0.22) & (v >= 0.4) & (np.arange(rgb.shape[1])[None, :] < 800)
    blue = (h >= 210) & (h <= 250) & (s >= 0.40) & (v >= 0.3) & (np.arange(rgb.shape[1])[None, :] < 800)
    wait = stroke_center_bbox(cyan, "wait")
    ctrl = stroke_center_bbox(blue, "ctrl")
    return wait, ctrl


def measure_pads(rgb):
    """Black 4 start-pad frames outside the yellow square."""
    gray = 0.299 * rgb[:, :, 0] + 0.587 * rgb[:, :, 1] + 0.114 * rgb[:, :, 2]
    black = gray < 40
    # seed bboxes from earlier contour detection (with margin)
    seeds = {
        "pad1": (1108, 192, 71, 71),
        "pad2": (1471, 492, 72, 71),
        "pad3": (1125, 872, 71, 71),
        "pad4": (745, 528, 71, 71),
    }
    pads = {}
    for name, (x, y, w, h) in seeds.items():
        # tighten to actual black frame using the crop
        crop = black[y - 2:y + h + 2, x - 2:x + w + 2]
        ys, xs = np.where(crop)
        l = xs.min() + (x - 2)
        r = xs.max() + (x - 2)
        t = ys.min() + (y - 2)
        b = ys.max() + (y - 2)
        # stroke width: from left edge inward, first white run
        col = black[int((t + b) / 2), l:r + 1]
        # first False after initial True
        sw = 1
        for i, val in enumerate(col):
            if not val:
                sw = i
                break
        cx, cy = 0.5 * (l + r), 0.5 * (t + b)
        wx, wy = img_to_world(cx, cy)
        outer = (r - l + 1) * SCALE
        inner = max(0.2, outer - 2 * sw * SCALE)
        pads[name] = dict(
            name=name,
            ix=float(cx), iy=float(cy),
            wx=float(wx), wy=float(wy),
            outer_m=float((r - l + 1) * SCALE),  # use width
            outer_w_m=float((r - l + 1) * SCALE),
            outer_h_m=float((b - t + 1) * SCALE),
            stroke_m=float(sw * SCALE),
            stroke_px=int(sw),
            l=float(l), r=float(r), t=float(t), b=float(b),
        )
    return pads


# ---------------------------------------------------------------------------
# 2. Baffle extraction (same algorithm as the verified overlay, plus length refine)
# ---------------------------------------------------------------------------
def extract_baffles(rgb):
    gray_full = 0.299 * rgb[:, :, 0] + 0.587 * rgb[:, :, 1] + 0.114 * rgb[:, :, 2]
    inset = 8
    x0, x1 = int(np.ceil(Y_L)) + inset, int(np.floor(Y_R)) - inset
    y0, y1 = int(np.ceil(Y_T)) + inset, int(np.floor(Y_B)) - inset
    roi = gray_full[y0:y1, x0:x1]
    black = roi < 80
    k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    closed = cv2.morphologyEx(black.astype(np.uint8) * 255, cv2.MORPH_CLOSE, k)
    lab = label(closed > 0, connectivity=2)
    markers = []
    for p in regionprops(lab):
        minr, minc, maxr, maxc = p.bbox
        h, w = maxr - minr, maxc - minc
        aspect = max(h, w) / max(1, min(h, w))
        if 28 <= h <= 45 and 28 <= w <= 45 and aspect < 1.25 and p.eccentricity < 0.6:
            cy, cx = p.centroid
            markers.append(dict(bbox=(minc, minr, maxc, maxr), centroid=(cx, cy), h=h, w=w))
    marker_mask = np.zeros_like(black, dtype=bool)
    for m in markers:
        x, y, X, Y = m["bbox"]
        pad = 2
        marker_mask[max(0, y - pad):Y + pad, max(0, x - pad):X + pad] = True

    line_core = (roi < 60) & ~marker_mask
    line_loose = (roi < 120) & ~marker_mask
    k2 = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
    line_bin = cv2.morphologyEx(line_core.astype(np.uint8) * 255, cv2.MORPH_CLOSE, k2)
    skel = skeletonize(line_bin > 0)
    sk = skel.astype(np.uint8)
    kernel = np.array([[1, 1, 1], [1, 0, 1], [1, 1, 1]], np.uint8)
    deg = cv2.filter2D(sk, -1, kernel, borderType=cv2.BORDER_CONSTANT) * sk
    endpoints = np.argwhere((deg == 1) & sk)
    junctions = np.argwhere((deg >= 3) & sk)
    jset = set(map(tuple, junctions))
    eset = set(map(tuple, endpoints))
    visited = np.zeros_like(sk, dtype=bool)

    def neighbors(r, c):
        for dr in (-1, 0, 1):
            for dc in (-1, 0, 1):
                if dr == 0 and dc == 0:
                    continue
                rr, cc = r + dr, c + dc
                if 0 <= rr < sk.shape[0] and 0 <= cc < sk.shape[1] and sk[rr, cc]:
                    yield rr, cc

    segments = []
    for sr, sc in list(endpoints) + list(junctions):
        for nr, nc in neighbors(sr, sc):
            if visited[nr, nc] and (nr, nc) not in jset:
                continue
            path = [(sr, sc)]
            r, c = nr, nc
            prev = (sr, sc)
            while True:
                path.append((r, c))
                if (r, c) in jset or (r, c) in eset:
                    break
                visited[r, c] = True
                nxt = [p for p in neighbors(r, c) if p != prev]
                if not nxt or len(nxt) > 1:
                    break
                prev = (r, c)
                r, c = nxt[0]
            if len(path) >= 2:
                segments.append(path)

    def sig(path):
        a, b = path[0], path[-1]
        if a > b:
            a, b = b, a
        return (a, b, len(path))

    uniq = {}
    for p in segments:
        s = sig(p)
        if s not in uniq:
            uniq[s] = p
    segments = list(uniq.values())

    def split_curvature(path, k=5, ang_thr=np.deg2rad(32)):
        if len(path) < 2 * k + 5:
            return [path]
        pts = np.array(path, dtype=float)
        cuts = [0]
        for i in range(k, len(path) - k):
            v1 = pts[i] - pts[i - k]
            v2 = pts[i + k] - pts[i]
            n1, n2 = np.linalg.norm(v1), np.linalg.norm(v2)
            if n1 < 1 or n2 < 1:
                continue
            cos = np.clip(np.dot(v1, v2) / (n1 * n2), -1, 1)
            if np.arccos(cos) > ang_thr:
                cuts.append(i)
        cuts.append(len(path) - 1)
        merged = [cuts[0]]
        for c in cuts[1:]:
            if c - merged[-1] >= max(6, k):
                merged.append(c)
        if merged[-1] != len(path) - 1:
            merged.append(len(path) - 1)
        merged = sorted(set(merged))
        if merged[0] != 0:
            merged = [0] + merged
        if merged[-1] != len(path) - 1:
            merged.append(len(path) - 1)
        parts = []
        for a, b in zip(merged[:-1], merged[1:]):
            if b - a >= 3:
                parts.append(path[a:b + 1])
        return parts or [path]

    split_segs = []
    for p in segments:
        split_segs.extend(split_curvature(p))
    kept = [s for s in split_segs if len(s) >= 10]

    def fit_box(path, loose):
        pts = np.array(path, dtype=float)
        cxy = pts.mean(0)
        X = pts - cxy
        _, _, vh = np.linalg.svd(X, full_matrices=False)
        direction = vh[0]
        t = X @ direction
        tmin, tmax = t.min(), t.max()
        # Refine length from the loose mask along the axis (recovers stroke ends)
        dr, dc = direction
        rs, cs = pts[:, 0].astype(int), pts[:, 1].astype(int)
        pad = 10
        r0, r1 = max(0, rs.min() - pad), min(loose.shape[0], rs.max() + pad + 1)
        c0, c1 = max(0, cs.min() - pad), min(loose.shape[1], cs.max() + pad + 1)
        sub = loose[r0:r1, c0:c1]
        yy, xx = np.where(sub)
        if len(xx):
            pr = yy + r0 - cxy[0]
            pc = xx + c0 - cxy[1]
            perp = np.array([-dc, dr])
            pn = np.linalg.norm(perp) or 1.0
            perp = perp / pn
            dist = np.abs(pr * perp[0] + pc * perp[1])
            along = pr * dr + pc * dc
            # pixels that belong to this stroke (close to axis)
            in_band = dist <= 4.0
            if in_band.any():
                al = along[in_band]
                # do not extend far past skeleton into a crossing wall:
                # allow at most ~6 px beyond skeleton extent
                tmin_m, tmax_m = al.min(), al.max()
                tmin = max(tmin_m, tmin - 6)
                tmax = min(tmax_m, tmax + 6)
                # but always at least the skeleton
                tmin = min(tmin, t.min())
                tmax = max(tmax, t.max())
            thick = 2.0 * np.percentile(dist[in_band], 90) if in_band.any() else 3.0
            thick = float(np.clip(thick, 2.0, 8.0))
        else:
            thick = 3.0
        length = (tmax - tmin) + 0.0
        mid = cxy + direction * ((tmin + tmax) / 2)
        cy_roi, cx_roi = mid
        yaw_img = np.arctan2(dr, dc)
        return dict(cx_roi=float(cx_roi), cy_roi=float(cy_roi), length_px=float(length),
                    thick_px=float(thick), yaw_img=float(yaw_img), n=len(path))

    baffles = [fit_box(s, line_loose) for s in kept]

    def merge_pass(baffles, segs, ang_tol=np.deg2rad(8), gap_tol=12, off_tol=4):
        def unit(b):
            return np.array([np.cos(b["yaw_img"]), np.sin(b["yaw_img"])])

        def ends(b):
            u = unit(b)
            half = b["length_px"] / 2
            c = np.array([b["cx_roi"], b["cy_roi"]])
            return c - u * half, c + u * half

        n = len(baffles)
        parent = list(range(n))

        def find(i):
            while parent[i] != i:
                parent[i] = parent[parent[i]]
                i = parent[i]
            return i

        def union(i, j):
            a, b = find(i), find(j)
            if a != b:
                parent[b] = a

        for i in range(n):
            for j in range(i + 1, n):
                bi, bj = baffles[i], baffles[j]
                dang = abs(np.arctan2(np.sin(bi["yaw_img"] - bj["yaw_img"]),
                                      np.cos(bi["yaw_img"] - bj["yaw_img"])))
                dang = min(dang, np.pi - dang)
                if dang > ang_tol:
                    continue
                e1, e2 = ends(bi), ends(bj)
                if min(np.linalg.norm(a - b) for a in e1 for b in e2) > gap_tol:
                    continue
                u = unit(bi)
                nrm = np.array([-u[1], u[0]])
                off = abs(np.dot(np.array([bj["cx_roi"] - bi["cx_roi"], bj["cy_roi"] - bi["cy_roi"]]), nrm))
                if off > off_tol:
                    continue
                union(i, j)
        groups = {}
        for i in range(n):
            groups.setdefault(find(i), []).append(i)
        new_b, new_s = [], []
        for g in groups.values():
            if len(g) == 1:
                new_b.append(baffles[g[0]])
                new_s.append(segs[g[0]])
            else:
                pts = []
                for i in g:
                    pts.extend(segs[i])
                new_s.append(pts)
                new_b.append(fit_box(pts, line_loose))
        return new_b, new_s

    baffles, segs = merge_pass(baffles, kept)
    baffles, segs = merge_pass(baffles, segs, ang_tol=np.deg2rad(10), gap_tol=14, off_tol=4)

    def to_abs(b):
        ix = b["cx_roi"] + x0
        iy = b["cy_roi"] + y0
        wx, wy = img_to_world(ix, iy)
        yaw_w = np.arctan2(-np.sin(b["yaw_img"]), np.cos(b["yaw_img"]))
        while yaw_w <= -np.pi / 2:
            yaw_w += np.pi
        while yaw_w > np.pi / 2:
            yaw_w -= np.pi
        return dict(
            ix=float(ix), iy=float(iy), wx=float(wx), wy=float(wy),
            length_m=float(b["length_px"] * SCALE),
            drawn_thick_m=float(b["thick_px"] * SCALE),
            yaw=float(yaw_w), yaw_deg=float(np.degrees(yaw_w)),
            length_px=float(b["length_px"]), thick_px=float(b["thick_px"]),
            yaw_img=float(b["yaw_img"]), n=int(b["n"]),
        )

    abs_b = [to_abs(b) for b in baffles]
    abs_b.sort(key=lambda b: (-round(b["wy"], 1), b["wx"]))
    marks = []
    for m in markers:
        ix = m["centroid"][0] + x0
        iy = m["centroid"][1] + y0
        wx, wy = img_to_world(ix, iy)
        r_m = (max(m["w"], m["h"]) / 2.0) * SCALE
        marks.append(dict(ix=float(ix), iy=float(iy), wx=float(wx), wy=float(wy), r_m=float(r_m)))
    marks.sort(key=lambda m: (-m["wy"], m["wx"]))
    return abs_b, marks, (x0, y0)


# ---------------------------------------------------------------------------
# 3. Assign physical height / thickness (varied, recorded, reproducible)
# ---------------------------------------------------------------------------
# Heights 1.0–3.0 m; thicknesses 0.10–0.20 m.  Junction partners get different
# heights so lidar sees a step.  Cycle is spatially ordered (N then E).
HEIGHTS = [
    1.8, 2.2, 3.0, 1.2, 2.6, 1.5, 2.0, 2.8,
    1.4, 2.4, 3.0, 1.6, 2.2, 1.0, 2.7, 1.3,
    2.0, 2.9, 1.7, 2.5, 1.1, 1.9, 2.6, 1.4,
    2.3, 1.6, 2.8, 1.2,
]
THICKNESSES = [
    0.12, 0.16, 0.10, 0.18, 0.14, 0.20, 0.12, 0.16,
    0.18, 0.10, 0.14, 0.20, 0.12, 0.16, 0.10, 0.18,
    0.14, 0.20, 0.12, 0.16, 0.18, 0.10, 0.14, 0.20,
    0.12, 0.16, 0.10, 0.18,
]


def assign_physical(baffles):
    assert len(baffles) <= len(HEIGHTS)
    for i, b in enumerate(baffles):
        b["id"] = f"baffle_{i+1:02d}"
        b["height_m"] = float(HEIGHTS[i])
        b["thickness_m"] = float(THICKNESSES[i])
    return baffles


# ---------------------------------------------------------------------------
# 4. Images
# ---------------------------------------------------------------------------
def font(size):
    return ImageFont.truetype(FONT_PATH, size)


def draw_rotated_rect(draw, cx, cy, length, thick, yaw_img, outline, width=2, fill=None):
    c, s = math.cos(yaw_img), math.sin(yaw_img)
    corners = []
    for sx, sy in [(-length / 2, -thick / 2), (length / 2, -thick / 2),
                   (length / 2, thick / 2), (-length / 2, thick / 2)]:
        corners.append((cx + sx * c - sy * s, cy + sx * s + sy * c))
    if fill is not None:
        draw.polygon(corners, fill=fill, outline=outline)
    else:
        draw.line(corners + [corners[0]], fill=outline, width=width)


def make_overlay(rgb, baffles, markers, pads, wait, ctrl):
    """Source image with traced baffles, pads, boxes overlaid."""
    im = Image.fromarray(rgb).convert("RGBA")
    # a translucent overlay layer
    layer = Image.new("RGBA", im.size, (0, 0, 0, 0))
    dr = ImageDraw.Draw(layer)
    # yellow / red measured boxes
    dr.rectangle([Y_L, Y_T, Y_R, Y_B], outline=(255, 200, 0, 220), width=3)
    dr.rectangle([R_L, R_T, R_R, R_B], outline=(220, 40, 40, 220), width=3)
    dr.rectangle([wait[0], wait[1], wait[2], wait[3]], outline=(0, 170, 190, 220), width=3)
    dr.rectangle([ctrl[0], ctrl[1], ctrl[2], ctrl[3]], outline=(40, 60, 220, 220), width=3)
    for p in pads.values():
        dr.rectangle([p["l"], p["t"], p["r"], p["b"]], outline=(0, 160, 0, 230), width=2)
    for b in baffles:
        # use a visible thickness (~ drawn) so the match is easy to judge
        draw_rotated_rect(dr, b["ix"], b["iy"], b["length_px"], max(b["thick_px"], 5),
                          b["yaw_img"], outline=(255, 0, 0, 255), width=2)
    f = font(14)
    for b in baffles:
        label = b["id"].replace("baffle_", "B")
        dr.text((b["ix"] + 4, b["iy"] - 12), label, fill=(180, 0, 0, 255), font=f)
    for i, m in enumerate(markers, 1):
        rad = m["r_m"] / SCALE
        dr.ellipse([m["ix"] - rad, m["iy"] - rad, m["ix"] + rad, m["iy"] + rad],
                   outline=(0, 80, 255, 255), width=2)
        dr.text((m["ix"] + rad + 2, m["iy"] - 8), f"M{i}", fill=(0, 60, 200, 255), font=f)
    out = Image.alpha_composite(im, layer)
    out.save(ROOT / "overlay_traced_on_source.png")
    # cropped interior 2x
    crop = out.crop((int(Y_L) - 8, int(Y_T) - 8, int(Y_R) + 8, int(Y_B) + 8))
    crop.resize((crop.size[0] * 2, crop.size[1] * 2), Image.Resampling.NEAREST).save(
        ROOT / "overlay_traced_interior.png"
    )
    return out


def make_clean_topdown(baffles, markers, pads, wait_w, ctrl_w, geom):
    """Clean ENU top-down of the world, y-up, yellow = 25 m."""
    # world bounds: include waiting area
    all_x = [geom["yellow"]["xmin"], geom["yellow"]["xmax"],
             geom["red"]["xmin"], geom["red"]["xmax"],
             wait_w["xmin"], wait_w["xmax"], ctrl_w["xmin"], ctrl_w["xmax"]]
    all_y = [geom["yellow"]["ymin"], geom["yellow"]["ymax"],
             geom["red"]["ymin"], geom["red"]["ymax"],
             wait_w["ymin"], wait_w["ymax"], ctrl_w["ymin"], ctrl_w["ymax"]]
    margin = 3.0
    xmin, xmax = min(all_x) - margin, max(all_x) + margin
    ymin, ymax = min(all_y) - margin, max(all_y) + margin
    ppm = 18.0  # px per metre
    W = int(math.ceil((xmax - xmin) * ppm)) + 80
    H = int(math.ceil((ymax - ymin) * ppm)) + 80
    # origin in image
    # leave 50 px left, 40 px bottom for axes labels, 20 top/right
    pad_l, pad_b, pad_t, pad_r = 70, 50, 28, 20
    W = int((xmax - xmin) * ppm) + pad_l + pad_r
    H = int((ymax - ymin) * ppm) + pad_t + pad_b

    def to_px(wx, wy):
        x = pad_l + (wx - xmin) * ppm
        y = pad_t + (ymax - wy) * ppm
        return x, y

    im = Image.new("RGB", (W, H), (250, 250, 248))
    dr = ImageDraw.Draw(im)
    f14 = font(14)
    f12 = font(12)
    f16 = font(16)
    f18 = font(18)

    def rect_w(box, outline, width=2, fill=None):
        x0, y0 = to_px(box["xmin"], box["ymax"])
        x1, y1 = to_px(box["xmax"], box["ymin"])
        dr.rectangle([x0, y0, x1, y1], outline=outline, width=width, fill=fill)

    def polyline_rect(box, color, width_m, width_px_min=2):
        """Draw a hollow rectangle with given stroke in metres."""
        sw = max(width_px_min, int(round(width_m * ppm)))
        pts = [
            to_px(box["xmin"], box["ymax"]),
            to_px(box["xmax"], box["ymax"]),
            to_px(box["xmax"], box["ymin"]),
            to_px(box["xmin"], box["ymin"]),
            to_px(box["xmin"], box["ymax"]),
        ]
        dr.line(pts, fill=color, width=sw)

    # ground already filled
    # red safety, yellow task, waiting, control — painted lines
    polyline_rect(geom["red"], (200, 40, 40), 0.12, 2)
    polyline_rect(geom["yellow"], (230, 190, 0), 0.12, 2)
    polyline_rect(wait_w, (80, 180, 200), 0.12, 2)
    polyline_rect(ctrl_w, (50, 70, 200), 0.12, 2)

    # start pads (outer square, stroke)
    for name, p in pads.items():
        hw, hh = p["outer_w_m"] / 2, p["outer_h_m"] / 2
        box = dict(xmin=p["wx"] - hw, xmax=p["wx"] + hw, ymin=p["wy"] - hh, ymax=p["wy"] + hh)
        polyline_rect(box, (20, 20, 20), p["stroke_m"], 2)
        x, y = to_px(p["wx"], p["wy"])
        labels = {"pad1": "1号位", "pad2": "2号位", "pad3": "3号位", "pad4": "4号位"}
        tw = dr.textlength(labels[name], font=f12)
        dr.text((x - tw / 2, y - 8), labels[name], fill=(20, 20, 20), font=f12)

    # region labels
    def label_at(wx, wy, text, color, f=f12):
        x, y = to_px(wx, wy)
        dr.text((x, y), text, fill=color, font=f)

    label_at(geom["yellow"]["xmax"] - 3.2, geom["yellow"]["ymin"] - 0.7, "任务区", (160, 130, 0))
    label_at(geom["red"]["xmin"] + 0.3, geom["red"]["ymin"] + 0.3, "安全区", (180, 40, 40))
    label_at((wait_w["xmin"] + wait_w["xmax"]) / 2 - 1.5, wait_w["ymin"] + 0.4, "候赛区", (0, 120, 140))
    label_at((ctrl_w["xmin"] + ctrl_w["xmax"]) / 2 - 2.4, (ctrl_w["ymin"] + ctrl_w["ymax"]) / 2, "操纵区（裁判区）", (40, 50, 180))

    # markers: 1×1 m QR stickers only (no ring / pad)
    for i, m in enumerate(markers, 1):
        x, y = to_px(m["wx"], m["wy"])
        s = 0.5 * ppm  # 1 m square half-side
        dr.rectangle([x - s, y - s, x + s, y + s], outline=(20, 20, 20), width=2)
        dr.text((x - s, y + s + 2), f"QR{i}", fill=(20, 20, 20), font=f12)

    # baffles: plan-view black rectangles, label id
    for b in baffles:
        cx, cy = to_px(b["wx"], b["wy"])
        # yaw in image (y down): yaw_img = atan2(-sin(yaw_world), cos(yaw_world))
        yaw_img = math.atan2(-math.sin(b["yaw"]), math.cos(b["yaw"]))
        L = b["length_m"] * ppm
        T = max(b["thickness_m"] * ppm, 2.5)
        draw_rotated_rect(dr, cx, cy, L, T, yaw_img, outline=(10, 10, 10), fill=(30, 30, 30))

    # small id labels in red just off each baffle
    for b in baffles:
        cx, cy = to_px(b["wx"], b["wy"])
        lid = b["id"].replace("baffle_", "B")
        dr.text((cx + 4, cy - 11), lid, fill=(180, 0, 0), font=f12)

    # spawn
    s = pads["pad1"]
    sx, sy = to_px(s["wx"], s["wy"])
    dr.ellipse([sx - 5, sy - 5, sx + 5, sy + 5], fill=(0, 140, 40), outline=(0, 80, 0))
    # south-pointing arrow (into the task area)
    dr.line([(sx, sy), (sx, sy + 18)], fill=(0, 140, 40), width=2)
    dr.polygon([(sx, sy + 24), (sx - 5, sy + 14), (sx + 5, sy + 14)], fill=(0, 140, 40))
    # label to the left of pad 1, in the north margin, so it does not cover the square
    # two short lines in the north margin, left of pad 1
    lx, ly = to_px(-11.0, 17.6)
    dr.text((lx, ly), "起飞点：1号位中心", fill=(0, 100, 30), font=f12)
    dr.text((lx, ly + 16), "机头朝南（任务区 / -Y）", fill=(0, 100, 30), font=f12)

    # origin mark (small) and a corner ENU legend so labels do not cover baffles
    ox, oy = to_px(0, 0)
    dr.ellipse([ox - 3, oy - 3, ox + 3, oy + 3], fill=(0, 90, 180))
    lx, ly = to_px(geom["red"]["xmax"] - 8.5, geom["red"]["ymin"] + 3.2)
    dr.line([(lx, ly), (lx + 40, ly)], fill=(0, 90, 180), width=2)
    dr.line([(lx, ly), (lx, ly - 40)], fill=(0, 90, 180), width=2)
    dr.ellipse([lx - 3, ly - 3, lx + 3, ly + 3], fill=(0, 90, 180))
    dr.text((lx + 44, ly - 8), "+X 东", fill=(0, 90, 180), font=f12)
    dr.text((lx + 4, ly - 54), "+Y 北", fill=(0, 90, 180), font=f12)
    dr.text((lx + 8, ly + 4), "原点 = 任务区中心", fill=(0, 90, 180), font=f12)

    # scale bar 5 m at bottom left of field
    bx, by = to_px(xmin + 0.5, ymin + 0.8)
    bar = 5 * ppm
    dr.line([(bx, by), (bx + bar, by)], fill=(0, 0, 0), width=3)
    dr.line([(bx, by - 4), (bx, by + 4)], fill=(0, 0, 0), width=2)
    dr.line([(bx + bar, by - 4), (bx + bar, by + 4)], fill=(0, 0, 0), width=2)
    dr.text((bx + bar / 2 - 12, by + 4), "5 m", fill=(0, 0, 0), font=f12)

    # title and note
    dr.text((pad_l, 6), "venue_25 仿真世界俯视（黄框锁定 25 m × 25 m，原点在任务区中心）",
            fill=(20, 20, 20), font=f16)

    im.save(ROOT / "world_topdown.png")
    return im, (xmin, xmax, ymin, ymax, ppm)


def box_from_edges(l, t, r, b):
    """Pixel edges (y down) -> world axis-aligned box."""
    xmin, ymax = img_to_world(l, t)
    xmax, ymin = img_to_world(r, b)
    return dict(xmin=float(xmin), xmax=float(xmax), ymin=float(ymin), ymax=float(ymax),
                cx=float((xmin + xmax) / 2), cy=float((ymin + ymax) / 2),
                w=float(xmax - xmin), h=float(ymax - ymin))


# ---------------------------------------------------------------------------
# 5. SDF
# ---------------------------------------------------------------------------
def xml_esc(s):
    return s


def baffle_model(b):
    z = b["height_m"] / 2.0
    # size: length along local x, thickness along local y, height along z
    return f'''    <model name="{b["id"]}">
      <static>true</static>
      <pose>{b["wx"]:.4f} {b["wy"]:.4f} {z:.4f} 0 0 {b["yaw"]:.6f}</pose>
      <link name="link">
        <collision name="collision">
          <geometry><box><size>{b["length_m"]:.4f} {b["thickness_m"]:.4f} {b["height_m"]:.4f}</size></box></geometry>
        </collision>
        <visual name="visual">
          <geometry><box><size>{b["length_m"]:.4f} {b["thickness_m"]:.4f} {b["height_m"]:.4f}</size></box></geometry>
          <material>
            <ambient>0.20 0.20 0.20 1</ambient>
            <diffuse>0.22 0.22 0.22 1</diffuse>
            <specular>0.05 0.05 0.05 1</specular>
          </material>
        </visual>
      </link>
    </model>
'''


def marking_box(name, cx, cy, length, width, yaw, color):
    """Visual-only thin box on the ground. color = (r,g,b) 0-1."""
    r, g, b = color
    z = 0.0015
    h = 0.003
    return f'''    <model name="{name}">
      <static>true</static>
      <pose>{cx:.4f} {cy:.4f} {z:.4f} 0 0 {yaw:.6f}</pose>
      <link name="link">
        <visual name="visual">
          <cast_shadows>false</cast_shadows>
          <geometry><box><size>{length:.4f} {width:.4f} {h:.4f}</size></box></geometry>
          <material>
            <ambient>{r:.3f} {g:.3f} {b:.3f} 1</ambient>
            <diffuse>{r:.3f} {g:.3f} {b:.3f} 1</diffuse>
          </material>
        </visual>
      </link>
    </model>
'''


def hollow_rect_models(prefix, box, stroke, color):
    """Four visual line segments for an axis-aligned rectangle (stroke is centreline)."""
    xmin, xmax, ymin, ymax = box["xmin"], box["xmax"], box["ymin"], box["ymax"]
    cx, cy = (xmin + xmax) / 2, (ymin + ymax) / 2
    w, h = xmax - xmin, ymax - ymin
    parts = [
        (f"{prefix}_north", cx, ymax, w + stroke, stroke, 0.0),
        (f"{prefix}_south", cx, ymin, w + stroke, stroke, 0.0),
        (f"{prefix}_east",  xmax, cy, stroke, h + stroke, 0.0),
        (f"{prefix}_west",  xmin, cy, stroke, h + stroke, 0.0),
    ]
    # For east/west I used size (stroke, h) with yaw=0, i.e. length along x = stroke, along y = h.
    # marking_box uses size (length, width, h) and yaw. So I should pass length along x and width along y when yaw=0.
    out = []
    for name, x, y, Lx, Ly, yaw in parts:
        # marking_box: size length x width, yaw around z
        # For a box aligned with axes: length=Lx, width=Ly, yaw=0
        out.append(marking_box(name, x, y, Lx, Ly, yaw, color))
    return "".join(out)


def marker_model(i, m):
    """1×1 m face-up QR only — no ring / pad / inner square.

    Include the dedicated gz model (same pattern as arucotag/helipad) so
    model:// albedo resolves via GZ_SIM_RESOURCE_PATH / PX4_GZ_MODELS.
    Pose z≈0.015 avoids z-fighting with ground_plane (was noisy translucent).
    """
    qr = f"target_{i:02d}"
    return f'''    <include>
      <uri>model://ground_qr_{qr}</uri>
      <name>marker_{i:02d}</name>
      <pose>{m["wx"]:.4f} {m["wy"]:.4f} 0.015 0 0 0</pose>
    </include>
'''


def write_sdf(path, baffles, markers, pads, yellow, red, wait_w, ctrl_w):
    stroke_paint = 0.12
    col_y = (0.95, 0.80, 0.05)
    col_r = (0.80, 0.12, 0.12)
    col_k = (0.08, 0.08, 0.08)
    col_c = (0.25, 0.70, 0.78)
    col_b = (0.20, 0.28, 0.80)

    markings = []
    markings.append("    <!-- Painted markings (visual only, no collision) -->\n")
    markings.append(hollow_rect_models("task", yellow, stroke_paint, col_y))
    markings.append(hollow_rect_models("safety", red, stroke_paint, col_r))
    markings.append(hollow_rect_models("waiting", wait_w, stroke_paint, col_c))
    markings.append(hollow_rect_models("control", ctrl_w, stroke_paint, col_b))
    for name, p in pads.items():
        hw, hh = p["outer_w_m"] / 2, p["outer_h_m"] / 2
        box = dict(xmin=p["wx"] - hw, xmax=p["wx"] + hw, ymin=p["wy"] - hh, ymax=p["wy"] + hh)
        markings.append(hollow_rect_models(name, box, p["stroke_m"], col_k))
    for i, m in enumerate(markers, 1):
        markings.append(marker_model(i, m))

    baffle_xml = "    <!-- Obstacle baffles (visual + collision) -->\n" + "".join(baffle_model(b) for b in baffles)

    spawn = pads["pad1"]
    header = f'''<?xml version="1.0" ?>
<!--
  venue_25.sdf — 竞赛场地仿真世界（Gazebo Harmonic / PX4 SITL）

  依据场地俯视示意图数字化：
    · 黄色任务区锁定为正方形 25 m × 25 m，中心为世界原点 (0, 0)
    · 坐标：ENU，+X 东，+Y 北；示意图朝上 = +Y，故 1号位在北侧
    · 黄框内黑线 = 挡板（有碰撞，高度 1–3 m，厚度 0.10–0.20 m，各块不同）
    · 黄框、红框、出发号位、候赛区、操纵区 = 地面标识（仅视觉，无碰撞）
    · marker_01…06 = 1×1 m 地面 QR（target_01…06；无圆圈/pad；include model://ground_qr_target_*）
    · 无人机建议从 1 号位中心起飞，机头朝向任务区（南，ENU yaw = -pi/2）

  启动示例（不要用本注释里的命令自动跑；交给用户手动执行）：
    cd ~/PX4-Autopilot
    # 若尚未重新 cmake，新世界目标还不存在，先：
    #   cmake -S . -B build/px4_sitl_default
    PX4_GZ_MODEL_POSE="{spawn["wx"]:.4f},{spawn["wy"]:.4f},0.20,0,0,-1.5708" \\
      make px4_sitl gz_x500_depth_lidar_down_venue_25

  也可不经过新 make target：
    cd ~/PX4-Autopilot/build/px4_sitl_default
    PX4_SIM_MODEL=gz_x500_depth_lidar_down PX4_GZ_WORLD=venue_25 \\
      PX4_GZ_MODEL_POSE="{spawn["wx"]:.4f},{spawn["wy"]:.4f},0.20,0,0,-1.5708" \\
      ./bin/px4
-->
<sdf version="1.9">
  <world name="venue_25">

    <physics type="ode">
      <max_step_size>0.004</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>250</real_time_update_rate>
    </physics>

    <gravity>0 0 -9.8</gravity>
    <magnetic_field>6e-06 2.3e-05 -4.2e-05</magnetic_field>
    <atmosphere type="adiabatic"/>

    <scene>
      <grid>false</grid>
      <ambient>0.7 0.7 0.7 1</ambient>
      <background>0.7 0.7 0.7 1</background>
      <shadows>true</shadows>
    </scene>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>120 120</size></plane></geometry>
          <surface><friction><ode><mu>100</mu><mu2>50</mu2></ode></friction></surface>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>120 120</size></plane></geometry>
          <material>
            <ambient>0.84 0.84 0.82 1</ambient>
            <diffuse>0.86 0.86 0.84 1</diffuse>
          </material>
        </visual>
      </link>
    </model>

    <light name="sunUTC" type="directional">
      <pose>0 0 500 0 -0 0</pose>
      <cast_shadows>true</cast_shadows>
      <intensity>1</intensity>
      <direction>0.001 0.625 -0.78</direction>
      <diffuse>0.904 0.904 0.904 1</diffuse>
      <specular>0.271 0.271 0.271 1</specular>
    </light>

    <spherical_coordinates>
      <surface_model>EARTH_WGS84</surface_model>
      <world_frame_orientation>ENU</world_frame_orientation>
      <latitude_deg>47.397742</latitude_deg>
      <longitude_deg>8.545594</longitude_deg>
      <elevation>488</elevation>
    </spherical_coordinates>

'''
    footer = """
  </world>
</sdf>
"""
    path.write_text(header + "".join(markings) + "\n" + baffle_xml + footer)


def write_launch_script(path, spawn):
    path.write_text(f'''#!/usr/bin/env bash
# 启动 venue_25 世界，并在 1 号位中心生成 x500_depth_lidar_down（机头朝南 / 朝向任务区）。
# 本脚本不会被自动执行；请由用户手动运行。
set -euo pipefail
PX4="${{PX4_DIR:-$HOME/PX4-Autopilot}}"
export PX4_GZ_MODEL_POSE="{spawn["wx"]:.4f},{spawn["wy"]:.4f},0.20,0,0,-1.5708"
echo "PX4_GZ_MODEL_POSE=$PX4_GZ_MODEL_POSE"
echo "世界: venue_25   模型: x500_depth_lidar_down"
cd "$PX4"
# 若 cmake 目标尚不存在，先重新配置（不会启动仿真）：
if ! cmake --build build/px4_sitl_default --target help 2>/dev/null | grep -q "gz_x500_depth_lidar_down_venue_25"; then
  echo "未找到 make 目标，正在重新 cmake 以注册新世界（不会启动仿真）…"
  cmake -S . -B build/px4_sitl_default
fi
exec make px4_sitl gz_x500_depth_lidar_down_venue_25 "$@"
''')
    path.chmod(0o755)


def main():
    rgb = load_rgb()
    wait_px, ctrl_px = refine_aux_boxes(rgb)
    pads = measure_pads(rgb)
    baffles, markers, _ = extract_baffles(rgb)
    baffles = assign_physical(baffles)

    yellow = box_from_edges(Y_L, Y_T, Y_R, Y_B)
    # Lock the painted task-area border to an exact 25 x 25 m square about the origin.
    # (Measured half-sides were 12.495 / 12.505 m; 1 cm is only discretization.)
    yellow = dict(xmin=-12.5, xmax=12.5, ymin=-12.5, ymax=12.5, cx=0.0, cy=0.0, w=25.0, h=25.0)
    red = box_from_edges(R_L, R_T, R_R, R_B)
    wait_w = box_from_edges(*wait_px)
    ctrl_w = box_from_edges(*ctrl_px)

    # 10 m bar check: left red-to-yellow gap (dimension line in the sketch)
    gap_left_m = yellow["xmin"] - red["xmin"]
    # also measure the actual ink of the two bar segments
    gray = 0.299 * rgb[:, :, 0] + 0.587 * rgb[:, :, 1] + 0.114 * rgb[:, :, 2]
    # around y=717
    row = gray[710:725, int(R_L):int(Y_L)]
    # already inspected: the dimension is the full margin

    geom = dict(
        scale_m_per_px=SCALE,
        px_per_m=1.0 / SCALE,
        yellow_side_px=SIDE_PX,
        yellow=yellow,
        red=red,
        waiting=wait_w,
        control=ctrl_w,
        pads=pads,
        left_margin_m=gap_left_m,
        ten_metre_label_vs_left_margin=dict(
            labeled_m=10.0,
            measured_m=gap_left_m,
            discrepancy_m=gap_left_m - 10.0,
        ),
    )

    make_overlay(rgb, baffles, markers, pads, wait_px, ctrl_px)
    make_clean_topdown(baffles, markers, pads, wait_w, ctrl_w, geom)

    write_sdf(ROOT / "venue_25.sdf", baffles, markers, pads, yellow, red, wait_w, ctrl_w)
    write_launch_script(ROOT / "start_venue_25.sh", pads["pad1"])

    # tables
    rows = []
    for b in baffles:
        rows.append(dict(
            id=b["id"],
            x_m=round(b["wx"], 3),
            y_m=round(b["wy"], 3),
            length_m=round(b["length_m"], 3),
            thickness_m=b["thickness_m"],
            yaw_rad=round(b["yaw"], 5),
            yaw_deg=round(b["yaw_deg"], 2),
            height_m=b["height_m"],
        ))
    (ROOT / "baffle_table.json").write_text(json.dumps({
        "geometry": {
            "scale_m_per_px": SCALE,
            "yellow": yellow,
            "red": red,
            "waiting": wait_w,
            "control": ctrl_w,
            "pads": {k: {kk: vv for kk, vv in p.items() if kk in
                         ("wx", "wy", "outer_w_m", "outer_h_m", "stroke_m")}
                     for k, p in pads.items()},
            "markers": [{"id": f"M{i}", "x_m": m["wx"], "y_m": m["wy"], "radius_m": m["r_m"]}
                        for i, m in enumerate(markers, 1)],
            "ten_metre_check": geom["ten_metre_label_vs_left_margin"],
            "spawn": dict(x=pads["pad1"]["wx"], y=pads["pad1"]["wy"], z=0.20, yaw=-math.pi / 2),
        },
        "baffles": rows,
    }, indent=2, ensure_ascii=False))

    csv_lines = ["id,x_m,y_m,length_m,thickness_m,yaw_rad,yaw_deg,height_m"]
    for r in rows:
        csv_lines.append(
            f"{r['id']},{r['x_m']:.3f},{r['y_m']:.3f},{r['length_m']:.3f},"
            f"{r['thickness_m']:.2f},{r['yaw_rad']:.5f},{r['yaw_deg']:.2f},{r['height_m']:.1f}"
        )
    (ROOT / "baffle_table.csv").write_text("\n".join(csv_lines) + "\n")

    # summary print
    print("=== SCALE ===")
    print(f"yellow side {SIDE_PX:.3f} px = 25 m;  scale={SCALE:.6f} m/px  ({1/SCALE:.3f} px/m)")
    print(f"yellow world x[{yellow['xmin']:.3f},{yellow['xmax']:.3f}] y[{yellow['ymin']:.3f},{yellow['ymax']:.3f}]")
    print(f"red    world x[{red['xmin']:.3f},{red['xmax']:.3f}] y[{red['ymin']:.3f},{red['ymax']:.3f}]  "
          f"size {red['w']:.3f} x {red['h']:.3f} m")
    print(f"left red-yellow gap {gap_left_m:.3f} m  (label 10 m, delta {gap_left_m-10:.3f} m)")
    print("=== PADS ===")
    for n, p in pads.items():
        # gap from inner edge to yellow
        if n == "pad1":
            inner = p["wy"] - p["outer_h_m"] / 2
            gap = inner - yellow["ymax"] if False else yellow["ymax"] - (p["wy"] - p["outer_h_m"] / 2)
            # pad1 is north of yellow: yellow ymax to pad inner (south) edge
            gap = (p["wy"] - p["outer_h_m"] / 2) - yellow["ymax"]
        elif n == "pad3":
            gap = yellow["ymin"] - (p["wy"] + p["outer_h_m"] / 2)
        elif n == "pad2":
            gap = (p["wx"] - p["outer_w_m"] / 2) - yellow["xmax"]
        else:
            gap = yellow["xmin"] - (p["wx"] + p["outer_w_m"] / 2)
        print(f"  {n} center=({p['wx']:+.3f},{p['wy']:+.3f}) outer={p['outer_w_m']:.3f}x{p['outer_h_m']:.3f} m  "
              f"stroke={p['stroke_m']:.3f} m  gap_to_yellow={gap:.3f} m")
    print("=== WAIT / CTRL ===")
    print("wait", wait_w)
    print("ctrl", ctrl_w)
    print("=== BAFFLES ===")
    for r in rows:
        print(f"  {r['id']}  ({r['x_m']:+7.3f},{r['y_m']:+7.3f})  L={r['length_m']:.3f}  "
              f"th={r['thickness_m']:.2f}  h={r['height_m']:.1f}  yaw={r['yaw_deg']:+6.1f}")
    print("=== MARKERS ===")
    for i, m in enumerate(markers, 1):
        print(f"  M{i} ({m['wx']:+.3f},{m['wy']:+.3f}) r={m['r_m']:.3f}")
    print("wrote", ROOT / "venue_25.sdf")


if __name__ == "__main__":
    main()
