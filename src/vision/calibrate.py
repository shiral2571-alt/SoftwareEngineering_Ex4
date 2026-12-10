"""Calibrate a car's camera model (horizon row and focal length) from pictures of a straight road.

Each car's camera sits a little differently (height, tilt, lens), and the bird's-eye view of the
detector depends on it. Two numbers are needed:

- **horizon**: on a straight road all lines (both edges, the dashes) meet at one point, the
  vanishing point. Its row is the horizon.
- **focal**: with the right focal length, the dashes in the bird's-eye view are spaced by the
  track's dash period (board: 1.4 camera heights). Measure the spacing with a first guess and
  scale the focal length (spacing on the floor grows linearly with it).

Also reported, as a check: the road width in camera heights (independent of the focal length).
"""

from __future__ import annotations

import copy
from dataclasses import dataclass

import cv2
import numpy as np

from src.config import VisionConfig
from src.vision.lane_detector import LaneDetector


@dataclass
class Calibration:
    horizon: float | None  # fraction of the image height
    focal: float | None  # fraction of the image width
    road_width: float | None  # camera heights, between the two solid edges
    dash_spacing: float | None  # measured at the final focal length
    images_used: int
    note: str = ""


def _line_mask(img: np.ndarray, top: float) -> tuple[np.ndarray, int]:
    h, w = img.shape[:2]
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    y0 = int(top * h)
    roi = gray[y0:]
    k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (15, 15))
    op = cv2.MORPH_BLACKHAT if np.median(roi) > 85 else cv2.MORPH_TOPHAT
    return (cv2.morphologyEx(roi, op, k) > 40).astype(np.uint8) * 255, y0


def _long_lines(img: np.ndarray, top: float):
    """Straight-ish long line segments as (vx, vy, x0, y0) in pixels."""
    h, w = img.shape[:2]
    mask, y0 = _line_mask(img, top)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    lines = []
    for c in contours:
        if cv2.arcLength(c, False) < 0.35 * w:
            continue
        (_, _), (rw, rh), _ = cv2.minAreaRect(c)
        if max(rw, rh) < 0.2 * w or max(rw, rh) < 5 * max(1.0, min(rw, rh)):
            continue  # not a long thin line (e.g. a big dash right in front of the car)
        vx, vy, x0, yy = cv2.fitLine(c, cv2.DIST_L2, 0, 0.01, 0.01).ravel()
        if abs(vy) < 0.15:  # nearly horizontal: not a line running away from the car
            continue
        lines.append((float(vx), float(vy), float(x0), float(yy) + y0))
    return lines


def _x_at(line, y):
    vx, vy, x0, y0 = line
    return x0 + (y - y0) * vx / vy


def estimate_horizon(images: list[np.ndarray], top: float = 0.4):
    """Horizon row (fraction of height) and road width / depth, from the road's two edges.

    In each image the edges are the nearest long line left of the image center and the nearest one
    right of it (the car stands in the middle of the road). Further lines (the board's border,
    other roads) are ignored. Median over all images."""
    rows, roads = [], []
    for img in images:
        h, w = img.shape[:2]
        lines = _long_lines(img, top)
        left = [l for l in lines if _x_at(l, h) < w / 2]
        right = [l for l in lines if _x_at(l, h) >= w / 2]
        if not left or not right:
            continue
        a = max(left, key=lambda l: _x_at(l, h))
        b = min(right, key=lambda l: _x_at(l, h))
        A = np.array([[a[0], -b[0]], [a[1], -b[1]]])
        if abs(np.linalg.det(A)) < 1e-3:
            continue
        t = np.linalg.solve(A, [b[2] - a[2], b[3] - a[3]])
        y = a[3] + t[0] * a[1]
        if not 0.2 * h < y < 0.85 * h:
            continue
        rows.append(y / h)
        roads.append((_x_at(b, h) - _x_at(a, h)) / (h - y))
    if not rows:
        return None, None
    return float(np.median(rows)), float(np.median(roads))


def measure_dash_spacing(images, cfg: VisionConfig):
    """Median distance between consecutive dashes of the detected middle line, in camera heights."""
    gaps = []
    for img in images:
        lane = LaneDetector(cfg).detect(img)
        c = lane.debug.get("chain_centers", [])
        for p, q in zip(c, c[1:]):
            gaps.append(float(np.hypot(*(q - p))))
    if not gaps:
        return None
    gaps = np.array(gaps)
    med = np.median(gaps)
    single = gaps[gaps < 1.5 * med]  # drop links that skipped a missing dash
    return float(np.median(single)) if single.size else float(med)


def calibrate(images: list[np.ndarray], base: VisionConfig, expected_period: float | None = None) -> Calibration:
    expected = expected_period or base.dash_period_board
    horizon, road = estimate_horizon(images)
    if horizon is None:
        return Calibration(None, None, None, None, len(images), "no straight road lines found")
    cfg = copy.deepcopy(base)
    cfg.horizon, cfg.track = horizon, "auto"
    focal = cfg.focal
    spacing = None
    for _ in range(3):  # spacing on the floor scales with the focal length: converge in a few steps
        cfg.focal = focal
        spacing = measure_dash_spacing(images, cfg)
        if spacing is None:
            return Calibration(horizon, None, road, None, len(images), "no dashes found for the focal length")
        new = focal * expected / spacing
        if abs(new - focal) < 0.005:
            break
        focal = float(np.clip(new, 0.25, 1.5))
    cfg.focal = focal
    spacing = measure_dash_spacing(images, cfg)
    return Calibration(round(horizon, 3), round(focal, 3), None if road is None else round(road, 2),
                       None if spacing is None else round(spacing, 2), len(images))
