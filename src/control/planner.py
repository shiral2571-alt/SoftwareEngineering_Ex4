"""Corner planning inside the road edges (a "racing line").

The car may drive anywhere between the two solid edge lines (CLAUDE.md, FR-7), and in sharp corners
it must: the car's tightest circle is wider than a hairpin's middle line (pink board), so a driver
enters wide, cuts the inside and exits wide. This module turns the middle line into such a line:

1. Resample the middle line every `step` h and put the car's own position in front of it.
2. Smooth it like an elastic band (each point moves toward the middle of its neighbours, which
   lowers the curvature), but keep every point within `max_offset` h of the middle line it came
   from, i.e. inside the road with a margin.
3. The car steers toward a point `lookahead` h *along* this line (not `lookahead` h away in a
   straight line, which in a narrow hairpin lands on the other leg of the U).

Floor coordinates as in the detector: X right, Z ahead, from the camera, in camera heights (h).
"""

from __future__ import annotations

import numpy as np


def resample(path, step: float) -> np.ndarray:
    """Points every `step` h along the polyline."""
    pts = np.asarray(path, float)
    if len(pts) < 2:
        return pts
    seg = np.hypot(*np.diff(pts, axis=0).T)
    keep = np.concatenate([[True], seg > 1e-6])
    pts = pts[keep]
    if len(pts) < 2:
        return pts
    s = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(pts, axis=0).T))])
    n = max(2, int(s[-1] / step) + 1)
    t = np.linspace(0.0, s[-1], n)
    return np.stack([np.interp(t, s, pts[:, 0]), np.interp(t, s, pts[:, 1])], axis=1)


def racing_line(path, start=(0.0, 0.0), max_offset: float = 0.9, step: float = 0.25,
                iterations: int = 60, rate: float = 0.5, fixed_start: int = 1) -> np.ndarray:
    """A smoother line through the corridor around `path` (middle line), starting at `start`.

    Returns the points from the car forward (the first one is `start`)."""
    mid = resample(path, step)
    if len(mid) < 3:
        return mid
    # begin at the middle-line point nearest to the car, so the plan is about the road ahead
    k = int(np.argmin(np.hypot(mid[:, 0] - start[0], mid[:, 1] - start[1])))
    mid = mid[k:]
    if len(mid) < 3:
        return mid
    line = np.vstack([np.asarray(start, float)[None], mid])
    anchor = line.copy()
    for _ in range(iterations):
        target = 0.5 * (line[:-2] + line[2:])
        line[1:-1] += rate * (target - line[1:-1])
        # stay within max_offset of the middle line the point came from
        d = line[1:] - anchor[1:]
        r = np.hypot(d[:, 0], d[:, 1])
        over = r > max_offset
        if over.any():
            line[1:][over] = anchor[1:][over] + d[over] * (max_offset / r[over])[:, None]
        line[:fixed_start] = anchor[:fixed_start]
    return line


def point_along(line: np.ndarray, distance: float) -> np.ndarray | None:
    """The point `distance` h along the line from its first point (or its last point)."""
    if line is None or len(line) == 0:
        return None
    if len(line) == 1:
        return line[0]
    seg = np.hypot(*np.diff(line, axis=0).T)
    s = np.concatenate([[0.0], np.cumsum(seg)])
    if distance >= s[-1]:
        return line[-1]
    i = int(np.searchsorted(s, distance, side="right")) - 1
    t = (distance - s[i]) / max(seg[i], 1e-9)
    return line[i] + t * (line[i + 1] - line[i])


def curvature_ahead(line: np.ndarray, start: float, end: float) -> float:
    """Largest |curvature| (1/h) of the line between `start` and `end` h along it."""
    if line is None or len(line) < 3:
        return 0.0
    seg = np.diff(line, axis=0)
    length = np.hypot(seg[:, 0], seg[:, 1])
    head = np.unwrap(np.arctan2(seg[:, 0], seg[:, 1]))
    s = np.concatenate([[0.0], np.cumsum(length)])
    k = np.abs(np.diff(head)) / np.maximum(0.5 * (length[:-1] + length[1:]), 1e-6)
    pos = s[1:-1]
    sel = (pos >= start) & (pos <= end)
    return float(k[sel].max()) if sel.any() else 0.0


def signed_curvature(line: np.ndarray, start: float, end: float) -> float:
    """Mean curvature (1/h, + = bending right) of the line between `start` and `end` h along it."""
    if line is None or len(line) < 3:
        return 0.0
    seg = np.diff(line, axis=0)
    length = np.hypot(seg[:, 0], seg[:, 1])
    ok = length > 1e-9
    seg, length = seg[ok], length[ok]
    if len(seg) < 2:
        return 0.0
    head = np.unwrap(np.arctan2(seg[:, 0], seg[:, 1]))
    s = np.concatenate([[0.0], np.cumsum(length)])
    mid = 0.5 * (s[:-1] + s[1:])
    sel = (mid >= start) & (mid <= end)
    if sel.sum() < 2:
        return 0.0
    h, m = head[sel], mid[sel]
    return float((h[-1] - h[0]) / max(m[-1] - m[0], 1e-6))
