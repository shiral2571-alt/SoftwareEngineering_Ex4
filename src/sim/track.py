"""Tracks for the simulator: the middle line as a closed loop, plus a top-down picture of the floor.

World coordinates are in camera heights (h), x to the right, y down (like an image).
Track kinds (SRS FR-27, FR-27a):
  oval            a stadium-shaped loop
  course          a loop with an S-bend, similar to the hand-drawn board in the demo video
  random:<seed>   a random smooth closed loop (a track the controller has never seen)
Styles: "board" (black marker on a white board lying on a wooden floor) or "mat" (white lines on a
dark mat, with colored decorations next to the road).
"""

from __future__ import annotations

import math

import cv2
import numpy as np

STEP = 0.05  # spacing of the resampled middle line, h


def _resample_closed(pts: np.ndarray, step: float = STEP) -> np.ndarray:
    closed = np.vstack([pts, pts[:1]])
    seg = np.hypot(*np.diff(closed, axis=0).T)
    s = np.concatenate([[0], np.cumsum(seg)])
    n = max(8, int(s[-1] / step))
    t = np.linspace(0, s[-1], n, endpoint=False)
    return np.stack([np.interp(t, s, closed[:, 0]), np.interp(t, s, closed[:, 1])], axis=1)


def _catmull_rom_closed(ctrl: np.ndarray, per_seg: int = 40) -> np.ndarray:
    """Smooth closed curve through the control points."""
    n = len(ctrl)
    out = []
    for i in range(n):
        p0, p1, p2, p3 = ctrl[i - 1], ctrl[i], ctrl[(i + 1) % n], ctrl[(i + 2) % n]
        for t in np.linspace(0, 1, per_seg, endpoint=False):
            t2, t3 = t * t, t * t * t
            out.append(0.5 * (2 * p1 + (-p0 + p2) * t + (2 * p0 - 5 * p1 + 4 * p2 - p3) * t2
                              + (-p0 + 3 * p1 - 3 * p2 + p3) * t3))
    return np.array(out)


def _oval(length=22.0, radius=7.0) -> np.ndarray:
    pts = []
    for x in np.linspace(-length / 2, length / 2, 50, endpoint=False):
        pts.append((x, -radius))
    for a in np.linspace(-math.pi / 2, math.pi / 2, 60, endpoint=False):
        pts.append((length / 2 + radius * math.cos(a), radius * math.sin(a)))
    for x in np.linspace(length / 2, -length / 2, 50, endpoint=False):
        pts.append((x, radius))
    for a in np.linspace(math.pi / 2, 3 * math.pi / 2, 60, endpoint=False):
        pts.append((-length / 2 + radius * math.cos(a), radius * math.sin(a)))
    return np.array(pts)


def _course() -> np.ndarray:
    """Rounded rectangle with an S-bend pushed into one long side (like demo2.mp4)."""
    ctrl = np.array([
        (-16, -9), (0, -10), (16, -9), (21, 0), (17, 9), (11, 10),
        (6, 6), (0, 4), (-6, 6), (-11, 10), (-17, 9), (-21, 0),
    ], float)
    return _catmull_rom_closed(ctrl)


def _rounded_polygon(vertices, radius: float) -> np.ndarray:
    """Closed path through straight sides whose corners are circular arcs of `radius` (h)."""
    v = np.asarray(vertices, float)
    n = len(v)
    out = []
    for i in range(n):
        a, p, b = v[i - 1], v[i], v[(i + 1) % n]
        u1, u2 = (a - p) / np.hypot(*(a - p)), (b - p) / np.hypot(*(b - p))
        half = math.acos(float(np.clip(np.dot(u1, u2), -1, 1))) / 2
        t = radius / math.tan(half)  # distance from the corner to where the arc starts
        bis = (u1 + u2) / np.hypot(*(u1 + u2))
        c = p + bis * radius / math.sin(half)
        t1, t2 = p + u1 * t, p + u2 * t
        a1, a2 = math.atan2(*(t1 - c)[::-1]), math.atan2(*(t2 - c)[::-1])
        d = (a2 - a1 + math.pi) % (2 * math.pi) - math.pi  # the short way round
        for k in np.linspace(0, 1, 30):
            ang = a1 + d * k
            out.append(c + radius * np.array([math.cos(ang), math.sin(ang)]))
    return np.array(out)


def _square(radius: float = 3.0) -> np.ndarray:
    """Rectangle with four 90 degree corners."""
    return _rounded_polygon([(0, 0), (22, 0), (22, 16), (0, 16)], radius)


def _snake(radius: float = 3.0) -> np.ndarray:
    """Loop with a U-shaped notch: 90 degree corners to both sides (like the pink board)."""
    return _rounded_polygon([(0, 0), (26, 0), (26, 18), (17, 18), (17, 9), (9, 9), (9, 18), (0, 18)], radius)


def _pink(radius: float = 1.9) -> np.ndarray:
    """The pink board of 2026-12-14 (photo), in camera heights: road 3 h = 210 photo pixels.
    Two hairpins (almost 180 deg) on the left; the tightest has only 3.9 h between road centers."""
    px = [(1000, 1400), (1000, 180), (200, 180), (200, 455), (680, 455), (680, 1080), (200, 1080), (200, 1400)]
    return _rounded_polygon([(x / 70.0, y / 70.0) for x, y in px], radius)


def _random(seed: int, road_width: float) -> np.ndarray:
    """A smooth, non-crossing loop: radius varies smoothly with the angle around the center."""
    rng = np.random.default_rng(seed)
    for _ in range(500):
        n = 12
        ang = (np.arange(n) + rng.uniform(-0.25, 0.25, n)) * 2 * math.pi / n
        rad = np.full(n, 13.0)
        for k in (1, 2, 3, 4):
            rad += rng.uniform(0, 6.0 / k) * np.cos(k * ang + rng.uniform(0, 2 * math.pi))
        ctrl = np.stack([1.3 * rad * np.cos(ang), rad * np.sin(ang)], axis=1)
        pts = _resample_closed(_catmull_rom_closed(ctrl))
        if _min_turn_radius(pts) >= 3.5 and _min_self_distance(pts) >= road_width + 2.0:
            return pts
    raise RuntimeError("could not generate a valid random track")


def _min_turn_radius(pts: np.ndarray, k: int = 10) -> float:
    """Smallest radius of a circle through three points k samples apart, along the whole loop."""
    a, b, c = np.roll(pts, k, axis=0), pts, np.roll(pts, -k, axis=0)
    ab, bc, ac = b - a, c - b, c - a
    cross = np.abs(ab[:, 0] * bc[:, 1] - ab[:, 1] * bc[:, 0])
    denom = np.hypot(*ab.T) * np.hypot(*bc.T) * np.hypot(*ac.T)
    curv = 2 * cross / np.maximum(denom, 1e-9)
    return float(1.0 / max(curv.max(), 1e-6))


def _min_self_distance(pts: np.ndarray) -> float:
    """Smallest distance between two parts of the loop that are far apart along the loop."""
    sub = pts[:: int(0.5 / STEP)]
    n = len(sub)
    d = np.hypot(*(sub[:, None, :] - sub[None, :, :]).transpose(2, 0, 1))
    idx = np.arange(n)
    along = np.abs(idx[:, None] - idx[None, :])
    along = np.minimum(along, n - along) * 0.5  # h along the loop
    d[along < 12] = np.inf
    return float(d.min())


class Track:
    def __init__(self, center: np.ndarray, name: str = "track", style: str = "board", road_width: float = 3.0):
        self.name, self.style, self.road_width = name, style, road_width
        c = _resample_closed(np.asarray(center, float))
        if self._signed_area(c) < 0:  # always counter-clockwise on screen (y down): consistent normals
            c = c[::-1]
        self.center = c
        d = np.roll(c, -1, axis=0) - np.roll(c, 1, axis=0)
        self.tangent = d / np.hypot(*d.T)[:, None]
        self.right = np.stack([-self.tangent[:, 1], self.tangent[:, 0]], axis=1)  # right of travel, y down
        seg = np.hypot(*(np.roll(c, -1, axis=0) - c).T)
        self.s = np.concatenate([[0], np.cumsum(seg)[:-1]])
        self.length = float(seg.sum())

    @staticmethod
    def _signed_area(p):
        x, y = p[:, 0], p[:, 1]
        return 0.5 * float(np.sum(x * np.roll(y, -1) - np.roll(x, -1) * y))

    @classmethod
    def make(cls, kind: str, style: str = "board", road_width: float = 3.0) -> "Track":
        if kind == "oval":
            pts = _oval()
        elif kind == "course":
            pts = _course()
        elif kind.startswith("square"):
            pts = _square(float(kind.split(":", 1)[1]) if ":" in kind else 3.0)
        elif kind.startswith("snake"):
            pts = _snake(float(kind.split(":", 1)[1]) if ":" in kind else 3.0)
        elif kind.startswith("pink"):
            pts = _pink(float(kind.split(":", 1)[1]) if ":" in kind else 1.9)
        elif kind.startswith("random"):
            seed = int(kind.split(":", 1)[1]) if ":" in kind else 0
            pts = _random(seed, road_width)
        else:
            raise ValueError(f"unknown track {kind!r} (use oval, course, square[:r], snake[:r], random:<seed>)")
        return cls(pts, name=kind, style=style, road_width=road_width)

    # ------------------------------------------------------------ geometry
    def locate(self, p, hint: int | None = None, window: int = 200) -> tuple[int, float]:
        """Nearest middle-line point index and signed offset (+ = right of the travel direction)."""
        if hint is None:
            idx = np.arange(len(self.center))
        else:
            idx = np.arange(hint - window, hint + window + 1) % len(self.center)
        d = self.center[idx] - np.asarray(p)
        i = int(idx[np.argmin(np.einsum("ij,ij->i", d, d))])
        offset = float(np.dot(np.asarray(p) - self.center[i], self.right[i]))
        return i, offset

    def pose_at(self, i: int, reverse: bool = False) -> tuple[float, float, float]:
        t = -self.tangent[i] if reverse else self.tangent[i]
        x, y = self.center[i]
        return float(x), float(y), math.atan2(t[1], t[0])

    # ------------------------------------------------------------ drawing
    def draw(self, ppu: int, dash_period: float, dash_fraction: float, line_width: float, seed: int = 0):
        """Top-down picture of the floor. Returns (image, world_to_pixel 3x3 matrix, floor color)."""
        rng = np.random.default_rng(seed)
        margin = self.road_width + 6.0
        lo = self.center.min(axis=0) - margin
        hi = self.center.max(axis=0) + margin
        w, h = (np.ceil((hi - lo) * ppu)).astype(int)
        to_px = np.array([[ppu, 0, -lo[0] * ppu], [0, ppu, -lo[1] * ppu], [0, 0, 1]], float)

        def px(pts):
            return np.round((pts - lo) * ppu * 16).astype(np.int32).reshape(-1, 1, 2)  # 4-bit subpixel

        half = self.road_width / 2
        if self.style in ("board", "pink"):
            floor = np.array([95, 110, 125], np.uint8)  # wooden floor (BGR)
            img = np.empty((h, w, 3), np.uint8)
            img[:] = floor
            img = cv2.add(img, rng.integers(0, 18, (h, w, 1), dtype=np.uint8).repeat(3, axis=2))
            img = cv2.GaussianBlur(img, (0, 0), 2)
            board_lo = self.center.min(axis=0) - (half + 1.5)
            board_hi = self.center.max(axis=0) + (half + 1.5)
            p0 = tuple(((board_lo - lo) * ppu).astype(int))
            p1 = tuple(((board_hi - lo) * ppu).astype(int))
            board_color = (190, 150, 245) if self.style == "pink" else (232, 234, 234)  # BGR
            cv2.rectangle(img, p0, p1, board_color, -1)
            ink = (28, 28, 30)
        else:
            floor = np.array([60, 45, 40], np.uint8)
            img = np.empty((h, w, 3), np.uint8)
            img[:] = floor
            for _ in range(25):  # colored decorations beside the road
                i = int(rng.integers(len(self.center)))
                side = rng.choice([-1, 1])
                c = self.center[i] + self.right[i] * side * (half + rng.uniform(1.0, 3.5))
                color = [(60, 170, 60), (40, 200, 230), (60, 60, 200)][int(rng.integers(3))]
                cv2.circle(img, tuple(((c - lo) * ppu).astype(int)), int(rng.uniform(0.5, 1.5) * ppu), color, -1)
            ink = (235, 235, 235)

        thick = max(1, int(round(line_width * ppu)))
        wobble = 0.04 * np.sin(np.cumsum(rng.normal(0, 0.15, len(self.center))))[:, None]  # hand-drawn
        for side in (-1, 1):
            edge = self.center + self.right * (side * half + wobble)
            cv2.polylines(img, [px(edge)], True, ink, thick, cv2.LINE_AA, shift=4)
        dash_len = dash_fraction * dash_period
        on = (self.s % dash_period) < dash_len
        start = None
        for i in range(len(self.center) + 1):
            j = i % len(self.center)
            if i < len(self.center) and on[j] and start is None:
                start = i
            elif (i == len(self.center) or not on[j]) and start is not None:
                seg = self.center[start:i] + self.right[start:i] * wobble[start:i]
                if len(seg) >= 2:
                    cv2.polylines(img, [px(seg)], False, ink, thick, cv2.LINE_AA, shift=4)
                start = None
        return img, to_px, tuple(int(v) for v in floor)
