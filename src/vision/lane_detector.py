"""Find the dashed middle line in an FPV frame (SRS FR-7 .. FR-10).

How it works (classic computer vision, no training needed):

1. Resize the frame and keep only the road part below the horizon (`roi_top`).
2. Find thin lines that contrast with the surface. A morphological "black-hat" finds dark lines
   on a light board, a "top-hat" finds light lines on a dark mat, so the line color does not
   matter (FR-8a). Big areas (floor, walls) are ignored because they are wider than the kernel.
3. Split the line pixels into blobs. Short, filled blobs are **dashes**; long ones are **solid edges**.
4. Chain dashes into one path, starting near the car and walking forward: each next dash must be
   close and roughly in the direction the chain is going. The longest sensible chain is the middle line.
5. If there is no dash chain, fall back to the solid edges: walk up the image and take the point
   midway between the left and right edge (FR-10).
6. If that fails too, keep the last good line for a few frames ("hold"), then report "lost" (FR-9).

The result is a path of points in the original frame's pixel coordinates, ordered from the car outward.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import cv2
import numpy as np

from src.config import VisionConfig

DASHED, EDGES, HOLD, LOST = "dashed", "edges", "hold", "lost"


@dataclass
class Blob:
    center: np.ndarray  # (x, y) in work coordinates
    direction: np.ndarray  # unit vector along the blob's long side
    length: float
    width: float
    area: float
    contour: np.ndarray


@dataclass
class LaneResult:
    path: list[tuple[float, float]]  # middle line, original pixel coords, nearest point first
    mode: str  # dashed | edges | hold | lost
    confidence: float  # 0..1
    surface: str  # board | mat
    origin: tuple[float, float]  # the car's position in the image (bottom, camera_x)
    frame_size: tuple[int, int]  # (width, height) of the original frame
    roi_top_y: int  # first image row that was searched, original coords
    num_dashes: int = 0
    debug: dict = field(default_factory=dict)

    @property
    def found(self) -> bool:
        return self.mode != LOST and len(self.path) >= 2


def _unit(v: np.ndarray) -> np.ndarray:
    n = float(np.hypot(v[0], v[1]))
    return v / n if n > 1e-9 else np.array([0.0, -1.0])


def _angle_between(a: np.ndarray, b: np.ndarray) -> float:
    c = float(np.clip(np.dot(_unit(a), _unit(b)), -1.0, 1.0))
    return math.degrees(math.acos(c))


class LaneDetector:
    def __init__(self, cfg: VisionConfig):
        self.cfg = cfg
        self._prev_path: list[np.ndarray] | None = None  # work coords
        self._frames_since_good = 10**6
        self._brightness = None  # smoothed ROI brightness for auto surface detection
        self._half_width_ratio = None  # road half-width / distance below horizon (learned)

    def reset(self) -> None:
        self.__init__(self.cfg)

    # ------------------------------------------------------------------ public
    def detect(self, frame: np.ndarray) -> LaneResult:
        cfg = self.cfg
        h0, w0 = frame.shape[:2]
        scale = cfg.work_width / w0
        W, H = cfg.work_width, max(1, int(round(h0 * scale)))
        img = cv2.resize(frame, (W, H), interpolation=cv2.INTER_AREA)
        y0 = int(H * cfg.roi_top)
        origin = np.array([cfg.camera_x * W, float(H)])

        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        surface = self._surface(gray[y0:])
        mask = self._line_mask(gray[y0:], surface, img[y0:])
        dashes, edges = self._blobs(mask, y0, W)

        path, mode, conf = None, LOST, 0.0
        # the chain must start in the near part of the road, not on a far stretch near the horizon
        near_y = H - self.cfg.start_max_height * (H - y0)
        chain = self._best_chain(dashes, origin, W, near_y)
        if len(chain) >= cfg.min_dashes:
            path, mode = self._chain_to_path(chain, H), DASHED
            conf = min(1.0, 0.4 + 0.15 * len(chain))
        else:
            edge_mask = np.zeros_like(mask)
            if edges:
                cv2.drawContours(edge_mask, [e.contour - np.array([[[0, y0]]]) for e in edges], -1, 255, cv2.FILLED)
            path = self._edges_path(edge_mask, y0, origin, W, H)
            if path is not None:
                mode, conf = EDGES, 0.5

        if path is not None:
            self._prev_path = path
            self._frames_since_good = 0
        else:
            self._frames_since_good += 1
            if self._prev_path is not None and self._frames_since_good <= cfg.hold_frames:
                path, mode = self._prev_path, HOLD
                conf = 0.3 * (1 - self._frames_since_good / (cfg.hold_frames + 1))

        out_path = [(float(p[0] / scale), float(p[1] / scale)) for p in (path or [])]
        return LaneResult(
            path=out_path,
            mode=mode,
            confidence=conf,
            surface=surface,
            origin=(float(origin[0] / scale), float(origin[1] / scale)),
            frame_size=(w0, h0),
            roi_top_y=int(y0 / scale),
            num_dashes=len(chain),
            debug={
                "scale": scale,
                "mask": mask,
                "dashes": [d.contour for d in chain],
                "edges": [e.contour for e in edges],
            },
        )

    # ------------------------------------------------------------ line pixels
    def _surface(self, roi_gray: np.ndarray) -> str:
        cfg = self.cfg
        if cfg.track in ("board", "mat"):
            return cfg.track
        med = float(np.median(roi_gray))
        self._brightness = med if self._brightness is None else 0.8 * self._brightness + 0.2 * med
        return "board" if self._brightness > cfg.auto_bright_threshold else "mat"

    def _line_mask(self, roi_gray: np.ndarray, surface: str, roi_bgr: np.ndarray) -> np.ndarray:
        k = self.cfg.line_kernel
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k))
        op = cv2.MORPH_BLACKHAT if surface == "board" else cv2.MORPH_TOPHAT
        resp = cv2.morphologyEx(roi_gray, op, kernel)
        mask = (resp > self.cfg.min_line_contrast).astype(np.uint8) * 255
        if surface == "mat":  # mat lines are white: drop colored decorations (yellow paint, grass, red curbs)
            sat = cv2.cvtColor(roi_bgr, cv2.COLOR_BGR2HSV)[:, :, 1]
            mask[sat > self.cfg.mat_max_saturation] = 0
        return cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((2, 2), np.uint8))

    def _blobs(self, mask: np.ndarray, y0: int, W: int) -> tuple[list[Blob], list[Blob]]:
        cfg = self.cfg
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        dashes, edges = [], []
        horizon_band = 0.06 * mask.shape[0]
        for c in contours:
            area = cv2.contourArea(c) + 0.5 * cv2.arcLength(c, True)  # count border pixels too
            if area < cfg.dash_min_area:
                continue
            (cx, cy), (rw, rh), _ = cv2.minAreaRect(c)
            length, width = max(rw, rh), max(1.0, min(rw, rh))
            box = cv2.boxPoints(((cx, cy), (rw, rh), _))
            e1, e2 = box[1] - box[0], box[2] - box[1]
            direction = _unit(e1 if np.hypot(*e1) >= np.hypot(*e2) else e2)
            c_full = c + np.array([[[0, y0]]])
            blob = Blob(np.array([cx, cy + y0]), direction, length, width, area, c_full)
            if length >= cfg.edge_min_length * W:
                edges.append(blob)
            elif (
                length <= cfg.dash_max_length * W
                and width <= cfg.dash_max_width * W
                and area / (length * width + 1e-9) >= cfg.dash_min_fill
                and cy > horizon_band
            ):
                dashes.append(blob)
        return dashes, edges

    # ------------------------------------------------------------ dash chain
    def _best_chain(self, dashes: list[Blob], origin: np.ndarray, W: int, near_y: float) -> list[Blob]:
        near = [d for d in dashes if d.center[1] >= near_y]
        if not near:
            return []
        prev_near = self._prev_path[1] if self._prev_path is not None and len(self._prev_path) > 1 else None
        hint = prev_near if prev_near is not None else origin
        starts = sorted(near, key=lambda d: np.hypot(*(d.center - hint)))[:4]
        best, best_score = [], -1e9
        for s in starts:
            chain = self._grow_chain(s, dashes, origin, W)
            # prefer the chain the car is on: it starts close to the car (or to last frame's line)
            start_dist = np.hypot(*(s.center - hint)) / W
            score = min(len(chain), 6) - self.cfg.start_dist_weight * start_dist
            if prev_near is not None and self._frames_since_good <= self.cfg.hold_frames:
                score -= 4.0 * self._dist_to_path(s.center, self._prev_path) / W
            if score > best_score:
                best, best_score = chain, score
        return best

    def _grow_chain(self, start: Blob, dashes: list[Blob], origin: np.ndarray, W: int) -> list[Blob]:
        cfg = self.cfg
        u = start.direction if np.dot(start.direction, start.center - origin) >= 0 else -start.direction
        if start.length < 1.5 * start.width:  # a dot has no direction: point away from the car
            u = _unit(start.center - origin)
        chain, used, cur = [start], {id(start)}, start
        max_gap = cfg.link_max_gap * W
        while True:
            best, best_cost = None, 1e9
            for d in dashes:
                if id(d) in used:
                    continue
                v = d.center - cur.center
                dist = float(np.hypot(*v))
                if dist < 2 or dist > max_gap:
                    continue
                ang = _angle_between(v, u)
                if ang > cfg.link_max_angle_deg:
                    continue
                # dashes have real gaps between them; pieces of a broken solid line almost touch
                gap = dist - 0.5 * (cur.length + d.length)
                if gap < max(2.0, cfg.dash_min_gap * min(cur.length, d.length)):
                    continue
                # a long dash must also point along the link (dashes of one line are aligned)
                if d.length >= 2 * d.width:
                    a2 = _angle_between(v, d.direction)
                    if min(a2, 180 - a2) > cfg.link_max_angle_deg:
                        continue
                cost = dist * (1 + ang / 30.0)
                if cost < best_cost:
                    best, best_cost = d, cost
            if best is None:
                return chain
            v = _unit(best.center - cur.center)
            d_dir = best.direction if np.dot(best.direction, v) >= 0 else -best.direction
            u = _unit(v + (d_dir if best.length >= 1.5 * best.width else v))
            chain.append(best)
            used.add(id(best))
            cur = best

    def _chain_to_path(self, chain: list[Blob], H: int) -> list[np.ndarray]:
        pts = []
        for i, d in enumerate(chain):
            nxt = chain[i + 1].center if i + 1 < len(chain) else d.center + d.direction
            prv = chain[i - 1].center if i > 0 else d.center - (nxt - d.center)
            u = _unit(nxt - prv)
            half = 0.5 * d.length * (u if d.length >= 1.5 * d.width else 0)
            pts += [d.center - half, d.center + half] if d.length >= 1.5 * d.width else [d.center]
        # extend the line from the first dash down to the bottom of the image (cosmetic + offset)
        first, second = pts[0], pts[1] if len(pts) > 1 else pts[0]
        back = _unit(first - second)
        if back[1] > 0.5:
            t = min((H - 1 - first[1]) / back[1], 0.35 * H)
            pts.insert(0, first + back * t)
        return pts

    # ------------------------------------------------------------ edge fallback
    def _edges_path(self, mask, y0, origin, W, H) -> list[np.ndarray] | None:
        """Walk up the image row by row; center = midway between the nearest line pixels left and right."""
        x = (self._prev_path[0][0] if self._prev_path is not None and self._frames_since_good <= 2
             else origin[0])
        horizon = y0 - 0.05 * H
        pts, misses, both = [], 0, 0
        for y in range(H - 1, y0 + int(0.1 * (H - y0)), -4):
            row = mask[y - y0]
            xi = int(np.clip(x, 0, W - 1))
            left = np.flatnonzero(row[:xi])
            right = np.flatnonzero(row[xi:])
            lx = left[-1] if left.size else None
            rx = xi + right[0] if right.size else None
            depth = max(1.0, y - horizon)
            if lx is not None and rx is not None:
                half = (rx - lx) / 2
                if half < 0.03 * W:  # both hits on the same line
                    misses += 1
                    continue
                r = half / depth
                self._half_width_ratio = r if self._half_width_ratio is None else 0.9 * self._half_width_ratio + 0.1 * r
                x = (lx + rx) / 2
                both += 1
            elif self._half_width_ratio is not None and (lx is not None or rx is not None):
                half = self._half_width_ratio * depth
                x = lx + half if lx is not None else rx - half
            else:
                misses += 1
                if misses > 6:
                    break
                continue
            pts.append(np.array([x, float(y)]))
        # trust it only if both edges were really seen on several rows (not one line followed alone)
        if len(pts) < 5 or both < max(3, len(pts) // 3):
            return None
        return pts

    @staticmethod
    def _dist_to_path(p: np.ndarray, path: list[np.ndarray]) -> float:
        return float(min(np.hypot(*(p - q)) for q in path))
