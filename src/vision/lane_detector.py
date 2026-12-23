"""Find the dashed middle line in an FPV frame (SRS FR-7 .. FR-10).

How it works (classic computer vision, no training needed):

1. **Bird's-eye view.** The floor is flat and the camera is fixed, so each image pixel below the
   horizon maps to one point on the floor. We warp the image to a top-down view of the floor in
   front of the car. Distances are in units of the camera's height above the floor (h).
   In this view a dash has the same size near and far, the road has a constant width,
   and angles are real angles, which makes everything below simpler and more reliable.
2. **Line pixels.** A morphological "black-hat" finds dark lines on a light board, a "top-hat"
   finds light lines on a dark mat, so the line color does not matter (FR-8a).
3. **Blobs.** Short blobs of dash size are **dashes**; long blobs are **solid lines**.
4. **Chain.** Dashes are linked into chains: each next dash must be about one dash period further,
   in the direction the chain is going. Each chain is scored: it should start near the car (or
   near last frame's line), be long, have solid lines about half a road width to its sides
   (only the middle line has that), and must not run on top of a solid line.
5. **Fallback** (FR-10): no chain, but a solid line is visible: the middle line is half a road width
   from it, on the car's side.
6. **Hold, then lost** (FR-9): keep the last good line for a few frames, then report "lost".

The result is the middle line on the floor (`path_ground`, for control) and in the image (`path`,
for drawing), both ordered from the car outward.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import cv2
import numpy as np

from src.config import VisionConfig

DASHED, EDGES, HOLD, LOST = "dashed", "edges", "hold", "lost"


def _unit(v) -> np.ndarray:
    v = np.asarray(v, float)
    n = float(np.hypot(v[0], v[1]))
    return v / n if n > 1e-9 else np.array([0.0, 1.0])


def _angle_between(a, b) -> float:
    c = float(np.clip(np.dot(_unit(a), _unit(b)), -1.0, 1.0))
    return math.degrees(math.acos(c))


class Ground:
    """Pinhole camera looking at a flat floor. Ground point (X, Z): X to the right, Z ahead, in h."""

    def __init__(self, cfg: VisionConfig, width: int, height: int):
        self.cx, self.yh, self.f = cfg.camera_x * width, cfg.horizon * height, cfg.focal * width
        self.zmin = self.f / (height - self.yh)  # floor distance seen at the bottom image row
        self.ppu, self.bx, self.bz = cfg.bev_ppu, cfg.bev_x, cfg.bev_z
        img_to_ground = np.array([[1, 0, -self.cx], [0, 0, self.f], [0, 1, -self.yh]], float)
        ground_to_bev = np.array([[self.ppu, 0, self.bx * self.ppu], [0, -self.ppu, self.bz * self.ppu], [0, 0, 1]])
        self.img_to_bev = ground_to_bev @ img_to_ground
        self.bev_size = (int(2 * self.bx * self.ppu), max(1, int((self.bz - self.zmin) * self.ppu)))

    def bev_to_ground(self, u, v) -> np.ndarray:
        return np.array([u / self.ppu - self.bx, self.bz - v / self.ppu])

    def ground_to_bev(self, p) -> tuple[int, int]:
        return int(round((p[0] + self.bx) * self.ppu)), int(round((self.bz - p[1]) * self.ppu))

    def ground_to_image(self, p) -> tuple[float, float]:
        z = max(float(p[1]), 1e-3)
        return self.cx + self.f * p[0] / z, self.yh + self.f / z


@dataclass
class Blob:
    center: np.ndarray  # ground (X, Z)
    direction: np.ndarray  # unit vector along the long side, ground coords
    length: float  # h
    width: float  # h
    contour: np.ndarray  # bird's-eye pixel contour


@dataclass
class LaneResult:
    path: list[tuple[float, float]]  # middle line in original image pixels, nearest first
    path_ground: list[tuple[float, float]]  # middle line on the floor (X right, Z ahead) in h, nearest first
    mode: str  # dashed | edges | hold | lost
    confidence: float  # 0..1
    surface: str  # board | mat
    origin: tuple[float, float]  # the car's position in the image (bottom center)
    frame_size: tuple[int, int]  # (width, height) of the original frame
    roi_top_y: int  # furthest image row that is analyzed (original pixels)
    num_dashes: int = 0
    camera: tuple[float, float, float] = (0.0, 0.0, 1.0)  # (cx, horizon_y, focal) in original pixels
    debug: dict = field(default_factory=dict)
    solids: list = field(default_factory=list)  # solid lines on the floor, each an (N, 2) array of (X, Z) in h
    dashes: list = field(default_factory=list)  # centers of all dash-like marks on the floor, (X, Z) in h

    @property
    def found(self) -> bool:
        return self.mode != LOST and len(self.path_ground) >= 2

    def to_image(self, p) -> tuple[float, float]:
        """Floor point (X, Z) -> original image pixel."""
        cx, yh, f = self.camera
        z = max(float(p[1]), 1e-3)
        return cx + f * p[0] / z, yh + f / z


class LaneDetector:
    def __init__(self, cfg: VisionConfig):
        self.cfg = cfg
        self._ground: Ground | None = None
        self._ground_size: tuple[int, int] | None = None
        self._prev: list[np.ndarray] | None = None  # last good ground path
        self._since_good = 10**6
        self._brightness = None
        self._jump_frames = 0  # frames in a row with a line far from the previous one

    def reset(self) -> None:
        self.__init__(self.cfg)

    # ------------------------------------------------------------------ public
    def detect(self, frame: np.ndarray) -> LaneResult:
        cfg = self.cfg
        h0, w0 = frame.shape[:2]
        scale = cfg.work_width / w0
        W, H = cfg.work_width, max(2, int(round(h0 * scale)))
        if self._ground_size != (W, H):
            self._ground, self._ground_size = Ground(cfg, W, H), (W, H)
        g = self._ground
        img = cv2.resize(frame, (W, H), interpolation=cv2.INTER_AREA)

        bev, valid = self._warp(img, g)
        gray = cv2.cvtColor(bev, cv2.COLOR_BGR2GRAY)
        surface = self._surface(bev, valid)
        mask = self._line_mask(gray, bev, valid, surface)
        self._road_width = cfg.road_width_board if surface == "board" else cfg.road_width_mat
        self._period = cfg.dash_period_board if surface == "board" else cfg.dash_period_mat
        dashes, edges = self._blobs(mask, g)
        edge_mask = np.zeros_like(mask)
        if edges:
            cv2.drawContours(edge_mask, [e.contour for e in edges], -1, 255, cv2.FILLED)

        path, mode, conf = None, LOST, 0.0
        chain = self._best_chain(dashes, edge_mask, g)
        if len(chain) >= cfg.min_dashes:
            path, mode = self._chain_path(chain, g), DASHED
            conf = min(1.0, 0.4 + 0.12 * len(chain))
        else:
            chain = []
            path = self._edge_path(edges, mask, g)
            if path is not None:
                mode, conf = EDGES, 0.5

        if path is not None and self._is_jump(path):
            self._jump_frames += 1
            if self._jump_frames < cfg.jump_confirm_frames:  # not convinced yet: keep the previous line
                path, mode, chain = self._prev, HOLD, []
                conf = 0.3
                self._since_good += 1
            else:
                self._jump_frames = 0
        elif path is not None:
            self._jump_frames = 0

        if path is not None and mode != HOLD:
            self._prev, self._since_good = path, 0
        elif path is None:
            self._since_good += 1
            if self._prev is not None and self._since_good <= cfg.hold_frames:
                path, mode = self._prev, HOLD
                conf = 0.3 * (1 - self._since_good / (cfg.hold_frames + 1))

        path = path or []
        inv = 1.0 / scale
        image_path = [(x * inv, y * inv) for x, y in (g.ground_to_image(p) for p in path)]
        return LaneResult(
            path=image_path,
            path_ground=[(float(p[0]), float(p[1])) for p in path],
            mode=mode,
            confidence=conf,
            surface=surface,
            origin=(g.cx * inv, float(h0)),
            frame_size=(w0, h0),
            roi_top_y=int((g.yh + g.f / cfg.bev_z) * inv),
            num_dashes=len(chain),
            camera=(g.cx * inv, g.yh * inv, g.f * inv),
            debug={"bev": bev, "mask": mask, "edge_mask": edge_mask, "ground": g,
                   "chain": [d.contour for d in chain],
                   "chain_centers": [d.center.copy() for d in chain]},
            solids=[q for q in (self._trace(e, mask, g) for e in sorted(edges, key=lambda e: -e.length)[:4])
                    if len(q) >= 4],
            dashes=[d.center.copy() for d in dashes],
        )

    # ------------------------------------------------------------ bird's-eye view
    @staticmethod
    def _warp(img: np.ndarray, g: Ground) -> tuple[np.ndarray, np.ndarray]:
        bev = cv2.warpPerspective(img, g.img_to_bev, g.bev_size, flags=cv2.INTER_LINEAR)
        ones = np.full(img.shape[:2], 255, np.uint8)
        valid = cv2.warpPerspective(ones, g.img_to_bev, g.bev_size, flags=cv2.INTER_NEAREST)
        return bev, valid

    def _surface(self, bev: np.ndarray, valid: np.ndarray) -> str:
        """Board or mat, from the median brightness of the floor view (smoothed over frames).

        The mat is dark (brightness ~50); a white board is much brighter even when the camera
        makes it look grey (~115-160), and so is the floor around a board. The lines themselves
        are a small part of the view, so they hardly move the median."""
        cfg = self.cfg
        if cfg.track in ("board", "mat"):
            return cfg.track
        v = cv2.cvtColor(bev, cv2.COLOR_BGR2HSV)[:, :, 2][valid > 0]
        if v.size:
            med = float(np.median(v))
            self._brightness = med if self._brightness is None else 0.9 * self._brightness + 0.1 * med
        return "board" if (self._brightness or 255.0) > cfg.auto_bright_threshold else "mat"

    def _line_mask(self, gray, bev, valid, surface) -> np.ndarray:
        cfg = self.cfg
        g = gray.copy()
        if (valid == 0).any():  # fill outside the camera view with the floor color: no fake edges
            vals = gray[valid > 0]
            g[valid == 0] = int(np.median(vals)) if vals.size else 128
        k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (cfg.line_kernel, cfg.line_kernel))
        op = cv2.MORPH_BLACKHAT if surface == "board" else cv2.MORPH_TOPHAT
        resp = cv2.morphologyEx(g, op, k)
        mask = (resp > cfg.min_line_contrast).astype(np.uint8) * 255
        if surface == "mat":  # mat lines are white: drop colored decorations (yellow paint, grass, red curbs)
            sat = cv2.cvtColor(bev, cv2.COLOR_BGR2HSV)[:, :, 1]
            mask[sat > cfg.mat_max_saturation] = 0
        mask[cv2.erode(valid, np.ones((3, 3), np.uint8)) == 0] = 0
        return cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((2, 2), np.uint8))

    def _blobs(self, mask: np.ndarray, g: Ground) -> tuple[list[Blob], list[Blob]]:
        cfg = self.cfg
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        dashes, edges = [], []
        for c in contours:
            area = cv2.contourArea(c) + 0.5 * cv2.arcLength(c, True)  # count border pixels too
            if area < 4:
                continue
            (cu, cv), (rw, rh), ang = cv2.minAreaRect(c)
            length, width = max(rw, rh) / g.ppu, max(1.0, min(rw, rh)) / g.ppu
            box = cv2.boxPoints(((cu, cv), (rw, rh), ang))
            e1, e2 = box[1] - box[0], box[2] - box[1]
            e = e1 if np.hypot(*e1) >= np.hypot(*e2) else e2
            direction = _unit([e[0], -e[1]])  # bird's-eye v axis points backward
            blob = Blob(g.bev_to_ground(cu, cv), direction, length, width, c)
            fill = area / (max(rw, 1.0) * max(rh, 1.0))
            if length >= cfg.edge_min_length:
                edges.append(blob)
            elif (cfg.dash_min_length <= length <= cfg.dash_max_length
                  and cfg.dash_min_width <= width <= cfg.dash_max_width
                  and fill >= cfg.dash_min_fill):
                dashes.append(blob)
        return dashes, edges

    # ------------------------------------------------------------ dash chains
    def _recent(self) -> bool:
        return self._prev is not None and self._since_good <= self.cfg.hold_frames

    def _hint(self, g: Ground) -> np.ndarray:
        """Where we expect the middle line to start: last frame's line, else straight ahead."""
        z0 = g.zmin + 1.5
        if self._recent():
            return min(self._prev, key=lambda p: abs(p[1] - z0))
        return np.array([0.0, z0])

    def _best_chain(self, dashes: list[Blob], edge_mask: np.ndarray, g: Ground) -> list[Blob]:
        cfg = self.cfg
        near = [d for d in dashes if d.center[1] <= cfg.start_max_z]
        if not near:
            return []
        hint = self._hint(g)
        k = int(0.6 * g.ppu) | 1
        on_edge = cv2.dilate(edge_mask, np.ones((k, k), np.uint8))
        best, best_score = [], -1e9
        for s in sorted(near, key=lambda d: np.hypot(*(d.center - hint)))[:5]:
            chain = self._grow(s, dashes)
            score = float(min(len(chain), 8))
            score -= cfg.start_dist_weight * float(np.hypot(*(chain[0].center - hint)))
            score += cfg.side_weight * self._side_support(chain, edge_mask, g)
            score -= cfg.on_edge_weight * float(np.mean([self._px(on_edge, g, d.center) for d in chain]))
            if self._recent():
                score -= 0.5 * float(np.mean([min(np.hypot(*(d.center - p)) for p in self._prev) for d in chain]))
            if score > best_score:
                best, best_score = chain, score
        return best

    def _is_jump(self, path: list[np.ndarray]) -> bool:
        """Is this line far (sideways) from the line followed in the last frames?"""
        if not self._recent() or len(self._prev) < 2:
            return False
        near = [p for p in path if p[1] <= 5.0] or path[:3]
        prev = np.asarray(self._prev)
        dist = np.mean([float(np.min(np.hypot(prev[:, 0] - p[0], prev[:, 1] - p[1]))) for p in near])
        return bool(dist > self.cfg.jump_distance)

    def _forward(self, d: Blob) -> np.ndarray:
        """The dash's direction, pointing the way the car is going."""
        u = d.direction
        if abs(u[1]) >= 0.3:
            return u if u[1] >= 0 else -u
        # a dash across the view: keep last frame's turning direction, else point away from the car
        ref = _unit(self._prev[-1] - self._prev[0]) if self._recent() and len(self._prev) > 1 else d.center
        return u if np.dot(u, ref) >= 0 else -u

    def _grow(self, start: Blob, dashes: list[Blob]) -> list[Blob]:
        u = self._forward(start)
        fwd = self._extend(start, u, dashes, {id(start)})
        back = self._extend(start, -u, dashes, {id(start)} | {id(d) for d in fwd})
        return back[::-1] + [start] + fwd

    def _extend(self, start: Blob, u: np.ndarray, dashes: list[Blob], used: set) -> list[Blob]:
        cfg = self.cfg
        out, cur, used = [], start, set(used)
        dmin, dmax = cfg.link_min_periods * self._period, cfg.link_max_periods * self._period
        while True:
            best, best_cost = None, 1e9
            for d in dashes:
                if id(d) in used:
                    continue
                v = d.center - cur.center
                dist = float(np.hypot(*v))
                if not dmin <= dist <= dmax:
                    continue
                ang = _angle_between(v, u)
                if ang > cfg.link_max_angle_deg:
                    continue
                if d.length >= 2.5 * d.width:  # an elongated dash must point along the line
                    a2 = _angle_between(v, d.direction)
                    if min(a2, 180 - a2) > cfg.link_max_angle_deg:
                        continue
                if dist - 0.5 * (cur.length + d.length) < 0.15:  # dashes have real gaps between them
                    continue
                cost = dist * (1 + ang / 20.0)
                if cost < best_cost:
                    best, best_cost = d, cost
            if best is None:
                return out
            v = _unit(best.center - cur.center)
            dd = best.direction if np.dot(best.direction, v) >= 0 else -best.direction
            u = _unit(v + dd) if best.length >= 2.5 * best.width else v
            out.append(best)
            used.add(id(best))
            cur = best

    def _side_support(self, chain: list[Blob], edge_mask: np.ndarray, g: Ground) -> float:
        """0..1: how often a solid line is found about half a road width to the left / right."""
        half = 0.5 * self._road_width
        hits = 0
        for d in chain:
            n = np.array([-d.direction[1], d.direction[0]])
            for side in (-1, 1):
                if any(self._px(edge_mask, g, d.center + side * t * n) for t in np.linspace(0.6 * half, 1.4 * half, 7)):
                    hits += 1
        return hits / (2 * len(chain))

    @staticmethod
    def _px(mask: np.ndarray, g: Ground, p) -> bool:
        u, v = g.ground_to_bev(p)
        return 0 <= v < mask.shape[0] and 0 <= u < mask.shape[1] and mask[v, u] > 0

    def _chain_path(self, chain: list[Blob], g: Ground) -> list[np.ndarray]:
        pts = []
        for i, d in enumerate(chain):
            nxt = chain[i + 1].center if i + 1 < len(chain) else d.center + (d.center - chain[i - 1].center)
            prv = chain[i - 1].center if i > 0 else d.center - (nxt - d.center)
            u = _unit(nxt - prv)
            pts += [d.center - 0.5 * d.length * u, d.center + 0.5 * d.length * u]
        return self._extend_to_car(pts, g)

    @staticmethod
    def _extend_to_car(pts: list[np.ndarray], g: Ground) -> list[np.ndarray]:
        """Continue the line backward to the bottom of the image (nearest visible floor)."""
        first, second = pts[0], pts[min(1, len(pts) - 1)]
        back = _unit(first - second)
        if back[1] < -0.3 and first[1] > g.zmin:
            t = min((first[1] - g.zmin) / -back[1], 3.0)
            pts = [first + back * t] + pts
        return pts

    # ------------------------------------------------------------ fallback: solid lines
    def _edge_path(self, edges: list[Blob], mask: np.ndarray, g: Ground) -> list[np.ndarray] | None:
        """Middle line = the nearest solid line, shifted half a road width toward the car."""
        best, best_d = None, 1e9
        for e in edges:
            if e.width > self.cfg.edge_max_bend:  # strongly curved in view: too unreliable to offset
                continue
            pts = self._centerline(e, mask, g)
            if len(pts) < 3:
                continue
            d = min(np.hypot(*p) for p in pts)
            if d < best_d:
                best, best_d = pts, d
        if best is None:
            return None
        half = 0.5 * self._road_width
        out = []
        for i, p in enumerate(best):
            t = _unit(best[min(i + 1, len(best) - 1)] - best[max(i - 1, 0)])
            n = np.array([-t[1], t[0]])
            n = n if np.dot(-p, n) >= 0 else -n  # toward the car
            out.append(p + half * n)
        return self._extend_to_car(out, g)

    @staticmethod
    def _trace(e: Blob, mask: np.ndarray, g: Ground, cell: float = 0.2, step: float = 0.4) -> np.ndarray:
        """Points along a solid line of any shape (also around a corner), one end to the other.

        The line's pixels are put into small cells; walking from cell to cell gives the distance along the line."""
        x0, y0, w, h = cv2.boundingRect(e.contour)
        blob = np.zeros((h, w), np.uint8)
        cv2.drawContours(blob, [e.contour], -1, 255, cv2.FILLED, offset=(-x0, -y0))
        vs, us = np.nonzero(blob & mask[y0:y0 + h, x0:x0 + w])
        if us.size < 5:
            return np.empty((0, 2))
        P = np.stack([(us + x0) / g.ppu - g.bx, g.bz - (vs + y0) / g.ppu], axis=1)
        keys, idx = np.unique(np.floor(P / cell).astype(int), axis=0, return_inverse=True)
        idx = idx.reshape(-1)
        cells = {tuple(k): i for i, k in enumerate(keys)}

        def walk(start: int) -> np.ndarray:
            dist = np.full(len(keys), -1.0)
            dist[start], todo = 0.0, [start]
            for i in todo:  # breadth first
                a, b = keys[i]
                for da in (-1, 0, 1):
                    for db in (-1, 0, 1):
                        j = cells.get((a + da, b + db))
                        if j is not None and dist[j] < 0:
                            dist[j] = dist[i] + cell * math.hypot(da, db)
                            todo.append(j)
            return dist

        along = walk(int(np.argmax(walk(0))))[idx]  # from the far end of the line
        bins = (along / step).astype(int)
        return np.array([P[bins == b].mean(axis=0) for b in range(bins.max() + 1) if (bins == b).sum() >= 2])

    @staticmethod
    def _centerline(e: Blob, mask: np.ndarray, g: Ground) -> list[np.ndarray]:
        """Points along a solid line, from near to far."""
        blob = np.zeros_like(mask)
        cv2.drawContours(blob, [e.contour], -1, 255, cv2.FILLED)
        vs, us = np.nonzero(blob & mask)
        if us.size < 5:
            return []
        P = np.stack([us / g.ppu - g.bx, g.bz - vs / g.ppu], axis=1)
        axis = e.direction if e.direction[1] >= 0 else -e.direction
        s = P @ axis
        bins = np.arange(s.min(), s.max() + 0.5, 0.5)
        pts = []
        for a, b in zip(bins[:-1], bins[1:]):
            sel = (s >= a) & (s < b)
            if sel.sum() >= 2:
                pts.append(P[sel].mean(axis=0))
        if pts and np.hypot(*pts[-1]) < np.hypot(*pts[0]):  # along the line, nearest end first
            pts.reverse()
        return pts
