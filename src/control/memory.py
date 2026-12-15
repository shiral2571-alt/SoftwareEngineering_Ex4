"""Path memory: remember the middle line seen ahead and move it with the car (dead reckoning).

Why: just before a hairpin the camera sees the whole bend; once the car turns into it, the camera
looks off the board and sees almost nothing (car tests on the pink board, 2026-12-15). Following only
the current frame, the car forgot the bend it had just seen. With memory it keeps following the
remembered line until the camera sees the road clearly again.

How:
- Every frame the remembered points are moved by the car's own motion, estimated from the commands
  sent (kinematic bicycle model: speed_full h/s at Speed 100 %, wheelbase, max_steer_deg, the car's
  steer strength and dead zone, the command latency and a lag on speed changes).
- A clear view (DASHED) replaces the near part of the memory; remembered points beyond the far end
  of what is seen now are kept when they continue it.
- When the view is unclear (EDGES, HOLD, LOST) and the memory still has line ahead, the memory is
  used (mode MEMORY). After memory_max_dist (h) of driving without a clear view it is dropped.

Floor coordinates as in the detector: X to the right, Z ahead, from the camera, in camera heights (h).
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import replace

import numpy as np

from src.config import ControlConfig
from src.vision.lane_detector import DASHED, EDGES, LOST, LaneResult

MEMORY = "memory"
STRAIGHT = 50.0


class PathMemory:
    def __init__(self, cfg: ControlConfig):
        self.cfg = cfg
        self.reset()

    def reset(self) -> None:
        self.points: np.ndarray | None = None  # remembered middle line, nearest first
        self.unconfirmed = 0.0  # h driven since the last clear view
        self._commands: deque = deque([(STRAIGHT, 0.0)] * max(0, self.cfg.odo_latency_frames))
        self._speed = 0.0  # estimated real speed, h/s (follows the command with a lag)
        self._turn_budget = 0.0  # rad the remembered line may still be continued around a bend

    # ------------------------------------------------------------ motion
    def _wheel_angle(self, wheel: float) -> float:
        """Real wheel angle (rad, + = right) for a Wheel % command, with dead zone and weak side."""
        cfg = self.cfg
        off = abs(wheel - STRAIGHT)
        dz = max(0.0, min(cfg.steer_min, 49.0))
        eff = 0.0 if off <= dz else (off - dz) / (50.0 - dz) * 50.0
        strength = cfg.steer_strength_right if wheel > STRAIGHT else cfg.steer_strength_left
        return math.radians(math.copysign(eff, wheel - STRAIGHT) / 50.0 * cfg.max_steer_deg * strength)

    def move(self, wheel: float, speed: float, dt: float) -> tuple[float, float, float]:
        """Account for one frame of driving with the command just sent; returns the camera's motion
        (dx, dz, d_heading) in the old camera frame, and moves the remembered points."""
        cfg = self.cfg
        self._commands.append((wheel, speed))
        wheel, speed = self._commands.popleft()  # the command that acts now (latency)
        target = speed / 100.0 * cfg.odo_speed_full
        self._speed += (target - self._speed) * min(1.0, dt / max(cfg.odo_speed_time, 1e-6))
        v = self._speed
        d_th = v / cfg.wheelbase * math.tan(self._wheel_angle(wheel)) * dt  # + = turning right
        s = v * dt
        # rear-axle motion in the old axle frame (x right, z ahead)
        tx, tz = s * math.sin(d_th / 2), s * math.cos(d_th / 2)
        if self.points is not None and len(self.points):
            self.points = self._transform(self.points, tx, tz, d_th)
            self.unconfirmed += abs(s)
        return tx, tz, d_th

    def _transform(self, pts: np.ndarray, tx: float, tz: float, d_th: float) -> np.ndarray:
        ca = self.cfg.camera_ahead
        px, pz = pts[:, 0] - tx, pts[:, 1] + ca - tz  # axle frame, relative to the new axle position
        c, s = math.cos(d_th), math.sin(d_th)
        x_new = px * c - pz * s
        z_new = px * s + pz * c
        return np.stack([x_new, z_new - ca], axis=1)

    # ------------------------------------------------------------ memory
    def update(self, lane: LaneResult) -> LaneResult:
        """Merge what is seen now with the memory; returns the lane to drive by."""
        cfg = self.cfg
        if not cfg.memory:
            return lane
        seen = np.asarray(lane.path_ground, float) if lane.found else np.zeros((0, 2))
        if lane.mode == DASHED and len(seen) >= 2:
            self.points = self._merge(seen)
            self.unconfirmed = 0.0
            self._turn_budget = math.radians(cfg.memory_extend_turn)
            return lane
        self._trim()
        if (self.points is not None and len(self.points) >= 3 and self.unconfirmed <= cfg.memory_max_dist
                and self._ahead_length() < cfg.memory_extend and self._turn_budget > 0):
            # the camera cannot see around a sharp bend: keep the bend going (it stays in memory)
            self.points, turned = self._extend(self.points, self._turn_budget)
            self._turn_budget -= abs(turned)
        if self._usable() and not (lane.mode == EDGES and self._agrees(seen)):
            pts = self.points
            path = [lane.to_image(p) for p in pts if p[1] > 0.05]
            return replace(lane, path_ground=[tuple(map(float, p)) for p in pts], path=path, mode=MEMORY,
                           confidence=0.4)
        if self.unconfirmed > cfg.memory_max_dist:
            self.points = None
        return lane

    def _merge(self, seen: np.ndarray) -> np.ndarray:
        """What is seen now, continued by remembered points beyond its far end (if they connect)."""
        if self.points is None or len(self.points) < 2:
            return seen
        mem = self.points
        end = seen[-1]
        d = np.hypot(mem[:, 0] - end[0], mem[:, 1] - end[1])
        k = int(np.argmin(d))
        if d[k] > self.cfg.memory_join or k >= len(mem) - 1:
            return seen
        rest = mem[k + 1:]
        # keep only remembered points that lie further along than the seen end
        rest = rest[np.hypot(rest[:, 0] - end[0], rest[:, 1] - end[1]) > 0.2]
        return np.vstack([seen, rest]) if len(rest) else seen

    def _agrees(self, seen: np.ndarray) -> bool:
        """Does a solid-line (EDGES) path start where the remembered line is? (Then trust what is seen.)"""
        if len(seen) < 2:
            return False
        near = seen[seen[:, 1] <= 3.0]
        if not len(near):
            return False
        d = [float(np.min(np.hypot(self.points[:, 0] - q[0], self.points[:, 1] - q[1]))) for q in near]
        return float(np.mean(d)) <= self.cfg.memory_join

    def _ahead_length(self) -> float:
        ahead = self.points[self.points[:, 1] > 0.3] if self.points is not None else np.zeros((0, 2))
        return float(np.hypot(*np.diff(ahead, axis=0).T).sum()) if len(ahead) >= 2 else 0.0

    def _extend(self, pts: np.ndarray, budget: float) -> tuple[np.ndarray, float]:
        """Continue the remembered line past its far end with its last curvature, memory_extend h long,
        turning at most `budget` rad more. Returns (points, how much it turned)."""
        cfg = self.cfg
        if cfg.memory_extend <= 0 or len(pts) < 3:
            return pts, 0.0
        seg = np.diff(pts, axis=0)
        length = np.hypot(seg[:, 0], seg[:, 1])
        ok = length > 1e-6
        seg, length = seg[ok], length[ok]
        if len(seg) < 2:
            return pts, 0.0
        head = np.unwrap(np.arctan2(seg[:, 0], seg[:, 1]))
        # curvature over the last ~1 h of the remembered line
        s = np.cumsum(length[::-1])
        n = max(2, int(np.searchsorted(s, 1.0)) + 1)
        n = min(n, len(head))
        k = (head[-1] - head[-n]) / max(float(length[-n + 1:].sum()), 1e-6) if n > 1 else 0.0
        step = 0.25
        max_turn = budget
        out, p, h, turned = [], pts[-1].copy(), float(head[-1]), 0.0
        for _ in range(int(cfg.memory_extend / step)):
            dh = k * step
            if abs(turned + dh) > max_turn:
                dh = 0.0
            h += dh
            turned += dh
            p = p + step * np.array([math.sin(h), math.cos(h)])
            out.append(p.copy())
        return (np.vstack([pts, np.array(out)]) if out else pts), turned

    def _trim(self) -> None:
        """Forget remembered points the car has passed."""
        if self.points is None:
            return
        ahead = np.nonzero(self.points[:, 1] > -self.cfg.camera_ahead)[0]
        self.points = self.points[ahead[0]:] if len(ahead) else None

    def _usable(self) -> bool:
        if self.points is None or self.unconfirmed > self.cfg.memory_max_dist:
            return False
        ahead = self.points[self.points[:, 1] > 0.3]
        if len(ahead) < 2:
            return False
        length = float(np.hypot(*np.diff(ahead, axis=0).T).sum())
        return length >= self.cfg.memory_min_ahead
