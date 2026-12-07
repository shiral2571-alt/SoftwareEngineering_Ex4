"""Turn the detected middle line into Wheel and Speed commands (SRS FR-11 .. FR-13).

Pure-pursuit style: pick a target point on the middle line a fixed distance ahead of the car
and steer toward it. The further the target is to the side, the more we turn and the slower we go.

Wheel: 0 % = full left, 50 % = straight, 100 % = full right.
Speed: 0 % = stop, 100 % = maximum allowed. No reverse.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from src.config import ControlConfig
from src.vision.lane_detector import LaneResult

STRAIGHT = 50.0


@dataclass
class Command:
    wheel: float  # %
    speed: float  # %
    target: tuple[float, float] | None = None  # target point in image coords (for the overlay)
    angle_deg: float = 0.0  # angle from straight ahead to the target, + = right


def target_point(path: list[tuple[float, float]], origin: tuple[float, float], distance: float):
    """First point on the path that is at least `distance` pixels from the origin (else the last point)."""
    o = np.asarray(origin)
    for p in path:
        if np.hypot(p[0] - o[0], p[1] - o[1]) >= distance:
            return p
    return path[-1] if path else None


class Controller:
    def __init__(self, cfg: ControlConfig):
        self.cfg = cfg
        self._prev_angle = 0.0
        self._lost_time = 0.0

    def reset(self) -> None:
        self._prev_angle = 0.0
        self._lost_time = 0.0

    def update(self, lane: LaneResult, dt: float) -> Command:
        cfg = self.cfg
        if not lane.found:
            self._lost_time += dt
            speed = 0.0 if self._lost_time >= cfg.stop_after_lost else cfg.lost_speed
            return Command(wheel=STRAIGHT, speed=speed, angle_deg=0.0)
        self._lost_time = 0.0

        h = lane.frame_size[1]
        target = target_point(lane.path, lane.origin, cfg.lookahead * h)
        dx = target[0] - lane.origin[0]
        dy = lane.origin[1] - target[1]
        angle = math.degrees(math.atan2(dx, max(dy, 1e-6)))

        d_angle = angle - self._prev_angle
        self._prev_angle = angle
        offset = cfg.steer_gain * angle + cfg.steer_damping * d_angle
        offset = float(np.clip(offset, -cfg.max_wheel_offset, cfg.max_wheel_offset))
        wheel = STRAIGHT + offset

        speed = cfg.max_speed - cfg.speed_per_wheel * abs(offset)
        speed = float(np.clip(speed, cfg.min_speed, cfg.max_speed))
        if lane.mode != "dashed":  # less sure where the line is: be careful
            speed = min(speed, cfg.min_speed)
        return Command(wheel=round(wheel, 1), speed=round(speed, 1), target=target, angle_deg=angle)
