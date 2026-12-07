"""Turn the detected middle line into Wheel and Speed commands (SRS FR-11 .. FR-13).

Pure pursuit: pick a target point on the middle line a fixed distance ahead (on the floor, in camera
heights h) and steer the wheels so the car drives a circular arc through it:
    wheel angle = atan(2 * wheelbase * sideways / distance^2), measured from the rear axle.
The bird's-eye view of the detector makes these real floor distances. The more we turn, the slower we go.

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
    target: tuple[float, float] | None = None  # target point in image pixels (for the overlay)
    angle_deg: float = 0.0  # angle on the floor from straight ahead to the target, + = right


def target_point(path: list[tuple[float, float]], origin: tuple[float, float], distance: float):
    """First point on the path that is at least `distance` from the origin (else the last point)."""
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

        tx, tz = target_point(lane.path_ground, (0.0, 0.0), cfg.lookahead)
        angle = math.degrees(math.atan2(tx, max(tz, 1e-6)))
        target = lane.to_image((tx, tz))

        # pure pursuit from the rear axle (the camera is camera_ahead in front of it)
        z_axle = tz + cfg.camera_ahead
        steer = math.degrees(math.atan(2 * cfg.wheelbase * tx / max(tx * tx + z_axle * z_axle, 1e-6)))
        d_angle = angle - self._prev_angle
        self._prev_angle = angle
        offset = cfg.steer_gain * steer / cfg.max_steer_deg * 50.0 + cfg.steer_damping * d_angle
        offset = float(np.clip(offset, -cfg.max_wheel_offset, cfg.max_wheel_offset))
        wheel = STRAIGHT + offset

        speed = cfg.max_speed - cfg.speed_per_wheel * abs(offset)
        speed = float(np.clip(speed, cfg.min_speed, cfg.max_speed))
        if lane.mode != "dashed":  # less sure where the line is: be careful
            speed = min(speed, cfg.min_speed)
        return Command(wheel=round(wheel, 1), speed=round(speed, 1), target=target, angle_deg=angle)
