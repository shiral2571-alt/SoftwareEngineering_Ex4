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
    note: str = ""  # shown on the overlay, e.g. "SEARCHING"
    allow_reverse: bool = False  # True only for the lost-line recovery (and manual driving)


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
        # the speed profile as configured, so a new speed limit can scale it (set_speed_limit)
        self._base = (cfg.max_speed, cfg.min_speed, cfg.speed_per_wheel)
        self._prev_angle = 0.0
        self._lost_time = 0.0
        self._last_side = 1.0  # +1 = the line was last seen to the right

    def reset(self) -> None:
        self._prev_angle = 0.0
        self._lost_time = 0.0
        self._last_side = 1.0

    def _reverse_to_find_line(self) -> Command:
        """Back up the way the car came until the line is in view again (SRS FR-13).

        Backing up with the wheel turned to the side opposite the line swings the car's nose toward
        the line, so it usually comes back into the camera's view quickly."""
        cfg, t = self.cfg, self._lost_time
        if t < cfg.reverse_pause:
            return Command(wheel=STRAIGHT, speed=0.0, note="LINE LOST")
        if t < cfg.reverse_pause + cfg.reverse_time:
            wheel = STRAIGHT - self._last_side * cfg.reverse_wheel
            left = cfg.reverse_pause + cfg.reverse_time - t
            return Command(wheel=wheel, speed=-min(cfg.reverse_speed, max(cfg.max_speed, 1.0)),
                           note=f"REVERSING {left:3.1f}s", allow_reverse=True)
        return Command(wheel=STRAIGHT, speed=0.0, note="LINE LOST - STOPPED")

    @property
    def speed_limit(self) -> float:
        return self.cfg.max_speed

    def set_speed_limit(self, limit: float) -> None:
        """Top speed on straights, in %. The whole speed profile scales with it, so the car still
        slows down in turns in the same proportion (default profile: 60 % straights, 30 % turns)."""
        limit = float(np.clip(limit, 0.0, 100.0))
        base_max, base_min, base_slope = self._base
        k = limit / base_max if base_max > 0 else 0.0
        self.cfg.max_speed = limit
        self.cfg.min_speed = base_min * k
        self.cfg.speed_per_wheel = base_slope * k

    def update(self, lane: LaneResult, dt: float) -> Command:
        cfg = self.cfg
        if not lane.found:
            self._lost_time += dt
            if cfg.lost_mode == "reverse":
                return self._reverse_to_find_line()
            if self._lost_time >= cfg.search_time:
                return Command(wheel=STRAIGHT, speed=0.0, note="LINE LOST - STOPPED")
            wheel = STRAIGHT + self._last_side * cfg.search_wheel
            return Command(wheel=wheel, speed=min(cfg.search_speed, cfg.max_speed),
                           note=f"SEARCHING {'RIGHT' if self._last_side > 0 else 'LEFT'} "
                                f"{cfg.search_time - self._lost_time:3.1f}s")
        self._lost_time = 0.0

        tx, tz = target_point(lane.path_ground, (0.0, 0.0), cfg.lookahead)
        angle = math.degrees(math.atan2(tx, max(tz, 1e-6)))
        target = lane.to_image((tx, tz))

        # pure pursuit from the rear axle (the camera is camera_ahead in front of it)
        z_axle = tz + cfg.camera_ahead
        steer = math.degrees(math.atan(2 * cfg.wheelbase * tx / max(tx * tx + z_axle * z_axle, 1e-6)))
        d_angle = angle - self._prev_angle
        self._prev_angle = angle
        # the wheel angle this car really reaches at full lock, per side (weak side -> steer harder)
        strength = cfg.steer_strength_right if steer > 0 else cfg.steer_strength_left
        offset = cfg.steer_gain * steer / (cfg.max_steer_deg * max(strength, 0.05)) * 50.0 + cfg.steer_damping * d_angle
        if cfg.steer_min > 0 and abs(offset) > 1.0:  # jump over the car's steering dead zone
            offset = math.copysign(cfg.steer_min + abs(offset) * (50.0 - cfg.steer_min) / 50.0, offset)
        offset = float(np.clip(offset, -cfg.max_wheel_offset, cfg.max_wheel_offset))
        wheel = STRAIGHT + offset
        if abs(offset) > 2.0:
            self._last_side = 1.0 if offset > 0 else -1.0

        speed = cfg.max_speed - cfg.speed_per_wheel * abs(offset)
        speed = float(np.clip(speed, cfg.min_speed, cfg.max_speed))
        if lane.mode != "dashed":  # less sure where the line is: be careful
            speed = min(speed, cfg.min_speed)
        return Command(wheel=round(wheel, 1), speed=round(speed, 1), target=target, angle_deg=angle)
