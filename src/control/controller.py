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
from src.control.planner import point_along, racing_line, signed_curvature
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
    plan: list | None = None  # planned line in image pixels (for the overlay), when planning is on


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
        self._turn = None  # committed corner: [side, seconds in it, frames the exit looked clear]
        self._sharp = 0  # frames in a row the line asked for a sharp turn (+ right, - left)
        self.road_width = {"board": 3.0, "mat": 5.6}  # h between the edge lines (set from [vision])

    def reset(self) -> None:
        self._prev_angle = 0.0
        self._lost_time = 0.0
        self._last_side = 1.0
        self._turn = None
        self._sharp = 0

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
        if self._turn is not None:
            cmd = self._keep_turning(lane, dt)
            if cmd is not None:
                return cmd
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

        corner = self._corner_ahead(lane.path_ground) if cfg.corners else None
        plan = None
        if cfg.plan:  # a line inside the road edges, followed along its length (src/control/planner.py)
            half = 0.5 * self.road_width.get(lane.surface, 3.0)
            plan = racing_line(lane.path_ground, (0.0, 0.0), max(0.0, half - cfg.plan_margin),
                               iterations=cfg.plan_iterations)
            p = point_along(plan, cfg.plan_lookahead) if len(plan) >= 2 else None
            tx, tz = (float(p[0]), float(p[1])) if p is not None else target_point(
                lane.path_ground, (0.0, 0.0), cfg.lookahead)
        else:
            tx, tz = target_point(lane.path_ground, (0.0, 0.0), cfg.lookahead)
        angle = math.degrees(math.atan2(tx, max(tz, 1e-6)))
        target = lane.to_image((tx, tz))

        # pure pursuit from the rear axle (the camera is camera_ahead in front of it)
        z_axle = tz + cfg.camera_ahead
        steer = math.degrees(math.atan(2 * cfg.wheelbase * tx / max(tx * tx + z_axle * z_axle, 1e-6)))
        if plan is not None and cfg.plan_feedforward:
            # the planned line bends this much right ahead of the car: steer at least that much (pure
            # pursuit toward a point on a tight bend asks for too little; sim: ~85 % where 100 % was needed)
            k = signed_curvature(plan, cfg.plan_ff_start, cfg.plan_ff_end)
            ff = math.degrees(math.atan(cfg.wheelbase * k))
            if ff * steer > 0 and abs(ff) > abs(steer):
                steer = ff
        d_angle = angle - self._prev_angle
        self._prev_angle = angle
        # the wheel angle this car really reaches at full lock, per side (weak side -> steer harder)
        strength = cfg.steer_strength_right if steer > 0 else cfg.steer_strength_left
        offset = cfg.steer_gain * steer / (cfg.max_steer_deg * max(strength, 0.05)) * 50.0 + cfg.steer_damping * d_angle
        if cfg.steer_min > 0 and abs(offset) > 1.0:  # jump over the car's steering dead zone
            offset = math.copysign(cfg.steer_min + abs(offset) * (50.0 - cfg.steer_min) / 50.0, offset)
        offset = float(np.clip(offset, -cfg.max_wheel_offset, cfg.max_wheel_offset))
        if abs(offset) > 2.0:
            self._last_side = 1.0 if offset > 0 else -1.0

        note = ""
        # The line asks for a sharp turn for a few frames in a row: that is a corner the look-ahead
        # could not see (car tests: the bend is out of view, only a short piece of line is left)
        # -> full lock, and commit to it. By hand such turns were full lock; the line alone gave ~85 %.
        sharp = abs(offset) >= cfg.sharp_from > 0
        side_now = 1 if offset > 0 else -1
        self._sharp = (self._sharp + side_now if sharp and self._sharp * side_now >= 0 else
                       (side_now if sharp else 0))
        if abs(self._sharp) >= cfg.sharp_frames and corner is None:
            offset = side_now * cfg.max_wheel_offset
            note = f"SHARP {'RIGHT' if side_now > 0 else 'LEFT'}"
            if cfg.sharp_commit:
                self._turn = [float(side_now), 0.0, 0]
        if corner is not None:
            dist, side, turn = corner
            if dist <= cfg.corner_turn_in * self._turn_radius(side):  # turn in now, at full lock
                offset = side * cfg.max_wheel_offset
                note = f"CORNER {'RIGHT' if side > 0 else 'LEFT'} {turn:.0f} deg"
                if cfg.corner_commit:  # and keep turning until the line ahead is straight again
                    self._turn = [side, 0.0, 0]
            else:
                note = f"CORNER AHEAD {dist:.1f} h"
        wheel = STRAIGHT + offset
        speed = cfg.max_speed - cfg.speed_per_wheel * abs(offset)
        speed = float(np.clip(speed, cfg.min_speed, cfg.max_speed))
        if corner is not None:  # slow down already on the way into the corner
            speed = min(speed, cfg.corner_speed * cfg.max_speed)
        if lane.mode != "dashed":  # less sure where the line is: be careful
            speed = min(speed, cfg.min_speed)
        plan_px = [lane.to_image(q) for q in plan if q[1] > 0.05] if plan is not None else None
        return Command(wheel=round(wheel, 1), speed=round(speed, 1), target=target, angle_deg=angle, note=note,
                       plan=plan_px)

    def _keep_turning(self, lane: LaneResult, dt: float) -> Command | None:
        """Inside a committed corner: full lock until the line ahead looks like a straight road again.

        Car tests on the pink board: a hairpin needs ~7 s of full lock (manual drive), but the line
        ahead is hard to see in the middle of the turn (other roads, board edge, nothing), so following
        it frame by frame let go of the turn after 1-3 s. Returns None when the corner is over."""
        cfg = self.cfg
        side = self._turn[0]
        self._turn[1] += dt
        if self._turn[1] > cfg.corner_hold_max:
            self._turn = None
            return None
        if lane.found and self._turn[1] >= cfg.corner_hold_min and self._exit_clear(lane, side):
            self._turn[2] += 1
            if self._turn[2] >= cfg.corner_exit_frames:
                self._turn = None
                return None
        else:
            self._turn[2] = 0
        self._last_side = side
        speed = max(cfg.corner_speed * cfg.max_speed, cfg.min_speed)
        return Command(wheel=STRAIGHT + side * cfg.max_wheel_offset, speed=round(speed, 1),
                       note=f"TURNING {'RIGHT' if side > 0 else 'LEFT'} {self._turn[1]:3.1f}s")

    def _exit_clear(self, lane: LaneResult, side: float) -> bool:
        """The line ahead runs roughly straight ahead, close to the car, with no further bend to the
        same side coming (the second half of a hairpin)."""
        cfg = self.cfg
        pts = np.asarray(lane.path_ground, float)
        if len(pts) < 2:
            return False
        near = pts[pts[:, 1] <= 4.0]
        if len(near) < 2:
            return False
        dx, dz = near[-1] - near[0]
        heading = math.degrees(math.atan2(dx, max(dz, 1e-6)))
        if dz <= 0.5 or abs(heading) > cfg.corner_exit_deg or abs(float(near[0, 0])) > cfg.corner_exit_offset:
            return False
        corner = self._corner_ahead(lane.path_ground)
        return not (corner is not None and corner[1] == side
                    and corner[0] <= cfg.corner_turn_in * self._turn_radius(side))

    def _turn_radius(self, side: float) -> float:
        """The car's tightest turn (h) to that side, from wheelbase and the wheel angle it really reaches."""
        cfg = self.cfg
        strength = cfg.steer_strength_right if side > 0 else cfg.steer_strength_left
        angle = math.radians(max(1.0, cfg.max_steer_deg * strength))
        return cfg.wheelbase / math.tan(angle)

    def _corner_ahead(self, path) -> tuple[float, float, float] | None:
        """(distance to where the turn starts, +1 right / -1 left, angle in deg) if the line ahead
        bends by at least corner_angle_deg within corner_preview; else None."""
        cfg = self.cfg
        pts = np.asarray(path, float)
        if len(pts) < 3:
            return None
        seg = np.diff(pts, axis=0)
        length = np.hypot(seg[:, 0], seg[:, 1])
        keep = length > 1e-6
        seg, length = seg[keep], length[keep]
        if len(seg) < 2:
            return None
        heading = np.degrees(np.unwrap(np.arctan2(seg[:, 0], seg[:, 1])))  # 0 = straight ahead, + = right
        s = np.concatenate([[0.0], np.cumsum(length)[:-1]])  # distance along the line to each piece
        start = pts[0]
        s = s + float(np.hypot(*start))  # from the car, not from the first visible point
        h0 = heading[0]  # bends are measured along the line, from where it starts near the car
        start_dist = None
        for d_s, h in zip(s, heading):
            if d_s > cfg.corner_preview:
                break
            d = h - h0
            if start_dist is None and abs(d) >= 15.0:
                start_dist = d_s
            if abs(d) >= cfg.corner_angle_deg:
                return (start_dist if start_dist is not None else d_s), float(np.sign(d)), float(abs(d))
        return None
