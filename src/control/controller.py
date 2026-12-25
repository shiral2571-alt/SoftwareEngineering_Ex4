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
from src.control.planner import TurnPlanner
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
        self.planner = TurnPlanner(cfg)
        # the speed profile as configured, so a new speed limit can scale it (set_speed_limit)
        self._base = (cfg.max_speed, cfg.min_speed, cfg.speed_per_wheel)
        self._prev_angle = 0.0
        self._lost_time = 0.0
        self._last_side = 1.0  # +1 = the line was last seen to the right
        self._turn = None  # committed corner: [side, s in it, frames exit looked clear, deg turned, deg before it may end]
        self._sharp = 0  # frames in a row the line asked for a sharp turn (+ right, - left)
        self._plan = None  # latched hairpin plan: {"side", "dist" (h to the bend), "age" (s since last seen)}
        self._votes = []  # recent big-bend sightings: (side or 0, distance)
        self._last_speed = 0.0  # last commanded speed %, to count the plan's distance down

    def reset(self) -> None:
        self.planner.reset()
        self._plan = None
        self._votes = []
        self._last_speed = 0.0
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

    def update(self, lane: LaneResult, dt: float, turned: float | None = None) -> Command:
        """`turned`: degrees the car turned since the last frame (+ = right), from the camera gyro;
        None = unknown (then a committed corner ends only by the line or by corner_hold_max)."""
        cmd = self._plan_drive(lane, dt, turned) if self.cfg.planner else self._update(lane, dt, turned)
        if self.cfg.planner:
            self.planner.sent(cmd.wheel, cmd.speed)
        self._last_speed = cmd.speed
        return cmd

    def _plan_drive(self, lane: LaneResult, dt: float, turned: float | None) -> Command:
        cfg = self.cfg
        plan = self.planner.update(lane, dt, turned)
        if plan is None:  # nothing seen and nothing remembered
            self._lost_time += dt
            return self._reverse_to_find_line()
        self._lost_time = 0.0
        wheel, busy, (tx, tz) = plan
        if abs(wheel - STRAIGHT) > 2.0:
            self._last_side = 1.0 if wheel > STRAIGHT else -1.0
        if self.planner.drive < 1:  # a three-point turn (Command.allow_reverse: the only other reverse, see FR-13)
            return Command(wheel=round(wheel, 1), speed=self.planner.drive * cfg.max_speed,
                           note="BACK UP" if self.planner.drive < 0 else "BACK UP - TURN WHEELS", allow_reverse=True)
        turn_speed = min(cfg.max_speed, max(cfg.plan_turn_speed * cfg.max_speed, cfg.plan_turn_min))
        speed = cfg.max_speed + (turn_speed - cfg.max_speed) * busy
        note = f"PLAN {'RIGHT' if wheel > STRAIGHT else 'LEFT'}" if busy > 0.5 else ""
        if lane.mode != "dashed":
            note = (note + " (memory)").strip()
        return Command(wheel=round(wheel, 1), speed=round(speed, 1), target=lane.to_image((tx, tz)) if tz > 0.5 else None,
                       angle_deg=math.degrees(math.atan2(tx, max(tz, 1e-6))), note=note)

    def _update(self, lane: LaneResult, dt: float, turned: float | None = None) -> Command:
        cfg = self.cfg
        if cfg.plan_hairpins and self._turn is None:
            cmd = self._plan_step(lane, dt)
            if cmd is not None:
                return cmd
        if self._turn is not None:
            cmd = self._keep_turning(lane, dt, turned)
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
        if abs(offset) > 2.0:
            self._last_side = 1.0 if offset > 0 else -1.0

        note = ""
        # The line asks for a sharp turn for a few frames in a row: that is a corner the look-ahead
        # could not see (car tests: the bend is out of view, only a short piece of line is left)
        # -> full lock, and commit to it. By hand such turns were full lock; the line alone gave ~85 %.
        sharp = abs(offset) >= cfg.sharp_from > 0
        side_now = 1 if offset > 0 else -1
        # The line right in front of the car already points far to one side: the car is inside the bend
        # -> full lock while that lasts (not committed: on 90 deg corners committing turned too far, sim).
        # (Car 2026-12-22: at a hairpin the line near the car pointed 45-65 deg right for 1 s while the
        # wheel stayed at 62-80 % -> full lock came late and the car ran wide over the dashed line.)
        near = self._near_heading(lane.path_ground) if cfg.sharp_heading_deg > 0 else None
        if near is not None and abs(near) >= cfg.sharp_heading_deg and corner is None:
            offset = math.copysign(cfg.max_wheel_offset, near)
            note = f"IN BEND {'RIGHT' if near > 0 else 'LEFT'} {abs(near):.0f} deg"
        self._sharp = (self._sharp + side_now if sharp and self._sharp * side_now >= 0 else
                       (side_now if sharp else 0))
        if abs(self._sharp) >= cfg.sharp_frames and corner is None:
            offset = side_now * cfg.max_wheel_offset
            note = f"SHARP {'RIGHT' if side_now > 0 else 'LEFT'}"
            if cfg.sharp_commit:
                self._turn = [float(side_now), 0.0, 0, 0.0, 0.0]
        # with the planned manoeuvre on, it replaces the hairpin rule (car 2026-12-23: that rule saw a "180 deg
        # hairpin" in a 90 deg corner and held full lock for 24 s)
        hp = self._hairpin_ahead(lane.path_ground) if cfg.hairpin_deg > 0 and not cfg.plan_hairpins else None
        if hp is not None:
            hp_dist, hp_side, hp_total = hp
            if offset * hp_side < 0:
                # don't steer to the outside before a hairpin (car 2026-12-21: 24 % left for 3 s before a
                # right hairpin, following the dashed line, pushed the car out to the board edge)
                offset = 0.0
            note = f"HAIRPIN {'RIGHT' if hp_side > 0 else 'LEFT'} {abs(hp_total):.0f} deg AHEAD {hp_dist:.1f} h"
            if hp_dist <= cfg.corner_turn_in * self._turn_radius(hp_side):
                # full lock, committed: at that entry full lock flip-flopped 100 % <-> 26 % for 2.3 s because
                # the corner look-ahead changed its mind from frame to frame
                offset = hp_side * cfg.max_wheel_offset
                note = f"HAIRPIN {'RIGHT' if hp_side > 0 else 'LEFT'} {abs(hp_total):.0f} deg"
                # it may end only after turning part of the bend (gyro): at the start of a hairpin the first
                # stretch of the U looks like a straight line ahead (car: ended after 1.3 s, 3 deg)
                self._turn = [hp_side, 0.0, 0, 0.0, cfg.hairpin_min_turn * abs(hp_total)]
                corner = None
        if corner is not None and hp is None:
            dist, side, turn = corner
            if (self._corner_turn_now(lane.path_ground, side) if cfg.corner_lead >= 0
                    else dist <= cfg.corner_turn_in * self._turn_radius(side)):  # turn in now, at full lock
                offset = side * cfg.max_wheel_offset
                note = f"CORNER {'RIGHT' if side > 0 else 'LEFT'} {turn:.0f} deg"
                if cfg.corner_commit:  # and keep turning until the line ahead is straight again
                    self._turn = [side, 0.0, 0, 0.0, 0.0]
            else:
                note = f"CORNER AHEAD {dist:.1f} h"
        wheel = STRAIGHT + offset
        speed = cfg.max_speed - cfg.speed_per_wheel * abs(offset)
        speed = float(np.clip(speed, cfg.min_speed, cfg.max_speed))
        if corner is not None:  # slow down already on the way into the corner
            speed = min(speed, cfg.corner_speed * cfg.max_speed)
        if lane.mode != "dashed":  # less sure where the line is: be careful
            speed = min(speed, cfg.min_speed)
        return Command(wheel=round(wheel, 1), speed=round(speed, 1), target=target, angle_deg=angle, note=note)

    def _keep_turning(self, lane: LaneResult, dt: float, turned: float | None = None) -> Command | None:
        """Inside a committed corner: full lock until the line ahead looks like a straight road again.

        Car tests on the pink board: a hairpin needs ~7 s of full lock (manual drive), but the line
        ahead is hard to see in the middle of the turn (other roads, board edge, nothing), so following
        it frame by frame let go of the turn after 1-3 s. Returns None when the corner is over.

        It ends when the line ahead is straight again, or when the car has turned corner_max_turn
        degrees (camera gyro), or as a last resort after corner_hold_max seconds. (A 10 s limit cut
        three hairpins short: at 18 % a hairpin takes ~14 s, car tests 2026-12-15.)"""
        cfg = self.cfg
        side = self._turn[0]
        self._turn[1] += dt
        if turned is not None:
            self._turn[3] += side * turned  # degrees turned toward the corner
        if self._turn[1] > cfg.corner_hold_max or self._turn[3] >= cfg.corner_max_turn:
            self._turn = None
            return None
        planned = len(self._turn) > 5 and self._turn[5]
        if (lane.found and self._turn[1] >= cfg.corner_hold_min and self._turn[3] >= self._turn[4]
                and self._exit_clear(lane, side, cfg.plan_exit_deg if planned else None)
                and (not planned or lane.mode == "dashed")):
            self._turn[2] += 1
            if self._turn[2] >= cfg.corner_exit_frames:
                self._turn = None
                return None
        else:
            self._turn[2] = 0
        self._last_side = side
        # committed full lock: the car must keep moving (car 2026-12-21: at 18 % it crawled, 4-11 deg/s, and
        # stalled in hairpins; by hand at 30 % it turned ~55 deg/s on the same circle)
        speed = max(cfg.turn_speed * cfg.max_speed, cfg.min_speed)
        return Command(wheel=STRAIGHT + side * cfg.max_wheel_offset, speed=round(speed, 1),
                       note=f"{'PLANNED U' if planned else 'TURNING'} {'RIGHT' if side > 0 else 'LEFT'} "
                            f"{self._turn[3]:3.0f} deg {self._turn[1]:3.1f}s")

    def _exit_clear(self, lane: LaneResult, side: float, max_deg: float | None = None) -> bool:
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
        if (dz <= 0.5 or abs(heading) > (cfg.corner_exit_deg if max_deg is None else max_deg)
                or abs(float(near[0, 0])) > cfg.corner_exit_offset):
            return False
        corner = self._corner_ahead(lane.path_ground)
        return not (corner is not None and corner[1] == side
                    and corner[0] <= cfg.corner_turn_in * self._turn_radius(side))

    # ---- planned hairpin manoeuvre (switch: [control] plan_hairpins) -------------------------------
    # Car 2026-12-22: the camera sees a pink-board hairpin 2-3 s ahead, but frame-by-frame rules flicker,
    # turn in late from the middle of the road and let go of full lock after ~130 deg. The car's tightest
    # circle is about the hairpin's own radius, so it only fits from the outside. The plan: see the big
    # bend in several frames (vote) -> latch it and count its distance down (speed x time) -> approach on
    # the outside -> full lock at the bend -> hold it until the gyro says most of a U-turn AND real dashes
    # run straight ahead. Matches the classmate's blueprint (docs/blueprint_notes.md).

    def _plan_step(self, lane: LaneResult, dt: float) -> Command | None:
        """Update the hairpin plan; a Command while approaching (or turning in), else None."""
        cfg = self.cfg
        seen = self._big_bend(lane.path_ground) if lane.found else None
        self._votes = (self._votes + [(0, 0.0) if seen is None else (int(seen[1]), seen[0])])[-cfg.plan_vote_frames:]
        speed_h = max(self._last_speed, 0.0) / 100.0 * cfg.plan_speed_full  # h/s
        if self._plan is None:
            for side in (1, -1):
                dists = [d for s_, d in self._votes if s_ == side]
                if len(dists) >= cfg.plan_vote_min:
                    self._plan = {"side": side, "dist": float(np.median(dists)), "age": 0.0}
                    break
            if self._plan is None:
                return None
        else:
            plan = self._plan
            plan["dist"] -= speed_h * dt
            plan["age"] += dt
            if seen is not None and seen[1] == plan["side"]:
                plan["dist"] = 0.5 * plan["dist"] + 0.5 * seen[0]
                plan["age"] = 0.0
            against = sum(1 for s_, _ in self._votes if s_ == -plan["side"])
            if against >= cfg.plan_vote_min or plan["age"] > cfg.plan_timeout:
                self._plan = None  # it was not a hairpin (or it went out of view for too long)
                return None
        plan = self._plan
        side = plan["side"]
        name = "RIGHT" if side > 0 else "LEFT"
        near = self._near_heading(lane.path_ground) if lane.found else None
        if plan["dist"] <= cfg.plan_turn_in and near is not None and near * side < -cfg.plan_cancel_deg:
            # the line right in front of the car runs the other way: the plan is out of date, don't turn in
            # (car 2026-12-23: it turned in right while the line ahead pointed 70 deg left)
            self._plan = None
            self._votes = []
            return None
        if plan["dist"] <= cfg.plan_turn_in:
            # turn in now and hold it: full lock until most of a U-turn (gyro) and a straight dashed line ahead
            self._turn = [float(side), 0.0, 0, 0.0, cfg.plan_min_turn, True]
            self._plan = None
            self._votes = []
            return Command(wheel=STRAIGHT + side * cfg.max_wheel_offset,
                           speed=round(max(cfg.turn_speed * cfg.max_speed, cfg.min_speed), 1),
                           note=f"PLANNED U {name} TURN IN")
        speed = round(cfg.corner_speed * cfg.max_speed, 1)
        if not lane.found:  # keep going straight toward the bend we already saw
            return Command(wheel=STRAIGHT, speed=speed, note=f"PLAN U {name} {plan['dist']:.1f} h (blind)")
        # approach on the outside of the road: aim at the line before the bend, shifted outward
        reach = max(1.5, min(cfg.lookahead, plan["dist"]))
        tx, tz = target_point(lane.path_ground, (0.0, 0.0), reach)
        tx -= side * cfg.plan_wide
        z_axle = tz + cfg.camera_ahead
        steer = math.degrees(math.atan(2 * cfg.wheelbase * tx / max(tx * tx + z_axle * z_axle, 1e-6)))
        strength = cfg.steer_strength_right if steer > 0 else cfg.steer_strength_left
        offset = cfg.steer_gain * steer / (cfg.max_steer_deg * max(strength, 0.05)) * 50.0
        if cfg.steer_min > 0 and abs(offset) > 1.0:
            offset = math.copysign(cfg.steer_min + abs(offset) * (50.0 - cfg.steer_min) / 50.0, offset)
        offset = float(np.clip(offset, -cfg.max_wheel_offset, cfg.max_wheel_offset))
        return Command(wheel=round(STRAIGHT + offset, 1), speed=speed, target=lane.to_image((tx, tz)),
                       angle_deg=math.degrees(math.atan2(tx, max(tz, 1e-6))),
                       note=f"PLAN U {name} {plan['dist']:.1f} h")

    def _big_bend(self, path) -> tuple[float, float, float] | None:
        """(distance to where it starts, side, total deg) if the whole visible line bends by >= plan_detect_deg."""
        pts = np.asarray(path, float)
        if len(pts) < 3:
            return None
        seg = np.diff(pts, axis=0)
        length = np.hypot(seg[:, 0], seg[:, 1])
        keep = length > 1e-6
        seg, length = seg[keep], length[keep]
        if len(seg) < 2:
            return None
        heading = np.degrees(np.unwrap(np.arctan2(seg[:, 0], seg[:, 1])))
        d = heading - heading[0]
        k = int(np.argmax(np.abs(d)))
        total = float(d[k])
        if abs(total) < self.cfg.plan_detect_deg:
            return None
        s = np.concatenate([[0.0], np.cumsum(length)[:-1]]) + float(np.hypot(*pts[0]))
        start = np.nonzero(np.abs(d) >= 15.0)[0]
        return float(s[start[0]]) if len(start) else float(s[k]), float(np.sign(total)), total

    @staticmethod
    def _near_heading(path, length: float = 2.0) -> float | None:
        """Direction (deg, + = right of the car's heading) of the first `length` h of the line."""
        pts = np.asarray(path, float)
        if len(pts) < 2:
            return None
        s = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(pts, axis=0).T))])
        if s[-1] < 0.8:
            return None
        end = pts[int(np.searchsorted(s, min(length, s[-1])))]
        dx, dz = end - pts[0]
        return math.degrees(math.atan2(dx, dz))

    def _corner_turn_now(self, path, side: float) -> bool:
        """Turn in now? Yes when a full-lock turn started now would end on the line after the bend.

        The car at full lock drives a circle; once it has turned to the heading of the line after the bend
        it is at a point T. If the line after the bend is still further ahead than T (by more than
        corner_lead, the distance the car travels before the command takes effect), turning now would cut
        inside it: wait. Uses where the line really is, not only how far the bend is (car 2026-12-22: full
        lock 5 h before a left bend while the line was 1.5 h to the right -> off the board on the inside)."""
        cfg = self.cfg
        pts = np.asarray(path, float)
        if len(pts) < 3:
            return False
        seg = np.diff(pts, axis=0)
        keep = np.hypot(seg[:, 0], seg[:, 1]) > 1e-6
        seg, ends = seg[keep], pts[1:][keep]
        if len(seg) < 2:
            return False
        heading = np.radians(np.degrees(np.unwrap(np.arctan2(seg[:, 0], seg[:, 1]))))
        k = int(np.argmax(heading * side))  # the line after the bend: its most-turned piece
        phi = float(heading[k])  # its heading relative to the car (+ right)
        if phi * side <= 0:
            return False
        r = self._turn_radius(side)
        a = abs(phi)
        # camera position after turning by phi at full lock (circle around the rear axle's centre)
        tx = side * r * (1 - math.cos(a)) + cfg.camera_ahead * math.sin(phi)
        tz = -cfg.camera_ahead + r * math.sin(a) + cfg.camera_ahead * math.cos(phi)
        ux, uz = seg[k] / np.hypot(*seg[k])
        nx, nz = -side * uz, side * ux  # normal of the line after the bend, pointing away from the turn's inside
        px, pz = ends[k]
        return (px - tx) * nx + (pz - tz) * nz <= cfg.corner_lead

    def _turn_radius(self, side: float) -> float:
        """The car's tightest turn (h) to that side, from wheelbase and the wheel angle it really reaches."""
        cfg = self.cfg
        strength = cfg.steer_strength_right if side > 0 else cfg.steer_strength_left
        angle = math.radians(max(1.0, cfg.max_steer_deg * strength))
        return cfg.wheelbase / math.tan(angle)

    def _hairpin_ahead(self, path) -> tuple[float, float, float] | None:
        """(distance to where the bend starts, +1 right / -1 left, total bend in deg) if the whole line in
        view bends by at least hairpin_deg; else None. The whole visible line is used: before a pink-board
        hairpin the camera sees all of the U (~150 deg), ~3 s before the car gets there."""
        pts = np.asarray(path, float)
        if len(pts) < 3:
            return None
        seg = np.diff(pts, axis=0)
        length = np.hypot(seg[:, 0], seg[:, 1])
        keep = length > 1e-6
        seg, length = seg[keep], length[keep]
        if len(seg) < 2:
            return None
        heading = np.degrees(np.unwrap(np.arctan2(seg[:, 0], seg[:, 1])))
        d = heading - heading[0]
        k = int(np.argmax(np.abs(d)))
        total = float(d[k])
        if abs(total) < self.cfg.hairpin_deg:
            return None
        s = np.concatenate([[0.0], np.cumsum(length)[:-1]]) + float(np.hypot(*pts[0]))
        start = np.nonzero(np.abs(d) >= 15.0)[0]
        return float(s[start[0]]) if len(start) else float(s[k]), float(np.sign(total)), total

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
