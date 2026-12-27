"""Turn planner: remember the line, imagine many ways to turn the wheel, take the one that fits best.

Why (car + overhead videos, 2026-12-23): the camera sees every corner in time, but only in some frames, and
the car reacts ~0.28 s after a command on a circle wider than most corners. Rules that look at one frame at a
time turned in ~7 cm late. The planner does what a driver does:

1. MEMORY  - keep the line seen so far and move it with the car (speed x time + camera gyro), so a corner that
             flickers or slides under the camera is not forgotten.
2. PREDICT - a command takes effect command_delay later: plan from where the car will be then.
3. IMAGINE - drive a few hundred steering plans (now / next / after that) on the car's real turning circles and
             keep the one that stays closest to the line. Turning in early, cutting a corner that is tighter
             than the car's circle, and unwinding in time all come out of this; there are no corner rules.

Everything is in camera heights (h). Car frame: x = right, z = forward, origin = the rear axle.
"""

from __future__ import annotations

import math
from collections import deque

import numpy as np

from src.config import ControlConfig
from src.vision.lane_detector import DASHED, EDGES, LaneResult

STEP = 0.25  # h between remembered points


def _resample(p: np.ndarray, step: float = STEP) -> np.ndarray:
    s = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(p, axis=0).T))])
    keep = np.concatenate([[True], np.diff(s) > 1e-6])
    p, s = p[keep], s[keep]
    if len(p) < 2:
        return p
    t = np.arange(0.0, s[-1] + 1e-9, step)
    return np.stack([np.interp(t, s, p[:, 0]), np.interp(t, s, p[:, 1])], axis=1)


def _to_new_frame(p: np.ndarray, x: float, z: float, yaw: float) -> np.ndarray:
    """Points seen from the car's old pose -> seen from its new pose (x, z, yaw; yaw + = right)."""
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dz = p[:, 0] - x, p[:, 1] - z
    return np.stack([c * dx - s * dz, s * dx + c * dz], axis=1)


class TurnPlanner:
    def __init__(self, cfg: ControlConfig):
        self.cfg = cfg
        # steering plans: wheel now / next / after that, as a share of full lock (- = left)
        a, b, c = np.linspace(-1, 1, 13), np.linspace(-1, 1, 9), np.linspace(-1, 1, 5)
        self._plans = np.array(np.meshgrid(a, b, c, indexing="ij")).reshape(3, -1).T
        few = np.linspace(-1, 1, 7), np.linspace(-1, 1, 5), np.linspace(-1, 1, 5)  # to compare back-ups quickly
        self._few_plans = np.array(np.meshgrid(*few, indexing="ij")).reshape(3, -1).T
        self.reset()

    def reset(self) -> None:
        self.path: np.ndarray | None = None  # remembered line, car frame, nearest first
        self._blind = 0.0  # h driven past the end of the remembered line
        self._disagree = 0  # frames in a row in which the camera saw a different line
        self._swing = [0.0, 0]  # h to the outside before a tight bend (+ = the bend goes right), pictures left
        self._trimmed = 0  # frames in a row in which only the start of the seen line was wrong
        self._sent: deque = deque()  # commands on their way to the car: [seconds left, steer share, speed h/s]
        self._steer = 0.0  # what the car is doing in the current picture
        self._speed = 0.0
        self._target_speed = 0.0
        self._last = 0.0  # last steering decision (share of full lock)
        self._marks = np.empty((0, 2))  # dashes in the last picture (car frame), to measure the real speed
        self.drive = 1  # 1 = forward, 0 = stand still (changing direction), -1 = back up
        self._back = None  # back-up under way: [phase, steer share, h to go back, s in this phase, odometer goal]
        self._trouble = 0  # pictures in a row in which a back-up would have helped
        self._tries = 0
        self._odo = 0.0  # h driven, backward counts minus
        self._ahead = 0.0  # h that the commands on their way will still drive
        self._progress = 0.0  # odometer when the last back-up began
        self._pace = 1.0  # real speed / expected speed (battery, floor): measured while driving
        self._pace_back = self.cfg.plan_back_pace  # the same when backing up

    # ------------------------------------------------------------------ public
    def sent(self, wheel: float, speed: float) -> None:
        """Tell the planner what was really commanded (also by the lost-line recovery)."""
        self._sent.append([self.cfg.command_delay, self._share(wheel), speed / 100.0 * self.cfg.car_speed_full])

    def really_sent(self, wheel: float, speed: float) -> None:
        """The last command was replaced on its way to the car (stopped, or manual driving)."""
        if self._sent:
            self._sent.pop()
        self.sent(wheel, speed)

    def update(self, lane: LaneResult, dt: float, turned: float | None):
        """-> (wheel %, share of full lock planned, target point on the floor from the camera) or None = no line."""
        cfg = self.cfg
        self._move(dt, turned)
        self._measure_pace(lane, dt)
        self._remember(lane)
        if self.path is None:
            self._back, self.drive = None, 1
            return None
        x, z, yaw, steer, speed = self._predict()
        line = _to_new_frame(self.path, x, z, yaw)
        if np.argmin(np.hypot(*line.T)) >= len(line) - 1:  # past the end of everything it remembers...
            self._blind += speed * dt
            if self._blind > cfg.memory_blind:  # ...for too long: it really is lost
                self.path = None
                self._back, self.drive = None, 1
                return None
        else:
            self._blind = 0.0
        line = np.vstack([line, self._continue(line, 4.0, cfg.memory_bend)])
        if cfg.plan_back:
            backing = self._back_up(line, speed, dt)
            if backing is not None:
                self._last = backing
                return self._wheel(backing), 1.0, (0.0, 0.0)
        u, busy = self._best_plan(self._swing_out(line), speed)
        self._last = u
        i = int(np.argmin(np.abs(np.hypot(*self.path.T) - self.cfg.lookahead)))
        target = (float(self.path[i, 0]), float(self.path[i, 1]) - self.cfg.axle_to_camera)
        return self._wheel(u), busy, target

    # ------------------------------------------------------------------ the car
    def _radius(self, share):
        return np.where(np.asarray(share) >= 0, self.cfg.turn_radius_right, self.cfg.turn_radius_left)

    def _wheel(self, share: float) -> float:
        """Share of full lock -> Wheel %, jumping over the steering dead zone."""
        if abs(share) < 0.04:
            return 50.0
        dead = self.cfg.steer_min
        return 50.0 + math.copysign(dead + abs(share) * (50.0 - dead), share)

    def _share(self, wheel: float) -> float:
        off, dead = wheel - 50.0, self.cfg.steer_min
        return math.copysign(max(0.0, abs(off) - dead) / max(1e-6, 50.0 - dead), off)

    def _act(self, dt: float) -> None:
        """Commands arrive at the car after command_delay; its speed follows them slowly."""
        for c in self._sent:
            c[0] -= dt
        while self._sent and self._sent[0][0] <= 0:
            _, self._steer, self._target_speed = self._sent.popleft()
        target = self._real(self._target_speed)
        self._speed += (target - self._speed) * min(1.0, dt / 0.3)

    def _real(self, speed: float) -> float:
        return speed * (self._pace if speed >= 0 else self._pace_back)

    def _measure_pace(self, lane: LaneResult, dt: float) -> None:
        """How far did the dashes on the floor really come closer? (the last ones were already moved as expected)"""
        now = np.asarray(lane.dashes, float).reshape(-1, 2) + [0.0, self.cfg.axle_to_camera]
        now = now[now[:, 1] < 7.0]
        step = self._speed * dt
        if len(now) >= 2 and len(self._marks) >= 2 and abs(step) > 0.08:
            v = now[:, None] - self._marks[None]
            k = np.hypot(*v.transpose(2, 0, 1)).argmin(axis=1)
            v = v[np.arange(len(now)), k]
            v = v[np.hypot(*v.T) < 0.35]
            if len(v) >= 2:
                slip = -float(np.median(v[:, 1])) / step  # + = the car went further than expected
                change = 1.0 + 0.08 * np.clip(slip, -0.6, 0.6)
                if step > 0:
                    self._pace = float(np.clip(self._pace * change, 0.5, 1.5))
                else:  # a back-up is short: learn faster
                    self._pace_back = float(np.clip(self._pace_back * change ** 2, 0.2, 1.5))
        self._marks = now

    def _move(self, dt: float, turned: float | None) -> None:
        """Move the remembered line by what the car did since the last picture."""
        self._act(dt)
        most = abs(self._speed) * dt / min(self.cfg.turn_radius_right, self.cfg.turn_radius_left)
        yaw = self._speed * dt * self._steer / float(self._radius(self._steer))
        if turned is not None:  # the camera gyro knows better, but it can glitch: never more than the car can turn
            yaw = float(np.clip(math.radians(turned) * self.cfg.gyro_scale, -1.5 * most, 1.5 * most))
        d = self._speed * dt
        self._odo += d
        x, z = d * math.sin(yaw / 2), d * math.cos(yaw / 2)
        if self.path is not None:
            self.path = _to_new_frame(self.path, x, z, yaw)
        if len(self._marks):
            self._marks = _to_new_frame(self._marks, x, z, yaw)

    def _predict(self):
        """Where the car will be when a command sent now takes effect."""
        x = z = yaw = 0.0
        steer, v, target, t = self._steer, self._speed, self._target_speed, 0.0
        queue = [tuple(c) for c in self._sent]
        self._ahead = 0.0
        n = max(1, int(round(self.cfg.command_delay / 0.04)))
        h = self.cfg.command_delay / n
        for _ in range(n):
            while queue and queue[0][0] <= t:
                _, steer, target = queue.pop(0)
            v += (self._real(target) - v) * min(1.0, h / 0.3)
            yaw += v * h * steer / float(self._radius(steer))
            self._ahead += v * h
            x, z, t = x + v * h * math.sin(yaw), z + v * h * math.cos(yaw), t + h
        self._rolling = v
        return x, z, yaw, steer, max(v, self._real(target))

    # ------------------------------------------------------------------ the line
    def _remember(self, lane: LaneResult) -> None:
        """Join what the camera sees now with the remembered line.

        Real dashes are accurate (median 0.3 cm in the calibrated simulator) and replace the memory. The detector's
        "edges" guess (a solid line shifted by half a road) is often 10 cm wrong far away, so it only starts a memory;
        after that the solid lines are used directly (_follow_solids), with the side known from the memory."""
        cfg = self.cfg
        seen = None
        if lane.mode in (DASHED, EDGES) and len(lane.path_ground) >= 2:  # "hold" is only an old picture
            raw = np.asarray(lane.path_ground, float) + [0.0, cfg.axle_to_camera]
            seen = _resample(self._until_kink(raw))
            if len(seen) < 2:
                seen = None
        if seen is not None and self.path is None:
            # nothing known below the camera: assume it runs straight from the car to where it is first seen
            self.path, self._disagree = self._extend_back(seen), 0
            return
        if self.path is None:
            return
        if seen is not None:
            known = np.vstack([self.path, self._continue(self.path, 4.0, cfg.memory_bend)])
            d = np.hypot(*(seen[:, None] - known[None]).transpose(2, 0, 1)).min(axis=1)
            if lane.mode == EDGES:
                seen = None  # the solid lines are used below, with the side known from the memory
            else:
                near = np.hypot(*(seen[:, None] - self.path[None]).transpose(2, 0, 1)).argmin(axis=1)
                overlap = near < len(self.path) - 1
                differs = float(np.median(d[overlap] if overlap.any() else d)) > cfg.memory_jump
                self._disagree = self._disagree + 1 if differs else 0
                if differs and self._disagree <= cfg.memory_jump_frames:
                    seen = None
                elif differs:
                    self.path, self._disagree = self._extend_back(seen), 0
                    return
                elif cfg.memory_trim > 0 and d[0] > cfg.memory_trim and self._trimmed < cfg.memory_jump_frames:
                    # only the start is wrong (a piece of a solid line taken for a dash): keep the rest
                    good = np.nonzero(d <= 0.5 * cfg.memory_trim)[0]
                    seen = seen[good[0]:] if len(good) and len(seen) - good[0] >= 4 else None
                    self._trimmed += 1
                else:
                    self._trimmed = 0
        if seen is not None:
            first = int(np.argmin(np.hypot(*(self.path - seen[0]).T)))
            last = int(np.argmin(np.hypot(*(self.path - seen[-1]).T)))
            parts = [self.path[:first], seen]
            tail = self.path[last + 1:]
            if len(tail) and np.hypot(*(tail[0] - seen[-1])) < 1.0:
                parts.append(tail + (seen[-1] - self.path[last]))  # the corner seen a moment ago, further on
            self.path = _resample(np.vstack([p for p in parts if len(p)]))
        if lane.mode != DASHED or seen is None:
            self._follow_solids(lane)
        k = 0
        behind = 5.0 if cfg.plan_back else 2.0  # backing up needs the road behind the car again
        while k < len(self.path) and self.path[k, 1] < -behind:  # forget what is well behind the car
            k += 1
        self.path = self.path[k:]
        if len(self.path) < 4:
            self.path = None

    def _follow_solids(self, lane: LaneResult) -> None:
        """No dashes in view: correct and continue the remembered middle line half a road beside a solid line."""
        cfg, path, best = self.cfg, self.path, None
        votes, shift, count = np.zeros((2, 2)), np.zeros(2), 0
        tangent = np.gradient(path, axis=0)
        tangent /= np.maximum(1e-6, np.hypot(*tangent.T))[:, None]
        for solid in lane.solids:
            q = _resample(np.asarray(solid, float) + [0.0, cfg.axle_to_camera])
            if len(q) < 6:
                continue
            near = np.hypot(*(q[:, None] - path[None]).transpose(2, 0, 1)).argmin(axis=1)
            inside = (near > 0) & (near < len(path) - 1)  # the part beside the remembered line
            if inside.sum() < 4:
                continue
            idx = np.nonzero(inside)[0]
            if near[idx[-1]] < near[idx[0]]:  # make it run the way the car drives
                q, near, inside = q[::-1], near[::-1], inside[::-1]
                idx = np.nonzero(inside)[0]
            t, v = tangent[near[idx]], q[idx] - path[near[idx]]
            side = t[:, 1] * v[:, 0] - t[:, 0] * v[:, 1]  # + = this solid line is right of the middle line
            half = cfg.road_half_width
            off = float(np.median(side[: int(1.5 / STEP)]))  # from the near end: far away the memory is a guess
            if abs(abs(off) - half) > cfg.memory_jump:
                continue  # a line of another road, or the board's edge
            apart = np.nonzero(np.abs(side - off) > 0.6)[0]  # from here on the two lines do not run together
            n = int(apart[0]) if len(apart) else len(idx)
            if n < 4:
                continue
            idx, t, side = idx[:n], t[:n], side[:n]
            tq = np.gradient(q, axis=0)
            tq = np.stack([np.convolve(np.pad(tq[:, k], 2, mode="edge"), np.ones(5) / 5, "valid") for k in (0, 1)], axis=1)
            tq /= np.maximum(1e-6, np.hypot(*tq.T))[:, None]
            middle = q - math.copysign(half, off) * np.stack([tq[:, 1], -tq[:, 0]], axis=1)
            new = middle[idx[-1] + 1:]
            wrong = side - math.copysign(half, off)  # how far the memory is off here, across the road...
            across = np.stack([t[:, 1], -t[:, 0]], axis=1)
            votes += across.T @ across
            shift += across.T @ np.clip(wrong, -0.6, 0.6)
            count += len(idx)
            err = abs(abs(off) - half)
            keep = int(near[idx[-1]])  # the solid line bends where the memory runs on: believe the solid line
            if len(new) >= 4 and np.hypot(*(new[0] - path[keep])) < 1.5 and (best is None or err < best[0]):
                best = (err, new, keep)
        if count:  # ...so slide it back a little (around a corner this also corrects the distance driven)
            move = np.linalg.solve(votes / count + 0.15 * np.eye(2), shift / count)
            path = path + 0.25 * np.clip(move, -0.6, 0.6)
            self.path = path
        if best is not None:
            self.path = _resample(np.vstack([path[: best[2]], best[1]]))
        elif not count and cfg.memory_gap > 0:
            self._bridge_to_solid(lane)

    def _bridge_to_solid(self, lane: LaneResult) -> None:
        """Coming out of a hairpin the solid line is seen again AHEAD of the end of the memory, not beside it.

        Let the remembered bend go on (a guess, up to memory_gap) and accept a solid line that runs along that guess
        half a road beside it. Without this the memory ran out in the hairpin and the car took the next road."""
        cfg, path, best = self.cfg, self.path, None
        guess = np.vstack([path, self._continue(path, cfg.memory_gap, cfg.memory_gap)])
        tangent = np.gradient(guess, axis=0)
        tangent /= np.maximum(1e-6, np.hypot(*tangent.T))[:, None]
        for solid in lane.solids:
            q = _resample(np.asarray(solid, float) + [0.0, cfg.axle_to_camera])
            if len(q) < 6:
                continue
            near = np.hypot(*(q[:, None] - guess[None]).transpose(2, 0, 1)).argmin(axis=1)
            if near[-1] < near[0]:  # make it run the way the car drives
                q, near = q[::-1], near[::-1]
            idx = np.nonzero((near >= len(path) - 1) & (near < len(guess) - 1))[0][:6]
            if len(idx) < 3:
                continue
            t, v = tangent[near[idx]], q[idx] - guess[near[idx]]
            off = float(np.median(t[:, 1] * v[:, 0] - t[:, 0] * v[:, 1]))  # + = right of the middle line
            err = abs(abs(off) - cfg.road_half_width)
            tq = np.gradient(q, axis=0)
            tq /= np.maximum(1e-6, np.hypot(*tq.T))[:, None]
            along = float(np.median((tq[idx] * t).sum(axis=1)))
            if err > cfg.memory_jump or along < 0.7:  # another road, or a line across the road
                continue
            middle = q - math.copysign(cfg.road_half_width, off) * np.stack([tq[:, 1], -tq[:, 0]], axis=1)
            if best is None or err < best[0]:
                best = (err, middle[idx[0]:])
        if best is not None and len(best[1]) >= 4:
            self.path = _resample(np.vstack([path, best[1]]))

    @staticmethod
    def _until_kink(p: np.ndarray) -> np.ndarray:
        """Cut the seen line where it jumps sideways (two lines joined by mistake): no road bends that fast."""
        d = np.diff(p, axis=0)
        n = np.hypot(*d.T)
        a = np.degrees(np.arctan2(d[:, 0], d[:, 1]))
        for i in range(1, len(d)):
            if abs((a[i] - a[i - 1] + 180) % 360 - 180) > 70 and n[i] > 0.4:
                return p[: i + 1]
        return p

    @staticmethod
    def _continue(p: np.ndarray, length: float, decay: float) -> np.ndarray:
        """Where the line probably goes after its end: the bend goes on a little, then straight."""
        k = max(0, len(p) - 1 - int(1.5 / STEP))
        m = (k + len(p) - 1) // 2
        a0, a1 = (math.atan2(*(p[m] - p[k])), math.atan2(*(p[-1] - p[m]))) if m > k else (0.0, 0.0)
        bend = float(np.clip(((a1 - a0 + math.pi) % (2 * math.pi) - math.pi) / 0.75, -0.6, 0.6))  # rad per h
        q, a, out = p[-1].copy(), a1, []
        for i in range(int(length / STEP)):
            a += bend * STEP * max(0.0, 1.0 - i * STEP / decay)
            q = q + STEP * np.array([math.sin(a), math.cos(a)])
            out.append(q)
        return np.array(out)

    @staticmethod
    def _extend_back(seen: np.ndarray) -> np.ndarray:
        n = max(1, int(np.hypot(*seen[0]) / STEP))
        return np.vstack([seen[0] * np.linspace(0.0, 1.0, n, endpoint=False)[:, None], seen])

    # ------------------------------------------------------------------ the choice
    def _swing_out(self, line: np.ndarray) -> np.ndarray:
        """Enter a bend that is tighter than the car's circle from its outside, like a racing driver.

        On the hairpin board the circle is 6 cm wider than the bend: entering on the middle line the car must leave
        over the outer line, and then misses the next corner. Only the straight before the bend is moved."""
        cfg = self.cfg
        if cfg.plan_swing <= 0 or len(line) < 3:
            return line
        d = np.diff(line, axis=0)
        a = np.unwrap(np.arctan2(d[:, 0], d[:, 1]))
        ahead = line[:-1, 1] > -0.5
        if ahead.sum() < 8:
            return line
        bend = np.degrees(a - a[ahead][0])
        far = np.nonzero(ahead & (np.abs(bend) >= 60))[0]
        if len(far):
            side = float(np.sign(bend[far[0]]))
            start = int(np.nonzero(ahead & (bend * side >= 15))[0][0])
            radius = (far[0] - start) * STEP / math.radians(45)
            out = side * min(cfg.plan_swing, 2 * max(0.0, float(self._radius(side)) - radius))
            if abs(out) >= abs(self._swing[0]) or out * self._swing[0] < 0:
                self._swing = [out, 20]
        # the far end of the bend flickers: keep the decision for 20 pictures (0.8 s) while some of the bend is seen
        out, left = self._swing
        self._swing = [out, left - 1] if left > 1 else [0.0, 0]
        side = math.copysign(1.0, out)
        begun = np.nonzero(ahead & (bend * side >= 15))[0]
        if out == 0 or not len(begun):
            return line
        start = int(begun[0])
        a = np.append(a, a[-1])
        across = np.stack([np.cos(a), -np.sin(a)], axis=1)  # to the right of the line
        fade = np.clip(((start - np.arange(len(line))) * STEP + 1.0) / 1.5, 0.0, 1.0)  # back on the line in the bend
        return line - out * fade[:, None] * across

    def _back_up(self, line: np.ndarray, speed: float, dt: float) -> float | None:
        """Three-point turn: when no plan stays on the road, go back a little and try again from there.

        No corner rules: imagine a few back-ups (how far, which wheel), plan forward from the end of each, and take
        one only if that is clearly better than driving on. -> steering share while it lasts, None = drive forward."""
        cfg, here = self.cfg, self._odo + self._ahead
        if self._back is not None:
            b = self._back
            b[3] += dt
            if b[0] == "stop" and b[3] >= 0.2 and abs(self._rolling) < 0.4:
                b[0], b[3], b[4] = "back", 0.0, here - b[2]
            if b[0] == "back" and (here + 0.3 * self._rolling <= b[4] or b[3] > 2.5):  # it still rolls ~0.3 s
                b[0], b[3] = "turn", 0.0
            if b[0] == "turn":  # standing: put the wheels where the way forward needs them
                b[1] = self._best_plan(line, 0.0)[0]
                if b[3] >= 0.2 and abs(self._rolling) < 0.4:
                    self._back, self.drive = None, 1
                    return None
            self.drive = -1 if b[0] == "back" else 0
            return b[1]
        self.drive = 1
        if here - self._progress > cfg.plan_length:
            self._tries = 0
        self._best_plan(line, speed, self._few_plans)
        now, out = self._plan_worst, self._plan_out
        off = float(np.hypot(*line.T).min())
        if now < cfg.plan_back_from or self._tries >= cfg.plan_back_tries:
            self._trouble = 0
            return None
        best = None
        for share in (-1.0, 0.0, 1.0):
            for length in (1.5, 2.5, 3.5):
                turn = -share / float(self._radius(share))  # rad per h driven backward
                yaw = turn * length
                x, z = (0.0, -length) if share == 0 else ((math.cos(yaw) - 1) / turn, -math.sin(yaw) / turn)
                there = _to_new_frame(line, x, z, yaw)
                side = float(np.hypot(*(there - [0.0, 0.0]).T).min())  # the rear must stay on the road too
                if side > max(cfg.road_half_width, off + 0.2):  # (if it is off the road already: not further away)
                    continue
                self._best_plan(there, 0.0, self._few_plans)
                score = self._plan_out + 0.02 * length
                if best is None or score < best[0]:
                    best = (score, share, length)
        helps = best is not None and best[0] < (1.0 - cfg.plan_back_gain) * out
        self._trouble = self._trouble + 1 if helps else 0
        if self._trouble < cfg.plan_back_frames:
            return None
        self._trouble, self._tries, self._progress = 0, self._tries + 1, here
        self._back, self.drive = ["stop", best[1], best[2], 0.0, 0.0], 0
        return best[1]

    def _best_plan(self, line: np.ndarray, speed: float, plans: np.ndarray | None = None) -> tuple[float, float]:
        cfg = self.cfg
        plans, line = self._plans if plans is None else plans, line[::2].astype(np.float32)
        ds = max(0.5, cfg.plan_length / 16)
        n = int(round(cfg.plan_length / ds))
        first = max(1, int(round(max(cfg.plan_first, speed * 0.2) / ds)))
        phase = np.minimum(np.where(np.arange(n) < first, 0, 1 + (np.arange(n) - first) // max(1, (n - first) // 2)), 2)
        turn = plans / self._radius(plans)  # rad per h driven
        yaw = np.cumsum(turn[:, phase] * ds, axis=1)
        mid = yaw - turn[:, phase] * ds / 2
        cx = np.cumsum(np.sin(mid) * ds, axis=1) + cfg.axle_to_center * np.sin(yaw)
        cz = np.cumsum(np.cos(mid) * ds, axis=1) + cfg.axle_to_center * np.cos(yaw)
        cx, cz = cx.astype(np.float32), cz.astype(np.float32)
        d2 = (cx[..., None] - line[:, 0]) ** 2 + (cz[..., None] - line[:, 1]) ** 2
        k = d2.argmin(axis=2)
        d = np.sqrt(np.take_along_axis(d2, k[..., None], axis=2)[..., 0])
        known = k < len(line) - 1  # beyond the end of the known line there is nothing to compare with
        cost = np.where(known, d ** 2 + cfg.plan_edge_cost * np.maximum(0.0, d - cfg.plan_edge) ** 2, 0.0)
        cost = cost.sum(axis=1) / np.maximum(known.sum(axis=1), n // 3)
        # must move along the line, not turn away from it
        cost += np.where(known.any(axis=1), 0.0, 1e3)
        cost += cfg.plan_smooth * ((plans[:, 0] - self._last) ** 2 + 0.5 * (plans[:, 1] - plans[:, 0]) ** 2)
        cost += cfg.plan_effort * (plans ** 2).sum(axis=1)
        i = int(np.argmin(cost))
        best = plans[i]
        self._plan_worst = float(np.where(known[i], d[i], 0.0).max())  # h from the middle line
        beyond = np.where(known[i], np.maximum(0.0, d[i] - cfg.plan_edge), 0.0)
        self._plan_out = float(beyond.sum() / max(known[i].sum(), n // 3))  # how much of it is off the road
        return float(best[0]), float(np.abs(best[:2]).max())
