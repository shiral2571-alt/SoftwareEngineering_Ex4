"""FPV car simulator (SRS FR-25 .. FR-28, car gate 2).

- The car moves with a kinematic bicycle model, with steering lag, acceleration lag and command latency.
- The camera image is rendered with the **same pinhole model** the detector uses (horizon, focal
  length, camera 1 h above the floor), by projecting a top-down picture of the track. So the
  simulated video looks like the real FPV video: low camera, wide view, room above the horizon.
- The simulator knows the true track, so it measures what the real race measures: laps, lap times,
  and leaving the road (the car's center outside the solid edge lines).

World: x right, y down, in camera heights (h). Heading 0 = +x, positive = clockwise on screen.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field

import cv2
import numpy as np

from src.config import SimConfig, VisionConfig
from src.sim.track import Track


@dataclass
class SimStats:
    time: float = 0.0
    laps: int = 0
    lap_times: list[float] = field(default_factory=list)
    progress: float = 0.0  # h driven along the track from the start (the other way counts negative)
    off_track_frames: int = 0
    first_off_time: float | None = None
    abs_offset_sum: float = 0.0
    frames: int = 0

    @property
    def mean_abs_offset(self) -> float:
        return self.abs_offset_sum / max(1, self.frames)

    def as_dict(self) -> dict:
        return {
            "time_s": round(self.time, 2),
            "laps": self.laps,
            "lap_times_s": [round(t, 2) for t in self.lap_times],
            "progress_h": round(self.progress, 1),
            "off_track_frames": self.off_track_frames,
            "first_off_track_s": None if self.first_off_time is None else round(self.first_off_time, 2),
            "mean_abs_offset_h": round(self.mean_abs_offset, 3),
        }


class Simulator:
    def __init__(self, track: Track, cfg: SimConfig, vision: VisionConfig, seed: int = 0):
        self.track, self.cfg, self.vision = track, cfg, vision
        self.rng = np.random.default_rng(seed)
        board = track.style in ("board", "pink")
        period = vision.dash_period_board if board else vision.dash_period_mat
        self.floor_img, self.world_to_px, self.floor_color = track.draw(
            cfg.ppu, period, cfg.dash_fraction, cfg.line_width, seed=seed)
        self.background = self._make_background(seed)
        self.brightness = 1.0 + self.rng.uniform(-cfg.brightness_jitter, cfg.brightness_jitter)
        # a few precomputed noise images, reused in turn (much faster than new noise every frame)
        self._noise = [self.rng.normal(0, cfg.noise, (cfg.height, cfg.width, 1)).astype(np.int16)
                       for _ in range(4)] if cfg.noise > 0 else []
        self._frame_no = 0
        self.reset()

    # ------------------------------------------------------------ state
    def reset(self, start_index: int | None = None, reverse: bool | None = None, offset: float = 0.0,
              heading_error_deg: float = 0.0) -> None:
        """Put the car on the track (random place and direction if not given; SRS FR-10a)."""
        tr = self.track
        i = int(self.rng.integers(len(tr.center))) if start_index is None else start_index
        rev = bool(self.rng.integers(2)) if reverse is None else reverse
        x, y, th = tr.pose_at(i, rev)
        right = tr.right[i] * (-1 if rev else 1)
        self.x, self.y = x + right[0] * offset, y + right[1] * offset
        self.heading = th + math.radians(heading_error_deg)
        # the pose is the car's center; move to the rear axle
        self.x -= math.cos(self.heading) * self.cfg.wheelbase / 2
        self.y -= math.sin(self.heading) * self.cfg.wheelbase / 2
        self.direction = -1 if rev else 1
        self.steer = 0.0  # rad
        self.speed = 0.0  # h/s
        self.queue: deque = deque([(50.0, 0.0)] * self.cfg.latency_frames)
        self._idx, _ = tr.locate(self.center)
        self.stats = SimStats()

    @property
    def center(self) -> np.ndarray:
        return np.array([self.x + math.cos(self.heading) * self.cfg.wheelbase / 2,
                         self.y + math.sin(self.heading) * self.cfg.wheelbase / 2])

    @property
    def offset(self) -> float:
        """Signed distance of the car's center from the middle line (+ = right of the car's direction)."""
        _, off = self.track.locate(self.center, self._idx)
        return off * self.direction

    @property
    def off_track(self) -> bool:
        return abs(self.offset) > self.track.road_width / 2

    # ------------------------------------------------------------ physics
    def step(self, wheel: float, speed: float, dt: float | None = None) -> None:
        """Apply one command (Wheel %, Speed %) for one frame."""
        cfg = self.cfg
        dt = dt or 1.0 / cfg.fps
        self.queue.append((float(np.clip(wheel, 0, 100)), float(np.clip(speed, -100, 100))))  # < 0: reverse
        wheel, speed = self.queue.popleft()
        side = cfg.steer_scale_left if wheel < 50.0 else cfg.steer_scale_right  # weak side, like some real cars
        off = abs(wheel - 50.0)
        db = cfg.steer_deadband  # toy-car dead zone: small commands do not turn the wheels
        eff = 0.0 if off <= db else (off - db) / (50.0 - db) * 50.0 if db < 50 else 0.0
        steer_target = math.radians(math.copysign(eff, wheel - 50.0) / 50.0 * cfg.max_steer_deg * side)
        drag = cfg.turn_drag * (eff / 50.0 * side) ** 1.4 * max(0.0, 45.0 - abs(speed))  # % of speed lost with turned wheels
        speed_target = math.copysign(max(0.0, abs(speed) - drag), speed) / 100.0 * cfg.max_speed
        n = 4
        h = dt / n
        for _ in range(n):
            self.steer += (steer_target - self.steer) * min(1.0, h / max(cfg.steer_time, 1e-6))
            self.speed += (speed_target - self.speed) * min(1.0, h / max(cfg.speed_time, 1e-6))
            self.x += self.speed * math.cos(self.heading) * h
            self.y += self.speed * math.sin(self.heading) * h
            self.heading += self.speed / cfg.wheelbase * math.tan(self.steer) * h
        self._score(dt)

    def _score(self, dt: float) -> None:
        st, tr = self.stats, self.track
        prev = self._idx
        self._idx, off = tr.locate(self.center, self._idx)
        ds = tr.s[self._idx] - tr.s[prev]
        ds = (ds + tr.length / 2) % tr.length - tr.length / 2  # wrap around the loop
        st.progress += ds * self.direction
        st.time += dt
        st.frames += 1
        st.abs_offset_sum += abs(off)
        if abs(off) > tr.road_width / 2:
            st.off_track_frames += 1
            if st.first_off_time is None:
                st.first_off_time = st.time
        while abs(st.progress) >= (st.laps + 1) * tr.length:  # a lap in either direction counts
            st.laps += 1
            st.lap_times.append(st.time - sum(st.lap_times))

    # ------------------------------------------------------------ rendering
    def _make_background(self, seed: int) -> np.ndarray:
        """Above the horizon: a simple room (wall, furniture) all around the car, as a 360 deg panorama
        (focal pixels per radian), so it slides sideways when the car turns, like a real room."""
        rng = np.random.default_rng(seed + 1)
        f = self.vision.focal * self.cfg.width
        w, h = max(self.cfg.width, int(round(2 * math.pi * f))), int(self.vision.horizon * self.cfg.height) + 2
        img = np.zeros((h, w, 3), np.uint8)
        for y in range(h):
            img[y] = np.array([205, 205, 200]) - 40 * (y / h)  # wall, darker near the floor
        for _ in range(int(8 * w / self.cfg.width)):  # tables, cupboards, legs
            x0, bw = int(rng.uniform(0, w)), int(rng.uniform(20, 160))
            y0 = int(rng.uniform(0.2, 0.8) * h)
            color = [(90, 120, 150), (70, 70, 70), (150, 170, 190)][int(rng.integers(3))]
            cv2.rectangle(img, (x0, y0), (x0 + bw, h), color, -1)
        return img

    def render(self) -> np.ndarray:
        """The FPV camera image (BGR, cfg.width x cfg.height)."""
        cfg, v = self.cfg, self.vision
        W, H = cfg.width, cfg.height
        cx, yh, f = v.camera_x * W, v.horizon * H, v.focal * W
        d = np.array([math.cos(self.heading), math.sin(self.heading)])
        r = np.array([-d[1], d[0]])  # right of the car (y down)
        cam = np.array([self.x, self.y]) + d * cfg.camera_ahead
        # image pixel (u, v) -> floor point cam + Z*d + X*r, with X=(u-cx)/(v-yh), Z=f/(v-yh) (camera height = 1)
        img_to_world = np.array([
            [r[0], cam[0], f * d[0] - cx * r[0] - yh * cam[0]],
            [r[1], cam[1], f * d[1] - cx * r[1] - yh * cam[1]],
            [0.0, 1.0, -yh],
        ])
        M = self.world_to_px @ img_to_world
        img = cv2.warpPerspective(self.floor_img, M, (W, H), flags=cv2.WARP_INVERSE_MAP | cv2.INTER_LINEAR,
                                  borderMode=cv2.BORDER_CONSTANT, borderValue=self.floor_color)
        top = int(yh) + 1
        # the room seen in the car's heading (turning right slides it to the left)
        cols = (int(round(self.heading * f)) + np.arange(W)) % self.background.shape[1]
        img[:top] = self.background[:top, cols]
        if cfg.blur > 0:
            img = cv2.GaussianBlur(img, (0, 0), cfg.blur)
        if abs(self.brightness - 1.0) > 1e-3:
            img = cv2.convertScaleAbs(img, alpha=self.brightness)
        if self._noise:
            self._frame_no += 1
            img = np.clip(img.astype(np.int16) + self._noise[self._frame_no % len(self._noise)], 0, 255).astype(np.uint8)
        return img

    def top_view(self, size: int = 400, trail: list | None = None) -> np.ndarray:
        """Small map of the whole track with the car (for the live view)."""
        img = self.floor_img
        s = size / max(img.shape[:2])
        out = cv2.resize(img, (int(img.shape[1] * s), int(img.shape[0] * s)), interpolation=cv2.INTER_AREA)

        def px(p):
            q = self.world_to_px @ np.array([p[0], p[1], 1.0])
            return int(q[0] * s), int(q[1] * s)

        if trail:
            cv2.polylines(out, [np.array([px(p) for p in trail], np.int32).reshape(-1, 1, 2)], False, (255, 120, 0), 2)
        c = self.center
        tip = c + 2.0 * np.array([math.cos(self.heading), math.sin(self.heading)])
        color = (0, 0, 255) if self.off_track else (0, 200, 0)
        cv2.circle(out, px(c), 6, color, -1)
        cv2.line(out, px(c), px(tip), color, 2)
        return out
