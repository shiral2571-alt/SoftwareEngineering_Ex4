"""All tunable parameters in one place (SRS FR-14).

Defaults live in the dataclasses below. `config.toml` in the repo root overrides any of them,
so parameters can be tuned without touching code.
"""

from __future__ import annotations

import tomllib
from dataclasses import dataclass, field, fields, is_dataclass
from pathlib import Path

DEFAULT_CONFIG_PATH = Path(__file__).resolve().parent.parent / "config.toml"


@dataclass
class VisionConfig:
    """Lane detection. Distances on the ground are in units of the camera's height above the floor (h)."""

    # Every frame is resized to this width before processing (resolution independence, FR-8b).
    work_width: int = 480
    # Line color: "auto" (decide per frame), "board" (black lines on white), "mat" (white lines on dark).
    track: str = "auto"
    # "auto": the floor view is a board if its median brightness (HSV value, 0-255) is above this.
    # Measured: mat ~50; boards 115-160 (course videos and our car's camera).
    auto_bright_threshold: int = 85
    # On the mat, line pixels must be whitish: saturation (0-255) at most this.
    mat_max_saturation: int = 70

    # --- camera model for the bird's-eye view (measured from the sample videos) ---
    horizon: float = 0.5  # horizon row, fraction of image height
    focal: float = 0.6  # focal length, fraction of image width (0.6 = about 80 deg field of view)
    camera_x: float = 0.5  # optical center column, fraction of image width
    # Area of the floor that is analyzed: X = -bev_x .. +bev_x to the sides, up to bev_z ahead.
    bev_x: float = 4.0
    bev_z: float = 12.0
    bev_ppu: int = 20  # bird's-eye pixels per h

    # --- track size, per surface (measured on the sample videos), in h ---
    road_width_board: float = 3.0  # distance between the two solid edge lines
    road_width_mat: float = 5.6
    dash_period_board: float = 1.4  # distance from one dash to the next
    dash_period_mat: float = 2.0

    # --- line pixels ---
    line_kernel: int = 13  # bird's-eye pixels; must be wider than a line
    min_line_contrast: int = 40  # 0-255, after the top-hat / black-hat filter

    # --- dashes and solid lines (sizes in h) ---
    dash_min_length: float = 0.25
    dash_max_length: float = 1.8
    dash_min_width: float = 0.06
    dash_max_width: float = 0.35
    dash_min_fill: float = 0.6
    edge_min_length: float = 2.5  # a blob at least this long is a solid line
    edge_max_bend: float = 1.0  # solid lines wider than this (curved in view) are not used for the fallback

    # --- linking dashes into the middle line ---
    # center-to-center distance between linked dashes, in dash periods (2.3 allows one missing dash)
    link_min_periods: float = 0.45
    link_max_periods: float = 2.3
    link_max_angle_deg: float = 35.0
    min_dashes: int = 2
    start_max_z: float = 6.0  # the chain must start within this distance ahead of the camera
    # Scoring of candidate chains.
    start_dist_weight: float = 1.0  # per h of distance between the chain start and the expected position
    side_weight: float = 2.0  # bonus when solid lines are seen half a road width to the side
    on_edge_weight: float = 4.0  # penalty when the chain runs on top of a solid line

    # Keep the last good line for this many frames when detection fails.
    hold_frames: int = 8
    # Hysteresis against flicker between two roads (seen on the pink board): a line that jumps more
    # than jump_distance (h) away from the line followed so far is trusted only after it is seen in
    # jump_confirm_frames frames in a row; until then the previous line is kept.
    jump_distance: float = 1.2
    jump_confirm_frames: int = 5


@dataclass
class ControlConfig:
    # Target point: this far ahead along the middle line, in camera heights (h) on the floor.
    lookahead: float = 4.0
    # Car geometry for pure pursuit (calibrate on the real car): wheelbase, camera position ahead
    # of the rear axle, and the wheel angle at Wheel 0 % / 100 %.
    wheelbase: float = 1.5
    camera_ahead: float = 1.0
    max_steer_deg: float = 30.0
    # How sharply the car really turns to each side, relative to max_steer_deg (1 = as specified).
    # Many of the course cars turn weaker to one side: a left circle twice as big as the right one
    # -> steer_strength_left = 0.5. The controller then steers harder (and slows down) to that side.
    steer_strength_left: float = 1.0
    steer_strength_right: float = 1.0
    # Toy-car steering is often not proportional: small commands do not turn the wheels (dead zone).
    # Any steering command then starts from at least steer_min % (then proportional up to 50 % = full lock).
    steer_min: float = 0.0
    # Extra multiplier on the pure-pursuit steering (1 = pure geometry).
    steer_gain: float = 1.0
    # Damping on change of the target angle.
    steer_damping: float = 0.0
    max_wheel_offset: float = 50.0  # % from straight (50 = full lock)
    # Speed in % of the configured maximum.
    max_speed: float = 60.0
    min_speed: float = 30.0
    # Slow down this much per % of wheel offset.
    speed_per_wheel: float = 0.8
    # When the line is lost: search for it by driving slowly in a circle toward the side it was
    # last seen on (the camera sweeps around); stop if it is still lost after `search_time` seconds.
    search_speed: float = 20.0  # %
    search_wheel: float = 35.0  # % from straight
    search_time: float = 8.0  # s (about one full circle at the defaults)
    # Sharp corners: look along the line ahead; if it turns by >= corner_angle_deg within
    # corner_preview (h), slow down to corner_speed x the limit, and when the corner is within
    # corner_turn_in x the car's turning radius, steer at full lock (turn in early, cutting inside).
    corners: bool = False  # superseded by plan + memory (sim pink: 1 lap with it, 10 without)
    corner_angle_deg: float = 40.0
    corner_preview: float = 6.0
    corner_turn_in: float = 1.6  # car 2026-12-15: 1.3 turned ~1 s late; sim course/square/random 6/6 at 30 %
    corner_speed: float = 0.6
    # Commit to a corner once full lock starts: keep full lock until the line ahead runs straight ahead
    # (within corner_exit_deg, nearest point within corner_exit_offset h) for corner_exit_frames frames,
    # after at least corner_hold_min s; give up after corner_hold_max s. Pink-board hairpins took ~7 s
    # of full lock by hand at 30 %; following the line frame by frame let go after 1-3 s.
    corner_commit: bool = False  # sim square 6/6 -> 3/6 with it (turned too far); sharp_commit instead
    corner_hold_min: float = 0.1
    corner_hold_max: float = 10.0
    corner_exit_deg: float = 35.0
    corner_exit_offset: float = 2.0
    corner_exit_frames: int = 2
    # The line alone asks for |wheel - 50| >= sharp_from (%) for sharp_frames frames in a row -> full lock
    # and commit, like a corner. Car 2026-12-15: hairpins held at 82-90 % for 5-6 s (bend out of view).
    # 0 = off.
    sharp_from: float = 0.0  # off: superseded by plan + memory (was 30)
    sharp_frames: int = 4
    sharp_commit: bool = True
    # Path memory (src/control/memory.py): keep following the line seen ahead when the view is unclear
    # (mid-hairpin the camera looks off the board). The car's motion is estimated from the commands:
    # odo_speed_full = h per second at Speed 100 % (sim: [sim] max_speed; CALIBRATE on the real car),
    # odo_latency_frames = frames until a command acts, odo_speed_time = speed lag (s).
    # Corner planning (src/control/planner.py): steer toward a point plan_lookahead h ALONG a smoothed
    # line that stays within (road width / 2 - plan_margin) h of the middle line (enter wide, cut the
    # inside, exit wide), instead of a point `lookahead` h away in a straight line.
    plan: bool = True
    plan_lookahead: float = 3.0
    plan_margin: float = 0.6
    plan_iterations: int = 60
    plan_feedforward: bool = False  # sim: course 6/6 -> 2/6 with it. Steer at least the planned line's own bend (between start..end h ahead)
    plan_ff_start: float = 0.5
    plan_ff_end: float = 2.5
    memory: bool = True
    memory_max_dist: float = 10.0  # h driven without a clear view -> forget (a hairpin is ~8 h long)
    memory_min_ahead: float = 1.0  # h of remembered line ahead needed to use it
    memory_join: float = 0.8  # h: remembered line continues what is seen if its end is this close
    memory_extend: float = 3.0  # h: continue the remembered line past its end (with its last curvature)
    memory_extend_turn: float = 180.0  # deg: at most this much more turning, until the line is seen clearly
    odo_speed_full: float = 20.0
    odo_latency_frames: int = 2
    odo_speed_time: float = 0.3
    # What to do when the line is lost: "reverse" = back up straight (the way the car came) until the
    # line is seen again; "circle" = the slow circle above. Reverse is the only reverse an autonomous
    # run may use.
    lost_mode: str = "reverse"
    reverse_pause: float = 0.3  # s standing still before backing up
    reverse_speed: float = 30.0  # % of the car's reverse range
    # % counter-steer while backing up, away from the line's last side (0 = straight back). Default 0:
    # the line is often lost after following a WRONG line, and then that side is wrong too (car tests).
    reverse_wheel: float = 0.0
    reverse_time: float = 3.0  # s of backing up; still lost after that -> stop


@dataclass
class SimConfig:
    """Simulator (SRS FR-25 .. FR-28). Floor distances in camera heights (h), like the detector."""

    # Rendered camera image (the real board videos are 848x478).
    width: int = 848
    height: int = 478
    fps: float = 25.0
    # Car: kinematic bicycle model.
    wheelbase: float = 1.5  # h
    camera_ahead: float = 1.0  # camera position ahead of the rear axle, h
    max_steer_deg: float = 30.0  # wheel angle at Wheel 0 % / 100 %
    # A car whose steering is weaker to one side (like several course cars): 0.5 = half the angle.
    steer_scale_left: float = 1.0
    steer_scale_right: float = 1.0
    # Steering dead zone in % of wheel command: smaller commands do not turn the wheels (like toy cars).
    steer_deadband: float = 0.0
    max_speed: float = 20.0  # h per second at Speed 100 %
    steer_time: float = 0.08  # seconds for the steering to follow a new command (servo lag)
    speed_time: float = 0.3  # seconds for the speed to follow a new command (acceleration)
    latency_frames: int = 2  # frames between a command being sent and the car reacting (WiFi)
    # Track drawing (defaults = hand-drawn board measured from the videos).
    road_width: float = 3.0
    dash_period: float = 1.4
    dash_fraction: float = 0.5  # dash length / period
    line_width: float = 0.11
    ppu: int = 24  # track picture pixels per h
    # Realism effects on the rendered image.
    blur: float = 1.2  # Gaussian blur sigma in pixels (0 = off)
    noise: float = 6.0  # image noise standard deviation (0-255)
    brightness_jitter: float = 0.08  # random brightness change per run (fraction)


@dataclass
class CarConfig:
    """The real RC car (SRS 5.1). Defaults from the course starter repo (naomital/my-car-control);
    the byte ranges must be calibrated on your own car with `python check_car.py`."""

    ip: str = "172.16.11.1"
    control_port: int = 23458
    video_url: str = "rtsp://172.16.11.1/live/ch00_1"
    rtsp_transport: str = ""  # "" = FFmpeg default, or "udp" / "tcp" if the stream is unreliable
    # This car's camera model (from `python calibrate_camera.py`); 0 = use [vision] horizon / focal.
    # Applied only when driving the car (run_car, check_car, run_web --car), so the course videos
    # keep their own camera model.
    camera_horizon: float = 0.0
    camera_focal: float = 0.0
    # This car's steering strength per side (0 = use [control]): right circle diameter / left circle
    # diameter for the left side, e.g. left circle twice as big -> steer_strength_left = 0.5.
    steer_strength_left: float = 0.0
    steer_strength_right: float = 0.0
    # Real speed at Speed 100 %, in camera heights (h) per second, for the path memory's dead reckoning
    # (0 = keep [control] odo_speed_full). Measure: time over a known distance at 30 % and 60 %;
    # 1 h = road width in cm / [vision] road_width_board.
    speed_full: float = 0.0
    # Steering dead zone of this car: every steering command starts from at least this % (0 = not set).
    steer_min: float = 0.0
    # 16-byte drive packet: template, and which bytes hold steering, throttle and the checksum
    base_packet: str = "ca 47 d5 00 00 00 00 00 66 80 80 80 00 00 80 99"
    steering_byte: int = 9
    throttle_byte: int = 10
    checksum_byte: int = 14
    checksum_inputs: tuple = (9, 10, 11)  # the checksum is the XOR of these bytes
    # Calibration: steering byte at Wheel 0 % (full left) / 50 % / 100 % (full right).
    # If the car turns the wrong way, swap steer_left and steer_right.
    steer_left: int = 0x40
    steer_center: int = 0x80
    steer_right: int = 0xC0
    # Throttle byte when stopped, at the smallest Speed that moves the car, and at Speed 100 %.
    # Values below throttle_stop drive backward. Autonomous driving never reverses; manual driving may
    # (S key), between throttle_reverse_min (slowest) and throttle_reverse_full (Speed -100 %).
    throttle_stop: int = 0x80
    throttle_min: int = 0x84
    throttle_full: int = 0xA0
    throttle_reverse_min: int = 0x7C
    throttle_reverse_full: int = 0x60
    # Sending: commands are re-sent at this rate (the car stops itself if it hears nothing).
    send_hz: float = 25.0
    # Safety (NFR-4): stop the car if the control loop sends no new command / gets no video for this long.
    command_timeout: float = 0.5
    video_timeout: float = 0.5


@dataclass
class WebConfig:
    """Phone web app (SRS FR-20 .. FR-24)."""

    port: int = 5000
    # Safety: stop the car if the phone page has not been heard from for this long (0 = off).
    client_timeout: float = 3.0
    # Live view sent to the phone: smaller and compressed, since the phone may share the car's WiFi.
    jpeg_width: int = 640
    jpeg_quality: int = 70


@dataclass
class Config:
    vision: VisionConfig = field(default_factory=VisionConfig)
    control: ControlConfig = field(default_factory=ControlConfig)
    sim: SimConfig = field(default_factory=SimConfig)
    car: CarConfig = field(default_factory=CarConfig)
    web: WebConfig = field(default_factory=WebConfig)


def _apply(obj, values: dict) -> None:
    for f in fields(obj):
        if f.name not in values:
            continue
        current = getattr(obj, f.name)
        if is_dataclass(current):
            _apply(current, values[f.name])
        else:
            setattr(obj, f.name, type(current)(values[f.name]))
    unknown = set(values) - {f.name for f in fields(obj)}
    if unknown:
        raise ValueError(f"Unknown config keys in [{type(obj).__name__}]: {sorted(unknown)}")


def use_car_camera(cfg: Config) -> Config:
    """Switch to the car's own calibration: camera model ([car] camera_horizon / camera_focal) and
    steering strength per side ([car] steer_strength_left / right). Used when driving the car."""
    if cfg.car.camera_horizon > 0:
        cfg.vision.horizon = cfg.car.camera_horizon
    if cfg.car.camera_focal > 0:
        cfg.vision.focal = cfg.car.camera_focal
    if cfg.car.steer_strength_left > 0:
        cfg.control.steer_strength_left = cfg.car.steer_strength_left
    if cfg.car.steer_strength_right > 0:
        cfg.control.steer_strength_right = cfg.car.steer_strength_right
    if cfg.car.speed_full > 0:
        cfg.control.odo_speed_full = cfg.car.speed_full
    if cfg.car.steer_min > 0:
        cfg.control.steer_min = cfg.car.steer_min
    return cfg


def load_config(path: str | Path | None = None) -> Config:
    """Defaults, overridden by the TOML file (if it exists)."""
    cfg = Config()
    p = Path(path) if path else DEFAULT_CONFIG_PATH
    if p.exists():
        with open(p, "rb") as fh:
            _apply(cfg, tomllib.load(fh))
    return cfg


def use_sim_motion(cfg: Config) -> Config:
    """In the simulator the car's real speed and command latency are known: the path memory's dead
    reckoning uses them (the real car's values come from its calibration file)."""
    cfg.control.odo_speed_full = cfg.sim.max_speed
    cfg.control.odo_latency_frames = cfg.sim.latency_frames
    cfg.control.odo_speed_time = cfg.sim.speed_time
    return cfg
