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
    dash_max_length: float = 2.5  # up to edge_min_length: the white board has dashes of 1.8-2.4 h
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
    corners: bool = True
    corner_angle_deg: float = 40.0
    corner_preview: float = 6.0
    # Turn in when a full-lock turn would end on the line after the bend, minus this lead (h): the distance
    # driven before a command takes effect (~0.27 s video+loop at 30 % = ~1 h). < 0 = old rule (corner_turn_in).
    corner_lead: float = 1.0
    corner_turn_in: float = 1.6  # car 2026-12-15: 1.3 turned ~1 s late; sim course/square/random 6/6 at 30 %
    corner_speed: float = 0.85  # x the limit on the way into a corner (0.6 = 18 % at limit 30: the car crawled)
    turn_speed: float = 1.0  # x the limit while committed to full lock (the circle does not depend on speed)
    # Commit to a corner once full lock starts: keep full lock until the line ahead runs straight ahead
    # (within corner_exit_deg, nearest point within corner_exit_offset h) for corner_exit_frames frames,
    # after at least corner_hold_min s; give up after corner_hold_max s. Pink-board hairpins took ~7 s
    # of full lock by hand at 30 %; following the line frame by frame let go after 1-3 s.
    corner_commit: bool = False  # sim square 6/6 -> 3/6 with it (turned too far); sharp_commit instead
    corner_hold_min: float = 0.1
    corner_hold_max: float = 30.0  # s, last resort only (10 s cut hairpins short: ~14 s at 18 %)
    corner_max_turn: float = 200.0  # deg the car turned (camera gyro) -> the corner is over
    # A bend of >= hairpin_deg in view (pink-board hairpins ~150-180 deg): the look-ahead's full lock is
    # always committed, and the car does not steer to the outside before it. 0 = off.
    hairpin_deg: float = 100.0
    hairpin_min_turn: float = 0.5  # x the bend seen: turn at least this much (camera gyro) before letting go
    corner_exit_deg: float = 35.0
    # Planned hairpin manoeuvre (off by default; for tracks with hairpins). See Controller._plan_step.
    plan_hairpins: bool = False
    plan_detect_deg: float = 60.0  # the whole visible line bends at least this much...
    plan_vote_frames: int = 7  # ...in plan_vote_min of the last plan_vote_frames frames -> latch the plan
    plan_vote_min: int = 4
    plan_speed_full: float = 14.0  # h/s at speed 100 % (car: 60 cm in 1.76 s at 60 %) - counts the distance down
    plan_wide: float = 0.8  # h: approach this far on the outside of the line
    plan_turn_in: float = 1.0  # h: full lock when the bend is this close (~ distance driven during the delay)
    plan_min_turn: float = 15.0  # gyro deg (reads ~75 % of real, so ~20 deg) before the planned turn may end...
    # (car 2026-12-23: with 45 a 90 deg corner was held to ~225 deg: the dashes ran straight after ~27 deg already)
    plan_exit_deg: float = 20.0  # ...and then only when REAL dashes (not the edge fallback) run this straight ahead
    # (a 90 deg corner then ends after ~90 deg, a U-turn goes on: it used to end on a false "straight" edge line)
    plan_cancel_deg: float = 30.0  # at turn-in, the line just ahead points this far the OTHER way -> drop the plan
    plan_timeout: float = 4.0  # s without seeing the bend again -> drop the plan
    # Turn planner (src/control/planner.py): remembers the line, predicts the car, tries many steering plans.
    # Replaces the corner / hairpin / sharp-turn rules above. The car values are measured per car (cars/*.toml).
    planner: bool = False
    turn_radius_right: float = 3.7  # h, the circle of the rear axle at Wheel 100 % / 0 %
    turn_radius_left: float = 5.3
    car_speed_full: float = 17.5  # h/s at Speed 100 %
    command_delay: float = 0.28  # s from a command until the camera shows its effect
    axle_to_camera: float = 1.35  # h
    axle_to_center: float = 0.95  # h
    gyro_scale: float = 1.0  # real turn / turn read by the camera gyro
    road_half_width: float = 1.83  # h, middle line to solid line (camera pictures of 2026-12-23: 3.66 h wide)
    memory_jump: float = 1.0  # h: a line this far from the remembered one is another line...
    memory_jump_frames: int = 25  # ...unless it is seen this many frames in a row (5: took the next road on the hairpin board)
    memory_trim: float = 1.0  # h: cut the start of the seen line where it is this far from the memory; 0 = off
    memory_gap: float = 6.0  # h past the end of the memory in which a solid line seen again continues it; 0 = off
    memory_blind: float = 3.0  # h driven past the end of the remembered line before it counts as lost
    memory_bend: float = 1.5  # h: past the remembered end a bend is assumed to go on this far, fading out
    plan_length: float = 8.0  # h driven in imagination
    plan_first: float = 1.0  # h with the first wheel position
    plan_edge: float = 0.9  # h from the middle line where the car's side reaches the solid line
    plan_edge_cost: float = 4.0
    plan_smooth: float = 0.05  # cost of moving the wheel
    plan_swing: float = 0.0  # h: enter a bend tighter than the car's circle up to this far from its outside; 0 = off
    plan_effort: float = 0.01  # cost of turning at all
    # Back up in a bend the car cannot make in one go (run_car.py --back-up). Off by default.
    plan_back: bool = False
    plan_back_from: float = 1.3  # h: the best plan leaves the middle line this far -> look for a back-up that helps...
    plan_back_gain: float = 0.4  # ...and do it only if the plan after it is off the road this much less (share)
    plan_back_frames: int = 3  # pictures in a row, so one wrong picture does not stop the car
    plan_back_pace: float = 0.35  # real / expected speed backward (car 2026-12-24, filmed from above: 6 back-ups, 0.27-0.48)
    plan_back_tries: int = 3  # back-ups without plan_length of progress; then drive on (never back and forth for ever)
    plan_turn_speed: float = 0.83  # x the limit at full lock...
    plan_turn_min: float = 0.0  # ...but not below this % (or the limit); 0 = off. At 25 % our car often stands still in a turn
    corner_exit_offset: float = 2.0
    corner_exit_frames: int = 2
    # The line alone asks for |wheel - 50| >= sharp_from (%) for sharp_frames frames in a row -> full lock
    # and commit, like a corner. Car 2026-12-15: hairpins held at 82-90 % for 5-6 s (bend out of view).
    # 0 = off.
    sharp_from: float = 30.0
    sharp_frames: int = 4
    sharp_heading_deg: float = 55.0  # the first 2 h of the line point >= this to one side: in the bend -> full lock; 0 = off (sim: 45 hurt square corners)
    sharp_commit: bool = True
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
    # Turned front wheels brake a slow toy car (car 2026-12-23: full lock at 25 % = 15 deg/s, at 33 % = 56 deg/s).
    turn_drag: float = 0.0  # 0 = off, 1 = as measured on our car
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
    # How the stream is decoded (src/car/video.py): "opencv" (built-in) or "ffmpeg" (separate process,
    # scaled to video_scale_width; needs ffmpeg or `pip install imageio-ffmpeg`). video_low_delay adds
    # FFmpeg options that skip the RTP reorder wait. Pick with `check_car.py --latency-compare`.
    video_backend: str = "opencv"
    video_scale_width: int = 640
    video_low_delay: bool = True
    # Frames per second the camera really sends, for the recorded videos (0 = believe the stream). Our car's stream
    # says 30 but sends 25: the videos ran 1.2 x too fast and did not match the times in commands.csv.
    video_fps: float = 0.0
    # This car's camera model (from `python calibrate_camera.py`); 0 = use [vision] horizon / focal.
    # Applied only when driving the car (run_car, check_car, run_web --car), so the course videos
    # keep their own camera model.
    camera_horizon: float = 0.0
    camera_focal: float = 0.0
    # This car's steering strength per side (0 = use [control]): right circle diameter / left circle
    # diameter for the left side, e.g. left circle twice as big -> steer_strength_left = 0.5.
    steer_strength_left: float = 0.0
    steer_strength_right: float = 0.0
    # Steering dead zone of this car: every steering command starts from at least this % (0 = not set).
    steer_min: float = 0.0
    # This car for the turn planner (src/control/planner.py), measured from an overhead video; 0 = use [control].
    planner: bool = False  # drive this car with the planner (run_car.py --old-rules switches it off)
    turn_radius_right: float = 0.0  # h, circle of the rear axle at full lock
    turn_radius_left: float = 0.0
    car_speed_full: float = 0.0  # h/s at Speed 100 %
    command_delay: float = 0.0  # s from a command until the camera shows its effect
    gyro_scale: float = 0.0  # real turn / turn read by the camera gyro
    min_line_contrast: int = 0  # [vision] min_line_contrast for this car's camera (0 = keep it)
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
    if cfg.car.min_line_contrast > 0:
        cfg.vision.min_line_contrast = cfg.car.min_line_contrast
    if cfg.car.steer_strength_left > 0:
        cfg.control.steer_strength_left = cfg.car.steer_strength_left
    if cfg.car.steer_strength_right > 0:
        cfg.control.steer_strength_right = cfg.car.steer_strength_right
    if cfg.car.steer_min > 0:
        cfg.control.steer_min = cfg.car.steer_min
    cfg.control.planner = cfg.control.planner or cfg.car.planner
    for name in ("turn_radius_right", "turn_radius_left", "car_speed_full", "command_delay", "gyro_scale"):
        if getattr(cfg.car, name) > 0:
            setattr(cfg.control, name, getattr(cfg.car, name))
    return cfg


def load_config(path: str | Path | None = None) -> Config:
    """Defaults, overridden by the TOML file (if it exists)."""
    cfg = Config()
    p = Path(path) if path else DEFAULT_CONFIG_PATH
    if p.exists():
        with open(p, "rb") as fh:
            _apply(cfg, tomllib.load(fh))
    return cfg


def video_source_args(car) -> dict:
    """Keyword arguments for LatestFrameSource from the [car] settings."""
    return dict(transport=car.rtsp_transport, backend=car.video_backend, scale_width=car.video_scale_width,
                low_delay=car.video_low_delay)
