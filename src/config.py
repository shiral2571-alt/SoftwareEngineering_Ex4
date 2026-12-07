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
    # Every frame is resized to this width before processing (resolution independence, FR-8b).
    work_width: int = 480
    # Only the part of the image below this fraction of the height is searched (the road).
    roi_top: float = 0.55
    # Line color: "auto" (decide per frame), "board" (black lines on white), "mat" (white lines on dark).
    track: str = "auto"
    # Median ROI brightness above this means a light surface (board) in "auto" mode.
    auto_bright_threshold: int = 120
    # On the mat, line pixels must be whitish: saturation (0-255) at most this.
    mat_max_saturation: int = 70
    # Size of the morphological kernel that finds thin lines; must be wider than a line.
    line_kernel: int = 21
    # Minimum line contrast (0-255) after the top-hat / black-hat filter.
    min_line_contrast: int = 40
    # A dash: small blob, not too long, mostly filled.
    dash_min_area: int = 12
    dash_max_length: float = 0.22  # fraction of work_width
    dash_max_width: float = 0.12  # fraction of work_width
    dash_min_fill: float = 0.35
    # Linking dashes into the center line.
    link_max_angle_deg: float = 40.0
    link_max_gap: float = 0.25  # fraction of work_width
    min_dashes: int = 2
    # Minimum empty gap between two linked dashes, as a fraction of the shorter dash's length.
    dash_min_gap: float = 0.25
    # How strongly to prefer a dash chain that starts near the car over a longer one further away.
    start_dist_weight: float = 10.0
    # The first dash of the chain must be in the lower part of the road area (fraction of its height).
    start_max_height: float = 0.6
    # A solid edge line: a long blob.
    edge_min_length: float = 0.25  # fraction of work_width
    # Keep the last good line for this many frames when detection fails.
    hold_frames: int = 8
    # Where the car's camera is, horizontally (0.5 = image center).
    camera_x: float = 0.5


@dataclass
class ControlConfig:
    # The target point is this far along the middle line from the car (fraction of image height).
    lookahead: float = 0.3
    # Steering: wheel offset (in %) per degree of target angle.
    steer_gain: float = 1.0
    # Damping on change of the target angle.
    steer_damping: float = 0.0
    max_wheel_offset: float = 50.0  # % from straight (50 = full lock)
    # Speed in % of the configured maximum.
    max_speed: float = 60.0
    min_speed: float = 30.0
    # Slow down this much per % of wheel offset.
    speed_per_wheel: float = 0.8
    # When the line is lost: this speed, then stop after `stop_after_lost` seconds.
    lost_speed: float = 20.0
    stop_after_lost: float = 1.0


@dataclass
class Config:
    vision: VisionConfig = field(default_factory=VisionConfig)
    control: ControlConfig = field(default_factory=ControlConfig)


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


def load_config(path: str | Path | None = None) -> Config:
    """Defaults, overridden by the TOML file (if it exists)."""
    cfg = Config()
    p = Path(path) if path else DEFAULT_CONFIG_PATH
    if p.exists():
        with open(p, "rb") as fh:
            _apply(cfg, tomllib.load(fh))
    return cfg
