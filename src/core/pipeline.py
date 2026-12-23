"""One step of the control loop: frame -> middle line -> (wheel, speed) -> overlay.

The pipeline knows nothing about where frames come from or where commands go (SRS NFR-14).
"""

from __future__ import annotations

import time
from dataclasses import dataclass

import numpy as np

from src.config import Config
from src.control.controller import Command, Controller
from src.vision.gyro import CameraGyro
from src.vision.lane_detector import LaneDetector, LaneResult
from src.vision.overlay import draw_overlay


@dataclass
class StepResult:
    lane: LaneResult
    command: Command
    overlay: np.ndarray
    process_ms: float  # detection + control + overlay time
    suggested: Command | None = None  # the controller's command (differs from `command` when overridden)


class Pipeline:
    def __init__(self, cfg: Config):
        self.cfg = cfg
        self.detector = LaneDetector(cfg.vision)
        self.controller = Controller(cfg.control)
        self.gyro = CameraGyro(cfg.vision.focal)

    def reset(self) -> None:
        self.detector.reset()
        self.controller.reset()
        self.gyro.reset()

    def step(self, image: np.ndarray, dt: float, fps: float | None = None, extra: str | None = None,
             show_lines: bool = False, override: Command | None = None,
             moving: bool = True) -> StepResult:
        """One loop step. `override` (e.g. manual driving) replaces the controller's command;
        the algorithm still runs, so `suggested` shows what it would have done. `moving=False`: the car is
        stopped and gets no commands (the turn planner must not think it drives)."""
        t0 = time.perf_counter()
        lane = self.detector.detect(image)
        turned = self.gyro.update(image)  # degrees since the last frame, from the background
        suggested = self.controller.update(lane, dt, turned)
        cmd = override if override is not None else suggested
        if override is not None or not moving:
            self.controller.planner.really_sent(*((cmd.wheel, cmd.speed) if moving else (50.0, 0.0)))
        if override is not None and cmd.target is None:
            cmd.target = suggested.target
        overlay = draw_overlay(image, lane, cmd, fps=fps, extra=extra, show_lines=show_lines)
        return StepResult(lane, cmd, overlay, (time.perf_counter() - t0) * 1000, suggested)
