"""One step of the control loop: frame -> middle line -> (wheel, speed) -> overlay.

The pipeline knows nothing about where frames come from or where commands go (SRS NFR-14).
"""

from __future__ import annotations

import time
from dataclasses import dataclass

import numpy as np

from src.config import Config
from src.control.controller import Command, Controller
from src.vision.lane_detector import LaneDetector, LaneResult
from src.vision.overlay import draw_overlay


@dataclass
class StepResult:
    lane: LaneResult
    command: Command
    overlay: np.ndarray
    process_ms: float  # detection + control + overlay time


class Pipeline:
    def __init__(self, cfg: Config):
        self.cfg = cfg
        self.detector = LaneDetector(cfg.vision)
        self.controller = Controller(cfg.control)

    def reset(self) -> None:
        self.detector.reset()
        self.controller.reset()

    def step(self, image: np.ndarray, dt: float, fps: float | None = None, extra: str | None = None,
             show_lines: bool = False) -> StepResult:
        t0 = time.perf_counter()
        lane = self.detector.detect(image)
        cmd = self.controller.update(lane, dt)
        overlay = draw_overlay(image, lane, cmd, fps=fps, extra=extra, show_lines=show_lines)
        return StepResult(lane, cmd, overlay, (time.perf_counter() - t0) * 1000)
