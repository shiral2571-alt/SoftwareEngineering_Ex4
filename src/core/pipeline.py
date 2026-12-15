"""One step of the control loop: frame -> middle line -> (wheel, speed) -> overlay.

The pipeline knows nothing about where frames come from or where commands go (SRS NFR-14).
"""

from __future__ import annotations

import time
from dataclasses import dataclass

import numpy as np

from src.config import Config
from src.control.controller import Command, Controller
from src.control.memory import PathMemory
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
        self.memory = PathMemory(cfg.control)
        self.controller.road_width = {"board": cfg.vision.road_width_board, "mat": cfg.vision.road_width_mat}

    def reset(self) -> None:
        self.detector.reset()
        self.controller.reset()
        self.memory.reset()

    def step(self, image: np.ndarray, dt: float, fps: float | None = None, extra: str | None = None,
             show_lines: bool = False, override: Command | None = None) -> StepResult:
        """One loop step. `override` (e.g. manual driving) replaces the controller's command;
        the algorithm still runs, so `suggested` shows what it would have done."""
        t0 = time.perf_counter()
        lane = self.memory.update(self.detector.detect(image))
        suggested = self.controller.update(lane, dt)
        cmd = override if override is not None else suggested
        self.memory.move(cmd.wheel, cmd.speed, dt)  # the command sent now moves the remembered line
        if override is not None and cmd.target is None:
            cmd.target = suggested.target
        overlay = draw_overlay(image, lane, cmd, fps=fps, extra=extra, show_lines=show_lines)
        return StepResult(lane, cmd, overlay, (time.perf_counter() - t0) * 1000, suggested)
