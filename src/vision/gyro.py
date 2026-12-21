"""Camera gyro: how much the car turned since the last frame, measured from the image itself.

The upper part of the picture (walls, furniture, ceiling) is far away, so when the car turns it
slides sideways across the image by about focal * tan(turn) pixels, while driving forward hardly
moves it. Phase correlation of that band between two frames gives the sideways shift, hence the
turn. No car model is needed, so it is the same on every car (car tests 2026-12-15: manual hairpins
~18 deg/s at Speed 30 %, autonomous ~11 deg/s at 18 %; same circle, only slower).

+ = turned right (clockwise seen from above), in degrees.
"""

from __future__ import annotations

import math

import cv2
import numpy as np


class CameraGyro:
    def __init__(self, focal: float, band: float = 0.45, scale: float = 0.5):
        self.focal = focal  # focal length as a fraction of the image width ([vision] focal)
        self.band = band  # top fraction of the image used (far away background)
        self.scale = scale  # work at a lower resolution (speed)
        self._prev: np.ndarray | None = None
        self._window: np.ndarray | None = None

    def reset(self) -> None:
        self._prev = None

    def update(self, frame: np.ndarray) -> float:
        """The turn since the previous frame, in degrees (+ = right); 0 for the first frame."""
        h, w = frame.shape[:2]
        top = frame[: max(2, int(self.band * h))]
        gray = cv2.cvtColor(top, cv2.COLOR_BGR2GRAY) if top.ndim == 3 else top
        small = cv2.resize(gray, (max(8, int(w * self.scale)), max(4, int(top.shape[0] * self.scale))),
                           interpolation=cv2.INTER_AREA).astype(np.float32)
        if self._window is None or self._window.shape != small.shape:
            self._window = cv2.createHanningWindow((small.shape[1], small.shape[0]), cv2.CV_32F)
            self._prev = None
        prev, self._prev = self._prev, small
        if prev is None:
            return 0.0
        (dx, _dy), _resp = cv2.phaseCorrelate(prev, small, self._window)
        f_px = self.focal * w * self.scale
        return math.degrees(math.atan(-dx / max(f_px, 1e-6)))
