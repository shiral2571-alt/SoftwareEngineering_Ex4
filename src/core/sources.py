"""Frame sources: where frames come from (SRS FR-1 .. FR-3).

Every source yields `Frame` objects, so the pipeline does not care whether frames come from a
recorded video, the simulator, or the live car.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Iterator

import cv2
import numpy as np


@dataclass
class Frame:
    index: int  # frame number in the original source, from 0
    time: float  # seconds from the start of the source
    image: np.ndarray  # BGR


class VideoFileSource:
    """Reads every frame of a video file, in order (FR-1)."""

    def __init__(self, path: str | Path):
        self.path = Path(path)
        self._cap = cv2.VideoCapture(str(self.path))
        if not self._cap.isOpened():
            raise FileNotFoundError(f"Cannot open video: {self.path}")
        self.fps = self._cap.get(cv2.CAP_PROP_FPS) or 25.0
        self.frame_count = int(self._cap.get(cv2.CAP_PROP_FRAME_COUNT))
        self.size = (int(self._cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(self._cap.get(cv2.CAP_PROP_FRAME_HEIGHT)))

    def __iter__(self) -> Iterator[Frame]:
        index = 0
        while True:
            ok, image = self._cap.read()
            if not ok:
                break
            yield Frame(index=index, time=index / self.fps, image=image)
            index += 1

    def close(self) -> None:
        self._cap.release()
