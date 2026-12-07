"""Record a run: original video, overlay video, and the commands CSV (SRS FR-17 .. FR-19).

Output folder: recordings/<YYYYmmdd-HHMMSS>_<name>/
  original.<ext>   the input video (copied as-is for a file source, otherwise written frame by frame)
  overlay.mp4      frames with the middle line and Wheel/Speed drawn on them
  commands.csv     time,frame,wheel,speed - one row per original frame
"""

from __future__ import annotations

import csv
import shutil
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np

CSV_COLUMNS = ["time", "frame", "wheel", "speed"]


def new_run_dir(base: str | Path, name: str) -> Path:
    stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
    d = Path(base) / f"{stamp}_{name}"
    d.mkdir(parents=True, exist_ok=True)
    return d


class Recorder:
    def __init__(self, out_dir: str | Path, fps: float, size: tuple[int, int], original_file: str | Path | None = None):
        self.dir = Path(out_dir)
        self.dir.mkdir(parents=True, exist_ok=True)
        self.fps, self.size = fps, size
        fourcc = cv2.VideoWriter_fourcc(*"mp4v")
        self._overlay = cv2.VideoWriter(str(self.dir / "overlay.mp4"), fourcc, fps, size)
        self._original = None
        if original_file is not None:
            shutil.copy2(original_file, self.dir / f"original{Path(original_file).suffix}")
        else:
            self._original = cv2.VideoWriter(str(self.dir / "original.mp4"), fourcc, fps, size)
        self._csv_file = open(self.dir / "commands.csv", "w", newline="", encoding="utf-8")
        self._csv = csv.writer(self._csv_file)
        self._csv.writerow(CSV_COLUMNS)

    def write(self, frame_index: int, time: float, original: np.ndarray, overlay: np.ndarray, wheel: float, speed: float) -> None:
        self._csv.writerow([f"{time:.3f}", frame_index, f"{wheel:.1f}", f"{speed:.1f}"])
        self._overlay.write(overlay)
        if self._original is not None:
            self._original.write(original)

    def close(self) -> None:
        self._overlay.release()
        if self._original is not None:
            self._original.release()
        self._csv_file.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()
