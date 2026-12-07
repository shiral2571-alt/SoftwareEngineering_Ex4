"""Live video from the car's camera, always the newest frame (SRS FR-3, NFR-2).

OpenCV reading an RTSP stream keeps a queue of frames. If our loop is even a little slower than the
camera, that queue grows and we end up driving on video that is seconds old. So a background thread
reads frames as fast as they arrive and keeps only the newest one; the control loop always gets the
latest frame and older ones are dropped.

Works with any OpenCV source: an RTSP URL (the car), or a video file (for testing without the car;
files are played at their own frame rate so they behave like a live camera).
"""

from __future__ import annotations

import os
import threading
import time
from dataclasses import dataclass

import cv2
import numpy as np


@dataclass
class LiveFrame:
    index: int  # frame number since the stream was opened (counts dropped frames too)
    time: float  # seconds since the stream was opened, when the frame arrived
    image: np.ndarray


class LatestFrameSource:
    def __init__(self, url: str, open_timeout: float = 5.0, transport: str = ""):
        self.url = url
        is_file = os.path.exists(url)
        if not is_file:  # low-latency FFmpeg options; must be set before opening
            opts = ["fflags;nobuffer", "flags;low_delay"]
            if transport:
                opts.insert(0, f"rtsp_transport;{transport}")
            os.environ["OPENCV_FFMPEG_CAPTURE_OPTIONS"] = "|".join(opts)
        params = [cv2.CAP_PROP_OPEN_TIMEOUT_MSEC, int(open_timeout * 1000),
                  cv2.CAP_PROP_READ_TIMEOUT_MSEC, int(open_timeout * 1000)]
        self._cap = cv2.VideoCapture(url, cv2.CAP_FFMPEG, params)
        if not self._cap.isOpened():
            raise ConnectionError(f"Cannot open video: {url}")
        self._cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self.size = (int(self._cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(self._cap.get(cv2.CAP_PROP_FRAME_HEIGHT)))
        self.reported_fps = self._cap.get(cv2.CAP_PROP_FPS) or 0.0
        self._pace = 1.0 / self.reported_fps if is_file and self.reported_fps > 0 else 0.0
        self._cond = threading.Condition()
        self._latest: LiveFrame | None = None
        self._last_returned = -1
        self._received = 0
        self._arrivals: list[float] = []
        self._ended = False
        self._t0 = time.perf_counter()
        self._running = True
        self._thread = threading.Thread(target=self._reader, name="video-reader", daemon=True)
        self._thread.start()

    def _reader(self) -> None:
        next_t = time.perf_counter()
        while self._running:
            ok, image = self._cap.read()
            if not ok:
                with self._cond:
                    self._ended = True
                    self._cond.notify_all()
                return
            if self._pace:  # a file: behave like a camera running at the file's frame rate
                next_t += self._pace
                time.sleep(max(0.0, next_t - time.perf_counter()))
            now = time.perf_counter() - self._t0
            with self._cond:
                self._latest = LiveFrame(self._received, now, image)
                self._received += 1
                self._arrivals.append(now)
                del self._arrivals[:-100]
                self._cond.notify_all()

    def read(self, timeout: float = 0.5) -> LiveFrame | None:
        """The newest frame not returned before; None if none arrives within `timeout` seconds."""
        deadline = time.perf_counter() + timeout
        with self._cond:
            while self._latest is None or self._latest.index == self._last_returned:
                left = deadline - time.perf_counter()
                if self._ended or left <= 0:
                    return None
                self._cond.wait(left)
            self._last_returned = self._latest.index
            return self._latest

    @property
    def ended(self) -> bool:
        return self._ended

    @property
    def received(self) -> int:
        return self._received

    @property
    def fps(self) -> float:
        """Measured arrival rate over the last frames."""
        a = self._arrivals
        return (len(a) - 1) / (a[-1] - a[0]) if len(a) >= 2 and a[-1] > a[0] else 0.0

    def seconds_since_last_frame(self) -> float:
        a = self._arrivals
        return (time.perf_counter() - self._t0) - a[-1] if a else float("inf")

    def close(self) -> None:
        self._running = False
        self._thread.join(timeout=2)
        self._cap.release()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()
