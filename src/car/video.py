"""Live video from the car's camera, always the newest frame (SRS FR-3, NFR-2).

OpenCV reading an RTSP stream keeps a queue of frames. If our loop is even a little slower than the
camera, that queue grows and we end up driving on video that is seconds old. So a background thread
reads frames as fast as they arrive and keeps only the newest one; the control loop always gets the
latest frame and older ones are dropped.

Works with any OpenCV source: an RTSP URL (the car), or a video file (for testing without the car;
files are played at their own frame rate so they behave like a live camera).

Two ways to decode the car's stream ([car] video_backend):
- "opencv": OpenCV's built-in FFmpeg, with low-delay options (no input buffer, no RTP reorder wait).
- "ffmpeg": the ffmpeg program as a separate process that scales the picture down and pipes raw frames
  to us (no Python lock contention, smaller frames). Needs ffmpeg on the PATH or `pip install imageio-ffmpeg`.
Car 2026-12-21 with "opencv" (old options): median video delay 512 ms. `check_car.py --latency-compare`
measures every variant on the car and prints the best setting.
"""

from __future__ import annotations

import os
import shutil
import subprocess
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


def find_ffmpeg() -> str | None:
    """The ffmpeg program: on the PATH, or the one shipped with the imageio-ffmpeg package."""
    exe = shutil.which("ffmpeg")
    if exe:
        return exe
    try:
        import imageio_ffmpeg  # pip install imageio-ffmpeg (a static ffmpeg build)
        return imageio_ffmpeg.get_ffmpeg_exe()
    except Exception:
        return None


def opencv_options(transport: str = "", low_delay: bool = True) -> str:
    """OPENCV_FFMPEG_CAPTURE_OPTIONS for a live RTSP stream."""
    opts = ["fflags;nobuffer", "flags;low_delay"]
    if low_delay:  # don't wait to reorder late RTP packets, start fast
        opts += ["max_delay;0", "reorder_queue_size;0", "probesize;32768", "analyzeduration;100000"]
    if transport:
        opts.insert(0, f"rtsp_transport;{transport}")
    return "|".join(opts)


def ffmpeg_command(exe: str, url: str, size: tuple[int, int], transport: str = "udp") -> list[str]:
    """ffmpeg reading the stream with every low-delay option, scaling to `size`, raw BGR to stdout."""
    cmd = [exe, "-hide_banner", "-nostats", "-loglevel", "error"]
    live = url.lower().startswith(("rtsp:", "rtp:", "udp:"))
    if live and transport:
        cmd += ["-rtsp_transport", transport]
    if live:  # RTSP-only options (ffmpeg refuses them for a file)
        cmd += ["-max_delay", "0", "-reorder_queue_size", "0"]
        cmd += ["-fflags", "nobuffer+discardcorrupt", "-flags", "low_delay", "-probesize", "32768",
                "-analyzeduration", "100000"]
    else:  # a file (testing): play it at its own speed, like a camera (-re stalls with nobuffer)
        cmd += ["-re"]
    cmd += ["-i", url,
            # passthrough: one output frame per camera frame. The car's camera does not report its frame
            # rate (ffmpeg sees "90k tbr") and without this ffmpeg duplicated every frame thousands of times
            # (~3000 frames/s on the car: the pipe filled with stale copies).
            "-an", "-fps_mode", "passthrough", "-vf", f"scale={size[0]}:{size[1]}", "-pix_fmt", "bgr24", "-f", "rawvideo",
            "-flush_packets", "1", "-"]
    return cmd


class LatestFrameSource:
    def __init__(self, url: str, open_timeout: float = 5.0, transport: str = "", backend: str = "opencv",
                 scale_width: int = 640, low_delay: bool = True):
        self.url = url
        is_file = os.path.exists(url)
        self._proc = None
        self._cap = None
        self.backend = backend  # a file can use ffmpeg too (testing the pipe without the car)
        if not is_file:  # low-latency FFmpeg options; must be set before opening
            os.environ["OPENCV_FFMPEG_CAPTURE_OPTIONS"] = opencv_options(transport, low_delay)
        params = [cv2.CAP_PROP_OPEN_TIMEOUT_MSEC, int(open_timeout * 1000),
                  cv2.CAP_PROP_READ_TIMEOUT_MSEC, int(open_timeout * 1000)]
        self._cap = cv2.VideoCapture(url, cv2.CAP_FFMPEG, params)
        if not self._cap.isOpened():
            raise ConnectionError(f"Cannot open video: {url}")
        self._cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self.size = (int(self._cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(self._cap.get(cv2.CAP_PROP_FRAME_HEIGHT)))
        self.reported_fps = self._cap.get(cv2.CAP_PROP_FPS) or 0.0
        self._pace = 1.0 / self.reported_fps if is_file and self.reported_fps > 0 and backend != "ffmpeg" else 0.0
        exe = find_ffmpeg() if self.backend == "ffmpeg" else None
        if self.backend == "ffmpeg" and exe is None:
            # never block a race over a missing tool: keep OpenCV (about 2x the video delay)
            print("WARNING: ffmpeg not found (pip install imageio-ffmpeg) - using OpenCV video, more delay")
            self.backend = "opencv"
        if self.backend == "ffmpeg":
            self._cap.release()  # OpenCV only told us the stream's size
            self._cap = None
            if not is_file:
                time.sleep(1.0)  # let the camera close OpenCV's session first (some allow one client)
            w0, h0 = self.size
            w = min(scale_width, w0) if scale_width > 0 else w0
            h = int(round(h0 * w / w0 / 2)) * 2
            self.size = (w, h)
            self._frame_bytes = w * h * 3
            self._proc = subprocess.Popen(ffmpeg_command(exe, url, self.size, transport or "udp"),
                                          stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                                          stdin=subprocess.DEVNULL, bufsize=0)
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

    def _read_pipe(self) -> tuple[bool, np.ndarray | None]:
        """One raw frame from ffmpeg's stdout (reads may return partial chunks)."""
        buf = bytearray(self._frame_bytes)
        view, got = memoryview(buf), 0
        while got < self._frame_bytes:
            n = self._proc.stdout.readinto(view[got:])
            if not n:
                return False, None
            got += n
        w, h = self.size
        return True, np.frombuffer(buf, np.uint8).reshape(h, w, 3)

    def _reader(self) -> None:
        next_t = time.perf_counter()
        while self._running:
            ok, image = self._read_pipe() if self._proc is not None else self._cap.read()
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
        if self._proc is not None:
            self._proc.kill()  # unblocks the reader thread
        self._thread.join(timeout=2)
        if self._proc is not None:
            try:
                self._proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                pass
        if self._cap is not None:
            self._cap.release()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()
