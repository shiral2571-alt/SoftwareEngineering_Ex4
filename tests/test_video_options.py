"""Low-delay video settings (src/car/video.py) - no car, no ffmpeg needed."""

import cv2
import numpy as np

from src.car.video import LatestFrameSource, ffmpeg_command, opencv_options


def test_opencv_low_delay_options():
    opts = opencv_options("udp", low_delay=True)
    assert opts.startswith("rtsp_transport;udp")
    for o in ("fflags;nobuffer", "flags;low_delay", "max_delay;0", "reorder_queue_size;0"):
        assert o in opts
    assert "max_delay" not in opencv_options("", low_delay=False)


def test_ffmpeg_command_scales_and_pipes_raw_frames():
    cmd = ffmpeg_command("ffmpeg", "rtsp://car/live", (640, 360), "udp")
    assert cmd[cmd.index("-rtsp_transport") + 1] == "udp" and "-reorder_queue_size" in cmd
    assert "-reorder_queue_size" not in ffmpeg_command("ffmpeg", "data/4.mp4", (640, 360), "udp")  # file: RTSP-only options refused
    assert cmd.index("-fflags") < cmd.index("-i")  # input options come before the input
    assert "-re" in ffmpeg_command("ffmpeg", "data/4.mp4", (640, 360), "")
    assert "scale=640:360" in cmd and cmd[-1] == "-" and "rawvideo" in cmd and "bgr24" in cmd
    assert cmd[cmd.index("-fps_mode") + 1] == "passthrough"  # car camera reports no frame rate: never duplicate


class ChunkyPipe:
    """Like ffmpeg's stdout: reads may return fewer bytes than asked for."""

    def __init__(self, data: bytes, chunk: int):
        self.data, self.pos, self.chunk = data, 0, chunk

    def readinto(self, view) -> int:
        n = min(len(view), self.chunk, len(self.data) - self.pos)
        view[:n] = self.data[self.pos:self.pos + n]
        self.pos += n
        return n


class FakeProc:
    def __init__(self, stdout):
        self.stdout = stdout


def test_pipe_reader_assembles_a_frame_from_partial_reads():
    w, h = 8, 4
    frame = np.arange(w * h * 3, dtype=np.uint8).reshape(h, w, 3)
    src = LatestFrameSource.__new__(LatestFrameSource)
    src.size, src._frame_bytes = (w, h), w * h * 3
    src._proc = FakeProc(ChunkyPipe(frame.tobytes() * 2, chunk=7))
    for _ in range(2):
        ok, img = src._read_pipe()
        assert ok and np.array_equal(img, frame)
    assert src._read_pipe() == (False, None)  # stream ended


def test_ffmpeg_backend_reads_a_video_file_if_ffmpeg_is_installed(tmp_path):
    import cv2
    import pytest
    from src.car.video import find_ffmpeg
    if find_ffmpeg() is None:
        pytest.skip("ffmpeg not installed")
    path = str(tmp_path / "clip.avi")
    out = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*"MJPG"), 25, (320, 240))
    for k in range(30):
        out.write(np.full((240, 320, 3), k * 8, np.uint8))
    out.release()
    src = LatestFrameSource(path, backend="ffmpeg", scale_width=160)
    try:
        f = src.read(timeout=5.0)
        assert f is not None and f.image.shape == (120, 160, 3)
    finally:
        src.close()


def test_missing_ffmpeg_falls_back_to_opencv_instead_of_failing(tmp_path, monkeypatch):
    """Race safety: a laptop without ffmpeg must still drive (with OpenCV's longer delay)."""
    import src.car.video as video
    path = str(tmp_path / "clip.avi")
    out = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*"MJPG"), 25, (320, 240))
    for i in range(10):
        out.write(np.full((240, 320, 3), i * 20, np.uint8))
    out.release()
    monkeypatch.setattr(video, "find_ffmpeg", lambda: None)
    src = video.LatestFrameSource(path, backend="ffmpeg")
    try:
        assert src.backend == "opencv"
        assert src.read(timeout=3.0) is not None
    finally:
        src.close()
