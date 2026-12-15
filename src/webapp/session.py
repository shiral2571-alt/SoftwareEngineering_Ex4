"""The control loop behind the web app (SRS FR-20 .. FR-24).

A DriveSession runs the pipeline in a background thread on one of three backends:
  SimBackend    the simulator (works anywhere, no car needed)
  CarBackend    the real car: RTSP video in, UDP commands out
  VideoBackend  a recorded video, commands go nowhere (rehearsal)

Frames are always processed, so the phone shows the live view also while stopped; the car only
moves between Start and Stop. Every Start..Stop is recorded as one run in recordings/.
"""

from __future__ import annotations

import copy
import json
import threading
import traceback
import time
from collections import Counter
from dataclasses import dataclass, field

import cv2
import numpy as np

from src.config import Config
from src.control.controller import Command
from src.core.pipeline import Pipeline
from src.core.recorder import Recorder, new_run_dir


# ------------------------------------------------------------------ backends
class SimBackend:
    name = "simulator"
    live_original = True

    def __init__(self, cfg: Config, track: str = "course", style: str = "board", seed: int = 0, realtime: bool = True):
        from src.sim.simulator import Simulator
        from src.sim.track import Track

        from src.config import use_sim_motion

        use_sim_motion(cfg)  # the path memory moves with the simulated car's known speed
        road = cfg.vision.road_width_mat if style == "mat" else cfg.vision.road_width_board
        self.track_name = track
        self.sim = Simulator(Track.make(track, style=style, road_width=road), cfg.sim, cfg.vision, seed=seed)
        self.sim.reset()
        self.fps = cfg.sim.fps
        self.size = (cfg.sim.width, cfg.sim.height)
        self.realtime = realtime
        self._next = time.perf_counter()
        self._t = 0.0

    def read(self):
        if self.realtime:  # run at the camera's frame rate, like the real car
            self._next += 1.0 / self.fps
            time.sleep(max(0.0, self._next - time.perf_counter()))
            if time.perf_counter() - self._next > 1.0:  # fell far behind (e.g. debugger): resync
                self._next = time.perf_counter()
        self._t += 1.0 / self.fps
        return self.sim.render(), self._t

    def apply(self, wheel: float, speed: float, armed: bool, allow_reverse: bool = False) -> None:
        if not armed:
            wheel, speed = 50.0, 0.0
        self.sim.step(wheel, speed if allow_reverse else max(0.0, speed))

    def restart(self) -> None:
        self.sim.reset()

    def start_run(self) -> None:
        """Laps and lap times count from Start, not from when the simulator was opened."""
        from src.sim.simulator import SimStats
        self.sim.stats = SimStats()

    def info(self) -> dict:
        st = self.sim.stats
        return {"track": self.track_name, "laps": st.laps, "lap_times": [round(t, 1) for t in st.lap_times],
                "off_road": self.sim.off_track, "off_road_frames": st.off_track_frames}

    def close(self) -> None:
        pass


class CarBackend:
    name = "car"
    live_original = True

    def __init__(self, cfg: Config, video_url: str | None = None):
        from src.car.link import CarLink
        from src.car.video import LatestFrameSource

        self.cfg = cfg.car
        self.src = LatestFrameSource(video_url or cfg.car.video_url, open_timeout=5, transport=cfg.car.rtsp_transport)
        self.link = CarLink(cfg.car)
        self.fps = self.src.reported_fps or 25.0
        self.size = self.src.size

    def read(self):
        f = self.src.read(timeout=self.cfg.video_timeout)
        if f is None:
            if self.link.armed:  # video frozen: stop the car (NFR-4)
                self.link.disarm()
            return None
        return f.image, f.time

    def apply(self, wheel: float, speed: float, armed: bool, allow_reverse: bool = False) -> None:
        if armed and not self.link.armed:
            self.link.arm()
        elif not armed and self.link.armed:
            self.link.disarm()
        self.link.set(wheel, speed, allow_reverse=allow_reverse)

    def restart(self) -> None:
        pass

    def info(self) -> dict:
        return {"camera_fps": round(self.src.fps, 1), "packets_sent": self.link.packets_sent,
                "send_error": self.link.last_error}

    def close(self) -> None:
        self.link.close()
        self.src.close()


class VideoBackend(CarBackend):
    """A recorded video as if it were the car's camera; commands are sent nowhere (127.0.0.1)."""

    name = "video"
    live_original = False

    def __init__(self, cfg: Config, path: str):
        cfg = copy.deepcopy(cfg)
        cfg.car.ip, cfg.car.control_port = "127.0.0.1", 23458
        self._path, self._cfg = path, cfg
        super().__init__(cfg, video_url=path)

    def read(self):
        item = super().read()
        if item is None and self.src.ended:  # loop the video
            self.src.close()
            from src.car.video import LatestFrameSource
            self.src = LatestFrameSource(self._path)
        return item


# ------------------------------------------------------------------ session
@dataclass
class Status:
    backend: str = ""
    driving: bool = False
    mode: str = "lost"  # what the detector sees: dashed / edges / hold / lost
    note: str = ""
    wheel: float = 50.0
    speed: float = 0.0
    speed_limit: float = 60.0
    fps: float = 0.0
    driving_time: float = 0.0
    recording: str | None = None
    video_ok: bool = True
    extra: dict = field(default_factory=dict)


class DriveSession:
    def __init__(self, cfg: Config, backend, record: bool = True, out_dir: str = "recordings",
                 jpeg_width: int = 640, jpeg_quality: int = 70):
        self.cfg = copy.deepcopy(cfg)
        self.backend = backend
        self.record, self.out_dir = record, out_dir
        self.jpeg_width, self.jpeg_quality = jpeg_width, jpeg_quality
        self.pipe = Pipeline(self.cfg)
        self.status = Status(backend=backend.name, speed_limit=self.cfg.control.max_speed)
        self._lock = threading.Lock()
        self._frame_cond = threading.Condition()
        self._jpeg: bytes | None = None
        self._jpeg_id = 0
        self._armed = False
        self._rec: Recorder | None = None
        self._run_info: dict = {}
        self._last_client = time.perf_counter()
        self._running = True
        self._thread = threading.Thread(target=self._loop, name="drive-session", daemon=True)
        self._thread.start()

    # ------------------------------------------------------------ commands from the web page
    def start(self) -> None:
        with self._lock:
            if self._armed:
                return
            self.pipe.reset()
            if hasattr(self.backend, "start_run"):
                self.backend.start_run()
            self._armed = True
            self.status.driving = True
            self.status.driving_time = 0.0
            self.status.note = ""
            if self.record:
                d = new_run_dir(self.out_dir, f"{self.backend.name}")
                self._rec = Recorder(d, self.backend.fps, self.backend.size, save_original=True)
                self._run_info = {"dir": d, "frames": 0, "t0": None, "modes": Counter()}
                self.status.recording = str(d)

    def stop(self) -> None:
        with self._lock:
            self._armed = False
            self.status.driving = False
            self._close_recording()

    def set_speed_limit(self, pct: float) -> None:
        pct = float(min(max(pct, 0.0), 100.0))
        with self._lock:
            self.pipe.controller.set_speed_limit(pct)  # real top speed; turns slow down in proportion
            self.status.speed_limit = pct

    def restart(self) -> None:
        with self._lock:
            self._armed = False
            self._close_recording()
            self.backend.restart()
            self.pipe.reset()

    def client_seen(self) -> None:
        self._last_client = time.perf_counter()

    def snapshot(self) -> dict:
        with self._lock:
            d = self.status.__dict__.copy()
        d["extra"] = dict(d["extra"])
        return d

    # ------------------------------------------------------------ video for the page
    def wait_jpeg(self, last_id: int, timeout: float = 1.0) -> tuple[int, bytes | None]:
        with self._frame_cond:
            if self._jpeg_id == last_id:
                self._frame_cond.wait(timeout)
            return self._jpeg_id, self._jpeg

    # ------------------------------------------------------------ the loop
    def _close_recording(self) -> None:
        if self._rec is not None:
            self._rec.close()
            info = self._run_info
            n = max(1, info["frames"])
            summary = {"backend": self.backend.name, "frames": info["frames"],
                       "driving_time_s": round(self.status.driving_time, 2),
                       "speed_limit_pct": self.status.speed_limit,
                       "detected_dashed_pct": round(100 * info["modes"]["dashed"] / n, 1),
                       **self.backend.info()}
            (info["dir"] / "summary.json").write_text(json.dumps(summary, indent=2, default=str))
            self._rec = None

    def _loop(self) -> None:
        last_t, times = None, []
        while self._running:
            try:
                last_t = self._iteration(last_t, times)
            except Exception as e:  # never die silently with the car moving: stop and show the error
                traceback.print_exc()
                with self._lock:
                    self._armed = False
                    self._close_recording()
                    self.status.driving = False
                    self.status.note = f"ERROR - STOPPED: {type(e).__name__}: {e}"[:120]
                try:
                    self.backend.apply(50.0, 0.0, False)
                except Exception:
                    pass
                time.sleep(0.2)

    def _iteration(self, last_t, times):
        cfg = self.cfg
        if True:
            item = self.backend.read()
            if item is None:
                with self._lock:
                    self.status.video_ok = False
                    if self._armed:
                        self._armed = False
                        self._close_recording()
                        self.status.note = "VIDEO LOST - STOPPED"
                return last_t
            image, t = item
            dt = 1.0 / self.backend.fps if last_t is None else max(1e-3, t - last_t)
            last_t = t
            timeout = cfg.web.client_timeout
            with self._lock:
                if self._armed and timeout > 0 and time.perf_counter() - self._last_client > timeout:
                    self._armed = False  # the phone stopped talking to us: safety stop
                    self._close_recording()
                    self.status.note = "PHONE DISCONNECTED - STOPPED"
                armed = self._armed
                fps = 1000.0 / np.mean(times[-25:]) if times else None
                # while stopped, the video shows what is really sent (straight, speed 0), not the suggestion
                res = self.pipe.step(image, dt, fps=fps,
                                     extra=("DRIVING" if armed else "STOPPED") + f"  limit {self.status.speed_limit:.0f}%",
                                     override=None if armed else Command(wheel=50.0, speed=0.0))
                cmd = res.command if armed else res.suggested
                speed = max(-self.status.speed_limit, min(cmd.speed, self.status.speed_limit)) if armed else 0.0
                wheel = cmd.wheel if armed else 50.0
                reverse_ok = armed and cmd.allow_reverse  # only the lost-line recovery may reverse
                if not reverse_ok:
                    speed = max(0.0, speed)
                self.backend.apply(wheel, speed, armed, reverse_ok)
                if armed:
                    self.status.driving_time += dt
                if self._rec is not None:
                    info = self._run_info
                    info["t0"] = t if info["t0"] is None else info["t0"]
                    self._rec.write(info["frames"], t - info["t0"], image, res.overlay, wheel, speed)
                    info["frames"] += 1
                    info["modes"][res.lane.mode] += 1
                times.append(res.process_ms)
                s = self.status
                s.driving, s.mode, s.wheel, s.speed = armed, res.lane.mode, wheel, speed
                s.fps = round(1.0 / dt, 1)
                s.video_ok = True
                s.extra = self.backend.info()
                if armed:
                    s.note = cmd.note
                elif "STOPPED" not in s.note:  # keep the reason for a safety stop on screen
                    s.note = ""
            self._publish(res.overlay)
        return last_t

    def _publish(self, overlay: np.ndarray) -> None:
        h, w = overlay.shape[:2]
        if w > self.jpeg_width:  # smaller pictures: the phone shares the WiFi with the car's video
            overlay = cv2.resize(overlay, (self.jpeg_width, int(h * self.jpeg_width / w)), interpolation=cv2.INTER_AREA)
        ok, buf = cv2.imencode(".jpg", overlay, [cv2.IMWRITE_JPEG_QUALITY, self.jpeg_quality])
        if ok:
            with self._frame_cond:
                self._jpeg = buf.tobytes()
                self._jpeg_id += 1
                self._frame_cond.notify_all()

    def close(self) -> None:
        self.stop()
        self._running = False
        self._thread.join(timeout=3)
        self.backend.close()
