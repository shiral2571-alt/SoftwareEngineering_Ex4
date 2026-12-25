"""Car adapter without a car: packet format, a fake car (local UDP listener), video from a file."""

import socket
import threading
import time

import cv2
import numpy as np
import pytest

from src.car.link import CarLink
from src.car.protocol import build_packet, command_packet, percent_to_bytes, set_steer_range, stop_packet
from src.car.video import LatestFrameSource
from src.config import CarConfig


# ------------------------------------------------------------------ protocol
def test_stop_packet_matches_the_starter_repo():
    assert stop_packet(CarConfig()).hex(" ") == "ca 47 d5 00 00 00 00 00 66 80 80 80 00 00 80 99"


def test_checksum_is_xor_of_bytes_9_10_11():
    p = build_packet(0x50, 0x90, CarConfig())
    assert len(p) == 16
    assert p[9] == 0x50 and p[10] == 0x90
    assert p[14] == 0x50 ^ 0x90 ^ p[11]


def test_percent_mapping():
    c = CarConfig()
    assert percent_to_bytes(0, 0, c) == (c.steer_left, c.throttle_stop)
    assert percent_to_bytes(50, 0, c) == (c.steer_center, c.throttle_stop)
    assert percent_to_bytes(100, 100, c) == (c.steer_right, c.throttle_full)
    assert percent_to_bytes(50, 0.1, c)[1] >= c.throttle_min  # smallest speed already moves the car
    assert percent_to_bytes(-20, 500, c) == (c.steer_left, c.throttle_full)  # clamped


def test_swapped_steering_calibration():
    c = CarConfig(steer_left=0xC0, steer_right=0x40)  # car turned the wrong way: swap in config
    assert percent_to_bytes(0, 0, c)[0] == 0xC0
    assert percent_to_bytes(100, 0, c)[0] == 0x40


def test_never_reverse():
    c = CarConfig()
    for speed in (0, 1, 50, 100):
        assert percent_to_bytes(50, speed, c)[1] >= c.throttle_stop


# ------------------------------------------------------------------ fake car
class FakeCar:
    """Listens on a local UDP port and records the drive packets it receives."""

    def __init__(self):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", 0))
        self.sock.settimeout(0.05)
        self.port = self.sock.getsockname()[1]
        self.packets: list[tuple[float, bytes]] = []
        self._run = True
        self._t = threading.Thread(target=self._loop, daemon=True)
        self._t.start()

    def _loop(self):
        while self._run:
            try:
                data, _ = self.sock.recvfrom(64)
                self.packets.append((time.perf_counter(), data))
            except OSError:
                pass

    def throttles(self):
        return [p[10] for _, p in self.packets]

    def close(self):
        self._run = False
        self._t.join()
        self.sock.close()


@pytest.fixture
def car():
    fc = FakeCar()
    yield fc
    fc.close()


def link_to(car, **kw):
    return CarLink(CarConfig(ip="127.0.0.1", control_port=car.port, **kw))


def test_disarmed_link_only_sends_stop(car):
    with link_to(car) as link:
        link.set(80, 60)
        time.sleep(0.3)
    assert car.packets and all(p == stop_packet(CarConfig()) for _, p in car.packets)


def test_armed_link_sends_commands_at_the_heartbeat_rate(car):
    with link_to(car, send_hz=25) as link:
        link.arm()
        t0 = time.perf_counter()
        while time.perf_counter() - t0 < 0.4:
            link.set(70, 40)
            time.sleep(0.02)
    cfg = CarConfig()
    moving = [p for _, p in car.packets if p == command_packet(70, 40, cfg)]
    assert 7 <= len(moving) <= 13  # ~25 Hz for 0.4 s (NFR-3)
    assert car.packets[-1][1] == stop_packet(cfg)  # closing stops the car (NFR-4)


def test_watchdog_stops_the_car_when_commands_stop(car):
    with link_to(car, command_timeout=0.15) as link:
        link.arm()
        link.set(50, 50)
        time.sleep(0.5)  # the control loop "hangs": no new commands
        assert link.watchdog_stops == 1
    stop = stop_packet(CarConfig())
    late = [p for t, p in car.packets if t - car.packets[0][0] > 0.3]
    assert late and all(p == stop for p in late)


def test_speed_limit(car):
    with link_to(car) as link:
        link.max_speed = 30
        link.arm()
        link.set(50, 100)
        time.sleep(0.15)
    assert max(car.throttles()) == percent_to_bytes(50, 30, CarConfig())[1]


def test_disarm_stops_immediately(car):
    with link_to(car) as link:
        link.arm()
        link.set(50, 60)
        time.sleep(0.1)
        link.disarm()
        n = len(car.packets)
        time.sleep(0.15)
        assert all(p == stop_packet(CarConfig()) for _, p in car.packets[n:])


# ------------------------------------------------------------------ video
@pytest.fixture
def video_file(tmp_path):
    path = tmp_path / "cam.avi"
    w = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"MJPG"), 25, (64, 48))
    for i in range(30):
        w.write(np.full((48, 64, 3), i * 8, np.uint8))
    w.release()
    return str(path)


def test_video_source_gives_newest_frames(video_file):
    with LatestFrameSource(video_file) as src:
        assert src.size == (64, 48)
        first = src.read()
        time.sleep(0.2)  # a slow loop: ~5 frames arrive meanwhile
        second = src.read()
        assert second.index - first.index >= 3  # old frames were dropped, newest returned
        while src.read(timeout=0.3) is not None:
            pass
        assert src.ended


def test_video_source_bad_url_fails_fast():
    t0 = time.perf_counter()
    with pytest.raises(ConnectionError):
        LatestFrameSource("does_not_exist.mp4", open_timeout=1)
    assert time.perf_counter() - t0 < 3


def test_video_to_pipeline_to_car(car, tmp_path):
    """The run_car.py chain without a window: frames from a file -> pipeline -> UDP to the fake car."""
    from src.config import Config
    from src.core.pipeline import Pipeline
    from tests.synthetic import track_frame

    path = tmp_path / "road.avi"
    w = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"MJPG"), 25, (480, 270))
    for _ in range(25):
        w.write(track_frame(center_shift=1.0))  # the middle line is to the right
    w.release()
    cfg = Config()
    pipe = Pipeline(cfg)
    with LatestFrameSource(str(path)) as src, link_to(car) as link:
        link.arm()
        for _ in range(10):
            f = src.read(timeout=1)
            res = pipe.step(f.image, 0.04)
            link.set(res.command.wheel, res.command.speed)
        time.sleep(0.1)
    steering = [p[9] for _, p in car.packets if p[10] != 0x80]
    assert steering and all(s > 0x80 for s in steering)  # steers right, toward the line


def test_reverse_only_when_allowed():
    c = CarConfig()
    assert percent_to_bytes(50, -50, c)[1] == c.throttle_stop  # autonomous: negative speed = stop
    t = percent_to_bytes(50, -50, c, allow_reverse=True)[1]
    assert c.throttle_reverse_full < t < c.throttle_stop  # manual: backward
    assert percent_to_bytes(50, -100, c, allow_reverse=True)[1] == c.throttle_reverse_full


def test_link_reverses_only_in_manual(car):
    with link_to(car) as link:
        link.arm()
        link.set(50, -40)  # autonomous command: must not reverse
        time.sleep(0.12)
        n = len(car.packets)
        link.set(50, -40, allow_reverse=True)  # manual
        time.sleep(0.12)
    auto = [p[10] for _, p in car.packets[:n]]
    manual = [p[10] for _, p in car.packets[n:-10]]
    assert all(t >= 0x80 for t in auto)
    assert any(t < 0x80 for t in manual)


def test_throttle_test_finds_the_moving_byte_and_writes_the_car_file(car, tmp_path, monkeypatch):
    import builtins
    import check_car

    answers = iter(["yes"])

    def fake_input(prompt=""):
        try:
            return next(answers)
        except StopIteration:  # the "car moved" Enter, pressed during the 3rd throttle step
            time.sleep(2.4)
            return ""

    monkeypatch.setattr(builtins, "input", fake_input)
    cfg = CarConfig(ip="127.0.0.1", control_port=car.port)
    check_car.throttle_test(cfg, "WL_FPV_CAR_TEST", write=True, cars_dir=tmp_path)
    text = (tmp_path / "WL_FPV_CAR_TEST.toml").read_text(encoding="utf-8")  # this car's own file
    assert "throttle_min = 0x86" in text  # 0x82, 0x84, then 0x86 when Enter came
    assert "throttle_full = 0xA6" in text
    sent = sorted({p[10] for _, p in car.packets if p[10] > 0x80})
    assert sent[:3] == [0x82, 0x84, 0x86] and max(sent) == 0x86
    assert car.packets[-1][1][10] == 0x80  # stopped at the end


def test_steer_deadzone_test_writes_steer_min(car, tmp_path, monkeypatch):
    import builtins
    import check_car

    calls = {"n": 0}

    def fake_input(prompt=""):
        calls["n"] += 1
        n = calls["n"]
        if n == 1:
            return "yes"
        if n == 2:  # right side: wheels move at the 3rd step (12 %)
            time.sleep(0.75)
        if n == 4:  # left side: at the 2nd step (8 %)
            time.sleep(0.45)
        return ""

    monkeypatch.setattr(builtins, "input", fake_input)
    cfg = CarConfig(ip="127.0.0.1", control_port=car.port)
    check_car.steer_deadzone_test(cfg, "WL_FPV_CAR_TEST", write=True, cars_dir=tmp_path, step_s=0.3)
    text = (tmp_path / "WL_FPV_CAR_TEST.toml").read_text(encoding="utf-8")
    assert "steer_min = 10" in text  # (12 + 8) / 2
    assert all(p[10] == 0x80 for _, p in car.packets)  # the car never drove (speed 0)
    steer = {p[9] for _, p in car.packets}
    assert max(steer) > 0x80 > min(steer)  # both sides were tried


def test_steer_range_widens_both_sides_and_keeps_a_swapped_car_swapped():
    c = CarConfig()
    set_steer_range(c, 127)
    assert (percent_to_bytes(0, 0, c)[0], percent_to_bytes(50, 0, c)[0], percent_to_bytes(100, 0, c)[0]) == (1, 128, 255)
    c = CarConfig(steer_left=0xC0, steer_right=0x40)
    set_steer_range(c, 500)  # never more than a byte can say
    assert (c.steer_left, c.steer_right) == (255, 1)
