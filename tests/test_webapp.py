"""Phone web app with the simulator backend (SRS FR-20 .. FR-24)."""

import time

import pytest

from src.config import Config
from src.webapp.server import create_app
from src.webapp.session import DriveSession, SimBackend


def wait_for(cond, timeout=5.0):
    t0 = time.perf_counter()
    while time.perf_counter() - t0 < timeout:
        if cond():
            return True
        time.sleep(0.02)
    return False


@pytest.fixture
def web(tmp_path):
    cfg = Config()
    cfg.sim.noise = 0
    backend = SimBackend(cfg, track="oval", realtime=True)
    backend.sim.reset(start_index=0, reverse=False)
    session = DriveSession(cfg, backend, record=True, out_dir=str(tmp_path))
    client = create_app(session).test_client()
    yield session, client
    session.close()


def test_page_has_big_controls(web):
    _, client = web
    html = client.get("/").get_data(as_text=True)
    for word in ("START", "STOP", "Speed limit", 'src="/video"', 'id="minus"', 'id="plus"'):
        assert word in html


def test_status_before_start(web):
    _, client = web
    s = client.get("/status").get_json()
    assert s["backend"] == "simulator"
    assert s["driving"] is False and s["speed"] == 0


def test_start_drives_and_stop_stops(web):
    session, client = web
    assert client.post("/api/start").status_code == 200
    assert wait_for(lambda: client.get("/status").get_json()["speed"] > 0)
    assert wait_for(lambda: session.backend.sim.speed > 0)  # after the simulated command latency
    client.post("/api/stop")
    s = client.get("/status").get_json()
    assert wait_for(lambda: client.get("/status").get_json()["speed"] == 0)
    assert s["driving"] is False


def test_each_run_is_recorded(web, tmp_path):
    session, client = web
    client.post("/api/start")
    wait_for(lambda: client.get("/status").get_json()["driving_time"] > 0.3)
    client.post("/api/stop")
    runs = list(tmp_path.iterdir())
    assert len(runs) == 1
    names = {p.name for p in runs[0].iterdir()}
    assert {"original.mp4", "overlay.mp4", "commands.csv", "summary.json"} <= names
    assert len(open(runs[0] / "commands.csv").read().splitlines()) > 5


def test_speed_limit(web):
    session, client = web
    assert client.post("/api/speed", json={"limit": 30}).status_code == 200
    client.post("/api/start")
    speeds = []
    t0 = time.perf_counter()
    while time.perf_counter() - t0 < 1.0:
        speeds.append(client.get("/status").get_json()["speed"])
        time.sleep(0.05)
    assert max(speeds) <= 30
    assert client.get("/status").get_json()["speed_limit"] == 30
    assert client.post("/api/speed", json={"limit": "fast"}).status_code == 400


def test_phone_disconnect_stops_the_car(tmp_path):
    cfg = Config()
    cfg.web.client_timeout = 0.3
    session = DriveSession(cfg, SimBackend(cfg, track="oval"), record=False)
    try:
        client = create_app(session).test_client()
        client.post("/api/start")
        assert client.get("/status").get_json()["driving"] is True
        time.sleep(0.6)  # the phone goes quiet: no /status polls
        assert wait_for(lambda: session.snapshot()["driving"] is False, timeout=2)
        assert "DISCONNECTED" in session.snapshot()["note"]
    finally:
        session.close()


def test_video_stream_sends_jpeg_frames(web):
    _, client = web
    resp = client.get("/video", buffered=False)
    assert resp.mimetype == "multipart/x-mixed-replace"
    chunk = next(resp.response)
    assert b"Content-Type: image/jpeg" in chunk and b"\xff\xd8" in chunk  # JPEG start marker
    resp.close()


def test_restart_moves_the_car(web):
    session, client = web
    before = session.backend.sim.center.copy()
    client.post("/api/restart")
    assert (session.backend.sim.center != before).any()


def test_error_in_the_loop_stops_the_car_and_is_shown(web):
    session, client = web
    client.post("/api/start")
    session.pipe.step = lambda *a, **k: 1 / 0  # a bug in the pipeline
    assert wait_for(lambda: "ERROR" in client.get("/status").get_json()["note"])
    s = client.get("/status").get_json()
    assert s["driving"] is False


def test_lap_count_starts_at_start(web):
    session, client = web
    time.sleep(0.5)  # standing still before Start
    session.backend.sim.stats.time = 99.0  # pretend the simulator has been open a long time
    client.post("/api/start")
    assert session.backend.sim.stats.time < 1.0
    assert session.backend.sim.stats.laps == 0


def test_sim_backend_reverses_only_when_allowed():
    cfg = Config()
    b = SimBackend(cfg, track="oval", realtime=False)
    b.sim.reset(start_index=0, reverse=False)
    for _ in range(10):
        b.apply(50, -40, armed=True)  # not allowed: treated as stop
    assert b.sim.speed >= 0
    for _ in range(10):
        b.apply(50, -40, armed=True, allow_reverse=True)  # lost-line recovery
    assert b.sim.speed < 0


def test_run_web_passes_speed_and_back_up_to_the_session(monkeypatch):
    """The phone must be able to drive the hairpin board: same options as run_car.py."""
    import sys

    import run_web
    seen = {}

    class FakeApp:
        def run(self, **_):
            pass

    def fake_create_app(session):
        seen.update(limit=session.status.speed_limit, back=session.pipe.controller.cfg.plan_back)
        return FakeApp()

    monkeypatch.setattr(run_web, "create_app", fake_create_app)
    monkeypatch.setattr(run_web, "local_addresses", lambda *_: [])
    monkeypatch.setattr(sys, "argv", ["run_web.py", "--no-record", "--max-speed", "36", "--back-up"])
    run_web.main()
    assert seen == {"limit": 36.0, "back": True}


def test_car_videos_use_the_real_frame_rate(monkeypatch):
    """Our car's stream says 30 frames/s but sends 25: the car's file decides."""
    import src.car.link
    import src.car.video
    from src.webapp.session import CarBackend

    class FakeSource:
        reported_fps, size, fps = 30.0, (640, 360), 25.0

        def __init__(self, *_, **__):
            pass

    monkeypatch.setattr(src.car.video, "LatestFrameSource", FakeSource)
    monkeypatch.setattr(src.car.link, "CarLink", lambda *_: None)
    cfg = Config()
    assert CarBackend(cfg).fps == 30.0
    cfg.car.video_fps = 25.0
    assert CarBackend(cfg).fps == 25.0
