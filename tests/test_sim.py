"""Simulator: tracks, car physics, scoring (SRS FR-25 .. FR-27a). Kept short: a few simulated seconds."""

import math

import numpy as np
import pytest

from src.config import ControlConfig, SimConfig, VisionConfig
from src.core.pipeline import Pipeline
from src.config import Config
from src.sim.simulator import Simulator
from src.sim.track import Track, _min_self_distance, _min_turn_radius


@pytest.mark.parametrize("kind", ["oval", "course", "random:3", "random:11"])
def test_tracks_are_drivable_loops(kind):
    tr = Track.make(kind)
    assert tr.length > 50
    assert _min_turn_radius(tr.center) > 3.0  # the car can turn this tight
    assert _min_self_distance(tr.center) > tr.road_width  # the road never overlaps itself


def test_random_tracks_differ():
    a, b = Track.make("random:1"), Track.make("random:2")
    assert abs(a.length - b.length) > 0.1 or not np.allclose(a.center[:10], b.center[:10])


def sim(kind="oval", **kw):
    return Simulator(Track.make(kind), SimConfig(noise=0, **kw), VisionConfig(), seed=1)


def test_render_size_and_horizon():
    s = sim()
    img = s.render()
    assert img.shape == (478, 848, 3)
    assert img[50].mean() != img[-5].mean()  # room above the horizon, floor below


def test_straight_drive_moves_forward_on_the_road():
    s = sim(latency_frames=0)
    s.reset(start_index=0, reverse=False)
    for _ in range(25):
        s.step(50, 50)
    assert s.stats.progress > 3  # ~ half of max speed for ~1 s
    assert not s.off_track


def test_steering_right_turns_right():
    s = sim(latency_frames=0)
    s.reset(start_index=0)
    h0 = s.heading
    for _ in range(10):
        s.step(100, 30)
    assert s.heading > h0  # clockwise on screen = right turn (y axis points down)


def test_leaving_the_road_is_detected():
    s = sim(latency_frames=0)
    s.reset(start_index=0, offset=1.4)  # near the right edge
    for _ in range(40):
        s.step(80, 40)
    assert s.stats.off_track_frames > 0
    assert s.stats.first_off_time is not None


def test_pipeline_drives_a_lap_on_the_oval():
    cfg = Config(control=ControlConfig(max_speed=80, min_speed=50))
    s = Simulator(Track.make("oval"), SimConfig(noise=0), cfg.vision, seed=2)
    s.reset(start_index=0, reverse=False)
    pipe = Pipeline(cfg)
    for _ in range(int(14 * 25)):
        r = pipe.step(s.render(), 0.04)
        s.step(r.command.wheel, r.command.speed)
        if s.stats.laps >= 1:
            break
    assert s.stats.laps >= 1
    assert s.stats.off_track_frames == 0


@pytest.mark.parametrize("kind", ["oval", "course", "random:3"])
def test_live_view_composes_for_any_track_shape(kind):
    """The live window joins the FPV overlay and the top map side by side (heights must match)."""
    from run_sim import compose_view

    s = Simulator(Track.make(kind), SimConfig(noise=0), VisionConfig(), seed=0)
    overlay = s.render()
    top = s.top_view(size=overlay.shape[0], trail=[s.center, s.center + 1])
    view = compose_view(overlay, top, max_width=10_000)
    assert view.shape[0] == overlay.shape[0]
    assert view.shape[1] > overlay.shape[1]
    assert compose_view(overlay, top).shape[1] <= 1600  # fits the screen


def test_laps_count_in_either_direction():
    s = sim("oval", latency_frames=0)
    s.reset(start_index=0, reverse=False)
    s.stats.progress = -s.track.length + 0.01  # nearly a full lap the other way
    s.direction = -s.direction  # now drive that way
    for _ in range(10):
        s.step(50, 30)
    assert s.stats.laps == 1


def test_simulated_car_with_weak_left_steering():
    def heading_change(wheel, **kw):
        s = sim(latency_frames=0, steer_time=0.001, **kw)
        s.reset(start_index=0, reverse=False)
        h0 = s.heading
        for _ in range(10):
            s.step(wheel, 40)
        return s.heading - h0
    normal = heading_change(0)
    weak = heading_change(0, steer_scale_left=0.5)
    assert weak / normal == pytest.approx(0.5 * 1.0, rel=0.15)  # about half the turning (tan ~ linear)
    assert heading_change(100, steer_scale_left=0.5) == pytest.approx(heading_change(100), rel=0.01)


def test_car_profile_applies_steering_strength():
    from src.config import Config, use_car_camera
    cfg = Config()
    cfg.car.steer_strength_left = 0.5
    use_car_camera(cfg)
    assert cfg.control.steer_strength_left == 0.5 and cfg.control.steer_strength_right == 1.0


def test_simulated_steering_dead_zone():
    def heading_change(wheel, **kw):
        s = sim(latency_frames=0, steer_time=0.001, **kw)
        s.reset(start_index=0, reverse=False)
        h0 = s.heading
        for _ in range(10):
            s.step(wheel, 40)
        return s.heading - h0
    assert abs(heading_change(65, steer_deadband=20)) < 1e-6  # 15 % from straight: wheels do not turn
    assert heading_change(80, steer_deadband=20) > 0.05  # 30 %: they do
