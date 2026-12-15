"""Path memory (src/control/memory.py) and corner planning (src/control/planner.py)."""

import numpy as np
import pytest

from src.config import ControlConfig
from src.control.memory import MEMORY, PathMemory
from src.control.planner import point_along, racing_line, resample
from src.vision.lane_detector import DASHED, EDGES, LOST, LaneResult


def lane(points, mode=DASHED):
    return LaneResult(path=[], path_ground=[tuple(p) for p in points], mode=mode, confidence=1, surface="board",
                      origin=(240, 270), frame_size=(480, 270), roi_top_y=150, camera=(240, 135, 288))


def straight(x=0.0, z0=2.0, z1=8.0):
    return [(x, z) for z in np.arange(z0, z1, 0.5)]


def cfg(**kw):
    base = dict(odo_latency_frames=0, odo_speed_time=1e-6, steer_min=0.0, odo_speed_full=20.0)
    base.update(kw)
    return ControlConfig(**base)


def test_driving_straight_brings_the_remembered_line_closer():
    m = PathMemory(cfg())
    m.update(lane(straight()))
    before = m.points[0].copy()
    m.move(50.0, 10.0, 0.5)  # 10 % of 20 h/s for 0.5 s = 1 h
    assert m.points[0][1] == pytest.approx(before[1] - 1.0, abs=0.02)
    assert m.points[0][0] == pytest.approx(before[0], abs=0.02)


def test_turning_right_moves_what_is_ahead_to_the_left():
    m = PathMemory(cfg())
    m.update(lane(straight()))
    m.move(100.0, 10.0, 0.5)
    assert m.points[-1][0] < -0.5


def test_memory_is_used_when_the_view_is_lost():
    m = PathMemory(cfg())
    m.update(lane(straight()))
    m.move(50.0, 10.0, 0.04)
    out = m.update(lane([], mode=LOST))
    assert out.mode == MEMORY and out.found and len(out.path_ground) >= 2


def test_memory_is_forgotten_after_driving_too_far_without_seeing():
    m = PathMemory(cfg(memory_max_dist=2.0, memory_extend=0.0))
    m.update(lane(straight(z1=30.0)))
    for _ in range(10):
        m.move(50.0, 10.0, 0.2)  # 4 h
    assert m.update(lane([], mode=LOST)).mode == LOST


def test_a_clear_view_replaces_the_memory():
    m = PathMemory(cfg())
    m.update(lane(straight(x=0.0)))
    out = m.update(lane(straight(x=0.3)))
    assert out.mode == DASHED and m.points[0][0] == pytest.approx(0.3)


def test_memory_continues_a_bend_it_cannot_see_the_end_of():
    """Only the start of a right bend was seen: the remembered line keeps bending right."""
    m = PathMemory(cfg())
    arc = [(3.0 - 3.0 * np.cos(a), 2.0 + 3.0 * np.sin(a)) for a in np.linspace(0, 0.6, 8)]
    m.update(lane(arc))
    out = m.update(lane([], mode=LOST))
    end = np.asarray(out.path_ground)[-1]
    assert end[0] > arc[-1][0] + 1.0  # it went on to the right


def test_edges_path_that_agrees_with_memory_is_used():
    m = PathMemory(cfg())
    m.update(lane(straight()))
    assert m.update(lane(straight(x=0.1), mode=EDGES)).mode == EDGES
    assert m.update(lane(straight(x=3.0), mode=EDGES)).mode == MEMORY  # a far-off line: keep the memory


def test_racing_line_stays_inside_the_corridor_and_starts_at_the_car():
    # a 90 deg right corner on the middle line
    mid = [(0.0, z) for z in np.arange(2.0, 6.0, 0.25)] + [(x, 6.0) for x in np.arange(0.25, 5.0, 0.25)]
    line = racing_line(mid, (0.0, 0.0), max_offset=0.9)
    assert tuple(line[0]) == (0.0, 0.0)
    ref = resample(mid, 0.25)
    for p in line[1:]:
        assert np.min(np.hypot(ref[:, 0] - p[0], ref[:, 1] - p[1])) <= 0.9 + 0.3
    corner = np.array([0.0, 6.0])
    assert np.min(np.hypot(*(line - corner).T)) > 0.3  # it cuts the inside of the corner


def test_point_along_measures_along_the_line():
    line = np.array([(0.0, 0.0), (0.0, 2.0), (2.0, 2.0)])
    assert np.allclose(point_along(line, 3.0), (1.0, 2.0))
    assert np.allclose(point_along(line, 10.0), (2.0, 2.0))
