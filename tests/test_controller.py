"""Controller (SRS FR-11 .. FR-13, NFR-5)."""

from src.config import ControlConfig
from src.control.controller import STRAIGHT, Controller, target_point
from src.vision.lane_detector import DASHED, LOST, LaneResult


def lane_with_target_x(x, mode=DASHED, w=480, h=270):
    path = [(w / 2, h), (x, h * 0.5), (x, h * 0.4)]
    return LaneResult(path=path, mode=mode, confidence=1, surface="board", origin=(w / 2, h),
                      frame_size=(w, h), roi_top_y=int(0.55 * h))


def lost_lane():
    return LaneResult(path=[], mode=LOST, confidence=0, surface="board", origin=(240, 270),
                      frame_size=(480, 270), roi_top_y=148)


def test_straight_line_gives_straight_wheel():
    cmd = Controller(ControlConfig()).update(lane_with_target_x(240), 0.04)
    assert cmd.wheel == STRAIGHT


def test_line_to_the_right_steers_right_and_slows_down():
    cfg = ControlConfig()
    straight = Controller(cfg).update(lane_with_target_x(240), 0.04)
    right = Controller(cfg).update(lane_with_target_x(330), 0.04)
    left = Controller(cfg).update(lane_with_target_x(150), 0.04)
    assert right.wheel > STRAIGHT > left.wheel
    assert right.speed < straight.speed


def test_commands_stay_in_range():
    cfg = ControlConfig()
    for x in (-1000, 0, 480, 5000):
        cmd = Controller(cfg).update(lane_with_target_x(x), 0.04)
        assert 0 <= cmd.wheel <= 100
        assert cfg.min_speed <= cmd.speed <= cfg.max_speed


def test_lost_line_slows_then_stops():
    cfg = ControlConfig(lost_speed=20, stop_after_lost=0.2)
    ctl = Controller(cfg)
    first = ctl.update(lost_lane(), 0.1)
    assert first.speed == 20 and first.wheel == STRAIGHT
    ctl.update(lost_lane(), 0.1)
    assert ctl.update(lost_lane(), 0.1).speed == 0


def test_target_point_picks_first_point_far_enough():
    path = [(0, 100), (0, 60), (0, 20)]
    assert target_point(path, (0, 100), 30) == (0, 60)
    assert target_point(path, (0, 100), 500) == (0, 20)
