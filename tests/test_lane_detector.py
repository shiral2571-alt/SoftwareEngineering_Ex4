"""Lane detector on synthetic frames (SRS FR-7, FR-8a, FR-8b, FR-9, FR-10, FR-10a)."""

import pytest

from src.config import VisionConfig
from src.vision.lane_detector import DASHED, EDGES, HOLD, LOST, LaneDetector
from tests.synthetic import blank_frame, track_frame


def x_at(lane, z):
    """Lateral position (h) of the detected middle line at distance z ahead."""
    return min(lane.path_ground, key=lambda p: abs(p[1] - z))[0]


@pytest.mark.parametrize("board", [True, False], ids=["board", "mat"])
def test_finds_dashed_center_on_both_surfaces(board):
    lane = LaneDetector(VisionConfig()).detect(track_frame(board=board))
    assert lane.mode == DASHED
    assert lane.surface == ("board" if board else "mat")
    assert lane.num_dashes >= 4
    assert abs(x_at(lane, 4)) < 0.2


@pytest.mark.parametrize("shift", [-1.0, 1.0])
def test_follows_shifted_line(shift):
    lane = LaneDetector(VisionConfig()).detect(track_frame(center_shift=shift))
    assert lane.mode == DASHED
    assert abs(x_at(lane, 4) - shift) < 0.25


@pytest.mark.parametrize("dash_len", [1.7, 1.9, 2.1])
def test_long_dashes_of_the_white_board_are_dashes(dash_len):
    """White board (car, 2026-12-23): dashes of 1.8-2.4 h were neither dash nor solid line, so the detector guessed."""
    lane = LaneDetector(VisionConfig()).detect(track_frame(center_shift=-0.6, dash_len=dash_len, period=dash_len + 0.6))
    assert lane.mode == DASHED
    assert lane.num_dashes >= 3
    assert abs(x_at(lane, 4) + 0.6) < 0.25


def test_follows_curve():
    lane = LaneDetector(VisionConfig()).detect(track_frame(curve=0.03))
    assert lane.mode == DASHED
    assert abs(x_at(lane, 6) - 0.03 * 36) < 0.3  # x = curve * z^2


def test_does_not_follow_a_solid_line():
    """With the car right next to a solid edge, the middle line is still the dashed one."""
    lane = LaneDetector(VisionConfig()).detect(track_frame(center_shift=1.3))
    assert lane.mode == DASHED
    assert abs(x_at(lane, 4) - 1.3) < 0.25


def test_same_result_at_any_resolution():
    small = LaneDetector(VisionConfig()).detect(track_frame(480, 270, center_shift=0.6))
    big = LaneDetector(VisionConfig()).detect(track_frame(1920, 1080, center_shift=0.6))
    assert small.mode == big.mode == DASHED
    assert abs(x_at(small, 4) - x_at(big, 4)) < 0.15


def test_falls_back_to_edges_without_dashes():
    lane = LaneDetector(VisionConfig()).detect(track_frame(dashes=False, center_shift=0.5))
    assert lane.mode == EDGES
    assert abs(x_at(lane, 4) - 0.5) < 0.4


def test_holds_then_reports_lost():
    det = LaneDetector(VisionConfig(hold_frames=3))
    assert det.detect(track_frame()).mode == DASHED
    modes = [det.detect(blank_frame()).mode for _ in range(5)]
    assert modes[:3] == [HOLD] * 3
    assert modes[3:] == [LOST] * 2
    assert not det.detect(blank_frame()).found


def test_image_path_matches_ground_path():
    lane = LaneDetector(VisionConfig()).detect(track_frame(center_shift=0.5))
    for (x, y), g in zip(lane.path, lane.path_ground):
        assert lane.to_image(g) == pytest.approx((x, y))


def test_forced_track_type():
    lane = LaneDetector(VisionConfig(track="board")).detect(track_frame(board=True))
    assert lane.surface == "board"


def test_sudden_jump_to_another_road_needs_confirmation():
    """Flicker between two roads (pink board): a far line is trusted only after a few frames."""
    det = LaneDetector(VisionConfig(jump_distance=1.2, jump_confirm_frames=5))
    for _ in range(3):
        assert det.detect(track_frame(center_shift=0.0)).mode == DASHED
    jumped = [det.detect(track_frame(center_shift=2.5)) for _ in range(5)]
    assert [r.mode for r in jumped[:4]] == [HOLD] * 4  # keeps the previous line
    assert abs(x_at(jumped[0], 4)) < 0.3
    assert jumped[4].mode == DASHED and abs(x_at(jumped[4], 4) - 2.5) < 0.4  # persistent: accepted


def test_small_moves_are_not_jumps():
    det = LaneDetector(VisionConfig())
    for shift in (0.0, 0.3, 0.6, 0.9, 1.2):
        assert det.detect(track_frame(center_shift=shift)).mode == DASHED
