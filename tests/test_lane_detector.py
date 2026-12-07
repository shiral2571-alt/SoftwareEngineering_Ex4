"""Lane detector on synthetic frames (SRS FR-7, FR-8a, FR-8b, FR-9, FR-10)."""

import pytest

from src.config import VisionConfig
from src.vision.lane_detector import DASHED, EDGES, HOLD, LOST, LaneDetector
from tests.synthetic import blank_frame, track_frame


def bottom_x(lane):
    return lane.path[0][0] / lane.frame_size[0]  # nearest point, as a fraction of the width


@pytest.mark.parametrize("board", [True, False], ids=["board", "mat"])
def test_finds_dashed_center_on_both_surfaces(board):
    lane = LaneDetector(VisionConfig()).detect(track_frame(board=board))
    assert lane.mode == DASHED
    assert lane.surface == ("board" if board else "mat")
    assert lane.num_dashes >= 3
    assert abs(bottom_x(lane) - 0.5) < 0.06


@pytest.mark.parametrize("shift", [-0.3, 0.3])
def test_follows_shifted_line(shift):
    lane = LaneDetector(VisionConfig()).detect(track_frame(center_shift=shift))
    assert lane.mode == DASHED
    assert (bottom_x(lane) - 0.5) * shift > 0  # line found on the correct side


def test_same_result_at_any_resolution():
    small = LaneDetector(VisionConfig()).detect(track_frame(480, 270, center_shift=0.2))
    big = LaneDetector(VisionConfig()).detect(track_frame(1920, 1080, center_shift=0.2))
    assert small.mode == big.mode == DASHED
    assert abs(bottom_x(small) - bottom_x(big)) < 0.05


def test_falls_back_to_edges_without_dashes():
    lane = LaneDetector(VisionConfig()).detect(track_frame(dashes=False))
    assert lane.mode == EDGES
    assert abs(bottom_x(lane) - 0.5) < 0.1


def test_holds_then_reports_lost():
    cfg = VisionConfig(hold_frames=3)
    det = LaneDetector(cfg)
    assert det.detect(track_frame()).mode == DASHED
    modes = [det.detect(blank_frame()).mode for _ in range(5)]
    assert modes[:3] == [HOLD] * 3
    assert modes[3:] == [LOST] * 2
    assert not det.detect(blank_frame()).found


def test_forced_track_type():
    lane = LaneDetector(VisionConfig(track="board")).detect(track_frame(board=True))
    assert lane.surface == "board"
