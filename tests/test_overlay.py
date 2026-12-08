"""Overlay drawing (SRS FR-15, FR-16) and robustness to odd frames (NFR-6)."""

import numpy as np
import pytest

from src.config import Config, VisionConfig
from src.control.controller import Command
from src.core.pipeline import Pipeline
from src.vision.lane_detector import LaneDetector
from src.vision.overlay import draw_overlay
from tests.synthetic import track_frame


def yellow_pixels(img):
    b, g, r = img[..., 0].astype(int), img[..., 1].astype(int), img[..., 2].astype(int)
    return (r > 200) & (g > 200) & (b < 80)


def test_middle_line_is_drawn_in_yellow_on_the_line():
    frame = track_frame()
    lane = LaneDetector(VisionConfig()).detect(frame)
    out = draw_overlay(frame, lane, Command(wheel=55, speed=40))
    y = yellow_pixels(out)
    assert y[150:, 200:280].sum() > 100  # yellow where the middle line is (bottom center)
    assert not yellow_pixels(frame).any()  # and it was not there before
    assert out.shape == frame.shape and out is not frame


def test_wheel_and_speed_hud_changes_with_the_command():
    frame = track_frame()
    lane = LaneDetector(VisionConfig()).detect(frame)
    a = draw_overlay(frame, lane, Command(wheel=20, speed=10))
    b = draw_overlay(frame, lane, Command(wheel=80, speed=90))
    assert (a[:60, :200] != b[:60, :200]).any()  # the numbers top-left
    assert (a[-20:] != b[-20:]).any()  # the wheel gauge at the bottom


@pytest.mark.parametrize("frame", [
    np.zeros((270, 480, 3), np.uint8),  # black (camera covered)
    np.full((270, 480, 3), 255, np.uint8),  # white (overexposed)
    np.zeros((18, 32, 3), np.uint8),  # tiny
    np.random.default_rng(0).integers(0, 256, (270, 480, 3), dtype=np.uint8),  # noise / corrupted
], ids=["black", "white", "tiny", "noise"])
def test_odd_frames_do_not_crash(frame):
    res = Pipeline(Config()).step(frame, 0.04)
    assert 0 <= res.command.wheel <= 100 and res.command.speed >= 0
    assert res.overlay.shape == frame.shape
