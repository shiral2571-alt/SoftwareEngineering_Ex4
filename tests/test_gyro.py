"""Camera gyro (src/vision/gyro.py) and releasing a committed corner by the angle turned."""

import math

import numpy as np
import pytest

from src.config import ControlConfig
from src.control.controller import Controller
from src.vision.gyro import CameraGyro
from tests.test_controller import bend_lane, lost_lane


def room(width=640, height=360, seed=0):
    rng = np.random.default_rng(seed)
    img = np.full((height, width * 3, 3), 180, np.uint8)
    for _ in range(60):  # furniture of random sizes and shades above the horizon
        x, w = int(rng.uniform(0, width * 3 - 40)), int(rng.uniform(10, 40))
        y = int(rng.uniform(0, height * 0.4))
        img[y:int(height * 0.45), x:x + w] = int(rng.uniform(40, 120))
    return img


def test_gyro_reads_a_turn_from_the_background_shift():
    pano, focal, w = room(), 0.55, 640
    g = CameraGyro(focal)
    shift = 12  # pixels the room slides left = turning right
    g.update(np.ascontiguousarray(pano[:, 200:200 + w]))
    turned = g.update(np.ascontiguousarray(pano[:, 200 + shift:200 + shift + w]))
    assert turned == pytest.approx(math.degrees(math.atan(shift / (focal * w))), abs=0.4)
    assert turned > 0


def test_gyro_reads_nothing_when_the_view_does_not_turn():
    pano, g = room(), CameraGyro(0.55)
    frame = np.ascontiguousarray(pano[:, 100:740])
    g.update(frame)
    assert abs(g.update(frame)) < 0.2


def test_committed_corner_ends_after_turning_corner_max_turn():
    c = Controller(ControlConfig(corners=True, corner_commit=True, corner_max_turn=180.0, corner_hold_max=60.0))
    c.update(bend_lane(1.0, straight=1.0), 0.04)
    notes = [c.update(lost_lane(), 0.04, turned=10.0).note for _ in range(20)]  # 10 deg per frame
    assert "TURNING" in notes[15] and "TURNING" not in notes[19]


def test_committed_corner_is_not_cut_at_10_seconds_any_more():
    """Car 2026-12-15: at 18 % a hairpin takes ~14 s; the old 10 s limit cut three of them short."""
    c = Controller(ControlConfig(corners=True, corner_commit=True))
    c.update(bend_lane(1.0, straight=1.0), 0.04)
    notes = [c.update(lost_lane(), 0.1, turned=1.0).note for _ in range(140)]  # 14 s, 140 deg
    assert "TURNING" in notes[-1]
