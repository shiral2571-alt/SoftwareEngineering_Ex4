"""Camera calibration from straight-road pictures (per-car camera model)."""

import pytest

from src.config import Config, VisionConfig, use_car_camera
from src.vision.calibrate import calibrate
from tests.synthetic import track_frame


@pytest.mark.parametrize("horizon,focal", [(0.5, 0.6), (0.6, 0.46), (0.55, 0.7)])
def test_recovers_a_known_camera(horizon, focal):
    pics = [track_frame(848, 478, center_shift=s, horizon=horizon, focal=focal) for s in (-0.3, 0.0, 0.3)]
    cal = calibrate(pics, VisionConfig())
    assert cal.horizon == pytest.approx(horizon, abs=0.015)
    assert cal.focal == pytest.approx(focal, rel=0.1)
    assert cal.road_width == pytest.approx(3.0, abs=0.3)


def test_no_road_no_calibration():
    import numpy as np
    cal = calibrate([np.full((270, 480, 3), 200, np.uint8)], VisionConfig())
    assert cal.horizon is None and cal.note


def test_car_camera_is_used_only_when_asked():
    cfg = Config()
    cfg.car.camera_horizon, cfg.car.camera_focal = 0.6, 0.46
    assert cfg.vision.horizon == 0.5  # videos keep the default camera
    use_car_camera(cfg)
    assert (cfg.vision.horizon, cfg.vision.focal) == (0.6, 0.46)
    unset = use_car_camera(Config())  # 0 = not calibrated: keep the defaults
    assert (unset.vision.horizon, unset.vision.focal) == (0.5, 0.6)


def test_wrong_camera_model_distorts_floor_sizes():
    """Why calibration matters: with the wrong horizon the dash spacing on the floor comes out wrong,
    so the size limits for dashes and the link distances no longer fit (the car-day bug)."""
    from src.vision.calibrate import measure_dash_spacing
    pics = [track_frame(848, 478, center_shift=s, horizon=0.6, focal=0.46) for s in (-0.3, 0.0, 0.3)]
    right = measure_dash_spacing(pics, VisionConfig(horizon=0.6, focal=0.46))
    wrong = measure_dash_spacing(pics, VisionConfig())  # course camera: horizon 0.5, focal 0.6
    assert right == pytest.approx(1.4, rel=0.1)
    assert wrong is None or abs(wrong - 1.4) > 0.3
