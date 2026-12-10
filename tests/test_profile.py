"""Per-car calibration files chosen by the car's WiFi name (src/car/profile.py)."""

import pytest

from src.car import profile
from src.config import Config

NETSH = """
There is 1 interface on the system:

    Name                   : Wi-Fi
    State                  : connected
    SSID                   : WL_FPV_CAR_64899719
    BSSID                  : 02:00:11:22:46:1e
    Network type           : Infrastructure
"""


def test_parse_ssid_from_netsh():
    assert profile.parse_netsh_ssid(NETSH) == "WL_FPV_CAR_64899719"
    assert profile.parse_netsh_ssid("no wifi here") is None


def test_file_name_is_safe():
    assert profile.profile_name("WL FPV/CAR:1") == "WL_FPV_CAR_1"


def test_write_then_load_roundtrip(tmp_path):
    p = profile.write_values("WL_FPV_CAR_1", {"camera_horizon": "0.6", "throttle_min": "0x8E"}, tmp_path)
    profile.write_values("WL_FPV_CAR_1", {"camera_horizon": "0.61"}, tmp_path)  # update keeps the rest
    text = p.read_text(encoding="utf-8")
    assert text.count("camera_horizon") == 1 and "0.61" in text and "throttle_min = 0x8E" in text
    cfg = Config()
    assert profile.apply_profile(cfg, "WL_FPV_CAR_1", tmp_path) == p
    assert cfg.car.throttle_min == 0x8E
    assert cfg.vision.horizon == pytest.approx(0.61)  # camera model switched to this car's


def test_uncalibrated_car_keeps_defaults(tmp_path):
    cfg = Config()
    assert profile.apply_profile(cfg, "NEW_CAR", tmp_path) is None
    assert cfg.vision.horizon == 0.5 and cfg.car.throttle_min == 0x84


def test_two_cars_do_not_mix(tmp_path):
    profile.write_values("CAR_A", {"throttle_min": "0x90"}, tmp_path)
    profile.write_values("CAR_B", {"throttle_min": "0x88"}, tmp_path)
    a, b = Config(), Config()
    profile.apply_profile(a, "CAR_A", tmp_path)
    profile.apply_profile(b, "CAR_B", tmp_path)
    assert (a.car.throttle_min, b.car.throttle_min) == (0x90, 0x88)


def test_choose_car_order(tmp_path, monkeypatch):
    monkeypatch.setattr(profile, "current_ssid", lambda: "WIFI_NOW")
    monkeypatch.setattr(profile, "on_car_network", lambda ip: True)
    (tmp_path / profile.CAR_FILE).write_text("CAR_FROM_PICTURES", encoding="utf-8")
    assert profile.choose_car("EXPLICIT", tmp_path) == "EXPLICIT"
    assert profile.choose_car(None, tmp_path) == "CAR_FROM_PICTURES"  # works offline, after the session
    assert profile.choose_car(None, tmp_path / "elsewhere") == "WIFI_NOW"


def test_bad_key_in_car_file_is_an_error(tmp_path):
    (tmp_path / "BAD.toml").write_text("[car]\nthrotle_min = 1\n", encoding="utf-8")
    with pytest.raises(ValueError):
        profile.apply_profile(Config(), "BAD", tmp_path)


def test_university_wifi_is_not_a_car(monkeypatch):
    monkeypatch.setattr(profile, "current_ssid", lambda: "Ariel-University")
    monkeypatch.setattr(profile, "on_car_network", lambda ip: False)  # no 172.16.11.x address
    assert profile.choose_car(None, None) is None
