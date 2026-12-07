"""Config file overrides (SRS FR-14)."""

import pytest

from src.config import load_config


def test_defaults_without_file(tmp_path):
    cfg = load_config(tmp_path / "missing.toml")
    assert cfg.vision.track == "auto"


def test_toml_overrides(tmp_path):
    p = tmp_path / "c.toml"
    p.write_text('[vision]\ntrack = "board"\n[control]\nmax_speed = 42\n')
    cfg = load_config(p)
    assert cfg.vision.track == "board"
    assert cfg.control.max_speed == 42.0


def test_unknown_key_is_an_error(tmp_path):
    p = tmp_path / "c.toml"
    p.write_text("[vision]\ntypo_key = 1\n")
    with pytest.raises(ValueError):
        load_config(p)
