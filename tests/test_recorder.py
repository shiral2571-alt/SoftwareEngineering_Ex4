"""Recorder output files and CSV format (SRS FR-17, FR-18)."""

import csv

import numpy as np

from src.core.recorder import CSV_COLUMNS, Recorder


def test_writes_csv_and_videos(tmp_path):
    size = (64, 48)
    frame = np.zeros((48, 64, 3), np.uint8)
    with Recorder(tmp_path, fps=25, size=size) as rec:
        for i in range(10):
            rec.write(i, i / 25, frame, frame, 50 + i, 30.0)
    rows = list(csv.reader(open(tmp_path / "commands.csv", encoding="utf-8")))
    assert rows[0] == CSV_COLUMNS == ["time", "frame", "wheel", "speed"]
    assert len(rows) == 11  # header + one row per frame
    assert rows[2] == ["0.040", "1", "51.0", "30.0"]
    assert (tmp_path / "overlay.mp4").stat().st_size > 0
    assert (tmp_path / "original.mp4").stat().st_size > 0


def test_no_original_copy_for_recorded_video(tmp_path):
    frame = np.zeros((48, 64, 3), np.uint8)
    with Recorder(tmp_path, fps=25, size=(64, 48), save_original=False) as rec:
        rec.write(0, 0.0, frame, frame, 50.0, 0.0)
    assert not (tmp_path / "original.mp4").exists()
    assert (tmp_path / "overlay.mp4").exists()
