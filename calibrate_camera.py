"""Calibrate the car's camera model from pictures of a straight road.

1. Put the car on a STRAIGHT part of the track, in the middle of the road, facing along it.
2. python check_car.py --view   and press P a few times (move the car a little between pictures).
3. python calibrate_camera.py recordings/<date>_check/picture_*.jpg
   (or a recording: python calibrate_camera.py --video recordings/<date>_car/original.mp4)
4. Copy the two printed lines into config.toml under [car] (or add --write).

The values are used when driving the car: run_car.py, check_car.py, run_web.py --car.
"""

from __future__ import annotations

import argparse
import glob
import re
from pathlib import Path

import cv2

from src.config import DEFAULT_CONFIG_PATH, load_config
from src.vision.calibrate import calibrate


def frames_from_video(path: str, n: int):
    cap = cv2.VideoCapture(path)
    total = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    out = []
    for k in range(n):
        cap.set(cv2.CAP_PROP_POS_FRAMES, int(total * (k + 0.5) / n))
        ok, img = cap.read()
        if ok:
            out.append(img)
    return out


def write_config(path: Path, horizon: float, focal: float) -> None:
    text = path.read_text(encoding="utf-8")
    for key, val in (("camera_horizon", horizon), ("camera_focal", focal)):
        if re.search(rf"^{key}\s*=", text, flags=re.M):
            text = re.sub(rf"^{key}\s*=.*$", f"{key} = {val}", text, flags=re.M)
        else:
            text = re.sub(r"^\[car\]\s*$", f"[car]\n{key} = {val}", text, count=1, flags=re.M)
    path.write_text(text, encoding="utf-8")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("pictures", nargs="*", help="pictures of a straight road (wildcards allowed)")
    ap.add_argument("--video", help="take frames from this recording instead")
    ap.add_argument("--frames", type=int, default=30, help="frames to use from --video")
    ap.add_argument("--period", type=float, help="dash period of the track in camera heights (default: board)")
    ap.add_argument("--config", help="config TOML file (default: config.toml)")
    ap.add_argument("--write", action="store_true", help="write the result into config.toml [car]")
    args = ap.parse_args()

    if args.video:
        images = frames_from_video(args.video, args.frames)
    else:
        paths = [p for pat in args.pictures for p in (glob.glob(pat) or [pat])]
        images = [img for img in (cv2.imread(p) for p in paths) if img is not None]
    if not images:
        print("No pictures. Give picture files or --video.")
        return
    cfg = load_config(args.config)
    cal = calibrate(images, cfg.vision, args.period)
    print(f"\nUsed {cal.images_used} images.")
    if cal.horizon is None or cal.focal is None:
        print(f"Calibration failed: {cal.note}. Use pictures of a straight road with both edges visible.")
        return
    print(f"  horizon     {cal.horizon:.3f}  (fraction of image height; course videos: 0.5)")
    print(f"  focal       {cal.focal:.3f}  (fraction of image width; course videos: 0.6)")
    if cal.road_width:
        expected = cfg.vision.road_width_board
        ok = "OK" if abs(cal.road_width - expected) < 0.6 else "differs - check the track size / camera height"
        print(f"  road width  {cal.road_width:.2f} camera heights (expected {expected}: {ok})")
    print(f"  dash spacing {cal.dash_spacing} camera heights (target {args.period or cfg.vision.dash_period_board})")
    print("\nIn config.toml under [car]:")
    print(f"camera_horizon = {cal.horizon}\ncamera_focal = {cal.focal}")
    if args.write:
        path = Path(args.config) if args.config else DEFAULT_CONFIG_PATH
        write_config(path, cal.horizon, cal.focal)
        print(f"\nWritten to {path}.")


if __name__ == "__main__":
    main()
