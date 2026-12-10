"""Calibrate the car's camera model from pictures of a straight road.

1. Put the car on a STRAIGHT part of the track, in the middle of the road, facing along it.
2. python check_car.py --view   and press P a few times (move the car a little between pictures).
3. python calibrate_camera.py recordings/<date>_check/picture_*.jpg --write
   (or a recording: python calibrate_camera.py --video recordings/<date>_car/original.mp4 --write)

--write saves the result in this car's file, cars/<car WiFi name>.toml. The car is known from the
pictures' folder (check_car.py / run_car.py save its WiFi name there as car.txt), so this also works
after reconnecting to the internet; or give --car NAME.

The values are used when driving that car: run_car.py, check_car.py, run_web.py --car.
"""

from __future__ import annotations

import argparse
import glob
from pathlib import Path

import cv2

from src.car.profile import choose_car, write_values
from src.config import load_config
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


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("pictures", nargs="*", help="pictures of a straight road (wildcards allowed)")
    ap.add_argument("--video", help="take frames from this recording instead")
    ap.add_argument("--frames", type=int, default=30, help="frames to use from --video")
    ap.add_argument("--period", type=float, help="dash period of the track in camera heights (default: board)")
    ap.add_argument("--config", help="config TOML file (default: config.toml)")
    ap.add_argument("--write", action="store_true", help="save the result in this car's file (cars/<wifi>.toml)")
    ap.add_argument("--car", help="car name (its WiFi name); default: from the pictures' folder, else current WiFi")
    args = ap.parse_args()

    if args.video:
        images = frames_from_video(args.video, args.frames)
        hint_dir = Path(args.video).parent
    else:
        paths = [p for pat in args.pictures for p in (glob.glob(pat) or [pat])]
        images = [img for img in (cv2.imread(p) for p in paths) if img is not None]
        hint_dir = Path(paths[0]).parent if paths else None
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
    car = choose_car(args.car, hint_dir)
    print(f"\nCar: {car or 'unknown'}")
    print(f"camera_horizon = {cal.horizon}\ncamera_focal = {cal.focal}")
    if args.write:
        if not car:
            print("Not written: unknown car. Use --car NAME (the car's WiFi name).")
            return
        path = write_values(car, {"camera_horizon": str(cal.horizon), "camera_focal": str(cal.focal)})
        print(f"\nWritten to {path}.")


if __name__ == "__main__":
    main()
