"""Run the full pipeline on a recorded FPV video (car gate 1).

Shows the middle line (yellow) and the Wheel / Speed commands live, and records
overlay video + commands.csv to recordings/ (the input video itself is not copied).

Examples:
    python run_video.py data/4.mp4
    python run_video.py data/4.mp4 --track board --lines
    python run_video.py data/*.mp4 --no-show          # batch: process as fast as possible

Keys in the video window:  Q / Esc = quit,  Space = pause,  L = bird's-eye mini-map of the detected lines.
"""

from __future__ import annotations

import argparse
import glob
import json
import time
from collections import Counter
from pathlib import Path

import cv2

from src.car.profile import apply_profile
from src.config import load_config, use_car_camera
from src.core.pipeline import Pipeline
from src.core.recorder import Recorder, new_run_dir
from src.core.sources import VideoFileSource

WINDOW = "FPV - The Amazing Race (Q to quit)"


def run(video: Path, args, cfg) -> dict:
    src = VideoFileSource(video)
    pipe = Pipeline(cfg)
    out_dir = new_run_dir(args.out, video.stem) if not args.no_record else None
    rec = Recorder(out_dir, src.fps, src.size, save_original=False) if out_dir else None
    modes, times = Counter(), []
    show_lines, fps_est = args.lines, None
    dt = 1.0 / src.fps
    wall_start = time.perf_counter()
    try:
        for frame in src:
            res = pipe.step(frame.image, dt, fps=fps_est, extra=f"{video.name}  frame {frame.index}",
                            show_lines=show_lines)
            times.append(res.process_ms)
            fps_est = 1000.0 / max(1e-3, sum(times[-25:]) / len(times[-25:]))
            modes[res.lane.mode] += 1
            if rec:
                rec.write(frame.index, frame.time, frame.image, res.overlay, res.command.wheel, res.command.speed)
            if not args.no_show:
                view = res.overlay
                if view.shape[1] > 1280:
                    view = cv2.resize(view, (1280, int(1280 * view.shape[0] / view.shape[1])))
                cv2.imshow(WINDOW, view)
                # play at the video's real speed (the processing itself must be faster than that)
                wait = max(1, int((wall_start + frame.time + dt - time.perf_counter()) * 1000))
                key = cv2.waitKey(wait) & 0xFF
                if key in (ord("q"), 27):
                    break
                if key == ord("l"):
                    show_lines = not show_lines
                if key == ord(" "):
                    paused = time.perf_counter()
                    while (cv2.waitKey(50) & 0xFF) not in (ord(" "), ord("q"), 27):
                        pass
                    wall_start += time.perf_counter() - paused
    finally:
        src.close()
        if rec:
            rec.close()

    n = sum(modes.values())
    summary = {
        "video": video.name,
        "source": str(video.resolve()),
        "frames": n,
        "video_fps": round(src.fps, 2),
        "detected_dashed_pct": round(100 * modes["dashed"] / max(1, n), 1),
        "detected_any_pct": round(100 * (n - modes["lost"]) / max(1, n), 1),
        "modes": dict(modes),
        "avg_process_ms": round(sum(times) / max(1, len(times)), 1),
        "max_process_ms": round(max(times, default=0), 1),
        "processing_fps": round(1000 * len(times) / max(1e-3, sum(times)), 1),
        "output": str(out_dir) if out_dir else None,
    }
    if out_dir:
        (out_dir / "summary.json").write_text(json.dumps(summary, indent=2))
    return summary


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("videos", nargs="+", help="video file(s); wildcards allowed")
    ap.add_argument("--track", choices=["auto", "board", "mat"], help="line color (default from config: auto)")
    ap.add_argument("--config", help="config TOML file (default: config.toml)")
    ap.add_argument("--out", default="recordings", help="output folder (default: recordings)")
    ap.add_argument("--no-show", action="store_true", help="don't open a window; process as fast as possible")
    ap.add_argument("--no-record", action="store_true", help="don't save videos and CSV")
    ap.add_argument("--lines", action="store_true", help="show a bird's-eye mini-map of the detected lines")
    ap.add_argument("--car", help="recorded by this car: use its calibration (cars/<NAME>.toml)")
    ap.add_argument("--car-camera", action="store_true",
                    help="video recorded by our car: use its camera model ([car] camera_horizon/focal)")
    args = ap.parse_args()

    cfg = load_config(args.config)
    if args.car:
        if apply_profile(cfg, args.car) is None:
            print(f"No calibration file for car {args.car!r} in cars/ - using defaults.")
    elif args.car_camera:
        use_car_camera(cfg)
    if args.track:
        cfg.vision.track = args.track
    paths = [Path(p) for pattern in args.videos for p in (glob.glob(pattern) or [pattern])]
    for p in paths:
        s = run(p, args, cfg)
        print(f"{s['video']:>24}: {s['frames']} frames | dashed {s['detected_dashed_pct']}% | "
              f"any {s['detected_any_pct']}% | {s['avg_process_ms']} ms/frame "
              f"({s['processing_fps']} fps) | {s['output'] or 'not recorded'}")
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
