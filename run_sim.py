"""Drive the car in the simulator with the same pipeline as on real videos (car gate 2).

The simulator renders an FPV image -> the pipeline finds the middle line and decides Wheel/Speed ->
the simulated car moves. Like a real race: 60 seconds, count laps, the car must stay on the road.

Examples:
    python run_sim.py                          # course track, live view
    python run_sim.py --track random:7 --style mat
    python run_sim.py --runs 20 --no-show      # benchmark: 20 random tracks and start points

Keys in the window:  Q / Esc = quit,  Space = pause,  L = bird's-eye mini-map.
"""

from __future__ import annotations

import argparse
import json
import time
from collections import Counter

import cv2
import numpy as np

from src.config import load_config
from src.core.pipeline import Pipeline
from src.core.recorder import Recorder, new_run_dir
from src.sim.simulator import Simulator
from src.sim.track import Track

WINDOW = "Simulator - The Amazing Race (Q to quit)"


def compose_view(overlay: np.ndarray, top: np.ndarray, max_width: int = 1600) -> np.ndarray:
    """FPV overlay on the left, top map on the right (scaled to the same height)."""
    h = overlay.shape[0]
    top = cv2.resize(top, (max(1, int(round(top.shape[1] * h / top.shape[0]))), h))
    view = np.hstack([overlay, top])
    if view.shape[1] > max_width:
        view = cv2.resize(view, (max_width, int(max_width * view.shape[0] / view.shape[1])))
    return view


def run_once(track_kind: str, style: str, seed: int, cfg, args, show: bool, record: bool) -> dict:
    road = cfg.vision.road_width_board if style == "board" else cfg.vision.road_width_mat
    track = Track.make(track_kind, style=style, road_width=road)
    sim = Simulator(track, cfg.sim, cfg.vision, seed=seed)
    sim.reset()  # random place on the track, random direction (SRS FR-10a)
    pipe = Pipeline(cfg)
    dt = 1.0 / cfg.sim.fps
    frames = int(args.duration * cfg.sim.fps)
    out_dir = new_run_dir(args.out, f"sim_{track_kind.replace(':', '-')}_{style}_s{seed}") if record else None
    rec = Recorder(out_dir, cfg.sim.fps, (cfg.sim.width, cfg.sim.height), save_original=True) if record else None
    modes, times, trail = Counter(), [], []
    show_lines, wall0 = args.lines, time.perf_counter()
    try:
        for i in range(frames):
            image = sim.render()
            res = pipe.step(image, dt, fps=None if not times else 1000 / np.mean(times[-25:]),
                            extra=f"sim {track_kind} {style}  t={sim.stats.time:4.1f}s  laps={sim.stats.laps}",
                            show_lines=show_lines)
            times.append(res.process_ms)
            modes[res.lane.mode] += 1
            if rec:
                rec.write(i, i * dt, image, res.overlay, res.command.wheel, res.command.speed)
            sim.step(res.command.wheel, res.command.speed, dt)
            trail.append(sim.center.copy())
            if args.stop_off_track and sim.off_track:
                break
            if show:
                top = sim.top_view(size=res.overlay.shape[0], trail=trail[-400:])
                cv2.imshow(WINDOW, compose_view(res.overlay, top))
                wait = max(1, int((wall0 + (i + 1) * dt - time.perf_counter()) * 1000))  # real time
                key = cv2.waitKey(wait) & 0xFF
                if key in (ord("q"), 27):
                    break
                if key == ord("l"):
                    show_lines = not show_lines
                if key == ord(" "):
                    t0 = time.perf_counter()
                    while (cv2.waitKey(50) & 0xFF) not in (ord(" "), ord("q"), 27):
                        pass
                    wall0 += time.perf_counter() - t0
    finally:
        if rec:
            rec.close()
    n = max(1, sum(modes.values()))
    summary = {
        "track": track_kind, "style": style, "seed": seed, "track_length_h": round(track.length, 1),
        **sim.stats.as_dict(),
        "passed": sim.stats.laps >= 1 and sim.stats.off_track_frames == 0,
        "detected_dashed_pct": round(100 * modes["dashed"] / n, 1),
        "avg_process_ms": round(float(np.mean(times)) if times else 0.0, 1),
        "output": str(out_dir) if out_dir else None,
    }
    if out_dir:
        (out_dir / "summary.json").write_text(json.dumps(summary, indent=2))
    return summary


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--track", default="course", help="oval | course | random:<seed> (default: course)")
    ap.add_argument("--style", default="board", choices=["board", "mat"])
    ap.add_argument("--seed", type=int, default=0, help="start point, lighting and noise")
    ap.add_argument("--duration", type=float, default=60.0, help="seconds (default: 60, like the race)")
    ap.add_argument("--runs", type=int, default=0, help="benchmark: this many random tracks/starts, headless")
    ap.add_argument("--config", help="config TOML file (default: config.toml)")
    ap.add_argument("--out", default="recordings")
    ap.add_argument("--no-show", action="store_true")
    ap.add_argument("--record", action="store_true", help="save original + overlay video and CSV")
    ap.add_argument("--stop-off-track", action="store_true", help="end the run when the car leaves the road")
    ap.add_argument("--lines", action="store_true", help="show the bird's-eye mini-map")
    args = ap.parse_args()
    cfg = load_config(args.config)

    if args.runs:
        results = []
        for k in range(args.runs):
            s = run_once(f"random:{args.seed + k}", args.style, args.seed + k, cfg, args, show=False,
                         record=args.record)
            results.append(s)
            print(f"random:{args.seed + k:<4} laps {s['laps']}  off-track frames {s['off_track_frames']:4d}  "
                  f"first off {s['first_off_track_s']}  |offset| {s['mean_abs_offset_h']:.2f} h  "
                  f"{'PASS' if s['passed'] else 'fail'}")
        passed = sum(r["passed"] for r in results)
        laps = [r["laps"] for r in results]
        print(f"\npassed {passed}/{len(results)}  (>=1 lap, never off the road)   "
              f"laps per minute: mean {np.mean(laps):.1f}, min {min(laps)}, max {max(laps)}")
    else:
        s = run_once(args.track, args.style, args.seed, cfg, args, show=not args.no_show, record=args.record)
        print(json.dumps(s, indent=2))
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
