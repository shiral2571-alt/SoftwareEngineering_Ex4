"""Drive the car in the simulator with the same pipeline as on real videos (car gate 2).

The simulator renders an FPV image -> the pipeline finds the middle line and decides Wheel/Speed ->
the simulated car moves. Like a real race: 60 seconds, count laps, the car must stay on the road.

Examples:
    python run_sim.py                          # course track, live view
    python run_sim.py --manual                 # drive it yourself with the keyboard
    python run_sim.py --track random:7 --style mat
    python run_sim.py --runs 20 --no-show      # benchmark: 20 random tracks and start points

Keys in the window:
    M = switch between AUTO (the algorithm drives) and MANUAL (you drive)
    Manual driving: hold W / S (or Up / Down) = forward / backward, hold A / D (or Left / Right) = steer
    + / - = speed limit up / down (auto and manual)
    R = restart at a random place,  P = pause,  L = bird's-eye mini-map,  H = key legend,  Q / Esc = quit
"""

from __future__ import annotations

import argparse
import json
import time
from collections import Counter

import cv2
import numpy as np

from src.config import load_config, use_sim_motion
from src.control.manual import KeyReader, ManualDriver, key_name
from src.core.pipeline import Pipeline
from src.core.recorder import Recorder, new_run_dir
from src.sim.simulator import Simulator
from src.sim.track import Track

WINDOW = "Simulator - The Amazing Race (Q to quit)"


LEGEND = [
    "M   auto / manual",
    "A D  or  <- ->   steer",
    "hold W / S  forward / back",
    "+ -   speed limit",
    "R   restart   P   pause",
    "L   mini-map  H   help",
    "Q   quit",
]


def draw_legend(img: np.ndarray, manual: bool) -> None:
    """Key legend in the bottom-left corner of the map panel."""
    h, w = img.shape[:2]
    s = max(0.6, h / 520)
    lh = int(26 * s)
    box_h, box_w = lh * (len(LEGEND) + 1) + 8, int(260 * s)
    y0 = h - box_h - 8
    roi = img[y0:y0 + box_h, 8:8 + box_w]
    roi[:] = (0.35 * roi).astype(np.uint8)
    title = "MANUAL - you drive" if manual else "AUTO - algorithm drives"
    cv2.putText(img, title, (16, y0 + lh), cv2.FONT_HERSHEY_SIMPLEX, 0.6 * s,
                (0, 200, 255) if manual else (0, 220, 0), max(1, int(2 * s)), cv2.LINE_AA)
    for k, line in enumerate(LEGEND):
        cv2.putText(img, line, (16, y0 + lh * (k + 2)), cv2.FONT_HERSHEY_SIMPLEX, 0.55 * s,
                    (255, 255, 255), 1, cv2.LINE_AA)


def compose_view(overlay: np.ndarray, top: np.ndarray, max_width: int = 1600, legend: bool = False,
                 manual: bool = False) -> np.ndarray:
    """FPV overlay on the left, top map on the right (scaled to the same height), optional key legend."""
    h = overlay.shape[0]
    top = cv2.resize(top, (max(1, int(round(top.shape[1] * h / top.shape[0]))), h))
    if legend:
        draw_legend(top, manual)
    view = np.hstack([overlay, top])
    if view.shape[1] > max_width:
        view = cv2.resize(view, (max_width, int(max_width * view.shape[0] / view.shape[1])))
    return view


def run_once(track_kind: str, style: str, seed: int, cfg, args, show: bool, record: bool) -> dict:
    road = cfg.vision.road_width_mat if style == "mat" else cfg.vision.road_width_board
    track = Track.make(track_kind, style=style, road_width=road)
    sim = Simulator(track, cfg.sim, cfg.vision, seed=seed)
    sim.reset()  # random place on the track, random direction (SRS FR-10a)
    use_sim_motion(cfg)
    pipe = Pipeline(cfg)
    dt = 1.0 / cfg.sim.fps
    duration = args.duration if args.duration is not None else (1e9 if args.manual else 60.0)
    frames = int(min(duration * cfg.sim.fps, 2**31))
    manual, driver, keys = args.manual and show, ManualDriver(), KeyReader(WINDOW)
    limit = args.max_speed if args.max_speed is not None else cfg.control.max_speed
    pipe.controller.set_speed_limit(limit)
    out_dir = new_run_dir(args.out, f"sim_{track_kind.replace(':', '-')}_{style}_s{seed}") if record else None
    rec = Recorder(out_dir, cfg.sim.fps, (cfg.sim.width, cfg.sim.height), save_original=True) if record else None
    modes, times, trail = Counter(), [], []
    show_lines, show_help, wall0 = args.lines, True, time.perf_counter()
    try:
        for i in range(frames):
            image = sim.render()
            mode = "MANUAL (M = auto)" if manual else "AUTO (M = drive yourself)"
            res = pipe.step(image, dt, fps=None if not times else 1000 / np.mean(times[-25:]),
                            extra=f"{mode}   t={sim.stats.time:4.1f}s  laps={sim.stats.laps}  limit {limit:.0f}%"
                                  + ("  OFF ROAD" if sim.off_track else ""),
                            show_lines=show_lines, override=driver.command(dt, keys, limit) if manual else None)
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
                cv2.imshow(WINDOW, compose_view(res.overlay, top, legend=show_help, manual=manual))
                wait = max(1, int((wall0 + (i + 1) * dt - time.perf_counter()) * 1000))  # real time
                key = cv2.waitKeyEx(wait)
                keys.feed(key)
                ch = key_name(key)
                if ch == "q" or key == 27:
                    break
                if ch in ("+", "=", "-", "_"):
                    limit = min(100.0, limit + 10) if ch in ("+", "=") else max(10.0, limit - 10)
                    pipe.controller.set_speed_limit(limit)
                elif ch == "m":
                    manual = not manual
                    driver = ManualDriver()
                elif ch == "l":
                    show_lines = not show_lines
                elif ch == "h":
                    show_help = not show_help
                elif ch == "r":
                    sim.reset()
                    pipe.reset()
                    trail.clear()
                    driver = ManualDriver()
                elif ch == "p":
                    t0 = time.perf_counter()
                    while chr(cv2.waitKey(50) & 0xFF).lower() not in ("p", "q"):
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
    ap.add_argument("--track", help="oval | course | square[:r] | snake[:r] | random:<seed> (default: course;\n"
                                    "with --runs: random tracks, or this track from different start points)")
    ap.add_argument("--style", default="board", choices=["board", "pink", "mat"])
    ap.add_argument("--seed", type=int, default=0, help="start point, lighting and noise")
    ap.add_argument("--duration", type=float, help="seconds (default: 60 like the race; no limit with --manual)")
    ap.add_argument("--manual", action="store_true", help="start in manual mode: drive with the keyboard")
    ap.add_argument("--max-speed", type=float, help="top speed in %% (default: [control] max_speed); +/- change it")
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
            kind = args.track or f"random:{args.seed + k}"  # a fixed track: new start point each run
            s = run_once(kind, args.style, args.seed + k, cfg, args, show=False, record=args.record)
            results.append(s)
            print(f"{kind:<10} s{args.seed + k:<3} laps {s['laps']}  off-track frames {s['off_track_frames']:4d}  "
                  f"first off {s['first_off_track_s']}  |offset| {s['mean_abs_offset_h']:.2f} h  "
                  f"{'PASS' if s['passed'] else 'fail'}")
        passed = sum(r["passed"] for r in results)
        laps = [r["laps"] for r in results]
        print(f"\npassed {passed}/{len(results)}  (>=1 lap, never off the road)   "
              f"laps per minute: mean {np.mean(laps):.1f}, min {min(laps)}, max {max(laps)}")
    else:
        s = run_once(args.track or "course", args.style, args.seed, cfg, args, show=not args.no_show, record=args.record)
        print(json.dumps(s, indent=2))
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
