"""Drive the real car autonomously (stage 7). Run check_car.py first.

The same pipeline as on videos and in the simulator: car camera (RTSP) -> middle line ->
Wheel/Speed -> UDP packets to the car. Everything is recorded: original video, overlay video,
commands.csv (time,frame,wheel,speed), summary.json.

The car starts STOPPED. Keys in the window:
    Space = start / stop autonomous driving
    + / - = speed limit up / down by 10 % (the real top speed; the car still slows in turns)
    M     = manual driving on/off (testing only, never in a race). Hold W = forward, S = backward,
            A / D = steer (arrows work too); release = stop / straight. Space = stop.
    L     = bird's-eye mini-map,  Q / Esc = stop the car and quit

Safety: the car stops when you press Space or Q, when the program ends or crashes, when the video
freezes for more than [car] video_timeout, and when the control loop stops sending (watchdog).

    python run_car.py
    python run_car.py --max-speed 40        # start with a top speed of 40 % (+/- to change while driving)
    python run_car.py --video data/4.mp4    # rehearse without a car (commands go nowhere)
"""

from __future__ import annotations

import argparse
import json
import time
from collections import Counter

import cv2
import numpy as np

from src.car.link import CarLink
from src.car.protocol import set_steer_range
from src.car.video import LatestFrameSource
from src.car.profile import CAR_FILE, apply_profile, choose_car, describe
from src.config import load_config, video_source_args
from src.control.manual import KeyReader, ManualDriver, key_name
from src.core.pipeline import Pipeline
from src.vision.overlay import open_window
from src.core.recorder import Recorder, new_run_dir

WINDOW = "Car - The Amazing Race (Space = start/stop, Q = quit)"


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", help="config TOML file (default: config.toml)")
    ap.add_argument("--video", help="video file / URL instead of the car's camera (rehearsal)")
    ap.add_argument("--max-speed", type=float, help="top speed in %% (default: [control] max_speed); +/- change it")
    ap.add_argument("--out", default="recordings")
    ap.add_argument("--no-record", action="store_true")
    ap.add_argument("--car", help="car name (its WiFi name); default: the WiFi the laptop is connected to")
    ap.add_argument("--hairpins", action="store_true",
                    help="planned hairpin manoeuvre on (for a board with hairpins; [control] plan_hairpins); "
                         "uses the old rules")
    ap.add_argument("--old-rules", action="store_true",
                    help="steer with the old corner rules instead of the turn planner (to compare on the track)")
    ap.add_argument("--turn-min", type=float, metavar="SPEED",
                    help="turn planner: do not slow below this %% in turns (never above --max-speed); try 33")
    ap.add_argument("--swing", type=float, metavar="H",
                    help="turn planner: enter bends tighter than the car's circle from the outside, up to H camera "
                         "heights (1 = 3.2 cm); try 1.2 on the hairpin board")
    ap.add_argument("--back-up", action="store_true",
                    help="turn planner: in a bend the car cannot make in one go, back up a little and go on "
                         "(for a board with hairpins)")
    ap.add_argument("--steer-range", type=int, metavar="N",
                    help="test: steering bytes at full lock = 128 -/+ N (now 64, most 127): does the car turn tighter? "
                         "Measure in manual mode (M); the planner still expects the old circles")
    args = ap.parse_args()
    cfg = load_config(args.config)
    car_name = args.car if args.video else choose_car(args.car)
    profile = apply_profile(cfg, car_name)  # this car's calibration: cars/<wifi>.toml
    print(describe(car_name, profile))
    cfg.control.plan_hairpins = cfg.control.plan_hairpins or args.hairpins
    if args.old_rules or args.hairpins:
        cfg.control.planner = False
    if args.turn_min is not None:
        cfg.control.plan_turn_min = args.turn_min
    if args.swing is not None:
        cfg.control.plan_swing = args.swing
    cfg.control.plan_back = cfg.control.plan_back or args.back_up
    print("Steering: " + ("turn planner" if cfg.control.planner else "old corner rules"))
    car = cfg.car
    if args.steer_range is not None:
        set_steer_range(car, args.steer_range)
        print(f"TEST steering bytes: left {car.steer_left}, right {car.steer_right}")
    if args.video:
        car.ip, car.control_port = "127.0.0.1", 23458
    limit = args.max_speed if args.max_speed is not None else cfg.control.max_speed

    try:
        src = LatestFrameSource(args.video or car.video_url, open_timeout=5, **video_source_args(car))
    except ConnectionError as e:
        print(f"{e}\nRun `python check_car.py` to find the problem.")
        return
    pipe = Pipeline(cfg)
    pipe.controller.set_speed_limit(limit)
    out_dir = None if args.no_record else new_run_dir(args.out, "car")
    rec = Recorder(out_dir, car.video_fps or src.reported_fps or 25.0, src.size, save_original=True) if out_dir else None
    if out_dir and car_name:  # which car recorded this (calibrate_camera.py --video can use it)
        (out_dir / CAR_FILE).write_text(car_name, encoding="utf-8")
    modes, times = Counter(), []
    manual, driver, keys, show_lines = False, ManualDriver(), KeyReader(WINDOW), False
    start_t = last_t = None
    driving_time = 0.0
    print("Ready. The car is STOPPED. Press Space in the video window to start.")

    with CarLink(car, max_speed=limit) as link:
        try:
            while True:
                f = src.read(timeout=car.video_timeout)
                if f is None:  # video frozen or ended: stop the car (NFR-4)
                    if link.armed:
                        link.disarm()
                        print("Video lost - car stopped.")
                    if src.ended:
                        break
                    cv2.waitKey(1)
                    continue
                if start_t is None:
                    start_t = f.time
                dt = 1 / 25 if last_t is None else max(1e-3, f.time - last_t)
                last_t = f.time
                if link.armed:
                    driving_time += dt
                state = ("MANUAL" if manual else "AUTO") + (" - DRIVING" if link.armed else " - STOPPED (Space)")
                res = pipe.step(f.image, dt, fps=src.fps,
                                extra=f"{state}  t={driving_time:4.1f}s  limit {limit:.0f}% (+/-)",
                                show_lines=show_lines,
                                override=driver.command(dt, keys, limit) if manual else None,
                                moving=link.armed)
                reverse_ok = manual or res.command.allow_reverse  # autonomous: lost line, or --back-up in a tight bend
                link.set(res.command.wheel, res.command.speed, allow_reverse=reverse_ok)
                speed = max(-limit, min(res.command.speed, limit))
                if not reverse_ok:
                    speed = max(0.0, speed)
                sent_wheel, sent_speed = (res.command.wheel, speed) if link.armed else (50.0, 0.0)
                times.append(res.process_ms)
                modes[res.lane.mode] += 1
                if rec:
                    rec.write(f.index, f.time - start_t, f.image, res.overlay, sent_wheel, sent_speed)

                if start_t == f.time:  # first frame: a big, resizable window (the ffmpeg video is only 640 px)
                    open_window(WINDOW, res.overlay.shape)
                cv2.imshow(WINDOW, res.overlay)
                key = cv2.waitKeyEx(1)
                keys.feed(key)
                ch = key_name(key)
                if ch == "q" or key == 27:
                    break
                if ch in ("+", "=", "-", "_"):
                    limit = min(100.0, limit + 10) if ch in ("+", "=") else max(10.0, limit - 10)
                    pipe.controller.set_speed_limit(limit)
                    link.max_speed = limit
                    print(f"Speed limit {limit:.0f} %")
                elif ch == " ":
                    if link.armed:
                        link.disarm()
                        print("Stopped.")
                    elif not manual:
                        pipe.reset()
                        link.arm()
                        print("Driving!")
                    else:  # manual: Space stops, keys move the car again
                        link.arm()
                elif ch == "m":
                    manual = not manual
                    driver = ManualDriver()
                    if manual:  # the car moves only while W / S is held
                        link.arm()
                        print("Manual mode: hold W/S to drive, A/D to steer.")
                    else:
                        link.disarm()
                        print("Autonomous mode - STOPPED. Press Space to start.")
                elif ch == "l":
                    show_lines = not show_lines
        finally:
            link.disarm()
            src.close()
            if rec:
                rec.close()
            cv2.destroyAllWindows()

        n = max(1, sum(modes.values()))
        summary = {
            "source": args.video or car.video_url,
            "frames": n,
            "camera_fps": round(src.fps, 1),
            "driving_time_s": round(driving_time, 1),
            "speed_limit_pct": limit,
            "detected_dashed_pct": round(100 * modes["dashed"] / n, 1),
            "modes": dict(modes),
            "avg_process_ms": round(float(np.mean(times)) if times else 0.0, 1),
            "packets_sent": link.packets_sent,
            "watchdog_stops": link.watchdog_stops,
            "output": str(out_dir) if out_dir else None,
        }
    if out_dir:
        (out_dir / "summary.json").write_text(json.dumps(summary, indent=2))
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
