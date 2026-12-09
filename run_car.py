"""Drive the real car autonomously (stage 7). Run check_car.py first.

The same pipeline as on videos and in the simulator: car camera (RTSP) -> middle line ->
Wheel/Speed -> UDP packets to the car. Everything is recorded: original video, overlay video,
commands.csv (time,frame,wheel,speed), summary.json.

The car starts STOPPED. Keys in the window:
    Space = start / stop autonomous driving
    M     = manual driving (testing only, never in a race): A/D steer, W/S speed, Space = stop
    L     = bird's-eye mini-map,  Q / Esc = stop the car and quit

Safety: the car stops when you press Space or Q, when the program ends or crashes, when the video
freezes for more than [car] video_timeout, and when the control loop stops sending (watchdog).

    python run_car.py
    python run_car.py --max-speed 40        # limit the speed for the first runs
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
from src.car.video import LatestFrameSource
from src.config import load_config, use_car_camera
from src.control.manual import ManualDriver
from src.core.pipeline import Pipeline
from src.core.recorder import Recorder, new_run_dir

WINDOW = "Car - The Amazing Race (Space = start/stop, Q = quit)"


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", help="config TOML file (default: config.toml)")
    ap.add_argument("--video", help="video file / URL instead of the car's camera (rehearsal)")
    ap.add_argument("--max-speed", type=float, help="Speed limit in %% (default: [control] max_speed)")
    ap.add_argument("--out", default="recordings")
    ap.add_argument("--no-record", action="store_true")
    args = ap.parse_args()
    cfg = use_car_camera(load_config(args.config))
    car = cfg.car
    if args.video:
        car.ip, car.control_port = "127.0.0.1", 23458
    limit = args.max_speed if args.max_speed is not None else cfg.control.max_speed

    try:
        src = LatestFrameSource(args.video or car.video_url, open_timeout=5, transport=car.rtsp_transport)
    except ConnectionError as e:
        print(f"{e}\nRun `python check_car.py` to find the problem.")
        return
    pipe = Pipeline(cfg)
    out_dir = None if args.no_record else new_run_dir(args.out, "car")
    rec = Recorder(out_dir, src.reported_fps or 25.0, src.size, save_original=True) if out_dir else None
    modes, times = Counter(), []
    manual, driver, show_lines = False, ManualDriver(max_speed=limit), False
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
                                extra=f"{state}  t={driving_time:4.1f}s  limit {limit:.0f}%",
                                show_lines=show_lines, override=driver.command(dt) if manual else None)
                link.set(res.command.wheel, res.command.speed)
                sent_wheel, sent_speed = (res.command.wheel, min(res.command.speed, limit)) if link.armed else (50.0, 0.0)
                times.append(res.process_ms)
                modes[res.lane.mode] += 1
                if rec:
                    rec.write(f.index, f.time - start_t, f.image, res.overlay, sent_wheel, sent_speed)

                cv2.imshow(WINDOW, res.overlay)
                key = cv2.waitKeyEx(1)
                ch = chr(key & 0xFF).lower() if 0 <= key < 256 else ""
                if ch == "q" or key == 27:
                    break
                if manual and ch != " " and driver.handle_key(key):
                    continue
                if ch == " ":
                    if link.armed:
                        link.disarm()
                        driver.speed = 0.0
                        print("Stopped.")
                    else:
                        pipe.reset()
                        link.arm()
                        print("Driving!")
                elif ch == "m":
                    manual = not manual
                    driver = ManualDriver(max_speed=limit)
                    print("Manual mode" if manual else "Autonomous mode")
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
