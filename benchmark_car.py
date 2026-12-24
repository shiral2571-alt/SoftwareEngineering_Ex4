"""Benchmark in the simulator with OUR car and the REAL boards, both measured from overhead videos (2026-12-23).

    python benchmark_car.py                          # turn planner: easy board at 40 and 50 %, both directions
    python benchmark_car.py --old-rules              # the old corner rules, to compare
    python benchmark_car.py --wrong                  # what if a measurement is wrong? (radius, delay, speed, ...)
    python benchmark_car.py --track u --limits 40    # board with hairpins

run_sim.py uses a generic car; this one has the measured turning circles, delay, speed and dead zone, so it
fails where the real car failed. Takes ~1 minute. Do not run it while the laptop drives the car.
A run "finished" if the car never got 14 cm away from the middle line (the road is 12 cm wide).
"""

from __future__ import annotations

import argparse
import copy
import math
from concurrent.futures import ProcessPoolExecutor

import cv2
import numpy as np

from src.car.profile import apply_profile
from src.config import load_config
from src.core.pipeline import Pipeline
from src.sim.simulator import Simulator
from src.sim.track import Track, _catmull_rom_closed

CAR = "WL_FPV_CAR_64898598"
PX_PER_CM = 9.333  # of the overhead pictures the points below were clicked on
BOARDS = {  # middle line of the real boards, pixels of the straightened overhead picture
    "easy": [(182, 330), (182, 225), (195, 192), (240, 178), (400, 178), (600, 178), (860, 180), (908, 200), (922, 255),
             (923, 450), (913, 545), (882, 598), (835, 622), (780, 625), (700, 602), (610, 573), (520, 568), (440, 578),
             (350, 602), (275, 610), (215, 590), (188, 545), (182, 440)],
    "u": [(190, 235), (203, 205), (245, 184), (290, 181), (328, 193), (352, 230), (367, 330), (376, 425), (396, 465),
          (435, 480), (560, 484), (680, 480), (725, 465), (750, 425), (768, 350), (778, 250), (797, 205), (845, 187),
          (895, 197), (928, 240), (938, 400), (942, 600), (930, 645), (890, 664), (700, 668), (400, 672), (250, 668),
          (212, 645), (198, 590), (192, 400)],
}
ROAD_CM, DASH_CM = 12.0, 6.1
WRONG = {  # name -> how the simulated car differs from what the planner believes
    "as measured": {}, "camera height -10%": {"h_cm": 2.9}, "camera height +10%": {"h_cm": 3.5},
    "car turns 15% wider": {"radius": 1.15}, "car turns 15% tighter": {"radius": 0.85},
    "delay 0.20 s": {"frames": 3}, "delay 0.36 s": {"frames": 7},
    "car 20% faster": {"speed": 1.2}, "car 20% slower": {"speed": 0.8},
    "no braking in turns": {"drag": 0.0},
    "gyro reads 20% low": {"gyro": 0.8}, "gyro reads 20% high": {"gyro": 1.25},
}


def run(job: tuple) -> dict:
    track_name, limit, seconds, seed, planner, wrong = job
    cv2.setNumThreads(1)
    w = {"h_cm": 3.2, "radius": 1.0, "frames": 5, "speed": 1.0, "gyro": 1.0, "drag": 1.0, **WRONG[wrong]}
    cm = w["h_cm"]  # 1 h (camera height) in cm
    cfg = load_config()
    apply_profile(cfg, CAR)
    cfg.control.planner = planner
    cfg.control.gyro_scale = 1.0  # the simulated background is far away: the camera gyro reads the real turn
    track = Track(_catmull_rom_closed(np.array(BOARDS[track_name], float) / (PX_PER_CM * cm)), name=track_name,
                  style="pink", road_width=ROAD_CM / cm)
    s = copy.deepcopy(cfg.sim)
    s.width, s.height, s.ppu, s.brightness_jitter = 640, 360, 20, 0.08
    s.wheelbase, s.camera_ahead = 6 / cm, 4.3 / cm
    s.max_steer_deg = math.degrees(math.atan(6 / (11.8 * w["radius"])))  # rear axle circles: 11.8 cm right, 17 left
    s.steer_scale_right = 1.0
    s.steer_scale_left = math.degrees(math.atan(6 / (17 * w["radius"]))) / s.max_steer_deg
    s.steer_deadband, s.max_speed, s.latency_frames = 8, 56 / cm * w["speed"], w["frames"]
    s.turn_drag = w["drag"]
    s.dash_period, s.dash_fraction, s.line_width = DASH_CM / cm, 0.6, 0.35 / cm
    camera = copy.deepcopy(cfg.vision)
    camera.horizon, camera.focal, camera.dash_period_board = 0.50, 0.57, DASH_CM / cm
    sim = Simulator(track, s, camera, seed=seed)
    sim.reset(int(np.random.default_rng(seed).integers(len(track.center))), bool(seed % 2))  # odd = other direction
    pipe = Pipeline(cfg)
    pipe.controller.set_speed_limit(limit)
    read = pipe.gyro.update
    pipe.gyro.update = lambda image: read(image) * w["gyro"]
    off = []
    for _ in range(int(seconds * 25)):
        cmd = pipe.step(sim.render(), 0.04).command
        sim.step(cmd.wheel, cmd.speed, 0.04)
        off.append(abs(sim.offset) * cm)
        if off[-1] > 14:  # clearly off the board
            break
    laps = abs(sim.stats.progress) / track.length
    return dict(key=(track_name, limit, wrong), ok=off[-1] <= 14, per_min=laps / sim.stats.time * 60,
                out=float(np.mean(np.array(off) > ROAD_CM / 2)), worst=max(off))


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--track", default="easy", choices=sorted(BOARDS))
    ap.add_argument("--limits", type=float, nargs="+", default=[40.0, 50.0], help="speed limits in %%")
    ap.add_argument("--runs", type=int, default=4, help="runs per line (start points; odd ones drive the other way)")
    ap.add_argument("--first-seed", type=int, default=0)
    ap.add_argument("--seconds", type=float, default=30.0)
    ap.add_argument("--old-rules", action="store_true")
    ap.add_argument("--wrong", action="store_true", help="also with every measurement 10-25 %% wrong")
    ap.add_argument("--workers", type=int, default=6)
    a = ap.parse_args()
    cases = list(WRONG) if a.wrong else ["as measured"]
    jobs = [(a.track, v, a.seconds, s, not a.old_rules, c) for v in a.limits for c in cases
            for s in range(a.first_seed, a.first_seed + a.runs)]
    with ProcessPoolExecutor(a.workers) as pool:
        results = list(pool.map(run, jobs))
    print("old corner rules" if a.old_rules else "turn planner")
    for key in dict.fromkeys(r["key"] for r in results):
        q = [r for r in results if r["key"] == key]
        print(f"{key[0]:5s}{key[1]:4.0f} %  {key[2]:22s} finished {sum(r['ok'] for r in q)}/{len(q)}"
              f"  laps/min {np.mean([r['per_min'] for r in q]):.1f}  outside the road {100 * np.mean([r['out'] for r in q]):4.1f} %"
              f"  farthest {max(r['worst'] for r in q):4.1f} cm")


if __name__ == "__main__":
    main()
