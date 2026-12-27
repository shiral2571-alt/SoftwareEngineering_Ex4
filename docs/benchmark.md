# Training mechanism and benchmark

Assignment item 7: how the car gets better, and how we measure it, in the simulator and on real videos.

## Training mechanism

There is no neural network. "Training" here means **fitting the numbers of a simple model to our car and our track**: camera angle,
turning circles, speed, delay, line contrast. The loop is always the same:

```
 1 drive ──► 2 measure ──► 3 find the cause ──► 4 change ONE thing ──► 5 check without the car ──► 1 drive again
 (recorded)  (laps, cm)    (replay the drive)    (config / car file)    (replay, simulator, tests)
```

1. **Drive.** Every drive saves the original video, the overlay video and `commands.csv`; we also film from above with a phone.
2. **Measure.** From the video from above: lap times and the distance of the car's centre from the middle line.
3. **Find the cause.** The recording is played through the same program again: what did the car see, remember and decide?
4. **Change one thing.** Car numbers go to `cars/<car WiFi>.toml`, general settings to `config.toml`. Both are plain text files.
5. **Check.** Replay (seconds), automatic tests, and the simulator. Only then the car drives again.

New car? The steps in the [README](../README.md#the-real-car) measure its numbers (`check_car.py`, `calibrate_camera.py`).
The choice of settings is made by hand. Automatic tuning (FR-30) was planned and not built.

Examples of what this loop found: the dashes hidden by light (dashes seen on the long straight 16-29 % -> 52-87 % of the pictures), the reverse gear
at a third of the expected speed, 30 % instead of 36 % to stay inside the lines (18 % -> 4 % of the time beyond the line).

## Benchmark 1: simulator

`python run_sim.py --runs 6 --no-show` (add `--style mat` for the mat): 60 s races on random tracks from random start points, with a generic car.
Pass = at least one lap and never off the road. Measured 2026-12-27 with the submitted code:

| Track style | Passed | Laps per minute |
|---|---|---|
| Hand-drawn board | 6 / 6 | 6.0 |
| Printed mat | 4 / 4 | 6.0 |

`python benchmark_car.py` does the same with **our** car (measured circles, delay, speed) on copies of the **real** boards, and compares the turn planner
with the older rules (`--old-rules`). Easy board at 50 %: planner 8/8, older rules 0/4 (2026-12-23, [results](results.md)).

## Benchmark 2: real FPV videos

`python run_video.py "data/*.mp4" --no-show`: the course videos. It measures how often the line is found and how long a picture takes.
"Any line" also counts the solid lines and a line remembered for a moment. Measured 2026-12-27:

| Video | Track | Pictures | Dashed line found | Any line |
|---|---|---|---|---|
| 4 | board | 818 | 90.0 % | 100.0 % |
| 5 | board | 1501 | 89.0 % | 100.0 % |
| 6 | board | 595 | 93.9 % | 100.0 % |
| 7 | board | 899 | 100.0 % | 100.0 % |
| 8 | board | 1455 | 99.4 % | 100.0 % |
| 9 | mat | 893 | 73.1 % | 98.9 % |
| 10 | mat | 712 | 74.6 % | 98.2 % |
| 11 | mat | 736 | 72.4 % | 99.6 % |

The target (NFR-12) is 90 % for each kind of track: **met on the boards (94 % together), not on the mats (73 %)**. Finding a line does not prove that it is the right one: that was checked by eye
([results](results.md)). A picture took 10-18 ms on average while driving the car; 40 ms would be enough for 25 pictures per second.

## Benchmark 3: the real car

What counts in the end. Measured from the video from above (hairpin board, clockwise, `--back-up`):

| Drive | Limit | Laps | Centre beyond the solid line |
|---|---|---|---|
| 2026-12-24, 20:03 | 36 % | 28.2 + 27.4 s, off the board in the third | 14.5 % of the time |
| 2026-12-24, 20:10 | 36 % | three tries: one lap (~34 s), 0, 0 (before the contrast fix) | not measured |
| 2026-12-24, 20:26 | 36 % | 35.7 + 40.8 + 42.3 s, stopped by hand | 17.8 % |
| 2026-12-25, 13:12 | 30 % | 46.5 s, stopped by hand in the second | 3.5-3.9 % |
| 2026-12-25, 13:29 | 50 % | ~23 s (left its road on the way), off the board in the second | not filmed |

The other boards are in [conclusions.md](conclusions.md) and [results.md](results.md).
