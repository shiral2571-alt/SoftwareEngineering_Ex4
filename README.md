# The Amazing Race – Autonomous FPV RC Car

Software Engineering course, Ex4. A small RC car with a WiFi camera on its roof drives itself
around a track: **no human in the loop**. Our computer watches the camera feed, finds the lane,
and sends steering and speed commands in real time.

> **Result (2026-12-27):** the real car drives by itself on all three boards we had, at least one full lap in under a minute on each.
> Best filmed drive: a white board, **five laps in a row in 61 s**, nobody steering.
> On the hardest one (hairpins): two laps in 55.6 s at best, or one clean lap in 46.5 s. Not every try succeeds.
> Read the [conclusions](docs/conclusions.md) (2 minutes) or [all drives and numbers](docs/results.md).

## Drive in 3 steps

```bash
pip install -r requirements.txt     # once, while the laptop still has internet
# turn the car on, connect the laptop to the car's WiFi (WL_FPV_CAR_...), put the car on the dashed line
python run_car.py --max-speed 30    # Space = start / stop, Q = quit
```

| Board | Command |
|---|---|
| With hairpins | `python run_car.py --max-speed 30 --back-up` (**our race setting**) |
| Without hairpins | `python run_car.py --max-speed 40` (45 on the white board, 2026-12-27) |
| From the phone | `python run_web.py --car --max-speed 30 --back-up`, then open the printed address on the phone |
| No car? | `python run_sim.py` (simulator) or `python run_web.py` (simulator on the phone) |

Full battery, clockwise if you may choose, start straight on the dashed line.

## The problem

Given the live FPV (first-person view) video from a mini RC car, design a **real-time control loop**
that drives the car around a track and completes **as many laps as possible in 1 minute without
leaving the lane**.

- **Pass minimum:** one full lap in under 1 minute, staying in the lane.
- **The track may change**, so nothing may be hard-coded to one track layout.
- It has to **actually work in a live demo in class**.

### What the car sees

Sample videos from the course (`data/`, not committed) show **two kinds of track**, and the race may
use either (there are not enough printed mats for every group):

| | Printed road mat | Hand-drawn board |
|---|---|---|
| Surface | dark blue/grey "asphalt" | white board / paper on a grey floor |
| Lane lines | **white**: dashed center, solid edges | **black marker**: dashed center, solid edges |
| Distractors | red/white curbs, green "grass", yellow paint, crossings | edge of the board vs. the floor, board curling, uneven hand-drawn lines |
| Sample FPV videos | `9.mp4`–`11.mp4`, 1920×1080 @ 25 fps, 28–36 s | `4.mp4`–`8.mp4`, 848×478 @ 25 fps, 24–60 s |

Common to both:
- the camera sits a few cm above the floor with a wide lens, so the horizon is at about the middle
  of the image and the upper half is room clutter (people, feet, tables, ceiling lights);
- motion blur, lighting changes and WiFi compression artifacts;
- frame size differs between recordings, so processing must not depend on resolution.

`demo1.mp4` and `demo2.mp4` are third-person phone videos of a car driving autonomously on each
track type (reference only, not FPV input).

**So the lane detector must not assume a line color.** It must find thin, high-contrast lines on
either a dark or a light surface.

### The loop

```
 camera frame ──► lane detection ──► controller ──► command ──► car
   (video / sim /     (lane center,     (wheel %,       (UDP packet /
    RTSP stream)       heading)          speed %)        sim / log only)
        ▲                                                     │
        └──────────────── recorder: overlay video, CSV (+ raw video when live) ◄─┘
```

The **vision** and **control** parts never know where frames come from or where commands go.
The same code runs on a recorded video, in the simulator, and on the real car; only the
*frame source* and the *command sink* adapters change.

## Scope

**In scope**
- Middle-line detection on FPV frames: the car follows the **dashed center line**, and may use
  both lanes (anywhere between the two solid edge lines). Live overlay: middle line in **yellow**,
  plus **Wheel** and **Speed** values on screen.
- A controller that turns the lane position into Wheel (0–100 %, 50 % = straight) and
  Speed (0–100 %; reverse only for the short back-ups below).
- An FPV **simulator** that looks and behaves as close as possible to the real car's video.
- Adapters for: recorded video files, the simulator, and the real car (RTSP video in, UDP commands out).
- Recording every run: original video, overlay video, and a CSV `time,frame,wheel,speed`
  at the original frame rate.
- A **simple smartphone web app** to start/stop the autonomous run, record, and watch the overlay.
- A benchmark and tuning ("training") procedure, a testing strategy, races, and a recorded demo.

**Out of scope**
- Manual driving as part of a race (no human in the loop; a manual mode may exist only for setup/debug).
- Reverse driving (except a short back-up to find a lost line or, with `--back-up`, in a bend the car cannot make in one go), obstacle avoidance, other cars on the track.
- Changing the car's hardware or firmware.
- Heavy deep-learning models that need a GPU (we start simple: classic computer vision + a planner that tries steering plans).

## Assignment checklist

| # | To do | Where | State |
|---|---|---|---|
| 1 | Repository, problem and scope | this README | done |
| 2 | Software Requirements Spec | [docs/SRS.md](docs/SRS.md) | done |
| 3 | Technical review of related simulators | [docs/simulator_review.md](docs/simulator_review.md) | done |
| 4 | Simulator close to the real video and car | `run_sim.py`, `src/sim/`; with our measured car on the real boards: `benchmark_car.py` | done |
| 5 | Control loop that drives in the simulator | `src/control/`, `src/core/pipeline.py` | done |
| 6 | Overlay on real videos: lane centre, Wheel, Speed | `run_video.py` | done |
| 7 | Training mechanism and benchmark, simulation and real videos | [docs/benchmark.md](docs/benchmark.md) | done; tuning is by hand, not automatic |
| 8 | Testing strategy | [docs/testing_strategy.md](docs/testing_strategy.md), `python -m pytest`, automatic on every PR | done |
| 9 | Races recorded: original video, overlay video, CSV `time,frame,wheel,speed` | `recordings/<date>_car/`, saved by every drive (not in git: large, and people are visible) | done |
| 10 | Recorded demo | 2026-12-27, white board: phone video and the car's view side by side, handed in with the recordings | done |
| 11 | Conclusions | [docs/conclusions.md](docs/conclusions.md), details in [docs/results.md](docs/results.md) | done |
| – | Smartphone app | `run_web.py` | done; the hairpin options were not yet driven from a phone |
| – | Notes from a classmate's design document | [docs/blueprint_notes.md](docs/blueprint_notes.md) | – |

## Repository layout

```
docs/        SRS, simulator review, testing strategy, benchmark, results, conclusions, blueprint notes
src/vision/  middle-line detection, overlay drawing
src/core/    frame sources, pipeline (one loop step), recorder (videos + CSV)
src/config.py  all parameters with defaults; config.toml overrides them
src/control/ lane position -> wheel/speed: planner.py (turn planner), controller.py (older rules, lost line)
src/sim/     simulator: tracks (track.py), car + FPV camera + scoring (simulator.py)
src/car/     real car: protocol.py (UDP packets), video.py (newest-frame video, OpenCV or ffmpeg), link.py (safe sender),
             profile.py (per-car calibration file chosen by the car's WiFi)
src/vision/gyro.py  camera "gyro": how far the car turned, from the background shift
cars/        one calibration file per car (commit them)
check_car.py, run_car.py, calibrate_camera.py   real car: checks, autonomous driving, camera calibration
benchmark_car.py   our measured car on the real boards in the simulator (planner vs --old-rules)
src/webapp/  phone web app: session.py (control loop: simulator / car / video), server.py (page + API)
tests/       pytest tests
data/        FPV input videos (download yourself, not committed)
recordings/  race outputs: videos + CSV (not committed)
```

## Quick start

Needs Python 3.11 or newer.

```bash
pip install -r requirements.txt
python -m pytest
```

Download the course FPV videos into `data/` (see [data/README.md](data/README.md)), then:

```bash
python run_video.py data/4.mp4            # live view: yellow middle line + Wheel/Speed
python run_video.py data/4.mp4 --lines    # also show a bird's-eye mini-map of the detected lines
python run_video.py "data/*.mp4" --no-show  # process all videos as fast as possible
```

Simulator (same pipeline, simulated car):

```bash
python run_sim.py                           # 60 s race on the "course" track, live view + top map
python run_sim.py --manual                  # drive it yourself with the keyboard (no time limit)
python run_sim.py --track random:7 --style mat
python run_sim.py --runs 20 --no-show       # benchmark: 20 random tracks, random start points
python run_sim.py --runs 6 --track snake --no-show   # 6 start points on one track (square, snake: 90 deg corners)
```

Keys (video): `Q` quit, `Space` pause, `L` toggle the mini-map.
Keys (simulator, same as the car): `+` / `-` speed limit; `M` switch AUTO / MANUAL; in manual **hold**
`W` / `S` (or ↑/↓) to drive forward / backward and `A` / `D` (or ←/→) to steer, release = stop / straight;
`R` restart at a random place, `P` pause, `L` mini-map, `H` key legend, `Q` quit
(the legend is shown on the map by default). In manual mode the
yellow line and target still show what the algorithm sees. Manual driving is only for trying the
simulator; races are always autonomous. Every run is saved to
`recordings/<date-time>_<video>/`: `overlay.mp4`, `commands.csv`
(`time,frame,wheel,speed`, one row per frame) and `summary.json` (detection rate, ms per frame,
path of the input video). The input video is not copied: it is already in `data/`.
Parameters are in `config.toml`.

## Phone web app

```bash
python run_web.py                     # with the simulator (no car needed)
python run_web.py --car               # with the real car (opens at 30 %)
python run_web.py --car --max-speed 30 --back-up   # a board with hairpins
python run_web.py --video data/4.mp4  # with a recorded video (rehearsal)
```

It prints an address like `http://192.168.1.23:5000`; open it in the phone's browser. The phone
must be on the same WiFi as the laptop (with the car: connect the phone to the car's WiFi too).
The first time, Windows asks whether Python may use the network: **allow it**, or the phone can't connect.

**Phone can't open the page?** University / office WiFi (e.g. the campus network) usually blocks
devices from talking to each other ("client isolation"), so the phone can't reach the laptop even on
the same network. Workarounds:
- Turn on the **phone's hotspot**, connect the laptop to it, run `run_web.py` again and open the
  first address it prints (e.g. `http://172.20.10.2:5000` on an iPhone hotspot).
- Or turn on the **laptop's Mobile Hotspot** (Windows Settings > Network > Mobile hotspot), connect
  the phone to it and open `http://192.168.137.1:5000`.
- With the car this problem does not exist: both the laptop and the phone join the car's own WiFi.

One page: live view with the yellow middle line, **START / STOP**, speed limit (Slow / Normal / Fast),
Wheel / Speed / time, laps (simulator), and a "new start position" button (simulator).
Every START..STOP is recorded to `recordings/` (original + overlay video, `commands.csv`, `summary.json`).

**Safety:** STOP always works. The car also stops when the phone stops talking to the laptop for 3 s
(closed page, phone asleep, WiFi lost), when the video is lost, and on any error in the control loop
(the reason is shown on the phone).

## The real car

```
  car (camera + WiFi)  -- RTSP video -->  laptop: detection + control + web app
         ^                                   |                 ^
         +---------- UDP commands -----------+                 | HTTP
                                                       phone browser (Start / Stop / view)
```

1. Turn the car on and connect the laptop to the car's WiFi network (e.g. `FPV-XXXX`).
   The laptop has no internet while connected; install everything before.
2. `python check_car.py`: network, video (resolution, frame rate, gaps), a snapshot, and safe
   "stop" commands. It also says which car this is (its WiFi name) and whether it is calibrated.

   **Each car is a bit different**, so each one has its own calibration file, `cars/<car WiFi name>.toml`,
   loaded automatically for the car you are connected to (`cars/README.md`). Calibrate a new car once:
   - `python check_car.py --steer-test`: **car lifted**, checks left/right; swap `steer_left` /
     `steer_right` in `config.toml` if reversed.
   - `python check_car.py --throttle-test --write`: **car on the track**; the throttle rises every second,
     press Enter as soon as the car moves. Sets `throttle_min` (if it is too low the car stands still and
     cannot steer: it looks like "steering does not work").
   - `python check_car.py --steer-deadzone --write`: **car lifted**; the steering command grows every
     second, press Enter when the front wheels start to turn (right, then left). Toy cars often ignore
     small steering commands; `steer_min` makes every correction start from there ("steer hard until aligned").
   - `python check_car.py --drive-test 30`: short push forward to check.
   - **Steering per side**: `run_car.py`, `M`, hold `W`+`A` then `W`+`D` and compare the circles. Many
     course cars turn weaker to one side. Left circle twice as big as the right one ->
     add `steer_strength_left = 0.5` to the car's file in `cars/` (or `steer_strength_right`).
   - `python check_car.py --latency-compare --write`: camera pointed at the laptop screen; measures the video
     delay of every way of reading the stream and saves the fastest in the car's file. Our car: a separate
     **ffmpeg** process over TCP, 225 ms (OpenCV: ~470 ms). ffmpeg comes with `pip install -r requirements.txt`
     (`imageio-ffmpeg`); if it is missing the car still drives with OpenCV and a warning.
   - `python check_car.py --view`: live camera with detection; the car does not move.
   - **Calibrate the camera** (once per car): car on a straight part of the track, `check_car.py --view`,
     press `P` 3–5 times, then `python calibrate_camera.py recordings/<date>_check/picture_*.jpg --write`
     (works later too, after reconnecting to the internet: the pictures' folder remembers the car).
     Each car's camera sits differently; without this the line is often not found.
   - Commit the new `cars/*.toml` file so your teammate has it too.
3. `python run_car.py --max-speed 40`: autonomous driving. A car with `planner = true` in its `cars/*.toml` file uses the
   turn planner; `--old-rules` drives with the older corner rules, to compare. Try 30 % first, then 40 %.
   `--back-up`: for a board with hairpins, the car backs up a little in a bend it cannot make in one go.
   **Starts stopped**; `Space` start/stop,
   `+` / `-` raise / lower the top speed by 10 % while driving (it slows down in turns in proportion),
   `Q` stop and quit. `M` = manual: **hold** `W` forward / `S` backward, `A` / `D` steer; release = stop.
   Everything is recorded to `recordings/`.

Do not run the manufacturer's phone app at the same time. Rehearse without a car:
`python check_car.py --video data/4.mp4`, `python run_car.py --video data/4.mp4`.

**Phone:** `python run_web.py --car` (see above). If the phone can't reach the laptop on the car's WiFi:
USB tethering phone-laptop, or a second WiFi adapter on the laptop.

**Safety:** the car stops on Space / Q, when the program ends or crashes, when the video freezes
for 0.5 s, and when the control loop stops sending commands for 0.5 s (watchdog). It never goes above
the speed limit. In autonomous driving it reverses only with `--back-up` in a tight bend (a few cm), and to find a lost line: it stops, backs up slowly
and straight for up to 3 s (the way it came) until the line is in view again, and stops if it still is not.

## Credits

Car connection and control packet format are based on the course starter repo
[naomital/my-car-control](https://github.com/naomital/my-car-control).
