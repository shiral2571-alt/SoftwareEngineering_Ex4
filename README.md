# The Amazing Race – Autonomous FPV RC Car

Software Engineering course, Ex4. A small RC car with a WiFi camera on its roof drives itself
around a track: **no human in the loop**. Our computer watches the camera feed, finds the lane,
and sends steering and speed commands in real time.

> Status (2026-12-23): the real car drives the race-like track autonomously, ~3-4 laps per minute, but not every run is clean.
> A new turn planner drives it cleanly in a simulator built from our car's measurements; it is not tested on the car yet
> ([docs/results.md](docs/results.md)). Tight hairpins still fail. Live checklist: [CLAUDE.md](CLAUDE.md#status--decisions).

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
  Speed (0–100 %, forward only, no reverse).
- An FPV **simulator** that looks and behaves as close as possible to the real car's video.
- Adapters for: recorded video files, the simulator, and the real car (RTSP video in, UDP commands out).
- Recording every run: original video, overlay video, and a CSV `time,frame,wheel,speed`
  at the original frame rate.
- A **simple smartphone web app** to start/stop the autonomous run, record, and watch the overlay.
- A benchmark and tuning ("training") procedure, a testing strategy, races, and a recorded demo.

**Out of scope**
- Manual driving as part of a race (no human in the loop; a manual mode may exist only for setup/debug).
- Reverse driving (except a short, straight back-up to find a lost line), obstacle avoidance, other cars on the track.
- Changing the car's hardware or firmware.
- Heavy deep-learning models that need a GPU (we start simple: classic computer vision + PD control).

## Documents

| # | Deliverable | Where |
|---|---|---|
| 1 | Problem definition and scope | this README |
| 2 | Software Requirements Spec | [docs/SRS.md](docs/SRS.md) |
| 3 | Technical review of related simulators | [docs/simulator_review.md](docs/simulator_review.md) |
| 6 | Overlay on real videos: middle line + Wheel + Speed, CSV + overlay video | `run_video.py`, results in [docs/results.md](docs/results.md) |
| 4, 5 | Simulator + control loop driving laps in it | `run_sim.py`, `src/sim/`, results in [docs/results.md](docs/results.md) |
| 8 | Testing strategy | [docs/testing_strategy.md](docs/testing_strategy.md); `python -m pytest`, CI on every PR |
| 7 | Benchmark / tuning | simulator benchmark `run_sim.py --runs N`, exact replay of car recordings; numbers in [docs/results.md](docs/results.md) |
| 9 | Race recordings: original video, overlay video, CSV `time,frame,wheel,speed` | `recordings/<date>_car/` (not committed: large videos) |
| 10 | Demo | phone overhead videos of the car runs (kept by the team) |
| 11 | Conclusions | [docs/results.md](docs/results.md#conclusions-so-far-2026-12-23) |
| – | Notes from a classmate's design document | [docs/blueprint_notes.md](docs/blueprint_notes.md) |

## Repository layout

```
docs/        SRS, simulator review, testing strategy, results + conclusions, blueprint notes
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
python run_web.py --car               # with the real car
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
  car (camera + WiFi)  -- RTSP video -->  laptop: detection + control (+ web app, next stage)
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
   turn planner; `--old-rules` drives with the older corner rules, to compare. Try 40 % first, then 50 %.
   **Starts stopped**; `Space` start/stop,
   `+` / `-` raise / lower the top speed by 10 % while driving (it slows down in turns in proportion),
   `Q` stop and quit. `M` = manual: **hold** `W` forward / `S` backward, `A` / `D` steer; release = stop.
   Reverse exists only in manual driving. Everything is recorded to `recordings/`.

Do not run the manufacturer's phone app at the same time. Rehearse without a car:
`python check_car.py --video data/4.mp4`, `python run_car.py --video data/4.mp4`.

**Phone:** `python run_web.py --car` (see above). If the phone can't reach the laptop on the car's WiFi:
USB tethering phone-laptop, or a second WiFi adapter on the laptop.

**Safety:** the car stops on Space / Q, when the program ends or crashes, when the video freezes
for 0.5 s, and when the control loop stops sending commands for 0.5 s (watchdog). It never goes above
the speed limit. In autonomous driving it reverses only to find a lost line: it stops, backs up slowly
and straight for up to 3 s (the way it came) until the line is in view again, and stops if it still is not.

## Credits

Car connection and control packet format are based on the course starter repo
[naomital/my-car-control](https://github.com/naomital/my-car-control).
