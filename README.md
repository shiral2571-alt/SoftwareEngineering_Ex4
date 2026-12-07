# The Amazing Race – Autonomous FPV RC Car

Software Engineering course, Ex4. A small RC car with a WiFi camera on its roof drives itself
around a track: **no human in the loop**. Our computer watches the camera feed, finds the lane,
and sends steering and speed commands in real time.

> Status: Stage 1 (problem, scope, SRS, simulator review). See [CLAUDE.md](CLAUDE.md#status--decisions)
> for the live progress checklist.

## The problem

Given the live FPV (first-person view) video from a mini RC car, design a **real-time control loop**
that drives the car around a track and completes **as many laps as possible in 1 minute without
leaving the lane**.

- **Pass minimum:** one full lap in under 1 minute, staying in the lane.
- **The track may change**, so nothing may be hard-coded to one track layout.
- It has to **actually work in a live demo in class**.

### What the car sees

Sample videos from the course (`data/`, not committed) are 1920×1080 at ~25 fps, 28–36 s long.
The track is a printed **road play-mat** on the floor:

- dark blue/grey asphalt, **white dashed center line**, **solid white edge lines**;
- decorations that are *not* lane markings: red/white curbs, green "grass" shapes,
  yellow road paint, crossings;
- the camera sits a few cm above the floor with a wide lens, so the horizon is at about the middle
  of the image and the upper half is room clutter (people, walls, ceiling lights);
- motion blur, lighting changes and WiFi compression artifacts.

### The loop

```
 camera frame ──► lane detection ──► controller ──► command ──► car
   (video / sim /     (lane center,     (wheel %,       (UDP packet /
    RTSP stream)       heading)          speed %)        sim / log only)
        ▲                                                     │
        └──────────────── recorder: original video, overlay video, CSV ◄─┘
```

The **vision** and **control** parts never know where frames come from or where commands go.
The same code runs on a recorded video, in the simulator, and on the real car; only the
*frame source* and the *command sink* adapters change.

## Scope

**In scope**
- Lane / middle-line detection on FPV frames, with a live overlay: middle line in **yellow**,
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
- Reverse driving, obstacle avoidance, other cars on the track.
- Changing the car's hardware or firmware.
- Heavy deep-learning models that need a GPU (we start simple: classic computer vision + PD control).

## Documents

| # | Deliverable | Where |
|---|---|---|
| 1 | Problem definition and scope | this README |
| 2 | Software Requirements Spec | [docs/SRS.md](docs/SRS.md) |
| 3 | Technical review of related simulators | [docs/simulator_review.md](docs/simulator_review.md) |
| 4–11 | Simulator, control loop, overlay, benchmark, testing strategy, races, demo, conclusions | coming in the next stages |

## Repository layout

```
docs/        SRS, simulator review, testing strategy, results
src/vision/  lane & middle-line detection, overlay drawing
src/control/ lane position -> wheel/speed controller
src/sim/     simulator
src/car/     real RC car adapter (RTSP video, UDP commands)
src/webapp/  smartphone web UI
tests/       pytest tests
data/        FPV input videos (download yourself, not committed)
recordings/  race outputs: videos + CSV (not committed)
```

## Quick start

```bash
pip install -r requirements.txt
python -m pytest
```

Download the course FPV videos into `data/` (see [data/README.md](data/README.md)).

## Credits

Car connection and control packet format are based on the course starter repo
[naomital/my-car-control](https://github.com/naomital/my-car-control).
