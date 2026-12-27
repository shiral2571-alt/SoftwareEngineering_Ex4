# Software Requirements Specification (SRS)

**Project:** The Amazing Race – Real-time Autonomous Control of an FPV RC Car
**Course:** Software Engineering, Ex4
**Version:** 1.0 (2026-12-27, submission)

---

## 1. Introduction

### 1.1 Purpose
This document defines what the system must do and how well it must do it. It is the reference for
design, testing and the final demo. Requirements have IDs (`FR-…`, `NFR-…`) so that tests and
results can point back to them.

### 1.2 Scope
The system drives a mini FPV RC car around a lane-marked floor track autonomously, using only
the car's camera video. It runs the same pipeline on three frame sources: recorded videos,
a simulator, and the live car. Students control it through a simple smartphone web app.
See the [README](../README.md#scope) for in/out of scope.

### 1.3 Definitions
| Term | Meaning |
|---|---|
| FPV | First-person view: the video from the camera on the car's roof |
| Frame source | Anything that yields frames: video file, simulator, RTSP stream from the car |
| Command sink | Anything that receives `(wheel, speed)`: the car (UDP), the simulator, or a log only |
| Wheel | Steering command in percent: 0 % = full left, 50 % = straight, 100 % = full right (e.g. 55 % = slightly right) |
| Speed | Throttle in percent: 0 % = stopped, 100 % = maximum allowed speed. Negative = reverse, used only to find a lost line (FR-13), in a bend the car cannot make in one go (FR-13a) and in manual testing |
| Road / lane | The drivable area between the two **solid edge lines**. The car may use both lanes (both sides of the dashed line) |
| Middle line | The **dashed center line**. It is the path the car follows |
| Lap | One full round of the track, back to the start line |
| Run | One autonomous session from Start to Stop |
| Overlay | The frame with the middle line (yellow) and the Wheel/Speed values drawn on it |

### 1.4 References
- Ex4 assignment: "The Amazing Race: Real-time Autonomous Control of RC cars"
- Course starter repo: [naomital/my-car-control](https://github.com/naomital/my-car-control)
- [Simulator technical review](simulator_review.md)

---

## 2. Overall description

### 2.1 Product perspective
```
 Frame source            Pipeline (core)                      Command sink
 ┌──────────────┐   ┌────────────────────────────────┐   ┌────────────────────┐
 │ video file   │   │ Lane detector → Controller     │   │ car (UDP packets)  │
 │ simulator    │──►│      │              │          │──►│ simulator          │
 │ car (RTSP)   │   │      └── Overlay ◄──┘          │   │ none (offline)     │
 └──────────────┘   │ Recorder: video, overlay, CSV  │   └────────────────────┘
                    └───────────────┬────────────────┘
                                    │ HTTP
                           Smartphone web app
```
The core never imports the car, simulator or web code directly; it uses only the
frame-source and command-sink interfaces.

### 2.2 Users
| User | Needs |
|---|---|
| Student / operator (not necessarily CS) | Connect to the car, press Start, watch, press Stop, get the recording. Minimal setup |
| Developer (us) | Run on videos and in the simulator, tune parameters, run tests and benchmarks |
| Course staff | Watch the live demo, check laps, read the CSV and recordings |

### 2.3 Operating environment
- A laptop (Windows/macOS/Linux) with Python 3 and WiFi, connected to the car's WiFi network.
- The car's camera streams video over RTSP (`rtsp://172.16.11.1/live/ch00_1`) and accepts
  16-byte UDP drive packets on `172.16.11.1:23458` (byte 9 steering, byte 10 throttle,
  `0x80` = center/stop, byte 14 = XOR checksum of bytes 9, 10, 11).
- A smartphone browser on the same network as the laptop.
- The track, indoors under changing light, is one of two kinds:
  (a) a printed road mat: dark surface, white lane lines, colorful non-lane decorations;
  (b) a hand-drawn track: white board/paper with black marker lines, on a grey floor.

### 2.4 Constraints
- C-1: No human in the loop during a race.
- C-2: Must run in real time on an ordinary student laptop (no GPU assumed).
- C-3: Python + OpenCV (team decision); the web app uses a lightweight Python web server.
- C-4: Large media files are not stored in git.
- C-5: The track layout may change; no hard-coded track geometry.

### 2.5 Assumptions and dependencies
- A-1: Sample FPV videos are 1920×1080 (mat) and 848×478 (drawn board), all at ~25 fps.
  The live RTSP stream's resolution and frame rate may differ again; to be measured when we get the car.
- A-2: The car's packet format and steering/throttle ranges match the starter repo;
  to be verified and calibrated on our car.
- A-3: The laptop can keep a stable WiFi link to the car within the track area.
- A-4: The road is marked by thin lines that contrast with the surface: solid edge lines and a
  dashed center line. Lines may be **white on dark** (mat) or **black on white** (drawn board);
  hand-drawn lines may be uneven in width and shape.

---

## 3. Functional requirements

### 3.1 Frame sources and command sinks
| ID | Requirement |
|---|---|
| FR-1 | The system shall read frames from a recorded video file, at the file's own frame rate. |
| FR-2 | The system shall read frames from the simulator. |
| FR-3 | The system shall read frames from the car's live RTSP stream, always using the newest frame (drop stale frames). |
| FR-4 | The system shall send `(wheel, speed)` to the car as UDP packets, converting percent to the car's byte values and computing the checksum. |
| FR-5 | The system shall send `(wheel, speed)` to the simulator. |
| FR-6 | The system shall support running with no sink (offline analysis of a video). |

### 3.2 Lane detection
| ID | Requirement |
|---|---|
| FR-7 | For each frame, the system shall detect the **dashed center line** in the lower part of the image (the road area) and estimate it as one continuous path across the gaps between dashes. This is the middle line the car follows. |
| FR-8 | Lane detection shall ignore non-lane features as much as possible: mat decorations (curbs, grass, yellow paint), the edge of a drawn board against the floor, and the background above the horizon. |
| FR-8a | Lane detection shall work on both track kinds (white-on-dark and black-on-white lines) without code changes, either by detecting the line polarity automatically or by a one-word config setting (`mat` / `board` / `auto`). |
| FR-8b | Lane detection shall work at any input resolution (it processes a resized working copy of each frame). |
| FR-9 | The detector shall output a confidence value, and report "lane lost" when no reliable lane is found. |
| FR-10 | When the dashed line is not reliably visible (gap, blur, sharp turn), the detector shall estimate it from the solid edge lines: midway between both edges, or from one edge and the expected road half-width. It may also use the previous frames' estimate. |

### 3.3 Control
| ID | Requirement |
|---|---|
| FR-10a | The system shall need no knowledge of the track layout, start point or driving direction: the car is placed anywhere on the track facing along the road, the user presses Start, and it follows the dashed line ahead of it. |
| FR-11 | The controller shall compute Wheel (0–100 %) from the middle line's offset from the image center and its heading. |
| FR-12 | The controller shall compute Speed (0–100 %, forward only) so that the car is slower in sharp turns and faster on straights. |
| FR-13 | When the line is lost, the controller shall stop briefly, then back up slowly and straight (the way the car came) until the line is in view again. If the line is still lost after a configurable time, it shall stop the car. Reversing is allowed in autonomous driving only for this recovery and FR-13a. (Alternative, configurable: drive slowly in a circle toward the last side.) |
| FR-13a | When switched on (`--back-up`, for boards with hairpins) and no forward steering plan stays on the road, the controller shall stop, back up a few centimetres and plan again; at most 3 times in a row without progress. Off by default. |
| FR-14 | Controller gains, speed limits and detection thresholds shall be configurable in one config file, without code changes. |

### 3.4 Overlay and recording
| ID | Requirement |
|---|---|
| FR-15 | The system shall draw the estimated middle line in **yellow** on the frame. |
| FR-16 | The overlay shall show the current Wheel and Speed values in percent (e.g. "Wheel 55 %", "Speed 40 %"), and the lap timer when running a race. |
| FR-17 | For every run the system shall save the overlay video and a CSV file. For a live source (car, simulator) it shall also save the original video; for a recorded input video it shall only reference the existing file (no duplicate copy). |
| FR-18 | The CSV shall have exactly the columns `time,frame,wheel,speed`, one row per **original** video frame, at the original frame rate. |
| FR-19 | Recordings shall be stored under `recordings/<date-time>_<source>/` with consistent file names. |

### 3.5 Web app (smartphone)
| ID | Requirement |
|---|---|
| FR-20 | The web app shall open in a phone browser with no installation. |
| FR-21 | The web app shall have Start and Stop buttons for the autonomous run. Stop shall always stop the car immediately. |
| FR-22 | The web app shall show the live overlay video and the current Wheel/Speed. |
| FR-23 | The web app shall let the user choose the speed limit (e.g. slow / normal / fast) before a run. Speed limit and `--back-up` can also be given when the app is started. |
| FR-24 | The web app shall show the status: connected / running / lane lost / stopped. |
| FR-24a | If the phone stops communicating with the laptop for a configurable time (default 3 s) while driving, the car shall stop. |

### 3.6 Simulator
| ID | Requirement |
|---|---|
| FR-25 | The simulator shall render FPV frames from a camera position and angle similar to the real car (low, wide lens, horizon near mid-image). |
| FR-26 | The simulator shall move the car using a simple vehicle model (steering angle + speed), with a steering range and top speed calibrated to the real car. |
| FR-27 | The simulator shall support more than one track layout and both track looks (printed mat, hand-drawn board), and report lap times and lane departures. |
| FR-27a | The simulator shall be able to generate new random hand-drawn-style tracks (closed loop, black lines on white), for testing on layouts the controller has never seen. |
| FR-28 | The simulator shall optionally add realism effects: motion blur, noise, brightness changes, latency. |

### 3.7 Benchmark and tuning
| ID | Requirement |
|---|---|
| FR-29 | The system shall compute benchmark metrics for a run (see §4.4). |
| FR-30 | The system shall support automatic tuning of controller parameters in the simulator, ranking parameter sets by the benchmark score. |

---

## 4. Non-functional requirements

### 4.1 Performance
| ID | Requirement |
|---|---|
| NFR-1 | Processing (detection + control + overlay) shall take ≤ 40 ms per frame on a typical laptop, so it keeps up with 25 fps. |
| NFR-2 | End-to-end latency from frame capture to command sent shall be ≤ 100 ms on the live car (to be measured). |
| NFR-3 | Commands shall be sent to the car at least 20 times per second. |

### 4.2 Safety and reliability
| ID | Requirement |
|---|---|
| NFR-4 | On Stop, quit, crash, or loss of video for > 0.5 s, the system shall send a stop command (speed 0 %, wheel 50 %). |
| NFR-5 | Speed shall never exceed the configured limit. |
| NFR-6 | A run shall not crash on a corrupted or missing frame; it shall skip the frame and continue. |

### 4.3 Usability (KISS)
| ID | Requirement |
|---|---|
| NFR-7 | A non-CS student shall be able to set up and start a run in ≤ 3 commands, following the README. |
| NFR-8 | The web app shall have at most one screen with a few large buttons, usable on a phone. |

### 4.4 Measurable success (benchmark)
| ID | Metric | Target |
|---|---|---|
| NFR-9 | Laps completed in 1 minute on the course track, without leaving the lane | ≥ 1 (pass); maximize |
| NFR-10 | Fraction of frames with the car between the two solid edge lines (simulator / race) | 100 % in a valid race |
| NFR-11 | Mean absolute offset from the dashed middle line (normalized by road width) | as low as possible; reported per run |
| NFR-12 | Detection rate on the real sample videos (frames with confident lane), reported separately for mat and drawn-board videos | ≥ 90 % on each |
| NFR-13 | Processing FPS and latency | reported per run |

### 4.5 Maintainability and portability
| ID | Requirement |
|---|---|
| NFR-14 | Vision, control, simulator, car and web code shall be separate modules connected by small interfaces. |
| NFR-15 | Core logic (detection, control, packet building, CSV writing) shall have automated tests (pytest). |
| NFR-16 | The code shall run on Windows and macOS (both teammates' machines). |

---

## 5. External interfaces

### 5.1 Car
- **Video in:** RTSP H.264 stream, read with OpenCV.
- **Commands out:** UDP, 16 bytes per packet. Mapping (to be calibrated):
  Wheel 0–100 % → steering byte `0x40`–`0xC0` (50 % = `0x80`);
  Speed 0–100 % → throttle byte `0x80` (stop) up to a configured maximum.

### 5.2 Recording files
- `overlay.mp4`, `commands.csv`, `summary.json` per run, plus `original.mp4` for live sources.
- `commands.csv` example:
  ```
  time,frame,wheel,speed
  0.000,0,50.0,0.0
  0.040,1,52.5,35.0
  ```
  `time` in seconds from the start of the video, `frame` = original frame index.

### 5.3 Web app
- HTTP server on the laptop; the phone opens `http://<laptop-ip>:<port>`.
- Endpoints (draft): `GET /` page, `GET /video` live overlay stream, `POST /start`, `POST /stop`,
  `GET /status`.

---

## 6. Acceptance criteria

| Gate | Criteria | Requirements |
|---|---|---|
| Car gate 1 | Real sample video plays with yellow middle line and Wheel/Speed overlay, in real time; CSV + overlay video saved | FR-1, FR-7–FR-11, FR-15–FR-18, NFR-1 |
| Car gate 2 | Simulator looks like the real video; controller completes laps in it | FR-2, FR-5, FR-25–FR-27 |
| Pass | Live car completes 1 lap in < 1 minute in the lane, autonomously, started from the phone | FR-3, FR-4, FR-21, NFR-9 |
| Race | Maximize laps in 1 minute; all runs recorded | NFR-9, FR-17–FR-19 |

## 7. Open questions
- ~~Real RTSP resolution/frame rate and latency (A-1).~~ **Resolved:** 25 frames/s (the stream says 30), video delay 225 ms with ffmpeg,
  0.28 s from a command until the camera shows its effect.
- ~~Exact steering range and throttle-to-speed relation of our car (A-2).~~ **Resolved:** measured from above, in `cars/WL_FPV_CAR_64898598.toml`.
- ~~Race-day track: printed mat or hand-drawn board, and which layout?~~ **Resolved:** the final is on the hand-drawn board with hairpins.
- ~~One lane or the whole road?~~ **Resolved:** the car may drive anywhere between the two solid
  edge lines; the algorithm follows the dashed center line.
- How laps are counted during the race (by staff, or should we detect the start line?).
