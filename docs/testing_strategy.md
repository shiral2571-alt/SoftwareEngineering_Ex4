# Testing Strategy

**Project:** The Amazing Race – Real-time Autonomous Control of an FPV RC Car (Ex4, assignment item 8)
**Related:** [SRS](SRS.md) (requirement IDs), [results](results.md) (measured numbers)

## 1. Goal

The assignment is "need-to-work": the car must really complete laps in a live demo. Testing must
therefore show three things, in this order:

1. **The code is correct**: each part does what the SRS says, on inputs where we know the right answer.
2. **The system drives**: detection + control complete laps in conditions close to the race.
3. **It works on the real car**, on the real track, and it is safe while we find out.

Most bugs should be caught by (1) and (2), on a laptop and in seconds, without the car: car time is
scarce (shared cars, batteries, track availability) and mistakes on the car can break things.

## 2. Test levels

```
              ▲ few, slow, manual          5. Race rehearsal (real car, real track, 1-minute runs)
              │                            4. Real-car tests (check_car.py, staged speed)
              │                            3. Real FPV videos (run_video.py on data/4..11)
              │                            2. Simulator tests (random tracks, stress, recovery)
              ▼ many, fast, automatic      1. Unit + integration tests (pytest, synthetic data)
```

### Level 1: unit and integration tests (automatic)

Run: `python -m pytest` (about 25 s, 174 tests). No car, no video files, no network needed: test inputs
are generated (`tests/synthetic.py` draws FPV road frames with the same camera model as the
detector; the car is replaced by a local UDP listener; video files are written on the fly).

| File | Tests | What is checked | SRS |
|---|---|---|---|
| `test_lane_detector.py` | 16 | finds the dashed line on board and mat, shifted, curved, with long dashes (white board); **does not follow a solid line** next to the car; same result at any resolution; edge fallback; hold → lost; image/floor paths agree | FR-7..FR-10, FR-8a, FR-8b |
| `test_controller.py` | 33 | straight line → wheel 50 %; right/left symmetric; slower in turns; output always in range; lost line → back up straight → stop; speed limit = real top speed; steering dead zone; corner look-ahead and **geometric turn-in** (waits while the line is off to the other side); sharp-turn and **in-the-bend** full lock; committed turn holds through a lost line and ends when the line is straight / after the angle turned; hairpin entry; **planned hairpin**: off by default, latches only after a vote, approaches on the outside, turns in without a line, released only by real dashes | FR-11..FR-13, NFR-5 |
| `test_planner.py` | 35 | turn planner on a small car model: a solid line ahead of the memory continues it out of a hairpin; lowest speed in a turn (`--turn-min`) never above the limit; straight → wheel 50 %; turns in before a corner and slows down; **tight corners inside the road**, both sides; corner remembered when the camera sees 1 frame in 10; frozen (hold) line, solid-line guess and a single wrong frame do not steer; solid lines correct the memory; prediction = speed × delay; a stopped car does not move in the memory; no line → backs up; switched on by the car's file; faster than the camera | FR-11..FR-13, NFR-1 |
| `test_overlay.py` | 6 | yellow line drawn on the middle line; Wheel/Speed HUD changes with the command; black / white / tiny / noise frames do not crash | FR-15, FR-16, NFR-6 |
| `test_recorder.py` | 2 | CSV columns exactly `time,frame,wheel,speed`, one row per frame; videos written; no copy of a recorded input | FR-17, FR-18 |
| `test_config.py` | 3 | defaults, TOML overrides, typos rejected | FR-14 |
| `test_sim.py` | 17 | tracks are drivable loops that never overlap; render size and horizon; steering direction; leaving the road is detected; laps in either direction; **the full pipeline drives a lap**; live view composes | FR-25..FR-27a |
| `test_manual.py` | 7 | hold W = forward at the limit, hold S = reverse (capped), release = stop; steering held/returns; key names; fallback key hold; override keeps the algorithm running; simulated reverse | (testing tool) |
| `test_car.py` | 18 | packet bytes and XOR checksum match the starter repo; percent → byte mapping and calibration; never reverse in autonomous, reverse only with manual permission (protocol and link); disarmed = stop only; 25 Hz heartbeat; watchdog stop; speed limit; stop burst on close; newest-frame video; bad URL fails fast; **video file → pipeline → UDP to a fake car** | FR-3, FR-4, NFR-3..NFR-5 |
| `test_webapp.py` | 13 | page has START/STOP/limits; speed and back-up options reach the controller; car videos saved at the real frame rate; start drives, stop stops; each run recorded; speed limit; **phone disconnect stops the car**; **an error in the loop stops the car** and is shown; MJPEG frames; laps from Start | FR-20..FR-24a, NFR-4 |
| `test_calibrate.py` | 6 | recovers known cameras (horizon, focal, road width) from synthetic pictures; wrong model distorts floor sizes; car camera applied only when asked | per-car calibration |
| `test_profile.py` | 8 | car WiFi name parsing; per-car file write/update/load; uncalibrated car keeps defaults; two cars do not mix; car choice order (--car, pictures folder, WiFi); university WiFi is not a car; typo in a car file is an error | per-car calibration |
| `test_gyro.py` | 4 | camera gyro: yaw from the background shift (sign, size), reset; committed turn ends after `corner_max_turn` degrees, not after a fixed time | FR-11 |
| `test_video_options.py` | 5 | low-delay OpenCV options; ffmpeg command (scale, passthrough, live vs. file flags); pipe reader assembles frames from partial reads; ffmpeg reads a file; **missing ffmpeg falls back to OpenCV** instead of failing | FR-3, NFR-2 |
| `test_smoke.py` | 1 | dependencies import | – |

Rules for writing tests:
- Every new module or bug fix comes with a test. A bug found on the car or in a video becomes a test
  with a synthetic input that reproduces it (example: "follows a solid edge line" →
  `test_does_not_follow_a_solid_line`).
- Tests that wait on threads/timers use generous margins and are run 5× before merging (see the car
  link tests) to make sure they are not flaky.
- Tests never need the car, the sample videos or the internet.

### Level 2: simulator tests

The simulator knows the true track, so it measures what the race measures: laps in 60 s, lap times,
distance from the middle line, frames off the road. It uses the same camera model, so the detector
runs on simulated images exactly as on real ones.

| Test | Command | Pass criterion |
|---|---|---|
| Benchmark | `python run_sim.py --runs 20 --no-show` | ≥ 1 lap in 60 s **and** 0 frames off the road, on **every** random track and random start/direction (FR-10a, FR-27a, NFR-9, NFR-10) |
| Track style | `... --style mat` | same, on the mat look |
| Stress | `--config` with higher `max_speed`, `latency_frames` | find the limit; never ship a speed setting that fails here |
| Recovery | start facing 90°–180° away from the road | finds the line (search) and continues (FR-13) |
| Named track | `python run_sim.py --track course` | like the course's demo board |

The benchmark is re-run after **every change to detection, control or their parameters**, and the
numbers are written to [results.md](results.md). A change that lowers the pass rate is not merged.

### Level 3: real FPV videos

`python run_video.py data/4.mp4 ... data/11.mp4 --no-show` on the course's recordings (board 4–8,
mat 9–11). It reports, per video: processing time (NFR-1, NFR-13) and how often a line was found
(NFR-12). "Found" is not "correct", so in addition we **check by eye**: one frame every 3 s with the
bird's-eye mini-map (`--lines`), counting frames where the yellow line is on the dashed line.

Planned improvement: a small hand-labelled set (≈ 60 frames: middle line position at a fixed
distance) so correctness is measured automatically instead of by eye.

### Level 4: real car (staged, safety first)

Each step only after the previous one passed. Everything is recorded in `recordings/`.

| Step | Command | Check |
|---|---|---|
| 1 Connection | `python check_car.py` | network, video ≥ 15 fps, gaps < 0.3 s, snapshot, stop packets |
| 2 Camera on track | `python check_car.py --view`, `P` on a straight part, `python calibrate_camera.py ... --write` | road width ≈ 3 h; then the yellow line sits on the dashed line |
| 3 Steering | `python check_car.py --steer-test` (car lifted) | left = left, right = right |
| 4 Throttle | `python check_car.py --throttle-test --write`, then `--drive-test 30` | throttle_min = where the car starts to move on the track; moves forward, not backward |
| 5 Latency | `python check_car.py --latency-compare --write` (camera at the screen) | every way of reading the video measured; the fastest saved in the car's file (our car: ffmpeg over TCP, 225 ms) |
| 6 Manual laps | `python run_car.py --max-speed 30`, `M` | recordings for calibration |
| 7 Autonomous | `python run_car.py --max-speed 20`, then 30, 40 … | ≥ 1 lap without leaving the road before raising the speed |

### Level 5: race rehearsal

On the race track (or a copy), with the phone web app (`python run_web.py --car`), 1-minute runs
from different start points and both directions. Pass: ≥ 1 lap in < 60 s in the lane (minimum to
pass); then maximize laps. Each run: original video, overlay video and CSV are saved (assignment
item 9).

## 3. Safety testing

Safety behaviour is tested automatically (level 1) **before** it is trusted on the car:

| Situation | Expected | Test |
|---|---|---|
| Program starts | car stopped until Start/Space | `test_disarmed_link_only_sends_stop` |
| Stop / Q / program exit | stop packets sent at once, several times | `test_disarm_stops_immediately`, `test_armed_link_...` (last packet = stop) |
| Control loop hangs | watchdog sends stop after 0.5 s | `test_watchdog_stops_the_car_when_commands_stop` |
| Error inside the loop | car stops, error shown on the phone | `test_error_in_the_loop_stops_the_car_and_is_shown` |
| Phone disconnects | car stops after 3 s | `test_phone_disconnect_stops_the_car` |
| ffmpeg missing on the race laptop | video still works (OpenCV, more delay), warning printed | `test_missing_ffmpeg_falls_back_to_opencv_instead_of_failing` |
| Video freezes | car stops after 0.5 s | CarBackend / run_car (manual check on the car: cover the camera / walk out of WiFi range) |
| Speed | never above the limit; reverse only for the lost-line recovery, `--back-up` in a tight bend, or manual | `test_speed_limit`, `test_never_reverse`, `test_normal_driving_never_asks_to_reverse`, `test_link_reverses_only_in_manual`, `test_sim_backend_reverses_only_when_allowed` |
| Line lost | stop, back up straight up to 3 s, then stop | `test_lost_line_backs_up_straight_then_stops` |

On the car: first runs at low speed limit, someone's hand next to Space / STOP, open floor.

## 4. Requirements traceability

| SRS | How it is verified |
|---|---|
| FR-1, FR-6 | `run_video.py` on all sample videos; `test_video_source_*` |
| FR-2, FR-5 | `test_pipeline_drives_a_lap_on_the_oval`, simulator benchmark |
| FR-3 | `test_video_source_gives_newest_frames`; check_car step 1 on the car |
| FR-4, NFR-3 | `test_car.py` (packets, heartbeat, fake car) |
| FR-7 .. FR-10a | `test_lane_detector.py`; videos by eye; simulator benchmark (random starts) |
| FR-11 .. FR-13 | `test_controller.py`, `test_planner.py`; simulator benchmark and recovery test |
| FR-13a | back-up tests in `test_planner.py`; drives on the hairpin board filmed from above |
| FR-14 | `test_config.py` |
| FR-15, FR-16 | `test_overlay.py`; overlay videos |
| FR-17 .. FR-19 | `test_recorder.py`, `test_each_run_is_recorded` |
| FR-20 .. FR-24a | `test_webapp.py`; manual check on a phone (checklist below) |
| FR-25 .. FR-28 | `test_sim.py`; side-by-side simulated vs. real frame |
| FR-29, NFR-9..NFR-11 | simulator benchmark summary (laps, off-road frames, mean offset) |
| FR-30 | **not yet**: automatic tuning (planned, stage 5) |
| NFR-1, NFR-13 | `avg_process_ms` in every `summary.json` (4–9 ms measured) |
| NFR-2 | video delay measured on the car (`check_car.py --latency-compare`): 225 ms with ffmpeg, ~470 ms with OpenCV; loop 7–8 ms per frame |
| NFR-4, NFR-5 | safety table above |
| NFR-6 | `test_odd_frames_do_not_crash` |
| NFR-7, NFR-8 | README quick start; phone checklist |
| NFR-12 | `run_video.py` + by-eye check (labelled set planned) |
| NFR-14, NFR-15 | code layout; this test suite |
| NFR-16 | Windows tested; **macOS not yet** (CI runs Linux) |

**Phone checklist** (manual, on a real phone): page opens; START/STOP react within ~0.3 s; speed buttons
highlight the active limit; live view runs; closing the page stops the car within 3 s; "no connection"
banner when the laptop is gone.

## 5. When tests run

| When | What |
|---|---|
| While coding | `python -m pytest` (seconds) |
| Before opening a PR | `python -m pytest` must pass (CLAUDE.md rule) |
| On every push / PR (automatic) | GitHub Actions runs `pytest` on Linux (`.github/workflows/tests.yml`) |
| After changing detection / control / parameters | simulator benchmark + videos; update `results.md` |
| After calibrating the car (latency, speed) | update simulator settings, re-run the benchmark |
| Before a demo / race | real-car steps 1–2 and a rehearsal run with the phone |

## 6. Exit criteria

- **Car gate 1** (overlay on video): real-time on all sample videos; yellow line correct on the board
  frames checked by eye. ✅
- **Car gate 2** (simulator): benchmark 20/20 at the race speed setting. ✅ at 60 %
- **Pass**: on the real track, ≥ 1 autonomous lap in < 60 s without leaving the lane, 3 runs in a row.
- **Race**: the speed limit is the highest one that still passes 3 runs in a row on the real track.

## 7. Known gaps and risks

| Gap / risk | Mitigation |
|---|---|
| Detection correctness on real videos is checked by eye only | hand-labelled frame set (planned) |
| `run_sim.py` uses a generic car | `benchmark_car.py`: car, delay and boards measured from overhead videos; `--wrong` = every measurement 10-25 % wrong |
| Few repeated drives per setting (often 1-3) | the results say how many; a rehearsal on the race board before the race |
| The hairpin options were not yet driven from the phone | `test_run_web_passes_speed_and_back_up_to_the_session`; rehearse with the phone before the race |
| Each car differs (camera, motor, steering per side) | one calibration file per car in `cars/`, picked by its WiFi |
| Mat detection weaker than board | race is expected on the board; keep mat in the benchmark |
| Car WiFi accepts one client; campus WiFi isolates devices | USB tethering / second adapter / hotspot (README) |
| High speed + latency fails in the simulator | race speed chosen from the real-car tests, not higher |
| One car run is not proof (2026-12-23: limit 30 % went off the board once after a false "hairpin", 50 % drove well) | repeat runs on the race track before choosing the race speed; judge from several runs, not one |
| Hairpins work only with `--back-up` and not at every try | 30 % for a clean lap, 36 % for more laps; see [conclusions](conclusions.md) |
| macOS not tested | CI on Linux; partner runs the suite on her machine |
