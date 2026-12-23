# CLAUDE.md

Guidance for Claude Code when working in this repository.

## Project

**Ex4 – "The Amazing Race": Real-time Autonomous Control of RC cars** (Software Engineering course).

Build an end-to-end system that drives a mini FPV RC car **autonomously** (no human in the loop):
camera frame → detect lane center → compute steering (wheel) + speed → send command, in real time.

- **Race goal:** as many laps as possible in 1 minute without leaving the lane.
- **Pass minimum:** one full lap in under 1 minute, staying in the lane.
- **The track may change** – never hard-code a specific track layout.
- This is a "need-to-work" assignment: everything must run in a **live demo in class**.

### Gate to receive a physical car (top priority)
1. Given an FPV video, in real time: draw the lane **middle line** (yellow) and overlay the
   control output – **wheel** (e.g. 55% = slightly right of straight) and **speed**.
2. Find or build an **FPV car simulator** that is as close as possible to the real video and
   car dynamics, and demonstrate the controller driving in it.

## Assignment deliverables (To Do)
1. Repo + README: problem definition and scope.
2. SRS document (Software Requirements Spec).
3. Short technical review of related simulators.
4. Choose/build the simulator closest to the real car.
5. Control-loop framework that drives the car in the simulator.
6. Overlay on real RC videos: lane center + Wheel + Speed (no reverse).
7. Training mechanism & benchmark (simulation and real videos).
8. Testing strategy.
9. Record every race: original video, overlay video, and a CSV of
   `time, frame, wheel, speed` **at the original video frame rate**.
10. Well-recorded in-class demo.
11. Short conclusion of the framework's results.

## Principles
- **KISS & fun** – usable by a non-CS student. The user-facing control must be a
  **simple web app that works on a smartphone**.
- Keep **vision** and **control** decoupled from the frame source and the command sink, so
  the same pipeline runs on: a recorded video, the simulator, and the real car.
- Prefer simple, explainable methods first (color/edge lane detection + P/PID on the lane-center
  offset) before ML. Speed should depend on steering (slow in turns, fast on straights).
- Real-time matters: measure per-frame latency/FPS; don't add heavy processing without need.

## Layout (created; adjust as decisions are made)
```
docs/        SRS, simulator review, testing strategy, results + conclusions, blueprint_notes.md
src/vision/  middle-line detection (lane_detector.py), overlay drawing (overlay.py), camera gyro (gyro.py)
src/core/    sources.py (frame sources), pipeline.py (one loop step), recorder.py (videos + CSV)
src/config.py  all parameters + defaults; config.toml (repo root) overrides them
run_video.py   stage 2 entry point: run the pipeline on recorded videos
calibrate_camera.py  per-car camera model (horizon, focal) from straight-road pictures -> cars/<wifi>.toml
cars/        one calibration file per car, named by its WiFi (src/car/profile.py); commit them
check_car.py   real car: connection check (network, video, snapshot, steer/drive/latency tests)
run_car.py     real car: autonomous driving, starts stopped (Space), records everything
run_web.py     phone web app: --car / --video FILE / (default) simulator; prints the phone URL
run_sim.py     stage 4 entry point: drive in the simulator (--runs N = benchmark on random tracks,
               --manual / M key = keyboard driving via src/control/manual.py; testing only, never in a race)
src/control/ offset -> wheel/speed controller
src/sim/     simulator adapter
src/car/     real car: protocol.py (percent -> UDP bytes), video.py (newest-frame video: OpenCV or ffmpeg pipe), link.py (heartbeat, arm, watchdog)
src/webapp/  session.py (control loop thread + Sim/Car/Video backends), server.py (Flask page, MJPEG, API)
tests/
recordings/  race outputs (videos + CSV) – large files not committed
data/        FPV input videos – not committed (use .gitignore / Git LFS)
```

## Conventions
- Language: Python (OpenCV for vision) unless the team decides otherwise – update this file if so.
- Never commit large videos (GitHub rejects files >100MB); keep them out of git.
- CSV output columns exactly: `time,frame,wheel,speed`, one row per original video frame.
- Recordings: overlay video + CSV always; the raw/original video is saved **only for live sources**
  (car, simulator). A recorded input video is never copied (it already exists in `data/`).
- The team works from **more than one computer**: pull before starting, commit small, push often.
- Team communication is in Hebrew; code, comments and docs in English.

## Setup & commands
```
pip install -r requirements.txt
python -m pytest          # run from the repo root
python run_video.py data/4.mp4   # live overlay; --no-show for batch, --lines for debug
python run_sim.py                # simulator live view; --runs 20 --no-show = benchmark (slow: ~20 s per run)
```
- Input videos: download from the course Drive folder into `data/` (git-ignored, see `data/README.md`).
- Real car defaults (from the course starter repo naomital/my-car-control): video
  `rtsp://172.16.11.1/live/ch00_1`, control = 16-byte UDP packet to `172.16.11.1:23458`
  (byte 9 steering, byte 10 throttle, 0x80 = center/stop; byte 14 = XOR of bytes 9,10,11).

## Team sync (two teammates, each with their own Claude Code)
This file is the shared memory between both machines – keep it current, keep it short.
- At the start of a session: `git pull`, then read **Status & decisions** below.
- When a decision is made or a stage is finished, update **Status & decisions** in the same commit.
- Put durable project knowledge here, not in per-machine Claude memory.
- Avoid both teammates editing the same file at the same time.

### Git workflow: branch + Pull Request (no direct pushes to `main`)
1. `git checkout main && git pull`, then create a branch per task/stage:
   `stageN-<topic>` (e.g. `stage1-docs`, `stage2-vision-overlay`) or `fix/<topic>`, `docs/<topic>`.
2. Small, focused commits on that branch; push it (`git push -u origin <branch>`).
3. Open a PR into `main` with a short description: what changed, how it was tested.
4. The **other teammate reviews and approves** before merging (code review is part of the course).
5. After merge: delete the branch, `git checkout main && git pull`.
- Update **Status & decisions** in the same PR that completes a stage or makes a decision.
- Before opening a PR: `python -m pytest` passes; no videos or large files in the diff.
- GitHub Actions runs pytest on every PR (`.github/workflows/tests.yml`). Test levels, safety tests
  and the requirement-to-test map are in `docs/testing_strategy.md`; keep it updated with new tests.
- Tests must not need the car, the sample videos or the internet (use `tests/synthetic.py`, fake UDP car).

## Working at the track (rule, 2026-12-22)
When a teammate is at the track with the car, track time is the scarce resource: **do not run simulator
benchmarks** (minutes each, and they slow the laptop that drives the car). Do quick, targeted fixes checked by
replaying the recording (seconds) + `python -m pytest`, let the car test them, and leave sim benchmarks for
after the session. Say clearly what was not simulated.

## NEXT (handoff for whoever continues - read first)
**Deadline: submit + race on Sunday 2026-12-27 with this code.** Car drive 2026-12-23 on the new, easier pink
track (no hairpins; likely ~the race track): drives it well at limit 50 % (~3.6 laps/min by camera gyro, run
`recordings/20261223-151018_car`), ignores the faint pencil lines. Priority now = make this reliable and submit
(merge PRs #18 -> #19 into main, README/results/conclusions, recordings + CSV, demo video), not hairpins.
**Not reliable yet (all easy-track drives of 2026-12-23, details in docs/results.md):** 5 drive segments: 50 % clean
60 s; 50 % off the board after ~1 lap (12 s); 40 % ~2 laps, then off the board (38 s); 30 % off the board twice (~0.6 lap).
Both 30 % failures = the old hairpin rule fired on a phantom bend in EDGES mode ("HAIRPIN LEFT 100/110 deg") and
committed full lock left. It committed only those two times on this track, both wrong. **Open proposal, waiting for the
team's OK: `[control] hairpin_deg = 0` for the race track** (replay: both false turns gone). The 50 % failure = SHARP LEFT
committed on a frozen HOLD line (the 4 "sharp" frames included old data): candidate = do not count HOLD frames.
The hairpin notes below stay for later.
Active branch: `fix/video-latency` (PR #19, on top of PR #18 `fix/turn-by-angle`; PR #17 = not recommended).
Car drives 2026-12-22 (limit 30 %, ffmpeg video 225 ms): 90 deg corners and S-bends mostly OK; **the pink-board
hairpins fail**. Diagnosis from recordings `20261222-210038_car`, `20261222-215650_car` + overhead videos:
1. The camera sees the hairpin 2-3 s ahead (line bends 60-90 deg at 7-9 h), but corner detection flickers
   (one frame yes, next no: the bend is beyond corner_preview 6 h, then the line start already points into it),
   so nothing plans the turn; the car arrives in the middle of the road.
2. Turn-in is late: ~1 s at wheel 70-80 % inside the bend before full lock.
3. Full lock is released after ~100 deg on the gyro (~130 deg real; gyro reads ~75 %) because the line ahead
   "looks straight" (often the EDGES fallback) -> wheel 65 % -> the car runs out wide and misses the dashes.
4. The car's full-lock circle (~10 cm radius) is about the hairpin's centre-line radius: no margin unless it
   enters from the OUTSIDE at the right point (user, by hand: needs a planned, wide entry).
Tried and reverted (sim): exit only when the line is within 15 deg (course/square 0/6); bends measured from the
car's heading (steered the wrong way); wide aim from the current corner detector (rarely active).
**Built 2026-12-23 (`[control] plan_hairpins`, OFF by default; `run_car.py --hairpins`):** driven once (30 %, hard track): held full lock
too long on 90 deg corners; fixed after that drive (min turn 15, cancel rule), **the fixed version is not driven yet**. It is a latched hairpin manoeuvre (matches the friend's blueprint, docs/blueprint_notes.md):
detect a big bend early (look up to ~10 h, vote over several frames so it does not flicker) -> latch
{side, distance} and count the distance down with speed x time -> APPROACH on the outside (~0.3 road width,
only if the outer border is visible) -> turn-in at full lock at the bend start -> HOLD full lock (also when the
line is lost) until the gyro (scaled /0.75) says ~180 deg or >= 2 real dashes confirm a straight exit -> follow.
Test it by replaying the two drives above, then on the car. Also measure L/R full-lock circle on the mat.

## Status & decisions
- [x] Stage 0 – repo skeleton, `.gitignore`, `requirements.txt`, smoke test.
- [x] Stage 1 – README (problem & scope), `docs/SRS.md`, `docs/simulator_review.md`.
- [x] Stage 2 – middle line + Wheel/Speed overlay on recorded FPV video, CSV + overlay video output
  (`run_video.py`; numbers and known weaknesses in `docs/results.md`; mat detection is weaker than board).
- [x] Stage 3 – controller: pure pursuit + corner rules (look-ahead, geometric turn-in, sharp/in-bend full lock,
  committed turn released by gyro angle), speed depends on steering; lost line -> back up.
- [x] Stage 4 – simulator (`src/sim/`, `run_sim.py`): same camera model as the detector, bicycle-model car,
  latency, laps/off-track scoring, random tracks. Controller passes 20/20 random board tracks at default speed.
- [~] Stage 5 – benchmark (`run_sim.py --runs N`), exact replay of car recordings, testing strategy done;
  automatic tuning (FR-30) not done.
- [x] Stage 6 – phone web app (`run_web.py`): Start/Stop, speed limit, live MJPEG view, status; records each
  Start..Stop; stops on phone silence (3 s), video loss, loop errors. Checked in a mobile browser with the sim.
- [~] Stage 7 – real car: drives the race-like track autonomously at limit 50 %, ~3.6 laps/min (2026-12-23,
  one 60 s run); video delay 225 ms (ffmpeg). Conclusions in docs/results.md. Still: more runs on the race
  track (2026-12-23: 1 clean 60 s run, 4 segments left the board, see NEXT), choose race speed, recorded demo, merge PRs #18 -> #19 into main, submit Sunday.

Decisions so far:
- Python >= 3.11 (uses tomllib). Tests use synthetic frames (tests/synthetic.py), not the videos.
- Vision works in a **bird's-eye view** of the floor (pinhole model: horizon 0.5 H, focal 0.6 W,
  measured on the sample videos). Floor units = camera heights (h). Board: road 3.0 h wide, dash period
  1.4 h; mat: road 5.6 h, period 2.0 h. Black-hat/top-hat finds lines of either color; dash-size blobs are
  chained; chains are scored by start near car / last line, length, solid lines half a road width to
  the sides, not lying on a solid line. Fallback = nearest solid line shifted half a road width; then hold; then lost.
- **Per-car calibration files** `cars/<car WiFi>.toml` ([car] values: camera_horizon/focal, throttle_min/full,
  steer_strength_left/right), picked by the connected WiFi (only if on the car's 172.16.11.x network), or
  `--car NAME`; check_car/run_car save the WiFi name as car.txt in each run folder so calibrate_camera
  works offline. config.toml [car] keeps only course defaults. Every car steers/sees a bit differently.
- **Per-car camera model:** `[car] camera_horizon / camera_focal` (calibrate_camera.py) is applied only
  when driving the car (run_car, check_car, run_web --car, `--car-camera` for recordings); `[vision]` keeps
  the course videos' model. Our team car (received 2026-12-09): horizon 0.595, focal 0.46.
  (The 2026-12-07 tests used a friend's car, 1280x720 @ 25 fps, no track: not calibrated.)
- Course cars steer weaker to one side (none symmetric). `[car] steer_strength_left/right` (circle diameter
  ratio by hand) -> controller steers harder/slower to that side. Sim: weak-left car 4/10 -> 10/10 with it.
- **Sharp corners (2026-12-14):** controller looks along the line; a bend >= 40 deg within 6 h -> slow to
  0.6 x limit; within 1.3 x the car's turning radius (wheelbase / tan(max_steer x side strength)) -> full lock
  early, cutting the inside (`[control] corners`, `corner_*`). Sim: no harm (1.6 too early), but no clear gain
  either: sim cars already take 90 deg corners; the sim `snake` track (S-bends of 90 deg) still fails 0/6 from
  detection confusion between nearby stretches. To verify on the car (pink track: weak, late turn, EDGES mode).
- **Turn speed (2026-12-21):** at 18 % with full lock the car crawled (4-11 deg/s) and stalled in hairpins; by hand
  at 30 % it turned ~55 deg/s on the same circle. Committed full lock now drives at the limit (`turn_speed`),
  corners approached at 0.85 x limit, slowest 25 %. OpenCV low-delay variants: all ~460-530 ms on the car.
- **Video delay (2026-12-21):** measured 512 ms median with the old OpenCV options. `[car] video_backend`
  ("opencv" with low-delay options: no RTP reorder wait; or "ffmpeg": a separate ffmpeg process scaled to
  640 px, needs ffmpeg / `pip install imageio-ffmpeg`), `rtsp_transport`, `video_low_delay`. Pick per car with
  `check_car.py --latency-compare --write` (measures every variant on the car).
- **Hairpin entry (2026-12-21):** a bend >= 100 deg in the whole visible line = hairpin: no steering to its
  outside before it, committed full lock at the turn-in point, released only after half the bend (gyro).
  Video delay measured 512 ms median (not 80 ms). Manual lap 23 s at 30 %; auto now does most of the lap.
- **Corner turn-in by geometry (2026-12-22):** full lock when a full-lock circle started now would end on the line
  after the bend (`[control] corner_lead` h early), not at 1.6 x radius from the bend (that turned in 20 cm early
  and cut off the board after a hairpin). Sim square 4/6 -> 5/6, others equal. To verify on the car.
- **In the bend (2026-12-22):** line just ahead (first 2 h) points >= 55 deg to one side -> full lock while it lasts
  (hairpin: the camera saw only ~60 deg of the U, wheel sat at 62-80 % for 1 s). 45 deg hurt sim square corners.
- **Turn release by angle (2026-12-21):** a committed turn ends when the line ahead is straight again or after
  `corner_max_turn` 200 deg measured by the camera gyro (`src/vision/gyro.py`, background shift); the old 10 s
  limit cut three hairpins short (at 18 % a hairpin takes ~14 s). Full-lock circle is the same at 18 % and 30 %.
  Path memory (PR #17) not merged: its bend continuation curled into loops on the car.
- **Sharp turn rule (2026-12-15):** the line asks for |wheel-50| >= 30 % for 4 frames -> full lock and commit
  (keep it even if the line is lost) until the line ahead is straight again (max 10 s). Car: hairpins sat at
  82-90 % for 5-6 s (bend out of view); by hand they were 7-8 s of full lock. Sim course/square/random 6/6.
  Committing from the look-ahead (`corner_commit`) is off: sim square 3/6 (turned too far).
- Line-jump hysteresis (`[vision] jump_distance 1.2 h, jump_confirm_frames 5`): on the pink board the line
  flickered between two roads (92 jumps in one drive -> steering flipped); with it 10. Corner/reverse/jump
  settings are listed in config.toml so they can be tuned without reading src/config.py.
- Sim track `pink` (style `pink`) = the pink board from a photo: 0/6 for every controller variant; traces show
  the detector jumping to a wrong stretch (parallel road < 1 h away, hairpin exits). Next = detection, not steering.
- Sim tracks `square[:r]`, `snake[:r]` (90 deg corners); `run_sim.py --runs N --track T` = N start points.
- **Previous note (2026-12-10):** drives on WL_FPV_CAR_64898598 now hold the center well (median error 0.26 h) but
  leave the road at the sharp ~90 deg right corner: steering starts too late/too weak (61 % one second
  before). The user confirmed 90 deg corners are possible if the wheel is turned to full lock early enough;
  some other corners on the current board are impossible for the car. Plan: look ahead along the path for
  sharp turns -> slow down and turn in earlier (test first in the simulator on a sharp-corner track).
- Toy-car steering dead zone: small commands do not turn the wheels. `[car] steer_min` (measured with
  `check_car.py --steer-deadzone`) makes every correction start from it. Must match the car: sim 25 % dead
  zone -> 0/6 without, 6/6 with 25, 3/6 with 35. Sharper gain/lookahead alone oscillates.
- If the car seems not to steer: check it MOVES at that speed. throttle_min from the course car (0x84) was
  too low for ours -> `check_car.py --throttle-test --write`.
- Board vs mat (auto): median floor brightness > 85 = board (mat ~50, boards 115-160 even when grey).
- Board (hand-drawn) is the priority track; mat detection is weaker (white markings confuse it).
- Lost line (FR-13, decided 2026-12-14): **back up** until the line is seen again (pause 0.3 s, then
  reverse 30 % **straight** for up to 3 s; then stop). Straight because the line is often lost after
  following a WRONG line, so "the line's last side" is wrong too (car tests); `reverse_wheel` > 0 turns
  counter-steer back on. `[control] lost_mode = "circle"` keeps the old slow circle. Sim: line found sooner
  (1.0-1.8 s vs 1.6-2.3 s) and almost no time off the road (0-6 vs 39-57 frames). It does not help when
  the car drifts off in a turn while still seeing some line (not "lost"). Sim laps count in either direction (the car may come back the other way).
- Control: pure pursuit from the rear axle to a point 4 h ahead on the middle line (wheelbase 1.5 h,
  camera 1 h ahead of the axle, max wheel angle 30 deg - calibrate on the real car); speed drops in turns.
- Simulator car defaults (to calibrate on the real car): 20 h/s at Speed 100 %, 2 frames (80 ms) latency.
  Known limit: at Speed 90 % with 160 ms latency the controller fails - tune in stage 5.
- Speed: `--max-speed` / `+` `-` keys / phone buttons set the **real top speed** (Controller.set_speed_limit scales
  the whole profile: straights = limit, sharp turns = half). Default limit = [control] max_speed (60).
- Manual driving (sim + car, testing only): hold W/S forward/backward, A/D steer; release = stop/straight.
  Windows reads real key state (GetAsyncKeyState, only with our window in front). Reverse only in manual:
  `allow_reverse` in protocol/link; autonomous commands reverse only for the lost-line recovery
  (Command.allow_reverse).
- Python + OpenCV + Flask; pytest for tests.
- Wheel and Speed are expressed as percentages (Wheel 50% = straight, Speed 0–100%, no reverse);
  adapters convert to raw car bytes. Wheel 0% = full left, 100% = full right.
- **What to follow:** the car may drive anywhere between the two **solid edge lines** (both lanes).
  The algorithm tracks the **dashed center line**; when dashes are missing it falls back to
  the midpoint of the edge lines (SRS FR-7, FR-10). Leaving the edge lines = off track.
  No map, start point or direction: place the car anywhere, press Start, it follows the line ahead (FR-10a).
- Simulator: **custom lightweight Python + OpenCV sim** (top-down track image + kinematic bicycle
  model + perspective projection to a low FPV camera). Rationale in `docs/simulator_review.md`.
- Requirement IDs (FR-x / NFR-x) live in `docs/SRS.md`; reference them in tests and results.

Sample videos (course Drive, in `data/`, not committed). **Two track kinds; the race may use either:**
- Printed road mat: `9.mp4`–`11.mp4`, 1920x1080 @ 25 fps. Dark asphalt, **white** dashed center +
  solid white edges; red/white curbs, green grass, yellow paint are decorations, not lane lines.
- Hand-drawn board: `4.mp4`–`8.mp4`, 848x478 @ 25 fps. White board on grey floor, **black marker**
  dashed center + solid edges; board edge vs floor is a distractor.
- `demo1.mp4`, `demo2.mp4`: third-person phone videos of autonomous runs (reference, not FPV input).
- `4`–`11` are all real FPV recordings from the car on the track (the benchmark videos).
- Camera is very low; horizon near mid-image. Resolutions differ, so never hard-code pixel sizes.
- Lane detection must not assume a line color (white-on-dark vs black-on-white): SRS FR-8a/8b.
