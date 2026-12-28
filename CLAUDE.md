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
docs/        SRS, simulator review, testing strategy, benchmark.md (training + benchmark), results.md (every drive), conclusions.md (final), blueprint_notes.md
src/vision/  middle-line detection (lane_detector.py), overlay drawing (overlay.py), camera gyro (gyro.py)
src/core/    sources.py (frame sources), pipeline.py (one loop step), recorder.py (videos + CSV)
src/config.py  all parameters + defaults; config.toml (repo root) overrides them
run_video.py   stage 2 entry point: run the pipeline on recorded videos
calibrate_camera.py  per-car camera model (horizon, focal) from straight-road pictures -> cars/<wifi>.toml
cars/        one calibration file per car, named by its WiFi (src/car/profile.py); commit them
check_car.py   real car: connection check (network, video, snapshot, steer/drive/latency tests)
run_car.py     real car: autonomous driving, starts stopped (Space), records everything
run_web.py     phone web app: --car / --video FILE / (default) simulator; prints the phone URL
benchmark_car.py  simulator with OUR measured car on the REAL boards (planner vs --old-rules, --wrong); use it for steering work
run_sim.py     stage 4 entry point: drive in the simulator (--runs N = benchmark on random tracks,
               --manual / M key = keyboard driving via src/control/manual.py; testing only, never in a race)
src/control/ planner.py (turn planner: remember line, predict, try steering plans), controller.py (old corner rules, lost line, speed limit)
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
**Deadline: submit + race on Sunday 2026-12-27 with this code.** **The final competition is on the hairpin board** (user, 2026-12-24).
**Turn planner (`src/control/planner.py`) is merged into main (PRs #20, #21) and drove the car on 2026-12-23, 19:43:** easy pink board 62 s without
a stop, ~5.5 laps (40 % then 50 %), no lost line; white board ~3.5 laps, then lost the line and left the board; hard pink board (30 %) failed early.
Details with frame numbers: docs/results.md, last section. It is ON for our car (`planner = true` in `cars/WL_FPV_CAR_64898598.toml`);
`run_car.py --old-rules` = the previous code. The recordings are not in git (the repo is public, people are visible): Raz gives them to Shiral on an external drive, with
`recordings/HANDOFF.md` = detailed guide (what to do next, what was tried, which video belongs to which drive, analysis scripts). Read it if it exists.
Next steps, in order:
1. **Hairpin board** (branch `fix/line-memory-hairpins`): without `--back-up` no lap (2026-12-24, 36 %, clockwise). Leaves the right hairpin on/over the outer line, then
   misses the left corner 11 cm later. `--swing 1.2` (wide entry) helped once, hurt twice: leave it off. The circles (right 11.6, left 16.7 cm) are at the
   mechanical limit (`--steer-range 96` does not help), but a path exists: at most ~3.4 cm from the middle line, with no spare room. It needs the
   next bend known ~14 h ahead and a wide entry; the camera gives ~8 h. A smarter search alone did not help. **Allowed by the rules (2026-12-24): reversing,
   choosing the direction, touching the line.** `run_car.py --back-up` (`[control] plan_back`, off by default) = short back-up in a bend the car cannot
   make in one go: calculation 40 s per lap, robust to wider circles. **Works: 2 laps in a row, 28.2 + 27.4 s (20:03, `--max-speed 36 --back-up`, clockwise).** Three more tries at 20:10: one lap (~34 s), then off;
   light on the ink hid the dashes of the long straight -> `min_line_contrast = 20` in the car's file; with it
   **3 laps in a row, 120 s without a hand (20:26): 35.7, 40.8, 42.3 s**.
   **Team rule (2026-12-25): in bends a part of the car may cross the line a little, its centre may not** (it did 18 % of that drive).
   **RACE COMMAND: `--max-speed 30 --back-up`, clockwise** (driven 2026-12-25: lap 46.5 s, centre inside for the whole
   first lap, over the line 4 % of the drive instead of 18 %; 36 % = faster, up to 2 laps/min, but crosses often).
   50 % leaves the board in the second lap (2026-12-25); slowing earlier and a wide entry were calculated: no useful gain. First check with M + S that the car really reverses
   (new `throttle_reverse_*` bytes in the car's file; the old ones hardly moved it). Details: docs/results.md, last section.
   A car that crawls = empty battery, charge it.
2. Easy board: ~3 laps at 40 % with the hairpin fix; drive it once more at 50 % with `dash_max_length` 2.5. It was over the outer line in the
   three sharp right corners at 19:43. Ask the lecturer whether touching the line counts as leaving the lane.
3. White board: **45 %: five laps in 61 s, no stop (2026-12-27, clockwise)**; works at 30 % (~3 laps, never on a solid line). Fails counter-clockwise.
   40 %: one lap in ~14.5 s, ~1 s on the outer line at the right end (2026-12-24). Try 35 % for a full minute.
   50 %: ~10.8 s per lap for 45 s, centre often on the outer line; an earlier try left the board (2026-12-25).
4. README, conclusions and benchmark documents are written (2026-12-27; checklist of all assignment items in the README). **Speed (2026-12-27): 45 % on the white board (the drive handed in), 30 % with `--back-up` only for the hairpin board.** Demo filmed and recordings handed in. The printed mat does not work yet (2026-12-27).
   **Laptop plugged in or full when racing:** at 22 % battery a picture took 52 ms instead of 10-18.
   Phone: `run_web.py --car --max-speed 30 --back-up` (new options, not yet driven from a phone; opens at 30 % with `--car`). Quit `run_car.py` with `Q`, or the recording breaks.
Open: on the easy board the car almost stood still for ~2 s in one corner every lap (bump, or too little power at full lock?).
Always drive clockwise if the direction is free: left-hand corners are the weak side on every board.
Numbers, root causes and what was tried and dropped: docs/results.md, last section. **1 h = ~3.2 cm** (older notes assume 4 cm).

## Status & decisions
- **Recorded frame rate (2026-12-27):** the car's stream says 30 frames/s but sends 25. `[car] video_fps = 25` (car file) sets the rate of the saved videos;
  car videos recorded before that play 1.2 x too fast (all frames are there, the times in commands.csv are right).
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
- [~] Stage 7 – real car: turn planner drove the easy board for 62 s without a stop, ~5.5 laps (2026-12-23, one run); white board
  ~3 laps clockwise at 30 % (20:59), hairpin board with `--back-up` 2 laps in 55.6 s, later 3 laps in 119 s (2026-12-24); race speed 30 % chosen (2026-12-25). README, conclusions, benchmark written (2026-12-27). Still: demo, submit Sunday.

Decisions so far:
- **Turn planner (2026-12-23)** replaces all corner / sharp / hairpin rules when `[control] planner` is on (per car in `cars/*.toml`).
  Default off: course videos and `run_sim.py` keep the old rules. The planner never follows "hold", and uses solid lines only on the side known
  from the memory. All car numbers come from the car's file (`turn_radius_*`, `car_speed_full`, `command_delay`, `gyro_scale`).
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
  (Command.allow_reverse) and, with `--back-up`, in a bend the car cannot make in one go.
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
