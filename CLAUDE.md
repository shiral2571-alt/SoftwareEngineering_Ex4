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

## Suggested layout (adjust as decisions are made)
```
docs/        SRS, simulator review, testing strategy, results
src/vision/  lane & middle-line detection, overlay drawing
src/control/ offset -> wheel/speed controller
src/sim/     simulator adapter
src/car/     real RC car adapter
src/webapp/  smartphone web UI
tests/
recordings/  race outputs (videos + CSV) – large files not committed
data/        FPV input videos – not committed (use .gitignore / Git LFS)
```

## Conventions
- Language: Python (OpenCV for vision) unless the team decides otherwise – update this file if so.
- Never commit large videos (GitHub rejects files >100MB); keep them out of git.
- CSV output columns exactly: `time,frame,wheel,speed`, one row per original video frame.
- The team works from **more than one computer**: pull before starting, commit small, push often.
- Team communication is in Hebrew; code, comments and docs in English.
