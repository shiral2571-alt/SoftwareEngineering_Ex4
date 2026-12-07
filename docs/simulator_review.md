# Technical Review: Simulators for an FPV RC Car

**Goal:** choose (or build) a simulator in which our controller can drive, and which is
**as close as possible to the real car's FPV video and handling** (assignment items 3–4).

## 1. What "close to the real car" means

From the course sample videos (`data/`). The race track is either a printed mat or a track
hand-drawn with black marker on a white board, so the simulator must reproduce **both**:

| Aspect | Real car |
|---|---|
| Camera | A few cm above the floor, wide lens, slight downward tilt; horizon near mid-image |
| Track look (mat) | Printed road mat: dark blue/grey asphalt, white dashed center line, solid white edges, red/white curbs, green "grass" and yellow paint decorations (1920×1080 videos) |
| Track look (board) | White board/paper on a grey floor, black marker lines: dashed center, solid edges; uneven hand-drawn lines, visible board edge, slight curling (848×478 videos) |
| Background | Room: people, feet, tables, walls, ceiling lights (upper half of the image) |
| Image quality | Motion blur, compression artifacts, auto-exposure changes |
| Vehicle | Toy car with front-wheel steering (car-like, not a differential-drive robot), few fixed steering/throttle steps |
| Control link | WiFi: some latency on both video and commands |

## 2. Selection criteria

1. **Visual similarity**: can it look like *our* tracks (printed mat and hand-drawn board) from *our* camera position?
2. **Vehicle similarity**: car-like steering at RC scale and speed.
3. **Custom tracks**: can we load a different / changed track easily? (the race track may change)
4. **Integration**: Python API, step-by-step control, easy to plug into our frame-source / command-sink interfaces.
5. **Lightweight**: runs on a normal student laptop without a strong GPU.
6. **KISS**: easy to install and understand for a non-CS student.

## 3. Candidates

### CARLA
Open-source urban driving simulator built on Unreal Engine, with a Python API, many sensors
and realistic graphics.
- **+** Very realistic, rich sensor models, large community.
- **−** Full-size cars and city streets, not a floor mat seen from a few cm high.
- **−** Heavy: needs a strong GPU, large download; custom maps need Unreal tooling.
- **Fit:** poor. Far too heavy and the wrong scale for this task.

### Microsoft AirSim
Unreal/Unity-based simulator for drones and cars, with a Python API.
- **+** Realistic rendering, camera sensors.
- **−** The original project was archived by Microsoft; heavy setup; custom environments need Unreal.
- **Fit:** poor.

### Donkey Car simulator (gym-donkeycar)
Unity-based simulator made for the Donkey Car community (small RC cars with a camera),
controlled from Python through a gym-style API.
- **+** RC-car scale and car-like steering; camera images; built for lane following and racing.
- **+** Several ready tracks; Python interface.
- **−** Tracks don't look like our mat; making a custom track that matches it needs Unity work.
- **−** Separate Unity binary to download and run; more moving parts for a non-CS student.
- **Fit:** medium. Good for testing control ideas, weak on visual similarity.

### Duckietown gym (gym-duckietown)
Python simulator for small robots driving on lane-marked roads, from the Duckietown education project.
- **+** Low camera at small-robot scale, lane following on painted/taped roads, pure Python, maps defined in text files.
- **−** Duckiebots are differential-drive robots, not car-like steering.
- **−** Duckietown markings (yellow center, white edges) and tile textures differ from our mat;
  depends on older OpenGL/pyglet versions.
- **Fit:** medium. Closest existing idea, but needs adaptation of both the vehicle and the look.

### Udacity self-driving car simulator
Unity simulator used for behavioral-cloning courses (two fixed tracks).
- **+** Simple, camera-based steering.
- **−** Full-size car look, fixed tracks, project is no longer actively maintained.
- **Fit:** poor.

### F1TENTH gym
Python 2D racing simulator for 1/10-scale cars.
- **+** RC scale, car dynamics, lightweight.
- **−** Simulates **LiDAR**, not a camera, so our vision pipeline can't run in it.
- **Fit:** poor for vision; useful only as a reference for the vehicle model.

### Custom lightweight simulator (Python + OpenCV), built by us
A flat-world simulator:
1. The track is a **top-down image** of the mat: a photo of the real mat or a generated track
   with the same colors and markings. Swapping the image means a new track.
2. The car moves with a **kinematic bicycle model** (position, heading, steering angle, speed),
   with the steering range and top speed calibrated to the real car.
3. Each frame is rendered by projecting the track image into a **virtual pinhole camera** with the real
   camera's height, tilt and field of view (a perspective warp / homography). The area above the horizon
   is filled with a background image from the real videos.
4. **Realism effects** (optional): motion blur, noise, brightness jitter, frame and command latency.
5. Reports laps, lap time and lane departures automatically, because the simulator knows the true track.
- **+** Highest visual similarity: it can use our actual mat and camera geometry.
- **+** Lightweight: pure Python/OpenCV, same stack as the rest of the project, runs anywhere.
- **+** Easy to add new tracks (draw/photograph a new image), and fully under our control for benchmarks and tuning.
- **−** Flat world: no 3D objects or shadows; the background above the horizon is static.
- **−** Simple physics (no slip or skidding at high speed); we must build and validate it ourselves.

## 4. Comparison

Scores 1 (poor) – 3 (good).

| Simulator | Visual similarity | Vehicle similarity | Custom tracks | Integration | Lightweight | KISS | **Total** |
|---|---|---|---|---|---|---|---|
| CARLA | 1 | 1 | 1 | 3 | 1 | 1 | **8** |
| AirSim | 1 | 1 | 1 | 2 | 1 | 1 | **7** |
| Donkey Car sim | 2 | 3 | 1 | 3 | 2 | 2 | **13** |
| Duckietown gym | 2 | 1 | 3 | 3 | 3 | 2 | **14** |
| Udacity sim | 1 | 2 | 1 | 2 | 2 | 2 | **10** |
| F1TENTH gym | 1 | 3 | 3 | 3 | 3 | 2 | **15**, but no camera, so excluded |
| **Custom (ours)** | **3** | **2** | **3** | **3** | **3** | **3** | **17** |

## 5. Decision

We build a **custom lightweight simulator** in Python + OpenCV (`src/sim/`):
- It is the only option that can look like **our** tracks from **our** camera, which is what the
  assignment asks for ("as close as possible to the physical video").
- A hand-drawn track is just black lines on a white image, so the simulator can **generate new random
  tracks** in that style. This directly covers "the track may change": we can test the controller on
  layouts it has never seen.
- It runs in the same process and language as the vision and control code, so the full pipeline
  (detection → control → overlay → recording) runs unchanged on simulated frames.
- It gives us ground truth (true lane position, laps, departures) for the benchmark and for
  automatic tuning.

Duckietown and the Donkey Car simulator stay as **references** (map format, vehicle model ideas).
If time allows, the Donkey Car simulator can serve as a second test environment.

## 6. How we will check that the simulator is "close enough"

- **Camera calibration:** estimate the real camera's height, tilt and field of view from the sample
  videos (e.g. lane width in pixels and horizon position), and use the same values in the simulator.
- **Side-by-side check:** compare a simulated frame and a real frame from a similar position
  (horizon height, lane width at the bottom of the image, line colors).
- **Detector agreement:** the lane detector should reach a similar detection rate and confidence on
  simulated frames and on real frames.
- **Dynamics:** once we have the car, measure its turning radius and speed per throttle step,
  and set the simulator's vehicle model to match.
