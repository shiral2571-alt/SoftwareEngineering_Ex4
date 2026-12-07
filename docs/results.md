# Results

Measured results per stage. Re-run the commands to reproduce; numbers are from one laptop.

## Stage 2 – middle line + Wheel/Speed overlay on recorded FPV videos

Command: `python run_video.py data/4.mp4 data/5.mp4 ... data/11.mp4 --no-show`

All of `4`–`11` are real FPV recordings from the car driving on the track.

### Detector v2: bird's-eye view

The first version searched for dashes directly in the camera image. Near and far, dashes and pieces
of solid lines look alike there, and it often followed a solid edge line. Version 2 first warps the
floor to a top-down view (pinhole model fitted to the videos: horizon at 0.5 of the image height,
focal length 0.6 of the width; the road edges come out parallel). In that view a dash always has the same
size (board: about 0.6–1.0 camera-heights long, one every 1.4), solid lines are long, and the
middle line is the only dashed line with solid lines half a road width away on both sides.

| Video | Track | Frames | Dashed line found | Any estimate | ms / frame | Processing fps |
|---|---|---|---|---|---|---|
| 4 | board | 818 | 85.5 % | 95.8 % | 5.8 | 172 |
| 5 | board | 1501 | 83.9 % | 99.5 % | 6.1 | 164 |
| 6 | board | 595 | 92.8 % | 100 % | 6.1 | 165 |
| 7 | board | 899 | 99.2 % | 100 % | 6.9 | 145 |
| 8 | board | 1455 | 95.5 % | 99.8 % | 6.5 | 153 |
| 9 | mat | 893 | 89.1 % | 100 % | 8.4 | 119 |
| 10 | mat | 712 | 85.4 % | 100 % | 8.1 | 123 |
| 11 | mat | 736 | 85.7 % | 100 % | 8.1 | 123 |

**Checked by eye** (board, one frame every 3 s from videos 4–8, 70 frames): 8 frames show no track
(hand on the camera, car upside down, only floor). Of the other 62, about 58 put the yellow line on
the dashed middle line and 2–4 are doubtful. Version 1 got roughly half of the same frames wrong.

**Mat:** much better on straight road, still wrong in some turns, where white markings (other
roads' dashes, crossings) get chained instead of the middle line.

**Real time (NFR-1):** met by both versions. v2 takes 6–8 ms per frame (≥ 119 fps), well under the 40 ms
needed for 25 fps video.

### Detector v1 (first version, image space), for comparison

| Video | Track | Frames | Dashed line found | Any estimate (dashed / edges / hold) | ms / frame | Processing fps |
|---|---|---|---|---|---|---|
| 4 | board | 818 | 81.9 % | 99.8 % | 3.9 | 254 |
| 5 | board | 1501 | 75.0 % | 98.3 % | 3.8 | 264 |
| 6 | board | 595 | 66.4 % | 98.0 % | 3.5 | 282 |
| 7 | board | 899 | 85.2 % | 100 % | 3.8 | 267 |
| 8 | board | 1455 | 83.0 % | 97.9 % | 3.9 | 255 |
| 9 | mat | 893 | 74.2 % | 96.5 % | 6.8 | 147 |
| 10 | mat | 712 | 78.9 % | 99.4 % | 6.7 | 150 |
| 11 | mat | 736 | 79.8 % | 100 % | 6.7 | 150 |

*demo1/demo2 are third-person phone videos, not FPV input; not listed.*

**v1 detection quality:** these numbers say how often a line was *found*, not whether it was
*correct*. Checking frames by eye:
- **Board (hand-drawn):** good when the car faces along the road. Most misses happen in sharp turns,
  when the camera looks across the track and the dashes ahead are out of view or seen from the side.
  On sharp turns the chain sometimes follows a far stretch of the track instead of the near one.
  A hand-drawn **solid** line whose thickness varies can break into short pieces that look like dashes;
  the chain then sometimes follows the edge line instead of the center line.
- **Mat (printed):** noisier: heavy motion blur, a tilted camera, and white curb blocks and markings
  that look like dashes.

**Next improvements (stages 3–5):** done in v2: bird's-eye view and the solid-lines-on-both-sides check.
Still open: tuning against ground truth from the simulator; and a hand-labelled set of
frames to measure *correct* detection, not just *found*.

## Stage 4 – simulator

Command: `python run_sim.py --runs 20 --no-show` (each run = a 60 s race on a new random track,
random start point and direction, board style). Pass = at least 1 lap and never off the road.

The simulator renders the FPV image with the **same camera model** as the detector (horizon 0.5,
focal 0.6, camera 1 h above the floor), on a top-down picture of a hand-drawn board on a wooden floor
(or a mat), with blur, noise and brightness changes. The car is a bicycle model with steering lag,
acceleration lag and 80 ms command latency. The simulator knows the true track, so it measures laps,
lap times, the distance from the middle line, and leaving the road.

| Setup | Passed | Laps / minute | Mean distance from middle line |
|---|---|---|---|
| Board, 20 random tracks, default speed (60 %) | **20 / 20** | 6.0 (min 5) | 0.07–0.14 h |
| Mat, 8 random tracks | **8 / 8** | 5.9 | – |
| "course" track (like demo2), 60 s | pass | 5 laps, ~10.3 s each | 0.08 h |
| Board, **speed 90 % + 160 ms latency** | **0 / 8** | 3.5 | 1.3–3.2 h (off the road) |

**Controller change:** the first controller (wheel % proportional to the target angle) cut corners
and left the road for 126 of 1500 frames on "course". Pure pursuit (steer along the circle through the
target point, using wheelbase and camera position) brought this to 0, with 0.08 h mean distance.

**Limits / next (stage 5):** the default speed is safe; at high speed with more latency the car
oscillates and leaves the road. Tuning speed vs. latency, and calibrating the simulator's car
(speed per %, max wheel angle, latency) on the real car, are next. The random tracks may also be
gentler than the race track.

**Searching for a lost line (FR-13):** the car was started facing 90°, −90°, 150° and 180° away
from the road on two tracks (8 runs, 30 s each). When the line was out of view, the car searched
(slow circle toward the side last seen), found the dashed line within 0–2 s in every run, and then
kept driving laps (in whichever direction it found the road). Before this change the car just stopped.
