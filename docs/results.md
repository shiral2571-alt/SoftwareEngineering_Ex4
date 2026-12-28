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

## Real car, first track session (2026-12-09)

Our own team car (received that day; camera 1280x720 @ 30 fps), hand-drawn board track.
(The 2026-12-07 tests, without a track, used a friend's car with a 25 fps camera.)
Connection: video 31 fps, largest gap ~0.25 s, processing 7–9 ms/frame, no watchdog stops.
Manual driving worked. **Autonomous driving did not:** the dashed line was found in only 22–51 % of frames.

**Two causes, found from the recordings:**
1. **Camera model.** This car's camera horizon is at **0.595** of the image height (course videos: 0.50).
   With the wrong horizon the bird's-eye view is distorted, so dash sizes and link distances do not
   fit. Measured with the new `calibrate_camera.py` (vanishing point of the road edges + dash spacing):
   horizon 0.595, focal 0.46, road width 3.19 camera heights (the track's proportions match the
   course boards: 3.0).
2. **Board seen as mat.** Through this camera the white board looks grey (brightness 115–160), so the
   old rule ("enough bright white pixels") chose *mat* and searched for white lines. New rule: board
   if the median floor brightness > 85 (mat ≈ 50).

Re-running detection offline on the same recordings (dashed line found):

| Recording | On the car | After both fixes |
|---|---|---|
| 172342 (limit 30 %) | 51.2 % | **95.1 %** |
| 172408 | 21.6 % | **71.9 %** |
| 172612 (limit 50 %) | 49.4 % | **86.5 %** |
| 172658 | 43.2 % | **72.8 %** |

The rest are mostly frames off the track, carried by hand, or looking across a turn.
Course videos after the brightness rule: board 91.8–100 % (was 83.9–99.2 %), mat 82–83 % (was 85–89 %).

**Not yet verified:** autonomous driving on the car with the calibration (next session).

### Second drive, same day: "steering does not respond"

Detection was good, but the car failed even on straight road. The CSV showed the controller **did**
send strong steering (half the time > 26 % from straight). The video showed why nothing happened:
in stretches with Speed 31–40 % the scene does not change for a whole second, i.e. **the car was not
moving**. Speed 30–40 % maps to throttle bytes 0x8C–0x8F (`throttle_min` 0x84 from the course
car), not enough to move this car on the board. A standing car cannot steer.
Fix: `check_car.py --throttle-test --write` finds the throttle at which this car starts moving
and sets `throttle_min` (and `throttle_full` 0x20 higher). **Not yet run on the car.**

### Cars with weaker steering to one side

Testing several course cars by hand: on **none** of them is the left turn as sharp as the right
(on some the left circle is about twice as big). The controller now knows each side's strength
(`[car] steer_strength_left/right`) and steers harder, and slower, to the weak side. The simulator can
reproduce such a car (`[sim] steer_scale_left/right`).

Simulator, car with half-strength left steering, 10 random tracks, 60 s each:

| Controller | Passed | Laps / minute |
|---|---|---|
| does not know (strength 1.0) | **4 / 10** | 4.7 |
| compensates (strength 0.5) | **10 / 10** | 5.3 |
| set 0.7 or 0.35 (measurement off) | 6 / 6 each | 5.5 |

So a rough estimate (circle diameters by eye) is enough.

### New car WL_FPV_CAR_64898598 (2026-12-09, evening)

- **Steering:** roughly the same to both sides (chosen among the course cars for that), so `steer_strength_*` is not set.
- **First camera calibration was wrong.** It gave horizon 0.592 and focal 0.25, with road width 2.0. A big dash right in front of the car was taken for the road's right edge.
  - Fix: a road edge must be long (≥ 0.2 of the image width) and thin (length ≥ 5× width).
  - Recalibrated: horizon **0.52**, focal **0.55**, road width 2.83. Checked by hand: the edges meet at 0.52.
  - The other cameras are unchanged: previous car 0.595 / 0.46; course video 0.507 / 0.63, road width 3.19.
- **Drives:**
  - Drive `195045`: the car was mostly off the board (grey floor, nothing to detect).
  - Drive `195231`: dashed line found in 74 % of frames (77 % offline with the new calibration). It follows the lane.
- **Throttle test** was not completed, so `throttle_min` is still the default.
- **Steering per side (top-down video of the circle test):** the car was tracked in 1022 of 1084 frames, and a circle was fitted to each turn.
  - Right turn (clockwise, driven first): radius 81 px.
  - Left turn: radius 101 px.
  - So left is about 20 % weaker: `steer_strength_left = 0.8` (= 81 / 101) in the car's file.

### "Steering should be sharper" (car WL_FPV_CAR_64898598, long drive 201502)

- Throttle test done: the car moves from 0x88 (`throttle_min`), `throttle_full` 0xA8.
- On the car the line was often far from center: median 0.77 h, 10 % of frames > 2.4 h (at the edge).
  With the line 0.3–1.0 h to the side the controller sent only 12–20 % steering; beyond 1 h, full lock.
  In the simulator the same controller stays 0.09 h from the line, so the real car responds differently.
- Simply steering sharper (shorter lookahead / higher gain) makes it **worse** in the simulator with
  latency (0.09 -> 0.30 h, oscillation).
- Likely cause: toy-car steering is not proportional; small commands do not turn the wheels (dead zone).
  Simulated car with a 25 % dead zone:

| Controller | Passed | Mean distance from line |
|---|---|---|
| no compensation | **0 / 6** | 4.87 h (leaves the road) |
| `steer_min = 25` (matches) | **6 / 6** | **0.09 h** |
| `steer_min = 35` (too much) | 3 / 6 | 0.59 h |
| `steer_min = 25` on a car without dead zone | 5 / 6 | 0.52 h |

  So `steer_min` must be measured per car: `check_car.py --steer-deadzone --write`. **Not yet measured
  on the real car.**

### Drive with steer_min = 10 (2026-12-09, 204854)

Dead zone measured with the car lifted: wheels move from 8 % (right) / 12 % (left) -> `steer_min = 10`.
Position error at the car (line offset at 2.1 h): median **0.26 h** (was 0.65 h), but still ~18 % of
frames at/over the road edge. Most departures: the sharp ~90 deg right corner, where the steering was only
61 % one second before; the car turns in too late. 90 deg corners are possible on this car with full lock
early enough (user); some corners of the current board are not possible at all.

### Lost line: back up instead of circling (2026-12-14)

Decision (team): when the line is lost, stop, then **back up** slowly and **straight** (up to 3 s) until
the line is seen again. Straight, because on the car the line is often lost after following a wrong
line, so steering toward "the line's last side" would steer the wrong way.

Simulator, car started facing 90°/−90°/150° away from the road, 0.8 h off center, 2 tracks:

| Mode | Line found again after | Frames off the road |
|---|---|---|
| circle (old) | 0–2.3 s | 0–57 |
| reverse, wheel turned toward the line's last side | 0–1.8 s | 0–6 |
| **reverse straight (default)** | **0–3.1 s** | **0–10** |

On a car that drifts off in turns (weak steering, no compensation) both modes pass 4/6: there the
detector still sees *some* line, so the car is not "lost" and the recovery does not start.
**Not yet tried on the real car**; the reverse throttle (`throttle_reverse_min` 0x7C) may need tuning like
the forward one.

### Sharp corners: turn in early (2026-12-14)

On the pink board (screenshot): EDGES mode, a sharp right corner ahead, but the wheel only at 78.5 % and
the turn started late. The user drove the same board by hand: it is possible when turning in early.

Change: the controller looks along the detected line. If it bends by >= 40 deg within 6 h, the car slows to
0.6 x the speed limit; once the corner is within 1.3 x the car's turning radius (per side, so the weak side
starts sooner), it steers at full lock, before the line itself turns (cutting the inside).

Simulator, car-like settings (left 0.8, 10 % dead zone, 3 frames latency, 40 %), 6 start points each:

| Track | Corners off | Corners on (turn-in 1.3) | turn-in 1.6 |
|---|---|---|---|
| square (four 90 deg) | 6/6, 0.26 h | 6/6, 0.28 h | 5/6 |
| course | 6/6 | 6/6 | 6/6 |
| random | 6/6 | 6/6 | 6/6 |
| snake (90 deg S-bends) | 0/6 | 0/6 | – |

So: no harm in the simulator, the car cuts the inside a little more, but no clear gain either. The
simulated car already manages 90 deg corners. The snake fails for another reason: in tight S-bends next to
another stretch of track, the detector jumps between stretches. **Needs a test on the real car**
(`[control] corners = false` switches it off for comparison).

### The pink board in the simulator (2026-12-14)

Built from a top-down photo (`run_sim.py --track pink --style pink`): road 3 h, two hairpins (almost
180 deg, both LEFT turns when driven the "normal" way) on the left; the tightest has only 3.9 h between
road centers (centerline radius ~1.9 h) and less than 1 h between the two parallel stretches' edges.

Every variant fails (6 start points, 30 s each): car-like (weak left, dead zone, latency) with/without
corner look-ahead at 30 % and 40 %, a symmetric car, even a car with sharper steering (38 deg), and a
stronger preference for the previous line (`start_dist_weight` 3, 6): **0/6**.

Traces show why: the car does not mainly fail on steering, it **jumps to the wrong stretch**: at the
second 90 deg of a hairpin it continues straight, or it switches to the parallel road just next to it
(its dashed line is clearly in view). Same as seen on the car ("it gets lost after detecting a wrong
line"). Next: find what tells the right line from the wrong one in these frames (continuity over time,
the solid edge between the two roads, the car's own motion), before more steering changes.

### Car drives on the pink board (2026-12-14, evening): flicker between roads

Replaying the three drives through the current code:

| Drive | Line jumps > 1.2 h between frames | Note |
|---|---|---|
| 175204 (auto, before corner logic) | 130 | |
| 175507 (manual) | 100 | |
| 184938 (auto, corner logic on) | 92 | corner mode only 123 frames (brief flashes); reverse worked |

The detected line **flickers between two roads** (e.g. frames 240–249: wheel 73.7 → 12.9 → 79.8 → 72.6 %),
so the steering flips side every few frames. Fix: **hysteresis** in the detector: a line more than 1.2 h
from the one followed so far is trusted only after 5 frames in a row (else the previous line is held).
Replaying drive 184938: line jumps **92 → 10**. Simulator: random and course still 6/6; the pink
track in the sim still 0/6 (its hairpins are also very tight for the simulated car). To test on the car.

### Pink board hairpins (2026-12-15): hold full lock through the turn

- Manual drive 2026-12-14: after 60 s, no reverse at all; each hairpin was **7-8 s of continuous full lock
  at 30 %** (one lap ~27 s). So the hairpins can be driven forward; the car's circle is small enough.
- Auto drives: full lock only 1-3 s at a time; mid-hairpin the line is unclear (other roads, board edge).
- Car drive 20261215-192126 (limit 30): in both sharp turns the wheel stayed at **82-90 % for 5-6 s** in
  EDGES mode: only a short, almost straight piece of line was visible, so the look-ahead saw no bend.
  The look-ahead fired only at 64.8 s (then 100 % for 9.4 s, too late: the car left the board).
- Fix: **sharp turn** rule. The line asks for |wheel - 50| >= 30 % for 4 frames in a row -> full lock, and
  **commit** to it (keep full lock even if the line is lost) until the line ahead runs straight ahead again
  (within 35 deg, nearest point within 2 h, 2 frames), at most 10 s. Replay: full lock from 26.9 s (was
  85 % until 34 s) and from 57.9 s (was 64.8 s).
- Simulator (6 starts, car-like config):

| Variant | course | square | random | pink |
|---|---|---|---|---|
| no commit (before) | 6/6 | 6/6 | 6/6 | 0/6 |
| commit from the look-ahead | 6/6 | 3/6 | 6/6 | 0/6 |
| + sharp rule, hold_min 0.5 s | 4/6 | 3/6 | 6/6 | 0/6 |
| **sharp rule commits, look-ahead does not (default)** | **6/6** | **6/6** | **6/6** | 0/6 |

  Committing from the look-ahead turned too far in 90 deg corners (it starts early, then holds full lock).
  The sim pink track still fails from detection (wrong stretch), as before. To verify on the car.
- Slow: at 18 % the car turned only ~90 deg in 9 s of full lock; test with limit 30.

**Off the board (drive 20261215-192126, 28-43 s):** the line followed was not the board edge but the board's
**outermost solid line** (the car had left the board, so it was the only line in view). The edge fallback
puts the road half a road width *toward the car*, i.e. on the floor beside the board. Tried: choose the
side that looks like the board (brightness + saturation, then Lab distance to the board color learned
around the dashes). Not reliable with this camera: the light grey floor and the washed-out pink differ by
only ~10-15 Lab units, and tile seams on the floor were sometimes taken as dashes (board color drifted).
Not merged; keeping the car on the board (sharp-turn commit) is the fix for now.

### Car drives 20261215-195609 (sharp-turn rule on, limit 30)

- **Passed:** the bottom-left corner and the top-left hairpin, on the board (`TURNING RIGHT` 9.3 s at full lock,
  camera turned ~180 deg); the left S-bends (`SHARP LEFT` at each).
- **Failed 1:** right hairpin straight after a left S-bend: the wheel was still ~20 % (left) until 103.9 s, full lock
  right only from 104.6 s (~1 s late) -> off the top edge. At 18 % the car turns ~90 deg in 6-8 s.
- **Failed 2:** after the hairpin, in the open pink area with the line ~2 h to the right, the wheel stayed at
  69-71 % (below the 80 % sharp threshold): forward -> line leaves the view -> reverse, 4 times.
- Both: the real car turns less than the controller expects.
- Sim at 30 % (course / square / random): baseline 6/6 6/6 6/6; sharp_from 20: 6/6 0/6 6/6; steer_gain 1.3:
  6/6 0/6 6/6; **corner_turn_in 1.6: 6/6 6/6 6/6 -> new default**. Stronger steering breaks the sim square,
  but the sim car steers exactly as the controller assumes; next: measure the real car's full-lock circle.

### Root causes of the pink-board failures (analysis, 2026-12-15) and the angle release (2026-12-21)

Measured from the recordings, not guessed (exact replay of the drives + a camera gyro, see below):
- **The car's circle does not depend on speed:** at full lock it turns ~18 deg/s at Speed 30 % (manual) and
  ~11 deg/s at 18 % (auto): the same circle, only slower. Manual hairpins: 7-8 s of full lock at 30 %.
- **main (sharp-turn commit):** three hairpins failed with full lock released at exactly 10.0 s
  (`corner_hold_max`), after only ~2/3 of the turn: at 18 % a hairpin takes ~14 s. Fixed: a committed turn
  now ends when the line ahead is straight again or after `corner_max_turn` = 200 deg turned (camera gyro);
  `corner_hold_max` is only a 30 s last resort.
- **Path memory branch (PR #17, not merged):** the "continue the bend" extension took a hook at the far end of
  the seen line and curled it into a loop: full LEFT lock inside a right corner (drive 20261215-220047, 60.5 s).
  It also drove at the minimum 15 % whenever the view was not DASHED (60 % of the time).
- Open: on the right-side hairpin the car also left the board *before* 10 s, so the turn may start from the
  wrong place; needs a manual lap filmed from above to compare.

**Camera gyro** (`src/vision/gyro.py`): phase correlation of the upper image band (far background) between
frames -> degrees turned. Simulator (background now a 360 deg panorama that slides with the heading): within
1-2 % of the true heading. On the real car it reads ~75 % of the true angle (manual hairpins ~140 deg), likely
the focal calibration; the 200 deg limit is a safety, the line decides normally.
Sim after the change (car-like, 30 %): course / square / random 6/6, pink 0/6 (as before).

### Car drive 20261221-194758 (angle release, limit 30) and the hairpin entry fix

- **Video delay measured: median 512 ms** (173-863, 5 flashes; `check_car.py --latency`), not the 80 ms
  assumed. Camera stream 1280x720 at 30 fps.
- Manual lap at 30 %: **~23 s**. Overhead tracking: the full-lock radius is about the same in manual and auto
  (~10 cm), but manual turns ~55-60 deg/s and auto (18 % in turns, the car crawls) ~10 deg/s.
- Auto (first time most of a lap): top-right corner, the bottom-right hairpin (**13.6 s of full lock, 137 deg
  gyro: passed**; the old 10 s limit would have cut it), the inner S; failed at the last hairpin (right, by the
  board edge). Cause, from the replay: the whole U (~156 deg) was in view **3 s** before; meanwhile the car kept
  steering ~24 % LEFT (toward the dashed line, i.e. to the outside), and the corner look-ahead's full lock
  flip-flopped 100 % <-> 26 % for 2.3 s; committed full lock only from 133.8 s, then off the board within 5 s.
- Fix: a bend of >= `hairpin_deg` (100) in the whole visible line = hairpin: never steer to its outside before
  it, and at the turn-in point go to full lock **committed**, which may end only after turning
  `hairpin_min_turn` (half) of the bend seen. Replay of that entry: straight from 130.6 s instead of 24 % left,
  continuous full lock from 131.6 s (2.3 s earlier). Sim (car-like, 30 %): course / square / random / mat 6/6.

### Video delay: ways of reading the stream (2026-12-21)

Old setting (OpenCV's FFmpeg, `nobuffer` + `low_delay` only): median **512 ms** (173-863). Following a
classmate's blueprint (typical 120-250 ms): low-delay options that skip FFmpeg's RTP reorder wait
(`max_delay 0`, `reorder_queue_size 0`), UDP vs TCP, and an ffmpeg process that scales to 640 px and pipes
raw frames (no Python lock contention). `check_car.py --latency-compare` measures them all on the car;
results to be added here.

**On the car (2026-12-21, evening):** every OpenCV variant measured about the same: old options 528 ms,
low delay 471, low delay + UDP 478, + TCP 462 ms (12 flashes each; frames arrived at 22-25 fps while the
camera sends 30-32). The ffmpeg-pipe variants did not report (a file-mode bug was fixed afterwards; the
RTSP command was not affected, so they need to be measured again).

### Car drive 20261221-202519: the car crawls in turns

Overhead videos: in both drives the car reached a hairpin and turned there for 10-14 s without getting
through. Camera gyro during full lock: 9.6, 11.1, 7.4 and **4.1 deg/s** (by hand at 30 %: ~55 deg/s, same
circle). At 18 % (0.6 x limit 30) with full lock the toy car nearly stalls (tyre scrub). Changed: committed
full lock drives at the limit (`turn_speed` 1.0), the approach at 0.85 x limit, the slowest speed 25 %
(`min_speed` 50 at max 60). Sim (car-like, 30 %): course / random 6/6, square 4/6 (8 frames off), pink 5 laps.

**Video delay after the ffmpeg fix (2026-12-21, `check_car.py --latency-compare`, 12 flashes each):**

| Way of reading the stream | Median delay |
|---|---|
| OpenCV, old options | 499 ms |
| OpenCV, low delay (UDP / TCP) | 465-473 ms |
| ffmpeg process, 640 px, UDP | 247 ms |
| **ffmpeg process, 640 px, TCP** | **225 ms** (saved for our car) |

The separate ffmpeg process halves the delay (the camera reports no frame rate, so `-fps_mode passthrough`
is required). The car's lights blink during the test; that does not mean the stream is missing.

### Car drive 2026-12-22 (ffmpeg video, limit 30 %): geometric corner turn-in

The first 90 deg right corner and the bottom-left hairpin were driven well (overhead video). The car left the
board at the 90 deg LEFT bend right after that hairpin: it was still coming back to the line (the line ran
1.5 h to its right) and the old rule (full lock once the bend is within 1.6 x the turning radius = 5.4 h for
the weak left side) turned in ~20 cm early and cut inside, off the board.

New rule (`[control] corner_lead`): turn in when a full-lock circle started now would end on the line
*after* the bend (within `corner_lead` h, the distance driven during the video + loop delay). It uses where
the line really is, so it waits while the car is off to one side. Replay of that drive: the car keeps steering
toward the line (~70 % right) instead of full left; earlier corners unchanged. Sim (car-like, 30 %, 6 starts):
course 6/6 -> 6/6, random 6/6 -> 6/6, square 4/6 -> 5/6, pink 0/6 both (fewer frames off the road).
`corner_lead = -1` restores the old rule. To verify on the car.

Same drive, the bottom-left right-hand hairpin (the user, from the overhead video: late and not wide, it
missed the dashed line). The camera never saw more than ~60-70 deg of that U, so the hairpin rule (>= 100 deg
visible) never fired; for ~1.2 s the line just in front of the car pointed 45-65 deg right while the wheel
stayed at 62-80 %, and full lock came only at 9.2 s. New: if the first 2 h of the line point >=
`sharp_heading_deg` (55) to one side, the car is inside the bend -> full lock while that lasts (not committed).
Replay: full lock from ~8.6 s (0.6 s earlier). Sim (car-like, 30 %): 45 deg hurt square (2/6); 55 deg: course
6/6, random 6/6, square 6/6 (was 5/6), pink 0/6 but 1.5 laps/min (was 0.5). "Wide" entry (swing out before a
hairpin) is not done: the hairpin is not recognised early because only part of the U is visible.

### Pink-board hairpins, second drive 2026-12-22 (21:56): still failing

Recording `20261222-215650_car` + overhead video. The camera sees each hairpin 2-3 s ahead (the line bends
60-90 deg at 7-9 h), but the corner detection flickers (beyond `corner_preview`, then the line near the car
already points into the bend), the wheel sits at 70-80 % for ~1 s inside the bend, and full lock is released
after ~100 deg on the gyro (~130 deg real) because the line ahead looks straight. The car's full-lock circle is
about the hairpin's own radius, so it only fits from the outside of the road. Quick fixes (exit only when the
line is within 15 deg; bends measured from the car's heading; a wide aim from the current detector) were worse
in the simulator or in the replay and were reverted. A planned, latched hairpin manoeuvre is described in
CLAUDE.md ("NEXT"); not built, because the race track has no hairpins.

## Race track (2026-12-23): the car drives it

A new, easier pink track (a rounded loop with S-bends, no hairpins; faint pencil lines of an older drawing
still on the board), probably close to the race track. Recording `20261223-151018_car`, two overhead videos.
Code as on branch `fix/video-latency` (commit `8d04852`).

| Run | Limit | Duration | Result |
|---|---|---|---|
| 1 | 30 % | 30 s | left the board after ~22 s (see below), ~0.6 laps |
| 2 | 50 % | 60 s | clean, ~3.6 laps/min (from the camera gyro: 983 deg / 0.75 / 360; to confirm by counting laps on the overhead video) |

Whole recording: 3151 frames, dashed line found in 70 % of them (edges 16 %, hold 11 %, lost 3 %), 8 ms per
frame, no reverse, no watchdog stops. The car ignores the faint pencil lines.

Replay of run 1 (exact replay, wheel within 1 % of the recording): a right turn was committed at full lock
("in the bend", 58 deg), then the detected line ran along another stretch of road and the board edge and
looked like a U: "HAIRPIN LEFT 100 deg" -> committed full lock left -> off the board. In run 2 the hairpin rule
never fired (only normal corner / sharp-turn rules: 29 right, 13 left). **One run each, so no conclusion
yet** (team decision: no algorithm change until more track runs). Candidate if it repeats: switch the hairpin
rule off for a track without hairpins (`[control] hairpin_deg = 0`).

### Second easy-track session (2026-12-23, 17:59, `20261223-175946_car`, plan off)

| Segment | Limit | Until it failed | Laps (gyro estimate) | What happened |
|---|---|---|---|---|
| 13.9-28.2 s | 50 % | ~12 s | ~1.0 | after a right turn the line went HOLD (frozen); SHARP LEFT committed on it, full lock left, off the board |
| 37.0-63.9 s | 30 % | ~24 s | ~0.6 | phantom bend in EDGES mode, "HAIRPIN LEFT 110 deg", full lock left, off the board |
| 81.6-123.8 s | 40 % | ~38 s | ~2.0 (~3.1/min) | ran wide off the board edge in a right turn, then stood still |

So the hairpin rule failure of run 1 above **repeated**: the same false "HAIRPIN LEFT" at 30 % in both sessions, and
these were the only two times that rule committed a turn on the easy track. In exact replay with
`hairpin_deg = 0` both false turns disappear (wheel stays ~62-73 % right, following the dashes); what the car does after that needs
a drive. Over both sessions: 1 clean 60 s run, 4 segments that left the board. Not reliable enough yet.

## Conclusions (so far, 2026-12-23)

> Older state, kept as history. The final conclusions are in [conclusions.md](conclusions.md).

- **What works:** the same pipeline (bird's-eye lane detector -> pure pursuit with corner rules -> UDP) runs on
  recorded videos, in the simulator and on the real car, at 7-9 ms per frame. On the race-like track the car
  drives autonomously at a 50 % limit, ~3-4 laps per minute, which meets the pass criterion (one lap < 60 s)
  and the team goal. It is not reliable yet: one of two 50 % runs left the board after ~1 lap.
- **What mattered most on the real car** (each found from recordings, not from the simulator):
  1. camera model per car (horizon, focal) - without it the line was not found at all;
  2. throttle minimum and steering dead zone per car - otherwise "the steering does not work";
  3. video delay: OpenCV ~470 ms -> separate ffmpeg process 225 ms;
  4. turning at full lock early and holding it through the corner (the line alone gave ~80 %), released by
     the angle turned (camera gyro), not by a timer;
  5. never crawling in turns (at 18 % the car stalled; at the limit it turns ~55 deg/s).
- **What does not work yet:** tight hairpins whose radius equals the car's tightest circle (pink board 1).
  They need a planned outside entry; the camera sees only part of the U.
- **Simulator:** essential for building the pipeline and for safety tests, but it did not predict the
  hairpin problems; at the track, replaying recordings (seconds) was a better check than simulator benchmarks
  (minutes).
- **Process lesson:** one run is not evidence; compare against a baseline, change one thing at a time, and
  record every run (original + overlay + CSV + overhead phone video).

### Planned hairpin manoeuvre (2026-12-23, evening)

`[control] plan_hairpins = true` (off by default: the race track has no hairpins). The big bend must be seen in
4 of 7 frames (no flicker) -> the plan is latched and its distance counted down (speed x time, so it works
when the line drops out) -> approach 0.8 h on the outside -> full lock 1 h before the bend -> hold until at
least ~60 deg turned AND real dashes (not the edge fallback) run straight ahead. Replay of the hairpin drive:
the plan latches 2-4 s before each hairpin, turn-in ~1 s earlier than before. The visible angle does not tell
a U from a 90 deg corner (both 60-99 deg seen), so the plan also acts on ordinary sharp bends; their hold then
ends on the straight dashes. Only a car test on the hard board can say if it works (replay is open-loop).

### First drives with the plan (2026-12-23, 17:56-18:00, hard track = rounded rectangle, 90 deg corners)

`20261223-175629_car` (plan on, 30 %): the plan acted on ordinary 90 deg corners and held full lock far too
long (one corner 170 gyro deg, ~225 deg real): "real dashes straight ahead" showed up after ~27 deg, but the
minimum turn (45 gyro deg) did not allow the exit yet, later the dashes were gone. Once it turned in right
while the line just ahead pointed 70 deg left. `20261223-175805_car` (plan off, 40 %): the old hairpin rule
saw a "180 deg hairpin" in a corner and held full lock for 24 s. Changes: planned turn may end after ~20 deg
when real dashes run straight; the plan replaces the old hairpin rule; turn-in is cancelled when the line
just ahead runs the other way. Replay can only check the first decision of each turn (open loop) - to verify
on the car (`run_car.py --hairpins`).

## Turn planner (2026-12-23, night): why the turns were late, and the rebuild

### What the four evening drives showed (`20261223-182710_car` + 4 overhead videos, old rules)

| Board | Limit | Result |
|---|---|---|
| easy pink | 40 % | ~3 laps, ~16 s per lap, onto the outer line in the same corner every lap |
| easy pink | 50 % | off the board after ~14 s: SHARP LEFT locked on a frozen HOLD line (second time that day) |
| white | 40 % | ~2.5 laps, ~15 s per lap, then lost the line, backed up 3 s and stopped |
| pink with hairpins | 40 % | circled at the first hairpin |

The overhead videos were lined up with the recording, so the detected line could be laid on the real track.
**Root causes:** (1) one camera height is ~3.2 cm, not 4 cm: corners looked 6-8 cm farther than they were, so full lock came
~7 cm late (median of 9 corners); (2) every rule looked at one frame, but a corner is seen only in some frames
and is then hidden under the camera; (3) the "edges" guess and the frozen "hold" line steered the car.

**The measured car:** full-lock circle radius right ~11.8 cm (3.7 h), left ~17 cm (5.3 h, only two turns measured);
0.28 s from a command until the camera shows it; ~56 cm/s at Speed 100 %; the camera gyro reads ~0.82 of the real turn.

### The planner (`src/control/planner.py`)

Remember the line and move it with the car -> predict where the car is when the command arrives -> imagine 585
ways to turn the wheel on the car's real circles -> take the one that stays closest to the line. No corner,
hairpin or sharp-turn rules. In corners the solid lines correct the remembered line; the dashes on the floor
also measure the real speed. It takes ~6 ms per frame.

### Simulator with the measured car on the real boards (`benchmark_car.py`)

With the old rules this simulator fails like the real car did (easy board: runs wide at 40 %, off the board at 50 %).
A run is 60 s for the planner, 30 s for the old rules; start points not used while building it:

| Easy board | Turn planner | Old rules |
|---|---|---|
| 40 % | 8/8 finished, 5.0 laps/min, 0.1 % of the time outside the road | 4/4, 4.8 laps/min, 4.8 % outside |
| 50 % | 8/8 finished, 6.3 laps/min, 0.1 % outside | 0/4, 12 % outside |
| 60 % | 4/4 finished, 7.6 laps/min, 0.2 % outside | - |

- Measurements wrong by 10-25 % (camera height, radius, delay, speed, gyro; `--wrong`): at 50 % 44/44 runs of 14 s finished (these
  start points were used while building it), at 60 % 30/33 runs of 20 s. Worst cases: wider turning circle and longer delay.
- Tracks it was not built on (course, oval, square, 4 random; 50 %, 25 s): 14/14 finished; old rules 12/14.
- **Board with hairpins: still 0/10.** The hairpin is about as tight as the car's circle.
- With a perfect line instead of the camera: 44/44 and never outside. What limits it is seeing the line, not the planning.
- Tried and dropped (no gain or worse): extending the line dash by dash (14/44), using the solid lines in every
  frame (28/44), cutting "hooks" off the remembered line (8/44), slowing down when little of the line is known (34-37/44; 38/44 without).

### Check on the real drives (the planner reads the recording, it does not steer it)

Remembered line vs the real track on the overhead videos, up to 9 h (~29 cm) ahead: median error 0.9-1.5 cm on the easy board at 40 %
and 1.0-1.7 cm at 50 % (90 %: at most 4.8 cm). The camera's line alone, in frames without dashes: 2.6-4.8 cm. On the hairpin board the
median is 1.3-1.6 cm, but 10 % of the points are 6-10 cm off. The speed it measures from the dashes is 0.98-1.03 of the expected one.

**Not driven on the real car yet.** A recording cannot show how the car reacts to the new commands.

### First drives of the turn planner on the real car (2026-12-23, 19:43, `20261223-194351_car`)

One recording, 299 s, planner on. Laps = turning of the camera gyro x 1.22 / 360, not yet checked on an overhead video.

| Time in the recording | Board | Limit | Result |
|---|---|---|---|
| 94.9-156.5 s (frames 1862-3403) | easy pink | 40 % -> 50 % after ~30 s | **62 s without a stop, ~5.5 laps, never lost the line, no reverse**; 12-13 s per lap at 40 %, ~9.5 s at 50 % |
| 181.8-245.5 s (frames 4035-5627) | white | 50 %, then 40 % | ~3.5 laps, backed up at 190.0 and 192.8 s, lost the line at ~244 s and ended off the board |
| 257.0-287.9 s (frames 5915-6687) | hard pink (hairpins) | 30 % | ~0.3 lap, then picked up by hand |

- The easy-board lap times match `benchmark_car.py` (5.0 laps/min at 40 %, 6.3 at 50 %). Old rules the same evening: ~16 s per lap at 40 %, off the board at 50 %.
- One good run on one board is not proof yet. Whether the car stayed between the solid lines needs the overhead video.
- Full circles by hand at 60 % on the floor (41.8 s right, 49.8 s left): 360 deg right in ~3.3 s, ~335 deg left in ~3.2 s. The two sides look
  **almost equal**, but the planner assumes a much wider left circle (5.3 h vs 3.7 h, from two turns). Measure on the overhead video.

### Overhead videos of these drives, and the hairpin fix (2026-12-23, night; branch `fix/line-memory-hairpins`)

**Easy board (video 19.53.20, 61 s):** ~5.3 laps, never touched by hand. But the car is over the outer solid line in the three sharp
right corners on almost every lap (never completely outside), most at 50 %. So "stayed on the road" is not true yet.

**Turning circles (videos 19.45.04 left, 19.45.06 right, by hand on the floor):** radius 2.10 and 2.11 car lengths, so about equal.
`turn_radius_left` stays 5.3 for now: on the hairpin board 5.3 was not worse in the simulator, and the car has to confirm it.

**Hairpin board, what broke:** with a perfect line instead of the camera the planner finished 6/6 with 0 % outside the road, so the
steering is good enough. In the hairpin the camera sees almost nothing; coming out, the outer solid line is visible again, but
*ahead of the end* of the memory. `_follow_solids` only used lines *beside* the memory, so the memory ran out and the car took the
neighbouring road. Fix: `_bridge_to_solid` lets the remembered bend go on up to `memory_gap` (6 h) and accepts a solid line that runs along
it half a road away. Also, only the wrong start of a seen line is cut off (`memory_trim`), not believed.

Simulator, 20 s runs (about one lap), both circles 11.8 cm, start points not used while building the fix:

| Board, limit | Before | After |
|---|---|---|
| hairpins, 30 % (36 runs) | 24/36 | **34/36** |
| - clockwise (as driven on 2026-12-23) | 9/18 | 17/18 |
| - counter-clockwise | 15/18 | 17/18 |
| hairpins, 40 % (12 runs) | 8/12 | 11/12 |
| easy, 50 % (20 runs) | 20/20 | 20/20 |
| white, 40 % (8 runs) | 8/8 | 8/8 |

- **If the left circle really is 17 cm the hairpin board still fails** (3/12 -> 4/12).
- Tried, no gain: longer or shorter plans, less cost for full lock, slower turns, using the road's width, a cost for unknown road.
- **Not driven on the car yet.** The simulator is too kind: it finishes the white board, the real car did not.

**White board, why it leaves at the top-left corner:** the dashes are in view, but they are ~2 h apart (the detector expects 1.4 h). When one
is missed the detector gives up the chain and guesses half a road beside the solid line, and there the road is wider, so the
guess is too far out. Correcting the memory with single dashes was tried: better in one corner of the recording, worse in another, no gain in
the simulator, so it was left out. Open.

### Drives with the hairpin fix, and the white board cause (2026-12-23, 20:49, `20261223-204941_car`)

| Frames | Board (limit 40 %) | Result |
|---|---|---|
| 428-1391 | easy pink, clockwise | 38.6 s without a stop, ~3.2 laps (camera gyro), stopped by hand |
| 1740-1990 | white, clockwise | left the board at the right-hand corner |
| 2316-2415 | white, counter-clockwise | crossed the outer line at the first left-hand corner |
| 2919-3268 | white, clockwise | left the board at the same right-hand corner as the first try |

The hairpin board was not driven.

**Cause of the right-hand corner (replaces the explanation of the section above):** the dashes of the white board are 1.8-2.4 h long. The
detector took marks up to 1.8 h as dashes and marks from 2.5 h as solid lines, and threw away everything between. So it lost the
dashes in full view and guessed from the outer line; just before the corner the car steered left (27 %) instead of right.
Fix: `dash_max_length` 1.8 -> 2.5. Detector on the recordings, before -> after:

| Recording | Dashed line found | Sideways jumps > 0.7 h |
|---|---|---|
| white, the three tries (615 frames) | 49 % -> 89 % | 24 -> 1 |
| white, 19:43 drive (1435) | 33 % -> 65 % | 77 -> 38 |
| easy pink, both drives (2504) | 84 % -> 84 % | 27 -> 27 |
| hairpin board (772) | 45 % -> 50 % | 5 -> 5 |
| course videos 4, 6, 8 (boards), 9 (mat) | unchanged (+-0.2 %) | 57 -> 59 |

Same pictures through the planner: in both right-hand failures it now asks for 87-100 % where the car had 20-33 %.
**The left-hand corner (counter-clockwise) is not fixed:** the planner gives the same commands as before. Open.
Measured while driving: delay + lag ~0.3 s (file: 0.28), left turns 0.74-0.88 as strong as right (file: 0.70); not changed.
**Not driven yet, and not checked in the simulator.**

### White board passed, hairpin board not (2026-12-23, 20:59, `20261223-205957_car`, limit 30 %)

| Frames | Board | Result |
|---|---|---|
| 3083-5028 | **white, clockwise** | **78 s, ~3 laps of ~26 s, stopped by hand.** Overhead video (21.05.27, 52 s): two full laps, never on a solid line |
| 2394-2736 | white, counter-clockwise | left the board at a left-hand corner |
| 315-1455, 1728-1895 | hairpins, counter-clockwise | off the board at the first left-hand hairpin, both times |
| 5309-6750 | hairpins, clockwise (video 21.05.16) | right-hand hairpin passed on the outer line; the left-hand corner after it missed, on to the neighbouring road |

So `dash_max_length` 2.5 fixed the white board clockwise. The easy board was not driven with it.

**The car almost stands still in hard turns at 25 %.** At a limit of 30 % the planner slows to 25 % at full lock. Turning measured with the
camera gyro x 1.22 over all drives of the evening (pictures taken after the lock was held 0.6 s):

| Full lock at | Right | Left |
|---|---|---|
| 25 % | 15 deg/s | 9 deg/s, 45 % of the pictures below 6 deg/s |
| 33 % | 50 deg/s | 53 deg/s (24 pictures only) |

The planner expects ~67 (right) and ~47 (left) at 25 %. The simulator had no such braking; it has it now (`[sim] turn_drag`, on in `benchmark_car.py`).
**Not proven to be the cause of the hairpin failure:** with the braking the simulator still drives the board at 30 %.

Simulator, hairpins clockwise, 8 runs of 20 s, limit 33 %:

| Left circle | Turns at 27 % (as now) | Turns at 33 % (`--turn-min 33`) |
|---|---|---|
| 11.8 cm | 8/8, ~0.6 lap | 7/8, ~0.9 lap |
| 17 cm | 5/8 | 1/8 |

No clear winner, so `plan_turn_min` is off by default; compare on the car. What decides is the real left circle, still not measured well
(floor by hand: equal to the right one; while driving 0.74-0.88 as strong).

Tried and dropped: correcting the remembered line with the speed told by the gyro (sim 11/12 -> 10/12, outside 0.2 -> 5.3 %); measuring the speed
from the floor picture (said "standing" while the car drove straight at 40 %).

### Hairpin board: measured circles and slower replacement of the memory (2026-12-24, `20261224-171828_car`)

**Turning circles at 33 % on the board**, filmed from above, every frame registered to one picture, scale = road width 12 cm (rear axle):
**right 11.6 cm, left 16.7 cm**. The car's file (11.8 and 17) is right; "both equal" from the floor video of 2026-12-23 was wrong.
Both turn ~55 deg/s, so the car is slower in the right turn (11 against 16 cm/s; straight ~18 expected).

"Full lock" sends the bytes 0x40..0xC0, copied from the course's example; the byte allows 0x00..0xFF. `run_car.py --steer-range N` tests whether
the car turns tighter with more. Not measured yet.

**The car can drive this board:** with a perfect line the simulator (these circles, braking in turns) finishes 8/8 clockwise. The memory was the
problem: after a left-hand corner it was still right, but the dashes of the next road, seen for 5 frames, replaced it.
`memory_jump_frames` 5 -> 25 (one second). Simulator, limit 33 %, clockwise, 26 s, start points not used for tuning:

| | 5 frames | 25 frames | 40 frames |
|---|---|---|---|
| hairpins 33 % (starts 1000-1022) | 2/12 | 9/12 | - |
| hairpins 33 % (starts 1100-1122) | 5/12 | 10/12 | 11/12 |
| hairpins 36 % (starts 1100-1122) | - | 10/12 | 11/12 |
| easy 50 %, white 40 % | - | 12/12, 6/6 | 12/12, 6/6 |

25 and not 40: on the real recording of today 40 left the car without any line more often (11 against 3 of 481 pictures).
On the recorded good drives the easy board is unchanged and the white board changes the wheel clearly in 2.9 % of the pictures.
**Not driven yet. It does not explain the failure of 2026-12-23 (frames 5309-5780): there the memory was not replaced.**

Tried and dropped: `--turn-min 33` on this board (33 % in turns: 5/12 -> 1/12 in the simulator), telling the planner about the braking in turns,
a longer guessed bend (`memory_bend` 3 and 5), keeping the end of the memory in the hairpin.

### Hairpin board on the car with `memory_jump_frames` 25: still fails; `--swing` (2026-12-24, `20261224-174812_car`)

Clockwise, `--max-speed 36`. First try (frames 310-781, filmed from above): through the right hairpin, out of it over the outer line, back on the
road just before the left corner, corner missed, onto the next road, off the board at its next left corner. No full lap.

Cause: the car entered the hairpin on the middle line. Its circle (11.6 cm) is 3 cm larger in radius than the bend (8.6 cm), so it comes out
~6 cm too wide, on the outer line. The planner looks 8 h (25 cm) ahead, the hairpin is 27 cm long: it cannot know that a wide entry pays.

`--swing H` (`plan_swing`, **off by default**): the straight before a bend tighter than the car's circle is moved up to H to the outside.
Geometry check without pictures (not the simulator): see the table in the next section; the first version of it assumed a too long straight between
the hairpin and the left corner and was too optimistic. A longer look ahead (`plan_length` 12, 14) was worse. Replay of the failed entry: it starts
steering out at frame 345, 1 s before full lock.
**Not simulated (track rule).** On the easy and white boards it would act in 20-25 % of the pictures, so do not use it there untested.

### `--swing 1.2` on the car: no lap, the circles are the limit (2026-12-24, `20261224-175705_car`)

Clockwise, `--max-speed 36`, three tries, filmed from above:
1. (frames 85-701) Enters the hairpin from the outside, leaves it on the outer line (before: over it), still misses the left corner, next road, off the board.
2. (1347-1540) Still held to the outside when the bottom right corner came, went straight on and off the board.
3. (1840-2115) Top hairpin: seen late, steered out (Wheel 0 at frame 1968) when it should have turned in; off the board.

So it helped a little once and hurt twice. **Do not use `--swing` now**; if it is used again it must not start this close to a bend.

Geometry with the real ~3.5 h (11 cm) between the hairpin and the left corner, perfect line, largest distance from the middle line (cm; the car's
side reaches the solid line at ~3, its centre at 6), bend seen 9 h ahead, hairpin / left corner:

| circles right / left | without swing | with swing 1.2 |
|---|---|---|
| 11.6 / 16.7 (now) | 6.4 / 8.4 | 5.2 / 7.5 |
| 11.6 / 11.6 | 6.2 / 7.3 | 4.7 / 5.9 |
| 10 / 10 | 2.8 / 3.6 | 2.0 / 2.8 |
| 8.6 / 8.6 | 1.8 / 1.9 | 1.9 / 1.8 |

This is a simple model, and it is stricter than the simulator, which got around with a perfect line (8/8, 2.6 % of the time outside). Both agree
that the board is at the edge of what the car can do now. Circles of ~10 cm would make it easy: measure `--steer-range 96`, then 127.

### `--steer-range 96`, left circle: not usable (2026-12-24, `20261224-182300_car`)

Full left at 33 % on the board for 12 s (frames 869-1171), filmed from above: about 25 cm driven and ~27 deg turned, so ~2 cm/s on a circle of
~50 cm. With the normal range the same day: 16 cm/s, 16.7 cm. In the air the front wheel also moved clearly to the right but hardly to the left.
Two possible causes, not separated yet: an almost empty battery, or the byte 0x20 being too far for the left side (steering motor blocked).
Next: charge, then the left circle with the normal range, then with 96. Until then keep the normal range; the car's file is unchanged.

### White board clockwise at 40 % (2026-12-24, `20261224-184744_car`)

18.5 s without a stop (frames 520-982, stopped by hand), first drive here with `memory_jump_frames` 25: one full lap in ~14.5 s, filmed from above.
Between the lines everywhere except the right end of the board, where the car was on the outer line for ~1 s (video 10.1-11.0 s) and came back
by itself. At 30 % (2026-12-23) it was never on a solid line. One lap only: repeat for a full minute.

### `--steer-range 96` with a charged battery: the circles stay the same (2026-12-24, `20261224-191110_car`)

Driven by hand at 33 % on the hairpin board, filmed from above, same method and scale as before (rear axle):

| | normal range | `--steer-range 96` |
|---|---|---|
| left | 16.7 cm | 15.7 cm (full circle, spread 0.7) |
| right | 11.6 cm | 11.2 cm (1.5 circles, spread 0.5) |

The differences are about as large as the measuring error, so the steering is already at its mechanical limit with the normal range. The crawling at
18:23 did not come back after charging: it was the battery. The recording does not store the steering bytes; 96 is what was planned for this drive.
The hairpin board would need ~10 cm. (Corrected below: a path exists with the present circles.)

### Hairpin board: a path exists, but the bends must be known earlier (2026-12-24, calculation only, not driven)

The final competition is on this board, so it stays the goal. Calculated on the board's real shape, clockwise, circles 11.6 / 16.7 cm. "Distance" = car
centre to middle line; the car's side reaches the solid line at ~3 cm, its centre at 6 cm.

- **Best possible path** (search over position, heading and gradual steering, whole lap known, no delay): at most 3.4 cm, none found within 3.0 cm.
  So the board can be driven with the centre well inside, but the car's side touches the solid line.
- **Planner in a closed loop** (perfect line, delay 0.28 s, slower in turns, limit 36 %, 2 starts each), largest distance in cm:

| planner | line seen | first hairpin | left corner after it | second hairpin | time with the centre outside |
|---|---|---|---|---|---|
| now | 8 h | 5.3 | 6.3 | 7.0 | 4.7 % |
| now | 14 h | 5.2 | 6.3 | 6.8 | 4.0 % |
| `--swing 1.2` | 8 h | 4.2 | 5.3 | 7.6 | 5.1 % |
| `--swing 1.2` | 14 h | 1.9 | 3.9 | 5.9 | 0 % |

- Seeing further helps only together with a wide entry, and the wide entry helps only when the bend is known early. That fits the car, where
  `--swing` with the present view started too late.
- A search over whole sequences of steering (several versions) was not better than the present planner with the present view: dropped.
- With a perfect line every run finished the lap. The car does not, so on the car the seen / remembered line is part of the failure, not only the circles.
- Options: a short back-up in the bend (only if reversing is allowed), or remembering the road from the previous lap (needs a first lap). The back-up is built, see below.

### `--back-up`: short back-up in a tight bend (2026-12-24, built and calculated, not driven yet)

Reversing, choosing the direction and touching the line are allowed in the competition. When the best forward plan leaves the middle line by more than
1.3 h (4 cm), the planner imagines short back-ups (1.5 / 2.5 / 3.5 h; wheel left, straight, right), plans forward again from the end of each, and takes the
best one only if it is at least 0.5 h better, 3 pictures in a row. Stop, back up, stop and turn the wheels, drive on. At most 3 tries without
progress. No corner rules and nothing about this board.

Calculation on the board's real shape (perfect line seen 8 h ahead, delay 0.28 s, limit 36 %, 3-4 starts):

| circles right / left | | laps | centre outside the road | time per lap |
|---|---|---|---|---|
| 11.7 / 16.8 cm | without | 4/4 | 4.8 % | 21 s |
| 11.7 / 16.8 cm | with | 4/4 | 0.9 % | 40 s |
| 13.4 / 19.2 cm (15 % wider) | without | 0/4 | - | - |
| 13.4 / 19.2 cm | with | 4/4 | 4.1 % | 47 s |

If the car really reverses at 0.7 or 1.4 x the expected speed it still works; at 0.4 x with the wider circles 2/3; if it does not move backward, 0/3.

**The car hardly reversed until now.** Image motion of the floor: at -30 % straight 0-0.5 h/s, on the hairpin board (`20261221-202519`, frames
1166-1236) nothing for 3 s; -40 % by hand 0-0.6 h/s. The course's reverse bytes give much less power than the same % forward. The car's file now has
`throttle_reverse_min` 0x78 / `_full` 0x58 = as strong as forward. To check on the car. This also makes the lost-line recovery stronger.

Replay of today's drives: on the hairpin board it would have started before the bends the car missed (`174812` frame 476, `175705` 468, 551, 1501,
1849); on the white board (`184744`, 485 frames) never. The image simulator was not run (car at the track).

### `--back-up` on the car: it backs up, but too late and too little (2026-12-24, `20261224-194751_car`, limit 36 %)

No lap. Filmed from above, car position followed on the board: it left the right hairpin over the outer line (~frame 1445), started the first back-up only
at frame 1529, already beside the road, went to and fro there for ~8 s, then crossed to another road and left the board. Two causes:
1. **Too late.** The back-ups were compared by the largest distance from the line, which contains the place where the car already stands, so no back-up
   looked better. Now: by how much of the plan is off the road (`plan_back_gain` 0.4 = 40 % less). Replay: starts at frame 1448, in the hairpin
   (`174812`: 418 instead of 476); on the white board still never.
2. **Too little.** Backward the car does only 0.27-0.48 of the expected distance (6 back-ups measured from above). `plan_back_pace` = 0.35.

New calculation with the camera's field of view, solid lines, noise and missing dashes (the first one assumed the line is always seen). Start points
on the bottom straight, 6 each, reverse speed 0.35: with back-up 6/6 laps (33 s, centre off the road 3.4 % of the time), circles 15 % wider 6/6 (38 s,
7.3 %). Without back-up 2/5 and 3/5. If the real reverse speed is 0.25: 5/6 and 2/6; 0.5: 6/6 and 4/6. Not driven yet with these values.

### Hairpin board: two laps in a row (2026-12-24, `20261224-200338_car`, `--max-speed 36 --back-up`, clockwise)

First laps on this board, with the corrected back-up (commit 94c8908). Filmed from above; every 6th frame registered to the board and the car's position
measured: **lap 1 28.2 s, lap 2 27.4 s, both without a hand on the car (2 laps in 55.6 s)**, with 7 back-ups. The recorded drive starts at frame 218; the
video begins at about frame 545.
- Car centre more than 6 cm from the middle line (= beyond the solid line) 14.5 % of the time, at most 8.4 cm: mostly after the bottom left hairpin
  (video 8-14 s and 38-41 s). Accuracy about 0.5 cm.
- End, third lap (frames 1912-1984): just before the top right corner the seen line hooked to the left for a few pictures (dashes joined to the solid
  line), the car steered left (Wheel 20-27 %), entered the right corner wide and left over the outer line. The lost-line recovery backed up and
  found the line again (frame 2048); then the drive was stopped.
- One drive only: repeat before changing anything. Candidate fix if it happens again: ignore a sudden hook at the far end of the seen line.

### Hairpin board, three more tries: light on the ink (2026-12-24, `20261224-201040_car`, same command)

1. Frames 162-1561: one lap (~34 s), then in the second lap over the inner solid line after the left corner, between two roads and off the top.
2. Frames 2028-2523: off at the bottom right corner, on the long straight's end.
3. Frames 2783-4163: off at the same corner, pushed back by foot at ~21-26 s (so not a valid lap), off again at the top.

Same cause at the bottom right corner every time: on the long straight the ceiling light shines on the ink, so the dashes look as bright as the board.
The detector found them in only 16-29 % of the pictures and offered the solid line instead; the car reached the corner without knowing the line.
`[car] min_line_contrast` = 20 instead of 40, only for this car's camera (dashes seen, % of the pictures; "on a solid line" stayed 0 everywhere):

| | 40 | 25 | 20 |
|---|---|---|---|
| straight, tries 1 / 2 / 3 | 16 / 20 / 29 | 43 / 64 / 69 | 52 / 78 / 87 |
| hairpin board, good drive | 43 | 66 | 73 |
| easy board | 96 | 96 | 96 |
| white board | 44 | 62 | 62 |

Course videos are not affected. The exit of try 1 (memory slipped to the strip between the roads after the left corner) is not solved separately.
Replay only; not driven yet.

### Hairpin board: three laps in a row, two minutes without a hand (2026-12-24, `20261224-202607_car`, `--max-speed 36 --back-up`)

With `min_line_contrast = 20`. Drive frames 339-3328 (120 s), stopped by hand on the board. Laps from the video above: **35.7, 40.8, 42.3 s**, 14
back-ups, never off the board. Centre more than 6 cm from the middle line about 18 % of the time, up to ~2-3 cm beyond the solid line (after both
hairpins, left corner, once the top right corner); seconds 4-10 not measured (phone moved, tracking failed). The bottom right corner, where the
three tries at 20:10 failed, was driven three times without leaving the road.
Slower than the drive at 20:03 (28.2 + 27.4 s, 7 back-ups): most time goes into extra back-ups on the road between the hairpins.

### Hairpin board: keeping the car's centre inside the solid lines (2026-12-25, calculation only, not driven)

Team rule from now on: a part of the car may cross the line a little in a bend, **the car's centre may not**. In the 120 s drive at 36 % the centre was
more than 6 cm from the middle line 17.8 % of the time (over 7 cm: 5.8 %, over 8 cm: 1.4 %), at the sharp corners and hairpins, partly while
standing before a back-up. Closed-loop calculation on the board's real shape, 4 starts each, `--back-up`; share of the time over 6 cm:

| Limit | reverse as measured (0.35) | same, circles 15 % wider | weaker reverse (0.25) |
|---|---|---|---|
| 36 % | 3.8 % | 7.5 % | 10.1 % |
| 33 % | 4.1 % | 10.1 % | - |
| 30 % | **0.6 %** | **3.3 %** | **2.0 %** |
| 28 % | 0.3 % | 1.1 % | - |

The lap time hardly changes (33 -> 34 s): fewer back-ups are needed. Next drive: `--max-speed 30 --back-up`.
Risk the calculation does not contain: at a limit of 30 % the turns are driven at 25 %, where this car nearly stood still on 2026-12-23. If it stalls: 32 %.
Tried and dropped: backing up earlier (`plan_back_from` 1.1 / 0.9, `plan_back_gain` 0.2: 6-7 %), `--turn-min 30` (3.3 %), more reverse power than the
limit (no clear gain).

### 30 % on the car: hairpin board and white board (2026-12-25)

**Hairpin board** (`20261225-131218_car`, `--max-speed 30 --back-up`, clockwise), measured from the video above (74 s of the 81 s drive):

| | 36 % (2026-12-24, 20:26) | 30 % |
|---|---|---|
| First lap | 35.7 s | 46.5 s |
| Centre more than 6 cm from the middle line | 17.8 % of the time | **3.5-3.9 %** (two measurements) |
| Largest distance | 9.0 cm | 7.1-7.4 cm |

The whole first lap stayed inside (at most 5.7 cm). Beyond the line once, about 1 cm for ~4 s, after the bottom left hairpin of the second lap.
Stopped by hand after ~1.5 laps, still on the board. The calculation expected 0.6 % and 34 s: the car is slower in turns than calculated, it did not stall.
**Speed for this board: 30 %** - one clean lap in under a minute; 36 % can give two laps, but the centre crosses the line often.

**White board** (`20261225-131441_car`, limit 30 %, no `--back-up`, clockwise): 110 s without a stop, 3 laps of ~34-36 s (from the on-board pictures).
In the first lap the solid line passed under the camera in the corner beside the chair (frames ~687-750), so the car was over it there; this was not
filmed from above. The filmed lap (40 s) stays inside. New line contrast 20: dashes seen in 89 % of the pictures.
The easy board was not driven with the new contrast.

### 50 % on the car, and two ideas: slow before the bend, enter wide (2026-12-25, `20261225-132937_car`, `--max-speed 50 --back-up`)

- **White board** (frames 129-1976, filmed from above): first try one lap, then off the board in the second. Second try ~45 s without leaving the board,
  laps of ~10.8 s (~5.5 laps/min; 30 %: ~35 s). The car's centre was on or slightly over the outer line at the top and at the lower left in most laps.
- **Hairpin board** (frames 2262-3055, on-board pictures only, one try): back at the start after ~23 s, but it had left its road in between, and it drove
  off the board at the first hairpin of the second lap. Not usable for a race.

Slowing before a bend already exists: the speed drops when the plan for the next ~4.5 h contains a strong turn, but only to 83 % of the limit
(50 -> 41.5 %). Entering wide exists as `--swing` (off). Both tried in the closed-loop calculation, 8 starts, real reverse 0.30:

| | circles as measured | circles 15 % wider | lap |
|---|---|---|---|
| 36 %, as now | 8/8 | 4/8 | 32 s |
| 50 %, 30 % in bends, slowing 7 h before a bend | 8/8 | 4/8 | 31 s |
| the same + `--swing 1.0` | 7/8 | 4/8 | 28 s |
| 50 % as driven (4 starts) | 2/4 | 0/4 | 24 s |

Earlier slowing makes 50 % as reliable as 36 %, but not faster in a way that matters, so it is **not in the code**: the time goes into the bends and
back-ups, not the straights. With `--swing` the lap is shorter in the calculation only; on the car it hurt twice (2026-12-24, without back-ups).

### White board, five laps in a row, and a printed mat (2026-12-27)

**White board** (`20261227-174219_car`, limit 45 %, clockwise): 64 s without a stop, no reverse command. Laps from a phone video taken from the side:
12.1, 11.9, 12.1, 12.3, 12.7 s = **five laps in 61 s**. The car was found by its colour in every fourth picture of the phone video; its turns
match the turns seen by the car's own camera (correlation 0.975, constant offset 3.0 s), so both videos can be shown side by side.
Between the lines in the 20 pictures checked by eye (four places in every lap), close to the outer line at the right end; not measured in cm.
Dashes seen in 93 % of the pictures, 11 ms per picture.

**Printed mat** (`20261227-180039_car`, limit 36 %, `--back-up`): not usable. Off the line after a few seconds, put back by hand several times, six
back-ups in 48 s, dashes seen in 53 % of the pictures. The floor type also flickered between "mat" and "board".

**Laptop:** on an almost empty battery (22 %) a picture of the hairpin board took 52 ms (median, replay) instead of 10-18 ms: too slow for 25 pictures/s.
Race with the laptop plugged in or full.
