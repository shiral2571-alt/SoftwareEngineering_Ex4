# Results

Measured results per stage. Re-run the commands to reproduce; numbers are from one laptop.

## Stage 2 – middle line + Wheel/Speed overlay on recorded FPV videos

Command: `python run_video.py "data/*.mp4" --no-show`

| Video | Track | Frames | Dashed line found | Any estimate (dashed / edges / hold) | ms / frame | Processing fps |
|---|---|---|---|---|---|---|
| 2026110811243200 | mat | 893 | 74.2 % | 96.5 % | 8.1 | 123 |
| 2026110811251900 | mat | 712 | 78.9 % | 99.4 % | 8.0 | 125 |
| 2026110811270800 | mat | 736 | 79.8 % | 100 % | 8.0 | 125 |
| 4 | board | 818 | 81.9 % | 99.8 % | 4.0 | 250 |
| 5 | board | 1501 | 75.0 % | 98.3 % | 3.7 | 270 |
| 6 | board | 595 | 66.4 % | 98.0 % | 3.7 | 268 |
| 7 | board | 899 | 85.2 % | 100 % | 4.3 | 235 |
| 8 | board | 1455 | 83.0 % | 97.9 % | 4.4 | 228 |

*demo1/demo2 are third-person phone videos, not FPV input; not listed.*

**Real time (NFR-1):** met. Processing takes 4–8 ms per frame (≥ 120 fps), well under the 40 ms
needed for 25 fps video.

**Detection rate (NFR-12, target ≥ 90 % per track kind):** not met yet. These numbers say how often a
line was *found*, not whether it was *correct*. Checking frames by eye:
- **Board (hand-drawn):** good when the car faces along the road. Most misses happen while the car is
  picked up, carried, or turned across the track, which is a large part of these sample videos.
  On sharp turns the chain sometimes follows a far stretch of the track instead of the near one.
  A hand-drawn **solid** line whose thickness varies can break into short pieces that look like dashes;
  the chain then sometimes follows the edge line instead of the center line.
- **Mat (printed):** noisier: heavy motion blur, a tilted camera, and white curb blocks and markings
  that look like dashes.

**Next improvements (stages 3–5):** a bird's-eye (inverse perspective) view, so dash sizes and angles
are true to the ground; checking that a dash chain has edge lines on **both** sides (only the
center line does); tuning against ground truth from the simulator; and a hand-labelled set of
frames to measure *correct* detection, not just *found*.
