# Conclusions

Ex4, "The Amazing Race" (assignment item 11). The long version, with every drive, is in [results.md](results.md).

## In short

A laptop drives a mini RC car around a hand-drawn track using only the car's camera, with nobody steering.
**The minimum was reached: at least one full lap in under a minute, on all three boards we had.**

| Board | Best drive | Speed limit | Laps in one minute |
|---|---|---|---|
| Easy (rounded loop) | 62 s without a stop, ~5.5 laps | 40-50 % | ~5 |
| **White, 2026-12-27** | five laps in a row in 61 s (11.9-12.7 s each), 64 s without a stop | 45 % | just under 5 |
| White (S-bends) | ~45 s without leaving the board, ~10.8 s per lap | 50 % | not driven for a full minute |
| White, slower | 110 s without a stop, 3 laps | 30 % | 1 |
| **Hairpins** (the final) | two laps in a row, 28.2 + 27.4 s | 36 % | 2 |
| Hairpins, longest | three laps in a row, 120 s without a hand | 36 % | 1 |
| Hairpins, cleanest | one lap in 46.5 s, the car's centre inside the lines all the way | 30 % | 1 |

These are the best drives, not the average: on the same boards other tries left the track. Staying between the lines was measured from above
for the hairpin drives; on the easy board the car ran over the outer line in the sharp right corners, on the white board now and then.
On 2026-12-27 the car was between the lines in all 20 pictures we checked (four places in each of the five laps), close to the outer line on the right.

## How it works

1. **See:** the camera picture is turned into a view from above, and the dashed middle line is found in it.
2. **Remember:** the car keeps the line it saw a moment ago, so a bend that slides out of the picture is not forgotten.
3. **Imagine:** a few hundred ways to steer are tried in the computer, on the car's real turning circles; the best one is sent.
4. **Back up:** when no way to steer stays on the road, the car reverses a little and tries again.

Nothing about a specific track is written in the code. What is specific to a car is in one file per car (`cars/`).

## What we learned

- **The car limits us, not the picture processing.** A picture takes 10-18 ms, but a command shows its effect only 0.28 s later, and the
  turning circle is wider than the hairpins. Backing up solved what better steering could not.
- **Faster is not better.** On the hairpin board 50 % left the track in the second lap. The time goes into bends and back-ups, not straights.
  36 % is faster than 30 %, but the car's centre was beyond the line 18 % of the time instead of 4 %.
  So the speed depends on the board: 30 % on the hairpin board, 45 % on the white board (driven on 2026-12-27).
- **Measure, do not guess.** Reversing failed at first because the real car reversed at only a third of the expected speed. We saw it only when
  we measured it in a video filmed from above.
- **Light matters.** Ceiling light on the ink hid the dashes of one straight, and the car left the board there again and again. One
  setting (`min_line_contrast`) fixed it.
- **The simulator chooses, the car decides.** The calculation was right that 30 % crosses the line less than 36 %, but it promised a
  34 s lap and the car needed 46.5 s.
- **One good drive proves nothing.** The same code gave two laps in a row and, minutes later, left the board.

## What does not work well

- Hairpins are not reliable at every try, and the car's centre sometimes crosses the solid line by 1-3 cm.
- Left-hand corners are weaker (the left circle is 1.4 x the right one), so we drive clockwise.
- Printed mats are detected less well than hand-drawn boards. The one drive on a mat (2026-12-27, 36 %) left the line after a few seconds,
  and the car was put back by hand again and again.
- Settings are tuned by hand, from recordings and calculations. Automatic tuning (FR-30) was not built.
- After a change of lighting, car or battery the result can change. Always do a test drive first.

## What we would do next

- **Learn the track in the first lap** (an idea from a classmate): drive one slow lap, keep a map, then plan the next laps with it. In our calculation
  a perfectly known track made a hairpin lap about 17 % shorter; with a position error of 1.6 cm most of that gain was gone. It needs
  a better way for the car to know where it is, and time for a learning lap before the race.
- Enter hairpins wide, from the outer side. This needs the bend to be known earlier, so it fits together with the map.
- Automatic tuning, and more repeated drives per setting.
