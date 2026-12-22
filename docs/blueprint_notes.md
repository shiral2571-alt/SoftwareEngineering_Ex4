# Notes from a friend's "autonomous RC racer" blueprint (summary, 2026-12-22)

A classmate whose car laps our pink board in ~15 s at 80 % shared a design document (PDF, kept on Raz's
laptop only). These are the points relevant to us, in our words, and where we stand. Reference only.

| Idea | Status in our code |
|------|--------------------|
| Low-delay video: ffmpeg subprocess, 640 px, nobuffer/low_delay, `-fps_mode passthrough`, stderr to DEVNULL, newest-frame slot | Done (`src/car/video.py`, 225 ms on our car) |
| Measure the car: wheelbase, camera height, L/R full-lock circle diameter, speed at 30/60 %, min moving throttle, steering trim, glass-to-glass delay | Mostly done (`cars/*.toml`, check_car tests); L/R circle on the mat still to measure |
| Keep real-car and simulator parameters separate | Done (per-car files, `[sim]` section) |
| "Opaque wall" mask: find solid borders first, ignore everything beyond them (other loops, signs, clutter) before looking for dashes | Not done - next vision candidate (our detector sometimes jumps to a neighbouring road) |
| Dash chaining with >= 2 real dashes before trusting a heading | Partly (dash chains; EDGES fallback can mislead at hairpin exits) |
| Several-frame vote on the driving intent (straight / turn / full lock) so 1-2 noisy frames do not flip it | Not done - needed for the hairpin plan (our corner detection flickers) |
| Turn queue + full-lock HOLD through the corner, even with no dashes; release only on confirmed straight exit (>= 2 dashes), yaw already aligned, opposite S-bend, or inner border too close | Partly (committed turn + gyro); our release is too early in hairpins |
| Racing line: approach on the outside (~0.25-0.32 lane width, only if the outer border is visible), turn in, hug the inside, unwind on exit | Not done - the core of the planned hairpin manoeuvre |
| Turn in one latency period early (distance = speed x delay) | Partly (`corner_lead`) |
| Corner speed cap (~45-55 % on indoor mats) + small throttle boost at full lock against tyre scrub | Partly (turn_speed); no scrub boost |
| Lost line: reverse until >= 2 dashes, escalate, safe stop after repeated failures | Partly (reverse straight, then stop) |
| Diagnostics CSV per run (near/far error, bend metric, state, steering, speed) | Not done - we use offline replay instead |
| Test ladder: bench test, static vision check on the track, one slow lap, then ramp speed | Use this order at the track |
