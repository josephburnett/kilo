# The walk: the next floor try

What to do the next time Kilo walks (remote key C4, as before), what to
watch, how to stop him, and how to tell whether he walks straight. Write
what you saw in [walk-trial-results.md](walk-trial-results.md); "don't
know" is a fine answer. The design and its numbers are
[walking-and-balance.md](walking-and-balance.md) sections 16 and 17.

**What the walk is.** The way a cat walks slowly: one leg at a time,
always in the same order (left back, left front, right back, right
front), so he always has at least three feet on the floor. Since boot 19
(2026-12-01) it is the movement engine's walk, whose look you liked;
the crawl (B4) and the trot (A4) are the engine's too. On boot 19 all
three turned left: the walk about 6 to 7 degrees a second, so over 2 m
he would turn round almost completely.

**What changed since boot 19: the heading hold.** Walking with no steer
asked, he now keeps the direction he started in: his gyro (the sensor on
the board that feels him turn) tells the mind how far he has turned,
and the mind makes his steps a little longer on the side he is turning
toward and shorter on the other, slowly, over about two seconds. It
learns how much he needs, and the next walk starts from that. The gaits
look the same, except that the steps on one side may be visibly shorter
(on boot 19's numbers the right side's, perhaps by half). In the
computer's simulation (not tried on Kilo) a body that turned 3 to 5
degrees a second went straight within half a degree a second. Design:
[walking-and-balance.md](walking-and-balance.md) section 17.

## Before you start

- The mind on Kilo must be a build with the heading hold. Claude tells
  you when it is there.
- A charged battery.
- **A clear, flat, hard floor at least 2.5 m long, with a straight line
  on it**: the edge of a floorboard, a tile joint, or a strip of tape
  stuck to the floor. This is for judging "straight".
- A phone for a video, if you like (from behind him is the most useful
  view for straightness; from the side for the rocking).

## The try

1. Put Kilo at one end of the line, his body along it, the line running
   under the middle of his belly from tail to nose. Check from above
   that he points along it. Switch him on: his eyes stay dark until he
   is ready, then turn steady green (`docs/signals.md`); keys work from
   then on.
2. **B6**: he stands. Check again that he still points along the line;
   nudge him straight if not.
3. **C4**: he walks forward at the default speed. Do not steer.
4. Let him walk about 2 m (about 35 seconds at this speed). Watch from
   behind him, looking along the line.
5. **B6** to stop him.
6. Note how far the middle of his body is from the line, left or right
   (a ruler across the line), and which way his nose points: along the
   line, or turned left or right (roughly how much: a little, about
   10 degrees, more).
7. Carry him back to the start, line him up again, and do it once more
   at the top speed: **C4**, then **B7** once (C4 starts at level 4 of 5,
   B7 takes him to 5 in a second or two), 2 m, **B6**, note the same two
   things.
8. If you like: once more at the default speed, and after about 1 m press
   **C6** once (steer right): he bends right; a few seconds later press
   **A6** once (back to no steer): from then on he should walk straight
   in his new direction. Note whether he did.
9. If you like, the same 2 m with **B4** (the crawl, slow: about 90
   seconds) and with **A4** (the trot, quick: stop him well before the
   end), noting the same two things.

Take as long as you like between the steps; nothing is waiting on a timer.

## How to stop him

- **B6** stops him: his foot in the air comes down where it is, he is
  still within about a second, then he squares his legs and stands.
- **C7** (freeze) stops him the same way and then ignores everything but
  B6 and A7.
- **Picking him up is fine**, at any moment: the walk ends on its own.
- The distance guard stops him by itself if something is close ahead.
  Do not count on it for the end of the floor: stop him with B6.

## What to watch for

- **Does it still look like the walk you liked?** If it looks worse,
  jerkier, or he seems to surge forward and back, say so: that is the
  sway, and it can be made smaller.
- Does he rock from side to side more than on boot 19, the same, or less?
- Does a foot scrape or drag as it swings forward?
- **Straightness** (steps 6 and 7): how far off the line, which side, and
  where his nose points. Expect a small curve to the left in the first
  steps of the first walk while the hold learns, then straight. Even a
  rough answer (a little / a lot, left / right) helps: the gyro sees the
  turn, not a sideways slide.
- **Do the steps look lopsided?** One side's steps shorter than the
  other's is the hold at work; say if it spoils the look.
- Does the drift differ between the default and the top speed, or
  between the walk, the crawl and the trot?
- Claude reads from the recording how much correction each gait needed
  (the "walk heading" line: the own turn it learned, in deg/s); after two
  or three walks agree, that number goes into the model so every walk
  starts straight.

Write in the results file: the date, what you saw for each point above,
the distances from step 6, and where any video is.
