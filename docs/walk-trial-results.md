# The new walk: floor try results

Runs of [walk-trial.md](walk-trial.md). Newest first.

## 2026-12-01, later: why boot 20's top speeds were not reached (no new run)

Boot 20's two readings below ("the feet pushed only about 60 mm/s at
72.5"; the crawl's feet 0.70-0.73 of its setting), looked into with the
engine's own solver on the laptop (the C++ code, no body)
**[simulation]** and the boot 20 log **[recording]**.

**The cause: the heading trim shortened both strides.** The heading hold
walks him straight by making the left side's stride longer than the
right's: at the learned -0.23 the left is 1.23 x the mean, the right 0.77 x.
The solver cut the longer side at the gait's longest stride (the walk 54
mm, the crawl 50) and shortened the other side with it, so the mean
stride, and the push, fell. At 58 mm/s the left stride was 54.2 mm, just
at the limit, so 58 was nearly reached; above it every extra mm/s was cut.
The solver, with the trim held at -0.23 **[simulation]**:

| setting (mm/s) | feet pushed, before | the log said (boot 20) [recording] | after the fix |
|---|---|---|---|
| walk 58 | 57.7 | 57-58 | 58.1 |
| walk 66.7 | 56.9 | | 64.5 (its top, below) |
| walk 72.5 | 58.4 | 59-60 | 64.5 (its top) |
| crawl 15.5 | 12.3 | | 15.2 |
| crawl 22.2 | 17.3 (0.78) | 15.5 (0.70) | 20.7 (0.93) |
| crawl 26.9 | 20.7 (0.77) | 19.6 (0.73) | (no longer a level) |

The crawl lost more on the floor than in the solver (0.70 against 0.78):
the trim learned there grew from 0 during the walk and swung about its
mean, and its weight waits were not the same as here; not separated
**[inferred]**. The weight-shift wait (the clock holding a lift until the
weight is over the other three feet) costs the crawl another 2-7 % at its
quicker cycles; it is not what the walk lost (no waits at 58). Not the
cause: leg reach (the walk's 54 mm is the stride the owner saw, not a
reach limit) and the speed itself (the timing said the asked speed).

**The fix (engine/gait.h timing()).** The timing now takes the trim: the
mean stride is kept short enough that the longer side fits the gait's
longest, and the cadence rises to keep the speed. The walk at 58 looks as
before (the same 10-tick swing, a 47.8-tick cycle against 48); the strides
at the speeds that worked are unchanged.

**The levels made honest.** With the trim Kilo needs, the walk's longest
stride and its quickest cycle top out at 64.6 mm/s of push and the crawl's
at 21.9: no level above 1 x can be reached in either without longer
strides or quicker swings than the gaits the owner likes. So the walk and
the crawl now have three levels each way, evenly spaced (0.4, 0.7, 1 x);
B7 at +3 says "already the fastest". The trot keeps its five (its trim is
near 0; its feet pushed 195.5 of 201.6).

**Expected speed over the floor** (the feet's push x `[model.travel]`'s
ground fraction; the walk's 0.73 measured on boot 20, the crawl's and the
trot's not yet measured, so taken as 1, with boot 20's hints in brackets):

| level | walk (x 0.73) | crawl (x 1; hint 0.97) | trot (x 1; hint 0.82 at 201.6) |
|---|---|---|---|
| +1 | 23.2 -> **16.9 mm/s** | 8.9 -> 8.9 | 57.6 |
| +2 | 40.6 -> **29.6** | 15.5 -> 15.2 | 100.8 |
| +3 | 58 -> **42.3** (boot 20 measured 45.5) | 22.2 -> 20.7 (the waits) | 144 |
| +4 | | | 180 |
| +5 | | | 201.6 (boot 20: about 161) |

Every walk's end now logs this estimate as "walk odometry" (and the
recording an `odometry` mark): `kilo log wall` puts it next to what the
wall measured.

## Boot 20 (2026-12-01, card build c664a0b: the first floor run of the heading hold)

What the owner said (a report): "That was all very good!" Everything
below is what the instruments recorded (`~/kilo-logs/kilo-card-b20.log`,
`rec-card-b20.krec`, `run-b20-*`), studied with `walkstudy.py drift|floor`,
`kilo log wall` and small readings of the TELEMETRY. Times are seconds
after the Pi started (the log's clock).

**What was asked.** 32.9 s C4 walk at 58 mm/s, B7 nine times (to 72.5,
then "already the fastest forward" seven times), B6 at 63.1 s: 30 s of
walking. 74.6 s B4 crawl at 22.2, B7 twelve times (to 26.9), B6 at
104.8 s: 30 s. 116.8 s A4 trot at 144, B7 five times (to 201.6), B6 at
126.9 s. 137.0 s **B5 from standing**: a backward trot at 57.6 mm/s,
B6 at 138.8 s. 139.9 s C6 from standing: the trot turning right in place,
178 degrees in 9 s, B6. 157.9 s C4, **C6 three times** (steer -0.25,
-0.5, -1), **then B7** at 163.6 s, B6 at 165.9 s. 176.8 s C4 toward a
wall about 69 cm away: the distance guard's quick stop at 199 mm
(187.9 s), then he sat. Not pressed: B5 while walking (B5 was pressed
once in the boot, from standing). 7 walks, 0 holds, 1 catch (the crawl),
0 underruns, the board never ran out of poses (its queue never 0).

### The heading hold works

The gyro's turn (its yaw rate less its resting offset; + = the nose
turning left), each straight stretch after its first second:

| gait | speed (mm/s) | seconds | turned | °/s | boot 19, before the hold |
|---|---|---|---|---|---|
| walk | 58 | 22.8 | -0.2° | **-0.01** | +6.1 and +7.3 |
| walk | 72.5 | 4.4 | +2.7° | +0.62 | |
| walk (the wall walk) | 58 | 9.1 | +0.6° | **+0.06** | |
| crawl | 22.2 | 7.4 | -3.5° | -0.48 | +1.3 to +2.1 |
| crawl | 26.9 | 19.8 | -1.6° | **-0.08** | |
| trot | 201.6 | 5.9 | +0.3° | +0.05 | -0.2 and +3.2 (at 144) |

Over whole walks the heading stayed within -2.9..+2.8 degrees of where
he started (the 30 s walk), -2.8..+5.4 (the wall walk), -1.9..+3.3 (the
30 s crawl) and -3.4..+2.9 (the trot). The first walk started from no
trim at all and still never got more than 3 degrees off: the hold
learned the trim in its first few seconds.

**The learned trim** (the steer that walks him straight; + bends left;
the log's `walk heading:` line at each walk's end):

| walk | gait | started from | learned | held for |
|---|---|---|---|---|
| 2 | walk | 0 | **-0.219** | 30 s |
| 7 | walk (steered) | -0.219 | -0.163 | 4.2 s |
| 8 | walk | -0.163 | **-0.244** | 10.5 s |
| 3 | crawl | 0 | -0.226 | 30 s |
| 4 | trot | 0 | +0.032 | 9.5 s |
| 5 | trot backward | +0.032 | -0.042 | 1.2 s |

None reached the 0.6 bound. The two straight walks agree within 11 %
(-0.219 and -0.244), so **`[model.travel] walk_steer_trim` is now -0.23**
(their mean; `protocol/spec.toml`): every boot's first walk starts
straight. The crawl's -0.226 is one walk, and the trot's two are short
and of opposite sign, so `crawl_steer_trim` and `trot_steer_trim` stay 0
until a second walk agrees. (The crawl learned what the walk learned,
which fits one cause for both: the left side giving more, boot 19 below.)

**Steering and the hold** (walk 7): C6 three times turned him right at
about 8 deg/s (25 degrees in 3.1 s, steer -0.25 rising to -1). B7 put the steering
back to straight at once, as the new key rule says, and the hold took the
heading he had then: it stayed within 5 degrees for the 2.1 s left. The
steer's after-turn moved the learned trim from -0.219 to -0.163
**[inferred]**: just after a steer ends he keeps turning a little, and
the hold counts that against the trim; walk 8 learned it back (-0.244)
within 10 s. The log's "then 7.84 deg/s" for walk 7 is mostly the quick
stop: the heading jumped +7.8 degrees in 0.2 s as he stopped, inside the
short window that number averages; it is not a turn while walking.

**The rock, with the hold** (roll swing peak to peak per cycle):

| gait | boot 20 | boot 19 |
|---|---|---|
| walk 58 mm/s | 3.04° (24 cycles, sd 0.45), 3.48° (10 cycles); pitch 2.4-2.6°; fastest roll 41-56 deg/s; rate rms 17-20 deg/s | 4.5° (sd 1.1); pitch 2.8°; 68-70 deg/s; 21-24 deg/s |
| walk 72.5 mm/s | 3.14° (4 cycles) | |
| crawl | 9.4° at 26.9 (9 cycles), 10.1° at 22.2 (2 cycles) | 8.7-9.1° |
| trot | 5.3° at 201.6 (12 cycles), 1.9° at 144 (4) | 4.9° and 1.7° at 144 |

The walk rocks about a third less than on boots 18 and 19. Why is not
separated: **[inferred]** the hold's shorter right strides may take weight
off the left front corner, where boot 19 dropped 3.4-4 degrees further
than planned; or the floor differed. The crawl and the trot rock as before.

### The wall: the walk goes about three quarters of its push

`kilo log wall` on every forward walk:

| walk | gait | a measurement? | went | the feet pushed | share |
|---|---|---|---|---|---|
| 2 (33 s) | walk 58, then 72.5 | **yes** (readings within 7 mm of one wall, 2332 to 1017 mm) | 1315 ± 20 mm | 1689 mm | **0.779 ± 0.012** |
| 8 (177 s) | walk 58, toward the wall | **yes** (within 7 mm; 691 to 304 mm) | 387 ± 18 mm | 563 mm | **0.687 ± 0.031** |
| 3 (75 s) | crawl | no: the readings stray 294 mm (in its second half they grew: something else in the beam) | | | first 8 s: 15.0 against 15.5 mm/s, about 0.97 |
| 4 (117 s) | trot | no: they stray 148 mm | | | at 201.6: 161 against 196 mm/s, about 0.82 |
| 7 (158 s) | walk, steered | no: turned more than 15° | | | |

The two walks agree within 12 % (their own error bars say they differ by
more than chance: the floor, or how square he stood to the wall), so
**`[model.travel] walk_ground_frac` is now 0.73**, their mean. Nothing
drives with it yet; `kilo log wall` compares against it. The trot and
the crawl stay 1 (one hint each, no valid run): the crawl again seems
not to slip (boot 19: 0.998), the trot to lose about a fifth.

**Two more readings, not looked into:** at the walk's top setting
(72.5 mm/s) the plan's feet pushed 59-60 mm/s against 57-58 at 58, and
the body went 44.3 mm/s against 45.5: above 58, B7 made the walk no
faster on the floor. And the crawl's feet pushed 15.5 mm/s at the 22.2
setting and 19.6 at 26.9 (0.70-0.73 of the setting; the trot's 195.5 at
201.6).

### The driving keys (build c664a0b's rules)

| rule | seen in the log |
|---|---|
| B7 at the fastest does nothing more, no error | yes: 20 presses logged "already the fastest forward", no change |
| a speed press sets the steering straight | yes: B7 after C6 (walk 7) went to 66.7 mm/s with no steer |
| B5 from standing starts walking backward, at the slowest level, in the gait last used | yes: the trot (last used) backward at 57.6 mm/s (0.4 × 144) |
| B5 while walking never goes through a stop into backward | **not tried**: B5 was never pressed while walking |
| B7 from standing; B7/B5 while turning in place; B7 while walking backward | **not tried** |

## Boot 19 (2026-12-01, card build cfb01b9: the movement engine's first floor run)

What the owner saw (his words, a report): "The walk, crawl and trot all
drift heavily left. So only the last two tests got him to stop in front
of a wall. But the movements of those gaits look REALLY good! Just need
some tuning." Everything below is what the instruments recorded
(`~/kilo-logs/kilo-card-b19.log`, `rec-card-b19.krec`, `run-b19-*`),
studied 2026-12-01 with `walkstudy.py drift`, a replay of the POSE
stream the mind sent, and `kilo log wall`. Times are seconds after the
Pi started.

**What was asked.** The boot flash put the engine's body program on the
board (it ran a4e3bf29, protocol 2) and it came back on protocol 3.0.
Seven walks, none of them steered (no A6 or C6 while walking): 40 s A4
trot at 144 mm/s, stopped with B6 at 47 s; 63 s B4 crawl at 22.2 mm/s,
B6 at 78 s; 83 s C4 walk at 58 mm/s, B6 at 95 s; 205 s crawl, B6 at
212 s; 218 s walk, B6 at 225 s; 233 s trot, stopped at 239 s by the
distance guard (an obstacle 164 mm ahead); 251 s crawl, stopped at 270 s
by the guard (216 mm). No underruns, no holds (the lift gate), 0 to 3
catches per walk, the walk's least margin 2.8 and 3.4 mm, the crawl's
1.4 to 5.4 mm (the plan's, on three feet). In between: the random mode
(A5), a fall onto his back (B1 righted him), the calibration posture (C5).

**The heading** (the gyro's yaw rate less its resting offset, after each
walk's first second; + = the nose turning left):

| gait | speed | seconds | turned | °/s | per metre (at the set speed) | earlier boots |
|---|---|---|---|---|---|---|
| walk | 58 | 10.3 | +62.6° | **+6.1** | 105° | walk v2 (boot 18) +4.6 (3.3 s); walk v1 (boot 16) +2.0; the old walk, LF with RB, -0.5 to +0.4 |
| walk | 58 | 5.6 | +40.7° | **+7.3** | 126° | |
| crawl | 22.2 | 13.8 | +18.1° | +1.3 | 59° | the old crawl: +0.1 to +0.9 (boots 2, 8, 11), -2.2 and -2.7 (boot 3) |
| crawl | 22.2 | 5.6 | +11.3° | +2.0 | 91° | |
| crawl | 22.2 | 13.8 | +29.2° | +2.1 | 95° | |
| trot | 144 | 4.9 | -1.1° | -0.2 | -2° | the trots of boots 2 to 18: -3.6 to +2.0, no steady side |
| trot | 144 | 3.6 | +11.6° | +3.2 | 22° | |

So the walk and the crawl turn left every cycle; per metre the walk and
the crawl alike (60 to 125°), the trot much less. The gyro's resting
offset wandered over the boot from -0.75°/s (just after power-on) to
+0.19 (at 200 s); the numbers above take it off.

**Was it the engine?** Looked for in the newest changes first:

- **The commanded strides are equal.** The POSE stream of the long walk
  (661 poses), each leg's foot folded on its own lift: the left front's
  path and the right front's agree within 1.8 mm everywhere (0.2 mm on
  average), the hind legs' within 0.9 mm; the feet's heights within
  0.02 mm; the roll the solver asks swings equally both ways (its mean
  over a cycle 0.03°). The strides on the ground: 48.0 mm front, 43.75
  mm hind, the same left and right. So: no sign error in the steering
  (no steer was asked), no left-right mirrored table that is not a
  mirror, no per-leg servo lead (all 0), and the wider feet (LEG_W_MM 70)
  are the same on both sides.
- **Where in the cycle he turns** (each foot's quarter, from its lift to
  the next lift): the walk turns +5.5 to +5.7° left in the left front
  foot's quarter and only -1.7 to -2.6° back in the right front foot's;
  in the same moments the body tips toward the lifted foot 3.4 to 4.0°
  further than the plan said with the left front up, 0.8 to 1.7° with
  the right front up. The crawl: +3.5 to +4.2° in the left front's
  quarter, the tip 5.2 to 6.9° beyond the plan (right front: 2.3 to
  3.2°). This is boot 16's mechanism exactly
  (walking-and-balance.md §16.9): he drops further onto his left front
  corner than his right one, and turns as he rolls back off it. The
  model's leading suspect is the left side's legs giving more under load
  (docs/model-fit-results.md: the left hind probably 1.6 times as soft);
  the engine's model has no per-leg give in its weight target, so it
  cannot plan for it.
- **The walk: about as before.** 5.5° a cycle against walk v2's 4.0
  (boot 18, a 3.3 s stretch); the extra is in the right hind's quarter
  (+2.0° against +0.9). Not a new cause.
- **The crawl: two to three times the old crawl's turn of boots 8 and 11,
  because it leans less** (boot 3's crawl turned right instead; why is
  not known). The old crawl kept its weight 13 to 16 mm inside the three feet
  with ±12 to 14° of roll; the engine's keeps 8 mm with ±6° (its look,
  which the owner liked). On the soft left side that leaves him tipping
  onto the left front foot about twice as far (5 to 7° against 2.5 to
  3.2°), and turning more.

**The fix**: the heading hold (walking-and-balance.md §17): with no
steer asked, the gyro's heading trims the left and right strides so he
goes straight; nothing about the gaits' look changes but the strides'
small difference.

**The two walks toward a wall** (`kilo log wall`): neither is a wall
measurement, both turned more than the tool's 15°:

| walk | gait | went | commanded by the feet | share of the push | turned | sideways |
|---|---|---|---|---|---|---|
| 17 (233 s) | trot 144 mm/s, 4.6 s | 438 ± 7 mm | 618 mm | 0.709 ± 0.011 (slip 0.29) | +16.9° | about +77 mm |
| 20 (251 s) | crawl 22.2 mm/s, 14.8 s | 297 ± 5 mm | 298 mm | 0.998 ± 0.018 (no slip) | +29.1° | about +76 mm |

So `[model.travel]` stays as it is (1.0 for every gait): the rule is two
valid runs of the same gait that agree, and these are one invalid run
of each. What they hint at, not more: the crawl does not slip, the trot
at 144 mm/s may go only about 70 % of its feet's push. With the heading
hold the next walks toward a wall should stay inside the 15°.

## Boot 18 (card build a4e3bf29, walk v2): from the recordings

The owner's report of what he saw is not in yet; everything here is what
the instruments recorded (`~/kilo-logs/kilo-card-b18.log`,
`rec-card-b18.krec`, `run-b18-*`), studied 2026-12-01 with
`walkstudy.py floor|drift`, `kilo log wall` and `kilo model score`.
Times are seconds after the Pi started.

**What was asked.** The boot flash wrote and verified the body (216
pages) and the body came back running a4e3bf29, but the check after it
called it FAILED (BAD_RESET_CAUSE: the body reported a cold reset), so
the eyes showed "failed". 29 s B6; 36 s C4, walk 58 mm/s, B7 to 72.5,
C6 steering right, stop at 51 s; 60 s C4, B5 five times down through
zero to walking back at 58 mm/s, 72 s B4 crawl back, stop 86 s; 90 s C6
crawl turning right in place for 29 s; 123 s A5 (sit twice, nap), A5
four more times (three refused: "pee is already waiting"), B6, A5 (nap),
B6; 153 s A4 trot 144 then 201.6 mm/s, steering right then left, stop
164 s; 168 s the guard saw him picked up. Not pressed: A1 (rear-up), B1
(righting). No falls, no resets after the flash, 0 underruns.

**The rock, walk v2 against boot 16's walk** (forward, folded by cycle):

| | boot 16, 58 mm/s (3 cycles) | boot 18, 58 mm/s (3 cycles) |
|---|---|---|
| roll swing per cycle | 4.9° | 5.1° (sd 0.6) |
| pitch swing | 3.1° | 2.8° |
| fastest roll | 41°/s | 47°/s |
| roll and pitch rate, rms | 20.8°/s | 23.3°/s |

No change within the noise. Backward at 58 mm/s (8.8 s) it rocks most:
roll -6.7 to +5.2°, fastest 124°/s, rms 47°/s (boot 16 backward at 23
mm/s: -3.0 to +4.7°, 70°/s). The crawl backward (13 s): roll -14 to
+18°, fastest 133°/s, 6 holds; turning in place -10 to +13°.

**The heading** (gyro, less its resting offset): forward at 58 mm/s
**4.6°/s to the left** (3.3 s; boot 16: 2.0), at 72.5 mm/s 2.6°/s left
(1.1 s; boot 16: 3.6), steering right 0.9°/s right (6.7 s; boot 16:
0.6). Walk v2 still turns left. Backward 2.1°/s left. The trot at 201.6:
roll -2.6 to +5.1°, rms 41 to 44°/s (boot 16: -2.8 to +5.4°, 41°/s);
-6.9°/s steering right, +8.7°/s steering left; no unsteered stretch.

**A wall?** `kilo log wall`: walk 1 NOT A WALL MEASUREMENT (turned more
than 15°; on its first 4 s he went 0.64 of the feet's push, 35.5 against
55.9 mm/s); walk 2 the same (and backward); walk 3 has no forward walk;
walk 4 (trot) NOT A WALL MEASUREMENT (the readings stray 85 mm).

**The model's prediction** (`kilo model score`; boot 18 never seen by
the fit): 0.65° pitch / 1.39° roll rms over 4251 ticks, against 0.64 /
1.11 on the earlier held-out runs. Walk forward 0.59 / 1.01, crawl
turning 0.46 / 0.99, trot 0.76 / 1.41, walk back + crawl back 0.79 /
1.87 (the roll miss is the backward gaits).

## 2026-11-22, boot 16: the first floor run of the new walk (from the recording)

Build 7e92703c, kernel with `KILO_REAR_UP=1 KILO_RIGHTING=1`. What the
owner saw has not been written down yet; everything here is what the
instruments recorded (the mind's log `~/kilo-logs/kilo-card-b16.log`, the
whole-boot recording `rec-card-b16.krec`, the walk recordings
`run-b16-25s-walk-1` and `run-b16-32s-walk-2`), studied with
`mind/tests/walkstudy.py floor`. Times are seconds after the Pi started.

**What was asked.** 25 s: the distance guard backed him off at 40 mm/s
(something 5 cm from his nose as he stood up). 32 s: C4, the walk at
58 mm/s; B5 three times (41, 23, then 23 backward); B7 up to the top level,
72.5 mm/s; C6 at 47 s (steering right); A4 at 56 s: the trot, straight to
201.6 mm/s with the steering kept; A5 at 63 s stopped it. Both walks
ended as planned: 0 holds, 0 catches, 0 waits, 0 FEET underruns, the FEET
frames 80 to 102 ms ahead of their tick, 3 to 4 ticks queued. He did not
fall in either: the one fall of the boot came 46 s after the trot ended,
standing still (docs/righting-results.md).

**Footfalls [measured].** Every folded cycle is exactly 48 ticks (960 ms):
one foot up at a time, in the order LB, LF, RB, RF, each up for 10 ticks
with 2 ticks on four feet between: a footfall every 240 ms, as planned.

**The rock, against the old walk** (`walkstudy.py floor`; the old walk's
numbers are §16.1 of walking-and-balance.md, 16 cycles at 80 mm/s):

| | old walk, 80 mm/s | new walk, 58 mm/s (3 cycles) | new walk, 72.5 mm/s (2 cycles) | new walk, 23 mm/s (1 cycle) |
|---|---|---|---|---|
| roll swing per cycle | 4.8° | 4.9° (sd 0.4) | 4.3° (sd 0.2) | 6.4° |
| fastest roll | 73°/s | 41°/s | 47°/s | 52°/s |
| roll and pitch rate, rms | 36°/s | 20.8°/s | 21.0°/s | 29.5°/s |
| pitch swing | 1.9° | 3.1° | 2.6° | 3.3° |

Over whole stretches (the TELEMETRY, every tick): walking forward at 58
and 72.5 mm/s the roll stayed within -2.4 to +3.1°, with steering right
-2.5 to +2.7° (fastest 63°/s). Backward it rocks more: at 23 mm/s -3.0 to
+4.7°, rate rms 38°/s; the guard's backing off at 40 mm/s -4.0 to +5.6°,
fastest 90°/s, rms 35°/s (the model said backward has the least margin,
-4 to -6 mm: §16.4).

Read:

- **Not smoother in roll, smoother in speed.** The body still rocks about
  as far from side to side each cycle as the old walk did (4.3 to 4.9°
  against 4.8°), but half as fast (the fastest roll 41 to 47°/s against
  73, the rate rms 21 against 36°/s), because the cycle is twice as long.
  Pitch rocks more (2.6 to 3.1° against 1.9°).
- **The simulators.** Of the three physics of §16.5, RockingPhysics with
  10 mm (the weight must be 10 mm inside three feet before they hold it)
  predicted this: a roll swing of 5.9° at 58 mm/s and 4.1° at 73, against
  4.9 and 4.3° measured (its rates were too high: 80 and 58°/s against
  41 and 47). The other two predicted 1.0 to 1.4°: 3 to 5 times too
  little. So on the floor the third foot does not hold the weight while
  the margin is near 0 [inferred]. That agrees with the self-measurement
  fit of the same day (docs/self-measurement-results.md): the walk's real
  margin is about -0.5 mm where about 3 mm is needed.
- **The slowest level rocks most** (6.4° at 23 mm/s, one cycle only), as
  RockingPhysics also said (5.9°).

**The trot at 201.6 mm/s, steering right** (A4 straight to the top,
7.4 s, 365 ticks): roll -2.8 to +5.4° (on average 1.3° with his right
side up, leaning to the left, the outside of the right turn), fastest roll 69°/s, rate rms
41°/s, pitch -0.9 to +3.9°. 0 holds, 0 catches, no fall. There is no
earlier floor number for this trot at its top speed with steering to set
it against.

**What the owner saw** (told the same day): "The walk and trot both
looked REALLY good! I feel like maybe the walk was going slightly left.
I pressed right and he was then going straight." No video.

**The heading [measured]** (`walkstudy.py drift`; the gyro's yaw rate
less its resting offset of -0.58°/s, after each stretch's first second):
walking forward 58 mm/s he turned **2.0°/s to the left** (3.1 s), at
72.5 mm/s **3.6°/s to the left** (2.9 s), steady every cycle; after C6
(steer -0.25) at 72.5 mm/s 0.6°/s to the right for 7.1 s: the owner's
"then going straight". The old walk went straight within ±0.5°/s on
the same robot. The turn comes as he rolls back off his left front
corner, which he drops onto further than onto his right one; that left
front weakness shows in every gait and in the self-measurement, so it is
the robot's, not the walk's (walking-and-balance.md §16.9).

Not known: whether a foot scraped or slipped, how far he went off a
straight line in distance (the gyro sees the turn, not a slide).

**What followed** (simulation only): the walk's second version
(walking-and-balance.md §16.8), and the next try in walk-trial.md,
including a 2 m straight-line test at two speeds.
