# The new walk: floor try results

Runs of [walk-trial.md](walk-trial.md). Newest first.

## Boot 24 (2026-12-03, card build 9b353a0b: two full turns in place, the level-1 walk)

What the instruments recorded (`~/kilo-logs/rec-card-b24.krec`, its walk
runs 2, 3 and 15, `kilo-card-b24.log`), read with `python -m kilo.logs
boot` and the gyro's readings (its yaw rate less the resting offset the
walker had learned, + = the nose turning left), with boots 20 to 23 read
again the same way. The rest of the boot is in
movement-engine-results.md, "Boot 24". Nothing below is verified on
Kilo; **[inferred]** marks a guess.

**What was asked.** B6, then A6 from standing (the walk turning left in
place at 58 mm/s) for a full circle, B6; C6 (three presses, the last two
"unchanged") for a full circle the other way, B6. Later B7 from standing:
a forward walk at level 1 (23.2 mm/s) for 4.8 s, B6.

### Turns in place: planned against measured, boots 20 to 24

Each turn's steady rate is over its streaming time after its first
1.5 s, to the stop. "Wheels": what two wheels as far apart as his feet
(70 mm) would turn for the sides' push (each side 0.8 of the gait's
stride, one forward, one back): the walk at 58 mm/s 76.0 deg/s, the
trot at 144 mm/s 188.9. Until this change the model planned no turn
rate at all, and nothing compared one with the gyro.

| boot | gait | way | seconds | measured (deg/s) | share of wheels | the model now: plan / without the hold |
|---|---|---|---|---|---|---|
| 21 | walk | left | 3.5 | +18.87 | 0.248 | +15.2 / +18.4 |
| 21 | walk | right | 6.2 | -12.25 | 0.161 | -15.2 / -12.0 |
| 24 | walk | left | 19.1 | **+18.04** | 0.237 | +15.2 / +18.4 |
| 24 | walk | right | 28.7 | **-12.00** | 0.158 | -15.2 / -12.0 |
| 20 | trot | right | 7.7 | -21.04 | 0.111 | -27.4 / -19.5 |
| 21 | trot | right | 5.2 | -18.67 | 0.099 | -27.4 / -19.5 |
| 22 | trot | right | 3.0 | -18.81 | 0.100 | -27.4 / -19.5 |
| 22 | trot | left | 4.6 | +35.31 | 0.187 | +27.4 / +35.3 |

(Boot 22's first right trot turn, 1.1 s steady, -15.4; boot 21's walk
run 14 and trot run 20, under 0.5 s: left out.) Over whole turns, as the
owner timed them on boot 24: left 362 degrees in 21.4 s, right 352 in
31.4 s (the log's own lines). The two boots that turned the walk both
ways agree within 5 %: he turns left 1.5 times as fast as right, the
trot 1.8 times.

**What the model says now** (`protocol/spec.toml` `[model.travel]`):
`walk_turn_frac` 0.20 and `trot_turn_frac` 0.145 (the mean of each
gait's left and right shares), `walk_turn_yaw_dps` +3.2 and
`trot_turn_yaw_dps` +7.9 (half the left turn less the right: a turn of
his own to the left on top of what the strides ask), the crawl the
walk's share and no own turn (never turned in place). So it predicts
the walk +18.4 left and -12.0 right with nothing correcting (measured
+18.0 to +18.9 and -12.0 to -12.3), the trot +35.3 and -19.5.

**What a turn does now** (`kernel/mind/engine/heading.h`, one loop with
the straight walk's hold): the plan says a rate, the same both ways
(15.2 deg/s for the walk at 58, 27.4 for the trot at 144); the held
heading moves at it; the gyro's error bends the turn's strides within
the same 0.6 bound (+ turns more to the left); what it learns is the
turn's own turn in deg/s, kept apart from walking straight's, and the
walk's end logs the rate he turned against the plan's. Starting from the
model's own turn, the walk's first turn begins with a trim of -0.21:
the left turn's strides 0.79 of before, the right turn's 1.21. With a
trot turn needing -0.29 and a left-slipping body in the simulator
needing +0.31 left and -0.45 right, all inside the bound. In the
virtual body (`mind/tests/test_heading.py`, its left feet carrying 0.4
of their travel) a walk turning in place reaches 15.09 deg/s left and
-15.03 right against a plan of 15.19, where without the hold it turned
11.7 and -10.9 **[simulation]**. On Kilo: not yet run.

### The forward walk's drift and the turns: one cause? [recording, inferred]

The level-1 walk (23.2 mm/s): the trim at its bound (-0.60) 1.1 s in,
+10.2 degrees in 4.8 s, the walk ended with the trim at -0.47. Boot 21's
level-1 walk did the same (at the bound for 9 s and still +0.44 deg/s
left). The steer that walks him straight, read from every held straight
walk:

| boot | speed (mm/s) | steer learned | steer x speed |
|---|---|---|---|
| 20 | 72.5 | -0.219 | 15.9 |
| 20 | 58 | -0.244 | 14.2 |
| 21 | 23.2 | -0.60 at the bound, +0.44 deg/s left over | 16.0 (with what was left) |

The steer needed goes as one over the speed, so what it steers off is
the same degrees a second at every speed: not a weaker push on one side
(that would need the same steer at every speed: -0.23 at 23.2, which
would have been plenty), but something that turns him left about the
same amount every cycle whatever the stride (the walk's cycle is 960 ms
at every level) **[inferred]**. That is why the model's single trim
(-0.23, fitted at 58 to 72.5) was a third of what the slowest level
needs. The hold now learns the turn in deg/s (`walk_yaw_dps`), so the
level-1 walk starts from -0.67 of trim, at its bound, where it belongs.

How many degrees a second depends on how much a steer turns him, and
there the model disagrees with the floor:

- through the model's steer gain (0.13 of the wheels, from boots 16 and
  18) the trims say +3.0 to +3.4 deg/s;
- boot 19's walks, before the hold, turned **+6.1 and +7.3 deg/s** at 58
  by the gyro, and boot 20's -0.23 took that to zero: the steer gain for
  this walk is about 0.31, and the straight walk's own turn about +7
  deg/s **[inferred: two boots of the same day]**. Boots 16 and 18
  measured 0.13 without taking off the walk's own left turn (+2.0, +4.6
  deg/s then): with it off they say 0.21 and 0.27.

So, turning in place he turns +3.0 to +3.3 deg/s more to the left than
the strides ask (the gyro, no model needed), and walking straight about
+7 (boot 19's gyro) or +3.3 (through the model's gain). Both are to the
left and neither grows with the speed, which fits one cause; with the
gain at 0.31 they differ by two, which one constant cannot explain. The
model holds them as two numbers (`walk_yaw_dps`, `walk_turn_yaw_dps`)
and the hold learns each. The first suspect stays a left leg: the
commanded feet are mirror images, no joint is limited, and a fixed turn
per cycle points at something that happens once a cycle, a foot that
scuffs as it swings or lands off its mark **[inferred]**.

**What would settle it** (the next floor run; no new tool needed, the
log and the boot check say all of it):

1. The steer gain: C4 walk straight 15 s (the hold learns), then A6
   once and keep it 6 s (a steer of +0.25 on top of the learned trim),
   C6 once (straight again) 6 s, C6 once more (-0.25) 6 s, B6. The turn
   under each press is the steer's alone: 0.13 says 3.1 deg/s at 58,
   0.31 says 7.4.
2. The turns with the hold: A6 a full circle, B6, C6 a full circle, B6,
   at the walk; then the same at the trot (A4 first, B6, then A6). The
   log's `walk heading: walk turning ... then X deg/s (plan Y)` should
   read X within half a degree a second of Y both ways, and the own turn
   learned should agree with the model's +3.2 (the trot's +7.9 is one
   turn: this is its second).
3. The level-1 walk again (B7 from standing, 10 s, along a tape): it
   should start straight now; the log's own turn against the level-3
   walk's says whether the turn really is the same deg/s at both.
4. Slow motion, from the side, of the walk's left feet: a foot dragging
   at the swing's end would be the per-cycle cause.

### Is B7 from standing starting a walk at level 1 intended?

Yes. The owner's driving rules of 2026-12-01 (`kernel/mind/remote/remote.h`,
commit 2dabb8e): from a still posture B7 starts walking forward and B5
backward at the slowest level in the gait last used; the speed keys
never stop or reverse a walk. The README's key table still said "B7:
Standing: nothing", B5 "past the slowest into backward", and that B7 and
B5 keep the steer: the docs were wrong, fixed (`kernel/README.md`, "The
remote's keys", B7, B5, the speed levels and the steering).

## Boot 22 (2026-12-02, card build d893a7e7: the trot's top levels; the heading hold started blind)

What the instruments recorded (`~/kilo-logs/rec-card-b22.krec`, its walk
runs 1, 11 and 16, `kilo-card-b22.log`), read with `python -m kilo.logs
boot`, `run` and `wall`, and the gyro's readings. Times are the
recording's (the card log's are 0.8 s behind). The rest of the boot is in
movement-engine-results.md, "Boot 22".

**What was asked.** Only the trot. 20.4 s A4: forward at 144 mm/s; B7 at
22.1 s to 180 (level +4, a 10-tick swing, 41.4 mm strides) and at 22.5 s to
201.6 (+5, 11 ticks, 50.4 mm), then ten more B7 presses ("already the
fastest forward"); B6 at 27.9 s. 75.7 s C6 from standing: turning right in
place at 144, B6 at 78.9 s. 97.1 s A6: turning left in place, C6 at 103.9 s
(turning right), B6 at 108.3 s. No C4 or B4: the walk's and the crawl's
five levels were not tried. 3 walks, 0 holds, 0 catches, 0 underruns,
`limited` never set, the board's correction at most 1.9 degrees.

**The trot at +4 and +5 on the floor for the first time**: nothing
happened that the model did not predict. The reading against the level
body the trot plans: pitch rms 1.97 (0.71 once the tilt sensor's own +1.8
offset is taken off), roll 1.66, the largest 3.1 and 4.0 degrees. The
model's replay (`kilo model score`) 0.65 / 1.11, better than boot 21's
trots at 201.6 (0.76 / 1.39 and 1.64 / 1.32).

### The heading hold started with the wrong gyro offset [recording, reading the code, replayed]

The first trot's log: "trot turned -1.6 deg, held 7 s ... gyro offset
3.23". But resting, the gyro read -0.65 degrees a second all through the
boot (17-20 s, 80 s, 96 s, 110 s), and the distance check (`kilo log
wall`, with the resting offset) has him turning **+25.9 degrees (left)**
over the trot, about 4 degrees a second. The hold took off an offset 3.9
degrees a second too large, saw him going straight, and held nothing.

Why (`kernel/mind/engine/heading.cpp`, `GyroBias::add`): the offset starts
from the first still reading, and once it has 25 readings it ignores any
reading more than 3 degrees a second from it ("he is turning"). Its first
still reading came at 2.4 s, as the boot flash began, at +3.75; the true
offset was then always more than 3 away, so every one of the 208 still
readings before the trot was thrown out as a turn. Replayed on the
recording with the same rule, the laptop gets 3.23 at the trot's start,
the mind's number exactly, and -0.53 and -0.56 at the two later walks
(the mind: -0.51, -0.57), after the readings around the first trot's end
pulled it back. So:

- the first walk after every boot can run with no heading hold if the
  first reading is off (a fix in the mind: start the offset from several
  readings once the body is up, or start again when every reading is
  "turning"; not made here);
- the trim this trot learned (0.077) was learned against the wrong offset:
  it does not count toward `trot_steer_trim` (it stays +0.04).

**How far he went** (`kilo log wall`, walk 1): NOT a wall measurement (he
turned 26 degrees). On its steady stretch at 201.6 the readings give 158 ±
4 mm/s against the feet's 194, a share of 0.82, the same as boot 20's hint
(0.82) and near boot 21's (0.77); all three from runs the tool refuses, so
`trot_ground_frac` stays 1.

### Turning in place: left three times faster than right

The gyro, less the resting -0.65:

| walk | turn at 144 mm/s | seconds | turned | degrees a second |
|---|---|---|---|---|
| 11 | right | 3.6 | -36 (the mind: -36.1) | -10 |
| 16 | left | 6.1 | +205 | **+33** |
| 16 | right, straight after | 5.4 | -45 | -8 |

The same strides both ways (27.4 mm, 0.8 of it a side). **[reasoned]**
Without slip, a side's 21.9 mm push about feet 71 mm from the middle turns
him about 18 degrees a 0.36 s cycle: 49 degrees a second. Left he got two
thirds of that, right a fifth. Boot 21's walk turned 17 left and 12 right;
boot 20's trot 20 right. Why right is so slow is not known (the floor, a
leg that slips, the turn's own lean); the turn in place has no hold, so it
only makes his turns uneven. The roll is worst in these turns (model score
1.39 / 1.67 for walk 16).

## 2026-12-02: five walk and crawl levels each way (no new run; simulation)

The owner: "five walk and crawl speeds sounds good" (accepting quicker,
choppier steps at the top). Worked out with the engine's own solver on the
laptop (the C++ code, no body), with the heading trim -0.23 the walk
learned on boot 20 (the crawl learned the same). Everything in this
section is **[simulation]** unless it says otherwise.

**Why the top cannot be much above 58 mm/s.** At 58 mm/s the walk's longer
side already steps 54 mm in a 10-tick swing, and a shoulder then turns 10
degrees a tick: the body's slew limit (it cuts anything faster, and says so
in `limited`). A quicker swing would have to carry a shorter stride, and
the walk always has three feet down, so it would be no faster: every swing
length from 8 to 14 ticks tops out between 63 and 69 mm/s of push. So
above 1 x the walk now takes a **longer stride in a longer swing** (11 or
12 ticks, up to 64 mm on the longer side), not quicker steps: the opposite
of what the owner expected, and slightly slower-looking steps (a 1.06 s
cycle at the top against 0.96 s). The crawl's top is its weight shifts
(the clock waits for the weight), so its longer stride (60 mm) buys less.

**The levels** (B7/B5; C4 and B4 now start at level 4, which is the old
1 x; A4 still at the trot's +3):

| level | walk: asked | feet push | expected over the floor (x 0.73) | crawl: asked | feet push |
|---|---|---|---|---|---|
| 1 | 23.2 mm/s | 23.0 | 16.8 | 8.9 | 8.7 |
| 2 | 34.8 | 34.5 | 25.2 | 13.3 | 13.6 |
| 3 | 46.4 | 46.2 | 33.7 | 17.8 | 18.1 |
| 4 (1 x, the start) | 58 | 57.9 | 42.3 | 22.2 | 21.8 |
| 5 | 63.8 | 63.3 | 46.2 | 25.6 | 24.3 |

Backward the same levels, the feet pushing within 2 % of forward (the
crawl's -5: 23.3). Each level pushes at least 8 % more than the one below
(the walk's +5 9 %, the crawl's +5 11 %, backward 8 %): small at the top,
but the most the slew allows. The crawl's expected speed over the floor
is its push (its ground share is still taken as 1; boot 20 hinted 0.97).
No joint turns past the slew once the walk is under way, at trims -0.3 to
+0.3 and steers to 1 (the worst 10.1 degrees a tick, as the 58 mm/s walk
the owner has seen since boot 19), every joint inside its limit, the
weight inside three feet. At the top the trim has room: at -0.3 the walk's
+5 still goes 61.5 against +4's 58; past a trim of 0.3 the long swing is not used (the body would tilt about 3 times as far, the virtual body says) and +4 and +5 both slow to what the 10-tick swing allows. The test is
`kernel/host/tests/test_engine.cpp` `test_the_levels_are_honest` (it prints
the table above).

**The backward walk was not honest either (found on the way).** Walking
backward the walk and the crawl lifted their legs in the forward order, so
the weight crossed at the wrong moments: the solver waited for it, and the
walk backward pushed only 0.88 of its speed at 23.2 mm/s, 0.79 at 40.6 and
0.69 at 58, its weight 1.5-2.8 mm inside three feet against the 3.5 aimed
for, and at 58 a joint turned 11-12 degrees a tick (past the slew). Boot
21's backward walk agrees: 49 weight waits in 11 s at 23.2 mm/s
**[recording]**. Now backward they lift in the reversed order (RF RB LF LB,
the forward cycle played back in time): the feet push the full speed with
the weight 3.4 mm inside and the joints slower than forward. The trot
backward is unchanged.

**What the owner could try:** C4, then B7 once (level 5), toward a wall
for `kilo log wall`; B5 from standing and B5 up to -5. Each level's real
speed is what a wall walk measures; the floor's share (0.64 to 0.78 so far)
is the unknown.

## Boot 21 (2026-12-02, card build c2b9066: the three-level walk, the odometry, the driving rules)

What the instruments recorded (`~/kilo-logs/kilo-card-b21.log`,
`rec-card-b21.krec`, `run-b21-*`), studied with `walkstudy.py drift|floor`,
`kilo log wall` and the TELEMETRY. Times are the card log's, seconds after
the Pi started; the card log ends at 273.5 s, so later times come from the
recording's copy of the log, put on the same clock (it runs 0.8 s ahead).

**What was asked.** No C4 and no B4: the walk ran only at its slowest
level and turning in place, the crawl never. 104.5 s A6 from standing: the
walk turning left in place, 86 degrees in about 5 s. 114.4 s **B7 from
standing**: the walk forward at its slowest (23.2 mm/s), toward a wall; the
guard's quick stop at 190 mm (123.9 s), then he sat. 142.8 s **B5 from
standing**: the walk backward at 23.2, C6 at 147.4 s (steering right 1),
B6 at 153.1 s. 192.5 and 202.6 s C6: the walk turning right in place (94
and 8 degrees). 278.4 s A4: the trot at 144, B7 to 201.6 (and four more
presses, "already the fastest"), C6 at 288.8 s (steering right 1; again:
"already the tightest at this speed"), B6 at 297.8 s. 301.4 s C6: the trot
turning right in place; **B7 while turning** at 308.7 s: "turn ended", the
trot straight forward at 57.6; C6, B6. 314.8 s C6 again (2 s). 318.5 s A4,
B7 to 201.6 (seven more presses), 18 s straight, B6 at 336.6 s, A7. 9
walks, 0 underruns, the board's pose queue never empty while streaming,
`limited` never set in any walk.

**Was a higher level faster?** Not testable this boot for the walk and
the crawl: only the walk's +1 was used. The trot went 144 then 201.6 in a
second; at 201.6 the feet pushed 200 mm/s and the body went 153 ± 8 mm/s
(the first straight 9.4 s of trot 18, read against the wall; `kilo log
wall` refuses the whole run: he turned, and something else was in the
beam), a share of **0.77** (boot 20's hint: 0.82, also from a run it
refused).

### The heading

The gyro's turn on each straight stretch after its first second (+ = left):

| walk | gait, speed | seconds | turned | °/s | the learned trim at its end |
|---|---|---|---|---|---|
| 7 | walk 23.2 forward | 7.9 | +2.2° | **+0.28** | **-0.60, its bound** (from -0.23; at the bound 1.9 s in) |
| 10 | walk 23.2 backward | 2.9 | -2.9° | -0.98 | -0.48 (from -0.60) |
| 10 | ... steered right 1 | 4.7 | -7.5° | -1.60 | |
| 18 | trot 201.6 | 8.4 | -3.4° | -0.41 | +0.030 |
| 19 | trot 57.6, just after turning in place | 3.0 | +9.9° | +3.33 | -0.24 (the bound reached on the way) |
| 21 | trot 201.6 | 14.4 | +5.7° | +0.40 | +0.056 (17.5 s held, -0.2° at the end) |

**The hold runs out of trim at the walk's slowest level.** At 23.2 mm/s
the trim went from the model's -0.23 to its bound (0.6) within 1.9 s, and
he still turned left 0.3-0.4 deg/s. The stride is 17.6 mm there, against
44 at 58 mm/s, and the cycle is the same (0.96 s). With the trim at the
bound the two sides differ by 21 mm a step, about what -0.23 makes at 58
(20 mm): **[inferred]** the left turn he has to be held against is about
the same per step at any speed, not a share of the stride, so the slow
levels need a larger share. Not a danger (0.3 deg/s is a degree in 3 s),
but the hold cannot hold him there. The trot learned +0.03 and +0.056 on
two straight runs, agreeing with boot 20's +0.032: **`[model.travel]
trot_steer_trim` is now +0.04** (their mean). After turning in place the
trot (walk 19) turned on left at 3.3 deg/s for 3 s, the after-turn boot 20
saw after a steer; the hold counted it against the trim and reached the
bound.

The turns in place: the walk turned about 17 deg/s left and 12 deg/s right
(86 degrees in about 5 s, 94 in 7.7 s).

### The rock

The walk at 23.2 mm/s forward (8 cycles): roll swing **3.20°** peak to peak
per cycle (sd 0.25), pitch 2.16°, fastest roll 49 deg/s, rate rms 17.5
deg/s: as boot 20's walk at 58 (3.04°). The slow walk rocks no less than
the fast one.

### The wall and the odometry

| walk | a measurement? | went | the feet pushed | share | the odometry said |
|---|---|---|---|---|---|
| 7 (walk 23.2, 10 s to the guard's stop) | **yes** (one wall, readings within 6.5 mm; 430 to 312 mm) | 118 ± 40 mm by the two ends (the sensor's place as he pitches makes the 40); **0.636 ± 0.007** fitted over every reading; 15.1 ± 0.3 mm/s against the feet's 23.4 on the steady stretch | 203 mm | **0.64** | 148 mm (x 0.73) |
| 18 (trot 201.6, then steered) | no: he turned 68° | first straight stretch: 153 ± 8 mm/s against 200 | 3303 mm | about 0.77 | 3303 mm (x 1) |
| 21 (trot 201.6) | no: the readings stray 237 mm (something else in the beam, perhaps someone walking with him) | | 3167 mm | | 3167 mm |

The walk's share at 23.2 mm/s (0.64) is lower than boot 20's two at 58
(0.78 and 0.69). Three walks now spread 0.64 to 0.78; whether the share
falls at short strides or the floor and the start differed is not
separated, so `walk_ground_frac` stays 0.73 (0.64 does not agree with it
within the walks' spread). The trot's two hints (0.77, 0.82) agree, but
both come from runs `kilo log wall` refuses, so `trot_ground_frac` stays 1,
and the trot's odometry overstates by about a fifth to a quarter. A
straight trot toward one flat wall, nothing else in the beam, would settle
it.

### The driving keys (build c2b9066's rules)

| rule | seen in the log |
|---|---|
| B7 from standing: forward at the slowest level, in the gait last used | yes: the walk (last used: the turn) forward at 23.2 |
| B5 from standing: backward at the slowest level | yes: the walk backward at 23.2 |
| B7 while turning in place: straight forward at the slowest, at once | yes: "turn ended: walk forward (trot) 57.6 mm/s" |
| A6/C6 while walking forward or backward: steer one step | yes: C6 backward (right 1), C6 in the trot at +5 (right 1, then "already the tightest at this speed") |
| B7 at the top: nothing more, no error | yes: 11 presses "already the fastest forward" |
| B5 while walking forward never goes through a stop into backward; B7 while walking backward | **not tried** |
| any B7/B5 straightens the steering | not tried while steering straight ahead (only out of a turn in place) |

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
