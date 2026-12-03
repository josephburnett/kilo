# The body model, judged by prediction: results

What the recordings from Kilo say the body model's numbers should be, if
the model is to **predict** what his body does. Done on the laptop from
the recordings already there (2026-11-22, then 2026-12-02 with the engine's
recordings); nothing was tried on Kilo for it.

The owner's test for the model: "If you have a model with specific values
that works for you, that allows you to program movements and *predict*
accurately what is going to happen with the body, then it's good." So the
model is judged here by one thing: replay what Kilo was told to do, and
see how close the model comes to what his tilt sensor read.

Words used below:

- **the score**: the root-mean-square (rms) difference, in degrees,
  between the pitch (nose up or down) and roll (side to side) Kilo's tilt
  sensor read and what the model predicts for the same moment. Smaller is
  better. "0.63 / 1.09" means 0.63 degrees of pitch, 1.09 of roll.
- **the replay**: every run in which the Pi streamed foot positions to the
  body (the walks, trots, crawls and the self-measurement routine): each
  20 ms tick's foot positions, played into the virtual body (a simulated
  Kilo on the laptop) with the corrections his own balance loop reported
  adding, through the servos' delay; the virtual body's tilt plus the
  sensor's offset is the prediction.
- **the judge**: the simulator's physics the replay runs on
  (RockingPhysics: a rigid body on four feet that rocks about a diagonal
  when the weight is not over three of them). It is imperfect
  (docs/righting-results.md); its own two settings were fitted with the
  model's numbers.
- **held out**: recordings the fitting never looked at. The score on them
  is the honest test.
- **+-**: how far the number moves from one boot (one session) to the
  next, divided by the square root of the number of boots: the truth is
  likely within twice it.

**To recompute** (after new floor runs are on the laptop):

```
kilo model score                        # the score of the model as it is, per recording
kilo model score --set com_x=-3         # ...of the model with one number changed
kilo model score --fit com_x,sag        # ...find the numbers that predict the fit set best (minutes)
```

(`mind/kilo/measure/score.py`; its test with a small piece of the
recordings is `mind/tests/test_model_score.py`.)

## 2026-12-03: boot 23, the first script-3 self-calibration, fitted; nothing applied

Build 8760b01f (mind and body). C5 C5 twice, both runs to their end:
`measure: done (5905 ticks, 118 s, 5 tips)` and `(5893 ticks, 118 s, 5
tips)`, 7.82 to 7.33 V. Between the two the gyro turned about 164 degrees
in a few seconds (peaks of 447 degrees a second) **[recording]**: he was
picked up and turned round, so the second run is the "turned" run
(self-measurement.md, "Turned round") and the floor's slope comes out on
its own. Recordings (not in git): `~/kilo-logs/run-b23-41s-trick-2.krec`,
`~/kilo-logs/run-b23-177s-trick-3.krec`, and the whole boot
`rec-card-b23.krec`.

**`kilo model fit` saw nothing, now fixed.** It said "no self-calibration
run (C5 twice)" for both runs. The kernel records the self-measurement as a
run of kind TRICK (`kernel/mind/record/recorder.cpp` `measure_begin`, so
since 2026-11-21) that streams four feet a tick; since the original
tricks became engine moves (1d45799, 2026-12-02) the model's segments
(`kilo.measure.score.segments_of`) skipped every TRICK run unless asked
for tricks, and as a trick it has no joint-angle keys either. So `kilo
model fit` and `kilo model score` lost every self-measurement, boots 13 and
15's too (`kilo measure fit` reads runs its own way and was not affected).
A run with a `measure` MARK is now the measure segment whatever its kind.
Tests: `mind/tests/test_model_score.py` (a stream of the recording's
shape), and `kernel/host/test.sh` now reads the kernel's own recorded
self-measurement (the virtual body's C5 C5) through the same segments and
`calib.from_recordings`, so the two cannot drift apart again.

Also changed: `kilo measure fit` compared the IMU offset, the legs' give
and the twist with 0 ("not a number of the model"); since 2026-11-22 the
model has them (`[model.correction]`), and its "today's model" in the
held-out check now stands on them (`mind/kilo/measure/fit.py`
`model_values`).

### The numbers (`kilo measure fit`: the statics, the stairs, the tips)

"Turned" is both runs fitted together with the second turned round
(`kilo measure fit RUN1 --turned RUN2`), the floor's slope fitted apart.
+- is one standard deviation, as the fit says. "Boot 15" is the turned pair
of 2026-11-22 (script 2), docs/self-measurement-results.md.

| number | model now | run 1 | run 2 | turned | boot 15 | verdict |
|---|---|---|---|---|---|---|
| IMU pitch offset, nose down (deg) | 2.3 | 1.83 +- 0.10 | 2.49 +- 0.10 | **2.16 +- 0.06** | 2.39 +- 0.04 | the runs differ by the floor (below); together 0.14 under the model |
| IMU roll offset, right side up (deg) | 0.5 | -0.30 +- 0.15 | -0.11 +- 0.16 | **-0.22 +- 0.09** | 0.29 +- 0.04 | **0.7 under the model, and 0.5 under boot 15** |
| floor slope, nose down / left down (deg) | | | | -0.34 / -0.08 (+- 0.05) | -0.26 / +0.09 | small |
| centre of mass ahead of the shoulders' middle (mm) | 4.4 | 9.2 +- 3.4 | 12.1 +- 4.8 | 11.7 +- 2.8 | 4.3 +- 1.2 | from the tips only, which were weak (below): not trusted |
| centre of mass to the left (mm) | 0 | -3.3 +- 2.2 | -4.3 +- 3.4 | -4.0 +- 1.8 | -0.7 +- 0.6 | the same |
| centre of mass height (`com_dz_mm` 3.4 in the model) | +0.6 above the axles | -40 (at limit) | -40 (at limit) | -40 (at limit) | at limit | **not measured** |
| feet, front to back (mm) | 123 | 134 +- 6 | 132 +- 6 | **132.8 +- 4.0** | 132.3 +- 3.3 | 132-133 again (the tape: 133) |
| feet, left to right (mm) | 70 | 69.6 +- 2.6 | 70.7 +- 2.8 | **69.4 +- 1.7** | 72.3 | matches |
| legs' give, sag (deg per kg cm) | 4 | 8.2 +- 1.2 | 6.1 +- 0.7 | 5.9 +- 0.6 | 4.3 +- 0.4 | more than the model; the runs 1.5 +- apart |
| twist: LF+RB longer than RF+LB (mm; `leg_dz_mm` 0.17 each way = 0.34) | 0.34 | -1.15 +- 0.23 | -0.60 +- 0.14 | **-0.71 +- 0.11** | 0.00 +- 0.08 | **the other way round from the model** |
| servo dead time (ms) | 50 | 73 +- 13 | 76 +- 12 | 74 +- 9 | 75 +- 7 | as boot 15 |
| servo time constant (ms) | 70 | 61 +- 16 | 61 +- 15 | 61 +- 11 | 50 +- 8 | matches |
| tip delay | | at limit | at limit | at limit | | not measured |

**The fit's own test fails, as on boot 15.** The held-out poses (16 over
both runs, never used by the fit): the model as it is, given the fitted
IMU offset, predicts them to **0.58** degrees rms; the fitted model to
**0.86**. Run by run: 0.67 against 1.05, and 0.47 against 0.75. The
fitted set explains the runs' own ticks (0.64 degrees rms against the
routine's rigid prediction's 1.99) but does worse on poses it did not see:
it is bending the model to the run, not finding Kilo.

**The tips: 5 in each run, all real, all weak.** A tip is the measurement
itself: a sweep slides the body over three feet until he tips onto the
lifted foot, the routine sees the jump and ends the sweep. Run 1 tipped in
the left front, right front, left back, left front leaning away and left
back leaning toward sweeps; run 2 the same but the left front, and the
right front leaning away tipped as its foot came up (already 3 degrees
over while lifted: `how=up`, the sweep cut to 3 mm). The right back sweep
never tipped in either run (a slow lean) and the left front leaning
toward never did either. They did not hurt the data: no fall, the body
caught each on the lifted foot, and the end of the run was normal. What
hurt is how they fell: 1.0 to 3.5 of the 5 degrees a clean tip falls,
under 60 % in 7 of the 9 crossings **[recording]**; lifting the left
front foot leaned the body 1.5 to 1.9 degrees at once. **[inferred]** The
lifted foot does not clear the floor by much, or the legs give under the
three-foot load (the fit's sag of 6 to 8 says they give more than the
model's 4). Weak tips put the crossings 6 to 13 mm ahead of the model's
in the flat sweeps, which is all the centre of mass "11.7 mm ahead" rests
on; boot 15's cleaner tips said 4.3, which is in the model.

**The centre of gravity's height is still not measured.** `com_dz_mm` 3.4
(2026-12-02, fitted to the righting pop, not measured) stays as it is:
both runs run to the fit's stop (-40 mm), as every run has. The height is
read from the sweeps leaning sideways against the flat ones; of the four
leaning sweeps two tipped in run 1 and three in run 2 (one of them as the
foot came up, which gives no crossing), 31 to 58 % of a clean tip, and the left front leaning
toward its foot was a slow lean both times. It cannot be had from
this routine until the lifted foot clears; the kitchen scale (`kilo model
scale`) measures it in 10 minutes.

**The twist disagrees with the walks.** The walks' replay put 0.34 mm
into the model (2026-12-02: the left front and right back legs longer);
the self-measurement's twist sweep (both runs, each significant) says 0.7
mm the other way, and boot 15's said 0. **[inferred]** Either the walks'
0.34 is the diagonal rocking the replay cannot otherwise make (that
section said the dynamic part is larger than the static), or something
changed on Kilo between boot 15 and 23; the roll offset moving 0.5 degrees
in the same time (0.29 to -0.22, both turned pairs) points the same way.
Neither is applied.

### The legs' give and the sway (`kilo model fit`: the quick lifts, the head and the tail)

| number | model | run 1 | run 2 | both | +- (both) | verdict |
|---|---|---|---|---|---|---|
| left front leg's give (times the others) | 1 | 0.20 (the search's floor) | 0.70 | 0.20 | 0.39 | weak: at the floor in two fits |
| right front | 1 | 1.33 | 1.70 | 1.43 | 0.39 | within 2 +- |
| right back | 1 | 2.50 | 2.50 | 2.50 | 0.47 | the one give both runs call different |
| left back | 1 | 0.83 | 0.45 | 0.70 | 0.47 | within 2 +- |
| sway side to side, Hz (0: none) | 0 | 7.0 | 6.5 | 7.5 | 0.8 | both runs |
| ...its damping | 1 | 0.40 | 0.39 | 0.37 | 0.11 | both runs |
| sway nose up and down, Hz | 0 | 11.0 | 11.0 | 8.4 | 2.0 | rough |
| ...its damping | 1 | 0.75 | 0.90 | 0.70 | 0.15 | within 2 +- |
| head: roll at +45 less at -45 (deg) | | +0.007 +- 0.006 | +0.010 +- 0.016 | +0.009 +- 0.007 | | not called: within its noise |
| tail | | -0.074 +- 0.046 | -0.038 +- 0.016 | -0.056 +- 0.023 | | not called |

The two runs agree with each other within their +- on every number. On
the runs themselves the fitted numbers bring the roll from 1.30 to 0.87
degrees rms (the pitch 0.57 to 0.63: worse). The head's and the tail's
directions are too small to call (hundredths of a degree): `pan_sign` and
the tail's `sign` stay unverified; the owner's eyes (self-measurement.md,
"With you", 3) remain the way.

### Replayed on everything else: neither fit carries over

`kilo model score` over all of `~/kilo-logs` (now with the
self-measurements in it again: boots 13, 15 and 23), the model as it is
against each candidate. Pitch / roll rms, degrees:

| | b23 self-measurement, run 1 / run 2 | b23 trot (unseen) | b22 trots | fit set (45 372 ticks) | held out (13 761) |
|---|---|---|---|---|---|
| **the model as it is** | 0.63 / 1.35, 0.51 / 1.24 | **0.50 / 0.91** | 0.64 / 1.11, 0.72 / 1.30, 1.41 / 1.44 | **0.70 / 1.22** | **0.79 / 1.13** |
| `kilo model fit` (both): gives LF 0.2, RB 2.5, sway 7.5 Hz / 0.37, 8.4 Hz | 0.47 / 0.93, 0.79 / 0.85 | 0.66 / 1.10 | 0.85 / 1.55, 0.52 / 1.59, 0.93 / 1.31 | 0.83 / 1.23 | 0.90 / 1.39 |
| ...only its two significant ones: RB 2.5, side sway 7.5 Hz / 0.37 | 0.57 / 0.94, 0.73 / 0.85 | 0.61 / 0.99 | 0.77 / 1.35, 0.62 / 1.61, 1.20 / 1.39 | 0.79 / 1.20 | 0.88 / 1.28 |
| `kilo measure fit` (turned): sag 5.9, twist -0.71, IMU 2.17 / -0.23 | 0.60 / 0.83, 0.68 / 0.86 | 0.69 / 1.28 | 0.77 / 1.78, 0.60 / 1.44, 1.41 / 1.41 | 0.80 / 1.37 | 0.91 / 1.54 |

Every candidate explains the self-measurement better and every walk and
trot worse, the held-out ones most (the roll 1.13 to 1.28-1.54). The same
happened with the sway and the per-leg give on 2026-12-02. **So nothing is
applied**: the two runs agree with each other, but what they fit is not
what the body does when it walks. `protocol/spec.toml` is unchanged.

**[inferred] Why.** The self-measurement holds still poses and slow
slides with quick 5 mm lifts; on those the legs' give and a ringing at
6.5-7.5 Hz show. In a trot the feet are rarely all down long enough to
ring, and the judge's rocking already makes the support change; adding a
sway or a soft right back leg there adds motion he does not make. The
model would need the give and the sway only where the body is still, or a
judge whose contacts are springs, to use these numbers. That is a model
change, not a number.

### What the next floor run should include, and why

1. **The kitchen scale for the centre of mass's height** (10 minutes,
   `kilo model scale`): the routine has never measured it in five runs,
   and `com_dz_mm` 3.4 is a fit to the righting pop. Nothing else settles
   it.
2. **C5 C5 turned round again, with the owner watching each lifted foot**
   ("does it leave the floor?", self-measurement.md step 4): 7 of 9
   crossings fell under 60 % of a clean tip; whether the foot clears or
   the legs give decides whether the 11.7 mm centre of mass and the 6-8
   sag mean anything. If the feet do not clear, the routine's lift (5 mm)
   should grow before the next fit.
3. **A phone's level on his back, both ways round** (2 minutes): the roll
   offset moved 0.5 degrees since boot 15 (and the twist 0.7 mm); a level
   says whether the frame or the sensor moved.
4. **A trot, a walk and a crawl at their levels** on the same floor: the
   numbers above are judged on walks, and boot 23 had one trot.

## 2026-12-02: boot 22, nothing to fit, no number changed

- **No self-measurement**: C5 was not pressed on boot 22, so `kilo model
  fit` has nothing new.
- **The score on boot 22's three trots** (never in a fit): the gaits 1.11 /
  1.45 (pitch / roll rms, degrees), against 1.05 / 1.35 (boot 19), 0.94 /
  1.03 (20) and 1.07 / 1.21 (21). The forward trot at 144 to 201.6 scored
  0.65 / 1.11; the two turns in place 0.72 / 1.29 and 1.39 / 1.67, where
  the roll is worst. Details: movement-engine-results.md, "Boot 22".
- **No `[model]` value changed.** The two candidates do not have a second
  measurement that agrees: the trot's learned trim (0.077) was learned
  against a wrong gyro offset (walk-trial-results.md, "Boot 22"), and the
  trot's share of its push over the floor (0.82) comes, like boots 20 and
  21's hints, from a run the wall check refuses (he turned 26 degrees).
- **The tricks' prediction got worse, but not because of a model number**:
  the board's balance, newly on in the tricks, corrects toward a reference
  that starts at level, and pushes the moves from sitting about 4 degrees
  ahead of the model (movement-engine-results.md, "Boot 22"). Fitting the
  model to those moves would fit that fault.

## 2026-12-02: the engine's recordings (boots 18 to 21), and what is left

**The recordings.** All of `~/kilo-logs` as before, plus boots 18 to 21
(2026-11-22 to 12-01: the engine's walks, trots and crawls; 27 runs with
feet, about 18 000 scored ticks). The fit set is now the old one plus boots 18, 19
and 20; held out are the old held-out runs plus **boot 21** (the newest:
the engine's walks and trots, 4 861 ticks), which no fit has seen
(`kilo.measure.score.HOLDOUT`). The engine's posture moves ("?" runs, a
few dozen ticks each) are left out of the comparisons below.

**One number changed: a twist of the legs, 0.34 mm.** The left front and
right back legs stand 0.17 mm longer than commanded, the right front and
left back 0.17 mm shorter (`[model.correction] leg_dz_mm`, from 0). A
wobbly table: on four feet he rests on one diagonal, and lifting a foot of
the other lets him settle onto it. It is what the corners say (below) and
what every boot whose fit has a best value agrees on: boot by boot 0.22 to
0.82 mm, all the same way (8 boots: median 0.33 +- 0.08; boots 2 to 11 have
no best value inside 0 to 0.8). The first self-measurement (boot 13) found
0.3 +- 0.1 in its own way. The opposite way is clearly worse.

| pitch / roll, degrees rms | fit set (31 560 ticks) | held out (13 761) | of which boot 21 (4 861) | held-out walks |
|---|---|---|---|---|
| before (no twist) | 0.74 / 1.21 | 0.82 / 1.15 | 1.07 / 1.21 | 0.98 / 1.16 |
| **after (twist 0.34 mm)** | **0.73 / 1.19** | **0.79 / 1.13** | **1.06 / 1.21** | **0.96 / 1.14** |

A small gain (2 to 3 %), the same in the fit set and the held-out runs,
and the walk's predicted rock grows from 0.52 to 0.58 of what he really
rocks (the median over the walks of the roll's 5 to 95 % range,
predicted against read). On the planner and the engine it changes nothing
(they do not use `leg_dz_mm`); the virtual body (the walks' tests, the
judge) stands on the twisted legs.

**Tried and not applied** (each scored on the held-out runs; none helped
them, so none is in the model):

| what | fit set | held out | verdict |
|---|---|---|---|
| each leg's own give (left front 0.2, left back 2.5 times the others) and a leg-length pattern, fitted together with 12 other numbers | 1.21 -> 1.11 roll | 1.15 -> 1.16 roll; boot 21 1.21 -> 1.26 | **does not carry over**: the fit's way of bending the walks, not Kilo's legs. The quick lifts measure each leg directly (below) |
| centre of mass 8 mm lower (`com_dz_mm` -8) | 1.21 -> 1.20 | 1.15 -> 1.14; boot 21 a little worse | as on 2026-11-22: always "lower", never settled. The kitchen scale measures it |
| legs' give 2 instead of 4 | 1.21 -> 1.22 | 1.15 -> 1.21 | worse |
| tilt sensor offset 2.45 / 0.39 instead of 2.3 / 0.5 | 0.74 -> 0.75 pitch | 0.82 -> 0.83 | no gain: the 2.3 / 0.5 stay |
| the judge's support lag 46 ms instead of 55 | 1.21 -> 1.22 | 1.15 -> 1.16 | no gain |
| a sway (the body ringing on its feet: 5 Hz side to side, damping 0.25; 9 Hz nose up and down) | 1.21 -> 1.26 | 1.15 -> 1.20 | worse; also with the stairs' faster servo timing (75 + 40 ms): 1.29 held out. A fitted search went to 3 to 3.5 Hz and stayed worse than none |

**The walk's rock is still about half of what he does.** Predicted against
read (the roll's 5 to 95 % range): walks 0.58, trots 0.59, crawls 1.00
(the crawl rocks on purpose and the model has it). Where the rest is, by
which foot is in the air (the ten walks of boots 19 to 21, read less
predicted by the model without the twist; degrees, the median, and in how
many walks it has that sign; pitch + nose down, roll + left side down):

| foot up | pitch | roll | |
|---|---|---|---|
| left front | +0.9 (8 of 10) | +0.7 (9 of 10) | he drops onto the left front corner further than predicted |
| right back | -0.3 (8 of 10) | -1.0 (10 of 10) | ...and onto the right back corner: the same diagonal |
| right front | +0.2 (7 of 10) | -0.5 (10 of 10) | little beyond the roll every foot shares |
| left back | -0.1 | -0.5 (8 of 10) | none toward it |

(All four share about -0.4 of roll: on these floors he stood a little
less to his right than the 0.5 offset says.)

The twist is the static part of this (the left front / right back
diagonal); what is left is larger in motion than at rest. **Seen in the
self-measurement's stairs** (boot 15, the 4 mm and 7 degree roll jumps,
averaged): after a quick roll change he overshoots by about 13 % and
rings back at about **5 Hz** (a period of 10 ticks), damped within a
quarter second; nose up and down he does not overshoot. The judge has no
such ringing; but adding one (the "sway", now in the virtual body and the
model at 0: off) made the walks' prediction worse, not better: the
ringing alone does not make the walk's rock. So the missing piece is still
not identified from these recordings. What could be: each leg's give
differing (the quick lifts below measure exactly that, one corner at a
time, with nothing else moving), his turning as he tips (the model has no
yaw; docs/walking-and-balance.md §17), or the feet slipping. These
recordings cannot separate them; the new self-calibration run is built to.

### The self-calibration: script 3 (C5 twice), built 2026-12-02, not yet run on Kilo

The self-measurement routine (docs/self-measurement.md) now has three
more parts, before its check: **quick lifts** of each foot (5 mm in 60 ms,
held half a second, twice at each of two distances of his weight from the
edge of the other three feet: about 25 s in all), and **the head turned
and the tail swung** 45 degrees each way three times with the legs still
(12 s). Two minutes in all instead of 76 to 89 s. Then on the laptop
`kilo model fit RUN.krec` (`mind/kilo/measure/calib.py`) replays the whole
run in the virtual body and fits **each leg's give** (`give_lf` ..
`give_lb`) and **the sway** (side to side and nose up and down: frequency
and damping), each with a +- from blocks of 5 s of the run (times 4: what
the simulation below needs); and reads **which way the head and the tail go** from the roll
between the two sides. It prints the table and writes
`RUN.model-fit.json` and the change it proposes to `protocol/spec.toml` as
`RUN.model.diff` (only the numbers more than 2 +- from the model's;
`--apply` writes it and regenerates). `--walks` adds the floor recordings
to the replay.

**Checked in simulation only** (`kilo model fit --simulate`): runs made by
the same virtual body with planted numbers (each 25 % off at random from
left front 1.6, right front 0.7, right back 1.0, left back 1.3 times the
legs' give; sway 4.5 Hz / 0.25 and 8 Hz / 0.6; servos 70 + 45 ms; the head
+0.08 and the tail -0.04 degrees of roll at 45 degrees), the IMU's noise
and 1/16 degree steps, then fitted from the model's numbers. Two runs
(the +- here are the blocks' own, before the factor 4):

| number | run 1: planted -> fitted (+-) | run 2: planted -> fitted (+-) | verdict |
|---|---|---|---|
| left front leg's give | 1.61 -> 1.61 (0.04) | 1.80 -> 1.81 (0.02) | recovered |
| right front | 0.86 -> 0.91 (0.05) | 0.71 -> 0.75 (0.02) | recovered |
| right back | 0.82 -> 0.71 (0.02) | 0.92 -> 0.87 (0.05) | within 0.1 |
| left back | 1.59 -> 1.50 (0.04) | 1.49 -> 1.35 (0.03) | within 0.15 |
| sway side to side, Hz | 4.08 -> 4.00 (0.22) | 4.06 -> 4.50 (0.14) | within half a hertz |
| ...its damping | 0.24 -> 0.50 (0.06) | 0.24 -> 0.30 (0.02) | rough |
| sway nose up and down, Hz | 9.3 -> 11.0 (0.5) | 6.5 -> 5.0 (0.3) | rough: within 2 Hz |
| ...its damping | 0.57 -> 0.40 (0.04) | 0.57 -> 0.60 (0.03) | rough |
| servo dead time + time constant, ms | 72 + 34 -> 45 + 58 | 60 + 40 -> 30 + 70 | only the sum (106 -> 103, 100 -> 100): **not fitted** by default |
| head, roll + less - (deg) | +0.16 -> +0.17, sign +1 | +0.16 -> +0.16, sign +1 | recovered |
| tail | -0.08 -> -0.08, sign -1 | -0.08 -> -0.07, sign -1 | recovered |

So: each leg's give to about a tenth, the side-to-side sway to half a
hertz, the head's and tail's directions; the nose-up sway roughly; the
servos' two times not apart. The blocks' own +- came out 2 to 8 times too
small (one run's blocks are not independent), hence the factor 4.

This checks the chain and that the script separates the numbers; it
cannot check that the virtual body is Kilo, and the real servos' play
(half a degree from hold to hold) is not in it, so the +- on Kilo will be
larger. The head's and tail's signs rest on a small signal (a tenth of a
degree at most, estimated): if Kilo's legs do not answer a mass that small
(the servos' dead band), the fit says "not called", and the owner's eyes
(docs/self-measurement.md, "With you", 3) decide.

### What only the owner can give, and what each buys

The list is in docs/self-measurement.md, "With you" (numbered steps):

1. **The kitchen scale** (10 minutes, a scale and some books): the centre
   of mass's height to about a millimetre, and its side to a few tenths
   (`kilo model scale`). Today: not measured; nothing else he has can.
2. **A phone's level on his frame** (2 minutes): whether the 2.3 degrees
   is the tilt sensor's mounting or his front legs. Until then the board
   is not told (below).
3. **Watching the head and the tail** during the self-calibration: a check
   on the head's and tail's directions.

### The tilt sensor's offset on the board: described, not done

The 2.3 / 0.5 degrees are applied only in the mind's predictions; the
board's own balance loop still leans against them (it holds him about a
degree nose up when he stands). Doing it on the board is small in code:
`body_tick` (`body/src/core/body.cpp`) would subtract
`KILO_MODEL_CORRECTION_IMU_*_DEG` (already in the body's generated header)
from the attitude before the balance, the reflexes and TELEMETRY see it.
It is not done, for two reasons: it is right only if the 2.3 is the
sensor's mounting (the level on the frame, above, decides); and every
prediction of a reading in the mind adds the offset today (the replay,
the state estimate's table, the tricks' checks, the stream's predicted
attitude being changed now by other work), so the change has to take the
offset out of all of them at once, and the recordings made before it keep
the offset in (the replay would have to know which boot read what). One
place, one switch, after the level reading.

## The recordings (2026-11-22, the first fit: this section and the ones after it are that day's)

Every `.krec` in `~/kilo-logs` (each piece of each boot counted once): 42
runs with foot streams, 27 153 scored ticks (9 minutes), boots 2 to 17
(2026-11-17 to 11-22): the old walk, the new walk, the old trot, the long
trot, the crawl, three self-measurement runs. Boot 3 is left out (Kilo was
walked in a hand). The first 25 ticks of each run, and ticks tilted past
20 degrees, are not scored.

- **Fit set** (the fitting may look): boots 2, 6, 8, 11, 13 and the first
  self-measurement run of boot 15; 18 253 ticks.
- **Held out**: boot 14 (old trot, long trot, crawl, walk), boots 16 and
  17 (the new walk and trot of 2026-11-22) and the second self-measurement
  run of boot 15 (Kilo turned round); 8 900 ticks.

## The score, before and after

"Before" is the model as it was this morning, "after" with the numbers
below applied; both on the same judge. "Planner" is what the Pi's walk
planner itself predicted for each tick (it ignores the servos' delay and
assumes he never tips), for comparison.

| | planner, as sent | model before | before + only the IMU offset | **model after** |
|---|---|---|---|---|
| fit set (pitch / roll) | 2.21 / 1.65 | 2.37 / 1.40 | 0.74 / 1.31 | **0.66 / 1.19** |
| **held out** | 2.33 / 1.80 | 2.49 / 1.58 | 0.79 / 1.47 | **0.64 / 1.11** |

The held-out recordings, one by one (pitch / roll, degrees rms):

| recording | what he did | ticks | before | after |
|---|---|---|---|---|
| boot 14, run 1 | walk (old) | 110 | 2.66 / 0.76 | 0.82 / 1.19 |
| boot 14, run 2 | long trot | 993 | 2.07 / 1.90 | 0.64 / 1.29 |
| boot 14, run 3 | crawl, walk | 1437 | 2.20 / 2.03 | 0.61 / 1.32 |
| boot 14, run 4 | trot | 443 | 2.07 / 2.21 | 0.78 / 1.49 |
| boot 15, run 2 | self-measurement, turned | 4093 | 2.76 / 1.09 | 0.60 / 0.88 |
| boot 16, run 1 | walk (new), guard backing off | 136 | 2.30 / 2.06 | 0.52 / 1.24 |
| boot 16, run 2 | walk (new), trot 201 mm/s | 1552 | 2.35 / 1.64 | 0.67 / 1.09 |
| boot 17, run 1 | walk (new) | 136 | 2.41 / 2.32 | 0.89 / 1.81 |

Read:

- Most of the pitch gain is one number, the tilt sensor's offset (2.3
  degrees). The rest of the gain, in both pitch and roll, comes from the
  legs giving under load, the wider track and the centre of mass further
  back, and the judge's two settings.
- The roll gets better in 7 of the 8 held-out runs; the one that gets
  worse (boot 14's short old walk) is 110 ticks.
- The trot's and the crawl's runs gain most in roll; the new walk's least
  (boot 17: 2.32 to 1.81).
- What is left (about 0.6 degrees of pitch, 1.1 of roll) is near what the
  data itself allows: the self-measurement found the same pose held 0.14
  to 0.30 degrees differently each time and approached from two sides 0.6
  to 1.0 degrees differently (play in the joints), which no model here
  has.

### The boots since, all unseen

`kilo model score` on each later boot's floor runs (the gaits; none of it
in the fit), pitch / roll rms, degrees. The details are in
movement-engine-results.md under each boot.

| boot | what | ticks | the model |
|---|---|---|---|
| 18 (2026-11-22) | the forward walk | | 0.59 / 1.01 (all 0.65 / 1.39) |
| 19 (2026-12-01) | the engine's walk, crawl, trot | 3793 | 1.05 / 1.35 |
| 20 (2026-12-01) | walk, crawl, trot, one sit | 5317 | 0.94 / 1.03 |
| 21 (2026-12-02) | walk at 23.2 and turning, trot to 201.6 | 4861 | 1.07 / 1.21 |

On unseen floor runs the model stays near 1 degree of pitch and 1 to 1.4
of roll, against 0.64 / 1.11 on the held-out runs above: it predicts the
gaits a little worse on the engine's walks than on the recordings it was
judged on, and the fast posture moves (a sit, a rest: 4 to 6 degrees of
pitch) worst of all.

## The numbers

Each was fitted by replaying all of the fit set again and again (a search
one number at a time, two rounds, the legs' give held at 4 and the length
at 128 while the rest moved; `kilo model score --fit` does the same), then
checked boot by boot around the search's end point: each boot's own best
value. Simulated, not observed on Kilo.

| number | model before | fit set | held out | boot by boot (median, +-) | applied | verdict |
|---|---|---|---|---|---|---|
| tilt sensor offset, nose down (deg) | 0 | 2.32 | 2.33 | 2.32 +- 0.07 | **2.3** | measured (the self-measurement: 2.39) |
| tilt sensor offset, roll (deg) | 0 | 0.50 | 0.67 | 0.63 +- 0.10 | **0.5** | measured (the self-measurement: 0.29; the floors differ) |
| legs' give (deg per kg cm) | 0 | 3.5 | 4.3 | 4.35 +- 0.7 | **4.0** | measured; the rear-up plays need at least about 3.8, the self-measurement 4.3 |
| left hind leg's give (times the others') | 1 | 1.27 | 1.72 | 1.6 +- 0.2 | 1 (unchanged) | probable: softer in 8 of 9 boots; not applied (below) |
| right hind leg's give | 1 | 0.36 | below 0 | 0.3 +- 0.3 | 1 (unchanged) | probable: stiffer; not applied (below) |
| left front leg's give | 1 | 0.1 | no best value | 0.1 +- 0.1 | 1 (unchanged) | **not settled**: the fit set says stiffer, the held-out runs are best at 1.0 to 1.3 |
| right front leg's give | 1 | 0.78 | 0.50 | 0.97 +- 0.1 | 1 (unchanged) | like the others |
| centre of mass forward (mm, correction) | 0 | -1.7 | -3.7 | -1.8 +- 0.6 | **-3.0** | measured: 4.4 mm ahead of the shoulders' middle standing (hand 7.5, self-measurement 4.3); the walks predict as well at -2 as at -3, the rear-up plays need -3 or further back (below) |
| centre of mass to the left (mm) | 0 | +0.3 | +0.6 | +0.4 +- 0.3 | 0 (unchanged) | matches 0 |
| centre of mass height (mm) | 0 | -19 | -15 | -20 +- 5 (spread 14) | 0 (unchanged) | **not measured**: always "lower", but it trades against the legs' give and the judge (below) |
| feet left to right (`LEG_W_MM`, mm) | 65 | 69.9 | 73.1 | 72 +- 1.3 | **70** | measured (the owner's tape: 70) |
| feet front to back (`LEG_LB_MM`, mm) | 123 | 124 | 104 | 126 +- 5 (spread 12) | 123 (unchanged) | **not measured** by these runs (below) |
| servo dead time (ms) | 50 | 56 | 56 | 58 +- 3 | 50 (unchanged) | 55 +- 5 predicts the same within the search's noise: not worth re-timing the walks |
| servo time constant (ms) | 70 | 63 | 72 | 68 | 70 (unchanged) | matches |
| left front servos' extra delay (ms) | 0 | -3 | -6 | -6 (spread 28) | 0 (unchanged) | no sign of a slow left front servo |
| each leg longer than commanded (mm) | 0 | 0, -0.1, +0.2 (LF, RF, RB; LB the reference) | | | 0 (unchanged) | none |
| the judge: weight held by three feet from mm inside | (10 or 3) | 0 | (4) | 0.1 | 0 | the floor holds him as soon as the weight is inside, as docs/movement-engine-results.md §2 found |
| the judge: support lag (ms) | (0 or 50) | 70 | 68 | 68 (spread 23) | 55 | the feet on the ground lag the plan more than the swing does |

The search is noisy: replaying the same model with a number moved by a
hair can change the fit set's total by about 2 %, because a tip a tick
earlier or later changes a whole stretch. Numbers whose gain is smaller
than that are left as they were (the servo timing).

### What it says about Kilo (simulated, from the recordings)

- **His legs give**: about 4 degrees per kg cm of load on a servo, the
  same number the rear-up plays (2026-11-21) and the self-measurement
  found. On four feet that is a soft table: the leg that carries most
  sinks most.
- **Probably, the left hind leg gives more than the right hind** (half
  as soft again against twice as stiff, in the walks' fit). That is the
  self-measurement's "lifting the left front or the right back foot
  leaned the body 1.2 to 2.1 degrees at once" and the rear-up's "the left
  side sits lower when the hind legs carry him". Put into the rear-up's
  model, it predicts the roll boot 17 read at "back" (about +4 degrees; Kilo
  +3.3 and +4.2; with the legs alike the model says +0.5), which the fit
  never saw. **Not applied**, for two reasons: with the other numbers in
  place it hardly improves the walks' score (held out 0.62 / 1.10
  with it, 0.64 / 1.11 without), and with it the rear-up's check predicts
  that today's symmetric stage 1 still tips him left (stopped by its push
  watch or the 8 degree roll limit in every band), so the trick would no
  longer pass its own check. That makes it a trick decision, not a model
  one: the next play of stage 1 (A1) is the test. If he tips left again
  with both hind legs told the same, it is this, and the values are
  `servo_give` 1.5 on joints 11 and 15, 0.5 on 10 and 14
  (`kilo model score --set give_lb=1.5 --set give_rb=0.5` shows them).
  **Tested on boot 20 (2026-12-01): he did not tip** in three plays (the
  roll on the tripod +1 to +3 degrees, steady), so these values are
  rejected; a left side 1-3 mm lower under load remains possible
  (rear-up-trick-results.md, "boot 20").
- **The left front leg is not shown to be weak.** The walk drifts left
  (docs/walk-trial-results.md) and he drops further onto his left front
  corner; the recordings here cannot tell whether that leg gives more:
  the older boots say it is stiffer than the others, the newer ones say it
  is like them. The drift is a turn (yaw), which the model does not have
  at all, so it cannot be fitted here.
- **The centre of mass is 3 mm further back than the hand measurement**
  (4.4 mm ahead of the shoulders' middle), where three kinds of data meet:
  the walks put it 1.7 (fit set) to 3.7 mm (held out) back, +- 0.6 boot by
  boot, and predict as well at 2 as at 3; the self-measurement said 3.1;
  and the rear-up plays of 2026-11-19..21 rock back onto the tail at
  "gather" in the model only from about 3 mm back (at 2 he rocks half way:
  +15 degrees nose up against Kilo's +23; at 3, +19.6, rocking back at the
  same moment as Kilo did). Before the judge's support lag was in, the
  trots wanted it 4 to 5 mm back and the walks not at all; with it the
  gaits come within about 2 mm of each other.
- **The feet stand about 70 mm apart left to right**, as the tape said,
  not the 65 the model had.
- **The righting kick is not explained by these numbers.** On his back
  (boot 16) the kick turned him 31 to 33 degrees; the simulator on the one
  model says 54 to 69 (on the tricks' old numbers 58 to 74). What decides
  it there is the outline of his back, which has never been measured
  (docs/righting-results.md), not the centre of mass or the legs.

### What the recordings cannot tell apart

- **The tilt sensor mounted 2.3 degrees nose down, or the front legs
  about 5 mm shorter than the back ones.** Every recording reads the same
  either way: the model carries it as the sensor's offset
  (`[model.correction] imu_pitch_deg`), which predicts the readings in both
  cases. A level on the frame settles it (below, 1). Until then the
  offset is NOT sent to the board (it would make the board's balance loop
  stop leaning against it, which is right only if it is the sensor); the
  board keeps leaning about a degree nose up when he stands (docs/
  movement-engine-results.md §3).
- **The height of the centre of mass against the legs' give and the
  judge's tipping.** The fit always wants it lower (10 to 50 mm), but the
  amount swings from boot to boot, and the self-measurement ran into the
  same wall: the model is missing something about how he tips (the
  self-measurement's tips are 2 to 3 times slower than a pendulum), and a
  lower centre of mass is the fit's way of imitating it. Not applied.
- **The feet's front-to-back spacing.** The walks do not care (one
  millimetre of the spacing changes the score by less than the search's
  noise); the self-measurement's pitch stairs prefer 128 to 132 mm, by
  0.02 degrees. The tape's 133 is the feet; 123 is the shoulder axles. If
  the feet stand 5 mm outside the shoulders the cause is the shoulders'
  calibration, and the model should stay at 123 with the feet's x offset;
  if not, the spacing is wrong. Below, 3.
- **The left front leg's give** (above): the two halves of the data
  disagree.
- **The servos' dead time against their time constant**: they trade (55 +
  60 ms predicts like 50 + 70).

## What changed in the model (protocol/spec.toml)

- `[model.correction]`: `com_dx_mm` -3.0, `sag_deg_per_kg_cm` 4.0,
  `imu_pitch_deg` 2.3, `imu_roll_deg` 0.5. The tilt offsets are what the
  sensor reads standing level, for everything in the mind that predicts a
  reading; the board is not told (above).
- `LEG_W_MM` 65 -> 70 (also the body's own parameter: the body's balance
  loop uses it for its roll lever; a body flash takes it, and a body that
  saved its parameters keeps 65 until `kilo param` sets it).
- **The tricks' separate model is gone** (`[model.views.tricks]`: its
  centre of mass 5.5 mm back and 5 mm to the right, its own tilt offsets
  1.9 and 2.0, the tail's droop 16). The tricks' dynamics, the rear-up, the
  intent layer's moves, the righting experiment and the state estimate
  now all read the one model (`kilo.tricks.dynamics.NOMINAL`). Two views
  remain: the trot's fitted pendulum (its centre of mass 3.5 mm is the
  trot's effective one, fitted to its floor rock, and stays), and the
  rigid fit of the falls of 2026-11-17 (`tricks_rigid`, a record of Kilo
  before his right hind shoulder was re-seated; it keeps that day's
  numbers: the centre of mass at the hand measurement, 2 mm to the right,
  the sensor reading 1.9 on that floor; with the one model's 3 mm back its
  rigid legs put the sink 5 degrees higher than Kilo was).
- The gaits' joint ranges in `kilo/calibration.py` (what the calibration
  check asks of each servo) moved with the feet: the crawl backward now
  asks the hind shoulders for -80 and -79.9 degrees, their limit (-79.4
  before).
- The virtual body (`kilo.vbody.physics`) can now give its legs and time
  each leg's servos as the model says (`legs_give`). The walks' virtual
  body in the tests stays rigid; the score's judge turns it on.

## What will look different on the floor

Simulated and reasoned, not seen:

- **The walk**: planned for a centre of mass 3 mm further back and feet 5
  mm wider apart; its sway leans him up to 1.6 degrees instead of 0.9;
  its least margin -3.1 mm instead of -3.5.
- **The crawl**: leans a degree less (12.8 degrees of roll instead of
  13.8): the wider feet need less.
- **The trot**: its foot placement is its own fitted pendulum and does
  not change; the diagonal it rocks on is 5 mm wider in the plan.
- **Standing down to resting** (the intent layer's move): the front
  knees first, then the rest (until today: the front legs, then the hind
  legs). Its centre of mass keeps 8.7 mm inside the feet; the move's bar
  came down from 10 to 8.5 mm (`kilo.intent.moves.MARGIN_MM`), because the
  body's own all-joints-at-once change, which he would use otherwise,
  keeps only 5.8. Resting up to standing: as before (hind legs first),
  8.7 mm. Standing and sitting: as before. Sitting and resting: still not
  shipped (he goes through standing).
- **The rear-up**: the same keyframes and guards; only the pitch the model
  expects at each keyframe moved (0.4 to 1.2 degrees lower: the sensor's
  offset and the centre of mass), which is what `kilo log trick` compares
  against. Its check
  passes in all three stages.
- **The righting experiment (B1)**: the same moves; on the one model they
  no longer reach their own bar in the simulator (from a side onto his
  belly 69 of 95 runs, was 89; from his back 52 of 76, was 68: the
  centre of mass in the middle instead of 5 mm right). B1 still plays
  them as the experiment they are.
- **What the state estimate expects**: standing at 2.3 degrees nose down
  (the sensor's offset) and 0.5 of roll, sitting and resting likewise.
- **The board**: nothing until it is flashed; then its roll lever is 70.

## What the owner could do on the robot

Superseded on 2026-12-02 by the list above ("What only the owner can
give") and docs/self-measurement.md, "With you": the level on the frame
and the kitchen scale remain; the slow-motion video of the left front leg
is replaced by the self-calibration's quick lifts (each leg's give, from
his own sensor); the photo of the feet against the shoulders (123 or 133
mm front to back) is not needed for prediction (the replay cannot tell the
two apart).
