# The movement engine: what the recordings already say

For [movement-engine.md](movement-engine.md), Part one A: the seven
questions that could be answered without Kilo, from the flight recordings
on the laptop. Done 2026-11-22. Nothing new was tried on Kilo.

**What the numbers come from.** Every `.krec` in `~/kilo-logs` and
`~/kilo-logs/from-server`: 14 boots of the card, 2026-11-17 to 11-21, mind
builds fdc41a79, 21d13ba7, b684222a, f3020d5e and 0a4c7465. The same boot
is in several files (the card's copy, the server's, one file per run);
each piece of it is counted once. Movement in them: the **old** walk (the
diagonal pairs, replaced on 2026-11-22), the **old** trot, the long trot,
the crawl, 14 tries of the old rear-up designs, one self-measurement and
six falls. The new walk has never walked, so nothing here is about it
directly.

**To recompute** after the next floor runs (fetch the card first, as in
docs/walk-trial.md):

```
PYTHONPATH=mind python mind/tests/enginestudy.py all
```

(`inventory`, `link`, `margin`, `balance`, `lag`, `estimate`, `getup`,
`tricks` one at a time.)

**Confidence words.** *Measured*: read directly from the recordings.
*Inferred*: worked out from measurements with a stated assumption.
*Not determined*: the recordings cannot say, and why.

## 1. How late is the link?

**Question.** How short can the stream's look-ahead be, and how fast can a
decision in the mind reach the servos?

**Numbers** (38 walk runs, 17 926 ticks in GAIT, all five builds; old walk,
old trot, long trot, crawl):

| what | value |
|---|---|
| a FEET frame sent, to its tick's TELEMETRY back (look-ahead 5 ticks = 100 ms) | median 99 ms, 5-95 % 81-100, smallest 77 ms; none under 60 |
| the body's queue | 3 or 4 ticks in 99.8 % of ticks; 0-2 only in the first two ticks of a stream |
| underruns, late FEET (the body's STATS) | 0 and 0 in every boot (one underrun at the very end of two runs) |
| TELEMETRY arrival jitter (above the fastest arrival in its second) | median 0.6 ms, largest 2.7 ms |
| gaps between the mind's sends | median 20 ms; 29 over 40 ms, largest 80 ms (build 21d13ba7 had 60 ms stalls; f3020d5e and 0a4c7465 at most 40) |
| the mind's loop: a FEET's tick minus the newest TELEMETRY tick it had | 5 ticks in 86 %, 4-6 in 99.6 % |

**What it means.** The link and the mind's clock are very steady: a FEET
always reached the body at least 77 ms before it was needed, so about 65
ms of the 100 ms look-ahead was never used (the body reads FEET about
1.6 ms into its tick and reports about 5-9 ms in, inferred from
architecture.md §3a). A look-ahead of **3 ticks (60 ms)** would have kept
at least 25 ms in hand on every recorded tick, including the old build's
60 ms stalls; 2 ticks would have kept about 5 ms. With 3 ticks a reading
taken by the body reaches a changed command about 70-80 ms later (now
110-120), before the servos' own 50 + 70 ms.

**Confidence.** Measured (lead, queue, jitter, loop); the 25 ms and 5 ms
margins are inferred from the body's tick layout.

## 2. Does the planned support margin predict the rock?

**Question.** How far inside three feet must the weight be before the
third foot really holds it? (The two simulators disagree about the new
walk because one assumes 10 mm, the other about 0-3 mm:
walking-and-balance.md §16.5.)

**Numbers.** 681 swings of one leg alone (old walk 321, crawl 92, runs
mixing walk, crawl and trot 268). For each: the plan's smallest margin
(the model's centre of mass inside the three feet) and the measured tilt
about the tripod's diagonal toward the lifted corner, from the tick
before the lift to 60 ms after the landing (measured minus predicted):

| plan's margin | swings | tilt toward the lifted corner (deg, mean ± se) |
|---|---|---|
| 4 to 6 mm outside | 51 | +3.5 ± 0.2 |
| 2 to 4 mm outside | 86 | +3.4 ± 0.1 |
| 0 to 2 mm outside | 14 | +1.8 ± 0.2 |
| 0 to 2 mm inside | 100 | +1.7 ± 0.1 |
| 2 to 4 mm inside | 67 | +0.3 ± 0.1 |
| 4 to 6 mm inside | 76 | +0.1 ± 0.1 |
| 12 to 16 mm inside (the crawl, 14-tick swings) | 180 | +1.5 to +2.1 (a slow lean over 0.3 s, not a tip) |

**What it means.** The weight stops tipping toward the lifted foot
between about 0 and 2 mm inside the planned triangle, not at 10 mm: the
floor sides with the virtual body's own physics and RockingPhysics at 3 mm,
not at 10 mm. The self-measurement agrees (its tips came *after* the
centre of mass crossed the edge, tip delay 508 ms, never before). So the
new walk's +0.4 mm at the hand-over is at the edge: expect a small rock
there (about 1.5°), not the old walk's 4.8°. The engine should keep
**3 mm** inside three feet, not 10 (the crawl's 14 mm is far more than
needed).

**Confidence.** Inferred, medium. The swings with a margin from 2 mm
outside to 6 mm inside are the old walk's single-leg moments, 60 ms long
and followed by its two-feet phase, so their window is short and mixed;
the margin is the model's (the self-measurement put the centre of mass
3 mm further back, which moves each swing's margin by up to about 1.5 mm).
The new walk's floor try (B, item 8) settles it.

## 3. How much does the body's balance correction act?

**Question.** Does the body's own loop matter in gaits, or only standing?

**Numbers** (every TELEMETRY of the 14 boots, 98 915 frames):

| mode | frames | balance on | held (frozen) | correction when on: median, 95th pct, largest | attitude minus reference, median |
|---|---|---|---|---|---|
| IDLE (standing, sitting) | 44 514 | 22 % | 0 % | 0.75°, 4.7°, 21° | 2.8° |
| GAIT | 19 010 | 85 % | 64 % | 0.75°, 5.5°, 21° | 2.4° |
| TRICK, FALLEN, RECOVERING, LIMP | 35 391 | 0 % | | | |

Per boot the correction is mostly a steady nose-up lean of 0.3 to 1.2°
(pitch sd 0.2-0.6°) while the measured pitch stays 1.3 to 3° nose down of
the reference: that is the IMU's 2.4° mounting offset the
self-measurement found, which the body takes for a real tilt and leans
against slowly. The large values are boot 3 (Kilo in a hand) and moments
after falls.

**What it means.** In the gaits the loop is frozen two thirds of the
time (any foot up holds it) and otherwise carries a small steady lean, so
**it does not shape the gait**; standing it corrects small slow errors.
It is worth keeping on the board, as decided, as the layer that removes
slow error by itself; but today a fixed IMU offset is a large part of
what it "corrects".

**What the board reports today, against its role** (an independent layer
that takes poses, corrects error itself and reports it): it reports the
correction it carries (`corr_pitch`, `corr_roll`), the reference it holds
to (`ref_pitch`, `ref_roll`), the measured attitude and rates (so the
residual is the attitude minus the reference), whether the correction is
on or frozen (`BALANCE_ACTIVE`, `BALANCE_HELD`), which feet it corrects
through (`support`), its queue (`feet_queued`) and its tick time. It does
**not** report: whether a joint or slew limit cut what it was asked to
do; the joint angles it actually commanded (the JOINTS stream exists but
is in no recording); which part of the pose it could not reach; or its
own state of confidence (an IMU offset it has learned, a correction at
its limit). The engine needs the first two at least.

**Confidence.** Measured; that the steady lean is the IMU offset is
inferred (the same 2.4° the self-measurement fitted, on the same floor).

## 4. Does the servo lag change with the battery?

**Question.** One fixed lead for the servos, or track it live?

**Numbers.** The delay from the plan's attitude (no lag) to the measured
roll, by cross-correlation, in 10 walk and crawl runs (the trot runs'
plans hardly roll): median 123 ms, 105-127 ms, at 6644 to 7740 mV;
slope -0.4 ms per 100 mV (r -0.19): **no trend**. The model's 50 ms dead
time + 70 ms time constant gives about 120 ms on this measure; the
self-measurement fitted 70 ± 12 + 69 ± 15 ms.

**What it means.** One fixed lead is enough over the battery range seen.
Below 6.6 V nothing is recorded.

**Confidence.** Measured for 6.6-7.7 V, 10 runs, mostly the crawl; the
pitch axis gave one usable run only.

## 5. How good is the state estimate?

**Question.** Is the always-on estimate good enough to choose actions
from?

**Numbers** (`kilo.intent.replay`'s rules over every boot, TELEMETRY
counted where a posture had been asked for at least 3 s and the body was
idle):

| asked | agrees | wrong |
|---|---|---|
| stand | 99.7 % of 4 107 | 12 UNKNOWN (one 0.4 s stretch, 14° nose down) |
| sit | 100 % of 1 993 | |
| rest | 100 % of 24 906 | 8 ON_END (one 0.3 s stretch, being picked up) |
| limp | 100 % of 7 327 | |

363 changes of state in the 14 boots; only 2 were a resting state
flipping straight to another within a second. After a fall he is
almost never still before rc moves him (rc starts within 1.2 s), so only
65 frames judge the lying states: 61 agree with the attitude, 4 "on his
back" (by the righting tools' 30° rule) read ON_LEFT_SIDE.

**What it means.** Upright, the estimate is right and steady. Lying, it
is not tested: the recordings hold almost no still lying Kilo.

**Confidence.** Measured upright; not determined for lying (too few
still frames; the righting experiment's B1 falls will provide them).

## 6. How fast does he roll in a get-up, and how often did rc fail?

**Question.** The time budget of a get-up steered by the mind; what the
failures looked like.

**Numbers.** 9 falls with rc's tries in the boots (13 tries; 4 of the
falls in a hand, righting.md), plus one fall
with no try (boot 8, tail down: the body gave up at once, RECOVERY_FAILED).
On the floor (the six tries of righting-results.md, Kilo not in a hand,
plus boot 14's fall, whose hand is not known):

- 6 falls: 4 got up at the first try, 1 at the third (boot 8, on his left
  side: back onto his back, then the left side again, then up), 1 not
  tried (tail down). So **rc got him up at the first try in 4 of 6
  falls**; that is the owner's "didn't work 100 % of the time".
- Fastest roll in a try 272 to 579°/s (median 410); mean roll rate 44 to
  142°/s.
- The roll comes in bursts (rate over 60°/s): 42 bursts, median 0.16 s,
  5-95 % 0.08-0.76 s, rolling median 16°, up to 175°.
- He is still again 1.8 to 3.5 s after a try begins, which is rc's own
  1.78 s of moves plus 0.0-1.7 s.

**What it means.** One action's roll is over in 0.1 to 0.8 s, so a mind
looking every tick (now 40 ms: TELEMETRY is at 25 Hz outside a stream)
can see each action's result well within a second; switching after about
0.3 s with no progress in the roll fits the bursts.

**Confidence.** Measured, from few falls (6 on the floor); at 25 Hz the
fastest rates may be underestimated.

## 7. Do tricks play on schedule, and does the IMU follow the model?

**Numbers.** 14 trick runs, all old rear-up designs: 2 fell, 7 stopped by
a key, 5 refused (battery or busy); none ran to its end. The keyframes the
body reported starting (48) came 8 to 41 ms after the schedule (median
28), within what 25-50 Hz telemetry can resolve.

**What it means.** The body's player keeps time. Whether the IMU follows
the model off a plain stance is **not determined**: every recorded trick
is a rear-up design that has since been replaced (its library entry's
checksum no longer matches), so no prediction can be made for them, and
none is a three-foot paw trick.

**Confidence.** Measured (timing); not determined (the model check).

**Boot 16 (2026-11-22), the random mode's tricks** [measured, from the
mind's log; the random mode's tricks are not recorded as runs, so only
the log's TRICK_DONE times exist]. A5 started the behaviour runner, then
four more A5 presses asked for check_around, wash_face, stretch and sniff.
Each played to its end (TRICK_DONE DONE) 4 to 20 ms after its scheduled
length: check_around 4024 ms (4020 scheduled), wash_face 6135 (6120),
stretch 4587 (4580), sniff 3955 (3940); the runner's own sit moves alike
(1959 / 1940, 2370 / 2360, 2469 / 2460, 2474 / 2460, 2187 / 2180). The
two asked while another move was playing (stretch, then sniff 2 s later)
waited and played one after the other, as designed. They end in the
sitting pose; the state estimate said SITTING (pitch -26.5 to -27.0°)
0.3 s after wash_face and after each sit move, and had no time to settle
after check_around, stretch and sniff before the next move began. The six righting moves of the same boot played 9 to 14 ms
over their 2660 ms, their keyframes 31 to 37 ms after the schedule
(`enginestudy.py tricks`). Nothing odd, except that the distance guard
saw something 6 to 8 cm from his nose for 1.8 s during sniff (89.1 s:
eyes red, no action, as designed for a trick).

## What this changes in the proposal

- The stream's look-ahead can come down from 100 ms to **60 ms** (3
  ticks), which also shortens every loop through the mind to about 75 ms.
- The weight target for three feet is **3 mm inside**, not the 10 mm
  estimated for "lick a paw"; RockingPhysics at 10 mm should not be used
  to judge the new walk.
- The servo lead stays **fixed** (one number, refitted by the
  self-measurement), not tracked live.
- The get-up policy's "no progress" switch: about **0.3 s**.
- The body's correction is small and slow and mostly frozen in gaits, which
  fits it staying on the board as its own layer; the board's report must
  add what limits cut and what it commanded, and the IMU's fitted offset
  must reach the board, or it keeps leaning against a tilt that is not
  there.
- The new walk's floor try is still needed (item 2 is inferred); no trial
  is needed for the link delay or the battery lag.

## Step 2: the solver judged against the tuned planner (2026-11-23)

**Question.** Is the engine's step clock and solver (kernel/mind/engine,
docs/movement-engine.md step 2) at least as good as the hand-tuned planner
it replaces, gait by gait? The owner's rule: replace a gait only where it
is; the walk and the trot "looked REALLY good" on the floor.

**How it was judged** (simulation only; nothing was tried on Kilo). Both
the old planner (the C++ of main at 0142b79, built once more for this) and
the engine planned the same walks tick by tick with no body
(`engine-judge`); each plan was played on the virtual body with the
judge of docs/model-fit-results.md (RockingPhysics: the weight held by
three feet as soon as it is inside them, the support lagging 55 ms, the
legs giving as the model says) and the body's own balance loop, over the
whole cycles from tick 150 to 550. To recompute:

```
make -C kernel/host build/engine-judge
PYTHONPATH=mind python mind/tests/enginejudge.py table      # the gaits at the remote's speeds
PYTHONPATH=mind python mind/tests/enginejudge.py changes    # speed changes, stops, quick stops, steer
```

The columns: the plan's least margin of the centre of mass inside three
feet (mm, by the model); the measured roll and pitch swing per cycle
(degrees, peak to peak: how much he rocks); the rates' rms (deg/s); the
measured attitude against the one the plan predicted (rms pitch / roll and
the largest, degrees: how well the plan predicts the body); the speed over
the ground (mm/s); the fastest joint (deg/s; the body's slew allows 500);
ticks the body's slew or reach cut; and the largest error with the model
wrong (the centre of mass 3 mm back, 5 mm ahead or 3 mm right, the feet
133 x 69 mm, the servos slower or faster) and the falls among them.

| gait | speed | | margin | roll / pitch swing | rate rms | error rms | largest | speed | fastest joint | cut | model wrong: largest / falls |
|---|---|---|---|---|---|---|---|---|---|---|---|
| walk | 23.2 | old | +0.5 | 1.52 / 0.86 | 7.8 | 0.35 / 0.60 | 0.9 | 18 | 308 | 0 | 1.8 / 0 |
| | | **new** | **+3.5** | **1.42** / 0.91 | **6.4** | 0.35 / **0.54** | 0.9 | 17 | **277** | 0 | **1.4** / 0 |
| walk | 40.6 | old | +1.3 | 1.89 / 0.76 | 7.9 | 0.32 / 0.49 | 0.8 | 31 | 356 | 0 | 1.4 / 0 |
| | | **new** | **+3.4** | **0.97** / 0.81 | **5.8** | 0.32 / **0.46** | 0.8 | 31 | **330** | 0 | **1.3** / 0 |
| walk | 58 | old | +1.8 | 2.12 / 0.66 | 8.0 | 0.28 / 0.43 | 0.7 | 44 | 405 | 0 | 1.1 / 0 |
| | | **new** | **+3.4** | **0.63** / 0.69 | **5.2** | 0.28 / **0.41** | 0.7 | 45 | 407 | 0 | 1.2 / 0 |
| walk | 66.7 | old | +1.8 | 2.21 / 0.59 | 7.9 | 0.27 / 0.43 | 0.7 | 50 | 386 | 0 | 1.1 / 0 |
| | | **new** | **+2.5** | **1.13** / 0.64 | **5.7** | 0.26 / 0.40 | 0.7 | 52 | 432 | 0 | 1.3 / 0 |
| walk | 72.5 | old | +1.8 | 2.22 / 0.57 | 7.9 | 0.26 / 0.42 | 0.7 | 53 | 444 | 0 | 1.2 / 0 |
| | | **new** | **+2.7** | **1.00** / 0.60 | **6.0** | 0.26 / 0.44 | 0.9 | 56 | 459 | 0 | 1.4 / 0 |
| trot | 57.6 | old | | 0.88 / 1.02 | 14.0 | 0.34 / 0.61 | 1.1 | 32 | 295 | 0 | 1.6 / 0 |
| | | new | | 0.88 / 1.02 | 13.9 | 0.33 / 0.61 | 1.1 | 32 | 297 | 0 | 1.6 / 0 |
| trot | 100.8 | old | | 1.15 / 0.54 | 11.5 | 0.19 / 0.34 | 0.7 | 59 | 321 | 0 | 1.8 / 0 |
| | | new | | 1.01 / 0.52 | 9.7 | 0.18 / 0.31 | 0.6 | 59 | 310 | 0 | 1.8 / 0 |
| trot | 144 | old | | 2.25 / 0.91 | 20.1 | 0.38 / 0.67 | 1.4 | 77 | 362 | 0 | 2.0 / 0 |
| | | new | | 2.26 / 0.85 | 19.5 | 0.37 / 0.65 | 1.4 | 77 | 344 | 0 | 2.0 / 0 |
| trot | 180 | old | | 4.14 / 1.40 | 29.9 | 0.74 / 1.22 | 2.1 | 81 | 380 | 0 | 3.5 / 0 |
| | | new | | 4.10 / 1.07 | 24.9 | 0.77 / 1.26 | 2.1 | 83 | 379 | 0 | 2.7 / 0 |
| trot | 207 | old | | 4.75 / 1.35 | 29.8 | 0.89 / 1.45 | 2.4 | 85 | 451 | 0 | 3.2 / 0 |
| | | new | | 4.74 / 1.34 | 29.3 | 0.89 / 1.44 | 2.4 | 86 | 427 | 0 | 3.4 / 0 |
| crawl | 8.9 | old | +13.4 | 21.5 / 0.83 | 14.3 | 0.34 / 1.01 | 2.1 | 8 | 333 | 0 | 4.0 / 0 |
| | | **new** | +7.3 | **9.6** / 1.18 | **6.6** | 0.33 / **0.43** | **0.8** | 8 | 341 | 0 | **1.6** / 0 |
| crawl | 15.5 | old | +13.5 | 19.5 / 0.72 | 16.7 | 0.36 / 1.06 | 2.2 | 14 | 406 | 0 | 4.4 / 0 |
| | | **new** | +7.3 | **8.4** / 1.02 | **6.5** | 0.30 / **0.38** | **0.7** | 14 | 422 | 0 | **1.5** / 0 |
| crawl | 22.2 | old | +13.6 | 20.7 / 0.96 | 24.6 | 0.40 / 1.17 | 2.2 | 19 | 392 | 0 | 5.8 / 0 |
| | | **new** | +7.2 | **9.4** / 0.98 | **8.6** | 0.33 / **0.46** | **0.7** | 19 | 381 | 0 | **1.6** / 0 |
| crawl | 25 | old | +13.6 | 20.9 / 0.93 | 27.6 | 0.42 / 1.30 | 2.3 | 21 | 392 | 0 | 6.4 / 0 |
| | | **new** | +7.3 | **9.4** / 0.96 | **9.2** | 0.33 / **0.49** | **0.8** | 21 | 381 | 0 | **1.5** / 0 |

The changes (`changes`; from the change to the end; the old against the new):

| gait | asked | largest tilt (old / new) | largest error | done at tick |
|---|---|---|---|---|
| walk 40.6 | to 72.5 at tick 200 | 1.1 / 0.8 | 0.8 / 0.9 | |
| walk 58 | stop at 300 | 2.8 / 1.6 | 2.8 / 1.2 | 406 / 405 |
| walk 58 | quick stop at 300 | 2.6 / 2.5 | 2.6 / 1.2 | 370 / 380 |
| walk 58 | steer 1 at 200, back at 350 | 3.4 / 3.3 | 3.4 / 1.9 | |
| walk 58 | to the trot at 200 | 3.1 / 2.1 | 3.1 / 1.2 | |
| trot 100.8 | to 201.6 at 200 | 2.5 / 2.4 | 2.5 / 2.4 | |
| trot 144 | stop at 300 | 1.4 / 1.4 | 1.4 / 1.4 | 364 / 365 |
| trot 201.6 | quick stop at 300 | 2.4 / 2.6 | 2.4 / 2.6 | 343 / 328 |
| crawl 22.2 | stop at 300 | 11.9 / 6.3 | 2.9 / 1.4 | 535 / 548 |

No fall in any run, old or new.

Also on the virtual body's own physics (kilo.vbody.physics: the weight
held 5 mm inside three feet, rigid legs; not the judge), a stop at tick 400
(largest error against the prediction, old / new): the crawl 3.2 / 0.5°,
the walk 1.5 / 1.7°, the trot 1.3 / 3.0°. The trot's 3.0° comes as he
stands at the end of the stop; its feet are the old trot's within a
quarter of a millimetre and a tick (the feet now go in quarter
millimetres), and this physics' diagonal rock is sensitive to which feet
are within 0.6 mm of the lowest. The judge (RockingPhysics) has the two
stops equal. One run each; not followed further.

**What it means.**

- **The walk** (new: the weight 3.5 mm inside the three feet, solved
  every tick, in place of the fixed 1° roll and 3 mm fore-aft sway). By
  this judge it rocks about half as much at 40 to 72 mm/s (roll swing 0.6
  to 1.1° against 1.9 to 2.2°), a little less at 23 mm/s, keeps more
  margin (2.5 to 3.5 mm against 0.5 to 1.8), predicts the body as well
  or a little better, and walks as fast (within 1 mm/s; a little faster at
  66 and 72). Worse: its fastest joint is 30 to 45°/s faster at 66 and 72
  mm/s (432 and 459°/s, under the body's 500°/s, nothing cut), and with
  the model wrong its largest error is 0.1 to 0.2° larger at 58 to 72
  mm/s (1.2 to 1.4° against 1.1 to 1.2°; the case is the centre of mass 3
  mm to the right, which the solver cannot know of). Judged at least as
  good: **the solver replaces the walk**. Its weight target was chosen
  here: 3 mm let the walk rock least (0.6 to 0.9°) but its largest error
  with the centre of mass 3 mm right was 2.0 to 2.3°; 4 mm rocked more at
  23 mm/s (1.9°) than the old walk; 3.5 mm is the least that is not worse
  anywhere but those two columns.
- **The trot** has no weight target (two feet carry it); the engine keeps
  its timing (the swing growing with the speed a tick a step) and its
  landing on the fitted pendulum, now as the trot's row of the gait table
  and its landing rule. Equal or better on every column at every speed
  but one: with the model wrong at 207 mm/s its largest error is 3.4°
  against 3.2°, and its quick stop from 201.6 mm/s tilts 2.6° against 2.4°
  (and is done 0.3 s sooner). Judged at least as good: **replaced**.
- **The crawl** keeps the weight 8 mm inside (the old crawl 14 mm, which
  item 2 above found far more than needed): it rocks less than half as much
  (roll swing 8.4 to 9.6° against 19.5 to 21.5°: the old crawl rolls
  the body up to 14° to keep its 14 mm), predicts the body two to three
  times better, tips far less with the model wrong (1.5 to 1.6° against
  4.0 to 6.4°), at the same speed. Its static margin is smaller (7.2 to
  7.3 mm against 13.4 to 13.6), by choice; with 14 mm the engine's crawl
  was slower (16 against 19 to 21 mm/s at 22 to 25) and its joints faster.
  **Replaced**, at 8 mm.
- What simulation cannot show: whether the walk's smaller rock is real on
  the floor. The judge rocks far less than the floor: the recorded walk
  of 2026-11-22 (the old walk) swung 4.9° of roll a cycle at 58 mm/s and
  4.3° at 72 (`walkstudy.py floor`, 3 and 2 cycles), the judge's old walk
  2.1 and 2.2°. So the halving is the judge's; the floor may show less of
  it. Nor can it show whether the faster joints at the walk's top speeds
  keep up, or anything about slipping.
  The floor try (C4 at each level, B7/B5, A4, B4) settles it.

## Step 4: the paw wash judged on the body model (2026-11-23)

**Question.** Is the engine's paw wash (kernel/mind/engine/paw.h: a front
paw lifted on three feet, the face washed with it) safe to play on Kilo,
and does it keep the head clear of the paw (the owner's rule after the
original paw lick bumped his head: at least 10 mm)?

**How** (simulation only; `mind/tests/test_engine_tricks.py`). The trick
as the mind makes it (`engine-judge --trick paw_wash`), on the models the
random mode's library tricks are held to (mind/tests/test_alive_tricks.py):
the rigid quasi-static model on Kilo as designed and as recorded, both
paws, tempos 0.5 to 2; and the tricks' dynamics (kilo.tricks.dynamics: the
servos' lag, the legs' give, friction) with the trick's own guard, in the
fit and at the 19 corners of `dynamics.bands()`.

**Numbers.** The lean the engine chose: the body 7.0 mm back, rolled 5.1°
right side down (the left paw; mirrored for the right); the centre of mass
7.1 mm inside the three feet by the model with the paw up and at the
bottom of a stroke. A first version with 6 mm, a short hold of the lean
and the paw going straight up rocked onto the diagonal for 40 ms as the
paw left the floor (the right hind foot unloaded) on the dynamics; with 7
mm, the lean held until the servos have it (10 ticks) and the paw first
just off the floor (10 mm over 16 ticks), each of the three feet keeps its
load, the right hind's least about 12 g, in the fit and at the corners
tested (the centre of mass 4 mm further forward is the closest).

| check (tempo 1) | left paw, as designed | as recorded | right paw, as designed | as recorded |
|---|---|---|---|---|
| least margin of the centre of mass inside the support, all along | 6.4 mm | 6.7 mm | 6.4 mm | 3.2 mm |
| largest roll | 5.1° | 5.1° | 5.1° | 5.1° |
| largest single topple | 1.2 mm | 1.2 mm | 1.2 mm | 1.2 mm |
| least gap between the head and a front leg (either way the pan turns) | 17.0 mm | 17.0 mm | 16.7 mm | 16.7 mm |
| what touches the floor | the feet | the feet | the feet | the feet |

(The right paw on Kilo as recorded keeps less: the recorded right hind
shoulder sits differently, which the engine's model does not know.) On
the dynamics: no fall and no stop by the guard, the three feet carrying
him the whole time the paw is up (over a second).

**What it means.** By the models he stays on his three feet with room to
spare and the head stays clear of the paw by 17 mm (the paw cannot come
closer to the muzzle than its leg's plane allows with the head straight:
about 16 mm by the model's head, which is an estimate). Not known: whether
Kilo holds the lean as the model says (the self-measurement's 3-foot tips
came only after the mass crossed the edge, results §2), whether a paw at
the cheek looks like washing, and whether the head model is right.

### The stretch (kernel/mind/engine/stretch.h)

**How** (simulation only; `mind/tests/test_engine_tricks.py`): the
engine's stretch from STAND and from SIT at tempos 0.5 to 2, on the checks
the random mode's library tricks are held to (`alive_set.check`: the rigid
model as designed and as recorded, the head against the front legs) and on
the tricks' dynamics with the roll limit (15 degrees), against the library
stretch it replaced (`alive_stretch_stand`, `_sit` as of 7e45e73).

| check | engine, standing | library, standing | engine, from SIT | library, from SIT |
|---|---|---|---|---|
| least margin, designed | 34.4 mm | 34.4 | 34.4 | 34.4 |
| least margin, as recorded | 32.4 mm | 32.4 | 0.6 | 0.1 |
| nose down, held | 24.2 deg | 24.9 | 24.2 | 24.9 |
| largest topple, designed (recorded) | 2.5 mm (2.5) | 2.5 (2.5) | 3.5 (4.5) | 3.5 (3.9) |
| least gap, head to a front leg | 30.3 mm | 27.6 | 30.3 | 27.6 |
| dynamics (fit): largest roll, servo load | 0.8 deg, 0.72 kg cm | 0.8, 0.74 | 0.8, 0.72 | 0.5, 0.74 |
| time at the random mode's 0.75 | 3.9 s | 3.9 | 3.9 | 4.5 |

On the dynamics at five corners of the bands (the centre of mass 4 mm
forward or 3 mm to the right, slow servos, softer legs): no fall, no stop,
the roll under 3 degrees, every servo under 2.4 kg cm. The shake: both hind
feet 4.1 mm forward and back together, three swings in 0.6 s, nothing else
moving but the tail. As recorded (before the right hind shoulder was
re-seated), SIT itself rests on three feet: that is the 0.6 and 0.1 mm,
the sitting start, not the stretch.

## Step 3: stand, sit and rest as goals, judged on the body model (2026-11-23)

**Question.** What does the engine need to reason about sitting and lying,
what do the recordings say about those postures, and are the engine's
moves between them (kernel/mind/engine/posture.h) at least as safe as the
board's own posture change (every joint at once over 25 ticks, 0.5 s)?

**What the recordings say** (measured; every `.krec` of 2026-11-17 to
11-21, the stretches where a posture had been held 3 s or more, the board
idle; the same boot appears in several files, so the counts are of
distinct runs). TELEMETRY's pitch is nose down +, its roll right side up +.

| posture | what Kilo read | the model (the rest finder, the right hind shoulder re-seated) |
|---|---|---|
| SIT, 13 runs | nose up 26.1 to 27.2 (median 26.8); roll -1.7 to +2.1, one run +6.3 | nose up 26.1, roll +0.5, on all four feet; the haunches 2.8 mm above the floor |
| REST, 8 runs | nose down 1.4 (median, -1.8 to +1.8); roll -7.6 in the two runs of build b6, within 3 of level in the others | nose down 2.3, roll -7.8, on three feet (the left hind knee's pulse limit keeps that foot 10 mm up) |

The board's own changes, as recorded: STAND to SIT and back (42 and 30
recorded) reach 90 % of their pitch change in 0.50 to 0.53 s and never
pass their end pitch by more than 0.3; the roll stays within 1.5 (once
4.1). STAND to REST (5 recorded): the roll reaches 7.5 to 8.1 within
0.6 s (once 28, not explained); in the b6 runs it stays there, as the
model's three-foot rest says.

**What the model lacked, and what was added.** The Python tricks' model
(`kilo.tricks.stance`) already put him down on his feet, knees, haunches,
belly and tail; the engine had only the feet. The engine now has the same
rest finder in C++ (`engine/rest.h`), and the one model the numbers it
needs: how the board turns an angle into a servo pulse (`[model.servo]`
`dir`, `a2p_x1000`, `b_us`, `pulse_us`, which were typed in
`kilo.calibration` only) and the shoulder housing's size
(`[model.outline]` `hip_r_mm`, typed in `stance.py`). The two rest
finders agree on the three postures and 18 poses between them, with the
servos as asked, as the EEPROM has them and re-seated: pitch and roll
within 0.1 degree, the margin within 0.2 mm, the same contacts
(`mind/tests/test_engine_postures.py`).

**Estimated, not measured**: every number of `[model.outline]` (where the
haunches and the belly are: the frame's underside 24 mm below the
shoulder axles, its rear end 88 mm behind their middle, 30 mm to each
side). The recordings agree with the model where the feet carry him
(SIT's pitch within 0.7 degree), so they cannot say whether the haunches
touch when he sits (the model: 2.8 mm off the floor) or the belly when he
lies (11 mm off). **A movement that would measure them** (not built): from
SIT, the hind knees folded further 2 degrees at a time and held a second
each, the pitch logged: while the hind feet carry him the nose rises with
each step as the model predicts; from the step where the haunches touch,
it stops following. The same from REST with all four knees, for the belly.

**The moves** (the engine's at tempo 1; the rigid model with Kilo as
designed and as recorded, sampled 40 times a stage; the tricks' dynamics
with the servos' lag, the legs' give and friction, on the fit):

| move | the engine's way | time | least margin, designed (the board's own) | as recorded (the board's own) | largest roll in the dynamics (the board's own) | largest servo load, kg cm (the board's own) |
|---|---|---|---|---|---|---|
| stand to sit | all at once | 0.6 s | 34.4 (34.4) | 1.5 (1.5) | 0.5 (0.5) | 0.43 (0.43) |
| sit to stand | all at once | 0.6 s | 34.4 (34.4) | 0.2 (0.2) | 0.5 (0.5) | 0.42 (0.42) |
| stand to rest | front legs, then hind | 1.2 s | 8.9 (3.2) | 12.2 (6.3) | 7.3 (6.3) | 0.72 (0.77) |
| rest to stand | hind legs, then front | 1.2 s | 8.4 (3.2) | 11.5 (6.0) | 6.7 (6.7) | 0.67 (0.63) |
| sit to rest | up to stand, then as stand to rest | 1.8 s | 8.9 (2.7) | 0.2 (0.1) | 7.3 (6.7) | 0.72 (0.69) |
| rest to sit | up to stand (hind first), then down to sit | 1.8 s | 8.4 (2.6) | 1.5 (0.6) | 6.7 (6.7) | 0.67 (0.61) |

(The engine's own sampling, every 2 degrees, finds rest to stand's worst
moment at 8.0 mm; its rule is 7.5. "As recorded" is Kilo before his
right hind shoulder was re-seated: SIT itself is then on three feet, 0.2
to 1.5 mm inside, for the board's change as for the engine's.) In the
dynamics, at tempos 0.5, 1 and 1.5 and, at 1 and 1.5, at all 19 corners
of `dynamics.bands()`: no fall, no stop by the roll limit (25 degrees),
no servo over 2.4 kg cm, and he ends where the state estimate reads the
posture asked for.

**What it means.** By the models the engine's moves keep his weight two
to three times further inside his feet than the board's own change when
he lies down or gets up, and are the same move when he sits or stands.
Lying down, the dynamics roll him 1.0 degree further on the way than the
board's change does (both end rolled 6 degrees onto three feet). Getting
up and lying down take 1.2 s instead of 0.5 s. Not known: whether the
floor agrees (none of this has run on Kilo), and whether the haunches or
the belly carry him, which would change the attitudes the estimate
expects, not the safety of the moves (the model's are on the feet,
further from the edge).

## Boot 19: the engine's first floor run (2026-12-01, from the recordings)

Build cfb01b9 on the card (`KILO_REAR_UP=1 KILO_RIGHTING=1 KILO_INTENT=1`):
the POSE stream (the mind sends the board one pose per tick, 3 ticks
ahead), the gait solver, stand/sit/rest as goals, the re-fitted model. The
owner saw the gaits "look REALLY good" but drift heavily left, and the
righting fail; both have their own write-ups (walk-trial-results.md,
righting-results.md). This section is the rest. Everything here is what
the instruments recorded (`~/kilo-logs/kilo-card-b19.log`,
`rec-card-b19.krec`, `run-b19-*`); where a cause is guessed it says
**[inferred]**. Times are seconds after the Pi started, as in the log.
To recompute: `kilo model score ~/kilo-logs/*b19*.krec`,
`walkstudy.py floor ~/kilo-logs/run-b19-*walk*.krec`, and the TELEMETRY of
`rec-card-b19.krec` read with `kilo.logs.flight`.

### What happened, in order

1. **The boot flash worked.** The body still ran the old build (a4e3bf29,
   protocol 2.1); the mind refused to drive it, flashed cfb01b99 from the
   card (212 pages, 8.6 s) and the body came back with the new build
   (reset cause FLASHED). Eyes: "flashing", then "ready" at 12 s. (Boot
   18's flash had been called FAILED; this one was not.)
2. **15 s B6, 23 s A7, 35 s B6**: rest to stand, stand to rest, rest to
   stand, each by the engine's move ("REST first" when the servos were
   off). All reached.
3. **40 s A4 trot** 144 mm/s for 6.6 s; **63 s B4 crawl** 22 mm/s for 15 s;
   **83 s C4 walk** 58 mm/s for 12 s. Each stopped by B6, then stood.
4. **106 s A5** started the random mode, then **A5 six more times**
   (table below). 137 s B6 stopped it.
5. **142 s he fell onto his back** (the blanket test; the state estimate
   read ON_BACK, not a side); **151 s B1**: three righting tries, none
   turned him, it gave up at 163 s ("gave up" eyes). **[inferred]** He was
   then turned by hand (the estimate read RESTING at 170 s); B6 stood him,
   and at 177 s the guard saw him picked up.
6. **195-248 s: B4 crawl, C4 walk, A4 trot, B4 crawl, and C5 four
   times.** C5 is the calibration posture, not a walk; **no backward walk
   was recorded** (backward is B5 pressed while walking, past the slowest
   speed). **[inferred]** C5 was pressed for B5.
7. **The wall** (the distance guard): the trot at 238 s and the crawl at
   267 s were each stopped at 199 mm by the guard's quick stop, then he
   sat (below).
8. **273 s A7**: sit to rest, then the servos off.

Nothing was refused by the body: 0 GOAL_REFUSED events, 0 walk holds, 0
underruns inside walks, 0 POSE keys dropped, 0 tick overruns. The board's
`limited` flag (it could not reach a pose as asked: a joint limit, the
slew or the leg's reach) was **never set in a walk**. It was set on both
hind legs every tick he sat in SIT as the board holds it (balance on), not
during the moves: **[inferred]** SIT asks the hind shoulders for -90
degrees and the joint limit holds them at -80 (`behaviour/alive.cpp`
kSit); not new, and harmless. The other flags set were the righting's.

**One link stall.** At 273.6 s A7 asked for sitting to resting. Working
that move out (the first of that pair; it goes through standing) held the
Pi's loop for **574 ms**, and the board's link watchdog (500 ms) fired: it
stopped motion and bumped the epoch (EVENT WATCHDOG, mode LINK_LOST); the
link came back 24 ms later and the move then played normally. He was
sitting still, so **[inferred]** nothing showed. It is the only WATCHDOG
after the boot's flash; the mind's slowest loop pass went from 168 to 572
ms at that moment.

Other link readings: 5 CRC errors and 4 UART overruns in the whole boot,
nearly all around the flash; each walk's SET_STREAM logged one retry
(every one sent was acknowledged); the board's IMU-stale counter rose 6
times, with nothing after. The eyes showed "refused" once (an A5 press,
below), "gave up" once (righting) and "saved" after each saved run. The
speaker is not wired: the sounds the log names were not heard.

### Engine health

| | measured |
|---|---|
| POSE look-ahead in walks (a key sent, to the TELEMETRY of its tick) | 38 to 62 ms (planned 60); keys queued on the board 1 or 2, never 0 |
| underruns | 0 in walks; 7 POSE_UNDERRUN events, each at the planned end of a move or trick (its last key reached) |
| the board's tick | slowest 9.1 ms of its 20 ms (in the trot); median 6.5 ms; 0 overruns |
| the Pi's cost per tick of the engine | not logged on the Pi |
| posture planning on the Pi (the loop held, read as a gap in TELEMETRY's arrival) | rest to stand 188 ms, stand to rest 197, stand to sit 165, sit to stand 126 (the first of each pair; repeats are kept and cost nothing); **sit to rest 574 ms** (the estimate was "up to 0.3 s") |
| other loop gaps | 60 to 110 ms, none inside a walk (the largest card write took 88 ms) |
| the board's balance correction in walks | at most 1.9° pitch, 1.1° roll |

So the 3-tick look-ahead held with at least 38 ms in hand. The planning
time is the one problem: while a move is worked out everything else
waits, and sit to rest is long enough to trip the watchdog.

### Postures as goals

The moves played in the time planned, to the tick:

| move (times) | the engine's way | the move took (planned) | key to posture read | largest roll on the way (the model's dynamics) | ended |
|---|---|---|---|---|---|
| rest to stand (3) | hind legs, then front | 1.24-1.29 s (1.24) | 3.6-3.8 s (with "REST first", servos off) | 6.2-6.4°, the rest's own roll (6.7) | STANDING, pitch +2.3 to +2.8 |
| stand to rest (1) | front legs, then hind | 1.24 s (1.24) | 2.2 s | 7.7° (7.3) | RESTING, roll -7.5 (model -7.8) |
| stand to sit (4) | all at once | 0.59-0.60 s (0.6) | 1.4-2.0 s | 1.4° (0.5) | SITTING, nose up 26.3-26.5 (model 26.1) |
| sit to stand (3) | all at once | 0.59-0.60 s (0.6) | 2.4-4.3 s | 0.6-1.2° (0.5) | STANDING |
| sit to rest (1) | up to stand, then down | 1.82 s (1.84) | 3.2 s (0.57 s of it planning) | 7.6° (7.3) | RESTING, roll -7.5 |

Lying down and getting up, the pitch went to 21-22° nose down half way
(the front legs fold first; the hind legs rise first), and back. The
rolls on the way are within 1° of the model's dynamics. The time from the
key to the posture being read is mostly waiting: for the state estimate
to call the move finished (0.6-0.8 s after it ends) and, from sitting,
for the estimate to read SITTING before the move starts. `kilo model
score` scored two of the sits: 4.7-4.8° pitch rms during the 0.6 s move
(0.5-0.9° roll); **[inferred]** the servos lag a fast move more than the
prediction does.

During posture moves the guard only coloured the eyes ("eyes only" while
a move plays); lying, its beam reads the floor at 43-72 mm, which it
knows is the floor.

**The guard's sit at the wall.** Trot at 144 mm/s: the quick stop at
238.16 s (199 mm), stopped 0.9 s later (the reading then 164 mm), the sit
asked at once, its move started 0.56 s later (the estimate first had to
read STANDING), SITTING read at 240.94 s: **2.8 s from the guard's call to
sitting**. Crawl at 22 mm/s: the quick stop at 266.72 s (199 mm), the
crawl's stop took 3.2 s, SITTING at 271.82 s: **5.1 s**. Both times the
random mode's sitting variant took over.

### Tricks

**The engine's paw wash and stretch never played on the floor.** The one
stretch asked for (A5 at 111.6 s) was dropped before it started, by a
fault in the random mode (below, now fixed). What played were the
library's sitting tricks:

| trick | at | what the instruments saw |
|---|---|---|
| check_around (sitting) | 109.0 s | stood up from sitting (pitch to +4.7°, roll to +6.2°), then **cut after 0.94 s**: the behaviour switched to "startle" and the trick was stopped |
| wash_face (sitting, the library's) | 124.9 s | played to its end, 6.1 s; leaned up to 10.1° (right side down, the left paw up); nose up 24-28°; no joint cut (`limited` never set) |
| sniff (sitting) | 131.4 s | played to its end, 3.9 s; head down to the floor (pitch to +21°; the beam read 51-60 mm, the floor: the guard's eyes turned red, no action) |

Each ended back in SIT as planned; none needed the guard. Whether the
head cleared the paw cannot be seen in the data; what can: no joint of
the head or the front legs was cut by a limit during the wash.
**[inferred]** The startle that cut check_around (it came again at 112.6
s) was the behaviour reacting to what the head-mounted distance sensor saw
as the head swung round (the IMU detectors are quiet during a trick); not
checked further.

**The A5 presses** (the owner's complaint from boot 18):

| press | logged | what came of it |
|---|---|---|
| 106.2 s | random mode started | sat |
| 109.0 s | check_around now | played, cut by the startle |
| 111.6 s | stretch after the move playing | **dropped at once**: the behaviour's own posture move was running, and the random mode took that for "stopped" |
| 113.2 s | sniff once he sits or stands | **dropped** 1.6 s later, the same way |
| 114.4 s | **refused**: "sniff is already waiting" | eyes "refused" |
| 122.2 s | wash_face after the move playing | played 2.6 s later |
| 131.4 s | sniff now | played |

Of six presses, three tricks played (one cut), two were dropped and one
refused. **Fixed** (`kernel/mind/behaviour/alive.*`, `mind.cpp`; host
tests `test_random_mode_trick_per_press` in test_intent,
`test_alive_tricks_through_the_mind` in test_guard): every press asks for
one trick, unlike the one before; a posture move under way is waited for,
not a reason to drop it; while he naps, greets or startles the random mode
pauses, he sits up (or stays up) by the engine's move, does the trick, and
the random mode goes on (a nap lies down again); a press during a trick,
or while he gets up for one, is the next one. One under way and one next
at most: a third quick press is refused. On the scripted laptop body: a
press while he lay down for a nap had him sit up and do the trick 4.9 s
later. Not yet tried on Kilo.

### The rock: the solver's gaits on the floor, and the simulator

Steady stretches (from 0.8 s after the start to the stop); the roll swing
is peak to peak per cycle, degrees, the mean of the cycles:

| gait | boot 19 | boots 16 and 18 | the judge's prediction for the solver (step 2) |
|---|---|---|---|
| walk 58 mm/s forward | runs of 10 and 6 cycles: 3.8 and 5.3; all 15 cycles folded: 4.5 (sd 1.1); pitch swing 2.8; rate rms 21-24°/s; fastest roll 68-70°/s | 4.9 and 5.1; pitch 3.1 and 2.8 | **0.63**; pitch 0.69; rate rms 5.2 |
| trot 144 mm/s forward | runs of 14 and 10 cycles: 4.9 and 1.7; pitch 1.4-1.9; rate rms 27-40 | not recorded at 144 (at 201.6: roll -2.8 to +5.4°) | 2.26; pitch 0.85; rate rms 19.5 |
| crawl 22 mm/s forward | runs of 5, 2, 5 cycles: 8.7, 8.8, 9.1; pitch 2.4-2.6; rate rms 17; fastest 91-94°/s | forward not recorded | 9.4; pitch 0.98; rate rms 8.6 |
| backward, any gait | **not recorded** (no B5 pressed) | | |

How wrong was the simulator:

- **The walk: six to eight times too little rock.** The judge
  (RockingPhysics with the weight held by three feet as soon as it is
  inside them) said the solver would halve the walk's rock, to 0.6°. On
  the floor it rocks as walk v2 did (4.5° against 4.9 and 5.1): no
  halving. The same physics had under-predicted the old walk 3 to 5 times
  in boot 16 (walk-trial-results.md), and step 2 above warned that "the
  halving is the judge's". Its pitch swing and its rates are about 4
  times too small too.
- **The crawl: right.** 8.7-9.1° against 9.4 (the old crawl rolled 20°).
  The crawl rocks on purpose (the body rolls to keep its weight 8 mm
  inside three feet), and that rock the model gets.
- **The trot: neither.** 4.9° in the first run and 1.7° in the second,
  against 2.3. **[inferred]** The floor differed: the second ran after he
  had been picked up and moved for the wall test, and its pitch was
  predicted 2.3° off against 1.0° in the first.

### The model on unseen data

`kilo model score` on every boot-19 recording (none of it was in the
fit). Pitch / roll rms of the reading against the prediction, degrees:

| segment | ticks | the model |
|---|---|---|
| walk (2 runs) | 1020 | 0.65 / 1.08, 0.69 / 1.20 |
| crawl (3 runs) | 2193 | 0.67 / 1.66, 0.81 / 1.05, 1.23 / 1.08 |
| trot (2 runs) | 580 | 1.03 / 2.10, 2.30 / 1.01 |
| all the gaits | 3793 | **1.05 / 1.35** |
| all, with two sits | 3900 | 1.30 / 1.33 |

Against the fit's held-out runs (0.64 / 1.11) and boot 18 (0.65 / 1.39):
the roll is as good as on boot 18 (1.35 against 1.39); the pitch is worse
(1.05 against 0.65), from the trots and one crawl (without the second
trot: 0.89 / 1.37). The walk alone is as before (boot 18's forward walk:
0.59 / 1.01).

### What it means

- The engine ran its first floor session with no refusals, no dropped
  keys, no underruns and the board never cutting a pose: the stream and
  its 3-tick look-ahead work.
- Postures as goals play exactly as planned, in time, within 1° of the
  model's roll. From a key to a confirmed posture takes 1.4 to 4.3 s,
  most of it waiting for the state estimate.
- Working a move out could stall the Pi for 0.57 s, enough to trip the
  board's watchdog. Fixed since: worked out in slices of about 1.2 ms,
  and ahead of time (below, "The planning stall").
- The solver's walk does not rock less than walk v2 on the floor; the
  judge's physics is not to be trusted for the walk's rock (it is for the
  crawl's).
- Still untried on the floor: the engine's paw wash and stretch, and any
  backward walk.

### The planning stall (fixed 2026-12-01)

**What the Pi did** (measured, boot 19): the mind's own count of its
slowest loop pass (`loop_max_us` in the metrics lines) was 168 ms after
the first two posture moves and 572 ms after sitting to lying. The same
moves, worked out by the same code on the laptop and counted in rest
steps (one pass of the rest finder's loop, `engine/work.h`): 8 968 and
8 433 steps for the first two, 30 990 for sitting to lying. So **one rest
step costs the Pi about 18.5 to 19 microseconds** (the gaps in TELEMETRY's
arrival, which include up to a tick of waiting, give 18 to 25). The
laptop does one in 0.85 to 0.9 microseconds while other tests load it:
the Pi is about **21 times slower** at this work.

**What was changed** (`engine/posture.h`, `engine/stretch.h`,
`intent/intent.h`, `behaviour/alive.cpp`):

1. A way is worked out a slice at a time: each pass of the mind's loop
   gives the planners at most 64 rest steps (plus the end of the one under
   way: 66 at most on every pass of the laptop tests), about 1.2 ms on the
   Pi. While a move is worked out the intent waits in a new phase (Plan):
   he holds still, the link stays alive.
2. A candidate is dropped as soon as its least margin so far shows it
   cannot beat the best one found. The moves chosen are the same, joint
   for joint and to the last bit of the margins (the six moves, 27 more
   from nudged joints, and 27 stretches compared against the old code),
   for about a quarter of the work.
3. Every way found is kept (by the joints it starts from and ends at), and
   the six moves between standing, sitting and resting, then the
   personality's stretch from standing and from sitting, are worked out
   ahead, in the same slices, from the moment the mind starts.

| move | rest steps then | rest steps now | the Pi, now (estimated: steps x 19 us) |
|---|---|---|---|
| rest to stand | 8 968 | 2 272 | 43 ms of work in 36 slices |
| stand to rest | 8 433 | 5 916 | 112 ms in 92 slices |
| stand to sit | 6 611 | 285 | 5 ms in 5 slices |
| sit to stand | 6 922 | 229 | 4 ms in 4 slices |
| sit to rest | 30 990 | 12 902 | 245 ms in 201 slices |
| rest to sit | 32 117 | 5 427 | 103 ms in 84 slices |
| the stretch, from STAND / SIT | 14 240 / 19 700 | 733 / 859 | 14 / 16 ms in 12 / 14 slices |

All six and both stretches: about 28 600 steps, some 450 slices. With
the loop's 1 ms sleep between passes that is **about a second after the
mind starts** (after the boot flash, when there is one: the mind's work
pauses while the flasher has the link). **[inferred]** On boot 19 the
first B6 came 3 s after "ready", so it would have found its move ready:
from the servos off it starts moving after the 1.5 s REST wake alone
(boot 19: 1.67 s, 0.17 s of it planning); with the servos on, in the next
loop pass. A B6 within the first 0.1 s would wait about 0.1 s.

**The guard against this kind of fault.** Every pass of every Mind test on
the laptop (about 2.7 million passes over the posture, walk, guard,
trick, sleep and measurement scenarios) counts the engine's work and
fails over 105 rest steps or 4 solver ticks (`kernel/host/tests/mind_rig.h`);
counted, so a busy laptop cannot make it flaky. Working a move out in one
go, as before, fails it at once (2 273 steps in a pass). On the Pi a pass
longer than a tick (20 ms) while the link is up is now a warning naming
the part of the loop that took longest (`loop: a pass took N ms ...`,
`util/pass_watch.h`).

**The other engine pieces**, worst cost in one pass of the Pi's loop
(estimated from the laptop at 21 times, unless measured):

| piece | the laptop | the Pi | in one pass |
|---|---|---|---|
| the posture moves and the stretch, now | 66 rest steps | about 1.25 ms | the slice |
| the paw wash, made when asked | 11 us | about 0.25 ms | once |
| the walk's start (`Solver::start`) | 2.5 us | about 0.05 ms (an older solver measured on the Pi: 233 us for the crawl) | once |
| a tick of a walk with its 0.8 s look-ahead (`Solver::next`) | walk 70 us mean, 145 us p99; trot 15 and 100; crawl 45 and 110 | walk about 1.5 ms mean, 3 ms p99 (not measured on the Pi since the step-2 solver: no boot bench ran) | up to 3 ticks in a pass (a walk's start fills its 3-tick look-ahead): about 9 ms at worst |

So the posture planner was the only piece that could stall the loop for
long. The walk's start is the next largest: up to about 9 ms in one pass,
well inside the 60 ms look-ahead and the 500 ms watchdog, but more than a
tenth of a tick. **Not measured**: the solver's cost on the Pi itself;
the boot bench (`kernel/src/plannerbench.h`) logs it when a laptop
connects in the first seconds.

## Boot 20: the heading hold, the pop, the new keys, the sliced planner (2026-12-01, from the recordings)

Build c664a0b on the card (`KILO_REAR_UP=1 KILO_RIGHTING=1 KILO_INTENT=1`):
the first floor run of the heading hold, the get-up ("pop") on B1, the
driving-key rules, the random mode's every-press-a-trick, the posture
planner in slices and the loop-pass watch, and stage 1 of the rear-up
with both hind legs alike. The owner (a report): "That was all very
good!", and of the rear-up "Didn't tip." The walks, the pop and the
rear-up have their own write-ups (walk-trial-results.md "Boot 20",
righting-results.md, rear-up-trick-results.md). This section is the rest.
What the instruments recorded (`~/kilo-logs/kilo-card-b20.log`,
`rec-card-b20.krec`, `run-b20-*`); guesses say **[inferred]**. Times are
the log's, seconds after the Pi started.

### What happened, in order

1. **The boot flash worked**: the body ran cfb01b99, the card had
   c664a0bc; 212 pages written and verified, 8.6 s, the body came back
   with reset cause FLASHED. The two WATCHDOG events of the boot (1.6 s
   and 12.1 s) are the flash's own (the link is the flasher's meanwhile).
2. **24.2 s B6** (servos off: REST first), standing at 27.8 s.
3. **Walks 32.9-166 s**: C4 with B7 to the top, B4 with B7, A4 with B7 to
   201.6 mm/s, B5 from standing (a backward trot), C6 from standing
   (turning in place), C4 with C6 three times then B7; each ended by B6
   (walk-trial-results.md).
4. **176.8 s C4 toward a wall**: the guard's quick stop at 199 mm, then
   its sit.
5. **192.8-209.9 s A5 five times** (below).
6. **218.6, 228.5, 248.0 s A1** three times: each stopped by the "up"
   guard at 4.9 s, no tip (rear-up-trick-results.md).
7. **263.7 s** he was rolled onto his back (**[inferred]** by hand, for
   the B1 test); **279.1 s B1**: the pop's first try over his left side
   stalled at his side, the second over his right side got him up;
   STANDING at 287.6 s (righting-results.md).
8. The log ends at 291.7 s, standing.

57 keys, all acted on; 0 refusals by the body; 0 GOAL_REFUSED; 7 walks,
0 holds, 1 catch, 0 underruns in walks, the board's pose queue never
empty while streaming. POSE_UNDERRUN events only at the planned end of a
move and while the pop held a pose for its gate. The board's `limited`
flag: one tick in the steered walk (steer -1), the hind legs while he
sat (as on boot 19: SIT asks past the hind shoulders' limit), and the
pop's throw at the end of the legs' reach (designed so). Its tick: at
most 8.7 ms of its 20 (median 7.0). Battery 7.96 V to 7.44 V at the
lowest.

### The Pi's timing: the first real numbers

**No loop pass longer than a tick in any walk or move.** The loop-pass
watch (`util/pass_watch.h`) logged 12 warnings, 35 long passes counted
in all, every logged one naming **the card saver** (29-34 ms), each one
right after a run was saved (the eyes' "saved"), when he stood still. No
warning came during a walk, a posture move or a trick (one would have
been logged: warnings are at most one a second and none fell near a
walk). The slowest pass of the boot, 95.6 ms, equals the card's slowest
write (95.6 ms): the saver again.

**The gait solver and the planner on the Pi** (read from when each
TELEMETRY arrived; the mind reads them once per loop pass, so a late one
means a long pass): while streaming (walks, moves, tricks; 6115
readings) none came more than **3.6 ms** late, the 99th percentile 2.0
ms. So the solver's work, the heading hold and everything else in a
pass stayed under about 4 ms on the Pi (the estimate from the laptop:
1.5 ms mean, 3 ms at the 99th, up to 9 ms at a walk's start). Posture
moves started within 1-3 ms of being asked once the state estimate had
read his posture (e.g. B6 at 260.484, the move's first step at 260.485):
the planner's ahead-of-time work had them ready. Boot 19's 574 ms stall
did not come back.

**A new fault: the serial line loses a frame every second after a
warning.** The Pi's serial port (the PL011, its receive buffer 16 bytes,
0.64 ms at 250000 baud) overran **92 times** (boot 19: 4). 85 of them
came in four runs of one a second, 2 to 45 s long, each starting 0.5-1 s
after a `loop: a pass took ...` warning. The cause is written in
`kernel/src/kernel.cpp` itself: a warning goes to the screen, and a line
on the screen holds the Pi's interrupts off longer than the buffer
lasts, so it costs one overrun; and the once-a-second status check prints
`PL011 line errors` as a warning whenever the count grew. So one warning
costs an overrun, which makes next second's warning, which costs the next
overrun: it feeds itself until a warning happens to cost nothing. Each
overrun lost 2-5 TELEMETRY frames (40-120 ms of readings); 93 frames
failed their check in all (boot 19: 5). It happened 12 times in the wall
walk; the board's pose queue stayed full and nothing else noticed, but
the state estimate, the guard and the recordings lose those readings.
The fix is below ("The overrun loop, fixed").

### The overrun loop, fixed (2026-12-01; not yet run on Kilo)

What was found in the code (read, not measured): the receive path was
already interrupt driven into Circle's 2048-byte ring (seconds of the
body's input), and Circle's screen path does not switch interrupts off
for long, so the comment in `kernel.cpp` that blamed a held-off interrupt
was a guess; why a screen line makes the interrupt late is still unknown
**[not measured]**. What the recording does show is that a screen line
while the body talked cost an overrun. So:

1. **No screen while the link is up.** All logging to the screen now
   passes a gate (`CScreenHold`), shut while the body is alive or the
   flasher or bridge has the UART; held lines go out when the body is
   silent. The line-errors report is still a warning in the log when the
   count grows, but it cannot reach the screen, so it cannot cause the next
   overrun. On the laptop: the gate's code under a model of boot 20 (a
   screen write while the body talks costs an overrun) feeds itself every
   second with the gate open (an overrun in every one of 60 seconds) and
   makes none with it shut (`kernel/host/tests/test_fmt.cpp`).
2. **Overruns split by cause**: the FIFO's (the interrupt too late) and
   the ring's (the loop too late), and the ring's fullest per second.
3. **The saver's stalls**: a card call cannot be made shorter (the time
   is the card's), and the saver already wrote only when nothing streams.
   That is now the rule the loop's watch uses: such a quiet pass is
   counted, warned of only over 100 ms. The laptop tests hold every pass
   of every Mind test to it (card calls only in quiet passes, at most 2 a
   pass), and a trot pressed in the middle of a save at boot 20's card
   speed (30 ms a call, one of 95.6 ms) sends its first POSE as soon as
   with no save under way (612 against 616 ms, simulated).

The worst pass afterwards **[reasoned]**: while anything streams, no card
call at all (boot 20: under 4 ms); while quiet, one card call, as long as
the card takes (boot 20: 95.6 ms), with the board holding its pose itself
and its watchdog at 500 ms.

What the next boot's log should show, for the owner to check (`kilo log
--host` or the card's `b000NN.log`):

- `PL011 line errors: ... overrun N (FIFO F, RX ring full R)`: N near 0
  (boot 19: 4, boot 20: 92); none growing once a second.
- no `loop: a pass took ...` warnings during walks or moves; no `loop: a
  quiet pass took ...` unless the card took over 100 ms (then also a
  `card: ... took N ms` warning).
- the `M record:` line's `quiet_stalls=` counts the saver's long passes,
  `long_passes=` stays 0; the `M card:` line names the slowest call in
  `write_max_what=`.
- the `link ...` status line's `RX ring peak` stays far below 2047.

### The random mode (A5): every press a trick

| press | logged | what came of it |
|---|---|---|
| 192.8 s (sitting after the wall; the guard's behaviour runner on) | sniff after the move playing | **dropped** at 194.4 s: B6 was pressed, which stops the random mode (by design) |
| 197.5 s | random mode started | sat (the first press starts it, as before) |
| 201.9 s | pee after the move playing | **played**, 4.96 s, to its end |
| 202.6 s | check_around after the pee | **played**, then stopped after 0.3 s by B6 at 209.9 s |
| 203.8 s | **refused**: "check_around is next already (one trick under way and one next at most)" | eyes "refused" (by design: a third quick press) |

So every press that could ask for a trick did (boot 19: of six presses
two dropped by the fault since fixed). The pee tipped him over to roll
-23.7 (right side down, over the lifting right hind leg) for 3 s, nothing
cut by a joint limit, no guard: noted here as a lean and not acted on, and
the same on boot 21 (below, "The pee"). The model's prediction for the
library's sitting tricks is not scored (`kilo model score` reads walk
runs only). **Not tried**: an A5 press during a nap (no nap came), and
the engine's own paw wash and stretch (not chosen this time; they have
still never played on the floor).

### The model on unseen data

`kilo model score` on the boot-20 runs (none of it in the fit). Pitch /
roll rms of the reading against the prediction, degrees:

| segment | ticks | the model | the planner's own |
|---|---|---|---|
| walk 2 (58 then 72.5 mm/s, 30 s) | 1518 | 0.63 / 0.95 | 0.81 / 1.13 |
| crawl (30 s) | 1575 | 0.54 / 1.23 | 0.51 / 1.63 |
| trot (forward to 201.6) | 490 | 0.69 / 0.82 | 1.26 / 1.42 |
| trot backward and turning in place | 572 | 0.72 / 0.86 | 0.60 / 0.97 |
| walk 7 (steered) | 417 | 0.91 / 1.16 | 0.93 / 1.57 |
| walk 8 (to the wall) | 553 | 1.64 / 0.88 | 1.67 / 1.17 |
| a sit (the guard's) | 54 | 4.72 / 1.10 | |
| **all** | 5317 | **0.94 / 1.03** | 1.02 / 1.35 |

Against boot 19 (1.05 / 1.35), boot 18 (0.65 / 1.39) and the fit's
held-out runs (0.64 / 1.11): the roll is the best yet on unseen data;
the pitch is between, worst in the wall walk (1.64) and the fast sit
(4.7, as on boot 19: the servos lag a fast move more than the
prediction does **[inferred]**). (The backward trot was saved in two runs,
so "all" counts its 138 ticks twice.) The rear-ups and the pop are not scored
(no four-foot ticks).

### What it means

- The heading hold is the change of the day: the walk went from 6-7
  deg/s left to under 0.1, the crawl and the trot as straight, and the
  walk's learned trim is now in the model (-0.23).
- The Pi kept every walk, move and trick under about 4 ms a pass: the
  sliced planner and the solver are cheap enough on the Pi.
- The serial line's self-feeding overruns are the one new fault.
- Still untried on the floor: B5 while walking, B7 from standing, the
  keys while turning in place, an A5 during a nap, the engine's paw wash
  and stretch, B1 from a side.

## Boot 21: the serial-line fix, the stretch on the floor, every A5 a trick (2026-12-02, from the recordings)

Build c2b9066 on the card (`KILO_REAR_UP=1 KILO_RIGHTING=1 KILO_INTENT=1`):
the first floor run of the serial-line fix (no screen writes while the
body talks, overruns counted by cause), the card saver's calls only in
quiet passes, the walk's three levels and its odometry, the driving-key
rules, the random mode's every-press-a-trick, and the one-move rear-up.
The walks have their own write-up (walk-trial-results.md, "Boot 21"), the
rear-up and the pee theirs. This section is the rest. What the instruments
recorded (`~/kilo-logs/kilo-card-b21.log`, `rec-card-b21.krec`,
`run-b21-*`); guesses say **[inferred]**. Times are the card log's,
seconds after the Pi started (the card log ends at 273.5 s; later times
from the recording's copy of the log, put on the same clock).

### What happened, in order

1. **The boot flash worked** (c664a0bc to c2b90661, 212 pages, 8.6 s, the
   body back with reset cause FLASHED).
2. **19.3 s B6** (servos off: REST first), standing at 22.9 s.
3. **46.7, 78.2, 181.8, 216.7 s A1**: four rear-ups, each stopped by its
   guard (rear-up-trick-results.md).
4. **104.5-206 s the walks**: A6, B7 from standing, B5 from standing,
   C6 twice (walk-trial-results.md). The first walk forward ended at the
   wall: the guard's quick stop at 190 mm, then he sat and the behaviour
   runner played three sitting moves until B6.
5. **230.6-267.5 s A5 seven times** (below).
6. **278-337 s the trot**: A4 to 201.6 twice, turning in place, B7 out of
   a turn.
7. **337.8 s A7**: he lay down; the log ends at 342.5 s, resting.

30 keys on the card log's count by 273.5 s, all acted on but one A5 refused
by design; 0 GOAL_REFUSED; 0 refusals by the guard; 9 walks, 0 holds and 0
catches but the trot at 201.6 (13 holds, 1 catch), 0 underruns in walks.
POSE_UNDERRUN five times, each 20 ms before a planned STREAM_STOPPED: the
end of a move or trick (the rear-up's landing twice, a stand, a sitting
move, a pee). `limited`: never in a walk; the hind legs while sitting, as
on boots 19 and 20. Battery 7.98 V to 7.25 V at the lowest. **B1 was not
pressed**; nor C4, B4, C5.

### The serial line: the once-a-second loop is gone

| | boot 21 | boot 20 | boot 19 |
|---|---|---|---|
| overruns (the receive FIFO's) | **1**, at 12.1 s | 92 (85 in runs of one a second) | 4 |
| ... the RX ring full (the loop too late) | 0 | (not counted) | |
| frames failing their check | 1 | 93 | 5 |
| breaks | 3, all during the boot flash (the flasher's resets) | 3 | |
| screen lines held while the body talked | 25, none dropped | (written: each cost an overrun) | |

The one overrun came at 12.1 s, while the boot's USB scan for Ethernet
held the main loop for 1.62 s (the log: "the main loop waited"); nothing
was walking. After it no overrun in 331 s. The line-errors line still
logs once a second, but only to the log: the screen gate held every one.
**A margin to watch:** in that 1.62 s wait the RX ring (2047 bytes) filled
to 1736: 85 %. A boot-time wait of about 2 s would overflow it (the
body's TELEMETRY then lost, not dangerous: he lies limp then)
**[reasoned]**.

**The two WATCHDOG events (1.6 s and 12.1 s) are expected.** Both are the
board's link watchdog (500 ms without a frame from the Pi: stop, bump the
epoch) during the two long boot-time waits of the Pi's loop: the SD card's
mount (1.54 s, ending at 1.57 s) and the USB scan (1.62 s, ending at 12.08
s). The same two came at the same moments on boots 19 and 20 (1.6 and 12.1
s), and boot 20's write-up put them down to the flash: the first came
before the flash started, so it is the card's mount, not the flash. He
lies limp then; nothing to fix unless the boot is to be quicker.

### The Pi's timing

- **No loop pass longer than a tick in any walk, move or trick**: no
  `loop: a pass took` warning at all (boot 20: 12), `long_passes=0`.
- The loop ran 966 passes a second, its work 33 us a pass on average and
  at most 137 us in the once-a-second samples.
- The slow passes were all the card saver's, in quiet passes as designed
  (`quiet_stalls=27` by 273 s), each right after a run was saved. **But the
  card's slowest call grew over the boot**: renaming a saved block file
  took 47.7 ms at 27 s (95 files in `kilorec/`), 57, 67, 77, 94, 98.2,
  98.4 and 98.5 ms at 273 s (103 files). The loop's slowest pass followed
  it (48.8 to 99.5 ms). **[inferred]** The card's directory gets slower to
  search as files accumulate; at 100 ms the quiet-pass warning starts, and
  a pass of a few hundred ms would still be inside the board's 500 ms
  watchdog. Clearing old runs off the card (after fetching them) would
  show whether that is it.
- The board's tick: at most 8.7 ms of its 20, 0 overruns.
- Posture moves started 1-8 ms after being asked (B6 at 60.895, the move's
  first step at 60.897): the sliced planner had them ready.

### The tricks and the random mode

**The engine's stretch played on the floor for the first time** (248.6 s,
from SIT, asked by A5): DONE in 3.918 s against 196 ticks planned (3.92
s); he went from sitting (pitch -27.3°) to nose down and held **25.6°**
(24.9 to 26.4) for 2.6 s, roll within 0.1-0.6°, the shake visible as ±0.7°
of pitch, back to sitting; `limited` never set during it. The simulation
(Step 4 above) said 24.2° nose down held, which the tilt sensor reads about
2 degrees higher (its offset, `[model.correction]`) **[reasoned]**: within a
degree. Its recording (`run-b21-248s-trick-16`) was closed as FAILED
"another play began" after 0 ms, because the next trick started in the same
pass as its end: a bookkeeping fault of the trick recorder, not of the
stretch (the live log says DONE).

**The engine's paw wash did not play, and A5 cannot reach it.** The random
mode sits for its tricks, and sitting the wash is the library's
(`alive_wash_face_sit`); the engine's paw wash is the standing variant only
(`behaviour/alive.cpp`). It played twice, the library's: 6.1 s to its end
once; the first stopped after 5.7 of its 6.1 s when the behaviour switched
to "startle" (something came close to the head's sensor, `percept
approaching`), and the random mode sat him again for the next trick. Both
leaned up to 9.9° (right side down, the left paw up).

| press | logged | what came of it |
|---|---|---|
| 230.6 s | random mode started | he sat |
| 232.0 s | pee now | played, 4.98 s |
| 239.8 s | wash_face after the move playing | played at 240.9 s, stopped by the startle at 246.6 s |
| 241.0 s | stretch after the wash | **played** at 247.8 s (the engine's) |
| 245.7 s | refused: "stretch is next already (one trick under way and one next at most)" | eyes "refused" (by design) |
| 247.6 s | wash_face after the stretch | played to its end |
| 254.4 s | pee after the wash | played to its end; then the behaviour went on |

Every press that could ask for a trick got it (boot 20 the same; boot 19:
two of six dropped). Not tried: A5 during a nap.

### The model on unseen data

`kilo model score` on the boot-21 runs (none in the fit). Pitch / roll rms
of the reading against the prediction, degrees:

| segment | ticks | the model | the planner's own |
|---|---|---|---|
| walk 6 (turning left in place) | 292 | 0.93 / 1.75 | 0.93 / 1.45 |
| walk 7 (23.2 forward, to the wall) | 508 | 1.66 / 0.93 | 1.71 / 1.20 |
| walk 10 (23.2 backward, steered) | 533 | 0.51 / 0.59 | 0.63 / 1.13 |
| walks 13, 14 (turning right in place) | 711 | 0.65 / 1.09, 0.63 / 1.21 | |
| trot 18 (201.6, steered) | 962 | 0.76 / 1.39 | 1.25 / 2.30 |
| trots 19, 20 (turning, 57.6) | 863 | 0.57 / 1.22, 0.44 / 0.90 | |
| trot 21 (201.6, 17 s) | 992 | 1.64 / 1.32 | 1.82 / 2.05 |
| **the gaits** | 4861 | **1.07 / 1.21** (walks 1.01 / 1.09, trots 1.11 / 1.29) | |
| with three posture moves (sit, stand, rest) | 5019 | 1.35 / 1.27 | 1.50 / 1.72 |

Against boot 20 (0.94 / 1.03, with one sit) and boot 19 (the gaits 1.05 /
1.35): the roll is between, the pitch as boot 19's. The two worst pitch
runs are the walk to the wall (the guard's stop and sit) and the long trot
at 201.6, which on boot 20 scored 0.69: **[inferred]** the trot's pitch
error grows over a long trot (17 s here, 6 s then). The fast moves score
worst, as before (the sit 4.4, the rest 6.1: the servos lag a fast move
more than the prediction does).

### What it means

- The serial-line fix works: one overrun in 343 s, at boot, against 92.
- The Pi kept every pass under a tick while anything moved; the card's
  growing rename time is the one number climbing.
- The engine's stretch held its pose within a degree of the model on its
  first floor run. The engine's paw wash still has never played: A5 only
  asks for sitting tricks.
- Still untried on the floor: B5 while walking forward, B7 while walking
  backward, the walk above its slowest level forward, the crawl, an A5
  during a nap, the engine's paw wash, B1.

## The pee: every play went over, and nothing said so (boots 17, 20, 21; written 2026-12-02)

The owner, after boot 21: "Also look at the peeing trick. He tips over.
That has happened every time. Why didn't you notice?"

### What the recordings show [recording]

The random mode's pee (`alive_pee_sit`: the original Nybble's `pee` rows
with a move to standing first and back to sitting after, at 0.75 of its
speed) played four times on the floor, from sitting. Every time:

| boot | play at | start (nose up, roll) | roll at its lowest | nose up then | roll beyond 8 degrees |
|---|---|---|---|---|---|
| 17 | 96.6 s | 26.9, +1.2 | -23.4 at +2.35 s | 22.0 | 3.0 s (+1.99 to +4.95 s) |
| 20 | 204.6 s | 27.6, -0.6 | -23.7 at +2.37 s | 22.7 | 3.0 s |
| 21 | 232.0 s | 27.4, -1.2 | -23.2 at +2.39 s | 23.2 | 3.0 s |
| 21 | 257.9 s | 24.7, -1.8 | -23.6 at +2.37 s | 22.9 | 3.0 s |

(TELEMETRY roll is right side up +; nose up = minus TELEMETRY pitch.) On
boot 21, step by step: he stands up (nose up 27 to -1, roll -1); the first
row of the trick starts swinging the right hind leg up and forward
(shoulder -30 to 85) while the other legs only begin to move, and within
0.3 s the roll goes to -19 and the nose up to 14, then -22.9 and 23: he has
gone over the left-hind/right-front diagonal onto his right rear. He hangs
there, roll -13 to -20, for the rest of the hold, the roll swinging with
the tail's twitch rows (-55 and -30); then the rows back to standing lift
him and he sits. Nothing in TELEMETRY marked it: `ref_roll`, `ref_pitch`,
`corr_roll`, `corr_pitch` 0 and the balance off the whole time, `limited`
0, no fall (the body's fall detector wants 75 degrees). The log line was
`trick alive_pee_sit: DONE after 4980 ms`.

### Why nobody noticed [reading the code]

- The trick player sent every recorded trick's poses with one fixed
  attitude (0, 0 for these) and without the board's balance, and the board
  reported its reference only while its balance ran: 0 all along. There was
  no error stream to spike.
- Nothing in the mind compared the measured attitude with a prediction for
  the recorded tricks: only the rear-up had a path watch, on its nose-up.
- The flight recorder made no run of any trick whose name starts with
  `alive` (meant for the small sitting moves, it caught the random mode's
  tricks too), so the session's `tricks:` line did not list the pee, and
  `python -m kilo.logs trick` had no run to analyse.
- The library's own check of the pee (`kilo.tricks.alive_set`, the rigid
  model) passed it: at the held pose it has him on three feet, 15 mm
  inside them. It never asked how much was left at the moment the foot
  leaves the floor, or what a few millimetres of error in the centre of
  mass would do. The boot-20 notes above called the tip "a lean".

### Why he tips [simulation and reasoning]

- The one predictor (`engine-judge --predict`, the rest finder of the one
  model): the right hind foot leaves the floor while the weight is still
  where sitting-to-standing put it, **2.1 mm** inside the triangle of the
  other three feet. The model's centre of mass is not known that well:
  the trick plays of 2026-11-19..21 put it 5 mm to the right of the hand
  measurement, the dynamics' bands use 3 mm either way.
- With the centre of mass 3 mm to the right [simulation, rigid model], he
  goes over that diagonal onto the lifting foot (the left front foot
  leaves the floor): roll -22 to -27, nose up 14 to 24 as the leg swings,
  which is what the recordings show (-23, 23). The nominal model has him
  leaning the other way, roll +6 to +15. In the trick dynamics
  (`kilo.tricks.dynamics`) the fitted model keeps him up (roll +15), and
  with the centre of mass 3 mm to the right he falls all the way onto his
  side: neither model holds him where the real one hung.
- [reasoning, not measured] What held him at -13 to -23 for 3 s: most
  likely the right hind leg itself, pressed under him so that its servo
  could not lift it against his weight, and the tail (its twitch rows moved
  the roll by 4 to 6 degrees). The model has the leg up where it was sent.
- So the model did not predict the tip as it was used (the nominal only, the
  held pose only); followed along the move with what it does not know, it
  does. That is what the mind now does before every move
  ([movement-engine.md](movement-engine.md), "Every move is watched"):
  the recorded pee is refused, "within the model's uncertainty he goes over".

### The engine's pee [simulation]

`kernel/mind/engine/pee.h` (`engine-judge --trick pee`): the weight first,
the body 6.4 mm forward and rolled 4.8 degrees, 10.1 mm inside the three
feet that stay down (the feet's model), then the right hind foot off, up,
held, the tail twitching, back. The one predictor: 10.4 mm at the least,
roll 5.5 while the leg is up, the corners no more than 0.0 degrees apart
(each corner has the same three feet down; 7.8 mm with the centre of mass 3
mm to the right, 4.3 mm with 7 mm). The trick dynamics, the fitted model
and every corner of `bands()` (the centre of mass 4 mm forward and back, 3
mm left and right, 10 mm up and down, the legs softer and stiffer, slow
servos, the friction, the softer-and-further-right corner where the old pee
fell): roll between +0.4 and +5.8 degrees, nose up -2.4 to -1.8, nothing
but the feet on the floor, no fall.

### The other recorded tricks against the watch (boots 19 to 21) [recording, with the predictor asked again]

`python -m kilo.logs tricks` on the three boots; "off" is the most the
measured roll or nose-up differed from the model's path at one reading
(the watch's band is 8 degrees, five readings in a row):

| trick | plays | off balance | worst off (deg) | where |
|---|---|---|---|---|
| alive_pee_sit | 3 | 3 | 37.8 | roll -13 against the model's +15 |
| rear_up (the staged one of boots 20 and 21) | 7 | 7 | 32.2 | its own watch stopped them all; replaced since by the continuous rear-up |
| alive_check_around_sit | 2 | 0 | 7.3 | nose up 26 against 19 |
| be_standing | 16 | 0 | 7.3 | roll +1.8 against -5.5 |
| be_resting | 3 | 0 | 6.4 | roll +1.2 against -5.1 |
| alive_wash_face_sit | 3 | 0 | 4.8 | roll -5.8 against -10.6 with the paw up |
| alive_sniff_sit | 1 | 0 | 3.7 | |
| stretch_sit | 1 | 0 | 2.8 | |
| alive_sit (the small sitting moves) | 12 | 0 | 2.3 | |
| be_sitting | 7 | 0 | 2.1 | |

None of the others leaves the band. Close to it: check_around sitting (the
nose 7 degrees higher than the model while the head turns: the legs' give
under the hind load, not in the rest finder) and lying down and getting up
(the model rolls him 5 degrees toward one side on the haunches and the
belly; the recordings stay level). The sitting face wash leans 5 degrees
less than the model. Nothing cheap to fix there; the get-ups from lying
(pop, the righting moves) are not watched.

### What to look for on the next boot

- The `tricks:` line of the session (`M tricks:` in the log) now carries
  `off_balance=N` and `model_refused=N` before the trick names.
- A5 for the random mode, and A5 again until a pee comes: he stands (if he
  sat), leans forward and away, lifts a hind leg beside his belly, tail up
  and twitching, puts it down. The log: `trick pee_sit: DONE after ...; off
  the model at most N deg ...`, N well under 8.
- `python -m kilo.logs tricks` on the boot's `.krec`: no `OFF BALANCE`.

## Boot 22: every move checked against the model (2026-12-02, from the recordings)

Build d893a7e7 on the card (mind and body): the first floor run of the
predicted attitude on every pose with the OFF BALANCE watch, the original
firmware's tricks as engine moves, the engine's pee, the five speed levels,
the servo-travel report (protocol 3.1, EVENT `JOINT_TRAVEL`) and the new
rear-up. The owner's standing rule after the pee: **every** move of the
boot is checked against the model, not only the ones in question. The
rear-up has its own write-up (rear-up-trick-results.md, "boot 22"), the
walks theirs (walk-trial-results.md, "Boot 22"). What the instruments
recorded (`~/kilo-logs/kilo-card-b22.log`, `rec-card-b22.krec`,
`run-b22-*`), read with the new one-command check:

    python -m kilo.logs boot ~/kilo-logs/rec-card-b22.krec --card-log ~/kilo-logs/kilo-card-b22.log

Times are the recording's, seconds after the Pi started (the card log's
are 0.8 s behind). Guesses say **[inferred]**.

### Every move, against the model

"Off the model" is the reading minus the model's prediction at the same
moment (the mind's own prediction for each pose, followed between poses
along their ease, 120 ms late, as the mind's watch does), the largest over
all plays of that move, nose up and roll apart. The band is 8 degrees (OFF
BALANCE: 5 readings in a row beyond it); "matches": every reading within 4
degrees. The walks' prediction is a level body; their nose-up error
includes the tilt sensor's own offset (about 2 degrees).

| move | times played | worst off the model, nose up / roll (deg) | verdict | ended | note |
|---|---|---|---|---|---|
| be_sitting (stand to sit) | 2 | 2.0 / 2.2 | matches | 2 DONE | |
| be_standing (sit to stand) | 4 | 7.2 / 1.6 | off but inside band | 3 DONE, 1 STOPPED (a second B6) | **7 degrees ahead of the model every time**, at +0.35 s: the board's balance pushing (below) |
| alive_sit (the small sitting moves) | 5 | 3.4 / 3.9 | matches | 4 DONE, 1 STOPPED (B6) | the right hind knee at the end of its travel by 0 to 1 degree while sitting |
| stretch_sit | 2 | 3.8 / 1.6 | matches | 2 DONE | held 25.7 to 26.7 nose down, as boot 21 |
| wave_head (new) | 1 | 6.5 / 1.2 | off but inside band | STOPPED after 0.45 of 1.94 s | cut by the random mode's own startle (below) |
| dig (new) | 1 | 7.2 / 12.3 | off but inside band | DONE, on time | the 12.3 is the model's: one-tick poses it rolls to -11.6, which the servos never reach (he rolled -6 at most); the left front shoulder asked 3.75 degrees past its travel |
| butt_up (new) | 1 | 6.5 / 11.2 | off but inside band | DONE, on time | the planned roll (-16.6) came true (-16.8 to -17.0, held 2 s); the 11.2 is 0.2 s of lag on the way back; the left front leg (in the air) asked 17.5 and 27.75 degrees past its servos' travel |
| rear_up | 2 | 13.0 / 22.5 | OFF BALANCE (the laptop's watch) | 2 STOPPED by its roll guard | rear-up-trick-results.md |
| trot forward, 144 to 201.6 mm/s | 1 | 3.1 / 4.0 | matches | stopped (B6) | turned about 26 degrees left unnoticed: the heading hold's gyro offset was wrong (walk-trial-results.md) |
| trot turning right in place | 1 | 3.6 / 3.8 | matches | stopped (B6) | 10 degrees a second |
| trot turning left, then right, in place | 1 | 3.6 / 3.7 | matches | stopped (B6) | left 33 degrees a second, right 8 |
| the body's own STAND from sitting | 1 | (not modelled) | - | - | after the second B6 cut the engine's stand: 26.7 to -1.3 nose up in 0.8 s, level |
| the body's own SIT after each rear-up | 2 | (not modelled) | - | - | the rear-up's landing |

Nothing tipped. Nothing but the rear-up left the band (its own guard
stopped both plays at a roll of 12.6 and 13.6 degrees). The session line's
`off_balance=0 model_refused=0` is right for the mind's watch, which leaves
the rear-up to its own guard. The pee did not come up: the random mode drew
5 tricks (stretch twice, wave_head, dig, butt_up), so the engine's pee is
still untried on the floor.

### What a person watching would have seen

1. **He stood up with a lurch** (be_standing, all four times)
   **[inferred from the numbers]**: 0.35 s into the 0.6 s move his nose
   was 7 degrees lower than the model (5.9 against 13.1), against 2.4 to
   3.8 on boots 20 and 21 with the same move. Not dangerous.
2. **The wave_head trick stopped almost at once**: he leaned forward to
   start it, the head's distance sensor saw the floor coming (`percept
   approaching`; the guard 40 ms later: "seen=floor"), and the random mode
   took that for something approaching and "startled": stood up
   (be_standing), asked to sit 0.1 s after that and to stand again 0.1 s
   later. A startle also cut boot 21's face wash. **[inferred]** The random
   mode reacts to his own head going down: 19 `approaching` percepts this
   boot, most at the start of a move that tips the head down.
3. **The first trot drifted left** about 26 degrees in 7 s while the log
   said "turned -1.6 deg" (walk-trial-results.md).
4. **Turning right in place was slow**: 8 to 10 degrees a second, against
   33 turning left at the same speed.

### Why he stood up ahead of the model: the board's balance on a wrong reference [recording, reading the code]

Since build d893a7e7 the trick player sets the BALANCE flag on every pose
the model has on four feet (`kernel/mind/tricks/player.cpp`, `send_key`),
so the board's balance now corrects during the moves, toward the attitude
the mind predicted for each pose (TELEMETRY `ref_pitch`, `ref_roll`). On
boots 20 and 21 it did not (correction 0 in every move).

But the board starts a stream's reference at level
(`body/src/core/stream.cpp`: `c.pitch = c.roll = 0` when a stream starts)
and moves it from there to the first pose's prediction. Sitting, he is 26.7
degrees nose up, and the reference said 0 at the move's start. The
recording, be_standing at 49.5 s: the reference 0.0, -0.3, -0.8 ... -2.3
nose up while the reading went 26.7, 25.8, 21.4, 13.9 ...; the correction
the legs carried rose 2 degrees a reading to **12.6** and fell back as he
got there. In the stretch from sitting it reached **14.8, against its
15-degree cap** (`max_corr_deg`).

| move from sitting | correction at most (deg) | nose up off the model at +0.35 s, boot 22 | the same, boots 20 and 21 (no correction) |
|---|---|---|---|
| be_standing | 12.6 to 13.3 | -6.9 to -7.2 | -2.4 to -3.8 (9 plays) |
| stretch_sit | 14.6, 14.8 | -3.4, -3.8 | -2.8 |
| wave_head, butt_up (their first pose stands him up) | 13.0, 13.1 | -6.5, -6.5 | (new) |
| be_sitting (from standing: he starts near level) | 5.0, 5.1 | +2.0, +1.7 | -2.1 to +1.6 |

So the correction pushed him through the first pose faster than planned,
about 4 degrees on top of the model's old error. Inside the band, so the
watch let it pass; but the model no longer predicts these moves as well as
on boot 21, and in the stretch the correction was at its limit. The fix
belongs in the stream (the first key's reference from where the body is,
or the mind's prediction for the pose he starts in) or in the player (no
BALANCE on a move's first key). It is the owner's choice and is not made
here.

### The rest of the boot, by the instruments

- **The boot flash**: c2b90661 to d893a7e7, 216 pages, one attempt, 8.8 s,
  verified; the body back with reset cause FLASHED and protocol 3.1.
- **WATCHDOG twice**, at 2.4 and 13.0 s: the card's mount and the USB scan
  (the Pi's loop waited 1.5 and 1.6 s), as on boots 19 to 21. Expected.
- **The link**: 1 frame failing its check, 1 receive overrun (at 13 s, in
  the USB scan; the receive ring at most 84 % full), 3 line breaks (the
  flasher's resets). `SET_STREAM: no answer, retry 1` at the start of each
  of the 3 walks: the retry went out in the same millisecond as the first
  try and both were answered. **[inferred]** A retry timer that fires at
  once; harmless.
- **The Pi's loop** after start-up: no pass over 4.7 ms. At 65.8-66.8 s it
  ran 300-377 passes a second for two seconds (its work 2.3 ms a pass on
  average) while the mind predicted butt_up's 14 poses before playing it.
  The card's slowest call was 50 ms (renaming a block file; boot 21: 98 ms).
- **The board's tick**: at most 8.8 ms of its 20, 0 overruns, 0 poses
  dropped, 4 POSE_UNDERRUNs, each at the end of a move (dig, a stretch, a
  rear-up's landing, a stand), as on boot 21.
- **Battery**: 7.47 V at the flash, 7.37 V at the lowest (the first stand,
  15.6 s), 7.6 to 7.7 V for the rest.
- **The servo-travel report works**: 16 JOINT_TRAVEL events. The right hind
  knee (joint 14) 0 to 1 degree past the end of its travel while sitting
  (the hind legs' `limited` while sitting, seen since boot 19, now named);
  the left front knee (joint 12) 2.75 degrees in STAND; the left front
  shoulder (joint 8) 3.75 in dig; in butt_up the left front leg 17.5
  (shoulder) and 27.75 (knee) degrees past its servos' travel: the
  original's pose asks more than Kilo's servos give. That leg was in the
  air, so the attitude still came out as the model said.
- **No self-measurement**: C5 was not pressed, so there is nothing to fit.

### The keys

34 presses (52 repeats ignored, as they should be), each doing what the key
table says but these:

| press | what it did | against the table |
|---|---|---|
| C6 at 67.3 and 72.6 s | `ignored (behaviour runner active)` | by design (the random mode silences the remote but for B6, A7, C7, A5); but the session counts `ignored=0`: a bookkeeping slip |
| B6 at 73.9 s, B6 again at 74.7 s | the first stopped the random mode and started the engine's stand from sitting; the second, 0.8 s later, stopped that stand after 96 ms (`the move be_standing did not finish: STOPPED`), and the stopped move's end posture took him up by the body's own STAND (40 ticks), not by the model | he ended standing, as B6 asks, but by a move the model neither planned nor watched |
| C6 at 103.9 s, while turning left in place | turned right in place | the table says only "from standing: turn; walking: steer"; switching the turn is sensible but unwritten |
| A1 (twice) | one continuous rear-up, up to 48.2 degrees | `kernel/mind/README.md`'s table still describes the staged rear-up (28, 40, 54 degrees, A1 again for the next stage) |

The trot's speed keys: A4 started it at 144 mm/s; B7 to 180 (level +4, a
10-tick swing) and 201.6 (+5, 11 ticks), then "already the fastest forward"
ten times. The walk's and the crawl's new levels were not tried (no C4, no
B4).

### The model on unseen data

`kilo model score --tricks` on boot 22's runs (none of them in any fit).
Pitch / roll rms of the reading against the model's replay, degrees:

| segment | ticks | the model | the planner's own |
|---|---|---|---|
| trot 1 (144 to 201.6, forward) | 342 | 0.65 / 1.11 | 0.87 / 1.53 |
| trot 11 (turning right in place) | 161 | 0.72 / 1.29 | 0.63 / 1.16 |
| trot 16 (turning left, then right) | 546 | 1.39 / 1.67 | 1.23 / 1.46 |
| **the gaits** | 1049 | **1.11 / 1.45** | |

Against boots 19 (1.05 / 1.35), 20 (0.94 / 1.03) and 21 (1.07 / 1.21):
the pitch as before, the roll the worst of the four, from the turns in
place (the forward trot scored better than boot 21's trots). The tricks'
segments in that score are too short to compare (15 to 55 ticks each: it
keeps only readings under 20 degrees of tilt, after a move's first 25
ticks); the table above is the tricks' measure.

### What it means

- The model predicts every move of the boot within its band; the new
  tricks (wave_head, dig, butt_up) did what the model said, butt_up's
  planned 17-degree roll included.
- The board's new balance in the tricks pushes the moves from sitting
  toward a reference that starts at level: the one change that made the
  model's prediction worse this boot.
- The random mode startles at his own head going down, and the heading
  hold started blind (walk-trial-results.md). Neither tipped him.
- Still untried on the floor: the engine's pee, the walk's and the crawl's
  five levels, C5 C5, B1, the engine's paw wash.

## Boot 23: every move checked against the model (2026-12-03, from the recordings)

Build 8760b01f on the card (mind and body): one path for every move, the
stand-up's reference from where he is (boot 22's fix), the get-up on the
one model. What the owner did: B6 stand; C5 C5 twice (the first
self-measurement of script 3, turned round in between: model-fit-results.md,
"2026-12-03"); B6 and A7 four times; one trot (A4, B7 up to 201.6 mm/s,
about 21 s); A7. Read with

    python -m kilo.logs boot ~/kilo-logs/rec-card-b23.krec --card-log ~/kilo-logs/kilo-card-b23.log

Times are the recording's (the card log's are 0.77 s behind).
**[inferred]** marks a guess.

### Every move, against the model

| move | plays | worst nose up / roll off the model (deg), the watch's straight line | the same through the model's bend (this change) | ended |
|---|---|---|---|---|
| be_standing (from lying) | 4 | 2.3 / 5.7 (roll rms 1.6 to 2.0) | 2.1 / 2.4 (roll rms 0.3 to 0.9) | 4 DONE |
| be_resting (lying down) | 4 | 1.5 / 5.9 (roll rms 1.8 to 2.0) | 1.7 / 1.5 (roll rms 0.3 to 0.5) | 4 DONE |
| trot forward, 144 to 201.6 mm/s | 1 | 2.4 / 2.8 (rms 0.90 / 1.22) | the same (a walk) | stopped (B6) |
| the self-measurement, twice | 2 | replay: 0.63 / 1.35 and 0.51 / 1.24 rms | | 2 DONE |
| the body's own REST at boot | 1 | not modelled | | |

The stand-up's nose error is 2.1 degrees at most (boot 22: 7.2, the board
pushing toward a reference that started at level): that fix worked. The
worst stand-up after the change (2.4 degrees of roll) is the first one,
from the body's own REST at boot.

### The roll "off the model" on every lie-down and stand-up was the watch's straight line [recording, the model followed on the laptop]

Lying down (be_resting, two moves of 25 ticks): in the first move the
left front knee (joint 12) is asked for -45 degrees and stops at -32.25,
the end of its servo's travel with Kilo's calibration (the board's
`JOINT_TRAVEL j12 -12.75` on every REST; `limited` set from then on).
**The model has that cut**: its rest finder (engine/rest.h) takes every
joint as the servos reach it, the predictor's pose included, and the
predicted end of that move is roll -7.0, read -7.3. What the model also
has, and the watch did not use: the knee reaches its stop only 83 % of the
way through the move (from +30 to -45 degrees, stopping at -32.3), and
until then he stands level on four feet; then the left back foot lifts and
he rolls 7.5 degrees onto his right side in the last sixth
(`stance.follow` on the laptop, and the predictor's own samples). The
recording, lying down at 343.5 s: the roll -0.8, -0.7 ... +0.7 to 0.46 s,
then -1.4, -3.9, -6.3, -7.3 by 0.66 s. The watch (and the boot check on
the laptop) drew the attitude in a straight line between the two ends of
the move, so it had him rolling from the start: 5 to 6 degrees off at
+0.5 s. Standing up is the same backwards: level again a fifth of the way
into the last move, the straight line still half rolled at +0.9 s.

So the model predicted what the body did, joint that cannot reach
included; the comparison did not ask it. **Fixed** (`kernel/mind/engine/predict.h`):

- the predictor keeps its path along each move and records the **knot**,
  the point where the path is furthest from the straight line between the
  move's ends, when 1 degree or more (how far along, the pitch and roll
  there);
- the mind's watch (`tricks/model.cpp` `GuardWatch::path_at`) draws its
  line through the knot; the band's widening is now what the path departs
  from that line (the code said "the straight line" and measured only a
  path going beyond its ends, so a path that bends inside its range, as
  this one, widened nothing: wide 0.0 on every lie-down);
- the recorder writes the knots (`model knot=frame:thousandths:pitch:roll`),
  engine-judge prints them, and `kilo.logs` (watch, boot) follows them; on
  a recording from before (boots up to 23) it asks the predictor again for
  the knots alone, from the posture nearest the first reading.

Tests: `kernel/host/tests/test_tricks.cpp` (the knot of REST to STAND and
back where boot 23 had it, the watch's line through it),
`mind/tests/test_watch.py` (the same readings off by 5 degrees on the
straight line, within 1 through the knot). Boot 23 re-checked: the roll's
worst 0.8 to 1.5 lying down and 0.8 to 0.9 standing up (2.4 the first,
from the body's own REST), rms 0.3; the nose up 1.6 to 2.1, rms 0.7 to 0.9
(lying down a little worse than the straight line's 0.6: the pitch's knot
is small and the servos' lag is not in the line).

**Still straight: the board's reference.** The POSE keys carry only the
frames' ends, and the board moves its balance reference in a straight
line between them. In the stand-up's last move (the BALANCE flag on) the
reference lagged the real roll by up to 2.5 degrees, and the board's
correction rose to 1.2 degrees of roll and 1.4 of pitch against it (0.82
to 0.98 s into the stand-up at 346.5 s; 1.4 to 1.6 degrees at most in
every stand-up) **[recording]**: it pushed against the
body doing what the model said. Small, and it ends with the move. Sending
the knot to the board (an extra key on the same joint-space line) would
change the move's ease; it is a design choice, not made here.

### The trot [recording]

A4 at 371.0 s: 144 mm/s (stride 27.4 mm, period 360 ms); B7 at 378.5 s:
180 (41.4 mm, 440 ms, a 10-tick swing); B7 at 379.4 s: 201.6 (50.4 mm,
480 ms, 11 ticks); three more B7, "already the fastest forward"; B6 at
391.8 s. 1039 ticks sent, 0 skipped, 0 underruns, 0 holds, 0 catches; the
board's correction at most 0.1 degrees.

- **The heading**: the hold's own line "trot turned -1.1 deg, held 20 s,
  then -0.16 deg/s; trim 0.03 learned 0.03 (model 0.04); gyro offset
  -0.05", the offset known from the start (`offset_known=1`). The gyro over
  the whole run: -3.0 degrees raw, -2.0 less the hold's offset, -4.2 less
  the +0.06 degrees a second it read standing just before and after. The
  resting readings moved between -0.06 and +0.07 degrees a second over the
  boot, so the turn is 2 to 4 degrees right in 21 s, against boot 22's 26
  degrees left in 7 s: the heading fix works. No ground truth (nobody
  measured where he ended).
- **The odometry**: "feet pushed 3558.8 mm in 21 s, x 1.00 (model) = went
  3558.8 mm, 171.8 mm/s; at 3556.0 ahead, -25.4 left". The ground fraction
  is still the model's 1.00, not measured; a tape on the floor would make
  it a measurement.
- **Against the model**: nose up -2.4 / roll 2.8 at most, rms 0.90 / 1.22
  against the walk's level plan; the replay 0.50 / 0.91, the best trot
  scored so far (boot 22's forward trot: 0.65 / 1.11).

### Health, by the instruments [recording, card log]

- **The boot flash**: d893a7e7 to 8760b01f, 217 pages, one attempt, 8.8 s,
  verified, back with reset cause FLASHED.
- **WATCHDOG at 2.4 and 13.0 s**: the card's mount (the loop waited 1.5 s)
  and the USB scan (1.6 s) at boot, as on boots 19 to 22. Expected.
- **3 line breaks**, all in the flash (2.4, 2.8 and 10.8 s: the flasher's
  resets of the board).
- **STATS_REQ no answer** (4 tries, 10.8 to 11.0 s): during the flash, the
  board rebooting (its HELLO at 11.3 s). One episode; the boot check
  counted its warning twice (the card log and the recording).
- **SET_STREAM retry at 370.97 s**, at the trot's start, as at every walk's
  start on boot 22: a plain bug, **fixed**. The link took its clock once
  at the start of a pass, handed the frames to the mind (here the remote's
  key, which started the trot and asked SET_STREAM, stamped with a later
  clock reading), then ran the retry timer with the older time: the age
  came out negative, as an unsigned number huge, and the retry went at
  once. `kernel/mind/link/serial_link.cpp` `poll` reads the clock again
  before its timers; test `test_link.cpp`
  `test_a_command_asked_in_the_poll_is_not_retried_at_once`. Harmless
  before (the board acks a repeated seq without running it twice).
- **8 POSE_UNDERRUNs**: not at the start of the moves but at their end,
  each one tick after the last key (the move's own hold) was reached, 3 ms
  before the mind's SET_POSTURE that ends the stream (32 to 38 ms after
  each self-measurement's end). 6 of the 8 posture moves and both
  self-measurements; the other 2 had the posture in time. The board holds
  the last key meanwhile: harmless, by design ("reaching its last key with
  none queued, the body holds it").
- **The Pi's loop**: 99 ms passes at 396.9 and 397.8 s, and passes under
  800 a second at 39.8, 164.8, 299.8, 362.8 and 396.8 s: each a card save
  of a run just ended (`card: write_max_us=98061
  write_max_what=renaming_a_block_file`) **[inferred for all but the last,
  whose save the log shows]**, while he stood. Not a fault while
  still; a 99 ms pause in a walk would be (the board holds 2 keys). The
  saves come after a run ends, so none fell in a move.
- **The board's tick**: at most 9.2 ms of 20, 0 overruns, 0 poses dropped.
- **Battery**: 7.53 V at the flash, 6.54 V at the lowest; "tired" (4 %)
  at 392 s, after the trot.

### What it means

- The model predicted every move of the boot. The lie-down's and the
  stand-up's roll was the watch's straight line, not the model; with the
  knot the posture moves are within 1 to 2.4 degrees all the way.
- The left front knee cannot reach REST's -45 degrees on Kilo's
  calibration; the model knows, and REST lies 8 degrees onto his right side
  because of it. Whether REST should ask for what the knee can reach is the
  owner's question (the posture table is the original firmware's).
- The trot held its heading to a few degrees.
- Still untried on the floor: the engine's pee, the walk's and the crawl's
  five levels, the engine's paw wash.

## Boot 24: turns in place, a tired pack, every move checked (2026-12-03, from the recordings)

Build 9b353a0b on the card (mind and body). What the owner did: B6; A6
from standing (the walk turning left in place) a full circle, B6; C6 a
full circle the other way, B6; A5 (the random mode, 30 s: he sat, the
sitting fidget, lay down); B6; every trick key of rows 2 and 3 and A1:
all refused for the battery; B7 from standing (the walk forward at
level 1, 4.8 s), B6; A3, A1 twice (refused), B1 (refused: he stood);
A7. Read with

    python -m kilo.logs boot ~/kilo-logs/rec-card-b24.krec --card-log ~/kilo-logs/kilo-card-b24.log

The turns and the level-1 walk are in walk-trial-results.md, "Boot 24".
**[inferred]** marks a guess; nothing here is verified on Kilo.

### Every move, against the model [recording]

| move | plays | worst nose up / roll off the model (deg) | verdict | ended | note |
|---|---|---|---|---|---|
| the body's own REST at boot | 1 | - | not modelled | | j12 cut 12.75 (the left front knee, known: boot 23) |
| be_standing | 2 | 2.0 / 2.9 | matches | 2 DONE | |
| walk left (in place) | 1 | 1.7 / 4.4 | inside the band | stopped (B6) | turned +362 deg (the hold's offset off) |
| walk right (in place) | 1 | 2.2 / 3.9 | matches | stopped (B6) | turned -352 deg |
| be_sitting | 1 | 3.0 / 2.7 | matches | DONE | the board's correction up to 4.2 deg; j14 cut 0.25 |
| alive_sit | 1 | 0.2 / 2.0 | matches | DONE | |
| be_resting | 2 | 2.1 / 1.7 | matches | 2 DONE | j12 cut 12.75 |
| walk forward, level 1 | 1 | 1.4 / 2.7 | matches | stopped (B6) | +10 deg, the trim at its bound |

No fall, no catch, no hold of the walk's lift gate, no move off balance.
What stood out, each read in the recording:

- **be_sitting's balance correction, 4.2 degrees.** The move goes from
  standing (pitch +2.3) to sitting (-26.1) in 0.45 s, 60 degrees a second
  of nose up. The board's reference (the POSE keys' attitude, moved in a
  straight line between them) leads the body by the servos' lag: the
  model's 50 ms dead time and 70 ms to close 63 % say 7 degrees at that
  rate; the recording has the reference 9.3 degrees ahead at 147.33 s
  (ref -18.0, read -8.7), and the board's correction there -4.2 (nose
  up), falling to 0 as the body arrives at -25.8 with no overshoot. So it
  is the board chasing a reference without the servos' lag, the same
  thing boot 23 saw in the stand-up (1.2 to 1.4 degrees). The watch, which
  has the lag, saw at most 3.0 degrees. Not a fault; giving the board's
  reference the lag (or a knot) is the design choice boot 23 left open.
- **JOINT_TRAVEL j14 +0.25 in be_sitting**: the right hind knee asked a
  quarter of a degree past its servo's travel in the sit; the model takes
  each joint as the servo reaches it. Nothing to do.
- **The left turn's roll, -4.4 at worst**: its mean error -0.64 degrees
  (right side lower than the plan) with the board correcting +1.05 on
  average, where the right turn's mean error is +0.09 and the board's
  -0.07. One more left-right difference, in the same turns that run left
  1.5 times as fast **[inferred: the same cause]**; inside the band.
- **The level-1 walk**: the trim at its bound at 1.1 s (see the walk
  results); against the model 1.4 / 2.7, matching.

### The distance sensor's dropouts: no echo, not a failing sensor [recording]

The guard's line at the end: 1055 readings, 525 dropouts, 1018 floor
readings ignored. The floor filter is the third number (readings at or
beyond where the beam meets the floor); a dropout is a reading of 0 (no
echo) or beyond 2.5 m. All of boot 24's were 0, in long unbroken
stretches: 89 to 95 s (standing up, the turn starting), 110 to 120 s
(the end of the left turn and the start of the right: facing the open
room), 143 to 173 s (sitting nose up 26 degrees, then lying). Standing
still from 178 to 220 s there was none, and the readings held within 8
mm (592 to 600). A sensor that fails gives scattered zeros among good
readings; these are the beam with nothing in front of it, or pointed
up. To be sure: stand him facing a wall at 50 cm and at 1.5 m for 10 s
each; the guard's line should count no dropouts.

### The battery, and a refusal that says why [recording, this change]

7345 mV at switch-on, 7534 at its best (standing up), 6587 at the
lowest (lying down at the end), "tired" at 212 s (6992 mV at rest, 4 %).
Every trick key was refused under the single 7400 mV threshold while
walks ran: the owner saw only the generic purple and took the tricks as
done. Now (`docs/power.md`, "A move's battery"): a move's battery at rest
follows its predicted servo load, 6600 mV up to the posture moves' 0.44
kg cm, then a line to 7400 at the rear-up's 1.01 (as the model predicts
it today). On boot 24 every trick of rows 2 and 3 would have played (hi
needs about 6840 mV, kick 6990, the others 6600 to 6770; they were
refused at 7036 to 7233); the rear-up would still have been refused. A
refusal for the battery now shows as **purple and orange in turn,
three times** (`docs/signals.md`), its log line `signal refused_battery
why=key refused: battery`, and the remote's line names the load and the
voltage it needs (`hi refused: battery 6700 mV at rest (needs 6839 for
0.61 kg cm)`). The session's `refusals:` line already counted them by
reason (`total=11 battery=11`); the boot check now prints it.

Also seen: lying in the body's REST after switch-on the reading fell from
7229 to 7078 mV, and rose to 7534 within 4 s of standing up; from 170 s
the pack fell about 10 mV a second standing still. Both in
docs/power.md.

### The boot check itself: three key presses were missing [fixed]

`python -m kilo.logs boot` listed 21 of the 24 presses: a key's label
with parentheses (A3's "hi (wave)") did not match its pattern, so all
three A3 presses were left out. Fixed (`mind/kilo/logs/boot.py`, test
`mind/tests/test_boot_check.py`); it also prints the session's refusals
by reason and, for a walk recorded from this change on, the heading
hold's own account (the rate it turned against the plan's, its own turn,
whether the trim reached its bound).

### Health [recording, card log]

- **The boot flash**: 8760b01f to 9b353a0b, 8.8 s, back with reset
  cause FLASHED.
- **WATCHDOG at 2.4 and 13.0 s**, **3 line breaks** and **4 STATS_REQ
  with no answer** at 10 s: the flash and the card's mount and USB scan
  at boot, as on boots 19 to 23. Expected.
- **The Pi's loop**: its longest pass after start-up 79.8 ms at 217.8 s,
  as he lay down at the end (A7) **[inferred: a card save; the card's
  slowest write was 78.7 ms, renaming a block file]**; no long pass in
  any move.
- **The board's tick**: at most 9.0 ms of 20, no overrun, no pose
  dropped; two POSE_UNDERRUNs, at the end of be_resting (154.1 s) and
  be_standing (177.0 s), each the move's last key held.

## Boot 25: the rear-up, the walk through its speeds, a recording that stops early (2026-12-04, from the recordings)

Build ccca4295 on the card (mind and body; the body flashed from the card
at boot, 9b353a0b to ccca4295 in 8.8 s). What the owner did, as far as the
recording shows: B6, A7 (light sleep for 74 s), B6, C4 (the walk) with B7
and B5 through all five speed levels, B6, A1 three times (the rear-up),
B6. What he reported doing after that, of which nothing is on the card:
the tricks of rows 2 and 3, and the righting. His words: "The rear up
trick is looking really good. But the rear feet start too far back.
Should be directly under the knees. And the tricks look really good. But
play way too fast. I think you can go ahead and make the righting move
automatic now. Seems to work reliably." Read with

    python -m kilo.logs boot ~/kilo-logs/rec-card-b25.krec --card-log ~/kilo-logs/kilo-card-b25.log

The rear-up is in rear-up-trick-results.md, "Boot 25". **[inferred]**
marks a guess; nothing here is verified on Kilo.

### Why the recording stops at 225.5 s [recording, card log, reproduced on the laptop]

The card's blocks end at 225.5 s (block 40, sealed early: a save began
there), its log at 168.5 s (the save before the walk), and there is no
boot 26. No card error: the last metrics say `state=saving ...
errors=0`. What the saver did then (`record/saver.h` before 2026-12-04):

- it wrote only after a run's 2 s post-roll **and** 2 s more with nothing
  moving, or standing still once 8 blocks or 5 minutes had gathered;
- a save wrote the blocks first, then the run index, the log last; the
  log file's new lines exist on the card only once it is closed.

From 168.8 s nothing was ever quiet for 4 s until 225.5 s: the walk, B6,
three rear-ups 5 s apart, B6. At 225.5 s a save began and wrote blocks
23 to 40 (18 blocks, some 76 card calls at about 30 ms each). The log is
the last part of a save, and it never reached the card, nor did anything
later. **[inferred]** The next keys (the tricks, the owner says, back to
back) came before the save got to the log, and no 4 s of quiet came again
before he was switched off; the open log file's lines and everything
since were in RAM only. The other explanation the task named, saving
that stopped by itself, finds no support: no error, no slow call, and
the same rule reproduces it. On the laptop the same session (stand, three
rear-ups 5 s apart, B6, the six row 2-3 tricks back to back, power off)
with the old saver kept nothing on the card after the start, the log not
at all (`test_record.cpp` `test_saver_boot25_session`, run against the
saver of ccca429).

**Fixed** (kernel/README.md "Saving to the SD card"): saved once a second
whenever nothing streams to the body (0.2 s after a move, the post-roll
included), at once after a run; the blocks appended to one file per boot,
closed after each save. Standing still the laptop test holds the card to
within 1.04 s of now, the log to 0.98 s; in the boot 25 session the card
held everything up to 1.46 s before the cut, 1.3 s into the last trick. A
move under way is still lost if the power goes in it (the card cannot be
written while a move streams). A save that fails or falls 30 s behind is
never silent any more: a warning in the log saying why, tried again for as
long as it takes (an eye signal for it, white-red pairs, was made and then
removed the same day at the owner's word: nothing to do about it then;
docs/signals.md).

### Every move, against the model [recording]

| move | plays | worst nose up / roll off the model (deg) | verdict | ended | note |
|---|---|---|---|---|---|
| the body's own REST (from LIMP) | 1 | - | not modelled | | j12 cut 12.75 (the left front knee, known) |
| be_standing | 3 | 3.5 / 3.2 | matches | 3 DONE | |
| be_resting | 1 | 2.0 / 1.7 | matches | DONE | j12 cut 12.75 |
| walk forward, five speeds | 1 | 2.1 / 2.9 | matches | stopped (B6) | turned +5.7 deg (the mind's), the trim at its bound |
| rear_up | 3 | 36.1 / 13.2 | OFF BALANCE | 3 STOPPED | rear-up-trick-results.md |
| the body's own SIT (after each rear-up stop) | 3 | - | not modelled | | +54 to +27 nose up in 10 ticks |

What stood out, each read in the recording:

- **The walk through the speeds.** 34 s, B7 to 1.1x (63.8 mm/s asked,
  61.0 walked: the planner's cap) and 21 more B7 presses at the top, B5
  down to 0.4x (23.2 mm/s) and 12 presses at the bottom, B7 back to 1x.
  The model held (rms 0.71 / 1.13 deg, no hold, no catch, no underrun,
  the smallest margin with a leg up 2.5 mm, the planner's 2.5). The
  heading: he turned **+5.7 deg (left)** in 36 s by the mind's account
  (`walk heading: walk straight turned 5.7 deg, held 32 s at 0.15 deg/s
  (plan 0.00); trim -0.18, own 2.22 (model 3.30); gyro offset -0.24`).
  The trim reached its bound (-0.60) at 190.4 s, at 0.4x: the walk's own
  turn is about the same deg/s at every speed while the trim's reach
  shrinks with the speed, so at 23 mm/s the bound cannot steer it off
  **[inferred from heading.h's gain, not measured per speed]**. Not a
  fault of the hold; whether to let the trim reach further at slow speeds
  (kTrimMax 0.6, the remote's own steer goes to 1) is the owner's call.
- **The boot check said "turned -3 deg"** for the same walk: it summed the
  raw gyro, whose resting offset (-0.24 deg/s, 8.6 deg over the walk) it
  did not take off. **Fixed**: it takes off the offset the walk's heading
  mark carries (`mind/kilo/logs/boot.py` `_yaw`, test
  `test_a_walks_turn_less_the_gyro_offset`); it now says +5.
- **The Pi's loop "slow" from 88 to 161 s** was **light sleep**: A7 at
  56.1 s, the servos off at 60.4, light sleep at 87.7 s ("the loop idles
  10 ms a pass": 98-99 passes a second, each 10.1 ms, work under 0.2 ms),
  until B6 woke him at 161.4. Nothing else ran: no client, the PHY
  powered down. By design. The boot check counted those seconds as slow;
  **fixed**: light sleep is a stretch of its own (`light sleep (10 ms a
  pass by design, not counted): 87.8-161.8 s`; test
  `test_light_sleep_is_not_a_slow_loop`). What is left: 61.8 s (a card
  save while still) and 168.8 s, a 95.9 ms pass as C4 was pressed during
  the save at 168.5 s (its slowest call: 94.8 ms, renaming a block file):
  the walk started one card call late, as designed. Also seen in light
  sleep: **8,300-8,400 wfi wake-ups a second**, so the idle loop sleeps
  for about 0.1 ms at a time **[inferred: the USB host controller's
  8 kHz microframe interrupt; not measured]**. A question for docs/power.md,
  not a fault.
- **"servo lag +120 ms vs the model"** in the boot summary (`kilo log`)
  pools every streamed move of the boot; in the walk the predicted roll
  hardly swings, and no 8 s window of it gives a lag at all; the walk's
  own tracker (the mind's, its last 4 s) says 140 ms at quality 0.84
  against the model's 50 ms dead time. The rear-ups, where the measured
  nose ran well ahead of the model's (rear-up-trick-results.md), dominate
  the pooled number. **[inferred]** Not a servo measurement; the
  self-measurement's fit (70 + 69 ms) and the earlier walks (median 123 ms
  from the plan without lag, section 4 above) stand.

### Health [recording, card log]

- **The boot flash**: 9b353a0b to ccca4295, 8.8 s, reset cause FLASHED.
  WATCHDOG at 2.4 and 13.0 s, 3 line breaks, 4 STATS_REQ with no answer
  at 10.8-11.0 s: the flash, the card's mount and the USB scan. Expected.
- **The link**: no decode error, no overrun.
- **The board's tick**: at most 8.8 ms of 20, no overrun, no pose
  dropped, two POSE_UNDERRUNs (a move's last key held).
- **Battery**: 7470 mV at the flash, 7190 at the lowest (asleep), 7474
  in the last reading saved (225 s).

## Boot 26: hi tips him over, the rest on the model, the stand that should seem alive (2026-12-05, from the recordings)

Build 9b22dc86 on the card (mind and body; the body flashed from the card
at boot in 8.8 s). Battery 7508 mV at the start, 6701 lowest. Read with

    python -m kilo.logs boot ~/kilo-logs/rec-card-b26.krec --card-log ~/kilo-logs/kilo-card-b26.log

The owner's words: "He tips over with one of the tricks. And it seems like
sometimes he leans down and startles himself by seeing the ground too
close. Also when he's standing I would like some random twitching movement
like when he's in random mode." The trick is hi (docs/tricks.md, "Boot 26:
hi tipped him over"); the startle at 159.5 s, at the trot's top speed, was
the owner's hand in front of his face (he says so): the guard's quick stop,
red eyes and back-off were right. The standing life is new
(docs/movement-engine.md, "Alive while standing"). **[inferred]** marks a
guess.

### Every move against the model [recording]

Measured minus the model, the largest (degrees, nose up / roll), as the
boot check prints it; "band" is the watch's 8 degrees plus the model's
doubt.

| Move | Played | Off the model at most | Ended | What it says about the model |
|---|---|---|---|---|
| stand (the engine's, from the board's own REST and SIT) | 2 | 1.8 / 3.2 | DONE | matches |
| trot forward, 0.4x to 1.4x (57.6 to 201.6 mm/s) | 4 | -2.6 to -3.0 / 4.3, rms under 0.9 / 1.6 | stopped by keys, the last by the guard | matches; straight runs turned -0 to -2 degrees; the first (+39) was steered left with A6 on purpose. The +32.6 of the last is the guard's sit after it, not the trot |
| turn left in place (trot) | 2 | 1.8 / 3.5 | stopped | matches; held at 27.9 deg/s against the plan's 27.3 |
| turn right in place (trot) | 2 | 1.4 / 2.7 | stopped | matches; turned -82 and -73 degrees |
| walk back (the guard's back-off) | 1 | 32.6 / 3.9 (the sit that ended it) | the body's SIT took the legs | 7 holds, 1 catch, 3.6 mm the least margin |
| rear-up | 2 | +5.9 at "tall" (43.0 against 37.1); "up" 52.4 against 50.8, held 52.5 to 52.8 against 51.3 | DONE both | see below |
| rear-up, a third press | - | - | refused: 7128 mV at rest, it needs 7494 for 1.08 kg cm | the battery rule doing its job |
| hi | 2 | roll 6.5 less onto his right while the paw waves, then over onto his left | OFF BALANCE both, then ON_BACK | the model's tripod roll is wrong for this pose (docs/tricks.md) |
| table | 1 | 0.6 / 1.4 | DONE | matches |
| handshake | 2 | 4.0 / 2.0 | DONE | matches |
| scratch | 2 | 6.1 / 5.9, inside the band | DONE | holds 2.4 more onto his right than the model (-15 / -12.6); the -6.5 / -11.0 at 1.4 s is him lagging the model's quick topple onto the right front foot, not the hi error |
| kick | 3 | 3.4 / 3.0 | DONE | matches |
| come here | 2 | 2.2 / 6.4 (roll, at 2.2 s) | DONE, then stopped by a key | inside the band |
| pop (the get-up) | 2 | 7.9 and 7.8 at the wind-up | DONE, up at once both times | docs/righting-results.md |
| the random mode's sitting moves (alive_sit) | 12 | 11 within 1.4 / 2.8 (rms under 0.9 / 1.9) | 11 DONE, 1 OFF BALANCE | the one off by 28 degrees started while he was still standing (below); the rest match |
| good_boy (random mode) | 1 | 5.4 while it played | stopped when the tree chose to nap | the 24.9 the table shows is its straight way back to SIT, after the stop |
| rest (the engine's, three times) | 3 | 3.0 / 2.1 | DONE | matches (JOINT_TRAVEL on joint 12, the left front knee, -12.75: the known cut) |
| sit (the engine's), stretch_sit, paw_wash_sit | 1 each | 1.8 / 2.0; 10.2 / 1.2; 1.3 / 1.9 | DONE | the stretch dips 10 degrees further nose down than the model at 3.5 s, inside its band |

**The rear-up goes higher in "tall" than planned.** In "tall" (the quick
rock back onto his haunches, at up to 175 degrees a second) he reached 43.0
and 42.6 nose up where the model's path said 37.1; at "up" he was 1.6
higher than the model, and held 1.2 to 1.5 higher. Boot 25, before the
model's rear corners went up 24 mm, sat at 43.4 to 45.1 in "tall" against
the model's 30.3: the same place on Kilo both boots, and the model's
correction closed half the gap (30.3 to 37.1). **[inferred]** What is left
is still the model's rest in "tall" (he sits back about 6 degrees further
than the rigid model puts him, on his haunches), not momentum: the
measured stays at 43 after the rise, it does not swing back. Not changed:
the watch's band (12) holds it, the top matches within 1.5 degrees, and
fitting the haunches further from two boots of one pose would be a guess;
a side photo of him in "tall" would settle where his rear corners touch.

**A sitting move began while he stood** (160.1 s). The guard's quick stop
asked for SIT (the behaviour runner's sitting variant) and its back-off
then started a walk back; between the two the body was IDLE and still
standing, and the alive layer saw SIT asked and played a sitting move:
28 degrees off the model, stopped by the watch. Now a small move starts
only when the state estimate has him settled in that posture, or his own
move before ended there, and never while a walk is under way
(`test_alive_waits_for_the_posture`).

**The distance sensor's drop-outs**: 172 of 3607 fresh readings: 124 with
no echo (0) and 48 beyond its 2.5 m (the room's far walls, and nothing
ahead). None caused anything. No guard action in boot 26 was caused by the
floor: the one stop was the owner's hand.

## Boot 27: keys ignored in the random mode, a stand that only leaned, every move checked (2026-12-06, from the recordings)

Build e5fef4ae on the card (mind and body; the body flashed from the card
at boot in 8.8 s). Battery 7507 mV at the start, 7038 lowest. Read with

    python -m kilo.logs boot ~/kilo-logs/rec-card-b27.krec --card-log ~/kilo-logs/kilo-card-b27.log

The owner's words: "When he's standing his posture shifts, but his head and
tail remain still! I would rather have his head and tail shift. Body just a
little. And while he was in random mode he just wouldn't do any tricks! No
feedback or anything!" **[inferred]** marks a guess.

### The keys in the random mode: 31 presses ignored, silently [card log, fixed]

From 98.8 s (A5) to 195.1 s (B6) every key but A5 and the stop keys was
logged `ignored (behaviour runner active)` and nothing showed on him: 31
presses (A3 2, B3 3, C3 7, C2 5, A2 5, B2 2, A4 1, B4 2, C4 2, A1 2). The
remote's rule then was that only B6, A7, C7 and A5 act while the runner
runs. Now a trick key plays its trick and the random mode goes on after
it; every other key ends the random mode and does its own action; a key
that cannot act gives the refused signal (docs/architecture.md, "Who may
ask for what"; the host test `test_every_key_in_every_mode`).

**come here played twice (225.15 s and 226.14 s).** Two real presses, 0.8 s
apart (boot 26 had the same, 0.9 s apart). Making come_here takes about 1.4 s;
the second press waited in the queue, and when the first started the
second was taken as "the same key again: stop it", then played it anew.
Now the same key while its trick is under way changes nothing ("is playing
already").

### The stand that only leaned [recording, fixed]

The standing idle moves (alive_stand, 4 played) left the head to the body
in every frame but the look, and the tail in every frame but the tail
swish; the random mode excluded the head altogether; and the body's moves
(shift, lean, dip, sway, stretch) were drawn about 65 per cent of the time
standing idle and 83 per cent in the random mode. The recordings have no
joint angles, so how still the head and tail were is not measured; the
frames the mind sent say so. Now most standing moves are the head's (a
look, a scan, a glance, a head cock) and the tail's (a swish, a wave, a
twitch, held to one side), often together; the body's are rare, half as
large as before, and always come with a look; every move is checked on the
model before it plays and drawn again smaller if it would tip him (the
sitting move refused at 144.1 s, "a topple, mm, in frame 1 (6.6 against
6)", could not happen now). Sitting was not at fault: his head moved there
every 0.8 to 3 s (38 looks).

### Every move against the model [recording, card log]

| Move | Played | Off the model at most (nose up / roll, deg) | Ended | What it says about the model |
|---|---|---|---|---|
| stand (be_standing) | 6 | 3.9 / 3.7 | DONE | matches |
| sit (be_sitting) | 4 | 3.3 / 2.0 | DONE | matches |
| rest (be_resting) | 1 | 1.5 / 6.8 | DONE | inside the band; JOINT_TRAVEL j12 -12.75, the known cut |
| walk forward, 0.4x to 1.1x (23.2 to 63.8 mm/s), then trot with steering right 1 to 3 and 1.25x | 1 run | 2.8 / 5.5 | stopped by B6 | inside the band; turned -52 deg, most of it the steering asked; walking straight he turned 3.3 deg/s on his own and the heading trim sat at its bound (-0.60) from the start |
| trot right in place | 1 | 1.6 / 3.8 | stopped | matches; held -26.2 deg/s against the plan's -27.3 |
| trot forward 0.4x to 1.4x (57.6 to 201.6 mm/s), steering right 1 | 1 | 2.7 / 3.8 | stopped | matches; own turn -3.6 deg/s against the model's -1.6 |
| rear-up | 1 | 22.8 / 4.8 (the end, below) | DONE | "tall" 41.6 against 37.1, "up" held 51.5 to 52.7 against 51.3: see below |
| rear-up, the second | - | - | refused: 7381 mV at rest, it needs 7494 for 1.08 kg cm | the battery rule |
| table | 1 | 0.4 / 1.4 | DONE | matches |
| handshake | 1 | 3.7 / 2.2 | DONE | matches |
| scratch | 1 | 5.2 / 6.1 | DONE | see below |
| kick | 1 | 2.9 / 3.2 | DONE | matches |
| come here | 2 (the first stopped at its start) | 2.4 / 5.8 | DONE | inside the band |
| butt_up (random mode) | 1 | 12.5 at 4.41 s (roll 1.6 against -10.8) | DONE, adapted once | the held pose matched within 0.3 deg (-21.3 / -16.5 against -21.2 / -16.5); the 12.5 and the hold (ADAPT, 8.1 of 8.8 at 1.13 s, settled in 160 ms) are the roll moving at a different moment than the model's ease, on the way in and out; JOINT_TRAVEL j8 +17.5 and j12 -27.75 twice, see below |
| check_around (random mode) | 1 | 5.1 / 2.1 | stopped by the tree (startle) | inside the band |
| paw_wash (random mode) | 1 | 0.4 / 1.6 | DONE | matches |
| alive_sit (random mode) | 12 (1 refused) | 1.7 / 2.8 | 8 DONE, 4 stopped | matches |
| alive_stand | 4 | 0.4 / 1.3 | 2 DONE, 2 stopped by keys | matches (small leans: see above) |

**Scratch: the same as boot 26, a different sample.** Boot 27 reported
-18.8 against -12.6, boot 26 -6.5 against -11.0. Frame by frame the two
plays are the same: both settle onto his right at -15.0 to -15.8 while the
leg scratches, against the model's -12.6 (2.4 to 3.2 deg more), and both
rise and come back on the same path within a degree. The "worst" is only
where the largest gap fell: in boot 26 at 1.49 s, while he was still
lagging the model's quick topple onto the right front foot; in boot 27 at
1.69 s, as he overshot it on the way to his lean. **[inferred]** The
steady 2.4 to 3.2 is the three loaded legs giving under his weight (the
model's legs are rigid); not fitted from one pose.

**Rear-up "tall" 41.6 against 37.1** (boot 26: 43.0 and 42.6, boot 25 43.4
to 45.1 against 30.3). The same place on Kilo for three boots; boot 26's
reading of it stands (he sits back further on his haunches than the rigid
model). **The end of the rear-up is not on the model:** in "sit" (7.02 s)
he was at 49.6 nose up against the model's 34.3, still rising, and the
body's own SIT then took him from 56.6 to 27.2 in 10 ticks: the drop the
owner sees. The rear-up's way down is being rebuilt (docs/rear-up-trick.md).

**butt_up asks the left front leg past its servo** (JOINT_TRAVEL joint 8
+17.5, joint 12 -27.75, twice, the same as boot 22). The engine clamps the
original's rows to what each joint reaches by the model's calibration
(`engine/skill.cpp`), so the model believes these angles reachable and the
body's servo travel does not: the model's reach for the left front leg is
off. **[inferred]** The same as the left front knee's known -12.75 cut on
every REST. Not changed: it needs the leg's travel measured.

### Health [recording, card log]

Body flashed from the card at boot (8.8 s). Link: 0 decode errors, 3 line
breaks. Pi loop: the longest pass 164 ms at 124.8 s (the card log's
write; warnings "writing the log took N ms"). Board: tick at most 8.9 ms of
20, no overruns, 15 underruns. Battery 7507 mV first, 7038 lowest, 7394
last.
