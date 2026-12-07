# Rear-up trick: results

Runs of docs/rear-up-trick.md. Newest first. Copy the block below for each
run and fill in what you saw; "don't know" is a fine answer. After each
play, `kilo runs --host kilo.local --fetch last` keeps the recording and
prints the per-keyframe table (section 6 of the procedure).

## YYYY-MM-DD, run N

Build (mind kernel, with `KILO_REAR_UP=1`): ...   Battery at the start: ... mV
Floor: ...   Foam or cardboard over the Pi: yes / no   Tail straight back in stand: yes / no
Video: from his left side / from behind / both

| Step | Nose up from `kilo log trick` (model) | What you saw |
|---|---|---|
| look, crouch | (-2, +11) | the tail straight back? the hind feet under the knees? |
| settle | (+23) | front legs straight, the tail tip on the floor under his middle? |
| gather, rear | (+20, +57) | onto the hind feet and the tail, paws folded, in one go? held for the second? sinking? tipping back? |
| stretch, bat_l, bat_r, fold | (+57) | both paws up? one bat each side? |
| lower, resettle, recrouch, stand | (+20, +23, +11, -2) | front feet down gently? standing at the end? |
| stopped? the log line (`off the path`, `roll`, `nose rising`, `landing`) | | |
| the loads line at the start (`rear_up loads (the model): ...`) | | |

Anything else:

## 2026-12-06, boot 27: one play, done; sat back further in "tall" again; the end drops him

Build e5fef4ae, `KILO_REAR_UP=1`, one A1 press standing at 86.0 s, battery 7507 mV at boot; a second press at
233.3 s refused (7381 mV at rest, it needs 7494 for 1.08 kg cm). Recording `~/kilo-logs/rec-card-b27.krec`
(run 5), card log `~/kilo-logs/kilo-card-b27.log`.

- DONE after 7187 ms, off the model at most 4.5 deg (at 2.74 s, in "tall": 41.6 nose up against 37.1). Boot
  26 had 43.0 and 42.6 there, boot 25 43.4 to 45.1: the same place on Kilo three boots running.
- "up" held 51.5 to 52.7 against the model's 51.3; roll at most -1.8.
- **The end**: in "sit" (7.02 s) he was at 49.6 nose up against the model's 34.3, still rising; the body's
  own SIT then took him from 56.6 to 27.2 in 10 ticks (the drop). The model shows the same topple
  (docs/rear-up-trick.md, "The way down drops him").
- After this boot the move was replaced (docs/rear-up-trick.md, 2026-12-06; not played on Kilo): no sit-up on
  the haunches; the tail straight back throughout, put down under him before any weight goes onto it, and up
  onto the hind feet and the tail tip from there; down the way he went up, ending standing.

### The stand: simulation only (2026-12-06)

The first stand (after the haunches, the tail swung in under him) rolled him onto his back in every band of
the trick dynamics; the rigid model had him 1.2 mm inside the edge of what carried him there. The edge margin
is now reported by the one predictor (`engine/predict.h`, `Along::share_margin`) and kept at 3 mm or more by
the rear-up's planner. The one predictor (with the centre of mass's corners) against the trick dynamics:

| Move | Predictor | Least edge margin (mm) | Dynamics | Worst roll (deg) |
|---|---|---|---|---|
| posture stand->sit, sit->stand | plays | (one frame) | holds (8 bands) | 0.7 |
| posture stand->rest, sit->rest | plays | (one frame) | holds (8 bands) | 7.8 |
| posture rest->stand, rest->sit | plays | (one frame) | holds (8 bands) | 7.1 |
| paw wash | plays | 6.7 | holds (8 bands) | 4.8 |
| stretch | plays | 34.4 | holds (8 bands) | 0.9 |
| pee | plays | 10.2 | holds (8 bands) | 5.8 |
| the haunch rear-up (boots 22 to 27) | TIPS: a corner 20.9 deg off in "tall" (its designed 22 mm fall) | - | holds (its bands; boot 27 recorded: done) | - |
| the first stand | plays on the corners (8 deg) | 1.2 | FELL in every band | 180 |
| the stand now | plays (corners within 0.6 deg) | 8.4 | holds (all 20 bands) | 6.2 |
| the original's 22 tricks | 8 play, 11 TIP (corners, contacts or topples); 3 more would on the edge alone: dig 1.2, kick 2.2, sniff 0.0 | | 5 FELL (angry, handstand, hug, play_dead, scratch), every one a TIP | |

The predictor and the dynamics disagree only one way: it refuses moves the dynamics hold (boxing, cheers, come
here, high five, hands up, push up, and the three edge-only ones), never the other way round. The edge margin
is therefore reported, not a verdict, for the original's tricks (they play with warnings, the owner's choice).

## 2026-12-04, boot 25: three plays, all stopped by the watch; he sat back further than the model said

Build ccca4295, `KILO_REAR_UP=1` (the move of 2026-12-02 evening: tail -90, top +52). Three A1 presses,
standing each time, at 205, 210 and 215 s; battery 7510, 7333 and 7322 mV at the plays' starts (7264 at the
third's end). No video. Recordings (not in git): `~/kilo-logs/rec-card-b25.krec` (runs 5, 6 and 7; the
`run-b25-205s-trick-5.krec` .. `-215s-trick-7.krec` files hold them too, each with its neighbours); the
numbers the tests use are in `mind/tests/fixtures/rear_up_2026_12_04_b25.json`. The owner (his words): "The
rear up trick is looking really good. But the rear feet start too far back. Should be directly under the
knees." And, asked earlier: when he sits, his tail tip lies on his left.

### What the recordings show (measured)

Times from the start of the play on the body; the model's frames: crouch to 1.90 s, "tall" 1.90 to 2.50
(its move to 2.30), "up" from 2.50 (its move to 2.78). The servos follow about 0.12 s late.

| | play 1 | play 2 | play 3 | the model then |
|---|---|---|---|---|
| end of the crouch (1.85 s) | +17.6 | +17.6 | +17.6 | +18.0 |
| "tall": the nose first dips to (2.2 s) | +14.2 | +15.0 | +14.7 | (+14 on the rest finder's path) |
| ...then falls back onto his rear, fastest | 208 deg/s | 187 deg/s | 231 deg/s | |
| ...to (2.45 s), and sits at (2.48 s) | +43.8, +43.7 | +45.1, +44.6 | +43.4, +43.0 | +30.3 |
| the path watch (from "up", band 12) | stopped: "off the path in tall: nose up 42.8, the model 30.3" | the same, 44.2 | not fired (42.2 against 30.8 + 12) | |
| "up" (already sent: 3 ticks ahead) | to +48.8 | to +47.0 | rose at 128 deg/s: the rate guard (90) fired at +50.3 | +52.1 |
| then | sank to +41.5, rose to +60.4 and the board's own SIT took over | the same | **sat still at +59.6, roll -12.4, from 2.9 to 3.9 s**, then the way down | |

- The roll stayed within 3 degrees until the top in every play; the third's -12.4 at the top was steady,
  not a fall (the roll guard would have fired had the rate guard not fired first).
- The rock back in "tall" came at the same moment in all three (2.25 to 2.45 s), the end of "tall"'s move:
  the centre of mass passing behind the hind feet before his rear reached the floor, as the model said,
  but 13 degrees further back.
- No joint was cut in "tall"; JOINT_TRAVEL on the tail (joint 2, -2.5 to -4.75 degrees past its end) during
  the landings.

### What the model had wrong (the replay; simulation against measured)

The crouch matched within half a degree; "tall" and the top did not, both short by the same kind of
error. What was tried, each on the rest finder with boot 25's frames as played (TELEMETRY nose up, "tall" /
the top; recorded about +43 / +59.6):

| the model | "tall" | top | what carries him in "tall" |
|---|---|---|---|
| as it was (rear corners at the battery's underside, -24 mm) | +30.2 | +52.0 | all four feet and the rear corners |
| the rear corners 12 mm higher | +37.2 | +56.3 | hind feet, rear corners |
| **the rear corners 24 mm higher (0 mm, the shoulder axles' height)** | **+39.6** | **+59.8** | hind feet, the hind servos' housings |
| the same, the servos' housings 18 mm instead of 23 | +42.8 | +59.8 | hind feet, rear corners |
| the rear corners 8 mm further forward instead | +33.9 | +56.7 | |
| the hind servos' housings alone smaller | +30.2 | +52.0 | (no change) |

- **The tail** was off the floor (39 mm by the model then): it can only have held him up, not let him sit
  lower. **The hind feet** were where the frames put them (no joint cut in "tall"); moving the rear
  corners forward instead of up fits worse (the table).
- **The rear corners 24 mm higher** fit both: within 3 degrees in "tall" and 0.2 at the top, and they are
  the same 24 mm boot 22's replay needed (below, and its section). On the trick dynamics, the three plays
  from the crouch to the end of "up": nose up rms **7.2 degrees before, 4.3 now**; "tall" +30.4 before,
  +40.5 now (recorded +43.0 to +44.6). In the model since: [model.outline] `haunch_z_mm` = 0 (the haunches
  only; the belly's front corners stay at the battery's underside).
- **The 3 degrees left in "tall"**: the model then sits him on the housings of his hind shoulder servos (a
  ball of 23 mm about each axle, fitted to how he rolls on the floor); with 18 mm the fit is exact (+42.8).
  Not changed: it would move the rolling fits, and a sphere is a rough shape for a servo's housing.
  Inferred, not seen.
- **The tail's side**: the owner reports the tip on his left when he sits (SIT turns it to -60). That is
  [model.tail] `sign` -1, the side boot 22's roll needed. The model keeps +1 for now: at -1 the posture
  planner no longer finds REST to STAND (its test fails), which needs its own look. The rear-up keeps the
  tail off the floor, so it does not depend on the sign.
- **The third play's roll** (-12.4, steady at the top): not explained. The corrected model rests that pose
  level, and a tail tip on the floor on his left would roll him that way (boot 22), but at -90 the model
  has the tip clear. **[not known]**

### The replays of boots 21, 22 and 25 on the corrected model (simulation against measured)

- **Boot 25**: above (rest finder "tall" +39.6 and top +59.8 against +43 and +59.6; dynamics rms 4.3).
- **Boot 22** (two plays, the trick dynamics): before, he rocked back only to +30.2 (rms 6.0); now to
  **+38.8, as recorded (+38.8)**, rms 4.2; with the tail tip on his left he rolls right to -14.3 (recorded
  -22 after "up" opened his hind legs too), roll rms 5.1; with it on his right he does not roll.
- **Boots 20 and 21** (seven plays, the servo-load model from the paws folding to the stop): rms **2.7
  degrees now** (boot 20 3.1, boot 21 2.3) against 1.9 before (2.5 and 1.6); without the servo load 5.5. A
  little worse: their folded-leg sitting poses rest differently with the rear corners higher. The fitted
  `hold_over_s` stays 1.0 s.
- The original firmware's boxing, high five and hands up: with the rear corners higher the model now has
  them sit back onto them, and no hind servo past `hold_kgcm` for more than 0.03 s (before: 1.0 to 1.7 s,
  refused). Simulation only.

### The new start (docs/rear-up-trick.md; simulation only)

- **The crouch** is now searched like "tall": on all four feet, each hind foot within 5 mm (along the floor)
  of under its knee, the rear as low as that allows, the least load: hind shoulders -75, knees 0; the
  feet 2 mm behind the knees (boot 25's crouch: 50 mm behind, the shins nearly flat); +11 nose up; each
  hind shoulder 0.60 kg cm, each hind knee 0.02 (an upright shin turns no knee).
- **"tall"** from the crouch's rest: hind shoulders -75, knees -20 (the front feet still carrying a fifth
  of him); +37; the hind feet 35 mm in front of the knees, as he has sat back over them; the fall back
  onto his rear 22 mm (no "tall" from such a crouch is without one: 21 mm and more); at most 1.08 kg cm on
  a hind shoulder for 0.07 s.
- **"up"** to the top: hind shoulders -65, knees -10 (hips and knees 10 degrees each); +51.4, on his rear
  and hind feet, each hind shoulder 0.77, each hind knee 0.34 kg cm; checked to get there on his rear alone
  without a topple. The way down: no servo past `hold_kgcm` (boot 25's design: 0.28 s).
- **The rate guard**: 90 deg/s past the fastest rise the path plans (80 by the model: so 170).
  The roll guard (9 degrees), the pitch guard (top + 10) and a real fall stop it as before.
- **The tail**: -100 (was -90), its tip at least 31 mm off the floor along every move and stop.
- **A stop in "tall"** (the straight line to SIT) and the last move of the way down tip him forward
  onto his front feet: the model's largest topple there is 53 mm at some point of him (boot 25's stops
  came down from +54..60 to +27 at up to 257 deg/s and he took them). Not changed; worth watching.
- The battery: the peak load 1.08 kg cm needs about 7.49 V at rest (was 7.40 for 1.01).
- On the trick dynamics with the corrected model it runs to its planned end (paws up, look, bat, down to
  SIT) with no guard firing: the path inside its band, the nose under the pitch and rate guards, the roll
  inside 9, ending on all four feet. **Not yet run on Kilo.**

## 2026-12-02, boot 22: the new rear-up twice; the lift worked, he rolled right both times

Build d893a7e7, `KILO_REAR_UP=1` (the move of 2026-12-02 morning: tail aside at -60, top +48). Two A1
presses, standing each time; battery 7667 and 7698 mV at the start, 7514 the lowest. No video. Recordings
(not in git): `~/kilo-logs/run-b22-81s-trick-12.krec` and `run-b22-89s-trick-14.krec` (the second rear-up
is the second trick in that file), the log `kilo-card-b22.log`; the numbers the tests use are in
`mind/tests/fixtures/rear_up_2026_12_02_b22.json`.

### What the recordings show (measured)

Times from the start of the play; the model's frames: crouch to 1.66 s, "tall" 1.66 to 2.26 (its move to
2.06), "up" from 2.26. The servos follow about 0.12 s late. The two plays agree within a degree.

| | play 1 | play 2 | the model |
|---|---|---|---|
| end of the crouch (1.62 s) | +17.4 | +17.6 | +18.0 |
| "tall": the nose first dips to (1.95 s) | +14.1 | +14.3 | +13.9 (the rest finder's path) |
| ...then rises, fastest | 168 deg/s (2.11 s) | 180 deg/s (2.13 s) | |
| ...to (2.25 s) | +38.6 | +38.9 | +30.4 |
| roll until 2.1 s | -2.6 .. 0 | -3.0 .. 0 | +0.5 (level) |
| roll from 2.11 s | -8.5 at 2.23, -12.7 at 2.31 | -8.2 at 2.21, -13.6 at 2.30 | level |
| the roll guard (9 deg) fired | 2.31 s, -12.6 | 2.30 s, -13.6 | |
| then | +43.0 nose up and roll -22.0 at 2.6 s; level by 2.9; sat (+26.8, -1.9) | the same: +43.0, -21.6 | |

- The roll began exactly when the nose arrived at the end of its fast rise (2.11 to 2.19 s), at up to 63
  and 75 deg/s; the yaw rate swung +40 then -50 deg/s at the same moments (a twist one way, then the other).
- The guard fired in the last 60 ms of "tall". "up" had already been sent (the Pi sends each step's end
  pose 3 ticks ahead), so the body played "up" to its end before the way down: the nose dipped to +32 as
  the paws folded (2.37 to 2.46 s: the front feet were carrying him at +38), rose to +43 as the hind legs
  opened, and the roll went on to -22 (2.55 to 2.63 s). Then "down" and "sit": the board's balance
  correction reached 6.5 deg of roll and 10 of pitch, and he came back level and sat.
- The board cut both front legs to its speed limit (TELEMETRY.limited) during "up" and "down": they were
  asked for 85 deg in 10 ticks, 13 deg a tick at the middle of the eased move, against the body's 10.
- One `JOINT_TRAVEL joint 14 asked 0.25 deg past the high end` (the right hind knee, at the end of its
  servo's travel at +46) during the second landing: the board's correction on top of SIT's 45.
- The nose never sank back (boot 20 and 21's failure).

### Why he rolled (inferred; nothing saw it)

- **The fall back in "tall"** (the model, confirmed by the recording's shape): in the move to "tall" the
  centre of mass passes behind the hind feet before the haunches reach the floor (the rest finder: the
  margin falls to 1 mm at 93 % of the move, then a 9 degree topple); so the last part of "tall" is a fall
  onto the rear. On Kilo it came at 170 to 180 deg/s and stopped 8 degrees further back than the model's
  haunches allow, which means the rear went about 15 mm lower than the model has it.
- **What stopped him there**: at +38 the tail's tip (servo -60, swung to one side) reaches the floor. Played
  on the trick dynamics (`python -m kilo.measure.hold`), the body model rocks him back only to +30 and never
  rolls him; with the frame's rear corners 24 mm higher than [model.outline] has them he rocks back to
  +38.6 as recorded, and then:

  | the model, boot 22's frames as played | nose up rms | roll rms | least roll | nose up at the end of tall |
  |---|---|---|---|---|
  | the body model | 6.1 deg | 9.4 deg | +0.4 | +30.2 |
  | rear corners 24 mm higher, the tail tip on his **left** at -60 | 4.1 | 5.1 | -13.8 | +38.6 |
  | the same with the tail tip on his right | 11.2 | 9.4 | +0.3: level (with the corners 20 mm higher: rolls **left**, to +11) | |
  | recorded | | | -22.0, -21.6 | +38.8 |

  The tip on his left props up his left side behind; he rolls right onto the right haunch. None of the
  other candidates rolls him: the centre of mass 3 mm to either side, the fitted twist (`leg_dz_mm`, 0.17 mm:
  a fifth of a degree), the legs' give: under a degree each. No joint was cut short in "tall" (every joint
  inside what its servo reaches on both sides; `limited` was 0 until "up").
- **How sure**: the direction and the timing fit, the size half (-13.8 against -22: the recorded -22 came
  after "up" opened his hind legs too, which the replay includes). It rests on two numbers nobody has
  measured: which side -60 swings the tail to ([model.tail] `sign`, "NOT KNOWN"), and how low the frame's
  rear corners are (an estimate). So they stay out of the body model. **One look settles the first**: in
  SIT the tail is at -60; is its tip to his left or his right (seen from behind)? Left supports this.

### The servos (the model against what happened)

He never held the top: "up" lasted to 2.46 s and the way down followed at once. By the model the hind
shoulders were past `hold_kgcm` (0.9 kg cm) only in the fall onto the rear and in "up" and "down", about
1.0 to 1.06 kg cm for 0.4 s in all; nothing gave (the nose held +38 to +39 for 0.15 s on the rear, then did
what the commands did). That agrees with `hold_over_s` (1.0 s), but says nothing new about `hold_kgcm` 0.9:
the long hold at 0.86 kg cm the design relies on has still not been tried.

### What changed (docs/rear-up-trick.md; simulation only)

- The tail goes far aside (-90) from the crouch on, its tip at least 25 mm off the floor at every sample of
  every move and stop (the model: 39 mm at the least). On the trick dynamics, with the tail on either side
  and the rear corners 24 mm higher, the new move stays level (roll within 1 deg) and ends sitting.
- Every eased move is long enough for the body's speed limit at its fastest moment: "up" and "down" take
  14 ticks (0.28 s) instead of 10, as the body played them anyway.
- The top: 52 TELEMETRY nose up by default (the servos would hold 58 without the tail in the way; kept lower
  because Kilo rocked back further than the model). The checks still pass: at most 1.05 kg cm, 0.19 s past
  0.9 up and 0.30 s down. On the dynamics with the lower rear he reaches +57, inside the path watch and
  under the pitch guard (+62).
- The path watch's band from "up" on: 12 degrees instead of 10. He came out of "tall" 8 degrees ahead of
  the path (the dynamics with the lower rear: 10.4), which is the fall back onto his rear, not a fault; the
  failure the band is for (the hind legs giving way) sinks 20 degrees below it.
- The roll guard stays 9 degrees: the model predicts him level, so "9 degrees off the model" is the same
  thing, and it caught both rolls with room to spare.
- Not changed (it is the trick player's, shared): a stop in the last 60 ms before a step still plays that
  step before the way down (above).

## 2026-12-02, boot 21: the continuous rear-up four times; the hind legs gave way every time

Build c2b9066, `KILO_REAR_UP=1` (the continuous design of 2026-12-01). Battery 7.94 V at the first
start, 7.73 V the lowest during a play. Recordings (not in git): `~/kilo-logs/run-b21-47s-trick-2.krec`,
`-79s-trick-4`, `-182s-trick-11`, `-217s-trick-15`, the log `kilo-card-b21.log`; the numbers the tests
use are in `mind/tests/fixtures/rear_up_2026_12_02_b21.json`. Videos: one play from his left side
(IMG_1691), one from behind (IMG_1692).

### What the recordings show (measured)

| | play 1 | play 2 | play 3 | play 4 | the model then |
|---|---|---|---|---|---|
| "back", 1.0 s | +15.0 | +15.0 | +15.1 | +16.9 | +2.1 to +3.2 (the model's path was late here) |
| "paws", end | +10.8 | +11.7 | +10.9 | +11.5 | +11.1 |
| rise1's highest | +15.6 | +15.6 | +14.2 | +15.2 | +16.8 at its end |
| rise2 | rolled to +12.8 (roll guard) | fell to +11.8 | fell to +10.8 | fell to +11.5 | +25.7 at its end |
| stopped, s into the play | 3.00 | 3.18 | 3.10 | 3.12 | |

In every play the nose started falling 0.1 to 0.2 s after rise2 began to move (2.78 to 2.85 s), at 15
to 27 degrees a second, and stopped at 11 to 12: where he had sat on his folded legs. The board cut no
command (TELEMETRY's `limited` was 0 throughout), and the battery stayed above 7.7 V.

### What the video shows (side view, read off the frames)

The video runs about 0.9 s ahead of the play's clock (matched on the rock back and the left paw lifting).

- **"back" and "paws"** (video 1.6 to 2.6 s): he sits low, the hind upper legs nearly level and pointing
  forward from the hips, the hind feet about 80 mm in front of the hips, the rear of the frame a few mm
  off the floor; **the front knees are on the floor** (the model has them 16 to 19 mm up); the tail lies
  flat on the floor to its tip.
- **rise1** (to video 3.45 s): the whole body rises a few mm and the front knees lift about 8 mm.
- **rise2** (video 3.55 to 3.9 s): the hips go **down** about 4 mm and the front about 12 mm, the
  front knees land on the floor again; the hind feet do not move; the tail tip stays on the floor and
  slides back about 6 mm. The hind upper legs turn further forward relative to the body (by roughly 5 to
  10 degrees) while they were told to turn back by 21: the hind shoulders were pushed back against their
  command. (Measured on the frames to a few pixels, about 2 mm; the angles to a few degrees.)

### Why he stopped rising

- **The hind shoulder servos gave way** (video + recording): the body turned nose down about the tail
  tip with the hind feet fixed and the hips sinking, which only the hind legs folding can do. A tip
  forward over the hind feet would have lifted the tail tip (it stayed down); the battery and the
  board's limits rule out a supply sag or a cut command.
- **Why they gave way** (the model, reasoning): with nothing in front of the hips on the floor, each hind
  shoulder holds his weight times how far the centre of mass is in front of the hips. In "back" and
  "paws" the hind feet were 80 to 90 mm ahead of the hips, the worst place to lift from: 1.3 to 1.4 kg
  cm by the model (the front knees on the floor shared some of it, which is why those poses held); in
  rise1 and rise2, with the front off the floor, 1.30, and they gave way. The owner's diagnosis from the
  video says the same: the legs pushed out in front, asked to lift the whole weight from the hips.
- **Boot 20 was the same** (recording): the hind shoulders at 1.27 by the model, the nose sank 0.9 s
  after the move onto the tripod began.

### The model with the servo load, against the recordings

The body model now has the load on each servo (`kernel/mind/engine/rest.h` `leg_load`) and two numbers
for what a servo holds ([model.servo]): `hold_kgcm` 0.9 (an estimate between what held and what did
not) and `hold_over_s`, how long a servo holds more before it gives way, fitted here to the seven plays:
**1.0 s** from the start of the move that loaded it (`python -m kilo.measure.hold`). The nose up
predicted from the paws folding to the guard's stop, rms against TELEMETRY:

| | boot 20 (3 plays) | boot 21 (4 plays) | all |
|---|---|---|---|
| the model without the servo load | 7.0 deg | 3.6 deg | 5.4 deg |
| with it (hold 0.9 kg cm for 1.0 s) | 2.2 | 1.6 | 1.9 |

Not explained: the front knees on the floor in "back" and "paws" where the model has them 16 to 19 mm
up (the scoring counts the front within 20 mm of the floor as carrying, for that reason); and the
overshoot to +15 at 1.0 s in "back", where the model's path is about 0.2 s late.

### The new rear-up (simulation only)

docs/rear-up-trick.md: crouch, push up on straight front legs onto the haunches ("tall", +30), then in
0.2 s fold the paws and sit up on the haunches, hind feet and tail (+48 TELEMETRY by the model, the paws
112 mm up), held; down through "tall" to SIT. The servo loads, both followed the same way by the model:

| | the most any servo carries | time past 0.9 kg cm |
|---|---|---|
| boot 21's move, from standing to its top | 1.42 kg cm (hind shoulders, in "back") | 5.1 s |
| the new move | 1.06 kg cm (hind shoulders, rocking onto the haunches in "tall") | 0.17 s up, 0.28 s down |
| the new move, held at the top | 0.86 | none |

On the trick dynamics (`kilo.tricks.dynamics`, 21 corners of what the recordings allow): no fall, at
the top on the haunches and the hind feet at +41 to +47 (the model +48), the roll at most 4.7 degrees,
the hind servos at most 0.93 to 1.29 kg cm (the dynamics' own measure). The dynamics and the rest
finder disagree on the way down from "tall" to SIT (the rest finder rocks him briefly back onto his
haunches; the dynamics keep him on all four feet); both end sitting.

## 2026-12-01: why he sank on boot 20, the model against it, and the continuous rear-up (simulated)

The rear-up is now one continuous move made by the engine (docs/rear-up-trick.md). Before designing it I
replayed boot 20's stage 1 through the model and worked out the sink. Recordings: plays 1 and 3
(`run-b20-219s-trick-13.krec`, `run-b20-248s-trick-15.krec`; play 2's recording has no play mark to time
it by), kept as numbers in `mind/tests/fixtures/rear_up_2026_12_01_b20.json`; checked in
`mind/tests/test_engine_rear.py`.

### The sink: the hind legs folded back (inferred from the recording and the geometry)

Recorded: nothing was commanded between the start of the "up" hold (3.0 s) and the guard's stop (4.9 s);
the nose sank at a steady 15-21 deg/s from 3.45 s and stopped at +12.1, the pitch he had sat at on his
folded hind legs before "up" (+10.8 to +11.0), the same each play. Each candidate against that:

- **The tail giving way** (turning aside under the floor's push): the tip would rise toward the body, the
  rear would come down, and the nose would go **up**, not down. Ruled out. (At servo 0 the push goes
  through the tail servo's shaft: [model.tail].)
- **The front paws coming down**: they were held tucked, 76 mm above the floor by the model at "up". A
  forward tip about the hind feet (the centre of mass ahead of them) is an inverted pendulum: it speeds up,
  it does not sink at a steady rate, and in the trick dynamics with the centre of mass 22 mm or more
  further forward it ends nose **down** at -27 on the front knees, not at +12. Ruled out.
- **The hind feet sliding**: with the feet and the tail tip on the floor and the joints held, the body
  cannot change its pitch by sliding (the two contacts are a fixed distance apart on one rigid body).
  Ruled out.
- **The hind legs folding**: with the tail tip on the floor, the hips coming down turns the body nose
  down about the tail tip; folded back to the sitting pose, the pitch is the sitting pitch, +12. A servo
  forced backward slowly turns at a steady rate. **This fits everything.** Why they let go is not known:
  by the model they carried less on the tripod (each hind shoulder 1.27 kg cm) than sitting back with the
  paws up (1.43), which they held; what was different is that they had been working that hard for about
  2.5 s. A servo's own overload protection letting go after a time is a guess; nothing measured it.

### The model against the recording (simulation against measured)

| | recorded (plays 1, 3) | the engine's tripod with the legs' give | the trick dynamics |
|---|---|---|---|
| sitting back, paws up (2.44 s) | +10.9, +10.8 | +11.1 (the rest finder: tail tip and rear corners both within a degree of the floor) | +5.8 |
| on the tripod (3.2 s) | +20.6, +20.3 | +22.9 | +22.6 |
| after the sink (4.5 s) | +12.2, +12.1 | (not modelled) | +22.6 |
| roll on the tripod (3.3 s) | +3.6, +1.6 | level (+0.5) | +0.5; the left hind leg 1.5x / right 0.5x soft: +13.9 |

So the engine's own tripod model predicts the sitting-back pitch within a degree and the tripod within
2.6, better than the trick dynamics at the first; nothing predicts the sink. The soft-left-leg values are
rejected by the roll (as the section below says).

### The continuous rear-up on the model (simulation only)

Made by `engine-judge --trick rear`: the top at 48.0 degrees body pitch (TELEMETRY +43.6 predicted with
the legs' give, +43.1 in the trick dynamics), the front paws 148 mm and the muzzle 193 mm above the floor,
the centre of mass 12 mm behind the hind feet and 110 mm ahead of the tail tip, the tail carrying 35 g;
each hind shoulder 0.97 kg cm at the top (1.30 at the first rise pose, 1.43 sitting back, the most). The
top is set by the legs' reach (the hind knees at least 25 degrees bent); higher pitches are refused for
that (`engine-judge --trick rear --explain`). The thinnest margin on the tripod is 11.8 mm, at the second
rise pose (the side of the triangle, the rest finder).

In the trick dynamics (the servos' lag, the legs' give, friction, the tail tip as a contact), fitted case
and every corner of what the recordings allow (21 cases): no fall; the roll at most 7.0 degrees (the
centre of mass 3 mm right with softer legs), under the 9-degree guard; at the top on exactly the hind
feet and the tail tip. The path the model predicts against the dynamics: within 10 degrees everywhere it
is watched (so the path watch would not stop him), the largest gaps 3.1 to 7.3 degrees by case, all of
them where he sits back with the paws up: the dynamics put him 5 degrees lower there than the prediction
(the recording agrees with the prediction, not with the dynamics). The top in the dynamics: +41.8 to +44.4
over the cases (predicted +43.6), the tail carrying 16 to 55 g. The final sit is not watched (it is quicker
than the watch's lag; in the dynamics it ran 8 degrees ahead of the prediction). A stop on the tripod lands the planned way
and he ends sitting (from rise2, the top, the bat, down2); a stop before it sits him straight down.

## 2026-12-01, boot 20: stage 1 three times, no tip, but he does not stay up

Build c664a0b, `KILO_REAR_UP=1` (A1 plays stage 1, both hind legs told
the same since boot 17, the push watch on). Battery 7837 mV at the first
start, 7671 lowest. Recordings (not in git): `~/kilo-logs/run-b20-219s-trick-13.krec`,
`run-b20-229s-trick-14.krec`, `run-b20-248s-trick-15.krec`, the log
`kilo-card-b20.log`. Play 1 started standing, plays 2 and 3 sitting
(where the one before left him).

What you said: "Didn't tip."

### What the recordings show (measured)

TELEMETRY's roll is + when the left side is down; nose up is +. Times
from the start of the play. The three plays agree within 0.3 degrees of
nose up; the roll is given for all three.

| | plays 1 / 2 / 3 | the model |
|---|---|---|
| "back", end of its hold (1.5 s) | nose +9.7 / +9.8 / +9.8; roll **+2.9 / +2.9 / +1.9** | +6.7; level (boot 17: +3.3 and +4.2) |
| "paws", end of its hold (2.4 s) | +10.9 / +11.0 / +10.8; roll +1.4 / +1.4 / +1.6 | +5.8 |
| "up": the top | **+20.9 / +20.9 / +20.6** at 3.04-3.10 s; roll there +3.1 / +1.1 / +1.6 | +22.6 from about 3.0 s; roll about +0.3 |
| the largest roll in "up" | +4.2 / +2.7 / +2.3; while he rose the roll moved at most 6 deg/s, as he sank it wobbled briefly at 13-32 deg/s (to -1.8 at the least) | |
| then | from about 3.45 s the nose **sinks** at 15-21 deg/s, to +11.1..+11.9 by 4.0 s, and stays at +12.1 | stays +22.6 |
| stopped | by the "up" guard at 4.92-4.94 s: `nose up 11.8 deg outside 19.5..27.0` | |
| after | sat (nose up +25.6 to +25.8) | |

So stage 1 now rises straight: the roll stayed within 4.2 degrees, and
the push watch (3.5 degrees of roll more than he brought into "up") never
fired. It rose to within 2 degrees of the model's top, but held it only
about 0.4 s and then pitched forward 9 degrees, the same in all three
plays, with the roll coming back toward level as he sank. Where he
stopped, +12.1, is the same to 0.1 degree each time: something he came
to rest on, not a slow giving. What it is the IMU cannot say.
**[inferred]** the front paws coming down to the floor, or the hind legs
sagging under the load of the long hold; a phone video from the side of
one play would show which.

### The left hind leg: softer? (docs/model-fit-results.md)

- The model with the left hind leg 1.5 times as soft and the right 0.5
  (`servo_give` on joints 11 and 15, 10 and 14) said this symmetric stage
  1 **would still tip him left**, stopped by the push watch or the 8
  degree limit. **It did not**: on the tripod the roll was +1.1 to +3.1,
  steady. That rejects those values; they stay out of the model.
- A small left-down lean is still there: +1 to +3 degrees at the top of
  "up" (the model: +0.3), and +1.9 to +2.9 at "back", where both front
  feet carry him (boot 17: +3.3 to +4.2). On the tripod a millimetre of
  leg is worth about a degree, so a left side 1-3 mm lower under load, or
  the centre of mass that far left when he sits back, fits it; the data
  cannot tell which. It does not grow, so it is not what tipped him on
  boot 17 (that was mostly the commanded lean, now gone).

### What is next (a decision, not made)

The top of stage 1 is not held: the guard stops every play at the end of
"up". Before stage 2 means anything, why he sinks forward after 0.4 s
has to be known (the video), and the "up" pose or its hold changed.

## 2026-11-22, boot 17: stage 1 twice, tipped left both times

Build 7e92703c, `KILO_REAR_UP=1` (A1 plays stage 1). Battery 7659 mV at the
first start, 7476 mV lowest. Recordings (not in git):
`~/kilo-logs/run-b17-146s-trick-2.krec`, `run-b17-157s-trick-3.krec`, the
boot's log `kilo-card-b17.log`.

What you said: "Both times it looked good but the left leg didn't keep up
with the right and he tipped left."

### What the recordings show (measured)

The two plays are the same to within a degree. TELEMETRY's roll is +
when the left side is down; nose up is +. Times from the start of the play.

| | play 1 | play 2 | the model (as built) |
|---|---|---|---|
| standing before (pitch, roll) | -2.4, +0.1 | -2.1, -0.4 | -1.9, +2.0 |
| "back", end of its hold (1.5 s) | +10.4, **+4.2** | +10.2, **+3.3** | +7.1, +1.8 |
| "paws", end of its hold (2.4 s) | +11.4, +2.2 | +11.2, +1.5 | +6.4, +1.8 |
| "up" starts (2.46 s) | nothing moves until 2.70 s | the same | the pitch rises from 2.50 s |
| the roll starts growing | 2.70 s, before the pitch (2.78) | 2.72 s, pitch 2.80 | (no roll) |
| roll at 2.90 / 3.00 s | +6.1 / +8.6 | +5.3 / +8.1 | +1.4 / +1.6 |
| stopped by the roll limit | 3.06 s at **+11.3**, growing 36 deg/s | 3.04 s at **+9.9**, 35 deg/s | |
| nose up when stopped | +19.2 (the model: +23.3) | +18.9 | |
| after the stop | rolled on to +30 at 3.6 s (on his left side), then sat: roll +3.9 at 5 s | the same, +30.6, then +3.9 | |

The roll grew smoothly, 20 to 40 degrees a second, from the first moment
the hind legs pushed: a tip over the left side, not a slip (no jump in the
pitch or the roll), and it did not slow down by itself.

### Why: the trick told the left hind leg to stay shorter

**The commanded legs were not symmetric.** In "up" the left hind leg was
sent to shoulder -56 / knee -48, the right to -52 / -52: by design, the left
leg 2.5 mm shorter than the right (`RIGHT_DROP`, docs/rear-up-trick.md
section 7). The design leaned him left on purpose, against a centre of mass
that the fit of 2026-11-21 put 5 mm right of the middle. Seen from behind,
a left leg told to stay shorter is exactly "the left leg didn't keep up
with the right". Every other frame was symmetric, and the body applies each
servo's own calibration, so left and right reach the same angles. Before
"up" the commands were the same on both sides.

**The centre of mass is not 5 mm right.** The self-measurement of
2026-11-22 (docs/self-measurement-results.md) found it -0.7 +- 0.6 mm,
i.e. in the middle, and the sensor's own roll offset 0.29 degrees, not the
2 degrees the trick's model assumed. In the trick's model with those two
measured numbers (simulated):

| the model, at the moment of the stop (3.06 s) | roll |
|---|---|
| as built (the left leg 2.5 mm shorter) | +4.3, settling at +4.6 |
| both hind legs alike | +0.3 |
| as built, and something more on the left side, worth the centre of mass 5 to 6 mm left | +8.8 to +10.3, still growing |

So the lean the trick asked for explains about 40 % of the roll by itself
(alone it would have held him at +4.6 on the tripod, a degree and a half from the "up" guard's 6). On
the tripod a millimetre of leg or of centre of mass is worth about one
degree of roll, and the legs' give makes it grow: a lean of a few degrees
turns into a tip.

**And the robot has a left side that sits lower under load.** At "back",
where both hind legs were told the same, he already rolled +3.3 to +4.2
(the model: level), and it came back to +1.5..+2.2 when the paws came up.
The fit of 2026-11-21 saw the same "+2 in every trick pose" and took it for
the sensor; the sensor is now measured at 0.3, so it is the body. What it
is, the data cannot say. It looks the same as any of: the left hind servo
giving more under load (a weaker servo, or its horn slipping on the spline),
the left hind leg a few degrees off in its calibration only where it is
bent far, the right hind shoulder falling a few degrees short of -76 (a
partial version of the 2026-11-17 clamp: the model says a reach of about
-72 gives +4 at "back"; the full clamp of 2026-11-17 would have rolled him
29, so the re-seat is confirmed), or the centre of mass a few mm left only
when he sits back. Standing, none of it shows: the self-measurement found
no twist (0.00 +- 0.08 mm) and level poses within 0.3 degrees.

- (a) a weak or slow left hind servo: possible; nothing per servo has ever
  been measured (the lag of about 120 ms is the whole robot's). The
  self-measurement's tips do lean 1.2 to 2.1 degrees at once when the left
  front or the right back foot is lifted (the right-front-to-left-back
  diagonal holds him less firmly), which a soft left hind leg would do, but
  so would the centre of mass near that diagonal.
- (b) calibration: not the gross clamp (ruled out above); a few degrees on
  one hind joint remains possible.
- (c) the design: yes, certainly a cause: it commanded the lean, and the
  tripod is that sensitive.
- (d) the floor or a foot slipping: no sign of it (smooth growth, no jumps).
- The servos' lag: the pitch began to rise 0.25 s after the model's,
  on both sides alike; this does not separate left from right.

**The left front leg, too.** The walk's study of the same day (agent
"walk2", its left drift) finds him dropping onto his left front corner
about 3 degrees against 1.6 to 1.9 on the right, in every recorded gait.
The rear-up agrees where the front legs carry him: the +3.3 to +4.2 at
"back" (both front feet down) fell to +1.5..+2.2 exactly while "paw_l"
lifted the LEFT paw (1.74 to 1.86 s, the roll rate -15 deg/s), i.e. once
the left front leg no longer carried anything. So that part of the lean
is most likely the left front leg giving (or set a little short). It
cannot explain the tip itself: in "up" both paws are in the air, and there
the commanded lean and, perhaps, the left hind leg are what is left. Both
legs have their place in the model (`servo_give` and `servo_lag_d_ms` at
joint ids 8 and 12, left front shoulder and knee; 11 and 15, left hind)
for when they are measured.

**One look settles (a) against (b)**: a slow-motion phone video from
directly behind, at the height of his hips, of one play of the new stage 1
(it is symmetric now, below). If the left hip rises later or less than the
right while both are told the same, it is the left hind leg (a); then put
him in the calibration pose (C5) and look at both hind legs from behind: if
they are not mirror images, it is calibration (b), else the servo itself.

### What changed

- Both hind legs alike on the tripod (`RIGHT_DROP` deleted); the trick is
  now judged with the centre of mass in the middle, the body model's and the
  self-measurement's (`kilo.tricks.rear_up.MODEL`). The "tricks" view in
  `protocol/spec.toml` keeps its 5 mm right for now: the intent layer's
  stand-to-rest moves and the righting experiment are checked on it, and on
  0 the REST moves would stop shipping (their margin in that view drops to
  2.6 mm); whoever owns those re-checks them, then the view's number goes.
- **The push watch** (`Guard.push_roll`, 3.5 degrees on "up"): while the
  hind legs push him onto the tripod, the Pi watches how far the roll moves
  from what he brought into the move; past 3.5 degrees on two readings in a
  row it stops the trick at once, instead of waiting for 8 degrees. On
  today's two plays it would have stopped him at 2.94 and 2.96 s, at +6.9,
  growing at about 20 degrees a second, instead of +11 at 36. The log says
  `trick rear_up: guard up: roll +X deg, +Y while it moved (limit 3.5):
  stopping`.
- The trick's check no longer plays the "right hind shoulder not re-seated"
  case: today's plays rule it out.
- The body model has a place for each servo's own lag, time constant and
  give (docs/movement-engine.md, "Each servo"); all are the robot's until
  measured.

All of this is simulated, not tried on Kilo.

### Also in the log: "B1 is refused" at boot was a false alarm

At 5.3 s the log said `righting: the body's fall reflex did not take
FALL_RC 0 (an older body?): B1 is refused`, and 53 ms later `will not play
rc (FALL_RC 0): B1 rights him`. The Pi had asked the body for FALL_RC 0
right after its HELLO, then its main loop waited 1.5 s for the SD card and
1.7 s for the USB scan; the request ran out of time unanswered, and the Pi
read "no answer" as "refused". It then asked again at once, and the body
said yes. Fixed: only the body's own refusal is reported as one (and then
the Pi stops asking until the body's next HELLO); no answer just asks again
quietly.

## 2026-11-21, tries 1-3: the second design, stopped by its own checks every time

Build: mind and body f3020d5e, `KILO_REAR_UP=3` (A2 played `rear_up_3`, which
goes to stage 1 first). Battery 7988 mV at the start of try 1. Wood floor.
Recordings: `~/kilo-logs/2026-11-21-f3020d5e/run-20261121-071301-trick-1.krec`,
`run-20261121-071325-trick-2.krec`, `run-20261121-071335-trick-3.krec`, the
session `rec-20261121-071923.krec`, and the earlier tries of 2026-11-19/20
in the same folder (`run-b8-*`, `run-b9-*`). Your video of try 1 or 3, 10
frames a second. The numbers the tests use are in
`mind/tests/fixtures/rear_up_2026_11_21.json`.

| Try | Started from | How it ended | Where |
|---|---|---|---|
| 1 | standing | stopped by the check at "gather": nose up 22.9, the window was 1.8 to 6.8 | 7.8 s in |
| 2 | standing | stopped: roll -12.3 past the 8 degree limit, while the right hind foot was in the air ("lift_r") | 5.4 s in |
| 3 | sitting (where try 2 left him) | stopped by the check at "gather": nose up 22.5 | 7.8 s in |

Nothing fell; each time he sat down. (`kilo log run` names the last key
pressed before the stop as what stopped it: that was an A2 repeat the
remote ignored; the stop was the check's.)

**What the video shows** (tries 1 or 3): the hind feet stepped forward one at
a time as designed (frames 1-70); then, at "gather", he rocked back onto his
tail with the tail tip planted on the floor (frames 70-80), one or two
keyframes before the design meant him to be on it; then the stop and the
sit (86-100).

**The timing check**: the recording's clock and the video agree to 0.1 s
over 7 s, so the model's timing is right. He was slow because the design
was slow (12.5 s to the first hold), not because the servos lagged.

**Why** (`kilo.tricks.dynamics`, fitted to these plays and to those of
2026-11-19/20): Kilo's leg servos give under load, about 4 degrees per kg
cm. The second design's checks used a model with rigid legs. At "gather" the
weight moves onto the hind legs; they give, which tips him nose up, which
moves the weight further back onto them, which makes them give more: he
rocks back onto the tail by himself, 0.55-0.59 s into the 0.6 s move, every
time (4 of 4 plays that got there). The rigid model had him 15 mm away from
that. The fit also puts his centre of mass about 5.5 mm further back and 5
mm further to the right than the planner's model: that is why try 2 (and 2
of the 4 tries before) went over the diagonal at "lift_r", where the other 4
did not; the centre of mass sits on that line, a coin flip.

**What changed**: the third design (docs/rear-up-trick.md): no stepping, a
deliberate rock back onto the rear, 2.5 s to the tripod instead of 12.5,
checked in the compliant model.

## 2026-11-17, runs 1 and 2: the first design fell twice the same way

Build: mind fdc41a79, body de6d2d7f, `KILO_REAR_UP=1` (stage 1, the first
design). Battery 7.92 V and 7.90 V at the start, lowest 7.83 V. Wood floor.
Recordings: `~/kilo-logs/run-20261117-214013-trick-1.krec`,
`run-20261117-214037-trick-2.krec`, the session
`rec-20261117-214454.krec` (STAND and SIT measured there too), and your
video of one run (IMG_1624, side view, nose to the left). A copy of the
numbers the tests use is `mind/tests/fixtures/rear_up_2026_11_17.json`.

What you said: "It tried the trick. I saw it. Just couldn't get up. Tipped
over." Earlier, unrecorded tries: "He leaned back. Then tipped to the left.
Sort of tipped slowly. Was tipped up with paws in the air."

### What the recordings show (measured)

Nose-up pitch from TELEMETRY at the end of each keyframe, both runs, against
what the first design predicted and what the corrected model says now.
STAND reads -1.9 on the IMU (as on the walks); the model's numbers below
include that offset.

| | Run 1 | Run 2 | First design predicted | Corrected model (simulated) |
|---|---|---|---|---|
| STAND (session) | -1.9 | | 0 | -1.9 |
| SIT (session, roll +2.1) | 26.9 | | 28.4 | 23.9 or 26.4 (a near tie: see below) |
| tuck (0.76 s) | 5.5 | 5.7 | 8.0 | 5.2 |
| sink (1.40 s) | 16.4 | 16.6 | 24.0 | 15.2 |
| lowest during step (2.40 s) | 7.7 | 7.9 | 24.0 | 3.3 |
| roll during sink and step | 0.4 rising to 3.0 | the same | 0 | 0 |

Then, at the end of the step (2.56-2.80 s), the pitch jumped from 8 to 27
degrees and the roll from 3 to 13 degrees within 0.25 s: the left rear
dropped. Kilo kept rolling to his left, through 180 degrees in 0.6 s, and
the body reported FELL 3.4 s after the start. Run 2 was the same within half
a degree.

### What the video shows (read off the frames)

Video time is about 1.0 s ahead of the recording's time since the play
started (matched on the pitch jump and the roll). Angles read relative to
the line through the near shoulder axles, which removes most of the
camera's tilt (that line reads 3-4 degrees more nose up than the IMU in
every frame, STAND included). Lengths at about 3.2 pixels per mm, within
about 15 %.

- **0.9 s, STAND**: the legs where the joint angles put them (front upper
  leg 30 degrees back, hind upper leg forward).
- **2.45 s, end of the sink**: the near (left) legs exactly as commanded:
  hind upper leg 80 degrees forward of straight down (asked: 80), hind lower
  leg 32 degrees back (model: 33), front upper leg 52 back (asked: 50),
  front lower leg 10 forward (model: 9). So the left side's angles and the
  model's leg geometry are right. But the **left hind foot is 10-12 mm off
  the floor**, and the **right hind foot (far side) is on the floor about
  20 mm behind the left one**. The **tail tip is about 11 mm above the
  floor** (plus or minus 6).
- **2.9 s and 3.4 s, the step**: the left hind foot swings forward in the
  air; the right hind foot stays planted, by 3.4 s about 45 mm behind the
  left one. The tail tip rises to about 18 and then 26 mm: the rear is going
  up (the falling pitch in the recording).
- **3.7-4.05 s**: the rear drops, the body pitches up to about 30 degrees,
  the tail tip lands, and Kilo rolls toward the camera (his left), onto his
  back by about 4.5 s.

### Root cause

**The right hind shoulder servo cannot go past -57 degrees.** The body turns
each joint angle into a servo pulse and clamps the pulse to 500..2500
microseconds (body/src/core/joints.cpp, as the legacy firmware did). With
Kilo's calibration (the EEPROM dump of 2026-10-10: offset -16 degrees on
joint 10) the right hind shoulder's pulse reaches 2500 at -57.3 degrees. The
left one reaches the -80 limit. The first design asked -80 in the sink and
-77 in the step, so the right hind leg stayed 20-23 degrees short of the
left: its foot 20 mm further back and, at that pitch, about 9 mm lower.

What followed, step by step:

1. Sink: Kilo stood on three feet, both front feet and the right hind, with
   the left hind foot in the air and the rear held higher than designed.
   The pitch stayed at 16 degrees instead of 24, so the tail never reached
   the floor.
2. Step: the design lifted both hind feet, assuming the tail carried the
   rear. The right hind foot was carrying it. As that leg unfolded toward
   the step pose, its foot pushed the rear up (the pitch fell to 8 degrees)
   while the centre of mass came to a few mm from the line between the left
   front foot and the right hind foot.
3. End of the step: Kilo went over that line, the left rear corner, where
   nothing stood: nose up and rolling left at the same time, landing on
   the tail with momentum, and on over.

Two weaknesses of the first design made it fatal: the side-view model took
the left and right legs as one and the joint angles as reached, so it could
not see this; and the design lifted both hind feet relying on a tail it
had never confirmed was on the floor.

The same clamp explains your P1 finding B4 (the left front knee does not
retract as far as the right at REST): REST asks -45 degrees, the left front
knee's pulse ends at -32.

**Evidence**: the clamp is arithmetic on the firmware and the EEPROM dump
(the test `test_the_pulse_clamp_stops_the_right_hind_shoulder_at_57_deg`).
The 3-D model with the clamp reproduces the tuck within 0.5 degrees, the
sink within 1.4, the three-foot stance with the left hind foot up and the
tail off the floor (the video), the falling pitch during the step, and puts
the end of the step a few mm from tipping over exactly the edge Kilo went
over. Without the clamp, both the old model and the new one predict 22-24
degrees at the sink, which the trials contradict
(`test_the_side_view_model_could_not_explain_the_falls`).

**What would prove it wrong**: in SIT or in a pose with the hind shoulders
at -80, the right hind upper leg pointing as far forward as the left one
(it should be 20-23 degrees less); or `kilo cal show` giving joint 10 an
offset other than -16 (then the dump is stale and the arithmetic changes).
One look settles it: stand Kilo in SIT and compare the two hind upper legs
from above.

### What the model still does not explain

- During the step the model's pitch falls by 12 degrees, the measured by 9,
  and the model's tail tip rises about twice as high as the video shows.
  The real right hind leg gives a little under the whole rear's weight, or
  its foot slides; the model is rigid and the feet do not slide.
- SIT on three feet is a near tie in the rigid model (23.9 degrees on one
  diagonal, 26.4 rolled 5 degrees on the other); Kilo sits at 26.9 rolled 2,
  sharing the load over four feet.
- Which way the near-tie stances fall depends on a centre of mass about 2 mm
  right of centre (fitted to the tuck and SIT rolls; never measured).

### What changed

- `kilo.tricks.stance`: the 3-D model, with the pulse clamp.
- The second design of the trick (docs/rear-up-trick.md): it needs the right
  hind upper leg re-seated on its servo first, keeps three feet (or two
  feet and the tail) down at every moment, and the mind checks the measured
  pitch and roll at five holds and stops the trick if they are off.
