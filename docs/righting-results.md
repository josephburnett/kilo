# Getting up after a fall: measurements, recorded falls, and what the simulator reproduces

For docs/righting.md. Newest first. "Don't know" is a fine answer.

## 2026-12-05, boot 26: two falls from hi, up by himself both times

[recording] `~/kilo-logs/rec-card-b26.krec` and the card log. The trick hi
(A3) put him over twice (docs/tricks.md, "Boot 26: hi tipped him over"):
both times over his left side and on onto his back, the second at up to 420
degrees a second. Both times the automatic righting did what it should:

| | fell (on his back by the state estimate) | lain still 2 s, then | the get-up | up (STANDING) |
|---|---|---|---|---|
| first (68 s hi) | 75.6 s | 77.6 s: the servos were off (the fall reflex): REST first | 79.1 s, try 1, over his right side, 182 degrees to go, 18 at best | 82.0 s, the trill |
| second (131 s hi) | 141.2 s | 143.2 s | 144.7 s, try 1, over his right side, 181 to go, 19 at best | 147.5 s, the trill |

The pop's attitude was within 7.8 to 7.9 degrees of the model's at its
worst moment (the wind-up), both times. One thing in the log was wrong and
is fixed: as each get-up began, the log said `righting: he is ON_BACK, not
by himself yet: this spell's get-up is over: B1 asks again`, which reads
like a refusal; it is now said only if he is still down after the get-up
ends.

## 2026-12-02, later: the get-up on the one model

No new tries; [simulation] only. The pop is now made like every other move,
from `[model]` in `protocol/spec.toml`; the lying simulator's separate fit
file (`lying_fit.json`) and the get-up's separate record (`[model.getup]`)
are gone. What the fit of 2026-12-01 found went into `[model]`, each number
marked "fitted" with where it came from (its best variant, rounded):

| | in `[model]` | was |
|---|---|---|
| the top edges he rolls over: height, half width | `outline.pi_top_z_mm` 22, `outline.top_half_width_mm` 21 | 36, 30 (estimates) |
| the shoulder servos' housings, the knee servos | `outline.hip_r_mm` 23, `outline.knee_r_mm` 4.5 | 8, 0 |
| friction under him lying | `outline.floor_mu` 0.29 | the fit's own |
| the neck's height, the ears', the head's grams | `head.neck_z_mm` 19, `head.ear_z_mm` 62, `head.g` 18 | 12, the fit's own |
| the centre of mass, higher | `correction.com_dz_mm` 3.4 | 0 ("the standing recordings cannot see it") |

Two of the fit's numbers did not go in, because the model already had its
own and they made no difference: the tail's direction (the fit's -1, the
model's +1: the same result) and the head's length (47 against 45: the
same). Two did matter, and the model takes the fit's: with the centre of
mass at 0, boot 20's left try gets him up (Kilo stalled); with the neck at
12, the throw turns him at half Kilo's rate.

One did not go in because another recording rules it out: the left hind
leg giving 1.9 times as much as the others (the fit allowed 1.3 to 2.1).
In the one model it rolls the rear-up of boot 20 16 degrees on the tripod,
where Kilo rolled 1.5 to 3.6 (`mind/tests/test_engine_rear.py`). Without
it, the pop over his left still stalls, but 58 short of upright where Kilo
stalled 88.6 short: the stop at 91.3 (the servo's travel) is what the model
needs to reproduce the failure; how far short it ends, it does not get
right.

**The model against every recorded floor try** (`python -m
kilo.tricks.righting --check`):

| | Kilo [recording] | the model [simulation] |
|---|---|---|
| boot 20, the pop over his left | stalled 88.6 short of upright, push 260 deg/s | **stalls 58 short**, push 320; the roll through the throw 6.6 deg rms off Kilo's |
| boot 20, the pop over his right | up, push 313 deg/s | **up**, push 343; 4.4 deg rms off |
| rc, boots 2 and 8, the four that got him up | up | up, all four |
| rc, boot 8, the two mirrored ones that failed | down (110 and 101 from upright after the throw) | **up** (74): not reproduced |
| the slow kick, boots 16 and 19 | turned 31-33 deg | turns 65: not reproduced |
| where he lay before each rc try | | within 8 deg of it |

So the model reproduces how the pop ended on both sides, the left's failure
included (the left hind shoulder stopping at 91.3), not how far short the
left one stalled. rc's
two left failures (one began within 2 degrees of a try that worked: a
knife edge) and the kick's short turn it does not.

**The pop as built now** (`--pop`: from his back as on boots 2, 19 and 20
and from each side as on boot 8, both wind-ups): **up over both sides
from every start** (over his left the front shoulder now goes to -99, as
of the morning); the same poses at fixed times (no gates) and the head's
turn capped (direction unknown) never. Leg servos at most 0.9 kg cm.

**What the mind now says of each try** [simulation, engine-judge]: lying
on his back as on boot 20, the model's rest is TELEMETRY pitch +173.5,
roll -179.5: 7 to 11 degrees nose-lower than Kilo lay (its rest finder
has no head to lie on, so the front of his back rests on the top edges);
from his side (boot 8) the wind-up rolls him onto his back, as rc did 3 of
3. The watch on the wind-up's settling, 20 degrees, against rc's six
recorded floor tries: the furthest off 18 (boot 8's last, which rolled 16
past his back and back), none stopped. The servo load the mind logs: 0.31
kg cm at most (the right hind shoulder in the throw, without its momentum).

## 2026-12-02: each side's throw built to its own servos' reach

No new tries; [calibration] and [simulation] only. The body now reports a
servo asked past the end of its travel (protocol 3.1: TELEMETRY `limited`
and EVENT `JOINT_TRAVEL`; on boot 20 it said nothing, item 3 of
2026-12-01 below), and the mind builds the pop over each side with the
reach of the servos that play it. Over his left the throw now asks the
left hind shoulder for 91 (it stops at 91.4 [calibration]; boot 20 asked
97) and the left front for -99 (its limit is -100; boot 20 asked -90, the
right front's reach).

The refitted simulator, the full wind-up, all six variants, every start of
the 2026-12-01 table [simulation]:

| | over his right side | over his left side |
|---|---|---|
| the throw as boot 20 played it over his left (from his back, boots 19-20 start) | | stalls at 87-93 to go, all six |
| the throw as now built | up, all 24 runs | **up, all 24 runs** |

So on the simulator the left front's further 9 degrees makes up for the
left hind's 6 short. The first try from his back still goes over his
right (the hind leg's push decides it, and the right's record on the floor
is 4 of 4); a try over his left now happens as try 2, or first from his
left side. Until it is tried on the floor, read the left's "up" as a
simulator result only.

## 2026-12-01, later: why the throw over his left side falls short

No new tries; boot 20's two pops and rc's six floor tries read again, side
by side, and the lying simulator refitted to them. [recording] is what the
IMU or the mind's log recorded, [calibration] what Kilo's servo settings
make certain, [simulation] the refitted simulator, [inferred] a reading.

**The two pops, from the same start, 40 ms at a time** [recording]
(`mind/tests/fixtures/pops_2026_12.json`, from `rec-card-b20.krec` with
`python -m kilo.tricks.righting --pops`). Degrees still to go to upright,
from the moment the throw began:

| after the throw began (s) | 0.20 | 0.36 | 0.44 | 0.52 | 0.56 | 0.60 | 0.64 | 0.68 | 0.76 | 0.88 |
|---|---|---|---|---|---|---|---|---|---|---|
| over his left side (stalled) | 172 | 164 | 152 | 133 | 122 | 115 | 109 | 104 | 97 | 89 |
| over his right side (up) | 170 | 164 | 153 | 133 | 121 | 109 | 99 | 91 | 75 | 40 |

1. **The two throws turned him the same, within 3 degrees, for the first
   half second.** The commands were exact mirror images (the POSE keys in
   the recording), the head's turn too; the tail stayed at 0 in both; both
   throws began from 176 to go, lying still (the wind-up had rocked him 8
   degrees on the right try and he had settled back). So the wind-up, the
   head and the tail are not what differs.
2. **They parted from 0.56 s**: the left slowed from about 250 to 85 deg/s
   by 0.75 s and stopped at his side; the right kept 200 deg/s through his
   side. The throw's legs are told to arrive at 0.32 s; with the servos'
   50 ms delay and 70 ms lag they make their last few degrees between about
   0.45 and 0.6 s [inferred]. So what differs is the end of the legs' swing.
3. **The left hind leg stops 6 degrees short** [calibration]. The throw
   asks the throwing hind shoulder for 97 degrees (as far as the re-seated
   right one goes). Played over the left, the same 97 goes to the left
   hind shoulder, whose servo setting (`[model.servo] czp` 82 for joint 11,
   from the EEPROM) ends its pulse range at 91.3: it stops there. The body
   does not report this (TELEMETRY's `limited` covers the joint limits and
   the slew, not the pulse range; it was 0 through both throws). The left
   front shoulder goes to -90, the mirror of what the right front reaches,
   though it could go to -100.
4. **rc said the same, more loudly** [recording, calibration]. Over his
   right side rc's hind shoulder reached 97 to 100; over his left 91.3
   (its front one went further, -99 against -90). At 0.6 s after the throw
   the three right tries were 72-95 from upright, the three left 90-110;
   2 of the 3 left failed. Together: over his left 1 up of 4, over his
   right 4 of 4.
5. What the recordings cannot separate: a left hind leg that **stops**
   short (certain, from the calibration) from one that also **gives** more
   under the load of the push (the walks' fit says 1.6 times, possible).
   Nothing in TELEMETRY measures a joint.

**The refitted simulator** [simulation] (`kilo.tricks.righting`,
`lying_fit.json`). Added: boot 20's two pops to what each variant is held
to (each must end as Kilo did, and its roll through the throw is compared
40 ms at a time), and the left hind leg's give as a number to fit. Boot 2's
rc tries now use the servo settings before the right hind was re-seated
(it reached 100 there) [inferred: the re-seat came after boot 2]. 260 more
variants, from the morning's fit.

| | the morning's fit | refitted |
|---|---|---|
| boot 20, over his left | up (fits 1-4) or stalled at 84-86 (5-6) | **stalled at 87-93 to go** (Kilo 88.6), all six |
| boot 20, over his right | up (1-4) or stalled (5-6) | **up**, all six |
| the roll through the throw, against Kilo's | not compared; fit 1 26 deg rms | **5-6 deg rms** |
| fastest turn in the throw's own push (before 0.64 s) | fit 1: 137-141 deg/s | left 287-334, right 336-364 (Kilo 260 and 313) |
| rc's four get-ups / two failures | 4 of 4 / 1 of 2 | 4 of 4 / **0 of 2** |
| rc's poses, rms off Kilo | 29 deg | 39 deg |
| the kick (Kilo 31-33) | 63 | 64-66 |
| the left hind leg's give | (1) | 1.3 to 2.1 times the others |
| what changed in the outline | | the back's top edges lower and wider (20-23 mm up, 19-21 out, were 32 and 15), ears 60-63 mm up, friction 0.25-0.3 (was 0.38), centre of mass 3-5 mm higher |

- **"Half the simulator's push" is withdrawn.** The 490-700 deg/s of the
  morning were the fastest turns anywhere, mostly while the catch's legs
  came down (Kilo also reached 517 there). In the push itself the old best
  fit was the slow one (140 deg/s, Kilo 260-313). The refitted push
  matches Kilo's to within about 20 %.
- **On every refitted variant the stop decides it**: with the left hind
  reaching 97 (as the right does) the left throw gets him up whatever the
  give; with the give as the right's (1) and the stop at 91.3 he still
  stalls (49 to 74 to go). The extra give only brings the stall closer to
  Kilo's 88.6. So the fit cannot pin the give (anything from 1.3 to 2.1
  fits as well).
- **It does not reproduce rc's mirrored failures** (it gets both up), so
  rc's left tries are not explained by it; the morning's fits did not
  either.

**What the refitted simulator predicts** (`--pop`; six variants, from his
back as on boots 2 and 19-20 and from each side as on boot 8, the full
wind-up and rc's):

| | over his right side | over his left side |
|---|---|---|
| the pop as built | **up** in every run | **stalls at 87-94 to go** in every run |
| the left hind shoulder reaching 97 (re-seated or recalibrated, its servo zero 6 degrees further round) | up | **up** in every run |
| no gates (rc's fixed timing) | down (116-118) | down |
| the head's turn capped (direction not known) | down | down |

From a side he is back on his back after the wind-up (as rc's first pose
did 3 of 3 on Kilo), so every start ends the same. One family of fits, held
to two pops: until a third try over his left side, read "stalls" as "very
likely", not certain.

## 2026-12-01: boot 20, the pop's first floor tries: up on the second

Build c664a0b (`KILO_RIGHTING=1`), a blanket. What the owner said of the
whole session (a report): "That was all very good!"; nothing said yet of
which way the head turned. Below is what the IMU recorded
(`kilo-card-b20.log`, `rec-card-b20.krec`, `run-b20-281s-trick-17`,
`run-b20-285s-trick-18`) [recording], and the fitted simulator run on the
same start [simulation]. Roll: 0 upright, +90 on his left side, -90 on
his right, 180 on his back. "To go" as above. Times from each try's start.

**How he got there.** At 263.7 s, standing, he was rolled over his left
side onto his back at up to 320 deg/s (**[inferred]** by hand, for the
test); he lay at roll +176.8, nose 0.7 degrees off level: on his back,
leaning 3 degrees to his left. Only this one start was tried (from each
side: not yet).

**B1 at 279.1 s** (servos off: REST first, 1.5 s), then:

| | try 1: over his left side (mirrored) | try 2: over his right side |
|---|---|---|
| start, to go | 176 | 183 |
| the wind-up | turned him 1° toward his left | turned him 8° over his back toward his right (up to 82 deg/s), settled 4° onto his right |
| "still" gate | met at once (0.82 s) | met at once |
| the throw's first burst | 11.5° at up to 111 deg/s, then a pause | 13° at up to 74 deg/s, then a pause |
| the second push | up to **305 deg/s**, slowing steadily: 117 to go 0.52 s after the throw began, 98 at 0.68 s | up to **364 deg/s**, still 200-290 deg/s at his side |
| closest to upright | **88.6 to go** (on his left side, 0.84 s after the throw), then stopped | through his side at 200 deg/s |
| the catch gate | never saw him coming within 85 of upright (right: he did not); **timed out** after 0.8 s, while he was already falling back at 90-150 deg/s | **met 0.34 s** after the throw's move ended, at 86 to go turning 200 deg/s |
| ended | rolled back onto his back at up to 367 deg/s, past it to roll -174 | rolled on up at up to 517 deg/s (the catch's legs coming down), STANDING read 1.4 s after the catch |

**8.5 s from B1 to standing.** The gate did its job both times: it never
caught early (rc's two failures were early catches), and on the try that
had the speed it caught at the side, as planned. Try 1 simply ran out of
speed at his side. The board's `limited` flag was set only for the few
ticks the throw's legs were at the end of their reach, as designed.
Underruns while the player held a pose for its gate: expected (it sends
nothing new while it waits).

**Against the fitted simulator** (the six fits of `lying_fit.json`, this
start, full wind-up, the gates; `righting.play_pop`):

| | try 1, over his left | try 2, over his right | fastest roll | catch gate |
|---|---|---|---|---|
| Kilo | stalled at 88.6 to go | **up** | 305 and 364 deg/s | timed out / 0.34 s |
| fits 1-4 (fit 1 the best) | up | up | 490-700 deg/s | met 0.44-0.60 s |
| fits 5-6 | stalled at 84-86 to go | stalled at 84-86 | 490-620 deg/s | "stalled" at once |
| any fit, the head turned the other way (pan_sign -1) | down (best 169-179 to go) | down | | |

- **No fit predicted what happened**: the fits are mirror images left to
  right, so each says the same for both sides, and Kilo did one of each.
  Fits 1-4 got the right side right, fits 5-6 the left side (and their
  stall at 84-86 is close to Kilo's 88.6).
- **The push is about half the simulator's again**: 305-364 deg/s against
  490-700, as the slow kick's 32 against 63 degrees said.
- **The left side throws weaker** [recording, inferred cause]: over his
  right side, rc got him up 3 of 3 (boots 2 and 8) and the pop 1 of 1;
  over his left (mirrored), rc 1 of 3 and the pop 0 of 1. The same left
  side that sinks in the walks and the rear-up (walk-trial-results.md,
  rear-up-trick-results.md) **[inferred]**. The pop's first try chose his
  left because he leaned 3 degrees that way; from his back, starting over
  the right side would have saved a try here. A decision for the owner,
  not made.
- **Which way the head turns** (`pan_sign = 1`) cannot be read from the
  IMU: the head is light and nothing measures it. What the data can say:
  in the simulator no fit gets up from his back with the head turned the
  other way, and Kilo did, with the build's `pan_sign = 1`: weak support
  for +1, not a measurement. Step 4 of docs/righting.md (watch his nose
  during the throw) is still the way to settle it.

## 2026-12-01: boot 19, what rc did, the fitted simulator, and the pop

What is measured is marked [recording]; what the simulator says
[simulation]; readings of either [inferred]. "To go" is how far he is from
upright going round through the side he is thrown over: 180 on his back,
90 on that side, 0 on his feet.

### Boot 19: the slow kick on the new engine [recording]

`kilo-card-b19.log`, `rec-card-b19.krec`; build cfb01b9 with
`KILO_REAR_UP=1 KILO_RIGHTING=1 KILO_INTENT=1`. Your report: "he couldn't
right himself. I think you're looking for a static movement when the
original was more dynamic. He would push his legs back very fast,
'popping' himself back over."

One B1 press at 151.5 s, on his back (roll +177, nose 1 degree off level),
three tries 3.5 s apart, then limp (red flashes) at 163.5 s:

| try | wind-up | kick | then | when the legs folded |
|---|---|---|---|---|
| 1 (152.96 s) | turned 7 degrees toward his right side | to roll -148 (32 past his back) in 0.2 s, fastest 256 deg/s | stopped dead within 0.04 s, held there 0.35 s | rolled back at up to 281 deg/s, settled at +176 |
| 2 (156.46 s) | the same | to -148, fastest 225 deg/s | the same | back at 266 deg/s, +176 |
| 3 (159.99 s) | the same | to -148, fastest 236 deg/s | the same | back at 288 deg/s, +177 |

The same as boot 16's six tries (31 to 33 degrees). The kick lifted him
as far as the legs reached and no further: no speed carried past the end
of the push [inferred]. The simulator had said 63 degrees.

### rc's six floor tries, through the throw [recording]

`python -m kilo.tricks.righting --falls` has the starts. rc's throw (its
second pose) begins 0.82 s after the start, its catch (the standing pose)
at 1.42 s; the legs follow about 0.05 s later.

| try | rc | start (to go) | after the wind-up | first burst of the throw | second push, fastest | at his side | to go at 1.42 s / 1.47 s | ended |
|---|---|---|---|---|---|---|---|---|
| boot 2, 22 s | as written | 178 (back) | 180 | 20 deg at up to 163 deg/s | 397 deg/s | 1.40 s | 89 / 74 | **up** |
| boot 2, 46 s | as written | 177 (back) | 179 | 19 deg, 158 deg/s | 344 deg/s | 1.44 s | 95 / 80 | **up** |
| boot 8, 114 s | as written | 116 (right side) | 179 | 23 deg, 216 deg/s | 408 deg/s | 1.36 s | 72 / 47 | **up** |
| boot 8, 120 s, 1 | mirrored | 118 (left side) | 180 | 20 deg, 160 deg/s | 282 deg/s | 1.52 s | 110 / 94 | down: got within 50, fell back |
| boot 8, 120 s, 2 | mirrored | 183 (back) | 177 | 18 deg, 196 deg/s | 267 deg/s | 1.48 s | 101 / 88 | down: within 74, back |
| boot 8, 120 s, 3 | mirrored | 119 (left side) | 173 | 17 deg, 237 deg/s | 298 deg/s | 1.40 s | 90 / 79 | **up** |

1. The first pose put him on his back every time, from a side too.
2. The throw turned him about 20 degrees at once, then a pause of about
   0.05 s, then a steady roll over the side at 150-400 deg/s: a pop, not a
   push.
3. When the legs began to move into the standing pose (1.47 s) the four
   that worked were 47 to 80 from upright, the two that failed 88 and 94:
   still on the back side of his side. The failures also had the weaker
   second push and reached the side later [inferred: the two go together;
   six tries cannot say which one decides].
4. How fast he was turning at his side was alike in all six.

### The fit: the simulator held to every recorded floor try [simulation]

Until today the lying simulator got none of rc's four get-ups right with
any one guess of the parts of Kilo that were never measured. Today all of
them were searched at once (the back's height and width, a ridge on it,
the shoulder servos' size, the knees, the ears' height, the neck, the
head's length and weight, which way the head and the tail turn, the
centre of mass's height, the friction): 574 variants at random, then 123
steps around the best eight, each against rc's six floor tries and the
slow kick (`fit_score` in `mind/kilo/tricks/righting.py`; the best six in
`mind/kilo/tricks/lying_fit.json`).

| | rc's four get-ups | rc's two failures | rc's poses, rms off Kilo | the kick (Kilo 31-33) |
|---|---|---|---|---|
| the one body model, as before | 0 of 4 | 2 of 2 | (not followed) | 61 |
| best fit | **4 of 4** | 1 of 2 | 29 deg | 63, then back onto his back |
| fits 2-6 | 4 of 4 | 1 of 2 | 50-53 deg | 1-15 |

- The two failures began alike (boot 8, 120 s, tries 1 and 3 began within
  a degree and ended differently on Kilo): every fit gets one of them
  wrong, the try 1 that Kilo failed. A knife edge, as on Kilo.
- **No fit gets both rc and the slow kick.** The best one follows rc's
  poses (it rolls onto his back after the first pose as Kilo did) but
  turns him twice as far with the kick as Kilo turned; the others get the
  kick's size closer but reach rc's get-ups another way (they stay on a
  side after the first pose, where Kilo went onto his back).
- **Every fit turns the head the same way**: a positive head turn looks
  to his left. Of the 574 random variants, all 13 that got him up from his
  back as rc did had it, and 26 of the 30 that followed rc's poses best.
  Taken into the model (`[model.head] pan_sign = 1`, inferred, not seen).
- What gets him up from his back, in the fits: the head coming up from
  tucked while turned left (its top, 55 to 60 mm above the neck in every
  fit, levers his left side up off the floor), then the legs' throw
  carrying him over. With the head kept tucked, or kept straight, or
  with the legs not thrown, none of the four best fits gets up from his
  back.
- Fits 2-6 flip with small changes of the start (the nose 7 degrees up or
  level, the legs as he fell or in REST): they get rc's recorded tries up
  but not the same move from a start a few degrees away. Only the best
  fit behaves the same from every start.

### The pop on the fits [simulation]

`python -m kilo.tricks.righting --pop`: from his back (as on boots 2 and
19) and from each side (as on boot 8), the joints in REST, on the six
fits; upright at the end, out of 12 runs from his back and 12 from a side.

| | from his back | from a side |
|---|---|---|
| the pop, full wind-up (try 1 and 2) | **8** | 10 |
| the pop, half wind-up | 4 | 10 |
| the pop, rc's wind-up (try 3) | 2 | 10 |
| the same poses at fixed times (rc's way, no gates) | 0 | 8 |
| the gates, the head turned only as far as is safe if its direction were not known (20 degrees) | 0 | 7-8 |

On the best fit (the one that follows Kilo's motion) the pop gets him up
from all four starts at every wind-up; at fixed times it gets him up from
none (he reaches 117-118 to go and falls back). Leg servos at most 1.6 kg
cm in any run.

### What is still not known

- **Whether any of it happens on Kilo.** The fits are fitted to six tries
  and judged on the same tries; the pop's advantage over rc's fixed timing
  rests mostly on the best fit. The recordings' own hint (the catch too
  early in both failures) is six tries.
- **The kick says the simulator overpredicts a push by about two.** The
  best fit still turns him 63 degrees where Kilo turned 32. Whatever makes
  Kilo's pushes weaker (servos giving or stalling under load, feet
  slipping, the back's real shape) is not in the model, and may weaken the
  pop's throw on Kilo too.
- **Which way the head turns**, inferred only. If it is the other way, the
  head meets the throwing front leg near the end of the throw: watch step
  4 of docs/righting.md. With `pan_sign` set to -1 the mind keeps the head
  clear, and the fits say the pop then rarely works from his back.
- The head's size and how high its top is (the fits put the ears 55-60 mm
  above the neck): never measured.
- The gate's numbers (85 degrees, 80 ms ahead, 0.8 s at most) come from
  the six recorded tries and the servo model, not from a try of the pop.

## Measurements (millimetres, Kilo switched off)

Date: ...

| What | Measured |
|---|---|
| Width across the front shoulder servos (outer faces) | |
| Width across the back shoulder servos | |
| Width across the knees, legs in the standing pose | |
| Lying on his side: what touches at the top | |
| ...that point above the line through the shoulder axles | |
| ...and from his middle (left to right) | |
| Front shoulder axles to where the neck turns | |
| Neck to the tip of the nose | |
| Width of the head | |
| Ear tips above the shoulder axles, head straight | |
| A positive head turn looks to his... (left / right) | |

Photos (from above, the side, the front, a ruler in each): ...

## Tries of the righting experiment (B1)

Copy the block for each session.

### YYYY-MM-DD

Build: ...   Floor: ...   Battery at the start: ... mV   Recording saved to the card: yes / no

| # | Laid on (left side / right side / back) | Try 1 | Try 2 | Try 3 | Ended (standing / on his belly / limp after red flashes) | Anything strained? |
|---|---|---|---|---|---|---|
| 1 | | | | | | |
| 2 | | | | | | |
| 3 | | | | | | |

## 2026-11-22, later: the simulator on the one body model (simulation only)

The tricks' own numbers (the centre of mass 5 mm to the right, the tilt
offsets 1.9 and 2) were replaced by the one body model
(docs/model-fit-results.md: the centre of mass in the middle, 3 mm behind
the hand measurement). In the lying simulator that changes:

- **rc's replay** (`python -m kilo.tricks.righting --bands`): still up in
  none of the four floor tries that got Kilo up; the model now lies up to
  64 degrees from where Kilo lay at the start (before: within 15).
- **rc's first frame from a side** (`--phases`): Kilo rolled onto his back
  3 times of 3; the model now does once (before: never).
- **The kick from his back** (boot 16's move): the model turns him 54 to
  69 degrees, Kilo turned 31 to 33. Still the outline of his back.
- **The righting moves' check** (`python -m kilo.intent.righting`): from a
  side onto his belly in 69 of 95 runs (was 89), from his back onto his
  right side in 52 of 76 (was 68): under the 75 % bar, so the report says
  "NOT shipped"; B1 plays them as before.

## 2026-11-22, boot 16: the first tries on Kilo (from the recording)

Build 7e92703c, kernel with `KILO_RIGHTING=1` (FALL_RC 0). What the owner
saw has not been written down yet: this is what the IMU recorded
(`~/kilo-logs/rec-card-b16.krec`, the log `kilo-card-b16.log`). Times are
seconds after the Pi started. Roll as in docs/righting.md: 0 upright, +90
on his left side, -90 on his right, 180 on his back. [measured] is the
recording, [inferred] is a reading of it.

| # | Lying on | Try 1 | Try 2 | Try 3 | Ended | Anything strained? |
|---|---|---|---|---|---|---|
| 1 (B1 at 133.9 s) | his back, roll +177 | turned 32° toward his right side, then rolled back | 33°, back | 33°, back | limp on his back; red flashes, gave up | not recorded |
| 2 (B1 at 147.0 s) | his back, roll +177 | 31°, back | 31°, back | 33°, back | limp on his back; red flashes, gave up | not recorded |

**How he came to be on his back** [measured]:

1. 108.6 s: standing still (B6), roll -0.6°, nothing moving.
2. 109.9 to 110.4 s: he turned onto his **left side**: roll 0 to 81° in
   about 0.5 s, fastest 234°/s at 43°, then slower (42°/s) from 64 to 81°,
   and he settled at 94 to 97°. The body's fall check fired (FELL at
   110.5 s; with FALL_RC 0 it then laid the legs to rest and let them go
   limp at 114.1 s). The state estimate said ON_LEFT_SIDE (111.6 s):
   right. Nothing had been asked of him for 1.5 s, and the roll slowed
   down before he reached the floor; that reads more like being laid down
   by hand than a fall [inferred; the owner had been asked to lay him on
   his side].
3. 117.7 to 118.3 s: limp, after 3.6 s lying still on his side, he turned
   onto his **back**: 97 to 177° in 0.6 s, fastest 194°/s. The estimate
   said ON_BACK (119.1 s): right. Lying still and limp, a turn like that
   needs a push [inferred: a hand, again]. B1 came 15 s later, so both
   presses started from his back, never from a side.

**Each try, from his back** [measured; the six are alike within 2°]:

| part of the move | Kilo | the simulator, his fitted outline |
|---|---|---|
| start (after "REST first") | 2 to 3° toward his left side | 3° toward his left (+177) |
| wind-up (1.1 s) | 4° toward his right side | about 0° |
| kick (0.56 s) | 31 to 33° toward his right side, fastest roll 273 to 307°/s | 63° (roll -117) |
| rest pose (1 s) | rolled back onto his back, 3 to 4° toward his left | stays on his right side at -124 |
| settled | on his back | on his right side (what the move is for) |

His nose stayed within 9° of level throughout (pitch -171 to -179°, which
is 1 to 9° from level when upside down).

**Why it failed, against the simulator** [measured, then inferred]:

- The kick turned him half as far as the simulator says: 32° instead of
  63°. That is short of where the right legs (in the standing pose) can
  hold him on his side, so as soon as the last frame folded those legs
  into the rest pose he rolled back down. The simulator's own variant with
  the top edges of his back a quarter lower (`top_z` x0.75) is the one
  that ends like Kilo did: the kick turns him, the rest pose lets him roll
  back onto his back. That is the same direction as the 2026-11-21 replay
  of rc (the top corners of his back lower than guessed) [inferred].
- The variant that is said to "roll him as on Kilo" (the outline fitted
  to rc's first pose) ends on his right side (-71): it is wrong for this
  move.
- The feet may also push less than modelled (slip, or not reaching the
  floor beyond his back); the recording cannot tell the two apart.

**The repeats.** The mind played the identical move three times per
press, and each try ended exactly as the one before (within 2°). A
closed-loop version would, from the IMU it already reads:

1. After the kick, look at the roll before the next frame: if he is not
   past the angle where the legs underneath can hold him, do not fold
   those legs into the rest pose (which is what let him roll back); hold,
   or try something else.
2. Not repeat a move whose last try ended within a few degrees of the one
   before: change it (a bigger wind-up, the mirrored move toward his left
   side, which he already leaned toward, or a second kick timed to the
   roll back, rocking him like a swing), or stop after the first identical
   failure and ask for a hand.
3. Write the peak angle of each try to the log (here 31 to 33°), so that
   each try is also a measurement of how far the kick turns him.

Not changed today: the move and the retry rule are as built.

**The fall counter.** The session summary says `falls=10 recovered=0`.
One was the turn onto his left side at 110.5 s. The other nine were the
body's fall check finding him already on his back each time the legs were
given a pose again: after each B1's "REST first" (2), after each of the six
moves (6), and after A7 (1). That is the design (docs/righting.md, "No
long stall"), but it means `falls` counts "found lying" as well as falls.
Each of those nine also started a new goal epoch and cleared the mind's
posture goal; the next move still started on time (1.1 to 1.4 s after).

**After the second give-up.** A7 at 160.1 s; from 162.3 to 164.7 s he
went from his back over his left side onto his belly (roll -0.7°), limp,
in 2.4 s: turned over by hand [inferred].

## 2026-11-22: the simulator against rc, frame by frame (simulation only)

No new recordings; the same six tries on the floor as on 2026-11-21. Added
to the lying model: the head's weight (25 g, an estimate) moving with the
head; the legs', head's and tail's own swing turning the body; the tail's
direction as an unknown; an optional higher middle of the back. Then rc's
three poses were looked at one at a time
(`python -m kilo.tricks.righting --phases`): where he is after each.

Roll angle after each pose (0 upright, -90 right side, +-180 back):

| Try | rc | Kilo after pose 1, 2, 3 | Model after pose 1, 2, 3 |
|---|---|---|---|
| 17 Nov, first | as written | back, -89, up | back, +173, +115 |
| 17 Nov, second | as written | back, -95, up | back, +173, +115 |
| boot 8, 114 s | as written | back, -72, up | -124, -49, -51 |
| boot 8, 120 s, try 1 | mirrored | back, +110, +103 | +124, back, -82 |
| boot 8, 120 s, try 2 | mirrored | back, +101, +122 | back, -115, -82 |
| boot 8, 120 s, try 3 | mirrored | back, +90, up | +124, back, -82 |

Still **0 of the 4** getting-ups. Each pose of rc goes wrong for its own
reason. 195 versions of the unmeasured sizes and the two unknown directions
(head turn, tail) were tried (a grid over the back's height and width, the
ear height, the shoulder servos' size):

- **Pose 1** (from a side, Kilo rolled onto his back in all 3 tries,
  within a quarter of a second): the model rolls him onto his back only
  when the top edges of his back are lower than guessed (30 mm above the
  shoulder axles instead of 36), with any width. That is what this pose
  says about him.
- **Pose 2** (from his back, Kilo rolled over the side whose legs it
  folds): with flat top edges the model always rolls him the other way:
  the folded legs' feet reach past his back and push that side up. It goes
  his way only with a higher, rounded middle of the back (a ridge 42 mm up)
  that the feet cannot reach past, and then only for rc as written, not
  mirrored.
- **Pose 3** (from the side up onto his feet): falls short in nearly
  every version.
- No version does all three. The friction, the servos' speed and the
  legs' give change little; the outline of his back and head decides it,
  and it has never been measured.

What the data does pin down, then: the top corners of his back sit lower
than the Pi's highest point, and the middle of the back is higher than its
corners (a rounded back). Nothing pins the head or the tail.

The righting moves of docs/righting.md were checked in the same simulator,
across the same kinds of unknowns: side move onto his belly in 89 of 95
runs, back move onto his right side in 68 of 76, leg servos at most 1.1 kg
cm. Simulation only, in a simulator that gets rc wrong.

## Falls with hands off

Copy the block for each session.

### YYYY-MM-DD

Build: ...   Floor: ...   Battery at the start: ... mV   Recording saved to the card: yes / no

| # | Laid on (left side / right side / back) | Hands off before the chirp? | Try 1 | Try 2 | Try 3 | Ended (standing / lying / limp) | Touched him during it? |
|---|---|---|---|---|---|---|---|
| 1 | | | | | | | |

## 2026-11-21: what the recordings already on the laptop show

No new falls were recorded for this; it is the search of the existing
recordings (`python -m kilo.tricks.righting --falls`). Nine falls, six
tries of rc on the floor: four ended upright, two did not. Whether a hand
held him is not recorded; four of the nine falls are read as "in a hand"
from the Pi's picked-up detector and from tries that stayed level where a
free-standing Kilo could not. The model's replay of the six floor tries
(`python -m kilo.tricks.righting --bands`): upright in none of the four
that worked. Not trusted for designing a getting-up.
