# Rear-up: standing up on the hind feet and the tail (A1)

Kilo sees something high up, crouches, puts his tail down on the floor behind
him, gathers himself and rears up onto his hind feet with the tail as a prop,
the front paws folded; he stretches both paws up, bats with one and then the
other, and comes down the way he went up, ending standing. One key starts it:
**A1** (column A, the bottom row). Any key brings him down.

The owner after boot 27 (2026-12-06): "the rear up trick does well, but he
sits on his haunches. He should try to stand up after that! Rotate his rear
hips and knees to get as much height as possible, and move the tail in to
support. The whole point is that he sees something he wants high up, gathers
himself and reaches up and stretches out to bat at it!", and "that's the idea
behind using the knees and hips. To spread out the load."

**This version has not run on Kilo.** Every number below is from the model
(simulation) unless it says "recorded".

**What replaced what (2026-12-06).** Boots 22 to 27 played a sit-up on the
haunches (the rear corners of his underside), the tail far to one side. Its
way up has a designed fall: in "tall" he tips back onto his rear by himself,
22 mm. The first stand (planned 2026-12-06, never played) went on from that
sit-up: the tail swung in under him as the hind legs folded, the tip landing
off to one side and dragged in. On the rigid model he stayed level, but only
1.2 mm inside the edge of what carried him; on the trick dynamics (the
servos' lag, the legs' give, his momentum) he rolled over his left hind foot
onto his back in every band. Both are gone: the move is now one
path with no designed fall and the tail straight back, centred, from start to
end. The sit-up on the haunches is not kept as a fallback: its 22 mm fall
cannot pass the rule every other move keeps (no topple over 6 mm).

Words used below:

- **Pitch**: how far Kilo's body is tilted nose up. **Nose up** numbers are
  what TELEMETRY (the board's report, 25 times a second) and `kilo log
  trick` show; it reads about 2 degrees nose down when he stands level.
- **Roll**: how far he leans to one side; + means his left side is down.
- **Centre of mass**: the point where his weight balances.
- **Servo**: the motor in each joint.
- **kg cm**: how hard a servo is working: the weight on its foot times the
  foot's distance in front of (or behind) the joint, measured along the
  floor. 1 kg cm is 100 g pushing 10 cm from the joint.
- **Edge margin**: how far the centre of mass is inside what carries him
  (the feet, the tail tip; anything within 3 mm of the floor counts, as the
  legs give that much). While it is inside, he stays up; past the edge he
  tips over that edge.
- **Guard**: a check the Pi makes while the move plays; when it fails he
  comes down (section 3).

## 1. What he does

At the remote's tempo, about 8.2 seconds in all. The pitch numbers are the
model's TELEMETRY nose up at the end of each step; "most load" is the most
any leg servo carries during the step, by the model.

| # | Step | What you see | Nose up | Most load (kg cm) | Ends at |
|---|---|---|---|---|---|
| 0 | look | the head comes up, the tail straightens behind him | -2 | 0.24 | 0.4 s |
| 1 | crouch | slowly: the hind legs fold, each hind foot right under its knee, his rear comes down | +11 | 0.60 | 1.3 s |
| 2 | settle | the front legs straighten and push the chest up until the tail tip touches the floor, centred under him; all four feet still carry him | +23 | 0.81 | 2.2 s |
| 3 | gather | in 0.18 s: the hind hips and knees fold, the front legs reach straight down; his weight goes back over the hind feet and the tail tip | +20 | 0.62 | 2.4 s |
| 4 | rear | in 0.36 s: the paws fold up, the hind hips and knees open: he stands on the hind feet and the tail tip; held 1 s | +57 | 1.25 on the way, 0.71 held | 3.7 s |
| 5 | stretch | both paws reach up and forward | +57 | 0.71 | 4.3 s |
| 6-9 | bat_l, unbat, bat_r, unbat | each paw swipes down and back up once | +57 | 0.71 | 5.1 s |
| 10 | fold | the paws fold again | +57 | 0.71 | 5.5 s |
| 11 | lower | in 0.50 s: back to the gather pose, the front feet onto the floor | +20 | 1.25 | 6.0 s |
| 12 | resettle | the hind legs back to the crouch's, the tail tip still down | +23 | 0.61 | 6.3 s |
| 13 | recrouch | the front legs bend, the tail tip lifts | +11 | 0.81 | 7.2 s |
| 14 | stand | STAND | -2 | 0.57 | 8.2 s |

**On the stand** (the model): TELEMETRY 57.0 nose up; the front paws 229 mm
off the floor folded, 257 mm stretched; the muzzle 230 mm; the hind shoulder
axles 87 mm. The hind legs at shoulder 40, knee -110: each hind shoulder (hip)
servo 0.71 kg cm and each knee 0.48, both under the 0.9 they hold for as long
as asked: the hip and the knee share the load. The tail tip carries 53 g of
his 358; the tail servo next to nothing (0.0000 kg cm: the tip's push goes
through its shaft). The centre of mass 13.8 mm inside the triangle of the
hind feet and the tail tip.

**How it is found** (`kernel/mind/engine/rear.h`), each time A1 is pressed:

- **The crouch**: every hind leg pose (5 degree steps) on all four feet with
  each hind foot within 5 mm (along the floor) of under its knee, the rear
  as low as that allows, the least load (2 mm behind the knees; boot 25's:
  50 mm).
- **The settle**: every front leg pose from the crouch with all four feet and
  the tail tip within 3 mm of the floor, the least load, that the move from
  the crouch reaches without a fall.
- **The stand**: every hind leg pose with the paws folded whose rest is on the
  hind feet and the tail tip alone, the centre of mass 12 mm or more inside,
  at most 57 nose up, every hind servo under 0.9 kg cm; the highest by the
  front paws (to 5 mm), and of those the one whose larger hind load (hip or
  knee) is the least. (12 mm, not 8: at 8 the stand chosen was 9 mm inside,
  and on the dynamics with the centre of mass 10 mm lower he stood on the
  hind feet alone, the tail carrying under 5 g: at the forward edge.)
- **The gather**: every hind leg pose that, with the paws folded, rests on
  the hind feet and the tail tip 12 mm inside, with the front legs put
  straight down to the floor under the front shoulders by the legs' own
  geometry (BodyModel::ik); the least loaded first; the first whose way from
  the settle and on to the stand passes every check below. (Gather 19.7 nose
  up, hind legs -70/-40, 13.2 mm inside once the paws lift, 1.29 kg cm on each
  hind shoulder at that instant.)

**Why this shape.** A hind shoulder servo holds his weight times how far the
centre of mass is in front of the hips, whenever nothing in front of them is
on the floor. Sitting he can only get there by rocking back (the haunch
design's fall), or by first putting something behind the hips on the floor
and then shifting his weight back over it while the front feet still touch.
The tail tip is that something. With the tail straight back it lands under
him centred, and the triangle it makes with the hind feet is symmetric: the
roll stays level in every band of the dynamics.

**The tail's sign does not matter.** [model.tail] `sign` is +1 in the model;
the owner's report (boot 22) says -1. A negative tail angle swings the tip to
one side or the other depending on it; at 0 it swings nowhere. If the sign
were wrong now, nothing in this move would change. (It still matters for SIT,
which turns the tail to -60.) What would break: nothing in the rear-up; if
the tail's zero itself is off (the servo's centre not straight back), the tip
lands to one side and the triangle is lopsided (see the observation in
section 4).

## 2. The model, and what is checked before he moves

**The servo load** (`kernel/mind/engine/rest.h`: `leg_load`, `worst_load`).
For any pose, wherever he rests, the model shares his weight (358 g) among the
contacts as if each were a spring of the same stiffness under a rigid body
(the tail half as stiff; anything within 3 mm of the floor shares too). Each
leg servo's load is its foot's share times the foot's distance from the
joint along the floor.

**What a servo holds** (`protocol/spec.toml` [model.servo]):

- `hold_kgcm` = **0.9**: what a leg servo holds for as long as it is asked.
  An estimate: STAND (0.47) and SIT (0.23) hold for ever; nothing between
  0.5 and 1.2 has been held for long on the floor.
- `hold_over_s` = **1.0 s**: past `hold_kgcm` a servo holds this long, then
  gives way. Fitted to the seven recorded plays of boots 20 and 21 (section 5).

**Checked before he moves**, the same rules every move keeps. Every move of the
whole trick is followed by the rest finder (a sample every 2 degrees of joint
movement), and every stop's way down too:

- only the feet and the tail tip touch the floor;
- no topple drops a point more than **6 mm** (the posture moves' limit: a
  rock onto a foot, not a fall). The model: 2.0 mm at most (in "lower"), 3.0
  on a stop's way down;
- the centre of mass at least **3 mm** inside what carries him wherever he
  rests (the edge margin; 3 mm is how far the model's centre of mass may be
  off, the predictor's corners). The model reports at least 3.9 mm, in
  "resettle": the rigid rest's own margin, which is never more than the
  margin counting everything within 3 mm of the floor. That second margin
  takes a hull per sample, so it is worked out only where the rigid one is
  under 3 mm (none here), to keep the mind's loop short;
- a servo past `hold_kgcm` for at most `hold_over_s` in all, counted as the
  player counts it. The model: 1.25 kg cm at the most (a hind shoulder, in
  the quick "rear" and in "lower"), 0.27 s past 0.9 on the way up and 0.37
  on the way down, 0.64 s in all against the 1.0 allowed;
- on the stand: the centre of mass 12 mm inside, the paws 15 mm off the floor,
  the head 3 mm clear of the front legs; every joint inside what its servo
  reaches; every move long enough that its fastest moment stays inside the
  body's speed limit of 10 degrees a tick.

(Until 2026-12-06 the rear-up had two rules of its own: a servo past what it
holds for at most 30 % of `hold_over_s`, and at most 1.35 x `hold_kgcm`. Both
removed: one rule for every move. The player logs the predicted load at the
start, with the OVERLOAD warning if a move ever predicts more than
`hold_over_s`.)

**The one predictor agrees** (`engine/predict.h`, with the centre of mass
3 mm off in each of four directions): he does not tip; the corners stay
within 1 degree of the nominal; the same 0.64 s past `hold_kgcm`.

**On the trick dynamics** (`kilo.tricks.dynamics`, 20 bands: the centre of
mass 4 mm forward and back, 3 mm to each side, 10 mm up and down, the legs
softer and stiffer, the tail drooping 4 degrees either way and 3 mm longer
or shorter, slippery and grippy floors, slow servos, the rear corners higher,
and the mixed bands): he stays up in every band, the tail tip carrying on
the stand in every band; the worst roll is 6.2 degrees (softer legs, the
centre of mass to his right); on the stand he reaches 52.7 to 56.0 nose up
(the rest finder: 57.0; the legs' give); he ends standing on four feet. The
hind servos carry up to 1.54 kg cm for an instant with the centre of mass
aside (the load model, both sides alike: 1.25): the load model reads the
one-sided load low.

"lower" goes at half the quick pace (225 degrees a second): at the quick
pace, on the grippy floor of the dynamics (friction 1.0), the hind feet
caught as he came off the stand and he came down nose first onto the front
feet (to +4.6 nose up, the path watch's band left by 24 degrees); at half
pace he comes down on the path in every band, and the servos' time past
what they hold is 0.37 s on the way down instead of 0.27.

**The battery.** A1 needs the voltage its predicted peak of 1.25 kg cm
needs: about 7740 mV at rest (`power::move_min_mv`, past its heaviest
calibrated point, 1.01 kg cm at 7400 mV, by a straight line: an estimate).

## 3. While he moves: the guards and the way down

The board plays the poses; the Pi watches every report from it:

- **The path.** From the crouch on, the Pi knows the nose-up pitch the model
  predicts for every moment (0.12 s late, as the servos are). If what Kilo
  reports is more than **12 degrees** off it three reports in a row, he
  comes down.
- **The roll**: past **9 degrees** two reports in a row: down.
- **Going over backward**: the nose rising more than **90 degrees a
  second** faster than the path itself plans to rise (the cosine ease's peak
  of its quickest watched move, "rear"), or more than 10 degrees past the
  stand's pitch: down at once.
- **A key that moves him** (B6, A7, a walk key, another trick key) and
  **C7**: down. A1 again changes nothing.

**The way down.** Before the settle a stop is a straight move to STAND over
1.8 s (the tail tip is not yet on the floor). From the settle a stop goes on
from "recrouch". From the gather on it is the planned way down: "lower",
"resettle", "recrouch", STAND. Each way is followed on the model before he
moves; none drops him more than 3.0 mm.

**What it logs.** When it starts: `rear_up started: up to 57.0 deg nose up
(the model), 8 s`, `rear_up loads (the model): at most 1.25 kg cm (hind
shoulders, in rear); 268 ms past 0.90 on the way up, 373 ms down`,
`rear_up stand (the model): 57 deg nose up, the paws 229 mm up (257
stretched), hind shoulders 0.71, knees 0.48 kg cm, the tail tip carries 53 g`
and `rear_up margins (the model): nearest an edge 4 mm (in resettle), the
largest topple 2 mm (in lower), on a stop 3 mm`. Every 0.2 s the pitch and
the model's; the guard that stopped it; the landing.

## 4. On the floor: what to do

Nothing here is timed; every step waits for you.

1. **Build** the mind kernel with the key on and put it on the Pi the way
   you usually do (`docs/fast-boot.md`):

   ```
   make -C kernel KILO_REAR_UP=1
   ```

   At boot the log says `(rear-up key A1 on: one continuous rear-up)`.
2. **Before each try**: a hard, flat floor that the feet do not slide on;
   the battery at least 7.8 V (`kilo --host kilo.local status`; A1 refuses
   below about 7.74 V at rest); foam or folded cardboard over the Pi; the
   tail firmly on its servo.
3. **First, the tail** (no trick): with him standing, look at his tail from
   behind. After A1's first step ("look") it is at servo 0: it should point
   straight back along his middle. If it points to one side, tell me which
   and roughly how far, before playing the rest.
4. **The camera**: from his side, level with his hips, about a metre away,
   the whole of him and the floor around him in the picture. Slow motion if
   the phone has it: "gather" and "rear" each take about a third of a second
   or less.
5. **Your hands**: kneel beside him, one open hand a few centimetres behind
   his back at shoulder height, the other beside him. If he starts to go,
   catch him; do not push.
6. Stand him up (B6), let him settle, press **A1** once and let it play.
   Watch for:
   - the crouch: are the hind feet under the knees?
   - the settle: does the tail tip touch the floor, under his middle?
   - "rear": does he stand on the hind feet and the tail for the second, or
     sink back toward the floor (the hind servos giving way), or tip
     backward?
   - the stretch and the two bats; the way down; does he end standing?
7. Any key brings him down. **C7** stops him and freezes him there.
8. Afterwards, with the network cable in:

   ```
   kilo runs --host kilo.local --fetch last
   ```

   It keeps the recording in `~/kilo-logs/` and prints, step by step, the
   pitch the model predicted against what he did, and which guard stopped
   him, if one did.
9. Tell me what you saw, and keep the video.

**If something goes wrong**

- `A1 (0x42, none): ignored`: the kernel was built without the key (step 1).
- `rear_up failed: ...`: the engine found no move that passes its checks
  (the log says why); nothing moved.
- `off the path in rear`: he did not get as high as the model says.
- `roll ... past 9.0`: he leaned too far. Which side, and did the tail tip
  touch the floor off his middle?

## 5. What boots 20, 21, 22 and 25 taught (2026-12-01 to 2026-12-04)

**Boot 25** (the move of boot 22's evening, three plays; recorded;
`docs/rear-up-trick-results.md`). The owner: it looks really good; the hind
feet start too far back. Every play crouched on the model's path (+17.6
against +18.0), dipped to +14 in "tall" and then fell back onto his rear at
160 to 230 degrees a second, to +43..45, and sat there at +42..43 (the model:
+30.3). The path watch stopped the first two as "up" began ("off the path in
tall: nose up 42.8, the model 30.3"); the third went on, rose at 128 degrees a
second in "up" (the rate guard fired) and sat still at +59.6 for a second
(the model: +52.1) before the way down. So he sat 13 degrees further back in
"tall" and 8 at the top than the model said, the same direction as boot 22
(8 degrees in "tall"). Which contact was wrong: the hind feet's position and
the tail cannot do it (the tail was off the floor by 39 mm, and nothing in
the hind legs' pose lets him sit lower); the rear corners can: 24 mm higher
than the battery's underside, the model puts boot 25's "tall" at +39.6 (on the
hind servos' housings) and the top at +59.8, and boot 22's "tall" on the trick
dynamics at +38.8 (recorded +38.8). The same 24 mm, from two boots and two
tail positions, so it went into the model ([model.outline] `haunch_z_mm`).
The 3 degrees left in "tall" are the hind servos' housings: the model's ball
of 23 mm about each shoulder axle (fitted to how he rolls on the floor) stops
him at +39.6; a ball of 18 mm or less would put him at +42.8, but that is not
changed here, as it would move the rolling fits. Inferred, not seen: nobody
looked under him to see what touched.

**The tail** (the owner's report, 2026-12-04): sitting, his tail tip lies on
**his left**. SIT turns it to -60, so -60 swings it left: [model.tail] `sign`
-1, and the side boot 22's roll needed. The model still has +1 (changing it
breaks the posture planner's REST to STAND, which needs its own look); the
rear-up keeps the tail off the floor, so it does not depend on it.

**Boot 22** (the morning's version of this move, twice; no video;
`docs/rear-up-trick-results.md`). Recorded: the crouch followed the model
within half a degree; in "tall" the nose dipped to +14 and then rose at 170 to
180 degrees a second to +38 or +39 (the model: +30); the moment it got there
he rolled to his right, the roll guard stopped him at -12.6 and -13.6, and he
ended sitting, level. The nose never sank back. Inferred, not seen: the
fall back onto his rear in "tall" took him past where the model's haunches
stop him, onto the tip of the tail, which at -60 is off to one side; propped
up on that side behind, he rolled to the other. The trick dynamics roll him
right only when the tail's tip is on his left and the rear corners sit 24 mm
higher than the model has them (`python -m kilo.measure.hold`); the body
model itself does not roll him at all. Neither number is measured, so they
are not in the model; the move no longer depends on them: the tail is kept
off the floor.

Recorded (`docs/rear-up-trick-results.md` has the numbers and the video
frames): both designs that rose on the hind feet and the tail lifted him to
within 2 degrees of the model's first pose on the tripod, and both times the
hind legs then gave way: the hips went down while the hind shoulders were
told to lift them, the nose fell back to where he had sat on his folded legs
(11 to 12 degrees), and the front knees landed on the floor. On boot 21's
video the hind feet and the tail tip stay where they were: the body turns
nose down about the tail tip, so it is the legs folding, not a tip forward.
The battery stayed above 7.7 V and the board cut no command.

By the model with the servo load, the hind shoulders carried 1.27 to 1.42 kg
cm in those poses (the hind feet 80 to 90 mm in front of the hips), and the
time from the move that loaded them to the legs giving way was the same, 1.0
s, in all seven plays. With that the model predicts all seven recordings'
nose up within 1.9 degrees rms from the paws folding to the stop (without
it: 5.4; `python -m kilo.measure.hold`).

What the model still gets wrong: in the old "back" and "paws" poses the
video shows the front knees on the floor; the model has them 16 to 19 mm up.
So the load there (1.3 to 1.4 kg cm by the model) was in truth shared with
the front knees, which is why those poses held. Nothing in the new move
rests on that.

## 6. Where it lives

- `kernel/mind/engine/rest.h`, `rest.cpp`: the servo load (`leg_load`,
  `worst_load`, and `Along`'s `load_hi`, `load_joint`, `over_frac()` for any
  move followed with `follow()`).
- `kernel/mind/engine/rear.h`, `rear.cpp`: the move, made from the model a
  slice at a time.
- `kernel/mind/tricks/model.h`, `player.cpp`: the path watch, the roll and
  rate guards, the landing, the log lines; `kernel/mind/remote/remote.cpp`:
  A1 and the loads log line.
- `kernel/host/engine_judge.cpp`: `engine-judge --trick rear` prints the
  move, the top and the loads; `--rest A0 .. A10 [--from P]` where any pose
  rests and what each servo carries; `--tripod` the old tripod's numbers.
- `mind/kilo/measure/hold.py`: the servo load against the recordings, and
  boots 22 and 25 replayed on the trick dynamics (`boot22`, `boot25`) and
  boot 25's poses on the rest finder (`b25_static`).
- Tests: `kernel/host/tests/test_engine.cpp` (the loads, the move),
  `test_remote.cpp` (A1, the keys, the landing, the guards),
  `test_record.cpp` (the recording); `mind/tests/test_engine_rear.py` (the
  move on the trick dynamics at every corner of what the recordings allow,
  the stops, boots 20, 21, 22 and 25 against the model;
  `mind/tests/fixtures/rear_up_2026_12_02_b22.json` and
  `rear_up_2026_12_04_b25.json` hold boot 22's and 25's numbers).
