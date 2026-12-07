# Rear-up: sitting up on the haunches (A1)

Kilo crouches with his hind feet under his knees, pushes his chest up with
straight front legs and sits back onto his rear, and then, in one quick move,
folds his front paws up and sits up on his haunches (the rear corners of his
underside), his hind feet in front of them, like a cat sitting up; his tail is
swung far to one side, off the floor. He holds there, looks left and right,
bats the air once with his left paw, and comes down the way he went up, ending
sitting. One key starts it: **A1** (column A, the bottom row). Any key brings
him down.

**The stand on the hind feet and the tail (2026-12-06): it plays (not yet run on Kilo).**
The owner after boot 27: "the rear up trick does well, but he sits on his
haunches. He should try to stand up after that! Rotate his rear hips and
knees to get as much height as possible, and move the tail in to support.
The whole point is that he sees something he wants high up, gathers himself
and reaches up and stretches out to bat at it!", and "that's the idea behind
using the knees and hips. To spread out the load." The engine now plans it
every time A1 is pressed (`engine/rear.h`, "The stand"), after the top on the
haunches:

- **tail_in**: on the haunches the tail swings in as far as its tip stays
  25 mm off the floor (-90 by the model, from -100).
- **gather**: the tail swings in straight back under him (servo 0) while the
  hind legs fold a little; he leans forward onto his hind feet and the tail
  tip, the haunches off the floor (the model: down to about 39 nose up).
- **rise**: the hind hips and knees open to the stand, held 1 s; there he
  looks left and right and bats the air with one paw and then the other.
- **the way down**: back to the gather pose, onto the haunches (the tail out
  aside again), tall, SIT.

The stand is the highest the model allows: every hind shoulder and knee
angle (5 degree steps) whose rest is on the hind feet and the tail tip
alone, the centre of mass at least 8 mm inside, at most 57 nose up, every
hind servo under what it holds (0.9 kg cm); the highest by the front paws
(to 5 mm), and of those the one whose larger hind load (shoulder or knee) is
the least, so the hip and the knee share the load as evenly as that height
allows. What limits the height is the legs' length and the steepness (57 nose
up, under the 60 the rear-up never passes): the loads at the top are well
under what the servos hold. By the model:

| | On the haunches | On the hind feet and the tail |
|---|---|---|
| nose up | 51.6 | 56.8 |
| front paws above the floor | 153 mm | 229 mm (76 mm higher) |
| hind shoulder axles above the floor | 23 mm | 87 mm |
| the stand's hind legs (shoulder, knee) | - | 40, -110 |
| each hind shoulder (hip) servo | 0.77 kg cm | 0.71 |
| each hind knee servo | 0.34 kg cm | 0.48 |
| the tail servo | - | 0.001 kg cm: the tip's push goes through its shaft (the tail tip carries 52 g of his 358) |
| the most on the way (any servo) | 1.08 (in "tall") | 1.08 in "tall"; 1.01 on the gather (legs -30/-30, 39.4 nose up) |

**The time past what a servo holds.** Leaning forward onto the hind feet and
the tail at about 39 nose up loads each hind shoulder to about 1.0 kg cm, past
the 0.9 it holds, until the rise has him higher. By the model the way up
spends 412 ms past 0.9 kg cm in all (tall's 74 and the gather's and rise's),
and the way down 344 ms. The rear-up keeps to the rule every move has: a servo
past what it holds for at most the model's `hold_over_s`, the 1.0 s the
recordings say a servo holds that much (section 2); the player logs the
predicted load at the start, with the OVERLOAD warning if a move ever predicts
more. (Until 2026-12-06 the rear-up had a stricter rule of its own, 30 % of
that; under it no stand was made: removed, one rule for every move.) If the
model's own limits refuse every stand (the servos past what they hold too
long, a topple, the steepness), the top stays on the haunches and the engine
logs why (`rear_up stand not made: ...`). The battery the rear-up needs comes
from its predicted peak, 1.08 kg cm in "tall", as before: 7494 mV.

**The tail as a support, honestly.** At servo 0 the tail points straight
back under him and the model has the floor's push through its servo's shaft:
the tail servo holds next to nothing, whatever the tip carries. What the
tail's plastic and its mount take is not measured, and the share the tip
carries comes from the load model's guess (the tip half as stiff as a foot).
The tail's sign ([model.tail] sign, which the owner's report contradicts)
does not matter at 0; it does on the way in from the side (-90 to 0), where
the tip is kept off the floor until the gather.

**The way down drops him at the end, by the model too.** Boot 27 ended 15
degrees above the model in "sit" and the body's own SIT then took him from
56.6 to 27.2 nose up in a tenth of a second. The model shows the same: from
"tall" every way to SIT tried (straight, the front legs first, the hind legs
first, through the crouch) rocks him back further on his haunches (to about
54 nose up, the front feet off the floor) and then forward onto his front
feet, a topple of 52 mm. The engine now logs it at the start (`rear_up way
down (the model): the largest topple 52 mm, in sit`), "sit" is slower and
held so that the trick ends where the model has him, but a way down without
the topple is not found yet: with the stand it is the same 52 mm, in "sit".

**What changed after boot 25 (2026-12-04).** The owner: "The rear up trick is
looking really good. But the rear feet start too far back. Should be directly
under the knees." All three plays were stopped by the Pi's watch, although
nothing went wrong: he sat back 13 degrees further in "tall" than the model
said, and 8 further at the top (section 5). Now:

- **The crouch** is found by a search on the model, as "tall" and the top
  are: the hind feet under the knees (within 5 mm along the floor; boot 25's
  were 50 mm behind them, the shins nearly flat on the floor), on all four
  feet, the rear as low as that allows. Then "tall" is found from the
  crouch.
- **The model**: the rear corners of his underside are 24 mm higher than the
  battery's underside, where the model had them ([model.outline]
  `haunch_z_mm`, fitted to boots 22 and 25: section 5). What he sits back
  onto in "tall" is then, by the model, the housings of his hind shoulder
  servos (the model's "hip balls", fitted to how he rolls on the floor); they
  are now allowed to carry him in this move.
- **The rate guard** allows the rise the plan itself asks for: 90 degrees a
  second past the fastest rise the path plans (section 3).
- The tail goes a little further aside (-100 instead of -90), to keep its tip
  25 mm off the floor on the corrected model.

**This version has not run on Kilo yet.** Every number below is from the
model (simulation) unless it says "recorded".

Words used below:

- **Pitch**: how far Kilo's body is tilted nose up. **Nose up** numbers are
  what TELEMETRY (the board's report, 25 times a second) and `kilo log
  trick` show; it reads about 2 degrees nose down when he stands level.
- **Roll**: how far he leans to one side; + means his left side is down.
- **Centre of mass**: the point where his weight balances.
- **Haunches**: the two rear corners of his underside (the frame under the
  hind shoulders).
- **Servo**: the motor in each joint.
- **kg cm**: how hard a servo is working: the weight on its foot times the
  foot's distance in front of (or behind) the joint, measured along the
  floor. 1 kg cm is 100 g pushing 10 cm from the joint.
- **Margin**: how far the centre of mass is inside what carries him. While
  it is inside, he stays up; past the edge he tips over that edge.
- **Guard**: a check the Pi makes while the move plays; when it fails he
  comes down (section 3).

## 1. What he does

At the remote's tempo, about 10.2 seconds in all, with the stand on the hind
feet and the tail (Kilo's model, 2026-12-06). The pitch numbers are the
model's TELEMETRY nose up at the end of each step; "most load" is the most
any leg servo carries during the step, by the model.

| # | Step | What you see | Nose up | Most load (kg cm) | Ends at |
|---|---|---|---|---|---|
| 0 | look | the head comes up; nothing else moves | -2 | 0.24 | 0.3 s |
| 1 | crouch | slowly: the hind legs fold, each hind foot right under its knee, his rear comes down a little; the tail swings far aside, its tip off the floor | +11 | 0.60 | 2.1 s |
| 2 | tall | the front legs straighten and push the chest up; he sits back onto his rear (by the model the hind servos' housings), the front feet still carrying a fifth of him | +37 | 1.08 for an instant | 2.7 s |
| 3 | up | in 0.28 s: the paws fold up, the hind legs open a little, he sits up on his rear and hind feet | +51 | 0.90 | 2.9 s |
| 4 | tail_in | on the haunches the tail swings in, its tip still off the floor | +51 | 0.77 | 3.3 s |
| 5 | gather | quickly: the tail swings under him and the hind legs fold; he leans forward onto his hind feet and the tail tip | +39 | 1.01 | 3.6 s |
| 6 | rise | the hind hips and knees open: he stands on the hind feet and the tail tip, the paws 229 mm up; held 1 s | +57 | 0.94 on the way, 0.71 held | 4.9 s |
| 7-9 | look_l, look_r, look | the head turns left, right, back | +57 | 0.71 | 6.8 s |
| 10-13 | bat_l, unbat, bat_r, unbat | each front paw bats up and out once | +57 | 0.71 | 8.1 s |
| 14 | lower | back to the gather pose | +39 | 0.94 | 8.3 s |
| 15 | haunches | onto the haunches, the tail out aside again | +52 | 1.01 | 8.6 s |
| 16 | down | in 0.28 s: the paws come down to the floor, the hind legs back to "tall" | +37 | 0.90 | 8.9 s |
| 17 | sit | SIT, at the slow pace, held 0.2 s (at its end he rocks forward off the haunches onto his front feet: "The way down drops him" above) | +26 | 0.88 | 10.2 s |

When the model refuses the stand, steps 4-15 are instead "up" held 1 s on the
haunches (+51), the looks and one bat with the left paw there, and the same
"down" and "sit" (about 8.1 s in all).

**The hind feet** (the model, along the floor): in the crouch 2 mm behind the
knees (boot 25's crouch: 50 mm behind them); in "tall" 35 mm in front of
them, as he has sat back over them; the crouch's hind shoulders carry 0.60
kg cm each and its knees almost nothing (an upright shin turns no knee).

**At the top** (the model): TELEMETRY 51 nose up, the front paws 100 mm off
the floor; his weight on the hind feet and his rear (the hind servos'
housings, by the model; each hind shoulder 0.77 kg cm, each hind knee 0.34);
the centre of mass 31 mm inside what carries him; the tail tip 31 mm or more
off the floor.

**The sit back in "tall" is a short fall.** The centre of mass passes behind
the hind feet before his rear reaches the floor, so for the last part of
"tall" he tips back onto it by himself (the model: a drop of 22 mm at the
rear, at most 25 allowed). On boot 25 that came at 160 to 230 degrees a
second (boot 22: 170 to 180) and he took it without harm. From a crouch with
the feet under the knees no "tall" gets him onto his rear without it (every
pose tried, 2026-12-04: 21 mm or more); the search takes the least loaded one
whose fall is at most 25 mm. What made it a problem on boot 22 was what
touched the floor behind him, which is now only his rear.

**Why this shape, and not rising on the hind legs.** A hind shoulder servo
has to hold his weight times how far the centre of mass is in front of the
hips, however the legs are folded, whenever nothing in front of the hips is
on the floor. The tail or the haunches behind the hips cannot help; they add
to it. So the hind servos work least when the body is tipped up far enough
that the centre of mass is nearly over the hips: about 1.3 kg cm each at 11
degrees nose up, 1.1 at 30, 0.9 at 45, 0.6 at 60. The old design lifted him
with the hind legs from 11 degrees, the hind feet 80 to 90 mm in front of
the hips: the worst place to start. Now the front legs carry him as high as
they reach (about 30 degrees), and the hind legs take over only from there,
quickly, up to where they hold less than they can for as long as needed.

**Why 51 degrees.** The engine tries every hind leg pose (5 degree steps)
with the paws folded and takes the highest rest on his rear and hind feet
whose servos all stay under what they hold (`hold_kgcm`, section 2) with the
centre of mass at least 8 mm inside, up to the height asked (52 unless
something asks otherwise, `RearGoal.pitch_max`, at most 60), and of those the
first that "up" gets him to from "tall" on his rear alone, without a topple.
Boot 25's third play sat still at +59.6 for a second, and the corrected model
puts that pose at +59.8; the top stays at 52 until a play shows the new one
holds. It is worked out again from the model each time, so a better-measured
model changes it by itself.

**The honest limit.** Sitting back onto his rear in "tall" loads the hind
shoulders past what they hold for an instant (1.08 kg cm, by the model): that
is the geometry of his body, not of the move. The design spends as little
time past `hold_kgcm` as the servos can move: 0.07 s on the way up and none
on the way down by the model (boot 25's design: 0.16 and 0.28), against the
1.0 s the recordings say they hold that much (section 2).

## 2. The model, and what is checked before he moves

**The servo load** (`kernel/mind/engine/rest.h`: `leg_load`, `worst_load`).
For any pose, wherever he rests (the feet, knees, haunches, belly, the hind
servos' housings and tail tip that touch the floor), the model shares his
weight (358 g) among the
contacts as if each were a spring of the same stiffness under a rigid body
(the tail half as stiff: a thin stick; anything within 3 mm of the floor
shares too, as the legs give that much). Each leg servo's load is its
foot's share times the foot's distance from the joint along the floor.

**What a servo holds** (`protocol/spec.toml` [model.servo]):

- `hold_kgcm` = **0.9**: what a leg servo holds for as long as it is asked.
  An estimate: STAND (0.47) and SIT (0.23) hold for ever; nothing between
  0.5 and 1.2 has been held for long on the floor. The servo's maker and
  stall torque are not in any of our documents.
- `hold_over_s` = **1.0 s**: past `hold_kgcm` a servo holds this long, then
  gives way: the joint folds back against what it is told until something
  else (on boot 21, the front knees) takes the weight. Fitted to the seven
  recorded plays of boots 20 and 21 (section 5).

**Checked before he moves.** Every move of the whole trick is followed by
the rest finder (a sample every 2 degrees of joint movement): only the
feet, knees, haunches, belly, the hind servos' housings and tail may touch;
the crouch's hind feet within 5 mm of under the knees; the sit back in "tall"
a fall of at most 25 mm; "up" on his rear alone, no topple; no leg servo past
1.35 x
`hold_kgcm` anywhere (1.2 kg cm: the old design failed at 1.27 to 1.30);
past `hold_kgcm` for at most 0.3 s on the way up and again on the way down;
at the top the centre of mass 8 mm inside, the paws 15 mm off the floor,
the head 3 mm clear of the front legs, every joint inside what its servo
reaches; the bat only if all that still holds with the left paw out; the
tail tip at least 25 mm off the floor at every sample from the crouch on
(the rear may sit lower than the model has it: boot 22); every move long
enough that its fastest moment (the cosine ease's, 1.57 times its average
speed) stays inside the body's speed limit of 10 degrees a tick, so the body
plays it as planned. Every way a stop could take him down is followed too:
none may tip his nose up more than 4 degrees past where it starts, the end,
or the top, nor bring the tail tip near the floor.

## 3. While he moves: the guards and the way down

The board plays the poses; the Pi watches every report from it:

- **The path.** From "up" on, the Pi knows the nose-up pitch the model
  predicts for every moment (0.12 s late, as the servos are). If what Kilo
  reports is more than **12 degrees** off it three reports in a row, he
  comes down: `off the path in up: nose up 30.2 deg, the model 52.1 (band
  12.0)`. (12 since boot 22, which came out of "tall" 8 degrees ahead of
  the path: being ahead there is the fall back onto his rear, not a fault.) (Before "up" the path is not watched: on the way to "tall" he dips
  and then falls back onto his haunches, which the path, a straight line
  between the steps' ends, does not follow: on boot 22 the nose dipped to
  +14 and then rose at 170 degrees a second.)
- **The roll**: past **9 degrees** two reports in a row: down. (The model
  predicts him level all the way, so this is the same as "9 degrees off the
  model". On boot 22 it caught both rolls at -12.6 and -13.6 and he ended
  sitting.)
- **Going over backward**: the nose rising more than **90 degrees a
  second** faster than the path itself plans to rise (the cosine ease's
  peak of its quickest watched move, "up": 80 deg/s by the model, so the
  guard is 170), or more than 10 degrees past the top's pitch: down at once.
  (Boot 25's third play rose at 128 deg/s in "up" against a plan of 122,
  the guard then 90, and then sat still at the top: rising as planned is
  not going over backward.)
- **A key that moves him** (B6, A7, a walk key, another trick key) and
  **C7**: down. A1 again changes nothing: the rear-up goes on (since
  2026-12-06: one press is one action; boots 26 and 27 had a second press,
  queued while a trick was made, stop it the moment it started).

**The way down.** Before "up" a stop is a straight move to SIT over 1.8 s.
From "up" on it is the planned way down: the paws to the floor and back to
"tall", then SIT. Either way the nose goes down, forward, onto his feet.
One catch, seen on boot 22: the Pi sends each step's end pose 3 ticks (60
ms) before the step begins, so a stop in the last 60 ms of "tall" finds "up"
already sent; the body plays "up" to its end and only then the way down
(both plays: the paws folded and the hind legs opened after the guard had
fired, and the roll went on to -22 before he came down).

**What it logs.** When it starts: `rear_up started: up to 51.4 deg nose up
(the model), 7 s` and `rear_up loads (the model): at most 1.08 kg cm (hind
shoulders, in tall); 74 ms past 0.90 on the way up, 0 ms down`. Every 0.2
s: `trick rear_up: 3.21 s up: nose up +50.1 (model +51.4), roll +1.2, ...`;
the guard that stopped it; `landing: from up the planned way down`. The
recording keeps each step's name and predicted pitch.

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
   below about 7.5 V at rest, the voltage its predicted servo load of 1.08 kg
   cm needs, with three quick orange flashes of the eyes); foam
   or folded cardboard over the Pi; the tail firmly on its servo.
3. **The camera**: this time from **behind**, level with his hips, about a
   metre away, the whole of him and the floor around him in the picture: the
   question now is a lean to one side. Slow motion if the phone has it: the
   rock back in "tall" and "up" each take about a quarter of a second.
   (Boot 22 had no video; boot 21's was from his left side.)
4. **Your hands**: kneel beside him, one open hand a few centimetres behind
   his back at shoulder height, the other beside him. If he starts to go,
   catch him; do not push.
5. Stand him up (B6), let him settle, press **A1** once and let it play.
   Watch for:
   - the crouch: are the hind feet under the knees now (seen from the side)?
   - the push up onto straight front legs ("tall") and the sit back;
   - whether, at "up", he **sits up on his haunches and stays there** for
     the second at the top, or sinks forward onto his paws (the hind legs
     giving way: then the model's `hold_kgcm` is too high);
   - the tail: it should swing far out to one side in the crouch and stay
     clear of the floor all the way; **which side** is it on (his left or
     his right, seen from behind)?
   - a lean to one side, and which side;
   - the head turning, the left paw batting once; the way down.
6. Any key brings him down. **C7** stops him and freezes him there sitting.
7. Afterwards, with the network cable in:

   ```
   kilo runs --host kilo.local --fetch last
   ```

   It keeps the recording in `~/kilo-logs/` and prints, step by step, the
   pitch the model predicted against what he did, and which guard stopped
   him, if one did.
8. Tell me what you saw, and keep the video: a failure is as useful as a
   success.

**If something goes wrong**

- `A1 (0x42, none): ignored`: the kernel was built without the key (step 1).
- `rear_up failed: ...`: the engine found no move that passes its checks
  (the log says why); nothing moved.
- `off the path in up`: he did not get as high as the model says. If the
  video shows him sinking forward after a moment at the top, the hind
  servos gave way: tell me how long he stayed up.
- `roll ... past 9.0`: he leaned too far (TELEMETRY's roll below 0: his
  right side down). Which side was the tail on, and did anything at his
  rear touch the floor on one side first?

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
