# Getting up after a fall: righting (by himself, and B1)

**Since 2026-12-04 he does it by himself.** You said after boot 25 that
the righting works reliably and can be automatic, so it is standard now:
no build switch (`KILO_RIGHTING` is gone). Lying still on a side or his
back for 2 seconds, he gets up with the same move B1 plays ("When he gets
up by himself", below); B1 still asks for it by hand. It is the mind's
move, planned on the body model, watched and logged like any other; the
board has no get-up of its own and gets none.

**Short answer (2026-12-01).** B1 now plays the **pop**: the old
firmware's get-up (rc), the one move ever seen to get Kilo up, remade by
the mind from the body model each time, with one change that the
recordings point to: the last part, putting his feet down, waits until his
tilt sensor says he is over his side. It replaces the slow kick of boots
16 and 19, which turned him about 32 degrees and stopped dead every time.
Up to three different tries, then he goes limp. Two tries were played on Kilo
(boot 20: over his left he stalled at his side, over his right he got up);
everything since is simulation. Since 2026-12-02 it is made like every
other move, from the one body model: where he lies, each pose's attitude,
the servo load, the watch, all from `[model]` in `protocol/spec.toml`,
and the laptop's simulator of the throw uses the same numbers (no
separate fit file). The next step is a session on a blanket ("Trying it",
below).

## Words used here

- **rc**: the getting-up move of the original Petoi firmware ("recover"),
  three poses in about 1.8 seconds; deleted from Kilo's body on 2026-11-22.
  Its recordings are what this is built on.
- **The pop**: the mind's version of it (`kernel/mind/engine/pop.h`). Your
  word for what rc did: "He would push his legs back very fast,
  'popping' himself back over."
- **Roll angle**: how far he is turned about his long axis: 0 upright on
  his feet, 90 on a side, 180 on his back.
- **Wind-up, throw, catch**: the pop's three parts (below).
- **Gate**: a wait inside a move. The mind holds the next part back until
  the tilt sensor (the IMU) says the time is right, or a time limit runs
  out.
- **The fall reflex**: when Kilo tips past 75 degrees, his body (the
  NyBoard) takes his legs, lays him down (the resting pose) and lets the
  legs go limp 2 seconds later. It does not get him up. The pop takes the
  legs from it.
- **The simulator**: the laptop program that plays a move on a made-up
  Kilo lying on the floor (`mind/kilo/tricks/righting.py`), with the
  momentum of the throw. Every number it uses is the body model's; the
  shape of his back, sides and head as he rolls on them was fitted to the
  recorded get-ups (2026-12-01) and is in the model, each number marked
  "fitted" with where it came from.

## What the recordings say

Read from the flight recordings; details in docs/righting-results.md.

1. **rc got him up 4 times in 6 on the floor.** Every time it went the
   same way: the first pose (legs to standing, head tucked) rolled him
   onto his back, from a side too (3 of 3). The second pose is the throw:
   the legs of one side swing as fast as the servos go to lie flat along
   his body, the other side's legs point straight up, the head comes up
   from tucked while turned. He turned about 20 degrees at once, paused
   for a twentieth of a second, then rolled steadily over that side at 150
   to 400 degrees a second. The third pose (standing) put his feet down.
2. **What separated the two failures**: when the feet came down (0.6
   seconds after the throw, a fixed time in rc), the four that worked had
   rolled at or past his side; the two that failed were still 10 to 20
   degrees short of it. Their feet met the floor too early, he got 50 to
   74 degrees from upright and fell back. How fast he was rolling at his
   side was the same in both. Six tries is few: this is a strong hint,
   not proof.
3. **The slow kick (boots 16 and 19, 9 tries)** pushed the feet of one
   side into the floor beyond his back. It turned him 31 to 33 degrees,
   and he stopped dead within a twentieth of a second, propped on those
   legs, then rolled back when they folded. It never carried any speed.

## The move

All from the body model each time it is asked; "over his right side" here,
mirrored for the left. Mirrored, every angle is what the LEFT leg's servo
reaches, worked out from Kilo's calibration (the servo zero of each joint,
`[model.servo]` in `protocol/spec.toml`): over his left the hind leg's
throw stops at 91 degrees, where the right one reaches 97, because the left
hind shoulder's servo (joint 11, zero 82) runs out of travel there; the
front leg goes to 99, where the right one stops at 90.

1. **Wind-up** (rc's first pose, 0.2 seconds, then held 0.6): legs to the
   standing angles, the right legs drawn the other way first (front leg
   back, hind leg forward: more for a bigger wind-up, a longer throw), the
   right hind knee folded, the head tucked and turned 30
   degrees to his left. From a side this rolls him onto his back, as rc
   did. Then the mind waits until he lies still (at most half a second
   more). For the last 0.3 seconds of the hold it compares the tilt
   sensor with where the model says he lies: more than 20 degrees off,
   the try stops before the throw (the throw is planned from his back),
   and the next try starts from where he is.
2. **Throw** (rc's second pose, about a quarter of a second: as fast as
   the body lets a servo turn): the right legs flat along his body, as far
   as their servos reach (front forward, hind back); the left legs
   straight up; the head comes up level and turns further left (62
   degrees). Then the mind **holds this pose** until the tilt sensor says
   he will be within 85 degrees of upright (just past his right side) by
   the time the feet can move (it allows for the servos' dead time and
   the sensor's delay), or he stops turning, or 0.8 seconds pass.
3. **Catch** (rc's third pose, 0.36 seconds): the standing pose, the head
   a little up. He should land on his feet.

**The three tries.** Try 1, full wind-up:

- lying on a side (at least 60 degrees off his back, as the state
  estimate says ON_LEFT_SIDE or ON_RIGHT_SIDE): over that side. It is the
  only throw ever tried from a side, and its first pose rolled him onto his
  back first every time; the other side's has never been tried from there.
- on his back (within 60 degrees of it): over the side whose hind leg
  pushes further, from the calibration: his right (97 degrees against
  91). In the refitted simulator the boot 20 throw over his left (hind
  asked for 97, stopped at 91; front at 90) stalled, and with the left
  hind reaching 97 it got him up (simulation, docs/righting-results.md).
  The floor agrees: he got up over his right side much more often than
  over his left, 4 tries of 4 against 1 of 4 (rc and boot 20,
  docs/righting-results.md). The left throw as now built (front to 99)
  has not been tried on the floor; the simulator gets him up with it
  (2026-12-02 in the results). If the two sides ever push within a degree
  of each other (a servo re-seated or recalibrated), he goes over the side
  he leans to (the old rule).

Try 2 over the other side, full wind-up. Try 3 over whichever side got him
closer, with rc's own wind-up. Then limp. Each try is logged with how close
it got him and whether it got him up:

    intent: get-up try 1 over his right side: up (he is STANDING)

After a session, Claude replays the boot's tries in the simulator
(`--pops` from the recording, then `--check`): where the model and Kilo
part, the model's numbers are what change.

**Why the head matters.** In the fitted simulator, what starts the roll is
the head coming up while turned away from the throwing side: the top of
his head meets the floor off centre and levers that side up; the legs'
throw then carries him over. Without the head's turn, or without the
legs' throw, it fails there. Which way a positive head turn looks has not
been seen: the fit says to his left (every fitted variant), and the move
turns the head that way, away from the legs it throws forward. If it
turned the other way the head would meet the throwing front leg, so the
model is told the direction (`[model.head] pan_sign` in
`protocol/spec.toml`); set it to 0 (not known) or -1 and the mind turns
the head only as far as is safe either way (20 degrees).

## Is it safe

- Every angle inside the joint limits and what each servo really reaches
  with Kilo's calibration (checked each time the move is made, for the
  servo that plays it). The body itself also reports any servo that is
  asked past the end of its travel: before protocol 3.1 it stopped it there
  without a word (that is how the left hind shoulder's 91 went unseen on
  boot 20); now it sets the leg's `limited` bit and sends EVENT
  `JOINT_TRAVEL`, which the log shows as
  `event JOINT_TRAVEL joint 11 asked 5.50 deg past the high end of its servo's travel`
  and `kilo record decode` lists. The mind checks every move before it
  plays it and logs one that asks past the end
  (`intent: the move ... asks joint ... it reaches ...`): the pop never
  does.
- The head kept clear of the front legs, in every pose and on the way
  between them (2.7 millimetres at the closest, with the head's size an
  estimate).
- The throw no faster than the body's own safety limit for any servo (10
  degrees every 20 milliseconds); rc did this move routinely on this
  hardware.
- Servo load: the mind logs the model's most at the start of every try
  (`trick pop: servo load: at most 0.31 kg cm`, without the throw's
  momentum); in the simulator, with it, at most 0.9 kg cm (the stall is
  thought to be about 3).
- **Any other key stops it** (the legs go to standing, then the fall reflex
  lays him down and lets go). Or pick him up.
- At most three tries per lying spell (or press of B1), then limp, a log line
  `righting gave up: he is left LIMP on the floor, he needs a hand (or B1)`, and
  three quick red flashes.

## When he gets up by himself

The mind looks at it on every pass (`Mind::righting_step`,
`kernel/mind/mind.cpp`). He gets up by himself when all of this holds:

- the state estimate says he lies **on a side or his back**
  (ON_LEFT_SIDE, ON_RIGHT_SIDE, ON_BACK), settled, and at least 80 %
  sure of it;
- he has lain there **still as on a floor for 2 seconds**: every turning
  rate under 4 degrees a second and his attitude within 2 degrees of
  where it was when the 2 seconds began. (The estimate's own "still" is
  20 degrees a second; lying on the floor in the recordings of boots 20 to
  25 the largest rate over 2 seconds was mostly 0.2 to 0.8, once 3.7
  degrees a second. A hand holding him moves him more than that: that is
  an inference, not measured);
- more than **10 seconds since the mind started** (the estimate has had
  time to read him);
- **nothing else** has him: no walk, trick, posture move or intent under
  way, no self-measurement (nor one waiting after the second C5), no
  laptop holding control;
- this lying spell's get-up has not been used yet. One spell is from
  lying down until he is up again: after the tries gave up (limp, three
  red flashes), after a key stopped it, or after the battery refused it,
  he stays down until he is up again (a hand, or **B1**, which asks
  again).

He does not get up by himself while carried or held (not still enough),
just after switching on, during the self-measurement, while a laptop
holds control, or nose or tail down (no move for that: given up, limp).

**The battery.** Each try is judged like every key's move (`docs/power.md`,
"A move's battery"): the get-up's predicted servo load (about 0.3 kg cm,
a light move: at least 6600 mV at rest). Too low: no try, the log says
`intent: the get-up refused: battery N mV at rest (needs N for N kg cm)`,
the eyes flash orange three times (refused: the battery), and he stays as
he lies.

**What you see.** The log line `righting: he has lain ON_RIGHT_SIDE and
still for 2004 ms: he gets up by himself (as B1)`, then the same as for B1:
the eyes blink white slowly while it works, three quick green flashes if he
is on his feet, three quick red ones and limp if he gave up. While it
waits it says why once (`righting: he is ON_LEFT_SIDE, not by himself
yet: not lying still (carried or held?)`). The `intents:` metrics line
counts `get_ups=` (tries), `automatic=`, `left_limp=` and
`battery_refused=`.

## B1

B1 asks for the same get-up by hand: when he is on a side or his back
(else refused, purple flashes; nose or tail down: nothing). The eyes as
above.

## Trying it (on a blanket; no step is timed)

(Written for B1 when it was an experiment; since 2026-12-04 he starts by
himself 2 seconds after he lies still, so B1 in step 4 is only needed
after a spell's tries are over.)

Before: a charged battery; a folded blanket or rug with a hand's width of
room all round. Stop any time with B6 or A7, or by picking him up. If a
leg is caught under him or a servo buzzes loudly, pick him up at once.

1. Build and write the card, on the laptop, with the card in:

   ```
   make mount
   kilo card /mnt/e KILO_RECORD_SAVE=1
   ```

2. Card into Kilo, switch on, wait for steady green eyes (a new card
   first updates the body: white for a while, then green).
3. Press **B6**: he stands. Lay him gently **on his back** on the blanket
   and take your hands away. Wait until he has lain down and gone limp.
4. Press **B1** (column B, bottom row). Hands off while his eyes blink
   white. Watch the first part: **which way does his nose turn** as he
   tucks his head, toward the side he then throws himself over, or away
   from it? (Away is what the move expects.)
5. Let all three tries run, or until he is up. Note for each try: did he
   roll over (which side), how far (to his side, past it, onto his feet),
   did his feet come down before or after he was over.
6. Do steps 3 to 5 again on his back twice more, then twice laid on his
   **right side**, then twice on his **left side**.
7. Switch him off, card into the laptop, then:

   ```
   make mount
   kilo card /mnt/e --fetch
   ```

## What to tell Claude

For each B1 press, one line: where he lay, what each try did, how it
ended, anything strained, and the answer to step 4 (nose toward or away
from the throwing side). "Don't know" is fine. The log lines starting
`intent: get-up try` say how close each try came; the recording has the
roll through every try, which is what the simulator is fitted to.

## Measuring him (makes the model better; Kilo switched off)

With a ruler: lying on his back, how high the highest point of the head is
above the line through the shoulder axles with the head tucked and with it
straight; the head's length from the neck and its width; lying on his
side, what touches at the top (the Pi's corner? a connector?). Claude
puts them in `[model.head]` and `[model.outline]`, replacing the fitted
numbers, and runs `--check` again. Photos from the side and the front
with a ruler in each do as well.

## Where things are

- The move: `kernel/mind/engine/pop.h` and `.cpp` (the poses, the checks,
  the plan for each try). The waits: `TrickGate` in
  `kernel/mind/tricks/model.h`, played by `kernel/mind/tricks/player.cpp`.
  The tries: `kernel/mind/intent/intent.cpp` (the Right step).
- The numbers: `[model]` in `protocol/spec.toml` (the shape he lies and
  rolls on and the friction under him in `[model.outline]`, the head in
  `[model.head]`, the centre of mass's height in `[model.correction]`,
  each marked with where it came from).
- The simulator: `mind/kilo/tricks/righting.py` (`--check` holds the model
  to every recorded floor try, `--pop` plays the move from each recorded
  start), `mind/kilo/tricks/dynamics.py` (the physics, with the gates).
- The laptop's view of the move: `engine-judge --trick pop`
  (`kernel/host/engine_judge.cpp`), read by `kilo.engine.pop()`.
- Tests: `kernel/host/tests/test_engine.cpp` (the move, its attitudes and
  load), `test_tricks.cpp` (the gates, the watch), `mind/tests/test_righting.py`
  (the model against the recordings, the move in the simulator),
  `kernel/host/test.sh` "righting" (by himself against
  the real body logic on the laptop: caught past his side and standing;
  three different tries, then limp, and no fourth), `test_intent.cpp`
  `test_automatic_righting` (when it fires and every case it must not).
