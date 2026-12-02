# Getting up after a fall: the righting experiment (B1)

**Short answer (2026-12-01).** B1 now plays the **pop**: the old
firmware's get-up (rc), the one move ever seen to get Kilo up, remade by
the mind from the body model each time, with one change that the
recordings point to: the last part, putting his feet down, waits until his
tilt sensor says he is over his side. It replaces the slow kick of boots
16 and 19, which turned him about 32 degrees and stopped dead every time.
Up to three different tries, then he goes limp. It is still an
experiment, off unless you build it in, and **nothing of it has been tried
on Kilo yet**: the evidence is the old recordings and a simulator fitted
to them (docs/righting-results.md, 2026-12-01). The next step is a session
on a blanket ("Trying it", below).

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
  Kilo lying on the floor (`mind/kilo/tricks/righting.py`). Its shape of
  his back and head is guessed, then fitted to the recordings.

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
mirrored for the left.

1. **Wind-up** (rc's first pose, 0.2 seconds, then held 0.6): legs to the
   standing angles, the right legs drawn the other way first (front leg
   back, hind leg forward: more for a bigger wind-up, a longer throw), the
   right hind knee folded, the head tucked and turned 30
   degrees to his left. From a side this rolls him onto his back, as rc
   did. Then the mind waits until he lies still (at most half a second
   more).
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
- on his back (within 60 degrees of it): over the side with the better
  record. Kilo gets up over his right side much more often than over his
  left: 4 tries of 4 against 1 of 4 on the floor so far (`[model.getup]` in
  `protocol/spec.toml`, measured). Only when the two records are even does
  he go over the side he leans to (the old rule: on boot 20 a 3-degree lean
  sent try 1 over his left, and it stalled).

Try 2 over the other side, full wind-up. Try 3 over whichever side got him
closer, with rc's own wind-up. Then limp. Each try is logged with how close
it got him, and after each one the log has the running record, the model's
and this boot's together:

    intent: get-up record: over his left 1 of 4 up, his right 5 of 5 (this boot 0/0, 1/1; [model.getup] 1/4, 4/4)

After a session, the boot's tries go into `[model.getup]` (Claude does this
with you from the log), so the record, and the side he tries first, follow
what he really does.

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
  with Kilo's calibration (checked each time the move is made).
- The head kept clear of the front legs, in every pose and on the way
  between them (2.7 millimetres at the closest, with the head's size an
  estimate).
- The throw no faster than the body's own safety limit for any servo (10
  degrees every 20 milliseconds); rc did this move routinely on this
  hardware.
- Servo load in the simulator at most 1.6 kg cm (the stall is thought to be
  about 3).
- **Any other key stops it** (the legs go to standing, then the fall reflex
  lays him down and lets go). Or pick him up.
- At most three tries per press of B1, then limp, a log line
  `righting gave up: he is left LIMP on the floor, he needs a hand`, and
  three quick red flashes.

## How it is switched on

1. A kernel built with `KILO_RIGHTING=1`. Without it B1 does nothing but
   log that the experiment is not built in (three quick purple flashes:
   refused).
2. B1 acts only when he is on a side or his back (else refused, purple
   flashes). Nose or tail down: nothing.
3. The eyes (`docs/signals.md`): white, blinking slowly, while it works;
   then three quick green flashes if he is on his feet, three quick red
   ones if he gave up.

## Trying it (on a blanket; no step is timed)

Before: a charged battery; a folded blanket or rug with a hand's width of
room all round. Stop any time with B6 or A7, or by picking him up. If a
leg is caught under him or a servo buzzes loudly, pick him up at once.

1. Build and write the card, on the laptop, with the card in:

   ```
   make mount
   kilo card /mnt/e KILO_RIGHTING=1 KILO_INTENT=1 KILO_RECORD_SAVE=1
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

## Measuring him (makes the simulator better; Kilo switched off)

With a ruler: lying on his back, how high the highest point of the head is
above the line through the shoulder axles with the head tucked and with it
straight; the head's length from the neck and its width; lying on his
side, what touches at the top (the Pi's corner? a connector?). Write them
in docs/righting-results.md. Photos from the side and the front with a
ruler in each do as well.

## Where things are

- The move: `kernel/mind/engine/pop.h` and `.cpp` (the poses, the checks,
  the plan for each try). The waits: `TrickGate` in
  `kernel/mind/tricks/model.h`, played by `kernel/mind/tricks/player.cpp`.
  The tries: `kernel/mind/intent/intent.cpp` (the Right step).
- The simulator: `mind/kilo/tricks/righting.py` (`--pop` plays the move on
  the fitted variants, `--fit N` refits them; `lying_fit.json` the fit),
  `mind/kilo/tricks/dynamics.py` (the physics, with the gates).
- The laptop's view of the move: `engine-judge --trick pop`
  (`kernel/host/engine_judge.cpp`), read by `kilo.engine.pop()`.
- Tests: `kernel/host/tests/test_engine.cpp` (the move),
  `test_tricks.cpp` (the gates), `mind/tests/test_righting.py` (the fit and
  the move in the simulator), `kernel/host/test.sh` "righting" (B1 against
  the real body logic on the laptop: caught past his side and standing;
  three different tries, then limp).
