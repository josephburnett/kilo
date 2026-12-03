# Intents: what state Kilo is in, and "be standing"

Two things in Kilo's mind (the program on the Pi), from 2026-11-21:

1. **The state estimate. Always on.** The mind keeps an opinion of where
   Kilo is: standing, sitting, resting, on his left or right side, on his
   back, on his nose or tail, moving, or "don't know". It only watches: it
   changes nothing he does. Every time the opinion changes it writes a line
   in the log, so every run on Kilo now tells us how good it is.
2. **Intents. Always on** (a build switch until 2026-12-02; tried on the
   floor in boots 19 to 22). The stand key (B6), the rest key (A7), the
   behaviour's stand, sit and rest, the distance guard's sit and the laptop's
   `kilo posture` are not "send the body this posture". They are "be
   standing", "be resting", "be sitting": the mind looks where Kilo is, picks
   the next move toward that, plays it (a move the engine makes from the
   model, predicted and watched like every move: docs/movement-engine.md),
   looks again where he ended up, and goes on from there.

Remote keys are named by their place on the remote: columns A B C from the
left, rows 1 to 7 from the bottom.

## Words used here

- **State**: one of STANDING, SITTING, RESTING (lying on his belly, legs
  folded, or limp there), ON_LEFT_SIDE, ON_RIGHT_SIDE, ON_BACK, ON_END (nose
  or tail down, near vertical), MOVING (not settled, in a hand, or a walk, a
  trick or a move under way), UNKNOWN (settled, but in no pose the model
  knows: leaning on something, held at an angle).
- **The model**: the one description of Kilo's body in `protocol/spec.toml`
  (docs/architecture.md "One model"): his masses, legs, servos.
- **IMU**: the motion sensor on his board. It says how he is tilted: pitch
  (nose down or up) and roll (leaning left or right), and how fast he turns.
- **Asked**: the posture the mind last asked the body for. The estimate
  uses it as a hint, never as the answer: told to stand and lying on his
  side, the estimate says "on his side".
- **Move**: a short sequence of joint angles that takes him from one
  posture to another, played by the same player as the tricks.
- **Fall reflex**: what the body does by itself when he falls: it holds him,
  lays him down once he is still, and lets the legs go limp. It does not get
  him up; the righting experiment (B1, docs/righting.md) does that.

## How to see what he thinks

In the log (`kilo log --host kilo.local`, or from the card: `kilo card
/mnt/e --fetch`, then the `kilo-card-bN.log` file in `~/kilo-logs/`), lines
like these (the numbers are examples):

```
   0.937 I state: MOVING -> RESTING (pitch +0.0 roll -1.7, asked none, confidence 53)
   5.898 I state: MOVING -> STANDING (pitch +2.4 roll +0.2, asked stand, confidence 90)
  19.340 I state: STANDING -> ON_LEFT_SIDE (pitch +0.0 roll +88.0, asked none, confidence 90)
```

Each line: the state before, the state now, what the IMU read (degrees;
pitch + is nose down, roll + is his right side up), what had been asked, and
a confidence from 0 to 100 (100: exactly what the model predicts for what
was asked; about 50: it fits, but it is not what was asked, or nothing was).

The session's counters (`kilo metrics --host kilo.local`, and at the end of
every saved log) have two lines:

```
state: now=STANDING confidence=90 changes=14 MOVING=7 STANDING=4 RESTING=2 SITTING=1
intents: asked=3 reached=3 gave_up=0 cancelled=0 moves=3 body_postures=0 reflex_waits=0 failed_steps=0
```

The flight recorder gets a mark for each change too, so a recording can be
checked afterwards: `python -m kilo.intent.replay FILE.krec` replays the
estimate over a recording and prints how often it agreed with what Kilo had
been told to hold.

## How it decides

- **Moving**: he is walking or playing a trick, or he has not been still
  (turning slower than 20 degrees a second) for 0.4 seconds.
- **Fallen**, from the tilt alone: rolled 60 to 120 degrees is on a side
  (which one from the sign), past 120 on his back, pitched within 30 degrees
  of vertical on his nose or tail. (The body's own fall reflex trips at 75
  degrees.)
- **Otherwise upright**, and the model says which: for stand, sit and rest
  the model computes how he comes to rest in that posture and what the IMU
  should read:

  | State | The model's IMU reading | Kilo's own, in the recordings | It fits within |
  |---|---|---|---|
  | STANDING | level (pitch 0, roll 0) | 2.4 nose down, 0.2 | 11.9 degrees |
  | SITTING | 28.4 nose up, roll 0 | 25.7 nose up, 2.1 | 11.9 degrees |
  | RESTING | pitch 0, rolled 8.9 (right side down) | 0.7, 1.7 | 11.9 degrees |

  The posture that was asked wins if the reading fits it. If it does not
  fit but another state's does, he is in that other state. If nothing fits:
  UNKNOWN.
- A new answer has to hold for 0.3 seconds before it counts.

**Two limits you should know.**

- **Standing and resting look the same to the IMU.** Both are level. The
  estimate tells them apart only by what was asked (and at power-on by the
  servos being off: then he must be lying). A move that was meant to stand
  him up and left him lying flat would not be noticed.
- **The band is wide (11.9 degrees)** because the model is still off by up
  to 8 degrees for a posture: the model has him resting crooked (its left
  front knee stops short of its angle) where Kilo lies nearly level, and it
  had no IMU offset until 2026-11-22 (now 2.3 degrees nose down and 0.5 of
  roll, docs/model-fit-results.md); the band can come down once the
  replay (`python -m kilo.intent.replay`) is rerun on the new table
  (`MODEL_ERROR_DEG` in `mind/kilo/intent/estimate.py`).

The table is made from the model's own numbers, the one model the tricks
use too.

On every recording we have (2026-11-17 to 21: 37,000 readings with a
posture asked and the body at rest), the estimate named the posture he had
been told to hold every time but three moments of under half a second each,
when he was being handled (`python -m kilo.intent.replay`). The recordings
have him on his side only while you held him there in the calibration
posture; a real fall has not been recorded with the estimate running.

## Who asks

| Who asks | What it becomes |
|---|---|
| **B6** (stand) | "be STANDING": see below |
| **A7** (rest, then sleep) | "be RESTING"; the servos go off a few seconds after he lies still |
| the behaviour runner (A5) asking for stand, sit or rest | the same intents (asked while a trick plays: once it ends) |
| the distance guard sitting him down | "be SITTING" |
| the laptop's `kilo posture stand / sit / rest` | the same intents (the laptop's hold does not cancel them) |
| **C5** (calibration posture; twice: the self-measurement), walking keys, the rear-up (A1) | not intents; they drop one that is still on its way |

There is no sit key on the remote; sitting comes from the behaviour runner
and the guard.

**What "be STANDING" does.**

1. It waits until he is settled (up to 3 seconds) and reads the state.
2. Already standing: it latches STAND. Done.
3. Otherwise it takes the first step toward standing:

   | From | Step |
   |---|---|
   | RESTING | the movement engine's move, worked out from the model when it is asked: the hind legs first, then the front ones |
   | SITTING | the engine's move: every joint at once |
   | servos off (after A7's sleep, or at power-on) | REST first (the body refuses a move with the servos off), 1.5 seconds, then as from RESTING |
   | on a side, on his back, on end | wait for a hand to right him (up to 15 seconds; the body's fall reflex only lays him down). With the righting experiment built in (`KILO_RIGHTING=1`, docs/righting.md): the engine's get-up instead, from a side or his back (a throw over one side, caught on his feet; up to three tries); on end, nothing |
   | UNKNOWN | the body's own change to STAND (the mind does not know his joints, so it has nothing to plan a move from; the body reports the model's attitude for STAND as its reference all the same) |

4. When the step is over and he is settled, it reads the state again.
   Standing: done (`intent: STANDING reached (1 step, 2403 ms)`). Somewhere
   else: that step failed; it goes on from where he is.
5. After three failed steps (or six steps in all) it gives up, says why in
   the log, and leaves him as he is. It also gives up, and leaves him as he
   is, when the engine finds no move or the model refuses the one it found
   (it would tip him, or a servo could not hold it): no move the model has
   not planned is ever played instead.

"Be RESTING" and "be SITTING" work the same way. From REST to SIT and back
the engine's move goes through standing (one move: no straight way keeps
his weight far enough inside his feet).

Any key stops a walk as before. A walking key, the rear-up or the self-measurement while a
move is playing stops the move and drops the intent.

## What is planned from the model today, and what is not

**Made from the model when asked** (the movement engine,
`kernel/mind/engine/posture.h`; docs/movement-engine.md, step 3): every
move between standing, sitting and resting. The engine tries moving all
leg joints at once (what the body does by itself) and every way of moving
them in two or three groups, follows each in its model of how he rests on
the floor (his feet, knees, haunches, belly and tail may carry him), and
keeps the one where his centre of mass stays furthest inside what carries
him all the way (at least 7.5 mm). Where no straight way keeps that, it
goes through another posture. The moves can be played slower or quicker
(a tempo of 0.5 to 1.5; the remote and the behaviour use 1).

Working a move out takes the Pi between a few milliseconds (sitting and
standing up) and about a third of a second (sitting to lying). It is done
in small slices, one per pass of the mind's loop, so the link to the board
never waits; the six moves are worked out in the first second or so after
the Pi starts and then kept, so a key finds its move ready. If a key comes
before that, he holds still until the move is ready (the log says
"intent: the way from ... worked out in N ms"), then moves.

| Move | The engine's way | Centre of mass inside the feet, at the worst moment | The body's all-at-once way |
|---|---|---|---|
| stand to sit, sit to stand | all joints together, 0.5 s | 34 mm | the same |
| rest to stand | hind legs first, then front, 1.2 s | 8.0 mm | 3.2 mm |
| stand to rest | front legs first, then hind, 1.2 s | 8.9 mm | 3.2 mm |
| sit to rest, rest to sit | through standing, 1.8 s | 8.9 and 8.0 mm | 1.8 mm |

Each was played in the simulator that the rear-up is checked in (soft
legs, real contact with the floor), with the model's uncertain numbers
pushed to their edges (centre of mass, how much the legs give, friction,
slow servos): he never fell, never rolled past 8 degrees (the mind stops a
move at 25), no servo carried more than 0.8 kg cm (limit 2.4), and he
ended where the estimate reads the target state
(docs/movement-engine-results.md, "Step 3").

Getting up from rest hind legs first means his rear comes up before his
front: the nose points about 20 degrees down for a moment, like a cat's
stretch. That is what to watch on the floor.

**Still preprogrammed:**

- **The end postures themselves.** STAND, SIT and REST are still the
  body's joint-angle tables. The moves end exactly in them.
- **The 13 stock tricks** (hi, wash face, ...) and the sitting fidgets.
- **Getting up after a fall.** Still the body's fall reflex, unless the
  kernel is built with the righting experiment (`KILO_RIGHTING=1`,
  docs/righting.md): then B1 tries to get him up with the engine's get-up
  (a throw, as the old firmware's rc did, caught on his feet when the IMU
  says he is over his side). Not yet tried on Kilo.

## First floor try

Nothing here is timed. Do each step when you are ready; stop any time with
B6 (stand) or A7 (rest), or pick him up.

**Part 1: the estimate. Any build from 2026-11-21 on.**

1. Flat floor, battery charged. Power on. Leave him lying until his eyes
   turn steady green (ready; dark until then; `docs/signals.md`).
2. B6 (stand). Wait until he stands still. A7 (rest). B6 again.
3. With him standing: tip him gently onto his left side with your hand and
   hold him there for two or three seconds, then set him back on his feet.
4. If you like: A5 (the behaviour runner) for a minute, so he sits; B6 to
   stop it.
5. Power off, card into the laptop, and:

   ```
   make mount
   kilo card /mnt/e --fetch
   ```

   Then tell me. I read the `state:` lines in the newest
   `~/kilo-logs/kilo-card-bN.log` against what you did, and write it up in
   `docs/intent-results.md`.

What to look for yourself (answers like "don't know" are fine): nothing.
The estimate changes nothing he does; this part is only for the log.

**Part 2: intents. Any build since 2026-12-02 (before: built with the
switch, as boots 19 to 22 were).**

1. Flat floor, about 30 cm clear around him. Power on; he lies limp. Wait
   for his eyes to turn steady green (ready).
2. **B6.** He should first tighten into his rest pose (the servos come on),
   pause for a second or two, then get up: **rear first, then the front**.
   Look: does the nose dip as the rear comes up? Does any foot slide or
   leave the floor? Does he end standing as he usually does?
3. **A7.** He should lie down front first, then the rear. A few seconds
   after he lies still the servos go off, as always.
4. **B6** again (now from limp once more), then **A5** to let the behaviour
   runner sit him down and stand him up for a minute; **B6** stops it.
   Look: does sitting down and standing up look as before? (Those two moves
   go every joint at once, over 0.5 seconds.)
5. If you want to try the fall: standing, tip him onto a side by hand.
   Press **B6** while he lies there. The log should say the mind saw him on
   his side and waited for a hand; set him back on his feet.
6. Card into the laptop, `make mount`, `kilo card /mnt/e --fetch`.

If something looks wrong: A7, or pick him up. If he ends up in a heap, the
log's `intent:` lines say what the mind thought was happening.


## Where the code is

- `mind/kilo/intent/`: the Python reference. `estimate.py` (the estimate),
  `graph.py` (which step leads where), `replay.py` (a recording through the
  estimate).
- `kernel/mind/intent/`: the mind's own (C++): `estimate.cpp`, `intent.cpp`,
  and `intent.gen.*`, generated from the Python by `gen_intent.py`. The
  moves between the postures: `kernel/mind/engine/posture.h` (C++ only;
  `kilo.engine.posture()` asks the laptop build for one).
- Tests: `mind/tests/test_intent.py`, `mind/tests/test_engine_postures.py`
  (the engine's moves on the model and the dynamics), `kernel/host/tests/test_intent.cpp`
  (the two estimates agree on every sample of `intent_vectors.txt`), and
  `kernel/host/test.sh` runs the mind with intents on against the virtual
  body: stand from limp, rest, stand, a fall onto his side.
- After a change to the model: `kernel/mind/intent/gen_intent.py`, then the
  vectors (`kernel/host/tests/gen_intent_vectors.py`); the engine's moves
  follow the model by themselves.
- The righting experiment: the engine's get-up, `kernel/mind/engine/pop.h`
  (its throw judged on the laptop by `python -m kilo.tricks.righting --check`
  and `--pop`, on the one model), wired in
  at one place: `RIGHTING` in `mind/kilo/intent/graph.py`.
