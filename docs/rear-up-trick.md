# Rear-up: sitting up on the hind feet and the tail (A1)

Kilo sits back, folds his front paws up, and rises onto his two hind feet
and the tip of his tail, as high as the model of his body says he safely
can. He holds there, looks left and right, bats the air once with his left
paw, and comes back down the way he went up, ending sitting. One key starts
it: **A1** (column A, the bottom row). Any key brings him down.

**What changed on 2026-12-01.** Until now the rear-up came in three stages,
each stopping to wait for another press of A1. You asked for it without
stages: it is now **one continuous move**, made by the mind's movement
engine from the body model each time A1 is pressed (`kernel/mind/engine/rear.h`).
The old Python design (`kilo.tricks.rear_up`) and its three library tricks
are deleted. Section 5 says what boot 20 taught and how this design uses it.

**Nothing here has run on Kilo yet.** Every number below is from the model
(simulation) unless it says "recorded".

Words used below:

- **Pitch**: how far Kilo's body is tilted nose up. **Nose up** numbers are
  what TELEMETRY (the board's report, 25 times a second) and `kilo log
  trick` show; it reads about 2 degrees nose down when he stands level.
- **Roll**: how far he leans to one side; + means his left side is down.
- **Centre of mass**: the point where his weight balances.
- **Tripod**: the two hind feet and the tail tip on the floor.
- **Margin**: how far the centre of mass is inside what carries him. While
  it is inside, he stays up; past the edge he tips over that edge.
- **Servo**: the motor in each joint. Under load each one **gives** a little
  (about 4 degrees per kg cm of load: measured from earlier recordings).
- **kg cm**: how hard a servo is working (a weight times its lever).
- **Guard**: a check the Pi makes while the move plays; when it fails he
  comes down (section 3).

## 1. What he does

At tempo 1 (the remote's), about 12 seconds in all. The pitch numbers are
the model's TELEMETRY nose up at the end of each step, with his legs' give.

| # | Step | What you see | Nose up | Ends at |
|---|---|---|---|---|
| 0 | look | the head comes up; nothing else moves | -2 | 0.3 s |
| 1 | crouch | the hind knees fold, the front legs push the body back | -3 | 0.7 s |
| 2 | back | he rocks back onto his folded hind legs, his rear and the tail | +11 | 1.2 s |
| 3, 4 | paw_l, paws | the left paw folds up in front of the chest, then the right | +11 | 1.8 s |
| 5-7 | rise1-3 | the hind legs lengthen: the hips rise, the tail tip slides forward under him, the chest goes up | +17, +26, +35 | 3.9 s |
| 8 | top | the highest pose that passes every check: held 1 s | +44 | 5.7 s |
| 9-11 | look_l, look_r, look | the head turns left, right, back to the middle | +44 | 7.6 s |
| 12, 13 | paw, unpaw | the left paw bats forward once and folds back | +44 | 8.2 s |
| 14-16 | down1-3 | the rise in reverse | +35, +26, +17 | 10.4 s |
| 17-19 | settle, drop, sit | back on the folded legs, the paws down to the floor, SIT | +11, +11, +26 | 12.0 s |

There is no pause between the rise poses: the body moves through them at
one steady speed (the largest joint turns 30 degrees a second). Steps 0 to 4
are the moves that worked on the floor on boot 20 (section 5).

**At the top** (the model): the body 48 degrees nose up (TELEMETRY about
44), the hips 77 mm above the floor, the front paws about 148 mm above the
floor, the muzzle about 193 mm. The hind feet are 60 mm in front of the
hips; the centre of mass is 12 mm behind them and 110 mm in front of the
tail tip. The tail carries 35 g of his 358 g, the hind feet the rest.

**Why 48 degrees and not higher.** Higher, the hind legs would have to be
straighter than the design allows (each hind knee stays bent at least 25
degrees, so a leg never locks straight) while keeping the centre of mass
12 mm behind the feet. The engine searches from 60 degrees down, a degree at
a time, and takes the first pose that passes every check (section 2). With
the centre of mass 4 mm further back than the model has it, the same search
finds 54 degrees; 4 mm further forward, 38. It is worked out again from the
model each time, so a better-measured model changes it by itself.

**How hard the hind servos work.** Sitting back with the paws up (steps 2
to 4) each hind shoulder carries 1.43 kg cm: the most of the whole move,
and that is what he held on boot 20. On the tripod the higher he sits, the
less they carry: 1.30 at the first rise pose, 0.97 at the top.

## 2. The model, and what is checked before he moves

**The tail as the third support** (`protocol/spec.toml` [model.tail]). The
tail's servo turns it left and right about an axis tipped back 40 degrees
from vertical (your measurements of 2026-11-16). Its tip is lowest with the
servo at 0, 98 mm behind and 5 mm below the hind shoulder axles when he
stands level. On the floor at 0 the floor pushes the tip straight along the
servo's shaft, so the servo holds nothing; however much the tail carries,
only its plastic decides (not measured). Turned aside the push tries to turn
it further: at the largest turn the design uses (15 degrees) and 35 g on the
tip, the servo holds 0.05 kg cm, against about 2.5 it can (an estimate). The
tip's friction on the floor is taken as 0.5 (an estimate).

**The tripod** (`engine/rear.h` `tripod()`). For both hind legs alike, the
engine finds the pitch at which the hind feet and the tail tip both touch
the floor, how the weight shares between them, and how hard each hind
servo works. Then it lets each hind servo give by its load (4 degrees per
kg cm) the way that lowers the hips, and takes that pitch as its prediction.

**Checked before he moves**, at the top: the centre of mass at least 25 mm
in front of the tail tip (it is 110: never over backward), 12 mm behind
the hind feet, and at least 8 mm inside the triangle of the tripod seen from
above (the engine's rest finder, which also confirms he rests on exactly
those three points); each hind servo at most 1.35 kg cm; each joint 2
degrees inside what its servo reaches with Kilo's calibration; the paws 15
mm and the muzzle 20 mm above the floor; the head 3 mm clear of the front
legs (also when it turns to look); the tail's servo within what it holds.
Then every move of the whole trick is followed by the rest finder (only
the feet, knees, rear corners, belly and tail may touch), and so is every
way down a stop could take (section 3): none may tip his nose up more than 4
degrees past where it starts. The thinnest margin on the tripod is 11.8 mm,
at the second rise pose (the side of the triangle).

The look-around turns the head 15 degrees each way (25 would bring it within
3 mm of a front leg); the bat is made only if the centre of mass then stays at
least 6 mm behind the hind feet (it stays 11.9).

## 3. While he moves: the guards, the tail, and the way down

The board plays the poses; the Pi watches every report from it:

- **The path.** For every moment of the move the Pi knows the nose-up pitch
  the model predicts (0.12 s late, as the servos are). From the moment the
  paws start folding until he sits down at the very end, if what Kilo reports is more than **10 degrees** off it
  three reports in a row (0.12 s), he comes down: `off the path in rise2:
  nose up 18.2 deg, the model 26.0 (band 10.0)`.
- **The roll**: past **9 degrees** two reports in a row: down.
- **Going over backward**: the nose rising faster than **60 degrees a
  second** (from the paws folding on), or more than 10 degrees past the
  top's pitch: down at once.
- **Any key** (A1 again, B6, A7, a walk, C7): down.

**The way down.** Before the tripod (steps 0 to 4) a stop is a straight
move to SIT over 1.8 s. On the tripod it is **the planned way down from the
pose below where he is**: the rise poses in reverse, back onto the folded
legs, paws down, SIT. Either way the nose goes down, never up: forward,
onto his rear and his paws.

**The tail at work.** On the tripod the tail is not only a prop. Every new
pose the Pi sends swings the tail toward the side he leans to: 3 degrees of
tail for each degree of roll away from how he stood at the start, at most 15.
Swinging the tip under the sinking side moves load off that hind leg, so it
gives less and the lean shrinks (worth about 2 degrees of roll at the most,
by the model). **Which way a positive tail angle swings is NOT KNOWN**
([model.tail] sign): the design takes +1 (left). If it is the other way the
trim makes a lean worse, by at most that much, and the roll guard still
stops him; the log says the trim it sent (section 4), so a video from behind
settles it.

**What it logs.** Every 0.2 s a line like `trick rear_up: 3.21 s rise3:
nose up +31.4 (model +33.0), roll +1.2, nose rising 12.3 deg/s, tail trim
+3.6`; the guard that stopped it and at what angle; `landing: from rise3 the
planned way down`. The recording keeps each step's name and predicted pitch,
so `kilo runs --host kilo.local --fetch last` shows measured against
predicted per step (section 4).

## 4. On the floor: what to do

Nothing here is timed; every step waits for you.

1. **Build** the mind kernel with the key on and put it on the Pi the way
   you usually do (`docs/fast-boot.md`):

   ```
   make -C kernel KILO_REAR_UP=1
   ```

   At boot the log says `(rear-up key A1 on: one continuous rear-up)`.
   Built without it, A1 does nothing.
2. **Before each try**: a hard, flat floor that the feet and the tail tip do
   not slide on; the battery at least 7.8 V (`kilo --host kilo.local
   status`; A1 refuses below 7.4 V at rest, with three quick purple flashes
   of the eyes); foam or folded cardboard over the Pi (it is what lands if he
   goes over backward); the tail firmly on its servo, pointing straight
   back.
3. **The camera**: from his **left side**, level with his hips, about a
   metre away, the whole of him and the floor behind his tail in the
   picture. A second phone from **behind** him, if you have one, shows a
   lean and which way the tail swings.
4. **Your hands**: kneel beside him, one open hand a few centimetres behind
   his back at hip height (backward is the one way the design cannot come
   down from by itself), the other beside him. If he starts to go, catch him;
   do not push.
5. Stand him up (B6), let him settle, press **A1** once and let it play.
   Watch for:
   - the rock back onto his rear and the paws folding (as on boot 20);
   - the hips rising smoothly with **no stop** until the top;
   - **whether the hind legs hold at the top** or sink (boot 20's fault:
     they held 0.4 s, then sank; section 5);
   - the tail tip sliding forward under him as he rises, and staying on the
     floor; whether it swings to a side;
   - a lean to one side;
   - the head turning, the left paw batting once;
   - the way down: smooth, forward.
6. Any key brings him down. **C7** stops him and freezes him there sitting.
7. Afterwards, with the network cable in:

   ```
   kilo runs --host kilo.local --fetch last
   ```

   It keeps the recording in `~/kilo-logs/` and prints, step by step, the
   pitch the model predicted against what he did, the largest roll, and
   which guard stopped him, if one did.
8. Tell me what you saw, and keep the video: a failure is as useful as a
   success. Write it in `docs/rear-up-trick-results.md` if you like
   ("don't know" is a fine answer).

**If something goes wrong**

- `A1 (0x42, none): ignored`: the kernel was built without the key (step 1).
- `rear_up failed: ...`: the engine found no safe pose (the log says why);
  nothing moved.
- `off the path in ...`: he was more than 10 degrees from the model; the line
  says where, the recording says how. Before the tripod he sits straight
  down; on it he comes down the planned way.
- `roll ... past 9.0`: he leaned too far; which side (+ is his left side
  down)? The video from behind says whether one hind leg sank first.
- He goes over backward (catch him): C7; tell me at which step.

## 5. What boot 20 taught (2026-12-01), and how this design uses it

Recorded (`~/kilo-logs/run-b20-219s-trick-13.krec`, `-248s-trick-15.krec`;
`docs/rear-up-trick-results.md` has the numbers): the old stage 1 three
times. Each time he sat back onto his folded hind legs with the paws up at
+10.8 to +10.9 nose up (the owner saw the tail carrying weight), rose onto
the tripod to +20.4 to +20.9, held still 0.4 s, and then, with nothing new
commanded, **the nose sank at a steady 18 degrees a second to +12**, where
he had sat before: his hind legs gave way and folded back. The old guard
then stopped him (11.8, outside 19.5 to 27). No tip, no lean (roll +1.5 to
+3.6).

What the model says about it (simulation against the recording):

- Sitting back with the paws up: the engine's model predicts +11.1 (recorded
  +10.8 to +10.9). The tail tip and the rear corners of his underside both
  touch within a degree of each other there, as the owner saw.
- On the tripod: +22.9 with the legs' give (recorded +20.4 to +20.9 before
  the sink; the trick dynamics +22.6).
- The sink: the tail giving way would have tipped the nose up, not down;
  the paws coming down, or a tip forward over the hind feet, would have
  sped up and ended nose down on the front knees, not at +12; feet sliding
  cannot change the pitch with the tail tip down. The hind legs folding back
  to the sitting pose fits all of it (inferred; the reasoning in
  docs/rear-up-trick-results.md). No model predicts it. The hind servos carried less on
  the tripod (1.27 kg cm) than sitting back (1.43), which they held; what
  differed is how long they had been working hard, about 2.5 s. A servo's
  own protection letting go after a time is a guess, not measured.

So this design: keeps the moves that held (sitting back, paws up); spends
little time between sitting back and the high poses, where the servos work
hardest; goes higher, where they work less (0.97 at the top); and watches
the path, which would have brought boot 20's sink down at once (it left the
model by 10 degrees), the planned way.

**The left hind leg.** `docs/model-fit-results.md` suspected the left hind
leg gives half as much again as the others and the right half as much. With
that the dynamics roll him +13 to +14 on boot 20's tripod; he rolled +1.5
to +3.6. So boot 20 rules that out: if the legs differ, it is by much less.
The model keeps them alike.

## 6. Where it lives

- `kernel/mind/engine/rear.h`, `rear.cpp`: the move, made from the model a
  slice at a time (about 16 passes of the mind's loop, 20 ms on the Pi).
- `kernel/mind/tricks/model.h`, `player.cpp`: the path watch, the roll and
  rate guards, the tail's trim, the landing, the log lines.
- `kernel/mind/remote/remote.cpp`: A1.
- `kernel/host/engine_judge.cpp`: `engine-judge --trick rear [--explain]`
  prints the move, the top's numbers and why each higher pitch was refused;
  `--tripod A0 .. A10` the tripod numbers of any pose.
- Tests: `kernel/host/tests/test_engine.cpp` (the move, its slices, tempo),
  `test_tricks.cpp` (the path watch), `test_remote.cpp` (A1, the keys, the
  landing, a tilted and a pushed start, the sink, the tail's trim),
  `test_record.cpp` (the recording); `mind/tests/test_engine_rear.py` (the
  trick dynamics at every corner of what the recordings allow, the stops, the
  soft left leg, boot 20 against the model).
