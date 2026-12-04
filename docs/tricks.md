# The original firmware's tricks

Kilo's first firmware (Petoi's OpenCat for the Nybble) came with about
twenty tricks: hi, push-ups, a handshake, play dead and so on. They are
back, as moves of the movement engine (docs/movement-engine.md). This page
says which trick is where, how they are made, and how each run teaches
the body model something.

Words used here:

- **the model**: the one description of Kilo's body (its sizes, weights,
  joints) in `protocol/spec.toml`. The engine plans every move from it.
- **posture**: standing (STAND), sitting (SIT) or lying (REST).
- **lean**: how far his body tips away from how it is in his posture:
  nose up, nose down or to a side, in degrees.
- **risky**: the model predicts that the trick puts him on his side, his
  back or his nose, or makes him fall over.
- **too heavy**: the model predicts that a leg servo must hold more than it
  can (`[model.servo] hold_kgcm`, 0.9 kg cm, an estimate) for longer than it
  can (`hold_over_s`, 1 s: fitted to the rear-ups of boots 20 and 21). Such a
  trick plays anyway, for the data (you asked for it, 2026-12-04): its start
  logs a warning with the numbers (`trick boxing: OVERLOAD: the model says a
  servo gives way: the rb shoulder holds 1.03 kg cm, past 0.90 for 5.70 s
  ...: playing it anyway, for the data`) and the session summary counts it
  (`overload=1 boxing=1` on the `tricks:` line). Until 2026-12-04 it was
  refused. Since the model's rear corners went up 24 mm (boot 25's rear-ups,
  `docs/rear-up-trick-results.md`) no trick is too heavy: boxing, high five
  and hands up, the three that were, now sit back onto them, their hind
  shoulders past 0.9 kg cm for 0.02 to 0.06 s.

## Which trick is where

The worst lean is the model's prediction (it is not measured yet). Sitting
he is already about 28 degrees nose up; the lean counts from there.

| Key | The trick | Name for the laptop | Starts from (by itself) | Worst lean (model) |
|---|---|---|---|---|
| A3 | waves hello | `hi` | sitting | 29 (he sits, waves, stands up) |
| B3 | table (stands still, flat) | `table` | standing | 0 |
| C3 | shakes a paw | `handshake` | sitting | 5 |
| A2 | scratches with a hind leg | `scratch` | standing | 28 |
| B2 | kicks | `kick` | standing | 13 |
| C2 | come here (beckons) | `come_here` | standing | 5 |
| A5 (random) | a raised paw, "cheers" | `cheers` | sitting | 29 |
| A5 (random) | digs | `dig` | standing | 23 |
| laptop only, risky, too heavy | high five | `high_five` | standing | 38: tips 15.3 mm on the way (the limit 15); a hind shoulder 1.01 kg cm for 2.2 s |
| A5 (random) | good boy (sits up) | `good_boy` | standing | 28 |
| A5 (random) | nods | `nod` | standing | 11 |
| A5 (random) | shakes his head | `wave_head` | standing | 15 |
| A5 (random) | bows, rear up | `butt_up` | standing | 19 |
| A5 (random) | sniffs | `sniff` | standing | 20 (the random mode plays it from sitting or standing) |
| A5 (random) | looks around | `check_around` | standing | 14 (the same) |
| laptop only, risky | angry | `angry` | standing | 49: his back or side on the floor |
| laptop only, risky, too heavy | boxing | `boxing` | standing | 49: falls back from his hind legs (tips 55 mm); a hind shoulder 1.03 kg cm for 5.7 s |
| laptop only, risky | push-ups | `push_up` | standing | 32: the last pose rolls him onto his side |
| laptop only, risky, too heavy | hands up | `hands_up` | standing | 44: falls back (tips 28 mm); a hind shoulder 1.12 kg cm for 2.1 s |
| laptop only, risky | handstand | `handstand` | standing | 35: his nose or back on the floor |
| laptop only, risky | hug | `hug` | standing | 180: rolls onto his back |
| laptop only, risky | plays dead | `play_dead` | standing | 45: on his side |

You asked for push-ups on B3 and boxing on C2. The model says push-ups
end rolled onto his side and boxing falls back off his hind legs, so they
play only from the laptop, and the two safest of the others (the table and
come here) took their keys. When the model changes (a new measurement), the
test `kernel/host/tests/test_skills.cpp` says if the keys should change too.

Not here, because they are other moves already: the stretch (`str`, the
engine's stretch), washing the face (`wsf`, the engine's paw wash; sitting,
the random mode's own), pee (its own engine move), getting up after a fall
(`rc`, the B1 experiment) and standing up (the posture moves).

## Playing them

1. **From a key** (rows 2 and 3): press the key. He goes from the posture he
   is in (standing, or sitting) into the trick, plays it, and comes back to
   that posture. Press the **same key again** while it plays and he stops
   and goes back to that posture. B6, A7, a walk key or C7 stop it too.
2. **In the random mode** (A5, then A5 again for a trick): the tricks marked
   "A5 (random)" are drawn with the random mode's own ones.
3. **From the laptop**, any of them, the risky and the too heavy ones too:

       kilo trick push_up --host 192.168.88.9

   Again while it plays (any name) stops it. Watch him and keep a hand near:
   for the risky ones put him on a blanket. The body's own fall reflex is on:
   if he really goes over, it lays him down and lets his legs go limp, and
   he does not get up by himself.

A key or the laptop is refused (the log says why, his eyes flash purple)
on USB power, and, for a key or the random mode, when it is risky (a too
heavy one plays, with its warning); and when the battery at rest is below what the
trick's servo load needs (his eyes flash purple and orange in turn): no
more than for standing up up to 0.44 kg cm (6600 mV), then more for a
heavier trick, 7400 mV for the rear-up's 1.01 (`docs/power.md`, "A move's
battery"; since 2026-12-03, before every trick key needed 7400). Every trick's start logs the
servo load the model predicts (`trick dig: servo load: at most 0.50 kg cm
...`).

## How a trick is made

- **The poses are the original's**, read from the original firmware's own
  file (`legacy/InstinctNybble.h`, built into the mind). Kilo's joints are
  numbered, turned and zeroed as the original's were (the body applies
  Kilo's calibration, as it does for the postures), so a pose is taken as
  written, each angle kept inside its joint's limits as the original did.
  A repeated part is written out in full (come here's 106 poses keep their
  repeat instead).
- **The timing is the original's, at half its speed**: each move takes
  twice as long as the original firmware took for it, each pause twice as
  long as it paused, and no move is quicker than the board's slew lets it
  go ("The pace", below).
- **The way in and out are the engine's posture moves**: from his posture
  to the first pose and from the last pose back, worked out from the model
  so his weight stays over what carries him (where no such way exists, a
  straight move at the posture pace).
- **The model predicts each pose**: how far nose up and how far rolled he
  should be at the end of every move (the rest finder,
  `kernel/mind/engine/rest.h`: the rigid body set down on the floor). The
  same prediction decides "risky" before anything moves.

Nothing is tuned by hand. What the original wrote is played; the model
says how it should go; the run says how it went.

## The pace

You saw the tricks of boot 25's build play "way too fast". What was
checked (2026-12-04, from the code, nothing timed on Kilo):

- **What the original firmware did per step** (read from its source:
  `legacy/motion.h` `transform()`, `legacy/skill.h` `perform()`, and from
  git history its `OpenCat.ino` and `src/PCA9685servo.h`): a row's move is
  `round(largest change / (speed / 4)) + 1` passes of `transform()`; every
  pass writes all 16 servo channels, each with a `cos()`, a float division
  and an I2C write to the servo chip (the bus at 500 kHz,
  `Wire.setClock(500000L)`); there is no clock, so a pass lasts as long as
  that work. After the row, `delay(|delay| x 50 ms)`. Our reading of that
  is the same formula, and a pass of about 7.4 ms is an estimate of that
  work on the ATmega328P (5.6 to 10.2 ms; never timed: `mind/README.md`,
  "The original firmware's trick timing"). **No error found in the
  reading.** So the original was this fast too, as far as the code says.
- **What was wrong**: many of the original's rows ask a joint to move far
  quicker than the board lets it (its safety slew: 10 degrees a tick,
  500 degrees a second): up to 45 degrees in a 20 ms tick (dig, boxing,
  cheers' paw). The board cut those moves to its slew, so he fell behind
  the keys and the model's predicted path ran ahead of him. Now no move is
  planned quicker than the slew lets its largest joint change go along its
  ease (a jump: as long as the slew takes it), and the prediction follows
  the trick as it will really play.
- **Your pace**: every move and every pause takes twice the original's
  time: `[host] trick_pace_pct = 50` in `protocol/spec.toml` (100 would
  be the original's pace). The ways in and out (the posture moves) are
  unchanged: they play at the posture moves' pace, as standing up does.
  The model's prediction (the path, the servo load and how long it is past
  what a servo holds) is worked out on the trick as made, so it follows
  the new pace.

How long each trick takes now (seconds; "rows": the original's part,
"whole": with the way in from standing or sitting and back; the
laptop's `make -C kernel/host check` prints this table, test_skills):

| Key | Trick | Rows before | Rows now | Whole before | Whole now |
|---|---|---|---|---|---|
| A3 | `hi` | 1.98 | 3.88 | 2.88 | 4.78 |
| B3 | `table` | 2.16 | 4.54 | 3.12 | 5.50 |
| C3 | `handshake` | 1.36 | 2.62 | 1.96 | 3.22 |
| A2 | `scratch` | 1.44 | 2.84 | 2.04 | 3.44 |
| B2 | `kick` | 0.84 | 2.12 | 1.44 | 2.72 |
| C2 | `come_here` | 2.42 | 5.26 | 2.74 | 5.58 |
| A5 | `cheers` | 1.58 | 3.88 | 3.38 | 5.68 |
| A5 | `dig` | 0.86 | 3.52 | 1.46 | 4.12 |
| laptop | `high_five` | 2.78 | 5.68 | 3.38 | 6.28 |
| A5 | `good_boy` | 1.14 | 2.70 | 2.14 | 3.70 |
| A5 | `nod` | 1.54 | 3.74 | 2.30 | 4.50 |
| A5 | `wave_head` | 0.84 | 3.12 | 1.50 | 3.78 |
| A5 | `butt_up` | 2.02 | 2.10 | 4.08 | 4.16 |
| A5 | `sniff` | 1.88 | 3.86 | 2.18 | 4.16 |
| A5 | `check_around` | 1.82 | 3.60 | 3.48 | 5.26 |
| laptop | `angry` | 3.18 | 6.28 | 3.78 | 6.88 |
| laptop | `boxing` | 2.42 | 7.54 | 3.02 | 8.14 |
| laptop | `hands_up` | 2.76 | 5.68 | 3.36 | 6.28 |
| laptop | `handstand` | 2.86 | 6.02 | 3.46 | 6.62 |
| laptop | `hug` | 3.22 | 6.38 | 4.08 | 7.24 |
| laptop | `play_dead` | 4.08 | 8.24 | 5.00 | 9.16 |
| laptop | `push_up` | 4.32 | 8.54 | 5.38 | 9.60 |

More than twice as long (dig, wave head, kick, boxing): rows the board's
slew had cut. `butt_up` is a pose held 2 s, not the original's timing.
If they now feel too slow, the one number to change is
`trick_pace_pct`.

## The loop: every run is data for the model

While a trick plays:

- each pose goes to the board with the attitude the model predicts there,
  so the board reports how far he really is from it;
- every 0.2 s the log has a line like
  `trick hi: 1.40 s r3: nose up 27.5 (model 28.8), roll -9.6 (model -10.1)`;
- the flight recorder keeps the run with the prediction (its `path` lines).

After a session:

1. `kilo runs --host 192.168.88.9 --fetch last` brings the recordings.
2. `kilo log trick FILE.krec` shows, pose by pose, the predicted and the
   measured nose-up and roll and the difference.
3. `kilo model score --tricks` includes the trick runs when judging and
   fitting the model (without `--tricks` only the walks, as before).

What to watch for: a pose where the measured lean is far from the model's
is a place the model is wrong (a weight, a joint that stops short, the
legs giving). That is what the next measurement should fix.

## Stopping a trick that goes wrong

There is no "off the predicted path" stop yet: a trick plays to its end
whatever the reading, so that every run gives its data. Two guards are on:
the roll (each trick stops, back to its posture, when he rolls 15 degrees
more than the model's most for it) and the body's fall reflex. The place a
path watch plugs in (the pee's work, when it lands) is one function,
`Skills::watch()` in `kernel/mind/engine/skill.h`.

## What is simulation only

Everything on this page is from the laptop: the conversion (checked against
the sit, the stand and hi's wave), the model's predictions, and each trick
played to its end through the mind against a scripted body that has no
physics (`kernel/host/tests/test_skills.cpp`). None has run on Kilo. The
predictions are the rigid model's: no momentum, no give in the legs, no
sliding feet.

## What to try and film

On a blanket, battery charged, a side view filmed:

1. B6, then each of A3, B3, C3, A2, B2, C2 once, letting each finish.
2. A3 again, and press A3 a second time half way: he should stop and stand.
3. From the laptop, one risky trick at a time, hand near him:
   `kilo trick push_up --host 192.168.88.9`, then `play_dead`.
4. Fetch the recordings (`kilo runs --host 192.168.88.9 --fetch all`).
