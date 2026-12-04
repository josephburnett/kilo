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
  trick is refused before anything moves, from the laptop too.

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
| refused: too heavy | high five | `high_five` | standing | 38; a hind shoulder 1.04 kg cm for 1.6 s |
| A5 (random) | good boy (sits up) | `good_boy` | standing | 28 |
| A5 (random) | nods | `nod` | standing | 11 |
| A5 (random) | shakes his head | `wave_head` | standing | 15 |
| A5 (random) | bows, rear up | `butt_up` | standing | 19 |
| A5 (random) | sniffs | `sniff` | standing | 20 (the random mode plays it from sitting or standing) |
| A5 (random) | looks around | `check_around` | standing | 14 (the same) |
| laptop only, risky | angry | `angry` | standing | 49: his back or side on the floor |
| refused: too heavy (and risky) | boxing | `boxing` | standing | 49: falls back from his hind legs; a hind shoulder 1.06 kg cm for 1.4 s |
| laptop only, risky | push-ups | `push_up` | standing | 32: the last pose rolls him onto his side |
| refused: too heavy (and risky) | hands up | `hands_up` | standing | 44: falls back; a hind shoulder 1.10 kg cm for 2.1 s |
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
3. **From the laptop**, any of them but the too heavy ones, the risky ones too:

       kilo trick push_up --host 192.168.88.9

   Again while it plays (any name) stops it. Watch him and keep a hand near:
   for the risky ones put him on a blanket. The body's own fall reflex is on:
   if he really goes over, it lays him down and lets his legs go limp, and
   he does not get up by himself.

A key or the laptop is refused (the log says why, his eyes flash purple)
on USB power, when the trick is too heavy, and, for a key or the random
mode, when it is risky; and when the battery at rest is below what the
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
- **The timing is the original's**: each move takes as long as the original
  firmware took for it, each pause as long as it paused.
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
