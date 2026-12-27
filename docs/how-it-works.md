# How Kilo works

Kilo is a Petoi Nybble with a Raspberry Pi 2 B mounted on its NyBoard. Two
programs run on him. The board's firmware (`body/`, called the body) moves
the joints and keeps him safe. The Pi's kernel (`kernel/`, called the mind)
decides what he does. They talk over a serial line with the messages defined
in `protocol/spec.toml`.

Units used below: a tick is 20 ms, one pass of the body's 50 Hz loop.

## The strategy

Everything Kilo knows rests on evidence that agrees. He has one model of
himself, built by hand from named numbers, and every reading he takes is
checked against it: the model says what each source should read given all
the others. A reading that fits reinforces the model. One that does not is a
finding: either the model is wrong there, or that source is. No source is
simply believed. Each earns its trust by being consistent over time and by
agreeing with the others, and the model holds how far off, how noisy and how
late each one is. What a person says about him is one more source, recorded
and then checked by measurement. There are no neural nets: only the model,
and loops at every layer that compare what was predicted with what happened.

He uses all the data he has. Every layer's readings, the error against what
each was supposed to be, the correction applied, and what the planner sent
and missed are recorded raw on the card with their times, and gone over
afterwards on the laptop: either it makes sense, or a number in the model is
off and is adjusted, or the data needed to tell is missing and is added.

## Streams, stages and loops

This is the form everything Kilo senses, works out and does is built in. It
is the observer of control theory: a model predicts what each sensor should
read, and the difference from what it did read is what he acts on and learns
from.

**Stream.** A named, typed sequence of records from one source, each stamped
by the Pi's one clock. A source records only what it is the authority on:
the gyro its rates, the camera its picture, the mind what it commanded (not
what the joints then did). Readings are streams; so are values worked out
from them, and values worked out from those. A derived stream names the
streams it came from. Nothing is copied from one stream into another's
record: streams are related through time.

**Stage.** A transformation from one or more streams to a new stream. It
declares its inputs, and the same input always gives the same output. A
filter is a stage: keeping one raw picture in so many, shrinking a picture,
leaving a stream out. Because a stage depends only on its inputs, the code
that runs on Kilo also runs on the laptop over a recording: what he derived
can be derived again and compared, and new code or new numbers can be tried
on what he recorded.

**Model.** For every stream the model says what it should read given the
others, and holds that source's offset, noise and delay as named numbers.
The prediction less the reading is a residual, and residuals are streams.

**Sink.** Where streams go: the card, the network, the repository. A sink is
a list of streams, each through a filter. All of them are one stream on the
card, in time order. The repository takes the same stream through a filter
that leaves pictures out.

**Loop.** Every loop has one shape: predict, observe, take the residual,
act. Where the model can predict, the command comes from the model and the
controller works only on the residual, so a proportional, PI or PID
controller, or a table, is enough. A controller is a stage: a residual
stream in, a command stream out, its gains named numbers in the model,
recorded and replayable like any other. Loops differ in layer and speed: the
board's balance in milliseconds, the mind's watch on a move every tick,
vision against the gyro per picture, the planner over seconds, and the
laptop over a whole run, adjusting the model's numbers. Trying new numbers
for a stage that only observes needs only a recording; anything that changes
what he does feeds back through the world and needs the model of his body in
the loop.

**Real time.** This runs on a small computer beside a control loop that must
not be delayed. Every stage has a time budget and records how long it took;
that timing is a stream. A stage that overruns skips and says so. The
control loop's core is never borrowed. Nothing is copied or allocated while
running: buffers are fixed, a stage reads its input in place and writes its
output once. The graph of streams and stages is fixed when the program is
built: names are for people, and in the program a stream is a fixed slot and
a stage a direct call, generated from one table. Each stream has a stated
rate. Every delay is a number the model holds and the recordings measure.
Speed is spent where the timing stream shows it is needed.

One table lists every stream: its source or stage, its inputs, its rate,
where it goes and what reads it. A stream nothing reads is a defect. The
table is in `protocol/spec.toml` (`[streams]`, `[stages]`); the account of
every stream at the end of this page is generated from it.

In the program (`kernel/mind/stream/`), a stage is a plain function: its
input and its output are slots in memory, given to it by reference, and it
knows nothing of the hardware. One place runs them all and holds each to its
budget: a stage that ran over is left out of the next run, and one whose
input is already too old is left out of this one; either way its `TIMING`
record says so. A stage that is too long for the control loop runs on a core
of its own, and its output reaches the loop through a queue neither side
waits at. Only the loop writes the recording.

## The layers

| Layer | Where | What it does |
|---|---|---|
| Body | ATmega328P on the NyBoard, `body/` | The 50 Hz loop: reads the IMU, reaches the poses the mind sends, balances, enforces joint limits and slew, runs the reflexes, times the ultrasonic echo, decodes the IR remote, drives the eyes and buzzer. |
| Mind | Pi 2 B, bare-metal C++ on Circle, `kernel/` | Plans every move on the body model, streams it, watches it, maps remote keys to actions, runs the distance guard and the behaviour, records everything, serves the laptop. |
| Laptop | `mind/`, the `kilo` command | Talks to the mind over TCP, writes the SD card, reads recordings, holds the simulator. It calls the mind's own code, the body model and the engine, as a library (`mind/kilo/core/`). |

Anything that must react within about 100 ms, or must still work when the Pi
hangs, runs on the body.

The mind's portable core is `kernel/mind/`. It builds into the Pi kernel
(`kernel/src/` holds the Circle glue) and into a Linux program,
`kilo-mind-host` (`kernel/host/`), which the tests run against a virtual
body built from the body's own C++ core. The laptop's Python loads the same
code as a library (`kernel/host/core/`, `mind/kilo/core/`): what the engine
makes, the predictor says and the body model gives there is the mind's own.

## The board is an independent layer

The body is given poses to reach, and it reaches them by itself. The mind
sends `POSE` keys: each key is a pose (a foot position or two joint angles
per leg, optionally the head and tail), the body tick to reach it on, the
attitude the mind predicts there, and which feet are on the ground. The body
queues up to 5 keys and moves from where it is to the next key, arriving
exactly on its tick, in a straight line or along a cosine ease.

The body corrects error itself, and balance is always on. Every key says
what he stands on there (its support: the feet and the tail's tip the model
has on the floor), and the body balances through it: it compares the
measured pitch and roll with the key's predicted attitude and adjusts the
legs that are on the floor. Between two keys it goes by what both have on
the floor. Every `TELEMETRY` frame reports the measured attitude, the
reference (the body's own set-point at that tick, worked out from the keys
it is moving between), the correction (its controller's output) and the
support, so the mind sees the error and what the body did about it. What it can do depends on the support:

- **All four feet:** pitch and roll, through every leg.
- **A hind foot and no front one** (the hind feet and the tail's tip, the
  hind feet alone): the roll only, through the hind legs: the foot on the
  side that is too high is drawn up, as far as that knee can still fold.
  The pitch pivots on the hind feet; nothing in front can push it back, so
  keeping it is the plan's job, not the body's.
- **Three feet, the front feet alone, a diagonal:** the correction is held
  as it is. Through the feet he pivots on it would push him further over.
- **Nothing that can push on the floor:** no correction. The model says so
  where he lies on his back or a side (the get-up's wind-up, a trick that
  rolls him over) and where he is in the air (the get-up's throw). A move
  the model gives no prediction of does not play.

The correction moves at most 1° a tick (50° a second), through a filter
of about 0.1 s, and the servos answer about 0.12 s later: it trims slow
errors, a lean or a leg that gives, and cannot catch a tip that runs at
tens of degrees a second.
A move that turns him faster than the correction can follow is the plan's
to keep inside what the model holds, and the mind's watch stops it when he
leaves the model's path by more than the body can take back.

The body never depends on the mind for safety:

- **Owners.** Each joint is moved by the highest-priority owner that holds
  it: REFLEX, then STREAM (the mind's poses), then IDLE (the built-in
  postures). A hand-over out of STREAM or REFLEX is crossfaded so the joint
  never jumps. Limits and the slew limit apply to every owner.
- **Epoch.** Goals carry an epoch byte. A reflex taking the joints bumps the
  epoch, and the body refuses goals with an old one, so a command sent
  before a fall cannot act after it.
- **Link watchdog.** After 0.5 s without a valid frame the body stops
  motion, after 1.5 s it lies down (REST), and 10 s later it goes limp.
- **Fall.** Pitch or roll past 75° on 6 consecutive samples trips the fall
  reflex: it holds the pose, reports `FELL`, and once still lies down and
  goes limp. On the hind feet and the tail's tip (a stream whose keys say
  so: the rear-up's stand, nose up by design) the pitch's limit is 85°;
  going over backward from there he passes upright and the roll trips it. The body has no get-up of its own. Getting up is a move the
  mind plans and streams with the `FALL_OK` flag.
- **Battery.** The body goes limp below 5.0 V (2.5 V a cell) held for a
  second, until a restart: the one guard on the cells under load. Just above
  it, below 5.1 V for 5 s, it lies down and refuses motion. It reads the pack
  against its own 5 V, which sags with the pack below about 6.4 V (a guess
  from the regulator and diode on the board), so it also reads its 1.1 V
  reference and scales the pack's reading by how far the 5 V has sagged
  (`STATS batt_scale_pm`).
- **Boot.** A cold boot stays limp because the pose is unknown. The body
  never stands without the mind.

The watchdog times and the battery thresholds are live parameters with
their defaults and ranges in the spec (`[[params]]`). Every other number of
the body's loops is fixed in the spec and compiled in: the balance's gains
and shape (`[balance]`, the same gains the mind sends when it switches the
balance on), the fall's angles and times (`[fall]`), the reflexes' times
(`[reflex]`) and the battery reading's filter and dwell
(`[board_battery]`). The laptop reads and sets the parameters through the
mind (`kilo param`); the body refuses a value outside the spec's range, and
the mind logs every change with the value before and after.

## One model

Everything the software knows about Kilo's body is in `protocol/spec.toml`:
the leg parameters and the `[model]` section (masses, centre of mass, servo
lag and strength, calibration zeros, tail, outline, head, the corrections
fitted to recordings). `[model.about]` says for each number what it is and
whether it was measured, fitted or estimated; `kilo model show` prints it.
`protocol/gen.py` turns the spec into constants for C and Python, and
`BodyModel` (`kernel/mind/planner/model.h`, `mind/kilo/planner/model.py`)
is the model built from them.

The numbers the mind's loops and beliefs act by (gains, limits, waits,
counts) are in the same file, `[loops.*]`, a table each: the heading hold,
the pose feed, the watch, the walk, the righting and the intent; how still
he is, the posture belief, the distance reading and its zones, the distance
guard, the percepts and the battery. All are chosen or tuned by hand; none is
fitted to recordings yet.

What several parts ask about is worked out once and held in Kilo's one state
(`state/kilo.h`), and each part reads it. How still he is
(`perception/stillness.h`) comes from the gyro and the attitude, by a few
named bounds: at rest, as still as on a floor, level enough to learn the
gyro's offset, calm. The posture belief, the get-up, the walker, the percepts
and the self-measurement each ask with a bound and a time of their own, and so
does the simulated get-up. How far off what is ahead of him is
(`perception/range.h`) is one filter of the distance sensor and one set of
zones, which the guard and the behaviour's percepts both read; the floor under
his nose while he lies comes through the same filter.

No other file may hold a body number. `mind/tests/test_one_model.py` fails
if one does. When Kilo does something the model did not predict, the fix is
to the model, or the gap is written in `docs/known-gaps-worklist.md`. A constant that
makes one move work would hide the error from every other move.

## One path for every move

Every move takes the same path, whoever asked for it.

1. **Request.** A remote key, the laptop, the distance guard, the behaviour,
   its idle moves, light sleep, the self-measurement or the automatic get-up
   asks for a state ("be sitting") or a move ("walk", "hi"). Each asks the
   one request module (`kernel/mind/request/`) and gets one answer: accepted,
   or refused with a reason and the words why. Only that module starts the
   trick player or the walker, asks the maker or sends a posture goal; the
   compiler refuses any other caller, and `mind/tests/test_one_path.py` fails
   on a second sender. Every request is recorded with who asked and what
   judged the motion. A posture goal the board carries out by its own
   transition (the calibration pose, waking from limp, rest before a restart,
   the self-measurement's stance and stand) is recorded as unchecked: it has
   no prediction, no watch and no support yet.
2. **Plan.** The movement engine (`kernel/mind/engine/`) makes the move from
   the model when it is asked. Posture changes (`posture.h`), walks
   (`gait.h`, `solve.h`, `walker.h`), the original Nybble's tricks read from
   `legacy/InstinctNybble.h` at build time (`skill.h`), and the designed
   moves: paw wash, stretch, pee, rear-up, get-up (`paw.h`, `stretch.h`,
   `pee.h`, `rear.h`, `pop.h`). Nothing is recorded and replayed, and the
   body stores no moves. The tricks (the original's, the paw wash, the
   stretch, the pee, the rear-up) are made by one maker (`maker.h`) for
   whoever asks, one at a time, a slice of each loop pass.
3. **Check.** The predictor (`engine/predict.h`) follows the move on the
   model with the rest finder (`engine/rest.h`), and again with the centre of
   mass moved 3 mm each way. It gives each pose its predicted attitude and
   the move its peak servo load: the most any leg servo carries at any
   point along it (`worst_load`: his weight shared among what touches the
   floor, each foot its own share, along the body and across it, times the
   foot's horizontal distance from the joint; on the hind feet and the tail
   tip alone each hind foot's share as he stands leaned toward it, as far
   as he was seen to lean there; the laptop's tools ask the kernel for it,
   and the trick dynamics' load is within 0.08 kg cm under the level share
   at rest there, the legs' give), and how long a servo is past what it
   holds. It says he tips
   when, in any of those models,
   he comes to rest on something he only touches once he has gone over: his
   nose, back, the Pi, a top edge or a front shoulder. The trick dynamics on
   the laptop (`kernel/mind/sim/dynamics.h`, not in the Pi's image: momentum,
   the servos' lag, the legs' give) give the same verdict on every one of the
   original Nybble's tricks. A topple onto the next foot, or a corner that rocks onto
   another stance, is a rock: reported, and kept out of the small idle moves,
   not refused (Kilo made such rocks in scratch and come here and held). The
   posture planner asks the predictor before it takes a way: a way that tips
   him is set aside for its next best, and there is no move only when none
   holds. A move that tips him is refused before anything moves, except the original
   Nybble's tricks: a key and the random mode play only those their own
   screen (`engine/skill.h`) passes. So is a move that asks a servo to hold
   more than it can for longer than it can, except the original Nybble's
   tricks and the rear-up, which play with an OVERLOAD warning in the log.
   Every move asked for by name (the original Nybble's tricks, the rear-up,
   the face wash, the pee, the stretch) and the get-up also need enough
   battery at rest, whoever asks for it: a key, the laptop, the behaviour or
   the random mode. One check judges them all as they are asked for: the
   pack at rest must be at or above the move's limit, and never below what
   the charge curve calls empty (6.6 V), so the cells never sit discharged.
   Each play moves its move's limit halfway toward the floor plus the dip the
   play caused. The floor is the cells' bottom, 5.0 V, until a recording
   shows the board restarting under the Pi: then the floor is the highest
   voltage that happened at. Nothing else holds a move back: the probe for
   the hardware's real limits is that he plays down to them, and the
   recordings say where they are.
   A play counts toward its move's dip once it ran to its end, or was
   stopped after the frame where the model puts the move's peak servo load:
   by then it has drawn the pack as the whole move does.
   On USB power there is no pack to judge. The postures, the walks and the
   random mode's small moves are not judged by it: only the body's own
   trips hold them back. Just above the highest battery at rest any key's
   move needs (100 mV, `[battery] tired_margin_mv`) Kilo is tired: the eyes
   turn orange while the way is clear and the behaviour lies down and rests,
   until the pack at rest is 50 mV higher again (`tired_clear_mv`) and the
   board is out of its own low-battery mode, which makes him tired too. At
   or below empty, or once the board reports its critical trip, the
   behaviour winds down: he lies down and the Pi asks to be powered off.
   One part of the mind, Kilo's battery now (`power/battery.h` Battery),
   keeps the last reading, the pack at rest, the level judged against these
   marks and the tired latch; the eyes, the behaviour, the move rule, the
   flash check and the self-measurement all read it, and every change of it
   is recorded (the BATTERY record), so the laptop reads the pack at rest
   the mind judged by. A percent of the charge curve is only shown.
   A refusal is logged with the numbers and recorded as a refused trick;
   only a key's, the laptop's and the get-up's flash the eyes.
   Each move's dip is learned from its recorded plays on the pack in Kilo
   (`kilo log battery`, the table `[battery.pack]` in the spec); a move with
   no play on this pack needs only the pack above empty. The same command
   reports per boot the lowest true voltage (the filter undone), what played
   then, every sign of a failure and how the boot ended, and keeps the
   hardware's bounds in `[battery.bounds]`: per kind of failure the lowest
   voltage survived and the highest one it happened at
   (`kilo.logs.lowpack` says how each shows). The table is built into the
   kernel, so
   it is data that changes after every run: every fetch into `data/` ends
   with `kilo log refresh`, which writes it (as `kilo log battery --write
   data` would) and regenerates the protocol files, before the card is
   written or Kilo is updated. The tests never lean on it: each gives the mind a table of
   its own. The reading is the body's: the pack
   sampled 10 times a second (the value changes every 0.10 s) through a
   filter of 1.55 s, carried in every `TELEMETRY` frame, 25 a second. The
   report also shows what each phase of a play drew, with the filter
   undone, so the costly part of a move can be seen. Each move has a design number
   (`[designs]` in the spec), raised when the move is redesigned: only plays
   of its current design count toward its battery.
4. **Stream.** The trick player (`kernel/mind/tricks/player.h`) or the
   walker sends the poses as `POSE` keys, each with its tick and predicted
   attitude. A walk sends a key every tick, 3 ticks ahead. Other moves send
   one key per keyframe. Every key says what the model has him standing on
   there, and the body balances through it.
5. **Watch.** The player compares every `TELEMETRY` reading with the
   predicted path, as the servos would answer it (a 50 ms delay, then a
   70 ms lag). A reading drifting off the path holds the next keys until
   it settles (at most 3 holds a play). One rule stops every move: the model
   says how far he can tip each way before his centre of mass passes the
   edge of what he stands on. The player carries the error on at its present
   rate for as long as nothing could act on it yet. That is about 0.19 s if
   the board's balance corrects it, and 0.18 s if only a stop would. If the
   result is past that room on two readings in a row, the move stops as
   OFF BALANCE and he goes to its end posture or its landing. Lagging behind
   the move, where the model had him a moment before, never counts. When a
   move starts, the log names any frame that turns him faster than the
   board's balance can follow (50 degrees a second).
6. **Log.** Every move leaves a log line saying how far off the model it
   got, the peak servo load and the least margin from the tipping edge the model
   gave it, and the flight recorder keeps every frame. After a floor run,
   `python -m kilo.logs boot FILE.krec` checks every move of the boot against
   the model in one table, and `kilo log battery --write RECORDINGS` adds
   each play's dip to the battery table. The boot check also prints what the
   boot teaches the model, one table each: each play's peak servo load against
   the pack's voltage and whether it held or sagged; the margin each play
   had and whether it held, went off balance or fell; the pack at rest
   against the time spent lying, sitting, standing, walking and asleep; the
   board's balance correction in each pose it held; and the tip each trot's
   diagonals end with against the model's pendulum. `kilo log learn
   RECORDINGS` reads the same over every recording (and the plays the test
   fixtures hold) and fits them: servo strength against voltage, the margin
   that separates the plays that held from those that fell, the fall of the
   pack per state and how much faster it falls as it empties, the poses
   whose correction always goes the same way, the trot's rock number. Each
   fit says when the plays are too few for it.
   The boot check ends with what the run says about the model
   (`kilo.logs.errors`). Every number the model predicts and the recording
   measures becomes one residual, measured less today's model: each trick
   frame's nose up and roll, each held pose, each walk's turn and swing,
   each move's battery dip, each verdict against how the play ended, and
   the board's correction against its own law. Each residual is set beside
   the spread of the same quantity over the earlier boots with the same
   board protocol. One far outside that spread is a surprise, named with
   the model numbers and worklist items it bears on.
   `python -m kilo.logs errors` prints a score per area for every boot, so
   whether the model is getting better is one table.

Standing, sitting and resting are reached through intents
(`kernel/mind/intent/`). The mind reads the state estimate (standing,
sitting, resting, on a side, on his back, on end, moving, unknown), takes
the first step toward the goal from a generated table, plays it, and reads
the state again. It gives up after three failed steps and leaves him as he
is. From a side or his back the step is the get-up, at most three tries,
then limp. Only the get-up starts from there (a key's or the laptop's wish
while he is down, or by himself once he lies still); while he is down every
posture asked of the request module is refused with the reason.

What the mind holds about him now is one structure (`kernel/mind/state/`):
his battery, his posture (what was asked and by whom, what the estimate
says he is, and the one rule for down), who has the body (a move, the
get-up, a walk, a trick, a key's action, the self-measurement, a flash, the
behaviour, the board by itself) and the wish (what a key or the laptop asked
him to end up doing, and where it is on its way). Every gate reads these: the card saver,
light sleep, the idle moves, the distance guard, and the refusal of a
calibration change, a flash or an update while a move has him.

## Who may ask, and what happens when two ask

Priority: a person's key, then the guard's safety reaction, then the
behaviour and the idle moves.

- **A key sets the wish, and the newest wins.** A key press sets what he
  should end up doing (`kernel/mind/state/want.h`); there is no queue of
  keys. From wherever he is the remote takes him there through the request
  module: what moves him ends the safe way (a walk's planned stop, a trick's
  way back or landing, recorded as replaced by a key), from a side or his
  back the checked get-up comes first, sitting or resting a walk stands up
  first, then the key's move. A key that comes while an earlier one is on
  its way replaces it. The same key again goes on. The get-up is never
  stopped by a key. C7 clears the wish. The laptop's tricks and its stand,
  sit and rest set the same wish. The behaviour, the idle moves and the
  guard ask the request module themselves and wait while a wish is on its
  way.
- **A key always acts or signals refusal.** A key press does what the key
  says in every mode, or the eyes flash the refused signal and the log says
  why. It is never silent. `test_every_key_in_every_mode`
  (`kernel/host/tests/test_mind.cpp`) presses every key in every mode and
  checks this, and `test_the_newest_key_wins` presses keys in quick
  succession.
- **Refusals.** C7's freeze (only B6 and A7 act), a laptop holding the body,
  a move the model says tips him, too little battery, a get-up that is not
  possible (on his nose or tail) or does not get him up, and a forward walk
  into something the guard sees ahead.
- **The guard** overrides a key only for walking forward into an obstacle.
  Turning, backing up and B6 go through. While a key's trick plays the guard
  waits.
- **The behaviour and the idle moves give way.** A key during an idle move
  stops the move and acts. A trick key during the random mode plays its
  trick and the random mode goes on after. Any other key ends the random
  mode and acts.
- **Trick over trick.** The same trick's key while it plays changes nothing.
  Another trick's key brings the playing one down by its landing and plays
  the new one.
- **One maker.** The maker makes one trick at a time. Its order: a key,
  then the laptop, then the behaviour, then the idle moves. An ask replaces
  the move of anyone later in that order that is still being made or not
  yet played; that asker is told and never plays it. An ask is refused while
  someone earlier has a move being made or not yet played. A made move waits
  for its asker to play it, also while the trick before it lands, and the
  trick that plays or lands is never written over.
- **The laptop.** A laptop that takes control owns the body: keys are
  refused and the behaviour pauses until it lets go.

`docs/keys-and-signals.md` lists the keys and what the eyes show.

## The other parts of the mind

- **Link** (`link/`). One non-blocking state machine. It keeps one latched
  goal per type, re-sends active goals at 5 Hz, retries commands, and drops
  motion goals from before an epoch change. Everything it sends on its own
  stops when the main loop stops passing, so a hung mind trips the body's
  watchdog.
- **Distance guard** (`guard/`). Acts on the zone, green, blue or red, that
  the range (`perception/range.h`) has what is ahead of him in. Walking
  forward it stops him (blue) or backs him off (red); standing or sitting he
  looks, sits or leans back. Blue walking forward begins where he can still
  stop: the gap to leave, the way he goes until the stop begins (each delay
  taken once from the model, and a margin), and the stop's own way.
- **Behaviour** (`behaviour/`). The random mode: a behaviour tree under a
  selector scored from four drives (energy, curiosity, sociability,
  arousal), ticked at 10 Hz. The alive layer adds small idle moves of head,
  tail and body. Each is planned and watched like any move.
- **Flight recorder** (`record/`). Keeps every frame, log line, move and
  picture in 256 MB of RAM and saves it to the SD card, always, once a second, moving or not: a
  save's card calls run on the Pi's second core (`kernel/src/cores.h`),
  handed over 16 KB at a time, so a card call of 30 to 100 ms never holds up
  the main loop or a pose, and a power cut loses about the last second. The
  status line `card_calls` counts the calls each core made, and data that
  has waited 30 s for the card is a warning that says why. Pictures are most
  of the bytes, and they alone give way: when too much waits for the card,
  or recordings nobody has fetched fill most of it, first the raw pictures
  and then the reduced ones are left out, and a `SHED` record counts them.
  What the body, the plans and the requests write is never left out for a
  picture (`host.record_shed_*` in the spec). The card keeps the newest
  recordings up to what its partition holds, less a reserve
  (`docs/setup.md`). `kilo card PATH --fetch` (the
  card in a reader) and `kilo fetch --host` (over the network) copy every
  saved boot the repository's `data/` folder does not have yet, into the
  same files byte for byte (`mind/kilo/recordings.py`), with the card's
  flash result, and refresh `data/index.json` (`mind/kilo/logs/index.py`);
  `kilo runs --fetch` takes one run. The data is committed, so both
  machines and every later analysis have it (`data/README.md`).
  What the mind decides goes into the same stream as typed records, data
  the tools read rather than sentences they parse (`protocol/spec.toml`,
  "The typed records"): each move asked of the request module with its
  asker and answer, each play's begin, stop, verdict and end, each
  remote key's arrival and outcome with the reason for a refusal, his
  posture (asked and is), who has the body and the wish on each change, the
  behaviour's choices, the loop's and the link's
  second, the build, the Pi's supply, and on every reading during a move
  what the watch expected, how far ahead it projected and the room it
  allowed. The log lines say the same for a person. On the laptop
  `mind/kilo/logs/events.py` is the one reader: it gives the same events
  from these records or, for recordings made before them, from the log's
  sentences. The watch's records cost about 1.3 kB a second while a move
  plays and the loop's 0.1 kB a second, against 3 to 4 kB a second for the
  whole recording. Every record carries the Pi's time when it was written; a
  frame from the board is stamped when the Pi reads it from the line, at
  most one pass of the main loop (a few milliseconds, at worst a pass that
  waited on something slow) after its bytes arrived.
  After each board boot the mind reads the board through the link
  (`link/body_reading.h`): its 16 calibration offsets and every param go
  into the log and, as frames, the recording, so a re-seated servo's zero or
  a changed param shows in the boot it happened in; a model param off the
  spec's default is a warning. It also turns on the board's own joint
  angles (`JOINTS`, the angles it drives after its limits, slew and balance)
  and raw accelerometer and gyro counts (`IMU_RAW`) once a second each:
  about 50 bytes a second on the link and 54 in the recording, against
  about 3.4 kB a second the recording takes at rest. At every tick they
  would cost 2.5 kB a second on the link (a tenth of its 25 kB a second)
  and 2.7 kB a second in the recording, nearly doubling it, and with
  `TELEMETRY` they would fill the board's 96-byte send buffer each walking
  tick. The mind's first log line names its build and every build option.
  The Pi has no clock: the index dates a boot by the laptop's clock, beside
  the mind's uptime when a network fetch reaches him during the boot, or as
  an upper bound by when the boot was first fetched.
- **The attitude's rate.** `TELEMETRY` (the attitude, the rates, the
  balance's correction, the support, the battery, the range) comes 25 times
  a second, and 50 during a walk and the self-measurement. The walker plans
  each 20 ms tick against the last reading and the self-measurement looks
  for a tip that starts within a few ticks, so they need every tick. The
  trick player's watch stops a move on the second reading in a row past
  the model's room (`[loops.watch]` `over_readings`), 0.04 s after the
  first at 25 a second and 0.02 s at 50. 25 a second halves the frame's cost: each is 41
  bytes on the link and 43 in the recording, about 1 kB a second either way
  at 25 a second, a third of the recording at rest. More than 50 a second is
  not possible without a faster board tick: the board measures and sends
  once a tick.
- **Host channel** (`net/`). The laptop's `kilo --host` over TCP port 5300.
  Frames travel inside a Noise KN channel. The kernel has the laptops'
  public keys built in (`kernel/keys/authorized_keys`) and holds no secret.
- **Flashing and updates** (`flash/`, `update/`). At boot the mind reads
  `body.json` on the card and reprograms the board if it runs another
  build. If that flash fails, `body-result.txt` on the card says so and
  the same image is not tried again until a card write replaces it, so a
  bad image costs one try per card write, fresh cards included. A flash
  is refused while the pack at rest is below the flash battery mark (at
  boot the check waits for the board's first reading, and with Kilo still
  that is the pack at rest) and while he walks or plays a trick. `kilo update --host` does over the network what `kilo card` does
  on the card: it flashes the board and keeps its image on the card as
  `body.bin`/`body.json`, then writes the new kernel to the card and the
  mind reboots into it; both steps are refused as a flash is. No previous
  kernel or board image is kept: to go back, build that commit and write
  it, and a kernel that does not come back is replaced with the card in a
  reader (`kilo card`).
- **The SD card** holds nothing the repository does not: a new card written
  from it is the same Kilo. `kilo card` writes every file from the source
  (`docs/setup.md` lists them) and the boot count: each boot is numbered
  one above the highest boot file in `kilorec/`, and the write leaves
  `kilorec/bN.known`, N the highest boot `data/` holds, so a fresh card goes
  on from the boots already fetched and the battery table and `data/`
  never see a number twice.
- **Light sleep** (`power/`). After A7, or lying idle in REST, the servos go
  off and then the Pi idles between passes. A key wakes him.
- **Self-measurement** (`measure/`). C5 twice runs a routine of small
  standing moves. `kilo measure fit` turns its recording into corrections
  and `kilo model apply` writes them to the spec.
- **Camera** (`camera/`, `kernel/src/camera.h`). The ribbon camera sends
  640x480 frames, 15 a second, into the Pi's memory by itself. The mind
  keeps the newest whole one with its number and the time its last pixel
  arrived; code on the Pi holds it, reads it where it lies and lets it go,
  and a held frame never changes. The laptop asks for a frame, or for the next one after a number, over
  the host channel (`kilo camera status`, `snap`, `stream`); the mind sends
  the sensor's raw values a few hundred bytes a pass, and the laptop works
  out the colours (`mind/kilo/camera.py`). A raw frame is 384 kB. With no
  camera connected the log has one warning and the rest of the mind runs as
  before.
- **Sight** (`camera/vision.h`, `camera/stages.h`). The Pi's third core looks
  at each frame. The stage `reduce` averages it to a grey 80x60 picture, 8x8
  of the sensor's pixels to one, small enough to keep every one; the newest
  few stay in memory for the stages to come. Every 5 s `raw_pack` keeps one
  frame whole. Both go into the recording with the frame's number and
  nothing else: which way the head pointed is in the body's streams, at the
  same time. `kilo.logs pictures` says how the stages kept to their time and
  what was left out, and `--export` writes the pictures as PNG files.
- **Pictures and the repository.** The repository is public and keeps no
  picture. Its filter (`mind/kilo/pictures.py`), which every fetch goes
  through, puts each picture's size and SHA-256 in its place; the pictures
  go to a store outside the repository (`~/kilo-logs/pictures/`), and the two
  together give the recording back byte for byte.
- **The picture's own motion** (`vision/self_motion.h`). From two
  reduced pictures in a row: how far the picture shifted and turned, what
  each block of it did, and how far that can be trusted. It matches
  blocks of the picture and takes the motion most of them share, so a
  thing that moves by itself is outvoted. It knows only the pictures;
  whether he moved or the world did is for the gyro and the head to say.
  A function with no caller on the Pi yet (worklist item 70).
- **Sound** (`sound/`). Plays packed WAV files on the Pi's audio jack. No
  speaker is wired, so nothing may depend on being heard.

## Rules that constrain changes

- Plan every move on the one model. No special-case constants.
- The body takes poses and corrects error itself. Do not make the mind drive
  joints tick by tick around the body's balance, and do not move decisions
  that need the model onto the body.
- A key press acts or gives the refused signal. Nothing is silent:
  diagnostics go to the log.
- An eye signal exists only for something the person beside Kilo can act on.
- New replaces old. A replaced gait, move or kernel is deleted; git keeps it.
- After changing `protocol/spec.toml`, run `protocol/gen.py` and
  `protocol/vendor.py`. The generated copies in `body/src/proto`,
  `kernel/mind/proto` and `mind/kilo/protocol` are never edited by hand.
- The mind's main loop never blocks. Long work (planning a move) is done a
  slice per pass; saving to the card runs on the second core, and the loop
  itself reads the card only when nothing moves.

## The account of streams

Every stream there is, from the table in `protocol/spec.toml`. A derived one
names the stage that makes it and what it is made of. "On change" is a
stream with no rate of its own. The sinks are the card, the network and the
repository; "all" is every record to each. The last column says where a
stream is not yet what it should be; the worklist has the items.

<!-- the account of streams: protocol/gen.py -->
| Stream | Kind | From | Recorded as | A second | Sinks | Read by the mind | Read on the laptop | What is wrong with it |
|---|---|---|---|---|---|---|---|---|
| TICK | timing | board | RX TELEMETRY.tick | 25 | all | link/body_state.cpp, tricks/player.cpp | logs/walkrec.py, logs/watch.py |  |
| PITCH | belief | `imu_fusion` of gyro, IMU_RAW | RX TELEMETRY.pitch | 25 | all | state/pose.cpp, state/posture.cpp, tricks/player.cpp | logs/watch.py, logs/errors.py, logs/learn.py | derived on the board from the gyro and an accelerometer whose own readings are not recorded |
| ROLL | belief | `imu_fusion` of gyro, IMU_RAW | RX TELEMETRY.roll | 25 | all | state/pose.cpp, state/posture.cpp, tricks/player.cpp | logs/watch.py, logs/errors.py, logs/learn.py | as PITCH |
| RATE_PITCH | reading | gyro | RX TELEMETRY.rate_pitch | 25 | all | state/pose.cpp, tricks/player.cpp, engine/walker.cpp | logs/learn.py, logs/walks.py |  |
| RATE_ROLL | reading | gyro | RX TELEMETRY.rate_roll | 25 | all | state/pose.cpp, tricks/player.cpp, engine/walker.cpp | logs/learn.py, logs/walks.py |  |
| RATE_YAW | reading | gyro | RX TELEMETRY.rate_yaw | 25 | all | engine/walker.cpp, state/pose.cpp | logs/walks.py, logs/wall.py |  |
| DISTANCE | reading | ultrasonic | RX TELEMETRY.dist_mm | 25 | all | guard/guard.cpp | logs/wall.py |  |
| BATTERY_MV | belief | `pack_filter` of BATTERY_RAW | RX TELEMETRY.batt_mv | 25 | all | power/battery.cpp | logs/battery.py, logs/lowpack.py, logs/learn.py | scaled and smoothed on the board; the raw counts it is made from are in BATTERY_RAW, but the readers here still take this one |
| BOARD_MODE | belief | board | RX TELEMETRY.mode | 25 | all | state/posture.cpp, tricks/player.cpp, intent/intent.cpp | logs/errors.py, logs/lowpack.py, logs/learn.py |  |
| OWNERS | belief | board | RX TELEMETRY.owners | 25 | all | - | - | nothing reads it: only `kilo status` prints it |
| BOARD_FLAGS | belief | board | RX TELEMETRY.flags | 25 | all | state/posture.cpp, tricks/player.cpp | logs/errors.py, logs/learn.py, logs/lowpack.py |  |
| LAST_RX_SEQ | timing | board | RX TELEMETRY.last_rx_seq | 25 | all | - | - | nothing reads it: only `kilo status` prints it. It would give the link's delay |
| LIMITED | residual | `board_limits` of POSE | RX TELEMETRY.limited | 25 | all | - | logs/boot.py, logs/decode.py | the mind never looks at it: a leg cut short in a move is seen only on the laptop |
| REF_PITCH | prediction | `board_reference` of POSE | RX TELEMETRY.ref_pitch | 25 | all | state/pose.cpp, engine/walker.cpp | logs/errors.py, logs/walkrec.py | the board's own set-point, between the attitudes of the two POSE keys around its tick (in a posture, that posture's): nothing works it out again from the keys to check it |
| REF_ROLL | prediction | `board_reference` of POSE | RX TELEMETRY.ref_roll | 25 | all | state/pose.cpp, engine/walker.cpp | logs/errors.py, logs/walkrec.py | as REF_PITCH |
| CORR_PITCH | command | `board_balance` of PITCH, RATE_PITCH, REF_PITCH, SUPPORT | RX TELEMETRY.corr_pitch | 25 | all | state/pose.cpp, engine/walker.cpp | logs/errors.py, logs/learn.py, logs/walks.py |  |
| CORR_ROLL | command | `board_balance` of ROLL, RATE_ROLL, REF_ROLL, SUPPORT | RX TELEMETRY.corr_roll | 25 | all | state/pose.cpp, engine/walker.cpp | logs/errors.py, logs/learn.py, logs/walks.py |  |
| POSE_QUEUED | timing | board | RX TELEMETRY.pose_queued | 25 | all | - | logs/walkrec.py |  |
| SUPPORT | belief | `board_reference` of POSE | RX TELEMETRY.support | 25 | all | state/pose.cpp, state/posture.cpp | logs/errors.py, logs/learn.py, logs/watch.py | in a stream what both POSE keys around the board's tick stand on: nothing works it out again from the keys to check it |
| TICK_LOAD | timing | board | RX TELEMETRY.tick_load | 25 | all | - | logs/analysis.py |  |
| BOARD_RX_ERR | timing | board | RX TELEMETRY.rx_err | 25 | all | - | logs/analysis.py | the mind only prints it in a status line |
| EPOCH | belief | board | RX TELEMETRY.epoch | 25 | all | link/body_state.cpp, link/serial_link.cpp | logs/walkrec.py |  |
| HELLO | belief | board | RX HELLO | on change | all | link/serial_link.cpp | logs/events.py, logs/index.py, logs/lowpack.py |  |
| JOINTS | command | board | RX JOINTS | on change | all | - | - | nothing reads it and nothing asks the board for it (SET_STREAM keeps it off): the joints' angles as sent to the servos are not in a recording |
| BATTERY_RAW | reading | pack | RX BATTERY_RAW | 10 | all | - | logs/boardbatt.py |  |
| IMU_RAW | reading | gyro | RX IMU_RAW | on change | all | - | - | nothing reads it and nothing asks the board for it: the accelerometer is in no recording |
| ACK | belief | board | RX ACK | on change | all | link/serial_link.cpp | logs/trickrec.py |  |
| EVENT | reading | remote_eye | RX EVENT | on change | all | mind.cpp | logs/boot.py, logs/learn.py, logs/lowpack.py | one frame carries many sources: the remote's keys, and the board's own falls, resets, limits and battery marks |
| CAL_VALUES | belief | board | RX CAL_VALUES | on change | all | link/body_reading.cpp | logs/index.py |  |
| PARAM_VALUE | belief | board | RX PARAM_VALUE | on change | all | link/body_reading.cpp | logs/index.py |  |
| EEPROM_DATA | belief | board | RX EEPROM_DATA | on change | all | - | - | asked for only by a laptop on the board's own cable; nothing reads it in a recording |
| PONG | timing | board | RX PONG | on change | all | - | - | asked for only by a laptop on the board's own cable; nothing reads it in a recording |
| STATS | timing | board | RX STATS | 1 | all | mind.cpp | logs/events.py, logs/boot.py, logs/lowpack.py | stack_free_min, i2c_err, imu_stale and dmp_rate_hz are read by nothing |
| PCA_COUNTS | command | board | RX PCA_COUNTS | on change | all | - | - | asked for only by a laptop on the board's own cable; nothing reads it in a recording |
| BOARD_LOG | belief | board | RX LOG | on change | all | - | - | debug builds of the board only; nothing reads it |
| POSE | command | `engine` of TICK, PITCH, ROLL, REF_PITCH, REF_ROLL, CORR_PITCH, CORR_ROLL | TX POSE | on change | all | state/pose.cpp | logs/watch.py, logs/learn.py, logs/walkrec.py | one frame carries a command (the feet or joints) and a prediction (the attitude and the support) |
| SET_POSTURE | command | mind | TX SET_POSTURE | on change | all | - | logs/boot.py, logs/learn.py, intent/replay.py |  |
| SET_HEAD | command | mind | TX SET_HEAD | on change | all | - | logs/wall.py |  |
| SET_BODY_POSE | command | mind | TX SET_BODY_POSE | on change | all | - | - | the mind never sends it |
| SET_BALANCE | command | mind | TX SET_BALANCE | on change | all | - | logs/errors.py |  |
| SET_EYES | command | mind | TX SET_EYES | on change | all | - | - | nothing reads what the eyes showed |
| BEEP | command | mind | TX BEEP | on change | all | - | - | the mind never sends it |
| HELLO_REQ | command | mind | TX HELLO_REQ | on change | all | - | - | nothing reads it: its answer, HELLO, is what counts |
| HEARTBEAT | command | mind | TX HEARTBEAT | 10 | card, network, repository: count | - | logs/flight.py |  |
| PING | command | mind | TX PING | on change | all | - | - | nothing sends it on Kilo |
| SET_STREAM | command | mind | TX SET_STREAM | on change | all | - | - | nothing reads it: the rate it asks for shows in TELEMETRY |
| STATS_REQ | command | mind | TX STATS_REQ | 1 | all | - | - | nothing reads it: its answer, STATS, is what counts |
| PCA_READ | command | mind | TX PCA_READ | on change | all | - | - | nothing sends it on Kilo |
| CAL_GET | command | mind | TX CAL_GET | on change | all | - | - | nothing reads it: its answer is what counts |
| CAL_SET | command | mind | TX CAL_SET | on change | all | - | - | nothing reads it: a change of the servos' zeros is known only from the next CAL_VALUES |
| CAL_SAVE | command | mind | TX CAL_SAVE | on change | all | - | - | nothing reads it |
| CAL_REVERT | command | mind | TX CAL_REVERT | on change | all | - | - | nothing reads it |
| IMU_OFFSETS_SET | command | mind | TX IMU_OFFSETS_SET | on change | all | - | - | nothing sends it on Kilo |
| PARAM_GET | command | mind | TX PARAM_GET | on change | all | - | - | nothing reads it: its answer is what counts |
| PARAM_SET | command | mind | TX PARAM_SET | on change | all | - | - | nothing reads it: a change of a board parameter is known only from its answer |
| EEPROM_READ | command | mind | TX EEPROM_READ | on change | all | - | - | nothing sends it on Kilo |
| REBOOT | command | mind | TX REBOOT | on change | all | - | - | nothing sends it on Kilo |
| PLAN | prediction | `engine` of TICK, PITCH, ROLL | PLAN | on change | all | - | logs/walkrec.py | its pitch, roll and support are POSE's of the same tick |
| PLANNER | residual | `engine` of PITCH, ROLL, REF_PITCH, REF_ROLL | PLANNER | on change | all | - | logs/walkrec.py |  |
| MARK | belief | mind | MARK | on change | all | - | logs/walkrec.py, logs/trickrec.py, logs/watch.py | facts as text the tools parse: a walk's goal, timing and end, a move's path on the model, the guard's zones, the self-measurement |
| LOG | belief | mind | LOG | 1 | all | - | logs/boot.py, logs/events.py, logs/index.py | sentences for a person; many say again what a typed record holds, and light sleep and flashing are recorded nowhere else |
| RUN | belief | mind | RUN | on change | all | - | logs/flight.py, recordings.py |  |
| PLAY_BEGIN | command | mind | PLAY_BEGIN | on change | all | - | logs/events.py, logs/watch.py, logs/index.py | holds copies of BATTERY_MV, BOARD_MODE and both builds |
| PLAY_END | belief | mind | PLAY_END | on change | all | - | logs/events.py, logs/index.py | holds copies of BATTERY_MV and BOARD_MODE |
| PLAY_STOP | command | `play_watch` of WATCH | PLAY_STOP | on change | all | - | logs/events.py, logs/watch.py |  |
| PLAY_VERDICT | residual | `play_watch` of PITCH, ROLL, WATCH | PLAY_VERDICT | on change | all | - | logs/events.py, logs/battery.py, logs/watch.py | a residual (the worst reading off the path) and a prediction (load, margin) in one record; copies the reading at the worst |
| KEY | reading | mind | KEY | on change | all | - | logs/boot.py, logs/decode.py, logs/index.py | the key itself is EVENT's; this record is what became of it |
| STATE | belief | `state_estimate` of PITCH, ROLL | STATE | on change | all | - | logs/events.py | written by no mind any more; POSTURE holds it. Old recordings have it |
| CHOICE | command | mind | CHOICE | on change | all | - | logs/boot.py |  |
| WATCH | residual | `play_watch` of TICK, PITCH, ROLL, RATE_PITCH, RATE_ROLL | WATCH | on change | all | - | logs/watch.py | holds the model's path beside the residual; the prediction has no stream of its own |
| LOOP | timing | mind | LOOP | 1 | all | - | logs/boot.py | the loop's time and the link's error counters in one record |
| BOOT | belief | mind | BOOT | on change | all | - | logs/boot.py, logs/index.py | record_save is always 1 |
| PI_POWER | reading | pi | PI_POWER | on change | all | mind.cpp | logs/lowpack.py | RESTARTED holds a copy of STATS' uptime |
| REQUEST | command | mind | REQUEST | on change | all | - | - | nothing reads it but a test |
| BATTERY | belief | `battery_now` of BATTERY_MV, BOARD_MODE, EVENT | BATTERY | on change | all | request/request.cpp, power/battery.cpp | logs/battery.py, logs/learn.py | holds a copy of BATTERY_MV, and the model's marks (need, tired, clear), which do not change |
| POSTURE | belief | `state_estimate` of PITCH, ROLL, RATE_PITCH, RATE_ROLL, RATE_YAW, BOARD_MODE, SET_POSTURE | POSTURE | on change | all | state/posture.cpp, request/request.cpp | logs/watch.py, intent/replay.py | holds a copy of PITCH and ROLL |
| ACTIVITY | belief | `activity_now` of BOARD_MODE, REQUEST | ACTIVITY | on change | all | state/activity.cpp, mind.cpp | - | nothing on the laptop reads it but a test |
| WANT | belief | mind | WANT | on change | all | state/want.cpp, remote/remote.cpp | - | nothing on the laptop reads it but a test; a key's outcome is in KEY as well |
| CAMERA | belief | `camera_now` of FRAME | CAMERA | on change | all | mind.cpp | - | nothing on the laptop reads it but a test |
| FRAME | reading | camera | FRAME | 15 | all | camera/vision.cpp | logs/events.py, logs/pictures.py | the sensor's own exposure and gain are not in it |
| REDUCED | belief | `reduce` of FRAME | REDUCED | 15 | card, network: all; repository: digest | - | logs/events.py, logs/pictures.py |  |
| RAW | reading | `raw_pack` of FRAME | RAW | 0.2 | card, network: every; repository: digest | - | logs/events.py, logs/pictures.py |  |
| TIMING | timing | mind | TIMING | 15 | all | - | logs/events.py, logs/pictures.py |  |
| SHED | timing | mind | SHED | on change | all | - | logs/events.py, logs/pictures.py |  |

The streams with a rate of their own come to 151 KB a second on the card, 149 of them pictures (`mind/kilo/streams.py` works it out from the table).

<!-- end of the account -->
