# How Kilo works

Kilo is a Petoi Nybble with a Raspberry Pi 2 B mounted on its NyBoard. Two
programs run on him. The board's firmware (`body/`, called the body) moves
the joints and keeps him safe. The Pi's kernel (`kernel/`, called the mind)
decides what he does. They talk over a serial line with the messages defined
in `protocol/wire.toml`.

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
vision against the gyro per picture, the camera's light per picture, the
planner over seconds, and the
laptop over a whole run, adjusting the model's numbers. Trying new numbers
for a stage that only observes needs only a recording; anything that changes
what he does feeds back through the world and needs the model of his body in
the loop.

**Real time.** This runs on a small computer beside a control loop that must
not be delayed. A stage run by the mechanism below has a time budget and
records how long it took; that timing is a stream. A stage that overruns
skips and says so. The control loop's core is never borrowed. Nothing is
copied or allocated while running: buffers are fixed, a stage reads its input in place and writes its
output once. The graph of streams and stages is fixed when the program is
built: names are for people, and in the program a stream is a fixed slot and
a stage a direct call, generated from one table. Each stream has a stated
rate. Every delay is a number the model holds and the recordings measure.
Speed is spent where the timing stream shows it is needed.

One table lists the streams: each one's source or stage, its inputs, its rate,
where it goes and what reads it. A stream nothing reads is a defect. The
table is `protocol/streams.toml`; `python -m kilo.streams` prints the
account of every stream from it. The table states facts: what is wrong with
a stream is an item of `docs/known-gaps-worklist.md`.

In the program (`kernel/mind/stream/`), a stage is a plain function: its
input and its output are slots in memory, given to it by reference, and it
knows nothing of the hardware. One place runs them all and holds each to its
budget: a stage that ran over is left out of the next run, and one whose
input is already too old is left out of this one; either way its `TIMING`
record says so. A stage a control loop acts on (`loop` in the table) is
never left out: its runs are summed once a second into `TIMES` (how many,
their time, the longest), and a run over budget is a `TIMING` record
besides. A stage that is too long for the control loop runs on a core
of its own, and its output reaches the loop through a queue neither side
waits at. Only the loop writes the recording. What he is and his battery
(`state/sensed.h`, `power/battery.h`) are stages of the control loop itself:
each reading of the board goes through both before anything acts on it. So
is making a move (`engine/make.h`): a trick, the way from one posture to another,
a small move and the get-up are asked of one stage and made a slice at a time; what
was asked is recorded, so the laptop makes the same move again. So
are the three of the watch (`watch/stages.h`), the two of the pack
(`power/draw.h`), a move's two before it plays, what the model says of it
(`engine/predict.h`, a slice at a time) and the one check of it
(`engine/check.h`), the arbiter (`state/owner.h`), which says who has the body,
and a walk's five: its plan (`engine/solve.h`), how that has him sway and turn,
how far he leans off it (`engine/sway.h`), the gyro's offset and the heading
hold (`engine/heading.h`). So are the three of touch: where he should be if nobody touches
him, and whether a move of his own, or a fall, is why he is not (`perception/touch.h`); how far he is off that; and
what it is, tilted, picked up, tapped, petted or startled, with what he sees
(`perception/percepts.h`).

A stage is handed the model's numbers with its inputs. So `python -m kilo.logs
stages FILE` runs the same code over a recording, says where it now gives
something else than he recorded, and with `--set` shows what another number
would have made of the same readings.

His sources are held against each other by four stages (`kernel/mind/cross/checks.h`), which
watch and record and change nothing he does, but the first: when each reading of the
board was taken, by the mind's clock (`BOARD_CLOCK`). Every reader goes by
that time and not by when the mind read it (`state/reading.h`), a play by the
board's tick itself, which its keys count in. A fifth (`cross/landing.h`) says when
he came down hard from his feet (`HARD_LANDING`): the gyro had him turning faster than any
landing he stands through, and the accelerometer felt the floor stop it. The board tells
a fall only by an attitude past its limits, and one onto his face ends nearly level; for the run card and for what is
counted for and against a move it is a fall like the board's own.
A sixth stage (`cross/settle.h`) says when the
board's attitude is to be believed: for some seconds after the board starts it is
up to 50 degrees off while its sensor finds level (the board says so itself,
`SETTLING`, until its accelerometer points where the attitude has up; for a recording of an
older board the model has how long), and until then
nobody goes by it: he is in no posture, nothing touches him, nothing is
compared with the model, no trick or walk starts, and his eyes stay dark until he is first ready. That has an end, the same number on
the board and in the mind (`[board_imu]` `settled_most_ticks`): past it the attitude is
taken as it is, so he can be commanded and the watch compares. `SETTLED` says when
the wait began, how it ended, how many samples failed the test and by how much the last
one did; the run card counts the starts never confirmed; his eyes give the refused
signal; and he does not get up by himself until the two have agreed after all. The same holds
after a start of the mind alone (every update): the board's wait is long over and the mind has
not seen how it ended (`UNSEEN`), so it compares by itself, 0.2 s when they agree. And when the
board says that its motion sensor has failed (`FAULT`), the attitude stands still and is not
believed: what moves him is stopped the ordinary way, and from any posture he is laid down by
the planned move, the only one that plays then, unwatched (`Mind::blind_step`). It is a request
like any other, asked by the mind itself: a laptop's hold and the calibration pose refuse it, and it is asked again
as that is over. Nothing goes by the readings until the board has started the sensor again. His attitude as the
gyro's samples carry it on from a moment before, less the board's, and the
accelerometer's up less it while he is still (`TILT_*`). The joints as the
commands have them, less what the board puts out (`JOINTS_*`); where the
head is, is one belief (`state/pose.h`), carried on a tick at a time by the
board's own code, compiled into the mind (`state/board_head.h`). How a
picture should have moved by the gyro and the head, less how it did
(`SIGHT_*`), on sight's core. What each source is off by, how noisy and how
late it is, is `[sources]` in the model, each number measured or marked as
not measured with what would measure it. `python -m kilo.logs sources` runs
the checks over a recording, says where two sources disagree and when, and
measures each lag again (`kernel/mind/learn/lag.h`: one way for every pair);
`refresh` says when a lag is no longer the model's.

The board's code is held to the same rule: `python -m kilo.logs board` runs it
(`body/src/core`, unchanged) over a recording, tick by tick, on the frames he
was sent and the readings he took, and holds what it then says of itself (its
reference, its correction, the feet it goes by, what a limit cut, its mode, the joints it drives, its events) against what the board did
say. What is left over says where the board on Kilo is not the board of this
source, and when. The steps of its tick are stages too (`[board_stages]`), each
with a budget, together the tick; the board times them and tells each once a
second (`BOARD_TIMES`).

What makes a stream without being run this way is listed in the table as a
part, not a stage: the camera's state, and the attitude, which the motion
sensor's own chip makes of its samples.

The state estimate's stage makes several streams at once: his posture
(`POSTURE`), how still he is (`STILL`), how far off what is ahead of him is and
in which zone (`RANGE`), whether it comes at him (`APPROACH`), and how far his
attitude is from the model's for the posture he is held to be in
(`POSTURE_ERROR`). Each is
recorded when it changes, so the last record before a moment holds then.

**Learning.** What his recordings teach the model is in the same form, one
level up: the stages of `[learning]` in `protocol/streams.toml`, run over the
recordings on the laptop by one mechanism (`tools/kilo/logs/learning.py`; every
fetch's `refresh`). A stage over a boot reads the boot's streams and makes
streams of what it shows: how each play ended, whether his legs held and what
it asked of his servos, what it took from the pack, how each stretch of a walk
turned him, how late each source was. They are kept in `data/learned.json`, a
row a line, so a change of the code or of the model shows there as the plays
it changed. A stage over all boots reads those rows alone and makes numbers
of the model. Each number of `protocol/learned.toml` is set by exactly one
stage, which the table names (`protocol/gen.py` refuses anything else).

A stage's row names all it reads: the streams, the model's numbers and the
code. The refresh runs it again over a boot when one of these is not what its
rows were made from, and only then, and says which stage it ran, over which
boots and why (`kernel/mind/learn/stages.h`).

A learned number has a residual like any prediction: what it leaves of a boot
it was not learned from. It is fitted again without each boot in turn and put
to that boot (`kernel/mind/learn/held_out.h`). Kept beside the number, with the
boots, the bodies and how many readings it rests on (`[evidence]` in
`learned.toml`), it says how far the number can be trusted. A number that tells
a boot left out no better than no number would is not known, and the refresh
says so after every fetch, and leaves it as it is: what to do about it is a person's
to say. When the residual of an estimate got worse, the new value is told and
not written (`kernel/mind/learn/evidence.h` holds these rules). A tally, which says what happened and not what will (what he has
been shown to hold, the battery a move took), is written whatever it leaves.
How much evidence is enough, for a number and for what is expected of a
move, is one table: `[loops.evidence]` in `model.toml`. What is expected has a
residual too: each recorded play is judged by what the other boots showed, as
the mind would have judged it, and every refresh says how many it would have
got wrong and which. `python -m kilo.logs limits` says of each move what is
expected of it and what that rests on.

A gain, a wait or a number of the body that nobody measured is scored the same
way (`kernel/mind/learn/score.h`): the stage it belongs to is run over the
recordings with other values, and what is left of its residual with each is
added up, boot by boot. `python -m kilo.logs scores` says which value the
recordings prefer, and whether that value, chosen without a boot, tells that
boot better than the model's does. Nothing is set from it. What acts on him
cannot be scored so: with another value he would have gone another way than the
one recorded.

What a play is evidence of (his legs held or gave way, he kept his balance or
fell), what a held pose is, what a play took from the pack and how the battery
a move needs follows are defined once, in `kernel/mind/learn/` (not in the Pi's
image), for the limits, the reports and the errors alike. They read the same
records with the same reader, stillness and body model as the stages on Kilo
do, and take the range, the gyro's offset, the pack at rest and what draws on
the pack from the mind's own code run over the recording. So are the residuals
of his loops: `refresh --evidence` says of each bound a loop goes by how many
readings were past it and how close to it the usual ones come.

What no recording says yet is a table too: `data/plan.toml` lists each
measurement the model lacks, what the owner does for it, which number it sets,
and what a recording must hold to answer it. `python -m kilo.logs plan` prints
it, and the refresh says what a fetch has answered.

## The layers

| Layer | Where | What it does |
|---|---|---|
| Body | ATmega328P on the NyBoard, `body/` | The 50 Hz loop: reads the IMU, reaches the poses the mind sends, balances, enforces joint limits and slew, runs the reflexes, times the ultrasonic echo, decodes the IR remote, drives the eyes and buzzer. |
| Mind | Pi 2 B, bare-metal C++ on Circle, `kernel/` | Plans every move on the body model, streams it, watches it, maps remote keys to actions, runs the distance guard and the behaviour, records everything, serves the laptop. |
| Laptop | `tools/`, the `kilo` command | Talks to the mind over TCP, writes the SD card, reads recordings, judges the model against them. It calls the mind's own code, the body model, the engine, the dynamics that stand in for the floor (`kernel/mind/sim/`) and what a recording teaches the model (`kernel/mind/learn/`), as a library (`tools/kilo/core/`). |

Anything that must react within about 100 ms, or must still work when the Pi
hangs, runs on the body.

The mind's portable core is `kernel/mind/`. It builds into the Pi kernel
(`kernel/src/` holds the Circle glue) and into a Linux program,
`kilo-mind-host` (`kernel/host/`), which the tests run against a virtual
body built from the body's own C++ core. The laptop's Python loads the same
code as a library (`kernel/host/core/`, `tools/kilo/core/`): what the engine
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
  goes limp. `TELEMETRY` says DOWN while he is past those angles, also where
  the reflex is off (a low pack, a lost link, a get-up). On the hind feet and the tail's tip (a stream whose keys say
  so: the rear-up's stand, nose up by design) the pitch's limit is 85°;
  going over backward from there he passes upright and the roll trips it. The body has no get-up of its own. Getting up is a move the
  mind plans and streams with the `FALL_OK` flag.
- **Battery.** The body goes limp below 5.0 V (2.5 V a cell) held for a
  second, until a restart: the one guard on the cells under load. Just above
  it, below 5.1 V for 5 s, it lies down and refuses motion. No fall reflex acts
  meanwhile, but if he goes over the board says so (`TELEMETRY` `DOWN`), and
  for the mind he is down from that moment: it starts nothing into it and
  leaves the board to finish. It reads the pack
  against its own 5 V, which sags with the pack below about 6.4 V (a guess
  from the regulator and diode on the board), so it also reads its 1.1 V
  reference and scales the pack's reading by how far the 5 V has sagged
  (`STATS batt_scale_pm`).
- **Boot.** A cold boot stays limp because the pose is unknown. The body
  never stands without the mind.

Every number of the body's loops is in the spec and compiled in: the
watchdog times and the battery thresholds (`[[params]]`), the balance's gains
and shape (`[balance]`, the same gains the mind sends when it switches the
balance on), the fall's angles and times (`[fall]`), the reflexes' times
(`[reflex]`) and the battery reading's filter and dwell
(`[board_battery]`). So are his servos' zeros and the gyro chip's offsets:
nothing is kept only on the board. The laptop reads the parameters and the
calibration back through the mind (`kilo param`, `kilo cal show`).

## One model

Everything the software knows about Kilo's body is in two files of
`protocol/`. `model.toml` is kept by hand: the leg parameters, masses, servo
strength, calibration zeros, tail, outline, head, the camera's motion.
`learned.toml` is what his recordings teach, the only one a tool writes: the
corrections, the servos' lag, how he travels and turns, the axis his head
pans about and what its servos turn of what they are told, and the
battery's table. They are parts of one model, split by who changes them. With
`wire.toml` (the messages and records) and `streams.toml` they are the spec,
loaded as one by `protocol/py/kilo_spec.py`, which refuses a key that is in
two files. Every number says where it is from, in one of six words:
measured, learned (a tool writes it), given, derived from others, his style,
or chosen, and then what would measure it and which item of the worklist
that is (`protocol/standing.toml`, and beside the body's own numbers
`[model.about]`). The generator refuses a number that does not say.
`python -m kilo.numbers` counts them by it, which is how much of the model
is measured, and says of each chosen number what it waits for: a run of the
plan (`data/plan.toml`), work on the laptop, or nothing that is planned. A
number typed in the code instead is found by a scan (`python -m kilo.typed`)
and refused unless `protocol/typed.toml` says why it is none of the model's.
`protocol/gen.py` turns the spec into headers for C and modules for Python.
Every build, and every import of `kilo.protocol`, runs it first, and nothing
it makes is committed, so no program can hold an old number. `BodyModel`
(`kernel/mind/planner/model.h`, `tools/kilo/planner/model.py`) is the model
the engine works on. It is made from one structure that holds every number
(`ModelNumbers`, generated), and so are the stages and the beliefs. Give that
structure another number and the same code runs with it: that is how a
recording is replayed with a changed gain (`kilo.logs stages --set`), how
the recorded plays are made again with another limit (`kilo.logs moves --set`), and how
a number comes to be measured. The few that cannot be given are listed with why
(`[built_in]` in `protocol/standing.toml`). The board, which has no room for structures,
gets its own few as constants.

The numbers the mind's loops and beliefs act by (gains, limits, waits,
counts) are in `model.toml` too, `[loops.*]`, a table each: the heading hold,
the pose feed, the watch, the walk and each gait, the righting and the
other moves, the self-measurement and the intent; how still
he is, the posture belief, the distance reading and its zones, the distance
guard, the percepts, the battery, and the behaviour: what he feels, how he
chooses, and how far and fast his small moves go while he idles. Most are
chosen or tuned by hand; the few measured say from what.

What several parts ask about is worked out once and held in Kilo's one state
(`state/kilo.h`), and each part reads it. How still he is
(`perception/stillness.h`) comes from the gyro and the attitude, by a few
named bounds: at rest, as still as on a floor, level enough to learn the
gyro's offset, calm. The posture belief, the get-up, the walker, the percepts
and the self-measurement each ask with a bound and a time of their own, and so
does the simulated get-up. How far off what is ahead of him is
(`perception/range.h`) is one filter of the distance sensor and one set of
zones, which the guard and the behaviour's percepts both read; the floor under
his nose while he lies comes through the same filter. Whether what is ahead
comes at him (`perception/approach.h`) is judged there too: how fast the range
closes, less what his own walk explains. While his own turning or tilting
swings the sensor's beam, the readings are of different things and nothing is
judged; that too is recorded (`APPROACH`). The bound he goes by is chosen; what the
measured one says of the same is recorded beside it.

How far one attitude is from another is worked out in one place (`util/angle.h`), for
the percepts, the watch, the estimate and the learning: a roll closes at 180 degrees,
and a pitch is reflected once he is upside down, so on his back and over a side the
plain difference is wrong by up to a whole turn.

No other file should hold a body number. `tools/tests/test_one_model.py` fails
if one repeats a number of the model's outright. It does not see a number that
is derived from one, nor the few still typed in code: the sizes of the idle
moves (`kernel/mind/behaviour/alive.cpp`) and the gaits' speeds
(`kernel/mind/engine/gait.cpp`, repeated in `tools/kilo/calibration.py`). When Kilo does something the model did not predict, the fix is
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
   compiler refuses any other caller, and `tools/tests/test_one_path.py` fails
   on a second sender. Every request is recorded with who asked and what
   judged the motion. A posture goal the board carries out by its own
   transition (into the calibration pose, rest before a restart, the
   self-measurement's stance and stand) is recorded as unchecked: it goes at
   once, with no watch and no support. Where it is known how he
   stands as it begins, the model follows it as it goes, and what the check
   finds of it is recorded; it refuses nothing. The way out of the calibration
   pose is judged: followed on the model first, but not watched.
2. **Plan.** The movement engine (`kernel/mind/engine/`) makes the move from
   the model when it is asked. Posture changes (`posture.h`), walks
   (`gait.h`, `solve.h`, `walker.h`), the original Nybble's tricks read from
   `legacy/InstinctNybble.h` at build time (`skill.h`), and the designed
   moves: paw wash, stretch, pee, rear-up, get-up (`paw.h`, `stretch.h`,
   `pee.h`, `rear.h`, `pop.h`). Nothing is recorded and replayed, and the
   body stores no moves. The tricks (the original's, the paw wash, the
   stretch, the pee, the rear-up) are made by one maker (`maker.h`) for
   whoever asks, one at a time, a slice of each loop pass. Whichever engine
   makes a move, it is the stage `move_make` (`make.h`), and what it was asked
   (which move, from Kilo at which moment, with which numbers) is recorded.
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
   at rest there, the legs' give), and for how long each group of servos
   (front and hind shoulders, front and hind knees) carries more than each
   of a row of loads. It says he tips
   when, in any of those models,
   he comes to rest on something he only touches once he has gone over: his
   nose, back, the Pi, a top edge or a front shoulder. The trick dynamics on
   the laptop (`kernel/mind/sim/dynamics.h`, not in the Pi's image: momentum,
   the servos' lag, the legs' give) give the same verdict on every one of the
   original Nybble's tricks. They are the one simulated Kilo: they start from him at a
   moment, as the predictor does, and say him at each frame's end as one; with the board's own code
   in the loop (`kernel/host/core/board_loop.h`) they are what the simulator, the virtual
   body and the replay of a recording run. `kilo model score` replays every
   recorded walk and play so, from the posture the board last held and with the keys as they were
   sent, and says for each move how far the dynamics, and the keys' own attitudes, are from what he read;
   `--keep` writes that into `data/model-accuracy.json`, and a test holds the dynamics to it (`[loops.readers] worse_*`).
   `kilo model steady` says of each gait what share of his rocking they tell, also with the
   balance in the loop, how far he is off the plan, and how much the board corrects, his and the loop's. A topple onto the next foot, or a corner that rocks onto
   another stance, is a rock: reported, and kept out of the small idle moves,
   no more (Kilo made such rocks in scratch and come here and held). The
   posture planner asks the predictor before it takes a way: a way that tips
   him is set aside for its next best. When none keeps his weight as far inside
   as it is meant to and holds, the least bad is the move (`MADE` misses,
   `WAY_TIPS`): what is expected of it is the check's to say, as of any other,
   and a posture asked for is not refused for it.
   One check (`engine/check.h`) judges that prediction for every move, and
   says how the move is expected to end: he holds it, nobody knows (a probe),
   or he fails. It goes by his recorded plays, and where none says anything by
   whether the model has him go over. It refuses nothing for that: every trick
   he has may be played, one that failed the last time too, for the play is
   what tells. What was found and what was expected are recorded before
   anything moves (`FORESEEN`, `CHECK`), and `python -m kilo.logs moves` holds
   them against how the plays ended. What does keep a move from starting is a
   battery too low for it, a motion sensor that has failed, or a pose his
   servos cannot reach.
   A stop is a move too: into the planned way down, or straight back. It
   begins at the first tick that can still be changed, as a walk's quick stop does, from
   where the move has him then and on the feet he has down there; what the
   board still holds of the move is replaced. One description of it
   (`engine/way_out.h`) makes the keys that are sent and the ways that are
   followed beforehand like any move (`engine/stops.h`), from half way into
   each frame and from its end, while the move plays, in what a pass of the
   loop has left. They are recorded (`STOP_WAYS`): how many tip him, and what
   they ask of his servos. They refuse nothing, and they do not say how he
   lands: the predictor has no time in it, so a stop on two feet may still
   end hard.
   What his servos may be asked is not a typed number. It is what his
   recordings show (`[limits]`, `kernel/mind/limits/limits.h`): after every
   fetch the laptop puts the keys of every recorded play to the predictor
   and writes down what each group of servos carried and for how long, in
   the plays that held and in those where he did not rise (the watch's own rule
   `NOT_UP`). A move that
   asks no more than what held is expected to hold. One that asks as much as
   what gave way is expected to fail, unless more plays held as much. In
   between, or past anything tried, it is a probe, and the record says whether
   it is one step past what held (0.1 kg cm heavier and a quarter of a second
   longer, or as much as another group of the same servos held) or further.
   The watch is on in a
   probe as in any move, and its recording moves the limit, up or down. His
   balance is judged the same way beside the predictor's verdict: a named move
   that has not played yet is a probe, unless the model says plainly that he
   tips, and one that failed as often as he held it is expected to fail: he fell in
   it, or the watch had to stop him off balance, since nobody knows whether he
   would have come back. The posture he began it in counts, too: what he holds
   from standing says nothing of the same move from sitting. A move played in
   variants under names of their own ("pee_sit") is one move
   (`kernel/mind/tricks/model.h` `move_of`). A fall is a move's until he has been upright a second after it
   (`kernel/host/core/falls.h`). All of this counts only for the body he has
   (`[[bodies]]` in `protocol/model.toml`: a new pack or a new part is a new
   body) and for the move as it is made now (`[designs]`): what a lighter body
   held says nothing of this one. So a new body starts with every move a probe. The older plays are kept as history. Every recording
   says which body it is of. `python -m kilo.logs limits` lists every move:
   what it asks, what is expected of it and why, and its plays.
   `python -m kilo.logs moves` makes every recorded play again from the posture
   he was in, holds its poses against the keys that were sent, and puts it to
   the check beside what happened; the records are held against the ones made
   on Kilo by the numbers and the plays his build had, read from its commit.
   Every move asked for by name (the original Nybble's tricks, the rear-up,
   the face wash, the pee, the stretch), the walks by their gait, the ways
   to standing and to sitting, and the get-up also need enough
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
   A walk counts once it ended as planned after four seconds or more.
   On USB power there is no pack to judge. Lying down is never refused, as it
   is where a low battery sends him, and the random mode's small moves are not
   judged: only the body's own trips hold them back. Just above the highest battery at rest any key's
   move needs (100 mV, `[battery] tired_margin_mv`) Kilo is tired: the eyes
   turn orange while the way is clear and the behaviour lies down and rests,
   until the pack at rest is 50 mV higher again (`tired_clear_mv`) and the
   board is out of its own low-battery mode, which makes him tired too. That
   is the one thing the battery does to how lively he is. At
   or below empty, or once the board reports its critical trip, the
   behaviour winds down: he lies down and the Pi asks to be powered off.
   One part of the mind, Kilo's battery now (`power/battery.h` Battery),
   keeps the last reading, the pack at rest, the level judged against these
   marks and the tired latch; the eyes, the behaviour, the move rule, the
   flash check and the self-measurement all read it, and every change of it
   is recorded (the `PACK_STATE` record), so the laptop reads the pack at rest
   the mind judged by. A percent of the charge curve is only shown.
   A refusal is recorded with the pack it was judged by and what the move
   needs (`PACK_REFUSAL`), and the run card shows both;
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
   filter of 1.55 s, carried in every `TELEMETRY` frame, 25 a second.
   The mind also predicts that reading (`kernel/mind/power/draw.h`). What he
   does now is one of seven things (asleep, limp, lying, sitting, standing,
   walking, a move), and the model has how far each draws the reading down
   (`[battery.draw]`, fitted to every boot of the body he has by the same
   command). The model's pack less that, through the board's filter, is what
   the reading should be (`PACK_EXPECTED`); the reading less it is recorded
   beside it (`PACK_RESIDUAL`), once a second and when what he does changes.
   The model's pack then moves toward what the readings say, over a minute, so
   it follows the charge, and a load that draws more than the model has shows
   while it lasts. Nothing is decided by it: there is no current sensor, and
   the marks judge the pack at rest, which is a reading. The run card lists
   readings far off it, and `python -m kilo.logs stages` says how far off
   each of the seven is, over any recording. How far the pack fell over each
   stretch awake or asleep is recorded as the stretch ends (`PACK_STRETCH`);
   `kilo log battery` lists them. The
   report also shows what each phase of a play drew, with the filter
   undone, so the costly part of a move can be seen. Each move has a design number
   (`[designs]` in the spec), raised when the move is redesigned: only plays
   of its current design count toward its battery.
4. **Stream.** The trick player (`kernel/mind/tricks/player.h`) or the
   walker sends the poses as `POSE` keys, each with its tick and predicted
   attitude. A walk sends a key every tick, 3 ticks ahead. Other moves send
   one key per keyframe. Every key says what the model has him standing on
   there, and the body balances through it.
5. **Watch.** One watch (`kernel/mind/watch/`) compares what he does with
   what the model said, for whatever moves him: a trick, a posture move, a
   get-up, the way down after a stop, a walk. It is a loop of three stages
   run on every `TELEMETRY`. The first works out where the model has him
   now: the keys' path, as the servos would answer it (a 50 ms delay, then a
   70 ms lag). The second takes the reading less that, how fast the
   difference changes (the gyro's rate less the model's: two attitudes 40 ms
   apart say how fast he was, not how fast he is) and how much it grew while
   the board's correction had time to act, by a line through the readings of
   that time. The third says what to do about it, and whoever moves him does
   it. What the watch is given is recorded as it is given it: the path (`PATH`,
   and a `WAY` for each key: the attitudes, what he stands on, the room, which
   axes the model predicts, when it is judged) and each reading's place on its
   clock. So is each output. The laptop runs the same three stages on those
   records (`kernel/host/core/replay.h`) and gets the same bytes. A recording
   from before them has its keys put to today's predictor
   (`kernel/host/core/asked.cpp`), and the code that makes the path on Kilo
   makes it of the answer (`kernel/mind/tricks/path.cpp`); so has any play
   that is asked what today's model says of it.

   A reading drifting off the path holds the next keys until it settles (at
   most 3 holds a play). Three rules stop a trick or a posture move as OFF
   BALANCE, and he goes to its end posture or its landing. The first is the
   model's room: how far he can tip each way before his centre of mass passes
   the edge of what he stands on. The error is carried on at its present rate
   for as long as nothing could act on it yet: about 0.19 s if the board's
   balance corrects it, 0.18 s if only a stop would. Past that room on two
   readings in a row, the move stops. Lagging behind the move, where the
   model had him a moment before, never counts. The second is for fewer
   than four feet, where the room is that of rigid legs and the real ones
   give: when his roll is more than 8° past what the move passes through, and
   got 2° farther off in the time a correction takes, he is being lost,
   and the move stops while a landing is still possible. On the hind feet it
   is first carried on until the board's correction acts; on three feet,
   where the board corrects nothing, the reading alone counts.
   One reading of noise, or a pause in a fall that comes in jerks, moves that
   line little and changes nothing. The third is for a rise that did not come:
   the frame has his front feet off the floor, the servos have had their time,
   and his nose is still nearer where it was before. What follows takes that
   pose for reached, so he goes down the planned way instead. A get-up, lying, has a band
   of its own.

   After a stop the watch follows the way down, not the move that was left,
   and stops nothing more. A walk is compared too. The attitude of its feet
   is not his: on two feet he falls until the next ones take him. So the
   model has him as a body on four legs that spring and give
   (`engine/sway.h`), and each tick of the plan says how he sways, turns and
   goes on them. The watch takes the reading less that, judges it by the
   rules a move is judged by and records what they say; it never stops a walk.
   What acts on a walk is the same difference put back on the attitude of the
   feet: past one bound no foot lifts, and past another, toward a foot in the
   air, that foot lands at once (`[loops.walk]`). His turn is a loop of its
   own, the heading hold: the turn the model says, the gyro's less it, a trim
   of the strides against it. When a move starts, the log names any frame that turns him faster
   than the board's balance can follow (50 degrees a second).
6. **Record.** Of every move the flight recorder keeps how far off the model it
   got, the peak servo load and the least margin from the tipping edge the model
   gave it, and every frame. Every fetch prints
   each new boot's run card (`python -m kilo.logs card FILE.krec`): one
   screen, worst first, of falls, stops, near misses, refusals (with
   the recorded plays each rested on), overloads, probes and how they ended,
   the health of the data and the largest surprises, each counted over the
   whole boot, and "none" said with what was looked through. The time he was
   in maintenance is a line of its own, with when he was limp in it and what
   kept him from it; the battery's readings and the pictures missing then do
   not count. It also holds what the owner reported of the boot against the
   recording. A move nearly
   went wrong when a reading used 80 % or more of the room the watch gave
   it (`kernel/host/core/run_card.cpp` says how each line is judged).
   `python -m kilo.logs boot FILE.krec` prints the card, then checks every
   move of the boot against the model in one table, and `kilo log battery --write RECORDINGS` adds
   each play's dip to the battery table. The boot check also prints what the
   boot teaches the model, one table each: each play's peak servo load against
   the pack's voltage and whether it held or gave way; the margin each play
   had and whether it held, went off balance or fell; the pack at rest
   against the time spent lying, sitting, standing, walking and asleep; the
   board's balance correction in each pose it held; and the tip each trot's
   diagonals end with against the one his sway has. `kilo log learn
   RECORDINGS` reads the same over every recording (and the plays the test
   fixtures hold) and fits them: servo strength against voltage, the margin
   that separates the plays that held from those that fell, the fall of the
   pack per state and how much faster it falls as it empties, the poses
   whose correction always goes the same way. Each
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
while he is down, or by himself once he lies still, if somebody has moved
him since he started); while he is down every
posture asked of the request module is refused with the reason.

A move starts from Kilo at a moment and is a row of them: his joints, his
attitude, what he stands on and how far he can be tipped
(`state/moment.h`). The predictor starts from the one he is in and gives one
for each frame; a `POSE` key is made of one, and the watch compares a reading
with one. The one he is in is the posture he was asked into, or, with none
asked since, the one the last play left him in: so a small move soon after
another starts from where that ended, with the attitude and the support its
keys have when the posture is latched.

What the mind holds about him now is one structure (`kernel/mind/state/`):
his battery, his posture (what was asked and by whom, what the estimate
says he is, and the one rule for down), who has the body (below) and the
wish (what a key or the laptop asked him to end up doing, and where it is
on its way). Every gate reads these: the card saver, light sleep, the idle
moves, the distance guard, and the refusal of a flash
or an update while a move has him.

## Who has the body

One part decides it: the arbiter, a stage (`kernel/mind/state/owner.h`). The
request module (`kernel/mind/request/`) tells it one thing at a time (this
is asked, this began, this is over, a mode came or went: `TURN`), and does
what comes of it; nothing else writes who has him. Every other part reads it
there, and none asks another what it is doing. Since what it was told is
recorded, `python -m kilo.logs stages` works out again who had him, by the
same code. At any moment that is:

- **At most one move**: the self-measurement, the get-up, a posture move, a
  walk, a trick or a small idle move. A posture move plays its steps as
  moves of its own and has him until he is where it goes.
- **The modes that decide who may ask**: a body flash, a kernel update, a
  laptop holding him, maintenance, the behaviour (the random mode, A5, or the
  exploring mode, C7: one behaviour in two settings), light sleep. In
  maintenance nobody moves him, but he may be laid down (`state/owner.h` says
  what each allows).
- **What the board says of itself**: moving by itself, limp, streaming.

A request is granted, or refused with a reason, against that. A person and
the distance guard take him from the behaviour, and the behaviour from the
idle moves; what had him is stopped the safe way. A trick playing is never
cut short by another's start. When a stop brings a trick down by its
landing, the trick has him until he is down. Out of limp and out of the
calibration pose only a posture leads, checked on the model like any move
up; a walk's or a trick's key takes him through it first.

The owner says when it is done, stopped, replaced or fallen. Each grant,
each release and each refusal is a record with who and why (`ACTIVITY`,
`REQUEST`), so a recording says who had him at any time.

His balance is no request's to switch: it is on from the start. The one
exception is the self-measurement, whose holds measure what a joint does
with no correction on it; it switches it back on at its end.

## Who may ask, and what happens when two ask

Priority: a person's key and the guard's safety reaction, then the
behaviour, then the idle moves.

- **A key sets the wish, and the newest wins.** A key press sets what he
  should end up doing (`kernel/mind/state/want.h`); there is no queue of
  keys. From wherever he is the remote takes him there through the request
  module: what moves him ends the safe way (a walk's planned stop, a trick's
  way back or landing, recorded as replaced by a key), from a side or his
  back the checked get-up comes first; sitting or resting, he stands up first for a walk
  and for a trick that begins standing only (the rear-up, and come here), then the key's move. A key that comes while an earlier one is on
  its way replaces it. A speed or turn key while a walk is on its way does
  not: it changes that walk, by the rules it follows while he walks, and
  the change is recorded as a walk request. The same key again goes on. The get-up is never
  stopped by a key. The laptop's tricks and its stand,
  sit and rest set the same wish. The behaviour, the idle moves and the
  guard ask the request module themselves and wait while a wish is on its
  way.
- **A key always acts or signals refusal.** A key press does what the key
  says in every mode, or the eyes flash the refused signal and the log says
  why. It is never silent. `test_every_key_in_every_mode`
  (`kernel/host/tests/test_mind.cpp`) presses every key in every mode and
  checks this, and `test_the_newest_key_wins` presses keys in quick
  succession.
- **Refusals.** Maintenance (only A7 acts: it lays him down, and pressed
  while he is on his way down stops him where he is), a laptop holding the
  body (only A7 acts: it stops him where he is),
  a pose his servos cannot reach, too little battery, a get-up that is not
  possible (on his nose or tail) or does not get him up, and a forward walk
  into something the guard sees ahead.
- **The guard** overrides a key only for walking forward into an obstacle.
  Turning, backing up and B6 go through. While a key's trick plays the guard
  waits.
- **The behaviour and the idle moves give way.** A key during an idle move
  stops the move and acts. A trick key during the random mode plays its
  trick and the random mode goes on after. Any other key ends the random
  mode and acts. Every key but C7 ends the exploring mode and acts.
- **The exploring mode** (C7) asks as the behaviour does: a look, a turn and
  a walk are requests like a key's (`kernel/mind/behaviour/explore.h`), so
  the arbiter, the battery, the watch and the distance guard hold for them.
  Its walk ahead is refused, as a key's is, while the guard holds or
  something is nearer than a walk would stop for.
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
- **The laptop.** A laptop that takes control owns the body: a walk or a
  posture move under way is stopped, keys but A7 are refused and the
  behaviour pauses until it lets go. When it does, or the connection drops, he
  stays as he is, as after a key.
- **Maintenance.** The laptop switches it on while he is charged or worked
  on. He is laid down by the checked path and goes limp, every request to
  move is refused, and the sight worker takes no pictures; the battery, the
  link and the timing are recorded as ever. `ACTIVITY` names it as the
  holder from its first moment to its last, so a reader knows the span, and
  the battery's readings in it teach nothing (`maintenance()` in
  `tools/kilo/logs/battery.py`). It is kept nowhere: a restart ends it. The
  laptop command that restarts him says so, and an update switches it on
  again.
- **Started.** Switched on he is limp, and nothing moves him until a key or
  the laptop does: the get-up he would start by himself is refused, and
  recorded so (`LEFT_LYING`). So a dip in the power while he is worked on
  does not set him moving. From then on he gets up by himself after every
  fall, whatever was switched on or off in between. A fall is going down
  while his servos hold him (`Sensed::fell`). Put on his side in
  maintenance, limp or in the calibration pose he has not fallen: he stays so
  until he is asked, or A5 lets him.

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
  arousal), ticked at 10 Hz. Something rushing at him is no matter of
  scores: it asks for a startle through the request path, which he always
  gives unless a person's move, the laptop, a fall or a tired battery has
  him (recorded as refused). The alive layer adds small idle moves of head,
  tail and body, and now and then one of his tricks: any he has that begins in the posture
  he is in, those on no key and those played least more often (`[loops.alive]` `trick_no_key_weight`,
  `trick_plays_halve`). Each is planned and watched like any move.
- **Flight recorder** (`record/`). Keeps every frame, log line, move and
  picture in 256 MB of RAM and saves it to the SD card, always, once a second, moving or not. One
  thing is kept less of: while he is in maintenance or asleep and nothing
  changes, a frame of each of the board's streams (`TELEMETRY`, `IMU_RAW`,
  `JOINTS`, `BATTERY_RAW`, `BOARD_TIMES`) is kept once a second
  (`[loops.record] quiet_every_s`) and the rest are counted in the block's
  `skipped`. Whatever changes is kept at once and in full, with the ten
  seconds after it: a key or any other event, a frame to the board that is
  not the last of its kind again, a `TELEMETRY` whose mode, owners, flags,
  limits or support changed; and the moment he is neither in maintenance nor
  asleep every frame is kept again. The stages on Kilo run on every frame
  all the while; over such a stretch of a recording they have one a second. A
  save's card calls run on the Pi's second core (`kernel/src/cores.h`),
  handed over 16 KB at a time, so a card call of 30 to 100 ms never holds up
  the main loop or a pose, and a power cut loses about the last second, or up to
  four on a card that takes half a megabyte a second. The
  status line `card_calls` counts the calls each core made, and data that
  has waited 30 s for the card is a warning that says why. Pictures are most
  of the bytes, and what sight makes alone gives way: when too much waits for the card,
  or recordings nobody has fetched fill most of it, first the raw pictures,
  then the working ones and last the reduced ones and their blocks are left out, and a `SHED`
  record counts them. The three come to 77, 77 and 72 KB a second, the points followed in them to 20;
  everything else to 5 while he rests, so an hour awake is 0.91 GB on the card.
  What the body, the plans and the requests write is never left out for a
  picture (`[loops.sight]` `shed_*` in the model). The card keeps the newest
  recordings up to what its partition holds, less a reserve
  (`docs/setup.md`). `kilo card PATH --fetch` (the
  card in a reader) and `kilo fetch --host` (over the network) copy every
  saved boot the repository's `data/` folder does not have yet, into the
  same files byte for byte (`tools/kilo/recordings.py`), with the card's
  flash result, and refresh `data/index.json` (`tools/kilo/logs/index.py`);
  `kilo runs --fetch` takes one run. The network also gives the boot he is
  in, as far as it goes: up to when it is asked for, or, once RAM no longer
  holds all of it, at least up to the last block saved by then. Its file says it is
  partial and up to when, and the next fetch replaces it. A fetch reads the
  card between saves and never holds one up. The data is committed, so both
  machines and every later analysis have it (`data/README.md`).
  What the mind decides goes into the same stream as typed records, data the
  tools read rather than sentences they parse (`protocol/wire.toml`, "The
  typed records"): each move asked of the request module with its asker and
  answer, each play's begin, frames, start, stop, verdict and end, each
  walk's goal, timing, stop and end, the self-measurement's steps, the
  distance guard's zones and actions, the random mode's choices, the board
  flash's result and why one was refused, a restart that was asked for, each
  remote key's arrival and outcome with the reason for a refusal (the request
  module's own), what he perceived, what kept a record from the SD card, the
  ways between two postures the model says tip him, his posture (asked and is), who
  has the body and the wish on each change, the behaviour's choices, the
  loop's and the link's second, the build, the Pi's supply, and on every
  reading during a move or a walk what the model expected, how far off he
  was and, for a move, what the watch made of it. The mind composes no log
  line of what a record holds. `kilo log --host` shows the records a person
  asks about as they are made (`live` in `protocol/streams.toml`), among the
  log's lines and in the words the reports have (`tools/kilo/logs/said.py`);
  an earlier boot's log is shown the same way, from its recording
  (`kilo log --previous`, `kilo record decode --log`). One reader opens every recording:
  `kernel/mind/record/reader.h`, C++ beside the writer and sharing its
  structs, which the laptop's tools call through the core library
  (`tools/kilo/core/recording.py`). It gives the blocks and what is wrong
  with them, every record, any named stream as times and values, the plays
  and what the watch made of each reading (`record/plays.h`), and it writes
  the file a recording is kept in. A struct only grows at its end, so an
  older recording's missing fields read as 0. For a recording made before
  the typed records, `record/old_text.cpp` makes them from the log's
  sentences, marked as made; it is the only place that reads sentences.
  What the mind decides costs 40 to 100 bytes a second while he moves.
  The watch's records cost about 1.6 kB a second while a move
  plays and 7 kB a second in a walk (0.05 of it the stages' timing), the
  path 19 bytes and 38 for each of its keys at the start of a move, and
  the loop's 0.1 kB a second, against 4 to 5 kB a second for the rest of the
  recording. Every record carries the Pi's time when it was written; a
  frame from the board is stamped when the Pi reads it from the line, at
  most one pass of the main loop (a few milliseconds, at worst a pass that
  waited on something slow) after its bytes arrived.
  After each board boot the mind reads the board through the link
  (`link/body_reading.h`): its 16 calibration offsets and every param go
  into the log and, as frames, the recording, so a re-seated servo's zero or
  another param of a new build shows in the boot it came with; a model param off the
  spec's default is a warning. It also turns on the board's own joint
  angles (`JOINTS`, the angles it drives after its limits, slew and balance)
  once a second, and the raw accelerometer and gyro counts (`IMU_RAW`) of
  every sample its sensor makes, 100 a second, those of a tick together, standing or walking:
  1.7 kB a second of the link's 25 and 1.8 kB a second in the recording, which
  takes about 3.4 kB a second at rest without it. A tick in which the sensor
  had none says so. The board's send buffer holds every stream one tick can
  have; when it is full the raw counts are what is dropped, and the run card
  counts the samples missing. The mind's first log line names its build and every build option.
  The Pi has no clock: the index dates a boot by the laptop's clock, beside
  the mind's uptime when a network fetch reaches him during the boot, or as
  an upper bound by when the boot was first fetched.
- **The attitude's rate.** `TELEMETRY` (the attitude, the rates, the
  balance's correction, the support, the battery, the range) comes 25 times
  a second, and 50 during a walk and the self-measurement. The walker plans
  each 20 ms tick against the last reading and the self-measurement looks
  for a tip that starts within a few ticks, so they need every tick. The
  watch stops a move on the second reading in a row past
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
  build. If that flash fails, `body-result.txt` on the card says so (its keys
  `outcome` and `error` are the data, from which the laptop says what to do) and
  the same image is not tried again until a card write replaces it, so a
  bad image costs one try per card write, fresh cards included. A flash
  is refused while the pack at rest is below the flash battery mark (at
  boot the check waits for the board's first reading, and with Kilo still
  that is the pack at rest) and while he walks or plays a trick; over the
  network also while he does not lie (`state/lying.h`): the board hears nothing
  of the mind meanwhile. With no board heard that is not known: one never heard since the start, or
  lost as he lay, is flashed all the same (it may have no firmware that works, and only a flash mends
  that); one that fell silent while he was up is not. So `kilo update` and `kilo flash` have him laid down
  first (`LIE_DOWN`, the wish A7 sets), and what began or was refused is
  recorded (`CHANGE`). At boot there is no such question: he was switched on
  limp, or lies where the restart or the board's own watchdog laid him. `kilo update --host` does over the network what `kilo card` does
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
  standing moves. `kilo model fit` finds the model's numbers that explain its
  recording and says whether the walks predict better with them; `--apply`
  writes them to `protocol/learned.toml`.
- **Camera** (`camera/`, `kernel/src/camera.h`). The ribbon camera sends
  640x480 frames into the Pi's memory by itself, one every 61.7 ms (a frame
  of `[model.camera] frame_lines` lines of `line_us` each), fewer while the
  mind has the frame longer for more light. The mind
  keeps the newest whole one with its number and the time its last pixel
  arrived; code on the Pi holds it, reads it where it lies and lets it go,
  and a held frame never changes. The laptop asks for a frame, or for the next one after a number, over
  the host channel (`kilo camera status`, `snap`, `stream`); the mind sends
  the sensor's raw values a few hundred bytes a pass, and the laptop works
  out the colours (`tools/kilo/camera.py`). A raw frame is 384 kB. With no
  camera connected the log has one warning and the rest of the mind runs as
  before.
- **Sight** (`vision/worker.h`, `vision/stages.h`). The Pi's third core looks
  at each frame. The stage `reduce` averages it to a grey 80x60 picture, 8x8
  of the sensor's pixels to one, small enough to keep every one; the newest
  few stay in memory for the stages after it. `half` averages it the same way to
  the working picture, 320x240, which the stages that follow points work on; one a
  second is recorded. Every 5 s `raw_pack` keeps one
  frame whole. All go into the recording with the frame's number and
  nothing else. In a sight session (`kilo sight session on --host`) every working
  picture is recorded, 1.2 MB a second, for a minute; it ends by itself, when it is
  ended and when maintenance begins, goes through the one request path (`SIGHT` in
  `REQUEST`) and moves nothing. What the card is behind with then waits in the RAM.
  Which way the head pointed is in the body's streams, at the
  same time. `kilo.logs pictures` says how the stages kept to their time and
  what was left out, and `--export` writes the pictures as PNG files.
- **The camera's light** (`vision/light.h`, `camera/sensor.h`, `[loops.light]`).
  How long the sensor gathers light for a picture (the exposure), how much
  it amplifies it (the gain) and how long a frame lasts are the mind's to
  set, and a loop like any other sets them, a picture at a time. It
  observes each working picture's brightness and its noise (`SIGHT_LIGHT`),
  predicts the brightness from the picture before and the change of the
  setting (`LIGHT_EXPECTED`), records what is left (`LIGHT_RESIDUAL`), and
  asks the sensor for the next setting (`EXPOSE`). The trade is between
  light and smear, and it is made from what he is doing: at the rate the
  gyro and the head's keys say the picture moves now, the exposure is the
  longest that smears a picture no further than `points` takes new corners
  from (`[model.points] blur_px`) while there is light enough for that, and
  with less light as much longer as a picture needs to be followed at all,
  up to what `follow` still follows through (`[model.follow] blur_px`); the
  gain makes up the rest, to its ceiling; and only once neither he nor his head has turned for a second
  and a half, longer than a look rests, is the frame itself made twice or
  four times as long, for a half or a quarter of the pictures. As soon as anything moves the frame's own
  length is asked for again, between two pictures if need be. Standing
  still in a dim room he sees with up to 247 ms of light; turning, with
  what the turn allows; walking, with a short exposure and all the gain.
  The same core writes the setting to the sensor's registers over its
  control bus after the stages, for at most 5 ms and only when the next
  frame is further off than that, reads every register back, and records
  what came of it (`EXPOSURE_SET`) and what the registers hold (`EXPOSURE`).
  `camera/sensor.h` is the one place that knows the registers. The start
  leaves the sensor's own automatics on. They are switched off by the first
  write that reads back as asked; writes that are refused or read back
  otherwise, or pictures that do not answer the settings, and the mind
  switches them on again and leaves them on (`GAVE_UP`): the camera never
  keeps him from starting or from seeing as he did before. The sensor
  answers a setting a few frames late (`lag_pictures`); the loop holds each
  picture against the setting that was in force for it, waits for a large
  step to show before it asks for another, and records after how many
  pictures each step showed, which is how the lag is measured. What the eye
  can do is said for whoever turns it: how long it must gather light for a
  picture that can be followed while it turns, and so how fast it may turn.
- **What stays out of the repository.** The repository is public. It keeps
  no picture, and nothing from which the room he lives in could be drawn: no
  point he follows, no look of one, no keyframe, no landmark, no cell of a
  floor. That is the rule for any stream to come, too: one that says what is
  around him, and not where he is or how well he knows it, has the filter
  `DIGEST` for the repository in `protocol/streams.toml`
  (`tools/tests/test_streams.py` lists the streams of sight that may do
  without). The filter (`kernel/mind/record/private.h`; the store is
  `tools/kilo/private.py`), which every fetch goes through, puts each
  picture's size and SHA-256 in its place, and in each block one record
  (`KEPT_APART`) in the place of all the room's records: which they were, how
  many, and the SHA-256 of them all together. The bytes go to a store outside
  the repository (`~/kilo-logs/pictures/`), and the two together give the
  recording back byte for byte. Without the store the stages that read what
  is not there are not run again, and `kilo.logs stages` names them.
- **The picture's own motion** (`vision/self_motion.h`). From two
  reduced pictures in a row: how far the picture shifted and turned, what
  each block of it did, and how far that can be trusted. It matches
  blocks of the picture and takes the motion most of them share, so a
  thing that moves by itself is outvoted. It knows only the pictures;
  whether he moved or the world did is for the gyro and the head to say.
  The corner his own face covers is a number of the model and is left out.
  It is the stage `self_motion`, run on every reduced picture: `MOTION` has
  its answer, and once a second `BLOCKS` has what each block did. Both can be
  made again from the recorded pictures (`kilo.logs stages`), so the blocks
  of the other pairs are not kept.
- **Sound** (`sound/`). Plays packed WAV files on the Pi's audio jack. No
  speaker is wired, so nothing may depend on being heard.

## Sight, the map and where he is

One moving camera leaves two things unknown at once: where things are, and
where he is. Neither can be found alone, so they are found together, from
points that can be found again in picture after picture. This is the
problem robotics calls simultaneous localisation and mapping, with one
camera, a gyro, a distance sensor and his own steps as its sources; he also
chooses where to look next, which is active vision. It is built in the
same form as the rest of him: streams, stages, sources that check each
other, and numbers in the model.

**What is predicted and what is measured.** The picture is never predicted.
Each picture is measured: points are found in it and matched to those he
already follows. Prediction happens only in the geometry: where a point he
has a place for should land in this picture, given where he thinks he is.
The miss on those few points (the reprojection residual) is what corrects
his place and the points' places. The gyro, the head's joints and his steps
say how the camera moved between pictures, so the search for each point is
small and a wrong match shows as a miss no motion explains.

**Frames of reference.** The world: fixed to the floor where he first
stood when the map was begun, z up. (A boot that begins with the map of an
earlier one is in that map's world from the moment he finds himself in it.) The body: his frame, placed in the world by where he
is (x, y, heading) with roll, pitch and height from the board's attitude and
the posture's geometry. The head: on the body by its two servos, and one
function says where they have it (`state/view.h` `head_in_body`): the pan
turns it about the neck's axis, which stands tipped in the body
(`[model.head]` pan_tip_deg forward, pan_lean_deg to his left), the tilt
rides on the pan, and each servo turns a share of what it is told
(pan_scale, tilt_scale). So a pan also rolls what he sees. The camera and
the distance sensor: fixed in the head by numbers of the model
(`[model.camera]`, `[model.sensor]`), the lens by its focal length, centre
and distortion: one set of numbers, which everything that turns a place in
a picture into a direction goes by (`kernel/mind/state/view.h`). Whatever
needs the camera or the sensor's beam asks there: the estimator and the
grid, the prediction of where a followed point goes and the check of the
picture against the gyro (`cross/turn.h` `picture_turn`), the distance
guard's beam (`beam_of`), the made scenes. The neck's four numbers are
learned from his recordings (`[learning]` neck_turns and neck_learn,
`kernel/mind/learn/neck.h`): where he stands still and only his head
turns, the picture's turn between two pictures is held against what the
head was told, and the neck that leaves least is the boot's. The head's
slow sweep (`kilo measure head --host`, `measure/head_sweep.h`) is the run
made for it: pans at three tilts and nods at three pans, slow enough that
the points he follows stay followed. A pan at two tilts tells the tilt's
share and the axis without the lens; the lens and a share come apart only
through the roll, so the shares are fitted with the lens held at the
model's and what the pairs say of the lens is told beside them. Where the
lens sits off the neck's axes, and which way the camera looks in the head
at rest, no picture of a still room tells: they are chosen
(`[model.camera]` place_mm, turned_deg). Every one of these numbers is
learned from recordings or measured; none is typed as fact.

**The front half: from a picture to tracks.** It runs on the sight core,
once a picture.

- `reduce` and `self_motion` stay as they are: the whole picture's shift
  and turn at 80x60, held against the gyro and the head. They cost little
  and are the first check that the camera and the gyro agree.
- `half` makes the working picture, 320x240 grey. Points need this much;
  80x60 does not hold them.
- `points` finds corners in the working picture: places where the
  brightness turns sharply in two directions. The measure is the weaker of
  the two directions of the brightness gradients over a small patch, which
  is what placing a patch to a fraction of a pixel goes by. The picture is
  cut into squares and the best corner of a square counts, so they are
  spread evenly and one bright thing does not take them all. Only squares
  that hold no track are asked, a fixed number of them a picture, each in
  its turn: the stage costs the same whatever the picture holds. How strong
  a corner must be is the picture's own bound: the full one in a picture
  whose levels spread over half the range or more, less in a flatter, dimmer
  one by the square of its spread, and never under ten times what the
  sensor's noise alone scores at the gain in force. So a dim room gives its
  corners and a noisy black picture gives none. A picture that holds nothing
  but noise (too dark), or one smeared by his own turning (how far the gyro
  and the head's keys say it turned while the sensor gathered light), gives
  none, and says why.
- `follow` keeps for each track its look: a small patch from the picture
  it began in. In every new picture it looks where the gyro and the head's
  keys say the point should now be, and on from there by what the track
  itself did beyond the turn in the picture before, as a near thing he
  walks past goes on as it went. When the gyro does not say, the picture's
  own motion (`MOTION`) stands in; and a track not found where the gyro
  has it is looked for once more where `MOTION` has it, since the lens's
  scale and the delays between gyro, head and camera are not measured
  yet. The look, turned by how far the gyro
  says the picture has rolled since it was taken, is held against the
  picture there by the measure the blocks of `self_motion` have, and
  placed to a fraction of a pixel by the same code. A match under the
  model's bound is no match; a track not seen for a few pictures is
  dropped. The look is taken again only when the match has fallen, so a
  track cannot creep onto something else a little a picture. Corners with
  no track near begin new tracks. A track that is not where the camera's
  turn alone has it is marked, not dropped: it is near and he is passing
  it, or it moves by itself, or it is wrong, and the back half tells
  which. Its output, `TRACKS`, is the one thing the back half reads: for
  each track its number, where it is in the picture, how old it is, how
  good the match was, the mark, and once for each track what it looks
  like (`vision/tracks.h`). The front half does not read the back half's
  estimate. A track's number is its own only while it is followed: the
  numbers come round, so whoever keeps one lets it go once the track has
  not been seen for longer than `follow` would still bring it back.
- `tracks_check` holds the tracks against the first stage: what they did
  together, by the consensus the blocks have, less `MOTION`, and how far
  they lie from where the gyro, the head and the lens have them. What is
  left is `TRACKS_RESIDUAL`; `python -m kilo.logs sources` judges it.
- For finding a place again much later a track has a description
  (`vision/follow.h` `describe`): 256 bits, each whether one spot near
  the point is brighter than another, the spots turned upright by the
  board's attitude and the head's joints, so that it is of the thing and
  not of how he held his head. `follow` makes it once for each track, a
  few a picture so that its time stays bounded, and hands it on with the
  tracks. The estimator keeps it with the landmark the track becomes.
- `lines` (later: not built): long straight edges, for where the floor ends and for
  the outline of a thing. Checked against his roll: a level line tilts as
  he tilts.

**A core that fails.** Sight's core and the estimator's run new arithmetic on
every picture, and nothing else waits for them. A fault on one of them (an
address that is not there, a check that failed) ends that core's work for the
rest of the boot and nothing more: the platform's handler (`kernel/src/cores.h`)
tells its worker, the core sleeps, and the loop goes on with every key and
every protection. A turn of its work that lasts longer than `[loops.sight]`
`hang_ms` counts as one. `CORE_FAULT` says which core, what it was, the stage
that was running and the instruction, `Kilo::now.sight.failed` holds it, sight goes
out of use, and what is around him is unknown. Core 0, and core 1 with the
card, still stop everything: the board then lays him down by itself. None of it
has been tried on a Pi, and memory a fault has spoilt is not undone (the worklist).

**The back half: the estimator.** It runs on the Pi's fourth core
(`kernel/mind/map/worker.h`), never on the control loop's, in the same kind of worker as sight's
(`kernel/mind/stream/worker.h`). A picture's stages run once the body's streams have
come as far as the picture, and are given no more than that, so they give the
same on Kilo and over a recording. Its state is where he is and the map.

- Where he is: x, y and heading, and the gyro's drift about up, in one
  filter with their uncertainty. Between pictures his feet's push (the keys
  sent, `state/pose.h`) and the gyro's turn carry it on: the prediction. His
  speed is said, not estimated: the push since the last picture by the
  share of it he goes. Nothing but his steps and sight tells his speed, and
  both are in the filter already.
- The map: landmarks and keyframes. A landmark is a direction from the
  keyframe it was first seen in and an inverse distance along it, with a
  variance: "somewhere along this ray, perhaps very far" from the first
  view on. It is a candidate until that distance is known to a share of
  itself, and placed from then on. A candidate tells his heading; a placed
  one tells his place, and only the adjustment moves it. A keyframe holds
  where he was, how the camera stood, where each landmark was in its
  picture, and, with each landmark, what it looked like.
- Each picture's tracks correct where he is (`where_now`: a small, fixed
  cost a picture, whatever the map's size). A new keyframe is taken when he
  has moved or turned enough; then, more slowly and giving way first when
  time is short (`map_adjust`), the last few keyframes and their landmarks
  are adjusted together so that every landmark lands where it was seen in
  every one of them.
- Scale. One camera cannot tell a small near room from a large far one,
  and his steps cannot either: he goes some share of what his feet push,
  and a map made from steps is too large by exactly that share everywhere,
  which no picture shows. So the share is not a state of the filter, which
  would grow falsely sure of it. The filter and the map are kept in "map
  millimetres" (his steps at the model's share), and one more number says
  how long a map millimetre is. Only what knows a real length sets it: the
  camera's height over landmarks on the floor, and the distance sensor
  along its beam. The sensor says it only while he knows where he is, and
  only of landmarks of the map he is in: lost, what the beam meets is not
  what the map has before him. And nobody may set a size that would have
  his feet push him a share no floor gives (`share_holds`); a saved map of
  such a size is not loaded. Everything said in real millimetres carries that
  number's uncertainty. Nothing tells the estimator which gait pushes him,
  so it begins from the middle of the gaits' shares; how far a push
  carries him in the map is learned from each stretch between two
  keyframes.
- How sure. What he says of his own uncertainty adds, to the filter's,
  that of the keyframe his landmarks hang on (each keyframe is as unsure
  as he was when he took it) and that of the scale.
- The gyro's drift. Standing or walking straight, sight tells it. Turning
  on the spot it cannot: the camera swings sideways on the neck, and a
  drift and the distances of what he sees then look the same, so the drift
  stays as it was and his heading is the gyro's. It is the same quantity
  the walk's `gyro_offset` learns between walks (`engine/heading.h`): the
  estimator's is what is left of it about up after the model's offset.
  They are two estimates of one thing, and are one once what the loop's
  stages make reaches the estimator's core (the worklist says what that
  takes).
- Lost. When too few landmarks hold (a fall, a fast turn, a hand over the
  lens), where he is is carried on by steps and gyro with growing
  uncertainty, and `WHERE` says so. He finds himself again by looks: the
  looks of a picture's tracks against those of placed landmarks he does
  not follow, and one place of his that puts enough of them where the
  tracks are (`FOUND` says from where to where: whoever keeps a place from
  before moves it by that). What he takes into the map while he is lost
  hangs on the rest of it by his steps and the gyro alone; until landmarks
  from before hold again, each picture's looks are held against them too,
  and a point he has begun anew and knew before is the old landmark again.
  So are they whenever what he follows has held him for a short while only,
  lost or not: what he knew before may be in the picture, not followed.
  When he has looked for himself so for `adrift_seek_s` of pictures and
  nothing from before holds, he can only be elsewhere (a hand carried him
  level into another room, and nothing of his body said it): he is then
  adrift in that map as if thrown, by the same path, and what he took
  into it since sight lost him is dropped from it. It rests on his being lost:
  when what he begins there holds him at once, nothing says it.
- Thrown. A fall, a hand that lifts him, a trick and a get-up move him in
  ways his steps do not explain. The mind says so from what he is and who
  has his body (`OFF_FEET`: one more stream the estimator takes), and from
  that picture he does not know where he is, at once: he is adrift in the
  map he had, exactly as at a start with a map from the card, what he
  followed is let go, and the piece he makes meanwhile is let go when a
  picture's looks find him in the map again (`WHERE` says `THROWN`). A map
  with no placed landmark has nothing he could find himself by: thrown with
  such a map he lets it go at once (`WHERE` `LET_GO`) and begins anew from
  where he is, as at a start. And adrift for `adrift_most_s`, by the clock
  whatever his pictures show (a dark room gives none he could use), he lets
  the map go too, and the piece with its grid is his map. That
  piece does not use up the map he is looking for himself in: it has room
  of its own beside it (`kPieceKeys` keyframes), and when that is full its
  own make room for each other. His head turning, he loses his place in
  the piece as in any map, and finds himself in it by looks the same way;
  the old map is looked through first, and only a find there ends the
  piece.
- In a hand, before it is said. What only a hand does, or a fall (tipped in
  no posture of his own, or turned with his legs held still:
  `Estimate::handled`), is seen seconds before `OFF_FEET` says HAND, and
  sometimes instead of it. From then until what he had placed before fixes
  his place again (`in_hand`) no keyframe is taken and no distance is told,
  so what is seen from a hand is no part of the map. Lost in it, he was
  moved by what his steps do not explain, and it is taken as THROWN, said
  or not. A slide shows in neither: a keyframe from after one, where he
  stands and landmarks from before it have him elsewhere (`Key::doubted`),
  does not move what the map held before (the slow side leaves that out).
- Moved, and not by his steps. When the landmarks he has held longest have
  him surely elsewhere than he holds himself to be, for `lost_pictures`
  pictures in a row, he is put where they have him, and the keyframes and
  landmarks taken since from the wrong place are dropped. It counts as a
  hand's doing (`Estimate::handled`).
- One meaning of "he does not know where he is": lost, or adrift in a map
  he has not found himself in and not done looking round for
  (`Estimate::astray`, `Here::lost`). He looks round for `adrift_seek_s` of
  pictures that show something; after that he goes by the piece of map he
  makes from where he came to rest, as at a start, and explores in it. Each
  picture is still looked through for the old map until he lets it go. The grid,
  the choice and the exploring mode all go by that one word: nothing is
  written into the grid, no turn and no walk is chosen or carried on, and
  he looks with his head until he knows again.
- What does not stay. A track that misses its landmark while the rest of
  the picture holds is set aside (`MOVING`) and its landmark forgotten; a
  placed landmark that is not where it should be, from several keyframes
  running, is forgotten.

**The map outlives a boot.** It is a file of its own on the card
(`kernel/mind/map/store.h`), apart from the recordings: the keyframes, the
landmarks with their looks, the scale, his steps' share and the grid. It is written
when a keyframe was taken, no more often than `[loops.map]` `save_every_s`,
and when he goes limp or into maintenance; it is read at the start, after
the first save, so that the boot's recording and log are on the card and
say the map is next (`CARD` MAP_NEXT): a start that ends in the map leaves
that, and the run card counts it. Nothing about the file keeps him from
starting: it is waited for no longer than a card is (he then begins
without, as with no card), and one over which the estimator's core stops
is set aside (`MAP_FILE` LOAD_FAILED) while everything else goes on. A start
is not where he was when it was saved, nor at the map's origin: he begins
not knowing where he is in it (`WHERE` says lost), makes a piece of map of
his own from where he stands, and is in the old map from the picture whose
looks find him there; the piece made meanwhile is let go, its grid with it,
and the card's grid is his. A file of another
version, or a damaged one, is set aside on the card and not loaded. A card
that is ready only after he has begun without one (`[loops.map]`
`no_card_s`) has its map read then, and he begins anew with it. The
card has a whole one at every moment of a save (the new one is written beside
the old, which is removed before the new one takes its name; a start that
finds only the new one takes that). With no card to read he begins with none.
`MAP_FILE` says each of these. The map is larger than a core's stack on
the Pi (`kCoreStackBytes`), which nothing guards: it is never built on a
stack (`renew()`), the Pi's build stops at a function whose frame is more
than a quarter of one, and the tests measure how deep the estimator goes.
The map is of the rooms he lives in, so it is
never data of the repository: a fetch backs it up beside the pictures'
store, a card written from the repository keeps it, and `kilo map --host`
shows what it holds, the grid's size too, and can have him forget it.

**Residuals, which are streams and are what he learns from.** Reprojection
(`SEEN_RESIDUAL`): the lens and how the camera sits in the head. Steps
against sight between two keyframes (`STEP_RESIDUAL`): how far each gait
really carries and turns him (`model.travel`), on every walk in view of
anything. Gyro heading against sight (`HEADING_RESIDUAL`): the gyro's
drift, while he is not turning. The distance sensor against the map's depth
(`RANGE_MAP_RESIDUAL`): the sensor's offset and delay, and the map's scale.
`python -m kilo.logs sight` says what each left over a recording, draws the
grid as a small map, and lists what he chose and what each act gave. What
teaches the model from them is a learning stage over recordings like every
other number's; the worklist says which of those are not in the table yet.

What follows is built but for the parts marked *later*: those are the
design and not the program, nothing makes them and nothing reads them yet
(the worklist has each).

**The grid.** Beside the landmarks, a flat grid of the floor around him
(`kernel/mind/map/grid.h`, the stage `grid_now` after `where_now` on the
estimator's core): square cells in the map's frame, each free, blocked or
unknown. A cell holds steps of evidence, towards "something stands there" or
"nothing does", and evidence falls a step back towards unknown with time, by
what it is of: that something stands there, or that the floor ends there,
every few seconds (a thing that has gone goes from the grid in some minutes,
sooner when the beam passes through where it was); that nothing stands
there, every two minutes (a floor does not stop being one, so what he has
found free stays so for as long as he is likely to be about). Three things
tell it. The distance sensor's beam, along where it went at this picture: an
echo from something that stands frees the cells up to it and blocks those
where it ended; an echo from where the floor would answer says there is
floor where it came from; and when a look down that this floor answers gets
no echo, or one from beyond, the nearest ground that should have answered
(where the cone's near rim meets the floor) is marked as a place the floor
may end. What the floor's echo is, is one rule that everything goes by
(`state/view.h` `floor_echo`: the range and so the guard, the grid, the
floor about his feet, the looks that are chosen), for the beam as the neck
has it and the sensor as high as he stands. What the sensor reads of a
floor is learned from his recordings (`[learning]` floor_heard and
floor_learn, `kernel/mind/learn/floor.h`; `python -m kilo.logs floor`): the
way from the sensor to the floor along one ray of its cone
(`[model.sensor] floor_answer_deg` off the axis) and `floor_late_mm` more.
The run made for it is the slow nod (`kilo measure nod --host`,
`measure/head_sweep.h`): standing on a floor with nothing near, the head
from level to fully down and back three times, straight ahead and to each
side, so that the floor is read at every angle the neck reaches. A reading
no more than `floor_under_mm` nearer and `floor_over_mm` further than the
rule says is the echo of the floor he stands on (`FloorEcho::own`): that
window is the spread the recorded readings had about the rule, and it is
what says "a foot may go there". For whoever must not take the floor for a
thing (the guard) the window is wider: from three quarters of where the
cone's near rim meets the floor (nothing of a floor answers from nearer) to
the furthest a floor's echo is expected from and a little more; nearer,
something stands before the floor. A wall or a hand just beyond an edge,
and ground that lies lower than his feet, answer from inside the wide
window and outside the narrow one unless they happen to read as his floor
does: they are neither floor nor silence. A floor counts as silent, and is
then walked on assumption, only when nothing at all answers from the wide
window.

What the recordings tell and what they do not. They give one curve: the
reading against how steeply the beam looks. On the owner's wood floor,
standing, a beam 50 to 62 degrees below level read 119 down to 101 mm where
the cone's near rim meets the floor at 65 to 72 (boot 58); a flatter beam
got no echo of the floor. The part of the cone that answers, the sensor's
own zero, and where the sensor sits in the head each move that curve the
same way over the angles a neck reaches, so the learned numbers hold all
three together, and where on the floor the echo comes from is not known.
The steps the readings come in (4.3 mm: half a wave of the sensor's sound)
say the echo is weak and timed some waves late, which is what a smooth
floor would give if it answered from straight below the sensor and not
from ahead of it. So the place taken as heard is the nearest the model's
cone allows, where its near rim meets the floor, and a floor's echo is
never taken to say more ground than that. A towel slid over the floor
towards him while he looks down would settle it (worklist 652). The beam's
own angle is worked out from his body's attitude, which is what the tilt
sensor reads less what it reads when he stands level (`state/view.h`
`beam_of`, `body_attitude`): the same for the guard's beam and the
estimator's.
Landmarks
whose place is known well, while he follows them in his pictures: on the
floor they free their cell, above it and no higher than he is they block
it (one he has not seen since says what stood there then: its evidence
falls back with time like an echo's). And where he stands is floor. The grid is written only while he knows
where he is in the map: otherwise nothing he hears is put anywhere. It moves with him by
whole cells, is recorded as the cells that changed (`GRID_AT`,
`GRID_CELLS`), and is saved with the map. A grid that came with a map he
was adrift in (the card's, or his own after something threw him) is his
again when he finds himself in that map.

*Floor* in the grid is a narrower thing than a free cell: a free cell that
lay in the floor about his feet at some picture (below: where he stood,
where the beam looking down heard the floor, and the ground between). On a
floor that gives the sensor no echo, and only there, a cell on which a mark
was seen whose place is known to `landmark_sd_mm` is floor as well, on
assumption.
A cell the level beam passed over is free and not floor: nothing stands
there as high as his head, and whether there is floor nobody has said. He
cannot see a drop. A table's edge is where the cells that are floor end.
The grid's floor is as good as where he holds himself to be, no better and
no worse than its free and blocked cells, and no foot goes by it (below).
When his place is moved between two pictures by more than his steps carry
him (he found himself somewhere else, the map's size was told anew) the move
is counted for whoever moves him, and a walk or a turn stops. Floor that
came with the card's grid is floor of an earlier boot: as that grid becomes
his none of it is floor he may walk on, and it may only tell him where to
look. Ground taken as floor on assumption (below) is floor of its own kind
in the grid, and a cell he heard or stood on is never made that.

**The floor a foot may go on.** The grid lies in the map, and the map's
word on where he is can be off by more than a table's edge allows: by a
foot's length after some minutes, with jumps. So the grid chooses, and does
not permit. What lets a foot go anywhere is a second, smaller thing that
does not go through his place at all (`kernel/mind/map/footing.h`, made by
the same stage; `FOOTING`): the floor about his feet *as it lies from his
own body*. The rule:

- A place is floor when something said so from where he stands: his four
  feet stand there, level (and `stood_mm` about each: the foot is somewhere
  in it); the distance sensor, looking down, heard the floor there. The
  little about a foot is floor for the ground between places where feet
  stood, and nothing heard it: a line that runs from such a place to a
  heard one is drawn in by it, so it runs from the foot itself, and what
  lies beside a foot towards an edge nobody heard is not floor he knows. A mark on the floor in the picture
  says floor only through the map (that it lies at the floor's height is
  known from where the map has him), so where the sensor can answer it says
  nothing: there the echo is the evidence. Only on a floor that has stayed
  silent to a steep look from side to side does a mark count, at the place
  its ray meets the floor when the map agrees, and then as ground taken on
  assumption (below), recorded as that.
- How far off a place may be has a direction. An echo is as far from the
  sensor as it is long, and lies somewhere across the beam, as far as the
  cone is wide there and the head moved since the picture before.
- The ground between such places is floor: a table's top and a room's floor
  have no hole or notch that he could tell. So the floor he knows is the
  ground those places enclose, and each line about it is drawn in by what
  its two ends may be off across it: a place is floor he knows when it
  lies inside every line and further from each, between that line's two
  ends, than the line may be off where it is nearest (a far line that
  only points past a place says nothing of it).
- His steps, at the model's share of his feet's push, and the gyro alone
  carry those places with him; nothing of sight is in it. The gyro's turn
  counts while his feet push him or it turns him as fast as a turn on the
  spot does (`still_deg` a picture): else his feet stand where they stood,
  and what he knows is neither turned under him nor let go by what the gyro
  reads at rest. Each place is as much further off as they may have carried
  him wrong since it was taken: along the way he went, by the furthest any
  recorded walk's share lay from the model's (`[loops.map] share_off_most`:
  five walks toward a wall, a quarter of the way); aside, in a turn on the
  spot, by the way between his shoulders and the middle of his feet for each
  radian, since what a turn turns him about is not measured; and by how
  unsure the gyro's rest reading is, for as long as he moves. How far off
  that is across a line is kept by the way he went, whichever way the
  frame's axes lie: a straight walk leaves what lies beside his way as sure
  as it was. A place that may be too far off is
  let go. Everything is let go when something his steps do not explain moves
  him, when nothing says how he went, when he is tipped while no posture
  of his own has him so or the gyro turns him while his legs are held still
  (a hand has him: `Estimate::handled`), and when the exploring mode begins
  (nothing watched the floor while it was off).
- A hand that lifts him and keeps him level, or slides him, shows in
  neither his steps nor his attitude: a slide of 50 mm in a second would
  tip what the board feels by a degree or two, no more than his own small
  moves do. The one witness is sight, and what it is asked is where the
  landmarks he has held since he came to stand have him *by themselves*
  (`Estimate::says`). Where he holds himself to be is no answer: that his
  steps took him nowhere is in it, and landmarks far off move too little in
  a slide to speak against that. A landmark says so no further back than
  its keyframe was taken and its distance was told from a place those
  before it bear out picture after picture (`since_s`, `borne_since_s`), and says nothing while its own distance
  is not surely known: of points all a little further off than he takes
  them to be, a slide is told as a part of itself. Standing where he stood, to `same_mm`, by
  landmarks that fix it that well, the floor is his. Further off than that,
  and than they are unsure, for `lost_pictures` pictures in a row, it is let
  go and he looks down anew; so too when a hand's turn is felt, at once.
  When they cannot say, for as many in a row, it holds no foot
  (`Footing::unseen`) until they can, or until he has waited
  `unseen_wait_s`: then it is his again and he sets off on it. That is a
  choice, the owner's: he sets off sooner, and a hand that moved him
  unseen may have him put a foot over an edge. The floor is not let go
  for want of an answer, for a look down takes his eyes off what he stood by:
  each look would let go what it heard, and he would look and never walk.
  As he walks it is not so: his steps carry the floor he knows along, sight
  is not asked, and a hand that slides him then goes unnoticed. With
  no landmark placed yet, as at a start, nothing watches, and the floor is
  taken as it is heard. A sit of his own keeps his feet where they stand
  (`OFF_FEET` POSED): what he knew is kept for when he is up again.
- A move is allowed when that floor holds all four feet, as the model has
  his legs: a walk ahead as far as his steps may really carry them (the way
  asked and that share more) and a step's length further; the guard's walk
  back the same; a turn on the spot through its whole swing (about his
  shoulders and about the middle of his feet, both); and a trick of his own
  by room about each foot.
- How fast a leg is walked goes by that floor too (`footing_leg`). What
  must lie within it beyond the way asked (a step's length, and what he goes
  before a stale place is seen to be one) is shorter the slower he walks:
  the walk's stride goes by its speed. So where the floor he knows is short
  he walks slower: the fastest, up to `walk_mm_s`, at which it holds the
  least leg (`leg_least_mm` at `walk_mm_s`, a second's walk at any speed),
  and never slower than the walk's shortest stride makes him
  (`[loops.walk]` stride_min_mm a cycle: 8 mm/s).

So the floor he knows is not trusted for long; it is renewed by looking.
At each stand the chooser's look down is one look from side to side
(`ACT_CHOICE` flag SWEEP), slow enough for the echo to be taken on the way.
There are three such looks, each stated by how far below level the sensor's
beam looks (`[loops.explore] look_down_deg`), not by what the head is told:
the neck tips the head as it pans, so the tilt told is worked out from the
neck for each pan (`map/footing.h` `tilt_for`), and which look a reading is
of goes by the beam's own angle. The shallow one hears a floor a leg ahead,
where the floor answers it, and goes as far as `sweep_pan_deg` to each
side: the floor heard beside his shoulders is what holds a turn's swing
once his steps have brought him level with it. The steep one, as far down
as his head goes, hears the floor just ahead of his feet, and is the one a
smooth floor may still answer: a smooth floor throws a shallow sound away.
The one between them, with the head turned to each side, hears the ground
beside and ahead of each front foot, a step or two on: it is the look that
says both front feet have floor where the shallow one is not answered.
With the floor heard only straight ahead he does not walk, since nothing
has said that both front feet have floor. He turns on the spot where the
floor he knows holds the swing of his hind feet, and nothing his grid has
standing lies where his body then comes; as much of a turn as the floor
holds is offered. The sensor never hears the floor where his hind feet
swing, so by hearing alone a turn is held only after a straight walk, and
seldom (worklist 624). With no way on and no turn, and only then, he walks
straight back, up to `back_mm`. Nothing looks behind him, so a walk straight
back (his own, and the guard's back-off in this mode) goes only over ground
his own feet have stood on: the places where he stood, as his steps and the
gyro have carried them, and the ground between (`Footing` kStood,
`footing_stood`); never over ground he only heard before he came past it,
nor over ground taken on assumption. A way he has looked from where he
stands is looked again after `looked_s`.

Whether a floor answers is itself learned from the readings
(`Footing::heard_share`, `FOOTING` flags). For each look down he keeps the
share of its last readings that were the floor's echo. The echo of a look is
taken as floor only while that share says the floor answers it here: one
echo from something that stands where the floor would answer makes no floor.
Where a look that the floor answers gets no echo, the floor ends, and he
does not go past it. Where the floor answers the shallow look he walks with
his head held so, going from one side to the other: the floor is heard on
the way as wide as both front feet go, a leg is offered as far as
`leg_most_mm`, and it goes on while the floor he hears ahead of him holds
his feet: where it stops answering, what he knows stops going on ahead of
him and the leg ends. The guard, by the same rule, still sees what stands
nearer than the floor's echo.

Where it does not answer the shallow look (tried from side to side at one
stand with no echo, and not answered for sure since a hand last had him:
`Footing::smooth`, `heard_near`), the floor is a smooth one: it throws a
shallow sound away, and that is no evidence that it ends. What he hears of
it lies near. The steep beam meets the floor between his front feet's ways,
7 to 9 cm before his shoulders and within some 3 cm of his middle, and his
feet go at 3.5: it says there is floor ahead of him and cannot say how
wide. Nothing is assumed of the width: ground beside a heard place is floor
only where a beam turned that way heard it. The middle look does that: with
the head to each side its places lie up to 10 cm from his middle and 8 to
14 cm ahead, and with them the floor he knows holds both front feet some 7
cm on: a leg of 3 to 4 cm, his head level as he walks so that the guard
sees ahead. Where the floor answers the steep look alone the strip holds no
leg by hearing: there the ground about his feet is taken on assumption, as on a
floor that never answers, once the steep look has answered all the way across at the stand, and where it loses the
echo under his head the floor ends for him (worklist 655). On every floor that answers, the floor he knows
is the ground between places that were heard or stood on, each line drawn
in by what its ends may be off: on a top with no notch that ground lies
inside the top, however an edge lies to his heading.

A floor that has never answered the steep look gives him nothing to go by,
and by the owner's decision he walks on it all the same: after
`assume_readings` silent readings of the steep look at a stand, the ground
`assumed_mm` about his feet is taken as floor *on assumption* (`FOOTING`
flag ASSUMED and its count `assumed`, the grid's cells ASSUMED: never as
heard). It lets him go a leg of some 8 cm or turn, with the distance guard
and everything else as for a key's walk, and it is taken anew at each stand
by another silent look. Nothing holds him at an edge of such a floor.
Silence there says nothing of where it ends, and neither does an echo from
beyond: on the owner's wood floor a shallow look read 0.4 to 1.9 m where
the floor should have answered at 0.15, which is the sound thrown on to
something else. Once the steep look has had the floor's echo, nothing is
assumed any more, until a hand has had him or his servos were off: he may
then stand on another floor.

A look's rate: while sight follows points the head turns no faster than a
share (`[loops.explore] look_blur_share`) of the rate at which a picture is
smeared as far as `[model.follow] blur_px` in the time the sensor must
gather light for a picture that can be followed, in the light there is
(`vision::follow_dps` of what the camera's loop says it needs): in a lit
room about 45 degrees a second, in a dim one down to 11. Every
`SET_HEAD` of the mind is asked of the request path, and the head has one
owner at a time (`request/request.h` `head_asked`, `head_release`). A look
asked is in force until another replaces it or its asker lets go (the mode
that asked it ends, the guard's zone clears). While one is in force, a
posture move and the way out of a stopped move leave the head where the
look has it: their keys do not drive the pan and the tilt. With none in
force the head goes to where the posture he is in, or is asked into, has
it, by the same `SET_HEAD` at the rate of his looks: never with the legs in
the legs' time (the board's own pace for a posture is 150 degrees a
second). A trick's own frames have the head while it plays, and when it
ends the head goes back the same way. The board holds a look while a move
of his own that plays has the head; the mode begins no act then. Its idle
moves come only in its pauses: while an act is under way or due the alive
layer begins nothing, and one of its moves that still plays when a pause
ends plays to its end, since an act begins only when nothing of his plays.
A look begins when he stands (he is stood up first) and is over when
something sits him down: what a look down hears is heard from standing. A look is over when the head
is believed where it was asked, or has stopped at its limit, not by the clock.

The check against a source: before a reading is put in, what the grid had
along the beam is held against it (`RANGE_GRID_RESIDUAL`): the distance to
the first blocked cell less the reading, a reading of something the grid did
not have, and nothing heard where it had something.

**Things** (later). Landmarks that stand together and move together (or stay
together) are one thing: a number, a place, a size, how sure, when last
seen, and, when something has said so, a kind (a person, a face, a cup, his
charger). A kind is a belief gathered over several views. For a closer
look a stage may ask for a window of the full picture where a thing is; the
whole picture is never worked at full size.

**What moves.** The map is of what stays put, and he must not take a
moving thing for a fixed one, or he would misplace himself by it. A point
that lands where no motion of his own explains is not forced into the map:
it is set aside (`MOVING`). Nothing in the map is for ever: a landmark not
found where it should be, several times, from where it should be visible, is
forgotten.

Later: a point set aside is followed on its own. Points set aside that move
together are a moving thing, with a place, a speed and a direction, carried
on between pictures like anything else he follows. A thing that has gone is
forgotten; a blocked cell of the grid that is later seen through becomes
free. So a cup that was on the table and is now in a hand stops being part of the
room, is a moving thing while it moves, and becomes part of the room again
where it is put down. Each thing keeps what it has been seen to do: stayed
put, moved by itself, or been moved.

**What is around Kilo now.** Where he is, the landmarks, the grid, the
floor about his feet and what he would best do next are in one
structure (`kernel/mind/state/around.h`) beside "what Kilo is now", kept by
the estimator for everything above it, a whole one after each picture. The
exploring mode, the guard's back-off and the mode's tricks read it;
`Things` has no place in it yet. Behaviour never reads a
picture: it asks here what is around him, where and how sure, and how old
that is.

**Choosing where to look.** Each act he could take to know more is scored by
what it is expected to show, in cells' worth of what he does not know, for
the seconds it should take (`kernel/mind/map/choose.h`, the stage
`act_choose`, last on the estimator's core, so it gives way first). A look:
one of a few pans and tilts of the head, for the cells nobody has said
anything of along the beam, the ground not yet floor before his feet, and
any way the camera has not looked from near here. A turn on the spot: the
unknown cells it brings within the head's reach; none is offered while
something blocked or an end of the floor is within the swing of his hind
feet, nor unless the floor about his feet holds all four through the swing.
A walk: to a border of the
floor he knows, a cell he may stand on beside ground nobody has said is
floor, reached only over floor he may walk on with his feet's width, and
as far from anything blocked or an end of the floor as his feet swing in a
turn, a margin and what he is unsure of his place; what is asked for is one short straight leg
of the way, as long as the floor about his feet holds them (after the turn
to face it when it holds them through that, else straight ahead), and then
he looks again. A look down is worth the ground it would add to the floor
about his feet. A short walk aside when he follows
many points whose distance he does not know: passing them shows it. And
while he does not know where he is: a look to where the map has most
landmarks to know himself by, from where he last knew himself, or the ways
he has not looked; never a turn or a walk. The best is the choice
(`ACT_CHOICE`, with the best of each kind), part of what is around him.

Sight has no way of its own to move him. The exploring mode (C7; the
behaviour `explore` in its exploring setting, `kernel/mind/behaviour/explore.h`)
takes the choice and asks for it as any behaviour asks: the head by a look
request, a turn and a walk by walk requests, through the one request path.
A turn begins only when the floor about his feet holds them through it, a
leg goes no further than it holds them, measured by his own steps, and
stops when it no longer does. And an act that moves him begins and goes on
only while where he is was told a moment ago (`[loops.explore]` `fresh_s`),
he knows where he is, and his place has not been moved under him: when the
pictures stop, the estimator's core falls behind, he is lost or his place
jumps, the walk or the turn is stopped at once by the same request path,
and `ACT` says which. Nothing is walked or turned by time alone. The
guard's back-off and the mode's own tricks are asked of the same floor: in
the exploring mode he backs off or plays a trick only where it holds his
feet for it, and else stays and looks. Sight is in use while the mode
lasts: asked for as it begins, and again whenever what refused it is over
(C7 is pressed while he is limp after every start). What each act
gave, the cells and landmarks known more at the first picture after it, is
recorded beside what was expected (`ACT`): the residual that says how good
the scoring is. Nothing learns from it yet.

**Recording.** While he is awake and not in maintenance: the reduced
picture, `TRACKS` every picture, keyframes and landmarks when they change,
where he is every picture, and every residual. The back half is run again
from `TRACKS` and the body's streams alone, on the laptop, as the recording
says he ran it (`python -m kilo.logs stages`: a stage he left out for want
of time is left out again), or with other numbers. The front half needs
pictures a person could look at, and those are recorded only while sight
is in use: one switch in what Kilo is now (`state/kilo.h` `Sight`), asked
for through the request path by a sight session from a laptop or by the
exploring mode, and off by itself when he goes limp, falls asleep or is
put into maintenance. While it is on the working picture is kept once a
second and a whole frame every few seconds; in a sight session every
working picture. `SIGHT_USE` says each change. Of all this the
repository keeps where he is, how sure, and what each source was off by; the
pictures, `TRACKS`, `KEYFRAME`, `LANDMARK` and `MOVING` stay outside it ("What
stays out of the repository", above).

**Proof before use.** Each stage is first held against made scenes, where a
drawn room is seen from a known path and the right answer is known exactly,
then against recordings. `python -m kilo.logs corners` says what `points`
finds in his own whole frames, and how much of it again in the next frame
while he is still; `kilo.logs stages` runs `points` and `follow` over the
whole pictures a recording has, and the estimator over its `TRACKS`. The
whole of it is held against truth in one test (`kernel/host/tests/test_sight.cpp`):
made pictures through both workers into a recording, where he says he is
against where the run had him, a hand over the lens, and the map across a
restart. The exploring mode is held against truth in rooms he moves
through by himself (`kernel/host/tests/test_explore.cpp`, `explore_rig.h`):
the whole mind against a body that goes as the mind's own walker has it go,
the distance sensor hearing a made room, and each picture's tracks put where
the true lens has points of the room; what he then knows of the floor,
where he says he is, what he chose, and that he walked into nothing and off
nothing. On made tables each of his four feet is held against the top's
edges at every tick: other sizes and seeds, starts at an edge and at a
corner, his place forced off slowly and at once, steps that carry him
further than the model says, a top that answers only a steep beam, one that
gives no echo at all (on which he walks on assumption, and the run says
whether a foot then left it), one that shows no mark, a
card's map from another start, a fall, a lift and a trick, pictures that
stop in a walk and in a turn, and the guard asking him back at an edge. Outside the exploring mode nothing sight believes moves him. In
it, what sight would have him do is asked through the same check as any
other request, and the guard and the watch hold for it as for a key; its
residuals over recordings are what says how far it can be trusted.

**Looking at what he has seen.** `python -m kilo.logs export FILE --out DIR`
writes a boot as files the usual programs of this field open, in metres and
in his world's axes. COLMAP opens `colmap/`: a camera a keyframe, with its working
picture where the recording has one, and a point a placed landmark with every
place it was seen. MeshLab and CloudCompare open `landmarks.ply`, which has for each
point how unsure its distance is and whether it lies on the floor. `evo` reads
`path.tum`, and for a made recording holds it against `truth.tum`. ROS's `map_server`
loads `grid.yaml` and `grid.pgm`, in which an end of the floor counts as blocked. `python -m
kilo.logs rerun FILE` puts the same run on a time line for the Rerun viewer: pictures, followed
points, the camera, the landmarks as they came, the grid, the distance sensor's
beam, when he was lost and what he chose; with `--serve` the viewer is a page
for a browser, on this machine alone and reached from another through ssh. The
map in both is the estimator's own, run again over the recording through the core
library (`kernel/host/core/atlas.h`); the laptop's side changes only
conventions. A boot begun with the card's map needs that map (`--map`). COLMAP's
RADIAL camera is his lens exactly; Rerun's camera has no bend. Everything
exported describes the home he lives in, so a place inside the repository is refused.

The made scenes (`kernel/host/made_run.h`, `made_scene.h`) are ground truth, not
a likeness. What Kilo does in one is planned by the walk's own solver, with
the sway the model gives it and the head as the board's own rules move it, so
where he is at every moment is known exactly; the gyro's samples, the attitude,
the keys and the distance sensor's echoes are made from that. The room is flat
faces with a pattern of random patches. A ray for every pixel of the sensor
goes out from where the lens is and through what it does to it, and a pixel is
the pattern's mean over the patch it sees, so the frame is the sensor's own
format with every edge in its place to a small part of a pixel, and any place
in a picture can be asked for the point of the room it shows, and any point of
the room for its place in any picture, or what hides it. Blur, noise, the rows
read one after another, a gyro that drifts and steps that carry him less than
they should are options, each a number. The mind's own check of the picture
against the gyro and the head agrees with them, which proves the two halves of
the scene against each other. Where the camera is, given where he is and his
joints, is one function for the scenes, the estimator and the checks
(`kernel/mind/state/view.h`).

## Rules that constrain changes

- Plan every move on the one model. No special-case constants.
- The body takes poses and corrects error itself. Do not make the mind drive
  joints tick by tick around the body's balance, and do not move decisions
  that need the model onto the body.
- A key press acts or gives the refused signal. Nothing is silent:
  diagnostics go to the log.
- An eye signal exists only for something the person beside Kilo can act on.
- New replaces old. A replaced gait, move or kernel is deleted; git keeps it.
- What is made from the spec is never committed and never edited: builds and
  imports make it. `body/src/proto` and `kernel/mind/proto` are links to
  `protocol/c`.
- The mind's main loop never blocks. Long work (planning a move) is done a
  slice per pass; saving to the card runs on the second core, and the loop
  itself reads the card only when nothing moves.
