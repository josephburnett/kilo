# Kilo

Kilo is a robot cat: a Petoi Nybble with a Raspberry Pi 2 B mounted on its
NyBoard. This repository is all of his software.

![How Kilo's sensors, board, mind and computer tools work together](docs/how-kilo-works.svg)

Start at Kilo, on the left of the drawing. What he senses runs along the top
and becomes an idea of where he is. That sets his goals, on the right. Goals
become moves along the bottom, back to his legs. Blue arrows carry what he
senses and knows, pink ones what he wants and does, and brown dashes the model
of his body and what it learns.

Most parts predict what should happen, measure what did happen, and act on the
difference. Balance, sight, the map and the learning all do this. There are no
neural nets. The prediction comes from a model of his body with named numbers.

## Five paths through the drawing

**He wobbles.** The gyro and accelerometer feel him tip. The board compares his
tilt with the tilt the plan expects and shifts the legs that are on the floor,
50 times a second. The mind watches the same difference and stops the move if it
grows past what balance can correct.

**He finds where he is.** He follows the same spots from one camera picture to
the next. His steps and the gyro predict where he is now, and the landmarks he
sees correct that. One camera cannot tell a small near room from a large far
one, so the distance sensor and the camera's height above the floor give the
real lengths.

**He sets his own goal.** Key C7 on the remote puts him in exploring mode. He
scores every look, turn and short walk by how much new he expects to learn for
the seconds it takes. The best one becomes his goal, and it is planned and
checked like a move you ask for.

**You press a key.** The board decodes the key and the mind works out what you
want him to end up doing. The move is planned on the model, checked, and played
while the mind watches. If he cannot do it, his eyes flash and the log says why.

**He learns from a run.** Everything he sensed and decided is on his SD card. A
computer runs the same program over the recording, finds where the model was
wrong, and corrects the numbers. They are built into his next program.

## The parts

Each name links to the file that does the job. Most of those files begin with a
plain description of what they do.

### Sensors and servos

| Part | What it does |
|---|---|
| [Camera](kernel/mind/camera/camera.h) | Takes 15 pictures a second from his head. It is wired to the Pi. The other sensors are wired to the board. |
| [Gyro and accelerometer](body/src/hal/mpu6050.h) | One chip on the board. The gyro measures how fast he turns. The accelerometer measures gravity and knocks. |
| [Distance sensor](body/src/hal/ultrasonic.h) | Sends a sound pulse from his face and waits for the echo. Pointed down, it can hear whether there is floor ahead of his feet. |
| [Battery voltage](body/src/hal/adc.h) | Drops as the battery empties, and also while he works hard. |
| [Remote control receiver](body/src/hal/ir.h) | Picks up the infrared signal from the remote. |
| [Servos and eyes](body/src/hal/pca9685.h) | Eight servos move his legs, two his neck and one his tail. The lights in his [eyes](body/src/hal/eyes.h) show the person next to him what he is doing. |

### The board in his body

Code: [`body/`](body/).

The board keeps him balanced and safe by itself, even if the mind stops.

| Part | What it does |
|---|---|
| [Tilt and turn](body/src/core/attitude.h) | Combines the gyro and accelerometer into how far he leans and how fast he turns. |
| [Echo timing](body/src/hal/ultrasonic.cpp) | Turns the time an echo took into a distance. |
| [Battery smoothing](body/src/core/battery.h) | Smooths the voltage and corrects for its own supply sagging. |
| [Key decoding](body/src/core/ir_nec.h) | Turns the infrared flashes into a key. |
| [Reflexes](body/src/core/reflex.h) | Makes him safe after a fall, when the mind goes silent, and when the battery is nearly empty. |
| [Balance](body/src/core/balance.h) | Shifts the legs on the floor to bring his tilt back to the one planned. |
| [Joint limits](body/src/core/arbiter.h) | Decides which part moves each joint, and keeps every joint inside its range and speed. |

### The mind

Code: [`kernel/`](kernel/).

The mind is a C++ program that runs on the Pi with no operating system.

Sight ([`kernel/mind/vision/`](kernel/mind/vision/), [`kernel/mind/cross/`](kernel/mind/cross/)):

| Part | What it does |
|---|---|
| [Light control](kernel/mind/vision/light.h) | Compares each picture's brightness with what it should be and sets the exposure for a later one. The exposure is shorter when he turns fast, so pictures do not smear. |
| [Find corners](kernel/mind/vision/points.h) | Picks small spots that stand out, spread over the picture, that he can find again in the next one. |
| [Follow points](kernel/mind/vision/follow.h) | Uses the gyro and the head's position to guess where each spot is now, then finds it by what it looks like. |
| [Check the turn](kernel/mind/cross/turn.h) | Measures how far the picture's movement differs from what the gyro and the head say. |

Where he is and what is around him ([`kernel/mind/map/`](kernel/mind/map/)):

| Part | What it does |
|---|---|
| [Where he is](kernel/mind/map/estimate.h) | Keeps his position and heading, and how sure he is of them. When he is lost he looks around until he recognises a place. |
| [His map](kernel/mind/map/store.h) | Keeps landmarks and the views he remembers, and [adjusts recent ones together](kernel/mind/map/adjust.h) so they agree. It stays on his SD card between runs. |
| [The floor around him](kernel/mind/map/grid.h) | Marks each patch of floor as free, blocked or unknown, and lets old knowledge fade. A [stricter record](kernel/mind/map/footing.h) of the floor near his feet says where he may step. |
| [What to look at next](kernel/mind/map/choose.h) | Scores each look, turn and walk. While he is lost it offers only looks. |

What Kilo is now ([`kernel/mind/state/`](kernel/mind/state/), [`kernel/mind/perception/`](kernel/mind/perception/),
[`kernel/mind/power/`](kernel/mind/power/)). The rest of the mind reads his state from one structure,
[`kernel/mind/state/kilo.h`](kernel/mind/state/kilo.h):

| Part | What it does |
|---|---|
| [Do the sensors agree?](kernel/mind/cross/checks.h) | Lines up the clocks and compares the sensors with each other. After a start it [waits until the tilt can be believed](kernel/mind/cross/settle.h). |
| [Posture](kernel/mind/state/sensed.h) | Says whether he is standing, sitting, lying or fallen, and whether he is still. |
| [Touch](kernel/mind/perception/touch.h) | Compares how he is with how he should be if nobody touched him. The difference tells him he was tilted, lifted, tapped or petted. He has no touch sensor. |
| [Battery left](kernel/mind/power/battery.h) | Works out [how far his own work pulls the voltage down](kernel/mind/power/draw.h), and from that how full the battery is. |
| [What is ahead](kernel/mind/perception/range.h) | Turns echoes into a distance, and notices something [coming at him fast](kernel/mind/perception/approach.h). |
| [Falls and knocks](kernel/mind/cross/landing.h) | Catches hard landings that end level, which the board does not count as falls. |

What he wants next ([`kernel/mind/behaviour/`](kernel/mind/behaviour/)):

| Part | What it does |
|---|---|
| [Your wish](kernel/mind/state/want.h) | Holds what the last key or the computer asked for. A newer one replaces it. |
| [Distance guard](kernel/mind/guard/guard.h) | Stops a forward walk near an obstacle and backs him off if he is too close. This is the one case where it overrules a key. |
| [Moods](kernel/mind/behaviour/drives.h) | Keeps four levels that rise and fall: energy, curiosity, company and excitement. |
| [Choose a behaviour](kernel/mind/behaviour/selector.h) | Scores exploring, idling, napping, greeting and startling by his moods and what he notices, in the random and exploring modes. Being fallen or low on battery comes before any score. |
| [Exploring mode](kernel/mind/behaviour/explore.h) | Carries out the best next look, turn or walk, and stops it if the floor is not safe or he no longer knows where he is. |
| [Small moves of his own](kernel/mind/behaviour/alive.h) | Shifts, glances and now and then a trick, when nothing else has his body. |

From a wish to a move ([`kernel/mind/engine/`](kernel/mind/engine/), [`kernel/mind/watch/`](kernel/mind/watch/)):

| Part | What it does |
|---|---|
| [One way in](kernel/mind/request/request.h) | Takes every request, whoever makes it, and answers yes, or no with a reason. One part keeps track of [who has his body](kernel/mind/state/owner.h). A person and the distance guard come before his own ideas. |
| [Plan the move](kernel/mind/engine/make.h) | Works out the steps and poses from the model each time a move is asked for. |
| [Check it first](kernel/mind/engine/check.h) | [Follows the move on the model](kernel/mind/engine/predict.h) before he makes it: whether he tips, and what each servo carries. A past fall does not forbid a trick. Too little battery does, and so does a pose he cannot reach. |
| [Play and watch](kernel/mind/tricks/player.h) | Sends the board poses a little ahead of time, each with the tilt and the feet expected. It [stops the move](kernel/mind/watch/watch.h) and lands him if he strays too far from the plan. |

### The model

Code: [`protocol/`](protocol/).

One model of his body holds his lengths and weights, the speed of his servos,
the delay of each sensor and every limit. Each number is written once. The
board, the mind and the computer tools are all built from it. [`model.toml`](protocol/model.toml)
is kept by hand, and [`learned.toml`](protocol/learned.toml) holds the numbers
his recordings teach. [`streams.toml`](protocol/streams.toml) lists every kind
of data he records and every step that transforms it.

### The computer, after a run

Code: [`tools/`](tools/).

| Part | What it does |
|---|---|
| [SD card](kernel/mind/record/recorder.h) | Holds every reading, decision and picture, each with its time. Recordings are moved off it, and the map stays on it. |
| [Run it again](tools/kilo/logs/stages.py) | Runs the mind's own code over a recording, with the same numbers or with others. |
| [Learn](tools/kilo/logs/learning.py) | Works out better numbers from many runs and tests each one on a run it was not learned from. A number that predicts worse than before is reported and not used. |
| [Reports and simulator](tools/kilo/logs/card.py) | Says what happened in each run, and tries new programs on a [simulated Kilo](kernel/mind/sim/dynamics.h) first. |

## Not built yet

Kilo does not recognise people or objects. His map holds about one room's worth
of views, so it cannot cover a whole home. His need for company is met by being
petted, because he cannot see a face. [`docs/known-gaps-worklist.md`](docs/known-gaps-worklist.md) lists
everything known to be wrong, unmeasured or unfinished.

## Working on him

[`make`](Makefile) lists the commands a person needs: building, testing, writing his SD card
and looking at a run. It changes nothing by itself.

- [`docs/setup.md`](docs/setup.md): set up a computer, build, test and write the card.
- [`docs/keys-and-signals.md`](docs/keys-and-signals.md): what each remote key does and what his eyes show.
- [`docs/how-it-works.md`](docs/how-it-works.md): the full account of how he works, for someone changing the code.
- [`protocol/README.md`](protocol/README.md): the messages between the board and the Pi, and how to change them.
- [`data/`](data/): recordings of his runs and what was learned from them, with no pictures or maps.
- [`legacy/`](legacy/): files from Petoi's original firmware that the build and tests still read.

Kilo began as a fork of Petoi's [OpenCat](https://github.com/PetoiCamp/OpenCat).
Licence: MIT. The Pi kernel links Circle, which is GPLv3, and its author's
libcamera, which is GPL-2.0.
