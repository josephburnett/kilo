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

### Sensors and servos

| Part | What it does |
|---|---|
| Camera | Takes 15 pictures a second from his head. It is wired to the Pi. The other sensors are wired to the board. |
| Gyro and accelerometer | One chip on the board. The gyro measures how fast he turns. The accelerometer measures gravity and knocks. |
| Distance sensor | Sends a sound pulse from his face and waits for the echo. Pointed down, it can hear whether there is floor ahead of his feet. |
| Battery voltage | Drops as the battery empties, and also while he works hard. |
| Remote control receiver | Picks up the infrared signal from the remote. |
| Servos and eyes | Eight servos move his legs, two his neck and one his tail. The lights in his eyes show the person next to him what he is doing. |

### The board in his body (`body/`)

The board keeps him balanced and safe by itself, even if the mind stops.

| Part | What it does |
|---|---|
| Tilt and turn | Combines the gyro and accelerometer into how far he leans and how fast he turns. |
| Echo timing | Turns the time an echo took into a distance. |
| Battery smoothing | Smooths the voltage and corrects for its own supply sagging. |
| Key decoding | Turns the infrared flashes into a key. |
| Reflexes | Makes him safe after a fall, when the mind goes silent, and when the battery is nearly empty. |
| Balance | Shifts the legs on the floor to bring his tilt back to the one planned. |
| Joint limits | Decides which part moves each joint, and keeps every joint inside its range and speed. |

### The mind (`kernel/`)

The mind is a C++ program that runs on the Pi with no operating system.

Sight (`kernel/mind/vision/`, `kernel/mind/cross/`):

| Part | What it does |
|---|---|
| Light control | Compares each picture's brightness with what it should be and sets the exposure for a later one. The exposure is shorter when he turns fast, so pictures do not smear. |
| Find corners | Picks small spots that stand out, spread over the picture, that he can find again in the next one. |
| Follow points | Uses the gyro and the head's position to guess where each spot is now, then finds it by what it looks like. |
| Check the turn | Measures how far the picture's movement differs from what the gyro and the head say. |

Where he is and what is around him (`kernel/mind/map/`):

| Part | What it does |
|---|---|
| Where he is | Keeps his position and heading, and how sure he is of them. When he is lost he looks around until he recognises a place. |
| His map | Keeps landmarks and the views he remembers, and adjusts recent ones together so they agree. It stays on his SD card between runs. |
| The floor around him | Marks each patch of floor as free, blocked or unknown, and lets old knowledge fade. A stricter record of the floor near his feet says where he may step. |
| What to look at next | Scores each look, turn and walk. While he is lost it offers only looks. |

What Kilo is now (`kernel/mind/state/`, `perception/`, `power/`, `cross/`). The
rest of the mind reads his state from here:

| Part | What it does |
|---|---|
| Do the sensors agree? | Lines up the clocks and compares the sensors with each other. After a start it waits until the tilt can be believed. |
| Posture | Says whether he is standing, sitting, lying or fallen, and whether he is still. |
| Touch | Compares how he is with how he should be if nobody touched him. The difference tells him he was tilted, lifted, tapped or petted. He has no touch sensor. |
| Battery left | Works out how far his own work pulls the voltage down, and from that how full the battery is. |
| What is ahead | Turns echoes into a distance, and notices something coming at him fast. |
| Falls and knocks | Catches hard landings that end level, which the board does not count as falls. |

What he wants next (`kernel/mind/behaviour/`, `guard/`, `state/want.h`):

| Part | What it does |
|---|---|
| Your wish | Holds what the last key or the computer asked for. A newer one replaces it. |
| Distance guard | Stops a forward walk near an obstacle and backs him off if he is too close. This is the one case where it overrules a key. |
| Moods | Keeps four levels that rise and fall: energy, curiosity, company and excitement. |
| Choose a behaviour | Scores exploring, idling, napping, greeting and startling by his moods and what he notices, in the random and exploring modes. Being fallen or low on battery comes before any score. |
| Exploring mode | Carries out the best next look, turn or walk, and stops it if the floor is not safe or he no longer knows where he is. |
| Small moves of his own | Shifts, glances and now and then a trick, when nothing else has his body. |

From a wish to a move (`kernel/mind/request/`, `engine/`, `tricks/`, `watch/`):

| Part | What it does |
|---|---|
| One way in | Takes every request, whoever makes it, and answers yes, or no with a reason. A person and the distance guard come before his own ideas. |
| Plan the move | Works out the steps and poses from the model each time a move is asked for. |
| Check it first | Follows the move on the model before he makes it: whether he tips, and what each servo carries. A past fall does not forbid a trick. Too little battery does, and so does a pose he cannot reach. |
| Play and watch | Sends the board poses a little ahead of time, each with the tilt and the feet expected. It stops the move and lands him if he strays too far from the plan. |

### The model (`protocol/`)

One model of his body holds his lengths and weights, the speed of his servos,
the delay of each sensor and every limit. Each number is written once. The
board, the mind and the computer tools are all built from it. `model.toml` is
kept by hand, and `learned.toml` holds the numbers his recordings teach.

### The computer, after a run (`tools/`)

| Part | What it does |
|---|---|
| SD card | Holds every reading, decision and picture, each with its time. Recordings are moved off it, and the map stays on it. |
| Run it again | Runs the mind's own code over a recording, with the same numbers or with others. |
| Learn | Works out better numbers from many runs and tests each one on a run it was not learned from. A number that predicts worse than before is reported and not used. |
| Reports and simulator | Says what happened in each run, and tries new programs on a simulated Kilo first. |

## Not built yet

Kilo does not recognise people or objects. His map holds about one room's worth
of views, so it cannot cover a whole home. His need for company is met by being
petted, because he cannot see a face. `docs/known-gaps-worklist.md` lists
everything known to be wrong, unmeasured or unfinished.

## Working on him

`make` lists the commands a person needs: building, testing, writing his SD card
and looking at a run. It changes nothing by itself.

- `docs/setup.md`: set up a computer, build, test and write the card.
- `docs/keys-and-signals.md`: what each remote key does and what his eyes show.
- `docs/how-it-works.md`: the full account of how he works, for someone changing the code.
- `protocol/README.md`: the messages between the board and the Pi, and how to change them.
- `data/`: recordings of his runs and what was learned from them, with no pictures or maps.
- `legacy/`: files from Petoi's original firmware that the build and tests still read.

Kilo began as a fork of Petoi's [OpenCat](https://github.com/PetoiCamp/OpenCat).
Licence: MIT. The Pi kernel links Circle, which is GPLv3, and its author's
libcamera, which is GPL-2.0.
