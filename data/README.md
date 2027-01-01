# Kilo's data

Everything Kilo records lives here, in the repository, so a session on
either machine has all of it after a pull. Keep every boot, whether or not
anything learns from it yet: a later model may need what nobody reads
today.

## Capturing

On either computer: what shows the owner's home stays on the one that
fetches it, outside the repository. Pull first. Then fetch, before any update:

- With his SD card in the reader: `make move-recordings`, which also takes
  them off the card; then `make learn`.
- Over the network: `kilo fetch --host IP`, which learns from them itself.

Both bring every boot this folder does not have yet, the same files byte
for byte. Learning refreshes `index.json`; `python -m kilo.logs card FILE`
prints a boot's run card. Then check the index, commit the new
files and push, so the other machine has them.

No picture is in here, and nothing from which the room Kilo lives in could be
drawn: not the points he follows and what they look like (`TRACKS`), not the
keyframes and landmarks of his map (`KEYFRAME`, `LANDMARK`), not where a thing
that moved was seen (`MOVING`), not the cells of his floor plan (`GRID_AT`,
`GRID_CELLS`), not where he was in the room (`WHERE`, `FOUND`), nor the place
he chose to walk to (`ACT_CHOICE`). A boot with these in it is written with each picture's size and
SHA-256 in its place, and in each block one record (`KEPT_APART`) in the place
of all the others: which they were, how many, and their size and SHA-256
together. The bytes go to `~/kilo-logs/pictures/bN.pictures` on the machine
that fetched it. They are private and are not in the repository, so they are
only on that machine: copy the file to the other one if it needs them. From
both, `kilo.private.rebuild_file` gives the recording as Kilo made it, and
`python -m kilo.logs pictures FILE --export` the pictures.

Nor is his map in here. It is a file of its own on the card (`kilomap/map.kmap`),
of the rooms he lives in; a fetch backs it up in `~/kilo-logs/maps/` on the
machine that fetched it and leaves it on the card.

Nor is anything exported from a recording. `python -m kilo.logs export` and
`python -m kilo.logs rerun` write his map, his path, the floor and his pictures as files other
programs open. They describe the home as the recordings' private bytes do, so both
refuse a folder in here; keep the files on the machine they were made on.

What a recording in here can still tell of the room: how many points he saw
and how far each source was off (`SEEN_RESIDUAL`, `STEP_RESIDUAL`,
`HEADING_RESIDUAL`, `RANGE_MAP_RESIDUAL`, `RANGE_GRID_RESIDUAL`); how big his
map was (`MAP_FILE`); how the picture shifted (`MOTION`, `BLOCKS`); what the
exploring mode did and how it came out, as a kind of act and counts, with no
place (`ACT`); and how far off the distance sensor heard something ahead of
him (`TELEMETRY`). Where he was is not in here. His steps and turns are, as
what was asked of his legs and what the gyro read (`POSE`, `IMU_RAW`) and,
between two keyframes, how far sight had him go (`STEP_RESIDUAL`): whoever adds
those up has a rough way of his, and with the distance sensor's readings along
it a rough outline of what he walked beside. It cannot tell what anything
looked like, nor where any point he saw was.

A new stream follows the same rule: one from which the room could be drawn has
`repository = "DIGEST"` in `protocol/streams.toml`, and
`tools/tests/test_streams.py` fails for a stream of sight's that has not and is
not named there as one about him.

Never edit, rename or recompress a recording. If something in one is wrong,
say so in an observation or in the index's notes.

## What each file is

For boot N (the number Kilo's card gives each boot):

| File | What it is |
|---|---|
| `rec-card-bN.krec` | the whole boot's flight recording: every frame between the Pi and the board, every log line, every planned move, and the digests of the camera's pictures and of what the room could be drawn from |
| `kilo-card-bN.log` | the boot's log as the Pi saved it; its first lines name the mind's build and options and the board's build |
| `run-bN-<s>s-<kind>-<id>.krec` | one walk or trick cut from the boot, starting `<s>` seconds after the Pi started |
| `run-bN-....kilolog` | the same walk's frames, from fetches by older tools; the recording beside it holds them too |
| `card-bN-body-result.txt`, `card-bN-body.json` | the card's own record of the last board flash, and the board firmware it keeps, as the fetch found them; N is the newest boot then |
| `model-accuracy.json` | how far the replay of every recorded walk and play on the dynamics is from what he read, a move, over the boots it names (`kilo model score --keep`); a test holds the dynamics to it, and the refresh names the boots it has not gone over |
| `*.fit.json` | numbers a fit (`kilo model fit`) took from the recording beside it |
| `rec-<date>-<time>.krec`, `run-<date>-<time>-...`, `kilo-<date>-<time>.log` | a time range, a run or a log fetched without a boot number, named by the fetching computer's clock |
| `observations/bN-<name>.md` | what someone saw, written down (below) |
| `older/` | copies made by earlier versions of the fetch: a folder of one day's network fetches, one machine's copy of the other's folder, the conflicting copies of an earlier card fetch, and the walk files (`.kwalk`) from before boots were numbered. Their headers say which boot each is from; the index lists them. |

A boot fetched over the network while Kilo was still in it is partial: its
file and the index say so, and up to when it goes. The next fetch replaces
it with the longer one.

### What a recording holds of his senses

Every stream is a row of `protocol/streams.toml`; `python -m kilo.streams`
prints them all, with what reads each. Of what he senses:

| Source | Raw, as it was read | What he made of it |
|---|---|---|
| gyro and accelerometer | `IMU_RAW`: every sample the sensor makes, 100 a second, those of a tick of the board's together (before protocol 3.8 the newest of each tick) | the attitude and the rates (`TELEMETRY`), how still he is (`STILL`) |
| distance sensor | `TELEMETRY` `dist_mm`, 25 or 50 a second (a new reading: `DIST_FRESH`) | how far off what is ahead is, and its zone (`RANGE`); whether it comes at him (`APPROACH`) |
| battery | `BATTERY_RAW`, 10 a second | `TELEMETRY` `batt_mv`, `BATTERY` |
| camera | `FRAME` each picture's time, while sight is in use (`SIGHT_USE`; from format 36 on, always before) `RAW` one whole picture in 5 s and `HALF` one working picture a second (in a sight session, `SIGHT_SESSION`, every one), `EXPOSURE` the shutter time and gain as the sensor's registers say, `EXPOSURE_SET` what came of each write of the mind's to them (from format 41 on the mind sets them), `SIGHT_LIGHT`, `LIGHT_EXPECTED`, `LIGHT_RESIDUAL` each picture's brightness and noise against what the setting should have given, `EXPOSE` what the mind asked of the sensor, `CAMERA_COUNTERS` the frames whole and spoiled | `REDUCED`, `MOTION`, `BLOCKS`; the points he follows (`POINTS`, `TRACKS`); where he is and the map (`WHERE`, `KEYFRAME`, `LANDMARK`, `FOUND`, `MOVING`, `MAP_ADJUSTED`, `MAP_FILE`) and what they leave (`SEEN_RESIDUAL`, `STEP_RESIDUAL`, `HEADING_RESIDUAL`, `RANGE_MAP_RESIDUAL`) |

What the arbiter was told, one thing at a time, is `TURN` (from format 20 on); who then had the body, `ACTIVITY`.
How far his attitude is from the model's for the posture he is held to be in is `POSTURE_ERROR` (from 20 on).

`STILL`, `RANGE`, `APPROACH` and `EXPOSURE` are written with the first reading
and then when they change: the last one before a moment holds then.

Older boots have less, and no tool fills it in. `STILL`, `RANGE`,
`EXPOSURE` and `CAMERA_COUNTERS` begin with recording format 19 (`host.walk_format`, which each
block's `START` says). Before it `kilo.logs stages` still works out stillness
and range from the readings but has none of his own to compare, and
`kilo.logs pictures` says the exposure was not recorded; from 19 on both name
one that is missing. `IMU_RAW` is once a
second there, or missing; the run card counts missing samples against the rate
the mind had asked for (`SET_STREAM`).

## The index

`index.json` says which build each data set is from. Every fetch refreshes
it; `python -m kilo.logs index` rebuilds it from the files (in `tools/`, or
with `PYTHONPATH=tools`). A test fails when the index does not list exactly
the files here.

- `boots`: one entry per boot number: its `files` (name: bytes), the
  `mind_build` and its `options` (every build option as NAME=VALUE, e.g.
  REAR_UP=1; older builds named only some, in words), the board's
  `calibration` (its 16 offsets in degrees as it reported them after it
  started) and `params` (how many were read, and those off the spec's
  default), each board build that started in it (`body`, two when the boot
  flashed the board) and the `protocol`, `started` (only when something
  dates it, with `started_from` saying how), `duration_s`, `battery_mv`
  first and last, `moves` (each move by name: how many times and how each
  ended, in the mind's words: DONE, STOPPED, FELL, REFUSED, ...),
  `partial_to_s` (a partial boot: how far it goes; else null),
  `fetched_by` (card or network, when known), `fetched_at` (the laptop's
  clock when the boot was first fetched: it started before then),
  `laptop_clock` (a network fetch during the boot: the laptop's clock beside
  the mind's uptime, which dates its start), `notes` and `observations`.
  The Pi has no clock, so `fetched_at` and `laptop_clock` are all that date
  a boot; like `notes` they survive a rebuild.
- `sets`: every other file, grouped by name, with the same fields as far as
  the file says.

Anything a file does not say is null. `notes` is free text and survives a
rebuild: a short line is enough; a fuller account is an observation.

## What each boot shows, and what is still to be measured

`learned.json` is made from the recordings, as the index is: per boot, a row
a line, what the learning stages read out of it (`[learning]` in
`protocol/streams.toml`): each play and how it ended, what it took from the
battery, each stretch of a walk, each source's lag. Never edit it: the
refresh writes it, and the model's learned numbers are made from it.

`plan.toml` is kept by hand: the measurements the model still lacks, what the
owner does for each, and what a recording must hold to answer it.
`python -m kilo.logs plan` prints it.

## Observations

What the owner saw in the room, and anything read off a photo or a video,
goes here as text. **Photos and videos never go into the repository**, and
neither do their file names. Write one file per thing seen:
`observations/bN-<short-name>.md`, N the boot, e.g.
`observations/b28-rear-up-falls-right.md`. It starts with three lines the
index and the run card read (the boot is the one the head says, not the name):

```
boot: 28
play: 312.4 s, rear_up
source: the owner's spoken report
```

- `play`: when in the boot it happened, in seconds on the mind's clock as
  `python -m kilo.logs boot` lists the moves, and the move; `whole boot`
  if it is not one play.
- `source`: the owner's spoken report, a video seen by a session, or a
  photo seen by a session; or his own measurement, with what and when.
- What was measured on the bench is of no boot: it has no `boot` line, and
  `play` says `none`.

Then, in plain words: what was seen. Then any numbers taken from it, each
with how it was measured and how sure it is (e.g. "nose up about 60 deg,
read off one video frame against the floor line, give or take 10"). Say
what bears on Kilo's behaviour (the floor's surface, a slope, an obstacle)
and nothing else about the room or the people in it. The run card
names the file and its `play` line beside what the recording has; it does
not judge the words.
