# Kilo protocol

The spec is the single definition of the messages, the records, the model of
Kilo and the streams. It is one spec in five files, split by what a change
means and who makes it:

| File | What it holds | Who changes it |
|---|---|---|
| `wire.toml` | what goes over a wire or onto the card: the body link, the laptop channel, the flight recorder's records, their enums and flags | by hand; a change is a change of protocol |
| `model.toml` | the model of Kilo kept by hand: the live params, postures, joints, balance, the loops' numbers, the battery's marks, his body, the camera's motion | by hand |
| `learned.toml` | the part of the model his recordings teach: the battery's table and bounds, the servos' response, the corrections, how he travels | `python -m kilo.logs refresh`, `kilo model fit --apply`; by hand from what a command reports |
| `streams.toml` | every stream and stage | by hand, with the code that makes or reads it |
| `standing.toml` | where each number is from: measured, learned, given, derived, his style, or chosen and by what it would be measured | by hand, with the number; `python -m kilo.numbers` prints the numbers by it |

`py/kilo_spec.py` loads them as one, and is the only thing that reads them.
Two files may each have part of a table (`[model.travel]`); no key is in two:
loading refuses it.

`gen.py` makes everything the code reads of the spec. Nothing it makes is
committed. The kernel's Makefiles (through `gen.mk`), the board's build
scripts, `kilo flash`, `kilo card` and `kilo update`, the tests and every
import of `kilo.protocol` run it first; it writes only what changed, so it
costs a moment when nothing did. `body/src/proto` and `kernel/mind/proto` are
links to `c/`, and `kilo.protocol` has `py/` on its path. An Arduino build
started by hand needs `python3 protocol/gen.py` before it.

```
gen.py                 the generator (standard library only, Python 3.11+)
gen.mk                 the same for a Makefile to include
vector_cases.py        the test-vector cases gen.py turns into vectors/*.json
frozen_model.toml      the body the tests of the code's properties run on; frozen.py loads it for Python
c/                     COBS, CRC-16, frame encode/decode, a byte-at-a-time receiver
c/kilo_protocol.h      made: ids, enums, packed payload structs, constants, length rules
c/kilo_model.h         made: every number of the model as a field of one struct, Numbers
c/kilo_names.h         made: the name of every message and enum value (the mind only; the body has no flash for it)
c/kilo_streams.h       made: the stages the mind runs, their calls and budgets
c/kilo_records.h       made: every record and frame a recording holds, as data for its reader (kernel/mind/record/reader.h)
py/                    the spec's loader and the Python codec
py/kilo_protocol.py    made: dataclasses with pack()/unpack(), enums, constants
py/kilo_streams.py     made: the table of streams
vectors/               made: frames of every type, corrupt frames, streams; COBS vectors; host channel frames
tests/, test.sh        the tests, and what runs them
```

## The body link

A UART at 250000 baud, 8N1, exact on both chips.

```
decoded: type u8 | seq u8 | payload (0..60) | crc16 u16 LE
wire:    COBS(decoded) | 0x00
CRC-16/CCITT-FALSE over type..payload
```

COBS keeps 0x00 out of the frame, so every 0x00 is a certain resync point
and a lost byte damages one frame. All multi-byte fields are little-endian.
The payload length must match the type exactly.

Message kinds:

- **Goal** (Pi to body). Never acked, idempotent, re-sent by the mind at
  5 Hz. A rejected goal is reported as `EVENT GOAL_REFUSED` with
  `arg = type << 8 | reason`, at most once per type per second. Motion goals
  begin with the epoch byte; the body refuses a goal from an older epoch
  (STALE).
- **Query** (a command with `query = true`). Answered by the message whose
  `reply_to` names it, and acked only on failure. Never de-duplicated; the
  mind retries with a fresh `seq`.
- **Other commands.** Exactly one `ACK`. The body remembers the last
  executed command's `(seq, type, status)` for `dedup_window_ms` and re-acks
  a repeat without executing it; the mind retries with the same `seq`.
- **Stream.** Never acked or retried. Body to Pi: `TELEMETRY`, `JOINTS`,
  `IMU_RAW`, `BATTERY_RAW`, `BOARD_TIMES`, dropped lowest priority first when the line is full. Pi
  to body: `POSE`.
- **Event** (body to Pi). Never dropped.

`POSE` is the one way the mind moves the joints. Its `doc` in the spec is
the full contract: the queue, the timing, the limits, the refusals, what
happens when the stream runs out, and how balance uses the predicted
attitude.

The mind refuses to drive a body that is not built from its own spec: whose protocol (`proto_major` or
`proto_minor`) differs, or whose `HELLO.board_spec` does. That is a digest `gen.py` makes of all the
board's program takes from the spec (`board_part`), and of nothing else: the messages with their kinds, the
link's numbers it goes by, and the tables and limits of the model.
So a change to a posture, a joint's limit or a servo's zero needs the board flashed, whether or not
anybody moved the protocol's number for it.

## The host channel

`[host]` and `[[host_messages]]` define a separate protocol: the laptop's
`kilo --host` to the mind over TCP port 5300. The frame is
`len u16 LE | type | seq | payload | crc16`, with its own id space and
version. Frames travel only inside Noise records, after a clear hello and a
`Noise_KN_25519_ChaChaPoly_BLAKE2b` handshake that admits only laptops whose
public key is built into the kernel. Code: `kernel/mind/net/`,
`tools/kilo/hostlink.py`, `tools/kilo/hostsecure.py`.

## Params and the model

`[[params]]` are the body's parameters: a stable dense `id`, `default`,
`min`, `max`, `unit`, `doc`, and `model = true` for those whose default the
mind's model and planner use. They are compiled in (`PARAM(NAME)`): to change
one, change its default, build and flash. A default outside `min..max` does
not build. The laptop reads what the board was built with through the mind
(`kilo param`, the host channel's `PARAM_GET`).

`[model]` and the `LEG_*` params are the body model that every move is
planned on. `[model.about]` gives each number's meaning and where it came
from. `kilo model fit RUN.krec --apply` writes what a self-measurement finds into
`learned.toml`.

`[loops.*]` holds the numbers the mind's motion loops act by, a table per
loop: gains, limits, waits and counts. The mind reads them, and every other
number, as fields of the structure in `kilo_model.h`, which it is given, so
that the laptop can run it with others; Python has them as
`LOOP_<LOOP>_<NAME>`. Macros are made only of what the board reads and of the
thresholds of the laptop's readers of recordings. The ones no run of the same
code can be given (they size memory, or are the board's own) are listed with
why in `standing.toml` `[built_in]`; `--set` refuses them with that reason.

`typed.toml` lists the literals that may stay in the code, file by file, with
what they are. `python -m kilo.typed` holds the code to it.

`kilo_model.h` has every number of `model.toml` and `learned.toml` again as a
field of one struct, `Numbers`, with the spec's values as defaults. A
new number of `[loops.*]` is in it with no change to the generator; a new key
of `[model]` is named in `gen.py` (`MODEL_KEYS`, `MODEL_TABLES`), which holds
the frozen model to the same keys.

## Changing the spec

1. Edit the file it belongs in; a message is in `wire.toml`. Pi-to-body ids are 0x01-0x7F, body-to-Pi 0x80-0xFF.
   Give each field its type, unit, scale and range. A goal that carries the
   epoch sets `epoch = true` and starts with `epoch u8`. A variable tail
   must be the last field. The payload is at most 60 bytes.
2. Add a case for a new message in `vector_cases.py`; the generator insists
   that every type has a vector.
3. Bump `proto_minor` for an addition, and `proto_major` for a change after which the mind could no longer read the
   board's HELLO. A posture the board holds that changes moves `proto_minor` too: a recording is read with the
   posture its board had by that number (`[[old_postures]]`).
4. Run `protocol/test.sh`, `body/tools/host_tests.sh`, `kernel/host/test.sh`
   and the pytest in `tools/`. Changing a shared default changes the board's
   image, so the board must be flashed.

`protocol/test.sh` builds and runs the C tests with sanitizers and a fuzz of the receiver
(`FUZZ=10000` for a shorter run), runs the Python tests including a
C-to-Python round trip, and compiles the C for the ATmega328P if the Arduino
avr-gcc is installed. It needs pytest: `PYTHON=/path/to/python
protocol/test.sh`.
