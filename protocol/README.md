# Kilo protocol

`spec.toml` is the single definition of three things:

- the messages between the board (the body) and the Pi (the mind);
- the messages between the mind and the laptop (the host channel);
- the model of Kilo's body and the defaults and limits both sides share.

Everything in `gen/` and `vectors/` is generated from it and committed.
`body/src/proto`, `kernel/mind/proto` and `mind/kilo/protocol` hold copies.
Never edit a generated file or a copy.

```
spec.toml              messages, enums, flags, link constants, live params, shared defaults, the body model
gen.py                 the generator (standard library only, Python 3.11+)
vendor.py              copies gen/ and the codecs into body/, kernel/mind/ and mind/
vector_cases.py        the test-vector cases gen.py turns into vectors/*.json
gen/kilo_protocol.h    C: ids, enums, packed payload structs, constants, length rules
gen/kilo_names.h       C: the name of every message and enum value (the mind only; the body has no flash for it)
gen/kilo_protocol.py   Python: dataclasses with pack()/unpack(), enums, constants
c/                     COBS, CRC-16, frame encode/decode, a byte-at-a-time receiver, and their tests
py/                    the Python codec and its tests
vectors/               frames of every type, corrupt frames, streams; COBS vectors; host channel frames
test.sh                runs everything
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
  `IMU_RAW`, `BATTERY_RAW`, `LOG`, dropped lowest priority first when the line is full. Pi
  to body: `POSE`.
- **Event** (body to Pi). Never dropped.

`POSE` is the one way the mind moves the joints. Its `doc` in the spec is
the full contract: the queue, the timing, the limits, the refusals, what
happens when the stream runs out, and how balance uses the predicted
attitude.

The mind refuses to drive a body whose `proto_major` differs from its own.

## The host channel

`[host]` and `[[host_messages]]` define a separate protocol: the laptop's
`kilo --host` to the mind over TCP port 5300. The frame is
`len u16 LE | type | seq | payload | crc16`, with its own id space and
version. Frames travel only inside Noise records, after a clear hello and a
`Noise_KN_25519_ChaChaPoly_BLAKE2b` handshake that admits only laptops whose
public key is built into the kernel. Code: `kernel/mind/net/`,
`mind/kilo/hostlink.py`, `mind/kilo/hostsecure.py`.

## Params and the model

`[[params]]` are the body's live parameters: a stable dense `id`, `default`,
`min`, `max`, `unit`, `doc`, and `model = true` for those whose default the
mind's model and planner use. The body keeps the table in flash, and
`PARAM(NAME)` reads the live value. `min..max` is the one range rule: the
body refuses a `PARAM_SET` outside it. The laptop reads and sets them through
the mind (`kilo param`, the host channel's `PARAM_GET` and `PARAM_SET`).

`[model]` and the `LEG_*` params are the body model that every move is
planned on. `[model.about]` gives each number's meaning and where it came
from. `kilo model apply FILE.fit.json` writes a self-measurement's
corrections into `[model.correction]` and regenerates.

`[loops.*]` holds the numbers the mind's motion loops act by, a table per
loop: gains, limits, waits and counts. They become `KILO_LOOP_<LOOP>_<NAME>`
in C and `LOOP_<LOOP>_<NAME>` in Python, and each is read in one place.

## Changing the spec

1. Edit `spec.toml`. Pi-to-body ids are 0x01-0x7F, body-to-Pi 0x80-0xFF.
   Give each field its type, unit, scale and range. A goal that carries the
   epoch sets `epoch = true` and starts with `epoch u8`. A variable tail
   must be the last field. The payload is at most 60 bytes.
2. Add a case for a new message in `vector_cases.py`; the generator insists
   that every type has a vector.
3. Run `python3 protocol/gen.py` and `python3 protocol/vendor.py`. Both take
   `--check`, which fails if a committed file is stale.
4. Bump `proto_minor` for an addition and `proto_major` for a layout change.
5. Run `protocol/test.sh`, `body/tools/host_tests.sh`, `kernel/host/test.sh`
   and the pytest in `mind/`. Changing a shared default changes the board's
   image, so the board must be flashed.

`protocol/test.sh` checks that the generated files and copies are current,
builds and runs the C tests with sanitizers and a fuzz of the receiver
(`FUZZ=10000` for a shorter run), runs the Python tests including a
C-to-Python round trip, and compiles the C for the ATmega328P if the Arduino
avr-gcc is installed. It needs pytest: `PYTHON=/path/to/python
protocol/test.sh`.
