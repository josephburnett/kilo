# Kilo

Kilo is a robot cat: a Petoi Nybble with a Raspberry Pi 2 B mounted on its
NyBoard. This repository is his software.

| Directory | What it is |
|---|---|
| `body/` | Firmware for the NyBoard's ATmega328P. A 50 Hz loop that reaches the poses it is sent, balances, and keeps him safe when the Pi is silent. |
| `kernel/` | A bare-metal kernel for the Pi, built on Circle. It plans every move on a model of the body, streams it to the board and watches it; it handles the IR remote, the distance guard, the behaviour and the flight recorder. `kernel/mind/` is the portable core, `kernel/src/` the Pi glue, `kernel/host/` the Linux build and its tests. |
| `protocol/` | The spec: the messages between board and Pi (`wire.toml`), the one model of Kilo (`model.toml`, and `learned.toml` from his recordings) and the table of streams (`streams.toml`). Every build makes its C and Python bindings from it. |
| `tools/` | What runs on a computer, not on Kilo: the `kilo` command, the simulator and the log analysis (`tools/kilo/`, Python; what the mind works out they ask the mind's own code, loaded as a library), their tests, the SD card script, the run of every suite, and a Claude Code status mod. |
| `legacy/` | Files from Petoi's original OpenCat firmware that the build and tests still read. |

## Documents

- `docs/how-it-works.md`: the layers, the model, how a move is planned,
  checked, streamed and watched, who may ask for one, and the rules that
  constrain changes.
- `docs/keys-and-signals.md`: what each remote key does and what the eyes
  show.
- `protocol/README.md`: the protocol and how to change the spec.
- `docs/setup.md`: set up a machine, build, test, write the SD card.
- `docs/known-gaps-worklist.md`: what is known to be wrong or unmeasured, as a list of work to do.

`kilo --help` lists the laptop's commands.

Kilo began as a fork of Petoi's [OpenCat](https://github.com/PetoiCamp/OpenCat).
Licence: MIT. The Pi kernel links Circle, which is GPLv3, and its author's
libcamera, which is GPL-2.0.
