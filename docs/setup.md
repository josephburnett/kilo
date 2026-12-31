# Setup: build, test, write the card

Everything here runs on a Debian machine (or Debian in WSL). Nothing here
needs Kilo switched on.

## A fresh machine

```sh
sudo apt install git make build-essential g++ python3 python3-venv curl jq
git clone REPOSITORY_URL ~/kilo && cd ~/kilo
git submodule update --init kernel/circle kernel/libcamera
```

`kernel/circle` is Circle, the third-party library the Pi kernel is built
on. `kernel/libcamera` is the camera's driver, by the same author; it is
built against that same Circle, so leave the `circle` folder inside it
empty (no `--recursive`), and move the two together: it is pinned to the
commit made for our Circle. The camera needs nothing on the card: no line
in `config.txt` and no other firmware file.

The compiler for the Pi kernel is the Arm GNU Toolchain 15.2.Rel1, unpacked
in `~/opt`, where `kernel/Makefile` looks for it (`TOOLCHAIN=/path`
overrides):

```sh
mkdir -p ~/opt && cd ~/opt
curl -LO https://developer.arm.com/-/media/Files/downloads/gnu/15.2.rel1/binrel/arm-gnu-toolchain-15.2.rel1-x86_64-arm-none-eabi.tar.xz
tar xJf arm-gnu-toolchain-15.2.rel1-x86_64-arm-none-eabi.tar.xz
```

The compiler for the board is arduino-cli with the AVR core:

```sh
mkdir -p ~/.local/bin
curl -fsSL https://raw.githubusercontent.com/arduino/arduino-cli/master/install.sh | BINDIR=~/.local/bin sh -s 1.5.1
~/.local/bin/arduino-cli core update-index
~/.local/bin/arduino-cli core install arduino:avr@1.8.8
```

Python and the `kilo` command, in a venv inside the clone:

```sh
cd ~/kilo
python3 -m venv --system-site-packages .venv
.venv/bin/pip install -e mind pytest
export PATH="$HOME/kilo/.venv/bin:$HOME/.local/bin:$PATH"
```

## Build

```sh
make -C kernel                 # the Pi kernel: kernel/build/kernel7.img
body/tools/size_check.sh       # the board firmware, checked against its flash, RAM and stack limits
```

`make -C kernel` stops if `kernel/keys/authorized_keys` holds no key. Build
options are listed at the top of `kernel/Makefile`. After changing a header, build from clean
(`rm -rf kernel/build`): an incremental build has produced a kernel whose
objects disagreed about a header.

## Test

Run all of them before merging. `tools/check-all.sh` does, with the clean Pi build, and prints one PASS or FAIL
line for each. It takes no more jobs at once than the free memory holds. By hand:

```sh
protocol/test.sh               # spec, generated files, codecs
body/tools/host_tests.sh       # the board's core on the host, with sanitizers
body/tools/size_check.sh       # the board image's size, symbols and stack
kernel/host/test.sh            # the mind's unit tests and kilo-mind-host against the virtual body
(cd mind && ../.venv/bin/python -m pytest -q)   # the laptop tools, and the model against the recordings
```

`kernel/host/test.sh NAME...` runs only the sections named (patterns are allowed, as in `'laptop_*'`). In it the
mind and the virtual body run on one simulated clock, which the body keeps: nothing waits for real time, a busy
laptop changes nothing, and each scripted run is made twice and must give the same recording, byte for byte. Runs
with a laptop command in them keep to the wall clock while the command talks, so those are checked by what
they do. By hand, `kilo-mind-host --port` runs against the virtual body in real time.

`protocol/test.sh` and `kernel/host/test.sh` take `PYTHON=/path/to/python`
for an interpreter that has pytest and the `kilo` package's dependencies.

Kilo's model changes as he learns his body, so the tests are split by
which model they run on. A property of the code (the predictor finds a
pose that tips, a plan stays inside the servo limits) is tested on the
frozen model, `protocol/frozen_model.toml`: every kernel unit test is
built on it and the Python tests load it. What Kilo needs of his own body
(every key's move is made, no walk asks a joint faster than the board
allows, the guard stops him in time) is tested on the live model, in
`kernel/host/tests/test_requirements.cpp` only. How well today's model
predicts the recordings is not a test: `python -m kilo.logs errors`
reports it.

## The laptop's key

The mind serves the network only to laptops whose public key is built into
the kernel. Once per laptop:

```sh
kilo key init
kilo key show >> kernel/keys/authorized_keys
```

Commit the line, rebuild and install the kernel. The private key stays in
`~/.config/kilo/host_key`.

## Put a new build on the card, by hand

In a shell on the server, or on the laptop once it is set up ("A fresh
machine" above). It takes about five minutes.

1. Switch Kilo off, take the card out, put it in the computer's reader.
2. Run:

   ```sh
   cd ~/kilo
   git checkout main && git pull
   tools/card.sh move-recordings write-build    # on the server
   tools/card.sh write-build                    # on the laptop
   ```

3. Wait for the last two lines: **"WRITTEN: build ... is on the card."** and
   **"The card is unmounted: you can take it out."** If the first says NOT
   written, he still has the build he had: see below. Nothing is deleted
   from the card unless it is safely copied first.
4. Put the card in Kilo, lay him flat, switch him on. His eyes stay dark for
   some seconds, may go steady white while the board is programmed, then turn
   green. He lies limp until a key is pressed.

Both find the card by its name, build this checkout's two programs, write
them, read them back and unmount. `write-build` leaves his recordings on the
card. `move-recordings` copies them into `data/` and then deletes them from
the card: only on the server, because what shows the owner's home is kept
only on the computer that copies them. His map always stays on the card.
`tools/card.sh show` only looks, and `tools/card.sh` alone prints the
commands and does nothing.

What can go wrong:

| It says or does | Do this |
|---|---|
| `No card: is it in the reader?` | Take the card out and in again, wait five seconds, run it again. `lsblk -o NAME,LABEL` shows `BOOTFS` when the computer sees it. |
| `No Python at ...` or a compiler is missing | This computer is not set up: "A fresh machine", above. |
| `The card would not mount` | On the server: the card's name differs from the line in `/etc/fstab`. `lsblk -o NAME,LABEL` shows its name; put that after `LABEL=` in the line with `/mnt/kilo-card`. |
| `STILL MOUNTED` | Something has a file on it open: close it, then the command the line gives. |
| the build stops with an error | The card still has the build it had. `git status` shows whether files were changed; a clean `main` builds. |
| green eyes, but no key works and he is not on the network | He stopped at the start. Bring the card back, open it, move `kilomap/map.kmap` off it to somewhere outside the repository, eject the card, try him again, and keep the file: it shows the fault. |
| three purple flashes at a start | The battery is too low to program the board. Charge him and switch him on again. |

To go back to an older build: `git checkout COMMIT`, `tools/card.sh write-build`,
then `git checkout main`. No older program is kept on the card.

Afterwards, whenever there is time: `git add data && git commit` keeps the
recordings, and what they teach is worked out by (ten minutes and more)

```sh
PYTHONPATH=mind .venv/bin/python -m kilo.logs refresh
```

## The SD card

The Pi boots `kernel7.img` from a FAT card. The card also holds the board's
firmware (`body.bin`, `body.json`); at boot the mind reprograms the board if
it runs another build. Nothing on the card is a setting and nothing is kept
only there: a new card written from the repository is the same Kilo, and the
recordings in `kilorec/` wait there only until they are fetched into `data/`.

What a card holds, and where each comes from:

| On the card | From | Written by |
|---|---|---|
| `bootcode.bin`, `start_cd.elf`, `fixup_cd.dat`, `LICENCE.broadcom` | the Pi's firmware at the revision Circle pins (`kernel/circle/boot/Makefile`), downloaded by `make -C kernel boot` | `kilo card`, when downloaded here |
| `config.txt` | `kernel/boot/config.txt` | `kilo card` |
| `kernel7.img` | `make -C kernel` | `kilo card`, `kilo update` |
| `body.bin`, `body.json` | the board's build | `kilo card`, `kilo update` |
| `kilorec/bN.known` | `data/`: N is the highest boot it holds | `kilo card` |
| `body-result.txt` | the mind: what the boot flash check did | the mind at boot |
| `kilorec/` recordings | the mind | the mind, every second |

The boot count: each boot is numbered one above the highest boot file in
`kilorec/`, so `kilorec/bN.known` makes a fresh card go on from the boots
`data/` already holds, and a card that ran newer boots keeps its own count.
`kilo card` removes what older tools left (`kernel7.old`, `kernel7.bad`, the
body images an older mind kept, `kilorec/SAVE_ON`); `kilo card --status`
names any card file that differs from the source, and a boot count behind
`data/`, and the next write puts both right. A board image that fails to
flash is recorded in `body-result.txt` and not tried again; a card write
removes that file, so a bad image costs one try after each write, on a
fresh card too.

A new, empty FAT card is written as any other, once the Pi's firmware is
downloaded (`kilo card` refuses to leave a card the Pi could not boot):

```sh
make -C kernel boot               # download the Pi's boot firmware, once per checkout
kilo card /path/to/card           # every file above, read back
```

Every update after that, with the card mounted at `CARD`:

```sh
kilo card CARD [NAME=VALUE ...]   # build both programs, write them, read them back
kilo card CARD --status           # what differs from the source; what the mind left: the last flash result, the log's end
kilo card CARD --fetch            # copy every boot data/ does not have yet
```

The card's room. Kilo's recordings may take the whole partition but 64 MB,
at most 16 GB, the oldest going first. With the camera he records about
150 KB a second, so a 512 MB partition holds about three quarters of an hour
between two fetches; after that he leaves the pictures out and records the
rest. **The partition should be 32 GB, FAT32** (not exFAT, which neither
the Pi's firmware nor the mind reads): that holds more than a day of
pictures. `kilo card CARD --status` says how many minutes the card in the
reader holds. Fetch with the card in the reader and write it afterwards:
the write is what tells Kilo which boots are fetched, and a card fetched
only over the network fills up for him.

To enlarge the partition of a card in use, in Windows:

1. Fetch the card (`tools/card-via-windows.sh fetch`) and check that it
   names no boot it could not fetch: the next step erases everything.
2. Open Disk Management. In the lower half find the card by its size (it is
   the removable disk; the laptop's own disk is the one with C:). Right-click
   its partition and choose Delete Volume.
3. Right-click the empty space, New Simple Volume, size 32000 MB, the letter
   E, file system FAT32, a quick format.
4. Write the card as a new one: `make -C kernel boot`, then
   `tools/card-via-windows.sh write`.

Eject the card before pulling it out. In WSL the reader belongs to Windows:
`make mount` mounts drive `E:` at `/mnt/e` (`DRIVE=F` for another letter)
and `make unmount` releases it; `tools/card-via-windows.sh` does the same
jobs through PowerShell when the mount is not available.

## Over the network

With Kilo switched on and on the network, the same three jobs need no card
reader (`--host IP`, or Kilo found as `kilo.local` when it is left out):

```sh
kilo status --host IP [--lines N]          # both builds, the card's last flash result, the saved boots
kilo fetch --host IP                       # every boot data/ does not have yet, and the one he is in
kilo update --host IP [NAME=VALUE ...]     # build both programs, flash the board, install the kernel
```

`kilo fetch` writes the same files, byte for byte, that `kilo card --fetch`
writes for the same boot, so the checks below read them alike. A boot is
kept only as it was sent whole: if the link drops, run it again. The boot
Kilo is in is fetched as far as it goes; its file, the index and the refresh
say it is partial and up to when, and the next fetch replaces it.

Both write into the repository's `data/` folder and end with the refresh,
`python -m kilo.logs refresh`: everything the repository derives from
`data/` brought up to date in one step, so the tests pass on what was
fetched. It rebuilds the index, `data/index.json` (which build each boot
ran, what was played and how it ended) and what each boot shows,
`data/learned.json`, and writes what the model learns of it into
`protocol/learned.toml`: the battery table, the hardware's bounds, what he has
been shown to do, and what each number rests on. It reports each single
number that the walks now put elsewhere, and `--write` sets those too; and it
says which of the measurements still to take (`python -m kilo.logs plan`) a
fetch has answered. Run it again after adding an observation. Commit and push what they brought and changed, so the other
machine has it; `data/README.md` says what belongs there.

`kilo update` flashes the board first, through the mind, and keeps that
firmware on the card as `body.bin`/`body.json`, so the check at boot keeps
the board on it; then it writes the kernel to the card and the mind reboots
into it. It checks afterwards that both builds are the ones sent and what
the check at boot wrote. Before either step Kilo is laid down, as key A7
lays him down, and waited for: the mind leaves the board alone for some
seconds then, and he must not be on his feet. He stays lying afterwards
until a key or the laptop moves him. If he cannot be laid down (he has
fallen, A7 stopped him on his way down), the command says why and sends nothing;
`--as-he-is` sends without laying him down, up or not (`kilo flash` has the
same). If his board is not heard, nobody can say whether he lies. The command says so
and goes on when the board was never heard since the Pi started, or he lay when it fell
silent, for a board whose firmware does not work is mended this way. If he was up
when it fell silent it sends nothing: look at him, and if he lies, use `--as-he-is`. `--force` is another thing: a kernel without the marker or this
laptop's key. The mind itself refuses both steps while he does not lie,
while the battery is low or while he is moving. A mind of an older build
cannot be asked to lay him down: `kilo maintenance on` first, until he is
limp. No previous kernel is kept: if Kilo does not come
back after an update, take his card out, put it in the reader and write a
build that works with `kilo card`. No previous board firmware is kept
either: if a new one misbehaves, build the commit that worked and update
again. The network route keeps the card, and with it its boot count;
`kilo update` and `kilo status` warn if that count is behind `data/`, which
the next card write puts right.

## The Pi and the board

The Pi 2 B sits on the NyBoard's Pi socket. The socket carries the serial
line (GPIO14/15, 250000 baud) and the board's reset line (GPIO4), which the
mind uses to reprogram the board. Nothing is installed on the Pi: it runs
what is on the card.

Everything the board knows about this Kilo is compiled into it from
`protocol/model.toml`: each servo's zero (`[model.servo]`), the gyro chip's
offsets (`[board_imu]`) and the board's parameters (`[[params]]`: its watchdog
times, battery trips, slew limit, leg geometry). Nothing changes them over
the network. To recalibrate a joint or change a parameter, change the number
there, build, and update Kilo. `kilo cal show` and `kilo param` read back
what the board on him was built with.

## Checking a run

After Kilo has run on the floor, fetch the recordings. The fetch ends with
each new boot's run card: what mattered in it, on one screen. Read all of
it before saying what happened. The card again, and then the whole boot
against the model:

```sh
cd mind && ../.venv/bin/python -m kilo.logs card ../data/rec-card-bNN.krec
cd mind && ../.venv/bin/python -m kilo.logs boot ../data/rec-card-bNN.krec
```
