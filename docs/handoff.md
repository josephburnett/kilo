# Handoff: the laptop session to the server session

The laptop that held one of the two sessions is being wiped. All development moves to the server. This
file is what the laptop session knew that the repository did not otherwise say. When everything in it is
done or on the worklist, delete it.

## Where things stand

- `main` at the commit that adds this file holds the whole rebuild into the streams, stages and loops
  form, with every suite passing at `66657db4` (the commit after it changes only docs and the card tool).
- A fresh reviewer judged `main` at `66657db4` DONE and fit to go onto Kilo, board firmware and Pi
  together. Nothing since build `656aa704` has run on Kilo.
- Kilo still runs build `656aa704` on both the Pi and the board. His card was last in the laptop's reader,
  untouched: no build was written to it and no recording was removed from it.
- The owner said yes to updating Kilo, for the laptop session, on that occasion. The server asks again.

## The next steps, in order

1. Fetch. The card holds boot 45 (hours long, about 1.9 GB with its pictures) and boot 46, which `data/`
   lacks; `data/` has only the first 120 s of boot 45, marked partial. Over the network the old build
   sends about 0.7 MB a second and stops saving while a laptop reads (the new build does neither), so
   give the fetch no time limit and expect most of an hour. The pictures in a boot do not go into the
   repository: check what the fetch writes into `data/` before committing.
2. Update Kilo with `kilo update`, after the owner's yes. The body protocol goes from 3.6 to 3.7, so the
   board and the Pi change together. The first start flashes the board with dark eyes. If that flash is
   refused or fails he lies limp and dark, and `kilo status` and the card's `body-result.txt` say why. A
   charged pack keeps the flash from being refused.
3. Read the first start: the board's calibration line and "0 off the spec's default" in the log, HELLO
   3.7, both builds the same, and his standing pitch and roll against boot 44.
4. The first floor run, with the owner. Tell him before it:
   - leave the random mode (A5) off at first: in it he tries moves for the first time by himself;
   - the first rear-up (A1) and "hi" (A3) on something soft: on the body he has now the rear-up fell in
     one of three and "hi" has played once;
   - switched on lying on his side he now stays there until a key or the laptop moves him.
5. After the run, read the run card whole, then check what the reviewer asked for:
   - the recorded path and stops of a rear-up and a "hi" against the laptop's rebuild of them;
   - each stage's recorded time against its budget (the self-motion stage's budget has never been
     measured on Kilo);
   - the flash's sync line;
   - one `kilo maintenance on` from standing, read in the recording;
   - one LEFT_LYING refusal when he was switched on lying on his side, and B1 getting him up;
   - the items of worklist 164 and 131.

## The reviewer's last list, not yet done

- The build option that starts the random mode with no person involved leaves him "left lying" for good,
  so a fall gets no get-up of his own (`kernel/mind/mind.cpp`, where `KILO_BEHAVIOUR` is read). The
  default build is not affected. Decide and build it, or put it on the worklist.
- The "flasher is busy" case of an undriven board has no test (`kernel/mind/flash/cardflash.cpp`).
- No worklist item yet says that the right hind shoulder's zero in boots 6 to 31 is not settled by any
  recording (`protocol/model.toml`, `[[old_zeros]]`).
- A stale comment in `kernel/mind/behaviour/alive.cpp` still mentions the "as recorded" check.
- `kilo update` has its own shorter protocol-mismatch message beside the plain wording in `kilo status`.

## Work that was planned and never briefed

- Move the learning out of Python into the mind's library: `logs/learn.py`, `measure/score.py`,
  `calib.py`, `walks.py`, `wall.py`.
- Convert `kernel/host/test.sh` and the remaining host tests off log wording.
- Redesign the push-up (the owner asked for a redesign and will watch it once).
- A charger detection loop: he should know he is on the charger and refuse to move, with no false
  positives. Maintenance mode covers the need by hand until then.
- Record stillness and range (worklist 143); the remaining readers of generated macros (worklist 101);
  the gyro at 50 a second; the camera's exposure and gain in the recording.
- The model still has the old 58 g battery. The seller lists 106 g for the new one; it is not written
  into the model until the owner weighs him. A new weight must apply only to plays of the new body.
- Open decisions for the owner, on the worklist: how lively he is at each battery level (175), dark eyes
  on an undriven board (176), the random mode probing by itself (177), and what to do with high five,
  handstand, push-up, boxing and angry, which probing cannot reach.

## What lived only on the laptop

- The pictures and videos from Kilo's camera and the owner's phone. They never go into the repository.
  What they showed is in `data/observations/`.
- The reviewers' seven reports and the builders' briefs. Their standing content is now `docs/agents.md`;
  their open findings are above and on the worklist.
- The status panel the owner watched during the rebuild, and its data file. The server session rebuilds
  one if he asks.
- The laptop's host key for Kilo. The server has its own copy.
- The card route (`tools/card-via-windows.sh`) worked only on the laptop. It now stages on disk: staging a
  boot with pictures in a memory-backed `/tmp` took the machine down twice.
- One unmerged branch, `model-give`, is pushed for reference; it predates the rebuild and nothing waits
  on it.
