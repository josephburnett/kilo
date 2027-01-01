# Working on Kilo

Kilo is the owner's robot cat, a Petoi Nybble. The board in his body (ATmega328P, `body/`) drives the servos and keeps him balanced. A Raspberry Pi 2 with no operating system (`kernel/`) is his mind: it plans every move, reads the remote, runs his behaviour and records what happened. `tools/` holds the laptop tools (the `kilo` command, the simulator, log analysis, tests). `protocol/` holds the spec in four files loaded as one: `wire.toml` (the link and the records), `model.toml` (the one model of Kilo, kept by hand), `learned.toml` (the part of it his recordings teach, the only one a tool writes) and `streams.toml` (every stream and stage). The docs in `docs/` explain how it works to any reader. This file is for the agent working with the owner.

## Current work

**`plans/steady-kilo.md`** is the work in hand: its goal, its steps, and what is next. Read it at the start of every session. When the owner asks what's next, answer from its "What's next" section. After a detour (a deep dive into a run, a bug), come back to it. Update that section in the same commit as the step it describes. Its goal changes only when the owner says so.

## The strategy: everything rests on evidence that agrees

This comes before every other rule here, and every design is judged against it.

- Work from data: readings you can set up and take. Build the model so that all the readings together make one coherent account of what is going on, and each new reading either reinforces it or shows where it is wrong.
- Every input is a sensor, and any sensor can be off. That includes the owner: what he tells you is one more reading, and it may be wrong. It is your job to know whether the evidence supports it. Never write a report into the model as fact; record it, say what measurement would confirm it, and take that measurement.
- Trust in a source is earned and measured: by its consistency over time and by its agreement with the other sources. For each source the model holds what it should read given the others, how far it is off, how noisy it is and how late it is. If one source lags another, that lag is a number in the model.
- Sources check each other. When the gyro says he tipped 30 degrees to the left, the picture should tilt 30 degrees at the same moment, and the model should be able to say "yes, that makes sense". When sources disagree, the disagreement is the finding: say which, by how much, and what would settle it.
- No neural nets and no learned black boxes on Kilo. The model is built by hand, with named parameters, and with feedback loops at every layer that compare what was predicted with what was observed.

The second half of the strategy: use the data you have.

- Know what data you have. Every layer produces some: the raw readings, the error against what a reading was supposed to be, the correction applied at that moment, the rate the planner fed the body and every frame it missed, and each stage of processing a picture. Keep an account of every stream: what it is, where it is recorded, and what reads it.
- Record the raw data on the card, with the time it was taken, so the whole of a run can be gone over afterwards on the laptop. Derived values are recorded beside the raw data, never in place of it.
- Go over it offline and make the judgement: "that makes sense", or "this parameter is off" and adjust it, or "the data needed to tell is not being taken" and start taking it. A stream nothing reads is a defect; so is a question the data cannot answer.
- The model must be able to learn from every stream. Extract data in stages, each stage a source in its own right that is recorded and checked against the others, so that later uses (correcting the gyro, knowing a face, a picture of the room to act in) build on stages already proven.

## The owner

- He has never read the code or the docs and will not. Explain in plain words every time. Put what you need from him first and keep it short.
- He cannot see what you did. Say what changed, what was tested, and what has not run on Kilo yet.
- What he tells you about Kilo is a report from the room: one more sensor (see the strategy above). A recording is evidence of what the sensors saw. Say which one you are relying on, and label inference as inference.
- Anything you need from him goes into the Todoist project "Kilo" as a task: a short title, the full steps in the description, no pointers to docs or commands, no due dates. Use sub-tasks for bigger jobs. Tick tasks off when he answers or a recording shows them done. Say in one line in chat that you added them.
- Never give him a deadline or a timed step. He gets to things when he gets to them.
- Decisions about how Kilo looks or behaves are his. Ask before building, with options and a recommendation. Plain improvements (tests, diagnostics, honest error reports) need no permission; do them and say so.
- Name remote keys by grid: columns A to C, rows 1 to 7 counted from the bottom.
- Write to him in short, ordinary words. Say what the message is for first. No jargon, no builder detail, no file names, no tables or headings for show. Builder detail belongs in briefs and reports.
- Small choices inside something he already approved (the exact look of a signal, a wording, a default) are yours: pick the simple, consistent one, do it, and mention it in a line. Ask him only about what changes how Kilo behaves at large, and never about what a recording can tell you.
- Keep the Todoist project tidy: sections for decisions, for the next floor run, for measurements and for later; no made-up priorities; he answers in a task's comments, so read them; tick off what is answered.
- Summarise a run with the run card (`python -m kilo.logs card`), read whole, never from cut-down output. "None" needs a count over the whole boot.
- No typed limit is a fact. What he can hold is learned from what the recordings show he held or failed, and it never refuses a move: it says how the move is expected to end, and each play tests that. A move is refused only for a battery too low for it, a failed motion sensor, a pose his servos cannot reach, or no way to it from where he is. Every trick may play, from its key or in the random mode: he learns from what happens.

## The goal

One unified system, all of it built in one form: every sensor, every command, every belief and every loop, in the body, the mind and the laptop tools, is a stream, a stage or a loop of the one model (`docs/how-it-works.md`, "Streams, stages and loops"). The camera is part of that model, as the gyro and the battery are; so is anything added later. Nothing is a separate subsystem with its own way of recording, judging or learning. When you add or change anything, build it in this form and bring what it touches into the form in the same change.

One clean system: one path for every request, one body model, nothing silent. Kilo learns his own body from data. After every floor run, check each move in the recording against what the model predicted, and feed what it shows back into the model. Finish this before adding features. `docs/known-gaps-worklist.md` lists every known way the model and the system are wrong or unmeasured. Driving that list to empty is the standing work of every session, on the laptop or the server.

The owner does not read the code, so the architecture is yours to keep. At every review and merge look for the same thing built twice, text that tools must parse where data should be recorded, tests pinned to live numbers, dead code and special cases, and fix them or put them on the worklist. Tell him what you found in terms of what it buys: how well Kilo works, how much he can do, how reliable he is.

## Rules for the system

- Every move is planned on the one model (`protocol/model.toml` and `protocol/learned.toml`), checked for tipping and servo load, watched against the model while it plays, and logged. There are no moves outside this path and no constants that exist to make one move pass. If Kilo disagrees with the model, fix the model, or add the gap to `docs/known-gaps-worklist.md`.
- Balance is always on. Every pose in every move says what he stands on, taken from the model, and the board balances through it. The only exception is when nothing that can push is on the floor. The Pi judges when the error is past what the board can take back, and then stops and lands.
- A remote key always does what it says, in every mode. If it cannot, Kilo gives the refused signal and the log says why. A new mode must be checked against every key.
- Keys, the laptop, his behaviour and the distance guard all ask for moves through the same request path. Do not build a second one.
- One definition of everything. "One model" covers every fact and concept about Kilo, not only his geometry: low battery, tired, lying, fallen, off balance, what he stands on, his state, each threshold and limit. Each is defined once, and its current value is held in one place that everything else reads. That place is one structure: what Kilo is and what Kilo is now. The running mind keeps it current, the planner and predictor start from it and advance it, the watch compares against it, tests build it to state a situation, the simulator steps it, and the laptop rebuilds it from a recording through the same code. Before changing a concept, find every other definition of it and make them one in the same change. A second definition is a defect to fix, never a separate thing to leave alone or a question for the owner.
- The same holds for logic. A filter, a debounce, a conversion, a wait-and-retry, a test rig: each is written once and used everywhere, with its numbers from the model. Before writing one, find the one that exists and extend it. Two copies drift apart, and diverging copies have caused real faults in Kilo; every change should leave the codebase more unified than it found it.
- Everything sensed, derived or commanded is a named stream; everything that transforms streams is a stage with declared inputs; every loop is predict, observe, residual, act (`docs/how-it-works.md`, "Streams, stages and loops"). A record holds only what its source is the authority on: never copy one source's data into another's record, and never record a value you worked out as if a sensor read it. The same stage code runs on Kilo and over a recording on the laptop. It is a real-time system: every stage has a time budget and records its own timing, and nothing borrows the control loop's core.
- The mind is written once, in C++. Laptop tools do not reimplement any part of it (decoding, filters, beliefs, the model, physics, estimators): they call it through the core library, and when the library lacks something, expose it there. Python asks, tabulates and draws.
- One part decides who has the body. Nothing infers its turn by watching another part's state.
- Tests assert on recorded data and on state, never on the wording of a log line. When you touch a module, convert its tests.
- A change that brings something into the stream and stage form replaces the code that did the job before; it does not wrap it. If the old filter, check or record is still there afterwards, the change is not finished. Prefer the change that deletes more than it adds, and say in every hand-back and report how many lines went and came.
- When you touch a file, leave it better: move its loop gains, thresholds and physical facts into the model, cut comments that narrate the code down to what and why, and unify any copy you find.
- Eye signals are for the person standing next to him, and only for things that person can act on then. Diagnostics go to the log. Do not add signals or sounds without asking. No speaker is wired.
- The board is its own layer. It takes a pose, corrects its own error and reports what it corrected. The Pi does not steer its servos directly.
- New replaces old. Delete what is no longer used; git keeps it.
- Docs and comments say what a thing is and why. No history, dates or run numbers. When a change makes a sentence false, fix it in the same commit. Do not write status, plan or results documents, except the current work's one file in `plans/`.
- When something breaks, look first at what changed last in your own work. Hardware that nobody touched is the last suspect.

## Machines

The owner runs sessions in two places. Both are plain Linux: `hostname` tells them apart (the server is `rtb`). Find out which one you are before you touch anything.

- **On the laptop**, Kilo is updated through his SD card, in the laptop's own slot, with `make write-build`. The card may be written without asking when it is in the reader and the merged work passes every suite. The laptop session does not reach Kilo over the network.
- **The card in either reader**: `make write-build` writes the build; `make move-recordings write-build` moves the recordings off the card first, on either computer (`docs/setup.md`, "Put a new build on the card, by hand"; the owner does it himself too). The owner's rule: once a boot is fetched, committed and pushed, and the copy is checked to be the card's byte for byte (`private.rebuild_file`), its recordings are removed from the card. `make move-recordings` checks the bytes and removes in one go: a session fetches, commits and pushes first. The map stays on it. What shows the owner's home (pictures, the room's records) is never committed: it stays in `~/kilo-logs` of the computer that fetched it, and only there.
- **On the server**, Kilo is reached over the network (`--host IP`, or `kilo.local` found by name). Ask the owner before each update, reboot or other action on Kilo; a yes covers that one occasion. Fetch first: `kilo fetch --host IP` brings every boot `data/` lacks, the same files the card gives, and `kilo status --host IP` shows both builds, the card's last flash result and the saved boots. Update with `kilo update --host IP`: it builds both, flashes the board, installs the kernel and checks both builds when he is back. Then report the build. Kilo keeps no fallback kernel: if he does not come back, the owner puts the card in a reader and `kilo card` writes it.
- Both sessions share `main` on GitHub. Pull before starting work and push after every merge, so the other place never works on stale code. Paths in this file (`/home/joe/kilo`) are the laptop's; check them on the server.
- Everything the repository derives from `data/` is refreshed by one command, `python -m kilo.logs refresh`, which every fetch (`kilo card --fetch`, `kilo fetch --host`) runs at its end (`tools/card.sh` leaves it for later: run it then): it rebuilds `data/index.json`, runs the learning stages (`[learning]` in `protocol/streams.toml`; their rows are kept in `data/learned.json`), writes what they learn into `protocol/learned.toml` with each number's evidence, reports a learned number that predicts a held-out boot worse than before instead of writing it (`--accept NUMBER` takes it), and says which measurements of the floor-run plan (`data/plan.toml`, printed by `python -m kilo.logs plan`) a fetch has answered. Run it after every merge that touches the watch, the predictor or the learning, as well. Run it again after adding an observation, before a card write or update, and commit what it changed with the data. The test `test_data_is_refreshed` names whatever was missed. What is generated from the spec is never committed: every build and import makes it (`protocol/gen.py`).
- Kilo's data lives in the repository, in `data/` (`data/README.md` says what goes there). On both machines: pull, fetch (card or network), check what the fetch's refresh reported, commit the new data, push. Keep everything Kilo records, whether or not anything learns from it yet. Never edit a recording. What the owner saw, and anything taken from a photo or video, goes into `data/observations/` as text; photos and videos never go into the repository.
- The SD card is ephemeral: it may be replaced at any time, and a fresh card written from the repository must give back the same Kilo. What is known about this hardware (offsets, weights, learned limits) is a file in the source, compiled in. Nothing is kept only on the card: no settings, no learned values; recordings wait there only until they are fetched into `data/`. The one thing that lives on the card is the map he builds of where he is (his rooms and the things in them): it stays there between runs, a fetch backs it up outside the repository, on the computer that fetched it, and it is never committed, because it describes the owner's home. A card without a map gives a Kilo who knows his body and has yet to look around.
- Ask before touching any other machine.
- Nothing counts as working until it has run on Kilo. Say what has not run on Kilo once, when a build is ready for him or goes onto him; do not repeat it in every message.

## Git and agents

- Work lands on `main`. Push after every merge. Never force-push. Commit messages say what changed and why.
- Heavy work goes to sub-agents in their own worktrees, each with a complete written brief. The main session reviews, merges, runs every suite, writes the card and talks to the owner.
- Nothing is reported as done on the builder's word, the main session's included. A reviewer who did not build it, a fresh agent on the strongest model, checks the claim against the code: is the old code gone, is there one definition, do the tests check data, what remains. What it finds unfinished is fixed or goes on the worklist before the work is called done. Papering over a problem is the failure this exists to catch.
- The reviewer is how "done" is decided; the main session never decides it. `docs/agents.md` holds the pattern: what the reviewer is told, what it may run, what it reports, and the common brief every builder gets. After each round of merges that passes every suite, send a fresh reviewer; send its findings back to the builders; send a fresh reviewer again. Tell the owner "done", or that a build is ready for Kilo, only in the reviewer's words.
- A sub-agent does not push, merge, or touch the card or any machine. It does not start agents of its own.
- Run long jobs in the background and wait for the notification. Do not write polling loops. Do not run two full test runs at once. The laptop has about 6 GB for Linux and has killed whole sessions when agents ran big jobs together: sub-agents run only the tests their change touches, at most 4 build jobs and 2 test workers, and the main session runs `tools/check-all.sh`.

## Commands

`make` alone lists the commands a person types; every important command of the project has one there, named for what it does, and `make` with no target changes nothing. Keep it so: a new tool the owner or a session will use gets its target.

Python is `/home/joe/kilo/.venv/bin/python` with `PYTHONPATH=$PWD/tools`. In a fresh worktree copy `kernel/circle` from the main checkout; it is a third-party library and is not committed.

| What | Command | Time |
|---|---|---|
| Every suite, before a merge | `tools/check-all.sh` (one at a time on a machine; it takes no more jobs than the free memory holds) | 9 min |
| Protocol tests | `bash protocol/test.sh` | seconds |
| Board tests | `bash body/tools/host_tests.sh` | 2 min |
| Board size and stack | `bash body/tools/size_check.sh` | seconds |
| Kernel tests on the laptop | `bash kernel/host/test.sh` (`NAME...`: only those sections) | 3 min |
| Python tests | `tools/check-all.sh kernel python` (the Python suite uses the kernel tests' build) | 3 min after the kernel's |
| Pi kernel, clean | `rm -rf kernel/build && make -C kernel -j4` | seconds |

Recordings from the card or the network land in `data/` and are committed. To check a whole run against the model:
`python -m kilo.logs boot data/rec-card-bNN.krec --card-log data/kilo-card-bNN.log`
