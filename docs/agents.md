# Builders and the reviewer

The main session does not build the heavy work and does not judge it. Builders build; a reviewer who built
none of it says whether it is done. This file is the brief both get. `CLAUDE.md` says why.

## The round

1. The main session writes each builder a complete brief: the goal, the files it owns, the files other
   builders own, what to verify, what to hand back. Each builder works in its own git worktree on its own
   branch.
2. A builder hands back. The main session merges the branch into `main`, runs `tools/check-all.sh`, and
   pushes when every suite passes. A failure goes back to the builder that caused it.
3. When a round of merges is on `main`, the main session starts a fresh reviewer on the strongest model.
4. What the reviewer finds unfinished goes back to the builders as numbered items with file and line, or
   onto the worklist. Then a fresh reviewer checks those fixes.
5. The owner hears "done", or "a build is ready for Kilo", only when the reviewer has said so, and in the
   reviewer's words, with its cautions.

## The reviewer's brief

Tell it:

- It built none of this. Only it may call a piece of work done, and a build goes onto Kilo only on its
  word. Papering over a problem is the failure it exists to catch.
- To read `CLAUDE.md` first, then the previous reviewer's report: that report's ranked list is part of its
  checklist.
- Each merge since the last review, with the builder's claims as claims, not facts, and the places most
  likely to be wrong. Give it the code to read, not your conclusion.
- What to ask of every piece: is the old code gone or was it wrapped; is there one definition; was anything
  added and left unused; do the tests assert on recorded data and state or on wording; are the numbers in
  the model; which doc sentences did the change make false; is the worklist honest.
- The safety questions by name: any way he could move when he must not; anything a learned rule could
  allow on thin evidence; any value the board would use that differs from what it used in past runs (the
  recordings carry what the board reported: compare).
- It is read-only: non-mutating git commands, tools that only read `data/`, and single targeted tests to
  settle a claim. It edits nothing, commits nothing and contacts no machine. It writes one report file
  outside the repository.
- Its final message is short and in plain words: first anything unsafe to put on Kilo, or "nothing found";
  then DONE or NOT DONE per piece with what is missing; then the ranked fixes with file and line; then one
  sentence: is `main` at this commit fit to go onto Kilo, and with what cautions.

A reviewer that is handed the builder's conclusion tends to return it confirmed. Hand it the question.

## The builder's common brief

Every builder's task starts from these rules.

- Read `CLAUDE.md`, all of it, then `docs/how-it-works.md`, "Streams, stages and loops". Everything built
  is in that form.
- Work only in your own worktree, on the branch your task names. Commit there. Do not push, merge, touch
  the card, the network, Kilo or any other machine. Do not start agents of your own.
- `kernel/circle` and `kernel/libcamera` are third-party and not committed: copy both from the main
  checkout before building.
- One definition of everything. Before writing a filter, a debounce, a conversion, a wait-and-retry, a
  helper or a test rig, find the one that exists and extend it. Two copies found in code you touch become
  one in the same change, or go in the hand-back.
- New replaces old. A change into the stream and stage form deletes the code that did the job before; it
  does not wrap it. Say how many lines went and came.
- Laptop tools do not reimplement any part of the mind: they call it through the core library.
- A record holds only what its source is the authority on. Do not invent model numbers: an unmeasured
  number is marked unmeasured and gets its value from recordings.
- Tests assert on recorded data and state, never on log wording. Convert the tests of a module you touch.
- Nothing Kilo visibly does changes unless the task says so. List every visible change in plain words:
  the situation, before, now. Decisions about how he looks or behaves come back as options with a
  recommendation.
- The repository is public: no photos or picture data in it, and nothing his room could be drawn from (`data/README.md`).
- The board is nearly full: `bash body/tools/size_check.sh` must pass.
- Do not renumber the worklist; take new numbers after the last one and say which.
- Stay inside the files your task gives you. Name any file you edited outside them.
- Keep helper scripts and build output inside your own worktree. A scratch folder shared between agents
  has had one agent's script overwritten by another, which then built and tested the wrong tree. Before
  trusting a result, check that what you ran was built from your tree.
- On a machine short of memory: only the tests your change touches, at most two test workers and four
  build jobs, the full kernel suite once at the end and alone. The main session runs every full suite.
- Report each test result as it came out, and say what you did not run.

The hand-back is all the main session sees: the branch and commit; what was built, in plain words; every
test result; visible changes; files edited outside the task; what remains and why; worklist items added,
changed or closed; questions for the owner as options with a recommendation; that none of it has run on
Kilo.
