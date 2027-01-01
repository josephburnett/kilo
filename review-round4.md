# Review of main at 7853d46d (everything after d3e9247b)

Evidence: code read; `test_map`, `live_test_explore`, `refresh --check` run in the repository: pass. My own cases ran on the live model in copies of
7853d46d and d3e9247b (review4/tree, review4/old). Each place of floor was tagged with the picture it was taken at, so "old" means taken before the hand.
build/check-all now holds only the protocol suite, so the builder's full output could not be sampled there; the explore outputs in kernel/host/build/integration could.
The copies add debug fields and a hand whose turn the gyro reads. Nothing here ran on Kilo.

## Unsafe
Nothing found that bars the build from free floor. One hazard the merge was to close is still open, in a new form:

**Floor from before a hand is given back to him after a short level slide** (footing.cpp `since()` / the STANDS line in `footing_now`).
He stands, is slid 50 mm level in 1 s, and is lost. What he sees next is begun from "I have not moved". Far landmarks he had before then hold again (6 are enough,
and 50 mm moves them little), his place never moved, so `since()` says STANDS and the floor set aside comes back 50 mm wrong; he walks on it. Traced: seed 7 and seed 10, 65 deg floor.
d3e9247b had no such way back: once let go, floor stayed gone.
Small tabletop, owner's kind of floor (65 deg), slid towards the edge, 60 runs each; runs in which he walked on old floor, new build against d3e9247b:
40 mm 40 / 22; 60 mm 26 / 10; 80 mm 30 / 12. Runs with a foot off the top: 30 / 30, 34 / 32, 34 / 32. So it breaks the claim, but I could not show that it puts more feet over an edge.
Tops that answer every look, or from 45 deg: 0 feet off in 480 new-build runs (slides 0 to 80 mm); nearest 78 mm.

A second, older hole, the same in both builds: on a floor that answers, slides of 50 to 100 mm in a room are not noticed in about 6 of 10 runs (72 of 120; d3e9247b 69 of 120).
Nothing followed from before holds, but new points do, so he is never "lost"; `held_since_s` is then later than `Footed::at`, and footing.cpp reads that only as UNSEEN.
Item 568's "what is left" names neither.

## 1. Safety, order by order
- Previous reviewer's case (fall, lost, carried 420 mm and turned 90 deg): closed. 80 runs (20 seeds, two floors, 0 and 4 s): no old floor under his legs.
- The rig's `carry_level` and `lift` turn him without the gyro reading it, so the suite never tries a hand's turn as Kilo would feel it. With the gyro reading it: 420 mm with 40 to 90 deg,
  together, turn last, turn first, lost or not: 0 old in 288 runs. 200 to 300 mm with 45 to 60 deg over 6 s while he knows his place: 0 in 96.
- By reading, not made to happen: a turn by hand while astray clears `before` but not `now`, and the next line sets `now` aside again with a new starting place (footing.cpp, "where he comes to rest").
  Floor from before the turn can so be tied to a place after it. `now` should be let go there too.
- By reading: several episodes share the first one's place. Carried off while lost and put back within 15 mm, floor taken in between comes back with it. Needs an exact return. No overflow: kSpots caps it, what does not fit is dropped.
- Found in the old map from the piece: `at` is renewed, the floor is kept. Right as long as sight held in the piece; a carry inside the 5 pictures before "lost" would pass. Not made to happen.
- During a walk, in the dark, with nothing placed: still noticed by nothing, as 568 says. Not run again.

## 2. Does he go on
Yes, mostly; before he never did (0 of 3). My rooms, 14 seeds on each of three floors (answers / 65 deg / silent), 3 min after set-down; runs with no step at all:
lifted, same room 0 / 4 / 5 (gyro reading the turn: 0 / 3 / 5); tumble 0 / 0 / 2; another room 0 / 2 / 3. Median first step 11 to 67 s, latest 179 s. Bumps 0.
False finds in the piece: 0. Finds in the piece came in 15 of the 168 runs; the builder's own LIFTED runs have none, that path is held by a made-up picture only.
Not found in the old map from another room while adrift: 0 of 31.
**Item 674's "Why: not known" is known.** In 36 finds after a lift in the same room (gyro reading the turn), 10 were more than 150 mm off: all 10 by a keyframe taken in the hand or after it.
No find by a keyframe from before the hand was more than 139 mm off. Until the hand is said (OFF_FEET), which took 5 s in one traced lift and never came in another (17 of 42 not adrift at set-down),
6 to 9 keyframes go into the map he had, at the place he left. Lifted to another room unsaid (11 of 42), both rooms end up in one map. That map is what is saved on the card.
How soon a real hand is said is not measured; the rig rocks him by 22 deg.
The maps are otherwise kept apart: by_now is used in find, key_slot, range, grid and take_key; the file holds at most 64 keyframes and only the map he had; a card's old file loads as before.

## 3. Tests
- `test_carried_while_he_looks_for_himself` can hardly see the fault it is for: it skips every picture once `let_go` has counted, and setting aside always counts it. With the
  code changed to hand the floor back every time, 23 of its 24 cases still print "over 0 places" (one fails); my tagged count finds old floor in 8 of 18 such runs.
- test_thrown's wait, the keyframes check (now exact), test_map's bound: fair, nothing loosened that should hold.
- 65 deg tops: counted, not held, and told honestly. 634 and 655 agree with the outputs: 10 of 25 live, 6 of 25 frozen. Never-answering tops: 7 of 11 live.

## 4. Worse than before
- Feet off on steep-only tops: 26 of 60 against 22 of 60 in my tabletop with no slide at all. Within chance. No new way off a top that answers.
- After a small slide on a silent floor he stands still for the whole minute more often: 69 of 200 runs moved, 126 of 200 before. On the 65 deg floor 144 against 196.

## 5. Time and memory on the Pi
Budgets are recorded (protocol/streams.toml): where_now 6 ms, grid_now 3, map_adjust 30, act_choose 8. Recorded on Kilo, boot 60: map_adjust mean 0.7, worst 5.4 ms, lost most of the run;
boot 61: 1.0 and 4.2. The two searches share one table of 2048 landmarks, so together they compare no more than one full search did. A full table has not been timed on him (502 says 30 to 60 ms by count; my rough count is nearer 15).
It runs on core 3, hands over without waiting, and gives way when short of time: it cannot hold up the control loop.
Estimate 359 KB, Footed 14 KB (3 KB of it new), both static; the largest new stack use is some 3 KB of 128.
Older, unexplained: boot 61 has grid_now at 159 ms and act_choose at 14 ms, 8 runs each over budget.

## 6. Docs, comments, refresh
- learned.toml's "in 1 boots ... the middle over boots" (lines 339 to 342): yes, a defect of refresh. refresh.py:251 to 263 writes the text only when the number differs, so a changed wording never reaches it and --check calls it clean.
- footing.h, how-it-works.md ("standing where he stood ... all of it is his floor again") and 568 state the rule as sound. It is not, for short slides.
- 502 and 674 need the above. 569 and 664 agree with the code. The plan rightly says "to be confirmed by the review".
- No dead code or second definition found in the change. begun_since and by_now replaced copies.

## 7. By name
No file under body/ and no number in learned.toml changed since d3e9247b; model.toml changed in one comment. No value the board uses differs. No learned rule allows more than before.

## Not checked
Full suites; Python and board tests; kernel build; the frozen model with my cases; a start with a card's map; dark and nothing-placed carries; slides during a walk or a posture; boots 60 and 61 replayed through the map again.

## Ranked fixes
1. footing.cpp:172-176 and 478-479: do not hand floor back on "6 landmarks from before hold". Either never hand it back (he looks down anew, as at d3e9247b), or only when sight's place now is worked out
   from the landmarks of before alone and is sure to within same_mm.
2. footing.cpp:448: when nothing that held at `Footed::at` holds any more (held_since_s later than it) while he is not lost, set the floor aside too.
3. test_explore.cpp:1080: drop the `let_go` skip and tag places by when they were taken; add slides of 30 to 100 mm; explore_rig.h:219 and 229: let the gyro read the hand's turn.
4. Item 674: keyframes taken from when a hand may have had him must not stay in the map he had (estimate.cpp thrown_off, take_key); then measure the finds again.
5. footing.cpp:482: a hand's turn while astray lets go of `now` too.
6. refresh.py:251-263: compare the written text as well as the number. Items 568, 502, 674, footing.h and how-it-works.md as above.

## Verdict
7853d46d is fit to go onto Kilo for a run on free floor, with these cautions: no table, no stairs or ledge near; when he is moved by hand, lift and tip him clearly, or end the mode first and begin it again after.
