# Review of main at d3e9247b (everything after deb1ee67)

Evidence: code read; test_explore, live_test_explore, test_map, test_sight, test_floor, test_card.py, test_data.py and `refresh --check` run at d3e9247b: all pass.
deb1ee67's live_test_explore was run in a copy for comparison. Own cases (RVA..RVD) were added to a copy of d3e9247b, live model; outputs in review3/rv*.txt.
Boots 60 and 61 were replayed through the repository's core library.

## Unsafe
1. Ground from before a lift can be walked on (footing.cpp:406-409). The floor he knows is let go only when `astray` BEGINS. In the look-round he is astray
   already, so a hand that lifts him level then is not noticed by this witness.
   Made: silent floor, a fall, 11 s later lost and adrift, 4 s more, carried level 420 mm and turned 90 deg: floor let go 0 times, still held 88 mm ahead and a
   180 deg turn; 17.4 s later he moved his legs on it. 1 of 18 cases (silent floor, seed 6); in the other 17 the floor was let go.
   By the code the hole is older (being found, or the 120 s let-go, also ended astray with the floor kept); d3e9247b lets it open after 15 s of pictures.
   Needs a floor taken on assumption: silent or steep-only, as his wood floor is.
   Trial, clearing also when astray ends: closes it, but 4 checks fail (on silent tops he no longer walks). Too blunt as it stands.

## By question
1. Table corner: DONE. Anything the middle look hears in more than end_share of its readings (from 10) drops and bars ASSUMED. `unheard` is gone, the strict
   rule is back for tops that answer, and the corner passes live and frozen. Live runs with a foot off: 16 at deb1ee67, 8 now, all 8 on tops with no echo.
   Cost and blind spot: on made tops that answer from 60 deg he no longer assumes ground (none in 23 of the 24 such tops; the six fixed ones walk 0 mm, 94 to 765 mm before), so the suite no
   longer exercises the owner's accepted case. With 65 deg, what test_a_smooth_floor uses for his wood floor, a foot goes off in 6 of 19 tops, among them
   a 20 mm and a 40 mm step down and the corner (-22 mm). Accepted in 655, but 634 says no foot goes down such steps, and 655 says the tests count them.
   I did not separate how much is the new rule and how much the new floor and tilt numbers.
2. test_where_the_looks_hear: justified. No code reads that bound; same_mm is used by put() only. The test's claim is that the steep look hears nothing beside a
   foot, and the line is now the one the middle look must pass (65 mm; steep 50, middle 108). It is weaker: 50 to 65 mm no longer fails.
3. Floor echo: DONE, thin. floor_ends cuts the far tail (tested). Four numbers from one boot is right: they are one rule.
   -9.0/12.6/2.4/22.5 -> -5.5/21.7/2.0/21.9 (answer/late/under/over). Same at deb1ee67 and before it. Boot 58, 260 readings, beam 52-67 deg.
   Boot 61 alone says -15.5 +-8.5 and 14.9 +-9.9: agrees within its error; its readings lie +2 to +13 mm off the rule by look, inside the window.
   Step down read as floor at the steep look: about 18 mm (14 before), by my arithmetic; 634 says about 2 cm: honest.
   Nothing supports the rule at the 40 and 21 deg looks. At 40 the two boots' rules differ by 42 mm (156, 198), more than the window: if the rule is off there,
   the middle look "hears nothing" and the corner guard above is silent. No recording shows a real floor answering at 40.
   learned.toml's text still says "the middle over boots" for one boot's rule.
4. After a throw: NOT DONE. Zeroing P is right: rows 0-2 with drift and share go, their own variances stay; WHERE in the piece says a small sd.
   - He still gets stuck. Lifted and set down, same room and two other rooms: no step in 120 s in all three. He goes by the piece at about 16 s and is lost IN it
     at 22-30 s, with no way back: find() while adrift looks only in the old map (adjust.cpp:204), and `again` is off while seeking (adjust.cpp:280).
     Same room: found after about 55 s. Other rooms: lost until the 120 s let-go.
   - Boots 60 and 61 replayed: lost in 93 % and 82 % of pictures, FOOTING never holds a mm ahead, nothing assumed, no walk or turn chosen. (He did not walk in them, so this
     shows what he would know, not what he would then do.)
   - At the let-go the piece becomes his map but its grid is thrown away (grid.cpp:369-378): 26 cells known, then 0.
   - Found while walking: grid swap counts a jump, the act ends JUMPED, and feet go by the floor in his own steps' frame, not the map. Safe.
   - Start with the card's map: may move after 15 s of pictures, not 120 s; same floor rules as a start with no map. Safe but for finding 1.
   - Other readers (choose, known_thing, grid, marks, range_against_map) use only the piece's landmarks or the floor. Safe.
   - Records: WHERE in the piece is not marked as such (569 says so). learn/sight.cpp and export.py now count those pictures as known. MAP_STATUS still has ADRIFT.
   - worker.cpp:184 says the map is not saved while adrift; the code does save the old one, with the size as the piece has since changed it.
5. Learned numbers: DONE. Reproducible here (--check clean). Neck refitted with lens 1.0045: pan 0.873, tilt 0.864, tip 49.3, three boots; rows carry their focal.
   tilt_scale's left-out error is 0.0195 where the old two-boot one was 0.0009; the value is better founded, but no commit or item says it was taken though worse.
   Rows of 57 and 58 gained `focal` though their TRACKS are not on this computer: values unchanged, 1.0045 is right, but not remade here.
6. Card: DONE. Bytes of recording and log are compared; any doubt leaves the boot and stops before the build. CLAUDE.md, setup.md and data/README.md agree.
   Two limits: the .run index is deleted unchecked; whether the data was committed and pushed is left to the person (CLAUDE.md says so).
7. kilo-hud: DONE. Reads the plan, git HEAD, `kilo find` and, when he appears or on /kilo, `kilo status`. Nothing acts on him or leaves the computer.
   With HEAD unknown it says "his build is the newest code".
8. Worklist: mostly honest. 72, 492, 595, 660, 671 agree with the code. 569 does not say that he gets lost in the piece. 634 and 655 as under 1.
   Stale: test_explore.cpp:877, 932, 974; estimate.h:196 and how-it-works.md:1313 ("looks until he has found himself"); wire.toml ADRIFT ("since the start").
   The plan ticks "after a tumble he starts a fresh piece of map and explores from there": not so.
9. Board: no value it uses changed. The generated header differs only in tilt_scale, focal, the four floor numbers and adrift_seek_s, none named in body/.

## Prior list
Corner: closed. Lens and neck mismatch: closed. Card deletion: closed. Impossible map saved: closed. Worklist 72 and 595: closed.
Open: the size check still allows a map about 4x too small.

## Not checked
Full suites; Python tests other than two files (build/check-all holds only a kernel run); board tests; kernel build; a start with the card's map on a table;
the frozen model with my own cases; whether finding 1 reproduces at deb1ee67; nothing on Kilo.
