# Known gaps: the worklist

The known ways the body model and the system are wrong, unmeasured or
unfinished. Emptying it comes before new features. Remove an item in the
commit that closes it; add one when a run disagrees with the model.
`kilo model show` says which numbers are measured. `kilo log learn` reads
items 1, 3, 10, 12, 14 to 17, 20, 28 and 29 from the recordings;
`kilo.logs errors` names the items each scored quantity bears on
(`QUANTITIES` in `tools/kilo/logs/errors.py`, whose test holds it to these
numbers and titles).

## The body model

1. **Centre of mass to the side, and the lean on the stand.**
   - Gap: `com_dy_mm` is 0, not weighed. The verdicts near the edge and
     the get-ups fit 3 to 4 mm to his right; not applied, as it changes
     the rear-up and the walks. On the hind feet and the tail he leans up
     to 3.8° left at knees -63 and -80, up to 3.7° right at -110, which no
     fixed offset gives; a hind servo's give could (inference). The model
     counts the most seen (`tripod_lean_deg` 3.7). The battery and the camera
     he has now are not in the model's masses (its battery is 58 g). With
     the seller's 106 g the rear-up's heaviest load is 1.60 kg cm, not 1.43.
     The evidence of what he holds (`[limits]`) counts only this body's plays,
     but puts them to the old weight, as it does the moves it judges.
   - Why: every tip to the side.
   - To close: the kitchen scale under the left feet, then the right; the
     stands' lean from item 12. Weighed as he is now, with the battery and
     the camera on.

2. **Height of the centre of mass.**
   - Gap: `com_dz_mm` 3.4 is fitted to the get-ups, not measured.
   - Why: every margin and load scales with it.
   - To close: the kitchen-scale measurement, then `kilo model scale`.

3. **Tilt sensor offset, and what held poses keep.**
   - Gap: standing level it reads 2.3° nose down, 0.5° roll: mounting or
     legs, unknown. Measured roll less predicted is -0.4° standing, -1.7
     sitting, +0.3 to +0.8 walking; no set of leg zeros predicts moves left
     out better than the offset alone.
   - Why: it is added to every prediction.
   - To close: a level on the frame held level, legs off the ground.

4. **Foot rectangle length.**
   - Gap: the model has 123 mm front to back; a tape says 133, the
     self-measurement 132, the two of boot 51 133.2 +- 3.4 and 133.6 +- 2.8. The
     trot fits either.
   - Why: every stability margin is computed in it.
   - To close: a fore-aft lean to the tipping point.

5. **The ends of travel.**
   - Gap: the travel ends follow from the servo zeros and the pulse range;
     `butt_up` hit its left front leg's ends unpredicted.
   - Why: unreachable poses look reachable.
   - To close: the plays that ended at a servo's stop, against the model's
     ends of travel.

6. **Estimated dimensions and masses.**
   - Gap: leg link masses, the Pi's position, the frame's inertia, the
     tail's mass, servo strength and friction, most of `[model.outline]`,
     `[model.head]` and `[model.sensor]`, and `pan_sign`.
   - Why: every load, and what touches the floor when he lies.
   - To close: a ruler, a scale, a look at the pan.

7. **Tail direction.**
   - Gap: `[model.tail] sign` +1 is unmeasured; the owner saw -1, twice.
     The two self-measurements of boot 51 lean the same way and are within their
     noise (the roll at + less at -: -0.060 +- 0.035 and -0.032 +- 0.032 deg).
   - Why: 1 mm of centre of mass; the scratch's roll.
   - To close: one look from behind at a commanded swing (`tail_and_pan` in the plan).

8. **What the tail tip carries.**
   - Gap: its stiffness and grip are estimates. The floor's grip shares
     the weight by how he got there, which no model fixes; at a grip of
     1.1 the dynamics' way down goes onto his nose.
   - Why: it sets the hind servos' load and the way down.
   - To close: a kitchen scale under the tip on the stand; the tip pulled
     on a spring scale.

9. **The rear-up is more nose up than the model before the rise.**
   - Gap: 3.5° in the settle, 3° in the gather; the centre of mass, zeros
     and give move it under 1°. A tail 9° less drooped fits both but not
     the knees -110 stand.
   - Why: the rise's margin and load start there.
   - To close: a side photograph of the tail in a held settle.

## The servos

10. **What a leg servo holds, and at what voltage.**
    - Gap: what refuses a move is learned (`[limits]`), but only the hind
      shoulders have been asked much, and only the rear-up asked it: no knee
      or front shoulder has carried 0.8 kg cm in a recorded play that ran to
      its end. A play counts as gave way by the watch's `NOT_UP` (item 167),
      which sees only a rise that was over and had not come: a leg that gave
      to one side counts as a loss of balance, and a rise stopped halfway
      (boot 21) as nothing. `hold_kgcm` 0.9, which the planners keep a held pose
      under, is still an estimate. The charge of the pack is not in the
      evidence; every rise that failed had it above 7.8 V at
      rest.
    - Why: a wrong count refuses a move he can do, or lets a leg fold.
    - To close: holds at 0.9 to 1.4 kg cm on a full and a low pack
      (`kilo.measure.hold`).

11. **Each servo's own behaviour, and the sway.**
    - Gap: per-servo lag, speed and give are defaults. What the
      self-measurements recorded fit (`kilo model fit`) explains themselves
      and predicts the walks worse, so none is taken (boot 51's two complete
      ones as well: lag 48 and 38 ms, the time constant 60 and 79, each +- 10 to 12, as
      the model has it; no leg's give told from the others'). The rear-up's way
      down runs 3 to 6° ahead of the model. Whether the dynamics ring after a
      kick as he does is not checked.
    - Why: an uneven servo rolls him unpredicted.
    - To close: a self-measurement on a level floor with a charged pack;
      then the walks and the measurement fitted together (`--walks`).

12. **The predictor's legs do not give.**
    - Gap: its rest stands on rigid legs. In "hi" he leans off it by up to 7.4° of roll; what
      else he leans on three legs is within a degree of how he stands on four (items 160, 330). The
      trick dynamics have the give the recordings gave the whole robot
      (`sag_deg_per_kg_cm` 4.0) and do no better on seven poses held on three
      feet in the recordings: 3.0° of roll off (rms), rigid legs 3.1. "hi" stays
      5.3° off, scratch 5.2, the beckoning paw 2.4; the kick comes from 2.0 to 0.7. A give for each
      servo, fitted to six of the poses, puts the seventh further off (3.6° on both axes,
      2.3 without it). Nor is it one number of the body: his weight 3.5 mm to the side, the tail
      lying the other way, legs of another length, the haunches' height and the
      sensor's roll each leave 2.9 to 3.6° of roll.
    - Why: the margin, the watch's room and every lean rest on it.
    - To close: item 160's measurement: what carries him with a paw up. A give
      for the kernel's rest only once it says more than rigid legs do on
      poses left out.

68. **The feet's grip and the floor's springiness are not measured.**
    - Gap: `[model.contact]` holds what the trick dynamics assume: a foot's
      friction (0.5) and the stiffness and damping of its contact.
    - Why: whether a foot slides on the way down from the rear-up, and what
      a push costs, rest on it.
    - To close: a foot pulled along the floor he plays on with a kitchen
      scale; the stiffness and damping against recorded landings.

13. **The self-measurement tips him too little.**
    - Gap: most lifts stop short of the tipping point; its fit makes the
      walks fit worse.
    - Why: it is how he learns his body.
    - To close: lifts that reach the tip, then a fit the walks agree with.

178. **The right hind shoulder's zero in boots 6 to 25 is known only in part.**
    - Gap: the board reports 116 in boot 5 and 86 from boot 32 on
      (`[[old_zeros]]`). In boots 26 and 28 it cut a 97° ask by 1.75°, which
      only 86 gives. Sitting shows which side of the re-seat a boot is on:
      the model has him roll 5.5° with 116 and 0.5° with 86; he read 6.3° in
      boot 5, and -1.8 to 0.1° in the eleven boots from 8 to 27 with a held
      sit (inference: the joint reached the sit, so its zero was about 96 or
      less, not that it was 86). Boots 6 and 7 hold no sit and nothing else
      that tells. All are read with 86. Boot 2's one sit read 2.0°, which
      neither zero gives; it is read with 116.
    - Why: a fall or a stance of those boots replayed with a wrong zero
      blames the model for it.
    - To close: the joint is moved since, so no new measurement of him
      settles them. The owner's account of when the leg was re-seated, and
      whether its offset was adjusted afterwards, checked against the sits;
      or the zero that best fits each boot's standing roll and sits, with
      boots 32 on as the control.

## Walking

14. **Ground travel of the trot and the crawl.**
    - Gap: their ground fractions are 1 in the model; the two trots toward
      a wall, both at 144 mm/s, went 0.61 and 0.71 of the feet's push. Only
      the second counts (boot 44, the body he has): in the first (boot 35,
      the pack sagging to its end) the readings on the way lie 74 mm off a
      steady approach, so they do not say it was one wall or one speed. One
      boot is not enough to write it (`kilo.logs refresh` reports it).
      The walk's 0.76 was the mean of three walks at one speed, one of
      which (boot 19, 0.81) had turned 65°; the two that count went 0.78
      and 0.69, both of the body before the new battery and the camera.
    - Why: he covers less ground than planned.
    - To close: an unsteered trot and crawl toward a wall from over 300
      mm; a slow walk.

15. **Turning.**
    - Gap: the walk's steer share is borrowed from its turn; the crawl
      never steered or turned; the trot's own turn in place
      varies 1 to 9°/s between boots.
    - Why: he curves until the heading hold has learned.
    - To close: steered walks both ways, crawl turns, more trot turns.

16. **He pulls to the left.**
    - Gap: the walk turns 4.3°/s left of what its feet ask, at every speed
      and backward too. At 23 mm/s the trim needs 0.57 of its 0.6 bound.
    - Why: the hold spends its range on it.
    - To close: item 5, walks at each pack level, the floor noted.

17. **The trot's rock.**
    - Gap: the trot lands each pair where the sway (`engine/sway.h`) has him rock least, and over the
      recorded trots, whose pairs landed elsewhere, 36 groups of like diagonals (840 of
      them, boots 2 to 44) end 1.56° rms off the tip the sway has. The sway has the
      side right for 29 of the 36. Above 150 mm/s every trot ended 1.3 to 3.1° tipped away from the front foot in
      the air; the sway has 0.3 to 1.6 of it, and at 160 and 166 mm/s the other side; at 144 mm/s one plan ends up to 4° apart between boots, which no plan explains.
      Reading by reading the roll is 1.27° rms off the sway, 1.56 about its own mean.
    - Why: it tilts every diagonal.
    - To close: item 440; then the sway's two numbers fitted to the trots of this body as well (item 190).

18. **The board is not told of the sway.**
    - Gap: the attitude a walk's `POSE` carries, which the board balances
      to, is that of its feet, not the sway the model has of him since. On
      four feet the board so corrects what is only his rock. What this costs
      is not measured.
    - Why: a correction against a sway that ends by itself works against
      the step.
    - To close: `SWAY` beside the board's correction (`CORR_ROLL`) on a
      recorded walk; then the sway as the reference, one walk each way.

19. **The heading hold assumes the feet deliver the whole stride.**
    - Gap: its gain is one share of the stride's turn per gait at every
      speed. The straight trots at 202 mm/s turned 0.092 +- 0.020 of it
      against the model's 0.10 (16 stretches, 11 boots). At 144 mm/s
      (0.13 +- 0.06), at 58, and in the walk (0.28 +- 0.13 against 0.20 at
      58 mm/s) the recordings are too few to say; no walk was
      steered. Straight, the turn is 0.5 to 3.2°/s rms off the model
      by gait and speed, in the trot's turns in place 3.7 to 4.2
      (`kilo.logs walks`). What the hold expected and what the gyro read is recorded a
      reading at a time (`HEADING`), on no walk yet.
    - Why: with a wrong gain the hold corrects too little or too much.
    - To close: steered walks and trots at two speeds (item 15), then a
      share by speed where they show one.

## Moves and balance

20. **Tipping margin.**
    - Gap: the margins are chosen, and none separates the plays that held
      near the edge from those that went over. The verdict refuses pees and
      scratches that held, and passes the old way back from "hi" and "good
      boy", which went over: leaving sitting, it puts him in a stance he
      did not take (inference).
    - Why: it decides which moves play.
    - To close: item 12, then a verdict on leaving sitting.

21. **Getting up from his back.**
    - Gap: every throw over his left stopped on his side, every throw over
      his right got him up; the model's throw is faster than his. Over his
      left the model has the catch's wait met and him stopping nearer
      upright, where Kilo's wait timed out. No one change explains both
      kinds of get-up.
    - Why: the left throw lands on the edge.
    - To close: left throws filmed from the front; items 1 and 5.

22. **The balance on the hind feet.**
    - Gap: the board draws the raised side's hind foot up at a gain chosen
      on the simulator (`tripod_share_256`); what that rolls Kilo is not
      measured.
      In boot 52's fourth rear-up it went from 1.9 to 5.5° in the 0.8 s he stood, and from 5.9 to its limit, 15°, in the
      half second after the stop, while his lean grew from 5 to 28°. In the first it grew to 6.2° and he did come level again,
      while his nose, which nothing corrects there, sank at 17 to 20° a second.
    - Why: without it the leaned-on shoulder is overloaded.
    - To close: a step in the correction on the stand, and the roll.

23. **The rear-up's way down rolls him to his right.**
    - Gap: about 0.1 s into "lower", the nose still 67° up, his upper body
      swings to his right (to 60 to 80 deg/s) and he turns 12°, rolling 13
      to 19° until the watch stops him. It is the same with the board's
      correction kept or let go, and whichever way the stand leaned. Every
      rear-up that got this far with the watch's room recorded shows it,
      those that finished too: it took 86 % or more of that room. Both
      hind feet stay put while his hips tilt; the tail's tip is within
      4 mm of the middle. Boot 51 twice more: with the same keys he stood 3.4° to
      his right in one and 4.9° to his left in the other, and in both he came
      level as the nose fell from 67 to 55° up and then went over to his right
      (12.5° off the model, stood back up; 15.9°, stopped at 6.02 s, landed on his
      feet), at 76 and 135° a second, turning 7 and 23° to his right with it. The
      nose is some 5° ahead of the model all the way down (100 to 125° a second).
      The dynamics do not move him: no change tried
      gives a quarter of it. Inference: his right hind leg folds ahead of
      the left. Both rear-ups of boot 51 show it again (12.5 and 15.9° off to his
      right), the stand leaning to his right in one and to his left in the other.
      Boot 52's four leaned right before any way down: in the push up he turned 6 to 11° to his right and was at -5 to -9° of roll
      as he arrived. The same inference fits both (item 419).
    - Why: the landing, not the plan, saved him.
    - To close: the way down filmed from behind in slow motion, the hips
      in view; then that leg's giving way in the model.

24. **What the balance cannot take back.**
    - Gap: the watch's room is the rigid model's: 26 to 28° of roll on the
      stand, where he goes over from about 13°. On the hind feet a second
      rule stops him when his roll keeps growing against the board's
      correction; its band (8°, where he will be when the correction acts)
      is set by the recorded plays: from 7 to 9° it stops the same ones. It
      stops boot 28's falls 0.16 and 0.08 s before that mind did, at 6 and
      8° off; before that nothing he measures sets them apart from the
      rear-ups that held. Whether a landing from there saves him is
      simulation: the simulated bodies all land from boot 44's fall if it
      starts at 4.29 s, two of four at 4.37 s, if the hind leg springs
      back once the weight is off it. "Lower" pitches faster than the
      correction follows. The rule has now run on Kilo: it stopped all four rear-ups of boot 52, at 8.8, 6.5, 5.2 and 11.2° off to
      his right, and none came down well: three onto his face, two over his right side. The way down began up to
      a second late in them, so they do not say what a stop does for him; now it begins at once, which has not run on Kilo
      (item 415). Two rear-ups went over sideways from the stand (boot 44, boot 52's fourth): both were past 6° to his right
      0.6 to 1.0 s before the stop, creeping, which a rule that asks for growth lets by; the stands that held reached 5.4° right
      and 6.8° left.
    - Why: a late stop is a fall.
    - To close: measure how far and how fast a hind shoulder's give comes
      back when it is unloaded: the attitude against the angles the board
      drives (`JOINTS`) as he shifts off one hind foot. Put it in the
      predictor (item 12), derive the room and the band from it, and replay
      the falls.

160. **How he stands on three feet is not the model's.**
    - Gap: in "hi" he stands about 7° of roll off the model from the first
      reading with the paw up, and creeps on while the pose is held. The room
      there (28° to the edge, 48° onto the lifted paw) is rigid legs' and
      never catches it in time, so the watch stops him on the band and its
      growth. That costs one false alarm: of the five recorded plays one
      crept to 17° off and came to rest, and up to where it is stopped it is
      the same as one that fell. Of the three that played to their end it
      would have stopped that one, so such a stop is to be expected about
      once in three. The stop of the first that fell comes
      2.3 s in, no sooner than his weight was already going: whether standing
      back up from there saves him is not known; it did not in the recording.
      In the three plays that held (boots 32 and 44) he leans 2 to 3° where the
      model says 9.4, from the first second on, the same each time; the board
      drives every joint to the key's angle there (`JOINTS`) and corrects
      nothing, so it is neither a servo at its end nor the balance. Item 12
      says what else it is not.
      The gap is the move's own and it repeats: held on three feet in all
      five plays (boot 26 at 69 and 132 s, boot 32 at 101 and 111 s, boot 44 at
      154 s), on both bodies, he is 6.2 to 7.4° of roll off the model, always
      the same way, the two that fell among them. The lean of the other boots
      tells a boot left out to 0.7°; with none it is 6.8. Scratch is the same
      the other way (-2.1 to -3.6°, four plays; 0.9 and 3.1). One lean for all he
      does on three feet tells little (89 held stretches: 1.09° with none, 1.01
      with one): no one number of the body closes it (`kilo.logs refresh
      --evidence`).
      What is left when his own stand on four feet in the same boot (item 330) is taken off
      says that it is one pose, not three feet: the face wash -0.5 and -0.3° of roll, the seated idle
      poses -0.4 (62), "hi" +5.6 (13 stretches, boots 26, 32 and 44). In "hi" the left hind leg
      is stretched to lift his left side (shoulder -73, knee 6): were that shoulder where
      it is sent, its foot would be 7 mm under the floor at the attitude he reads. He reads what the
      dynamics give with it 5 to 6° short, at about the -80 it has when he sits, from
      where it was sent the last 7°; the seated wash, the same knee with that shoulder left at -80,
      is within half a degree. So the shoulder may not go the last small way under his
      weight (inference). Each physical effect the dynamics lack was fitted to 169 held poses
      of 16 moves and put to the move left out (roll, rms over the moves; 2.28 as it is): a level
      offset 2.32, the legs' give 2.32, a give for each leg 2.44, a fixed twist of the frame 2.35,
      the paw's centre off the shank 2.55 to 2.64, its radius 2.30, the centre of mass 2.98, a zero
      error of each of the eight servos 2.13. None gets "hi" under 3.7. Every servo stopping 3° short
      of where it was sent, as the other moves alone would set it, does (4.4 to 0.8), and is
      no better on the rest (2.28); 4° makes him fall in some.
      The one check finds nothing in "hi" (two of its five plays fell), and
      finds that scratch tips him with his weight 3 mm to the left (all four
      held). The trick dynamics with the give say the same of both: "hi" goes
      over in none of their 20 bodies, scratch in 2 (sitting) and 4 (standing), his weight
      3 mm to the left among them, and the rear-up in none (of its seven plays as it is made now
      one fell and two were stopped).
      Boot 51's "hi" from sitting leaned 5.6° the same way and was not stopped, its kick 5.7° with the same
      paw up.
    - Why: a late stop is a fall.
    - To close: the left hind shoulder's angle measured with a protractor in "hi" (held on
      the calibration's way, from sitting), against the -73 it is sent: item 331.
      Else which feet carry him, which nothing on him senses: "hi"
      held for some ten seconds a few times and filmed from the front, the
      attitude against the angles the board drives (`JOINTS`). Then the
      lean in the model (item 12), and a room that is the real one.

84. **The watch stops no walk.**
    - Gap: a walk is predicted on both axes and judged by a play's rules, and
      what they say is recorded only. Over the 57 recorded walks of the step
      clock, 21000 readings, they pass on one (`LOSING`, a trot at 202 mm/s
      that went on). The one recorded walk that went over (boot 3, the crawl
      of the planner before the step clock) passes `ROOM` 0.4 s before he is
      on his side; the same boot's crawls pass `LOSING` twice where he came
      back by himself.
    - Why: a walk going over is caught only by the lift gate, the early
      landing and the board's fall reflex.
    - To close: the owner says whether the watch may end a walk by the quick
      stop; a walk tipped by hand first, recorded and not stopped.

25. **Where nothing balances yet.**
    - Gap: on three feet (every walk) the board holds its correction. A
      key's roll stops at 30°, so a frame past it declares no support.
    - Why: the board should balance whenever something can push.
    - To close: a correction on three feet; a wider key roll.

26. **The fall limit on the hind feet and the tail.**
    - Gap: 85° nose up, chosen; no play has passed 67.4.
    - Why: it decides what counts as a fall.
    - To close: plays of the stand, their highest nose up.

27. **A stop went over on its way back, and the model does not have it.**
    - Gap: a "hi" stopped while level went over on the way back. Every way a
      stop would take is followed on the model as any move is
      (`engine/stops.h`), and for "hi" none of them tips him, with his weight
      where the model has it or 3 mm off: the nearest keeps 22 mm. So the
      model does not say why he went over.
    - Why: a stop must leave him safer than the move.
    - To close: items 12 and 160; then the ways again
      (`python -m kilo.logs moves`), and the owner says whether a way that
      tips him refuses the move.

## The battery

28. **The pack's charge curve.**
    - Gap: `[battery] curve_mv` is an estimate. For the same work the pack at
      rest falls 3.3 times as fast at 7.3 to 7.5 V as on a full pack, and 5.4
      times under 7.3; the curve says 0.6 and 2.1 times (`kilo log learn`, all
      45 boots, most of them of the first pack): its knee is higher. The
      widest boot spans 1.2 V of the curve's 1.8.
    - Why: the low-battery levels read it.
    - To close: one boot from full to the low warning, recorded.

29. **What lying and light sleep draw.**
    - Gap: on the new pack lying draws the reading down by 64 mV (+- 11, 113 s
      in five boots), standing by 71 (+- 9), sitting by 35 (+- 6, 13 s), a walk
      by 134 (+- 6, 35 s), a move by 96 (+- 21): `[battery.draw]`, against
      limp. Light sleep was never recorded on this pack. How fast each empties
      the pack is not in the model: only the first pack's boots say it, and
      REST still asks two joints past their reach. Light sleep wakes 8400 times
      a second, 8000 of them for the USB start-of-frame interrupt.
    - Why: how he lies decides how long a pack lasts.
    - To close: three minutes each of REST, STAND and light sleep on a
      full pack, off the charger, in one boot; mask that interrupt.

30. **Where the hardware gives out on a low pack.**
    - Gap: nothing has failed for the voltage alone yet; the lowest pack seen is 6.02 V, of the
      first pack; this one was never under 7.4 V (its longest boot, 45, ended at 7.63 at rest). From the
      parts (inference) the board fails near 5.2 V and the Pi under 5.5.
      The board's supply scale is uncalibrated.
    - Why: the rule's floor and every limit rest on it.
    - To close: play down to it; `kilo log battery --write`.

31. **The battery reading rises when the servos go on.**
    - Gap: at 13 of 37 switchings of the first pack's boots, by 230 to 470 mV,
      read before the board scaled the reading by its own supply. Over those
      31 boots what he does explains 11 mV of the 76 the readings stray, and
      standing seems to draw less than limp. The new pack's boots do not show
      it: standing, lying and moving draw the reading down in each. But the
      pack was never under 7.5 V in one that records the scale (boots 44 and
      45, where it never left 1).
    - Why: the battery gate judges this reading.
    - To close: a boot of the new pack played down below 6.5 V, where the
      board's 5 V sags; a voltmeter beside the reading.

33. **A new battery pack is known only by `--new-pack BOOT`.**
    - Gap: `[battery.pack]` counts plays by boot number, one count across
      cards (a card write carries it on from `data/`); nothing records a
      pack change, so a new pack counts as the old one until someone runs
      `--new-pack BOOT`.
    - Why: the gate's limits come from this table.
    - To close: waits on the owner's decision. The body in `[[bodies]]` has said
      it since the pack changed (173).

## Not recorded, or not yet seen on Kilo

34. **What Kilo does not record.**
    - Gap: no clock, so a boot no laptop reaches has no date. The board's
      joints come once a second, and are what it drives, not where the
      servos are.
    - Why: a later model cannot be fitted to what was never kept.
    - To close: the laptop's clock logged on connect. (The joints at every
      tick come out of the board's code run over the recording:
      `kilo.logs board`.)

35. **Saving during a move has not run on Kilo.**
    - Gap: the card is written from the Pi's second core; on Kilo its
      speed and any late pose are unmeasured.
    - Why: the last second before a power cut is the one the low-pack probe
      needs.
    - To close: a boot with walks and tricks; `card_calls` 0 during moves,
      `unsaved_max_s` about 1, no POSE underrun.

36. **The idle layer with no posture held.**
    - Gap: after a refused play it goes by the state estimate; not seen on
      Kilo.
    - Why: moves would start from a wrong posture.
    - To close: a random-mode run with a refused play.

## The architecture

Where the code is not yet one path, one model and one stream.

39. **The board's own posture changes are not watched.**
    - Gap: into the calibration pose, the rest before a restart, the
      self-measurement's stance and its stand at the end, the board moves him
      by itself. The model follows each as it goes and the check's finding is
      recorded (`CHECK`), but nothing compares him with it, the board has no
      support to balance through, and a finding refuses nothing. Where nothing
      says how his joints are as it begins (woken from `LIMP`, the
      self-measurement's stand out of its stream), not even that.
    - Why: a move that tips him there is seen only afterwards.
    - To close: these postures through the planner, streamed like any move,
      where the board takes a stream (not into or out of the calibration
      pose); it changes how he gets there, so the owner's yes.

42. **Python still computes what the mind should.**
    - Gap: the laptop's Python that works things out and does not only ask,
      tabulate and draw. The trick recordings' reader (`logs/trickrec.py`)
      works out the keyframes' times (the library has them:
      `record/plays.h` played_frames). `logs/lowpack.py`: the signs of a
      failing pack and what played then (what they say together is
      `learn/low.h`). `logs/battery.py`
      `_phases`: what each part of a play drew; `again`, `refloor` and
      `card_reset`: the table carried over. `logs/learning.py`: the learning stages are called from it, and their rows
      are its JSON; which are due, what their evidence allows and every score is the
      library's (`learn/stages.h`, `evidence.h`, `score.h`). `logs/plan.py`
      `answered`: whether a recording answers a measurement. `logs/flight.py` `boots`: a boot's blocks joined from its files
      (once, for every tool). `measure/score.py`: where a walk's keys have him (`plan`). `measure/calib.py`: what a fit
      proposes (the twist and the give as the legs' numbers), the made-up run.
      `logs/walks.py`: which mind walked him, beside the library's `clocked`;
      `live_model`, the travel numbers set by name. `logs/walkrec.py`
      `tick_table`: the error and the lead of a tick. `measure/hold.py`,
      `measure/scale.py`, and the readings of a move (`tricks/model.py`,
      `tricks/righting.py`, `logs/errors.py`). `calibration.py` types the
      remote's and the gaits' speeds.
      The compiler checks the library's structs as
      Python reads them (`core/header.py`), not its calls' arguments.
    - Why: each change is made twice or the copy goes stale, and an
      estimator in Python cannot run on Kilo.
    - To close: each through the kernel's code (`tools/kilo/core/`); the
      copies deleted; the speeds from the spec.

43. **The body's numbers were fitted without saying how well they predict.**
    - Gap: `kilo model fit --apply` writes no evidence with what it sets (`[learning]`
      `body_fit`: the centre of mass, the servos' answer and give, what the sensor reads
      level, the two signs). The refresh scores them on the dynamics (`body_told`,
      `python -m kilo.logs scores`), but only two boots of the body he has hold a
      walk or a play it can replay, which is too few to say (4.27 deg off
      with the model's numbers, 4.21 to 4.27 with any other value of one of them).
      The trot's rock is learned with its residual now (1.33 deg on a boot left
      out, 1.73 with no extra time).
    - Why: a number can get better for the newest run and worse for the
      rest, unseen.
    - To close: walks and plays of this body in three boots or more (`walks_of_this_body`
      in the plan); the command writes the row `body_told` gives.

44. **Body numbers typed outside the spec.**
    - Gap: `kilo.measure.hold`'s STAND has the knees' signs reversed
      against the spec's; numbers derived from model numbers escape the
      one-model test's scan.
    - Why: the study starts from a pose he does not stand in.
    - To close: the study starts from the spec's STAND.

45. **Fixtures that repeat the recordings; sound never heard.**
    - Gap: hand-made fixtures repeat boots now in `data/`; the sound
      system has never played on Kilo (a speaker is to be fitted).
    - Why: two sources for what happened; sound untested on him.
    - To close: fixtures read from `data/`; one sound checked on Kilo once
      the speaker is in.

46. **The board solves legs the mind also solves.**
    - Gap: about 1.2 KB of its flash (26.3 of 30.7 KB used) is a second leg
      solver: a foot as two angles (`solve`, 442 bytes; `ik_fk`, 296) and the
      ground under a foot that settles (`ground_plane`, 478). It serves a
      walk's keys, whose legs are feet; STANCE; and the correction on the hind
      legs.
    - Why: two solvers must agree. No board feature waits for the room.
    - To close: the mind would send a walk as joint angles, and the board
      would need another way to put its correction into them: today a foot
      off the ground gives up its share of it over four ticks and the
      others carry the rest through the leg's length. That changes what the
      servos do in every walk, so it is not a clean-up: it needs the walk's
      dynamics compared both ways, and the owner's yes.

67. **The filter still stands between a dip and the limits of the oldest boots.**
    - Gap: every limit read from boots before 44 has its true voltage from
      undoing the board's filter by its slope, not from the raw samples
      (`BATTERY_RAW`). In boots 44 and 45, which have both, the two agree
      within 7 mV on the lowest voltage (7543 undone, 7550 sampled; 8263 and
      8267), and the board's code over the samples gives each of the 8534
      reported readings exactly. The replay takes the spec's scale for the one
      stored on the board, which nothing records. The mind acts on the
      smoothed reading (`BATTERY_MV`).
    - Why: the filter lags a dip by a second and a half, and every limit
      rests on the dips.
    - To close: the lowest voltages survived read again from samples: a boot
      played down on the new pack.

47. **Kilo's state is held in pieces, and its ideas are defined many times.**
    - Gap: Kilo (`state/kilo.h`) holds his body, his battery, his posture, his
      pose, who has the body and the wish, and a move is planned, sent and
      watched as a row of one structure (`state/moment.h`). Still in pieces:
      the makers of the moves are given Kilo at a moment, but whoever asks gives them
      the posture's by the model, not where he is (item 272); the battery's empty
      mark is still read where no move table is given; the walking bench on
      the Pi has no body to plan on when built in; the tick and the servo's
      response are typed again on the laptop; the board's REST support is its
      own table, not the model's (making it the model's costs board bytes);
      recordings before POSTURE have their start posture guessed from the
      first reading.
    - Why: a change misses a copy, parts act on different beliefs, and
      the analysis can mislabel what happened.
    - To close, in order: the laptop's copies reading the recorded posture;
      then item 42.

## The camera

49. **What the camera costs is not measured.**
    - Gap: its current from the pack, and the frames a second the network
      carries while the loop goes on (with pictures coming the loop's longest pass after
      the start was 5.8 ms of 20, boot 51). It runs all the time, in light sleep too.
    - Why: the pack is small, and a late pass is a late pose.
    - To close: `CAMERA_COUNTERS` and the loop's record from a
      boot with it and one without; then decide when it runs.

53. **The camera's picture is as the sensor makes it.**
    - Gap: the white balance is the sensor's own and is not recorded (the exposure and the gain are the
      mind's, items 639 to 641); the colours are not corrected; the
      time of a frame has not been compared with the body's readings.
    - Why: code that sees needs to know the light and where he was looking.
    - To close: when the first use of the pictures says what it needs.

54. **A camera that hangs its bus could stop the boot.**
    - Gap: the start uses Circle's I2C calls, which have no timeout (reading and writing
      the sensor's registers afterwards has its own, `CKiloCamera::Transfer`). The start looks first
      whether the lines idle high and sends nothing if they do not, but a
      line that is pulled low in the middle of a transfer would hold it.
    - Why: a camera must never keep Kilo from starting.
    - To close: transfers of our own with a limit, or a timeout in the
      driver.

71. **The picture's motion has not been held against the gyro or the head on Kilo.**
    - Gap: the check is there (`SIGHT_EXPECTED`, `SIGHT_RESIDUAL`), and one
      boot has fed it (51: 9623 motions). The turn about the optical axis is judged; the
      shift is held to the lens's length and not judged until that is measured (72). What it finds is
      reported (`kilo.logs.sources`) and nothing on Kilo acts on it.
    - Why: a thing that fills most of the picture and moves by itself, and a
      texture that repeats further apart than the search range, look like his
      own motion to the picture alone; and the picture is what can show the
      gyro's drift.
    - To close: what `kilo.logs.sources` finds of boot 51 and of one more; then motions that disagree are not used as his own.

72. **The lens, where the camera sits and its delay are not measured.**
    - Gap: the lens's length is its maker's (`[model.camera]` focal: 52.9
      degrees across); that it bends nothing, meets the picture in its
      middle and looks straight ahead from beside his right ear is chosen, and how
      long after the light a frame's time stamp comes is unknown
      (`[sources.camera]` lag_ms 0). The neck's fit (`kilo.logs neck`) tells the
      lens against the model's from head moves, but only through how much a pan
      rolls the picture: the boots give 0.90 to 1.00 of the model's, each
      +-0.10 or more, which does not tell it from 1. The picture's own motion is the whole
      picture's, not the middle's: a turn moves the edges further, on made
      sweeps 8 % more than the lens's length says (`[loops.neck]` picture_pm).
      The rows are read one after another over 15 ms, so a fast turn also
      skews a picture. Where the lens sits off the neck's axes is item 597,
      which way it looks in the head item 598, the delay item 599.
    - Why: a shift in pixels cannot be compared with a rate in degrees a
      second without them, and every landmark's place rests on them.
    - To close: the head's slow sweep (item 595): by points the lens comes
      apart from the servos' shares; then the centre and the bend from what
      the landmarks miss by, as numbers of the model with their spread.

73. **The picture motion's settings are chosen, not measured.**
    - Gap: the search range, the texture a block needs and the marks of
      the quality (`[model.camera_motion]`) are set on made pictures:
      sharp, and moving as one plane. Over boot 44's own pictures the stage
      gives 2902 motions to be used of 3486; in 323 too few blocks agree
      and 172 are too flat, and nothing says which of those were right to
      be refused. Walking forward also widens the picture, which is not
      fitted. With his face's corner hidden, a thing that moves by itself
      over 40 % of the picture can win with some trust (made pictures).
    - Why: a quality that is wrong on his own pictures misleads whatever
      trusts it.
    - To close: the quality set against the residual to the gyro (item 71),
      with `kilo.logs stages --set` over recorded walks and head moves.

50. **The body changed and the learned numbers did not start again.**
    - Gap: a new battery (heavier, further back) and a camera are on him.
      The masses, the centre of mass, and the turning and ground numbers are
      the old body's; only the battery table and the evidence of what he can
      do (`[limits]`) start with the body he has. `[evidence]` says of each learned
      number whose boots it rests on, and what this body's alone say (`now`): the walk's
      numbers rest on none of his boots; the trot turning in place turns 3.8
      deg/s left by the model and 0.2 by his two boots (37, 44). The percent curve, the tired mark and the
      resting curve are the old pack's.
    - Why: every prediction of tipping and load rests on the old body.
    - To close: weigh him and the parts; the self-measurement off the
      charger; every learned number from the plays of this body only
      (`record/reader.h` `body()`); a floor run checked move by move.

51. **He does not know he is on the charger.**
    - Gap: a boot run on the charger reads the charger's voltage, and he
      will move with the charger connected, unless he was told
      (`kilo maintenance on`: he does not move, and the readings teach
      nothing). Nothing senses the charger;
      the pack's voltage at rest can show it (a climb, the ceiling, a
      step with nothing moving), not while he moves and not once the
      charger has finished.
    - Why: such boots would teach the battery table falsely; moving on
      the charger is a risk the owner wants refused.
    - To close: charging as a state of Kilo's battery now, judged only at
      rest from marks measured on this pack and charger; moves refused
      while it holds; its time kept out of the battery learning as
      maintenance is. The recordings made on the charger without
      maintenance (`data/observations/new-battery-and-camera.md`) are
      still read as the pack's own.

55. **Not every source is checked against another, and the owner's reports are not readings.**
    - Gap: each source has its table in the model (`[sources]`), its offset,
      noise and lag measured or said to be unmeasured, and four checks run
      (`cross/checks.h`): the board's clock, its attitude against the gyro and
      the accelerometer, its joints against the keys, the picture against the
      gyro and the head. Unmeasured: the distance sensor's offset and lag, the
      pack's offset, the remote's lag, the Pi's flag's voltage, everything of
      the camera but its clock, and how long from the board's tick to the
      first byte the mind can read (every source on the board shares it). The distance sensor is held against his walk
      only while he judges an approach (`APPROACH`), the pack against
      nothing. What the owner reports is recorded as text and reconciled by
      hand. None of the checks has run on Kilo.
    - Why: a wrong reading cannot be told from a wrong belief.
    - To close: the measurement each `says` names; the owner's reports entered
      as readings with what would confirm each.

56. **Not all that derives a stream is a stage.**
    - Gap: the camera's state is made by a part
      (`[parts]` in `protocol/streams.toml`). The attitude is made in the motion
      sensor's own chip, by its maker's program: its inputs are recorded
      (`IMU_RAW`) and it is checked against them (`TILT_RESIDUAL`), but it
      cannot be run again. Where a stop would take him (`STOP_WAYS`) is worked out
      by the player, its predictions by the stage `move_predict`.
    - Why: a derived value that cannot be derived again cannot be checked.
    - To close: the camera's state made a stage, then in
      `kernel/host/core/replay.h`.

58. **Streams nothing on the laptop reads.**
    - Gap: in `STATS`, `stack_free_min`,
      `i2c_err`, `imu_stale` and `dmp_rate_hz`; `CAMERA` is read by the mind
      alone. The mind does not use `LIMITED`, so a leg cut short in a move is
      seen only on the laptop. What the boot report makes of the other board
      streams (`kilo.logs.board`: requests against answers, the link's delay,
      who held the joints, what the eyes showed) is said, not judged: no
      number of the model says what it should be.
    - Why: a stream nothing reads is a defect: it is unproven, and what it
      could show is missed.
    - To close: a reader for each; the link's delay as a number of the model
      that the report holds each boot against.
      `python -m kilo.streams` marks each stream nothing reads.

59. **Every motion sample at every tick has not run on Kilo.**
    - Gap: the board sends every sample its sensor makes, a tick's together,
      and says when there was none (`IMU_RAW`). By the first boots' measure
      (0.4 ms for 50 bytes, once a second) it costs 0.27 ms of the 20 ms
      tick, and 1.7 of the line's 25 kB a second. The attitude was held
      against TELEMETRY's rates so far, 25 or 50 a second: in a fast roll
      (over 300 deg/s) they are too few, and 5 to 13 degrees stay over.
    - Why: a sum of rates is as good as its samples.
    - To close: the first boot with them: `TICK_LOAD`, the steps' times
      (`kilo.logs boot`, the board's tick), EVENT `TX_DROPPED` none, the run
      card's "ticks without a fresh motion sample" beside `STATS` `imu_stale`,
      and the fast rolls again.

60. **Derived values recorded as readings, and values recorded twice.**
    - Gap: pitch and roll are worked out on the board but are all that is
      kept of what they came from. `REF_*` and `SUPPORT` are worked out
      there from the `POSE` keys and never checked against them; a `POSE`
      is a command (feet or joints) and a prediction (attitude, support) in
      one frame, and `PLAN` repeats the prediction; `POSTURE` and `STATE` copy
      pitch and roll; `PLAY_BEGIN`/`PLAY_END` copy the
      voltage and the mode (and `PLAY_BEGIN` both builds); `LOOP` mixes the loop's timing
      with the link's errors; `PI_POWER` copies an uptime. `STATE` is
      written by no mind. `BOOT.record_save` never varies.
    - Why: two copies can disagree, and a sum hides which part was wrong.
    - To close: each record cut to what its source is the authority on;
      readers relate streams by time.

61. **Some `LOG` lines repeat a record.**
    - Gap: the remote's keys and the board's events are two streams
      (`KEY_PRESS`, `BOARD_EVENT`), and the keys', the guard's and the intents'
      lines that said what a record says are gone. Still said twice: the plays'
      (`tricks/player.cpp`), the state estimate's change (`mind.cpp`), the
      get-up asked and its step begun (`intent/intent.cpp`).
    - Why: two accounts of one thing can differ.
    - To close: those lines go, or are made from their record.

62. **Which picture an exposure belongs to is not measured.**
    - Gap: the model has the sensor's lag now (`[loops.light] lag_pictures`, 2, from memory of what Linux's camera
      stack takes for this sensor), and the loop that sets the camera holds each picture against the setting in force
      by it. No recording says what it is: the sensor's own automatics changed the gain in trains of 6 % steps
      every second picture (boots 51 to 59), which do not show a lag. Reading the registers took 1.02 ms of the 5 ms
      it may (`EXPOSURE` took_us, six registers); writing eight and reading nine is not measured.
    - Why: a brighter picture cannot be told from a brighter room, nor a blur
      put to its shutter time, while the frame is not known. A wrong lag makes the loop slower, not wild (it waits
      for each large step to show), but puts the smear of the pictures at a change to the wrong exposure.
    - To close: item 640.

63. **The reduced picture's size is not set from what was measured.**
    - Gap: the reduced picture's 80x60 was chosen from the card's speed on its bench, not with pictures going to it. (The
      budgets of `reduce`, `self_motion` and `raw_pack` are their worst times in boots 51 and 52, 1.3, 9.5 and 6.0 ms, and
      three tenths more; those of `half`, `points` and `follow` are item 471.)
    - Why: a finer picture may give a better motion, if there is time and room for it.
    - To close: `kilo.logs pictures` for the card, and `loops.sight.picture_bin` 4 if it has
      room for finer pictures and `self_motion` time for them.

64. **A card fetched only over the network fills up.**
    - Gap: `bN.known`, which says what is fetched, is written by `kilo card`
      alone, so after network fetches the mind still counts those boots as
      not fetched and leaves pictures out when they fill the card. A network
      fetch of a boot with pictures is also slow.
    - Why: the server only ever fetches over the network.
    - To close: the fetch tells the mind which boots it has.

75. **Most of the loops' numbers are chosen.**
    - Gap: `python -m kilo.numbers CHOSEN` lists them, each with what would
      measure it. 13 bounds say how they stand to what the loop leaves over
      (`kilo.logs refresh --evidence`), seven waits to how long what they wait for took; nine gains, waits and sway numbers are scored
      by what other values leave (`python -m kilo.logs scores`). Of those: the
      sway's two and the gyro offset's step are as good as any value tried;
      `[loops.percepts]` settle_s leaves a little less at 1.4 s than at 1.0 (8.9
      seconds in a hundred past a tap's bound, not 9.5); the posture's, the look's and
      the trick's wait are no worse at a quarter of their length, so nothing
      recorded shows that they are needed; `[loops.battery]` follow_s and `[loops.walk]`
      error_offset_s leave least at the quickest tried, which their residual cannot
      judge: a pack or an offset that follows at once explains everything and
      predicts nothing. How long the attitude takes to settle has a score and no
      recording to run it on (none has gravity against the attitude in a start's first
      minute). The rest have no score.
    - Why: a wait too long or a gain too low shows only as Kilo being slow
      or unsteady, and nothing points at the number.
    - To close: the hands and knocks from recordings that say them (`python -m
      kilo.logs plan`), so that a wait's residual is his own; those two by how well they
      say the reading some seconds ahead; what acts on him (item 353).

80. **How still a hand can hold him is known from 49 seconds.**
    - Gap: the bounds of `[loops.still]` stand to the gyro's own noise as
      measured there (154 minutes of him lying limp in 29 boots). To a hand
      they stand on ten holds of him limp, 49 s in all, and one of those (boot 43, at
      2634 s) stayed under `floor_dps` for 1.96 s, a hair under the 2 s after
      which he gets up by himself. Whether that was a hand or the floor no
      record says. `floor_drift_deg`, `calm_deg` and `measure_moved_deg`
      are chosen.
    - Why: too loose, he gets up in a hand or learns an offset from a
      turn; too tight, he lies waiting.
    - To close, one recording: he limp (lying, servos off). He is held in both
      hands as still as one can, clear of the floor: a minute on his left side, a
      minute on his back. Then he is laid on the floor the same two ways, a
      minute each. A remote key pressed as each of the four begins marks it
      (C1, which does nothing). Then the longest stretch under `floor_dps` in a
      hand against `[loops.righting]` `lie_ms`, and how far he drifted; the
      floor's two minutes are what it is told from.

81. **The guard allows 50 ms more than his delays, and how old a distance is is not known.**
    - Gap: `[loops.guard] react_margin_ms` stands on top of the delays in the
      model (two readings, the link, the keys already sent, the servos). In the
      five stops in the recordings that say (boots 19, 21, 26, 31, 35) those
      delays cover it: 120 to 140 ms from the first reading under blue to
      the first key a stop could change, against 150. What no recording says
      is how old a distance is when the board takes it, how far he then stood
      from it, and the walk's step at that moment.
    - Why: too long, he stops for what is not in his way; too short, he
      walks into it.
    - To close, one recording: a flat wall or a board as tall as he is, he
      square to it 1.5 m off, his head held straight. He walks at it until the
      guard stops him, at the trot three times and at the walk three times, the
      speed changed once on the way (B7). Each time he has stopped, the distance
      from the front of his sensor to the wall is taped. About two minutes of
      walking. It gives the distance sensor's lag, then the margin 0 or what
      is left over.

83. **Records that hold a copy of the board's reading.**
    - Gap: POSTURE (`pitch`, `roll`, `reflex`) repeats what TELEMETRY
      already records.
    - Why: a record should hold only what its source is the authority on;
      a copy can be mistaken for a second witness.
    - To close: the fields dropped, their readers taking the board's
      frame at the record's time.

102. **The planner takes his legs as alike in length.**
    - Gap: `[model.correction] leg_dz_mm` says the left front and right
      hind legs are 0.34 mm longer than the other two. The replay of
      recordings and the trick dynamics have it; the walk's planner, the
      rest finder and the predictor do not. On the rear-up's stand it
      leans him about 0.6°. The poses held on three feet do not settle it: with
      the legs alike the trick dynamics are 3.06° of roll off them, with the
      0.34 mm 3.01, with four times it 3.23.
    - Why: a lean of his own body is seen as an error of the move.
    - To close: the feet's heights in `planner/model.h` and
      `engine/rest.h` with it; the walks' recorded roll predicted no worse.
      Every key's attitude then changes by up to that much.

131. **What rushes at him is not proven, and not judged while he moves.**
    - Gap: an approach is the range closing faster than his own walk
      explains (`kernel/mind/perception/approach.h`), and nothing is judged
      while his own motion swings the beam over more than
      `[loops.range]` `own_sweep_deg`: half of the recorded time a move
      plays, a seventh of the time he idles. No recording says when
      something did rush at him, so neither the real ones he misses nor the
      detections with nothing there can be counted. The walk's own way is
      taken as all of what his feet push, though the ground gives less.
    - Why: a startle with nothing there, or none when there should be one.
    - To close, one recording of about five minutes: somebody sits 1.5 m in
      front of him with something flat, a book, and pushes it along the floor
      at him to a hand's width, waits five seconds and draws it back, five
      times fast (half a second to a second) and five times slowly (three
      seconds): ten as he stands still, ten in the random mode (A5), five fast
      ones as he walks at it. C1, which does nothing, is pressed as each push
      begins: its time marks it. Then a minute in which people walk past and
      nobody means him. To judge during his
      own turns as well: what stands around him, by direction, so that the
      range at the new direction is predicted too.

140. **The backward walk and the fast trot are the model's worst.**
    - Gap: over the held-out recordings the model is 0.83° rms off Kilo in
      pitch and 1.22° in roll; the physics it replaced was 0.79 and 1.13,
      with a number of its own (the floor's push follows the legs 55 ms
      late) that is not in the model and without which it was 0.89 and
      1.35. Worst are a backward walk of boot 14 (1.3 and 2.1; he tips
      forward on its diagonals, the model backward) and the trots (1.1 and
      1.4). Fitting the servos' lag, give and the centre of mass again
      gains nothing on the held-out recordings; a floor half as stiff and
      twice as damped gains 2 to 3 %, but with many such floors the get-up
      that rights Kilo five times in five fails on the model.
      These are the trick dynamics' figures. The sway he is watched by while
      he walks (`engine/sway.h`, two numbers fitted to every other boot) is
      0.54° rms off in pitch and 1.08 in roll on the boots left out, each
      walk's mean taken off (the feet's attitude alone: 0.62 and 1.42). By
      it the backward walk of boot 21 is among the best (0.45 and 0.64);
      worst in roll are the trot backward (1.4), the crawl (1.2 to 1.3) and the
      trots at 180 and 202 mm/s (1.3), the last worst in pitch too (0.7).
      The boots with the new battery and the camera (36 on) have five
      trots and a crawl.
    - Why: he rocks on two feet in every step of these gaits.
    - To close: item 68, then the contact fitted to the walks and the
      get-ups together.

141. **The paw wash's left paw.**
    - Gap: on the model the hind foot across from the raised left paw comes
      off the floor for up to 0.1 s as the paw goes up, if the centre of
      mass is 4 mm further forward or 3 mm further left than the model's;
      with the right paw it never does. Neither way fits the walks and the
      get-ups, which put it further back or to his right. The two recorded
      washes of this move raise the right paw: he holds it without a rock,
      leaning 1.0 to 1.4° less than the model.
    - Why: a moment on two feet is a moment the balance cannot use.
    - To close: a face wash with the left paw, recorded. If he rocks, the
      owner chooses between leaning further first and always the right paw.

142. **The get-up's throw is stronger in the model.**
    - Gap: the model turns him up to 25 % faster than he turned, and its
      roll through the throw is up to 7.4° rms off his. Over his left the
      model's outcome changes with the length of the dynamics' step.
    - Why: whether a get-up works is decided there.
    - To close: item 68; the servos' speed under load.

144. **The camera's state runs without a budget or a time.**
    - Gap: it is the one part of the mind that makes a stream and is no
      stage (`protocol/streams.toml` `[parts]`). The board's steps have a
      budget and tell their time (`BOARD_TIMES`), but the budgets are chosen,
      shares of the tick, and no boot has told a time yet.
    - Why: a part that runs long delays the loop and nothing says which.
    - To close: the camera's state a stage; the board's budgets set from the
      first boots' longest.

147. **The simulated floor pulls him left half as hard.**
    - Gap: with his right feet hardly gripping, the simulated walk turns
      2.1°/s left; Kilo turns 4.3 (item 16). Whether his grip differs from
      side to side is not measured.
    - Why: the heading hold is tested on less than it has to steer off.
    - To close: item 68, each foot by itself.

149. **One recorded rear-up is far off the model.**
    - Gap: replayed on the dynamics, boot 20's three rear-ups are 6.3 to 6.5° rms off
      Kilo in pitch; the ones made since boot 28 that ran on are 2.0 to 2.8° (boot 51: 2.8 and 2.4).
      Boot 52's four, each ending in a fall, are far off from the stop on: they belong with the falls, not in what the model is
      scored by.
    - Why: `data/model-accuracy.json` has all the rear-ups together (4.8° in pitch), these among them.
    - To close: the cause found in boot 20's plays.

150. **Finished worktrees fill the laptop's disk.**
    - Gap: over 40 worktrees of finished work under `.claude/worktrees/`,
      23 GB.
    - Why: a full disk stops a build or a fetch part way.
    - To close: the main session removes each whose branch is merged.

151. **The self-measurement switches the balance off.**
    - Gap: while he measures himself, all four feet down, the board
      corrects nothing (`kernel/mind/measure/measure.cpp`); it is on again
      at the end, however it ends.
    - Why: balance is to be on whenever something that pushes is on the
      floor. With it on, a hold would measure the joint and the correction
      together.
    - To close: the board's correction, which it reports, taken off each
      hold's reading, and the balance left on. Until then this is the one
      stated exception, and the recording shows it: `SET_BALANCE` off while
      `ACTIVITY` says MEASURE.

162. **Moves too far past what he has done to try.**
    - Gap: boxing, the high five, the hands up and the check-around hold
      their loads for 2 to 6 s, where this body has shown a second at the
      most. They are refused as untested, and nothing he plays lies between,
      so probing never reaches them. The angry pose, the handstand, the hug,
      the play dead and the push-up are refused because the model says he
      tips. `python -m kilo.logs limits` lists them all.
    - Why: a move that always refuses does nothing for him.
    - To close: the owner says for each: a version whose hold starts short and
      grows a quarter of a second a run, a design that loads him less, or
      dropped.

164. **The watch as it is now has judged one run on Kilo.**
    - Gap: in boot 51 it judged 63 plays, and stopped six: the two that fell, the rear-up, which he landed, and
      `come_here` three times, where in the first he was already coming back. Its three stages took 101 us at most.
      Whether those three were needless cannot be told from the recording.
    - Why: a rule that stops good moves, or a path that is not the one the
      laptop makes of the keys, shows only there.
    - To close: `test_the_path_rebuilt_from_the_keys_is_the_one_kilo_made` on boot 51's `PATH` and `WAY`;
      every stop's rule and reading against the laptop's run of the same records (`kilo.logs.stages`); one
      `kilo maintenance on` from standing read in a recording: the run card says when he went limp, `ACTIVITY`
      names nobody else until it is over, and no picture is in it.

165. **A good rear-up comes one reading short of being stopped.**
    - Gap: boot 44's rear-up that played out was past `LOSING` on one
      reading at 2.69 s, 118 % of what it allows, as he came up onto the
      stand; two in a row stop a move. Boot 51's was too, at 2.58 s, 107 %. Boot 52's fourth had one at 2.74 s, was let go on, and went
      over a second later: one reading there tells neither way. Only eight rear-ups have played out,
      so how often two come is not known.
    - Why: a needless stop there spoils the trick.
    - To close: ten more rear-ups on Kilo with their `RESIDUAL`; if two in a
      row come in one that holds, the way he rocks as he arrives goes into
      the model (item 12), not into the band.

166. **What the replay of the recordings does not cover.**
    - Gap: of the 343 recorded plays 80 have no keys (boots 2 to 18), three
      falls among them, and five get-ups do not say what they expected of
      themselves: none can be judged. No recorded get-up was ever stopped by
      its band, so what it catches is tested on readings turned from where he
      lay. The idle layer's moves do not record their frames: the laptop
      takes them from the poses and knows of no way down in them.
    - Why: a change to a rule can go wrong there unseen.
    - To close: the idle layer's plays given a run and their `PLAY_FRAME`s;
      the get-ups from recordings to come.

167. **The rule for a rise that did not come rests on one boot.**
    - Gap: `NOT_UP` stops a move whose frame lifts his front feet when his
      nose is still nearer where it was before that way. In the recordings it
      stops boot 20's three rear-ups, a second before that mind's guard did,
      and none of the others that rose. Boot 21's three were stopped on the
      way up, before it looks. It holds only for the front feet coming up:
      on three feet the attitude does not say whether the paw left the floor
      (item 160).
    - Why: the frames after it, and the support the board balances through,
      take the pose for reached.
    - To close: a rear-up held down by hand once, and the rule read in its
      `JUDGED`; what he stands on, sensed (item 160).

170. **Limits that refuse a move and are chosen.**
    - Gap: these rest on no recording: the room and the topple of a change of posture
      (`[loops.change] margin_mm`, `drop_max_mm`); the rear-up's
      (`[loops.rear_up] side_mm`, `paw_clear_mm`, `head_clear_mm`,
      `back_margin_deg`, and `hold_kgcm` for its crouch and
      stand); what the predictor counts as another stance or a landing
      (`[loops.foresee]`); the face wash's and the pee's
      `margin_mm`. The change of posture's keep a way from being made; the others
      choose the pose that keeps most of them. No move is refused by them.
    - Why: the same doubt as with the servo load: a limit nobody measured,
      taken for a fact.
    - To close: the balance evidence as curves like the servos' (the topple, the
      lean and the room of every recorded play), and these numbers from them.

173. **What he holds rests on few plays of the body he has.**
    - Gap: most moves have none or one play on the body he has (`[[bodies]]` 2, from boot 36), and
      what he holds is told apart by the posture he begins in, so there are fewer of each. One held play
      lets a move play, even where the model says he tips; one failure and one held play refuse it
      (`[loops.evidence]`, one rule for his servos and his balance; a fall and a stop off balance both
      fail). `kilo.logs limits` calls each such move THIN and names his falls on the body before.
      Put to the evidence of the other boots, 9 of 177 plays were judged
      wrongly: 3 that failed were to play, 6 that held were refused (every
      refresh names them). Of 16 plays allowed on one held play he failed in none, of
      16 on two in 2, of 26 on three to nine in 1, of 62 on more in none. The
      boot the body changed is taken from the pack's dip, and the camera may
      have come some boots later. A pack change is still told twice: the body
      in `[[bodies]]`, the battery table by `--new-pack` (`test_data` holds
      them together).
    - Why: a move plays, or does not, by chance.
    - To close: each move three times on this body (`hold_each_move` in the plan of
      measurements, `python -m kilo.logs plan`); `--new-pack` replaced by a
      body that says it has a new pack.

174. **A fall nobody can place.**
    - Gap: a fall is a move's until he has been upright for `settled_ms`
      after it or the next move begins (`kernel/host/core/falls.h`). A hand
      that tips him before then counts against the move, and so does a posture
      the board took him to on the way (boot 8, one idle move).
    - Why: falls refuse moves.
    - To close: the owner's reports of handling (`data/observations/`) with
      a line that gives when he was handled, read by `kilo.logs.limits.shows`. No
      report so far says one. (An idle move's fall counts against no
      move: it has no number in `[designs]`.)

175. **How lively he is at each battery level was taken out unasked.**
    - Gap: he no longer slows down as the pack empties; one tired mark is
      left. The owner has not been asked whether he wants it back.
    - Why: how he behaves is the owner's to decide.
    - To close: ask him.

176. **A board the mind may not drive shows only dark eyes.**
    - Gap: when the board's program is not built from the mind's spec (another protocol, or other tables: HELLO `board_spec`) and
      the flash at the start was refused or failed, he lies still with dark
      eyes. The recording (`FLASH`), `body-result.txt` and `kilo status` say
      why; the person beside him sees nothing, since the mind may not send
      such a board anything, its lights included.
    - Why: he looks broken, or switched off, and the cure is a card or a
      charge.
    - To close: the board's own program shows that nobody has spoken to it
      for some seconds since it started. What it shows is the owner's to
      decide.

190. **What the sway leaves out.**
    - Gap: turning in place at the trot he leans to the outside by about a
      degree (1.2° left turning left, 0.7° right turning right) and reads up
      to 1.6° nose down, which the model has level. The board's correction,
      the feet's slipping and legs that differ are not in it either
      (`engine/sway.h`). Its two numbers are fitted to the body before the new
      battery and the camera but for boots 37 and 44.
    - Why: the watch's room and the lift gate rest on what is left over.
    - To close: walks with the body he has now; then the fit again on every
      other boot, the board's correction as an input, and a leg's own
      spring where the boots left out gain by it.

193. **The lift gate and the early landing count his sway as an error.**
    - Gap: both act on how far he is off the attitude of the plan's feet
      (`engine/sway.h` `walk_lean`), so a rock the model expects can hold a
      lift back. In the recorded crawls 35 of 3100 readings are past the
      gate's 5° by the feet and 8 by the sway; in the trots 32 and 26 of
      8700; past 7° there is no difference; in the walks none is past either.
    - Why: a lift held for nothing breaks the step; one that should be held
      is told from it only by the bound.
    - To close: the owner's yes, for it changes when he waits; then the lean
      made of `RESIDUAL` alone (one term less).

202. **The Pi's planner bench asks the engines, not who has the body.**
    - Gap: `kernel/src/kernel.cpp` runs its bench when the walker and the
      trick player are idle, so also while the self-measurement streams.
    - Why: a late pass there spoils a measurement.
    - To close: it asks the arbiter for nobody (`Owner::card_busy`).

203. **`TURN` and `REQUEST` both say who asked what.**
    - Gap: a request is a `TURN` when the arbiter is asked and a `REQUEST`
      when it is answered; asker, what, check and posture are in both.
    - Why: two copies can disagree.
    - To close: `REQUEST` keeps the answer (reason, words, id) and names its
      turn; its readers take the rest from there.

220. **What the laptop learns is not all in the stream form.**
    - Gap: `kilo log learn` works its tables out of the recordings again and not
      from the rows kept in `data/learned.json`, which have the diagonals, the held
      poses, the charge and the runs of frames, but not a play's margin and load. The
      learning's own numbers can be tried (`kilo.logs refresh --set`), but nobody has
      scored them: whether another step or threshold tells a boot left out better.
    - Why: two ways to one table; a threshold chosen by eye.
    - To close: the plays' margin and load among the rows, the report read from them;
      the residuals of `[evidence]` over a row of values of each threshold.

221. **The model's pack does not know how fast he empties it.**
    - Gap: `PACK_EXPECTED` has what each state draws the reading down, not the
      charge it takes: the model's pack follows the readings over a minute
      ([loops.battery] follow_s), so on this pack it runs 16 mV above them
      limp and 13 on average (40,244 readings of boots 36, 37, 38, 42 and 44;
      22 mV rms, 130 at most).
    - Why: with the fall in it the model says how long a pack lasts.
    - To close: a boot of this pack from full to the low warning, off the
      charger, with each state for some minutes (28 and 29 need the same
      boot); the fall per minute of each state from it beside its sag.

222. **`[loops.fit]` block_pm_scale is from made-up runs.**
    - Gap: with it at 4, 90 numbers fitted to six made-up runs are off by 0.49 of
      their +- (rms) and none by two; 1.9 would fit them. A real run's blocks are less alike
      than a made-up one's.
    - Why: a number is called different from the model's at so many +-: too wide, a
      real difference is missed.
    - To close: the same number fitted from several self-measurements of his, against its
      +- (`kilo model fit --simulate` prints the same for made-up runs).

230. **The Pi hears nothing for seconds at a time.**
    - Gap: in each of boots 35 to 45 the mind's loop stands still once, for
      1.7 to 2.2 s, two to thirteen seconds after its start (`LOOP`
      `period_max`), about when the SD card is first read. (The four later
      silences are known: in boots 39, 40 and 42 a kernel update wrote the card, the
      link paused for it, 2.5 to 2.7 s of writing and 0.8 s of reading back and
      installing; in 19 the way to rest was worked out in one pass of 572 ms, as
      it is no more: a slice a pass. From format 31 on each is a `SILENCE`.) The
      board goes on meanwhile and sends more than the serial line holds: of
      one raw motion sample a second, eight boots lost one to three. At 50 a
      second it will be most of each stretch; the run card counts them
      ("motion samples missed").
    - Why: a stretch of the recording is missing and the board is without the
      mind that long; and a real loss of samples stands beside one that comes
      with every start.
    - To close: the card's mount and first scan on the core that makes the
      saver's other calls (`kernel/mind/record/saver.h`), so the loop goes on;
      the later stretches found in the first recording that has `CARD` and a
      sample at every tick. Closed when no boot has a silence of the board's
      over 100 ms that is not a restart.

240. **The board's settling numbers are chosen, and not tried on his sides.**
    - Gap: `[board_imu]` settled_ticks (10) and settled_most_ticks (10 s) are
      chosen; settled_counts (2 degrees) is held against 8,288 recorded samples
      of him still, of which 39 are over (`python -m kilo.logs sources`,
      gravity). None of them is of him on a side, 2 on his end, 4 on his
      back, 7 leaned over. How the attitude nears level in the first second is in no
      recording beside the accelerometer, which the mind asks for only after
      it.
    - Why: too tight and he waits the whole 10 s when he starts in a hand, too
      wide and the end of the swing is believed.
    - To close: a start with him lying limp on each side, and one on his
      back, left alone for a minute: `SETTLED` says how long it took and what
      was off, and gravity's row of that posture how much room there is.
      `IMU_RAW` with the attitude from the board's first second (the streams
      asked for with the first HELLO), in several boots.
      From before the flag his attitude is believed `[sources.gyro]`
      `attitude_settle_ms` after the board's start, as long as the slowest of
      28 recorded starts took to come within 5 degrees; a flag that ends
      sooner than its swing shows in `TILT_RESIDUAL`.

241. **Between two readings the board's correction is replayed on a guess.**
    - Gap: `TELEMETRY` has the attitude every other tick outside walks; the
      replay of the board (`body/test/board_replay.h`) takes the straight
      line. In boots 32 to 45 that leaves its corrections up to 0.69 degrees
      off in a fast move, and nothing elsewhere.
    - Why: a fault of the board's smaller than that would not show.
    - To close: `TELEMETRY` at every tick while a play runs, as in a walk (1 kB
      a second more).

251. **What comes at him is told by a chosen bound.**
    - Gap: `[loops.range]` `approach_mm_s` is 100, chosen. It is not the
      sensor's noise that decides at it: the sensor repeats the same millimetre,
      and a step of one is 12.5 mm/s. But things that pass his nose and are gone
      do get past it, twice in an hour of him still, and once at 150
      (`approach_hourly_mm_s`), which is worked out and recorded beside it
      (`APPROACH` `hourly`; `kilo.logs stages` lists each approach by both) and
      acts on nothing. Of the 61 approaches in boots 1 to 45 it has 31; 13 of
      the 61 came at 115 mm/s or less.
    - Why: how often he startles at nothing, and whether he does at a slow hand,
      is that number.
    - To close: item 131's recording: how fast what was pushed at him closed, the
      bound set between that and the rest; the owner picks how easily he startles.

260. **A skill's keys and its watch have attitudes from two sets of angles.**
    - Gap: the attitude an original trick's key carries is worked out on its
      angles before they are cut to whole degrees (`Trick.own`); the path the
      watch holds him to is of the whole degrees that are sent. They differ by
      up to 0.3° in the tricks a key plays, 0.4° in scratch.
    - Why: two predictions of one move.
    - To close: the keys carry the path's, and `Trick.own` stays the
      get-up's alone. The board's balance reference moves by as much.

261. **A pass that walks and makes a move ahead has not been seen.**
    - Gap: a slice of `move_make` takes 4.7 ms at worst and one of `move_predict` 4.0 (boot 51,
      each budget a third over that), and the loop's longest pass was 5.8 ms of the tick's 20, 5.4 while he
      walked. Whether a slice and a walk's tick (1.5 ms) ever met in one pass is not known. A stop's
      ways are followed with what each pass has left while the move plays; whether they are done before
      it ends is not looked at.
    - Why: a slice that is slow on the Pi delays the pose feed.
    - To close: the passes of boot 51 and the next with both a `TIMING` of `walk_plan` and of a slice; and
      the plays with no `STOP_WAYS`.

262. **A design number was not raised when its move changed.**
    - Gap: `dig` and `butt_up` were cut to the reach of the left front leg's
      servos after boot 22, and "hi" got the engine's way back after boot 26,
      with their design number still 1. `python -m kilo.logs moves` names the
      three plays. They are of the body he had then, so no limit rests on
      them now; the history (`[limits] plays`) counts "hi"'s two falls of
      boot 26 against the design he has.
      A maker changed from here on without its number fails
      `tools/tests/test_design_numbers.py`, which knows these three.
    - Why: a play's battery and its falls are evidence of the design it had.
    - To close: the change of design said in the table of plays; the numbers
      raised now would throw away the plays of the body he has.

280. **The board's waits and trips are chosen.**
    - Gap: how long the board waits for the link, for a level of the pack, for
      the motion sensor and on its way down (`params`, `[reflex]`,
      `[board_battery]`) was set by hand. `python -m kilo.numbers item 280`
      lists them.
    - Why: one too short lies him down for nothing; one too long leaves him
      driven by a mind that is gone.
    - To close: the longest silence of the link, the longest dip of the pack
      and the longest gap of the sensor over the boots in `data/`, and each
      number set against them.

281. **The stages' budgets are guesses.**
    - Gap: the budgets of three of the mind's stages and of three of the board's steps are set
      from boot 51 (the worst run and three tenths more); the others are
      chosen (`python -m kilo.numbers stages`, `board_stages`), many ten times what they took there
      (`kilo.logs stages` on it). Sight's are item 471.
    - Why: a budget far above the time spent notices nothing, one below it
      drops work.
    - To close: `TIMES` and `BOARD_TIMES` of one more boot of this build, and
      each budget set near the worst seen.

283. **Two ideas of when a foot touches the floor.**
    - Gap: a point touches the floor within 0.5 mm for the rest finder
      (`[loops.foresee] touch_mm`) and within 0.1 for the self-measurement
      (`[loops.measure] touch_mm`), whose keys rest on it. With 0.5 there too, 40 of the
      6331 keys of a measurement change (as a foot leaves the floor or comes
      down): four feet in place of three, and up to 0.4° of the attitude.
    - Why: one of the two is wrong, and nothing says which.
    - To close: the owner's yes to those keys, or a recorded measurement in
      which the edge of a lift shows when the foot leaves the floor.

270. **A play begun with no posture goal latched has not run as it is predicted now.**
    - Gap: such a play (a small move soon after another ended) is predicted
      from the posture he was left in; it was predicted from its first frame
      set down from level. Its keys carry another attitude and other support
      bits for it: the ones the same move has when the goal is latched. One
      recorded play differs much, boot 37's sitting move at 53.9 s: its keys
      said 7.6° of roll on three feet, today's say 0.8° on what the posture
      stands on, and he read 1.2°.
    - Why: the board balances through the support a key gives, about its
      attitude.
    - To close: one sitting small move on Kilo begun with no goal latched:
      the support and the roll of its `POSE` keys against `TELEMETRY`.

272. **A move is made from the posture, not from where he is.**
    - Gap: the makers take Kilo at a moment (`engine/posture.h` `Start`), and
      the request path gives them the posture's own: the head, and whatever he is
      off the posture by, are not in it. The prediction does start from where he is
      (`FORESEE`), so a move's first way is predicted from other joints than it was
      made from.
    - Why: two starts of one move.
    - To close: decided first, as it changes the keys sent: the first way's length and
      staging go by the joint that moves furthest, the head's among them.

300. **Two gaits' own turns tell a new boot nothing.**
    - Gap: put to a boot they were not learned from, the trot's own turn going
      straight (0.0 deg/s) is 1.74 deg/s off and the crawl's (1.0) 1.31, and with
      no number at all it is 1.61 and 1.31 (`[evidence]`): the boots differ among
      themselves by more than any one number says. The walk's (4.3: 2.05 against
      4.61) and the turns in place do tell.
    - Why: the heading hold starts each walk from this number; one that is
      noise bends the first seconds.
    - To close: what makes a boot turn as it does (the floor, the pack, a zero):
      `walks_of_this_body` in the plan of measurements, the floor noted.

301. **What a bound of the touch loop is passed by is not known.**
    - Gap: in the 10 boots of the body he has, in 7969 seconds in which his own
      doing did not move him, 59 are past a tap's `tap_min_deg`, 24 past a startle's
      `startle_deg`, 27 past `pickup_deg` and 37 past `tilt_deg`. No recording says
      in which of them somebody touched him.
    - Why: a tap with nobody there, or none felt.
    - To close: `touched_at_said_times` in the plan of measurements.

310. **His accelerometer's zeros are off, and his attitude with them.**
    - Gap: at rest it has gravity 0.96 g long on his end, 0.975 sitting, 0.989
      level and 1.02 on his back. Zeros of +770 counts along him and -275
      upward (`[sources.gyro]` accel_offset_counts) make it one length in all of
      them. The sensor's processor levels the attitude by the same counts, so
      `TILT_RESIDUAL` cannot see it: the attitude is off by up to 2.8
      degrees of pitch, by an amount that goes with which way up he is.
    - Why: the board balances by that attitude, the watch judges by it, and
      the model's own angles were fitted to it. The error is nearly the same
      in every upright posture (2.4 to 2.9 degrees), so taking it off changes the attitude
      everywhere by about that much and nothing may be changed on one side alone.
    - To close: the zero across him, from him lying still on each side (item
      240's recording; now anything from -100 to 300 counts fits); then the
      zeros into the chip's own registers (`[board_imu]` offsets) in one change
      with the posture attitudes and the sensor's mounting in the model, which
      have that tilt in them. For the mind the attitude of a reading is one
      function (`state/reading.h` `attitude_of`), which the percepts, the
      stillness, the estimate, the watch and a move's start read; the walk's lean
      (`engine/sway.cpp`), the get-up's gate, the self-measurement and the
      learning still take the reading's fields.

302. **The run card's battery bound holds for boots he lies in, not for one full of moves.**
    - Gap: `[loops.card]` pack_off_mv (100 mV) was set on the boots the pack's model
      was fitted to. With what each state draws fitted without the boot it is put to, no
      reading of nine of the ten boots of this pack is past it (93 mV at most, boot
      37); of boot 44, the one full of tricks, 56 of 6069 are (145 at most, at 177 s),
      22 with the boot in the fit. `kilo.logs refresh --evidence` counts them.
    - Why: a run of tricks lists a healthy pack as off the model.
    - To close: a draw for each move in place of one for them all
      (`PLAY_DRAWS` has each move's dip): then the bound again, held out.

290. **Beyond a side, the model's way there goes through his nose.**
    - Gap: TELEMETRY's pitch is reflected once he is upside down, so the way of
      a get-up from his back runs from a pitch near 180 to one near 0. The watch
      (`watch/stages.cpp` `path_at`, and the servos' answer in `expect`) takes the
      straight line, through a pitch of 90 he never has: the recorded get-ups
      (`pop`, boots 26, 28 and 44) read up to 94 degrees off in pitch there. No
      rule judges those moments (`watch_from`, the get-up's own band after the throw).
    - Why: the residual of a throw says nothing of the throw.
    - To close: the way and the servos' answer followed on the attitude with its
      reflection taken off (`util/angle.h`), and put back after.

291. **Near the vertical a small move reads as a large one.**
    - Gap: with his nose straight up or down his roll says little and turns far
      for nothing. `util/angle.h` compares pitch and roll by themselves, so on
      his end he can read as picked up or not calm. `cross/turn.h` `apart()` has
      it right, by the way up, for small angles.
    - Why: how still he is on his end is not known.
    - To close: the percepts' and the stillness's bounds held against the angle
      between the two ways up; it changes them a little everywhere, so over all
      the recordings first.

292. **The board in the mind's image is this source's, not the one on him.**
    - Gap: where his head is comes from the board's code as it is here
      (`state/board_head.cpp`). A board flashed with an older build may differ.
      `JOINTS_RESIDUAL` says so: over 1896 joints of boots 32 to 44 it is 0 in
      most, over 1 degree in 6, each while the head moved (the tick a SET_HEAD
      arrived in). The mind's copy also runs on the spec's params, and not on
      those the board says it has (`PARAM_VALUE`: `body_reading.cpp` warns of one
      that is another, and the copy goes on with the spec's). That the arithmetic is the same is shown for whole numbers as the Pi
      has them (32-bit, long too; short enums): the same source built so gives
      every joint, correction, count and head angle to the bit over the 436,475
      ticks of boots 32 to 45 (`kernel/host/test.sh board_arith`), and the
      laptop's build matches what the board's own chip reported (`kilo.logs
      board`). Not shown: the Pi compiler's own output, which has not run on
      these inputs; it is another version of the same compiler.
    - Why: a wrong head puts the floor where something is, or the other way.
    - To close: mind and board of one build on Kilo (`kilo update` sees to it), then
      its `JOINTS_RESIDUAL` of the first run with the head moving: 0 says all of it.

293. **A move refused because the one before it still plays has no code.**
    - Gap: the makers refuse to write over what the player plays
      (`engine/maker.cpp` `start`) before they ask for it, so no `MADE` says so:
      the `REQUEST` is refused for `MODEL`, with the sentence beside it.
    - Why: it reads as if the model had refused the move.
    - To close: the reason HELD for it, once it is looked at which signal and which
      second try of the random mode go by the reason.

320. **A bound of the watch must not be set from the plays it calls held.**
    - Gap: whether a recorded play "held" is judged by today's watch, so by
      `[loops.watch]`. The generator refuses a learning stage that would set
      one of those numbers from what was judged by them (`goes_by` in
      `[learning]`). A person who sets `losing_band_deg` from "the plays that
      held" closes the same circle by hand, and its comment rests on them.
    - Why: a bound that moves the plays it is judged by proves itself right.
    - To close: what a play did said without the watch: he fell, or he came to
      rest in its end posture without a stop, from the board's events and
      the attitude after its end; the bounds scored on that.

321. **What he does when his motion sensor fails has only been tried on made-up failures.**
    - Gap: no recording has the board's `IMU_FAULT`. On the virtual board, whose code
      is the board's, he stops and lies down in 2.3 to 4.1 s (held to `[loops.readers]` `sensor_down_s`), unwatched, without balance and
      without a fall reflex; the board takes 0.2 s to say it (10 ticks
      without a sample), and until then the last attitude is believed. Lying in
      REST his servos hold him, and the sensor is started again only once he is
      limp: 3 s after A7, light sleep's idle time later, or by maintenance (each tried there). While a laptop
      holds him, or C7, his own way down is refused and he stands without
      balance until they let go.
    - Why: a fall on the way down is not felt by anybody.
    - To close: the first recording that has one (the run card's "gyro
      faults" and "blind ways down"): how long it took, how he lay, whether the sensor came back, and how long
      its start took (limp to `IMU_OK`: the virtual board takes a guess, 0.3 s).

322. **Some log lines still stand beside a record.**
    - Gap: the lines of the battery, the Pi's supply, the camera and the card
      say what a record says and something more (the pack's voltage and
      what played then).
    - Why: two places to look, and one of them is not data.
    - To close: what only the line has, in the record; then the line goes.

330. **On four feet he reads up to a degree off the model to his right.**
    - Gap: standing still in STAND within a play he reads 0.8° of roll less than the model
      (28 stretches), by boot from +0.2 (37) to -1.3 (26, 32), -0.2 in 51, and not more or less with the date.
      `imu_roll_deg` (0.5) is fitted to the walks. Seated it is the same (-0.1 to -1.9).
    - Why: it is in every residual of a play, and was taken for a lean on three feet.
    - To close: the stand's own roll, each boot, as the offset of the source (`[sources]`), if
      it holds through a boot; a spirit level on him once says how much of it is the sensor.

331. **A servo may stop short of a small step under load.**
    - Gap: the model has each joint arrive where it is sent, less the give. "hi" reads as if
      the left hind shoulder never went its last 7° (item 160), the pee from sitting (item 332)
      as if it stopped 3° short. No other held pose shows it.
    - Why: a small correction of the board's on a loaded leg would do nothing.
    - To close: each shoulder sent 2, 4 and 7° from rest with him standing on it, both ways, the
      attitude read: a step the attitude does not follow is the dead band.

332. **The pee from sitting puts him over his right hind corner, and the dynamics have him stay up.**
    - Gap: in its three older plays (boots 20 and 21, an older design) he sat back as the
      hind leg went up, to 21 to 23° nose up and 14 to 24° onto his right; the dynamics end 16°
      nose down and 15 onto his left, 24 and 20° rms off. The design with the lean (boot 51, one play) held
      the leg up steadily, at 2.5° of roll for the model's 5.4 (4.8 on the dynamics), and went over
      as the weight went back: -13.4° for +1.2. What the readings say of it: with the four feet down in
      the lean he read 3.9 to 4.2° before the leg went up; the foot came down on time (a jolt at 4.60 s of
      the play, the dynamics' 4.64 to 4.70), the keys were the same lean again, and he read 2.6 to 2.4°, as with it in
      the air: the leg took nothing back. The load is not it: the most the move asks of a servo is
      0.48 kg cm (the 1.43 of that boot is the rear-up's). The dynamics fall in none of their 20 bodies, nor with any leg
      servo 12° off, that leg up to 10 times as soft, or no grip. They come nearest, 4.6 to 4.9 s, with that leg's
      servos 100 ms or more late (0.2° rms for 2.6), but he goes on faster than any of them.
      The weight went back at 4.68 s, when the dynamics have nothing on that foot yet; from design 2 the lean is
      held 0.2 s there, and they have 76 g on it. With the servos 300 ms late that leaves him at worst 1.5° to his right for 4.3.
    - Why: the model says a move holds that did not; whether the hold is enough only he can show. Design 2 starts with
      no plays, so the fall of design 1 does not refuse it.
    - To close: item 331; three plays of design 2 on something soft, filmed from his right hind side
      (`data/plan.toml` `seated_pee_filmed`). If he reads the roll of the leg in the air after the hold again, the
      weight is to wait for the roll of the four feet and not for a time.

333. **The predictor and the dynamics differ on the way between poses.**
    - Gap: both start from the same moment and say him at each frame's end. Where a pose is
      held they are within 2.6° in the moves that keep him on his feet; at a frame that goes
      straight on they are up to 22° of pitch apart ("hands up", 11 in boxing and the high five),
      for the dynamics have the servos' lag and his momentum. What he
      is sent and judged by is the predictor's (the watch puts the servos' answer in itself). Of the
      plays the dynamics are the nearer (`kilo model score`: butt up 0.7° against 4.7 of the
      keys' own attitudes, scratch 0.9 against 3.4, the kick 0.8 against 2.4), but "hi".
    - Why: two pictures of one move; the keys' attitude is what the board balances to.
    - To close: the owner's yes to keys and verdicts made by the dynamics, once their cost on the
      Pi is known: they are in double precision and 80 steps a tick, the laptop's only.

334. **The walk's sway, the predictor and the dynamics have a leg give three ways.**
    - Gap: the sway (`engine/sway.cpp`) has springs under the feet (`[model.sway]`), the
      dynamics a give in each joint and a stiff floor (`[model.contact]`, `sag_deg_per_kg_cm`),
      the predictor none. Over the same walks the sway leaves what item 140 says, the
      dynamics 1.1° of pitch and 1.4 of roll in the trot (`kilo model score`).
      Where the trot lands is the sway's too.
    - Why: a number learned for one does not reach the others.
    - To close: the sway's springs worked out of the joints' give, and the walks' residual no worse.

350. **He sits a degree and a half to his right of the model.**
    - Gap: over 28 holds in 8 boots he reads -1.0 degrees of roll sitting, the board's correction
      taken off, where `[[postures]]` has +0.5; standing -0.1 for +0.5 (18 holds, 8 boots).
      Chosen without a boot the recordings' numbers tell that boot better than the
      model's: 0.78 degrees off for 1.68, and 0.39 for 0.66 (`postures_told`). The
      pitch of both is right within what a boot differs. With item 330 the same side.
    - Why: the estimate, the touch and the balance's reference go by it.
    - To close: with items 1 and 330: what makes him lean, not the two numbers alone.

351. **How fast each state empties the pack tells a new boot nothing.**
    - Gap: the falls fitted to nine boots of this pack leave 79.8 mV of the tenth's rested
      readings, a pack that does not fall at all 47.5 (`charge_told`). The widest boot goes over 232
      of the curve's 1800 mV.
    - Why: how long a pack lasts cannot be said; `[battery]` curve_mv stays an estimate.
    - To close: the boot of item 221, from full to the low warning.

352. **The voltage does not say when something fails.**
    - Gap: each of the 4 failures recorded on a low pack (`[battery.bounds]`) came at a voltage another boot
      went under unharmed.
    - Why: the floor of the move rule is a voltage. No kind raises it now.
    - To close: the failures against the load at that moment (`PLAY_DRAWS` phases), once there are more.

353. **A gain that acts on him has no score.**
    - Gap: the heading hold's speed, damping and trim, the walk's gate and catch and the board's balance change
      where he goes, so a recording cannot say what another value would have done. No recording has a walk's
      own asks yet (`WALK_ASK`: the first walk of this build), from which its stages can be run again.
    - Why: they were tuned by eye.
    - To close: the recorded walks started on the one dynamics (`kernel/mind/sim/`) with the mind's stages in the
      loop, first shown to repeat what was recorded, then with other values.

354. **A change of the mind's code learns everything again.**
    - Gap: a learning stage's code is all the C++ its calls include, most of the mind, so a change of any of it
      runs every stage over every boot: about four minutes of one core, of which the scores are more than half.
    - Why: `test_data_is_refreshed` runs it.
    - To close: the library's calls split so that a stage includes what it uses (`core/recording.h`'s `makes` brings
      in the engine).

340. **How long a key waits, and how often a flash is sent again, are chosen.**
    - Gap: the remote's waits (`[loops.remote]`) and the eyes' repeat
      (`[loops.eyes] repeat_ms`, `repeats`) were set by hand.
    - Why: a wait too short fails a key that was on its way; one too long leaves
      whoever pressed it with nothing.
    - To close: the plan's `up_and_down`, `gets_up_by_himself` and `eyes_filmed`;
      `python -m kilo.logs refresh --evidence` has how long a stopped move took
      to end (`waits_told`), and wants the same of the others.

341. **The main loop's own waits and the link's are chosen.**
    - Gap: `[loops.mind]`, `[loops.link]` and `[loops.feed] joints_div`.
      Over boots 1 to 45 the mind was silent to a board it heard for longer than
      the board waits (`WD_STOP_MS`, 500 ms) 68 times: 64 in a boot's first 20 s,
      four later (b19 at 274 s, 0.6 s; b39 at 3187 s, b40 at 103 s and b42 at 219 s,
      3.4 to 3.6 s): a kernel update's card writes in the last three, a move
      worked out in one pass in the first (item 230).
    - Why: as 280, from the mind's side.
    - To close: the plan's `started_again`; the longest gap of each over the
      recorded boots, as `waits_told` has it of the answers to HELLO_REQ and
      SET_STREAM.

342. **What a report calls a surprise is chosen.**
    - Gap: `[loops.readers]`, what the laptop's reports of errors, held postures
      and low packs count as what.
    - Why: a report that lists too much is not read; one that lists too little
      hides a finding.
    - To close: the reports of the recorded boots made with one boot left out.

343. **Some numbers about Kilo are still typed in the code.**
    - Gap: `python -m kilo.typed --owed` lists them: the shake at the end of a
      stretch, the moods he wakes with, the shape of his head in the get-up and
      the dynamics, half the tail's stiffness, some waits of the learning. The
      scan (`python -m kilo.typed`, a test) keeps new ones out, but cannot see a
      whole number handed to a call or in a written-out table: the lengths of
      the face wash's, the pee's and the self-measurement's own frames are
      such, and the search grids of the rear-up.
    - Why: they have no standing, so the count says more is known than is.
    - To close: each into its table of the spec, off the list.

345. **The planned runs record what most chosen numbers need, and nothing works it out.**
    - Gap: of 699 chosen numbers 381 wait for a score over what a planned run records
      (`python -m kilo.numbers`; `records` in `data/plan.toml`). 17 of them have
      something from the recordings: six a score (`gains_told`), eleven how the bound
      or the wait stands to what it is held to (`bounds_told`, `waits_told`). None of the
      get-up's, the gaits' or the balance's has.
    - Why: a run by itself sets none of them.
    - To close: a row of `kSubjects` (`kernel/host/core/learn_score.cpp`) for each number with
      a residual of its own; what acts on him by item 353.

346. **What a source is off by and how noisy it is, no code goes by.**
    - Gap: nine of `[sources]` (the gyro's, the range's, the pack's, the board
      clock's and the camera's `offset_*` and `noise_*`) are measured and read by
      nothing but the account of the model.
    - Why: a number nothing reads cannot be found wrong by what it does.
    - To close: the checks (`cross/checks.h`) say a source is off by its own noise
      in place of the bounds typed for each pair (`[loops.cross]`).

370. **On his hind feet and tail he leans to another side than the dynamics have him, boot 34's rear-up most plainly.**
    - Gap: replayed on the dynamics boot 34's rear-up (run 2) is 5.3° rms off in roll and 2.2 in pitch; what the
      keys say of it is 3.2 off in roll, so the dynamics make it worse. Until he is up they agree to half a degree; on the
      stand he reads 3 to 10° less roll than they have, growing for three seconds, and down again they
      agree. Boot 51 has both sides with the same keys: 3 to 4° to his right in one play, 4 to 5 to his left in the next, where
      the keys have 0.5, each held from the first second on the stand to the last (4.7 and 5.3° rms off in roll on the dynamics).
      Boot 52's fourth, the only one of its four that stood, leaned 5 to 7° to his right from the first moment on. So it is in boot 44's (run 4: 7 to 9° less); in boots 31 and 32 he reads 4 to 6 more, in 35 and 37
      they are within 2.
    - Why: which side he leans to on the tripod is what the rear-up falls by, and the dynamics cannot
      say it. All the rear-ups together are 9° rms off in roll, 8 by the keys.
    - To close: ten rear-ups (`data/plan.toml` `ten_rear_ups`) filmed from behind: whether the side changes from
      play to play with the same keys; then where the tail tip lands put to the replay.

371. **A trick that is not made ahead starts seconds after its key.**
    - Gap: measured in boot 51, from `MAKE`: `come_here` 1.7 s, handshake 1.4, scratch and kick 0.6, "hi" sitting, table and
      the rear-up 0.2; from the key, with what he was doing ended first, up to 2.9 s. The laptop's times scaled to the Pi (`loops.mind.slice_steps`, one live reading) put
      the making of "hi" from standing and its check at 3.0 s, `butt_up` sitting at 3.0,
      `cheers` sitting at 2.5, `come_here` at 2.0 to 2.2, the rest under 1.6. Only the
      ways between postures and the stretch are made ahead.
    - Why: whoever pressed the key does not know whether it was heard.
    - To close: what the search repeats, or the tricks of the keys made ahead.

372. **By how much the dynamics may get worse at a move is chosen.**
    - Gap: `loops.readers.worse_share` and `worse_deg`: a tenth and 0.05° over what
      `data/model-accuracy.json` has.
    - Why: too tight stops every fit, too wide lets a fault by.
    - To close: the servos fitted without each boot in turn, and each move's rms with it.

373. **The dynamics do not explain several moves, most of them sitting.**
    - Gap: `data/model-accuracy.json` has these far off, ° rms in pitch and roll: the pee sitting (three
      plays, boots 20 and 21) 24.3 and 20.1, `alive_check_around_sit` (one) 15.7 and 1.1,
      `alive_sit` from standing (one) 20.6 and 1.4 (sitting, 48: 3.9 and 2.3), `hi` from sitting (one) 4.1 and 15.2 and from
      standing (four) 1.7 and 8.5, the face wash sitting (three) 5.7 and 5.9, `wave_head` (two) 5.9 and 1.1,
      the righting off his back (three) 6.1 and 20.0, `pop` (one) 4.3 and 80.6. What the keys say is
      nearer in the pee (19 and 13). The rear-ups are items 149 and 370. For these rows the test
      that holds the dynamics to their figures holds nothing that means anything.
    - Why: he fell or was held in them, or the dynamics fall where he did not, or in the get-ups the
      reflection of item 290 is in the figure: nobody has looked.
    - To close: the plays read by half seconds as boot 34's rear-up in item 370, and the owner's
      notes of those boots.

390. **Whether a leg carried cannot be told.**
    - Gap: nothing measures a joint or a foot: `JOINTS` is the angle the board drives, so its residual is 0 for a leg that
      folds, slides or lands badly. The pee's fall in boot 51 and the rear-up's way down (item 23) both come down to it.
      An indirect sign: how far he turns while he pushes up. Over the nine rear-ups of this body the turn and the roll he arrives with go together
      (an analysis' figure, 0.90): 5° and less in those that stood, 6 to 11° to his right in boot 52's four.
    - Why: a fall whose cause cannot be seen comes again.
    - To close: the move filmed from the side of the leg; or a servo that reports its angle; or a contact under each foot.

391. **He does not know that he stands on something with an edge.**
    - Gap: boots 51 and 52 took place on a table (the owner keeps him there and watches him). The distance sensor looks ahead and not down, and nothing else would tell him.
    - Why: a walk or a fall there ends on the floor.
    - To close: the owner picks: he is kept off tables; or he looks down before each walk (the head tilted, the range
      against the floor's, `floor_mm`) and does not walk where the floor is missing.

394. **A stopped play lowers the battery its move needs.**
    - Gap: `come_here` needs 5211 mV by three plays stopped a third of a second in, which drew next to nothing.
      What counts is past the frame of the peak load by the plan, not by what was drawn. Today 6600 mV at rest is asked of every
      move whatever its own number, so nothing goes by it.
    - Why: should that floor come down, the number would let him start on a pack too low.
    - To close: `[battery.pack]` from the plays that ran to their end, or as far as their heaviest frame by the clock.

395. **The rear-up fails more often than it holds.**
    - Gap: of its nine plays on this body he held three, was stopped in one and fell in five (a hard landing is a fall), all four
      of boot 52 among them.
    - Why: item 23's roll on the way down is what fails, and the trick with it.
    - To close: items 23 and 24; `ten_rear_ups` in the plan.

405. **His left front knee ends 13° short of what the original's rest asks.**
    - Gap: its servo ends at -32.3° (its zero, 141), so REST has both front knees at -32 (`[[postures]]` `legs`; taken from the
      servos' zeros): he lies level by the model, 0.5° of roll and 2.1° nose up on the sensor, his weight 34 mm inside the four feet, where the 21 recorded rests read 7.3 to 9.1° onto his right. The
      shoulders end at 62.3 (left front; the walks ask up to 72, cut 1.5 to 3° in boot 51), -90.3, 95 and 91.
    - Why: his chest lies some 4° higher than he was made to, and a later refit changes his rest again.
    - To close: the servo's horn put on again some 13° round and its zero measured: REST follows the new number. Before that, the
      next boot's rests: roll within 2° of level, on four feet, and no "past its travel" event (item 444).

407. **come_here from sitting goes the other way than the model has it.**
    - Gap: three plays (boot 51), each stopped a third of a second in. He goes from 25° nose up to level at 190 to 217° a second and
      over his right, to -9.6, -9.6 and -7.8° at the stop, where the predictor has +3.1 to 4.2; it has no time in it, so no
      momentum. The dynamics have the side and the moment, not the size: -2.9° at 0.24 s and back to +2.4 at 0.36; the same in all 20 bodies.
      He is stood up first now, for a key and the laptop, and the random mode draws it only while he stands (`engine/skill_table.cpp`),
      so this way of it is not played any more; what the model lacks is there for every move that throws him up.
    - Why: the check expects nothing of what the model does not see.
    - To close: the dynamics' roll as he is thrown up against
      recorded ones (boxing, "hands up", item 333), with his weight's place and the legs' give.

408. **How far off his posture he may be to start a move by himself is one posture's own spread.**
    - Gap: `loops.posture` spreads times spread_deg, 3.9°, off the model's attitude: the 171 recorded idle moves begun in their posture were
      all within 3, the one begun in a hand 5.6 to 6.9 off (boot 51). On a floor that slopes more than that he plays nothing by
      himself; a hand that holds him nearer is not seen. The looks of the head go on while he is held.
    - Why: too tight and he sits like a statue on a slope, too wide and he moves in a hand.
    - To close: `POSTURE_ERROR` before each idle move of the next boots, and one boot on a floor whose slope is measured.

409. **The quick stop as it is now has not been seen on Kilo.**
    - Gap: on the model the crawl stands still after 2.2 s in place of 4.1 at 8.9 mm/s, 2.4 for 3.3 at 22.2 and 2.4 for 2.8 at
      27.8 (3.5 s at worst for 4.7), with his weight at least 3 mm inside the feet where it was up to 3.5 mm outside; on the dynamics with the model and
      six wrong ones he is at most 7.0° off the plan for 7.6, and never falls. What is left is the steps home themselves and the levelling. The four recorded in boot 51 took 1.0 to 3.9 s,
      2.6 to 4.7° off in roll at most.
    - Why: a stop that is quicker on the model may rock him more than it says.
    - To close: `WALK_STOP` to `WALK_END` and the roll against the keys' in the next recorded crawls' stops, against boot 51's.

415. **A stop on two feet may still end hard.**
    - Gap: the way down now begins two ticks after a stop, with the balance told the feet he has down (it waited for the last key sent,
      up to 1.04 s, in boot 52's rear-ups; 0.67 s in the pee of boot 51). On the dynamics, the rear-up stopped where boot 52's were (2.72, 2.74, 2.76 and 3.78 s) on 72 bodies (hind legs
      softer, weight to his right) ends over sideways in 116 of 288 (124 before), hard on his face in 7 (1 before), on his feet in 165 (163 before): no
      safer to speak of. The dynamics do not fall onto his face where Kilo did, so they cannot say what the freeze did.
      Other ways down, the same stops: the front legs out in 0.16 s with the hind legs as now: none hard on his face, 146 sideways; the front
      legs first and then the hind: none, 168; twice as fast: 83 hard; half as fast: 28 hard, 116 sideways.
    - Why: he is stopped because he is falling, and the way out is made for one who stands.
    - To close: a stop on the hind feet recorded with the way down as it is now; only if he still
      falls, another way down, which shows: none of those tried is better on both counts.

416. **The check of the stops has no time in it.**
    - Gap: it follows the very way the player sends, from half way into each frame and from its end (`engine/stops.h`), and found nothing against
      boot 52's rear-ups before (11 ways, none tips) or now (21, none): the predictor is rigid and at rest, and he was turning at 250° a
      second when stopped. It now follows about twice as many ways, in what the loop has left over: how long that takes on Kilo is not known.
    - Why: it says a stop is safe that is not.
    - To close: the stops on the dynamics, on the laptop, as part of what a move is judged by before it goes onto him.

417. **What a hard landing is rests on six falls of two boots.**
    - Gap: `[loops.landing]`: turning 320° a second and more, then 1.6 g and more. The three onto his face turned at 382 to 407, the most a
      landing he stood through had is 293. The accelerometer ends at 2 g an axis, so how hard is not known past that. It is recorded every tick only since boot 48:
      before, only the gyro can be asked, and it has no other fall forward past 300° a second in boots 1 to 47.
    - Why: a fall not told counts for the move.
    - To close: the next falls and the hardest landings he stands through (`HARD_LANDING`, the run card).

418. **The watch's hold lets the move he is on run to its end.**
    - Gap: HOLD sends no further key, but the one the body has may be a second ahead: he goes on to it and stands still only then.
      The watch's clock knows that. Boot 51 held three plays four times.
    - Why: he is held because he is off the model, and goes on moving.
    - To close: how far he got in the holds recorded; if it matters, the hold taken where he is, as a stop is.

419. **Why he leans to his right as he rears up: a soft right hind leg, or his weight.**
    - Gap: on the dynamics boot 52's four rear-ups are fitted alike by the right hind leg giving half as much again as the left (`servo_give` 1.5) and
      by the centre of mass 8 mm to his right (`com_dy_mm`). Nothing recorded separates them; neither number is changed. Why boot 51, on the same build,
      did not lean so is not known.
    - Why: a new push up has to allow for the one that is true.
    - To close: `data/plan.toml` `hind_legs_give`, and the kitchen scale (item 1).

440. **The trot that lands by the sway has not been walked.**
    - Gap: on the model he then rocks 0.03 to 0.2° rms at every level. The sway leaves most of the recorded rock unexplained
      (item 17), so how much of this he shows is not known.
    - Why: a landing by a prediction that is off lands him off.
    - To close: straight trots at 58, 144 and 202 mm/s, forward and back, ten seconds each; `python -m kilo.logs refresh` then tells
      their tips beside the sway's (`rock_told`).

441. **What the trot's landing costs on the Pi is not measured.**
    - Gap: at each lift `walk_plan` follows the sway over two landings, some 60 of its ticks. The Pi takes 28 us a tick (boot 51, 42 at
      worst), so 1.7 to 2.5 ms once a step, against a budget of 2 ms and a tick of 20.
    - Why: a run over its budget is a `TIMING` record at every step, and time the pose feed does not have.
    - To close: `TIMES` of `walk_plan` in the first recorded trot; the budget set from it.

442. **Three tricks ask more of his servos than anything recorded.**
    - Gap: high five, handstand and push-up are more than a step past what any group of leg servos held on this body
      (`python -m kilo.logs limits`). They play all the same, from the laptop and in the random mode.
    - Why: a servo that stalls draws the pack down and heats up; nobody has seen one of his do it.
    - To close: one play of each: `NOT_UP`, the pack's dip and `load_held` or `load_gave` after it.

443. **In the random mode a trick that begins standing only comes only while he stands.**
    - Gap: the rear-up and come here are not in the draw while he sits, where he is most of the time; they are on keys.
    - Why: they are played less than the draw's weights say.
    - To close: the plays of each trick after some runs of A5; if these two lag, the idle layer asks for the planned stand first.

444. **The level rest has not been seen on Kilo.**
    - Gap: REST with both front knees at what the left one reaches is the model's; the board holds it by the same table (a mind does not
      drive a board that has another: HELLO `board_spec`).
    - Why: the state estimate, light sleep and the way up go by the attitude he has there.
    - To close: the rests of the next boot: roll against the model's, the feet that carry him, and the first way up out of one.

445. **What the check expects has not been scored on a play made under it.**
    - Gap: `CHECK` says how each play is expected to end from host.walk_format 36 on. Of the older recordings only today's word on
      them can be told (`python -m kilo.logs moves`).
    - Why: an expectation nobody scores is a stream nobody judges.
    - To close: the first run with the random mode: the plays by what was expected of each, held and failed.

455. **Where the distance sensor sits in his head, and how wide it hears, is not measured.**
    - Gap: which way its beam goes is now one thing (`state/view.h` sensor_in_body and beam_of: the guard, the grid, the estimator
      and the made rooms ask there, and the beam turns about the neck's tipped axis as the camera does). Its place is still given
      twice: `[model.sensor]` ultrasonic_place_mm (chosen: 38 mm ahead of the neck, level with the axles; how high it is above
      the floor comes from that and his legs' keys, for the guard and the grid alike) and the
      outline's nose (what the walks at a wall are read with, `learn/wall.cpp`). Its cone, 15 degrees off its axis, is chosen, and
      the beam is taken to leave straight along the head: a sensor pitched in the head is not in the model.
    - Why: a range is a point of the map only when it is known from where, which way and how wide the sensor heard it.
    - To close: a ruler from the neck and from the floor to the sensor's front, and a box moved into its beam from the side at 500 mm until it reads;
      then the wall's reading worked out from the one place.

456. **How far the card falls behind in a sight session is not known.**
    - Gap: a session records 1.4 MB a second for `[loops.sight]` session_s. The slowest of 646 card calls of 16 KB in boot 52 took 13 ms, so the
      card may keep up; its bench on another card had 33 ms a call, 0.5 MB a second, and then 55 MB wait at the end and take
      three minutes to go, and a power-off in them loses the end of the recording, the body's records with it. The whole frames give way
      meanwhile, and the others until less than shed_raw_kb waits.
      With sight in use and no session such a card is up to 4 seconds behind (`test_vision` test_card); awake with sight not in
      use, which is how he is unless something asks, 2 at most, as before sight had a working picture.
    - Why: a session is asked for to look at what follows points; a gap in it is what it was to avoid.
    - To close: one session on Kilo: `SHED`, `CARD` and the loop's longest pass in it; then session_s and session_kb from what it shows.

458. **How long the estimator waits for the body is chosen.**
    - Gap: `[loops.sight]` body_wait_ms and body_keep_ms: a picture's tracks wait up to 100 ms for the samples of their moment, which
      come some 5 ms after it; what the body said is kept half a second for a picture still under way on sight's core.
    - Why: too short and a picture is worked out without the turn it was taken in.
    - To close: the estimator's `TIMING` start against `FRAME`, once it runs on Kilo.

459. **Where his own face is in the picture is worked out twice.**
    - Gap: `state/view.h` his_face() for a place, and `self_motion` in whole pixels of its own picture, which its records are made again by
      bit for bit. They are up to a pixel apart.
    - Why: two definitions of one edge drift apart.
    - To close: `self_motion` on his_face(), and MOTION of a boot with pictures compared before and after.

460. **The made scenes leave out what a real room does to a picture.**
    - Gap: no light that changes, no shine, no shadow, no colour, nothing that moves by itself, and a noise nobody has measured; the servos
      follow the keys exactly as late as the model has them, and his feet do not slip but by one share. The distance sensor hears a flat
      face at any angle steeper than one, chosen from the tilt at which it first hears the floor.
    - Why: a stage that is right on them can still be wrong in the owner's room.
    - To close: the noise from two pictures in a row of him still (HALF, a session); a thing that moves in a scene when a stage has to tell one.

470. **The settings of points and follow are chosen on made rooms.**
    - Gap: what makes a corner, the grid, how far a track is looked for, when a match counts and when a look is taken again
      (`[model.points]`, `[model.follow]`) are set on made rooms with exact truth (`kernel/host/tests/test_points.cpp`,
      `test_follow.cpp`): flat faces of random patches, sharp to the pixel. His own pictures have other corners, other noise
      and soft edges. On whole raw frames of his (item 472) the same settings find corners; whether they are followed is not known.
    - Why: a bound that is right for a made wall may drop his real tracks, or keep wrong ones.
    - To close: a sight session (every working picture kept), its pictures through the stages with other values
      (`kilo.logs stages --set`), scored by how long tracks live and by `TRACKS_RESIDUAL`.

471. **The time points and follow take on Kilo is worked out, not measured.**
    - Gap: their budgets are their times on the server over a made walk, times what `self_motion` takes on Kilo over what it
      takes on the server (`kernel/host/tests/bench_points.cpp`: 13 to 19 times, by how busy the server was). So worked out, at worst `half`
      takes 2.6 ms, `points` 6.0 and `follow` 16.3; their budgets are 6, 8 and 20. The Pi's cache and its memory are not the server's, and the
      two stages touch 77 KB a picture where `self_motion` touches 5. With `reduce` (2), `self_motion` (12) and the two
      checks the budgets come to 49 ms of a picture's 61.7, and to 57 in the one picture in 75 that is also packed whole.
      When time is short the stage that could not end before the next picture is left out and says so (`TIMING`): the
      whole frame first, then `follow` (its tracks are carried on by the turn), then `points`. What bounds their work is
      `[model.points]` cells_most and `[model.follow]` tracks_most.
    - Why: sight's stages share one picture's 61.7 ms; one that runs over is left out of the next picture.
    - To close: `TIMING` of `half`, `points` and `follow` in the first boot that runs them (`kilo.logs pictures`), and the
      budgets, `cells_most` and `tracks_most` set from it.

472. **No two working pictures in a row from Kilo exist.**
    - Gap: his recordings hold a whole frame every 5 s and the reduced 80 x 60 pictures, so `follow` has run only on made
      rooms, and across the 5 s between two whole frames. On his own whole frames `points` finds fewer corners than in a
      made room (`python -m kilo.logs corners`): 46 a frame in boot 51 and 41 in boot 52 (the middle frame) where a made room
      gives 110, and 6 in boot 45, whose pictures are dim (a mean brightness of 57 of 255 at most). They are the same
      ones again: of boot 45's 2191 pairs of frames 5 s apart with him still, the middle pair has 83 % of its corners
      within 1.5 px in the other frame and 57 % within half a pixel.
    - Why: the made rooms say the method is right; only his pictures say it sees.
    - To close: the first sight session must show, picture by picture: how many tracks there are standing, panning the head,
      and walking; how long they live; `TRACKS_RESIDUAL` against `MOTION` within the made rooms' 0.3 px of the reduced
      picture; what the gyro's turn leaves (its `turn_x`, `turn_y`: the lens's scale and the camera's delay, both
      unmeasured); and how many pictures are said smeared.

473. **What he sees while he trots has not been seen with the mind setting the camera.**
    - Gap: the sensor's own automatics sat at 14.76 ms indoors (boots 51 to 59, every picture; 15.94 by the line time
      the driver gave). A turn of 60 degrees a second smears the picture 5 px in that time, `follow`'s bound. In boot
      51's walks half the gyro's readings are under 11 degrees a second and nine in ten under 33; in boot 52's trot
      half are over 48. The mind now cuts the exposure to what the fastest turn of the last half second allows and
      raises the gain for it (`[loops.light]`): on made walks no picture is smeared past the bound, and a dim room's
      pictures are then dark and noisy. Not run on Kilo.
    - Why: where he most needs to know how he moves, he sees least.
    - To close: a sight session in a trot with the loop on: the share of pictures said BLURRED and DARK, the tracks a
      picture, `SIGHT_LIGHT`'s exposure and level while he goes.

475. **A track that leaves the picture is a new one when it comes back.**
    - Gap: he rocks, the picture swings by some tens of pixels, and the tracks at its edge end; the same corners begin new
      tracks a quarter of a second later. `follow` carries an unseen track on by the turn for `lost_pictures` only, and
      not past the picture's edge.
    - Why: a point seen over a long time says more of where it is than two seen briefly.
    - To close: tracks carried outside the picture for some pictures and looked for when the turn brings them back, held
      to the made sway's truth; or the back half's landmarks found again by their description.

476. **A corner between a near thing and what is behind it is followed as if it were a point.**
    - Gap: where a box's edge crosses a line of the wall behind, the picture has a corner that is at no one place in the
      room and slides as he walks. On the made walk 8 tracks of 331 went more than 2 px off the point they began on,
      and 65 track-pictures of 15 600 were on a point by then hidden. In the made turn 8 of the 9 wrong tracks were marked as
      moving otherwise than the turn; walking straight, few are.
    - Why: the estimator takes each track for one point of the world.
    - To close: the back half's reprojection residual on the made walk drops them; counted there.

477. **A look is not reshaped as he comes nearer or sees a thing from another side.**
    - Gap: the look is turned by his roll and nothing else. On the made walk 92 % of tracks are within half a pixel
      against 98 % when only the head turns, and a look is taken again when the match falls, each time adding the
      placing's own error.
    - Why: the tracks of near things, which say most of how far he went, are the least exact.
    - To close: the look scaled and slanted by the back half's estimate of where the point is, once there is one.

478. **Nothing learns from TRACKS_RESIDUAL yet.**
    - Gap: `python -m kilo.logs sources` reads it and says where the tracks and `MOTION` disagree. Its `turn_x` and
      `turn_y` hold what the lens's scale and the camera's delay leave, and no learning stage fits either from it.
    - Why: the lens and the delay are what every predicted place goes by.
    - To close: a stage of `[learning]` over a sight session with the head panning: the scale from `turn_*` against the
      turn, the delay as `learn/lag.h` measures the others.

479. **The rows of a picture are of different moments, and follow takes them as one.**
    - Gap: the sensor reads a picture a row at a time over some 15 ms (`[model.camera]` rows_ms, unmeasured), so its top
      is of an earlier moment than its bottom. `follow` predicts every track's place for one moment
      (`[sources.camera]` lag_ms, unmeasured, 0). On made pictures taken a row at a time over 15 ms, the model told the
      delay of the picture's middle, a rocking walk has as many tracks within half a pixel as with all rows at once
      (95 %); how long his own rows take, and how fast he really rocks, is not known.
    - Why: while he turns, a track's place depends on its row.
    - To close: `rows_ms` measured (a sight session with a fast pan: vertical edges lean), then each track predicted for
      its own row's moment.

480. **A picture unsharp for another reason than his turning is not told.**
    - Gap: `points` says BLURRED from the gyro, the head and the exposure. A hand close to the lens, a thing that rushes
      past, or a lens out of focus gives few or no corners and the say is OK.
    - Why: "nothing to see" and "cannot see" ask for different things.
    - To close: the picture's own sharpness (the gradient sums `points` has) beside the gyro's, on recorded pictures of
      both kinds.

481. **When a picture is too dark for points is chosen.**
    - Gap: a picture is too dark when its levels spread over less than `[model.points]` dark_spread times the sensor's
      noise, and a corner needs corner_noise times what that noise alone scores (item 643): both by the model's noise
      at the gain in force, which is measured at one gain only (item 642).
    - Why: corners of noise begin tracks that die at once.
    - To close: items 642 and 643.

485. **The estimator's own numbers are chosen on made rooms.**
    - Gap: every number of `[loops.map]` (how far off a track may be, when a keyframe is taken, how unsure a step leaves him, when a
      landmark is placed, set aside or forgotten) was set on made tracks with exact truth (`kernel/host/tests/test_map.cpp`), where the
      noise is the test's own. No recording holds `TRACKS` yet.
    - Why: a gate too tight throws good tracks away, one too wide lets a moving thing move him; neither shows without real pictures.
    - To close: the first recorded sight session (he stands and looks about, walks 2 m past things, turns on the spot, walks a loop
      back to a mark on the floor); then `SEEN_RESIDUAL`, `STEP_RESIDUAL` and `HEADING_RESIDUAL` with other values (`kilo.logs stages --set`),
      and where he says he ends against the mark.

488. **Back at a place he knows, he does not close the loop.**
    - Gap: round a square of 800 mm and back he is 60 to 110 mm and 1 to 2 degrees off, and says he may be 30 mm off: his error
      lies within three of his own deviations in 84 to 94% of the pictures where it should in all but one in a hundred. The old
      landmarks are found by their looks, but they disagree with the ones he made on the way, are the fewer, and are not believed;
      nothing moves the keyframes between. Small changes of a number change the 100 mm to 20.
    - Why: sure and wrong is the failure the estimator must not have, and a room is a loop.
    - To close: when landmarks of an old keyframe are found and land consistently somewhere else than he holds, the keyframes since
      are moved to fit (each by its share of the difference, weighed by `Key::came`), and the adjustment takes the old keyframe in;
      then the loop's cases hold the end to 20 mm and the coverage to 97%.

489. **Turning on the spot, his heading is the gyro's; and the gyro's offset is estimated twice.**
    - Gap: the camera swings sideways on the neck as he turns, and a drift of the gyro then looks like every landmark being a little
      nearer or further: sight cannot tell them apart, so the drift is not learned while he turns (`drift_turn_dps`) and the landmarks
      made in a turn are 7 to 24% off in distance. Once round he is up to 5 degrees off with a drift of 0.3 deg/s, and says so.
      The gyro's resting offset about up is worked out in two places: the walk's `gyro_offset` between walks (`GYRO_OFFSET`,
      `engine/heading.h`), and the estimator's drift, which begins each boot from the model's `[sources.gyro]` offset_dps. They are
      one quantity and not one definition: see item 500 for what keeps them apart.
    - Why: he turns on the spot often; and two estimates of one thing drift apart.
    - To close: item 500, then `where_now` takes `GYRO_OFFSET` in place of the model's offset and its own drift is what is left
      beyond it; a landmark on the floor given the distance the camera's height says, which a drift cannot move; and item 488
      for the full turn.

490. **How large the map is hangs on marks on the floor, and reads some 2 to 9% large.**
    - Gap: the scale is told by the band of floor landmarks most of the downward-looking ones share (`scale_by_floor`). On made floors
      with marks every 15 cm it ends 2% (the share right) to 9% (the share 30% low) off with 5% claimed; a floor with nothing to see
      on it leaves the distance sensor alone, which tells the scale only from three landmarks at one distance in its beam. The camera's
      height is taken as known to 5% (`height_sd_pct`), and is the model's, not measured (item 72).
    - Why: every real millimetre he says is the map's times this number.
    - To close: the floor's band found as a plane (three numbers) through the landmarks under the horizon in place of a band of
      ratios; the first session on his floor says how many floor landmarks he gets; a walk at a wall from 1.5 m for the sensor.

491. **STEP_RESIDUAL and SEEN_RESIDUAL teach in C++ only: no learning stage is in the table.**
    - Gap: `learn::step_share` (the share of his feet's push he goes: 0.657 where it is 0.644, 0.915 where it is 0.920, on made walks)
      and `learn::lens_wide` (+0.013 for a lens 5% long, -0.008 for the right one) are tested on made runs. Neither is a row of
      `[learning]`: nothing joins a stretch to its gait (`WALK_GOAL`), keeps rows in `data/learned.json`, holds a boot out or tells
      `model.travel.*_ground_frac` and `model.camera.focal` at a refresh. From `HEADING_RESIDUAL` the gyro's drift and from
      `RANGE_MAP_RESIDUAL` the sensor's offset and lag are not worked out at all. The mechanism would take them as it stands (a
      stage over a boot that makes a row a stretch with its gait and a row a boot for the lens; a stage over all boots that
      tells, as `rock_told` does); they were left out of the change that wired the estimator, with no recording of his to run
      them on. `python -m kilo.logs sight` reads all four residuals and says what each left.
    - Why: a residual nothing learns from teaches nobody.
    - To close: once a recording of his holds the streams: `step_shows` and `lens_shows` over a boot, `step_told` and `lens_told`
      over all (told, not written: the wall sets the ground fractions, and the focal length is kept by hand), each with its boots left out. Then
      `protocol/streams.toml` names `learn/sight.cpp` as a reader of them again.

492. **The lens's focal length is told as too long or too short, not by how much.**
    - Gap: `SEEN_RESIDUAL` wide reads a quarter to a half of the lens's error (away from the picture's middle a longer lens moves
      things less than in proportion), and with a lens 5% long he gives landmarks distances while only his head turns, 90% off, and is
      4 degrees off in heading while saying 0.5: a wrong lens makes him sure and wrong. On boot 57 it read -0.48, and that was the
      neck, not the lens: with a neck tipped 48 degrees a pan moves the picture sideways by 0.57 of what an upright one would.
      Until the neck's numbers are in the model (item 595) that residual says nothing of the lens.
    - Why: the focal length is the maker's number (item 72); 5% off is likely. The turning head's pictures say 0.90 to 1.00 of it by
      boot (58, 60, 61), each sure to 0.10 to 0.13 only: not enough to set it by.
    - To close: with the neck learned, the neck's fit by points over a slow sweep (`kilo.logs neck`, "the lens free"), held
      against the estimator run over the same recording with other focal lengths (`kilo.logs scores`' way); the one both agree
      on into `model.camera.focal`, the one number of the lens there is.

493. **The slow side's time grows with the map.**
    - Gap: finding himself again holds every track's look against every placed landmark he does not follow: on the host 0.4 to
      1.2 ms in the middle and 5.8 ms for one run in twenty with some 900 landmarks, on the Pi (18 times slower by the key exchange
      it times) 7 to 21 ms and 100 ms against a budget of 30. A picture's own stage takes 0.08 to 0.17 ms on the host, 1.5 to 3 ms
      on the Pi, against 6. Neither is measured on the Pi.
    - Why: a stage over its budget is left out, and the slow side left out for long leaves the map as the filter made it.
    - To close: the looks held against the landmarks of the nearest keyframes first, a bounded number a run, the rest at the next;
      both stages' `TIMING` from Kilo.

494. **A thing that moved is set aside and not followed.**
    - Gap: a track that misses its landmark eight pictures running while the rest hold is said (`MOVING`) and no landmark is begun
      from it again in this boot; its landmark is forgotten. Nothing follows the tracks set aside as a thing with a place and a speed,
      nothing makes them part of the room again when the thing is put down, and a slow thing (a box pushed 75 mm a second across
      his walk) is told from a near one only after it has dragged the scale by some per cent. The front half's own mark
      (`Tracks::moved`) is not read. In a made room with nothing moving, 5 to 50 still points are set aside in a walk of 2 to 3 m.
    - Why: people and what they carry are most of what happens in a room.
    - To close: a stage that takes `MOVING` and `TRACKS` and holds the tracks that move together as one thing (a place, a size and
      a speed, beside the landmarks in `state/around.h`), carried on between pictures; a thing still for some seconds gives its tracks back; the landmarks
      of a thing that stood still and then moved go together.

495. **The things are not made.**
    - Gap: `state::Around` has where he is, the landmarks, the grid of the floor (`map/grid.h`) and what he would best do next;
      it has no place for things.
    - Why: behaviour asks about things.
    - To close: item 513.

496. **The camera's height is the stand's whenever no key says where his legs are.**
    - Gap: `where_now` works the body's height out of the legs' keys while a stream has them, and takes him to stand otherwise:
      sitting or lying, the camera is held some 40 to 90 mm higher than it is, and every floor landmark tells the scale wrong by as much.
    - Why: he sits and lies most of the time.
    - To close: `POSTURE` as an input of the stage, and the posture's own joints (`engine/posture.h` posture_moment) for the height.

500. **The estimator hears only the body link: not which gait pushes him, nor the gyro's offset the walk has learned.**
    - Gap: the estimator's worker (`map/worker.h`) is told the frames sent to the board and the readings from it, as sight's is
      (`stream/worker.h` heard(), said()). What the loop's own stages make does not reach it: `SWAY` and `WALK_GOAL` (which gait
      pushes: a `POSE` does not say), `GYRO_OFFSET`. So he begins from the middle of the gaits' shares, 0.92 of the push, where the
      walk goes 0.76: on the whole chain (made pictures through both workers, `test_sight`) a walk of 480 mm reads 100 mm long at
      its end, and he says he is that unsure (his error lies within three of his deviations in every picture). In 8 s of the made
      room neither the floor nor the distance sensor told the map's size; in the run that looks aside while walking they did, and
      he was 18 to 37 mm off.
    - Why: his steps are the first thing that says how far he went; a fifth off is more than sight should have to take back.
    - To close: a third thing a worker of sight is told, in time order with the other two: the small records of the loop's stages
      that a stage of it names as inputs (`SWAY`, `GYRO_OFFSET`), from the recorder on Kilo and from the recording on the laptop;
      `where_now` then takes the walk's own travel in place of the feet's push by a share. Before that: a made walk long enough
      for the floor to tell the size, to see what is left.

501. **A boot that began with the card's map is gone over again only with the map as it was backed up before it.**
    - Gap: the map is no part of a recording (it is of the rooms he lives in and never goes into the repository), so
      `kilo.logs stages` gives a boot that began with one (`MAP_FILE` LOADED) the same records only with `--map FILE`, the backup
      a fetch made after the boot before (`~/kilo-logs/maps/map-after-bN-CRC.kmap`). Two boots with no fetch between them leave
      no backup of the map the second began with; `stages` then counts the records and does not hold them against each other.
    - Why: what cannot be gone over again cannot be tried with other numbers.
    - To close: the map he loaded recorded with the boot through the filter of what is private (its bytes to the store outside the
      repository, a digest in the repository), or the card keeping the file of each boot's start until it is fetched.

502. **The map on the card has not run on Kilo.**
    - Gap: the file (`map/store.h`: 64 keyframes and 2048 landmarks are 290 KB at most; 8 keyframes and 163 landmarks of a made
      walk were 29 KB) is read at the start in quiet passes of the loop, 4 KB a pass, and written by the card's core after a
      keyframe, at most every `[loops.map]` save_every_s (30, CHOSEN), and when he goes limp or into maintenance. None of the
      times is measured: the read at the start (no picture is taken before it is over), the save beside the recordings', and a power cut in the
      middle of it (tested on a made card: with the old one still there that is loaded; with only the whole new one, that is). While he has not found himself in a
      loaded map the slow side holds every track's look against every landmark's each picture: about 30 to 60 ms on the Pi by
      the count, against its budget of 30, so it runs every other picture then; and so it does whenever what he follows has held him
      for less than `adrift_seek_s` (`Estimate::held_lately`), which in the made rooms is often.
    - Why: a start that waits on the card, or a save that holds up the recordings, would show only on Kilo.
    - To close: the first boots with a card that has a map: `MAP_FILE`, `CARD` and `TIMING` of `map_adjust` in them.

503. **He finds himself in the card's map from the first picture whose looks agree, however few.**
    - Gap: on the made restart (`test_sight`: a second boot 250 mm on and 12 degrees round from where the first began) he was found
      at the third picture, from 14 looks, 760 mm from where he then turned out to be, and said so (218 mm of deviation); two
      pictures later 119 old landmarks held and he was 20 mm off, which is the first boot's own error. The piece of map he made
      before he was found is let go, not joined. A place that looks like another (two alike corners of a room) would put him in
      the wrong one, and nothing but more landmarks failing to hold would take him out; a start in a place the map has never
      seen leaves him "lost" for the whole boot, and what he maps then is not saved.
    - Why: where he is in an old map is believed by everything that will use the map.
    - To close: recorded restarts on Kilo, in the same place and elsewhere; then how sure a finding must be (`found_min`, the
      deviation of the place found) from what they show, and the piece made while adrift joined to the map (item 488's work).

504. **With his own camera's blur and noise he is lost for stretches of a slow walk.**
    - Gap: the made runs as his camera would see them (10 ms exposure, rows a line at a time, noise): looking aside while walking
      he was lost in 24 of 203 pictures, looking down over a table's edge in 14 of 119, and found his own piece again without
      `FOUND`; his landmarks land 1.2 to 1.3 px off where a perfect camera's land 0.2 to 0.9 (`seen_px` is 0.6). Turning on the
      spot he was 74 mm off at worst where a perfect camera had 30.
    - Why: these are the pictures he will really have; item 473 (the exposure while he moves) decides how blurred.
    - To close: the first sight session's `SEEN_RESIDUAL` and `WHERE` LOST against these; `seen_px` from what it shows.

510. **The grid's numbers are chosen on made rooms.**
    - Gap: `[loops.grid]`: a cell's side, the steps of evidence and how fast they fall back, how wide the beam clears and blocks,
      how far from his feet heard floor makes the ground between floor (350 mm), how well a landmark's place must be known (30 mm).
      None is measured. `RANGE_GRID_RESIDUAL` is recorded for it; nothing reads it but `kilo.logs sight`.
    - Why: the grid decides where he may walk.
    - To close: the first exploring runs; `kilo.logs stages --set` over them for what the residual leaves with other values, then a
      learning stage in the table for those that can be learned so.

511. **Nothing learns from what an act gave against what was expected.**
    - Gap: `[loops.explore]`'s gains and costs are chosen. `ACT` records each act's expected gain and what the grid and the map
      had more after it. In the made furnished room the acts that ended as meant were expected to give about 1500 cells' worth in
      10 minutes and gave about 2900: a look gives several times what is counted for it (the beam's width, the landmarks a
      picture places), and a walk less. A choice whose act did not end as meant is not taken again as it stands, and that is all
      the chooser hears of it: it is on another core and is told nothing by the loop.
    - Why: he does first what scores best, so a wrong score is time spent on the wrong act.
    - To close: a learning stage over `ACT` (gain by kind of act, the costs by `took`); the mode's outcome handed to the chooser's
      core as a stream.

512. **How fast a turn on the spot turns him is typed for the cost of a turn.**
    - Gap: `[loops.explore]` turn_dps 12, walk_mm_s 40: chosen. The model's travel says what a gait does; the chooser does not ask it.
    - To close: from the walk's own numbers (`engine/solve.h`) once the estimator's core is given the gait (item 500), or from
      `HEADING_RESIDUAL` over turns.

513. **Things are not made.**
    - Gap: landmarks that stand together are not held as one thing with a place and a size (`state/around.h` has no place for things), so
      nothing can be gone round for its shape, and the chooser scores cells and single landmarks only.
    - To close: a stage after the grid that groups placed landmarks and blocked cells that touch; item 494 for those that move.

514. **A thing that moves is not in the grid as a moving thing.**
    - Gap: in the made room a box moved while he explored went from the grid where it had stood (6 blocked cells, then 0) once the
      beam passed through or the cells fell back; where it now stood the grid had nothing of it four minutes later (he had not looked
      there), and 5 cells stayed floor he may walk on where it stands. He did not walk into it: the guard and the beam's echo are what
      keep him out. A person walking through is blocked cells that linger up to some minutes when not looked at again.
    - To close: item 494's moving things written into the grid as they go; the cells of a track set aside (`MOVING`) not blocked.

515. **He sees a drop only where he has looked down at it.**
    - Gap: floor he may walk on is only where something said so: where he stands, where the beam looking down heard the floor
      (and the ground between that and his feet when it is no further than 350 mm), and where a mark on the floor is placed to
      30 mm. A gap in the floor narrower than that reach under his head is not seen. An end of the floor is a cell where the
      beam looked down and no floor answered as near as the model has the floor answer (`map/grid.cpp` beam_of far_mm, by
      `state::sensor_hears`); an edge beside or behind him that he has not looked at is ground he does not know, and his hind
      feet swing over such ground when he turns. Floor is taken back when where he holds himself to be jumps by more than
      30 mm beyond his steps; a slow drift of it moves the floor he knows with it. On the made table (750 by 800 mm, the edge
      300 mm ahead) he did not walk off in 5 minutes, and held 1 cell of floor a cell and more past the edge.
    - Why: he is kept on tables.
    - To close: the picture's long edges (`lines`) as a second source of where the floor ends; a turn only over ground he
      knows, once he can know the ground behind him.

516. **Where the floor's echo comes from is one rule now, and it is not measured.**
    - Gap: the range (and so the guard), the grid, the floor about his feet, the looks that are chosen and the made rooms go by
      one rule (`state/view.h` floor_echo): for the beam as the neck has it and the sensor as high as his legs' keys have him
      stand, a reading from 0.75 of where the cone's near rim meets the floor, to where its far rim does and 15 % more, is the
      floor's. Nothing of it is measured on Kilo: the cone (item 455), the 0.75, and whether a floor answers from the near rim
      at all. Boot 57, ten looks told 20 degrees down on smooth wood (13 to 15 degrees by the neck): nothing nearer than 435 mm
      answered, where the rule has the floor from 117 to 200 mm.
    - Why: the looks down are how he hears floor, and with his head down the guard sees only what stands nearer than this.
    - To close: the readings against the head's tilt on a clear floor, standing: the head taken slowly from level to as far
      down as it goes, on the wood floor and on a rug; and `RANGE_GRID_RESIDUAL` and `FOOTING` of the first exploring runs.

517. **Faces and kinds.**
    - Gap: nothing says what a thing is (`state::Kind`), and no face is found.
    - To close: after item 513; a window of the full picture where a thing is.

518. **He does not go to a person.**
    - Gap: the exploring mode goes to borders of the floor; nothing chooses to go to somebody.
    - To close: after items 513 and 517.

519. **Where he holds himself to be jumps, and the grid is written from it.**
    - Gap: in the made rooms the estimator moved him by 70 to 170 mm while he stood still, a few times in 10 minutes (he found
      himself again from too few looks, item 503; the map's size was told anew, item 490), and after 10 minutes and 2.3 m he was
      86 mm off, on the table 160 mm, with the box moved 122 mm. Cells written before such a jump lie where he then was not. The grid takes floor back at a
      jump and keeps the rest. Back at a place he knows he does not close the loop (item 488), so the grid of a long way round
      does not meet itself.
    - To close: items 488, 490 and 503; then the grid moved with the adjustment's keyframes.

520. **Only the behaviour's looks are requests.**
    - Gap: a look of the behaviour (the random mode's and the exploring mode's) is asked of the request path (`Request::head`) and
      recorded; the alive layer's sitting looks, the guard's look at what came close and the head put straight for a key's walk
      still set SET_HEAD themselves (`client_look`).
    - To close: those three through `Request::head`.

521. **The exploring mode's walk refused by the guard is told in ACT, not as a REQUEST.**
    - Gap: the guard's refusal of a walk ahead is asked before the request path for a key (`Mind::ir_key`) and for the mode
      (`Mind::Body::walk`): one rule, two callers, neither a refused REQUEST.
    - To close: the guard's word inside `Requests::start_walk`.

522. **The exploring mode has taken no step on Kilo.**
    - Gap: in boots 60 and 61 all 53 of its acts were FIND: lost in 98 % of his pictures. The map's size had shrunk to nothing
      (readings held against landmarks while he was lost), which is mended and has not run on Kilo; item 671 is what is left of it.
      On the Pi `grid_now` takes 0.2 ms as a rule and `act_choose` 0.17; the worst were 159 and 14 ms (budgets 3 and 8),
      all at one moment of a map without size. A walk of its own, with `ACT` and `RANGE_GRID_RESIDUAL` of it, is in no recording.
    - To close: an exploring run on the mended build: `TIMING` of both, `ACT`, `RANGE_GRID_RESIDUAL`.

523. **The made rooms he explores give the estimator tracks from the truth, not pictures.**
    - Gap: `tests/explore_rig.h` puts points of the room where the true lens has them; no picture is drawn and the front half
      does not run. A trick that carries him, a fall, and being lifted and put down elsewhere are not in it (a hand over the lens
      is: he was lost, walked 14 mm meanwhile and found himself).
    - To close: `made::Scene` asked for a picture at a place given as he goes (it takes a planned run now), and one slow case
      through both workers.

524. **A level beam that hears nothing says nothing.**
    - Gap: open floor further than the looks down reach stays unknown in the grid until a landmark or a walk tells it.
    - To close: item 516's measurement says how far a clear beam can be believed.

525. **A recording made when C7 froze him is gone over without the freeze.**
    - Gap: `kilo.logs stages` works out who had him with no frozen mode: a refusal for it in such a recording is told as one the
      arbiter would not make now.
    - To close: nothing, unless such a recording is to be gone over.

545. **How often the trot's landing is at its bound is not known.**
    - Gap: the sway may ask for a landing further out than `[loops.walk] trot_land_past_mm` (6 mm, chosen) lets it; `PLANNER`
      `at_bound` counts those pairs, and no recording has it yet.
    - Why: at the bound he rocks more than he need, or the sway asks for what is not so.
    - To close: `at_bound` beside the tips of the first recorded trots (`python -m kilo.logs walk`); the bound from them.

547. **What still keeps a move from being made on the model's word.**
    - Gap: the get-up is not made where his head would meet a front leg. It does not happen on today's model. (A change of posture is
      always made: item 554.)
    - Why: with other numbers he would stay lying for what is only expected.
    - To close: the throw that comes nearest without touching, or the touch as a finding of the check, once the model's head is
      measured.

548. **A move that misses some of what it is meant to have has not been made on Kilo.**
    - Gap: where no crouch, gather or stand keeps every number of `[loops.rear_up]` the one that misses fewest is made, after up to
      2.7 times the search; `MADE` misses counts them and `python -m kilo.logs moves` shows them.
    - Why: today's numbers give one that misses none, so this path has run in tests alone.
    - To close: the first `MADE` with misses in a recording, held against what the play did.

549. **A fall while the board was not heard is taken for a hand's doing.**
    - Gap: he has fallen where he went down with his servos on by TELEMETRY (`Sensed::fell`). Falling as the link was lost, he is heard
      again limp and on his side, and does not get up by himself; nor does he after being dropped while limp.
    - Why: he waits for a key where he would have got up.
    - To close: the board's own word that it was a fall (EVENT FELL, or its count in STATS) in the state estimate, if a recording
      ever has the case.

550. **What a core that fails leaves has not been tried on a Pi.**
    - Gap: a fault on sight's core or the estimator's ends that core alone (`kernel/src/cores.h` CCoreFaults, `stream/worker.h`). The
      record, the state and the loop going on are tested on the laptop; the way there is not: the exception's own stack on cores 2
      and 3, the address registers, the sleep with interrupts off, Circle's panic handler for its own checks.
    - Why: it is there for a moment nobody chooses.
    - To close: a build with a read of an address that is not there after a minute, once in each core's stage, on Kilo lying on the
      floor: `CORE_FAULT` twice, everything else as before; then the build without it.

551. **Some faults of sight's cores can still stop the loop.**
    - Gap: a wild write lands anywhere, and a stack that runs over its 128 KB runs into the next core's without a word (a map
      built on the estimator's stack did, and took core 0's with it: every start that found a map file stopped. No frame of ours
      is now more than a quarter of a stack, by the Pi's build, and the estimator's depth is measured on the laptop, 57 KB;
      the depth of the loop, the card's core and sight's front half is not measured, and nothing looks at run time). A fault in the
      few instructions in which core 2 holds the camera's lock leaves it held, and the camera's interrupt on core 0 then waits for ever
      (none of them can fail by itself, but for memory already spoilt). A fault on core 1 (the card) halts all
      the cores, as one on core 0 does.
    - Why: then he is without a mind until he is switched off and on; the board lays him down.
    - To close: a mark at each stack's end looked at by the loop once a second; core 1's fault as sight's, with the saver told that no
      call of its comes back.

552. **His steps and the distance sensor together still say roughly where walls stand.**
    - Gap: where he is (`WHERE`, `FOUND`), the grid and the place he chose to walk to are kept out of the repository (`DIGEST`).
      What was asked of his legs, the gyro and `STEP_RESIDUAL` are public, and added up they give a rough way of his; `TELEMETRY`
      dist_mm along it gives a rough outline of what he walked beside.
    - Why: the rule is that the room cannot be drawn from what is public.
    - To close: the owner's word on whether dead reckoning from the body's own streams is near enough to matter; if so, the
      distance readings of boots with sight in use under `DIGEST`.

553. **What three busy cores draw is not measured.**
    - Gap: cores 2 and 3 work whenever he is awake, and the model of the pack has one draw for the electronics
      (`[battery.draw]`), learned with core 3 asleep and core 2 at a fifth of what it does now.
    - Why: a pack that sags further trips a mark sooner, and the Pi's supply may dip under a walk.
    - To close: in the first run: the run card's "sight's draw" (the pack against the model with the points and the map worked on
      and without, under one load: he must lie or sit in maintenance and out of it for some minutes each) and its count "Pi's
      supply too low"; from them the draw, by `python -m kilo.logs battery`.

554. **A change of posture that is only the least bad has not been made on Kilo.**
    - Gap: where no way between two postures keeps the weight `[loops.change]` margin_mm inside and holds in all the predictor's
      models, the one that goes least wrong is made (`MADE` misses 1, `WAY_TIPS` none), and the check says what is expected.
      The search ends at the first way under the margin that is judged, so one further out that would hold is not looked for.
    - Why: on today's numbers every way keeps its margin, on all twenty bodies of the dynamics, so this path has run in tests alone.
    - To close: the first `MADE` of a way with misses in a recording, held against what he did.

555. **The numbers in the map file's header are not under its checksum.**
    - Gap: the CRC of `kilomap/map.kmap` is of what follows the header; the scale, the share and the counts on are in the header, and
      a bit of them that turned is noticed only when it makes them impossible.
    - Why: a wrong scale is a wrong map, believed.
    - To close: the CRC over the header too (its own field left out) at the file's next version.

556. **What a turn on the spot turns him about is not measured.**
    - Gap: the estimator has a turn change his heading and leave his place (the body's origin, at his shoulders) where it was, and
      the made rooms move him so. The chooser keeps anything blocked and any end of the floor out of the swing of his hind feet
      about that point. A turn about the middle of his feet would move the origin sideways by up to half the feet's distance.
    - Why: where he is after a turn, and what his feet pass over in it.
    - To close: a recording with sight in use of turns on the spot: `STEP_RESIDUAL` and `WHERE` across each turn say how far the
      origin moved; then the turn's centre as a number of the model that the estimator, the chooser and the made rooms go by.

557. **A start that finds a map file has not run on Kilo since it stopped him.**
    - Gap: the estimator's worker built the map on its stack to copy it into place, 324 KB on a stack of 128 KB, which wrote over
      the stacks of the other cores: the first start with a map file on the card, and every one after it, ended with his eyes
      green and nothing alive. The map is now made where it lies, and the laptop's tests take in the very file (and every map
      backed up in `~/kilo-logs/maps/`); that it was the cause is read from the Pi's build, not seen on Kilo.
    - Why: until then the cause is the best account of the evidence, not a start that worked.
    - To close: a start with a map file on the card: `MAP_FILE` LOADED in the boot's recording, keys and the network alive; and
      one with the old build's file put back, the same.

558. **A map the card gives late has not been read on Kilo.**
    - Gap: the map's file is read after the first save, by the card's core. When a card takes no save, or an update, a flash or a
      laptop's download has it, for `[loops.map] no_card_s` after the recordings are listed, he begins without it (`MAP_FILE`
      NO_CARD); when the file then comes it is read after all and he begins anew with it (`Worker::begin_late`). Tested on the
      laptop with a made card; no start of Kilo has gone that way.
    - Why: a good map lost to a slow moment, or taken in the middle of a run.
    - To close: a start with a slow card in the recordings: `MAP_FILE` NO_CARD, then LOADED.

565. **The numbers of the floor about his feet are chosen on made tables.**
    - Gap: `[loops.footing]` (how far about his feet is floor, how far off his steps may carry a place before it is let go, how level
      he must be, how far off a mark may be seen) and the sensor's cone (15 degrees, item 455) decide how near an edge a foot goes.
      On made tables no foot came nearer an edge than he began; nothing of it has run on Kilo.
    - To close: exploring runs on a table with a person beside him: `FOOTING` against how far each foot was from the edge
      (data/observations), and the floor's echo against the head's tilt (item 516).

566. **A trick's own reach is not in the model.**
    - Gap: in the exploring mode a trick of his own plays when there is floor `[loops.footing]` `trick_room_mm` about each foot: one
      number for every trick, and none for a trick he falls in.
    - To close: each trick's feet over its frames, from the maker, as the room it needs.

567. **He turns on the spot only after a leg or two, or among marks.**
    - Gap: the distance sensor hears the floor only ahead and to the sides of his head, so the floor beside and behind his hind
      feet is known only where he heard it a leg ago (it then lies beside him) or sees marks on it. At a wall, having come
      straight to it, he has floor for part of a turn or none. As much of a turn as the floor holds is offered (from
      `looked_deg` up). In the made furnished room he turned 493 degrees in 10 minutes; on the made tables without marks, none.
    - To close: what a turn turns him about measured (item 556: the swing is asked for both places today); a look further round
      than 60 degrees with the head down, once it is known that the beam then misses his own shoulder.

568. **A lift kept level is seen only by sight.**
    - Gap: that he is picked up is judged through his own looks (`OWN_MOVE` what HEAD; `TouchExpected::judged_body`), so a
      hand that rocks him while the exploring mode looks about is said (`OFF_FEET` HAND). How far a look of his own tips
      him is taken to be well under `pickup_deg`; no recording has measured it. A lift that keeps him level, a slide, and one
      during a walk or a posture move of his own, is said by nothing of his body but a turn read with his legs held still. What is left
      is sight: the landmarks he has held since he came to stand, by themselves (`Estimate::says`; map/footing.h). While they cannot say
      that he stands where he stood, the floor he knew holds no foot, for `[loops.map]` `unseen_wait_s` at the most; then he sets off on
      it all the same, by the owner's choice (he sets off sooner, and more feet go over edges). In made rooms, he standing: slid by 30
      to 100 mm, his legs moved over floor from before the hand in 35 of 476 runs (without the check 104 of 489), 30 of them on a floor
      that never answers; carried 42 cm and turned a quarter, in none of 120 when the gyro says the turn (24), and in 25 of 120 when it
      does not (none). On small tops, slid by 40 to 80 mm, a foot went off in 57 of 360 runs (142): none of 120 on a top that
      answers every look, 20 on one that answers steeply only, 37 on one that never does; untouched in 6 of 120 (22). A wait of 5 s for 2 gives 48 of 360 and 4 of
      120, and the first step after a slide on a floor that answers every look at 35 s for 22.
    - What it buys: in ten minutes he goes as far as without the check or further (medians of 12 runs each: 1.3 m for 1.4 on a floor
      that answers every look, 1.2 for 1.1 and 1.3 for 1.0 on the others), and on a small top nobody touches he goes in 116 of 120
      runs (120). After a slide on a top that answers every look he stands in 85 of 120, where without the check he walked in all:
      in the two looked into, what he then heard of the floor ahead was less than a leg.
      `where_now` takes some 1.8 times as long a picture on the server, its worst picture up to a third longer; on the Pi it is not
      measured.
    - Not covered: a hand that slides him while his legs move (item 677); a level lift to a spot that looks the same to him; one with no
      landmark placed yet.
    - Not known: how often sight says on him that he was moved when he was not. In the made rooms his neck turns as the model has it, and
      his own does not (item 671). Even there, nobody touching him, it
      said so 123 times in 48 runs of ten minutes, in 25 of them; 178 times what he knew was let go for sight had lost him on his way; and
      the floor he knew held no foot for 10 % of the time he stood.
    - All of that is with a neck that turns as the model has it. In made rooms with the neck a degree off, slid by 60 mm, he had old floor
      under his legs in 14 of 30 runs, for 8 of 30 without the check, where he mostly did not move at all. And by floor the gain in a room is
      where the floor answers every look (5 of 160 for 76); where it never answers it is none (34 of 160 for 29, other runs than those above).
    - The wait counts from the first picture that could not say, not from the last that said he was moved: of pictures that say now the
      one and now the other the floor is never let go, and is his again at each that cannot say. Counted from the last that said so, the made
      runs with the neck off came out as they were (13 of 30 for 14). To do with a case of its own in `test_the_floor_about_his_feet`.
    - A picture in which he turned half a degree with his legs still, while lost, is taken for a hand (boot 58 run again: once, as a
      play came to rest). To ask for more than one.
    - Tried, and not in force: the floor let go when sight cannot say, for him to look down anew. The look down takes his eyes off what he
      stood by, so its own floor is let go again: with no wait he mostly only looks, and with any wait he goes less far than with the
      floor kept. Pictures of his head turning left out of what says he was moved: no fewer false ones than asking for
      `lost_pictures` in a row alone.
    - To close: the attitude's way over `pickup_window_s` during looks in a recording with the mode on (a floor run); the motion
      sensor's push upward as a second witness. A slide of 50 mm in a second pushes by some 0.03 g at most, by its arithmetic: whether the
      board's readings show that over his own small moves is to be measured with him slid by hand. Then `FOOTING` UNSEEN and CLEARED over
      the same recording, he standing: how often sight says he was moved when nobody touched him.

569. **How long he stays adrift in a map he cannot find himself in is chosen.**
    - Gap: `[loops.map]` `adrift_most_s` (120 s of pictures) before the card's map is let go and the piece he made is his map; the
      card's file is then written over at the next save. In another room that is right; in the same room under other light it
      loses a good map. How long he looks round for it before he goes by the piece he makes is chosen too (`adrift_seek_s`, 15 s of
      pictures): meanwhile his `WHERE` is of the piece and says neither LOST nor that it is not the old map's place. The same time
      is how long he looks, lost and not adrift, before he takes himself to be elsewhere and begins a piece.
      In made rooms he never saw he goes by the piece, and the first step comes some 40 to 70 s after he is set down.
    - What it costs until item 671 is done: on his own neck he is lost where he stands, so he begins a piece again and again (made
      rooms, neck a degree off: 3 to 5 times in five minutes) and lets good maps go, the card's too: no map of his lasts. What it
      buys: boots 57 and 58 run again, he does not know where he is in 27 % and 20 % of the pictures, for 95 % and 76 %.
    - To close: the first boots with a card's map: how long a find takes when it comes; then the old file kept beside the new.

570. **After a trick he knows no floor but under his feet.**
    - Gap: a trick is something his steps do not explain, so all floor about his feet is let go and he is adrift until he finds
      himself. A sit and a stand of his own no longer cost him that (`OFF_FEET` POSED: his feet stay where they stand). After
      a trick he hears the floor again with his next look down, and walks; he turns again only after a leg (item 567).
    - To close: each trick's feet over its frames, from the maker: a trick whose feet stay where they stand is a posture of
      his own in this sense.

571. **How long a leg is depends on which look the floor answers, and none of it has run on Kilo.**
    - Gap: where the floor answers the shallow look he walks with his head held down so and hears the floor on the way: a leg
      goes on up to `leg_most_mm` (250) while the floor keeps answering ahead. Where it answers only the steepest look a leg is
      what that look heard just ahead of his feet, some 4 to 6 cm, with his head level. Where it never answers, a leg on
      assumption is some 8 cm (item 615). Each stand costs a look down of some five seconds.
    - To close: the first exploring runs on the wood floor and on a rug: `ACT` (how far each leg went and why it ended) and
      `FOOTING` (answers, assumed).

572. **The estimator's worker had nothing of the body for 1.5 s after the start on Kilo, and why is not found.**
    - Gap: boot 57: 24 pictures flagged NO_BODY while sight's other core had the gyro's samples. Nothing is added to his
      uncertainty for it before the first keyframe now; the cause in how the worker takes the body's messages after the
      start-up wait is not established.
    - To close: the worker run over that recording with the body's messages at their recorded arrival times, and what
      `take_body` held at those pictures.

573. **A map read from a card that came late cannot be run again from the recording.**
    - Gap: the laptop's replay begins the estimator with the map the boot began with; a boot whose `MAP_FILE` says NO_CARD and
      later LOADED took the card's map in the middle, which the replay does not do.
    - To close: the replay given the file at that record.

574. **A walk's `asked` way to end at once has no caller.**
    - Gap: `engine::Walker::abort(why, asked)`: nobody passes `asked` since the freeze went.
    - To close: the parameter removed with the walk engine's next change.

575. **How far a step may carry him off rests on five walks toward a wall.**
    - Gap: `[loops.map] share_off_most` 0.23 (the walk at 0.69 of the push in boot 20, where the floor about his feet steps by
      0.92) is the furthest of five walks in three boots, none slower than 58 mm/s, none on a table's top; it is typed from
      `kilo.logs.walks`' report, not written by a learning stage. On made tables steps that carry him 1.4 and 1.6 times the
      made walk's (+16 % and +32 % of what he steps by) put no foot off.
    - To close: `ground_learn` tells the spread beside the middle; walks toward a wall at the exploring mode's 40 mm/s, on the
      floor and on a table's top.

576. **The share of the blur bound a look turns at is chosen.**
    - Gap: `[loops.explore] look_blur_share` 0.75 of `vision::follow_dps` of what the camera's loop says a picture needs
      while he turns (`SIGHT_LIGHT` needs): 45 deg/s in a lit room (it was 42 by the line time the driver gave), down to 11 in
      a dim one. Whether points then live through a look on Kilo is not seen; the neck's tipped axis rolls the picture as well.
      The chooser still costs a look at the head's own 120 deg/s.
    - To close: a run with sight: the share of pictures said BLURRED and of tracks that live through each look; the look's rate
      handed to the chooser.

577. **On a floor that gives no echo he walks on assumption (closed as a gap by the owner's decision; what it leaves is item 615).**
    - Was: on the owner's wood floor (boot 57) no look heard the floor and no mark had a distance, so by the rule he stood and
      looked for ever. Now: a second, steep look down, and where that hears nothing either he takes the ground about his feet
      as floor on assumption and walks in short legs.

578. **Something close that his grid already has does not sit him down, and that has not run on Kilo.**
    - Gap: in the exploring mode the guard's reaction to something new is left out when the reading is of a blocked cell of
      his grid (`GuardHost::known_thing`; `state/around.h` range_known: no further than a cell beyond it, no nearer than a
      quarter of a cell): standing, no look at it and no sit; walking, the walk is stopped as for anything and he stays up.
      Without it he sat down at every wall he looked at and stayed there. The first look at a thing still sits him once; a
      hand or a face nearer than the grid has the thing gets the whole reaction; one that stands just where a box stood, to
      12 mm, is taken for the box.
    - To close: the first runs: `GUARD` records against what was there (data/observations).

579. **Numbers of the floor's renewal by looking are chosen.**
    - Gap: `[loops.footing]` `head_rest_deg` 5 (an echo is taken while the head moves less than this a picture) and
      `heard_apart_mm` 40; `[loops.explore] there_deg` 2. Chosen on made rooms.
    - To close: the first runs' `FOOTING` and `RANGE_GRID_RESIDUAL` beside the head's place.

580. **The gyro's rest reading still has two estimates, and the floor about his feet goes by the estimator's.**
    - Gap: items 489 and 500 stand: the loop's `GYRO_OFFSET` is not handed to the estimator's core. The floor about his feet
      takes the gyro's turn less the estimator's drift, and grows unsure by the estimator's own deviation of it: with no
      landmark placed that is 0.5 deg/s, which lets what he heard go within a minute. Boot 57's still stretch has not been run
      against a fix, since there is none.
    - To close: item 500's hand-over, then a made run of a still camera with a gyro whose rest reading shifts, and boot 57's
      116.7 to 121.7 s.

581. **That a real boot's recording gives the estimator's records again is not shown.**
    - Gap: the laptop's replay now begins where Kilo did (no picture is run before the recording's first `MAP_FILE`: over boot
      57, 2702 `WHERE` made again for the 2702 recorded, the same frames, where it made 2722 from picture 2 on), and it has
      nothing of the body at the same pictures Kilo had nothing at (frames 55 to 77). The records themselves cannot be alike:
      the estimator's rules have changed since the build that recorded boot 57. In a made room's recording every record comes
      again (12620 of 12620).
    - To close: `kilo.logs stages` over the first boot recorded by this build: the estimator's records, alike.

582. **What the estimator makes of boot 57 now, and what that boot still shows wrong.**
    - Gap: run again over boot 57's `TRACKS` with this tree: LOST in 621 of 2702 pictures where Kilo said it in 2698; unsure of
      his place by 10 mm at the first keyframe and after, where Kilo had 1017 mm and 720 mm; 182 keyframes, 3 landmarks
      placed (he never moved the camera: none is right to expect); his place within 5 mm of where he stood until he was laid
      down. His heading still creeps with his feet still: 13 degrees by 129 s (Kilo: 27.6), 0.14 deg/s in the still stretch
      116.7 to 121.7 s (item 580). Why the worker had nothing of the body for 1.5 s (item 572) is reproduced on the laptop from
      the recording alone, so it lies in the times of the body's streams and not in Kilo's cores: `BOARD_CLOCK` says the
      readings heard from 4.06 to 5.10 s came up to 2.1 s late, 16 of them together, after the mind had waited 2.17 s at its
      start. Which sample the worker waited for is not followed through.
    - To close: `take_body()` followed through frames 55 to 77 of that replay; item 580 for the heading.

583. **The estimator works on while sight is not in use.**
    - Gap: after A7 in boot 57 it took 30 keyframes while he lay limp. Also "alive: standing" was logged once a pass for 41
      passes as the guard took over, and the sight report's "camera's place unknown" counts blurred pictures.
    - To close: the estimator's worker rests when sight is not in use; the log line said on change; the report's count named.

584. **The camera's own lag is shown by two boots only.**
    - Gap: `[sources.camera]` lag_ms is 0. From the pictures his body alone turned, his head still (`learn/lag.h`), boot 51
      shows +3.2 ms and boot 52 +1.9; a lag is said from three boots on. The 22 ms lead read before was the head's (item 599).
      A lead of the camera, should the recordings ever show one, is told by the refresh as not usable and why, and is not asked
      for: the estimator's worker waits for the body only up to a picture's stamp.
    - To close: a run with sight in use in which he turns on the spot with his head still.

585. **The exported files have not been opened by COLMAP, evo or ROS.**
    - Gap: none of the three is on the server. The formats were taken from COLMAP's documentation and lens code, evo's page and
      `map_server`'s source, and tests read each file back by those rules. PLY's header is from memory. Rerun has opened a made run.
    - Why: a rule misread is misread the same way in the writer and in the test.
    - To close: a made recording's export through `colmap model_analyzer`, `evo_ape tum truth.tum path.tum`, MeshLab and `map_server`.

586. **No recording of his own has been exported.**
    - Gap: no boot in `data/` has `TRACKS`. Every export so far is of a made room.
    - Why: his own have gaps, times he is lost and pictures once a second, so few keyframes will have theirs.
    - To close: the first boot with sight in use, through `kilo.logs export` and `kilo.logs rerun`; if too few keyframes have a picture, the
      working picture recorded at each keyframe.

587. **Rerun's page has not been seen in a browser.**
    - Gap: the page and its data answer on their ports, and Rerun's own program drew the same run; no browser that could run was on the
      server. The ssh way in is untried. The relay keeps 2 GiB and drops the oldest past that, so a long sight session
      loses its beginning in the page (the file keeps it).
    - Why: it is how the owner would look at a run.
    - To close: one run opened from his own machine.

588. **Rerun draws the followed points beside the landmarks once the lens has a distortion.**
    - Gap: its camera is a plain pinhole. `[model.camera]` distortion is 0 today because it is not measured.
    - Why: a miss at the edge of the picture would look like an error of his.
    - To close: when the distortion is learned, the pictures and points straightened by the mind's lens before they are drawn.

589. **There is no MCAP export.**
    - Gap: Foxglove and ROS 2 tools read MCAP. No library for it is installed, and it needs a schema a message beside the file.
    - Why: Rerun shows the same streams, so little is missing until somebody uses those tools.
    - To close: the `mcap` package as an optional one, as Rerun is, and the streams `kilo.logs.rerun` shows as its messages.

590. **The room is points, not surfaces.**
    - Gap: the export has the landmarks he placed, some hundreds. COLMAP can make a dense model from pictures with known
      cameras, but it needs many overlapping pictures and a graphics card for the dense step.
    - Why: a picture of the room a person would recognise.
    - To close: a sight session (every working picture) of one slow look about, its keyframes' cameras from the export, and COLMAP's
      dense steps on a machine that can run them.

591. **His estimator has not been held against other systems on a known dataset.**
    - Gap: it is proven on made rooms and not on data others have published results for, such as EuRoC.
    - Why: a made room shares its lens and body with the estimator; a dataset does not.
    - To close: a reader that turns a dataset's camera and IMU into his streams (`HALF` and `FRAME` from the pictures, `IMU_RAW` and the attitude
      from the IMU), its lens and its camera's place in the model for that run, and a way to run without steps and distance sensor, which it has
      not; then `path.tum` against the dataset's truth by `evo`.

595. **How much the neck's servos turn of what they are told is known to a tenth; the slow sweep has not been made.**
    - Gap: the head pans about an axis tipped forward, and its servos turn less than they are told (`[model.head]` pan_tip_deg,
      pan_lean_deg, pan_scale, tilt_scale; `state/view.h` head_in_body). The three boots with steady turns (58 by the picture's
      own motion, 60 and 61 by points) agree to some 0.03 in either share and a degree in the tip: pan 0.87, tilt 0.86, tip 49, lean
      0. Each by itself knows a share to +-0.09 to 0.13 and the tip to +-2 to 4, and they share what could be wrong with the
      method: the lens's length goes with the shares (item 72). The fast looks (boots 51 and 57) say less, and are not used
      where there are steady ones. A number is written
      from two boots on, as the middle of the boots.
      The tilt's share (`tilt_scale`) was taken though its error on a boot left out is the worse one (0.0195, where the
      value before it had 0.0009): that one rested on two boots that happened to agree, and it left more than this one in
      every steady reading of boots 60 and 61.
    - Why: every place in a picture, the distance sensor's beam and where a followed point is looked for go by the neck.
    - To close: `kilo measure head --host` with him standing, lights on, nobody in view and nothing nearer than two metres
      (the lens sits off the neck's axes: item 597); the fetch then reads the neck from the points of steady turns alone
      (`python -m kilo.logs neck`: "points, steady"), and the share of its range the head was told through is the whole.

596. **How the neck is learned and how the sweep goes are chosen.**
    - Gap: `[loops.neck]` (how many points and pairs count, what is steady, the stretches drawn again) and `[loops.measure]`
      sweep_* (60 degrees each way, 20 up and down, 15 degrees a second, a second still at each end) are set on made sweeps.
    - To close: the spread of the neck over several sweeps on Kilo, one left out at a time.

597. **Where the lens sits off the neck's axes is not learned, and the neck's fit leaves it out.**
    - Gap: `[model.camera]` place_mm (15 mm ahead of the neck, 18 to his right, 45 up) is chosen, and the tilt is taken to turn
      about the same point as the pan. A turn of the head moves the lens, so near things move in the picture by more than the
      turn; the fit takes every turn of the picture for a turn of the camera alone. On a made sweep with things 1.2 m off it
      reads the lean 0.6 degrees and the tilt's share 0.02 too large. It says so in each number's spread (the lens's distance
      from the neck over what the distance sensor reads), but does not take it out.
    - Why: the estimator gives a landmark its distance from how the lens moved; a head turn moves it by this arm.
    - To close: the fit by each point with its own distance (a turn and a move of the lens together), the size of the
      room from the distance sensor's readings in the sweep; then place_mm and where the tilt's axis lies, with their spread.

598. **Which way the camera looks in the head, and where the two servos' zeros are, no head move tells.**
    - Gap: `[model.camera]` turned_deg is 0, 0, 0. The neck's tip is measured against the way the camera looks when the tilt is
      told 0: a camera pitched in the head, or a tilt servo whose zero is off, reads as that many degrees of tip. One turned
      aside shows in nothing while his body is still.
    - Why: where the floor is in a picture, and where a landmark is from him.
    - To close: standing level on a flat floor facing a wall with a level edge: where the edge and the floor's far end lie in
      the picture against the board's attitude give the pitch and the roll; a walk straight ahead gives the turn aside (the
      points flow out of where he is going).

599. **The head follows its keys sooner than the model's servos; it is taken as a plain wait.**
    - Gap: `cross/checks.h` head_turned has the head where it was told `[model]` servo_lag_ms + servo_tau_ms (120 ms) ago, his
      legs' numbers under load, plus `[model.head]` late_ms, which the refresh now learns from the pictures only the head turned
      (`learn/lag.h`: the picture's pairs are split by who turned it): -43, -32 and -34 ms in boots 51, 52 and 57, -34 written.
      It is one number for the whole of how a servo follows: with a wait and then a gap closed, the neck's fit of boot 57 had
      64 to 77 ms and 18 to 24 ms and left 0.56 degrees a pair where a plain wait leaves 0.69. The camera's own lag is in the
      head's pairs and is taken out as the model has it (0: item 584).
    - Why: `follow` looks for a point where the head is said to be; 40 ms at 120 degrees a second is 5 degrees.
    - To close: head_turned by the head's own two numbers (`[model.correction]` servo_lag_d_ms and servo_tau_d_ms of joints 0
      and 1), from where the slow sweep's turns begin and end (item 595).

600. **The lying dynamics, the get-up's prop and the legs' clearance turn the head about an upright axis.**
    - Gap: three more accounts of where the head is: `sim/dynamics.cpp` (the head's points and mass while he lies),
      `sim/rigid.cpp` head_gap (the head against the front legs) and `engine/pop.cpp` (the head as a prop), each the pan about
      his body's up and all of what is told; `engine/rear.cpp` has the muzzle by the tilt as told. With the neck tipped 48
      degrees a head told 60 degrees aside has its muzzle some 15 mm from where they put it. Standing, nothing changes: the
      head's mass is part of the frame's lump and does not move with the head at all, and by the tipped neck its centre lies
      almost on the pan's axis (6 mm off it), so a full pan moves his whole centre of mass by under half a millimetre.
    - Why: the get-ups were fitted with the upright head (`[model.head]` neck_z_mm, ear_z_mm, g): bringing them to the one
      function changes what they predict, and the fit must be made again with it.
    - To close: the three through `state/view.h` head_in_body (in the planner's own numbers), the lying fit and
      `kilo model score` again, and the get-ups on the floor.

601. **Limp, he lies rolled ten to twelve degrees, and the model has no such state.**
    - Gap: the model's REST is right while the servos hold it: boot 57, 140.7 to 143.8 s, pitch -1.2 and roll -0.4 where
      `[[postures]]` rest says -2.1 and 0.5. Half a second after the board lets go (143.8 s, limp) he rocks (pitch up to +13,
      roll to -8) and within 3.5 s lies at roll +10.5 to +11.6, pitch -0.7; before the first key of that boot, limp since the
      start, he lay at roll -12.2, pitch -1.5, and came level 0.3 s after the servos took hold (6.0 to 6.3 s). So it is not the
      posture that leans: unheld, his folded legs give and he settles onto one side or the other. Which joints give is not in
      the recording (JOINTS says what the board puts out, and it puts out nothing).
    - Why: whoever reads his attitude while he is limp (that he lies, the stand's and the get-up's start, the posture's error) holds
      it against REST's, and a stand from limp begins with a snap of 12 degrees nobody planned.
    - To close: limp lying as a state of its own with the attitude the recordings show of it (both sides, from every boot's limp
      stretches), read by the estimate and by the plan of the stand; and the owner's look at which legs fold (the analysis's step D).

602. **The check of the picture against the gyro holds the whole picture's shift to its middle's.**
    - Gap: `sight_check` turns a degree into pixels by the lens at the picture's middle (`state/view.h` px_per_deg); `MOTION`'s
      shift is the mean over the picture, whose edges move further: on made sweeps 8 % more. So `SIGHT_RESIDUAL` x and y carry
      8 % of every turn, and a servo's share read from `MOTION` is known no better (`[loops.neck]` picture_pm).
    - To close: the mean over the blocks that agreed, by the lens, in `sight_check` and in the neck's fit by the picture.

603. **The head's slow sweep has not run on Kilo.**
    - Gap: `kilo measure head --host` asks the looks of the request path and takes nobody's turn: a small idle move still
      plays in it (its pictures are left out of the fit), it is refused while the exploring mode has his head, and its test in
      the Mind has no camera, so there it is only seen refused; the looks themselves are tested on the runner alone.
    - To close: one sweep on Kilo, and what `python -m kilo.logs neck` says of it; then whether the idle moves are to wait for it.

604. **A learning stage that reads what is kept outside the repository runs only where the store is.**
    - Gap: `neck_turns` reads `TRACKS`. Over a boot whose points are kept apart it is run where the store has them; elsewhere
      the rows made there stay, and the refresh says so each time. Nothing checks that those rows are what the store's
      bytes give.
    - To close: the rows' own digest of what they were made from, said beside them.


615. **On a floor that gives no echo nothing holds him at an edge.**
    - Gap: by the owner's decision he walks on a floor his distance sensor cannot hear: after one steep look from side to side
      with no echo (`[loops.footing]` assume_readings) the ground assumed_mm about his feet is taken as floor on assumption
      (`FOOTING` flag ASSUMED, the grid's cells ASSUMED), a leg of some 8 cm or a turn at a time. On such a floor silence says
      nothing of an edge, and an echo from beyond does not either (on the wood floor a shallow look read 0.4 to 1.9 m, the sound
      thrown on to something else). So he would walk off a table whose top gives no echo. On made tops that never answer: in
      three runs of 2 to 6 minutes no foot left the top, which says only that the runs were short.
    - To close: something that tells an edge where the sensor cannot: a second sensor looking down, or the floor's own look in
      the picture; until then the owner beside him on a table.

616. **The numbers of whether a floor answers are chosen on made floors.**
    - Gap: `[loops.footing]` answer_readings and answer_share (the third echo in a row of a look makes it a floor that answers
      that look, the second silence one that does not), assume_readings (two seconds of silence of the steepest look before
      anything is assumed, and as many echoes of a shallow look at one stand before the floor counts as one that answers),
      retry_mm. And two rules with them: once the floor has answered he assumes nothing until a hand has had him or his servos
      were off, so from a rug he does not walk onto wood.
    - To close: the first exploring runs: `FOOTING` (answers, assumed, heard) and `RANGE_GRID_RESIDUAL` against what the floor was.

617. **How long a free cell stays free is chosen.**
    - Gap: `[loops.grid]` free_decay_s (120 s a step) where what stands decays in 8 s a step; and this boot's floor in the grid is
      kept through a jump of his place and through a fall or a trick (the card's is still taken back). The grid then holds
      floor that may lie off by how far his place was moved; no foot goes by it.
    - To close: `GRID_CELLS` of the first runs against where things stood (data/observations).

618. **The two looks down are beams nobody has seen him hold.**
    - Gap: `[loops.explore]` look_down_deg: the looks are stated by how far below level the sensor's beam looks (21, 40 and
      60 degrees), and the tilt told for each pan is worked out from the neck as the model has it (told 27, 52 and 78 down
      straight ahead; for the shallow one about 75 down with the head 90 to a side, since the neck tips the head as it pans).
      The tilt servo goes no further than 80 down, so the steep look is steep only within some 40 degrees of straight
      ahead, and the middle one within some 78. Whether
      his head goes there, what the sensor reads there (the floor is expected at 5 to 12 cm, near the least it measures),
      and whether his own chest or feet come into the beam, no recording says. By the model they do not.
    - To close: the first run: `RANGE_GRID_RESIDUAL` at the steep look on a floor that is known to answer (a rug), and a look at
      him from the side while he does it.

619. **With his head down as he walks the guard sees only what is nearer than the floor's echo.**
    - Gap: where the floor answers the shallow look he walks with his head held so. By the one rule a reading from where the
      floor answers is the floor's, so the guard then sees a thing only from some 10 cm of the sensor, where it is already
      very close: it backs him off or stops him, at 40 mm/s without touching in the made room. A thing beside his way he does
      not see at all; the leg keeps half his width and a margin clear of what his grid has standing.
    - To close: the first runs toward a wall with his head down: `GUARD` and how near he came (data/observations).

620. **Only the made rooms and tables run on the live model.**
    - Gap: `kernel/host/tests/test_explore.cpp` is built and run on both models (`kernel/host/test.sh`, sections
      `test_explore` and `live_test_explore`), and its checks hold on both. The other unit tests of sight (`test_sight`,
      `test_map`, `test_vision`) run on the frozen model only, whose neck is upright.
    - To close: those suites on the live model as well, with what is pinned to the frozen geometry stated by meaning.

621. **A look down goes 90 degrees to each side, where the neck was never measured.**
    - Gap: `[loops.explore]` sweep_pan_deg. The neck's tip and the servos' shares were learned from pans up to 60 degrees
      (boots 51, 57); where the beam meets the floor with the head further round rests on the model. The floor heard there,
      beside his shoulders, is what later holds a turn's swing.
    - To close: the head's slow sweep to 90 each way (`kilo measure head`), `python -m kilo.logs neck`; and
      `RANGE_GRID_RESIDUAL` of the wide looks on a floor that answers.

622. **Nothing sees behind him when he steps back.**
    - Gap: in the exploring mode he may walk straight back (`[loops.explore]` back_mm, 12 cm at most) when no way on and no
      turn is on offer: only over ground his own feet have stood on (`map/footing.h` footing_stood), and not where his
      grid has something standing. So he does not step off an edge behind him; but the sensor looks ahead, and a thing put
      behind him since he came is walked into.
    - To close: the owner's decision whether he should step back at all (it is what frees him from before a thing he stands
      too near to turn away from); a look back over his shoulder first, if the neck allows it.

623. **How soon a look is worth repeating is chosen.**
    - Gap: `[loops.explore]` looked_s (60 s): a way he has looked from where he stands is looked again after it, so that with
      no way on he still looks about, hears the floor anew, and can find himself when lost.
    - To close: what each repeated look gave (`ACT` expected against got) over exploring runs.

624. **By hearing alone he rarely turns.**
    - Gap: where the floor answers his sensor, a foot goes only where the floor was heard or stood on (a mark in the
      picture says floor only through where the map has him, and frees nothing there). The sensor is on his head: it hears
      the floor ahead of his shoulders and beside them, never where his hind feet swing in a turn (up to 128 mm aside,
      behind his shoulders). The ground his own feet have stood on does not hold a turn either: it is as wide as his feet
      stand and 15 mm more to each side (100 mm in all), and a turn of 30 degrees about his shoulders swings a hind foot
      92 mm aside, about the middle of his feet 61. So a turn is held only after some 19 cm straight ahead with the floor
      heard wide at both ends. A step back no longer comes before a turn the floor holds; with that, on the made tables
      that answer, he turned 105 to 142 degrees on three of them (frozen model) where it was 2, and on most not at all.
      In the made furnished room in ten minutes: frozen model 37.7 % of the floor free in his grid, 0.79 m walked, 122
      degrees turned; live model 19.0 %, 1.49 m, 1 degree. With marks counted as floor it was 72.6 %, 1.98 m. There the
      floor about his feet held a turn of 60 degrees in 1 of 62 `FOOTING`, and in 100 of 203 choices it held a leg and the
      grid had nowhere to go (a place to stand must lie the swing of his feet, a margin and what he is unsure of from
      anything blocked or any end of the floor).
    - To close: what a turn turns him about, measured (556): about the middle of his feet it needs 71 mm aside, not 128. A
      sensor that looks down beside or behind him. Or the owner's decision to take floor from marks again where he will
      not be on a table.

626. **A trick of his own seldom has room on a floor he knows by hearing.**
    - Gap: a trick plays in the exploring mode only with `[loops.footing]` trick_room_mm (60 mm) of known floor about each
      foot. Heard floor lies ahead of his shoulders, and the ground his feet have stood on reaches 15 mm about them: so
      about his hind feet that room is there only after a straight walk with the floor heard wide behind him. In the
      made furnished room in ten minutes: no trick on the frozen model, one on the live model.
    - To close: each trick's own reach in the model (566), and the owner's decision whether tricks belong in this mode.

627. **The least leg worth taking is chosen, and a short leg falls shorter.**
    - Gap: `[loops.explore]` leg_least_mm (40 mm) is not derived. What it should be: the step that moves a point he follows
      far enough in the picture for the estimator to give it a distance: for a point at distance d seen at an angle a off
      his way, a step b moves it b sin(a) / d of the lens's length, so b is the track's noise times d over the lens and
      sin(a); the noise of a track on Kilo and how far the nearest things stand are not measured. And the stop is asked
      stop_short_mm (30) before a leg's end where the made walk stops within some 5: a leg of 48 mm came to 22.
    - To close: `WHERE` (placed) against the steps of boots with sight; the stop's own way from `STEP_RESIDUAL` at walks' ends.

628. **What is taken of a fitted neck is judged in Python.**
    - Gap: whether a boot's fitted neck leaves little enough of how its pictures turned (`[loops.neck]` left_most_pct), and
      whether the model's neck is another than the recordings' (tip_tol_deg, share_tol), are judged by the laptop's
      Python (`tools/kilo/logs/neck.py`), not in the core library where the neck is fitted
      (`kernel/mind/learn/neck.cpp`). The three numbers say so (`protocol/standing.toml`, `[built_in]`).
    - To close: the three read where the neck is learned, and Python left to tabulate what that says.

629. **Which keyframe goes when the map is full does not look at his head.**
    - Gap: two keyframes count as good as each other when they were taken within `[loops.map]` key_like_mm at one heading
      of his body (key_like_deg), whichever way his head looked. A look from side to side at one stand makes some 15
      keyframes and the map holds 64: of each stand the older ones go, with every landmark first seen from them, though
      they looked other ways. Judged by the camera's own direction instead (tried on the made rooms and tables), the map
      keeps more and he found himself after a trick in 4 s where he otherwise needs up to 120; but on one made table (wide
      top, seed 3) the estimator, following landmarks of his first keyframes again, slid where he holds himself to be by
      460 mm in 20 s while he stood, and said he was sure of his place to no better than 0.9 m without saying he was
      lost. So the rule stands as it was. (With that unsureness the chooser's loops over the grid ran for minutes: they
      are bounded by the grid's size now.)
    - To close: over that made run, why his place slides when landmarks of old keyframes are followed again (their
      distances, what the adjustment moves, each as a residual); then the rule by the camera's direction.

630. **On a floor that answers only the steepest look he does not walk.**
    - Gap: nothing is assumed of a floor's width any more: ground beside a heard place is floor only where a beam
      turned that way heard it. The steepest look (60 degrees down) hears 7 to 9 cm ahead of his shoulders and within
      some 3 cm of his middle, his feet go 3.5 cm to either side, and with what a heard place may be off the strip holds
      his feet 1 mm ahead: no leg (`kernel/host/tests/test_explore.cpp`, `test_where_the_looks_hear`, both models). A
      third look between the two (`[loops.explore]` look_down_deg, 40 degrees down), with the head to each side, hears
      up to 7 cm (frozen model) or 10 cm (live) from his middle and 8 to 14 cm ahead: with it the floor holds both
      front feet 65 to 73 mm on, a leg of 33 to 36 mm. On the made tops that answer a beam from 45 degrees, square to
      him, he went 0.03 to 0.84 m in 4 to 8 minutes on the live model and 0 to 0.80 m on the frozen one, with no foot
      off; on every made top that answers only from 60 degrees he went 0 mm on both models: he stands and looks. The owner's
      wood floor is such a floor: in boot 58 it answered beams 50 to 62 degrees below level and none flatter. So on it
      the ground his feet go on is taken on assumption (item 655).
    - To close: the three looks' readings on his floors (`RANGE_GRID_RESIDUAL` at each, `FOOTING` ANSWERS). If a floor
      of his answers only the steepest look: a sensor that looks down beside his feet, or the owner's decision what he
      should do there (stand, as now, or walk on assumption as on a silent floor).

631. **Where the floor he knows is short he walks slower than any recorded walk.**
    - Gap: a leg's speed is the fastest at which the floor he knows holds the least leg, down to 17 mm/s (strides of
      16 mm: `[loops.explore]` stride_least_mm; it was 8, and boot 58's five walks at 9 to 18 mm a push showed that the
      short ones do not carry him: item 656). The share of his feet's push that he goes (`[model.travel]`), and how far
      it may be off (`[loops.map]` share_off_most), are from walks at 58 mm/s and faster. A step's length, the stop's own way and the least
      leg are taken in proportion to the speed (`map/footing.h` at_speed), which the walk's timing gives for the stride
      and nothing measured gives for the stop.
    - To close: `STEP_RESIDUAL` over legs of the exploring mode at these speeds on Kilo; the stop's way from where a
      leg's last picture has him against where the stop was asked.

632. **The viewer served for this machine alone has not run against a real Rerun.**
    - Gap: `python -m kilo.logs rerun --serve` no longer serves from Rerun's library, which listens on every address of
      the machine and takes no other: it writes the file and starts Rerun's own viewer with `--bind 127.0.0.1`, then reads
      from the system's tables what the two ports listen on and stops the viewer if either is open beyond this machine
      (tested with real sockets and a stand-in for the viewer). Rerun is not installed where this was built, so the
      viewer's own arguments are from its documentation and were not run. If they are wrong the viewer ends by itself and
      nothing is served.
    - To close: `pip install rerun-sdk` on the server, `--serve` once, and `ss -ltn` while it runs.

633. **Whether a real floor's first echo comes from the cone's near rim is not measured.**
    - Gap: it does not read as the rim's distance on the one floor recorded: the owner's wood floor read 101 to 119 mm
      where the rim meets it at 65 to 72 (boot 58). What a floor reads is now learned (`[model.sensor]` floor_*,
      `learn/floor.h`), and an echo says "floor, a foot may go there" within the recorded spread of that rule. Where
      the echo comes from is still not measured: item 652. A floor that answers flatter beams (a rug) has not been
      recorded at all: item 653.
    - To close: items 652 and 653.

634. **A step down of up to about 2 cm reads as his floor.**
    - Gap: ground lower than his feet answers from further off by its depth over the sine of the beam's angle. Within
      the learned window (`[model.sensor]` floor_over_mm: 22 mm of reading on his wood floor, which a step down of some
      2 cm comes to at the steep look) that is inside what his own floor's echo spreads over, and is taken for his floor.
      On the made tops with a step of 20 or 40 mm all round no foot went down it where the top answers every look or the
      middle one; on a top that answers as his wood floor does, a foot went down both, by the ground assumed about
      his feet (item 655).
    - To close: nothing with this sensor; a door sill of that height he walks over or down.

635. **A thing that answers from exactly as far as his floor would is still floor.**
    - Gap: a wall, a rail or a hand beyond an edge answers from another distance than the floor's and is no longer taken
      for floor (made tops with a wall 30 to 100 mm and a rail or a hand 20 to 90 mm beyond the edge ahead: no foot off,
      both models). One reading that happens to lie within the learned window about what his floor reads still counts as the
      floor's echo, and three in a row at one look make that look answered. A floor's echo stays as far off while he
      walks, a thing's comes nearer by his steps: nothing holds the reading against his steps yet.
    - To close: the residual of each floor echo against the one before it and his steps between, as a stage; an echo
      that comes nearer by what he walked is a thing.

636. **Beside an edge at a slant he stands.**
    - Gap: with nothing assumed and the little about a foot no longer counted as floor towards an unheard edge
      (`map/footing.cpp` enclose), the made tops came to this (4 minutes each): an edge 60 mm to his left and 15 to 60
      degrees off his heading: 0 mm walked on the tops that answer every look and on those that answer only steeply,
      both models (he neither walks along it nor turns from it), 0 to 0.17 m on those that answer from 45 degrees; a
      corner straight ahead on the diagonal: 5 to 9 cm. How far he gets on a made top hangs on small things: the same
      top came to 0 or to 0.8 m as the order of his looks changed. He is safe there and explores little.
    - To close: what his floors answer (616, 633); a turn's own pivot (556), so that a turn away from an edge beside him
      is held by less ground.

637. **With his head as near the floor as lying has it, the distance sensor says nothing.**
    - Gap: on his way down to lying, and in a trick that brings his head to the floor, the sensor read 31 to 80 mm with
      nothing before him (the lie-downs of boots 51, 52 and 57: the floor, once or twice over, where the beam's rule had
      its echo end at 50 to 68 mm), and his eyes showed the guard's red for about a second. While the beam's near rim
      meets the floor nearer than `[loops.posture]` floor_min_mm, every reading is now the floor's, as when he lies
      (`state/sensed.cpp`). So a thing held before his nose in that second is not seen either; the guard may not act in
      a posture move or a trick in any case. What the sensor really reads under 4 cm is not measured.
    - To close: the sensor's readings against a ruler from 10 to 60 mm (item 455's measurement, carried on downward).

638. **How seldom the board's streams are kept while nothing happens is chosen, and no recording made so has been gone over.**
    - Gap: in maintenance and asleep the recorder keeps one frame a second of each of the board's streams
      (`[loops.record]` quiet_every_s), and every frame for quiet_after_s after anything changes. By the bytes of boot
      57's 2.3 hours of maintenance and sleep that takes 18.2 MB an hour to 7.8. What is left there is not the board's:
      the status lines of the log every two seconds (2.5 MB an hour), a 16-byte record 30 times a second (2.3; its kind to
      be named), `TIMES`, and the mind's own frames to the board five times a second. The learning stages that read
      these streams take him at rest as means over minutes (`source_lags` counts only samples no further apart than
      `[loops.cross]` gap_ms and only where something moved; the pack's stages go by `BATTERY_MV` once a second already;
      the attitude's settling is of the first seconds after a start, which are kept whole): read from their rules, not
      yet run over a boot recorded so. Over such a stretch `kilo.logs stages` has one reading a second where Kilo had
      every one, so what it makes again there is not what he recorded.
    - To close: the first boot recorded by this build with an hour of sleep: `python -m kilo.logs refresh`, each learning
      stage's rows against the boots before; `kilo.logs stages` told which stretches were kept thin (the block's
      `skipped`) so that it does not hold them against the recorded beliefs; then the log's status lines as records.

639. **The mind setting the camera has not run on Kilo.**
    - Gap: the mind writes the sensor's exposure, gain and frame length and switches its automatics off
      (`kernel/mind/camera/sensor.h`, `vision/light.h`). On Kilo only reading has run, of the exposure and the gain. The
      switch (0x3503) and the frame's length (0x380E/F) are taken from the third-party driver's code, which writes them
      at the start; the mind has never written a register of this sensor, nor read those two. Whether a write in the
      middle of a frame is taken whole, and whether the sensor's white balance or anything else of its own goes on
      changing the picture's brightness with the automatics off, is not known.
    - Why: a register that is not what the code takes it for gives a black or a white picture, or a picture rate that
      stands still.
    - To close: the first boot with it: `EXPOSURE_SET` all SET with the frame's length read back as 2099, 4198 or
      8396 and by hand 3; `EXPOSURE` equal to what `EXPOSE` asked; `SIGHT_LIGHT`'s brightness near 90 in a lit room;
      the frames' times (`FRAME`) 61.7, 123.4 and 246.8 ms apart as the frame's length says; `EXPOSURE_SET` took_us
      under 5000. A GAVE_UP in it says which of these failed (`python -m kilo.logs sight`).

640. **The sensor's lag is from memory.**
    - Gap: `[loops.light] lag_pictures` 2: a setting written after picture n is taken to be in force from picture n + 3 on.
      From memory of what Linux's camera stack takes for this sensor (two frames for exposure, gain and frame length
      alike), checked against nothing. The exposure, the gain and the frame's length may each have their own.
    - Why: with the lag wrong by one the smear of the pictures at each change is put to the wrong exposure, and a
      picture exposed long while he already turns is taken for sharp, or a sharp one for smeared.
    - To close: `LIGHT_RESIDUAL` lag of the first boot in which the mind sets the camera (`python -m kilo.logs sight`
      counts the steps by the pictures they took to show); the number into the model; then a learning stage that keeps
      it (item 648).

641. **The numbers of the camera's loop are chosen.**
    - Gap: every number of `[loops.light]`: the brightness steered to (90), the brightness a picture needs while he
      turns (30), how much of a picture may clip (5 %), the dead band, the step, when a longer frame is worth it and how
      long it may be (four times), how long he must be still for it (a second and a half). Chosen on a made room and sensor
      (`kernel/host/tests/test_light.cpp`); the two levels from boots 57 and 59 under the sensor's own automatics (38
      points a picture at a level of 74; 14 at 20 to 30, 28 at 30 to 50).
    - Why: the trade between light, smear and how often a picture comes decides how much he sees.
    - To close: a run in a dim room and one in a lit one with the loop on: points a picture against `SIGHT_LIGHT`'s
      level and exposure, standing, looking and walking; the pictures said BLURRED at the start of each look.

642. **The sensor's noise is measured at one gain.**
    - Gap: `[model.camera]` noise_read and noise_shot are from pairs of still working pictures at a gain of 15.5 (boots
      57 and 58, through the picture store); that the noise goes with the gain as the model has it is taken. The gain
      above 15.5 (the register takes up to 63.9) is not used: what it does to a picture has not been seen. `points`
      holds a corner against the model's noise times how the noise measured on Kilo has stood to it (`SIGHT_LIGHT`
      noise, `LIGHT_RESIDUAL`), within a factor of four, so a wrong model is caught there for now.
    - Why: the bound that keeps corners of noise out, and the one for "too dark", stand on it.
    - To close: `SIGHT_LIGHT`'s noise against its gain and level over a run in which the loop used many gains; the two
      numbers fitted from it by a learning stage (item 648); a short run at gains of 16 to 32 to see whether they give
      more than noise.

643. **How strong a corner must be in a dim picture is chosen.**
    - Gap: `[model.points]` corner_spread (128: the spread of levels from which the full bound holds), corner_noise
      (ten times the noise's own score) and dark_spread (eight times the noise). On boot 58's 565 working pictures
      (level 10, gain 15.5; every square asked, no tracks) the old absolute bounds gave 2.4 points a picture and called
      393 too dark; these give 16.3 and call 2 too dark. Of a picture's points 28 % are found again within 1.5 px a
      second later with the gyro still (36 % of the old bound's few; his head may have turned between the two, which
      the pictures a second apart cannot tell). With corner_noise 5 it is 23.5 points and 25 %, with 3, 28.3 and 23 %:
      what the lower bounds add is found again half as often.
    - Why: too low and tracks begin on noise and die; too high and a dim room gives nothing, as in boot 58.
    - To close: `python -m kilo.logs corners` on a sight session in a dim room: points a picture and the share found
      again, for corner_noise of 5, 10 and 20; pictures with the lens covered (they must give none).

644. **A line's time is worked out, not read.**
    - Gap: `[model.camera]` line_us 29.397: a picture every 61.704 ms (every boot) over the 2099 lines the start writes as
      the frame's length. The third-party driver's own clocking has a line at 31.749 us, which would be a picture every
      66.64 ms: one of the two is off by 8 %, and the frame's length has never been read back. If the sensor held another
      length than 2099, the line's time, every exposure in ms and rows_ms would be off by as much. Recordings before
      format 41 carry the driver's figure in `EXPOSURE` line_ns: their exposures read 15.94 ms where 14.76 is meant, and a
      replay of them takes the smear 8 % long.
    - Why: the smear of a picture and the row a point was read at both go by it.
    - To close: `EXPOSURE_SET` frame_lines of the first boot (2099: the line's time stands); then the frames' times at
      twice and four times the length, which give it again.

645. **The frame's own length comes back late when he begins to move.**
    - Gap: still in the dark for a second and a half (`slow_after_ms`, longer than a look rests) the frame is two or
      four times as long (123 or 247 ms). When he or his head begins to
      move the worker asks for the frame's own length between two pictures (`vision::light_moves`), but the frame
      under way ends first and the sensor is `lag_pictures` late: by the model up to 0.37 s (twice) or 0.74 s (four
      times) of pictures exposed too long for the turn. `points` says them BLURRED; `follow` drops a track not seen
      in more than `lost_pictures` in a row, so the tracks of the still picture do not live into the move.
    - Why: a move after a pause in a dim room begins with no points followed.
    - To close: the run of item 641: BLURRED pictures and tracks dropped at the first move after each pause; then
      either the mode asks for the frame's own length before it moves (the request path knows the move is coming),
      or slow_most 2.

646. **Lamps that flicker with the mains are not in the model.**
    - Gap: the loop takes any exposure. One that is not a whole number of the lamp's half periods (10 ms at 50 Hz, 8.3
      at 60) gives bands across the picture that move from one picture to the next, since the rows are read one after
      another. The sensor's own automatics had 14.76 ms, which is neither, so whatever bands there are were there
      before. Not looked for in the recorded pictures.
    - Why: bands that move are followed as if they were the room, and read as noise between two still pictures.
    - To close: the row means of two still working pictures under the room's lamps (through the picture store): a
      stripe pattern that shifts; if there is one, exposures in whole half periods when the light allows.

647. **What is counted in pictures takes longer while the frame is long.**
    - Gap: with the frame two or four times as long a picture comes every 123 or 247 ms, only while he is still. Counted
      in pictures, and so slower then: `[model.follow]` lost_pictures, `[loops.map]` lost_pictures, stray_pictures and
      key_gap, `[loops.grid]` floor_every, `[loops.explore]` choose_every (a choice every 1.5 s where it was 0.37),
      `[loops.light]` settle_pictures. `follow` marks a track as moving otherwise than the turn by `own_px` a picture,
      whatever the time between two. Taken by the time: the estimator's steps, `self_motion`'s and `follow`'s turn,
      `follow`'s prediction of what a track does beyond the turn, the stages' deadline, the smear. The deadline was
      a fifteenth of a second after a picture, 5 ms later than the next one really comes (61.7 ms): with the true
      time `map_adjust`, whose budget is 30 ms, would have been left out in 258 more of its 3543 runs of boot 58
      (`where_now` and `grid_now` in one more each), by the recorded times of its runs.
    - Why: a mode that waits for so many pictures waits four times as long in the dark.
    - To close: each of them as a time, or shown harmless, by whoever owns it.

648. **Nothing learns the camera's numbers from the recordings.**
    - Gap: the loop measures the sensor's lag (`LIGHT_RESIDUAL` lag) and its noise (`SIGHT_LIGHT` noise) on Kilo, and
      `python -m kilo.logs sight` prints both; no row of `[learning]` takes them over the boots and tells or sets
      `[loops.light] lag_pictures`, `[model.camera]` noise_read, noise_shot, black_level and line_us.
    - Why: a number a person must copy from a report goes stale.
    - To close: two learning stages over `SIGHT_LIGHT`, `LIGHT_RESIDUAL`, `EXPOSE` and `FRAME`, in the form of
      `neck_turns` and `neck_learn`, once a boot with the loop on is in `data/`.

649. **The loop's replay over a recording is whole only in a sight session.**
    - Gap: the stage `light` runs again over a recording's whole working pictures (`kilo.logs stages`), and what it
      measures of a picture is held one to one against `SIGHT_LIGHT`. What it asks goes by the pictures before as
      well, and outside a sight session a recording keeps one working picture a second: the asks are counted, not
      held. A working picture's last part is also recorded some passes after the registers were read again, so the
      replay hands the stage registers a picture or two newer than he had. The writes to the sensor (`EXPOSURE_SET`)
      are hardware and cannot be made again.
    - Why: a loop that cannot be played again cannot be tuned on what he recorded.
    - To close: the level, the turn and the registers of every picture are in `SIGHT_LIGHT` and `EXPOSURE`: the act
      alone made again from those records, picture by picture, and held against `EXPOSE`.

650. **A lamp or a window in the picture darkens the room around it.**
    - Gap: the loop holds the level that 5 % of the picture are brighter than under 235 (`clip_pct`, `bright_most`). In
      boot 57's lit room the brightest hundredth was clipped in more than half the pictures at a mean of 71 under the
      sensor's own automatics, which look at the mean alone. How much of a picture his lamps and windows take is not
      measured; where it is more than 5 % the loop will hold the room darker than the automatics did.
    - Why: the points are in the room, not in the lamp.
    - To close: `SIGHT_LIGHT`'s level, bright level and clipped share over a lit run with the loop on, and the points a
      picture against boot 57's 38.

651. **What the floor reads is learned from one boot, and the stage's own numbers are chosen.**
    - Gap: `[model.sensor]` floor_answer_deg, floor_late_mm, floor_under_mm and floor_over_mm are from boot 58 alone: 262
      readings in 19 looks down, standing, the beam 49 to 62 degrees below level (`python -m kilo.logs floor`). No other
      boot has a reading taken standing with the head down and the floor answering (boots 31 to 52 read 54 to 63 mm at
      that beam, but lying: the board says the standing posture while he still lies, and the stage now goes by what it
      put out for his legs, `JOINTS`). So no boot is left out to hold the numbers against, and they are written from one
      boot (`[loops.floor]` boots_min 1; the rest of `[loops.floor]` chosen by hand on that boot and on made nods,
      `kernel/host/tests/test_floor.cpp`). The window's near side is 2.4 mm, under the 4.3 mm the readings step by.
    - To close: the slow nod (`kilo measure nod --host`) on the wood floor in two more boots, nothing within a metre;
      then boots_min back to `[loops.evidence]`'s, and the spread of each number with one boot left out.

652. **Where on a smooth floor the echo comes from is not known.**
    - Gap: the readings give the reading against the beam's angle, one curve. The part of the cone that answers, the
      sensor's own zero and its place in the head move that curve alike over the 13 degrees recorded, so the fit's
      -9 degrees and 12.6 mm stand for all three together (their fits go together by +0.99). The readings come in steps
      of 4.3 mm (half a wave), up to five steps late: a weak echo. A smooth floor throws the beam away and can answer
      only from straight below the sensor, through the beam's skirt, 28 to 40 degrees off its axis: that would read as
      his height and some waves more, grow as the beam goes flatter, and stop near 40 degrees off, which is what was
      recorded. Lying (the sensor some 31 mm up) it read 63 to 75 mm, which every form fits. The place taken as heard
      is where the cone's near rim meets the floor, 2 to 4 cm ahead of the point below the sensor: if the echo is from
      straight below, that much ground is taken as heard that was not. It holds no walk either way (item 630).
    - To close: the slow nod three times in one run (`data/plan.toml` slow_nod): on the bare floor, with a folded
      towel on the floor from 12 cm ahead of his front feet on, and from 8 cm on. `python -m kilo.logs floor FILE` lists
      each look down by itself: if the floor's echo stays in all three it comes from under his head; if it goes with the
      towel at 12 cm it comes from ahead, where the fitted ray meets the floor; if only at 8 cm, from the cone's near rim.

653. **The floor's rule is recorded over 13 degrees of beam, on one kind of floor.**
    - Gap: beams of 49 to 62 degrees below level, the wood floor. The two flatter looks down (21 and 40 degrees) and a
      floor that answers them (a rug) were never recorded: there the rule rests on its form, and it reads far (some 35 cm
      at the shallow look where the cone's near rim meets the floor at 13). The made floors answer as the rule says, on
      both models: where the near rim meets them, with the rule's reading; whether a rug does nobody knows. The window is as wide at every angle as it was at the steep one.
    - To close: the slow nod on a rug, and on the wood floor: `python -m kilo.logs floor` gives the reading at every
      angle; if the two floors read by different rules, the rule needs the floor's kind.

654. **The floor's echo lying is not held against the rule.**
    - Gap: lying, the sensor is some 31 mm up and reads 63 to 75 mm (boots 57, 59); the learned rule gives 56. It is a
      second height, which would help tell the echo's lateness from its angle, and the stage leaves it out: it takes
      his height as standing (`cross/checks.h` height_at) and counts only readings taken standing.
    - To close: his height by the posture he is in (`engine/posture.h` posture_moment for REST), in `height_at` and so in
      the guard's rule too (today every reading is the floor's while he lies, item 637), then the lying readings as rows
      of the same stage.

655. **On a smooth floor he walks and turns on assumed ground, with one check under his head.**
    - Gap: the owner's wood floor answers only the steep look (item 630), and what that look hears lies under his head,
      in a strip narrower than his feet stand: by hearing alone it holds no walk and no turn. By the owner's decision
      he does not stand still there: at each stand, once the steep look has been held from side to side and the floor
      answered it all the way (its echo in half the readings or more, none or one from beyond in a tenth at most:
      `[loops.footing]` answer_share, end_share), the ground 15 cm about his feet is taken on assumption, recorded as
      assumed (`FOOTING` ASSUMED with ANSWERS), and he walks a leg of some 8 cm, his head level so that the distance
      guard sees ahead, or turns, and looks again. Where the steep look gets no echo under his head, nothing is assumed
      at that stand. What this does and does not protect: an edge that crosses the strip under his head, 7 to 9 cm
      ahead of his shoulders, is heard at the stand before it; an edge beside him, behind him, or along his way
      outside that strip is not, and a turn's swing is never heard. On the made tops that answer only steeply the
      feet that went off are counted in the tests' output (`kernel/host/tests/test_explore.cpp`, `on_a_table`) and not
      held: tops that answer as his wood floor does (65 degrees) had a foot off in 6 of 25 on the frozen model and in 10 of
      25 on the real neck, among them the corner on the diagonal, the slanted edges, the round top and the steps down
      of 20 and 40 mm. Held is that no foot goes off where nothing was assumed, and that assumed ground is recorded
      as such. Assuming less ground trades them against his going on: 12.5 cm about his feet (`assumed_mm`) has a foot off in 5 of the
      25 on the real neck, and on the made wood floor he goes 0.2 m in 10 minutes where 15 cm gives him 0.7 m; 10 cm
      is no safer than 12.5. end_share is chosen from one boot's readings.
    - To close: the first runs on the wood floor: `FOOTING` (assumed, answers) against where he went; a table with a
      smooth top, with the owner beside it: where his feet were when the steep look first lost its echo.

656. **The shortest stride that carries him rests on five walks of one cycle.**
    - Gap: `[loops.explore]` stride_least_mm 16: boot 58's walks pushed 8.9, 8.9, 13.0, 13.8 and 17.9 mm and went 2, 0,
      6, 10 and 15 by the distance sensor on a wall 3.9 m ahead. Each was one cycle, with sits and stands between two
      of them. `STEP_RESIDUAL` says nothing: no stretch had sight.
    - To close: from 60 cm straight at a wall, head level: ten of the shortest steps, then ten at the walk's own stride
      (`kilo.logs wall`).

657. **The head's one owner: what has not run on him, and who never lets go.**
    - Gap: a posture move no longer drives the pan and the tilt; the head is asked to the posture's own place by
      `SET_HEAD` at the rate of his looks (`request/request.h` head_rest). Lying down, his head therefore reaches the
      floor after his body does (0.7 s at 120 deg/s, 2 s while sight is in use), where it went down with the first
      stage; the move was judged on the model with the head where it was. Not run on Kilo. A look of the laptop's or of
      the measuring sweep stays in force until another look replaces it; the board's own posture changes (the
      calibration pose, waking from limp) still move the head at the board's pace.
    - To close: `JOINTS` of the head through the stands, sits and lie-downs of the next run: no more than the look's
      rate in any second; whether he lies level with the head coming down late.

658. **What his own look turns the beam onto is not what came close: judged by the beam's turn alone.**
    - Gap: in the exploring mode a blue or red zone entered while his own look has just turned the beam (more than
      `[loops.range]` own_sweep_deg in the window an approach is judged over, `perception/approach.h` beam_deg) gets no
      look at it, no sit and no backing off (`guard/guard.h` GuardHost::looked_at). A hand that comes close in the same half second is taken for
      what he looked at, until it comes into the red zone or the zone clears and is entered again.
    - To close: `GUARD` records of the next runs: every blue entry left alone for this reason against the pictures.

659. **The rear-up leans the same way every time and loads one servo past what it holds.**
    - Gap: boot 59: five rear-ups by key A1, four stopped by the watch (roll 4.2 to 9.2 degrees off, always the same
      way), two tumbles with three hard landings (462 deg/s, 3.4 g), two get-ups at the first try. The right hind
      shoulder was asked 1.43 kg cm where a servo holds 0.90; the check let each play begin as a first try.
    - To close: the centre of mass to his right as the recordings bound it (`[model.correction]` com_dy_mm), then the
      rear-up's plan again; the owner's decision whether the key refuses until a try has held.

660. **Thrown with nothing placed he begins anew, and adrift he waits by the clock.**
    - Gap: after a lift or a fall with no placed landmark in his map he lets the map go at once and goes on by his steps
      and the gyro (`map/estimate.cpp` thrown_off); adrift for `[loops.map]` adrift_most_s he lets the map go whatever
      his pictures showed, where it counted only pictures that could be held against it. So a map from the card is let
      go after two minutes in a dark room, where it would have been kept until there was light.
    - To close: the first boot that starts with a map on the card in a dim room: whether two minutes were too few.

661. **He startles once or twice in ten minutes with nothing near.**
    - Gap: on the made smooth floor with walls 1.5 m off, nothing moving, he startled twice in ten minutes on the frozen
      model and once on the live one (`kernel/host/tests/test_explore.cpp`, `test_a_smooth_floor`), each time cutting a
      small move of a pause. Not followed up. The approach is judged over the ranges of a short window and counts the
      beam's turn only from the first range in it (`perception/approach.cpp`): a range that appears after his head has
      moved, beside one from where it was, may read as something closing fast.
    - To close: the `APPROACH` records about those two startles; then the beam's turn over the whole window
      (`Approach::beam_deg`, which the guard's rule already goes by) in place of the turn since the first range.

662. **What is counted in pictures runs slower while the frame is long, and the head's sweep is as fast in the dark.**
    - Gap: the mind now sets a longer frame in a dim room at rest (the camera's loop), and a look goes at the rate the
      light allows (13 deg/s in a room as dim as boot 58's, 45 in a lit one). Counted in pictures, and so slower then:
      a choice every `[loops.explore]` choose_every pictures, the floor about his feet said every `[loops.footing]`
      floor_every, and `[loops.map]` lost_pictures, stray_pictures and key_gap. `[loops.explore]` look_dwell_s 0.7 s
      is over a second of waiting at a long frame. The measuring sweep and the nod go at fixed rates
      (`[loops.measure]`), whatever the exposure. The exploring mode's own waits scale with the look's rate (a look's
      timeout is its way over that rate), and the made rooms ran at the dim rate; nothing was run at the lit one's.
    - To close: those counts as times; the sweep's rate from the exposure in force; the made furnished room once
      with a lit room's exposure.

663. **On assumed ground his legs are 3 cm long.**
    - Gap: on the made floor that answers as the owner's does he went 1.1 m in 40 legs in ten minutes, on both models:
      under 3 cm of true way a leg, one leg every 15 seconds, with a steep look from side to side before each. The
      ground assumed is 15 cm about his feet (`[loops.footing]` assumed_mm); a step's length, the share his steps may
      carry him further, the stop's own way and the share of his push that he goes come off it. That is not what a
      person calls walking. A longer leg needs evidence further on: his head held steeply down as he walks, the leg
      going on while the floor under his head keeps answering and ending where it stops, with the distance guard blind
      to what stands ahead for as long (the steep beam meets the floor 10 cm on).
    - To close: that leg, in `behaviour/explore.cpp` and `map/footing.cpp` (the assumption carried on by the echo under
      his head as he goes), with the made rooms' walls and tops; or the owner's word that assumed_mm may be larger.

664. **After a fall he may take most of a minute to find himself.**
     - Gap: eight made falls after 100 s of exploring, on the real neck: found after 2 to 48 s, 4 to 170 mm off; on the
       frozen model 1 to 33 s. The build before took about a second in all of them. He stands and looks meanwhile; sight
       moves him nowhere until he is found.
       The piece of map he makes meanwhile has room of its own and costs the old one nothing.
     - Why: his map's 64 keyframes are full after some 45 s. From then on each new one pushes an old one out, and the
       landmarks begun from it go with what they look like: of 632 landmarks he could be found by at 32 s, 292 are left
       at 100 s (1020 and 564 before: he looked and walked less, so the map wore out later). Where he falls, few of
       those left are in view.
     - To close: the map's storage for more than one room (items 488, 519, 629), where a keyframe is kept for what only
       it can recognise.

665. **An echo that is not quite his floor's makes the middle look count as silent.**
     - Gap: ground is assumed on a smooth floor only when the middle look had no echo of his own floor
       (`map/footing.cpp` between_heard); an echo from where a floor could answer, but outside the learned window, does
       not count as one. A top that answers from another distance than the floor the window was learned on is then taken
       for smooth.
     - Why: he would assume ground on a table he could have heard. Counting every such echo may leave him standing still
       on a smooth floor instead: which it is on real floors nobody knows.
     - To close: the slow nod (`kilo measure nod`) on two floors and a table: what the middle look reads on each.

666. **The guard's furthest floor echo at a shallow angle rests on angles never recorded.**
     - Gap: the floor's echo is learned from one boot with the beam 49 to 60 degrees down. With the head only a little
       down the guard takes readings out to about 45 cm for the floor, where it was about 20.
     - Why: a thing 20 to 45 cm off is seen late while his head is on its way up. The near limit, where he stops, is as
       it was, and with the head level nothing changed.
     - To close: the slow nod's readings between level and 49 degrees.

667. **The push-up is still the original's.**
     - Gap: the owner asked for it to be redesigned; it is played from the original's poses, past what his leg servos
       were seen to hold (item 442).
     - Why: it ends in a stop or a fall where a push-up he can do would be a trick.
     - To close: a push-up made on the model, within what the recordings show he holds; the owner watches it once.

668. **Getting up after being switched on lying on his side has not been seen in a recording.**
     - Gap: he is to refuse to get up by himself then (`LEFT_LYING`, `state/owner.cpp`) and to get up when a person
       presses B1. It is tested on the computer only.
     - Why: it is the rule that keeps him from thrashing while somebody works on him.
     - To close: one boot switched on on his side, left a minute, then B1.

669. **The dynamics do not tell how he rocks in the walk and the trot.**
     - Gap: of his rocking about his own mean (`kilo model steady`) they tell 96 % of the crawl's roll, and of the
       walk's and the trot's 2 and 20 % of the roll and nothing to 8 % of the pitch: hardly more than the mean itself. How
       far he rocks they have about right in the roll and at six tenths in the pitch, and when, to a tick or two. A share of
       what is left is a lean that stays for a whole walk. With the balance in the loop (the same gains as his in every
       recording) the board corrects half as much as his does in both gaits.
     - Why: a balance gain chosen on dynamics that rock less, and are corrected less, than he is, is chosen for another cat.
     - To close: what the dynamics leave out put in one at a time (the sensor's delay and noise, a servo's slack and the
       most it gives, how feet and floor give), each kept for what it tells of walks it was not fitted to; his weight as he is now (item 50).

670. **How he comes back from a push is in no recording.**
     - Gap: nothing says how far a known disturbance leans him, or how long he takes to settle, on him or on the dynamics.
     - Why: it is what the balance's gains are for; a steady walk hardly tests them, for most of his rocking is inside
       their 2 deg band.
     - To close: the same small lean asked of him and of the dynamics, with the balance on, and the two answers held
       against each other; then the pushes by hand (`pushed_standing` in the plan).

671. **His head turning, he is lost: what he knows lands further off than is allowed for.**
     - Gap: boot 61 gone over again with the map's size mended: some 350 landmarks placed, and he is lost in some 70 to 80 % of
       the pictures, though his feet had not moved. In 27 of the 29 times he is lost the landmarks are in the picture and land 20 to
       90 px from their place as the head turns. `seen_px` (0.6) allows a track 2 px; held to 4 px, 2 % of the tracks miss where
       43 % did, and he is lost half as much. The neck's numbers alone (`pan_scale`, `tilt_scale`, `late_ms`) do not mend it.
     - Ruled out on boot 61, every track let in (`seen_px` 10), by what is left of the landmarks' places: the head's motion and its
       lateness (6.4 px rms while the picture stands, 7.5 to 9 while it turns); one wrong number of the neck or the lens (shares,
       axis, focal length, distortion, the camera turned on the head: none takes 7.1 px below 6.7); the servos' slack or his
       attitude (what a whole picture shares, shift and roll, is about a quarter of the square in either boot). Once the camera
       has turned 2 degrees or more from the view a point was first seen in, 35 to 60 % of the squared miss is shared by all
       points of that keyframe: which way the camera looked when they were placed is off by about a degree (5 to 6 px), and
       nothing allows for it. The rest is a heavy tail of few points (the middle one misses by 1.5 to 3 px).
     - Boot 60 was lost for another reason as well: after a throw the doubt of his place in the old map went into the new piece, and
       nothing he saw could get a distance. That is mended; what he would then have done his recordings do not show, as he
       did not walk.
     - Not shown: whether he is where he then says. A wide gate also hides a place that is wrong.
     - Tried, and not in force: the keyframe's doubt as noise of each point (boot 61 lost 26 to 33 %, but on a made second boot
       he held himself to be up to 2.8 m off, and the gyro's drift is no longer found); the same in the gate alone (his heading
       wanders by 6 degrees where he stands); his heading let go a little by each degree the neck turns, 0.03 to 0.1 deg^2 a
       degree, and the same up and down (boot 61 lost 27 to 40 %, heading steady to 0.8 to 1.5 degrees, half as many landmarks
       again; but made runs, where the neck is perfect, go past their limits).
     - To close: the last of these, with made runs whose neck is off by as much as his own, so that what it costs and what it
       buys are both seen; the check on Kilo's recordings is his place and heading over boot 61, where he stood still.

672. **Propped on his nose he has no way up.**
     - Gap: after the angry trick in boot 61 he was on end, nose down 63 degrees, and every way to a stand was refused ("no step
       leads from there"): he went limp and a hand put him down. The righting knows his back and his sides.
     - To close: a way down from on end, made on the model, or going limp and then the righting from how he comes to lie.

673. **Two falls are stopped only once he has fallen.**
     - Gap: in boot 60's play_dead and boot 61's angry trick the watch's stop comes after the board's FELL. The angry trick is
       expected nose down about 30 degrees there, so its room was still wide when he went over.
     - To close: what the watch held against the model in the second before each, and whether the model's own pose could hold
       at all; the two then leave `AFTER_THE_FALL` (`tools/tests/test_watch_stage.py`).

674. **Set down in the room he knows, one find in twelve puts him in the wrong place.**
     - Gap: 60 made lifts of up to 57 cm and 120 degrees in furnished rooms: found in the old map in 59, 5 of them more than 15 cm off at that
       moment. The map he had takes no keyframe from where a hand has him (`Estimate::in_hand`: tipped, or turned with his legs held
       still), and one that landmarks from before it speak against (`Key::doubted`) does not bend what the map held (`map/adjust.cpp`).
     - Why: a find is believed by how many looks land where one place of his puts them, not by how well they fix that place.
     - To close: a find believed only when the landmarks that say it fix the place as well as it says.

675. **Set down near a thing, unsure of his place, he neither turns nor walks.**
     - Gap: on a made wood floor, set down with a box some 24 cm ahead to one side, with the floor known about his feet: what he is unsure
       of his place (some 9 cm after a find) comes off the room a turn and a leg are given, nothing is left on offer, and he stands
       and plays his small moves for a minute and more. It is safe, and looks like being stuck.
     - To close: where the thing lies from him is known better than where either lies in the map: the room kept from what he
       sees from where he stands now by what that is unsure of, not by his place's.

676. **Carried to another room, what he sees there may still go into the map he had.**
     - Gap: kept level, and he not turned: in 22 of 48 made carries, begun at different moments of his looking about, the landmarks he begins in the
       new room hold him before he has missed those he had for `lost_pictures`; he is not lost as he is set down, nothing says he is
       elsewhere, and both rooms are one map. In the other 26 he goes by a piece of his own within 15 s. Of the 22, 3 told him so later,
       within two minutes; while the floor he knew was held back for longer (`unseen_wait_s` 15 s and the floor then let go) it was 13 of 20,
       for he stood and looked where now he walks on. Rocked in the hand on the way, one
       keyframe of the new room stays in the old map in 5 of 60, taken in the moment before he was lost.
     - Ruled out: counting what he has taken from the last picture tied by landmarks to all before it. It takes the one keyframe
       out (0 of 60) and none of the others, and where the floor answers steeply only or never he explores a fifth to two fifths
       as far, since a fast look round breaks that tie too.
     - To close: that all he followed is gone from one picture to the next while his head hardly turned is a reading nothing takes.
       With his own head's turn explained (item 671) it would say he was moved.

677. **Slid by a hand as he walks, he goes on over floor he knew before.**
     - Gap: his steps carry the floor he knows along, and sight is asked only where he stands. In made rooms, slid by 50 mm in the middle of
       a leg, his legs then moved over places from before the slide in every run in which he was walking, and slid by 100 mm in
       about two thirds. At an edge that is a foot off it. `test_slid_as_he_walks` counts it.
     - To close: what sight says of each picture's step held against the step his feet give: a slide is the part no step explains, and
       the floor is let go when that is more than a step may be off.

678. **Exploring, a hand that stops at his face is often not answered.**
     - Gap: what the beam reads just after a turn of his own head is taken for what he turned to (`Mind::looked_at`), and a zone entered
       then is not looked at again: the guard acts on entering it. In the exploring mode his head turns most of the time. In made runs a
       hand came to 60 mm before his sensor in a small move of his and stayed there 8 s, wherever his head turned: the guard or his
       startle answered 109 of 227 (81 of 226 while the small move's own turn of the head did not count as a look). The small move itself
       gives way 0.2 s later in the middle for a hand at 400 mm/s and 0.9 s later at 1000, 5.7 s after the hand is near at the latest (3.3).
       A walk at it stops as for anything.
     - To close: what entered a zone during a look of his own asked again once the beam rests: nearer than his grid has anything
       there, it came.
