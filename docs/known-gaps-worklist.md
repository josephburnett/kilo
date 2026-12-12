# Known gaps: the worklist

The known ways the body model and the system are wrong, unmeasured or
unfinished. Emptying it comes before new features. Remove an item in the
commit that closes it; add one when a run disagrees with the model.
`kilo model show` says which numbers are measured; `kilo log learn` reads
items 2, 5, 6, 23, 24 and 27 from the recordings.

## The body model

1. **Tail direction.**
   - Gap: `[model.tail] sign` +1 is unmeasured; one sighting says -1, the
     scratch's roll +1.
   - Why: 1 mm of centre of mass; the scratch's roll.
   - To close: the self-measurement's tail experiment.

2. **What a leg servo holds, and at what voltage.**
   - Gap: `hold_kgcm` 0.9 is an estimate; `hold_over_s` 1.0 is fitted to
     seven plays of one move. Peaks up to 1.08 kg cm held, from 1.57 sagged.
     Rear-up stands held 2.9 s at 0.81 and gave way after 0.65 s at 0.86 to
     0.93. Every sag was on a pack above 7.8 V, so
     the voltage's part is unseen.
   - Why: too low refuses moves he can do; too high folds a leg.
   - To close: holds at 0.9 to 1.4 kg cm on a full and a low pack, then the
     fit (`kilo.measure.hold`).

3. **Each servo's own behaviour, and the sway.**
   - Gap: per-servo lag, speed and give are defaults; the sway is 0. The get-ups fit a left hind servo 1.3
     to 2.1 times as soft; a recorded rear-up rules that out.
   - Why: an uneven servo rolls him unpredicted.
   - To close: the self-measurement's quick lifts, then `kilo model fit`.

4. **The rear-up is more nose up than the model before the rise.**
   - Gap: 3.9° at the end of the settle, 5.5° in the gather; the legs' give
     does not explain it. The stand itself matched (67.2 against 68.5).
   - Why: the rise's margin and load start from that pose.
   - To close: a held settle pose; `com_dx_mm` and the hind zeros.

5. **Centre of mass to the side, and the lean on the stand.**
   - Gap: `com_dy_mm` is 0, not weighed. The predictor's verdict matches
     every play near the edge only from -4 to -3, to his right (the pee
     went over; the scratch, paw wash and kick held); not applied, since
     it changes the rear-up's plan and the walks. No held
     attitude can measure it: on rigid legs a lean on three or four feet
     is the feet's geometry. On the hind feet and the tail the lean changes
     side with the stand: knees -63 0.6 to 1.7° left, knees -80 3.8° left,
     knees -110 1.6 to 3.7° right. The model's lean there moves 1.3 to 1.8°
     per degree of a hind shoulder's zero, 0.6 to 0.9 of a hind knee's, the
     same way at every stand, so no fixed zero leans it both ways; a hind
     servo's give whose load turns with the knees' bend could (inference).
     The model counts the most lean seen (`tripod_lean_deg` 3.7).
   - Why: every tip to the side.
   - To close: the kitchen scale under the left feet and the right feet
     (`com_dy_mm` to half a millimetre); servo give in the predictor's rest,
     fitted to the stands.

6. **Tilt sensor offset, and what held poses keep.**
   - Gap: standing level the sensor reads 2.3° nose down and 0.5° roll
     (`imu_pitch_deg`, `imu_roll_deg`): mounting or leg length, unknown.
     Against the model, measured roll less predicted: standing -0.4 ± 0.5°
     (18 holds), sitting -1.7 ± 0.5 (23), walks +0.3 to +0.8. The sensor is
     one offset for all three, so the differences are the legs. No leg
     joint's zero explains them: fitting one to three of the eight zeros
     with the sensor's offset predicts the moves left out no better than
     the offset alone (1.2 to 1.5° rms against 1.5), and the best set
     changes with the moves left out. `kilo log learn` prints every held
     pose's residual (poses).
   - Why: it is added to every prediction.
   - To close: the phone's level on the frame held level on blocks, the
     legs off the ground: the sensor's own offset, both axes; what is left
     in each stance is then the legs'.

7. **Ground travel of the trot and the crawl.**
   - Gap: the trot's and crawl's ground fractions are 1; the walk's 0.73.
   - Why: he covers less ground than planned.
   - To close: a trot and a crawl toward a wall, then `kilo log wall`.

8. **Turning.**
   - Gap: `steer_turn_frac` 0.13 (walks suggest 0.31); the trot's turn
     rests on one turn, the crawl's on none.
   - Why: he curves until the heading hold has learned.
   - To close: straight walks with a known steer, turns in place in the
     trot and the crawl.

9. **Foot rectangle length.**
   - Gap: the model has 123 mm front to back; a tape says 133, the
     self-measurement 132.
   - Why: every stability margin is computed in it.
   - To close: a fore-aft lean to the tipping point.

10. **Right hind shoulder zero.**
    - Gap: `reseated_rb_shoulder_czp` 88 is read from plays, not the board.
    - Why: it sets where that servo's travel ends.
    - To close: `kilo cal show` and compare.

11. **Estimated dimensions and masses.**
    - Gap: leg link masses, the Pi's position, the frame's inertia, the
      tail's mass, servo strength and friction, most of `[model.outline]`,
      `[model.head]` and `[model.sensor]`, and `pan_sign` are estimates.
    - Why: what touches the floor when he lies.
    - To close: a ruler, a scale, a look at the pan.

12. **Height of the centre of mass.**
    - Gap: `com_dz_mm` 3.4 is fitted to the get-ups, not measured.
    - Why: every margin and load scales with it.
    - To close: the kitchen-scale measurement, then `kilo model scale`.

13. **He pulls to the left.**
    - Gap: walking straight he turns about 3°/s left; the heading trim sits
      at its bound. First suspect: the left hind shoulder one spline off.
    - Why: the hold spends its range on it.
    - To close: a slow walk along a line, the steering test, the horn by eye.

14. **Reach of the left front leg.**
    - Gap: `butt_up` ran its shoulder and knee to the end of their travel,
      unpredicted.
    - Why: unreachable poses look reachable.
    - To close: its stored calibration against the model's; photographs.

15. **Lean on three legs.**
    - Gap: measured roll less the model's, a leg up: sitting, the left
      front paw (the model leans him 9 to 11° right) +3.9 (face wash) and
      +6.5 (hi); standing, the left front (kick) +1.6, the right front
      (paw wash) -1.5, the left hind (scratch, model 12.3° right) -3.4,
      (come here) -1.2. No zero within 5° of any leg joint makes the
      scratch's: the model's lean there moves at most 0.2° per degree. The
      compliant statics (`kilo.measure.statics`, sag 4) fits these no
      better than the rigid rest (2.1 against 1.4° rms).
    - Why: three-legged tricks pass close to the edge.
    - To close: a held three-legged pose per leg in the self-measurement;
      servo give in the predictor's rest.

16. **The self-measurement tips him too little.**
    - Gap: most lifts do not reach the tipping point; its fit (feet 132.8
      mm apart, servo lag 74 ms) makes the walks fit worse.
    - Why: it is how he learns his body.
    - To close: lifts that reach the tip, then a fit the walks agree with.

17. **What the tail tip carries.**
    - Gap: the model has the tip half as stiff as a foot, 76 g on the stand:
      an estimate. The floor's grip shares the weight by how he got there
      (the dynamics' hind shoulders 0.34 kg cm put down at rest, 0.65 risen
      into it; the rigid model 0.47), which neither model fixes.
    - Why: the tip's share sets the hind servos' load.
    - To close: the stand on a kitchen scale under the tail tip.

## The balance

Where the board's balance through the declared support falls short.

18. **The balance on the hind feet.**
    - Gap: the board draws the raised side's hind foot up, at half the
      mind's gain (`tripod_share_256`, chosen on the simulator). On the
      knees -80 stand it held the roll at 4.0° off the model with 1.3 to
      1.9° of correction: what a gain of 0.5 past a 2° dead band gives. The
      roll a drawn-up foot gives is not measured.
    - Why: without it the leaned-on shoulder carries 0.92 kg cm (dynamics).
    - To close: corr_roll, limited and roll on the stand over several
      plays; then the gain and dead band from them.

19. **The rear-up's way down rolls him to his right.**
    - Gap: in the one play down from the knees -80 stand, the roll
      correction let go as "lower" began, and 0.09 s in he turned at up to
      60°/s about his long axis, still 66° nose up. Roll went from 4.4° left
      to 13.5° right in 0.53 s, where the watch stopped him, then 19°; the
      landing levelled him. The nose followed the plan within 9°. Letting go
      would roll him left, so it is not the cause. The dynamics roll him at
      most 5°, whatever the centre of mass or a soft hind leg. A slower
      lower overloads the hind servos. The roll balance now stays on through
      "lower"; on the dynamics that changes the roll by 1 to 2°.
    - Why: the landing, not the plan, saved him.
    - To close: the next plays' roll, yaw rate and corr_roll in "lower",
      with video from the front. A hind foot slipping or one front paw landing
      first would turn him this way (inference).

20. **What the balance cannot take back.**
    - Gap: the correction moves at most 1° a tick (50°/s) through an 80 ms
      filter, and the servos answer 0.12 s later: it trims a lean, not a tip
      at tens of degrees a second. On the hind feet it cannot correct the
      pitch. The planner does not keep moves inside that rate, and the
      watch's limits are numbers per move (the rear-up's roll 9°, pitch
      band 12°, rate 90°/s past the plan), not "past what the board can
      take back" from the model.
    - Why: one rule for every move: stop when the error is past saving.
    - To close: the watch's limits from the correction's reach and rate;
      the planner checking each move's turn rate against them.

21. **Where nothing balances yet.**
    - Gap: a key carries the model's support only when the move has a
      prediction. The get-up has none and declares nothing, also on its
      last frames on his feet. In the walks a foot is always up and on three
      feet, so the board holds its correction without adjusting it.
    - Why: the board should balance whenever something can push.
    - To close: a prediction for the get-up's frames on his feet; a
      correction on three feet through the feet he does not pivot on.

22. **The fall limit on the hind feet and the tail.**
    - Gap: on that support the fall reflex allows 85° nose up so the stand
      may be 70; 85 and its 5° margin are chosen. No play has passed 75 (the
      highest 67.4).
    - Why: it decides what counts as a fall.
    - To close: plays of the stand, their highest nose up and roll there.

## Learned from every run

23. **Tipping margin.**
    - Gap: the margins (7.5 mm for a posture, 3 mm for the rear-up) are
      chosen. On the one path, the rear-up apart, 145 plays held from 0.0
      mm and 7 went over: the pee three times (2.1 mm), hi twice on its
      old way back (0.1, 0.2), good boy (0.1) and a sitting move started
      while he still stood (34.4). No margin separates them. The verdict
      refuses the three pees and the three scratches, which held; with the
      centre of mass 3.5 mm right (item 5) it refuses the pees alone. It
      plays hi's way back
      (sitting to standing in 0.8 s; he rolled onto his left) and good boy
      (the model kept him up on his hind feet; he came down onto his
      front): both leave sitting for another stance, which the rigid rest
      puts at once where he did not go (inference).
    - Why: it decides which moves play.
    - To close: a verdict on a change of stance out of sitting (the trick
      dynamics', or a margin on the move into it); more plays near the edge.

24. **The pack's charge curve.**
    - Gap: `[battery] curve_mv` is an estimate. On a full pack the fall at
      rest is limp 30 mV/min (±17), lying 54 (9), standing 32 (11), walking
      83 (19), a move 185 (43). The same work drains 1.3 times faster at 7.5 to 7.7 V, 3.0 at
      7.3 to 7.5, 6.7 below, against the spec's 0.7, 0.6, 2.1: its knee is
      likely higher (inference). The widest boot spans 1.2 V of 1.8.
    - Why: the low-battery levels read this curve.
    - To close: one boot from full to the low warning, recorded throughout.

25. **What lying and light sleep draw.**
    - Gap: lying 54 against standing 32 mV/min, by less than twice the
      spread. REST in the model is a crouch with the knees carrying twice
      what they carry standing, and asks two joints past their reach (stall
      current, unmeasured). Light sleep wakes the processor 8400 times a
      second, 8000 of them the USB start-of-frame interrupt, unneeded then.
    - Why: how he lies decides how long a pack lasts.
    - To close: three minutes each of REST, STAND and light sleep above
      7.7 V; mask that interrupt.

26. **Getting up from his back.**
    - Gap: the model does not reproduce two failures over his left side.
    - Why: it cannot be planned.
    - To close: more attempts recorded with side, voltage and outcome.

27. **The trot's rock.**
    - Gap: each pair lands where the model's pendulum says the diagonal ends
      upright (`trot_rock_extra_ms` 86, 1.27° rms on 8-tick trots). Above
      150 mm/s every trot ends 2.0 to 2.9° tipped away from the front foot
      in the air, 2.3 to 4.8° off the model. At 144 mm/s the end varies
      -2.4 to +2.0° between boots on the same plan.
    - Why: it tilts every diagonal.
    - To close: trots at 201.6 mm/s with the landing stepped a few mm either
      side; corr_roll compared between boots at 144 mm/s.

28. **Each move's battery near its limit.**
    - Gap: every counted play started on a pack at rest of 7.28 V or more,
      yet the limits reach down to 6.34 V (pop), 6.38 (kick), 6.39
      (handshake). The dip grows as the pack falls (kick 129 mV at 7.55 V,
      351 and 407 at 7.28; scratch 167 at 7.55, 319 at 7.28), so a play near
      its limit likely dips more than the table expects (inference). The
      limits of pop and kick sit less above 6.0 V than their largest
      recorded dip (366 and 407 mV). The floor is the board's CRITICAL trip,
      which latches him limp until a reboot; the limits under 6.5 V start
      while the board warns.
    - Why: a named move started near its limit can latch the board's
      CRITICAL trip.
    - To close: plays of the cheap moves at 6.4 to 6.8 V at rest, their dip
      against the pack's charge; the rule then scales the dip by the charge.

## The system

29. **The keys' screen is a second verdict.**
    - Gap: keys play the original's tricks only if `engine/skill.h`'s own
      screen passes them. It differs from the predictor and the dynamics on
      boxing, high five and hands up (they hold; it refuses) and scratch
      (held on Kilo; both say 3 mm left puts him on his back). No key plays
      the push-up, which rolls him onto his shoulder by the model.
    - Why: one verdict for every move.
    - To close: the owner decides scratch and the push-up; the screen takes
      the predictor's verdict.

30. **No speaker.**
    - Gap: nothing is wired to the Pi's audio jack.
    - Why: sound cannot be used.
    - To close: the owner wires a speaker and amplifier.

31. **The model's params can be set on the body.**
    - Gap: model params set on the body are not read by the mind.
    - Why: the body and the model then disagree.
    - To close: keep, read into the model, or refuse them.

32. **The battery table rests on the card's boot count.**
    - Gap: `[battery.pack]` counts plays by the card's boot number, which a
      new card restarts. Two boots of one number would not be told
      apart. A new pack is known only by `--new-pack BOOT`.
    - Why: the battery gate's limits come from this table.
    - To close (a decision): a boot number kept on the body or carried by
      the card writer, or the pack named in the recording.

33. **The idle layer sits with no posture held.**
    - Gap: none known in the code: with no posture held (a play refused
      after one that ended) the layer goes by where the state estimate has
      him, and does nothing when he is settled in neither. Not yet seen on
      Kilo.
    - Why: moves start from a wrong posture.
    - To close: a random-mode run on Kilo with a refused play in it.

34. **The battery reading rises when the servos go on.**
    - Gap: at 13 of 37 switchings the reading rose 230 to 470 mV as the
      servos went on.
      The board reads the pack against its own 5 V, so a dipping supply
      would lift it (inference).
    - Why: the battery gate judges this reading.
    - To close: a voltmeter on the pack beside the reading; or the board
      measuring its supply against its 1.1 V reference.

35. **Walks and postures are not on the battery rule.**
    - Gap: only moves asked for by name pass the learned limit. Walks and
      postures meet only the body's 6.2 V trip, and the behaviour rests by
      its own percent of the estimated curve (item 24). A fast trot drew
      the pack lowest: 6596 mV after 10 s at 201.6 mm/s.
    - Why: one rule for every move.
    - To close (a decision): the same rule for walks and postures, their
      dip learned per gait and speed.

36. **What Kilo does not record.**
    - Gap: a recording leaves out the boot's date and time (the Pi has no
      clock), the board's servo calibration and live parameters at boot
      (`CAL_VALUES`, `PARAM_VALUE`), the board's own joint angles and raw
      IMU (`JOINTS`, `IMU_RAW`), and the kernel's build options beyond the
      rear-up key and intents. The attitude comes 25 times a second, 50
      while POSE streams.
    - Why: a re-seated servo zero shows in no recording, and a later model
      cannot be fitted to what was never kept.
    - To close: the mind asks CAL_GET and every model PARAM_GET after the
      first HELLO and logs the answers; its first line names every build
      option; a network fetch notes the laptop's time beside the mind's
      uptime in the index.
