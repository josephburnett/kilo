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
   - Gap: `com_dy_mm` is 0, not measured; the first rear-up's falls bound
     it 2 to 6 mm right. On the hind feet and the tail the lean changes
     side with the stand: knees -110 leaned 1.7 to 3.7° right in three
     plays, an older tripod 1.1 to 3.0° left, knees -80 4.0° left. No one
     centre of mass or servo fits all three; a lean that follows the knees'
     bend points at a hind knee's zero or give (inference). The model counts
     the most lean seen (`tripod_lean_deg` 3.7).
   - Why: every tip to the side.
   - To close: a held three-legged pose per leg in the self-measurement,
     the hind knees' zeros checked, then `kilo model fit`.

6. **Tilt sensor offset, and what held poses keep.**
   - Gap: standing level the sensor reads 2.3° nose down and 0.5° roll
     (`imu_pitch_deg`, `imu_roll_deg`): mounting or leg length, unknown. In
     SIT he reads 0.7° more nose down than the reference and 1.3° right side
     down; STAND 0.9° right side down; walks 0.3 to 0.8° right side up.
   - Why: it is added to every prediction.
   - To close: a reading with the frame level on blocks, legs off the
     ground; the sitting roll against a hind leg's zero.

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
    - Gap: a front paw up, he leans about 6° less than the model; a hind leg
      up, about 3° more.
    - Why: three-legged tricks pass close to the edge.
    - To close: a held three-legged pose per leg in the self-measurement.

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
      chosen. 79 plays held (from 0.0 mm), 24 went over (up to 34.4 mm): no
      margin separates them.
    - Why: it decides which moves play.
    - To close: more plays; the check proposes a rule at five of each.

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

28. **Where the hardware gives out on a low pack.**
    - Gap: nothing has failed yet; the lowest true voltage recorded is about
      6.07 V, and the board's limp trip and the rule's floor now sit at the
      cells' bottom, 5.0 V. From the parts (inference, from Petoi's notes
      and the datasheets): the board's 5 V regulator and its diode drop
      about 1.4 V, so its logic runs out of its 16 MHz rating near 5.2 V of
      pack; the Pi's 5 V converter cannot hold 5 V under about 5.5 V, and
      the Pi flags under-voltage when its 5 V falls under about 4.6 V; the
      servos only weaken. The board's scale for its own supply rests on an
      uncalibrated reference, and a board started on a pack already below
      its regulator's drop never sees its supply regulated. Every counted
      play started at 7.28 V or more, and the dip grows as the pack falls
      (kick 129 mV at 7.55 V, 351 and 407 at 7.28), so a play near its limit
      likely dips more than the table expects (inference).
    - Why: the rule's floor and every limit rest on where he really fails.
    - To close: the probe: play down to it; `kilo log battery --write` over
      each run's recordings writes `[battery.bounds]` and the floor.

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
    - Gap: after a refused sitting move it acts as if sitting.
    - Why: moves start from a wrong posture.
    - To close: decide what it holds after a refusal, and test it.

34. **The battery reading rises when the servos go on.**
    - Gap: at 13 of 37 switchings the reading rose 230 to 470 mV as the
      servos went on. The board reads the pack against its own 5 V, so a
      dipping supply would lift it (inference); the board now scales the
      reading by its supply (`STATS batt_scale_pm`), not yet run on Kilo.
    - Why: the battery gate judges this reading.
    - To close: the next recordings' scale at those switchings; a voltmeter
      on the pack beside the reading.

35. **Walks and postures are not on the battery rule.**
    - Gap: only moves asked for by name pass the learned limit. Walks and
      postures meet only the body's trips (5.1 and 5.0 V), and the behaviour
      rests by its own percent of the estimated curve (item 24). A fast trot drew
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

37. **A move under way when the Pi loses power is not on the card.**
    - Gap: the card is written only between moves (a write stalls the loop
      for 30 to 96 ms, more than the 60 ms the poses are sent ahead), so
      everything from about a second before a move to the power loss is
      lost, the move itself and its dip with it. The next boot says the Pi
      restarted while the board kept power, with the last voltage before
      the move. A pack that cuts out, or a Pi that hangs without
      restarting, leaves only a recording that ends at rest.
    - Why: the voltage the Pi fails at is the bound the probe looks for.
    - To close (a decision): the card written by another of the Pi's four
      cores while the loop runs, or poses sent further ahead.

38. **The board's trips may be values saved on it.**
    - Gap: `kilo param set --save` keeps a trip in the board's memory over
      the spec's default, and no recording says which values the board
      runs with (item 36).
    - Why: a saved 6.0 V limp trip would stop the probe a volt early.
    - To close: the mind reads the battery trips after the first HELLO and
      logs a value that differs from the spec.
