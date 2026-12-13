# Known gaps: the worklist

The known ways the body model and the system are wrong, unmeasured or
unfinished. Emptying it comes before new features. Remove an item in the
commit that closes it; add one when a run disagrees with the model.
`kilo model show` says which numbers are measured; `kilo log learn` reads
items 2, 5, 6, 7, 8, 13, 23, 24 and 27 from the recordings.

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
     to 2.1 times as soft; a recorded rear-up rules that out. On the rear-up's way down he
     pitches 3 to 6° (about 50 ms) ahead of the model while the rise
     matches: the servos look faster moving with the load than against it
     (inference).
   - Why: an uneven servo rolls him unpredicted.
   - To close: the self-measurement's quick lifts, then `kilo model fit`.

4. **The rear-up is more nose up than the model before the rise.**
   - Gap: 3.5° at the end of the settle in both stands' plays (26.4 and
     26.6 against the dynamics' 23.1), 3° in the gather. The settle rests
     on the tail's tip: the centre of mass, the leg zeros and the legs'
     give move it under 1°. The tail 9° less drooped than the ruler's 18
     fits both settles and the gather, but puts the knees -110 stand 3.8°
     over its record.
   - Why: the rise's margin and load start from that pose.
   - To close: the tail's angle to the back in a held settle pose, by
     photograph from the side.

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
     servo's give whose load turns with the knees' bend could (inference);
     on the trick dynamics a hind knee's zero 2° off or one knee twice as
     soft leans both stands the same way. The get-ups agree on the side:
     3 mm right fits the stall over his left, 6 mm right fails every right
     throw.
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
   - Gap: the trot's and crawl's ground fractions are 1, unmeasured; the
     walk's 0.76 rests on three walks at 58 mm/s (sd 0.06) and none at
     other speeds. Every trot toward a wall so far failed the wall's checks.
   - Why: he covers less ground than planned.
   - To close: a straight trot and a crawl, unsteered, toward a wall from
     over 300 mm, and a walk at 23 mm/s; `kilo log learn` lists them.

8. **Turning.**
   - Gap: fitted to the yaw against the feet: the walk turns 0.196 ± 0.003
     of the wheels in place, the trot 0.140 ± 0.006 in place and 0.10 ±
     0.01 steered. The walk's steer share is taken from its turn (its
     straight walks spread too little to fit one); the crawl never steered
     or turned. The trot's own turn in place is +1.0 to +9.2°/s between
     boots on the same plan.
   - Why: he curves until the heading hold has learned.
   - To close: walks steered at a fixed steer both ways, crawl turns in
     place, more trot turns in place left and right.

9. **Foot rectangle length.**
   - Gap: the model has 123 mm front to back; a tape says 133, the
     self-measurement 132. The walks do not tell them apart: the trot's
     rock fits alike from 113 to 138 mm.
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
    - Gap: the walk turns +4.3°/s left of what its feet ask (+0.9 to +6.9
      between boots, the same from 23 to 64 mm/s), +3.0 turning in place;
      the trot -0.3, the crawl +1.7. At 23 mm/s the trim needs 0.57 of its
      0.6 bound. Walking backward the walk also turns left, which a shorter
      stride on one side would not do (inference): a leg's zero, a leg's
      length or the weight to one side remain.
    - Why: the hold spends its range on it.
    - To close: longer backward walks at 58 mm/s, a walk at each pack level,
      the calibration zeros read back, the floor noted for each run.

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
      into it; the rigid model 0.47), which neither model fixes. On the way
      down the dynamics drag the tip forward: it asks up to 15 times its
      load in friction and slides 0.2 m in a play; at a grip up to 0.9 the
      way down is the same, at 1.1 he goes onto his nose. Its grip on wood
      is not measured.
    - Why: the tip's share sets the hind servos' load; its grip, the way
      down.
    - To close: the stand on a kitchen scale under the tail tip; the tip
      pulled along the floor on a spring scale.

## The balance

Where the board's balance through the declared support falls short.

18. **The balance on the hind feet.**
    - Gap: the board draws the raised side's hind foot up, at half the
      mind's gain (`tripod_share_256`, chosen on the simulator). On the
      knees -80 stand its law held: from the roll (3.8 to 5.2° left) it
      gave the correction recorded (-1.6 to -2.1°) within 0.1°, and he
      stood still. On the dynamics the same loop, leaned past the dead
      band, rocks him (roll swinging 4°, the correction 1.7°): there the
      drawn-up foot rolls him 2.3° per degree. What it rolls Kilo is not
      measured; less, or slower (inference).
    - Why: without it the leaned-on shoulder carries 0.92 kg cm (dynamics).
    - To close: a step in the correction on the stand and the roll it
      gives; then the gain and dead band from it.

19. **The rear-up's way down rolls him to his right.**
    - Gap: in the one play down from the knees -80 stand, the roll
      correction let go as "lower" began; 0.05 s in he turned about the
      vertical to his right, at up to 57°/s, still 66° nose up, 12° in
      all, then rolled from 4.4° left to 13.5° right in 0.53 s, where the
      watch stopped him; the landing levelled him. His rates, integrated,
      give the recorded attitude within 2°. The dynamics, the board playing
      the recorded keys, do not turn him: no one change tried does more
      than a quarter of it. Ranked: a right hind knee 60 ms slower turns
      and rolls him the right way (3°, 3.4°) but rolls the rise 10° and
      the knees -110 stand the wrong way; a left hind shoulder 5 ms late
      (3.5°, 2.5°) rolls the rise 7° where he rolled 4; a hind foot
      gripping at 0.15 turns him 2° and rolls nothing; the correction
      letting go, under 1.5°; the lean as the start, the tail's grip, a
      front paw's zero 5° off: nothing or the wrong way. The front paws
      are off the floor until after the stop. The dynamics' legs are rigid
      sideways and their feet slip only at their grip (inference: what is
      missing is how he turns on his hind feet). A slower lower overloads
      the hind servos.
    - Why: the landing, not the plan, saved him.
    - To close: video from the front of the way down: whether the hind
      feet stay put as he turns (legs giving sideways), one slides (grip)
      or the right hind leg folds later (a slow servo); the next plays'
      roll, yaw rate and corr_roll, the balance now on through "lower".

20. **What the balance cannot take back.**
    - Gap: the watch stops a move when the error, carried on at its rate
      until anything acts (about 0.19 s for the board's correction, 0.18 s
      for a stop), is past the room the model gives him that way. That room
      is the rigid model's. On the rear-up's stand it is 22 to 28° of roll,
      but Kilo went over at about 13° when his right hind leg folded. On those
      falls the rule stops 40 to 80 ms later than the old 9° roll limit
      (that limit did not save him either). The rear-up's "lower" asks
      about 115°/s nose down against the 50°/s the correction follows. It is
      named in the log, not changed.
    - Why: one rule for every move only works if the room is his.
    - To close: the legs' give under load in the room (items 2 and 5), from
      the stand's recorded rolls; then replay the falls against the rule.

21. **Where nothing balances yet.**
    - Gap: in the walks a foot is always up and on three feet, so the board
      holds its correction without adjusting it. A key's roll stops at 30°,
      so a frame the model has on its feet rolled further declares nothing
      that pushes (the push-up's 30.75° on three feet).
    - Why: the board should balance whenever something can push.
    - To close: a correction on three feet through the feet he does not
      pivot on; a key roll wide enough for every frame on his feet.

22. **The fall limit on the hind feet and the tail.**
    - Gap: on that support the fall reflex allows 85° nose up so the stand
      may be 70; 85 and its 5° margin are chosen. No play has passed 75:
      the highest 67.4, the knees -80 stand, which the rise reached without
      overshoot; the knees -110 stand 53.8, where the roll, not the pitch,
      decided its falls.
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
    - Gap: every throw over his left stopped at his side: the get-up's once
      (89° short of upright, the model 58), the original's three times on one
      pack (90, 101, 110° short, up only from 90; the model 73 each time, and
      up). Every throw over his right got him up (the get-up 5 of 5). The
      model's throw turns him faster than Kilo's (320 to 343 against 260 to
      327°/s). Not the pack: the left failures had the fullest (7.6 to
      7.9 V), the right ones worked down to 7.4. A centre of mass 3 mm right,
      the left hind shoulder 6° short or slower servos (70 to 110 ms) stall
      the get-up's left throw where Kilo's stalled; none makes the
      original's two fail, and the slower servos fail its right throws.
    - Why: it cannot be planned; the left throw lands on the edge.
    - To close: get-ups over his left with video from the front; the left
      hind shoulder's zero (item 13) and `com_dy_mm` (item 5) measured.

27. **The trot's rock.**
    - Gap: each pair lands where the model's pendulum says the diagonal ends
      upright (`trot_rock_extra_ms` 86, 1.27° rms on 8-tick trots). Above
      150 mm/s every trot ends 2.0 to 2.7° tipped away from the front foot
      in the air whatever the landing, 2.3 to 4.8° off the model; a fixed
      fall time of about 210 ms fits every trot better (1.29° rms against
      2.27). On the same plan the end differs up to 3.3° between boots, not
      with the pack. The plan's prediction carries no rock at all: the trot
      swings 3 to 6° of roll per cycle against 0 predicted.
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
    - Gap: none known in the code: with no posture held (a play refused
      after one that ended) the layer goes by where the state estimate has
      him, and does nothing when he is settled in neither. Not yet seen on
      Kilo.
    - Why: moves start from a wrong posture.
    - To close: a random-mode run on Kilo with a refused play in it.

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
    - Gap: a boot no laptop reaches over the network has no date, only an
      upper bound (when it was fetched); the Pi has no clock. The board's
      own joint angles and raw IMU (`JOINTS`, `IMU_RAW`) are kept once a
      second, not every tick, and `JOINTS` are the angles the board drives,
      not where the servos are (they report nothing back). The attitude
      comes 25 times a second outside walks and the self-measurement.
    - Why: a later model cannot be fitted to what was never kept.
    - To close: the laptop sends its clock whenever it connects and the
      mind logs it beside its uptime (a host message), or a clock module on
      the Pi; JOINTS and IMU_RAW every tick if a fit needs them (2.5 kB a
      second on the link, the recording nearly doubled).

37. **Saving during a move has not run on Kilo.**
    - Gap: the card is written during moves from the Pi's second core,
      through the SD controller whose driver needs no interrupt (Circle's
      EMMC driver, not SDHOST). The host tests show the card within about
      1.3 s of a power cut and no pose sent later; on Kilo the boot with
      both, the card's speed through that controller, and whether a pose
      ever arrives late are unmeasured.
    - Why: the voltage the Pi fails at is the bound the probe looks for, and
      the last second before a cut is where it is.
    - To close: a boot on Kilo that walks and plays tricks with saving on;
      its `card_calls` line shows the loop's calls at 0 during moves, its
      `unsaved_max_s` about 1, its `write_max_us` against the card bench,
      and no move ended by a POSE underrun.

38. **The board's trips may be values saved on it.**
    - Gap: `kilo param set --save` keeps a trip in the board's memory over
      the spec's default, and no recording says which values the board
      runs with (item 36).
    - Why: a saved 6.0 V limp trip would stop the probe a volt early.
    - To close: the mind now reads every param after the first HELLO and
      warns of one off the spec's default; confirm on Kilo that the battery
      trips are among them and read as the spec's.

39. **The predictor's legs do not give.**
    - Gap: the rest the predictor finds stands on rigid legs. On three legs
      he leans off it (left front up: +1.6 to +6.5° of roll; right front
      up: -1.5; left hind up: -1.2 to -3.4), on the hind feet the lean
      changes side with the knees, and on the stand the room to tip is 22°
      of roll by the model where he went over near 13. The laptop's
      compliant statics fits worse than rigid (2.1 against 1.4° rms).
    - Why: the margin, the watch's room and every lean rest on it.
    - To close: a give per joint under load in the kernel's rest, fitted to
      the held poses `kilo log learn` lists, checked on plays left out.

40. **He cannot turn on his hind feet in the model.**
    - Gap: the dynamics' legs are rigid sideways and its feet only slip at
      their grip, so nothing turns him about the vertical on the stand; he
      turned 6° left in the rise and 12° right in the way down.
    - Why: that turn came before the roll that the watch stopped (item 19).
    - To close: the front video of the way down says which: the legs giving
      sideways, a hind foot sliding, or one hind leg folding late.

41. **Leaving sitting for another stance.**
    - Gap: the old way back from "hi" and "good boy" went over although
      today's verdict plays them: the rigid rest picks a stance he did not
      take.
    - Why: a move the model passes can still put him down.
    - To close: item 39, then these plays again on the predictor.

42. **The plan predicts no swing.**
    - Gap: the trot is predicted flat and rocks 3.4 to 6.3° of roll a
      cycle; the walk at 58 mm/s swings 3.6° against 1.6 predicted; the
      nose swings 1.3 to 2.9° against 0 in every gait.
    - Why: the watch of a walk and the trot's landing rest on it.
    - To close: the swing from the dynamics per gait and speed, against the
      table `kilo log walks` keeps.

43. **The heading hold assumes the feet deliver the whole stride.**
    - Gap: its gain uses the nominal "wheels"; at the capped 201.6 mm/s
      trot the feet deliver 0.7 to 0.9 of them.
    - Why: the hold corrects too little at speed.
    - To close: the gain from the wheels the streamed feet give.

44. **The stop's own way back can tip him.**
    - Gap: a "hi" stopped while he was level went over on the stop's way
      back to standing.
    - Why: a stop must leave him safer than the move would have.
    - To close: the landing from a stop judged by the predictor like any
      move, from where he is, and refused for a safer one when it tips.

## The architecture

Where the code is not yet one path, one model and one stream.

45. **Some moves go round the one path.**
    - Gap: `SET_POSTURE` goals (the calibration pose, waking from limp,
      going limp, rest before a restart or update, the end of the
      self-measurement) make the board move with no prediction, watch or
      support. The rear-up has its own branch in the remote. The trick
      player is started from six places.
    - Why: these moves are never checked for tipping and analysis cannot
      see them as moves.
    - To close: every posture through the planner; one request module that
      alone may start the player, the walker and a posture goal.

46. **What the Pi decides is recorded as sentences.**
    - Gap: plays, keys, stops, verdicts, the state estimate, the behaviour's
      choices, the loop, the build and the Pi's supply are typed records
      now, read by `kilo.logs.events`, but some facts are still only
      sentences: light sleep's start and end, an update's or a reboot's
      restart, and the order of the random mode (in the key's detail).
      `kilo.logs.battery` still finds plays by the MARKs the recorder no
      longer writes, so it sees no play in a new recording. A frame is
      stamped when the Pi reads it, up to one loop pass late: on boots 28
      to 31 the worst pass in a typical second took 5 to 24 ms, the worst
      of a boot 1.7 to 3.2 s. None of it has run on Kilo yet.
    - Why: a reworded line silently drops facts from the learning, and a
      late stamp blurs the time between a reading and the move.
    - To close: typed records for sleep and restarts; the battery reader on
      `kilo.logs.events`; the stamp taken in the line's interrupt (Circle's
      driver) or the pass's lateness recorded with each frame.

47. **The kernel's engine answers the laptop in printed text.**
    - Gap: `engine-judge` prints and `kilo/engine.py` splits the lines.
    - Why: every new output is two edits in step; a renamed field breaks
      quietly.
    - To close: the engine as a library the laptop calls, or JSON.

48. **Parts of the mind and the model exist again in Python.**
    - Gap: behaviour, perception, intent, the link client, a Python board
      and the model's geometry (about 9,000 lines) repeat the kernel as
      references for test vectors; `test_one_model` holds only constants
      in step.
    - Why: each change is made twice or the reference goes stale.
    - To close: item 47, the kernel generating its own vectors, then the
      copies deleted. The trick dynamics stay: they are another model.

49. **Learned numbers sit in the protocol, and old fits are tests.**
    - Gap: the learned model and battery table are in `protocol/spec.toml`,
      so each learned number means generate, vendor, rebuild and commit; the
      intent layer's table is generated from the live model and committed.
      Tests of the model's fit to old plays (boots 20 to 28 in
      `test_engine_rear`, `test_righting`, `test_rear_way_down`) run on the
      frozen model, so they check the analysis code, not today's fit.
    - Why: it slows the learning; the live model's fit to those plays is
      seen only boot by boot.
    - To close: learned tables in their own file read at build; the intent
      table made at build; those fits reported by `kilo.logs errors`.

50. **Body numbers typed outside the spec.**
    - Gap: the rear-up study's start pose (`kilo.measure.hold` STAND) has
      the knees' signs reversed against the spec's STAND; numbers worked
      out from model numbers (a sum, a product) are beyond the one-model
      test's scan, which sees joint arrays and named copies.
    - Why: its first frame is followed from a pose he does not stand in,
      so its loads and attitudes there may not be his.
    - To close: the study starts from the spec's STAND (its numbers pinned
      in `test_engine_rear.py` move with it).

51. **Unused code and builds.**
    - Gap: the netboot loader's sources (`kernel/netboot/`,
      `kernel/tools/netboot.sh`, `tftp_put.py`), no longer built or named;
      `KILO_REAR_UP=1`, accepted and ignored while the instructions pass
      it; readers of old recording formats in every analysis; hand-made
      fixtures for boots now in `data/`; the sound system with no speaker
      (the owner's to decide).
    - Why: build time, false help text, and code nobody runs.
    - To close: delete the loader's files and the switch from the
      instructions; old recordings converted once to the current form
      beside the originals.

52. **The board has no room, and solves legs the mind also solves.**
    - Gap: 29,504 of 30,720 bytes. About 2 KB is its own leg geometry for
      foot-mode poses, a second balance beside the joint-mode one.
    - Why: no board feature fits; two leg solvers must agree.
    - To close (a decision): the walker sends joints and the board keeps
      one mode.
