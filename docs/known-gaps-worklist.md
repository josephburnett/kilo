# Known gaps: the worklist

These are the known ways the body model and the system are wrong, unmeasured
or unfinished. The goal is to drive this list to empty. Any session may take
an item, whichever machine it runs on. Working this list down is standing
work: it comes before new features.

Remove an item in the commit that closes it. Add one when a run shows a
disagreement with the model that the same change does not fix.

`kilo model show` prints every model number with whether it was measured,
fitted or estimated (`[model.about]` in `protocol/spec.toml`).

## The body model

1. **Tail direction.**
   - Gap: `[model.tail] sign` is +1 (a positive servo angle swings the tip
     to his left) and was never measured. The owner saw the tip lie on his
     left when sitting with the tail at -60, which is -1. The recorded
     scratch says the other: at -1 the model rolls him onto his left side
     in it, and he rolled to his right.
   - Why it matters: by the model the tail touches the floor in neither
     SIT nor REST, so the sign only moves its 6 g from one side to the
     other. That shifts the centre of mass about 1 mm, enough to decide
     which way the scratch rolls him and whether a key may play it. (The
     rear-up keeps the tail straight back, so it does not depend on the
     sign.)
   - To close: the self-measurement's tail experiment, which calls the
     sign from a recording. If it says -1, the scratch's roll has another
     cause (the centre of mass further to his right is the first suspect)
     and that becomes the gap.

2. **What a leg servo holds.**
   - Gap: `[model.servo] hold_kgcm` is 0.9, an estimate. Standing (0.47 by
     the model) always held. Two recorded designs of the rear-up gave way
     with the hind shoulders at a give load of 1.25 (in "up") and 1.29
     (in "rise1") level, 1.47 and 1.48 with the lean on the hind feet and
     the tail counted: what they carry by the model in the first pose
     with nothing in front of the hips on the floor (`kilo.measure.hold`).
     Their peak load, 1.43 level and 1.57 leaned in "back" (item 18), is not
     where they gave way: there the video has the front knees on the floor,
     which the model has 18 mm up, so the model's load is more than they
     carried. No play whose
     peak load by the model lay between 0.5 and 1.08 sagged: the kick
     (0.72), the stretch (0.54), the handshake (0.53) and the rear-up with
     the hind feet under the knees (1.08, 0.07 s above `hold_kgcm`) held;
     those that went over (the pee, hi, an earlier rear-up) went over on
     the roll or rose above the model. The rear-up's stand held 2.9 s in
     one play at 0.81 kg cm by the model (its own lean), and in two plays
     gave way 0.65 s into the stand's hold at 0.86 to 0.93 by the model (the
     two plays' own leans, the most seen): the first recorded holds between
     0.5 and 1.2, and they agree with 0.9 and 1.0 s without fixing either
     closer, because the lean that sets each play's load is only bounded.
     `hold_over_s` (1.0)
     is fitted to seven plays of one move (the fit's best is 1.05, within
     its 0.05 grid step). The load itself is the rigid rest finder's: it
     leaves out the legs' give (the trick dynamics, which has it, puts the
     rear-up's top 0.07 kg cm lower), and it shares his weight as equal
     springs, unmeasured (the dynamics differ by up to 0.1 in SIT). Each foot
     carries its own share, along the body and across it: where the rigid
     rest finder puts him on three feet with the fourth more than 3 mm up,
     the foot across from the lifted one carries the most, so the high five,
     the handstand and the push-up are past `hold_over_s` by the model (all
     three are refused by their screen already).
   - Why it matters: the engine refuses any move that keeps a servo above
     `hold_kgcm` for longer than `hold_over_s`. Too low refuses moves he can
     do; too high plays moves that fold a leg.
   - To close: recorded holds at loads between 0.5 and 1.2 kg cm, then a fit
     (`kilo.measure.hold`).

3. **Rear-up stand.**
   - Gap: the rear-up stands on the hind feet and the tail tip. Its three
     recorded plays (`mind/tests/fixtures/rear_up_stand_2026_12_10_b28.json`)
     all reached the stand, 53 degrees nose up where the rigid model has 57
     (the trick dynamics, with the legs' give, 54.3). At the end of the
     settle he was 3.7 degrees further nose up than the model (26.4 against
     22.7); the legs' give does not explain that, and nothing in the model
     does yet. On the stand each play leaned to his right, 1.7, 2.7 and 3.7
     degrees off the model's level (item 12). Two of them went over to his
     right in the stand's hold with no new frame, the roll running away
     from 3.36 s into the play, and ended on the back; the third held the
     stand, the stretch and both bats and rolled to 17 degrees in "lower",
     then landed standing. The model now counts the lean
     (`[model.correction] tripod_lean_deg`): the hind shoulder he leans to
     carries 0.93 kg cm on the stand (0.71 level), past `hold_kgcm`, and by
     `hold_over_s` gives way 3.39 s into the play, where the two runaways
     began. With that, no stand under 58 degrees holds. The planner takes,
     of the stands that also leave the board's balance room to take that
     lean back (item 32), the one the hind servos hold least loaded: hips
     45, knees -80 (bent the other way from the stand played, whose knees
     folded back to -110), 68.5 degrees nose up by the model (about 64.5
     with the legs' give), 0.64 kg cm on the shoulder he leans to (0.47
     level), the move past `hold_kgcm` 0.81 s in all. Its cap, 70, is the
     board's fall limit on the tripod less the pitch watch (item 33). That
     stand has not run on Kilo. On the trick dynamics it stands 63.8 to 66.7
     nose up, and the hind shoulders carry 0.65 kg cm once settled where the
     rigid model has 0.47 level; leaned 4.3 degrees without the balance,
     0.92, past `hold_kgcm`. Put down on that stand at rest the dynamics'
     shoulders carry 0.34: there the floor's grip between the hind feet and
     the tail tip shares the weight by how he got there, which neither
     model fixes (on the stand played the two agreed within 0.08). The tail tip sat
     straight behind him (the owner, and the video): a crooked tail zero
     would need about 20 degrees to lean him this far, so it is not the
     cause. The runaway turns mostly about his own back-to-belly axis (yaw
     rate about five times the roll rate), which a rigid fall over the right
     foot and the tail tip would not do: the right hind leg folding fits it;
     the video from his right side shows that leg lower in the last frames,
     not sharply enough to prove it.
   - Why it matters: the stand's hind servos run close to what they hold.
     The model has no servo that gives way over time (the trick dynamics'
     servos only give in proportion), so it cannot say which landing would
     save a stand that is going over.
   - To close: play the new stand and compare (`kilo log trick`): the nose
     up, the lean, how long it holds; the cause of the lean (item 12).

4. **Ground travel of the trot and the crawl.**
   - Gap: `[model.travel] trot_ground_frac` and `crawl_ground_frac` are 1
     (no slip), not measured. The walk measured 0.73.
   - Why it matters: the planner takes the body to move as far as the feet
     push. He covers less ground than planned, by an unknown amount.
   - To close: a trot and a crawl toward a wall, then `kilo log wall
     FILE.krec`, which prints the value to put in the spec.

5. **Turning.**
   - Gap: `steer_turn_frac` is 0.13; gyro readings of unsteered walks
     suggest about 0.31 for the walk. `trot_turn_yaw_dps` (7.9) rests on one
     left turn. The crawl never turned in place on the floor and uses the
     walk's numbers (`crawl_turn_frac` 0.20, `crawl_turn_yaw_dps` 0).
   - Why it matters: the heading hold starts each walk from these and
     converts a turn rate into a steer with them. Wrong values make him
     curve until the hold has learned the difference.
   - To close: recorded straight walks with a known steer, a left and a
     right turn in place in the trot and the crawl, and the numbers the
     walker logs at the end of each walk ("walk heading").

6. **Tilt sensor offset.**
   - Gap: standing level the sensor reads 2.3° nose down and 0.5° of roll
     (`[model.correction] imu_pitch_deg`, `imu_roll_deg`). Whether that is
     the sensor's mounting or the front legs' length is not known.
   - Why it matters: the mind adds the offset to every prediction. If it is
     the mounting, the board should be told (`IMU_OFFSETS_SET`) and these
     set to 0; if it is the legs, the model's leg lengths are wrong.
   - To close: an attitude reading with the frame held level on blocks, legs
     off the ground.

7. **Each servo's own behaviour.**
   - Gap: `servo_lag_d_ms`, `servo_tau_d_ms` and `servo_give` are at their
     defaults for all 16 joints. The get-ups on the floor fit a left hind
     servo 1.3 to 2.1 times as soft as the others; a recorded rear-up rules
     that out. The two are not reconciled. The rear-up's stand leaned to
     his right as far as a right hind shoulder 1.3 times as soft would lean
     it (item 12: so would the centre of mass aside), and its two falls
     began where that shoulder, the more loaded one, passes what it holds.
   - Why it matters: an asymmetric servo makes him roll where the model
     predicts none.
   - To close: the self-measurement's quick lifts per leg, then `kilo model
     fit`.

8. **Sway.**
   - Gap: `sway_pitch_hz`, `sway_roll_hz` and their damping are not
     measured (0: the body settles on its feet at once).
   - Why it matters: the simulator used to score the model cannot show an
     overshoot or a ring after a quick move.
   - To close: the self-measurement's quick lifts, then `kilo model fit`.

9. **Foot rectangle length.**
   - Gap: the model has the feet 123 mm apart front to back (the shoulder
     axles' spacing). A tape measure says 133 and the self-measurement 132.
     Replaying the standing recordings cannot tell 123 from 133.
   - Why it matters: stability margins are computed inside this rectangle.
   - To close: decide from a move whose prediction differs between the two
     (a fore-aft lean to the tipping point), then set the spec.

10. **Right hind shoulder zero.**
    - Gap: `[model.servo] reseated_rb_shoulder_czp` is 88, read from
      recorded plays after the leg was re-seated.
    - Why it matters: it sets where that servo's travel ends, which the rest
      finder uses.
    - To close: `kilo cal show --host IP` and compare.

11. **Estimated dimensions and masses.**
    - Gap: the leg link masses (14 g and 4 g), the Pi's position, the
      frame's inertia box, the tail's mass (6 g), servo strength and
      friction, most of `[model.outline]` and most of `[model.head]` are
      estimates. `[model.head] pan_sign` is inferred from recorded get-ups.
      `[model.sensor]` (sensor height 80 mm, floor tilt 12°) is an estimate.
    - Why it matters: the outline and head decide what touches the floor
      when he lies, rolls and gets up; the sensor numbers decide which
      readings the distance guard drops as the floor.
    - To close: the owner measures them with a ruler and a scale; watching
      which way the head turns for a positive pan settles `pan_sign`.

12. **Centre of mass to the side.**
    - Gap: `[model.correction] com_dy_mm` is 0 and has not been measured.
      The two falls of the first rear-up design
      (`mind/tests/fixtures/rear_up_2026_11_17.json`, played with the
      servo zeros of the EEPROM dump) say it is to his right. Played on the
      model, he sinks onto the wrong three feet: the model lifts the right
      hind foot where Kilo lifted the left, and rolls him up to 19 degrees
      where he stayed level. With the centre of mass between 4 and 6 mm to
      his right (the dynamics; between 2 and 4 mm in the rigid model) the
      model lifts the left one and follows both falls to the end of the
      step within about 2 degrees. This is a yes-or-no observation: it
      bounds the offset, it does not measure it, and a leg that gives more
      on one side could do the same. The rear-up's stand on the hind feet
      and the tail leaned to his right in all three of its plays, 1.7 to 3.7
      degrees off the model's level; on the trick dynamics the centre of mass
      1.6 to 3.3 mm to his right gives those leans, and with `hold_kgcm`
      the two plays that went over need it at least 1.3 mm right and the
      one that held at most 3.8 mm. But the right hind shoulder 1.3 times as
      soft, or its zero 1 degree off, lean the stand just as far, and an
      older design's tripod leaned 1.1 to 3.0 degrees to his LEFT, which
      every one of these makes a lean to the right: no single number fits
      both tripods. The model keeps 0 and counts the lean itself
      (`[model.correction] tripod_lean_deg`, the most seen).
    - Why it matters: every three-legged move and every tip to the side.
      The pull to the left (14) and the lean on three legs (16) may share
      this cause.
    - To close: a held three-legged pose per leg in the self-measurement
      (as for 16), then `kilo model fit`; the falls are the check.

13. **Height of the centre of mass.**
    - Gap: `[model.correction] com_dz_mm` is 3.4, fitted to the get-ups from
      his back. Nothing has measured it. The standing recordings cannot
      separate it from how the legs give, and in the self-measurement most
      foot lifts did not tip him far enough to show it.
    - Why it matters: every tipping margin and every servo load scales with
      this height.
    - To close: the kitchen-scale measurement (the owner's task "Weigh Kilo
      on the kitchen scale"), then `kilo model scale`.

14. **He pulls to the left.**
    - Gap: walking straight he turns about 3 degrees a second to his left
      with no steer asked, and the heading hold's trim sits at its bound
      (0.6) in the slow walk. The cause is not known. The left hind shoulder
      seated one spline off is the first suspect.
    - Why it matters: the hold spends its whole range cancelling a fault of
      the body, and a slow walk still curves.
    - To close: a slow walk along a line and the steering test (both are the
      owner's tasks), then the shoulder's horn checked by eye.

15. **Reach of the left front leg.**
    - Gap: a trick that folds the front legs far (`butt_up`) ran the left
      front shoulder and knee into the end of their travel, which the model
      did not predict.
    - Why it matters: the planner believes poses are reachable that are not,
      on one leg.
    - To close: compare that leg's stored calibration with the model's, and
      photographs of the leg standing and resting.

16. **Lean on three legs.**
    - Gap: with one front paw lifted he leans about 6 degrees less onto the
      other side than the model says (the wave), and holding a hind leg up he
      leans about 3 degrees more (the scratch). Which contact or which leg's
      give is wrong is not known.
    - Why it matters: tricks on three legs pass close to the tipping edge,
      and the wave tipped him over before its way back was changed. With the
      centre of mass anywhere within 3 mm of the model's, neither the
      predictor nor the trick dynamics has that way back (the original's
      stand-up, or the straight stop from the raised paw) tipping him: what
      keeps it out is the posture margin the way back must keep
      (`engine/skill.h`), not the verdict.
    - To close: add a held three-legged pose per leg to the self-measurement,
      then `kilo model fit`.

17. **The self-measurement tips him too little.**
    - Gap: its foot lifts are meant to bring him to the tipping point, and
      most do not. Its fit of the body (foot spacing 132.8 mm, servo lag
      74 ms against the model's 50, the twist of the legs opposite in sign)
      was therefore not applied; with those values the recorded walks fit
      worse.
    - Why it matters: this routine is how he is meant to learn his own body.
    - To close: lifts that reach the tip (higher, or with a lean first), then
      a fit that the walks agree with.

## Learned from every run

Each recording holds more than the tilt the model is checked against. The
after-run check reads items 18 to 21 from every recording (`kilo log
learn`, and the boot check for its own boot); none of them changes the
model yet, because the recordings are too few.

18. **Servo strength against voltage.** A servo is weaker on a low pack and
    the model's `hold_kgcm` has no voltage in it. The check lists every play
    with its peak load (the most any leg servo carries along it by the
    model, as the player logs it), the pack at rest before it and whether
    it held or sagged, and fits where a servo gives way against the voltage
    once there are five plays of each at a peak of half of `hold_kgcm` or
    more, over 300 mV. Sixteen held, at a peak of 0.47 to 1.08 kg cm on a
    pack at rest between 7.28 and 8.00 V; six sagged, all rear-ups at a
    peak of 1.43 (1.57 with the lean on the hind feet and the tail counted),
    at 7.83 to 7.94 V (they gave way later, at a give load of 1.29, 1.48
    leaned: item 2). The load alone parts them, and the plays that sagged were
    on the fuller pack, so nothing in them shows the voltage and no fit can
    be made: the check gives the bracket. The peak of a play that sagged is
    not where it gave way; the fit reads the peak. To close: loaded moves
    with peaks between 1.1 and 1.4 kg cm played on a full and on a low pack,
    then the fit in the load check if its slope is larger than its
    uncertainty.

19. **Tipping margin.** The margin a move must keep from the tipping edge
    (7.5 mm for a posture move, 3 mm for the rear-up) was chosen. The check
    lists each play's least margin by the model (the mind's watch logs it;
    for older plays the predictor is asked again) and whether it held, went
    off balance or fell. Sixty plays with a margin known held, the least at
    0.0 mm (a sniff from sitting), then 1.9 and 3.5; twenty-three went over:
    rear-ups stopped by their guards or fallen (1.4 to 6.2 mm), the pee
    (2.1) and one small sit at 34.4. Plays held below margins at which
    others went over, so no margin separates them, with or without the one
    at 34.4. To close: plays of many moves that held, with their margin
    logged; the check proposes one rule once five held and five went over
    and no margin is on both sides.

20. **The pack's charge curve.** `[battery] curve_mv` is an estimate for a
    pack of this kind. The check fits the fall of the pack at rest per
    state (asleep, limp, lying, sitting, standing, walking, a move) over
    every boot recorded from its start; the posture is the one last asked
    (SET_POSTURE), since he lies in REST as level as he stands. For the same
    work the pack falls faster the emptier it is, so the fit takes each
    state's fall on a full pack (7.7 V or more at rest) times a factor for
    the level the pack is at. On a full pack: limp 27 mV a minute (plus or
    minus 14), lying 52 (10), standing 35 (10), walking 81 (19), a move
    171 (41); sitting is not told (21, plus or minus 48), light sleep only
    through the factors (item 27). The factors: 1.4 (0.4) between 7.5 and
    7.7 V, 3.2 (0.6) between 7.3 and 7.5, 6.4 (2.3) below 7.3. The spec's
    curve has 0.7, 0.6 and 2.1 there (its mV per percent against its full
    pack's): if a state draws the same current at every level (inference),
    the curve is too flat in the middle and the pack's knee is higher than
    it says. Two boots ran a full pack (8.0 to 8.1 V at rest) down: lying,
    to 7.15 V in 9 minutes; walking and tricks, then lying and asleep, to
    6.8 V in 11. The longest boot covers 1.2 V of the curve's 1.8 V;
    measuring the curve needs one boot over 70 % of it. To close: a long
    run from a full pack to the low warning, recorded from the boot on.

21. **The board's corrections.** The check lists per held pose (standing,
    sitting, lying, each walk by gait and speed, a trick's held frames) the
    board's balance correction and how far he is from its reference, and
    names the poses whose mean stays off zero beyond its spread. In the
    recordings of the older protocol, in which the board's reference may
    not be the model's, standing and sitting alike he reads 3.2 to 3.4°
    more nose down than the board's reference and the board pushes the nose
    up by about 1°; in walks 1.7° more nose down. In those of the current
    protocol, standing as asked (three holds) he reads 0.1° from the
    reference and the board corrects nothing; sitting (nineteen holds)
    1.3° more nose down, spread 2.1°, the board pushing the nose up 0.6°,
    and 1.5° rolled right side down (spread 0.6), beyond its spread; in
    walks 0.7° more nose down and 0.2° right side up. Over all of them
    the postures read rolled right side down beyond their spread (sitting
    1.3°, spread 0.7, thirty holds; standing named by the attitude 1.1°,
    nine holds); walks roll the other way, 0.3 to 0.8° right side up. Whether the older offset was the sensor or the reference is not
    known (item 6); the sitting roll points at `imu_roll_deg` or a hind
    leg's length (items 6, 14). No held three-legged frame was recorded
    (nothing for item 16). To close: more held STAND poses of the current
    protocol, and the sitting roll checked against a hind leg's zero.

22. **Getting up from his back.** The model of the get-up does not
    reproduce two recorded failures over his left side. Each attempt is
    recorded with its side, the pack voltage and the outcome.

23. **The trot's rock.** The trot lands each pair where the model's
    pendulum (`[model.travel] trot_rock_extra_ms`) says the diagonal ends
    upright. Every recorded trot is in `mind/tests/fixtures/trot_rock.json`,
    and `kilo log learn` reads the same from new recordings. Two misfits:
    - The longer swings. Above 150 mm/s the swing is 9 to 11 ticks. Every
      such trot (four groups, 307 diagonals, the tuned planner's long trot
      and the engine's, eight boots) ends tipped 2.3 to 2.9 degrees away
      from the front foot in the air. The pendulum says up to 1.9 toward
      it: 2.3 to 4.8 degrees off, the wrong way in three groups of four.
      No single `trot_rock_extra_ms` fits these and the 8-tick trots.
      Over 9 to 11 ticks the pendulum's tip moves 2 to 3 degrees for each
      millimetre the pair lands further forward. A centre of mass, or a
      landing, wrong by half a millimetre is already a degree or more. Every long
      trot landed at one place per speed, so the recordings cannot say
      where the upright landing is.
    - The 8-tick trot differs from boot to boot. Forward at 144 mm/s, with
      the same plan and landing within a millimetre, the tip was +1.8 and
      +1.1 degrees in the first boots, -2.1 and -2.4 from boot 8 to 11, and
      +0.6 to +1.4 in the engine's boots. The board's firmware changed
      between those boots; that it causes the difference is inference.
      The fit's uncertainty comes from this spread: 67 to 90 ms when the
      boots are resampled. The model reads 0.86 degrees rms over the 8-tick
      trots.
    To close: trots at one long-swing speed (201.6 mm/s) with the landing
    stepped a few millimetres either side of the pendulum's, so that the
    tip's zero crossing is measured and compared with the pendulum's; and
    the board's balance correction (TELEMETRY corr_roll, in every
    recording) during the 144 mm/s trot compared between those boots, to
    tell whether the board is what differs.


## The system

24. **Push-up and boxing.** The model predicts that the original's push-up
    rolls him onto his right shoulder (32 degrees, the shoulder's housing
    on the floor), so no key plays it; it plays only from the laptop.
    Boxing sits him back on his hind legs (nose up 57 to 59) and brings him
    down onto his front feet: the predictor and the trick dynamics say it
    holds, the keys' screen does not (item 26). To close: redesign the
    push-up on the model, or drop it.
25. **No speaker.** Sound is built in but nothing is wired to the Pi's audio
    jack. To close: the owner wires a speaker and amplifier.
26. **The keys' screen is a second verdict.** A key and the random mode
    play the original's tricks that their own screen passes
    (`engine/skill.h`: the nominal model alone, with limits of its own: on
    his side past 30 degrees, nose down 45, nose up 60, a topple of 15 mm,
    anything but feet, knees, haunches, belly and tail touching). The
    predictor and the trick dynamics agree with each other on every trick,
    and differ from the screen on four: boxing, high five and hands up
    sit back onto the hind shoulders' housings and come down onto the front
    feet, which both say holds, and the screen keeps them laptop-only;
    scratch (A2) held in every play on Kilo, and both say that with the
    centre of mass 3 mm to his left it puts him on his back. To close: the
    owner decides scratch's key, then the screen takes the predictor's
    verdict.
27. **What lying and light sleep draw.**
    - Lying against standing: not settled. The fit over every boot (item
      20) gives on a full pack lying 52 mV a minute (plus or minus 10) and
      standing 35 (10): lying more, by less than twice the spread, and with
      the levels cut elsewhere lying 42 to 58 and standing 25 to 41. The
      standing seconds are short stretches between moves. No boot holds a
      spell of each of 40 s or more. Lying spells of 40 s or more: 520 s
      from 8.03 to 7.19 V (78 mV a minute over it, about 40 at 7.8 V, 100
      at 7.5 V, 250 at 7.25 V), 211 s from 7.70 to 7.39 (95), 125 s from
      7.88 to 7.79 (35), and three of 42 to 66 s (100, 162, 546). Standing:
      56 s from 7.52 to 7.44 (161) and 48 s from 7.41 to 7.39 (57). At the
      same level lying fell 80 to 130 mV a minute: one standing spell fell
      more, one less.
    - Light sleep: what it draws is not known apart from the pack's level.
      Its 316 s recorded asleep lie at 7.2 to 7.5 V; 205 s of them are one
      spell at the end of a boot that ran the pack down, 7.52 to 6.79 V,
      falling from about 80 to 400 mV a minute as it went, as a lying spell
      of another boot fell at the same levels; just before it, at 7.6 V,
      lying fell 100 and limp 82. Of the other two spells one rose (the
      pack recovering as the servos went off) and one fell 36 at 7.25 V, a
      reading item 31 puts in doubt. The fit gives light sleep 52 (13) on a
      full pack, as much as lying and more than limp (27, 14), which also
      has the servos off; with not a second of light sleep recorded on a
      full pack, that number rests on the factors of the low levels. The
      recordings neither show light sleep drawing less than lying nor rule
      it out.
    - What the model expects: REST is a crouch on the feet, not on the
      belly (the centre of mass 45 to 49 mm up). Each knee servo holds 0.40
      to 0.46 kg cm there against 0.21 to 0.24 standing, each shoulder 0.05
      to 0.09 against 0.02 (`engine/rest.h` leg_load). So lying should draw
      more than standing. REST also asks two joints past their reach with
      the EEPROM's zeros: the left front knee -45 (it stops at -32, its
      pulse at the 2500 us end) and the right hind shoulder -60 (it stops at
      -57; with the re-seated zero, item 10, it reaches). A servo held at the
      end of its travel may press on its stop and draw stall current: not
      measured. The model rolls REST 8 degrees on that short knee; both
      recorded REST spells read level (roll -0.2), so the knee likely
      reaches further than the model says (item 15).
    - Light sleep wakes the processor 8300 to 8400 times a second with no
      cable in, 4050 to 4100 with one. By the code: Circle's USB driver takes
      the USB controller's start-of-frame interrupt (`USE_USB_SOF_INTR`,
      Circle's default), once per 125 us microframe: 8000 a second whatever
      is plugged in. The timer tick: 100. The board's link: the UART
      interrupts at 4 bytes in its FIFO and at the end of a frame, about 11
      per TELEMETRY (41 bytes, 25 a second): about 275. Together about 8375.
      With a cable in, the network task polls the LAN9514 every round, and
      interrupts during that poll are taken without a wfi between them, so
      fewer are counted (inference).
    - What could be quieter in light sleep: the start-of-frame interrupt
      only starts transfers that wait for a frame (split and periodic);
      this kernel has no USB plug-and-play and only the high-speed LAN9514,
      so masking it while asleep (or building with `NO_USB_SOF_INTR`) would
      remove about 8000 wake-ups, and the remote (the UART), the laptop
      (Ethernet bulk transfers) and the timer keep waking him. A UART FIFO
      trigger at 3/4 instead of 1/4 would save about 200 more. What either
      saves in charge is not measured; the core does a few microseconds of
      work per wake-up.
    - To close: a recorded REST, a recorded STAND and a recorded light
      sleep of three minutes or more each, one after the other in one boot
      on a pack above 7.7 V at rest (lower down the pack's own steepening
      outweighs the difference); then the owner decides how he lies (a REST
      that sets him down on his belly, knees inside their reach, would
      carry nothing on the servos). On the Pi: the start-of-frame interrupt
      masked in light sleep, with the wake count and the pack's fall asleep
      recorded before and after.
28. **The model's params can be set on the body.** The leg geometry, the
    slew limit and the posture and crossfade times (`model = true` in
    `[[params]]`) are body params the laptop can set, but the mind plans
    with their defaults, so a set value makes the body and the model
    disagree; the mind only logs a warning. To close: decide whether those
    params stay settable on the body, or read the body's values into the
    model, or refuse a value other than the default.
29. **The battery table rests on the card's boot count.** The battery table
    (`[battery.pack]`) counts plays from the boot the pack went in, and the
    boot number is the SD card's count of its recordings, which a new or
    emptied card starts again. `kilo log battery` refuses to write when the
    newest recording it reads is of a boot before the table's last, and
    `--card-reset BOOT` carries the table over to the new count. But the old
    card's recordings, read again after that, would count again, and
    `kilo card --fetch` and `kilo fetch --host` name the files by the boot
    number: a boot the folder holds is not fetched again, and one of the
    same number that is another boot is refused (the card route compares
    its first block, the network route the mind's list of its runs), so a
    new card's boots of an old number go into another folder only by hand
    (`--out`). In every recording kept so far the count has not
    started again: the copies of a boot fetched over the network and later
    off the card, and run files of the same name fetched twice, hold the
    same blocks (each block's boot, number and start time agree), and `kilo
    log battery` and `kilo log learn` count each play and each held pose
    once. Two boots of one number would not be told apart: the battery
    table would take their plays as one boot's, in the order of the mind's
    clock, and the charge reading would keep only the longer boot. Nothing
    in a recording survives the card: the Pi has no clock, and the build
    number is a commit hash. A new pack, too, is
    known only by the boot number given by hand (`--new-pack BOOT`). To
    close (a decision): a boot number that survives the card (kept on the
    body, or carried over by the card writer), or the pack named in the
    recording.
30. **The idle layer sits with no posture held.** After one of its small
    sitting moves is refused (the model says it tips), no posture is
    latched and the layer goes on in its sitting branch without having
    entered sitting: it draws moves and tricks from sitting on the state
    estimate alone (its tricks are then made from sitting). To close:
    decide what the layer holds after a refused move, and test it.
31. **The battery reading rises when the servos go on.** The pack sags under
    load, so the reading should fall when the servos go on and rise when
    they go off. Of the 37 changes recorded with a few steady seconds on
    either side, 22 went that way (100 to 250 mV down, 50 to 270 back up).
    At 13 others, in 11 boots, it rose 230 to 470 mV when the servos went
    on, among them the first time after the boot in each of the last nine
    boots recorded; twice it fell about 250 when they went off within a
    minute of the boot. With the servos off it then stays that much lower
    (in one boot 7.2 to 7.3 V with them off, 7.5 to 7.8 with them on,
    minutes apart). The board reads the pack against its own 5 V supply
    (`body/src/hal/adc.cpp`, the AVCC reference), so a supply that dips
    with the servos would lift the reading (inference). Which reading is
    the pack's is not known. It matters because the battery gate and the
    low-battery levels judge this reading at rest, and the charge reading
    (item 20) has to leave out every step across a change of the servos'
    power. To close: a voltmeter on the pack beside the reading, servos
    off and on, just after the boot and later; or the board measuring its
    supply (the ADC's internal 1.1 V reference read against AVCC).
32. **The balance on the hind feet and the tail.**
    - Gap: on the hind feet and the tail's tip the board corrects the roll
      by drawing the raised side's hind foot up (its knee folds, the
      shoulder keeps the foot under the hip). The rear-up's stand keeps the
      hind joints room to draw either foot up far enough to level
      `[model.correction] tripod_lean_deg` over the hind feet's track, inside
      the joints' limits and their servos' travel (`engine/rear.h`). The
      stand of hips 45, knees -80 has 20 degrees of roll's room (a knee
      moves 19.8 degrees for the 3.7); the stand played (knees -110, 5
      degrees from the end of the left knee's travel) had under one. On the
      trick dynamics with the board's own code in the loop the centre of
      mass 6 mm to either side leans the new stand 4.3 degrees without the
      balance and about 2 with it (the rest is inside the balance's dead
      band, `[balance] deadband_deg`), never past level, and the leaned-on
      hind shoulder carries 0.65 kg cm settled instead of 0.92. A right hind
      leg twice as soft rolls past the roll watch in the rise, before the
      stand's key, with or without the balance. The gain, half of the mind's
      Kp (`[balance] tripod_share_256`), is chosen on the simulator alone;
      the roll the drawn-up foot gives (the model says one for one) is not
      measured.
    - Why it matters: by the dynamics, without the balance the new stand's
      loaded shoulder carries more than it holds at the most lean seen.
    - To close: a play of the new stand on Kilo: TELEMETRY corr_roll,
      limited and the roll on the stand against the model.
33. **The fall limit on the hind feet and the tail.**
    - Gap: while a stream plays on the tripod the board judges the pitch
      against `[fall] tripod_pitch_deg` (85) instead of 75, so that the
      rear-up's stand may be 70 nose up by the model and the mind's pitch
      watch 10 past it. 85, and the 5 degrees between the watch and it
      (`engine/rear.h` kRearFallRoomDeg), are chosen. No play has passed 75
      nose up, so neither the IMU's readings there (the pitch near
      vertical) nor how the watch and the reflex share a fall backward
      have been seen. The planner keeps him further than the watch from
      going over backward about the tail's tip (16 degrees past the stand
      by the model, his centre of mass 3 mm further back): an estimate on
      the model's centre of mass.
    - Why it matters: too low and the stand is called a fall; too high and
      a fall backward is held as a pose a moment longer.
    - To close: a play of the new stand on Kilo: the highest nose up, the
      roll's readings there, and that no `FELL` comes on the stand.
34. **What the tail tip carries.**
    - Gap: on the hind feet and the tail's tip the model shares his weight
      with the tip half as stiff as a foot (`engine/rest.h`): an estimate.
      On the new stand that puts 76 g on the tip. What the tail's plastic and
      its mount take is not measured either (`[model.tail] servo_kgcm`: at
      servo 0 the push goes through the shaft).
    - Why it matters: the tip's share sets the hind feet's, and so the
      hind servos' load and the room the planner counts on.
    - To close: the stand on a kitchen scale under the tail's tip (the
      hind feet on a block of the same height), or the hind servos' load
      on the stand once item 2 has a measurement.
35. **What Kilo does not record.** `data/` keeps everything the card and
    the network give (`data/README.md`), but the recording leaves out
    things a later model would want:
    - the boot's date and time (the Pi has no clock; the fetch writes
      none, so a boot is matched to the owner's report by its number);
    - the board's servo calibration and its live parameters at boot
      (`CAL_VALUES`, `PARAM_VALUE`: only when the laptop asks), so a
      re-seated zero shows in no recording;
    - the board's own joint angles and raw IMU (`JOINTS`, `IMU_RAW`: never
      streamed), and the attitude only at 25 a second (50 while POSE
      streams);
    - the kernel's build options beyond the rear-up key and intents its
      first log line names.
    - To close: the mind asks CAL_GET and every model PARAM_GET after the
      first HELLO and logs the answers; its first line names every build
      option; a fetch over the network notes the laptop's time beside the
      mind's uptime in the index (not in the recording's bytes).
