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
     the model) always held. The two recorded designs of the rear-up gave way
     with the hind shoulders at a give load of 1.25 (in "up") and 1.29
     (in "rise1"): what they carry by the model in the first pose
     with nothing in front of the hips on the floor (`kilo.measure.hold`).
     Their peak load, 1.43 in "back" (item 18), is not where they gave way:
     there the video has the front knees on the floor, which the model has
     18 mm up, so the model's load is more than they carried. Nothing
     between 0.5 and 1.2 was held for long on the floor. `hold_over_s` (1.0)
     is fitted to seven plays of one move (the fit's best is 1.05, within
     its 0.05 grid step). The load itself is the rigid rest finder's: it
     leaves out the legs' give (the trick dynamics, which has it, puts the
     rear-up's top 0.07 kg cm lower), and on four feet it shares his weight
     as equal springs, unmeasured (the dynamics differ by up to 0.1 in SIT).
   - Why it matters: the engine refuses any move that keeps a servo above
     `hold_kgcm` for longer than `hold_over_s`. Too low refuses moves he can
     do; too high plays moves that fold a leg.
   - To close: recorded holds at loads between 0.5 and 1.2 kg cm, then a fit
     (`kilo.measure.hold`).

3. **Rear-up stand.**
   - Gap: the rear-up stands on the hind feet and the tail tip. It has not
     run on Kilo. By the model he reaches 57 degrees nose up, each hind
     shoulder servo holds 0.71 kg cm there, its peak load is 1.25 (in the
     quick move up onto the hind feet and again on the way down; the number
     the player will log), and the servos spend 0.64 s above `hold_kgcm` in
     all. That 1.25 is this move's peak, not a load anything gave way under.
     The A1 key is off unless the kernel is built with `KILO_REAR_UP=1`.
   - Why it matters: the move rests on two unmeasured things: what a servo
     holds (item 2), and the tail servo's zero pointing straight back. If
     the zero is off, the tail tip lands to one side and he leans.
   - To close: play it on Kilo and compare the recording with the model
     (`kilo log trick`).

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
     that out. The two are not reconciled.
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
      on one side could do the same.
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
    more, over 300 mV. There are two that held (peak 0.88 kg cm at 7.46 and
    7.51 V) and three that sagged (peak 1.43 kg cm at 7.83 to 7.94 V;
    they gave way later, at a give load of 1.29: item 2): too few, and
    no play held near the load that sagged. The peak of a play that sagged
    is not where it gave way; the fit reads the peak. To close: loaded
    moves (the rear-up, the original's tricks) played on a full and on a low pack, then the fit
    in the load check if its slope is larger than its uncertainty.

19. **Tipping margin.** The margin a move must keep from the tipping edge
    (7.5 mm for a posture move, 3 mm for the rear-up) was chosen. The check
    lists each play's least margin by the model (the mind's watch logs it;
    for older plays the predictor is asked again) and whether it held, went
    off balance or fell. One play with a margin known held (3.5 mm); nineteen
    went over, at 1.4 to 6.2 mm, nearly all of them rear-ups stopped by
    their guards. Nothing can be separated yet. To close: plays of many
    moves that held, with their margin logged; the check proposes one rule
    once five held and five went over and no margin is on both sides.

20. **The pack's charge curve.** `[battery] curve_mv` is an estimate for a
    pack of this kind. The check fits the fall of the pack at rest per
    state (asleep, limp, lying, sitting, standing, walking, a move) over
    every boot recorded from its start; the posture is the one last asked
    (SET_POSTURE), since he lies in REST as level as he stands. Standing it
    falls about 97 mV a minute (plus or minus 18), which by the estimated
    curve is about 14 minutes of standing on a full pack (10 to 22); the
    standing seconds are short stretches between moves. The longest boot
    covers 0.5 V of the curve's 1.8 V; measuring the curve needs one boot
    over 70 % of it. To close: a long run from a full pack to the low
    warning, recorded from the boot on.

21. **The board's corrections.** The check lists per held pose (standing,
    sitting, lying, each walk by gait and speed, a trick's held frames) the
    board's balance correction and how far he is from its reference, and
    names the poses whose mean stays off zero beyond its spread. The
    recordings are of an older protocol, in which the board's reference may
    not be the model's. In them, standing and sitting alike he reads 3.4°
    more nose down than the board's reference and the board pushes the nose
    up by about 1°; in walks 2.0° more nose down. The same offset in two
    postures points at the sensor rather than the legs' lengths (item 6);
    the roll stays inside its spread (nothing for item 14), and no held
    three-legged frame was recorded (nothing for item 16). To close: the
    same reading from recordings of the current protocol.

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
    holds, the keys' screen does not (item 27). To close: redesign the
    push-up on the model, or drop it.
25. **A bad kernel has no fallback.** The card keeps no previous kernel. A
    kernel that boots but does not work can only be replaced in a card
    reader. To close: a design for a fallback, or accept and remove this
    item.
26. **No speaker.** Sound is built in but nothing is wired to the Pi's audio
    jack. To close: the owner wires a speaker and amplifier.
27. **The keys' screen is a second verdict.** A key and the random mode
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
28. **What lying and light sleep draw.**
    - Lying: the recorded REST spells with the servos on fell 80 mV a minute
      (140 s, 7.63 to 7.50 V) and 79 (66 s, 7.57 to 7.52 V). No standing
      spell longer than 25 s is recorded, so the two cannot be compared
      yet: the fit over every boot (item 20) gives lying 60 plus or minus 7
      and standing 97 plus or minus 18 mV a minute, with the standing
      seconds all between moves and at a fuller pack.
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
    - To close: a recorded REST and a recorded STAND of three minutes or
      more each, servos on, one after the other in one boot; then the
      owner decides how he lies (a REST that sets him down on his belly,
      knees inside their reach, would carry nothing on the servos). On the
      Pi: the start-of-frame interrupt masked in light sleep, with the wake
      count and the pack's fall asleep recorded before and after.
29. **The model's params can be set on the body.** The leg geometry, the
    slew limit and the posture and crossfade times (`model = true` in
    `[[params]]`) are body params the laptop can set, but the mind plans
    with their defaults, so a set value makes the body and the model
    disagree; the mind only logs a warning. To close: decide whether those
    params stay settable on the body, or read the body's values into the
    model, or refuse a value other than the default.
30. **The battery table rests on the card's boot count.** The battery table
    (`[battery.pack]`) counts plays from the boot the pack went in, and the
    boot number is the SD card's count of its recordings, which a new or
    emptied card starts again. `kilo log battery` refuses to write when the
    newest recording it reads is of a boot before the table's last, and
    `--card-reset BOOT` carries the table over to the new count. But the old
    card's recordings, read again after that, would count again, and
    `kilo card --fetch` names its files by the boot number, so a new card's
    recordings overwrite the old card's of the same number in the folder
    they are fetched to. Nothing in a recording survives the card: the Pi has
    no clock, and the build number is a commit hash. A new pack, too, is
    known only by the boot number given by hand (`--new-pack BOOT`). To
    close (a decision): a boot number that survives the card (kept on the
    body, or carried over by the card writer), or the pack named in the
    recording.
31. **The idle layer sits with no posture held.** After one of its small
    sitting moves is refused (the model says it tips), no posture is
    latched and the layer goes on in its sitting branch without having
    entered sitting: it draws moves and tricks from sitting on the state
    estimate alone (its tricks are then made from sitting). To close:
    decide what the layer holds after a refused move, and test it.
