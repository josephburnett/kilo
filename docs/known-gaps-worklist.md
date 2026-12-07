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
     left when sitting with the tail at -60, which is -1.
   - Why it matters: sitting, the model rests him partly on the tail tip.
     With the wrong sign it puts the tip on the wrong side and predicts his
     roll the wrong way. (The rear-up keeps the tail straight back, so it
     does not depend on the sign.)
   - To close: set the sign to -1. At -1 the posture planner finds no way
     from REST to STAND (`kernel/host/tests/test_intent.cpp`), so that
     planning problem has to be solved in the same change.

2. **What a leg servo holds.**
   - Gap: `[model.servo] hold_kgcm` is 0.9, an estimate. Standing (0.47 by
     the model) always held. Loads of 1.27 to 1.30 gave way. Nothing between
     0.5 and 1.2 was held for long on the floor. `hold_over_s` (1.0) is
     fitted to seven plays of one move.
   - Why it matters: the engine refuses any move that keeps a servo above
     `hold_kgcm` for longer than `hold_over_s`. Too low refuses moves he can
     do; too high plays moves that fold a leg.
   - To close: recorded holds at loads between 0.5 and 1.2 kg cm, then a fit
     (`kilo.measure.hold`).

3. **Rear-up stand.**
   - Gap: the rear-up stands on the hind feet and the tail tip. It has not
     run on Kilo. By the model he reaches 57 degrees nose up, each hind
     shoulder servo holds 0.71 kg cm there and 1.25 at the peak, and the
     servos spend 0.64 s above `hold_kgcm` in all. The A1 key is off unless
     the kernel is built with `KILO_REAR_UP=1`.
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
      and the wave tipped him over before its way back was changed.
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

Each recording holds more than the tilt the model is checked against. These
are not fed back yet.

18. **A move's battery.**
    - Gap: a move may start above a pack voltage set by a straight line
      between two chosen points, capped at 7400 mV. Neither point was
      measured.
    - The rule to build: a move may start if the pack at rest, less the dip
      the move causes, stays at or above 6000 mV. A move that has not run
      starts at 7400. After each run the limit moves halfway toward 6000 plus
      the dip measured in that run. The table is kept per move and per pack,
      and starts again with a new pack.
    - To close: fit the dips from the recordings, put the table in the spec,
      replace `move_min_mv`.

19. **Servo strength against voltage.** A servo is weaker on a low pack and
    the model's `hold_kgcm` has no voltage in it. Each time a move sags off
    the model under load, the recording has the pack voltage. To close:
    collect those, fit strength against voltage, use it in the load check.

20. **Tipping margin.** The margin a move must keep from the tipping edge
    (7.5 mm for a posture move, 3 mm for the rear-up, reported only for the
    original's tricks) was chosen. Every play logs the margin the model gave
    it, and whether he fell. To close: fit the margin that separates the
    plays that held from those that fell, and use one rule for every move.

21. **The pack's charge curve.** `[battery] curve_mv` is an estimate for a
    pack of this kind. The resting voltage over each run against the work
    done gives the real curve and the pack's capacity.

22. **The board's corrections.** The board reports how far it corrected his
    balance in each pose. A correction that always goes the same way in a
    pose is a model error in that direction. Nothing reads them for that.

23. **Getting up from his back.** The model of the get-up does not
    reproduce two recorded failures over his left side. Each attempt is
    recorded with its side, the pack voltage and the outcome.

24. **The trot's rock.** `[model.travel] trot_rock_extra_ms` is fitted to
    trots with an 8-tick swing landing half a stride ahead. At speed the
    trot swings longer and lands where that pendulum says the diagonal ends
    upright, and no recording of such a trot has been checked against it.
    Each trot recording holds the tip every diagonal ends with. To close:
    fold the tips of the recorded trots by speed, add them to
    `mind/tests/fixtures/trot_rock_2026_11.json` and refit
    `trot_rock_extra_ms`.


## The system

25. **Push-up and boxing.** The model predicts that the original's push-up
    rolls him onto his side and its boxing tips him back, so no key plays
    them; they play only from the laptop. To close: redesign each on the
    model, or drop it.
26. **A bad kernel has no fallback.** The card keeps no previous kernel. A
    kernel that boots but does not work can only be replaced in a card
    reader. To close: a design for a fallback, or accept and remove this
    item.
27. **`kilo flash --rollback`** (flash the last good board image kept on
    the card) is offered by the command and not built.
28. **Live parameters from the laptop.** The host channel's params requests
    answer "not yet", so a board parameter cannot be tuned over the network.
29. **No speaker.** Sound is built in but nothing is wired to the Pi's audio
    jack. To close: the owner wires a speaker and amplifier.
30. **Three planners for one job.** The remote, the idle moves and the laptop's
    play each hold their own skills planner, and the idle layer makes its
    paw, pee and stretch moves by its own code. To close: one planner that
    every asker shares, with a rule for whose move it holds while another
    is landing.
31. **The predictor refuses moves that hold.** Of the original's tricks the
    kernel's predictor says 11 tip; the dynamics in `mind/` say 5 do. It
    errs only on the safe side, but it is a second verdict on the same
    model. To close: find what the predictor lacks and give it that.
32. **The mind's loop got slower.** One pass of the mind's loop on the
    laptop took 46 to 49 microseconds before the rear-up stand and 77 to 84
    after, and the cause is not found. It is far inside the 1 ms budget.
33. **Lying draws more than standing.** In REST with the servos on, the pack
    falls faster than when he stands. Light sleep wakes the processor about
    8400 times a second. Neither is explained.
