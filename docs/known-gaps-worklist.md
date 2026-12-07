# Known gaps: the worklist

These are the known ways the body model and the system are wrong, unmeasured
or unfinished. The goal is to drive this list to empty. Any session may take
an item.

Remove an item in the commit that closes it. Add one when a run shows a
disagreement with the model that the same change does not fix. Items are
ordered by what closing them buys.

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

12. **Views.**
    - Gap: `[model.views.trot]` (centre of mass 3.5 mm ahead of the
      shoulders' middle and 79 mm high; the model says 7.4 and 82.6) and
      `[model.views.tricks_rigid]` hold numbers that disagree with the
      model.
    - Why it matters: two parts of the software plan on a different body.
    - To close: delete a view's table, which makes its user read the model,
      once the trots and the tests that use it pass on the model.

## The system

13. **Push-up and boxing.** The model predicts that the original's push-up
    rolls him onto his side and its boxing tips him back, so no key plays
    them; they play only from the laptop. To close: redesign each on the
    model, or drop it.
14. **A bad kernel has no fallback.** The card keeps no previous kernel. A
    kernel that boots but does not work can only be replaced in a card
    reader. To close: a design for a fallback, or accept and remove this
    item.
15. **`kilo flash --rollback`** (flash the last good board image kept on
    the card) is offered by the command and not built.
16. **Live parameters from the laptop.** The host channel's params requests
    answer "not yet", so a board parameter cannot be tuned over the network.
17. **No speaker.** Sound is built in but nothing is wired to the Pi's audio
    jack. To close: the owner wires a speaker and amplifier.
