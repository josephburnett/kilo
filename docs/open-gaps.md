# Open gaps

What is known to be wrong, unmeasured or unfinished today. Remove an item
when it is fixed; add one when Kilo does something the model did not predict
and the model is not fixed in the same change.

`kilo model show` prints every model number with whether it was measured,
fitted or estimated (`[model.about]` in `protocol/spec.toml`). This list
names the ones most likely to matter.

## The body model

- **Tail direction.** `[model.tail] sign` is +1 and was never measured. The
  owner's observation (sitting, the tail tip lies on his left) says -1. At
  -1 the posture planner finds no way from REST to STAND, so the sign is
  left at +1 until that is looked into.
- **What a servo holds.** `[model.servo] hold_kgcm` (0.9) is an estimate
  between loads that held and loads that did not. `hold_over_s` (1.0) is
  fitted to seven plays of one move.
- **Each servo's own behaviour.** `servo_lag_d_ms`, `servo_tau_d_ms` and
  `servo_give` are at their defaults for all 16 joints: every servo is taken
  to be like the others.
- **Sway.** `sway_*_hz` and `sway_*_damp` are not measured (0: the body
  settles at once).
- **Tilt sensor offset.** The sensor reads 2.3° nose down and 0.5° of roll
  standing level. Whether that is the sensor's mounting or the front legs is
  not known. The board is not told; the mind allows for it.
- **Ground travel.** The walk covers 0.73 of what its feet push. The trot
  and the crawl are not measured and are taken as 1.
- **Turning.** `steer_turn_frac` (0.13) is probably too low for the walk;
  gyro readings suggest about 0.31. The crawl was never turned in place and
  uses the walk's numbers. The trot's `trot_turn_yaw_dps` rests on one left
  turn.
- **Foot rectangle length.** The model uses 123 mm front to back (the
  shoulder axles). A tape measure of the feet said 133 and the
  self-measurement 132; the recordings cannot tell them apart.
- **Right hind shoulder zero.** `reseated_rb_shoulder_czp` (88) was read
  from recorded plays and never confirmed with `kilo cal show`.
- **Estimates.** The leg link masses, the Pi's position, the frame's
  inertia, the tail's mass and friction, most of the outline and most of the
  head are estimates. The head's turn direction (`pan_sign`) is inferred
  from recorded get-ups.
- **Views.** `[model.views.trot]` and `[model.views.tricks_rigid]` hold
  numbers that disagree with the model. Each should go once a measurement
  lets its user read the model.

## The system

- **Rear-up.** The A1 key is off unless the kernel is built with
  `KILO_REAR_UP=1`. The engine plans a stand on the hind feet and tail but
  does not play it when the way onto it loads a hind servo past what it
  holds for too long; it then stops at the top on the haunches and logs why.
- **Push-up and boxing.** The model predicts that the original's push-up
  rolls him onto his side and its boxing tips him back, so no key plays
  them. They play only from the laptop.
- **No speaker.** Sound is built in but nothing is wired to the Pi's audio
  jack.
- **Live parameters from the laptop.** The host channel's params requests
  answer "not yet".
- **`kilo flash --rollback`** (flash the last good board image kept on the card) is not built.
- **A bad kernel has no fallback.** The card keeps no previous kernel. A
  kernel that boots but does not work is replaced by writing the card in a
  reader.
