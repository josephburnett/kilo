# One movement engine

## How every move goes now: one path (2026-12-02)

Every move Kilo makes, from a sit to a walk to a trick, goes the same way.
There is no second way: no recorded tricks, no build switch that turns the
engine off, no posture change the mind asks the board for without saying
what the body should do. In words, top to bottom:

1. **Intent.** Something asks for a state or a move: a remote key, the
   behaviour tree, the random mode, the distance guard, the laptop
   (`kilo posture`, `kilo trick`). Stand, sit and rest are *intents*
   ("be standing"), whoever asks (`kernel/mind/intent/intent.h`,
   docs/intent.md).
2. **Engine goal.** The mind's movement engine (`kernel/mind/engine/`)
   turns it into a goal and makes the move from the one body model
   (`protocol/spec.toml [model]`) each time it is asked: a posture move,
   a walk, one of the original firmware's tricks, the paw wash, the
   stretch, the pee, the rear-up, the get-up. Nothing is played from a
   recording.
3. **Predicted poses.** Before the first key goes out, the predictor
   (`engine/predict.h`) follows the whole move on the model and says, for
   each pose, what the tilt sensor should read there, how far the
   model's doubt about the centre of mass could take it, and what each
   leg servo must hold. A move the model says tips him over, or that asks
   a servo to hold more than it can for longer than it can, is refused
   before anything moves (the log says why).
4. **The board.** The mind streams the poses (`POSE`), each with the time
   to reach it and the predicted attitude. The board (the NyBoard) moves
   to each pose by itself, corrects its own balance against that
   predicted attitude, and holds the last pose if the stream stops.
5. **Error stream.** Every TELEMETRY (25 to 50 a second) the board reports
   the attitude it measured and the reference it holds to: the pose's
   predicted attitude in a stream, and the model's attitude for the
   posture whenever it holds one (the table `[[postures]]` in the spec),
   balance on or off. Measured minus reference is the error against the
   model, always.
6. **The mind uses it.** The player (`kernel/mind/tricks/player.h`)
   compares every reading with the predicted path:
   - error past three quarters of the band (the band is 8 degrees plus the
     model's doubt there) for 0.2 s: the move **holds** (no new
     pose goes out, the board keeps the one it has) until the error
     settles back within a third of the band, or one second, then goes
     on, everything after that much later ("ADAPT" in the log; counted
     as `adapted=` in the session's `tricks:` line and in the flight
     recorder's `watch` mark);
   - error past the band for 0.2 s: **OFF BALANCE**, the move stops and
     streams its way back to the posture it started from, the end pose
     again with the model's attitude for it;
   - walking, the step clock does the same in its own way: a foot waits
     to lift while the body is more than 5 degrees off the plan, and a
     swinging foot comes down early when he tips toward it.

### Alive while standing, and the small moves are engine moves (2026-12-05)

The owner, after boot 26: "when he's standing I would like some random
twitching movement like when he's in random mode ... nothing that would move
his position, just head and tail and maybe shifting his weight. So he seems
alive." What there is now (`kernel/mind/behaviour/alive.h`):

- **Standing idle.** After he has stood still for 4 seconds with nothing
  asked of him (after B6, or a walk that ended standing), the small standing
  moves start by themselves, every 2 to 6 seconds, one at a time, drawn at
  random and never the same twice in a row: a weight shift to one side, a
  lean forward or back, a crouch and up again, a shoulder dip, a sway, a
  small stretch, a tail swish, and a look (the head turned up to 35 degrees
  to a side and tilted up to 10 degrees up or 18 down, held a second or
  two, back). No key starts it and there is no key or setting for it.
- **His feet stay where they are.** Every pose of the body is worked out
  over the four feet where standing puts them (the body moved over them, all
  four on the flat floor): on the model no foot moves by more than 0.6 mm
  or lifts by more than 0.7 mm (the whole degrees the servos are sent), so
  his place and heading do not change. Every pose keeps his weight at least
  20 mm inside the four feet (30.7 at the worst on the model) and no leg
  servo carries more than 0.31 kg cm, under the 0.44 up to which a move asks
  no more of the battery than standing up does.
- **They are engine moves like every other.** Each is a short trick
  (`alive_stand` in the log; the sitting ones `alive_sit`) played by the
  trick player: predicted on the one model, every pose carrying the
  predicted attitude, watched (ADAPT, OFF BALANCE), and one line each in the
  log (`alive: shift (standing, 2 frames, 248 ticks; the body pitch 0 roll
  15 lower 0 forward 0, tenths)`). The flight recorder marks them as it
  marks the sitting ones (not a run each). The random mode's standing moves
  are the same moves (the head left to the behaviour tree); the old way
  (the board's IK stand, STANCE, with `SET_BODY_POSE` eased on top, and the
  intent's special case for it) is gone.
- **What stops it.** Any key (one that does nothing too) or a laptop move
  stops the move under way at once, back to standing over a few ticks; a
  walk key walks from there (in the tests the walk starts in the same
  loop pass). It does not run while frozen (C7), in the calibration
  posture or the self-measurement (C5), while the guard does anything but
  watch, while a laptop holds the body, with the servos off, lying or
  asleep, during a walk,
  a posture move or another trick, or in the random mode (which has its
  own, the same standing moves among them).
- **Waits for the posture.** A small move, standing or sitting, starts
  only when the state estimate has him settled in that posture (or the
  move before was one of these and ended there). Boot 26 played a sitting
  move while the guard's back-off still had him standing (the sitting
  posture asked, the walk back not yet streaming): 28 degrees off the
  model, stopped by the watch.
- **What needs him still.** The state estimate's "settled" (0.4 s without
  moving) and the heading hold's gyro offset (rates under 2 degrees a
  second) come between the moves, which are 2 to 6 seconds apart; the
  automatic righting and light sleep are for lying, where none of this
  runs.
- **The distance guard.** It watches him as standing all the while (the
  same distances), and takes the head's tilt from the move as it does from
  any trick. Something close while a move plays: the move gives way first
  (back to standing over a few ticks), then the guard does what it does
  for him standing (looks and sits, or backs off), and no new move starts
  while anything is closer than its green. At the lowest look (18 degrees down, with standing's 2.3 nose
  down) the beam meets the floor about 230 mm ahead, beyond the 120 mm
  at which it acts standing, so a look never shows him the floor as
  something close (the test `test_alive_look_does_not_fool_the_guard`).

### What boot 22 found in this path, and the fixes (2026-12-02)

- **The board's reference started at level** with every stream: from
  sitting (26 degrees nose up) its correction ran to its 15-degree cap and
  every stand-up ran ahead of the model. A stream's reference now starts
  where he is, the model's attitude for the posture the board held (a
  get-up from the fall reflex: the first key's), then follows the keys.
- **A stop played the step already queued** on the board (the rear-up went
  on to 43 degrees nose up after its roll guard fired). A stop or a landing
  now sends every queued key again as the pose the body is at now, so the
  body holds there until the way back begins.
- **A second B6 stopped the engine's stand-up** and the board's own STAND
  took him up. A posture key whose engine move is already on its way now
  changes nothing (`posture: already on its way there`).
- **The heading hold's gyro offset** was seeded from one reading taken while
  the board was being flashed and then refused every true still reading;
  the first trot turned 26 degrees left. The offset is now seeded only from
  25 still readings in a row with the board running normally, and 50 still
  readings in a row that agree with each other replace a bad one.
- **The random mode startled at his own head going down**: the distance
  sensor saw the floor. The mind knows where the head points (a trick's
  keys, a look, the posture's own tilt) and the model where the floor is:
  a reading from there on is the floor, for the percepts as for the guard.
- **butt_up asked the left front leg past its servo's travel**: the
  original's rows are clamped to what each joint reaches when the trick is
  made, logged once a trick.
- **Turning right in place ran 8-10 degrees a second against 33 turning
  left.** Not fixed; the cause is not in the commands. Read again
  (2026-12-02, the recording): the gyro says -12 and -15 deg/s for the two
  right turns (trot, 144 mm/s) and +34 for the left; the POSE feet were
  mirror images of each other within a millimetre (each side's feet over
  23-24 mm, the same heights), nothing was cut (TELEMETRY `limited` 0 and
  no JOINT_TRAVEL through all three), the heading hold's trim is not
  applied to a turn in place ("held 0 s"), and the twisted-leg correction
  (`[model.correction] leg_dz_mm`, 0.17 mm) is only in the model, never in
  the commands. A straight drift does not explain it either: the trot's
  own learned trim is +0.03 to +0.08 (it drifts slightly to his RIGHT), and
  his straight trots turn under 1 deg/s with the hold. Other boots: boot
  20's trot right turned 16.5 deg/s; boot 21's walk turned 12.2 left and
  9.5 right. So the commands are symmetric and the body does not turn
  them alike: the feet slip or grip differently one way (the left hind
  leg, its servo seated off, is the first suspect) [inferred]. To confirm: turns in place left and right
  back to back on the same spot, two each, recorded, filmed from above
  (which feet slide).

### The get-up on the one model (2026-12-02)

The get-up (B1, `engine/pop.h`, docs/righting.md) is an engine move like
the others. Each try is made from where he lies (TELEMETRY's attitude):

- **Each pose's attitude from the model.** The rest finder puts him down
  lying where the IMU says, with REST's joints, and follows the wind-up
  from there: on his back (from a side too: the wind-up rolls him onto his
  back, as rc's first pose did 3 times of 3). The throw's attitude is its
  gate's mark (on the throwing side, 85 degrees from upright): the throw
  is a throw, carried by his momentum, which no rest finder follows. The
  catch's is the standing pose's.
- **Watched.** The wind-up is held twice: the second hold (he settles) is
  watched against the model's lying rest with a 20-degree band (the
  model has him 7 to 11 degrees nose-lower on his back than the
  recordings, having no head to lie on; rc's six recorded tries settled
  within 18 of it). Off it, the try stops before the throw (`OFF
  BALANCE`), and the next is planned from where he is. The throw's watch
  is its gate. POSE carries each pose's attitude where its +-30 degrees can
  (the catch); lying keys carry 0, the board's "no reference" (it does not
  balance him lying), and the log has measured against the model.
- **Servo load logged at the start**, as for every move: along the
  wind-up, the throw (what the legs push without his momentum) and the
  catch: `trick pop: servo load: at most 0.31 kg cm (the rb shoulder,
  frame 2)`.
- **The throw on the laptop.** `python -m kilo.tricks.righting --check`
  plays rc's six floor tries, the slow kick and the pop's two tries of
  boot 20 in the rigid-body dynamics, every number from `[model]`: it
  reproduces how both pops ended (the left stalls, 58 short of upright
  where Kilo stalled 88.6 short; the right gets up), not rc's two mirrored
  failures nor the kick's 32 degrees (it says 65).
  docs/righting-results.md, 2026-12-02.

### The board's own states

A few things the board does by itself. The mind never moves the legs
outside the path above; these are the board's, listed with why:

| State | When | Reference it reports |
|---|---|---|
| The fall reflex's hold | he fell (75 degrees for 120 ms): it holds the pose, lays him down, goes limp | 0: he is down, the model has no prediction for lying |
| LIMP | the remote's A7 after he lies still, light sleep, a get-up that failed | 0: nothing is held |
| Waking from LIMP into REST | a key after LIMP: the servos come back on in REST before any move (a stream is refused in LIMP) | REST's model attitude |
| A posture from UNKNOWN | stand, sit or rest asked while the state estimate cannot say where he is (the mind does not know the joints to plan from) | that posture's model attitude |
| CALIB | the remote's C5: every joint at its zero, for the owner's calibration | CALIB's model attitude |
| STANCE | the board's IK stand: before and after a walk and the self-measurement | STANCE's model attitude |
| The link watchdog | the Pi went quiet: stop at 0.5 s, REST at 1.5 s, LIMP 10 s later | REST's model attitude, then 0 |
| REST before a reboot or kernel update | the laptop asked for one: the mind is about to go away | REST's model attitude |

### The servo load of every move

The predictor's follow of a move also gives, at every sample, what each
leg servo holds (`engine/rest.h` `worst_load`: his weight shared among
what touches the floor, times each foot's distance from the joint). The
player logs the most and how long it is past `[model.servo] hold_kgcm`
(0.9 kg cm, an estimate) at the start of every move:

`trick sniff: servo load: at most 0.42 kg cm (the rf knee, frame 7); past 0.90 for 0.00 s`

Past it, a warning. Past it for longer than `hold_over_s` (1.0 s, fitted
to the rear-ups of boots 20 and 21: a servo gives way after that), the
move is refused. Every move played on the floor in boots 19 to 22 is far
under it (postures 0.26 to 0.44, stretch 0.53, pee 0.54, paw wash 0.44,
the original's dig and butt-up 0.50 and 0.40); the rear-up peaks at 1.25
for 0.54 s in all and keeps to the same rule when it is made, with the
OVERLOAD warning if it ever predicts more (`engine/rear.h`). The original's tricks (`engine/skill.h`) are not
refused by it either since 2026-12-04 (the owner wants their data): past
it they play with a warning, `trick boxing: OVERLOAD: the model says a
servo gives way: ... playing it anyway, for the data`, counted in the
session summary (`overload=` on the `tricks:` line). Three were, at the
half pace: boxing (1.03 kg cm for 5.7 s), high five (1.01 for 2.2 s) and
hands up (1.12 for 2.1 s); since the model's rear corners went up 24 mm
(boot 25's rear-ups) they sit back onto them and none is (0.02 to 0.06 s). The walk is warn-only (it
was walked on the floor in every boot): at each start the walker logs the
load of its stance (`walk walk: servo load standing 0.27 kg cm ...`; the
crawl's lower stance 0.32); the steps on three feet are not summed yet.

### Where the history is

The sections below record how the engine was built, step by step, as
written at the time. Where they speak of a recorded trick library, the
`KILO_INTENT` switch or the body's own posture changes from the mind, those
are gone (2026-12-02, this section).

## How it was built

Written 2026-11-22 as a design; **steps 1 and 2 are built** (step 1 the
same day, step 2 on 2026-11-23: "What exists now" just below), **step 3**
(postures as goals, 2026-11-23, used by the intents), **step 4 in part**
(the paw lift and face wash, 2026-11-23); steps 5 and 6 are not. The owner's four decisions
on it are at the end. Numbers marked **(est.)** are estimates; every other
number is read from the code, the docs or the recordings named next to
it, most of them from
[movement-engine-results.md](movement-engine-results.md) (the old walk,
trot, long trot and crawl of 2026-11-17 to 11-21). Nothing of it has been
tried on Kilo: everything below about steps 1 and 2 was checked on the
laptop only (the body's real program in its host tests, the mind against
it, the walks on the virtual body).

## What exists now (step 1, 2026-11-22)

- **One stream of poses.** The mind moves the body only by `POSE`
  messages (protocol 3.0, `protocol/spec.toml`): a pose and the tick by
  which to reach it. Each leg is a foot (where it is, in quarter
  millimetres) or two joint angles; the head joints are given or left to
  the body's posture; the pose carries the attitude the mind expects
  there (the body's balance reference) and which feet are down. FEET and
  the five TRICK messages are gone.
- **The board assumes the poses** (`body/src/core/stream.h`). It keeps up
  to 5 of them in tick order and moves toward the next one from wherever
  the joints are, arriving exactly on its tick, in a straight line or
  along a smooth (cosine) curve. So a walk sends a pose every tick, and a
  trick one per keyframe. It still corrects its balance itself (through
  the feet for a walk, in the joints for a trick frame that asks for it),
  clips every joint to its limits and speed, and when the poses stop it
  holds the last one (the swing feet of a walk come down). It reports,
  every TELEMETRY, the correction it carries, the reference, the feet down,
  how many poses wait, and which legs a limit, the slew or the end of a
  servo's travel cut (`limited`, new; the end of a servo's travel since
  protocol 3.1, with EVENT `JOINT_TRAVEL` naming the joint and the cut).
- **The board's trick player and its get-up (rc) are deleted**, as
  decided. After a fall the body holds him until he is still, lays him
  down and lets the legs go limp 2 s later (EVENT LYING). He does not get
  up by himself; B1 (and since 2026-12-04 the mind by itself) runs the righting
  moves as poses the fall reflex hands the legs over to.
- **The mind** sends the walk's and the self-measurement's feet as before
  (whole millimetres), 3 ticks (60 ms) ahead instead of 5 (results §1).
  The trick player (`kernel/mind/tricks/player.h`) turns each
  trick into poses: mirror and speed applied in the mind, the end posture
  sent when the body's tick reaches the last pose, the guards as before.
  While a trick plays it holds other posture requests back until the end
  (a posture ends a stream on the body), as the body's player did.
- **Room on the board**: flash 27094 of 30720 B (was 27572), RAM 1249 of
  1540 B (was 1539).
- **What the owner should see on the floor**: every key as before (the
  walks, the trot, the postures, the random mode's tricks, the rear-up,
  the self-measurement). Differences to look for: a fall no longer ends
  in a get-up attempt but lying down and going limp; a change asked of a
  walk (faster, slower, steer, stop) reaches the legs about 40 ms sooner
  (60 ms of poses queued instead of 100). Not yet
  checked: whether 60 ms of look-ahead is enough on the Pi under load (the
  recordings say yes, results §1).

## What exists now (step 2, 2026-11-23)

- **One step clock** (`kernel/mind/engine/clock.h`). A phase goes round
  once a cycle; each leg lifts when the phase passes its own point. The
  cadence (how fast the phase goes round) is a dial that can change at any
  tick. The clock can **wait**: a tick it does not advance, the feet hold.
- **The gaits are rows of a table** (`engine/gait.cpp`), not programs: the
  order the legs lift in, how the four-foot time is shared out before each
  lift, the swing, the lift, the body's height and the **weight target**
  (how far inside the feet on the ground the centre of mass must be): the
  walk 3.5 mm, the crawl 8 mm, the trot none (on two feet the landing
  balances him: each pair lands on the pendulum point fitted to the floor
  recordings, as before).
- **The tick solver** (`engine/solve.h`) replaces the hand-tuned planner.
  Every tick: the commands move toward what was asked (speed, steer,
  direction, cadence: no stop needed for any of them); the clock says which
  legs lift; a lifted foot swings to half a stride ahead of its shoulder;
  and the weight: the solver looks 40 ticks (0.8 s) ahead, where the clock
  says every foot will be, and finds the smoothest path of the body (a
  shift fore and aft over the feet and a roll) that keeps the centre of
  mass the gait's target inside the three feet down at every one of those
  ticks. This tick's body pose is that path's first point. The walk's old
  fixed sway (1° of roll, 3 mm fore and aft) and the crawl's lean solve are
  gone: one solve does both, from the model. A lift waits while the weight
  is not yet there. The gate (no lift while the body is more than 5° off
  the plan) and the catch (a swinging foot down at once when he tips 7°
  toward it) are the clock's, so every gait has them. The feet go to the
  board in quarter millimetres (they went in whole ones). Each leg's own
  servo delay (`[model.correction]` servo_lag_d_ms) moves that leg's foot
  earlier along its path; all are 0 until measured, so this changes
  nothing yet.
- **Speed and cadence are separate.** A walk goal (`WalkGoal`) has a speed
  and a cadence (0.6 to 1.6 of the gait's own: a faster cadence, shorter
  steps for the same speed). Faster than the gait's own cadence allows,
  stride first: a stride longer than a side may take in its swing (the
  swing at most 5.45 mm of it a tick: the body's slew limit) takes a swing
  a tick longer, up to the gait's longest stride (the walk 64 mm, the crawl
  60 on the longer side); then the cadence rises. Nothing on the remote
  sets the cadence yet. Backward the walk and the crawl lift their legs in
  the reversed order (RF RB LF LB), the forward cycle played back in time.
- **Judged in simulation, gait by gait** (docs/movement-engine-results.md,
  "Step 2"): against the tuned planner on the virtual body's judge, the
  walk rocks about half as much at 40 to 72 mm/s with more margin, at the
  same speed and prediction; its fastest joint is up to 45°/s faster at
  its top speeds (459°/s, under the body's 500). The trot is as before
  (its timing and pendulum landing kept). The crawl rocks less than half
  as much, at the same speed. All three replaced the planner; the old
  planner and its Python twin are deleted.
- **What the owner should see on the floor** (not yet tried): C4, A4, B4
  and B7/B5 as before. The walk should sway less from side to side (by the
  judge about half; the floor may show less of the difference: the judge
  rocks less than the floor does), its body moving a little fore and aft
  instead. The crawl (B4) should roll far less (it rolled up to 14°) and
  look smoother. The trot should look the same. A change of gait still
  goes through standing feet (walk to trot without squaring up is not
  built: the gaits' different lift patterns go through home).
- **How to judge again**, after a change or with new recordings:
  `make -C kernel/host build/engine-judge`, then
  `PYTHONPATH=mind python mind/tests/enginejudge.py table` and `changes`.
  The laptop reaches the engine only through that program (`kilo.engine`);
  there is no Python copy of it.

## What exists now (the heading hold, 2026-12-01)

- On boot 19, the engine's first floor run, the walk, the crawl and the
  trot turned left (walk-trial-results.md, "Boot 19"); the poses sent
  were left-right equal, the turn is the robot's (walking-and-balance.md
  §17). Now, walking with no steer asked, the mind holds the heading he
  started with: the gyro's turn (less its offset, learned while he stands
  still) trims the left and right strides through `Solver::set_trim`,
  slowly (about 2 s) and bounded (a steer of at most 0.6). Its learned
  part, the gait's own turn in deg/s, is logged at each walk's end and
  belongs in the model (`[model.travel]` `*_yaw_dps`); the next walk in
  that gait starts from it. A6 and C6 steer as before and set the
  heading he holds after. Since 2026-12-03 a turn in place is held the
  same way, at the rate the model plans (`*_turn_frac`, `*_turn_yaw_dps`).
  `kernel/mind/engine/heading.h`.

## What exists now (step 3, postures as goals, 2026-11-23)

- **The model knows what he sits and lies on.** The engine has a rest
  finder (`kernel/mind/engine/rest.h`): given any joint angles, it puts
  the rigid body down on the floor and tips it until it is steady, the way
  the tricks' Python model (`kilo.tricks.stance`) does, and says at what
  pitch and roll he comes to rest, on which points, and how far his centre
  of mass is inside them. The points that may carry him are the feet, the
  knees, the **haunches** (the rear corners of his underside), the
  **belly** (its front corners) and the tail's tip; anything else on the
  floor (his back, the Pi, the nose, a shoulder) counts as a fall. It
  takes each joint as the servo really reaches it (the pulse limits of
  Kilo's calibration, which stop some joints short of what is asked), so
  the one body model (`protocol/spec.toml` `[model.servo]`) now holds how
  the body turns an angle into a servo pulse (`dir`, `a2p_x1000`, `b_us`,
  `pulse_us`), and `[model.outline]` the shoulder housing's size
  (`hip_r_mm`). The outline's numbers are **estimates** (nobody has put a
  ruler to the frame's underside); what the recordings confirm is in the
  results ("Step 3").
- **Stand, sit and rest are goals.** Asked for one, the engine works out
  the move from the posture he is in (`engine/posture.h`), each time,
  from the model: the eight leg joints in four groups (front shoulders,
  front knees, hind shoulders, hind knees), moved all at once (the board's
  own way) or in two or three stages in any order, and the way whose
  centre of mass stays furthest inside what carries him is the move (at
  least 7.5 mm at its worst moment; all at once wins a tie). Where no
  straight way keeps that, it goes through another posture: sitting to
  lying goes up to standing first. The tempo is a dial (0.5 to 1.5; at 1
  a stage takes as long as the board's own posture change: 0.5 s for the
  largest). The move ends exactly in the board's posture, which the board
  then holds (with its balance correction if the goal asks for it).
- **Worked out a slice at a time.** Finding the way means following some
  50 candidate moves through the model, thousands of small steps
  (`engine/work.h` counts them: one "rest step" is about 19
  microseconds on the Pi). Done in one go it held the Pi's loop up to 0.57
  s on boot 19, long enough for the board's link watchdog to stop him. Now
  each pass of the loop does at most 64 rest steps (about 1.2 ms on the
  Pi; the loop then sleeps 1 ms and goes round again) and he holds still
  until the move is ready. A candidate is dropped as soon as it can no
  longer beat the best one found, which gives the same move with a
  quarter of the work. Each way is kept once found, and the six moves
  between standing, sitting and resting are worked out ahead, in the same
  slices, right after the Pi starts (about 27 000 rest steps: roughly a
  second), so a key normally finds its move ready. The stretch (step 4)
  is made the same way. Every pass of every Mind test on the laptop is
  held to this budget, counted rather than timed
  (`kernel/host/tests/mind_rig.h`), and the Pi logs a warning naming the
  part of the loop when a pass takes longer than a tick (20 ms) while the
  link is up (`util/pass_watch.h`); in a quiet pass, when nothing streams
  and the card saver may write, only one over 100 ms.
- **Who uses it**: the intents (`kernel/mind/intent/`, docs/intent.md),
  which play the engine's move for every step between standing, sitting
  and resting; the Python-planned moves (`kilo.intent.moves` and its JSON)
  are deleted. (They were behind a build switch until 2026-12-02; since
  then they are the only way.)
- **Judged in simulation** (`mind/tests/test_engine_postures.py`; results,
  "Step 3"): standing to sitting and back stay as they were (all at
  once, 0.5 s, 34 mm inside). Lying down goes front legs first, then the
  hind (8.9 mm inside at the worst moment; the board's all-at-once 3.2);
  getting up from lying goes hind legs first, then the front (8.0; the
  board's 3.2). Sitting to lying and back go through standing (8.9 and
  8.0; straight there 1.8). Played on the tricks' dynamics with the
  servos' lag and the legs' give, in the fit and at every corner of what
  the recordings allow: no fall, no stop, no servo over its limit, and he
  ends where the state estimate reads the posture asked for.
- **What the owner should see** (tried on the floor in boots 19 to 22):
  lying down (A7), the front folds first and then the rear, about 1.2 s in
  all instead of 0.5 s; getting up (B6), the rear rises first (the nose
  dips for a moment, like a cat's stretch), then the front; from sitting
  to lying he stands up on the way. Sitting down and standing up from
  sitting look as before.

## What exists now (step 4, the first trick, 2026-11-23)

- **The paw wash** (`kernel/mind/engine/paw.h`): the owner's first trick
  as a goal (decision 4). Standing, he moves his weight back and onto the
  other side (by the model: the body 7 mm back and rolled 5°, so that
  the centre of mass is 7 mm inside the three feet that stay down, twice
  the walk's 3.5 because he holds it; the lean is held until the servos
  have it before the paw leaves the floor), lifts a front paw, first just
  off the floor over a third of a second, then up beside his
  muzzle, tilts his head down to it, strokes down his face and back up two
  to four times, puts the paw down, and stands. It is made from the body
  model each time it is asked for, at the tempo and the number of strokes
  asked (0.5 to 2 times its own pace, 1 to 8 strokes), not played from a
  recording; either paw (the player mirrors it).
- **Safety.** A hold with the paw up is watched: if he is not standing
  still on three feet (the roll more than 6° off what the lean expects, or
  the pitch more than 6°), the trick stops and he goes back to STAND. The
  board's balance correction is off for it. Judged on the laptop
  (`mind/tests/test_engine_tricks.py`; results, "Step 4"): by the
  quasi-static model the centre of mass stays at least 3.2 mm inside the
  feet all along (6.4 mm but for the right paw on Kilo as recorded, whose
  right hind shoulder sits differently) and the head at least 16.7 mm from
  the paw (the rule: 10 mm,
  either way the pan turns); played on the tricks' dynamics with the
  servos' lag and the legs' give, it neither falls nor trips its guard in
  the fit or at any of the 19 corners of what the recordings allow.
- **Where it plays**: the random mode's face wash when he stands (A5, then
  A5 again for a trick: the trick drawn is the face wash one time in five).
  Sitting, since 2026-12-02 he stands up for it first and sits back down
  after (`PawGoal.from`); the recorded face washes are deleted.
- **What the owner should see** (not yet tried): standing in the random
  mode, now and then he leans back and a little to one side, lifts a front
  paw up beside his face, dips his head to it and wipes a few times, then
  stands again. It has never run on Kilo.
- **The stretch** (`kernel/mind/engine/stretch.h`, 2026-11-23), sitting or
  standing: the original Nybble's "str" as wishes on the model, made each
  time at the tempo asked (0.5 to 2; the random mode's 0.75): the front
  feet forward along the floor until the legs are straight out in front,
  the hind feet drawn forward under him at standing height (so the front
  goes down and the rear stays up, about 24 degrees nose down), the head
  up; held two seconds, the last 0.6 s of it the **shake** (both hind feet
  4 mm forward and back together three times, the tail swinging with them:
  `shake_frames()`, an overlay any held pose can take); then back. The
  moves down and back are the posture planner's (step 3), so from sitting
  he goes straight into the stretch and straight back to sitting, instead
  of standing up first and sitting down after. Judged on the laptop
  (`mind/tests/test_engine_tricks.py`; results, "Step 4"): as far inside
  his feet as the recorded stretch it replaced (34.4 mm), the head further
  from the front legs (30.3 mm; the recorded one's 27.6, the rule 10), no
  fall, stop or overload in the dynamics. The recorded stretches are
  deleted.
- **What the owner should see** (not yet tried): the stretch looks as
  before, a degree less deep (the model's leg stops at 95 % of its length,
  the original's at 97 %); from sitting he no longer stands up first: the
  front reaches forward as the rear comes up, and after the shake he sits
  straight back down (the trick takes 3.9 s instead of 4.5 at the random
  mode's pace).
- **The pee** (`kernel/mind/engine/pee.h`, 2026-12-02), standing or sitting
  (sitting: up to standing first and back down after): like a cat that
  leans away before it lifts the leg, he moves his weight forward and onto
  his left side first (by the model: the body 6 mm forward and rolled 5
  degrees, so that the centre of mass is 10 mm inside the two front feet and
  the left hind foot; the paw wash's 7 mm and the 3 mm the model does not
  know the centre of mass to), holds that until the servos have it, lifts
  the right hind foot just off the floor, then up beside his belly (the
  original's raised pose: shoulder 75, knee 0; with the lean his right side
  is up, so the leg shows lifted to the side), turns his head back toward
  it, tail up, holds, twitches the tail once to three times, and puts it all
  back. Either hind leg (the player mirrors it). It replaces the original
  Nybble's recorded pee, which tipped him over at every play
  ([movement-engine-results.md](movement-engine-results.md), "The pee").
  The tail cannot help carry him here: standing, its tip is about 80 mm
  above the floor (the model), and swung down it would touch behind the
  hind feet, outside the edge he would tip over. Judged on the laptop
  (`mind/tests/test_watch.py`; results, "The pee"): the predictor's
  corners do not tip it (10.4 mm inside, 4.3 mm with the centre of mass 7 mm
  to the right), and in the trick dynamics at every corner of what the
  recordings allow the roll stays between 0 and 6 degrees, no fall.
- **What the owner should see** (not yet tried): in the random mode, now
  and then he stands (if sitting), shifts forward and leans to one side,
  lifts the other hind leg up beside his belly, looks back at it with his
  tail up and twitching, then puts it down (and sits again).
- **Since 2026-12-02** the random mode's sniff and check around are the
  original's tricks as the engine makes them (below), from the posture he
  holds and back to it; its face wash is the paw wash, from sitting too.
  Nothing it plays is recorded.

## What exists now (the original firmware's tricks, 2026-12-02)

- **One mechanism for twenty-two tricks** (`kernel/mind/engine/skill.h`,
  docs/tricks.md): the poses are the original's own keyframes, read from
  `legacy/InstinctNybble.h` (built into the mind), taken as written (Kilo's
  joints are the original's, numbered, turned and zeroed the same; each
  angle kept in its joint's limits); the timing is the original's at half
  its speed (`[host] trick_pace_pct`, 2026-12-04) and never quicker than
  the board's slew (docs/tricks.md "The pace"); the way
  in from his posture and back to it are the posture moves (step 3); and
  the rest finder predicts each pose's pitch and roll, which go to the
  board as each pose's expected attitude, into the log against the reading,
  and into the flight recorder (`kilo log trick`, `kilo model score
  --tricks`).
- **The model decides before anything moves**: a trick predicted to put him
  on his side, back or nose, or to fall over, is risky and plays only from
  the laptop (`kilo trick NAME --host IP`); seven are today (angry, boxing,
  push-ups, hands up, handstand, hug, play dead). Rows 2 and 3 of the remote
  play six of the others; the random mode draws from the rest.
- **The recorded copies of the same tricks are deleted** (hi, scratch,
  push-ups, check_around, sniff, butt_up); since the same day the rest of
  the recorded library is gone too (the top of this page).
- **The B2 meow is gone** (the speaker is not wired): B2 is the kick.

## What exists now (the rear-up and the servo load, 2026-12-02)

- **The servo load** (`kernel/mind/engine/rest.h`: `leg_load`, `worst_load`;
  [model.servo] `hold_kgcm`, `hold_over_s`): for any pose and whatever touches
  the floor (feet, knees, haunches, belly, tail), what each leg servo must
  hold: his weight shared among the contacts (each a spring of the same
  stiffness under a rigid body, the tail half as stiff; points within 3 mm of
  the floor share too), times each foot's horizontal distance from the joint,
  in kg cm. `hold_kgcm` (0.9, an estimate) is what a servo holds for as long
  as asked; past it a servo holds `hold_over_s` (1.0 s, fitted to the
  rear-ups of boots 20 and 21) and then gives way. **Every move that follows
  its path with `follow()` / `follow_sample()` now gets the load for free**:
  `Along::load_hi` (the most any leg servo carries along the move, kg cm),
  `load_joint` (which), and `over_frac()` (the share of the move past
  `hold_kgcm`; times the move's length, the seconds). Postures, the stretch
  and the get-up use `follow` already and can check it; the walker can call
  `worst_load` on the rest of each planned pose. `engine-judge --rest ...
  [--from P]` prints it for any pose; `python -m kilo.measure.hold` scores the
  model with it against the recordings.
- **The rear-up** (`kernel/mind/engine/rear.h`, A1 with `KILO_REAR_UP=1`;
  docs/rear-up-trick.md, 2026-12-06): one continuous move, no stages, the
  tail straight back (servo 0) throughout. From standing he crouches, pushes
  his chest up until the tail tip is on the floor under him (all four feet
  still carrying), quickly gathers his weight back over the hind feet and the
  tail tip, rears up onto them (57 degrees by the model, the paws 229 mm up),
  stretches, bats with each paw and comes down the way he went up, ending
  standing. Every move and every stop's way down is checked by the rules
  every move keeps: no topple over 6 mm, the centre of mass at least 3 mm
  inside what carries him (`Along::share_margin`), a servo past `hold_kgcm`
  for at most `hold_over_s` in all. Made from the model each time, a slice
  per loop pass. It logs the predicted loads and margins when it starts.
- **Closed loop while it moves** (`tricks/model.h`, the player): the path
  watch (the nose-up pitch the model predicts at every moment; more than 10
  degrees off: down), the roll (9) and the nose rising (90 degrees a second);
  a stop from the top on is the planned way down, not a straight line; every
  0.2 s a log line of measured against predicted.


## What exists now (every move is watched, 2026-12-02)

Why: on boot 21 the random mode's recorded pee played twice and both
times he went over to his right side (roll -23 degrees, nose up 23) and
hung there for 3 seconds; boots 17 and 20 show the same. The log said
DONE, the session's summary listed no trick at all, the board reported a
reference and a correction of 0 all along, and nothing compared what the
body did with what the model expected
([movement-engine-results.md](movement-engine-results.md), "The pee").
Now:

1. **One predictor for every move** (`kernel/mind/engine/predict.h`). Before
   the trick player sends the first key of any move (a recorded trick, the
   paw wash, the stretch, the pee, a posture change, the rear-up), it works
   out, a slice per loop pass, what the one body model says the move does
   to his attitude: each move followed by the rest finder (step 3's) from
   the posture he is in, at every 2 degrees of joint change. It does this
   five times: once with the model as it is, and four times with the
   centre of mass 3 mm to the left, right, front and back (what the
   recordings leave open). Out come, per keyframe, the pitch and roll the
   tilt sensor should read, and how much the four "corners" disagree.
2. **A move the model says tips him is refused.** If, in any of the five,
   something but his feet, knees, haunches, belly or tail touches the
   floor, a point drops more than 6 mm at once, or a corner ends up more
   than 10 degrees away from the nominal, the player refuses the move before
   anything moves: the log says `trick NAME: refused: the model says he tips
   over: ...`, the summary counts it (`model_refused=`). The recorded pee
   is refused this way (from sitting, at the lift: with the centre of mass 3
   mm to the right the model has him over onto the lifting leg). Not
   refused on this ground: the rear-up (its own path, planned on the same
   model with its own checks: its rock back onto the haunches is its
   design) and the get-up from lying (its own checks and watch, below:
   "The get-up on the one model").
3. **Every pose carries the prediction, and the board always reports the
   error.** Each POSE key carries the pitch and roll the model predicts
   there (it used to carry one fixed attitude per trick: 0 for the recorded
   ones). The board reports that reference in TELEMETRY `ref_pitch` and
   `ref_roll` whenever a stream of poses plays, its balance on or not, so
   measured minus reference is the error against the model at every tick,
   for walks and tricks alike (it reported 0 while its balance was off).
   The board also corrects (its joint-space balance, flag BALANCE) on every
   keyframe where the model has him on his four feet alone, 10 mm inside
   them, as well as where the trick asked; not on three feet, where a
   correction would push through the feet he pivots on (the board's own
   rule for the walks).
4. **The mind watches the error.** On every reading, the player compares
   the measured roll and nose-up with the model's path between the
   keyframes (120 ms late, as the servos are): a straight line between
   their predictions, along the key's ease, bent through the move's
   **knot** where the model's own path bends by a degree or more (boot 23:
   lying down, the left front knee stops at the end of its servo's travel
   five sixths of the way and only then does he roll 7 degrees; the
   straight line had him 5 to 6 degrees off on every lie-down and
   stand-up). Five readings in a row (0.2 s) more than 8 degrees off on
   either axis (plus the corners' spread there and what the path departs
   from that line) is **OFF BALANCE**: a warning line

   `trick pee_sit: OFF BALANCE at 1.62 s in frame 3: roll -22.9 deg (the model 5.5), nose up 20.0 (the model -2.3), band 8.0: stopping`

   and the move stops: the trick's end posture over its stop time (for the
   random mode's tricks the posture he started in; the rear-up: its planned
   way down). Every trick's end line says how far off
   the model it got at most (`...; off the model at most 2.3 deg at 1.40 s
   (roll -1.0/0.5, nose up 3.1/2.3)`: measured/model; `; OFF BALANCE, ...`
   and a warning when the watch stopped it), and the
   session's `tricks:` line counts `off_balance=N` with the tricks' names.
   Every trick is now a run of the flight recorder (the random mode's were
   left out), with a `model` mark (the prediction) and a `watch` mark (what
   the watch saw).
5. **The laptop flags it too.** `python -m kilo.logs tricks FILE.krec` lists
   every trick played with how far off the model it got, OFF BALANCE ones
   loudly (`!!! OFF BALANCE`), and the model's verdict; `summary` and
   `trick`/`run` print the same. For a recording made before this, it asks
   the same predictor (through `engine-judge --predict`) with the joint
   angles the mind sent; for boots up to 18 (no poses recorded) it judges
   the roll from where the trick started.
6. **After every floor run, the whole boot at once.** `python -m kilo.logs
   boot rec-card-bNN.krec --card-log kilo-card-bNN.log` checks every move of
   the boot, not only the ones in question: each trick, posture move and
   walk with its measured minus model nose up and roll (largest and rms),
   how it ended and why, the board's JOINT_TRAVEL, POSE_UNDERRUN, `limited`
   ticks and largest balance correction during it, the body's own posture
   moves (which the model does not predict), every key and what it did
   (ignored or refused presses marked), the flash, the link, the Pi's loop
   and the battery; and at the end one table, move by move, with a verdict
   (matches within 4 degrees / off but inside the band / OFF BALANCE).

What the owner should see (not yet tried): nothing new while all goes
well. If a move goes over, he stops it and goes back to sitting or standing
within about a quarter of a second, and the log and the summary say so.

## Summary (half a page)

Today Kilo has three ways to move that share one body model but nothing
else: the **gaits** (the mind streams foot positions, `kernel/mind/planner/`),
the **postures and intents** (moves planned once and played,
`kernel/mind/intent/`), and the **tricks** (keyframes uploaded to and played
by the body, `kernel/mind/tricks/`, `body/src/core/keyframe.cpp`), plus the
body's own fixed get-up (**rc**). Each was built for one job, so none of them
can be interrupted, re-timed or adapted by the others.

The proposal: **one engine in the mind** that is given a goal ("be standing",
"walk there at this pace", "lick the left paw", "get up") and every 20 ms
works out the poses Kilo should take next from the model and what the
board reports right now. A movement is no longer a recording to replay but a
small set of wishes (which feet carry him, where his weight goes, where a
paw goes, at what tempo) that the engine re-solves every tick from where
Kilo actually is. Tempo is a dial, not a property of a recording. Getting
up is steered by the measured roll, not played blind.

**The board is not a puppet.** In the owner's words: "We absolutely need to
be clear on the role of the board. It's not a puppet. It's an independent
layer responsible for assuming a series of poses and automatically
correcting error and surfacing that as a stream of data for high level
planning." So the mind sends the board **poses to assume, each with the
time to reach it**; the board gets there by itself (slew and joint limits,
its 50 Hz servo loop), corrects the error it measures on its own (the
balance correction), keeps working toward the last pose and holding it if
the mind goes quiet, and reports, every tick, what it corrected, what it
could not do and the error left over. The mind plans from that report. The
board loses the trick player, rc and the FEET-only format: **one pose
message** replaces FEET and the five TRICK messages, which frees an
estimated 300 B of the board's RAM (it has almost none spare today) and
1.5-2 KB of flash **(est.)**.

The way there is six steps, each tried on the floor and each deleting what
it replaces. Part one says what the recordings already settled and what
only the floor can. Step 1 is built (above); 2 to 6 remain.

## Part one: what to learn first

**A. Learned from the recordings (done 2026-11-22;
[results](movement-engine-results.md), `mind/tests/enginestudy.py all`
recomputes it after new floor runs).** All from the old gaits and builds
of 2026-11-17 to 11-21.

1. **The link is steady and early.** Every FEET reached the body at least
   77 ms before its tick with the 100 ms look-ahead (17 852 ticks, 0
   late, 0 underruns); TELEMETRY arrives within 2.7 ms of its slot. A
   **60 ms look-ahead (3 ticks)** would have kept 25 ms in hand on every
   recorded tick. A reading reaches a changed command through the mind in
   about 75 ms then (110-120 ms now).
2. **Three feet hold the weight from about 0-2 mm inside**, not 10: over
   681 single-leg swings the tilt toward the lifted foot is +3.4° with the
   weight 2-6 mm outside, +1.7° at 0-2 mm inside, +0.1-0.3° at 2-6 mm
   inside (inferred, medium confidence: those swings are short). The
   engine keeps **3 mm**. The new walk (+0.4 mm at the hand-over) should
   rock a little there, far less than the old walk.
3. **The body's correction is small and mostly frozen in gaits** (held 64 %
   of GAIT ticks; median 0.75°), and standing it is largely a steady 0.5°
   lean against the IMU's 2.4° mounting offset, which it takes for real
   tilt. It does not shape the gait.
4. **The servo lag does not follow the battery**: 105-127 ms (median 123)
   at 6.6-7.7 V, no trend over 10 runs. One fixed lead.
5. **The state estimate is right upright** (99.7-100 % over 38 000 judged
   frames, 2 brief wrong stretches); lying it is untested (65 still frames
   after falls).
6. **Getting up**: rc got him up at the first try in 4 of 6 floor falls,
   once at the third, once not at all (tail down: no try). Rolls come in
   bursts of 0.1-0.8 s (median 0.16 s, up to 175°), at up to 580°/s.
7. **Tricks keep time** (keyframes within 8-41 ms of schedule, 48
   keyframes). Whether the IMU follows the model off a stance is not known:
   every recorded trick is a replaced rear-up design.

**B. Needs Kilo on the floor** (keys after the pending merges: C4 walk,
A4 the trot, C5 twice the self-measurement, A1 rear-up, B1 the righting
get-up (by himself since 2026-12-04), A5 the random mode; no step is
timed). No trial is needed for the link delay or the battery lag (A1, A4).

8. **The new walk** (C4 at each level, B7/B5; docs/walk-trial.md, with a
   side video), then `walkstudy.py floor` and `enginestudy.py margin`.
   *Answers* item 2 for the new walk itself: the recordings say a margin
   near 0 rocks a little; this says how much.
9. **Self-measurement v2** (C5 twice), two or three runs on the same floor.
   *Answers:* the centre of mass height (the first run hit the fit's limit),
   the feet rectangle, sag under load, the IMU's offset (which must then
   reach the board, item 3), and how much these vary between runs, which
   tells how much the engine should adapt them live.
10. **The trot** (A4, B7 up to level 5) with video: slip on the long stride.
    *Answers:* whether slipping is common enough to need detecting.
11. **Tricks in the random mode** (A5, then A5 again for each trick): do
    they look right at the original timing? Let one rear-up (A1) run to
    its end. *Answers:* which moves are worth keeping as goals, and, with
    today's library in the recordings, the IMU against the model (item 7).
12. **Falls with hands off**, before step 1 deletes rc: the built-in rc (a
    build without the righting switch) and B1 (with it), on each side, the
    back and once nose or tail down, filmed. Leave him lying still for a
    few seconds once before touching anything. *Answers:* which phase of a
    get-up fails, whether a few actions chosen from the measured roll can
    do it, and the estimate's lying states (item 5).
13. **A slope and a push**: standing (B6) with a book under the two left
    feet, then a gentle push from the side; the same while walking (C4).
    *Answers:* how big the residual is that the board's correction leaves,
    and how big the disturbance must be before a step has to change.

## Part two: the architecture

### Layers

```
behaviour, remote, guard   -> GOALS        (a few per second)
engine: goal -> TASK       -> what must hold: support, weight, paw, tempo
engine: tick solver, 50 Hz -> POSES with the time to reach each, a few ticks ahead
board, 50 Hz               -> assumes the poses: slew, limits, its own balance
                              correction; reports corrections, limits hit, residual
observer (mind, every TELEMETRY) -> state, errors, contact guesses -> back to the engine
```

- **Goal** (new `kernel/mind/engine/goal.h`): a small struct, one of
  `Be{STANDING|SITTING|RESTING}`, `Go{velocity, turn, pace, cadence}`,
  `Do{trick, side, tempo, repeats}`, `Right{}`, `Measure{}`, `Hold{}`. A new
  goal replaces the old one at any tick; the engine works out the way from
  the current state to the new one. The behaviour runner, the remote and the
  distance guard only ever make goals.
- **Task**: what the goal means right now, in the model's terms. Not a list
  of poses. Its parts:
  - a **contact plan**: for each foot, on the ground or not, from a gait
    clock (below) or from the goal (three feet for a paw trick);
  - a **weight target**: where the centre of mass must be, as a margin
    inside the support the contact plan leaves (from the model,
    `model.h`): 3 mm inside three feet (results item 2);
  - **body targets**: height, pitch, roll, fore-aft shift;
  - **end-effector targets** for free limbs: a paw at a point relative to
    the head, the head and tail angles;
  - **limits**: joint speed (the board's 500°/s slew), the servos' load from
    the model (as the rear-up and righting checks do now).
- **Tick solver** (`engine/solve.cpp`): each tick, from the task and the
  observer's estimate, the body pose and the four feet, then the joint
  angles by the same planar two-link IK the model already has. It looks
  ahead over the next swing (about 0.2-0.5 s) for the weight path, as the
  planner's solve before a lift does now (§10), but redoes it whenever the
  goal, tempo or measured state change, not once per move.

### A movement is wishes plus a clock, not keyframes

- **Gait clock**: each leg has a phase 0..1 advancing at the cadence. A gait
  is four phase offsets and a duty factor: the walk (lateral sequence, LB LF
  RB RF, duty 0.77), the trot (diagonals), the crawl. The swing foot's path
  and landing point follow from the phase, the commanded velocity and the
  weight target. Today's `patterns`, `plan`, `walker` and `trot` become this
  one clock and one table of offsets.
- **Tempo is live**: cadence and stride are separate dials. A goal may set
  both, or only a speed and let the engine choose the cadence (cats lengthen
  the stride first, §16.2). Changing gait means moving the offsets toward the
  new ones over a cycle rather than walking the legs home and starting again
  (today's change between walk and trot takes 1.5-2 s, §16.6).
- **The clock can wait**: today's lift gate (no lift while more than 5° off
  the plan, up to 0.5 s) becomes "the phase stops advancing"; today's catch
  (a swinging foot comes down when he tips 7° toward it) becomes "this
  foot's contact comes early". Both already exist in `plan.cpp`; they become
  properties of the clock that every movement gets, including tricks.
- **Tricks use the same clock**: "lift a paw and wash the face" (the first
  trick rebuilt, decision 4) is: contact plan three feet, weight 3 mm inside
  their triangle, the free paw to a point under the chin, head tilted down
  to meet it, a small paw stroke at the tempo. "Stretch" is: front feet
  forward, body low in front, hold. Because these are wishes, they are
  valid from any pose the solver can reach: from sitting, a paw trick needs
  no three-foot shift; from standing it does, and the engine makes it.
- **A shake is an overlay, not a pose.** The owner asked (2026-11-22) for
  the stretch to end with a little shake of the raised rear, and how that
  is expressed here. In the engine the stretch is a held goal: front low,
  rear high, head up. The shake is not part of that goal: it is an
  overlay, a small oscillation with an amplitude (a few mm of the rear) and
  a rate (a few swings a second) added on top of whatever pose is being
  held. Built (step 4): `engine/stretch.h` `shake_frames()` puts it on any
  held pose (the hind feet 4 mm forward and back three times, the tail
  with them), at any tempo; the stretch is its first user.

### Balance: the board's layer, and what the mind does above it

The board corrects in its own tick: about 4 ms from IMU to servo command
plus up to 10 ms of IMU sample age **(est.)** (docs/architecture.md §2). A
loop through the mind is, measured: 5 ticks between the reading the mind
had and the tick its command plays (100 ms look-ahead), plus 5-15 ms
inside the board's tick; about 75 ms with the 60 ms look-ahead this
proposal takes. The servos themselves take about 120 ms (measured 105-127
ms in the walks). A tip grows with an e-folding time of about 65-112 ms
(self-measurement, one timed tip).

So:

- **On the board, as its own layer** (decided 2026-11-22): the balance
  correction (its reference is the engine's predicted attitude, so it only
  sees model error), slew and joint limits, the watchdog's hold, settle
  and rest, battery limits, fall detection. These act in the first 100 ms
  and need nothing from the mind in that time. Today the correction is
  small (median 0.75°) and held while any foot is up, so it does not shape
  a gait; it must be given the IMU's measured offset, or it keeps leaning
  against a tilt that is not there (results item 3).
- **The board reports what it did**, every tick: the correction it carries,
  the reference it held to, the residual (attitude minus reference), on or
  frozen, the feet it corrected through, and, new, which limits cut the
  pose it was given and the joint angles it commanded. The observer reads
  this as data, not as an echo of what was sent.
- **In the mind**: everything that changes the *plan*: where the next foot
  lands, waiting or hurrying a phase, leaning uphill on a slope, widening
  the stance after a push, slowing on a low battery. These act over the next
  step (200-500 ms), where the 75 ms through the mind is small against the
  servos'. The catch (a swinging foot down early) stays in the mind: its
  loop is shorter than one tip's growth plus the servos.

### Contact and support without foot sensors

Kilo has no foot switches and no servo position feedback. Contact is
therefore a belief: the plan says which feet are down; the observer checks
it against the attitude and the board's report. A measured tilt toward a
foot the plan says is down means that foot is not carrying (a slip, a
hole, a soft floor); a steady offset means a slope or a model error (the
self-measurement's 2.4° nose-down is one). The existing error estimator
(`planner/errors.cpp`: offset and lag from the telemetry) becomes the
observer's, and its results feed the engine live, within bounds: a learned
centre-of-mass offset shifts the weight target. The servo lead is one
fixed number from the self-measurement: it did not change with the battery
(results item 4). Slipping forward can also show in the distance sensor
when facing a wall (80 ms cadence), as progress smaller than commanded;
that is a later addition.

### Each servo: its own lag and strength

The servo lead above is one number for the whole robot. The owner's rule
(2026-11-22): the model must have a place for each servo's own lag and its
own strength, because one slow or weak servo is enough to tip a move that
loads it (the rear-up of 2026-11-22 rolled left as the hind legs pushed;
docs/rear-up-trick-results.md).

**Where it lives.** In the one body model, `protocol/spec.toml`
`[model.correction]`, by the body's joint id 0..15 (the same numbering as
the servo zeros): `servo_lag_d_ms` (this servo starts moving this much later
than the robot's `servo_lag_ms`), `servo_tau_d_ms` (it closes the gap this
much slower than `servo_tau_ms`) and `servo_give` (it gives under load this
many times the legs' `sag_deg_per_kg_cm`). The defaults (0, 0, 1) say every
servo is the robot's, which is all that has been measured, so nothing Kilo
does changes until a measurement says otherwise. Python `BodyModel`
(`joint_lag_ms`, `joint_tau_ms`, `joint_sag`) and C++
`kernel/mind/planner/model.h` (`joint_lag_ms`, `joint_tau_ms`) read them;
`kilo model show` lists them; `kilo model apply` writes them from a fit
file's `lag_d_ms:JOINT`, `tau_d_ms:JOINT` and `give:JOINT` numbers (JOINT a
name such as `lb_knee`). The tricks' model (`kilo.tricks.dynamics`) already
plays each servo with its own lag, time constant and give when they
differ.

**Who uses it, and how.** The knowledge stays in the model; the mind plans
with it; the board does not need it (it holds poses and corrects what is
left):

- the engine's walks send each leg its own lead (built in step 2, per leg:
  the mean of its shoulder's and its knee's): a leg 30 ms slower gets its
  foot 30 ms earlier along its path, so the legs arrive together;
- a move that loads one side (the rear-up's push, getting up) is checked in
  the tricks' model with that side's give and lag, and paced so the slower
  side keeps up: the move's duration is set by the slowest servo it loads;
- the engine's observer compares the attitude it predicts (with each
  servo's numbers) against the measured one; a residual that grows only
  when one leg is loaded points at that leg.

**How it would be measured** (not built yet). The present self-measurement
moves legs in pairs (front against back, left against right), so it sees
the robot's lag and give, not a servo's. The step that would: on four
feet, the body 10 mm forward so that each hind leg carries about a third of
the weight, one hind leg at a time lengthened 3 mm in one tick and held,
then shortened back; the IMU's roll and pitch over the next 300 ms give
that leg's dead time and time constant (the moment the tilt starts and how
fast it gets there), and the held tilt against the model's gives its give
under that load. Then the same for each front leg, the body 10 mm back.
Eight short steps, each a 3 mm move on four feet (no tip possible), about
15 s in all; comparing left with right needs no absolute model, only the
two answers. The 25-per-second telemetry limits the timing to about 20 ms,
which is enough for the 40 ms or more that would matter.

### Lying down and getting up

The lying simulator reproduces none of the four recorded rc get-ups
(docs/righting-results.md), so no open-loop sequence designed in it can be
trusted. rc itself got him up at the first try in 4 of 6 floor falls.
Proposal:

- A few **actions** the model suggests, each a task like any other: "kick
  with the legs underneath", "throw the legs on top over", "tuck the head",
  "fold", "push up to the belly" (the righting branch's kick and throw are
  the first two).
- A **policy in the mind**, ticked at 50 Hz on the measured roll and roll
  rate: which action for this roll band and side; switch when the roll has
  not improved for 0.3 s (the recorded rolls come in bursts of 0.1-0.8 s,
  median 0.16 s); give up after three tries (as the experiment does: limp
  and a meow). The board must stream TELEMETRY at 50 Hz while lying (25 Hz
  today outside a walk).
- **Learning from each try**: log (start roll band, action, outcome). After
  enough falls the policy prefers what worked on Kilo, not what worked in
  the simulator. The simulator only ranks the first candidates and screens
  servo loads.
- **No body reflex**, as decided 2026-11-21 and 2026-11-22: the board
  detects the fall, holds the legs soft and reports; getting up is a goal.
  rc is deleted at step 1.

## Part three: what it replaces and deletes

Deleted outright once its step lands (git keeps it):

- Mind, C++ (**done in step 2**): `kernel/mind/planner/{patterns,plan,trot}.*`
  became `kernel/mind/engine/{gait,clock,solve}.*`, the walker moved to
  `engine/walker.*`; `kernel/mind/intent/intent.*`, `intent.gen.*`,
  `gen_intent.py`, `table.h` (the posture graph and its moves;
  `estimate.*` moves to the observer); `kernel/mind/tricks/{player,library,library.gen}.*`,
  `gen_library.py` (all deleted by 2026-12-02); the righting moves in `intent/`.
- Mind, Python references: `mind/kilo/planner/{patterns,plan,walker}.py`
  (**done in step 2**, with their tests and the walk simulations
  `walksim.py`, `stridesim.py`, `stopsim.py`),
  `mind/kilo/intent/{graph,moves}.py` and `moves/`, `mind/kilo/tricks/{library,legacy,import_legacy,player,rear_up}.py`
  and `library/`; their vector generators and vector files under
  `kernel/host/tests/`. The engine is written once, in C++, and tested in
  the laptop build of the kernel (decision 3). Kept in Python as tools:
  `dynamics.py`, `righting.py` (the simulators), `measure/` (the fit), the
  study scripts.
- Protocol (**done in step 1**): `FEET`, `TRICK_BEGIN`, `TRICK_FRAMES`,
  `TRICK_COMMIT`, `TRICK_PLAY`, `TRICK_STOP`, `FALL_RC` are gone, replaced
  by one `POSE` message of 31 B (1850 B/s at 50 Hz, 7 % of the line): per
  leg a foot (x, z in quarter mm: x ±120 mm, z 15-110 mm) or two joint
  angles, the head and tail angles or "leave them", the attitude the engine
  expects there, the feet that carry him, and flags (which legs are angles,
  balance, may-play-while-fallen, eased). TELEMETRY's `limited` says which
  legs a joint limit, the slew, the end of a servo's travel or the leg's
  reach cut, and EVENT `JOINT_TRAVEL` which joint its travel stopped and by
  how much; the commanded joint angles are the JOINTS stream, which the mind
  can turn on. The mind knows each joint's travel before it sends a pose
  (the calibration in `[model.servo]`: `engine::applied`), and the intent
  logs any move that asks past it ("intent travel").
- Board (**done in step 1**): `core/keyframe.*` and `core/feet.*` replaced
  by `core/stream.*`; rc and its states gone from `reflex`/`body.cpp`/
  `posture.cpp`; the trick dispatch gone from `link.cpp`. Freed: 478 B of
  flash and 290 B of RAM (the estimate was 300 B and 1.5-2 KB: the new
  stream player, with its interpolation and joint mode, took back about
  1 KB of what keyframe.cpp gave). The joint-space balance gains stay
  (the built-in postures and the tricks' frames use them).

## Part four: the path

Every step is tried on the floor with keys he already has, and deletes
what it replaces.

1. **One stream (built 2026-11-22, not yet tried on the floor).** `POSE`
   replaces FEET and the TRICK messages; the board's trick player and rc
   are gone. The look-ahead is 60 ms. The walker sends POSE in foot mode;
   the tricks and intent moves go as one joint-mode pose per keyframe
   phase (the board interpolates between them). Floor try: every key looks
   as before; tricks at the same timing (compare the recordings of item
   11); after a fall he lies soft and reports, and the mind's get-up (by
   himself, or B1) runs through the new stream.
   *Why first*: every later step needs it, it gives the board back the RAM
   the rest needs, and it changes no movement, so a difference on the
   floor is the transport's fault and easy to find.
2. **Gait clock and solver (built 2026-11-23, not yet tried on the floor).**
   Walk, trot and crawl are rows on one clock; `planner/` (but the model
   and the error) is gone. Floor try: C4, A4, B4, B7/B5 mid-walk, judged
   by the roll numbers `walkstudy.py floor` computes. The tempo changes
   without a stop (it did before, too). Not built: walk to trot without
   squaring up (the offsets could slew from one to the other, the clock
   allows it; judged in simulation only through home so far).
3. **Postures as goals (built 2026-11-23, not yet tried on the floor).**
   Stand, sit, rest from the state he is in, the move made from the model
   each time at a tempo; the intents' Python-planned moves are gone (the
   intents' graph stays for the fallen states). Tried on the floor in boots
   19 to 22 (docs/intent-results.md); the only way since 2026-12-02.
4. **Tricks as goals (begun 2026-11-23: the paw lift on three feet and the
   face wash, standing; the stretch; 2026-12-02 the pee).** The kept tricks (item 11) rewritten as tasks with
   a tempo; the keyframe library went (2026-12-02). Floor try: A5 twice, A1 (rear up as
   "nose up to N degrees").
5. **Closed-loop getting up (begun 2026-12-01: the pop, `engine/pop.h`).**
   The old firmware's rc made from the model each try: a throw over one
   side at the servos' full speed, the catch onto his feet held back until
   the IMU says he is over his side (the trick player's gates), up to three
   different tries (the other side, more wind-up), then limp. It replaced
   the quasi-static righting moves. Since 2026-12-02 on the one model like
   every move (above, "The get-up on the one model"). Floor try: B1 from
   each side and the back on a blanket (docs/righting.md); then the same as
   a goal the engine sets itself after a fall.
6. **Live adaptation.** The observer's offsets feed the engine within
   bounds; slope lean; a changed step after a push. Floor try: item 13
   again, before and after.

**Main risks.** The mind now plans every movement: a kernel stall becomes
the board finishing its last pose and holding it with its correction on
(the watchdog then settles him), so a stall mid-trick leaves him in that
pose rather than mid-fall; the solver must only send poses that are safe
to hold. The solver replaces tuned, floor-tested code (the walk, the quick
stop) and will at first be worse at something. Between step 1 and step 5
he does not get up by himself (decision 1).

**What the remaining steps need that the laptop cannot give.** Step 2 is
judged against RockingPhysics (results, "Step 2"); the floor (items 8 and
10) has the last word: the walk it replaced was tuned there. Steps 3 and 4 build on step 2's solver. Step 5
needs falls recorded with hands off (item 12): nothing on the laptop
predicts a get-up. Step 6 needs item 13 (a slope and a push). The
per-servo lag and give in `[model.correction]` are all at their defaults
(nothing measured): the engine reads the lag when it plans (step 2), but
until the measurement of "Each servo" above is built and run it changes
nothing.

**Honest unknowns.** Whether 3 mm inside three feet holds on the floor for
the new walk (item 8; the recordings say so only for the old gaits).
Whether a few actions and a policy can get him up at all, since nothing we
have can predict a get-up (item 12). Whether the IMU follows the model off
a plain stance (item 11). Whether hobby servos with no feedback follow
wishes smoothly enough to look cat-like, or need the tempo kept low.

## The owner's decisions (2026-11-22)

1. **rc, the board's built-in get-up, is deleted at step 1.** Until step 5
   brings the new get-up he does not get up by himself; B1 runs the
   righting experiment (since 2026-12-01 the engine's get-up, step 5)
   through the new stream.
2. **The balance correction stays on the board, "for sure".** The board is
   an independent layer: it assumes the poses it is given, corrects error
   by itself and reports what it corrected as a data stream the mind plans
   from (the owner's words are in the summary).
3. **The engine is written once, in C++**, tested in the laptop build of
   the kernel; no Python reference twin. Python stays for the simulators,
   the measurement fit and the study scripts.
4. **The first trick rebuilt as a goal: lifting a front paw on three feet
   and washing the face with it**, at a tempo the random mode can vary.
