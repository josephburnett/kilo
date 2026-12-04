# Walking and balance: what we have, why the trot tips, what the model should be

**Since 2026-11-23 the planner this document designs is replaced** by the
movement engine's step clock and solver (docs/movement-engine.md, step 2;
its judgement against the planner in docs/movement-engine-results.md). What
follows is the history and the reasoning the engine kept (the gaits'
timing, the trot's pendulum, the quick stop, the gate and the catch); the
code it names under `kernel/mind/planner/` (other than the model) and
`mind/kilo/planner/` (other than the model and the error) is gone.

Written 2026-10-13 after the first floor drives (trot at 1000 ms with
balance on: "wobbles so much when walking that he tipped over"; tricks fine).
Numbers use Kilo's measured geometry: legs 45 + 50 mm, body 123 mm long,
feet 65 mm apart, body height 0.80 × 95 = 76 mm, centre of mass about 80 mm
up. Code at the time: `body/src/core/gait.cpp`, `balance.cpp`, `body.cpp`
(the wiring); design: `docs/architecture.md` §3d, §3f. The body's gait
generator is gone since protocol 2.0 (commit a38580e): the mind now plans
the feet (`kernel/mind/planner/`) and streams them to the body as poses
(`POSE`, protocol 3.0), which it plays (`body/src/core/stream.cpp`).

**The trot today is section 15's** (the "long trot" of 2026-11-21; the only
trot since 2026-11-22, when the owner judged it "much better" and asked for
the old one to go). Sections 11 to 14 describe the trot it replaced (a
fixed 8-tick swing, a 44 mm top stride, remote levels up to 230 mm/s);
their floor measurements stay true as measurements of that trot, their
planned and simulated numbers are not today's trot's.

## 1. What we have

**The gait** is open loop. Each leg follows a fixed foot path in its own
plane (back along the ground in stance, a cosine arc in swing), timed by a
global phase. Nothing about it depends on what the body is doing. It knows
the body height and a commanded pose (pitch, roll) and that is all.

**The balance** is a slow leveller. Once per 20 ms tick it takes the measured
pitch and roll, subtracts its own correction and the commanded pose to get a
"ground slope", and asks for leg-length changes (front/back, left/right)
that would level the body on that slope. Between the sensor and the legs
there is a 2° dead band, a low-pass (about 60 ms), a slew of 1° per tick
(50°/s), a clamp of 15°, and the servos themselves (about 150 ms). The loop
takes roughly 250 ms to act on what it sees.

**The coupling** is one number pair: the balance's pitch/roll corrections
are added to the gait's pose terms, so the stance feet get longer or shorter.
The balance does not know which feet are on the ground, where the gait is in
its cycle, or what the body is about to do. The gait does not know the
balance exists. The balance also cannot tell the body's own rocking (caused
by the gait) from a slope: it levels against both, late.

That design is right for standing on a slope, which is what it was built and
tested for (H13: level within the dead band at Kp 0.99). It was never a
walking stabiliser, and the numbers below say it cannot be one.

## 2. Why the trot tips, in numbers

A trot stands on a diagonal pair of feet while the other pair swings. On a
diagonal pair the body is an inverted pendulum pivoting about the line
between those two feet: nothing holds it up sideways. For a centre of mass
h ≈ 80 mm above the ground the fall grows as e^(t/τ) with

    τ = sqrt(h / g) = sqrt(0.08 / 9.81) ≈ 90 ms.

Every 90 ms on two feet multiplies the tilt by 2.7. The diagonal-only time
per step is (1 − duty) × period:

| trot setting                | two feet only | tilt growth | result (observed)           |
|-----------------------------|---------------|-------------|-----------------------------|
| legacy, ≈250 ms, duty 0.70  | ≈75 ms        | × 2.3       | shuffles, stays up          |
| 800 ms, duty 0.55 (P2 test) | 360 ms        | × 55        | fell in 3 s                 |
| 500 ms, duty 0.55 (evening) | 225 ms        | × 12        | wobbled, fell once          |
| 1000 ms, duty 0.70 (now)    | 300 ms        | × 28        | wobbles, tips over          |

A 1° lean at lift-off becomes 28° by touchdown. The next pair catches it,
over-corrects, and the rock grows: that is the wobble. The balance loop,
at ≈250 ms from seeing to acting, is three times slower than the fall; and
on a diagonal pair, changing the lengths of the two stance legs does not
produce a torque about the line they stand on. Through the gains it does
not matter: no gain on this loop stabilises a 300 ms diagonal stance. The
balance can only level the body during the four-foot phases, and with its
delay it is often pushing the wrong way by the time the legs move, which is
the "balance may feed the rocking" of the P2 results.

**So slowing the trot down made it less stable, not more.** Period is the
wrong knob. The thing that must stay short is the time on two feet.

## 3. What "speed" should change

Keep the swing short and fixed, and get speed from the stride and the
stance time:

    swing time   T_sw  fixed, 150–200 ms (short enough for τ = 90 ms, long
                       enough for the 10°/tick servo slew: a 25 mm stride
                       in 150 ms is about 6°/tick at the shoulder)
    stance time  T_st  = stride / speed
    period       = T_sw + T_st,   duty = T_st / period

At walking pace (say 50 mm/s, stride 25 mm) that is a 500 ms stance, period
650 ms, duty 0.77. At a crawl (10 mm/s) a 2.5 s stance, duty 0.94: a slow
gait with quick steps and long four-foot phases, which is what the stock
firmware's shuffle looks like. Speed then modulates continuously, and the
two-foot time never grows. The current remote maps the key to a period;
that mapping is what the mind should change (the body already accepts any
period/duty per goal, with phase continuity).

Walk and crawl (one leg at a time, three feet down) have no diagonal phase
and can be as slow as you like, if the centre of mass is inside the
triangle of the three stance feet. On a cat 65 mm wide that triangle's edge
runs right under the body's centre line, so an unmoved body sits on the
edge: marginal. That is where sway comes in (section 4).

## 4. The model that should exist

One shared state, written by the gait and read by the balance:

- **Support state**: which feet are on the ground this tick and where they
  are (the gait knows: stance/swing per leg, foot x and z). From it, the
  support polygon (four feet, a triangle, or a diagonal line).
- **Expected attitude**: what the body will do because of the gait itself
  (the planned sway and the bob), so the balance corrects deviations from
  the plan, not the plan.

And two couplings instead of one:

**Gait → balance.** The balance becomes stance-aware. It corrects only
through feet that are down. Its reference is the planned attitude, not 0.
Its "slope" estimate is frozen while on two feet and updated on four. Its
delay chain (dead band, low-pass, slew) is sized for levelling, which is
fine; it is simply not asked to catch falls.

**Balance → gait.** Three things the gait does for balance:

1. **Sway (feedforward).** Before a foot lifts, roll the body toward the
   feet that stay down, and pitch toward the end that keeps both feet. On a
   cat whose legs move only fore-aft (two servos per leg, no sideways foot
   motion) rolling the body is the only way to move the centre of mass
   sideways: 10° of roll moves it about 80 mm × sin 10° ≈ 14 mm, from the
   triangle's edge to well inside it. The gait already has the pose terms to
   do this (the same leg-length channel the balance uses); what is missing
   is a roll/pitch pattern locked to the leg phases. This is what makes a
   slow walk statically stable, and what lets "balance on" and "walking" be
   one thing.
2. **Early touchdown (feedback).** If the body starts tipping toward the
   swinging side faster than a threshold, end the swing now: put the foot
   down where it is. A foot on the ground is the only thing that stops a
   sideways fall on this cat; nothing else can. This is a reflex at tick
   rate (20 ms), inside the fall's 90 ms, and it is what the fast legacy
   trot gets for free from its 75 ms swings.
3. **Forward placement (capture point).** Fore-aft falls can be caught by
   landing the swing foot further ahead or behind, by about
   τ × forward velocity of the tilt. The legs can do this (it is the one
   axis they move in). Lower priority: pitch falls are rarer here than roll
   falls because the body is long and narrow.

**Terrain** (the goal: balance on all the time, uneven ground) falls out of
the same state. A swing foot that meets the ground early, or late, changes
the measured attitude at touchdown; the stance-aware balance then adjusts
that leg's length in the next four-foot phase, which is the slope
correction we already have, applied per step. Without foot contact sensing
(Kilo has none) the touchdown height is a guess; the IMU jolt at contact
and the attitude change after it are the available signals, and the early
touchdown reflex above doubles as "stop pushing when the foot has found
ground" if it also watches pitch.

## 5. What this means in practice, in order

*Since 2026-10-14 (protocol 2.0) the steps are planned in the mind and the
firmware's gait generator is gone (sections 9 and 10). Items 2 to 6 below
were built into that generator and left with it; what became of each in
the mind: the speed mapping (2) is `kilo.planner.patterns`; the sway (3)
became the planner's lean, a move of the whole body over the three feet
that stay down, finished a servo lag before each lift; the stance-aware
balance (4) is the body's loop with the plan's prediction as its reference,
holding while any foot is up; the early touchdown (5) is the planner's
catch from the error the body reports; forward placement (6) was not
carried over (the plant showed no benefit). The mind's tests of all this
are tests/test_planner.py and tests/test_walk_sim.py (section 10).*

1. **Parameters only, next drive** (no code): a trot with a fixed short
   swing. Period 600 ms, duty 192 (0.75): swing 150 ms, four-foot phases of
   150 ms, stride 20–25 mm. Expect much less wobble than 1000/0.70. This is
   a test of section 2, not a fix. Measure: roll amplitude per cycle from
   telemetry (`kilo monitor`), held in the hand and on the floor.
2. **Speed mapping in the mind** (small): the remote's speed keys and
   `kilo walk` set stride and stance time with a fixed swing, instead of a
   period. Continuous speed, two-foot time constant.
   **Done (2026-10-13)**: `kilo.body.client.gait_timing(pattern, speed)`,
   `kilo walk --speed MM_S`, and the remote's slower / faster keys (C5 / C1
   then, 0.5x to 2x of the default speed; today B5 / B7 and the levels in
   `kernel/README.md` "The remote's keys"). Each pattern keeps its default's swing time
   (trot 150 ms; walk 500 and crawl 297 ms, which their higher steps need
   under the slew limit), stance = stride / speed, period = swing + stance.
   Below the longest stance (duty 230/256 or period 2000 ms; the trot's is
   1327 ms) the stride shrinks to as little as 8 mm; above the default
   stride at the shortest stance (duty 0.65 trot, 0.75 walk/crawl) the speed
   is capped. Trot 6..90 mm/s, default 56 (600 / 192 / 25 mm). The trot's
   0.65 keeps three ticks on four feet, which the stance-aware balance needs
   to run at all (review 2026-10-13).
3. **Sway in the gait** (firmware, moderate): planned roll/pitch locked to
   the leg phases, amplitude from the geometry (about 8–12° roll for the
   walk, less for the trot), ramped with the stride. Makes slow walk and
   crawl statically stable with balance on. *Done 2026-10-13* (§3d "Sway",
   not yet on the floor): SET_GAIT flag `SWAY`, on by default for walk and
   crawl from the mind; 8° roll and 4° pitch away from the lifting leg at
   its mid-swing (WALK peaks at 12° between its two same-side swings), 0
   for the trot by construction. The gait also publishes the support state
   (`Gait::down`, feet on the ground) and the planned attitude
   (`plan_pitch`, `plan_roll`) for item 4.
4. **Stance-aware balance** (firmware, moderate): reference = planned
   attitude; correct through stance feet only; hold the slope estimate on
   two feet. *Done 2026-10-13* (§3f "Stance-aware under the gait", not yet
   on the floor): in a host plant that falls on a diagonal, the walk with
   sway at Kp ≈ 1 now follows its plan within 1° with corrections ≤ 1.8°
   (they were 10.8°, fighting the sway), and on a trot the corrections hold
   on two feet and 2 ticks after (measured: the lean per step stops
   improving past 2) while a 10° slope is still levelled to 2.65° at every
   lift-off.
5. **Early touchdown reflex** (firmware, small once 4 exists): tipping
   toward the swing side ends the swing. The piece that lets the trot
   survive a misstep or a bump. *Done 2026-10-13* (§3d "Early touchdown",
   SET_GAIT flag `CATCH`, on by default, `kilo walk --no-catch`): at 90°/s
   toward a swinging leg; in the plant normal walking peaks at 40°/s (walk)
   and 65°/s (trot on a 5° slope) and never triggers. Since the same day it
   waits for a second tick over the threshold and lowers the caught foot
   over a few ticks with its x held; a 60°/s shove on the trot then catches
   the leg on the falling side late in its swing, and the lean is 12.2° vs
   15.5° in the plant that counts a foot down on its command, unchanged
   (19.6°) when the foot must first reach the ground through the servo lag
   (the earlier 7.3° assumed a caught foot carried the body at once).
6. **Forward placement and terrain** later, on the same state.
   *Forward placement done 2026-10-13* (§3d "Forward placement", SET_GAIT
   flag `PLACE`, off by default until a floor run compares `kilo walk --place` with the default): at a lift-off the
   leg's touchdown moves 7 mm per rad/s of pitch rate (τ·h), forward on a
   nose-down rate, clamped to 3 mm (the trot's 150 ms swing has no more
   slew to give). In a capture plant with a rigid stance it neither helps
   nor hurts the pitch after a fore-aft shove (three or four feet stop the
   shove before any foot lifts); normal walking shifts the feet by at most
   1.25 mm. Terrain: not started.
   Also from the plant (**fixed** 2026-10-13, the "sway finding" of §3f):
   the walk's sway crossed zero at the lift-offs where it changes sides, so
   with the servo lag the body leaned up to 3.8° toward the lifting leg; the
   sway now runs 225 ms ahead (`[gait] sway_lead_ms`) and the body leans at
   least 4.0° (walk) and 7.5° (crawl) away from every leg as it lifts.

Each step is testable in the hand first (legs in the air: cadence, servo
slew, sway pattern) and then on the floor with the roll trace as the
number that must go down.

## 6. What stays as it is

The leveller itself (controller, gains, sign conventions, the geometric
pose terms) is correct and measured; it is the four-foot and standing part
of the model, and in a walk it trims what the plan did not predict. The
IK and the leg-length pose terms stay in the body. The gait's phase
machinery and foot paths moved to the mind (kilo.planner.plan) as slots of
a shift and a swing with the same cosine foot paths. The legacy firmware
never had any of this: it stayed up by being fast. The mind's test of the
whole loop is the virtual body's physics (tests/test_walk_sim.py): the
planned walk follows its plan within 2.5°, the same steps without the lean
tip over the edge every swing.

## 7. Measured on the floor, 2026-10-13 16:50 PDT (step 1 of section 5)

Remote drive, balance on, firmware 74347362 (no sway yet), the mind at
df578c4 (trot period 600, duty 192, stride 25, step 8 = 150 ms on two feet).
Roll from `kilo monitor --json` at 25 Hz (`~/kilo-logs/monitor-20261013-164821.jsonl`):

| what                          | roll (deg)       | pitch (deg)  | result                                   |
|-------------------------------|------------------|--------------|------------------------------------------|
| standing before               | 0.6 .. 1.0       | 2.5 .. 2.7   |                                          |
| trot forward, 5 s             | -1.5 .. 3.4 (sd 1.2) | 0.4 .. 2.7 | "much less wobble, stayed on his feet"   |
| trot backward, 6 s            | -3.4 .. 3.6 (sd 1.6) | 0.2 .. 4.5 | walked                                   |
| crawl, marching in place (x2) | +9.8 then -124   |              | FELL to the left within 2 s, both times  |

The trot at 150 ms on two feet holds within ±3.5° of roll where the 300 ms
trot reached -16.5° and fell (P2 results, 800 ms / 0.55). Section 2's
arithmetic holds on the robot.

The crawl fell as section 3 predicts for a three-foot gait with no sway:
the centre of mass sits on the edge of the support triangle, and a 300 ms
swing (period 2000, duty 0.85) with the body low and the step 18 mm high
tips it. That is what the sway (section 4, item 1; merged 405d139, not yet
flashed) is for. Until it is flashed, crawl and walk are expected to tip;
the trot is the gait to drive with.

## 8. Measured on the floor, 2026-10-14 (the sway, flashed as 56768228)

The full table is in git history (the P3 hardware test results). The short version: the walk
pattern fell within 2-3 s with the balance on, sway on or off, every time
(four runs), always with the same growing 3 Hz side-to-side swing; with the
balance **off** it rocked ±15° and stayed up for the whole 6 s. The trot
held in every run. So the balance loop is unstable on three feet (the body
tips about the far diagonal in under 0.1 s, the loop answers 0.25 s later,
after the body has turned round), and section 4's item 1 as built, a roll
reference for that loop, cannot work: it asks the unstable loop for more.

## 9. Direction agreed 2026-10-14: the mind plans, the body plays and corrects the residual

Discussed with the owner on the evidence above. Four parts:

1. **A model of the body in the mind.** Masses and where they are (body,
   battery, leg segments, later the Pi): the centre of mass for any leg
   configuration. Servo speed under load and lag (assumed 150 ms, never
   measured). From these, how fast a tip grows (today's traces: 30° in
   0.2 s) and the lead the servos need. To measure: weight per foot on a
   kitchen scale, with and without the battery; a servo step test with the
   IMU recording.
2. **The mind plans every step through the whole body.** Not "lift a leg
   and hope": the plan is a path for the centre of mass that stays inside
   the support that remains, with the body already moving before the lift
   (the way a person walks: the fall is planned and the next foot is on its
   way). The mind streams foot positions and the predicted attitude for
   each 20 ms tick, about five ticks (100 ms) ahead. It replans from the
   body's reported actual position, never from what it last asked for.
3. **The body keeps a self-contained correction loop.** Its reference is
   the predicted attitude for this tick, so it sees only model error. It
   always moves from where it is toward the next point at a limited rate
   (no snap). It keeps its own limits that no plan can override: servo
   slew, fall reflex, the link watchdog (a gap of ~100 ms slows to a stand
   on the current feet; 500 ms stops the gait as now).
4. **Error telemetry every tick**: predicted attitude, measured attitude,
   the correction applied. A steady offset = mass or IMU placement to
   learn once; a lag between predicted and measured = servo lag, which
   drifts with battery voltage (track it against batt_mv and adjust the
   lead); a spike = a bump, a slope, a slipped foot: the body has handled
   the first 0.1 s, the mind decides whether to carry on, slow down, widen
   or stop.

Consequence: the gait generator leaves the firmware (which also frees the
flash and RAM the plan buffer needs; the firmware has 4 bytes of globals
free today). The firmware becomes a pose player with reflexes and the
residual loop. Can the Pi keep up: a 50 Hz Python loop on the Pi 2 with
the daemon running fired 1500 ticks with the latest 0.44 ms late (20:49);
a 10-minute run under SD-write and Wi-Fi load had its worst tick 9.6 ms
late, none later than 20 ms (2026-10-14). The per-tick work (4 legs of IK plus the
mass model) is well under 1 ms; a frame of foot positions plus predicted
attitude is ~35 bytes, ~1.5 ms on the wire. The 100 ms lookahead in the
body covers garbage-collector pauses and SD stalls; if Python itself
becomes the limit the planner can be rewritten in Rust (owner).

Not started: the owner asked to discuss before any balance work, and did.

**Body side, 2026-10-14 (protocol 2.0, branch fw/stream).** The gait
generator left the firmware; the body plays the mind's `FEET` stream
(docs/architecture.md §3d) and its balance takes the predicted attitude as
the reference and corrects through the feet on the ground (§3f). The host
plant now tips: a point mass on the four legs, standing on the feet whose
triangle holds it and turning about the nearest edge as an inverted
pendulum when they do not (2 to 30° in 180 ms, the floor's ~0.2 s). In it a
walk that rolls the body 10° away from each lifting side stays up with
corrections of 1.4°; the same steps without the roll sink 8° toward every
lifting foot. One finding changed the body: a three-foot stance shoved
onto its lifted foot leaned 19.2° with the loop updating on three feet and
12.9° with it off, because the corrections act through the two feet the
body pivots on. The body now holds its corrections whenever a foot is up;
the loop trims on four feet only, and the plan's lean has to hold the mass
on three. The mass model, the servo step test and the planner are still
the mind's to do.
Next concrete steps, in order: weigh Kilo per foot; servo step test; put
both into the host plant (which today treats three feet as safe, which is
why the sway passed there); then the protocol change (streamed poses,
error telemetry) and the planner.

## 10. The planner, as built (the mind, 2026-10-14)

Code: `mind/kilo/planner/` (model.py, patterns.py, plan.py, errors.py,
walker.py); the virtual body it is tested on: `mind/kilo/vbody/pose.py`
and `physics.py`; the C++ port that walks Kilo: `kernel/mind/planner/`,
driven by the remote (`kernel/README.md` "The remote's keys").

**What it computes, every 20 ms tick.** Where each foot is (fore-aft x and
depth z under its shoulder), which feet are on the ground, and the
attitude the body will have. The pattern's legs take turns in slots: a
*shift* with all four feet down, then a *swing*. Feet on the ground slide
back at the stride speed; a swinging foot lifts on a cosine arc to half a
stride ahead of its shoulder. Speed changes move the stride (0.5 mm a
tick) and the ground time (2 % a tick) gradually; a pattern change takes
every leg home first (strides to 0, a step each, as a stop), then starts
the new pattern from its first lift. For the walk and the crawl, before every lift
the planner solves for the smallest move of the body (a fore-aft shift of
every foot, a roll and a little pitch by making legs longer or shorter)
that puts the centre of mass at least 14 mm inside the triangle of the
three feet that stay down, at lift-off and at touchdown, and moves the body
there during the shift: done a servo lag before the lift (since 2026-11-15:
the lift starts 60 ms before it is done, §11), held until the foot is down,
dropping a side no faster than gravity can follow. That solve
is spread over the swing before the slot, a few pieces a tick (on this
desktop Planner.next() costs at most ~0.3 ms a tick, where one tick at each
walk slot's start cost 2.7 ms, 43 ms on the Pi 2); after a change
mid-swing it is redone at the slot's start while the plan waits. The trot
stands on diagonal pairs for 150 ms and does not lean. The predicted
attitude for a tick is the plane through the support feet the plan
commanded a servo lag earlier; it goes to the body as the balance
reference (kept inside POSE's ±30°). From the body's reports: no lift
while the body is more than 5° off the plan (the plan waits with every foot
where it is, up to 0.5 s); a swinging leg lands at once
where it is when the body tips toward it by 7°. A stop takes every leg home
in one more step, levels the body and hands over to the STANCE posture.

**The parameters, and which are estimates.** Measured: leg 45 + 50 mm,
foot disc radius 6 mm, shoulders 123 mm apart, track 65 mm. Estimates
(BodyModel, one place): body 700 g with its centre 5 mm ahead of the
middle and 5 mm above the shoulder axles, battery 150 g 15 mm below,
upper leg 20 g (its centre at 0.8 of the link: the knee servo), lower leg
8 g, the Pi not carried; 962 g in all; servo lag 150 ms. Chosen: margin
14 mm (10 until the masses are measured would have left the plan with a
plausible model error, below), shift at most 18 mm, roll 14°, pitch 6°, lift gate 5°, catch 7°,
patterns and swing times as in mind/README.md. Replace the masses with the
per-foot scale readings and the lag with the servo step test.

*(Note, 2026-11-21: the estimates in this paragraph are those of
2026-10-14. The model's numbers today are in `protocol/spec.toml` `[model]`
(358 g, servo 50 + 70 ms); `kilo model show` prints them with where each
came from. docs/architecture.md "One model".)*

**The stream's timing.** The walker (in the C++ mind `Walker::poll()` on a
20 ms deadline grid, `kernel/mind/planner/walker.h`; in the Python reference
a thread) wakes every 20 ms. The body's clock is estimated from the
TELEMETRY arrival times (50 Hz while walking): body time = local time + the
largest (tick x 20 ms - arrival) of the last 2 s, i.e. the least delayed
frame; the window restarts when five frames in a row are more than a tick
below that (the body's tick fell back after a stall over 40 ms). Each wake sends every planned tick from the last one sent up to the
body's tick + 3 (60 ms ahead; `link.pose_lookahead_ticks`), so a late wake
(a garbage-collector pause, an SD stall) catches up in one go; a tick
already played is planned but not sent. The body queues 5 keys and holds
the last pose on an underrun, then settles (lifted feet onto the plane of
the three support feet), and IDLE STANCE crossfades the legs home. The thread never writes to disk (its records go to the frame
log's queue), freezes the existing objects for the garbage collector and
raises its young-generation threshold while it runs, and sends nothing
while the mind's main loop looks dead. POSE goes out at once on the
caller's thread (SerialLink.send_stream): no ack, refresh or retry, outside
the goals' epoch machinery; no SET_POSTURE goal is latched while it
streams (a refresh would end the stream on the body).

**What the virtual body showed.** In its physics (a rigid body on point
feet, servo lag, tipping over an edge as an inverted pendulum) the planned
walk and crawl follow their plan within 2.5° with the body leaning 6-9°
on purpose; the same steps without the lean put the mass up to 4 mm past
the edge and the body tips 9-11° onto the swinging foot every swing (the
rigid catch stops it short of a fall; on the floor the balance loop of the
old firmware took it over); the trot stays within 2°; speed, direction and
pattern changes mid-walk stay within 4°; a centre of mass 10 mm ahead and
5 mm left of the model's with 50 g more battery stays up (with a 10 mm
margin the walk leaves its plan by up to ~12° in some directions and the
catch holds it; the 14 mm margin now the default keeps every direction within 3°); a 60 ms stall of the producer is
caught up with no underrun; a slower servo (200 ms) and a tilted IMU show
in the error estimates (lag +40..60 ms, the offset). The real body is the
next test.

## 11. Faster gaits (2026-11-15)

*Since 2026-11-16 the walk is a different gait, the walk and the trot have
a fixed cadence and the planner's servo model is a dead time and a lag
(§12). What follows is the state of 2026-11-15.*

The owner, after the first planned walks on the floor: "Walk and crawl are
too slow. Placing the feet super delicately." The gaits were retuned in the
virtual body (tests/walksim.py) and the defaults raised about 2.5 times:

| pattern | before: stride, swing, cycle, default (top) | now: stride, swing, cycle, default (top) |
|---|---|---|
| trot | 25 mm, 150 ms, 600 ms, 55.6 (92.6) mm/s | 35 mm, 150 ms, 393 ms, 144 (152) mm/s |
| walk | 30 mm, 500 ms, 3200 ms, 11.1 (12.0) mm/s | 40 mm, 300 ms, 2550 ms, 17.8 (21.5) mm/s |
| crawl | 25 mm, 297 ms, 2800 ms, 10.0 (13.2) mm/s | 50 mm, 300 ms, 2550 ms, 22.2 (26.9) mm/s |

The remote's levels are now 0.4, 0.7, 1, 1.1, 1.2 × the default, so level 1
is about the old default.

**What limits each gait.**

- *The servos.* The body slews a joint at most 10° per 20 ms tick (500°/s,
  `SLEW_MAX_A16`, about the servos' unloaded speed, an estimate). The
  fastest joint of a swing is set by the foot's travel over the swing
  time; the old trot asked up to 355°/s and kept up on the floor
  (2026-11-14, 45 s). Every new swing stays under about 425°/s (the swinging leg carries
  no load); the feet on the ground ask at most 150°/s (trot) and 35°/s
  (walk, crawl).
- *The trot* is limited by the servos alone: a longer stride or a shorter
  swing passes 425°/s, and a longer swing leaves the body on two feet
  longer, where it tips. Its top uses two ticks on four feet (was three).
- *The walk and the crawl* move the body over the three feet that stay
  down before every lift. Twice a cycle that move rolls the body from one
  side to the other (about 17°), and a side drops no faster than gravity
  lets it, so the move takes about 300 ms; four moves and four swings make
  a cycle of at least 2.2 s. The speed is then the stride over that time,
  and the stride is bounded by the legs' reach (the walk's body is 10/256
  lower than before so that its lean does not reach past the IK) and by the
  servos (the longer the stride, the faster the swing). The lift now starts
  60 ms before the move ends, in its slow tail (under 1° of roll left; the
  plan's margin counts it and stays at least 11.8 mm of the 14 asked); the
  lean and the lift go through the same servo lag, so the old wait of a
  servo lag after the move bought nothing the simulation could see.

**What the virtual body shows** (every level, forward, back and both
turns, servo lag 100 / 150 / 200 ms with the model at 150, the centre of
mass 10 mm ahead or behind and 5 mm left or right with 50 g more battery,
the IMU 1.5° and 2° off, a 60 ms stall of the stream): no fall, no
underrun, no late FEET. The walk and the crawl stay within 3.5° of the
plan with the exact model and within 7.2° with the model errors (their
lean is 12-14° on purpose), with no catch and no gate hold. The trot at
its default and top stays within 5.1°. At 75 to 140 mm/s (four-foot
phases of 4 to 8 ticks) the trot rocks with the body's balance loop, worst
walking backward (up to 10° off the plan, gate holds); with the balance off
the same steps stay within 3°. The old default trot (56 mm/s) sat at the
edge of that band too. The remote's level 2 (101 mm/s) is in it.

**What it cannot show.** It is a rigid body on point feet: no foot slip,
no servo torque sag with a low battery, no backlash, no servo that slows
under load, and on three or four feet the body follows the legs exactly
(a gravity-paced move is not checked against inertia). The servos' speed
under load and their lag were never measured; a slower servo would show as
error at the lift (the gate holds) and as catches.

## 12. Walking faster, from the first recordings (2026-11-16)

*The walk of this section (diagonal couplets) was replaced on 2026-11-22
by the lateral-sequence walk of §16; the crawl and the trot parts stand.*

The owner, after run 4 (docs/fast-boot-first-boot-results.md): "The trot was
better. Could try faster. Cats can definitely walk faster than that." The
walk and the crawl of §11 lean the whole body over three feet before every
lift, about 17° from side to side, which caps them at 21 to 27 mm/s and
looks careful rather than like walking.

What changed, in short:

| gait | before (2026-11-15) | now |
|---|---|---|
| crawl | one leg at a time with the lean, 2..26.9 mm/s, default 22.2 | the same gait, the careful one; only the prediction changed |
| walk | the crawl's sequence with the lean, 2..21.5 mm/s, default 17.8 | a new gait: diagonal pairs, the hind leg 60 ms ahead of its fore leg, no lean, 26..97 mm/s, default 80 |
| trot | diagonal pairs, 6..152 mm/s, default 144, rocks at 75..140 | the same pairs at a fixed cadence (one tick on four feet), 42..184 mm/s, default 144, no rocking band |

The remote's levels (× the gait's default) are now 0.4, 0.7, 1, 1.15, 1.25
(were 0.4, 0.7, 1, 1.1, 1.2). In mm/s:

| level | 1 | 2 | 3 | 4 | 5 |
|---|---|---|---|---|---|
| crawl, before | 8.9 | 15.6 | 22.2 | 24.4 | 26.7 |
| crawl, now | 8.9 | 15.6 | 22.2 | 25.6 | 26.9 (its top) |
| walk, before | 7.1 | 12.4 | 17.8 | 19.6 | 21.3 |
| walk, now | 32 | 56 | 80 | 92 | 97 (its top) |
| trot, before | 57.6 | 100.8 | 144 | 152 (capped) | 152 (capped) |
| trot, now | 57.6 | 100.8 | 144 | 165.6 | 180 |

So the ladder goes up from slow: crawl 9 to 27, walk 32 to 97, trot 58 to
180 mm/s. A change between the walk and the trot now takes under a second
(before, every leg stepped home first: up to 5.5 s out of the walk; the
owner waited about 7 s for the trot in walk 1 of run 4).

### 12.1 How cats and small robots walk (the research)

**[E]** marks what is established (peer-reviewed or a textbook), **[L]**
hobby lore or a single source I could not check.

- **The cat's walk** [E]: about 0.72 m/s; a cycle of 0.71 s (1.4 Hz);
  swing 0.25 to 0.29 s; duty factor (the fraction of the cycle a foot is
  down) 0.60 to 0.64. Klishko et al. 2014, J Neurophysiol 112:1376,
  https://pmc.ncbi.nlm.nih.gov/articles/PMC4137248/ . Cats walk in the
  lateral sequence (a hind foot, then the fore foot on the same side), the
  footfalls often about evenly spaced, and change to a trot near 1 m/s,
  Froude number 0.5 (Fr = v² / g L, L the leg length): Bishop, Pai &
  Schmitt 2008, PLoS ONE 3:e3808. As speed rises the stance shortens and
  the swing stays about the same (Goslow, Reinking & Stuart 1973, J Morphol
  141:1, as cited by others; not read in the original).
- **Dynamic similarity** [E]: animals of different sizes at the same Froude
  number use similar duty factors and relative strides (Alexander & Jayes
  1983, J Zool 201:135; full text not read). For Kilo, L ≈ 0.08 m, the
  cat's walk (Fr ≈ 0.26) would be 0.45 m/s with a 0.44 s cycle and a 0.18 s
  swing. Kilo's servos cannot do that (below); the point is that a cat-like
  walk is quick and short-cycled, not a slow lean-first crawl.
- **Static stability** [E]: only the crawl in the lateral sequence with a
  duty factor of at least 0.75 keeps the centre of mass inside the support
  at every instant (McGhee & Frank 1968, Math Biosci; the stability margin
  is the distance from the centre of mass to the support polygon's edge).
  Any walk with a duty factor under 0.75, the cat's 0.6 included, balances
  dynamically. Hildebrand (1965, Science 150:701; 1980, Am Zool 20:255)
  puts all symmetrical gaits on one map, by how far the fore foot lags the
  hind foot of the same side: 0 % a pace, 25 % evenly spaced, 25 to 50 % a
  walk with diagonal couplets (a "trot-walk"), 50 % the trot, over 50 % a
  diagonal sequence (as primates walk).
- **Dynamic criteria** [E]: the zero-moment point (Vukobratović & Borovac
  2004, Int J Humanoid Robotics 1:157; cited from memory, not fetched) and
  the capture point, x + ẋ √(h/g) (Pratt et al. 2006, Humanoids). For h =
  80 mm, √(h/g) = 90 ms: a body moving sideways at 0.1 m/s needs its
  support 9 mm further out. Hirose's group keeps the zero-moment point on
  the diagonal line in a trot by swaying the body, and blends a crawl into
  a trot with four-foot phases as speed rises (Kurazume, Yoneda & Hirose,
  ICRA 2001, https://robotics.ait.kyushu-u.ac.jp/kurazume/en/papers/ICRA01.pdf).
  LittleDog's slow crawl plans the zero-moment point first and the centre
  of mass from it (Byl et al. 2009). Kilo can sway sideways only by rolling
  (its legs move only fore and aft), which is what the old lean did, slowly.
- **Petoi's own gaits** [my reading of the source, a rough method]:
  OpenCat's `src/InstinctBittle.h` (https://github.com/PetoiCamp/OpenCat):
  Bittle's `wkF` (walk) is 39 frames, duty about 0.62 to 0.67, lateral
  sequence, the fore foot lagging its hind foot by about 0.43 of the cycle:
  a walk with diagonal couplets, close to a trot. `trF` is a walking trot
  of duty about 0.6. Nybble's `wkF` swings the diagonal pairs almost
  together. Petoi's walk is not statically stable either.
- **Speeds** [L]: Petoi's FAQ gives "2 body lengths per second, or 40 mm/s"
  as a safe speed (the two figures disagree), and 3 to 4 body lengths per
  second in an unreleased mode. I found no independent measured speed for
  Nybble or Bittle. Stanford Pupper's trot settings: 0.15 s swings, 0.1 s
  four-foot overlaps, duty 0.7 (settings, not measurements).
- **Servos** [vendor sheets]: an MG90S is rated 0.1 s per 60° (600°/s) at
  4.8 V with no load; under load the speed falls roughly in proportion to
  the torque. Petoi quotes about 860°/s for its own servos [L]. Kilo's body
  slews a joint at most 500°/s (10° a tick); the floor runs asked up to
  414°/s.

### 12.2 The virtual body against the recordings

**How.** Each recording holds every FEET sent and every TELEMETRY. The
recorded FEET were fed tick by tick through the virtual body (its FEET
player and physics) two ways: with the body's own recorded corrections in
place of the virtual balance loop (this tests the physics alone), and with
the virtual balance loop running (physics and loop together). The
measured attitude was compared with the virtual one, the constant pitch
offset removed. The tool: `mind/tests/walkreplay.py`.

Roll rms, measured minus virtual (degrees):

| servo model in the virtual body | walk 3 (walk, crawl), recorded corrections | walk 3, virtual loop | walk 1 (crawl, walk, trot), virtual loop | walk 2 (trot turning), virtual loop |
|---|---|---|---|---|
| none: the plan's own prediction | 2.92 | 2.92 | 2.58 | 2.09 |
| before: a pure 150 ms delay | 1.73 | 2.39 | 2.18 | 1.67 |
| the best pure delay, 140 ms | 1.55 | 2.26 | 2.10 | 1.57 |
| **now: a 50 ms dead time, then a 70 ms first-order lag** | **1.22** | **1.34** | **1.52** | 1.98 |

A grid of dead times from 40 to 140 ms and time constants from 0 to 100 ms
put the best fit at 40 to 60 ms and 60 to 80 ms; the mean delay is then
about 120 ms (the cross-correlation's 140 ms is its peak, not where the
motion starts). Pitch rms is 0.4 to 0.9° in every case. The body model
(`servo_lag_ms` 50, `servo_tau_ms` 70), the virtual body's physics and the
prediction sent with each pose all use it now.

**The extra roll toward a lifted hind leg** (2.4 to 2.9° in the
recordings) turned out to be the body's own balance correction. In each
big lean move (from about -12° to +6° before RB, and the mirror before
LB) the measured roll started moving about 100 ms after the command,
ahead of the pure 150 ms prediction, by up to 3°. That passed the loop's
2° dead band, so the loop built a correction of 4 to 5° against the move
during the four-foot shift, then held it, as it does whenever a foot is
up, through the hind leg's swing: the body stood about 4° short of its
planned lean, toward the lifted leg. With the recorded corrections
replayed, the virtual body reproduces it (the mean residual with LB up
-0.8°, with RB up +0.8°, against +2.4° and -2.9° for the plan); with the
fitted servo model and its own loop, too (+0.6°, -0.7°). It is not servo
sag, the centre of mass or the foot contact. The fore legs show less of it
because the moves before them are smaller. The new prediction follows the
servos' fitted response, so the error during the moves should stay inside
the dead band and the correction should not build. In the virtual body
(the crawl, the fitted physics, old against new prediction): roll rms 1.35
→ 1.09° forward and 2.60 → 1.82° backward; largest error 3.8 → 3.3° and
6.1 → 4.4°. On the recorded data alone (the measured roll against the old
and the new prediction of the same plans) the gain is small, 2.56 → 2.46°
and 2.90 → 2.74°, because those recordings already contain the
corrections the old prediction caused; the floor has to show the rest.

**The pitch offset** (+1.7 to +2.0° measured, nose down) is about 2.6 to
2.9° once the body's own mean pitch correction (-1 to -1.3°) is counted.
On four feet the attitude is set by the legs alone, so a centre of mass
further forward cannot cause it. It is either the IMU mounted nose down or
the front legs standing about 3 mm shorter than commanded (calibration, or
sag under the 56 % of the weight they carry). These recordings cannot tell
the two apart (a check is in §12.6).

**The trot's rocking is not identified.** On the floor the trot rocks ±4
to 5° at the stride frequency (roll rms 1.4° forward, 2.1° turning),
tipping during each diagonal stance toward the fore leg in the air: the
direction the centre of mass predicts (7.5 mm ahead of the middle, 3.5 mm
from each diagonal). The virtual body rocks 0.6 to 1.1°: it underestimates
two-foot tipping about twice. A centre of mass 10 mm further forward
reproduces the turning recording's amplitude but makes the forward one
worse; changing its height does not help. Turning in place makes the feet
scrub sideways (the legs move only fore and aft), which the virtual body
does not model. So the evaluation below uses the wrong-centre-of-mass
cases (10 mm ahead or behind and 5 mm to a side, with 50 g more battery)
as the stand-in for a body that tips more than the model.

**Did the servos keep up in the trot at 144 to 152 mm/s?** These
recordings cannot say: no JOINTS were streamed (and the servos report no
position anyway), and the trot's planned roll is flat, so there is no lag
to measure in it. Nothing in them suggests the servos fell behind (no
catches, no holds, error rms about 2°), and nothing shows that they did
not. The planned joint speeds are known (§12.4).

The virtual body needed no new model for the two-foot phases: it already
tips as an inverted pendulum about the support line (§9, §10). What it
lacks is the real tip's size, as above.

### 12.3 The gaits tried

All in the virtual body with the fitted servos: forward, back and turning;
each model error (the servos faster, 20 + 50 ms, and slower, 100 + 100 ms;
the old pure 140 ms; the centre of mass 10 mm and 5 mm off with 50 g more
battery, four ways; the IMU 2° and 1.5° off); 10 s each; the body's
balance on at Kp 0.99. Errors are the largest |measured - predicted|.

| model | speed (mm/s) | error, nominal / worst | tilt | margin, one leg up | holds / catches | fastest joint (swing) | verdict |
|---|---|---|---|---|---|---|---|
| the old walk: lean first, one leg at a time | 17.8 to 21.5 | 2.1 / 7.2 (§11) | 12.5° on purpose | +12.7 mm | 0 / 0 | 474°/s | too slow; looks careful |
| (a) lean first with a small sway: margin 3 to 6 mm, roll 6 to 8°, 150 ms swings, 120 to 160 ms moves | 35 to 44 | 2.3 / 4.4 | 4 to 7° | +2 to +5 mm | 0 / 0 | 477 to 596°/s | rejected: past the body's 500°/s slew, still one leg at a time, under the 60 mm/s aimed for |
| (b) diagonal couplets, the fore leg leading (the cat's lateral sequence), 180 ms swings, 80 ms between the pair | 80 | 7.9 / 7.9 | 7.9° | -3.5 mm | up to 35 / 0 | 439°/s | rejected: with the fore leg up alone the mass is outside the three feet first, then on two |
| (b) the same, 140 to 160 ms swings, 40 to 60 ms between the pair | 80 | 4.1 to 4.6 / 6.6 | 4 to 6.6° | -3.5 mm | 0 to 3 / 0 | 417 to 426°/s | the fallback |
| **(b) diagonal couplets, the hind leg leading, 150 ms swings, 60 ms between the pair, 8 mm step** | 26 to 97 | 3.8 / 5.2 | 3.7° | -4.8 to -7.7 mm (dynamic) | 0 / 0 | 365°/s | **chosen** |
| the trot with the old speed mapping (the shift grows as it slows) | 100, backward | 9.4 | 9.4° | – | 15 / 1 | 498°/s | the rocking band |
| **the trot at a fixed cadence (one tick on four feet)** | 42 to 184 | 2.5 / 4.7 | 2.5° | – | 0 / 0 | 414°/s at 184 | **chosen** |

The chosen set at each gait's slowest, default and top speed ("worst" over
every direction and model error above; tilt and margins in degrees and mm;
"balance updates": whether the body's loop acts at all):

| gait | speed | stride | cycle (ms) | error, nominal | roll rms, nominal | tilt, nominal | error, worst | tilt, worst | margin, one leg up | holds / catches / falls, all cases | fastest joint, swing / on the ground (°/s) | balance updates |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| crawl | 8 | 32 | 4300 | 1.2 | 0.54 | 13.5 | 3.6 | 13.9 | +13.4 | 0 / 0 / 0 | 381 / 128 | yes |
| crawl | 22 | 50 | 2550 | 3.3 | 1.09 | 13.2 | 6.4 | 18.3 | +13.0 | 5 / 0 / 0 | 479 / 167 | yes |
| crawl | 27 | 50 | 2160 | 3.1 | 1.36 | 13.3 | 8.4 | 19.1 | +13.3 | 34 / 2 / 0 | 500 / 177 | yes |
| walk | 26 | 8 | 460 | 2.4 | 0.98 | 2.4 | 3.8 | 3.8 | -4.8 | 0 / 0 / 0 | 293 / 41 | none |
| walk | 80 | 24.8 | 460 | 3.7 | 1.67 | 3.7 | 5.2 | 4.4 | -7.2 | 0 / 0 / 0 | 362 / 92 | none |
| walk | 97 | 30 | 460 | 3.8 | 1.57 | 3.7 | 5.2 | 4.5 | -7.7 | 0 / 0 / 0 | 365 / 96 | none |
| trot | 42 | 8 | 340 | 2.5 | 0.79 | 2.5 | 4.0 | 3.9 | – | 0 / 0 / 0 | 293 / 41 | none |
| trot | 144 | 27.4 | 340 | 2.5 | 0.63 | 2.5 | 4.7 | 3.9 | – | 0 / 0 / 0 | 364 / 139 | none |
| trot | 184 | 35 | 340 | 2.5 | 0.61 | 2.5 | 4.6 | 4.0 | – | 0 / 0 / 0 | 414 / 196 | none |

The crawl's holds and catches are all in the slower-servo case walking
backward at its top. Its backward swing asks 516 to 595°/s at 22 to
27 mm/s, past the body's 500°/s slew, which then limits it; that was so
before too, and is not changed here.

### 12.4 Why these

- **The walk.** A walk faster than about 30 mm/s cannot stand on three
  feet all the time (§12.1), and the lean is what made it slow. A walk
  with diagonal couplets is the step from the trot that the evidence
  supports: the trot's two-foot phases are known to work on this body (§7,
  run 4), and the couplet shortens them (90 ms on two feet instead of 150)
  and adds 60 ms on three feet either side. Four footfalls a cycle, a duty
  factor of 0.67 (the cat's is 0.60 to 0.64), a 460 ms cycle. The hind leg
  leads because the centre of mass is 7.5 mm ahead of the middle: on three
  feet with a hind leg up it is about 3.5 mm inside their triangle, with a
  fore leg up about as far outside. Leading with the fore leg, the cat's
  way, tipped 6 to 8° with 180 ms swings and 4 to 6.6° with 140 to 160 ms;
  leading with the hind leg, 3.7° (5.2° in the worst case). The cost: it is
  a diagonal sequence, the primates' order, not the cat's. If the owner
  wants the cat's order, the fore-leading walk with 140 ms swings is the
  fallback (about 0.5° more tilt in the virtual body, 1.4° more in the
  worst case). The predicted attitude stays the plane of the support feet,
  which is flat for this gait: the real body will rock a few degrees that
  the plan does not predict, as the trot does, and the body's loop does not
  act on that (next point), so nothing is fed back.
- **A fixed cadence for the walk and the trot.** The trot's mid-speed
  rocking came from the body's balance loop: it corrects on four feet only
  and holds for two ticks after every touchdown, so with four to eight
  ticks on four feet it measured the tip of the diagonal just ended and
  applied the correction during the next one, which tips the other way.
  With one tick on four feet (plus the swing's last tick, whose foot is
  already down) it never runs. The speed then comes from the stride alone,
  8 to 35 mm: the trot at 100 mm/s backward stays within 2.8° (was 9.4°,
  with gate holds), the same as with the balance off. This is the mind's
  side of the fix; the body is unchanged. The price: while walking or
  trotting, the body no longer levels a slope (§12.5).
- **The crawl** stays the careful gait, statically stable, for slow work.
  Making it dynamic too would leave no gait that keeps the mass inside the
  support at every instant.
- **The trot, faster.** At its top, 184 mm/s, the swing asks 414°/s, the
  same as the floor runs of 2026-11-15 at 144 to 152 (which kept up),
  because the stride is the same 35 mm in the same 150 ms. New: the cycle
  (340 ms, was 380 to 393 ms), so the feet on the ground slide faster
  (196°/s at the joint). A longer stride or a shorter swing would pass
  425°/s; a longer swing tips further on two feet. A running trot (a flight
  phase) is out of reach: the feet would have to push the body up, and at
  414°/s the servos are already near their budget. The remote's top level
  is 180.

**Joint speeds asked** (the fastest joint in the FEET stream): trot 293°/s
at 42 mm/s, 321 at 100, 364 at 144, 414 at 184; walk 293 at 26, 317 at 60,
362 at 80, 365 at 97; the legs on the ground at most 196 (trot) and 96
(walk). All under the body's 500°/s slew.

**Gait changes.** Between the walk and the trot the new gait takes over at
the next slot start once the strides fit it (they shorten at most 0.5 mm a
tick), every foot is within half its stride (+4 mm) of its shoulder, and
the body is at its height; it starts with the pair whose feet are furthest
behind. In the virtual body: 0.6 s and 0.8 s at most. Into or out of the
crawl, every leg still steps home first: the crawl's cycle is 6 to 12
times longer, and switching while the feet were spread drove them out of
the legs' reach in a test. `stop_timeout` (two cycles + 3.5 s: 4.2 s for
the trot, 4.4 s for the walk, 8.6 s for the crawl) covers every stop at
each gait's top speed with at least a second to spare (a test checks it),
so it is unchanged.

### 12.5 What the body's firmware does that matters here (unchanged)

- It holds its corrections while any foot is up and for two ticks after.
  The walk and the trot now never have three ticks on four feet, so the
  balance loop does not act during them at all: on a slope they walk
  tilted (the error tracker learns the offset, and the gate and the catch
  allow for it). The crawl still levels. Slope levelling in a fast gait
  would need the firmware to update on two diagonal feet; not done, and
  not needed on the flat floor.
- The 10° per tick slew is not reached by the walk or the trot (at most
  8.3° a tick). The crawl's backward swing reaches it (above).
- Nothing else in the firmware blocked anything.

### 12.6 On the floor: risks, a first run, the next recordings

**Risks, most likely first.**

1. *The walk tips more than the virtual body says.* With a fore leg up on
   three feet the mass is 5 to 8 mm outside them (on purpose: it is a
   dynamic gait), and the real body tipped about twice as far as the
   virtual one in the trot. If so: gate holds (the walk pauses), then
   catches (a foot lands early). Watch the walk's error by phase.
2. *The trot above 152 mm/s* has never run. The swing's joint speed is the
   same as at 152, the feet on the ground are faster: foot slip is likely,
   and nothing measures it.
3. *No levelling in the walk and the trot* (§12.5).
4. *The direct walk-trot change* has only run in the virtual body.
5. *The new prediction* changes the crawl's reference; if the servos are
   slower with a low battery, the crawl's error grows (the slower-servo
   case is in the table).
6. *Looks.* The walk leads with the hind leg; the owner may prefer the
   cat's order (the fallback above).

**A first floor run**, Kilo on the floor only, battery charged, after
`kilo update --host`:

1. Crawl, level 3 (B4), about 10 s, then B6. In the recording, the roll
   error with a hind leg up should be well under run 4's 2.4 to 2.9°, and
   the largest correction under 3°.
2. Walk (C4) at level 1, about 10 s, B6. Then level 3, then level 5. Stop
   (B6) at any tip that looks like more than 15° or a stagger, and note
   which level.
3. Trot (A4) at level 3, then B7 once (165.6 mm/s), then B7 again (180),
   each for about 10 s; then the same backward.
4. Walking at level 3: A4, then C4, then A4: each change should come
   within a second.
5. A turn (A6, C6) in the walk and in the trot.

Fetch the recordings (`kilo runs --host IP --fetch all`) and analyse them
(`kilo log walk FILE.kwalk`; `mind/tests/walkreplay.py FILE.kwalk` for the
virtual body's replay).

**What the next recordings should check.**

- The servo model: the cross-correlation lag (expected near 120 ms now),
  and whether the crawl's corrections stay inside the dead band.
- The walk's error by phase: RF+LB and LF+RB (two feet), and RF and LF
  alone (a fore leg up, on three feet), against the virtual body's 3.7°.
- The trot's rocking at 144, 165.6 and 180 mm/s with the balance never
  acting, against run 4's ±4 to 5° (where the loop acted once a slot).
- The pitch offset: Kilo standing still on a level floor, a spirit level
  on his back; then the same with the front feet on 3 mm shims. That tells
  the IMU's mounting from the front legs' calibration.
- The real speed: a tape on the floor and the time taken for 1 m, per gait
  and level (nothing measures slip).
- A slow-motion phone video from the side during a trot and a walk: the
  footfall timing, and whether the swinging feet reach their height (the
  servos keeping up).

### 12.7 What is still unverified

Everything above comes from the virtual body, calibrated on three
recordings of the old gaits. Not verified: that the real servos follow
50 + 70 ms in other gaits and at other battery levels; that the real walk
tips no more than about twice the virtual one; any speed above 152 mm/s;
foot slip; the fore-leading fallback on the floor; the direct gait change
on the floor; the cause of the pitch offset.

## 13. Steering, out of a turn, and a faster trot (2026-11-17)

The owner, after run 5: "investigate if you can have kilo turn while moving
forward. Would be nice to steer without stopping"; "when turning in a
stopped position I would like an up or down button press stop the turn and
go forward or backward"; "I want the trot to go faster. Maybe lengthen out
the strides." (And the rear-up trick moved from B2 to A2: "matches the
picture better".)

**[measured]** marks what comes from the floor recordings, **[virtual
body]** what comes from `mind/tests/walksim.py` with the fitted servos and
the model errors of §12.3, **[estimate]** an inference from both.

### 13.1 What A6 / C6 did before

While walking forward, A6 asked the planner for the direction `left`: a
turn in place, each side 0.8 of the stride, the left side backward. Nothing
stopped: the strides moved 0.5 mm a tick toward their new values, so the
trot at 1x (27.4 mm on each side) went from straight to an arc that
tightened as the left stride shrank, crossed zero after about 1.1 s and
reached the turn in place after about 2 s (-21.9 / +21.9 mm). From then on
it turned on the spot. B7 and B5 during a turn changed only its speed; the
way back to straight was the gait key, another 2 s of arc. So there was no
steady curve, and no way from a turn straight into walking backward.

The turns in place on the floor **[measured]** (the gyro's yaw rate in the
recordings; Kilo's IMU reports it in every TELEMETRY):

| recording | turn | side's slide | yaw rate | yaw rate if the feet did not slip | share |
|---|---|---|---|---|---|
| 2026-11-15 walk 2 | trot left, 144 (35 mm, 243 ms on the ground) | 115 mm/s | +27.7°/s | 203°/s | 0.14 |
| 2026-11-16 walk 2 | trot right, 144 | 115 mm/s | -27.0°/s | 203°/s | 0.13 |
| 2026-11-16 walk 7 | trot left, 144 | 115 mm/s | +23.6°/s | 203°/s | 0.12 |
| 2026-11-16 walk 4 | walk left, 80 | 64 mm/s | +16.5°/s | 113°/s | 0.15 |
| 2026-11-17 walk 3 | trot right, 144 | 115 mm/s | -18.0°/s | 203°/s | 0.09 |
| 2026-11-17 walk 8 | trot left, 57.6 | 46 mm/s | +10.4°/s | 81°/s | 0.13 |

The legs move only fore and aft, so in a turn the feet scrub sideways and
Kilo turns at about an eighth of the rate the strides alone would give: the
two sides act as if they were about 500 mm apart (440 to 730 in these six),
not the 65 mm of the track. Walking straight, the gyro reads -3 to +6°/s
(a slight drift of the path or the gyro's offset): the smaller turns above
are within that of each other.

### 13.2 Steering

**How.** A forward or backward walk now takes a steer S from -1 to 1 (+
left; `Planner.set_steer`, `WalkGoal.steer`).
The left side's stride is the stride less S times it, the right side's the
stride plus it; when the longer of the two would pass the pattern's longest
stride (the trot 44 mm, the walk 30, the crawl 50), both are scaled down
together, which keeps the bend and slows the walk. S = 1: the inner side
steps in place. Backward the same S turns the nose the same way (A6 = nose
left, forward and backward alike, as the turn in place does). There is no
other way to steer this body: with two servos per leg in one plane the feet
cannot be placed sideways or turned. The strides change 1.5 mm a tick
(below), so a steer takes effect within a cycle or two, smoothly.

**The remote.** While walking forward or backward, each press of A6 bends
the path one level further left (C6 one further right; the other key steps
back through straight), levels S = 0.25, 0.5, 1, at most 3 each way, without
stopping. From standing, A6 / C6 still turn in place. I chose a level per
press over holding the key: the body relays a held key as repeats about
every 110 ms, but there is no release, so the mind would have to guess it
from a gap in the repeats, and a gap also comes from the remote pointing a
little away; a steer that flicks back to straight on its own while walking
at 230 mm/s is worse than one more press. Since 2026-12-01 (the owner's
driving rules, so he never has to count presses) every B7 / B5 press and
every gait key set the steer back to straight; every stop forgets it.

**Radius per level.** The bend's ratio sets the radius, not the speed: R =
(half the effective track) / S. With the 500 mm of the recordings
**[estimate: the scrub measured in turns in place, assumed the same in a
curve]**, and with the 65 mm track as if no foot slipped (a lower bound):

| level | S | radius, estimated | radius, no slip | trot at level 3: speed, turn rate (est.) | trot at level 5 | walk at level 3 |
|---|---|---|---|---|---|---|
| 1 | 0.25 | about 1.0 m | 130 mm | 144 mm/s, 8°/s | 185 mm/s, 11°/s | 77 mm/s, 4°/s |
| 2 | 0.5 | about 0.5 m | 65 mm | 144 mm/s, 17°/s | 154 mm/s, 18°/s | 65 mm/s, 7°/s |
| 3 | 1 | about 0.25 m | 33 mm | 116 mm/s, 27°/s | 116 mm/s, 27°/s | 48 mm/s, 11°/s |

(The crawl: the same radii at 6 to 22 mm/s.) Level 3 turns about as fast as
the turn in place does (24 to 28°/s) while still walking forward. The real
radius may differ by half either way; the floor will tell (§13.5).

**In the virtual body [virtual body]** (it has no yaw: it checks the
attitude, the margins, the joints and the reach, not the curve). The trot
at levels 1, 3 and 5 and the walk at 1, 3 and 5, each steer level both ways,
forward and backward, each model error, 10 s: no fall, no catch, no gate
hold, every foot in reach and inside FEET's range. The largest error from
the plan: trot 2.5 to 3.6° nominal, 3.9 to 5.0 worst; walk 2.2 to 3.7°
nominal, 3.8 to 5.2 worst, the same as walking straight, but one case: the
trot at levels 1 and 2 backward, S = 1, with the old pure 140 ms servo
model, 5.4 to 6.6° (no catch, no hold; 2.5 with the fitted model). Fastest
joint: the outer side's stride never passes the pattern's longest, so the
joints ask no more than at the top speed (trot 476°/s, walk 408, the crawl
as before). The crawl steers too, nominal 1.1 to 3.7° forward and 1.4 to
6.3 backward (its backward swing at its top already asked past the slew,
§12.3), no hold, no catch, the margin above 7 mm. Changes while steering: steering left 3 to right 3, the
planned stop (inside stop_timeout), the walk-trot change, and into the crawl
(home first) all stay up; the trot steering into the crawl reaches 7.4° in
the worst model case, with one gate hold (the crawl's own worst is 8.4).

### 13.3 Out of a turn: B7 and B5

While turning in place, B7 now ends the turn and walks straight forward,
B5 straight backward, without a stop (since 2026-12-01 at the slowest
level, as B7 / B5 start a walk from standing; before, at the turn's level 3).
To make that quick, the walk and the trot move their strides 1.5 mm a tick
(0.5 before; the crawl keeps 0.5): from the turn at 1x to straight takes 33
ticks (0.66 s) in the trot, 30 in the walk, about two cycles; it was 2 s.
Any stride change stays inside the pattern's longest stride, so a swing
never carries a foot further than at the top speed, and the feet on the
ground change speed by at most 0.16 mm a tick each tick (about 0.04 g, a 3
mm shift of the zero-moment point at the body's height). The same faster
slew makes B7 / B5 and the steer act within a cycle. **[virtual body]** the
turn to forward and to backward, each model error: up, within 2.6 to 3.6°
nominal and 4.0 to 5.1 worst, no hold, no catch, the fastest joint 367°/s.

One thing the faster slew broke, and the fix: out of the crawl the first
walk or trot slot levels the body from the crawl's lean (about 20 ticks on
four feet), and the strides grew during it, sliding every foot 30 mm back
before its first lift; the next swings then asked up to 830°/s (found by
the test of two gait changes in a row). Now the strides stay at 0 until
that level-out ends.

### 13.4 A faster trot

**What limits it** (still true): the trot's speed is its stride over the
time a foot is on the ground, so a faster trot needs a longer stride, a
shorter swing, or both; each makes the swinging leg move faster. The legs'
reach is not the limit (a foot reaches 48 mm fore and aft at the 76 mm
stance height). The limit is the joint speed: the body slews a joint at
most 10° a tick (500°/s); the floor runs asked up to 476°/s (the old trot
at 230 mm/s with a 44 mm stride and a 6 mm lift) and kept up, and the
servos' speed under load was never measured (an MG90S is rated 600°/s with
no load). **A flight phase** (a running trot) is out of reach: the feet
would have to push the body up faster than gravity pulls it down.

What was built here on 2026-11-17 (the stride to 44 mm in the same 8-tick
swing, the lift tapering to 6 mm, remote levels 1.3 and 1.6 x 144 mm/s) was
replaced on 2026-11-22 by section 15's trot, which lengthens the swing
instead of shortening the lift: its levels are 0.4, 0.7, 1, 1.25 and 1.4 x
144 mm/s (57.6 to 201.6 mm/s), backward to 144 mm/s.

### 13.5 On the floor: risks, a first run, the next recordings

**Risks, most likely first.**

1. *The curve is not the estimated one.* The radii come from the scrub in
   turns in place; a curve may scrub differently, and foot slip is not
   modelled. Level 1 may barely bend, or level 3 may turn nearly on the
   spot. Harmless; the levels can be retuned from the gyro.
2. *The servos do not keep up above 414°/s* (the trot at level 5, and any
   steer at level 3 or above, whose outer side takes the longer stride): the
   swing lands late or short, the foot drags; seen as the error growing
   with the speed, catches, or a stumble.
3. *The lower lift catches a toe* at the top (6 mm asked, about 3.5
   reached): on a rug or a seam.
4. *Foot slip* at 230 mm/s (the feet on the ground slide faster): the real
   speed lower than planned; nothing measures it but a tape on the floor.
5. *The quicker changes* (1.5 mm a tick) feel abrupt: a jerk when B7 / B5
   ends a turn or when the speed steps. The virtual body cannot show
   inertia on four feet.
6. *Steering backward slowly with the tightest level* tipped 6.6° in the
   virtual body with the old servo model (2.5 with the fitted one).

**A first floor run**, Kilo on the floor with room around him, battery
charged, after `kilo update --host`:

1. A4 (trot), wait 3 s. A6 once, 5 s; A6 again, 5 s; A6 a third time, 5 s.
   Then C6 three times, a few seconds apart (back to straight), then C6
   three more (to the right). B6.
2. A6 from standing (the turn in place), 3 s, then B7: he should walk
   straight forward within a second, without stopping. B6. C6, 3 s, then
   B5: straight backward. B6.
3. A4, then B7 once (180 mm/s), 5 s; B7 again (201.6 mm/s), 5 s; B6. Stop
   at once (B6, or C7 to freeze) at a stumble or a toe catching. Then
   backward: A4, B5 five times (to level -3, 144 mm/s backward: the trot's
   fastest backward), 5 s; B6.
4. C4 (walk), A6 twice, 5 s, C6 twice, B6.
5. With the rear-up key switched on only: A1 (it was A2, and B2 before).

Fetch the recordings (`kilo runs --host IP --fetch all`) and analyse them
(`kilo log walk FILE.krec`; the walk lines carry `steer=` now).

**What the next recordings should check.**

- The yaw rate per steer level (the gyro's `rate_yaw` in the recording's
  TELEMETRY), against the estimates above (8, 17, 27°/s at level 3), and
  with the turns in place again for the effective track.
- The trot's error and rocking at 187 and 230 mm/s, forward and backward,
  against 144; holds and catches (expected 0).
- Whether the swing keeps up at 230: a slow-motion phone video from the
  side, the feet clearing the floor and landing where planned.
- The real speed at 230 (a tape, the time for 1 m): slip.
- The change out of a turn: how long until the yaw rate is near zero after
  B7.

## 14. The quick stop (2026-11-19)

The owner, after a floor run: "can you make him stop faster. Both when I
press stand and when I put my hand in front of his face, he slowly winds
down. He should basically stop right away."

(The trot rows of this section's tables are the trot replaced on
2026-11-22; today's trot's quick stop is in 15.5 and 15.7.)

### 14.1 What stopping did before

B6 (stand), A7, C5, a trick key while walking, and the distance guard all
used the **planned stop**: the strides (how far each foot travels per step)
shrink by 1.5 mm a tick in the walk and the trot and 0.5 mm in the crawl,
so Kilo keeps walking, slower and slower, for up to 0.6 s in the trot and
2 s in the crawl; then every leg still away from under its shoulder takes
one more step there, and the body levels. In the trot at its top speed that
is 0.56 s and about 5 cm of travel after the request; in the crawl about
4 s. C7 (freeze) cut the stream instead: the 100 ms of plan already queued
on the body played on at full speed, then the body froze every foot for
100 ms, with a diagonal pair in the air in the trot, then put the feet in
the air down at 2 mm a tick and slid all four under the shoulders.

### 14.2 What limits a stop

- **Feet in the air must come down first.** In the trot two diagonal feet
  carry Kilo for 150 ms at a time; stopping the feet on the ground while a
  pair is in the air leaves him balanced on a line, and he tips toward a
  raised foot. So the raised feet land at once, where they are.
- **Momentum.** At 230 mm/s, stopping the feet on the ground in one tick
  (20 ms) would decelerate the body at about 11 m/s², and his weight would
  shift forward by that over gravity times the height of his centre of mass
  (79 mm): 90 mm, past his front feet (32 to 76 mm ahead of it). The servos
  smooth any change over about 120 ms (50 ms dead time and 70 ms to
  follow), which alone keeps the peak near 3 m/s²; slowing the feet over
  120 ms (six ticks) keeps it under about 2 m/s², a weight shift of about
  15 mm, well inside four feet.
- **The plan already sent.** The mind plans three ticks (60 ms) ahead of
  the body, and the body queues them; a stop decided now starts 60 ms
  later unless those ticks are planned again.

### 14.3 The quick stop

`Planner::halt()` (kernel/mind/planner/plan.cpp, mind/kilo/planner/plan.py,
the two kept in step by the golden vectors):

1. **Land.** Every foot in the air comes down where it is, in three ticks
   (60 ms, the same move as a catch), and no other foot lifts.
2. **Brake.** The strides go to zero in six ticks (`HALT_TICKS`, 120 ms):
   the feet on the ground stop sliding back, so the body stops moving.
3. **Hold.** All four feet stay down until ten ticks (`HALT_HOLD_TICKS`,
   200 ms) after the request: the servos catch up and the body settles.
4. **Square up.** Each leg more than 5 mm (`HALT_SQUARE_MM`) from under its
   shoulder steps there, one group at a time, as the end of a planned stop
   does: in the trot and the walk two short steps in place (about 0.35 s),
   in the crawl up to four, one leg at a time with its lean, at the crawl's
   fastest cadence (about 3 s; the body does not travel, it shifts its
   weight over the three feet that stay down). A leg the body tips toward
   while it steps is caught and stays where it landed. Then the body levels
   and STANCE takes the legs (it sets the last few mm).

The C++ mind's walker also **plans again the ticks already sent**: it keeps
a copy of the planner from before each of the last ticks, and on a halt
goes back to the first tick the body has not played yet (its tick + 2: the
next POSE may be on the wire), halts from there, and sends those ticks
again; the body replaces a queued key with a newer POSE for its tick. The
stop starts about 40 ms after the request instead of 60 ms. The Python walker
(`mind/kilo/planner/walker.py`, the reference) has the halt but not this.

**Where it is used.** Everything that asks for a stop on Kilo: B6, A7, C5,
a trick key while walking, C7 (freeze: now the quick stop, then frozen as
before), the distance guard's stops (docs/distance-guard.md), and its
back-offs' ends. **The planned stop stays** where a clean, gradual finish
matters and nobody is waiting for it: the legs' way home when the gait
changes into or out of the crawl, and the scripted walk of the host tests
(`kernel/host/walk_demo.cpp`).

### 14.4 The numbers

`PYTHONPATH=mind python mind/tests/stopsim.py --md` walks the virtual body
(the planner, the stream, the body's POSE player, the walking physics with
the servo lag, and its momentum switched on: braking shifts the weight
forward by a h / g) at each gait and speed, asks for the stop at every
second tick of a whole cycle (every sixth in the crawl), and measures from
the request: when the body is stopped (from then on it stays within 3 mm
of where it ends), how far it went until then, when the walk is over (the
legs squared up, STANCE), and how far the stop takes the pitch and roll
outside the walk's own sway. "planned" is the old stop, "quick" the halt as
the Python walker does it, "replan" as the C++ mind on Kilo does it (the
ticks already sent planned again).

| Gait, level | Speed | Stop | Stopped (median / worst) | Way (median / worst) | Done (median) | Pitch, roll beyond the walk's own |
|---|---|---|---|---|---|---|
| crawl +1 | 9 mm/s | planned | 5.19 / 5.84 s | 10 / 19 mm | 5.4 s | +0.2°, +11.6° |
| crawl +1 | 9 mm/s | quick | 2.87 / 3.12 s | 4 / 14 mm | 3.1 s | +0.5°, +13.6° |
| crawl +1 | 9 mm/s | replan | 2.80 / 3.04 s | 3 / 13 mm | 3.0 s | +0.6°, +12.6° |
| crawl +3 | 22 mm/s | planned | 4.42 / 4.76 s | 27 / 37 mm | 4.6 s | +0.4°, +1.2° |
| crawl +3 | 22 mm/s | quick | 2.88 / 3.16 s | 7 / 17 mm | 3.1 s | +0.6°, +2.5° |
| crawl +3 | 22 mm/s | replan | 2.80 / 3.08 s | 5 / 15 mm | 3.0 s | +0.6°, +2.6° |
| crawl +5 | 27 mm/s | planned | 4.21 / 4.54 s | 33 / 43 mm | 4.4 s | +0.4°, +1.3° |
| crawl +5 | 27 mm/s | quick | 2.88 / 3.16 s | 10 / 19 mm | 3.1 s | +0.4°, +2.8° |
| crawl +5 | 27 mm/s | replan | 2.80 / 3.08 s | 7 / 16 mm | 3.0 s | +0.5°, +2.8° |
| walk +1 | 32 mm/s | planned | 0.08 / 0.10 s | 2 / 3 mm | 1.0 s | +0.2°, +0.4° |
| walk +1 | 32 mm/s | quick | 0.10 / 0.12 s | 2 / 3 mm | 0.9 s | +0.4°, +1.5° |
| walk +1 | 32 mm/s | replan | 0.02 / 0.04 s | 1 / 1 mm | 0.8 s | +0.4°, +1.4° |
| walk +3 | 80 mm/s | planned | 0.30 / 0.32 s | 18 / 18 mm | 1.2 s | +0.6°, +0.8° |
| walk +3 | 80 mm/s | quick | 0.17 / 0.26 s | 11 / 15 mm | 1.1 s | +1.2°, +2.3° |
| walk +3 | 80 mm/s | replan | 0.09 / 0.18 s | 6 / 10 mm | 1.1 s | +1.2°, +2.3° |
| walk +5 | 97 mm/s | planned | 0.38 / 0.38 s | 25 / 26 mm | 1.2 s | +0.7°, +1.0° |
| walk +5 | 97 mm/s | quick | 0.19 / 0.38 s | 14 / 20 mm | 1.1 s | +1.2°, +2.4° |
| walk +5 | 97 mm/s | replan | 0.11 / 0.30 s | 8 / 14 mm | 1.1 s | +1.2°, +2.4° |
| trot +1 | 58 mm/s | planned | 0.14 / 0.14 s | 4 / 5 mm | 0.8 s | +0.9°, +1.9° |
| trot +1 | 58 mm/s | quick | 0.14 / 0.16 s | 5 / 6 mm | 0.8 s | +0.6°, +1.2° |
| trot +1 | 58 mm/s | replan | 0.06 / 0.08 s | 2 / 3 mm | 0.8 s | +0.6°, +1.2° |
| trot +3 | 144 mm/s | planned | 0.34 / 0.34 s | 26 / 27 mm | 1.0 s | +1.3°, +2.6° |
| trot +3 | 144 mm/s | quick | 0.20 / 0.22 s | 17 / 21 mm | 0.9 s | +1.2°, +2.6° |
| trot +3 | 144 mm/s | replan | 0.12 / 0.14 s | 10 / 15 mm | 0.8 s | +1.2°, +2.6° |
| trot +4 | 187 mm/s | planned | 0.44 / 0.48 s | 39 / 41 mm | 1.2 s | +1.9°, +1.6° |
| trot +4 | 187 mm/s | quick | 0.22 / 0.56 s | 24 / 29 mm | 0.9 s | +1.6°, +1.5° |
| trot +4 | 187 mm/s | replan | 0.14 / 0.48 s | 15 / 21 mm | 0.8 s | +1.7°, +1.8° |
| trot +5 | 230 mm/s | planned | 0.56 / 0.58 s | 51 / 53 mm | 1.3 s | +1.6°, +0.9° |
| trot +5 | 230 mm/s | quick | 0.22 / 0.56 s | 27 / 36 mm | 1.0 s | +1.6°, +1.2° |
| trot +5 | 230 mm/s | replan | 0.14 / 0.48 s | 18 / 26 mm | 0.9 s | +1.6°, +1.2° |

(The crawl +1 rows' roll is not the stop's: at 9 mm/s the crawl had not
finished its first 4-second cycle in the 3 s walked before the request, so
its own lean to the other side, up to 14 degrees, counts as "beyond".)

Read: on Kilo (the "replan" rows) a trot at its top speed is stopped about
0.15 s after the request (median; 0.5 s at the worst moment of the cycle,
where the last few mm come from STANCE setting the legs), after 2 cm
instead of 5; the walk after about 1 cm. Then two short steps in place
square him up, and he stands still within a second. The crawl goes on
for at most 1-2 cm (its weight shifting over the feet); its square-up takes
about 3 s of steps in place, against more than 4 s of walking on before. No case fell, and the
pitch and roll stay within about 2 degrees of the walk's own sway.

The support feet's travel in the real C++ planner (kernel/host/tests/
test_guard.cpp prints it for every gait and speed, the worst over the
cycle): walk 97 mm/s 5 mm, trot 144 mm/s 8 mm, trot 230 mm/s 13 mm, crawl
27 mm/s 10 mm (its lean while it squares up), against the planned stop's
19, 26, 66 and 23 mm.

### 14.5 What is computed and what is not

Computed (the model and the simulators): the plan itself (the C++ and the
Python planner agree to 0.01 degree on every tick of 20 halt scenarios:
every gait, every phase, during the planned stop, steering, turning, the
crawl mid-lean, with the body tipping while it squares up); the virtual
body's attitude and travel; the momentum as a weight shift.

Not verified on the floor: the virtual body is rigid, its feet never slip
and its frame does not flex; the momentum term is a first estimate. On the
real floor the braking may slide the feet a little (the stop then a few mm
longer), and the squaring up drags a foot by up to 5 mm when STANCE takes
over. The servos' real response to a quick change of direction of the feet
was never recorded. What to watch on the floor: section 14.6.

### 14.6 On the floor

1. A4 (trot) at +3, 3 s, B6: he should stop within about a step, then take
   one or two small steps in place and stand. Watch for a nose dip or a
   rock to one side at the stop.
2. A4, B7 twice (201.6 mm/s), 3 s, B6. The same; this is the hardest case.
3. C4 (walk), 3 s, B6. B4 (crawl), 5 s, B6: he stops at once and then
   shuffles his legs under him for about 3 s.
4. A4, 3 s, C7 (freeze): the same quick stop, then he stays frozen until
   B6 or A7.
5. The recordings (`kilo runs --host IP --fetch all`): the walk run's
   `stop tick=... quick=1 replanned=N` mark shows the quick stop and how
   many queued ticks it planned again.

## 15. A longer stride for the trot (2026-11-21)

The owner: "Re the trot. Can you find a way to really lengthen out the
stride? If he's moving at a pace I think you can figure out how to get the
feet where they need to be before he falls off balance. Maybe it's
something that you build up. Try and model it."

**[measured]** marks numbers from the floor recordings (`~/kilo-logs`, runs
of 2026-11-15 to 11-17), **[fitted]** a model fitted to them, **[virtual
body]** the simulators, **[assumed]** what nobody has measured.

### 15.1 The short answer

- **What limits the stride today is the servos, not the legs and not the
  balance.** The trot swings a leg in a fixed 160 ms (8 ticks). To carry a
  44 mm stride (today's top, level 5) in that time the fastest joint turns
  at 476°/s; the body's own safety limit is 500°/s. A longer stride in the
  same swing breaks that limit. The legs could reach a stride of about 90
  mm (48 mm each way at the trot's height).
- **So a longer stride needs a longer swing, and a longer swing leaves him
  longer on two diagonal feet**, falling sideways about the line between
  them. That is the owner's point, and the recordings show how he falls and
  where the feet must land to catch it (15.3). Landed right, the fall
  cancels itself: he starts each diagonal with his weight on one side of
  the line, walks across it, and ends upright.
- **The model supports a stride of about 52 mm** (nearly twice today's 27.4 mm
  at the default speed, 18 % more than today's longest), with a swing of 11
  ticks (220 ms) instead of 8, built up a tick per step as the speed rises
  from 150 to 207 mm/s. Each pair lands about 6 mm less far ahead than half
  a stride (19 mm ahead of the shoulders at the top, not 26).
- **It does not make him faster.** The speed is the stride over the time a
  foot is on the ground, and both grow together: the top is 207 mm/s,
  slower than today's level 5 (230). A longer stride gives fewer, longer
  steps (a 480 ms cycle instead of 360) at the same pace. Faster than about
  230 mm/s needs faster joints: a firmware slew above 500°/s and servos
  that can do it (never measured).
- **It is the trot (15.7).** Built on 2026-11-21 as an experiment on key A1
  (three stages of 160, 180 and 200 mm/s); after the owner tried it on the
  floor ("It's much better"), it replaced the old trot on 2026-11-22: A4,
  the remote's levels, the behaviours and the distance guard all use it,
  and the old trot is gone from the code.

### 15.2 What limits the stride, in numbers

| limit | today's trot | what a longer stride needs | source |
|---|---|---|---|
| leg reach | the foot goes to ±26 mm at 230 mm/s | ±48.6 mm at the trot's height (76 mm): a stride of about 90 mm; lower bodies reach further (56 mm at 70 mm) | IK, measured links |
| joint speed, swinging leg | 476°/s at 44 mm (6 mm lift), 364°/s at 27.4 mm | the swing time grows with the stride: 8 ticks carry 40 mm, 9 ticks 46, 10 ticks 52, 11 ticks 59, 12 ticks 64 (8 mm lift, under 476°/s) | the plan's own profile; the 500°/s limit is the body's (`SLEW_MAX_A16`); the servos' own speed under load is **[assumed]** (rated 600°/s unloaded at 4.8 V); the floor ran 476°/s at 230 mm/s and kept up as far as anyone could see |
| joint speed, legs on the ground | 249°/s at 230 mm/s | under 300°/s at every speed of the long trot | the plan |
| clearance | 8 mm asked, about 4.7 mm reached through the servos (6 asked and 3.5 reached at 230 mm/s) | a longer swing reaches more of it: 5.2 mm at 10 ticks, 5.4 at 11 | the servo model (50 ms dead time, 70 ms response), **[fitted]** to the crawl's leans |
| balance | 140 ms on each diagonal pair | 20 ms more per tick of swing; what that costs is 15.3 | the recordings, 15.3 |

(`PYTHONPATH=mind python mind/tests/stridesim.py limits` prints the joint
table.)

### 15.3 How the trot balances: the pendulum on the diagonal

On a diagonal pair Kilo stands on a line, and nothing holds him sideways:
he is an inverted pendulum about that line, the tilt growing as e^(t/τ)
with τ = √(h/g) = 90 ms for his 79 mm high centre of mass (§2). Two things
push him off the line during each diagonal:

1. **Where his weight sits.** The centre of mass is ahead of the middle
   (7.5 mm, measured 2026-11-14), and the feet on the ground are wherever
   they landed: a pair that lands far ahead leaves the weight behind its
   line, and he tips toward the hind foot in the air.
2. **Walking across the line.** The diagonal runs at 28° to his length, so
   walking forward at v carries his weight across it at 0.47 v (67 mm/s at
   144 mm/s): that alone tips him toward the front foot in the air.

Land the pair at the right place and the two cancel: he ends the diagonal
upright. That place is x_c + k·v·τ ahead of the shoulders (x_c the
centre of mass's position, k between 0.5 and 0.9 depending on how long the
diagonal lasts): a small step ahead of where the body is going, the same
idea as a "capture point". Half a stride ahead, which is what the trot
does, is that place only at one speed.

**The recordings agree [measured].** Folding the measured roll of every
straight trot slot by slot (deduplicated: some runs are in two files) gives
the tip each diagonal ends with, + toward the front foot in the air:

| trot | stride | slots | tip measured | fitted pendulum | virtual body (Physics) | RockingPhysics |
|---|---|---|---|---|---|---|
| forward 101 mm/s | 19.2 mm | 6 | +1.85° | +1.53 | -0.99 | -0.41 |
| forward 144 mm/s | 27.4 mm | 21 | -1.15° | -0.91 | -0.86 | -0.73 |
| forward 166 mm/s | 31.5 mm | 7 | -1.73° | -1.78 | -0.85 | -0.83 |
| forward 180 mm/s | 34.2 mm | 24 | -2.17° | -2.05 | -0.76 | -1.04 |
| forward 187 mm/s | 35.6 mm | 4 | -2.13° | -2.13 | -0.73 | -1.38 |
| forward 230 mm/s | 43.8 mm (6 mm lift) | 8 | -1.32° | -2.28 | -0.68 | -1.88 |
| back 42 mm/s | 8.0 mm | 12 | +2.54° | +2.30 | +2.21 | +2.78 |
| back 58 mm/s | 10.9 mm | 6 | +2.38° | +2.30 | +2.35 | +2.96 |
| back 144 mm/s | 27.4 mm | 7 | +2.33° | +2.30 | +2.68 | +3.03 |

Read: forward, the tip changes sign between 100 and 144 mm/s (at 100 the
pair lands too little ahead, above 144 too far), and today's default sits
near the sweet spot, which may be why the owner liked the trot at 144.
Backward, the pairs always land too far back and he always tips the same
way. The rock is very regular: after the phase-locked part is taken out,
what is left is 0.1 to 0.3° rms at a steady speed.

**The fitted pendulum [fitted]** (`kilo.planner.plan.TrotFit`): the
pendulum above, from upright at each diagonal's start, with three numbers
fitted to the table (rms 0.15° over the eight rows with the 8 mm lift):

- the centre of mass 3.5 mm ahead of the middle (measured standing: 7.5);
- the body rocks as if each diagonal lasted 120 ms longer than the plan's
  140 ms on two feet: the rotation is not stopped at every touchdown, it
  runs on into the next diagonal (fits with 100 to 160 ms extra are almost
  as good, 0.13 to 0.31°);
- the tip stops at about 2.3°: the foot on the falling side, 4.7 mm off the
  ground, touches down early and catches him. Most of today's trots run
  against this stop (backward always, forward above 160 mm/s), and they
  walk fine: the early touchdown is the trot's real safety net. With the 6
  mm lift at 230 mm/s it catches sooner (-1.3° measured).

From the fit, a pair that lands 1 mm off its balanced point tips him 2.4°
by the diagonal's end with today's 8-tick swing; 3.1° with 9 ticks, 3.9
with 10, 5.0 with 11, 6.3 with 12. That growth is the price of a longer
swing.

**The virtual body was not faithful here.** Its physics (Physics, §10)
has the pendulum, but on a diagonal it often stands on one foot of the
pair (whichever is lower by 0.6 mm), stops every rotation as soon as a
third foot touches, and its rock hardly changes with the speed: it misses
the sign change forward and is half the size above 160 mm/s. A second
physics was built for this study (`kilo.vbody.rocking.RockingPhysics`:
both feet of a diagonal on the ground, the body free to turn only about
their line, a third foot that does not yet hold the weight leaves it
rocking, the rotation carried from one diagonal to the next); with its
best settings of those tried it gets the backward rock and the sign above
144 forward, still about half the size forward and the wrong sign at 101.
So the fitted pendulum is the model the design uses; the two physics check
the mechanics (reach, joints, clearance, falls, stops) and the direction of
each effect.

### 15.4 The long trot and its build-up

The trot in `kilo.planner.plan.Planner` (the schedule in
`kilo.planner.patterns`: `TrotConfig`, `swing_for`, `trot_timing`):

- **A swing that grows with the speed, a tick per step.** 8 ticks up to 150
  mm/s (exactly today's trot: the same stride, cadence and feet within 2
  mm), then a tick more for every 18 mm/s, at most 11 ticks; a swing is
  never more than a tick longer than the one before, so a speed change
  lengthens the stride over a few steps (the stride itself grows 0.75 mm a
  tick, half the trot's 1.5). One tick on four feet, as today.
- **Each pair lands at its balanced point**, x_c + k v τ from the fitted
  pendulum, instead of half a stride ahead.
- **Each swing long enough for its step** (a square-up after a stop, a
  steer's outer side), the steer's outer stride capped for its swing.

**The schedule** (forward; [fitted] the tip and the gain, [virtual body]
the last four columns; the error is the largest |measured - predicted|
over 8 s; the model errors are the centre of mass 5 mm ahead, behind, or
5 mm left with 50 g more battery, and the servos slower (100 + 100 ms) or
faster (20 + 50 ms) than the plan assumes):

| speed | swing | stride | cycle | lands ahead (half a stride) | tip if it landed at half a stride | tip per mm off | error, RockingPhysics / Physics | worst of the model errors | fastest joint | feet |
|---|---|---|---|---|---|---|---|---|---|---|
| 144 | 8 (160 ms) | 27.4 | 360 ms | 13.3 (13.7) | -0.9° | 2.4° | 3.1 / 1.0° | 3.6° | 362°/s | -15..13 mm |
| 160 | 9 (180 ms) | 33.6 | 400 ms | 14.9 (16.8) | -6.0° (caught at -2.3) | 3.1° | 2.6 / 1.2° | 4.1° | 369°/s | -20..15 mm |
| 170 | 10 (200 ms) | 39.1 | 440 ms | 16.0 (19.6) | -14° (caught) | 3.9° | 1.9 / 1.4° | 4.6° | 369°/s | -25..16 mm |
| 180 | 10 (200 ms) | 41.4 | 440 ms | 16.7 (20.7) | -16° (caught) | 3.9° | 0.9 / 1.4° | 4.6° | 380°/s | -26..17 mm |
| 190 | 11 (220 ms) | 47.5 | 480 ms | 17.9 (23.8) | -29° (caught) | 5.0° | 2.4 / 1.6° | 5.0° | 430°/s | -31..18 mm |
| 200 | 11 (220 ms) | 50.0 | 480 ms | 18.7 (25.0) | -32° (caught) | 5.0° | 1.4 / 1.6° | 5.4° | 451°/s | -33..19 mm |
| 207 (top) | 11 (220 ms) | 51.8 | 480 ms | 19.2 (25.9) | -33° (caught) | 5.0° | 3.4 / 1.7° | 5.6° | 451°/s | -35..19 mm |

Backward it goes to 180 mm/s (41 mm, 10 ticks): its pairs land further
forward (-10 mm instead of -21), where the knees work harder, and above
that the joints pass the bound. Steering keeps every joint under 483°/s
(the trot allows 480 above 184 mm/s; the extra is the FEET's 1 mm
rounding) and every foot in reach.

No case fell, caught a foot or held the gait, in either physics, with any
of the model errors. In RockingPhysics, the same long strides landing at
half a stride rock three to five times as much (roll rms 1.9 to 2.6° at
180 to 207 mm/s against 0.4 to 0.6), so the placement matters in both
physics; where exactly the best landing point is, they disagree by about
3 mm either side of the fitted one (and so may the real body, 15.6).

**The margins, read honestly.** By the fitted pendulum, a landing more than
about 0.5 mm off (11 ticks; 1 mm with today's 8) already sends him to the
2.3° catch: like today's trot above 160 mm/s, the long trot will run
against its early touchdowns much of the time, and that is how it stays up.
The useful margin is against what the floor has shown he survives: today's
backward trot at 144 mm/s lands 7.4 mm off its balanced point, a fitted tip
of 18° that the early touchdown holds at 2.3°, and it walks. The same 18°
is a landing 7.5 mm off with 8 ticks, 5.8 with 9, 4.6 with 10 and 3.6 with
11. So with 11 ticks the placement must be right to about ±3.5 mm, and the
fit's own uncertainty (the 3 mm the physics disagree by) uses most of
that: 11 ticks is the edge, which is why the prototype stops there. The
long stride landed at half a stride (33° at the top) is outside anything
seen on the floor. A swing of 12 ticks (a 56 mm stride) planned fine but
rocked 3.6° in RockingPhysics and has a margin of about 2.9 mm.

### 15.5 Stopping from the long stride

Both stops are the Planner's; the long trot only makes each square-up
step's swing as long as its distance needs (the feet are up to 35 mm
behind the shoulders), and a stop asked mid-swing keeps that swing's
landing. The quick stop from the long stride, asked at every second tick of
a cycle, in RockingPhysics with the momentum on (the stopping study's
switch, §14.4):

| speed | stride | stopped (median / worst) | way (median / worst) | done | peak tilt | fell |
|---|---|---|---|---|---|---|
| 144 | 27.4 mm | 0.18 / 0.20 s | 13 / 15 mm | 0.9 s | 3.2° | no |
| 180 | 41.4 mm | 0.34 / 0.56 s | 9 / 12 mm | 1.0 s | 4.7° | no |
| 207 | 51.8 mm | 0.58 / 0.64 s | 11 / 16 mm | 1.0 s | 4.8° | no |

The stride does not have to shorten first: the feet in the air come down
where they are and the strides go to zero in 6 ticks, as in §14. It takes a
little longer to be still (the square-up steps from a long stride shift
the body a few mm, which this measure counts) and goes no further. The
planned stop takes about 2 s from the top (the strides shrink at 0.75 mm a
tick), inside the walker's 4.2 s limit.

### 15.6 What is measured, what is assumed, and the floor test that would settle most

- **Measured:** the links, the masses and the centre of mass standing
  (2026-11-14); the trot's rock at nine speeds (15.3); that the servos
  followed 476°/s at 230 mm/s well enough to walk (no measurement of the
  joints themselves: the servos report no position).
- **Fitted:** the servo response (50 + 70 ms, §12.2); the pendulum's three
  numbers (15.3), from 8-tick swings only. Its use for 9 to 11 ticks is an
  extrapolation: the 120 ms of extra rocking may not stay 120 ms with a
  longer swing, and the 2.3° catch grows with the clearance (5.4 mm reached
  at 11 ticks against 4.7) or not.
- **Assumed:** the servos' speed under load; that the feet do not slip
  (longer strides slide the feet on the ground no faster, under 300°/s);
  that the early touchdown keeps catching a longer swing as it catches
  today's.

**The one measurement that settles the most** is the long trot's own rock
at one speed with a 10-tick swing: run it at 180 mm/s forward for 10 s and
fold the recording as 15.3 does (`stridesim.py fit` reads it: it tells
today's trot from the old one by its cycle). On Kilo that is A4 then B7
(level +4: 180 mm/s, a 10-tick swing). How to take it, with the video that
goes with it: 15.8.

### 15.7 The trot as built

The trot is one gait in the planner, in Python (`kilo.planner.plan.Planner`,
the schedule in `kilo.planner.patterns`, the fitted pendulum `TrotFit` in
`plan.py`) and in the C++ mind (`kernel/mind/planner/plan.cpp`, `trot.h`,
`patterns.cpp`), the two held tick for tick by the golden vectors
(`kernel/host/tests/gen_planner_vectors.py`: every scenario of the trot,
its build-up, its stops from every phase, steering, the changes to and from
the walk and the crawl, backward, the turns, the gate and the catch; every
foot position identical in the double-precision build, within the .5 mm
rounding ties in the Pi's float build). Nothing changed in the body's
firmware or the wire protocol: the mind streams its feet as for every gait.
`mind/tests/test_trot.py` checks its plan (reach, joints, build-up,
placement, levels, changes, stops); `mind/tests/stridesim.py` is the study
(`limits`, `fit`, `schedule`, `stops`); `kilo.vbody.rocking.RockingPhysics`
the second physics it was checked on.

**The remote** (kernel/mind/README.md "Remote" has the whole key map):

| Level | Speed | Swing | Stride | Lands ahead of the shoulder (half a stride) | Fastest joint, planned (whole mm, as sent) |
|---|---|---|---|---|---|
| +1 | 57.6 mm/s | 8 ticks (160 ms) | 10.9 mm | 7.4 mm (5.5) | 295°/s |
| +2 | 100.8 mm/s | 8 ticks | 19.2 mm | 10.4 mm (9.6) | 321°/s |
| +3 (A4) | 144 mm/s | 8 ticks | 27.4 mm | 13.3 mm (13.7) | 362°/s |
| +4 (B7) | 180 mm/s | 10 ticks (200 ms) | 41.4 mm | 16.7 mm (20.7) | 380°/s |
| +5 (B7 again) | 201.6 mm/s | 11 ticks (220 ms) | 50.4 mm | 18.8 mm (25.2) | 483°/s |

Backward the levels go to -3 (144 mm/s, the 8-tick swing): the long swing
backward (up to 180 mm/s in the planner) never walked on the floor. At +4
and +5 A6 / C6 steer one step at most (0.25: the inner side's stride a
quarter shorter): the fitted pendulum that places the feet was fitted to
straight trots (B7 / B5 set the steer back to straight anyway, since
2026-12-01), and back at +3 it steers as before. In the virtual body
every steer step walked at every speed without a fall or a catch, so the
limit is caution. Turning in place is at 1x (8 ticks), as before.

**The build-up.** The swing is never more than one tick longer than the
step before, and the strides change at most 0.75 mm a tick (the old trot's
1.5): from +3 to +5 the swing grows 8, 9, 10, 11 over three steps and the
stride reaches 50 mm in about 1.5 s. The slower stride change also makes a
turn in place take up to 1.4 s (0.7 before) to become a straight walk after
B7 / B5. Out of the trot into the walk the swing first shortens a tick a
step back to 8 (up to 2.4 s from +5); into the crawl the legs step home
first, as before.

**Stopping.** The quick stop (B6, A7, C5, C7, the distance guard): the feet
in the air come down where they are, the strides go to 0 in 6 ticks, all
four feet stay down for 0.2 s, then each leg steps under its shoulder, each
square-up swing long enough for no joint to turn more than 8° a tick along
its path (after a stop from the long stride a hind foot can be 45 mm behind
its shoulder, near the leg's reach, where the knee turns fast). In the
planner the body moves at most 11 mm after the stop is asked (kernel/host
test_guard); the whole stop takes 0.8 to 1.1 s. In the virtual body
(RockingPhysics, momentum on) he is still after 0.6 s at most, peak tilt
4.8°, no fall (15.5).

**The distance guard** (docs/distance-guard.md): BLUE at 200 mm up to +4
and 215 mm at +5. Something very close (RED) while trotting forward: the
quick stop only, no backing off (as the crawl): the strides turn round at
0.75 mm a tick, 0.7 s from 144 mm/s and 1.5 s from the long stride, while
the quick stop has him still in 0.2 to 0.6 s. Backing off is now the walk's
alone (and standing, which backs off in the walk).

**Recordings.** A trot is `gait=trot` in the run list (`kilo runs`); its
marks (`stream`, `timing`) say `pattern=trot` and the swing's ticks. Runs
recorded on 2026-11-21 with the experiment say `gait=longtrot`;
`stridesim.py fit` reads both and tells them from the old trot by the
cycle (350 ms or more).

**Not measured (model or virtual body until the floor says):** whether the
servos follow a 9 to 11-tick swing with its 8 mm lift (their speed under
load is assumed); whether the falling side's foot still touches early and
catches him (2.3° in the old trot) with a longer swing; the fitted
pendulum's 120 ms of extra rocking, fitted on 8-tick swings and used for 9
to 11; that the feet do not slip on a longer stride; how much the stride
shortens through the servos' lag (the plan's 50 mm is what is asked); the
battery's sag at the longer strides; how a bent path changes the sway.
**Reported:** the owner, after trying the experiment on the floor (A1 and
its stages): "It's much better" (2026-11-22; his report, no recording of it
was analysed here).

### 15.8 On the floor: what to watch, and the one measurement

**Before you start:** a charged battery, and **clear, flat floor in a
straight line, at least 4 m long and 1 m wide** (at +4 he walks about 1 m
every 5 to 6 s). A hard floor (wood, tile) is better than a rug: a rug can
catch the longer step.

1. Put Kilo at one end of the clear floor. **B6**: he stands.
2. **A4**: the trot at 144 mm/s. **B7**: +4 (180 mm/s, the longer step
   builds up over about a second). Let him walk about 2 m.
3. Only if that looks steady and there is floor left, **B7** again: +5.
4. **B6** to stop him, well before the end of the floor. C7 (freeze) stops
   him the same way and then ignores everything but B6 and A7. Picking him
   up is fine at any moment. Do not count on the distance guard for the end
   of the floor.

**What to watch for:** does he stumble or trip, and did it start as the
steps got longer? Does a foot scrape or catch as it swings forward? Does he
rock from side to side more than at +3, and does the rocking grow? Does he
walk straight or drift? Do the motors sound strained?

**The one measurement that settles the most:** a slow-motion video from
the side (the phone at floor level, about 1 m to the side of his path, 240
frames a second if it has it), with a tape measure on the floor along his
path, of a few steps at +4. It shows how far each foot really travels (the
plan asks 41 mm), how high it lifts, whether it lands where it should, and
how early the foot on the side he leans toward touches down. The walk's
recording (the mind keeps every walk; `kilo runs --host IP --fetch all`)
gives the sway: `stridesim.py fit` folds it against the fitted pendulum.
Write what you saw in a results file (`docs/trot-results.md`).

## 16. A smoother walk: the cat's lateral sequence (2026-11-22)

The owner: "I want you to research a smoother walk, less stutter
stepping", and then: "you can even *replace* the current walk with the new
experimental walk. I would prefer that." So the walk on C4 (and in the
behaviours, the distance guard and `kilo walk --pattern walk`) is now the
walk of this section; the walk of §12 (diagonal couplets) is gone from the
code. `mind/tests/walkstudy.py` is the study; it keeps the old walk only
as its baseline (`OLD_WALK`).

**[measured]** marks numbers from the floor recordings of the old walk
(`~/kilo-logs`, runs of 2026-11-16 to 11-21), **[model]** what the body
model says about a plan, **[virtual body]** the simulators. The new walk's
first floor run (boot 16, 2026-11-22) is in docs/walk-trial-results.md:
it rocks about as far as the old walk (4.3 to 4.9° a cycle against 4.8°)
but half as fast (21°/s rms against 36), as RockingPhysics with 10 mm
predicted (16.5). The owner liked it ("the walk and trot both looked
REALLY good") and saw it drift left. Its second version (16.8, the same
day) keeps the order and the speeds and moves the weight away from the
edge of the feet before each lift; 16.9 is the drift: the robot's, not
the gait's. Sections 16.3 to 16.5 describe the first version as it was
tried on boot 16.

### 16.1 What the stutter is, in numbers

`walkstudy.py floor` reads every recording with the walk in it (13 runs,
copies counted once) and folds the straight forward walks at 80 mm/s (16
cycles, after 0.8 s at the speed) by the walk's 24-tick cycle.

What it is **not** [measured]:

- **Not the balance layer.** 0 gate holds, 0 catches, 0 waits in every
  walk run: the plan never paused a lift.
- **Not the stream.** 0 FEET underruns; every FEET frame reached the body
  80 to 108 ms before its tick; the body's queue held 1 to 4 ticks; every
  cycle was exactly 24 ticks (480 ms). Nothing stopped and started.

What it **is**:

| measure | the old walk at 80 mm/s | source |
|---|---|---|
| footfalls | in pairs: a hind foot, then its diagonal fore foot 60 ms later, then 180 ms of nothing ("da-dum ... da-dum"), 8.4 footfalls a second | the plan |
| stride | 24.8 mm, a fifth of the body's length | the plan |
| time on two feet | a third of every cycle (8 ticks of 24), on a diagonal line | the plan |
| the centre of mass with a fore leg up | 6.8 mm outside the three feet (7.5 at the top speed) | [model] |
| the body's roll | 4.8° from side to side every cycle (sd 0.3° over 16 cycles); the plan predicted a flat body | [measured] |
| fastest roll | 73°/s, in the two ticks after the left fore foot comes down | [measured] |
| roll and pitch rate, rms | 36°/s | [measured] |
| pitch | 1.9° up and down every cycle | [measured] |

Read [inferred]: short, quick, uneven steps (the paired footfalls), with
the body dropping toward the side whose feet are in the air while it stands
on two feet or has its weight outside three, and snapping back when the
next foot lands. That is what "stutter stepping" is in the data. The rock
is very regular (sd 0.3°): it is the gait, not the floor or the servos
having a bad moment.

### 16.2 What a smoother walk is for this body (the research)

**[E]** established (peer-reviewed or a textbook), **[R]** reasoned here
from the body model.

- **The lateral sequence keeps the weight inside the feet** [E]: of the
  orders four legs can step in one at a time, the lateral sequence (a hind
  foot, then the fore foot on the same side, then the other side: LB, LF,
  RB, RF), evenly spaced, has the largest margin of static stability
  (McGhee & Frank 1968, Math Biosci 3:331; it is the crawl's order too).
  Cats walk in it (Hildebrand 1965, Science 150:701). Evenly spaced
  footfalls are Hildebrand's "single-foot": every quarter cycle one foot
  lands.
- **Duty factor** [E]: with a duty factor (the share of the cycle a foot is
  down) of 0.75 or more, no more than one foot is ever up. Under 0.75 there
  are two-foot phases, which is where the old walk (0.67) rocked. The new
  walk: 0.77.
- **Where the feet stand** [R]: a foot spends its stance sliding from half
  a stride ahead of its landing point to half a stride behind. If that
  range is centred on the shoulders while the centre of mass is 7.4 mm
  ahead of them (the model at the walk's height), each fore leg's swing
  carries the weight toward the front diagonal edge (0.47 mm of margin lost
  per mm). Centring the strides under the centre of mass (each foot lands
  half a stride plus 7.4 mm ahead of its shoulder) makes the hind and fore
  swings alike.
- **What then limits the margin** [R]: at the hand-over from a fore leg to
  the other side's hind leg (LF to RB, RF to LB) both swings rest on the
  same diagonal edge from opposite sides, so the centre of mass is on that
  edge at that instant: the margin is about 0 there whatever else is done,
  and positive (up to 8 mm) at every other tick. Only longer four-foot time
  lets the weight cross the diagonal with room to spare, which is the crawl
  (slow, §11).
- **Body sway, tried and dropped** [R, virtual body]: rolling the body away
  from the swinging side (2 to 5°, in time with the cycle) gains at most
  1 mm at the hand-over by the model; in the planner it made the margin
  worse at every phase tried (-0.7 to -2.8 mm) and the roll 2 to 7 times
  larger in the virtual body. A fore-aft surge (the body forward for hind
  swings, back for fore swings) would make the body speed up and slow down
  twice a cycle by about its own speed: stop-and-go, the opposite of
  smooth. Neither is in the walk.
- **A longer, slower step** [E, R]: cats lengthen the stride and keep the
  swing about the same as they speed up (Goslow, Reinking & Stuart 1973).
  Kilo's swing is limited by the servos (the body's 500°/s slew, §15.2): a
  220 ms swing (11 ticks) carries a 54 mm stride with the lift tapered to
  6 mm at 452°/s, about the trot's top.

### 16.3 The walk as built

| | the old walk (§12) | the walk (since 2026-11-22) |
|---|---|---|
| order | LB+RF, then RB+LF (the fore leg 60 ms after the hind) | LB, LF, RB, RF, one at a time (forward and backward) |
| footfalls | pairs 60 ms apart, 180 ms between pairs | one every 240 ms, evenly |
| swing | 150 ms (8 ticks) | 220 ms (11 ticks) |
| four feet down | 1 tick between pairs | 1 tick between swings |
| cycle | 460 ms (480 in ticks) | 960 ms |
| feet on the ground | 2 to 4 | 3 or 4 |
| duty factor | 0.67 | 0.77 |
| where a foot lands | half a stride ahead of its shoulder | half a stride + 7.4 mm (the model's centre of mass) |
| lift | 8 mm | 8 mm, tapering to 6 mm from a 40 to a 54 mm stride |
| stride | 8 to 30 mm | 8 to 54 mm |
| speeds | 26 to 97 mm/s, default 80 | 11 to 73 mm/s, default 58 |
| remote levels 1..5 (C4) | 32, 56, 80, 92, 97 | 23.2, 40.6, 58, 66.7, 72.5 |
| strides change | 1.5 mm a tick | 1.0 mm a tick (the stride builds up over about a cycle) |
| to and from the trot | directly, at the next slot | through the legs' way home |

The centre comes from `BodyModel.stance_com` (C++: `com()` at the walk's
height), so when a self-measurement moves the model's centre of mass the
walk's feet move with it. It moves 0.5 mm a tick toward its target, 0 once
stopping or changing gait, so a stop still squares the legs under the
shoulders. Everything else is the planner of §10 to §14: the fixed
cadence (the body's balance loop never acts), the gate and the catch, the
planned and the quick stop, steering, the turn in place.

**A change between the walk and the trot now goes through the legs' way
home** (the strides to 0, each leg steps under its shoulder, then the new
gait starts), as a change into the crawl always has. Directly, the trot's
pairs picked up the walk's feet spread over four phases and a foot waited
a slot too long: up to 60 mm behind its shoulder, out of the leg's reach.

### 16.4 The margins, and how much they depend on the model

The smallest margin of the centre of mass inside the support while a leg
is up, over 8 s of walking (`walkstudy.py margins`; [model]). The columns
after "model" move the real centre of mass (or the feet) against the
plan's model: the first self-measurement put the centre of mass 3.1 mm
further back (4.3 mm ahead of the shoulders, not 7.4) and the feet 133 x
69 mm apart, not 123 x 65 (docs/self-measurement-results.md; neither is in
the model yet).

| walk | speed | stride | cycle | footfall gaps | footfalls/s | on two feet | min margin, model | CoM 3.1 mm back | CoM 5 mm ahead | CoM 3 mm to the right | feet 133 x 69 | fastest joint |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| old | 32 | 9.9 | 460 ms | 60/180 ms | 8.4 | 34 % | -4.8 | -3.4 | -7.1 | -7.5 | -4.8 | 297°/s |
| old | 56 | 17.4 | 460 ms | 60/180 ms | 8.4 | 34 % | -5.9 | -4.5 | -8.2 | -8.6 | -5.9 | 308°/s |
| old | 80 | 24.8 | 460 ms | 60/180 ms | 8.4 | 34 % | -6.8 | -5.4 | -9.1 | -9.5 | -6.7 | 362°/s |
| old | 97 | 30.0 | 460 ms | 60/180 ms | 8.4 | 34 % | -7.5 | -6.1 | -9.7 | -10.1 | -7.4 | 364°/s |
| new | 23 | 17.2 | 960 ms | 240 ms | 4.1 | 0 % | -0.1 | -1.0 | -2.5 | -2.7 | -0.1 | 303°/s |
| new | 41 | 30.0 | 960 ms | 240 ms | 4.1 | 0 % | +0.4 | -0.5 | -2.1 | -2.2 | +0.4 | 333°/s |
| new | 58 | 42.9 | 960 ms | 240 ms | 4.1 | 0 % | +0.4 | -0.5 | -2.2 | -2.2 | +0.4 | 353°/s |
| new | 67 | 49.4 | 960 ms | 240 ms | 4.1 | 0 % | +0.4 | -0.0 | -2.2 | -2.2 | +0.3 | 386°/s |
| new | 73 | 54.0 | 960 ms | 240 ms | 4.1 | 0 % | +0.6 | +0.0 | -2.0 | -2.0 | +0.6 | 436°/s |

Backward and turning in place (each walk in its one order; [model]):

| walk | direction | speed | min margin | fastest joint |
|---|---|---|---|---|
| old | backward | 80 mm/s | -1.2 mm | 362°/s |
| old | turning left in place | 80 mm/s | -4.1 mm | 316°/s |
| new | backward | 58 mm/s | -5.7 mm | 353°/s |
| new | turning left in place | 58 mm/s | -2.6 mm | 361°/s |
| old | backward | 40 mm/s | -2.5 mm | 300°/s |
| old | turning left in place | 40 mm/s | -3.8 mm | 297°/s |
| new | backward | 40 mm/s | -4.1 mm | 333°/s |
| new | turning left in place | 40 mm/s | -2.0 mm | 324°/s |

Read: walking forward the new walk keeps the centre of mass inside the
three feet by the model (closest, 0.1 mm outside to 0.6 inside, at the
hand-over); the old walk had it 4.8 to 7.5 mm outside for 60 ms of every
step and stood on two feet a third of the time. A centre of mass 3 mm off
sideways or 5 mm further forward than the model costs about 2.5 mm: still
2 to 3 times less outside than the old walk with the exact model. The
self-measurement's centre of mass (3.1 mm back) costs under 1 mm; the wider
feet nothing.

**Backward** the lateral sequence becomes, relative to the direction of
travel, the diagonal sequence, and its margin is like or worse than the
old walk's (-4.1 mm at the distance guard's 40 mm/s against the old -2.5).
A separate backward order (the time reverse, LB, RF, RB, LF) gives
backward the forward margins, but in the planner its change of order at a
direction change (B5 from a turn, the guard turning a walk backward) left
a foot on the ground for two extra swings, up to 56 mm forward, with
joints at 700°/s. It was dropped; the owner may want it back with a
proper change-over (16.6).

### 16.5 In the virtual body

`walkstudy.py compare` ([virtual body]): 8 s of walking after 3 s of
build-up; the roll's swing per cycle, the fastest roll and pitch rates and
the rate rms (the measures of 16.1); the error against the prediction; the
worst over the model errors (the centre of mass 3.1 mm back, 5 mm ahead,
3 mm right, the wide feet, the servos slower and faster). Three physics:
the virtual body's own (Physics), and the long-trot study's RockingPhysics
(§15.3), which needs the mass this far inside three feet before they hold
it (`inset_mm`): the study's 10 mm, and 3 mm.

| walk | speed | physics | roll swing per cycle | fastest roll | fastest pitch | rate rms | error rms (roll) | largest error | worst of the model errors | holds / catches / falls (all cases) |
|---|---|---|---|---|---|---|---|---|---|---|
| old | 80 | Physics | 3.51° | 55°/s | 32°/s | 21.2°/s | 1.79° | 3.7° | 4.3° | 1 / 0 / 0 |
| old | 80 | RockingPhysics, 10 mm | 5.68° | 67°/s | 55°/s | 35.5°/s | 2.19° | 4.0° | 4.9° | 0 / 0 / 0 |
| old | 80 | RockingPhysics, 3 mm | 3.74° | 54°/s | 62°/s | 28.4°/s | 1.96° | 3.6° | 3.9° | 1 / 0 / 0 |
| new | 58 | Physics | 1.38° | 14°/s | 6°/s | 4.9°/s | 0.49° | 0.7° | 1.9° | 0 / 0 / 0 |
| new | 58 | RockingPhysics, 10 mm | 5.87° | 80°/s | 46°/s | 28.6°/s | 1.38° | 4.6° | 4.6° | 0 / 0 / 0 |
| new | 58 | RockingPhysics, 3 mm | 1.25° | 14°/s | 7°/s | 6.2°/s | 0.32° | 0.6° | 3.1° | 0 / 0 / 0 |
| new | 73 | Physics | 1.00° | 14°/s | 7°/s | 5.5°/s | 0.30° | 0.5° | 2.2° | 0 / 0 / 0 |
| new | 73 | RockingPhysics, 10 mm | 4.06° | 58°/s | 65°/s | 24.7°/s | 0.88° | 2.2° | 4.4° | 0 / 0 / 0 |
| new | 73 | RockingPhysics, 3 mm | 1.00° | 14°/s | 8°/s | 6.0°/s | 0.25° | 0.5° | 2.6° | 0 / 0 / 0 |
| old | 32 | Physics | 2.40° | 51°/s | 31°/s | 17.1°/s | 0.97° | 1.6° | 3.6° | 0 / 0 / 0 |
| old | 32 | RockingPhysics, 10 mm | 5.35° | 72°/s | 62°/s | 34.5°/s | 2.16° | 4.2° | 4.7° | 0 / 0 / 0 |
| old | 32 | RockingPhysics, 3 mm | 2.60° | 44°/s | 63°/s | 28.1°/s | 2.36° | 3.6° | 4.1° | 0 / 0 / 0 |
| new | 23.2 | Physics | 2.03° | 22°/s | 10°/s | 7.5°/s | 0.73° | 1.1° | 3.3° | 0 / 0 / 0 |
| new | 23.2 | RockingPhysics, 10 mm | 5.91° | 64°/s | 33°/s | 26.9°/s | 1.66° | 3.2° | 5.2° | 0 / 0 / 0 |
| new | 23.2 | RockingPhysics, 3 mm | 4.07° | 55°/s | 64°/s | 17.6°/s | 1.11° | 2.6° | 4.6° | 0 / 0 / 0 |

**How to read it, honestly.** The physics disagree, and the answer turns
on one thing nobody has measured: how far inside three feet the weight
must be before the third foot carries it. RockingPhysics with 10 mm is the
closest of the three to the old walk's floor numbers (roll swing 5.7°
against the floor's 4.8, rate rms 35.5°/s against 36), and in it the new
walk rocks about as much as the old one (a roll swing of 5.9° at 58 mm/s
and 4.1° at 73, against 5.7°; its fastest roll 80 and 58°/s against 67;
the rate rms 20 to 30 % lower): with 10 mm every three-foot phase of any
walk faster than the crawl rocks on a diagonal. With 3 mm, or in Physics,
the new walk at 58 and 73 mm/s rocks 3 to 5 times less than the old one
(roll swing 1.0 to 1.4° against 3.5 to 3.7, fastest roll 14°/s against 54
to 55, rate rms 5 to 6°/s against 21 to 28). At its slowest level (23
mm/s) with 3 mm it rocks more than the old walk's slowest (4.1° against
2.6): the short stride there leaves the weight close to the edges longer. The
self-measurement leans to the softer end (half of its edge tests leaned
slowly instead of tipping, and its one timed tip was 6 times slower than
the model's), but that is a hint, not a measurement. What does not depend
on the physics: the evenly spaced footfalls, never two feet, half as many
steps, each nearly twice as long, and no fall, catch or gate hold in any
case (the old walk: one hold).

### 16.6 What changed for the rest of Kilo

- **Speeds.** The walk is slower (top 73 mm/s, was 97; default 58, was
  80). The trot covers 58 mm/s and up, so the ladder crawl 9-27, walk
  23-73, trot 58-202 has no gap.
- **Backward** works as before (B5 from standing since 2026-12-01; the distance guard's
  backing off at 40 mm/s), in the same order, but with less margin than
  the old walk (-4.1 mm against -2.5 at 40 mm/s; 16.4).
- **Turning in place** (A6 / C6 from standing after the walk) works; its
  margin is better than the old walk's (-2.6 mm against -4.1).
- **From a turn to straight** takes up to 1.6 s (was 0.7): the strides are
  longer and change 1 mm a tick.
- **To and from the trot** (A4 while walking, C4 while trotting): through
  the legs' way home (16.3), 1.5 to 2 s from the walk into the trot and 0.4 to 0.9 s from the trot into the walk, instead of under a second.
- **The quick stop** (B6, C7, the guard): the foot in the air comes down
  where it is and the feet stop sliding within 0.12 s, as before. In the
  virtual body (momentum on, from every fourth tick of a cycle, the stop as
  the C++ mind replans it, `stopsim.py`) the body is still 0.77 s after the stop is asked at 58 mm/s (median; worst 1.18 s) and 0.80 s at 72.5 (worst 1.22), having moved 7 to 8.5 mm (worst 13), the largest tilt 4.3°, no fall; all four feet are squared up and he stands after 1.3 to 1.5 s. That
  is slower than the old walk's 0.45 s because each leg then squares up in
  the walk's 240 ms beat and the body settles a few mm with each; the way
  it travels is no longer. The planned stop takes about 2 s.
- **The crawl** shares nothing with the walk but the planner: unchanged.
- **The guard** (docs/distance-guard.md) needs nothing new: its stopping
  distance for the walk (400 mm/s² deceleration) covers the planner's way
  (test_guard passes).

### 16.7 What is measured, what is not, and the floor test

- **Measured:** the old walk's rock and timing (16.1).
- **Model:** the margins (16.4), from a centre of mass that the first
  self-measurement puts 3 mm further back and feet it puts wider apart.
- **Measured on boot 16** (docs/walk-trial-results.md): the third foot
  does not hold the weight with the margin near 0 at the hand-over: the
  roll swing on the floor (4.9° at 58 mm/s, 4.3° at 72.5) is the one
  RockingPhysics with 10 mm predicted (5.9°, 4.1°), not the 1.0 to 1.4° of
  the other two physics.
- **Not measured:** whether
  the servos follow a 220 ms swing with its 6 to 8 mm lift; foot slip on a
  54 mm stride; how the walk looks.

The first floor try is docs/walk-trial.md: the walk on C4 at its levels,
with a side video. Its recording settles 16.5: `walkstudy.py floor` folds
the new walk's cycles by its own 48-tick cycle as it folds the old one's
(the same roll swing, fastest roll and rate rms), so the two walks can be
compared on the floor number for number.

### 16.8 The second version: the weight off the edge (2026-11-22)

The task: get his weight about 3 mm inside the three feet holding him up
(what the recordings and the self-measurement say he needs to stay level:
docs/movement-engine-results.md, docs/self-measurement-results.md),
judged with the measured centre of mass and feet as well as the model,
with RockingPhysics at 10 mm as the judge, without changing the walk's
character. `walkstudy.py second` makes the numbers below ([model] and
[virtual body]; nothing here has been tried on Kilo).

**Why the first version sat on the edge** [R]. With LF up he stands on
LB, RF, RB; with RB up (next) on LB, LF, RF. Both triangles share the
diagonal from LB to RF, and those two feet do not move between the two
swings. So his weight must be on RB's side of that line until LF lands
and on LF's side once RB lifts: it has to cross the line in the
four-foot time between the two swings (likewise from RF to LB across the
line LF to RB). The margin there is at most half of how far the weight
moves across the line in that time. In the first version that time was
20 ms (about 1 mm of walking), hence 0 to 0.6 mm at those two hand-overs
and about 6 mm elsewhere. The other two hand-overs (a back leg to the
front leg on the same side) change diagonal and have room to spare.
3 mm on both sides of the crossing needs the weight to move about 6 mm
across the line in the four-foot time: at 58 mm/s about 220 ms on four
feet at each crossing, which only the crawl has.

**What was tried** (about 9000 plans searched on the model, about 50
taken to the judges): the swing 8 to 11 ticks; the four-foot ticks split
unevenly between the two kinds of hand-over; a roll sway once a cycle
(amplitude and phase); a fore-aft sway twice a cycle; the front and back
feet's landing points moved separately.

- **The sway, re-examined.** The first version dropped it because it
  made things worse; that sway went through the planner's lean, which
  the walk's one-tick shifts could not carry. As a smooth roll once a
  cycle (the right side down while the left legs step) and a fore-aft
  shift twice a cycle (forward while a back leg steps, back while a front
  leg steps), together with more four-foot time at the crossings, it
  helps. More of it buys more margin but shows directly in the roll: a 3°
  roll sway with a 4 mm surge reached +3.3 mm by the model and +4.1 by
  the measured values, and rocked as much as the first version in the
  judges (5.4 to 5.9°). A 1.5° roll sway was best in RockingPhysics 10 mm
  (3.3 to 3.9°) but three times worse than 1° in the 3 mm physics. 1° was
  the balance.
- **The four-foot time where it is needed**: 3 ticks before each back
  leg's swing (the crossings), 1 before each front leg's, the swing 10
  ticks. An even split (2 and 2) rocked twice as much in the 3 mm
  physics. 6 and 0 with a 9-tick swing gave +5.8 mm, but footfalls 180
  and 300 ms apart (lateral couplets: another character) and joints at 480
  to 500°/s.
- **Moving the front and back feet's landings** apart or together: under
  0.5 mm and inconsistent; not used.

**The walk as built** (patterns.py `PATTERNS["walk"]`, C++
`kPatternTable[0]`; the planner's `_handover`, `_latch_swing`, `_sway`):

| | first version (boot 16) | second version |
|---|---|---|
| order | LB, LF, RB, RF | the same |
| cycle | 960 ms | the same |
| four feet before a back leg's swing / a front leg's | 20 / 20 ms | 60 / 20 ms (above 63 mm/s: 40 / 0) |
| swing | 220 ms | 200 ms; 220 above 63 mm/s and for a side stride over 48 mm (a steer's outer side): the footfalls stay where they are, the lift starts a tick earlier |
| footfalls | every 240 ms | 220 ms after a back foot, 260 after a front foot |
| sway | none | a roll of 1° (the right side down at its most at tick 9 of the cycle, late in LB's swing; the left side late in RB's) and a fore-aft shift of 3 mm (the body ahead of its feet early in each back leg's swing), scaled with the stride: none standing, stopping or turning in place; the fore-aft one smaller below the default speed |
| backward | | the first version's walk (a 220 ms swing, every 240 ms, no sway): with the second version's timing the slowest backward walk with the servos' pure 140 ms delay went past the virtual-body test's 6° |
| speeds | 11 to 73 mm/s, default 58 | the same; the remote's levels unchanged |
| fastest joint | 436°/s | 452°/s; 471 backward steering at the full (the body's slew limit is 500) |

Forward: the plan's least margin with a leg up, and the three judges
(roll swing per cycle / fastest roll °/s / roll and pitch rate rms °/s;
8 s of walking; "measured": the centre of mass 3.1 mm back and the feet
132 mm long in the virtual body, the plan still made on the model):

| speed | walk | least margin, model | measured | RockingPhysics 10 mm | RP 10 mm, measured | RP 3 mm, measured |
|---|---|---|---|---|---|---|
| 23.2 | first | -0.1 | -0.9 | 5.9° / 64 / 27 | 7.4° / 83 / 32 | 4.2° / 45 / 17 |
| 23.2 | second | +0.4 | -0.1 | 6.1° / 71 / 30 | 6.1° / 80 / 27 | 2.7° / 49 / 13 |
| 40.6 | first | +0.4 | -0.5 | 6.1° / 62 / 29 | 6.4° / 67 / 30 | 4.4° / 62 / 18 |
| 40.6 | second | +1.1 | +0.4 | 4.9° / 92 / 25 | 6.0° / 95 / 29 | 0.7° / 6 / 5 |
| 55 | first | +0.4 | -0.2 | 6.3° / 94 / 30 | 6.0° / 80 / 30 | 5.2° / 48 / 19 |
| 55 | second | +1.5 | +0.8 | 4.2° / 98 / 24 | 3.8° / 74 / 22 | 0.8° / 8 / 5 |
| 58 | first | +0.4 | -0.5 | 5.9° / 80 / 29 | 6.0° / 78 / 29 | 5.4° / 44 / 18 |
| 58 | second | +1.5 | +1.0 | 3.6° / 106 / 23 | 4.1° / 98 / 23 | 1.1° / 6 / 6 |
| 61 | first | +0.6 | -0.2 | 6.4° / 104 / 30 | 6.8° / 85 / 32 | 5.4° / 48 / 18 |
| 61 | second | +1.8 | +1.3 | 3.3° / 101 / 21 | 6.5° / 90 / 30 | 1.0° / 8 / 6 |
| 66.7 | first | +0.4 | -0.0 | 6.4° / 84 / 28 | 6.4° / 90 / 30 | 4.4° / 53 / 16 |
| 66.7 | second | +1.5 | +0.6 | 3.2° / 87 / 22 | 4.3° / 99 / 23 | 1.2° / 10 / 6 |
| 72.5 | first | +0.6 | -0.3 | 3.3° / 58 / 22 | 4.2° / 83 / 24 | 4.5° / 52 / 18 |
| 72.5 | second | +1.6 | +0.9 | 3.0° / 79 / 20 | 3.8° / 80 / 22 | 1.2° / 11 / 7 |

Backward is unchanged (the first version's): least margin -2.6 mm at
23 mm/s, -4.1 at the distance guard's 40, -5.7 at 58, -6.7 at 73 (the
measured values 0.3 to 0.6 mm worse). A forward sway backward bought
about 1 mm there but failed the servo-delay case above.

**How to read it** [R]:

- **The margin.** By the model +1.1 to +1.8 mm from 40 mm/s up (+0.4 at
  the slowest level), by the measured values +0.4 to +1.3 (-0.1 at the
  slowest): from on the edge to 1 to 2 mm inside, **not the 3 mm
  asked**. 3 mm needs either the bigger sway (which rocks as much as
  before) or lateral couplets (another rhythm). The design does not
  depend on which centre of mass is right: it gains about 1 mm with
  either, so nothing in it needs the model changed.
- **RockingPhysics 10 mm** (the judge): the roll swing per cycle drops
  from 5.9-6.4° to 3.2-4.9° between 40 and 67 mm/s (58: 5.9 to 3.6), and
  the rate rms from 28-30 to 21-25°/s; at the slowest level no better
  (5.9 to 6.1°). **Its fastest roll got worse** at most levels (58: 80 to
  106°/s; 40.6: 62 to 92). In this physics a three-foot phase never holds
  (it needs the weight 10 mm inside), so the body rocks on a diagonal all
  the time and its fastest roll is a one-tick event that varies by ±20°/s
  between neighbouring speeds (55, 58, 61) in either version.
- **RockingPhysics 3 mm with the measured centre of mass** reproduces
  boot 16's floor run better than the judge does: for the first version
  5.4° / 44 / 18 at 58 mm/s and 4.5 / 52 / 18 at 72.5, against the
  floor's 4.9 / 41 / 21 and 4.3 / 47 / 21 (RockingPhysics 10 mm: 5.9 /
  80 / 29 and 3.3 / 58 / 22). That is "3 mm needed, -0.5 mm there" (the
  recordings and the self-measurement) in one simulator. In it the second
  version rocks 0.7 to 1.2° from 40 mm/s up, 4 to 5 times less, its
  fastest roll 6 to 11°/s; at 23 mm/s 2.7°. One match on two speeds, not
  a validation.
- **What is visible**: the roll sway alone is 2° from side to side, the
  fore-aft sway 6 mm, the body's speed over the ground varying by about
  ±35 mm/s twice a cycle at the default speed (less below it). That is
  the part of the character that changed; if the owner sees a surge,
  `sway_dx_mm` is the number to halve.

### 16.9 The left drift (boot 16)

The owner: "I feel like maybe the walk was going slightly left. I
pressed right and he was then going straight."

**What the gyro says** (`walkstudy.py drift`, [measured]). TELEMETRY's
`rate_yaw` is the raw gyro about the body's up axis (+ = the nose
turning left). Less its resting offset (boot 16: -0.56 to -0.60°/s from
his still ticks; about -0.6 since boot 14, about -0.06 before), over the
straight stretches after their first second:

| walk | speed | steer | seconds | heading |
|---|---|---|---|---|
| boot 16, this walk | 58 | none | 3.1 | +6.1°: **2.0°/s to the left** (1.7 to 2.5° each cycle) |
| boot 16, this walk | 72.5 | none | 2.9 | +10.5°: **3.6°/s to the left** (3.6 and 4.0° each cycle) |
| boot 16, this walk | 72.5 | C6 once (-0.25) | 7.1 | -4.4°: 0.6°/s to the right |
| boot 16, this walk | 23.2 | none | 1.4 | +1.2°/s (one cycle) |
| the old walk (boots 6 to 11) | 80 | none | 1.5 to 3.2 each | -0.5 to +0.4°/s (5 stretches) |
| the old walk (boot 8) | 80 | -0.25 | 5.8 | 12.9°/s to the right |
| the trots (boots 2 to 14) | 144 to 200 | none | | -3.6 to +2.0°/s, no steady side |

So the left turn is real, steady (every cycle), grows with the stride,
and came with the new walk: the old walk went straight to within half a
degree a second on the same robot. One C6 press (steer -0.25) more than
cancelled it at 72.5 mm/s, as the owner saw. Steering is weaker in this
walk than in the old one (-0.25 moved the heading by 4°/s here, 12 in
the old walk).

What the IMU can and cannot tell [R]: the gyro sees how fast the heading
turns, to about ±0.05°/s (the spread of its resting offset) and within
about 20 % in scale (its roll rate against the attitude's change: slope
0.8, correlation 0.96); the body's tilt (±3°) adds under 0.06°/s. It
cannot see the heading itself (no compass: integrating drifts a few
degrees a minute), a sideways slide without a turn, or how far he
walked (the feet may slip). "2°/s" is "about 35° a metre" only if he
walked his commanded 58 mm/s.

**Where in the cycle** [measured, the boot-16 walk folded by its 48-tick
cycle, a one-off analysis of the same recording]: the heading turns left
mostly from the left front foot's landing to the right back foot's lift
(+2.6° at 58 mm/s, +4.8° at 72.5) and right from the right front foot's
landing to the left back foot's lift (-2.4°, -2.7°); the back legs'
quarters add little. The two front quarters should cancel; the left one
is larger. The roll at the same moments: 3.0° left side down in the left
front leg's swing, 1.6 to 1.9° right side down in the right front leg's.
He drops further onto his left front corner than onto his right one, and
the turn comes as he rolls back off it.

**The candidates:**

- **The sequence** [R]: not it. LB, LF, RB, RF mirrored left for right
  is RB, RF, LB, LF: the same sequence half a cycle later. Every left
  foot's stride, timing and landing equal its right partner's half a
  cycle later (the second version's sway and timing too). A cycle
  starting on the left gives at most a one-off turn while the strides
  build up, not 2 to 4° every cycle.
- **A sideways centre of mass** [measured]: not it. The self-measurement
  puts it 0.7 ± 0.6 mm to the right, which would turn him the other way.
- **The 0.3° IMU roll offset feeding the board's balance correction**
  [measured]: not it. While walking the board corrects only the
  difference from the plan's prediction less the steady offset the
  walker learns (boot 16: 1.5° of roll); its roll correction averaged
  0.02°. The owner's spirit level (boot 17) says the sensor itself sits
  3.4° nose down on the frame: the attitude the board sees is tilted,
  and the walker's learned offset takes that out the same way.
- **Unequal slip from the rolling** [inferred]: the mechanism, not the
  cause. The turn comes with the roll back off a front corner, so the
  side that drops further turns him further.
- **The robot's left side** [measured; the likely cause]: in every
  recorded gait he rolls further toward his left front corner than his
  right when that leg lifts, beyond the plan: the crawl (whose lean keeps
  the weight 14 mm inside) +2.5 to +3.2° with LF up against -0.1 to -0.7
  with RF up (boots 11 and 14); this walk +1.6 against -0.7. In the
  self-measurement, lifting LF leaned him 1.8° at once (1.5° of it to the
  left), lifting RF 0.1°. On boot 17 the rear-up tipped him left twice,
  "the left leg didn't keep up with the right". The old walk lifted LF
  together with RB, which hid this; this walk lifts LF alone with its
  weight near the edge.

**So: the robot's, not the gait's.** Nothing in the gait was changed for
it. What would fix it: a check of the left legs, the left front first:
their calibration (the joint zeros: docs/calibration.md, `kilo cal`) and
whether a servo gives or lags under load (a lifted-foot test per leg).
The second version should turn him less anyway, since his weight is
further from the edge when LF lifts [inferred: the simulators have no
yaw].

**A steering trim**, measured live and kept as a named correction of the
robot in the model, is built as the heading hold (§17, 2026-12-01),
after boot 19 showed the engine's gaits turning left too.

## 17. Walking straight: the heading hold (2026-12-01)

The owner after boot 19, the engine's first floor run: "The walk, crawl
and trot all drift heavily left. [...] But the movements of those gaits
look REALLY good! Just need some tuning." What the recordings say is in
[walk-trial-results.md](walk-trial-results.md), "Boot 19"; in short:

- the walk turned left 6.1 and 7.3°/s at 58 mm/s (about 105 to 125° a
  metre), the crawl 1.3 to 2.1°/s at 22 mm/s (60 to 95° a metre), the
  trot -0.2 and +3.2°/s at 144 mm/s;
- the poses the mind sent are left-right equal (strides, heights and
  timing within a millimetre): no bug in the engine;
- he turns in the left front foot's quarter of the cycle, as he tips onto
  that corner further than the plan said (3.4 to 4° in the walk, 5 to 7°
  in the crawl, against 1 to 3° onto the right front): boot 16's
  mechanism (§16.9), most likely his left legs giving more under load;
- the walk turns about as walk v2 did; the crawl two to three times as
  much as the old crawl, because the engine's crawl leans less (8 mm
  inside its feet, ±6° of roll, against 13 to 16 mm and ±12 to 14°).

The model cannot yet say how each leg gives (docs/model-fit-results.md),
so the plan cannot lean against it. What the mind can do, whatever the
cause, is notice the turn and steer against it: the gyro sees every
degree.

### 17.1 How the hold works

Words first: the **heading** is the direction his nose points; the
**gyro** is the sensor on the board that measures how fast he turns
(TELEMETRY's `rate_yaw`); a **steer** makes one side's steps longer
than the other's, which bends the walk (the remote's A6 and C6 do it);
the **trim** is a steer the mind adds by itself.

1. **The gyro's offset.** Standing perfectly still, the gyro still reads
   a small turn, and that reading wanders (boot 19: -0.75°/s just after
   power-on, +0.19°/s four minutes later). Whenever he is still between
   walks (his pitch and roll rates under 2°/s), the mind learns that
   offset, the latest seconds counting most, and takes it off every
   reading. A walk starts after 0.6 s of standing (the walk's setup), so
   the offset is fresh.
2. **The heading.** While he walks, every TELEMETRY (50 a second) adds
   its turn to the heading; the heading he started with is the one he
   holds.
3. **The trim.** The further he has turned from that heading, the more
   the mind lengthens the steps on the side he is turning toward and
   shortens the other side's, the same way a steer does (the strides
   become `stride × (1 ∓ trim)`). The trim has two parts: one for how far
   he is off now, and one that grows as long as he stays off: that second
   part is the **learned trim**, the steer that walks him straight.
4. **Slow on purpose.** The hold settles over about two of the walk's
   cycles (2 s; the crawl's slower cycle a little more); the board's own
   balance correction acts within 0.1 s, so the two never fight. The
   heading wobbles each cycle (each foot turns him a little, the next
   one back), so the hold looks at it smoothed over half a cycle. How
   much a steer turns him comes from the model: on the floor a steer
   turns him 0.13 of what it would turn two wheels his feet apart
   (`[model.travel] steer_turn_frac`, from boots 16 and 18).
5. **Bounded.** The trim never goes past 0.6 (the remote's own steering
   goes to 1), and the longer stride never past the gait's longest
   (the trot's at its fast swing). If something turns him by more than
   20° (a hand, a bump), the hold follows rather than swinging him back.
6. **Steering.** A6 or C6 while walking: the hold lets go (the learned
   turn stays steered off, so the steering itself is even), and when
   the walk is straight again (the other key back to no steer), the
   heading he has then is the one he holds. Marching and stopping: no
   hold.
7. **Turning in place** (A6, C6 from standing; since 2026-12-03). The
   same loop, with the held heading moving at the rate the plan says:
   the model's `[model.travel] *_turn_frac` of what two wheels his feet
   apart would turn for the sides' push (the walk at 58 mm/s: 0.20 of
   76 deg/s, 15.2 deg/s; the trot at 144: 0.145 of 189, 27.4 deg/s), as
   far as the strides have come to it. The trim bends the turn's strides
   the same way it bends a straight walk's (+ turns more to the left),
   so a left turn that runs ahead of the plan and a right turn that
   lags it both get the same trim to the right: boots 21 and 24 turned
   +18 deg/s left and -12 right where the plan is 15, an own turn of +3
   deg/s to the left (`*_turn_yaw_dps`), learned and steered off apart
   from walking straight's.
8. **What it reports.** At the end of every walk the mind's log has a line
   `walk heading: walk turning turned 362.3 deg, held 21 s at 15.10 deg/s
   (plan 15.19); trim -0.21, own 3.15 (model 3.20); gyro offset -0.33`
   (the own turn in deg/s; `straight` and `plan 0.00` walking straight; the
   rate is the mean after the hold's first 3 s), and the
   walk's recording a `heading` mark with the same numbers
   (`walkstudy.py drift` lists them; the boot check `python -m kilo.logs
   boot` prints them per walk). If the trim reaches its bound, a warning
   says so: he turns more than the hold may correct.

The code: `kernel/mind/engine/heading.h` (the hold and the offset),
`Solver::set_trim` (engine/solve.h), the walker's glue
(engine/walker.cpp).

### 17.2 The learned turn is a measurement, and where it lives

What the hold learns is the robot's own left-right difference, measured
every walk, as the gait's **own turn** in degrees a second (+ left):
what he turns that his strides do not ask for. The trim that steers it
off is that turn over what a steer turns at the walk's speed. Until
2026-12-03 it was learned as the trim itself (`walk_steer_trim` -0.23);
the floor then showed the trim the walk needs grows as the speed falls
(-0.22 at 72.5 mm/s, -0.24 at 58, past the 0.6 bound at 23.2: boots 20,
21, 24), the same deg/s at every speed, so a walk at the slowest level
started from a trim a third of what it needed and drifted left. It
lives in the one model, `protocol/spec.toml` `[model.travel]`, as
`walk_yaw_dps`, `trot_yaw_dps`, `crawl_yaw_dps` walking straight and
`*_turn_yaw_dps` turning in place, beside `*_turn_frac` (beside how far
the body goes for its push, the same table: how his steps carry him
over the floor). The mind remembers each gait's learned turn, straight
and turning, from walk to walk until it is restarted, so the second
walk of a boot starts straight; once two or three walks on the floor
agree, write the number into the spec (and `python3 protocol/gen.py;
python3 protocol/vendor.py`), and every boot starts from it.

Walking straight the learned turn is read through the model's steer
gain (`steer_turn_frac`), so it is only as right as that gain; the
trim it gives is right at every speed whatever the gain. Boot 19's
gyro, before the hold, says the gain is about 0.31, not 0.13
(walk-trial-results.md, "Boot 24").

If the learned trim moves from day to day, or grows, that is the leg
itself changing (a servo wearing, a loose horn): worth a look at the
left legs (§16.9's check).

### 17.3 In the virtual body [simulation only]

The virtual body did not turn at all until now. For the hold's tests it
can (`kilo.vbody.physics`, `turn_frac` and `grip`): each foot's push
moves its side as far as its grip says, and the body turns
steer_turn_frac of what two wheels would. This is **not** how Kilo turns
on the floor (he turns as he tips onto his left front corner); it is
only a body whose two sides travel differently, which is all the hold
needs to be tested against. The study: the kernel's own engine with the
hold (`engine-judge --hold`), the judge's physics (the legs giving as
the model says, the left legs 1.6 times as soft), the board's balance
loop on, the left feet's push carrying 0.4 of the right's, the gyro fed
back three ticks late as on Kilo (`PYTHONPATH=mind python
mind/tests/test_heading.py`), the last 9 s of 20:

| gait | speed | hold | turn (°/s) | turned in 20 s | roll / pitch swing a cycle | largest tilt | error rms pitch / roll | least margin (plan) | trim (learned) |
|---|---|---|---|---|---|---|---|---|---|
| walk | 58 | off | +2.78 | +53° | 0.72 / 1.05° | 0.7° | 0.34 / 0.54° | 3.4 mm | 0 |
| walk | 58 | on | +0.07 | 0° | 0.76 / 1.22° | 1.4° | 0.35 / 0.61° | 3.4 mm | -0.43 (-0.43) |
| walk | 72.5 | off | +3.25 | +64° | 0.92 / 0.92° | 0.9° | 0.33 / 0.56° | 2.6 mm | 0 |
| walk | 72.5 | on | -0.04 | 0° | 1.08 / 1.22° | 1.7° | 0.36 / 0.63° | 3.1 mm | -0.41 (-0.43) |
| trot | 144 | off | +4.57 | +90° | 2.10 / 0.83° | 1.5° | 0.33 / 0.72° | (two feet) | 0 |
| trot | 144 | on | -0.42 | -1° | 2.30 / 0.99° | 1.9° | 0.42 / 0.98° | (two feet) | -0.43 (-0.48) |
| crawl | 22.2 | off | +1.28 | +24° | 9.44 / 1.51° | 5.1° | 0.42 / 0.64° | 7.2 mm | 0 |
| crawl | 22.2 | on | -0.24 | -1° | 10.52 / 1.86° | 6.6° | 0.48 / 0.79° | 7.3 mm | -0.35 (-0.50) |

Read:

- The hold takes the turn to within a quarter of a degree a second in
  the walk and the crawl and half a degree in the trot (which is still
  settling at 20 s), and keeps the heading he started with within a
  degree or two.
- The weight target is kept: the plan's least margin is the same with
  and without (the solver plans the trimmed feet like any other).
- What the bent steps cost: the walk rocks 0.05 to 0.3° more a cycle,
  the crawl about 1° more (its roll swing 10.5° against 9.4°, its
  largest tilt 6.6° against 5.1°), the trot's prediction error 0.25°
  more. That is the price of a 0.4 to 0.5 steer on this made-up body;
  on Kilo it is whatever steer straightens him. The larger tilt with the
  hold is a lean the engine plans for the bent strides (the walk at 58:
  the plan's roll +0.7° on average, up to 2.0°; legs alike, it still
  leans 0.8°), not an error: the mean error against the plan is the same
  with and without the hold.
- The tests (`mind/tests/test_heading.py`, 11 cases) also check: the
  same body mirrored learns the trim the other way; a steer of 4 s turns
  him and he then holds the new heading; a walk starting from a learned
  trim goes straight from its first step; a hold whose model of the
  steering is wrong by half or by double still settles; a gyro offset
  nobody took off curves him by just that offset (why the offset is
  learned). `kernel/host/tests/test_engine.cpp` and `test_walker.cpp`
  check the bounds and the walker's glue.

### 17.4 What the owner should see, and what is not known

**On the floor** (not yet tried): C4, B4 and A4 go straight, or nearly:
within the first two or three steps he may curve a little left, then he
straightens and keeps the heading he started with. With his left side
as it is, the walk will probably need a trim near the bound (boot 19's
6 to 7°/s against the 0.13 the model says a steer turns him: about
-0.5): his right-side steps then visibly shorter than the left's. The
end-of-walk log line says how much. A6 and C6 steer as before; when the
steer is taken back, he walks straight in the new direction.

**Not known:**

- How strongly a steer turns him in the engine's gaits (0.13 is from the
  old walks); if it is much weaker, the trim reaches its bound and he
  still turns a little (the log warns).
- Whether shorter right steps change the tip onto the left front corner
  for better or worse (the simulators have no tip-and-turn).
- The cause itself: a left leg that gives. Measuring each leg's give
  (docs/movement-engine.md, "Each servo") and planning the weight with
  it would straighten him at the source; the hold would then learn a
  smaller trim.
