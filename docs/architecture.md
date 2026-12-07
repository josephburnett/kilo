# Kilo architecture: body firmware and mind software

This is the design for rebuilding the firmware and control software of Kilo,
a Petoi Nybble on a NyBoard V1_2 with a Raspberry Pi 2 Model B as its mind, mounted on the NyBoard's socket. The mind was first a Python package on Raspberry Pi OS; since November 2026 it is a bare-metal C++ kernel (`docs/fast-boot.md`, `kernel/`), and the Python package is the laptop's `kilo` command and the reference the kernel is tested against (§5).

**Status:** revised draft for implementation, 2026-10-10.

**Ground truth:** `OpenCat.ino` and `src/` on branch `mega` at 684d0eb (the
legacy firmware, deleted from the tree on 2026-11-20 except the headers in
`legacy/` that tests read; git history has the rest), plus
`docs/raspberry-pi.md`. Numbers marked **(est.)** are estimates. All other
numbers were read from the code or measured on that commit. Compiling it with
`arduino-cli -b arduino:avr:uno` gives 32016 B of flash and 1620 B of globals.

**Units:**

| Name | Meaning | Type |
|---|---|---|
| `a16` | angle in 1/16 degree | `int16_t`, ±2047.9° |
| `q2` | length in 1/4 mm | `int16_t` |
| `Qn` | fixed point with n fractional bits | stated at each use |
| tick | one 20 ms motor-loop period (50 Hz) | |
| count | one PCA9685 step, 1/4096 of the PWM period (≈1 µs) | |

All multi-byte protocol fields are little-endian. Appendices B to H hold the
derivations, the archaeology of the legacy firmware, the full byte tables,
operations notes and test tables. The main body links to them.

---

## Decisions at a glance

| Topic | Decision | § |
|---|---|---|
| Split | BODY = new NyBoard firmware (real-time, reflexes); MIND = the C++ kernel on the Pi (goals, gait planning, personality). The Pi is always onboard. | 2 |
| Tick | 50 Hz, polled against a fixed `micros()` deadline. Nothing blocks. | 3a |
| Libraries | Custom UART, polled I2C, PCA9685 and DMP drivers. No HardwareSerial, Wire, I2Cdev, Print or `pulseIn`. Integer maths; float is a sanctioned fallback for IK only. | 3 |
| Ultrasonic | Echo timed by a pin-change ISR on D6. 80 ms cadence, 25 ms cap. | 3a |
| Reset cause | RAM record at a fixed address (top of RAM): magic plus a tick-alive canary, because optiboot clears `MCUSR`. | 3a |
| Calibration | Imported from the legacy EEPROM's per-robot values. New A/B 128 B slots at 704..959. The legacy layout is never written. | 3b |
| Arbitration | Owners REFLEX > STREAM > IDLE per joint, a 200 ms crossfade out of STREAM and REFLEX, then head and balance layers, then limits and slew. | 3c |
| Stale goals | A goal epoch byte. Reflex takeovers and watchdog trips bump it, and goals carrying an old epoch are refused. | 3c, 4 |
| Movement | The mind moves the joints through one stream of poses, `POSE`: each key is the pose to reach by a given body tick (a foot or two joint angles per leg, the head, the attitude the mind predicts, which feet are on the ground). The body queues 5 keys and moves from where it is toward the next one, reaching it exactly on its tick (in a straight line or along a cosine), through a per-leg planar 2-link IK (fixed point) and the safety slew; it holds, then settles, if the stream stops. A walk sends a key every tick, 3 ticks (60 ms) ahead; a trick one key per keyframe. Protocol 3.0 (2026-11-22). | 3d |
| Movement | One path for every move (§2 "One path"): an intent or a trick becomes an engine goal; the movement engine makes the move from the one body model when it is asked, predicts the attitude of every pose and the servos' load, refuses what tips him or overloads a servo, and streams the poses as `POSE` keys with the predicted attitude; the body reports measured against that reference, always; the mind holds a move whose error grows and stops one that leaves the band. No recorded tricks; the body stores none. | 2, 3e, 5 |
| Balance | `corr = −(Kp·e + Kd·rate)` at 50 Hz. Geometric (through IK) for a stream of feet and STANCE, legacy joint gains for joint-space owners (IDLE SIT and STAND, and a stream of joint angles while its next key asks for balance). Under a stream the reference is the mind's predicted attitude; under a stream of feet the corrections go through the feet on the ground and are held while any foot is up. | 3f |
| Attitude | Integer pitch/roll from the DMP quaternion, keeping the legacy pitch reflection. The DMP is dropped in P5. | 3f |
| Fall | 75° on 6 consecutive samples (120 ms) trips it: epoch bump, REFLEX holds the pose, `FELL`; once still, REST, `LYING`, LIMP 2 s later. The body does not get up by itself: getting up is the mind's, a `POSE` stream with `FALL_OK` (owner's decision 2026-11-22). | 3g |
| Head | `SET_HEAD` holds pan/tilt/tail slew-limited while IDLE owns them (a stream whose keys set a head joint wins), without balance corrections; released by mode 0, 2 s without a refresh or an epoch bump. | 3c |
| Watchdog | Armed by the first valid frame from the Pi. Two stages: stop motion at 0.5 s, REST at 1.5 s, LIMP 10 s later. | 3g |
| Protocol | COBS + CRC-16/CCITT-FALSE at 250000 baud. Goals unacked and refreshed at 5 Hz; queries answered by their data reply; other commands acked and de-duplicated. | 4 |
| IR remote | **Relayed** (owner's request, 2026-10-11; was dropped). Received on the body: NEC decoded on D4 from a pin-change interrupt shared with the ultrasonic, no library (≈450 B flash, 17 B RAM); relayed as `EVENT IR_KEY`; mapped to actions on the mind (kernel/mind/remote). | 3a, 4, 5 |
| Buzzer | **Kept, Pi-driven.** A `BEEP` note queue plus built-in reflex chirps. ISR-toggled on D5. | 3a, 4 |
| Tricks | The original Nybble's 22 behaviours, played from its own file by the engine (docs/tricks.md), and the engine's own designed moves: the paw wash, the stretch, the pee, the rear-up, the get-up. Athletic tricks (backflip, roll, jump) are not ported. | 5 |
| Behaviour | An in-house behaviour tree under a utility selector over drives, ticked at 10 Hz. | 5 |
| Testing | Host g++ tests with sanitizers, a virtual body (Python, cross-checked against the C dispatch) and one built from the C core, a size/symbol harness, and a HIL checklist. Planned, not done: the same tests under simavr. | 6 |

---

## 1. Goals and non-goals

**Goals**

1. A companion with personality. Kilo explores, reacts to people and
   obstacles, rests when tired or low on battery, and expresses mood with eyes,
   head, tail, tricks and sounds. The personality lives on the Pi.
2. A platform for learning control. The body has a fixed-rate loop, an explicit
   owner model, a gait planned on the mind and played through real IK, and
   a tunable balance controller. Every parameter can be changed live, and the state can be logged
   at 50 Hz.
3. Safety stays on the body. Falls, low battery, joint limits and a lost Pi are
   handled within one tick, with no Pi involvement.
4. Verifiable by construction. Firmware logic is plain C++ that runs on a
   desktop. There is one protocol specification with cross-language test
   vectors. Size and symbols are checked on every build.

**Non-goals**

- Compatibility with Petoi's token protocol, the mobile app, `serialMaster`, or
  the setup sketch.
- Skill storage on the body. Tricks live on the Pi and reach the body as
  poses to assume (3d, 3e).
- Behaviour on the body. No random mind, task queue, ultrasonic reactions or
  eye effects.
- Gaits on the body (legacy tables or a generator). The mind plans the steps and streams them (3d).
- Vision on the NyBoard, or anything beyond classical computer vision on the
  Pi 2.
- 12-DoF support. Joints 3 to 7 keep their indices but are never driven.

---

## 2. System overview

```
             +------------------- Raspberry Pi 2 B ("MIND", C++ bare-metal kernel on Circle) ----------+
             |  perception   behaviour tree + drives   intents   movement engine + predictor   IR remote map  |
             |  flight recorder   host channel to the laptop (`kilo --host`)   body flasher (STK500v1) |
             |                         link/serial_link  (PL011 on GPIO14/15, 250000 8N1)              |
             +---------------------------------------|---------------------------------------------+
                  goals (+epoch): posture, head, body  | pose, eyes, beeps; POSE keys (50 Hz walking); params
                  telemetry 25-50 Hz, events, acks     |                           GPIO4 -> RESET (flashing only)
             +---------------------------------------|---------------------------------------------+
             |                        NyBoard V1_2, ATmega328P @ 16 MHz ("BODY", C++)                 |
             |  UART/COBS/CRC  ->  goal registers  ->  50 Hz tick:                                   |
             |   IMU (DMP) -> reflexes -> owners {REFLEX > STREAM > IDLE} -> crossfade                |
             |   -> head layer -> balance layer -> limits + slew -> angle->counts -> PCA9685 (I2C)    |
             |  side work: ultrasonic (pin-change ISR), battery ADC, eyes (WS2812), buzzer, EEPROM     |
             +-----------------------------------------------------------------------------------------+
                 I2C 400 kHz: PCA9685 (0x40), MPU6050 (0x68), [I2C EEPROM 0x54, unused]
```

**What runs where**

| Function | Where | Why |
|---|---|---|
| Servo PWM | PCA9685 | Autonomous. It holds the last pose while the AVR resets. |
| 50 Hz loop, the POSE stream's interpolation + IK, arbitration, balance | Body | Needs deterministic timing and a few ms from IMU to servo. Linux on a Pi 2 gives neither. |
| Reflexes (fall, battery, limits, link watchdog) | Body | Must work while the Pi hangs, reboots or is absent. |
| Ultrasonic ranging | Body | Needs µs echo timing. Only the range goes to the Pi. |
| Eyes, buzzer | Body executes, Pi decides | Simple actuators. The body adds its own reflex chirps. |
| Gait planning (every step and the body's lean, from a model of the body), tricks, perception, personality, logging, flashing, calibration UI | Mind | Needs storage and CPU. The plan needs the whole body's mass model and replanning from the measured error (3d, 3f). |

**Latency**

| Path | Latency |
|---|---|
| IMU sample → PCA9685 write | ≈4 ms within the tick, plus ≤10 ms DMP sample age **(est.)** |
| Pi goal → applied | ≤2.6 ms on the wire + ≤20 ms tick phase |
| Body state → mind | ≤20 ms + 1.3 ms wire + the main loop's pass (a few ms) **(est.)** |
| Camera percept → head motion | 150-350 ms **(est.)**. Servo mechanics (≈100-150 ms per 60°) usually dominate. |

Rule: anything that must react within about 100 ms runs on the body.

### One path for every movement

Every move goes the same way, top to bottom (docs/movement-engine.md "How
every move goes now" has the detail):

1. **Intent**: a remote key, the behaviour tree, the random mode, the
   distance guard or the laptop asks for a state ("be sitting") or a move
   ("sniff", "walk at 40 mm/s").
2. **Engine goal**: the mind's movement engine (`kernel/mind/engine/`) makes
   the move from the one body model (`protocol/spec.toml [model]`) when it
   is asked: a posture move, a walk, a trick, the get-up.
3. **Predicted poses**: the predictor follows the move on the model and
   gives every pose the attitude the tilt sensor should read there, and the
   whole move its servo load; a move that tips him or overloads a servo is
   refused before anything moves.
4. **Board**: the poses go out as `POSE` keys, each with its time and its
   predicted attitude; the body reaches them by itself, balancing against
   that attitude.
5. **Error stream**: every TELEMETRY carries the measured attitude and the
   reference: the key's prediction in a stream, the model's attitude for
   the posture the body holds otherwise (`[[postures]]` in the spec).
6. **Mind**: the player compares each reading with the predicted path: a
   growing error holds the move until it settles, one past the band stops
   it (OFF BALANCE) and streams him back; every move's log line, the
   session summary and the flight recorder say how far off the model it got.

The body moves on its own only in its own states (the fall reflex, LIMP,
waking from LIMP, a posture from UNKNOWN, CALIB, STANCE, the link
watchdog), listed with why in docs/movement-engine.md; it reports the
model's reference there too, or 0 where there is none (fallen, limp).

### Who may ask for what, and what happens when two ask

Since 2026-12-06 (the owner, after boot 27: "When I push a button that's
what I want to happen"): **a person's key press always does what the key
says, whatever mode he is in, or he gives the refused signal and the log
says why. Never silence.** Who asks, and in what order they win:

| Who asks | What | Through |
|---|---|---|
| A person's key (the remote) | a posture, a walk, a turn, a speed, a trick, the random mode, the get-up, freeze | `remote/remote.h`: the key's table entry is the request; postures go to the intent (`Mind::posture`), tricks are made on the model by the remote and played by the trick player, walks by the walker |
| The laptop | a posture (`POSTURE`), one of the original's tricks (`TRICK`) | the same: `Mind::posture`, and the trick as a key would ask (`RemoteControl::laptop_trick`); every request has its RESULT |
| The distance guard | stop a walk, back off, sit, look, lean back | its own safety reactions (`guard/guard.h`), postures through `Mind::posture` |
| The behaviour runner and the alive layer | postures, looks, their tricks, the small idle moves | postures through `Mind::posture`, moves through the trick player, each predicted on the model first |
| Automatic righting | the get-up | the intent "be standing" (`Mind::right_him`), as B1 |

**Priorities: a person's key > the guard's safety reaction > the behaviour
and the idle moves.**

- A key while the random mode runs: A5 asks for one of its tricks; a trick
  key (rows 2, 3, A1) plays its trick, the runner's tree and the alive
  layer hold off while it is under way, and the random mode goes on after
  it; every other key ends the random mode and does its own action (B6
  stands, a walk key walks).
- A key while an idle move plays (standing or sitting): the move stops back
  to its posture over a few ticks and the key acts.
- A trick key while a trick plays: the same trick's key changes nothing (one
  press, one action); another trick's key brings the playing one down by its
  safe landing and plays the new one. B6 and C7 are the stop keys; A7 and a
  walk key stop a trick too.
- Deliberate locks refuse with the signal, never silently: C7's freeze (only
  B6 and A7 act), a laptop holding the body (every key). The
  self-measurement is stopped by any key, which then does its own action.
- The model and the battery: a move the model says tips him, or that needs
  more battery than he has at rest, is refused (purple, or orange for the
  battery). A trick or a walk while he lies on a side or his back is
  refused; B6 and B1 get him up.
- **Where the guard wins over a key**: a key that would walk him forward
  into something ahead is refused (the refused signal, "distance guard" in
  the log); turning, backing up and B6 go through. Nothing else of a key's
  is overridden by the guard; while a key's trick plays the guard waits.
- The behaviour and the idle moves never refuse a person: they give way.
  The idle moves draw only what the model allows (a move it says tips him is
  drawn again smaller), so they never produce a refusal either.

The table-driven host test `test_every_key_in_every_mode`
(`kernel/host/tests/test_mind.cpp`) presses every key in every mode
(standing, an idle move playing, sitting, lying, the random mode sitting and
with its trick playing, a key's trick playing, walking, frozen, measuring,
on his back, the battery too low) and checks that each press either acts or
is refused with the signal.

---

## 3. Body firmware design

The sketch is `body/body.ino`. Logic lives in `body/src/core/` (plain C++) and
hardware access in `body/src/hal/`. The full tree is in Appendix G. Four rules
apply to `core/`:

1. **Fixed-width types only.** On AVR `int` is 16 bits; on the host it is 32.
   A grep-lint rejects `int`, `unsigned` and `long`, and products are widened
   explicitly with `(int32_t)a * b`.
2. **No Arduino headers, floats, heap or virtual functions.** Time and sensor
   values come in as arguments.
3. **C++11** (`gnu++11` under avr-gcc 7.3).
4. **Every core module has host tests** (§6).

**Why no standard libraries.** Flash is not the constraint: the whole design is
≈15 KB of 32 KB. The reasons are these:

- HardwareSerial's 64 B RX buffer is smaller than one maximum 66 B frame.
- Wire's 32 B transaction limit blocks the single 66 B PCA9685 burst.
- Together they cost ≈330 B of RAM (Serial 157 B, Wire buffers ≈165 B), which
  is 16% of the 2 KB.
- Wire's `endTransmission` and `pulseIn` block with no bound we control.

The replacements are small and bounded: a UART driver with ISR rings, a polled
TWI master (2 ms timeout, bus recovery), a PCA9685 burst writer, and a DMP
driver. The DMP upload needs only single-register writes, 16 B block writes and
16 B read-backs; uploading the 3062 B image with verification is the I2C
driver's acceptance test.

Integer maths is the default. Float is a sanctioned fallback for IK only: about
1.6 KB of flash and 2-3 ms per tick **(est.)**, if the fixed-point IK proves
too costly to get right.

### 3a. Timing: the 50 Hz tick

The loop polls a fixed deadline instead of using a timer interrupt. Almost all
tick work is I2C, which cannot run in an ISR, so a timer ISR would only set a
flag.

```
loop():
  uart_poll()                       // decode complete frames from the RX ring, apply to goal registers
  if ((int32_t)(micros() - next_tick) >= 0):
      lag = micros() - next_tick
      next_tick += 20000            // fixed grid, no drift
      if lag > 40000: next_tick = micros() + 20000; stats.overruns++   // resync, never "catch up"
      run_tick()
  else:
      background()                  // EEPROM writer, eye update, event/TX queues, IMU re-init chunk (LIMP only)
```

| # | Tick step | Time **(est.)** |
|---|---|---|
| 1 | IMU: read FIFO count, read `floor(count/28)·28` bytes, keep the last packet | ≈1.5 ms at 100 Hz DMP rate (Appendix B) |
| 2 | Quaternion → pitch/roll/rates (integer) | 0.15 ms |
| 3 | `uart_poll()` | <0.1 ms |
| 4 | Reflexes, owner selection, epoch bookkeeping | 0.05 ms |
| 5 | Owner outputs (IK for 4 legs: a pose of feet or STANCE / joint angles / posture) | 0.6 ms with the IK, 0.1 ms otherwise |
| 6 | Crossfade, head and balance layers, limits, slew, angle → counts | 0.3 ms |
| 7 | `uart_poll()` | <0.1 ms |
| 8 | PCA9685 burst write of all 16 channels | 1.6 ms |
| 9 | Ultrasonic trigger if due (20 µs), battery ADC if due (104 µs) | 0.13 ms |
| 10 | Telemetry into the TX ring (every tick while the mind streams a walk or the self-measurement: `SET_STREAM telem_div 1`), `wdt_reset()`, tick-alive canary, timing stats | 0.15 ms |
| | **Total** | **≈4.5-5 ms of 20 ms** |

The measured value is reported as `tick_load` in TELEMETRY and `max_tick_us`
in STATS. Acceptance: under 12 ms over a 10-minute trot.

*Step 5, counted on the host* (`test_stream.cpp` "cost", host-only counters
in `core/fx`): one tick playing a pose of four feet with the balance on costs 12
`fx_atan2` (each with one int32 division and a shared-shift loop), 4
`fx_isqrt32`, 4 `fx_sin`/`fx_cos` (the pose and the correction terms) and
4 int32 divisions in the IK; STANCE the same with 2 `fx_sin`. At ≈40 µs per
int32 division and ≈30 µs per `isqrt` on the 328P that is ≈0.6 ms
**(est.)**, less than the 1.x gait generator's (8 sin/cos and 2 more
divisions for the trajectory). `max_tick_us` is the measurement: 7.7-7.9 ms
cumulative maximum on Kilo with the 1.x gait (measured 2026-10-11).

*POSE and TELEMETRY at 50 Hz* (a walk). The link carries, per 20 ms
tick, one POSE Pi → body (31 B payload, 37 B on the wire) and one TELEMETRY
body → Pi (35 B, 41 B on the wire), against 500 B per tick each way at
250000 baud: 7 % and 8 % of the line, measured in `test_stream.cpp` "budget"
(200 ticks with the TX ring drained at the UART's pace: no `TX_DROPPED`).
On the CPU a tick does at most one TELEMETRY whatever the rate (COBS and CRC
over 37 B, ≈0.15 ms) and decodes one more frame (≈0.1 ms), so the worst
tick grows by about that, ≈8 ms of 20 **(est.)**, inside the 12 ms
acceptance.

**Non-blocking rules**

- No `delay()` and no `pulseIn()`. Busy-waits are limited to 50 µs, except:
  - inside I2C transactions: each TWI action waits at most 3000 polling
    passes (≈1.7 ms), and all actions between two tick starts together at
    most 17000 (≈9.6 ms, twice a busy healthy tick's I2C). After that every
    transfer fails as `I2C_BUDGET` without touching the bus, so a slow bus
    shows up as `i2c_err`, IMU_ERR ticks (→ IMU_FAULT after a run) and a PCA
    that keeps its last pose, not as an overrun tick (`hal/i2c.h`,
    `test/hal/test_i2c.cpp`);
  - a reply or ACK waiting for TX room: one ring drain (96 B at 250000 baud
    = 3.84 ms), bounded at 8 ms, after which it is dropped and counted
    (`tx_dropped`, `EVENT TX_DROPPED`); the mind's 50 ms retry covers it
    (same seq for commands, re-acked by the de-dup cache).
- No section runs longer than ≈2 ms without calling `uart_poll()`. At 250000
  baud a byte arrives every 40 µs, and the 192 B RX ring gives 7.7 ms of slack.
- EEPROM writes go through a background writer: one byte when `EEPE` is clear,
  ≈3.4 ms per byte.
- Eye updates disable interrupts for 180 µs, which can drop 2-3 UART bytes.
  They happen only on change, only in `background()`, and never while an
  ultrasonic echo is in flight. A damaged frame fails its CRC and is recovered
  by goal refresh or command retry (§4).
- The buzzer is a Timer2 compare ISR toggling D5 in software at 2× the note
  frequency: ≈1% CPU at 2 kHz and ≈2-3 µs of jitter on ultrasonic timestamps
  and UART RX. D5, D6 (ultrasonic) and D7 (WS2812) share PORTD, so PORTD access
  must be atomic: the ISR toggles with `PIND = _BV(5)`, D6/D7 change only via
  single-instruction `sbi`/`cbi` or inside the interrupts-off WS2812 routine,
  and read-modify-write of PORTD with interrupts enabled is forbidden.
- The IMU is never re-initialised inside a tick (see the boot sequence below).

**Ultrasonic.** Every 4th tick the body pulses D6 high for 20 µs and switches it
to input with `PCINT22` enabled. The ISR timestamps both echo edges with
`micros()`. No falling edge within 25 ms means "no echo" (`dist_mm = 0`).
Appendix B has the step list and the error budget.

**IR remote** (added 2026-10-11 at the owner's request: "receive on the body
and just relay to the mind"). The NyBoard's on-board IR receiver is on D4 =
PD4 = `PCINT20`, in the same pin-change group as the ultrasonic's D6, so the
one `PCINT2_vect` (`hal/pcint2.cpp`) serves both: it reads `PIND` once, hands
the level of D6 to the ultrasonic's state machine (which only acts on the
edge it waits for) and detects D4's falling edges against the previous
`PIND`. `PCINT20` stays enabled from boot; the ultrasonic sets and clears only
its own `PCMSK2` bit and no longer clears `PCIFR` (that could drop an IR
edge). D4 is a plain input (the receiver drives the line). The receiver's
output idles high and goes low during a mark, so the NEC decoder
(`core/ir_nec`, host-tested) works on the intervals between falling edges:
leader 13.5 ms, bit 0 1.125 ms, bit 1 2.25 ms, repeat 11.25 ms, each with a
tolerant window; an out-of-range interval or a 20 ms gap resets it. It runs
inside the ISR (a few compares and a shift per edge, ≈20 µs), checks
address/~address and command/~command, and leaves the key for
`background()`, which pushes `EVENT IR_KEY` (arg = command, `| 0x100` for a
held-key repeat, sent only within 150 ms of a valid frame or repeat). The
legacy IRremote library (Timer2 at 20 kHz, ≈2 KB) is not used.
`-DKILO_IR=0` drops it; HELLO caps bit 1 says it is built in.

**Boot sequence**

1. Read the reset record (below) and initialise the UART.
2. Initialise I2C and probe the PCA9685. Already configured (awake, expected
   prescaler) = warm start: read back the 16 `LEDn_OFF` registers to seed the
   pose and keep outputting it. Otherwise = cold start: configure it all
   full-off (LIMP), because the servo pose is unknown.
3. Run `dmpInitialize` **before the hardware watchdog is enabled**. It takes
   ≈300 ms (192 chunks of 16 B, each with read-back verify), with up to 3
   attempts. If all fail, set `IMU_FAULT` and continue without balance or fall
   detection.
4. Load the config slot (3b), send `HELLO` and `EVENT BOOT`, then
   `wdt_enable(WDTO_250MS)`.
5. Enter the loop. A warm start holds the read-back pose until the IMU is ready
   or 1 s has passed, then moves to REST under the watchdog policy (3g). A cold
   start stays LIMP until the Pi sends a goal.

At runtime the IMU is re-initialised only while LIMP. It runs as a state
machine in `background()` that uploads one 16 B chunk per pass (≈192 passes,
about 4 s) and kicks the watchdog in between.

**Reset cause.** The stock Uno optiboot clears `MCUSR` before the application
runs, so hardware reset flags cannot be read.¹ Instead, a record in RAM that the
C runtime neither zeroes nor paints holds `magic` u16, `build` u32 (hash of the running
firmware), `reason` u8 (set to `REQUESTED` just before a `REBOOT`) and
`alive_tick` u16 (the tick-alive canary, written every tick). At boot:

| Condition | Reported `reset_cause` |
|---|---|
| `magic` invalid | `COLD`: power-on, or a brown-out that lost RAM |
| `magic` ok, `build` ≠ this build | `FLASHED` |
| `reason == REQUESTED` | `REQUESTED` (a `REBOOT` message) |
| otherwise | `WARM_UNEXPECTED`: watchdog hang, reset button, a GPIO4 pulse not used for flashing, or a RAM-preserving brown-out. `HELLO` carries `last_alive_tick`, and the Pi knows whether it pulsed GPIO4. |

The record is then rewritten for the current boot.

The record sits at a fixed address, the top 10 bytes of RAM (0x8F6 to 0x8FF),
and the stack starts just below it. Two linker flags in
`body/tools/build_flags.sh` put it there and `size_check.sh` fails a build
where it is anywhere else. It must not move: a newly flashed firmware reads the
record the old one wrote. Until 2026-11-22 it was in `.noinit`, right after
`.bss`, so its address moved whenever the globals changed size, and the boot-16
card flash (2 bytes more `.data`) read the old record 2 bytes off and reported
`COLD` instead of `FLASHED` (`docs/fast-boot-first-boot-results.md`, boot 16).

¹ Optiboot v8 passes `MCUSR` to the application in `r2`, but installing it
needs an ISP programmer. That is not planned.

### 3b. Joint model

| Idx | Joint | PCA ch | dir | midShift ° | limits ° |
|---|---|---|---|---|---|
| 0 | head pan | 12 | +1 | 0 | -120..120 |
| 1 | head tilt | 11 | −1 | 15 | -80..45 |
| 2 | tail | 4 | +1 | 0 | -120..120 |
| 3-7 | unused (12-DoF slots) | 3,13,10,5,2 | | | never driven |
| 8 | LF shoulder | 14 | +1 | 10 | -100..80 |
| 9 | RF shoulder | 9 | −1 | 10 | -100..80 |
| 10 | RB shoulder | 6 | −1 | −10 | -80..100 |
| 11 | LB shoulder | 1 | +1 | −10 | -80..100 |
| 12 | LF knee | 15 | −1 | −30 | -60..120 |
| 13 | RF knee | 8 | +1 | −30 | -60..120 |
| 14 | RB knee | 7 | +1 | 30 | -120..60 |
| 15 | LB knee | 0 | −1 | 30 | -120..60 |

The values come from the legacy `src/OpenCat.h` (in git history), except the tail `dir`: current
upstream `OpenCat.h` says −1 because upstream commit b152455 (N_240907, Bittle
robot arm) flipped the shared `rotationDirection[2]`; Nybble firmware up to
N_240702, and Kilo's own EEPROM, say +1, and the legacy firmware drives with
the EEPROM value. The leg order LF, RF, RB, LB is not
written down in the code; it is inferred from it (Appendix C).

- The canonical wire order for the 11 driven joints is
  `[0,1,2,8,9,10,11,12,13,14,15]`.
- Channel, `dir`, `midShift` and limits are PROGMEM constants (robot model).
  Per-robot data lives in EEPROM.
- Unused channels are written full-off. The used channels span 0..15, so a
  single 16-channel burst is cheapest.

**Angle → PWM (per-robot legacy transfer function).** Each robot's legacy
EEPROM holds the values the setup sketch computed for it:
`CALIBRATED_ZERO_POSITIONS` (CZP) @96, `ANGLE2PULSE_FACTOR` (A2P) @160,
`B_OFFSET` @274, `PCA9685_FREQ` @275, `PWM_PIN` @0, `CALIB` @16, `MID_SHIFT` @32
and `ROTATION_DIRECTION` @48 (types in Appendix C4). The new firmware imports
these values instead of hard-coding them.

The legacy path computes `counts = A2P/1000 · (CZP + dir·angle) + B_OFFSET·10`,
clipped to 500..2500. The new firmware evaluates the same function in integers:

```
servo_a16 = zero_a16[j] + dir[j]·angle_a16                 // zero_a16 = CZP·16, imported per joint
counts    = (a2p[j]·(int32_t)servo_a16 + 8000) / 16000 + b_offset_counts
counts    = clamp(counts, 500, 2500)
```

That clamp is the end of the servo's travel with this robot's calibration:
an angle past it is not reached, the servo stops at the end. For Kilo's
left hind shoulder (joint 11, CZP 82, A2P 10963, B 600) the pulse reaches
2500 at 91.4°, so a pose that asks for 97° leaves it at 91.4°. Since
protocol 3.1 the body reports the cut like any other limit (3c): TELEMETRY
`limited` sets that leg's bit, and EVENT `JOINT_TRAVEL` says which joint and
by how much. The mind computes the same ends from the calibration in the
body model (`[model.servo]`: `BodyModel::reach`), so it knows before it
sends a pose what each joint will reach.

The PCA prescaler is set exactly as legacy `setPWMFreq(240)` sets it.
`PCA9685_FREQ` is stored for future µs conversions; it does not affect this
path. Calibration is exposed on the protocol as the legacy-style offset
`calib = dir·(zero − 90 − dir·midShift)` in `a16`, and `CAL_SET` rewrites
`zero_a16`.

**Migration** runs when neither config slot is valid. It checks that
`PWM_PIN`, `MID_SHIFT` and `ROTATION_DIRECTION` equal the PROGMEM constants,
that `calib_j = dir·(CZP_j − 90 − dir·midShift_j)` matches `CALIB_j` within 1°,
and that A2P ∈ 9000..13000 and `B_OFFSET·10` ∈ 400..800. If all pass, it writes
slot A and emits `CONFIG_MIGRATED`. Otherwise it uses model defaults (A2P 11000,
B 600, CZP = 90 + dir·midShift), emits `CONFIG_DEFAULTED(reason)`, and refuses
`STAND` (`GOAL_REFUSED` reason `UNCALIBRATED`) until the Pi has run calibration
and a `CAL_SAVE` has completed. Appendix C explains where 600 and 11 come from, and why
neutral is ≈1590 counts rather than 1500.

Kilo's EEPROM 0..282, dumped on 2026-10-10 before the first flash of new
firmware, is kept byte for byte (and decoded) in
`body/test/test_kilo_eeprom.cpp`.

**EEPROM layout (new).** The legacy layout uses 0..282, 320..700 and
≈966..1023, and the new firmware never writes those. Flashing the legacy
firmware back therefore finds its EEPROM intact. The new firmware uses two
128 B slots: A at 704..831 and B at 832..959.

| Slot offset | Size | Field |
|---|---|---|
| 0 | 2 | magic `'K','L'` |
| 2 | 1 | layout version |
| 3 | 1 | sequence number (serial-number arithmetic) |
| 4 | 32 | `zero_a16[16]` |
| 36 | 32 | `a2p[16]` |
| 68 | 2 | `b_offset_counts` |
| 70 | 2 | `pca9685_freq_khz` |
| 72 | 12 | IMU offsets (accel xyz, gyro xyz, MPU offset-register values) |
| 84 | 2 | battery scale, mV per 64 ADC counts |
| 86 | 40 | 20 persisted params (int16, 0x7FFF = default). Layout version 2 (proto 1.4, P2); version 1 had 16 params and 8 reserved bytes, is still accepted (params 16..19 read as default) and is rewritten as version 2 on the next save. |
| 126 | 2 | CRC-16/CCITT-FALSE over 0..125 |

**Writing a slot (`CAL_SAVE`, `PARAM_SET persist`):**

1. Copy the RAM image, with sequence + 1, into the **older** slot.
2. Write only the bytes that differ from what is already in that slot.
3. Write the CRC last.

A torn write leaves that slot invalid, and boot falls back to the other valid
slot, never to stale legacy data. If both slots are invalid, migration runs.

### 3c. Arbitration

An *owner* is the part of the firmware that supplies a joint's angle this
tick. There are three, in priority order:

| Priority | Owner | Joints | Active when |
|---|---|---|---|
| 3 | REFLEX | all driven | Fall reflex, low-battery REST, watchdog stop and REST, warm-boot hold |
| 1 | STREAM | every leg joint, and each head joint the stream's key sets | A `POSE` stream plays (and holds and settles after an underrun; 3d) |
| 0 | IDLE | all driven | Always. Holds the current posture: LIMP, REST, SIT, STAND, STANCE (IK), CALIB or ZERO. |

Per tick and per joint, the highest-priority active owner that holds the
joint supplies the base angle (`core/arbiter.cpp`). When the owner of a
joint changes, a *crossfade* (a cosine blend over a few ticks) starts from
a snapshot of that joint's previous output:

```
if owner(j) changed: src[j] = last_out[j]; n[j] = xfade(prev, new); i[j] = 0
if i[j] < n[j]:     base[j] = src[j] + (base[j] − src[j]) · ease_cos(++i[j] / n[j])
```

The snapshot is the last **output** (after balance, limits and slew), so a
hand-over never jumps even when the previous owner asked for an angle beyond
a limit or carried a balance correction.

Crossfade lengths:
- 0 ticks into STREAM or REFLEX, because they start from the current output
  themselves (a stream's first key is reached from a snapshot of the
  outputs when it arrived; a reflex's mover starts from them);
- 10 ticks (`XFADE_TICKS`, 200 ms) out of REFLEX and out of STREAM;
- a posture (`SET_POSTURE`) that ends a stream whose legs are joint
  angles (a trick) instead restarts IDLE's move from where the stream left
  the joints, over that posture's transition ticks, even when it is the
  posture IDLE already had; after a stream of feet (a walk, whose IDLE
  posture is STANCE) the hand-over is the usual `XFADE_TICKS` crossfade;
- the posture's transition time between IDLE postures (default 25 ticks).

Layers on top of the base pose:

1. **Head layer** (joints 0-2, only while their owner is IDLE):
   - If the Pi holds a target (`SET_HEAD mode=1`), the head follows it,
     slew-limited.
   - Otherwise the head uses the posture's head (STANCE's, under a stream of
     feet: STAND's head and tail). A stream's key may set head joints
     itself; a head value of −32768 in a key leaves that joint to IDLE.
   - The hold is released by `mode=0`, by `HEAD_HOLD_MS` (2 s) without a
     refresh, or by any epoch bump.
   - As implemented (`core/arbiter.cpp`, `body_goal_head`): a held
     joint steps from its last output toward the target by at most
     `max_speed_dps` (as a16 per tick, rounded up; 0 or > 2500 °/s = only
     the safety slew), and the safety stage then clamps the target to the
     joint limits. A target of −32768 leaves that joint to its owner (the
     mind's `look()` sends it for the tail unless asked). Held joints take
     **no balance correction**: the Pi is pointing them (a camera), and a
     correction would fight it; unheld head joints keep theirs. A held joint
     is recorded as owner `PI_HOLD` (TELEMETRY head nibble 4, flags bit 5
     `HEAD_HELD`), so taking and releasing the hold are hand-overs: the
     release crossfades back to the owner's angle over `XFADE_TICKS`.
     Precedence: a stream whose key sets a head joint wins over the hold
     (and the hold resumes from the stream's output when it ends, if still
     refreshed); a key that leaves the head to IDLE leaves it to the hold;
     REFLEX wins over everything and its epoch bump drops the hold.
     `SET_HEAD`: BAD_ARG for mode > 1; mode 0 is never stale; mode 1 is
     refused STALE, FALLEN, LOW_BATT in that order. The hold lasts
     `HEAD_HOLD_MS / 20` = 100 ticks from the last refresh (the 5 Hz goal
     refresh keeps it).
2. **Balance layer** (3f, `core/balance.*`):
   - For a stream of feet and for STANCE, corrections enter the IK as body
     pitch/roll (`body_tick`, `core/stream`): the geometric balance runs
     while a stream whose legs are all feet plays and in IDLE STANCE once
     settled, gated in both by the posture flag or `SET_BALANCE enable` (a
     stream of feet keeps the STANCE posture's flag); its corrections reach
     no joint directly (the arbiter gets no joint-space corrections then,
     head included), and leaving it for a joint-space owner zeroes them.
     See 3f.
   - For joint-space owners (the built-in postures, and a stream whose legs
     are joint angles), they pass through the per-joint gain table and are
     added to the joint's base angle after the crossfade, before the safety
     stage.
   - Requested by `SET_POSTURE` flags bit 0 (cleared by an epoch bump, so
     the mind re-asserts it) or by `SET_BALANCE enable=1`.
   - For IDLE (`body_tick`): runs only in SIT or STAND, once the posture
     move has settled. Off for REFLEX (fall, battery, watchdog, warm-boot
     hold), LIMP, CALIB, ZERO and REST (lying on the belly there is nothing
     to balance) and during an IDLE posture move: there the corrections are
     zeroed at once, which never jumps because the reflex or the new mover
     starts from the corrected output. A request turned off or `IMU_FAULT`
     lets them decay through the low-pass and the 1°/tick slew instead.
   - For a stream of joint angles: the controller runs while the next key
     has the `BALANCE` flag, against that key's predicted pitch and roll,
     whatever the IDLE request; without the flag the corrections decay
     through the low-pass and slew. They are zeroed when a stream starts
     and when it ends: its first key and the crossfade out both start from
     the corrected output.
   - TELEMETRY flags bit 0 (`BALANCE_ACTIVE`) reports that it ran this tick.
3. **Safety stage** (always applied):
   - Clamp to joint limits.
   - Slew-limit to `SLEW_MAX` (10°/tick ≈ 500°/s, about G41 no-load speed
     **(est.)**).
   - Convert angle → counts, whose clamp to 500..2500 is the end of the
     servo's travel (3b).
   - TELEMETRY `limited` says which legs (bits LF RF RB LB) and whether the
     head (bit 4) had their angle cut this tick by a joint limit, the slew,
     the end of a servo's travel, or (a foot) the leg's reach in the IK:
     what the body could not do as asked.
   - EVENT `JOINT_TRAVEL` says which joint the end of its travel cut, and
     by how much: once each time a joint goes past the end, when the cut
     stops growing (the pose is held there) or the joint comes back within
     it first, with the largest cut. Arg = joint id (0..15) × 4096 + the
     cut in quarter degrees as a signed 12-bit number (asked − reached;
     + past the end a positive angle turns toward). (The joint's output in
     `JOINTS` is still the angle asked: the servo is what stops.)

**Goals and the goal epoch.** The Pi sends joint angles only as keys of
the `POSE` stream. Goals are latched registers that the Pi overwrites:
- `SET_POSTURE`, `SET_HEAD`, `SET_BODY_POSE`;
- `SET_BALANCE`, `SET_EYES`, `BEEP`;
- and the `POSE` stream (3d), which is checked like a goal (epoch, FALLEN,
  LOW_BATT, UNCALIBRATED, BUSY) but queued rather than latched.

Without an epoch, a goal re-sent at 5 Hz from before a fall would restart
motion after recovery. So:

- The body keeps `epoch` (u8, wraps), increments it on every REFLEX takeover
  (fall, low battery) and watchdog trip, and reports it in every TELEMETRY and
  EVENT. Each bump also clears the latched motion goals (a `POSE` stream
  ends, head released, pose zeroed).
- `SET_POSTURE`, `POSE`, `SET_HEAD` and `SET_BODY_POSE` carry `epoch` as
  their first byte. A mismatch is refused with
  `EVENT GOAL_REFUSED(type, STALE)`, except `SET_POSTURE` LIMP or REST,
  which is never stale.
- An EVENT carries the epoch after any bump it reports.
- A bump ends a `POSE` stream at once (`STREAM_STOPPED` arg 0, carrying the
  new epoch; its queue is dropped, IDLE takes the joints where they are)
  and any key still in flight with the old epoch is refused STALE. The
  body pose goes back to neutral (slewed).
- `BALANCE` is not a posture: it is `SET_POSTURE STAND` with flags bit 0.
- Each goal carries the epoch that was current on the mind when the goal was
  set; it is never re-stamped. Any epoch change the mind sees, in TELEMETRY,
  in any EVENT or in HELLO, clears its motion goals from older epochs; it
  then adopts the new epoch and decides afresh (§5).
- **Boot epoch: a reboot never restarts at the previous epoch.** A body
  that reboots (brown-out, watchdog reset, the DTR edge of a port reopen)
  would otherwise accept the goals the mind refreshes during the 0.3-2 s
  init (the UART buffers them) as if nothing happened. The reset record in
  RAM (`core/reset.h`, which survives every reset but not power
  loss) carries the epoch: the tick writes `b.epoch` into it next to the
  alive canary, and a boot starts at that value + 1, skipping 0
  (`reset_boot_epoch`: 255 wraps to 1). So the epoch counter keeps running
  across warm resets (requested, flashed, watchdog, reset pin): consecutive
  boots never repeat an epoch, and every goal stamped before the reset,
  including after a last-moment bump, is STALE. A cold boot has no valid
  record; its byte is whatever power-up RAM holds, + 1 (random-ish). HELLO,
  EVENT BOOT and the first TELEMETRY report the boot epoch, and the mind
  adopts it (§5). The mind's side (§5 "Contact": no motion goal after a
  reconnect or once telemetry has been missing for 300 ms, until the body is
  heard again; a HELLO with a new identity is a reboot) remains as the
  second layer. The virtual body does the same (`boot_epoch` in
  `kilo.vbody.sim`; its first power-on is epoch 0, as the link harness).

### 3d. The stream of poses (`POSE`)

**Why the mind moves the joints.** Until protocol 1.5 the body ran its own
gait generator, and until protocol 3.0 it also stored and played tricks
and had a built-in get-up after a fall. On the floor on 2026-10-14
(`docs/walking-and-balance.md` §8-9) the body's own walk fell every time
with the balance on: on three feet the body tips about the far diagonal in
under 0.1 s, the balance answers about 0.25 s later and makes the swing
grow. Keeping the body over its feet needs a plan for the whole body (where
the mass is, which feet are down, how fast the servos follow), and that is
the mind's job: it plans every movement and streams it as poses; the body
assumes them, corrects what the plan did not foresee (3f), keeps its own
safety limits (3c, 3g) and reports what it did (TELEMETRY). In the owner's
words, the body is "not a puppet": it is given poses to reach, gets there
by itself, and says what it could not do. `docs/movement-engine.md` has
the design.

**The POSE message** (0x11, a Pi → body stream, 31 B). One *key*: the pose
the body is to reach by a given body tick.

| Field | Meaning |
|---|---|
| `epoch` | the goal epoch (3c): an old one is refused STALE |
| `tick` | the body tick by which the pose is reached (TELEMETRY `tick`'s clock) |
| `flags` | bits 0-3 `JOINT_LF` … `JOINT_LB`: that leg's two values are joint angles, else a foot; bit 4 `BALANCE`: joint-space balance toward this key's pitch/roll (joint-angle legs only); bit 5 `FALL_OK`: accepted while the fall reflex holds the joints, and no fall detection while the stream plays (the mind's get-up); bit 6 `EASE`: reach this key along a cosine ease, else in a straight line |
| `leg[8]` | per leg LF RF RB LB two values: a foot's x (+ forward of the hip, −480..480) and z (below the hip, 60..440), in q2 = 1/4 mm; or, with the leg's JOINT flag, the shoulder and knee angles in a16 |
| `head[3]` | pan, tilt, tail (a16); −32768 leaves that joint to IDLE (the posture, or a `SET_HEAD` hold) |
| `pitch`, `roll` | the attitude the mind predicts at `tick` (TELEMETRY conventions, a16), ±30°: the balance's reference |
| `support` | bits LF RF RB LB: the feet the mind has on the ground at `tick`; the balance corrects through these only |

POSE is a stream: never acked, never refreshed, never retried, never
de-duplicated. A walk sends a key for every tick, each one
`link.pose_lookahead_ticks` = 3 ticks (60 ms) ahead of the body's tick (the
recordings never needed more than 23 ms; `docs/movement-engine-results.md`
section 1). A slow move or a trick sends keys far apart: one key may be up
to `link.pose_max_ahead_ticks` = 250 ticks (5 s) ahead.

**The queue** (`core/stream`): up to `link.pose_depth` = 5 keys, in tick
order. After tick N has been played a key for tick T is queued when
1 ≤ T − N ≤ 250. A second key for a queued tick replaces it. A key already
past, too far ahead, or later than every queued key with the queue full is
dropped and counted (STATS `pose_dropped`); with the queue full and T
earlier, the latest queued key makes room. A key is refused like a goal,
with `EVENT GOAL_REFUSED` at most once per second: BAD_ARG for a field
outside its range (a foot outside the ranges above, a joint angle of
−32768, a pitch or roll beyond ±30°, a support bit above bit 3, an unknown
flag), then STALE, FALLEN (unless `FALL_OK`), LOW_BATT, UNCALIBRATED (as
`SET_POSTURE STAND`), and BUSY (another reflex holds the joints, or IDLE is
LIMP or CALIB). It also releases the warm-boot hold, as a goal does.

**Playing.** Each tick (`stream_step`, then `stream_joints` in `body_tick`)
every value moves the fraction of what is left that makes it arrive
exactly on the next key's tick: 1 / (ticks left) in a straight line, or the
step of a cosine ease (`EASE`). On that tick the key becomes the pose
played, and the move toward the next key starts from it. So keys may come
every tick (a walk) or far apart (a slow move, a hold: two keys with the
same pose). The first key of a stream is reached from a snapshot of the
joints' outputs when it arrived, in joint space: the stream takes the
joints from where they are. A leg that is a foot in both keys stays a foot
(x and z interpolate, and it gets the IK, `SET_BODY_POSE` and the geometric
balance); a leg that is, or becomes, joint angles moves in joint space (a
foot is converted by the IK) and is a foot again once its key is reached.
Every value then goes through the arbiter's safety stage (joint limits and
the 10°/tick slew), so a late, missing or wild key never snaps a joint
(`test_stream.cpp`: every foot 60 mm forward at once is paced at exactly
10°/tick). A lost key in a walk is simply a longer move toward the next
one.

**The underrun.** The last key reached with none queued: `EVENT
POSE_UNDERRUN` (arg = ticks since the last POSE arrived, STATS
`pose_underruns`), the pose is held for `link.pose_hold_ticks` = 5 ticks
(100 ms), then the body **settles**: every foot whose support bit is clear
goes down (or up) 2 mm per tick at its x to the ground (below), its bit
set when it is there. A stream whose legs are all feet then ends: IDLE
takes the legs in STANCE at the default height (a 200 ms crossfade) and
`EVENT STREAM_STOPPED` arg 1 is sent. A stream with a joint-angle leg keeps
holding its pose until a `SET_POSTURE`, an epoch bump or a reflex. A key
that arrives during the hold or the settle is moved toward from the held
pose and the stream goes on.

**The settle's ground.** The walk leans the body on its support feet (up to
about 14° of roll and 6° of pitch), so their depths differ by up to about
16 mm, and a foot set at their mean depth would land several mm above or
into the floor and the handover to STANCE would jolt and tilt the body. On
three support feet the ground is the plane through them, at the lifted
foot's x (`stream.cpp` `ground_plane`; the mind's planner fits the same
plane, `fit_attitude`): each foot at X = ±Lb/2 + x (front +), Y = ±W/2
(right +), its depth z, and the lifted foot P gets
z_A + s (z_B − z_A) + t (z_C − z_A) with s = (P−A)×(C−A)/D,
t = (B−A)×(P−A)/D, D = (B−A)×(C−A). Fixed point: coordinates in doubled mm
(|X| ≤ 440, |Y| ≤ 150 at the parameters' limits) so Lb/2 stays whole;
each cross product int16 × int16 → int32, ≤ 528000; the numerator
≤ 2 × 95 × 528000 ≈ 100 M (int32); one int32 division rounded to the
nearest mm, the quotient capped at 127 mm before it returns to int16 (a
thin triangle extrapolates steeply) and the depth kept in 30..95 mm.
On fewer than three support feet, or three whose (X, Y) are on one line
(D = 0), the ground is their mean depth; with none down, STANCE's default
height. Host tests (`test_stream.cpp` `test_settle_plane`): each leg lifted
in turn under that lean lands within 0.5 mm of the plane (the mean is
23 mm off for LF), two feet give their mean, D = 0 the mean, a thin
triangle the clamp.

**Entering and leaving the stream.** The first key accepted makes the mode
STREAM (TELEMETRY mode 3, flag `STREAM`, leg-owner nibble STREAM), and the
STREAM owner takes the joints at once from their outputs (no crossfade:
the first key is reached from there). A stream whose first key's legs are
all feet also makes IDLE's posture STANCE (STAND's head and tail now,
STANCE's default height for the end). The stream holds the joints until:
- a `SET_POSTURE` is accepted (any posture: the mind gave the joints
  back): `STREAM_STOPPED` arg 0. After a stream of joint angles (a trick)
  IDLE's move to that posture restarts from where the joints are, over its
  ticks; after a stream of feet the hand-over is the usual crossfade;
- an epoch bump (a fall, the watchdog, low battery): `STREAM_STOPPED` arg 0
  with the new epoch, IDLE takes the joints where they are;
- a reflex takes the joints: the same;
- the settle after an underrun, all legs feet: `STREAM_STOPPED` arg 1.
The queue is dropped each time. So the mind must not refresh
`SET_POSTURE` while it streams: the C++ mind's link holds the latched
posture goal back while a trick plays (§5 "Tricks").

**Body pose and STANCE.** `SET_BODY_POSE` (pitch, roll, height delta,
x-shift; slewed per tick by 0.5°, 0.5°, 1 mm and 1 mm, pitch and roll
clamped to ±30°; STALE, FALLEN, LOW_BATT; zeroed by an epoch bump) applies
on top of every foot of a stream and to STANCE. STANCE is IDLE's IK posture:
all four feet under the hips at `stance_h_256` = 205/256 of (L1 + L2)
(76 mm on Kilo), the posture a walk starts from and settles back to. Signs
follow the measured attitude convention (3f, "Sign conventions"): a
positive pitch lowers the nose (raises the back) and a positive roll raises
the right side; in both the legs on the raised end or side get longer
(larger z, since z points down):

```
z_i = z_key,i (or STANCE's height) + dheight
      + end_i·(Lb/2)·sin(pose_pitch) + side_i·(W/2)·sin(pose_roll)
      + share_i·[end_i·(Lb/2)·sin(corr_pitch) + side_i·(W/2)·sin(corr_roll)]      (3f)
  end_i = −1 front, +1 back;  side_i = −1 left, +1 right
x_i = x_key,i + xshift
```

In STANCE every leg has its whole share; under a stream `share_i` follows
the leg's support bit (3f).

**Planar IK.**
- `L1` is the shoulder axis to the knee axis; `L2` is the knee axis to the foot
  contact point.
- `θ1` is the upper link angle from straight down, positive = foot forward.
- `θ2` is the knee bend relative to the upper link.
- `σ_i = ±1` chooses which way the knee points.

```
FK:  x = L1 sin θ1 + L2 sin(θ1+θ2),   z = L1 cos θ1 + L2 cos(θ1+θ2)
IK:  d² = x² + z²   (clamp d to [d_min, 0.95(L1+L2)])
     c  = (d² − L1² − L2²) / (2 L1 L2),   s = σ_i √(1 − c²),   θ2 = atan2(s, c)
     θ1 = atan2(x, z) − atan2(L2·s, L1 + L2·c)
     shoulder_j = sgn_sh_i (θ1 − θ1_0),   knee_j = sgn_kn_i (θ2 − θ2_0_i)
```

- `θ1_0` and `θ2_0` describe the calibration posture. Petoi's guide says it is
  upper leg vertical and lower leg at 90° to it; this must be verified on Kilo.
- The signs `sgn_sh`, `sgn_kn` and `σ` are fixed in P2 as `IK_SGN_SH = −1`,
  `IK_SGN_KN = −1`, `IK_SIGMA_FRONT = +1` (back legs −1) in `core/ik.h`, read
  off the legacy tables: front and back legs are mirror images (`up` is
  +30/+30 in front, −30/−30 behind), a positive shoulder angle swings the
  foot backward, the front "elbows" point back and the back knees forward.
  With them `up` puts every foot under its shoulder at 0.87 (L1+L2), `rest`
  is a sphinx fold (front paws forward) and `sit` reads 28° nose up (its
  header says −30°). A host test checks that FK of the legacy `up`, `sit` and
  `rest` postures puts the feet below the body and symmetric left/right
  (`test_ik.cpp`). The only real check of these signs is on the robot: on
  2026-10-11 a +20 mm foot nudge on Kilo confirmed them.
- `L1`, `L2`, `Lb`, `W` and the foot offset must be measured (open question 1).
  Appendix B describes how and gives rough guesses.

**Fixed point (summary; derivation in Appendix B).**
- Lengths are `q2`. Squares are int32.
- `c` and `s` are Q12, with one int32 division.
- `atan2` normalises its arguments by a shared shift, then uses a 65-entry
  table. Sine uses a 65-entry Q14 quarter-wave table. `isqrt32` is bitwise.
- Targets: |FK(IK(p)) − p| ≤ 0.25 mm and angle error ≤ 0.25° against a double
  reference.
- Cost **(est.)**: 0.8 ms per tick and ≈2 KB of flash.

**As implemented** (`body/src/core/ik.*`, `stream.*`; host tests
`body/test/test_ik.cpp`, `test_stream.cpp`):
- **IK.** `θ1_0 = LEG_SH_ZERO_DEG` applies to every leg as written (a
  physical "foot forward" angle), `θ2_0 = σ_i·LEG_KN_ZERO_DEG`. `d_min` keeps
  the knee bend ≤ 150°. The clamp works on `d²` before the division, so a
  target outside the workspace gives the nearest foot on the same ray, and
  `ik_leg` reports it (TELEMETRY `limited`). Round trip on the default
  50/50 mm legs over a 1 mm grid: 0.11 mm, 0.07°; the 0.25 mm target holds
  for L1 + L2 ≤ 160 mm (the a16 output step alone is (L1+L2)·1.1e-3 mm).
- **Memory.** 5 × 30 B queue, the 30 B pose played, about 30 B of player
  state (count, state, hold count, the last arrival's tick, the support
  bits and shares, the two STATS counters) and STANCE's height, the pose
  goal and the slewed pose: about 210 B (`struct Stream`). The tick's leg
  angles are on the stack. 3h has the totals.
- **Cost**: 3a.
- **Host tests** (`test_stream.cpp`, every POSE through the real link path
  at 50 Hz): STANCE's legs, the pose terms and the foot nudge; the
  geometric balance in STANCE closed through a four-foot plant; the queue
  (tick order, past, too-far and no-room keys counted, a repeat replacing
  its tick, no ACK); the refusals and their rate limit; the IK of the pose
  played, a lost key, a wild pose slew-paced; keys far apart reached on
  their tick in a straight line or along a cosine; joint-angle legs, the
  head, a leg changing between a foot and angles, the joint-space balance,
  TELEMETRY `limited`; the underrun (event and its arg, the hold exact, the
  settle at the foot's x, `STREAM_STOPPED` 1, a POSE during the hold
  resuming, joint-angle legs holding); the end by a posture, a fall and a
  reflex; the correction's shares; TELEMETRY at 50 Hz with POSE at 50 Hz
  on the 250 kbaud budget; the tipping plant (3f); the cost per tick.

### 3e. Tricks

The body stores and plays no tricks. A trick is a list of keyframes the
mind's movement engine makes from the model when it is asked
(`kernel/mind/engine/`; §5 "Tricks"; no recorded library), and the mind's
trick player turns them into `POSE` keys with every leg as joint angles: one key
at the end of each keyframe's move (cosine moves with `EASE`), one at the
end of its hold, the head joints the trick sets (the others left to the
body's posture), the attitude the model predicts at each key as its
reference, `BALANCE` where the model has him on his four feet, and
`FALL_OK` for a get-up. Mirror and speed are applied on the mind. The body
moves toward each key and reaches it on its tick (3d); when it is there the
mind latches the end posture (`SET_POSTURE`, no move: the joints are there),
which ends the stream (3c, 3d). A stopped trick streams its way back first.

**Built-in postures** (PROGMEM, `core/posture.cpp`, built from the spec's
`[[postures]]`): `rest`, `sit`, `up` (STAND), `calib` and `zero`, plus
STANCE from the IK, each with the attitude the model predicts there (the
balance reference and TELEMETRY's `ref_*` while the body holds it). The
body has no other built-in movement.

### 3f. Balance

The legacy approach is in Appendix C. In short, it is a joint-space,
proportional-only correction with a 5° per-update slew and dead bands. It is
the starting point for the joint-space gain table.

**Controller** (per axis, 50 Hz; the DMP produces ≈100 Hz and the newest
packet is used). Implemented in P1 as `body/src/core/balance.{h,cpp}`, fixed
point throughout:

```
e     = deadband(measured − ref, DB)            DB default 2°
u     = Kp·e + Kd·rate                          rate = DMP gyro on that axis (a16/s)
corr  = −u                                      negative feedback: nose too high (e < 0) → corr > 0 lowers it
corr  = clamp(slew(lowpass(corr, α=1/4), 1°/tick), ±15°)
```

- `ref`, the attitude the body should have: under a stream of feet the
  mind's prediction for the tick being played plus `SET_BODY_POSE`; under
  a stream of joint angles the prediction alone; in STANCE the pose;
  otherwise the posture's expected pitch/roll (table below; `sit` expects
  −30°, nose up). TELEMETRY `ref_pitch` /
  `ref_roll` report it every tick while the controller runs (0 when it is
  off), `corr_pitch` / `corr_roll` the correction the legs carry (frozen
  while held, decaying to 0 after the balance is turned off) and `support`
  the feet it acts through: the keys' support bits under a stream, all four
  in IDLE SIT, STAND and STANCE, none otherwise (LIMP, REST, CALIB, ZERO, a
  reflex: there is no foot model there).
- Defaults **(est.)**: Kp = 0.5 (`kp_q8` 128), Kd = 0.03 s (`kd_ms` 30),
  DB 2°, clamp 15°. Kp is Q8, so 255/256 is the largest; Kd·rate is computed
  as `rate·kd_ms·131 >> 17`.
- `−u` is saturated at ±clamp before the low-pass, so the filter state never
  holds more than the clamp lets out. The low-pass keeps 4 extra fraction
  bits and settles exactly; a decaying correction reaches exactly 0.
- There is no integral term: a sustained slope should change the pose, and an
  integrator would wind up.
- `corr_pitch` and `corr_roll` are in the attitude's own frame and enter the
  pose terms in 3d, where a positive value lowers the nose (raises the
  measured pitch) or raises the right side (raises the measured roll). If
  Kilo is nose-high (pitch below ref, `e < 0`), `corr` is positive and the
  front legs shorten.
- Where it runs, and when it is off, is in 3c (layer 2).
- Tuning is live through `SET_BALANCE` (enable, Kp, Kd, dead band, clamp;
  not persisted; dead band and clamp ≤ 30°, else `GOAL_REFUSED BAD_ARG`).
  There are no balance `PARAM_SET` ids yet (3 param
  slots are free if persisted defaults are wanted). Telemetry streams pitch,
  roll and rates at 25 Hz by default (`TELEM_DIV`) for step responses.

**Proportional-only limits H13.** With a 1:1 leg-to-body response the
steady error after a tilt d is (d + Kp·DB)/(1 + Kp): 7.3° for d = 10° at
Kp 0.5, and 5.5° at the largest `kp_q8` (255/256). H13 asks for 3°. If the
hardware confirms that, either the leg response per degree of `corr` is
larger than 1 (the legacy gains were never calibrated to it), or `kp_q8`
needs a coarser scale (Q6 would allow Kp up to 4) or the gain table a
global multiplier.

*Measured 2026-10-11*: the leg response
is **≈0.17° of body per degree of `corr`**, not 1. On a board propped 15°
nose up, Kp 0.99 moved the body from −10.2° to −8.8°, three times out of
three; the signs are right, the legs settle. H13 (3° residual) would need
Kp ≈ 20..40 through this map, which the legacy table was never meant for.
**Owner's decision 2026-10-11: keep the P1 layer as the legacy-feel lean and
defer body levelling to P2, where the IK gives a proper leg-length solution
for a target body attitude** (open question 8 below moves to P2).

*Implemented in P2* (geometric balance for STANCE, and since protocol 2.0
for a stream of feet; `body_tick`): the same controller, but fed the
**residual** instead of the body's tilt: `res = measured − corr − ref`, the
attitude the body would read with no correction, less the one the legs are
told to give it, controlled to 0. So `corr = −Kp·deadband(res)` and on a
slope the body ends at `ref + slope·(1 − Kp)`: at Kp ≈ 1 (`kp_q8` 253-255)
at the reference to within the dead band, whatever the slope, with no
integrator (the correction is bounded by the clamp, nothing accumulates).
If the legs move the body by `k`× what the model says, the loop gain on
`corr` is `(k − 1)·Kp`, stable for `0 < k < 2`; the result holds as long as
the clamp allows (`slope/k ≤ 15°`). A commanded `SET_BODY_POSE` or a
predicted attitude in a key is therefore the target, not something the balance
fights. Host test (`test_stream.cpp`, a plant that reads the body's tilt off
the four commanded feet with a 0.15 s servo lag): 10° of pitch and roll
slope, Kp 0.99 → within 2.5° after 1 s and settled at the 2° dead band for
leg responses 0.7×, 1× and 1.6×; a flipped sensor runs away to the clamp; a
6° pose pitch is held with no correction. At the default Kp 0.5 half the
slope remains: H13 on Kilo was run with `kp_q8` 253 (2026-10-11: within
2.1° of level on a 13° board, nose up and sideways).

*Under a stream of feet* (since protocol 2.0, 2026-10-14; the agreed direction of
`docs/walking-and-balance.md` §9: the mind plans, the body corrects the
residual):
- **The reference is the plan.** `ref` is the key's predicted pitch
  and roll for the tick being played (plus the body pose), so the loop sees
  only what the plan did not foresee: a slope, a bump, a mass or servo lag
  the mind's model has wrong. TELEMETRY's `ref_*`, `corr_*` and the
  measured attitude, every tick at 50 Hz, are that error for the mind.
- **Corrections through the support feet only.** The correction lengthens
  or shortens only the legs whose support bit is set; a foot in the air
  cannot move the body. Each leg's share ramps a quarter per tick toward
  all of it while its bit is set and toward none while it is clear
  (`Stream::share`, 4 bits per leg), so a lifting foot lets go of the
  correction and a landing foot takes it back without a step (host test:
  four equal steps of a quarter, the other legs unmoved).
- **Held while any foot is up** (`BALANCE_HELD`, TELEMETRY flags bit 12).
  While a support bit is clear the corrections are neither updated nor
  decayed, and for `BAL_HOLD_TICKS` (2) ticks after all four are down again;
  `Balance::hold` counts that down. The loop trims on four feet; on three
  the plan's own lean must hold the mass inside the triangle, and on two
  (a trot's diagonal) nothing else could. The 1.x gait held only on fewer
  than three feet; the tipping plant below showed why three is not enough:
  once a shove, a lag or a model error carries the mass over the
  triangle's edge the body turns about the diagonal of two of its support
  feet, and the corrections, which can only act through those feet, push it
  further over (with a 5° lean margin and a 60°/s shove the body tipped onto
  its lifted foot and leaned 12.9° with the balance off, 19.2° at Kp 0.99
  updating on three feet, the correction at its 15° clamp; held, 12.9° as
  off). This matches the floor (2026-10-14: the loop on three feet turned
  a wobble into a fall).

**The tipping plant** (`body/test/tip_plant.h`, used by `test_stream.cpp`).
The 1.x host plant treated three feet as safe, which is why the sway passed
there and fell on the floor. This one:
- the body is one point mass at the hips (`com_up`, `com_x`, `com_y`
  configurable) on four position-controlled legs: the joints follow the
  arbiter's output through a 0.15 s first-order lag (the servo, assumed,
  never measured), and the feet are where the body's own IK model puts
  them;
- the body lies on the three feet whose plane has the fourth foot not
  below it (all four when the fourth is within 1 mm: the servos' give and
  the foot pads), the plane nearest its attitude, and the legs carry it
  there quasi-statically every 1 ms; it rests while those feet hold the
  mass's vertical projection;
- when they do not, it turns about their edge nearest the mass (or one
  foot) as an inverted pendulum, α = g·d/L², until another foot reaches
  the floor (an inelastic impact); 80° is a fall. From 2° to 30° of tilt
  takes 180 ms with the mass 3 mm outside (the floor: about 30° in 0.2 s
  once it went);
- not modelled: foot slip, compliance beyond the 1 mm, the servo's torque
  limit, the head and tail, yaw.

What it showed (`test_stream.cpp`, the poses streamed through the link at
50 Hz as the mind streams a walk; measured 2026-10-14, when the stream ran
5 ticks ahead):
- **(a)** a static walk the way the mind is to plan it (legs one at a time
  LB, LF, RB, RF, 0.38 s swings, a 2.4 s cycle, stride 20 mm, step 15 mm;
  the body rolled 10° away from the side about to lift, which puts the
  mass ~13 mm inside each support triangle; the prediction = the planned
  roll through the servo lag) stays up over 4 cycles with no tip, the body
  within 2.4° of the prediction and the corrections at most 1.4° at Kp
  0.99;
- **(b)** the same steps with no body shift: the mass sits on the
  diagonal, each lifting foot takes the body down with it and the body is
  8.0° off the plan with the balance on or off (no fall: the foot comes
  back down in time; on the floor the same, balance off, rocked ±15°);
- **(f)** three feet, the mass 10° (or 5°) of roll inside the triangle, a
  shove toward the lifted foot at 30 or 60°/s: the balance (Kp 0.99 or 0.5,
  the plan as the reference, held) behaves exactly as with the balance
  off, no growing swing; the only case that goes over is the 5° margin at
  60°/s, onto the lifted foot, 12.9°, with or without the loop. With a
  level reference instead of the plan (what the 1.x walk had before the
  sway) the loop pulls the planned lean out on four feet and the body ends
  on its lifted foot, 14.6-17.2°, even after the gentlest shove.

**Joint-space mapping** (`balance_map`). The per-joint gains are the legacy
`adaptiveParameterArray` {roll, pitch} factors in PROGMEM, which are also
byte-for-byte Kilo's legacy EEPROM `ADAPT_PARAM` @128; units are joint degrees
per 57.3° of tilt:

| Joint | pan | tilt | tail | shoulders LF, RF | shoulders RB, LB | knees LF, RF | knees RB, LB |
|---|---|---|---|---|---|---|---|
| roll factor | −60 | −60 | −120 | 60 | −60 | −90 | 90 |
| pitch factor | 0 | −60 | 0 | 30 | 30 | −45 | −45 |

They are applied exactly as legacy `adjust()` applied them to a posture
(Appendix C3), with legacy's deviations expressed through the corrections
(`dR = −corr_roll`, `dP = −corr_pitch`, each times `LEGACY_*_SIGN`, see
"Sign conventions" below):

```
roll term  = |dR|·rF·(1.2 on one side)    tilt and the legs: a symmetric crouch, 1.2× on one side
           =  dR ·rF                      pan and tail
joint     += (roll term − pF·dP) / 57.3   added to the base angle (legacy: frame + adjust)
```

So 1° of `corr_pitch` moves the knees 0.79°, shoulders 0.52° and head tilt
1.05°; 1° of `corr_roll` crouches every leg (shoulders 1.05°, knees 1.57°)
and the lowering side's legs 1.2× as far, so only a fifth of the roll gain is
differential. With Kp at its maximum and Kd 0 the controller reproduces
legacy `adjust()` (no damper) within 0.16° for every joint (host test). In
physical terms, checked against the posture tables: +`corr_pitch` moves the
knees and back shoulders from STAND away from SIT (the front folds, the back
extends: nose down, measured pitch up), and +`corr_roll` crouches the left
legs further than the right (right side up, measured roll up). Worked
through, Kp 0.5, DB 2°: nose up 10° reads pitch −10 → `e` = −8 → `corr_pitch`
= +4 → `dP` = −4 → front and back knees −3.1°, back shoulders +2.1° (front
folds, back extends) → the nose comes down. Right side up 10° reads roll +10
→ `corr_roll` = −4 → `dR` = −(−4)·(−1) = −4 → every leg crouches, the right
pair 1.2× → the right side comes down.

**Expected attitude per posture** (the balance reference), from the legacy
skill headers in `legacy/InstinctNybble.h` (frame count, expected roll, expected
pitch, angle ratio), used verbatim (Kilo's attitude is the legacy `ypr`):

| Posture | Header roll, pitch (legacy) | Kilo `ref` roll, pitch | Balance |
|---|---|---|---|
| `rest` | 0, 0 | 0°, 0° | off (lying down) |
| `sit` | 0, −30 | 0°, **−30°** (nose up) | on |
| `up` (STAND, and `balance`) | 0, 0 | 0°, 0° | on |
| `str` (stretch, a trick) | 0, 15 | 0°, **+15°** (nose down) | on the keys with `BALANCE` (the trick's frames that ask for it) |
| `calib`, `zero` | 0, 0 | 0°, 0° | off |

**Sign test.** Host closed-loop tests (`body/test/test_balance.cpp`) run a
toy plant (in the measured convention: a positive correction raises the
measured value, i.e. lowers the nose or raises the right side): body tilt = disturbance + x, where x follows the correction with a
first-order lag (τ 0.15 s). A 10° step settles at 7.3° = (10 + Kp·DB)/(1 + Kp)
with the defaults; flipping the actuation or the measurement sign drives it
to 18°, and with a large rate gain (Kd 200 ms > τ) the flipped gyro sign
oscillates (12° peak to peak) where the right sign settles. The same loop
closed through `body_tick`, the arbiter and the joint outputs (the plant reads
the knees physically, front fold / back extend = nose down, left crouching
further = right side up, independent of the sign constants) settles at 7.3° pitch / 7.4° roll and runs away to ≈18° with the
sensor flipped. Both axes.

**Sign conventions (verified in P1).**
- **Kilo's attitude is the legacy `ypr`, unchanged.** Legacy `imu.h` reads
  `dmpGetQuaternion(Quaternion*)` (int16/16384), `dmpGetGravity`,
  `dmpGetYawPitchRoll` (the V6_12 active branch, with the reflection) and
  multiplies by `degPerRad`; nothing swaps or negates `ypr` afterwards, and
  `skill.h` uses `ypr[1]` as pitch and `ypr[2]` as roll. The A/B host test
  (`test_attitude.cpp`) runs that path in float32 against the integer
  firmware over 5000 random orientations within ±60° (any yaw): max error
  0.038° pitch, 0.038° roll (the §7 criterion is 1°). TELEMETRY `pitch`/`roll`
  are therefore exactly what the legacy firmware's `ypr` would read.
- **On Kilo nose-DOWN is +pitch and RIGHT-side-up is +roll**, i.e. the
  legacy `ypr` convention. Measured on 2026-10-10 by tilting the whole cat
  by hand with `kilo monitor` (build 975055a): nose up read pitch −74°, left
  side up roll −88°, level +0.9° / −2.7°. (P0 had claimed the opposite on
  both axes without measuring it.)
- **Rates.** `rate_roll = +gyro_x`, `rate_pitch = −gyro_y` are the time
  derivatives of that roll and pitch: checked on the host against the
  quaternion kinematics (`q' = q·(1, ω dt/2)`, body-frame gyro) over 2000
  random orientations within 20° of level (6% worst error, from axis
  cross-coupling at tilt). So the nose rising gives a negative `rate_pitch`
  and the left side rising a negative `rate_roll`, and Kd always damps in the
  direction Kp pushes.
- **Pitch: the legacy skills and gains match.** Every Nybble skill header
  uses nose-down = +pitch: `sit` (nose up) expects −30, the hind-leg `stand`
  −60, `lifted` −75; `buttUp` and `str` (nose down) +15, `dropped` +75.
  Legacy `adjust()` agrees: on a negative (nose-up) pitch deviation it moves
  the legs away from SIT (front folds, back extends), which lowers the nose.
  So the posture references are the header bytes verbatim and the pitch
  gains are used as they are (`LEGACY_PITCH_SIGN = +1` in `core/balance.h`).
- **Roll: the legacy gains are wrong-signed for `ypr`.** Legacy `adjust()`
  crouches every leg by |roll deviation| and the LEFT pair 1.2× harder when
  the deviation is positive. That lowers the left side, which corrects a
  left-side-up tilt, but `ypr` reads left-side-up as NEGATIVE roll. (A
  right-handed sensor cannot have nose-down +pitch and left-up +roll at once;
  on stock legacy the weak 20% roll differential was the wrong-signed axis.)
  So Kilo negates roll before the gains (`LEGACY_ROLL_SIGN = −1`); expected
  roll references stay verbatim (all 0 for the postures). These two
  constants are the only place the convention meets the gains; the host
  plant in `test_balance.cpp` is physical, so flipping either one fails the
  direction and closed-loop tests.

**Attitude without float.** The DMP quaternion is int32 Q30. The firmware takes
the high 16 bits as Q14:

```
gx = 2(qx·qz − qw·qy),  gy = 2(qw·qx + qy·qz),  gz = qw² − qx² − qy² + qz²
```

Each product is Q28 in int32. Each sum is shifted back to Q14 **before**
squaring.

```
pitch = atan2(gx, isqrt(gy² + gz²))     (gy² + gz² is Q28 in int32, isqrt gives Q14)
roll  = atan2(gy, gz)
if gz < 0: pitch = (pitch > 0 ? 180° − pitch : −180° − pitch)    // legacy reflection, kept
```

The reflection matches the active branch of `dmpGetYawPitchRoll` in the
vendored V6_12 header (`USE_OLD_DMPGETYAWPITCHROLL` is not defined). Keeping it
preserves the legacy convention, so the P1 A/B test against today's `ypr` and
the fall-axis classification both behave the same. Rates come from the raw
gyro in the DMP packet.

The DMP-free filter (P5) is in Appendix A.

### 3g. Reflexes and safety

Reflexes are pure state machines in `core/reflex.*`, with full host tests.

**Fall**

| State | Transition / action |
|---|---|
| UPRIGHT → FALLEN | \|roll\| > 75° or \|pitch\| > 75° (`FALL_DEG`) on 6 consecutive fresh samples (120 ms). Epoch bump (a stream ends). REFLEX holds the pose. `EVENT FELL(axis, sign)`. Wait until every body rate < 20°/s on 10 samples. |
| FALLEN → LYING | Still: REST over 1 s, `EVENT LYING`, LIMP 2 s after the REST move, then the reflex lets go. |

The body does not get up by itself (owner's decision 2026-11-22,
`docs/movement-engine.md` decision 1): getting up is the mind's, a `POSE`
stream with `FALL_OK`, which takes the joints from the fall reflex
(`docs/righting.md`: the engine's get-up, a throw over one side caught on
his feet). Since 2026-12-04 the mind asks for it by itself once he has lain
still on a side or his back for 2 s (`Mind::righting_step`: not while
carried or held, in the first 10 s, during the self-measurement, while a
laptop holds control; the battery judged per try), and B1 asks for it by
hand. It is the mind's planned move on the one model; the board gains no
righting reflex.

Fall detection is disabled in CALIB and LIMP, under `IMU_FAULT`, while a
stream with `FALL_OK` plays, and while another reflex holds the joints.

As implemented (`core/reflex.{h,cpp}` for the detector, `fall_step()` in
`core/body.cpp` for the state machine; host test `body/test/test_reflex.cpp`):

- **Trip.** Every fresh IMU sample with |roll| or |pitch| > 75° counts; one
  under it restarts the count; a tick without a fresh sample neither counts
  nor resets. The 6th consecutive sample trips it, so a single bad or
  handled sample never does (P0 finding 8). A pitch fall is one with the
  long axis within 15° of vertical (75° < |pitch| < 105°, folding the
  legacy pitch reflection); anything else over the threshold (a side, the
  back) is a roll fall. `EVENT FELL` arg ±1 (roll, sign of roll) or ±2
  (pitch, sign of pitch), after the epoch bump, so it carries the new
  epoch; a stream playing ends first (`STREAM_STOPPED` 0). A short chirp
  (note 20) as legacy beeped. REFLEX holds the current output
  (`POSTURE_HOLD`).
- **Still.** Every body rate < 20°/s on 10 consecutive samples. Until then
  it holds, however long it is handled.
- **Lying.** Once still (or at once on an `IMU_FAULT`, where nothing can be
  judged): REST over 1 s, `EVENT LYING` (arg = the `FELL` arg), LIMP 2 s
  after the REST move (the fall reflex's own timer), then the reflex lets
  go (detection stays off in LIMP).
- **Owner and goals.** The fall reflex ranks above the warm-boot hold and
  below the watchdog and low-battery reflexes (`RH_FALL`): it does not
  trip while they hold the joints, and if one takes them during a fall the
  fall reflex ends silently (it re-arms when they let go). While it holds
  the joints (TELEMETRY mode FALLEN): goals from older epochs are refused
  STALE as usual; current `SET_POSTURE` (REST included), `SET_HEAD` mode 1,
  `SET_BODY_POSE` and `POSE` without `FALL_OK` are refused `FALLEN`;
  `SET_POSTURE LIMP` (the Pi's emergency stop) ends the reflex and goes
  limp; a `POSE` with `FALL_OK` and the new epoch ends the reflex and
  starts the mind's get-up.
- **Cost.** 6 B of RAM (`Fall`).

**Battery.** A7 reads through a ≈1:2 divider against a 5 V reference, and the
legacy scale is 99 counts per volt, so `LOW_VOLTAGE 650` ≈ 6.57 V (3.28 V per
cell). The scale goes into the EEPROM slot after one meter check. Samples are
taken at 10 Hz and IIR-filtered (α = 1/16, τ ≈ 1.6 s), so motion sag does not
trip thresholds.

| Level | Trip | Clear (hysteresis) | Action |
|---|---|---|---|
| WARN | < 6.5 V for 5 s | > 6.7 V for 10 s | `EVENT LOW_BATTERY(1)` |
| LOW | < 6.2 V for 5 s | > 6.6 V for 10 s | Epoch bump. REFLEX → REST, LIMP after 2 s. Motion goals refused (`REFUSED_LOW_BATT`). Low-battery chirp. `EVENT LOW_BATTERY(2)`. |
| CRITICAL | < 6.0 V for 1 s | (latched until reboot) | LIMP now. `EVENT LOW_BATTERY(3)`. The Pi shuts itself down. |
| no battery | < 3 V | > 5 V | Battery reflexes off (USB bench power), `NO_BATTERY` flag |

**Joint limits** are enforced in the safety stage for every owner. Params can
only narrow them.

**Link watchdog.** Any CRC-valid frame from the Pi resets it, including one
with an unknown type or a wrong length. It arms on the first such frame after
boot: a body nobody has talked to has nothing to stop.

| Since the last valid frame | Action |
|---|---|
| ≥ 0.5 s (`WD_STOP_MS`) | Stage 1. Epoch bump. Stop: a `POSE` stream ends (it had already run dry, held 100 ms and settled, 3d), head released. `EVENT WATCHDOG`. |
| ≥ 1.5 s (`WD_REST_MS`) | Stage 2. REFLEX → REST over 1 s, balance on. |
| REST + 10 s | The watchdog reflex's LIMP timer fires: LIMP. |
| Next valid frame | `EVENT LINK_RESTORED`. The body stays in its current state until the Pi sends a goal with the new epoch. |

Worst case, from the Pi going silent mid-walk to lying down, is
0.5 + 2 + 1 = 3.5 s. From standing it is 2.5 s.

**REST and LIMP.**
- **REST** is only a posture: lying down, with servos powered.
- **LIMP** writes every channel full-off. G41 servos then hold no torque, but
  their electronics stay powered (the board appears to have no servo-rail
  switch; to verify).
- REST never limps by itself. Each reflex that ends in LIMP owns its own timer:
  fall 2 s, low battery 2 s, watchdog 10 s. A body that is already LIMP stays
  LIMP when the watchdog or the low-battery reflex would move it to REST:
  powering servos from an unknown pose to lie down is worse than staying
  limp. The Pi can request either state
  directly.

**Boot.**
- A cold boot stays LIMP, because the servo pose is unknown.
- A warm boot (the PCA9685 is found configured) holds the read-back pose, then
  goes to REST under the watchdog timeline. The body never stands without the
  Pi.

**IMU fault.** The fault is raised when no fresh packet arrives for 10 ticks,
or after 3 consecutive I2C errors. Then balance and fall detection are disabled,
`IMU_FAULT` is set, and an event is emitted. Re-initialisation happens only
when LIMP (3a).

**Hardware watchdog.** 250 ms, enabled after the IMU initialises (3a).

### 3h. Memory budget

Itemised estimates, and today's measured symbols for calibration, are in
Appendix D.

| | Flash | RAM |
|---|---|---|
| Estimate (P2 feature set) | ≈15 KB est. (the P0 build alone measured 17.7 KB, below); P2 ceiling 30 KB (30720 B, next table) | globals ≈1.50 KB + stack 350 B ≈ 1.85 KB |
| Limit | 32256 B (32 KB − 512 B optiboot) | 2048 B |
| Headroom | ≥ 14 KB | ≈200 B |

| Phase | Flash ceiling (`body/tools/size_check.sh FLASH_MAX`) | Globals ceiling |
|---|---|---|
| P0 (incl. fx + integer attitude) | 20 KB (20480 B) | 1540 B |
| P1 | 24 KB (24576 B, the `size_check.sh` default since 2026-10-11; 22 KB before) | 1540 B |
| P2 | 30 KB (30720 B; owner's decision 2026-10-11 after `docs/firmware-size-report.md`: the 24 KB figure was a budget, the hardware allows 32256 B and Kilo ran the 32016 B legacy image; 1.5 KB guard kept) | 1540 B |
| P5 | 30 KB; removing the DMP frees ≈3.5 KB | 1540 B |

**Build flags.** The body is compiled with `-mcall-prologues` (C and C++:
`compiler.cpp.extra_flags` and `compiler.c.extra_flags`, the C++ one also
carrying `-DKILO_BUILD=0x...`) and linked with `-Wl,--relax`
(`compiler.c.elf.extra_flags`), by `kilo flash` (`kilo.tools.flash.compile_cmd`)
and by `body/tools/size_check.sh`, which also fails an ELF built without
them (no `__prologue_saves__`, or a `call`/`jmp` an `rcall`/`rjmp` would
reach). The host tests (g++) do not use them.

**Measured at the P0 integration (default build: ultrasonic and buzzer on,
all P0 messages):** 18164 B flash, 1061 B globals, over the P0 ceiling by
1780 B. The link layer (codec, dispatch, telemetry, events, params) costs
≈4.5 KB, against the 2.3 KB estimated in Appendix D. Turning ultrasonic and
buzzer off saves ≈610 B, `-mrelax -mcall-prologues` ≈430 B; neither closes
the gap. The ceilings are the owner's decision (§8).

**Measured with the P1 balance layer:** 19544 B flash (+1380 B), 1075 B
globals (+14 B for the `Balance` state). `balance_axis_step` is the largest
new function (468 B, plus 116 B for its rounding helper; the mapping is inlined into the tick).

**Measured with the P1 trick player:** 21246 B flash (+1676 B), 1525 B
globals (+450 B: the 448 B store and 24 B of header, upload and player
state, less the arbiter's 22 B `base[]`, gone because crossfades now start
from the output). That leaves 15 B under the globals ceiling: the next RAM
user (head layer, fall reflex) takes the first shrink step below.

**Measured with the P1 fall reflex and head layer** (shrink step 1 taken:
the store is 24 frames, `trick_capacity` 24 in HELLO): **22514 B flash**
(+1268 B; 14 B under the 22528 B P1 ceiling), **1432 B globals** (−93 B:
−112 B store, +10 B `Fall`, +9 B head hold; 108 B under the ceiling, so
616 B for stack and margin, ≈93 B more than before). Flash is now the
tight resource. Getting under the ceiling took: one `under()` helper for
the attitude tests, the head targets copied as sent and clamped by the
safety stage (the layer steps without subtracting the target), the head
hold tagged as owner `PI_HOLD` so a release reuses the hand-over
crossfade, and no saturation on counters that cannot overflow. If the next
feature needs flash, the candidates, in the suggested order (each
a decision for the owner, §8): `-mrelax -mcall-prologues` through
`kilo flash` and `size_check.sh` (≈430 B, a build-flag change everywhere
the body is compiled); raising the P1 flash ceiling toward the P2 one
(24 KB; 32256 B is the hardware limit); dropping the ultrasonic or buzzer
(≈0.4 KB each, features).

**Owner decision 2026-10-11:** the first two are taken. With
`-mcall-prologues` and `-Wl,--relax` the same source is **22092 B flash**
(−422 B), globals unchanged (1432 B); the P1 ceiling is 24 KB (24576 B).
**Measured with the boot epoch** (§3c): **22132 B flash** (+40 B),
**1433 B globals** (+1 B `.noinit`, the epoch in the reset record), 2444 B
under the P1 ceiling.
**Measured with the IR receiver** (2026-10-11, 3a; from 22102 B / 1433 B):
**22548 B flash** (+446 B), **1450 B globals** (+17 B: the decoder state and
the previous `PIND`); `-DKILO_IR=0` gives the bytes back.
**Measured with the P2 gait + IK** (2026-10-11; from 22642 B / 1462 B):
**26938 B flash** (+4296 B: `ik_leg` 818 B, the gait trajectory, the goal
handling and the tick glue; the 2.4 KB estimated in Appendix B6 was low),
**1517 B globals** (+55 B: the `Gait` struct, of which 16 B are this tick's
leg angles). The owner raised the P2 flash ceiling to 30 KB (30720 B) the
same day; globals stay the tight resource (23 B left).

The 1540 B globals ceiling keeps ≥ 508 B for stack and margin. Measured stack
use is reported through a painted canary (`stack_free_min` in STATS); the
static worst case is `body/tools/stack_check.sh` (run by `size_check.sh`):
the deepest call path from `main()` with link-time `-fstack-usage` frames,
plus the deepest ISR (none re-enables interrupts, so they do not nest), must
leave ≥ 128 B. **Measured with the P2 gait** (2026-10-11): 274 B (`main` 133
→ `link_poll` 111 → `config_migrate` 23 → `rd16` 5 → `eeprom_read_byte` 2)
+ 26 B (PCINT2 → `ir_nec_edge`) = 300 B; margin 2048 − 1517 − 300 = 231 B.
Kilo's paint read 238 B free while walking (293 B used): the static bound is
7 B above what the robot has touched, so it is tight, not loose.
**With the bounded spins** (TX wait, I2C budget; same day): 27116 B flash,
1519 B globals (+2 B: the I2C budget), stack 302 B, margin 227 B. **With
the sway's lead and forward placement** (2026-10-13, from 27894 B / 1525 B
/ 214 B): 28224 B flash, 1531 B globals (+6 B: `Gait::lead`, `place[4]`),
stack 309 B, margin 208 B. **With the early touchdown's second tick, held
x and profile descent** (2026-10-13): 28756 B flash, 1536 B globals (+5 B:
`Gait::caught[4]`, `tip_last`), stack 315 B, margin 197 B. **With the
FEET player** (protocol 2.0, 2026-10-14; the gait generator removed):
**26674 B flash** (−2082 B), **1537 B globals** (+1 B: the 71 B `Gait` out,
the 134 B `Feet` in (3d), 4 B of balance reference for TELEMETRY; to stay
under the 1540 B ceiling the link's 66 B frame-encoding buffer and the
tick's 16 B of leg angles moved from globals to the stack, where they are
only held while used), stack 365 B (`main` 128 → `link_poll` 111 →
`send_hello` 20 → `emit` 78 → `clock_micros` 2, + 26 B ISR), **margin
146 B** (from 197 B: the queue costs about 50 B of real headroom). **With
the settle on the support plane and the FEET pitch/roll check**
(2026-10-14): 27368 B flash (+694 B, the plane fit's int32 arithmetic),
globals, stack and margin unchanged (the settle's path, `main` 128 →
`ground_plane` 44 → `cross` 6, is not the deepest). **With the POSE
stream** (protocol 3.0, 2026-11-22: the trick store and player, the FEET
player and the built-in get-up `rc` removed, the POSE player in;
`size_check.sh` on this tree): **27106 B flash** of 30720, **1249 B
globals** (−290 B from 1539: the 360 B trick store and its state and the
134 B `Feet` out, the ≈210 B `Stream` in), stack 365 B (the same deepest
path), **margin 434 B**. RAM is no longer the tight resource; if it
becomes so again, shrink in this order:
1. RX ring 192 → 128 B;
2. TX ring 96 → 64 B.

---

## 4. Protocol specification

`protocol/spec.toml` is the single source of truth. `protocol/gen.py`
generates `protocol/gen/kilo_protocol.h` and `protocol/gen/kilo_protocol.py`
(committed). `protocol/vendor.py` copies them, byte for byte, into
`body/src/proto/` (with the C codec) and `mind/kilo/protocol/` (with the
Python codec): arduino-cli compiles a copy of the sketch, so the body cannot
include `protocol/` by relative path, and the mind is an installed package.
`protocol/test.sh` fails if a copy is stale. The shared C
and Python codecs and the test vectors are in `protocol/c/`, `protocol/py/`
and `protocol/vectors/` (`protocol/README.md`). This section gives the shape;
Appendix E has every byte layout.

**Link.**
- 328P USART0 ↔ Pi PL011 on GPIO14/15, 8N1, no flow control,
  at **250000 baud**.
- Both ends are exact at that rate: on the 328P at normal speed (U2X off)
  with UBRR = 3 (`body/src/hal/uart.cpp`), and on the PL011 with a 48 MHz
  UARTCLK and divisor 12.000. 115200 has a 2.1% error
  on the 328P. 500000 would halve the main-loop slack for no need.
- Worst-case load is 21% upstream and 23% downstream (Appendix B; walking: POSE and TELEMETRY at 50 Hz are 7% and 8% of the line).
- The Petoi CH343 USB adapter (retired) drives the same RX line: **keep it
  unplugged from Kilo while the Pi drives the UART**.

**Framing:**

```
decoded: type u8 | seq u8 | payload (0..60) | crc16 u16 LE        (4..64 B)
wire:    COBS(decoded) | 0x00                                     (≤ 66 B)
CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, no reflection), over type..payload; check("123456789") = 0x29B1
```

- **Why COBS.** 0x00 never occurs inside a frame, so every delimiter is a
  certain resync point, and a dropped byte damages exactly one frame. With a
  start byte plus a length field, a corrupted length can swallow the next good
  frames.
- **Why CRC-16.** It is in the Python standard library as
  `binascii.crc_hqx(data, 0xFFFF)`. On AVR, avr-libc's `_crc_xmodem_update()`
  (inline asm, a few tens of cycles per byte) computes the same polynomial
  without reflection, so with init 0xFFFF it gives CCITT-FALSE. The host build
  uses a portable bitwise version.

**Receiver rules:**
- Read up to 0x00. If more than 66 B arrive first, discard up to the next
  delimiter (`rx_overflow`).
- COBS-decode, check `len ≥ 4`, check the CRC (`rx_crc_err`).
- The payload length must match the type exactly; variable-length types state
  their rule.
- `seq` increments per frame in each direction. A command retry reuses the
  original frame's `seq`, which is what makes de-duplication work.

**Acks and errors.** There is no NACK message. A reply to a command is its
data reply (queries) or an `ACK(seq, type, status)`. Status values:

| Code | Status |
|---|---|
| 0 | OK |
| 1 | BAD_LEN |
| 2 | BAD_ARG |
| 3 | BUSY |
| 4 | UNKNOWN_TYPE |
| 7 | REFUSED_LOW_BATT |
| 8 | REFUSED_FALLEN |
| 9 | EEPROM_BUSY |
| 10 | STALE |
| 11 | UNCALIBRATED |

- **Goals** (`SET_POSTURE`, `SET_HEAD`, `SET_BODY_POSE`,
  `SET_BALANCE`, `SET_EYES`, `BEEP`, `HEARTBEAT`) are never acked. `SET_STREAM`
  is a command. Goals are idempotent, and the mind re-sends active goals at
  5 Hz and immediately on change. Rejections are reported as
  `EVENT GOAL_REFUSED(type << 8 | reason)`, at most one per goal type per
  second. The reason is an ACK status code: STALE 10, BAD_LEN 1, BAD_ARG 2,
  BUSY 3 (a `POSE` while another reflex holds the joints, or in LIMP or
  CALIB), LOW_BATT 7, FALLEN 8, UNCALIBRATED 11 (STAND while the config is
  DEFAULTED), or UNKNOWN_TYPE 4 for a goal this firmware does not implement
  (`SET_EYES` today; in P0 also `SET_HEAD`, `SET_BODY_POSE`, `SET_BALANCE`
  and the 1.x `SET_GAIT`).
- **POSE** (0x11, protocol 3.0) is a Pi → body stream: one key, the pose
  to reach by a body tick, never acked, refreshed, retried or
  de-duplicated, queued in tick order (3d). It is refused like a goal
  (`GOAL_REFUSED(0x11 << 8 | reason)`, at most once per second: BAD_LEN,
  BAD_ARG, STALE, FALLEN, LOW_BATT, UNCALIBRATED, BUSY); a key that is
  already past, more than `pose_max_ahead_ticks` (250) ahead, or with no
  room in the 5-key queue is dropped without a refusal and counted in
  STATS `pose_dropped`.
  Telemetry confirms what took effect: `mode`, owners, `epoch`, `last_rx_seq`.
- **Queries** (`HELLO_REQ`, `PING`, `STATS_REQ`, `PCA_READ`, `CAL_GET`,
  `PARAM_GET`, `EEPROM_READ`; `query = true` in the spec) are answered by their
  data reply only (`HELLO`, `PONG`, `STATS`, `PCA_COUNTS`, `CAL_VALUES`,
  `PARAM_VALUE`, `EEPROM_DATA`). They get an ACK only on failure (for example
  `PARAM_GET` of an unknown id is `ACK BAD_ARG`, a `PCA_READ` I2C error is
  `ACK BUSY`). They are never de-duplicated, and the Pi retries a query with a
  fresh `seq` after 50 ms, up to 3 times.
- **Other commands** (calibration writes, params, stream settings, IMU
  offsets, reboot) get exactly one ACK each. The Pi retries after 50 ms, up
  to 3 times, with the same `seq`.
- A frame with a bad CRC is never acked, because its `seq` and `type` cannot be
  trusted. A CRC-valid frame with an unknown type is acked `UNKNOWN_TYPE`; a
  known Pi → body type with a wrong payload length is acked `BAD_LEN` (a
  command) or refused `GOAL_REFUSED(type, BAD_LEN)` (a goal). Known body → Pi
  types arriving at the body are ignored.
- **De-duplication.** The body caches the `(seq, type, status)` of the last
  executed non-query command for 500 ms (`dedup_window_ms`). A repeat with the
  same `seq` and `type` within that window is re-acked with the cached status
  and not executed again, so a retry after a lost ACK is harmless. The window
  exists because a new mind session (each `kilo` command is a process) starts
  its `seq` afresh; the mind also starts at a random `seq`.
- `CAL_SAVE` and `PARAM_SET persist` are acked when queued. The write itself is
  reported later by `EVENT EEPROM_SAVED`.

**Message index.** Types 0x01-0x7F go Pi → body; 0x80-0xFF go body → Pi. `E`
marks a payload that starts with an epoch byte.

| Type | Name | Kind | Purpose |
|---|---|---|---|
| 0x01 | HELLO_REQ | cmd | Ask for HELLO |
| 0x02 | HEARTBEAT | goal | Keep the link alive |
| 0x03 | PING | cmd | → PONG, for RTT |
| 0x04 | SET_STREAM | cmd | Telemetry, JOINTS and IMU_RAW divisors |
| 0x05 | STATS_REQ | cmd | → STATS |
| 0x06 | PCA_READ | cmd | → PCA_COUNTS (debug and calibration checks) |
| 0x10 | SET_POSTURE | goal E | LIMP, REST, SIT, STAND, STANCE, CALIB, ZERO + transition |
| 0x11 | POSE | stream E | One key of the mind's stream: the pose to reach by a tick (per leg a foot or two joint angles, the head, predicted pitch and roll, support feet; 3d) |
| 0x12 | SET_HEAD | goal E | Hold/release pan, tilt, tail + speed |
| 0x13 | SET_BODY_POSE | goal E | Pitch, roll, height, x-shift |
| 0x14 | SET_BALANCE | goal | Enable, Kp, Kd, dead band, clamp |
| 0x30 | SET_EYES | goal | LED mask + RGB |
| 0x31 | BEEP | goal | Append up to 8 notes to the buzzer queue |
| 0x38 | CAL_GET | cmd | → CAL_VALUES |
| 0x39 | CAL_SET | cmd | Absolute offset for one joint |
| 0x3A | CAL_SAVE | cmd | Queue a slot write |
| 0x3B | CAL_REVERT | cmd | Reload from the slot |
| 0x3C | IMU_OFFSETS_SET | cmd | Write MPU offsets (optionally persist) |
| 0x3D | PARAM_GET | cmd | → PARAM_VALUE |
| 0x3E | PARAM_SET | cmd | Set (optionally persist) a param |
| 0x3F | EEPROM_READ | cmd | → EEPROM_DATA (≤ 56 B) |
| 0x7E | REBOOT | cmd | Watchdog restart of the application (not the bootloader) |
| 0x80 | HELLO | | Versions, build hash, reset cause, last alive tick, capabilities, epoch |
| 0x81 | TELEMETRY | | Layout below |
| 0x82 | JOINTS | | 11 output angles in a16 |
| 0x83 | IMU_RAW | | Raw accel + gyro |
| 0x84 | ACK | | seq, type, status |
| 0x85 | EVENT | | code, arg, tick, epoch |
| 0x86 | CAL_VALUES | | 16 calibration offsets in a16 |
| 0x87 | PARAM_VALUE | | id, value, min, max, default |
| 0x88 | EEPROM_DATA | | addr + bytes |
| 0x89 | PONG | | token, tick |
| 0x8A | STATS | | 23 B of counters (with `pose_dropped`, `pose_underruns`) |
| 0x8B | PCA_COUNTS | | 16 × u16 OFF counts |
| 0x8F | LOG | | Debug builds only |

**TELEMETRY (0x81), 35 B, 25 Hz by default, 50 Hz while the mind streams
a walk or the self-measurement (`SET_STREAM telem_div 1`):**

| Off | Field | Type | Meaning |
|---|---|---|---|
| 0 | tick | u16 | Wraps every 21.8 min; the Pi unwraps it |
| 2 | pitch | i16 a16 | Nose down + (legacy `ypr`), with the legacy reflection |
| 4 | roll | i16 a16 | Right side up + (legacy `ypr`; measured 2026-10-10) |
| 6 | rate_pitch / rate_roll / rate_yaw | 3 × i16 a16/s | |
| 12 | dist_mm | u16 | 0 = no echo |
| 14 | batt_mv | u16 | Filtered |
| 16 | mode | u8 | 0 BOOT, 1 LIMP, 2 IDLE, 3 STREAM (a `POSE` stream holds the joints), 5 FALLEN, 7 LOW_BATT, 8 CALIB, 9 LINK_LOST |
| 17 | owners | u8 | Low nibble: leg owner. High nibble: head owner. 0 IDLE, 1 STREAM, 3 REFLEX, 4 Pi hold (head only). |
| 18 | flags | u16 | bit 0 balance active, 1 IMU_FAULT, 2 servos powered, 3 stream (a `POSE` stream is on), 5 head held, 6 batt warn, 7 link ok, 8 overrun, 9 NO_BATTERY, 10 EEPROM pending, 11 dist fresh, 12 balance held (the geometric balance holds its corrections while a support bit is clear and just after, §3f) |
| 20 | last_rx_seq | u8 | |
| 21 | limited | u8 | What the body could not do as asked this tick: bits 0-3 the legs LF RF RB LB whose pose a joint limit, the slew limit, the end of a servo's travel or the leg's reach cut; bit 4 the head (pan, tilt or tail cut by a limit, the slew or the end of its travel) |
| 22 | ref_pitch / ref_roll | 2 × i16 a16 | The balance reference in use, 0 while the balance is off: the key's prediction plus the body pose under a stream of feet, the key's prediction under joint-angle legs, the pose in STANCE, the posture's otherwise (§3f) |
| 26 | corr_pitch / corr_roll | 2 × i16 a16 | The correction the legs carry this tick (frozen while held; decays to 0 when the balance is off) |
| 30 | pose_queued | u8 | POSE keys waiting in the queue (0 outside a stream) |
| 31 | support | u8 | Bits LF RF RB LB: the feet the balance corrects through (the keys' support bits under a stream; all four in IDLE SIT, STAND, STANCE; none otherwise) |
| 32 | tick_load | u8 | Max tick time since the last telemetry, in 100 µs units |
| 33 | rx_err | u8 | Cumulative, mod 256 |
| 34 | epoch | u8 | Current goal epoch |

**TX priority.** The TX ring is 96 B. The worst single-tick burst at maximum
stream rates is 112 B: TELEMETRY 41 + JOINTS 30 + IMU_RAW 20 + ACK 9 +
EVENT 12 (the UART drains 500 B per tick, so the ring is empty again by the
next one). When a frame does not fit, the body drops IMU_RAW first,
then JOINTS, then TELEMETRY. ACK and EVENT are not dropped for lack of room:
events wait in their 8-deep queue until there is room, and an ACK or query
reply waits for the UART to drain (at most 8 ms; only a stalled TX, i.e. a UDRE
interrupt that never runs, drops one). Drops are reported by a rate-limited
`EVENT TX_DROPPED`.

**Watchdog timing.**
- The mind's link sends `HEARTBEAT` whenever it has sent nothing for
  100 ms. To stop a hung mind from masking itself, **all** traffic the link
  generates on its own (heartbeats, the 5 Hz goal refresh, `HELLO_REQ`
  polling, the `HELLO_REQ` on (re)connect) is sent only while the mind's main
  loop has proved alive within the last 1 s (§5). Goals and commands the mind
  issues are sent at once.
- The body stops motion at 0.5 s and moves to REST at 1.5 s (3g).
- The Pi treats the body as lost after 300 ms without telemetry, and polls
  `HELLO_REQ` at 2 Hz until it answers.

**Boot and reboot detection.** On every boot the body sends an unsolicited
`HELLO` (with `reset_cause` from 3a, `last_alive_tick`, build hash, protocol
version and current epoch) and `EVENT BOOT`. The Pi treats an unsolicited HELLO,
a HELLO whose identity (reset cause, `last_alive_tick`, build) differs from
the last one, or a tick that goes backwards, as a reboot (and clears its
motion goals before anything else can be sent; §5 "Contact"). It then:

1. logs the cause;
2. checks `proto_major`, and refuses to drive and offers to flash on a mismatch;
3. re-sends stream settings and non-default params;
4. adopts the epoch and re-plans its goals.

Flashing over this same UART (GPIO4 reset, optiboot at 115200, verification by
HELLO build hash) is in Appendix F.

---

## 5. Mind software design

The mind runs on the Pi 2 B (4 × Cortex-A7 at 900 MHz, 1 GB RAM) as a
bare-metal C++ kernel on Circle: `kernel/` (`kernel/README.md`), its
portable core in `kernel/mind/` (`kernel/mind/README.md`), the design and
the reasons in `docs/fast-boot.md`. The same core also builds on Linux
(`kernel/host/`, `kilo-mind-host`) and runs there against the virtual body.

The core is a port of the Python mind that ran on Raspberry Pi OS until
November 2026. The Python package `mind/kilo/` (Appendix G) stays on the
laptop for three jobs:

- the `kilo` command, which talks to the kernel over its host channel
  (`kilo --host`, Appendix G "CLI");
- the reference: its link, planner, tricks, perception and behaviour are
  what the C++ is checked against. Generators run the Python on the Python
  tests' cases and write golden vectors that the C++ tests must reproduce
  (`kernel/host/tests/gen_*_vectors.py`; `kernel/mind/behaviour/gen_personality.py`
  compiles the personality from the same files);
- the tools that stay off the robot: the virtual bodies (§6), the log and
  recording tools, the laptop's rigid check of the engine's moves
  (`kilo/tricks/checks.py`). The engine itself is C++ only.

**Body link** (`kernel/mind/link/serial_link`, from `kilo/link/serial_link.py`).
One non-blocking state machine polled from the mind's main loop. It decodes
frames, handles HELLO, TELEMETRY, EVENT and the reply to the one command in
flight, and retries that command after 50 ms, up to 3 times: queries with a
fresh `seq` (answered by their data reply), other commands with the same
`seq` (the body de-duplicates them). Everything it sends on its own
(`HEARTBEAT` after 100 ms of silence, the 5 Hz goal refresh, `HELLO_REQ`
polling) is gated on the main loop's liveness stamp being less than 1 s
old, so a stalled mind trips the body's watchdog instead of being kept
alive by the link.

**Desired-state goals and epoch.** The link stores the desired goals (posture,
head, body pose, balance...), one latched goal per type. It sends a goal on
change and re-sends all active goals at 5 Hz, each stamped with the epoch
that was current when it was set (never re-stamped). On `FELL`, `WATCHDOG`
or `LOW_BATTERY`, and on any epoch change seen in TELEMETRY, an EVENT or
HELLO, it **clears the desired motion goals from older epochs** and adopts
the new epoch; the walker, the trick player and the behaviours decide
afresh. Nothing from before the change is replayed.

**Contact.** A body that may just have rebooted must not get the old goals
(a reboot restarts the epoch at 0, §3c). After every (re)connect, and once
telemetry has been missing for 300 ms, the link sends and refreshes no
motion goal and refuses to send `POSE` until the body is heard on
this connection: a HELLO that proves a reboot (the goals are cleared
first), or a TELEMETRY whose tick has been checked for a restart. What is
left (refreshes sent in the first 300 ms of a reboot on a live connection)
is refused STALE by the body: it boots at a new epoch (§3c "Boot epoch").

**Body state** (`link/body_state`): the latest telemetry with time
unwrapped, link health, the last events, and derived values: upright,
moving, fallen, filtered distance with approach speed, and battery
percentage from a resting 2S curve.

**Behaviour: a minimal behaviour tree under a utility drive selector, ticked at
10 Hz.**

- **Why a behaviour tree.** Personality is many small reactive behaviours
  (startle, follow a face, nap, greet, explore) that preempt one another.
  Selectors re-check higher-priority conditions every tick, sequences express
  multi-step acts, and decorators give cooldowns, timeouts and chance. A
  hierarchical state machine needs a transition for every interruptible pair,
  which tangles at 10-20 behaviours.
- **Why a utility selector.** A pure behaviour tree is deterministic; a pet
  should not be. The root therefore scores top-level behaviours from **drives**:
  - energy: drains with motion, recovers at rest, tied to battery;
  - curiosity: grows when idle;
  - sociability: grows when alone, drops when a face is seen or Kilo is
    petted;
  - arousal: spikes on a startle, then decays.

  Percepts, personality weights from an editable YAML file, and a little noise
  also feed the scores, with hysteresis. Safety branches (fallen, low battery,
  shutdown) sit above the selector.
- **Engine.** The engine is in-house: Sequence, Selector, Parallel,
  Cooldown, Timeout, Action and Condition (`kernel/mind/behaviour/`, node
  for node from `kilo/behaviour/`; the personality YAML is compiled in by
  `gen_personality.py`). The active path is logged when it changes.

**Tricks.**
- Every trick is made by the movement engine when it is asked for
  (docs/movement-engine.md, docs/tricks.md): the original Nybble's 22
  behaviours from its own file (`legacy/InstinctNybble.h`, read at build
  time: `engine/skill.h`), with its timing, the way in from his posture and
  back being the engine's posture moves; and the engine's own designed moves
  (`engine/paw.h`, `stretch.h`, `pee.h`, `rear.h`, `pop.h`). Athletic tricks
  (backflip, roll, jump) are not ported. There is no recorded library.
- The player (`kernel/mind/tricks/player`):
  1. It has the predictor (`engine/predict.h`) follow the move on the model
     from the posture he holds, a slice a loop pass; a move the model says
     tips him, or that asks a leg servo to hold more than it can for longer
     than it can, is refused before anything moves.
  2. It waits for the body to be heard, its epoch and its clock (from
     TELEMETRY), clears the latched `SET_POSTURE` goal and holds any new
     one back while the trick plays (`SerialLink::hold_goal`; a refresh
     would end the stream on the body; LIMP is never held), so a posture
     asked for meanwhile takes effect when the trick ends.
  3. It turns the keyframes into keys (one per keyframe move, a step's
     jump, a hold's end; mirror and speed applied), every leg as joint
     angles and the predicted attitude, the first key reached from wherever
     the joints are. Each key goes out once the one before it is within the
     look-ahead (3 ticks) of the body's tick, so the body always has the
     next one. A reading growing off the predicted path holds the next keys
     until it settles; one past the band stops the trick.
  4. When the body's tick reaches the last key it latches the trick's end
     posture as a `SET_POSTURE` goal, which ends the stream, and the play
     is done.

  Done reasons are the mind's own (`tricks::DoneReason`): DONE (played to
  its last key), STOPPED (`stop()` or a guard: the mind's per-trick tilt
  guards read every TELEMETRY), PREEMPTED (an epoch bump, a reflex or
  another goal ended the stream), FELL (`EVENT FELL`). The IR remote's
  keys start the tricks (`kernel/mind/remote/`).
- Authoring: new moves are made by the mind's engine from the body model
  (`kernel/mind/engine/`: the rear-up, `docs/rear-up-trick.md`), judged on the
  laptop against a model of the body (`kilo.tricks.dynamics`). A live keyframe
  editor that jogs joints was planned and not built. G41 servos have no
  position feedback, so poses cannot be shaped by hand.

**Perception.**
- **Ultrasonic** (12.5 Hz, from telemetry): median of 3, approach speed, and
  `near`, `approaching` and `clear` events.
- **IMU:** picked up, tap/pet, tilted.
- **Camera (P4, not built).** Planned when the mind ran on Linux: its own
  process capturing 320×240 Y-plane frames with picamera2 (CSI) or OpenCV
  V4L2 (USB) and sending detections over a pipe. The bare-metal kernel has
  neither, so this needs a new design. The rates estimated then for a Pi 2 B
  **(est.)**:

  | Detector | Rate |
  |---|---|
  | Motion differencing (160×120) | 15-25 fps |
  | HSV colour blob | 10-20 fps |
  | Haar frontal face (320×240) | 3-6 fps |
  | MobileNet-SSD | ≈0.5-1 fps; only for slow "who is there" checks |

  Head tracking is a P-loop on the detection centre → `SET_HEAD`, so expect
  gentle tracking, not snapping.
- **Microphone (later):** loudness and onset detection only.

**Logging.** The C++ mind's flight recorder keeps every frame
(`kilo record`, `kilo runs --fetch`, which also writes a `.kilolog` per
walk), replayable through the codec. `kilo log summary|replay|plot|walk|trick|run`
analyses offline. Together these close the loop for
learning control: change a gain, walk, plot.

**Flashing tool.** `kilo flash` builds with arduino-cli, runs the size/symbol
harness and refuses to flash if it fails, embeds the git hash, and sends the
image to the C++ mind, which resets the body over GPIO4, programs it over
STK500v1 and verifies by HELLO (docs/fast-boot.md §6; the sequence is in
Appendix F).

### One model

Everything the software knows about Kilo's body is written in one file,
`protocol/spec.toml`: the `LEG_*` parameters (leg lengths, the feet's
spacing) and the `[model]` section. Since 2026-11-21 no other file may type
such a number again (`mind/tests/test_one_model.py` fails if one does).

**What is in it.** The masses and where they sit, the legs' reach, how late
the servos follow (`servo_lag_ms`, `servo_tau_ms`); Kilo's servo zeros
and how the body turns an angle into a servo pulse, which decides the
angles a joint really reaches (`[model.servo]`), his tail (`[model.tail]`),
the outline of his frame (what he sits and lies on: the haunches, the belly)
(`[model.outline]`), the head's size and which way it turns (`[model.head]`:
estimates, the turn inferred from the recorded get-ups), the frame's inertia,
where the distance sensor sits,
how far the body goes for the feet's push (`[model.travel]`, 1 until it is
measured against a wall: `docs/wall-walk.md`); and
`[model.correction]`: the corrections a self-measurement finds (centre of
mass, how much the legs give, legs a little long or short, what the tilt
sensor reads when he stands level). Since 2026-11-22 they hold the numbers
that predict the floor recordings best (`kilo model score`,
docs/model-fit-results.md): the centre of mass 3 mm further back than the
hand measurement, legs that give 4 degrees per kg cm, the tilt sensor reading
2.3 degrees nose down and 0.5 of roll. `[model.about]` says for every number
what it is and where it came from; `kilo model show` prints it in plain words.

**How good it is.** `kilo model score` replays every recorded run in which
the Pi streamed foot positions (walks, trots, crawls, the self-measurement)
through the model and the virtual body, and compares the tilt it predicts
with what Kilo's sensor read: on recordings the fitting never saw, 0.6
degrees rms of pitch and 1.1 of roll (the model before: 2.5 and 1.6).

**Who reads it.** The generator (`protocol/gen.py`) turns the file into
constants for C and Python; `BodyModel` (`mind/kilo/planner/model.py`, and
`kernel/mind/planner/model.h` for the Pi) is the model built from them. The
walk planner, the self-measurement, the virtual body, the tricks' models
(`mind/kilo/tricks/`: sagittal, stance, dynamics, rear_up), the trot's foot placement and
the distance guard all take their body numbers from there. The body firmware
reads the same leg parameters for its own leg arithmetic, and a test checks
that it and the mind compute the same leg (within 0.15 degrees; measured
0.07).

**The views that remain.** Two parts of the mind keep numbers fitted for
themselves that disagree with the model, as named views (`[model.views]`),
so the disagreement is visible in one place. The tricks' own view (its
centre of mass 5 mm to the right) was deleted on 2026-11-22: the tricks, the
rear-up, the moves between postures, the get-up and the state
estimate all read the model itself.

| View | Used by | What disagrees |
|---|---|---|
| `trot` | the trot's foot placement | centre of mass 3.5 mm ahead of the shoulders' middle (the model: 4.4): the trot's effective one, fitted to its rock on the floor |
| `tricks_rigid` | the rear-up's check against the falls of 2026-11-17 | centre of mass 2 mm to the right: a record of Kilo before his right hind shoulder was re-seated |

Deleting a view's table makes its user read the model.

**What is on the model.** Every move: the postures' moves, the walks, the
original's tricks (their poses are the original's angles, their attitudes
and loads the model's), the paw wash, stretch, pee, rear-up and get-up. The
postures themselves are a table of joint angles (the original's), with the
attitude the model predicts in each beside them (`[[postures]]`, checked
against the model by `kernel/host/tests/test_engine.cpp`). The random
mode's small sitting moves are angles drawn around SIT, predicted and
watched like any move. The get-up (B1, `engine/pop.h`, docs/righting.md)
too: its lying rest, each pose's attitude and its servo load from the
model, the settling after its wind-up watched; its throw, which no rest
finder follows, is checked on the laptop by the dynamics on the same
`[model]` (`kilo.tricks.righting --check`: the shape he lies and rolls
on, the head, the friction under him and the centre of mass's height are
model numbers, fitted to the recorded get-ups, each with where it came
from).

**The state estimate and intents** (`docs/intent.md`, `mind/kilo/intent/`,
`kernel/mind/intent/`). Two things read the model at build time and are
generated into the mind (`kernel/mind/intent/gen_intent.py`):

- *The state estimate*, always on and read-only: from every TELEMETRY it
  says whether Kilo is STANDING, SITTING, RESTING, on a side, on his back,
  on end, MOVING or UNKNOWN. The upright states come from the model: the
  3-D rest finder (`kilo.tricks.stance.rest`) on each posture's joints
  gives the attitude the IMU should read, with a tolerance (8 degrees for
  what the model still gets wrong against the recordings, plus three times
  the recordings' spread); the posture last asked for is a prior, never the
  answer. The fallen states come from the attitude alone, in the body's
  conventions (`body/src/core/attitude.h`). Each change is a log line
  (`state: A -> B (...)`), a MARK in the flight recorder and a counter.
  STANDING and RESTING are both level: only the prior tells them apart.
- *Intents*, the only way to stand, sit or rest: the remote's B6 and A7,
  the behaviour's stand, sit and rest, the guard's sit and the laptop's
  POSTURE become `be(STANDING | SITTING | RESTING)`: read the state, take
  the first step toward the goal from a generated table, play it, read the
  state again, go on from where he is; three failed steps and it gives up
  (he stays as he is). A step between the upright states is the movement engine's
  move, made from the model when asked (`engine/posture.h`: the order of
  the leg joints that keeps the centre of mass furthest inside what
  carries him, at least 7.5 mm in the engine's rest finder `engine/rest.h`,
  through another posture when that keeps more; checked on the laptop over
  every band of `kilo.tricks.dynamics`, `mind/tests/test_engine_postures.py`),
  played by the trick player; or the body's own posture change from
  UNKNOWN (the mind does not know the joints to plan from); or,
  from a side or his back, the engine's get-up
  (`engine/pop.h`: a throw over one side, the catch timed by the IMU,
  up to three different tries), a `FALL_OK` stream that takes the joints
  from the fall reflex (`RIGHTING` in `mind/kilo/intent/graph.py`).

**How a measurement gets in.** Remote key C5 pressed twice (Kilo measures himself,
`docs/self-measurement.md`) → `kilo measure fetch` or `kilo measure fit`
writes a `.fit.json` → `kilo model show --fit FILE` compares it with the
model and the views → `kilo model apply FILE --dry-run` shows what would be
written and what it changes for Kilo (where his centre of mass is, each
walk's margins and leans, whether the rear-up's checks still pass, which
views the measurement now agrees with) → `kilo model apply FILE` writes
`protocol/spec.toml` and regenerates everything made from it. It never
commits and never touches Kilo: the suites are run and the card written
afterwards, as for any change. A fitted number is left out when the fit
marks it as not significant or at the fit's limit, or when it is outside
what is plausible for Kilo.

---

## 6. Testing and verification strategy

**Host unit tests (body core).** `body/test/` builds `core/` with
`g++ -std=c++17 -Wall -Wextra -Werror -fsanitize=address,undefined`
(`body/tools/host_tests.sh`), plus the bare-type and float lints. On 32-bit ARM
(the Pi 2 B) libasan needs `-latomic` for its 64-bit atomics;
`body/tools/host_tests.sh` and `protocol/test.sh` probe for that once (the probe
is in `body/tools/common.sh`) and add it only where a plain sanitizer link
fails. It covers:
- fx accuracy;
- the per-robot legacy transfer function vs a transcription of the legacy float
  code, fed the dumped EEPROM;
- IK round trips;
- the POSE player (the queue, keys reached on their tick, a lost key, the
  underrun's hold and settle, the hand-overs) and the balance against a
  plant that tips (3d, 3f);
- arbitration and crossfades;
- the balance closed-loop sign test;
- reflex timelines, including epoch bumps;
- config-slot torn-write recovery;
- the link dispatch against `protocol/vectors/frames.json` (the codec's own
  vectors and 1e6-iteration fuzz run in `protocol/test.sh`).

Appendix H has the per-unit criteria.

**Exact AVR semantics (planned, not done).** The same tests built with avr-g++
and run under simavr. This would catch 16-bit `int` and promotion bugs, and
give real cycle counts and stack high-water marks that replace the estimates in
3a. Today the 16-bit concerns are covered only by the bare-type lint and the
avr-gcc builds, and stack depth only by `stack_free_min` read back from Kilo.

**Virtual body.** `body/test/core_harness.cpp` links `core/` with the host
fakes of its seams (scripted attitude, IMU status and battery counts, recorded
servo counts) and runs main.cpp's tick from stdin; `mind/kilo/vbody/core.py`
puts it on a pty in real time (`python -m kilo.vbody.core`) or, for tests, on
an in-process transport in lockstep with a `SerialLink` on a simulated clock
(one step = one 20 ms tick). `mind/tests/test_corebody.py` drives it through
the real `SerialLink`/`BodyClient`:
- HELLO, contact, telemetry rate, reboot detection (warm boot hold);
- the watchdog stages, to the tick, and STALE refusals after the bump;
- a POSE stream: mode STREAM, the reference and support feet in
  TELEMETRY, a stale epoch refused, the underrun, hold, settle and one
  STREAM_STOPPED;
- the fall reflex from the IMU (FELL, the hold, LYING, LIMP) and a
  `FALL_OK` POSE taking the joints from it;
- SET_BALANCE's enable cleared by an epoch bump and restored by the 5 Hz
  refresh.

**Python tests.** pytest covers:
- the codec vs `protocol/vectors/*.json`;
- property-based round trips of every message;
- the CRC check value;
- the legacy importer, including frame counts, speed-0 handling and mirror;
- the behaviour-tree engine;
- link retries over a lossy fake transport;
- the clearing of desired goals on events.

**Mind kernel tests.** `kernel/host/test.sh` builds the mind core for Linux
and runs its unit tests under the sanitizers, the golden vectors from the
Python reference (§5), the freestanding build, and `kilo-mind-host` against
the virtual body built from the C core, driven by the `kilo` command over
the host channel (kernel/README.md).

**Protocol single source.** `gen.py` output is committed. `protocol/test.sh`
runs `gen.py --check` and `vendor.py --check` and fails on any diff (there is
no CI yet; the check runs when the suite is run).

**Size and symbol harness.** `body/tools/size_check.sh` compiles `body/` (or
checks an existing ELF with `--elf`, which is what `kilo flash` does) against
the phase ceilings `FLASH_MAX` and `GLOBALS_MAX` (3h). It fails if any
forbidden symbol is linked: `HardwareSerial`/`Print`, `TwoWire`, I2Cdev,
`pulseIn`, `tone`, the heap, `String`, soft float or libm. If the sanctioned
float IK fallback is ever used, the float symbols are allowed explicitly
there. It prints the largest symbols on every run. In build mode it then
runs `body/tools/stack_check.sh`, the static stack estimate (3h): a second
build with `-fstack-usage` at link time (the sketch is LTO-compiled, so only
the link-time `.su` files hold the final frames), a call graph from
`avr-objdump -d` (direct calls; tail jumps; indirect calls listed, none
today), the deepest path from `main()` plus the deepest ISR, and FAIL below
128 B of margin (`MIN_MARGIN`).

**Virtual body vs real body.** `mind/tests/test_crosscheck.py` builds the
body's real dispatch (`core/link.cpp` and `core/`) for the host
(`body/tools/build_link_harness.sh`), plays every P0 vector and a set of
sequences (de-dup, params, goals, calibration, reboot) through it and through
`kilo.vbody`, and requires the same replies, statuses and events.

**Hardware-in-the-loop on Kilo.** Checklist H1-H15 (Appendix H) runs per phase,
and the results go in the merge commit message. Highlights:
- H1: flash gives `FLASHED`;
- H2: PCA counts match legacy;
- H5: the watchdog timeline;
- H6: a hang gives `WARM_UNEXPECTED` with no limb jump;
- H7: the fall reflex;
- H9: tick timing.

---

## 7. Phased plan

Order: talking and standing under Pi control (P0), today's chosen tricks (P1),
walking (P2). `OpenCat.ino`
and `src/` were deleted on 2026-11-20; the five headers the tests read are in
`legacy/`.

P0 to P3 were built with the Python mind on Raspberry Pi OS, so their
deliverables and statuses below name its commands (`kilo balance`, `kilo
trick`, `kilo walk`, the systemd service). That mind was replaced by the
C++ kernel (docs/fast-boot.md) and those commands were removed on
2026-11-20; the kernel does the same work, driven by the IR remote and
`kilo --host`.

**P0: protocol + skeleton body.**
- **Deliverables:**
  - The `protocol/` spec, generator and vectors.
  - Body:
    - UART, COBS, CRC;
    - I2C, PCA9685 with read-back, DMP init (pre-watchdog) and FIFO read;
    - the **fx library and integer attitude** (no float anywhere);
    - the reset record (fixed address, top of RAM);
    - config slots with legacy import;
    - built-in postures;
    - HELLO, TELEMETRY (with epoch), EVENT, ACK with de-dup, STATS,
      PCA_COUNTS;
    - calibration, params, `EEPROM_READ`;
    - the two-stage watchdog;
    - battery reflex with hysteresis;
    - the hardware watchdog.
  - Mind: codec, `SerialLink` (three threads), `BodyClient` (postures +
    epoch), CLI `status/monitor/posture/cal/param/flash`.
  - Host tests, virtual body, size harness.
  - **Task: dump the legacy EEPROM 0..282** (done 2026-10-10:
    `body/test/test_kilo_eeprom.cpp`).
- **Removed vs today:**
  - the token protocol and parser, and `newCmd` (468 B RAM);
  - the skill system and I2C-EEPROM skills;
  - setup-sketch paths, TaskQueue and ultrasonic reactions;
  - the RGB effects engine;
  - the IR remote library (≈2 KB, 147 B RAM, 20 kHz ISR); replaced
    2026-10-11, at the owner's request, by a ≈450 B NEC decoder on the
    shared pin-change interrupt that relays keys to the mind (`EVENT IR_KEY`, 3a);
  - HardwareSerial, Print, Wire and I2Cdev;
  - the float library, including float quaternion maths (≈1.3 KB) and
    `beep()` floats.
- **Acceptance:** H1-H6, H8, H10. Flash ≤ 20 KB, globals ≤ 1540 B. REST →
  STAND → SIT → REST from the Pi.

**P1: motor loop, arbitration, tricks, balance.**
- **Deliverables:**
  - the full tick;
  - owners, crossfade, head layer, safety stage, goal epoch;
  - keyframe store, player and upload, with mirror and speed (removed in
    protocol 3.0: the mind plays tricks as POSE keys, §3e);
  - joint-space balance;
  - the fall reflex with `rc` (`rc` removed in protocol 3.0, §3g);
  - ultrasonic via PCINT, eyes;
  - the buzzer (`BEEP` queue + reflex chirps);
  - mind: trick model, importer, the first-version library, uploader, editor,
    logger.
  - Optional baseline: legacy `wkF` subsampled to 22 frames as a looping
    trick.
- **Acceptance:** H7, H9 (looping trick), H11-H12 (H13 moved to P2, see
  §3f "Proportional-only limits H13"). Each first-version trick
  matches the old firmware side by side, in the owner's judgement. Attitude
  agrees with the legacy `ypr` within 1° static (A/B). Flash ≤ 24 KB
  (22 KB until 2026-10-11).
- **Status:**
  - Joint-space balance: done on the host (3c layer 2, 3f): controller,
    legacy gain table, gating, `SET_BALANCE`, TELEMETRY `BALANCE_ACTIVE`,
    `kilo balance`, the vbody mirror. Hardware validation on Kilo
    2026-10-11 (H13 and the sign check).
  - Attitude A/B: the host half passes (0.038° max over 5000 orientations
    within ±60°, against the legacy float path); on Kilo (2026-10-11,
    against a phone level) the new firmware read the board's tilt right.
  - Trick player (on the body until protocol 3.0): done on the host: store, upload with CRC and
    cache check, player with easing, holds, loops, speed and mirror, the
    TRICK owner and its crossfades, end posture, TRICK_DONE reasons,
    gating, per-frame balance, FALL_OK; the mind's uploader and `play()`,
    `kilo trick`, the vbody mirror and the C-vs-vbody cross-check
    (TRICK_DONE on the same tick). `body/test/test_keyframe.cpp` replays
    every library trick (also mirrored and at 1.5×): angles within the joint
    limits, frame timing exactly as the JSON.
  - Flash 21246 B of 22528 B (the ceiling then); globals 1525 B of 1540 B.
    Now 22132 B of 24576 B, 1433 B globals (§3h).

**P2: gait + IK.**
- **Deliverables:** measured geometry; IK, gait, STANCE, geometric balance, bob
  and wag; `kilo walk` with keyboard driving.
- **Acceptance:** H14, H9 while trotting, the IK/gait tests under simavr. WALK,
  TROT and CRAWL start and stop with no visible foot jump on slow-motion video.
  Flash ≤ 30 KB (30720 B; raised from 24 KB on 2026-10-11, §3h).
- **Then cut over:** delete the legacy firmware (done; git history has it).
- **Status (2026-10-11):** body side done on the host: planar IK
  (`core/ik`), gait generator, STANCE, `SET_GAIT`/`SET_BODY_POSE`, geometric
  balance, bob and wag (`core/gait`, `body_tick`, arbiter, link), host tests
  `test_ik.cpp` and `test_gait.cpp` (3d "As implemented in P2"). Flash
  26938 B, globals 1517 B (3h). Not yet done: the leg measurements and the
  sign check on Kilo, tuning, H9/H13/H14 on the floor, the simavr runs.
- **Since 2026-10-14 (protocol 2.0):** the gait generator, its flags (sway,
  early touchdown, forward placement, bob, wag) and `SET_GAIT` left the
  body after the P3 floor runs (3d); the mind plans the steps and streams
  them. Since 2026-11-22 (protocol 3.0) that stream is `POSE`, played by
  `core/stream` (`test_stream.cpp`).

**P3: mind v1 (ultrasonic + IMU personality).**
- **Deliverables:** the behaviour-tree engine, drives, personality YAML, and
  behaviours: explore, nap, startle, greet, pick-up and tap reactions, battery
  wind-down with clean Pi shutdown. A systemd service.
- **Acceptance:** 30 min autonomous with ≤ 2 obstacle contacts; responds to an
  approach within 0.5 s; on CRITICAL battery the Pi shuts down before the body
  limps. No firmware change, or only a P2.x patch.

**P4: camera.**
- **Deliverables:** the detector process and head tracking, with face seen →
  social drive.
- **Acceptance:** measured detector rates documented; tracking with ≤ 0.5 s lag
  at ≥ 4 Hz; Pi CPU < 70%; power logged.

**P5: DMP removal.**
- **Deliverables:** a raw 14 B read and the integer complementary filter
  (Appendix A), behind A/B flag `KILO_IMU_DMP`.
- **Removed:** the DMP image (3062 B) and init/FIFO code (≈0.9 KB); the filter
  adds back ≈0.5 KB. Net ≈ −3.5 KB, and a ≈300 ms faster boot.
- **Acceptance:** static within 1°, trot within 3° RMS of the DMP; fall latency
  no worse; H7, H9 and H13 re-run.

---

## 8. Open questions for the owner

1. ~~**Leg geometry (blocks P2).**~~ Measured by the owner 2026-10-11 (B7):
   L1 45, L2 50 to the centre of the 6 mm-radius foot disc (56 to the tip),
   Lb 123, W 65; front knees bend back, back knees forward (the IK's
   `IK_SIGMA_FRONT` convention). Still open: confirm on Kilo that the
   calibration posture is "upper leg vertical, lower leg at 90°"
   (`LEG_SH_ZERO_DEG`, `LEG_KN_ZERO_DEG`). The joint signs (foot nudge) were
   confirmed on Kilo 2026-10-11.
2. **Battery.** Do one meter reading against the reported `batt_mv` to fix the
   scale. Is a higher-drain pack planned? Petoi warns the stock 1000 mAh pack
   struggles with a Pi aboard, and the thresholds depend on it.
3. **UART and reset wiring.**
   - Measure the TX/RX idle levels on the Pi header with a meter. The Pi's
     GPIO15 must never see 5 V.
   - Is there a capacitor between GPIO4 and RESET? The open-drain reset works
     either way.
4. **Camera.** CSI (which version) or USB? Head- or body-mounted?
5. **Autonomy.** How free should Kilo be: "explore the floor" or "only move
   when asked"? Nybble has no cliff sensor, so this decides whether tables are
   off-limits.
6. **Logging.** Keep 50 Hz telemetry plus JOINTS always on for learning
   (≈2-3 MB/h), or only on demand?
7. **I2C EEPROM (64 KB).** Unused. Keep it reserved, or later use it as a
   body-side log of falls and resets?
8. **Network.** The Pi 2 has no Wi-Fi. USB Wi-Fi dongle (+0.5-1 W) or Ethernet
   for development?
9. ~~Flash ceilings.~~ Resolved 2026-10-10: the ceilings were estimates and
   the measured P0 build is 18164 B, so they are now P0 20 KB, P1 22 KB,
   P2 30 KB (raised from 24 KB on 2026-10-11, see `docs/firmware-size-report.md`; 1.5 KB under the 31.5 KB available before P5's ≈3.5 KB
   DMP saving). Ultrasonic and buzzer stay in P0. 2026-10-11: P1 raised to
   24 KB, and the body is built with `-mcall-prologues -Wl,--relax` (§3h).

---

## Appendix A: DMP-free attitude filter (P5)

Each tick, read 14 B from `ACCEL_XOUT_H` (0x3B), ≈0.4 ms at 400 kHz.

Configuration:
- `CONFIG` DLPF = 3 (44/42 Hz) for anti-aliasing;
- gyro ±500°/s (65.5 LSB per °/s);
- accel ±2 g (16384 LSB/g);
- offsets from the config slot, written to the offset registers at boot.

Angles are held per axis as int32 `a16 << 8`:

```
gyro increment per tick (a16):  Δ = raw · (16/65.5) · 0.02 = raw · 0.004885 ≈ raw · 5/1024   (0.04% error)
accel angle: pitch_acc = atan2(−ax, isqrt(ay² + az²)), roll_acc = atan2(ay, az)   (normalised integer atan2, Appendix B)
             then apply the same gz<0 pitch reflection as 3f
predict:     θ += Δ
correct:     if | |a| − 1 g | < 0.15 g:  θ += (θ_acc − θ) >> 6          // α = 1 − 1/64 ≈ 0.984
```

- The time constant is τ = 0.02·63 ≈ 1.26 s.
- The magnitude gate skips accelerometer correction during impacts.
- Gyro bias is averaged at boot when still. Rates come from the gyro directly.
- Yaw is not estimated (no magnetometer); the Pi integrates `rate_yaw` if it
  needs heading over short periods.
- Cost **(est.)**: 0.5 KB flash, 24 B RAM, ≈0.6 ms per tick.
- Recorded IMU_RAW can be replayed on the laptop through a Python reference filter to tune α
  and the gate before touching firmware.

---

## Appendix B: Derivations

**B1. PCA9685 burst.** Registers `LED0_ON_L` (0x06) to `LED15_OFF_H` (0x45)
auto-increment. Address + register + 64 data bytes = 66 bytes × 9 bit-times =
594 bits, which is 1.49 ms at 400 kHz, plus ≈0.1 ms overhead. The legacy code
does one `setPWM` transaction per servo through Wire (≈0.2 ms each, 2-3 ms in
total) and runs the bus at 500 kHz, above the MPU6050's 400 kHz rating. The
new driver is polled, with a 2 ms timeout per transaction; on timeout it clocks
9 SCL pulses and a STOP, counts `i2c_err`, and skips the step.

**B2. DMP FIFO read.**
- `SMPLRT_DIV = 4` gives a 200 Hz sample rate, and the image's FIFO divisor 1
  gives ≈100 Hz packets of 28 B. Verify by counting.
- Each tick: read `FIFO_COUNT` (2 B), compute `n = count / 28`, read `n·28`
  bytes in ≤ 28 B transactions, and keep the last packet. There is no
  busy-wait for a packet; if `n = 0`, the previous attitude is reused and
  `imu_stale` increments.
- Reset the FIFO if `count % 28 ≠ 0` for 3 ticks in a row, or if
  `count > 200`.
- At 100 Hz there are ≈2 packets per tick: 2 + 56 bytes plus addressing ≈
  0.6 kbit ≈ 1.5 ms with overhead. If the rate turns out to be 200 Hz (4 packets,
  ≈2.8 ms per tick), raise the divisor in the image config or accept the
  longer tick (still < 7 ms total).

**B3. Ultrasonic.**
1. Every 4th tick (80 ms, above the ≈60 ms ring-down of HC-SR04-style
   modules), set D6 as output with `sbi`, high for 20 µs, then input with
   `PCINT22` enabled.
2. The ISR records the rising and falling `micros()` (4 µs resolution =
   0.7 mm) and disables itself.
3. No falling edge within 25 ms (≈4.3 m) → `dist_mm = 0`.
4. Distance = `echo_us · 1715 / 10000` mm (343 m/s, round trip).

Jitter sources are the UART RX ISR (≈3 µs), the buzzer ISR (≈2-3 µs) and
Timer0 (≈5 µs every 1.024 ms): ≤ ≈2 mm in total. The WS2812 update (180 µs with
interrupts off) is never scheduled during an echo. Legacy `pulseIn` blocked for
up to the echo length (≈38 ms with no obstacle), or 1 s if the echo never
started.

**B4. WS2812.** 6 LEDs × 24 bits × 1.25 µs = 180 µs with interrupts off. The
USART holds ≈2 received bytes. At 250000 baud (40 µs per byte), 2-3 bytes can
be lost, which is one frame, caught by the CRC.

**B5. Bandwidth.** Wire size = payload + 6.

| Direction | Stream | Wire B | Rate | B/s |
|---|---|---|---|---|
| Up | TELEMETRY | 41 | 25 / 50 Hz | 1025 / 2050 |
| Up | JOINTS | 30 | 50 Hz max | 1500 |
| Up | IMU_RAW | 20 | 50 Hz max | 1000 |
| Up | ACK/EVENT/LOG | | bursty | ≤ 600 |
| Up | **Worst** | | | **≈5.2 kB/s = 21% of 25 kB/s** |
| Down | POSE | 37 | 50 Hz while walking | 1850 |
| Down | HEAD 16 + POSE 13 + EYES 10 | | 5 Hz (worst 50 Hz) | 195 (1950) |
| Down | HEARTBEAT | 6 | 10 Hz | 60 |
| Down | Commands (calibration, params), stop-and-wait | ≤ 19 | ≤ 1 per 10 ms | ≤ 1900 |
| Down | **Worst** | | | **≈5.8 kB/s = 23%** |

At 115200 the downstream worst case would be ≈50%.

**B6. Fixed-point plan (IK and attitude).**
- **Lengths** are `q2`: a 50 mm link = 200. `d² ≤ 2·400² = 320 000` (int32).
- **Knee:** `num = d² − L1² − L2²`, with |num| ≤ 2·L1·L2 ≈ 80 000. Then
  `c = num·4096/den` is Q12; num·4096 ≤ 3.3e8, which fits int32. Clamp `c` to
  ±4096. `s = isqrt(4096² − c²)` is Q12, from an argument of at most 1.7e7.
- **atan2(y, x) → a16** (all int32 inputs):
  1. Take absolute values.
  2. Shift **both** right by the same amount until `max(|y|, |x|) < 2^15`.
  3. `r = (min << 14) / max` is Q14 in [0, 1]. min < 2^15, so `min << 14` <
     2^29 fits.
  4. Index = `r >> 8` (0..64), fraction = `r & 255`; linearly interpolate the
     65-entry atan table (0..720 a16, 130 B).
  5. Rebuild octant and quadrant.

  Maximum interpolation error ≈ (1/64)²/8 · 0.65 rad ≈ 0.001°. The second IK
  atan2 takes `(L2·s, L1·4096 + L2·c)`, values up to ≈3.3e6, which step 2
  normalises. No extra division is needed, since atan2 is scale-invariant.
- **Sine:** a 65-entry Q14 quarter-wave table (130 B), linearly interpolated,
  error < 1e-4. Input is a16.
- **isqrt32:** bitwise, 16 iterations, ≈60 B.
- **Near full extension:** an error in `c` is amplified by `c/s`. The reach
  clamp at 0.95(L1+L2) keeps the knee bend ≥ ≈25°, so the worst θ2 error is
  < 0.05° **(est.)**.
- **Attitude:** quaternion Q14 (int16) → products Q28 (int32) → sums shifted
  `>> 14` to Q14 → squares Q28, with sum ≤ 2^29 → `isqrt` → Q14 → atan2 as
  above.
- **Cost (est.):** per leg, 3 atan2 (one int32 division each, ≈40 µs) + 1 isqrt
  + 1 division ≈ 0.2 ms, so 0.8 ms per tick for four legs. Flash: tables 260 B,
  fx ≈400 B, IK ≈400 B, gait ≈1 KB.
- **Fallback:** float IK costs ≈1.6 KB of library and 2-3 ms per tick
  **(est.)**.

**B7. Measuring leg geometry.**
- Put Kilo in `calib`. With calipers, measure:
  - shoulder axle centre to knee axle centre (L1);
  - knee axle centre to the floor contact point (L2). If the tip is not on the
    knee-to-tip line, also the offset angle δ, added to θ2.
- Measure front-to-back shoulder-axle spacing (Lb) and the left-right foot
  track (W).
- **Kilo, measured by the owner 2026-10-11** (now the param defaults): L1 =
  45 mm; lower leg 56 mm axle to tip, ending in a disc of radius 6 mm, so
  L2 = 50 mm to the disc centre and the floor is 6 mm below the IK's foot
  point (no offset angle: a disc touches straight down whatever the leg's
  angle, so the IK controls the disc centre and `body_h_mm` is the shoulder
  axle's height above the foot centres, 6 mm less than above the floor); Lb =
  123 mm; W = 65 mm foot centre to foot centre; front knees bend back, back
  knees forward. (The pre-measurement guesses were 50/50/105/60.)

---

## Appendix C: Legacy archaeology

**C1. Leg order LF, RF, RB, LB** for 8-11 and 12-15. `OpenCat.h` does not state
it. Three independent clues:
1. `adjust()` uses `leftQ = (i − 1) % 4 > 1`, which gives 8 = left, 9 = right,
   10 = right, 11 = left.
2. `Skill::mirror()` swaps columns (8,9) and (10,11), so these are the L/R
   pairs.
3. Every posture in `InstinctNybble.h` gives equal values to 8 and 9 and to 10
   and 11 (`rest`: 60, 60, −60, −60), so 8 and 9 are the front pair. The front
   and back limits are mirror images.

**C2. The setup sketch's transfer function.**
- `setPWMFreq(240)` with the 25 MHz nominal oscillator gives prescale 24, so
  244 Hz, a 4.096 ms period and 1 count ≈ 1 µs.
- `ANGLE2PULSE_FACTOR = (2500−500)/180` is integer division (= 11) × 1.0 ×
  1000 = 11000.
- `B_OFFSET = 240/50` (integer division, = 4) × 150 = 600 → stored as 60.
- `zeroPosition = 90 + midShift·dir` and
  `calibratedZeroPosition = zero + calib·dir` are stored as ints.
- So neutral (servo 90°) is ≈1590 counts, not 1500, and the slope is 11
  counts/° rather than 11.1. Kilo's calibration absorbed this, and that is why
  the new firmware imports the stored values instead of recomputing them (3b).
- The `P_SOFT`/`P_HARD` stiffness pulses (`setServoP`) are dropped.

**C3. Legacy balance (`motion.h` `adjust()`).**
- **Error:** `dev = ypr − expectedRollPitch`, with dead bands of 5° roll and 3°
  pitch subtracted using `sign(ypr)`.
- **Gains:** per-joint `{rollFactor, pitchFactor}` / 57.3, giving degrees of
  joint per degree of tilt. Upper legs: roll 1.05, pitch 0.52. Lower legs:
  −1.5×. Head: pan −60, tilt −60, tail −120.
- **Roll term:** uses `|roll|` with signed factors and 1.2× on one side, so it
  is mostly a symmetric crouch with 20% asymmetry (as I read it).
- **Walking:** leg corrections are halved (`POSTURE_WALKING_FACTOR 0.5`).
- **Damping:** the change per update is limited to ±5° (`ADJUSTMENT_DAMPER`).
  This is a slew limit, not a derivative term.
- **Application:** `skill.h` writes `frame + adjust` (`calibratedPWM(j, duty +
  adjust(j))`); `reaction.h`'s `currentAng − currentAdjust` only undoes that
  to recover the unadjusted frame. The new firmware adds its mapping the same
  way (3f).
- **Dead band quirk:** the band is subtracted with the sign of the raw `ypr`,
  not of the deviation; the two differ only when the expected angle is non-zero
  (`sit`). The new firmware uses the sign of the deviation.
- **Sign convention:** the skill headers and the pitch gains assume
  nose-down = +pitch, which is what `ypr` (and Kilo) reads. The roll gains
  correct a left-side-up tilt on positive roll, but `ypr` reads that as
  negative roll, so legacy roll balance was wrong-signed (weakly: only the
  20% left/right differential); Kilo negates it. See 3f "Sign conventions".
- **Rate:** the IMU is read on every 3rd joint write, so the rate depends on
  loop speed.
- It is proportional-only, in joint space.

**C4. Legacy EEPROM items imported by migration (3b).**

| Legacy item | Address | Size |
|---|---|---|
| `CALIBRATED_ZERO_POSITIONS` (CZP) | 96 | int16 × 16, servo degrees |
| `ANGLE2PULSE_FACTOR` (A2P) | 160 | int16 × 16, counts/° × 1000 |
| `B_OFFSET` | 274 | u8, counts / 10 |
| `PCA9685_FREQ` | 275 | u16, kHz |
| `PWM_PIN` | 0 | 16 B |
| `CALIB` | 16 | 16 B |
| `MID_SHIFT` | 32 | 16 B |
| `ROTATION_DIRECTION` | 48 | 16 B |
| `MPUCALIB` | 256 | int16 × 6: accel xyz, gyro xyz offset registers |

**C5. Other legacy facts used.**
- Battery: `LOW_VOLTAGE 650` and the `voltage/99` printout. Full (8.4 V) ≈ 832
  counts, nominal (7.4 V) ≈ 733.
- Behaviour frame counts: `cmh` 22, `dg` 11, `hds` 10, others ≤ 9. No Nybble
  trick uses the IMU-trigger columns.
- Legacy EEPROM usage: 0..282 (config), 320..700 (47 skill entries of
  nameLen + 5 B, 381 B), ≈966..1023 (melodies).

---

## Appendix D: Memory estimates

**D1. Today's build, calibration points** (mega @ 684d0eb: 32016 B, 1620 B
globals):

| Symbol / area | Flash |
|---|---|
| `dmpMemory` | 3062 B |
| `read_IMU()` (float quaternion → ypr) | 1348 B |
| `beep()` (float) | 1236 B |
| `SetRgbEffect` | 970 B |
| Skill loading (4 functions) | ≈1.6 KB |
| `transform` + `calibratedPWM` + `writeAngle` | ≈1.2 KB |
| IR Timer1 ISR | 474 B + decoder; `irparams` 147 B RAM |
| Serial object | 157 B RAM |
| `newCmd` | 468 B RAM |

From the brief: servo path ≈2.1 KB, IMU ≈4.2 KB + image, Wire ≈2.3 KB,
Serial/Print ≈1.4 KB, float library ≈1.6 KB.

**D2. New firmware (all est.; S = soft):**

| Component | Flash | RAM |
|---|---|---|
| Arduino core subset + vectors + crt | 1.0 KB | 15 B |
| UART driver | 0.3 KB | 192 + 96 + 6 B |
| COBS, CRC, codec, dispatch, ACK de-dup cache | 1.5 KB S | 128 + 3 B |
| I2C polled driver | 0.35 KB | 4 B |
| PCA9685 driver + read-back | 0.4 KB | 32 B |
| DMP image / DMP init + FIFO | 3.06 KB / 0.9 KB S | 44 B |
| Attitude (integer) | 0.3 KB | 12 B |
| fx (atan2, sin, isqrt, tables) | 0.7 KB | 0 |
| IK / the POSE player (3.0: ≈210 B, 3d) | 0.4 KB / 1.0 KB S | 40 B |
| Arbiter, layers, safety, goal registers + epoch | 0.9 KB S | 120 B |
| Balance | 0.4 KB | 16 B |
| Reflexes | 0.7 KB S | 24 B |
| PROGMEM postures | 0.15 KB | 0 |
| Config slots, migration, writer (RAM image) | 0.7 KB | 108 B |
| Params | 0.3 KB | 40 B |
| Ultrasonic / eyes / battery | 0.25 / 0.25 / 0.1 KB | 10 / 18 / 6 B |
| Telemetry, stats / event queue (8 × 5) | 0.5 KB | 30 / 40 B |
| Buzzer (Timer2 ISR, note queue, chirps) | 0.4 KB | 20 B |
| reset record (top of RAM) | 0.1 KB | 10 B |
| **Total** | **≈15.4 KB** (S → 18 KB) | **globals ≈1.50 KB** |
| Stack (painted, worst case) | | 350 B |

**D3. Measured at the P0 integration** (avr-gcc 7.3, -Os, LTO): 18164 B flash,
1061 B globals. Of that, the link layer (frame codec ≈0.7 KB, dispatch of every
P0 message, HELLO, TELEMETRY/JOINTS/IMU_RAW, the event queue, STATS, params)
is ≈4.5 KB, about twice the 2.3 KB of the three D2 rows above; the rest
(13.6 KB) was measured before the link existed. See 3h and §8 question 9.

---

## Appendix E: Protocol reference

`protocol/spec.toml` is authoritative. If this table disagrees with it, fix
this table. Offsets are within the payload. `E` = epoch u8.

**Pi → body**

| Type | Payload | B |
|---|---|---|
| 0x01 HELLO_REQ, 0x02 HEARTBEAT, 0x05 STATS_REQ, 0x06 PCA_READ, 0x38 CAL_GET, 0x3A CAL_SAVE, 0x3B CAL_REVERT | (empty) | 0 |
| 0x03 PING | `token u16` | 2 |
| 0x04 SET_STREAM | `telem_div u8` (0 off, default 2 → 25 Hz), `joints_div u8`, `imu_raw_div u8` | 3 |
| 0x10 SET_POSTURE | `E`, `posture u8` (0 LIMP, 1 REST, 2 SIT, 3 STAND, 4 STANCE, 5 CALIB, 6 ZERO), `transition_ticks u8` (0 = param `POSTURE_TICKS`, 25), `flags u8` (bit 0 balance; BALANCE = STAND + this bit) | 4 |
| 0x11 POSE (stream) | `E`, `tick u16` (reach the pose by this body tick), `flags u8` (bits 0-3 `JOINT_LF`..`JOINT_LB`: that leg is joint angles; 4 `BALANCE`; 5 `FALL_OK`; 6 `EASE`), `leg` 8 × `i16` (per leg LF RF RB LB: foot x −480..480 and z 60..440 in q2, + forward of / below the hip; or with its JOINT flag shoulder and knee in a16), `head` 3 × `i16` (pan, tilt, tail a16; −32768 = left to IDLE), `pitch i16`, `roll i16` (a16, predicted, ±480), `support u8` (bits LF RF RB LB) | 31 |
| 0x12 SET_HEAD | `E`, `mode u8` (0 release, 1 hold), `pan i16`, `tilt i16`, `tail i16` (a16; −32768 = not held), `max_speed_dps u16` (0 = safety slew only) | 10 |
| 0x13 SET_BODY_POSE | `E`, `pitch i16`, `roll i16` (a16), `dheight_mm i8`, `xshift_mm i8` | 7 |
| 0x14 SET_BALANCE | `enable u8`, `kp_q8 u8`, `kd_ms u8`, `deadband_deg u8`, `max_corr_deg u8` | 5 |
| 0x30 SET_EYES | `led_mask u8` (0x07 right, 0x38 left, 0x3F all), `r u8`, `g u8`, `b u8` | 4 |
| 0x31 BEEP | `n u8` (1..8), n × (`note i8`, `dur_10ms u8`) | 1+2n |
| 0x39 CAL_SET | `joint u8`, `offset_a16 i16` (absolute, ±25°) | 3 |
| 0x3C IMU_OFFSETS_SET | 6 × `i16`, `save u8` | 13 |
| 0x3D PARAM_GET | `id u8` | 1 |
| 0x3E PARAM_SET | `id u8`, `value i16`, `persist u8` | 4 |
| 0x3F EEPROM_READ | `addr u16`, `len u8` (≤ 56) | 3 |
| 0x7E REBOOT | `magic u16 = 0x4B49` | 2 |

**Body → Pi**

| Type | Payload | B |
|---|---|---|
| 0x80 HELLO | `proto_major u8`, `proto_minor u8` (3.0 since 2026-11-22: POSE replaced FEET and the trick messages), `fw_build u32`, `reset_cause u8` (0 COLD, 1 FLASHED, 2 REQUESTED, 3 WARM_UNEXPECTED), `last_alive_tick u16`, `caps u16` (bit 0 buzzer, 1 IR receiver, 2 DMP, 3 ultrasonic, 4 eyes), `max_payload u8`, `pose_depth u8` (POSE keys the body queues: 5), `joint_count u8` (11), `config_state u8` (0 ok, 1 migrated, 2 defaulted), `epoch u8` | 16 |
| 0x81 TELEMETRY | §4 | 35 |
| 0x82 JOINTS | `tick u16`, 11 × `i16` a16 (−32768 = limp) | 24 |
| 0x83 IMU_RAW | `tick u16`, 6 × `i16` | 14 |
| 0x84 ACK | `seq u8`, `type u8`, `status u8` | 3 |
| 0x85 EVENT | `code u8`, `arg i16`, `tick u16`, `epoch u8` | 6 |
| 0x86 CAL_VALUES | 16 × `i16` a16 | 32 |
| 0x87 PARAM_VALUE | `id u8`, `value`, `min`, `max`, `default` (i16) | 9 |
| 0x88 EEPROM_DATA | `addr u16`, bytes | 2+len |
| 0x89 PONG | `token u16`, `tick u16` | 4 |
| 0x8A STATS | `uptime_s u32`, `overruns u16`, `max_tick_us u16`, `stack_free_min u16`, `rx_crc_err u16`, `rx_overflow u16`, `i2c_err u16`, `imu_stale u16`, `dmp_rate_hz u8`, `pose_dropped u16` (keys dropped: past, too far ahead, no room), `pose_underruns u16` | 23 |
| 0x8B PCA_COUNTS | 16 × `u16` OFF counts (bit 12 = full-off) | 32 |
| 0x8F LOG | ASCII ≤ 60 | var |

**Event codes:**

| Code | Event |
|---|---|
| 1 | BOOT (arg = reset cause) |
| 2 | FELL (±1 roll, ±2 pitch) |
| 4 | LYING (after a fall he is still: REST, LIMP 2 s later; arg = the FELL arg) |
| 5 | LOW_BATTERY (level) |
| 6 | BATTERY_OK |
| 7 | WATCHDOG |
| 8 | LINK_RESTORED |
| 9 | IMU_FAULT |
| 10 | IMU_OK |
| 12 | STREAM_STOPPED (arg 0: a posture, an epoch bump or a reflex ended the POSE stream; 1: its feet settled after an underrun) |
| 13 | GOAL_REFUSED (type << 8 \| reason) |
| 14 | CONFIG_MIGRATED |
| 15 | CONFIG_DEFAULTED (reason) |
| 16 | EEPROM_SAVED |
| 17 | TX_DROPPED (rate-limited) |
| 18 | IR_KEY (NEC command byte \| 0x100 for a held-key repeat; proto 1.3) |
| 19 | POSE_UNDERRUN (the last key reached with none queued; arg = ticks since the last POSE arrived; the hold starts, then the settle) |
| 20 | JOINT_TRAVEL (a joint asked past the end of its servo's travel stopped there; arg = joint id << 12 \| the largest cut in quarter degrees, signed 12 bits; once per run past the end; proto 3.1) |

**Params** (`[[params]]` in spec.toml; stable ids, appended, never
renumbered; each id below `link.param_slots` (20) has a persisted slot in
the config block, 0x7FFF = default). The P0 body implements:

<!-- generated by protocol/gen.py from spec.toml [[params]]: edit the spec, not this table -->
| Id | Name | Default | Min..max | Unit | Meaning |
|---|---|---|---|---|---|
| 0 | `WD_STOP_MS` | 500 | 100..5000 | ms | Watchdog stage 1 (stop, epoch bump) |
| 1 | `WD_REST_MS` | 1500 | 200..10000 | ms | Watchdog stage 2 (REST) |
| 2 | `WD_LIMP_S` | 10 | 1..600 | s | Watchdog REST → LIMP |
| 3 | `XFADE_TICKS` | 10 | 0..100 | tick | Crossfade out of a stream or REFLEX |
| 4 | `POSTURE_TICKS` | 25 | 1..255 | tick | Default IDLE posture transition |
| 5 | `SLEW_MAX_A16` | 160 | 16..800 | a16/tick | Safety-stage slew limit |
| 6 | `BATT_WARN_MV` | 6500 | 5000..8400 | mV | WARN trip |
| 7 | `BATT_WARN_CLEAR_MV` | 6700 | 5000..8400 | mV | WARN clear |
| 8 | `BATT_LOW_MV` | 6200 | 5000..8400 | mV | LOW trip |
| 9 | `BATT_LOW_CLEAR_MV` | 6600 | 5000..8400 | mV | LOW clear |
| 10 | `BATT_CRIT_MV` | 6000 | 5000..8400 | mV | CRITICAL trip (latched) |
| 11 | `TELEM_DIV` | 2 | 0..50 | tick | TELEMETRY divisor at boot (`SET_STREAM` overrides) |
| 12 | `US_PERIOD_TICKS` | 4 | 3..50 | tick | Ultrasonic cadence |
| 13 | `LEG_L1_MM` | 45 | 20..120 | mm | Upper leg, shoulder axle to knee axle (B7; the default is Kilo's, measured) |
| 14 | `LEG_L2_MM` | 50 | 20..120 | mm | Lower leg, knee axle to the round foot's centre (the floor is 6 mm lower; Kilo's, measured) |
| 15 | `LEG_LB_MM` | 123 | 50..200 | mm | Front-back shoulder spacing (Kilo's, measured) |
| 16 | `LEG_W_MM` | 70 | 30..150 | mm | Left-right foot track (Kilo's, measured and fitted) |
| 17 | `LEG_SH_ZERO_DEG` | 0 | -45..45 | deg | Upper link angle at joint angle 0 (θ1_0) |
| 18 | `LEG_KN_ZERO_DEG` | 90 | 30..150 | deg | Knee bend at joint angle 0 (θ2_0) |
<!-- end of the generated params table -->

The two clear levels replace the earlier single `BATT_HYST_MV`, because the
WARN and LOW hysteresis differ (200 and 400 mV). P1 appends `FALL_DEG` (75),
`BAL_KP_Q8`, `BAL_KD_MS`, `BAL_DB_A16`, `BAL_MAX_A16` and `HEAD_HOLD_MS`; P2
the geometry (`L1_Q2`, `L2_Q2`, `LB_MM`, `W_MM`) and the 1.x gait's
`BOB_A16`, `WAG_A16` (never built; the gait left the body in 2.0). The
legacy per-joint balance gains stay a PROGMEM table.

**Worked frames** (in `protocol/vectors/frames.json`, with one or more frames
per message type, generated by `gen.py`):

```
HELLO_REQ seq=0       decoded: 01 00 3e 2e                  wire: 02 01 03 3e 2e 00
SET_POSTURE seq=1     decoded: 10 01 00 03 00 01 b4 f7      wire: 03 10 01 02 03 04 01 b4 f7 00
  (epoch 0, STAND, transition_ticks 0 = default, flags = balance)
```

---

## Appendix F: Operations

**The Pi.** The mind kernel needs no operating-system setup:
`kernel/boot/config.txt` is the whole boot configuration. No Linux runs, so
nothing but the mind's flasher touches GPIO4 (on Raspberry Pi OS the 1-Wire
overlay's bus scans pulsed it and reset the NyBoard). The PL011
runs from a 48 MHz UARTCLK, so 250000 baud is exact (§4). The I2C switch on
the NyBoard stays on "Arduino".

**Reset via GPIO4 (emulated open-drain).** GPIO4 is an input when idle. To
reset, the mind drives it low for 100 ms (`reset_pulse_ms`), then returns it
to input (`kernel/src/seams.h` `CircleResetGpio`). That works whether GPIO4
is AC-coupled to RESET (the falling edge resets) or wired directly (the low
level holds reset). It never drives the line high against the NyBoard's own
reset circuit.

**Flash sequence** (`kilo flash`, `mind/kilo/tools/flash.py`; the mind's side
`kernel/mind/flash/flasher.h`; docs/fast-boot.md §6):
1. On the laptop: `arduino-cli compile --fqbn arduino:avr:uno --output-dir ~/.cache/kilo-build`
   with the size flags of §3h (`body/tools/build_flags.sh`: `-mcall-prologues`
   for C and C++, `-Wl,--relax` for the link) and
   `-DKILO_BUILD=0x<first 8 hex digits of the commit>`, which the body
   reports as `HELLO.fw_build`. A plain arduino-cli build without it reports
   an FNV-1a hash of the compile date and time instead. The reset record
   mixes the compile time in either way, so rebuilding a dirty tree still
   boots as `FLASHED`.
2. The size/symbol harness on that ELF (`body/tools/size_check.sh --elf`):
   flash ≤ 30720 B (the phase ceiling, §3h), globals ≤ 1540 B, no forbidden
   symbol, built with the size flags. Stop on failure.
3. The HEX becomes `body.bin` (raw flash bytes) and `body.json` (build
   hash, size, CRC-32), sent to the mind over the host channel, or written
   to its SD card (`kilo flash --sd`, `kilo card`) for the mind to flash at
   its next boot if `HELLO.fw_build` differs.
4. The mind takes the UART from the link, pulses GPIO4 and talks STK500v1 to
   optiboot at 115200 (it listens about 1 s after an external reset): sync,
   signature, every 128-byte page written and read back. One retry from a
   fresh reset.
5. Back at the link baud, the link restarts and the mind waits for a HELLO
   from the new firmware with `reset_cause = FLASHED` and `fw_build` equal
   to the image's build.

The original Petoi firmware and its built image are in git history only. The
body never writes the EEPROM area that firmware used.

**The Petoi CH343 USB adapter** (retired: nothing here uses it). It and
the Pi share the 328P's single UART: **keep the adapter unplugged from
Kilo**.

---

## Appendix G: Repository layout and CLI

The one map of the repository (checked against the tree on 2026-11-20).
Other READMEs point here. The kernel has its own, finer tables:
`kernel/README.md` for `kernel/` and `kernel/mind/README.md` for the
portable mind core.

```
body/                     the NyBoard firmware (arduino-cli sketch)
  body.ino                empty: main() is ours (src/app/main.cpp)
  src/core/               pure C++ logic, no Arduino/AVR headers, host-tested
                          fx  joints  posture  arbiter  attitude  battery  body (tick + reflexes)
                          config (slots, legacy import)  params  events  notes  reset  sched
                          link (dispatch, ACK/de-dup, HELLO, streams, events)  pgm.h
                          ik  stream (the POSE player, STANCE)  balance  reflex (fall)  ir_nec (IR remote decoder)
  src/hal/                register-level drivers: uart  i2c  pca9685  mpu6050 (+ dmp_image.h)
                          adc  buzzer  clock  eeprom  eyes (WS2812)  gpio.h  sys (reset record, WDT, stack paint)
                          ultrasonic  ir  pcint2 (shared PCINT2 vector)
  src/app/                main.cpp (boot, 50 Hz loop)  link_hal.cpp (core/link's hardware seam)
  src/proto/              VENDORED by protocol/vendor.py: kilo_protocol.h, cobs/crc16/kilo_frame.[ch]
  test/                   host unit tests of core/ (test_*.cpp), check.h, slurp.h (read a repo file),
                          body_fixture.h (the shared config, body and tick input setup),
                          fakes (fake_eeprom, fake_link_hal), tip_plant.h (the tipping plant of
                          test_stream.cpp, 3f),
                          link_harness.cpp and core_harness.cpp (stdin-driven harnesses for mind/tests)
  test/hal/               the real hal/ sources on fake AVR registers: fake_avr.h/.cpp, avr/ and
                          util/ header shims, fake_i2c_devices.h, test_*.cpp
  tools/                  host_tests.sh  size_check.sh  stack_check.sh/.py  build_link_harness.sh
                          build_flags.sh (the size flags, shared with kilo flash)
                          common.sh (shared by the scripts)
protocol/                 spec.toml (the single source)  gen.py  vendor.py  vector_cases.py  doc_check.py
                          test.sh  README.md (its own file list)
  gen/                    kilo_protocol.h  kilo_names.h  kilo_protocol.py   (generated, committed)
  c/                      cobs  crc16  kilo_frame  test_protocol.cpp
  py/                     kilo_link_codec.py  test_codec.py
  vectors/                frames.json  cobs.json  host_frames.json   (generated, committed)
kernel/                   the mind as a bare-metal C++ kernel for the Pi 2 B (Circle); kernel/README.md
  mind/                   the portable mind core (link, planner, tricks, remote, behaviour, guard,
                          power, sound, flash, update, net, record); kernel/mind/README.md
  src/ netboot/ host/     the kernel on Circle, the network loader, the core on Linux against the virtual body
  boot/ keys/ sounds/ tools/  config.txt, the laptop keys, the sound files, make-sd.sh and friends
  circle/                 Circle, a git submodule
mind/                     the Python side (pip install -e mind): the laptop's `kilo` command, and the
                          reference the C++ mind's golden vectors come from
  pyproject.toml  README.md
  kilo/
    protocol/             VENDORED by protocol/vendor.py: kilo_protocol.py, kilo_link_codec.py
    link/                 codec.py (Codec / Decoder, COBS + CRC)  messages.py (pack/unpack by name)
                          consts.py (type codes, statuses, events, params)  transport.py (raw fd,
                          loopback)  serial_link.py (reader/writer threads, goals, commands)
    body/                 state.py (BodyState)  client.py (BodyClient: postures, balance, head,
                          POSE streams, calibration, params, stats; drives the virtual bodies in the tests)
    planner/              the body model and the model's error from the telemetry
    engine/               walking: the gaits, the step clock, the tick solver, the walker
                          estimates, the POSE stream
    tricks/               trick model and timing (to read the recorder's), the original's file reader, the
                          engine's move names (skills.py), the rigid check of its moves (checks.py), the
                          body models (sagittal, stance, dynamics), righting
    behaviour/            behaviour tree, drives, utility selector, personality.yaml, runner
    perception/           ultrasonic + IMU detectors, Percepts aggregator, ring buffer
    logs/                 log reader (JSONL, .kilolog, .krec, .kwalk), summary/replay/plot/walk/trick/run
                          (python -m kilo.logs, kilo log), the flight-recorder format and decode
    vbody/                virtual bodies: sim.py (a Python model; pose.py plays POSE, physics.py walks),
                          core.py (the body's real C core, body/test/core_harness.cpp, in-process or
                          on a pty for kilo-mind-host)
    tools/                flash.py (build, flash through the mind)  body_image.py
    cli.py                the `kilo` command; cli_*.py add one command family each (cal, card, find,
                          host, power, record, sound)
    hostlink.py hostsecure.py hostkey.py   `kilo --host`: the TCP channel to the C++ mind, its
                          Noise KN secure layer, this laptop's key file
    log.py mdns.py calibration.py stepclock.py   the logger thread, mDNS lookup, calibration maths,
                          the test clock (StepClock)
  tests/                  pytest: codec, link rules, state, flash, vbody, the cross-check against the
                          body's C dispatch, planner, walks, tricks, behaviour, perception, logs, the
                          host channel; fixtures/
docs/                     the design (architecture.md), setup (setup.md the dev host, laptop-setup.md),
                          the Pi on the NyBoard (raspberry-pi.md, research notes),
                          the kernel route (fast-boot.md, fast-boot-first-boot.md), topic notes (walking-and-balance,
                          calibration, power, sound, distance-guard, rear-up-trick, firmware-size-report),
                          hardware test procedures and their dated -results.md logs
tools/kilo-hud/           a Claude Code mod that shows Kilo's state beside the chat
legacy/                   five headers of Petoi's original OpenCat firmware, read by tests and the trick
                          importer, not built (legacy/README.md); the rest of that firmware is in git
                          history
LICENSE                   MIT, OpenCat's
```

arduino-cli compiles a sketch's `src/` recursively, which is why the logic
lives under `body/src/`.

**CLI.** `kilo` talks to the C++ mind over its host channel (`--host IP`, or
kilo.local found by mDNS; `kilo/cli_host.py`). `kilo COMMAND --help` is the
reference; this table is the overview.

| Command | Purpose |
|---|---|
| `kilo status [--json]`, `kilo monitor` | The mind, HELLO, state, link counters; live telemetry table |
| `kilo posture limp\|rest\|sit\|stand\|stance\|calib\|zero [--transition TICKS] [--for S]` | Hold a posture (`stance` = the IK standing posture); the mind latches REST after |
| `kilo cal show\|set JOINT DEG\|nudge JOINT DEG\|save\|revert` | Joint calibration through the mind (it relays CAL; docs/calibration.md). *`kilo cal imu`* (IMU offset iteration from IMU_RAW) not yet |
| `kilo flash [--persist] [--image BIN] \| --sd MOUNT` | Build the body firmware and flash it through the mind, or onto its boot card (docs/fast-boot.md §6) |
| `kilo log summary\|replay\|plot\|walk\|trick\|run FILE ...` | Offline log tools (`kilo.logs`; walk, trick, run read a `.krec` from `kilo runs --fetch`) |
| `kilo log --host IP [--lines N] [--previous]` | The mind's log: its history, then live |
| `kilo guard`, `sound`, `power`, `reboot`, `update`, `runs`, `record`, `bench`, `metrics`, `key`, `find`, `card` | The mind's other services, this laptop's key, finding Kilo, its SD card (`kilo --help`) |

---

## Appendix H: Test tables

**H-unit. Host and simavr criteria**

| Unit | Criteria |
|---|---|
| fx | atan2 vs `std::atan2` over a 1000² grid incl. axes, zero and large magnitudes (≤ 0.02°); sin over all a16 (≤ 2e-4); isqrt exact (edges + sampled) |
| joints | Transfer function vs a transcription of legacy float `writeAngle`, using the dumped EEPROM: all 16 joints × every whole degree in limits; exact or ±1 count (listed). Limits, slew. |
| config | Migration accept/reject paths; torn write at every byte offset recovers to the other slot; sequence wrap |
| ik | Round trip on a 1 mm grid ≤ 0.25 mm; ≤ 0.25° vs double; reach clamp; legacy postures plausible. P2: `body/test/test_ik.cpp` (0.11 mm / 0.07° at 50/50 mm; 7 geometries incl. the params' extremes under the sanitizers; clamp on the ray; `up`/`sit`/`rest` FK; STANCE within the joint limits) |
| stream | The POSE player and STANCE (3d). `body/test/test_stream.cpp`, every POSE through the real link path at 50 Hz: STANCE legs, pose terms and foot nudge; the STANCE balance through a four-foot plant (slopes at 0.7×, 1×, 1.6× leg response, a flipped sensor, a pose as the target); the queue in tick order, past, too-far and no-room keys counted, a repeat replacing its tick, never acked; refusals and their 1 s rate limit; the IK of the pose, a lost key, a 60 mm jump paced by the 10°/tick slew; keys far apart reached exactly on their tick, straight or eased; joint-angle legs, the head, a leg changing between a foot and angles, the joint-space balance, TELEMETRY `limited`; the underrun (event arg, a 5-tick hold exact, the settle at the foot's x, `STREAM_STOPPED` 1, a POSE during the hold resuming, joint-angle legs holding); the end by a posture, a fall and a reflex (`STREAM_STOPPED` 0 with the new epoch); the correction's shares; TELEMETRY and POSE at 50 Hz on the 250 kbaud budget; the tipping plant (`tip_plant.h`): its time constant, a walk plan with the body shift (stays up, small corrections), the same steps without it (off the plan), a three-foot shove (the balance never worse than off); fx cost per tick. |
| arbiter | Per-joint priority; crossfade length/monotonicity; head and balance gating; epoch refusal and LIMP/REST exemption. P1 head layer in `body/test/test_reflex.cpp`: slew, timeout, release crossfade, epoch release, no balance on held joints, precedence with STREAM and REFLEX, TELEMETRY |
| balance | Toy-plant closed loop converges; every sign flip diverges; dead band; saturation; slew. Gain table = legacy `adaptiveParameterArray` = Kilo's EEPROM; mapping vs legacy `adjust()` ≤ 0.07° (grid), controller vs legacy ≤ 1° (0.16°); physical direction vs the posture tables; gating by owner, posture, request, epoch bump, IMU_FAULT |
| reflex | Fall 6-tick timing, hysteresis, per-reflex LIMP timers; battery sag spikes don't trip, hysteresis clears; watchdog 0.5 / 1.5 s stages; epoch bump on each. Fall: `body/test/test_reflex.cpp` (6 consecutive samples, a dip restarts, single samples never trip, both sides, back, pitch falls, the hold until still, LYING: REST, LIMP, the reflex lets go; FALL_OK suppression and a FALL_OK POSE taking the joints from the reflex; LIMP/CALIB/IMU_FAULT gating, a stream ended by the fall, STALE/FALLEN refusals, LIMP ends it, a more important reflex takes over) |
| attitude | vs float reference incl. the gz<0 reflection (≤ 0.1°); A/B vs the legacy float32 `ypr` path within ±60° (≤ 1°; 0.038°); gyro rates = d/dt of pitch/roll (sign, ≤ 10%) |
| codec | protocol/vectors both ways; 10⁶-iteration fuzz under ASan; resync on next 0x00; ACK de-dup |

**H-HIL. On Kilo**

| # | Check | Pass |
|---|---|---|
| H1 | Flash from the Pi | HELLO `FLASHED` with matching build, 3/3 |
| H2 | Under legacy firmware put Kilo in `kup`; flash the new firmware (the PCA keeps running); `PCA_READ`; then `SET_POSTURE STAND` (`up`) and `PCA_READ` again | Counts identical ±1 per joint; `CAL_VALUES` = legacy CALIB |
| H3 | Each joint ±10° from STAND | Moves as documented, returns |
| H4 | Command beyond a limit | JOINTS shows the clamp |
| H5 | Stall the mind (then: `kill -STOP` the Python daemon) while walking / standing | Motion stops ≤ 0.5 s + one period; lying down ≤ 3.5 s / 2.5 s; LIMP 10 s later; LINK_RESTORED and epoch refusal on resume |
| H6 | Debug param that hangs the loop | HELLO `WARM_UNEXPECTED` with `last_alive_tick` near the hang; pose held with no jump, then REST |
| H7 | Tip onto each side | FELL, the pose held until still, then LYING (REST, LIMP 2 s later); old goals refused as STALE until the mind re-plans |
| H8 | Bench supply 8.4 → 6.0 V in 0.1 V / 10 s steps, then back up | Trips and clears within ±0.1 V of the meter; no sag trips while trotting at 7.2 V |
| H9 | 10 min trot, 50 Hz telemetry + JOINTS | `max_tick_us` < 12000, 0 overruns, `stack_free_min` > 150 B |
| H10 | 30 min soak, max streams + 5 Hz goals | `rx_crc_err` ≈ 0 (eye updates explain any); seq gaps < 0.1% |
| H11 | Ultrasonic at 10 / 30 / 100 cm | ±1 / ±2 / ±4 cm |
| H12 | Eyes R/G/B/W per side; BEEP scale | Correct LEDs; clean tones; no ultrasonic degradation while beeping |
| H13 | Board tilted 0 → 10° pitch and roll | Body within 3° of level after 1 s. **Not met by the P1 joint-space layer (measured 2026-10-11: ≈0.17° body per degree of correction); deferred to P2 IK levelling by the owner.** P2: geometric levelling in STANCE and a stream of feet on the slope estimate (3f); host plant within 2.5° after 1 s at `kp_q8` 253; on Kilo 2026-10-11: within 2.1° on a 13° board. |
| H14 | Walk 2 m (P2) | Drift < 20 cm **(target)**; 360° turn in place < 20 s; 30 s trot without a fall |
| H15 | Flash the original firmware's image (on 2026-10-10 with `kilo flash --legacy`; the command and the image have since been deleted) | Old `kup`, `kwkF` work with the old calibration |

Results so far:
- 2026-10-10, from the Pi over the CH343 adapter: **H1 passed** (3 flashes,
  HELLO FLASHED with the build hash), **H2 passed** for the import side
  (`cal show` = legacy CALIB; STAND counts recorded, no legacy read-back to
  compare against yet), **H5 passed** with a held posture and the passive
  watch (stop 0.5 s, REST 1.5 s, LIMP 12.5 s), **H15 passed** (`kup`,
  `krest`). H2's legacy count comparison and H6 are still open.
