# Power: light sleep and the battery

Kilo's battery (a 2S Li-ion pack, 1000 mAh, 7.4 Wh) lasts about 15 minutes
of play. Left switched on, it runs flat. This page says where the power
goes, what light sleep switches off, how to measure the difference, and
what the recordings show about play time. Results go in
[power-results.md](power-results.md).

Kilo has no current sensor. The one measure there is: how fast the
battery's voltage falls (mV per minute, from the body's TELEMETRY). The
faster it falls, the more is drawn. Every number below marked **estimate**
is not measured.

## Light sleep

Press **A7** (sleep, column A, top row). Kilo stops, lies down (REST), and
**about 3 seconds later, once he lies still, the servos go off** (the
body's LIMP). From then on he is inert, like a soft toy: pick him up, turn
him over, and nothing moves, because in LIMP the body's fall reflex is off
too. He stays like that until you press a key that moves him. Then, if
**nothing else happens for 30 seconds**, the Pi goes to light sleep as
well:

| What | After A7 (3 s) | Light sleep (30 s more of nothing) |
|---|---|---|
| Servos | off (LIMP: every servo output off). He is already lying down, so nothing falls: the body's own watchdog does the same, REST then LIMP. | off |
| The Pi's CPU | full speed | idles. Awake, the main loop runs 900 times a second and never stops; asleep, it runs every 10 ms and waits in `wfi` (the core's clock stops) in between. |
| Ethernet | on | kept on while a cable is in (the laptop can still fetch recordings). With no cable, the PHY (the chip's cable driver) powers down and wakes by itself when a cable brings a signal; every 10 s it is fully on for 3 s, in case the laptop's port is asleep in the same way. |
| The Pi's green LED (ACT) | as awake | off, but a short flash every 5 seconds, so that asleep does not look like dead. |
| The flight recorder | recording | keeps recording (every TELEMETRY: the battery trace is the measurement). If saving to the card is on, it saves what it holds before he sleeps, and goes on saving while asleep. Nothing is lost by sleeping. |
| His eyes | as awake (green) | dark, but a short dim green blink every 5 seconds (`docs/signals.md`); steady green again when he wakes |
| Sound | as awake | stopped; the mew when he wakes (only heard with a speaker connected) |

The servos go off whether or not a laptop is connected. The Pi's part waits
while one is: a laptop needs the full-speed loop.

The 3 seconds count from when everything has stopped: the walk's planned
stop, a trick coming down, and the lie-down itself (REST takes half a
second). If he is turned over before then and the body's fall reflex
rights him, he ends up standing: then the sleep is called off (he stays
awake and standing), because going limp from standing would drop him.

The body keeps running: its 50 Hz loop, the IMU, the IR receiver, the
link and TELEMETRY at 25 a second. That is how the remote still wakes him.

"Nothing happens" (for the Pi's 30 seconds) means: no key, no laptop
connected or asking anything, nothing moving. Any of these starts the 30
seconds again, but none of them turns the servos back on. A key that moves
Kilo (B6, C5, A4, B4, C4, A6, C6, A5, A1) calls the sleep off.

**He also goes to sleep on his own.** If he lies in REST with the servos on
and nothing happens for **2 minutes** (no key at all, nothing moving, the
A5 behaviour not running, no laptop holding him), he does what A7 does: the
servos off at once, then the Pi's light sleep 30 seconds later. The log
says `power: lying idle in REST for 2 min: asleep as after A7`. A laptop
that is only connected or checking his status (`kilo status`, the HUD) does
not keep him awake for this. He is never laid down by it: standing or
sitting, nothing happens. This catches the case where he was left lying
with the servos on, for example after the Pi restarted for an update while
the body kept him lying in REST.

How the mind knows he lies in REST: the posture it asked for, and the
body's TELEMETRY (servos on, no walk or trick, and none of his feet counted
as standing on the ground: the body counts all four in SIT, STAND and
STANCE, none in REST). After a Pi restart there is no asked posture on
record, so TELEMETRY alone decides. It cannot tell REST from the
calibration postures (CALIB, ZERO) or from the pose the body holds after
it restarts by itself (which may be standing), so then the mind also
wants the distance sensor to see the floor under his nose (40 to 90 mm;
lying it reads 55 to 63 mm) at least once every 2 seconds. Standing, the
floor is not in view, so he is not dropped; lying with no echo at all, he
does not sleep on his own (as before). A laptop holding him in CALIB
counts as activity, so `kilo posture calib --host` is safe.

The constants are in `kernel/mind/power/sleep.h`: `kLimpSettleUs` (3 s),
`kSleepAfterUs` (30 s), `kIdleSleepUs` (2 min).

`kilo power --host` shows the servos apart from the Pi: `state` is the
Pi's (awake, drowsy, asleep), `servos` is what the body reports (on or
off), `limps` how many times light sleep sent LIMP, `idle_sleeps` how many
sleeps began by lying idle.

### Waking him

- **Any key** on the remote wakes the Pi. It is back to full speed at the
  next pass of its loop (within 10 ms). Then the key does what it always
  does: B6 stands him up. Keys that do nothing (C1, a held key, C7)
  only wake the Pi; the servos stay off, A7 still holds, so 30 seconds
  later he sleeps again. Such a key wakes him,
  and the wake's signal is what you get: his eyes steady green again
  (and the mew, with a speaker: docs/sound.md).
- A walk, a turn, a trick or the behaviour key (A4, B4, C4, A6, C6, A1,
  A5) first powers the servos back to REST (a trick cannot start while
  limp), then does its job. B6 and C5 go to their posture directly.
- **A7 again** lies him down again (REST, servos on) and the servos go off
  3 seconds later, as the first time.
- **The laptop**: any connection (`kilo status --host`, `kilo log --host`,
  `kilo power --host`, ...) wakes the Pi and keeps it awake while it is
  connected. The servos stay off. When it disconnects, A7 still holds: 30
  seconds later the Pi sleeps again. A laptop that poses him (`kilo posture
  stand --host`) calls the sleep off.
- Being picked up does not wake him. Waking takes 10 ms, so there is
  nothing to gain by waking early, and a bump would wake him for nothing.

How long a key takes, asleep: the remote's signal (about 70 ms), the body
passing it on (up to 20 ms), the Pi's sleeping pass (up to 10 ms): under
0.1 s. Awake it is the same but for those 10 ms.

### What light sleep cannot switch off

| What | Why |
|---|---|
| The ATmega328P, the IMU, the PCA9685 servo driver, the IR receiver, the ultrasonic sensor | the body firmware has no sleep mode, and there are about 146 bytes of flash left in it. The body must keep running to hear the remote. |
| The servos' own electronics | they sit on the battery directly; LIMP stops the pulses, not their supply. |
| The NyBoard's power LED, the 5 V converter's own losses | hardware. |
| The LAN9514 (the Pi 2 B's USB hub and Ethernet chip) as a whole | putting it in USB suspend needs a USB stack that can resume a device; Circle's cannot, and this kernel scans USB once. Only its PHY powers down. |
| HDMI / the composite video output | the firmware's TV service has no call in the property mailbox the kernel uses. |
| A slower CPU clock | without `CCPUThrottle` Circle already runs the ARM at the firmware's minimum, 600 MHz (`kernel/circle/doc/realtime.txt`; the boot log line `power: ARM ... MHz` shows it). |
| The other three CPU cores | already parked by the firmware (this kernel is single core). |

### The estimate (not measured)

Two parts, very different in size.

1. **The servos.** In the recording of 2026-11-17 (below), Kilo lying in
   REST with the servos powered drained the battery at about **90 mV per
   minute**. The Pi and boards alone, with no servo power, drained it at
   about **7.6 mV per minute** (8044 to 7855 mV in 25 minutes,
   [fast-boot-first-boot-results.md](fast-boot-first-boot-results.md)).
   The two were measured on different days at different charge, so the
   ratio is rough, but the servos holding REST drew several times what
   the Pi does. LIMP takes almost all of that away.
2. **The Pi** (estimate, from the Pi 2 B's published draw, about 1.1 W
   idle under Linux and 2.1 W loaded, [raspberry-pi.md](raspberry-pi.md)):
   the busy loop on one core at 600 MHz becoming `wfi` saves roughly 0.1 to
   0.25 W; the PHY powered down with no cable roughly 0.05 to 0.15 W; the
   LED about 0.01 W. Together about **0.15 to 0.4 W** at 5 V, 0.2 to 0.45 W
   from the battery through the 5 V converter. That is about 10 to 25 %
   of what the Pi and boards draw.

The mind's own low-battery mark (the A5 behaviour lies down in REST to
save the battery below 5 %, 7000 mV, and the eyes turn orange:
docs/distance-guard.md, "Low battery: orange") is judged on the battery at
rest: the highest reading of the last 20 seconds, so the sag of a walk does
not trip it. The body's own trips below are on its raw reading.

So, **estimate**: lying awake in REST, about 90 mV per minute; in light
sleep, about 6 to 7 mV per minute. From 7.6 V to the old low-battery trip at
6.6 V (6.2 V since 2026-11-20) that is about 11 minutes awake against about 2 to 3 hours asleep.
The voltage does not fall at an even rate (a Li-ion pack falls faster
near empty), so take these as the size of the difference, not a forecast.

## How to measure it

You need: the charger, the remote, the laptop with its Ethernet cable,
and about two hours. Nothing has to be timed by you: the robot records
the battery itself, and the laptop reads it whenever you come back.

**Test A: awake, standing** (the "left him on" case)

1. Charge the battery full. Switch Kilo on, no cable in.
2. Press B6 (stand). Leave him for at least 15 minutes (longer is better;
   come back whenever suits you).
3. Plug the cable in, then on the laptop:

   ```sh
   kilo power --host kilo.local
   kilo record fetch --host kilo.local --last 30m
   kilo power ~/kilo-logs/rec-<the time>.krec
   ```

   The first shows the trend over the last 1, 5, 15 and 30 minutes; the
   last one shows the trend per stretch of the recording. Copy both into
   power-results.md.

**Test B: light sleep**

1. Charge the battery full again. Switch Kilo on, no cable in.
2. Press A7. After 30 seconds his eyes go dark and blink dim green once
   every 5 seconds, and the green LED on the Pi goes out and flashes once
   every 5 seconds: he is asleep.
3. Leave him for at least 30 minutes.
4. Plug the cable in (he stays asleep until the laptop connects), then
   the same three commands as in Test A.

**Test C (optional): lying in REST, awake.** The same as Test B with a
kernel built with light sleep off (`make -C kernel KILO_LIGHT_SLEEP=0`,
then `kilo update --host kilo.local`), so A7 is plain REST and the servos
stay on (the switch turns off the whole of light sleep: the servos' part,
the 2-minute idle sleep and the Pi's part). This separates
the servos' part from the Pi's: B against C is the whole of light sleep;
A against C is standing against lying.

What to look at: the `asleep` stretch's mV per minute in Test B against
the `idle` stretch in Test A (and C). The first minute of each stretch is
left out on purpose: the voltage jumps when the load changes.

Also note from `kilo power --host`: `throttled` (0x50005 or any value
with 0x10000 set means the Pi saw under-voltage), the SoC temperature,
and `net_errors` (the PHY refused its power-down: say so).

## Where the power goes in play (the recordings)

From `~/kilo-logs/rec-20261117-214454.krec` (5 minutes: tricks, walks,
then A7 and 2.5 minutes lying in REST), read with `kilo power FILE`:

- **Lying in REST, servos on: about -90 mV per minute**, steady. The whole
  session, walks and tricks included, averaged about -87 mV per minute
  (7916 mV at 12 s to 7497 mV at 299 s). Lying still with the servos on
  cost about as much as playing.
- **Walking**: the voltage sags while he walks and comes back 40 to 240 mV
  (about 110 mV typically) within a few seconds of stopping. With an
  assumed pack and wiring resistance of 0.15 to 0.3 ohm (**estimate**),
  walking draws roughly 0.4 to 0.8 A more than standing while it lasts.
- **Tricks** (rear-up): a 60 to 90 mV sag, the same kind.
- **Standing** stretches were too short (under 90 s) for a slope.
- At about 90 mV per minute, a full pack (8.1 V) reaches the body's
  low-battery trip of the time (6.6 V; 6.2 V since 2026-11-20) in about
  16 minutes: the 15 minutes you see.

**Is the low-battery reflex ending play early?** Not in this recording
(it ended at 7.5 V, no LOW_BATTERY event). The trips (body parameters at the time):
warning 6900 mV (held 5 s), low 6600 mV (REST, then limp 2 s later),
critical 6300 mV. Because walking sags the reading by about 0.1 to 0.25 V,
the low trip can come while trotting when the pack at rest would still
read 6.7 to 6.85 V: about 1 to 2.5 minutes early. Separately, the
remote's rear-up key (A1 now; B2 at the time) refuses below 7400 mV: at 90 mV per minute that is
about 7 minutes into a full pack, so for the second half of a session the
trick is not available.

**Lowered on 2026-11-20** (the owner's call: the pack has its own
protection cutoff, so the software need not stop him early). Every figure
below is a choice, not a measurement; none has run on the robot yet.

| Limit | Was | Now | What happens |
|---|---|---|---|
| Mind: tired (battery at rest) | 7300 mV (20 %) | 7000 mV (5 %) | orange eyes; the A5 behaviour lies down |
| Mind: empty (battery at rest) | about 7090 mV (8 %) | 6600 mV (0 %) | winds down for good |
| Body: warning | 6900 mV | 6500 mV | an event, nothing else |
| Body: low (held 5 s) | 6600 mV | 6200 mV | lies down, then limp; clears above 6600 mV |
| Body: critical (held 1 s) | 6300 mV | 6000 mV | limp until the next power-on |

6000 mV is 3.0 V per cell under load, the usual lowest figure for Li-ion
cells. Not lowered: the rear-up refusal (7400 mV at rest; since 2026-12-03
every trick key's by its own servo load, "A move's battery" below) and the card
flash refusal (6600 mV). So 6600 mV now means three things: the body's LOW
clear level, the card flash refusal floor and the mind's 0 % mark. The mind's two limits come with the kernel; the
body's three need the body firmware flashed. What to watch: weak or slow legs near the end, and whether
the pack's own cutoff comes before 6000 mV (on 2026-10-10 it cut out from
a reading of 6.87 V).

**Cheap things that would extend play time** (none needs body flash):

1. Do not hold the servos when lying: light sleep does this 3 s after A7,
   and 2 minutes after any REST with nothing happening (since 2026-11-21;
   until then 30 s after A7 and never by itself).
2. Find out why REST draws so much. Likely a servo pushing against a hard
   stop or the floor in the REST pose, or the held head (TELEMETRY says
   the head was held, HEAD_HELD, the whole time he lay there). Feel for a
   warm servo or listen for buzzing after A7; compare the REST slope with
   the head released. A REST pose that does not press any joint past
   where the leg can go would cost nothing.
3. Standing holds every servo too, and the balance controller keeps
   making small corrections. Comparing a standing stretch with balance on
   and off (Test A twice) would show what balance costs.

## A move's battery (since 2026-12-03)

Until boot 24 every trick key (rows 1 to 3) was refused below one battery
reading at rest, 7400 mV, chosen for the rear-up, the heaviest move he
has. On boot 24 the battery was at 7345 mV at switch-on and fell: every
trick was refused, a paw wave (hi) as much as the rear-up, while walks,
which have no such gate, ran on down to a reading of 6587 mV under load.

Now each move asks for what its own servo load needs. Every move's start
already logs the most any leg servo carries along it, by the model
(`trick hi: servo load: at most 0.61 kg cm`, `rear_up loads (the model):
at most 1.06 kg cm`). The battery at rest (the highest reading of the last
20 s) must be at least:

- **6600 mV** for a load up to **0.44 kg cm**: what standing up and lying
  down carry (be_standing, be_resting), moves the mind plays at any
  battery above its empty mark (0 %, 6600 mV at rest);
- then a straight line up to **7400 mV at 1.01 kg cm**, the rear-up's
  as the model predicts it today (1.06 on boot 22's model), which keeps
  exactly the margin it had; and on along that line for a heavier move.
  A test fails if a change to the model takes the rear-up below 7400
  (`kernel/host/tests/test_remote.cpp`).

| move (key) | predicted peak load (kg cm, the model today) | needs at rest (mV) | refused on boot 24 at |
|---|---|---|---|
| come_here (C2) | 0.33 | 6600 | 7126 |
| table (B3) | 0.36 | 6600 | 7220 |
| scratch (A2) | 0.43 | 6600 | 7181 |
| handshake (C3) | 0.56 | 6768 | 7204 |
| hi (A3) | 0.61 | 6839 | 7233, 7227, 7036 |
| kick (B2) | 0.72 | 6993 | 7170 |
| rear_up (A1) | 1.01 | 7400 | 7111, 7032, 7004 |

(The loads are the engine's screen of each trick from standing, or
sitting for hi and handshake: `kernel/host/tests/test_skills.cpp` prints
them; the key uses the load of the trick as it is made from where he
is.) With this rule every trick of rows 2 and 3 would have played on boot
24; the rear-up would still have been refused.

**The numbers in `protocol/spec.toml` [battery]**: `move_light_kgcm`,
`move_light_mv`, `move_heavy_kgcm`, `move_heavy_mv`; the code
`kernel/mind/power/battery.h` `move_min_mv()`, used by the remote when the
move is made (`RemoteControl::battery_allows`). The self-measurement keeps
the heavy end, 7400 mV (its poses' loads are not predicted one by one).

**What the recordings say** (the battery reading in TELEMETRY is the
board's own, filtered over about 1.6 s) **[recording]**:

- The rear-up of boot 22 (1.06 kg cm on that day's model) took the reading
  from 7767 and 7760 mV down by 253 and 242 mV.
- The posture moves (0.44 kg cm) sag 30 to 180 mV each (boots 23 and
  24); one after another they add up (boot 23: 7383 at rest, 7065 after
  seven of them).
- A walk at 58 mm/s sags 260 to 330 mV over 20 to 30 s, the level-1 walk
  of boot 24 370 mV (from 6915 to 6743, the pack near empty), boot 23's
  trot 667 mV (from 7207 to 6540). None reached the board's LOW trip (6200
  mV, filtered, held 5 s); boot 24's lowest reading was 6587 mV, lying
  down after the last walk.

So a light trick sags no more than a walk does, and less than the trot:
wherever a walk runs, it runs. The rear-up's 7400 mV is not about the
sag (from 7400 its 250 mV would leave 950 mV above the LOW trip): it is
the servos' strength. The rear-up's hind shoulders are asked for about
1.0 kg cm, past what a servo holds for long (0.90), and servos gave way at 1.27
to 1.30 kg cm on boots 20 and 21 **[recording]**; a servo's torque falls
with its supply voltage **[inferred: hobby servos' torque is rated per
supply voltage; not measured on Kilo]**. That is why the line rises with
the load.

**Seen on boot 24, worth knowing [recording]**:

- Lying in the body's REST after switch-on the reading was 7229 falling to
  7078 mV in 70 s; standing up it rose to 7534 within 4 s. REST loads the
  pack more than standing does (item 2 of the list above): the battery
  "at rest" read while lying in REST is low.
- From 170 s on the reading fell about 10 mV a second while he stood
  still (7225 to 6929 mV in 30 s), against about 1.5 mV a second
  (90 mV a minute) on a fuller pack: the pack near its end, where a
  Li-ion cell's voltage drops fast **[inferred]**. Charge him when the
  eyes turn orange.
