"""The real body core, tick by tick: what the board does with the frames a mind sends it.

kilo.vbody.core runs body/test/core_harness.cpp (the firmware's core/ and link dispatch on host fakes) as a
subprocess, stepped one 20 ms body tick at a time; the frames are built here, so these timelines are the
firmware's own. The mind's end of the link is tested with it in kernel/host (tests/test_link.cpp, and
kilo-mind-host against this core in test.sh). Where kilo.vbody.sim (the Python stand-in) behaves
differently, the C core is right; the differences found are listed in CORE_VS_SIM below and pinned by the
tests that found them.

Skipped when g++ is not available (or the body/ tree is absent).
"""

from __future__ import annotations

import shutil

import pytest

from kilo.engine import pack_pose_feet
from kilo.protocol import kilo_link_codec as C
from kilo.protocol import kilo_protocol as P
from kilo.vbody.core import BUILD_SCRIPT, CORE_BUILD, TICK_S, CoreBody, build_harness

pytestmark = pytest.mark.skipif(
    not BUILD_SCRIPT.exists() or shutil.which("g++") is None or shutil.which("gcc") is None,
    reason="needs body/ and a host C/C++ compiler")

EV = P.EventCode
R = P.GoalRefusedReason
F = P.TelemetryFlags
LIMP, REST, SIT, STAND, STANCE = (int(P.Posture[n]) for n in ("LIMP", "REST", "SIT", "STAND", "STANCE"))
OFF = -32768
HOLD = 0xFE  # core/posture.h POSTURE_HOLD: IDLE holds the warm-boot snapshot
RH_WATCHDOG, RH_FALL = 3, 2  # core/body.h ReflexHolder
OWN_IDLE, OWN_STREAM, OWN_REFLEX = 0, 1, 3

# Where the Python vbody (kilo.vbody.sim) and the C core disagree (the core
# is right). Kept here so the next vbody pass has the list in one place.
CORE_VS_SIM = """
- fall: the core's timeline follows the IMU: 6 samples over 75 deg -> FELL,
  holding the pose until 10 still samples -> LYING (REST, EVENT LYING, LIMP
  2 s after the 1 s REST move, then the reflex lets go). The sim's
  trigger_fall() holds a fixed 1 s whatever the attitude (no detector; its
  physics "falls" past 35 deg of tilt), then the same LYING timeline.
- POSE: the core's first key of a stream is moved toward from the joints'
  outputs in joint space; the sim starts each stream on a new physics
  standing on STANCE's feet and moves toward the first key in foot space.
  The sim does not balance joint-mode legs in joint space (their
  corrections decay), and its head values go straight to the key's (the
  core moves them from the joints' outputs). Events, refusals, drops, the
  hold and the settle agree (test_crosscheck.py test_pose_stream).
- REBOOT: the PCA9685 keeps driving through the AVR's reset, so the core
  boots warm: the warm-boot hold keeps the pose, then IDLE holds it (posture
  HOLD, mode IDLE, servos powered). The sim's reboot() is a cold power-on
  state (LIMP).
- watchdog: the core counts the tick a frame arrives in, so the stop is 24
  ticks after that tick (0.48-0.5 s after the frame), REST 74, LIMP 623
  (the REST tick already counts the LIMP timer down); the sim measures
  0.5 / 1.5 / 12.5 s from the frame's arrival. At most a tick apart.
- events: the core sends EVENTs in link_tick (the same or the next tick),
  the sim at once (test_crosscheck.py normalises that).
- SET_BALANCE enable cleared by an epoch bump: the sim kept it; aligned in
  this change (kilo.vbody.sim VirtualBody._epoch_bump).
"""


@pytest.fixture(scope="module")
def binary(tmp_path_factory):
    return build_harness(tmp_path_factory.mktemp("core") / "core_harness")


class Board:
    """The core and the frames sent to it: every step also sends a heartbeat, but in a ``quiet`` one."""

    def __init__(self, binary, **kw):
        self.core = CoreBody(binary, pump=False, **kw)
        self.seq = 0
        assert self.until(lambda: self.core.frames("HELLO"), 1) is not None  # the boot
        self.step(3)

    def send(self, msg) -> None:
        self.seq = (self.seq + 1) & 0xFF
        self.core.feed(C.encode_message(msg, self.seq))

    def step(self, n: int = 1, quiet: bool = False) -> None:
        for _ in range(n):
            if not quiet:
                self.send(P.Heartbeat())
            self.core.step(1)

    def until(self, pred, timeout_s: float, quiet: bool = False) -> int | None:
        """Step until pred(); the ticks it took, None after timeout_s of body time."""
        for i in range(ticks(timeout_s) + 1):
            if pred():
                return i
            self.step(quiet=quiet)
        return None

    def ask(self, msg, reply: str):
        """A query's answer."""
        n = len(self.core.frames(reply))
        self.send(msg)
        assert self.until(lambda: len(self.core.frames(reply)) == n + 1, 0.2) is not None
        return self.core.frames(reply)[-1][1]

    def dump(self) -> dict:
        return self.core.dump()

    @property
    def tel(self) -> P.Telemetry:
        return self.core.frames("TELEMETRY")[-1][1]

    def events(self, name: str) -> list[P.Event]:
        return [e for _, e in self.core.events(name)]

    def refused(self, goal: str, reason: str) -> list[P.Event]:
        arg = (int(P.MsgId[goal]) << 8) | R[reason]
        return [e for e in self.events("GOAL_REFUSED") if e.arg & 0xFFFF == arg]

    def posture(self, posture: int, epoch: int | None = None) -> None:
        self.send(P.SetPosture(epoch=self.dump()["epoch"] if epoch is None else epoch, posture=posture))

    def take(self, posture: int) -> None:
        """Ask for the posture and step until he is in it."""
        self.posture(posture)
        assert self.until(lambda: (d := self.dump())["posture"] == posture and not d["idle_moving"], 2) is not None

    def balance(self) -> None:
        self.send(P.SetBalance(enable=1, kp_q8=128, kd_ms=30, deadband_deg=2, max_corr_deg=15))


@pytest.fixture
def board(binary):
    made = []

    def make(**kw) -> Board:
        made.append(Board(binary, **kw))
        return made[-1]

    yield make
    for b in made:
        b.core.close()


def ticks(seconds: float) -> int:
    return round(seconds / TICK_S)


# ---- HELLO, telemetry, a posture --------------------------------------------------------

def test_hello_and_telemetry(board):
    b = board()
    (_, h), = b.core.frames("HELLO")
    assert (h.reset_cause, h.fw_build, h.epoch, h.joint_count) == (P.ResetCause.COLD, CORE_BUILD, 0, P.JOINT_COUNT)
    assert h.caps & P.HelloCaps.DMP and h.config_state == P.ConfigState.OK
    assert [e.arg for e in b.events("BOOT")] == [P.ResetCause.COLD]
    # TELEMETRY at TELEM_DIV 2: 25 per second of body time.
    n = len(b.core.frames("TELEMETRY"))
    b.step(50)
    assert len(b.core.frames("TELEMETRY")) - n == 25
    assert b.tel.mode == P.Mode.LIMP and b.tel.flags & F.LINK_OK and not b.tel.flags & F.SERVOS_POWERED
    assert b.ask(P.HelloReq(), "HELLO").fw_build == CORE_BUILD
    # The core's STATS: 100 Hz DMP packets as the harness feeds them.
    assert b.ask(P.StatsReq(), "STATS").dmp_rate_hz == 100


def test_set_posture_stand(board):
    b = board()
    b.posture(STAND)
    b.step(1)
    d = b.dump()
    assert d["posture"] == STAND and d["idle_moving"] and d["mode"] == P.Mode.IDLE
    # POSTURE_TICKS (25) of cosine easing from limp, then settled.
    assert b.until(lambda: not b.dump()["idle_moving"], 1) == 24
    d = b.dump()
    assert OFF not in d["out"] and set(d["owner"]) == {OWN_IDLE}
    b.step(2)
    assert b.tel.mode == P.Mode.IDLE and b.tel.flags & F.SERVOS_POWERED


def test_a_reboot_keeps_the_pose(board):
    b = board()
    b.take(STAND)
    b.send(P.Reboot(magic=P.REBOOT_MAGIC))
    assert b.until(lambda: len(b.core.frames("HELLO")) == 2, 1) is not None
    h = b.core.frames("HELLO")[-1][1]
    assert h.reset_cause == P.ResetCause.REQUESTED and h.epoch == 1  # boot epoch: last + 1
    # The PCA kept driving: the warm-boot hold keeps the pose, and hands it to IDLE once the Pi is heard.
    d = b.dump()
    assert OFF not in d["out"] and d["posture"] == HOLD  # (the sim's reboot goes LIMP)
    b.step(5)
    assert b.dump()["holder"] == 0 and b.dump()["mode"] == P.Mode.IDLE


# ---- the link watchdog ------------------------------------------------------------------

def test_watchdog_timeline_and_stale_goals(board):
    b = board()
    b.take(STAND)
    b.step(1)
    e0 = b.dump()["epoch"]
    # The mind goes quiet. Stop: WD_STOP_TICKS (25) counted from the tick the last frame arrived in (that
    # tick counts as 1), so 24 ticks = 0.48 s after it.
    assert b.until(lambda: b.dump()["wd_stage"] == 1, 2, quiet=True) == 24
    wd, = b.events("WATCHDOG")
    assert wd.epoch == e0 + 1
    d = b.dump()
    assert d["wd_since"] == 25 and d["mode"] == P.Mode.LINK_LOST and d["posture"] == STAND
    # REST at 1.5 s (the watchdog reflex lies down over 1 s) ...
    assert b.until(lambda: b.dump()["wd_stage"] == 2, 2, quiet=True) == 74 - 24
    d = b.dump()
    assert (d["holder"], d["reflex_posture"], d["posture"]) == (RH_WATCHDOG, REST, REST)
    assert set(d["owner"]) == {OWN_REFLEX}
    # ... and LIMP WD_LIMP_S (10 s) after the end of that 1 s move; the REST
    # tick already counts the timer down once: 549 ticks after REST.
    assert b.until(lambda: b.dump()["wd_stage"] == 3, 12, quiet=True) == 50 + 500 - 1
    d = b.dump()
    assert d["out"] == [OFF] * 11 and d["reflex_posture"] == LIMP
    b.step(2, quiet=True)
    assert b.tel.mode == P.Mode.LINK_LOST
    # The mind is back: its heartbeat gives LINK_RESTORED, the reflex lets go
    # and the body stays limp until a goal of the new epoch.
    assert b.until(lambda: bool(b.events("LINK_RESTORED")), 1) is not None
    b.step(3)
    d = b.dump()
    assert (d["wd_stage"], d["holder"], d["mode"]) == (0, 0, P.Mode.LIMP)
    assert b.tel.mode == P.Mode.LIMP and b.tel.flags & F.LINK_OK
    # A goal stamped before the bump is refused STALE; with the new epoch it goes through.
    b.posture(STAND, epoch=e0)
    assert b.until(lambda: bool(b.refused("SET_POSTURE", "STALE")), 1) is not None
    assert b.dump()["posture"] == LIMP
    b.take(STAND)


# ---- the POSE stream --------------------------------------------------------------------------------

def test_pose_stream(board):
    """POSE a few ticks ahead puts the core in mode STREAM with the reference and the support feet in
    TELEMETRY; a stale epoch is refused; when the stream stops the core underruns, holds, settles and ends
    the stream with STREAM_STOPPED arg 1 (kilo.vbody.pose is the Python stand-in)."""
    b = board()
    b.balance()  # the reference reads 0 while the balance is off
    b.take(STANCE)
    epoch = b.dump()["epoch"]

    def send(ahead, epoch=epoch, roll=0, support=0xF):
        t = (b.tel.tick + ahead) & 0xFFFF
        b.send(P.Pose.unpack(pack_pose_feet(epoch, t, [0] * 4, [76] * 4, 0, roll, support)))

    send(3, epoch=(epoch + 5) & 0xFF)
    assert b.until(lambda: b.refused("POSE", "STALE"), 1) is not None
    for _ in range(20):
        for ahead in range(2, 5):
            send(ahead, roll=-3 * 16)
        b.step(1)
    assert b.tel.mode == P.Mode.STREAM and b.tel.flags & F.STREAM and b.tel.owners & 0xF == P.Owner.STREAM
    assert b.tel.ref_roll == -3 * 16 and b.tel.support == 0xF and b.tel.pose_queued >= 1
    d = b.dump()
    assert d["stream_state"] == 1 and d["pose_dropped"] == 0
    assert b.until(lambda: b.events("POSE_UNDERRUN"), 1) is not None
    assert b.events("POSE_UNDERRUN")[0].arg >= 1
    assert b.until(lambda: b.events("STREAM_STOPPED"), 2) is not None
    assert b.events("STREAM_STOPPED")[0].arg == 1
    b.step(5)
    assert b.tel.mode == P.Mode.IDLE and b.dump()["pose_underruns"] == 1


# ---- the fall reflex ---------------------------------------------------------------------------

def test_fall_reflex_timeline(board):
    """FELL, the pose held until he is still, then LYING: REST, LIMP 2 s
    after the 1 s REST move, and the reflex lets go. No get-up: that is the
    mind's (a POSE with FALL_OK)."""
    b = board()
    b.take(STAND)
    e0 = b.dump()["epoch"]
    b.core.set_attitude(roll_deg=85)
    # 6 consecutive samples over 75 deg (120 ms); FELL +1 (roll), epoch bump.
    assert b.until(lambda: b.dump()["fall_state"] == 1, 1) == 6
    b.step(1)  # the event goes out in the next tick's link_tick
    fell, = b.events("FELL")
    assert fell.arg == 1 and fell.epoch == e0 + 1
    d = b.dump()
    assert (d["holder"], d["mode"], set(d["owner"])) == (RH_FALL, P.Mode.FALLEN, {OWN_REFLEX})
    # A posture goal of the new epoch is refused FALLEN while the reflex holds.
    b.posture(STAND)
    assert b.until(lambda: bool(b.refused("SET_POSTURE", "FALLEN")), 1) is not None
    # Still for 10 samples (it already is): LYING, REST, EVENT LYING (the FELL arg).
    t = b.until(lambda: b.dump()["fall_state"] == 2, 1)
    assert t is not None and t <= 10
    b.step(2)
    assert [e.arg for e in b.events("LYING")] == [1]
    assert b.dump()["reflex_posture"] == REST and b.tel.mode == P.Mode.FALLEN
    # LIMP 2 s after the 1 s REST move; then the reflex lets go.
    assert b.until(lambda: b.dump()["out"] == [OFF] * 11, 4) is not None
    b.step(3)
    d = b.dump()
    assert (d["fall_state"], d["holder"]) == (0, 0) and b.tel.mode == P.Mode.LIMP


def test_a_fall_ok_pose_takes_the_joints_from_the_fall_reflex(board):
    """The mind's get-up: while the fall reflex holds the joints a POSE is
    refused FALLEN unless it has FALL_OK, which ends the reflex and starts
    the stream (fall detection stays off while it plays)."""
    b = board()
    b.take(STAND)
    b.core.set_attitude(roll_deg=85)
    assert b.until(lambda: b.dump()["fall_state"] == 1, 1) is not None
    b.step(2)

    def key(flags):
        return P.Pose(epoch=b.dump()["epoch"], tick=(b.tel.tick + 5) & 0xFFFF, flags=flags, leg=[30 * 16, 30 * 16] * 4,
                      head=[-32768] * 3, support=0)

    b.send(key(0x0F))
    assert b.until(lambda: bool(b.refused("POSE", "FALLEN")), 1) is not None
    b.send(key(0x0F | P.PoseFlags.FALL_OK))
    assert b.until(lambda: b.dump()["stream_state"] != 0, 1) is not None
    d = b.dump()
    assert (d["fall_state"], d["holder"], d["mode"]) == (0, 0, P.Mode.STREAM)
    b.step(20)  # still at 85 deg of roll: no new FELL while the FALL_OK stream plays
    assert len(b.events("FELL")) == 1 and b.dump()["mode"] == P.Mode.STREAM


# ---- balance ------------------------------------------------------------------------------------

def test_balance_is_cleared_by_an_epoch_bump_until_asked_again(board):
    b = board()
    b.take(STAND)
    b.balance()
    b.step(2)
    d = b.dump()
    assert d["balance_enable"] == 1 and d["balance_active"] == 1
    assert b.tel.flags & F.BALANCE_ACTIVE
    # A fall bumps the epoch: the body clears SET_BALANCE's enable, and takes it again whatever the epoch (the
    # mind refreshes it; the fall reflex holds the joints: balance is not active meanwhile).
    b.core.set_attitude(roll_deg=85)
    assert b.until(lambda: b.dump()["fall_state"] == 1, 1) == 6
    assert b.dump()["balance_enable"] == 0 and b.dump()["balance_active"] == 0
    b.balance()
    b.step(1)
    assert b.dump()["balance_enable"] == 1 and b.dump()["balance_active"] == 0


# ---- real time on a pty (what `python -m kilo.vbody.core` serves) ----------------------

def test_realtime_on_a_pty(binary):
    import os
    import time

    core = CoreBody(binary, clock=time.monotonic)
    fd = os.open(core.open_pty(), os.O_RDWR | os.O_NOCTTY)
    core.start_realtime()
    try:
        end, n = time.monotonic() + 5, 0
        while time.monotonic() < end and core.dump()["posture"] != STAND:
            os.write(fd, C.encode_message(P.SetPosture(epoch=0, posture=STAND), n & 0xFF))
            n += 1
            time.sleep(0.05)
        assert core.dump()["posture"] == STAND
        got = C.StreamDecoder(check_type=True).feed(os.read(fd, 4096))
        assert P.MsgId.HELLO in [f.type for f in got if isinstance(f, C.Frame)]
    finally:
        os.close(fd)
        core.close()


# ---- calibration: a CAL_SET moves the held pose at once -----------------------------------

def test_cal_set_moves_the_held_calibration_pose(board):
    """kilo cal nudge relies on it: with CALIB held, CAL_SET
    changes the joint's pulse from the next tick, by the offset times the counts per degree,
    the joint's direction applied (joint 10, the right hind shoulder, on PCA channel 6, dir -1)."""
    b = board()
    b.take(int(P.Posture.CALIB))
    before = b.ask(P.PcaRead(), "PCA_COUNTS").counts[6]
    old = b.ask(P.CalGet(), "CAL_VALUES").offset[10]
    b.send(P.CalSet(joint=10, offset_a16=old + 8 * 16))
    b.step(2)
    after = b.ask(P.PcaRead(), "PCA_COUNTS").counts[6]
    assert b.ask(P.CalGet(), "CAL_VALUES").offset[10] == old + 8 * 16
    # about 11 counts (us) per degree; fewer counts here: the upper leg turns back (a + shoulder angle)
    assert -8 * 12 <= after - before <= -8 * 10


# ---- the battery's raw counts ----------------------------------------------------------

def test_the_battery_reading_replayed_from_its_raw_counts_is_the_boards(binary):
    """The board's own code reads a pack that sags, a supply that sags with it and a pack taken away; kilo.logs
    .boardbatt over the BATTERY_RAW it sent gives the batt_mv it reported, to the millivolt."""
    from kilo.logs import boardbatt, flight, walkrec

    core = CoreBody(binary, pump=False)
    try:
        s = flight.Stream(meta={"boot": 99})
        for counts, supply, seconds in ((800, 225, 10), (640, 225, 2), (700, 251, 4), (790, 226, 10), (10, 226, 2),
                                        (760, 225, 10)):
            core.set_battery(counts=counts)
            core.set_supply(supply)
            for _ in range(ticks(seconds)):
                core.step(1)
        for name in ("TELEMETRY", "BATTERY_RAW"):
            s.frames += [walkrec.Frame(int(t * 1e6), "rx", 0, 0, b"", m) for t, m in core.frames(name)]
        s.frames.sort(key=lambda f: f.t_us)
        raws = [(f.t_us, f.msg) for f in s.frames if isinstance(f.msg, P.BatteryRaw)]
        assert len(raws) > 370  # ten a second, none dropped
        assert all(b.tick - a.tick == P.BOARD_BATTERY_SAMPLE_TICKS for (_, a), (_, b) in zip(raws, raws[1:]))
        assert {m.pack_counts for _, m in raws[5:]} == {800, 640, 700, 790, 10, 760}
        replayed = boardbatt.replay(raws)
        assert any(x.mv < x.batt_mv - 500 for x in replayed)  # the filter lags the sag
        n, rms, largest = boardbatt.against_reported(s)
        assert n > 600 and rms == 0 and largest == 0
    finally:
        core.close()
