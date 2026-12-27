"""Kilo's board on the laptop: the firmware's own core (dispatch, reflexes, POSE stream player, balance, arbiter)
as a library (body/test/virtual_board.h), its hardware seams the host's fakes.

``CoreBody`` is one board: bytes in (``feed``, ``send``), bytes out (``take``), a tick at a time (``step``), its
IMU and battery as they were last set (``set_attitude``, ``set_battery``). What moves it: with ``floor``, a body on the floor (kilo.tricks.dynamics World), standing from the
moment its servos drive, level while they are limp; else whoever sets the attitude (kilo.tricks.board closes the
loop through a whole play of the dynamics; a run's script says it), or, with ``follow_model``, the mind's own
prediction: while a stream of joint angles plays, the IMU reports the attitude the last TELEMETRY's reference had,
a tick later.

Its time is the simulated clock's (kilo.vbody.lockstep ``LockClock``): ``step`` moves it; in lockstep the mind
and the script move it; on a pty it is the wall's.

Boots (power-on, ``reset()``, an acked REBOOT) take ``boot_s`` (the AVR's DMP init): no ticks, the boot's HELLO is
held, and what the mind sends meanwhile waits (the UART's RX ring) and is handled first.

What the fakes leave out: the TX ring never fills (no stream drops), the ultrasonic reads nothing, unsaved
calibration survives a reboot (the config image is not read again from the fake EEPROM).

``python -m kilo.vbody.core`` serves it on a pty, or with ``--lockstep`` on a socket; a script
(kilo.vbody.lockstep) can say what happens to it.
"""

from __future__ import annotations

import ctypes as C
import os
import select
import time
from typing import Any

from kilo import core
from kilo.protocol import kilo_link_codec as codec
from kilo.protocol import kilo_protocol as P
from kilo.vbody.lockstep import TICK_US, LockClock, Lockstep, Script

CORE_BUILD = 0x45524F43  # HELLO.fw_build of the host core ("CORE")
BOOT_S = 0.3  # reset to HELLO on the AVR: mostly the DMP firmware upload
JOINT_LEGS = P.PoseFlags.JOINT_LF | P.PoseFlags.JOINT_RF | P.PoseFlags.JOINT_RB | P.PoseFlags.JOINT_LB
IMU = {"none": 0, "fresh": 1, "err": 2}  # body/src/core/body.h ImuStatus
ROOM = 1 << 16
LIMP = -32768  # a joint's output while its servo is not driven


class CoreBody:
    """The board (above). ``sent``: every frame it sent, decoded: (clock, MsgId name, message). As a
    kilo.vbody.lockstep SteppedBody it runs its ticks as they come due on ``clock``."""

    def __init__(self, clock: LockClock | None = None, *, config_state: int = P.ConfigState.OK, imu_ok: bool = True,
                 boot_s: float = BOOT_S, follow_model: bool = False, cause: int = P.ResetCause.COLD,
                 fw_build: int = CORE_BUILD, floor: Any = None):
        self.clock = clock or LockClock()
        self.board = core.board()
        self.boot_us = round(boot_s * 1e6)
        self.follow_model = follow_model
        self.floor = floor         # the body it stands on the floor with (kilo.tricks.dynamics Params)
        self.world: Any = None     # ...and where he is on it (kilo.tricks.dynamics World)
        self.fw_build = fw_build
        self.sent: list[tuple[float, str, Any]] = []
        self._state = core.board_header().structs["vb_state"]()
        self._wire = (C.c_uint8 * ROOM)()
        self._out = bytearray()    # for the mind
        self._held = bytearray()   # ...what a boot sent, until it is over
        self._ring = bytearray()   # from the mind, while the board boots
        self._up_at: int | None = None  # when the boot is over
        self._decoder, self._mind_decoder = codec.StreamDecoder(), codec.StreamDecoder()
        self._seq = 0
        self._joints = False       # the mind's last POSE had a leg in joint angles
        self._follow: tuple[int, int] | None = None  # the attitude the next tick's IMU reports (a16)
        self._following = False
        self._next = self.clock.us
        self.reset(cause=cause, config_state=config_state, imu_ok=imu_ok)

    # ---- the line --------------------------------------------------------------------
    def feed(self, data: bytes) -> None:
        """Bytes from the mind."""
        for f in self._mind_decoder.feed(data):
            if isinstance(f, codec.Frame) and f.type == P.MsgId.POSE:
                self._joints = bool(P.decode_payload(f.type, f.payload).flags & JOINT_LEGS)
        if self._booting():
            self._ring += data
            return
        self.board.vb_receive(bytes(data), len(data))
        self._collect()

    def send(self, msg: Any) -> None:
        """A message as the mind would send it."""
        self.feed(codec.encode_message(msg, self._seq))
        self._seq = (self._seq + 1) & 0xFF

    def take(self) -> bytes:
        """What the board sent since the last call."""
        out = bytes(self._out)
        self._out.clear()
        return out

    def _collect(self) -> None:
        at = C.c_int(-1)
        n = self.board.vb_take(self._wire, ROOM, C.byref(at))
        data = C.string_at(self._wire, n)
        if at.value >= 0:
            self._deliver(data[:at.value])
            self._held += data[at.value:]
            self._up_at = self.clock.us + self.boot_us
            self._booting()
        elif self._up_at is not None:
            self._held += data
        else:
            self._deliver(data)

    def _booting(self) -> bool:
        """Still in the boot; at its end, what it sent goes out and what came meanwhile is handled."""
        if self._up_at is None:
            return False
        if self.clock.us < self._up_at:
            return True
        self._up_at = None
        data, self._held = bytes(self._held), bytearray()
        self._deliver(data)
        ring, self._ring = bytes(self._ring), bytearray()
        if ring:
            self.board.vb_receive(ring, len(ring))
            self._collect()
        return self._up_at is not None

    def _deliver(self, data: bytes) -> None:
        for f in self._decoder.feed(data):
            if isinstance(f, codec.FrameError):
                self.sent.append((self.clock(), "DECODE_ERROR", f))
                continue
            name, msg = P.MsgId(f.type).name, P.decode_payload(f.type, f.payload)
            self.sent.append((self.clock(), name, msg))
            if self.follow_model and name == "TELEMETRY":
                if msg.flags & P.TelemetryFlags.STREAM and self._joints:
                    self._follow = (msg.ref_pitch, msg.ref_roll)
                elif self._following:
                    self._follow = (0, 0)  # the stream is over: level again
        self._out += data

    # ---- inputs ------------------------------------------------------------------------
    def reset(self, warm: bool = False, *, cause: int | None = None, config_state: int = P.ConfigState.OK,
              imu_ok: bool = True) -> None:
        """Cold (power-on: epoch 0, limp, level, 8.1 V) or warm (the servos kept driving: the pose is held)."""
        if warm:
            self.board.vb_warm(int(P.ResetCause.WARM_UNEXPECTED if cause is None else cause))
        else:
            self.board.vb_cold(int(config_state), int(imu_ok), int(P.ResetCause.COLD if cause is None else cause),
                               self.fw_build)
        self._collect()

    def set_attitude(self, pitch_deg: float = 0, roll_deg: float = 0, rate_pitch_dps: float = 0,
                     rate_roll_dps: float = 0, rate_yaw_dps: float = 0) -> None:
        """What the IMU reports from the next tick on (pitch nose down +, roll right side up +)."""
        self.board.vb_attitude(*(round(x * 16) for x in (pitch_deg, roll_deg, rate_pitch_dps, rate_roll_dps,
                                                         rate_yaw_dps)))

    def script_attitude(self, *deg: float) -> None:
        """set_attitude, and the IMU follows nothing else (a run's script has the attitude from here on)."""
        self.follow_model, self._follow, self.floor = False, None, None
        self.set_attitude(*deg)

    def set_imu(self, status: str) -> None:
        """The IMU read's result from the next tick on: "fresh", "none" (stale) or "err"."""
        self.board.vb_imu(IMU[status])

    def set_battery(self, mv: float | None = None, *, counts: int | None = None) -> None:
        """The pack voltage the ADC samples (or its raw counts); neither: no samples at all."""
        if counts is None and mv is not None:
            counts = round(mv * 64 / P.BOARD_BATTERY_MV_PER_64)
        self.board.vb_battery(-1 if counts is None else int(counts))

    def set_supply(self, counts: int) -> None:
        """The 1.1 V bandgap's ADC counts against the board's supply (more: the supply has sagged)."""
        self.board.vb_supply(int(counts))

    def ir_key(self, command: int, repeat: bool = False) -> None:
        """EVENT IR_KEY (command | 0x100 for a held key's repeat), as the board's NEC decoder relays a key. The
        decoder is not in the core (body/test/test_ir.cpp has it), so the frame is made here."""
        s = self.state()
        ev = P.Event(code=P.EventCode.IR_KEY, arg=(int(command) & 0xFF) | (0x100 if repeat else 0),
                     tick=s["tick"] & 0xFFFF, epoch=s["epoch"])
        self._deliver(codec.encode_message(ev, 0x40))

    # ---- time --------------------------------------------------------------------------
    def tick(self) -> None:
        """One tick, now."""
        if self._booting():
            return
        if self._follow is not None:
            f, self._follow = self._follow, None
            self._following = f != (0, 0)
            self.board.vb_attitude(*f, 0, 0, 0)
        self.board.vb_tick()
        if self.floor is not None:
            self._stand()
        self._collect()

    def _stand(self) -> None:
        """The body on the floor moves with the joints just sent; the next tick's IMU reads it."""
        from kilo.tricks import dynamics

        out = self.state()["out"]
        if LIMP in out:
            self.world = None
            self.set_attitude()
            return
        joints = [a / 16 for a in out]
        if self.world is None:
            self.world = dynamics.World(joints, self.floor)
        s = self.world.tick(joints)
        self.set_attitude(s.pitch, s.roll, s.rate_pitch, s.rate_roll, s.rate_yaw)

    def next_us(self) -> int:
        return self._next

    def run(self, now_us: int) -> None:
        """The ticks due up to now."""
        while self._next <= now_us:
            self._next += TICK_US
            self.tick()

    def step(self, n: int = 1) -> None:
        """``n`` ticks, the clock with them."""
        for _ in range(n):
            self.clock.us += TICK_US
            self.tick()

    # ---- observation ---------------------------------------------------------------------
    def state(self) -> dict[str, Any]:
        """The core's own state (body/test/virtual_board.h vb_state) by name."""
        self.board.vb_says(C.byref(self._state))
        return core.as_dict(self._state)

    def frames(self, name: str) -> list[tuple[float, Any]]:
        return [(t, m) for t, n, m in self.sent if n == name]

    def events(self, name: str) -> list[tuple[float, Any]]:
        """The EVENTs of one EventCode."""
        return [(t, m) for t, m in self.frames("EVENT") if m.code == P.EventCode[name]]


def serve_pty(body: CoreBody, script: Script) -> None:
    """The body on a pty in the wall's time, for a mind in another process (``kilo-mind-host --port``)."""
    import tty

    master, slave = os.openpty()  # (the slave stays open: the master never sees EIO while no mind is attached)
    tty.setraw(master)
    tty.setraw(slave)
    path = os.ttyname(slave)
    print(f"real body core on {path}  (kilo-mind-host --port {path} ...); Ctrl-C to stop", flush=True)
    body.clock.us = body._next = time.monotonic_ns() // 1000
    while True:
        due = (body.next_us() - time.monotonic_ns() // 1000) / 1e6
        ready = select.select([master], [], [], max(0.0, due))[0]
        body.clock.us = time.monotonic_ns() // 1000
        if ready:
            script.start()
            body.feed(os.read(master, 4096))
        script.poll(body.clock.us)
        if body.clock.us - body.next_us() > 200_000:
            body._next = body.clock.us  # the laptop slept: no burst of the ticks missed
        body.run(body.clock.us)
        if out := body.take():
            os.write(master, out)


def main(argv: list[str] | None = None) -> int:
    """Serve the real core to a mind program: on a pty in real time (``kilo-mind-host --port PATH ...``), or on
    one simulated clock with it (``--lockstep SOCKET``, ``kilo-mind-host --lockstep SOCKET ...``)."""
    import argparse

    ap = argparse.ArgumentParser(prog="python -m kilo.vbody.core", description=main.__doc__)
    ap.add_argument("--config-state", type=int, default=0, help="HELLO config_state (2 = DEFAULTED)")
    ap.add_argument("--lockstep", metavar="SOCKET", help="one simulated clock with the mind (kilo.vbody.lockstep)")
    ap.add_argument("--floor", nargs="*", metavar="NAME=VALUE", help="on a body that stands on the floor (its IMU "
                    "reads what the dynamics have him do), with these numbers of the model changed (com_dx_mm=-7)")
    Script.add_arguments(ap)
    args = ap.parse_args(argv)
    clock = LockClock()
    floor = None
    if args.floor is not None:
        from kilo.tricks import dynamics

        floor = dynamics.NOMINAL.with_(**{k: float(v) for k, v in (x.split("=", 1) for x in args.floor)})
    body = CoreBody(clock, config_state=args.config_state, follow_model=floor is None, floor=floor)
    script = Script.from_arguments(body, args)
    try:
        if args.lockstep:
            server = Lockstep(args.lockstep, clock, body, script)
            print(f"real body core in lockstep on {args.lockstep}", flush=True)
            server.serve_forever()
        serve_pty(body, script)
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
