"""board: the board's own code in the trick dynamics' loop.

``Board`` runs the body's real core (body/test/core_harness.cpp through kilo.vbody.core.CoreBody: the
POSE stream, the balance, the arbiter's limits and slew, as on Kilo's ATmega) and plays a trick to it as
the mind's player sends it (kernel/mind/tricks/player.cpp send_key): a key at the end of each frame's
move (its ease) and one at the end of its hold, every leg joint angles, the attitude the predictor gives
the frame (or the trick's own path), and the support the predictor has him on there (the feet and the
tail's tip it has on the floor): the board balances through it.
kilo.tricks.dynamics.simulate(board=...) gives it the dynamics' IMU reading every tick and plays its
joint outputs: the board's balance closes the loop through the model of his body on the floor.

What it leaves out: the link's timing (each key reaches the board well before its tick), the player's
watch (the dynamics' own checks stand for it; a stop is the straight line to the end posture on its four
feet, as the player's stop without a landing), and the IMU's own lag and noise.
"""

from __future__ import annotations

import numpy as np

from kilo.protocol import kilo_link_codec as C
from kilo.protocol import kilo_protocol as P
from kilo import calibration as cal
from kilo.vbody.core import CoreBody

from . import model as M

FLAGS_JOINTS = P.PoseFlags.JOINT_LF | P.PoseFlags.JOINT_RF | P.PoseFlags.JOINT_RB | P.PoseFlags.JOINT_LB
TRIPOD = P.SupportFlags.RB | P.SupportFlags.LB | P.SupportFlags.TAIL
FEET = P.SupportFlags.LF | P.SupportFlags.RF | P.SupportFlags.RB | P.SupportFlags.LB
QUEUED = 4  # keys sent ahead of the one being played toward (the body queues P.POSE_DEPTH)


def _a16(deg: float) -> int:
    return int(round(deg * 16))


class Board:
    """The core playing ``trick`` (a kilo.tricks.model.Trick) from STAND. ``pred``: the one predictor's
    view of it (kilo.engine.predict: per frame pitch, roll, support); ``track``: the trick's own
    nose-up path per frame (the rear-up's, kilo.engine.rear info["predicted"]), the keys' pitch where
    given. ``kp``: SET_BALANCE's Kp (the mind's on Kilo: 0.99); None: SET_BALANCE never sent, the
    balance off (a study). ``czp``: the servos' zeros by legacy joint id (the dynamics' Params.czp: the ends
    of each servo's travel), set as the calibration. ``sent``: instead of ``trick`` and ``pred``, the keys a
    recorded play's mind sent, each at the time it sent it (``_recorded``): the play as it was. Call ``tick``
    once per 20 ms from the play's first tick."""

    def __init__(self, trick, pred: dict | None, track=None, kp: float | None = 0.99, start: str = "STAND", czp=None,
                 sent: list | None = None):
        self.core = CoreBody()
        self.seq = 0
        self.keys: list[tuple[int, P.Pose]] = []
        self.log: list[dict] = []  # per tick: the core's dump (corr, active, support, on the tripod, fall state)
        self.epoch = self.core.dump()["epoch"]
        if czp is not None:
            for j in sorted(cal.JOINT_DIR):
                off = _a16(cal.offset_from_czp(j, czp[j]))
                assert -400 <= off <= 400, (j, czp[j])
                self._send(P.CalSet(joint=j, offset_a16=off))
        if kp is not None:  # as the mind sets it on Kilo
            self._send(P.SetBalance(enable=1, **{**P.BALANCE_DEFAULTS, "kp_q8": round(kp * 256)}))
        self._send(P.SetPosture(epoch=self.epoch, posture=P.Posture[start], transition_ticks=1, flags=0))
        self.core.set_attitude(0, 0)
        for i in range(40):
            if i % 5 == 0:
                self._send(P.Heartbeat())
            self.core.step(1)
        d = self.core.dump()
        assert d["epoch"] == self.epoch and d["posture"] == P.Posture[start], d
        self.t0 = d["tick"] + 1  # the body tick of the play's tick 0
        self.at: list[float] | None = None  # a recorded play's keys: when each was sent (s from the play)
        if sent is not None:
            self._recorded(sent)
        else:
            self._make_keys(trick, pred, track)
        self.sent = 0

    def _send(self, msg) -> None:
        self.core._to_body.put(C.encode_message(msg, self.seq))
        self.seq = (self.seq + 1) & 0xFF

    def _make_keys(self, trick, pred: dict, track) -> None:
        frames = trick.frames
        at = 0
        cur = [0.0] * 11
        for i, kf in enumerate(frames):
            wire = kf.to_wire().ang  # canonical, whole degrees, -128 unchanged
            ang = [cur[k] if a == M.ANGLE_UNCHANGED else float(a) for k, a in enumerate(wire)]
            cur = ang
            fp = pred["frames"][i]
            pitch = -track[i] if track is not None else fp["pitch"]
            flags = FLAGS_JOINTS
            sup = int(fp["support"])
            move = dict(flags=int(flags | (P.PoseFlags.EASE if int(kf.easing) == 1 else 0)), support=sup)
            at += kf.dur
            self.keys.append((at, self._pose(ang, pitch, fp["roll"], **move)))
            if kf.hold:
                at += kf.hold
                self.keys.append((at, self._pose(ang, pitch, fp["roll"], flags=int(flags), support=sup)))
        self.end = at

    def _recorded(self, sent: list) -> None:
        """A recorded play's keys as its mind sent them: (s from the play's first tick, the key's tick from it,
        flags, support, leg a16 x 8, head a16 x 3, pitch a16, roll a16), each sent at that time. The flag that
        protocol 3.3 had for the balance (bit 4) is dropped: the support each key declares says it now."""
        self.at = []
        for at, tick, flags, support, leg, head, pitch, roll in sent:
            self.at.append(float(at))
            self.keys.append((int(tick), P.Pose(epoch=self.epoch, tick=0, flags=int(flags) & ~0x10, leg=list(leg),
                                                head=list(head), pitch=int(pitch), roll=int(roll),
                                                support=int(support))))
        self.end = max(k for k, _ in self.keys)

    def _pose(self, ang, pitch, roll, flags, support) -> P.Pose:
        leg = []
        for l in range(4):
            leg += [_a16(ang[3 + l]), _a16(ang[7 + l])]
        return P.Pose(epoch=self.epoch, tick=0, flags=flags, leg=leg, head=[_a16(a) for a in ang[:3]],
                      pitch=max(-1440, min(1440, _a16(pitch))), roll=max(-480, min(480, _a16(roll))),
                      support=support)

    def tick(self, k: int, pitch: float, roll: float, rate_pitch: float, rate_roll: float) -> np.ndarray:
        """The play's tick ``k``: the IMU reads (TELEMETRY degrees) this; the joints' outputs (degrees,
        canonical order) after the body's tick."""
        while self.sent < len(self.keys) and (
                self.at[self.sent] < (k + 1) * M.TICK_MS / 1000.0 if self.at is not None else
                self.keys[self.sent][0] - k < P.POSE_MAX_AHEAD_TICKS and
                sum(1 for at, _ in self.keys[:self.sent] if at > k) < QUEUED):
            at, m = self.keys[self.sent]
            m.tick = (self.t0 + at) & 0xFFFF
            self._send(m)
            self.sent += 1
        if k % 5 == 0:
            self._send(P.Heartbeat())
        self.core.set_attitude(pitch, roll, rate_pitch, rate_roll)
        self.core.step(1)
        d = self.core.dump()
        self.log.append({"k": k, "corr": d["balance_corr"], "active": d["balance_active"],
                         "support": d["stream_support"], "out": d["out"], "limited": d["limited"],
                         "on_tripod": d["stream_state"] != 0 and not d["stream_support"] & 3 and bool(d["stream_support"] & 12),
                         "fall": d["fall_state"]})
        return np.array(d["out"], float) / 16.0

    def stop(self, k: int, stop_ticks: int, end) -> None:
        """The mind's stop at the play's tick ``k``: the keys not sent are dropped, the queued ones held
        where he is, then the straight line to ``end`` (joint dict) over ``stop_ticks``, on its four feet."""
        self.sent = len(self.keys)
        ang = [float(end[n]) for n in JOINTS]
        m = self._pose(ang, 0.0, 0.0, flags=int(FLAGS_JOINTS), support=int(FEET))
        m.tick = (self.t0 + k + stop_ticks) & 0xFFFF
        self._send(m)

    def close(self) -> None:
        self.core.close()


JOINTS = tuple(M.JOINT_NAMES[j] for j in M.CANONICAL)

