"""board: the board's own code in the dynamics' loop (kernel/host/core/board_loop.h, through the core library).

``Board`` is the body's real core (``kilo.core.board()``: the POSE stream, the balance, the arbiter's limits and slew,
as on Kilo's ATmega) standing in a posture, given the keys of a play. The keys are a trick's, made by the mind's own code
(kilo.engine.keys: a key at the end of each frame's move and one at the end of its hold, every leg joint angles, the
attitude the predictor gives the frame, or the trick's own path, and what the predictor has him stand on there), or a
recorded play's as they were sent. ``kilo.tricks.dynamics.simulate(board=...)`` closes the loop through his body on the
floor; ``joints`` runs it on its own.
"""

from __future__ import annotations

import ctypes as C
import math
from typing import Iterable

import numpy as np

from kilo import core, engine
from kilo.core import recording
from kilo.protocol import kilo_protocol as P

TRIPOD = P.SupportFlags.RB | P.SupportFlags.LB | P.SupportFlags.TAIL


class Board:
    """The board standing in the posture ``start``. ``kp``: SET_BALANCE's Kp; None: never sent, the balance off. The
    servos' zeros, so the ends of each one's travel, are those of this process's model."""

    def __init__(self, start: str = "STAND", kp: float | None = P.BALANCE_DEFAULTS["kp_q8"] / 256):
        self._library = core.board()  # (it keeps one board: a copy of its own)
        self._h = core.lib().kcd_board(self._library._handle, P.Posture[start], -1 if kp is None else round(kp * 256))
        self.keys: list[tuple[int, P.Pose]] = []

    @classmethod
    def playing(cls, trick, pred: dict, track=None, **how) -> "Board":
        """``trick`` (a kilo.tricks.model.Trick) by ``pred``, the predictor's view of it (kilo.engine.predict: per frame
        pitch, roll, support); ``track``: the trick's own nose-up path per frame (the rear-up's, kilo.engine.rear
        info["predicted"]), the keys' pitch where given."""
        b, fs = cls(**how), pred["frames"]
        b.send((math.nan, at, m) for at, m in engine.keys(
            trick, [(-track[i] if track is not None else f["pitch"], f["roll"]) for i, f in enumerate(fs)], [f["support"] for f in fs]))
        return b

    @classmethod
    def recorded(cls, sent: list, **how) -> "Board":
        """A recorded play's keys as its mind sent them: (s from the play's first tick, the key's tick from it, flags,
        support, leg a16 x 8, head a16 x 3, pitch a16, roll a16)."""
        b = cls(**how)
        b.send((at, tick, P.Pose(flags=flags, leg=list(leg), head=list(head), pitch=pitch, roll=roll, support=support))
               for at, tick, flags, support, leg, head, pitch, roll in sent)
        return b

    def send(self, keys: Iterable[tuple[float, int, P.Pose]]) -> None:
        """Keys in the order they are sent: (when, s from the play's first tick, NaN as soon as the board takes it; the
        tick each is for, from it; the POSE)."""
        new = [(float(at), int(tick), m) for at, tick, m in keys]
        self.keys += [(tick, m) for _, tick, m in new]
        rows = np.array([(at, tick, m.leg, m.head, m.pitch, m.roll, int(m.flags), int(m.support)) for at, tick, m in new], recording._dtype("kcd_key"))
        core.lib().kcd_board_keys(self._h, rows.ctypes.data, len(rows))

    @property
    def log(self) -> list[dict]:
        """Per tick: the joints it sent and its correction (a16), whether it corrects, what it stands on, the legs a limit
        cut, whether that is the tripod, its fall reflex's state."""
        n = core.lib().kcd_board_log(self._h, None, 0)
        rows = np.zeros(n, recording._dtype("kcd_board_says"))
        core.lib().kcd_board_log(self._h, rows.ctypes.data, n)
        return [dict(r, k=k) for k, r in enumerate(recording._dicts(rows))]

    def joints(self, corr: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Without a body, its corrections these ((n, 2) roll, pitch, a16): the joints it stands with, and (n, 11) those
        it sends at each tick (degrees)."""
        corr = np.ascontiguousarray(corr, np.int32)
        start, out = np.empty(core.JOINTS), np.empty((len(corr), core.JOINTS))
        core.lib().kcd_board_joints(self._h, corr.ctypes.data, len(corr), start.ctypes.data, out.ctypes.data)
        return start, out

    def __del__(self) -> None:
        if (h := getattr(self, "_h", None)) is not None:
            core.lib().kcd_board_free(h)
