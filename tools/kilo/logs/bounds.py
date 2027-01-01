"""How the bounds his loops go by stand to what the loops leave over (their residuals), from every recording: two stages of
[learning] (protocol/streams.toml; kilo.logs.learning).

A bound of [loops.*] says from where on a residual means something: he is tilted by a hand, the pack is not the model's, he is
being lost. ``leaves`` makes the residuals of a boot again from its readings, by the mind's own stages
(kernel/host/core/learn_loops.cpp), and says of each bound how many readings are past it and within what all but one in a
thousand lie. ``learn`` puts the boots of the body he has now together (too few of them: every boot). Nothing is written into the bounds: whether a reading past one was a hand or
the bound too tight no recording says, so they stay by hand, with this beside them ([evidence]).

The model's waits stand to what they wait for in the same way (``waits``, kernel/host/core/learn_waits.cpp; ``learn_waits``): how
long each took. The least a wait can be is the longest of them; how much longer it should be, no recording says.

``python -m kilo.logs refresh --evidence`` prints it with the rest.
"""

from __future__ import annotations

from statistics import median
from typing import Any

from kilo import core
from kilo.protocol import kilo_protocol as P


def leaves(s: Any, model: Any = None) -> list[dict[str, Any]]:
    """LOOP_LEAVES of a boot: a row for each bound the boot has something of."""
    return _said(core.lib().kl_bounds, s)


def waits(s: Any, model: Any = None) -> list[dict[str, Any]]:
    """WAIT_TAKES of a boot: a row for each wait the boot has something of."""
    return _said(core.lib().kl_waits, s)


def _said(call: Any, s: Any) -> list[dict[str, Any]]:
    rows = (core.struct("kl_bound") * 64)()
    return [core.as_dict(x) for x in rows[:call(s.rec._h, rows, len(rows))]]


def learn(kept: Any, learned: str) -> tuple[str, list[Any], list[str]]:
    """[learning] bounds_told: each bound over the boots."""
    return learned, _over(kept, "LOOP_LEAVES", "bounds_told"), []


def learn_waits(kept: Any, learned: str) -> tuple[str, list[Any], list[str]]:
    """[learning] waits_told: each wait over the boots."""
    return learned, _over(kept, "WAIT_TAKES", "waits_told"), []


def _over(kept: Any, stream: str, by_stage: str) -> list[Any]:
    from kilo.logs.learning import Shows

    by: dict[str, dict[int, dict[str, Any]]] = {}
    for boot, rows in kept.of(stream).items():
        for r in rows:
            by.setdefault(r["number"], {})[boot] = r
    for k, of in by.items():
        now = {b: r for b, r in of.items() if kept.bodies[b] == P.BODY}
        by[k] = now if len(now) >= P.LOOP_EVIDENCE_BOOTS_MIN else of
    unit = lambda k: {"deg": "deg", "dps": "deg/s", "mv": "mV", "ms": "ms"}[k.rsplit("_", 1)[1]]  # noqa: E731
    return [Shows(k, by_stage, sorted(of), sum(r["n"] for r in of.values()), next(iter(of.values()))["what"], unit(k), tally=True, sets=False,
                  leaves={"past": sum(r["past"] for r in of.values()), "usual": round(median(r["usual"] for r in of.values()), 2)})
            for k, of in sorted(by.items())]
