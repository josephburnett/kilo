"""What the recordings say of the numbers nobody measured: each gain and wait of a loop, and each number of the body that the
dynamics can tell, scored by what is left over with other values: stages of [learning] (protocol/streams.toml).

    python -m kilo.logs scores [--json]     each number: the model's value, the one the recordings prefer, and what each leaves

``tries`` runs the mind's own stages over a boot with each of a row of values ([loops.score] tried, times the model's;
kernel/host/core/learn_score.cpp), ``body_tries`` the dynamics with each value a fit may change (kilo.measure.score). They keep
what is left with each value, boot by boot. ``gains`` and ``body`` put the boots together and say which value they prefer, and
whether that one, chosen without a boot, tells that boot better than the model's does (kernel/mind/learn/score.h).

Nothing is set from this. A best value at an end of the row tried is no answer. What acts on him (how fast the heading hold
steers, the board's balance) has no score here: with another value he would have walked another way than the one recorded.
"""

from __future__ import annotations

import ctypes as C
import json
from pathlib import Path
from typing import Any

from kilo import core
from kilo.protocol import kilo_protocol as P
from kilo.protocol import kilo_spec

# The fit's numbers (kernel/mind/learn/fit.h params) by the spec's. The feet's length and width are the servos' places, no fit's.
BODY = {"com_x": "correction.com_dx_mm", "com_y": "correction.com_dy_mm", "com_z": "correction.com_dz_mm", "imu_pitch": "correction.imu_pitch_deg",
        "imu_roll": "correction.imu_roll_deg", "lag": "servo_lag_ms", "tau": "servo_tau_ms", "sag": "correction.sag_deg_per_kg_cm",
        "twist": "correction.leg_dz_mm"}


def _row(x: Any) -> dict[str, Any]:
    r = core.as_dict(x)
    n = r.pop("values")
    return {**r, "shortest": bool(r["shortest"]), **{k: r[k][:n] for k in ("at", "square", "n")}}


def tries(s: Any, model: Any = None) -> list[dict[str, Any]]:
    """GAIN_TRIES of a boot: a row for each number the boot has a residual of."""
    rows = (core.struct("kl_tried") * 32)()
    return [_row(x) for x in rows[:core.lib().kl_tries(s.rec._h, rows, len(rows))]]


def body_tries(s: Any, model: Any) -> list[dict[str, Any]]:
    """BODY_TRIES of a boot: its walks, plays and self-measurements on the dynamics (as `kilo model score` has them) with each value of each number (off the attitude
    read, both axes). Only of the body he has: the numbers are its, and another's weight would be scored for his."""
    from kilo.logs import learn
    from kilo.measure import score as S

    boot = learn.boot_of(s)
    segs = [] if boot in P.LOOP_FIT_LEFT_OUT_BOOTS or s.rec.says["body"] != P.BODY else S.segments_of(boot or 0, s, tricks=True)
    if not segs:
        return []
    ev, told, out = S.Evaluator(segs, 2), S.values_of(model), []

    def left(m: Any) -> tuple[float, int]:
        t = S.total([x for x in (S.score(seg, p) for seg, p in zip(segs, ev.predict(m))) if x["n"]])
        return (t["n"] * (t["rms_pitch"] ** 2 + t["rms_roll"] ** 2), 2 * t["n"]) if t["n"] else (0.0, 0)
    as_is = left(model)
    if not as_is[1]:
        return []
    for name, number in BODY.items():
        at = [told[name] + k * S.PARAMS[name][0] for k in P.LOOP_SCORE_TRIED_STEPS]
        of = [as_is if v == told[name] else left(S.with_values(model, {name: v})) for v in at]
        out.append({"number": f"model.{number}", "of": "readings of an axis in his walks and plays, on the dynamics", "unit": "deg", "shortest": False,
                    "at": at, "square": [q for q, _ in of], "n": [n for _, n in of]})
    return out


def _scored(rows: list[dict[str, Any]], told: float) -> Any:
    T, o = core.struct("kl_tried"), core.struct("kl_scored_says")()
    a = (T * (len(rows) + 1))()
    for x, r in zip(a, rows):
        x.shortest, x.values = r["shortest"], len(r["at"])
        x.at[:], x.square[:], x.n[:] = r["at"], r["square"], r["n"]
    core.lib().kl_scored(a, len(rows), told, C.byref(o))
    return o


def _shows(kept: Any, stream: str, by: str) -> list[Any]:
    from kilo.logs import learning

    of: dict[str, dict[int, dict[str, Any]]] = {}
    for boot, rows in kept.of(stream).items():
        for r in rows:
            of.setdefault(r["number"], {})[boot] = r
    out = []
    for number, boots in sorted(of.items()):
        first = next(iter(boots.values()))
        x = _scored(list(boots.values()), first["at"][len(first["at"]) // 2])
        found = {"best": float(f"{x.best:.4g}"), "leaves": float(f"{x.told:.3g}"), "leaves_best": float(f"{x.left:.3g}"),
                 "says": "FEW" if x.few else "END" if x.edge else "ANOTHER" if x.prefers else "ITS OWN"}
        out.append(learning.Shows(number, by, sorted(boots), int(x.n), first["of"], first["unit"], tally=True, sets=False,
                                  leaves={k: v for k, v in learning.leaves_of(x.held).items() if k != "told"} | found))
    return out


def gains(kept: Any, learned: str) -> tuple[str, list[Any], list[str]]:
    """[learning] gains_told."""
    return learned, _shows(kept, "GAIN_TRIES", "gains_told"), []


def body(kept: Any, learned: str) -> tuple[str, list[Any], list[str]]:
    """[learning] body_told."""
    return learned, _shows(kept, "BODY_TRIES", "body_told"), []


SAYS = {"FEW": f"NOT TOLD: of fewer than {P.LOOP_EVIDENCE_DRAWS_MIN_BOOTS} boots", 
        "END": "NOT TOLD: the best value is the last one tried, it may lie beyond", "ANOTHER": "THE RECORDINGS PREFER IT, on boots it was not chosen by too",
        "ITS OWN": "no better than the model's on a boot left out"}


def line(number: str, e: dict[str, Any]) -> str:
    """A scored number's row of [evidence], for a person."""
    told: Any = kilo_spec.flat(kilo_spec.load())[number]
    left = f", off by {e['left_out']:g} on a boot left out" if "left_out" in e else ""
    return (f"{number}: {told if not isinstance(told, list) else told[0]} in the model leaves {e['leaves']:g}{' ' if e['unit'] else ''}{e['unit']}, {e['best']:g} would leave "
            f"{e['leaves_best']:g}{left} ({e['n']} {e['what']} in {len(e['boots'])} boots): {SAYS[e['says']]}")


def main(args: Any) -> int:
    from kilo.log import DEFAULT_DIR
    from kilo.logs import learning

    kept = learning.Kept.read((Path(DEFAULT_DIR) / learning.KEPT).read_text())
    rows = {x.number: x.row(kept.bodies) for f in (gains, body) for x in f(kept, "")[1]}
    if args.json:
        print(json.dumps(rows, indent=1))
    else:
        print("\n".join(line(k, e) for k, e in rows.items()))
    return 0
