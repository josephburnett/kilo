"""The frozen model (protocol/frozen_model.toml) for Python: the tests' body.

The tests of the code's properties run on a body that does not change as Kilo learns his own
(docs/how-it-works.md, "Tests"). ``install()`` puts the frozen model's numbers into this process's
generated protocol module (kilo.protocol.kilo_protocol: its MODEL_* names, made by protocol/gen.py
from the spec with the frozen [model], the same generator as the live ones), before anything has
read them: every BodyModel() then is the frozen body, and kilo.core loads the library built on
it. tools/tests/conftest.py installs it for the Python tests; a golden-vector generator whose C++
test is built on the frozen model installs it too.

Standard library only.
"""
from __future__ import annotations

import importlib.util
import sys
import types
from pathlib import Path

HERE = Path(__file__).resolve().parent


def _gen() -> types.ModuleType:
    spec = importlib.util.spec_from_file_location("_kilo_frozen_gen", HERE / "gen.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def values() -> dict[str, object]:
    """The frozen model's MODEL_* names and values, and what a board built on it says (BOARD_SPEC), as the generated Python module has them."""
    gen = _gen()
    mod = types.ModuleType("_kilo_frozen_protocol")
    sys.modules[mod.__name__] = mod  # its dataclasses look the module up
    try:
        exec(compile(gen.gen_py(gen.frozen_spec()), "kilo_protocol.py (frozen)", "exec"), mod.__dict__)
    finally:
        del sys.modules[mod.__name__]
    return {k: v for k, v in vars(mod).items() if k.startswith("MODEL_") or k == "BOARD_SPEC"}


def install() -> None:
    """The frozen model into kilo.protocol.kilo_protocol, before any module has read it (kilo.planner.model
    reads it once, as it is imported). P.MODEL_FROZEN says it is in."""
    readers = [m for m in ("kilo.planner.model", "kilo.engine") if m in sys.modules]
    if readers:
        raise RuntimeError(f"the frozen model must be installed before {', '.join(readers)} is imported")
    from kilo.protocol import kilo_protocol as P

    if getattr(P, "MODEL_FROZEN", False):
        return
    v = values()
    stale = sorted(set(k for k in vars(P) if k.startswith("MODEL_")) - set(v))
    if stale:
        raise RuntimeError(f"the frozen model has no {', '.join(stale)}: protocol/gen.py makes both from one spec")
    for k, x in v.items():
        setattr(P, k, x)
    P.MODEL_FROZEN = True
