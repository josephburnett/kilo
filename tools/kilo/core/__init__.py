"""The mind's own code on the laptop: kernel/mind's body model, engine, predictor and rest finder, its
detectors and state estimate, and the trick dynamics, as a library (kernel/host/core/core.h), called through ctypes.

There is no Python copy of any of it, and no text between the two: a call takes and fills plain structs.
Those and the calls are declared in the C++ headers and nowhere else: ``header`` reads them there
(``struct("kc_tick")`` is the ctypes class), and the library's build checks what it read.

``lib()`` is the library, loaded once a process: ``libkilocore.so`` on the live model, or in a process on the
frozen model (the tests': protocol/frozen.py) ``libkilocore-frozen.so``. ``board()`` is Kilo's board, the
firmware's own core, the same way, his servos' zeros that model's (kilo.vbody.core has it as a body). ``build()`` makes them up to date
(``make -C kernel/host core``: nothing to do unless a source changed); loading does it first, once a process,
unless ``$KILO_CORE_BUILT`` says a parent process has (the test suite's: tools/tests/conftest.py).

The library's calls are not to be made from two threads at once (the planners count their work in one
place, kernel/mind/engine/work.h).
"""

from __future__ import annotations

import ctypes as C
import fcntl
import functools
import os
import shutil
import subprocess
import tempfile
from collections.abc import Callable, Iterable
from pathlib import Path
from typing import Any

from kilo.core import header
from kilo.protocol import kilo_protocol as P

HOST = Path(__file__).resolve().parents[3] / "kernel" / "host"
BUILT = "KILO_CORE_BUILT"
JOINTS = P.JOINT_COUNT


class CoreError(RuntimeError):
    """The library could not be built or loaded."""


def frozen() -> bool:
    """This process is on the tests' frozen model."""
    return bool(getattr(P, "MODEL_FROZEN", False))


def build() -> None:
    """The libraries brought up to date, as many compilers at once as the free memory holds (tools/jobs.sh);
    one process at a time: a second waits, then finds nothing to do."""
    jobs = subprocess.run(["bash", str(HOST.parents[1] / "tools" / "jobs.sh"), "1200"], capture_output=True, text=True,
                          check=True).stdout.strip()
    (HOST / "build").mkdir(exist_ok=True)
    with open(HOST / "build" / "core.lock", "w") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        r = subprocess.run(["make", "-s", "-C", str(HOST), f"-j{jobs}", "core"], capture_output=True, text=True)
    if r.returncode:
        raise CoreError(f"make -C kernel/host core failed:\n{r.stdout}{r.stderr}")


def _typed(path: Path, *hs: header.Header) -> C.CDLL:
    so = C.CDLL(str(path))
    for name, (gives, takes) in (c for h in hs for c in h.calls().items()):
        call = getattr(so, name)
        call.restype, call.argtypes = gives, takes
    return so


@functools.cache
def _built() -> None:
    if os.environ.get(BUILT) != str(HOST):
        build()


@functools.cache
def board_header() -> header.Header:
    return header.Header(header.BOARD)


def _so(name: str) -> Path:
    """The library's build on this process's model."""
    return HOST / "build" / f"{name}{'-frozen' if frozen() else ''}.so"


def board() -> C.CDLL:
    """A board of its own: the firmware's core with state nobody else has (body/test/virtual_board.h,
    run by kernel/host/core/board_main.h). The
    firmware keeps one board's state in its globals, so each is loaded from a copy of the library."""
    _built()
    with tempfile.NamedTemporaryFile(suffix=".so") as copy:
        shutil.copyfile(_so("libkiloboard"), copy.name)
        return _typed(Path(copy.name), board_header(), header.Header(header.BOARD_MAIN))


@functools.cache
def lib() -> C.CDLL:
    _built()
    so = _typed(_so("libkilocore"), *_headers(C.c_float))
    if bool(so.kc_model_frozen()) != frozen():
        raise CoreError("the library's model is not this process's")
    return so


@functools.cache
def _headers(real: type) -> list[header.Header]:
    return header.headers(real)


@functools.cache
def struct(name: str, exact: bool = False) -> type[C.Structure]:
    """The ctypes class of the C++ struct ``name``: one of kernel/host/core/core.h's, or the model's own
    (header.HEADERS). ``exact``: with its numbers in double, as the laptop's build of the model has them."""
    return next(h.structs[name] for h in _headers(C.c_double if exact else C.c_float) if name in h.structs)


def as_dict(v: C.Structure) -> dict:
    """The struct's values by name: arrays as lists, a struct in it as a dict, characters as str (a row of names
    keeps the NULs between them)."""
    out = {}
    for name, t in v._fields_:
        x = getattr(v, name)
        if isinstance(x, C.Structure):
            x = as_dict(x)
        elif isinstance(x, C.Array):
            x = list(x)
        elif isinstance(x, bytes):
            at = getattr(type(v), name)
            x = C.string_at(C.addressof(v) + at.offset, at.size).rstrip(b"\0").decode()
        out[name] = x
    return out


def floats(v) -> C.Array:
    v = [float(x) for x in v]
    return (C.c_float * len(v))(*v)


def doubles(v) -> C.Array:
    v = tuple(v)
    return (C.c_double * len(v))(*v)


def set_of(args: Iterable[str]) -> dict[str, float]:
    """--set NAME=VALUE ... as with_numbers() takes it. ValueError: a value that is no number."""
    return {k: float(v) for k, _, v in (s.partition("=") for s in args)}


def with_numbers(numbers: dict[str, float] | None, call: Callable[..., Any]) -> Any:
    """What the library's ``call`` gives with these numbers of the model in place of the spec's (kernel/host/core/numbers.h):
    it takes their names, their values, how many, and room to say why not. ValueError: one that cannot be set."""
    numbers = numbers or {}
    why = C.create_string_buffer(160)
    got = call((C.c_char_p * len(numbers))(*(n.encode() for n in numbers)), doubles(numbers.values()), len(numbers), why)
    if why.value:
        raise ValueError(why.value.decode())
    return got


@functools.cache
def points() -> tuple[str, ...]:
    """The points that may touch the floor, by their bit in a rest's contacts (kernel/mind/engine/rest.h)."""
    so, out = lib(), []
    while (n := so.kc_point_name(len(out))) is not None:
        out.append(n.decode())
    return tuple(out)


def points_in(bits: int) -> set[str]:
    return {n for i, n in enumerate(points()) if bits >> i & 1}
