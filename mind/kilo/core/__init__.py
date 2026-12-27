"""The mind's own code on the laptop: kernel/mind's body model, engine, predictor and rest finder, its
detectors and state estimate, and the trick dynamics, as a library (kernel/host/core/core.h), called through ctypes.

There is no Python copy of any of it, and no text between the two: a call takes and fills plain structs.
The library describes its structs itself (each field's name, type, count and offset), and the ctypes
classes here are made from that: ``struct("kc_tick")`` is the class.

``lib()`` is the library, loaded once a process: ``libkilocore.so`` on the live model, or in a process on the
frozen model (the tests': protocol/frozen.py) ``libkilocore-frozen.so``. ``build()`` makes both up to date
(``make -C kernel/host core``: nothing to do unless a source changed); loading does it first, once a process,
unless ``$KILO_CORE_BUILT`` says a parent process has (the test suite's: mind/tests/conftest.py).

The library's calls are not to be made from two threads at once (the planners count their work in one
place, kernel/mind/engine/work.h).
"""

from __future__ import annotations

import ctypes as C
import fcntl
import functools
import os
import subprocess
from pathlib import Path

from kilo.protocol import kilo_protocol as P

HOST = Path(__file__).resolve().parents[3] / "kernel" / "host"
BUILT = "KILO_CORE_BUILT"
JOINTS = P.JOINT_COUNT

_TYPES = {"f": C.c_float, "d": C.c_double, "c": C.c_char, "?": C.c_bool, "b": C.c_int8, "B": C.c_uint8,
          "h": C.c_int16, "H": C.c_uint16, "i": C.c_int32, "I": C.c_uint32, "q": C.c_int64, "Q": C.c_uint64}


class _Field(C.Structure):
    _fields_ = [("name", C.c_char_p), ("type", C.c_char), ("count", C.c_int32), ("offset", C.c_int32)]


class _Struct(C.Structure):
    _fields_ = [("name", C.c_char_p), ("size", C.c_int32), ("n_fields", C.c_int32), ("fields", C.POINTER(_Field))]


class CoreError(RuntimeError):
    """The library could not be built or loaded."""


def frozen() -> bool:
    """This process is on the tests' frozen model."""
    return bool(getattr(P, "MODEL_FROZEN", False))


def build() -> None:
    """Both libraries brought up to date, as many compilers at once as the free memory holds (tools/jobs.sh);
    one process at a time: a second waits, then finds nothing to do."""
    jobs = subprocess.run(["bash", str(HOST.parents[1] / "tools" / "jobs.sh"), "1200"], capture_output=True, text=True,
                          check=True).stdout.strip()
    (HOST / "build").mkdir(exist_ok=True)
    with open(HOST / "build" / "core.lock", "w") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        r = subprocess.run(["make", "-s", "-C", str(HOST), f"-j{jobs}", "core"], capture_output=True, text=True)
    if r.returncode:
        raise CoreError(f"make -C kernel/host core failed:\n{r.stdout}{r.stderr}")


@functools.cache
def lib() -> C.CDLL:
    if os.environ.get(BUILT) != str(HOST):
        build()
    so = C.CDLL(str(HOST / "build" / ("libkilocore-frozen.so" if frozen() else "libkilocore.so")))
    if bool(so.kc_model_frozen()) != frozen():
        raise CoreError("the library's model is not this process's")
    p, d, f, i = C.c_void_p, C.c_double, C.c_float, C.c_int
    so.kc_struct_at.restype = C.POINTER(_Struct)
    so.kc_point_name.restype = C.c_char_p
    so.kcd_point_name.restype = C.c_char_p
    so.kc_walk_new.restype = so.kcd_play.restype = so.kcd_column.restype = p
    so.kcd_shape.restype = C.c_uint64
    so.kc_head_clear.restype = f
    so.kc_state_name.restype = so.kc_asked_name.restype = C.c_char_p
    for name, args in {
            "kc_walk_error": [p, i, p], "kc_percepts": [p, p, i, p, i], "kc_states": [p, p, i, p],
            "kc_classify": [p, i, i, i, i, p], "kc_measure_script": [p, p, p, i, i, p, i],
            "kc_walk_new": [p, p, p, p], "kc_walk_free": [p], "kc_walk_speed": [p, f], "kc_walk_steer": [p, f],
            "kc_walk_dir": [p, i], "kc_walk_gait": [p, i], "kc_walk_stop": [p], "kc_walk_halt": [p],
            "kc_walk_next": [p, p, i, p], "kc_walk_stats_of": [p, p], "kc_gait": [i, p],
            "kc_paw_wash": [p, f, i, i, p, p], "kc_pee": [p, f, i, i, p, p], "kc_stretch": [p, f, f, i, p, p],
            "kc_posture": [p, p, i, f, p, p], "kc_pop": [p, i, f, f, f, p, p], "kc_rear": [p, f, f, i, p, p],
            "kc_skill": [p, p, i, p, p], "kc_predict": [p, p, p, i, p], "kc_rest": [p, i, p, p, p], "kc_follow": [p, i, p, p, p, f, p],
            "kcd_ik": [p, i, d, d, p], "kcd_fk": [p, d, d, p], "kcd_reach": [p, i, d, p],
            "kcd_leg_lengths": [p, p, d, d, d, p], "kcd_fit_attitude": [p, p, p, i, d, d, d, p],
            "kcd_attitude_of": [d, d, p], "kcd_rotation": [d, d, p], "kcd_plane_coeffs": [d, d, p], "kcd_world_points": [p, p, p, d, d, p],
            "kcd_play": [p, p, p, i, p], "kcd_free": [p], "kcd_played": [p, p], "kcd_column": [p, C.c_char_p, p],
            "kcd_event_at": [p, i, p], "kcd_rigid": [p, i, p, i, p], "kcd_shape": [p, i, p, p, p, p], "kcd_margin": [d, d, p, i], "kcd_stability": [p, p, p, i, d, d]}.items():
        getattr(so, name).argtypes = args
    for name in ("kcd_total_g", "kcd_min_reach", "kcd_margin", "kcd_stability"):
        getattr(so, name).restype = d
    return so


@functools.cache
def _structs() -> dict[str, _Struct]:
    so = lib()
    return {s.contents.name.decode(): s.contents for s in (so.kc_struct_at(i) for i in range(so.kc_struct_count()))}


def fields(name: str) -> list[tuple[str, str, int]]:
    """The struct's fields: (name, type, count)."""
    s = _structs()[name]
    return [(f.name.decode(), f.type.decode(), f.count) for f in s.fields[:s.n_fields]]


@functools.cache
def struct(name: str) -> type[C.Structure]:
    """The ctypes class of the library's struct ``name``, its fields where the library has them."""
    s = _structs()[name]
    out, at = [], 0
    for k, f in enumerate(sorted(s.fields[:s.n_fields], key=lambda f: f.offset)):
        t = _TYPES[f.type.decode()]
        if f.offset > at:
            out.append((f"_pad{k}", C.c_char * (f.offset - at)))
        # (a one-byte type cannot be padded past its place, a wider one starts at the offset it was given)
        out.append((f.name.decode(), t * f.count if f.count > 1 else t))
        at = f.offset + C.sizeof(t) * f.count
    if s.size > at:
        out.append(("_end", C.c_char * (s.size - at)))
    made = type(name, (C.Structure,), {"_pack_": 1, "_fields_": out})
    assert C.sizeof(made) == s.size and all(getattr(made, f.name.decode()).offset == f.offset
                                            for f in s.fields[:s.n_fields]), name
    return made


def as_dict(v: C.Structure) -> dict:
    """The struct's values by name: arrays as lists, characters as str (a row of names keeps the NULs between
    them)."""
    out = {}
    for name, t, count in fields(type(v).__name__):
        x = getattr(v, name)
        if t == "c":
            at = getattr(type(v), name)
            x = C.string_at(C.addressof(v) + at.offset, at.size).rstrip(b"\0")
        out[name] = x.decode() if t == "c" else list(x) if count > 1 else x
    return out


def floats(v) -> C.Array:
    v = [float(x) for x in v]
    return (C.c_float * len(v))(*v)


def doubles(v) -> C.Array:
    v = tuple(v)
    return (C.c_double * len(v))(*v)


@functools.cache
def points() -> tuple[str, ...]:
    """The points that may touch the floor, by their bit in a rest's contacts (kernel/mind/engine/rest.h)."""
    so, out = lib(), []
    while (n := so.kc_point_name(len(out))) is not None:
        out.append(n.decode())
    return tuple(out)


def points_in(bits: int) -> set[str]:
    return {n for i, n in enumerate(points()) if bits >> i & 1}
