"""``python -m kilo.logs refresh [DIR] [--write] [--check]``: everything the repository derives from the
recordings folder (default its data/), brought up to date in one step after every fetch.

In this order:

1. **the index** (``DIR/index.json``, kilo.logs.index): every file listed, the observations too; the entries of
   files that did not change kept as they are, the notes always;
2. **the battery table and the hardware's bounds** (``[battery.pack]``, ``[battery.bounds]`` and
   ``move_floor_mv`` in protocol/spec.toml): exactly what ``kilo log battery --write DIR`` writes (it is run
   here), refused as it refuses: when the recordings are behind the table (a new card or pack: that command's
   ``--card-reset`` or ``--new-pack``);
3. **each gait's own turn** (``[model.travel]`` ``*_yaw_dps`` walking straight, ``*_turn_yaw_dps`` turning in
   place, kilo.logs.walks): the mean over boots of what the walks show, against the spec's. One that differs
   by more than OWN_TOL is reported; with ``--write`` its new value (one decimal) and its ``[model.about]``
   source are written, when it is measured in MIN_BOOTS boots or more (fewer: reported, not written, and not
   counted as stale);
4. **the generated protocol files and their copies** (protocol/gen.py, protocol/vendor.py), when the spec
   changed or they are stale.

Idempotent: a second run finds nothing to do. ``--check`` writes nothing and exits 1 when any of it is stale
(``test_data_is_refreshed`` runs it). What it derives from the folder is cached (CACHE_DIR) under the folder's
files, the spec and this checkout's mind/kilo code, so a check of a folder that has not changed takes a moment;
reading data/ afresh takes about half a minute.
"""

from __future__ import annotations

import argparse
import contextlib
import hashlib
import io
import json
import subprocess
import sys
import tempfile
import tomllib
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any, Callable

REPO = Path(__file__).resolve().parents[3]
SPEC = REPO / "protocol" / "spec.toml"
OWN_TOL = 0.1          # deg/s: an own turn this close to the mean over boots is the mean
MIN_BOOTS = 2          # an own turn is written only from this many boots or more
CACHE_VERSION = 1
CACHE_DIR = Path.home() / ".cache" / "kilo" / "refresh"
HINT = "run python -m kilo.logs refresh"


@dataclass
class OwnTurn:
    """One gait and motion's own turn: the spec's and what the walks show."""
    key: str                 # [model.travel]'s key, e.g. walk_turn_yaw_dps
    gait: str
    motion: str              # straight, turn
    spec_dps: float
    mean_dps: float          # the mean over boots of each boot's (seconds-weighted) mean
    by_boot: dict[str, float]
    sd_dps: float | None
    stretches: int

    @property
    def boots(self) -> int:
        return len(self.by_boot)

    @property
    def off(self) -> float:
        return self.mean_dps - self.spec_dps

    @property
    def differs(self) -> bool:
        return abs(self.off) > OWN_TOL

    @property
    def writable(self) -> bool:
        return self.boots >= MIN_BOOTS

    @property
    def stale(self) -> bool:
        return self.differs and self.writable

    @property
    def value(self) -> str:
        return f"{self.mean_dps:.1f}"

    def source(self) -> str:
        """Its [model.about] source: where the number comes from."""
        vals = list(self.by_boot.values())
        what = "turns in place" if self.motion == "turn" else "straight stretches"
        sd = f", sd {self.sd_dps:.1f}" if self.sd_dps is not None else ""
        return (f"{self.stretches} {what} in {self.boots} boots: {min(vals):+.1f} to {max(vals):+.1f} by boot{sd}; "
                f"the mean over boots (kilo.logs.walks over data/)")


@dataclass
class Derived:
    """What the folder gives, before anything is written."""
    index: str                       # index.json's text
    spec: str                        # the spec with the battery table and bounds the recordings give
    battery_held: str | None         # why the battery table is not written (the recordings behind it)
    own: list[OwnTurn] = field(default_factory=list)


# ---- deriving ----------------------------------------------------------------------------------

def _battery(folder: Path, spec_text: str) -> tuple[str, str | None]:
    """The spec as ``kilo log battery --write folder`` leaves it (run on a copy), and why it would not write."""
    from kilo.logs import battery

    with tempfile.TemporaryDirectory() as tmp:
        spec = Path(tmp) / "spec.toml"
        spec.write_text(spec_text)
        args = argparse.Namespace(spec=str(spec), files=[str(folder)], new_pack=None, card_reset=None, json=False,
                                  write=True)
        err = io.StringIO()
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(err):
            rc = battery.main(args)
        if rc != 0:
            why = next((ln for ln in err.getvalue().splitlines() if ln.startswith("not written")),
                       err.getvalue().strip() or f"kilo log battery exited {rc}")
            return spec_text, why
        return spec.read_text(), None


def own_turns(folder: Path, spec_text: str) -> list[OwnTurn]:
    """Each gait and motion the engine's walks in the folder show, its own turn against the spec's."""
    from kilo.logs import walks

    travel = tomllib.loads(spec_text)["model"]["travel"]
    out = []
    for g in walks.turning(walks.data_facts(folder), walks.live_model(spec_text)):
        if not g["stretches"]:
            continue
        key = f"{g['gait']}_{'yaw_dps' if g['motion'] == 'straight' else 'turn_yaw_dps'}"
        out.append(OwnTurn(key, g["gait"], g["motion"], float(travel[key]), float(g["own_mean_dps"]),
                           dict(g["own_by_boot"]), g["own_sd_dps"], int(g["stretches"])))
    return out


def _key(folder: Path, spec_text: str) -> str:
    """The cache's key: the folder's files (names, sizes, times), its index, the spec, the mind's code."""
    from kilo.logs import index

    h = hashlib.sha1(f"{CACHE_VERSION}:{folder.resolve()}".encode())
    h.update(spec_text.encode())
    for rel in sorted(index.data_files(folder)):
        st = (folder / rel).stat()
        h.update(f"{rel}:{st.st_size}:{st.st_mtime_ns}\n".encode())
    ix = folder / index.INDEX
    h.update(ix.read_bytes() if ix.exists() else b"")
    for p in sorted((REPO / "mind" / "kilo").rglob("*.py")):
        h.update(p.relative_to(REPO).as_posix().encode())
        h.update(p.read_bytes())
    return h.hexdigest()[:24]


def derive(folder: Path, spec_text: str, cache: bool = True) -> Derived:
    """What the folder gives: the index, the spec's battery sections, the own turns (cached)."""
    from kilo.logs import index

    cp = CACHE_DIR / f"{_key(folder, spec_text)}.json"
    if cache and cp.exists():
        try:
            d = json.loads(cp.read_text())
            return Derived(d["index"], d["spec"], d["battery_held"], [OwnTurn(**o) for o in d["own"]])
        except (ValueError, TypeError, KeyError):
            pass
    ix = index.text(index.build(folder, index.load(folder)))
    spec, held = _battery(folder, spec_text)
    d = Derived(ix, spec, held, own_turns(folder, spec_text))
    if cache:
        CACHE_DIR.mkdir(parents=True, exist_ok=True)
        tmp = cp.with_suffix(".part")
        tmp.write_text(json.dumps(asdict(d)))
        tmp.replace(cp)
    return d


# ---- what changed --------------------------------------------------------------------------------

def _index_lines(old: str, new: str) -> list[str]:
    try:
        o = json.loads(old) if old else {}
    except ValueError:
        o = {}
    n = json.loads(new)

    def entries(ix: dict[str, Any]) -> dict[str, Any]:
        return {**{f"boot {e.get('boot')}": e for e in ix.get("boots", [])},
                **{f"set {e.get('set')}": e for e in ix.get("sets", [])}}

    a, b = entries(o), entries(n)
    out = [f"index: {k} added" for k in b if k not in a]
    out += [f"index: {k} gone" for k in a if k not in b]
    out += [f"index: {k} changed" for k in b if k in a and a[k] != b[k]]
    return out or ["index: changed (its layout)"]


def _battery_lines(old: str, new: str) -> list[str]:
    from kilo.logs import battery

    t0, t1 = battery.read_table(old), battery.read_table(new)
    out = []
    for name in sorted(set(t0.moves) | set(t1.moves)):
        a, b = t0.moves.get(name), t1.moves.get(name)
        if a == b:
            continue
        if a is None:
            out.append(f"battery: {name} new: limit {b.limit_mv} mV from {b.plays} plays (design {b.design})")
        elif b is None:
            out.append(f"battery: {name} dropped (was {a.limit_mv} mV from {a.plays} plays)")
        else:
            out.append(f"battery: {name} limit {a.limit_mv} -> {b.limit_mv} mV ({b.limit_mv - a.limit_mv:+d}), "
                       f"plays {a.plays} -> {b.plays}" + (f", design {a.design} -> {b.design}"
                                                           if a.design != b.design else ""))
    if (t0.since_boot, t0.pack_floor_mv, t0.floor_mv) != (t1.since_boot, t1.pack_floor_mv, t1.floor_mv):
        out.append(f"battery: the pack since boot {t0.since_boot} -> {t1.since_boot}, the floor "
                   f"{t0.floor_mv} -> {t1.floor_mv} mV (the limits written against {t0.pack_floor_mv} -> "
                   f"{t1.pack_floor_mv})")
    _, _, b0 = battery.read_bounds(old)
    _, _, b1 = battery.read_bounds(new)
    for k in sorted(set(b0) | set(b1)):
        if b0.get(k) != b1.get(k):
            x, y = b0.get(k), b1.get(k)
            out.append(f"battery bounds: {k} " + (
                f"survived {x.survived_mv} -> {y.survived_mv} mV, failed {x.failed_mv} -> {y.failed_mv} mV"
                if x is not None and y is not None else ("new" if x is None else "gone")))
    return out or ["battery: changed"]


def _generated_stale(run: Callable[..., Any]) -> list[str]:
    """protocol/gen.py --check and vendor.py --check: the stale ones' complaints."""
    out = []
    for script in ("gen.py", "vendor.py"):
        r = run([sys.executable, str(REPO / "protocol" / script), "--check"], cwd=REPO, capture_output=True,
                text=True)
        if r.returncode != 0:
            out.append(f"protocol/{script}: " + ((r.stdout + r.stderr).strip().splitlines() or ["stale"])[-1])
    return out


@dataclass
class Result:
    stale: list[str] = field(default_factory=list)     # what is not what the folder gives (and could be)
    lines: list[str] = field(default_factory=list)     # what changed, or would
    held: list[str] = field(default_factory=list)      # what the folder says that is not written, and why
    wrote: list[str] = field(default_factory=list)     # the files written


def refresh(folder: Path, write: bool = True, write_model: bool = False, cache: bool = True,
            run: Callable[..., Any] = subprocess.run, spec_path: Path | None = None) -> Result:
    """Everything derived from the folder: what is stale, what changed; written unless not write (and the own
    turns only with write_model). spec_path: the spec (default the repository's)."""
    from kilo.cli_model import about_set, toml_set
    from kilo.logs import index

    res = Result()
    spec_path = spec_path or SPEC
    spec_text = spec_path.read_text()
    d = derive(folder, spec_text, cache)
    ix_path = folder / index.INDEX
    old_ix = ix_path.read_text(encoding="utf-8") if ix_path.exists() else ""
    if d.index != old_ix:
        res.stale.append("data/index.json does not list the folder's files as they are")
        res.lines += _index_lines(old_ix, d.index)
        if write:
            index.refresh(folder)
            res.wrote.append(str(ix_path))
    spec = spec_text
    if d.battery_held:
        res.held.append(f"battery: {d.battery_held}")
    elif d.spec != spec_text:
        res.stale.append("the battery table or bounds in protocol/spec.toml are not what the recordings give")
        res.lines += _battery_lines(spec_text, d.spec)
        spec = d.spec
    for o in d.own:
        if not o.differs:
            continue
        line = (f"travel: {o.key} {o.spec_dps:+.1f} in the spec, the recordings {o.mean_dps:+.2f} ({o.off:+.2f}; "
                f"{o.stretches} stretches in {o.boots} boots{'' if o.sd_dps is None else f', sd {o.sd_dps:.1f}'})")
        if not o.writable:
            res.held.append(line + f": measured in fewer than {MIN_BOOTS} boots, not written")
            continue
        res.stale.append(f"[model.travel] {o.key} is not the mean over boots the walks show "
                         "(python -m kilo.logs refresh --write)")
        res.lines.append(line + ("" if write_model else ": --write sets it"))
        if write_model:
            spec = about_set(toml_set(spec, "model.travel", o.key, o.value), f"travel.{o.key}", o.source())
    if write and spec != spec_text:
        spec_path.write_text(spec)
        res.wrote.append(str(spec_path))
    gen = _generated_stale(run)
    if gen and not (write and spec != spec_text):
        res.stale += gen
    if write and (gen or spec != spec_text):
        for script in ("gen.py", "vendor.py"):
            r = run([sys.executable, str(REPO / "protocol" / script)], cwd=REPO, capture_output=True, text=True)
            if r.returncode != 0:
                raise RuntimeError(f"protocol/{script} failed: {(r.stdout + r.stderr).strip()}")
        res.wrote.append("the generated protocol files and their copies (protocol/gen.py, vendor.py)")
    return res


def report(res: Result, write: bool) -> str:
    L = list(res.lines)
    L += [f"not written: {h}" for h in res.held]
    if res.wrote:
        L += [f"wrote {w}" for w in res.wrote]
    elif not res.stale:
        L.append("refresh: everything derived from the recordings is up to date")
    elif not write:
        L.append(f"refresh: stale: {'; '.join(res.stale)}")
    return "\n".join(L)


def check(folder: Path | None = None) -> list[str]:
    """What is stale (nothing is written): empty when the folder, the spec and the generated files agree."""
    from kilo.logs import index

    return refresh(folder or index.default_dir(), write=False).stale


def is_data(folder: Path) -> bool:
    """The repository's own data/ (the spec is refreshed only from that)."""
    return folder.resolve() == (REPO / "data").resolve()


def after_fetch(folder: Path, say: Callable[[str], None] = print) -> None:
    """What every fetch into the repository's data/ ends with: the refresh (the own turns only reported)."""
    if not is_data(folder):
        return
    say("refresh (python -m kilo.logs refresh):")
    try:
        res = refresh(folder)
    except (OSError, RuntimeError, ValueError) as e:
        say(f"  refresh FAILED: {e}; run python -m kilo.logs refresh")
        return
    for line in report(res, True).splitlines():
        say("  " + line)


def main(args: argparse.Namespace) -> int:
    from kilo.logs import index

    folder = Path(args.dir).expanduser() if args.dir else index.default_dir()
    if not folder.is_dir():
        print(f"no folder {folder}", file=sys.stderr)
        return 1
    if not is_data(folder) and not args.check:
        print(f"{folder} is not the repository's data/: its recordings do not write the repository's spec "
              "(--check only)", file=sys.stderr)
        return 1
    res = refresh(folder, write=not args.check, write_model=args.write, cache=not args.no_cache)
    print(report(res, not args.check))
    return 1 if args.check and res.stale else 0
