"""``python -m kilo.logs refresh [DIR] [--write] [--check]``: everything the repository derives from the
recordings folder (default its data/), brought up to date in one step after every fetch.

In this order:

1. **the index** (``DIR/index.json``, kilo.logs.index): every file listed, the observations too, each
   entry described by the code of now, the notes kept;
2. **the battery table and the hardware's bounds** (``[battery.pack]``, ``[battery.bounds]`` and
   ``move_floor_mv`` in protocol/learned.toml): exactly what ``kilo log battery --write DIR`` writes (it is run
   here), refused as it refuses: when the recordings are behind the table (a new card or pack: that command's
   ``--card-reset`` or ``--new-pack``); and **what he has been shown to do** (``[limits]``, kilo.logs.limits);
3. **each gait's own turn** (``[model.travel]`` ``*_yaw_dps`` walking straight, ``*_turn_yaw_dps`` turning in
   place, kilo.logs.walks): the mean over boots of what the walks show, against the spec's. One that differs
   by more than OWN_TOL is reported; with ``--write`` its new value (one decimal) and its ``[model.about]``
   source are written, when it is measured in MIN_BOOTS boots or more (fewer: reported, not written, and not
   counted as stale);
4. **how far each gait goes of what its feet push** (``[model.travel]`` ``*_ground_frac``, kilo.logs.walks): the mean over
   boots of the walks toward a wall that count, against the spec's, reported and written the same way when it is
   further off than such a walk may be out (``[loops.travel]`` ``ground_err_max``);
5. **how late each source is** (``[sources]`` ``lag_ms``, kilo.logs.sources): the middle over the boots that say,
   against the model's, reported the same way when it is further off than ``[loops.cross]`` ``lag_tol_ms`` and the
   boots' own spread, from ``lag_boots_min`` boots on. It is kept by hand (protocol/model.toml): never written.

It writes no file of the spec but learned.toml. What is generated from the spec is not its business: every build
and every import makes that (protocol/gen.py).

Idempotent: a second run finds nothing to do. ``--check`` writes nothing and exits 1 when any of it is stale
(``test_data_is_refreshed`` runs it). What it derives from the folder is cached (CACHE_DIR) under the folder's
files, the spec and this checkout's code (CODE), so a check of a folder that has not changed takes a moment;
reading data/ afresh takes a minute or two.
"""

from __future__ import annotations

import argparse
import contextlib
import hashlib
import io
import json
import statistics
import sys
import tempfile
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any, Callable

from kilo import protocol
from kilo.protocol import kilo_protocol as P
from kilo.protocol import kilo_spec

REPO = Path(__file__).resolve().parents[3]
OWN_TOL = 0.1          # deg/s: an own turn this close to the mean over boots is the mean
MIN_BOOTS = 2          # an own turn or a ground share is written only from this many boots or more
CACHE_VERSION = 7
CODE = (("mind/kilo", (".py",)), ("kernel/mind", (".h", ".cpp")), ("kernel/host/core", (".h", ".cpp")))  # what derives
CACHE_DIR = Path.home() / ".cache" / "kilo" / "refresh"
HINT = "run python -m kilo.logs refresh"


@dataclass
class Learned:
    """A number of the model the recordings measure over the boots: the spec's and theirs."""
    table: str               # its table and key: "model.travel", "walk_turn_yaw_dps"
    key: str
    unit: str
    spec: float
    mean: float              # over the boots
    by_boot: dict[str, float]
    sd: float | None
    count: int               # of what each boot's is made of
    what: str                # ... "straight stretches"
    tol: float               # this close is the same
    boots_min: int           # known from this many boots or more
    tool: str                # what measures it
    digits: int = 1          # it is written with
    sets: bool = True        # --write sets it (learned.toml's); else a person does (model.toml's)

    @property
    def boots(self) -> int:
        return len(self.by_boot)

    @property
    def off(self) -> float:
        return self.mean - self.spec

    @property
    def differs(self) -> bool:
        return abs(self.off) > self.tol

    @property
    def writable(self) -> bool:
        return self.boots >= self.boots_min

    @property
    def stale(self) -> bool:
        return self.differs and self.writable

    @property
    def value(self) -> str:
        return f"{self.mean:.{self.digits}f}"

    def source(self) -> str:
        """Its [model.about] source: where the number comes from."""
        vals = list(self.by_boot.values())
        n = self.digits
        sd = f", sd {self.sd:.{n}f}" if self.sd is not None else ""
        return (f"{self.count} {self.what} in {self.boots} boots: {min(vals):+.{n}f} to {max(vals):+.{n}f} by boot{sd}; "
                f"the mean over boots ({self.tool} over data/)")


@dataclass
class Derived:
    """What the folder gives, before anything is written."""
    index: str                       # index.json's text
    learned: str                     # learned.toml with the battery table, its bounds and the limits the recordings give
    battery_held: str | None         # why the battery table is not written (the recordings behind it)
    numbers: list[Learned] = field(default_factory=list)


# ---- deriving ----------------------------------------------------------------------------------

def _battery(folder: Path, learned: str) -> tuple[str, str | None]:
    """learned.toml as ``kilo log battery --write folder`` leaves it (run on a copy), and why it would not write."""
    from kilo.logs import battery

    with tempfile.TemporaryDirectory() as tmp:
        copy = Path(tmp) / kilo_spec.LEARNED.name
        copy.write_text(learned)
        args = argparse.Namespace(learned=str(copy), files=[str(folder)], new_pack=None, card_reset=None, json=False,
                                  write=True)
        err = io.StringIO()
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(err):
            rc = battery.main(args)
        if rc != 0:
            why = next((ln for ln in err.getvalue().splitlines() if ln.startswith("not written")),
                       err.getvalue().strip() or f"kilo log battery exited {rc}")
            return learned, why
        return copy.read_text(), None


def _limits(folder: Path, learned: str) -> str:
    """learned.toml with [limits] as the recordings give it."""
    from kilo.logs import limits, walks

    return limits.with_evidence(learned, limits.evidence([folder], walks.live_model(learned)))


def own_turns(folder: Path, learned: str) -> list[Learned]:
    """Each gait and motion the engine's walks in the folder show, its own turn against the spec's."""
    from kilo.logs import walks

    travel = kilo_spec.load(learned)["model"]["travel"]
    out = []
    for g in walks.turning(walks.data_facts(folder), walks.live_model(learned)):
        if not g["stretches"]:
            continue
        key = f"{g['gait']}_{'yaw_dps' if g['motion'] == 'straight' else 'turn_yaw_dps'}"
        what = "turns in place" if g["motion"] == "turn" else "straight stretches"
        out.append(Learned("model.travel", key, "deg/s", float(travel[key]), float(g["own_mean_dps"]), dict(g["own_by_boot"]),
                           g["own_sd_dps"], int(g["stretches"]), what, OWN_TOL, MIN_BOOTS, "kilo.logs.walks"))
    return out


def ground_shares(folder: Path, learned: str) -> list[Learned]:
    """How far each gait goes of what its feet push, over the walks toward a wall that count, against the spec's."""
    from kilo.logs import walks

    travel = kilo_spec.load(learned)["model"]["travel"]
    out = []
    for g in walks.ground(walks.data_facts(folder), walks.live_model(learned)):
        by: dict[str, list[float]] = {}
        for w in g["walks"]:
            if w["counted"]:
                by.setdefault(str(w["boot"]), []).append(w["ground_frac"])
        if by:
            boots = {b: statistics.fmean(v) for b, v in by.items()}
            key = f"{g['gait']}_ground_frac"
            out.append(Learned("model.travel", key, "of the push", float(travel[key]), statistics.fmean(boots.values()), boots, g["sd"],
                               g["counted"], "walks toward a wall", P.LOOP_TRAVEL_GROUND_ERR_MAX, MIN_BOOTS, "kilo.logs.walks", digits=2))
    return out


def source_lags(folder: Path) -> list[Learned]:
    """How late each source is against the one it is held to ([sources] lag_ms), over the boots that say."""
    from kilo.logs import sources

    return [Learned(f"sources.{x['source']}", "lag_ms", "ms", x["told_ms"], x["lag_ms"], x["by_boot"], x["spread_ms"], len(x["by_boot"]),
                    "lags", max(P.LOOP_CROSS_LAG_TOL_MS, x["spread_ms"]), P.LOOP_CROSS_LAG_BOOTS_MIN, "kilo.logs.sources", sets=False)
            for x in sources.over_boots(folder) if x["told_ms"] is not None]


def _key(folder: Path, learned: str) -> str:
    """The cache's key: the folder's files (names, sizes, times), its index, the spec, the code that derives."""
    from kilo.logs import index

    h = hashlib.sha1(f"{CACHE_VERSION}:{folder.resolve()}".encode())
    for text in (learned, *(p.read_text() for p in kilo_spec.paths() if p != kilo_spec.LEARNED)):
        h.update(text.encode())
    for rel in sorted(index.data_files(folder)):
        st = (folder / rel).stat()
        h.update(f"{rel}:{st.st_size}:{st.st_mtime_ns}\n".encode())
    ix = folder / index.INDEX
    h.update(ix.read_bytes() if ix.exists() else b"")
    code = [p for d, ends in CODE for p in (REPO / d).rglob("*") if p.suffix in ends]
    for p in sorted(code):
        h.update(p.relative_to(REPO).as_posix().encode())
        h.update(p.read_bytes())
    return h.hexdigest()[:24]


def derive(folder: Path, learned: str, cache: bool = True) -> Derived:
    """What the folder gives: the index, learned.toml's battery sections, the own turns (cached)."""
    from kilo.logs import index

    cp = CACHE_DIR / f"{_key(folder, learned)}.json"
    if cache and cp.exists():
        try:
            d = json.loads(cp.read_text())
            return Derived(d["index"], d["learned"], d["battery_held"], [Learned(**o) for o in d["numbers"]])
        except (ValueError, TypeError, KeyError):
            pass
    ix = index.text(index.build(folder, index.load(folder)))
    new, held = _battery(folder, learned)
    new = _limits(folder, new)
    d = Derived(ix, new, held, own_turns(folder, learned) + ground_shares(folder, learned) + source_lags(folder))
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
    return out


def _limit_lines(old: str, new: str) -> list[str]:
    """Each piece of evidence that came, went or changed its count."""
    a, b = (kilo_spec.load(t)["limits"] for t in (old, new))
    out = []
    for table in ("load_held", "load_gave"):
        x, y = ({(r["move"], r["group"], tuple(r["past_s"])): r["plays"] for r in t[table]} for t in (a, b))
        out += [f"limits: {k[0]}, {k[1].lower().replace('_', ' ')} {table[5:]}: {x.get(k, 0)} -> {y.get(k, 0)} plays"
                for k in {**x, **y} if x.get(k) != y.get(k)]
    x, y = ({(r["move"], r["body"], r["design"]): r for r in t["plays"]} for t in (a, b))
    count = lambda r: "none" if r is None else f"held {r['held']}, off {r['off']}, fell {r['fell']}"  # noqa: E731
    out += [f"limits: {k[0]} on body {k[1]}, design {k[2]}: {count(x.get(k))} -> {count(y.get(k))}"
            for k in {**x, **y} if x.get(k) != y.get(k)]
    return out


@dataclass
class Result:
    stale: list[str] = field(default_factory=list)     # what is not what the folder gives (and could be)
    lines: list[str] = field(default_factory=list)     # what changed, or would
    held: list[str] = field(default_factory=list)      # what the folder says that is not written, and why
    wrote: list[str] = field(default_factory=list)     # the files written
    partial: list[str] = field(default_factory=list)   # the boots the folder holds only a part of


def refresh(folder: Path, write: bool = True, write_model: bool = False, cache: bool = True,
            path: Path = kilo_spec.LEARNED) -> Result:
    """Everything derived from the folder: what is stale, what changed; written unless not write (and the own
    turns only with write_model). path: the learned.toml (default the repository's)."""
    from kilo.cli_model import about_set, toml_set
    from kilo.logs import index

    res = Result()
    old = path.read_text()
    d = derive(folder, old, cache)
    res.partial = [f"boot {b['boot']}: partial, up to {b['partial_to_s']} s (Kilo was still in it at the fetch; the next "
                   "fetch replaces it)" for b in json.loads(d.index).get("boots", []) if b["partial_to_s"] is not None]
    ix_path = folder / index.INDEX
    old_ix = ix_path.read_text(encoding="utf-8") if ix_path.exists() else ""
    if d.index != old_ix:
        res.stale.append("data/index.json does not list the folder's files as they are")
        res.lines += _index_lines(old_ix, d.index)
        if write:
            index.write(folder, d.index)
            res.wrote.append(str(ix_path))
    new = old
    if d.battery_held:
        res.held.append(f"battery: {d.battery_held}")
    if d.learned != old:
        res.stale.append("the battery table, its bounds or the limits in protocol/learned.toml are not what the recordings give")
        res.lines += [*_battery_lines(old, d.learned), *_limit_lines(old, d.learned)] or ["learned.toml: its layout changed"]
        new = d.learned
    for o in d.numbers:
        if not o.differs:
            continue
        line = (f"{o.table.removeprefix('model.')}: {o.key} {o.spec:+.{o.digits}f} {o.unit} in the spec, the recordings {o.mean:+.2f} ({o.off:+.2f}; "
                f"{o.count} {o.what} in {o.boots} boots{'' if o.sd is None else f', sd {o.sd:.{o.digits}f}'})")
        if not o.writable:
            res.held.append(line + f": measured in fewer than {o.boots_min} boots, not written")
            continue
        res.stale.append(f"[{o.table}] {o.key} is not what the recordings show over the boots "
                         f"({'python -m kilo.logs refresh --write' if o.sets else 'protocol/model.toml: set it, and says.lag, by hand'})")
        res.lines.append(line + ("" if write_model and o.sets else ": --write sets it" if o.sets else ": protocol/model.toml has it, by hand"))
        if write_model and o.sets:
            new = about_set(toml_set(new, o.table, o.key, o.value), f"{o.table.removeprefix('model.')}.{o.key}", o.source())
    if write and new != old:
        path.write_text(new)
        if path == kilo_spec.LEARNED:
            protocol.generate()  # refuses a spec that does not hold together
        res.wrote.append(str(path))
    return res


def report(res: Result, write: bool) -> str:
    L = list(res.lines)
    L += res.partial
    L += [f"not written: {h}" for h in res.held]
    if res.wrote:
        L += [f"wrote {w}" for w in res.wrote]
    elif not res.stale:
        L.append("refresh: everything derived from the recordings is up to date")
    elif not write:
        L.append(f"refresh: stale: {'; '.join(res.stale)}")
    return "\n".join(L)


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
