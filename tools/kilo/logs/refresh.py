"""``python -m kilo.logs refresh [DIR] [--write] [--check]``: everything the repository derives from the
recordings folder (default its data/), brought up to date in one step after every fetch.

1. **the index** (``DIR/index.json``, kilo.logs.index): every file listed, the observations too, each
   entry described by the code of now, the notes kept;
2. **what each boot shows** (``DIR/learned.json``) and **what the model learns from all of them** (protocol/learned.toml):
   the stages of ``[learning]`` in protocol/streams.toml, run by kilo.logs.learning, with what each learned number rests on and
   what it leaves of a boot it was not learned from (``[evidence]``). The tables (the battery, what he has been shown to do)
   are written each time, and so is what a learned number is said to come from (``[model.about]``). A single number that the
   recordings put elsewhere, further than its tolerance and from ``[loops.evidence]`` ``boots_min`` boots or more, is told, and
   written with ``--write``. The battery table is refused when the
   recordings are behind it (a new card or pack: ``kilo log battery --card-reset`` or ``--new-pack``); an estimate that leaves
   more of the boots left out than when it was last written is told and refused (``--accept NUMBER`` takes it).

It says which boots ``DIR/model-accuracy.json`` has not gone over (what holds the model to his recordings): keeping its figures
is a person's to do, for the model may have got worse (``kilo model score --check``, ``--keep``).

It writes no file of the spec but learned.toml: a source's lag, kept by hand in protocol/model.toml, is only told. What is
generated from the spec is not its business: every build and every import makes that (protocol/gen.py).

Idempotent: a second run finds nothing to do. ``--check`` writes nothing and exits 1 when any of it is stale
(``test_data_is_refreshed`` runs it). ``--evidence`` prints what every learned number rests on. What it derives from the folder is
cached (CACHE_DIR) under the folder's files, the spec and this checkout's code, so a check of a folder that has not
changed takes a moment. When something has, a stage over a boot is run again where an input it names in ``[learning]`` (the
boot's recording, a number, a file of its code) is not what its rows were made from, and nowhere else; what was run and why
is told first (kilo.logs.learning Learner). ``--set loops.pack.step_s=20`` (again for more) says what the recordings would teach with
another choice of the learning's own numbers (learning.TRIED), and writes nothing. ``--no-cache`` runs them all: a few minutes.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import sys
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any, Callable

from kilo import protocol
from kilo.logs import learning
from kilo.logs.learning import Shows
from kilo.logs.made_with import made_with
from kilo.protocol import kilo_protocol as P
from kilo.protocol import kilo_spec

REPO = Path(__file__).resolve().parents[3]
CACHE_VERSION = 9
CACHE_DIR = Path.home() / ".cache" / "kilo" / "refresh"
HINT = "run python -m kilo.logs refresh"


@dataclass
class Derived:
    """What the folder gives, before anything is written."""
    index: str                       # index.json's text
    kept: str                        # learned.json's
    learned: str                     # learned.toml with the tables the recordings give
    held: list[str] = field(default_factory=list)       # what is not written, or got worse, and why
    shows: list[Shows] = field(default_factory=list)
    ran: list[str] = field(default_factory=list)        # the stages that were run again, and why


# ---- deriving ----------------------------------------------------------------------------------

def _key(folder: Path, learned: str, accept: tuple[str, ...]) -> str:
    """The cache's key: the folder's files (names, sizes, times), its index, the spec, the code that derives."""
    from kilo.logs import index

    h = hashlib.sha1(f"{CACHE_VERSION}:{folder.resolve()}:{accept}".encode())
    for text in (learned, *(p.read_text() for p in kilo_spec.paths() if p != kilo_spec.LEARNED)):
        h.update(text.encode())
    for rel in sorted(index.data_files(folder)):
        st = (folder / rel).stat()
        h.update(f"{rel}:{st.st_size}:{st.st_mtime_ns}\n".encode())
    ix = folder / index.INDEX
    h.update(ix.read_bytes() if ix.exists() else b"")
    # (the stages are called by the name the spec has them under, so what refresh() itself is made with does not hold them)
    for fn in ("refresh.refresh", *(st.fn for st in learning.LEARNING.values() if st.fn)):
        h.update(json.dumps(made_with(fn)).encode())
    return h.hexdigest()[:24]


def derive(folder: Path, learned: str, cache: bool = True, accept: tuple[str, ...] = (), tried: dict[str, float] | None = None) -> Derived:
    """What the folder gives: the index, what each boot shows, what the model learns of it (cached). ``tried``: with these numbers of the
    learning in place of the spec's; nothing of that is cached."""
    from kilo.logs import index

    cp = CACHE_DIR / f"{_key(folder, learned, accept)}.json"
    if tried:
        learning.go_by(tried)
    if cache and not tried and cp.exists():
        try:
            d = json.loads(cp.read_text())
            return Derived(d["index"], d["kept"], d["learned"], d["held"], [Shows(**o) for o in d["shows"]])  # (nothing was run)
        except (ValueError, TypeError, KeyError):
            pass
    ix = index.text(index.build(folder, index.load(folder)))
    kept_at, made_at = folder / learning.KEPT, CACHE_DIR / f"{hashlib.sha1(str(folder.resolve()).encode()).hexdigest()[:24]}.made"
    was = learning.Kept.read(kept_at.read_text()) if kept_at.exists() else learning.Kept()
    learner = learning.Learner(learned, made_at.read_text() if cache and made_at.exists() else "", tried)
    kept = learning.over_boots([folder], learned, learner=learner, was=was)
    new, shows, held = learning.over_all(kept, learned, accept=accept, learner=learner)
    held = kept.not_run + held
    d = Derived(ix, kept.text(), new, held, shows, learner.report())
    if cache and not tried:
        CACHE_DIR.mkdir(parents=True, exist_ok=True)
        tmp = cp.with_suffix(".part")
        tmp.write_text(json.dumps(asdict(d)))
        tmp.replace(cp)
        tmp = made_at.with_suffix(".making")
        tmp.write_text(learner.text())
        tmp.replace(made_at)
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


def _kept_lines(old: str, new: str) -> list[str]:
    """Which boots' rows of which streams came, went or changed."""
    a, b = (learning.Kept.read(t or "{}") for t in (old, new))
    out: dict[str, list[int]] = {}
    for name in sorted({*a.rows, *b.rows}):
        out[name] = [boot for boot in sorted({*a.of(name), *b.of(name)}) if a.of(name).get(boot) != b.of(name).get(boot)]
    return [f"what the boots show: {name} of boots {', '.join(map(str, boots))}" for name, boots in out.items() if boots] or \
        [f"{learning.KEPT}: changed (its layout)"]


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
    x, y = ({(r["move"], r["body"], r["design"], r["from"].lower()): r for r in t["plays"]} for t in (a, b))
    count = lambda r: "none" if r is None else f"held {r['held']}, off {r['off']}, fell {r['fell']}"  # noqa: E731
    out += [f"limits: {k[0]} on body {k[1]}, design {k[2]}, from {k[3]}: {count(x.get(k))} -> {count(y.get(k))}"
            for k in {**x, **y} if x.get(k) != y.get(k)]
    return out


@dataclass
class Result:
    stale: list[str] = field(default_factory=list)     # what is not what the folder gives (and could be)
    lines: list[str] = field(default_factory=list)     # what changed, or would
    held: list[str] = field(default_factory=list)      # what the folder says that is not written, and why
    wrote: list[str] = field(default_factory=list)     # the files written
    partial: list[str] = field(default_factory=list)   # the boots the folder holds only a part of
    ran: list[str] = field(default_factory=list)       # the learning stages that were run again, and why
    judged: list[str] = field(default_factory=list)    # how often the limits were wrong of the recorded plays, and of which
    lacks: list[int] = field(default_factory=list)     # the boots model-accuracy.json has not gone over (kilo.measure.score)
    evidence: list[str] = field(default_factory=list)  # what each learned number rests on (learning.evidence_report)


def _show_line(o: Shows) -> str:
    left = "" if "told" not in o.leaves else f"; the spec's leaves {o.leaves['told']:g} over them, {o.leaves['left_out']:g} on one left out" \
        if "left_out" in o.leaves else f"; the spec's leaves {o.leaves['told']:g}"
    return (f"{o.number} {o.told:+.{o.digits}f} {o.unit} in the spec, the recordings {o.value:+.2f} ({o.off:+.2f}; "
            f"{o.n} {o.what} in {len(o.boots)} boots{'' if o.sd is None else f', sd {o.sd:.{o.digits}f}'}{left})")


def refresh(folder: Path, write: bool = True, write_model: bool = False, cache: bool = True,
            path: Path = kilo_spec.LEARNED, accept: tuple[str, ...] = (), tried: dict[str, float] | None = None) -> Result:
    """Everything derived from the folder: what is stale, what changed; written unless not write (and the single
    numbers only with write_model). path: the learned.toml (default the repository's)."""
    from kilo.cli_model import about_set, toml_set
    from kilo.logs import index, learn, limits, plan
    from kilo.measure import score

    res = Result()
    old = path.read_text()
    d = derive(folder, old, cache, accept, tried)
    res.ran = d.ran
    res.partial = [f"boot {b['boot']}: partial, up to {b['partial_to_s']} s (Kilo was still in it at the fetch; the next "
                   "fetch replaces it)" for b in json.loads(d.index).get("boots", []) if b["partial_to_s"] is not None]
    for name, text, lines in ((index.INDEX, d.index, _index_lines), (learning.KEPT, d.kept, _kept_lines)):
        p = folder / name
        was = p.read_text(encoding="utf-8") if p.exists() else ""
        if text != was:
            res.stale.append(f"{name} is not what the folder's files give")
            res.lines += lines(was, text)
            res.lines += plan.newly(folder, was, text) if name == learning.KEPT else []
            if write:
                index.write(folder, text, name)
                res.wrote.append(str(p))
    res.held += d.held
    kept = folder / score.accuracy_file().name
    if kept.exists():
        res.lacks = sorted(set(score.recorded(d.index)) - set(json.loads(kept.read_text())["boots"]))
    if res.lacks:
        res.stale.append(f"{kept.name} has not gone over every boot, so nothing holds the model to them")
        res.lines.append(f"{kept.name}: not gone over: boots {', '.join(map(str, res.lacks))}: kilo model score --check, and when "
                         "nothing is worse kilo model score --keep")
    if d.learned != old:
        res.stale.append("the battery table, its bounds or the limits in protocol/learned.toml are not what the recordings give")
        res.lines += [*_battery_lines(old, d.learned), *_limit_lines(old, d.learned)] or ["learned.toml: its layout changed"]
    new, written = d.learned, []
    bodies, abouts = learning.Kept.read(d.kept).bodies, kilo_spec.load(new)["model"]["about"]
    for o in d.shows:
        rule = learning.ruled(o.row(bodies), None, o)
        if o.refused:
            continue
        if not rule.differs:
            # (the number stands; what it is said to come from is a tool's text as [evidence] is, and goes with the recordings)
            about = o.number.removeprefix("model.")
            if o.sets and o.value is not None and rule.enough and abouts.get(about, ("", "", ""))[2].startswith("LEARNED:"):
                worded = about_set(new, about, o.source())
                if worded != new:
                    res.stale.append(f"what [model.about] says {about} comes from is not what the recordings show")
                    res.lines.append(f"{o.number}: where it comes from: {o.source()}")
                    new = worded
            continue
        line = _show_line(o)
        if not rule.enough:
            res.held.append(line + f": measured in fewer than {o.boots_min or P.LOOP_EVIDENCE_BOOTS_MIN} boots, not written")
            continue
        table, key = o.number.rsplit(".", 1)
        res.stale.append(f"[{table}] {key} is not what the recordings show over the boots "
                         f"({'python -m kilo.logs refresh --write' if o.sets else 'protocol/model.toml: set it, and says.lag, by hand'})")
        res.lines.append(line + ("" if write_model and o.sets else ": --write sets it" if o.sets else ": protocol/model.toml has it, by hand"))
        if write_model and o.sets:
            new = about_set(toml_set(new, table, key, o.text), o.number.removeprefix("model."), o.source())
            written.append(o.number)
    rows = learning.rows_of(d.shows, bodies, new, written)
    if rows != learning.evidence(new):
        res.stale.append("[evidence] in protocol/learned.toml is not what the learned numbers rest on")
        res.lines += [f"evidence: {k}: {r['n']} {r['what']} in {len(r['boots'])} boots" for k, r in rows.items() if learning.evidence(new).get(k) != r]
        new = learning.with_evidence(new, rows)
    res.judged = limits.misjudged(learning.Kept.read(d.kept)) + learning.no_better(rows)
    res.evidence = learning.evidence_report(rows) + learn.on_three_feet(learning.Kept.read(d.kept))
    if write and new != old:
        path.write_text(new)
        if path == kilo_spec.LEARNED:
            protocol.generate()  # refuses a spec that does not hold together
        res.wrote.append(str(path))
    return res


def report(res: Result, write: bool) -> str:
    L = [*res.ran, *res.lines, *res.partial]
    L += [f"told: {h}" for h in res.held]
    L += res.judged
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
    tried = {k: float(v) for k, _, v in (x.partition("=") for x in args.set or ())}
    res = refresh(folder, write=not args.check and not tried, write_model=args.write and not tried, cache=not args.no_cache, accept=tuple(args.accept or ()), tried=tried)
    print(report(res, not args.check and not tried))
    if args.evidence:
        print("\n".join(res.evidence))
    return 1 if args.check and res.stale else 0
