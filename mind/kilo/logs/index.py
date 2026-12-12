"""The recordings folder's index (data/index.json): which build every data set is from, and what is in it.

    python -m kilo.logs index [DIR]        rebuild DIR/index.json (default the repository's data/)

Every fetch (``kilo card PATH --fetch``, ``kilo fetch --host``, ``kilo runs --fetch``, ``kilo record fetch``)
refreshes it; the command rebuilds it from the files. Either way an entry whose files (names and sizes) are
the ones it lists is kept as it is, and the fields no file can give (``notes``, and ``fetched_by`` once known)
are carried over from the index already there.

Two lists:

- ``boots``: one entry per boot number, for the files the fetch writes (kilo.recordings): rec-card-bN.krec,
  kilo-card-bN.log, run-bN-..., card-bN-... and anything else named for the boot (a fit's run-bN-....fit.json).
- ``sets``: every other file, grouped by name less its suffix: recordings named by the laptop's clock
  (``kilo record fetch``, a run fetched with no boot number), a ``kilo log --save`` log, and the copies under
  older/ made by earlier versions of the fetch.

Each entry: ``files`` (path in the folder: bytes), ``boot``, ``mind_build``, ``options`` (the build options the
mind's first log line names, e.g. the rear-up key), ``body`` (each body build that said HELLO, in order, with its
protocol: a boot that flashed the body has two), ``protocol`` (the last HELLO's), ``started`` (wall time, UTC,
only when the data holds one, with ``started_from`` saying how), ``duration_s`` (a boot or a time range: the
mind's clock at the last thing recorded; a run's file: the run's own length), ``battery_mv`` (the first and last TELEMETRY reading), ``pack`` (a whole boot's: the lowest true voltage, the
board's filter undone, and what played then; every failure sign with its voltages; how the boot ended: at
rest or mid-move, the last voltages and the last move: kilo.logs.lowpack), ``moves`` (each move by name: how many times,
and how each ended, in the mind's own words: DONE, STOPPED, FELL, REFUSED, ...), ``live`` (a boot fetched while
Kilo was in it), ``fetched_by`` (card or network, when known), ``notes`` (free text, kept across rebuilds),
``observations`` (a boot's: each observations/bN-<name>.md, with its "source:" and "play:" lines; data/README.md
says what one holds). Whatever the files do not say is null.
"""

from __future__ import annotations

import json
import re
import sys
import time
from collections import OrderedDict
from pathlib import Path
from typing import Any, Iterable

from kilo.logs import flight, walkrec

INDEX = "index.json"
NOT_DATA = ("README.md", INDEX, ".gitattributes")  # the folder's own files, not data
SUFFIXES = (".fit.json", ".krec", ".kwalk", ".kilolog", ".log", ".txt", ".json", ".jsonl")
KEPT = ("notes", "fetched_by")  # what no file says: carried over from the index already there

_BOOT_FILE = re.compile(r"^(?:rec-card-|kilo-card-|card-|run-)b(\d+)[-.]")
_MIND = re.compile(r"Kilo mind, build (\w+)((?: \([^)]*\))*)")
_PAREN = re.compile(r"\(([^)]*)\)")
_HELLO = re.compile(r"HELLO proto ([\d.]+) build (\w+)")
_PLAY = re.compile(r"trick (\S+): playing \(")
_END = re.compile(r"trick (\S+): (DONE|STOPPED|PREEMPTED|FELL|TRICK_DONE \w+) after \d+ ms")
_FAIL = re.compile(r"trick (\S+): (refused: |no link|the body |POSE )")
_REFUSED = re.compile(r"^remote \w\d \(0x[0-9A-Fa-f]+, .*?\): (\S+) refused")
_OBSERVATION = re.compile(r"^observations/b(\d+)-[^/]+\.md$")
_CARD_LINE = re.compile(r"^\s*(\d+(?:\.\d+)?) ([A-Z]) (.*)$")
_RUN_MARKS = ("trick", "measure", "setup")
NEAR_US = 50_000       # a run's own marks lie within this of its begin and end
OUTSIDE_US = 1_000_000  # a log line this close to a run is that run's


def default_dir() -> Path:
    from kilo.log import DEFAULT_DIR

    return DEFAULT_DIR


# ---- what the files say --------------------------------------------------------------------------

def log_lines(path: Path) -> list[tuple[int, str, str]]:
    """A saved log's lines as (mind time us, level, text): the card's "t_ms L text" or a saved
    ``kilo log --save`` log's "seconds L text"."""
    out = []
    try:
        text = path.read_text(encoding="utf-8", errors="replace")
    except OSError:
        return out
    for line in text.splitlines():
        m = _CARD_LINE.match(line)
        if not m:
            continue
        t = m.group(1)
        us = int(float(t) * 1e6) if "." in t else int(t) * 1000
        out.append((us, m.group(2), m.group(3)))
    return out


def _iso(wall: float | None) -> str | None:
    return None if wall is None else time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime(wall))


def _builds(texts: Iterable[str]) -> dict[str, Any]:
    """The mind's build and options (its first line) and each body build that said HELLO."""
    d: dict[str, Any] = {"mind_build": None, "options": None, "body": [], "protocol": None}
    for t in texts:
        if d["mind_build"] is None and (m := _MIND.search(t)):
            d["mind_build"] = m.group(1)
            d["options"] = [o for o in _PAREN.findall(m.group(2)) if not o.startswith("KILO-MIND-")]
        if m := _HELLO.search(t):
            if all(b["build"] != m.group(2) for b in d["body"]):
                d["body"].append({"build": m.group(2), "protocol": m.group(1)})
            d["protocol"] = m.group(1)
    return d


def _ended(word: str | None) -> str:
    """How a move ended, in the mind's words: one word in capitals (DONE, STOPPED, FELL), a longer reason as
    it is."""
    w = (word or "unknown").replace("TRICK_DONE ", "").strip()
    return w.upper() if " " not in w else w


def _one_run(meta: dict[str, Any]) -> int | None:
    """The run a one-run file was cut for (its meta), None for a whole boot or a time range."""
    if "run" in meta:
        return int(meta["run"])
    w = meta.get("walk")
    if isinstance(w, dict) and "id" in w:
        return int(w["id"]) & ((1 << 20) - 1)
    return None


def moves(s: flight.Stream | None, logs: list[tuple[int, str]]) -> list[dict[str, Any]]:
    """Each move by name, in the order first played: its kind, how many times, and how each ended.

    The recorder's runs (each walk, trick and self-measurement: the head MARK names it, the ``end`` MARK says
    how it ended; a run whose end is not in the data: "NOT RECORDED"), then the tricks the log shows played
    outside every run (a mind that ran them without a run), and the moves a key asked for that were refused
    before they started."""
    rows: list[tuple[int, str, str, str]] = []
    spans: list[tuple[int, int]] = []
    if s is not None:
        only = _one_run(s.meta)
        for r in s.runs:
            if r.begin_us is None or (only is not None and r.id != only):
                continue
            hi = r.end_us if r.end_us is not None else (s.t_last_us or r.begin_us)
            spans.append((r.begin_us, hi))
            near = [m for m in s.marks if r.begin_us - NEAR_US <= m.t_us <= hi + NEAR_US]
            head = next((m for m in near if m.word in _RUN_MARKS
                         and (m.word == "setup" or m.fields.get("id") in (None, str(r.id)))), None)
            kind, name = r.kind, r.kind
            if head is not None and head.word == "trick":
                name = head.fields.get("trick") or "trick"
            elif head is not None and head.word == "measure":
                kind, name = "measure", "self-measurement"
            elif head is not None:
                name = " ".join(x for x in (head.fields.get("pattern"), head.fields.get("dir")) if x) or "walk"
            end = [m for m in near if m.word == "end" and m.t_us >= r.begin_us - NEAR_US]
            how = "NOT RECORDED" if r.end_us is None else _ended(end[-1].fields.get("reason") if end else None)
            rows.append((r.begin_us, kind, name, how))
        if only is not None:
            logs = []

    def inside(t: int) -> bool:
        return any(lo - OUTSIDE_US <= t <= hi + OUTSIDE_US for lo, hi in spans)

    cur: list | None = None
    for t, text in logs:
        if m := _PLAY.search(text):
            if cur is not None and cur[3] is None:
                cur[3] = "UNKNOWN"
            cur = [t, "trick", m.group(1), None]
            if not inside(t):
                rows.append(cur)  # type: ignore[arg-type]
            continue
        if cur is not None and cur[3] is None:
            if (e := _END.search(text)) and e.group(1) == cur[2]:
                cur[3] = _ended(e.group(2))
            elif (f := _FAIL.search(text)) and f.group(1) == cur[2]:
                cur[3] = "REFUSED" if f.group(2).startswith("refused") else "FAILED"
        if (k := _REFUSED.match(text)) and not inside(t):
            rows.append((t, "trick", k.group(1), "REFUSED"))
    out: "OrderedDict[tuple[str, str], dict[str, Any]]" = OrderedDict()
    for t, kind, name, how in sorted(rows, key=lambda r: r[0]):
        e = out.setdefault((kind, name), {"move": name, "kind": kind, "plays": 0, "ended": {}})
        e["plays"] += 1
        how = how or "UNKNOWN"
        e["ended"][how] = e["ended"].get(how, 0) + 1
    return list(out.values())


def merge_moves(lists: list[list[dict[str, Any]]]) -> list[dict[str, Any]]:
    """moves() of several files as one list."""
    out: "OrderedDict[tuple[str, str], dict[str, Any]]" = OrderedDict()
    for ms in lists:
        for m in ms:
            e = out.setdefault((m["kind"], m["move"]), {"move": m["move"], "kind": m["kind"], "plays": 0, "ended": {}})
            e["plays"] += m["plays"]
            for k, n in m["ended"].items():
                e["ended"][k] = e["ended"].get(k, 0) + n
    return list(out.values())


def describe(rec: Path | None, log: Path | None, kwalk: Path | None = None) -> dict[str, Any]:
    """What a recording (.krec), a saved log and a format-1 walk (.kwalk) say: every field but files and notes."""
    d: dict[str, Any] = {"boot": None, "mind_build": None, "options": None, "body": [], "protocol": None,
                         "started": None, "started_from": None, "duration_s": None, "battery_mv": None,
                         "pack": None, "moves": [], "live": False, "fetched_by": None}
    lines = log_lines(log) if log is not None else []
    s = None
    meta: dict[str, Any] = {}
    if rec is not None:
        try:
            s = flight.load(rec)
            meta = s.meta
        except (OSError, ValueError):
            s = None
    d.update(_builds([t for _, _, t in lines]))
    if s is not None and d["mind_build"] is None and not d["body"]:  # no saved log: the recording's own lines
        d.update(_builds(g.text for g in s.logs))
    if s is not None:
        if not d["body"]:  # no HELLO in the data: the run's own MARK names the builds
            for m in s.marks:
                if m.fields.get("body_build"):
                    p = m.fields.get("proto")
                    proto = f"{int(p) // 100}.{int(p) % 100}" if p and p.isdigit() else None
                    d["body"] = [{"build": m.fields["body_build"], "protocol": proto}]
                    d["protocol"] = proto
                    break
        if d["mind_build"] is None:
            d["mind_build"] = next((m.fields["mind_build"] for m in s.marks if m.fields.get("mind_build")),
                                   meta.get("mind_build"))
        one = _one_run(meta)
        run = s.run(one) if one is not None else None
        if run is not None and run.begin_us is not None and run.end_us is not None:
            d["duration_s"] = round((run.end_us - run.begin_us) / 1e6, 1)
        elif one is None and s.t_last_us is not None:
            d["duration_s"] = round(s.uptime_s(s.t_last_us), 1)
        bat = [m.batt_mv for _, m in s.telemetry() if m.batt_mv]
        if bat:
            d["battery_mv"] = {"first": bat[0], "last": bat[-1]}
        if one is None:  # a whole boot: the pack's lowest, every failure sign, how it ended (kilo.logs.lowpack)
            d["pack"] = pack_of(s)
        d["live"] = bool(meta.get("live"))
        d["boot"] = meta.get("boot") or next((b.boot for b in s.blocks if b.boot), None)
        if meta.get("start_wall") is not None:
            d["started"], d["started_from"] = _iso(meta["start_wall"]), "the run's start on the fetching computer's clock"
        elif meta.get("fetched_wall") is not None and meta.get("uptime_ms") is not None and _one_run(meta) is None \
                and meta.get("mind_t0_ms") is not None:
            d["started"] = _iso(meta["fetched_wall"] - meta["uptime_ms"] / 1000)
            d["started_from"] = "the fetch's time on the fetching computer's clock less the mind's uptime then"
        if str(meta.get("source", "")).startswith("kilo card"):
            d["fetched_by"] = "card"
        elif "uptime_ms" in meta:
            d["fetched_by"] = "network"
        logs = [(g.t_us, g.text) for g in s.logs]
    else:
        logs = [(t, x) for t, _, x in lines]
    if s is None and lines:
        d["duration_s"] = round(lines[-1][0] / 1e6, 1)
    d["moves"] = moves(s, logs)
    if kwalk is not None:
        try:
            meta, _ = walkrec.read_file(kwalk)
        except (OSError, ValueError):
            meta = {}
        w = meta.get("walk") or {}
        d["mind_build"] = d["mind_build"] or meta.get("mind_build")
        if meta.get("start_wall") is not None:
            d["started"], d["started_from"] = _iso(meta["start_wall"]), "the walk's start on the fetching computer's clock"
        if w.get("duration_ms") is not None:
            d["duration_s"] = round(w["duration_ms"] / 1000, 1)
        if w:
            name = " ".join(str(w[k]) for k in ("gait", "dir") if w.get(k)) or "walk"
            d["moves"] = [{"move": name, "kind": "walk", "plays": 1, "ended": {_ended(w.get("end")): 1}}]
        if "uptime_ms" in meta or "fetched_wall" in meta:
            d["fetched_by"] = "network"
    return d


def pack_of(s: flight.Stream) -> dict[str, Any] | None:
    """A boot's pack in words: its lowest true voltage and what played, each failure sign, how it ended."""
    from kilo.logs import lowpack

    b = lowpack.of_stream(s)
    if b is None:
        return None
    low = b.low
    e = b.ending
    return {"lowest": None if low is None else {"true_mv": low.true_mv, "filtered_mv": low.filtered_mv,
                                                "at_s": low.uptime_s, "playing": low.playing},
            "signs": [{"kind": x.kind, "at_s": x.uptime_s, "true_mv": x.true_mv, "filtered_mv": x.filtered_mv,
                       "playing": x.playing} for x in b.signs],
            "ended": None if e is None else {"at_s": e.uptime_s, "mid_move": e.mid_move, "playing": e.playing,
                                             "true_mv": e.true_mv, "filtered_mv": e.filtered_mv,
                                             "last_move": e.last_move, "update": e.update}}


# ---- the index -----------------------------------------------------------------------------------

def data_files(folder: Path) -> dict[str, int]:
    """Every data file in the folder (its path in it: bytes), the folder's own files and partial writes left out."""
    out = {}
    for p in sorted(folder.rglob("*")):
        rel = p.relative_to(folder).as_posix()
        if p.is_file() and rel not in NOT_DATA and not p.name.endswith(".part"):
            out[rel] = p.stat().st_size
    return out


def _stem(rel: str) -> str:
    for suf in SUFFIXES:
        if rel.endswith(suf):
            return rel[:-len(suf)]
    return rel


def group(files: dict[str, int]) -> tuple[dict[int, dict[str, int]], dict[str, dict[str, int]],
                                          dict[int, dict[str, int]]]:
    """The files as boots (top-level files named for a boot), sets (the rest, by name less suffix) and each
    boot's observations (observations/bN-<name>.md)."""
    boots: dict[int, dict[str, int]] = {}
    sets: dict[str, dict[str, int]] = {}
    seen: dict[int, dict[str, int]] = {}
    for rel, size in files.items():
        m = _BOOT_FILE.match(rel) if "/" not in rel else None
        o = _OBSERVATION.match(rel)
        if m:
            boots.setdefault(int(m.group(1)), {})[rel] = size
        elif o:
            seen.setdefault(int(o.group(1)), {})[rel] = size
        else:
            sets.setdefault(_stem(rel), {})[rel] = size
    return boots, sets, seen


def observation(folder: Path, rel: str, size: int) -> dict[str, Any]:
    """An observation's head lines (README.md: "source:", "play:") and its size."""
    d: dict[str, Any] = {"file": rel, "bytes": size, "source": None, "play": None}
    try:
        lines = (folder / rel).read_text(encoding="utf-8", errors="replace").splitlines()
    except OSError:
        return d
    for line in lines:
        key, sep, value = line.partition(":")
        if sep and key.strip().lower() in ("source", "play") and d[key.strip().lower()] is None:
            d[key.strip().lower()] = value.strip()
    return d


def _entry(folder: Path, files: dict[str, int], boot: int | None) -> dict[str, Any]:
    def first(*sufs: str, start: str = "") -> Path | None:
        names = [n for n in files if n.endswith(sufs) and Path(n).name.startswith(start)]
        return folder / sorted(names)[0] if names else None

    if boot is not None:
        rec = folder / f"rec-card-b{boot}.krec"
        log = folder / f"kilo-card-b{boot}.log"
        d = describe(rec if rec.name in files else None, log if log.name in files else None)
        if rec.name not in files:  # no whole recording: each run's file says what it holds
            runs = [describe(folder / n, None) for n in sorted(files) if n.startswith("run-") and n.endswith(".krec")]
            for r in runs:
                for k in ("mind_build", "protocol", "battery_mv"):
                    d[k] = d[k] or r[k]
                d["body"] = d["body"] or r["body"]
            d["moves"] = merge_moves([r["moves"] for r in runs])
        d["boot"] = boot
    else:
        d = describe(first(".krec"), first(".log"), first(".kwalk"))
    head = {"files": dict(sorted(files.items())), "boot": d.pop("boot")}
    return dict(head, **d, notes="", observations=[])


def build(folder: Path, old: dict[str, Any] | None = None, fetched: dict[int, str] | None = None) -> dict[str, Any]:
    """The index of folder: old's entries kept where their files are unchanged, old's notes and routes carried
    over, fetched ({boot: "card" | "network"}) the route of the boots this fetch wrote."""
    old = old or {}
    was_boots = {e["boot"]: e for e in old.get("boots", []) if e.get("boot") is not None}
    was_sets = {e["set"]: e for e in old.get("sets", []) if e.get("set")}
    boots, sets, seen = group(data_files(folder))
    out_boots, out_sets = [], []
    for b in sorted(set(boots) | set(seen)):
        files = boots.get(b, {})
        prev = was_boots.get(b)
        e = prev if prev is not None and prev.get("files") == dict(sorted(files.items())) else _entry(folder, files, b)
        e = _carry(e, prev, (fetched or {}).get(b))
        e["observations"] = [observation(folder, rel, n) for rel, n in sorted(seen.get(b, {}).items())]
        out_boots.append(e)
    for key, files in sorted(sets.items()):
        prev = was_sets.get(key)
        e = prev if prev is not None and prev.get("files") == dict(sorted(files.items())) else \
            dict({"set": key}, **_entry(folder, files, None))
        out_sets.append(_carry(e, prev, None))
    return {"about": "which build every data set in this folder is from and what is in it: README.md",
            "boots": out_boots, "sets": out_sets}


def _carry(e: dict[str, Any], prev: dict[str, Any] | None, route: str | None) -> dict[str, Any]:
    e = dict(e)
    if prev is not None:
        e["notes"] = prev.get("notes", "") or e.get("notes", "")
        e["fetched_by"] = e.get("fetched_by") or prev.get("fetched_by")
    if route:
        e["fetched_by"] = route
    return e


def text(index: dict[str, Any]) -> str:
    return json.dumps(index, indent=1, ensure_ascii=False) + "\n"


def load(folder: Path) -> dict[str, Any] | None:
    try:
        return json.loads((folder / INDEX).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None


def refresh(folder: Path, fetched: dict[int, str] | None = None, fresh: bool = False) -> Path:
    """Write folder/index.json (only if it changes): unchanged entries kept unless fresh, notes always kept."""
    old = load(folder)
    if fresh and old is not None:  # every entry from its files again; only what no file says carried over
        old = {"boots": [{"boot": e.get("boot"), **{k: e.get(k) for k in KEPT}} for e in old.get("boots", [])],
               "sets": [{"set": e.get("set"), **{k: e.get(k) for k in KEPT}} for e in old.get("sets", [])]}
    new = text(build(folder, old, fetched))
    path = folder / INDEX
    try:
        same = path.read_text(encoding="utf-8") == new
    except OSError:
        same = False
    if not same:
        folder.mkdir(parents=True, exist_ok=True)
        tmp = path.with_name(f".{INDEX}.part")
        tmp.write_text(new, encoding="utf-8")
        tmp.replace(path)
    return path


def main(args) -> int:
    folder = Path(args.dir).expanduser() if args.dir else default_dir()
    if not folder.is_dir():
        print(f"no folder {folder}", file=sys.stderr)
        return 1
    t = time.monotonic()
    path = refresh(folder, fresh=True)
    ix = load(folder) or {}
    print(f"{path}: {len(ix.get('boots', []))} boots, {len(ix.get('sets', []))} other sets, "
          f"{sum(len(e['files']) for e in ix.get('boots', []) + ix.get('sets', []))} files "
          f"({time.monotonic() - t:.1f} s)")
    return 0
