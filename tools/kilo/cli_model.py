"""``kilo model``: Kilo's one body model.

    kilo model show                         every number of the model in plain words: what it is, its
                                            unit, where it came from
    kilo model score [FILES] [--set NAME=VALUE] [--fit NAMES] [--runs]
                                            how well the model predicts the recordings (data/): what
                                            Kilo was sent, replayed in the model, against what his
                                            tilt sensor read; --fit finds the numbers that predict best;
                                            --tricks adds the trick runs
    kilo model steady [FILES] [--json]      how well his walking is foreseen and kept: the share of his rocking the
                                            model tells, the same with the balance in the loop, how far he
                                            is off the plan, and how much the board corrects, his and the loop's
    kilo model fit RUN.krec [...] [--walks] [--apply] [--simulate]
                                            what a self-measurement (C5 twice) says of the model's
                                            numbers (kilo.measure.calib) with their +-, and the change to
                                            protocol/learned.toml it proposes, written as a diff
                                            (--apply: written into it, and
                                            what that changes for Kilo)
    kilo model scale --weight G --reading SIDE,GRAMS,ROLL ...
                                            the kitchen-scale run's centre of mass height (and how far
                                            to the side) from the scale's readings (kilo.measure.scale)

Everything about Kilo's body is in the spec: protocol/model.toml, kept by hand, and
protocol/learned.toml, what his recordings teach. The code reads it through the generated bindings and
kilo.planner.model.BodyModel. ``fit --apply`` edits learned.toml and remakes the bindings (the moves, the state
estimate's table and the rest the mind makes from the model it is built with). It never commits and never touches
Kilo or his card: the owner looks at ``git diff``, runs the test suites and decides.
"""

from __future__ import annotations

import argparse
import json
import os
import re
import subprocess
import sys
from pathlib import Path
from typing import Any

from kilo import EXIT_ERR, EXIT_OK
from kilo.protocol import kilo_protocol as P
from kilo.protocol import kilo_spec

REPO = Path(__file__).resolve().parents[2]
LEARNED = Path("protocol") / kilo_spec.LEARNED.name  # in a checkout


def add_parser(sub: Any) -> None:
    s = sub.add_parser("model", help="Kilo's one body model: show it in plain words, score it, fit it to a "
                                     "self-measurement",
                       description=__doc__.split("\n\n")[0])
    ms = s.add_subparsers(dest="model_cmd", required=True, metavar="ACTION")
    ms.add_parser("show", help="every number of the model and where it came from")
    sc = ms.add_parser("score", help="how well the model predicts the recordings: what Kilo was told, replayed in "
                                     "the model, against what his tilt sensor read (kilo.measure.score)")
    sc.add_argument("files", nargs="*", help="recordings (.krec) or saved segments (.json); default: every one in the repository's data/")
    sc.add_argument("--set", action="append", default=[], metavar="NAME=VALUE",
                    help="score the model with this number changed (names: kilo.measure.score PARAMS), e.g. "
                         "com_x=-3; repeatable")
    sc.add_argument("--runs", action="store_true", help="a line for each run in place of one for each move")
    sc.add_argument("--keep", action="store_true", help="keep how far the model is from him, a move, in data/model-accuracy.json: "
                                                        "what --check holds it to from then on")
    sc.add_argument("--check", action="store_true", help="what the model (as changed by --set) does worse than was kept, over the same boots; "
                                                         "fails if anything is")
    sc.add_argument("--json", action="store_true", help="as data: the boots, a row a move, and with --check what is worse")
    sc.add_argument("--fit", metavar="NAMES", help="find the numbers that predict the fit set best, e.g. "
                                                  "imu_pitch,imu_roll,com_x (slow: minutes)")
    sc.add_argument("--procs", type=int, default=0, help="threads (default: half the CPUs, at most 8)")
    st = ms.add_parser("steady", help="how well his walking is foreseen and kept, a line a gait (kilo.measure.score steadiness)")
    st.add_argument("files", nargs="*", help="recordings (.krec); default: every one in the repository's data/")
    st.add_argument("--json", action="store_true", help="as data")
    st.add_argument("--procs", type=int, default=0, help="jobs at once (default: half the CPUs, at most 8)")
    fp = ms.add_parser("fit", help="what a self-measurement says of the model's numbers, with +-, and the spec change it "
                                   "proposes (a diff; kilo.measure.calib)")
    fp.add_argument("files", nargs="*", help="the self-measurements' recordings (.krec, C5 twice)")
    fp.add_argument("--walks", action="store_true", help="add every floor gait of the repository's data/ to the replay")
    fp.add_argument("--names", default=None, help="the numbers to fit (default: kilo.measure.calib FIT_NAMES)")
    fp.add_argument("--out", type=Path, default=None, help="where to write FILE.model-fit.json and FILE.model.diff "
                                                           "(default: next to the first recording)")
    fp.add_argument("--apply", action="store_true", help="also write the proposed change into protocol/learned.toml "
                                                         "and regenerate what is made from it, and say what changes for Kilo (never commits)")
    fp.add_argument("--simulate", action="store_true", help="instead: made-up runs with known numbers, fitted")
    fp.add_argument("-n", type=int, default=2, help="--simulate: how many runs")
    fp.add_argument("--procs", type=int, default=0, help="threads (default: half the CPUs, at most 8)")
    kp = ms.add_parser("scale", help="the kitchen-scale run: the centre of mass's height from the scale's readings "
                                     "(kilo.measure.scale)")
    kp.add_argument("--weight", type=float, required=True, help="all of Kilo on the scale, grams")
    kp.add_argument("--reading", action="append", default=[], metavar="SIDE,GRAMS,ROLL",
                    help="one reading: the side on the scale (left or right), what the scale read, the roll kilo "
                         "monitor showed; repeat for every reading")


# ---- the model, in words -------------------------------------------------------------------------
def _value(key: str) -> Any:
    return getattr(P, "MODEL_" + key.replace(".", "_").upper())


def _num(v: Any) -> str:
    if isinstance(v, (tuple, list)):
        return "(" + ", ".join(_num(x) for x in v) + ")"
    if isinstance(v, float):
        return f"{v:g}"
    return str(v)


# the title of a table of [model]'s; one without shows its own name
SECTIONS = {"": "Masses, reach and servo timing", "correction": "Corrections from a self-measurement",
            "servo": "Servo zeros (calibration)", "tail": "The tail", "outline": "The frame's outline",
            "head": "The head", "contact": "The floor", "lying": "Lying", "moves": "The moves' own shapes",
            "inertia": "Inertia", "sensor": "The distance sensor",
            "travel": "How far the body goes for the feet's push (kilo log wall), how he turns (the heading "
                      "hold), how the trot rocks, how far he goes stopping"}
LEG_PARAMS = (("LEG_L1_MM", "upper leg, shoulder to knee"), ("LEG_L2_MM", "lower leg, knee to the foot's centre"),
              ("LEG_LB_MM", "front feet to back feet (taken as the shoulders' spacing)"),
              ("LEG_W_MM", "left feet to right feet"))


def show() -> str:
    from kilo.planner.model import BodyModel

    m = BodyModel()
    L = ["Kilo's body model (protocol/model.toml, protocol/learned.toml; the code reads it from there and nowhere else)",
         ""]

    def row(name: str, val: str, unit: str, what: str, src: str) -> None:
        L.append(f"  {name:<28} {val + (' ' + unit if unit else ''):<26} {what}  [{src}]")

    L.append("Size")
    for name, what in LEG_PARAMS:
        p = P.PARAMS_BY_NAME[name]
        row(name, _num(p.default), "mm", what, ": ".join(P.STANDING[f"params.{name.lower()}"]))
    prefixes = dict.fromkeys(k.split(".")[0] if "." in k else "" for k in P.MODEL_ABOUT)
    for prefix, title in [*SECTIONS.items(), *((p, p) for p in prefixes if p not in SECTIONS)]:
        keys = [k for k in P.MODEL_ABOUT if (k.split(".")[0] if "." in k else "") == prefix]
        if not keys:
            continue
        L += ["", title]
        for k in keys:
            what, unit, src = P.MODEL_ABOUT[k]
            row(k.split(".")[-1], _num(_value(k)), unit, what, src)
    cx, cy, ch = m.stance_com()
    L += ["", "Worked out from the above, standing ready to walk",
          f"  weight {m.total_g:.0f} g; centre of mass {cx:.1f} mm ahead of the middle of the shoulders, "
          f"{cy:+.1f} mm to the left, {ch:.1f} mm above the floor"]
    return "\n".join(L)


# ---- the spec, edited -------------------------------------------------------------------------------
def _section(text: str, table: str) -> tuple[int, int]:
    m = re.search(rf"^\[{re.escape(table)}\]\s*$", text, re.M)
    if not m:
        raise ValueError(f"no [{table}] in the text")
    nxt = re.compile(r"^\[", re.M).search(text, m.end())
    return m.end(), nxt.start() if nxt else len(text)


def toml_get(text: str, table: str, key: str) -> str:
    a, b = _section(text, table)
    m = re.search(rf"^{re.escape(key)} = (.*)$", text[a:b], re.M)
    if not m:
        raise ValueError(f"no {key} in [{table}]")
    return m.group(1).strip()


def toml_set(text: str, table: str, key: str, value: str) -> str:
    a, b = _section(text, table)
    body, n = re.subn(rf"^{re.escape(key)} = .*$", f"{key} = {value}", text[a:b], count=1, flags=re.M)
    if n != 1:
        raise ValueError(f"no {key} in [{table}]")
    return text[:a] + body + text[b:]


def about_set(text: str, key: str, source: str) -> str:
    """[model.about]'s source string of ``key`` (its third): a tool wrote the number, so it is LEARNED
    (protocol/standing.toml)."""
    source = f"LEARNED: {source.removeprefix('LEARNED: ')}"
    a, b = _section(text, "model.about")
    k = f'"{key}"' if "." in key else key
    body, n = re.subn(rf'^({re.escape(k)} = \[".*", ".*", )".*"\]$', lambda m: f'{m.group(1)}"{source}"]',
                      text[a:b], count=1, flags=re.M)
    if n != 1:
        raise ValueError(f"no {key} in [model.about]")
    return text[:a] + body + text[b:]


# ---- what the model means for Kilo (run in the tree it describes) ---------------------------------------
GAITS = ("walk", "trot", "crawl")
STATIC = ("walk", "crawl")  # the gaits whose weight the engine keeps inside three feet (the trot rocks on two)


def metrics() -> dict:
    """Numbers that say what this checkout's model means for Kilo: where his centre of mass is
    standing, and for every walk the least distance his centre of mass keeps inside his feet
    while at least three are down (the engine keeps each gait's margin_mm, kernel/mind/engine/gait.cpp),
    and the largest lean it plans. Run by ``fit --apply`` before and after (a subprocess: the
    model is read at import)."""
    from kilo import engine
    from kilo.planner.model import BodyModel

    m = BodyModel()
    cx, cy, ch = m.stance_com()
    out: dict = {"stance_com": [round(cx, 2), round(cy, 2), round(ch, 2)], "total_g": round(m.total_g, 1),
                 "walks": {}}
    for name in GAITS:
        rows, _, _ = engine.plan(name, None, ticks=600)
        worst, pitch, roll = None, 0.0, 0.0
        for t in rows:
            if bin(t.support).count("1") >= 3:
                worst = t.margin if worst is None else min(worst, t.margin)
            pitch, roll = max(pitch, abs(t.plan_pitch)), max(roll, abs(t.plan_roll))
        out["walks"][name] = {"static": name in STATIC,
                              "min_margin_mm": None if worst is None else round(worst, 2),
                              "max_pitch_deg": round(pitch, 2), "max_roll_deg": round(roll, 2)}
    return out


def _run(tree: Path, args: list[str], cwd: Path | None = None, stdout: Path | None = None,
         timeout: float = 3600) -> subprocess.CompletedProcess:
    env = dict(os.environ, PYTHONPATH=str(tree / "tools"))
    r = subprocess.run([sys.executable, *args], cwd=str(cwd or tree), env=env, capture_output=True, text=True,
                       timeout=timeout)
    if stdout is not None and r.returncode == 0:
        stdout.write_text(r.stdout)
    return r


def _metrics_of(tree: Path) -> dict:
    r = _run(tree, ["-c", "import json; from kilo.cli_model import metrics; print(json.dumps(metrics()))"],
             cwd=tree / "tools")
    if r.returncode != 0:
        raise RuntimeError("the engine's walks failed on this model:\n" + r.stderr[-2000:])
    return json.loads(r.stdout)


def regenerate(tree: Path, say=print) -> list[str]:
    """The bindings made from the spec, remade in ``tree``. Returns what failed. (The mind makes its moves and tables
    from the model it is built with: nothing else to regenerate.)"""
    say("  the bindings (protocol/gen.py)")
    r = _run(tree, ["protocol/gen.py"])
    return [] if r.returncode == 0 else ["protocol/gen.py: " + (r.stderr or r.stdout).strip().splitlines()[-1][:300]]


def report(before: dict, after: dict) -> str:
    L = ["What changes for Kilo:"]
    b, a = before["stance_com"], after["stance_com"]
    L.append(f"  centre of mass, standing: {b[0]:.1f} -> {a[0]:.1f} mm ahead of the shoulders' middle, "
             f"{b[1]:+.1f} -> {a[1]:+.1f} mm to the left, {b[2]:.1f} -> {a[2]:.1f} mm above the floor")
    L.append("  each walk: the least his centre of mass stays inside his feet with three or more down "
             "(the engine keeps the walk 3.5 mm and the crawl 8 mm inside), and the most it leans him")
    for name, w in after["walks"].items():
        w0 = before["walks"].get(name, {})

        def f(v):
            return "-" if v is None else f"{v:.1f}"
        kind = "" if w.get("static") else "  (a rocking gait: it does not keep him inside by design)"
        L.append(f"    {name:<9} margin {f(w0.get('min_margin_mm'))} -> {f(w['min_margin_mm'])} mm; "
                 f"pitch {f(w0.get('max_pitch_deg'))} -> {f(w['max_pitch_deg'])} deg, "
                 f"roll {f(w0.get('max_roll_deg'))} -> {f(w['max_roll_deg'])} deg" + kind)
    return "\n".join(L)


def score_cmd(args: argparse.Namespace) -> int:
    """``kilo model score``: the table of kilo.measure.score, for the model as it is (and as changed by
    --set, or as fitted by --fit)."""
    from kilo.logs.index import INDEX
    from kilo.measure import score as SC
    from kilo.planner.model import BodyModel

    if args.keep and (args.files or args.set or args.fit or args.check) or args.check and (args.files or args.fit):
        raise ValueError("--keep and --check: of the model, over every recording")
    if args.json and (args.fit or args.runs):
        raise ValueError("--json: the moves' rows, without --fit and --runs")
    segs = SC.load_segments(args.files or None, tricks=True)
    kept = json.loads(SC.accuracy_file().read_text()) if args.check else {}
    if args.check:
        segs = [s for s in segs if s.boot in kept["boots"]]
    if not segs:
        print("kilo model score: no recording with a walk or a play in it", file=sys.stderr)
        return EXIT_ERR
    model = BodyModel()
    changed = {}
    for s in args.set:
        k, _, v = s.partition("=")
        if k not in SC.PARAMS:
            raise ValueError(f"--set {k}: not one of " + ", ".join(SC.PARAMS))
        changed[k] = float(v)
    ev = SC.Evaluator(segs, args.procs)
    preds = {"the planner's own": [s.plan for s in segs], "the model": ev.predict(model)}
    base = SC.with_values(model, changed)
    if changed:
        preds["changed"] = ev.predict(base)
    if args.fit:
        names = [n.strip() for n in args.fit.split(",") if n.strip()]
        bad = [n for n in names if n not in SC.PARAMS]
        if bad:
            raise ValueError("--fit: not known: " + ", ".join(bad))
        out = SC.fit(SC.Evaluator([s for s in segs if not s.held_out and not s.play], args.procs), base, names, say=print)
        fitted = SC.with_values(base, out.values)
        print("fitted on the fit set; +-: each boot's own best value, every recording (their median and spread "
              "over the root of their number):")
        for k in names:
            step = SC.PARAMS[k][0] * 2
            sp = SC.spread(ev, fitted, k, [out.values[k] + d * step for d in (-2, -1, 0, 1, 2)])
            print(f"  {k:<10} {out.start[k]:8.2f} -> {out.values[k]:8.2f}   boots: median {sp['median']:.2f} "
                  f"+- {sp['pm']:.2f} ({len(sp['boots'])} boots)   {SC.PARAMS[k][1]}")
        preds["fitted"] = ev.predict(fitted)
    rows = SC.by_move(segs, preds)
    now = SC.accuracy(rows, "changed" if changed else "the model")
    worse = SC.worse(now, kept["moves"]) if args.check else []
    if args.keep:
        SC.keep_accuracy(SC.recorded((SC.accuracy_file().parent / INDEX).read_text()), now, SC.accuracy_file())
    if args.json:
        print(json.dumps({"boots": sorted({s.boot for s in segs}), "moves": now, "worse": worse}))
        return EXIT_ERR if worse else EXIT_OK
    print("rms of (read - predicted), degrees, pitch / roll; the predictions are the dynamics' with the board's own "
          "code before them, \"the planner's own\" is what each POSE said")
    print(SC.table(segs, preds) if args.runs else SC.moves_table(rows))
    if worse:
        print("worse than was kept (kilo model score --keep):", *map(SC.worse_line, worse), sep="\n  ")
    return EXIT_ERR if worse else EXIT_OK


def fit_cmd(args: argparse.Namespace) -> int:
    """``kilo model fit``: on the recordings, or on made-up runs with --simulate."""
    from kilo.measure import calib as CB

    if args.simulate:
        print("simulated runs (the model with planted numbers; NOT Kilo):")
        print(CB.format_check(CB.simulate(args.n, procs=args.procs)))
        return EXIT_OK
    if not args.files:
        raise ValueError("kilo model fit: give the self-measurement's recording(s), or --simulate")
    names = tuple(n.strip() for n in args.names.split(",")) if args.names else CB.FIT_NAMES
    return fit_files(args.files, names, args.walks, args.out, args.apply, args.procs)


def fit_files(files: list, names: tuple = (), walks: bool = False, out: Path | None = None, apply: bool = False,
              procs: int = 0) -> int:
    """kilo.measure.calib on recorded self-measurements: the numbers, how the walks it did not see score with
    them, and the change to protocol/learned.toml (written into it with ``apply``)."""
    from kilo.measure import calib as CB
    from kilo.measure import score as SC
    from kilo.planner.model import BodyModel

    segs, signs = CB.from_recordings(files, walks=walks)
    if not segs:
        raise ValueError("kilo model fit: no self-measurement (C5 twice) in " + ", ".join(map(str, files)))
    res = CB.fit(segs, names=names or CB.FIT_NAMES, procs=procs, say=print)
    res.signs = signs
    old = (REPO / LEARNED).read_text()
    new, notes = CB.proposal(res, old)
    print(CB.format_result(res, notes))
    seen = {s.name for s in segs}
    others = [s for s in SC.load_segments(None) if s.what != "measure" and s.name not in seen]
    if others:
        model = BodyModel()
        a, b = (SC.total([SC.score(s, p) for s, p in zip(others, preds)]) for preds in
                SC.Evaluator(others, procs).predict_many([model, SC.with_values(model, res.values)]))
        print(f"the walks it did not see (data/), pitch / roll rms over {a['n']} ticks: model {a['rms_pitch']:.2f} / "
              f"{a['rms_roll']:.2f}, fitted {b['rms_pitch']:.2f} / {b['rms_roll']:.2f} deg"
              + ("" if b["rms"] < a["rms"] else ": WORSE, so the fit is not Kilo's body: do not apply it"))
    j, d = CB.write(res, notes, new, old, out or Path(files[0]))
    print(f"wrote {j} and {d} (the proposed change)")
    if not apply:
        print("nothing changed here; `kilo model fit ... --apply` writes it into protocol/learned.toml")
        return EXIT_OK
    if new == old:
        return EXIT_OK
    before = _metrics_of(REPO)
    (REPO / LEARNED).write_text(new)
    print("protocol/learned.toml changed; remaking what is made from it:")
    failed = regenerate(REPO)
    for f in failed:
        print(f"  FAILED: {f}")
    print(report(before, _metrics_of(REPO)))
    print("look at `git diff`, run the test suites, and commit or `git checkout protocol` as you decide")
    return EXIT_ERR if failed else EXIT_OK


def local(args: argparse.Namespace) -> int:
    try:
        if args.model_cmd == "fit":
            return fit_cmd(args)
        if args.model_cmd == "scale":
            from kilo.measure import scale as SK
            f = SK.fit([SK.parse(r) for r in args.reading], args.weight)
            print(SK.format_fit(f))
            return EXIT_OK
        if args.model_cmd == "show":
            print(show())
            return EXIT_OK
        if args.model_cmd == "steady":
            from kilo.measure import score as SC
            rows = SC.steadiness(SC.load_segments(args.files or None), args.procs)
            print(json.dumps(rows) if args.json else SC.steady_table(rows))
            return EXIT_OK
        return score_cmd(args)
    except (OSError, ValueError, RuntimeError) as e:
        print(f"kilo model: {e}", file=sys.stderr)
        return EXIT_ERR
