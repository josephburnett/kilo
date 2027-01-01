"""python -m kilo.logs: offline log tools (until ``kilo log ...`` is wired into cli.py).

    python -m kilo.logs summary FILE [--json]
    python -m kilo.logs replay FILE [--json] [--with-body-events]
                              what the mind's detectors (kernel/mind/perception) make of the log
    python -m kilo.logs states FILE.krec ... [--changes]   the state estimate (kernel/mind/intent) over recordings,
                              against the posture asked (kilo.logs.states)
    python -m kilo.logs plot FILE --fields pitch,roll[,dist,batt,rate_pitch,mode,balance...]
                              [--out PATH.png|PATH.csv] [--csv]
    python -m kilo.logs walk FILE.kwalk|FILE.krec [--run ID] [--csv OUT] [--plot OUT.png] [--json]
    python -m kilo.logs trick FILE.krec [--run ID] [--csv OUT] [--plot OUT.png] [--json]
    python -m kilo.logs run FILE.krec [--run ID] ...   walk or trick, whichever the run is
    python -m kilo.logs boot FILE.krec [--card-log LOG] [--json]   the whole boot's check: every move (tricks,
                              postures, walks) against the model in one table, every key, the link, the loop
    python -m kilo.logs tricks FILE.krec [--json]   every trick played against the one body model's attitude:
                              OFF BALANCE plays loudly (kilo.logs.watch; summary and trick show it too)
    python -m kilo.logs wall FILE.krec [--run ID] [--json] [--tape START END]   how far he went, by the
                              distance sensor against a wall ahead (kilo.logs.wall)
    python -m kilo.logs battery FILE|DIR ... [--write] [--new-pack BOOT | --card-reset BOOT] [--json]   each
                              play's dip in the pack and the battery each move needs to start (kilo.logs.battery)
    python -m kilo.logs learn FILE|DIR ... [--only strength,margin,charge,corrections,poses,rock,walks] [--json]
                              what every recording can still teach the model: servo strength against the pack's
                              voltage, the tipping margin, the pack's charge, the board's corrections per pose, every held pose against today's model,
                              the trot's rock against how the model has him sway, each walk's turn, ground travel and
                              swing against [model.travel] (kilo.logs.learn; the whole-boot check prints them for its boot)
    python -m kilo.logs limits [--json]   each move: what it asks of him and how it is expected to end by what the recordings
                              show (holds, probe, fails), its plays on this body and before (kilo.logs.limits)
    python -m kilo.logs walks [FILE|DIR ...] [--json]   every walk against [model.travel] and the fits
                              (kilo.logs.walks)
    python -m kilo.logs errors [DIR] [--boot N] [--json] [--no-cache]   how wrong the model was on each boot: every
                              residual (measured - model), the surprises against the earlier boots, a score per
                              area and boot (kilo.logs.errors)
    python -m kilo.logs pictures FILE.krec [--against FILE] [--json] | --export [--out DIR] [--kind raw|half|reduced]
                              the camera's frames, each stage's time against its budget, what was not kept, whether
                              the loop is slower for it; or the pictures as PNG, outside the repository
                              (kilo.logs.pictures)
    python -m kilo.logs corners FILE.krec ... [--set NAME=VALUE ...] [--json]   the corners the stage `points` finds in
                              his own whole frames: how many, and how many of them again in the next frame while
                              he is still (kilo.logs.corners)
    python -m kilo.logs sight FILE.krec|DIR ... [--json]   a row a boot: the pictures, the points he followed in them and for how
                              long, each stage's time against its budget, what was left out and why; of a made
                              recording also how far the points are from the truth (kilo.logs.sight)
    python -m kilo.logs export FILE.krec [--map MAPFILE] --out DIR   what he has seen, as files COLMAP, MeshLab, evo and ROS
                              open, outside the repository (kilo.logs.export)
    python -m kilo.logs rerun FILE.krec [--map MAPFILE] [--out FILE.rrd | --serve]   the run to scrub through in Rerun's
                              viewer (kilo.logs.rerun)
    python -m kilo.logs stages FILE.krec [--set loops.posture.side_deg=50 ...] [--json]   the recording's readings
                              through the control loop's stages as this source has them, or with other numbers of
                              the model, against what he recorded; and what they cost him (kilo.logs.stages)
    python -m kilo.logs board FILE.krec ... [--json]   the board's own code over what it was sent and what it read,
                              against what it reported: every disagreement with its time (kilo.logs.board)
    python -m kilo.logs index [DIR]   rebuild DIR/index.json (default the repository's data/): which build each
                              boot and data set is from, its moves and how they ended (kilo.logs.index)
    python -m kilo.logs scores [--json]   each gain, wait and number of the body: the model's value, the one the recordings
                              prefer, and what each leaves of a boot (kilo.logs.scores)
    python -m kilo.logs plan [--all] [--json]   what the model still lacks, as things to do with him, and which of them
                              a recording has answered (data/plan.toml; kilo.logs.plan)
    python -m kilo.logs refresh [DIR] [--write] [--check]   after every fetch: the index, the battery table and
                              bounds, the generated protocol files; each gait's own turn reported (--write sets
                              it); --check only says what is stale (kilo.logs.refresh)

FILE is a link JSONL log, a ``kilo monitor`` JSONL capture,
a ``.kilolog`` (optionally ``.gz``), one walk's records (``.kwalk``, as older tools kept them;
kilo.logs.walkrec), or a flight recording
(``.krec``, from ``kilo runs --fetch`` or ``kilo record fetch``;
kilo.logs.flight). ``walk`` analyses one walk: predicted against measured
attitude, tick by tick; ``trick`` one trick run against what the
watch expected (kilo.logs.trickrec); ``run`` either.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

from kilo.logs import analysis, reader


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog="python -m kilo.logs", description="Kilo log tools")
    sub = p.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("summary", help="duration, rates, attitude, battery, modes, events")
    s.add_argument("file")
    s.add_argument("--json", action="store_true")
    r = sub.add_parser("replay", help="what the mind's detectors make of the log: tilted, near, tap ...")
    r.add_argument("file")
    r.add_argument("--json", action="store_true")
    r.add_argument("--with-body-events", action="store_true", help="interleave the body's EVENTs")
    st = sub.add_parser("states", help="the state estimate over recordings, against the posture asked")
    st.add_argument("files", nargs="+", metavar="FILE.krec")
    st.add_argument("--changes", action="store_true", help="every change of state too")
    pl = sub.add_parser("plot", help="plot fields over time (CSV without matplotlib)")
    pl.add_argument("file")
    pl.add_argument("--fields", default="pitch,roll", help="comma-separated (default pitch,roll)")
    pl.add_argument("--out", help="output .png or .csv (default next to the log)")
    pl.add_argument("--csv", action="store_true", help="write CSV even if matplotlib is available")
    wk = sub.add_parser("walk", help="a walk in a recording: predicted vs measured, per tick and summed up")
    wk.add_argument("file")
    wk.add_argument("--csv", metavar="OUT", help="write the per-tick table as CSV")
    wk.add_argument("--plot", metavar="OUT", help="plot predicted vs measured, error, correction, held (PNG)")
    wk.add_argument("--json", action="store_true", help="the summary as JSON")
    wk.add_argument("--run", type=int, default=None, help="in a .krec with several runs: this one")
    for name, hlp in (("trick", "a trick run (.krec): measured vs predicted pitch per keyframe, tip-over, the end"),
                      ("run", "a run (.krec): the walk or trick analysis, whichever it is")):
        t = sub.add_parser(name, help=hlp)
        t.add_argument("file")
        t.add_argument("--run", type=int, default=None, help="this run (default: the first of its kind)")
        t.add_argument("--csv", metavar="OUT", help="write the per-tick table as CSV")
        t.add_argument("--plot", metavar="OUT", help="plot it (PNG; CSV without matplotlib)")
        t.add_argument("--json", action="store_true", help="the analysis as JSON")
    cd = sub.add_parser("card", help="the run card: what mattered in a boot on one screen, worst first: falls, stops, "
                                     "near misses, refusals, overloads, the data's health, surprises (kilo.logs.card)")
    cd.add_argument("files", nargs="+", metavar="FILE", help="whole boots (rec-card-bNN.krec)")
    cd.add_argument("--json", action="store_true")
    bt = sub.add_parser("boot", help="a whole boot (.krec): every move against the model in one table, every key, "
                                     "the link and the loop (kilo.logs.boot)")
    bt.add_argument("file")
    bt.add_argument("--card-log", metavar="LOG", help="the boot's card log (kilo-card-bNN.log): an older recording's clock")
    bt.add_argument("--json", action="store_true")
    tw = sub.add_parser("tricks", help="every trick in a .krec against the model's attitude: OFF BALANCE loudly")
    tw.add_argument("file")
    tw.add_argument("--json", action="store_true")
    wl = sub.add_parser("wall", help="a forward walk toward a wall (.krec): distance travelled, speed, per step "
                                     "cycle, slip, heading, with an error estimate")
    wl.add_argument("file")
    wl.add_argument("--run", type=int, default=None, help="this walk (default: every forward walk in the file)")
    wl.add_argument("--json", action="store_true", help="the analysis as JSON")
    wl.add_argument("--tape", type=float, nargs=2, metavar=("START", "END"), default=None,
                    help="the tape measure, wall to the front of the eyes, before and after (mm)")
    ba = sub.add_parser("battery", help="each play's dip in the pack (.krec files or folders): the battery each "
                                        "move needs to start, the spec's [battery.pack] table (kilo.logs.battery)")
    ba.add_argument("files", nargs="*", metavar="FILE|DIR", help=".krec recordings, or folders searched for them")
    ba.add_argument("--write", action="store_true", help="write the table into protocol/learned.toml")
    ba.add_argument("--new-pack", type=int, default=None, metavar="BOOT",
                    help="a new pack, in Kilo since boot BOOT: the table starts empty")
    ba.add_argument("--card-reset", type=int, default=None, metavar="BOOT",
                    help="the card's boot count started again (a new or emptied card) and the pack is the same: the "
                         "table is kept and counts the plays from boot BOOT of the new count on (pass only the new "
                         "card's recordings)")
    ba.add_argument("--learned", default=None, metavar="PATH", help="this learned.toml (default the repo's)")
    ba.add_argument("--json", action="store_true")
    le = sub.add_parser("learn", help="what the recordings (.krec files or folders) still teach the model: servo "
                                      "strength against voltage, the tipping margin, the pack's charge, the board's "
                                      "corrections per pose, the trot's rock (kilo.logs.learn)")
    le.add_argument("files", nargs="*", metavar="FILE|DIR", help=".krec recordings, or folders searched for them")
    le.add_argument("--only", default=None, metavar="LIST",
                    help="these tables: strength,margin,charge,corrections,poses,rock,walks")
    le.add_argument("--json", action="store_true")
    lm = sub.add_parser("limits", help="each move: what it asks of him, whether he may play it by what his recordings show "
                                       "(plays, probe, refused), and its plays on this body and before (kilo.logs.limits)")
    lm.add_argument("--json", action="store_true")
    sc = sub.add_parser("scores", help="each gain, wait and number of the body nobody measured: which value the recordings prefer "
                                       "(kilo.logs.scores)")
    sc.add_argument("--json", action="store_true")
    pn = sub.add_parser("plan", help="what the model still lacks, as things to do with him: how long each takes, what it tells, and "
                                      "whether a recording has answered it (data/plan.toml; kilo.logs.plan)")
    pn.add_argument("--all", action="store_true", help="those answered too")
    pn.add_argument("--json", action="store_true")
    mv = sub.add_parser("moves", help="every recorded play made again and put to the one check: the poses against the keys sent, "
                                      "what the check finds, where a stop would tip him, and how it ended (kilo.logs.moves)")
    mv.add_argument("files", nargs="*", metavar="FILE|DIR", help=".krec recordings or folders (default: data/)")
    mv.add_argument("--set", action="append", default=[], metavar="NAME=VALUE", help="another number of the model, by "
                                                                                    "its table (loops.change.margin_mm)")
    mv.add_argument("--plays", action="store_true", help="a line a play")
    mv.add_argument("--json", action="store_true")
    wk = sub.add_parser("walks", help="every walk against the model's travel: turning, the own turn, ground travel "
                                      "against a wall, the swing per step, and the fits (kilo.logs.walks)")
    wk.add_argument("files", nargs="*", metavar="FILE|DIR", help=".krec recordings or folders (default: data/)")
    wk.add_argument("--json", action="store_true")
    er = sub.add_parser("errors", help="how wrong the model was on each boot of a recordings folder: every residual, "
                                       "the surprises against the earlier boots, a score per area (kilo.logs.errors)")
    er.add_argument("dir", nargs="?", default=None, metavar="DIR", help="the folder (default the repository's data/)")
    er.add_argument("--boot", type=int, default=None, metavar="N", help="this boot: its surprises first, then everything")
    er.add_argument("--json", action="store_true")
    er.add_argument("--no-cache", action="store_true", help="read every boot again (the cache: kilo.logs.errors CACHE_DIR)")
    ix = sub.add_parser("index", help="rebuild the recordings folder's index.json from its files: which build each "
                                      "data set is from, its moves (kilo.logs.index); the notes are kept")
    ix.add_argument("dir", nargs="?", default=None, metavar="DIR", help="the folder (default the repository's data/)")
    pc = sub.add_parser("pictures", help="sight in a .krec: the frames, the stages' timing, what was not kept, the "
                                         "loop; --export: the pictures as PNG (kilo.logs.pictures)")
    pc.add_argument("file")
    pc.add_argument("--against", metavar="FILE", help="compare the loop with this recording's")
    pc.add_argument("--export", action="store_true", help="write the pictures instead of the report")
    pc.add_argument("--out", type=Path, default=None, metavar="DIR", help="--export: here (never in the repository)")
    pc.add_argument("--kind", choices=("reduced", "half", "raw"), default=None, help="--export: only these")
    pc.add_argument("--json", action="store_true")
    st = sub.add_parser("sight", help="what sight made of each boot: the points he followed and for how long, the stages' times, "
                                      "what was left out; a made recording against its truth (kilo.logs.sight)")
    st.add_argument("files", nargs="+", metavar="FILE|DIR")
    st.add_argument("--json", action="store_true")
    ex = sub.add_parser("export", help="what he has seen, as files COLMAP, MeshLab, evo and ROS open: the map, his path, the floor "
                                       "(kilo.logs.export); they describe the home he lives in: never into the repository")
    rn = sub.add_parser("rerun", help="a run to scrub through in Rerun's viewer: pictures, points, the camera, the map, the floor, "
                                      "what he chose (kilo.logs.rerun); never into the repository")
    for q in (ex, rn):
        q.add_argument("file", metavar="FILE.krec")
        q.add_argument("--map", metavar="MAPFILE", help="the map he began the boot with, as it was backed up before it")
    ex.add_argument("--out", type=Path, required=True, metavar="DIR", help="a new folder outside the repository (one inside it is refused)")
    to = rn.add_mutually_exclusive_group()
    to.add_argument("--out", type=Path, default=None, metavar="FILE.rrd", help="the file to write (default in ~/kilo-logs/rerun/; one inside the repository is refused)")
    to.add_argument("--serve", action="store_true", help="show it as a page for a browser, instead of a file")
    bd = sub.add_parser("board", help="the board's own code over what it was sent and read, against what it reported "
                                      "(kilo.logs.board)")
    bd.add_argument("files", nargs="+", metavar="FILE.krec")
    bd.add_argument("--json", action="store_true")
    sg = sub.add_parser("stages", help="the recording's readings through the control loop's stages again, against what "
                                       "he recorded (kilo.logs.stages)")
    sg.add_argument("file")
    sg.add_argument("--set", action="append", default=[], metavar="NAME=VALUE", help="another number of the model, by "
                                                                                    "its table (loops.posture.side_deg)")
    sg.add_argument("--map", metavar="FILE", help="the map he began the boot with, as it was backed up before it (kilo fetch, "
                                                  "kilo card --fetch): where he is is then worked out again from it")
    sg.add_argument("--json", action="store_true")
    co = sub.add_parser("corners", help="the corners of his own whole frames, by the stage points (kilo.logs.corners)")
    co.add_argument("file", nargs="+", metavar="FILE.krec")
    co.add_argument("--set", action="append", default=[], metavar="NAME=VALUE", help="another number of the model, by its table "
                                                                                    "(model.points.corner_min)")
    co.add_argument("--json", action="store_true")
    so = sub.add_parser("sources", help="what his sources say of each other, boot by boot: how late, how noisy and how far "
                                        "off each is, and where two disagree (kilo.logs.sources)")
    so.add_argument("files", nargs="*", help="recordings, or folders of boots (default: data/)")
    so.add_argument("--json", action="store_true")
    nk = sub.add_parser("neck", help="the axis his head pans about and the share its servos turn of what they are told, as each "
                                     "boot's pictures show them (kilo.logs.neck)")
    nk.add_argument("files", nargs="*", help="recordings, or folders of boots (default: data/)")
    nk.add_argument("--json", action="store_true")
    fl = sub.add_parser("floor", help="what the distance sensor reads of a floor it looks down at, as each boot's readings show it: "
                                      "the rule of the floor's echo (kilo.logs.floor)")
    fl.add_argument("files", nargs="*", help="recordings, or folders of boots (default: data/)")
    fl.add_argument("--json", action="store_true")
    rf = sub.add_parser("refresh", help="after every fetch, everything derived from data/: the index, the battery "
                                        "table and bounds, the generated protocol files, each gait's own turn "
                                        "(kilo.logs.refresh)")
    rf.add_argument("dir", nargs="?", default=None, metavar="DIR", help="the folder (default the repository's data/)")
    rf.add_argument("--write", action="store_true",
                    help="also write each single number the recordings put elsewhere ([model.travel]), with its source")
    rf.add_argument("--accept", action="append", metavar="NUMBER", help="take this estimate although it leaves more of a boot left out")
    rf.add_argument("--evidence", action="store_true", help="what every learned number rests on, and what it leaves of a boot left out")
    rf.add_argument("--set", action="append", metavar="NAME=VALUE", help="what the recordings would teach with another number of the learning's own "
                                                                             "(loops.pack.step_s=20); writes nothing")
    rf.add_argument("--check", action="store_true", help="write nothing; exit 1 if anything is stale")
    rf.add_argument("--no-cache", action="store_true", help="read the folder afresh (the cache: kilo.logs.refresh)")
    return p


def run_main(args: argparse.Namespace) -> int:
    """`trick` and `run` (and `walk` on a .krec)."""
    from kilo.logs import flight, trickrec

    try:
        s = flight.load(args.file)
    except (OSError, ValueError) as e:
        print(f"cannot read {args.file}: {e}", file=sys.stderr)
        return 1
    want = {"trick": "trick", "walk": "walk"}.get(args.cmd)
    runs = [r for r in s.runs if (args.run is None or r.id == args.run) and (want is None or r.kind == want)]
    if not runs:
        print(f"{args.file}: no {want or 'run'}{'' if args.run is None else f' {args.run}'} in it (runs: "
              f"{', '.join(r.label for r in s.runs) or 'none'})", file=sys.stderr)
        return 1
    run = _default_run(s, runs) if args.run is None else runs[0]
    if run.kind == "walk":
        from kilo.logs import walkrec

        w = flight.walk_of(s, run)
        return _walk_out(args, w)
    tr = trickrec.trick_run(s, run)
    a = trickrec.analyze(tr)
    a["watch"] = _watch_of_run(s, run)
    print(trickrec.to_json(a) if args.json else trickrec.format_analysis(a) + _watch_text(a["watch"]))
    rows = trickrec.rows(tr)
    if args.csv:
        print(f"wrote {trickrec.write_csv(rows, args.csv)} ({len(rows)} ticks)", file=sys.stderr)
    if args.plot:
        print(trickrec.plot(rows, args.plot, title=str(args.file))[1], file=sys.stderr)
    return 0


def _default_run(s, runs: list) -> object:
    """The run a one-run file was saved for (its meta's ``run``), else the first that begins in the file: a run file
    starts a little before its run, so it also holds the end of the run before (a walk's file may begin with the
    previous trick's end)."""
    want = s.meta.get("run")
    return (next((r for r in runs if r.id == want), None)
            or next((r for r in runs if r.begin_us is not None), runs[0]))


def _watch_of_run(s, run) -> dict | None:
    """The watch's judgement (kilo.logs.watch) of the trick play inside this run, both axes against the model."""
    from kilo.logs import watch

    lo, hi = run.begin_us, run.end_us
    for j, p in zip(watch.judge_all(s), watch.plays(s)):
        if lo is not None and lo - 1_000_000 <= p.t_us <= (hi if hi is not None else p.t_us):
            return j
    return None


def _watch_text(j: dict | None) -> str:
    from kilo.logs import watch

    if j is None:
        return "\n  watch   no trick play found in the run's log lines"
    return "\n  watch   " + watch.format_report([j]).split("\n", 1)[1].strip()


def tricks_main(args: argparse.Namespace) -> int:
    from kilo.logs import flight, watch

    try:
        s = flight.load(args.file)
    except (OSError, ValueError) as e:
        print(f"cannot read {args.file}: {e}", file=sys.stderr)
        return 1
    rs = watch.judge_all(s)
    print(watch.to_json(rs) if args.json else watch.format_report(rs, args.file))
    return 0


def _walk_out(args: argparse.Namespace, w) -> int:
    from kilo.logs import walkrec

    rows = walkrec.tick_table(w)
    s = walkrec.summarize(w, rows)
    print(json.dumps(s, indent=1) if args.json else walkrec.format_summary(s))
    if args.csv:
        print(f"wrote {walkrec.write_csv(rows, args.csv)} ({len(rows)} ticks)", file=sys.stderr)
    if args.plot:
        _, note = walkrec.plot(rows, args.plot, title=str(args.file))
        print(note, file=sys.stderr)
    return 0


def walk_main(args: argparse.Namespace) -> int:
    from kilo.logs import flight, walkrec

    if flight.is_krec(args.file) or getattr(args, "run", None) is not None:
        return run_main(args)
    try:
        w = walkrec.load(args.file)
    except (OSError, ValueError) as e:
        print(f"cannot read {args.file}: {e}", file=sys.stderr)
        return 1
    rows = walkrec.tick_table(w)
    s = walkrec.summarize(w, rows)
    print(json.dumps(s, indent=1) if args.json else walkrec.format_summary(s))
    if args.csv:
        print(f"wrote {walkrec.write_csv(rows, args.csv)} ({len(rows)} ticks)", file=sys.stderr)
    if args.plot:
        _, note = walkrec.plot(rows, args.plot, title=str(args.file))
        print(note, file=sys.stderr)
    return 0


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    if args.cmd == "walk":
        return walk_main(args)
    if args.cmd in ("trick", "run"):
        return run_main(args)
    if args.cmd == "wall":
        from kilo.logs import wall

        return wall.main(args)
    if args.cmd == "tricks":
        return tricks_main(args)
    if args.cmd == "battery":
        from kilo.logs import battery

        return battery.main(args)
    if args.cmd == "learn":
        from kilo.logs import learn

        return learn.main(args)
    if args.cmd == "plan":
        from kilo.logs import plan

        return plan.main(args)
    if args.cmd == "scores":
        from kilo.logs import scores

        return scores.main(args)
    if args.cmd == "limits":
        from kilo.logs import limits

        return limits.main(args)
    if args.cmd == "moves":
        from kilo.logs import moves

        return moves.main(args)
    if args.cmd == "walks":
        from kilo.logs import walks

        return walks.main(args)
    if args.cmd == "errors":
        from kilo.logs import errors

        return errors.main(args)
    if args.cmd == "index":
        from kilo.logs import index

        return index.main(args)
    if args.cmd == "sight":
        from kilo.logs import sight

        return sight.main(args)
    if args.cmd == "export":
        from kilo.logs import export

        return export.main(args)
    if args.cmd == "rerun":
        from kilo.logs import rerun

        return rerun.main(args)
    if args.cmd == "pictures":
        from kilo.logs import pictures

        return pictures.main(args)
    if args.cmd == "board":
        from kilo.logs import board

        return board.main(args)
    if args.cmd == "stages":
        from kilo.logs import stages

        return stages.main(args)
    if args.cmd == "corners":
        from kilo.logs import corners

        return corners.main(args)
    if args.cmd == "sources":
        from kilo.logs import sources

        return sources.main(args)
    if args.cmd == "neck":
        from kilo.logs import neck

        return neck.main(args)
    if args.cmd == "floor":
        from kilo.logs import floor

        return floor.main(args)
    if args.cmd == "refresh":
        from kilo.logs import refresh

        return refresh.main(args)
    if args.cmd == "card":
        from kilo.logs import card

        return card.main(args)
    if args.cmd == "states":
        from kilo.logs import states

        return states.main(args)
    if args.cmd == "boot":
        from kilo.logs import boot

        return boot.main(args)
    try:
        data = reader.load(args.file)
    except (OSError, ValueError) as e:
        print(f"cannot read {args.file}: {e}", file=sys.stderr)
        return 1
    if args.cmd == "summary":
        s = analysis.summary(data)
        tricks = None
        from kilo.logs import flight

        if flight.is_krec(args.file):  # a flight recording: every trick against the model, loudly
            from kilo.logs import watch

            tricks = watch.judge_all(flight.load(args.file))
            s["tricks"] = tricks
        print(json.dumps(s, indent=1, default=str) if args.json else analysis.format_summary(s) +
              ("" if tricks is None else "\n" + watch.format_report(tricks, "tricks")))
        return 0
    if args.cmd == "replay":
        evs = analysis.replay(data)
        rows = [(e.t, "percept", e.name, e.data) for e in evs]
        if args.with_body_events:
            rows += [(e.t, "body", e.name, {"arg": e.arg}) for e in data.events]
            rows.sort(key=lambda r: r[0])
        if args.json:
            for t, src, name, d in rows:
                print(json.dumps({"t": round(t, 3), "src": src, "name": name, **d}))
        else:
            print(f"{data.path}: {len(data.samples)} samples, {len(evs)} percept events")
            for t, src, name, d in rows:
                extra = " ".join(f"{k}={v}" for k, v in d.items() if v is not None)
                print(f"{t:9.3f}  {src:7s} {name:12s} {extra}")
        return 0
    try:
        path, note = analysis.plot(data, args.fields.split(","), args.out, force_csv=args.csv)
    except ValueError as e:
        print(f"plot: {e}", file=sys.stderr)
        return 2
    print(note)
    return 0


if __name__ == "__main__":
    sys.exit(main())
