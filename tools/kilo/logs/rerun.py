"""A run to scrub through in Rerun's viewer (rerun.io): what his camera had, what he followed, where he held himself to be, the map as it grew,
the distance sensor, and what the exploring mode chose, all on the recording's clock.

    python -m kilo.logs rerun FILE.krec [--map MAPFILE] [--out FILE.rrd]     a file `rerun FILE.rrd` opens (default ~/kilo-logs/rerun/)
    python -m kilo.logs rerun FILE.krec [--map MAPFILE] --serve              the viewer as a page of this machine, until Ctrl-C

The page is for this machine alone: it shows the home he lives in and asks no password. So the viewer is started
listening on 127.0.0.1 only, and what its two ports listen on is then read back from the system: if either is open to
another address it is stopped at once and nothing is served. From another machine, bring the two ports over ssh and
open the address it prints there. A file never goes into the repository.

Rerun is not one of kilo's requirements: `pip install rerun-sdk` puts it here. It draws a camera without a bend in its lens, so
with a distortion in [model.camera] the landmarks lie a little beside the followed points at the picture's edge.
"""

from __future__ import annotations

import argparse
import ipaddress
import subprocess
import sys
import time
from pathlib import Path
from typing import Any

import numpy as np

from kilo import camera, private
from kilo.logs import export, flight, sight
from kilo.logs.export import M
from kilo.protocol import kilo_protocol as P

DEFAULT_DIR = Path.home() / "kilo-logs" / "rerun"
WEB, DATA = 9090, 9876  # the ports of the page and of what it shows
LOCAL = "127.0.0.1"     # the only address the viewer may listen on
UP_S = 20.0             # the viewer has both ports open within this, or it is stopped
GRID_S = 1.0            # the grid is drawn anew no more often
COLOURS = {P.Floor.FREE: (120, 170, 220), P.Floor.BLOCKED: (200, 60, 50), P.Floor.DROP: (160, 60, 200)}
WALKABLE = (90, 160, 90)


def show(rr: Any, s: flight.Stream, a: export.Atlas) -> None:
    """The run into Rerun's recording (rr: its module)."""
    came = {int(v["frame"]): int(v["t_us"]) for v in a.views}

    def at(t_us: int, frame: int | None = None) -> None:
        rr.set_time("mind", duration=t_us / 1e6)
        if frame is not None:
            rr.set_time("picture", sequence=frame)
        else:
            rr.disable_timeline("picture")

    x = a.says
    rr.log("world", rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)
    rr.log("world/camera/picture", rr.Pinhole(image_from_camera=[[x["focal"], 0, x["centre"][0]], [0, x["focal"], x["centre"][1]], [0, 0, 1]],
                                              resolution=[x["width"], x["height"]], camera_xyz=rr.ViewCoordinates.RDF, image_plane_distance=0.1), static=True)
    stood = export.path(s)
    rr.log("world/path", rr.LineStrips3D([np.stack([stood["x"], stood["y"], np.zeros(len(stood))], 1) * M], colors=[(150, 150, 150)]), static=True)

    lost = None
    for v in a.views:
        at(int(v["t_us"]), int(v["frame"]))
        rr.log("lost", rr.Scalars(float(v["lost"])))
        if v["lost"] != lost:
            lost = v["lost"]
            rr.log("log", rr.TextLog("lost" if lost else "knows where he is", level="WARN" if lost else "INFO"))
        if not v["level"]:
            continue
        rr.log("world/camera", rr.Transform3D(translation=v["camera"]["at"] * M, mat3x3=v["camera"]["R"].reshape(3, 3)))
        if v["fresh"]:
            if v["echo"]:
                along = v["sensor"]["R"].reshape(3, 3)[:, 0] * v["range_mm"]
                rr.log("world/beam", rr.Arrows3D(origins=[v["sensor"]["at"] * M], vectors=[along * M], colors=[(240, 200, 40)]))
                rr.log("distance_m", rr.Scalars(float(v["range_mm"]) * M))
            else:
                rr.log("world/beam", rr.Clear(recursive=False))
    for seq, px in export.working(s):
        if seq in came:
            at(came[seq], seq)
            rr.log("world/camera/picture", rr.Image(px).compress(jpeg_quality=85))
    for r in P.RecTracks.rows(s.rec.rows(P.WalkRecord.TRACKS)):
        if r.seq in came:
            at(came[r.seq], r.seq)
            moved = [bool(r.moved[k // 8] >> k % 8 & 1) for k in range(r.n)]
            rr.log("world/camera/picture/points", rr.Points2D([(r.x[k] / 16, r.y[k] / 16) for k in range(r.n)], class_ids=[r.id[k] for k in range(r.n)],
                                                              radii=[2.5 if m else 1.5 for m in moved]))
    for t, marks in landmarks(s):
        at(t)
        rr.log("world/landmarks", rr.Points3D([m[:3] for m in marks], colors=[export.colour(m[3]) for m in marks], radii=0.006))
    mm, k, drawn = 1.0, 0, -1e18
    grids = list(sight.grids(s))
    for i, g in enumerate(grids):
        while k < len(a.views) and a.views[k]["t_us"] <= g.t_us:
            mm, k = float(a.views[k]["mm"]), k + 1
        if g.t_us - drawn < GRID_S * 1e6 and i + 1 < len(grids):
            continue
        drawn = g.t_us
        at(g.t_us)
        known = [(c, v) for c, v in g.cells.items() if v & 3]
        rr.log("world/grid", rr.Points3D([((g.x0 + (i + 0.5) * g.cell) * mm * M, (g.y0 + (j + 0.5) * g.cell) * mm * M, 0) for (i, j), _ in known],
                                         colors=[WALKABLE if v & 3 == P.Floor.FREE and v & 4 else COLOURS[P.Floor(v & 3)] for _, v in known], radii=g.cell * mm * M / 2))
    for c in s.records("ACT_CHOICE"):
        at(c["t_us"])
        act = P.Act(c["act"])
        rr.log("log", rr.TextLog(f"best next: {sight.act_text(c)}: {c['gain']:.1f} cells' worth in {c['cost']:.1f} s"))
        if act in (P.Act.WALK, P.Act.PASS):
            rr.log("world/goal", rr.Points3D([(c["x"] * M, c["y"] * M, 0)], colors=[(255, 255, 255)], radii=0.015, labels=[act.name.lower()]))
        else:
            rr.log("world/goal", rr.Clear(recursive=False))
    for c in s.records("ACT"):
        at(c["t_us"])
        rr.log("log", rr.TextLog(f"exploring: {P.Act(c['act']).name.lower()} {P.ActEvent(c['event']).name.lower().replace('_', ' ')}"
                                 + (f" ({P.KeyReason(c['reason']).name})" if c["event"] == P.ActEvent.REFUSED else "")))


def landmarks(s: flight.Stream) -> Any:
    """(when, every placed landmark then: x, y, z in m, whether on the floor), at each moment they changed, by the records."""
    F = P.MapItemFlags
    rs = [(r["t_us"], n, r) for n in ("LANDMARK", "KEYFRAME", "MAP_FILE") for r in s.records(n)]
    now: dict[int, tuple[float, float, float, bool, int]] = {}
    rs.sort(key=lambda r: r[0])
    for i, (t, n, r) in enumerate(rs):
        if n == "LANDMARK" and not r["flags"] & F.FORGOTTEN:
            now[r["id"]] = (r["x"] * M, r["y"] * M, r["z"] * M, bool(r["flags"] & F.FLOOR), r["key"])
        elif n == "LANDMARK":
            now.pop(r["id"], None)
        elif n == "KEYFRAME" and r["flags"] & F.FORGOTTEN:  # (its landmarks go with it, and are not told one by one)
            now = {k: v for k, v in now.items() if v[4] != r["id"]}
        elif n == "MAP_FILE" and r["event"] == P.MapFileEvent.CLEARED:
            now = {}
        if i + 1 == len(rs) or rs[i + 1][0] != t:
            yield t, list(now.values())


def listeners(port: int, tables: tuple[str, ...] = ("/proc/net/tcp", "/proc/net/tcp6")) -> list[str]:
    """The addresses something on this machine listens on at a port, as the kernel's own tables have them."""
    found = []
    for table in tables:
        try:
            rows = Path(table).read_text().splitlines()[1:]
        except OSError:
            continue
        for row in rows:
            cells = row.split()
            if len(cells) < 4 or cells[3] != "0A":  # (0A: listening)
                continue
            raw, _, at = cells[1].rpartition(":")
            if int(at, 16) != port:
                continue
            # (the table has each 32-bit word of an address in the machine's own byte order)
            words = [bytes.fromhex(raw[i:i + 8])[::-1] if sys.byteorder == "little" else bytes.fromhex(raw[i:i + 8]) for i in range(0, len(raw), 8)]
            found.append(str(ipaddress.ip_address(b"".join(words))))
    return found


def beyond_this_machine(port: int) -> list[str]:
    """The addresses a port listens on that another machine could reach (none: it is for this machine alone)."""
    out = []
    for a in listeners(port):
        ip = ipaddress.ip_address(a)
        mapped = getattr(ip, "ipv4_mapped", None)
        if not (ip.is_loopback or (mapped is not None and mapped.is_loopback)):
            out.append(a)
    return out


def serve(out: Path) -> int:
    """Rerun's own viewer serves the file as a page, on this machine's own address only; until Ctrl-C."""
    viewer = subprocess.Popen([sys.executable, "-m", "rerun", str(out), "--serve-web", "--bind", LOCAL, "--port", str(DATA), "--web-viewer-port", str(WEB)])
    try:
        end = time.monotonic() + UP_S
        while not (listeners(WEB) and listeners(DATA)):
            if viewer.poll() is not None:
                print(f"rerun: the viewer ended by itself ({viewer.returncode}): nothing is served", file=sys.stderr)
                return 1
            if time.monotonic() > end:
                print(f"rerun: the viewer did not open ports {WEB} and {DATA} in {UP_S:.0f} s: stopped", file=sys.stderr)
                return 1
            time.sleep(0.2)
        open_to = {p: beyond_this_machine(p) for p in (WEB, DATA)}
        if any(open_to.values()):
            said = ", ".join(f"port {p} on {' and '.join(a)}" for p, a in open_to.items() if a)
            print(f"rerun: the viewer listens beyond this machine ({said}): stopped, nothing is served. "
                  f"Write a file instead (--out) and open it where it is.", file=sys.stderr)
            return 1
        print(f"open  http://localhost:{WEB}/?analytics=off&url=rerun%2Bhttp://localhost:{DATA}/proxy\n"
              f"from another machine, first there:  ssh -L {WEB}:localhost:{WEB} -L {DATA}:localhost:{DATA} THIS_MACHINE\nCtrl-C ends it", flush=True)
        viewer.wait()
        return 0
    finally:
        if viewer.poll() is None:
            viewer.terminate()
            try:
                viewer.wait(5)
            except subprocess.TimeoutExpired:
                viewer.kill()


def main(args: argparse.Namespace) -> int:
    try:
        import rerun as rr
    except ImportError:
        print(f"rerun: Rerun is not installed: {sys.executable} -m pip install rerun-sdk", file=sys.stderr)
        return 1
    try:
        s = private.load_room(args.file)
        a = export.atlas(s, export.read_map(args.map))
        rr.init("kilo", recording_id=Path(args.file).stem)
        out = camera.check_outside_repo(args.out or DEFAULT_DIR / f"{Path(args.file).stem}.rrd")
        out.parent.mkdir(parents=True, exist_ok=True)
        rr.save(out)
        show(rr, s, a)
        rr.disconnect()
        if args.serve:
            return serve(out)
        print(f"{out}: open it with  rerun {out}")
    except KeyboardInterrupt:
        return 0
    except (OSError, ValueError, RuntimeError) as e:
        print(f"rerun: {e}", file=sys.stderr)
        return 1
    return 0
