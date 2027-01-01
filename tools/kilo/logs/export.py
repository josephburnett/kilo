"""What Kilo has seen, as files the usual programs of this field open. All lengths in them are metres.

    python -m kilo.logs export FILE.krec [--map MAPFILE] --out DIR

FILE is a whole boot (its private bytes come from the store: kilo.private). MAPFILE is the map he began the boot with, as a fetch backed
it up before it; a boot that began with one cannot be gone over without it, and then only his path is written. DIR is
new or empty, and never in the repository: everything here describes the home he lives in.

    colmap/     cameras.txt, images.txt, points3D.txt: a sparse model of COLMAP's, one image a keyframe, one point a placed
                landmark; colmap/images/ the working pictures of those keyframes that have one in the recording
    landmarks.ply  the placed landmarks: x y z, how unsure its distance is (distance_sd, m), floor (1: it lies on the floor)
    path.tum    where he said he was, a line a WHERE: timestamp tx ty tz qx qy qz qw, on the floor (tz 0, turned about up)
    truth.tum   a made recording's: where the run had him at those same pictures
    grid.pgm, grid.yaml  the grid of the floor at the end, as ROS's map_server loads it

The map is what the estimator holds at the end, run again over the recording by the mind's own code (kernel/host/core/atlas.h);
the path and the grid are the recording's own records. Nothing is worked out here but conventions: units, the order of a
quaternion, which way a pose is said, which way up an image is.
"""

from __future__ import annotations

import argparse
import ctypes as C
import sys
from pathlib import Path
from typing import Any

import numpy as np

from kilo import camera, core, private
from kilo.core import recording
from kilo.logs import events, flight, pictures, sight
from kilo.protocol import kilo_protocol as P

M = 1e-3  # metres in a mm


class Atlas:
    """The map he made and how the camera stood at each picture: atlas.h's numbers (mm), and its lists as numpy rows."""

    def __init__(self, rec: recording.Recording, map_file: bytes = b"") -> None:
        so, says = core.lib(), core.struct("kl_atlas_says")()
        h = so.kl_atlas_of(rec._h, map_file, len(map_file))
        if not h:
            raise ValueError("the map given is none he would load")
        try:
            so.kl_atlas_say(h, C.byref(says))
            self.says: dict[str, Any] = core.as_dict(says)
            self.views, self.keys, self.marks, self.sights = (
                recording._view(call(h), self.says[n], name) for call, n, name in (
                    (so.kl_atlas_views, "views", "kl_view"), (so.kl_atlas_keys, "keys", "kl_key"),
                    (so.kl_atlas_marks, "marks", "kl_mark"), (so.kl_atlas_sights, "sights", "kl_sight")))
        finally:
            so.kl_atlas_close(h)


def atlas(s: flight.Stream, map_file: bytes = b"") -> Atlas:
    """ValueError: what it is made of is not here."""
    if gone := private.apart(s.rec).keys() & {"TRACKS", "WHERE"}:
        raise ValueError(f"{', '.join(sorted(gone))} kept outside the repository, and not in {private.STORE_DIR}")
    if not s.rec.rows(P.WalkRecord.TRACKS):
        raise ValueError("no TRACKS in the recording: sight followed nothing")
    a = Atlas(s.rec, map_file)
    if a.says["loaded"] and not map_file:
        raise ValueError("he began this boot with the card's map: give it (--map FILE)")
    return a


def path(s: flight.Stream) -> np.ndarray:
    """Every WHERE as a kl_stood (kernel/host/core/tracks.h)."""
    so = core.lib()
    out = np.zeros(so.kl_path_of(s.rec._h, None, 0), recording._dtype("kl_stood"))
    so.kl_path_of(s.rec._h, out.ctypes.data, len(out))
    return out


# ---- conventions ----------------------------------------------------------------------------------

def quaternion(R: np.ndarray) -> np.ndarray:
    """w, x, y, z (Hamilton's, w not negative) of a rotation matrix that turns columns."""
    R = np.asarray(R, float).reshape(3, 3)
    d = np.array([R.trace(), R[0, 0], R[1, 1], R[2, 2]])
    k = int(np.argmax(d))  # (the largest of the four is the one to divide by)
    if k == 0:
        q = np.array([1 + d[0], R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    else:
        i, j, m = k - 1, k % 3, (k + 1) % 3
        q = np.zeros(4)
        q[0], q[1 + i], q[1 + j], q[1 + m] = R[m, j] - R[j, m], 1 + R[i, i] - R[j, j] - R[m, m], R[j, i] + R[i, j], R[m, i] + R[i, m]
    q /= np.linalg.norm(q)
    return -q if q[0] < 0 else q


def world_to_camera(stands: np.void) -> tuple[np.ndarray, np.ndarray]:
    """COLMAP's pose of a camera (kl_stands: its axes and place in the world, mm): the quaternion w x y z and the
    translation (m) that take a point of the world into the camera's axes, which are ours: x right, y down, z ahead."""
    R = stands["R"].reshape(3, 3).T
    return quaternion(R), -R @ stands["at"] * M


def _n(*v: Any) -> str:
    return " ".join(str(int(x)) if isinstance(x, (int, np.integer)) else f"{x:.9g}" for x in v)


# ---- the files ------------------------------------------------------------------------------------

def image_name(key: np.void) -> str:
    return f"key-{key['id']:05d}" + (f"-frame-{key['frame']:07d}" if key["frame"] else "") + ".png"


def write_colmap(a: Atlas, out: Path) -> None:
    """The model as text. The lens is COLMAP's RADIAL (f, cx, cy, k1, k2), which is ours exactly: one focal length for both ways, the
    distortion 1 + k1 r^2 + k2 r^4 of the ray, and a pixel's middle at a half."""
    out.mkdir(parents=True)
    s = a.says
    (out / "cameras.txt").write_text("# Camera list with one line of data per camera:\n#   CAMERA_ID, MODEL, WIDTH, HEIGHT, PARAMS[]\n"
                                     f"1 RADIAL {s['width']} {s['height']} {_n(s['focal'], *s['centre'], *s['bend'])}\n")
    images = ["# Image list with two lines of data per image:", "#   IMAGE_ID, QW, QX, QY, QZ, TX, TY, TZ, CAMERA_ID, NAME",
              "#   POINTS2D[] as (X, Y, POINT3D_ID)"]
    tracks: list[list[int]] = [[] for _ in a.marks]
    for k in a.keys:
        seen = a.sights[k["from"]:k["from"] + k["n"]]
        for i, o in enumerate(seen):
            if o["mark"] >= 0:
                tracks[o["mark"]] += [int(k["id"]), i]
        q, t = world_to_camera(k["camera"])
        images += [f"{k['id']} {_n(*q, *t)} 1 {image_name(k)}",
                   " ".join(f"{o['x']:.4f} {o['y']:.4f} {a.marks[o['mark']]['id'] if o['mark'] >= 0 else -1}" for o in seen)]
    (out / "images.txt").write_text("\n".join(images) + "\n")
    points = ["# 3D point list with one line of data per point:", "#   POINT3D_ID, X, Y, Z, R, G, B, ERROR, TRACK[] as (IMAGE_ID, POINT2D_IDX)"]
    points += [f"{m['id']} {_n(*m['at'] * M)} {_n(*colour(m['floor']))} {m['off_px']:.4f} {_n(*t)}" for m, t in zip(a.marks, tracks)]
    (out / "points3D.txt").write_text("\n".join(points) + "\n")


def colour(floor: int) -> tuple[int, int, int]:
    return (90, 160, 90) if floor else (230, 150, 50)


def write_images(s: flight.Stream, a: Atlas, out: Path) -> int:
    """The working pictures (HALF) the recording has of the keyframes; how many."""
    want = {int(k["frame"]): image_name(k) for k in a.keys if k["frame"]}
    done = 0
    for seq, px in working(s):
        if seq in want:
            camera.write_png(out / want[seq], px)
            done += 1
    return done


def working(s: flight.Stream) -> Any:
    """(frame, the picture) of every whole working picture whose bytes are here."""
    store, boots = private.Store(), [b.boot for b in s.blocks]
    for p in events.pictures(s, P.WalkRecord.HALF):
        if p.whole:
            try:
                yield p.seq, pictures.image(p, p.data(lambda sha: pictures.next_of(store, boots, sha)))
            except private.Missing:
                continue


def write_ply(a: Atlas, to: Path) -> None:
    props = ("float x", "float y", "float z", "uchar red", "uchar green", "uchar blue", "float distance_sd", "uchar floor")
    head = ["ply", "format ascii 1.0", "comment Kilo's placed landmarks; metres, z up from the floor",
            "comment distance_sd: one deviation of its distance from where it was first seen", f"element vertex {len(a.marks)}",
            *(f"property {p}" for p in props), "end_header"]
    to.write_text("\n".join(head + [_n(*m["at"] * M, *colour(m["floor"]), m["sd_mm"] * M, m["floor"]) for m in a.marks]) + "\n")


def write_tum(rows: np.ndarray, to: Path, of: str = "") -> int:
    """Where he stood on the floor, a line a picture; of "true_": where the run had him. How many lines."""
    rows = rows[~np.isnan(rows[f"{of}x"])]
    lines = []
    for r in rows:
        half = np.radians(r[f"{of}heading"]) / 2  # (a turn about up alone)
        sign = -1.0 if np.cos(half) < 0 else 1.0
        lines.append(f"{r['t_us'] / 1e6:.6f} {r[f'{of}x'] * M:.6f} {r[f'{of}y'] * M:.6f} 0 0 0 {sign * np.sin(half):.9f} {sign * np.cos(half):.9f}\n")
    if lines:
        to.write_text("".join(lines))
    return len(lines)


# map_server's three values: occupied is over OCCUPIED of (255 - value) / 255, free under FREE of it, unknown between
PGM = {P.Floor.UNKNOWN: 205, P.Floor.FREE: 254, P.Floor.BLOCKED: 0, P.Floor.DROP: 0}
OCCUPIED, FREE = 0.65, 0.196


def write_grid(g: sight.Grid, mm: float, to: Path) -> None:
    """to.pgm and to.yaml. An image's top row is the furthest in y, and the origin is the lower left corner of its lower left pixel. Where the
    floor ends (DROP) is occupied: the form has no word for it, and nobody may go there."""
    px = np.full((g.side, g.side), PGM[P.Floor.UNKNOWN], np.uint8)
    for (i, j), v in g.cells.items():
        px[g.side - 1 - j, i] = PGM[P.Floor(v & 3)]
    to.with_suffix(".pgm").write_bytes(f"P5\n{g.side} {g.side}\n255\n".encode() + px.tobytes())
    to.with_suffix(".yaml").write_text(f"image: {to.name}.pgm\nmode: trinary\nresolution: {g.cell * mm * M:.6f}\norigin: [{g.x0 * mm * M:.6f}, {g.y0 * mm * M:.6f}, 0.0]\n"
                                       f"negate: 0\noccupied_thresh: {OCCUPIED}\nfree_thresh: {FREE}\n")


def export(s: flight.Stream, out: Path, map_file: bytes = b"") -> list[str]:
    """Every file there is something for, into out; what was written and what was not, a line each. ValueError: out is in the
    repository or has something in it, or there is nothing to write."""
    camera.check_outside_repo(out)
    if out.exists() and any(out.iterdir()):
        raise ValueError(f"{out} has something in it already: name a new folder")
    try:
        a, why = atlas(s, map_file), ""
    except ValueError as e:
        a, why = None, str(e)
    stood = path(s)
    if a is None and not len(stood):
        raise ValueError(f"nothing to export: {why}")
    out.mkdir(parents=True, exist_ok=True)
    said = []
    if a is None:
        said.append(f"NOT WRITTEN colmap, landmarks.ply, grid: {why}")
    else:
        x = a.says
        if x["same"] != x["said"]:
            said.append(f"note: of {x['said']} WHERE he recorded, going over it again made {x['same']} the same: the map here is today's code and numbers', not quite his")
        if x["adrift"]:
            said.append("note: he never found himself in the map he began with: what is here is the piece he made since the start")
        write_colmap(a, out / "colmap")
        n = write_images(s, a, out / "colmap" / "images")
        said.append(f"colmap/ {x['keys']} keyframes, {x['marks']} landmarks; {n} of the keyframes with their picture")
        write_ply(a, out / "landmarks.ply")
        said.append(f"landmarks.ply {x['marks']} landmarks, {int(a.marks['floor'].sum())} on the floor")
        grids = list(sight.grids(s))
        if grids and len(a.views):
            write_grid(grids[-1], float(a.views[-1]["mm"]), out / "grid")
            said.append(f"grid.pgm, grid.yaml {len([v for v in grids[-1].cells.values() if v & 3])} cells known")
        else:
            said.append("NOT WRITTEN grid: none in the recording")
    if n := write_tum(stood, out / "path.tum"):
        finds = len(s.records("FOUND"))
        said.append(f"path.tum {n} places, {int(stood['lost'].sum())} said while lost" + (f"; it jumps where he found himself again, {finds} times" if finds else ""))
    if n := write_tum(stood, out / "truth.tum", "true_"):
        said.append(f"truth.tum {n} places: where the made run had him")
    return said


def read_map(name: str | None) -> bytes:
    return Path(name).read_bytes() if name else b""


def main(args: argparse.Namespace) -> int:
    try:
        camera.check_outside_repo(args.out)
        said = export(private.load_room(args.file), args.out, read_map(args.map))
    except (OSError, ValueError) as e:
        print(f"export: {e}", file=sys.stderr)
        return 1
    print("\n".join([str(args.out), *("  " + line for line in said)]))
    return 0
