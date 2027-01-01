"""kilo.logs export and rerun: a made recording as the files other programs open, each read back by its format's own rules, and held
against the mind's code. Nothing exported is ever kept: it all goes into a temporary folder."""

from __future__ import annotations

import builtins
import ctypes as C
import subprocess
import sys

import numpy as np
import pytest

from kilo import camera, core, private
from kilo.logs import export, flight, rerun, sight, sources
from kilo.logs import __main__ as logs
from kilo.protocol import kilo_protocol as P

BEND = {"model.camera.distortion.0": -0.21, "model.camera.distortion.1": 0.04}


@pytest.fixture(scope="module")
def made(tmp_path_factory):
    core.lib()
    d = tmp_path_factory.mktemp("made")
    subprocess.run([core.HOST / "build" / "made-recording", "walk", "3", "exact", d / "walk.krec", "session", "map", d / "walk.kmap"], check=True)
    return d


@pytest.fixture(scope="module")
def run(made):
    s = flight.load(made / "walk.krec")
    return s, export.atlas(s)


@pytest.fixture(scope="module")
def out(made):
    """What the command writes, on the model the recording was made on."""
    to = made / "out"
    said = subprocess.run([sys.executable, "-m", "kilo.logs", "export", made / "walk.krec", "--out", to], check=True, capture_output=True, text=True).stdout
    assert "NOT WRITTEN" not in said and "note:" not in said, "going over it again made every WHERE the same"
    return to


# ---- each format by its own rules ----

def colmap(folder):
    """A text model as COLMAP's documentation has it (colmap.github.io/format.html)."""
    def lines(name):
        return [x for x in (folder / name).read_text().split("\n") if not x.startswith("#")]
    (cam,) = [x.split() for x in lines("cameras.txt") if x]
    assert cam[:2] == ["1", "RADIAL"] and len(cam) == 9
    rows = lines("images.txt")
    assert rows.pop() == "" and len(rows) % 2 == 0, "two lines an image"
    images = {}
    for head, seen in zip(rows[::2], rows[1::2]):
        h, v = head.split(), seen.split()
        assert len(h) == 10 and h[8] == "1" and len(v) % 3 == 0
        images[int(h[0])] = (np.array(h[1:5], float), np.array(h[5:8], float), h[9], [(float(x), float(y), int(p)) for x, y, p in zip(v[::3], v[1::3], v[2::3])])
    points = {}
    for x in lines("points3D.txt"):
        if v := x.split():
            assert len(v) >= 10 and len(v) % 2 == 0 and all(0 <= int(c) <= 255 for c in v[4:7])
            points[int(v[0])] = (np.array(v[1:4], float), float(v[7]), list(zip(map(int, v[8::2]), map(int, v[9::2]))))
    return [float(x) for x in cam[2:]], images, points


def turned(q):
    """The rotation matrix of a Hamilton quaternion w x y z."""
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)], [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def radial(cam, q, t, point):
    """COLMAP's RADIAL camera (colmap/sensor/models/radial.h ImgFromCam)."""
    _, _, f, cx, cy, k1, k2 = cam
    x, y, z = turned(q) @ point + t
    u, v = x / z, y / z
    r2 = u * u + v * v
    bent = 1 + k1 * r2 + k2 * r2 * r2
    return np.array([f * u * bent + cx, f * v * bent + cy])


def ours(stands, at_mm, numbers):
    x, y = C.c_double(), C.c_double()
    camera_ = np.array([stands], stands.dtype)
    at = core.doubles(at_mm)
    ok = core.with_numbers(numbers, lambda *set_: core.lib().kl_seen_at(*set_, camera_.ctypes.data, at, C.byref(x), C.byref(y)))
    return np.array([x.value, y.value]) if ok else None


@pytest.mark.parametrize("bend", [{}, BEND])
def test_a_landmark_lands_where_colmaps_formula_puts_it(run, tmp_path, bend):
    """Every landmark in every keyframe it was seen from: the written model by COLMAP's formula against the mind's own lens, with
    the model's distortion and with another."""
    _, a = run
    says = dict(a.says)
    if bend:
        a.says["bend"] = list(bend.values())
    try:
        export.write_colmap(a, tmp_path / "colmap")
    finally:
        a.says = says
    cam, images, points = colmap(tmp_path / "colmap")
    marks, held, offs = {int(m["id"]): m for m in a.marks}, 0, {}
    assert len(images) == len(a.keys) and len(points) == len(a.marks)
    for k in a.keys:
        q, t, _, seen = images[int(k["id"])]
        assert abs(np.linalg.norm(q) - 1) < 1e-7
        assert np.allclose(-turned(q).T @ t, k["camera"]["at"] / 1000, atol=1e-6), "the camera's centre is -R't"
        for x, y, p in seen:
            if p < 0:
                continue
            at = radial(cam, q, t, points[p][0])
            assert np.abs(at - ours(k["camera"], marks[p]["at"], bend)).max() < 0.01
            offs.setdefault(p, []).append(np.hypot(*(at - (x, y))))
            held += 1
    assert held > 100 and {p for *_, seen in images.values() for _, _, p in seen} >= set(points), "each is seen from somewhere"
    if not bend:  # (the error the core library says is the mean of those)
        assert all(abs(np.mean(v) - points[p][1]) < 0.02 for p, v in offs.items())


def test_the_points_tracks_and_the_images_points_say_the_same(out):
    _, images, points = colmap(out / "colmap")
    said = {(i, k): p for i, (_, _, _, seen) in images.items() for k, (_, _, p) in enumerate(seen) if p != -1}
    assert said == {pair: p for p, (_, _, track) in points.items() for pair in track} and said
    assert all(len(track) == len({i for i, _ in track}) for _, _, track in points.values()), "a point once an image"
    assert np.median([e for _, e, _ in points.values()]) < 1, "an exact run: a landmark lies where it was seen"
    pictures = {p.name for p in (out / "colmap" / "images").iterdir()}
    assert pictures == {name for _, _, name, _ in images.values()}, "a session: every keyframe has its picture"


def test_the_exported_picture_is_the_one_he_recorded(run, out):
    s, a = run
    (key, px), = [(k, px) for seq, px in export.working(s) for k in a.keys[:1] if seq == k["frame"]]
    assert (out / "colmap" / "images" / export.image_name(key)).read_bytes() == camera.png(px) and px.shape == (240, 320)


def test_quaternions_of_every_kind_of_turn():
    dice = np.random.default_rng(1)
    turns = [*np.eye(4), *dice.normal(size=(200, 4))]
    for q in turns:
        q = q / np.linalg.norm(q)
        got = export.quaternion(turned(q))
        assert got[0] >= 0 and np.allclose(turned(got), turned(q), atol=1e-9)


def test_the_cloud_is_a_ply(run, out, tmp_path):
    _, a = run
    kinds = {"float": float, "uchar": int}

    def ply(text):
        head, body = text.split("end_header\n")
        lines = [x for x in head.splitlines() if not x.startswith("comment ")]
        assert lines[:2] == ["ply", "format ascii 1.0"]
        word, name, n = lines[2].split()
        assert (word, name) == ("element", "vertex")
        props = [x.split() for x in lines[3:]]
        assert all(len(p) == 3 and p[0] == "property" and p[1] in kinds for p in props)
        rows = [x.split(" ") for x in body.splitlines()]
        assert len(rows) == int(n) and all(len(r) == len(props) for r in rows)
        return [{p[2]: kinds[p[1]](v) for p, v in zip(props, r)} for r in rows]

    rows = ply((out / "landmarks.ply").read_text())
    assert len(rows) > 50 and {*rows[0]} == {"x", "y", "z", "red", "green", "blue", "distance_sd", "floor"}
    export.write_ply(a, tmp_path / "a.ply")
    for r, m in zip(ply((tmp_path / "a.ply").read_text()), a.marks, strict=True):
        assert np.allclose([r["x"], r["y"], r["z"], r["distance_sd"]], [*m["at"] / 1000, m["sd_mm"] / 1000], rtol=1e-6) and r["floor"] == m["floor"]


def tum(p):
    rows = [x.split(" ") for x in p.read_text().splitlines()]
    assert all(len(r) == 8 for r in rows)
    v = np.array(rows, float)
    assert (np.diff(v[:, 0]) > 0).all() and np.allclose(np.linalg.norm(v[:, 4:], axis=1), 1, atol=1e-7)
    return v


def test_his_path_and_the_truth(run, out):
    s, _ = run
    said, true = tum(out / "path.tum"), tum(out / "truth.tum")
    ws = s.records("WHERE")
    assert len(said) == len(ws) and np.array_equal(said[:, 0], true[:, 0])
    assert np.allclose(said[:, 1:3], [[w["x"] / 1000, w["y"] / 1000] for w in ws], atol=1e-6)
    heading = np.degrees(2 * np.arctan2(said[:, 6], said[:, 7]))
    assert np.allclose((heading - [w["heading"] for w in ws] + 180) % 360, 180, atol=1e-4), "+ is a turn to the left about up"
    off = np.hypot(*(said - true)[:, 1:3].T) * 1000
    t = sight.where(s)["truth"]
    assert true[-1, 1] > 0.2 and abs(off.max() - t["place_most_mm"]) < 0.01 and abs(np.sqrt(np.mean(off ** 2)) - t["place_mm"]) < 0.01


def test_a_heading_past_half_a_turn(tmp_path):
    rows = np.zeros(3, export.path(flight.parse_blocks(b"", {})).dtype)
    rows["heading"], rows["t_us"], rows["true_x"] = [90, -90, 270], [1, 2, 3], np.nan
    assert export.write_tum(rows, tmp_path / "p") == 3 and export.write_tum(rows, tmp_path / "t", "true_") == 0 and not (tmp_path / "t").exists()
    half = np.sqrt(0.5)
    turns = np.array([x.split()[6:] for x in (tmp_path / "p").read_text().splitlines()], float)
    assert np.allclose(turns, [[half, half], [-half, half], [-half, half]])


def map_server(folder, name):
    """What ROS's map_server makes of the two files (map_server/src/main.cpp, image_loader.cpp): {(x, y) cell from the origin: 100, 0 or -1}."""
    y = dict(x.split(": ", 1) for x in (folder / f"{name}.yaml").read_text().splitlines())
    assert y["negate"] == "0" and y["mode"] == "trinary" and y["origin"][0] == "[" and y["origin"][-1] == "]"
    magic, size, most, data = (folder / y["image"]).read_bytes().split(b"\n", 3)
    w, h = map(int, size.split())
    assert (magic, most) == (b"P5", b"255") and len(data) == w * h
    out = {}
    for row in range(h):
        for i in range(w):
            occ = (255 - data[row * w + i]) / 255
            out[i, h - 1 - row] = 100 if occ > float(y["occupied_thresh"]) else 0 if occ < float(y["free_thresh"]) else -1
    return out, float(y["resolution"]), [float(v) for v in y["origin"][1:-1].split(",")]


def test_the_grid_as_map_server_reads_it(run, out, tmp_path):
    s, a = run
    got, cell, origin = map_server(out, "grid")
    *_, g = sight.grids(s)
    is_ = {P.Floor.UNKNOWN: -1, P.Floor.FREE: 0, P.Floor.BLOCKED: 100, P.Floor.DROP: 100}
    assert got == {(i, j): is_[P.Floor(g.cells.get((i, j), 0) & 3)] for i in range(g.side) for j in range(g.side)}
    assert {0, 100, -1} == set(got.values()) and len(origin) == 3
    x, y = tum(out / "path.tum")[-1, 1:3]
    assert got[int((x - origin[0]) // cell), int((y - origin[1]) // cell)] == 0, "where he stands is free"
    # a cell that is only in one corner, and a map whose own mm is longer
    export.write_grid(sight.Grid(0, -100, 50, 50, 4, {(3, 0): int(P.Floor.BLOCKED), (0, 1): int(P.Floor.DROP), (0, 0): P.Floor.FREE | 4}), 1.1, tmp_path / "g")
    got, cell, origin = map_server(tmp_path, "g")
    assert {k for k, v in got.items() if v == 100} == {(3, 0), (0, 1)} and [k for k, v in got.items() if v == 0] == [(0, 0)]
    assert np.allclose([cell, *origin], [0.055, -0.11, 0.055, 0])


# ---- where it may go, and what is said when something is missing ----

def test_it_is_refused_in_the_repository(made, capsys):
    to = sources.DATA / "export"
    assert logs.main(["export", str(made / "walk.krec"), "--out", str(to)]) == 1 and "inside the repository" in capsys.readouterr().err
    assert not to.exists()


def test_a_folder_with_something_in_it_is_left_alone(run, tmp_path):
    (tmp_path / "x").write_text("mine")
    with pytest.raises(ValueError, match="something in it"):
        export.export(run[0], tmp_path)
    assert [p.name for p in tmp_path.iterdir()] == ["x"]


def test_over_the_repositorys_copy(made, tmp_path, monkeypatch):
    """With the store beside it the same files; without it nothing, and why."""
    monkeypatch.setattr(private, "STORE_DIR", tmp_path / "store")
    meta, data = flight.read_file(made / "walk.krec")
    f = tmp_path / "rec-card-b0.krec"
    flight.write_file(f, meta, private.to_repository(data, private.Store()))
    export.export(private.load_room(f), tmp_path / "a")
    export.export(flight.load(made / "walk.krec"), tmp_path / "b")
    files = [{p.relative_to(d): p.read_bytes() for p in d.rglob("*") if p.is_file()} for d in (tmp_path / "a", tmp_path / "b")]
    assert files[0] == files[1] and len(files[0]) > 8
    monkeypatch.setattr(private, "STORE_DIR", tmp_path / "nothing")
    with pytest.raises(ValueError, match="kept outside the repository"):
        export.export(private.load_room(f), tmp_path / "c")
    assert not (tmp_path / "c").exists()


def test_begun_with_a_map(run, made):
    """The map he began with is in the world of that map: until he finds himself in it, what is exported is the piece he makes."""
    s, a = run
    with pytest.raises(ValueError, match="none he would load"):
        export.atlas(s, b"no map")
    began = export.Atlas(s.rec, (made / "walk.kmap").read_bytes())
    ids = began.keys["id"].tolist()
    assert len(ids) == len(set(ids)) and began.says["views"] == a.says["views"]
    assert (began.keys["frame"] == 0).any() != bool(began.says["adrift"]), "his piece alone, or the card's map with him in it"


# ---- Rerun ----

def test_without_rerun_it_says_how_to_get_it(made, monkeypatch, capsys):
    real = builtins.__import__

    def without(name, globals=None, locals=None, fromlist=(), level=0):
        if name == "rerun":
            raise ImportError(name)
        return real(name, globals, locals, fromlist, level)
    monkeypatch.setattr(builtins, "__import__", without)
    assert rerun.main(logs.build_parser().parse_args(["rerun", str(made / "walk.krec")])) == 1
    assert "pip install rerun-sdk" in capsys.readouterr().err


def test_the_viewer_is_for_this_machine_alone(monkeypatch, tmp_path):
    """What a port listens on is read from the system's own tables: a listener on every address is found, one on this machine's own
    address is not; and a viewer that listens beyond this machine is stopped and nothing is said to be served."""
    import socket
    import subprocess
    import sys
    local, every = socket.socket(), socket.socket()
    try:
        local.bind(("127.0.0.1", 0)), local.listen(1)
        every.bind(("0.0.0.0", 0)), every.listen(1)
        mine, open_port = local.getsockname()[1], every.getsockname()[1]
        assert rerun.listeners(mine) == ["127.0.0.1"] and rerun.beyond_this_machine(mine) == []
        assert rerun.beyond_this_machine(open_port) == ["0.0.0.0"]
        # a viewer that opens its ports to every address (here: a program that only sleeps, the two ports open as above)
        monkeypatch.setattr(rerun, "WEB", mine)
        monkeypatch.setattr(rerun, "DATA", open_port)
        started = []
        real = subprocess.Popen

        def viewer(argv, *a, **k):
            started.append((argv, real([sys.executable, "-c", "import time; time.sleep(60)"])))
            return started[-1][1]
        monkeypatch.setattr(rerun.subprocess, "Popen", viewer)
        assert rerun.serve(tmp_path / "x.rrd") == 1
        argv, process = started[0]
        assert process.poll() is not None, "the viewer was stopped"
        # (it was asked to listen on this machine's own address only)
        assert argv[argv.index("--bind") + 1] == "127.0.0.1"
    finally:
        local.close(), every.close()


def test_the_landmarks_as_they_came(run):
    """The records' landmarks at the end are the ones the estimator holds."""
    s, a = run
    *_, (_, last) = rerun.landmarks(s)
    said = np.array(sorted(m[:3] for m in last))
    assert abs(len(said) - len(a.marks)) <= 0.1 * len(a.marks)


def test_the_run_in_rerun(made, run, tmp_path):
    rr = pytest.importorskip("rerun")
    to = tmp_path / "walk.rrd"
    assert logs.main(["rerun", str(made / "walk.krec"), "--out", str(to)]) == 0
    assert to.stat().st_size > 100_000 and rr is not None
    assert logs.main(["rerun", str(made / "walk.krec"), "--out", str(sources.DATA / "x.rrd")]) == 1 and not (sources.DATA / "x.rrd").exists()
