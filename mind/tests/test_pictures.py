"""The camera's records on the laptop: the repository's filter takes every picture out, and every record the room he lives in
could be drawn from, and the store puts them back exactly, also from recordings that are cut short or damaged; a fetch does both; the readers and the report; the
pictures as PNG, never inside the repository. Only generated patterns: no photo is in the tests."""

from __future__ import annotations

import functools
import random
import zlib
from pathlib import Path

import numpy as np
import pytest

from kilo import camera, cli_card, private, recordings as R, streams
from kilo.logs import __main__ as logs_main, events, flight, pictures as LP
from kilo.protocol import kilo_protocol as P
from kilo.protocol.kilo_streams import STAGES, STREAMS
from test_flight import T0, blocks, log, tel

K = P.WalkRecord
REPO = Path(__file__).resolve().parents[2]
BOOT = 7


def pattern(seq: int, n: int) -> bytes:
    """Bytes no other record holds: what must not be found in the repository's copy."""
    return random.Random(seq).randbytes(n)


def picture(kind: int, seq: int, w: int, h: int, fmt: int, data: bytes) -> list[tuple[int, bytes]]:
    part = P.HOST_RECORD_PICTURE_PART
    return [(kind, P.RecPicture(seq=seq, offset=at, bytes=len(data), width=w, height=h, format=fmt, flags=0,
                                was_len=0).pack() + data[at:at + part]) for at in range(0, len(data), part)]


def packed(px: np.ndarray) -> bytes:
    g = px.reshape(-1, 4)
    low = g[:, 0] & 3 | (g[:, 1] & 3) << 2 | (g[:, 2] & 3) << 4 | (g[:, 3] & 3) << 6
    return np.column_stack([g >> 2, low]).astype(np.uint8).tobytes()


def block(seq: int, records: list[tuple[int, bytes]], t0: int) -> bytes:
    return blocks([(t0 + i, kind, data) for i, (kind, data) in enumerate(records)], boot=BOOT, seq0=seq, open_last=False,
                  skipped=0)


def of_the_room(s: int) -> list[tuple[int, bytes]]:
    """A picture's tracks with their looks, and now and then every other record the room could be drawn from: a keyframe, a landmark of a few
    small numbers, a track that moved, a find, the grid's place and cells, the floor about his feet and a choice."""
    rng = random.Random(5000 + s)
    out = [(K.TRACKS, P.RecTracks(seq=s, n=160, looks=8, id=[s] * 160, x=[rng.randrange(10240) for _ in range(160)], y=[rng.randrange(7680) for _ in range(160)],
                                  age=[1] * 160, match=[9] * 160, moved=[0] * 20, look_of=list(range(8)), look=list(rng.randbytes(256))).pack())]
    if s % 5 == 0:
        out += [(K.KEYFRAME, P.RecKeyframe(id=s, frame=s, x=rng.randrange(1 << 30), y=rng.randrange(1 << 30)).pack()),
                (K.LANDMARK, P.RecLandmark(id=s, key=s, x=rng.randrange(30000), y=rng.randrange(30000), z=rng.randrange(30000), sd=77).pack()),
                (K.MOVING, P.RecMoving(frame=s, track=s, u=rng.randrange(60000), v=rng.randrange(60000)).pack()),
                # ... he found himself, the grid of the floor, the floor about his feet and what he would best do next
                (K.FOUND, P.RecFound(frame=s, key=s, was_x=rng.randrange(1 << 30), was_y=rng.randrange(1 << 30), x=rng.randrange(1 << 30), y=rng.randrange(1 << 30)).pack()),
                (K.GRID_AT, P.RecGridAt(frame=s, x0=rng.randrange(1 << 30), y0=rng.randrange(1 << 30), cell=500, side=128).pack()),
                (K.GRID_CELLS, P.RecGridCells(frame=s, n=11, cells=[rng.randrange(256) for _ in range(33)]).pack()),
                (K.FOOTING, P.RecFooting(frame=s, stood=4, heard=5, seen=rng.randrange(200), ahead=rng.randrange(60000), back=rng.randrange(60000), left=rng.randrange(1800),
                                         right=rng.randrange(1800), room=rng.randrange(60000), carried=rng.randrange(60000)).pack()),
                (K.ACT_CHOICE, P.RecActChoice(frame=s, serial=s, act=P.Act.WALK, x=rng.randrange(30000), y=rng.randrange(30000), gain=rng.randrange(60000),
                                              cost=rng.randrange(60000), score=[rng.randrange(60000) for _ in range(5)]).pack())]
    return out


def seen(frames: int = 20, raw_at: tuple[int, ...] = (3,), half_at: tuple[int, ...] = (2, 9)) -> bytes:
    """A recording as Kilo makes it: each frame's records, some of the body's between them."""
    recs: list[tuple[int, bytes]] = []
    for s in range(1, frames + 1):
        recs.append((K.FRAME, P.RecFrame(seq=s, t_us_lo=T0 + s * 66667, t_us_hi=0).pack()))
        recs.append((K.TIMING, P.RecTiming(stage=P.Stage.REDUCE, result=P.StageResult.RAN, seq=s, start_us=T0 + s * 66667,
                                           took_us=1000 + s).pack()))
        recs += picture(K.REDUCED, s, 80, 60, P.CameraFormat.GREY8, pattern(s, 4800))
        if s in half_at:
            recs += picture(K.HALF, s, 320, 240, P.CameraFormat.GREY8, pattern(2000 + s, 76800))
        recs += of_the_room(s)
        recs.append((K.WHERE, P.RecWhere(frame=s, x=10 * s).pack()))
        if s in raw_at:
            recs += picture(K.RAW, s, 640, 480, P.CameraFormat.GBRG10P, pattern(1000 + s, 384000))
        recs.append((K.LOG, bytes([1]) + f"frame {s}".encode()))
    return block(0, recs, T0)


@pytest.fixture
def store(tmp_path, monkeypatch) -> private.Store:
    monkeypatch.setattr(private, "STORE_DIR", tmp_path / "pictures")
    return private.Store()


@functools.cache
def private_bytes(frames: int = 20) -> tuple[bytes, ...]:
    """A piece of every part of every generated picture, of every list and look of the tracks, and each small record of the room."""
    out = []
    for seq, n in [(s, 4800) for s in range(1, frames + 1)] + [(1003, 384000), (2002, 76800), (2009, 76800)]:
        whole = pattern(seq, n)
        out += [whole[at:at + 24] for at in range(0, n, 1000)]
    for s in range(1, frames + 1):
        for kind, data in of_the_room(s):
            x, look = P.RecTracks._FMT.size - 256 - 8 - 1 - 20 - 3 * 160 - 3 * 320, P.RecTracks._FMT.size - 256  # (its first lists, its looks)
            out += [data[x + 320:x + 344], data[look:look + 32]] if kind == K.TRACKS else [data[2:]]
    return tuple(out)


def holds_private(data: bytes) -> bool:
    """Whether any of it is in data."""
    return any(x in data for x in private_bytes())


def test_the_filter_takes_every_picture_out_and_the_store_puts_it_back(store):
    data = seen()
    kept = private.to_repository(data, store)
    assert len(kept) < 40_000 < len(data) and all(x in data for x in private_bytes()) and not holds_private(kept)
    assert private.rebuild(kept, private.Store()) == data
    assert private.to_repository(kept, store) == kept, "filtered once is filtered"
    s, whole = flight.parse_blocks(kept), flight.parse_blocks(data)
    assert not s.bad_blocks and s.bad_records == 0 and len(s.logs) == 20
    assert [(p.t_us, p.kind, p.head.seq, p.head.offset, p.size) for p in s.parts] == \
        [(p.t_us, p.kind, p.head.seq, p.head.offset, p.size) for p in whole.parts]
    # of the room, and where he was in it: what it was and how many; none of it
    gone = private.apart(s.rec)
    assert (gone["TRACKS"], gone["KEYFRAME"], gone["LANDMARK"], gone["MOVING"], gone["WHERE"], len(s.of(K.WHERE))) == (20, 4, 4, 4, 20, 0)
    assert not (s.of(K.TRACKS) or s.of(K.KEYFRAME) or s.of(K.LANDMARK) or s.of(K.MOVING)) and len(whole.of(K.TRACKS)) == 20
    assert private.apart(whole.rec) == {} == private.not_run(whole.rec)
    # what cannot be run again over it is said, and what of it is not here
    lacks = private.not_run(s.rec)
    assert lacks["where_now"] == ["TRACKS"] and lacks["self_motion"] == ["REDUCED"] and "HALF" in lacks["points"] and "state_estimate" not in lacks
    size = store.path(BOOT).stat().st_size
    private.to_repository(data, private.Store())
    assert store.path(BOOT).stat().st_size == size, "the same bytes are kept once"


def test_a_recording_without_pictures_stays_as_it_is(store):
    data = blocks([tel(T0 + i * 40_000, i) for i in range(500)] + [log(T0 + 1, "x")])
    assert private.to_repository(data, store) == data and not store.root.exists()


def test_a_full_block_with_little_of_the_room_in_it(store):
    """What stands for a landmark taken out is longer than it: a block that was full is then longer than the mind makes them, and
    is read and put together again all the same."""
    one = (K.LANDMARK, P.RecLandmark(id=1, key=1, x=1234, y=2345, z=345).pack())
    for room in range(0, 200, 7):
        recs = [one, *((K.LOG, bytes([1]) + bytes([65 + i % 20]) * 200) for i in range(77)), (K.LOG, bytes([1]) + b"z" * room)]
        data = block(0, recs, T0)
        kept = private.to_repository(data, store)
        assert private.rebuild(kept, store) == data and private.to_repository(kept, store) == kept and one[1] not in kept
        a, b = flight.parse_blocks(kept), flight.parse_blocks(data)
        assert not a.bad_blocks and len(a.logs) == len(b.logs) == 78 and private.apart(a.rec) == {"LANDMARK": 1}


def test_cut_and_damaged_recordings(store):
    data = seen(raw_at=(3,))
    for cut in (len(data) - 1, len(data) - 5000, 40_000, 40_020, 16_000, 100, 40, 20, 3):
        part = data[:cut]
        kept = private.to_repository(part, store)
        assert private.rebuild(kept, store) == part, cut
        assert cut < 200 or not holds_private(kept), cut
        if cut < 4:  # not even a block's magic
            continue
        a, b = flight.parse_blocks(kept), flight.parse_blocks(part)
        assert [k.problem for k in a.blocks] == [k.problem for k in b.blocks]
    rng = random.Random(4)
    for _ in range(60):  # bytes changed anywhere: lengths, kinds, magics, pixels
        bad = bytearray(data)
        for _ in range(rng.randrange(1, 4)):
            bad[rng.randrange(len(bad))] = rng.randrange(256)
        if rng.random() < 0.5:  # and a file cut within a block, the next file after it
            at = rng.randrange(len(bad))
            bad[at:at + rng.randrange(1, 20_000)] = b""
        kept = private.to_repository(bytes(bad), store)
        assert private.rebuild(kept, store) == bytes(bad)
        assert not holds_private(kept)
        assert len(flight.parse_blocks(kept).logs) >= 20 - 3 * 4, "only the damaged blocks lose their other records"


def test_the_store(store, tmp_path):
    kept = private.to_repository(seen(), store)
    f = store.path(BOOT)
    whole = f.read_bytes()
    f.write_bytes(whole[:-7])  # its last write was cut short
    with pytest.raises(private.Missing):
        private.rebuild(kept, private.Store())
    private.to_repository(seen(), private.Store())
    assert private.rebuild(kept, private.Store()) == seen()
    f.write_bytes(whole[:100] + bytes([whole[100] ^ 1]) + whole[101:])
    with pytest.raises(private.Missing, match="damaged"):
        private.rebuild(kept, private.Store())
    with pytest.raises(ValueError, match="inside the repository"):
        private.Store(REPO / "data" / "pictures")


def test_a_fetch_splits(store, tmp_path):
    card, out, data = tmp_path / "card", tmp_path / "data", seen()
    (card / "kilorec").mkdir(parents=True)
    (card / "kilorec" / f"b{BOOT:05d}-s0000000.krc").write_bytes(data)
    said: list[str] = []
    cli_card.fetch(card, out, said.append)
    assert any("its pictures" in x for x in said)
    rec = R.boot_file(out, BOOT)
    for f in out.iterdir():
        assert not holds_private(f.read_bytes()), f
    assert private.rebuild_file(rec) == data
    before = rec.read_bytes()
    said.clear()
    cli_card.fetch(card, out, said.append)  # the same boot: known by its first block, though that is filtered now
    assert any("already in" in x for x in said) and rec.read_bytes() == before


def test_nothing_in_data_holds_a_picture():
    """The repository is public: every recording in data/ has its pictures' digests, never their bytes."""
    for f in sorted((REPO / "data").glob("*.krec")):
        _, data = flight.read_file(f)
        assert private.to_repository(data, None) == data, f"{f.name}: fetched without the repository's filter"
    for f in (REPO / "data").rglob("*"):
        assert f.suffix not in (".png", ".jpg", ".jpeg", ".pictures", ".mp4"), f


def test_the_readers_and_the_report(store, tmp_path, capsys):
    f = tmp_path / "rec-card-b7.krec"
    loop = [(K.LOOP, P.RecLoop(passes=900, clients=0, flags=0, period_max=2000, period_mean=1100, work_max=900,
                               work_mean=w, poll_max=1, poll_mean=1).pack()) for w in (100, 130)]
    timing = lambda s, r, took: (K.TIMING, P.RecTiming(stage=P.Stage.REDUCE, result=r, seq=s, start_us=T0 + 5_000_000,
                                                       took_us=took).pack())
    extra = block(90, [loop[0]], T0 - 3_000_000) + block(91, [
        timing(21, P.StageResult.OVERRAN, 15000), timing(22, P.StageResult.SKIPPED_OVER, 0), loop[1],
        (K.SHED, P.RecShed(kind=K.RAW, why=P.ShedWhy.RAM, seq=22, count=3).pack())], T0 + 5_000_100)
    R.write_blocks(f, R.boot_meta(BOOT), seen() + extra)
    s = flight.load(f)
    assert events.frames(s)[0] == (T0 + 66667, 1)
    t = events.timings(s)
    assert (t[0].stage, t[0].result, t[0].seq, t[0].took_us, t[0].t_us) == ("reduce", "RAN", 1, 1001, T0 + 66667)
    assert [(e.kind, e.why, e.count) for e in events.sheds(s)] == [("RAW", "RAM", 3)]
    small, raw = events.pictures(s, K.REDUCED), events.pictures(s, K.RAW)
    assert len(small) == 20 and all(p.whole for p in small) and [p.seq for p in raw] == [3] and len(raw[0].parts) == 48
    assert raw[0].data(lambda sha: store.get(BOOT, sha)) == pattern(1003, 384000)
    r = LP.report(s)
    st = r["stages"]["reduce"]
    assert (r["frames"], r["missed"], st["runs"], st["worst_us"], st["over"], st["skipped"]) == \
        (20, 0, 21, 15000, 1, {"SKIPPED_OVER": 1}) and st["budget_us"] == STAGES["reduce"].budget_us
    assert r["shed"] == {"RAW": {"count": 3, "why": ["RAM"]}}
    assert r["loop_with"]["work_mean_us"] == 130 and r["loop_without"]["work_mean_us"] == 100
    assert logs_main.main(["pictures", str(f)]) == 0
    text = capsys.readouterr().out
    assert "NOT KEPT    RAW: 3" in text and "reduce: 21 runs" in text
    assert logs_main.main(["pictures", str(f), "--against", str(f), "--json"]) == 0


def test_how_the_sensor_exposed(tmp_path):
    """The shutter time and the gain of each answer in their units; one that never came says so; a recording without
    the stream is not given one."""
    say = lambda seq, lines, gain: (K.EXPOSURE, P.RecExposure(seq=seq, asked_us=T0 + seq * 66_667, took_us=800 + seq,  # noqa: E731
                                                              lines=lines, gain=gain, line_ns=31749).pack())
    f = tmp_path / "x.krec"
    R.write_blocks(f, R.boot_meta(BOOT), block(1, [say(1, 200 * 16, 16), say(9, 1000 * 16 + 8, 40), say(12, 0, 0)], T0 + 900_000))
    es = events.exposures(flight.load(f))
    assert [(e.seq, e.gain, e.t_us) for e in es] == [(1, 1.0, T0 + 66_667), (9, 2.5, T0 + 9 * 66_667), (12, None, T0 + 12 * 66_667)]
    assert es[0].shutter_ms == pytest.approx(6.35, abs=0.001) and es[1].shutter_ms == pytest.approx(31.765, abs=0.001)
    assert LP.exposure(flight.load(f)) == {"changes": 2, "unanswered": 1, "shutter_ms": [6.35, 31.76], "gain": [1.0, 2.5],
                                           "took_worst_us": 812}
    R.write_blocks(f, R.boot_meta(BOOT), seen())
    assert LP.exposure(flight.load(f)) is None
    # why there is none: the format (START) is from before it, or he should have recorded it, or no change in a stretch
    start = lambda fmt: (K.START, P.RecStart(walk_format=fmt).pack())  # noqa: E731
    for fmt, seq, why in ((18, 0, "BEFORE"), (19, 0, "MISSING"), (19, 5, "NO_CHANGE")):
        R.write_blocks(f, R.boot_meta(BOOT), block(seq, [start(fmt), (K.FRAME, P.RecFrame(seq=1).pack())], T0))
        r = LP.report(flight.load(f))
        assert (r["exposure"], r["exposure_none"]) == (None, why) and LP.report_text(r)
    R.write_blocks(f, R.boot_meta(BOOT), block(0, [start(19), say(1, 200 * 16, 16)], T0))
    assert LP.report(flight.load(f))["exposure_none"] is None


def test_the_light_and_the_pictures_not_used(tmp_path):
    """The light of the pictures as the report has it: the brightness, how long the sensor gathered light, its gain and how
    often a picture came, in their units; the points a picture over those that could be used; the others by reason; what the
    mind asked and what came of each write; after how many pictures a step showed. An older recording, with only POINTS and
    EXPOSURE, says the brightness and that the sensor set itself."""
    F, own = P.LightFlags, int(P.MODEL_CAMERA_FRAME_LINES)
    light = lambda seq, lines, gain, frame, level, flags, noise=0xFFFF: (K.SIGHT_LIGHT, P.RecSightLight(  # noqa: E731
        seq=seq, lines=lines * 16, gain=gain, frame_lines=frame, line_ns=29397, level=level, dark=3, bright=level + 60, clipped=0, noise=noise,
        turn=7, needs=14760 // 16, may=60, flags=flags).pack())
    points = lambda seq, say, n, level: (K.POINTS, P.RecPoints(seq=seq, say=say, n=n, level=level, blur=8).pack())  # noqa: E731
    left = lambda seq, off, lag: (K.LIGHT_RESIDUAL, P.RecLightResidual(seq=seq, level=off * 16, noise=0x7FFF, lag=lag, deaf=0).pack())  # noqa: E731
    recs = [light(1, 502, 248, own, 10, F.STILL), points(1, P.TracksSay.DARK, 0, 10),
            (K.EXPOSE, P.RecExpose(seq=1, lines=2095 * 16, gain=248, frame_lines=own, why=P.LightWhy.LIGHT).pack()),
            (K.EXPOSURE_SET, P.RecExposureSet(seq=1, took_us=2100, frame_lines=own, result=P.ExposeResult.SET, by_hand=3, tries=0).pack()),
            light(2, 502, 248, own, 10, F.STILL | F.WAITS), points(2, P.TracksSay.BLURRED, 0, 10),
            light(3, 502, 248, own, 11, F.STILL | F.WAITS, 17), points(3, P.TracksSay.OK, 12, 11)]
    recs += [x for q in range(4, 10) for x in (light(q, 2095, 248, 2 * own if q > 6 else own, 40, F.STILL | F.BY_HAND | F.MOST, 24), points(q, P.TracksSay.OK, 30, 40))]
    recs += [left(4, 2, 2), left(5, -1, 0xFF),
             (K.EXPOSE, P.RecExpose(seq=6, lines=4194 * 16, gain=248, frame_lines=2 * own, why=P.LightWhy.STILL).pack())]
    f = tmp_path / "x.krec"
    R.write_blocks(f, R.boot_meta(BOOT), block(1, recs, T0 + 900_000))
    s = flight.load(f)
    x = LP.light(s)
    assert (x["by"], x["pictures"], x["by_hand"], x["still"], x["at_most"], x["clipped"]) == ("the mind", 9, 6, 9, 6, 0)
    assert x["level"] == [10, 40, 40] and x["exposure_ms"][0] == pytest.approx(14.76, abs=0.01) and x["exposure_ms"][2] == pytest.approx(61.59, abs=0.01)
    assert x["gain"] == [15.5, 15.5, 15.5] and x["frames_long"] == {"1": 6, "2": 3, "4": 0} and x["between_ms"][2] == pytest.approx(123.4, abs=0.1)
    assert x["asked"] == {"LIGHT": 1, "STILL": 1} and x["sets"] == {"SET": 1}
    assert x["residual"] == {"pictures": 2, "rms": 1.58, "lag_pictures": {2: 1}, "deaf_most": 0}
    assert x["noise"]["pictures"] == 7 and x["noise"]["measured"][1] == 1.5 and x["may_dps"] == [60, 60, 60]
    assert LP.unused(s) == {"DARK": 1, "BLURRED": 1}
    text = "\n".join(LP.light_text(x, LP.unused(s)))
    assert "set by the mind" in text and "no new corners taken from: 1 dark, 1 blurred" in text and "1 after 2" in text and "3 at twice" in text
    # before the mind set it: what POINTS and EXPOSURE say
    old = [points(q, P.TracksSay.DARK if q < 3 else P.TracksSay.OK, 5, 9 + q) for q in range(1, 6)]
    old.append((K.EXPOSURE, P.RecExposure(seq=1, asked_us=T0, took_us=1020, lines=502 * 16, gain=248, line_ns=31749).pack()))
    R.write_blocks(f, R.boot_meta(BOOT), block(1, old, T0 + 900_000))
    x = LP.light(flight.load(f))
    assert x == {"by": "the sensor's own automatics", "pictures": 5, "level": [10, 12, 14], "exposure_ms": [15.94, 15.94], "gain": [15.5, 15.5]}
    assert "the sensor's own automatics" in LP.light_text(x, {"DARK": 2})[0]
    R.write_blocks(f, R.boot_meta(BOOT), seen())
    assert LP.light(flight.load(f)) is None and LP.light_text(None, {}) == []


def test_the_pictures_as_png(store, tmp_path, capsys):
    px = (np.arange(640 * 480, dtype=np.uint16) % 1024).reshape(480, 640)
    grey = pattern(1, 4800)
    recs = picture(K.RAW, 5, 640, 480, P.CameraFormat.GBRG10P, packed(px))
    data = b"".join(block(i, recs[i:i + 2], T0 + i) for i in range(0, 48, 2))
    data += block(60, picture(K.REDUCED, 5, 80, 60, P.CameraFormat.GREY8, grey), T0 + 100)
    data += block(61, picture(K.RAW, 6, 640, 480, P.CameraFormat.GBRG10P, packed(px))[:2], T0 + 200)  # not whole
    f = tmp_path / "x.krec"
    R.write_blocks(f, R.boot_meta(BOOT), data)
    assert logs_main.main(["pictures", str(f), "--export", "--out", str(tmp_path / "png")]) == 0
    out = capsys.readouterr().out
    assert "2 pictures" in out and "1 not whole" in out
    got = {p.name: p.read_bytes() for p in (tmp_path / "png").iterdir()}
    assert set(got) == {"raw-0000005.png", "reduced-0000005.png"}
    assert got["raw-0000005.png"] == camera.png(camera.to_rgb(px))
    idat = zlib.decompress(got["reduced-0000005.png"][8 + 25 + 8:-16])
    assert b"".join(idat[y * 81 + 1:y * 81 + 81] for y in range(60)) == grey
    assert logs_main.main(["pictures", str(f), "--export", "--out", str(REPO / "data" / "png")]) == 1
    assert "inside the repository" in capsys.readouterr().err and not (REPO / "data" / "png").exists()


def test_the_rates_and_the_cards_room():
    w, h, part = 640, 480, P.HOST_RECORD_PICTURE_PART
    head = P.WalkRecordLongHeader.SIZE + P.RecPicture.SIZE
    size = lambda n: n + -(-n // part) * head
    assert STREAMS["RAW"].bytes == size(w * h * 5 // 4)
    assert STREAMS["REDUCED"].bytes == size((w // P.LOOP_SIGHT_PICTURE_BIN) * (h // P.LOOP_SIGHT_PICTURE_BIN))
    assert STREAMS["HALF"].bytes == size((w // 2) * (h // 2))
    r, used = streams.rates(), streams.rates(in_use=True)
    assert used["RAW"] == pytest.approx(STREAMS["RAW"].bytes / P.LOOP_SIGHT_RAW_EVERY_S)
    assert "RAW" not in r and "HALF" not in r and "REDUCED" in r and "TRACKS" in r and "WHERE" in r, "no picture a person could look at unless sight is in use"
    assert set(used) - set(r) == {"RAW", "HALF"} and STREAMS["RAW"].in_use and STREAMS["HALF"].in_use
    assert "HEARTBEAT" not in r, "counted, not stored"
    small, large = streams.card_minutes(512 << 20), streams.card_minutes(16 << 30)
    assert 30 < small[0] < 70 and small[1] > 40 * small[0] and large[0] > 30 * small[0]
    looking = streams.card_minutes(512 << 20, in_use=True)
    assert 25 < looking[0] < 30 and looking[1] == small[1], "with sight in use all the while"
    cost = streams.card_cost()
    assert cost["maintenance"] < 5000 < 90_000 < cost["awake"] < 110_000 < 240_000 < cost["in_use"] < 270_000 < 1_200_000 < cost["session"] < 1_500_000
    assert streams.card_room(16 << 20) == P.HOST_RECORD_CARD_CAP_MB << 20
    room = cli_card.space(512 << 20)
    assert (room["minutes"], room["minutes_without_camera"]) == small and room["bytes_per_s"] == sum(r.values())
    assert room["recordings_bytes"] == streams.card_room(512 << 20) and cli_card.space_line(room)
