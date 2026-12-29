"""The camera's records on the laptop: the repository's filter takes every picture out and the store puts it back
exactly, also from recordings that are cut short or damaged; a fetch does both; the readers and the report; the
pictures as PNG, never inside the repository. Only generated patterns: no photo is in the tests."""

from __future__ import annotations

import random
import zlib
from pathlib import Path

import numpy as np
import pytest

from kilo import camera, cli_card, pictures, recordings as R, streams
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


def seen(frames: int = 20, raw_at: tuple[int, ...] = (3,)) -> bytes:
    """A recording as Kilo makes it: each frame's records, some of the body's between them."""
    recs: list[tuple[int, bytes]] = []
    for s in range(1, frames + 1):
        recs.append((K.FRAME, P.RecFrame(seq=s, t_us_lo=T0 + s * 66667, t_us_hi=0).pack()))
        recs.append((K.TIMING, P.RecTiming(stage=P.Stage.REDUCE, result=P.StageResult.RAN, seq=s, start_us=T0 + s * 66667,
                                           took_us=1000 + s).pack()))
        recs += picture(K.REDUCED, s, 80, 60, P.CameraFormat.GREY8, pattern(s, 4800))
        if s in raw_at:
            recs += picture(K.RAW, s, 640, 480, P.CameraFormat.GBRG10P, pattern(1000 + s, 384000))
        recs.append((K.LOG, bytes([1]) + f"frame {s}".encode()))
    return block(0, recs, T0)


@pytest.fixture
def store(tmp_path, monkeypatch) -> pictures.Store:
    monkeypatch.setattr(pictures, "STORE_DIR", tmp_path / "pictures")
    return pictures.Store()


def holds_pixels(data: bytes, frames: int = 20) -> bool:
    """Whether any stretch of a generated picture is in data."""
    return any(p[at:at + 24] in data for s in list(range(1, frames + 1)) + [1003]
               for p in [pattern(s, 4800 if s < 1000 else 384000)] for at in range(0, len(p), 1000))


def test_the_filter_takes_every_picture_out_and_the_store_puts_it_back(store):
    data = seen()
    kept = pictures.to_repository(data, store)
    assert len(kept) < 20_000 < len(data) and holds_pixels(data) and not holds_pixels(kept)
    assert pictures.rebuild(kept, pictures.Store()) == data
    assert pictures.to_repository(kept, store) == kept, "filtered once is filtered"
    s, whole = flight.parse_blocks(kept), flight.parse_blocks(data)
    assert not s.bad_blocks and s.bad_records == 0 and len(s.logs) == 20
    assert [(p.t_us, p.kind, p.head.seq, p.head.offset, p.size) for p in s.parts] == \
        [(p.t_us, p.kind, p.head.seq, p.head.offset, p.size) for p in whole.parts]
    size = store.path(BOOT).stat().st_size
    pictures.to_repository(data, pictures.Store())
    assert store.path(BOOT).stat().st_size == size, "the same bytes are kept once"


def test_a_recording_without_pictures_stays_as_it_is(store):
    data = blocks([tel(T0 + i * 40_000, i) for i in range(500)] + [log(T0 + 1, "x")])
    assert pictures.to_repository(data, store) == data and not store.root.exists()


def test_cut_and_damaged_recordings(store):
    data = seen(raw_at=(3,))
    for cut in (len(data) - 1, len(data) - 5000, 40_000, 40_020, 16_000, 100, 40, 20, 3):
        part = data[:cut]
        kept = pictures.to_repository(part, store)
        assert pictures.rebuild(kept, store) == part, cut
        assert cut < 200 or not holds_pixels(kept), cut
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
        kept = pictures.to_repository(bytes(bad), store)
        assert pictures.rebuild(kept, store) == bytes(bad)
        assert not holds_pixels(kept)
        assert len(flight.parse_blocks(kept).logs) >= 20 - 3 * 4, "only the damaged blocks lose their other records"


def test_the_store(store, tmp_path):
    kept = pictures.to_repository(seen(), store)
    f = store.path(BOOT)
    whole = f.read_bytes()
    f.write_bytes(whole[:-7])  # its last write was cut short
    with pytest.raises(pictures.Missing):
        pictures.rebuild(kept, pictures.Store())
    pictures.to_repository(seen(), pictures.Store())
    assert pictures.rebuild(kept, pictures.Store()) == seen()
    f.write_bytes(whole[:100] + bytes([whole[100] ^ 1]) + whole[101:])
    with pytest.raises(pictures.Missing, match="damaged"):
        pictures.rebuild(kept, pictures.Store())
    with pytest.raises(ValueError, match="inside the repository"):
        pictures.Store(REPO / "data" / "pictures")


def test_a_fetch_splits(store, tmp_path):
    card, out, data = tmp_path / "card", tmp_path / "data", seen()
    (card / "kilorec").mkdir(parents=True)
    (card / "kilorec" / f"b{BOOT:05d}-s0000000.krc").write_bytes(data)
    said: list[str] = []
    cli_card.fetch(card, out, said.append)
    assert any("its pictures" in x for x in said)
    rec = R.boot_file(out, BOOT)
    for f in out.iterdir():
        assert not holds_pixels(f.read_bytes()), f
    assert pictures.rebuild_file(rec) == data
    before = rec.read_bytes()
    said.clear()
    cli_card.fetch(card, out, said.append)  # the same boot: known by its first block, though that is filtered now
    assert any("already in" in x for x in said) and rec.read_bytes() == before


def test_nothing_in_data_holds_a_picture():
    """The repository is public: every recording in data/ has its pictures' digests, never their bytes."""
    for f in sorted((REPO / "data").glob("*.krec")):
        _, data = flight.read_file(f)
        assert pictures.to_repository(data, None) == data, f"{f.name}: fetched without the repository's filter"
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
