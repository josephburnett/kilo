"""For kernel/host/test.sh: what kilo-mind-host --camera recorded of its test pattern (kernel/host/made_pictures.h).

    check_sight.py WITH WITHOUT SHORT    three recordings of one script: with the camera, without, and with it
                                         but too little RAM for the pictures

Every reduced picture is the pattern averaged square by square, every working one likewise, one a second, and every raw one is the pattern; none is missing. Its
motion is recorded for every one but the first, and the stage run over the recording gives the same records; so does
the estimator of where he is, from the recording's tracks.
What the body was sent and answered, and every planned tick, is the same with pictures, without and with some left
out. Through the repository's filter and back the recording is the same bytes, and the copy holds no picture."""

import sys
import tempfile
from collections import Counter
from pathlib import Path

import numpy as np

from kilo import camera, private
from kilo.core import recording
from kilo.logs import events, flight, stages
from kilo.logs.pictures import report, report_text
from kilo.protocol import kilo_protocol as P

W, H, BIN = 640, 480, P.LOOP_SIGHT_PICTURE_BIN
K = P.WalkRecord
OF_SIGHT = (K.CAMERA, K.FRAME, K.EXPOSURE, K.CAMERA_COUNTERS, K.TIMING, K.SHED, K.REDUCED, K.HALF, K.RAW, K.MOTION, K.BLOCKS, K.SIGHT_EXPECTED, K.SIGHT_RESIDUAL, K.POINTS, K.TRACKS,
            K.TRACKS_RESIDUAL, K.SIGHT_LIGHT, K.LIGHT_EXPECTED, K.LIGHT_RESIDUAL, K.EXPOSE, K.EXPOSURE_SET, K.LOG, K.LOOP, *stages.MAP)


def pattern(seq: int) -> np.ndarray:
    px = np.repeat((np.arange(H) * 1023 // 479)[:, None], W, 1)
    px[1::2, ::2] = (np.arange(W) * 1023 // 639)[::2]
    px[::2, 1::2] = seq * 16 % 1024
    return px


def others(data: bytes) -> list[tuple]:
    """Every record that is not of the camera, of a line of text or a block's own first (where the blocks begin depends on
    how much is recorded): when, what kind, its bytes."""
    r = recording.Recording(data)
    # (a SET_HEAD without its rate: the head goes where his posture has it at the rate of his looks, and that rate goes by
    # the camera's exposure while sight is in use: the one thing of his body's keys that the camera changes)
    rate = P.SetHead.SIZE - 2
    return [(i["t_us"], i["kind"], i["msg"], i["seq"], r.bytes[i["at"]:i["at"] + (rate if i["kind"] == K.TX and i["msg"] == P.MsgId.SET_HEAD else i["len"])])
            for i in r.items if i["kind"] not in (*OF_SIGHT, K.START)]


def compare(name: str, a: list[tuple], b: list[tuple]) -> None:
    for x, y in zip(a, b):
        assert x == y, f"{name}: {x} is {y}"
    assert len(a) == len(b), f"{name}: {len(a)} records, {len(b)}"


seen, blind, short = (Path(p).read_bytes() for p in sys.argv[1:4])
s = flight.parse_blocks(seen)
frames = events.frames(s)
assert len(frames) > 100 and [q for _, q in frames] == list(range(1, len(frames) + 1)), "every frame, once"
small, half, raw = events.pictures(s, K.REDUCED), events.pictures(s, K.HALF), events.pictures(s, K.RAW)
assert [p.seq for p in small] == [q for _, q in frames] and not events.sheds(s)
assert [p.seq for p in raw] == list(range(1, len(frames) + 1, P.LOOP_SIGHT_RAW_EVERY_S * 15)), [p.seq for p in raw]
assert [p.seq for p in half] == list(range(1, len(frames) + 1, P.LOOP_SIGHT_HALF_EVERY_S * 15)), [p.seq for p in half]
for ps, b, name in ((small, BIN, "reduced"), (half, 2, "half")):
    for p in ps:
        want = pattern(p.seq).reshape(H // b, b, W // b, b).sum((1, 3)) // (b * b * 4)
        assert np.array_equal(np.frombuffer(p.data(None), np.uint8).reshape(p.height, p.width), want), f"{name} {p.seq}"
for p in raw:
    assert np.array_equal(camera.unpack(p.data(None), p.width, p.height), pattern(p.seq)), f"raw {p.seq}"
again = stages.report(seen)
assert not again["unlike"] and again["records"]["MOTION"] == again["moved"] == len(frames) - 1, again
assert again["records"]["BLOCKS"] == len(s.of(K.BLOCKS)) >= len(frames) // 15 - 1 and again["records"]["POSTURE"], again
assert again["records"]["SIGHT_EXPECTED"] >= len(frames) - 6, again["records"]  # a picture late, and once there are samples
# where he is: the estimator ran on every picture's tracks, and over the recording alone it makes the same records
where = again["map"]
assert where["recorded"] >= len(frames) - 20 and where["again"] == where["recorded"] and where["unlike"] == 0 and where["began"] == "NO_CARD", where
assert again["records"]["WHERE"] >= len(frames) - 20, again["records"]

compare("with and without the camera", others(seen), others(blind))
compare("with and without room for the pictures", others(seen), others(short))
shed = Counter(e.kind for e in events.sheds(flight.parse_blocks(short)) if e.why == "RAM")
assert shed["RAW"] and shed["HALF"] and shed["REDUCED"], f"left out for want of room: {dict(shed)}"

with tempfile.TemporaryDirectory() as d:
    store = private.Store(Path(d))
    kept = private.to_repository(seen, store)
    assert private.rebuild(kept, store) == seen and small[0].data(None) not in kept and half[0].data(None) not in kept
    gone = private.apart(flight.parse_blocks(kept).rec)
    assert {"TRACKS", "HALF", "REDUCED"} <= gone.keys() and gone["TRACKS"] == len(s.of(K.TRACKS)) and not flight.parse_blocks(kept).of(K.TRACKS), gone
print(report_text(report(s)))
