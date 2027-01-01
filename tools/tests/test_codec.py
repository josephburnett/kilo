"""The laptop's codec and the generated messages against protocol/vectors (kilo_link_codec
and kilo_protocol must reproduce them byte for byte)."""

import json
import random
from pathlib import Path

import pytest

from kilo.link.codec import Codec, DecodeError, Frame, KiloCodec, default_codec
from kilo.protocol import kilo_protocol as P

VECTORS = Path(__file__).resolve().parents[2] / "protocol" / "vectors" / "frames.json"


@pytest.fixture(scope="module")
def vectors():
    if not VECTORS.exists():
        pytest.skip("protocol/vectors not present")
    return json.loads(VECTORS.read_text())


def test_defaults_are_real():
    assert isinstance(default_codec(), KiloCodec) and isinstance(default_codec(), Codec)


def message(name, fields):
    """The generated message of the vectors' JSON: its arrays' elements built, its bytes from hex."""
    kw = dict(fields)
    if name == "IMU_RAW":
        kw["samples"] = [P.ImuSample(**n) for n in kw["samples"]]
    cls = P.MESSAGES[P.MsgId[name]]
    return cls(**{k: bytes.fromhex(v) if isinstance(v, str) else v for k, v in kw.items()})


def test_worked_frame_appendix_e():
    assert KiloCodec().encode(0x01, 0, b"") == bytes.fromhex("0201033e2e00")


def test_frame_vectors_both_ways(vectors):
    c = KiloCodec()
    for v in vectors["frames"]:
        payload = message(v["msg"], {k: x for k, x in v["fields"].items() if k not in ("n", "count")}).pack()
        assert payload.hex() == v["payload"], v["name"]
        assert c.encode(v["type"], v["seq"], payload).hex() == v["wire"], v["name"]
        out = c.new_decoder().feed(bytes.fromhex(v["wire"]))
        assert out == [Frame(v["type"], v["seq"], payload)], v["name"]
        assert P.to_dict(P.decode_payload(v["type"], payload)) == v["fields"], v["name"]


def test_error_vectors(vectors):
    for e in vectors["errors"]:
        if e["wire"] == "00":
            continue  # a lone delimiter is an empty segment: the stream decoder skips it
        out = KiloCodec().new_decoder().feed(bytes.fromhex(e["wire"]))
        errs = [o for o in out if isinstance(o, DecodeError)]
        # a frame longer than 66 B is an rx overflow to a stream decoder
        want = {e["error"]} | ({"overflow"} if len(e["wire"]) > 2 * 66 else set())
        assert errs and errs[0].kind in want, e["name"]
        if "type" in e:  # CRC-valid: header trusted (the body ACKs BAD_LEN / UNKNOWN_TYPE)
            assert (errs[0].type, errs[0].seq) == (e["type"], e["seq"]), e["name"]


def test_stream_vectors(vectors):
    for s in vectors["streams"]:
        got = []
        for r in KiloCodec().new_decoder().feed(bytes.fromhex(s["bytes"])):
            got.append({"error": r.kind} if isinstance(r, DecodeError) else {"ok": r.type, "seq": r.seq})
        assert got == s["expect"], s["name"]


def test_split_feed_round_trip():
    c = KiloCodec()
    rnd = random.Random(1)
    frames = []
    for i in range(200):
        tok = rnd.randrange(65536)
        frames.append(Frame(P.MsgId.EVENT, i & 0xFF, P.Event(code=1, tick=tok).pack()))
    wire = b"".join(c.encode(*f) for f in frames)
    d = c.new_decoder()
    out = []
    i = 0
    while i < len(wire):
        n = rnd.randrange(1, 20)
        out += d.feed(wire[i:i + n])
        i += n
    assert out == frames


def test_messages_pack_errors_and_implied_counts():
    with pytest.raises(P.PayloadError):
        P.Event(tick=70000).pack()
    assert P.ImuRaw(tick=258, taken=1, samples=[P.ImuSample(accel_x=1, gyro_z=-1)]).pack() == bytes([2, 1, 1, 1, 1] + [0] * 9 + [255, 255])
    with pytest.raises(P.PayloadError):
        P.decode_payload(0x84, b"\x00")


def test_encode_limits():
    with pytest.raises(ValueError):
        KiloCodec().encode(1, 0, bytes(61))
    with pytest.raises(ValueError):
        KiloCodec().encode(256, 0, b"")
