"""Kilo's camera on the laptop: the mind's bytes into pixels and PNGs (kilo.camera), `kilo camera`
(kilo.cli_camera) and HostLink.camera_frame on a fake mind. Only generated patterns: no photo is in the
repository, and nothing may write one there. kernel/host/tests/test_camera.cpp tests the mind's side;
kernel/host/test.sh runs the command against kilo-mind-host's test pattern."""

from __future__ import annotations

import csv
import json
import struct
import zlib
from pathlib import Path
from typing import Any

import numpy as np
import pytest

from kilo import camera, cli, cli_camera
from kilo.cli_host import HOST_COMMANDS
from kilo.hostlink import HostError, HostLink, HostRefused
from kilo.protocol import kilo_protocol as P
from test_hostlink import FakeMind

W, H = 640, 480


def pack(px: np.ndarray) -> bytes:
    """What the mind does (kernel camera/camera.cpp pack)."""
    g = px.reshape(-1, 4).astype(np.uint16)
    low = g[:, 0] & 3 | (g[:, 1] & 3) << 2 | (g[:, 2] & 3) << 4 | (g[:, 3] & 3) << 6
    return np.column_stack([g >> 2, low]).astype(np.uint8).tobytes()


def bayer(rgb: tuple[int, int, int], width: int = W, height: int = H) -> np.ndarray:
    """One colour as the sensor sees it: even rows G B, odd rows R G."""
    px = np.empty((height, width), np.uint16)
    px[0::2, 0::2] = px[1::2, 1::2] = rgb[1]
    px[0::2, 1::2], px[1::2, 0::2] = rgb[2], rgb[0]
    return px


def test_unpack_is_the_inverse_of_the_minds_packing():
    # by hand: 0x3FF, 0, 1, 0x155 -> the high 8 bits, then the low 2 of each, the first pixel's lowest
    assert camera.unpack(bytes([0xFF, 0x00, 0x00, 0x55, 0b01_01_00_11]), 4, 1).tolist() == [[0x3FF, 0, 1, 0x155]]
    px = np.random.default_rng(1).integers(0, 1024, (H, W), np.uint16)
    assert (camera.unpack(pack(px), W, H) == px).all()
    with pytest.raises(ValueError, match="not a 640x480 frame"):
        camera.unpack(b"\0" * 5, W, H)


def test_colours_come_out_where_they_are():
    for rgb in ((1023, 0, 0), (0, 1023, 0), (0, 0, 1023), (700, 300, 100)):
        got = camera.demosaic(bayer(rgb, 16, 12))
        assert np.allclose(got, np.array(rgb, np.float32), atol=0.01), rgb  # to the very edge
    out = camera.to_rgb(bayer((1023, 0, 256), 16, 12))
    assert out.dtype == np.uint8 and out[5, 5].tolist() == [255, 0, round(255 * (256 / 1023) ** (1 / 2.2))]
    # a ramp stays a ramp: each pixel is its place's value, not a neighbour's
    ramp = np.zeros((12, 64), np.uint16)
    ramp[:] = np.arange(64) * 16
    got = camera.demosaic(ramp)[2:-2, 2:-2]
    assert np.allclose(got, (np.arange(64) * 16)[2:-2, None], atol=0.01)


def read_png(b: bytes) -> np.ndarray:
    assert b[:8] == b"\x89PNG\r\n\x1a\n"
    at, chunks = 8, {}
    while at < len(b):
        n, kind = struct.unpack(">I4s", b[at:at + 8])
        chunks[kind] = b[at + 8:at + 8 + n]
        assert struct.unpack(">I", b[at + 8 + n:at + 12 + n])[0] == zlib.crc32(kind + chunks[kind])
        at += 12 + n
    w, h, depth, colour = struct.unpack(">IIBB", chunks[b"IHDR"][:10])
    assert (depth, colour) == (8, 2) and list(chunks) == [b"IHDR", b"IDAT", b"IEND"]
    rows = np.frombuffer(zlib.decompress(chunks[b"IDAT"]), np.uint8).reshape(h, 1 + 3 * w)
    assert (rows[:, 0] == 0).all()
    return rows[:, 1:].reshape(h, w, 3)


def test_png_holds_the_picture(tmp_path):
    rgb = np.random.default_rng(2).integers(0, 256, (7, 9, 3), np.uint8)
    camera.write_png(tmp_path / "a" / "b.png", rgb)
    assert (read_png((tmp_path / "a" / "b.png").read_bytes()) == rgb).all()


def test_pictures_never_go_into_the_repository(tmp_path, monkeypatch):
    repo = Path(__file__).resolve().parents[2]
    assert camera.REPO == repo and (repo / "CLAUDE.md").exists()
    assert not camera.DEFAULT_DIR.resolve().is_relative_to(repo)
    with pytest.raises(ValueError, match="inside the repository"):
        camera.write_png(repo / "data" / "x.png", np.zeros((2, 2, 3), np.uint8))
    monkeypatch.chdir(repo / "tools")
    for argv in (["snap", "-o", "x.png"], ["stream", "--dir", "../data/cam"]):
        host = FakeHost()
        assert cli_camera.cmd_camera(args(*argv), host) == 1 and host.asked == []  # before anything is fetched
    assert not (repo / "tools" / "x.png").exists() and not (repo / "data" / "cam").exists()


# ---- the command ------------------------------------------------------------------------------

def args(*argv: str) -> Any:
    return cli.parse_args(["camera", *argv, "--host", "10.0.0.2"])


def status(state: str = "CAPTURING", error: str = "NONE") -> Any:
    st = P.HostCameraStatus(clock_ms=9000, seq=90, frame_ms=8980, first_ms=3100, frames=88, dropped=1, short_frames=1)
    st.now = P.NowCamera(state=P.CameraState[state], error=P.CameraError[error], sensor=0x5647,
                         format=P.CameraFormat.GBRG10P, fps=15, width=W, height=H)
    return st


class FakeHost:
    """HostLink's camera calls: a frame of one colour, a new seq each time, NOT_YET before each."""

    def __init__(self, result: int = P.CameraFetchResult.OK, refuse: int | None = None):
        self.asked: list[int] = []
        self.result, self.refuse, self.seq = result, refuse, 4

    def camera(self) -> Any:
        if self.refuse is not None:
            raise HostRefused(P.HostCameraReq.ID, self.refuse, "unknown type")
        st = status() if self.result == P.CameraFetchResult.OK else status("ABSENT", "NO_ANSWER")
        if self.result != P.CameraFetchResult.OK:
            st.now.format = st.now.sensor = 0
        return st

    def camera_frame(self, after: int = 0) -> Any:
        from kilo.hostlink import CameraFrame
        if self.refuse is not None:
            raise HostRefused(P.HostCameraFetch.ID, self.refuse, "unknown type")
        self.asked.append(after)
        if self.result != P.CameraFetchResult.OK:
            return CameraFrame(self.result)
        if len(self.asked) % 2:
            return CameraFrame(P.CameraFetchResult.NOT_YET)
        self.seq += 3
        return CameraFrame(0, P.CameraFormat.GBRG10P, W, H, self.seq, self.seq * 66667, pack(bayer((1023, 0, 0))))


def test_status(capsys):
    assert cli_camera.cmd_camera(args(), FakeHost()) == 0 and capsys.readouterr().out
    assert cli_camera.cmd_camera(args("status", "--json"), FakeHost()) == 0
    d = json.loads(capsys.readouterr().out)
    assert d["now"]["state"] == "capturing" and d["now"]["error"] == "none"
    assert (d["now"]["sensor"], d["now"]["format"], d["now"]["fps"]) == (0x5647, "GBRG10P", 15)
    assert (d["seq"], d["frames"], d["first_ms"], d["age_ms"]) == (90, 88, 3100, 20)
    line, frames, counts = cli_camera.status_lines(d)  # the words are made of it: every number is in its line
    assert all(str(d["now"][k]) in line for k in ("state", "width", "height", "format", "fps"))
    assert all(str(d[k]) in frames for k in ("frames", "seq", "age_ms"))
    assert all(str(d[k]) in counts for k in ("dropped", "short_frames", "rx_errors", "interrupts", "isr_max_us", "hold_max_us"))
    assert cli_camera.cmd_camera(args("status", "--json"), FakeHost(P.CameraFetchResult.NO_CAMERA)) == 0
    d = json.loads(capsys.readouterr().out)
    assert (d["now"]["state"], d["now"]["error"]) == ("absent", "no_answer")
    assert len(cli_camera.status_lines(d)) == 1 and cli_camera.ERROR_TEXT[P.CameraError.NO_ANSWER] in cli_camera.status_lines(d)[0]


def test_every_error_has_its_words():
    assert set(cli_camera.ERROR_TEXT) == set(P.CameraError)


def test_snap(tmp_path, monkeypatch):
    out = tmp_path / "one.png"
    assert cli_camera.cmd_camera(args("snap", "-o", str(out)), FakeHost()) == 0
    assert read_png(out.read_bytes())[100, 100].tolist() == [255, 0, 0]
    monkeypatch.setattr(camera, "DEFAULT_DIR", tmp_path / "logs")
    assert cli_camera.cmd_camera(args("snap"), FakeHost()) == 0
    assert len(list((tmp_path / "logs").glob("*-seq7.png"))) == 1


def test_stream(tmp_path):
    host = FakeHost()
    assert cli_camera.cmd_camera(args("stream", "--for", "0.6", "--fps", "10", "--dir", str(tmp_path / "s")), host) == 0
    rows = list(csv.DictReader(open(tmp_path / "s" / "index.csv", encoding="ascii")))
    assert 1 <= len(rows) <= 7
    assert [r["file"] for r in rows] == [f"{i + 1:06d}.png" for i in range(len(rows))]
    assert [int(r["seq"]) for r in rows] == [7 + 3 * i for i in range(len(rows))]
    assert int(rows[0]["t_us"]) == 7 * 66667
    assert sorted(p.name for p in (tmp_path / "s").iterdir()) == [r["file"] for r in rows] + ["index.csv"]
    assert host.asked[:3] == [0, 0, 7]  # the first: any; then each after the last seq
    assert cli_camera.cmd_camera(args("stream", "--fps", "0", "--dir", str(tmp_path / "t")), host) == 1


def test_no_camera_and_an_older_mind(tmp_path, capsys):
    out = tmp_path / "x.png"
    assert cli_camera.cmd_camera(args("snap", "-o", str(out)), FakeHost(P.CameraFetchResult.NO_CAMERA)) == 1
    assert not out.exists() and cli_camera.ERROR_TEXT[P.CameraError.NO_ANSWER] in capsys.readouterr().err
    for action in ("status", "snap", "stream"):
        old = FakeHost(refuse=P.HostResultCode.UNKNOWN_TYPE)
        argv = [action] + (["--dir", str(tmp_path / "old")] if action == "stream" else [])
        assert cli_camera.cmd_camera(args(*argv), old) == 1 and old.asked == []
        assert len(capsys.readouterr().err.splitlines()) == 1  # said in one line, no traceback


def test_kilo_camera_is_a_host_command():
    a = cli.parse_args(["camera", "stream", "--fps", "2", "--for", "5", "--host", "10.0.0.2"])
    assert (a.cmd, a.action, a.fps, a.seconds, a.host) == ("camera", "stream", 2.0, 5.0, "10.0.0.2")
    assert HOST_COMMANDS["camera"] is cli_camera.cmd_camera


# ---- HostLink -----------------------------------------------------------------------------------

class CameraMind(FakeMind):
    """The host channel's camera: the reply and the chunks as net/host_camera.cpp sends them."""
    cut = False  # stop in the middle of the frame

    def _handle(self, c: Any, seq: int, m: Any) -> None:
        if isinstance(m, P.HostCameraReq):
            self._send(c, status(), seq)
        elif isinstance(m, P.HostCameraFetch):
            if m.after >= 5:
                self._send(c, P.HostCameraFrame(result=P.CameraFetchResult.NOT_YET), seq)
                return
            data = pack(bayer((9, 500, 1000)))
            t_us = (3 << 32) + 77
            self._send(c, P.HostCameraData(seq=4, offset=0, data=b"\xee" * 230), 0)  # the end of one given up
            self._send(c, P.HostCameraFrame(result=0, format=1, width=W, height=H, seq=5, t_us_lo=t_us & 0xFFFFFFFF,
                                            t_us_hi=t_us >> 32, bytes=len(data)), seq)
            n = P.HOST_CAMERA_CHUNK_MAX
            for at in range(0, len(data) // 2 if self.cut else len(data), n):
                self._send(c, P.HostCameraData(seq=5, offset=at, data=data[at:at + n]), 0)
        else:
            super()._handle(c, seq, m)


def test_hostlink_puts_a_frame_together(host_key):
    mind = CameraMind([host_key.public])
    with HostLink.connect(mind.addr) as hl:
        assert hl.camera().seq == 90
        f = hl.camera_frame()
        assert (f.result, f.seq, f.t_us, f.width, f.height) == (0, 5, (3 << 32) + 77, W, H)
        assert (camera.unpack(f.data, f.width, f.height) == bayer((9, 500, 1000))).all()
        assert hl.camera_frame(after=5).result == P.CameraFetchResult.NOT_YET
        assert hl.camera_frame(after=1).data == f.data  # and again on the same connection
        mind.cut = True
        with pytest.raises(HostError, match="no data for 0.3 s"):
            hl.camera_frame(idle_timeout=0.3)
