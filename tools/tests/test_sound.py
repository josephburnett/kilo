"""Kilo's sounds: the pack tool (kernel/tools/pack_sounds.py: WAVs into the
kernel's table, the size report, the budget) on synthetic tones written
here, and `kilo sound` (kilo.cli_sound) and the status line on a fake host
link. kernel/host/tests/test_sound.cpp tests the player and the renderer;
kernel/host/test.sh runs the CLI against kilo-mind-host."""

from __future__ import annotations

import argparse
import importlib.util
import json
import math
import re
import struct
import sys
import wave
from pathlib import Path

import pytest

from kilo import cli, cli_sound
from kilo.cli_host import HOST_COMMANDS, wants_host
from kilo.protocol import kilo_protocol as P

REPO = Path(__file__).resolve().parents[2]


def _load_pack():
    spec = importlib.util.spec_from_file_location("pack_sounds", REPO / "kernel" / "tools" / "pack_sounds.py")
    mod = importlib.util.module_from_spec(spec)
    sys.modules["pack_sounds"] = mod  # its dataclass looks itself up there
    spec.loader.exec_module(mod)
    return mod


pack = _load_pack()


def tone(path: Path, seconds: float = 0.2, rate: int = 22050, hz: float = 440, amp: float = 0.25,
         channels: int = 1, width: int = 2) -> Path:
    n = int(seconds * rate)
    with wave.open(str(path), "wb") as w:
        w.setnchannels(channels)
        w.setsampwidth(width)
        w.setframerate(rate)
        frames = bytearray()
        for i in range(n):
            v = amp * math.sin(2 * math.pi * hz * i / rate)
            for _ in range(channels):
                if width == 1:
                    frames.append(int(128 + v * 127))
                elif width == 2:
                    frames += struct.pack("<h", int(v * 32767))
                elif width == 3:
                    frames += int(v * 8388607).to_bytes(3, "little", signed=True)
                else:
                    frames += struct.pack("<i", int(v * 2147483647))
        w.writeframes(bytes(frames))
    return path


# ---- mu-law ---------------------------------------------------------------------------------
def test_ulaw_known_values_and_round_trip():
    # the kernel's table (sound.h kUlaw) at its ends
    assert pack.ulaw_decode(0xFF) == 0 and pack.ulaw_decode(0x7F) == 0
    assert pack.ulaw_decode(0x80) == 32124 and pack.ulaw_decode(0x00) == -32124
    assert pack.ulaw_encode(0) == 0xFF and pack.ulaw_encode(32767) == 0x80 and pack.ulaw_encode(-32768) == 0x00
    for s in range(-32768, 32768, 97):
        back = pack.ulaw_decode(pack.ulaw_encode(s))
        assert abs(back - s) <= abs(s) / 16 + 8, (s, back)
    # monotonic: a louder sample never encodes quieter
    vals = [pack.ulaw_decode(pack.ulaw_encode(s)) for s in range(-32768, 32768, 31)]
    assert all(b >= a for a, b in zip(vals, vals[1:]))


# ---- packing --------------------------------------------------------------------------------
def test_pack_a_directory(tmp_path):
    src = tmp_path / "sounds"
    src.mkdir()
    tone(src / "meow1.wav", 0.5)
    tone(src / "Meow2.WAV", 0.4, rate=44100, channels=2)  # upper case, 44.1 kHz stereo: mono 22050
    tone(src / "mew.wav", 0.25, rate=11025, width=1)  # 8-bit 11025 Hz: kept at its rate
    tone(src / "hiss.wav", 0.3, width=3)
    tone(src / "trill.wav", 0.3, width=4)
    (src / "SOURCES.md").write_text("where they came from\n")  # not a sound
    sounds = pack.pack_dir(src)
    by = {s.name: s for s in sounds}
    assert sorted(by) == ["hiss", "meow1", "meow2", "mew", "trill"]
    assert by["meow1"].rate == 22050 and len(by["meow1"].data) == int(0.5 * 22050)
    assert by["meow2"].rate == 22050 and abs(len(by["meow2"].data) - int(0.4 * 22050)) <= 1
    assert by["meow2"].source == "44100 Hz stereo 16-bit"
    assert by["mew"].rate == 11025 and by["mew"].source == "11025 Hz mono 8-bit"
    # normalised: the peak at -1 dBFS (the tones are at -12 dBFS: gain about 3.5)
    peak = max(abs(pack.ulaw_decode(b)) for b in by["meow1"].data) / 32768
    assert abs(20 * math.log10(peak) + 1) < 0.6 and 3.3 < by["meow1"].gain < 3.8
    out = tmp_path / "sounds.gen.cpp"
    assert pack.main([str(src), str(out)]) == 0
    text = out.read_text()
    assert 'const Sound kSounds[5] = {' in text and "const uint32_t kSoundCount = 5u;" in text
    assert '{"meow1", 22050u, 11025u, kData_meow1},' in text
    assert re.search(r"static const uint8_t kData_mew\[2756\] = \{", text)
    # unchanged: not rewritten (the build relinks only when the sounds change)
    mtime = out.stat().st_mtime_ns
    assert pack.main([str(src), str(out)]) == 0 and out.stat().st_mtime_ns == mtime


def packed(capsys, *argv: object) -> tuple[int, dict]:
    """The pack tool's --json: its exit status and its report."""
    code = pack.main([*map(str, argv), "--json"])
    return code, json.loads(capsys.readouterr().out)


def test_pack_nothing(tmp_path, capsys):
    out = tmp_path / "gen.cpp"
    code, d = packed(capsys, tmp_path / "missing", out, "--shown-as", "kernel/sounds")
    assert code == 0 and d == {"ok": True, "changed": True, "budget": pack.BUDGET, "bytes": 0, "sounds": []}
    text = out.read_text()
    assert "const uint32_t kSoundCount = 0u;" in text and "kSounds[1]" in text
    (tmp_path / "empty").mkdir()
    assert packed(capsys, tmp_path / "empty", out)[0] == 0


def test_the_report(tmp_path, capsys):
    src = tmp_path / "s"
    src.mkdir()
    tone(src / "purr.wav", 1.0)
    code, d = packed(capsys, src, tmp_path / "o.cpp")
    s, = d["sounds"]
    assert code == 0 and d["changed"] and d["bytes"] == 22050 and -13 < s["peak_db"] < -12
    assert (s["name"], s["seconds"], s["rate"], s["bytes"], s["source"]) == ("purr", 1.0, 22050, 22050, "22050 Hz mono 16-bit")
    code, again = packed(capsys, src, tmp_path / "o.cpp")
    assert code == 0 and again == {**d, "changed": False}


def test_over_the_budget_fails_and_says_what_is_largest(tmp_path, capsys):
    src = tmp_path / "s"
    src.mkdir()
    tone(src / "purr.wav", 2.0)
    tone(src / "mew.wav", 0.2)
    out = tmp_path / "o.cpp"
    code, d = packed(capsys, src, out, "--budget", "40000")
    assert code == 1 and (d["ok"], d["why"], d["budget"], d["bytes"], d["largest"]) == (False, "BUDGET", 40000, 48510, ["purr", "mew"])
    assert not out.exists()  # nothing half-written: the build stops


@pytest.mark.parametrize("name", ["Big-Meow.wav", "a_name_much_too_long.wav"])
def test_bad_names(tmp_path, capsys, name):
    src = tmp_path / "s"
    src.mkdir()
    tone(src / name)
    code, d = packed(capsys, src, tmp_path / "o.cpp")
    assert code == 1 and d["why"] == "NAME"


def test_bad_files(tmp_path, capsys):
    src = tmp_path / "s"
    src.mkdir()
    (src / "broken.wav").write_bytes(b"RIFF....WAVEfmt nonsense")
    assert packed(capsys, src, tmp_path / "o.cpp") == (1, {"ok": False, "why": "NOT_WAV"})
    (src / "broken.wav").unlink()
    tone(src / "slow.wav", rate=4000)
    assert packed(capsys, src, tmp_path / "o.cpp") == (1, {"ok": False, "why": "RATE", "rate": 4000})
    (src / "slow.wav").unlink()
    tone(src / "a.wav")
    tone(src / "A.WAV")
    assert packed(capsys, src, tmp_path / "o.cpp") == (1, {"ok": False, "why": "SAME_NAME"})


def test_no_normalise_keeps_the_level(tmp_path):
    src = tmp_path / "s"
    src.mkdir()
    tone(src / "quiet.wav", amp=0.01)
    s = pack.pack_dir(src, normalise=False)[0]
    assert s.gain == 1.0
    loud = pack.pack_dir(src)[0]
    assert loud.gain == pack.GAIN_MAX  # at most 4x: a quiet recording's noise stays quiet


# ---- kilo sound on a fake host link ---------------------------------------------------------
class FakeHost:
    def __init__(self, names=("hiss", "meow1", "meow2", "purr")):
        self.names = list(names)
        self.on, self.volume, self.last = 1, 70, b""
        self.calls = []

    def sound(self, op=0, volume=0, name=""):
        self.calls.append((op, volume, name))
        result = P.SoundResult.OK
        if op == P.SoundOp.ON:
            self.on = 1
        elif op == P.SoundOp.OFF:
            self.on = 0
        elif op == P.SoundOp.VOLUME:
            self.volume = volume
        elif op == P.SoundOp.PLAY:
            if not self.on:
                result = P.SoundResult.OFF
            elif name in self.names or any(n.rstrip("0123456789") == name for n in self.names):
                result, self.last = P.SoundResult.QUEUED, name.encode()
            else:
                result = P.SoundResult.UNKNOWN
        return P.HostSoundStatus(result=result, enabled=self.on, volume=self.volume, sounds=len(self.names),
                                 state=P.SoundState.IDLE, played=3, requests=5, unknown=1, dropped=1, late=0,
                                 callback_max_us=41, last=self.last)

    def sound_list(self):
        return [P.HostSoundInfo(index=i, count=len(self.names), rate=22050, samples=11025 * (i + 1),
                                name=n.encode()) for i, n in enumerate(self.names)]


def ns(**kw):
    d = {"action": "status", "value": None, "json": False}
    d.update(kw)
    return argparse.Namespace(**d)


def test_cli_sound_actions(capsys):
    h = FakeHost()

    def does(code: int, **kw) -> dict:
        assert cli_sound.cmd_sound(ns(json=True, **kw), h) == code
        return json.loads(capsys.readouterr().out)

    st = does(0)
    assert (st["enabled"], st["volume"], st["sounds"], st["state"], st["last"], st["result"]) == (1, 70, 4, "idle", "", "ok")
    assert (st["played"], st["requests"], st["unknown"], st["dropped"], st["late"], st["callback_max_us"]) == (3, 5, 1, 1, 0, 41)
    assert does(0, action="play", value="Meow")["result"] == "queued" and h.calls[-1] == (P.SoundOp.PLAY, 0, "meow")
    assert does(1, action="play", value="bark")["result"] == "unknown"
    assert does(0, action="off")["enabled"] == 0
    assert does(1, action="play", value="purr")["result"] == "off"
    assert does(0, action="on")["enabled"] == 1
    assert does(0, action="volume", value="35")["volume"] == 35 and h.calls[-1] == (P.SoundOp.VOLUME, 35, "")
    asked = len(h.calls)
    for value in ("101", "-1", "loud", None):
        assert does(1, action="volume", value=value)["steps"][0]["step"] == "BAD_VOLUME"
    assert does(1, action="play")["steps"][0]["step"] == "NO_NAME"
    assert does(1, action="play", value="x" * 16)["steps"][0]["step"] == "LONG_NAME"
    assert len(h.calls) == asked  # nothing of these reached him


def test_cli_sound_list(capsys):
    assert cli_sound.cmd_sound(ns(action="list", json=True), FakeHost()) == 0
    rows = json.loads(capsys.readouterr().out)
    assert len(rows) == 4 and rows[1] == {"name": "meow1", "rate": 22050, "samples": 22050, "seconds": 1.0}
    assert cli_sound.cmd_sound(ns(action="list", json=True), FakeHost(names=())) == 0
    assert json.loads(capsys.readouterr().out) == []


def test_kilo_sound_is_a_host_command():
    a = cli.parse_args(["sound", "play", "meow", "--host", "10.0.0.2"])
    assert (a.cmd, a.action, a.value, a.host) == ("sound", "play", "meow", "10.0.0.2")
    assert HOST_COMMANDS["sound"] is cli_sound.cmd_sound
    assert wants_host(cli.parse_args(["sound"]))  # finds kilo.local without --host
    assert cli.parse_args(["sound", "volume", "50"]).value == "50"
