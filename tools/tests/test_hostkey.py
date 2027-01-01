"""kilo.hostkey and `kilo key`: the laptop's key file (where it is, its modes,
never overwritten, refused when others can read it) and the public line and
fingerprint the mind's list and log use. Every key here is a throwaway in a
tmp dir; the user's ~/.config/kilo/host_key is never touched."""

from __future__ import annotations

import base64
import hashlib
import json
import os
import stat

import pytest

from kilo import cli, hostkey


def mode(p) -> int:
    return stat.S_IMODE(os.stat(p).st_mode)


def test_init_makes_a_private_key_file(tmp_path):
    p = tmp_path / "cfg" / "kilo" / "host_key"
    key, made = hostkey.init(p, "joe@test")
    assert made and p.exists() and mode(p) == 0o600 and mode(p.parent) == 0o700
    assert key.path == p and key.name == "joe@test" and len(key.private) == 32 and len(key.public) == 32
    text = p.read_text()
    assert "private-key " in text and base64.b64encode(key.public).decode() not in text  # only the private key
    assert key.private.hex() not in repr(key) and base64.b64encode(key.private).decode() not in repr(key)
    again = hostkey.load(p)
    assert again == key


def test_init_never_overwrites(tmp_path):
    p = tmp_path / "host_key"
    key, made = hostkey.init(p)
    before = p.read_bytes()
    key2, made2 = hostkey.init(p, "another-name")
    assert made and not made2 and key2.public == key.public and p.read_bytes() == before


def test_public_line_and_fingerprint(tmp_path):
    key, _ = hostkey.init(tmp_path / "k", "joe@rtb")
    field, name = key.line().split(" ")
    assert len(field) == 44 and base64.b64decode(field) == key.public and name == "joe@rtb"
    assert key.fingerprint == hashlib.blake2b(key.public).hexdigest()[:16] == hostkey.fingerprint(key.public)


def test_a_key_others_can_read_is_refused(tmp_path):
    p = tmp_path / "k"
    hostkey.init(p)
    for m in (0o640, 0o604, 0o644):
        os.chmod(p, m)
        with pytest.raises(hostkey.HostKeyUnsafe):
            hostkey.load(p)
    os.chmod(p, 0o400)
    hostkey.load(p)  # read-only for its owner is fine


def test_missing_and_broken_keys(tmp_path):
    with pytest.raises(hostkey.HostKeyMissing):
        hostkey.load(tmp_path / "none")
    bad = tmp_path / "bad"
    fd = os.open(bad, os.O_WRONLY | os.O_CREAT, 0o600)
    os.write(fd, b"private-key AAAA\n")
    os.close(fd)
    with pytest.raises(hostkey.HostKeyError):
        hostkey.load(bad)
    d = tmp_path / "adir"
    d.mkdir()
    with pytest.raises(hostkey.HostKeyUnsafe):
        hostkey.load(d)


def test_where_the_key_is(tmp_path, monkeypatch):
    monkeypatch.delenv("KILO_HOST_KEY", raising=False)
    monkeypatch.setenv("XDG_CONFIG_HOME", str(tmp_path / "xdg"))
    assert hostkey.key_path() == tmp_path / "xdg" / "kilo" / "host_key"
    monkeypatch.delenv("XDG_CONFIG_HOME")
    monkeypatch.setenv("HOME", str(tmp_path / "home"))
    assert hostkey.key_path() == tmp_path / "home" / ".config" / "kilo" / "host_key"
    monkeypatch.setenv("KILO_HOST_KEY", str(tmp_path / "env_key"))
    assert hostkey.key_path() == tmp_path / "env_key"
    assert hostkey.key_path(tmp_path / "flag_key") == tmp_path / "flag_key"


def key_of(capsys, *argv: str) -> tuple[int, dict]:
    code = cli.main([*argv, "--json"])
    return code, json.loads(capsys.readouterr().out)


def test_cli_key_init_and_show(tmp_path, capsys):
    p = tmp_path / "laptop" / "host_key"
    code, made = key_of(capsys, "--key", str(p), "key", "init", "--name", "joe@laptop")
    key = hostkey.load(p)
    whole = {"path": str(p), "fingerprint": key.fingerprint, "line": key.line(), "keys_file": hostkey.KEYS_FILE, "ok": True, "steps": []}
    assert code == 0 and made == {"made": True, **whole} and key.name == "joe@laptop"
    assert key_of(capsys, "key", "show", "--key", str(p)) == (0, {"made": False, **whole})  # --key after the command too
    assert key_of(capsys, "--key", str(p), "key", "init") == (0, {"made": False, **whole})  # there already, not changed
    code, none = key_of(capsys, "--key", str(tmp_path / "none"), "key", "show")
    assert code == 1 and not none["ok"] and [x["step"] for x in none["steps"]] == ["NO_KEY"]
    # without --json the line alone is on stdout: it is what `>> authorized_keys` takes
    assert cli.main(["key", "show", "--key", str(p)]) == 0 and capsys.readouterr().out == key.line() + "\n"


def test_cli_key_uses_the_environment(tmp_path, capsys, monkeypatch):
    p = tmp_path / "env" / "host_key"
    monkeypatch.setenv("KILO_HOST_KEY", str(p))
    code, made = key_of(capsys, "key", "init")
    assert code == 0 and p.exists() and made["line"] == hostkey.load(p).line()
