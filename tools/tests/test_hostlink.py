"""kilo.hostlink and kilo.cli_host against a fake mind: a TCP server speaking
the host channel (protocol/wire.toml [host_messages]) with the generated
dataclasses and framing, the way kernel/mind/net/host_server.cpp does, over
the secure layer (the hello, Noise KN, records: tests/noise_mind.py, built
from noiseprotocol as the mind's end).
The real server is tested in kernel/host/tests/test_host.cpp, and both
together (with the virtual body) in kernel/host/test.sh."""

from __future__ import annotations

import json
import socket
import threading
import time
import zlib
from typing import Any

import pytest

from kilo import cli, cli_host, hostkey
from kilo.hostlink import (HostError, HostKeyProblem, HostKeyRefused, HostLink, HostRefused,
                           parse_address)
from kilo.kernel_image import check_kernel, has_marker
from kilo.protocol import kilo_link_codec as C
from kilo.protocol import kilo_protocol as P
from noise_mind import Responder


class FakeMind:
    """One-connection-at-a-time host channel server. Records what it got."""

    def __init__(self, keys: list[bytes]) -> None:
        self.keys = keys  # the laptops' public keys this mind knows
        self.hello_status = P.HostHelloStatus.OK  # another status: refuse every hello so
        self.forge_on: int | None = None  # answer this type with a record that does not authenticate
        self._resp: dict[socket.socket, Responder] = {}
        self.srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.srv.bind(("127.0.0.1", 0))
        self.srv.listen(4)
        self.addr = f"127.0.0.1:{self.srv.getsockname()[1]}"
        self.got: list[Any] = []
        self.controller = False
        self.garbage_on: int | None = None  # reply to this type with bytes out of step
        self.shows_records = True  # LOG_SUB 2 (an older build refuses it)
        self.reboot_closes = True  # after REBOOT's OK, close the connection (kilo-mind-host exiting)
        # UPDATE_*: the image as received, and how the fake answers COMMIT.
        self.update_store = True       # False: no kernel store (kilo-mind-host without --card)
        self.update_fail: int | None = None  # an UPDATE_ERROR the write ends in (after CHECKING)
        self.update_stays_down = False  # after DONE, stop listening (the mind never comes back)
        self.update_begin: Any = None
        self.update_refuses: tuple[int, bytes] | None = None  # UPDATE_BEGIN's RESULT
        self.lying: list[Any] = [P.HostLying(lying=1)]  # LIE_DOWN's answers, the last again and again; empty: an older build
        self.mode = P.Mode.IDLE  # the board's, in STATUS
        self.update_data = bytearray()
        self.params = {i: p.default for i, p in P.PARAMS.items()}  # the body's values (PARAM_GET)
        self.fw_build = 0x45524F43  # the body's HELLO.fw_build in STATUS
        self._conns: list[socket.socket] = []
        threading.Thread(target=self._accept, daemon=True).start()

    def _accept(self) -> None:
        while True:
            try:
                c, _ = self.srv.accept()
            except OSError:
                return
            self._conns.append(c)
            threading.Thread(target=self._serve, args=(c,), daemon=True).start()

    def _send(self, c: socket.socket, msg: Any, seq: int) -> None:
        self._resp[c].send(C.encode_host_message(msg, seq))

    def _serve(self, c: socket.socket) -> None:
        dec = C.HostStreamDecoder()
        r = self._resp[c] = Responder(c, self.keys)
        try:
            if not r.handshake(self.hello_status):
                c.close()
                return
            while True:
                data = r.recv()
                if data is None:
                    return
                for f in dec.feed(data):
                    msg = P.decode_host_payload(f.type, f.payload)
                    self.got.append(msg)
                    self._handle(c, f.seq, msg)
        except OSError:
            return

    def _ok(self, c: socket.socket, seq: int, msg: Any, code: int = 0, text: bytes = b"") -> None:
        self._send(c, P.HostResult(request=msg.ID, code=code, text=text), seq)

    def _handle(self, c: socket.socket, seq: int, m: Any) -> None:
        if self.garbage_on == m.ID:
            self._resp[c].send(b"\x01\x00\xff")  # a good record, but a frame of len 1: out of step
            return
        if self.forge_on == m.ID:
            self._resp[c].send_forged()
            return
        if isinstance(m, P.HostStatusReq):
            st = P.HostStatus(host_version=P.HOST_VERSION, mind_build=0x1E1405F0, uptime_ms=4321,
                              state=int(P.HostState.LINK_CONNECTED | P.HostState.BODY_ALIVE | P.HostState.HAS_HELLO
                                        | P.HostState.HAS_TELEMETRY), clients=1, proto_ok=1, telemetry_age_ms=8,
                              telemetry_count=100)
            st.hello.proto_major, st.hello.fw_build = 2, self.fw_build
            st.telemetry.mode, st.telemetry.batt_mv, st.telemetry.pitch = int(self.mode), 7400, -32
            st.link.frames_rx = 120
            self._send(c, st, seq)
        elif isinstance(m, P.HostControl):
            self.controller = bool(m.take)
            self._ok(c, seq, m)
        elif isinstance(m, P.HostPosture):
            self._ok(c, seq, m, 0 if self.controller else int(P.HostResultCode.NOT_CONTROLLER), b"take control first")
        elif isinstance(m, P.HostTelemSub):
            self._ok(c, seq, m)
            for i in range(3):
                t = P.HostTelem(uptime_ms=i, state=int(P.HostState.HAS_TELEMETRY), telemetry_count=i)
                t.telemetry.mode, t.telemetry.tick = int(P.Mode.LIMP), 10 + i
                self._send(c, t, i)
        elif isinstance(m, P.HostLogSub):
            if m.enable == 2 and not self.shows_records:
                return self._ok(c, seq, m, int(P.HostResultCode.BAD_ARG), b"enable 0..1, min_level 0..3")
            self._ok(c, seq, m)
            if m.enable == 2:
                self._send(c, P.HostLogRecord(kind=int(P.WalkRecord.START), data=P.RecStart(walk_format=31).pack()), 0)
            for i in range(m.tail):
                self._send(c, P.HostLogLine(seq=i, t_ms=1000 * i + 5, level=1, text=f"line {i}".encode()), i)
        elif isinstance(m, P.HostTrick):
            from kilo.cli import TRICK_NAMES
            if bytes(m.name).decode() in TRICK_NAMES:
                self._ok(c, seq, m, 0, b"asked")
            else:
                self._ok(c, seq, m, int(P.HostResultCode.BAD_ARG), b"no such trick")
        elif isinstance(m, P.HostReboot):
            if not self.controller:
                self._ok(c, seq, m, int(P.HostResultCode.NOT_CONTROLLER), b"take control first")
                return
            self._ok(c, seq, m, 0, b"rebooting")
            if self.reboot_closes:
                c.shutdown(socket.SHUT_RDWR)
        elif isinstance(m, P.HostLieDown):
            if not self.lying:
                return self._ok(c, seq, m, int(P.HostResultCode.UNKNOWN_TYPE), b"unknown type")
            self._send(c, self.lying.pop(0) if len(self.lying) > 1 else self.lying[0], seq)
        elif isinstance(m, P.HostUpdateBegin):
            if not self.update_store:
                self._ok(c, seq, m, int(P.HostResultCode.UNSUPPORTED), b"no kernel store (kilo-mind-host: --card DIR)")
                return
            if self.update_refuses is not None:
                return self._ok(c, seq, m, *self.update_refuses)
            self.update_begin, self.update_data = m, bytearray()
            self._ok(c, seq, m)
        elif isinstance(m, P.HostUpdateData):
            if m.offset == len(self.update_data):
                self.update_data += m.data
        elif isinstance(m, P.HostUpdateCommit):
            self._update_commit(c, seq, m)
        elif isinstance(m, P.HostParamGet):
            self._param(c, seq, m)
        elif m.KIND == P.Kind.COMMAND:
            self._ok(c, seq, m, int(P.HostResultCode.UNSUPPORTED))

    def _param(self, c: socket.socket, seq: int, m: Any) -> None:
        """PARAM_GET as kernel/mind/net/host_body.cpp answers them."""
        p = P.PARAMS.get(m.id)
        if p is None:
            self._ok(c, seq, m, int(P.HostResultCode.BAD_ARG), f"the body has no param id {m.id}".encode())
            return
        self._send(c, P.HostParamValue(id=p.id, value=self.params[p.id], min=p.min, max=p.max, default=p.default), seq)

    def _update_commit(self, c: socket.socket, seq: int, m: Any) -> None:
        b, data = self.update_begin, bytes(self.update_data)
        n = len(data)

        def status(phase: Any, error: int = 0, done: int = 0, card: int = 0) -> Any:
            return P.HostUpdateStatus(phase=int(phase), error=error, received=n, image_size=b.image_size, done=done,
                                      crc32=zlib.crc32(data), card_crc32=card)

        error = 0
        if n < b.image_size:
            error = P.UpdateError.SHORT
        elif zlib.crc32(data) != b.crc32:
            error = P.UpdateError.CRC_MISMATCH
        elif not b.flags & P.UpdateFlags.FORCE and not has_marker(data):
            error = P.UpdateError.NOT_A_KERNEL
        if error:  # as HostServer: the FAILED status first, then RESULT IMAGE_BAD
            self._send(c, status(P.UpdatePhase.FAILED, int(error)), 0)
            self._ok(c, seq, m, int(P.HostResultCode.IMAGE_BAD), f"{P.UpdateError(error).name}: test".encode())
            return
        self._ok(c, seq, m)
        self._send(c, status(P.UpdatePhase.CHECKING), 1)
        for k, done in enumerate(range(0, n + 1, max(1, n // 4))):
            self._send(c, status(P.UpdatePhase.WRITING, done=done), 2 + k)
            if self.update_fail == P.UpdateError.WRITE_FAILED and done > 0:
                self._send(c, status(P.UpdatePhase.FAILED, int(self.update_fail), done=done), 20)
                return
        self._send(c, status(P.UpdatePhase.VERIFYING, done=n), 30)
        self._send(c, status(P.UpdatePhase.INSTALLING, done=n, card=zlib.crc32(data)), 31)
        self._send(c, status(P.UpdatePhase.DONE, done=n, card=zlib.crc32(data)), 32)
        if self.update_stays_down:  # stop listening (shutdown: a blocked accept() keeps a closed socket open)
            self.srv.shutdown(socket.SHUT_RDWR)
            self.srv.close()
        c.shutdown(socket.SHUT_RDWR)  # it reboots (kilo-mind-host: exits 3)

    def names(self) -> list[str]:
        return [m.NAME for m in self.got]

    def close(self) -> None:
        self.srv.close()
        for c in self._conns:
            try:
                c.close()
            except OSError:
                pass


@pytest.fixture
def mind(host_key):
    m = FakeMind([host_key.public])
    yield m
    m.close()


def wait_until(pred, timeout: float = 2.0) -> bool:
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if pred():
            return True
        time.sleep(0.01)
    return pred()


def test_parse_address():
    assert parse_address("169.254.75.73") == ("169.254.75.73", P.HOST_PORT) == ("169.254.75.73", 5300)
    assert parse_address("127.0.0.1:41000") == ("127.0.0.1", 41000)
    for bad in ("1.2.3.4:", ":80", "1.2.3.4:x", "1.2.3.4:70000"):
        with pytest.raises(ValueError):
            parse_address(bad)


def test_status_command_and_refusal(mind):
    with HostLink.connect(mind.addr) as hl:
        st = hl.status()
        assert isinstance(st, P.HostStatus) and st.mind_build == 0x1E1405F0 and st.hello.fw_build == 0x45524F43
        with pytest.raises(HostRefused) as ei:
            hl.command(P.HostPosture(posture=int(P.Posture.STAND)))
        assert ei.value.code_name == "NOT_CONTROLLER" and "take control first" in str(ei.value)
        hl.take_control(keepalive=False)
        assert hl.command(P.HostPosture(posture=int(P.Posture.STAND))).code == 0
        with pytest.raises(HostRefused, match="REC_SAVE: UNSUPPORTED"):
            hl.command(P.HostRecSave(mode=1))
        with pytest.raises(ValueError):
            hl.request(P.HostKeepalive())  # a stream, not a command


def test_streams(mind):
    with HostLink.connect(mind.addr) as hl:
        telem, lines = [], []
        hl.subscribe_telem(10, telem.append)
        hl.subscribe_log(lines.append, tail=4)
        assert wait_until(lambda: len(telem) == 3 and len(lines) == 4)
        assert [t.telemetry.tick for t in telem] == [10, 11, 12]
        assert [ln.text for ln in lines] == [b"line 0", b"line 1", b"line 2", b"line 3"]
    sub = next(m for m in mind.got if isinstance(m, P.HostTelemSub))
    assert sub.hz == 10


def test_the_records_shown_live(mind):
    """An older mind refuses to send them: its lines alone then, and the caller is told."""
    with HostLink.connect(mind.addr) as hl:
        lines, records = [], []
        assert hl.subscribe_log(lines.append, tail=1, records=records.append)
        assert wait_until(lambda: len(lines) == 1 and len(records) == 1) and records[0].kind == P.WalkRecord.START
        mind.shows_records = False
        assert not hl.subscribe_log(lines.append, tail=2, records=records.append)
        assert wait_until(lambda: len(lines) == 3) and len(records) == 1
    assert [m.enable for m in mind.got if isinstance(m, P.HostLogSub)] == [2, 2, 1]


def test_keepalive_while_in_control(mind, monkeypatch):
    monkeypatch.setattr(P, "HOST_KEEPALIVE_SEND_MS", 20)
    with HostLink.connect(mind.addr) as hl:
        hl.take_control(keepalive=True)
        assert wait_until(lambda: mind.names().count("KEEPALIVE") >= 3)
    ctl = next(m for m in mind.got if isinstance(m, P.HostControl))
    assert (ctl.take, ctl.keepalive) == (1, 1)


def test_out_of_step_closes_and_fails_the_request(mind):
    mind.garbage_on = P.HostMsgId.STATUS_REQ
    hl = HostLink.connect(mind.addr)
    with pytest.raises(HostError, match="out of step"):
        hl.status()
    assert hl.closed
    hl.close()


def test_connect_refused():
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()
    with pytest.raises(HostError, match="cannot reach the mind"):
        HostLink.connect(f"127.0.0.1:{port}", timeout=1.0)


# ---- the CLI over --host ----------------------------------------------------------------
def test_trick_over_the_host_channel(mind, capsys):
    """TRICK (the original firmware's tricks): any client; RESULT OK "asked", BAD_ARG unknown."""
    with HostLink.connect(mind.addr) as hl:
        assert hl.trick("push_up") == "asked"
        with pytest.raises(HostRefused) as ei:
            hl.trick("moonwalk")
        assert ei.value.code_name == "BAD_ARG"
    got = [m for m in mind.got if isinstance(m, P.HostTrick)]
    assert [bytes(m.name) for m in got] == [b"push_up", b"moonwalk"]
    assert cli.main(["trick", "hi", "--host", mind.addr]) == 0
    assert cli.main(["trick", "moonwalk", "--host", mind.addr]) == 1
    assert [bytes(m.name) for m in mind.got if isinstance(m, P.HostTrick)][2:] == [b"hi", b"moonwalk"]


def test_params_over_the_host_channel(mind):
    """PARAM_GET: any client, the body's value and range."""
    with HostLink.connect(mind.addr) as hl:
        v = hl.param_get(P.ParamId.WD_STOP_MS)
        assert (v.id, v.value, v.min, v.max, v.default) == (0, 500, 100, 5000, 500)
        with pytest.raises(HostRefused) as ei:
            hl.param_get(40)
        assert ei.value.code_name == "BAD_ARG"


def test_cli_param(mind, capsys):
    assert cli.main(["param", "--host", mind.addr]) == 0  # list: every param, the body's values
    out = capsys.readouterr().out
    assert len([ln for ln in out.splitlines() if ln[2:].split()[0] in P.PARAMS_BY_NAME]) == len(P.PARAMS)
    assert cli.main(["param", "--host", mind.addr, "--json"]) == 0
    assert {v["name"]: v["model"] for v in json.loads(capsys.readouterr().out)} == \
        {n: bool(p.model) for n, p in P.PARAMS_BY_NAME.items()}
    assert cli.main(["param", "get", "slew_max_a16", "--host", mind.addr, "--json"]) == 0
    d = json.loads(capsys.readouterr().out)
    assert d == {"id": 5, "name": "SLEW_MAX_A16", "value": 160, "default": 160, "min": 16, "max": 800,
                 "unit": "a16/tick", "model": True}
    # a board built from another spec shows
    mind.params[P.ParamId.LEG_L1_MM] = 46
    assert cli.main(["param", "get", "13", "--host", mind.addr, "--json"]) == 0
    d = json.loads(capsys.readouterr().out)
    assert (d["name"], d["value"], d["default"]) == ("LEG_L1_MM", 46, P.PARAMS[P.ParamId.LEG_L1_MM].default)
    n = len(mind.got)
    assert cli.main(["param", "get", "NO_SUCH", "--host", mind.addr]) == 1
    assert mind.got[n:] == []  # refused here, before any request


def test_cli_status(mind, capsys):

    assert cli.main(["--host", mind.addr, "status"]) == 0
    assert capsys.readouterr().out
    assert cli.main(["status", "--host", mind.addr, "--json"]) == 0
    d = json.loads(capsys.readouterr().out)
    assert d["mind_build"] == "1e1405f0" and d["telemetry"]["batt_mv"] == 7400 and "BODY_ALIVE" in d["state"]
    assert d["hello"]["fw_build"] == "45524f43" and d["telemetry"]["mode"] == P.Mode.IDLE and d["link"]["frames_rx"] == 120
    assert d["last_event"] is None


def test_cli_posture_holds_then_releases(mind):
    assert cli.main(["--host", mind.addr, "posture", "limp", "--for", "0.3"]) == 0
    ctl = [m for m in mind.got if isinstance(m, P.HostControl)]
    pos = [m for m in mind.got if isinstance(m, P.HostPosture)]
    assert [(c.take, c.keepalive) for c in ctl] == [(1, 1), (0, 0)]
    assert pos[0].posture == P.Posture.LIMP


def test_cli_local_commands_refuse_host(mind):
    assert cli.main(["--host", mind.addr, "key", "show"]) == 1
    assert mind.got == []  # refused here, before any request reached the mind


def test_cli_monitor_and_log(mind, capsys):
    assert cli.main(["--host", mind.addr, "monitor", "--json", "--duration", "0.3", "--rate", "5"]) == 0
    recs = [json.loads(x) for x in capsys.readouterr().out.splitlines()]
    assert [r["tick"] for r in recs] == [10, 11, 12] and recs[0]["mode"] == "LIMP"
    assert cli.main(["log", "--host", mind.addr, "--lines", "2", "--duration", "0.3"]) == 0
    out = capsys.readouterr().out.splitlines()
    assert out == ["     0.005 I line 0", "     1.005 I line 1"]
    assert cli.main(["--host", mind.addr, "log", "-n", "1", "--duration", "0.2"]) == 0
    assert capsys.readouterr().out.splitlines() == ["     0.005 I line 0"]


def test_reboot(mind):
    with HostLink.connect(mind.addr) as hl:
        with pytest.raises(HostRefused, match="REBOOT: NOT_CONTROLLER"):
            hl.reboot()
        assert not hl.closed
        hl.take_control(keepalive=False)
        assert hl.reboot().code == P.HostResultCode.OK
        assert hl.wait_closed(2.0) and hl.closed


def test_cli_reboot(mind):
    assert cli.main(["reboot", "--host", mind.addr]) == 0
    ctl = next(m for m in mind.got if isinstance(m, P.HostControl))
    assert (ctl.take, ctl.keepalive) == (1, 0) and mind.names() == ["MAINTENANCE", "CONTROL", "REBOOT"]
    assert cli.main(["--host", mind.addr, "reboot"]) == 0  # --host before the command too


def test_cli_reboot_without_a_close_is_still_done(mind, monkeypatch):
    # A Pi that reboots sends no FIN: the OK is the answer.
    from kilo import cli_host

    monkeypatch.setattr(cli_host, "REBOOT_CLOSE_WAIT_S", 0.1)
    mind.reboot_closes = False
    assert cli.main(["reboot", "--host", mind.addr]) == 0
    assert mind.names()[-1] == "REBOOT"


def test_cli_reboot_needs_host(capsys):
    assert cli.main(["reboot"]) == 1
    assert "needs --host" in capsys.readouterr().err


def test_cli_host_unreachable(capsys):
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()
    assert cli.main(["--timeout", "1", "--host", f"127.0.0.1:{port}", "status", "--json"]) == 1
    assert [s["step"] for s in json.loads(capsys.readouterr().out)["steps"]] == ["NO_CONNECTION"]


# ---- kernel updates (UPDATE_*) ----------------------------------------------------------
MARKER = P.HOST_UPDATE_MARKER.encode()


def kernel_bytes(n: int = 1000, marker: bool = True, key: bool = True) -> bytes:
    """A fake mind kernel: the marker, and this laptop's public key built in
    (as kernel/keys/gen_keys.py puts the authorized keys into a real one)."""
    body = bytes((i * 7) % 251 for i in range(n))
    if marker:
        body = body[:400] + MARKER + body[400 + len(MARKER):]
    if marker and key:
        pub = hostkey.load().public
        body = body[:600] + pub + body[600 + len(pub):]
    return body


def test_has_marker():
    assert has_marker(kernel_bytes()) and not has_marker(kernel_bytes(marker=False))
    assert P.HOST_UPDATE_MARKER == "KILO-MIND-KERNEL-1"
    assert not has_marker(MARKER[:-1])


def test_update(mind):
    img = kernel_bytes(1000)
    seen: list[Any] = []
    with HostLink.connect(mind.addr) as hl:
        st = hl.update(img, progress=seen.append)
        assert st.phase == P.UpdatePhase.DONE and st.card_crc32 == zlib.crc32(img)
        assert hl.wait_closed(2.0)
    assert bytes(mind.update_data) == img
    b = mind.update_begin
    assert (b.image_size, b.crc32, b.flags) == (1000, zlib.crc32(img), 0)
    data = [m for m in mind.got if isinstance(m, P.HostUpdateData)]
    assert len(data) == 5 and all(len(m.data) <= P.HOST_UPDATE_CHUNK_MAX for m in data)
    assert mind.names()[:2] == ["CONTROL", "UPDATE_BEGIN"] and mind.names()[-1] == "UPDATE_COMMIT"
    phases = [P.UpdatePhase(x.phase).name for x in seen]
    assert phases[0] == "CHECKING" and phases[-1] == "DONE" and "WRITING" in phases and "VERIFYING" in phases


def test_update_refused(mind):
    seen: list[Any] = []
    with HostLink.connect(mind.addr) as hl:
        with pytest.raises(HostRefused) as ei:
            hl.update(kernel_bytes(marker=False), progress=seen.append)
        assert ei.value.code_name == "IMAGE_BAD" and "NOT_A_KERNEL" in ei.value.text
        assert seen and seen[-1].phase == P.UpdatePhase.FAILED and seen[-1].error == P.UpdateError.NOT_A_KERNEL
        mind.update_store = False
        with pytest.raises(HostRefused, match="UPDATE_BEGIN: UNSUPPORTED"):
            hl.update(kernel_bytes())
    with HostLink.connect(mind.addr) as hl:  # FORCE: no marker needed
        mind.update_store = True
        assert hl.update(kernel_bytes(marker=False), force=True).phase == P.UpdatePhase.DONE
    assert mind.update_begin.flags == int(P.UpdateFlags.FORCE)


def update(capsys, mind, *argv: object) -> tuple[int, dict]:
    """kilo update --host --no-body --json: its exit status, and its steps by their code (the last of each)."""
    code = cli.main(["update", "--host", mind.addr, "--no-body", *map(str, argv), "--json"])
    d = json.loads(capsys.readouterr().out)
    assert d["ok"] == (code == 0)
    return code, {s["step"]: s for s in d["steps"]}


def test_cli_update(mind, tmp_path, capsys):
    img = tmp_path / "kernel7.img"
    img.write_bytes(kernel_bytes(3000))
    code, did = update(capsys, mind, "--kernel", img, "--wait", "5")
    assert code == 0 and bytes(mind.update_data) == img.read_bytes()
    assert did["DONE"]["bytes"] == 3000 and did["DONE"]["crc32"] == did["SENDING"]["crc32"] == zlib.crc32(img.read_bytes())
    assert [k for k in did if k in ("BEFORE", "SENDING", "DONE", "BACK")] == ["BEFORE", "SENDING", "DONE", "BACK"]
    asked = mind.names()
    assert "STATUS_REQ" in asked[asked.index("UPDATE_COMMIT"):]  # it looked at the mind that came back
    n = len(asked)
    code, did = update(capsys, mind, "--kernel", img, "--wait", "0")
    assert code == 0 and "NOT_WAITING" in did and "BACK" not in did
    asked = mind.names()[n:]
    assert asked[-1] == "UPDATE_COMMIT"  # --wait 0: it did not


def test_cli_update_refuses_locally(mind, tmp_path, capsys):
    loader = tmp_path / "loader.img"
    loader.write_bytes(kernel_bytes(2000, marker=False))
    code, did = update(capsys, mind, "--kernel", loader)
    errors, _ = check_kernel(loader.read_bytes(), loader, False, hostkey.load())
    assert code == 1 and list(did) == ["NOT_READY"] and len(errors) == 1 and errors[0] in did["NOT_READY"]["why"]  # the check's own
    empty = tmp_path / "empty.img"
    empty.write_bytes(b"")
    for bad in (empty, tmp_path / "missing.img"):
        code, did = update(capsys, mind, "--kernel", bad)
        assert code == 1 and list(did) == ["NOT_READY"]
    assert mind.got == []  # nothing reached the mind
    assert cli.main(["update", "--host", mind.addr, "--no-body", "--kernel", str(loader), "--force", "--wait", "0", "--json"]) == 0
    said = json.loads(capsys.readouterr().out)["steps"]
    assert bytes(mind.update_data) == loader.read_bytes() and mind.update_begin.flags == int(P.UpdateFlags.FORCE)
    _, warnings = check_kernel(loader.read_bytes(), loader, True, hostkey.load())
    assert warnings and [s["why"] for s in said if s["step"] == "WARNING"] == warnings


def test_cli_update_failures(mind, tmp_path, capsys):
    img = tmp_path / "kernel7.img"
    img.write_bytes(kernel_bytes(3000))
    mind.update_fail = int(P.UpdateError.WRITE_FAILED)
    code, did = update(capsys, mind, "--kernel", img)
    assert code == 1 and "WRITE_FAILED" in (did.get("FAILED") or did.get("IMAGE_REFUSED") or did["REFUSED"])["why"] and "DONE" not in did
    mind.update_fail = None
    mind.update_store = False
    code, did = update(capsys, mind, "--kernel", img)
    assert code == 1 and did["REFUSED"]["why"] == "UNSUPPORTED"  # (enum host_result_code)


def test_cli_update_lays_him_down_first(mind, tmp_path, capsys):
    img = tmp_path / "kernel7.img"
    img.write_bytes(kernel_bytes(1000))

    def run(*argv):
        mind.got.clear()
        code, did = update(capsys, mind, "--kernel", img, "--wait", "0", *argv)
        return code, did, [m for m in mind.got if isinstance(m, (P.HostLieDown, P.HostUpdateBegin))]

    moves = P.HostLying(mover=int(P.Activity.POSTURE_MOVE))
    mind.lying = [moves, moves, P.HostLying(lying=1)]
    code, did, asked = run()
    assert code == 0 and "LIES_DOWN" in did and did["LYING"]["limp"] is False
    assert [getattr(m, "mode", None) for m in asked] == [1, 2, 2, None]  # laid down, waited for, then the image
    assert asked[-1].flags == 0
    # he cannot be: why, and nothing is sent, --force (the image's checks) or not
    for why in (P.KeyReason.FALLEN, P.KeyReason.FROZEN):
        mind.lying = [P.HostLying(why=int(why))]
        for force in ((), ("--force",)):
            code, did, asked = run(*force)
            assert code == 1 and did["NOT_LAID_DOWN"]["why"] == why.name and len(asked) == 1
    # no board heard: said, and sent for one never heard or lost as he lay; for one lost while he was up not
    for lies in (P.Lies.NOT_HEARD, P.Lies.LOST_LYING):
        mind.lying = [P.HostLying(lying=int(lies))]
        code, did, asked = run()
        assert code == 0 and did["NO_BOARD"]["lies"] == lies.name and "LYING" not in did and asked[-1].flags == 0
    mind.lying = [P.HostLying(lying=int(P.Lies.LOST_UP), why=int(P.KeyReason.NO_BODY))]
    code, did, asked = run()
    assert code == 1 and did["NOT_LAID_DOWN"]["why"] == "NO_BODY" and len(asked) == 1
    # --as-he-is: nothing is asked of him, and the mind is told
    code, did, asked = run("--as-he-is")
    assert code == 0 and "AS_HE_IS" in did and [m.flags for m in asked] == [int(P.UpdateFlags.AS_HE_IS)]
    # an older mind cannot be asked: only limp
    mind.lying = []
    code, did, asked = run()
    assert code == 1 and did["NOT_LAID_DOWN"]["why"] == "OLDER_MIND" and len(asked) == 1
    mind.mode = P.Mode.LIMP
    assert run()[0] == 0
    # up again between the two: the mind's own refusal
    mind.lying, mind.update_refuses = [P.HostLying(lying=1)], (int(P.HostResultCode.NOT_LYING), b"")
    code, did, asked = run()
    assert code == 1 and did["REFUSED"]["why"] == "NOT_LYING"


def test_cli_update_mind_does_not_come_back(mind, tmp_path, capsys):
    img = tmp_path / "kernel7.img"
    img.write_bytes(kernel_bytes(1000))
    mind.update_stays_down = True
    code, did = update(capsys, mind, "--kernel", img, "--wait", "0.5")
    assert code == 1 and bytes(mind.update_data) == img.read_bytes() and did["NOT_BACK"]["waited_s"] == 0.5


def test_cli_update_needs_host(capsys):
    assert cli.main(["update", "--json"]) == 1
    assert [s["step"] for s in json.loads(capsys.readouterr().out)["steps"]] == ["NOT_FOUND"]


# ---- the secure layer (kilo.hostsecure, kilo.hostkey) --------------------------------------

def test_a_key_the_mind_does_not_know(host_key, tmp_path):
    m = FakeMind([bytes(32)])  # knows another key only
    try:
        with pytest.raises(HostKeyRefused, match="the mind does not know this laptop's key "
                                                 f"\\({host_key.fingerprint}, .*kernel/keys/authorized_keys"):
            HostLink.connect(m.addr)
        assert m.got == []  # nothing was served
    finally:
        m.close()


def test_cli_with_a_key_the_mind_does_not_know(host_key, capsys):
    m = FakeMind([bytes(32)])
    try:
        assert cli.main(["--host", m.addr, "status", "--json"]) == 1
        assert [s["step"] for s in json.loads(capsys.readouterr().out)["steps"]] == ["KEY_REFUSED"]
    finally:
        m.close()


def test_cli_without_a_key(mind, tmp_path, capsys, monkeypatch):
    monkeypatch.setenv("KILO_HOST_KEY", str(tmp_path / "none"))
    assert cli.main(["--host", mind.addr, "status", "--json"]) == 1
    assert [s["step"] for s in json.loads(capsys.readouterr().out)["steps"]] == ["NO_KEY"]
    with pytest.raises(HostKeyProblem):
        HostLink.connect(mind.addr)
    assert mind.got == []


def test_cli_key_option(mind, tmp_path, capsys):
    other, _ = hostkey.init(tmp_path / "other_key")
    assert cli.main(["--key", str(other.path), "--host", mind.addr, "status", "--json"]) == 1  # the mind knows the default
    assert [s["step"] for s in json.loads(capsys.readouterr().out)["steps"]] == ["KEY_REFUSED"]
    mind.keys.append(other.public)
    assert cli.main(["status", "--host", mind.addr, "--key", str(other.path)]) == 0


def test_the_wrong_private_key(mind, host_key, tmp_path):
    # A key file whose private key is not the listed public key's: the
    # mind's message 2 does not authenticate here.
    other, _ = hostkey.init(tmp_path / "other")
    impostor = hostkey.HostKey(other.private, host_key.public, "impostor", other.path)
    with pytest.raises(HostKeyRefused, match="the handshake failed: the mind's answer did not authenticate"):
        HostLink.connect(mind.addr, key=impostor)
    assert mind.got == []


def test_a_forged_record_from_the_mind(mind):
    mind.forge_on = P.HostMsgId.STATUS_REQ
    hl = HostLink.connect(mind.addr)
    with pytest.raises(HostError, match="did not authenticate"):
        hl.status()
    assert hl.closed
    hl.close()


def test_the_mind_refuses_the_hello(mind):
    mind.hello_status = P.HostHelloStatus.BAD_VERSION
    with pytest.raises(HostError, match="host channel version"):
        HostLink.connect(mind.addr)
    mind.hello_status = P.HostHelloStatus.REFUSED
    with pytest.raises(HostError, match="refused the handshake for now"):
        HostLink.connect(mind.addr)


def test_an_older_mind_closes_the_hello():
    srv = socket.socket()
    srv.bind(("127.0.0.1", 0))
    srv.listen(1)

    def serve() -> None:
        c, _ = srv.accept()
        c.recv(100)
        c.close()  # a version-1 mind: the hello is not a frame it knows

    threading.Thread(target=serve, daemon=True).start()
    try:
        with pytest.raises(HostError, match="without answering the hello: it may be an older mind"):
            HostLink.connect(f"127.0.0.1:{srv.getsockname()[1]}")
    finally:
        srv.close()


def test_frames_are_packed_into_records(mind, host_key):
    # 5000 bytes of UPDATE_DATA in 200-byte frames: several frames a record,
    # none over host.record_max (the Responder would refuse a longer one).
    img = kernel_bytes(5000)
    with HostLink.connect(mind.addr) as hl:
        assert hl.update(img).phase == P.UpdatePhase.DONE
    assert bytes(mind.update_data) == img and mind.names().count("UPDATE_DATA") == 25
    records = sum(r.records for r in mind._resp.values())
    assert records < 25, f"{records} records for 25 UPDATE_DATA frames and a few commands"


def test_every_host_command_takes_key(mind, tmp_path, capsys, monkeypatch):
    # --key before or after the command, for each --host command; $KILO_HOST_KEY points nowhere.
    other, _ = hostkey.init(tmp_path / "other")
    mind.keys[:] = [other.public]
    monkeypatch.setenv("KILO_HOST_KEY", str(tmp_path / "none"))
    k = str(other.path)
    assert cli.main(["log", "--host", mind.addr, "--key", k, "--lines", "1", "--duration", "0.2"]) == 0
    assert cli.main(["--key", k, "--host", mind.addr, "log", "-n", "1", "--duration", "0.2"]) == 0
    assert cli.main(["--host", mind.addr, "posture", "stand", "--for", "0.1", "--key", k]) == 0
    assert cli.main(["--host", mind.addr, "monitor", "--duration", "0.2", "--key", k]) == 0
    img = tmp_path / "kernel7.img"
    body = bytearray(kernel_bytes(3000, key=False))
    body[900:932] = other.public  # the other key built in
    img.write_bytes(bytes(body))
    assert cli.main(["update", "--host", mind.addr, "--no-body", "--kernel", str(img), "--wait", "0", "--key", k]) == 0
    capsys.readouterr()
    assert cli.main(["--host", mind.addr, "status", "--json"]) == 1  # without --key: $KILO_HOST_KEY, which is missing
    assert [s["step"] for s in json.loads(capsys.readouterr().out)["steps"]] == ["NO_KEY"]


def test_a_refused_send_uses_no_nonce(mind):
    from kilo.protocol import kilo_link_codec as C2
    with HostLink.connect(mind.addr) as hl:
        ch = hl._channel
        sent = ch._sent
        good = C2.encode_host_message(P.HostStatusReq(), 1)
        bad = (2000).to_bytes(2, "little") + bytes(2000)  # a frame no record can hold
        with pytest.raises(ValueError):
            ch.send(good + bad)
        assert ch._sent == sent
        assert hl.status().mind_build == 0x1E1405F0  # the stream is still in step
