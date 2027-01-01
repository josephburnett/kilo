"""The recordings folder (kilo.recordings): the same boot fetched from the SD card in a reader (kilo card
PATH --fetch) and over the network (kilo fetch --host, against a fake mind that serves the same card) gives
the same files byte for byte; a second fetch leaves them; a dropped link keeps nothing of the boot under way
and the next fetch goes on from it; a card whose boot numbers started again is refused; kilo status --host
reads the card's body.json and body-result.txt, and both fetches keep them; each fetch refreshes the folder's
index.json."""

from __future__ import annotations

import json
import socket
import time
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import pytest

from kilo import cli, cli_card, cli_host, recordings as R
from kilo.logs import flight
from kilo.protocol import kilo_protocol as P
from kilo.firmware import body_image as BI
from kilo.report import Report
from built import MAGIC
from test_card import make_card
from test_flight import T0, TEL_US, blocks, log, run_mark, tel, trick_records
from test_hostlink import FakeMind
import test_walks


def walk_records(run_id: int, t0: int) -> list:
    recs = [run_mark(t0, run_id, P.RunKind.WALK, P.RunEvent.BEGIN)]
    recs += [(t0 + t, kind, payload) for t, kind, payload in test_walks.walk_records(200)]
    recs.append(run_mark(recs[-1][0] + 1, run_id, P.RunKind.WALK, P.RunEvent.END))
    return recs


def boot_blocks(boot: int, seed: int) -> bytes:
    """A boot's recording: a trick (run 1) and a walk (run 2), sealed blocks as the card holds them."""
    recs, _ = trick_records(run_id=1)
    recs += walk_records(2, T0 + 40_000_000)
    recs += [tel(T0 + j * TEL_US, j) for j in range(40)]
    recs.append(log(T0 + 100 + seed, f"boot {boot}'s first line"))
    return blocks(sorted(recs, key=lambda r: r[0]), boot=boot, open_last=False)


def card_with(tmp_path: Path, boots: dict[int, bytes]) -> Path:
    card = make_card(tmp_path)
    rec = card / "kilorec"
    rec.mkdir()
    for b, data in boots.items():
        cut = data.index(MAGIC, len(data) // 2)  # two block files, split at a block
        (rec / f"b{b:05d}-s{0:07d}.krc").write_bytes(data[:cut])
        (rec / f"b{b:05d}-s{1:07d}.krc").write_bytes(data[cut:])
        (rec / f"b{b:05d}.log").write_text(f"1000 I boot {b}\n2000 M keys: total=0\n")
    (rec / "SAVE_ON").write_bytes(b"")  # an older mind's switch: nothing reads it
    return card


class CardMind(FakeMind):
    """A fake mind on the card card_with made, answering as kernel/mind/net/host_records.cpp does: REC_STATUS
    (this boot, the card), WALK_LIST (the card's runs), REC_FETCH of an earlier boot's blocks (its block files
    back to back) or log, of this boot (live), of body-result.txt and body.json."""

    def __init__(self, keys: list[bytes], card: Path, boot: int, live: bytes) -> None:
        super().__init__(keys)
        self.card, self.boot, self.live = card, boot, live
        self.drop_at: int | None = None  # close the connection when this boot's blocks are asked for
        self.listed: dict[int, list[tuple[int, int]]] = {}  # boot: [(run id, start ms)]

    def boot_data(self, b: int) -> bytes | None:
        files = sorted((self.card / "kilorec").glob(f"b{b:05d}-s*.krc"))
        return b"".join(p.read_bytes() for p in files) if files else None

    def _stream(self, c: socket.socket, data: bytes, gone: bool = False) -> None:
        off = 0
        while off < len(data):
            chunk = data[off:off + P.HOST_WALK_CHUNK_MAX]
            self._send(c, P.HostWalkData(id=0, offset=off, total=0, status=0, data=chunk), 0)
            off += len(chunk)
        end = P.WalkDataStatus.GONE if gone else P.WalkDataStatus.END
        self._send(c, P.HostWalkData(id=0, offset=off, total=0, status=int(end)), 0)

    def _handle(self, c: socket.socket, seq: int, m: Any) -> None:
        if isinstance(m, P.HostRecStatusReq):
            self._send(c, P.HostRecStatus(clock_ms=60_000, boot=self.boot, card_state=int(P.RecordCardState.IDLE),
                                          save_on=1, card_boots=self.boot - 1, card_bytes=3 << 20), seq)
        elif isinstance(m, P.HostWalkList):
            runs = sorted(((b << 20) | i, ms) for b, rs in self.listed.items() for i, ms in rs)
            nxt = next(((i, ms) for i, ms in runs if i > m.after), None)
            if nxt is None:
                self._send(c, P.HostWalkInfo(found=0), seq)
            else:
                self._send(c, P.HostWalkInfo(found=1, id=nxt[0], start_ms=nxt[1], flags=int(
                    P.WalkFlags.TRICK | P.WalkFlags.SAVED | P.WalkFlags.EARLIER_BOOT)), seq)
        elif isinstance(m, P.HostRecFetch):
            if m.what in (P.RecFetchWhat.RESULT, P.RecFetchWhat.MANIFEST):
                name = "body-result.txt" if m.what == P.RecFetchWhat.RESULT else "body.json"
                self._ok(c, seq, m, 0, name.encode())
                f = self.card / name
                self._stream(c, f.read_bytes() if f.exists() else b"", gone=not f.exists())
                return
            if m.what == P.RecFetchWhat.LOG:
                f = self.card / "kilorec" / f"b{m.boot:05d}.log"
                if not f.exists() and m.boot != self.boot:
                    self._ok(c, seq, m, int(P.HostResultCode.BAD_ARG), b"no saved log for that boot on the card")
                    return
                self._ok(c, seq, m, 0, b"the saved log")
                self._stream(c, f.read_bytes() if f.exists() else b"", gone=not f.exists())
                return
            if m.boot != 0 and m.boot == self.drop_at:
                self._ok(c, seq, m, 0, b"from the card")
                self._send(c, P.HostWalkData(id=0, offset=0, total=0, status=0, data=b"x" * 100), 0)
                c.shutdown(socket.SHUT_RDWR)
                return
            data = self.live if m.boot in (0, self.boot) else self.boot_data(m.boot)
            if data is None:
                self._ok(c, seq, m, int(P.HostResultCode.BAD_ARG), b"nothing recorded in that range")
                return
            self._ok(c, seq, m, 0, b"from the card")
            self._stream(c, data)
        else:
            super()._handle(c, seq, m)


@pytest.fixture
def setup(tmp_path, host_key):
    boots = {4: boot_blocks(4, 1), 5: boot_blocks(5, 2)}
    card = card_with(tmp_path, boots)
    live = blocks(trick_records(run_id=1)[0], boot=6)  # the boot Kilo is in: its last block open
    m = CardMind([host_key.public], card, 6, live)
    yield card, m, boots
    m.close()


def files(d: Path) -> dict[str, bytes]:
    return {p.name: p.read_bytes() for p in sorted(d.iterdir()) if p.is_file()}


def fetch(capsys, mind, out: Path) -> tuple[int, dict]:
    """kilo fetch --host --json: its exit status and what it brought."""
    capsys.readouterr()
    code = cli.main(["fetch", "--host", mind.addr, "--out", str(out), "--json"])
    return code, json.loads(capsys.readouterr().out)


def test_card_and_network_give_the_same_files(setup, tmp_path, capsys):
    card, mind, boots = setup
    by_card, by_net = tmp_path / "by-card", tmp_path / "by-net"
    assert cli.main(["card", str(card), "--force-dir", "--force", "--fetch", "--out", str(by_card)]) == 0
    code, did = fetch(capsys, mind, by_net)
    assert code == 0 and did["boot"] == 6 and did["boots"] == [4, 5, 6]
    assert did["gone"] == [1, 2, 3] and not did["had"] + did["clash"] + did["broke_off"]  # asked for, nothing there
    a, b = files(by_card), files(by_net)
    ia, ib = json.loads(a.pop("index.json")), json.loads(b.pop("index.json"))
    earlier = {n: v for n, v in b.items() if "-b6" not in n}
    assert a == earlier  # every name and every byte
    # each folder's index lists its boots, with the route that brought them; the live boot as live
    assert [(e["boot"], e["fetched_by"], e["partial_to_s"]) for e in ia["boots"]] == [(4, "card", None), (5, "card", None)]
    assert [(e["boot"], e["fetched_by"], e["partial_to_s"]) for e in ib["boots"]] == [
        (4, "network", None), (5, "network", None), (6, "network", ib["boots"][2]["duration_s"])]
    assert ia["boots"][0]["files"] == {n: len(v) for n, v in a.items() if "-b4" in n}
    assert set(a) >= {"rec-card-b4.krec", "kilo-card-b4.log", "rec-card-b5.krec", "kilo-card-b5.log"}
    assert sum(n.startswith("run-b4-") for n in a) == 2
    meta, data = flight.read_file(by_net / "rec-card-b4.krec")
    assert data == boots[4] and meta == {"boot": 4, "what": "blocks"}
    meta, data = flight.read_file(by_net / "rec-card-b6.krec")
    assert data == mind.live and meta["live"] is True
    # the partial boot says up to when: the last thing in it. It has not ended, so nothing says how it did
    s = flight.parse_blocks(data, meta)
    assert meta["to_s"] == round(s.uptime_s(s.t_last_us), 1) == ib["boots"][2]["partial_to_s"]
    assert ib["boots"][2]["pack"]["ended"] is None and ib["boots"][1]["pack"]["ended"] is not None
    assert R.have_boot(by_net, 5) and not R.have_boot(by_net, 6)
    # the analysis reads them alike
    run = sorted(by_net.glob("run-b4-*-trick-1.krec"))[0]
    assert run.read_bytes() == (by_card / run.name).read_bytes() and flight.load(run).run(1).kind == "trick"


def test_both_routes_keep_the_card_s_body_files(setup, tmp_path, capsys):
    """body-result.txt and body.json as they are on the card, named for the newest boot (the card's last
    boot, or the one Kilo is in): the same bytes either way."""
    card, mind, _ = setup
    data = bytes(range(200)) * 10
    m = BI.make_manifest(data, 0x3D441EC0)
    BI.write_image(card, data, m)
    result = f"kilo-body-result 1\noutcome: same\nimage: build {m.build:08x}\n".encode()
    (card / "body-result.txt").write_bytes(result)
    by_card, by_net = tmp_path / "by-card", tmp_path / "by-net"
    assert cli.main(["card", str(card), "--force-dir", "--force", "--fetch", "--out", str(by_card)]) == 0
    assert cli.main(["fetch", "--host", mind.addr, "--out", str(by_net)]) == 0
    assert (by_card / "card-b5-body-result.txt").read_bytes() == result == (by_net / "card-b6-body-result.txt").read_bytes()
    assert (by_card / "card-b5-body.json").read_bytes() == (card / "body.json").read_bytes() \
        == (by_net / "card-b6-body.json").read_bytes()
    ix = json.loads((by_net / "index.json").read_text())
    assert "card-b6-body.json" in ix["boots"][-1]["files"]


def test_a_second_fetch_leaves_whole_boots(setup, tmp_path, capsys):
    card, mind, _ = setup
    out_dir = tmp_path / "logs"
    assert cli.main(["fetch", "--host", mind.addr, "--out", str(out_dir)]) == 0
    before = files(out_dir)
    stamp = {p.name: p.stat().st_mtime_ns for p in out_dir.iterdir()}
    code, did = fetch(capsys, mind, out_dir)
    assert code == 0 and did["had"] == [4, 5] and did["boots"] == [6]
    assert files(out_dir) == before
    assert all(p.stat().st_mtime_ns == stamp[p.name] for p in out_dir.iterdir() if "-b6" not in p.name)
    asked = [f.boot for f in mind.got if isinstance(f, P.HostRecFetch) and f.what == P.RecFetchWhat.BLOCKS]
    assert asked.count(4) == 1 and asked.count(0) == 2  # boot 4 once; the live boot each time
    # the card route agrees: nothing to do
    capsys.readouterr()
    assert cli.main(["card", str(card), "--force-dir", "--force", "--fetch", "--out", str(out_dir), "--json"]) == 0
    assert json.loads(capsys.readouterr().out)["had"] == [4, 5] and files(out_dir) == before


def test_the_rest_of_a_running_boot_replaces_its_part(setup, tmp_path, capsys):
    """Boot 6 fetched while he is in it, again later in it, and once he has left it: each fetch replaces the
    one before, and the folder never holds two versions of a boot or of a run in it."""
    card, mind, _ = setup
    out_dir = tmp_path / "logs"
    recs = trick_records(run_id=1)[0]
    later = sorted(recs + walk_records(2, T0 + 40_000_000), key=lambda r: r[0])

    def fetched() -> tuple[dict, bytes, set[str], dict]:
        assert cli.main(["fetch", "--host", mind.addr, "--out", str(out_dir)]) == 0
        names = {p.name for p in out_dir.iterdir() if "-b6-" in p.name or "-b6." in p.name}
        entry = next(e for e in json.loads((out_dir / "index.json").read_text())["boots"] if e["boot"] == 6)
        assert set(entry["files"]) == names
        return *flight.read_file(out_dir / "rec-card-b6.krec"), {n for n in names if n.startswith("run-")}, entry

    meta1, data1, runs1, e1 = fetched()
    assert data1 == mind.live and len(runs1) == 1 and e1["partial_to_s"] is not None
    mind.live = blocks(later, boot=6)
    meta2, data2, runs2, e2 = fetched()
    assert data2 == mind.live and meta2["to_s"] > meta1["to_s"] and e2["partial_to_s"] > e1["partial_to_s"]
    assert runs1 < runs2 and len(runs2) == 2
    whole = blocks(later, boot=6, open_last=False)  # he starts again: boot 6 is on the card, whole
    (card / "kilorec" / "b00006-s0000000.krc").write_bytes(whole)
    mind.boot, mind.live = 7, blocks(recs, boot=7)
    meta3, data3, runs3, e3 = fetched()
    assert data3 == whole and "live" not in meta3 and "to_s" not in meta3 and runs3 == runs2
    assert e3["partial_to_s"] is None and e3["pack"]["ended"] is not None and R.have_boot(out_dir, 6)
    assert all("live" not in flight.read_file(out_dir / n)[0] for n in runs3)


def test_a_dropped_link_keeps_nothing_of_the_boot_and_the_next_fetch_goes_on(setup, tmp_path, capsys):
    _, mind, boots = setup
    out_dir = tmp_path / "logs"
    mind.drop_at = 5
    code, did = fetch(capsys, mind, out_dir)
    assert code == 1 and did["broke_off"] == [5] and did["boots"] == [4]
    names = {p.name for p in out_dir.iterdir()}
    assert "rec-card-b4.krec" in names and not any("-b5" in n for n in names) and not any(".part" in n for n in names)
    mind.drop_at = None
    assert cli.main(["fetch", "--host", mind.addr, "--out", str(out_dir)]) == 0
    assert flight.read_file(out_dir / "rec-card-b5.krec")[1] == boots[5]


def test_a_renumbered_card_is_not_mixed_in(setup, tmp_path, capsys):
    card, mind, _ = setup
    out_dir = tmp_path / "logs"
    other = {4: boot_blocks(4, 9)}  # another boot 4: an earlier card's
    (tmp_path / "old").mkdir()
    old = card_with(tmp_path / "old", other)
    assert cli.main(["card", str(old), "--force-dir", "--force", "--fetch", "--out", str(out_dir)]) == 0
    capsys.readouterr()
    assert cli.main(["card", str(card), "--force-dir", "--force", "--fetch", "--out", str(out_dir), "--json"]) == 1
    d = json.loads(capsys.readouterr().out)
    assert d["clash"] == [4] and str(out_dir / "rec-card-b5.krec") in d["written"]
    assert flight.read_file(out_dir / "rec-card-b4.krec")[1] == other[4]
    # over the network: the mind lists boot 4's runs at other times than the folder's
    mind.listed = {4: [(1, 999_000)], 5: []}
    code, did = fetch(capsys, mind, out_dir)
    assert code == 1 and did["clash"] == [4]
    mind.listed = {4: [(1, R.folder_runs(out_dir)[4][1] * 1000 + 300)]}
    assert cli.main(["fetch", "--host", mind.addr, "--out", str(out_dir)]) == 0


def test_status_reads_the_card(setup, tmp_path, capsys, monkeypatch):
    card, mind, _ = setup
    data = bytes(range(200)) * 10
    m = BI.make_manifest(data, 0x3D441EC0)
    BI.write_image(card, data, m)
    (card / "body-result.txt").write_text(
        f"kilo-body-result 1\noutcome: same\nimage: build {m.build:08x} size {m.size} crc32 {m.crc32:08x}\n")
    monkeypatch.setattr("kilo.cli_record.DEFAULT_OUT", str(tmp_path / "logs"))
    assert cli.main(["--host", mind.addr, "status", "--lines", "5", "--json"]) == 0
    d = json.loads(capsys.readouterr().out)["card"]
    assert d["body_json"] == {"build": f"{m.build:08x}", "size": m.size, "crc32": f"{m.crc32:08x}"}
    assert d["body_result"]["outcome"] == "same" and cli_card.about(d["body_result"], m)
    assert d["boot"] == 6 and d["card_boots"] == 5 and d["folder_lacks"] == [1, 2, 3, 4, 5]
    assert len(d["previous_log_tail"]) == 1 and d["previous_log_tail"][0].endswith("I boot 5")
    (card / "body-result.txt").unlink()
    (card / "body.json").unlink()
    assert cli.main(["--host", mind.addr, "status", "--json"]) == 0
    d = json.loads(capsys.readouterr().out)["card"]
    assert d["body_json"] is None and d["body_result"] is None and d["folder_lacks"] == [1, 2, 3, 4, 5]


@pytest.mark.parametrize("result, why, cure", [
    ({"outcome": "refused", "why": "6.4 V", "error": "BATTERY"}, "6.4 V", "charge"),
    ({"outcome": "failed", "why": "no bootloader", "error": "SYNC_TIMEOUT"}, "no bootloader", "match"),
    ({"outcome": "same", "why": "", "error": "NONE"}, None, "match"),
    ({"outcome": "refused", "why": "6.4 V", "next boot": "checked again: charge the battery first"}, "6.4 V", "charge"),
    (None, None, "match")])
@pytest.mark.parametrize("older, differs", [(1, "protocol"), (0, "model")])
def test_why_he_is_not_driven(result, why, cure, older, differs):
    """What `kilo status` and `kilo update` say of a board his mind does not drive is one judgement."""
    st = P.HostStatus(state=int(P.HostState.HAS_HELLO), proto_ok=0)
    st.hello.proto_major, st.hello.proto_minor = P.PROTO_MAJOR, P.PROTO_MINOR - older
    assert cli_host.undriven(st, result) == {"differs": differs, "why": why, "cure": cure, "error": (result or {}).get("error")}
    st.proto_ok = 1
    assert cli_host.undriven(st, result) is None
    assert cli_host.undriven(P.HostStatus(state=0, proto_ok=-1), result) is None  # no HELLO: nothing known of its protocol


@pytest.mark.parametrize("fw_build, proto_ok, ok", [(7, 1, True), (7, 0, False), (6, 1, False), (6, 0, False)])
def test_update_judges_the_board_as_status_does(fw_build, proto_ok, ok):
    m = BI.make_manifest(bytes(100), 7)
    st = P.HostStatus(state=int(P.HostState.HAS_HELLO), proto_ok=proto_ok)
    st.hello.fw_build = fw_build
    result = (f"kilo-body-result 1\noutcome: {'same' if ok else 'refused'}\n"
              f"image: build {m.build:08x} size {m.size} crc32 {m.crc32:08x}\nwhy: a reason\n").encode()
    hl = SimpleNamespace(status=lambda: st, card_file=lambda what: result)
    said = Report("update")
    assert cli_host._check_body_back(hl, m, time.monotonic() + 5, said) == (cli_host.EXIT_OK if ok else cli_host.EXIT_ERR)
    assert [s["step"] for s in said.steps] == (["BODY", "FLASH_CHECK"] if ok else ["OTHER_BODY"])
    held = cli_host.undriven(st, cli_host.card_result(hl))
    assert bool(held) == (not proto_ok) and said.steps[0].get("undriven") == held and said.steps[0]["body"] == f"{fw_build:08x}"


def test_same_runs_across_the_clock_s_wrap():
    """WALK_INFO.start_ms is the mind's clock in ms modulo 2^32 (kilo-mind-host's clock is the machine's)."""
    assert R.same_runs({1: 6561159}, {1: 6561159200 % (1 << 32)})
    assert R.same_runs({1: 12}, {1: 12_900, 2: 5})
    assert not R.same_runs({1: 12}, {1: 999_000})
    assert R.same_runs({1: 12}, {})
