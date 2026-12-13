"""The recordings folder in the repository (data/) and its index (kilo.logs.index): the index says which build
each boot is from and what was played, keeps the notes across rebuilds, lists each boot's observations, and
the committed index lists exactly the committed files (a fetch that was not followed by the index fails here)."""

from __future__ import annotations

import json
from pathlib import Path

from kilo import recordings as R
from kilo.log import DEFAULT_DIR
from kilo.logs import flight, index
from kilo.protocol import kilo_protocol as P
from test_recordings import boot_blocks

REPO_DATA = Path(__file__).resolve().parents[2] / "data"
CARD_LOG = (b"0 I Kilo mind, build 1cbe6def (rear-up key A1 on: one continuous rear-up) (KILO-MIND-KERNEL-1)\n"
            b"22 I HELLO proto 3.1 build e5fef4ae reset COLD config OK caps 0x1f epoch 6\n"
            b"1593 I boot flash check: the body runs build e5fef4ae, the card has build 1cbe6def: flashing\n"
            b"9000 I HELLO proto 3.1 build 1cbe6def reset FLASHED config OK caps 0x1f epoch 7\n"
            b"20000 W remote A2 (0x10, rear up): rear_up refused: battery 7202 mV (needs 7400)\n")


def test_the_default_folder_is_the_repository_s_data():
    assert DEFAULT_DIR == REPO_DATA


def test_the_index_of_a_small_folder(tmp_path):
    R.write_boot(tmp_path, 4, boot_blocks(4, 1), CARD_LOG)
    R.write_card_files(tmp_path, 4, {"body-result.txt": b"kilo-body-result 1\noutcome: flashed\n", "body.json": None})
    # a time range named by the laptop's clock, as kilo record fetch writes it
    flight.write_file(tmp_path / "rec-20261117-214454.krec", {"boot": 4, "fetched_wall": 1795000000.0,
                                                              "uptime_ms": 60_000, "mind_t0_ms": 0},
                      boot_blocks(4, 1))
    (tmp_path / "observations").mkdir()
    (tmp_path / "observations" / "b4-rear-up.md").write_text("# rear-up\n\nsource: owner's spoken report\n"
                                                              "play: 40.0 s (rear_up_2)\n\nHe fell to his right.\n")
    index.refresh(tmp_path)
    ix = json.loads((tmp_path / "index.json").read_text())
    (b,) = ix["boots"]
    assert b["boot"] == 4 and b["mind_build"] == "1cbe6def"
    assert b["options"] == ["rear-up key A1 on: one continuous rear-up"]
    assert b["body"] == [{"build": "e5fef4ae", "protocol": "3.1"}, {"build": "1cbe6def", "protocol": "3.1"}]
    assert b["protocol"] == "3.1" and b["started"] is None and b["live"] is False and b["fetched_by"] is None
    assert b["battery_mv"]["first"] > 0 and b["duration_s"] > 0
    names = {m["move"]: m for m in b["moves"]}
    assert names["rear_up_2"]["plays"] == 1 and names["rear_up_2"]["kind"] == "trick"
    assert any(m["kind"] == "walk" for m in b["moves"])
    assert set(b["files"]) >= {"rec-card-b4.krec", "kilo-card-b4.log", "card-b4-body-result.txt"}
    assert b["files"]["rec-card-b4.krec"] == (tmp_path / "rec-card-b4.krec").stat().st_size
    assert b["observations"] == [{"file": "observations/b4-rear-up.md", "bytes": (tmp_path / "observations" /
                                  "b4-rear-up.md").stat().st_size, "source": "owner's spoken report",
                                  "play": "40.0 s (rear_up_2)"}]
    (s,) = ix["sets"]
    assert s["set"] == "rec-20261117-214454" and s["boot"] == 4 and s["fetched_by"] == "network"
    assert s["started"] == "2026-11-18T11:05:40Z"  # 1795000000 less the uptime's 60 s, UTC
    # the notes survive a rebuild from scratch, and a fetch's route is kept
    b["notes"] = "fell twice to his right, tail straight behind"
    (tmp_path / "index.json").write_text(index.text(ix))
    index.refresh(tmp_path, {4: "card"})
    index.refresh(tmp_path, fresh=True)
    b2 = json.loads((tmp_path / "index.json").read_text())["boots"][0]
    assert b2["notes"] == "fell twice to his right, tail straight behind" and b2["fetched_by"] == "card"
    assert b2["fetched_at"] is not None and b["fetched_at"] is None  # the card fetch's time: the boot's upper bound
    assert {k: v for k, v in b2.items() if k not in ("notes", "fetched_by", "fetched_at")} == \
        {k: v for k, v in b.items() if k not in ("notes", "fetched_by", "fetched_at")}


def test_the_committed_index_lists_every_committed_file():
    """Cheap: names and sizes only (``python -m kilo.logs index`` parses the recordings)."""
    ix = json.loads((REPO_DATA / index.INDEX).read_text(encoding="utf-8"))
    listed: dict[str, int] = {}
    for e in ix["boots"] + ix["sets"]:
        listed.update(e["files"])
    for e in ix["boots"]:
        listed.update({o["file"]: o["bytes"] for o in e.get("observations", [])})
    have = index.data_files(REPO_DATA)
    missing = sorted(set(have) - set(listed))
    gone = sorted(set(listed) - set(have))
    changed = sorted(n for n in set(have) & set(listed) if have[n] != listed[n])
    assert not (missing or gone or changed), (
        f"data/index.json is not the folder's: not in it {missing[:5]}, gone {gone[:5]}, changed {changed[:5]}; "
        "run python -m kilo.logs index")


def test_the_data_holds_no_key_and_no_file_too_large_for_github():
    for rel, size in index.data_files(REPO_DATA).items():
        assert size < 100 << 20, rel
        raw = (REPO_DATA / rel).read_bytes()
        assert b"PRIVATE KEY" not in raw and b"BEGIN OPENSSH" not in raw, rel
    media = (".mp4", ".mov", ".avi", ".mkv", ".webm", ".jpg", ".jpeg", ".png", ".heic", ".gif", ".m4a", ".mp3", ".wav")
    assert not [n for n in index.data_files(REPO_DATA) if n.lower().endswith(media)]  # photos and videos stay out


def test_the_index_reads_the_body_and_the_build_and_dates_the_boot(tmp_path):
    """A boot of a mind that reads the body after its boot (kernel/mind/link/body_reading.h): the index gives the
    calibration, the params off the spec's default and every build option; a card fetch's time is the boot's
    upper bound, a network fetch during the boot dates its start; all of it kept across a rebuild."""
    from test_flight import T0, blocks, frame, log, tel

    cal = [0] * 16
    cal[3] = 2 * 16
    recs = [tel(T0 + j * 40_000, j) for j in range(10)]
    recs.append(log(T0 + 10, "Kilo mind, build 1cbe6def (KILO-MIND-KERNEL-1), options REAR_UP=1 BEHAVIOUR=0 "
                              "RECORD_SAVE=0 LIGHT_SLEEP=1 SOUND=1 MDNS=1 BOOT_PROBE=1 PLANNER_BENCH=1"))
    recs.append(frame(P.WalkRecord.RX, T0 + 100_000, P.CalValues(offset=cal)))
    for i, info in sorted(P.PARAMS.items()):
        value = 72 if info.name == "LEG_W_MM" else info.default
        recs.append(frame(P.WalkRecord.RX, T0 + 120_000 + i * 20_000,
                          P.ParamValue(id=i, value=value, min=info.min, max=info.max, default=info.default)))
    recs.append(frame(P.WalkRecord.RX, T0 + 900_000, P.CalValues(offset=[0] * 16)))  # later: a laptop's CAL
    R.write_boot(tmp_path, 5, blocks(sorted(recs, key=lambda r: r[0]), boot=5, open_last=False), None)
    R.write_boot(tmp_path, 6, boot_blocks(6, 1), CARD_LOG.replace(b"1cbe6def", b"2cbe6def"))
    index.refresh(tmp_path, {5: "card", 6: "card"}, when={"wall": 1795000000.0})
    b5, b6 = json.loads((tmp_path / "index.json").read_text())["boots"]
    assert b5["options"] == ["REAR_UP=1", "BEHAVIOUR=0", "RECORD_SAVE=0", "LIGHT_SLEEP=1", "SOUND=1", "MDNS=1",
                             "BOOT_PROBE=1", "PLANNER_BENCH=1"]
    assert b5["calibration"] == [0, 0, 0, 2.0] + [0] * 12  # the first reading, the boot's own
    assert b5["params"] == {"read": len(P.PARAMS), "off_default": {"LEG_W_MM": {"value": 72, "default": 70}}}
    assert b5["fetched_at"] == "2026-11-18T11:06:40Z" and b5["laptop_clock"] is None and b5["started"] is None
    # an older boot: none of it (null), its options in words as its first line gave them
    assert b6["calibration"] is None and b6["params"] is None
    assert b6["options"] == ["rear-up key A1 on: one continuous rear-up"]
    # a network fetch during boot 6 (written again: live), 600 s into it; a later fetch keeps the first time
    R.write_boot(tmp_path, 6, boot_blocks(6, 2), CARD_LOG, live=True)
    index.refresh(tmp_path, {6: "network"}, when={"wall": 1795000600.0, "boot": 6, "uptime_s": 600.04})
    index.refresh(tmp_path, {5: "card"}, when={"wall": 1795009999.0})
    index.refresh(tmp_path, fresh=True)
    b5, b6 = json.loads((tmp_path / "index.json").read_text())["boots"]
    assert b5["fetched_at"] == "2026-11-18T11:06:40Z"
    assert b6["fetched_at"] == "2026-11-18T11:06:40Z" and b6["fetched_by"] == "network"
    assert b6["laptop_clock"] == {"laptop": "2026-11-18T11:16:40Z", "uptime_s": 600.0}
    assert b6["started"] == "2026-11-18T11:06:40Z" and "laptop's clock" in b6["started_from"]


def test_an_index_from_before_the_body_reading_is_described_again(tmp_path):
    R.write_boot(tmp_path, 4, boot_blocks(4, 1), CARD_LOG)
    index.refresh(tmp_path)
    ix = json.loads((tmp_path / "index.json").read_text())
    for k in index.FIELDS:
        del ix["boots"][0][k]
    ix["boots"][0]["notes"] = "kept"
    (tmp_path / "index.json").write_text(index.text(ix))
    index.refresh(tmp_path)
    (b,) = json.loads((tmp_path / "index.json").read_text())["boots"]
    assert all(k in b for k in index.FIELDS) and b["notes"] == "kept"
