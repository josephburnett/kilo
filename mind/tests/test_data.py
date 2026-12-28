"""The recordings folder in the repository (data/) and its index (kilo.logs.index): the index says which build
each boot is from and what was played, keeps the notes across rebuilds, lists each boot's observations; and
everything derived from data/ is what it gives (kilo.logs.refresh: a fetch not followed by the refresh fails
here)."""

from __future__ import annotations

import json
import subprocess
import sys
from dataclasses import replace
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
    (tmp_path / "observations" / "b4-rear-up.md").write_text("boot: 4\nsource: owner's spoken report\n"
                                                              "play: 40.0 s (rear_up_2)\n\nHe fell to his right.\n")
    index.refresh(tmp_path)
    ix = json.loads((tmp_path / "index.json").read_text())
    (b,) = ix["boots"]
    assert b["boot"] == 4 and b["mind_build"] == "1cbe6def"
    assert b["options"] == ["rear-up key A1 on: one continuous rear-up"]
    assert b["body"] == [{"build": "e5fef4ae", "protocol": "3.1"}, {"build": "1cbe6def", "protocol": "3.1"}]
    assert b["protocol"] == "3.1" and b["started"] is None and b["partial_to_s"] is None and b["fetched_by"] is None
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
    index.refresh(tmp_path)
    b2 = json.loads((tmp_path / "index.json").read_text())["boots"][0]
    assert b2["notes"] == "fell twice to his right, tail straight behind" and b2["fetched_by"] == "card"
    assert b2["fetched_at"] is not None and b["fetched_at"] is None  # the card fetch's time: the boot's upper bound
    assert {k: v for k, v in b2.items() if k not in ("notes", "fetched_by", "fetched_at")} == \
        {k: v for k, v in b.items() if k not in ("notes", "fetched_by", "fetched_at")}


def test_data_is_refreshed():
    """Everything the repository derives from data/ is what data/ gives (kilo.logs.refresh): its index lists every
    file as it is (the observations too), learned.toml's battery table, its bounds and the limits are what the recordings give, each
    gait's own turn is the mean over boots its walks show. A fetch or an observation not followed by the refresh
    fails here, saying which. What the refresh keeps because its boot is not in data/ would pass whatever it said:
    so every boot learned.toml's battery numbers name is there."""
    from kilo.logs import battery, refresh
    from kilo.protocol import kilo_spec

    # on his model as it is, not the tests' frozen one: a process of its own
    r = subprocess.run([sys.executable, "-m", "kilo.logs", "refresh", "--check", str(REPO_DATA)], capture_output=True, text=True)
    assert r.returncode == 0, f"{refresh.HINT}: {r.stdout}{r.stderr}"
    learned = kilo_spec.LEARNED.read_text()
    _, _, bounds = battery.read_bounds(learned)
    named = {b for o in bounds.values() for b in (o.survived_boot, o.failed_boot) if b}
    named |= {b for e in battery.read_table(learned).moves.values() for b in (e.first_boot, e.last_boot)}
    there = {b["boot"] for b in json.loads((REPO_DATA / index.INDEX).read_text())["boots"]}
    assert named <= there, named - there
    # the pack went in with a body: a boot that changes one is a boot of [[bodies]]
    spec = kilo_spec.load()
    assert spec["battery"]["pack"]["since_boot"] in [b.get("first_boot") for b in spec["bodies"]]


def test_the_refresh_writes_the_own_turn_only_with_write_and_then_has_nothing_to_do(tmp_path, monkeypatch):
    """An own turn the walks put 0.3 deg/s from the spec's: reported, written (one decimal, its source in
    [model.about]) only with --write and only from two boots or more, and a second refresh finds nothing."""
    from kilo.cli_model import toml_get
    from kilo.logs import refresh
    from kilo.protocol import kilo_spec

    learned = tmp_path / "learned.toml"
    learned.write_text(kilo_spec.LEARNED.read_text())
    folder = tmp_path / "data"
    folder.mkdir()
    (folder / index.INDEX).write_text("{}")
    base = float(toml_get(learned.read_text(), "model.travel", "walk_yaw_dps"))
    def turn(key, mean, by_boot, sd, count, what):
        return refresh.Learned("model.travel", key, "deg/s", 0.0, mean, by_boot, sd, count, what, refresh.OWN_TOL, refresh.MIN_BOOTS, "walks")

    own = [turn("walk_yaw_dps", base + 0.34, {"30": base, "31": base + 0.68}, 0.48, 9, "straight stretches"),
           turn("crawl_turn_yaw_dps", 2.0, {"32": 2.0}, None, 1, "turns in place")]
    monkeypatch.setattr(refresh, "derive",
                        lambda f, text, cache=True: refresh.Derived(
                            (f / index.INDEX).read_text(), text, None,
                            [replace(o, spec=float(toml_get(text, "model.travel", o.key)))
                             for o in own]))
    res = refresh.refresh(folder, write=False, path=learned)
    assert len(res.stale) == 1 and "walk_yaw_dps" in res.stale[0]
    assert any("crawl_turn_yaw_dps" in h and "fewer than 2 boots" in h for h in res.held)
    res = refresh.refresh(folder, write=True, path=learned)  # without --write: reported only
    assert float(toml_get(learned.read_text(), "model.travel", "walk_yaw_dps")) == base and "--write sets it" in \
        refresh.report(res, True)
    res = refresh.refresh(folder, write=True, write_model=True, path=learned)
    text = learned.read_text()
    assert toml_get(text, "model.travel", "walk_yaw_dps") == f"{base + 0.34:.1f}"
    assert f'9 straight stretches in 2 boots: {base:+.1f} to {base + 0.68:+.1f} by boot, sd 0.5' in text
    assert toml_get(text, "model.travel", "crawl_turn_yaw_dps") == "0.0"
    res = refresh.refresh(folder, write=True, write_model=True, path=learned)
    assert not res.stale and not res.wrote and learned.read_text() == text


def test_a_gait_s_ground_share_is_written_from_two_boots_on(monkeypatch):
    """The walks toward a wall that count, each boot's mean and the mean over boots: one boot off the spec's is only told."""
    from kilo.logs import refresh, walks
    from kilo.protocol import kilo_spec

    def shares(*rows):
        walk = [{"boot": b, "ground_frac": g, "counted": c} for b, g, c in rows]
        monkeypatch.setattr(walks, "data_facts", lambda f: [])
        monkeypatch.setattr(walks, "ground", lambda f, m: [
            {"gait": "trot", "walks": walk, "counted": sum(w["counted"] for w in walk), "sd": None}])
        return refresh.ground_shares(None, kilo_spec.LEARNED.read_text())

    (one,) = shares((44, 0.4, True), (45, 0.1, False))
    assert one.key == "trot_ground_frac" and one.by_boot == {"44": 0.4} and one.differs and not one.stale
    (two,) = shares((44, 0.4, True), (44, 0.5, True), (46, 0.35, True))
    assert two.stale and two.value == "0.40" and two.boots == 2 and two.count == 3
    assert shares((45, 0.1, False)) == []


def test_a_lag_the_recordings_put_elsewhere_is_told_and_left_to_a_person(tmp_path, monkeypatch):
    """[sources] lag_ms is kept by hand: further off than the tolerance and the boots' own spread, from three boots on, it is
    stale and nothing is written, --write or not."""
    from kilo.logs import refresh, sources
    from kilo.protocol import kilo_spec

    learned = tmp_path / "learned.toml"
    learned.write_text(kilo_spec.LEARNED.read_text())
    folder = tmp_path / "data"
    folder.mkdir()
    (folder / index.INDEX).write_text("{}")

    def stale(told, lag, spread, boots):
        monkeypatch.setattr(sources, "over_boots", lambda f: [
            {"source": "camera", "told_ms": told, "lag_ms": lag, "spread_ms": spread, "by_boot": {f"b{i}": lag for i in range(boots)}}])
        numbers = refresh.source_lags(folder)
        monkeypatch.setattr(refresh, "derive", lambda f, text, cache=True: refresh.Derived("{}", text, None, numbers))
        res = refresh.refresh(folder, write=True, write_model=True, path=learned)
        assert not res.wrote and learned.read_text() == kilo_spec.LEARNED.read_text()
        return res

    res = stale(0.0, 80.0, 4.0, 3)
    assert len(res.stale) == 1 and "[sources.camera] lag_ms" in res.stale[0] and len(res.lines) == 1
    assert not stale(0.0, 80.0, 4.0, 2).stale and stale(0.0, 80.0, 4.0, 2).held
    assert not stale(78.0, 80.0, 1.0, 5).stale and not stale(60.0, 80.0, 25.0, 5).stale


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
    index.refresh(tmp_path)
    b5, b6 = json.loads((tmp_path / "index.json").read_text())["boots"]
    assert b5["fetched_at"] == "2026-11-18T11:06:40Z"
    assert b6["fetched_at"] == "2026-11-18T11:06:40Z" and b6["fetched_by"] == "network"
    assert b6["laptop_clock"] == {"laptop": "2026-11-18T11:16:40Z", "uptime_s": 600.0}
    assert b6["started"] == "2026-11-18T11:06:40Z" and "laptop's clock" in b6["started_from"]


def test_an_entry_is_described_by_the_code_of_now(tmp_path):
    R.write_boot(tmp_path, 4, boot_blocks(4, 1), CARD_LOG)
    index.refresh(tmp_path)
    ix = json.loads((tmp_path / "index.json").read_text())
    now = json.loads(json.dumps(ix["boots"][0]))
    del ix["boots"][0]["params"]  # an index written before it was read, and what the code then said of the pack
    ix["boots"][0]["pack"] = {"signs": [{"kind": "servo_gave_way"}]}
    ix["boots"][0]["notes"] = "kept"
    (tmp_path / "index.json").write_text(index.text(ix))
    index.refresh(tmp_path)
    (b,) = json.loads((tmp_path / "index.json").read_text())["boots"]
    assert b == dict(now, notes="kept")
