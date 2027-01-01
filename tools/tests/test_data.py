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
from types import SimpleNamespace

import pytest

from kilo import recordings as R
from kilo.cli_model import toml_get
from kilo.log import DEFAULT_DIR
from kilo.logs import flight, index, learning, refresh, sources, walks
from kilo.measure import score
from kilo.protocol import kilo_protocol as P
from kilo.protocol import kilo_spec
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
    from kilo.logs import battery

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


def _refreshed(tmp_path, monkeypatch, shows, **how):
    """A refresh of an empty folder in which the stages over all boots show these."""
    learned, folder = tmp_path / "learned.toml", tmp_path / "data"
    if not learned.exists():
        learned.write_text(kilo_spec.LEARNED.read_text())
        folder.mkdir()
        (folder / index.INDEX).write_text("{}")
    kept = learning.Kept({b: 1 for b in range(28, 40)})

    def derive(f, text, cache=True, accept=(), tried=None):
        monkeypatch.setattr(learning, "LEARNING", {"it": SimpleNamespace(name="it", over="all", fn="it")})
        monkeypatch.setattr(learning, "_call", lambda fn: lambda k, t: (t, shows(t), []))
        out, more, held = learning.over_all(kept, text, accept=accept)
        return refresh.Derived("{}", kept.text(), out, held, more)
    monkeypatch.setattr(refresh, "derive", derive)
    return refresh.refresh(folder, path=learned, **how), learned


def _turn(key, mean, by_boot, text, sd=None, n=9):
    told = float(toml_get(text, "model.travel", key))
    return learning.Shows(f"model.travel.{key}", "turn_learn", sorted(map(int, by_boot)), n, "straight stretches", "deg/s", told, mean, sd, by_boot,
                          0.1, leaves=learning.leaves_middle(by_boot.values(), told))


def test_the_refresh_writes_a_single_number_only_with_write_and_then_has_nothing_to_do(tmp_path, monkeypatch):
    """An own turn the walks put 0.3 deg/s from the spec's: reported, written (one decimal, its source in
    [model.about], what it rests on in [evidence]) only with --write and only from two boots or more, and a second refresh
    finds nothing."""
    base = float(toml_get(kilo_spec.LEARNED.read_text(), "model.travel", "walk_yaw_dps"))
    row = learning.evidence()["model.travel.walk_yaw_dps"]
    held = toml_get(kilo_spec.LEARNED.read_text(), "model.travel", "crawl_turn_yaw_dps")

    def shows(text):
        return [_turn("walk_yaw_dps", base + 0.34, {"30": base, "31": base + 0.68}, text, 0.48),
                _turn("crawl_turn_yaw_dps", 2.0, {"32": 2.0}, text, n=1)]
    res, learned = _refreshed(tmp_path, monkeypatch, shows, write=False)
    assert "walk_yaw_dps" in res.stale[-1] and any("crawl_turn_yaw_dps" in h and "fewer than 2 boots" in h for h in res.held)
    res, learned = _refreshed(tmp_path, monkeypatch, shows)  # without --write: reported only
    assert float(toml_get(learned.read_text(), "model.travel", "walk_yaw_dps")) == base and "--write sets it" in refresh.report(res, True)
    assert learning.evidence(learned.read_text())["model.travel.walk_yaw_dps"] == row  # what the number was written with
    res, _ = _refreshed(tmp_path, monkeypatch, shows, write_model=True)
    text = learned.read_text()
    assert toml_get(text, "model.travel", "walk_yaw_dps") == f"{base + 0.34:.1f}"
    assert f'9 straight stretches in 2 boots: {base:+.1f} to {base + 0.68:+.1f} by boot, sd 0.5' in text
    assert toml_get(text, "model.travel", "crawl_turn_yaw_dps") == held
    e = learning.evidence(text)["model.travel.walk_yaw_dps"]
    assert (e["boots"], e["bodies"], e["n"]) == ([30, 31], [1], 9) and e["left_out"] == pytest.approx(0.68, abs=0.01)
    res, _ = _refreshed(tmp_path, monkeypatch, shows, write_model=True)
    assert not res.stale and not res.wrote and learned.read_text() == text


def test_what_a_learned_number_is_said_to_come_from_goes_with_the_recordings(tmp_path, monkeypatch):
    """The recordings say the number the spec has, of other boots than its text names: the text is stale, and is written like
    the evidence; the number stays as it was. A number that a person set keeps that person's text."""
    learned_, by_hand = "walk_yaw_dps", "walk_ground_frac"
    was = kilo_spec.load()["model"]["about"]
    assert was[f"travel.{learned_}"][2].startswith("LEARNED:") and not was[f"travel.{by_hand}"][2].startswith("LEARNED:")

    def shows(text):
        out = []
        for key in (learned_, by_hand):
            told = float(toml_get(text, "model.travel", key))
            out.append(_turn(key, told, {"36": told, "37": told}, text, 0.2, n=77))
        return out
    res, learned = _refreshed(tmp_path, monkeypatch, shows, write=False)
    assert any(f"travel.{learned_}" in s for s in res.stale) and not any(by_hand in s for s in res.stale)
    res, _ = _refreshed(tmp_path, monkeypatch, shows)
    text = learned.read_text()
    about = kilo_spec.load(text)["model"]["about"]
    assert about[f"travel.{learned_}"][2] == f"LEARNED: {shows(text)[0].source()}" and about[f"travel.{by_hand}"] == was[f"travel.{by_hand}"]
    assert toml_get(text, "model.travel", learned_) == toml_get(kilo_spec.LEARNED.read_text(), "model.travel", learned_)
    res, _ = _refreshed(tmp_path, monkeypatch, shows)
    assert not res.stale and learned.read_text() == text


def test_a_number_that_leaves_more_of_a_boot_left_out_is_told_and_not_written(tmp_path, monkeypatch):
    """Two boots that agree, then a third far off them: the mean moved, and it tells a boot left out worse than when it was
    written. It is kept as it was until somebody takes it."""
    key = "model.travel.walk_yaw_dps"
    agree = lambda text: [_turn("walk_yaw_dps", 3.0, {"30": 2.9, "31": 3.1}, text)]  # noqa: E731
    apart = lambda text: [_turn("walk_yaw_dps", 5.0, {"30": 2.9, "31": 3.1, "32": 9.0}, text)]  # noqa: E731
    _, learned = _refreshed(tmp_path, monkeypatch, agree, write_model=True, accept=(key,))
    was = learned.read_text()
    assert toml_get(was, "model.travel", "walk_yaw_dps") == "3.0"
    res, _ = _refreshed(tmp_path, monkeypatch, apart, write_model=True)
    assert learned.read_text() == was and not res.wrote and any(key in h and "WORSE" in h for h in res.held)
    _refreshed(tmp_path, monkeypatch, apart, write_model=True, accept=(key,))
    assert toml_get(learned.read_text(), "model.travel", "walk_yaw_dps") == "5.0"


def test_a_boot_the_model_s_accuracy_has_not_gone_over_is_named(tmp_path, monkeypatch):
    """Fetched and not kept (kilo model score --keep): stale, by its number, until it is; a boot with a log alone has nothing to go over."""
    _, learned = _refreshed(tmp_path, monkeypatch, lambda text: [])
    folder = tmp_path / "data"
    boots = json.dumps({"boots": [{"boot": 44, "files": {"rec-card-b44.krec": 1}, "partial_to_s": None}, {"boot": 45, "files": {"kilo-card-b45.log": 1}, "partial_to_s": None},
                                  {"boot": 46, "files": {"rec-card-b46.krec": 1}, "partial_to_s": None}]})
    derive = refresh.derive
    monkeypatch.setattr(refresh, "derive", lambda *a, **k: replace(derive(*a, **k), index=boots))

    def lacking(have):
        score.keep_accuracy(have, [], folder / score.accuracy_file().name)
        res = refresh.refresh(folder, path=learned, write=False)
        return res.lacks, len(res.stale)
    held, stale = lacking([44, 46])
    assert held == [] and lacking([44]) == ([46], stale + 1)


def _kept(stream, rows):
    return learning.Kept({b: 1 for b in rows}, {stream: rows})


def test_a_gait_s_ground_share_is_written_from_two_boots_on():
    """The walks toward a wall that count, each boot's mean and the mean over boots: one boot off the spec's is only told."""
    def trot(*rows):
        walks_ = {}
        for i, (boot, frac, push) in enumerate(rows):
            wall = {"gait": "trot", "speed": 144.0, "travel_mm": push * frac, "commanded_mm": push, "ground_frac": frac, "ground_frac_err": 0.02,
                    "fit_ground_frac": frac, "readings": 40}
            walks_.setdefault(boot, []).append({"boot": boot, "build": "", "kernel": "engine", "run": i, "rows": [], "wall": wall, "heading": None})
        return walks.learn_ground(_kept("WALK_SHOWS", walks_), kilo_spec.LEARNED.read_text())[1]

    def rule(x):
        return learning.ruled(x.row(dict.fromkeys(x.boots, P.BODY)), None, x)

    (one,) = trot((44, 0.4, 500.0), (45, 0.1, 100.0))   # (the second did not go far enough to count)
    assert one.number == "model.travel.trot_ground_frac" and one.by_boot == {"44": 0.4} and rule(one).differs and not rule(one).enough
    (two,) = trot((44, 0.4, 500.0), (44, 0.5, 500.0), (46, 0.35, 500.0))
    assert rule(two).differs and rule(two).enough and two.text == "0.40" and two.boots == [44, 46] and two.n == 3
    (none,) = trot((45, 0.1, 100.0))
    assert none.value is None and not none.boots


def test_a_lag_the_recordings_put_elsewhere_is_told_and_left_to_a_person(tmp_path, monkeypatch):
    """[sources] lag_ms is kept by hand: further off than the tolerance and the boots' own spread, from three boots on, it is
    stale and nothing is written, --write or not."""
    def stale(lags):
        kept = _kept("SOURCE_LAGS", {30 + i: [{"source": "camera", "lag_ms": x, "pairs": 1}] for i, x in enumerate(lags)})
        res, learned = _refreshed(tmp_path, monkeypatch, lambda text: sources.learn(kept, text)[1], write_model=True, accept=("sources.camera.lag_ms",))
        assert toml_get(learned.read_text(), "model.travel", "walk_yaw_dps") == toml_get(kilo_spec.LEARNED.read_text(), "model.travel", "walk_yaw_dps")
        return res

    res = stale([78.0, 80.0, 82.0])
    assert any("[sources.camera] lag_ms" in x for x in res.stale) and any("by hand" in x for x in res.lines)
    assert not any("camera" in x for x in stale([78.0, 80.0]).stale) and any("camera" in x for x in stale([78.0, 80.0]).held)
    assert not any("camera" in x for x in stale([2.0, 3.0, 4.0]).stale) and not any("camera" in x for x in stale([5.0, 60.0, 120.0]).stale)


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


@pytest.mark.parametrize("stage", [st.name for st in learning.LEARNING.values() if st.fn])
def test_a_stage_written_anew_is_not_answered_from_the_cache(stage, tmp_path, monkeypatch):
    """What the refresh keeps of its last run holds only as long as the code of every learning stage is the same."""
    key = lambda: refresh._key(tmp_path, "", ())  # noqa: E731
    was, fn, made_with = key(), learning.LEARNING[stage].fn, refresh.made_with
    assert key() == was
    monkeypatch.setattr(refresh, "made_with", lambda f: {**made_with(f), "changed": "1"} if f == fn else made_with(f))
    assert key() != was
