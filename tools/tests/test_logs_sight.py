"""kilo.logs sight: what sight made of a recording, on a made one, whose truth is known (kernel/host/made_recording.h). It is made on
the live model, so it is read on that too: by the command, in a process of its own."""

from __future__ import annotations

import json
import subprocess
import sys

import pytest

from kilo import core, private
from kilo.logs import flight, sight, sources, stages


def said(*args) -> str:
    return subprocess.run([sys.executable, "-m", "kilo.logs", "sight", *map(str, args)], check=True, capture_output=True, text=True).stdout


@pytest.fixture(scope="module")
def made(tmp_path_factory):
    core.lib()  # (it is built with it)
    out = tmp_path_factory.mktemp("made") / "pan.krec"
    subprocess.run([core.HOST / "build" / "made-recording", "pan", "3", "exact", out, "session"], check=True)
    return out


def test_a_made_recording_is_held_against_its_truth(made):
    r = json.loads(said(made, "--json"))[0]
    assert r["frames"] > 150 and r["missed"] == 0 and not r["shed"]
    assert r["pictures"]["half"]["pictures"] == r["frames"], "a session: every working picture"
    assert [s["event"] for s in r["sessions"]] == ["BEGAN"]
    assert set(r["stages"]) >= {"reduce", "half", "self_motion", "points", "follow"} and all(
        s["runs"] and not s["skipped"] and s["budget_us"] for s in r["stages"].values())
    t = r["tracks"]
    assert t["made"] == "pan" and t["pictures"] == r["frames"] and t["tracks"] > 40 and t["life"] >= 3 and t["longest"] <= r["frames"]
    assert t["held"] > 5000 and t["off_px"] < 0.3 and t["strayed"] < 0.1 * t["lives"]
    assert t["unseen"] < 0.02 * t["held"]
    assert "the made run 'pan'" in said(made)


def test_where_he_is_is_reported_and_held_against_the_truth(made):
    """The estimator's records of a made pan: where he said he was against where the run had him, the map, the residuals."""
    r = json.loads(said(made, "--json"))[0]
    w = r["where"]
    assert w["pictures"] >= r["frames"] - 2 and w["lost"] == 0 and w["no_body"] <= 1 and not w["finds"]
    assert w["keyframes"]["taken"] >= 5 and w["landmarks"]["forgotten"] <= 3 and w["adjusted"] >= 3
    assert [f["event"] for f in w["file"]] == ["NONE"], "he began with no map"
    assert w["seen"]["pictures"] > 100 and w["seen"]["rms_px"] < 0.5
    assert abs(w["at_end"]["x_mm"]) < 5 and abs(w["at_end"]["heading_deg"]) < 1 and not w["at_end"]["lost"]
    t = w["truth"]
    assert t["made"] == "pan" and t["held"] == w["pictures"] and t["place_most_mm"] < 5 and t["heading_most_deg"] < 0.5
    assert t["place_covered"] == 1 and t["heading_covered"] == 1
    text = said(made)
    assert "where he said he was" in text and "map file   none" in text and "landmarks in the picture" in text


def test_the_grid_and_the_choices_are_reported(made):
    """The grid of the floor as its records say it, drawn, the distance sensor against it, and what he would best have done next
    (nothing carried it out: no mode was on)."""
    r = json.loads(said(made, "--json"))[0]
    g = r["grid"]
    assert g["events"] == {"BEGAN": 1} and g["cell_mm"] > 0 and g["said"] > 0
    assert g["free"] > 0 and g["walkable"] > 0, "where he stands is floor"
    assert len(g["cells"]) == g["free"] + g["blocked"] + g["floor_ends"]
    assert g["range"]["readings"] > 0 and g["range"]["echoes"] <= g["range"]["readings"]
    rows = sight.drawn(g)
    assert rows and sum(row.count("K") for row in rows) == 1 and any("=" in row for row in rows)
    a = r["acts"]
    assert a["choices"] and set(a["choices"]) <= {"NONE", "LOOK", "TURN", "WALK", "PASS", "FIND"} and not a["began"] and not a["modes"]
    assert a["last"] and all(c["known"] >= 0 and set(c["scores"]) == {"LOOK", "TURN", "WALK", "PASS", "FIND"} for c in a["last"])
    text = said(made)
    assert "grid       " in text and "distance sensor against the grid" in text and "chosen     " in text


def test_the_estimator_over_the_recording_makes_the_same_records(made):
    """kilo.logs stages: where_now and map_adjust from the recording's TRACKS and the body's streams alone."""
    out = subprocess.run([sys.executable, "-m", "kilo.logs", "stages", made, "--json"], check=True, capture_output=True, text=True).stdout
    r = json.loads(out)
    m = r["map"]
    assert m["recorded"] > 300 and m["again"] == m["recorded"] and m["unlike"] == 0 and m["held"] and m["began"] == "NONE"
    assert r["records"]["WHERE"] > 150 and r["records"]["SEEN_RESIDUAL"] > 100 and r["records"]["KEYFRAME"] >= 5
    assert not [u for u in r["unlike"] if u["record"] in ("WHERE", "SEEN_RESIDUAL", "KEYFRAME", "LANDMARK", "MAP_ADJUSTED")]


def test_a_recording_of_his_has_no_truth():
    r = sight.report(sources.DATA / "rec-card-b51.krec")
    assert r["frames"] > 9000 and r["tracks"] is None and set(r["stages"]) == {"reduce", "raw_pack", "self_motion", "sight_check"}
    assert "none recorded" in sight.text(r) and r["where"] is None and "nothing recorded (WHERE)" in sight.text(r)


def test_over_the_repositorys_copy(made, tmp_path, monkeypatch):
    """What the repository keeps of a recording of sight: how far off each source was; no point, no landmark and not where he was. With the store beside it the
    same is made of it again as of the recording itself; without, what cannot be run again is said, and nothing is called wrong for it."""
    monkeypatch.setattr(private, "STORE_DIR", tmp_path / "store")
    meta, data = flight.read_file(made)
    f = tmp_path / "rec-card-b0.krec"
    flight.write_file(f, meta, private.to_repository(data, private.Store()))
    assert private.load(f)[0].rec.blocks_data == data and private.load(f)[1] == ""
    whole = json.loads(json.dumps(sight.report(made)))
    assert {**json.loads(json.dumps(sight.report(f))), "file": ""} == {**whole, "file": ""} and not whole["apart"]
    assert stages.report(private.whole(flight.read_file(f)[1])[0])["map"] == stages.report(data)["map"]

    monkeypatch.setattr(private, "STORE_DIR", tmp_path / "nothing")
    r = sight.report(f)
    assert r["apart"]["TRACKS"] == whole["tracks"]["pictures"] and r["apart"]["LANDMARK"] > 0 and r["tracks"] is None
    assert r["apart"]["WHERE"] == whole["where"]["pictures"] and r["where"] is None and sight.text(r)
    kept, missing = private.whole(flight.read_file(f)[1])
    again = stages.report(kept)
    assert missing and {"where_now", "follow", "points", "self_motion"} <= again["not_run"].keys() and not again["map"]["held"] and again["map"]["recorded"]
    assert not {u["record"] for u in again["unlike"]} & {k.name for k in stages.MAP} and stages.report_text({**again, "missing": missing})
