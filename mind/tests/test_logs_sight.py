"""kilo.logs sight: what sight made of a recording, on a made one, whose truth is known (kernel/host/made_recording.h). It is made on
the live model, so it is read on that too: by the command, in a process of its own."""

from __future__ import annotations

import json
import subprocess
import sys

import pytest

from kilo import core
from kilo.logs import sight, sources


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


def test_a_recording_of_his_has_no_truth():
    r = sight.report(sources.DATA / "rec-card-b51.krec")
    assert r["frames"] > 9000 and r["tracks"] is None and set(r["stages"]) == {"reduce", "raw_pack", "self_motion", "sight_check"}
    assert "none recorded" in sight.text(r)
