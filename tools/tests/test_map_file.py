"""His map as a file (kernel/mind/map/store.h): what a fetch does with it. It is backed up outside the repository, never
into the folder of recordings; a card written from the repository keeps it; the data in the repository holds none."""

from __future__ import annotations

import subprocess

import pytest

from kilo import cli_card, core
from kilo import recordings as R
from kilo.logs import index, sources


@pytest.fixture(scope="module")
def a_map(tmp_path_factory) -> bytes:
    """The map a made walk leaves (kernel/host/made_recording.h)."""
    core.lib()
    d = tmp_path_factory.mktemp("made")
    subprocess.run([core.HOST / "build" / "made-recording", "walk", "3", "exact", d / "walk.krec", "map", d / "walk.kmap"], check=True)
    return (d / "walk.kmap").read_bytes()


def test_what_a_map_says_of_itself(a_map):
    says = R.map_says(a_map)
    assert says["event"] == "LOADED" and says["keys"] >= 3 and says["landmarks"] >= 30 and says["bytes"] == len(a_map)
    assert R.map_says(a_map[:-7])["event"] == "DAMAGED" and R.map_says(b"")["event"] == "NONE"
    other = bytearray(a_map)
    other[8] ^= 2
    assert R.map_says(bytes(other))["event"] == "OTHER_VERSION"


def test_a_fetch_backs_the_map_up_outside_the_folder_and_leaves_it_on_the_card(a_map, tmp_path):
    card, out, maps = tmp_path / "card", tmp_path / "out", tmp_path / "maps"
    (card / "kilomap").mkdir(parents=True)
    (card / R.MAP_ON_CARD).write_bytes(a_map)
    said: list[str] = []
    cli_card.fetch(card, out, said.append, maps=maps)
    kept = list(maps.iterdir())
    assert len(kept) == 1 and kept[0].read_bytes() == a_map and kept[0].name.startswith("map-after-b0-") and kept[0].suffix == ".kmap"
    assert any("the card's map" in line and "keyframes" in line for line in said)
    assert (card / R.MAP_ON_CARD).read_bytes() == a_map, "it is his: a fetch leaves it where it is"
    assert not out.exists() or not [p for p in out.rglob("*") if p.is_file() and p.read_bytes()[:7] == b"KILOMAP"]
    cli_card.fetch(card, out, said.append, maps=maps)
    assert len(list(maps.iterdir())) == 1 and "backed up already" in said[-2 if said[-1].startswith("index") else -1]


def test_the_repository_refuses_the_map(a_map):
    with pytest.raises(ValueError, match="inside the repository"):
        R.keep_map(a_map, 7, sources.DATA / "maps")
    with pytest.raises(ValueError, match="inside the repository"):
        R.keep_map(a_map, 7, sources.DATA)
    assert not (sources.DATA / "maps").exists()


def test_a_map_he_would_not_load_is_not_backed_up(a_map, tmp_path):
    assert "not backed up" in R.keep_map(a_map[:-1], 3, tmp_path / "maps")[0] and not (tmp_path / "maps").exists()
    assert R.keep_map(None, 3, tmp_path / "maps") == []


def test_nothing_in_data_is_a_map():
    for rel in index.data_files(sources.DATA):
        assert not rel.endswith(".kmap") and (sources.DATA / rel).open("rb").read(7) != b"KILOMAP", rel


def test_writing_a_card_leaves_the_map(a_map, tmp_path):
    """What `kilo card` removes from a card is a list (STALE): neither the waiting recordings nor the map are on it."""
    assert not [n for n in cli_card.STALE if n.startswith(("kilomap", cli_card.REC_DIR + "/b"))]
    card = tmp_path / "card"
    (card / "kilomap").mkdir(parents=True)
    (card / R.MAP_ON_CARD).write_bytes(a_map)
    w = cli_card.CardWrite(card, lambda line: None)
    w.tell("stale", {"removed": [n for n in cli_card.STALE if w.remove(n)]})
    assert (card / R.MAP_ON_CARD).read_bytes() == a_map
