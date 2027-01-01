"""The table of streams (protocol/streams.toml [streams], generated into kilo.protocol.kilo_streams). That every
record kind, body link message and TELEMETRY field has a row is protocol/gen.py's to refuse (validate_streams,
tested here on spoilt tables); here also that the code each row names as its reader or stage is there."""

from __future__ import annotations

import copy
import re
import sys
from pathlib import Path

import pytest

from kilo import streams
from kilo.protocol.kilo_streams import BOARD_STAGES, PARTS, SOURCES, STAGES, STREAMS

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "protocol"))
import gen  # noqa: E402  protocol/gen.py


@pytest.fixture(scope="module")
def spec():
    return gen.load_spec()


def spoilt(spec, change):
    s = {**spec, **{k: copy.deepcopy(spec[k]) for k in ("streams", "stages", "board_stages", "parts", "slots", "enums")}}
    change(s)
    with pytest.raises(gen.SpecError) as e:
        gen.validate_streams(s)
    return str(e.value)


def test_a_stream_without_a_row_is_refused(spec):
    for n, r in spec["streams"].items():  # each row is the only one for what it describes
        why = spoilt(spec, lambda s: s["streams"].pop(n))
        assert "no row for" in why or "unknown" in why or "makes []" in why or "need a slot" in why, n
    assert "KIND_OF_TOMORROW" in spoilt(spec, lambda s: s["enums"]["walk_record"].update(KIND_OF_TOMORROW=99))


def test_a_number_is_one_stage_or_one_kind(spec):
    assert "stage ids [2]" in spoilt(spec, lambda s: s["stages"]["self_motion"].update(id=2))
    assert "a stage id is under" in spoilt(spec, lambda s: s["stages"]["self_motion"].update(id=256))
    assert "record kinds [31]" in spoilt(spec, lambda s: s["enums"]["walk_record"].update(MOTION=31))


def test_a_row_may_not_pretend(spec):
    assert "not a reading" in spoilt(spec, lambda s: s["streams"]["PITCH"].update(kind="reading"))
    assert "made of" in spoilt(spec, lambda s: s["streams"]["CAMERA"].update(of=["NO_SUCH"]))
    assert "its keys are" in spoilt(spec, lambda s: s["streams"]["OWNERS"].update(gap="the worklist states defects"))
    assert "same record" in spoilt(spec, lambda s: s["streams"].update(AGAIN=dict(s["streams"]["PITCH"])))
    assert "from is a source, or a stage or a part" in spoilt(spec, lambda s: s["streams"]["KEY"].update({"from": "hearsay"}))


def test_the_boards_budgets_are_shares_of_its_tick(spec):
    assert sum(s.budget_us for s in BOARD_STAGES.values()) <= spec["link"]["tick_ms"] * 1000
    assert "no more than the" in spoilt(spec, lambda s: s["board_stages"]["link_out"].update(budget_us=20000))
    assert "board_stages" in spoilt(spec, lambda s: s["board_stages"]["link_out"].update(id=4))


def test_a_stream_nothing_reads_is_on_the_worklist():
    worklist = (REPO / "docs" / "known-gaps-worklist.md").read_text()
    missing = [n for n in streams.unread() if not re.search(rf"\b{n}\b", worklist)]
    assert not missing, f"nothing reads {missing}, and docs/known-gaps-worklist.md does not say so"


def test_the_code_a_row_names_is_there():
    board = {s.name for s in BOARD_STAGES.values()}
    for s in [*STAGES.values(), *BOARD_STAGES.values(), *PARTS.values()]:
        assert (REPO / s.code).is_file(), s
    for s in STREAMS.values():
        assert s.source in SOURCES or s.source in STAGES or s.source in board or s.source in PARTS
        for paths, base in ((s.mind, "kernel"), (s.laptop, "tools/kilo")):
            for p in paths:
                learn = p.startswith("mind/learn/")  # the laptop's part of the mind's code
                f = REPO / ("" if p.startswith("body/") else "kernel" if learn else "kernel/host" if s.laptop is paths and p.endswith(".cpp") else base) / p
                assert f.is_file(), f"{s.name}: {f}"
                if s.field:  # a value of a frame is read by its name
                    assert s.field in f.read_text(), f"{s.name}: {p} does not name {s.field}"


# What sight's stages make that is about him, or of the picture as a whole, and stays in the public repository: how sure he is
# and how far off each source is, how many points and how smeared, how the picture moved, how bright it was as a whole and how the
# sensor was set for it. (BLOCKS: the shift of 48 squares, no
# brightness. RANGE_GRID_RESIDUAL: a reading of the distance sensor, which TELEMETRY has, beside how far off the grid had something
# along the beam: a distance from him, no place.) Where he is (WHERE, FOUND) is not among them: his way beside the distance
# sensor's readings says where walls stand.
ABOUT_HIM = {"SEEN_RESIDUAL", "STEP_RESIDUAL", "HEADING_RESIDUAL", "RANGE_MAP_RESIDUAL", "MAP_ADJUSTED", "RANGE_GRID_RESIDUAL",
             "POINTS", "TRACKS_RESIDUAL", "MOTION", "BLOCKS", "SIGHT_EXPECTED", "SIGHT_RESIDUAL",
             "SIGHT_LIGHT", "LIGHT_EXPECTED", "LIGHT_RESIDUAL", "EXPOSE"}


def test_nothing_the_room_could_be_drawn_from_goes_into_the_repository():
    """Every stream sight's stages make (the ones on its two cores) has the repository's filter DIGEST, but for those named above. A new
    one that holds points, looks, places of things or cells of the floor belongs under DIGEST (protocol/streams.toml), not in the list."""
    sight = {n for n, s in STAGES.items() if not s.loop}
    assert {"where_now", "map_adjust", "grid_now", "act_choose", "follow", "half"} <= sight
    made = {n: s for n, s in STREAMS.items() if s.source in sight}
    assert {n for n, s in made.items() if s.repository != "DIGEST"} == ABOUT_HIM
    assert {"TRACKS", "WHERE", "FOUND", "KEYFRAME", "LANDMARK", "MOVING", "GRID_AT", "GRID_CELLS", "ACT_CHOICE", "REDUCED", "HALF", "RAW"} <= {n for n, s in made.items() if s.repository == "DIGEST"}
