"""kilo.logs.lowpack: the true voltage under the board's filter, the failure signs on a low pack, how a boot
ended, the hardware's bounds and the floor they give; and kilo log battery writing them into the spec."""

from __future__ import annotations


from kilo.logs import battery as B
from kilo.logs import card, flight, learning, lowpack, plan
from kilo.protocol import kilo_protocol as P
from kilo.protocol import kilo_spec
from built import HEADER, Tape, typed
from kilo.vbody.core import CoreBody
from test_flight import T0, blocks, event, frame, log, tel

LEARNED = kilo_spec.LEARNED
TEL_US = 40000  # TELEMETRY 25 times a second


def _filtered(true_mv: list[int]) -> list[int]:
    """The board's reading of a pack at true_mv (one value every 0.1 s): its IIR of alpha 1/16."""
    out, f = [], float(true_mv[0])
    for x in true_mv:
        f += (x - f) / 16
        out.append(round(f))
    return out


def _boot(true_mv: list[int], extra: list = (), boot: int = 7) -> flight.Stream:
    """A boot whose pack is true_mv (one value every 0.1 s), TELEMETRY at 25 Hz carrying its filtered reading."""
    filt = _filtered(true_mv)
    recs = [tel(T0 + i * TEL_US, 2 * i + 1, batt=filt[min(len(filt) - 1, i * TEL_US // 100_000)])
            for i in range(len(true_mv) * 100_000 // TEL_US)]
    return flight.parse_blocks(blocks(recs + list(extra), boot=boot))


def test_the_packs_own_voltage_under_the_filter():
    # 7400 at rest, a 1 s dip to 6400, back: the filtered reading never goes under 6800; the pack's own does
    pack = [7400] * 30 + [6400] * 10 + [7400] * 30
    s = _boot(pack)
    assert min(v for _, v in B.readings(s)) > 6800
    own = B.pack(s)
    # (the first reading has none before it to undo the filter from)
    assert len(own) == len(pack) - 1 and all(abs(v - x) < 25 for (_, v), x in zip(own, pack[1:]))


def test_the_packs_own_voltage_is_the_boards_from_its_raw_counts():
    """The board's own code reads a pack that sags, a supply that sags with it and a pack taken away: BATTERY_RAW
    through it again gives the batt_mv it reported to the millivolt, and the pack as the filter undone has it."""
    core = CoreBody()
    for counts, supply, seconds in ((800, 225, 10), (640, 225, 2), (700, 251, 4), (790, 226, 10), (10, 226, 2),
                                    (760, 225, 10)):
        core.set_battery(counts=counts)
        core.set_supply(supply)
        core.step(seconds * 50)
    tape, older = Tape(boot=99), Tape(boot=99)  # (older: a board's that did not send the raw counts)
    for t, m in core.frames("TELEMETRY"):
        tape.frame(int(t * 1e6), "rx", m)
        older.frame(int(t * 1e6), "rx", m)
    for t, m in core.frames("BATTERY_RAW"):
        tape.frame(int(t * 1e6), "rx", m)
    s = tape.stream()
    raws = [f.msg for f in s.frames if isinstance(f.msg, P.BatteryRaw)]
    assert len(raws) > 370 and {b.tick - a.tick for a, b in zip(raws, raws[1:])} == {P.BOARD_BATTERY_SAMPLE_TICKS}
    assert {m.pack_counts for m in raws[5:]} == {800, 640, 700, 790, 10, 760}
    off = B.against_reported(s)
    assert len(off) > 600 and set(off) == {0}
    own = B.pack(s)
    assert any(x.mv < x.filtered_mv - 500 for x in B.replayed(s)[1])  # the filter lags the sag
    undone = dict(B.pack(older.stream()))
    near = [abs(v - undone[t]) for t, v in own if t in undone]
    assert len(near) > 100 and sorted(near)[int(0.98 * len(near))] <= 16


def test_a_boots_lowest():
    s = _boot([7400] * 30 + [6400] * 10 + [7400] * 30)
    b = lowpack.of_stream(s)
    assert b.boot == 7 and b.low is not None and 6300 < b.low.true_mv < 6600 and b.low.filtered_mv > 6800
    assert b.low.playing == "at rest" and not b.signs
    assert b.ending is not None and not b.ending.mid_move and b.ending.last_move == "none"


def test_a_boot_that_ends_in_maintenance_says_nothing_of_its_end():
    recs = [typed(T0 + 3_000_000, P.WalkRecord.ACTIVITY, P.NowActivity(holder=int(P.Activity.MAINTENANCE)))]
    b = lowpack.of_stream(_boot([7400] * 30 + [6000] * 30, recs))
    assert b.low.true_mv > 7300 and b.ending.true_mv is None


def _hello(t_us: int, cause: int) -> tuple[int, int, bytes]:
    """The body's HELLO as the mind records it, after a restart."""
    return frame(P.WalkRecord.RX, t_us, P.Hello(proto_major=3, proto_minor=0, fw_build=0x45524F43, reset_cause=int(cause),
                                                last_alive_tick=0, caps=0, max_payload=64, pose_depth=4,
                                                joint_count=16, reserved=0, epoch=4))


def test_signs_with_their_voltage():
    pack = [7000] * 20 + [5600] * 30 + [6800] * 20
    t = T0 + 3_000_000
    extra = [_hello(T0, P.ResetCause.COLD),  # the link meeting the board at the start: no restart under the Pi
             event(t, P.EventCode.LOW_BATTERY, 3),
             _hello(t + 100, P.ResetCause.WARM_UNEXPECTED),
             log(t + 200, "power: the Pi's supply: under-voltage now (get_throttled 0x50005); pack 5700 mV", 2),
             log(T0 + 100, "power: the Pi's supply: no under-voltage (get_throttled 0x0), its flag read once a second"),
             _hello(t + 300, P.ResetCause.FLASHED),
             log(t + 400, "body STATS: uptime 9 s overruns 0 max tick 9000 us rx_crc_err 0 rx_overflow 0 "
                          "pose_dropped 0 pose_underruns 0 batt_scale 912 pm")]
    b = lowpack.of_stream(_boot(pack, extra))
    kinds = [x.kind for x in b.signs]
    assert kinds == ["board_limp", "board_restart", "pi_undervoltage"]  # a flash's restart is no sign
    assert all(x.true_mv is not None and x.true_mv < 5900 for x in b.signs)
    assert b.flag_read and b.scale_min_pm == 912
    assert any("scaled down to 91.2 %" in x for x in lowpack.format_boot(b))
    # the bounds: each failure at its true voltage; survived only where no sign of the kind was near the low
    found = lowpack.bounds([b], None, 5000, ["board_restart"])
    bnd = found.kinds
    assert 5500 < bnd["board_restart"].failed_mv < 5900 and bnd["board_restart"].failed_boot == 7
    assert bnd["board_restart"].survived_mv == 0 and bnd["servo_gave_way"].survived_mv == 0
    # the floor: the cells' bottom, or the highest failure of a kind that raises it
    assert found.floor_mv == bnd["board_restart"].failed_mv and lowpack.bounds([b], None, 5000).floor_mv == 5000
    assert (found.signs, found.unforeseen) == (3, 0)  # (no other boot says anything of these voltages)
    # merged with what the spec had of boots that are not here: the lowest survived and the highest failure kept
    had = {k: lowpack.Bound() for k in lowpack.KINDS}
    had["board_restart"] = lowpack.Bound(6100, 3, 6000, 3, 1000, "kick")
    m = lowpack.bounds([b], had).kinds
    assert m["board_restart"].failed_mv == 6000 and m["board_restart"].failed_move == "kick"
    assert m["board_restart"].survived_mv == 6100
    # what the spec had of a boot that is here is worked out again: a bound can go down as well as up
    had["board_restart"] = lowpack.Bound(4000, 7, 6900, 7, 1000, "kick")
    had["pi_restart"] = lowpack.Bound(4000, 7, 6900, 7, 1000, "kick")
    m = lowpack.bounds([b], had).kinds
    assert m["board_restart"] == bnd["board_restart"]
    assert m["pi_restart"] == had["pi_restart"]  # told by the next boot's recording, which is not here


def test_a_restart_with_no_reading_before_is_no_sign():
    # the board coming up after the Pi (no reading before its HELLO) is not a restart under the Pi
    s = flight.parse_blocks(blocks([_hello(T0, P.ResetCause.COLD), _hello(T0 + 10, P.ResetCause.COLD)]
                                   + [tel(T0 + 2_500_000 + i * TEL_US, i) for i in range(50)], boot=3))
    assert not lowpack.of_stream(s).signs
    # nor is the link meeting a board that was already sending readings when the mind started (boot 7: its
    # first HELLO, COLD, came 0.8 s in, after a reading): only a HELLO after the first is a restart
    s = flight.parse_blocks(blocks([tel(T0 + i * TEL_US, i) for i in range(5)] + [_hello(T0 + 5 * TEL_US, P.ResetCause.COLD)]
                                   + [tel(T0 + (6 + i) * TEL_US, 6 + i) for i in range(50)], boot=7))
    assert not lowpack.of_stream(s).signs


def test_a_pi_restart_belongs_to_the_boot_before():
    flag = log(T0 + 50, "power: the Pi's supply: no under-voltage (get_throttled 0x0), its flag read once a second")
    first = lowpack.of_stream(_boot([7200] * 40, [flag], boot=4))
    second = lowpack.of_stream(_boot([7300] * 40, [flag, log(T0 + 1_500_000, "power: the Pi started again while "
                                                                     "the board kept its power: ...", 2)], boot=5))
    boots = [first, second]
    lowpack.attach_restarts(boots)
    sg = next(x for x in second.signs if x.kind == "pi_restart")
    assert sg.true_mv == first.ending.true_mv and "boot 4 ended at rest" in sg.playing
    bnd = lowpack.bounds(boots).kinds
    assert bnd["pi_restart"].failed_boot == 4 and bnd["pi_restart"].survived_mv == 0
    # an update's reboot is not a failure
    first.ending.update = True
    second2 = lowpack.of_stream(_boot([7300] * 40, [flag, log(T0 + 1_500_000, "power: the Pi started again while "
                                                                      "the board kept its power", 2)], boot=5))
    boots = [first, second2]
    lowpack.attach_restarts(boots)
    assert not [x for x in second2.signs if x.kind == "pi_restart"]


def test_kilo_log_battery_writes_the_bounds_and_moves_the_floor(tmp_path):
    text = LEARNED.read_text()
    t = B.read_table(text)
    cell, floor_from, had = B.read_bounds(text)
    crit = next(p["default"] for p in kilo_spec.load(text)["params"] if p["name"] == "BATT_CRIT_MV")
    assert set(had) == set(lowpack.KINDS) and cell == crit  # the board's limp trip is the cells' bottom
    assert B.with_bounds(text, had, t.floor_mv) == text  # learned.toml holds them exactly as the command writes them
    # a failure that raises the floor: every limit moves with it
    bnd = {k: lowpack.Bound(**vars(v)) for k, v in had.items()}
    bnd["board_restart"] = lowpack.Bound(0, 0, 5600, 40, 1234, "rear_up frame 4 (rise)")
    assert lowpack.bounds([], bnd, cell, ["board_restart"]).floor_mv == max(cell, 5600)
    t2 = B.refloor(B.Table(5000, 6600, 1, {"hi": B.Entry(5300, 2, 1, 1, 2, 5)}, 5000), 5600)
    assert t2.floor_mv == 5600 and t2.pack_floor_mv == 5600 and t2.moves["hi"].limit_mv == 5900
    out = B.with_bounds(text, bnd, 5600)
    assert "move_floor_mv = 5600" in out and 'failed_move = "rear_up frame 4 (rise)"' in out
    _, _, back = B.read_bounds(out)
    assert back["board_restart"] == bnd["board_restart"]


def test_a_cut_save_leaves_every_earlier_block_readable():
    """A power cut in the middle of a save leaves the file cut anywhere in its last block (FAT keeps the size
    of the last close): every block before the cut reads whole, with nothing damaged."""
    recs = [tel(T0 + i * 20000, i) for i in range(3000)]
    data = blocks(recs, open_last=False)
    whole = flight.parse_blocks(data)
    n = len(whole.blocks)
    assert n >= 3
    starts = [b.offset for b in whole.blocks]
    for cut in (starts[1] + 1, starts[1] + 37, starts[2] - 1, starts[2] + HEADER // 2, len(data) - 1):
        s = flight.parse_blocks(data[:cut])
        good = [b for b in s.blocks if not b.problem]
        assert not s.bad_blocks
        assert [b.seq for b in good] == [b.seq for b in whole.blocks if b.offset + b.used <= cut]
        kept = sum(b.records for b in good)
        assert len(s.telemetry()) >= kept


def test_a_conversion_of_the_other_input_is_no_reading_of_the_pack():
    """Boot 46: the board's tick wraps and BATTERY_RAW has its reference twice (219 and 219), 2.2 V to whoever believes it;
    boot 47: the first conversion after the board's restart has the pack twice (825 and 826). The pack was never under
    8.1 V in the one and 8.3 in the other, by every tool that says its lowest."""
    for boot, least, bad in ((46, 8100, 2), (47, 8300, 1)):
        s = flight.load(kilo_spec.DIR.parent / "data" / f"rec-card-b{boot}.krec")
        raws = [f.msg for f in s.frames if f.direction == "rx" and isinstance(f.msg, P.BatteryRaw)]
        assert sum(abs(m.pack_counts - m.supply_counts) < 100 for m in raws) == bad
        at, seen = B.replayed(s)
        assert len(at) == len(seen) == len(raws) - bad
        assert min(v for _, v in B.pack(s)) >= least and min(v for _, v in B.readings(s)) >= least
        assert lowpack.of_stream(s).low.true_mv >= least and card.of_stream(s)["battery_low_mv"] >= least


def test_the_filter_is_not_undone_across_a_restart_of_the_board():
    """Boot 39's board started again after 53 minutes, before BATTERY_RAW: what is worked out of its readings stays by them."""
    s = flight.load(kilo_spec.DIR.parent / "data" / "rec-card-b39.krec")
    at = [f.t_us for f in s.frames if f.direction == "rx" and isinstance(f.msg, P.Hello)][1]
    said, own = dict(B.readings(s)), B.pack(s)
    near = [abs(v - said[t]) for t, v in own if at <= t < at + 2_000_000 and t in said]
    assert near and max(near) < 150


def test_the_pack_has_not_been_run_to_its_end():
    """What a bound or the plan rests on is a reading of the pack: none under 6 V, so the measurement is still to be made."""
    for k, b in kilo_spec.load()["battery"]["bounds"].items():
        assert b["survived_mv"] > 6000, k
    kept = learning.Kept.read((kilo_spec.DIR.parent / "data" / learning.KEPT).read_text())
    (row,) = [r for r in plan.read(kilo_spec.DIR.parent / "data") if r.name == "pack_to_its_end"]
    assert plan.answered(row, kept) is False
