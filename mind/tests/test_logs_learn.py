"""kilo.logs.learn: what every recording can still teach the model, on small made-up recordings: a play's
servo load, servo and margin from the mind's watch MARK and its outcome; the strength fit and its refusal
when the plays are too few; the margin's separation or overlap; the rested voltage against the time in each
state; the board's correction per held pose; the fixtures' plays and their place beside the recordings'."""

from __future__ import annotations

import re

import pytest

from kilo.logs import boot, flight, learn, walkrec
from kilo.protocol import kilo_protocol as P

S = 1_000_000
SERVOS = int(P.TelemetryFlags.SERVOS_POWERED)


def _stream(boot_no: int = 7, seq0: bool = True) -> flight.Stream:
    s = flight.Stream(meta={"boot": boot_no})
    s.blocks.append(flight.Block(0 if seq0 else 3, boot_no, 0, 100, 1, 0, 0, 0, 100))
    return s


def _tel(s: flight.Stream, t0: float, t1: float, mv=8000, nose_up: float = -2.3, roll: float = 0.5,
         corr_nose_up: float = 0.0, ref_nose_up: float | None = None, mode: int = int(P.Mode.IDLE),
         flags: int = SERVOS) -> None:
    """TELEMETRY every 40 ms from t0 to t1 (s); mv a constant or a function of t."""
    t = t0
    while t < t1:
        v = mv(t) if callable(mv) else mv
        s.frames.append(walkrec.Frame(int(t * S), "rx", 0, 0, b"", P.Telemetry(
            pitch=round(-nose_up * 16), roll=round(roll * 16), batt_mv=int(v), mode=mode, flags=flags,
            corr_pitch=round(-corr_nose_up * 16),
            ref_pitch=0 if ref_nose_up is None else round(-ref_nose_up * 16),
            ref_roll=0 if ref_nose_up is None else round(roll * 16))))
        t += 0.04


def _sorted(s: flight.Stream) -> flight.Stream:
    s.frames.sort(key=lambda f: f.t_us)
    s.marks.sort(key=lambda m: m.t_us)
    s.logs.sort(key=lambda g: g.t_us)
    return s


def _play(s: flight.Stream, name: str, run: int, t0: float, t1: float, end: str, watch: dict[str, str],
          guard: str = "") -> None:
    s.marks.append(walkrec.Mark(int(t0 * S) - 10_000, "trick", {"id": str(run), "trick": name}))
    s.logs.append(flight.LogRec(int(t0 * S), 1, f"trick {name}: playing (id {run}, speed 64/64)"))
    if guard:
        s.logs.append(flight.LogRec(int(t1 * S) - 20_000, 2, f"trick {name}: {guard}: stopping"))
    s.logs.append(flight.LogRec(int(t1 * S), 1, f"trick {name}: {end} after 2000 ms (expected 100 ticks, 9 keys)"))
    s.marks.append(walkrec.Mark(int(t1 * S), "watch", watch))
    s.marks.append(walkrec.Mark(int(t1 * S), "end", {"reason": end, "why": guard}))


WATCH = {"off_balance": "0", "refused": "0", "worst": "31", "at_ms": "900", "frame": "3", "roll": "12",
         "model_roll": "0", "nose_up": "-10", "model_nose_up": "0", "load": "145", "over": "263", "overload": "1",
         "adapted": "0", "joint": "5", "margin": "56"}


def test_a_play_s_load_servo_and_margin_from_the_watch_mark():
    s = _stream()
    _tel(s, 0, 40, lambda t: 8000 if t < 30 else 7700)
    _play(s, "rear_up", 3, 30, 32, "STOPPED", dict(WATCH, off_balance="1"),
          guard="off the path in tall: nose up 42.8 deg, the model 30.3 (band 12.0)")
    _play(s, "hi", 4, 35, 37, "DONE", dict(WATCH, load="61", joint="3", margin="92"))
    ps = learn.plays_of(_sorted(s), "x.krec")
    assert [p.move for p in ps] == ["rear_up", "hi"]
    r, h = ps
    assert r.boot == 7 and r.run == 3 and r.rested_mv == 8000 and r.low_mv == 7700
    assert r.load_kgcm == 1.45 and r.load_joint == "rb shoulder" and r.over_s == 2.63 and r.margin_mm == 5.6
    assert r.outcome == "off balance" and r.why.startswith("off the path in tall")
    assert r.numbers_from == "the mind's watch" and r.worst_deg == 3.1
    # it rose above the model's nose up: the legs carried him at least as far as asked
    assert learn.held_or_sagged(r) == "held"
    assert h.outcome == "held" and h.load_joint == "lf shoulder" and h.margin_mm == 9.2


def _fact(load: float, mv: int, outcome: str, why: str = "", margin: float | None = None, t: int = 0):
    return learn.PlayFact("rear_up", 30, t, t / 1e6, "?", outcome, why, rested_mv=mv, load_kgcm=load,
                          margin_mm=margin)


def test_what_a_play_says_of_strength():
    assert learn.held_or_sagged(_fact(1.4, 7900, "off balance", "off the path in rise2: 11.8, the model 24.0")) == "sagged"
    assert learn.held_or_sagged(_fact(1.4, 7900, "off balance", "its guard 'up': nose up short of its window")) == "sagged"
    assert learn.held_or_sagged(_fact(1.4, 7900, "off balance", "roll -12.6 deg past 9.0")) == "-"
    assert learn.held_or_sagged(_fact(1.4, 7900, "stopped")) == "-"
    f = _fact(1.0, 7900, "off balance")
    f.worst_nose_up, f.worst_roll = -9.0, 2.0
    assert learn.held_or_sagged(f) == "sagged"
    f.worst_nose_up = 9.0
    assert learn.held_or_sagged(f) == "-"


def test_strength_too_few_then_a_fit():
    few = [_fact(1.2, 7800, "held"), _fact(1.4, 7600, "off balance", "nose up short of its window")]
    st = learn.strength(few, 0.9)
    assert st["fit"] is None and "too few to fit" in st["why"]
    assert st["bounds"] == {"held_most_kgcm": 1.2, "gave_least_kgcm": 1.4}
    # enough of each, but every play that held carried less than every one that sagged: the bracket, no fit
    parted = [_fact(0.7 + 0.08 * i, 7300 + 100 * i, "held", t=i) for i in range(5)] + \
        [_fact(1.43, 7800 + 30 * i, "off balance", "nose up short of its window", t=10 + i) for i in range(5)]
    st = learn.strength(parted, 0.9)
    assert st["fit"] == {"separates": True} and st["bounds"] == {"held_most_kgcm": 1.02, "gave_least_kgcm": 1.43}
    # gives way past 1.0 kg cm at 7400 mV, 0.5 kg cm more per volt; the plays straddle it
    plays, t = [], 0
    for mv in range(7000, 8201, 200):
        edge = 1.0 + 0.5 * (mv - 7400) / 1000
        for d in (-0.3, -0.15, -0.05, 0.05, 0.15, 0.3):
            t += 1
            gave = d > 0 if abs(d) > 0.1 else d < 0  # a little overlap: a finite fit
            plays.append(_fact(round(edge + d, 3), mv, "off balance" if gave else "held",
                               "nose up short of its window" if gave else "", t=t))
    st = learn.strength(plays, 0.9)
    f = st["fit"]
    assert f is not None and not f["separates"]
    assert f["kgcm_at_7400"] == pytest.approx(1.0, abs=0.1)
    assert f["kgcm_per_volt"] == pytest.approx(0.5, abs=0.3) and f["kgcm_per_volt_sd"] > 0


def test_the_margin_separates_or_overlaps():
    held = [_fact(0.5, 7800, "held", margin=m, t=i) for i, m in enumerate((8, 9, 10, 11, 12))]
    over = [_fact(0.5, 7800, "fell", margin=m, t=10 + i) for i, m in enumerate((2, 3, 4, 5, 6))]
    mg = learn.margin(held + over)
    assert mg["rule"] == 7.0 and not mg["overlap"] and mg["held"] == 5 and mg["over"] == 5
    mg = learn.margin(held + over + [_fact(0.5, 7800, "off balance", margin=9.5, t=99)])
    assert mg["rule"] is None and mg["overlap"] and "no margin separates" in mg["why"] and mg["over_most_mm"] == 9.5
    mg = learn.margin(held[:2] + over[:1])
    assert mg["rule"] is None and "too few" in mg["why"]


def test_the_rested_voltage_against_time_in_each_state():
    s = _stream()
    # standing 0..300 s, falling 60 mV a minute; then limp 300..600 s, falling 20 mV a minute
    _tel(s, 0, 300, lambda t: 8000 - t)
    _tel(s, 300, 600, lambda t: 7700 - (t - 300) / 3, flags=0, mode=int(P.Mode.LIMP))
    bc = learn.charge_of(_sorted(s), "x.krec")
    assert bc is not None and bc.boot == 7 and bc.first_mv > bc.last_mv
    ch = learn.charge([bc], learn.spec_numbers()["battery"])
    assert set(ch["states_fitted"]) == {"standing", "limp"}
    assert ch["slopes"]["standing"]["mv_per_min"] == pytest.approx(60, abs=3)
    assert ch["slopes"]["limp"]["mv_per_min"] == pytest.approx(20, abs=3)
    assert not ch["curve_enough"] and ch["widest_mv"] == pytest.approx(400, abs=10)
    # one spell each, listed with its own fall
    assert [(sp["state"], round(sp["mv_per_min"])) for sp in ch["spells"]] == [("standing", 60), ("limp", 20)]
    text = learn.format_report(dict(ch=None, charge=ch), ("charge",))
    assert re.search(r"standing (59|60|61)\.\d mV/min", text) and "not enough to measure the curve" in text
    assert "too few boots for a spread" in text
    # limp only below a full pack, at a level no other state ties to it: its own fall there, said so
    assert ch["slopes"]["limp"]["untold_s"] > 100 and "whose factor is not told" in text
    # REST asked and lying level (as Kilo has lain): lying, not standing by the attitude; STAND asked: standing
    s3 = _stream()
    s3.frames.append(walkrec.Frame(0, "tx", 0, 0, b"", P.SetPosture(posture=int(P.Posture.STAND), transition_ticks=50)))
    s3.frames.append(walkrec.Frame(200 * S, "tx", 0, 0, b"", P.SetPosture(posture=int(P.Posture.REST), transition_ticks=50)))
    _tel(s3, 0, 400)
    seen = {st for _, st, _ in learn.states_of(_sorted(s3))[:4000]}, {st for _, st, _ in learn.states_of(s3)[6000:]}
    assert seen == ({"standing"}, {"lying"})
    # no boot start in the recording: no charge from it
    s2 = _stream(seq0=False)
    _tel(s2, 0, 60)
    assert learn.charge_of(_sorted(s2)) is None


def test_a_state_seen_only_on_a_low_pack_is_not_charged_with_the_pack_s_steepening():
    # the pack falls twice as fast for the same work at 7300..7500 mV as on a full pack. Standing draws 20 mV
    # a minute's worth on a full pack (one boot) and 40 on the low one (another); light sleep, only on the low
    # pack, falls 20 there: 10 on a full pack. A fit blind to the level gives sleep the steepening.
    a = _stream(7)
    _tel(a, 0, 300, lambda t: 8000 - t / 3)
    b = _stream(8)
    _tel(b, 0, 150, lambda t: 7490 - t * 40 / 60)
    _tel(b, 150, 390, lambda t: 7390 - (t - 150) / 3, flags=0, mode=int(P.Mode.LIMP))
    b.logs.append(flight.LogRec(150 * S, 1, "power: light sleep (30 s after A7 with nothing else): servos off (LIMP)"))
    boots = [learn.charge_of(_sorted(a), "a.krec"), learn.charge_of(_sorted(b), "b.krec")]
    assert boots[1].servo_steps == [150.0]
    ch = learn.charge(boots, learn.spec_numbers()["battery"])
    assert set(ch["states_fitted"]) == {"standing", "asleep"}
    assert ch["slopes"]["standing"]["mv_per_min"] == pytest.approx(20, abs=1.5)
    assert ch["slopes"]["asleep"]["mv_per_min"] == pytest.approx(10, abs=1.5)
    assert ch["slopes"]["asleep"]["full_s"] == 0
    f = {x["level"]: x for x in ch["level_factors"]}
    assert f["7300..7500"]["fitted"] and f["7300..7500"]["factor"] == pytest.approx(2.0, abs=0.15)
    assert not f["7500..7700"]["fitted"]
    text = learn.format_report(dict(charge=ch), ("charge",))
    assert "0 s on a full pack: its number there rests on the factors" in text


def test_the_board_s_correction_per_held_pose():
    s = _stream()
    s.frames.append(walkrec.Frame(0, "tx", 0, 0, b"", P.SetPosture(posture=int(P.Posture.STAND), transition_ticks=50)))
    # four holds of STAND (gaps break them), the board holding the nose up about 1 degree, the sensor 2 low
    for i, c in enumerate((1.0, 0.9375, 1.0625, 1.0)):
        _tel(s, 2 + 4 * i, 5.5 + 4 * i, corr_nose_up=c, nose_up=-2.0, ref_nose_up=0.0)
    holds = learn.holds_of(_sorted(s), "x.krec")
    assert [h.pose for h in holds] == ["STAND"] * 4
    co = learn.corrections(holds)
    (row,) = co["poses"]
    assert row["holds"] == 4 and row["corr_nose_up"]["mean"] == pytest.approx(1.0, abs=0.01)
    assert row["off_nose_up"]["mean"] == pytest.approx(-2.0, abs=0.01)
    whats = {o["what"] for o in row["off_zero"]}
    assert whats == {"corr_nose_up", "off_nose_up"}
    assert "imu_pitch_deg" in row["off_zero"][0]["points_at"]


def test_a_stretch_held_in_several_files_counts_once():
    def hold(pose, t, s, n, boot=7, src="rec-card-b7.krec"):
        return learn.Hold(pose, "posture", boot, int(t * S), s, n, 1.0, 0.0, -2.0, 0.0, src)

    whole = hold("STAND", 100, 6.0, 150)
    # the same stretch in a run file that starts inside it and holds no SET_POSTURE: named by the attitude
    run = hold("STAND (by attitude)", 102, 4.0, 100, src="run-b7-102s-walk-3.krec")
    later = hold("STAND (by attitude)", 106.5, 3.0, 75, src="run-b7-102s-walk-3.krec")  # after it: its own
    other_boot = hold("STAND", 100, 6.0, 150, boot=8)
    kept = learn.once_each([run, later, whole, other_boot, whole])
    assert kept == [whole, later, other_boot]


def test_a_recording_s_play_replaces_the_fixture_s():
    fx = learn.PlayFact("rear_up", 21, 47 * S, 47.0, "?", "off balance", margin_mm=1.4, load_kgcm=1.4)
    rec = learn.PlayFact("rear_up", 21, 47_300_000, 47.3, "STOPPED", "off balance")
    assert learn.merge_fixtures([rec], [fx]) == [fx]  # the recording has no numbers: the fixture's
    rec.margin_mm = 1.6
    assert learn.merge_fixtures([rec], [fx]) == [rec]
    other = learn.PlayFact("rear_up", 22, 47 * S, 47.0, "?", "fell")
    assert len(learn.merge_fixtures([other], [fx])) == 2


def test_the_fixtures_plays_have_the_predictor_s_numbers():
    plays, bad = learn.fixture_plays()
    assert not bad
    boots = {p.boot for p in plays}
    assert {2, 20, 21, 22, 25} <= boots
    assert all(p.margin_mm is not None and p.load_kgcm is not None for p in plays)
    b21 = [p for p in plays if p.boot == 21 and p.move == "rear_up"]
    assert len(b21) == 4 and all(p.rested_mv for p in b21)
    assert sum(learn.held_or_sagged(p) == "sagged" for p in b21) == 3
    # the face wash and the pee carry their play's time since boot: the card recording's own play (with its
    # numbers) takes their place instead of counting twice
    pee = next(p for p in plays if p.move == "alive_pee_sit")
    assert pee.uptime_s == pytest.approx(232.78, abs=0.01)
    rec = learn.PlayFact("alive_pee_sit", 21, 232_776_007, 232.78, "DONE", "off balance", margin_mm=2.1)
    assert learn.merge_fixtures([rec], [pee]) == [rec]


def test_the_boot_check_prints_the_four_readings():
    s = _stream()
    _tel(s, 0, 40, 8000)
    _play(s, "rear_up", 3, 30, 32, "DONE", WATCH)
    c = boot.check(_sorted(s))
    assert set(c["learn"]) >= {"strength", "margin", "charge", "corrections"}
    assert c["learn"]["strength"]["plays"][0]["load_kgcm"] == 1.45
    text = boot.format_check(c, "b7")
    assert "what this boot teaches the model" in text and "| b7 30s | rear_up | 5.6 | held |" in text
