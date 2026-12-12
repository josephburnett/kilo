"""kilo.logs.learn: what every recording can still teach the model, on small made-up recordings: a play's
servo load, servo and margin from the mind's watch MARK and its outcome; the strength fit and its refusal
when the plays are too few; the margin's separation or overlap; the rested voltage against the time in each
state; the board's correction per held pose; a trot's diagonals and their tip against the model's pendulum;
the fixtures' plays and their place beside the recordings'."""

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


def test_the_margin_keeps_the_own_path_apart_and_counts_the_verdict():
    """The rear-up goes over by its servos and its stand, which its own checks judge: listed, not in the
    separation; the predictor's verdict where it was asked, against how each play ended."""
    held = [_fact(0.5, 7800, "held", margin=m, t=i) for i, m in enumerate((8, 9, 10, 11, 12))]
    over = [_fact(0.5, 7800, "fell", margin=m, t=10 + i) for i, m in enumerate((2, 3, 4, 5, 6))]
    for i, p in enumerate(held + over):
        p.move, p.tips = "kick", (i == 0 or i >= 7)  # one that held refused; three of those that went over
    own = _fact(1.5, 7800, "off balance", "roll -13.5 deg past 9.0", margin=30.0, t=99)
    own.own_path = True
    mg = learn.margin(held + over + [own])
    assert mg["rule"] == 7.0 and mg["held"] == 5 and mg["over"] == 5 and mg["own_path"] == {"held": 0, "over": 1}
    assert mg["verdict"] == {"asked": 10, "over_refused": 3, "over_passed": 2, "held_refused": 1, "held_passed": 4}
    text = learn.format_report({"margin": mg}, ("margin",))
    assert "own path" in text and "apart: 0 held, 1 went over" in text
    assert "of those that went over it refuses 3 and plays 2; of those that held it refuses 1 and plays 4" in text


def test_the_held_poses_against_today_s_model():
    """Each run of frames on one support held, measured - model, by move and support: the mean and spread
    between runs, the model's attitude, the boots."""
    def run(move, boot, sup, d_roll, t=0):
        return learn.HeldRun(move, boot, t, (1, 4), sup, 1.2, 30, 26.0, -9.0, 0.2, d_roll, "held")

    po = learn.poses([run("hi", 26, 0b01110, 6.2), run("hi", 26, 0b01110, 7.2, 1), run("scratch", 27, 0b00111, -3.4)])
    assert po["runs"] == 3 and [(p["move"], p["support"], p["runs"]) for p in po["poses"]] == \
        [("hi", "left front up", 2), ("scratch", "left hind up", 1)]
    hi = po["poses"][0]
    assert hi["d_roll"]["mean"] == pytest.approx(6.7) and hi["d_roll"]["sd"] == pytest.approx(0.71, abs=0.01)
    assert hi["model_roll"] == -9.0 and hi["boots"] == [26] and po["poses"][1]["d_roll"]["sd"] is None
    text = learn.format_report({"poses": po}, ("poses",))
    assert "| hi | left front up | 2 | 26 | +26.0 | -9.0 | +0.20 +- 0.00 | +6.70 +- 0.71 |" in text
    assert "| scratch | left hind up | 1 | 27 |" in text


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


def _trot(n: int = 120, speed: float = 144.0, land: float = 13.0, amp: float = 2.0) -> walkrec.Walk:
    """A straight trot of n ticks: 8-tick swings (7 two-foot ticks, the touchdown and one more four-foot tick),
    each pair landing `land` mm ahead and carried back at the speed, the lifted feet 8 mm up at mid-swing,
    the roll a sine of the cycle's length (18 ticks: two diagonals of opposite sign), so that every diagonal
    rocks alike."""
    import math

    w = walkrec.Walk()
    w.marks.append(walkrec.Mark(0, "walk", {"mind_build": "test"}))
    w.marks.append(walkrec.Mark(0, "stream", {"tick": "0", "pattern": "trot", "dir": "forward", "speed": str(speed),
                                              "stride_mm": "27.4", "swing_ticks": "8"}))
    w.marks.append(walkrec.Mark(n * 20_000, "stop", {"tick": str(n)}))
    down_at = [0, 0, 0, 0]
    for t in range(n):
        ph = t % 18
        sup = 0b0101 if ph < 7 else 0xF if ph < 9 else 0b1010 if ph < 16 else 0xF
        xs, zs = [], []
        for leg in range(4):
            if sup >> leg & 1:
                if t > 0 and not (prev >> leg & 1):
                    down_at[leg] = t
                xs.append(land - speed * 0.02 * (t - down_at[leg]))
                zs.append(76.0)
            else:
                i = ph if ph < 7 else ph - 9
                xs.append(0.0)
                zs.append(76.0 - 8.0 * math.sin(math.pi * (i + 0.5) / 7))
        prev = sup
        roll = amp * math.sin(2 * math.pi * t / 18)
        w.plans.append((t * 20_000, P.WalkPlan(tick=t, sent=1, lifting=0, support=sup, margin=0, plan_pitch=0,
                                               plan_roll=0, pitch=0, roll=0)))
        w.frames.append(walkrec.Frame(t * 20_000, "tx", 0, 0, b"", P.Pose(
            epoch=0, tick=t, flags=0, leg=[round(v * 4) for x, z in zip(xs, zs) for v in (x, z)],
            head=[-32768] * 3, pitch=0, roll=0, support=sup)))
        w.frames.append(walkrec.Frame(t * 20_000 + 5000, "rx", 0, 0, b"", P.Telemetry(
            tick=t, roll=round(roll * 16), mode=int(P.Mode.STREAM))))
    return w


def test_a_trot_s_diagonals_and_their_tip_against_the_model():
    import math

    ds = learn.diagonals_of(_trot(), 9, "x.krec")
    # the diagonals from 30 ticks on whose window (k-1 .. k+11) ends before the stop's last 10 ticks
    assert len(ds) == 9 and {d.sign for d in ds} == {1, -1}
    d = ds[0]
    assert (d.direction, d.speed_mm_s, d.swing_ticks, d.boot, d.build) == ("forward", 144.0, 8, 9, "test")
    assert d.land_mm == pytest.approx(13.0) and d.lift_mm == pytest.approx(8.0, abs=0.01) and len(d.roll) == 12
    # every diagonal rocks alike: the signed roll is the same sine from its tick before
    k = d.tick
    m = [math.sin(2 * math.pi * (k - 1 + i) / 18) * d.sign * 2.0 for i in range(12)]
    m = [x - sum(m) / 12 for x in m]
    want = (max(m) - min(m)) / 2 * (1 if m[9] > m[0] else -1)
    assert learn.rock_tip(ds) == pytest.approx(want, abs=0.05)
    # the same diagonal from a second file is the same key; a steered trot has none
    assert learn.diagonals_of(_trot(), 9, "y.krec")[0].key == d.key
    steered = _trot()
    steered.marks[1].fields["steer"] = "0.25"
    assert learn.diagonals_of(steered) == []
    rk = learn.rock(ds)
    (g,) = rk["groups"]
    assert (g["build"], g["boots"], g["diagonals"], g["swing_ticks"], g["lift_mm"]) == ("test", [9], 9, 8, 8)
    assert g["tip_deg"] == pytest.approx(learn.rock_tip(ds), abs=0.005)
    from kilo.planner.model import BodyModel
    c = rk["catch_deg"]
    assert g["model_deg"] == pytest.approx(c * math.tanh(BodyModel().trot_rock_deg(8, 144.0, 13.0) / c), abs=0.01)
    assert "needs 3" in rk["why"] and "short_best_extra_ms" not in rk
    text = learn.format_report({"rock": rk}, ("rock",))
    assert "the trot's rock" in text and "| test | 9 | forward | 144.0 |" in text


def test_the_boot_check_prints_the_five_readings():
    s = _stream()
    _tel(s, 0, 40, 8000)
    _play(s, "rear_up", 3, 30, 32, "DONE", WATCH)
    c = boot.check(_sorted(s))
    assert set(c["learn"]) >= {"strength", "margin", "charge", "corrections", "rock"}
    assert c["learn"]["strength"]["plays"][0]["load_kgcm"] == 1.45
    text = boot.format_check(c, "b7")
    assert "what this boot teaches the model" in text and "| b7 30s | rear_up | 5.6 | held |" in text
