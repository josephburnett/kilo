"""What the pack fell to in a boot, and every sign that something failed on it (protocol/spec.toml
[battery.bounds]).

The board's battery reading (TELEMETRY ``batt_mv``) is filtered with a time constant of 1.55 s, so it lags
a dip. The true voltage is the reading with the filter undone: the reading plus the time constant times its
slope (the slope fitted over ``WINDOW_S`` either side). Both are given everywhere.

The signs, by kind (the kinds of [battery.bounds]; ``board_low`` and ``board_warn`` are shown, not tabled):

- ``board_limp``: the board's CRITICAL trip (EVENT LOW_BATTERY 3): limp until a restart;
- ``board_low``, ``board_warn``: its LOW trip (lies down, refuses motion) and its warning (EVENT LOW_BATTERY
  2, 1);
- ``board_restart``: the board started again while the Pi ran (the mind's "body rebooted" with reset cause
  COLD or WARM_UNEXPECTED: a brown-out keeps the board's RAM and reads as WARM_UNEXPECTED); the voltage is
  the last reading before it;
- ``pi_undervoltage``: the Pi's firmware flagged its supply low (the mind's "power: the Pi's supply:
  under-voltage now", or "... between two looks", asked once a second);
- ``pi_restart``: this boot's mind found the board up much longer than itself (the mind's "power: the Pi
  started again while the board kept its power"): the Pi lost its supply and came back, or a kernel update
  rebooted it (the previous boot's log then says so, and it is not a sign). It belongs to the previous boot;
  its voltage is the last that boot's recording holds, up to a second before the failure (a kernel that
  wrote the card only between moves left nothing from the move that dropped the Pi): the true voltage at
  the failure was lower;
- ``servo_gave_way``: a play that sagged below the model's path (kilo.logs.learn.held_or_sagged); its
  voltage is the lowest during the play.

How a boot ended: every boot ends by a power cut (Kilo has no shutdown), so an end alone is not a sign. The
last reading, the last move and whether a move was under way at the last record are given; a move cut off
is a sign only with the next boot's ``pi_restart``, as the card holds at most what was recorded a second
before the power went (kernel record/saver.h).

A failure sign is "within reach" of a low when it came no more than ``REACH_S`` after it (or before it: the
board's trips judge the filtered reading, which lags).
"""

from __future__ import annotations

import re
from dataclasses import asdict, dataclass, field
from typing import Any

from kilo.protocol import kilo_protocol as P

BATT_TAU_S = 1.55  # the board's filter (body/src/core/battery.h): alpha 1/16 at 10 Hz
WINDOW_S = 0.3     # the slope of the reading: fitted over this either side
REACH_S = 5.0      # a sign this close to a low is the low's
KINDS = ("board_limp", "board_restart", "pi_undervoltage", "pi_restart", "servo_gave_way")
SHOWN = ("board_low", "board_warn")
_REBOOT = re.compile(r"^body rebooted: .*\(reset cause (\w+)\)")
_PI_RESTART = re.compile(r"^power: the Pi started again while the board kept its power")
_PI_FLAG = re.compile(r"^power: the Pi's supply: (.*?) (?:now|between two looks, gone now) \(get_throttled (0x[0-9a-f]+)\)")
_PI_FLAG_READ = "power: the Pi's supply"
_SCALE = re.compile(r"^body STATS: .* batt_scale (\d+) pm")
_UPDATE = re.compile(r"update.*(DONE|reboot)|asked for a reboot|^rebooting \(", re.I)  # a restart someone asked for


@dataclass
class Sign:
    kind: str
    boot: int
    t_us: int
    uptime_s: float
    filtered_mv: int | None
    true_mv: int | None
    playing: str
    text: str


@dataclass
class Low:
    t_us: int
    uptime_s: float
    true_mv: int
    filtered_mv: int
    playing: str


@dataclass
class Ending:
    t_us: int
    uptime_s: float
    filtered_mv: int | None
    true_mv: int | None
    mid_move: bool          # a move or walk was under way at the last record
    playing: str            # what played at the last record ("at rest" when nothing)
    last_move: str          # the last move or walk begun, and when
    update: bool            # the boot's log ends by installing a kernel update (the reboot is the update's)


@dataclass
class BootLowPack:
    boot: int
    source: str
    low: Low | None
    signs: list[Sign] = field(default_factory=list)
    ending: Ending | None = None
    flag_read: bool = False   # the mind read the Pi's under-voltage flag once a second (builds that do)
    held_low_mv: int | None = None  # the lowest true voltage during a play that held the model's path
    scale_min_pm: int | None = None  # the least the board scaled its reading for its own supply (STATS)
    scale_min_s: float | None = None

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


# ---- the voltage ----------------------------------------------------------------------------------------

def readings(s: Any) -> list[tuple[int, int]]:
    """(t_us, batt_mv) of every TELEMETRY with a pack reading (not on USB power)."""
    nb = int(P.TelemetryFlags.NO_BATTERY)
    return [(t, int(m.batt_mv)) for t, m in s.telemetry() if m.batt_mv and not (int(m.flags) & nb)]


def true_series(bat: list[tuple[int, int]]) -> list[tuple[int, int]]:
    """(t_us, the true voltage) at every reading: the reading plus BATT_TAU_S times its slope, the slope a
    least-squares fit over WINDOW_S either side."""
    out: list[tuple[int, int]] = []
    w = int(WINDOW_S * 1e6)
    lo = 0
    n = len(bat)
    hi = 0
    for i, (t, v) in enumerate(bat):
        while bat[lo][0] < t - w:
            lo += 1
        while hi < n and bat[hi][0] <= t + w:
            hi += 1
        pts = bat[lo:hi]
        if len(pts) < 3:
            out.append((t, v))
            continue
        mt = sum(p[0] for p in pts) / len(pts)
        mv = sum(p[1] for p in pts) / len(pts)
        d = sum((p[0] - mt) ** 2 for p in pts)
        slope = (sum((p[0] - mt) * (p[1] - mv) for p in pts) / d * 1e6) if d > 0 else 0.0  # mV/s
        out.append((t, round(v + BATT_TAU_S * slope)))
    return out


def _at(series: list[tuple[int, int]], t_us: int) -> int | None:
    """The value at or just before t_us (the first after it if none before)."""
    prev = None
    for t, v in series:
        if t > t_us:
            return prev if prev is not None else v
        prev = v
    return prev


def _lowest_near(series: list[tuple[int, int]], t_us: int, before_s: float, after_s: float) -> int | None:
    vs = [v for t, v in series if t_us - before_s * 1e6 <= t <= t_us + after_s * 1e6]
    return min(vs) if vs else None


# ---- what played ----------------------------------------------------------------------------------------

def _trick_name(s: Any, run_id: int) -> str:
    m = next((m for m in s.marks if m.word == "trick" and m.fields.get("id") == str(run_id)), None)
    return m.fields.get("trick", "a move") if m is not None else "a move"


def playing(s: Any, t_us: int) -> str:
    """What played at t_us: "rear_up frame 4 (gather)", "a walk", "at rest"."""
    for r in s.runs:
        if r.begin_us is None or t_us < r.begin_us or (r.end_us is not None and t_us > r.end_us):
            continue
        if r.kind == "walk":
            w = next((m for m in s.marks if m.word == "walk" and r.begin_us - 1_000_000 <= m.t_us <= r.begin_us + 1_000_000),
                     None)
            pat = w.fields.get("pattern") if w is not None else None
            return f"a walk ({pat})" if pat else "a walk"
        name = _trick_name(s, r.id)
        try:
            from kilo.logs import trickrec

            tr = trickrec.trick_run(s, r)
            if tr.play_us is not None and t_us >= tr.play_us:
                at = (t_us - tr.play_us) / 1e6
                for k in trickrec.keyframes(tr):
                    if k.start_s <= at < k.end_s:
                        return f"{name} frame {k.index} ({k.name}), {at:.2f} s in"
                return f"{name}, {at:.2f} s in (after its frames)"
            return f"{name} (before it played)"
        except (ValueError, KeyError, IndexError, AttributeError):
            return name
    return "at rest"


def from_dict(d: dict[str, Any]) -> BootLowPack:
    """BootLowPack.to_dict's inverse."""
    b = BootLowPack(d["boot"], d["source"], Low(**d["low"]) if d.get("low") else None,
                    [Sign(**x) for x in d.get("signs", [])], Ending(**d["ending"]) if d.get("ending") else None,
                    d.get("flag_read", False), d.get("held_low_mv"), d.get("scale_min_pm"), d.get("scale_min_s"))
    return b


# ---- one boot -------------------------------------------------------------------------------------------

def _boot(s: Any) -> int | None:
    boots = {b.boot for b in s.blocks if b.boot and (not b.problem or b.problem == "cut")}
    return boots.pop() if len(boots) == 1 else None


def of_stream(s: Any, source: str = "") -> BootLowPack | None:
    """The boot's lowest true voltage, its signs and how it ended; None when the recording is of no single
    boot."""
    boot = _boot(s)
    if boot is None:
        return None
    bat = readings(s)
    tru = true_series(bat)
    out = BootLowPack(boot, source, None)
    if tru:
        t_low, v_low = min(tru, key=lambda x: (x[1], x[0]))
        out.low = Low(t_low, round(s.uptime_s(t_low), 2), v_low, _at(bat, t_low) or 0, playing(s, t_low))

    def sign(kind: str, t: int, text: str, true_mv: int | None = None, filtered: int | None = None) -> None:
        f = filtered if filtered is not None else _at(bat, t)
        v = true_mv if true_mv is not None else _lowest_near(tru, t, REACH_S, 0.2)
        out.signs.append(Sign(kind, boot, t, round(s.uptime_s(t), 2), f, v, playing(s, t), text))

    levels = {3: "board_limp", 2: "board_low", 1: "board_warn"}
    for f in s.frames:
        if f.direction == "rx" and isinstance(f.msg, P.Event) and f.msg.code == P.EventCode.LOW_BATTERY:
            k = levels.get(int(f.msg.arg))
            if k:
                sign(k, f.t_us, f"the board's {k.split('_')[1].upper()} trip (EVENT LOW_BATTERY {int(f.msg.arg)})")
    for g in s.logs:
        if (m := _REBOOT.match(g.text)) and m.group(1) in ("COLD", "WARM_UNEXPECTED") and any(
                g.t_us - 2_000_000 <= t <= g.t_us for t, _ in bat):
            sign("board_restart", g.t_us, g.text)  # it had been reading the pack: a restart under the Pi
        elif _PI_RESTART.match(g.text):
            sign("pi_restart", g.t_us, g.text)
        elif (m := _PI_FLAG.match(g.text)) and "under-voltage" in m.group(1):
            sign("pi_undervoltage", g.t_us, g.text)
        if g.text.startswith(_PI_FLAG_READ):
            out.flag_read = True
        if (m := _SCALE.search(g.text)) and int(m.group(1)) > 0 and (
                out.scale_min_pm is None or int(m.group(1)) < out.scale_min_pm):
            out.scale_min_pm, out.scale_min_s = int(m.group(1)), round(s.uptime_s(g.t_us), 1)
    try:
        from kilo.logs import learn

        runs = {r.id: r for r in s.runs}
        for p in learn.plays_of(s, source):
            r = runs.get(p.run) if p.run is not None else None
            end = r.end_us if r is not None and r.end_us is not None else p.t_us + int(REACH_S * 1e6)
            v = min((x for t, x in tru if p.t_us <= t <= end), default=None)
            hs = learn.held_or_sagged(p)
            if hs == "sagged":
                at = next((g.t_us for g in s.logs if p.t_us <= g.t_us <= end and g.text.startswith(f"trick {p.move}:")
                           and "stopping" in g.text), end)  # the guard's stop, else the play's end
                sign("servo_gave_way", at, f"{p.move} sagged below the model's path: {p.why or p.outcome}", v)
            elif hs == "held" and v is not None and (out.held_low_mv is None or v < out.held_low_mv):
                out.held_low_mv = v
    except (ValueError, KeyError, IndexError, AttributeError):
        pass
    out.signs.sort(key=lambda x: x.t_us)
    out.ending = ending(s, bat, tru)
    return out


def ending(s: Any, bat: list[tuple[int, int]], tru: list[tuple[int, int]]) -> Ending | None:
    t_last = s.t_last_us
    if t_last is None:
        return None
    runs = [r for r in s.runs if r.begin_us is not None]
    last = max(runs, key=lambda r: r.begin_us) if runs else None
    last_move = "none"
    if last is not None:
        last_move = (f"{'a walk' if last.kind == 'walk' else _trick_name(s, last.id)} at "
                     f"{s.uptime_s(last.begin_us):.1f} s" + ("" if last.end_us is not None else ", not ended"))
    tel = s.telemetry()
    mode_stream = bool(tel) and int(tel[-1][1].mode) == int(P.Mode.STREAM)
    open_run = last is not None and last.end_us is None
    upd = any(_UPDATE.search(g.text) for g in s.logs[-40:])
    return Ending(t_last, round(s.uptime_s(t_last), 2), bat[-1][1] if bat else None, tru[-1][1] if tru else None,
                  mode_stream or open_run, playing(s, t_last), last_move, upd)


def of_paths(paths: list[Any]) -> tuple[list[BootLowPack], list[str]]:
    """Every boot in the recordings (the widest recording of a boot kept: the card's whole boot over a run
    file), in boot order; the files that could not be read."""
    from kilo.logs import battery, flight

    best: dict[int, tuple[int, BootLowPack]] = {}
    bad: list[str] = []
    for path in battery.recordings(paths):
        try:
            s = flight.load(path)
        except (OSError, ValueError) as e:
            bad.append(f"{path}: {e}")
            continue
        b = of_stream(s, str(path))
        if b is None:
            continue
        width = (s.t_last_us or 0) - (s.t_first_us or 0)
        if b.boot not in best or width > best[b.boot][0]:
            best[b.boot] = (width, b)
    return [best[k][1] for k in sorted(best)], bad


def attach_restarts(boots: list[BootLowPack]) -> None:
    """A boot's pi_restart is the previous boot's failure: given the previous boot's last true voltage (when
    its recording is here, and it did not end by installing an update; then the sign is dropped)."""
    by = {b.boot: b for b in boots}
    for b in boots:
        keep = []
        for sg in b.signs:
            if sg.kind == "pi_restart":
                prev = by.get(b.boot - 1)
                if prev is not None and prev.ending is not None:
                    if prev.ending.update:
                        continue  # the reboot was the update's
                    sg.true_mv, sg.filtered_mv = prev.ending.true_mv, prev.ending.filtered_mv
                    sg.playing = (f"boot {prev.boot} ended {'mid-move: ' if prev.ending.mid_move else 'at rest: '}"
                                  f"{prev.ending.playing}; last move {prev.ending.last_move}")
            keep.append(sg)
        b.signs = keep


# ---- the bounds -----------------------------------------------------------------------------------------

@dataclass
class Bound:
    survived_mv: int = 0
    survived_boot: int = 0
    failed_mv: int = 0
    failed_boot: int = 0
    failed_ms: int = 0
    failed_move: str = ""


def bounds(boots: list[BootLowPack], had: dict[str, Bound] | None = None) -> dict[str, Bound]:
    """Per kind: the lowest true voltage survived (a boot's lowest with no sign of that kind within REACH_S of
    it; the Pi's flag only from builds that read it once a second; the Pi's restart only when the next boot is
    of such a build and says nothing of one; a servo's the lowest a play held its path at), and the highest true voltage at a sign of that kind; merged with ``had`` (the spec's), so
    that a write over fewer recordings loses nothing."""
    out = {k: Bound(**asdict(had[k])) if had and k in had else Bound() for k in KINDS}
    nxt = {b.boot: b for b in boots}
    for b in boots:
        for sg in b.signs:
            if sg.kind not in out or sg.true_mv is None:
                continue
            o = out[sg.kind]
            if sg.true_mv > o.failed_mv:
                boot = sg.boot - 1 if sg.kind == "pi_restart" else sg.boot
                o.failed_mv, o.failed_boot, o.failed_ms, o.failed_move = sg.true_mv, boot, sg.t_us // 1000, sg.playing
        if b.low is None:
            continue
        for k in KINDS:
            low = b.low.true_mv
            if k == "pi_undervoltage" and not b.flag_read:
                continue  # a build that does not read the flag
            if k == "pi_restart":
                n = nxt.get(b.boot + 1)
                if n is None or not n.flag_read or any(x.kind == "pi_restart" for x in n.signs):
                    continue  # the next boot is not here, cannot tell, or says the Pi went down in this one
            elif k == "servo_gave_way":
                if b.held_low_mv is None:
                    continue
                low = b.held_low_mv  # the lowest a play held its path at
            elif any(x.kind == k and abs(x.t_us - b.low.t_us) <= REACH_S * 1e6 for x in b.signs):
                continue
            o = out[k]
            if o.survived_mv == 0 or low < o.survived_mv:
                o.survived_mv, o.survived_boot = low, b.boot
    return out


def floor(cell_floor_mv: int, floor_from: list[str], bnd: dict[str, Bound]) -> int:
    """The move rule's floor: the cells' bottom, or the highest failure of a kind that raises it."""
    return max([cell_floor_mv] + [bnd[k].failed_mv for k in floor_from if k in bnd])


# ---- words ----------------------------------------------------------------------------------------------

def _mv(v: int | None) -> str:
    return "?" if v is None else f"{v}"


def format_boot(b: BootLowPack) -> list[str]:
    L = [f"boot {b.boot}:"]
    if b.low is not None:
        L.append(f"  lowest true {b.low.true_mv} mV (filtered {b.low.filtered_mv}) at {b.low.uptime_s:.1f} s, "
                 f"{b.low.playing}")
    else:
        L.append("  no pack reading (USB power, or no TELEMETRY)")
    for sg in b.signs:
        L.append(f"  {sg.kind.upper()} at {sg.uptime_s:.1f} s: true {_mv(sg.true_mv)} mV, filtered "
                 f"{_mv(sg.filtered_mv)}; {sg.playing}; {sg.text[:120]}")
    if b.scale_min_pm is not None and b.scale_min_pm < 1000:
        L.append(f"  the board's 5 V sagged with the pack: its reading scaled down to {b.scale_min_pm / 10:.1f} % at "
                 f"{b.scale_min_s:.1f} s")
    if not b.signs:
        L.append("  no failure sign" + ("" if b.flag_read else " (the Pi's under-voltage flag not read by this build)"))
    e = b.ending
    if e is not None:
        L.append(f"  ended at {e.uptime_s:.1f} s {'MID-MOVE' if e.mid_move else 'at rest'}: {e.playing}; "
                 f"last true {_mv(e.true_mv)} mV, filtered {_mv(e.filtered_mv)}; last move {e.last_move}"
                 + ("; the log ends by installing an update" if e.update else ""))
    return L


def format_bounds(bnd: dict[str, Bound], cell_floor_mv: int, floor_from: list[str], floor_mv: int) -> list[str]:
    L = [f"the hardware's bounds (true voltage; [battery.bounds]); the floor {floor_mv} mV: the cells' "
         f"{cell_floor_mv}" + (f", raised by {', '.join(floor_from)}" if floor_mv > cell_floor_mv else
                               f", no failure of {', '.join(floor_from)} above it")]
    for k, o in bnd.items():
        sv = f"survived down to {o.survived_mv} mV (boot {o.survived_boot})" if o.survived_mv else "nothing recorded"
        fl = (f"failed at {o.failed_mv} mV (boot {o.failed_boot}, {o.failed_ms / 1000:.1f} s, {o.failed_move})"
              if o.failed_mv else "no failure yet")
        L.append(f"  {k:16s} {sv}; {fl}")
    return L
