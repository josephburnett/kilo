"""`kilo --host <ip[:port]> COMMAND`: the CLI over the mind's host channel
(kilo.hostlink).

What a C++ mind (the Circle kernel, or kernel/host's kilo-mind-host) serves
today, and so what works here:

    kilo --host IP status [--json] [--lines N]     the mind and body builds, the body's HELLO and state, link
                                                   counters, and the card: body.json, body-result.txt, the saved
                                                   boots (what kilo card PATH --status reads)
    kilo --host IP posture NAME [--transition T] [--for S]   take a posture; he stays in it after
    kilo --host IP monitor [--rate HZ] [--duration S] [--json]   live telemetry
    kilo log --host IP [--lines N] [--level L] [--duration S] [--no-follow] [--save [DIR]]
                                                   the mind's log: all it kept (or the last N lines), then live,
                                                   with what it recorded meanwhile: keys, moves, refusals and why (R)
    kilo log --host IP --previous [BOOT] [--level L] [--save [DIR]]   an earlier boot's log the same way, from what the
                                                   SD card saved of it
    kilo --host IP flash [--persist] [--image body.bin [--manifest body.json]]   build and flash the body
    kilo reboot --host IP                          restart the mind (the Pi boots the SD card's kernel
                                                   again); the body gets REST first
    kilo update --host IP [NAME=VALUE ...] [--no-build] [--kernel IMG] [--image BIN] [--no-kernel] [--no-body]
                                                   he is laid down first and stays lying; if he cannot be,
                                                   nothing is sent (--as-he-is: sent without). Then
                                                   what kilo card PATH writes, through the mind: the body
                                                   flashed and kept on the card, the kernel onto the card; it
                                                   reboots into it, and this checks both builds when it is back
    kilo fetch --host IP [--out DIR]               every saved boot DIR lacks, as kilo card PATH --fetch
    kilo guard [on|off|status] --host IP [--json]  the distance guard
    kilo trick NAME --host IP      one of his tricks
    kilo camera [status|snap [-o FILE]|stream [--fps N] [--for S] [--dir DIR]] --host IP   Kilo's camera
                                             (kilo.cli_camera)
    kilo sound [status|list|play NAME|on|off|volume N] --host IP [--json]   Kilo's sounds (kilo.cli_sound)
    kilo cal [show] --host IP   the board's joint calibration (kilo.cli_cal)
    kilo param [list|get NAME] --host IP   the parameters the board was built with (kilo.cli_param)
    kilo runs --host IP [--json] | --fetch ... | --delete ...   the walks and tricks recorded (kilo.cli_record;
                                                   kilo walks is the same), record, bench sd, metrics

``--host`` may also follow the command (``kilo status --host IP``).
``--host`` also takes a ``.local`` name (``--host kilo.local``), found by
mDNS (kilo.mdns), and every command that talks to Kilo looks for kilo.local
when --host is left out; the address found is printed to stderr. Finding gives only an address: the handshake below still checks
the key.

Every connection needs this laptop's key (kilo.hostkey: ``kilo key init``
once, its line in kernel/keys/authorized_keys, the kernel rebuilt and
installed); ``--key PATH`` or ``$KILO_HOST_KEY`` picks another key file. No
key file, or a mind that does not know the key: one line saying what to
do, exit status 1.

``posture`` takes control with keepalive and releases it at the end (Ctrl-C,
``--for``); he stays as he is.
If this process dies instead, the mind sees the socket close (or, if the
machine vanished, two seconds without a keepalive) and does the same.
"""

from __future__ import annotations

import argparse
import contextlib
import json
import sys
import time
import zlib
from pathlib import Path
from typing import Any

from kilo import EXIT_ERR, EXIT_OK
from kilo import cli_camera, cli_power, cli_record, cli_sound, mdns
from kilo.hostlink import REBOOT_CLOSE_WAIT_S, HostError, HostKeyProblem, HostKeyRefused, HostLink, HostRefused, enum_name
from kilo.log import DEFAULT_DIR
from kilo.logs import flight, said
from kilo.logs.said import CHANGE_REFUSED, change
from kilo.protocol import kilo_protocol as P
from kilo.report import Report
from kilo.tools import body_image as BI

# After an update: how often `kilo update` tries to reach the rebooted mind.
UPDATE_POLL_S = 0.5
# Before a flash or an update: how often he is asked whether he lies, and how long he may take (a walk or a trick stopped
# first, a get-up under way over; the mind says at once when nothing is laying him down).
LIE_DOWN_POLL_S = 0.1
LIE_DOWN_WAIT_S = 60.0
# After the body's flash: how long `kilo update` waits for the mind to have written it to the card.
UPDATE_CARD_WAIT_S = 15.0


def _flags(value: int, cls: Any) -> list[str]:
    return [f.name for f in cls if value & f]


def status_dict(st: Any) -> dict[str, Any]:
    """`kilo --host status --json`: the STATUS reply as plain data."""
    d = P.to_dict(st)
    d["state"] = _flags(st.state, P.HostState)
    d["controller"] = enum_name(P.HostController, st.controller)
    d["mind_build"] = f"{st.mind_build:08x}"
    if P.HostState.HAS_HELLO & st.state:
        d["hello"]["fw_build"] = f"{st.hello.fw_build:08x}"
    else:
        d["hello"] = None
    if not P.HostState.HAS_TELEMETRY & st.state:
        d["telemetry"] = None
    if st.event_count == 0:
        d["last_event"] = None
    return d


def print_status(st: Any) -> None:
    s, h, t = st.state, st.hello, st.telemetry
    up = st.uptime_ms / 1000
    print(f"mind        build {st.mind_build:08x}  up {up:.1f} s  host channel v{st.host_version}  "
          f"clients {st.clients}  controller {enum_name(P.HostController, st.controller)}")
    print(f"link        connected={bool(s & P.HostState.LINK_CONNECTED)} alive={bool(s & P.HostState.BODY_ALIVE)} "
          f"contact={bool(s & P.HostState.CONTACT)}")
    if s & P.HostState.HAS_HELLO:
        print(f"firmware    proto {h.proto_major}.{h.proto_minor}  build {h.fw_build:08x}  reset "
              f"{enum_name(P.ResetCause, h.reset_cause)}")
    else:
        print("firmware    no HELLO yet")
    if s & P.HostState.HAS_TELEMETRY:
        age = "" if st.telemetry_age_ms == 0xFFFF else f"  age {st.telemetry_age_ms} ms"
        print(f"mode        {enum_name(P.Mode, t.mode)}  epoch {t.epoch}  flags "
              f"{','.join(_flags(t.flags, P.TelemetryFlags)) or '-'}{age}")
        print(f"attitude    pitch {t.pitch / 16:+7.2f}°  roll {t.roll / 16:+7.2f}°")
        print(f"battery     {t.batt_mv} mV")
        print(f"distance    {t.dist_mm or '-'} mm")
    else:
        print("mode        no telemetry yet")
    if st.event_count:
        e = st.last_event
        print(f"events      {st.event_count}, last {enum_name(P.EventCode, e.code)}({e.arg}) at tick {e.tick}")
    print(f"body        reboots {st.reboots}  telemetry frames {st.telemetry_count}")
    print("link stats  " + " ".join(f"{k}={v}" for k, v in P.to_dict(st.link).items() if v))


def guard_dict(g: Any) -> dict[str, Any]:
    """`kilo guard --json`: GUARD_STATUS as plain data."""
    d = P.to_dict(g)
    d["zone"] = enum_name(P.GuardZone, g.zone).lower()
    d["action"] = enum_name(P.GuardAction, g.action).lower()
    d["eyes"] = enum_name(P.GuardEyes, g.eyes).lower()
    return d


def guard_lines(g: Any) -> list[str]:
    """`kilo status --host`'s and `kilo guard`'s lines."""
    zone = enum_name(P.GuardZone, g.zone).lower()
    dist = f"{g.dist_mm} mm" if g.dist_mm else "no range"
    eyes = enum_name(P.GuardEyes, g.eyes).lower()
    if g.eyes == P.GuardEyes.ORANGE:
        eyes += ": low battery, Kilo is tired (the battery at rest is just above where a key's move is refused, or the body says LOW_BATT)"
    lights = "on the eyes" if g.eyes_driven else "not shown: the body firmware has no eyes yet (flash it)"
    speed = f"  at {g.speed_mm_s} mm/s" if g.speed_mm_s else ""
    return [f"guard       {'on' if g.enabled else 'OFF'}  zone {zone}  {enum_name(P.GuardAction, g.action).lower()}  "
            f"{dist} (raw {g.raw_mm or '-'})  blue < {g.blue_mm} mm  red < {g.red_mm} mm{speed}",
            f"eyes        {eyes} ({lights})",
            f"guard count stops {g.stops}  pullbacks {g.pullbacks}  forward keys refused {g.refused}  "
            f"zone changes {g.zone_changes}"]


# ---- commands ---------------------------------------------------------------------
def _guard(hl: HostLink) -> Any:
    """GUARD_STATUS, or None from a mind without the guard."""
    try:
        return hl.guard(2)
    except (HostRefused, HostError):
        return None


def _maintenance(hl: HostLink) -> Any:
    """MAINTENANCE_STATUS, or None from a mind without it."""
    try:
        return hl.maintenance(2)
    except (HostRefused, HostError):
        return None


def cmd_guard(args: argparse.Namespace, hl: HostLink) -> int:
    g = hl.guard({"off": 0, "on": 1}.get(args.mode, 2))
    if args.json:
        print(json.dumps(guard_dict(g), indent=2))
    else:
        print("\n".join(guard_lines(g)))
    return EXIT_OK


def maintenance_line(m: Any) -> str:
    """`kilo maintenance`'s line, and `kilo status --host`'s."""
    if not m.on:
        return "maintenance off"
    if m.limp:
        now = "and he is limp: nothing may move him"
    elif m.why == P.KeyReason.NONE:
        now = "NOT limp yet: he is lying down, then his servos go off"
    else:
        now = f"but he is NOT limp, his servos are on: {said.not_lying(enum_name(P.KeyReason, m.why))}. Press A7, or: kilo maintenance on"
    return f"maintenance ON for {m.for_s} s, {now}"


ENDS = "maintenance is on, and the restart ends it"
ENDED = "maintenance was on; the restart ended it: keys move him again. Switch it on again: kilo maintenance on"


def _in_maintenance(hl: HostLink) -> bool:
    m = _maintenance(hl)
    return m is not None and bool(m.on)


def cmd_maintenance(args: argparse.Namespace, hl: HostLink) -> int:
    m = hl.maintenance({"off": 0, "on": 1}.get(args.mode, 2))
    print(json.dumps(P.to_dict(m), indent=2) if args.json else maintenance_line(m))
    return EXIT_OK


def cmd_sight(args: argparse.Namespace, hl: HostLink) -> int:
    """`kilo sight session on|off|status --host IP`."""
    s = hl.sight_session({"off": 0, "on": 1}.get(args.mode, 2))
    refused = s.why != P.KeyReason.NONE
    if args.json:
        print(json.dumps(P.to_dict(s), indent=2))
    elif refused:
        print("no sight session: " + {P.KeyReason.MAINTENANCE: "he is in maintenance (kilo maintenance off)", P.KeyReason.LIMP: "he is limp: no picture is recorded of him lying there",
                                      P.KeyReason.ASLEEP: "he is asleep",
                                      P.KeyReason.CORE_FAILED: "sight's core has failed (kilo log says how): nothing looks at a picture before he is started again"}.get(s.why, "the camera sends no pictures"))
    else:
        print(f"sight session ON: every picture is recorded for {s.left_s} s more, {s.pictures} so far" if s.on else
              f"sight session off; {s.pictures} pictures in the last one")
    return EXIT_ERR if refused else EXIT_OK


def cmd_trick(args: argparse.Namespace, hl: HostLink) -> int:
    """`kilo trick NAME --host IP`: TRICK, the original firmware's tricks."""
    name = args.name.strip()
    if not 1 <= len(name.encode()) <= P.HostTrick.MAX_LEN:
        print(f"kilo trick: {name!r}: a trick's name is 1 to {P.HostTrick.MAX_LEN} characters", file=sys.stderr)
        return EXIT_ERR
    hl.trick(name)
    print(f"asked Kilo for the trick {name} (if a trick was playing, this stops it instead).\n"
          f"He makes it from the model first, then plays it; what happened is in the log "
          f"(kilo log --host {args.host}) and in the recordings: kilo runs --host {args.host} --fetch last, "
          f"then kilo log trick FILE")
    return EXIT_OK


def _sound(hl: HostLink) -> Any:
    """SOUND_STATUS, or None from a mind without sounds."""
    try:
        return hl.sound(P.SoundOp.STATUS)
    except (HostRefused, HostError):
        return None


def _extras(hl: HostLink) -> tuple[Any, list[str]]:
    """REC_STATUS and the metrics lines, or (None, []) from a mind without them."""
    rs, lines = None, []
    try:
        rs = hl.rec_status()
    except (HostRefused, HostError):
        pass
    try:
        lines = hl.metrics()
    except (HostRefused, HostError):
        pass
    return rs, lines


def boot_count_behind(rs: Any, data_dir: Path) -> str | None:
    """Why the card's boot count is behind data_dir (rs: REC_STATUS, None for none; the boot Kilo is in
    numbered below a boot data_dir already holds, so this boot's and the next ones' numbers clash with boots
    there), or None. The count is the card's (kilo.cli_card: a card write sets it from data/); the network
    route keeps the card and its count."""
    from kilo.logs import index

    boot = rs.boot if rs is not None else 0
    known = index.highest_boot(data_dir)
    if boot == 0 or boot >= known:
        return None
    return (f"Kilo is in boot {boot}, but {data_dir} holds boots up to {known}: this card's count is behind, so "
            f"boots {boot}-{known} clash with those there (a fetch refuses them). The next card write (kilo card) "
            "sets the count from data/")


def card_manifest(hl: HostLink) -> Any:
    """The card's body.json (a body_image.Manifest), "unreadable: why", or None (none on the card, or the mind
    cannot read it)."""

    raw = hl.card_file(P.RecFetchWhat.MANIFEST)
    if raw is None:
        return None
    try:
        return BI.Manifest.from_json(raw.decode("utf-8", "replace"))
    except BI.ImageError as e:
        return f"unreadable: {e}"


def card_result(hl: HostLink) -> dict[str, str] | None:
    """The card's body-result.txt (kilo.cli_card.parse_result), None if there is none or it is not one."""
    from kilo.cli_card import parse_result

    raw = hl.card_file(P.RecFetchWhat.RESULT)
    return None if raw is None else parse_result(raw.decode("utf-8", "replace"))


def card_status(hl: HostLink, rs: Any, tail: int) -> dict[str, Any]:
    """What `kilo card PATH --status` reads off the card, over the network: body.json, body-result.txt, the
    saved boots and the saver, which of them the recordings folder lacks, and (tail > 0) the last lines of the
    previous boot's saved log."""
    from kilo import recordings as R
    from kilo.cli_card import text_tail

    man = card_manifest(hl)
    d: dict[str, Any] = {"body_json": None, "body_json_error": man if isinstance(man, str) else None,
                         "body_result": card_result(hl)}
    if isinstance(man, BI.Manifest):
        d["body_json"] = {"build": f"{man.build:08x}", "size": man.size, "crc32": f"{man.crc32:08x}"}
    if rs is None or not rs.boot:
        return d
    d.update(boot=rs.boot, card_boots=rs.card_boots, card_bytes=rs.card_bytes,
             folder_lacks=[b for b in range(1, rs.boot) if not R.have_boot(Path(cli_record.DEFAULT_OUT).expanduser(), b)])
    if tail > 0 and rs.boot > 1:
        try:
            text = hl.rec_fetch(0, 0xFFFFFFFF, boot=rs.boot - 1, what=P.RecFetchWhat.LOG).decode("utf-8", "replace")
            d["previous_log_tail"] = text_tail(text, tail)
        except (HostRefused, HostError) as e:
            if hl.closed:
                raise
            d["previous_log_error"] = str(e)
    return d


def card_status_lines(d: dict[str, Any]) -> list[str]:
    from kilo import recordings as R
    from kilo.cli_card import result_lines

    lines: list[str] = []
    b, r, man = d["body_json"], d["body_result"], None
    if d["body_json_error"] is not None:
        lines.append(f"card        body.json {d['body_json_error']}")
    elif b is None:
        lines.append("card        body.json: none (no body firmware on the card for the boot flash check), or the "
                     "mind cannot read its card")
    else:
        man = BI.Manifest(build=int(b["build"], 16), size=b["size"], crc32=int(b["crc32"], 16))
        lines.append(f"card        body.json build {b['build']}, {b['size']} bytes, crc32 {b['crc32']}: what the "
                     "boot flash check keeps the body on")
    if r is not None:
        lines += ["card        " + x if i == 0 else "            " + x for i, x in enumerate(result_lines(r, man))]
    else:
        lines.append("card        body-result.txt: none (no boot flash check has written one since the card was "
                     "last written), or the mind cannot read its card")
    if "boot" not in d:
        return lines
    lines.append(f"saved       this is boot {d['boot']}; the card holds {d['card_boots']} earlier boots "
                 f"({d['card_bytes'] / 1048576:.1f} MB)")
    lines.append(f"            {cli_record.DEFAULT_OUT} lacks " + (
        f"{R.ranges(d['folder_lacks'])} (kilo fetch brings those still on the card)" if d["folder_lacks"] else "no earlier boot"))
    if (got := d.get("previous_log_tail")) is not None:
        lines.append(f"the last {len(got)} lines of boot {d['boot'] - 1}'s saved log:")
        lines += ["  " + x for x in got]
    elif "previous_log_error" in d:
        lines.append(f"boot {d['boot'] - 1}'s saved log: not on the card ({d['previous_log_error']})")
    return lines


def undriven(st: Any, result: dict[str, str] | None) -> dict[str, Any] | None:
    """His board's program is not built from his mind's spec (its protocol, or its tables of the model: `differs`), so his mind
    does not drive it: why the flash at the start did not
    put it right (None: the card's body-result.txt, ``result``, does not say), and the cure (kilo.cli_card.CURES):
    "charge" him, or "match" the software of the two. None when it is his mind's, or has not spoken."""
    from kilo.cli_card import cure

    if not st.state & P.HostState.HAS_HELLO or st.proto_ok:
        return None
    r = result or {}
    of = (st.hello.proto_major, st.hello.proto_minor)
    return {"differs": "model" if of == (P.PROTO_MAJOR, P.PROTO_MINOR) else "protocol",
            "why": r.get("why") if r.get("outcome") in ("refused", "failed", "flashed") else None,
            "error": r.get("error"), "cure": "charge" if cure(result) == "charge" else "match"}


def undriven_lines(u: dict[str, Any] | None) -> list[str]:
    """``undriven`` in plain words, for `kilo status` and `kilo update`."""
    if u is None:
        return []
    from kilo.cli_card import CURES

    return ["He cannot move, and his eyes stay dark: the software on the board in his body does not match his mind's, "
            "so his mind does not drive it.",
            "  what differs: " + ("the numbers built into both, his postures, limits or servo zeros among them"
                                  if u["differs"] == "model" else "the language the two speak"),
            "  why it was not put right at the start: "
            + (u["why"] or "the report on his card (body-result.txt) is missing or says nothing of it"),
            f"  what to do: {CURES[u['cure']]}"]


def cmd_status(args: argparse.Namespace, hl: HostLink) -> int:
    st = hl.status()
    rs, lines = _extras(hl)
    m = _maintenance(hl)
    g = _guard(hl)
    snd = _sound(hl)
    card = card_status(hl, rs, getattr(args, "lines", 0))
    if args.json:
        d = status_dict(st)
        d["card"] = card
        d["undriven"] = undriven(st, card["body_result"])
        if rs is not None:
            d["recorder"] = cli_record.status_dict(rs)
        if lines:
            d["metrics"] = lines
        if m is not None:
            d["maintenance"] = P.to_dict(m)
        if g is not None:
            d["guard"] = guard_dict(g)
        if snd is not None:
            d["sound"] = cli_sound.status_dict(snd)
        print(json.dumps(d, indent=2))
    else:
        for ln in undriven_lines(undriven(st, card["body_result"])):
            print(ln)
        print_status(st)
        if m is not None and m.on:
            print(maintenance_line(m))
        if g is not None:
            print("\n".join(guard_lines(g)))
        if snd is not None:
            print("\n".join(cli_sound.status_lines(snd)))
        if rs is not None:
            print(cli_record.recorder_line(cli_record.status_dict(rs)))
        print("\n".join(card_status_lines(card)))
        behind = boot_count_behind(rs, DEFAULT_DIR)
        if behind:
            print(f"boot count  BEHIND: {behind}")
        for ln in lines:
            print(f"metrics     {ln}")
    return EXIT_OK


def cmd_posture(args: argparse.Namespace, hl: HostLink) -> int:
    posture = P.Posture[args.name.upper()]
    hl.take_control(keepalive=True)
    hl.command(P.HostPosture(posture=int(posture), transition_ticks=args.transition, flags=0))
    print(f"holding {args.name}" + (f" for {args.hold:g} s" if args.hold else " (Ctrl-C to release)"), flush=True)
    end = None if args.hold is None else time.monotonic() + args.hold
    try:
        while end is None or time.monotonic() < end:
            if hl.closed:
                print(f"kilo posture: lost the mind: {hl.error}", file=sys.stderr)
                return EXIT_ERR
            time.sleep(0.1)
    except KeyboardInterrupt:
        pass
    hl.release_control()
    print("released: he stays as he is")
    return EXIT_OK


def telem_record(m: Any) -> dict[str, Any]:
    """One `kilo monitor --json` line."""
    t = m.telemetry
    has = bool(m.state & P.HostState.HAS_TELEMETRY)
    return {"time": round(time.time(), 3), "mind_ms": m.uptime_ms, "alive": bool(m.state & P.HostState.BODY_ALIVE),
            "tick": t.tick if has else None, "mode": enum_name(P.Mode, t.mode) if has else None,
            "epoch": t.epoch if has else None, "pitch_deg": t.pitch / 16 if has else None,
            "roll_deg": t.roll / 16 if has else None, "batt_mv": t.batt_mv if has else None,
            "age_ms": None if m.telemetry_age_ms == 0xFFFF else m.telemetry_age_ms,
            "frames_rx": m.link.frames_rx, "decode_errors": m.link.decode_errors}


def cmd_monitor(args: argparse.Namespace, hl: HostLink) -> int:
    table = sys.stdout.isatty() and not args.json

    def show(m: Any) -> None:
        r = telem_record(m)
        if table:
            sys.stdout.write("\x1b[H\x1b[2J" + "\n".join(f"{k:>14}  {v}" for k, v in r.items())
                             + "\n(Ctrl-C to quit)\n")
            sys.stdout.flush()
        else:
            print(json.dumps(r), flush=True)

    hl.subscribe_telem(min(max(args.rate, 1.0), P.HOST_TELEM_MAX_HZ), show)
    return _run_for(args.duration, hl)


STATUS_BIT = 0x80000000
ALL_LINES = 255  # LOG_SUB tail: everything the mind kept
LOG_IDLE_S = 0.5  # --no-follow: the history is over once no line came for this long


def _log_file(save: str | None, suffix: str = "") -> Any:
    if save is None:
        return None
    d = Path(save).expanduser()
    d.mkdir(parents=True, exist_ok=True)
    path = d / f"kilo-{time.strftime('%Y%m%d-%H%M%S')}{suffix}.log"
    print(f"(saving to {path})", file=sys.stderr, flush=True)
    return open(path, "w", encoding="utf-8")


def cmd_log(args: argparse.Namespace, hl: HostLink) -> int:
    """`kilo log --host`: the history the mind kept (all of it by default),
    how many older lines it dropped, then live; and among them, marked R, what
    the flight recorder has of the same time that a person asks about (each key
    and what became of it, the guard, the moves, what was refused and why, a
    fall, the motion sensor), in the words of kilo.logs.said, as the reports
    have them. --level warn and above: the mind's lines alone. Status lines
    (bit 31 of the seq: the once-a-second counters) are live only and
    not counted. --save copies what is printed to a file; --no-follow stops
    once the history is shown; --previous prints an earlier boot's log the
    same way, from what the SD card has of it."""
    if getattr(args, "previous", None) is not None:
        return _previous_log(args, hl)
    out = _log_file(args.save)
    st = {"first": True, "last": None, "lost": 0, "at": time.monotonic(), "lines": 0}
    explicit = args.lines is not None
    tail = ALL_LINES if not explicit else args.lines

    def emit(text: str) -> None:
        print(text, flush=True)
        if out is not None:
            out.write(text + "\n")
            out.flush()

    def show(m: Any) -> None:
        st["at"] = time.monotonic()
        status = bool(m.seq & STATUS_BIT)
        if not status:
            if st["first"]:
                st["first"] = False
                if not explicit and m.seq > 0:
                    emit(f"(the mind dropped {m.seq} older lines; it keeps the last {P.HOST_LOG_RING_LINES})")
            elif st["last"] is not None and m.seq > st["last"] + 1:
                gap = m.seq - st["last"] - 1
                st["lost"] += gap
                emit(f"({gap} lines lost here: the ring overwrote them before they were sent)")
            st["last"] = m.seq
            st["lines"] += 1
        tag = flight.LEVEL_TAG[m.level] if m.level < len(flight.LEVEL_TAG) else "?"
        emit(said.stamped(m.t_ms, tag, m.text.decode("utf-8", "replace")))

    start, teller = {"rec": b"", "us": 0}, said.Teller()

    def show_record(m: Any) -> None:
        st["at"] = time.monotonic()
        if m.kind == P.WalkRecord.START:
            s = P.RecStart.unpack(m.data)
            start.update(rec=bytes(m.data), us=s.clock_hi << 32 | s.clock_lo)
        for t_us, kind, row in said.rows(flight.live(start["rec"], m.t_us_hi << 32 | m.t_us_lo, m.kind, bytes(m.data))):
            if text := teller.line(kind, row):
                emit(said.stamped(max(0, t_us - start["us"]) // 1000, "R", text))

    level = P.LogLevel[args.level.upper()]
    try:
        if not hl.subscribe_log(show, tail=tail, min_level=level, records=show_record if said.shows_records(level) else None):
            emit("(this mind is of an older build: no records here, only its lines)")
        if args.no_follow:
            end = None if args.duration is None else time.monotonic() + args.duration
            while time.monotonic() - st["at"] < LOG_IDLE_S and not hl.closed:
                if end is not None and time.monotonic() >= end:
                    break
                time.sleep(0.05)
            return EXIT_OK
        return _run_for(args.duration, hl)
    finally:
        if out is not None:
            out.close()


def _recording_of(hl: HostLink, boot: int, log: bytes | None) -> Any:
    """An earlier boot's recording: the repository's, if that is of this very boot (its saved log is the card's, byte for
    byte), else from the card. None: the card has none."""
    from kilo import recordings as R

    mine = R.log_file(DEFAULT_DIR, boot)
    if log is not None and R.have_boot(DEFAULT_DIR, boot) and mine.is_file() and mine.read_bytes() == log:
        return flight.load(R.boot_file(DEFAULT_DIR, boot))
    print(f"(fetching boot {boot}'s recording from the SD card, for what he recorded among the lines; --level warn "
          "does without)", file=sys.stderr, flush=True)
    try:
        return flight.parse_blocks(hl.rec_fetch(0, 0xFFFFFFFF, boot=boot), R.boot_meta(boot))
    except (HostError, ValueError):  # (refused, or gone from the card meanwhile)
        if hl.closed:
            raise
        return None


def _previous_log(args: argparse.Namespace, hl: HostLink) -> int:
    level = P.LogLevel[args.level.upper()]
    try:
        rs = hl.rec_status()
    except HostRefused as e:
        print(f"kilo log --previous: this mind keeps no log on its card ({e.code_name})", file=sys.stderr)
        return EXIT_ERR
    boot = args.previous if args.previous > 0 else rs.boot - 1
    if rs.boot == 0 and args.previous <= 0:
        print("kilo log --previous: the mind has not read its SD card (no card, or not yet): which boot? "
              "(--previous BOOT)", file=sys.stderr)
        return EXIT_ERR
    if boot <= 0:
        print(f"kilo log --previous: this is boot {rs.boot}, the first the card knows: no earlier log", file=sys.stderr)
        return EXIT_ERR
    data, refused = None, ""
    try:
        data = hl.rec_fetch(0, 0xFFFFFFFF, boot=boot, what=P.RecFetchWhat.LOG)
    except HostRefused as e:
        refused = str(e)
    saved = None if data is None else flight.of_log(data.decode("utf-8", "replace"))
    s = _recording_of(hl, boot, data) if said.shows_records(level) else None
    if saved is None and s is None:
        print(f"kilo log --previous: no saved log for boot {boot} on the card ({refused})", file=sys.stderr)
        return EXIT_ERR
    if s is not None and saved is not None:
        flight.on_log_clock(s, saved)
    out = _log_file(args.save, f"-boot{boot}")
    print(f"(boot {boot}'s log as saved on the SD card: "
          + ("no lines but the recording's" if saved is None else f"{len(said.view(None, saved))} lines")
          + ("" if s is not None or not said.shows_records(level) else "; no recording of it there, so what he recorded is not shown")
          + f"; this is boot {rs.boot})")
    try:
        for ln in said.view(s, saved, level):
            print(ln)
            if out is not None:
                out.write(ln + "\n")
    finally:
        if out is not None:
            out.close()
    return EXIT_OK


def _run_for(duration: float | None, hl: HostLink) -> int:
    end = None if duration is None else time.monotonic() + duration
    try:
        while end is None or time.monotonic() < end:
            if hl.closed:
                print(f"kilo: lost the mind: {hl.error}", file=sys.stderr)
                return EXIT_ERR
            time.sleep(0.05)
    except KeyboardInterrupt:
        pass
    return EXIT_OK


def _unavailable(what: str) -> int:
    print(f"kilo {what}: runs on this machine, not over --host", file=sys.stderr)
    return EXIT_ERR


def cmd_flash(args: argparse.Namespace, hl: HostLink) -> int:
    """`kilo flash --host IP`: build (or --image), send, flash through the
    mind, then check the body's HELLO in STATUS. The image is prepared in
    run_host before connecting (a build takes minutes; the mind would drop
    a silent connection's keepalive)."""
    from kilo.tools.flash import FlashError, describe_flash_status, flash_host

    if not _laid_down(hl, hl.status(), Report("flash"), args.as_he_is):
        _release(hl)
        return EXIT_ERR
    try:
        data, m = args.flash_image
        st = flash_host(hl, data, m, persist=args.persist, timeout=args.flash_timeout, as_he_is=args.as_he_is)
        build = m.build
    except FlashError as e:
        print(f"kilo flash: {e}", file=sys.stderr)
        _release(hl)
        return EXIT_ERR
    if st.phase != P.FlashPhase.DONE:
        print(f"kilo flash: FAILED: {describe_flash_status(st)}", file=sys.stderr)
        _release(hl)
        return EXIT_ERR
    # The end check: what the mind's link now knows of the body.
    s = hl.status()
    ok = bool(s.state & P.HostState.HAS_HELLO) and s.hello.fw_build == build
    seen = (f"build {s.hello.fw_build:08x} reset {enum_name(P.ResetCause, s.hello.reset_cause)}"
            if s.state & P.HostState.HAS_HELLO else "no HELLO")
    _release(hl)
    if not ok:
        print(f"kilo flash: verify FAILED: the mind's link reports {seen}, want build {build:08x}", file=sys.stderr)
        return EXIT_ERR
    print(f"verified: HELLO {seen}" + ("; the mind keeps the image on SD as body.bin" if args.persist else ""))
    return EXIT_OK


def cmd_reboot(args: argparse.Namespace, hl: HostLink) -> int:
    """`kilo reboot --host IP`: take control, REBOOT, print the answer. The
    connection dropping afterwards is the reboot, not an error."""
    serviced = _in_maintenance(hl)
    if serviced:
        print(f"{ENDS}: keys will move him again", flush=True)
    hl.take_control(keepalive=False)
    r = hl.reboot()
    text = r.text.decode("ascii", "replace")
    print(f"REBOOT: {enum_name(P.HostResultCode, r.code)}" + (f" ({text})" if text else ""), flush=True)
    if hl.wait_closed(REBOOT_CLOSE_WAIT_S):
        print("the mind closed the connection: it is restarting")
    else:
        print(f"no close within {REBOOT_CLOSE_WAIT_S:g} s (a rebooting Pi goes silent): it is restarting")
    if serviced:
        print(ENDED)
    return EXIT_OK


# What each UPDATE_STATUS error means for the card (kernel/mind/update/updater.h).
UPDATE_ERROR_HELP = {
    "BAD_SIZE": "the image is empty or larger than the mind's buffer",
    "BAD_OFFSET": "the image arrived out of order",
    "SHORT": "the image arrived incomplete",
    "CRC_MISMATCH": "the image arrived damaged",
    "NOT_A_KERNEL": f"no {P.HOST_UPDATE_MARKER} in it: not the mind kernel (--force installs it anyway)",
    "WRITE_FAILED": "writing kernel7.new failed; the card's kernel7.img is unchanged",
    "VERIFY_FAILED": "kernel7.new read back differs; the card's kernel7.img is unchanged",
    "INSTALL_FAILED": "a rename failed; the card's kernel7.img is still the old kernel",
    "CARD_BROKEN": "the card has NO kernel7.img now: take the card out and write it in a card reader (kilo card)",
}


def describe_update_status(st: Any) -> str:
    err = enum_name(P.UpdateError, st.error)
    help_ = UPDATE_ERROR_HELP.get(err, "")
    return f"{err}" + (f": {help_}" if help_ else "") + f" ({st.received} of {st.image_size} bytes received)"


def _update_progress(args: argparse.Namespace, said: Report) -> Any:
    shown: dict[str, int] = {}

    def progress(st: Any) -> None:
        # A phase's last slice and the next phase's start arrive as one status
        # (the latest): each phase's first status says the one before is done.
        phase = enum_name(P.UpdatePhase, st.phase)
        first = phase not in shown
        if first and phase == "CHECKING":
            said.say("CHECKED", f"the mind checked the image (size, crc32 {st.crc32:08x}"
                     f"{'' if args.force else ', marker'}): writing it to the SD card", crc32=st.crc32)
        elif first and phase == "VERIFYING":
            said.say("WRITTEN", f"kernel7.new written ({st.image_size} bytes); reading it back", bytes=st.image_size)
        elif first and phase == "INSTALLING":
            said.say("READ_BACK", f"kernel7.new read back: {st.done} bytes, crc32 {st.card_crc32:08x}; installing: "
                     "kernel7.new -> kernel7.img (no previous kernel kept)", bytes=st.done, crc32=st.card_crc32)
        if phase in ("WRITING", "VERIFYING") and st.done > 0:
            step = st.done * 4 // max(1, st.image_size)  # quarters
            if shown.get(phase) != step:
                verb = "writing kernel7.new" if phase == "WRITING" else "reading kernel7.new back"
                said.say(phase, f"{verb}: {st.done} of {st.image_size} bytes", done=st.done, bytes=st.image_size)
            shown[phase] = step
        shown.setdefault(phase, -1)

    return progress


def _same_image(man: Any, m: Any) -> bool:
    return not isinstance(man, (str, type(None))) and (man.build, man.size, man.crc32) == (m.build, m.size, m.crc32)


def _update_body(args: argparse.Namespace, hl: HostLink, st: Any, data: bytes, m: Any, said: Report) -> bool:
    """The body half of `kilo update`: flash m through the mind with PERSIST unless the body runs it and the
    card's body.json is it already, so the boot flash check keeps the body on it. False (said why) if it
    failed: the kernel is then left as it is."""
    from kilo.tools.flash import FlashError, describe_flash_status, flash_host

    runs = bool(st.state & P.HostState.HAS_HELLO) and st.hello.fw_build == m.build
    man = card_manifest(hl)
    if runs and _same_image(man, m):
        said.say("BODY_SAME", f"the body runs build {m.build:08x} and the card's body.json is that image: no flash", build=f"{m.build:08x}")
        return True
    have = "the card's body.json is " + (f"build {man.build:08x}" if not isinstance(man, (str, type(None)))
                                         else "missing or unreadable")
    said.say("BODY_FLASH", f"the body {'runs' if runs else 'does not run'} build {m.build:08x}; {have}: flashing it through the "
             "mind, kept on the card as body.bin and body.json", build=f"{m.build:08x}", runs=runs)
    if not _laid_down(hl, st, said, args.as_he_is):
        return False
    try:
        fs = flash_host(hl, data, m, persist=True, timeout=args.flash_timeout, as_he_is=args.as_he_is)
    except FlashError as e:
        said.problem("BODY_NOT_FLASHED", f"body: {e}; the kernel was not sent", why=str(e))
        return False
    if fs.phase != P.FlashPhase.DONE:
        said.problem("BODY_NOT_FLASHED", f"body: flash FAILED: {describe_flash_status(fs)}; the kernel was not sent",
                     why=enum_name(P.FlashError, fs.error))
        return False
    after = hl.status()
    if not (after.state & P.HostState.HAS_HELLO and after.hello.fw_build == m.build):
        said.problem("BODY_NOT_SEEN", f"body: the mind's link does not report build {m.build:08x} after the flash; the kernel "
                     "was not sent", build=f"{m.build:08x}")
        return False
    said.say("BODY_FLASHED", f"the body flashed and verified: HELLO build {m.build:08x}", build=f"{m.build:08x}")
    return True


def _card_has_body(hl: HostLink, m: Any, wait_s: float) -> bool:
    """Whether the card's body.json is m, waiting up to wait_s for the mind to write it (it writes after the
    flash, at the first moment the card is free)."""
    end = time.monotonic() + wait_s
    while True:
        if _same_image(card_manifest(hl), m):
            return True
        if time.monotonic() >= end:
            return False
        time.sleep(0.5)


def cmd_update(args: argparse.Namespace, hl: HostLink) -> int:
    """`kilo update --host IP`: what `kilo card PATH` writes onto the card, through the mind: the body
    firmware (flashed now, kept on the card as body.bin/body.json) and the mind kernel (kernel7.img; the
    mind reboots into it). Then the wait for the mind and the check of both builds."""
    said: Report = args.said
    return said.end(_update(args, hl, args.update_plan, said))


def _laid_down(hl: HostLink, st: Any, report: Report, as_he_is: bool) -> bool:
    """He lies before the mind leaves the board alone: laid down as A7 lays him down, and waited for. False: he does not, it
    is said why, and nothing is to be sent. as_he_is: nothing is asked of him, up or not.
    With no board heard nobody knows whether he lies. It goes on when none was ever heard or he lay when it fell silent: that is
    a board with no firmware that works, and only a flash mends it. Lost while he was up it does not."""
    if as_he_is:
        report.say("AS_HE_IS", "he is not laid down first (--as-he-is): if he is up, the board lets go of him or lays him down by itself")
        return True
    hl.take_control(keepalive=True)
    end, why = time.monotonic() + LIE_DOWN_WAIT_S, None
    try:
        lies = hl.lie_down()
        if lies.lying == P.Lies.NO:
            report.say("LIES_DOWN", "he is laid down first, as key A7 lays him down")
        while lies.lying == P.Lies.NO and lies.why == P.KeyReason.NONE and time.monotonic() < end:
            time.sleep(LIE_DOWN_POLL_S)
            lies = hl.lie_down(ask=True)
        if lies.lying == P.Lies.YES:
            report.say("LYING", "he is limp" if lies.limp else "he lies", limp=bool(lies.limp))
            return True
        if lies.lying in said.NO_BOARD:
            report.say("NO_BOARD", said.NO_BOARD[lies.lying], lies=enum_name(P.Lies, lies.lying))
            return True
        name = enum_name(P.KeyReason, lies.why)
        why = said.not_lying(name) if lies.why else f"he was not down within {LIE_DOWN_WAIT_S:g} s"
    except HostRefused as e:
        if e.code != P.HostResultCode.UNKNOWN_TYPE:
            raise
        if not st.state & P.HostState.HAS_TELEMETRY or st.telemetry.mode == P.Mode.LIMP:
            return True
        name, why = "OLDER_MIND", "this mind is of an older build and cannot be asked to: kilo maintenance on, until he is limp, then again"
    report.problem("NOT_LAID_DOWN", f"he does not lie, so nothing is sent: {why}", why=name)
    return False


def _update(args: argparse.Namespace, hl: HostLink, plan: Any, said: Report) -> int:
    st = hl.status()
    before = st.mind_build
    body = f"{st.hello.fw_build:08x}" if st.state & P.HostState.HAS_HELLO else "unknown (no HELLO)"
    said.say("BEFORE", f"mind build {before:08x}, body build {body}", mind=f"{before:08x}",
             body=body if st.state & P.HostState.HAS_HELLO else None)
    try:
        behind = boot_count_behind(hl.rec_status(), DEFAULT_DIR)
    except (HostRefused, HostError):
        behind = None
    if behind:
        said.problem("BOOT_COUNT_BEHIND", f"warning: {behind}")
    m = plan.body[1] if plan.body is not None else None
    if plan.body is not None and not _update_body(args, hl, st, plan.body[0], m, said):
        _release(hl)
        return EXIT_ERR
    if plan.kernel is None:
        ok = _card_has_body(hl, m, UPDATE_CARD_WAIT_S)
        _release(hl)
        if not ok:
            said.problem("CARD_NOT_BODY", f"the card's body.json is not build {m.build:08x} after {UPDATE_CARD_WAIT_S:g} s: "
                         "the next boot's flash check would put the body back on the card's image (kilo status --host "
                         "shows the card)", build=f"{m.build:08x}")
            return EXIT_ERR
        said.say("BODY_KEPT", f"done; the card's body.json is build {m.build:08x}: the body stays on it at every boot", build=f"{m.build:08x}")
        return EXIT_OK
    serviced = _in_maintenance(hl)
    if serviced:
        said.say("ENDS_MAINTENANCE", f"{ENDS}: " + ("it is switched on again once he is back" if args.wait > 0 else
                                                    "with --wait 0 it stays off"), again=args.wait > 0)
    if not _laid_down(hl, hl.status(), said, args.as_he_is):
        _release(hl)
        return EXIT_ERR
    data = plan.kernel
    said.say("SENDING", f"sending {plan.kernel_path} ({len(data)} bytes, crc32 {zlib.crc32(data):08x})"
             f"{' with --force' if args.force else ''}", bytes=len(data), crc32=zlib.crc32(data), force=bool(args.force))
    end = time.monotonic() + UPDATE_CARD_WAIT_S
    while True:
        try:
            ust = hl.update(data, force=args.force, as_he_is=args.as_he_is, progress=_update_progress(args, said))
            break
        except HostRefused as e:
            if e.code == P.HostResultCode.FLASHING and time.monotonic() < end:
                time.sleep(0.5)  # the body image just flashed is still being written to the card
                continue
            if e.code == P.HostResultCode.IMAGE_BAD and e.text:
                said.problem("IMAGE_REFUSED", f"FAILED: the mind refused the image: {e.text}", why=e.code_name)
            else:
                said.problem("REFUSED", change("UPDATE", e.code_name, e.text) if e.code in CHANGE_REFUSED else f"the mind refused: {e}", why=e.code_name)
            _release(hl)
            return EXIT_ERR
    if ust.phase != P.UpdatePhase.DONE:
        said.problem("FAILED", f"FAILED: {describe_update_status(ust)}", why=enum_name(P.UpdateError, ust.error), received=ust.received)
        _release(hl)
        return EXIT_ERR
    said.say("DONE", f"DONE: kernel7.img on the SD card is the new kernel ({ust.image_size} bytes, crc32 "
             f"{ust.card_crc32:08x} read back); the mind is rebooting into it", bytes=ust.image_size, crc32=ust.card_crc32)
    hl.wait_closed(REBOOT_CLOSE_WAIT_S)
    hl.close()
    if args.wait <= 0:
        said.say("NOT_WAITING", "not waiting (--wait 0): kilo status --host shows both builds once he is back" +
                 (f"; {ENDED}" if serviced else ""), maintenance_ended=serviced)
        return EXIT_OK
    return _wait_for_mind(args.host, args.wait, before, getattr(args, "key", None), args.expect_build, m, serviced, said)


# Kilo keeps no previous kernel: the recovery from a kernel that does not come back is the card in a reader.
NOT_BACK = ("The card holds the new kernel and no other. Switch Kilo off and on once and run kilo status --host. "
            "If he still does not answer, the recovery is his SD card: switch him off, take the card out, put it "
            "in the laptop's card reader and write a build known to work with kilo card (on the laptop: "
            "tools/card-via-windows.sh write).")


def _wait_for_mind(addr: str, wait_s: float, before: int, key: Any = None, expect: int | None = None,
                   body: Any = None, serviced: bool = False, said: Report | None = None) -> int:
    """Poll the mind's port until it answers STATUS again (a Pi reboots and boots the card in a few seconds);
    then check its build (expect: the build sent, when known) and, with body (the manifest sent), that the
    body runs it, speaks the mind's protocol, and the boot flash check's body-result.txt is about it. serviced:
    he was in maintenance before: switched on again, whatever the checks say."""
    said = said or Report("update")
    start = time.monotonic()
    while True:
        left = wait_s - (time.monotonic() - start)
        if left <= 0:
            said.problem("NOT_BACK", f"the mind did not come back within {wait_s:g} s (port {addr}). {NOT_BACK}"
                         + (f" {ENDED}" if serviced else ""), waited_s=wait_s, maintenance_ended=serviced)
            return EXIT_ERR
        try:
            hl = HostLink.connect(addr, timeout=min(1.0, max(0.1, left)), key=key)
            build = hl.status().mind_build
        except HostKeyRefused as e:
            said.problem("KEY_REFUSED", f"the mind is back but refuses this laptop: {e}" + (f". {ENDED}" if serviced else ""),
                         maintenance_ended=serviced)
            return EXIT_ERR
        except (HostError, OSError):
            time.sleep(min(UPDATE_POLL_S, max(0.0, left)))
            continue
        break
    with hl:
        took = time.monotonic() - start
        same = "  (the same build as before)" if build == before else f"  (was {before:08x})"
        said.say("BACK", f"the mind is back after {took:.1f} s: mind build {build:08x}{same}", mind=f"{build:08x}", took_s=round(took, 1))
        try:
            return _check_back(hl, build, expect, body, start + wait_s, said)
        finally:
            if serviced:
                _maintenance_again(hl, start + wait_s, said)


def _check_back(hl: HostLink, build: int, expect: int | None, body: Any, deadline: float, said: Report) -> int:
    if expect is not None and build != expect:
        said.problem("OTHER_MIND", f"the mind runs build {build:08x}, not {expect:08x}, the one sent: the Pi did not "
                     "boot the new kernel (kilo status --host; the card holds it). If that does not change after "
                     "switching him off and on, the recovery is the card in a reader: kilo card", mind=f"{build:08x}", sent=f"{expect:08x}")
        return EXIT_ERR
    return EXIT_OK if body is None else _check_body_back(hl, body, deadline, said)


def _maintenance_again(hl: HostLink, deadline: float, said: Report) -> None:
    """Maintenance on after the restart that ended it: once the board has spoken and no boot flash runs (refused
    then), asked again until he is limp or lying down."""
    m, why = None, "the board has not spoken"
    while True:
        try:
            if hl.status().state & P.HostState.HAS_HELLO:
                m = hl.maintenance(1)
                if m.limp or m.why == P.KeyReason.NONE:
                    break
        except HostRefused as e:
            why = str(e)
        except HostError as e:
            why = str(e)
            break
        if time.monotonic() >= deadline:
            break
        time.sleep(UPDATE_POLL_S)
    if m is None:
        said.problem("MAINTENANCE_OFF", f"{ENDED} ({why})", why=why)
    else:
        said.say("MAINTENANCE_ON", f"the restart ended maintenance; it is switched on again: {maintenance_line(m)}", limp=bool(m.limp))


def _check_body_back(hl: HostLink, m: Any, deadline: float, said: Report) -> int:
    """After the reboot: the body's HELLO is m's build and the mind speaks its protocol, and the boot flash
    check (which runs once the body has spoken) wrote body-result.txt about m."""
    from kilo.cli_card import about, result_lines

    st, r = None, None
    while time.monotonic() < deadline:
        st = hl.status()
        if st.state & P.HostState.HAS_HELLO:
            r = card_result(hl)
            if about(r, m):
                break
        time.sleep(UPDATE_POLL_S)
    if st is None or not st.state & P.HostState.HAS_HELLO:
        said.problem("NO_BODY", "the mind is back but has no HELLO from the body (kilo status --host)")
        return EXIT_ERR
    facts = {"body": f"{st.hello.fw_build:08x}", "protocol": [st.hello.proto_major, st.hello.proto_minor]}
    seen = f"body build {st.hello.fw_build:08x}, protocol {st.hello.proto_major}.{st.hello.proto_minor}"
    held = undriven(st, r)
    if st.hello.fw_build != m.build or held:
        said.problem("OTHER_BODY", "\n".join([seen + (f": not build {m.build:08x}" if st.hello.fw_build != m.build else ""),
                                              *undriven_lines(held)]), sent=f"{m.build:08x}", undriven=held, **facts)
        return EXIT_ERR
    said.say("BODY", f"{seen}, the mind's protocol", **facts)
    if not about(r, m):
        said.problem("NO_FLASH_CHECK", "the boot flash check's body-result.txt is not about the image sent (yet?): "
                     "kilo status --host shows it")
        return EXIT_ERR
    said.say("FLASH_CHECK", "\nupdate: ".join(result_lines(r, m)), outcome=r.get("outcome"))
    if r.get("outcome") not in ("same", "flashed"):
        said.problem("FLASH_CHECK_FAILED", f"the boot flash check says {r.get('outcome', '?').upper()}", outcome=r.get("outcome"))
        return EXIT_ERR
    return EXIT_OK


def _prepare_update(args: argparse.Namespace) -> int | None:
    """Build or read and check the kernel and the body image for `kilo update`, as `kilo card` does
    (kilo.cli_card.prepare), before connecting (a build takes minutes): args.update_plan, and
    args.expect_build, the kernel's build when it is this checkout's. An exit code on failure."""
    from kilo.cli_card import CardError, kernel_build_id, prepare

    args.said = Report("update", args.json)
    try:
        with contextlib.redirect_stdout(sys.stderr) if args.json else contextlib.nullcontext():
            plan = prepare(args)
    except CardError as e:
        args.said.problem("NOT_READY", str(e), why=str(e))
        return args.said.end(EXIT_ERR)
    for w in plan.warnings:
        args.said.problem("WARNING", f"warning: {w}", why=w)
    build = kernel_build_id() if plan.kernel is not None and args.kernel is None else None
    args.expect_build = int(build, 16) if build else None
    args.update_plan = plan
    return None


def _release(hl: HostLink) -> None:
    try:
        hl.release_control()
    except HostError:
        pass


def _prepare_flash(args: argparse.Namespace) -> int | None:
    """Build or read the image for `kilo flash --host` (args.flash_image); an exit code on failure."""
    from kilo.tools.flash import FlashError, image_options, prepare_image

    try:
        args.flash_image = prepare_image(image_options(args))
    except FlashError as e:
        print(f"kilo flash: {e}", file=sys.stderr)
        return EXIT_ERR
    return None


def cmd_map(args: argparse.Namespace, hl: HostLink) -> int:
    """`kilo map [clear|save|status] --host IP`: what his map holds, and what the card has of it."""
    m = hl.map({"clear": 1, "save": 2}.get(args.mode, 0))
    if args.json:
        print(json.dumps(P.to_dict(m), indent=2))
        return EXIT_OK
    F = P.MapStatus
    if not m.flags & F.RUNS:
        print("no map: nothing works out where he is")
        return EXIT_ERR
    began = {P.MapFileEvent.LOADED: "he began with the card's map", P.MapFileEvent.OTHER_VERSION: "the card's map was of another version: set aside",
             P.MapFileEvent.DAMAGED: "the card's map was damaged: set aside", P.MapFileEvent.NO_CARD: "no card was there to read one from",
             P.MapFileEvent.LOAD_FAILED: "the card's map was not taken in (the estimator's core stopped): set aside"}.get(m.began, "the card had no map")
    where = "not begun yet" if not m.flags & F.BEGUN else "he has not found himself in it since the start" if m.flags & F.ADRIFT else "he is lost in it" if m.flags & F.LOST else "he knows where he is in it"
    print(f"map: {m.keys} keyframes, {m.landmarks} landmarks; {where}; {began}")
    print(f"grid: {m.known} cells of the floor known ({m.known * (m.cell / 1000) ** 2:.2f} m2), {m.walkable} of them floor he may walk on "
          f"({m.walkable * (m.cell / 1000) ** 2:.2f} m2); a cell is {m.cell} mm")
    print(f"card: saved {m.saves} times in this boot" + (f", {m.saved_bytes} B the last time" if m.saved_bytes else "") + (f"; {m.failed} times the card did not take it" if m.failed else ""))
    if args.mode == "clear":
        print("forgotten: he begins a new map where he stands, and the card's file is removed")
    return EXIT_OK


HOST_COMMANDS = {"status": cmd_status, "map": cmd_map, "posture": cmd_posture, "monitor": cmd_monitor, "log": cmd_log,
                 "flash": cmd_flash, "reboot": cmd_reboot, "update": cmd_update, "guard": cmd_guard,
                 "maintenance": cmd_maintenance, "sight": cmd_sight,
                 "trick": cmd_trick,
                 **cli_record.HOST_COMMANDS, "power": cli_power.cmd_power, "sound": cli_sound.cmd_sound,
                 "camera": cli_camera.cmd_camera,
                 "cal": lambda args, hl: __import__("kilo.cli_cal").cli_cal.cmd_cal_host(args, hl),
                 "param": lambda args, hl: __import__("kilo.cli_param").cli_param.cmd_param(args, hl),
                 "measure": lambda args, hl: __import__("kilo.cli_measure").cli_measure.cmd_host(args, hl)}


def parse_log_argv(argv: list[str], host: str | None, key: str | None = None) -> argparse.Namespace:
    """`kilo log` keeps its argv for kilo.logs (summary|replay|plot); over --host it is the live tail."""
    p = argparse.ArgumentParser(prog="kilo log --host", description="the mind's log: the last lines, then live")
    p.add_argument("--host", default=host, required=host is None, help="the mind's address, IP[:PORT]")
    p.add_argument("--key", default=key, metavar="PATH", help="this laptop's key file (kilo key init)")
    p.add_argument("--lines", "-n", type=int, default=None, help="lines of history first (default: all the mind "
                                                                 f"kept, up to {P.HOST_LOG_RING_LINES})")
    p.add_argument("--level", choices=[lv.name.lower() for lv in P.LogLevel], default="debug")
    p.add_argument("--duration", type=float, default=None, help="stop after S seconds (default: Ctrl-C)")
    p.add_argument("--no-follow", action="store_true", help="stop once the history is shown")
    p.add_argument("--save", nargs="?", const=cli_record.DEFAULT_OUT, default=None, metavar="DIR",
                   help=f"also write what is shown to DIR/kilo-<time>.log (default DIR {cli_record.DEFAULT_OUT})")
    p.add_argument("--previous", nargs="?", type=int, const=0, default=None, metavar="BOOT",
                   help="an earlier boot's log from the SD card (default: the boot before this one)")
    return p.parse_args(argv)


# Commands run on this machine alone; the others talk to Kilo, without --host found by mDNS (kilo.mdns).
LOCAL_ONLY = ("key", "find", "card", "model")


def wants_host(args: argparse.Namespace) -> bool:
    if getattr(args, "host", None):
        return True
    if args.cmd == "log":
        return "--host" in (args.log_argv or [])
    return not (args.cmd in LOCAL_ONLY
                or (args.cmd == "record" and getattr(args, "rec_cmd", None) == "decode")
                or (args.cmd == "power" and getattr(args, "file", None))
                or (args.cmd == "measure" and getattr(args, "measure_cmd", None) != "fetch"))


def _failed(args: argparse.Namespace, step: str, line: str, **facts: Any) -> int:
    """The command ends here, for a reason that is no answer of its own."""
    said: Report = getattr(args, "said", None) or Report(args.cmd, bool(getattr(args, "json", False)))
    said.problem(step, line, **facts)
    return said.end(EXIT_ERR)


def run_host(args: argparse.Namespace) -> int:
    """main() for `kilo --host ...`."""
    if args.cmd == "log":
        log_args = parse_log_argv(list(args.log_argv or []), getattr(args, "host", None), getattr(args, "key", None))
        args.host, args.lines, args.level, args.duration = (log_args.host, log_args.lines, log_args.level,
                                                            log_args.duration)
        args.no_follow, args.save, args.previous = log_args.no_follow, log_args.save, log_args.previous
        args.key = log_args.key
    fn = HOST_COMMANDS.get(args.cmd)
    if fn is None:
        return _unavailable(args.cmd)
    try:  # a .local name, or no --host at all: kilo.local by mDNS (the address found goes to stderr)
        args.host = mdns.host_address(getattr(args, "host", None))
    except mdns.MdnsError as e:
        return _failed(args, "NOT_FOUND", ("" if getattr(args, "host", None) else "needs --host IP[:PORT], and finding Kilo by "
                                                                                     "name failed: ") + str(e))
    if args.cmd == "flash":
        err = _prepare_flash(args)
        if err is not None:
            return err
    if args.cmd == "update":
        err = _prepare_update(args)
        if err is not None:
            return err
    try:
        hl = HostLink.connect(args.host, timeout=args.timeout, key=getattr(args, "key", None))
    except HostKeyRefused as e:
        return _failed(args, "KEY_REFUSED", str(e))
    except HostKeyProblem as e:
        return _failed(args, "NO_KEY", str(e))
    except (HostError, ValueError) as e:
        return _failed(args, "NO_CONNECTION", str(e))
    try:
        return fn(args, hl)
    except HostRefused as e:
        return _failed(args, "REFUSED", f"the mind refused: {e}", why=e.code_name)
    except HostError as e:
        return _failed(args, "LINK_LOST", str(e))
    finally:
        hl.close()

