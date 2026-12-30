#!/usr/bin/env bash
# Every check of the mind core on the Linux host, each a section with a folder of its own
# (build/integration/NAME), many at once:
#   built         the program, the core library for Python, the unit tests, the benches and the freestanding core (no
#                 libc or libstdc++ beyond memcpy/memset/memcmp, libm's float functions), whatever changed since
#                 the last run;
#   test_*        the C++ unit tests (sanitizers); test_record's recordings are then read by the laptop's reader;
#   live_test_*   the made rooms and tables once more, on the live model (the neck as his recordings have it);
#   generated     the Noise layer's known answers are current;
#   the rest      kilo-mind-host, the mind as a program, against the virtual body (the real body core), a silent
#                 body, a body of another program, a fake optiboot, and the laptop's `kilo` commands against it;
#   bench         last and alone: the engine's cost per tick on this machine.
#
# Time: the program and its body share one simulated clock (body_port.h, mind/kilo/vbody/lockstep.py), so a run
# takes as long as its computation and a busy machine changes nothing in it. A run with no laptop tool in it is
# played twice, side by side, and must give the same recording and the same log to the byte (`twice`). While a
# laptop tool talks to the mind, time passes at the machine's pace at most: the tools live by the machine's clock.
# One section (realtime) runs in real time on a pty, as a tool used by hand does.
#
#   kernel/host/test.sh [NAME...]    every section, or those named (a name or a shell pattern: test_* , laptop_*)
#   JOBS=N                   sections at once, compilers at once, and processes in one unit test (default: one for
#                            each 1200 MB of memory free, at most one a processor: tools/jobs.sh)
#   PYTHON=/path/to/python   interpreter with the mind's dependencies (default: this checkout's
#                            .venv/bin/python, else that of the checkout a git worktree belongs to, else
#                            ~/OpenCat/.venv/bin/python). The kilo package is always this checkout's mind/.
#   KILO_SOUNDS_DIR=DIR      another directory of sounds (the Makefile packs the same)
#   KILO_TEST_MAPS=DIR       test_vision also starts him with each .kmap in DIR (his own maps, as a fetch backs them up
#                            in ~/kilo-logs/maps): before an update, to know he takes the map on his card. Not set: no
#                            file of this machine is read, and the suite is the same everywhere.
#
# A section's output is in build/integration/NAME.txt; a failed one's is printed. Exit status: 0 when all passed.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd "$HERE/../.." && pwd)"
if [ -z "${PYTHON:-}" ]; then
    MAIN="$(cd "$REPO" && cd "$(git rev-parse --git-common-dir 2>/dev/null || echo .git)/.." 2>/dev/null && pwd || echo "$REPO")"
    for PYTHON in "$REPO/.venv/bin/python" "$MAIN/.venv/bin/python" "$HOME/OpenCat/.venv/bin/python"; do
        [ ! -x "$PYTHON" ] || break
    done
fi
export PYTHON PYTHONPATH="$REPO/mind:$HERE/tests${PYTHONPATH:+:$PYTHONPATH}"
export PYTHONUNBUFFERED=1  # what a tool printed is in its file at once: the sections wait for lines, not for times
HOST="$HERE/build/kilo-mind-host"
OUT="$HERE/build/integration"
JOBS="${JOBS:-$(bash "$REPO/tools/jobs.sh" 1200)}"
export KILO_TEST_JOBS="${KILO_TEST_JOBS:-$JOBS}"
"$PYTHON" "$REPO/protocol/gen.py" || exit 1
PROTO="$(sed -n 's/^#define KILO_PROTO_MAJOR \([0-9]*\)u$/\1/p' "$REPO/kernel/mind/proto/kilo_protocol.h")"
[ -n "$PROTO" ] || { echo "FAILED: no KILO_PROTO_MAJOR in kernel/mind/proto/kilo_protocol.h"; exit 1; }
VBODY_BUILD=45524f43  # the virtual body's HELLO.fw_build (kilo.vbody.core CORE_BUILD, "CORE")
FLASH_BUILD=3d441ec0  # the body image made for the flashing sections (prepare)
IMAGE="$OUT/image"    # body.bin and body.json, bad/: the same with a wrong CRC
KEYDIR="$OUT/keys"    # this run's throwaway key (never the user's ~/.config/kilo/host_key)
KEYS="$KEYDIR/authorized_keys"
export KILO_HOST_KEY="$KEYDIR/host_key"

# ---- what the sections share ------------------------------------------------------------------------------

kilo() { "$PYTHON" -m kilo.cli "$@"; }

end_jobs() { jobs -p | xargs -r kill 2>/dev/null || true; }  # a shell's trap: nothing it started outlives it

fail() { echo "FAILED: $*"; exit 1; }

wait_until() {  # wait_until <SECONDS> <command>: until it succeeds (the machine's time)
    local end=$((SECONDS + $1)); shift
    until "$@"; do
        [ $SECONDS -lt $end ] || fail "not in time: $*"
        sleep 0.02
    done
}

watched_last() {  # watched_last <MODE>: the last mode kilo monitor gave (cli_watch.jsonl)
    [ "$(grep -o '"mode": "[A-Z]*"' cli_watch.jsonl | tail -n 1)" = "\"mode\": \"$1\"" ]
}

wait_for() {  # wait_for <file> <grep -E pattern> [SECONDS]: until another program has written it (the machine's time)
    local end=$((SECONDS + ${3:-60}))
    until grep -Eq "$2" "$1" 2>/dev/null; do
        [ $SECONDS -lt $end ] || { echo "FAILED: no /$2/ in $1 in ${3:-60} s"; cat "$1"; exit 1; }
        sleep 0.02
    done
}

# The body program; a section may set another. It gets --lockstep and what start_body is given.
BODY=("$PYTHON" -m kilo.vbody.core)
BODY_ARGS=()

start_body() {  # start_body [args]: the body in lockstep on ./body.sock; BODY_PID, body.log
    rm -f body.sock body.log  # (an earlier body's: its lines are not this one's)
    "${BODY[@]}" --lockstep body.sock "${BODY_ARGS[@]}" "$@" > body.log 2>&1 &
    BODY_PID=$!
    wait_for body.log "in lockstep on|Error|error:"
    grep -q "in lockstep on" body.log || { echo "FAILED: the body did not start"; cat body.log; exit 1; }
}

stop_body() {
    kill "$BODY_PID" 2>/dev/null || true
    wait "$BODY_PID" 2>/dev/null || true
    if grep "script: FAILED" body.log; then exit 1; fi
}

# recorded <file...> <<END: a check in Python of what a run recorded, or of a tool's --json (tests/recorded.py)
recorded() { "$PYTHON" -c "from recorded import *; exec(compile(sys.stdin.read(), 'test.sh', 'exec'))" "$@"; }

script() { cat > script.txt; }  # script <<END: what happens in the next run (kilo.vbody.lockstep Script)

one_run() {  # one_run <seconds of Kilo's time> <mind args>: ./script.txt played, mind.log and recording.blocks
    local secs="$1"; shift
    start_body --script script.txt
    status=0
    "$HOST" --lockstep body.sock --duration "$secs" --record-out recording.blocks "$@" 2> mind.log || status=$?
    stop_body
}

# twice <seconds> <mind args>: the run of ./script.txt, played twice side by side in run/ and again/: the same
# recording and the same log, or nothing else it shows can be trusted. The checks then read run/recording.blocks.
twice() {
    local r pids=()
    for r in run again; do
        mkdir -p $r
        cp script.txt $r/
        (
            trap end_jobs EXIT
            cd $r
            one_run "$@"
            [ "$status" -eq 0 ] || { echo "FAILED: exit status $status"; cat mind.log; exit 1; }
        ) &
        pids+=($!)
    done
    for r in "${pids[@]}"; do wait "$r"; done
    cmp run/recording.blocks again/recording.blocks || fail "the same run twice, two recordings"
    diff run/mind.log again/mind.log || fail "the same run twice, two logs"
    [ -s run/recording.blocks ] || fail "nothing recorded"
}

run_mind() {  # run_mind <name> <mind args>: in the background, MIND_PID; NAME.log, and at its end NAME.blocks
    local name="$1"; shift
    "$HOST" --lockstep body.sock --authorized-keys "$KEYS" --record-out "$name.blocks" "$@" 2> "$name.log" &
    MIND_PID=$!
}

serve_mind() {  # serve_mind <mind args>: a body and a mind that serves the laptop at $H; mind.log. HELLO is over.
    start_body --control control.fifo
    run_mind mind --listen 127.0.0.1:0 "$@"
    wait_for mind.log "listening on port [0-9]+"
    H="127.0.0.1:$(grep -o 'listening on port [0-9]*' mind.log | grep -o '[0-9]*$')"
    play "wait 1"
}

PLAYED=0
play() {  # play <script lines>: Kilo's time runs free until the body has done them
    PLAYED=$((PLAYED + 1))
    printf '%s\nsay played %d\n' "$1" $PLAYED > control.fifo
    wait_for body.log "^script: (played $PLAYED\$|FAILED)"
    if grep "script: FAILED" body.log; then cat mind.log; exit 1; fi
}

stop_mind() {  # it ends well when asked to
    kill -INT "$MIND_PID"
    wait "$MIND_PID" || { echo "FAILED: kilo-mind-host exit status $?"; cat mind.log; exit 1; }
    stop_body
}

card_firmware() {  # card_firmware <dir>: the Pi's firmware files, as if downloaded
    local f
    mkdir -p "$1"
    for f in bootcode.bin start_cd.elf fixup_cd.dat LICENCE.broadcom; do printf 'firmware %s\n' "$f" > "$1/$f"; done
}

fake_kernels() {  # fake_kernels <dir> <zeros>: card/kernel7.img the old one, kernel7.img a new one with this run's key
    "$PYTHON" - "$1" "$2" <<'EOF'
import sys
from pathlib import Path
from kilo import hostkey
from kilo.protocol import kilo_protocol as P
d, key = Path(sys.argv[1]), hostkey.load()   # this run's throwaway key ($KILO_HOST_KEY)
mark = P.HOST_UPDATE_MARKER.encode()
(d / "card" / "kernel7.img").write_bytes(b"old kernel " + mark + b"\0" * 900)
(d / "kernel7.img").write_bytes(b"new kernel " + mark + key.public + b"\0" * int(sys.argv[2]))
EOF
}

# ---- built before the sections -----------------------------------------------------------------------------

prepare() {
    make -s -C "$HERE" -j"$JOBS" all core tests benches freestanding arith
    KILO_CORE_BUILT="$("$PYTHON" -c "from kilo import core; print(core.HOST)")"  # (no Python here builds it again)
    export KILO_CORE_BUILT
    # The key: kilo key init makes it, kilo key show gives the line kilo-mind-host --authorized-keys reads, as
    # the kernel build does.
    kilo --key "$KEYDIR/host_key" key init --name test@kernel-host 2> "$OUT/key_init.txt" > "$KEYDIR.line"
    [ "$(stat -c %a "$KEYDIR/host_key")" = 600 ] && [ "$(stat -c %a "$KEYDIR")" = 700 ] ||
        { ls -la "$KEYDIR"; fail "the key's modes"; }
    kilo --key "$KEYDIR/host_key" key show 2> /dev/null > "$KEYS"
    cmp -s "$KEYDIR.line" "$KEYS" || fail "key init and key show differ"
    recorded "$KEYS" <<'EOF'
from kilo import hostkey
check(Path(sys.argv[1]).read_text() == hostkey.load().line() + "\n", "the line is not the key's")
EOF
    "$PYTHON" - "$IMAGE" "$FLASH_BUILD" <<'EOF'
import random, sys
from pathlib import Path
from kilo.tools import body_image as BI
out, build = Path(sys.argv[1]), int(sys.argv[2], 16)
data = random.Random(4).randbytes(31234)        # 245 pages, the last one partial
m = BI.make_manifest(data, build)
(out / "bad").mkdir(parents=True)
BI.write_image(out, data, m)
bad = BI.Manifest(build=build, size=m.size, crc32=m.crc32 ^ 0x80)
BI.write_image(out / "bad", data, bad)
print(f"   image: {m.size} bytes, build {m.build:08x}, crc32 {m.crc32:08x}")
EOF
}

# ---- the unit tests and what is generated --------------------------------------------------------------------

unit_test() {  # unit_test <name>
    local under=()
    # ThreadSanitizer cannot map its shadow beside a randomised layout here
    [ "$1" != test_card_hand ] || under=(setarch "$(uname -m)" -R)
    local vectors=build/vectors.txt
    [ "$1" != test_noise ] || vectors=tests/noise_vectors.txt
    # (live_NAME: the same test built on the live model, build/live/NAME)
    local program="build/$1"
    [[ $1 != live_* ]] || program="build/live/${1#live_}"
    (cd "$HERE" && "${under[@]}" "$program" "$vectors")
}

# test_record writes the recordings it makes to $KILO_RECORD_OUT, and the laptop's reader is checked on them
section_test_record() {
    export KILO_RECORD_OUT="$OUT/records"  # (where the Python suite looks for them too)
    mkdir "$KILO_RECORD_OUT"
    unit_test test_record
    "$PYTHON" -m pytest -q -p no:cacheprovider "$REPO/mind/tests/test_logs_events.py"
}

section_generated() {
    # The Pi kernel's Makefile must track headers (-MMD on its C++ rule): without it an incremental build keeps
    # objects compiled against old class layouts, which is the kernel that stood unasked on Kilo.
    grep -Eq '^\s*@\$\(CPP\) \$\(CPPFLAGS\) -MMD -MP -c -o \$@ \$<' "$REPO/kernel/Makefile" ||
        fail "kernel/Makefile's %.cpp rule has no -MMD -MP: incremental Pi builds would go stale"
    "$PYTHON" "$HERE/tests/gen_noise_vectors.py" | cmp -s - "$HERE/tests/noise_vectors.txt" ||
        fail "stale; run: $PYTHON kernel/host/tests/gen_noise_vectors.py > kernel/host/tests/noise_vectors.txt"
    echo "   the Noise layer's known answers: current"
}

# ---- the program and a body: start, no body, another protocol --------------------------------------------------

pty_run() {  # pty_run <name> <seconds> <body command>: in real time on a pty; status, NAME.mind.log
    local name="$1" secs="$2" pty; shift 2
    "$@" > "$name.body.log" 2>&1 &
    local pid=$!
    wait_for "$name.body.log" "/dev/pts/[0-9]+"
    pty="$(grep -o '/dev/pts/[0-9]*' "$name.body.log" | head -1)"
    status=0
    "$HOST" --port "$pty" --duration "$secs" --record-out "$name.blocks" 2> "$name.mind.log" || status=$?
    kill $pid
    wait $pid 2>/dev/null || true
}

section_realtime() {
    pty_run host 3 "$PYTHON" -m kilo.vbody.core
    [ "$status" -eq 0 ] || { cat host.mind.log; fail "exit status $status"; }
    recorded host.blocks "$PROTO" "$VBODY_BUILD" <<'EOF'
r = Run(sys.argv[1])
hello = r.body_sent(P.Hello)
check(hello and hello[0].proto_major == int(sys.argv[2]) and hello[0].fw_build == int(sys.argv[3], 16), f"HELLO: {hello}")
r.some("LOOP", telemetry=lambda n: n > 0)
check(r.body_sent(P.Stats), "no STATS_REQ was answered")
r.link_is_clean()
EOF
    # a silent pty (no body): exit 1, nothing ever came from it
    pty_run silent 1 "$PYTHON" "$HERE/tests/fake_body.py" --silent
    [ "$status" -eq 1 ] || { cat silent.mind.log; fail "exit status $status, want 1"; }
    recorded silent.blocks <<< 'check(not [f for f in Run(sys.argv[1]).s.frames if f.direction == "rx"], "a silent body was heard")'
    # a body of protocol 1, and one built from another spec: exit 2, refusing to drive
    local other
    for other in proto-major board-spec; do
        pty_run "$other" 2 "$PYTHON" "$HERE/tests/fake_body.py" "--$other" 1
        [ "$status" -eq 2 ] || { cat "$other.mind.log"; fail "$other: exit status $status, want 2"; }
        recorded "$other.blocks" <<'EOF'
r = Run(sys.argv[1])
own = [s["board_spec"] for s in r.some("START")]
check(all(1 in (h.proto_major, h.board_spec) and h.board_spec != 0 for h in r.body_sent(P.Hello)) and r.body_sent(P.Hello), "its HELLO")
check(set(own) == {P.BOARD_SPEC}, f"what the mind says it is built from: {own}")
check(not r.mind_sent(P.SetPosture) and not r.mind_sent(P.Pose), "a body of another program was driven")
EOF
    done
}

# ---- the laptop interface: kilo --host against kilo-mind-host --listen ----------------------------------------

section_laptop_status() {
    serve_mind
    kilo --host "$H" status > cli_status.txt
    [ -s cli_status.txt ] || fail "kilo status printed nothing"
    kilo status --host "$H" --json > cli_status.json
    kilo guard off --host "$H" --json > cli_guard_off.json
    kilo guard --host "$H" --json > cli_guard.json
    kilo guard on --host "$H" --json > cli_guard_on.json
    kilo maintenance on --host "$H" --json > cli_maintenance_on.json
    kilo maintenance --host "$H" --json > cli_maintenance.json
    kilo maintenance off --host "$H" --json > cli_maintenance_off.json
    stop_mind
    recorded mind.blocks "$PROTO" "$VBODY_BUILD" "$(cat "$HERE/build/mind-build-id")" <<'EOF'
r = Run(sys.argv[1])
st = holds("cli_status.json", hello__proto_major=int(sys.argv[2]), hello__fw_build=sys.argv[3], mind_build=sys.argv[4],
           state=lambda s: {"LINK_CONNECTED", "BODY_ALIVE", "CONTACT"} <= set(s), clients=1, guard__enabled=1,
           guard__zone=lambda z: z in ("green", "blue", "red"), link__decode_errors=0)
for name, on in (("guard_off", 0), ("guard", 0), ("guard_on", 1)):
    holds(f"cli_{name}.json", enabled=on)
for name, on in (("maintenance_on", 1), ("maintenance", 1), ("maintenance_off", 0)):
    holds(f"cli_{name}.json", on=on)
check([g["on"] for g in r.all("GUARD", event=P.GuardEvent.SWITCHED)] == [0, 1], "the mind recorded the guard switched")
r.in_order(("ACTIVITY", dict(holder=P.Activity.MAINTENANCE)), ("ACTIVITY", dict(holder=lambda h: h != P.Activity.MAINTENANCE)))
r.link_is_clean()
print("   the mind and body builds, the guard and maintenance switched, asked and switched back")
EOF
}

section_laptop_camera() {
    # Kilo's camera: kilo-mind-host --camera sends a generated test pattern (made_pictures.h). The pictures go to a
    # throwaway folder outside the repository.
    serve_mind --camera
    CAMDIR="$(mktemp -d)"
    kilo camera --host "$H" --json > cli_camera.json
    kilo camera snap --host "$H" -o "$CAMDIR/snap.png" > cli_camera_snap.txt
    kilo camera stream --host "$H" --for 3 --dir "$CAMDIR/stream" > cli_camera_stream.txt
    sed 's/^/   /' cli_camera_stream.txt
    "$PYTHON" "$HERE/tests/check_pictures.py" "$CAMDIR" || { echo "FAILED: the pictures are not the test pattern"; exit 1; }
    rm -rf "$CAMDIR"
    # a sight session: every working picture, until it is ended; none while he lies limp, none in maintenance
    ! kilo sight session on --host "$H" --json > cli_session_limp.json || fail "a session of him lying limp"
    kilo --host "$H" posture stand --for 1 > /dev/null
    kilo sight session on --host "$H" --json > cli_session_on.json
    kilo monitor --host "$H" --duration 1 > /dev/null || true
    kilo sight session --host "$H" --json > cli_session.json
    kilo sight session off --host "$H" --json > cli_session_off.json
    kilo maintenance on --host "$H" > /dev/null
    ! kilo sight session on --host "$H" > cli_session_refused.txt || fail "a session in maintenance"
    stop_mind
    recorded mind.blocks <<'EOF'
r = Run(sys.argv[1])
holds("cli_session_limp.json", on=0, why=P.KeyReason.LIMP)
holds("cli_session_on.json", on=1, left_s=P.LOOP_SIGHT_SESSION_S, why=0)
holds("cli_session.json", on=1, pictures=lambda n: n > 0)
holds("cli_session_off.json", on=0)
r.in_order(("REQUEST", {"what": P.RequestWhat.SIGHT, "accepted": 0, "reason": P.KeyReason.LIMP}),
           ("REQUEST", {"what": P.RequestWhat.SIGHT, "accepted": 1}), ("SIGHT_SESSION", {"event": P.SightSessionEvent.BEGAN}),
           ("SIGHT_SESSION", {"event": P.SightSessionEvent.ASKED, "pictures": lambda n: n > 0}),
           ("REQUEST", {"what": P.RequestWhat.SIGHT, "accepted": 0, "reason": P.KeyReason.MAINTENANCE}))
r.in_order(("SIGHT_USE", {"by": P.SightUse.SESSION, "why": P.SightSessionEvent.BEGAN}), ("SIGHT_USE", {"by": 0, "why": P.SightSessionEvent.ASKED}))
now = holds("cli_camera.json", now__state="capturing", now__error=lambda e: e in (0, "none"), now__fps=15)["now"]
check((now["sensor"], now["width"], now["height"], now["format"]) == (0x5647, 640, 480, "GBRG10P"), f"kilo camera: {now}")
r.some("CAMERA", state=P.CameraState.CAPTURING, error=0, sensor=now["sensor"], width=now["width"], height=now["height"], fps=15)
check(events.frames(r.s)[0][1] == 1, "the first frame")
EOF
}

section_sight() {  # the camera's stages and records while he walks (check_sight.py says what must hold)
    script <<'END'
wait 1
ir 0x02      # B6: stand
wait 2
ir 0x68      # A4: trot forward
wait 5
ir 0x02      # B6: stand (the quick stop first)
wait 2
end
END
    twice 12 --remote --seed 3 --pictures
    local r
    for r in blind short; do  # the same without the camera, and with too little RAM for the pictures
        mkdir -p $r
        cp script.txt $r/
    done
    (cd blind && one_run 12 --remote --seed 3 && [ "$status" -eq 0 ]) || fail "the run without the camera"
    (cd short && one_run 12 --remote --seed 3 --pictures --record-mb 2 && [ "$status" -eq 0 ]) || fail "the run short of RAM"
    recorded run/recording.blocks <<'EOF'
r = Run(sys.argv[1])
r.some("WALK_END", ok=1, streamed=1)
r.link_is_clean()
EOF
    "$PYTHON" "$HERE/tests/check_sight.py" run/recording.blocks blind/recording.blocks short/recording.blocks
}

section_senses() {  # what he senses is whole in the recording (check_senses.py says what must hold)
    script <<'END'
wait 1
ir 0x02      # B6: stand
wait 3
ir 0x68      # A4: trot forward
wait 3
ir 0x02      # B6: stand (the quick stop first)
wait 2
att 0 0 60 0 0   # shaken
wait 0.3
att 0 0
wait 2
end
END
    twice 13 --remote --seed 3 --camera
    "$PYTHON" "$HERE/tests/check_senses.py" run/recording.blocks
}

section_laptop_sound() {
    # Kilo's sounds: kilo-mind-host has kernel/sounds/*.wav packed as the kernel has
    # (none is fine: every play request is then a counted no-op), "played" into a buffer by the clock.
    serve_mind
    NSOUNDS="$( (find "${KILO_SOUNDS_DIR:-$REPO/kernel/sounds}" -maxdepth 1 -iname '*.wav' 2>/dev/null || true) | wc -l)"
    kilo sound --host "$H" --json > cli_sound_first.json
    kilo sound list --host "$H" --json > cli_sound_list.json
    kilo sound volume 40 --host "$H" --json > cli_sound_volume.json
    kilo sound off --host "$H" --json > cli_sound_off.json
    kilo sound play meow --host "$H" --json > cli_sound_play_off.json && fail "a play while off is no success"
    kilo sound on --host "$H" --json > cli_sound_on.json
    kilo sound play no_such_sound --host "$H" --json > cli_sound_play_bad.json && fail "an unknown sound is no success"
    kilo sound --host "$H" --json > cli_sound.json
    FIRST=
    if [ "$NSOUNDS" -gt 0 ]; then
        FIRST="$("$PYTHON" -c "import json; print(json.load(open('cli_sound_list.json'))[0]['name'])")"
        kilo sound play "$FIRST" --host "$H" --json > cli_sound_play.json
        play "wait 0.3"
    fi
    stop_mind
    recorded mind.blocks "$NSOUNDS" "$FIRST" <<'EOF'
r, n, first = Run(sys.argv[1]), int(sys.argv[2]), sys.argv[3]
volume = holds("cli_sound_first.json", enabled=1, sounds=n)["volume"]
check(0 < volume <= 100 and volume != 40, f"the volume at start: {volume}")
check(len(json.load(open("cli_sound_list.json"))) == n, f"kilo sound list: not {n} sounds")
holds("cli_sound_volume.json", enabled=1, volume=40)
holds("cli_sound_off.json", enabled=0, volume=40)
holds("cli_sound_play_off.json", result="off" if n else "no_sounds")
holds("cli_sound_on.json", enabled=1)
holds("cli_sound_play_bad.json", result="unknown" if n else "no_sounds")
holds("cli_sound.json", enabled=1, volume=40)
if first:
    holds("cli_sound_play.json", result="queued")
    r.some("SOUND", name=first, asked=first, volume=40)
EOF
}

# an unknown key, no key file, a key others can read, a plaintext frame
section_laptop_refused() {
    serve_mind
    kilo --key stranger_key key init --name stranger 2> /dev/null > /dev/null
    set +e
    kilo --key stranger_key --host "$H" status > "cli_stranger.txt" 2>&1
    s1=$?
    kilo --key no_such_key --host "$H" status > "cli_nokey.txt" 2>&1
    s2=$?
    chmod 644 stranger_key
    kilo --key stranger_key --host "$H" status > "cli_unsafe.txt" 2>&1
    s3=$?
    set -e
    [ "$s1" -eq 1 ] && [ "$s2" -eq 1 ] && [ "$s3" -eq 1 ] || { echo "FAILED: refusals exit $s1 $s2 $s3, want 1"; exit 1; }
    chmod 600 stranger_key
    recorded "$H" <<'EOF'
import os
from kilo import hostkey
from kilo.hostlink import HostKeyRefused, HostLink
def refusal(error, call, said):  # why, as the library raises it; the command said the same, in its one line
    try:
        call()
    except error as e:
        check(Path(said).read_text() == f"kilo status: {e}\n", f"{said}: {Path(said).read_text()!r}, not {e}")
        return e
    fail(f"{said}: no {error.__name__}")
stranger = Path("stranger_key")
print("  ", refusal(HostKeyRefused, lambda: HostLink.connect(sys.argv[1], key=str(stranger)), "cli_stranger.txt"))
print("  ", refusal(hostkey.HostKeyMissing, lambda: hostkey.load("no_such_key"), "cli_nokey.txt"))
os.chmod(stranger, 0o644)
print("  ", refusal(hostkey.HostKeyUnsafe, lambda: hostkey.load(stranger), "cli_unsafe.txt"))
EOF
    "$PYTHON" "$HERE/tests/plaintext_client.py" "$H"
    stop_mind
}

section_laptop_drive() {
    serve_mind
    kilo --host "$H" monitor --json --rate 10 --duration 2 > cli_monitor.jsonl
    # 10 a second of Kilo's own time: his 50 Hz ticks, every 5th
    "$PYTHON" - cli_monitor.jsonl <<'EOF'
import json, sys
t = [json.loads(x)["tick"] for x in open(sys.argv[1])]
gaps = [b - a for a, b in zip(t, t[1:])]
print(f"   monitor: {len(t)} telemetry records in 2 s at 10 Hz, {sum(gaps) / max(1, len(gaps)):.1f} ticks apart")
assert len(t) >= 5 and 4.5 <= sum(gaps) / len(gaps) <= 6.5, t
EOF
    kilo --host "$H" posture stand --for 1 > cli_posture.txt
    kilo log --host "$H" --lines 30 --duration 1 > cli_log.txt
    # The controller lost, seen in the body's telemetry by an observer: hold LIMP (mode LIMP), kill -9 the
    # holder (its socket closes), and he stays as he is.
    "$PYTHON" -m kilo.cli --host "$H" monitor --json --rate 20 > cli_watch.jsonl &  # (no function: $! must be python)
    local watch=$! limp
    wait_for cli_watch.jsonl '"mode"'
    "$PYTHON" -m kilo.cli --host "$H" posture limp > cli_limp.txt 2>&1 &
    limp=$!
    wait_for cli_watch.jsonl '"mode": "LIMP"'
    kill -9 $limp
    wait $limp 2>/dev/null || true
    sleep 3  # (long past the socket's end, for a move he should not make)
    watched_last LIMP || fail "he did not stay as he was"
    kill $watch
    wait $watch 2>/dev/null || true
    stop_mind
    recorded mind.blocks <<'EOF'
r = Run(sys.argv[1])
asked = r.all("REQUEST", asker=P.RequestAsker.LAPTOP, what=P.RequestWhat.POSTURE)
STAND, LIMP = P.Posture.STAND, P.Posture.LIMP
check([(q["posture"], q["accepted"]) for q in asked] == [(STAND, 1), (LIMP, 1)],
      f"the laptop's STAND and its LIMP, and nothing as it let go or its holder died: {asked}")
flags = [bool(a["flags"] & P.ActivityFlags.LAPTOP) for a in r.all("ACTIVITY")]
check(sum(b and not a for a, b in zip([False] + flags, flags)) == 2 and not flags[-1], f"the laptop held him twice: {flags}")
modes = [json.loads(x)["mode"] for x in open("cli_watch.jsonl") if x.endswith("\n")]
print(f"   controller killed: modes {modes[0]} -> LIMP x{modes.count('LIMP')} -> {modes[-1]}")
r.link_is_clean()
# kilo log --host brings the mind's own lines: the history, then those written while it listened
brought("mind.log", "cli_log.txt")
shown(r, "cli_log.txt")
EOF
}

section_laptop_calibration() {
    serve_mind
    kilo cal show --host "$H" > cli_cal_show.txt
    recorded "$H" <<'EOF'
from kilo import calibration
from kilo.hostlink import HostLink
with HostLink.connect(sys.argv[1]) as hl:
    offsets = list(hl.cal().offset)
shown = open("cli_cal_show.txt").read().splitlines()
check(any(offsets) and set(calibration.range_lines(offsets)) <= set(shown), f"each joint's offset and reach: {offsets}")
EOF
    stop_mind
    recorded mind.blocks <<< 'Run(sys.argv[1]).link_is_clean()'
}

section_laptop_params() {
    serve_mind
    kilo param --host "$H" --json > cli_param_list.json
    stop_mind
    recorded mind.blocks <<'EOF'
want = {(p.id, n, p.default, p.default, p.unit, bool(p.model)) for n, p in P.PARAMS_BY_NAME.items()}
params = json.load(open("cli_param_list.json"))
got = {(v["id"], v["name"], v["value"], v["default"], v["unit"], v["model"]) for v in params}
check(got == want, f"the board's params are the spec's: {got ^ want}")
check(all(v["min"] <= v["value"] <= v["max"] for v in params), "each within its range")
Run(sys.argv[1]).link_is_clean()
EOF
}

# REBOOT: kilo reboot --host takes control, the mind answers OK, latches REST
# and kilo-mind-host exits with status 3 (the Circle kernel reboots the Pi there).
section_laptop_reboot() {
    serve_mind
    kilo maintenance on --host "$H" > /dev/null
    kilo reboot --host "$H" > cli_reboot.txt 2>&1 || { cat cli_reboot.txt mind.log; fail "kilo reboot --host exit"; }
    cat cli_reboot.txt
    status=0
    wait "$MIND_PID" || status=$?
    stop_body
    [ "$status" -eq 3 ] || { echo "FAILED: kilo-mind-host exit status $status, not 3"; cat mind.log; exit 1; }
    recorded mind.blocks <<'EOF'
from kilo import cli_host
r = Run(sys.argv[1])
check([(x["by"], x["rest"]) for x in r.all("RESTART")] == [(P.RestartBy.LAPTOP, 1)], "asked for by the laptop, REST first")
# (the tool's notices, before and after: its own constants)
said = open("cli_reboot.txt").read()
check(0 <= said.find(cli_host.ENDS) < said.find(cli_host.ENDED), f"maintenance, before and after: {said}")
EOF
}

# Kernel update: kilo update --host --no-body writes a fake kernel (with the marker) into
# kilo-mind-host --card DIR, which stands for the SD card. The mind installs it
# (kernel7.img the new one, no previous kernel kept) and exits 3 as for
# REBOOT; the CLI waits for the mind to come back (restarted here on the same
# port, without --card) and prints its build. Before that, an image without
# the marker is refused by the CLI and by the mind, and the card is unchanged.
section_update_kernel() {
    mkdir card
    printf 'OLD KERNEL\n' > "card/kernel7.img"
    printf 'STALE\n' > "card/kernel7.old"
    cp "$REPO/kernel/boot/config.txt" "card/config.txt"
    "$PYTHON" - . <<'EOF'
import sys
from kilo import hostkey
from kilo.protocol import kilo_protocol as P
pattern = bytes((i * 131 + 7) % 256 for i in range(200000))
marker = P.HOST_UPDATE_MARKER.encode()
pub = hostkey.load().public  # built in, as kernel/keys/gen_keys.py puts the keys into a real kernel
img = pattern[:150000] + marker + pattern[150000 + len(marker):]
open(f"{sys.argv[1]}/kernel7.img", "wb").write(img[:100000] + pub + img[100000 + len(pub):])
open(f"{sys.argv[1]}/nokey.img", "wb").write(img)
open(f"{sys.argv[1]}/loader.img", "wb").write(pattern[:60000])
EOF
    serve_mind --remote --card card
    play "ir 0x02
until 15 posture stand
wait 2"  # he stands: an update lays him down first
    set +e
    kilo update --host "$H" --no-body --kernel "loader.img" > "cli_loader.txt" 2>&1
    s1=$?
    set -e
    [ "$s1" -eq 1 ] || { echo "FAILED: kilo update of an image without the marker: exit $s1"; cat "cli_loader.txt"; exit 1; }
    set +e
    kilo update --host "$H" --no-body --kernel "nokey.img" > "cli_nokey.txt" 2>&1
    s1=$?
    set -e
    [ "$s1" -eq 1 ] || { echo "FAILED: kilo update of a kernel without this laptop's key: exit $s1"; cat "cli_nokey.txt"; exit 1; }
    recorded <<'EOF'
from kilo import hostkey, kernel_image
for name in ("loader", "nokey"):  # the command refused each for what the check itself says of it
    image, said = Path(f"{name}.img"), Path(f"cli_{name}.txt").read_text()
    errors, _ = kernel_image.check_kernel(image.read_bytes(), image, False, hostkey.load(), "write")
    check(len(errors) == 1 and errors[0] in said, f"{name}: {errors}: {said}")
EOF
    "$PYTHON" - "$H" "loader.img" <<'EOF'
import sys
from kilo.hostlink import HostLink, HostRefused
from kilo.protocol import kilo_protocol as P
seen = []
with HostLink.connect(sys.argv[1]) as hl:
    try:
        hl.update(open(sys.argv[2], "rb").read())
        raise SystemExit("the mind took a kernel while he stood")
    except HostRefused as e:
        assert e.code == P.HostResultCode.NOT_LYING, e  # (one of his idle moves playing or not)
    lies = hl.lie_down()
    while not lies.lying:
        assert lies.why == P.KeyReason.NONE, lies
        lies = hl.lie_down(ask=True)
    try:  # at once: he lies, so an update may begin
        hl.update(open(sys.argv[2], "rb").read(), progress=seen.append)
        raise SystemExit("the mind installed an image without the marker")
    except HostRefused as e:
        assert e.code == P.HostResultCode.IMAGE_BAD and "NOT_A_KERNEL" in e.text, e
    assert seen and seen[-1].phase == P.UpdatePhase.FAILED and seen[-1].error == P.UpdateError.NOT_A_KERNEL, seen
    hl.release_control()
EOF
    [ "$(cat "card/kernel7.img")" = "OLD KERNEL" ] && [ ! -e "card/kernel7.new" ] \
        || { echo "FAILED: a refused image changed the card"; ls -l "card"; exit 1; }
    play "wait 3
ir 0x02
until 15 posture stand
wait 2"
    kilo update --host "$H" --no-body --kernel "kernel7.img" --wait 20 > "cli_update.txt" 2>&1 &
    CLI_PID=$!
    set +e
    wait "$MIND_PID"
    status=$?
    set -e
    [ "$status" -eq 3 ] || { echo "FAILED: kilo-mind-host exit status $status, not 3"; cat mind.log; exit 1; }
    echo "   kilo-mind-host exit status $status after the update; restarting it on port $H"
    run_mind mind2 --listen "$H"
    set +e
    wait "$CLI_PID"
    s2=$?
    set -e
    cat "cli_update.txt"
    [ "$s2" -eq 0 ] || { echo "FAILED: kilo update --host exit $s2"; cat mind.log "mind2.log"; exit 1; }
    "$PYTHON" - "$H" <<'EOF'
import sys
from kilo.hostlink import HostLink, HostRefused
with HostLink.connect(sys.argv[1]) as hl:
    try:
        hl.update(b"x" * 100, force=True)
        raise SystemExit("kilo-mind-host without --card took an update")
    except HostRefused as e:
        assert e.code_name == "UNSUPPORTED", e
        print(f"   without --card: {e}")
EOF
    kill -INT "$MIND_PID"
    wait "$MIND_PID" || true
    stop_body
    cmp "kernel7.img" "card/kernel7.img" || { echo "FAILED: kernel7.img is not the image sent"; exit 1; }
    [ ! -e "card/kernel7.old" ] || { echo "FAILED: the previous kernel kept as kernel7.old"; exit 1; }
    [ ! -e "card/kernel7.new" ] || { echo "FAILED: kernel7.new left on the card"; exit 1; }
    cmp "$REPO/kernel/boot/config.txt" "card/config.txt" || { echo "FAILED: config.txt changed"; exit 1; }
    echo "   the card: kernel7.img the new kernel, no kernel7.old, no kernel7.new"
    recorded mind.blocks mind2.blocks <<'EOF'
r, R, W = Run(sys.argv[1]), P.HostResultCode, P.ChangeWhat.UPDATE
check([(x["by"], x["rest"]) for x in r.all("RESTART")] == [(P.RestartBy.UPDATE, 1)], "for the update, REST first")
changes = [(c["what"], c["code"], c["as_he_is"]) for c in r.all("CHANGE")]
check(changes == [(W, R.NOT_LYING, 0), (W, R.OK, 0)], f"refused while he stood, begun once he lay: {changes}")
began = r.all("CHANGE", code=R.OK)[0]["t_us"]
ways = [(p.trick, p.reason) for p in events.plays(r.s) if p.begin_us < began and p.trick.startswith("be_")]  # (not his idle moves)
check(ways[-2:] == [("be_standing", "DONE"), ("be_resting", "DONE")], f"he stood, and was laid down by the model's way: {ways}")
last = [x for x in r.all("REQUEST", what=P.RequestWhat.POSTURE, asker=P.RequestAsker.LAPTOP) if x["t_us"] < began][-1]
check((last["posture"], last["accepted"]) == (P.Posture.REST, 1), f"asked for as the laptop's: {last}")
r.none("PLAY_BEGIN", t_us=lambda t: t > began)
after = Run(sys.argv[2])  # and he is left as he lies
after.none("PLAY_BEGIN")
check(not after.mind_sent(P.Pose), "nothing moved him after the restart")
EOF
}

section_walk_demo() {  # trots the virtual body for 3 s and stops
    start_body
    status=0
    "$HERE/build/walk-demo" --lockstep body.sock --seconds 3 2> walk.log || status=$?
    stop_body
    [ "$status" -eq 0 ] || { cat walk.log; fail "walk-demo exit status $status (it judges the walk and its stop itself)"; }
}

# ---- body flashing: kilo flash --host / --sd against kilo-mind-host --reset-fifo ----------------------------
# The body is tests/fake_optiboot.py: the virtual body until RESET, then optiboot's STK500v1, then the
# virtual body again reporting --new-build.

optiboot_body() { BODY=("$PYTHON" "$HERE/tests/fake_optiboot.py" --reset-fifo reset.fifo "$@"); }

section_flash() {  # through the mind to a fake optiboot; then a CRC that does not match is refused, twice
    optiboot_body --new-build "$FLASH_BUILD" --image-out programmed.bin
    serve_mind --reset-fifo reset.fifo
    kilo --host "$H" status --json > status_before.json
    set +e
    kilo flash --host "$H" --image "$IMAGE/body.bin" > "flash_ok.txt" 2>&1
    status=$?
    set -e
    cat "flash_ok.txt"
    [ "$status" -eq 0 ] || { echo "FAILED: kilo flash --host exit $status"; cat mind.log body.log; exit 1; }
    "$PYTHON" - "$IMAGE/body.bin" "programmed.bin" <<'EOF'
import sys
img, prog = open(sys.argv[1], "rb").read(), open(sys.argv[2], "rb").read()
assert prog[:len(img)] == img and set(prog[len(img):]) <= {0xFF} and len(prog) % 128 == 0, "flash != body.bin"
print(f"   the fake's flash holds body.bin ({len(img)} bytes, padded to {len(prog)})")
EOF
    kilo --host "$H" status --json > status_after.json
    set +e
    kilo flash --host "$H" --image "$IMAGE/bad/body.bin" > "flash_bad.txt" 2>&1
    status=$?
    set -e
    cat "flash_bad.txt"
    [ "$status" -eq 1 ] || { echo "FAILED: a bad CRC: exit $status, want 1"; exit 1; }
    recorded "$IMAGE/bad/body.bin" "$VBODY_BUILD" "$FLASH_BUILD" <<'EOF'
from kilo.tools import body_image as BI
image = Path(sys.argv[1])
try:
    BI.check_image(image.read_bytes(), BI.Manifest.from_json(image.with_name(BI.MANIFEST_FILE).read_text()))
    fail("the bad image's CRC matches")
except BI.ImageError as e:  # what the command refused it for
    check(str(e) in Path("flash_bad.txt").read_text(), f"{e}: {Path('flash_bad.txt').read_text()}")
holds("status_before.json", hello__fw_build=sys.argv[2])
holds("status_after.json", hello__fw_build=sys.argv[3], hello__reset_cause=P.ResetCause.FLASHED,
      state=lambda s: {"LINK_CONNECTED", "BODY_ALIVE"} <= set(s))
EOF
    "$PYTHON" - "$H" "$IMAGE/body.bin" "$FLASH_BUILD" <<'EOF'
import sys, zlib
from kilo.hostlink import HostLink, HostRefused
from kilo.protocol import kilo_protocol as P
data = open(sys.argv[2], "rb").read()
seen = []
with HostLink.connect(sys.argv[1]) as hl:
    try:
        hl.flash(data, int(sys.argv[3], 16), zlib.crc32(data) ^ 1, on_status=seen.append)
        raise SystemExit("the mind flashed an image with a wrong CRC")
    except HostRefused as e:
        print(f"   refused: {e}")
        assert e.code == P.HostResultCode.IMAGE_BAD, e
    assert seen and seen[-1].phase == P.FlashPhase.FAILED and seen[-1].error == P.FlashError.CRC_MISMATCH, seen
    print(f"   FLASH_STATUS FAILED {P.FlashError(seen[-1].error).name}, {seen[-1].received} bytes received")
    st = hl.status()
    assert not st.state & P.HostState.FLASHING and st.state & P.HostState.BODY_ALIVE, st.state
    hl.release_control()
EOF
    stop_mind
    recorded mind.blocks "$FLASH_BUILD" <<'EOF'
r = Run(sys.argv[1])
by, out, err, build = P.FlashBy.LAPTOP, P.FlashOutcome, P.FlashError, int(sys.argv[2], 16)
got = [(f["by"], f["outcome"], f["error"], f["image_build"], f["body_build"]) for f in r.all("FLASH")]
check(got[0] == (by, out.FLASHED, err.NONE, build, build), f"the flash: {got}")
check(len(got) == 1, f"the image with a wrong CRC was never put on the board: {got}")
check([x["why"] for x in r.all("SILENCE")] == [P.SilenceWhy.FLASH], f"the board heard nothing while it was flashed, and never else: {r.all('SILENCE')}")
r.link_is_clean()
EOF
}

section_flash_no_bootloader() {  # SYNC_TIMEOUT, and the link works again
    optiboot_body --no-bootloader
    serve_mind --reset-fifo reset.fifo
    set +e
    kilo flash --host "$H" --image "$IMAGE/body.bin" > "flash_nosync.txt" 2>&1
    status=$?
    set -e
    cat "flash_nosync.txt"
    [ "$status" -eq 1 ] || { echo "FAILED: no bootloader: exit $status, want 1"; cat mind.log; exit 1; }
    play "wait 1"
    kilo --host "$H" status --json > status_nosync.json
    kilo --host "$H" posture stand --for 0.5 > posture_nosync.txt
    stop_mind
    recorded mind.blocks "$VBODY_BUILD" <<'EOF'
r = Run(sys.argv[1])
holds("status_nosync.json", hello__fw_build=sys.argv[2], hello__reset_cause=P.ResetCause.WARM_UNEXPECTED,
      state=lambda s: {"LINK_CONNECTED", "BODY_ALIVE"} <= set(s))
got = [(f["by"], f["outcome"], f["error"]) for f in r.all("FLASH")]
check(got == [(P.FlashBy.LAPTOP, P.FlashOutcome.FAILED, P.FlashError.SYNC_TIMEOUT)], f"the flash: {got}")
r.some("REQUEST", asker=P.RequestAsker.LAPTOP, posture=P.Posture.STAND, accepted=1)  # he can be driven again
r.link_is_clean()
EOF
    [ "$(grep -c '^RESET low$' body.log)" -eq 2 ] || fail "not two attempts"
}

section_flash_no_firmware() {  # a board with nothing but its bootloader is never heard, and is flashed as any other
    optiboot_body --no-firmware --new-build "$FLASH_BUILD" --image-out programmed.bin
    serve_mind --reset-fifo reset.fifo
    kilo --host "$H" status --json > status_before.json
    kilo flash --host "$H" --image "$IMAGE/body.bin" > flash.txt 2>&1 || { cat flash.txt mind.log body.log; fail "kilo flash --host"; }
    cat flash.txt
    play "wait 1"
    kilo --host "$H" status --json > status_after.json
    stop_mind
    recorded mind.blocks "$IMAGE/body.bin" "$FLASH_BUILD" <<'EOF'
image, programmed = Path(sys.argv[2]).read_bytes(), Path("programmed.bin").read_bytes()
check(programmed[:len(image)] == image, "the board holds the image")
holds("status_before.json", state=lambda s: "BODY_ALIVE" not in s and "HAS_TELEMETRY" not in s)
holds("status_after.json", hello__fw_build=sys.argv[3], state=lambda s: "BODY_ALIVE" in s)
r = Run(sys.argv[1])
got = [(c["what"], c["code"], c["as_he_is"]) for c in r.all("CHANGE")]
check(got == [(P.ChangeWhat.FLASH, P.HostResultCode.OK, 0)], f"begun as any flash is, not as he is: {got}")
begun = r.some("CHANGE")[0]["t_us"]
r.none("REQUEST", asker=P.RequestAsker.LAPTOP, t_us=lambda t: t < begun)  # nobody is asked to lie down
EOF
}

# ---- the card (kilo card PATH; mind/flash/cardflash.h) ------------------------------------------------------
# kilo card writes a directory standing for the SD card; kilo-mind-host --card DIR does at its start what the
# Pi does at power-on: flash body.bin once if the body runs another build, and write body-result.txt.

card_boot() {  # card_boot <name> <card> <seconds> <fake_optiboot args>: a mind on the card, NAME/mind.log
    local name="$1" card secs="$3"
    card="$(realpath "$2")"; shift 3
    mkdir "$name"
    echo end > "$name/script.txt"
    (
        trap end_jobs EXIT
        cd "$name"
        optiboot_body "$@"
        # (--listen: the flasher is the laptop channel's, as on the Pi)
        one_run "$secs" --authorized-keys "$KEYS" --listen 127.0.0.1:0 --reset-fifo reset.fifo --card "$card"
        [ "$status" -eq 0 ] || { cat mind.log; fail "kilo-mind-host --card exit $status"; }
    )
}

flashed_at_boot() {  # flashed_at_boot <name> <the board's build after> <outcome> <error>: what the boot flash check recorded
    recorded "$1/recording.blocks" "$FLASH_BUILD" "${@:2}" <<'EOF'
got = Run(sys.argv[1]).all("FLASH")
image, body = (int(x, 16) for x in sys.argv[2:4])
want = dict(by=P.FlashBy.CARD, outcome=P.FlashOutcome[sys.argv[4]], error=P.FlashError[sys.argv[5]], image_build=image, body_build=body)
check(len(got) == 1 and want.items() <= got[0].items(), f"{sys.argv[1]}: {got}, want {want}")
EOF
}

card_says() {  # card_says <the board's build after> <outcome> <error>: the card's body-result.txt, about its body.json
    recorded "$@" <<'EOF'
from kilo import cli_card
from kilo.tools import body_image as BI
m = BI.Manifest.from_json(Path("card/body.json").read_text())
BI.check_image(Path("card/body.bin").read_bytes(), m)
got = cli_card.read_result(Path("card"))
check(got and (got["outcome"], got["error"]) == tuple(sys.argv[2:]) and got["body after"].split()[1] == sys.argv[1] and
      got["image"] == f"build {m.build:08x} size {m.size} crc32 {m.crc32:08x}", f"body-result.txt: {got}")
EOF
}

section_card_route() {
    mkdir card data notcard   # data: this test's recordings folder, empty
    card_firmware fw
    cp fw/* card/
    printf 'kernel=kernel7.img\n' > card/config.txt
    touch notcard/config.txt
    fake_kernels . 2000
    kilo card "card" --force-dir --out "data" --firmware "fw" --kernel "kernel7.img" \
        --image "$IMAGE/body.bin" > write.txt
    cmp "kernel7.img" "card/kernel7.img" && cmp "$IMAGE/body.bin" "card/body.bin" \
        && [ ! -e "card/kernel7.old" ] || { echo "FAILED: kilo card: the card's files"; ls -l "card"; exit 1; }
    set +e
    kilo card "card" --kernel "kernel7.img" --image "$IMAGE/body.bin" > "notmounted.txt" 2>&1
    s1=$?
    kilo card notcard --force-dir --kernel "kernel7.img" --image "$IMAGE/body.bin" > "notcard.txt" 2>&1
    s2=$?
    set -e
    [ "$s1" -eq 1 ] && [ "$s2" -eq 1 ] || { echo "FAILED: kilo card refusals: exit $s1, $s2"; exit 1; }
    recorded "$FLASH_BUILD" <<'EOF'
from kilo import cli_card
def refused(card, said, **how):
    try:
        cli_card.check_card(Path(card), force=False, **how)
    except cli_card.CardError as e:
        check(str(e) in Path(said).read_text(), f"{said}: {Path(said).read_text()!r}, not {e}")
    else:
        fail(f"{card} is taken for Kilo's card")
refused("card", "notmounted.txt")
refused("notcard", "notcard.txt", force_dir=True)
EOF
    card_boot boot1 card 10 --new-build "$FLASH_BUILD"
    flashed_at_boot boot1 "$FLASH_BUILD" FLASHED NONE
    recorded boot1/recording.blocks <<'EOF'
r = Run(sys.argv[1])
ready, over = r.some("SIGNAL", name="ready"), r.some("FLASH")[0]
check(len(ready) == 1 and ready[0]["t_us"] >= over["t_us"], f"ready (the eyes green) once, after the flash: {ready}, {over}")
EOF
    card_says "$FLASH_BUILD" flashed NONE
    [ ! -e "card/body-good.img" ] && [ ! -e "card/body-prev.img" ] \
        || { echo "FAILED: boot 1: the mind kept an earlier body image on the card"; ls -l "card"; exit 1; }
    kilo card card --force-dir --status > status1.txt
    cp "card/body-result.txt" "result1.txt"
    card_boot boot2 card 4 --build "$FLASH_BUILD"
    flashed_at_boot boot2 "$FLASH_BUILD" SAME NONE
    cmp "result1.txt" "card/body-result.txt" || { echo "FAILED: boot 2 rewrote body-result.txt"; exit 1; }
    card_boot boot3 card 10 --no-bootloader
    flashed_at_boot boot3 "$VBODY_BUILD" FAILED SYNC_TIMEOUT
    card_says "$VBODY_BUILD" failed SYNC_TIMEOUT
    cp "card/body-result.txt" "result3.txt"
    card_boot boot4 card 4 --no-bootloader
    flashed_at_boot boot4 "$VBODY_BUILD" REFUSED NOT_RETRIED
    ! grep -q "^RESET low$" boot4/body.log || fail "boot4 flashed"
    cmp "result3.txt" "card/body-result.txt" || { echo "FAILED: boot 4 rewrote body-result.txt"; exit 1; }
    kilo card "card" --force-dir --out "data" --firmware "fw" --no-kernel --image "$IMAGE/body.bin" > write2.txt
    [ ! -e card/body-result.txt ] || fail "kilo card again: the old result is still there"
    # A card write (a fresh card the same) gives a bad image one try: one failed flash, then never again.
    card_boot boot5 card 10 --no-bootloader
    flashed_at_boot boot5 "$VBODY_BUILD" FAILED SYNC_TIMEOUT
    card_boot boot6 card 4 --no-bootloader
    flashed_at_boot boot6 "$VBODY_BUILD" REFUSED NOT_RETRIED
    ! grep -q "^RESET low$" boot6/body.log || fail "boot6 flashed"
    echo "   card route: flashed at start, the same build left alone, a failure recorded and not retried; a card write: one try"
}

# The rule: the card is disposable. A card written from the repository alone (kilo card on an empty card, the
# recordings folder knowing boots 1..32) and an old card that ran those boots (written by the same kilo card)
# boot alike: the same files from the repository, the same boot flash check, and the boot count going on at 33
# on both.
section_card_fresh() {
    mkdir -p data old/kilorec fresh card
    card_firmware fw
    fake_kernels . 2000
    for b in $(seq 1 32); do
        printf '1000 I boot %s\n' "$b" > "data/kilo-card-b$b.log"                   # data/: boots 1..32 fetched
        printf '1000 I boot %s\n' "$b" > "old/kilorec/b$(printf %05d "$b").log"     # the old card ran them
    done
    cp card/kernel7.img fw/bootcode.bin old/   # the old card: what it booted before
    printf 'an older config\n' > old/config.txt
    local c
    for c in old fresh; do
        kilo card "$c" --force-dir --out "data" --firmware "fw" --kernel "kernel7.img" \
            --image "$IMAGE/body.bin" > "$c.write.txt"
    done
    [ -e fresh/kilorec/b00032.known ] || fail "the fresh card: the count from data/"
    for c in old fresh; do
        card_boot "boot_$c" "$c" 4 --build "$FLASH_BUILD"
        flashed_at_boot "boot_$c" "$FLASH_BUILD" SAME NONE
        recorded "boot_$c/recording.blocks" <<< 'check(Run(sys.argv[1]).s.blocks[-1].boot == 33, "not boot 33")'
    done
    "$PYTHON" - old fresh <<'PYEOF'
import sys
from pathlib import Path
old, fresh = Path(sys.argv[1]), Path(sys.argv[2])
def top(d):  # the card's own files, less what the boot wrote
    return {p.name: p.read_bytes() for p in d.iterdir() if p.is_file() and p.name != "body-result.txt"}
def result(d):
    return [ln for ln in (d / "body-result.txt").read_text().splitlines() if ln.startswith(("outcome", "image"))]
def since_33(d):
    return sorted(p.name for p in (d / "kilorec").iterdir() if p.name >= "b00033")
assert top(old) == top(fresh), f"the cards differ: {sorted(set(top(old)) ^ set(top(fresh)))}"
assert result(old) == result(fresh), (result(old), result(fresh))
assert (old / "kilorec/b00032.known").exists() and (fresh / "kilorec/b00032.known").exists()
assert since_33(old) == since_33(fresh) and since_33(fresh), (since_33(old), since_33(fresh))
print(f"   the same files from the repository ({', '.join(sorted(top(old)))}), the same body-result.txt "
      f"({result(old)[0]}); kilorec/: b00032.known, then {', '.join(since_33(fresh))}")
PYEOF
}

# ---- the network route: kilo update --host, mind and body, as kilo card writes them -----------------------
# The body first: flashed through the mind (the fake optiboot) and kept on the card as body.bin and body.json;
# then the kernel onto the card, the mind exits 3 (the Pi's reboot) and is started again on the same card and
# port, where its boot flash check finds the body on the card's image (SAME). The CLI checks both after.
section_update_all() {
    mkdir card
    printf 'kernel=kernel7.img\n' > card/config.txt
    fake_kernels . 300000
    optiboot_body --new-build "$FLASH_BUILD"
    serve_mind --reset-fifo reset.fifo --card card
    kilo maintenance on --host "$H" > /dev/null
    kilo update --host "$H" --kernel "kernel7.img" --image "$IMAGE/body.bin" --wait 40 > "cli.txt" 2>&1 &
    CLI_PID=$!
    set +e
    wait "$MIND_PID"
    status=$?
    set -e
    [ "$status" -eq 3 ] || { echo "FAILED: kilo-mind-host exit status $status, not 3"; cat "cli.txt" mind.log; exit 1; }
    run_mind mind2 --listen "$H" --reset-fifo reset.fifo --card "card"
    set +e
    wait "$CLI_PID"
    s2=$?
    set -e
    cat "cli.txt"
    [ "$s2" -eq 0 ] || { echo "FAILED: kilo update --host (mind and body) exit $s2"; cat mind.log "mind2.log"; exit 1; }
    cmp "kernel7.img" "card/kernel7.img" && cmp "$IMAGE/body.bin" "card/body.bin" \
        || { echo "FAILED: the card after kilo update: its files"; ls -l "card"; exit 1; }
    "$PYTHON" - "$IMAGE/body.json" "card/body.json" <<'EOF'
import sys
from kilo.tools import body_image as BI
a, b = (BI.Manifest.from_json(open(f).read()) for f in sys.argv[1:3])
assert (a.build, a.size, a.crc32) == (b.build, b.size, b.crc32), (a, b)  # the mind writes its own layout
print(f"   the card's body.json: build {b.build:08x}, the image sent")
EOF
    kilo maintenance --host "$H" --json > "cli_maintenance.json"
    recorded <<< 'holds("cli_maintenance.json", on=1)'  # as it was before the restart ended it
    # Again, the body only: it runs the image and the card has it: nothing flashed.
    kilo status --host "$H" --json > status.json
    kilo update --host "$H" --no-kernel --image "$IMAGE/body.bin" > "cli2.txt" 2>&1 \
        || { echo "FAILED: kilo update --no-kernel"; cat "cli2.txt"; exit 1; }
    stop_mind
    recorded mind.blocks mind2.blocks "$FLASH_BUILD" "$PROTO" <<'EOF'
before, after, build = Run(sys.argv[1]), Run(sys.argv[2]), int(sys.argv[3], 16)
def flashes(r):
    return [(f["by"], f["outcome"], f["image_build"], f["body_build"]) for f in r.all("FLASH")]
first = flashes(before)
check(first[-1] == (P.FlashBy.LAPTOP, P.FlashOutcome.FLASHED, build, build), f"the body first: {first}")
check([(x["by"], x["rest"]) for x in before.all("RESTART")] == [(P.RestartBy.UPDATE, 1)], "then the kernel, and the restart")
check(flashes(after) == [(P.FlashBy.CARD, P.FlashOutcome.SAME, build, build)],
      f"he came back on the card's image, and the second update flashed nothing: {flashes(after)}")
holds("status.json", hello__fw_build=sys.argv[3], hello__proto_major=int(sys.argv[4]), proto_ok=1,
      card__body_json__build=sys.argv[3], card__body_result__outcome="same")
EOF
    echo "   network route: the body flashed and kept on the card, the kernel installed, both checked after the restart"
}

# ---- the remote, the behaviour, perception, the intents: runs with no laptop in them ---------------------------

# stand, trot, faster, slower, turn, stand, the exploring mode, rest, calibration posture, behaviour
section_remote_keys() {
    script <<'END'
wait 1
ir 0x02      # B6: stand (from LIMP)
wait 1
ir 0x68      # A4: trot forward at 1x (the stand B6 asked first, then the walk)
wait 5
ir 0x62      # B7: faster (1.25x)
wait 0.5
ir 0xA8      # B5: slower (1x)
wait 0.5
ir 0x22      # A6: steer left (walking: the path bends, no stop)
wait 1
ir 0x52      # C1: nothing (an experiment key, free)
ir 0x02      # B6: stand (the quick stop, then the posture)
wait 4
ir 0x68      # A4: trot forward again, at 1x
wait 2
ir 0xE2      # C7: the exploring mode (the walk's quick stop first)
wait 1.5
ir 0xA2      # A7: ends it, rest
wait 1.5
ir 0x90      # C5: the calibration posture
wait 1.5
ir 0xE0      # A5: the behaviour runner
wait 1.5
ir 0x02      # B6: stops the runner, stands
end
END
    twice 24 --remote --seed 3
    recorded run/recording.blocks <<'EOF'
r = Run(sys.argv[1])
r.made_again(P.MoveMaker.WAY)
O, W, S = P.KeyOutcome, P.RequestWhat, P.EstimateState
keys = r.keys()
print("  ", keys)
check(keys == [("B6", "DONE", "NONE"), ("A4", "DONE", "NONE"), ("B7", "DONE", "NONE"), ("B5", "DONE", "NONE"),
               ("A6", "DONE", "NONE"), ("C1", "NO_ACTION", "NONE"), ("B6", "DONE", "NONE"), ("A4", "DONE", "NONE"),
               ("C7", "DONE", "NONE"), ("A7", "DONE", "NONE"), ("C5", "DONE", "NONE"),
               ("A5", "DONE", "NONE"), ("B6", "DONE", "NONE")], "what became of each key")
# A4 the trot, B7 faster, B5 as before, A6 to the left, then A4 again
goals = r.all("WALK_GOAL")
check(all(g["gait"] == "trot" and g["direction"] == P.WalkDirection.FORWARD for g in goals), f"the walks: {goals}")
v, steer = [g["speed_asked"] for g in goals], [g["steer"] for g in goals]
check(len(goals) == 5 and v[1] > v[0] > 0 and v[2:] == [v[0]] * 3, f"the speeds asked: {v}")
check(steer[3] > 0 and steer[:3] + steer[4:] == [0] * 4, f"the steering asked: {steer}")
check([(e["ok"], e["streamed"]) for e in r.all("WALK_END")] == [(1, 1)] * 2 and
      [s["quick"] for s in r.all("WALK_STOP")] == [1, 1], "B6 and C7 each ended a walk by the quick stop")
check(len(r.all("SIGNAL", name="refused")) == 0, "no key was refused: no refused signal")
# in turn: B6 stood him up; C7 put him into the exploring mode, A7 took him out and rested him; C5's posture; A5's runner chose, until B6 stopped it
r.in_order(("INTENT", dict(event=P.IntentEvent.REACHED, goal=S.STANDING)),
           ("ACT", dict(event=P.ActEvent.MODE_ON)),
           ("ACT", dict(event=P.ActEvent.MODE_OFF)),
           ("REQUEST", dict(asker=P.RequestAsker.KEY, what=W.POSTURE, accepted=1, posture=P.Posture.REST)),
           ("PLAY_END", dict(trick="be_resting", reason=P.PlayEnd.DONE)),
           ("REQUEST", dict(asker=P.RequestAsker.KEY, what=W.POSTURE, accepted=1, posture=P.Posture.CALIB)),
           ("ACTIVITY", dict(flags=lambda f: f & P.ActivityFlags.BEHAVIOUR)),
           ("CHOICE", dict(chosen="idle")),
           ("ACTIVITY", dict(flags=lambda f: not f & P.ActivityFlags.BEHAVIOUR)),
           ("INTENT", dict(event=P.IntentEvent.REACHED, goal=S.STANDING)))
r.link_is_clean()
EOF
}

section_trot_long_swing() {  # +4, +5, down again, the quick stop
    script <<'END'
wait 1
ir 0x02      # B6: stand (from LIMP)
wait 1
ir 0x68      # A4: the trot at 1x (144 mm/s; the stand B6 asked first, then the walk)
wait 4.5
ir 0x62      # B7: +4 (180 mm/s, a 10-tick swing)
wait 1.5
ir 0x62      # B7: +5 (201.6 mm/s, 11 ticks)
wait 2
ir 0xA8      # B5: +4
wait 0.3
ir 0xA8      # B5: 1x
wait 1.5
ir 0x02      # B6: the quick stop, then stand
end
END
    twice 14 --remote --seed 3
    recorded run/recording.blocks <<'EOF'
r = Run(sys.argv[1])
check([k[1] for k in r.keys()] == ["DONE"] * 7, f"every key acted: {r.keys()}")
v = [g["speed_asked"] for g in r.all("WALK_GOAL", gait="trot", steer=0)]  # A4 the trot, B7 twice, B5 twice
check(len(v) == 5 and 0 < v[0] < v[1] < v[2] and v[3:] == [v[1], v[0]], f"the speeds asked: {v}")
swings = [x["swing_ticks"] for x in r.all("WALK_TIMING")]
check(max(swings) > swings[0], f"the fast trots have the longer swing: {swings}")
# The walk's own count: the board's (STATS pose_underruns) also has the planned end of the get-up before it, which
# it reports as an underrun when the last key falls between two telemetry frames.
ends = r.all("WALK_END")
check(len(ends) == 1 and ends[0]["ok"] and ends[0]["sent"] > 0 and not ends[0]["skipped"] and not ends[0]["underruns"],
      f"the quick stop, no tick skipped, no underrun: {ends}")
r.link_is_clean()
EOF
}

section_behaviour_idle() {
    script <<'END'
wait 0.5
ir 0xE0      # A5
end
END
    twice 9 --remote --seed 3
    recorded run/recording.blocks <<'EOF'
r = Run(sys.argv[1])
check([c["chosen"] for c in r.all("CHOICE")] == ["idle"], f"idle, and nothing else: {r.all('CHOICE')}")
r.some("REQUEST", asker=P.RequestAsker.BEHAVIOUR, what=P.RequestWhat.POSTURE, accepted=1, posture=P.Posture.SIT)
check(P.Posture.SIT in [m.posture for m in r.mind_sent(P.SetPosture)], "idle sat down through the link")
r.none("REQUEST", accepted=0)
r.none("POSTURE", down=1)
r.none("PACK_STATE", tired=1)
r.link_is_clean()
EOF
}

section_behaviour_reacts() {  # perception and the behaviour runner on the virtual body's IMU: a tilt, a fall
    script <<'END'
wait 0.5
ir 0xE0      # A5: he sits down first
wait 5.5
att 40 0     # nose down 40 deg: tilted (> 25 for 0.5 s)
wait 1.5
att 0 0      # level again
wait 2
att 85 0     # past the body's 75 deg: its fall reflex (EVENT FELL)
wait 1.5
att 0 0
end
END
    twice 13 --remote --seed 3
    recorded run/recording.blocks <<'EOF'
r = Run(sys.argv[1])
fell = [e for e in r.body_sent(P.Event) if e.code == P.EventCode.FELL]
check([e.arg for e in fell] == [2], f"the body's fall reflex, nose down: {fell}")
r.in_order(("PERCEPT", dict(percept=P.Percept.TILTED, direction=P.TiltDirection.NOSE_DOWN)),
           ("PERCEPT", dict(percept=P.Percept.LEVEL)),
           ("POSTURE", dict(reflex=1, down=1)), ("CHOICE", dict(chosen="fallen")))
EOF
}

section_intents() {  # B6 from LIMP, A7, B6: the engine's moves
    script <<'END'
wait 2
ir 0x02      # B6 from LIMP: REST first (a move is refused in LIMP), then the engine's move
wait 6
ir 0xA2      # A7: be RESTING
wait 4.5
ir 0x02      # B6: be STANDING
end
END
    twice 20 --remote --seed 3
    recorded run/recording.blocks <<'EOF'
r = Run(sys.argv[1])
r.made_again(P.MoveMaker.WAY)
S, E = P.EstimateState, P.IntentEvent
asked = [(i["goal"], i["state"]) for i in r.all("INTENT", event=E.ASKED)]
check(asked == [(S.STANDING, S.RESTING), (S.RESTING, S.STANDING), (S.STANDING, S.RESTING)],
      f"B6 (limp, he reads RESTING), A7, B6, each an intent: {asked}")
reached = r.all("INTENT", event=E.REACHED)
check([(i["goal"], i["steps"], i["failed"]) for i in reached] == [(g, 1, 0) for g, _ in asked], f"each in one step: {reached}")
r.none("INTENT", event=E.GAVE_UP)
steps = [(s["state"], s["to"], s["move"]) for s in r.all("INTENT_STEP", ended=0)]
check(steps == [(S.RESTING, S.STANDING, "be_standing"), (S.STANDING, S.RESTING, "be_resting"),
                (S.RESTING, S.STANDING, "be_standing")], f"by the engine's moves: {steps}")
check(all(s["state"] == s["to"] for s in r.all("INTENT_STEP", ended=1)), "each step ended where it was meant to")
r.in_order(("REQUEST", dict(asker=P.RequestAsker.INTENT, what=P.RequestWhat.POSTURE, posture=P.Posture.REST, accepted=1)),
           ("PLAY_BEGIN", dict(trick="be_standing")))  # a move is refused in LIMP: REST first
# From the level rest and to it the legs go all at once (the model's plan): one pose, the whole way.
for play in ("be_standing", "be_resting"):
    p = [p for p in events.plays(r.s) if p.trick == play][0]
    check(p.reason == "DONE", f"the body played {play}: {p.reason}")
    keys = [f.msg.leg for f in r.s.between(p.begin_us, p.end_us).frames if f.direction == "tx" and isinstance(f.msg, P.Pose)]
    check(keys and all(list(k) == list(keys[0]) for k in keys), f"{play}: {keys}")
# (the virtual body reads level; the model expects the 2.3 deg of Kilo's sensor: not quite sure of him)
stood = [p for p in events.postures(r.s) if p.state == "STANDING" and p.asked == "stand"]
check(stood and stood[0].confidence >= P.LOOP_RIGHTING_CONFIDENCE_PCT and abs(stood[0].pitch_deg) < 1, f"seen to stand: {stood[:1]}")
print("   intents: stood from LIMP and from REST by the model's moves, rested, stood")
EOF
}

# B1 standing: refused; a fall onto his right side: lying still, he gets up by himself over his right side,
# caught, standing; again onto his left and staying there: three tries stopped by the watch, limp, and no more
section_righting() {
    script <<'END'
wait 2
ir 0x02      # B6: be STANDING (from LIMP: REST first, then the engine's move up)
wait 6
ir 0x4A      # B1 standing: refused
wait 3       # (past the first 10 s, when the state estimate is not trusted with it)
att 0 -100   # he falls onto his right side: FELL; still: LYING (REST, then LIMP)
until 15 begins  # by himself after lying still: REST first, the fall reflex holds him, then the get-up
wait 0.2
att 173 -179 # (the virtual body cannot roll: the script puts him where the model has the wind-up
wait 0.8     # roll him, on his back, then past his side as the throw ends: 0.82 s of wind-up,
att 0 -40    # 0.32 s of throw)
wait 1.0
att 0 0
wait 6.0
att 0 100    # onto his left side, and he stays there: by himself, three tries (each wind-up
end          # leaves him on his side, where the model has him on his back: the watch stops it
             # before the throw), then limp, and he does not start again by himself
END
    twice 52 --remote --seed 3
    recorded run/recording.blocks <<'EOF'
r = Run(sys.argv[1])
r.made_again(P.MoveMaker.WAY, P.MoveMaker.GET_UP)
S, E, A, W = P.EstimateState, P.IntentEvent, P.RequestAsker, P.RequestWhat
check(r.keys() == [("B6", "DONE", "NONE"), ("B1", "REFUSED", "NOT_DOWN")], f"B1 refused standing: {r.keys()}")
of = {n: [e.arg for e in r.body_sent(P.Event) if e.code == P.EventCode[n]] for n in ("FELL", "LYING")}
check(of["FELL"][0] == -1 and of["LYING"][0] == -1, f"the fall tripped, and the body laid him down (no get-up of its own): {of}")
# By himself, once on each side, after lying still; and not again.
asked = r.all("REQUEST", asker=A.MIND, what=W.POSTURE)
check([(q["posture"], q["accepted"]) for q in asked] == [(P.Posture.STAND, 1)] * 2, f"by himself, twice: {asked}")
for q, side in zip(asked, (S.ON_RIGHT_SIDE, S.ON_LEFT_SIDE)):
    down = [p["t_us"] for p in r.all("POSTURE", state=side) if p["t_us"] <= q["t_us"]]
    check(down and q["t_us"] - down[0] >= P.LOOP_RIGHTING_LIE_MS * 1000, f"lying still on his {side.name} first")
    r.some("INTENT", event=E.ASKED, goal=S.STANDING, state=side, t_us=q["t_us"])
right, *left = tries = r.all("GET_UP", judged=0)
wind = [round(100 * w) for w in P.LOOP_RIGHTING_WINDUP]
check((right["try_n"], right["left"], right["windup"]) == (1, 0, wind[0]), f"over his right side: {right}")
check((right["still"], right["catch"]) == ("met", "met"), "it waited for him to lie still, then until he was past his side")
check([(x["try_n"], x["left"], x["windup"]) for x in left] == [(1, 1, wind[0]), (2, 0, wind[1]), (3, 1, wind[2])],
      f"then over the left, the other, and the side that came closer with rc's own wind-up: {left}")
check([x["up"] for x in r.all("GET_UP", judged=1)] == [1, 0, 0, 0], "only the first got him up")
pops = r.all("PLAY_END", trick="pop")
check([p["reason"] for p in pops] == [P.PlayEnd.DONE] + [P.PlayEnd.STOPPED] * 3, f"the plays: {pops}")
for p in pops[1:]:  # a wind-up that leaves him off the model's lying rest stops the try before the throw
    r.some("PLAY_STOP", run=p["run"], cause=P.StopCause.WATCH, off_balance=1)
    r.some("VERDICT", run=p["run"], reached=lambda frame: frame <= 1)
ends = [i["event"] for i in r.all("INTENT", event=lambda e: e != E.ASKED)]
check(ends == [E.REACHED, E.REACHED, E.GAVE_UP], f"stood (B6), stood, gave up: {ends}")
over = r.some("REQUEST", asker=A.INTENT, what=W.POSTURE, check=P.RequestCheck.LIMP, accepted=1)[-1]["t_us"]
check(P.Posture.LIMP == r.mind_sent(P.SetPosture)[-1].posture, "limp after three")
r.some("SIGNAL", name="gave_up")
r.none("PLAY_BEGIN", t_us=lambda t: t > over)
print(f"   righting: refused standing; by himself got up from the right side over it, stood; from the left {len(left)} different "
      "tries, each stopped off the model, then limp, and no more")
EOF
}

# ---- recordings (kernel/mind/record/) and the laptop's analysis of them ------------------------------------------
# The virtual body's IMU is scripted: it reports a fixed tilt (att 4 -3) whatever the legs do,
# so measured - predicted must be that tilt less the prediction, tick by tick, and its mean the
# offset. A second walk (trot) runs while the first is downloaded: it must lose nothing.
section_walk_recordings() {
    WALKS=walks
    serve_mind --remote --balance --seed 3
    play "ir 0x02          # B6: stand (from rest: the planned stand, run 1)
wait 5
att 4 -3                   # the IMU reports nose down 4, left side up 3 (degrees) from now on
ir 0xB0                    # C4: walk (one leg at a time: the plan leans, its prediction moves)
wait 6
ir 0x02                    # B6: the quick stop, then stand
until 15 ends
wait 2.5                   # the recording's post-roll"
    W="$H"
    kilo --host "$W" runs --json > walks_list.json
    play "ir 0x68          # A4: trot, while the walk is downloaded
wait 0.5"
    kilo --host "$W" walks --fetch all --out "$WALKS" -q > walks_fetch.txt  # (kilo walks: the old name of kilo runs)
    play "wait 1.5
ir 0x02                    # B6: stop the trot
until 10 ends
wait 3"
    stop_mind
    KWALK="$(ls "$WALKS"/run-*-walk-2.krec)"
    kilo log walk "$KWALK" --csv "walk1.csv" > walk1_summary.txt
    kilo log walk "$KWALK" --json > "walk1.json"
    kilo log summary "$KWALK" > "walk1_frames.txt"
    [ -s walk1_summary.txt ] && [ -s walk1_frames.txt ] || fail "kilo log walk, kilo log summary: nothing said"
    recorded mind.blocks "$KWALK" <<'EOF'
runs = json.load(open("walks_list.json"))
check([(x["run"], x["kind"], x["boot"], x["saved"]) for x in runs] == [(1, "trick", None, False), (2, "walk", None, False)] and
      (runs[1]["gait"], runs[1]["dir"], runs[1]["end"]) == ("walk", "forward", "stopped"), f"the stand and one walk, in RAM: {runs}")
r, fetched = Run(sys.argv[1]), Run(sys.argv[2])
check(len(list(Path(sys.argv[2]).parent.glob("run-*-3.krec"))) == 0, "the trot, still being recorded, was not fetched")
walk, trot = r.some("WALK_END")
check(walk["ok"] and trot["ok"] and trot["sent"] > 0 and trot["skipped"] == trot["underruns"] == 0,
      f"the trot during the download: no tick skipped, no underrun: {trot}")
check(len(r.all("LEAN")) > 250 and len(r.all("SWAY")) >= walk["sent"] + trot["sent"], "the walks' sway and lean are recorded")
check(fetched.all("WALK_END") == [walk], "the fetched walk is the one that was recorded")
begun = fetched.some("WALK_BEGIN", run=walk["run"])[0]["t_us"]
stops = [f.t_us for f in fetched.s.between(begun, None).frames if isinstance(f.msg, P.Event) and f.msg.code == P.EventCode.STREAM_STOPPED]
check(len(stops) == 1, f"its stream ended once on the board: {stops}")
EOF
    "$PYTHON" - "walk1.json" "walk1.csv" <<'EOF'
import csv, json, sys
s = json.load(open(sys.argv[1]))
e, lag, res = s["error"], s["lag"], s["end"]
rows = list(csv.DictReader(open(sys.argv[2])))
def check(cond, what):
    if not cond:
        print(f"FAILED: kilo log walk: {what}\n{json.dumps(s, indent=1)[:3000]}"); sys.exit(1)
check(e["samples"] >= 250, f"{e['samples']} STREAM ticks with a prediction")
check(abs(e["meas_mean_pitch"] - 4.0) < 1e-6 and abs(e["meas_mean_roll"] + 3.0) < 1e-6, "measured = the scripted tilt")
check(abs(e["offset_pitch"] - (4.0 - e["pred_mean_pitch"])) <= 0.011 and
      abs(e["offset_roll"] - (-3.0 - e["pred_mean_roll"])) <= 0.011, "offset = measured - predicted, on average")
check(e["rms_pitch"] >= abs(e["offset_pitch"]) - 0.01 and e["rms_roll"] >= abs(e["offset_roll"]) - 0.01, "rms >= |offset|")
check({"LB", "LF", "RB", "RF"} <= set(s["by_phase"]) and not {"RF+LB", "LF+RB"} & set(s["by_phase"]),
      f"the walk's legs one at a time: {sorted(s['by_phase'])}")
check(s["ticks_sent"] == int(res["sent"]) and int(res["skipped"]) == 0 and int(res["underruns"]) == 0, "the stream's counters")
check(lag["model_ms"] == 50.0 and s["begin"]["servo_tau"] == 70.0, "the model's servo response recorded")
check("none" in s["by_phase"] and len({"LF", "RF", "RB", "LB"} & set(s["by_phase"])) >= 3,
      f"the error by phase (a leg alone before and after each couplet): {sorted(s['by_phase'])}")
check(s["margin"]["min_one_leg_up_mm"] is not None and
      abs(s["margin"]["min_one_leg_up_mm"] - s["margin"]["planner_min_mm"]) <= 0.11, "the margin: per tick = the planner's")
check(s["balance_active_fraction"] > 0.9 and s["correction"]["max_pitch"] is not None, "the body's balance and its correction")
check(20 <= s["lead_ms"]["min"] <= s["lead_ms"]["max"] <= 200, f"POSE ahead of their tick: {s['lead_ms']}")
check(s["walked"]["gait"] == "walk" and s["walked"]["stride"] > 0 and s["begin"]["battery_mv"] > 0, "the walk as it was planned")
gait = [r for r in rows if r["mode"] == "STREAM" and r["err_pitch"]]
check(len(gait) == e["samples"] and all(abs(float(r["meas_pitch"]) - float(r["pred_pitch"]) - float(r["err_pitch"])) < 1e-3
                                        for r in gait), "the CSV: err = meas - pred on every row")
print(f"   kilo log walk: {e['samples']} ticks, offset pitch {e['offset_pitch']:+.2f} roll {e['offset_roll']:+.2f} "
      f"(the tilt less the mean prediction {e['pred_mean_pitch']:+.2f} / {e['pred_mean_roll']:+.2f}), "
      f"rms {e['rms_pitch']:.2f} / {e['rms_roll']:.2f}, margin {s['margin']['min_one_leg_up_mm']} mm, "
      f"lead {s['lead_ms']['min']}-{s['lead_ms']['max']} ms, {len(rows)} CSV rows")
EOF
}

# A1 plays rear_up on the virtual body (its POSE stream, which the body
# plays but does not tip: its IMU is scripted), and once the settle plays the IMU says he rolled 30 deg onto
# his left side, past the model's room: the watch stops it (OFF BALANCE), the planned way down, STOPPED, the
# watch in the recording.
REAR_UP="wait 1
ir 0x02      # B6: stand (from rest: the planned stand, run 1)
wait 1
att 0 0      # the IMU level, scripted (not following the model: kilo.vbody.core)
ir 0x42      # A1: the rear-up (the engine's; once the stand is done: run 2)
until 15 ends
until 15 begins
wait 1.4     # the look and the crouch: the settle plays
att 0 30     # in the settle: rolled 30 deg, past the model's room
until 30 ends
att 0 0      # level again: he came down
wait 2.5     # the run's post-roll"
rear_up_stopped() {  # rear_up_stopped <recording>
    recorded "$1" <<'EOF'
r = Run(sys.argv[1])
run = r.some("PLAY_BEGIN", trick="rear_up", by=P.PlayBy.REMOTE)[0]["run"]
r.some("PLAY_STOP", run=run, cause=P.StopCause.WATCH, off_balance=1)
r.some("JUDGED", action=P.WatchAction.STOP, rule=P.WatchRule.ROOM, axis=0)  # the roll, past its room
r.some("VERDICT", run=run, off_balance=1, reached=lambda frame: frame in (2, 3))
r.some("PLAY_END", run=run, reason=P.PlayEnd.STOPPED)
EOF
}

# What the model said of each move before it played (FORESEEN), what the check made of it (CHECK) and where a stop would
# have taken him (STOP_WAYS): made again from the recording by the same stages, to the byte (kernel/host/core/moves.cpp).
moves_again() {  # moves_again <recording> <moves at least>
    recorded "$@" <<'EOF'
from kilo.logs import moves
r = Run(sys.argv[1])
made = [m for m in moves.of(r.s) if m["again"] >= 0]
r.made_again(P.MoveMaker.TRICK)
check(all(m["asked"] == 1 and m["made"] == "same" for m in made), f"of their recorded asks: {[(m['trick'], m['asked'], m['made']) for m in made]}")
check(len(made) >= int(sys.argv[2]), f"{len(made)} moves made again")
check(all(m["again"] == 1 for m in made), str([(m["trick"], m["differs"]) for m in made if m["again"] != 1]))
r.some("STOP_WAYS", ways=lambda n: n > 0)
EOF
}

section_rear_up() {
    script <<< "$REAR_UP
end"
    twice 20 --remote --seed 3
    rear_up_stopped run/recording.blocks
    moves_again run/recording.blocks 2
}

# The same with the laptop: the recorder's status, a time range fetched and decoded, the metrics, the log's whole
# history, the card saver (always on; kilo-mind-host's --card DIR stands for the SD card, and an old SAVE_ON
# marker on it changes nothing), and a second boot on the same card that lists the first boot's run and shows its
# log (kilo log --previous).
section_flight_recorder() {
    mkdir -p card/kilorec
    touch card/kilorec/SAVE_ON   # an old card's marker: ignored
    serve_mind --remote --card card
    F="$H"
    play "$REAR_UP"
    kilo --host "$F" runs --json > flight_runs.json
    kilo --host "$F" runs --fetch last --out runs > flight_fetch.txt
    KREC="$(ls runs/run-*-trick-2.krec)"
    kilo log trick "$KREC" --csv "trick1.csv" --json > "trick1.json"
    kilo --host "$F" record status > flight_status.txt
    kilo --host "$F" status --json > flight_status.json
    kilo --host "$F" record fetch --last 1m --out range > flight_range.txt
    KRANGE="$(ls range/rec-*.krec)"
    kilo record decode "$KRANGE" --csv "flight_range.csv" > /dev/null
    kilo record decode "$KRANGE" --log > "flight_range_log.txt"
    kilo --host "$F" metrics > flight_metrics.txt
    kilo log --host "$F" --no-follow --save "logs" > "flight_log.txt"
    kilo --host "$F" record save > flight_save.txt
    wait_until 15 compgen -G "card/kilorec/*.krc" > /dev/null
    recorded runs/run-*-trick-2.krec "$KRANGE" <<'EOF'
listed = [(x["run"], x["kind"], x["trick"], x["end"]) for x in json.load(open("flight_runs.json"))]
check(listed == [(1, "trick", "be_standing", "DONE"), (2, "trick", "rear_up", "STOPPED")], f"kilo runs: {listed}")
run, span = Run(sys.argv[1]), Run(sys.argv[2])
play = run.some("PLAY_BEGIN", trick="rear_up", by=P.PlayBy.REMOTE)
check(span.all("PLAY_BEGIN", trick="rear_up") == play, "the last minute holds the trick's run")
check(("A1", "DONE", "NONE") in span.keys(), f"... and its key: {span.keys()}")
holds("flight_status.json", recorder__boot=1, recorder__runs=2, recorder__unsaved_bytes=lambda n: n >= 0,
      recorder__card_state=lambda s: s in ("IDLE", "SAVING"))
counts = dict(x.split(": ", 1) for x in open("flight_metrics.txt").read().splitlines())  # group: key=value ...
check({"started=2", "DONE=1", "STOPPED=1"} <= set(counts["tricks"].split()), f"kilo metrics: {counts['tricks']}")
own = [x.text for x in span.s.logs]
check(own and all(x in open("flight_range_log.txt").read() for x in own), "kilo record decode --log: its lines")
brought("mind.log", "flight_log.txt")
brought("mind.log", str(next(Path("logs").glob("kilo-*.log"))))
EOF
    "$PYTHON" - "trick1.json" "trick1.csv" "flight_range.csv" <<'EOF'
import csv, json, sys
a = json.load(open(sys.argv[1]))
rows = list(csv.DictReader(open(sys.argv[2])))
rng = list(csv.DictReader(open(sys.argv[3])))
def check(cond, what):
    if not cond:
        print(f"FAILED: the trick run: {what}\n{json.dumps(a, indent=1)[:3000]}"); sys.exit(1)
check(a["trick"] == "rear_up" and a["played"] and a["end"]["reason"] == "STOPPED", "rear_up, played, STOPPED by its guard")
check(a["has_prediction"] and len(a["keyframes"]) >= 10 and "look" in [k["name"] for k in a["keyframes"]], "the engine's keyframes with its prediction ")
check(all(k["reached"] for k in a["keyframes"][:3]) and not any(k["reached"] for k in a["keyframes"][4:]),
      "the keyframes up to the settle (where the path watch stops it) seen in the telemetry, none after it")
check(sum(1 for r in rows if r["mode"] == "STREAM") > 25, "the trick's stream in the CSV")  # stopped in up, about 3 s in
check(any(r["trick"] == "rear_up" for r in rng) and any(r["key"] for r in rng), "the decoded range: the trick, the key")
print(f"   kilo log trick: {len(a['keyframes'])} keyframes, {a['telemetry']} telemetry ticks, end {a['end']['reason']}, "
      f"error mean {a['error']['mean_deg']:+.1f} deg (the virtual body does not tip); range: {len(rng)} rows")
EOF
    play "wait 8"  # its save
    stop_mind
    rear_up_stopped mind.blocks
    mv mind.log mind1.log
    # The next boot on the same card: the first boot's run and log are there.
    serve_mind --remote --card card
    F="$H"
    play "wait 3"  # the card is scanned about 2 s into the boot
    kilo --host "$F" runs --json > flight2_runs.json
    kilo log --host "$F" --previous > flight2_prev.txt
    # Everything saved, over the network (kilo fetch): boot 1 from the card with its log, boot 2 (this one) live.
    kilo --host "$F" fetch --out netfetch > flight2_fetch.txt
    "$PYTHON" -c "import json; b = {e['boot']: e['partial_to_s'] for e in json.load(open('netfetch/index.json'))['boots']}
assert b[1] is None and b[2] > 0, b" || fail "kilo fetch: boot 1 whole, boot 2 (he is in it) partial"
    cp -a netfetch netfetch.first
    kilo --host "$F" fetch --out netfetch > flight2_fetch2.txt
    cmp netfetch.first/rec-card-b1.krec netfetch/rec-card-b1.krec && [ ! netfetch/rec-card-b1.krec -nt netfetch.first/rec-card-b1.krec ] ||
        fail "kilo fetch again: boot 1 is not left as it was"
    kilo --host "$F" status --json > flight2_status.json
    play "wait 8"
    stop_mind
    # The card in a laptop's reader: kilo card --status lists what was saved, --fetch copies it for the analysis.
    kilo card "card" --force-dir --force --status --lines 1000 --json > card_status.json 2> /dev/null
    kilo card "card" --force-dir --force --fetch --out cardfetch > card_fetch.txt 2> /dev/null
    CREC="$(ls cardfetch/run-b1-*-trick-2.krec)"
    kilo log trick "$CREC" --json > card_trick.json
    recorded netfetch/rec-card-b1.krec <<'EOF'
from kilo import cli_card
r = Run(sys.argv[1])
plays = [(p["trick"], P.PlayEnd(p["reason"]).name) for p in r.all("PLAY_END", run=lambda n: n > 0)]  # (0: a small idle move)
runs = json.load(open("flight2_runs.json"))
earlier = [(x["boot"], x["run"], x["kind"], x["trick"], x["end"], x["saved"]) for x in runs if x["boot"]]
# the stand and the trick: he stays as he is when the laptop lets go
check(earlier == [(1, i + 1, "trick", *play, True) for i, play in enumerate(plays)] and len(plays) == 2 and
      plays[1] == ("rear_up", "STOPPED"), f"the next boot lists the first boot's runs: {earlier}, recorded: {plays}")
saved = Path("card/kilorec/b00001.log").read_text()
check(saved == Path("netfetch/kilo-card-b1.log").read_text() == Path("cardfetch/kilo-card-b1.log").read_text(), "boot 1's saved log")
brought("mind1.log", "netfetch/kilo-card-b1.log", ms=True)
previous, whole = open("flight2_prev.txt").read().splitlines()[1:], said.view(r.s, flight.of_log(saved))
check(previous == whole, f"kilo log --previous: {[x for x in zip(previous, whole) if x[0] != x[1]][:2]}, {len(previous)} of {len(whole)}")
check([x.strip() for x in previous if x.split()[1] != "R"] == [x.strip() for x in cli_card.text_tail(saved, 1 << 20)], "its lines are not boot 1's saved log")
shown(r, "flight2_prev.txt")
holds("flight2_status.json", card__boot=2, card__card_boots=1, card__body_json=None)
trick = holds("card_trick.json", trick="rear_up", played=True)
check(trick["end"]["reason"] == "STOPPED", f"kilo log trick on the card's run: {trick['end']}")
boots = cli_card.recordings(Path("card"))
check(list(boots) == [1, 2] and boots[1].blocks and boots[1].log, f"the card's boots: {boots}")
holds("card_status.json", boots=lambda bs: [(b["boot"], b["files"], bool(b["log"])) for b in bs] ==
      [(b.boot, len(b.blocks), bool(b.log)) for b in boots.values()], log_tail__boot=2,
      log_tail__lines=lambda x: x == cli_card.log_tail(boots[2].log, 1000) and len(x) > 0)
EOF
    # The same boot by card and by network: the same files, byte for byte (kilo.recordings).
    ls "cardfetch" | grep -E -- "-b1([-.])" | sort > "card_b1.txt"
    ls "netfetch" | grep -E -- "-b1([-.])" | sort > "net_b1.txt"
    cmp "card_b1.txt" "net_b1.txt" || { echo "FAILED: boot 1's files by card and by network differ"; diff "card_b1.txt" "net_b1.txt"; exit 1; }
    [ "$(wc -l < "card_b1.txt")" -ge 4 ] || { echo "FAILED: boot 1: too few files"; cat "card_b1.txt"; exit 1; }
    while read -r f; do cmp "cardfetch/$f" "netfetch/$f" || { echo "FAILED: $f differs by card and by network"; exit 1; }; done < "card_b1.txt"
    echo "   boot 1 by card and by network: $(wc -l < "card_b1.txt") files, the same bytes"
}

# Kilo measures himself: C5 twice, the board's own code standing on the dynamics (kilo.vbody.core --floor) with the
# centre of mass and the tilt sensor's offsets not the model's. The routine runs in kilo-mind-host, kilo measure
# fetch downloads the run and fits it: the fit must find them.
section_self_measurement() {
    BODY+=(--floor com_dx_mm=-7 com_dy_mm=-3 imu_pitch_deg=1.5 imu_roll_deg=-2)
    MEAS=measure
    serve_mind --remote --seed 3
    play "wait 0.5
ir 0x90      # C5: out of limp the planned stand first, then the calibration posture
until 15 posture calib
wait 1
ir 0x90      # C5 again: the mind stands him, then the self-measurement
until 15 begins
until 190 ends   # the measurement
wait 3       # the run's post-roll"
    kilo --host "$H" runs --json > measure_runs.json
    kilo --host "$H" measure fetch --out "$MEAS" > measure_fit.txt
    stop_mind
    recorded <<< 'check("measure" in [x["kind"] for x in json.load(open("measure_runs.json"))], "kilo runs does not list it")'
    PYTHONPATH="$REPO/mind" "$PYTHON" - "$(ls "$MEAS"/run-*-measure-*.krec)" "$(ls "$MEAS"/run-*-measure-*.model-fit.json)" <<'EOF'
import json, sys
from kilo.logs import flight
from kilo.measure import calib
from kilo.protocol import kilo_protocol as P
def check(cond, what):
    if not cond:
        sys.exit(f"FAILED: the self-measurement: {what}")
s = flight.load(sys.argv[1])
end = s.records("MEASURE_END")[-1]
check(end["reason"] == P.MeasureEnd.DONE and int(end["tips"]) == 8, f"it ran to its end, every sweep tipped: {end}")
segs, _ = calib.from_recordings(sys.argv[1:2])
check(len(segs) == 1 and segs[0].n > 4000 and len(segs[0].keys) > 4000, f"one segment: {[(x.name, x.n) for x in segs]}")
d = json.load(open(sys.argv[2]))
v, pm = d["values"], d["pm"]
print("   fit: " + ", ".join(f"{k} {x:.2f} +- {pm[k]:.2f}" for k, x in v.items()))
for k, truth, within in (("imu_pitch", 1.5, 0.2), ("imu_roll", -2.0, 0.2), ("com_x", -7.0, 1.0), ("com_y", -3.0, 1.0),
                         ("sag", d["start"]["sag"], 1.0), ("lag", d["start"]["lag"], 12), ("tau", d["start"]["tau"], 12)):
    check(abs(v[k] - truth) < within, f"{k} is {v[k]:.2f}, planted {truth:.2f}")
check(all(d["significant"][k] for k in ("imu_roll", "com_x", "com_y")), "what is off is said to be")
EOF
}

section_find_by_name() {  # kilo find --ask against the mind's mDNS responder (build/mdns-host, loopback)
    "$HERE/build/mdns-host" --name kilo --address 192.168.88.9 --build 2d7789e1 --duration 60 > mdns.out 2> mdns.log &
    local pid=$!
    wait_for mdns.out "^mdns-host port"
    kilo find --ask "127.0.0.1:$(awk '/^mdns-host port/ {print $3}' mdns.out)" --json > find.json
    kill $pid
    "$PYTHON" - "find.json" <<'EOF'
import json, sys
f = json.load(open(sys.argv[1]))["found"]
assert [(x["name"], x["address"], x["port"], x["build"]) for x in f] == [("kilo.local", "192.168.88.9", 5300, "2d7789e1")], f
print(f"   kilo find: {f[0]['name']} {f[0]['address']} port {f[0]['port']} build {f[0]['build']} ({f[0]['via']})")
EOF
}

# The board's core as the mind has it, with the Pi's whole numbers and with this machine's, over his recordings.
section_board_arith() {
    "$PYTHON" "$HERE/tests/board_arith.py" "$HERE/build/board-arith" "$HERE/build/board-arith-pi" "$REPO"/data/rec-card-b{32..45}.krec
}

# His motion sensor fails, against the board's own code (which then neither balances nor feels a fall, but plays the keys it
# gets): in a trick, in a walk, standing still, and from the start; and it is started again once the mind has him limp.
section_sensor_fails() {
    local how secs sleeps
    for how in trick walk stand start a7 idle; do
        secs=26 sleeps=()
        mkdir -p $how
        case $how in
            trick) printf 'wait 1\nir 0x02\nwait 7\nir 0x38\nwait 2.2\nimu none\nwait 8\nir 0x68\nwait 1\nir 0xA2\nwait 2\nend\n' ;;
            walk) printf 'wait 1\nir 0x02\nwait 7\nir 0x68\nwait 3\nimu none\nwait 9\nir 0x02\nwait 1\nend\n' ;;
            stand) printf 'wait 1\nir 0x02\nwait 9\nimu none\nwait 10\nir 0x02\nwait 1\nend\n' ;;
            start) printf 'imu none\nwait 12\nir 0x02\nwait 3\nir 0x68\nwait 3\nend\n' ;;
            # the sensor would work again, and is started once he is limp: by A7, or with nobody at him
            a7) secs=40 sleeps=(--light-sleep); printf 'wait 1\nir 0x02\nwait 9\nimu none\nwait 1\nimu fresh\nwait 8\nir 0x02\nwait 1\nir 0xA2\nwait 8\nir 0x02\nuntil 10 posture stand\nend\n' ;;
            idle) secs=150 sleeps=(--light-sleep); printf 'wait 1\nir 0x02\nwait 9\nimu none\nwait 1\nimu fresh\nwait 128\nir 0x02\nuntil 10 posture stand\nend\n' ;;
        esac > $how/script.txt
        (cd $how && one_run $secs --remote --seed 3 "${sleeps[@]}" && [ "$status" -eq 0 ]) || fail "the run: $how"
    done
    recorded <<'EOF'
H, Q, W, S = P.SettledHow, P.KeyReason, P.RequestWhat, P.StopCause
for how in ("a7", "idle"):
    r = Run(f"{how}/recording.blocks")
    settled = [s["how"] for s in r.all("SETTLED")]
    check(settled[-3:] == [H.FAULT, H.WAITS, H.AGREED], f"{how}: failed, started again, believed: {settled}")
    failed, back = r.some("SETTLED", how=H.FAULT)[0]["t_us"], r.all("SETTLED")[-2]["t_us"]
    limp = [f.t_us for f in r.s.frames if f.direction == "tx" and isinstance(f.msg, P.SetPosture) and f.msg.posture == P.Posture.LIMP and f.t_us > failed]
    check(limp and 0 < back - limp[0] < 1e6, f"{how}: started again once the mind had him limp: {limp}, {back}")
    keys = [k for k in r.keys() if k[0] == "B6"]
    check(keys == [("B6", "DONE", "NONE")] + [("B6", "REFUSED", "NO_SENSOR")] * (how == "a7") + [("B6", "DONE", "NONE")], f"{how}: {r.keys()}")
    print(f"   {how}: limp {(limp[0] - failed) / 1e6:.1f} s after the sensor failed, and it was started again")
for how in ("trick", "walk", "stand", "start"):
    r = Run(f"{how}/recording.blocks")
    failed = r.some("SETTLED", how=H.FAULT)
    check(len(failed) == 1, f"{how}: {failed}")
    at = failed[0]["t_us"]
    after = lambda t: t > at
    check([e.code for e in r.body_sent(P.Event)].count(P.EventCode.IMU_FAULT) == 1, f"{how}: the board says it once")
    r.none("EXPECTED", t_us=lambda t: t > at)
    refused = [k for k in r.keys() if k[2] == "NO_SENSOR"]
    if how == "start":
        r.none("PLAY_BEGIN")
        check(refused == [("B6", "REFUSED", "NO_SENSOR"), ("A4", "REFUSED", "NO_SENSOR")], f"{how}: {r.keys()}")
        check(not r.mind_sent(P.Pose), "nothing moved him")
        continue
    plays = [(p.trick, p.reason, p.stop_cause) for p in events.plays(r.s)]
    check(plays[-1] == ("be_resting", "DONE", None), f"{how}: he lay down by the model's way: {plays}")
    check(sum(p.begin_us > at for p in events.plays(r.s)) == 1, f"{how}: and by nothing else")
    check(len(refused) == 1, f"{how}: {r.keys()}")
    if how == "trick":
        check(plays[-2][1:] == ("STOPPED", "NO_SENSOR"), f"{how}: the trick stopped the ordinary way: {plays}")
        check(("A7", "DONE", "NONE") in r.keys(), "A7 does what it says")
    elif how == "stand":
        asked = r.all("REQUEST", asker=P.RequestAsker.MIND, what=W.POSTURE)
        check([(q["posture"], q["accepted"]) for q in asked] == [(P.Posture.REST, 1)], f"{how}: he asked it himself, once: {asked}")
    else:
        r.some("WALK_END", ok=1, streamed=1, t_us=after)
        r.some("REQUEST", what=W.RELEASE, reason=Q.NO_SENSOR)
    check(r.mind_sent(P.SetPosture)[-1].posture == P.Posture.REST, f"{how}: rested")
    (down,) = [h for h in card.of_stream(r.s)["health"] if h["what"] == "blind ways down out of their time"]
    took = down["worst"] / 1000
    check((down["count"], down["of"]) == (0, 1), f"{how}: lying after {took:.1f} s: {down}")
    print(f"   {how}: stopped, and lying {took:.1f} s after the sensor failed")
EOF
}

section_bench() { make -s -C "$HERE" bench; }

# ---- run them ----------------------------------------------------------------------------------------------------

# Longest first, so that none is left alone at the end.
SECTIONS=(self_measurement senses flight_recorder walk_recordings laptop_params laptop_calibration laptop_drive
          laptop_camera laptop_sound laptop_refused laptop_status laptop_reboot sight update_kernel update_all
          card_route card_fresh flash flash_no_bootloader flash_no_firmware realtime righting remote_keys trot_long_swing
          behaviour_idle behaviour_reacts intents rear_up walk_demo find_by_name generated board_arith sensor_fails)

run_section() {  # NAME.txt, NAME.secs, NAME.status (last: it is there once the section has ended)
    local name="$1" t0=$EPOCHREALTIME rc=0
    (
        set -euo pipefail
        trap end_jobs EXIT
        mkdir -p "$OUT/$name"
        cd "$OUT/$name"
        if declare -F "section_$name" > /dev/null; then "section_$name"; else unit_test "$name"; fi
    ) > "$OUT/$name.txt" 2>&1 &
    wait $! || rc=$?
    awk "BEGIN {printf \"%.1f\", $EPOCHREALTIME - $t0}" > "$OUT/$name.secs"
    echo $rc > "$OUT/$name.rc"
    mv "$OUT/$name.rc" "$OUT/$name.status"
}

report() {  # report <name>: its line, and all it said if it failed
    if [ "$(cat "$OUT/$1.status")" = 0 ]; then
        printf 'ok     %6s s  %s\n' "$(cat "$OUT/$1.secs")" "$1"
    else
        printf 'FAILED %6s s  %s\n' "$(cat "$OUT/$1.secs")" "$1"
        sed 's/^/    | /' "$OUT/$1.txt"
        FAILED+=("$1")
    fi
}

T0=$EPOCHREALTIME
rm -rf "$OUT"
mkdir -p "$OUT"
FAILED=()
trap end_jobs EXIT
trap 'exit 130' INT TERM

echo "== built"
prepare
awk "BEGIN {printf \"ok     %6.1f s  built\n\", $EPOCHREALTIME - $T0}"

read -ra UNIT <<< "$(make -s -C "$HERE" list-tests)"
[ ${#UNIT[@]} -gt 0 ] || { echo "== FAILED: no unit tests listed"; exit 1; }
ALL=(test_mind test_record test_power)  # the longest of the unit tests, then the sections, then the rest
ALL+=("${SECTIONS[@]}")
for t in "${UNIT[@]}"; do [[ " ${ALL[*]} " == *" $t "* ]] || ALL+=("$t"); done
ALL+=(bench)
WANTED=()
for name in "${ALL[@]}"; do
    [ $# -gt 0 ] || WANTED+=("$name")
    for want in "$@"; do
        # shellcheck disable=SC2053  (a pattern)
        if [[ $name == $want ]]; then WANTED+=("$name"); break; fi
    done
done
[ ${#WANTED[@]} -gt 0 ] || { echo "no section is named $*; there are: ${ALL[*]}"; exit 64; }

echo "== ${#WANTED[@]} sections, $JOBS at once"
reported() {  # report every section that has ended since the last call
    local n
    for n in "${WANTED[@]}"; do
        [ -e "$OUT/$n.status" ] && [ ! -e "$OUT/$n.reported" ] || continue
        touch "$OUT/$n.reported"
        report "$n"
    done
}
for name in "${WANTED[@]}"; do
    [ "$name" != bench ] || continue
    while [ "$(jobs -rp | wc -l)" -ge "$JOBS" ]; do wait -n || true; reported; done
    (trap end_jobs EXIT; run_section "$name") &
done
while [ -n "$(jobs -rp)" ]; do wait -n || true; reported; done
wait
reported
for name in "${WANTED[@]}"; do  # a section killed from outside (no memory left) leaves no status
    [ "$name" = bench ] || [ -e "$OUT/$name.status" ] || { echo "FAILED           $name: it did not end"; FAILED+=("$name"); }
done
if [[ " ${WANTED[*]} " == *" bench "* ]]; then
    run_section bench
    reported
    cat "$OUT/bench.txt"
fi

awk "BEGIN {printf \"== %d sections in %.0f s\n\", ${#WANTED[@]}, $EPOCHREALTIME - $T0}"
[ ${#FAILED[@]} -eq 0 ] || { echo "== FAILED: ${FAILED[*]}"; exit 1; }
if [ $# -eq 0 ]; then echo "== all kernel host tests passed"; else echo "== passed: ${WANTED[*]}"; fi
