#!/usr/bin/env bash
# Every check of the mind core on the Linux host, each a section with a folder of its own
# (build/integration/NAME), many at once:
#   built         the program, the core library for Python, the unit tests, the benches and the freestanding core (no
#                 libc or libstdc++ beyond memcpy/memset/memcmp, libm's float functions), whatever changed since
#                 the last run;
#   test_*        the C++ unit tests (sanitizers); test_record's recordings are then read by the laptop's reader;
#   generated     the vendored protocol, the generated tables and the golden vectors are current;
#   the rest      kilo-mind-host, the mind as a program, against the virtual body (the real body core), a silent
#                 body, a protocol-1 body, a fake optiboot, and the laptop's `kilo` commands against it;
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
export PYTHON PYTHONPATH="$REPO/mind${PYTHONPATH:+:$PYTHONPATH}"
export PYTHONUNBUFFERED=1  # what a tool printed is in its file at once: the sections wait for lines, not for times
HOST="$HERE/build/kilo-mind-host"
OUT="$HERE/build/integration"
JOBS="${JOBS:-$(bash "$REPO/tools/jobs.sh" 1200)}"
export KILO_TEST_JOBS="${KILO_TEST_JOBS:-$JOBS}"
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

expect() {  # expect <log> <grep -E pattern> <what>
    grep -Eq "$2" "$1" || { echo "FAILED: $3 (no /$2/ in $1):"; cat "$1"; exit 1; }
}

no_errors() {  # no_errors <log> [more patterns]
    if grep -E "decode errors [1-9]${2:+|$2}" "$1"; then fail "errors in $1"; fi
}

wait_for() {  # wait_for <file> <grep -E pattern> [SECONDS]: until another program has written it (the machine's time)
    local end=$((SECONDS + ${3:-60}))
    until grep -Eq "$2" "$1" 2>/dev/null; do
        [ $SECONDS -lt $end ] || { echo "FAILED: no /$2/ in $1 in ${3:-60} s"; cat "$1"; exit 1; }
        sleep 0.02
    done
}

# The body program; a section may set another. It gets --lockstep, --mind-log and what start_body is given.
BODY=("$PYTHON" -m kilo.vbody.core)
BODY_ARGS=()

start_body() {  # start_body [args]: the body in lockstep on ./body.sock; BODY_PID, body.log
    rm -f body.sock
    "${BODY[@]}" --lockstep body.sock --mind-log mind.log "${BODY_ARGS[@]}" "$@" > body.log 2>&1 &
    BODY_PID=$!
    wait_for body.log "in lockstep on|Error|error:"
    grep -q "in lockstep on" body.log || { echo "FAILED: the body did not start"; cat body.log; exit 1; }
}

stop_body() {
    kill "$BODY_PID" 2>/dev/null || true
    wait "$BODY_PID" 2>/dev/null || true
    if grep "script: FAILED" body.log; then exit 1; fi
}

script() { cat > script.txt; }  # script <<END: what happens in the next run (kilo.vbody.lockstep Script)

one_run() {  # one_run <seconds of Kilo's time> <mind args>: ./script.txt played, mind.log and recording.blocks
    local secs="$1"; shift
    start_body --script script.txt
    status=0
    "$HOST" --lockstep body.sock --duration "$secs" --record-out recording.blocks "$@" 2> mind.log || status=$?
    stop_body
}

# twice <seconds> <mind args>: the run of ./script.txt, played twice side by side in run/ and again/: the same
# recording and the same log, or nothing else it shows can be trusted. The checks then read run/mind.log.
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

run_mind() {  # run_mind <log> <mind args>: in the background, MIND_PID
    local log="$1"; shift
    "$HOST" --lockstep body.sock --authorized-keys "$KEYS" "$@" 2> "$log" &
    MIND_PID=$!
}

serve_mind() {  # serve_mind <mind args>: a body and a mind that serves the laptop at $H; mind.log. HELLO is over.
    start_body --control control.fifo
    run_mind mind.log --listen 127.0.0.1:0 "$@"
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

vectors_current() {  # vectors_current <name>: tests/gen_<name>_vectors.py prints tests/<name>_vectors.txt as committed
    "$PYTHON" "$HERE/tests/gen_$1_vectors.py" | cmp -s - "$HERE/tests/$1_vectors.txt" ||
        fail "stale; run: $PYTHON kernel/host/tests/gen_$1_vectors.py > kernel/host/tests/$1_vectors.txt"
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
    make -s -C "$HERE" -j"$JOBS" all core tests benches freestanding
    KILO_CORE_BUILT="$("$PYTHON" -c "from kilo import core; print(core.HOST)")"  # (no Python here builds it again)
    export KILO_CORE_BUILT
    "$PYTHON" -c "from kilo.vbody.core import build_harness; build_harness()"  # once, not once a section
    # The key: kilo key init makes it, kilo key show gives the line kilo-mind-host --authorized-keys reads, as
    # the kernel build does.
    kilo --key "$KEYDIR/host_key" key init --name test@kernel-host 2> "$OUT/key_init.txt" > "$KEYDIR.line"
    expect "$OUT/key_init.txt" "host_key made; fingerprint [0-9a-f]{16}" "kilo key init made the key"
    [ "$(stat -c %a "$KEYDIR/host_key")" = 600 ] && [ "$(stat -c %a "$KEYDIR")" = 700 ] ||
        { ls -la "$KEYDIR"; fail "the key's modes"; }
    kilo --key "$KEYDIR/host_key" key show 2> /dev/null > "$KEYS"
    cmp -s "$KEYDIR.line" "$KEYS" || fail "key init and key show differ"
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
    (cd "$HERE" && "${under[@]}" "build/$1" "$vectors")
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
    "$PYTHON" "$REPO/protocol/vendor.py" --check
    "$PYTHON" "$REPO/kernel/mind/behaviour/gen_personality.py" --check  # (each generator imports this checkout's mind/)
    "$PYTHON" "$REPO/kernel/mind/intent/gen_intent.py" --check
    local v
    for v in noise perception behaviour measure intent; do vectors_current "$v"; done
    echo "   vendored protocol, personality, intents and the golden vectors: current"
}

# ---- the program and a body: start, no body, another protocol --------------------------------------------------

pty_run() {  # pty_run <name> <seconds> <body command>: in real time on a pty; status, NAME.mind.log
    local name="$1" secs="$2" pty; shift 2
    "$@" > "$name.body.log" 2>&1 &
    local pid=$!
    wait_for "$name.body.log" "/dev/pts/[0-9]+"
    pty="$(grep -o '/dev/pts/[0-9]*' "$name.body.log" | head -1)"
    status=0
    "$HOST" --port "$pty" --duration "$secs" 2> "$name.mind.log" || status=$?
    kill $pid
    wait $pid 2>/dev/null || true
}

section_realtime() {
    pty_run host 3 "$PYTHON" -m kilo.vbody.core
    cat host.mind.log
    [ "$status" -eq 0 ] || fail "exit status $status"
    expect host.mind.log "HELLO proto $PROTO\.[0-9]+ build $VBODY_BUILD reset [A-Z_]+ config OK" "HELLO with protocol major $PROTO"
    expect host.mind.log "link: telemetry [1-9][0-9]*/s" "telemetry received"
    expect host.mind.log "body STATS: uptime" "a STATS_REQ answered"
    no_errors host.mind.log
    # a silent pty (no body): exit 1, no HELLO
    pty_run silent 1 "$PYTHON" "$HERE/tests/fake_body.py" --silent
    [ "$status" -eq 1 ] || { cat silent.mind.log; fail "exit status $status, want 1"; }
    expect silent.mind.log "no HELLO from the body" "the no-HELLO error"
    # a protocol-1 body: exit 2, refusing to drive
    pty_run proto1 2 "$PYTHON" "$HERE/tests/fake_body.py" --proto-major 1
    [ "$status" -eq 2 ] || { cat proto1.mind.log; fail "exit status $status, want 2"; }
    expect proto1.mind.log "protocol major 1 != expected $PROTO: refusing to drive; flash the body" "the refusal"
}

section_body_defaulted() {
    BODY_ARGS=(--config-state 2)
    script <<< end
    twice 1 --seed 3
    expect run/mind.log "HELLO proto $PROTO\.[0-9]+ .* config DEFAULTED" "HELLO config_state DEFAULTED"
    expect run/mind.log "event CONFIG_DEFAULTED" "EVENT CONFIG_DEFAULTED"
}

# ---- the laptop interface: kilo --host against kilo-mind-host --listen ----------------------------------------

section_laptop_status() {
    serve_mind
    kilo --host "$H" status > "cli_status.txt"
    cat "cli_status.txt"
    expect "cli_status.txt" "firmware +proto $PROTO\.[0-9]+ +build $VBODY_BUILD" "status: the body's HELLO over --host"
    expect "cli_status.txt" "link +connected=True alive=True" "status: the link alive"
    kilo status --host "$H" --json > "cli_status.json"
    expect "cli_status.json" '"mind_build": "[0-9a-f]{8}"' "status --json: the mind build"
    expect "cli_status.txt" "^guard +on +zone (green|blue|red)" "status: the distance guard's line"
    kilo guard off --host "$H" > "cli_guard_off.txt"
    kilo guard --host "$H" --json > "cli_guard.json"
    kilo guard on --host "$H" > "cli_guard_on.txt"
    expect "cli_guard_off.txt" "^guard +OFF" "kilo guard off --host"
    expect "cli_guard.json" '"enabled": 0' "kilo guard --json: still off"
    expect "cli_guard_on.txt" "^guard +on" "kilo guard on --host"
    expect mind.log "distance guard off" "the mind logs the guard switched"
    expect mind.log "noise: client [0-9]+: handshake with key [0-9a-f]{16} \(test@kernel-host\) in [0-9]+\.[0-9] ms, slowest step [0-9]+ us" \
        "the mind's handshake line"
    grep -o "noise: client [0-9]*: handshake .*" mind.log | head -1 | sed 's/^/   /'
    stop_mind
    no_errors mind.log
}

section_laptop_camera() {
    # Kilo's camera: kilo-mind-host --camera sends a generated test pattern (pattern_camera.h). The pictures go to a
    # throwaway folder outside the repository.
    serve_mind --camera
    CAMDIR="$(mktemp -d)"
    kilo camera --host "$H" > "cli_camera.txt"
    expect "cli_camera.txt" "^camera +capturing  sensor id 0x5647  640x480 GBRG10P at 15/s" "kilo camera status"
    expect mind.log "camera: the first frame at [0-9.]+ s, [0-9]+ ms after its start: 640x480" "the mind's line for the first frame"
    kilo camera snap --host "$H" -o "$CAMDIR/snap.png" > "cli_camera_snap.txt"
    expect "cli_camera_snap.txt" "snap.png  640x480  seq [0-9]+, at [0-9.]+ s" "kilo camera snap"
    kilo camera stream --host "$H" --for 3 --dir "$CAMDIR/stream" > "cli_camera_stream.txt"
    sed 's/^/   /' "cli_camera_stream.txt"
    expect "cli_camera_stream.txt" "[0-9]+ frames in [0-9.]+ s: [0-9.]+ frames/s, [0-9]+ kB/s" "kilo camera stream: the rate"
    "$PYTHON" "$HERE/tests/check_pictures.py" "$CAMDIR" || { echo "FAILED: the pictures are not the test pattern"; exit 1; }
    rm -rf "$CAMDIR"
    stop_mind
}

section_sight() {  # the camera's stages and records while he walks (check_sight.py says what must hold)
    script <<'END'
wait 1
ir 0x02      # B6: stand
wait 2
ir 0x68      # A4: trot forward
wait 5
ir 0xE2      # C7: freeze (the quick stop)
wait 2
end
END
    twice 12 --remote --seed 3 --camera
    expect run/mind.log "walk ended: stopped" "he walked and stopped"
    no_errors run/mind.log
    local r
    for r in blind short; do  # the same without the camera, and with too little RAM for the pictures
        mkdir -p $r
        cp script.txt $r/
    done
    (cd blind && one_run 12 --remote --seed 3 && [ "$status" -eq 0 ]) || fail "the run without the camera"
    (cd short && one_run 12 --remote --seed 3 --camera --record-mb 2 && [ "$status" -eq 0 ]) || fail "the run short of RAM"
    "$PYTHON" "$HERE/tests/check_sight.py" run/recording.blocks blind/recording.blocks short/recording.blocks
}

section_laptop_sound() {
    # Kilo's sounds: kilo-mind-host has kernel/sounds/*.wav packed as the kernel has
    # (none is fine: every play request is then a counted no-op), "played" into a buffer by the clock.
    serve_mind
    kilo --host "$H" status > cli_status.txt
    NSOUNDS="$( (find "${KILO_SOUNDS_DIR:-$REPO/kernel/sounds}" -maxdepth 1 -iname '*.wav' 2>/dev/null || true) | wc -l)"
    expect "cli_status.txt" "^sound +on +volume 70 +$NSOUNDS sounds in the image" "status: the sound line"
    expect mind.log "sound: (no sounds in this image|$NSOUNDS sounds \([0-9.]+ s\) in the image, on, volume 70)" \
        "the mind's sound line at start"
    kilo sound list --host "$H" --json > "cli_sound_list.json"
    "$PYTHON" -c "import json,sys; d=json.load(open(sys.argv[1])); sys.exit(0 if len(d) == int(sys.argv[2]) else 1)" \
        "cli_sound_list.json" "$NSOUNDS" || { echo "FAILED: kilo sound list: not $NSOUNDS sounds"; cat "cli_sound_list.json"; exit 1; }
    kilo sound volume 40 --host "$H" > "cli_sound_volume.txt"
    kilo sound off --host "$H" > "cli_sound_off.txt"
    kilo sound play meow --host "$H" > "cli_sound_play_off.txt" && { echo "FAILED: a play while off is no success"; exit 1; } || true
    kilo sound on --host "$H" > "cli_sound_on.txt"
    kilo sound play no_such_sound --host "$H" > "cli_sound_play_bad.txt" && { echo "FAILED: an unknown sound is no success"; exit 1; } || true
    kilo sound --host "$H" --json > "cli_sound.json"
    expect "cli_sound_volume.txt" "^sound +on +volume 40 " "kilo sound volume 40"
    expect "cli_sound_off.txt" "^sound +OFF +volume 40 " "kilo sound off"
    expect "cli_sound_play_off.txt" "meow: (sounds are off|this image has no sounds)" "kilo sound play while off"
    expect "cli_sound_play_bad.txt" "no_such_sound: (no such sound in the image|this image has no sounds)" \
        "kilo sound play an unknown name"
    expect "cli_sound.json" '"volume": 40' "kilo sound --json: the volume kept"
    expect mind.log "host: client [0-9]+: sound off" "the mind logs sound switched off"
    if [ "$NSOUNDS" -gt 0 ]; then
        FIRST="$("$PYTHON" -c "import json,sys; print(json.load(open(sys.argv[1]))[0]['name'])" "cli_sound_list.json")"
        kilo sound play "$FIRST" --host "$H" > "cli_sound_play.txt"
        expect "cli_sound_play.txt" "$FIRST: queued" "kilo sound play $FIRST"
        play "wait 0.3"
        expect mind.log "sound play name=$FIRST asked=$FIRST why=host:[0-9]+ volume=40" "the mind played $FIRST"
    fi
    kilo sound volume 70 --host "$H" > /dev/null
    stop_mind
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
    sed 's/^/   /' "cli_stranger.txt" "cli_nokey.txt" "cli_unsafe.txt"
    [ "$s1" -eq 1 ] && [ "$s2" -eq 1 ] && [ "$s3" -eq 1 ] || { echo "FAILED: refusals exit $s1 $s2 $s3, want 1"; exit 1; }
    expect "cli_stranger.txt" "the mind does not know this laptop's key \([0-9a-f]{16}, .*stranger_key\)\. Add .kilo key show.'s line to kernel/keys/authorized_keys" \
        "an unknown key: what to do"
    expect "cli_nokey.txt" "no host key at .*no_such_key: create one with .kilo key init." "no key file: kilo key init"
    expect "cli_unsafe.txt" "can be read by others \(mode 0644\).*chmod 600" "a key file others can read"
    expect mind.log "host: client [0-9]+: key [0-9a-f]{16} is not authorized" "the mind's refusal"
    "$PYTHON" "$HERE/tests/plaintext_client.py" "$H" | tee "plaintext.txt"
    expect "plaintext.txt" "the connection closed, nothing answered" "a plaintext frame: closed, unanswered"
    expect mind.log "closed: no host channel hello \(a plaintext or version 1 client\?\), unanswered" \
        "the mind's log of the plaintext frame"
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
    kilo --host "$H" posture stand --for 1 > "cli_posture.txt"
    expect "cli_posture.txt" "holding stand" "posture stand over --host"
    expect "cli_posture.txt" "released" "posture: control released at the end"
    expect mind.log "host: client [0-9]+: posture 3" "the mind latched STAND"
    kilo log --host "$H" --lines 30 --duration 1 > "cli_log.txt"
    expect "cli_log.txt" "[0-9]+\.[0-9]{3} I host: client [0-9]+ gave up control \(released\): REST latched" \
        "log tail over --host: the history"
    expect "cli_log.txt" "I link: telemetry [1-9]" "log tail over --host: a live stats line"
    # Controller loss -> REST, seen in the body's telemetry by an observer: hold LIMP
    # (mode LIMP), kill -9 the holder (its socket closes), and the mind latches REST
    # (mode IDLE, servos powered).
    "$PYTHON" -m kilo.cli --host "$H" monitor --json --rate 20 > cli_watch.jsonl &  # (no function: $! must be python)
    local watch=$! limp
    wait_for cli_watch.jsonl '"mode"'
    "$PYTHON" -m kilo.cli --host "$H" posture limp > cli_limp.txt 2>&1 &
    limp=$!
    wait_for cli_watch.jsonl '"mode": "LIMP"'
    kill -9 $limp
    wait $limp 2>/dev/null || true
    wait_for mind.log "host: client [0-9]+ gave up control \(closed\): REST latched"
    sleep 1
    kill $watch
    wait $watch 2>/dev/null || true
    "$PYTHON" - cli_watch.jsonl <<'EOF'
import json, sys
modes = [json.loads(x)["mode"] for x in open(sys.argv[1]) if x.endswith("\n")]
first_limp = modes.index("LIMP") if "LIMP" in modes else None
assert first_limp is not None, f"never LIMP: {modes}"
after = modes[first_limp:]
assert "IDLE" in after, f"no REST (IDLE) after the controller died: {modes}"
print(f"   controller killed: modes {modes[0]} -> LIMP x{after.count('LIMP')} -> IDLE (REST)")
EOF
    stop_mind
    no_errors mind.log
}

section_laptop_calibration() {
    serve_mind
    kilo cal show --host "$H" > "cli_cal_show.txt"
    expect "cli_cal_show.txt" "^10 rb_shoulder +[+-][0-9]+\.[0-9]{2} +[+-][0-9]+\.[0-9] \.\. +[+-][0-9]+\.[0-9]" \
        "cal show over --host: joint 10's offset and reach"
    if kilo cal nudge 10 2 --host "$H" > "cli_cal_refused.txt" 2>&1; then
        echo "FAILED: cal nudge without control or the calibration posture"; exit 1
    fi
    expect "cli_cal_refused.txt" "take control, or hold the calibration posture" "cal nudge refused with nothing held"
    "$PYTHON" -m kilo.cli --host "$H" posture calib > cli_calib.txt &
    local calib=$!
    wait_for cli_calib.txt "holding calib"
    kilo cal set 10 16 --host "$H" > "cli_cal_set.txt"
    expect "cli_cal_set.txt" "joint 10 \(right hind upper leg\): offset [+-][0-9.]+ -> \+16\.00 deg" "cal set over --host"
    kilo cal nudge 10 -2.5 --host "$H" > "cli_cal_nudge.txt"
    expect "cli_cal_nudge.txt" "offset \+16\.00 -> \+13\.50 deg" "cal nudge over --host, from a second client"
    expect "cli_cal_nudge.txt" "reaches -80\.0 \.\. \+95\.6" "cal nudge: the joint's new reach"
    if kilo cal nudge 10 12 --host "$H" > "cli_cal_far.txt" 2>&1; then
        echo "FAILED: cal nudge past +25"; exit 1
    fi
    expect "cli_cal_far.txt" "outside the body's offset range -25 \.\. \+25 deg \(now \+13\.50; a nudge of at most \+11\.50 fits\)" \
        "cal nudge past the range: refused, with the range"
    kilo cal save --host "$H" > "cli_cal_save.txt"
    expect "cli_cal_save.txt" "saved to the body's EEPROM" "cal save over --host (EEPROM_SAVED)"
    kill $calib  # it held the posture until here
    wait $calib 2>/dev/null || true
    expect "cli_calib.txt" "holding calib" "the calibration posture held over --host"
    expect mind.log "host: client [0-9]+: calibration joint 10 offset \+13\.50 deg" "the mind's log of the nudge"
    expect mind.log "host: calibration saved \(EEPROM_SAVED\)" "the mind's log of the save"
    stop_mind
    no_errors mind.log
}

section_laptop_params() {
    serve_mind
    kilo param --host "$H" > "cli_param_list.txt"
    expect "cli_param_list.txt" "^  WD_STOP_MS +500 ms +default 500 +range 100\.\.5000$" "param list over --host"
    expect "cli_param_list.txt" "^  LEG_L1_MM +45 mm +default 45 +range 20\.\.120  model$" "param list: a model param"
    kilo param set WD_STOP_MS 600 --host "$H" > "cli_param_set.txt"
    expect "cli_param_set.txt" "^WD_STOP_MS 500 -> 600 \(the body's RAM" "param set over --host"
    expect "cli_param_set.txt" "^\* WD_STOP_MS +600 ms" "param set: the body's value read back"
    if kilo param set WD_STOP_MS 50 --host "$H" > "cli_param_far.txt" 2>&1; then
        echo "FAILED: param set outside the spec's range"; exit 1
    fi
    expect "cli_param_far.txt" "the body refused: WD_STOP_MS is 100\.\.5000 ms" "param set out of range: the body's refusal"
    kilo param set wd_stop_ms 500 --save --host "$H" > "cli_param_save.txt"
    expect "cli_param_save.txt" "^WD_STOP_MS 600 -> 500 \(saved to the body's EEPROM\)" "param set --save (EEPROM_SAVED)"
    expect mind.log "host: param WD_STOP_MS \(id 0\) 500 -> 600 ms, RAM only" "the mind's log of the set"
    expect mind.log "host: param set WD_STOP_MS \(id 0\) failed: the body refused" "the mind's log of the refusal"
    expect mind.log "host: param WD_STOP_MS \(id 0\) 600 -> 500 ms, saved to the EEPROM" "the mind's log of the save"
    stop_mind
    no_errors mind.log
}

# REBOOT: kilo reboot --host takes control, the mind answers OK, latches REST
# and kilo-mind-host exits with status 3 (the Circle kernel reboots the Pi there).
section_laptop_reboot() {
    serve_mind
    kilo reboot --host "$H" > cli_reboot.txt 2>&1 || { cat cli_reboot.txt mind.log; fail "kilo reboot --host exit"; }
    cat cli_reboot.txt
    status=0
    wait "$MIND_PID" || status=$?
    stop_body
    [ "$status" -eq 3 ] || { echo "FAILED: kilo-mind-host exit status $status, not 3"; cat mind.log; exit 1; }
    echo "   kilo-mind-host exit status $status"
    expect "cli_reboot.txt" "rebooting" "the CLI: OK, then the connection closed"
    expect mind.log "host: client [0-9]+ asked for a reboot \(REST latched\)" "REST before the reboot"
    expect mind.log "REBOOT from the laptop: exiting with status 3" "the host program's line"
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
    serve_mind --card card
    set +e
    kilo update --host "$H" --no-body --kernel "loader.img" > "cli_loader.txt" 2>&1
    s1=$?
    set -e
    [ "$s1" -eq 1 ] || { echo "FAILED: kilo update of an image without the marker: exit $s1"; cat "cli_loader.txt"; exit 1; }
    expect "cli_loader.txt" "has no KILO-MIND-KERNEL-1: it is not the mind kernel" "the CLI's own marker check"
    set +e
    kilo update --host "$H" --no-body --kernel "nokey.img" > "cli_nokey.txt" 2>&1
    s1=$?
    set -e
    [ "$s1" -eq 1 ] || { echo "FAILED: kilo update of a kernel without this laptop's key: exit $s1"; cat "cli_nokey.txt"; exit 1; }
    expect "cli_nokey.txt" "does not have this laptop's key \([0-9a-f]{16}\) built in" "the CLI's key check"
    "$PYTHON" - "$H" "loader.img" <<'EOF' | tee "loader_mind.txt"
import sys
from kilo.hostlink import HostLink, HostRefused
from kilo.protocol import kilo_protocol as P
seen = []
with HostLink.connect(sys.argv[1]) as hl:
    try:
        hl.update(open(sys.argv[2], "rb").read(), progress=seen.append)
        raise SystemExit("the mind installed an image without the marker")
    except HostRefused as e:
        assert e.code == P.HostResultCode.IMAGE_BAD and "NOT_A_KERNEL" in e.text, e
        why = str(e)
    assert seen and seen[-1].phase == P.UpdatePhase.FAILED and seen[-1].error == P.UpdateError.NOT_A_KERNEL, seen
    hl.release_control()
print(f"   the mind refused it: {why}")
EOF
    [ "$(cat "card/kernel7.img")" = "OLD KERNEL" ] && [ ! -e "card/kernel7.new" ] \
        || { echo "FAILED: a refused image changed the card"; ls -l "card"; exit 1; }
    kilo update --host "$H" --no-body --kernel "kernel7.img" --wait 20 > "cli_update.txt" 2>&1 &
    CLI_PID=$!
    set +e
    wait "$MIND_PID"
    status=$?
    set -e
    [ "$status" -eq 3 ] || { echo "FAILED: kilo-mind-host exit status $status, not 3"; cat mind.log; exit 1; }
    echo "   kilo-mind-host exit status $status after the update; restarting it on port $H"
    run_mind "mind2.log" --listen "$H"
    set +e
    wait "$CLI_PID"
    s2=$?
    set -e
    cat "cli_update.txt"
    [ "$s2" -eq 0 ] || { echo "FAILED: kilo update --host exit $s2"; cat mind.log "mind2.log"; exit 1; }
    "$PYTHON" - "$H" <<'EOF' | tee "nocard.txt"
import sys
from kilo.hostlink import HostLink, HostRefused
with HostLink.connect(sys.argv[1]) as hl:
    try:
        hl.update(b"x" * 100, force=True)
        raise SystemExit("kilo-mind-host without --card took an update")
    except HostRefused as e:
        assert e.code_name == "UNSUPPORTED" and "--card" in e.text, e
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
    expect "cli_update.txt" "update: writing kernel7.new: [0-9]+ of 200000 bytes" "progress: writing"
    expect "cli_update.txt" "update: kernel7.new written \(200000 bytes\); reading it back" "progress: written"
    expect "cli_update.txt" "update: kernel7.new read back: 200000 bytes, crc32 [0-9a-f]{8}; installing" "progress: read back"
    expect "cli_update.txt" "update: DONE: kernel7.img on the SD card is the new kernel \(200000 bytes" "DONE"
    expect "cli_update.txt" "update: the mind is rebooting into it" "the reboot announced"
    expect "cli_update.txt" "update: the mind is back after [0-9.]+ s: mind build [0-9a-f]{8}" "the mind's build after"
    expect mind.log "update: kernel7.new read back: 200000 bytes" "the mind's read-back"
    expect mind.log "update: kernel7.img -> kernel7.old \(for the swap\)" "the first rename"
    expect mind.log "update: installed: kernel7.img is the new kernel" "installed"
    expect mind.log "kernel updated on the SD card: rebooting into it \(REST latched\)" "REST before the reboot"
    expect mind.log "kernel update installed in --card: exiting with status 3" "the host program's line"
}

section_walk_demo() {  # trots the virtual body for 3 s and stops
    start_body
    status=0
    "$HERE/build/walk-demo" --lockstep body.sock --seconds 3 2> walk.log || status=$?
    stop_body
    cat "walk.log"
    [ "$status" -eq 0 ] || { echo "FAILED: walk-demo exit status $status"; exit 1; }
    expect "walk.log" "walk trot forward at 144\.0 mm/s" "the walk started"
    expect "walk.log" "walked: .* ended: stopped$" "the planned stop"
}

# ---- body flashing: kilo flash --host / --sd against kilo-mind-host --reset-fifo ----------------------------
# The body is tests/fake_optiboot.py: the virtual body until RESET, then optiboot's STK500v1, then the
# virtual body again reporting --new-build.

optiboot_body() { BODY=("$PYTHON" "$HERE/tests/fake_optiboot.py" --reset-fifo reset.fifo "$@"); }

section_flash() {  # through the mind to a fake optiboot; then a CRC that does not match is refused, twice
    optiboot_body --new-build "$FLASH_BUILD" --image-out programmed.bin
    serve_mind --reset-fifo reset.fifo
    kilo --host "$H" status > "status_before.txt"
    expect "status_before.txt" "firmware +proto $PROTO\.[0-9]+ +build 56424f44" "the virtual body's build before"
    set +e
    kilo flash --host "$H" --image "$IMAGE/body.bin" > "flash_ok.txt" 2>&1
    status=$?
    set -e
    cat "flash_ok.txt"
    [ "$status" -eq 0 ] || { echo "FAILED: kilo flash --host exit $status"; cat mind.log body.log; exit 1; }
    expect "flash_ok.txt" "flash: programming done, 245 pages" "progress: every page programmed"
    expect "flash_ok.txt" "flash: verifying done, 245 pages" "progress: every page verified"
    expect "flash_ok.txt" "flash: done; HELLO build $FLASH_BUILD reset FLASHED" "FLASH_STATUS DONE"
    expect "flash_ok.txt" "verified: HELLO build $FLASH_BUILD reset FLASHED" "the end check: HELLO.fw_build"
    expect body.log "optiboot: LEAVE_PROGMODE, 245 pages programmed" "the fake was programmed"
    expect mind.log "flash: done in [0-9]+ ms: HELLO build $FLASH_BUILD reset FLASHED" "the mind's log"
    "$PYTHON" - "$IMAGE/body.bin" "programmed.bin" <<'EOF'
import sys
img, prog = open(sys.argv[1], "rb").read(), open(sys.argv[2], "rb").read()
assert prog[:len(img)] == img and set(prog[len(img):]) <= {0xFF} and len(prog) % 128 == 0, "flash != body.bin"
print(f"   the fake's flash holds body.bin ({len(img)} bytes, padded to {len(prog)})")
EOF
    kilo --host "$H" status > "status_after.txt"
    expect "status_after.txt" "build $FLASH_BUILD +reset FLASHED" "status after: the new firmware"
    expect "status_after.txt" "link +connected=True alive=True" "status after: the link alive"
    set +e
    kilo flash --host "$H" --image "$IMAGE/bad/body.bin" > "flash_bad.txt" 2>&1
    status=$?
    set -e
    cat "flash_bad.txt"
    [ "$status" -eq 1 ] || { echo "FAILED: a bad CRC: exit $status, want 1"; exit 1; }
    expect "flash_bad.txt" "crc32 mismatch" "the CLI's own check"
    "$PYTHON" - "$H" "$IMAGE/body.bin" "$FLASH_BUILD" <<'EOF' | tee "flash_bad_mind.txt"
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
    expect "flash_bad_mind.txt" "refused: FLASH_COMMIT: IMAGE_BAD \(CRC_MISMATCH" "RESULT IMAGE_BAD"
    expect mind.log "body image refused: CRC_MISMATCH" "the mind's log"
    stop_mind
    no_errors mind.log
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
    expect "flash_nosync.txt" "FAILED: failed \(attempt 2\): SYNC_TIMEOUT \(STK500 command 30\)" "SYNC_TIMEOUT after 2 attempts"
    expect mind.log "flash: FAILED: SYNC_TIMEOUT after 2 attempt\(s\)" "the mind's log"
    play "wait 1"
    kilo --host "$H" status > "status_nosync.txt"
    cat "status_nosync.txt"
    expect "status_nosync.txt" "build 56424f44 +reset WARM_UNEXPECTED" "the old firmware after the resets"
    expect "status_nosync.txt" "link +connected=True alive=True" "the link works again"
    kilo --host "$H" posture stand --for 0.5 > "posture_nosync.txt"
    expect "posture_nosync.txt" "holding stand" "the body can be driven again"
    stop_mind
    no_errors mind.log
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

section_card_route() {
    mkdir card data notcard   # data: this test's recordings folder, empty
    card_firmware fw
    cp fw/* card/
    printf 'kernel=kernel7.img\n' > card/config.txt
    touch notcard/config.txt
    fake_kernels . 2000
    kilo card "card" --force-dir --out "data" --firmware "fw" --kernel "kernel7.img" \
        --image "$IMAGE/body.bin" | tee "write.txt"
    cmp "kernel7.img" "card/kernel7.img" && cmp "$IMAGE/body.bin" "card/body.bin" \
        && [ ! -e "card/kernel7.old" ] || { echo "FAILED: kilo card: the card's files"; ls -l "card"; exit 1; }
    expect "write.txt" "kernel: this laptop's key \([0-9a-f]+\) is built in" "kilo card: the key check"
    expect "write.txt" "no previous kernel is kept" "kilo card: no previous kernel kept"
    expect "write.txt" "compares body.json \(build $FLASH_BUILD\)" "kilo card: what the next boot does"
    set +e
    kilo card "card" --kernel "kernel7.img" --image "$IMAGE/body.bin" > "notmounted.txt" 2>&1
    s1=$?
    kilo card notcard --force-dir --kernel "kernel7.img" --image "$IMAGE/body.bin" > "notcard.txt" 2>&1
    s2=$?
    set -e
    [ "$s1" -eq 1 ] && [ "$s2" -eq 1 ] || { echo "FAILED: kilo card refusals: exit $s1, $s2"; exit 1; }
    expect "notmounted.txt" "is not a mount point" "kilo card: not a mounted card"
    expect "notcard.txt" "has no kernel7.img" "kilo card: not Kilo's card"
    card_boot boot1 card 10 --new-build "$FLASH_BUILD"
    expect boot1/mind.log "boot flash check: the body runs build 56424f44, the card has build $FLASH_BUILD .*: flashing" \
        "boot 1: the check flashes"
    expect boot1/mind.log "flash: done in [0-9]+ ms: HELLO build $FLASH_BUILD reset FLASHED" "boot 1: flashed"
    expect boot1/mind.log "boot flash check: wrote body-result.txt \(outcome flashed" "boot 1: the result written"
    awk '/boot flash check: wrote body-result.txt \(outcome flashed/ {w = 1} /signal ready why=ready/ {if (w) ok = 1; else early = 1}
         END {exit !(ok && !early)}' boot1/mind.log \
        || { echo "FAILED: boot 1: ready (the eyes green) not once after the flash"; exit 1; }
    expect "card/body-result.txt" "^body after: build $FLASH_BUILD reset FLASHED" "body-result.txt: the HELLO after"
    [ ! -e "card/body-good.img" ] && [ ! -e "card/body-prev.img" ] \
        || { echo "FAILED: boot 1: the mind kept an earlier body image on the card"; ls -l "card"; exit 1; }
    kilo card "card" --force-dir --status | tee "status1.txt"
    expect "status1.txt" "body-result.txt: outcome FLASHED \(about the body.json on the card now\)" "--status: flashed"
    expect "status1.txt" "body.bin matches it" "--status: the card's image checked"
    cp "card/body-result.txt" "result1.txt"
    card_boot boot2 card 4 --build "$FLASH_BUILD"
    expect boot2/mind.log "boot flash check: the body runs build $FLASH_BUILD, the card has build $FLASH_BUILD .*: no flash" \
        "boot 2: the same build, no flash"
    cmp "result1.txt" "card/body-result.txt" || { echo "FAILED: boot 2 rewrote body-result.txt"; exit 1; }
    card_boot boot3 card 10 --no-bootloader
    expect boot3/mind.log "boot flash check: wrote body-result.txt \(outcome failed" "boot 3: the failure recorded"
    expect "card/body-result.txt" "^error: SYNC_TIMEOUT" "body-result.txt: SYNC_TIMEOUT"
    cp "card/body-result.txt" "result3.txt"
    card_boot boot4 card 4 --no-bootloader
    expect boot4/mind.log "NOT flashing: a flash of this same image failed at an earlier boot" "boot 4: not retried"
    if grep -q "battery reading: flashing\|mV: flashing" boot4/mind.log; then echo "FAILED: boot 4 flashed"; exit 1; fi
    cmp "result3.txt" "card/body-result.txt" || { echo "FAILED: boot 4 rewrote body-result.txt"; exit 1; }
    kilo card "card" --force-dir --status > "status4.txt"
    expect "status4.txt" "outcome FAILED" "--status: failed"
    expect "status4.txt" "next boot: not retried" "--status: not retried"
    kilo card "card" --force-dir --out "data" --firmware "fw" --no-kernel --image "$IMAGE/body.bin" \
        | tee "write2.txt"
    expect "write2.txt" "removed body-result.txt \(it said: failed" "kilo card again: the old result removed"
    # A card write (a fresh card the same) gives a bad image one try: one failed flash, then never again.
    card_boot boot5 card 10 --no-bootloader
    expect boot5/mind.log "boot flash check: wrote body-result.txt \(outcome failed" "after the write: tried once, failed"
    card_boot boot6 card 4 --no-bootloader
    expect boot6/mind.log "NOT flashing: a flash of this same image failed at an earlier boot" "after the write: not again"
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
    expect "fresh.write.txt" "boot count: kilorec/b00032.known: the next boot is 33" "the fresh card: the count from data/"
    for c in old fresh; do
        card_boot "boot_$c" "$c" 4 --build "$FLASH_BUILD"
        expect "boot_$c/mind.log" "card: kilorec/ has .*; this is boot 33" "the $c card: boot 33"
        expect "boot_$c/mind.log" "boot flash check: the body runs build $FLASH_BUILD, the card has build $FLASH_BUILD .*: no flash" \
            "the $c card: the same boot flash check"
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
    kilo update --host "$H" --kernel "kernel7.img" --image "$IMAGE/body.bin" --wait 40 > "cli.txt" 2>&1 &
    CLI_PID=$!
    set +e
    wait "$MIND_PID"
    status=$?
    set -e
    [ "$status" -eq 3 ] || { echo "FAILED: kilo-mind-host exit status $status, not 3"; cat "cli.txt" mind.log; exit 1; }
    run_mind "mind2.log" --listen "$H" --reset-fifo reset.fifo --card "card"
    set +e
    wait "$CLI_PID"
    s2=$?
    set -e
    cat "cli.txt"
    [ "$s2" -eq 0 ] || { echo "FAILED: kilo update --host (mind and body) exit $s2"; cat mind.log "mind2.log"; exit 1; }
    expect "cli.txt" "body: does not run build $FLASH_BUILD; the card's body.json is missing or unreadable: flashing" "the body first"
    expect "cli.txt" "body: flashed and verified: HELLO build $FLASH_BUILD" "the body flashed"
    expect "cli.txt" "update: DONE: kernel7.img on the SD card is the new kernel" "the kernel installed"
    expect "cli.txt" "update: the mind is back after" "the mind back"
    expect "cli.txt" "update: body build $FLASH_BUILD, protocol $PROTO\.[0-9]+, the mind's protocol" "the body checked after"
    expect "cli.txt" "update: body-result.txt: outcome SAME \(about the body.json on the card now\)" "the boot flash check: the same image"
    expect "mind2.log" "boot flash check: the body runs build $FLASH_BUILD, the card has build $FLASH_BUILD .*: no flash" "the next boot: no flash"
    cmp "kernel7.img" "card/kernel7.img" && cmp "$IMAGE/body.bin" "card/body.bin" \
        || { echo "FAILED: the card after kilo update: its files"; ls -l "card"; exit 1; }
    "$PYTHON" - "$IMAGE/body.json" "card/body.json" <<'EOF'
import sys
from kilo.tools import body_image as BI
a, b = (BI.Manifest.from_json(open(f).read()) for f in sys.argv[1:3])
assert (a.build, a.size, a.crc32) == (b.build, b.size, b.crc32), (a, b)  # the mind writes its own layout
print(f"   the card's body.json: build {b.build:08x}, the image sent")
EOF
    # Again, the body only: it runs the image and the card has it: nothing flashed.
    kilo update --host "$H" --no-kernel --image "$IMAGE/body.bin" > "cli2.txt" 2>&1 \
        || { echo "FAILED: kilo update --no-kernel"; cat "cli2.txt"; exit 1; }
    expect "cli2.txt" "body: runs build $FLASH_BUILD and the card's body.json is that image: no flash" "again: no flash"
    expect "cli2.txt" "update: done; the card's body.json is build $FLASH_BUILD" "again: the card checked"
    kill -INT "$MIND_PID"
    wait "$MIND_PID" || true
    stop_body
    echo "   network route: the body flashed and kept on the card, the kernel installed, both checked after the restart"
}

# ---- the remote, the behaviour, perception, the intents: runs with no laptop in them ---------------------------

# stand, trot, faster, slower, turn, stand, freeze, rest, calibration posture, behaviour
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
ir 0xE2      # C7: freeze (the quick stop, the body in STANCE)
wait 1
ir 0x62      # B7: refused while frozen
wait 0.3
ir 0xA2      # A7: rest
wait 1.5
ir 0x90      # C5: the calibration posture
wait 1.5
ir 0xE0      # A5: the behaviour runner
wait 1.5
ir 0x02      # B6: stops the runner, stands
end
END
    twice 24 --remote --seed 3
    grep -E "remote|trick|walk|behaviour" run/mind.log
    expect run/mind.log "remote B6 \(0x02, stand\): posture stand" "B6 stood"
    expect run/mind.log "remote A4 \(0x68, trot\): walk forward \(trot\) 144\.0 mm/s" "A4 walked"
    expect run/mind.log "walk trot forward at 144\.0 mm/s" "the trot started"
    expect run/mind.log "remote B7 \(0x62, faster\): speed 1\.25x \(trot 180\.0 mm/s forward\)" "B7 sped up"
    expect run/mind.log "remote B5 \(0xA8, slower\): speed 1x \(trot 144\.0 mm/s forward\)" "B5 slowed"
    expect run/mind.log "remote A6 \(0x22, turn left\): walk forward \(trot\) 144\.0 mm/s, steering left 1" "A6 steered"
    expect run/mind.log "remote C1 \(0x52, none\): no action on this key" "C1 did nothing"
    expect run/mind.log "walk ended: stopped" "the quick stop"
    expect run/mind.log "remote C7 \(0xE2, freeze\): frozen \(walk: the quick stop\): only B6 or A7 act now" "C7 froze"
    [ "$(grep -c "I walk ended: stopped" run/mind.log)" -ge 2 ] ||
        { echo "FAILED: the freeze's quick stop did not end the walk (stopped)"; cat run/mind.log; exit 1; }
    expect run/mind.log "remote B7 \(0x62, faster\): refused: frozen \(C7\): only B6 or A7 act now" "B7 refused while frozen"
    expect run/mind.log "signal refused why=key refused" "the refused signal"
    expect run/mind.log "remote A7 \(0xA2, sleep\): unfrozen, posture rest" "A7 rested"
    expect run/mind.log "remote C5 \(0x90, calibration posture\): posture calib \(C5 again: measure himself\)" "C5 took the calibration posture"
    expect run/mind.log "remote A5 \(0xE0, behaviour\): behaviour runner started" "A5 started the runner"
    expect run/mind.log "behaviour: idle \(free\)" "the runner ran"
    expect run/mind.log "remote B6 \(0x02, stand\): behaviour runner stopped, posture stand" "B6 stopped the runner"
    if grep -Eq "decode errors [1-9]|remote .*failed|no longer stamping" run/mind.log; then echo "FAILED: errors"; exit 1; fi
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
    grep -E "remote|walk" run/mind.log
    expect run/mind.log "remote B7 \(0x62, faster\): speed 1\.25x \(trot 180\.0 mm/s forward\)" "B7: +4"
    expect run/mind.log "remote B7 \(0x62, faster\): speed 1\.4x \(trot 201\.6 mm/s forward\)" "B7: +5"
    expect run/mind.log "remote B5 \(0xA8, slower\): speed 1x \(trot 144\.0 mm/s forward\)" "B5: 1x"
    expect run/mind.log "walk ended: stopped" "the quick stop"
    # The walk's own count: the board's (STATS pose_underruns) also has the planned end of the get-up before it, which
    # it reports as an underrun when the last key falls between two telemetry frames.
    expect run/mind.log "I walk ended: stopped \(sent [0-9]+ skipped 0 underruns 0\)" "no tick skipped, no underrun"
    if grep -Eq "decode errors [1-9]|remote .*failed|no longer stamping|[^_]underruns [1-9]|refused POSE" run/mind.log; then
        echo "FAILED: errors"; exit 1
    fi
}

section_behaviour_idle() {
    script <<< end
    twice 5 --behaviour --seed 3
    grep -E "behaviour" run/mind.log
    expect run/mind.log "behaviour runner: seed 3, personality kilo" "the runner started"
    expect run/mind.log "behaviour: idle \(free\)" "idle chosen"
    expect run/mind.log "behaviour: posture sit" "idle sat down through the link"
    ticks="$(grep -o 'behaviour: [0-9]* ticks' run/mind.log | grep -o '[0-9]*')"
    [ -n "$ticks" ] && [ "$ticks" -ge 45 ] && [ "$ticks" -le 52 ] || { echo "FAILED: $ticks ticks in 5 s, want 10 Hz"; exit 1; }
    if grep -Eq "fallen|low_battery|wind_down|refused|no longer stamping" run/mind.log; then
        echo "FAILED: the idle run did not stay idle"; exit 1
    fi
}

section_behaviour_reacts() {  # perception and the behaviour runner on the virtual body's IMU: a tilt, a fall
    script <<'END'
wait 2.24     # well into the sit he starts with
att 40 0     # nose down 40 deg: tilted (> 25 for 0.5 s)
wait 1.5
att 0 0      # level again
wait 2
att 85 0     # past the body's 75 deg: its fall reflex (EVENT FELL)
wait 1.5
att 0 0
end
END
    twice 9 --behaviour --seed 3
    grep -E "percept|FELL|behaviour: [a-z_]+ \(" run/mind.log
    expect run/mind.log "percept tilted nose_down" "the tilt seen"
    expect run/mind.log "percept level" "level again"
    expect run/mind.log "event FELL arg=2" "the body's fall reflex"
    expect run/mind.log "behaviour: fallen \(safety\)" "the fallen safety branch"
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
    grep -E " state: | intent: " run/mind.log
    expect run/mind.log "state estimate on; stand, sit and rest are the engine's moves" "intents, always"
    expect run/mind.log "state: MOVING -> RESTING \(pitch \+0\.0 roll \+0\.0, asked none" "limp at the start reads RESTING"
    expect run/mind.log "intent: be STANDING \(remote B6; he is RESTING\)" "B6 is an intent"
    expect run/mind.log "intent: the servos are off: REST first" "REST before a move from LIMP"
    expect run/mind.log "intent: step 1: RESTING -> STANDING by the engine's move \(hind shoulders\+hind knees, then front" "the engine's move from REST, the hind legs first"
    expect run/mind.log "trick be_standing: DONE after" "the body played it"
    # (the virtual body reads level; the model expects the 2.3 deg of Kilo's sensor: confidence 91, not 100)
    expect run/mind.log "state: MOVING -> STANDING \(pitch \+0\.0 roll \+0\.0, asked stand, confidence (9[0-9]|100)\)" "the estimate saw him stand"
    expect run/mind.log "intent: STANDING reached \(1 step" "STANDING reached"
    expect run/mind.log "intent: step 1: STANDING -> RESTING by the engine's move \(front shoulders\+front knees, then hind" "A7's move, the front first"
    expect run/mind.log "intent: RESTING reached \(1 step" "RESTING reached"
    if grep -E "intent: .*(given up|meant to end)" run/mind.log; then
        echo "FAILED: an intent failed a step or gave up"; cat run/mind.log; exit 1
    fi
    echo "   intents: stood from LIMP and from REST by the model's moves, rested, stood"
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
until 15 /by the get-up: a throw over his right side, wind-up 100% \(try 1 of 3/
wait 0.2     # by himself after lying still: REST first, the fall reflex holds him, then the get-up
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
    grep -E " righting| state: | intent: |FELL|LYING|trick pop" run/mind.log
    expect run/mind.log "righting: lying still on a side or his back for 2 s he gets up by himself" "righting is standard"
    expect run/mind.log "righting refused: he is STANDING: the get-up is only from a side or his back" "B1 refused standing"
    expect run/mind.log "event FELL arg=-1" "the fall tripped"
    expect run/mind.log "event LYING arg=-1" "the body laid him down (no get-up of its own)"
    expect run/mind.log "righting: he has lain ON_RIGHT_SIDE and still for [0-9]+ ms: he gets up by himself" "by himself, lying still"
    expect run/mind.log "intent: be STANDING \(automatic; he is ON_RIGHT_SIDE\)" "the intent, asked by the mind"
    expect run/mind.log "intent: the servos are off: REST first" "from LIMP: REST first"
    expect run/mind.log "intent: step [0-9]: ON_RIGHT_SIDE -> STANDING by the get-up: a throw over his right side, wind-up 100% \(try 1 of 3" "the get-up over his right side"
    expect run/mind.log "trick pop: gate 0 \(still\) met" "it waited for him to lie still before the throw"
    expect run/mind.log "trick pop: gate 1 \(past his side\) met" "the catch waited until he was past his side"
    expect run/mind.log "intent: get-up try 1 over his right side: .* catch met" "the try's report"
    expect run/mind.log "trick pop: DONE after" "the body played it"
    expect run/mind.log "intent: STANDING reached" "STANDING reached"
    expect run/mind.log "righting: he has lain ON_LEFT_SIDE and still for [0-9]+ ms: he gets up by himself" "by himself again, on his left"
    expect run/mind.log "intent: step [0-9]: ON_LEFT_SIDE -> STANDING by the get-up: a throw over his left side, wind-up 100% \(try 1 of 3" "then over his left side"
    expect run/mind.log "intent: step [0-9]: ON_LEFT_SIDE -> STANDING by the get-up: a throw over his right side, wind-up 100% \(try 2 of 3" "try 2 over the other side"
    expect run/mind.log "intent: step [0-9]: ON_LEFT_SIDE -> STANDING by the get-up: a throw over his left side, wind-up 0% \(try 3 of 3" "try 3 over the side that came closer, rc's own wind-up"
    expect run/mind.log "trick pop: (off the path in the wind-up|OFF BALANCE at 0\.[5-9][0-9] s in frame [01])" "a wind-up that leaves him off the model's lying rest stops the try before the throw"
    expect run/mind.log "intent: righting gave up: he is left LIMP on the floor" "limp after three"
    expect run/mind.log "signal gave_up why=righting gave up" "the eyes say it gave up"
    expect run/mind.log "righting: he is ON_LEFT_SIDE, not by himself yet: this spell's get-up is over" "and not again by himself"
    [ "$(grep -c "he gets up by himself (as B1)" run/mind.log)" -eq 2 ] ||
        { echo "FAILED: the automatic get-up did not start exactly twice"; cat run/mind.log; exit 1; }
    echo "   righting: refused standing; by himself got up from the right side over it (on his back as the model said, caught past his side), stood; from the left three different tries, each stopped off the model, then limp, and no fourth"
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
until 15 /walk ended/
wait 2.5                   # the recording's post-roll"
    W="$H"
    kilo --host "$W" runs | tee "walks_list.txt"
    expect "walks_list.txt" "2 runs this boot \(1 walks, 1 tricks\)" "the list: the stand and one walk"
    expect "walks_list.txt" "^2 +[0-9-]+ [0-9:]+ +walk +walk forward .* s +[0-9.]+ KB +RAM +stopped" \
        "the list: run 2, walk forward, in RAM"
    play "ir 0x68          # A4: trot, while the walk is downloaded
wait 0.5"
    kilo --host "$W" walks --fetch all --out "$WALKS" -q 2>&1 | tee "walks_fetch.txt"
    expect "walks_fetch.txt" "walk 2: [0-9]+ bytes in [0-9.]+ s -> .*run-[0-9-]+-walk-2\.krec \(\+ run-[0-9-]+-walk-2\.kilolog\)" \
        "fetch: walk 2 written (kilo walks: the old name of kilo runs)"
    expect "walks_fetch.txt" "run 3: still being recorded" "fetch: the trot is not fetchable yet"
    play "wait 1.5
ir 0x02                    # B6: stop the trot
until 10 /(?s)walk ended.*walk ended/
wait 3"
    stop_mind
    grep -E "walk recorder|walk (walk|trot) |walk ended|walk error|loop: " mind.log | grep -v "loop: " | sed 's/^/   /'
    expect mind.log "flight recorder: [0-9]+ MB of RAM" "the flight recorder's store"
    expect mind.log "I walk ended: stopped \(sent [0-9]+ skipped 0 underruns 0\)" \
        "the trot during the download: no tick skipped, no underrun"
    expect mind.log "I walk walk forward .* holds [0-9]+ catches [0-9]+ waits [0-9]+ min margin -?[0-9.]+ mm" \
        "the walk's summary line"
    expect mind.log "I walk error: [0-9]+ samples offset pitch" "the tracker's summary line"
    KWALK="$(ls "$WALKS"/run-*-walk-2.krec)"
    kilo log walk "$KWALK" --csv "walk1.csv" | tee "walk1_summary.txt"
    kilo log walk "$KWALK" --json > "walk1.json"
    kilo log summary "${KWALK%.krec}.kilolog" > "walk1_kilolog.txt"
    expect "walk1_kilolog.txt" "gait: walking [0-9.]+s, 1 STREAM_STOPPED" "kilo log summary reads the .kilolog"
    expect "walk1_kilolog.txt" "model error: offset pitch \+[0-9]+\.[0-9]" "kilo log summary: an offset (the scripted tilt less the mean prediction)"
    "$PYTHON" - "walk1.json" "walk1.csv" <<'EOF'
import csv, json, sys
s = json.load(open(sys.argv[1]))
e, lag, res = s["error"], s["lag"], s["result"]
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
check(lag["model_ms"] == 50.0 and float(s["model"]["servo_tau_ms"]) == 70.0, "the model's servo response recorded")
check("none" in s["by_phase"] and len({"LF", "RF", "RB", "LB"} & set(s["by_phase"])) >= 3,
      f"the error by phase (a leg alone before and after each couplet): {sorted(s['by_phase'])}")
check(s["margin"]["min_one_leg_up_mm"] is not None and
      abs(s["margin"]["min_one_leg_up_mm"] - s["margin"]["planner_min_mm"]) <= 0.11, "the margin: per tick = the planner's")
check(s["balance_active_fraction"] > 0.9 and s["correction"]["max_pitch"] is not None, "the body's balance and its correction")
check(20 <= s["lead_ms"]["min"] <= s["lead_ms"]["max"] <= 200, f"POSE ahead of their tick: {s['lead_ms']}")
check(s["config"]["margin_mm"] and s["masses"]["battery_g"] and s["stream"]["pattern"] == "walk", "the parameters in use")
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
# watch in the log.
REAR_UP="wait 1
ir 0x02      # B6: stand (from rest: the planned stand, run 1)
wait 1
att 0 0      # the IMU level, scripted (not following the model: kilo.vbody.core)
ir 0x42      # A1: the rear-up (the engine's; once the stand is done: run 2)
until 15 /trick rear_up: [0-9.]* s settle: /
att 0 30     # in the settle: rolled 30 deg, past the model's room
until 30 /trick rear_up: STOPPED after/
att 0 0      # level again: he came down
wait 2.5     # the run's post-roll"
rear_up_stopped() {  # rear_up_stopped <mind.log>
    expect "$1" "trick rear_up: OFF BALANCE at [0-9.]+ s in frame [23]: the roll .* its room .*: stopping" \
        "the mind's watch stopped the trick"
    expect "$1" "trick rear_up: STOPPED after" "the trick stopped"
}

section_rear_up() {
    script <<< "$REAR_UP
end"
    twice 20 --remote --seed 3
    rear_up_stopped run/mind.log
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
    rear_up_stopped mind.log
    kilo --host "$F" runs | tee "flight_runs.txt"
    expect "flight_runs.txt" "2 runs this boot \(0 walks, 2 tricks\)" "the list: the stand, then the trick"
    expect "flight_runs.txt" "^2 +[0-9-]+ [0-9:]+ +trick +rear_up .* STOPPED" "the list: run 2, rear_up, STOPPED"
    kilo --host "$F" runs --fetch last --out "runs" | tee "flight_fetch.txt"
    expect "flight_fetch.txt" "trick 2: [0-9]+ bytes in [0-9.]+ s -> .*run-b1-[0-9]+s-trick-2\.krec" "fetch: the trick run written (the whole boot's name for it)"
    expect "flight_fetch.txt" "trick run 2: rear_up, mind" "the trick analysis"
    expect "flight_fetch.txt" "end +STOPPED" "the analysis: how it ended"
    expect "flight_fetch.txt" "^ +2  settle " "the analysis: keyframe 2, settle"
    KREC="$(ls runs/run-*-trick-2.krec)"
    kilo log trick "$KREC" --csv "trick1.csv" --json > "trick1.json"
    kilo --host "$F" record status | tee "flight_status.txt"
    expect "flight_status.txt" "flight recorder +boot" "record status"
    expect "flight_status.txt" "a power cut now loses [0-9]+ KB" "record status: what a power cut loses"
    kilo --host "$F" record fetch --last 1m --out "range" | tee "flight_range.txt"
    expect "flight_range.txt" "[0-9]+ bytes in [0-9.]+ s -> .*rec-[0-9-]+\.krec" "record fetch --last 1m"
    expect "flight_range.txt" "run +2 trick" "the range holds the trick run"
    KRANGE="$(ls range/rec-*.krec)"
    kilo record decode "$KRANGE" --csv "flight_range.csv" > /dev/null
    kilo record decode "$KRANGE" --log > "flight_range_log.txt"
    expect "flight_range_log.txt" "remote A1 \(0x42, rear up\)" "the decoded range: the remote's line for A1"
    kilo --host "$F" metrics | tee "flight_metrics.txt"
    expect "flight_metrics.txt" "^[a-z_]+: " "kilo metrics: group lines"
    kilo log --host "$F" --no-follow --save "logs" > "flight_log.txt"
    expect "flight_log.txt" "I remote A1 \(0x42, rear up\)" "kilo log --host: the session's key in the history"
    expect "flight_log.txt" "W trick rear_up: STOPPED after .*; OFF BALANCE" "kilo log --host: the trick's end in the history (a warning: off the model)"
    ls logs/kilo-*.log > /dev/null || { echo "FAILED: kilo log --save wrote nothing"; exit 1; }
    kilo --host "$F" record save | tee "flight_save.txt"
    expect "flight_save.txt" "saving now" "kilo record save: a save now"
    for _ in $(seq 1 60); do
        ls card/kilorec/*.krc > /dev/null 2>&1 && break
        sleep 0.25
    done
    ls card/kilorec/*.krc > /dev/null 2>&1 || { echo "FAILED: nothing saved to the card"; ls -lR "card"; exit 1; }
    "$PYTHON" - "trick1.json" "trick1.csv" "flight_range.csv" <<'EOF'
import csv, json, sys
a = json.load(open(sys.argv[1]))
rows = list(csv.DictReader(open(sys.argv[2])))
rng = list(csv.DictReader(open(sys.argv[3])))
def check(cond, what):
    if not cond:
        print(f"FAILED: the trick run: {what}\n{json.dumps(a, indent=1)[:3000]}"); sys.exit(1)
check(a["trick"] == "rear_up" and a["played"] and a["end"]["reason"] == "STOPPED", "rear_up, played, STOPPED by its guard")
check(a["has_prediction"] and len(a["keyframes"]) >= 10 and "look" in [k["name"] for k in a["keyframes"]], "the engine's keyframes with its prediction (path MARKs)")
check(all(k["reached"] for k in a["keyframes"][:3]) and not any(k["reached"] for k in a["keyframes"][4:]),
      "the keyframes up to the settle (where the path watch stops it) seen in the telemetry, none after it")
check(sum(1 for r in rows if r["mode"] == "STREAM") > 25, "the trick's stream in the CSV")  # stopped in up, about 3 s in
check(any(r["trick"] == "rear_up" for r in rng) and any(r["key"] for r in rng), "the decoded range: the trick, the key")
print(f"   kilo log trick: {len(a['keyframes'])} keyframes, {a['telemetry']} telemetry ticks, end {a['end']['reason']}, "
      f"error mean {a['error']['mean_deg']:+.1f} deg (the virtual body does not tip); range: {len(rng)} rows")
EOF
    play "wait 8"  # the REST that the laptop's hold ended with, and its save
    stop_mind
    mv mind.log mind1.log
    # The next boot on the same card: the first boot's run and log are there.
    serve_mind --remote --card card
    F="$H"
    play "until 10 /runs of earlier boots listed/"  # the card is scanned about 2 s into the boot
    kilo --host "$F" runs | tee "flight2_runs.txt"
    expect "flight2_runs.txt" "3 from earlier boots" "the next boot lists the first boot's runs (the stand, the trick, then the REST the laptop's hold ends with: the engine's move)"
    expect "flight2_runs.txt" "^b1:2 .*trick +rear_up .*card +STOPPED" "the first boot's trick, on the card"
    kilo log --host "$F" --previous > "flight2_prev.txt"
    head -3 "flight2_prev.txt"
    expect "flight2_prev.txt" "boot 1's log as saved on the SD card" "kilo log --previous"
    expect "flight2_prev.txt" "remote A1 \(0x42, rear up\)" "the previous boot's log: the key"
    # Everything saved, over the network (kilo fetch): boot 1 from the card with its log, boot 2 (this one) live.
    kilo --host "$F" fetch --out "netfetch" | tee "flight2_fetch.txt"
    expect "flight2_fetch.txt" "boot 1: [0-9]+ bytes, [0-9]+ blocks, 3 runs -> .*rec-card-b1\.krec$" "kilo fetch: boot 1 from the card"
    expect "flight2_fetch.txt" "boot 1: saved log -> .*kilo-card-b1\.log" "kilo fetch: boot 1's saved log"
    expect "flight2_fetch.txt" "boot 2: [0-9]+ bytes, .*rec-card-b2\.krec \(live" "kilo fetch: boot 2, live"
    kilo --host "$F" fetch --out "netfetch" > "flight2_fetch2.txt"
    expect "flight2_fetch2.txt" "already in .*, left as they are: boot 1$" "kilo fetch again: boot 1 left as it is"
    kilo --host "$F" status > "flight2_status.txt"
    expect "flight2_status.txt" "saved +this is boot 2; the card holds 1 earlier boots" "kilo status --host: the card's boots"
    expect "flight2_status.txt" "card +body.json: none" "kilo status --host: no body.json on this card"
    play "wait 8"
    stop_mind
    # The card in a laptop's reader: kilo card --status lists what was saved, --fetch copies it for the analysis.
    kilo card "card" --force-dir --force --status --lines 1000 > "card_status.txt" 2> /dev/null
    expect "card_status.txt" "boot 1: [0-9]+ block files, [0-9.]+ MB, a saved log" "kilo card --status: boot 1's files"
    expect "card_status.txt" "the last [0-9]+ lines of boot 2's saved log" "kilo card --status: the newest saved log"
    expect "card_status.txt" "card: 3 runs of earlier boots listed" "kilo card --status: the saved log's tail"
    kilo card "card" --force-dir --force --fetch --out "cardfetch" 2> /dev/null | tee "card_fetch.txt"
    expect "card_fetch.txt" "boot 1: [0-9]+ bytes, [0-9]+ blocks, 3 runs -> .*rec-card-b1\.krec" "kilo card --fetch: boot 1"
    CREC="$(ls cardfetch/run-b1-*-trick-2.krec)"
    kilo log trick "$CREC" > "card_trick.txt"
    expect "card_trick.txt" "trick run 2: rear_up, mind" "kilo log trick on the card's run"
    expect "cardfetch/kilo-card-b1.log" "remote A1 \(0x42, rear up\)" "kilo card --fetch: boot 1's saved log"
    # The same boot by card and by network: the same files, byte for byte (kilo.recordings).
    ls "cardfetch" | grep -E -- "-b1([-.])" | sort > "card_b1.txt"
    ls "netfetch" | grep -E -- "-b1([-.])" | sort > "net_b1.txt"
    cmp "card_b1.txt" "net_b1.txt" || { echo "FAILED: boot 1's files by card and by network differ"; diff "card_b1.txt" "net_b1.txt"; exit 1; }
    [ "$(wc -l < "card_b1.txt")" -ge 4 ] || { echo "FAILED: boot 1: too few files"; cat "card_b1.txt"; exit 1; }
    while read -r f; do cmp "cardfetch/$f" "netfetch/$f" || { echo "FAILED: $f differs by card and by network"; exit 1; }; done < "card_b1.txt"
    echo "   boot 1 by card and by network: $(wc -l < "card_b1.txt") files, the same bytes"
}

# Kilo measures himself: C5 twice on the Python virtual body's walking physics.
# Its centre of mass 4 mm behind the hand measurement (where the routine's sweeps were placed: the model's own
# correction is taken off) and 3 mm right, and its IMU 1.5 / -2 deg off; the routine runs in kilo-mind-host,
# kilo measure fetch downloads the run and fits it: the fit must find them.
section_self_measurement() {
    DCOM_X="$("$PYTHON" -c 'from kilo.planner.model import BodyModel; print(-4 - BodyModel().com_dx_mm)')"
    BODY=("$PYTHON" "$HERE/tests/measure_body.py" --dcom "$DCOM_X" -3 0 --imu 1.5 -2)
    MEAS=measure
    serve_mind --remote --seed 3
    play "wait 0.5
ir 0x90      # C5: the calibration posture
wait 2.5
ir 0x90      # C5 again: the mind stands him, then the self-measurement
until 190 /measure: (done|stopped|.*off the model|tilted|the body)/
wait 3       # the run's post-roll"
    kilo --host "$H" runs > measure_runs.txt
    kilo --host "$H" measure fetch --out "$MEAS" 2>&1 | tee measure_fit.txt
    stop_mind
    grep -E "remote C5|measure" mind.log | sed 's/^/   /' | head -12
    expect mind.log "remote C5 \(0x90, calibration posture\): standing, measuring \(about 2 minutes; any key stops it\)" "C5 twice started it"
    expect mind.log "measure: done \([0-9]+ ticks, [0-9]+ s, 8 tips\)" "it ran to its end, every sweep tipped"
    expect "measure_runs.txt" "self-measurement \(C5 twice\)" "kilo runs lists it"
    expect "measure_fit.txt" "measure [0-9]+: [0-9]+ bytes in [0-9.]+ s -> .*run-[0-9-]+-measure-[0-9]+\.krec" "fetched (the run after the engine's move up to STAND)"
    expect "measure_fit.txt" "^com_x +mm" "the fit's table"
    "$PYTHON" - "$(ls "$MEAS"/run-*-measure-*.fit.json)" "$DCOM_X" <<'EOF'
import json, sys
d = json.load(open(sys.argv[1]))
dx = float(sys.argv[2])
p = {k: v["value"] for k, v in d["parameters"].items()}
sd = {k: v["sd"] for k, v in d["parameters"].items()}
model = {k: v["model"] for k, v in d["parameters"].items()}
def check(cond, what):
    if not cond:
        print(f"FAILED: the fit of the virtual body's run: {what}\n{json.dumps(d, indent=1)[:2500]}"); sys.exit(1)
check(sum(1 for c in d["crossings"] if c["measured_x"] is not None) == 8, "a crossing from every sweep")
check(abs(p["imu_pitch"] - 1.5) < 0.2 and abs(p["imu_roll"] + 2.0) < 0.2, "the IMU offsets")
check(abs(p["com_x"] - (model["com_x"] + dx)) < 1.5 and abs(p["com_y"] + 3) < 1.0, "the centre of mass")
check(p["sag"] < 0.5, "no sag (rigid legs)")
check(40 < p["lag_ms"] < 75 and 50 < p["tau_ms"] < 110, "the servo response")
print(f"   fit: imu {p['imu_pitch']:+.2f} {p['imu_roll']:+.2f} deg (1.5, -2), com_x {p['com_x']:.2f} mm "
      f"({model['com_x'] + dx:.2f}), com_y {p['com_y']:+.2f} (-3), com_z {p['com_z']:+.1f} +- {sd['com_z']:.1f} "
      f"({model['com_z']:+.1f}), lag {p['lag_ms']:.0f} ms, tau {p['tau_ms']:.0f} ms, sag {p['sag']:.2f}")
EOF
    # kilo model fit reads the same recording through the model's segments (kilo.measure.score, calib): the run the
    # kernel recorded must be a "measure" segment there too (the kernel's TRICK run was skipped, "no
    # self-calibration run").
    PYTHONPATH="$REPO/mind" "$PYTHON" - "$(ls "$MEAS"/run-*-measure-*.krec)" <<'EOF'
import sys
from kilo.measure import calib, score
segs = [s for s in score.load_segments(sys.argv[1:]) if s.what == "measure"]
if len(segs) != 1 or segs[0].n < 4000 or len(segs[0].feet) < 4000:
    print(f"FAILED: kilo model fit's segments of the kernel's self-measurement: {[(s.what, s.n) for s in segs]}")
    sys.exit(1)
found, _ = calib.from_recordings(sys.argv[1:])
if len(found) != 1:
    print(f"FAILED: kilo model fit finds {len(found)} self-calibration runs in the kernel's recording")
    sys.exit(1)
print(f"   kilo model fit sees it: one measure segment, {segs[0].n} ticks, {len(segs[0].feet)} with feet")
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
f = json.load(open(sys.argv[1]))
assert [(x["name"], x["address"], x["port"], x["build"]) for x in f] == [("kilo.local", "192.168.88.9", 5300, "2d7789e1")], f
print(f"   kilo find: {f[0]['name']} {f[0]['address']} port {f[0]['port']} build {f[0]['build']} ({f[0]['via']})")
EOF
}

section_bench() { make -s -C "$HERE" bench; }

# ---- run them ----------------------------------------------------------------------------------------------------

# Longest first, so that none is left alone at the end.
SECTIONS=(self_measurement flight_recorder walk_recordings laptop_params laptop_calibration laptop_drive
          laptop_camera laptop_sound laptop_refused laptop_status laptop_reboot sight update_kernel update_all
          card_route card_fresh flash flash_no_bootloader realtime righting remote_keys trot_long_swing
          behaviour_idle behaviour_reacts intents rear_up body_defaulted walk_demo find_by_name generated)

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
