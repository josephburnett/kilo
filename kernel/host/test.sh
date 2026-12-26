#!/usr/bin/env bash
# Every check of the mind core on the Linux host:
#   1. the C++ unit tests (sanitizers): formatter, framing vectors, names, link state machine,
#      the engine (step clock and solver), the walker; and the laptop's reader on the recordings
#      test_record makes (mind/tests/test_logs_events.py);
#   2. the engine's cost per tick on this machine;
#   3. the freestanding build (no libc or libstdc++ beyond memcpy/memset/memcmp, libm's
#      float sinf cosf sincosf tanf atanf atan2f);
#   4. kilo-mind-host against the virtual body (the real body core on a pty), and
#      against a silent pty and a protocol-1 fake body; kilo --host (status, monitor, posture, cal, param,
#      log, kilo reboot: exit 3, kilo update into --card DIR: exit 3 and the
#      card's files checked), all over the Noise channel with a throwaway key (kilo key init),
#      and refused: a key the mind does not know, no key file, a plaintext frame;
#      walk-demo trotting the virtual body;
#   5. body flashing: kilo flash --host through kilo-mind-host to a fake optiboot
#      (tests/fake_optiboot.py), a refused CRC, a sync timeout, and kilo flash --sd; the card
#      route: kilo card writes a directory standing for the SD card, kilo-mind-host --card flashes
#      its body.bin at start (a good flash, the same build, a failed one not retried, one try after a
#      card write), kilo card --status reads body-result.txt, and kilo card --fetch the flight recorder's
#      saved files; a fresh card written from the repository alone boots as an old one does, boot
#      count included.

#   5. The generated personality table and the perception and behaviour golden
#      vectors up to date with the Python reference in mind/kilo (their unit tests run in 1.); IR keys, the
#      behaviour runner and perception against the virtual body (vbody.core --control).
#   6. Intents: the generated tables and vectors up to date; kilo-mind-host
#      against the virtual body: B6 from LIMP and A7 are the model's moves, a fall onto his side is
#      seen by the state estimate and waited out (the body's fall reflex), then he stands.
#
#   kernel/host/test.sh
#   PYTHON=/path/to/python   interpreter with the mind's dependencies (default: this checkout's
#                            .venv/bin/python, else ~/OpenCat/.venv/bin/python). The kilo package is
#                            always this checkout's mind/ (PYTHONPATH), also in a git worktree, whose
#                            interpreter is another checkout's.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd "$HERE/../.." && pwd)"
if [ -z "${PYTHON:-}" ]; then
    PYTHON="$REPO/.venv/bin/python"
    [ -x "$PYTHON" ] || PYTHON="$HOME/OpenCat/.venv/bin/python"
fi
export PYTHONPATH="$REPO/mind${PYTHONPATH:+:$PYTHONPATH}"
HOST="$HERE/build/kilo-mind-host"
OUT="$HERE/build/integration"
mkdir -p "$OUT"
JOBS="$(nproc 2>/dev/null || echo 2)"
PROTO="$(sed -n 's/^#define KILO_PROTO_MAJOR \([0-9]*\)u$/\1/p' "$REPO/kernel/mind/proto/kilo_protocol.h")"
[ -n "$PROTO" ] || { echo "FAILED: no KILO_PROTO_MAJOR in kernel/mind/proto/kilo_protocol.h"; exit 1; }
VBODY_BUILD=45524f43  # the virtual body's HELLO.fw_build (kilo.vbody.core CORE_BUILD, "CORE")

# The Pi kernel's Makefile must track headers (-MMD on its C++ rule): without it an incremental build keeps
# objects compiled against old class layouts, which is the kernel that stood unasked on Kilo.
echo "== the Pi kernel's Makefile tracks header dependencies"
grep -Eq '^\s*@\$\(CPP\) \$\(CPPFLAGS\) -MMD -MP -c -o \$@ \$<' "$REPO/kernel/Makefile" \
    || { echo "FAILED: kernel/Makefile's %.cpp rule has no -MMD -MP: incremental Pi builds would go stale"; exit 1; }

echo "== vendored protocol copies up to date"
python3 "$REPO/protocol/vendor.py" --check

echo "== build"
make -s -C "$HERE" -j"$JOBS" all

echo "== unit tests"
# test_record writes the recordings it makes to $KILO_RECORD_OUT: the laptop's reader is checked on them next
rm -rf "$OUT/records" && mkdir -p "$OUT/records"
KILO_RECORD_OUT="$OUT/records" make -s -C "$HERE" -j"$JOBS" check

echo "== the laptop reads the mind's typed records (kilo.logs.events, the watch against its samples)"
KILO_RECORD_OUT="$OUT/records" "$PYTHON" -m pytest -q -p no:cacheprovider "$REPO/mind/tests/test_logs_events.py"

echo "== engine cost per tick"
make -s -C "$HERE" -j"$JOBS" bench

echo "== freestanding core"
make -s -C "$HERE" freestanding

# vectors_current <name>: tests/gen_<name>_vectors.py prints tests/<name>_vectors.txt as committed
vectors_current() {
    "$PYTHON" "$HERE/tests/gen_$1_vectors.py" | cmp -s - "$HERE/tests/$1_vectors.txt" ||
        { echo "FAILED: stale; run: $PYTHON kernel/host/tests/gen_$1_vectors.py > kernel/host/tests/$1_vectors.txt"; exit 1; }
}

echo "== Noise vectors up to date (noiseprotocol, the published cacophony and snow vectors)"
vectors_current noise

# Start a body that prints its pty; sets BODY_PID and PTY.
start_body() {
    local log="$1"; shift
    "$@" > "$log" 2>&1 &
    BODY_PID=$!
    PTY=""
    for _ in $(seq 1 150); do
        PTY="$(grep -o '/dev/pts/[0-9]*' "$log" | head -1 || true)"
        [ -n "$PTY" ] && return 0
        kill -0 "$BODY_PID" 2>/dev/null || break
        sleep 0.2
    done
    echo "body did not start:"; cat "$log"; return 1
}

stop_body() {
    kill "$BODY_PID" 2>/dev/null || true
    wait "$BODY_PID" 2>/dev/null || true
}

expect() {  # expect <log> <grep -E pattern> <what>
    if ! grep -Eq "$2" "$1"; then
        echo "FAILED: $3 (no /$2/ in $1):"; cat "$1"; exit 1
    fi
}

run_host() {  # run_host <log> <args...>: kilo-mind-host against the body start_body started, to its end; status
    local log="$1"; shift
    trap stop_body EXIT
    set +e
    "$HOST" --port "$PTY" "$@" 2> "$log"
    status=$?
    set -e
    stop_body
    trap - EXIT
}
run_mind() {  # run_mind <log> <args...>: kilo-mind-host in the background, MIND_PID
    local log="$1"; shift
    "$HOST" --port "$PTY" "$@" 2> "$log" &
    MIND_PID=$!
}
wait_mind() {  # wait_mind <log>: it must exit 0
    wait "$MIND_PID" || { echo "FAILED: kilo-mind-host exit status $?"; cat "$1"; exit 1; }
}
wait_listening() {  # wait_listening <log>: PORT, the port kilo-mind-host --listen printed in log (5 s)
    PORT=""
    for _ in $(seq 1 50); do
        PORT="$(grep -o 'listening on port [0-9]*' "$1" | grep -o '[0-9]*$' || true)"
        [ -n "$PORT" ] && return 0
        sleep 0.1
    done
    echo "FAILED: kilo-mind-host did not listen"; cat "$1"; exit 1
}

echo "== integration: kilo-mind-host against the virtual body (python -m kilo.vbody.core)"
start_body "$OUT/vbody.log" "$PYTHON" -u -m kilo.vbody.core
run_host "$OUT/host.log" --duration 3
cat "$OUT/host.log"
[ "$status" -eq 0 ] || { echo "FAILED: exit status $status"; exit 1; }
expect "$OUT/host.log" "HELLO proto $PROTO\.[0-9]+ build $VBODY_BUILD reset [A-Z_]+ config OK" "HELLO with protocol major $PROTO"
expect "$OUT/host.log" "link: telemetry [1-9][0-9]*/s" "telemetry received"
expect "$OUT/host.log" "body STATS: uptime" "a STATS_REQ answered"
if grep -Eq "decode errors [1-9]" "$OUT/host.log"; then echo "FAILED: decode errors"; exit 1; fi

echo "== integration: the virtual body with its config defaulted (--config-state 2)"
start_body "$OUT/vbody_defaulted.log" "$PYTHON" -u -m kilo.vbody.core --config-state 2
run_host "$OUT/host_defaulted.log" --duration 1
[ "$status" -eq 0 ] || { cat "$OUT/host_defaulted.log"; echo "FAILED: exit status $status"; exit 1; }
expect "$OUT/host_defaulted.log" "HELLO proto $PROTO\.[0-9]+ .* config DEFAULTED" "HELLO config_state DEFAULTED"
expect "$OUT/host_defaulted.log" "event CONFIG_DEFAULTED" "EVENT CONFIG_DEFAULTED"

echo "== integration: a silent pty (no body) -> exit 1, no HELLO"
start_body "$OUT/silent.log" python3 -u "$HERE/tests/fake_body.py" --silent
run_host "$OUT/host_silent.log" --duration 1
[ "$status" -eq 1 ] || { cat "$OUT/host_silent.log"; echo "FAILED: exit status $status, want 1"; exit 1; }
expect "$OUT/host_silent.log" "no HELLO from the body" "the no-HELLO error"

echo "== integration: a protocol-1 body -> exit 2, refusing to drive"
start_body "$OUT/proto1.log" python3 -u "$HERE/tests/fake_body.py" --proto-major 1
run_host "$OUT/host_proto1.log" --duration 2
[ "$status" -eq 2 ] || { cat "$OUT/host_proto1.log"; echo "FAILED: exit status $status, want 2"; exit 1; }
expect "$OUT/host_proto1.log" "protocol major 1 != expected $PROTO: refusing to drive; flash the body" "the refusal"

# ---- the laptop interface: kilo --host against kilo-mind-host --listen ----
# The CLI and vbody come from this checkout's mind/ (PYTHONPATH), not the venv's editable install.
echo "== integration: kilo --host against kilo-mind-host --listen and the virtual body"
KPY() { PYTHONPATH="$REPO/mind${PYTHONPATH:+:$PYTHONPATH}" "$PYTHON" "$@"; }
# A throwaway key for this run (never the user's ~/.config/kilo/host_key): kilo key init makes
# it, kilo key show gives the line kilo-mind-host --authorized-keys reads, as the kernel build does.
KEYDIR="$OUT/keys"
rm -rf "$KEYDIR" "$KEYDIR.line"
KPY -m kilo.cli --key "$KEYDIR/host_key" key init --name test@kernel-host 2> "$OUT/key_init.txt" > "$KEYDIR.line"
expect "$OUT/key_init.txt" "host_key made; fingerprint [0-9a-f]{16}" "kilo key init made the key"
[ "$(stat -c %a "$KEYDIR/host_key")" = 600 ] && [ "$(stat -c %a "$KEYDIR")" = 700 ] \
    || { echo "FAILED: the key's modes"; ls -la "$KEYDIR"; exit 1; }
KPY -m kilo.cli --key "$KEYDIR/host_key" key show 2> /dev/null > "$KEYDIR/authorized_keys"
cmp -s "$KEYDIR.line" "$KEYDIR/authorized_keys" || { echo "FAILED: key init and key show differ"; exit 1; }
export KILO_HOST_KEY="$KEYDIR/host_key"
KEYS="$KEYDIR/authorized_keys"
start_body "$OUT/vbody_host.log" env PYTHONPATH="$REPO/mind" "$PYTHON" -u -m kilo.vbody.core
run_mind "$OUT/host_listen.log" --authorized-keys "$KEYS" --listen 127.0.0.1:0 --camera
stop_all() { kill "$MIND_PID" 2>/dev/null || true; wait "$MIND_PID" 2>/dev/null || true; stop_body; }
trap stop_all EXIT
wait_listening "$OUT/host_listen.log"; HPORT="$PORT"
H="127.0.0.1:$HPORT"
echo "   mind on $H"
sleep 1  # HELLO and the first telemetry

KPY -m kilo.cli --host "$H" status > "$OUT/cli_status.txt"
cat "$OUT/cli_status.txt"
expect "$OUT/cli_status.txt" "firmware +proto $PROTO\.[0-9]+ +build $VBODY_BUILD" "status: the body's HELLO over --host"
expect "$OUT/cli_status.txt" "link +connected=True alive=True" "status: the link alive"
KPY -m kilo.cli status --host "$H" --json > "$OUT/cli_status.json"
expect "$OUT/cli_status.json" '"mind_build": "[0-9a-f]{8}"' "status --json: the mind build"
expect "$OUT/cli_status.txt" "^guard +on +zone (green|blue|red)" "status: the distance guard's line"
KPY -m kilo.cli guard off --host "$H" > "$OUT/cli_guard_off.txt"
KPY -m kilo.cli guard --host "$H" --json > "$OUT/cli_guard.json"
KPY -m kilo.cli guard on --host "$H" > "$OUT/cli_guard_on.txt"
expect "$OUT/cli_guard_off.txt" "^guard +OFF" "kilo guard off --host"
expect "$OUT/cli_guard.json" '"enabled": 0' "kilo guard --json: still off"
expect "$OUT/cli_guard_on.txt" "^guard +on" "kilo guard on --host"
expect "$OUT/host_listen.log" "distance guard off" "the mind logs the guard switched"
# Kilo's camera: kilo-mind-host --camera sends a generated test pattern (pattern_camera.h). The pictures go to a
# throwaway folder outside the repository.
CAMDIR="$(mktemp -d)"
KPY -m kilo.cli camera --host "$H" > "$OUT/cli_camera.txt"
expect "$OUT/cli_camera.txt" "^camera +capturing  sensor id 0x5647  640x480 GBRG10P at 15/s" "kilo camera status"
expect "$OUT/host_listen.log" "camera: the first frame at [0-9.]+ s, [0-9]+ ms after its start: 640x480" "the mind's line for the first frame"
KPY -m kilo.cli camera snap --host "$H" -o "$CAMDIR/snap.png" > "$OUT/cli_camera_snap.txt"
expect "$OUT/cli_camera_snap.txt" "snap.png  640x480  seq [0-9]+, at [0-9.]+ s" "kilo camera snap"
KPY -m kilo.cli camera stream --host "$H" --for 3 --dir "$CAMDIR/stream" > "$OUT/cli_camera_stream.txt"
sed 's/^/   /' "$OUT/cli_camera_stream.txt"
expect "$OUT/cli_camera_stream.txt" "[0-9]+ frames in [0-9.]+ s: [0-9.]+ frames/s, [0-9]+ kB/s" "kilo camera stream: the rate"
KPY "$HERE/tests/check_pictures.py" "$CAMDIR" || { echo "FAILED: the pictures are not the test pattern"; exit 1; }
rm -rf "$CAMDIR"

# Kilo's sounds: kilo-mind-host has kernel/sounds/*.wav packed as the kernel has
# (none is fine: every play request is then a counted no-op), "played" into a buffer by the clock.
# KILO_SOUNDS_DIR=DIR kernel/host/test.sh: another directory (the Makefile packs the same).
NSOUNDS="$( (find "${KILO_SOUNDS_DIR:-$REPO/kernel/sounds}" -maxdepth 1 -iname '*.wav' 2>/dev/null || true) | wc -l)"
expect "$OUT/cli_status.txt" "^sound +on +volume 70 +$NSOUNDS sounds in the image" "status: the sound line"
expect "$OUT/host_listen.log" "sound: (no sounds in this image|$NSOUNDS sounds \([0-9.]+ s\) in the image, on, volume 70)" \
    "the mind's sound line at start"
KPY -m kilo.cli sound list --host "$H" --json > "$OUT/cli_sound_list.json"
"$PYTHON" -c "import json,sys; d=json.load(open(sys.argv[1])); sys.exit(0 if len(d) == int(sys.argv[2]) else 1)" \
    "$OUT/cli_sound_list.json" "$NSOUNDS" || { echo "FAILED: kilo sound list: not $NSOUNDS sounds"; cat "$OUT/cli_sound_list.json"; exit 1; }
KPY -m kilo.cli sound volume 40 --host "$H" > "$OUT/cli_sound_volume.txt"
KPY -m kilo.cli sound off --host "$H" > "$OUT/cli_sound_off.txt"
KPY -m kilo.cli sound play meow --host "$H" > "$OUT/cli_sound_play_off.txt" && { echo "FAILED: a play while off is no success"; exit 1; } || true
KPY -m kilo.cli sound on --host "$H" > "$OUT/cli_sound_on.txt"
KPY -m kilo.cli sound play no_such_sound --host "$H" > "$OUT/cli_sound_play_bad.txt" && { echo "FAILED: an unknown sound is no success"; exit 1; } || true
KPY -m kilo.cli sound --host "$H" --json > "$OUT/cli_sound.json"
expect "$OUT/cli_sound_volume.txt" "^sound +on +volume 40 " "kilo sound volume 40"
expect "$OUT/cli_sound_off.txt" "^sound +OFF +volume 40 " "kilo sound off"
expect "$OUT/cli_sound_play_off.txt" "meow: (sounds are off|this image has no sounds)" "kilo sound play while off"
expect "$OUT/cli_sound_play_bad.txt" "no_such_sound: (no such sound in the image|this image has no sounds)" \
    "kilo sound play an unknown name"
expect "$OUT/cli_sound.json" '"volume": 40' "kilo sound --json: the volume kept"
expect "$OUT/host_listen.log" "host: client [0-9]+: sound off" "the mind logs sound switched off"
if [ "$NSOUNDS" -gt 0 ]; then
    FIRST="$("$PYTHON" -c "import json,sys; print(json.load(open(sys.argv[1]))[0]['name'])" "$OUT/cli_sound_list.json")"
    KPY -m kilo.cli sound play "$FIRST" --host "$H" > "$OUT/cli_sound_play.txt"
    expect "$OUT/cli_sound_play.txt" "$FIRST: queued" "kilo sound play $FIRST"
    sleep 0.3
    expect "$OUT/host_listen.log" "sound play name=$FIRST asked=$FIRST why=host:[0-9]+ volume=40" "the mind played $FIRST"
fi
KPY -m kilo.cli sound volume 70 --host "$H" > /dev/null
expect "$OUT/host_listen.log" "noise: client [0-9]+: handshake with key [0-9a-f]{16} \(test@kernel-host\) in [0-9]+\.[0-9] ms, slowest step [0-9]+ us" \
    "the mind's handshake line"
grep -o "noise: client [0-9]*: handshake .*" "$OUT/host_listen.log" | head -1 | sed 's/^/   /'

echo "== integration: refused over --host (an unknown key, no key file, a key others can read, a plaintext frame)"
KPY -m kilo.cli --key "$KEYDIR/stranger_key" key init --name stranger 2> /dev/null > /dev/null
set +e
KPY -m kilo.cli --key "$KEYDIR/stranger_key" --host "$H" status > "$OUT/cli_stranger.txt" 2>&1
s1=$?
KPY -m kilo.cli --key "$KEYDIR/no_such_key" --host "$H" status > "$OUT/cli_nokey.txt" 2>&1
s2=$?
chmod 644 "$KEYDIR/stranger_key"
KPY -m kilo.cli --key "$KEYDIR/stranger_key" --host "$H" status > "$OUT/cli_unsafe.txt" 2>&1
s3=$?
set -e
sed 's/^/   /' "$OUT/cli_stranger.txt" "$OUT/cli_nokey.txt" "$OUT/cli_unsafe.txt"
[ "$s1" -eq 1 ] && [ "$s2" -eq 1 ] && [ "$s3" -eq 1 ] || { echo "FAILED: refusals exit $s1 $s2 $s3, want 1"; exit 1; }
expect "$OUT/cli_stranger.txt" "the mind does not know this laptop's key \([0-9a-f]{16}, .*stranger_key\)\. Add .kilo key show.'s line to kernel/keys/authorized_keys" \
    "an unknown key: what to do"
expect "$OUT/cli_nokey.txt" "no host key at .*no_such_key: create one with .kilo key init." "no key file: kilo key init"
expect "$OUT/cli_unsafe.txt" "can be read by others \(mode 0644\).*chmod 600" "a key file others can read"
expect "$OUT/host_listen.log" "host: client [0-9]+: key [0-9a-f]{16} is not authorized" "the mind's refusal"
KPY "$HERE/tests/plaintext_client.py" "$H" | tee "$OUT/plaintext.txt"
expect "$OUT/plaintext.txt" "the connection closed, nothing answered" "a plaintext frame: closed, unanswered"
expect "$OUT/host_listen.log" "closed: no host channel hello \(a plaintext or version 1 client\?\), unanswered" \
    "the mind's log of the plaintext frame"

KPY -m kilo.cli --host "$H" monitor --json --rate 10 --duration 2 > "$OUT/cli_monitor.jsonl"
n="$(grep -c '"mode": "' "$OUT/cli_monitor.jsonl" || true)"
echo "   monitor: $n telemetry records in 2 s at 10 Hz"
[ "$n" -ge 15 ] || { echo "FAILED: monitor over --host: $n records"; cat "$OUT/cli_monitor.jsonl"; exit 1; }

KPY -m kilo.cli --host "$H" posture stand --for 1 > "$OUT/cli_posture.txt"
expect "$OUT/cli_posture.txt" "holding stand" "posture stand over --host"
expect "$OUT/cli_posture.txt" "released" "posture: control released at the end"
expect "$OUT/host_listen.log" "host: client [0-9]+: posture 3" "the mind latched STAND"

# Calibration over --host: the mind relays CAL to the real body core.
KPY -m kilo.cli cal show --host "$H" > "$OUT/cli_cal_show.txt"
expect "$OUT/cli_cal_show.txt" "^10 rb_shoulder +[+-][0-9]+\.[0-9]{2} +[+-][0-9]+\.[0-9] \.\. +[+-][0-9]+\.[0-9]" \
    "cal show over --host: joint 10's offset and reach"
if KPY -m kilo.cli cal nudge 10 2 --host "$H" > "$OUT/cli_cal_refused.txt" 2>&1; then
    echo "FAILED: cal nudge without control or the calibration posture"; exit 1
fi
expect "$OUT/cli_cal_refused.txt" "take control, or hold the calibration posture" "cal nudge refused with nothing held"
KPY -m kilo.cli --host "$H" posture calib --for 8 > "$OUT/cli_calib.txt" &
CALIB_PID=$!
sleep 1.5
KPY -m kilo.cli cal set 10 16 --host "$H" > "$OUT/cli_cal_set.txt"
expect "$OUT/cli_cal_set.txt" "joint 10 \(right hind upper leg\): offset [+-][0-9.]+ -> \+16\.00 deg" "cal set over --host"
KPY -m kilo.cli cal nudge 10 -2.5 --host "$H" > "$OUT/cli_cal_nudge.txt"
expect "$OUT/cli_cal_nudge.txt" "offset \+16\.00 -> \+13\.50 deg" "cal nudge over --host, from a second client"
expect "$OUT/cli_cal_nudge.txt" "reaches -80\.0 \.\. \+95\.6" "cal nudge: the joint's new reach"
if KPY -m kilo.cli cal nudge 10 12 --host "$H" > "$OUT/cli_cal_far.txt" 2>&1; then
    echo "FAILED: cal nudge past +25"; exit 1
fi
expect "$OUT/cli_cal_far.txt" "outside the body's offset range -25 \.\. \+25 deg \(now \+13\.50; a nudge of at most \+11\.50 fits\)" \
    "cal nudge past the range: refused, with the range"
KPY -m kilo.cli cal save --host "$H" > "$OUT/cli_cal_save.txt"
expect "$OUT/cli_cal_save.txt" "saved to the body's EEPROM" "cal save over --host (EEPROM_SAVED)"
wait "$CALIB_PID"
expect "$OUT/cli_calib.txt" "holding calib" "the calibration posture held over --host"
expect "$OUT/host_listen.log" "host: client [0-9]+: calibration joint 10 offset \+13\.50 deg" "the mind's log of the nudge"
expect "$OUT/host_listen.log" "host: calibration saved \(EEPROM_SAVED\)" "the mind's log of the save"

# Live params over --host: the mind relays PARAM_GET / PARAM_SET to the real body core.
KPY -m kilo.cli param --host "$H" > "$OUT/cli_param_list.txt"
expect "$OUT/cli_param_list.txt" "^  WD_STOP_MS +500 ms +default 500 +range 100\.\.5000$" "param list over --host"
expect "$OUT/cli_param_list.txt" "^  LEG_L1_MM +45 mm +default 45 +range 20\.\.120  model$" "param list: a model param"
KPY -m kilo.cli param set WD_STOP_MS 600 --host "$H" > "$OUT/cli_param_set.txt"
expect "$OUT/cli_param_set.txt" "^WD_STOP_MS 500 -> 600 \(the body's RAM" "param set over --host"
expect "$OUT/cli_param_set.txt" "^\* WD_STOP_MS +600 ms" "param set: the body's value read back"
if KPY -m kilo.cli param set WD_STOP_MS 50 --host "$H" > "$OUT/cli_param_far.txt" 2>&1; then
    echo "FAILED: param set outside the spec's range"; exit 1
fi
expect "$OUT/cli_param_far.txt" "the body refused: WD_STOP_MS is 100\.\.5000 ms" "param set out of range: the body's refusal"
KPY -m kilo.cli param set wd_stop_ms 500 --save --host "$H" > "$OUT/cli_param_save.txt"
expect "$OUT/cli_param_save.txt" "^WD_STOP_MS 600 -> 500 \(saved to the body's EEPROM\)" "param set --save (EEPROM_SAVED)"
expect "$OUT/host_listen.log" "host: param WD_STOP_MS \(id 0\) 500 -> 600 ms, RAM only" "the mind's log of the set"
expect "$OUT/host_listen.log" "host: param set WD_STOP_MS \(id 0\) failed: the body refused" "the mind's log of the refusal"
expect "$OUT/host_listen.log" "host: param WD_STOP_MS \(id 0\) 600 -> 500 ms, saved to the EEPROM" "the mind's log of the save"


KPY -m kilo.cli log --host "$H" --lines 30 --duration 1 > "$OUT/cli_log.txt"
expect "$OUT/cli_log.txt" "[0-9]+\.[0-9]{3} I host: client [0-9]+ gave up control \(released\): REST latched" \
    "log tail over --host: the history"
expect "$OUT/cli_log.txt" "I link: telemetry [1-9]" "log tail over --host: a live stats line"

# Controller loss -> REST, seen in the body's telemetry by an observer: hold LIMP
# (mode LIMP), kill -9 the holder (its socket closes), and the mind latches REST
# (mode IDLE, servos powered).
KPY -m kilo.cli --host "$H" monitor --json --rate 20 --duration 4 > "$OUT/cli_watch.jsonl" &
WATCH_PID=$!
sleep 0.3
# (env, not KPY: $! must be python itself, not a subshell running it)
env PYTHONPATH="$REPO/mind" "$PYTHON" -m kilo.cli --host "$H" posture limp > "$OUT/cli_limp.txt" 2>&1 &
LIMP_PID=$!
sleep 1.5
kill -9 "$LIMP_PID"
wait "$LIMP_PID" 2>/dev/null || true
wait "$WATCH_PID"
KPY - "$OUT/cli_watch.jsonl" <<'EOF'
import json, sys
modes = [json.loads(x)["mode"] for x in open(sys.argv[1])]
first_limp = modes.index("LIMP") if "LIMP" in modes else None
assert first_limp is not None, f"never LIMP: {modes}"
after = modes[first_limp:]
assert "IDLE" in after, f"no REST (IDLE) after the controller died: {modes}"
print(f"   controller killed: modes {modes[0]} -> LIMP x{after.count('LIMP')} -> IDLE (REST)")
EOF
expect "$OUT/host_listen.log" "host: client [0-9]+ gave up control \(closed\): REST latched" "REST on the controller's loss"

kill -INT "$MIND_PID"
wait "$MIND_PID" || { echo "FAILED: kilo-mind-host exit status $?"; cat "$OUT/host_listen.log"; exit 1; }
stop_body
trap - EXIT
if grep -Eq "decode errors [1-9]" "$OUT/host_listen.log"; then echo "FAILED: decode errors"; exit 1; fi

# REBOOT: kilo reboot --host takes control, the mind answers OK, latches REST
# and kilo-mind-host exits with status 3 (the Circle kernel reboots the Pi there).
echo "== integration: kilo reboot --host (kilo-mind-host exits 3)"
start_body "$OUT/vbody_reboot.log" env PYTHONPATH="$REPO/mind" "$PYTHON" -u -m kilo.vbody.core
run_mind "$OUT/host_reboot.log" --authorized-keys "$KEYS" --listen 127.0.0.1:0
trap stop_all EXIT
wait_listening "$OUT/host_reboot.log"; HPORT="$PORT"
sleep 1  # HELLO
KPY -m kilo.cli reboot --host "127.0.0.1:$HPORT" > "$OUT/cli_reboot.txt" 2>&1 \
    || { echo "FAILED: kilo reboot --host exit $?"; cat "$OUT/cli_reboot.txt" "$OUT/host_reboot.log"; exit 1; }
cat "$OUT/cli_reboot.txt"
set +e
wait "$MIND_PID"
status=$?
set -e
stop_body
trap - EXIT
[ "$status" -eq 3 ] || { echo "FAILED: kilo-mind-host exit status $status, not 3"; cat "$OUT/host_reboot.log"; exit 1; }
echo "   kilo-mind-host exit status $status"
expect "$OUT/cli_reboot.txt" "rebooting" "the CLI: OK, then the connection closed"
expect "$OUT/host_reboot.log" "host: client [0-9]+ asked for a reboot \(REST latched\)" "REST before the reboot"
expect "$OUT/host_reboot.log" "REBOOT from the laptop: exiting with status 3" "the host program's line"

# Kernel update: kilo update --host --no-body writes a fake kernel (with the marker) into
# kilo-mind-host --card DIR, which stands for the SD card. The mind installs it
# (kernel7.img the new one, no previous kernel kept) and exits 3 as for
# REBOOT; the CLI waits for the mind to come back (restarted here on the same
# port, without --card) and prints its build. Before that, an image without
# the marker is refused by the CLI and by the mind, and the card is unchanged.
echo "== integration: kilo update --host into kilo-mind-host --card (exits 3, back on the same port)"
UP="$OUT/update"
rm -rf "$UP"
mkdir -p "$UP/card"
printf 'OLD KERNEL\n' > "$UP/card/kernel7.img"
printf 'STALE\n' > "$UP/card/kernel7.old"
cp "$REPO/kernel/boot/config.txt" "$UP/card/config.txt"
KPY - "$UP" <<'EOF'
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
start_body "$OUT/vbody_update.log" env PYTHONPATH="$REPO/mind" "$PYTHON" -u -m kilo.vbody.core
run_mind "$UP/mind.log" --authorized-keys "$KEYS" --listen 127.0.0.1:0 --card "$UP/card"
trap stop_all EXIT
wait_listening "$UP/mind.log"; HPORT="$PORT"
H="127.0.0.1:$HPORT"
sleep 1  # HELLO
set +e
KPY -m kilo.cli update --host "$H" --no-body --kernel "$UP/loader.img" > "$UP/cli_loader.txt" 2>&1
s1=$?
set -e
[ "$s1" -eq 1 ] || { echo "FAILED: kilo update of an image without the marker: exit $s1"; cat "$UP/cli_loader.txt"; exit 1; }
expect "$UP/cli_loader.txt" "has no KILO-MIND-KERNEL-1: it is not the mind kernel" "the CLI's own marker check"
set +e
KPY -m kilo.cli update --host "$H" --no-body --kernel "$UP/nokey.img" > "$UP/cli_nokey.txt" 2>&1
s1=$?
set -e
[ "$s1" -eq 1 ] || { echo "FAILED: kilo update of a kernel without this laptop's key: exit $s1"; cat "$UP/cli_nokey.txt"; exit 1; }
expect "$UP/cli_nokey.txt" "does not have this laptop's key \([0-9a-f]{16}\) built in" "the CLI's key check"
KPY - "$H" "$UP/loader.img" <<'EOF' | tee "$UP/loader_mind.txt"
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
[ "$(cat "$UP/card/kernel7.img")" = "OLD KERNEL" ] && [ ! -e "$UP/card/kernel7.new" ] \
    || { echo "FAILED: a refused image changed the card"; ls -l "$UP/card"; exit 1; }
KPY -m kilo.cli update --host "$H" --no-body --kernel "$UP/kernel7.img" --wait 20 > "$UP/cli_update.txt" 2>&1 &
CLI_PID=$!
set +e
wait "$MIND_PID"
status=$?
set -e
[ "$status" -eq 3 ] || { echo "FAILED: kilo-mind-host exit status $status, not 3"; cat "$UP/mind.log"; exit 1; }
echo "   kilo-mind-host exit status $status after the update; restarting it on port $HPORT"
run_mind "$UP/mind2.log" --authorized-keys "$KEYS" --listen "$H"
set +e
wait "$CLI_PID"
s2=$?
set -e
cat "$UP/cli_update.txt"
[ "$s2" -eq 0 ] || { echo "FAILED: kilo update --host exit $s2"; cat "$UP/mind.log" "$UP/mind2.log"; exit 1; }
KPY - "$H" <<'EOF' | tee "$UP/nocard.txt"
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
trap - EXIT
cmp "$UP/kernel7.img" "$UP/card/kernel7.img" || { echo "FAILED: kernel7.img is not the image sent"; exit 1; }
[ ! -e "$UP/card/kernel7.old" ] || { echo "FAILED: the previous kernel kept as kernel7.old"; exit 1; }
[ ! -e "$UP/card/kernel7.new" ] || { echo "FAILED: kernel7.new left on the card"; exit 1; }
cmp "$REPO/kernel/boot/config.txt" "$UP/card/config.txt" || { echo "FAILED: config.txt changed"; exit 1; }
echo "   the card: kernel7.img the new kernel, no kernel7.old, no kernel7.new"
expect "$UP/cli_update.txt" "update: writing kernel7.new: [0-9]+ of 200000 bytes" "progress: writing"
expect "$UP/cli_update.txt" "update: kernel7.new written \(200000 bytes\); reading it back" "progress: written"
expect "$UP/cli_update.txt" "update: kernel7.new read back: 200000 bytes, crc32 [0-9a-f]{8}; installing" "progress: read back"
expect "$UP/cli_update.txt" "update: DONE: kernel7.img on the SD card is the new kernel \(200000 bytes" "DONE"
expect "$UP/cli_update.txt" "update: the mind is rebooting into it" "the reboot announced"
expect "$UP/cli_update.txt" "update: the mind is back after [0-9.]+ s: mind build [0-9a-f]{8}" "the mind's build after"
expect "$UP/mind.log" "update: kernel7.new read back: 200000 bytes" "the mind's read-back"
expect "$UP/mind.log" "update: kernel7.img -> kernel7.old \(for the swap\)" "the first rename"
expect "$UP/mind.log" "update: installed: kernel7.img is the new kernel" "installed"
expect "$UP/mind.log" "kernel updated on the SD card: rebooting into it \(REST latched\)" "REST before the reboot"
expect "$UP/mind.log" "kernel update installed in --card: exiting with status 3" "the host program's line"

echo "== integration: walk-demo trots the virtual body for 3 s and stops"
start_body "$OUT/vbody_walk.log" "$PYTHON" -u -m kilo.vbody.core
trap stop_body EXIT
set +e
"$HERE/build/walk-demo" --port "$PTY" --seconds 3 2> "$OUT/walk.log"
status=$?
set -e
stop_body
trap - EXIT
cat "$OUT/walk.log"
[ "$status" -eq 0 ] || { echo "FAILED: walk-demo exit status $status"; exit 1; }
expect "$OUT/walk.log" "walk trot forward at 144\.0 mm/s" "the walk started"
expect "$OUT/walk.log" "walked: .* ended: stopped$" "the planned stop"

# ---- body flashing: kilo flash --host / --sd against kilo-mind-host --reset-fifo ----
# The body is kernel/host/tests/fake_optiboot.py: the virtual body until RESET,
# then optiboot's STK500v1, then the virtual body again reporting --new-build.
FL="$OUT/flash"
rm -rf "$FL"; mkdir -p "$FL"
FLASH_BUILD=3d441ec0
KPY - "$FL" "$FLASH_BUILD" <<'EOF'
import random, sys
from pathlib import Path
from kilo.tools import body_image as BI
out, build = Path(sys.argv[1]), int(sys.argv[2], 16)
data = random.Random(4).randbytes(31234)        # 245 pages, the last one partial
m = BI.make_manifest(data, build)
BI.write_image(out, data, m)
bad = BI.Manifest(build=build, size=m.size, crc32=m.crc32 ^ 0x80)
(out / "bad").mkdir()
BI.write_image(out / "bad", data, bad)
print(f"   image: {m.size} bytes, build {m.build:08x}, crc32 {m.crc32:08x}")
EOF

# Start the fake body (sets BODY_PID, PTY) and a mind on it with --listen and --reset-fifo (MIND_PID, H).
start_flash_rig() {  # start_flash_rig <name> <fake_optiboot args...>
    local name="$1"; shift
    start_body "$FL/$name.body.log" env PYTHONPATH="$REPO/mind" "$PYTHON" -u "$HERE/tests/fake_optiboot.py" \
        --reset-fifo "$FL/$name.fifo" "$@"
    run_mind "$FL/$name.mind.log" --authorized-keys "$KEYS" --listen 127.0.0.1:0 --reset-fifo "$FL/$name.fifo"
    wait_listening "$FL/$name.mind.log"; HPORT="$PORT"
    H="127.0.0.1:$HPORT"
    sleep 1  # HELLO
}

echo "== integration: kilo flash --host (STK500 through the mind to a fake optiboot)"
start_flash_rig ok --new-build "$FLASH_BUILD" --image-out "$FL/programmed.bin"
trap stop_all EXIT
KPY -m kilo.cli --host "$H" status > "$FL/status_before.txt"
expect "$FL/status_before.txt" "firmware +proto $PROTO\.[0-9]+ +build 56424f44" "the virtual body's build before"
set +e
KPY -m kilo.cli flash --host "$H" --image "$FL/body.bin" > "$FL/flash_ok.txt" 2>&1
status=$?
set -e
cat "$FL/flash_ok.txt"
[ "$status" -eq 0 ] || { echo "FAILED: kilo flash --host exit $status"; cat "$FL/ok.mind.log" "$FL/ok.body.log"; exit 1; }
expect "$FL/flash_ok.txt" "flash: programming done, 245 pages" "progress: every page programmed"
expect "$FL/flash_ok.txt" "flash: verifying done, 245 pages" "progress: every page verified"
expect "$FL/flash_ok.txt" "flash: done; HELLO build $FLASH_BUILD reset FLASHED" "FLASH_STATUS DONE"
expect "$FL/flash_ok.txt" "verified: HELLO build $FLASH_BUILD reset FLASHED" "the end check: HELLO.fw_build"
expect "$FL/ok.body.log" "optiboot: LEAVE_PROGMODE, 245 pages programmed" "the fake was programmed"
expect "$FL/ok.mind.log" "flash: done in [0-9]+ ms: HELLO build $FLASH_BUILD reset FLASHED" "the mind's log"
KPY - "$FL/body.bin" "$FL/programmed.bin" <<'EOF'
import sys
img, prog = open(sys.argv[1], "rb").read(), open(sys.argv[2], "rb").read()
assert prog[:len(img)] == img and set(prog[len(img):]) <= {0xFF} and len(prog) % 128 == 0, "flash != body.bin"
print(f"   the fake's flash holds body.bin ({len(img)} bytes, padded to {len(prog)})")
EOF
KPY -m kilo.cli --host "$H" status > "$FL/status_after.txt"
expect "$FL/status_after.txt" "build $FLASH_BUILD +reset FLASHED" "status after: the new firmware"
expect "$FL/status_after.txt" "link +connected=True alive=True" "status after: the link alive"

echo "== integration: a CRC that does not match is refused (locally, and by the mind)"
set +e
KPY -m kilo.cli flash --host "$H" --image "$FL/bad/body.bin" > "$FL/flash_bad.txt" 2>&1
status=$?
set -e
cat "$FL/flash_bad.txt"
[ "$status" -eq 1 ] || { echo "FAILED: a bad CRC: exit $status, want 1"; exit 1; }
expect "$FL/flash_bad.txt" "crc32 mismatch" "the CLI's own check"
KPY - "$H" "$FL/body.bin" "$FLASH_BUILD" <<'EOF' | tee "$FL/flash_bad_mind.txt"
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
expect "$FL/flash_bad_mind.txt" "refused: FLASH_COMMIT: IMAGE_BAD \(CRC_MISMATCH" "RESULT IMAGE_BAD"
expect "$FL/ok.mind.log" "body image refused: CRC_MISMATCH" "the mind's log"
kill -INT "$MIND_PID"
wait "$MIND_PID" || { echo "FAILED: kilo-mind-host exit status $?"; cat "$FL/ok.mind.log"; exit 1; }
stop_body
trap - EXIT

echo "== integration: no bootloader answers: SYNC_TIMEOUT, and the link works again"
start_flash_rig nosync --no-bootloader
trap stop_all EXIT
set +e
KPY -m kilo.cli flash --host "$H" --image "$FL/body.bin" > "$FL/flash_nosync.txt" 2>&1
status=$?
set -e
cat "$FL/flash_nosync.txt"
[ "$status" -eq 1 ] || { echo "FAILED: no bootloader: exit $status, want 1"; cat "$FL/nosync.mind.log"; exit 1; }
expect "$FL/flash_nosync.txt" "FAILED: failed \(attempt 2\): SYNC_TIMEOUT \(STK500 command 30\)" "SYNC_TIMEOUT after 2 attempts"
expect "$FL/nosync.mind.log" "flash: FAILED: SYNC_TIMEOUT after 2 attempt\(s\)" "the mind's log"
sleep 1
KPY -m kilo.cli --host "$H" status > "$FL/status_nosync.txt"
cat "$FL/status_nosync.txt"
expect "$FL/status_nosync.txt" "build 56424f44 +reset WARM_UNEXPECTED" "the old firmware after the resets"
expect "$FL/status_nosync.txt" "link +connected=True alive=True" "the link works again"
KPY -m kilo.cli --host "$H" posture stand --for 0.5 > "$FL/posture_nosync.txt"
expect "$FL/posture_nosync.txt" "holding stand" "the body can be driven again"
kill -INT "$MIND_PID"
wait "$MIND_PID" || { echo "FAILED: kilo-mind-host exit status $?"; cat "$FL/nosync.mind.log"; exit 1; }
stop_body
trap - EXIT
if grep -Eq "decode errors [1-9]" "$FL/ok.mind.log" "$FL/nosync.mind.log"; then echo "FAILED: decode errors"; exit 1; fi

# ---- the card route (kilo card PATH; mind/flash/cardflash.h) ----------------------------------------------
# kilo card writes a directory standing for the SD card; kilo-mind-host --card DIR does at its start what the
# Pi does at power-on: flash body.bin once if the body runs another build, and write body-result.txt.
echo "== card route: kilo card writes the card, kilo-mind-host --card flashes it at start, --status reads it"
CR="$FL/cardroute"
rm -rf "$CR"; mkdir -p "$CR/card" "$CR/data" "$CR/fw" "$FL/notcard"   # data: this test's recordings folder, empty
for f in bootcode.bin start_cd.elf fixup_cd.dat LICENCE.broadcom; do   # the Pi's firmware, as if downloaded
    printf 'firmware %s\n' "$f" > "$CR/fw/$f"
    cp "$CR/fw/$f" "$CR/card/$f"
done
printf 'kernel=kernel7.img\n' > "$CR/card/config.txt"
touch "$FL/notcard/config.txt"
KPY - "$CR" <<'EOF'
import sys
from pathlib import Path
from kilo import hostkey
from kilo.protocol import kilo_protocol as P
d, key = Path(sys.argv[1]), hostkey.load()   # this run's throwaway key ($KILO_HOST_KEY)
mark = P.HOST_UPDATE_MARKER.encode()
(d / "card" / "kernel7.img").write_bytes(b"old kernel " + mark + b"\0" * 900)
(d / "kernel7.img").write_bytes(b"new kernel " + mark + key.public + b"\0" * 2000)
EOF
KPY -m kilo.cli card "$CR/card" --force-dir --out "$CR/data" --firmware "$CR/fw" --kernel "$CR/kernel7.img" \
    --image "$FL/body.bin" | tee "$CR/write.txt"
cmp "$CR/kernel7.img" "$CR/card/kernel7.img" && cmp "$FL/body.bin" "$CR/card/body.bin" \
    && [ ! -e "$CR/card/kernel7.old" ] || { echo "FAILED: kilo card: the card's files"; ls -l "$CR/card"; exit 1; }
expect "$CR/write.txt" "kernel: this laptop's key \([0-9a-f]+\) is built in" "kilo card: the key check"
expect "$CR/write.txt" "no previous kernel is kept" "kilo card: no previous kernel kept"
expect "$CR/write.txt" "compares body.json \(build $FLASH_BUILD\)" "kilo card: what the next boot does"
set +e
KPY -m kilo.cli card "$CR/card" --kernel "$CR/kernel7.img" --image "$FL/body.bin" > "$CR/notmounted.txt" 2>&1
s1=$?
KPY -m kilo.cli card "$FL/notcard" --force-dir --kernel "$CR/kernel7.img" --image "$FL/body.bin" > "$CR/notcard.txt" 2>&1
s2=$?
set -e
[ "$s1" -eq 1 ] && [ "$s2" -eq 1 ] || { echo "FAILED: kilo card refusals: exit $s1, $s2"; exit 1; }
expect "$CR/notmounted.txt" "is not a mount point" "kilo card: not a mounted card"
expect "$CR/notcard.txt" "has no kernel7.img" "kilo card: not Kilo's card"

# Start the fake body (a fresh one: build 56424f44 unless given) and a mind on the card for S seconds.
card_boot() {  # card_boot <name> <seconds> <fake_optiboot args...>
    local name="$1" secs="$2"; shift 2
    start_body "$CR/$name.body.log" env PYTHONPATH="$REPO/mind" "$PYTHON" -u "$HERE/tests/fake_optiboot.py" \
        --reset-fifo "$CR/$name.fifo" "$@"
    set +e
    "$HOST" --port "$PTY" --authorized-keys "$KEYS" --listen 127.0.0.1:0 --reset-fifo "$CR/$name.fifo" \
        --card "$CR/card" --duration "$secs" 2> "$CR/$name.mind.log"
    local status=$?
    set -e
    stop_body
    [ "$status" -eq 0 ] || { echo "FAILED: kilo-mind-host --card exit $status"; cat "$CR/$name.mind.log"; exit 1; }
}
card_boot boot1 10 --new-build "$FLASH_BUILD"
expect "$CR/boot1.mind.log" "boot flash check: the body runs build 56424f44, the card has build $FLASH_BUILD .*: flashing" \
    "boot 1: the check flashes"
expect "$CR/boot1.mind.log" "flash: done in [0-9]+ ms: HELLO build $FLASH_BUILD reset FLASHED" "boot 1: flashed"
expect "$CR/boot1.mind.log" "boot flash check: wrote body-result.txt \(outcome flashed" "boot 1: the result written"
awk '/boot flash check: wrote body-result.txt \(outcome flashed/ {w = 1} /signal ready why=ready/ {if (w) ok = 1; else early = 1}
     END {exit !(ok && !early)}' "$CR/boot1.mind.log" \
    || { echo "FAILED: boot 1: ready (the eyes green) not once after the flash"; exit 1; }
expect "$CR/card/body-result.txt" "^body after: build $FLASH_BUILD reset FLASHED" "body-result.txt: the HELLO after"
[ ! -e "$CR/card/body-good.img" ] && [ ! -e "$CR/card/body-prev.img" ] \
    || { echo "FAILED: boot 1: the mind kept an earlier body image on the card"; ls -l "$CR/card"; exit 1; }
KPY -m kilo.cli card "$CR/card" --force-dir --status | tee "$CR/status1.txt"
expect "$CR/status1.txt" "body-result.txt: outcome FLASHED \(about the body.json on the card now\)" "--status: flashed"
expect "$CR/status1.txt" "body.bin matches it" "--status: the card's image checked"
cp "$CR/card/body-result.txt" "$CR/result1.txt"
card_boot boot2 4 --build "$FLASH_BUILD"
expect "$CR/boot2.mind.log" "boot flash check: the body runs build $FLASH_BUILD, the card has build $FLASH_BUILD .*: no flash" \
    "boot 2: the same build, no flash"
cmp "$CR/result1.txt" "$CR/card/body-result.txt" || { echo "FAILED: boot 2 rewrote body-result.txt"; exit 1; }
card_boot boot3 10 --no-bootloader
expect "$CR/boot3.mind.log" "boot flash check: wrote body-result.txt \(outcome failed" "boot 3: the failure recorded"
expect "$CR/card/body-result.txt" "^error: SYNC_TIMEOUT" "body-result.txt: SYNC_TIMEOUT"
cp "$CR/card/body-result.txt" "$CR/result3.txt"
card_boot boot4 4 --no-bootloader
expect "$CR/boot4.mind.log" "NOT flashing: a flash of this same image failed at an earlier boot" "boot 4: not retried"
if grep -q "battery reading: flashing\|mV: flashing" "$CR/boot4.mind.log"; then echo "FAILED: boot 4 flashed"; exit 1; fi
cmp "$CR/result3.txt" "$CR/card/body-result.txt" || { echo "FAILED: boot 4 rewrote body-result.txt"; exit 1; }
KPY -m kilo.cli card "$CR/card" --force-dir --status > "$CR/status4.txt"
expect "$CR/status4.txt" "outcome FAILED" "--status: failed"
expect "$CR/status4.txt" "next boot: not retried" "--status: not retried"
KPY -m kilo.cli card "$CR/card" --force-dir --out "$CR/data" --firmware "$CR/fw" --no-kernel --image "$FL/body.bin" \
    | tee "$CR/write2.txt"
expect "$CR/write2.txt" "removed body-result.txt \(it said: failed" "kilo card again: the old result removed"
# A card write (a fresh card the same) gives a bad image one try: one failed flash, then never again.
card_boot boot5 10 --no-bootloader
expect "$CR/boot5.mind.log" "boot flash check: wrote body-result.txt \(outcome failed" "after the write: tried once, failed"
card_boot boot6 4 --no-bootloader
expect "$CR/boot6.mind.log" "NOT flashing: a flash of this same image failed at an earlier boot" "after the write: not again"
echo "   card route: flashed at start, the same build left alone, a failure recorded and not retried; a card write: one try"

# ---- a fresh card is the same Kilo -------------------------------------------------------------------------
# The rule: the card is disposable. A card written from the repository alone (kilo card on an empty card, the
# recordings folder knowing boots 1..32) and an old card that ran those boots (written by the same kilo card)
# boot alike: the same files from the repository, the same boot flash check, and the boot count going on at 33
# on both.
echo "== a fresh card: written from the repository alone, it boots as the old card does, boot 33 next"
FC="$FL/freshcard"
rm -rf "$FC"; mkdir -p "$FC/data" "$FC/old/kilorec" "$FC/fresh"
for b in $(seq 1 32); do
    printf '1000 I boot %s\n' "$b" > "$FC/data/kilo-card-b$b.log"                   # data/: boots 1..32 fetched
    printf '1000 I boot %s\n' "$b" > "$FC/old/kilorec/b$(printf %05d "$b").log"     # the old card ran them
done
cp "$CR/card/kernel7.img" "$CR/card/bootcode.bin" "$FC/old/"   # the old card: what it booted before
printf 'an older config\n' > "$FC/old/config.txt"
for c in old fresh; do
    KPY -m kilo.cli card "$FC/$c" --force-dir --out "$FC/data" --firmware "$CR/fw" --kernel "$CR/kernel7.img" \
        --image "$FL/body.bin" > "$FC/$c.write.txt"
done
expect "$FC/fresh.write.txt" "boot count: kilorec/b00032.known: the next boot is 33" "the fresh card: the count from data/"
fc_boot() {  # fc_boot <card>: the mind on it for 4 s, the body already on the card's build
    start_body "$FC/$1.body.log" env PYTHONPATH="$REPO/mind" "$PYTHON" -u "$HERE/tests/fake_optiboot.py" \
        --reset-fifo "$FC/$1.fifo" --build "$FLASH_BUILD"
    set +e
    "$HOST" --port "$PTY" --authorized-keys "$KEYS" --listen 127.0.0.1:0 --reset-fifo "$FC/$1.fifo" \
        --card "$FC/$1" --duration 4 2> "$FC/$1.mind.log"
    local status=$?
    set -e
    stop_body
    [ "$status" -eq 0 ] || { echo "FAILED: kilo-mind-host --card $1: exit $status"; cat "$FC/$1.mind.log"; exit 1; }
}
for c in old fresh; do
    fc_boot "$c"
    expect "$FC/$c.mind.log" "card: kilorec/ has .*; this is boot 33" "the $c card: boot 33"
    expect "$FC/$c.mind.log" "boot flash check: the body runs build $FLASH_BUILD, the card has build $FLASH_BUILD .*: no flash" \
        "the $c card: the same boot flash check"
done
KPY - "$FC/old" "$FC/fresh" <<'PYEOF'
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

# ---- the network route: kilo update --host, mind and body, as kilo card writes them -----------------------
# The body first: flashed through the mind (the fake optiboot) and kept on the card as body.bin and body.json;
# then the kernel onto the card, the mind exits 3 (the Pi's reboot) and is started again on the same card and
# port, where its boot flash check finds the body on the card's image (SAME). The CLI checks both after.
echo "== network route: kilo update --host flashes the body (kept on the card), installs the kernel, checks both"
NU="$FL/netupdate"
rm -rf "$NU"; mkdir -p "$NU/card"
printf 'kernel=kernel7.img\n' > "$NU/card/config.txt"
KPY - "$NU" <<'EOF'
import sys
from pathlib import Path
from kilo import hostkey
from kilo.protocol import kilo_protocol as P
d, key = Path(sys.argv[1]), hostkey.load()   # this run's throwaway key ($KILO_HOST_KEY)
mark = P.HOST_UPDATE_MARKER.encode()
(d / "card" / "kernel7.img").write_bytes(b"old kernel " + mark + b"\0" * 900)
(d / "kernel7.img").write_bytes(b"new kernel " + mark + key.public + b"\0" * 300000)
EOF
start_body "$NU/body.log" env PYTHONPATH="$REPO/mind" "$PYTHON" -u "$HERE/tests/fake_optiboot.py" \
    --reset-fifo "$NU/fifo" --new-build "$FLASH_BUILD"
run_mind "$NU/mind.log" --authorized-keys "$KEYS" --listen 127.0.0.1:0 --reset-fifo "$NU/fifo" --card "$NU/card"
trap stop_all EXIT
wait_listening "$NU/mind.log"; H="127.0.0.1:$PORT"
sleep 1  # HELLO
KPY -m kilo.cli update --host "$H" --kernel "$NU/kernel7.img" --image "$FL/body.bin" --wait 40 > "$NU/cli.txt" 2>&1 &
CLI_PID=$!
set +e
wait "$MIND_PID"
status=$?
set -e
[ "$status" -eq 3 ] || { echo "FAILED: kilo-mind-host exit status $status, not 3"; cat "$NU/cli.txt" "$NU/mind.log"; exit 1; }
run_mind "$NU/mind2.log" --authorized-keys "$KEYS" --listen "$H" --reset-fifo "$NU/fifo" --card "$NU/card"
set +e
wait "$CLI_PID"
s2=$?
set -e
cat "$NU/cli.txt"
[ "$s2" -eq 0 ] || { echo "FAILED: kilo update --host (mind and body) exit $s2"; cat "$NU/mind.log" "$NU/mind2.log"; exit 1; }
expect "$NU/cli.txt" "body: does not run build $FLASH_BUILD; the card's body.json is missing or unreadable: flashing" "the body first"
expect "$NU/cli.txt" "body: flashed and verified: HELLO build $FLASH_BUILD" "the body flashed"
expect "$NU/cli.txt" "update: DONE: kernel7.img on the SD card is the new kernel" "the kernel installed"
expect "$NU/cli.txt" "update: the mind is back after" "the mind back"
expect "$NU/cli.txt" "update: body build $FLASH_BUILD, protocol $PROTO\.[0-9]+, the mind's protocol" "the body checked after"
expect "$NU/cli.txt" "update: body-result.txt: outcome SAME \(about the body.json on the card now\)" "the boot flash check: the same image"
expect "$NU/mind2.log" "boot flash check: the body runs build $FLASH_BUILD, the card has build $FLASH_BUILD .*: no flash" "the next boot: no flash"
cmp "$NU/kernel7.img" "$NU/card/kernel7.img" && cmp "$FL/body.bin" "$NU/card/body.bin" \
    || { echo "FAILED: the card after kilo update: its files"; ls -l "$NU/card"; exit 1; }
KPY - "$FL/body.json" "$NU/card/body.json" <<'EOF'
import sys
from kilo.tools import body_image as BI
a, b = (BI.Manifest.from_json(open(f).read()) for f in sys.argv[1:3])
assert (a.build, a.size, a.crc32) == (b.build, b.size, b.crc32), (a, b)  # the mind writes its own layout
print(f"   the card's body.json: build {b.build:08x}, the image sent")
EOF
# Again, the body only: it runs the image and the card has it: nothing flashed.
KPY -m kilo.cli update --host "$H" --no-kernel --image "$FL/body.bin" > "$NU/cli2.txt" 2>&1 \
    || { echo "FAILED: kilo update --no-kernel"; cat "$NU/cli2.txt"; exit 1; }
expect "$NU/cli2.txt" "body: runs build $FLASH_BUILD and the card's body.json is that image: no flash" "again: no flash"
expect "$NU/cli2.txt" "update: done; the card's body.json is build $FLASH_BUILD" "again: the card checked"
kill -INT "$MIND_PID"
wait "$MIND_PID" || true
stop_body
trap - EXIT
echo "   network route: the body flashed and kept on the card, the kernel installed, both checked after the restart"

# ---- tricks, perception, behaviour, remote and the Mind --------------------
echo "== P3: generated tables up to date (personality, intents)"
"$PYTHON" "$REPO/kernel/mind/behaviour/gen_personality.py" --check  # (each generator imports this checkout's mind/)
"$PYTHON" "$REPO/kernel/mind/intent/gen_intent.py" --check
echo "== P3: golden vectors up to date with the Python reference (perception, behaviour, measure, intent)"
for v in perception behaviour measure intent; do
    vectors_current "$v"
done

# The virtual body from this checkout's mind/ with its control FIFO (CoreBody.serve_control):
# `ctl ir 0x02` sends EVENT IR_KEY, `ctl att 40 0` tilts the scripted IMU.
FIFO="$OUT/control.fifo"
start_ctl_body() {  # start_ctl_body <log>
    rm -f "$FIFO"
    start_body "$1" env PYTHONPATH="$REPO/mind" "$PYTHON" -u -m kilo.vbody.core --control "$FIFO"
    for _ in $(seq 1 50); do [ -p "$FIFO" ] && return 0; sleep 0.1; done
    echo "FAILED: no control FIFO"; cat "$1"; exit 1
}
ctl() { timeout 5 bash -c "echo '$*' > '$FIFO'" || { echo "FAILED: the control FIFO did not take '$*'"; exit 1; }; }

echo "== P3 integration: IR keys from the virtual body -> stand, trot, faster, slower, turn, stand, freeze, rest, calibration posture, behaviour (--remote)"
start_ctl_body "$OUT/vbody_ir.log"
trap stop_body EXIT
run_mind "$OUT/host_ir.log" --remote --seed 3 --duration 24
sleep 1
ctl ir 0x02                   # B6: stand (from LIMP)
sleep 1
ctl ir 0x68                   # A4: trot forward at 1x (the stand B6 asked first, then the walk)
sleep 5
ctl ir 0x62                   # B7: faster (1.25x)
sleep 0.5
ctl ir 0xA8                   # B5: slower (1x)
sleep 0.5
ctl ir 0x22                   # A6: steer left (walking: the path bends, no stop)
sleep 1
ctl ir 0x52                   # C1: nothing (an experiment key, free)
ctl ir 0x02                   # B6: stand (the quick stop, then the posture)
sleep 4
ctl ir 0x68                   # A4: trot forward again, at 1x
sleep 2
ctl ir 0xE2                   # C7: freeze (the quick stop, the body in STANCE)
sleep 1
ctl ir 0x62                   # B7: refused while frozen
sleep 0.3
ctl ir 0xA2                   # A7: rest
sleep 1.5
ctl ir 0x90                   # C5: the calibration posture
sleep 1.5
ctl ir 0xE0                   # A5: the behaviour runner
sleep 1.5
ctl ir 0x02                   # B6: stops the runner, stands
wait_mind "$OUT/host_ir.log"
stop_body
trap - EXIT
grep -E "remote|trick|walk|behaviour" "$OUT/host_ir.log"
expect "$OUT/host_ir.log" "remote B6 \(0x02, stand\): posture stand" "B6 stood"
expect "$OUT/host_ir.log" "remote A4 \(0x68, trot\): walk forward \(trot\) 144\.0 mm/s" "A4 walked"
expect "$OUT/host_ir.log" "walk trot forward at 144\.0 mm/s" "the trot started"
expect "$OUT/host_ir.log" "remote B7 \(0x62, faster\): speed 1\.25x \(trot 180\.0 mm/s forward\)" "B7 sped up"
expect "$OUT/host_ir.log" "remote B5 \(0xA8, slower\): speed 1x \(trot 144\.0 mm/s forward\)" "B5 slowed"
expect "$OUT/host_ir.log" "remote A6 \(0x22, turn left\): walk forward \(trot\) 144\.0 mm/s, steering left 1" "A6 steered"
expect "$OUT/host_ir.log" "remote C1 \(0x52, none\): no action on this key" "C1 did nothing"
expect "$OUT/host_ir.log" "walk ended: stopped" "the quick stop"
expect "$OUT/host_ir.log" "remote C7 \(0xE2, freeze\): frozen \(walk: the quick stop\): only B6 or A7 act now" "C7 froze"
[ "$(grep -c "I walk ended: stopped" "$OUT/host_ir.log")" -ge 2 ] ||
    { echo "FAILED: the freeze's quick stop did not end the walk (stopped)"; cat "$OUT/host_ir.log"; exit 1; }
expect "$OUT/host_ir.log" "remote B7 \(0x62, faster\): refused: frozen \(C7\): only B6 or A7 act now" "B7 refused while frozen"
expect "$OUT/host_ir.log" "signal refused why=key refused" "the refused signal"
expect "$OUT/host_ir.log" "remote A7 \(0xA2, sleep\): unfrozen, posture rest" "A7 rested"
expect "$OUT/host_ir.log" "remote C5 \(0x90, calibration posture\): posture calib \(C5 again: measure himself\)" "C5 took the calibration posture"
expect "$OUT/host_ir.log" "remote A5 \(0xE0, behaviour\): behaviour runner started" "A5 started the runner"
expect "$OUT/host_ir.log" "behaviour: idle \(free\)" "the runner ran"
expect "$OUT/host_ir.log" "remote B6 \(0x02, stand\): behaviour runner stopped, posture stand" "B6 stopped the runner"
if grep -Eq "decode errors [1-9]|remote .*failed|no longer stamping" "$OUT/host_ir.log"; then echo "FAILED: errors"; exit 1; fi

echo "== P3 integration: the trot's long swing against the virtual body (+4, +5, down again, the quick stop)"
start_ctl_body "$OUT/vbody_lt.log"
trap stop_body EXIT
run_mind "$OUT/host_lt.log" --remote --seed 3 --duration 14
sleep 1
ctl ir 0x02                   # B6: stand (from LIMP)
sleep 1
ctl ir 0x68                   # A4: the trot at 1x (144 mm/s; the stand B6 asked first, then the walk)
sleep 4.5
ctl ir 0x62                   # B7: +4 (180 mm/s, a 10-tick swing)
sleep 1.5
ctl ir 0x62                   # B7: +5 (201.6 mm/s, 11 ticks)
sleep 2
ctl ir 0xA8                   # B5: +4
sleep 0.3
ctl ir 0xA8                   # B5: 1x
sleep 1.5
ctl ir 0x02                   # B6: the quick stop, then stand
wait_mind "$OUT/host_lt.log"
stop_body
trap - EXIT
grep -E "remote|walk" "$OUT/host_lt.log"
expect "$OUT/host_lt.log" "remote B7 \(0x62, faster\): speed 1\.25x \(trot 180\.0 mm/s forward\)" "B7: +4"
expect "$OUT/host_lt.log" "remote B7 \(0x62, faster\): speed 1\.4x \(trot 201\.6 mm/s forward\)" "B7: +5"
expect "$OUT/host_lt.log" "remote B5 \(0xA8, slower\): speed 1x \(trot 144\.0 mm/s forward\)" "B5: 1x"
expect "$OUT/host_lt.log" "walk ended: stopped" "the quick stop"
if grep -Eq "decode errors [1-9]|remote .*failed|no longer stamping|underruns [1-9]|refused POSE" "$OUT/host_lt.log"; then
    echo "FAILED: errors"; exit 1
fi

echo "== P3 integration: the behaviour runner idles for 5 s (--behaviour)"
start_body "$OUT/vbody_bh.log" env PYTHONPATH="$REPO/mind" "$PYTHON" -u -m kilo.vbody.core
trap stop_body EXIT
"$HOST" --port "$PTY" --behaviour --seed 3 --duration 5 2> "$OUT/host_bh.log" ||
    { echo "FAILED: kilo-mind-host exit status $?"; cat "$OUT/host_bh.log"; exit 1; }
stop_body
trap - EXIT
grep -E "behaviour" "$OUT/host_bh.log"
expect "$OUT/host_bh.log" "behaviour runner: seed 3, personality kilo" "the runner started"
expect "$OUT/host_bh.log" "behaviour: idle \(free\)" "idle chosen"
expect "$OUT/host_bh.log" "behaviour: posture sit" "idle sat down through the link"
ticks="$(grep -o 'behaviour: [0-9]* ticks' "$OUT/host_bh.log" | grep -o '[0-9]*')"
[ -n "$ticks" ] && [ "$ticks" -ge 45 ] && [ "$ticks" -le 52 ] || { echo "FAILED: $ticks ticks in 5 s, want 10 Hz"; exit 1; }
if grep -Eq "fallen|low_battery|wind_down|refused|no longer stamping" "$OUT/host_bh.log"; then
    echo "FAILED: the idle run did not stay idle"; exit 1
fi

echo "== P3 integration: perception and the behaviour runner react to the virtual body's IMU (tilt, fall)"
start_ctl_body "$OUT/vbody_pc.log"
trap stop_body EXIT
run_mind "$OUT/host_pc.log" --behaviour --seed 3 --duration 9
sleep 2
ctl att 40 0                  # nose down 40 deg: tilted (> 25 for 0.5 s)
sleep 1.5
ctl att 0 0                   # level again
sleep 2
ctl att 85 0                  # past the body's 75 deg: its fall reflex (EVENT FELL)
sleep 1.5
ctl att 0 0
wait_mind "$OUT/host_pc.log"
stop_body
trap - EXIT
grep -E "percept|FELL|behaviour: [a-z_]+ \(" "$OUT/host_pc.log"
expect "$OUT/host_pc.log" "percept tilted nose_down" "the tilt seen"
expect "$OUT/host_pc.log" "percept level" "level again"
expect "$OUT/host_pc.log" "event FELL arg=2" "the body's fall reflex"
expect "$OUT/host_pc.log" "behaviour: fallen \(safety\)" "the fallen safety branch"
# ---- end ------------------------------------------------------------------------------------------

# ---- walk recordings (kernel/mind/record/): walk by the remote, fetch over --host, analyse ----------
# The virtual body's IMU is scripted: it reports a fixed tilt (ctl att 4 -3) whatever the legs do,
# so measured - predicted must be that tilt less the prediction, tick by tick, and its mean the
# offset. A second walk (trot) runs while the first is downloaded: it must lose nothing.
echo "== walk recordings: a walk (C4) by the remote, kilo runs --host (list, fetch during a trot), kilo log walk"
start_ctl_body "$OUT/vbody_walks.log"
trap stop_body EXIT
WALKS="$OUT/walks"
rm -rf "$WALKS"
run_mind "$OUT/host_walks.log" --remote --balance 0.99 --seed 3 --authorized-keys "$KEYS" --listen 127.0.0.1:0 --duration 44
trap 'kill $MIND_PID 2>/dev/null || true; stop_body' EXIT
wait_listening "$OUT/host_walks.log"; WPORT="$PORT"
W="127.0.0.1:$WPORT"
sleep 1
ctl ir 0x02                   # B6: stand (from rest: the planned stand, run 1)
sleep 5
ctl att 4 -3                  # the IMU reports nose down 4, left side up 3 (degrees) from now on
ctl ir 0xB0                   # C4: walk (one leg at a time: the plan leans, its prediction moves)
sleep 6
ctl ir 0x02                   # B6: the quick stop, then stand
for _ in $(seq 1 60); do grep -q "walk ended" "$OUT/host_walks.log" && break; sleep 0.25; done
sleep 2.5                     # the recording's post-roll
KPY -m kilo.cli --host "$W" runs | tee "$OUT/walks_list.txt"
expect "$OUT/walks_list.txt" "2 runs this boot \(1 walks, 1 tricks\)" "the list: the stand and one walk"
expect "$OUT/walks_list.txt" "^2 +[0-9-]+ [0-9:]+ +walk +walk forward .* s +[0-9.]+ KB +RAM +stopped" \
    "the list: run 2, walk forward, in RAM"
ctl ir 0x68                   # A4: trot, while the walk is downloaded
sleep 0.5
KPY -m kilo.cli --host "$W" walks --fetch all --out "$WALKS" -q 2>&1 | tee "$OUT/walks_fetch.txt"
expect "$OUT/walks_fetch.txt" "walk 2: [0-9]+ bytes in [0-9.]+ s -> .*run-[0-9-]+-walk-2\.krec \(\+ run-[0-9-]+-walk-2\.kilolog\)" \
    "fetch: walk 2 written (kilo walks: the old name of kilo runs)"
expect "$OUT/walks_fetch.txt" "run 3: still being recorded" "fetch: the trot is not fetchable yet"
sleep 1.5
ctl ir 0x02                   # B6: stop the trot
wait_mind "$OUT/host_walks.log"
stop_body
trap - EXIT
grep -E "walk recorder|walk (walk|trot) |walk ended|walk error|loop: " "$OUT/host_walks.log" | grep -v "loop: " | sed 's/^/   /'
expect "$OUT/host_walks.log" "flight recorder: [0-9]+ MB of RAM" "the flight recorder's store"
expect "$OUT/host_walks.log" "I walk ended: stopped \(sent [0-9]+ skipped 0 underruns 0\)" \
    "the trot during the download: no tick skipped, no underrun"
expect "$OUT/host_walks.log" "I walk walk forward .* holds [0-9]+ catches [0-9]+ waits [0-9]+ min margin -?[0-9.]+ mm" \
    "the walk's summary line"
expect "$OUT/host_walks.log" "I walk error: [0-9]+ samples offset pitch" "the tracker's summary line"
KWALK="$(ls "$WALKS"/run-*-walk-2.krec)"
KPY -m kilo.cli log walk "$KWALK" --csv "$OUT/walk1.csv" | tee "$OUT/walk1_summary.txt"
KPY -m kilo.cli log walk "$KWALK" --json > "$OUT/walk1.json"
KPY -m kilo.cli log summary "${KWALK%.krec}.kilolog" > "$OUT/walk1_kilolog.txt"
expect "$OUT/walk1_kilolog.txt" "gait: walking [0-9.]+s, 1 STREAM_STOPPED" "kilo log summary reads the .kilolog"
expect "$OUT/walk1_kilolog.txt" "model error: offset pitch \+[0-9]+\.[0-9]" "kilo log summary: an offset (the scripted tilt less the mean prediction)"
"$PYTHON" - "$OUT/walk1.json" "$OUT/walk1.csv" <<'EOF'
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
grep "loop: " "$OUT/host_walks.log" | awk '{for(i=1;i<=NF;i++) if($i=="max") m=($(i+1)>m?$(i+1):m)} END {print "   mind.poll max over the run: " m " us"}'

# ---- the flight recorder: a trick by the remote, every record, the card, the next boot ----------------
# A1 plays rear_up on the virtual body (its POSE stream, which the body
# plays but does not tip: its IMU is scripted), and once the settle plays the IMU says he rolled 30 deg onto
# his left side, past the model's room: the watch stops it (OFF BALANCE), the planned way down, STOPPED, the
# watch in the log. Then the
# recorder's status, a time range fetched and decoded, the metrics, the log's whole history, the card
# saver (always on; kilo-mind-host's --card DIR stands for the SD card, and an old SAVE_ON marker on it
# changes nothing), and a second boot on the same card
# that lists the first boot's run and shows its log (kilo log --previous).
echo "== flight recorder: a trick (A1), kilo runs/record/metrics/log --host, the card, the next boot"
REC="$OUT/flight"
rm -rf "$REC"
mkdir -p "$REC/card/kilorec"
touch "$REC/card/kilorec/SAVE_ON"   # an old card's marker: ignored
start_ctl_body "$OUT/vbody_flight.log"
trap stop_body EXIT
run_mind "$OUT/host_flight.log" --remote --authorized-keys "$KEYS" --listen 127.0.0.1:0 --card "$REC/card" \
    --duration 40
trap 'kill $MIND_PID 2>/dev/null || true; stop_body' EXIT
wait_listening "$OUT/host_flight.log"; FPORT="$PORT"
F="127.0.0.1:$FPORT"
sleep 1
ctl ir 0x02                   # B6: stand (from rest: the planned stand, run 1)
sleep 1
ctl att 0 0                   # the IMU level, scripted (not following the model: kilo.vbody.core)
ctl ir 0x42                   # A1: the rear-up (the engine's; once the stand is done: run 2)
for _ in $(seq 1 300); do grep -q "trick rear_up: [0-9.]* s settle: " "$OUT/host_flight.log" && break; sleep 0.05; done
ctl att 0 30                  # in the settle: rolled 30 deg, past the model's room
for _ in $(seq 1 120); do grep -q "trick rear_up: STOPPED after" "$OUT/host_flight.log" && break; sleep 0.25; done
ctl att 0 0                   # level again: he came down
expect "$OUT/host_flight.log" "trick rear_up: OFF BALANCE at [0-9.]+ s in frame [23]: the roll .* its room .*: stopping" \
    "the mind's watch stopped the trick"
expect "$OUT/host_flight.log" "trick rear_up: STOPPED after" "the trick stopped"
sleep 2.5                     # the run's post-roll
KPY -m kilo.cli --host "$F" runs | tee "$OUT/flight_runs.txt"
expect "$OUT/flight_runs.txt" "2 runs this boot \(0 walks, 2 tricks\)" "the list: the stand, then the trick"
expect "$OUT/flight_runs.txt" "^2 +[0-9-]+ [0-9:]+ +trick +rear_up .* STOPPED" "the list: run 2, rear_up, STOPPED"
KPY -m kilo.cli --host "$F" runs --fetch last --out "$REC/runs" | tee "$OUT/flight_fetch.txt"
expect "$OUT/flight_fetch.txt" "trick 2: [0-9]+ bytes in [0-9.]+ s -> .*run-b1-[0-9]+s-trick-2\.krec" "fetch: the trick run written (the whole boot's name for it)"
expect "$OUT/flight_fetch.txt" "trick run 2: rear_up, mind" "the trick analysis"
expect "$OUT/flight_fetch.txt" "end +STOPPED" "the analysis: how it ended"
expect "$OUT/flight_fetch.txt" "^ +2  settle " "the analysis: keyframe 2, settle"
KREC="$(ls "$REC"/runs/run-*-trick-2.krec)"
KPY -m kilo.cli log trick "$KREC" --csv "$OUT/trick1.csv" --json > "$OUT/trick1.json"
KPY -m kilo.cli --host "$F" record status | tee "$OUT/flight_status.txt"
expect "$OUT/flight_status.txt" "flight recorder +boot" "record status"
expect "$OUT/flight_status.txt" "a power cut now loses [0-9]+ KB" "record status: what a power cut loses"
KPY -m kilo.cli --host "$F" record fetch --last 1m --out "$REC/range" | tee "$OUT/flight_range.txt"
expect "$OUT/flight_range.txt" "[0-9]+ bytes in [0-9.]+ s -> .*rec-[0-9-]+\.krec" "record fetch --last 1m"
expect "$OUT/flight_range.txt" "run +2 trick" "the range holds the trick run"
KRANGE="$(ls "$REC"/range/rec-*.krec)"
KPY -m kilo.cli record decode "$KRANGE" --csv "$OUT/flight_range.csv" > /dev/null
KPY -m kilo.cli record decode "$KRANGE" --log > "$OUT/flight_range_log.txt"
expect "$OUT/flight_range_log.txt" "remote A1 \(0x42, rear up\)" "the decoded range: the remote's line for A1"
KPY -m kilo.cli --host "$F" metrics | tee "$OUT/flight_metrics.txt"
expect "$OUT/flight_metrics.txt" "^[a-z_]+: " "kilo metrics: group lines"
KPY -m kilo.cli log --host "$F" --no-follow --save "$REC/logs" > "$OUT/flight_log.txt"
expect "$OUT/flight_log.txt" "I remote A1 \(0x42, rear up\)" "kilo log --host: the session's key in the history"
expect "$OUT/flight_log.txt" "W trick rear_up: STOPPED after .*; OFF BALANCE" "kilo log --host: the trick's end in the history (a warning: off the model)"
ls "$REC"/logs/kilo-*.log > /dev/null || { echo "FAILED: kilo log --save wrote nothing"; exit 1; }
KPY -m kilo.cli --host "$F" record save | tee "$OUT/flight_save.txt"
expect "$OUT/flight_save.txt" "saving now" "kilo record save: a save now"
for _ in $(seq 1 60); do
    ls "$REC"/card/kilorec/*.krc > /dev/null 2>&1 && break
    sleep 0.25
done
ls "$REC"/card/kilorec/*.krc > /dev/null 2>&1 || { echo "FAILED: nothing saved to the card"; ls -lR "$REC/card"; exit 1; }
"$PYTHON" - "$OUT/trick1.json" "$OUT/trick1.csv" "$OUT/flight_range.csv" <<'EOF'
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
wait_mind "$OUT/host_flight.log"
stop_body
trap - EXIT
# The next boot on the same card: the first boot's run and log are there.
start_ctl_body "$OUT/vbody_flight2.log"
trap stop_body EXIT
run_mind "$OUT/host_flight2.log" --remote --authorized-keys "$KEYS" --listen 127.0.0.1:0 --card "$REC/card" --duration 25
trap 'kill $MIND_PID 2>/dev/null || true; stop_body' EXIT
wait_listening "$OUT/host_flight2.log"; FPORT="$PORT"
F="127.0.0.1:$FPORT"
# The card is scanned about 2 s into the boot: wait for its listing, not a fixed time.
for _ in $(seq 1 40); do grep -q "runs of earlier boots listed" "$OUT/host_flight2.log" && break; sleep 0.25; done
KPY -m kilo.cli --host "$F" runs | tee "$OUT/flight2_runs.txt"
expect "$OUT/flight2_runs.txt" "3 from earlier boots" "the next boot lists the first boot's runs (the stand, the trick, then the REST the laptop's hold ends with: the engine's move)"
expect "$OUT/flight2_runs.txt" "^b1:2 .*trick +rear_up .*card +STOPPED" "the first boot's trick, on the card"
KPY -m kilo.cli log --host "$F" --previous > "$OUT/flight2_prev.txt"
head -3 "$OUT/flight2_prev.txt"
expect "$OUT/flight2_prev.txt" "boot 1's log as saved on the SD card" "kilo log --previous"
expect "$OUT/flight2_prev.txt" "remote A1 \(0x42, rear up\)" "the previous boot's log: the key"
# Everything saved, over the network (kilo fetch): boot 1 from the card with its log, boot 2 (this one) live.
KPY -m kilo.cli --host "$F" fetch --out "$REC/netfetch" | tee "$OUT/flight2_fetch.txt"
expect "$OUT/flight2_fetch.txt" "boot 1: [0-9]+ bytes, [0-9]+ blocks, 3 runs -> .*rec-card-b1\.krec$" "kilo fetch: boot 1 from the card"
expect "$OUT/flight2_fetch.txt" "boot 1: saved log -> .*kilo-card-b1\.log" "kilo fetch: boot 1's saved log"
expect "$OUT/flight2_fetch.txt" "boot 2: [0-9]+ bytes, .*rec-card-b2\.krec \(live" "kilo fetch: boot 2, live"
KPY -m kilo.cli --host "$F" fetch --out "$REC/netfetch" > "$OUT/flight2_fetch2.txt"
expect "$OUT/flight2_fetch2.txt" "already in .*, left as they are: boot 1$" "kilo fetch again: boot 1 left as it is"
KPY -m kilo.cli --host "$F" status > "$OUT/flight2_status.txt"
expect "$OUT/flight2_status.txt" "saved +this is boot 2; the card holds 1 earlier boots" "kilo status --host: the card's boots"
expect "$OUT/flight2_status.txt" "card +body.json: none" "kilo status --host: no body.json on this card"
wait_mind "$OUT/host_flight2.log"
stop_body
trap - EXIT
# The card in a laptop's reader: kilo card --status lists what was saved, --fetch copies it for the analysis.
KPY -m kilo.cli card "$REC/card" --force-dir --force --status --lines 1000 > "$OUT/card_status.txt" 2> /dev/null
expect "$OUT/card_status.txt" "boot 1: [0-9]+ block files, [0-9.]+ MB, a saved log" "kilo card --status: boot 1's files"
expect "$OUT/card_status.txt" "the last [0-9]+ lines of boot 2's saved log" "kilo card --status: the newest saved log"
expect "$OUT/card_status.txt" "card: 3 runs of earlier boots listed" "kilo card --status: the saved log's tail"
KPY -m kilo.cli card "$REC/card" --force-dir --force --fetch --out "$REC/cardfetch" 2> /dev/null | tee "$OUT/card_fetch.txt"
expect "$OUT/card_fetch.txt" "boot 1: [0-9]+ bytes, [0-9]+ blocks, 3 runs -> .*rec-card-b1\.krec" "kilo card --fetch: boot 1"
CREC="$(ls "$REC"/cardfetch/run-b1-*-trick-2.krec)"
KPY -m kilo.cli log trick "$CREC" > "$OUT/card_trick.txt"
expect "$OUT/card_trick.txt" "trick run 2: rear_up, mind" "kilo log trick on the card's run"
expect "$REC/cardfetch/kilo-card-b1.log" "remote A1 \(0x42, rear up\)" "kilo card --fetch: boot 1's saved log"
# The same boot by card and by network: the same files, byte for byte (kilo.recordings).
ls "$REC/cardfetch" | grep -E -- "-b1([-.])" | sort > "$OUT/card_b1.txt"
ls "$REC/netfetch" | grep -E -- "-b1([-.])" | sort > "$OUT/net_b1.txt"
cmp "$OUT/card_b1.txt" "$OUT/net_b1.txt" || { echo "FAILED: boot 1's files by card and by network differ"; diff "$OUT/card_b1.txt" "$OUT/net_b1.txt"; exit 1; }
[ "$(wc -l < "$OUT/card_b1.txt")" -ge 4 ] || { echo "FAILED: boot 1: too few files"; cat "$OUT/card_b1.txt"; exit 1; }
while read -r f; do cmp "$REC/cardfetch/$f" "$REC/netfetch/$f" || { echo "FAILED: $f differs by card and by network"; exit 1; }; done < "$OUT/card_b1.txt"
echo "   boot 1 by card and by network: $(wc -l < "$OUT/card_b1.txt") files, the same bytes"
# ---- Kilo measures himself: C5 twice on the Python virtual body's walking physics --------
# Its centre of mass 4 mm behind the hand measurement (where the routine's sweeps were placed: the model's own
# correction is taken off) and 3 mm right, and its IMU 1.5 / -2 deg off; the routine runs in kilo-mind-host,
# kilo measure fetch downloads the run and fits it: the fit must find them.
echo "== self-measurement: C5 twice on the virtual body's physics, kilo measure fetch --host (download and fit)"
DCOM_X="$(PYTHONPATH="$REPO/mind" "$PYTHON" -c 'from kilo.planner.model import BodyModel; print(-4 - BodyModel().com_dx_mm)')"
start_body "$OUT/vbody_measure.log" env PYTHONPATH="$REPO/mind" "$PYTHON" -u "$HERE/tests/measure_body.py" \
    --dcom "$DCOM_X" -3 0 --imu 1.5 -2 --c5-at 1.5 --c5-again-at 4
trap stop_body EXIT
MEAS="$OUT/measure"
rm -rf "$MEAS"
run_mind "$OUT/host_measure.log" --remote --seed 3 --authorized-keys "$KEYS" --listen 127.0.0.1:0 --duration 200
trap 'kill $MIND_PID 2>/dev/null || true; stop_body' EXIT
wait_listening "$OUT/host_measure.log"; MPORT="$PORT"
for _ in $(seq 1 760); do grep -Eq "measure: (done|stopped|.*off the model|tilted|the body)" "$OUT/host_measure.log" && break; sleep 0.25; done
sleep 3                       # the run's post-roll
KPY -m kilo.cli --host "127.0.0.1:$MPORT" runs > "$OUT/measure_runs.txt"
KPY -m kilo.cli --host "127.0.0.1:$MPORT" measure fetch --out "$MEAS" 2>&1 | tee "$OUT/measure_fit.txt"
kill "$MIND_PID" 2>/dev/null || true; wait "$MIND_PID" 2>/dev/null || true
stop_body
trap - EXIT
grep -E "remote C5|measure" "$OUT/host_measure.log" | sed 's/^/   /' | head -12
expect "$OUT/host_measure.log" "remote C5 \(0x90, calibration posture\): standing, measuring \(about 2 minutes; any key stops it\)" "C5 twice started it"
expect "$OUT/host_measure.log" "measure: done \([0-9]+ ticks, [0-9]+ s, 8 tips\)" "it ran to its end, every sweep tipped"
expect "$OUT/measure_runs.txt" "self-measurement \(C5 twice\)" "kilo runs lists it"
expect "$OUT/measure_fit.txt" "measure [0-9]+: [0-9]+ bytes in [0-9.]+ s -> .*run-[0-9-]+-measure-[0-9]+\.krec" "fetched (the run after the engine's move up to STAND)"
expect "$OUT/measure_fit.txt" "^com_x +mm" "the fit's table"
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

echo "== finding Kilo by name: kilo find --ask against the mind's mDNS responder (build/mdns-host, loopback)"
MDNS_OUT="$OUT/mdns_host.out"
"$HERE/build/mdns-host" --name kilo --address 192.168.88.9 --build 2d7789e1 --duration 20 > "$MDNS_OUT" 2> "$OUT/mdns_host.log" &
MDNS_PID=$!
for _ in $(seq 1 100); do grep -q "^mdns-host port" "$MDNS_OUT" && break; sleep 0.05; done
MDNS_PORT="$(awk '/^mdns-host port/ {print $3}' "$MDNS_OUT")"
[ -n "$MDNS_PORT" ] || { echo "FAILED: mdns-host did not claim its name"; kill "$MDNS_PID"; exit 1; }
KPY -m kilo.cli find --ask "127.0.0.1:$MDNS_PORT" --json > "$OUT/find.json"
kill "$MDNS_PID"; wait "$MDNS_PID" 2>/dev/null || true
"$PYTHON" - "$OUT/find.json" <<'EOF'
import json, sys
f = json.load(open(sys.argv[1]))
assert [(x["name"], x["address"], x["port"], x["build"]) for x in f] == [("kilo.local", "192.168.88.9", 5300, "2d7789e1")], f
print(f"   kilo find: {f[0]['name']} {f[0]['address']} port {f[0]['port']} build {f[0]['build']} ({f[0]['via']})")
EOF

echo "== intents: kilo-mind-host against the virtual body (B6 from LIMP, A7, B6)"
start_ctl_body "$OUT/vbody_intent.log"
trap stop_body EXIT
run_mind "$OUT/host_intent.log" --remote --seed 3 --duration 20
sleep 2
ctl ir 0x02                   # B6 from LIMP: REST first (a move is refused in LIMP), then the engine's move
sleep 6
ctl ir 0xA2                   # A7: be RESTING
sleep 4.5
ctl ir 0x02                   # B6: be STANDING
wait_mind "$OUT/host_intent.log"
stop_body
trap - EXIT
grep -E " state: | intent: " "$OUT/host_intent.log"
expect "$OUT/host_intent.log" "state estimate on; stand, sit and rest are the engine's moves" "intents, always"
expect "$OUT/host_intent.log" "state: MOVING -> RESTING \(pitch \+0\.0 roll \+0\.0, asked none" "limp at the start reads RESTING"
expect "$OUT/host_intent.log" "intent: be STANDING \(remote B6; he is RESTING\)" "B6 is an intent"
expect "$OUT/host_intent.log" "intent: the servos are off: REST first" "REST before a move from LIMP"
expect "$OUT/host_intent.log" "intent: step 1: RESTING -> STANDING by the engine's move \(hind shoulders\+hind knees, then front" "the engine's move from REST, the hind legs first"
expect "$OUT/host_intent.log" "trick be_standing: DONE after" "the body played it"
# (the virtual body reads level; the model expects the 2.3 deg of Kilo's sensor: confidence 91, not 100)
expect "$OUT/host_intent.log" "state: MOVING -> STANDING \(pitch \+0\.0 roll \+0\.0, asked stand, confidence (9[0-9]|100)\)" "the estimate saw him stand"
expect "$OUT/host_intent.log" "intent: STANDING reached \(1 step" "STANDING reached"
expect "$OUT/host_intent.log" "intent: step 1: STANDING -> RESTING by the engine's move \(front shoulders\+front knees, then hind" "A7's move, the front first"
expect "$OUT/host_intent.log" "intent: RESTING reached \(1 step" "RESTING reached"
if grep -E "intent: .*(given up|meant to end)" "$OUT/host_intent.log"; then
    echo "FAILED: an intent failed a step or gave up"; cat "$OUT/host_intent.log"; exit 1
fi
echo "   intents: stood from LIMP and from REST by the model's moves, rested, stood"

wait_line() {  # wait_line <log> <grep -E pattern> <seconds>: until the mind logs it
    for _ in $(seq 1 $(( $3 * 20 ))); do
        grep -Eq "$2" "$1" && return 0
        sleep 0.05
    done
    echo "FAILED: no '$2' in $3 s"; cat "$1"; exit 1
}

echo "== righting: kilo-mind-host against the virtual body (B1 standing: refused; a fall onto his right side: lying still, he gets up by himself over his right side, caught, standing; again onto his left and staying there: three tries stopped by the watch, limp, and no more)"
start_ctl_body "$OUT/vbody_righting.log"
trap stop_body EXIT
run_mind "$OUT/host_righting.log" --remote --seed 3 --duration 52
sleep 2
ctl ir 0x02                   # B6: be STANDING (from LIMP: REST first, then the engine's move up)
sleep 6
ctl ir 0x4A                   # B1 standing: refused
sleep 3                       # (past the first 10 s, when the state estimate is not trusted with it)
ctl att 0 -100                # he falls onto his right side: FELL; still: LYING (REST, then LIMP)
wait_line "$OUT/host_righting.log" "by the get-up: a throw over his right side, wind-up 100% \(try 1 of 3" 15
sleep 0.2                     # by himself after lying still: REST first, the fall reflex holds him, then the get-up
ctl att 173 -179              # (the virtual body cannot roll: the script puts him where the model has the wind-up
sleep 0.8                     # roll him, on his back, then past his side as the throw ends: 0.82 s of wind-up,
ctl att 0 -40                 # 0.32 s of throw)
sleep 1.0
ctl att 0 0
sleep 6.0
ctl att 0 100                 # onto his left side, and he stays there: by himself, three tries (each wind-up
                              # leaves him on his side, where the model has him on his back: the watch stops it
                              # before the throw), then limp, and he does not start again by himself
wait_mind "$OUT/host_righting.log"
stop_body
trap - EXIT
grep -E " righting| state: | intent: |FELL|LYING|trick pop" "$OUT/host_righting.log"
expect "$OUT/host_righting.log" "righting: lying still on a side or his back for 2 s he gets up by himself" "righting is standard"
expect "$OUT/host_righting.log" "righting refused: he is STANDING: the get-up is only from a side or his back" "B1 refused standing"
expect "$OUT/host_righting.log" "event FELL arg=-1" "the fall tripped"
expect "$OUT/host_righting.log" "event LYING arg=-1" "the body laid him down (no get-up of its own)"
expect "$OUT/host_righting.log" "righting: he has lain ON_RIGHT_SIDE and still for [0-9]+ ms: he gets up by himself" "by himself, lying still"
expect "$OUT/host_righting.log" "intent: be STANDING \(automatic; he is ON_RIGHT_SIDE\)" "the intent, asked by the mind"
expect "$OUT/host_righting.log" "intent: the servos are off: REST first" "from LIMP: REST first"
expect "$OUT/host_righting.log" "intent: step [0-9]: ON_RIGHT_SIDE -> STANDING by the get-up: a throw over his right side, wind-up 100% \(try 1 of 3" "the get-up over his right side"
expect "$OUT/host_righting.log" "trick pop: gate 0 \(still\) met" "it waited for him to lie still before the throw"
expect "$OUT/host_righting.log" "trick pop: gate 1 \(past his side\) met" "the catch waited until he was past his side"
expect "$OUT/host_righting.log" "intent: get-up try 1 over his right side: .* catch met" "the try's report"
expect "$OUT/host_righting.log" "trick pop: DONE after" "the body played it"
expect "$OUT/host_righting.log" "intent: STANDING reached" "STANDING reached"
expect "$OUT/host_righting.log" "righting: he has lain ON_LEFT_SIDE and still for [0-9]+ ms: he gets up by himself" "by himself again, on his left"
expect "$OUT/host_righting.log" "intent: step [0-9]: ON_LEFT_SIDE -> STANDING by the get-up: a throw over his left side, wind-up 100% \(try 1 of 3" "then over his left side"
expect "$OUT/host_righting.log" "intent: step [0-9]: ON_LEFT_SIDE -> STANDING by the get-up: a throw over his right side, wind-up 100% \(try 2 of 3" "try 2 over the other side"
expect "$OUT/host_righting.log" "intent: step [0-9]: ON_LEFT_SIDE -> STANDING by the get-up: a throw over his left side, wind-up 0% \(try 3 of 3" "try 3 over the side that came closer, rc's own wind-up"
expect "$OUT/host_righting.log" "trick pop: (off the path in the wind-up|OFF BALANCE at 0\.[5-9][0-9] s in frame [01])" "a wind-up that leaves him off the model's lying rest stops the try before the throw"
expect "$OUT/host_righting.log" "intent: righting gave up: he is left LIMP on the floor" "limp after three"
expect "$OUT/host_righting.log" "signal gave_up why=righting gave up" "the eyes say it gave up"
expect "$OUT/host_righting.log" "righting: he is ON_LEFT_SIDE, not by himself yet: this spell's get-up is over" "and not again by himself"
[ "$(grep -c "he gets up by himself (as B1)" "$OUT/host_righting.log")" -eq 2 ] ||
    { echo "FAILED: the automatic get-up did not start exactly twice"; cat "$OUT/host_righting.log"; exit 1; }
echo "   righting: refused standing; by himself got up from the right side over it (on his back as the model said, caught past his side), stood; from the left three different tries, each stopped off the model, then limp, and no fourth"

echo "== all kernel host tests passed"
