#!/usr/bin/env bash
# Every suite over this checkout: the check before a merge, a card write or an update. One line for each suite
# (PASS or FAIL, its time and what it says of itself), then the commit it was run on. The whole output of each is in
# build/check-all/ at the top of the checkout. The exit status is 0 only when every suite passed.
#
#   tools/check-all.sh              everything, one suite after another
#   tools/check-all.sh kernel pi    only the suites named: protocol board size pi kernel python
#   TOGETHER=1 tools/check-all.sh   the suites that can share a machine side by side: for one with memory to spare
#   JOBS=N                          jobs at once in the kernel's tests and the Pi build (default: tools/jobs.sh)
#   WORKERS=N                       the Python suite's processes (default: one for each 800 MB free, at most 8)
#   PYTHON=/path/to/python          the interpreter (default: this checkout's .venv, else that of the checkout a git
#                                   worktree belongs to)
#
# Every suite but the Python one has a build folder of its own, so TOGETHER runs those side by side. The Python suite
# comes after the kernel's tests: it brings the core library (make core) up to date in their folder
# (kernel/host/build), once, before its processes start, and reads their recordings there. The memory is
# what limits it all, so one check-all runs at a time over every worktree of this repository: a second waits for
# the first.
set -uo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$REPO" || exit 2
if [ -z "${PYTHON:-}" ]; then
    PYTHON="$REPO/.venv/bin/python"
    [ -x "$PYTHON" ] || PYTHON="$(cd "$(git rev-parse --git-common-dir)/.." && pwd)/.venv/bin/python"
fi
[ -x "$PYTHON" ] || { echo "check-all: no Python at $PYTHON (PYTHON=/path/to/python)"; exit 2; }
export PYTHON PYTHONPATH="$REPO/tools" PATH="$(dirname "$PYTHON"):$PATH"

ALL="protocol board size pi kernel python"
WANT="${*:-$ALL}"
for s in $WANT; do
    [[ " $ALL " == *" $s "* ]] || { echo "check-all: no suite '$s' (the suites: $ALL)"; exit 2; }
done
exec 9> "$(git rev-parse --git-common-dir)/check-all.lock"
flock -n 9 || { echo "waiting for another check-all on this machine"; flock 9; }
OUT="$REPO/build/check-all"
rm -rf "$OUT"
mkdir -p "$OUT/tmp"

pi_build() {
    rm -rf kernel/build && make -C kernel -j"${JOBS:-$(bash tools/jobs.sh 1200)}" || return 1
    echo "image $(stat -c %s kernel/build/kernel7.img) bytes, $(grep -c 'warning:' "$OUT/pi.txt") warnings"
}

suite() {  # one suite; the board's tests take their build folders from TMPDIR
    case "$1" in
        protocol) bash protocol/test.sh ;;
        board) TMPDIR="$OUT/tmp" bash body/tools/host_tests.sh ;;
        size) TMPDIR="$OUT/tmp" bash body/tools/size_check.sh ;;
        kernel) bash kernel/host/test.sh ;;
        pi) pi_build ;;
        python)
            local n="${WORKERS:-$(bash tools/jobs.sh 800)}"
            [ "$n" -le 8 ] || n=8
            cd tools && "$PYTHON" -m pytest -q -n "$n" -p no:cacheprovider ;;
    esac
}

run() {
    local t0=$SECONDS verdict=PASS
    (suite "$1") > "$OUT/$1.txt" 2>&1 || verdict=FAIL
    echo "$verdict" > "$OUT/$1.verdict"
    printf '%s  %-9s %4d s  %s\n' "$verdict" "$1" $((SECONDS - t0)) "$(grep -v '^ *$' "$OUT/$1.txt" | tail -1 | cut -c1-110)"
}

T0=$SECONDS
trap 'jobs -p | xargs -r kill 2>/dev/null; exit 130' INT TERM
for s in $WANT; do
    if [ "$s" = python ]; then wait; fi
    if [ -n "${TOGETHER:-}" ] && [ "$s" != python ]; then run "$s" & else run "$s"; fi
done
wait

failed=""
for s in $WANT; do
    [ "$(cat "$OUT/$s.verdict" 2>/dev/null)" = PASS ] || failed="$failed $s"
done
commit="$(git rev-parse --short HEAD)$([ -z "$(git status --porcelain)" ] || echo ' with changes not committed')"
if [ -n "$failed" ]; then
    echo "FAIL:$failed in $((SECONDS - T0)) s, commit $commit; the output: $OUT/NAME.txt"
    exit 1
fi
echo "PASS: $WANT in $((SECONDS - T0)) s, commit $commit"
