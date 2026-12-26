#!/usr/bin/env bash
# Every suite over this checkout: the check before a merge, a card write or an update. One line for each suite
# (PASS or FAIL, its time and what it says of itself), then the commit it was run on. The whole output of each is in
# build/check-all/ at the top of the checkout. The exit status is 0 only when every suite passed.
#
#   tools/check-all.sh            everything
#   tools/check-all.sh kernel     only the suites named: protocol board size kernel pi python
#   PYTHON=/path/to/python        the interpreter (default: this checkout's .venv, else that of the checkout a git
#                                 worktree belongs to)
#
# What runs together: the protocol tests, the board's tests, the board's size check, the kernel's tests on the laptop
# and the clean Pi build each have a build folder of their own. The Python suite runs after the kernel's tests: it
# builds and reads engine-judge and the recordings of the kernel's tests in the same folder (kernel/host/build), and
# both want every processor.
set -uo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$REPO" || exit 2
if [ -z "${PYTHON:-}" ]; then
    PYTHON="$REPO/.venv/bin/python"
    [ -x "$PYTHON" ] || PYTHON="$(cd "$(git rev-parse --git-common-dir)/.." && pwd)/.venv/bin/python"
fi
[ -x "$PYTHON" ] || { echo "check-all: no Python at $PYTHON (PYTHON=/path/to/python)"; exit 2; }
export PYTHON PYTHONPATH="$REPO/mind" PATH="$(dirname "$PYTHON"):$PATH"

ALL="protocol board size kernel pi python"
WANT="${*:-$ALL}"
for s in $WANT; do
    [[ " $ALL " == *" $s "* ]] || { echo "check-all: no suite '$s' (the suites: $ALL)"; exit 2; }
done
OUT="$REPO/build/check-all"
rm -rf "$OUT"
mkdir -p "$OUT/tmp"

pi_build() {
    rm -rf kernel/build && make -C kernel -j"$(nproc)" || return 1
    echo "image $(stat -c %s kernel/build/kernel7.img) bytes, $(grep -c 'warning:' "$OUT/pi.txt") warnings"
}

suite() {  # one suite; the board's tests take their build folders from TMPDIR
    case "$1" in
        protocol) bash protocol/test.sh ;;
        board) TMPDIR="$OUT/tmp" bash body/tools/host_tests.sh ;;
        size) TMPDIR="$OUT/tmp" bash body/tools/size_check.sh ;;
        kernel) bash kernel/host/test.sh ;;
        pi) pi_build ;;
        python) cd mind && "$PYTHON" -m pytest -q -n 8 -p no:cacheprovider ;;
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
kernel=""
for s in $WANT; do
    [ "$s" != python ] || continue
    run "$s" &
    [ "$s" != kernel ] || kernel=$!
done
[ -z "$kernel" ] || wait "$kernel"
[[ " $WANT " != *" python "* ]] || run python &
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
