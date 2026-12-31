#!/usr/bin/env bash
# card.sh: Kilo's SD card in this server's reader, start to finish: his recordings moved into data/, this checkout's
# build written, the card unmounted. (On the laptop the reader is Windows': tools/card-via-windows.sh.)
#
#   tools/card.sh            move the recordings, write the build, unmount
#   tools/card.sh fetch      only move the recordings, and unmount
#   tools/card.sh status     what the card holds; nothing is changed
#
# A recording is deleted from the card only when data/ has that boot and the fetch reported no trouble. His map
# (kilomap/) stays on the card. What the recordings teach is worked out another time: python -m kilo.logs refresh.
# CARD=DIR: where /etc/fstab mounts it (default /mnt/kilo-card). DATA=DIR: the recordings folder (default data/). PYTHON: as tools/check-all.sh has it.
set -euo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
CARD="${CARD:-/mnt/kilo-card}"
DATA="${DATA:-$REPO/data}"
WHAT="${1:-all}"
case "$WHAT" in all | fetch | status) ;; *) sed -n '2,12p' "$0"; exit 2 ;; esac
cd "$REPO"
PYTHON="${PYTHON:-$(cd "$(git rev-parse --git-common-dir)/.." && pwd)/.venv/bin/python}"
kilo_card() { PYTHONPATH="$REPO/mind" "$PYTHON" -c 'import sys; from kilo.cli import main; sys.exit(main(["card", *sys.argv[1:]]))' "$CARD" ${KILO_CARD_FLAGS:-} --out "$DATA" "$@"; }

mounted=
finish() {
    [ -n "$mounted" ] || return 0
    cd / && sync && umount "$CARD" && echo "The card is unmounted: you can take it out." && return 0
    echo "The card is STILL MOUNTED at $CARD: do not take it out (umount $CARD)."
}
trap finish EXIT
if ! mountpoint -q "$CARD"; then
    mount "$CARD" || { echo "No card: is it in the reader? (lsblk shows a partition named BOOTFS when it is)"; exit 1; }
fi
mounted=1
[ -f "$CARD/kernel7.img" ] || { echo "$CARD does not look like Kilo's card (no kernel7.img): nothing was changed"; exit 1; }

if [ "$WHAT" = status ]; then
    kilo_card --status --lines 5
    exit 0
fi

echo "== his recordings"
kilo_card --fetch --learn-later
for boot in $(find "$CARD/kilorec" -name 'b[0-9]*-s*.krc' -printf '%f\n' | sed 's/-s.*//' | sort -u); do
    n=$((10#${boot#b}))
    if [ -s "$DATA/rec-card-b$n.krec" ] && [ -s "$DATA/kilo-card-b$n.log" ]; then
        # (his next start is numbered above the newest file here, so the marker goes on first)
        printf 'the highest boot data/ knew when this card was fetched; the next is numbered above it, or above the newest on the card\n' > "$CARD/kilorec/$boot.known"
        rm -f "$CARD/kilorec/$boot.log" "$CARD/kilorec/$boot.run" "$CARD/kilorec/$boot"-s*.krc
        echo "boot $n: in data/, deleted from the card"
    else
        echo "boot $n: NOT in data/, left on the card"
    fi
done

if [ "$WHAT" = all ]; then
    echo "== the build"
    [ -z "$(git status --porcelain --untracked-files=no -- ':!data')" ] || echo "note: this checkout has changes that are not committed; the card gets them"
    kilo_card
    echo "Written: build $(git rev-parse --short=8 HEAD)"
fi
