#!/usr/bin/env bash
# card.sh: Kilo's SD card in this computer's reader (Linux: the server or the laptop), start to finish.
#
#   tools/card.sh write-build                    put this checkout's build on the card; his recordings stay on it
#   tools/card.sh move-recordings                copy his recordings into data/, then DELETE them from the card
#   tools/card.sh move-recordings write-build    both, the recordings first
#   tools/card.sh show                           what the card holds; nothing is changed
#   tools/card.sh                                this help; nothing is changed
#
# Each ends by unmounting the card.
#
# A recording is deleted from the card only when data/ and ~/kilo-logs give it back byte for byte. His map
# (kilomap/) stays on the card. What the recordings teach is worked out another time: python -m kilo.logs refresh.
# What of a recording his room could be drawn from is kept in ~/kilo-logs of the computer that fetches it, and only
# there.
#
# The card is found by its name (BOOTFS), wherever the desktop has mounted it; else it is mounted by /etc/fstab's line
# for /mnt/kilo-card, or by udisksctl. CARD=DIR: it is mounted there. DATA=DIR: the recordings folder (default data/).
# PYTHON: as tools/check-all.sh has it.
set -euo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
CARD="${CARD:-}"
DATA="${DATA:-$REPO/data}"
help() { sed -n '2,/^set /{/^set /!s/^# \{0,1\}//p}' "$0"; [ $# -eq 0 ] || printf '\n%s\n' "$*"; exit 2; }
[ $# -gt 0 ] || help
move='' write='' show=''
for word in "$@"; do
    case "$word" in
        move-recordings) move=1 ;;
        write-build) write=1 ;;
        show) show=1 ;;
        *) help "No such command: $word. Nothing was changed." ;;
    esac
done
cd "$REPO"
PYTHON="${PYTHON:-$(cd "$(git rev-parse --git-common-dir)/.." && pwd)/.venv/bin/python}"
[ -x "$PYTHON" ] || { echo "No Python at $PYTHON: this computer is not set up yet (docs/setup.md, \"A fresh machine\"). Nothing was changed."; exit 1; }
export PATH="$(dirname "$PYTHON"):$HOME/.local/bin:$PATH"
kilo_card() { PYTHONPATH="$REPO/tools" "$PYTHON" -c 'import sys; from kilo.cli import main; sys.exit(main(["card", *sys.argv[1:]]))' "$CARD" ${KILO_CARD_FLAGS:-} --out "$DATA" "$@"; }

mounted='' part='' result='Something went wrong: read the lines above. The build was NOT written.'
finish() {
    echo
    echo "$result"
    [ -n "$mounted" ] || return 0
    cd / && sync
    if umount "$CARD" 2>/dev/null || { [ -n "$part" ] && udisksctl unmount -b "$part" >/dev/null 2>&1; }; then
        echo "The card is unmounted: you can take it out."
    else
        echo "The card is STILL MOUNTED at $CARD: do not take it out yet. Close what uses it, then: umount $CARD"
    fi
}
trap finish EXIT
no_card() { result="$1 Nothing was changed."; exit 1; }

if [ -z "$CARD" ]; then
    part="$(lsblk -rno PATH,LABEL | awk 'tolower($2) == "bootfs" { print $1; exit }')"
    [ -n "$part" ] || no_card "No card: is it in the reader? Take it out and in again, wait five seconds, and try again."
    CARD="$(findmnt -no TARGET "$part" | head -n 1 || true)"
    if [ -z "$CARD" ]; then
        if grep -q '^[^#]*[[:space:]]/mnt/kilo-card[[:space:]]' /etc/fstab; then
            mount /mnt/kilo-card || no_card "The card would not mount: does the LABEL= in /etc/fstab match its name ($(lsblk -no LABEL "$part"))?"
        else
            command -v udisksctl >/dev/null || no_card "The card is not mounted, and this computer has neither a line for it in /etc/fstab nor udisksctl."
            udisksctl mount -b "$part" >/dev/null || no_card "The card would not mount."
        fi
        CARD="$(findmnt -no TARGET "$part" | head -n 1)"
    fi
elif ! mountpoint -q "$CARD"; then
    no_card "$CARD is not a mounted card."
fi
mounted=1
[ -f "$CARD/kernel7.img" ] || no_card "$CARD does not look like Kilo's card (no kernel7.img)."

if [ -n "$show" ]; then
    kilo_card --status --lines 5
    result="Nothing was changed."
    exit 0
fi

if [ -n "$move" ]; then
    echo "== his recordings"
    kilo_card --fetch --learn-later
    # (why each boot may not go, or nothing: a check that fails ends it here, with nothing deleted)
    boots="$(PYTHONPATH="$REPO/tools" "$PYTHON" -c 'import sys; from pathlib import Path; from kilo.cli_card import saved
for n, why in saved(Path(sys.argv[1]), Path(sys.argv[2])).items(): print(n, " ".join(why.split()), sep="\t")' "$CARD" "$DATA")"
    left=''
    while IFS=$'\t' read -r n why; do
        [ -n "$n" ] || continue
        boot="$(printf 'b%05d' "$n")"
        if [ -z "$why" ]; then
            # (his next start is numbered above the newest file here, so the marker goes on first)
            printf 'the highest boot data/ knew when this card was fetched; the next is numbered above it, or above the newest on the card\n' > "$CARD/kilorec/$boot.known"
            rm -f "$CARD/kilorec/$boot.log" "$CARD/kilorec/$boot.run" "$CARD/kilorec/$boot"-s*.krc
            echo "boot $n: saved on this computer byte for byte, deleted from the card"
        else
            echo "boot $n: left on the card: $why"
            left="$left $n"
        fi
    done <<< "$boots"
    [ -z "$left" ] || { result="Boots LEFT on the card, not saved whole here:$left. No build was written."; exit 1; }
    result="The recordings were moved. No build was written."
fi

if [ -n "$write" ]; then
    echo "== the build"
    [ -z "$(git status --porcelain --untracked-files=no -- ':!data')" ] || echo "note: this checkout has changes that are not committed; the card gets them"
    result='Something went wrong: read the lines above. The build was NOT written.'
    kilo_card
    result="WRITTEN: build $(git rev-parse --short=8 HEAD) is on the card."
fi
