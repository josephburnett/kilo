#!/bin/bash
# Kilo's SD card from WSL when it is NOT mounted in Linux (no sudo password at
# hand, or the /mnt/e mount went stale): the same thing as `kilo card`, with
# Windows doing the copying.
#
#   tools/card-via-windows.sh write [NAME=VALUE ...]   build and write (e.g. KILO_SOUND=0)
#   tools/card-via-windows.sh status                   what the Pi left on the card
#   tools/card-via-windows.sh fetch                    recordings -> the repository's data/
#   DRIVE=F tools/card-via-windows.sh ...              another drive letter (default E)
#
# How: the card's files are copied to a staging folder, `kilo card --force`
# runs on that folder (--force because it is not a mount point), and for
# `write` the changes it made there (its --steps list, in its order) are made
# on the card: each file written under its temporary name, compared by
# SHA-256 with the staged one, then renamed over the old one; each file it
# removed, removed. Nothing is carried from the old card to the new build but
# its boot count: the repository's build is all of Kilo.
#
# `write` builds the Pi kernel from an empty build folder: an
# incremental build can produce a kernel whose objects disagree about a
# header.
set -euo pipefail

REPO="$(cd "$(dirname "$0")/.." && pwd)"
DRIVE="${DRIVE:-E}"
KILO="${KILO:-$REPO/.venv/bin/kilo}"
cmd="${1:-}"; shift || true

ps() { powershell.exe -NoProfile -ExecutionPolicy Bypass "$@" | tr -d '\r'; }

# Kilo's card, or an empty one (a fresh card is written like any other): never a drive holding something else.
ps -Command "if (-not (Test-Path ${DRIVE}:\\)) { exit 3 }; if (-not (Test-Path ${DRIVE}:\\kernel7.img) -and (Get-ChildItem ${DRIVE}:\\ -Force | Where-Object { \$_.Name -ne 'System Volume Information' })) { exit 3 }" \
  || { echo "drive ${DRIVE}: is neither Kilo's card (no kernel7.img) nor an empty one: is the card in the reader? (DRIVE=F for another letter)" >&2; exit 1; }

# On disk, never /tmp: that is memory here, and a boot with pictures is larger than the memory free.
STAGE="$(mktemp -d "${TMPDIR:-$REPO/build}/kilo-card.XXXXXX")"
trap 'rm -rf "$STAGE"' EXIT
mkdir -p "$STAGE/kilorec"
WSTAGE="$(wslpath -w "$STAGE")"

# The card as `kilo card` wants to see it: its top-level files (what kilo.cli_card compares, replaces or
# removes) and the boot count (kilorec/*.known); the recordings only when they are read.
ps -Command "\$ErrorActionPreference='Stop'
  Get-ChildItem -File ${DRIVE}:\\ | Copy-Item -Destination '$WSTAGE'
  if (Test-Path ${DRIVE}:\\kilorec\\*.known) { Copy-Item ${DRIVE}:\\kilorec\\*.known '$WSTAGE\\kilorec' -Force }"

case "$cmd" in
status|fetch)
  ps -Command "if (Test-Path ${DRIVE}:\\kilorec) { Copy-Item ${DRIVE}:\\kilorec\\* '$WSTAGE\\kilorec' -Force }"
  # (his map: a fetch backs it up outside the repository, kilo.recordings.keep_map; it stays on the card)
  mkdir -p "$STAGE/kilomap"
  ps -Command "if (Test-Path ${DRIVE}:\\kilomap\\map.kmap) { Copy-Item ${DRIVE}:\\kilomap\\map.kmap '$WSTAGE\\kilomap' -Force }"
  SPACE=()   # the staging folder is not the card: its size said
  if [ "$cmd" = status ]; then
    size="$(ps -Command "(Get-Volume -DriveLetter ${DRIVE}).Size" | tr -cd '0-9')"
    [ -z "$size" ] || SPACE=(--space "$size")
  fi
  "$KILO" card "$STAGE" "--$cmd" --force "${SPACE[@]}" "$@"
  ;;
write)
  [ -f "$STAGE/kernel7.img" ] && cp "$STAGE/kernel7.img" "$STAGE/.card-kernel"   # none on an empty card
  rm -rf "$REPO/kernel/build"
  "$KILO" card "$STAGE" --force --steps "$STAGE/.card-steps" "$@"
  cat > "$STAGE/write.ps1" <<EOF
\$ErrorActionPreference = 'Stop'
function FHash(\$p) { (Get-FileHash -Algorithm SHA256 \$p).Hash }   # not "H": that is Get-History
\$s = '$WSTAGE'; \$d = '${DRIVE}:'
if ((Test-Path "\$d\\kernel7.img") -ne (Test-Path "\$s\\.card-kernel")) { throw 'the card changed since it was staged' }
if ((Test-Path "\$d\\kernel7.img") -and (FHash "\$d\\kernel7.img") -ne (FHash "\$s\\.card-kernel")) { throw 'the card changed since it was staged' }
foreach (\$line in Get-Content "\$s\\.card-steps") {
  \$op, \$name, \$tmp = \$line -split ' '
  \$n = \$name -replace '/', '\\'
  if (\$op -eq 'remove') {
    if (Test-Path "\$d\\\$n") { Remove-Item "\$d\\\$n"; "\${name}: removed" }
  } elseif (\$op -eq 'write') {
    \$t = \$tmp -replace '/', '\\'
    if (\$name -like '*/*') { New-Item -ItemType Directory -Force (Split-Path "\$d\\\$n") | Out-Null }
    Copy-Item "\$s\\\$n" "\$d\\\$t" -Force
    if ((FHash "\$d\\\$t") -ne (FHash "\$s\\\$n")) { throw "\$tmp on the card differs from the build" }
    Move-Item -Force "\$d\\\$t" "\$d\\\$n"
    if ((FHash "\$d\\\$n") -ne (FHash "\$s\\\$n")) { throw "\$name on the card differs from the build" }
    "\${name}: on the card, verified"
  } else { throw "unknown step: \$line" }
}
EOF
  ps -File "$(wslpath -w "$STAGE/write.ps1")"
  echo "Done. Eject drive ${DRIVE}: in Windows (the tray's \"Safely Remove\") before taking the card out."
  ;;
*)
  sed -n '2,10p' "$0" | sed 's/^# \?//' >&2; exit 2 ;;
esac
