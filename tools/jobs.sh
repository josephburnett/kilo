#!/usr/bin/env bash
# tools/jobs.sh MB: how many jobs of MB megabytes to run at once here: what the free memory holds, at least one, at
# most one a processor. Linux kills whole sessions when the memory runs out, so memory sets it, not the processors.
free="$(awk '/^MemAvailable:/ {print int($2 / 1024)}' /proc/meminfo)"
n=$((${free:-2048} / $1)) max="$(nproc 2>/dev/null || echo 2)"
[ "$n" -le "$max" ] || n="$max"
[ "$n" -ge 1 ] || n=1
echo "$n"
