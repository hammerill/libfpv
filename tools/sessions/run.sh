#!/usr/bin/env bash
# Runs the whole pipeline on one or more sessions: sync, markers, report (docs/SESSIONS.md).
#   tools/sessions/run.sh data/sessions/<session> [...]
#   tools/sessions/run.sh --step markers data/sessions/<session>   (one step: sync|markers|render)
# Each step runs under a memory cap (MEMORY_MAX, default 6000M) when systemd-run is available,
# so running out of memory kills that step alone, not the whole WSL session.
set -euo pipefail
root="$(cd "$(dirname "$0")/../.." && pwd)"
work="${LIBFPV_SESSIONS_WORK:-$root/data/sessions/_work}"
py="$work/venv/bin/python"
[ -x "$py" ] || { echo "run tools/sessions/setup.sh first" >&2; exit 1; }

steps="sync markers render"
if [ "${1:-}" = "--step" ]; then steps="$2"; shift 2; fi
[ $# -ge 1 ] || { sed -n '2,6p' "$0"; exit 1; }

cap=()
if command -v systemd-run >/dev/null && systemctl --user show-environment >/dev/null 2>&1; then
  cap=(systemd-run --user --scope -q -p "MemoryMax=${MEMORY_MAX:-6000M}" -p MemorySwapMax=0)
fi
for s in $steps; do
  "${cap[@]}" "$py" -I "$root/tools/sessions/$s.py" "$@"
done
