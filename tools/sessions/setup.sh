#!/usr/bin/env bash
# Sets up the real-flight-session tools (docs/SESSIONS.md): builds blackbox_decode and a
# Python venv in the work folder (default data/sessions/_work, gitignored;
# override with LIBFPV_SESSIONS_WORK). Safe to re-run.
#   tools/sessions/setup.sh
# Then, per session (each step capped so an out-of-memory kill takes only that job):
#   tools/sessions/run.sh data/sessions/<session> [...]
set -euo pipefail
root="$(cd "$(dirname "$0")/../.." && pwd)"
work="${LIBFPV_SESSIONS_WORK:-$root/data/sessions/_work}"
mkdir -p "$work"

if [ ! -x "$work/blackbox-tools/obj/blackbox_decode" ]; then
  [ -d "$work/blackbox-tools" ] || git clone --depth 1 https://github.com/betaflight/blackbox-tools.git "$work/blackbox-tools"
  make -C "$work/blackbox-tools" -j4 obj/blackbox_decode
fi

if [ ! -x "$work/venv/bin/python" ]; then
  if command -v uv >/dev/null; then
    uv venv -q "$work/venv"
  else
    python3 -m venv "$work/venv"
  fi
fi
if command -v uv >/dev/null; then
  VIRTUAL_ENV="$work/venv" uv pip install -q -r "$root/tools/sessions/requirements.txt"
else
  "$work/venv/bin/pip" install -q -r "$root/tools/sessions/requirements.txt"
fi
command -v ffmpeg >/dev/null && command -v ffprobe >/dev/null || echo "warning: ffmpeg/ffprobe not found (needed for DVR and audio)" >&2
echo "ready: $work"
