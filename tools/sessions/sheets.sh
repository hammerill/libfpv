#!/usr/bin/env bash
# Contact sheets of a session's DVR files, to watch them quickly (docs/SESSIONS.md):
# one frame every EVERY seconds (default 4), 6x6 per image, the video time stamped on each.
#   tools/sessions/sheets.sh data/sessions/<session> [EVERY]
# Writes <work>/<session>/sheets/<video>_<n>.jpg.
set -euo pipefail
root="$(cd "$(dirname "$0")/../.." && pwd)"
work="${LIBFPV_SESSIONS_WORK:-$root/data/sessions/_work}"
sess="$(cd "$1" && pwd)"; every="${2:-4}"
out="$work/$(basename "$sess")/sheets"; mkdir -p "$out"
shopt -s nullglob nocaseglob
for v in "$sess"/*.{mov,mp4,avi,mkv}; do
  n="$(basename "${v%.*}" | tr -c 'A-Za-z0-9._\n-' '_')"
  ffmpeg -v error -y -i "$v" -vf "fps=1/$every,scale=240:160,drawtext=text='%{pts\:hms}':x=4:y=4:fontsize=18:fontcolor=yellow:box=1:boxcolor=black,tile=6x6" "$out/${n}_%d.jpg"
  echo "$out/${n}_*.jpg"
done
