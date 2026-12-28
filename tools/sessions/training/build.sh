#!/bin/sh
# Builds the training replay harness against a headless Linux libfpv (docs/SESSIONS.md,
# "Physics training"): build/train in the repo, configured here if missing. -j4 at most.
set -e
here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../../.." && pwd)
build="$repo/build/train"
work="${LIBFPV_SESSIONS_WORK:-$repo/data/sessions/_work}"
if [ ! -f "$build/CMakeCache.txt" ]; then
    # (LIBFPV_WITH_OVERLAY=OFF does not link on 1.14.1, so the overlay stays in)
    cmake -S "$repo" -B "$build" -DCMAKE_BUILD_TYPE=Release -DLIBFPV_WITH_SDL=OFF \
        -DLIBFPV_BUILD_TESTS=OFF -DLIBFPV_BUILD_EXAMPLES=OFF
fi
cmake --build "$build" --parallel 4 --target fpv
mkdir -p "$work/training/bin"
c++ -O2 -std=c++17 -I"$repo/include" "$here/replay.cpp" -L"$build" -lfpv -Wl,-rpath,"$build" \
    -o "$work/training/bin/replay"
echo "$work/training/bin/replay"
