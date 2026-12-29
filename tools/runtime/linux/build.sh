#!/bin/bash
# Builds the Linux runtime's version folder and the test programs, inside the
# container of the Dockerfile next to it:
#   docker build -t libfpv-runtime-build tools/runtime/linux
#   docker run --rm -u "$(id -u):$(id -g)" -e HOME=/tmp -v "$PWD:$PWD" -w "$PWD" \
#     libfpv-runtime-build tools/runtime/linux/build.sh <build dir> <output dir> [jobs]
# Writes <output dir>/runtime/<version>/ and <output dir>/tests/.
set -euo pipefail

src=$(cd "$(dirname "$0")/../../.." && pwd)
build=${1:?build dir} out=${2:?output dir} jobs=${3:-$(nproc)}
# (the toolset's script reads unset variables)
set +u; source /opt/rh/gcc-toolset-14/enable; set -u
git config --global --add safe.directory '*'

version=$("$src/tools/bump-version.sh")
cmake -S "$src" -B "$build" -DCMAKE_BUILD_TYPE=Release \
  -DLIBFPV_SPLIT_PROCESS=ON -DLIBFPV_BUILD_EXAMPLES=OFF \
  -DCMAKE_SHARED_LINKER_FLAGS="-static-libstdc++ -static-libgcc" \
  -DCMAKE_EXE_LINKER_FLAGS="-static-libstdc++ -static-libgcc"
cmake --build "$build" --parallel "$jobs"

rt="$out/runtime/$version"
rm -rf "$rt" "$out/tests"
mkdir -p "$rt" "$out/tests"
cp "$build/libfpv-server" "$build/libfpv-bridge" "$rt/"
cp -L "$build/libfpv.so.0" "$rt/libfpv.so.0"
cp -r "$build/libfpv-fonts" "$build/libfpv-presets" "$rt/"
strip --strip-unneeded "$rt/libfpv-server" "$rt/libfpv-bridge" "$rt/libfpv.so.0"
cp "$build"/tests/{fpv_tests,bridge_client} "$out/tests/"
cp -r "$src/tests/diffs" "$out/tests/diffs"

# what every player's system must have, and nothing newer
for file in "$rt"/libfpv-server "$rt"/libfpv-bridge "$rt"/libfpv.so.0; do
  needs=$(objdump -p "$file" | awk '/NEEDED/{print $2}' | sort | tr '\n' ' ')
  glibc=$(objdump -T "$file" | grep -oE 'GLIBC_[0-9.]+' | sort -Vu | tail -n 1)
  echo "$(basename "$file"): $glibc, $needs"
  if [ "$(printf '%s\nGLIBC_2.28\n' "$glibc" | sort -V | tail -n 1)" != GLIBC_2.28 ]; then
    echo "$file needs $glibc" >&2; exit 1
  fi
  if grep -qE 'libstdc\+\+|libgcc_s' <<< "$needs"; then
    echo "$file needs the C++ runtime of the build machine" >&2; exit 1
  fi
done
