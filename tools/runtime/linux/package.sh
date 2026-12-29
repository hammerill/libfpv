#!/bin/bash
# Packs version folders into the Linux runtime's archive, with its checksum:
#   package.sh <folder with X.Y.Z/ folders> <newest version> <output dir>
set -euo pipefail

here=$(cd "$(dirname "$0")" && pwd)
stage=${1:?stage dir} version=${2:?version} out=${3:?output dir}
[ -x "$stage/$version/libfpv-bridge" ] || { echo "no $version in $stage" >&2; exit 1; }
name=libfpv-runtime-$version-linux-x86_64
mkdir -p "$out"
out=$(cd "$out" && pwd)
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
mkdir "$work/$name"
cp -r "$stage"/[0-9]*.[0-9]*.[0-9]*/ "$work/$name/"
cp "$here"/{install.sh,uninstall.sh,README.txt} "$work/$name/"
cp "$here/../../../LICENSE" "$work/$name/LICENSE.txt"
chmod +x "$work/$name"/{install,uninstall}.sh "$work/$name"/*/libfpv-{server,bridge}
tar -C "$work" --owner=0 --group=0 -czf "$out/$name.tar.gz" "$name"
(cd "$out" && sha256sum "$name.tar.gz" > "$name.tar.gz.sha256")
ls -l "$out/$name.tar.gz"
