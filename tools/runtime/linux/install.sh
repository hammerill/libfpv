#!/bin/sh
# Installs the libfpv runtime for this user (docs/DECISIONS.md, D42), no root:
#   ${XDG_DATA_HOME:-~/.local/share}/libfpv/<version>/   one folder per libfpv version
#   ${XDG_DATA_HOME:-~/.local/share}/applications/libfpv-bridge.desktop
# Installing a newer one adds its versions and leaves the others.
# uninstall.sh, there too, removes it all. Settings (~/.config/libfpv) stay.
set -eu

here=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
if [ "$(uname -s)-$(uname -m)" != Linux-x86_64 ]; then
  echo "This runtime is for 64-bit PCs with Linux (x86_64)." >&2
  exit 1
fi
if [ "$(id -u)" = 0 ]; then
  echo "Run it as yourself, not as root: it installs into your own home folder." >&2
  exit 1
fi
case "${XDG_DATA_HOME:-}" in
  /*) data=$XDG_DATA_HOME ;;
  *) data=$HOME/.local/share ;;
esac
dest=$data/libfpv
mkdir -p "$dest" "$data/applications"

newest=
for dir in "$here"/[0-9]*.[0-9]*.[0-9]*/; do
  version=$(basename "$dir")
  # aside first, then swapped in: a game may be running this version's server
  rm -rf "$dest/.new-$version"
  cp -R "$dir" "$dest/.new-$version"
  rm -rf "$dest/$version"
  mv "$dest/.new-$version" "$dest/$version"
  echo "libfpv $version -> $dest/$version"
done
cp "$here/README.txt" "$here/LICENSE.txt" "$here/uninstall.sh" "$dest/"
chmod +x "$dest/uninstall.sh"

# the menu entry starts the newest version there is, this runtime's or not
newest=$(cd "$dest" && ls -d [0-9]*.[0-9]*.[0-9]* | sort -t. -k1,1n -k2,2n -k3,3n | tail -n 1)
bridge=$dest/$newest/libfpv-bridge
# Exec's own quoting (Desktop Entry Specification, "The Exec key")
quoted=$(printf '%s' "$bridge" | sed 's/[\\"`$]/\\\\&/g; s/%/%%/g')
cat > "$data/applications/libfpv-bridge.desktop" <<EOF
[Desktop Entry]
Type=Application
Name=libfpv bridge
Comment=libfpv for games whose mods can't load it themselves: leave it open while you play
Exec="$quoted"
Terminal=true
Categories=Game;
EOF
echo
echo "Installed. Mods that need the runtime find it by themselves."
echo "For mods that need the libfpv bridge, start \"libfpv bridge\" from the"
echo "applications menu before you play, or run:"
echo "  $bridge"
