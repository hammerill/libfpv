#!/bin/sh
# Removes the libfpv runtime install.sh put in this folder, every version.
# The player's settings (~/.config/libfpv) stay.
set -eu

dest=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
if [ "$(basename "$dest")" != libfpv ]; then
  echo "Run the uninstall.sh in the installed runtime's folder (~/.local/share/libfpv)." >&2
  exit 1
fi
for dir in "$dest"/[0-9]*.[0-9]*.[0-9]*/ "$dest"/.new-*/; do
  # only folders that hold a libfpv version
  if [ -f "$dir/libfpv-server" ]; then rm -rf "$dir"; fi
done
rm -f "$(dirname "$dest")/applications/libfpv-bridge.desktop"
rm -f "$dest/README.txt" "$dest/LICENSE.txt" "$dest/uninstall.sh"
rmdir "$dest" 2>/dev/null || echo "Left what isn't the runtime's in $dest"
echo "The libfpv runtime is removed."
