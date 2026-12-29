libfpv runtime for Linux
========================

libfpv is a realistic FPV drone simulator that video game mods embed. Some
mods built on it leave out the program that runs the simulation (Betaflight
and the flight model), libfpv-server, and need this runtime instead. Mods of
games that don't let them load libfpv at all talk to the libfpv bridge, which
is part of it too.

    THE LINUX BRIDGE IS NEW AND NOT YET TESTED ON A REAL LINUX DESKTOP.
    It passes automated tests only. If the keys, the mouse, the sound or a
    radio don't work for you, please say so, with the log below:
    https://github.com/hammerill/libfpv/issues

Install (64-bit PCs, no root):

  ./install.sh

It copies this folder's versions to ~/.local/share/libfpv/<version>/ (or
$XDG_DATA_HOME/libfpv) and adds "libfpv bridge" to the applications menu.
To update, install the newest runtime: it includes the earlier versions. To
remove it, run ~/.local/share/libfpv/uninstall.sh. Your settings in
~/.config/libfpv stay.

The bridge: start "libfpv bridge" from the applications menu before you play,
and leave its window open. It waits for the game on 127.0.0.1 (your own PC
only) and runs libfpv for it; close the window to stop it.

- Keyboard and mouse need the game's window to be on X11, which includes
  XWayland on a Wayland desktop. The bridge can't read the keys of a game
  running as a Wayland program itself. Radios and gamepads work with both.
- Its log is ~/.config/libfpv/libfpv-bridge-<version>.log.
- A radio or gamepad that isn't found may need your distribution's udev rules
  for game devices (often a package called steam-devices).

Games running through Proton or Wine need the Windows runtime instead,
installed in the game's own prefix, for example with
  protontricks-launch --appid <the game's app id> libfpv-runtime-<version>-setup.exe

Nothing runs in the background and nothing is downloaded: libfpv-server
starts with the game that needs it and ends with it, and the bridge runs only
while you keep it open.

libfpv-server, Betaflight and SimITL are free software under the GNU General
Public License, version 3 or later (LICENSE.txt). The source code of each
version, with Betaflight's and SimITL's, is attached to its release:
https://github.com/hammerill/libfpv/releases
