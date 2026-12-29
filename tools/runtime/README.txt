libfpv runtime
==============

libfpv is a realistic FPV drone simulator that video game mods embed. Some
mods built on it run the simulation (Betaflight and the flight model) in a
program of its own, libfpv-server.exe. Mods published where executables
can't be uploaded leave it out and need this runtime instead: it installs
libfpv-server for every libfpv version from 1.13.0 on, and the mod starts
the one it was built with.

What gets installed, in %LOCALAPPDATA%\Programs\libfpv (no administrator
rights needed):

  <version>\libfpv-server.exe   the simulation
  <version>\libfpv-fonts\       Betaflight's OSD fonts
  <version>\libfpv-presets\     the drones and parts libfpv ships
  <version>\libfpv-bridge.exe   the libfpv bridge, with the libfpv.dll it loads
                                (from the version that introduced it on)

Some games don't let their mods load libfpv at all. Their mods talk to the
libfpv bridge instead: start "libfpv bridge" from the Start menu before you
play, and leave its window open. It waits for the game on 127.0.0.1 (your
own PC only) and runs libfpv for it; close the window to stop it. A mod
built for another libfpv version is handed to that version's bridge.

Nothing runs in the background and nothing is downloaded: libfpv-server
starts with the game that needs it and ends with it, and the bridge runs
only while you keep it open. To update, install
the newest runtime: it includes every earlier version from 1.13.0 on. Uninstalling (in
Windows' Settings > Apps) removes the libfpv folder above; your settings
in %APPDATA%\libfpv stay.

Steam Deck and Linux players running the game through Proton: install the
runtime into the game's own prefix, for example with
  protontricks-launch --appid <the game's app id> libfpv-runtime-<version>-setup.exe
For native Linux games there is libfpv-runtime-<version>-linux-x86_64.tar.gz
(new, and not yet tested on a real Linux desktop).

libfpv-server, Betaflight and SimITL are free software under the GNU
General Public License, version 3 or later (LICENSE.txt). The source code
of each version, with Betaflight's and SimITL's, is attached to its
release: https://github.com/hammerill/libfpv/releases
