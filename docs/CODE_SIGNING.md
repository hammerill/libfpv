# Code signing policy

Free code signing provided by [SignPath.io](https://about.signpath.io),
certificate by [SignPath Foundation](https://signpath.org).

## What is signed

The Windows binaries attached to libfpv's
[GitHub releases](https://github.com/hammerill/libfpv/releases), built by
[`.github/workflows/runtime.yml`](../.github/workflows/runtime.yml) from
this repository's public source:

- the libfpv runtime installer (`libfpv-runtime-<version>-setup.exe`);
- `libfpv-server.exe`, inside the installer and the runtime's portable ZIP;
- `libfpv-bridge.exe` and the `libfpv.dll` beside it, inside the installer
  and the runtime's portable ZIP;
- the split-build `libfpv.dll` (`libfpv-<version>-win64-split.zip`,
  `libfpv-<version>-win32-split.zip`).

The Linux runtime (`libfpv-runtime-<version>-linux-x86_64.tar.gz`), built by
the same workflow, isn't signed: the release has its SHA-256 beside it.

Only builds made by that workflow on GitHub-hosted runners are signed. The
publisher shown by Windows is "SignPath Foundation". Game mods that use
libfpv are made by their own authors and are not covered by this policy.

## Team roles

- Committers and reviewers: [Hammerill](https://github.com/hammerill)
- Approvers (each signing request is approved by hand in SignPath):
  [Hammerill](https://github.com/hammerill)

## Privacy

This program will not transfer any information to other networked systems
unless specifically requested by the user or the person installing or
operating it. libfpv-server talks only to the game's own process, over the
loopback interface (127.0.0.1), and serves the Betaflight Configurator on
that same address. libfpv-bridge, which the player starts from the Start
menu, listens only on that same address, for the game on the same PC, and
sends nothing anywhere else.
