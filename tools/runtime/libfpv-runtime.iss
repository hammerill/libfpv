; The libfpv runtime's installer (docs/DECISIONS.md, D42): the libfpv-server.exe
; of every version from 1.13.0 on (and those in earlier-versions.txt), each with its OSD fonts and shipped presets, in a folder
; per libfpv version under %LOCALAPPDATA%\Programs\libfpv. A split build of
; libfpv that finds no libfpv-server next to itself starts the one in its
; own version's folder there.
;
; Built by .github/workflows/runtime.yml, or by hand with Inno Setup 6:
;   ISCC.exe /DAppVersion=1.2.3 /DStageDir=<dir> /DOutputDir=<dir> tools\runtime\libfpv-runtime.iss
; StageDir holds the version folders (1.2.2\, 1.2.3\, ...) exactly as they
; are installed. Each installer carries every version from 1.13.0 on, so the
; newest one covers every mod built with one.
;
; Each version folder from the bridge's first release on also holds
; libfpv-bridge.exe with the libfpv.dll it loads (docs/DECISIONS.md, D62),
; for mods of games that can't load native code. The Start menu entry
; "libfpv bridge" (and the desktop one, if ticked) starts this version's;
; it starts another version's bridge itself when a game asks for one.
;
; Per-user, no administrator rights. Installing a newer one over an older
; one adds the new version folders and leaves the others; uninstalling
; removes the whole libfpv folder. Player settings live in %APPDATA%\libfpv
; and are never touched.

#ifndef AppVersion
  #error Pass the newest libfpv version: /DAppVersion=X.Y.Z
#endif
#ifndef StageDir
  #error Pass the folder holding the version folders: /DStageDir=<dir>
#endif
#ifndef OutputDir
  #define OutputDir "."
#endif

[Setup]
; Never change the AppId: Windows tells installs of the runtime apart by it.
AppId={{E8A06FCC-3A26-4249-B2B0-AAB58993009A}
AppName=libfpv runtime
AppVersion={#AppVersion}
AppVerName=libfpv runtime {#AppVersion}
AppPublisher=libfpv
AppPublisherURL=https://github.com/hammerill/libfpv
AppSupportURL=https://github.com/hammerill/libfpv/issues
AppUpdatesURL=https://github.com/hammerill/libfpv/releases
AppCopyright=GPL-3.0-or-later
VersionInfoVersion={#AppVersion}
; SignPath Foundation: the product name is the project's, in every signed file
VersionInfoProductName=libfpv
VersionInfoProductVersion={#AppVersion}
VersionInfoDescription=libfpv runtime installer
PrivilegesRequired=lowest
DefaultDirName={userpf}\libfpv
DisableDirPage=yes
UsePreviousAppDir=no
DisableProgramGroupPage=yes
DisableReadyPage=yes
; libfpv-server is 64-bit (a 32-bit game's libfpv starts it as well)
ArchitecturesAllowed=x64compatible
ArchitecturesInstallIn64BitMode=x64compatible
LicenseFile=..\..\LICENSE
InfoBeforeFile=README.txt
OutputDir={#OutputDir}
OutputBaseFilename=libfpv-runtime-{#AppVersion}-setup
Compression=lzma2/max
SolidCompression=yes
WizardStyle=modern
UninstallDisplayName=libfpv runtime
; a game still running holds its libfpv-server open
CloseApplications=yes
RestartApplications=no

[Files]
Source: "{#StageDir}\*"; DestDir: "{app}"; Flags: ignoreversion recursesubdirs createallsubdirs
Source: "README.txt"; DestDir: "{app}"; Flags: ignoreversion
Source: "..\..\LICENSE"; DestDir: "{app}"; DestName: "LICENSE.txt"; Flags: ignoreversion

[Tasks]
Name: "desktopicon"; Description: "A desktop shortcut to the libfpv bridge"; Flags: unchecked

[Icons]
; The player starts it before a game whose mod needs it: the mod can't.
Name: "{autoprograms}\libfpv bridge"; Filename: "{app}\{#AppVersion}\libfpv-bridge.exe"; WorkingDir: "{app}\{#AppVersion}"; Comment: "libfpv for games whose mods can't load it themselves: leave it open while you play"
Name: "{autodesktop}\libfpv bridge"; Filename: "{app}\{#AppVersion}\libfpv-bridge.exe"; WorkingDir: "{app}\{#AppVersion}"; Tasks: desktopicon

[UninstallDelete]
; the version folders of every runtime installed over this one
Type: filesandordirs; Name: "{app}"
