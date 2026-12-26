; Windows installer for the GUI and the bundled SITL builds (Inno Setup 6).
; Built by .github/workflows/release.yml after PyInstaller has made dist\ArduPilot SITL\:
;   iscc /DAppVersion=1.0.42 installer\ardupilot-sitl.iss   ->  dist\ArduPilot-SITL-Setup.exe
;
; Installs per user, under %LOCALAPPDATA%\Programs, without admin rights: SITL keeps each
; instance's eeprom and logs in copter\runN / plane\runN and the GUI its map tiles in .cache,
; all next to the program, so its folder has to be writable.

#ifndef AppVersion
  #define AppVersion "0.0.0"
#endif
#define AppName "ArduPilot SITL"
#define AppExe "ArduPilot SITL.exe"
#define AppUserModelID "ArduPilot.SITL"
#define Repo "https://github.com/MohammadAdib/ardupilot-sitl"
#define Root ".."

[Setup]
; Never change AppId: it is how a new installer finds and upgrades the old install.
AppId={{71A90320-135F-49CD-AF75-CD7DBC18C343}
AppName={#AppName}
AppVersion={#AppVersion}
AppVerName={#AppName} {#AppVersion}
AppPublisher=Mohammad Adib
AppPublisherURL={#Repo}
AppSupportURL={#Repo}/issues
AppUpdatesURL={#Repo}/releases/latest
VersionInfoVersion={#AppVersion}
DefaultDirName={autopf}\{#AppName}
PrivilegesRequired=lowest
DisableProgramGroupPage=yes
OutputDir={#Root}\dist
OutputBaseFilename=ArduPilot-SITL-Setup
SetupIconFile={#Root}\assets\icon.ico
UninstallDisplayIcon={app}\{#AppExe}
UninstallDisplayName={#AppName}
WizardStyle=modern
Compression=lzma2/ultra64
SolidCompression=yes
ArchitecturesAllowed=x64compatible
ArchitecturesInstallIn64BitMode=x64compatible

[Tasks]
Name: "desktopicon"; Description: "{cm:CreateDesktopIcon}"; GroupDescription: "{cm:AdditionalIcons}"; Flags: unchecked

[Files]
; The GUI, built by PyInstaller (the .exe and its _internal folder).
Source: "{#Root}\dist\{#AppName}\*"; DestDir: "{app}"; Flags: ignoreversion recursesubdirs createallsubdirs
; What it runs: the launcher, the SITL builds and their settings.
Source: "{#Root}\sitl.ps1"; DestDir: "{app}"; Flags: ignoreversion
Source: "{#Root}\nolog.parm"; DestDir: "{app}"; Flags: ignoreversion
Source: "{#Root}\copter\*"; DestDir: "{app}\copter"; Excludes: "run*,arducopter,git-linux.txt"; Flags: ignoreversion recursesubdirs
Source: "{#Root}\plane\*"; DestDir: "{app}\plane"; Excludes: "run*,arduplane,git-linux.txt"; Flags: ignoreversion recursesubdirs
Source: "{#Root}\autotest\locations.txt"; DestDir: "{app}\autotest"; Flags: ignoreversion
Source: "{#Root}\assets\icon.ico"; DestDir: "{app}\assets"; Flags: ignoreversion
Source: "{#Root}\assets\icon.png"; DestDir: "{app}\assets"; Flags: ignoreversion
Source: "{#Root}\README.md"; DestDir: "{app}"; Flags: ignoreversion
Source: "{#Root}\LICENSE"; DestDir: "{app}"; Flags: ignoreversion

[Icons]
Name: "{autoprograms}\{#AppName}"; Filename: "{app}\{#AppExe}"; AppUserModelID: "{#AppUserModelID}"
Name: "{autodesktop}\{#AppName}"; Filename: "{app}\{#AppExe}"; AppUserModelID: "{#AppUserModelID}"; Tasks: desktopicon

[Run]
Filename: "{app}\{#AppExe}"; Description: "{cm:LaunchProgram,{#AppName}}"; Flags: nowait postinstall skipifsilent

[UninstallDelete]
; What SITL and the GUI wrote while running: eeprom, logs, map tiles.
Type: filesandordirs; Name: "{app}\copter\run*"
Type: filesandordirs; Name: "{app}\plane\run*"
Type: filesandordirs; Name: "{app}\.cache"
