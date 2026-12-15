; PMSM Workbench - Windows Inno Setup installer script
; =====================================================================
; 1. Installs per-user (%LOCALAPPDATA%\Programs\PMSM Workbench), no UAC required.
; 2. Supports CloseApplications / RestartApplications for /SILENT OTA upgrades.
; 3. Version and paths are passed dynamically via iscc /D flags from build_app.py.

#ifndef AppVersion
  #define AppVersion "1.0.0"
#endif
#ifndef SourceDir
  #define SourceDir "dist\PMSM_Workbench"
#endif
#ifndef OutputDir
  #define OutputDir "."
#endif
#ifndef OutputBaseFilename
  #define OutputBaseFilename "PMSM_Workbench-v1.0.0-Windows-x64-Setup"
#endif

[Setup]
AppId={{8E5F2A7C-9D31-4B8E-B42F-6C0A1D92E73B}
AppName=PMSM Workbench
AppVersion={#AppVersion}
AppVerName=PMSM Workbench v{#AppVersion}
AppPublisher=PMSM Control Lab
DefaultDirName={autopf}\PMSM Workbench
DefaultGroupName=PMSM Workbench
PrivilegesRequired=lowest
PrivilegesRequiredOverridesAllowed=dialog
DisableProgramGroupPage=yes
ArchitecturesAllowed=x64compatible
ArchitecturesInstallIn64BitMode=x64compatible
Compression=lzma2/ultra64
SolidCompression=yes
WizardStyle=modern
CloseApplications=yes
RestartApplications=yes
OutputDir={#OutputDir}
OutputBaseFilename={#OutputBaseFilename}
#ifdef IconFile
SetupIconFile={#IconFile}
UninstallDisplayIcon={app}\PMSM_Workbench.exe
#endif

[Languages]
Name: "english"; MessagesFile: "compiler:Default.isl"

[Tasks]
Name: "desktopicon"; Description: "{cm:CreateDesktopIcon}"; GroupDescription: "{cm:AdditionalIcons}"

[Files]
Source: "{#SourceDir}\*"; DestDir: "{app}"; Flags: ignoreversion recursesubdirs createallsubdirs

[Icons]
Name: "{autoprograms}\PMSM Workbench"; Filename: "{app}\PMSM_Workbench.exe"
Name: "{autodesktop}\PMSM Workbench"; Filename: "{app}\PMSM_Workbench.exe"; Tasks: desktopicon

[Run]
Filename: "{app}\PMSM_Workbench.exe"; Description: "{cm:LaunchProgram,PMSM Workbench}"; Flags: nowait postinstall skipifsilent
Filename: "{app}\PMSM_Workbench.exe"; Flags: nowait skipifnotsilent
