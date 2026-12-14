$ErrorActionPreference = 'Stop'
$studioDir = 'D:\mujoco-4.0.1-windows-x86_64 (1)\bin'
$studio = Join-Path $studioDir 'mujoco_studio.exe'
if (-not (Test-Path $studio)) {
    throw "MuJoCo Studio not found: $studio"
}
# MuJoCo Windows C++ XML loader uses ANSI fopen; stage xml + mesh to an ASCII path.
$stageDir = Join-Path $env:LOCALAPPDATA 'rmul2027_mujoco'
New-Item -ItemType Directory -Force -Path $stageDir | Out-Null
foreach ($file in @('rmul2027_3v3_sentry.xml', 'RMUL2027_3V3_V1.0.0.obj', 'arena_colliders.xml')) {
    $src = Join-Path $PSScriptRoot $file
    if (Test-Path $src) {
        Copy-Item -Path $src -Destination (Join-Path $stageDir $file) -Force
    }
}
$asciiModel = Join-Path $stageDir 'rmul2027_3v3_sentry.xml'
Start-Process -FilePath $studio -WorkingDirectory $studioDir -WindowStyle Normal -ArgumentList "`"$asciiModel`""
