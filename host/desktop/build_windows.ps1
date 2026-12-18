param([string]$Python = (Join-Path $PSScriptRoot '..\..\.venv-can\Scripts\python.exe'),
      [string]$OutputName = 'GimbalCAN-Studio')
$ErrorActionPreference = 'Stop'
# host/desktop -> host -> 仓库根。打包在仓库根执行，dist/ 与 host/build/ 才是仓库级目录。
$hostRoot = (Resolve-Path (Join-Path $PSScriptRoot '..')).Path
$repoRoot = (Resolve-Path (Join-Path $hostRoot '..')).Path
Push-Location $repoRoot
try {
    & $Python host/tools/generate_parameters.py --check
    if ($LASTEXITCODE -ne 0) { throw 'Run .\configure.ps1 before packaging.' }
    & $Python -m PyInstaller --noconfirm --windowed --onedir --name $OutputName `
        --distpath dist --workpath host/build/desktop --specpath host/build/desktop `
        --paths host --hidden-import can.interfaces.pcan --hidden-import can.interfaces.slcan `
        --hidden-import can.interfaces.socketcan --hidden-import can.interfaces.usb2can `
        --hidden-import can.interfaces.canalystii --collect-data can host/desktop/launch.py
    if ($LASTEXITCODE -ne 0) { throw "Desktop packaging failed: $LASTEXITCODE" }
} finally { Pop-Location }
