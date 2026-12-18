$ErrorActionPreference='Stop'
$env:TEMP=$env:TMP=(New-Item -Force -ItemType Directory "$PSScriptRoot/../../build/tmp").FullName
$root=Split-Path -Parent (Split-Path -Parent $PSScriptRoot)
$out=Join-Path $root 'host/build/fault_diagnostics_host'
New-Item -ItemType Directory -Force -Path $out | Out-Null
$gcc=(Get-Command gcc -ErrorAction Stop).Source
$inc=@('software/Final/Config','software/Final/App/Inc','software/Final/Control/Inc','software/Final/BSP/Inc','software/Final/Communication/Inc') | ForEach-Object {'-I'+(Join-Path $root $_)}
$common=@('-std=c99','-O2','-Wall','-Wextra','-Werror','-DMOTOR_MODEL=2808','-DMOTOR_FAULT_DIAGNOSTICS=1')+$inc
$diag=Join-Path $root 'software/Final/App/Src/fault_diagnostics.c'
& $gcc @common $diag (Join-Path $PSScriptRoot 'test_fault_diagnostics.c') '-lm' '-o' (Join-Path $out 'unit.exe')
if($LASTEXITCODE -ne 0){throw 'Fault diagnostic unit compile failed'}
& (Join-Path $out 'unit.exe')
if($LASTEXITCODE -ne 0){throw 'Fault diagnostic unit test failed'}
$sources=@('software/Final/App/Src/app.c','software/Final/Communication/Src/console.c','software/Final/Control/Src/foc.c','software/Final/Control/Src/foc_parameters.c') | ForEach-Object {Join-Path $root $_}
& $gcc @common '-DMOTOR_BOOT_AUTO_ALIGN=0' $diag @sources (Join-Path $PSScriptRoot 'test_fault_diagnostics_app.c') '-lm' '-o' (Join-Path $out 'app.exe')
if($LASTEXITCODE -ne 0){throw 'Fault diagnostic App integration compile failed'}
& (Join-Path $out 'app.exe')
if($LASTEXITCODE -ne 0){throw 'Fault diagnostic App integration failed'}
Write-Host 'PASS: standalone diagnostics and production App integration'

& $gcc @common '-DAPP_FAULT_DIAG_DECIMATION=64' $diag (Join-Path $PSScriptRoot 'test_fault_diagnostics_long.c') '-lm' '-o' (Join-Path $out 'long.exe')
if($LASTEXITCODE){throw 'Long diagnostic compile failed'}
& (Join-Path $out 'long.exe')
if($LASTEXITCODE){throw 'Long diagnostic test failed'}
