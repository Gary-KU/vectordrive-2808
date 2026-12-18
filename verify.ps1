$ErrorActionPreference='Stop'
Push-Location $PSScriptRoot
$oldTmp=$env:TMP
$oldTemp=$env:TEMP
$oldSkip=$env:GD_SKIP_PYTHON
function Invoke-CheckedScript([string]$name,[string]$script,[string[]]$options){
    Write-Host "Testing $name"
    & powershell -NoProfile -ExecutionPolicy Bypass -File $script @options *> "build/$name.log"
    if($LASTEXITCODE) {Get-Content "build/$name.log" -Tail 20; throw "$name failed"}
}
try {
    $env:TMP=$env:TEMP=(New-Item -Force -ItemType Directory "$PSScriptRoot/build/tmp").FullName
    $env:GD_SKIP_PYTHON='1'
    & python -B host/tools/generate_parameters.py --check
    if($LASTEXITCODE){throw 'catalog out of date'}
    foreach ($motor in '2808','4015'){
        Invoke-CheckedScript "test$motor" 'host/tests/run_tests.ps1' @('-Motor',$motor)
    }
    Invoke-CheckedScript 'testgd' 'host/tests/run_gd_tests.ps1' @()
    Invoke-CheckedScript 'diag' 'host/tests/run_fault_diagnostics_tests.ps1' @()
    Invoke-CheckedScript 'Release' 'build.ps1' @('-All')
    & python -B host/tools/verify_images.py | Tee-Object -FilePath build/images.log
    if ($LASTEXITCODE){throw 'image validation failed'}
    $ErrorActionPreference='Continue'
    & py -3.12 -B -m unittest discover -s host/tests -p 'test_can_*.py' *> build/python.log
    $ErrorActionPreference='Stop'
    Get-Content build/python.log -Tail 5
    if ($LASTEXITCODE){throw 'host Python tests failed'}
    Write-Host 'PASS: both profiles, Classic/FD, diagnostics, images and host tools'
} finally {
    $env:TMP=$oldTmp
    $env:TEMP=$oldTemp
    $env:GD_SKIP_PYTHON=$oldSkip
    Pop-Location
}
