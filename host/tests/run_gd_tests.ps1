param([string]$Compiler='gcc')
$ErrorActionPreference='Stop'
$project=& "$PSScriptRoot/project_paths.ps1"
$out=$project.BuildDirectory
New-Item -Force -ItemType Directory $out | Out-Null
$env:TEMP=$env:TMP=(New-Item -Force -ItemType Directory "$PSScriptRoot/../../build/tmp").FullName
$src=$project.Sources
$flags=@('-std=c11','-Wall','-Wextra','-Werror','-O2','-DMOTOR_BOOT_AUTO_ALIGN=0')+$project.IncludeArguments
foreach ($motor in 2808,4015) {
    foreach($rate in 0,1000,2000) {
        $extra=@("-DMOTOR_MODEL=$motor","-DCAN_FD_ENABLE=$([int]($rate -ne 0))")
        if($rate) {$extra+="-DCAN_FAST_FEEDBACK_PERIOD_US=$rate"}
        $exe="$out/gd-$motor-$rate.exe"
        & $Compiler @flags @extra $src.App $src.Console $src.Foc $src.FocParameters "$PSScriptRoot/test_gd_can.c" -lm -o $exe
        if ($LASTEXITCODE) {throw 'GD32 integration compile failed'}
        & $exe
        if ($LASTEXITCODE) {throw 'GD32 integration failed'}
    }
}
