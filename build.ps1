[CmdletBinding()]
param([ValidateSet("2808","4015")][string]$Motor="2808",
      [ValidateSet("FD","Classic")][string]$Mode="FD",
      [ValidateSet("1000","2000")][string]$FeedbackUs="1000",
      [ValidateRange(400,800)][int]$BandwidthHz=400,
      [double]$PhaseR=0,[double]$PhaseLmH=0,
      [switch]$All,[switch]$Decouple,[switch]$BootAlign)
$ErrorActionPreference="Stop"
$Final=Join-Path $PSScriptRoot "software/Final"
$project=Import-PowerShellDataFile (Join-Path $Final project.psd1)
$build=Join-Path $PSScriptRoot build
$oldTemp=$env:TEMP
$oldTmp=$env:TMP
function Invoke-ArmTool([string]$tool,[string[]]$options) {
    & $tool @options
    if ($LASTEXITCODE) {throw "$tool failed ($LASTEXITCODE)"}
}
Push-Location $PSScriptRoot
try {
    $env:TEMP=$env:TMP=(New-Item -Force -ItemType Directory -Path "$build/tmp").FullName
    Invoke-ArmTool python @('-B','host/tools/generate_parameters.py','--check')
    $winding=@("-DMOTOR_CURRENT_BANDWIDTH_HZ=$BandwidthHz.0f")
    if($PhaseR -ne 0 -or $PhaseLmH -ne 0){
        if($All){throw 'Specify one measured motor at a time'}
        $ci=[Globalization.CultureInfo]::InvariantCulture
        $r=$PhaseR.ToString("E9",$ci)
        $l=($PhaseLmH/1000).ToString("E9",$ci)
        Invoke-ArmTool python @('-B',"$Final/tools/tune_current.py","--r-ohm=$r","--l-mh=$($PhaseLmH.ToString('E9',$ci))","--hz=$BandwidthHz")
        $winding+=@("-DMOTOR_PHASE_R_OHM=$($r)f","-DMOTOR_PHASE_L_H=$($l)f")
    } elseif($Decouple -and ($All -or $Motor -eq "4015")){
        throw '4015 decoupling needs measured per-phase -PhaseR and -PhaseLmH'
    }
    $sources=@(foreach ($group in $project.SourceGroups) {
        Get-ChildItem -Path (Join-Path $Final $group.Path) -Filter '*.c' -File | Sort-Object Name | ForEach-Object FullName
    })
    $sources+=Join-Path $Final $project.Startup.Gcc
    $inc=@(foreach($dir in $project.IncludeDirectories) {"-I$Final/$dir"})
    $motors=if ($All) {"2808","4015"} else {$Motor}
    $modes=if ($All) {"FD","Classic"} else {$Mode}
    foreach ($variant in $modes) {foreach ($model in $motors) {
        $fd=[int]($variant -eq 'FD')
        $us=if ($fd) {$FeedbackUs} else {"2000"}
        $out=(New-Item -ItemType Directory -Force -Path "$build/$model-$variant").FullName
        $name="$out/GD32C103-$model-$variant"
        $flags=@('-mcpu=cortex-m4','-mthumb','-mfpu=fpv4-sp-d16','-mfloat-abi=hard','-O2','-g',
          '-std=gnu11','-Wall','-Wextra','-Werror','-fno-math-errno','-ffunction-sections','-fdata-sections',
          "-DMOTOR_MODEL=$model","-DCAN_FD_ENABLE=$fd","-DCAN_FD_BRS=$fd","-DCAN_FAST_FEEDBACK_PERIOD_US=$us",
          "-DMOTOR_DECOUPLE=$([int]$Decouple.IsPresent)","-DMOTOR_BOOT_AUTO_ALIGN=$([int]$BootAlign.IsPresent)")
        Write-Host "Building $model $variant"
        $link=@('-nostartfiles','--specs=nosys.specs',"-T$Final/$($project.Linker.Gcc)",
          "-Wl,--gc-sections,--print-memory-usage,-Map=$name.map",'-lm','-lc','-lgcc','-o',"$name.elf")
        Invoke-ArmTool arm-none-eabi-gcc ($flags+$winding+$inc+$sources+$link)
        Invoke-ArmTool arm-none-eabi-objcopy @('-O','ihex',"$name.elf","$name.hex")
        Invoke-ArmTool arm-none-eabi-objcopy @('-O','binary',"$name.elf","$name.bin")
        Invoke-ArmTool arm-none-eabi-size @("$name.elf")
        $symbols=& arm-none-eabi-nm "$name.elf"
        if ($LASTEXITCODE -or ($symbols -match '\s(malloc|_malloc_r|_sbrk|__aeabi_d(mul|add|div|sub))$')) {throw 'heap or software double detected'}
    }}
} finally {
    $env:TEMP=$oldTemp
    $env:TMP=$oldTmp
    Pop-Location
}
