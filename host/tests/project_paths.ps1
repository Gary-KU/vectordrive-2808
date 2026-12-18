# host/tests -> host -> 仓库根
param([string]$ManifestPath = (Join-Path (Split-Path -Parent (Split-Path -Parent $PSScriptRoot)) 'software/Final/project.psd1'))

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'
$manifest = Import-PowerShellDataFile -LiteralPath $ManifestPath
# software/Final/project.psd1 -> software/Final (firmware root) -> software -> repo root
$firmwareRoot = Split-Path -Parent (Get-Item -LiteralPath $ManifestPath).FullName
$workspaceRoot = Split-Path -Parent (Split-Path -Parent $firmwareRoot)

$includeArguments = @()
foreach ($relativePath in $manifest.IncludeDirectories) {
    $includePath = Join-Path $firmwareRoot $relativePath
    if (-not (Test-Path -LiteralPath $includePath -PathType Container)) {
        throw "Manifest include directory is missing: $includePath"
    }
    $includeArguments += '-I' + $includePath
}

# Role metadata belongs to the same manifest used by GCC and Keil. Tests pick
# the production translation units they exercise without copying their layout.
$sourceRoles = @{}
foreach ($group in $manifest.SourceGroups) {
    if (-not $group.ContainsKey('Roles')) { continue }
    foreach ($role in $group.Roles.GetEnumerator()) {
        if ($sourceRoles.ContainsKey($role.Key)) {
            throw "Duplicate source role in manifest: $($role.Key)"
        }
        $sourcePath = Join-Path (Join-Path $firmwareRoot $group.Path) $role.Value
        if (-not (Test-Path -LiteralPath $sourcePath -PathType Leaf)) {
            throw "Manifest source role '$($role.Key)' is missing: $sourcePath"
        }
        $sourceRoles[$role.Key] = $sourcePath
    }
}
foreach ($requiredRole in @('App', 'Console', 'CanProtocol', 'CanService', 'Foc', 'FocParameters')) {
    if (-not $sourceRoles.ContainsKey($requiredRole)) {
        throw "Required host-test source role is absent from manifest: $requiredRole"
    }
}

[pscustomobject]@{
    WorkspaceRoot = $workspaceRoot
    FirmwareRoot = $firmwareRoot
    BuildDirectory = Join-Path $workspaceRoot 'host/build/host-tests'
    IncludeArguments = $includeArguments
    CompilerArguments = @('-std=c11','-DCAN_FD_ENABLE=0', '-O2', '-Wall', '-Wextra', '-Werror', '-pedantic')
    Sources = $sourceRoles
}
