param(
    [Parameter(Mandatory = $true)][string]$Version,
    [Parameter(Mandatory = $true)][string]$Binary,
    [string]$Out = "dist"
)

$ErrorActionPreference = "Stop"
$repo = Split-Path -Parent $PSScriptRoot
$stage = Join-Path $Out "can-bus-gui-$Version-windows-x64"
$archive = Join-Path $Out "can-bus-gui-$Version-windows-x64.zip"

if (Test-Path $stage) {
    Remove-Item -Recurse -Force $stage
}
New-Item -ItemType Directory -Force $stage | Out-Null

Copy-Item $Binary (Join-Path $stage "CAN Bus Bench.exe")
Copy-Item (Join-Path $PSScriptRoot "USAGE.txt") (Join-Path $stage "USAGE.txt")
Copy-Item (Join-Path $repo "README.md") $stage
Copy-Item (Join-Path $repo "README.zh-CN.md") $stage
Copy-Item (Join-Path $repo "docs") (Join-Path $stage "docs") -Recurse

if (Test-Path $archive) {
    Remove-Item -Force $archive
}
Compress-Archive -Path (Join-Path $stage "*") -DestinationPath $archive
Write-Host "packaged $archive"
