$ErrorActionPreference = "Stop"
$root = Split-Path -Parent $PSScriptRoot
$target = Join-Path $root "..\..\fleet-2027\fleet-2027"
if (Test-Path (Join-Path $target "Cargo.toml")) {
    Write-Host "fleet-2027 already at $target"
    exit 0
}
New-Item -ItemType Directory -Force -Path (Split-Path -Parent $target) | Out-Null
git clone https://github.com/trident-rm/fleet-2027.git $target
