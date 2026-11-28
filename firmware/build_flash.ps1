$ErrorActionPreference = "Stop"
Set-Location $PSScriptRoot
cargo build --release
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
probe-rs run --chip STM32H723VGTx target/thumbv7em-none-eabihf/release/can-bus-test
