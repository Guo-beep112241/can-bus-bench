#!/bin/sh
set -eu
cd "$(dirname "$0")" || exit 1
export PATH="$HOME/.cargo/bin:$PATH"
cargo build --release
exec probe-rs run --chip STM32H723VGTx \
  target/thumbv7em-none-eabihf/release/can-bus-test
