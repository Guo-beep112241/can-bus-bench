#!/bin/sh
set -eu
cd "$(dirname "$0")/.." || exit 1
export PATH="$HOME/.cargo/bin:$PATH"
exec cargo run --release -p can-bus-gui -- "$@"
