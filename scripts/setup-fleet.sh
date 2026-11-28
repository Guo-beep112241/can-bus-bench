#!/bin/sh
# Clone the read-only fleet-2027 dependency where the path dependencies expect it.
set -eu
root=$(cd "$(dirname "$0")/.." && pwd)
target="$root/../../fleet-2027/fleet-2027"
if [ -f "$target/Cargo.toml" ]; then
    echo "fleet-2027 already at $target"
    exit 0
fi
mkdir -p "$(dirname "$target")"
git clone https://github.com/trident-rm/fleet-2027.git "$target"
