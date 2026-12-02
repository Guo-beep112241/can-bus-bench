#!/bin/sh
# Build a Debian package for the GUI.
#
# Usage: packaging/linux-deb.sh <version> <binary> [architecture] [output-dir]

set -eu

if [ "$#" -lt 2 ]; then
    echo "usage: $0 <version> <binary> [architecture] [output-dir]" >&2
    exit 2
fi

version=$1
binary=$2
arch=${3:-amd64}
out=${4:-dist}
script_dir=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
repo_dir=$(dirname "$script_dir")
root=$(mktemp -d)

cleanup() {
    rm -rf "$root"
}
trap cleanup EXIT

install -Dm755 "$binary" "$root/usr/bin/can-bus-gui"
install -Dm644 "$script_dir/can-bus-gui.desktop" \
    "$root/usr/share/applications/can-bus-gui.desktop"
install -Dm644 "$script_dir/icon-256.png" \
    "$root/usr/share/icons/hicolor/256x256/apps/can-bus-gui.png"
install -Dm644 "$script_dir/USAGE.txt" "$root/usr/share/doc/can-bus-gui/USAGE.txt"
install -Dm644 "$repo_dir/README.zh-CN.md" "$root/usr/share/doc/can-bus-gui/README.zh-CN.md"

mkdir -p "$root/DEBIAN"
cat > "$root/DEBIAN/control" <<EOF
Package: can-bus-gui
Version: $version
Architecture: $arch
Maintainer: CAN Bus Bench <noreply@example.com>
Section: electronics
Priority: optional
Depends: libudev1, libxkbcommon0, libwayland-client0, libx11-6, libgl1, libvulkan1
Description: CAN bus bench GUI
 Configure and monitor RoboMaster motors on classic CAN and CAN FD buses.
EOF

mkdir -p "$out"
dpkg-deb --root-owner-group --build "$root" \
    "$out/can-bus-gui-$version-linux-$arch.deb"
echo "packaged $out/can-bus-gui-$version-linux-$arch.deb"
