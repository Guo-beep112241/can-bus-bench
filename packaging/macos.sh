#!/bin/sh
# Build a macOS .app bundle and zip it. The binary may be a universal (lipo) binary.
#
# Usage: packaging/macos.sh <version> <binary> [output-dir]
#
# Set CODESIGN_IDENTITY to a Developer ID identity to sign the bundle. Signing alone does not
# bypass Gatekeeper: a downloaded app also needs notarization and stapling.

set -eu

if [ "$#" -lt 2 ]; then
    echo "usage: $0 <version> <binary> [output-dir]" >&2
    exit 2
fi

version=$1
binary=$2
out=${3:-dist}
script_dir=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
repo_dir=$(dirname "$script_dir")
app_name="CAN Bus Bench"
app="$out/$app_name.app"
stage="$out/macos-stage"
archive="$out/can-bus-gui-$version-macos-universal.zip"

rm -rf "$app" "$stage"
mkdir -p "$app/Contents/MacOS" "$app/Contents/Resources" "$stage"

cp "$binary" "$app/Contents/MacOS/can-bus-gui"
chmod 755 "$app/Contents/MacOS/can-bus-gui"
sed "s/__VERSION__/$version/g" "$script_dir/Info.plist" > "$app/Contents/Info.plist"
cp "$script_dir/icon.icns" "$app/Contents/Resources/icon.icns"
printf 'APPL????' > "$app/Contents/PkgInfo"

if [ -n "${CODESIGN_IDENTITY:-}" ]; then
    codesign --force --deep --options runtime --sign "$CODESIGN_IDENTITY" "$app"
fi

cp -R "$app" "$stage/"
cp "$script_dir/USAGE.txt" "$stage/USAGE.txt"
cp "$repo_dir/README.md" "$repo_dir/README.zh-CN.md" "$stage/"
cp -R "$repo_dir/docs" "$stage/"

rm -f "$archive"
archive_abs=$(CDPATH= cd -- "$out" && pwd)/"$(basename "$archive")"
(cd "$stage" && zip -r -X "$archive_abs" .)
rm -rf "$stage"
echo "packaged $archive"
