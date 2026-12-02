# Packaging

The release workflow uses these scripts to turn the GUI binary into native packages:

- `macos.sh <version> <binary> [out]` — creates `CAN Bus Bench.app` and a universal zip. The
  workflow builds both Apple architectures and calls it with a `lipo` binary.
- `windows.ps1 -Version <version> -Binary <exe>` — creates a zip with `CAN Bus Bench.exe` and docs.
- `linux-deb.sh <version> <binary> [arch]` — creates a Debian package with a desktop entry and icon.

`USAGE.txt` is copied into every package. `Info.plist`, `can-bus-gui.desktop`, and the icon files are
the shared inputs.

## Signing

The packages are unsigned by default. macOS can be signed by setting `CODESIGN_IDENTITY` when
running `macos.sh`; a downloaded build also needs notarization and stapling to avoid Gatekeeper.
Windows Authenticode signing is not scripted; add it to `windows.ps1` if a certificate is available.
Linux packages are not signed here.

## Local test

```sh
cargo build --release -p can-bus-gui
./packaging/macos.sh 0.1.0 target/release/can-bus-gui
unzip -l dist/can-bus-gui-0.1.0-macos-universal.zip
```
