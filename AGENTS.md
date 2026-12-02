# AGENTS.md

Instructions for coding agents working in this repository. Read this before changing code.
Human-facing documentation is in [README.md](README.md), [README.zh-CN.md](README.zh-CN.md) and
[docs/](docs/); this file only records what an agent must know to change the project safely.

## What this repository is

A CAN bus bench for RoboMaster motors: a DM-MC-02 (STM32H723VGTx) firmware that drives CAN1 as
classic CAN at 1 Mbit/s and CAN2/CAN3 as CAN FD at 1/5 Mbit/s, and a cross-platform Rust GUI that
configures the buses and displays telemetry.

| Path | Crate / contents | Builds on |
|---|---|---|
| `can-bus-core/` | `can-bus-core` — all motor protocols, slot table, PID, statistics, telemetry | Host and MCU |
| `firmware/` | `can-bus-firmware` — USB CDC, three CAN buses, 1 kHz loop | `thumbv7em-none-eabihf` only |
| `gui/` | `can-bus-gui` — eframe/egui serial console | Host |
| `docs/` | Protocol tables, custom descriptor, wiring | — |
| `vendor/` | Unmodified crates from fleet-2027 | Read-only |

The root Cargo workspace contains `can-bus-core` and `gui`; `vendor` is excluded. `firmware` is a
**separate workspace** with its own `.cargo/config.toml` and target — root Cargo commands do not
cover it.

## Non-negotiable architecture rules

1. **Motor bytes live only in `can-bus-core/src/protocol/`.** `firmware` and `gui` never build or
   decode a motor frame themselves; both use the catalogue in core. Do not add a vendor protocol
   table to the firmware or the GUI.
2. **`can-bus-core` and `firmware` are `no_std`, no heap, `#![forbid(unsafe_code)]`.** Do not add
   `std`, allocation, or `unsafe` to them. Host-only conveniences belong in `gui`.
3. **`vendor/` is upstream code.** Never edit it. To update, follow the rsync procedure in
   [vendor/UPSTREAM.md](vendor/UPSTREAM.md), keep the trimmed workspace member lists and relative
   layout, then update the recorded revision. A local edit turns future resyncs into a manual merge.
4. **A supported motor is data, not a generated image.** Models and modes are added to
   `can-bus-core/src/catalog.rs` and `src/protocol/`; firmware must stay motor-agnostic so the same
   binary works for any mix of motors.
5. **Wire formats are contracts.** Any change to frame layout, scaling, unit, or command semantics
   requires a matching update to [docs/protocols.md](docs/protocols.md), the custom-descriptor
   limits in [docs/custom-protocol.md](docs/custom-protocol.md) where relevant, and new frame
   vectors in `can-bus-core/tests/protocols.rs`.

## Toolchain and setup

- Rust `1.100.0`, pinned by `rust-toolchain.toml`; components `rustfmt`, `clippy`, target
  `thumbv7em-none-eabihf`.
- No sibling checkout is needed; the fleet-2027 crates are vendored.
- Linux GUI packages: `libudev-dev libxkbcommon-dev libwayland-dev libx11-dev libgl1-mesa-dev
  libvulkan-dev pkg-config`.

## Commands

Run from the repository root unless stated otherwise.

Host workspace (core + GUI):

```sh
cargo fmt --all --check
cargo clippy --workspace --all-targets -- -D warnings
cargo test --workspace
cargo build --release -p can-bus-gui
```

Firmware (separate workspace):

```sh
cd firmware
cargo fmt --check
cargo clippy --release -- -D warnings
cargo build --release
```

Run the GUI without hardware:

```sh
cargo run --release -p can-bus-gui -- --demo
```

Firmware build + flash (needs a probe; see `firmware/.cargo/config.toml`):

```sh
cd firmware
./build_flash.command      # macOS/Linux
.\build_flash.ps1          # Windows
# equivalent:
cargo build --release
probe-rs download --chip STM32H723VGTx --verify \
  target/thumbv7em-none-eabihf/release/can-bus-test
probe-rs reset --chip STM32H723VGTx
```

The probe and the board's USB-C port are different USB devices. The GUI connects to the board's
USB-C port, never to the probe's serial port.

## Definition of done

Before reporting a change complete, run the checks that cover the code you touched:

- Anything in `can-bus-core` or `gui`: the full host workspace check above.
- Anything in `firmware`: the firmware check above.
- Protocol or configuration semantics: `cargo test -p can-bus-core` and update the docs/tests listed
  in rule 5.
- If no hardware was available, say so explicitly. Do not claim a firmware change was tested on a
  motor, bus, or board when it was not.

## Style

- `rustfmt.toml`: edition 2024, `max_width = 100`, Unix newlines, field-init and `try` shorthand.
- `.editorconfig`: UTF-8, LF, final newline, no trailing whitespace, 4-space indent; 2 spaces for
  JSON/YAML/TOML/Markdown.
- Clippy warnings are errors in CI (`-D warnings`); do not add `#[allow]` without a `reason`.
- Keep comments and doc comments in the existing terse, factual style. Explain *why* a wire-format
  or timing decision exists, not what the line does.
- [README.md](README.md) and [README.zh-CN.md](README.zh-CN.md) are parallel versions of the
  top-level README; keep them in sync. The GUI and `docs/` are currently English only.

## Tests

- Host tests live in `can-bus-core/tests/protocols.rs` and use frame vectors from the manuals and
  the fleet's protocol notes: GM6020 current/voltage, M3508 scaling, DAMIAO MIT timing, LingKong
  conversion, custom descriptors, ID collisions, a mixed slot table, telemetry field count.
- Add a vector when you add or change a codec. Prefer exact byte assertions over round-trip-only
  assertions.
- The firmware has `test = false`; it is validated by compiling and by code shared with host tests.

## Repository conventions

- **Commits:** Conventional Commits, one logical change per commit. The body says what changed, why,
  and how it was checked.
- **Hardware disclaimer:** firmware commits end with `Not run on hardware.` until an actual bench run
  replaces that statement. The repo currently has no record of firmware running on hardware.
- **Do not commit** `target/`, `firmware/target/`, `dist/`, `logs/`, `profiles/`, or `*.csv`.
- **Release assets** are native packages produced by `packaging/`: a Windows zip, a macOS `.app`
  zip, and a Linux `.deb`. Do not replace them with raw GUI binaries. macOS/Windows signing is
  optional and driven by CI secrets, not by local scripts.
- **Generated/known limits:** CAN1 holds 64 slots and each FD bus 32; the practical 1 Mbit/s,
  1 kHz limit is about 4–7 motors. Do not present the slot count as a supported simultaneous count.
- CAN1 is classic 1 Mbit/s. CAN2/CAN3 are CAN FD at 1 Mbit/s nominal and 5 Mbit/s data; FD buses
  carry the 8-byte DAMIAO protocol in true FD frames, with no 64-byte application protocol. Only the
  confirmed DAMIAO FD models may be configured there; DJI, LingKong and custom motors stay on CAN1.
- FD devices must all use the same data rate. A classic-configured motor on an FD bus corrupts it.

## Where to look first

| Question | File |
|---|---|
| Frame layouts, modes, scales, deviations from manuals | [docs/protocols.md](docs/protocols.md) |
| USB command/reply and telemetry format (`$R,`, `$S,`, `#`) | [docs/protocols.md](docs/protocols.md), [firmware/README.md](firmware/README.md) |
| Custom motor descriptor | [docs/custom-protocol.md](docs/custom-protocol.md) |
| CAN1, USB-C, SWD, termination, first power-up | [docs/wiring.md](docs/wiring.md) |
| Module responsibilities in core | [can-bus-core/README.md](can-bus-core/README.md) |
| Why firmware is not generated per motor list | [README.md](README.md) |
| Vendored source revision and resync procedure | [vendor/UPSTREAM.md](vendor/UPSTREAM.md) |
