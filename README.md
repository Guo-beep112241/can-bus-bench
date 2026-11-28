# CAN bus test platform

One DM-MC-02 firmware that carries every supported motor protocol, and one Rust GUI that configures
the motors on its bus and shows the bus load, loss rate and speed curves live.

This replaces the two per-motor `can-test` projects. The difference is that the motor list is no
longer compiled in: the firmware is flashed once, and the GUI sends the list over the board's USB
CDC port. Changing the mix of models, IDs or control modes does not require a rebuild or a reflash.

- Firmware: Rust + Embassy, `thumbv7em-none-eabihf`, STM32H723VGTx.
- GUI: Rust + eframe/egui + serialport, one binary for Windows, Linux and macOS.
- Host link: the board's USB-C port, USB CDC ACM. No USB-to-CAN adapter.
- Bus: CAN1, classic CAN, 1 Mbit/s.
- Data: 100 Hz telemetry (50 Hz above 16 motors), 1 kHz control and counters, CSV log.

![The GUI in demo mode](docs/gui-demo.png)

## Supported motors

| Vendor | Models | Modes |
|---|---|---|
| DJI | GM6020 | current, voltage |
| DJI | M3508 + C620, M2006 + C610 | current |
| DAMIAO | J4310, J4310P, J4340, J4340P, J6248P, J8009, J8009P | MIT, position-velocity, velocity, force-position, one-to-four current (experimental) |
| LingKong | MG4005, MG4010, MG5010, MG6010, MG8016, MG10015, MF9015, MF9025, MS9015, MS9025 | torque, speed, multi-turn position, speed-limited multi-turn, single-turn, incremental, MS open loop, MG/MF broadcast torque |
| Custom | a user-defined protocol | one command value, up to four feedback fields |

Frame layouts, scales and the points where the code departs from a manual are in
[docs/protocols.md](docs/protocols.md). The custom descriptor is in
[docs/custom-protocol.md](docs/custom-protocol.md).

## Repository layout

```text
can-bus-test/
├── can-bus-core/       no_std protocol catalogue, slot table, PID, statistics, telemetry
├── firmware/           the DM-MC-02 image; USB, CAN and 1 kHz loop, no motor protocol
├── gui/                the eframe/egui serial console
├── docs/               protocols, custom descriptor, wiring
├── scripts/            fleet-2027 checkout helper
└── .github/workflows/  host and firmware checks, release artifacts
```

`can-bus-core` is the only place that builds or decodes a motor frame. Firmware and GUI both use its
catalogue; neither has a copy of the protocol table.

## Prerequisites

- Rust 1.100.0, as pinned by `rust-toolchain.toml`; `rustfmt`, `clippy`, and the
  `thumbv7em-none-eabihf` target.
- `probe-rs` and a CMSIS-DAP, ST-Link or J-Link probe.
- `fleet-2027` as a read-only sibling. The path dependencies expect
  `can-bus-test/../../fleet-2027/fleet-2027`:

```sh
cd can-bus-test
./scripts/setup-fleet.sh
```

That script only clones the dependency; this project never writes to `fleet-2027`.

Linux GUI packages: `libudev-dev`, `libxkbcommon-dev`, `libwayland-dev`, `libx11-dev`,
`libgl1-mesa-dev`, `pkg-config`. macOS and Windows need no extra package.

## Build and flash the firmware

```sh
cd firmware
./build_flash.command        # macOS/Linux
```

```powershell
cd firmware
.\build_flash.ps1            # Windows
```

Equivalent commands:

```sh
cargo build --release
probe-rs download --chip STM32H723VGTx --verify \
  target/thumbv7em-none-eabihf/release/can-bus-test
probe-rs reset --chip STM32H723VGTx
```

The probe and the board's USB-C port are two different USB devices. The GUI connects to the board's
USB-C port, not the probe's serial port.

## Run the GUI

```sh
cd gui
./run.command                 # macOS/Linux
```

```powershell
cd gui
.\run.ps1                     # Windows
```

Or, from the repository root:

```sh
cargo run --release -p can-bus-gui
cargo run --release -p can-bus-gui -- --demo    # no board needed
```

`--demo` feeds synthetic telemetry so the interface can be checked without hardware.

## Use

1. Power the board from USB or the external supply, and connect the board's USB-C port to the
   computer.
2. In the GUI, press `Refresh`, choose the board's `usbmodem`/`ttyACM`/`COM` port, then `Connect`.
   The firmware answers with `CAPS` and `STATUS`; the current motor list is sent automatically.
3. Open `Motors...`. For each motor choose its CAN ID, model and control mode. The mode list is
   filtered by the model. `Apply config` sends the list; it is refused while the test is running.
4. Set each target, or use `Target all`. Choose closed loop or open loop, then `START`.
5. Watch `Bus load`, `Session loss`, each motor's `Age`/`Loss`, TEC/REC and the speed plot. `STOP`
   and `ZERO` send the mode's disarm or zero command.
6. `Clear stats` resets the counters while stopped. `Save`/`Load` keep a named JSON profile under
   `profiles/`.
7. A test that runs while connected writes `logs/can-bus_<epoch>.csv`, one row per telemetry line.

The firmware starts only when every configured motor has replied within 200 ms. While running, it
stops on three seconds without a host command, 100 ms without any feedback, or the host
disconnecting. A motor whose feedback is missing is commanded to zero; position and hybrid modes
drop the setpoint rather than continue ramping.

## Why the firmware is not generated per motor list

The board carries every protocol, and the motor list is runtime data. That is what makes the same
downloaded firmware work for any mix of supported motors, and it means the user does not need a Rust
toolchain to change a motor. The GUI's `Save` writes a JSON profile, not a new image; the profile can
be reapplied after a board reset.

If a protocol is missing, either describe it with the custom editor (one command value, up to four
feedback fields) or add a driver in `can-bus-core/src/protocol`; a multi-field command cannot be
expressed by the descriptor.

## Limits

- 64 motor slots in the firmware. The practical limit on a 1 Mbit/s bus at 1 kHz is much lower,
  usually 4 to 7 motors depending on the reply rate; the GUI and the load figure show the truth.
- Classic CAN only, one bus, 1 Mbit/s. CAN FD is not used.
- GM6020 voltage commands assume a 24 V supply: ±25000 maps to ±24 V.
- DAMIAO MIT scaling must match PMAX/VMAX/TMAX in the motor's registers. The GUI sends the model
  defaults; edit them per motor if the registers were changed.
- LingKong speed/position commands are rotor-side; the driver applies the model's gear ratio. The
  reply's shaft is not documented, and the fleet reads it as output-side.
- The custom descriptor supports one command value; a multi-field command needs a driver.
- 64 slots is a firmware array, not a promise that 64 motors fit a 1 kHz bus.

## Verification

```sh
cargo fmt --all --check
cargo clippy --workspace --all-targets -- -D warnings
cargo test --workspace
cargo build --release -p can-bus-gui

cd firmware
cargo clippy --release -- -D warnings
cargo build --release
```

CI runs the host checks on Windows, Linux and macOS, and the firmware build on Linux. The project has
been built and its host tests run on macOS; **no motor, bus or probe was available, so no firmware
has run on hardware.** See the commit trailers for the same statement.

## Commits

Conventional Commits, one change per commit, with a body that says what changed, why and how it was
checked. Firmware commits end with `Not run on hardware.` until a bench run replaces it.
