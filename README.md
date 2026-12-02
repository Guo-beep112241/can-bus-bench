# CAN bus bench

English version | [中文版](README.zh-CN.md)


This bench tests the realtime CAN load with multiple motors across three buses: classic CAN on CAN1
and CAN FD on CAN2/CAN3.

The main controller is DM-MC-board02 designed by Damiao Technology.

This repo provides an example DM-MC-02 firmware for your reference, which include some basic can protocols of motors used for RoboMaster competition.

It also provides a Rust GUI that configures
the motors on its bus and shows the bus load, loss rate and speed curves live.




- Firmware: Rust + Embassy, `thumbv7em-none-eabihf`, STM32H723VGTx.
- GUI: Rust + eframe/egui + serialport, one binary for Windows, Linux and macOS.
- Host link: the board's USB-C port, USB CDC ACM. 
- Buses: CAN1 classic at 1 Mbit/s; CAN2/CAN3 CAN FD at 1 Mbit/s nominal and 5 Mbit/s data.
- Data: 100 Hz telemetry per bus (50 Hz above 16 motors), 1 kHz control and counters, CSV log.





## Supported motors

| Vendor | Models | Modes |
|---|---|---|
| DJI | GM6020 | current, voltage |
| DJI | M3508 + C620, M2006 + C610 | current |
| DAMIAO | J4310, J4310P, J4340, J4340P, J6248P, J8009, J8009P | MIT, position-velocity, velocity, force-position, one-to-four current (experimental) |
| LingKong | MG4005, MG4010, MG5010, MG6010, MG8016, MG10015, MF9015, MF9025, MS9015, MS9025 | torque, speed, multi-turn position, speed-limited multi-turn, single-turn, incremental, MS open loop, MG/MF broadcast torque |

CAN1 accepts every model in the table. CAN2/CAN3 are CAN FD buses and only offer the confirmed
DAMIAO FD models: DM4310, DM4310P, DM4340, DM4340P, DM6248P, DM8009 and DM8009P, with MIT,
position-velocity, velocity and force-position; the shared one-to-four current mode stays on CAN1.
DJI, LingKong and custom motors are classic-only here. DAMIAO's FD application layer is still the
8-byte protocol; the frame is sent as a true FD frame with bit-rate switching.

 **If the motor you used is not in the supported list, you may check its CAN protocol and set it in “Custom CAN protocol” (CAN1 only).** 


The Frame layouts, scales and the points where the code departs from a manual are in
[docs/protocols.md](docs/protocols.md). 

The custom descriptor is in
[docs/custom-protocol.md](docs/custom-protocol.md).

## Repository layout

```text
can-bus-test/
├── can-bus-core/       no_std protocol catalogue, slot table, PID, statistics, telemetry
├── firmware/           the DM-MC-02 image; USB, CAN and 1 kHz loop, no motor protocol
├── gui/                the eframe/egui serial console
├── vendor/             vendored fleet-2027 crates: can-frame, validate, devices, dm-mc02
├── docs/               protocols, custom descriptor, wiring
└── .github/workflows/  host and firmware checks, release artifacts
```


## Prerequisites

- Rust 1.100.0, as pinned by `rust-toolchain.toml`; `rustfmt`, `clippy`, and the
  `thumbv7em-none-eabihf` target.
- `probe-rs` and a CMSIS-DAP, ST-Link or J-Link probe.
- No separate checkout: `can-frame`, `validate`, `devices` and `dm-mc02` are vendored under
  `vendor/` at the revision recorded in [vendor/UPSTREAM.md](vendor/UPSTREAM.md).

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

## Download a prebuilt app

Each GitHub Release carries native packages:

| System | Asset | How to open |
|---|---|---|
| Windows | `can-bus-gui-<version>-windows-x64.zip` | Unzip and run `CAN Bus Bench.exe` |
| macOS | `can-bus-gui-<version>-macos-universal.zip` | Unzip and open `CAN Bus Bench.app` |
| Linux | `can-bus-gui-<version>-linux-amd64.deb` | `sudo apt install ./can-bus-gui-*.deb`; add the user to `dialout` if the serial port is denied |

The app looks for the board's USB identity (`0xC0DE:0xCAFE`), selects that port and connects on
startup. If the board was plugged in later, press `Refresh` and then `Connect`. The first launch may
be blocked by SmartScreen or Gatekeeper because the packages are not code-signed; see `USAGE.txt`
inside the archive.

## Run the GUI from source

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

The Theme selector in the top-right follows the system appearance by default and can be set to
System, Dark or Light. The bottom Board messages log can be collapsed with its Collapse/Expand
button.

## Use

1. Power the board from USB or the external supply, and connect the board's USB-C port to the
   computer.
2. In the GUI, press `Refresh`, choose the board's `usbmodem`/`ttyACM`/`COM` port, then `Connect`.
   Tick the buses to enable in the top `Buses` row. The firmware answers with `CAPS` and `STATUS`;
   the motor lists of the enabled buses are sent automatically.
3. Open `Motors...` and choose the bus tab. For each motor choose its CAN ID, model and control
   mode. CAN2/CAN3 only list the confirmed DAMIAO FD models and modes. `Apply config` sends the
   lists; it is refused while the test is running.
4. Set each target, or use `Target all` for the bus shown in the metrics tab. Choose closed loop or
   open loop, then `START` (all enabled buses).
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

- CAN1 has 64 motor slots; CAN2 and CAN3 have 32 each. The practical limit on a 1 Mbit/s classic
  bus at 1 kHz is much lower, usually 4 to 7 motors; the GUI and load figure show the truth.
- CAN2/CAN3 use 8-byte DAMIAO FD frames with 1 Mbit/s arbitration and 5 Mbit/s data. The motors
  must be configured for CAN FD at the same data rate; a classic-configured motor will corrupt FD
  frames. Feedback longer than eight bytes is not supported.
- FD mode selection uses the official DAMIAO 8-byte layouts; no 64-byte application protocol is
  defined. DM4310P is included from the vendor selection material, but its manual only promises
  classic CAN, so verify that unit's firmware before using it on an FD bus.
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
