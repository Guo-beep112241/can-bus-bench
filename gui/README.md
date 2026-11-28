# can-bus-gui

The serial console. eframe/egui on the host, `serialport` for the board's USB CDC port. One binary
for Windows, Linux and macOS.

```sh
./run.command               # macOS/Linux
.\run.ps1                   # Windows
cargo run --release -p can-bus-gui -- --demo
```

`--demo` generates telemetry without a board. `--setup` opens the motor window at launch, which is
useful for screenshots and for checking a profile without connecting.

The window has the same shape as the two existing test GUIs: connection bar, test controls, the live
bus counters, a 30 s speed plot, a per-motor table and the board log. `Motors...` adds the parts the
old GUIs hardcoded: a row per CAN ID with a model and mode dropdown, per-motor target and open-loop
value, and an advanced panel for limits, PID, MIT gains and DAMIAO ranges.

Profiles are JSON under `profiles/`; CSV logs are under `logs/`. The motor list is sent over serial
when `Apply config` is pressed and again on every Connect.
