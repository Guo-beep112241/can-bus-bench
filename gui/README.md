# can-bus-gui

The serial console. eframe/egui on the host, `serialport` for the board's USB CDC port. One binary
for Windows, Linux and macOS.

```sh
./run.command               # macOS/Linux
.\run.ps1                   # Windows
cargo run --release -p can-bus-gui -- --demo
```

