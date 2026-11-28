# can-bus-firmware

The DM-MC-02 image. It opens CAN1 at 1 Mbit/s, runs `can-bus-core` at 1 kHz, and exposes USB CDC ACM
for commands and telemetry. It contains no motor protocol.

```sh
./build_flash.command      # macOS/Linux, builds and runs probe-rs
.\build_flash.ps1          # Windows
```

The probe and the board's USB-C port are separate USB devices. The GUI connects to the latter.

Statics live in the board's 64 KiB DTCM window, so the USB pipe, input channel and telemetry buffer
are deliberately small. `App` (64 slots) sits in a `StaticCell` rather than on the stack.

Commands and replies:

```text
CAPS
STATUS
CFG CLEAR
CFG ADD <model> <mode> <can_id> <master_id> <limit> <kp> <ki> <kd> <p_max> <v_max> <t_max> [hex]
CFG END
TARGET [slot] <rpm>
OPEN ALL|slot <value>
LOOP CLOSED|OPEN <value>
PID <slot> <kp> <ki> <kd>
MIT <slot> <kp> <kd>
START STOP ZERO CLEAR PING HELP
```

Every reply starts with `$R,`; notices start with `#`. Telemetry starts with `$S,` and is documented
in [../docs/protocols.md](../docs/protocols.md). The board stops on command timeout, lost feedback or
host disconnect, and refuses to start until every configured motor has replied within 200 ms.

No firmware in this repository has run on hardware: no probe or motor was available while it was
built.
