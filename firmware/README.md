# can-bus-firmware

The DM-MC-02 image. It opens CAN1 as classic CAN at 1 Mbit/s and CAN2/CAN3 as CAN FD at 1/5 Mbit/s,
runs one `can-bus-core` application per bus at 1 kHz, and exposes USB CDC ACM for commands and
telemetry. It contains no motor protocol.

```sh
./build_flash.command      # macOS/Linux, builds and runs probe-rs
.\build_flash.ps1          # Windows
```

The probe and the board's USB-C port are separate USB devices. The GUI connects to the latter.

Statics live in the board's 64 KiB DTCM window, so the USB pipe, input channel and telemetry buffer
are deliberately small. CAN1 has an `App<64>`; CAN2/CAN3 each have an `App<32>`. All three sit in
`StaticCell`s rather than on the stack, and the firmware asserts the resulting RAM size.

Commands and replies:

```text
CAPS
STATUS
BUS <n|CANn|ALL> ON|OFF
[CANn] CFG CLEAR
[CANn] CFG ADD <model> <mode> <can_id> <master_id> <limit> <kp> <ki> <kd> <p_max> <v_max> <t_max> [hex]
[CANn] CFG END
[CANn] TARGET [slot] <rpm>
[CANn] OPEN ALL|slot <value>
[CANn] LOOP CLOSED|OPEN <value>
[CANn] PID <slot> <kp> <ki> <kd>
[CANn] MIT <slot> <kp> <kd>
START STOP ZERO CLEAR PING HELP
```

A command without a `CANn` prefix addresses CAN1. `START/STOP/ZERO/CLEAR` cover every enabled bus.
CAN2/CAN3 accept only the confirmed DAMIAO FD models and modes; see
[../docs/protocols.md](../docs/protocols.md).

Every reply starts with `$R,`; notices start with `#`. Telemetry starts with `$S,` and is documented
in [../docs/protocols.md](../docs/protocols.md). The board stops on command timeout, lost feedback or
host disconnect, and refuses to start until every configured motor has replied within 200 ms.

No firmware in this repository has run on hardware: no probe or motor was available while it was
built.
