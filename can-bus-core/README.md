# can-bus-core

The reusable half of the platform: every motor protocol, the slot table that mixes them, the speed
loop and the counters. `no_std`, no heap, `#![forbid(unsafe_code)]`; it builds on the MCU and on the
host, where its tests run.

| Module | Contents |
|---|---|
| [catalog](src/catalog.rs) | models, modes, output units, per-model ranges and defaults |
| [protocol](src/protocol) | DJI, DAMIAO, LingKong and custom frame codecs |
| [slots](src/slots.rs) | a motor's configuration and its validation errors |
| [app](src/app.rs) | slot table, command grouping, 1 kHz loop, disarm behaviour |
| [pid](src/pid.rs) | speed loop |
| [stats](src/stats.rs) | bus and per-motor counters |
| [telemetry](src/telemetry.rs) | fixed-capacity formatting buffer |

The protocol modules are the only place that turns a motor's state into bytes. A board's firmware
does not know a single motor frame.

```sh
cargo test -p can-bus-core
```

The tests use frame vectors from the manuals and the fleet's protocol notes: GM6020 current and
voltage, M3508 scaling, DAMIAO MIT timing, LingKong speed conversion, custom descriptors, ID
collisions, a mixed slot table and the telemetry field count.
