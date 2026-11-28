# devices

Member of the [embedded-kit workspace](../Cargo.toml). Run `cargo test --target host-tuple` here,
or `cargo test --target host-tuple --workspace` at the project root.

See [coordinate conventions](../docs/coordinates.md): decoded sticks use X forward, Y left;
raw receiver channels and relay bytes retain their wire encoding.

Domain-neutral device drivers: each device's protocol, one module each. A
module knows its device's IDs, builds its frames and decodes its replies. The firmware owns the
transport and robot policy; shared helpers enforce protocol ordering and feedback freshness.
Everything builds on the host, and `cargo test --target host-tuple` here runs every module's tests.

| Module | Device |
|---|---|
| [motor](src/motor) | Every motor model on the CAN buses, one struct each: below |
| [bmi088](src/bmi088.rs) | The IMU, over embedded-hal's SPI and GPIO traits, which each board crate names on its own bus; the only module that does I/O |
| [dr16](src/dr16.rs) | The DR16 remote's DBUS frame, as relayed (`Raw`) and as read (`Dr16`), and per-key press tracking |

`Expiring<T>` ([expiring.rs](src/expiring.rs)) holds an input's latest value with the `Instant` it
arrived and returns it only within its timeout of `now`. Every motor driver keeps its feedback in
one, and each firmware keeps its remote and board-link inputs in one.

RoboMaster referee messages and the fleet's legacy supercap protocol belong to the consuming
firmware project, alongside its robot subsystems and application links. DR16 decoding and key
tracking stay here because they describe device inputs without mapping them to robot actions.
`KeyTracker` assumes a 1 kHz update rate, with a 100 ms long-press threshold and a 200 ms release
window. Its `Double` state requires a short press followed by a press held for 200 ms. These are
library behavior, separate from the caller's key bindings.

No trait spans them. Each motor differs in how it is commanded, enabled and kept on the bus (DJI's
shared frames, the MG4010's one frame in flight, the DAMIAO's revive), which a common shape would
hide.

## motor

One struct per motor model, shared by both boards, in one file per vendor, all re-exported from
`devices::motor`: [dji.rs](src/motor/dji.rs), [dm.rs](src/motor/dm.rs) (DAMIAO) and
[lk.rs](src/motor/lk.rs) (LingKong). [mod.rs](src/motor/mod.rs) holds what they share: `Revive`,
the rpm conversions, and the rotor turn counter. Each struct knows its CAN IDs, builds its command
frames and decodes its feedback; it never sends, since the firmware owns the bus.

The vendors' specs and protocols, and where this code departs from them, are in
[docs/motor](../docs/motor/README.md).

Each motor struct, and the BMI088, checks what it reads and sends against its vendor's manual
with `validate::check!`, which counts a failure and, with this crate's `defmt` feature, logs it,
but never panics:
- a reply outside its documented ranges, or on the motor's ID but not a reply its protocol lists;
- a DAMIAO fault state, or an MG4010's error flags;
- a rotor that moved near half a turn between two frames;
- a command that is NaN or past its motor's range, which is still clamped and sent;
- a BMI088 configuration readback mismatch, including the register and expected/actual bytes;
- a BMI088 temperature outside the chip's operating range, -40 to 85 °C.

Where they can, the checks test the assumptions in the
[bench backlog](../../docs/hardware/bench-backlog.md): a one-to-four angle past 8192 counts, or an
MG4010 speed past its output's no-load speed, fails one.

There is no shared motor type or trait. Every feedback struct has `angle_rad` (the output shaft,
within ±π of the motor's zero for an absolute encoder, counted from boot for one without) and
`velocity_rad_s`, so moving an axis to another motor does not rename what it reads. Commands,
output units and enabling still differ, as the tables below show.

Every motor keeps its latest feedback in an `Expiring`, with the timeout its constructor takes:
`receive(&mut self, frame, at)` keeps it if the frame is the motor's and says whether it was, and
`feedback(now)` gives it, `None` before the first and once the latest is `timeout` old. A board
picks each motor's timeout; nothing reads stale feedback. Every motor but the MF9025 has `uses()`,
the IDs it puts on its bus as `can_frame::Use`s, for a board's `can_frame::check`.

A motor in a protocol mode set on the motor is its own struct, so a board's type names its mode
and its limits: the DM4310 in MIT mode is `Dm4310Mit`, in one-to-four mode `Dm4310Multi`, and the
DM4310P, which differs only in its torque range, is `Dm4310PMit`. The LK MF9025 takes either kind
of command at any time, so its two modes are two command functions on one struct.

### Shared frames

Motors that share a command frame take one slot each. The frame is built by a free function from
four slots' raw values, each from its model's `raw_current`, so models mix in one frame; pass 0 for
an unused slot. Each model's `id()` gives its slot, and its `command` is the shortcut for four of
it.

| Frame | Function | Byte order | Models |
|---|---|---|---|
| 0x200 | `dji_command` | Big-endian | `DjiM3508`, `DjiM2006` at IDs 1 to 4 |
| 0x1FF | `dji_command_high` | Big-endian | `DjiM3508`, `DjiM2006` at IDs 5 to 8, as the engineer's lower board's front-right wheel |
| 0x1FE | `Gm6020::command` | Big-endian | `Gm6020` at IDs 1 to 4 |
| 0x2FE | `Gm6020::command_high` | Big-endian | `Gm6020` at IDs 5 to 7 |
| 0x3FE | `dm_multi_command` | Little-endian | Every `Dm*Multi` at IDs 1 to 4 |
| 0x4FE | `dm_multi_command_high` | Little-endian | Every `Dm*Multi` at IDs 5 to 8 |
| 0x280 | `lk_multi_command` | Little-endian | `Lk9025`, `Lk4010`, `Lk8016`, `Lk9015` at IDs 1 to 4 |

### DJI

No DJI motor has an enable: each drives the current in the last command it received, and sends its
feedback every millisecond unasked, big-endian. The C620 and C610 report only the rotor angle, so
`RotorCounter` counts rotor turns into an output-shaft angle, and each must see every one of its
frames.

| Struct | Driven | Command | Output unit | `angle_rad` | Feedback ID | IDs |
|---|---|---|---|---|---|---|
| `DjiM3508` (C620) | Chassis and loader (chassis board), friction wheels (gimbal board), the engineer's yaw (upper board), wheels and tracks (lower board) | ±16384 for ±20 A | A (torque constant unmeasured) | Counted from rotor turns since boot through the constructor's gearbox ratio, not wrapped | 0x200 + ID | C620 button, 1 to 8 |
| `DjiM2006` (C610) | The engineer's head pitch (upper board) | ±10000 for ±10 A | A (torque constant unmeasured) | Counted from rotor turns since boot, 36:1, not wrapped | 0x200 + ID | C610 button, 1 to 8 |
| `Gm6020` | No | ±16384 for ±3 A, current mode | A (0.741 Nm/A from DJI, unmeasured) | Absolute within ±π | 0x204 + ID | Switches, 1 to 7 |

### DAMIAO

A DAMIAO motor's mode is set on it with the DAMIAO debug tool. The models in one mode differ only
in their ranges, so each mode is one macro, `dm_mit!` and `dm_multi!`, and a model is one
invocation of it, with its ranges; a new model is a new invocation. Every model in a mode reports
in one feedback type, `DmMitFeedback` or `DmMultiFeedback`.

In MIT mode it takes `command(p, v, kp, kd, torque_nm)` on its own ID, and replies to each command
from its master ID with `angle_rad` within ±PMAX (π) and its torque in Nm. It must be switched on:
`clear_error` then `enable`, at boot and again by `Revive`. Its ranges must match those set on the
motor, or every command and reading is scaled wrong.

MIT-mode constructors reject command or feedback IDs above `0x7FF` immediately. Constant motor
definitions with invalid IDs fail during const evaluation. Bus checks still verify ID collisions
and FD compatibility.

| Struct | Driven | Velocity range | Torque range |
|---|---|---|---|
| `Dm4310Mit` | Yaw and pitch on the sentry and infantry 1 and 2, the hero's yaw and loader (chassis board) | ±30 rad/s | ±10 Nm |
| `Dm4310PMit` | The hero's pitch (chassis board) | ±30 rad/s | ±12.5 Nm |
| `Dm4340Mit` | The engineer's leg joints (lower board) | ±10 rad/s | ±28 Nm |
| `Dm6248Mit` | No | ±7 rad/s | ±30 Nm |
| `Dm8009Mit` | No | ±46 rad/s | ±20 Nm |

In one-to-four mode it takes currents in `dm_multi_command`, needs no enable, and sends its feedback
every tick unasked on 0x300 + ID, with `angle_rad` absolute within ±π. Its IDs are 1 to 8.

| Struct | Driven | Current range | Torque constant |
|---|---|---|---|
| `Dm4310Multi` | The engineer's arm joints 5 and 6 (upper board) | ±10.26 A | 0.945 Nm/A, from DAMIAO |
| `Dm4310PMulti` | No | ±20.52 A | 0.882 Nm/A |
| `Dm4340Multi` | The engineer's arm joints 3 and 4 (upper board) | ±10.26 A | 4.074 Nm/A |
| `Dm4340PMulti` | No | ±10.26 A | 4.074 Nm/A; unmeasured |
| `Dm6248PMulti` | The engineer's arm joints 1 and 2 (upper board) | ±41.04 A | 3.3284 Nm/A |
| `Dm8009Multi` | Infantry 1 and 2's and the hero's leg joints (chassis board), the engineer's arm joint 0 (upper board) | ±41.04 A | 1.261575 Nm/A |
| `Dm8009PMulti` | No | ±41.04 A | 1.261575 Nm/A; unmeasured |

The one-to-four models read their reply's current in mA; which scale the motor
uses is unverified. The torque constants are unmeasured here.

### LingKong

An LK motor replies on the ID it is sent on, 0x140 + ID, within 0.25 ms. A second frame to it
queued behind the first can start with its reply, and the two collide; enough collisions took the
sentry's MG4010 bus-off, silent until powered off. Its bus sends it one frame at a time: see the
sentry chassis board's `Can2Bus`.

| Struct | Driven | Command | Output unit | `angle_rad` | Enable | IDs |
|---|---|---|---|---|---|---|
| `Lk9025` (MF9025) | No | `command(A)` on its own ID, or `raw_current` into `lk_multi_command`; ±2048 for ±16.5 A | A (torque constant unknown) | Absolute within ±π | `enable` | LK tool, 1 to 32; 1 to 4 in 0x280 |
| `Lk4010`, `Lk8016`, `Lk9015` | No | `raw_torque` into `lk_multi_command`; ±2047 for ±3, ±6 and ±12 Nm | Nm, output shaft | Absolute within ±π | None | LK tool, 1 to 4 |
| `Mg4010` | The loader on the sentry and infantry 1 and 2 (chassis board) | `command(A)` on its own ID, ±2048 for ±33 A | A (torque constant unknown) | Counted across encoder turns since boot, not wrapped | `clear_error` then `enable`, at boot and again by `Revive`; `status_query` every 100 ms for `running` | LK tool, 1 to 32 |

The MG4010 encoder is read at its output shaft, with 10:1 configured in LK's tool. Speed is
assumed output-side but unverified: read through
the gear, the sentry's loader turned ten times too far. Its status reads motor state 0x00 when on
and 0x10 when off, LK's protocol V2.36.

### Revive

A motor that must be switched on is kept on by its bus with a `Revive` per motor:
`due(now, heard_at, running)` says when to send its `clear_error` and `enable`, at boot and at
most once a second while it has been silent for 100 ms or fresh feedback says it is not running (a
DAMIAO motor's state not 1, the MG4010's last status read off or in error). `heard_at` is the
motor's `received_at()`; `running` is `None` without fresh feedback. One powered on after the board,
faulted, or cut by the referee comes back without a reset.

### Tests and what has run

`cargo test --target host-tuple` here runs the host tests.

Only `Dm4310Mit`, `DjiM3508` and `Mg4010` have been on the bus. The models no robot here drives are
not verified on the bus. The GM6020 needs firmware with current mode, the MF9025's encoder is
assumed 16-bit, `Dm4310Multi`'s feedback rate is unverified, and LK's multi-motor frame follows LK's
protocol sheet alone.

## Queued motor traffic

`Mg4010Session` shares the loader's status/recovery sequencing and one-command reply wait.
`prepare` selects lifecycle work, `command` offers a frame, and `enqueued` advances state only
when the firmware's transport accepts it. Rejected lifecycle frames remain pending; rejected
current requests are replaced with the next tick's current. Only a valid reply received at or
after the accepted command releases its wait; otherwise it times out after `REPLY_TIMEOUT`,
10 ms. Supply the transport's queue-acceptance time to `enqueued`. The status query goes every
100th tick. The recovery retry interval starts at clear-error queue acceptance. Host tests
cover queue rejection and the full reply window after a delayed control tick.

## BMI088 reset timing

Initialization waits 1 ms after accelerometer soft reset before the dummy read that selects SPI,
then waits another 1 ms before the next access. A dummy read during reset does not establish SPI
mode. The same helper waits before selecting SPI at startup, so initialization now takes about
99 ms. Configuration readback still rejects missing or misconfigured chips.

The host model ignores SPI selection while reset is in progress. Its regression checks successful
initialization and the accelerometer leaving suspend mode. See
[Bosch's reset sequence](https://github.com/boschsensortec/BMI08x_SensorAPI/blob/master/bmi08a.c)
and the Infantry 2 bench finding in commit `f56fc1c`.

BMI088 chip-select pins use the never error type (`!`). A drop guard releases chip select after
a transaction, including an SPI error or host-test unwind. Firmware panics abort, so they do not
run this cleanup. Successful transfers flush the bus before releasing chip select.
