# CAN frames and bus checks

HAL-independent CAN frames used by devices and board links. `Frame` carries a standard 11-bit ID
and up to 8 data bytes; `FdFrame` carries a standard ID and one of the CAN FD payload lengths up to
64 bytes. Constructors reject invalid IDs or lengths; `Frame::from_array` takes a full 8-byte array,
so only its ID can be invalid, and it panics on one. Board support converts these types to and
from HAL frames at the bus boundary.

Devices declare their bus IDs and shared-frame slots as `Use` values. Calling `check` in a const
context rejects conflicting IDs or slots at build time. It also rejects a bus mixing CAN FD with
a device that cannot tolerate FD frames. A shared classic frame has four two-byte slots; devices
using different slots of the same frame may coexist.

This crate is `no_std`, uses no heap and has no dependencies. Run `cargo test --target host-tuple
--locked` from this
directory, or use the [repository verification commands](../CONTRIBUTING.md#verification).
