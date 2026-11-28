# CAN bus test platform

A reusable replacement for the two per-motor `can-test` projects: one DM-MC-02 firmware that
carries every supported motor protocol, and one cross-platform GUI that configures the motors on
the bus and shows the bus load, loss rate and speed curves live.

The firmware is configured over the board's USB CDC port, so changing the motor mix does not
require a rebuild or a reflash. The protocol catalogue lives in `can-bus-core`; the firmware only
wires USB, CAN and that crate together.

Documentation and the first working build follow in the next commits.
