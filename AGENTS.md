# Code style

This project consumes `fleet-2027` read-only and follows its [AGENTS.md](../fleet-2027/fleet-2027/AGENTS.md):
100-column lines, `cargo fmt`, Clippy with warnings denied, `no_std` with no heap and
`#![forbid(unsafe_code)]` outside the board support crate, units in public names, comments only
where the code cannot explain itself, and tests named as sentences.

Project-specific rules:

- Motor bytes belong in `can-bus-core/src/protocol`; the firmware and GUI never build a frame.
- A new model is a catalogue entry plus, only if its frame differs, a driver in the protocol crate.
- The firmware has no heap and a 64 KiB static RAM window. Anything large goes in a `StaticCell` and
  the linker is the arbiter.
- A behavior change updates [docs/protocols.md](docs/protocols.md) and the README in the same
  commit.
- Firmware commits end with `Not run on hardware.` until a bench run replaces it.
