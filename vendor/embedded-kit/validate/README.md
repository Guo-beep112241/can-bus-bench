# validate

Member of the [embedded-kit workspace](../Cargo.toml). Run `cargo test --target host-tuple` here,
or `cargo test --target host-tuple --workspace` at the project root.

Soft assertions for firmware that must keep running: `check!(condition, "message", args...)`
evaluates to whether `condition` holds. When it does not, the failure is counted and logged, and
the code carries on. Use it for what should never happen but must not stop a robot: a reply that
breaks the vendor's protocol, a command past a motor's range.

| Part | What it does |
|---|---|
| `check!` | Counts a failure at its call site and in `total`; logs the site's 1st, 2nd, 4th, 8th... failure with `defmt::warn!` |
| `total()` | Every failure since boot, for a board to show or relay |
| `failures_on_this_thread()` | With the `std` feature: the failures of the checks run on this thread, so a host test sees only its own |

- **Logging:** a failure logs only in a crate with a `defmt` feature that is on, since `check!`
  expands to `defmt::warn!` in the calling crate. A crate using `check!` declares
  `defmt = ["dep:defmt"]`, and a firmware that logs turns it on. Without it, failures are only
  counted.
- **Rate limit:** a check that fails every tick logs 1, 2, 4, 8... times, not every tick, with
  the count on a second line.

No dependencies; `cargo test --target host-tuple` runs its tests on the host.
