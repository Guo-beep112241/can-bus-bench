# Vendored dependencies

These crates are copied unmodified from [fleet-2027](https://github.com/trident-rm/fleet-2027), so
this repository builds without a sibling checkout. Keep their relative layout: the vendored
`Cargo.toml` files still point at each other.

- Source: <https://github.com/trident-rm/fleet-2027>
- Revision: `15cfc2fee775f678a8278f3483900a19219d32f6`
- Copied: 2026-11-28
- License: MIT OR Apache-2.0, copyright the fleet-2027 developers. See the repository's
  [LICENSE-MIT](../LICENSE-MIT) and [LICENSE-APACHE](../LICENSE-APACHE).

| Path here | Upstream path |
|---|---|
| `embedded-kit/can-frame` | `embedded-kit/can-frame` |
| `embedded-kit/validate` | `embedded-kit/validate` |
| `embedded-kit/devices` | `embedded-kit/devices` |
| `embedded-bsp/dm-mc02` | `embedded-bsp/dm-mc02` (without `bringup`) |

`embedded-kit` and `dm-mc02` keep their own workspaces and member lists, trimmed to the crates
above. `dm-mc02` keeps `build.rs` and `memory.x`, which its firmware consumers need for linking.

## Updating

From a fleet-2027 checkout at the desired revision:

```sh
rsync -a --exclude target --exclude .git --exclude Cargo.lock --exclude .cargo \
  fleet-2027/embedded-kit/Cargo.toml vendor/embedded-kit/
for crate in can-frame validate devices; do
  rsync -a --exclude target --exclude .git --exclude Cargo.lock --exclude .cargo \
    "fleet-2027/embedded-kit/$crate" vendor/embedded-kit/
done
rsync -a --exclude target --exclude .git --exclude Cargo.lock --exclude .cargo \
  --exclude bringup fleet-2027/embedded-bsp/dm-mc02 vendor/embedded-bsp/
```

Then restore the trimmed `members` lists, update the revision above, and run the workspace checks.
Do not edit the vendored sources here: a local change makes future resyncs a manual merge.
