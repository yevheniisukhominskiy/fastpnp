# FastPnP: Rules for Agents and Contributors

Read [VISION.md](VISION.md) first. Keep PRs small, focused, and verifiable.

Use the [documentation map](docs/README.md) to find the contracts for the area you are modifying.

## Claiming Issues

Before implementing an issue on GitHub:
1. Check open PRs and comments to make sure nobody is already working on it.
2. Leave a `claimed` comment stating the scope you will implement.
3. Reference the issue in your PR description (`Fixes #123` or `Part of #123`).

## Architecture & Module Boundaries

- **Engine owns state:** All project mutations go through `fastpnp-engine::Command`. Never mutate project state directly from UI or CLI.
- **HAL abstracts hardware:** Never hardcode serial ports or camera APIs inside `engine` or `app`. Implement traits in `fastpnp-hal` and keep `SimulatedController` working.
- **Strict lints:** `unsafe`, `unwrap()`, `expect()`, `panic!()`, `todo!()`, and `unimplemented!()` are denied at the workspace level. Return `Result` with typed `thiserror` enums.
- **Doc comments:** Add `///` doc comments for all new public types, traits, and functions.

## Verification Before Opening a PR

Run these commands from the repository root:

```sh
cargo fmt --check
cargo clippy --workspace --all-targets -- -D warnings
cargo test --workspace
```
