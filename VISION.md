# FastPnP Vision

FastPnP is a fast, deterministic, cross-platform Pick-and-Place (SMT) controller written in Rust.

## Core Principles

1. **No JVM, instant startup:** Native binary with predictable latency for motion and vision.
2. **One command set:** Everything a user can do in the GUI goes through the same `fastpnp-engine` commands as CLI and automation.
3. **Hardware-free testing:** Every feature must be testable against the built-in `fastpnp-hal` simulator without a physical machine.
4. **Git-friendly project files:** Deterministic formatting and stable IDs so saving a project produces minimal diffs.
5. **Clean-room implementation:** Do not copy GPL code; use public specifications (G-code, KiCad `.pos`, CSV) and open Rust crates.
