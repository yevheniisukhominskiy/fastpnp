# FastPnP

Fast, deterministic, cross-platform Pick-and-Place (SMT) controller written in Rust.

> **Status:** Early development (`0.1.0 MVP` in progress). See [ROADMAP.md](ROADMAP.md) for the iteration plan.

## Why FastPnP?

- **Native & Fast:** Built in Rust with no JVM overhead and predictable latency for motion and vision.
- **One Command Set:** GUI, CLI, and MCP (AI agent tools) all drive the same `fastpnp-engine` command pipeline.
- **Hardware-Free Testing:** Built-in `fastpnp-hal` simulator lets you develop and test jobs without a physical machine.
- **Git-Friendly Projects:** Deterministic JSON formatting and stable IDs.

## Workspace Architecture

| Crate | Responsibility |
| --- | --- |
| `crates/units` | Physical units (`Mm`, `Deg`, `Location`, `Point2D`) |
| `crates/engine` | Project model, validation, commands, undo/redo (no UI, no I/O) |
| `crates/hal` | Hardware traits (`MotionController`, cameras, actuators) + simulator |
| `crates/storage` | Deterministic JSON project save/load and importers |
| `crates/mcp` | MCP adapter exposing engine/HAL tools for AI agents |
| `crates/app` | Top-level application composition |
| `apps/fastpnp-cli` | CLI launcher and headless runner |

## Quick Start

```sh
cargo build --workspace
cargo test --workspace
cargo run -p fastpnp-cli
```

## Contributing

Read [VISION.md](VISION.md), [AGENTS.md](AGENTS.md), and [CONTRIBUTING.md](CONTRIBUTING.md) before opening a PR.
Check [ROADMAP.md](ROADMAP.md) or GitHub Issues, comment `claimed` on an issue you want to take, and run `cargo fmt --check`, `cargo clippy --workspace --all-targets -- -D warnings`, and `cargo test --workspace` before submitting.

## License

Dual-licensed under `MIT OR Apache-2.0`.

---

# FastPnP (Українською)

Швидкий, детермінований, кросплатформний контролер для SMD-установників (Pick-and-Place), написаний на Rust.

> **Статус:** Рання розробка (`0.1.0 MVP` у процесі). План ітерацій дивіться у [ROADMAP.md](ROADMAP.md).

## Чому FastPnP?

- **Нативний та швидкий:** Написаний на Rust без JVM, з передбачуваною затримкою для руху та машинного зору.
- **Єдиний набір команд:** GUI, CLI та MCP (інструменти для AI-агентів) працюють через один і той самий конвеєр команд `fastpnp-engine`.
- **Тестування без заліза:** Вбудований симулятор `fastpnp-hal` дозволяє розробляти та тестувати завдання без фізичного верстата.
- **Зручність для Git:** Детерміноване форматування JSON та стабільні ID.

## Архітектура Workspace

| Крейт | Відповідальність |
| --- | --- |
| `crates/units` | Фізичні одиниці (`Mm`, `Deg`, `Location`, `Point2D`) |
| `crates/engine` | Модель проєкту, валідація, команди, undo/redo (без UI та I/O) |
| `crates/hal` | Інтерфейси обладнання (`MotionController`, камери, актуатори) + симулятор |
| `crates/storage` | Детерміноване збереження/завантаження JSON та імпортери |
| `crates/mcp` | MCP-адаптер для керування через AI-агентів |
| `crates/app` | Композиція застосунку |
| `apps/fastpnp-cli` | CLI-запуск та headless-режим |

## Швидкий старт

```sh
cargo build --workspace
cargo test --workspace
cargo run -p fastpnp-cli
```

## Як долучитися

Перед створенням PR прочитайте [VISION.md](VISION.md), [AGENTS.md](AGENTS.md) та [CONTRIBUTING.md](CONTRIBUTING.md).
Оберіть завдання у [ROADMAP.md](ROADMAP.md) або GitHub Issues, залиште коментар `claimed` та перед відправкою PR запустіть `cargo fmt --check`, `cargo clippy --workspace --all-targets -- -D warnings` і `cargo test --workspace`.

## Ліцензія

Подвійна ліцензія: `MIT OR Apache-2.0`.
