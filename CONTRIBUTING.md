# Contributing to `sunshow-rtos`

Thank you for your interest in contributing to **sunshow-rtos**!
We aim to build a **lightweight, resilient, and joyful** general-purpose embedded RTOS in Rust, and we welcome contributions of all kinds.

> **Language Note / 言語について**:
> Issues, Discussions, and Pull Requests are welcome in **both English and Japanese**!
> （Issue・Discussions・Pull Request は **英語・日本語のどちらでも大歓迎** です。日本語での詳細な設計方針は [docs/development_policy.md](docs/development_policy.md) および [README.ja.md](README.ja.md) もあわせてご参照ください。）

---

## 1. Ways to Contribute

- **Add new evaluation board definitions** (`boards/<board_name>/board.toml`)
- **Port new MCU families or peripheral drivers** (other STM32 families, RP2040 / RP2350, RISC-V, etc.)
- **Expand `embedded-hal` / `embedded-hal-async` trait implementations**
- **Improve examples (`examples/`), documentation (`docs/`), or QEMU / CI tooling**
- **Report bugs, share real-hardware test results, or optimize ROM/RAM footprint**

For major architectural changes or new workspace crates, please open a **GitHub Issue** (or Discussion) first so we can align on design before you spend time on implementation.

> [!IMPORTANT]
> **Pre-1.0 (`0.x`) Evolution Policy**: `sunshow-rtos` has not yet reached `v1.0.0`. While in `0.x`, we prioritize memory soundness, deterministic real-time behavior, minimal ROM/RAM footprint, and clean architectural boundaries over strict backwards compatibility. Improvements that refine public APIs, `board.toml` schemas, or storage layouts are welcome — please discuss breaking changes in an Issue first and call them out clearly in your PR description.

---

## 2. Development Environment Setup

### Option A: VS Code DevContainer (Recommended)

Open the repository in VS Code **Dev Containers** (`.devcontainer/`). It comes pre-configured with Rust cross-targets (`thumbv6m`, `thumbv7m`, `thumbv7em`, `thumbv8m.main`, `riscv32imc`), `binutils-arm-none-eabi`, QEMU, OpenOCD, and ST-Link tools.

### Option B: Host Native Toolchain

- **Rust Toolchain**: `1.85` or newer (Rust Edition 2024)
- **Cross-targets** (for embedded target checks):
  ```bash
  rustup component add rustfmt clippy llvm-tools
  rustup target add \
      thumbv6m-none-eabi \
      thumbv7em-none-eabihf \
      thumbv8m.main-none-eabihf
  ```
- Standard GNU `binutils` (`ld`, `size`) is used by `cargo xtask size` / `cargo xtask verify` for linked section footprint checks.

---

## 3. Core Architecture & Coding Guidelines

To preserve `sunshow-rtos`'s ultra-small footprint and deterministic safety, every Pull Request must follow these rules:

### 3.1 Clean Architecture & Separation of Concerns
1. **Inward Unidirectional Dependencies (DIP)**:
   - Dependencies must point strictly **inward**: from concrete outer layers (MCU registers, physical pins, CLI/wire formats, board wiring) toward abstract inner layers (port traits, domain models, use cases, OS abstractions).
2. **Keep the Generic OS Product-Agnostic**:
   - Never place product-specific or custom-PCB names, pinouts, polarities, or business rules inside `crates/`, `boards/`, or `examples/`. Only publicly available generic evaluation boards (e.g., NUCLEO boards) belong in `boards/`.
3. **No Implicit Global Backdoors**:
   - Avoid coupling layers through hidden file-scope `static` globals. Connect components explicitly via Dependency Injection (context structs/traits) or typed IPC channels.

### 3.2 Rust Safety & Footprint Rules
1. **`#![no_std]` and `no-alloc` by Default**:
   - Core crates (`sunshow-arch`, `sunshow-kernel`, `sunshow-hal`, `sunshow-subsys`) must remain `#![no_std]` with **zero heap allocation (`alloc`) by default**, relying on static storage and `O(1)` fixed-block slab pools.
2. **No `panic!` or `core::fmt` in Kernel / Drivers**:
   - Do not use `unwrap()`, `expect()`, or unchecked slice indexing in kernel or driver paths; propagate errors explicitly via `Result<T, Error>`.
   - Avoid pulling heavy `core::fmt` formatting machinery into minimal builds. CI enforces a strict minimal kernel budget of **`ROM <= 8.0 KB` and `RAM <= 2.0 KB`**.
3. **Localized `unsafe` with `// SAFETY:` Invariants**:
   - Confine `unsafe` to minimal hardware/register boundaries, context switching, and synchronization internals. The workspace enforces `unsafe_op_in_unsafe_fn = "deny"` — document the exact safety invariant with a `// SAFETY: ...` comment on every `unsafe` block.

---

## 4. Adding a New Evaluation Board

1. Create `boards/<board_name>/board.toml` (see `boards/nucleo_f401re/board.toml` or `boards/nucleo_u5a5zj_q/board.toml` as examples).
2. Run `cargo xtask verify` — it automatically discovers all `boards/*/board.toml` files and validates schema integrity and pin conflicts.
3. If a new MCU family HAL crate is needed, create `crates/sunshow-<mcu_family>/` implementing the abstract traits in `sunshow-hal`.

---

## 5. Pre-PR Verification Checklist

Before opening a Pull Request, please verify that the following commands succeed cleanly:

```bash
# 1. Verify version consistency, all board TOMLs, unit/integration tests, and ROM/RAM footprint budget
cargo xtask verify

# 2. Check #![no_std] cross-compilation across Cortex-M0+, Cortex-M4F, and Cortex-M33F
cargo xtask check-embedded

# 3. Run QEMU Cortex-M33 hardware MPU / PSPLIM / Watchdog E2E self-test
cargo xtask test-qemu

# 4. Verify zero compiler and rustdoc warnings
RUSTFLAGS="-D warnings" cargo check --workspace --all-targets
RUSTDOCFLAGS="-D warnings" cargo doc --no-deps --workspace
```

### Repository Hygiene Notes
- **Do NOT modify `VERSION` in regular PRs**: Version bumps and `+BUILD` increments are performed explicitly by maintainers via `cargo xtask bump` during releases.
- **Directories & Secrets**:
  - Place architecture/design markdown documents under `docs/`.
  - Never commit local logs (`logs/`) or credentials/keys (`*.pem`, `*.key`, `.env`, `secrets.toml`).
- **Commit Messages**:
  - Use clear prefixes such as `feat:`, `fix(<scope>):`, `docs:`, `refactor:`, `test:`, or `ci:` (English or Japanese commit messages are both fine).

---

## 6. License

Unless you explicitly state otherwise, any contribution intentionally submitted for inclusion in `sunshow-rtos` by you, as defined in the [Apache-2.0 License](LICENSE-APACHE), shall be dual licensed under [MIT](LICENSE-MIT) OR [Apache-2.0](LICENSE-APACHE), without any additional terms or conditions.
