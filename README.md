# sunshow-rtos

English | **[日本語 (README.ja.md)](README.ja.md)**

[![CI](https://github.com/alazani-red/sunshow-rtos/actions/workflows/ci.yml/badge.svg)](https://github.com/alazani-red/sunshow-rtos/actions/workflows/ci.yml)
[![License: MIT OR Apache-2.0](https://img.shields.io/badge/license-MIT%20OR%20Apache--2.0-blue.svg)](#license)
[![Rust: 1.85+ (2024)](https://img.shields.io/badge/rust-1.85%2B%20(2024)-orange.svg)](Cargo.toml)

A **lightweight, resilient, and joyful** general-purpose embedded Real-Time Operating System (RTOS) written in `#![no_std]` Rust.

`sunshow-rtos` scales under a single coherent architecture — with **zero external third-party crate dependencies** — from tiny ARM Cortex-M0+ microcontrollers (**~4.5 KB ROM / ~0.8 KB RAM** minimal kernel) up to Cortex-M4F (`NUCLEO-F401RE` / `NUCLEO-F446RE`) and Cortex-M33F (`NUCLEO-U5A5ZJ-Q` / `STM32U5A5` with per-task ARMv8-M MPU isolation for connected IoT & real-time control).

---

## Why `sunshow-rtos`?

Today's embedded Rust ecosystem leaves a gap between two extremes:
- **Bare-metal `async` runtimes** are lightweight and ergonomic, but operate as single-application libraries without preemptive thread governance, fault containment, or hardware security boundaries.
- **High-assurance microkernels** enforce strict isolation, but often carry higher footprint/IPC overhead and steeper ergonomics for everyday MCU firmware.

`sunshow-rtos` bridges this gap by combining Rust's zero-cost compile-time safety with an ultra-small preemptive kernel, intra-task `async/await` executors, and **selective hardware MPU task isolation**.

---

## Key Features

- **Hybrid Execution & Priority-Inheriting IPC**: A minimal priority-based preemptive kernel at the bottom lets each thread run a low-RAM `async/await` executor on top — unified by a priority-ordered, cancellation-safe `WaitQueue`, bidirectional `AsyncChannel` (`send().await` / `recv().await`), multi-waiter `AsyncSignal`, `PriorityMutex` (with automatic priority inheritance & faulted-task unlock recovery), `TimerTable` (`delay_ticks`, `sleep_until`, `with_timeout`), and deterministic `O(1)` `FixedSlab` pools.
- **Graduated Security, Per-Task PMSAv8 MPU & Lazy FPU**: Trusted Rust tasks run privileged with zero MPU switch overhead, while untrusted boundary tasks run unprivileged inside per-task dynamic `PMSAv8` regions (`Region 4..7` switched via alias registers in `PendSV`) + `PSPLIM` hardware stack guards, with on-demand Lazy FPU (`S16..S31`) saving and `SVCall` pointer/bounds validation (Confused Deputy defense).
- **Zero-Spin Async HAL, Tickless Idle & Shared Bus Drivers**: Sub-tick drift-compensated `SysTickTickless` (`WFI` sleep), interrupt-driven `AsyncUartPort` & `InterruptEdgePin`, priority-inheriting `SharedSpiDevice` (guaranteed CS deassertion on error) & `SharedI2cBus`, register-level STM32F4 / STM32U5 GPIO, UART, SPI, I2C, and IWDG drivers, plus generic `Lm75TempSensor` and 256B-page-splitting `JedecSpiFlash` (`JedecFlashVolume`).
- **Power-Fail-Safe Flash Storage & Brick-Proof OTA Foundation**: Bounds-checked `FlashPartition`, compact 64-byte-ROM nibble-table IEEE `CRC-32`, 16-byte ECC-Flash-compatible `NvsStore` (with power-fail-safe GC compaction) and circular `FlashRingLog`, plus `OtaSlotManager` (anti-downgrade check, streaming staging, Flash read-back CRC-32 verification, one-shot test boot, and automatic rollback on unconfirmed crash or watchdog reset).
- **Declarative Board Config (`TOML + Overlay`) & Runtime `ps` Diagnostics**: Pure-Rust zero-dependency build-time validation of GPIO, UART, SPI, I2C (open-drain enforced), Watchdog, `status = "disabled"` overrides, and Flash `[partition.*]` overlap/capacity checks — generating `rust-analyzer`-friendly Rust structs and linker scripts — alongside `core::fmt`-free stack high-watermark (`0xA5A5_A5A5` canary + min-`PSP`) and CPU utilization (`ps`) diagnostics.

*(For deep architectural details, see [docs/development_policy.md](docs/development_policy.md) — currently in Japanese.)*

---

## Try It in 30 Seconds — No Hardware Required (QEMU Cortex-M33 + MPU)

You can experience real ARMv8-M preemptive multitasking, intra-task `async/await`, and **hardware MPU / `PSPLIM` / `TaskWatchdog` fault containment & live single-task recovery** on your PC (inside the DevContainer or with `qemu-system-arm` + `thumbv8m.main-none-eabihf` installed):

```bash
# Launch the interactive shell on QEMU Arm MPS2+ AN505 (Cortex-M33 + PMSAv8 MPU)
cargo xtask run-qemu

# Or run the automated 3-fault E2E verification (also runs on every PR in GitHub Actions CI)
cargo xtask test-qemu
```

Inside the interactive `sunshow> ` shell, try injecting real hardware faults into the unprivileged `net_sandbox` task while the high-priority `ctrl_task` (10 ms period) keeps running with **zero missed deadlines** and the privileged `KERNEL_SECRET_VAULT` (`0x5AFEC0DE`) stays intact:

- `status` — Inspect live control-loop cycles, missed deadlines (`0`), vault canary, and sandbox async packets
- `ps` — Inspect live CPU busy %, Tickless Idle suppressed ticks, fault count, and per-task stack high-watermarks
- `fault mpu` — Attempt an illegal `write_volatile` to privileged kernel RAM → caught by hardware **PMSAv8 `MemManage` (`DACCVIOL`)**, isolated & auto-restarted
- `fault stack` — Overflow the sandbox stack past the hardware **`PSPLIM`** guard → caught by **`UsageFault` (`STKOF`)**, isolated & auto-restarted
- `fault hang` — Enter an uncooperative `loop {}` CPU hang → preempted by `SysTick`/`PendSV`, caught by **`TaskWatchdog`**, isolated & auto-restarted
- `selftest` — Run all 3 hardware faults & auto-recoveries back-to-back live
- `quit` — Cleanly exit QEMU via ARM Semihosting

```text
[TEST 1/3] Injecting illegal write to privileged KERNEL_SECRET_VAULT...
[ERR] fault-gov: caught MpuAccessViolation(MemManage) in task #1 (Unprivileged)!
      blocked_addr=0x38000538 pc=0x10003DEA | vault=0x5AFEC0DE [INTACT]
[INF] supervisor: task #1 isolated stack reset & restarted (#1) | ctrl_cycles=3 (0 missed)

[TEST 2/3] Injecting stack overflow past ARMv8-M PSPLIM hardware guard...
[ERR] fault-gov: caught StackOverflow(PSPLIM/UsageFault) in task #1 (Unprivileged)!
      blocked_addr=0x380015A0 pc=0x00000000 | vault=0x5AFEC0DE [INTACT]
[INF] supervisor: task #1 isolated stack reset & restarted (#2) | ctrl_cycles=9 (0 missed)

[TEST 3/3] Injecting uncooperative infinite CPU loop (preemption & TaskWatchdog)...
[ERR] fault-gov: caught WatchdogTimeout(TaskWatchdog) in task #1 (Unprivileged)!
      blocked_addr=0x00000000 pc=0x10003E34 | vault=0x5AFEC0DE [INTACT]
[INF] supervisor: task #1 isolated stack reset & restarted (#3) | ctrl_cycles=39 (0 missed)

[PASS] ALL 3 HARDWARE FAULTS CONTAINED & AUTO-RECOVERED ON CORTEX-M33!
       restarts=3 | ctrl_cycles=41 | ctrl_missed=0 | vault=0x5AFEC0DE
----------------------------------------------------------------------
[DIAG] uptime=401t cpu_busy=60.0% (busy=240t idle=160t) tickless_saved=155t/32x timers=0 faults=3
  #0 prio=1 mode=Priv state=Sleeping sw=41 ticks=0 stack=264/264/1024B(25%)
  #1 prio=2 mode=Unpriv+MPU state=Sleeping sw=76 ticks=237 stack=256/256/1728B(14%)
  #2 prio=2 mode=Priv state=Ready sw=74 ticks=3 stack=984/1364/2048B(66%)
  #3 prio=255 mode=Priv(Idle) state=Ready sw=55 ticks=160 stack=184/320/768B(41%)
```

---

## Measured Footprint (`opt-level = "z"`, Fat LTO, `--gc-sections`)

| Configuration | ROM (`text + data`) | RAM (`data + bss`) |
| :--- | ---: | ---: |
| Minimal Kernel (`F401RE`, `Shell OFF`) | **4,641 B (4.53 KB)** | **832 B (0.81 KB)** |
| Kernel + Built-in Interactive Shell (`F401RE`) | **11,403 B (11.14 KB)** | **984 B (0.96 KB)** |
| Kernel + Shell + ARMv8-M MPU (`NUCLEO-U5A5ZJ-Q`) | **11,436 B (11.17 KB)** | **984 B (0.96 KB)** |
| 4-Layer Clean Architecture Sample (`NUCLEO-F401RE`) | **19,087 B (18.64 KB)** | **5,688 B (5.55 KB)** |

*(CI continuously enforces the minimal kernel budget of `ROM <= 8.0 KB` and `RAM <= 2.0 KB` via `cargo xtask size`.)*

---

## Repository Structure

```text
sunshow-rtos/
├── Cargo.toml                 # Cargo workspace & size-optimized release profile
├── VERSION                    # Version definition (MAJOR.MINOR.PATCH+BUILD)
├── boards/                    # Generic evaluation board definitions (TOML)
│   ├── nucleo_f401re/         # NUCLEO-F401RE (STM32F401RE / Cortex-M4F)
│   ├── nucleo_f446re/         # NUCLEO-F446RE (STM32F446RE / Cortex-M4F)
│   ├── nucleo_u5a5zj_q/       # NUCLEO-U5A5ZJ-Q (STM32U5A5 / Cortex-M33F)
│   └── qemu_mps2_an505/       # QEMU Arm MPS2+ AN505 (Cortex-M33F + PMSAv8 MPU)
├── crates/                    # Product-agnostic OS core & generic drivers (zero external deps)
│   ├── sunshow-arch/          # CPU abstraction (Arch, Lazy FPU PendSV, per-task PMSAv8 MPU, SysTickTickless)
│   ├── sunshow-kernel/        # Preemptive scheduler, WaitQueue/PriorityMutex/AsyncChannel, TimerTable & diag
│   ├── sunshow-hal/           # Typestate pin ownership & sync/async UART, SPI, I2C, NorFlash, Watchdog traits
│   ├── sunshow-config/        # TOML board + overlay parser, pin/partition validator & Rust/linker codegen
│   ├── sunshow-subsys/        # DI Shell (history & cursor edit), ps diag, AsyncUart/SharedBus, NVS/RingLog & OTA
│   ├── sunshow-drivers/       # MCU-agnostic device drivers (modem sequencer, LM75 I2C temp, JEDEC SPI Flash)
│   ├── sunshow-mps2/          # Register-level Arm MPS2+ (non-blocking CMSDK UART & QEMU Semihosting) HAL
│   ├── sunshow-stm32f4/       # Register-level STM32F4 HAL (GPIO, EXTI, USART, SPI, I2C, IWDG)
│   └── sunshow-stm32u5/       # Register-level STM32U5 HAL (GPIO, EXTI, USART, FIFO SPI, AUTOEND I2C, IWDG)
├── examples/                  # Reference firmware examples
│   ├── minimal/               # TOML+Overlay codegen, hybrid scheduler & minimal footprint target
│   ├── nucleo_f401re_app/     # 4-layer Clean Architecture firmware for NUCLEO-F401RE / F446RE
│   └── qemu_mpu_demo/         # Zero-hardware Cortex-M33 MPU/PSPLIM/Watchdog fault-recovery interactive demo
├── templates/
│   └── app-starter/           # Standalone out-of-tree project template (use without forking sunshow-rtos)
├── docs/                      # Architecture & design specifications
└── xtask/                     # Unified workflow CLI (verify, footprint check, cross-check, flash)
```

---

## Quick Start

You can run the full verification and host test suite directly on a host Rust installation (`rustc` 1.85+) or inside the bundled VS Code **DevContainer** (`.devcontainer/`). Daily verification commands are side-effect-free and never mutate `VERSION`.

```bash
# Run version check, board TOML validation, all unit/integration tests, and ROM/RAM budget check
cargo xtask verify

# Measure linked ROM/RAM footprint across configurations
cargo xtask size

# Cross-check #![no_std] crates for Cortex-M0+, Cortex-M4F, and Cortex-M33F
cargo xtask check-embedded

# Run workspace unit tests directly
cargo test --workspace
```

---

## Build Your Own Firmware (Standalone Starter Template)

You do **not** need to fork `sunshow-rtos` to build your own application. Copy [`templates/app-starter`](templates/app-starter) anywhere outside this repository to start a standalone 4-layer Clean Architecture project that pulls `sunshow-*` crates via Git dependencies and configures boards in a 1-line `build.rs`:

```bash
cp -r templates/app-starter ~/my-sunshow-app
cd ~/my-sunshow-app

# Run host unit tests immediately
cargo test

# Build ARM Cortex-M33 firmware (switch "qemu_mps2_an505" in build.rs for NUCLEO or a custom board.toml)
cargo build --release --target thumbv8m.main-none-eabihf --features bare-metal
```

---

## Hardware Build, Flash & Interactive Shell (`NUCLEO-F446RE`)

Inside the DevContainer (or with `binutils-arm-none-eabi`, `stlink-tools`, and `thumbv7em-none-eabihf` installed):

```bash
# Build ARM ELF/BIN and flash via ST-LINK (--connect-under-reset for reliable attach during WFI sleep)
cargo xtask build-f446re
cargo xtask flash-f446re

# Connect to ST-LINK Virtual COM Port (/dev/ttyACM0, 115200 8N1)
# Available shell commands: help, version, board, status, led on|off|toggle, aux on|off
```

---

## Contributing & Community

Contributions of all kinds — bug reports, new evaluation board definitions (`boards/*/board.toml`), MCU/peripheral drivers, documentation, and feature proposals — are warmly welcome!

> **Issues, Discussions, and Pull Requests are welcome in both English and Japanese.**

- Contribution Guide & Architecture Rules: [CONTRIBUTING.md](CONTRIBUTING.md)
- Security Policy & Vulnerability Reporting: [SECURITY.md](SECURITY.md)
- Community Code of Conduct: [CODE_OF_CONDUCT.md](CODE_OF_CONDUCT.md)

---

## License

Licensed under either of

- Apache License, Version 2.0 ([LICENSE-APACHE](LICENSE-APACHE) or http://www.apache.org/licenses/LICENSE-2.0)
- MIT license ([LICENSE-MIT](LICENSE-MIT) or http://opensource.org/licenses/MIT)

at your option.

### Contribution

Unless you explicitly state otherwise, any contribution intentionally submitted for inclusion in the work by you, as defined in the Apache-2.0 license, shall be dual licensed as above, without any additional terms or conditions.
