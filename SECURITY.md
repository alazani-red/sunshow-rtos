# Security Policy

`sunshow-rtos` is an embedded RTOS built around Rust's type safety, selective hardware MPU task isolation (`PMSAv8`), stack limit protection (`PSPLIM`), and graduated fault containment. We treat security and memory-safety soundness bugs with top priority.

*(日本語でのご報告も受け付けています。公開 Issue ではなく、下記の非公開レポート機能をご利用ください。)*

## Supported Versions

Because `sunshow-rtos` is currently in active `0.1.x` initial development, security fixes target the latest `main` branch.

| Version | Supported |
| :--- | :--- |
| `0.1.x` (`main`) | Yes |

## In-Scope Security & Soundness Issues

- Bypassing per-task MPU memory isolation (`PMSAv8`) or `SVCall` pointer/bounds validation (Confused Deputy defense) to escalate privilege from `PrivilegeLevel::Unprivileged` to `Privileged`
- Undefined Behavior (UB) or soundness bugs inside `unsafe` blocks
- Bugs allowing a fault or stack overflow in an isolated task to corrupt or halt the kernel or privileged real-time tasks
- Failures in Logical Task Watchdog / Hardware Watchdog (`IWDG`) supervision, emergency fail-safe hook execution, `FlashPartition` bounds enforcement, or `OtaSlotManager` anti-downgrade / rollback logic

## Reporting a Vulnerability

**Please do NOT report security vulnerabilities through public GitHub Issues.**

Instead, please report them privately using **GitHub Private Vulnerability Reporting**:

1. Navigate to the repository's **Security** tab → **Advisories** → **Report a vulnerability**.
2. Include (in English or Japanese):
   - Affected crate/module and target architecture (e.g., `sunshow-arch` on ARMv8-M Cortex-M33)
   - Reproduction steps or minimal proof-of-concept code / TOML configuration
   - Potential impact (privilege escalation, isolation bypass, denial of service, etc.)

We aim to acknowledge reports within **7 days**, coordinate verification of the fix, and credit the reporter (if desired) in the published security advisory.
