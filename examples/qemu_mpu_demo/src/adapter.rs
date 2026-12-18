//! 【第3層: Interface Adapters】
//! グローバル状態および `core::fmt` を一切使わず、依存注入（DI）された `IsolationDemoPort` を駆動する
//! Interactive Shell コマンドアダプタ群。

use crate::domain::FaultTrigger;
use crate::usecase::IsolationDemoPort;
use sunshow_hal::{HalError, SerialPort};
use sunshow_subsys::{
    ShellCommand, str_eq, write_kernel_diagnostics, write_u32_dec, write_u32_hex,
};

/// Shell ハンドラへ明示注入されるコンテキスト。
pub struct QemuShellContext<'a, P: IsolationDemoPort> {
    pub port: &'a mut P,
    pub os_version: &'static str,
    pub board_name: &'static str,
    pub mcu_name: &'static str,
    pub flash_kb: u32,
    pub ram_kb: u32,
}

fn cmd_version<P: IsolationDemoPort>(
    ctx: &mut QemuShellContext<'_, P>,
    _args: &[&str],
    io: &mut dyn SerialPort,
) -> Result<(), HalError> {
    io.write_bytes(b"sunshow-rtos v")?;
    io.write_bytes(ctx.os_version.as_bytes())?;
    io.write_bytes(b" (ARMv8-M Hybrid Preemptive + Async + PMSAv8 MPU)\r\n")
}

fn cmd_board<P: IsolationDemoPort>(
    ctx: &mut QemuShellContext<'_, P>,
    _args: &[&str],
    io: &mut dyn SerialPort,
) -> Result<(), HalError> {
    io.write_bytes(b"board=")?;
    io.write_bytes(ctx.board_name.as_bytes())?;
    io.write_bytes(b" mcu=")?;
    io.write_bytes(ctx.mcu_name.as_bytes())?;
    io.write_bytes(b" flash_kb=")?;
    write_u32_dec(io, ctx.flash_kb)?;
    io.write_bytes(b" ram_kb=")?;
    write_u32_dec(io, ctx.ram_kb)?;
    io.write_bytes(b" mpu=PMSAv8+PSPLIM heap=0B\r\n")
}

fn cmd_status<P: IsolationDemoPort>(
    ctx: &mut QemuShellContext<'_, P>,
    _args: &[&str],
    io: &mut dyn SerialPort,
) -> Result<(), HalError> {
    let snap = ctx.port.health_snapshot();
    io.write_bytes(b"uptime_ms=")?;
    write_u32_dec(io, snap.uptime_ticks)?;
    io.write_bytes(b" | ctrl_task(Prio1,Priv): cycles=")?;
    write_u32_dec(io, snap.ctrl_cycles)?;
    io.write_bytes(b" missed=")?;
    write_u32_dec(io, snap.ctrl_missed_deadlines)?;
    io.write_bytes(b"\r\n")?;

    io.write_bytes(b"vault=")?;
    write_u32_hex(io, snap.vault_value)?;
    if snap.vault_intact {
        io.write_bytes(b" [INTACT]")?;
    } else {
        io.write_bytes(b" [CORRUPTED!]")?;
    }
    io.write_bytes(b" | net_sandbox(Prio2,Unpriv+MPU): async_pkts=")?;
    write_u32_dec(io, snap.sandbox_async_packets)?;
    io.write_bytes(b" restarts=")?;
    write_u32_dec(io, snap.sandbox_restarts)?;
    io.write_bytes(b"\r\n")?;

    if let Some(ev) = snap.last_fault {
        io.write_bytes(b"last_contained_fault=")?;
        io.write_bytes(ev.kind_str().as_bytes())?;
        io.write_bytes(b" addr=")?;
        write_u32_hex(io, ev.fault_addr)?;
        io.write_bytes(b" pc=")?;
        write_u32_hex(io, ev.fault_pc)?;
        io.write_bytes(b"\r\n")?;
    }
    Ok(())
}

fn cmd_fault<P: IsolationDemoPort>(
    ctx: &mut QemuShellContext<'_, P>,
    args: &[&str],
    io: &mut dyn SerialPort,
) -> Result<(), HalError> {
    let Some(&kind) = args.first() else {
        return io.write_bytes(b"Usage: fault <mpu|stack|hang>\r\n");
    };
    if str_eq(kind, "mpu") {
        io.write_bytes(b"[CMD] Arming unprivileged wild-write to KERNEL_SECRET_VAULT...\r\n")?;
        ctx.port.trigger_fault(FaultTrigger::MpuWildWrite);
    } else if str_eq(kind, "stack") {
        io.write_bytes(b"[CMD] Arming unprivileged stack overflow past PSPLIM...\r\n")?;
        ctx.port.trigger_fault(FaultTrigger::StackOverflow);
    } else if str_eq(kind, "hang") {
        io.write_bytes(b"[CMD] Arming uncooperative infinite CPU loop in net_sandbox...\r\n")?;
        ctx.port.trigger_fault(FaultTrigger::CpuHang);
    } else {
        io.write_bytes(b"Usage: fault <mpu|stack|hang>\r\n")?;
    }
    Ok(())
}

fn cmd_selftest<P: IsolationDemoPort>(
    ctx: &mut QemuShellContext<'_, P>,
    _args: &[&str],
    io: &mut dyn SerialPort,
) -> Result<(), HalError> {
    io.write_bytes(b"[CMD] Starting automated 3-fault hardware isolation self-test...\r\n")?;
    ctx.port.start_selftest();
    Ok(())
}

fn cmd_ps<P: IsolationDemoPort>(
    ctx: &mut QemuShellContext<'_, P>,
    _args: &[&str],
    io: &mut dyn SerialPort,
) -> Result<(), HalError> {
    let (summary, tasks, count) = ctx.port.kernel_diagnostics();
    write_kernel_diagnostics(io, &summary, tasks.get(..count).unwrap_or(&[]))
}

fn cmd_quit<P: IsolationDemoPort>(
    ctx: &mut QemuShellContext<'_, P>,
    _args: &[&str],
    io: &mut dyn SerialPort,
) -> Result<(), HalError> {
    io.write_bytes(b"Exiting QEMU via ARM Semihosting. Goodbye!\r\n")?;
    ctx.port.request_emulator_quit();
    Ok(())
}

/// Interactive Shell へ登録するコマンドテーブルを返す。
pub const fn build_qemu_demo_commands<'a, P: IsolationDemoPort>()
-> [ShellCommand<QemuShellContext<'a, P>>; 7] {
    [
        ShellCommand {
            name: "status",
            summary: "Show real-time control task, vault canary, and MPU sandbox stats",
            handler: cmd_status,
        },
        ShellCommand {
            name: "ps",
            summary: "Show per-task stack high-water mark, CPU utilization, and Tickless stats",
            handler: cmd_ps,
        },
        ShellCommand {
            name: "fault",
            summary: "Inject hardware fault into isolated task: fault <mpu|stack|hang>",
            handler: cmd_fault,
        },
        ShellCommand {
            name: "selftest",
            summary: "Run all 3 hardware fault containment & auto-recovery tests live",
            handler: cmd_selftest,
        },
        ShellCommand {
            name: "board",
            summary: "Display TOML+Overlay generated board & MPU configuration",
            handler: cmd_board,
        },
        ShellCommand {
            name: "version",
            summary: "Display sunshow-rtos firmware version",
            handler: cmd_version,
        },
        ShellCommand {
            name: "quit",
            summary: "Cleanly exit QEMU emulator via ARM Semihosting",
            handler: cmd_quit,
        },
    ]
}
