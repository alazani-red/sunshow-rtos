//! `sunshow_subsys::diag`: `core::fmt` およびヒープを一切使わずに、カーネル稼働率・Tickless 省電力統計・
//! 各タスクのスタックハイウォーターマーク（`ps` / `top` 相当）を [`SerialPort`] へ整形出力する軽量診断基盤。

use crate::write_u32_dec;
use sunshow_hal::{HalError, SerialPort};
use sunshow_kernel::{KernelDiagSummary, PrivilegeLevel, TaskDiagSnapshot, TaskState};

/// `core::fmt` を一切使わずに 10 進 `u64` をシリアルへ出力する。
pub fn write_u64_dec(io: &mut dyn SerialPort, mut value: u64) -> Result<(), HalError> {
    if value <= (u32::MAX as u64) {
        return write_u32_dec(io, value as u32);
    }
    let mut buf = [0u8; 20];
    let mut pos = buf.len();
    while value > 0 {
        pos -= 1;
        buf[pos] = b'0' + (value % 10) as u8;
        value /= 10;
    }
    io.write_bytes(buf.get(pos..).unwrap_or(&[]))
}

/// [`KernelDiagSummary`] およびタスク別 [`TaskDiagSnapshot`] 配列を人間・機械双方に読みやすい
/// 軽量テキスト診断レポート（`ps` コマンド出力）として書き出す。
pub fn write_kernel_diagnostics(
    io: &mut dyn SerialPort,
    summary: &KernelDiagSummary,
    tasks: &[Option<TaskDiagSnapshot>],
) -> Result<(), HalError> {
    io.write_bytes(b"[DIAG] uptime=")?;
    write_u64_dec(io, summary.uptime_ticks)?;
    io.write_bytes(b"t cpu_busy=")?;
    write_u32_dec(io, (summary.cpu_busy_permille / 10) as u32)?;
    io.write_bytes(b".")?;
    write_u32_dec(io, (summary.cpu_busy_permille % 10) as u32)?;
    io.write_bytes(b"% (busy=")?;
    write_u64_dec(io, summary.busy_ticks)?;
    io.write_bytes(b"t idle=")?;
    write_u64_dec(io, summary.idle_ticks)?;
    io.write_bytes(b"t) tickless_saved=")?;
    write_u64_dec(io, summary.tickless_suppressed_ticks)?;
    io.write_bytes(b"t/")?;
    write_u32_dec(io, summary.tickless_sleep_entries)?;
    io.write_bytes(b"x timers=")?;
    write_u32_dec(io, summary.active_timers as u32)?;
    io.write_bytes(b" faults=")?;
    write_u32_dec(io, summary.contained_fault_total)?;
    io.write_bytes(b"\r\n")?;

    for t in tasks.iter().flatten() {
        io.write_bytes(b"  #")?;
        write_u32_dec(io, t.id.0 as u32)?;
        io.write_bytes(b" prio=")?;
        write_u32_dec(io, t.effective_priority.0 as u32)?;
        if t.effective_priority != t.base_priority {
            io.write_bytes(b"(boost<-")?;
            write_u32_dec(io, t.base_priority.0 as u32)?;
            io.write_bytes(b")")?;
        }
        io.write_bytes(b" mode=")?;
        let mode_str: &[u8] = match (t.privilege, t.has_mpu_isolation, t.is_idle) {
            (PrivilegeLevel::Privileged, _, true) => b"Priv(Idle)",
            (PrivilegeLevel::Privileged, _, false) => b"Priv",
            (PrivilegeLevel::Unprivileged, true, _) => b"Unpriv+MPU",
            (PrivilegeLevel::Unprivileged, false, _) => b"Unpriv",
        };
        io.write_bytes(mode_str)?;

        io.write_bytes(b" state=")?;
        match t.state {
            TaskState::Running => io.write_bytes(b"Running")?,
            TaskState::Ready => io.write_bytes(b"Ready")?,
            TaskState::Blocked => io.write_bytes(b"Blocked")?,
            TaskState::Sleeping { .. } => io.write_bytes(b"Sleeping")?,
            TaskState::Faulted(kind) => {
                io.write_bytes(b"Faulted(")?;
                io.write_bytes(kind.as_str().as_bytes())?;
                io.write_bytes(b")")?;
            }
        }

        io.write_bytes(b" sw=")?;
        write_u32_dec(io, t.dispatch_count)?;
        io.write_bytes(b" ticks=")?;
        write_u32_dec(io, t.run_ticks)?;
        io.write_bytes(b" stack=")?;
        write_u32_dec(io, t.stack_current_bytes)?;
        io.write_bytes(b"/")?;
        write_u32_dec(io, t.stack_peak_bytes)?;
        io.write_bytes(b"/")?;
        write_u32_dec(io, t.stack_capacity_bytes)?;
        io.write_bytes(b"B(")?;
        write_u32_dec(io, t.stack_peak_percent() as u32)?;
        io.write_bytes(b"%)\r\n")?;
    }

    Ok(())
}
