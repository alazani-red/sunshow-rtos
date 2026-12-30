//! `sunshow_subsys::diag`: `core::fmt` およびヒープを一切使わずに、カーネル稼働率・Tickless 省電力統計・
//! 各タスクのスタックハイウォーターマーク（`ps` / `top` 相当）を [`SerialPort`] へ整形出力する軽量診断基盤。

use crate::{write_u32_dec, write_u32_hex};
use sunshow_hal::{HalError, ResetController, ResetReason, SerialPort};
use sunshow_kernel::{
    CrashRecord, FaultKind, KernelDiagSummary, PrivilegeLevel, TaskDiagSnapshot, TaskState,
};

/// 起動時に一度だけ採取したリセット要因および前回クラッシュ記録（`core::fmt`・ヒープ不使用）。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BootDiagnostics {
    pub reset_reason: ResetReason,
    pub prior_crash: Option<CrashRecord>,
}

impl BootDiagnostics {
    /// 空の起動診断情報。
    pub const EMPTY: Self = Self {
        reset_reason: ResetReason::NONE,
        prior_crash: None,
    };

    /// 既存のリセット要因と前回クラッシュ記録から生成する。
    #[inline]
    pub const fn new(reset_reason: ResetReason, prior_crash: Option<CrashRecord>) -> Self {
        Self {
            reset_reason,
            prior_crash,
        }
    }

    /// [`ResetController`] からリセット要因を読み取り、フラグをクリアした上で起動診断を生成する。
    pub fn capture<R: ResetController>(reset: &mut R, prior_crash: Option<CrashRecord>) -> Self {
        let reset_reason = reset.reset_reason();
        reset.clear_reset_reason();
        Self {
            reset_reason,
            prior_crash,
        }
    }

    /// 異常リセット（クラッシュ記録あり・ウォッチドッグ・電圧低下・低消費電力違反）かを返す。
    #[inline]
    pub const fn is_abnormal_boot(&self) -> bool {
        self.prior_crash.is_some()
            || self.reset_reason.contains(ResetReason::WATCHDOG)
            || self.reset_reason.contains(ResetReason::BROWN_OUT)
            || self.reset_reason.contains(ResetReason::LOW_POWER)
    }
}

/// [`ResetReason`] を `|` 区切りの短縮名（`POR|PIN` 等、空なら `NONE`）でシリアルへ出力する。
pub fn write_reset_reason(io: &mut dyn SerialPort, reason: ResetReason) -> Result<(), HalError> {
    if reason.is_empty() {
        return io.write_bytes(b"NONE");
    }
    const FLAGS: &[(ResetReason, &[u8])] = &[
        (ResetReason::POWER_ON, b"POR"),
        (ResetReason::BROWN_OUT, b"BOR"),
        (ResetReason::EXTERNAL_PIN, b"PIN"),
        (ResetReason::WATCHDOG, b"WDT"),
        (ResetReason::SOFTWARE, b"SW"),
        (ResetReason::DEBUG_PROBE, b"DBG"),
        (ResetReason::LOW_POWER, b"LPWR"),
        (ResetReason::OPTION_BYTE, b"OBL"),
    ];
    let mut first = true;
    for &(flag, label) in FLAGS {
        if reason.contains(flag) {
            if !first {
                io.write_bytes(b"|")?;
            }
            io.write_bytes(label)?;
            first = false;
        }
    }
    Ok(())
}

/// 起動診断（リセット要因＋前回クラッシュ記録）を `core::fmt` 不使用でシリアルへ整形出力する。
pub fn write_boot_diagnostics(
    io: &mut dyn SerialPort,
    boot: &BootDiagnostics,
) -> Result<(), HalError> {
    io.write_bytes(b"[BOOT] reset=")?;
    write_reset_reason(io, boot.reset_reason)?;
    match boot.prior_crash {
        None => io.write_bytes(b" crash=none\r\n"),
        Some(rec) => {
            io.write_bytes(b" crash=Task#")?;
            write_u32_dec(io, rec.task_id as u32)?;
            io.write_bytes(b"(")?;
            io.write_bytes(FaultKind::from_code(rec.fault_kind).as_str().as_bytes())?;
            io.write_bytes(b") pc=")?;
            write_u32_hex(io, rec.program_counter)?;
            io.write_bytes(b" lr=")?;
            write_u32_hex(io, rec.link_register)?;
            io.write_bytes(b" addr=")?;
            write_u32_hex(io, rec.fault_addr)?;
            io.write_bytes(b" cfsr=")?;
            write_u32_hex(io, rec.cfsr)?;
            io.write_bytes(b"\r\n")
        }
    }
}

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

#[cfg(test)]
mod tests {
    use super::*;
    use std::vec::Vec;
    use sunshow_kernel::TaskId;

    struct CaptureSerial(Vec<u8>);
    impl SerialPort for CaptureSerial {
        fn write_bytes(&mut self, bytes: &[u8]) -> Result<(), HalError> {
            self.0.extend_from_slice(bytes);
            Ok(())
        }
        fn read_byte(&mut self) -> Result<Option<u8>, HalError> {
            Ok(None)
        }
    }

    struct MockReset {
        reason: ResetReason,
        cleared: bool,
    }
    impl ResetController for MockReset {
        fn reset_reason(&self) -> ResetReason {
            self.reason
        }
        fn clear_reset_reason(&mut self) {
            self.cleared = true;
            self.reason = ResetReason::NONE;
        }
        fn request_software_reset(&mut self) {}
    }

    #[test]
    fn boot_diagnostics_capture_clears_and_formats_without_crash() {
        let mut reset = MockReset {
            reason: ResetReason::POWER_ON | ResetReason::EXTERNAL_PIN,
            cleared: false,
        };
        let boot = BootDiagnostics::capture(&mut reset, None);
        assert!(reset.cleared);
        assert_eq!(
            boot.reset_reason,
            ResetReason::POWER_ON | ResetReason::EXTERNAL_PIN
        );
        assert!(!boot.is_abnormal_boot());

        let mut io = CaptureSerial(Vec::new());
        write_boot_diagnostics(&mut io, &boot).unwrap();
        assert_eq!(
            core::str::from_utf8(&io.0).unwrap(),
            "[BOOT] reset=POR|PIN crash=none\r\n"
        );

        io.0.clear();
        write_reset_reason(&mut io, ResetReason::NONE).unwrap();
        assert_eq!(&io.0, b"NONE");
    }

    #[test]
    fn boot_diagnostics_formats_prior_crash_and_flags_abnormal_reset() {
        let crash = CrashRecord::with_details(
            TaskId(3),
            FaultKind::WatchdogTimeout,
            0x0800_1234,
            0x0800_5678,
            0x2000_0040,
            0x0000_8200,
        );
        let boot = BootDiagnostics::new(ResetReason::WATCHDOG, Some(crash));
        assert!(boot.is_abnormal_boot());
        assert!(BootDiagnostics::new(ResetReason::BROWN_OUT, None).is_abnormal_boot());
        assert!(BootDiagnostics::new(ResetReason::LOW_POWER, None).is_abnormal_boot());
        assert!(!BootDiagnostics::new(ResetReason::SOFTWARE, None).is_abnormal_boot());

        let mut io = CaptureSerial(Vec::new());
        write_boot_diagnostics(&mut io, &boot).unwrap();
        assert_eq!(
            core::str::from_utf8(&io.0).unwrap(),
            "[BOOT] reset=WDT crash=Task#3(WatchdogTimeout) pc=0x08001234 lr=0x08005678 addr=0x20000040 cfsr=0x00008200\r\n"
        );
    }
}
