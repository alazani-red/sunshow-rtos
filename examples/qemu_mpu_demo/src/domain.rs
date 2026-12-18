//! 【第1層: Enterprise Business Rules (Domain)】
//! MCU レジスタや QEMU・OS API に一切依存しない、隔離検証・リアルタイム制御監視・自動セルフテストの純粋ドメインモデル。

use sunshow_kernel::FaultKind;

/// 特権カーネル空間に保持される機密カナリア値（非特権タスクからの読み書きは MPU でハードウェア遮断される）。
pub const KERNEL_VAULT_CANARY: u32 = 0x5AFE_C0DE;

/// 非特権サンドボックスタスクへ注入する異常（フォルト）種別。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum FaultTrigger {
    None = 0,
    /// 特権カーネルメモリ（`KERNEL_SECRET_VAULT`）への不正書き込み（PMSAv8 MPU `MemManage` 発火）。
    MpuWildWrite = 1,
    /// タスクスタック下限突破（ARMv8-M `PSPLIM` `UsageFault STKOF` 発火）。
    StackOverflow = 2,
    /// 非協調的な無限ループによる CPU 占有（プリエンプション継続＋論理 `TaskWatchdog` 検知）。
    CpuHang = 3,
}

impl FaultTrigger {
    pub const fn from_code(code: u8) -> Self {
        match code {
            1 => Self::MpuWildWrite,
            2 => Self::StackOverflow,
            3 => Self::CpuHang,
            _ => Self::None,
        }
    }

    pub const fn label(self) -> &'static str {
        match self {
            Self::None => "none",
            Self::MpuWildWrite => "mpu-wild-write",
            Self::StackOverflow => "psplim-stack-overflow",
            Self::CpuHang => "infinite-loop-hang",
        }
    }
}

/// カーネルによって封じ込め・自動復旧された直近のフォルト記録。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ContainedFaultEvent {
    pub kind: FaultKind,
    pub fault_addr: u32,
    pub fault_pc: u32,
    pub ctrl_cycles_at_fault: u32,
}

impl ContainedFaultEvent {
    pub const fn kind_str(&self) -> &'static str {
        match self.kind {
            FaultKind::MpuAccessViolation => "MpuAccessViolation(MemManage)",
            FaultKind::StackOverflow => "StackOverflow(PSPLIM/UsageFault)",
            FaultKind::WatchdogTimeout => "WatchdogTimeout(TaskWatchdog)",
            FaultKind::TaskPanic => "TaskPanic",
            FaultKind::HardFault => "HardFault",
            FaultKind::BusFault => "BusFault",
            FaultKind::UsageFault => "UsageFault",
        }
    }
}

/// 高優先度リアルタイム制御タスクの周期実行・デッドライン遵守トラッカ。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ControlLoopTracker {
    period_ticks: u64,
    slack_ticks: u64,
    next_deadline_tick: Option<u64>,
    cycles: u32,
    missed_deadlines: u32,
}

impl ControlLoopTracker {
    pub const fn new(period_ticks: u64, slack_ticks: u64) -> Self {
        Self {
            period_ticks,
            slack_ticks,
            next_deadline_tick: None,
            cycles: 0,
            missed_deadlines: 0,
        }
    }

    /// 制御タスクが 1 周期実行されるたびに呼び出し、ジッター上限（デッドライン超過）を監視する。
    pub fn record_cycle(&mut self, now_tick: u64) {
        if let Some(deadline) = self.next_deadline_tick
            && now_tick > deadline.saturating_add(self.slack_ticks)
        {
            self.missed_deadlines = self.missed_deadlines.saturating_add(1);
        }
        self.cycles = self.cycles.saturating_add(1);
        self.next_deadline_tick = Some(now_tick.saturating_add(self.period_ticks));
    }

    #[inline]
    pub const fn cycles(&self) -> u32 {
        self.cycles
    }

    #[inline]
    pub const fn missed_deadlines(&self) -> u32 {
        self.missed_deadlines
    }
}

/// システム健全性と隔離状態の観測スナップショット。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IsolationHealthSnapshot {
    pub uptime_ticks: u32,
    pub ctrl_cycles: u32,
    pub ctrl_missed_deadlines: u32,
    pub vault_value: u32,
    pub vault_intact: bool,
    pub sandbox_async_packets: u32,
    pub sandbox_restarts: u32,
    pub last_fault: Option<ContainedFaultEvent>,
}

/// 3 種類のハードウェア異常（MPU / PSPLIM / Watchdog）を順番に注入・検証する自動セルフテスト状態機械。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SelfTestStage {
    Inactive,
    StartMpuTest,
    WaitMpuRecovery {
        target_restarts: u32,
        start_tick: u64,
    },
    StartStackTest {
        ready_at_tick: u64,
    },
    WaitStackRecovery {
        target_restarts: u32,
        start_tick: u64,
    },
    StartHangTest {
        ready_at_tick: u64,
    },
    WaitHangRecovery {
        target_restarts: u32,
        start_tick: u64,
    },
    VerifyPostRecovery {
        target_packets: u32,
        start_tick: u64,
    },
    Passed,
    Failed(&'static str),
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn control_loop_tracker_detects_missed_deadlines_accurately() {
        let mut tracker = ControlLoopTracker::new(10, 2);
        tracker.record_cycle(0);
        tracker.record_cycle(10);
        tracker.record_cycle(22); // slack 2 以内なのでセーフ
        assert_eq!(tracker.cycles(), 3);
        assert_eq!(tracker.missed_deadlines(), 0);

        tracker.record_cycle(36); // 期待 32 + slack 2 = 34 を超過
        assert_eq!(tracker.cycles(), 4);
        assert_eq!(tracker.missed_deadlines(), 1);
    }
}
