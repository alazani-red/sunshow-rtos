//! 【第2層: Application Business Rules (Use Cases & Ports)】
//! 抽象ポートを介してリアルタイム制御監視・隔離タスク復旧・自動 3 段階セルフテストを進行させるユースケース層。

use crate::board;
use crate::domain::{
    ContainedFaultEvent, ControlLoopTracker, FaultTrigger, IsolationHealthSnapshot,
    KERNEL_VAULT_CANARY, SelfTestStage,
};
use core::future::Future;
use core::pin::Pin;
use core::task::{Context, Poll};
use sunshow_kernel::{KernelDiagSummary, TaskDiagSnapshot};

/// 非特権サンドボックスタスク内の `async/await` コルーチンが利用する抽象テレメトリポート。
pub trait SandboxWorkloadPort {
    fn on_packet_processed(&self);
}

/// 1 ステップで非同期フレーム処理を完了する軽量コルーチン（隔離タスク内の `async` Executor 実証用）。
pub async fn process_sandbox_frame_async<P: SandboxWorkloadPort>(port: &P) {
    YieldOnceFuture { yielded: false }.await;
    port.on_packet_processed();
}

struct YieldOnceFuture {
    yielded: bool,
}

impl Future for YieldOnceFuture {
    type Output = ();

    fn poll(mut self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<Self::Output> {
        if self.yielded {
            Poll::Ready(())
        } else {
            self.yielded = true;
            cx.waker().wake_by_ref();
            Poll::Pending
        }
    }
}

/// Shell アダプタからシステムユースケースを操作するための Input Port。
pub trait IsolationDemoPort {
    fn health_snapshot(&self) -> IsolationHealthSnapshot;
    fn kernel_diagnostics(
        &self,
    ) -> (
        KernelDiagSummary,
        [Option<TaskDiagSnapshot>; board::kernel_config::MAX_TASKS],
        usize,
    );
    fn trigger_fault(&mut self, trigger: FaultTrigger);
    fn start_selftest(&mut self);
    fn request_emulator_quit(&mut self);
}

/// セルフテスト進行ステップのアクション通知。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SelfTestAction {
    None,
    Inject(FaultTrigger, &'static str),
    Passed,
    Failed(&'static str),
}

/// リアルタイム制御監視・フォルト復旧集計・自動セルフテストを統括するユースケース。
pub struct IsolationSupervisorUseCase {
    ctrl_tracker: ControlLoopTracker,
    sandbox_restarts: u32,
    last_fault: Option<ContainedFaultEvent>,
    selftest: SelfTestStage,
    pending_manual_trigger: Option<FaultTrigger>,
    quit_requested: bool,
}

impl IsolationSupervisorUseCase {
    pub const fn new(ctrl_period_ticks: u64, ctrl_slack_ticks: u64) -> Self {
        Self {
            ctrl_tracker: ControlLoopTracker::new(ctrl_period_ticks, ctrl_slack_ticks),
            sandbox_restarts: 0,
            last_fault: None,
            selftest: SelfTestStage::Inactive,
            pending_manual_trigger: None,
            quit_requested: false,
        }
    }

    #[inline]
    pub fn record_control_cycle(&mut self, now_tick: u64) {
        self.ctrl_tracker.record_cycle(now_tick);
    }

    #[inline]
    pub const fn ctrl_cycles(&self) -> u32 {
        self.ctrl_tracker.cycles()
    }

    #[inline]
    pub const fn ctrl_missed_deadlines(&self) -> u32 {
        self.ctrl_tracker.missed_deadlines()
    }

    #[inline]
    pub const fn sandbox_restarts(&self) -> u32 {
        self.sandbox_restarts
    }

    #[inline]
    pub const fn last_fault(&self) -> Option<ContainedFaultEvent> {
        self.last_fault
    }

    #[inline]
    pub const fn is_quit_requested(&self) -> bool {
        self.quit_requested
    }

    pub fn request_quit(&mut self) {
        self.quit_requested = true;
    }

    pub fn queue_manual_fault(&mut self, trigger: FaultTrigger) {
        self.pending_manual_trigger = Some(trigger);
    }

    pub fn take_manual_fault(&mut self) -> Option<FaultTrigger> {
        self.pending_manual_trigger.take()
    }

    /// 隔離タスクのフォルト封じ込めと再起動完了を記録する。
    pub fn record_fault_recovery(&mut self, event: ContainedFaultEvent) {
        self.sandbox_restarts = self.sandbox_restarts.saturating_add(1);
        self.last_fault = Some(event);
    }

    /// 3 段階ハードウェアフォルト自動検証シーケンスを開始する。
    pub fn begin_selftest(&mut self) {
        self.selftest = SelfTestStage::StartMpuTest;
    }

    #[inline]
    pub const fn selftest_stage(&self) -> SelfTestStage {
        self.selftest
    }

    pub fn build_snapshot(
        &self,
        now_tick: u64,
        vault_value: u32,
        sandbox_async_packets: u32,
    ) -> IsolationHealthSnapshot {
        IsolationHealthSnapshot {
            uptime_ticks: now_tick as u32,
            ctrl_cycles: self.ctrl_tracker.cycles(),
            ctrl_missed_deadlines: self.ctrl_tracker.missed_deadlines(),
            vault_value,
            vault_intact: vault_value == KERNEL_VAULT_CANARY,
            sandbox_async_packets,
            sandbox_restarts: self.sandbox_restarts,
            last_fault: self.last_fault,
        }
    }

    /// セルフテスト状態機械を 1 ステップ進行させる（ハードウェア非依存の純粋判定）。
    pub fn step_selftest(
        &mut self,
        now_tick: u64,
        vault_value: u32,
        sandbox_async_packets: u32,
    ) -> SelfTestAction {
        if matches!(
            self.selftest,
            SelfTestStage::Inactive | SelfTestStage::Passed | SelfTestStage::Failed(_)
        ) {
            return SelfTestAction::None;
        }

        // 不変条件：テスト中いかなる瞬間もカーネル機密カナリアが破壊されてはならず、制御タスクのデッドライン超過も許されない
        if vault_value != KERNEL_VAULT_CANARY {
            self.selftest = SelfTestStage::Failed("kernel secret vault was corrupted!");
            return SelfTestAction::Failed("kernel secret vault was corrupted!");
        }
        if self.ctrl_tracker.missed_deadlines() > 0 {
            self.selftest = SelfTestStage::Failed("high-priority control task missed deadline!");
            return SelfTestAction::Failed("high-priority control task missed deadline!");
        }

        const STEP_TIMEOUT_TICKS: u64 = 1500;

        match self.selftest {
            SelfTestStage::StartMpuTest => {
                // 起動直後に最低 2 周期の制御ループと 1 パケットの非同期動作を確認してから注入開始
                if self.ctrl_tracker.cycles() >= 2 && sandbox_async_packets >= 1 {
                    self.selftest = SelfTestStage::WaitMpuRecovery {
                        target_restarts: self.sandbox_restarts + 1,
                        start_tick: now_tick,
                    };
                    return SelfTestAction::Inject(
                        FaultTrigger::MpuWildWrite,
                        "[TEST 1/3] Injecting illegal write to privileged KERNEL_SECRET_VAULT...",
                    );
                }
            }
            SelfTestStage::WaitMpuRecovery {
                target_restarts,
                start_tick,
            } => {
                if self.sandbox_restarts >= target_restarts {
                    self.selftest = SelfTestStage::StartStackTest {
                        ready_at_tick: now_tick + 40,
                    };
                } else if now_tick.saturating_sub(start_tick) > STEP_TIMEOUT_TICKS {
                    self.selftest = SelfTestStage::Failed("timeout waiting for MPU fault recovery");
                    return SelfTestAction::Failed("timeout waiting for MPU fault recovery");
                }
            }
            SelfTestStage::StartStackTest { ready_at_tick } => {
                if now_tick >= ready_at_tick {
                    self.selftest = SelfTestStage::WaitStackRecovery {
                        target_restarts: self.sandbox_restarts + 1,
                        start_tick: now_tick,
                    };
                    return SelfTestAction::Inject(
                        FaultTrigger::StackOverflow,
                        "[TEST 2/3] Injecting stack overflow past ARMv8-M PSPLIM hardware guard...",
                    );
                }
            }
            SelfTestStage::WaitStackRecovery {
                target_restarts,
                start_tick,
            } => {
                if self.sandbox_restarts >= target_restarts {
                    self.selftest = SelfTestStage::StartHangTest {
                        ready_at_tick: now_tick + 40,
                    };
                } else if now_tick.saturating_sub(start_tick) > STEP_TIMEOUT_TICKS {
                    self.selftest =
                        SelfTestStage::Failed("timeout waiting for PSPLIM stack fault recovery");
                    return SelfTestAction::Failed(
                        "timeout waiting for PSPLIM stack fault recovery",
                    );
                }
            }
            SelfTestStage::StartHangTest { ready_at_tick } => {
                if now_tick >= ready_at_tick {
                    self.selftest = SelfTestStage::WaitHangRecovery {
                        target_restarts: self.sandbox_restarts + 1,
                        start_tick: now_tick,
                    };
                    return SelfTestAction::Inject(
                        FaultTrigger::CpuHang,
                        "[TEST 3/3] Injecting uncooperative infinite CPU loop (preemption & TaskWatchdog)...",
                    );
                }
            }
            SelfTestStage::WaitHangRecovery {
                target_restarts,
                start_tick,
            } => {
                if self.sandbox_restarts >= target_restarts {
                    self.selftest = SelfTestStage::VerifyPostRecovery {
                        target_packets: sandbox_async_packets + 2,
                        start_tick: now_tick,
                    };
                } else if now_tick.saturating_sub(start_tick) > STEP_TIMEOUT_TICKS {
                    self.selftest =
                        SelfTestStage::Failed("timeout waiting for TaskWatchdog hang recovery");
                    return SelfTestAction::Failed(
                        "timeout waiting for TaskWatchdog hang recovery",
                    );
                }
            }
            SelfTestStage::VerifyPostRecovery {
                target_packets,
                start_tick,
            } => {
                if sandbox_async_packets >= target_packets {
                    self.selftest = SelfTestStage::Passed;
                    return SelfTestAction::Passed;
                } else if now_tick.saturating_sub(start_tick) > STEP_TIMEOUT_TICKS {
                    self.selftest = SelfTestStage::Failed(
                        "sandbox async executor did not resume packets after 3rd recovery",
                    );
                    return SelfTestAction::Failed(
                        "sandbox async executor did not resume packets after 3rd recovery",
                    );
                }
            }
            SelfTestStage::Inactive | SelfTestStage::Passed | SelfTestStage::Failed(_) => {}
        }

        SelfTestAction::None
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::pin::pin;
    use core::sync::atomic::{AtomicU32, Ordering};
    use sunshow_kernel::{AtomicWakeFlag, FaultKind};

    struct MockTelemetry(AtomicU32);
    impl SandboxWorkloadPort for MockTelemetry {
        fn on_packet_processed(&self) {
            self.0.fetch_add(1, Ordering::Relaxed);
        }
    }

    #[test]
    fn selftest_state_machine_verifies_all_three_fault_recoveries() {
        let port = MockTelemetry(AtomicU32::new(0));
        let wake = AtomicWakeFlag::new();
        {
            let mut fut = pin!(process_sandbox_frame_async(&port));
            assert_eq!(wake.poll_if_woken(fut.as_mut()), Some(Poll::Pending));
            assert_eq!(wake.poll_if_woken(fut.as_mut()), Some(Poll::Ready(())));
        }
        assert_eq!(port.0.load(Ordering::Relaxed), 1);

        let mut uc = IsolationSupervisorUseCase::new(10, 5);
        uc.record_control_cycle(0);
        uc.record_control_cycle(10);
        uc.begin_selftest();

        // 1. MPU Test
        assert!(matches!(
            uc.step_selftest(10, KERNEL_VAULT_CANARY, 1),
            SelfTestAction::Inject(FaultTrigger::MpuWildWrite, _)
        ));
        uc.record_fault_recovery(ContainedFaultEvent {
            kind: FaultKind::MpuAccessViolation,
            fault_addr: 0x3800_0100,
            fault_pc: 0x1000_0400,
            ctrl_cycles_at_fault: 2,
        });
        assert_eq!(uc.step_selftest(20, KERNEL_VAULT_CANARY, 2), SelfTestAction::None);

        // 2. Stack Overflow Test
        assert!(matches!(
            uc.step_selftest(65, KERNEL_VAULT_CANARY, 3),
            SelfTestAction::Inject(FaultTrigger::StackOverflow, _)
        ));
        uc.record_fault_recovery(ContainedFaultEvent {
            kind: FaultKind::StackOverflow,
            fault_addr: 0,
            fault_pc: 0x1000_0500,
            ctrl_cycles_at_fault: 7,
        });
        assert_eq!(uc.step_selftest(70, KERNEL_VAULT_CANARY, 3), SelfTestAction::None);

        // 3. Watchdog Hang Test
        assert!(matches!(
            uc.step_selftest(115, KERNEL_VAULT_CANARY, 4),
            SelfTestAction::Inject(FaultTrigger::CpuHang, _)
        ));
        uc.record_fault_recovery(ContainedFaultEvent {
            kind: FaultKind::WatchdogTimeout,
            fault_addr: 0,
            fault_pc: 0x1000_0600,
            ctrl_cycles_at_fault: 35,
        });
        assert_eq!(uc.step_selftest(350, KERNEL_VAULT_CANARY, 4), SelfTestAction::None);

        // 4. Post-recovery async packet resumption -> Passed!
        assert_eq!(
            uc.step_selftest(400, KERNEL_VAULT_CANARY, 6),
            SelfTestAction::Passed
        );
        assert_eq!(uc.sandbox_restarts(), 3);
    }
}
