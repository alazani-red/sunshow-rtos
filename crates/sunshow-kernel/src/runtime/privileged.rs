//! 特権タスクだけで動作し、スタック下限違反時にシステム全体を停止する構成。

use super::{Arch, CriticalCell, DEFAULT_MAX_TIMERS, DispatchedTask, TaskRuntime};
use crate::{KernelError, PreemptDecision, Priority, PrivilegeLevel, TaskId, TaskStackInit};

/// 特権タスクの登録、周期 tick、休眠、整数レジスタの切り替えに絞ったハンドル。
///
/// `MAX_TIMERS` は [`KernelCell`](super::KernelCell) と同じ型引数で選択するために受け取る。
/// 値によらず非同期タイマー表と隔離通知キューは確保しない。非特権タスク、障害の
/// 隔離・再開、非同期タイマー、システムコールが必要な場合は通常版を使う。
///
/// # 初期スタックを用意した後のタスク登録
///
/// ```
/// use sunshow_arch::Arch;
/// use sunshow_kernel::{KernelError, Priority, PrivilegeLevel, PrivilegedKernelCell, TaskStackInit};
///
/// fn register<A: Arch>(
///     kernel: &PrivilegedKernelCell<A, 2>,
///     control: TaskStackInit,
///     idle: TaskStackInit,
/// ) -> Result<(), KernelError> {
///     kernel.spawn_task(Priority(1), PrivilegeLevel::Privileged, control)?;
///     kernel.spawn_idle_task(idle)?;
///     Ok(())
/// }
/// ```
pub struct PrivilegedKernelCell<
    A: Arch,
    const MAX_TASKS: usize,
    const MAX_TIMERS: usize = DEFAULT_MAX_TIMERS,
> {
    tasks: CriticalCell<A, TaskRuntime<MAX_TASKS>>,
}

impl<A: Arch, const M: usize, const T: usize> Default for PrivilegedKernelCell<A, M, T> {
    fn default() -> Self {
        Self::new()
    }
}

impl<A: Arch, const M: usize, const T: usize> PrivilegedKernelCell<A, M, T> {
    /// タスク未登録、経過 tick 数 0 の状態で静的に初期化する。
    pub const fn new() -> Self {
        Self {
            tasks: CriticalCell::new(TaskRuntime::new()),
        }
    }

    /// 非特権タスクはスロットを確保する前に [`KernelError::MemoryAccessDenied`] で拒否する。
    pub fn spawn_task(
        &self,
        priority: Priority,
        privilege: PrivilegeLevel,
        stack: impl Into<TaskStackInit>,
    ) -> Result<TaskId, KernelError> {
        if privilege != PrivilegeLevel::Privileged {
            return Err(KernelError::MemoryAccessDenied);
        }
        let stack = stack.into();
        self.tasks
            .with(|tasks| tasks.spawn_task(priority, privilege, stack))
    }

    /// 最低優先度の特権 Idle タスクを登録する。
    pub fn spawn_idle_task(&self, stack: impl Into<TaskStackInit>) -> Result<TaskId, KernelError> {
        let stack = stack.into();
        self.tasks.with(|tasks| tasks.spawn_idle_task(stack))
    }

    /// 現在のシステム tick 数を返す。
    pub fn now_ticks(&self) -> u64 {
        self.tasks.with(|tasks| tasks.scheduler.now_ticks())
    }

    /// 周期割り込みで時刻を 1 tick 進め、休眠タスクの起床と切替要否を判定する。
    /// 非同期タイマーは登録できないため、タイマー走査や Waker の回収は不要。
    pub fn on_tick(&self) {
        let decision = self.tasks.with(|tasks| tasks.scheduler.on_tick());
        if decision == PreemptDecision::ContextSwitchNeeded {
            A::pend_context_switch();
        }
    }

    /// 実行中のタスクを指定 tick 数だけ休眠させる。0 の場合は実行権を譲る。
    pub fn sleep_current(&self, duration_ticks: u64) {
        if self.tasks.with(|tasks| tasks.sleep_current(duration_ticks)) {
            A::pend_context_switch();
        }
    }

    /// 整数レジスタ退避後に呼ぶ。`saved_sp` の 0 は初回起動用で、退避と下限検査を省く。
    /// 下限違反時は次のタスクを選択せず、排他を解除してから停止フックへ
    /// 違反タスクの ID を渡す。フックは実行を再開しないこと。
    pub fn on_context_switch(
        &self,
        saved_sp: usize,
        on_stack_overflow: fn(TaskId) -> !,
    ) -> Option<DispatchedTask> {
        let next = self.tasks.with(|tasks| {
            if let Some(id) = tasks.save_previous(saved_sp, false) {
                return Err(id);
            }
            Ok(tasks.dispatch())
        });
        match next {
            Ok(task) => task,
            Err(id) => on_stack_overflow(id),
        }
    }
}
