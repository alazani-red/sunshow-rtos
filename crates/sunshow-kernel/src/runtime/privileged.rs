//! 特権タスクだけで動作し、スタック下限違反時にシステム全体を停止する構成。

use super::{Arch, CriticalCell, DEFAULT_MAX_TIMERS, DispatchedTask, KernelRuntime};
use crate::{KernelError, Priority, PrivilegeLevel, TaskId, TaskStackInit};

/// 隔離・再開を行わない特権専用ハンドル。
///
/// スケジューラへの可変参照は公開しない。非特権タスク、障害の隔離通知、
/// システムコールが必要なシステムは通常の [`super::KernelCell`] を使う。
pub struct PrivilegedKernelCell<A: Arch, const M: usize, const T: usize = DEFAULT_MAX_TIMERS> {
    runtime: CriticalCell<A, KernelRuntime<M, T, ()>>,
}

impl<A: Arch, const M: usize, const T: usize> Default for PrivilegedKernelCell<A, M, T> {
    fn default() -> Self {
        Self::new()
    }
}

impl<A: Arch, const M: usize, const T: usize> PrivilegedKernelCell<A, M, T> {
    pub const fn new() -> Self {
        Self {
            runtime: CriticalCell::new(KernelRuntime::with_faults(())),
        }
    }

    pub fn spawn_task(
        &self,
        priority: Priority,
        privilege: PrivilegeLevel,
        stack: impl Into<TaskStackInit>,
    ) -> Result<TaskId, KernelError> {
        if privilege != PrivilegeLevel::Privileged {
            return Err(KernelError::MemoryAccessDenied);
        }
        self.runtime.with(|rt| rt.spawn_task(priority, privilege, stack))
    }

    pub fn spawn_idle_task(
        &self,
        stack: impl Into<TaskStackInit>,
    ) -> Result<TaskId, KernelError> {
        self.runtime.with(|rt| rt.spawn_idle_task(stack))
    }

    pub fn now_ticks(&self) -> u64 {
        self.runtime.with(|rt| rt.scheduler.now_ticks())
    }

    pub fn on_tick(&self) {
        self.runtime.advance_ticks(1);
    }

    pub fn sleep_current(&self, duration_ticks: u64) {
        self.runtime.sleep_current(duration_ticks);
    }

    /// 整数レジスタ退避用。下限違反時は次のタスクを選択せず、借用を解放してから
    /// 致命停止フックに違反タスクの ID を渡す。記録方法はフック側が決める。
    pub fn on_context_switch(
        &self,
        saved_sp: usize,
        on_stack_overflow: fn(TaskId) -> !,
    ) -> Option<DispatchedTask> {
        match self.runtime.with(|rt| match rt.save_previous(saved_sp, false) {
            Some(id) => Err(id),
            None => Ok(rt.dispatch()),
        }) {
            Ok(task) => task,
            Err(id) => on_stack_overflow(id),
        }
    }
}
