//! 特権タスクだけで動作し、スタック下限違反時にシステム全体を停止する構成。

use super::{Arch, DEFAULT_MAX_TIMERS, DispatchedTask, KernelCell};
use crate::TaskId;

/// 隔離・再開を行わない特権専用ハンドル。
///
/// [`KernelCell`] と同一の API（`TaskWakeBinding`・`PriorityMutex`・`DelayFuture`・
/// `step_tickless_idle`・`collect_diagnostics` 等）を共有しつつ、障害隔離キューの
/// 型引数 `F` を `()` にすることで RAM を削減する。
/// スケジューラへの可変参照（`KernelCell::with`）は公開しない。
pub type PrivilegedKernelCell<A, const M: usize, const T: usize = DEFAULT_MAX_TIMERS> =
    KernelCell<A, M, T, ()>;

impl<A: Arch, const M: usize, const T: usize> KernelCell<A, M, T, ()> {
    /// 整数レジスタ退避用。下限違反時は次のタスクを選択せず、借用を解放してから
    /// 致命停止フックに違反タスクの ID を渡す。記録方法はフック側が決める。
    pub fn on_context_switch(
        &self,
        saved_sp: usize,
        on_stack_overflow: fn(TaskId) -> !,
    ) -> Option<DispatchedTask> {
        match self.with_runtime(|rt| match rt.save_previous(saved_sp, false) {
            Some(id) => Err(id),
            None => Ok(rt.dispatch()),
        }) {
            Ok(task) => task,
            Err(id) => on_stack_overflow(id),
        }
    }
}
