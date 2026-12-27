//! 通常版と特権専用版で共有するタスクの登録・休眠・退避・選択。
//! タイマーの回収とスタック違反後の処置は各ハンドルが決める。

#[cfg(feature = "mpu")]
use super::TaskMpuSlots;
use super::{
    DispatchedTask, KernelError, Priority, PrivilegeLevel, Scheduler, TaskId, TaskStackInit,
    TaskState,
};

pub(super) struct TaskRuntime<const MAX_TASKS: usize> {
    pub(super) scheduler: Scheduler<MAX_TASKS>,
    // sleep_task でスケジューラの current が外れても、退避が済むまで実行元を保持する。
    pub(super) active_on_cpu: Option<TaskId>,
    pub(super) idle_task: Option<TaskId>,
    #[cfg(feature = "mpu")]
    pub(super) mpu_partition_active: bool,
}

impl<const MAX_TASKS: usize> TaskRuntime<MAX_TASKS> {
    pub(super) const fn new() -> Self {
        Self {
            scheduler: Scheduler::new(),
            active_on_cpu: None,
            idle_task: None,
            #[cfg(feature = "mpu")]
            mpu_partition_active: false,
        }
    }

    pub(super) fn spawn_task(
        &mut self,
        priority: Priority,
        privilege: PrivilegeLevel,
        stack: TaskStackInit,
    ) -> Result<TaskId, KernelError> {
        let id = self
            .scheduler
            .spawn_task_with_stack(priority, privilege, stack)?;
        let _ = self.scheduler.mark_task_stack_painted(id, true);
        Ok(id)
    }

    pub(super) fn spawn_idle_task(&mut self, stack: TaskStackInit) -> Result<TaskId, KernelError> {
        let id = self.spawn_task(Priority(u8::MAX), PrivilegeLevel::Privileged, stack)?;
        self.idle_task = Some(id);
        Ok(id)
    }

    pub(super) fn sleep_current(&mut self, duration_ticks: u64) -> bool {
        self.active_on_cpu
            .is_some_and(|id| self.scheduler.sleep_task(id, duration_ticks).is_ok())
    }

    /// 下限違反時は退避値を TCB に書き込まず、違反タスクを呼出側に返す。
    pub(super) fn save_previous(&mut self, sp: usize, fpu_active: bool) -> Option<TaskId> {
        if sp == 0 {
            return None;
        }
        let id = self.active_on_cpu?;
        let tcb = self.scheduler.task(id)?;
        if matches!(tcb.state, TaskState::Faulted(_)) {
            return None;
        }
        if sp < tcb.stack_limit {
            return Some(id);
        }
        let _ = self.scheduler.save_task_context(id, sp, fpu_active);
        None
    }

    pub(super) fn dispatch(&mut self) -> Option<DispatchedTask> {
        let id = self.scheduler.select_next().or(self.idle_task)?;
        let tcb = self.scheduler.task(id)?;
        if matches!(tcb.state, TaskState::Faulted(_)) {
            return None;
        }
        #[cfg(feature = "mpu")]
        let mpu_slots = match tcb.privilege {
            PrivilegeLevel::Privileged => None,
            PrivilegeLevel::Unprivileged => tcb
                .mpu_slots
                .or_else(|| self.mpu_partition_active.then(TaskMpuSlots::empty)),
        };

        self.active_on_cpu = Some(id);
        Some(DispatchedTask {
            id,
            stack_ptr: tcb.stack_ptr,
            privilege: tcb.privilege,
            stack_limit: tcb.stack_limit,
            #[cfg(feature = "fpu")]
            fpu_active: tcb.fpu_active,
            #[cfg(feature = "mpu")]
            mpu_slots,
        })
    }
}
