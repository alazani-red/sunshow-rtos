//! OS 統計の読取り。既存の応答領域に 1 タスクずつ符号化し、タスク配列は確保しない。

use super::{DeviceInfo, INVALID, OK, REQUEST, RESPONSE, Reply, Server, crc8};
use sunshow_kernel::{
    Arch, FaultStorage, KernelCell, KernelDiagSummary, TaskDiagSnapshot, TaskId, TaskState,
};

const SUMMARY: u8 = 6;
const TASKS: u8 = 7;
const PAGE_SLOTS: usize = 4;
// 操作番号・結果・次の ID・各タスク・CRC。
const _: () = assert!(4 + PAGE_SLOTS * 21 <= RESPONSE);

impl Server {
    /// [`Server::poll`] に加え、カーネルの統計とスタック水位を読めるようにする。
    /// 通常版・特権専用版の両方に対応し、診断情報は有効な要求を受けたときだけ取得する。
    pub fn poll_with_kernel<A: Arch, const N: usize, const T: usize, F: FaultStorage>(
        &mut self,
        info: &DeviceInfo<'_>,
        kernel: &KernelCell<A, N, T, F>,
        led_on: impl FnOnce() -> bool,
    ) {
        self.poll_inner(|reply, seq, req| {
            let op = req[0];
            if !matches!(op, SUMMARY | TASKS) {
                reply.answer(seq, req, info, || (kernel.now_ticks(), led_on()));
                return;
            }

            let start = usize::from(req[2]);
            let valid = match op {
                // 統計の件数は各 1 バイト。収まらない構成では切り詰めずに拒否する。
                SUMMARY => req[1] == 0 && start == 0 && N <= 255 && T <= 255,
                // TaskId は u8。表現できない構成で ID を周回させない。
                _ => req[1] == 1 && N <= 256 && (start == 0 || start < N),
            } && req[3..REQUEST - 1].iter().all(|&byte| byte == 0)
                && crc8(seq, &req[..REQUEST - 1]) == req[REQUEST - 1];
            reply.append(&[op, if valid { OK } else { INVALID }]);
            let fits = if !valid {
                true
            } else if op == SUMMARY {
                reply.summary(&kernel.diagnostics_summary(), info.tick_hz, led_on())
            } else {
                let end = (start + PAGE_SLOTS).min(N);
                let next = if end < N { end as u8 } else { 0 };
                reply.append(&[next])
                    && (start..end).all(|idx| {
                        let Some(task) = kernel.task_diagnostics(TaskId(idx as u8)) else {
                            return true;
                        };
                        reply.task(&task)
                    })
            };
            reply.finish(seq, op, fits);
        });
    }
}

impl Reply {
    fn summary(&mut self, s: &KernelDiagSummary, hz: u32, led: bool) -> bool {
        self.append(&s.uptime_ticks.to_le_bytes())
            && self.append(&hz.to_le_bytes())
            && self.append(&[
                u8::from(led),
                s.task_count,
                s.active_timers,
                s.faulted_task_count,
            ])
            && self.append(&s.contained_fault_total.to_le_bytes())
            && self.append(&s.busy_ticks.to_le_bytes())
            && self.append(&s.idle_ticks.to_le_bytes())
    }

    fn task(&mut self, t: &TaskDiagSnapshot) -> bool {
        let (state, fault) = match t.state {
            TaskState::Ready => (0, 0),
            TaskState::Running => (1, 0),
            TaskState::Blocked => (2, 0),
            TaskState::Sleeping { .. } => (3, 0),
            TaskState::Faulted(kind) => (4, kind as u8),
        };
        self.append(&[
            t.id.0,
            state,
            t.effective_priority.0,
            u8::from(t.is_idle),
            fault,
        ]) && self.append(&t.dispatch_count.to_le_bytes())
            && self.append(&t.run_ticks.to_le_bytes())
            && self.append(&t.stack_capacity_bytes.to_le_bytes())
            && self.append(&t.stack_peak_bytes.to_le_bytes())
    }
}
