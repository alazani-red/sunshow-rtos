//! 特権専用ハンドルの公開 API を模擬スタックで検証する。アドレスは参照しない。
use crate::PrivilegeLevel::{Privileged, Unprivileged};
use crate::{
    AtomicWakeFlag, KernelCell, KernelError, Priority, PrivilegedKernelCell, TaskId, TaskStackInit,
};
use core::pin::pin;
use core::task::Poll;
use std::panic::{AssertUnwindSafe, catch_unwind, panic_any};
use sunshow_arch::HostArch;

type Kernel<const T: usize> = PrivilegedKernelCell<HostArch, 2, T>;
const CONTROL: usize = 0x3008;
const IDLE: usize = 0x3608;

fn stack(limit: usize) -> TaskStackInit {
    TaskStackInit::new(limit + 0x100, limit, limit + 0x140)
}

fn overflow(id: TaskId) -> ! {
    assert!(!HostArch::is_in_critical());
    panic_any(id)
}

fn running<const T: usize>() -> Kernel<T> {
    let _ = HostArch::take_pended_switch();
    let kernel = Kernel::new();
    let control = kernel
        .spawn_task(Priority(1), Privileged, stack(CONTROL))
        .unwrap();
    let idle = kernel.spawn_idle_task(stack(IDLE)).unwrap();
    assert_eq!((control, idle), (TaskId(0), TaskId(1)));
    let first = kernel.on_context_switch(0, overflow).unwrap();
    assert_eq!((first.id, first.privilege), (control, Privileged));
    assert_eq!(first.stack_ptr, stack(CONTROL).initial_sp);
    assert_eq!(first.stack_limit, CONTROL);
    kernel
}

#[test]
fn reject_before_stack_conversion_and_convert_before_borrowing() {
    // 呼出側の変換処理は同じハンドルへ再入できる。非特権の要求では変換自体を行わない。
    struct CheckedStack<'a>(&'a Kernel<1>, Option<usize>);
    impl From<CheckedStack<'_>> for TaskStackInit {
        fn from(CheckedStack(kernel, limit): CheckedStack<'_>) -> Self {
            assert!(!HostArch::is_in_critical());
            assert_eq!(kernel.now_ticks(), 0);
            stack(limit.expect("非特権タスクのスタックが変換された"))
        }
    }

    let kernel = Kernel::new();
    assert_eq!(
        kernel.spawn_task(Priority(0), Unprivileged, CheckedStack(&kernel, None)),
        Err(KernelError::MemoryAccessDenied)
    );
    assert!(kernel.on_context_switch(0, overflow).is_none());
    let control = CheckedStack(&kernel, Some(CONTROL));
    assert_eq!(
        kernel.spawn_task(Priority(1), Privileged, control),
        Ok(TaskId(0))
    );
    assert_eq!(
        kernel.spawn_idle_task(CheckedStack(&kernel, Some(IDLE))),
        Ok(TaskId(1))
    );
}

#[test]
fn saved_sp_at_limit_or_one_byte_above_is_valid() {
    let kernel = running::<4>();
    for sp in [CONTROL, CONTROL + 1] {
        let next = kernel.on_context_switch(sp, overflow).unwrap();
        assert_eq!((next.id, next.stack_ptr), (TaskId(0), sp));
    }
}

#[test]
fn overflow_reports_the_outgoing_task_after_releasing_the_borrow() {
    for (sp, expected) in [(CONTROL - 1, TaskId(0)), (IDLE - 1, TaskId(1))] {
        let kernel = running::<4>();
        kernel.sleep_current(1);
        if expected == TaskId(1) {
            assert_eq!(
                kernel.on_context_switch(CONTROL, overflow).unwrap().id,
                TaskId(1)
            );
            kernel.on_tick();
        }
        // 別のタスクが実行可能でも停止する。停止フック以外の panic は成功扱いにしない。
        let payload = catch_unwind(AssertUnwindSafe(|| kernel.on_context_switch(sp, overflow)))
            .expect_err("スタック下限違反で停止しなかった");
        assert_eq!(payload.downcast_ref::<TaskId>(), Some(&expected));
    }
}

fn check_sleep<const T: usize>() {
    let kernel = running::<T>();
    kernel.sleep_current(5);
    assert!(HostArch::take_pended_switch());
    let idle = kernel.on_context_switch(CONTROL, overflow).unwrap();
    assert_eq!((idle.id, idle.privilege), (TaskId(1), Privileged));
    assert_eq!(idle.stack_limit, IDLE);
    for tick in 1..5 {
        kernel.on_tick();
        assert_eq!(kernel.now_ticks(), tick);
        assert!(!HostArch::take_pended_switch());
    }
    // マスク解除の瞬間はまだ切替要求がなく、on_tick が戻るまでに起票される。
    HostArch::pend_isr_on_unmask(|| assert!(!HostArch::take_pended_switch()));
    kernel.on_tick();
    assert_eq!(kernel.now_ticks(), 5);
    assert!(HostArch::take_pended_switch());
    let control = kernel.on_context_switch(IDLE, overflow).unwrap();
    assert_eq!((control.id, control.stack_ptr), (TaskId(0), CONTROL));
    kernel.on_tick();
    assert!(!HostArch::take_pended_switch());
}

#[test]
fn timer_capacity_does_not_change_storage_or_sleep_deadlines() {
    assert_eq!(size_of::<Kernel<1>>(), size_of::<Kernel<8>>());
    assert!(size_of::<Kernel<1>>() < size_of::<KernelCell<HostArch, 2, 1>>());
    check_sleep::<1>();
    check_sleep::<4>();
    check_sleep::<8>();
}

#[test]
fn zero_duration_yields_without_advancing_time() {
    let kernel = running::<1>();
    kernel.sleep_current(0);
    assert!(HostArch::take_pended_switch());
    assert_eq!(
        kernel.on_context_switch(CONTROL, overflow).unwrap().id,
        TaskId(0)
    );
    assert_eq!(kernel.now_ticks(), 0);
}

#[test]
fn tick_rotates_equal_priority_tasks_without_sleep() {
    let _ = HostArch::take_pended_switch();
    let kernel = Kernel::<1>::new();
    for limit in [CONTROL, CONTROL + 0x200] {
        kernel
            .spawn_task(Priority(1), Privileged, stack(limit))
            .unwrap();
    }
    let mut task = kernel.on_context_switch(0, overflow).unwrap();
    assert_eq!(task.id, TaskId(0));
    for expected in [TaskId(1), TaskId(0)] {
        kernel.on_tick();
        assert!(HostArch::take_pended_switch());
        task = kernel.on_context_switch(task.stack_ptr, overflow).unwrap();
        assert_eq!(task.id, expected);
    }
}

#[test]
fn regular_kernel_still_accepts_unprivileged_tasks_and_wakes_async_timers() {
    let wake = AtomicWakeFlag::new();
    let kernel = KernelCell::<HostArch, 2, 1>::new();
    assert_eq!(
        kernel.spawn_task(Priority(1), Unprivileged, stack(CONTROL)),
        Ok(TaskId(0))
    );
    let mut delay = pin!(kernel.delay_ticks(2));
    assert_eq!(wake.poll_if_woken(delay.as_mut()), Some(Poll::Pending));
    kernel.on_tick();
    assert_eq!(wake.poll_if_woken(delay.as_mut()), None);
    kernel.on_tick();
    assert_eq!(wake.poll_if_woken(delay.as_mut()), Some(Poll::Ready(())));
}
