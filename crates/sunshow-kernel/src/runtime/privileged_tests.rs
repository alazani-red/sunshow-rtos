//! 特権限定構成の公開 API を合成 SP で検証する。アドレスの参照は行わない。
use crate::PrivilegeLevel::{Privileged, Unprivileged};
use crate::{KernelError, Priority, PrivilegedKernelCell, TaskId, TaskStackInit};
use std::panic::{AssertUnwindSafe, catch_unwind, panic_any};
use sunshow_arch::HostArch;

type Kernel = PrivilegedKernelCell<HostArch, 4, 4>;
const CONTROL: usize = 0x3008;
const IDLE: usize = 0x3608;

fn stack(limit: usize) -> TaskStackInit {
    TaskStackInit::new(limit + 0x100, limit, limit + 0x140)
}

fn overflow(id: TaskId) -> ! {
    panic_any(id)
}

fn expect_overflow(kernel: &Kernel, sp: usize, expected: TaskId) {
    // 停止フックだけを模擬する。無関係の panic では成功せず、停止後の状態は再利用しない。
    let payload = catch_unwind(AssertUnwindSafe(|| kernel.on_context_switch(sp, overflow)))
        .expect_err("stack overflow hook was not called");
    assert_eq!(payload.downcast_ref::<TaskId>(), Some(&expected));
}

fn running() -> Kernel {
    // std-test の HostArch は切替要求をスレッド単位で保持する。カーネルも各試験で作る。
    let _ = HostArch::take_pended_switch();
    let kernel = Kernel::new();
    let control = kernel.spawn_task(Priority(1), Privileged, stack(CONTROL)).unwrap();
    let idle = kernel.spawn_idle_task(stack(IDLE)).unwrap();
    assert_eq!((control, idle), (TaskId(0), TaskId(1)));
    let first = kernel.on_context_switch(0, overflow).unwrap();
    assert_eq!(first.id, control);
    assert_eq!(first.privilege, Privileged);
    assert_eq!(first.stack_ptr, stack(CONTROL).initial_sp);
    assert_eq!(first.stack_limit, CONTROL);
    kernel
}

#[test]
fn rejected_task_never_occupies_a_slot() {
    let kernel = Kernel::new();
    assert_eq!(
        kernel.spawn_task(Priority(0), Unprivileged, stack(CONTROL)),
        Err(KernelError::MemoryAccessDenied)
    );
    assert!(kernel.on_context_switch(0, overflow).is_none());
    for id in 0..4 {
        let init = stack(CONTROL + usize::from(id) * 0x200);
        assert_eq!(kernel.spawn_task(Priority(4 - id), Privileged, init), Ok(TaskId(id)));
    }
    assert_eq!(kernel.spawn_idle_task(stack(0x4008)), Err(KernelError::TaskTableFull));
    assert_eq!(kernel.on_context_switch(0, overflow).unwrap().id, TaskId(3));
}

#[test]
fn saved_sp_at_limit_or_one_byte_above_is_valid() {
    let kernel = running();
    for sp in [CONTROL, CONTROL + 1] {
        let next = kernel.on_context_switch(sp, overflow).unwrap();
        assert_eq!((next.id, next.stack_ptr), (TaskId(0), sp));
    }
}

#[test]
fn sleep_switches_to_idle_and_restores_control_at_the_deadline() {
    let kernel = running();
    assert_eq!(kernel.now_ticks(), 0);
    kernel.sleep_current(5);
    assert!(HostArch::take_pended_switch());
    let idle = kernel.on_context_switch(CONTROL, overflow).unwrap();
    assert_eq!(idle.id, TaskId(1));
    assert_eq!(idle.privilege, Privileged);
    assert_eq!(idle.stack_limit, IDLE);
    assert_eq!(idle.stack_ptr, stack(IDLE).initial_sp);
    for _ in 0..4 {
        kernel.on_tick();
        assert!(!HostArch::take_pended_switch());
    }
    kernel.on_tick();
    assert_eq!(kernel.now_ticks(), 5);
    assert!(HostArch::take_pended_switch());
    let control = kernel.on_context_switch(IDLE, overflow).unwrap();
    assert_eq!((control.id, control.stack_ptr), (TaskId(0), CONTROL));
    kernel.on_tick();
    assert!(!HostArch::take_pended_switch());
}

#[test]
fn single_timer_wakes_control_on_periodic_tick_and_can_be_reused() {
    use crate::TaskWakeBinding;
    use core::pin::pin;
    use core::task::Poll;

    static KERNEL: PrivilegedKernelCell<HostArch, 2, 1> = PrivilegedKernelCell::new();
    static WAKE: TaskWakeBinding<HostArch, 2, 1, ()> = TaskWakeBinding::new(&KERNEL);

    let _ = HostArch::take_pended_switch();
    let control = KERNEL.spawn_task(Priority(1), Privileged, stack(CONTROL)).unwrap();
    let idle = KERNEL.spawn_idle_task(stack(IDLE)).unwrap();
    WAKE.bind_task(control);
    assert_eq!(KERNEL.on_context_switch(0, overflow).unwrap().id, control);

    for _ in 0..2 {
        WAKE.wake();
        let mut delay = pin!(KERNEL.delay_ticks(2));
        assert_eq!(WAKE.poll_if_woken(delay.as_mut()), Some(Poll::Pending));
        WAKE.wait_until_woken(None);
        assert!(HostArch::take_pended_switch());
        assert_eq!(KERNEL.on_context_switch(CONTROL, overflow).unwrap().id, idle);
        KERNEL.on_tick();
        assert!(!HostArch::take_pended_switch());
        assert!(!WAKE.take_woken());
        KERNEL.on_tick();
        assert!(HostArch::take_pended_switch());
        assert_eq!(KERNEL.on_context_switch(IDLE, overflow).unwrap().id, control);
        assert_eq!(WAKE.poll_if_woken(delay.as_mut()), Some(Poll::Ready(())));
    }
}

#[test]
fn control_overflow_is_fatal_even_when_switching_to_idle() {
    let kernel = running();
    kernel.sleep_current(5);
    expect_overflow(&kernel, CONTROL - 1, TaskId(0));
}

#[test]
fn idle_overflow_is_fatal_even_when_control_is_ready() {
    let kernel = running();
    kernel.sleep_current(1);
    assert_eq!(kernel.on_context_switch(CONTROL, overflow).unwrap().id, TaskId(1));
    kernel.on_tick();
    expect_overflow(&kernel, IDLE - 1, TaskId(1));
}

#[test]
fn privileged_kernel_saves_ram_and_supports_unified_apis() {
    use crate::{KernelCell, PriorityMutex, TaskWakeBinding};
    use core::future::Future;
    use core::pin::pin;
    use core::task::{Context, Poll};
    use sunshow_arch::TicklessClock;

    assert!(
        core::mem::size_of::<PrivilegedKernelCell<HostArch, 4, 4>>()
            < core::mem::size_of::<KernelCell<HostArch, 4, 4>>()
    );

    static PRIV_KERNEL: PrivilegedKernelCell<HostArch, 4, 4> = PrivilegedKernelCell::new();
    static PRIV_WAKE: TaskWakeBinding<HostArch, 4, 4, ()> = TaskWakeBinding::new(&PRIV_KERNEL);
    static PRIV_MUTEX: PriorityMutex<HostArch, u32, 4, 2, 4, ()> =
        PriorityMutex::with_kernel(&PRIV_KERNEL, 42);

    struct MockClock(u64);
    impl TicklessClock for MockClock {
        fn max_suppress_ticks(&self) -> u64 {
            100
        }
        fn arm_suppress_ticks(&mut self, max_ticks: u64) -> u64 {
            max_ticks
        }
        fn complete_sleep_and_restore(&mut self) -> u64 {
            self.0
        }
    }

    let _ = HostArch::take_pended_switch();
    PRIV_KERNEL.reset();
    let mut s_low = [0u8; 256];
    let mut s_high = [0u8; 256];
    let mut s_idle = [0u8; 128];
    fn dummy_task() -> ! {
        loop {
            core::hint::spin_loop();
        }
    }
    let low_init = crate::prepare_arch_task_stack::<HostArch>(&mut s_low, dummy_task, 0).unwrap();
    let high_init = crate::prepare_arch_task_stack::<HostArch>(&mut s_high, dummy_task, 0).unwrap();
    let idle_init = crate::prepare_arch_task_stack::<HostArch>(&mut s_idle, dummy_task, 0).unwrap();
    let low = PRIV_KERNEL
        .spawn_task(Priority(5), Privileged, low_init)
        .unwrap();
    let high = PRIV_KERNEL
        .spawn_task(Priority(1), Privileged, high_init)
        .unwrap();
    let _idle = PRIV_KERNEL.spawn_idle_task(idle_init).unwrap();
    PRIV_WAKE.bind_task(low);

    // 優先度継承: low が保持中に high が待機すると low の実効優先度が high (1) に昇格し、解放で復元
    assert_eq!(PRIV_KERNEL.on_context_switch(0, overflow).unwrap().id, high);
    {
        let _guard = PRIV_MUTEX.try_lock_for(Some(low)).unwrap();
        let waker = PRIV_WAKE.as_waker();
        let mut cx = Context::from_waker(&waker);
        let mut wait = pin!(PRIV_MUTEX.lock_for(high));
        assert!(matches!(wait.as_mut().poll(&mut cx), Poll::Pending));
        assert_eq!(PRIV_KERNEL.task_effective_priority(low), Some(Priority(1)));
        assert_eq!(PRIV_KERNEL.task_base_priority(low), Some(Priority(5)));
    }
    assert_eq!(PRIV_KERNEL.task_effective_priority(low), Some(Priority(5)));

    // DelayFuture + step_tickless_idle_with + TaskWakeBinding
    let mut delay = pin!(PRIV_KERNEL.delay_ticks(10));
    let _ = PRIV_WAKE.take_woken();
    let waker = PRIV_WAKE.as_waker();
    let mut cx = Context::from_waker(&waker);
    assert_eq!(delay.as_mut().poll(&mut cx), Poll::Pending);
    PRIV_KERNEL.block_current();
    let _ = PRIV_KERNEL.on_context_switch(high_init.initial_sp, overflow);
    PRIV_WAKE.bind_task(low);
    PRIV_KERNEL.block_current();
    let _ = PRIV_KERNEL.on_context_switch(low_init.initial_sp, overflow);
    let mut clock = MockClock(10);
    let elapsed = PRIV_KERNEL.step_tickless_idle_with(&mut clock, |_| {});
    assert_eq!(elapsed, 10);
    assert_eq!(delay.as_mut().poll(&mut cx), Poll::Ready(()));

    // collect_diagnostics
    let mut snaps = [None; 4];
    let (summary, count) = PRIV_KERNEL.collect_diagnostics(&mut snaps);
    assert_eq!(count, 3);
    assert_eq!(summary.uptime_ticks, 10);
    assert_eq!(summary.contained_fault_total, 0);
    assert_eq!(summary.tickless_suppressed_ticks, 10);
}

#[test]
fn software_stack_canary_detects_transient_overflow_on_privileged_kernel() {
    let _ = HostArch::take_pended_switch();
    let kernel = PrivilegedKernelCell::<HostArch, 4, 4>::new();
    let mut task_buf = [0u8; 256];
    let mut idle_buf = [0u8; 128];
    fn dummy_task() -> ! {
        loop {
            core::hint::spin_loop();
        }
    }
    let task_init =
        crate::prepare_arch_task_stack::<HostArch>(&mut task_buf, dummy_task, 0).unwrap();
    let idle_init =
        crate::prepare_arch_task_stack::<HostArch>(&mut idle_buf, dummy_task, 0).unwrap();
    let task_id = kernel.spawn_task(Priority(1), Privileged, task_init).unwrap();
    let _idle_id = kernel.spawn_idle_task(idle_init).unwrap();
    assert_eq!(kernel.on_context_switch(0, overflow).unwrap().id, task_id);

    // 正常な下端カナリア状態では退避 SP が正常範囲ならスイッチ成功。
    assert_eq!(
        kernel
            .on_context_switch(task_init.initial_sp, overflow)
            .unwrap()
            .id,
        task_id
    );

    // 下端カナリアを汚してから SP を正常位置へ戻した場合（一過性オーバーフロー）を O(1) で検知。
    unsafe {
        core::ptr::write_volatile(task_init.stack_limit as *mut u8, 0x00);
    }
    expect_overflow(&kernel, task_init.initial_sp, task_id);
}

#[test]
fn zero_timer_privileged_kernel_saves_ram_and_runs_sleep_and_tickless() {
    use crate::KernelCell;
    use core::future::Future;
    use core::pin::pin;
    use core::sync::atomic::{AtomicUsize, Ordering};
    use core::task::{Context, Poll, Waker};
    use std::sync::Arc;
    use std::task::Wake;
    use sunshow_arch::TicklessClock;

    assert!(
        core::mem::size_of::<PrivilegedKernelCell<HostArch, 4, 0>>()
            < core::mem::size_of::<PrivilegedKernelCell<HostArch, 4, 1>>()
    );

    struct MockClock(u64);
    impl TicklessClock for MockClock {
        fn max_suppress_ticks(&self) -> u64 {
            100
        }
        fn arm_suppress_ticks(&mut self, max_ticks: u64) -> u64 {
            max_ticks
        }
        fn complete_sleep_and_restore(&mut self) -> u64 {
            self.0
        }
    }

    let _ = HostArch::take_pended_switch();
    let kernel = PrivilegedKernelCell::<HostArch, 4, 0>::new();
    let work = kernel
        .spawn_task(Priority(1), Privileged, stack(CONTROL))
        .unwrap();
    let idle = kernel.spawn_idle_task(stack(IDLE)).unwrap();
    assert_eq!(kernel.on_context_switch(0, overflow).unwrap().id, work);

    kernel.sleep_current(5);
    assert!(HostArch::take_pended_switch());
    assert_eq!(kernel.on_context_switch(CONTROL, overflow).unwrap().id, idle);

    kernel.on_tick();
    assert_eq!(kernel.now_ticks(), 1);
    kernel.advance_ticks(2);
    assert_eq!(kernel.now_ticks(), 3);
    assert!(!HostArch::take_pended_switch());

    let mut clock = MockClock(2);
    assert_eq!(kernel.step_tickless_idle_with(&mut clock, |_| {}), 2);
    assert_eq!(kernel.now_ticks(), 5);
    assert!(HostArch::take_pended_switch());
    assert_eq!(kernel.on_context_switch(IDLE, overflow).unwrap().id, work);

    let mut snaps = [None; 4];
    let (summary, count) = kernel.collect_diagnostics(&mut snaps);
    assert_eq!(count, 2);
    assert_eq!(summary.active_timers, 0);
    assert_eq!(summary.uptime_ticks, 5);
    assert_eq!(summary.tickless_suppressed_ticks, 2);

    // `MAX_TIMERS = 0` の `KernelCell` で `DelayFuture` をポーリングしてもパニックせず即時再起床を返すこと。
    struct CountWaker(AtomicUsize);
    impl Wake for CountWaker {
        fn wake(self: Arc<Self>) {
            self.0.fetch_add(1, Ordering::Relaxed);
        }
    }
    let counter = Arc::new(CountWaker(AtomicUsize::new(0)));
    let waker = Waker::from(Arc::clone(&counter));
    let mut cx = Context::from_waker(&waker);
    let zero_cell = KernelCell::<HostArch, 2, 0>::new();
    let mut delay = pin!(zero_cell.delay_ticks(3));
    assert_eq!(delay.as_mut().poll(&mut cx), Poll::Pending);
    assert_eq!(counter.0.load(Ordering::Relaxed), 1);
    zero_cell.advance_ticks(3);
    assert_eq!(delay.as_mut().poll(&mut cx), Poll::Ready(()));
}
