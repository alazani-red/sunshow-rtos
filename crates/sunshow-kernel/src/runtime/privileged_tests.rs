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
