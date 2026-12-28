#![no_std]
#![no_main]
//! 最小構成の静的 RAM と ROM を比較するためのリンク専用バイナリ。
//! カーネル型のみを切り替え、制御タスクと Idle の切替・周期 tick を含める。

use sunshow_minimal as _;

#[cfg(not(target_arch = "arm"))]
// SAFETY: no_main のホストビルドで唯一の C エントリ。計測は ARM リンク時のみ行う。
#[unsafe(no_mangle)]
pub extern "C" fn main() -> i32 {
    0
}

#[cfg(target_arch = "arm")]
mod arm {
    use sunshow_arch::cortex_m::{NextTaskContext, SysTickRegs};
    use sunshow_arch::{Arch, CortexMArch};
    #[cfg(not(feature = "privileged-cell"))]
    use sunshow_kernel::KernelCell as Cell;
    #[cfg(feature = "privileged-cell")]
    use sunshow_kernel::PrivilegedKernelCell as Cell;
    use sunshow_kernel::{
        Priority, PrivilegeLevel, TaskWakeBinding, cortex_m_idle_task, prepare_task_stack,
    };

    static KERNEL: Cell<CortexMArch, 2, 1> = Cell::new();
    #[cfg(not(feature = "privileged-cell"))]
    static WAKE: TaskWakeBinding<CortexMArch, 2, 1> = TaskWakeBinding::new(&KERNEL);
    #[cfg(feature = "privileged-cell")]
    static WAKE: TaskWakeBinding<CortexMArch, 2, 1, ()> = TaskWakeBinding::new(&KERNEL);

    fn run() -> ! {
        static mut CONTROL: [u32; 64] = [0; 64];
        static mut IDLE: [u32; 64] = [0; 64];

        // SAFETY: 起動時に一度だけ、タスク切替開始前に各専用スタックを初期化する。
        let (control_stack, idle_stack) =
            unsafe { (&mut *(&raw mut CONTROL), &mut *(&raw mut IDLE)) };
        let ctrl = prepare_task_stack(control_stack, control).unwrap_or_else(|_| stop());
        let idle = prepare_task_stack(idle_stack, cortex_m_idle_task).unwrap_or_else(|_| stop());
        let task = KERNEL
            .spawn_task(Priority(1), PrivilegeLevel::Privileged, ctrl)
            .unwrap_or_else(|_| stop());
        WAKE.bind_task(task);
        KERNEL.spawn_idle_task(idle).unwrap_or_else(|_| stop());

        // SAFETY: Cortex-M の SysTick を起動時に一度だけ初期化する。計測用クロックは 16 MHz。
        unsafe {
            SysTickRegs::init_at(
                SysTickRegs::BASE_ADDR as *mut _,
                16_000_000,
                sunshow_minimal::board::kernel_config::TICK_HZ,
            )
        }
        .unwrap_or_else(|_| stop());
        KERNEL.start_first_task()
    }

    fn control() -> ! {
        loop {
            WAKE.wake();
            let mut delay = core::pin::pin!(KERNEL.delay_ticks(2));
            while WAKE.poll_if_woken(delay.as_mut()) != Some(core::task::Poll::Ready(())) {
                WAKE.wait_until_woken(None);
            }
        }
    }

    fn switch(sp: usize, used_fpu: bool) -> NextTaskContext {
        if used_fpu {
            stop();
        }
        KERNEL
            .on_context_switch(sp, |_| stop())
            .unwrap_or_else(|| stop())
            .to_cortex_m_context()
    }

    fn systick() {
        KERNEL.on_tick();
    }

    fn stop() -> ! {
        CortexMArch::disable_all_interrupts();
        loop {
            CortexMArch::wait_for_interrupt();
        }
    }

    fn irq(_: u8) {
        stop();
    }

    sunshow_arch::define_cortex_m_boot!(
        on_main: run,
        on_systick: systick,
        on_svcall: stop,
        on_pendsv: switch,
        on_hard_fault: stop,
        on_mem_manage: stop,
        on_usage_fault: stop,
        on_irq: irq,
    );
}
