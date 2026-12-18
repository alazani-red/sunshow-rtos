//! Layer 4 (Composition Root): Concrete HAL drivers, `sunshow-kernel` unified preemptive runtime,
//! and ARM Cortex-M boot wiring.

use crate::adapter::{AppShellContext, build_app_commands};
use crate::board;
use crate::usecase::AppUseCase;
#[cfg(any(target_arch = "arm", all(feature = "bare-metal", not(test))))]
use sunshow_arch::{Arch, CortexMArch};
use sunshow_arch::PrivilegeLevel;
#[cfg(target_arch = "arm")]
use sunshow_arch::cortex_m::nvic_enable_irq;
use sunshow_arch::cortex_m::SysTickRegs;
use sunshow_hal::HalError;
#[cfg(target_arch = "arm")]
use sunshow_kernel::{
    AsyncChannel, CrashRecord, CriticalCell, KernelCell, TaskWakeBinding, cortex_m_idle_task,
};
use sunshow_kernel::{KernelRuntime, Priority, prepare_task_stack};
#[cfg(any(target_arch = "arm", all(feature = "bare-metal", not(test))))]
use sunshow_mps2::semihosting_exit;
use sunshow_mps2::{AN505_SYSTEM_CLOCK_HZ, CmsdkApbUartRegs, CmsdkUart};
use sunshow_subsys::{InteractiveShell, LineEditOutcome, LineEditor, LogLevel, write_log};

#[cfg(target_arch = "arm")]
static KERNEL: KernelCell<CortexMArch, { board::kernel_config::MAX_TASKS }> = KernelCell::new();
#[cfg(target_arch = "arm")]
static SHELL_WAKE: TaskWakeBinding<CortexMArch, { board::kernel_config::MAX_TASKS }> =
    TaskWakeBinding::new(&KERNEL);
#[cfg(target_arch = "arm")]
static RX_CHANNEL: AsyncChannel<CortexMArch, u8, 64> = AsyncChannel::new();
#[cfg(target_arch = "arm")]
static APP_STATE: CriticalCell<CortexMArch, AppUseCase> = CriticalCell::new(AppUseCase::new());
#[cfg(target_arch = "arm")]
static mut CONSOLE_IO: Option<CmsdkUart<'A', 0, 'A', 1, 1>> = None;

#[cfg(target_arch = "arm")]
static mut PERIODIC_STACK: [u32; 128] = [0; 128];
#[cfg(target_arch = "arm")]
static mut SHELL_STACK: [u32; 768] = [0; 768];
#[cfg(target_arch = "arm")]
static mut IDLE_STACK: [u32; 64] = [0; 64];

fn host_stub_task() -> ! {
    loop {
        core::hint::spin_loop();
    }
}

pub struct StarterSystem {
    pub usecase: AppUseCase,
    pub console: CmsdkUart<'A', 0, 'A', 1, 1>,
    pub runtime: KernelRuntime<{ board::kernel_config::MAX_TASKS }>,
    editor: LineEditor<64>,
}

impl StarterSystem {
    /// Assemble concrete drivers, preemptive kernel runtime, and use case.
    ///
    /// # Safety
    /// `uart_regs` and `systick_regs` must point to valid peripheral registers (or test mocks).
    pub unsafe fn assemble(
        uart_regs: *mut CmsdkApbUartRegs,
        systick_regs: *mut SysTickRegs,
        res: board::BoardResources,
        app_stack: &mut [u32],
    ) -> Result<Self, HalError> {
        // SAFETY: Caller guarantees valid register pointers.
        let mut console = unsafe {
            CmsdkUart::new_at(
                uart_regs,
                res.uart.console.tx,
                res.uart.console.rx,
                AN505_SYSTEM_CLOCK_HZ,
                res.uart.console.baudrate,
                100_000,
            )?
        };
        unsafe {
            SysTickRegs::init_at(
                systick_regs,
                AN505_SYSTEM_CLOCK_HZ,
                board::kernel_config::TICK_HZ,
            )
            .map_err(|_| HalError::InvalidConfig)?;
        }

        let sp = prepare_task_stack(app_stack, host_stub_task)
            .map_err(|_| HalError::InvalidConfig)?;

        let mut runtime = KernelRuntime::new();
        runtime
            .spawn_task(Priority(1), PrivilegeLevel::Privileged, sp)
            .map_err(|_| HalError::InvalidConfig)?;

        let editor = LineEditor::new();
        let _ = write_log(&mut console, LogLevel::Info, "app", "my-sunshow-app ready");
        let _ = editor.print_prompt(&mut console);

        Ok(Self {
            usecase: AppUseCase::new(),
            console,
            runtime,
            editor,
        })
    }

    pub fn feed_byte(&mut self, byte: u8) -> Result<(), HalError> {
        dispatch_byte(&mut self.usecase, &mut self.editor, &mut self.console, byte)
    }
}

fn dispatch_byte(
    usecase: &mut AppUseCase,
    editor: &mut LineEditor<64>,
    console: &mut CmsdkUart<'A', 0, 'A', 1, 1>,
    byte: u8,
) -> Result<(), HalError> {
    if let LineEditOutcome::Submitted(len) = editor.feed_byte(byte, true, console)? {
        if let Some(line) = editor.take_submitted(len) {
            let cmds = build_app_commands();
            let shell: InteractiveShell<'_, AppShellContext<'_, AppUseCase>, 0, 6, 0> =
                InteractiveShell::new(&cmds);
            let mut ctx = AppShellContext {
                port: usecase,
                board_name: board::BOARD_NAME,
            };
            shell.execute_line(&mut ctx, line, console)?;
        }
        editor.print_prompt(console)?;
    }
    Ok(())
}

#[cfg(all(feature = "bare-metal", not(test)))]
#[panic_handler]
fn panic_handler(_info: &core::panic::PanicInfo<'_>) -> ! {
    semihosting_exit(false);
    loop {
        CortexMArch::wait_for_interrupt();
    }
}

/// High-priority periodic control task (`Priority(1)`).
#[cfg(target_arch = "arm")]
fn periodic_app_task_entry() -> ! {
    loop {
        APP_STATE.with(|uc| uc.step_tick());
        KERNEL.sleep_current(1);
    }
}

/// Interrupt-driven interactive shell task (`Priority(2)`).
#[cfg(target_arch = "arm")]
fn shell_task_entry() -> ! {
    let mut editor: LineEditor<64> = LineEditor::new();
    if let Some(console) = unsafe { (*(&raw mut CONSOLE_IO)).as_mut() } {
        let _ = write_log(console, LogLevel::Info, "app", "my-sunshow-app preemptive ready");
        let _ = editor.print_prompt(console);
    }

    loop {
        let _ = SHELL_WAKE.take_woken();
        if let Some(console) = unsafe { (*(&raw mut CONSOLE_IO)).as_mut() } {
            while let Ok(b) = RX_CHANNEL.try_recv() {
                let _ = APP_STATE.with(|uc| dispatch_byte(uc, &mut editor, console, b));
            }
        }
        if APP_STATE.with(|uc| uc.is_quit_requested()) {
            semihosting_exit(true);
        }
        // Sleep in 0-CPU `Blocked` state until UART RX interrupt wakes this task immediately.
        SHELL_WAKE.wait_until_woken(None);
    }
}

#[cfg(target_arch = "arm")]
fn arm_main() -> ! {
    let Ok(res) = board::BoardResources::take() else {
        semihosting_exit(false);
        loop {
            CortexMArch::wait_for_interrupt();
        }
    };

    let Ok(mut console) = (unsafe {
        CmsdkUart::new_at(
            CmsdkApbUartRegs::UART0_SECURE_BASE as *mut CmsdkApbUartRegs,
            res.uart.console.tx,
            res.uart.console.rx,
            AN505_SYSTEM_CLOCK_HZ,
            res.uart.console.baudrate,
            100_000,
        )
    }) else {
        semihosting_exit(false);
        loop {
            CortexMArch::wait_for_interrupt();
        }
    };

    if unsafe {
        SysTickRegs::init_at(
            SysTickRegs::BASE_ADDR as *mut SysTickRegs,
            AN505_SYSTEM_CLOCK_HZ,
            board::kernel_config::TICK_HZ,
        )
    }
    .is_err()
    {
        semihosting_exit(false);
        loop {
            CortexMArch::wait_for_interrupt();
        }
    }

    let Ok(periodic_sp) = (unsafe {
        prepare_task_stack(&mut *(&raw mut PERIODIC_STACK), periodic_app_task_entry)
    }) else {
        semihosting_exit(false);
        loop {
            CortexMArch::wait_for_interrupt();
        }
    };
    let Ok(shell_sp) =
        (unsafe { prepare_task_stack(&mut *(&raw mut SHELL_STACK), shell_task_entry) })
    else {
        semihosting_exit(false);
        loop {
            CortexMArch::wait_for_interrupt();
        }
    };
    let Ok(idle_sp) =
        (unsafe { prepare_task_stack(&mut *(&raw mut IDLE_STACK), cortex_m_idle_task) })
    else {
        semihosting_exit(false);
        loop {
            CortexMArch::wait_for_interrupt();
        }
    };

    KERNEL.reset();
    let _ = KERNEL.spawn_task(Priority(1), PrivilegeLevel::Privileged, periodic_sp);
    if let Ok(shell_id) = KERNEL.spawn_task(Priority(2), PrivilegeLevel::Privileged, shell_sp) {
        SHELL_WAKE.bind_task(shell_id);
    }
    let _ = KERNEL.spawn_idle_task(idle_sp);

    console.enable_rx_interrupt();
    unsafe {
        CONSOLE_IO = Some(console);
        nvic_enable_irq(CmsdkApbUartRegs::UART0_RX_IRQN);
    }

    KERNEL.start_first_task()
}

#[cfg(target_arch = "arm")]
fn arm_irq(irqn: u8) {
    if irqn == CmsdkApbUartRegs::UART0_RX_IRQN
        && let Some(b) = unsafe {
            CmsdkUart::<'A', 0, 'A', 1, 1>::read_byte_in_isr(
                CmsdkApbUartRegs::UART0_SECURE_BASE as *mut CmsdkApbUartRegs,
            )
        }
    {
        let _ = RX_CHANNEL.try_send(b);
        SHELL_WAKE.wake();
    }
}

#[cfg(target_arch = "arm")]
fn on_fatal_fault(_record: CrashRecord) -> ! {
    semihosting_exit(false);
    loop {
        CortexMArch::wait_for_interrupt();
    }
}

sunshow_kernel::define_preemptive_kernel_boot!(
    kernel: KERNEL,
    on_main: arm_main,
    on_fatal_fault: on_fatal_fault,
    on_irq: arm_irq,
);
