//! 【第4層: Frameworks, Drivers & Composition Root】
//! STM32F4 具象ドライバの初期化、`sunshow-kernel` 統合プリエンプティブ実行ランタイム構成、
//! 緊急フェイルセーフ遮断、および上位 Use Case / Adapter への依存注入（DI）を行う唯一のモジュール。

use crate::adapter::{
    ActiveLowButtonAdapter, ChannelEventSinkAdapter, HalIndicatorAdapter, ShellAdapterContext,
    SignalMonitorAdapter, build_demo_commands,
};
use crate::board;
use crate::usecase::{DemoControlPort, DemoControlUseCase, IndicatorOutputPort};
use core::pin::Pin;
use core::task::Poll;
#[cfg(any(target_arch = "arm", all(feature = "bare-metal", not(test))))]
use sunshow_arch::Arch;
#[cfg(target_arch = "arm")]
use sunshow_arch::cortex_m::{nvic_enable_irq, system_reset};
use sunshow_arch::cortex_m::SysTickRegs;
use sunshow_arch::{CortexMArch, PrivilegeLevel};
use sunshow_hal::{HalError, SerialPort};
use sunshow_kernel::{
    AsyncChannel, AsyncSignal, ChannelRecvFuture, CrashRecord, FaultKind, KernelCell,
    KernelRuntime, Priority, SignalWaitFuture, TaskId, TaskWakeBinding, prepare_task_stack,
};
#[cfg(target_arch = "arm")]
use sunshow_kernel::{CriticalCell, cortex_m_idle_task};
use sunshow_stm32f4::{
    F4GpioInput, F4GpioOutput, F4Reset, F4Usart, GpioRegs, HSI_CLOCK_HZ, PullMode, RccRegs,
    UsartRegs,
};
use sunshow_subsys::{
    BootDiagnostics, LineEditOutcome, LineEditor, LogLevel, ShellCommand, TaskWatchdog,
    dispatch_shell_line, write_boot_diagnostics, write_log, write_u32_dec,
};

pub const OS_VERSION: &str = env!("CARGO_PKG_VERSION");

/// STM32F4 の MMIO レジスタマップ（実機アドレスとテスト用模擬アドレスを注入可能）。
#[derive(Clone, Copy)]
pub struct F401MmioMap {
    pub rcc: *mut RccRegs,
    pub gpioa: *mut GpioRegs,
    pub gpioc: *mut GpioRegs,
    pub usart2: *mut UsartRegs,
    pub systick: *mut SysTickRegs,
}

impl F401MmioMap {
    pub const fn hardware() -> Self {
        Self {
            rcc: RccRegs::BASE_ADDR as *mut RccRegs,
            gpioa: GpioRegs::GPIOA_BASE as *mut GpioRegs,
            gpioc: (GpioRegs::GPIOA_BASE + 2 * GpioRegs::PORT_STRIDE) as *mut GpioRegs,
            usart2: UsartRegs::USART2_BASE as *mut UsartRegs,
            systick: SysTickRegs::BASE_ADDR as *mut SysTickRegs,
        }
    }
}

#[cfg_attr(target_arch = "arm", unsafe(link_section = ".uninit"))]
static mut PERSISTENT_CRASH: CrashRecord = CrashRecord::empty();

/// `sunshow-kernel` 標準の統合プリエンプティブ・カーネルランタイム。
static KERNEL: KernelCell<CortexMArch, { board::kernel_config::MAX_TASKS }> = KernelCell::new();
/// ボタン押下通知・周期モニタ通知・USART2 RX 割り込みのいずれでも `shell_task` を 0ms で起床させる統合 Waker。
static SHELL_WAKE: TaskWakeBinding<CortexMArch, { board::kernel_config::MAX_TASKS }> =
    TaskWakeBinding::new(&KERNEL);

static BUTTON_EVENTS: AsyncChannel<CortexMArch, u32, 4> = AsyncChannel::new();
static MONITOR_SIGNAL: AsyncSignal<CortexMArch, u32> = AsyncSignal::new();
static CONSOLE_RX_CH: AsyncChannel<CortexMArch, u8, 64> = AsyncChannel::new();

static mut CTRL_STACK: [u32; 192] = [0; 192];
static mut SHELL_STACK: [u32; 768] = [0; 768];
#[cfg(target_arch = "arm")]
static mut IDLE_STACK: [u32; 64] = [0; 64];

/// 緊急フェイルセーフ遮断：補助出力（PC6）を即座に安全側 Low へ落とし、`.uninit` にクラッシュ記録を保存する。
///
/// # Safety
/// `gpioc` は有効な `GpioRegs` を指していること。
pub unsafe fn emergency_failsafe_shutdown(
    gpioc: *mut GpioRegs,
    task_id: TaskId,
    fault: FaultKind,
    pc: u32,
) {
    // SAFETY: 呼び出し元が gpioc の妥当性を保証している。
    unsafe {
        emergency_failsafe_shutdown_record(gpioc, CrashRecord::new(task_id, fault, pc));
    }
}

/// 詳細な [`CrashRecord`]（`LR`・違反アドレス・`CFSR`・`CRC-32` 付き）を保持したまま緊急フェイルセーフ遮断を行う。
///
/// # Safety
/// `gpioc` は有効な `GpioRegs` を指していること。
pub unsafe fn emergency_failsafe_shutdown_record(gpioc: *mut GpioRegs, record: CrashRecord) {
    CortexMArch::disable_all_interrupts();
    // SAFETY: PC6 BSRR リセットと `.uninit` クラッシュ記録書き込み。
    unsafe {
        core::ptr::write_volatile(&raw mut (*gpioc).bsrr, 1u32 << (6 + 16));
        core::ptr::write_volatile(&raw mut PERSISTENT_CRASH, record);
    }
}

#[cfg(all(feature = "bare-metal", not(test)))]
#[panic_handler]
fn f401_panic_handler(_info: &core::panic::PanicInfo<'_>) -> ! {
    let culprit = KERNEL.active_task().unwrap_or(TaskId(u8::MAX));
    // SAFETY: 実機 GPIOC の PC6 を安全側 Low に遮断してシステムリセットを発行する。
    unsafe {
        emergency_failsafe_shutdown(
            F401MmioMap::hardware().gpioc,
            culprit,
            FaultKind::TaskPanic,
            0,
        );
        #[cfg(target_arch = "arm")]
        {
            system_reset()
        }
    }
    #[cfg(not(target_arch = "arm"))]
    loop {
        CortexMArch::wait_for_interrupt();
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum F401BootError {
    Hal(HalError),
    Arch(sunshow_arch::ArchError),
    Kernel(sunshow_kernel::KernelError),
    Watchdog(sunshow_subsys::WatchdogError),
}

/// Composition Root で組み立てられた NUCLEO-F4 システムコンテナ。
pub struct NucleoF401System {
    pub usecase: DemoControlUseCase,
    pub boot: BootDiagnostics,
    pub button_adapter: ActiveLowButtonAdapter<F4GpioInput<'C', 13>>,
    pub indicator_adapter: HalIndicatorAdapter<F4GpioOutput<'A', 5>, F4GpioOutput<'C', 6>>,
    pub console: F4Usart<'A', 2, 'A', 3, 7>,
    pub runtime: KernelRuntime<{ board::kernel_config::MAX_TASKS }>,
    pub watchdog: TaskWatchdog<{ board::kernel_config::MAX_TASKS }>,
    pub ctrl_task: TaskId,
    pub shell_task: TaskId,
    line_editor: LineEditor<64>,
    btn_fut: ChannelRecvFuture<'static, CortexMArch, u32, 4>,
    mon_fut: SignalWaitFuture<'static, CortexMArch, u32>,
}

fn host_stub_task() -> ! {
    loop {
        core::hint::spin_loop();
    }
}

/// STM32F4 の RCC / GPIO / USART2 / SysTick ペリフェラルを初期化する共通ハードウェアセットアップ。
///
/// # Safety
/// `mmio` 内のレジスタポインタ群は有効なアドレスを指していること。
unsafe fn init_f4_peripherals(
    mmio: F401MmioMap,
    res: board::BoardResources,
) -> Result<
    (
        ActiveLowButtonAdapter<F4GpioInput<'C', 13>>,
        HalIndicatorAdapter<F4GpioOutput<'A', 5>, F4GpioOutput<'C', 6>>,
        F4Usart<'A', 2, 'A', 3, 7>,
    ),
    F401BootError,
> {
    // SAFETY: 呼び出し元が mmio ポインタ群の妥当性を保証している。
    unsafe {
        RccRegs::enable_gpio_port(mmio.rcc, 'A').map_err(F401BootError::Hal)?;
        RccRegs::enable_gpio_port(mmio.rcc, 'C').map_err(F401BootError::Hal)?;
        RccRegs::enable_usart(mmio.rcc, res.uart.console.peripheral)
            .map_err(F401BootError::Hal)?;

        let led = F4GpioOutput::new_at(mmio.gpioa, res.gpio.user_led, true)
            .map_err(F401BootError::Hal)?;
        let aux = F4GpioOutput::new_at(mmio.gpioc, res.gpio.aux_out, false)
            .map_err(F401BootError::Hal)?;
        let button = F4GpioInput::new_at(mmio.gpioc, res.gpio.user_button, PullMode::PullUp)
            .map_err(F401BootError::Hal)?;
        let console = F4Usart::new_at(
            mmio.usart2,
            mmio.gpioa,
            mmio.gpioa,
            res.uart.console.tx,
            res.uart.console.rx,
            HSI_CLOCK_HZ,
            res.uart.console.baudrate,
            100_000,
        )
        .map_err(F401BootError::Hal)?;

        SysTickRegs::init_at(mmio.systick, HSI_CLOCK_HZ, board::kernel_config::TICK_HZ)
            .map_err(F401BootError::Arch)?;

        Ok((
            ActiveLowButtonAdapter { pin: button },
            HalIndicatorAdapter { led, aux },
            console,
        ))
    }
}

impl NucleoF401System {
    /// すべての具象ドライバとカーネルランタイムを初期化し、Adapter で包んで Use Case へ注入する。
    ///
    /// # Safety
    /// `mmio` 内のレジスタポインタ群は有効なアドレスを指していること。
    pub unsafe fn assemble(
        mmio: F401MmioMap,
        res: board::BoardResources,
        ctrl_stack: &mut [u32],
        shell_stack: &mut [u32],
        prior_crash: Option<CrashRecord>,
    ) -> Result<Self, F401BootError> {
        // SAFETY: 呼び出し元が mmio ポインタ群の妥当性を保証している。
        let (button_adapter, indicator_adapter, mut console) =
            unsafe { init_f4_peripherals(mmio, res)? };

        let ctrl_sp = prepare_task_stack(ctrl_stack, host_stub_task).map_err(F401BootError::Arch)?;
        let shell_sp =
            prepare_task_stack(shell_stack, host_stub_task).map_err(F401BootError::Arch)?;

        let mut runtime = KernelRuntime::new();
        let ctrl_task = runtime
            .spawn_task(Priority(1), PrivilegeLevel::Privileged, ctrl_sp)
            .map_err(F401BootError::Kernel)?;
        let shell_task = runtime
            .spawn_task(Priority(2), PrivilegeLevel::Privileged, shell_sp)
            .map_err(F401BootError::Kernel)?;

        let mut watchdog = TaskWatchdog::new();
        watchdog
            .register(ctrl_task, 1000, 0)
            .map_err(F401BootError::Watchdog)?;
        watchdog
            .register(shell_task, 2000, 0)
            .map_err(F401BootError::Watchdog)?;

        KERNEL.reset();
        while BUTTON_EVENTS.try_recv().is_ok() {}
        let _ = MONITOR_SIGNAL.try_take();
        while CONSOLE_RX_CH.try_recv().is_ok() {}
        SHELL_WAKE.bind_task(shell_task);

        // SAFETY: 呼び出し元が mmio ポインタ群の妥当性を保証している。`BootDiagnostics::capture` は `RCC_CSR` のみ読み書きし、`aircr` へはアクセスしない。
        let mut reset = unsafe { F4Reset::from_raw(mmio.rcc, F4Reset::SCB_AIRCR_ADDR as *mut u32) };
        let boot = BootDiagnostics::capture(&mut reset, prior_crash);

        let line_editor = LineEditor::new();
        let _ = write_log(
            &mut console,
            LogLevel::Info,
            "boot",
            "sunshow-rtos STM32F4 preemptive kernel ready (press B1 to cycle LD2 mode)",
        );
        let _ = write_boot_diagnostics(&mut console, &boot);
        let _ = line_editor.print_prompt(&mut console);

        Ok(Self {
            // 通常点滅 500ms, 高速点滅 100ms, 物理スイッチデバウンス 25ms
            usecase: DemoControlUseCase::new(500, 100, 25, prior_crash),
            boot,
            button_adapter,
            indicator_adapter,
            console,
            runtime,
            watchdog,
            ctrl_task,
            shell_task,
            line_editor,
            btn_fut: BUTTON_EVENTS.recv(),
            mon_fut: MONITOR_SIGNAL.wait(),
        })
    }

    /// 注入されたコンテキストを通じて 1 行のシェルコマンドを実行する（グローバル変数不使用）。
    pub fn execute_shell_line(
        &mut self,
        line: &str,
        io: &mut dyn SerialPort,
    ) -> Result<(), HalError> {
        dispatch_shell_command(&mut self.usecase, self.boot, line, io)
    }

    /// 1 ティック分の統合カーネルランタイム模擬ステップ（ホスト単体テスト用）。
    pub fn poll_tick(&mut self) -> Result<(), HalError> {
        let _ = self.runtime.on_tick();
        let now = self.runtime.now_ticks();

        let btn_channel = ChannelEventSinkAdapter {
            channel: &BUTTON_EVENTS,
        };
        let mon_signal = SignalMonitorAdapter {
            signal: &MONITOR_SIGNAL,
        };

        // 1. 高優先度制御タスク (Priority 1): 1ms 実時間デバウンス＆GPIO 出力駆動
        if self.runtime.on_pendsv(0).map(|d| d.id) == Some(self.ctrl_task) {
            self.usecase.step(
                now,
                &self.button_adapter,
                &mut self.indicator_adapter,
                &btn_channel,
                &mon_signal,
            )?;
            let _ = self.watchdog.feed(self.ctrl_task, now);
            let _ = self.runtime.scheduler_mut().sleep_task(self.ctrl_task, 1);
        }

        // 2. 低優先度 I/O タスク (Priority 2): 単一スタック相乗りの 2 並列 async/await ＋ 対話シェル
        if self.runtime.on_pendsv(0).map(|d| d.id) == Some(self.shell_task) {
            loop {
                let Some((btn_poll, mon_poll)) = SHELL_WAKE.poll_pair_if_woken(
                    Pin::new(&mut self.btn_fut),
                    Pin::new(&mut self.mon_fut),
                ) else {
                    break;
                };
                let mut rearm_wakers = false;

                if let Poll::Ready(_press_tick) = btn_poll {
                    self.btn_fut = BUTTON_EVENTS.recv();
                    let new_mode = self.usecase.advance_led_mode_from_button();
                    self.indicator_adapter.apply_led(new_mode.entry_command())?;
                    write_button_mode_notice(
                        &mut self.console,
                        &self.line_editor,
                        new_mode,
                        self.usecase.button_press_count(),
                    );
                    rearm_wakers = true;
                }

                if let Poll::Ready(mon_tick) = mon_poll {
                    self.mon_fut = MONITOR_SIGNAL.wait();
                    write_bg_monitor_notice(
                        &mut self.console,
                        &self.line_editor,
                        mon_tick,
                        self.usecase.led_mode().as_str(),
                        self.usecase.button_press_count(),
                    );
                    rearm_wakers = true;
                }

                if rearm_wakers {
                    SHELL_WAKE.wake();
                } else {
                    break;
                }
            }

            self.drain_rx_inputs()?;
            let _ = self.watchdog.feed(self.shell_task, now);
        }

        Ok(())
    }

    /// 割り込みリングチャネル（`CONSOLE_RX_CH`）および UART レジスタから最大 32 バイト取り出して処理する。
    pub fn drain_rx_inputs(&mut self) -> Result<(), HalError> {
        drain_console_bytes(
            &mut self.usecase,
            self.boot,
            &mut self.line_editor,
            &mut self.console,
        )
    }
}

fn dispatch_shell_command(
    usecase: &mut DemoControlUseCase,
    boot: BootDiagnostics,
    line: &str,
    io: &mut dyn SerialPort,
) -> Result<(), HalError> {
    let cmds: [ShellCommand<ShellAdapterContext<'_, DemoControlUseCase>>; 7] =
        build_demo_commands();
    let mut ctx = ShellAdapterContext {
        usecase,
        boot,
        os_version: OS_VERSION,
        board_name: board::BOARD_NAME,
        mcu_name: board::MCU_NAME,
        flash_kb: board::FLASH_KB,
        ram_kb: board::RAM_KB,
    };
    dispatch_shell_line::<_, 7>(&cmds, &mut ctx, line, io)
}

fn drain_console_bytes(
    usecase: &mut DemoControlUseCase,
    boot: BootDiagnostics,
    editor: &mut LineEditor<64>,
    console: &mut F4Usart<'A', 2, 'A', 3, 7>,
) -> Result<(), HalError> {
    for _ in 0..32 {
        let next_byte = if let Ok(byte) = CONSOLE_RX_CH.try_recv() {
            Some(byte)
        } else if let Ok(Some(byte)) = console.read_byte() {
            Some(byte)
        } else {
            None
        };
        let Some(byte) = next_byte else {
            break;
        };

        if let LineEditOutcome::Submitted(len) = editor.feed_byte(byte, true, console)? {
            if let Some(line) = editor.take_submitted(len) {
                dispatch_shell_command(usecase, boot, line, console)?;
            }
            editor.print_prompt(console)?;
        }
    }
    Ok(())
}

fn write_button_mode_notice(
    console: &mut dyn SerialPort,
    editor: &LineEditor<64>,
    new_mode: crate::domain::LedPatternMode,
    presses: u32,
) {
    let _ = console.write_bytes(b"\r\n[INF] async-btn: LD2 mode -> ");
    let _ = console.write_bytes(new_mode.description().as_bytes());
    let _ = console.write_bytes(b" (press #");
    let _ = write_u32_dec(console, presses);
    let _ = console.write_bytes(b")\r\n");
    let _ = editor.reprint_prompt_and_input(console);
}

fn write_bg_monitor_notice(
    console: &mut dyn SerialPort,
    editor: &LineEditor<64>,
    mon_tick: u32,
    mode_str: &str,
    presses: u32,
) {
    let _ = console.write_bytes(b"\r\n[INF] async-bg: ticks=");
    let _ = write_u32_dec(console, mon_tick);
    let _ = console.write_bytes(b" mode=");
    let _ = console.write_bytes(mode_str.as_bytes());
    let _ = console.write_bytes(b" presses=");
    let _ = write_u32_dec(console, presses);
    let _ = console.write_bytes(b"\r\n");
    let _ = editor.reprint_prompt_and_input(console);
}

fn take_prior_crash() -> Option<CrashRecord> {
    // SAFETY: `.uninit` クラッシュスロットを CRC-32 検証付きで読み出し、同時にゼロクリアして次回通常起動への残留を防ぐ。
    unsafe { CrashRecord::take_from_uninit(&raw mut PERSISTENT_CRASH) }
}

// ============================================================================
// ARM Cortex-M4 実機プリエンプティブ実行タスク群 (`ctrl` / `shell+async` / `idle`)
// ============================================================================

#[cfg(target_arch = "arm")]
struct F4SharedState {
    usecase: DemoControlUseCase,
    boot: BootDiagnostics,
    watchdog: TaskWatchdog<{ board::kernel_config::MAX_TASKS }>,
    ctrl_task: TaskId,
    shell_task: TaskId,
}

#[cfg(target_arch = "arm")]
static F4_SHARED: CriticalCell<CortexMArch, Option<F4SharedState>> = CriticalCell::new(None);
#[cfg(target_arch = "arm")]
static mut F4_CTRL_IO: Option<(
    ActiveLowButtonAdapter<F4GpioInput<'C', 13>>,
    HalIndicatorAdapter<F4GpioOutput<'A', 5>, F4GpioOutput<'C', 6>>,
)> = None;
#[cfg(target_arch = "arm")]
static mut F4_CONSOLE_IO: Option<F4Usart<'A', 2, 'A', 3, 7>> = None;

/// 【Task 0: 高優先度リアルタイム制御タスク】（`Priority(1)`, `Privileged`）
/// 独立 PSP スタック上で 1 ms 周期起床し、低優先度 Shell の UART 出力中でもプリエンプトして
/// 物理スイッチデバウンスと GPIO 出力制御を 0 ジッタで実行する。
#[cfg(target_arch = "arm")]
fn arm_ctrl_task_entry() -> ! {
    let btn_channel = ChannelEventSinkAdapter {
        channel: &BUTTON_EVENTS,
    };
    let mon_signal = SignalMonitorAdapter {
        signal: &MONITOR_SIGNAL,
    };

    loop {
        let now = KERNEL.now_ticks();
        // SAFETY: `F4_CTRL_IO` は `arm_main` で初期化後、本タスク（`arm_ctrl_task_entry`）のみが専有する。
        if let Some((button, indicators)) = unsafe { (*(&raw mut F4_CTRL_IO)).as_mut() } {
            F4_SHARED.with(|slot| {
                if let Some(st) = slot.as_mut() {
                    let _ = st.usecase.step(
                        now,
                        button,
                        indicators,
                        &btn_channel,
                        &mon_signal,
                    );
                    let _ = st.watchdog.feed(st.ctrl_task, now);
                }
            });
        }
        KERNEL.sleep_current(1);
    }
}

/// 【Task 1: 単一スタック 2 並列 `async/await` ＆ Interactive Shell タスク】（`Priority(2)`, `Privileged`）
/// [`TaskWakeBinding`] により、ボタン押下通知・周期モニタ通知・USART2 受信割り込みのいずれでも 0ms で即時起床する。
#[cfg(target_arch = "arm")]
fn arm_shell_task_entry() -> ! {
    let mut btn_fut = BUTTON_EVENTS.recv();
    let mut mon_fut = MONITOR_SIGNAL.wait();
    let mut editor: LineEditor<64> = LineEditor::new();

    // SAFETY: `F4_CONSOLE_IO` は `arm_main` で初期化後、本タスクのみが専有する（RX ISR はレジスタから直接読み取る）。
    if let Some(console) = unsafe { (*(&raw mut F4_CONSOLE_IO)).as_mut() } {
        let _ = write_log(
            console,
            LogLevel::Info,
            "boot",
            "sunshow-rtos STM32F4 preemptive kernel ready (press B1 to cycle LD2 mode)",
        );
        let boot = F4_SHARED.with(|slot| slot.as_ref().map(|st| st.boot).unwrap_or(BootDiagnostics::EMPTY));
        let _ = write_boot_diagnostics(console, &boot);
        let _ = editor.print_prompt(console);
    }

    loop {
        while let Some((btn_poll, mon_poll)) = SHELL_WAKE.poll_pair_if_woken(
            Pin::new(&mut btn_fut),
            Pin::new(&mut mon_fut),
        ) {
            let mut rearm = false;

            if let Poll::Ready(_press_tick) = btn_poll {
                btn_fut = BUTTON_EVENTS.recv();
                let info = F4_SHARED.with(|slot| {
                    slot.as_mut().map(|st| {
                        let new_mode = st.usecase.advance_led_mode_from_button();
                        (new_mode, st.usecase.button_press_count())
                    })
                });
                if let Some((new_mode, presses)) = info
                    && let Some(console) = unsafe { (*(&raw mut F4_CONSOLE_IO)).as_mut() }
                {
                    write_button_mode_notice(console, &editor, new_mode, presses);
                }
                rearm = true;
            }

            if let Poll::Ready(mon_tick) = mon_poll {
                mon_fut = MONITOR_SIGNAL.wait();
                let info = F4_SHARED.with(|slot| {
                    slot.as_ref().map(|st| {
                        (
                            st.usecase.led_mode().as_str(),
                            st.usecase.button_press_count(),
                        )
                    })
                });
                if let Some((mode_str, presses)) = info
                    && let Some(console) = unsafe { (*(&raw mut F4_CONSOLE_IO)).as_mut() }
                {
                    write_bg_monitor_notice(console, &editor, mon_tick, mode_str, presses);
                }
                rearm = true;
            }

            if rearm {
                SHELL_WAKE.wake();
            } else {
                break;
            }
        }

        if let Some(console) = unsafe { (*(&raw mut F4_CONSOLE_IO)).as_mut() } {
            for _ in 0..32 {
                let next_byte = if let Ok(b) = CONSOLE_RX_CH.try_recv() {
                    Some(b)
                } else if let Ok(Some(b)) = console.read_byte() {
                    Some(b)
                } else {
                    None
                };
                let Some(byte) = next_byte else {
                    break;
                };
                if let Ok(LineEditOutcome::Submitted(len)) = editor.feed_byte(byte, true, console) {
                    if let Some(line) = editor.take_submitted(len) {
                        F4_SHARED.with(|slot| {
                            if let Some(st) = slot.as_mut() {
                                let _ = dispatch_shell_command(&mut st.usecase, st.boot, line, console);
                            }
                        });
                    }
                    let _ = editor.print_prompt(console);
                }
            }
        }

        let now = KERNEL.now_ticks();
        F4_SHARED.with(|slot| {
            if let Some(st) = slot.as_mut() {
                let _ = st.watchdog.feed(st.shell_task, now);
            }
        });

        // イベントが来れば 0ms で即時起床、なければ最大 100 ticks (100ms) で Watchdog 更新起床
        SHELL_WAKE.wait_until_woken(Some(100));
    }
}

#[cfg(target_arch = "arm")]
fn arm_main() -> ! {
    let Ok(res) = board::BoardResources::take() else {
        loop {
            CortexMArch::wait_for_interrupt();
        }
    };
    let prior_crash = take_prior_crash();
    // SAFETY: STM32F4 実機上で起動時に一度だけ RCC_CSR を排他取得してリセット要因を採取・クリアする。
    let mut reset = unsafe { F4Reset::from_hardware() };
    let boot = BootDiagnostics::capture(&mut reset, prior_crash);

    let Ok((button_adapter, indicator_adapter, mut console)) =
        (unsafe { init_f4_peripherals(F401MmioMap::hardware(), res) })
    else {
        loop {
            CortexMArch::wait_for_interrupt();
        }
    };

    let Ok(ctrl_sp) =
        (unsafe { prepare_task_stack(&mut *(&raw mut CTRL_STACK), arm_ctrl_task_entry) })
    else {
        loop {
            CortexMArch::wait_for_interrupt();
        }
    };
    let Ok(shell_sp) =
        (unsafe { prepare_task_stack(&mut *(&raw mut SHELL_STACK), arm_shell_task_entry) })
    else {
        loop {
            CortexMArch::wait_for_interrupt();
        }
    };
    let Ok(idle_sp) =
        (unsafe { prepare_task_stack(&mut *(&raw mut IDLE_STACK), cortex_m_idle_task) })
    else {
        loop {
            CortexMArch::wait_for_interrupt();
        }
    };

    KERNEL.reset();
    let Ok(ctrl_task) = KERNEL.spawn_task(Priority(1), PrivilegeLevel::Privileged, ctrl_sp) else {
        loop {
            CortexMArch::wait_for_interrupt();
        }
    };
    let Ok(shell_task) = KERNEL.spawn_task(Priority(2), PrivilegeLevel::Privileged, shell_sp)
    else {
        loop {
            CortexMArch::wait_for_interrupt();
        }
    };
    if KERNEL.spawn_idle_task(idle_sp).is_err() {
        loop {
            CortexMArch::wait_for_interrupt();
        }
    }
    SHELL_WAKE.bind_task(shell_task);

    let mut watchdog = TaskWatchdog::new();
    let _ = watchdog.register(ctrl_task, 1000, 0);
    let _ = watchdog.register(shell_task, 2000, 0);

    console.enable_rx_interrupt();
    unsafe {
        F4_CTRL_IO = Some((button_adapter, indicator_adapter));
        F4_CONSOLE_IO = Some(console);
    }
    F4_SHARED.with(|slot| {
        *slot = Some(F4SharedState {
            usecase: DemoControlUseCase::new(500, 100, 25, prior_crash),
            boot,
            watchdog,
            ctrl_task,
            shell_task,
        });
    });

    // SAFETY: USART2 初期化および CONSOLE_RX_CH / SHELL_WAKE 準備完了後に IRQ 38 を有効化する。
    unsafe {
        nvic_enable_irq(UsartRegs::USART2_IRQN);
    }

    KERNEL.start_first_task()
}

#[cfg(target_arch = "arm")]
fn arm_irq(irqn: u8) {
    if irqn == UsartRegs::USART2_IRQN
        && let Some(byte) =
            unsafe { F4Usart::<'A', 2, 'A', 3, 7>::read_byte_in_isr(F401MmioMap::hardware().usart2) }
    {
        let _ = CONSOLE_RX_CH.try_send(byte);
        SHELL_WAKE.wake();
    }
}

#[cfg(target_arch = "arm")]
fn on_fatal_kernel_fault(record: CrashRecord) -> ! {
    unsafe {
        emergency_failsafe_shutdown_record(F401MmioMap::hardware().gpioc, record);
        system_reset()
    }
}

sunshow_kernel::define_preemptive_kernel_boot!(
    kernel: KERNEL,
    on_main: arm_main,
    on_fatal_fault: on_fatal_kernel_fault,
    on_irq: arm_irq,
);

/// フットプリント計測用エントリポイント。
#[unsafe(no_mangle)]
pub extern "C" fn sunshow_f401re_firmware_entry() -> u32 {
    let Ok(res) = board::BoardResources::take() else {
        return 1;
    };
    let mut sys = unsafe {
        match NucleoF401System::assemble(
            F401MmioMap::hardware(),
            res,
            &mut *(&raw mut CTRL_STACK),
            &mut *(&raw mut SHELL_STACK),
            take_prior_crash(),
        ) {
            Ok(s) => s,
            Err(_) => return 2,
        }
    };
    if sys.poll_tick().is_err() {
        return 3;
    }
    sys.usecase.current_ticks()
}
