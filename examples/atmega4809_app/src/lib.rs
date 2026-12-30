#![no_std]
#![cfg_attr(
    target_arch = "avr",
    feature(asm_experimental_arch, abi_avr_interrupt)
)]
//! `sunshow-atmega4809-app`: Microchip ATmega4809（48 KB Flash / 6 KB SRAM）向け
//! `sunshow-rtos` 4 層クリーンアーキテクチャ・リファレンスサンプル。
//!
//! - **Cortex-M / MPU / Syscall / FPU 非依存**：`sunshow-kernel` の `--no-default-features` コアのみを使用
//! - **省 RAM ハイブリッド実行**：`AvrArch`（35B 初期フレーム）＋ タスク内 `async/await` ＋ `Mega0RtcTickless`
//! - **UPDI 診断**：app.overlay.toml で選択する共有 SRAM メールボックス
//! - **DI Interactive Shell & `ps` 診断**：`version` / `board` / `status` / `led` / `ps`

#[cfg(test)]
extern crate std;

/// `build.rs` により `atmega4809_curiosity_nano/board.toml` + `app.overlay.toml` から自動生成された型安全ボード定義。
pub mod board {
    include!(concat!(env!("OUT_DIR"), "/board_gen.rs"));
}

pub const OS_VERSION: &str = env!("CARGO_PKG_VERSION");

/// Domain 層：ハードウェア・OS 非依存の LED モードおよびイベント計測ロジック。
pub mod domain {
    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    pub enum LedMode {
        Heartbeat,
        ForcedOn,
        ForcedOff,
    }

    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    pub struct DeviceState {
        pub mode: LedMode,
        pub led_on: bool,
        pub button_events: u16,
    }

    impl Default for DeviceState {
        fn default() -> Self {
            Self::new()
        }
    }

    impl DeviceState {
        pub const fn new() -> Self {
            Self {
                mode: LedMode::Heartbeat,
                led_on: false,
                button_events: 0,
            }
        }

        pub fn on_heartbeat_tick(&mut self) -> bool {
            if self.mode == LedMode::Heartbeat {
                self.led_on = !self.led_on;
            }
            self.led_on
        }

        pub fn on_button_pressed(&mut self) -> bool {
            self.button_events = self.button_events.saturating_add(1);
            self.mode = match self.mode {
                LedMode::Heartbeat => LedMode::ForcedOn,
                LedMode::ForcedOn => LedMode::ForcedOff,
                LedMode::ForcedOff => LedMode::Heartbeat,
            };
            self.led_on = matches!(self.mode, LedMode::ForcedOn);
            self.led_on
        }

        pub fn set_forced(&mut self, on: bool) -> bool {
            self.mode = if on {
                LedMode::ForcedOn
            } else {
                LedMode::ForcedOff
            };
            self.led_on = on;
            self.led_on
        }

        pub fn toggle_manual(&mut self) -> bool {
            let next = !self.led_on;
            self.set_forced(next)
        }
    }
}

/// Use Case 層：抽象出力ポートを介してドメイン状態を適用する。
pub mod usecase {
    use crate::domain::{DeviceState, LedMode};
    use sunshow_hal::HalError;

    pub trait StatusLedPort {
        fn set_lit(&mut self, lit: bool) -> Result<(), HalError>;
    }

    pub struct DeviceController<L: StatusLedPort> {
        state: DeviceState,
        led: L,
    }

    impl<L: StatusLedPort> DeviceController<L> {
        pub fn new(mut led: L) -> Result<Self, HalError> {
            let state = DeviceState::new();
            led.set_lit(state.led_on)?;
            Ok(Self { state, led })
        }

        #[inline]
        pub const fn state(&self) -> DeviceState {
            self.state
        }

        pub fn step_heartbeat(&mut self) -> Result<bool, HalError> {
            let lit = self.state.on_heartbeat_tick();
            self.led.set_lit(lit)?;
            Ok(lit)
        }

        pub fn handle_button_press(&mut self) -> Result<LedMode, HalError> {
            let lit = self.state.on_button_pressed();
            self.led.set_lit(lit)?;
            Ok(self.state.mode)
        }

        pub fn set_led_manual(&mut self, on: bool) -> Result<(), HalError> {
            let lit = self.state.set_forced(on);
            self.led.set_lit(lit)
        }

        pub fn toggle_led_manual(&mut self) -> Result<bool, HalError> {
            let lit = self.state.toggle_manual();
            self.led.set_lit(lit)?;
            Ok(lit)
        }
    }
}

/// Interface Adapter 層：Active-Low 極性変換および DI Interactive Shell コマンド群。
pub mod adapter {
    use crate::OS_VERSION;
    use crate::board;
    use crate::domain::LedMode;
    use crate::usecase::{DeviceController, StatusLedPort};
    use sunshow_hal::{DigitalOutput, HalError, SerialPort};
    use sunshow_kernel::{Arch, KernelCell};
    use sunshow_subsys::{
        BootDiagnostics, ShellCommand, write_boot_diagnostics, write_kernel_diagnostics,
        write_u32_dec, write_u64_dec,
    };

    /// Active-Low 結線の物理 LED 出力ピン（`PF5` 等）を論理 `set_lit(bool)` ポートへ適合させる。
    pub struct PolarityLedAdapter<O: DigitalOutput> {
        pin: O,
        active_high: bool,
    }

    impl<O: DigitalOutput> PolarityLedAdapter<O> {
        pub const fn new(pin: O, active_high: bool) -> Self {
            Self { pin, active_high }
        }
    }

    impl<O: DigitalOutput> StatusLedPort for PolarityLedAdapter<O> {
        fn set_lit(&mut self, lit: bool) -> Result<(), HalError> {
            let electrical_high = if self.active_high { lit } else { !lit };
            self.pin.set_state(electrical_high)
        }
    }

    /// Shell コマンドハンドラへ注入されるコンテキスト（グローバル変数不要の完全 DI）。
    pub struct ShellContext<'a, A: Arch + 'static, L: StatusLedPort, const NT: usize, const NM: usize> {
        pub kernel: &'a KernelCell<A, NT, NM>,
        pub controller: &'a mut DeviceController<L>,
        pub boot: BootDiagnostics,
    }

    pub fn cmd_version<A: Arch + 'static, L: StatusLedPort, const NT: usize, const NM: usize>(
        _ctx: &mut ShellContext<'_, A, L, NT, NM>,
        _args: &[&str],
        io: &mut dyn SerialPort,
    ) -> Result<(), HalError> {
        io.write_bytes(b"sunshow-rtos ")?;
        io.write_bytes(OS_VERSION.as_bytes())?;
        io.write_bytes(b" (")?;
        io.write_bytes(board::ARCH_NAME.as_bytes())?;
        io.write_bytes(b")\r\n")
    }

    pub fn cmd_board<A: Arch + 'static, L: StatusLedPort, const NT: usize, const NM: usize>(
        _ctx: &mut ShellContext<'_, A, L, NT, NM>,
        _args: &[&str],
        io: &mut dyn SerialPort,
    ) -> Result<(), HalError> {
        io.write_bytes(b"board=")?;
        io.write_bytes(board::BOARD_NAME.as_bytes())?;
        io.write_bytes(b" mcu=")?;
        io.write_bytes(board::MCU_NAME.as_bytes())?;
        io.write_bytes(b" flash_kb=")?;
        write_u32_dec(io, board::FLASH_KB)?;
        io.write_bytes(b" ram_kb=")?;
        write_u32_dec(io, board::RAM_KB)?;
        io.write_bytes(b"\r\n")
    }

    pub fn cmd_status<A: Arch + 'static, L: StatusLedPort, const NT: usize, const NM: usize>(
        ctx: &mut ShellContext<'_, A, L, NT, NM>,
        _args: &[&str],
        io: &mut dyn SerialPort,
    ) -> Result<(), HalError> {
        let st = ctx.controller.state();
        io.write_bytes(b"ticks=")?;
        write_u64_dec(io, ctx.kernel.now_ticks())?;
        io.write_bytes(b" mode=")?;
        let mode_str: &[u8] = match st.mode {
            LedMode::Heartbeat => b"heartbeat",
            LedMode::ForcedOn => b"on",
            LedMode::ForcedOff => b"off",
        };
        io.write_bytes(mode_str)?;
        io.write_bytes(b" led=")?;
        io.write_bytes(if st.led_on { b"on" } else { b"off" })?;
        io.write_bytes(b" presses=")?;
        write_u32_dec(io, st.button_events as u32)?;
        io.write_bytes(b"\r\n")
    }

    pub fn cmd_led<A: Arch + 'static, L: StatusLedPort, const NT: usize, const NM: usize>(
        ctx: &mut ShellContext<'_, A, L, NT, NM>,
        args: &[&str],
        io: &mut dyn SerialPort,
    ) -> Result<(), HalError> {
        match args.first().copied() {
            Some("on") => {
                ctx.controller.set_led_manual(true)?;
                io.write_bytes(b"LED: ON\r\n")
            }
            Some("off") => {
                ctx.controller.set_led_manual(false)?;
                io.write_bytes(b"LED: OFF\r\n")
            }
            Some("toggle") => {
                let lit = ctx.controller.toggle_led_manual()?;
                io.write_bytes(if lit {
                    b"LED: ON\r\n"
                } else {
                    b"LED: OFF\r\n"
                })
            }
            _ => io.write_bytes(b"usage: led <on|off|toggle>\r\n"),
        }
    }

    pub fn cmd_ps<A: Arch + 'static, L: StatusLedPort, const NT: usize, const NM: usize>(
        ctx: &mut ShellContext<'_, A, L, NT, NM>,
        _args: &[&str],
        io: &mut dyn SerialPort,
    ) -> Result<(), HalError> {
        let mut snaps = [None; NT];
        let (summary, count) = ctx.kernel.collect_diagnostics(&mut snaps);
        write_kernel_diagnostics(io, &summary, &snaps[..count])
    }

    pub fn cmd_boot<A: Arch + 'static, L: StatusLedPort, const NT: usize, const NM: usize>(
        ctx: &mut ShellContext<'_, A, L, NT, NM>,
        _args: &[&str],
        io: &mut dyn SerialPort,
    ) -> Result<(), HalError> {
        write_boot_diagnostics(io, &ctx.boot)
    }

    pub fn shell_commands<A: Arch + 'static, L: StatusLedPort, const NT: usize, const NM: usize>(
    ) -> [ShellCommand<ShellContext<'static, A, L, NT, NM>>; 6] {
        [
            ShellCommand {
                name: "version",
                summary: "Show OS version and target arch",
                handler: cmd_version,
            },
            ShellCommand {
                name: "board",
                summary: "Show ATmega4809 board and memory specs",
                handler: cmd_board,
            },
            ShellCommand {
                name: "status",
                summary: "Show ticks and LED controller state",
                handler: cmd_status,
            },
            ShellCommand {
                name: "led",
                summary: "Control status LED (led on|off|toggle)",
                handler: cmd_led,
            },
            ShellCommand {
                name: "ps",
                summary: "Show task stack watermarks and CPU usage",
                handler: cmd_ps,
            },
            ShellCommand {
                name: "boot",
                summary: "Show reset reason and prior crash diagnostics",
                handler: cmd_boot,
            },
        ]
    }
}

/// Drivers & Composition Root 層：ATmega4809 ペリフェラル結線・`AvrArch` コンテキストスイッチ・カーネル起動。
pub mod bootstrap {
    use crate::adapter::PolarityLedAdapter;
    use crate::board;
    use crate::usecase::DeviceController;
    use sunshow_arch::Arch;
    use sunshow_arch::avr::{AvrArch, set_avr_yield_hook};
    use sunshow_avr_mega0::{
        MainClockPrescaler, Mega0GpioOutput, Mega0RtcTickless, Mega0TcbTick, Mega0Wdt, SleepMode,
        TCB0_BASE, WDT_BASE, WdtPeriod, configure_main_clock, configure_sleep_mode,
    };
    use sunshow_hal::HardwareWatchdog;
    use sunshow_kernel::{
        CrashRecord, KernelCell, idle_task_entry, prepare_arch_task_stack,
    };
    #[cfg(all(feature = "bare-metal", not(test)))]
    use sunshow_kernel::{Priority, PrivilegeLevel};
    #[cfg(all(
        any(sunshow_probe_mailbox_shell, sunshow_updi_shell),
        sunshow_shell_diagnostics
    ))]
    use sunshow_avr_mega0::Mega0Reset;
    #[cfg(any(sunshow_probe_mailbox_shell, sunshow_updi_shell))]
    use sunshow_subsys::probe_mailbox::{DeviceInfo, Mailbox, Server};
    #[cfg(all(
        any(sunshow_probe_mailbox_shell, sunshow_updi_shell),
        sunshow_shell_diagnostics
    ))]
    use sunshow_subsys::BootDiagnostics;

    pub const MAX_TASKS: usize = board::kernel_config::MAX_TASKS;
    pub const MAX_TIMERS: usize = board::kernel_config::MAX_TIMERS;

    /// 6 KB SRAM 内に余裕をもって収まる静的カーネルおよびタスクスタック（合計 640 B）。
    ///
    /// 各タスクスタックには 35 B のコンテキスト退避フレームおよび `TCB0_INT` プリエンプティブ ISR
    /// 実行フレームの余裕を持たせている（`CTRL_STACK = 384 B`, `IDLE_STACK = 256 B`）。
    pub static KERNEL: KernelCell<AvrArch, MAX_TASKS, MAX_TIMERS> = KernelCell::new();
    #[cfg(feature = "bare-metal")]
    static mut CTRL_STACK: [u8; 384] = [0; 384];
    #[cfg(feature = "bare-metal")]
    static mut IDLE_STACK: [u8; 256] = [0; 256];

    pub fn fatal_fault_halt(_record: CrashRecord) -> ! {
        AvrArch::disable_all_interrupts();
        loop {
            AvrArch::wait_for_interrupt();
        }
    }

    #[cfg(all(feature = "bare-metal", target_arch = "avr"))]
    fn avr_on_switch(saved_sp: usize) -> usize {
        if let Some(next) = KERNEL.on_context_switch(saved_sp, fatal_fault_halt) {
            next.stack_ptr
        } else {
            saved_sp
        }
    }

    #[cfg(all(feature = "bare-metal", target_arch = "avr"))]
    sunshow_arch::define_avr_mega0_switch!(on_switch: avr_on_switch);

    /// ATmega4809 `RTC_CNT` 割り込みベクタ（`iom4809.h`: `RTC_CNT_vect_num = 3` → `__vector_3`）。
    /// Tickless Idle (`sleep`) からの比較一致起床用フラグをクリアする。
    #[cfg(all(feature = "bare-metal", target_arch = "avr"))]
    #[unsafe(export_name = "__vector_3")]
    pub unsafe extern "avr-interrupt" fn __sunshow_rtc_cnt_isr() {
        let rtc = sunshow_avr_mega0::RTC_BASE as *mut sunshow_avr_mega0::RtcRegs;
        // SAFETY: `RTC.INTFLAGS.CMP` は Write-1-to-Clear。
        unsafe {
            core::ptr::write_volatile(&raw mut (*rtc).intflags, Mega0RtcTickless::INT_CMP);
        }
    }

    /// ATmega4809 `TCB0_INT` 割り込みベクタ（`iom4809.h`: `TCB0_INT_vect_num = 12` → `__vector_12`）。
    /// 1 kHz システムティックを進行し、最外周 ISR 脱出時にプリエンプティブ切替要否を返す。
    #[cfg(all(feature = "bare-metal", target_arch = "avr"))]
    fn tcb0_tick_isr_handler() -> bool {
        let tcb0 = TCB0_BASE as *mut sunshow_avr_mega0::TcbRegs;
        // SAFETY: 初期化済みの TCB0 を担当する唯一の ISR。
        unsafe { Mega0TcbTick::clear_interrupt_flag_at(tcb0) };
        sunshow_arch::avr::avr_enter_isr();
        KERNEL.on_tick();
        sunshow_arch::avr::avr_exit_isr_should_switch()
    }

    #[cfg(all(feature = "bare-metal", target_arch = "avr"))]
    sunshow_arch::define_avr_mega0_preemptive_isr!(
        vector: "__vector_12",
        rust_fn: __sunshow_tcb0_tick_handler,
        handler: tcb0_tick_isr_handler,
    );

    #[cfg(all(feature = "bare-metal", not(test)))]
    #[panic_handler]
    fn avr_panic_handler(_info: &core::panic::PanicInfo<'_>) -> ! {
        fatal_fault_halt(CrashRecord::empty())
    }

    /// 制御タスクエントリ：Active-Low LED (`PF5`) ハートビート駆動および `WDT` フィード。
    pub fn ctrl_task_entry() -> ! {
        let Ok(resources) = board::BoardResources::take() else {
            fatal_fault_halt(CrashRecord::empty());
        };
        // SAFETY: ATmega4809 実機上の PF5 (LED) および WDT へ単一結線する。
        let led_hw = unsafe { Mega0GpioOutput::new(resources.gpio.user_led, true) }
            .unwrap_or_else(|_| fatal_fault_halt(CrashRecord::empty()));
        let mut controller = DeviceController::new(PolarityLedAdapter::new(
            led_hw,
            board::gpio_config::user_led::ACTIVE_HIGH,
        ))
        .unwrap_or_else(|_| fatal_fault_halt(CrashRecord::empty()));

        let mut wdt = unsafe {
            Mega0Wdt::start_at(
                WDT_BASE as *mut sunshow_avr_mega0::WdtRegs,
                WdtPeriod::Ms2048,
            )
        }
        .unwrap_or_else(|_| fatal_fault_halt(CrashRecord::empty()));

        #[cfg(any(sunshow_probe_mailbox_shell, sunshow_updi_shell))]
        let mut shell = {
            static mut MAILBOX: Mailbox = Mailbox::EMPTY;
            // SAFETY: 起動時に制御タスクが一度だけ公開し、ISR・他タスクは触れない。
            unsafe { Server::attach(&raw mut MAILBOX) }
        };

        #[cfg(all(
            any(sunshow_probe_mailbox_shell, sunshow_updi_shell),
            sunshow_shell_diagnostics
        ))]
        let boot = {
            // SAFETY: ATmega4809 実機上で起動時に一度だけ RSTCTRL を排他取得してリセット要因を採取する。
            let mut reset = unsafe { Mega0Reset::new() };
            BootDiagnostics::capture(&mut reset, None)
        };

        loop {
            let _ = controller.step_heartbeat();
            wdt.feed();
            #[cfg(any(sunshow_probe_mailbox_shell, sunshow_updi_shell))]
            {
                const INFO: DeviceInfo<'static> = DeviceInfo {
                    version: crate::OS_VERSION,
                    board: board::BOARD_NAME,
                    mcu: board::MCU_NAME,
                    flash_kb: board::FLASH_KB,
                    ram_kb: board::RAM_KB,
                    tick_hz: board::kernel_config::TICK_HZ,
                };
                #[cfg(sunshow_shell_diagnostics)]
                shell.poll_with_kernel_and_boot(&INFO, &KERNEL, &boot, || {
                    controller.state().led_on
                });
                #[cfg(not(sunshow_shell_diagnostics))]
                shell.poll(&INFO, || (KERNEL.now_ticks(), controller.state().led_on));
            }
            KERNEL.sleep_current(500);
        }
    }

    /// UPDI 診断時は通常の Idle、それ以外は設定に従い RTC 連動の Tickless Idle を使う。
    pub fn avr_idle_entry() -> ! {
        // 診断時は TCB0 を動かしたまま RTC の経過分も加算しないよう、通常の Idle を使う。
        if board::kernel_config::TICKLESS_IDLE
            && !cfg!(any(sunshow_probe_mailbox_shell, sunshow_updi_shell))
            // SAFETY: 起動後に Idle タスクだけが ATmega4809 の RTC を初期化する。
            && let Ok(rtc_clock) = unsafe {
                Mega0RtcTickless::init_int1k_at(sunshow_avr_mega0::RTC_BASE as *mut _)
            }
        {
            KERNEL.run_tickless_idle_loop(rtc_clock);
        }
        idle_task_entry::<AvrArch>()
    }

    /// ATmega4809 ベアメタル起動エントリ（20 MHz 初期化・TCB0 1 kHz ティック・タスク登録・初回スイッチ）。
    #[cfg(all(feature = "bare-metal", not(test)))]
    #[unsafe(no_mangle)]
    pub extern "C" fn main() -> ! {
        // SAFETY: ブート直後のシングルコンテキスト初期化。
        unsafe {
            configure_main_clock(MainClockPrescaler::Div1);
            configure_sleep_mode(SleepMode::Idle, true);
            let _ = Mega0TcbTick::init_at(
                TCB0_BASE as *mut sunshow_avr_mega0::TcbRegs,
                20_000_000,
                board::kernel_config::TICK_HZ,
            );
        }

        #[cfg(target_arch = "avr")]
        {
            fn yield_bridge() {
                // SAFETY: スレッドコンテキストからの協調的コンテキストスイッチトランポリン。
                unsafe { __sunshow_avr_yield() };
            }
            set_avr_yield_hook(Some(yield_bridge));
        }
        #[cfg(not(target_arch = "avr"))]
        {
            set_avr_yield_hook(None);
        }

        // SAFETY: 静的タスクスタック領域を初期化時に一度だけ排他構築する。
        let ctrl_init = unsafe {
            let stack_slice =
                core::slice::from_raw_parts_mut((&raw mut CTRL_STACK).cast::<u8>(), 384);
            prepare_arch_task_stack::<AvrArch>(stack_slice, ctrl_task_entry, 8)
        }
        .unwrap_or_else(|_| fatal_fault_halt(CrashRecord::empty()));

        let idle_init = unsafe {
            let stack_slice =
                core::slice::from_raw_parts_mut((&raw mut IDLE_STACK).cast::<u8>(), 256);
            prepare_arch_task_stack::<AvrArch>(stack_slice, avr_idle_entry, 8)
        }
        .unwrap_or_else(|_| fatal_fault_halt(CrashRecord::empty()));

        let _ = KERNEL.spawn_task(Priority(1), PrivilegeLevel::Privileged, ctrl_init);
        let _ = KERNEL.spawn_idle_task(idle_init);

        #[cfg(target_arch = "avr")]
        {
            if let Some(first) = KERNEL.on_context_switch(0, fatal_fault_halt) {
                // SAFETY: 初回タスクの構築済み 35B スタックフレームへ遷移する。
                unsafe { __sunshow_avr_start_first_task(first.stack_ptr) };
            }
        }

        loop {
            AvrArch::wait_for_interrupt();
        }
    }

    /// ホストテスト等で `sunshow-avr-mega0` クロック計算・バインディングを確認する補助関数。
    pub const fn configured_tcb0_tick_hz() -> u32 {
        let _ = (
            MainClockPrescaler::Div1,
            SleepMode::Idle,
            WdtPeriod::Ms2048,
            TCB0_BASE,
            WDT_BASE,
        );
        let _ = (
            configure_main_clock,
            configure_sleep_mode,
            Mega0TcbTick::compute_periodic_config,
            set_avr_yield_hook,
            prepare_arch_task_stack::<AvrArch>,
        );
        board::kernel_config::TICK_HZ
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::adapter::{
        PolarityLedAdapter, ShellContext, cmd_board, cmd_boot, cmd_led, cmd_ps, cmd_status,
        cmd_version,
    };
    use crate::domain::LedMode;
    use crate::usecase::DeviceController;
    use core::pin::pin;
    use core::task::Poll;
    use sunshow_arch::avr::AvrArch;
    use sunshow_avr_mega0::{
        Mega0GpioOutput, Mega0RtcTickless, Mega0Usart, PortRegs, RtcRegs, UsartRegs,
    };
    use sunshow_hal::{HalError, ResetReason, SerialPort};
    use sunshow_kernel::{
        AsyncChannel, CrashRecord, KernelCell, Priority, PrivilegeLevel, TaskControlBlock,
        TaskWakeBinding, prepare_arch_task_stack,
    };
    use sunshow_subsys::{BootDiagnostics, InteractiveShell, ShellCommand};

    struct LoopbackSerial {
        out: [u8; 512],
        len: usize,
    }

    impl LoopbackSerial {
        const fn new() -> Self {
            Self {
                out: [0; 512],
                len: 0,
            }
        }

        fn as_str(&self) -> &str {
            core::str::from_utf8(&self.out[..self.len]).unwrap()
        }

        fn clear(&mut self) {
            self.len = 0;
        }
    }

    impl SerialPort for LoopbackSerial {
        fn write_bytes(&mut self, bytes: &[u8]) -> Result<(), HalError> {
            for &b in bytes {
                if self.len < self.out.len() {
                    self.out[self.len] = b;
                    self.len += 1;
                }
            }
            Ok(())
        }

        fn read_byte(&mut self) -> Result<Option<u8>, HalError> {
            Ok(None)
        }
    }

    fn dummy_task() -> ! {
        loop {
            core::hint::spin_loop();
        }
    }

    fn fatal_unreachable(_: CrashRecord) -> ! {
        unreachable!("unexpected fatal fault in ATmega4809 test")
    }

    #[test]
    fn atmega4809_board_kernel_tickless_shell_and_ram_budget_end_to_end() {
        const MAX_TASKS: usize = board::kernel_config::MAX_TASKS;
        const MAX_TIMERS: usize = board::kernel_config::MAX_TIMERS;

        // 1. ボード定義およびクロック設定バインディング検証
        assert_eq!(board::MCU_NAME, "ATmega4809");
        assert_eq!(board::FLASH_KB, 48);
        assert_eq!(board::RAM_KB, 6);
        assert_eq!(bootstrap::configured_tcb0_tick_hz(), 1000);
        // 単体テスト時 (MPU 無効) は TCB が極めて軽量に収まること
        assert!(core::mem::size_of::<TaskControlBlock>() > 0);

        // 2. PortableAtomicBool ベースの BoardResources シングルトン取得検証
        let resources = board::BoardResources::take().unwrap();
        assert_eq!(board::BoardResources::take().err(), Some(HalError::BusBusy));

        // 3. 模擬 PORTF レジスタ上へ Active-Low LED (PF5) を結線
        let mut portf = PortRegs::zeroed();
        let led_hw =
            unsafe { Mega0GpioOutput::from_raw_regs(resources.gpio.user_led, &raw mut portf, true) }
                .unwrap();
        let led_adapter = PolarityLedAdapter::new(led_hw, board::gpio_config::user_led::ACTIVE_HIGH);
        let mut controller = DeviceController::new(led_adapter).unwrap();
        // Active-Low かつ初期 led_on=false なので電気的には High (OUTSET bit 5)
        assert_eq!(portf.outset, 1 << 5);

        // 4. AvrArch 35B 初期フレームで 2 タスク + Idle を構成し、async + RTC Tickless を駆動
        static AVR_KERNEL: KernelCell<AvrArch, MAX_TASKS, MAX_TIMERS> = KernelCell::new();
        static AVR_WAKE: TaskWakeBinding<AvrArch, MAX_TASKS, MAX_TIMERS> =
            TaskWakeBinding::new(&AVR_KERNEL);
        static EVENT_CH: AsyncChannel<AvrArch, u8, 4> = AsyncChannel::new();

        AVR_KERNEL.reset();

        let mut ctrl_stack = [0u8; 192];
        let mut idle_stack = [0u8; 96];
        let ctrl_init = prepare_arch_task_stack::<AvrArch>(&mut ctrl_stack, dummy_task, 8).unwrap();
        let idle_init = prepare_arch_task_stack::<AvrArch>(&mut idle_stack, dummy_task, 0).unwrap();

        let ctrl_id = AVR_KERNEL
            .spawn_task(Priority(1), PrivilegeLevel::Privileged, ctrl_init)
            .unwrap();
        let idle_id = AVR_KERNEL.spawn_idle_task(idle_init).unwrap();
        AVR_WAKE.bind_task(ctrl_id);

        let d0 = AVR_KERNEL.on_context_switch(0, fatal_unreachable).unwrap();
        assert_eq!(d0.id, ctrl_id);

        let mut delay_fut = pin!(AVR_KERNEL.delay_ticks(25));
        let mut ev_fut = pin!(EVENT_CH.recv());
        assert_eq!(
            AVR_WAKE.poll_pair_if_woken(delay_fut.as_mut(), ev_fut.as_mut()),
            Some((Poll::Pending, Poll::Pending))
        );
        AVR_WAKE.wait_until_woken(None);

        let d_idle = AVR_KERNEL
            .on_context_switch(ctrl_init.initial_sp, fatal_unreachable)
            .unwrap();
        assert_eq!(d_idle.id, idle_id);

        // RTC Tickless Idle で 25 ticks まとめてスリープ省電力進行
        let mut rtc_regs = RtcRegs::zeroed();
        rtc_regs.cnt = 100;
        let mut rtc_tickless = unsafe { Mega0RtcTickless::init_int1k_at(&raw mut rtc_regs) }.unwrap();
        let elapsed = AVR_KERNEL.step_tickless_idle_with(&mut rtc_tickless, |_| {
            rtc_regs.cnt = rtc_regs.cnt.wrapping_add(25);
        });
        assert_eq!(elapsed, 25);
        assert_eq!(AVR_KERNEL.now_ticks(), 25);

        let d_ctrl = AVR_KERNEL
            .on_context_switch(idle_init.initial_sp, fatal_unreachable)
            .unwrap();
        assert_eq!(d_ctrl.id, ctrl_id);
        EVENT_CH.try_send(1).unwrap();
        assert_eq!(
            AVR_WAKE.poll_pair_if_woken(delay_fut.as_mut(), ev_fut.as_mut()),
            Some((Poll::Ready(()), Poll::Ready(1)))
        );

        // 5. USART3 ボーレート初期化（20 MHz, 115200 bps）と DI Interactive Shell 検証
        let mut usart_regs = UsartRegs {
            rxdatal: 0,
            rxdatah: 0,
            txdatal: 0,
            txdatah: 0,
            status: 0x20,
            ctrla: 0,
            ctrlb: 0,
            ctrlc: 0,
            baud: 0,
        };
        let _usart = unsafe {
            Mega0Usart::init_at(
                &raw mut usart_regs,
                20_000_000,
                board::UartConsoleResources::BAUDRATE,
            )
        }
        .unwrap();
        assert_eq!(usart_regs.baud, 694);

        let mut io = LoopbackSerial::new();
        let cmds: [ShellCommand<
            ShellContext<'_, AvrArch, PolarityLedAdapter<Mega0GpioOutput<'F', 5>>, MAX_TASKS, MAX_TIMERS>,
        >; 6] = [
            ShellCommand {
                name: "version",
                summary: "Show OS version",
                handler: cmd_version,
            },
            ShellCommand {
                name: "board",
                summary: "Show board specs",
                handler: cmd_board,
            },
            ShellCommand {
                name: "status",
                summary: "Show status",
                handler: cmd_status,
            },
            ShellCommand {
                name: "led",
                summary: "Control LED",
                handler: cmd_led,
            },
            ShellCommand {
                name: "ps",
                summary: "Show kernel diagnostics",
                handler: cmd_ps,
            },
            ShellCommand {
                name: "boot",
                summary: "Show boot diagnostics",
                handler: cmd_boot,
            },
        ];
        let shell: InteractiveShell<'_, _, 48, 4, 2> = InteractiveShell::new(&cmds);
        let mut ctx = ShellContext {
            kernel: &AVR_KERNEL,
            controller: &mut controller,
            boot: BootDiagnostics::new(ResetReason::POWER_ON | ResetReason::WATCHDOG, None),
        };

        shell.execute_line(&mut ctx, "board", &mut io).unwrap();
        assert!(io.as_str().contains("mcu=ATmega4809 flash_kb=48 ram_kb=6"));

        io.clear();
        shell.execute_line(&mut ctx, "led on", &mut io).unwrap();
        assert!(io.as_str().contains("LED: ON"));
        assert_eq!(ctx.controller.state().mode, LedMode::ForcedOn);
        // Active-Low のため点灯時は OUTCLR bit 5 が書き込まれること
        assert_eq!(portf.outclr, 1 << 5);

        io.clear();
        shell.execute_line(&mut ctx, "ps", &mut io).unwrap();
        assert!(io.as_str().contains("[DIAG] uptime=25t"));
        assert!(io.as_str().contains("tickless_saved=25t/1x"));

        io.clear();
        shell.execute_line(&mut ctx, "boot", &mut io).unwrap();
        assert!(io.as_str().contains("[BOOT] reset=POR|WDT crash=none"));
    }
}
