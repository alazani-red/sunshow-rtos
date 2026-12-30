//! 【第3層: Interface Adapters】HAL トレイト・カーネル非同期プリミティブと Use Case 抽象ポートの変換、
//! およびコンテキスト注入（DI）を用いた Interactive Shell コマンドアダプタ。
//!
//! グローバル `static` 変数を一切持たず、STM32 固有レジスタにも依存しない。

use crate::domain::{LedPatternMode, OutputCommand};
use crate::usecase::{
    AsyncEventSourcePort, ButtonEventSinkPort, ButtonSensorPort, DemoControlPort,
    IndicatorOutputPort, PeriodicMonitorSinkPort,
};
use core::future::Future;
use sunshow_arch::Arch;
use sunshow_hal::{DigitalInput, DigitalOutput, HalError, SerialPort};
use sunshow_kernel::{AsyncChannel, AsyncSignal};
use sunshow_subsys::{
    BootDiagnostics, ShellCommand, str_eq, write_boot_diagnostics, write_u32_dec, write_u32_hex,
};

/// Active-Low 物理ボタン（押下時 Low）を論理的な `ButtonSensorPort` へ変換するアダプタ。
pub struct ActiveLowButtonAdapter<I: DigitalInput> {
    pub pin: I,
}

impl<I: DigitalInput> ButtonSensorPort for ActiveLowButtonAdapter<I> {
    type Error = HalError;

    #[inline]
    fn is_pressed(&self) -> Result<bool, HalError> {
        self.pin.is_low()
    }
}

/// 汎用 `DigitalOutput` ペアを `IndicatorOutputPort` へ適合させるアダプタ。
pub struct HalIndicatorAdapter<Led: DigitalOutput, Aux: DigitalOutput> {
    pub led: Led,
    pub aux: Aux,
}

impl<Led: DigitalOutput, Aux: DigitalOutput> IndicatorOutputPort for HalIndicatorAdapter<Led, Aux> {
    type Error = HalError;

    fn apply_led(&mut self, cmd: OutputCommand) -> Result<(), HalError> {
        match cmd {
            OutputCommand::SetHigh => self.led.set_high(),
            OutputCommand::SetLow => self.led.set_low(),
            OutputCommand::Toggle => self.led.toggle(),
        }
    }

    fn apply_aux(&mut self, high: bool) -> Result<(), HalError> {
        if high {
            self.aux.set_high()
        } else {
            self.aux.set_low()
        }
    }
}

/// カーネルの `AsyncChannel` を `ButtonEventSinkPort` および `AsyncEventSourcePort` へ適合させるアダプタ。
pub struct ChannelEventSinkAdapter<'a, A: Arch, const N: usize> {
    pub channel: &'a AsyncChannel<A, u32, N>,
}

impl<A: Arch, const N: usize> ButtonEventSinkPort for ChannelEventSinkAdapter<'_, A, N> {
    fn notify_pressed(&self, tick: u32) {
        let _ = self.channel.try_send(tick);
    }
}

impl<A: Arch, const N: usize> AsyncEventSourcePort<u32> for ChannelEventSinkAdapter<'_, A, N> {
    fn next_event(&self) -> impl Future<Output = u32> {
        self.channel.recv()
    }
}

/// カーネルの `AsyncSignal` を `PeriodicMonitorSinkPort` および `AsyncEventSourcePort` へ適合させるアダプタ。
pub struct SignalMonitorAdapter<'a, A: Arch> {
    pub signal: &'a AsyncSignal<A, u32>,
}

impl<A: Arch> PeriodicMonitorSinkPort for SignalMonitorAdapter<'_, A> {
    fn notify_periodic(&self, tick: u32) {
        self.signal.signal(tick);
    }
}

impl<A: Arch> AsyncEventSourcePort<u32> for SignalMonitorAdapter<'_, A> {
    fn next_event(&self) -> impl Future<Output = u32> {
        self.signal.wait()
    }
}

/// Shell コマンドアダプタへ注入するボード静的メタデータ＋ユースケース参照コンテキスト。
pub struct ShellAdapterContext<'a, U: DemoControlPort> {
    pub usecase: &'a mut U,
    pub boot: BootDiagnostics,
    pub os_version: &'static str,
    pub board_name: &'static str,
    pub mcu_name: &'static str,
    pub flash_kb: u32,
    pub ram_kb: u32,
}

fn cmd_version<U: DemoControlPort>(
    ctx: &mut ShellAdapterContext<'_, U>,
    _args: &[&str],
    io: &mut dyn SerialPort,
) -> Result<(), HalError> {
    io.write_bytes(b"sunshow-rtos ")?;
    io.write_bytes(ctx.os_version.as_bytes())?;
    io.write_bytes(b"\r\n")
}

fn cmd_board<U: DemoControlPort>(
    ctx: &mut ShellAdapterContext<'_, U>,
    _args: &[&str],
    io: &mut dyn SerialPort,
) -> Result<(), HalError> {
    io.write_bytes(b"board=")?;
    io.write_bytes(ctx.board_name.as_bytes())?;
    io.write_bytes(b" mcu=")?;
    io.write_bytes(ctx.mcu_name.as_bytes())?;
    io.write_bytes(b" flash_kb=")?;
    write_u32_dec(io, ctx.flash_kb)?;
    io.write_bytes(b" ram_kb=")?;
    write_u32_dec(io, ctx.ram_kb)?;
    io.write_bytes(b"\r\n")
}

fn cmd_status<U: DemoControlPort>(
    ctx: &mut ShellAdapterContext<'_, U>,
    _args: &[&str],
    io: &mut dyn SerialPort,
) -> Result<(), HalError> {
    io.write_bytes(b"ticks=")?;
    write_u32_dec(io, ctx.usecase.current_ticks())?;
    io.write_bytes(b" mode=")?;
    io.write_bytes(ctx.usecase.led_mode().as_str().as_bytes())?;
    io.write_bytes(b" presses=")?;
    write_u32_dec(io, ctx.usecase.button_press_count())?;
    io.write_bytes(b" bg=")?;
    if ctx.usecase.is_bg_monitor_enabled() {
        io.write_bytes(b"on")?;
    } else {
        io.write_bytes(b"off")?;
    }
    io.write_bytes(b" button=")?;
    if ctx.usecase.is_button_pressed() {
        io.write_bytes(b"pressed")?;
    } else {
        io.write_bytes(b"released")?;
    }
    if let Some(crash) = ctx.usecase.last_crash() {
        io.write_bytes(b" last_crash_pc=")?;
        write_u32_hex(io, crash.program_counter)?;
    } else {
        io.write_bytes(b" crash=none")?;
    }
    io.write_bytes(b"\r\n")
}

fn cmd_led<U: DemoControlPort>(
    ctx: &mut ShellAdapterContext<'_, U>,
    args: &[&str],
    io: &mut dyn SerialPort,
) -> Result<(), HalError> {
    match args.first().copied() {
        Some(sub) if str_eq(sub, "blink") || str_eq(sub, "heartbeat") => {
            ctx.usecase.set_led_mode(LedPatternMode::Heartbeat);
            io.write_bytes(b"LED: HEARTBEAT (500ms)\r\n")
        }
        Some(sub) if str_eq(sub, "fast") => {
            ctx.usecase.set_led_mode(LedPatternMode::FastBlink);
            io.write_bytes(b"LED: FAST-BLINK (100ms)\r\n")
        }
        Some(sub) if str_eq(sub, "on") => {
            ctx.usecase.set_led_mode(LedPatternMode::SolidOn);
            io.write_bytes(b"LED: SOLID-ON\r\n")
        }
        Some(sub) if str_eq(sub, "off") => {
            ctx.usecase.set_led_mode(LedPatternMode::Off);
            io.write_bytes(b"LED: OFF\r\n")
        }
        Some(sub) if str_eq(sub, "toggle") => {
            ctx.usecase.toggle_led_once();
            io.write_bytes(b"LED: TOGGLED\r\n")
        }
        _ => io.write_bytes(b"Usage: led <blink|fast|on|off|toggle>\r\n"),
    }
}

fn cmd_bg<U: DemoControlPort>(
    ctx: &mut ShellAdapterContext<'_, U>,
    args: &[&str],
    io: &mut dyn SerialPort,
) -> Result<(), HalError> {
    match args.first().copied() {
        Some(sub) if str_eq(sub, "on") => {
            ctx.usecase.set_bg_monitor(true);
            io.write_bytes(b"ASYNC-BG: ON (2000ms periodic task)\r\n")
        }
        Some(sub) if str_eq(sub, "off") => {
            ctx.usecase.set_bg_monitor(false);
            io.write_bytes(b"ASYNC-BG: OFF\r\n")
        }
        _ => io.write_bytes(b"Usage: bg <on|off>\r\n"),
    }
}

fn cmd_aux<U: DemoControlPort>(
    ctx: &mut ShellAdapterContext<'_, U>,
    args: &[&str],
    io: &mut dyn SerialPort,
) -> Result<(), HalError> {
    match args.first().copied() {
        Some(sub) if str_eq(sub, "on") => {
            ctx.usecase.request_aux(true);
            io.write_bytes(b"AUX: ON\r\n")
        }
        Some(sub) if str_eq(sub, "off") => {
            ctx.usecase.request_aux(false);
            io.write_bytes(b"AUX: OFF\r\n")
        }
        _ => io.write_bytes(b"Usage: aux <on|off>\r\n"),
    }
}

fn cmd_boot<U: DemoControlPort>(
    ctx: &mut ShellAdapterContext<'_, U>,
    _args: &[&str],
    io: &mut dyn SerialPort,
) -> Result<(), HalError> {
    write_boot_diagnostics(io, &ctx.boot)
}

/// 任意のライフタイム `'a` を持つ `ShellAdapterContext<'a, U>` に対してコマンドを実行するディスパッチャ構成。
pub fn build_demo_commands<'a, U: DemoControlPort>()
-> [ShellCommand<ShellAdapterContext<'a, U>>; 7] {
    [
        ShellCommand {
            name: "version",
            summary: "Show sunshow-rtos version",
            handler: cmd_version::<U>,
        },
        ShellCommand {
            name: "board",
            summary: "Show board and memory specs",
            handler: cmd_board::<U>,
        },
        ShellCommand {
            name: "status",
            summary: "Show ticks, LD2 mode, button presses, and crash status",
            handler: cmd_status::<U>,
        },
        ShellCommand {
            name: "led",
            summary: "Set LD2 mode (led blink|fast|on|off|toggle)",
            handler: cmd_led::<U>,
        },
        ShellCommand {
            name: "bg",
            summary: "Toggle 2s async background monitor (bg on|off)",
            handler: cmd_bg::<U>,
        },
        ShellCommand {
            name: "aux",
            summary: "Control auxiliary PC6 output (aux on|off)",
            handler: cmd_aux::<U>,
        },
        ShellCommand {
            name: "boot",
            summary: "Show reset reason and prior crash diagnostics",
            handler: cmd_boot::<U>,
        },
    ]
}
