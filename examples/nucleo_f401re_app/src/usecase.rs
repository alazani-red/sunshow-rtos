//! 【第2層: Use Cases & Ports】具象 MCU（STM32 等）や物理ピン番号を一切知らないアプリケーション進行層。
//!
//! 外部 I/O、非同期イベントチャネル、および UI（Shell 等）とは抽象ポート（Trait）のみを介して連携する。

use crate::domain::{ButtonDebouncer, LedPatternMode, OutputCommand, decide_led_action};
use core::future::Future;
use sunshow_kernel::CrashRecord;

/// 抽象 Output Port：LED および補助出力の論理操作インターフェース。
pub trait IndicatorOutputPort {
    type Error;
    fn apply_led(&mut self, cmd: OutputCommand) -> Result<(), Self::Error>;
    fn apply_aux(&mut self, high: bool) -> Result<(), Self::Error>;
}

/// 抽象 Input Port：ボタンの論理押下状態読み取りインターフェース（Active-Low 極性は Adapter が吸収）。
pub trait ButtonSensorPort {
    type Error;
    fn is_pressed(&self) -> Result<bool, Self::Error>;
}

/// 抽象 Output Port：確定したボタン押下イベントを非同期タスクへ送出するシンク。
pub trait ButtonEventSinkPort {
    fn notify_pressed(&self, tick: u32);
}

/// 抽象 Output Port：周期バックグラウンド非同期モニタへのティック通知シンク。
pub trait PeriodicMonitorSinkPort {
    fn notify_periodic(&self, tick: u32);
}

/// 抽象 Async Input Port：非同期タスクが次のイベントを `.await` で待機するための境界インターフェース。
pub trait AsyncEventSourcePort<T> {
    fn next_event(&self) -> impl Future<Output = T>;
}

/// 非同期イベントソースから次のイベントを `.await` で待ち受ける純粋ユースケースコルーチン。
pub async fn await_next_event<T, S: AsyncEventSourcePort<T>>(source: &S) -> T {
    source.next_event().await
}

/// 抽象 Input Port：CLI（Shell アダプタ）や非同期ワーカーからユースケースを操作・参照するための境界インターフェース。
pub trait DemoControlPort {
    fn set_led_mode(&mut self, mode: LedPatternMode);
    fn toggle_led_once(&mut self);
    fn advance_led_mode_from_button(&mut self) -> LedPatternMode;
    fn led_mode(&self) -> LedPatternMode;
    fn button_press_count(&self) -> u32;
    fn set_bg_monitor(&mut self, enabled: bool);
    fn is_bg_monitor_enabled(&self) -> bool;
    fn request_aux(&mut self, high: bool);
    fn current_ticks(&self) -> u32;
    fn is_button_pressed(&self) -> bool;
    fn last_crash(&self) -> Option<CrashRecord>;
}

/// ハードウェア非依存の制御ユースケース本体。
pub struct DemoControlUseCase {
    button_debouncer: ButtonDebouncer,
    led_mode: LedPatternMode,
    pending_led: Option<OutputCommand>,
    pending_aux: Option<bool>,
    ticks_snapshot: u32,
    button_press_count: u32,
    heartbeat_period_ticks: u64,
    fast_blink_period_ticks: u64,
    bg_monitor_period_ticks: u64,
    bg_monitor_enabled: bool,
    last_crash: Option<CrashRecord>,
}

impl DemoControlUseCase {
    pub const fn new(
        heartbeat_period_ticks: u64,
        fast_blink_period_ticks: u64,
        debounce_ticks: u64,
        last_crash: Option<CrashRecord>,
    ) -> Self {
        Self {
            button_debouncer: ButtonDebouncer::new(debounce_ticks),
            led_mode: LedPatternMode::Heartbeat,
            pending_led: None,
            pending_aux: None,
            ticks_snapshot: 0,
            button_press_count: 0,
            heartbeat_period_ticks,
            fast_blink_period_ticks,
            bg_monitor_period_ticks: 2_000,
            bg_monitor_enabled: false,
            last_crash,
        }
    }

    /// 1 ティック分の制御ユースケースを抽象ポート越しに実行する。
    pub fn step<B, O, E, M, Err>(
        &mut self,
        now_ticks: u64,
        button: &B,
        outputs: &mut O,
        event_sink: &E,
        monitor_sink: &M,
    ) -> Result<(), Err>
    where
        B: ButtonSensorPort<Error = Err>,
        O: IndicatorOutputPort<Error = Err>,
        E: ButtonEventSinkPort,
        M: PeriodicMonitorSinkPort,
    {
        self.ticks_snapshot = now_ticks as u32;

        let pressed = button.is_pressed()?;
        if self.button_debouncer.observe(pressed, now_ticks) {
            event_sink.notify_pressed(self.ticks_snapshot);
        }

        if self.bg_monitor_enabled
            && self.bg_monitor_period_ticks > 0
            && now_ticks > 0
            && now_ticks.is_multiple_of(self.bg_monitor_period_ticks)
        {
            monitor_sink.notify_periodic(self.ticks_snapshot);
        }

        if let Some(led_cmd) = decide_led_action(
            self.pending_led.take(),
            self.led_mode,
            now_ticks,
            self.heartbeat_period_ticks,
            self.fast_blink_period_ticks,
        ) {
            outputs.apply_led(led_cmd)?;
        }

        if let Some(aux_high) = self.pending_aux.take() {
            outputs.apply_aux(aux_high)?;
        }

        Ok(())
    }
}

impl DemoControlPort for DemoControlUseCase {
    fn set_led_mode(&mut self, mode: LedPatternMode) {
        self.led_mode = mode;
        self.pending_led = Some(mode.entry_command());
    }

    fn toggle_led_once(&mut self) {
        // 手動トグル時は自動点滅と競合しないよう静的モードへ移行しつつ反転コマンドを発行
        self.led_mode = match self.led_mode {
            LedPatternMode::SolidOn => LedPatternMode::Off,
            LedPatternMode::Off => LedPatternMode::SolidOn,
            LedPatternMode::Heartbeat | LedPatternMode::FastBlink => LedPatternMode::SolidOn,
        };
        self.pending_led = Some(OutputCommand::Toggle);
    }

    fn advance_led_mode_from_button(&mut self) -> LedPatternMode {
        let next = self.led_mode.next_on_button();
        self.button_press_count = self.button_press_count.wrapping_add(1);
        self.set_led_mode(next);
        next
    }

    fn led_mode(&self) -> LedPatternMode {
        self.led_mode
    }

    fn button_press_count(&self) -> u32 {
        self.button_press_count
    }

    fn set_bg_monitor(&mut self, enabled: bool) {
        self.bg_monitor_enabled = enabled;
    }

    fn is_bg_monitor_enabled(&self) -> bool {
        self.bg_monitor_enabled
    }

    fn request_aux(&mut self, high: bool) {
        self.pending_aux = Some(high);
    }

    fn current_ticks(&self) -> u32 {
        self.ticks_snapshot
    }

    fn is_button_pressed(&self) -> bool {
        self.button_debouncer.is_active()
    }

    fn last_crash(&self) -> Option<CrashRecord> {
        self.last_crash
    }
}
