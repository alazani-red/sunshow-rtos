#![no_std]
//! `sunshow-nucleo-f401re-app`: クリーンアーキテクチャ 4 層構造で構成された
//! NUCLEO-F401RE / NUCLEO-F446RE 汎用評価ボード向けサンプルファームウェア。
//!
//! - `domain`: ハードウェア非依存の LD2 4モード遷移・両方向デバウンス・点滅規則
//! - `usecase`: 抽象ポートのみに依存する進行制御および非同期イベント待機コルーチン
//! - `adapter`: HAL トレイト極性変換・非同期チャネル適合・DI 型 Shell アダプタ
//! - `bootstrap`: STM32F4 具象ドライバ結線・複数 `async/await` 並列実行（Composition Root）

#[cfg(test)]
extern crate std;

pub mod board {
    include!(concat!(env!("OUT_DIR"), "/board_gen.rs"));
}

pub mod adapter;
pub mod bootstrap;
pub mod domain;
pub mod usecase;

#[cfg(test)]
mod tests {
    use crate::board;
    use crate::bootstrap::{F401MmioMap, NucleoF401System, emergency_failsafe_shutdown};
    use crate::domain::LedPatternMode;
    use crate::usecase::DemoControlPort;
    use std::vec::Vec;
    use sunshow_arch::cortex_m::SysTickRegs;
    use sunshow_hal::{HalError, ResetReason, SerialPort};
    use sunshow_kernel::{CrashRecord, FaultKind, TaskId};
    use sunshow_stm32f4::{F4Reset, GpioRegs, RccRegs, UsartRegs};

    struct CaptureSerial(Vec<u8>);
    impl SerialPort for CaptureSerial {
        fn write_bytes(&mut self, bytes: &[u8]) -> Result<(), HalError> {
            self.0.extend_from_slice(bytes);
            Ok(())
        }
        fn read_byte(&mut self) -> Result<Option<u8>, HalError> {
            Ok(None)
        }
    }

    #[test]
    fn nucleo_f401re_clean_architecture_async_button_modes_and_failsafe() {
        let mut rcc: RccRegs = unsafe { core::mem::zeroed() };
        let mut gpioa: GpioRegs = unsafe { core::mem::zeroed() };
        let mut gpioc: GpioRegs = unsafe { core::mem::zeroed() };
        let mut usart2: UsartRegs = unsafe { core::mem::zeroed() };
        let mut systick: SysTickRegs = unsafe { core::mem::zeroed() };

        unsafe {
            core::ptr::write_volatile(&raw mut rcc.csr, F4Reset::CSR_IWDGRSTF | F4Reset::CSR_PINRSTF);
            core::ptr::write_volatile(&raw mut usart2.sr, UsartRegs::SR_TXE);
            core::ptr::write_volatile(&raw mut gpioc.idr, 1 << 13); // B1 released (High)
        }

        let mmio = F401MmioMap {
            rcc: &raw mut rcc,
            gpioa: &raw mut gpioa,
            gpioc: &raw mut gpioc,
            usart2: &raw mut usart2,
            systick: &raw mut systick,
        };

        let res = board::BoardResources::take().unwrap();
        let mut s_ctrl = [0u32; 128];
        let mut s_shell = [0u32; 128];
        let prior_crash = Some(CrashRecord::new(TaskId(0), FaultKind::HardFault, 0x0800_4321));

        let mut sys = unsafe {
            NucleoF401System::assemble(mmio, res, &mut s_ctrl, &mut s_shell, prior_crash).unwrap()
        };

        assert_eq!(rcc.ahb1enr, (1 << 0) | (1 << 2));
        assert_eq!(
            sys.boot.reset_reason,
            ResetReason::EXTERNAL_PIN | ResetReason::WATCHDOG
        );
        assert!(sys.boot.is_abnormal_boot());
        assert_ne!(rcc.csr & F4Reset::CSR_RMVF, 0);
        assert_eq!(systick.rvr, 15_999);
        assert_eq!(usart2.brr, 0x008B);
        assert_eq!(sys.usecase.led_mode(), LedPatternMode::Heartbeat);

        // 初回 poll_tick で非同期タスク群の Waker を登録
        sys.poll_tick().unwrap();

        // B1 ボタン押下 -> Release を 4 サイクル模擬し、非同期タスク経由で 4 モードすべて巡回することを検証
        let expected_modes = [
            LedPatternMode::FastBlink,
            LedPatternMode::SolidOn,
            LedPatternMode::Off,
            LedPatternMode::Heartbeat,
        ];

        for (idx, &expected) in expected_modes.iter().enumerate() {
            // 押下 (Active-Low: PC13 = 0) を 26ms 維持してデバウンス確定 -> async-btn 起床
            unsafe {
                core::ptr::write_volatile(&raw mut gpioc.idr, 0);
            }
            for _ in 0..26 {
                sys.poll_tick().unwrap();
            }
            assert_eq!(sys.usecase.led_mode(), expected);
            assert_eq!(sys.usecase.button_press_count(), (idx + 1) as u32);
            if expected == LedPatternMode::Off {
                assert_eq!(gpioa.bsrr, 1 << (5 + 16)); // PA5 Low
            } else {
                assert_eq!(gpioa.bsrr, 1 << 5); // PA5 High
            }

            // 離上 (PC13 = High) を 26ms 維持してデバウンス解除
            unsafe {
                core::ptr::write_volatile(&raw mut gpioc.idr, 1 << 13);
            }
            for _ in 0..26 {
                sys.poll_tick().unwrap();
            }
        }

        // Shell から `aux on` および `bg on` を実行
        let mut term = CaptureSerial(Vec::new());
        sys.execute_shell_line("aux on", &mut term).unwrap();
        sys.execute_shell_line("bg on", &mut term).unwrap();
        sys.poll_tick().unwrap();
        assert_eq!(gpioc.bsrr, 1 << 6);
        assert!(sys.usecase.is_bg_monitor_enabled());

        // 緊急フェイルセーフ発火時、補助出力 (PC6) が即座に BSRR リセットされること
        unsafe {
            emergency_failsafe_shutdown(&raw mut gpioc, sys.ctrl_task, FaultKind::HardFault, 0);
        }
        assert_eq!(gpioc.bsrr, 1 << (6 + 16));

        term.0.clear();
        sys.execute_shell_line("status", &mut term).unwrap();
        let status_str = core::str::from_utf8(&term.0).unwrap();
        assert!(status_str.contains("mode=heartbeat"));
        assert!(status_str.contains("presses=4"));
        assert!(status_str.contains("bg=on"));
        assert!(status_str.contains("last_crash_pc=0x08004321"));

        term.0.clear();
        sys.execute_shell_line("boot", &mut term).unwrap();
        let boot_str = core::str::from_utf8(&term.0).unwrap();
        assert!(boot_str.contains("[BOOT] reset=PIN|WDT crash=Task#0(HardFault) pc=0x08004321"));
    }
}
