//! `cellular_modem`: 汎用セルラーモデム（LPWA / LTE-M / NB-IoT モジュール等）の
//! 抽象電源制御ポートおよび電源シーケンス・コールドリカバリ駆動ドライバ。
//!
//! 基板固有の物理ピン番号や電気的極性（Active-High / Active-Low、トランジスタ反転等）は一切知らず、
//! 論理的な [`ModemPowerPort`] トレイト（`set_power_supply(enabled)`, `set_pwrkey(asserted)`）のみを操作する。

use sunshow_hal::HalError;

/// モデム電源・起動制御の抽象 Output Port（基板固有の電気的極性は Adapter 層で吸収する）。
pub trait ModemPowerPort {
    /// モデム主電源の供給状態を設定する（`true`: 電源供給 ON、`false`: 電源遮断 OFF）。
    fn set_power_supply(&mut self, enabled: bool) -> Result<(), HalError>;

    /// モデム `PWRKEY`（起動トリガ）の論理アサート状態を設定する（`true`: アサート、`false`: 解放）。
    fn set_pwrkey(&mut self, asserted: bool) -> Result<(), HalError>;
}

/// モデムのライフサイクル状態。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ModemLifecycle {
    Off,
    PowerStabilizing { since_tick: u64 },
    PulsingPwrKey { since_tick: u64 },
    WaitingReady { since_tick: u64 },
    Online,
    PowerCutHold { since_tick: u64 },
}

/// モデム電源制御の論理出力値（電気的極性に依存しない純粋論理値）。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LogicalModemSignals {
    pub supply_enabled: bool,
    pub pwrkey_asserted: bool,
}

/// モデムモジュールのタイミング仕様（tick 単位）。
#[derive(Debug, Clone, Copy)]
pub struct ModemPowerTimings {
    pub stabilize_ticks: u64,
    pub pwrkey_pulse_ticks: u64,
    pub boot_timeout_ticks: u64,
    pub power_cut_hold_ticks: u64,
}

impl ModemPowerTimings {
    /// 一般的な LPWA / LTE-M セルラーモデムの標準推奨値に基づく 1 kHz (1 tick = 1 ms) 用汎用プリセット。
    pub const fn generic_lpwa_1khz() -> Self {
        Self {
            stabilize_ticks: 50,
            pwrkey_pulse_ticks: 600,
            boot_timeout_ticks: 5_000,
            power_cut_hold_ticks: 500,
        }
    }
}

/// MCU 非依存のモデム電源シーケンサ＆タイムアウト自動コールドリブート管理。
pub struct ModemPowerSequencer {
    state: ModemLifecycle,
    timings: ModemPowerTimings,
    applied_signals: Option<LogicalModemSignals>,
    recovery_count: u32,
}

impl ModemPowerSequencer {
    pub const fn new(timings: ModemPowerTimings) -> Self {
        Self {
            state: ModemLifecycle::Off,
            timings,
            applied_signals: None,
            recovery_count: 0,
        }
    }

    #[inline]
    pub const fn state(&self) -> ModemLifecycle {
        self.state
    }

    #[inline]
    pub const fn is_online(&self) -> bool {
        matches!(self.state, ModemLifecycle::Online)
    }

    #[inline]
    pub const fn recovery_count(&self) -> u32 {
        self.recovery_count
    }

    pub const fn logical_signals(&self) -> LogicalModemSignals {
        match self.state {
            ModemLifecycle::Off | ModemLifecycle::PowerCutHold { .. } => LogicalModemSignals {
                supply_enabled: false,
                pwrkey_asserted: false,
            },
            ModemLifecycle::PowerStabilizing { .. }
            | ModemLifecycle::WaitingReady { .. }
            | ModemLifecycle::Online => LogicalModemSignals {
                supply_enabled: true,
                pwrkey_asserted: false,
            },
            ModemLifecycle::PulsingPwrKey { .. } => LogicalModemSignals {
                supply_enabled: true,
                pwrkey_asserted: true,
            },
        }
    }

    pub fn start_boot(&mut self, now_tick: u64) {
        self.state = ModemLifecycle::PowerStabilizing {
            since_tick: now_tick,
        };
    }

    pub fn notify_modem_alive(&mut self) {
        if matches!(
            self.state,
            ModemLifecycle::WaitingReady { .. } | ModemLifecycle::PulsingPwrKey { .. }
        ) {
            self.state = ModemLifecycle::Online;
        }
    }

    pub fn trigger_cold_reset(&mut self, now_tick: u64) {
        self.recovery_count = self.recovery_count.saturating_add(1);
        self.state = ModemLifecycle::PowerCutHold {
            since_tick: now_tick,
        };
    }

    /// 状態を 1 ステップ進行させ、論理信号に変化があった場合のみ抽象ポート `port` へ出力する。
    pub fn step<P: ModemPowerPort>(
        &mut self,
        now_tick: u64,
        port: &mut P,
    ) -> Result<ModemLifecycle, HalError> {
        match self.state {
            ModemLifecycle::PowerStabilizing { since_tick } => {
                if now_tick.saturating_sub(since_tick) >= self.timings.stabilize_ticks {
                    self.state = ModemLifecycle::PulsingPwrKey {
                        since_tick: now_tick,
                    };
                }
            }
            ModemLifecycle::PulsingPwrKey { since_tick } => {
                if now_tick.saturating_sub(since_tick) >= self.timings.pwrkey_pulse_ticks {
                    self.state = ModemLifecycle::WaitingReady {
                        since_tick: now_tick,
                    };
                }
            }
            ModemLifecycle::WaitingReady { since_tick } => {
                if now_tick.saturating_sub(since_tick) >= self.timings.boot_timeout_ticks {
                    self.trigger_cold_reset(now_tick);
                }
            }
            ModemLifecycle::PowerCutHold { since_tick } => {
                if now_tick.saturating_sub(since_tick) >= self.timings.power_cut_hold_ticks {
                    self.state = ModemLifecycle::PowerStabilizing {
                        since_tick: now_tick,
                    };
                }
            }
            ModemLifecycle::Off | ModemLifecycle::Online => {}
        }

        let desired = self.logical_signals();
        if self.applied_signals != Some(desired) {
            port.set_power_supply(desired.supply_enabled)?;
            port.set_pwrkey(desired.pwrkey_asserted)?;
            self.applied_signals = Some(desired);
        }
        Ok(self.state)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[derive(Default)]
    struct MockPowerPort {
        supply_on: bool,
        pwrkey_on: bool,
        transitions: u32,
    }

    impl ModemPowerPort for MockPowerPort {
        fn set_power_supply(&mut self, enabled: bool) -> Result<(), HalError> {
            self.supply_on = enabled;
            self.transitions += 1;
            Ok(())
        }
        fn set_pwrkey(&mut self, asserted: bool) -> Result<(), HalError> {
            self.pwrkey_on = asserted;
            Ok(())
        }
    }

    #[test]
    fn sequencer_drives_abstract_power_port_and_recovers_on_timeout() {
        let mut seq = ModemPowerSequencer::new(ModemPowerTimings {
            stabilize_ticks: 10,
            pwrkey_pulse_ticks: 60,
            boot_timeout_ticks: 200,
            power_cut_hold_ticks: 50,
        });
        let mut port = MockPowerPort::default();

        seq.start_boot(0);
        seq.step(5, &mut port).unwrap();
        assert!(port.supply_on && !port.pwrkey_on);

        seq.step(10, &mut port).unwrap();
        assert!(port.supply_on && port.pwrkey_on);

        seq.step(70, &mut port).unwrap();
        assert!(port.supply_on && !port.pwrkey_on);

        // 変化がない tick ではポートを再書き込みしないこと
        let prev_trans = port.transitions;
        seq.step(80, &mut port).unwrap();
        assert_eq!(port.transitions, prev_trans);

        // ブートタイムアウトで電源遮断リカバリへ遷移
        seq.step(270, &mut port).unwrap();
        assert!(!port.supply_on);
        assert_eq!(seq.recovery_count(), 1);

        // リカバリ後に再起動し Online へ
        seq.step(320, &mut port).unwrap();
        seq.step(330, &mut port).unwrap();
        seq.step(390, &mut port).unwrap();
        seq.notify_modem_alive();
        assert!(seq.is_online());
    }
}
