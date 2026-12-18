//! 【第1層: Domain】ハードウェア・OS・HAL に一切依存しない純粋なドメインモデルと状態遷移規則。

/// 出力チャネルへの操作コマンド。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OutputCommand {
    SetHigh,
    SetLow,
    Toggle,
}

/// オンボードユーザー LED（LD2）の発光パターンモード。
/// 青ボタン（B1）の非同期イベントごとに `Heartbeat -> FastBlink -> SolidOn -> Off -> Heartbeat` と遷移する。
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum LedPatternMode {
    /// 通常ハートビート点滅（デフォルト：500ms ごとに反転）。
    #[default]
    Heartbeat,
    /// 高速点滅（100ms ごとに反転）。
    FastBlink,
    /// 常時点灯。
    SolidOn,
    /// 常時消灯。
    Off,
}

impl LedPatternMode {
    /// ボタン押下イベント時の次モードへの純粋状態遷移。
    #[inline]
    pub const fn next_on_button(self) -> Self {
        match self {
            Self::Heartbeat => Self::FastBlink,
            Self::FastBlink => Self::SolidOn,
            Self::SolidOn => Self::Off,
            Self::Off => Self::Heartbeat,
        }
    }

    /// `status` 等で出力する短い識別名。
    #[inline]
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Heartbeat => "heartbeat",
            Self::FastBlink => "fast-blink",
            Self::SolidOn => "solid-on",
            Self::Off => "off",
        }
    }

    /// 非同期イベントログ等で出力する人間向けの説明文字列。
    #[inline]
    pub const fn description(self) -> &'static str {
        match self {
            Self::Heartbeat => "heartbeat (500ms)",
            Self::FastBlink => "fast-blink (100ms)",
            Self::SolidOn => "solid-on",
            Self::Off => "off",
        }
    }

    /// モード切替直後に即座に反映する初期出力コマンド（ボタン押下に対する即時視覚応答を保証）。
    #[inline]
    pub const fn entry_command(self) -> OutputCommand {
        match self {
            Self::Heartbeat | Self::FastBlink | Self::SolidOn => OutputCommand::SetHigh,
            Self::Off => OutputCommand::SetLow,
        }
    }
}

/// 機械式タクタイルスイッチ（B1）の押下・離上チャタリングを両方向で除去する純粋デバウンサ。
#[derive(Debug, Clone, Copy)]
pub struct ButtonDebouncer {
    stable_active: bool,
    candidate_active: bool,
    candidate_since_tick: u64,
    debounce_ticks: u64,
}

impl ButtonDebouncer {
    pub const fn new(debounce_ticks: u64) -> Self {
        Self {
            stable_active: false,
            candidate_active: false,
            candidate_since_tick: 0,
            debounce_ticks,
        }
    }

    /// 現在の生ボタン論理状態とティック時刻を入力し、確定した「新規押下エッジ」でのみ `true` を返す。
    pub fn observe(&mut self, raw_active: bool, now_ticks: u64) -> bool {
        if self.debounce_ticks == 0 {
            let rising = raw_active && !self.stable_active;
            self.stable_active = raw_active;
            self.candidate_active = raw_active;
            return rising;
        }

        if raw_active != self.candidate_active {
            self.candidate_active = raw_active;
            self.candidate_since_tick = now_ticks;
        }

        if self.stable_active != self.candidate_active
            && now_ticks.saturating_sub(self.candidate_since_tick) >= self.debounce_ticks
        {
            self.stable_active = self.candidate_active;
            return self.stable_active;
        }

        false
    }

    #[inline]
    pub const fn is_active(&self) -> bool {
        self.stable_active
    }
}

/// 現在の `LedPatternMode` と明示的操作要求から、今ティックで発行すべき LED 出力コマンドを決定する（純粋関数）。
#[inline]
pub const fn decide_led_action(
    explicit_req: Option<OutputCommand>,
    mode: LedPatternMode,
    now_ticks: u64,
    heartbeat_ticks: u64,
    fast_blink_ticks: u64,
) -> Option<OutputCommand> {
    if explicit_req.is_some() {
        return explicit_req;
    }

    match mode {
        LedPatternMode::Heartbeat => {
            if heartbeat_ticks > 0 && now_ticks > 0 && now_ticks.is_multiple_of(heartbeat_ticks) {
                Some(OutputCommand::Toggle)
            } else {
                None
            }
        }
        LedPatternMode::FastBlink => {
            if fast_blink_ticks > 0 && now_ticks > 0 && now_ticks.is_multiple_of(fast_blink_ticks) {
                Some(OutputCommand::Toggle)
            } else {
                None
            }
        }
        LedPatternMode::SolidOn | LedPatternMode::Off => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn led_pattern_mode_cycles_all_four_states() {
        let m0 = LedPatternMode::default();
        assert_eq!(m0, LedPatternMode::Heartbeat);
        let m1 = m0.next_on_button();
        assert_eq!(m1, LedPatternMode::FastBlink);
        let m2 = m1.next_on_button();
        assert_eq!(m2, LedPatternMode::SolidOn);
        let m3 = m2.next_on_button();
        assert_eq!(m3, LedPatternMode::Off);
        let m4 = m3.next_on_button();
        assert_eq!(m4, LedPatternMode::Heartbeat);
    }

    #[test]
    fn button_debouncer_rejects_press_and_release_chatter() {
        let mut db = ButtonDebouncer::new(20);
        // 5ms だけのノイズパルスは無視される
        assert!(!db.observe(true, 10));
        assert!(!db.observe(true, 15));
        assert!(!db.observe(false, 16));
        assert!(!db.is_active());

        // 20ms 以上連続押下されると 1 回だけ押下エッジが確定する
        assert!(!db.observe(true, 30));
        assert!(!db.observe(true, 49));
        assert!(db.observe(true, 50));
        assert!(db.is_active());
        // 押しっぱなし中は再発火しない
        assert!(!db.observe(true, 80));

        // 離上時の瞬間チャタリング（5ms 離れてすぐ戻る）では再トリガしない
        assert!(!db.observe(false, 90));
        assert!(!db.observe(true, 95));
        assert!(db.is_active());

        // 20ms 以上しっかり離してから再度 20ms 押すと 2 回目のエッジが確定する
        assert!(!db.observe(false, 100));
        assert!(!db.observe(false, 120));
        assert!(!db.is_active());
        assert!(!db.observe(true, 130));
        assert!(db.observe(true, 150));
    }
}
