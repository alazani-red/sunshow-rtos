//! 事業者の選択と照会。選択の時期、再試行と登録の判断は利用側に任せる。
use super::{Driver, Error, Job, Stage};

/// MCC と MNC を連結した 5〜6 桁の ASCII 数字。5 桁のとき末尾 1 B は NUL。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Plmn([u8; 6]);

impl Plmn {
    pub const fn new(value: &[u8]) -> Option<Self> {
        let mut digits = [0; 6];
        if value.len() < 5 || value.len() > digits.len() {
            return None;
        }
        let mut i = 0;
        while i < value.len() {
            if !value[i].is_ascii_digit() {
                return None;
            }
            digits[i] = value[i];
            i += 1;
        }
        Some(Self(digits))
    }

    pub fn as_bytes(&self) -> &[u8] {
        match &self.0 {
            [short @ .., 0] => short,
            full => full,
        }
    }
}

/// AT+COPS? の応答。登録状態とアタッチは別途 Request::Net で確認する。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Operator {
    /// 0 自動、1 手動、2 登録解除、4 手動失敗時に自動へ移行。
    pub mode: u8,
    /// 0 長い名前、1 短い名前、2 数値。未選択時は省略される。
    pub format: Option<u8>,
    /// 数値表示で事業者が得られたときだけ設定する。
    pub plmn: Option<Plmn>,
}

impl Driver {
    /// 現在の選択方式と事業者を非同期で照会する。全事業者の検索は行わない。
    pub fn request_operator(&mut self) -> Result<(), Error> {
        self.cops(Stage::OperatorRead, b"AT+COPS?\r", None)
    }

    /// 直前の照会が正常に完了したときだけ、次の要求まで取得できる。
    pub fn operator(&self) -> Option<Operator> {
        if self.busy() || self.engine.s.error.is_some() {
            return None;
        }
        self.engine.operator
    }

    /// 読み出し形式だけを数値にする。登録・解除を要求しない。
    pub fn numeric_operator_format(&mut self) -> Result<(), Error> {
        self.cops(Stage::OperatorFormat, b"AT+COPS=3,2\r", None)
    }

    /// None なら自動選択、指定時は手動選択失敗時に自動移行するモード 4。
    /// MQTT の接続・復帰要求が残る間は拒否する。終端 OK は登録を保証しない。
    pub fn select_operator(&mut self, preferred: Option<Plmn>) -> Result<(), Error> {
        let e = &mut self.engine;
        if e.wanted || e.session {
            return Err(Error::Busy);
        }
        let command: &[u8] = if preferred.is_some() {
            b"AT+COPS=4,2,\""
        } else {
            b"AT+COPS=0\r"
        };
        self.cops(Stage::OperatorSelect, command, preferred)?;
        let s = &mut self.engine.s;
        s.registration = None;
        s.registration_urc = None;
        s.attached = None;
        s.csq = None;
        #[cfg(feature = "bg95-pdp-query")]
        {
            s.pdp = None;
        }
        Ok(())
    }

    fn cops(&mut self, stage: Stage, command: &[u8], plmn: Option<Plmn>) -> Result<(), Error> {
        let e = &mut self.engine;
        e.require_idle()?;
        e.tx.set(command)?;
        if let Some(value) = plmn {
            e.tx.add(value.as_bytes())?;
            e.tx.add(b"\"\r")?;
        }
        e.begin(Job::Single);
        e.arm(stage, 0);
        Ok(())
    }
}
