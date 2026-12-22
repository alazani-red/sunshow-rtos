//! 端末情報は要求ごとに取得する。UART の送信済み領域を再利用し、
//! 識別子を常駐の Status やその Debug 出力に含めない。
#[cfg(any(feature = "bg95-identity", feature = "bg95-temperature"))]
use super::{Driver, Error, Job};
use super::{Engine, Stage};

#[cfg(feature = "bg95-identity")]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Identity {
    Imei,
    Revision,
    Iccid,
    Imsi,
    Msisdn,
}

#[cfg(feature = "bg95-temperature")]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
/// QTEMP の各値。単位は 0.01 ℃。第 4 値の有無はモデム版に依存する。
pub struct Temperature {
    pub pmic: i16,
    pub xo: i16,
    pub pa: i16,
    pub extra: Option<i16>,
}

#[cfg(any(feature = "bg95-identity", feature = "bg95-temperature"))]
impl Driver {
    #[cfg(feature = "bg95-identity")]
    /// 1 項目を非同期で照会する。完了後は status().error と identity を確認する。
    pub fn request_identity(&mut self, field: Identity) -> Result<(), Error> {
        let e = &mut self.engine;
        e.require_idle()?;
        e.tx.set(match field {
            Identity::Imei => b"AT+GSN\r",
            Identity::Revision => b"AT+QGMR\r",
            Identity::Iccid => b"AT+QCCID\r",
            Identity::Imsi => b"AT+CIMI\r",
            Identity::Msisdn => b"AT+CNUM\r",
        })?;
        e.begin(Job::Single);
        e.identity = field;
        e.arm(Stage::Identity, 0);
        Ok(())
    }

    #[cfg(feature = "bg95-identity")]
    /// 直前の成功した照会の ASCII 値。MSISDN 未登録時は None。次の要求前に読む。
    pub fn identity(&self, field: Identity) -> Option<&[u8]> {
        let e = &self.engine;
        if self.busy() || e.s.error.is_some() || field != e.identity || e.identity_len == 0 {
            return None;
        }
        e.tx.identity(e.identity_len)
    }

    #[cfg(feature = "bg95-temperature")]
    pub fn request_temperature(&mut self) -> Result<(), Error> {
        let e = &mut self.engine;
        e.require_idle()?;
        e.tx.set(b"AT+QTEMP\r")?;
        e.begin(Job::Single);
        e.arm(Stage::Temperature, 0);
        Ok(())
    }

    #[cfg(feature = "bg95-temperature")]
    /// 直前の QTEMP が正常終了したときだけ、次の要求まで取得できる。
    pub fn temperature(&self) -> Option<Temperature> {
        if self.busy() || self.engine.s.error.is_some() {
            return None;
        }
        self.engine.temperature
    }
}

impl Engine {
    pub(super) fn clear_info(&mut self) {
        #[cfg(feature = "bg95-operator")]
        {
            self.operator = None;
        }
        #[cfg(feature = "bg95-identity")]
        {
            self.identity_len = 0;
        }
        #[cfg(feature = "bg95-temperature")]
        {
            self.temperature = None;
        }
    }

    #[cfg(feature = "bg95-identity")]
    pub(super) fn identity_valid(&self) -> bool {
        self.identity_len != 0 || (!self.reply && self.identity == Identity::Msisdn)
    }

    // 既知の URC と終端は通常の受信処理に任せる。異常行でも OK までは待ち、
    // 遅れた終端が次の AT と混ざるのを防ぐ。
    pub(super) fn info_line(&mut self, raw: &[u8]) {
        if self.sent as usize != self.tx.get().len() {
            return;
        }
        let raw = raw.trim_ascii();
        match self.s.stage {
            #[cfg(feature = "bg95-identity")]
            Stage::Identity => {
                let Some(value) = self.identity.value(raw) else {
                    return;
                };
                // CNUM は複数行の場合がある。最初の番号だけを返す。
                if self.reply {
                    if self.identity != Identity::Msisdn {
                        self.identity_len = 0;
                    }
                    return;
                }
                self.identity_len = self.tx.store_identity(value).unwrap_or(0);
                self.reply = true;
            }
            #[cfg(feature = "bg95-operator")]
            Stage::OperatorRead => {
                if let Some(fields) = raw.strip_prefix(b"+COPS:") {
                    self.operator = if self.reply {
                        None
                    } else {
                        super::parse::operator(fields)
                    };
                    self.reply = true;
                }
            }
            #[cfg(feature = "bg95-temperature")]
            Stage::Temperature => {
                if let Some(fields) = raw.strip_prefix(b"+QTEMP:") {
                    self.temperature = if self.reply {
                        None
                    } else {
                        Temperature::parse(fields)
                    };
                    self.reply = true;
                }
            }
            _ => {}
        }
    }
}

#[cfg(feature = "bg95-identity")]
impl Identity {
    // 無関係な行は None。対応する応答が壊れていれば空スライスで失敗を記録する。
    fn value(self, raw: &[u8]) -> Option<&[u8]> {
        let (digits, valid_length) = match self {
            Self::Revision => {
                if !raw.starts_with(b"BG95") {
                    return None;
                }
                let valid = (5..=64).contains(&raw.len())
                    && raw
                        .iter()
                        .all(|c| c.is_ascii_alphanumeric() || matches!(c, b'.' | b'_' | b'-'));
                return Some(if valid { raw } else { b"" });
            }
            Self::Imei | Self::Imsi => {
                if !raw.first()?.is_ascii_digit() {
                    return None;
                }
                let min = if self == Self::Imei { 15 } else { 6 };
                (raw, (min..=15).contains(&raw.len()))
            }
            Self::Iccid => {
                let id = raw.strip_prefix(b"+QCCID:")?.trim_ascii();
                let id = match id {
                    [digits @ .., b'F' | b'f'] if digits.len() == 19 => digits,
                    _ => id,
                };
                (id, (18..=20).contains(&id.len()))
            }
            Self::Msisdn => {
                let fields = raw.strip_prefix(b"+CNUM:")?.trim_ascii();
                let n = super::parse::msisdn(fields).unwrap_or_default();
                (n, (1..=15).contains(&n.len()))
            }
        };
        Some(if valid_length && digits.iter().all(u8::is_ascii_digit) {
            digits
        } else {
            b""
        })
    }
}

#[cfg(feature = "bg95-temperature")]
impl Temperature {
    fn parse(fields: &[u8]) -> Option<Self> {
        fn centi(raw: &[u8]) -> Option<i16> {
            let (negative, magnitude) = match raw {
                [b'-', n @ ..] => (true, n),
                [b'+', n @ ..] => (false, n),
                n => (false, n),
            };
            let (whole, fraction) = super::parse::decimal(magnitude)?;
            if whole > 327 || fraction.len() > 2 {
                return None;
            }
            let sub = match fraction {
                [] => 0,
                [a] => (a - b'0') * 10,
                [a, b] => (a - b'0') * 10 + (b - b'0'),
                _ => return None,
            };
            // 32700 までは i16 に収まる。負の側は -327.68 も受理する。
            let base = whole as i16 * 100;
            if negative {
                (-base).checked_sub(i16::from(sub))
            } else {
                base.checked_add(i16::from(sub))
            }
        }

        let mut values = super::parse::Fields(Some(fields));
        let result = Self {
            pmic: centi(values.take()?)?,
            xo: centi(values.take()?)?,
            pa: centi(values.take()?)?,
            extra: match values.take() {
                Some(n) => Some(centi(n)?),
                None => None,
            },
        };
        values.take().is_none().then_some(result)
    }
}
