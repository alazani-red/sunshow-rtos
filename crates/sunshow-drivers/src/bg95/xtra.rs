//! XTRA 補助測位。取得・適用と測位を分け、通信や時計が使えなくても測位を許す。
//! 内蔵ダウンローダと、呼び出し側が UFS に用意したファイルの注入に対応する。
use super::{Engine, Error, Job, Stage};
use Stage::*;

/// 直近の操作で確認した値。残存時間は問い合わせ時点の値で、現在の有効性は再照会する。
#[derive(Debug, Clone, Copy)]
pub struct Xtra {
    pub enabled: Option<bool>,
    pub restart: bool,
    pub auto: Option<bool>,
    pub time: Option<bool>,
    /// xtra_info の残り有効時間（時間）。
    pub remaining: Option<u16>,
    /// QGPSXTRADATA? の有効期間（分）。残り時間とは異なる。
    pub duration: Option<u16>,
    /// 内蔵ダウンロードの完了通知。注入の成否は別に確認する。
    pub downloaded: Option<bool>,
    #[cfg(feature = "bg95-ufs")]
    pub file_bytes: Option<u32>,
}

impl Xtra {
    pub(super) const fn new() -> Self {
        Self {
            enabled: None,
            restart: false,
            auto: None,
            time: None,
            remaining: None,
            duration: None,
            downloaded: None,
            #[cfg(feature = "bg95-ufs")]
            file_bytes: None,
        }
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum Operation {
    Status,
    Enable,
    Auto(bool),
    Refresh,
    #[cfg(feature = "bg95-ufs")]
    Inject,
    Reboot,
}

impl Engine {
    pub(super) fn xtra_step(&mut self, op: Operation) {
        use Operation::*;
        match self.s.stage {
            XtraRead if op == Enable => {
                if self.s.xtra.enabled == Some(false) && !self.s.xtra.restart {
                    self.next(XtraOn);
                } else {
                    self.finish(None);
                }
            }
            XtraRead if self.s.xtra.enabled != Some(true) || self.s.xtra.restart => {
                self.finish(if op == Status {
                    None
                } else {
                    Some(Error::XtraDisabled)
                });
            }
            XtraRead if matches!(op, Auto(_)) => self.next(XtraAutoRead),
            XtraAutoRead => {
                if let Auto(on) = op {
                    if self.s.xtra.auto != Some(on) {
                        self.next(if on { XtraAutoOn } else { XtraAutoOff });
                        return;
                    }
                }
                self.finish(None);
            }
            XtraOn | XtraAutoOn | XtraAutoOff => {
                self.s.xtra.restart = true;
                self.finish(None);
            }
            XtraRead => self.next(XtraTime),
            XtraTime => self.next(XtraInfo),
            // 既存データも注入結果を確認する。残り時間だけで測位への適用を推定しない。
            XtraInfo if self.s.xtra.remaining.is_some_and(|n| n > 0) => self.next(XtraCached),
            XtraCached if self.s.xtra.duration == Some(0) => self.finish(Some(Error::Unverified)),
            XtraCached | XtraInfo if op == Status => self.next(XtraAutoRead),
            XtraCached => self.finish(None),
            XtraInfo => self.next(Running),
            Running if self.s.running != Some(false) => self.finish(Some(Error::Busy)),
            #[cfg(feature = "bg95-ufs")]
            Running if op == Inject => {
                // 手動注入は時刻が必要。内蔵取得ではモデムの時刻同期を利用できる。
                if self.s.xtra.time != Some(true) {
                    self.finish(Some(Error::Unverified));
                } else {
                    self.next(XtraFile);
                }
            }
            Running => self.next(Register),
            Register if matches!(self.s.registration, Some(1 | 5)) => self.next(Attach),
            Attach if self.s.attached == Some(true) => self.next(XtraDownload),
            Register | Attach => self.finish(Some(Error::Offline)),
            #[cfg(feature = "bg95-ufs")]
            XtraFile if self.s.xtra.file_bytes.is_some_and(|n| n > 0) => self.next(XtraInject),
            #[cfg(feature = "bg95-ufs")]
            XtraFile => self.finish(Some(Error::Unverified)),
            XtraDownload | XtraInject => {
                self.s.xtra.remaining = None;
                self.next(XtraData);
            }
            XtraData => self.next(XtraVerify),
            XtraVerify => {
                let valid = self.s.xtra.duration.is_some_and(|n| n > 0)
                    && self.s.xtra.remaining.is_some_and(|n| n > 0);
                self.finish(if valid { None } else { Some(Error::Unverified) });
            }
            _ => self.finish(Some(Error::Malformed)),
        }
    }

    pub(super) fn start_xtra(&mut self, op: Operation) -> Result<(), Error> {
        if op == Operation::Reboot {
            if !self.s.xtra.restart {
                return Err(Error::Argument);
            }
            if self.wanted || self.session {
                return Err(Error::Busy);
            }
        }
        let restart = self.s.xtra.restart;
        self.s.xtra = Xtra::new();
        self.s.xtra.restart = restart;
        self.begin(Job::Xtra(op));
        self.next(if op == Operation::Reboot {
            XtraReboot
        } else {
            XtraRead
        });
        Ok(())
    }
}
