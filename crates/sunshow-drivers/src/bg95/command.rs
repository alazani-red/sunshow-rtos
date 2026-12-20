//! 固定長の AT 送信バッファ。外部から渡された値を AT の構文にしない。
use super::{Error, Priority, Stage};

pub(super) struct Bytes<const N: usize> {
    data: [u8; N],
    len: u8,
}

impl<const N: usize> Bytes<N> {
    pub const fn new() -> Self {
        Self {
            data: [0; N],
            len: 0,
        }
    }

    pub fn get(&self) -> &[u8] {
        self.data.get(..usize::from(self.len)).unwrap_or_default()
    }

    pub fn clear(&mut self) {
        self.len = 0;
    }

    // UART の受信経路では各バイトに対する汎用スライスコピーを避ける。
    #[inline]
    pub fn push_byte(&mut self, byte: u8) -> bool {
        let Some(next) = self.len.checked_add(1) else {
            return false;
        };
        let Some(dst) = self.data.get_mut(usize::from(self.len)) else {
            return false;
        };
        *dst = byte;
        self.len = next;
        true
    }

    pub fn add(&mut self, data: &[u8]) -> Result<(), Error> {
        let end = self
            .len
            .checked_add(u8::try_from(data.len()).map_err(|_| Error::Argument)?)
            .ok_or(Error::Argument)?;
        let dst = self
            .data
            .get_mut(usize::from(self.len)..usize::from(end))
            .ok_or(Error::Argument)?;
        dst.copy_from_slice(data);
        self.len = end;
        Ok(())
    }

    pub fn set(&mut self, data: &[u8]) -> Result<(), Error> {
        self.clear();
        self.add(data)
    }
}

pub(super) fn valid(data: &[u8]) -> bool {
    !data.is_empty()
        && data
            .iter()
            .all(|b| matches!(b, 32..=126) && !matches!(b, b'"' | b'\\'))
}

pub(super) struct Profile {
    pub host: Bytes<64>,
    pub port: u16,
    pub id: Bytes<48>,
    pub topic: Bytes<64>,
    pub probe: Bytes<48>,
}

impl Profile {
    pub const fn new() -> Self {
        Self {
            host: Bytes::new(),
            port: 0,
            id: Bytes::new(),
            topic: Bytes::new(),
            probe: Bytes::new(),
        }
    }
}

pub(super) type Command = Bytes<192>;

impl Command {
    fn decimal(&mut self, mut value: u16) -> Result<(), Error> {
        let mut leading = true;
        for power in [10000, 1000, 100, 10, 1] {
            if !leading || value >= power || power == 1 {
                leading = false;
                self.add(&[b'0' + (value / power) as u8])?;
                value %= power;
            }
        }
        Ok(())
    }

    pub fn build(
        &mut self,
        stage: Stage,
        mode: Priority,
        cfg: &Profile,
        msg: u16,
        arg: &[u8],
    ) -> Result<(), Error> {
        use Stage::*;
        self.set(b"AT")?;
        self.add(match stage {
            Idle => return Err(Error::Argument),
            At => b"",
            XtraRead => b"+QGPSXTRA?",
            XtraAutoRead => b"+QGPSCFG=\"xtra_autodownload\"",
            XtraAutoOn => b"+QGPSCFG=\"xtra_autodownload\",1",
            XtraAutoOff => b"+QGPSCFG=\"xtra_autodownload\",0",
            XtraOn => b"+QGPSXTRA=1",
            XtraReboot => b"+CFUN=1,1",
            XtraTime => b"+QGPSXTRATIME?",
            XtraInfo | XtraVerify => b"+QGPSCFG=\"xtra_info\"",
            XtraDownload => b"+QGPSCFG=\"xtra_download\",1",
            XtraFile => b"+QFLST=\"UFS:xtra.bin\"",
            XtraInject => b"+QGPSXTRADATA=\"UFS:xtra.bin\"",
            XtraData | XtraCached => b"+QGPSXTRADATA?",
            Ufs => b"+QFLDS=\"UFS\"",
            Sync | Rf => b"+CFUN?",
            Sim => b"+CPIN?",
            Register => b"+CEREG?",
            Attach => b"+CGATT?",
            Signal => b"+CSQ",
            Pdp => b"+QIACT?",
            Activate => b"+QIACT=1",
            Deactivate => b"+QIDEACT=1",
            Apn => b"+QICSGP=1,1,\"",
            Numeric => b"+CMEE=1",
            PriorityRead | Verify => b"+QGPSCFG=\"priority\"",
            Select if mode == Priority::Gnss => b"+QGPSCFG=\"priority\",0,0",
            Select | Restore => b"+QGPSCFG=\"priority\",1,0",
            Begin => b"+QGPS=1",
            Locate => b"+QGPSLOC=2",
            Stop => b"+QGPSEND",
            Running | Stopped => b"+QGPS?",
            Connection => b"+QMTCONN?",
            Close => b"+QMTCLOSE=0",
            Open => b"+QMTOPEN=0,\"",
            Login => b"+QMTCONN=0,\"",
            Subscribe => b"+QMTSUB=0,",
            Probe | Publish => b"+QMTPUBEX=0,",
        })?;
        match stage {
            Apn => {
                self.add(arg)?;
                self.add(b"\",\"\",\"\",0")?;
            }
            Open => {
                self.add(cfg.host.get())?;
                self.add(b"\",")?;
                self.decimal(cfg.port)?;
            }
            Login => {
                self.add(cfg.id.get())?;
                self.add(b"\"")?;
            }
            Subscribe => {
                self.decimal(msg)?;
                self.add(b",\"")?;
                self.add(cfg.topic.get())?;
                self.add(b"\",0")?;
            }
            Probe | Publish => {
                if stage == Probe {
                    self.decimal(msg)?;
                    self.add(b",1,0,\"")?;
                } else {
                    self.add(b"0,0,0,\"")?;
                }
                self.add(if stage == Probe {
                    cfg.probe.get()
                } else {
                    cfg.topic.get()
                })?;
                self.add(b"\",\"")?;
                self.add(if stage == Probe { b"ping" } else { arg })?;
                self.add(b"\"")?;
            }
            _ => {}
        }
        self.add(b"\r")
    }
}
