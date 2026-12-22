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

    #[cfg(any(feature = "bg95-apn-auth", feature = "bg95-mqtt-auth"))]
    pub(super) fn wipe(&mut self) {
        self.data.fill(0);
        self.clear();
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

pub(super) fn hostname(host: &[u8]) -> bool {
    if host.len() > 64 {
        return false;
    }
    let mut width = 0u8;
    let mut alpha = false;
    let mut dash = false;
    for &c in host {
        if c == b'.' {
            if width == 0 || dash {
                return false;
            }
            width = 0;
            continue;
        }
        dash = c == b'-';
        if dash {
            if width == 0 {
                return false;
            }
        } else if c.is_ascii_alphabetic() {
            alpha = true;
        } else if !c.is_ascii_digit() {
            return false;
        }
        width += 1;
        if width > 63 {
            return false;
        }
    }
    alpha && width != 0 && !dash
}

// MQTT を使わない構成で接続情報のバッファを確保しない。
#[cfg(not(feature = "bg95-mqtt"))]
pub(super) struct Profile;

#[cfg(not(feature = "bg95-mqtt"))]
impl Profile {
    pub const fn new() -> Self {
        Self
    }
}

// Client ID と、選択時だけユーザー名・パスワードおよび区切りを保持する。
#[cfg(feature = "bg95-mqtt")]
const LOGIN_BYTES: usize = if cfg!(feature = "bg95-mqtt-auth") {
    48 + 120 + 6
} else {
    48
};

#[cfg(feature = "bg95-mqtt")]
pub(super) struct Profile {
    pub keepalive_secs: u16,
    pub host: Bytes<64>,
    pub port: u16,
    pub login: Bytes<LOGIN_BYTES>,
    pub topic: Bytes<64>,
    #[cfg(feature = "bg95-mqtt-check")]
    pub probe: Bytes<48>,
}

#[cfg(feature = "bg95-mqtt")]
impl Profile {
    pub const fn new() -> Self {
        Self {
            keepalive_secs: 0,
            host: Bytes::new(),
            port: 0,
            login: Bytes::new(),
            topic: Bytes::new(),
            #[cfg(feature = "bg95-mqtt-check")]
            probe: Bytes::new(),
        }
    }
}

pub(super) const TX_BYTES: usize = if cfg!(feature = "bg95-remote") {
    255
} else {
    192
};
pub(super) type Command = Bytes<TX_BYTES>;
#[cfg(feature = "bg95-ping")]
const PING_PREFIX: &[u8] = b"+QPING=1,\"";
#[cfg(feature = "bg95-ping")]
const PING_SUFFIX: &[u8] = b"\",5,1";
#[cfg(feature = "bg95-mqtt")]
pub(super) const SETUP_STEPS: u8 = 10;

// 偶数で設定、奇数で読み返す。読返しには client 番号が含まれない。
#[cfg(feature = "bg95-mqtt")]
pub(super) fn mqtt_setting(step: u8) -> &'static (&'static [u8], Option<&'static [u8]>) {
    type Setting = (&'static [u8], Option<&'static [u8]>);
    const TIMEOUT: Setting = (b"timeout", Some(b"5,3,1"));
    const SETTINGS: &[Setting] = &[
        (b"version", Some(b"4")),
        (b"pdpcid", Some(b"1")),
        (b"session", Some(b"1")),
        (b"keepalive", None),
    ];
    SETTINGS.get(usize::from(step / 2)).unwrap_or(&TIMEOUT)
}

impl Command {
    // AT 送信完了後の領域を結果に貸す。送信長を変えず、UART への再送を防ぐ。
    #[cfg(feature = "bg95-identity")]
    pub(super) fn store_identity(&mut self, value: &[u8]) -> Option<u8> {
        self.data.get_mut(..value.len())?.copy_from_slice(value);
        u8::try_from(value.len()).ok()
    }

    #[cfg(feature = "bg95-identity")]
    pub(super) fn identity(&self, len: u8) -> Option<&[u8]> {
        self.data.get(..usize::from(len))
    }

    #[cfg(feature = "bg95-ping")]
    pub fn ping_matches(&self, ip: &[u8]) -> bool {
        let start = 2 + PING_PREFIX.len();
        self.get().len() == start + ip.len() + PING_SUFFIX.len() + 1
            && self.get().get(start..start + ip.len()) == Some(ip)
    }

    #[cfg(feature = "bg95-mqtt")]
    pub(super) fn decimal(&mut self, mut value: u16) -> Result<(), Error> {
        let mut leading = true;
        for power in [10000, 1000, 100, 10, 1] {
            let mut digit = b'0';
            while value >= power {
                value -= power;
                digit += 1;
            }
            if !leading || digit != b'0' || power == 1 {
                leading = false;
                self.add(&[digit])?;
            }
        }
        Ok(())
    }

    #[cfg(feature = "bg95-mqtt")]
    pub fn publish(&mut self, id: u16, topic: &[u8], payload: &[u8]) -> Result<(), Error> {
        self.set(b"AT+QMTPUBEX=0,")?;
        if id != 0 {
            self.decimal(id)?;
            self.add(b",1,0,\"")?;
        } else {
            self.add(b"0,0,0,\"")?;
        }
        self.add(topic)?;
        self.add(b"\",\"")?;
        self.add(payload)?;
        self.add(b"\"\r")
    }

    pub fn build(
        &mut self,
        stage: Stage,
        mode: Priority,
        cfg: &Profile,
        msg: u16,
        setup_step: u8,
        arg: &[u8],
    ) -> Result<(), Error> {
        use Stage::*;
        #[cfg(not(feature = "bg95-gnss"))]
        let _ = mode;
        #[cfg(not(feature = "bg95-mqtt"))]
        let _ = (cfg, msg, setup_step);

        let prefix: &[u8] = match stage {
            At => b"",
            #[cfg(any(feature = "bg95-xtra", feature = "bg95-xtra-init"))]
            XtraRead => b"+QGPSXTRA?",
            #[cfg(any(feature = "bg95-xtra", feature = "bg95-xtra-init"))]
            XtraAutoRead => b"+QGPSCFG=\"xtra_autodownload\"",
            #[cfg(any(feature = "bg95-xtra", feature = "bg95-xtra-init"))]
            XtraAutoOn => b"+QGPSCFG=\"xtra_autodownload\",1",
            #[cfg(feature = "bg95-xtra")]
            XtraAutoOff => b"+QGPSCFG=\"xtra_autodownload\",0",
            #[cfg(any(feature = "bg95-xtra", feature = "bg95-xtra-init"))]
            XtraOn => b"+QGPSXTRA=1",
            #[cfg(any(feature = "bg95-xtra", feature = "bg95-xtra-init"))]
            XtraReboot => b"+CFUN=1,1",
            #[cfg(feature = "bg95-xtra")]
            XtraTime => b"+QGPSXTRATIME?",
            #[cfg(feature = "bg95-xtra")]
            XtraInfo | XtraVerify => b"+QGPSCFG=\"xtra_info\"",
            #[cfg(feature = "bg95-xtra")]
            XtraDownload => b"+QGPSCFG=\"xtra_download\",1",
            #[cfg(all(feature = "bg95-xtra", feature = "bg95-ufs"))]
            XtraFile => b"+QFLST=\"UFS:xtra.bin\"",
            #[cfg(all(feature = "bg95-xtra", feature = "bg95-ufs"))]
            XtraInject => b"+QGPSXTRADATA=\"UFS:xtra.bin\"",
            #[cfg(feature = "bg95-xtra")]
            XtraData | XtraCached => b"+QGPSXTRADATA?",
            #[cfg(feature = "bg95-ufs")]
            Ufs => b"+QFLDS=\"UFS\"",
            Rf => b"+CFUN?",
            RadioOff => b"+CFUN=4",
            RadioOn => b"+CFUN=1",
            Shutdown => b"+QPOWD=1",
            #[cfg(feature = "bg95-mqtt")]
            MqttSetup => b"+QMTCFG=\"",
            #[cfg(feature = "bg95-ping")]
            Ping => PING_PREFIX,
            #[cfg(feature = "bg95-dns")]
            Dns => b"+QIDNSGIP=1,\"",
            Sim => b"+CPIN?",
            Register => b"+CEREG?",
            Attach => b"+CGATT?",
            Signal => b"+CSQ",
            Pdp => b"+QIACT?",
            Activate => b"+QIACT=1",
            Deactivate => b"+QIDEACT=1",
            Apn => b"+QICSGP=1,1,\"",
            #[cfg(feature = "bg95-gnss")]
            Numeric => b"+CMEE=1",
            #[cfg(feature = "bg95-gnss")]
            PriorityRead | Verify => b"+QGPSCFG=\"priority\"",
            #[cfg(feature = "bg95-gnss")]
            Select if mode == Priority::Gnss => b"+QGPSCFG=\"priority\",0,0",
            #[cfg(feature = "bg95-gnss")]
            Select | Restore => b"+QGPSCFG=\"priority\",1,0",
            #[cfg(feature = "bg95-gnss")]
            Begin => b"+QGPS=1",
            #[cfg(feature = "bg95-gnss")]
            Locate => b"+QGPSLOC=2",
            #[cfg(feature = "bg95-gnss")]
            Stop => b"+QGPSEND",
            #[cfg(feature = "bg95-gnss")]
            Running | Stopped => b"+QGPS?",
            #[cfg(feature = "bg95-mqtt-check")]
            Connection => b"+QMTCONN?",
            #[cfg(feature = "bg95-mqtt")]
            Close => b"+QMTCLOSE=0",
            #[cfg(feature = "bg95-mqtt")]
            Open => b"+QMTOPEN=0,\"",
            #[cfg(feature = "bg95-mqtt")]
            Login => b"+QMTCONN=0,\"",
            #[cfg(feature = "bg95-mqtt")]
            Subscribe => b"+QMTSUB=0,",
            #[cfg(feature = "bg95-mqtt-check")]
            Probe => return self.publish(msg, cfg.probe.get(), b"ping"),
            #[cfg(feature = "bg95-mqtt")]
            Publish => return self.publish(0, cfg.topic.get(), arg),
            // Idle、Sync とビルド対象外の段階では直前のコマンドも残さない。
            _ => {
                self.clear();
                return Err(Error::Argument);
            }
        };
        self.set(b"AT")?;
        self.add(prefix)?;
        match stage {
            #[cfg(feature = "bg95-mqtt")]
            MqttSetup => {
                let &(key, value) = mqtt_setting(setup_step);
                self.add(key)?;
                self.add(b"\",0")?;
                if setup_step % 2 == 0 {
                    self.add(b",")?;
                    if let Some(value) = value {
                        self.add(value)?;
                    } else {
                        self.decimal(cfg.keepalive_secs)?;
                    }
                }
            }
            #[cfg(feature = "bg95-ping")]
            Ping => {
                self.add(arg)?;
                self.add(PING_SUFFIX)?;
            }
            #[cfg(feature = "bg95-dns")]
            Dns => {
                self.add(arg)?;
                self.add(b"\"")?;
            }
            Apn => {
                self.add(arg)?;
                self.add(b"\",\"\",\"\",0")?;
            }
            #[cfg(feature = "bg95-mqtt")]
            Open => {
                self.add(cfg.host.get())?;
                self.add(b"\",")?;
                self.decimal(cfg.port)?;
            }
            #[cfg(feature = "bg95-mqtt")]
            Login => {
                self.add(cfg.login.get())?;
                self.add(b"\"")?;
            }
            #[cfg(feature = "bg95-mqtt")]
            Subscribe => {
                self.decimal(msg)?;
                self.add(b",\"")?;
                self.add(cfg.topic.get())?;
                self.add(b"\",0")?;
            }
            _ => {}
        }
        self.add(b"\r")
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn hostname_checks_label_and_total_lengths_separately() {
        let mut host = [b'a'; 65];
        assert!(hostname(&host[..63]));
        assert!(!hostname(&host[..64]));
        host[1] = b'.';
        assert!(hostname(&host[..64]));
        assert!(!hostname(&host));
        for bad in ["", ".a", "a.", "a..b", "a-.b", "a.-b", "a-", "123.45"] {
            assert!(!hostname(bad.as_bytes()), "{bad}");
        }
    }

    #[test]
    fn command_stages_match_selected_features() {
        use Stage::*;
        let profile = Profile::new();
        let mut tx = Command::new();
        for (stage, enabled) in [
            (Pdp, true),
            (Locate, cfg!(feature = "bg95-gnss")),
            (
                XtraRead,
                cfg!(any(feature = "bg95-xtra", feature = "bg95-xtra-init")),
            ),
            (XtraDownload, cfg!(feature = "bg95-xtra")),
            (Ufs, cfg!(feature = "bg95-ufs")),
            (
                XtraInject,
                cfg!(all(feature = "bg95-xtra", feature = "bg95-ufs")),
            ),
            (Close, cfg!(feature = "bg95-mqtt")),
            (Connection, cfg!(feature = "bg95-mqtt-check")),
            (Probe, cfg!(feature = "bg95-mqtt-check")),
            (Ping, cfg!(feature = "bg95-ping")),
            (Dns, cfg!(feature = "bg95-dns")),
            (Idle, false),
        ] {
            tx.set(b"AT\r").unwrap();
            let built = tx.build(stage, Priority::Wwan, &profile, 7, 0, b"sample");
            if enabled {
                assert_eq!(built, Ok(()), "{stage:?}");
                assert!(tx.get().starts_with(b"AT+") && tx.get().ends_with(b"\r"));
            } else {
                assert_eq!(built, Err(Error::Argument), "{stage:?}");
                assert!(tx.get().is_empty());
            }
        }
    }
}

// 診断 AT の送信完了後は、同じ領域の先頭に照会名、末尾 196 B に応答を保持する。
// 送信長は変えずに保ち、応答を UART へ再送しない。次の操作で再利用する。
#[cfg(feature = "bg95-remote")]
impl Command {
    const RESPONSE_START: usize = 255 - 196;

    pub(super) fn response(&self, len: u8) -> &[u8] {
        &self.data[Self::RESPONSE_START..Self::RESPONSE_START + usize::from(len)]
    }

    pub(super) fn append_response(&mut self, len: &mut u8, line: &[u8]) {
        let out = &mut self.data[Self::RESPONSE_START..];
        if *len != 0 {
            for _ in 0..2 {
                let Some(b) = out.get_mut(usize::from(*len)) else {
                    return;
                };
                *b = b'*';
                *len += 1;
            }
        }
        for &c in line {
            let Some(b) = out.get_mut(usize::from(*len)) else {
                break;
            };
            *b = match c {
                b'"' | b'\\' => b'*',
                32..=126 => c,
                _ => b'*',
            };
            *len += 1;
        }
    }

    pub(super) fn publish_response(&mut self, topic: &[u8], len: u8) -> Result<(), Error> {
        const PREFIX: &[u8] = b"AT+QMTPUBEX=0,0,0,0,\"";
        let start = PREFIX.len() + topic.len() + 3;
        let end = start + usize::from(len);
        if len == 0 || end + 2 > self.data.len() {
            return Err(Error::Argument);
        }
        // 33 B 以下の宛先なら、常に前から詰められる。AVR の汎用 memmove を避ける。
        if start > Self::RESPONSE_START {
            return Err(Error::Argument);
        }
        for i in 0..usize::from(len) {
            self.data[start + i] = self.data[Self::RESPONSE_START + i];
        }
        self.set(PREFIX)?;
        self.add(topic)?;
        self.add(b"\",\"")?;
        self.len = end as u8;
        self.add(b"\"\r")
    }
}
