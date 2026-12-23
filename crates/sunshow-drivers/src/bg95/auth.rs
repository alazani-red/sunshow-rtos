//! 接続先と認証値の選択・供給は呼出し側が行う。
//! 認証情報は Debug を実装する Request、Status、Error に保持しない。
use super::{Driver, Error, valid};
#[cfg(feature = "bg95-apn-auth")]
use super::{Job, Stage};

#[cfg(feature = "bg95-apn-auth")]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ApnAuth {
    None = 0,
    Pap = 1,
    Chap = 2,
    PapOrChap = 3,
}

#[cfg(feature = "bg95-mqtt-auth")]
pub struct MqttLogin<'a> {
    pub username: &'a [u8],
    /// None なら省略、Some(b"") なら空パスワードを明示する。
    pub password: Option<&'a [u8]>,
}

impl Driver {
    #[cfg(feature = "bg95-apn-auth")]
    /// CID 1、IPv4 の APN を設定する。認証方式は空の資格情報でも省略しない。
    /// APN は 1〜72 B、ユーザー名とパスワードは各 0〜128 B、合計 167 B まで。
    pub fn set_apn(
        &mut self,
        apn: &[u8],
        username: &[u8],
        password: &[u8],
        auth: ApnAuth,
    ) -> Result<(), Error> {
        let e = &mut self.engine;
        e.require_idle()?;
        if e.wanted || e.session {
            return Err(Error::Offline);
        }
        // CR と固定部で 25 B。送信領域を書き換える前に全項目を検査する。
        if apn.len() > 72
            || username.len() > 128
            || password.len() > 128
            || apn.len() + username.len() + password.len() > 167
            || !valid(apn)
            || (!username.is_empty() && !valid(username))
            || (!password.is_empty() && !valid(password))
        {
            return Err(Error::Argument);
        }
        e.tx.set(b"AT+QICSGP=1,1,\"")?;
        e.tx.add(apn)?;
        e.tx.add(b"\",\"")?;
        e.tx.add(username)?;
        e.tx.add(b"\",\"")?;
        e.tx.add(password)?;
        e.tx.add(&[b'"', b',', b'0' + auth as u8, b'\r'])?;
        e.begin(Job::Single);
        e.arm(Stage::Apn, 0);
        Ok(())
    }

    #[cfg(feature = "bg95-mqtt-auth")]
    /// 接続先と認証値を一緒に設定する。再接続でも同じ内容を使う。
    /// ユーザー名は必須、パスワードとの合計は 120 B 以下。
    pub fn configure_authenticated(
        &mut self,
        host: &[u8],
        port: u16,
        id: &[u8],
        topic: &[u8],
        probe: &[u8],
        login: MqttLogin<'_>,
    ) -> Result<(), Error> {
        let password = login.password.unwrap_or_default();
        if login.username.len() > 120
            || password.len() > 120 - login.username.len()
            || !valid(login.username)
            || (!password.is_empty() && !valid(password))
        {
            return Err(Error::Argument);
        }
        // configure で接続先を検査して旧設定を消去。検査済みの 3 欄と区切り
        // 2 個は最大 48 + 120 + 6 B。再接続時の追加領域や再検査は不要。
        self.configure(host, port, id, topic, probe)?;
        let fields = &mut self.engine.cfg.login;
        fields.add(b"\",\"")?;
        fields.add(login.username)?;
        if let Some(password) = login.password {
            fields.add(b"\",\"")?;
            fields.add(password)?;
        }
        Ok(())
    }

    #[cfg(feature = "bg95-apn-auth")]
    /// CGDCONT で CID 1 の IPv4 と APN（1〜72 B）だけを設定する。
    /// 認証設定と PDP の有効化は行わない。完了は Stage::Apn の終端応答で判定する。
    pub fn set_pdp_context(&mut self, apn: &[u8]) -> Result<(), Error> {
        let e = &mut self.engine;
        e.require_idle()?;
        if e.wanted || e.session {
            return Err(Error::Offline);
        }
        if apn.len() > 72 || !valid(apn) {
            return Err(Error::Argument);
        }
        e.tx.set(b"AT+CGDCONT=1,\"IP\",\"")?;
        e.tx.add(apn)?;
        e.tx.add(b"\"\r")?;
        e.begin(Job::Single);
        e.arm(Stage::Apn, 0);
        Ok(())
    }
}
