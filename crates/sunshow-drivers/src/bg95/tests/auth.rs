//! 架空の接続情報だけを使い、認証付きの AT 行と再設定時の挙動を検査する。
use super::*;

#[cfg(feature = "bg95-apn-auth")]
mod apn {
    use super::*;

    #[test]
    fn always_sends_the_auth_mode_even_with_empty_fields() {
        let mut m = Modem::new();
        for (auth, field, code) in [
            (ApnAuth::None, "", 0),
            (ApnAuth::Pap, "test", 1),
            (ApnAuth::Chap, "test", 2),
            (ApnAuth::PapOrChap, "", 3),
        ] {
            let value = field.as_bytes();
            m.driver.set_apn(b"apn", value, value, auth).unwrap();
            assert_eq!(
                m.next().unwrap(),
                format!(r#"AT+QICSGP=1,1,"apn","{field}","{field}",{code}"#)
            );
            m.reply("OK");
            assert!(!m.driver.busy());
            assert_eq!(m.driver.status().error, None);
        }
    }

    #[test]
    fn validates_all_fields_before_sending_and_accepts_a_full_line() {
        let mut m = Modem::new();
        for (apn, user, pass) in [
            (&b""[..], &b"u"[..], &b"p"[..]),
            (&[b'a'; 73], b"u", b"p"),
            (b"a", &[b'u'; 129], b"p"),
            (b"a", b"u", &[b'p'; 129]),
            (&[b'a'; 72], &[b'u'; 48], &[b'p'; 48]),
            (b"a\rAT", b"u", b"p"),
            (b"a", b"u\"", b"p"),
            (b"a", b"u", b"p\\"),
        ] {
            assert_eq!(
                m.driver.set_apn(apn, user, pass, ApnAuth::Pap),
                Err(Error::Argument)
            );
            assert!(!m.driver.busy());
            assert_eq!(m.driver.tx_byte(), None);
        }
        m.driver
            .set_apn(b"a", &[b'u'; 128], &[b'p'; 38], ApnAuth::PapOrChap)
            .unwrap();
        assert_eq!(
            m.next().unwrap(),
            format!(
                r#"AT+QICSGP=1,1,"a","{}","{}",3"#,
                "u".repeat(128),
                "p".repeat(38)
            )
        );
        m.reply("ERROR");
        assert_eq!(m.driver.status().failed_at, Stage::Apn);
        assert_eq!(m.driver.status().error, Some(Error::Response));
    }

    #[test]
    fn refuses_to_change_apn_during_an_operation_or_after_rx_loss() {
        let mut m = Modem::new();
        let set = |d: &mut Driver| d.set_apn(b"apn", b"u", b"p", ApnAuth::Chap);
        m.driver.start(Request::At).unwrap();
        assert_eq!(set(&mut m.driver), Err(Error::Busy));
        m.finish();
        #[cfg(feature = "bg95-mqtt")]
        {
            m.connect();
            assert_eq!(set(&mut m.driver), Err(Error::Offline));
            assert!(m.driver.status().subscribed);
            m.driver.reset_transport();
        }
        m.driver.rx_fault();
        assert_eq!(set(&mut m.driver), Err(Error::Unverified));
        assert_eq!(m.driver.tx_byte(), None);
    }
}

#[cfg(feature = "bg95-mqtt-auth")]
mod mqtt {
    use super::*;

    fn configure(d: &mut Driver, username: &[u8], password: Option<&[u8]>) -> Result<(), Error> {
        d.configure_authenticated(
            b"broker.test",
            1883,
            b"unit",
            b"lab/set",
            b"",
            MqttLogin { username, password },
        )
    }

    #[test]
    fn omitted_password_and_empty_password_are_distinct() {
        for (password, expected) in [
            (None, r#"AT+QMTCONN=0,"unit","user""#),
            (Some(&b""[..]), r#"AT+QMTCONN=0,"unit","user","""#),
        ] {
            let mut m = Modem::new();
            configure(&mut m.driver, b"user", password).unwrap();
            m.driver.start(Request::Connect).unwrap();
            assert_eq!(m.until("AT+QMTCONN="), expected);
            m.reply("OK");
            assert_eq!(m.driver.status().stage, Stage::Login);
            m.reply("+QMTCONN: 0,0,4");
            assert_eq!(m.driver.status().error, Some(Error::Mqtt(4)));
            assert!(!m.driver.status().subscribed);
            assert_eq!(m.next(), None);
        }
    }

    #[test]
    fn invalid_updates_keep_the_previous_login_and_reset_preserves_it() {
        let mut m = Modem::new();
        configure(&mut m.driver, &[b'u'; 60], Some(&[b'p'; 60])).unwrap();
        for (user, pass) in [
            (&b""[..], &b"p"[..]),
            (b"u\r", b"p"),
            (b"u", b"p\nAT"),
            (b"u\"", b"p"),
            (b"u", b"p\\"),
            (&[b'u'; 60], &[b'p'; 61]),
        ] {
            assert_eq!(
                configure(&mut m.driver, user, Some(pass)),
                Err(Error::Argument)
            );
            assert_eq!(m.driver.tx_byte(), None);
        }
        for req in [Request::Connect, Request::ConnectActive] {
            m.driver.start(req).unwrap();
            assert_eq!(
                m.until("AT+QMTCONN="),
                format!(
                    r#"AT+QMTCONN=0,"unit","{}","{}""#,
                    "u".repeat(60),
                    "p".repeat(60)
                )
            );
            m.reply("OK\r\n+QMTCONN: 0,0,0");
            m.finish();
            assert!(m.driver.status().subscribed);
            assert_eq!(configure(&mut m.driver, b"other", None), Err(Error::Busy));
            m.driver.reset_transport();
        }
        m.configure(b"");
        m.driver.start(Request::Connect).unwrap();
        let cmd = m.until("AT+QMTCONN=");
        assert_eq!(cmd, r#"AT+QMTCONN=0,"unit""#);
        m.answer(&cmd);
        m.finish();
        assert!(m.driver.status().subscribed);
    }
}

#[cfg(feature = "bg95-mqtt-auth")]
#[test]
fn longest_login_is_reused_by_automatic_reconnect() {
    let mut m = Modem::new();
    let id = [b'i'; 48];
    let login = MqttLogin {
        username: &[b'u'; 60],
        password: Some(&[b'p'; 60]),
    };
    m.driver
        .configure_authenticated(b"broker.test", 1883, &id, b"lab/set", b"", login)
        .unwrap();
    let expected = format!(
        r#"AT+QMTCONN=0,"{}","{}","{}""#,
        "i".repeat(48),
        "u".repeat(60),
        "p".repeat(60)
    );
    assert_eq!(expected.len() + 1, 190);
    let mut requests = std::vec![Request::ConnectActive];
    if cfg!(feature = "bg95-mqtt-check") {
        requests.push(Request::Check);
    }
    for request in requests {
        m.driver.start(request).unwrap();
        // 模擬した QMTCONN? は未接続を返すため、Check は再接続に進む。
        assert_eq!(m.until("AT+QMTCONN="), expected);
        m.reply(&expected);
        m.reply("OK\r\n+QMTCONN: 0,0,0");
        m.finish();
        assert!(m.driver.status().subscribed);
        #[cfg(feature = "bg95-remote")]
        assert!(m.driver.diagnostic_response().is_empty());
    }
}
