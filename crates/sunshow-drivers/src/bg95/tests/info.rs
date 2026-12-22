//! 仮想 UART だけで個別照会と通常の非同期通知の共存を確認する。
use super::*;

#[cfg(feature = "bg95-identity")]
mod identity {
    use super::*;
    use Identity::*;

    #[test]
    fn one_field_per_request_until_the_terminal_ok() {
        let mut m = Modem::new();
        for (field, cmd, line, value) in [
            (Imei, "AT+GSN", "000000000000001", "000000000000001"),
            (
                Revision,
                "AT+QGMR",
                "BG95M3LAR02A03_01.015",
                "BG95M3LAR02A03_01.015",
            ),
            (
                Iccid,
                "AT+QCCID",
                "+QCCID: 1111111111111111111F",
                "1111111111111111111",
            ),
            (
                Iccid,
                "AT+QCCID",
                "+QCCID: 00000000000000000001",
                "00000000000000000001",
            ),
            (Imsi, "AT+CIMI", "222222222222222", "222222222222222"),
            (
                Msisdn,
                "AT+CNUM",
                r#"+CNUM: "123456789,abc","+333333333333333",145"#,
                "333333333333333",
            ),
            (
                Msisdn,
                "AT+CNUM",
                r#"+CNUM: ,"0123456789",129,,4,0"#,
                "0123456789",
            ),
        ] {
            m.driver.request_identity(field).unwrap();
            assert_eq!(m.driver.request_identity(field), Err(Error::Busy));
            m.reply("123456789012345\r\nOK");
            assert_eq!(m.next().as_deref(), Some(cmd));
            m.reply(cmd);
            m.reply("RING\r\n+CSQ: 18,99");
            m.reply(line);
            m.reply("+CEREG: 5\r\n+QIURC: \"pdpdeact\",1");
            assert_eq!(m.driver.identity(field), None);
            m.reply("OK");
            assert!(!m.driver.busy());
            assert_eq!(m.driver.status().error, None);
            assert_eq!(m.driver.identity(field), Some(value.as_bytes()));
            assert_eq!(m.driver.take_registration_urc(), Some(5));
            assert_eq!(m.driver.tx_byte(), None);
            #[cfg(feature = "bg95-remote")]
            assert!(m.driver.diagnostic_response().is_empty());
        }
        assert_eq!(m.driver.identity(Imei), None);
        m.driver.start(Request::At).unwrap();
        m.finish();
        assert_eq!(m.driver.identity(Msisdn), None);
    }

    #[test]
    fn msisdn_can_be_absent_or_have_multiple_entries() {
        let mut m = Modem::new();
        m.driver.request_identity(Msisdn).unwrap();
        m.until("AT+CNUM");
        m.reply("+CNUM: ,\"+012345678\",145\r\n+CNUM: ,\"111111111\",129\r\nOK");
        assert_eq!(m.driver.identity(Msisdn), Some(&b"012345678"[..]));
        m.driver.request_identity(Msisdn).unwrap();
        m.until("AT+CNUM");
        m.reply("OK");
        assert_eq!(m.driver.status().error, None);
        assert_eq!(m.driver.identity(Msisdn), None);
    }

    #[test]
    fn reject_wrong_fields_lengths_duplicates_and_injection() {
        let mut m = Modem::new();
        for (field, bad) in [
            (Imei, ""),
            (Imei, "00000000000000"),
            (Imei, "0000000000000000"),
            (Imei, "12345678901234X"),
            (Imei, "000000000000001\r\n000000000000002"),
            (Imsi, "12345"),
            (Imsi, "+QCCID: 1111111111111111111F"),
            (Iccid, "1111111111111111111"),
            (Iccid, "+QCCID: 1111111111111111111X"),
            (Revision, "PB DONE\r\nRING"),
            (Revision, "BG95M3,123"),
            (Msisdn, r#"+CNUM: "123456789","12a34",145"#),
            (Msisdn, r#"+CNUM: ,"+1234567890123456",145"#),
            (Msisdn, r#"+CNUM: ,"123456789""#),
        ] {
            m.driver.request_identity(field).unwrap();
            m.next().unwrap();
            m.reply(bad);
            assert!(m.driver.busy());
            m.reply("OK");
            assert_eq!(m.driver.status().error, Some(Error::Malformed), "{bad}");
            assert_eq!(m.driver.status().failed_at, Stage::Identity);
            assert_eq!(m.driver.identity(field), None);
        }
    }

    #[test]
    fn errors_discard_data_and_unknown_termination_requires_sync() {
        for (fault, err) in [
            ("+CME ERROR: 10", Error::Cme(10)),
            ("ERROR", Error::Response),
            ("RDY", Error::Reset),
            ("timeout", Error::Timeout),
            ("rx", Error::Rx),
            ("+QCCID: \u{1}", Error::Malformed),
        ] {
            let mut m = Modem::new();
            m.driver.request_identity(Imei).unwrap();
            m.until("AT+GSN");
            m.reply("000000000000001");
            match fault {
                "timeout" => m.advance(5_001),
                "rx" => m.driver.rx_fault(),
                _ => m.reply(fault),
            }
            assert_eq!(m.driver.status().error, Some(err));
            assert_eq!(m.driver.identity(Imei), None);
            if !matches!(err, Error::Cme(_) | Error::Response) {
                assert_eq!(m.driver.request_identity(Imei), Err(Error::Unverified));
                m.driver.start(Request::At).unwrap();
                assert_eq!(m.next().as_deref(), Some("AT+CFUN?"));
                m.reply("OK");
                assert!(m.driver.busy());
                m.reply("+CFUN: 1\r\nOK");
                m.finish();
            }
            m.driver.reset_transport();
            assert_eq!(m.driver.identity(Imei), None);
        }
    }

    #[cfg(feature = "bg95-mqtt")]
    #[test]
    fn downlink_remains_available_during_query() {
        let mut m = Modem::new();
        m.connect();
        m.driver.request_identity(Imei).unwrap();
        m.until("AT+GSN");
        m.reply("000000000000001\r\n+QMTRECV: 0,0,\"lab/set\",\"a\"\r\nOK");
        assert_eq!(m.driver.read_message(), Some((&b"lab/set"[..], &b"a"[..])));
        assert!(m.driver.status().subscribed);
        assert!(m.driver.identity(Imei).is_some());
        m.driver.power_lost();
        assert_eq!(m.driver.identity(Imei), None);
    }
}

#[cfg(feature = "bg95-temperature")]
#[test]
fn qtemp_signed_fixed_point_and_optional_fourth_channel() {
    let mut m = Modem::new();
    for (line, expected) in [
        (
            " -327.68, +327.67, -0.01, +0.00 ",
            Temperature {
                pmic: i16::MIN,
                xo: i16::MAX,
                pa: -1,
                extra: Some(0),
            },
        ),
        (
            "-5.25,0, +31.5",
            Temperature {
                pmic: -525,
                xo: 0,
                pa: 3150,
                extra: None,
            },
        ),
        (
            "24,21,21,22",
            Temperature {
                pmic: 2400,
                xo: 2100,
                pa: 2100,
                extra: Some(2200),
            },
        ),
    ] {
        m.driver.request_temperature().unwrap();
        assert_eq!(m.driver.request_temperature(), Err(Error::Busy));
        assert_eq!(m.next().as_deref(), Some("AT+QTEMP"));
        m.reply(&format!(
            "AT+QTEMP\r\n+QTEMP: {line}\r\n+QIURC: \"pdpdeact\",1"
        ));
        assert_eq!(m.driver.temperature(), None);
        m.reply("OK");
        assert_eq!(m.driver.temperature(), Some(expected));
        m.driver.rx_fault();
        assert_eq!(m.driver.temperature(), None);
        m.driver.reset_transport();
    }
}

#[cfg(feature = "bg95-temperature")]
#[test]
fn qtemp_requires_a_complete_unambiguous_reading() {
    let mut m = Modem::new();
    for line in [
        "",
        "1,2",
        "1,2,",
        "1,2,3,",
        "1,2,3,4,5",
        "-,1,2",
        "1.234,2,3",
        "327.68,0,1",
        "1,-327.69,0",
        "1,4294967296,0",
        "1,2,3\r\n+QTEMP: 1,2,3",
    ] {
        m.driver.request_temperature().unwrap();
        m.until("AT+QTEMP");
        m.reply(&format!("+QTEMP: {line}\r\nOK"));
        assert_eq!(m.driver.status().error, Some(Error::Malformed), "{line}");
        assert_eq!(m.driver.temperature(), None);
    }
    m.driver.request_temperature().unwrap();
    m.until("AT+QTEMP");
    m.reply("+QTEMP: 1,2,3\r\nERROR");
    assert_eq!(m.driver.temperature(), None);
}
