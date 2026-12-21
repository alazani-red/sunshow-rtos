//! 事業者照会、選択要求と網状態の独立性を仮想 UART と単調時計で検証する。
use super::*;

#[test]
fn plmn_requires_five_or_six_ascii_digits() {
    for digits in ["00000", "00101", "001001", "999999"] {
        assert_eq!(
            Plmn::new(digits.as_bytes()).unwrap().as_bytes(),
            digits.as_bytes()
        );
    }
    for bad in [
        "",
        "1234",
        "1234567",
        "0010 ",
        "001a1",
        "1234\r",
        "００１０１",
        "12345\0",
    ] {
        assert_eq!(Plmn::new(bad.as_bytes()), None, "{bad:?}");
    }
}

#[test]
fn read_mode_and_optional_operator_only_after_ok() {
    let mut m = Modem::new();
    for (reply, mode, format, plmn) in [
        ("0", 0, None, None),
        ("1", 1, None, None),
        ("2", 2, None, None),
        ("4", 4, None, None),
        ("0,2", 0, Some(2), None),
        (r#"0,0,"Lab, Mobile",8"#, 0, Some(0), None),
        (r#"1,1,"00101",0"#, 1, Some(1), None),
        (r#"4,2,"00101",8"#, 4, Some(2), Plmn::new(b"00101")),
        (r#"0, 2, "001002", 9"#, 0, Some(2), Plmn::new(b"001002")),
        (r#"1,2,"001002""#, 1, Some(2), Plmn::new(b"001002")),
    ] {
        m.driver.request_operator().unwrap();
        assert_eq!(m.driver.select_operator(None), Err(Error::Busy));
        m.reply("+COPS: 2\r\nOK"); // 送信前の遅延応答
        assert_eq!(m.next().as_deref(), Some("AT+COPS?"));
        m.reply(&format!("AT+COPS?\r\n+COPS: {reply}\r\n+CEREG: 5"));
        assert_eq!(m.driver.operator(), None);
        assert!(m.driver.busy());
        m.reply("OK");
        assert_eq!(m.driver.operator(), Some(Operator { mode, format, plmn }));
        assert_eq!(m.driver.take_registration_urc(), Some(5));
        assert_eq!(m.driver.status().registration, None);
    }
    m.driver.start(Request::At).unwrap();
    m.finish();
    assert_eq!(m.driver.operator(), None);
}

#[test]
fn reject_bad_or_duplicate_values_without_reusing_a_prior_operator() {
    let mut m = Modem::new();
    for bad in [
        "",
        "+COPS: 3",
        "+COPS: 5,2",
        "+COPS: 0,3",
        "+COPS: 0,2,00101",
        "+COPS: 0,2,\"00101",
        "+COPS: 4,2,\"0010X\"",
        "+COPS: 4,2,\"0010\"",
        "+COPS: 4,2,\"0010123\"",
        "+COPS: 0,2,\"00101\",8,1",
        "+COPS: 0,2,\"00101\",X",
        "+COPS: 1\r\n+COPS: 0",
    ] {
        m.driver.request_operator().unwrap();
        m.until("AT+COPS?");
        m.reply(bad);
        assert!(m.driver.busy());
        m.reply("OK");
        assert_eq!(m.driver.status().error, Some(Error::Malformed), "{bad}");
        assert_eq!(m.driver.status().failed_at, Stage::OperatorRead);
        assert_eq!(m.driver.operator(), None);
    }
}

#[test]
fn changing_operator_invalidates_prior_observation_but_format_does_not() {
    let mut m = Modem::new();
    m.driver.start(Request::Net).unwrap();
    m.finish();
    m.driver.start(Request::Pdp).unwrap();
    m.finish();
    m.driver.numeric_operator_format().unwrap();
    assert_eq!(m.next().as_deref(), Some("AT+COPS=3,2"));
    m.reply("OK");
    assert_eq!(m.driver.status().registration, Some(5));
    assert_eq!(m.driver.status().attached, Some(true));
    assert_eq!(m.driver.status().pdp, Some(true));
    for (value, command) in [
        (Plmn::new(b"00101"), r#"AT+COPS=4,2,"00101""#),
        (Plmn::new(b"001002"), r#"AT+COPS=4,2,"001002""#),
        (None, "AT+COPS=0"),
    ] {
        m.driver.select_operator(value).unwrap();
        assert_eq!(m.driver.request_operator(), Err(Error::Busy));
        assert_eq!(m.next().as_deref(), Some(command));
        m.advance(179_000);
        m.reply("+CEREG: 2");
        assert!(m.driver.busy());
        m.reply("OK");
        assert_eq!(m.driver.status().error, None);
        assert_eq!(m.driver.status().registration, None);
        assert_eq!(m.driver.status().attached, None);
        assert_eq!(m.driver.status().csq, None);
        assert_eq!(m.driver.status().pdp, None);
        assert_eq!(m.driver.take_registration_urc(), Some(2));
        assert_eq!(m.driver.operator(), None);
        assert_eq!(m.next(), None);
    }
}

#[test]
fn terminal_error_loss_and_reset_do_not_expose_partial_values() {
    for (fault, error) in [
        ("ERROR", Error::Response),
        ("+CME ERROR: 30", Error::Cme(30)),
        ("RDY", Error::Reset),
        ("rx", Error::Rx),
        ("+COPS: \u{1}", Error::Malformed),
    ] {
        let mut m = Modem::new();
        m.driver.request_operator().unwrap();
        m.until("AT+COPS?");
        m.reply("+COPS: 4,2,\"00101\",8");
        if fault == "rx" {
            m.driver.rx_fault();
        } else {
            m.reply(fault);
        }
        assert_eq!(m.driver.status().error, Some(error));
        assert_eq!(m.driver.operator(), None);
        if !matches!(error, Error::Response | Error::Cme(_)) {
            assert_eq!(m.driver.select_operator(None), Err(Error::Unverified));
        }
        m.driver.reset_transport();
        assert_eq!(m.driver.operator(), None);
    }
}

#[test]
fn response_deadline_wraps_and_late_ok_cannot_cross_resync() {
    for stage in [
        Stage::OperatorRead,
        Stage::OperatorSelect,
        Stage::OperatorFormat,
    ] {
        let mut m = Modem::new();
        m.advance(u32::MAX - 100);
        let start = m.now;
        match stage {
            Stage::OperatorRead => m.driver.request_operator(),
            Stage::OperatorSelect => m.driver.select_operator(Plmn::new(b"00101")),
            _ => m.driver.numeric_operator_format(),
        }
        .unwrap();
        m.until("AT+COPS");
        m.reply("+COPS: 4,2,\"00101\",8");
        m.advance(179_999 - m.now.wrapping_sub(start));
        assert!(m.driver.busy());
        m.advance(1);
        assert_eq!(m.driver.status().error, Some(Error::Timeout));
        assert_eq!(m.driver.status().failed_at, stage);
        assert_eq!(m.driver.operator(), None);
        assert_eq!(m.driver.request_operator(), Err(Error::Unverified));
        m.driver.start(Request::At).unwrap();
        assert_eq!(m.next().as_deref(), Some("AT+CFUN?"));
        m.reply("OK");
        assert!(m.driver.busy());
        m.reply("+CFUN: 1\r\nOK");
        m.finish();
        assert_eq!(m.driver.status().error, None);
        assert_eq!(m.driver.operator(), None);
    }
}

#[cfg(feature = "bg95-mqtt")]
#[test]
fn query_during_mqtt_keeps_downlink_and_blocks_reselection() {
    let mut m = Modem::new();
    m.connect();
    assert_eq!(m.driver.select_operator(None), Err(Error::Busy));
    m.driver.request_operator().unwrap();
    m.until("AT+COPS?");
    m.reply("+COPS: 0,2,\"001002\",8\r\n+QMTRECV: 0,0,\"lab/set\",\"a\"\r\nOK");
    assert_eq!(m.driver.operator().unwrap().plmn, Plmn::new(b"001002"));
    assert_eq!(m.driver.read_message(), Some((&b"lab/set"[..], &b"a"[..])));
    assert!(m.driver.status().subscribed);
    m.driver.power_lost();
    assert_eq!(m.driver.operator(), None);
}
