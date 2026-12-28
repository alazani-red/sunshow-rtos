//! 仮想 UART と単調時計だけで AT 要求、応答、割込み通知を再現する。
#[cfg(any(feature = "bg95-apn-auth", feature = "bg95-mqtt-auth"))]
mod auth;
#[cfg(any(feature = "bg95-identity", feature = "bg95-temperature"))]
mod info;
#[cfg(feature = "bg95-operator")]
mod operator;

use super::*;
use std::{format, string::String, vec::Vec};

// 無効な機能は送信待ちも副作用も残さず拒否し、基本操作はそのまま使える。
#[cfg(not(all(
    feature = "bg95-xtra",
    feature = "bg95-ufs",
    feature = "bg95-mqtt-check",
    feature = "bg95-ping",
    feature = "bg95-dns"
)))]
#[test]
fn disabled_requests_never_reach_the_uart() {
    use Request::*;
    let mut m = Modem::new();
    let mut reject = |request| {
        assert_eq!(m.driver.start(request), Err(Error::Argument), "{request:?}");
        assert!(!m.driver.busy());
        assert_eq!(m.driver.tx_byte(), None);
        assert_eq!(m.driver.status().error, None);
    };
    #[cfg(not(feature = "bg95-gnss"))]
    {
        reject(Mode);
        reject(Restore);
    }
    #[cfg(not(feature = "bg95-ping"))]
    reject(Ping(b"192.0.2.1"));
    #[cfg(not(feature = "bg95-dns"))]
    reject(Dns(b"broker.test"));
    #[cfg(not(feature = "bg95-mqtt"))]
    {
        reject(MqttSetup {
            keepalive_secs: 180,
        });
        reject(Connect);
        reject(ConnectActive);
        reject(Subscribe);
        reject(Publish(b"body"));
        reject(PublishQos1 {
            topic: b"lab/data",
            payload: b"body",
        });
        reject(Disconnect);
    }
    #[cfg(not(feature = "bg95-mqtt-check"))]
    reject(Check);
    #[cfg(not(feature = "bg95-ufs"))]
    reject(Ufs);
    #[cfg(not(all(feature = "bg95-xtra", feature = "bg95-ufs")))]
    reject(XtraInject);
    #[cfg(not(feature = "bg95-xtra"))]
    {
        reject(XtraStatus);
        reject(XtraEnable);
        reject(XtraAuto(true));
        reject(XtraReboot);
        reject(XtraRefresh);
    }
    m.driver.start(Net).unwrap();
    m.finish();
    assert_eq!(m.driver.status().attached, Some(true));
    assert_eq!(m.driver.status().error, None);
}

#[cfg(feature = "bg95-mqtt")]
#[test]
fn discard_overlong_line_once_then_receive_next_message() {
    let mut d = Driver::new();
    for _ in 0..LINE_BYTES {
        d.rx_byte(b'x');
    }
    assert_eq!(d.status().rx_errors, 0);
    d.rx_byte(b'x');
    assert_eq!(d.status().rx_errors, 1);
    for &byte in b"tail\n+QMTRECV: 0,0,\"q\",\"a\"\r\n" {
        d.rx_byte(byte);
    }
    assert_eq!(d.status().rx_errors, 1);
    assert_eq!(d.read_message(), Some((&b"q"[..], &b"a"[..])));
    assert!(d.read_message().is_none());
}

const POSITION: &str =
    "+QGPSLOC: 123456.0,35.12345,139.12345,1.2,42.0,3,000.00,0.0,0.0,201226,08\r\nOK";

struct Modem {
    driver: Driver,
    now: u32,
    commands: Vec<String>,
    gnss_priority: bool,
    running: bool,
    online: bool,
}

impl Modem {
    fn new() -> Self {
        let mut driver = Driver::new();
        driver.poll(0);
        Self {
            driver,
            now: 0,
            commands: Vec::new(),
            gnss_priority: false,
            running: false,
            online: false,
        }
    }

    fn advance(&mut self, ms: u32) {
        self.now = self.now.wrapping_add(ms);
        self.driver.poll(self.now);
    }

    fn reply(&mut self, lines: &str) {
        for b in format!("\r\n{lines}\r\n").bytes() {
            self.driver.rx_byte(b);
        }
        self.advance(1);
    }

    // UART が書き込み可能になるまで、同じ先頭バイトが保持されることも検査する。
    fn next(&mut self) -> Option<String> {
        for _ in 0..2_000 {
            self.advance(10);
            if !self.driver.busy() {
                assert_eq!(self.driver.tx_byte(), None);
                return None;
            }
            if self.driver.tx_byte().is_none() {
                self.advance(90);
                continue;
            }
            let mut line = String::new();
            while let Some(b) = self.driver.tx_byte() {
                assert_eq!(self.driver.tx_byte(), Some(b));
                self.driver.tx_sent();
                if b == b'\r' {
                    assert!(self.commands.len() < 100, "AT loop: {:?}", self.commands);
                    self.commands.push(line.clone());
                    return Some(line);
                }
                assert!(b.is_ascii_graphic() || b == b' ');
                assert!(line.len() < 256);
                line.push(b as char);
            }
            panic!("missing CR: {line}");
        }
        panic!("driver did not finish: {:?}", self.commands);
    }

    // 正常経路の応答。異常系は until で対象コマンドを取り出してから手動で注入する。
    fn answer(&mut self, cmd: &str) {
        let response = match cmd {
            "AT" | "AT+CMEE=1" => "OK",
            "AT+CPIN?" => "+CPIN: READY\r\nOK",
            "AT+CFUN?" => "+CFUN: 1\r\nOK",
            "AT+CEREG?" => "+CEREG: 2,5\r\nOK",
            "AT+CGATT?" => "+CGATT: 1\r\nOK",
            "AT+CSQ" => "+CSQ: 18,99\r\nOK",
            "AT+QIACT?" => "+QIACT: 1,1,1,\"192.0.2.1\"\r\nOK",
            "AT+QGPSCFG=\"priority\"" if self.gnss_priority => "+QGPSCFG: \"priority\",0,1\r\nOK",
            "AT+QGPSCFG=\"priority\"" => "+QGPSCFG: \"priority\",1,3\r\nOK",
            "AT+QGPSCFG=\"priority\",0,0" => {
                self.gnss_priority = true;
                "OK"
            }
            "AT+QGPSCFG=\"priority\",1,0" => {
                self.gnss_priority = false;
                "OK"
            }
            "AT+QGPS?" if self.running => "+QGPS: 1\r\nOK",
            "AT+QGPS?" => "+QGPS: 0\r\nOK",
            "AT+QGPS=1" => {
                assert!(!self.running);
                self.running = true;
                "OK"
            }
            "AT+QGPSLOC=2" if self.running => POSITION,
            "AT+QGPSEND" => {
                self.running = false;
                "OK"
            }
            "AT+QMTOPEN=0,\"broker.test\",1883" => "OK\r\n+QMTOPEN: 0,0",
            "AT+QMTCONN=0,\"unit\"" => {
                self.online = true;
                "OK\r\n+QMTCONN: 0,0,0"
            }
            "AT+QMTCONN?" if self.online => "+QMTCONN: 0,3\r\nOK",
            "AT+QMTCONN?" => "OK",
            "AT+QMTCLOSE=0" => {
                self.online = false;
                "OK\r\n+QMTCLOSE: 0,0"
            }
            _ if cmd.starts_with("AT+QMTSUB=0,") => {
                let id = message_id(cmd);
                assert_eq!(cmd, format!("AT+QMTSUB=0,{id},\"lab/set\",0"));
                return self.reply(&format!("OK\r\n+QMTSUB: 0,{id},0,0"));
            }
            _ if cmd.starts_with("AT+QMTPUBEX=0,") => {
                let id = message_id(cmd);
                assert!(cmd.starts_with(&format!("AT+QMTPUBEX=0,{id},1,0,\"lab/probe\",")));
                return self.reply(&format!("OK\r\n+QMTPUB: 0,{id},0"));
            }
            _ => panic!("unexpected command: {cmd}"),
        };
        self.reply(response);
    }

    fn until(&mut self, prefix: &str) -> String {
        while let Some(cmd) = self.next() {
            if cmd.starts_with(prefix) {
                return cmd;
            }
            self.answer(&cmd);
        }
        panic!(
            "missing {prefix}: {:?}, {:?}",
            self.commands,
            self.driver.status().error
        );
    }

    fn finish(&mut self) {
        while let Some(cmd) = self.next() {
            self.answer(&cmd);
        }
    }

    fn count(&self, prefix: &str) -> usize {
        self.commands
            .iter()
            .filter(|s| s.starts_with(prefix))
            .count()
    }

    #[cfg(feature = "bg95-gnss")]
    fn locate(&mut self, priority: Priority) -> u16 {
        self.driver
            .request_fix(
                priority,
                self.now.wrapping_add(10_000),
                self.now.wrapping_add(30_000),
            )
            .unwrap()
    }

    #[cfg(feature = "bg95-mqtt")]
    fn configure(&mut self, probe: &[u8]) {
        self.driver
            .configure(b"broker.test", 1883, b"unit", b"lab/set", probe)
            .unwrap();
    }

    #[cfg(feature = "bg95-mqtt")]
    fn connect(&mut self) {
        #[cfg(feature = "bg95-mqtt-check")]
        self.configure(b"lab/probe");
        #[cfg(not(feature = "bg95-mqtt-check"))]
        self.configure(b"");
        #[cfg(feature = "bg95-pdp-query")]
        self.driver.start(Request::Connect).unwrap();
        #[cfg(not(feature = "bg95-pdp-query"))]
        self.driver.start_session(Request::ConnectActive).unwrap();
        self.finish();
        let s = self.driver.status();
        assert_eq!(s.error, None);
        assert!(s.connected && s.subscribed);
        assert_eq!(self.count("AT+QMTSUB="), 1);
        self.commands.clear();
    }
}

fn message_id(cmd: &str) -> u16 {
    let id: u16 = cmd.split(',').nth(1).unwrap().parse().unwrap();
    assert_ne!(id, 0);
    id
}

#[test]
fn at_is_serial_and_handles_fragmented_echo() {
    let mut m = Modem::new();
    m.driver.start(Request::At).unwrap();
    assert!(m.driver.start(Request::Net).is_err());
    assert_eq!(m.next().as_deref(), Some("AT"));
    for b in b"AT\r\r\nO" {
        m.driver.rx_byte(*b);
        m.advance(1);
    }
    assert!(m.driver.busy());
    for b in b"K\r\n" {
        m.driver.rx_byte(*b);
    }
    m.finish();
    assert_eq!(m.driver.status().error, None);
}

#[cfg(feature = "bg95-mqtt")]
#[test]
fn invalid_profile_never_reaches_the_uart() {
    let mut m = Modem::new();
    for host in [&b""[..], b"bad\rAT", b"bad\"host", &[b'x'; 65]] {
        let result = m.driver.configure(host, 1883, b"unit", b"lab/set", b"");
        assert_eq!(result, Err(Error::Argument));
        assert_eq!(m.driver.tx_byte(), None);
    }
    for probe in [b"lab/#", b"lab/+"] {
        let result = m
            .driver
            .configure(b"broker.test", 1883, b"unit", b"lab/set", probe);
        assert_eq!(result, Err(Error::Argument));
    }
}

#[test]
fn lost_or_damaged_at_response_is_not_success() {
    for fault in [false, true] {
        let mut m = Modem::new();
        m.driver.start(Request::At).unwrap();
        m.until("AT");
        if fault {
            m.driver.rx_fault();
            m.reply("OK");
        }
        m.advance(60_000);
        assert!(!m.driver.busy());
        let expected = if fault { Error::Rx } else { Error::Timeout };
        assert_eq!(m.driver.status().error, Some(expected));
    }
}

#[test]
fn idle_rx_loss_is_visible_until_next_request_and_requires_sync() {
    let mut m = Modem::new();
    m.driver.rx_fault();
    assert_eq!(m.driver.status().error, Some(Error::Rx));
    assert_eq!(m.driver.status().failed_at, Stage::Idle);
    m.reply("");
    m.driver.start(Request::At).unwrap();
    assert_eq!(m.driver.status().stage, Stage::Sync);
    m.finish();
    assert_eq!(m.driver.status().error, None);
}

#[cfg(feature = "bg95-rssi")]
#[test]
fn standalone_signal_is_one_fresh_sample_without_registration_queries() {
    let mut m = Modem::new();
    m.driver.start_session(Request::Net).unwrap();
    m.finish();
    assert_eq!(m.driver.status().csq, Some(18));
    for (lines, expected, error) in [
        ("+CSQ: 99,99\r\nOK", Some(99), None),
        ("OK", None, None),
        ("+CSQ: 0,0\r\nOK", Some(0), None),
        ("ERROR", None, Some(Error::Response)),
        ("+CSQ: 32,99\r\nOK", None, Some(Error::Malformed)),
    ] {
        m.driver.start_session(Request::Rssi).unwrap();
        assert_eq!(m.driver.status().csq, None);
        assert_eq!(m.driver.start_session(Request::Net), Err(Error::Busy));
        assert_eq!(m.next().as_deref(), Some("AT+CSQ"));
        m.reply(lines);
        assert!(!m.driver.busy());
        let s = m.driver.status();
        assert_eq!((s.csq, s.error), (expected, error));
        assert_eq!((s.registration, s.attached), (Some(5), Some(true)));
    }
}

#[test]
fn csq_99_is_an_observation_but_missing_or_invalid_rssi_is_not() {
    for invalid in ["OK", "+CSQ: 32,99\r\nOK", "+CSQ: 98,99\r\nOK"] {
        let mut m = Modem::new();
        m.driver.start(Request::Net).unwrap();
        m.until("AT+CSQ");
        m.reply("+CSQ: 99,99\r\nOK");
        m.finish();
        let s = m.driver.status();
        assert_eq!(s.sim, Some(true));
        assert_eq!(s.rf, Some(1));
        assert_eq!(s.registration, Some(5));
        assert_eq!(s.attached, Some(true));
        assert_eq!(s.csq, Some(99));
        m.driver.start(Request::Net).unwrap();
        m.until("AT+CSQ");
        m.reply(invalid);
        m.finish();
        assert_eq!(m.driver.status().csq, None);
        assert_eq!(
            m.driver.status().error,
            (invalid != "OK").then_some(Error::Malformed)
        );
    }
}

#[cfg(feature = "bg95-gnss")]
#[test]
fn retry_516_without_restarting_then_restore_wwan() {
    let mut m = Modem::new();
    m.locate(Priority::Gnss);
    assert_eq!(
        m.driver.request_fix(Priority::Wwan, 10_000, 30_000),
        Err(Error::Busy)
    );
    for _ in 0..2 {
        m.until("AT+QGPSLOC=2");
        assert!(m.gnss_priority);
        m.reply("+CME ERROR: 516");
        assert!(m.driver.status().fix.is_none());
    }
    m.finish();
    let s = m.driver.status();
    let fix = s.fix.unwrap();
    assert_eq!(fix.latitude_e5, 3_512_345);
    assert_eq!(fix.longitude_e5, 13_912_345);
    assert_eq!(fix.satellites, 8);
    assert!(s.restored);
    assert!(!s.paused);
    assert_eq!(s.radio, Some(3));
    assert_eq!(s.error, None);
    assert!(!m.running && !m.gnss_priority);
    assert_eq!(m.count("AT+QGPS=1"), 1);
    assert_eq!(m.count("AT+QGPSLOC=2"), 3);
    assert!(m.driver.status().ttff_ms.is_some_and(|ms| ms >= 3000));
    assert_eq!(m.count("AT+QGPSEND"), 1);
    assert_eq!(m.count("AT+QMT"), 0);
}

#[cfg(feature = "bg95-gnss")]
#[test]
fn previous_fix_is_not_reused_after_malformed_location() {
    let mut m = Modem::new();
    m.locate(Priority::Gnss);
    m.finish();
    assert!(m.driver.status().fix.is_some());
    m.locate(Priority::Gnss);
    m.until("AT+QGPSLOC=2");
    m.reply("+QGPSLOC: 123456.0,35.1\r\nOK");
    m.finish();
    let s = m.driver.status();
    assert!(s.fix.is_none() && s.error.is_some() && s.restored);
}

#[cfg(feature = "bg95-gnss")]
#[test]
fn deadline_checks_survive_millisecond_rollover() {
    let mut m = Modem::new();
    m.advance(u32::MAX - 500);
    assert_eq!(
        m.driver.request_fix(Priority::Wwan, 1_000, 500),
        Err(Error::Argument)
    );
    m.locate(Priority::Gnss);
    m.until("AT+QGPSLOC=2");
    m.reply("+CME ERROR: 516");
    m.advance(1_000);
    m.finish();
    assert!(m.driver.status().fix.is_some());
    assert!(m.driver.status().restored);
    assert_eq!(m.driver.status().error, None);
}

#[cfg(feature = "bg95-gnss")]
#[test]
fn restore_checks_actual_wwan_load_after_switch() {
    let mut m = Modem::new();
    m.gnss_priority = true;
    m.running = true;
    m.driver.start(Request::Restore).unwrap();
    m.finish();
    assert_eq!(m.driver.status().error, None);
    assert!(!m.running && !m.gnss_priority && m.driver.status().restored);
    assert!(m.count("AT+QGPS?") > 0);
    assert!(m.count("AT+QGPSCFG=\"priority\"") >= 2);
}

#[cfg(feature = "bg95-gnss")]
#[test]
fn wwan_priority_does_not_escalate_after_no_fix() {
    let mut m = Modem::new();
    m.locate(Priority::Wwan);
    m.until("AT+QGPSLOC=2");
    m.reply("+CME ERROR: 516");
    m.advance(10_000);
    m.finish();
    assert!(m.driver.status().fix.is_none());
    assert_eq!(m.driver.status().error, Some(Error::NoFix));
    assert_eq!(m.driver.status().ttff_ms, None);
    assert!(m.driver.status().restored);
    assert_eq!(m.count("AT+QGPSCFG=\"priority\",0"), 0);
    assert_eq!(m.count("AT+QGPSLOC=2"), 1);
}

#[cfg(feature = "bg95-gnss")]
#[test]
fn cancellation_discards_late_position_and_old_id_cannot_cancel_new_fix() {
    let mut m = Modem::new();
    let id = m.locate(Priority::Gnss);
    m.until("AT+QGPSLOC=2");
    m.driver.cancel_fix(id).unwrap();
    m.driver.cancel_fix(id).unwrap();
    m.reply(POSITION);
    m.finish();
    assert!(m.driver.status().fix.is_none());
    assert_eq!(m.driver.status().error, Some(Error::Cancelled));
    assert!(m.driver.status().restored);
    assert_eq!(m.count("AT+QGPSEND"), 1);
    let new_id = m.locate(Priority::Gnss);
    assert_ne!(new_id, id);
    assert!(m.driver.cancel_fix(id).is_err());
    m.finish();
    assert!(m.driver.status().fix.is_some());
}

#[cfg(feature = "bg95-gnss")]
#[test]
fn fix_survives_independent_restore_timeout() {
    let mut m = Modem::new();
    m.locate(Priority::Gnss);
    m.until("AT+QGPSEND");
    m.advance(31_000);
    assert!(!m.driver.busy());
    let s = m.driver.status();
    assert!(s.fix.is_some() && !s.restored);
    assert!(s.fix_error.is_none());
    assert!(s.error.is_some());
    assert_eq!(m.driver.start(Request::Net), Err(Error::Restore));
}

#[cfg(all(feature = "bg95-gnss", feature = "bg95-mqtt-check"))]
#[test]
fn mqtt_survives_gnss_without_a_second_subscription() {
    let mut m = Modem::new();
    m.driver.set_mqtt_auto_resume(true);
    m.connect();
    let generation = m.driver.status().generation;
    m.locate(Priority::Gnss);
    m.until("AT+QGPSLOC=2");
    assert!(m.driver.status().paused);
    assert_eq!(m.driver.start(Request::Publish(b"x")), Err(Error::Busy));
    m.reply("+QMTSTAT: 1,1");
    m.reply("+QMTRECV: 0,0,\"lab/set\",\"one,two\"");
    let (topic, payload) = m.driver.read_message().unwrap();
    assert_eq!(topic, b"lab/set");
    assert_eq!(payload, b"one,two");
    assert!(m.driver.read_message().is_none());
    m.reply(POSITION);
    m.finish();
    let s = m.driver.status();
    assert!(s.restored && s.connected && s.subscribed);
    assert_eq!(s.error, None);
    assert_eq!(s.generation, generation);
    assert_eq!(s.resume, Resume::Reused);
    assert_eq!(m.count("AT+QMTCONN?"), 1);
    assert_eq!(m.count("AT+QMTPUBEX="), 1);
    for cmd in ["AT+QMTCLOSE=", "AT+QMTOPEN=", "AT+QMTCONN=", "AT+QMTSUB="] {
        assert_eq!(m.count(cmd), 0, "{cmd}");
    }
}

#[cfg(all(feature = "bg95-gnss", feature = "bg95-mqtt-check"))]
#[test]
fn disconnect_during_fix_reconnects_and_restores_subscription() {
    let mut m = Modem::new();
    m.driver.set_mqtt_auto_resume(true);
    m.connect();
    let generation = m.driver.status().generation;
    m.locate(Priority::Gnss);
    m.until("AT+QGPSLOC=2");
    m.online = false;
    m.reply("+QMTSTAT: 0,1");
    assert!(!m.driver.status().subscribed);
    m.reply(POSITION);
    m.finish();
    let s = m.driver.status();
    assert!(s.restored && s.connected && s.subscribed);
    assert_ne!(s.generation, generation);
    assert_eq!(s.resume, Resume::Reconnected);
    assert_eq!(m.count("AT+QMTOPEN="), 1);
    assert_eq!(m.count("AT+QMTCONN="), 1);
    assert_eq!(m.count("AT+QMTSUB="), 1);
}

#[cfg(feature = "bg95-mqtt-check")]
#[test]
fn zombie_connection_without_puback_cannot_pass_check() {
    let mut m = Modem::new();
    m.connect();
    let previous_ack = m.driver.status().last_ack_ms;
    m.driver.start(Request::Check).unwrap();
    let cmd = m.until("AT+QMTPUBEX=");
    let id = message_id(&cmd);
    m.reply(&format!(
        "OK\r\n+QMTPUB: 1,{id},0\r\n+QMTPUB: 0,{},0",
        id + 1
    ));
    assert!(m.driver.busy());
    assert_eq!(m.driver.status().last_ack_ms, previous_ack);
    m.advance(90_000);
    m.finish();
    assert!(m.driver.status().error.is_some() || m.count("AT+QMTOPEN=") == 1);
}

#[cfg(feature = "bg95-mqtt")]
#[test]
fn subscription_needs_matching_final_result_not_ok_or_old_notifications() {
    let mut m = Modem::new();
    m.configure(b"");
    #[cfg(feature = "bg95-pdp-query")]
    m.driver.start(Request::Connect).unwrap();
    #[cfg(not(feature = "bg95-pdp-query"))]
    m.driver.start_session(Request::ConnectActive).unwrap();
    let id = message_id(&m.until("AT+QMTSUB="));
    m.reply(&format!(
        "OK\r\n+QMTSUB: 0,{},0,0\r\n+QMTSUB: 1,{id},0,0",
        id + 1
    ));
    assert!(m.driver.busy());
    assert!(!m.driver.status().subscribed);
    m.reply(&format!("+QMTSUB: 0,{id},0,0"));
    m.finish();
    assert!(m.driver.status().subscribed);
    m.reply("+QMTSTAT: 0,1");
    m.reply(&format!("+QMTSUB: 0,{id},0,0\r\n+QMTCONN: 0,0,0"));
    assert!(!m.driver.status().connected && !m.driver.status().subscribed);
}

#[cfg(feature = "bg95-mqtt")]
#[test]
fn refused_subscription_never_sets_subscribed() {
    let mut m = Modem::new();
    m.configure(b"");
    #[cfg(feature = "bg95-pdp-query")]
    m.driver.start(Request::Connect).unwrap();
    #[cfg(not(feature = "bg95-pdp-query"))]
    m.driver.start_session(Request::ConnectActive).unwrap();
    let id = message_id(&m.until("AT+QMTSUB="));
    m.reply(&format!("OK\r\n+QMTSUB: 0,{id},0,128"));
    m.finish();
    assert!(m.driver.status().error.is_some());
    assert!(!m.driver.status().subscribed);
    assert_eq!(
        m.driver.start(Request::Publish(b"hello")),
        Err(Error::Offline)
    );
    m.driver.start(Request::Subscribe).unwrap();
    m.finish();
    assert!(m.driver.status().subscribed);
    assert_eq!(m.driver.status().resume, Resume::Reused);
}

#[cfg(all(feature = "bg95-mqtt", not(feature = "bg95-mqtt-check")))]
#[test]
fn mqtt_without_check_keeps_subscriptions_and_qos_one_available() {
    let mut m = Modem::new();
    assert_eq!(
        m.driver
            .configure(b"broker.test", 1883, b"unit", b"lab/set", b"lab/probe"),
        Err(Error::Argument)
    );
    m.connect();
    assert_eq!(m.driver.start(Request::Check), Err(Error::Argument));
    assert!(m.driver.status().connected && m.driver.status().subscribed);
    assert_eq!(m.next(), None);
    m.reply(r#"+QMTRECV: 0,0,"lab/set","one""#);
    assert_eq!(
        m.driver.read_message(),
        Some((&b"lab/set"[..], &b"one"[..]))
    );
    m.driver.start(SEND).unwrap();
    let publish = m.next().unwrap();
    let id = message_id(&publish);
    assert_eq!(
        publish,
        format!(r#"AT+QMTPUBEX=0,{id},1,0,"lab/data","data""#)
    );
    let ack = m.now;
    m.reply(&format!("OK\r\n+QMTPUB: 0,{id},0"));
    assert_eq!(m.driver.status().last_ack_ms, Some(ack));
    assert_eq!(m.driver.status().error, None);
    assert_eq!(m.next(), None);
    assert_eq!(m.count("AT+QMT"), 1);
}

#[cfg(feature = "bg95-mqtt-check")]
#[test]
fn no_probe_does_not_publish_or_resubscribe_without_permission() {
    let mut m = Modem::new();
    m.configure(b"");
    m.driver.start(Request::Connect).unwrap();
    m.finish();
    assert!(m.driver.status().subscribed);
    m.commands.clear();
    m.driver.start(Request::Check).unwrap();
    m.finish();
    assert_eq!(m.driver.status().resume, Resume::Unverified);
    for cmd in ["AT+QMTPUB", "AT+QMTSUB", "AT+QMTCLOSE", "AT+QMTOPEN"] {
        assert_eq!(m.count(cmd), 0, "{cmd}");
    }
}

#[cfg(all(feature = "bg95-gnss", feature = "bg95-mqtt"))]
#[test]
fn explicit_subscription_is_a_round_trip_without_a_probe_publish() {
    let mut m = Modem::new();
    m.configure(b"");
    m.driver.start(Request::Connect).unwrap();
    m.finish();
    m.commands.clear();
    m.locate(Priority::Gnss);
    m.finish();
    assert_eq!(m.driver.status().resume, Resume::Unverified);
    assert!(!m.driver.status().connected);
    assert!(m.driver.start(Request::Publish(b"message")).is_err());
    m.driver.start(Request::Subscribe).unwrap();
    m.finish();
    assert!(m.driver.status().connected);
    assert_eq!(m.driver.status().resume, Resume::Reused);
    assert_eq!(m.count("AT+QMTSUB="), 1);
    assert_eq!(m.count("AT+QMTPUB"), 0);
}

#[cfg(feature = "bg95-mqtt-check")]
#[test]
fn missing_puback_reconnects_once_and_old_ack_is_ignored() {
    let mut m = Modem::new();
    m.connect();
    let generation = m.driver.status().generation;
    m.driver.start(Request::Check).unwrap();
    let old = message_id(&m.until("AT+QMTPUBEX="));
    m.reply("OK");
    m.advance(21_000);
    m.reply(&format!("+QMTPUB: 0,{old},0"));
    m.finish();
    let s = m.driver.status();
    assert_eq!(s.error, None);
    assert_eq!(s.resume, Resume::Reconnected);
    assert!(s.connected && s.subscribed);
    assert_ne!(s.generation, generation);
    assert_eq!(m.count("AT+QMTOPEN="), 1);
    assert_eq!(m.count("AT+QMTSUB="), 1);
}

#[cfg(all(feature = "bg95-gnss", feature = "bg95-mqtt-check"))]
#[test]
fn context_loss_during_fix_only_restores_the_managed_context() {
    let mut m = Modem::new();
    m.driver.set_mqtt_auto_resume(true);
    m.connect();
    m.locate(Priority::Gnss);
    m.until("AT+QGPSLOC=2");
    m.reply("+QIURC: \"pdpdeact\",2");
    assert!(m.driver.status().subscribed);
    m.reply("+QIURC: \"pdpdeact\",1");
    assert!(!m.driver.status().subscribed);
    m.reply(POSITION);
    m.until("AT+QIACT?");
    m.reply("OK");
    assert_eq!(m.next().as_deref(), Some("AT+QIDEACT=1"));
    m.reply("OK");
    assert_eq!(m.next().as_deref(), Some("AT+QIACT=1"));
    m.reply("OK");
    m.finish();
    assert_eq!(m.driver.status().resume, Resume::Reconnected);
    assert_eq!(m.count("AT+QMTOPEN="), 1);
    assert_eq!(m.count("AT+QMTSUB="), 1);
}

#[cfg(feature = "bg95-gnss")]
#[test]
fn reset_invalidates_fix_and_in_flight_requests() {
    let mut m = Modem::new();
    m.locate(Priority::Gnss);
    m.until("AT+QGPSEND");
    assert!(m.driver.status().fix.is_some());
    m.driver.power_lost();
    m.reply("OK");
    assert_eq!(m.driver.status().error, Some(Error::Reset));
    assert!(m.driver.status().fix.is_none());
    assert_eq!(
        m.driver.request_fix(Priority::Gnss, 8000, 12000),
        Err(Error::Restore)
    );
    m.driver.start(Request::Restore).unwrap();
    m.finish();
    assert!(m.driver.status().restored);
}

#[cfg(feature = "bg95-mqtt")]
#[test]
fn qos_zero_publish_is_not_a_probe_and_never_injects_a_command() {
    let mut m = Modem::new();
    m.connect();
    let ack = m.driver.status().last_ack_ms;
    for data in [b"test\rAT" as &[u8], b"x\"y", b"\n"] {
        assert!(m.driver.start(Request::Publish(data)).is_err());
    }
    m.driver.start(Request::Publish(b"hello")).unwrap();
    assert_eq!(
        m.next().as_deref(),
        Some("AT+QMTPUBEX=0,0,0,0,\"lab/set\",\"hello\"")
    );
    m.reply("OK\r\n+QMTPUB: 0,0,0");
    m.finish();
    assert_eq!(m.driver.status().error, None);
    assert_eq!(m.driver.status().last_ack_ms, ack);
}

#[test]
fn registration_urc_cannot_stand_in_for_a_query() {
    let mut m = Modem::new();
    m.driver.start(Request::Net).unwrap();
    m.until("AT+CEREG?");
    m.reply("+CEREG: 2\r\nOK");
    m.finish();
    assert_eq!(m.driver.status().error, Some(Error::Malformed));
    assert_eq!(m.driver.status().registration, None);
    assert_eq!(m.driver.status().registration_urc, Some(2));
}

#[test]
fn take_registration_urc_separates_changes_during_a_query() {
    let mut m = Modem::new();
    m.reply("+CEREG: 1");
    assert_eq!(m.driver.take_registration_urc(), Some(1));
    m.driver.start(Request::Net).unwrap();
    m.until("AT+CEREG?");
    assert_eq!(m.driver.take_registration_urc(), None);
    m.reply("+CEREG: 2,5\r\n+CEREG: 2\r\nOK");
    m.finish();
    assert_eq!(m.driver.take_registration_urc(), Some(2));
    assert_eq!(m.driver.take_registration_urc(), None);
    assert_eq!(m.driver.status().registration, Some(5));
}

#[cfg(feature = "bg95-mqtt-check")]
#[test]
fn failed_manual_close_after_recovery_never_opens_again() {
    let mut m = Modem::new();
    m.connect();
    m.reply("+QMTSTAT: 0,1");
    m.driver.start(Request::Check).unwrap();
    m.finish();
    assert!(m.driver.status().subscribed);
    m.commands.clear();
    m.driver.start(Request::Disconnect).unwrap();
    m.until("AT+QMTCLOSE=0");
    m.reply("ERROR");
    m.finish();
    assert_eq!(m.driver.status().error, Some(Error::Response));
    assert!(!m.driver.status().connected);
    assert_eq!(m.count("AT+QMTOPEN="), 0);
    assert!(m.driver.start(Request::Check).is_err());
}

#[cfg(all(feature = "bg95-gnss", feature = "bg95-mqtt-check"))]
#[test]
fn delayed_registration_after_gnss_does_not_churn_mqtt() {
    let mut m = Modem::new();
    m.driver.set_mqtt_auto_resume(true);
    m.connect();
    m.locate(Priority::Gnss);
    m.until("AT+CEREG?");
    m.reply("+CEREG: 0,2\r\nOK");
    m.until("AT+CGATT?");
    m.reply("+CGATT: 0\r\nOK");
    m.finish();
    assert_eq!(m.driver.status().resume, Resume::Reused);
    assert_eq!(m.count("AT+CEREG?"), 2);
    assert_eq!(m.count("AT+QMTOPEN="), 0);
}

#[cfg(feature = "bg95-mqtt-check")]
#[test]
fn loss_mid_transmission_preserves_the_cr_boundary() {
    let mut m = Modem::new();
    m.connect();
    m.driver.start(Request::Check).unwrap();
    let cmd = m.until("AT+QMTCONN?");
    m.answer(&cmd);
    let prefix = b"AT+QMTPUBEX=";
    for &b in prefix {
        assert_eq!(m.driver.tx_byte(), Some(b));
        m.driver.tx_sent();
    }
    m.reply("+QMTSTAT: 0,1");
    let rest = m.next().unwrap();
    assert!(rest.ends_with("\"lab/probe\",\"ping\""));
    assert_eq!(m.next().as_deref(), Some("AT+CFUN?"));
    m.reply("+CFUN: 1\r\nOK");
    m.finish();
    assert_eq!(m.driver.status().resume, Resume::Reconnected);
}

#[cfg(feature = "bg95-ping")]
#[test]
fn diagnostics_validate_arguments_and_match_ping_packet_and_totals() {
    let mut m = Modem::new();
    assert!(valid_host(b"broker.test") && valid_host(b"192.0.2.1"));
    assert!(!valid_ping_ip(b"broker.test") && !valid_host(b"0.0.0.0"));
    for request in [
        Request::Ping(b"broker.test"),
        Request::Ping(b"0.0.0.0"),
        Request::Ping(b"192.0.2.256"),
        Request::Ping(b"192.0.2.1\r"),
        Request::Dns(b"192.0.2.1"),
        Request::Dns(b"bad..test"),
        Request::Dns(b"host-\rAT"),
        Request::Dns(b"host\",1"),
    ] {
        assert_eq!(m.driver.start(request), Err(Error::Argument));
        assert!(m.driver.tx_byte().is_none());
    }
    for (response, error) in [
        (
            "+QPING: 0,\"192.0.2.1\",32,20,50\r\n+QPING: 0,1,1,0,20,20,20",
            None,
        ),
        (
            "+QPING: 0,\"192.0.2.2\",32,20,50\r\n+QPING: 0,1,1,0,20,20,20",
            Some(Error::Offline),
        ),
        ("+QPING: 0,1,0,1,0,0,0", Some(Error::Offline)),
        ("+QPING: 569", Some(Error::Offline)),
    ] {
        m.driver.start(Request::Ping(b"192.0.2.1")).unwrap();
        assert_eq!(m.next().unwrap(), "AT+QPING=1,\"192.0.2.1\",5,1");
        m.reply("+QPING: 0,\"192.0.2.1\",32,20,50\r\nOK");
        assert!(m.driver.busy());
        m.reply(response);
        assert!(!m.driver.busy());
        assert_eq!(m.driver.status().error, error);
    }
}

#[cfg(feature = "bg95-dns")]
#[test]
fn dns_requires_a_successful_header_and_ipv4_after_ok() {
    let mut m = Modem::new();
    let req = Request::Dns(b"broker.test");
    m.driver.start(req).unwrap();
    assert_eq!(m.next().unwrap(), "AT+QIDNSGIP=1,\"broker.test\"");
    m.reply("+QIURC: \"dnsgip\",0,1,60\r\nOK\r\n+QIURC: \"dnsgip\",\"192.0.2.9\"");
    assert!(m.driver.busy());
    m.reply("+QIURC: \"dnsgip\",0,2,60\r\n+QIURC: \"dnsgip\",\"192.0.2.1\"");
    assert!(m.driver.busy());
    m.reply("+QIURC: \"dnsgip\",\"192.0.2.2\"");
    assert!(!m.driver.busy());
    assert_eq!(m.driver.status().error, None);
    for failure in ["565", "0,0,60", "0,1,60\r\n+QIURC: \"dnsgip\",\"0.0.0.0\""] {
        m.driver.start(req).unwrap();
        m.until("AT+QIDNSGIP=");
        m.reply(&format!("OK\r\n+QIURC: \"dnsgip\",{failure}"));
        assert_eq!(m.driver.status().error, Some(Error::Offline));
        assert_eq!(m.driver.status().failed_at, Stage::Dns);
    }
}

#[cfg(all(feature = "bg95-ping", feature = "bg95-dns"))]
#[test]
fn pdp_loss_after_probe_acceptance_requires_resync() {
    for (req, command) in [
        (Request::Ping(b"192.0.2.1"), "AT+QPING="),
        (Request::Dns(b"broker.test"), "AT+QIDNSGIP="),
    ] {
        let mut m = Modem::new();
        m.driver.start(req).unwrap();
        m.until(command);
        m.reply("OK");
        m.reply(r#"+QIURC: "pdpdeact",1"#);
        assert_eq!(m.driver.status().error, Some(Error::Offline));
        m.driver.start(Request::Deactivate).unwrap();
        assert_eq!(m.next().as_deref(), Some("AT+CFUN?"));
        m.reply("OK");
        assert_eq!(m.driver.status().stage, Stage::Sync);
        m.reply("+CFUN: 1\r\nOK");
        assert_eq!(m.next().as_deref(), Some("AT+QIDEACT=1"));
    }
}

#[cfg(all(feature = "bg95-ping", feature = "bg95-dns"))]
#[test]
fn timed_out_diagnostic_resyncs_without_reusing_an_untagged_reply() {
    let mut m = Modem::new();
    let ping = Request::Ping(b"192.0.2.1");
    let dns = Request::Dns(b"broker.test");
    m.driver.start(ping).unwrap();
    m.until("AT+QPING=");
    m.reply("OK\r\n+QPING: 0,\"192.0.2.1\",32,20,50");
    m.advance(10_000);
    assert_eq!(m.driver.status().error, Some(Error::Timeout));
    assert_eq!(m.driver.start(ping), Err(Error::Unverified));
    m.driver.start(dns).unwrap();
    assert_eq!(m.next().unwrap(), "AT+CFUN?");
    m.reply("+QPING: 0,1,1,0,20,20,20\r\nOK");
    assert_eq!(m.driver.status().stage, Stage::Sync);
    m.reply("+CFUN: 1\r\nOK");
    assert_eq!(m.next().unwrap(), "AT+QIDNSGIP=1,\"broker.test\"");
    m.reply("OK\r\n+QIURC: \"dnsgip\",0,1,0");
    m.advance(65_000);
    assert_eq!(m.driver.status().error, Some(Error::Timeout));
    assert_eq!(m.driver.start(dns), Err(Error::Unverified));
    m.driver.start(Request::Deactivate).unwrap();
    m.until("AT+QIDEACT=1");
    m.reply("+QIURC: \"dnsgip\",\"192.0.2.5\"\r\nOK");
    assert_eq!(m.next(), None);
    assert_eq!(m.driver.status().pdp, Some(false));
    m.driver.start(ping).unwrap();
}

#[cfg(all(feature = "bg95-mqtt", feature = "bg95-pdp-query"))]
#[test]
fn connect_active_never_activates_a_missing_context() {
    let mut m = Modem::new();
    m.configure(b"");
    m.driver.start(Request::ConnectActive).unwrap();
    m.until("AT+QIACT?");
    m.reply("OK");
    assert_eq!(m.driver.status().error, Some(Error::Offline));
    assert_eq!(m.driver.status().failed_at, Stage::Pdp);
    assert_eq!(m.next(), None);
    m.driver.start(Request::ConnectActive).unwrap();
    m.finish();
    assert_eq!(m.driver.status().resume, Resume::Reconnected);
    assert!(m.driver.status().subscribed);
    assert_eq!(m.count("AT+QIACT="), 0);
}

#[cfg(all(feature = "bg95-mqtt", feature = "bg95-pdp-query"))]
#[test]
fn pdp_loss_rejects_reuse_until_explicit_reactivation() {
    let mut m = Modem::new();
    m.configure(b"");
    m.reply(r#"+QIURC: "pdpdeact",1"#);
    assert_eq!(m.driver.status().pdp, Some(false));
    m.driver.start(Request::ConnectActive).unwrap();
    m.finish();
    assert_eq!(m.driver.status().error, Some(Error::Offline));
    m.driver.start(Request::Activate).unwrap();
    assert_eq!(m.next().unwrap(), "AT+QIACT=1");
    m.reply("OK");
    m.finish();
    m.driver.start(Request::ConnectActive).unwrap();
    m.finish();
    assert_eq!(m.count("AT+QIACT="), 1);
    assert!(m.driver.status().subscribed);
}

#[cfg(feature = "bg95-mqtt")]
#[test]
fn retries_and_transport_failures_are_not_broker_rejections() {
    for (result, error) in [
        ("2", Error::Offline),
        ("2,0", Error::Offline),
        ("0,2", Error::Mqtt(2)),
    ] {
        let mut m = Modem::new();
        m.configure(b"");
        m.driver.start(Request::ConnectActive).unwrap();
        m.until("AT+QMTCONN=");
        m.reply("OK\r\n+QMTCONN: 0,1\r\n+QMTCONN: 0,1,0");
        assert_eq!(m.driver.status().stage, Stage::Login);
        m.reply(&format!("+QMTCONN: 0,{result}"));
        assert_eq!(m.driver.status().error, Some(error));
    }
    let mut m = Modem::new();
    m.configure(b"");
    m.driver.start(Request::ConnectActive).unwrap();
    let id = message_id(&m.until("AT+QMTSUB="));
    m.reply(&format!("OK\r\n+QMTSUB: 0,{id},1"));
    assert_eq!(m.driver.status().stage, Stage::Subscribe);
    m.reply(&format!("+QMTSUB: 0,{id},2"));
    assert_eq!(m.driver.status().error, Some(Error::Offline));
}

#[cfg(all(feature = "bg95-mqtt", feature = "bg95-pdp-query"))]
#[test]
fn abort_mid_open_completes_only_the_current_line_and_resyncs() {
    let mut m = Modem::new();
    m.configure(b"");
    m.driver.start(Request::ConnectActive).unwrap();
    let cmd = m.until("AT+QIACT?");
    m.answer(&cmd);
    m.driver.tx_sent();
    m.driver.abort();
    assert_eq!(m.next().unwrap(), "T+QMTOPEN=0,\"broker.test\",1883");
    assert_eq!(m.driver.status().error, Some(Error::Cancelled));
    m.reply("OK\r\n+QMTOPEN: 0,0");
    assert_eq!(m.next(), None);
    m.driver.start(Request::Shutdown).unwrap();
    assert_eq!(m.next().unwrap(), "AT+CFUN?");
    m.reply("+CFUN: 1\r\nOK");
    assert_eq!(m.next().unwrap(), "AT+QPOWD=1");
    m.reply("OK");
    assert!(m.driver.busy());
    m.reply("POWERED DOWN");
    assert!(!m.driver.busy());
    assert_eq!(m.driver.status().error, None);
}

#[cfg(feature = "bg95-mqtt")]
#[test]
fn radio_and_shutdown_invalidate_links_and_reset_preserves_configuration() {
    let mut m = Modem::new();
    m.connect();
    let old = m.driver.status().generation;
    for (req, cmd, rf) in [
        (Request::RadioOff, "AT+CFUN=4", 4),
        (Request::RadioOn, "AT+CFUN=1", 1),
    ] {
        m.driver.start(req).unwrap();
        assert!(!m.driver.status().connected && !m.driver.status().subscribed);
        assert_eq!(m.next().unwrap(), cmd);
        m.reply("OK");
        assert_eq!(m.driver.status().rf, Some(rf));
        assert_eq!(m.next(), None);
    }
    m.driver.start(Request::Shutdown).unwrap();
    m.until("AT+QPOWD=1");
    m.reply("OK");
    m.advance(65_000);
    assert_eq!(m.driver.status().error, Some(Error::Timeout));
    m.driver.reset_transport();
    m.driver.start(Request::ConnectActive).unwrap();
    m.finish();
    assert_ne!(m.driver.status().generation, old);
    m.driver.start(Request::Disconnect).unwrap();
    m.until("AT+QMTCLOSE=0");
    m.reply("OK");
    m.advance(20_000);
    m.driver.reset_transport();
    assert_eq!(m.driver.status().error, None);
    m.driver.start(Request::ConnectActive).unwrap();
    m.finish();
    assert!(m.driver.status().subscribed);
    assert_eq!(m.count("AT+CFUN?"), 0);
}

#[cfg(feature = "bg95-mqtt")]
#[test]
fn mqtt_setup_verifies_each_readback_without_opening_a_connection() {
    let mut m = Modem::new();
    m.driver
        .start(Request::MqttSetup {
            keepalive_secs: 180,
        })
        .unwrap();
    for (key, value) in [
        ("version", "4"),
        ("pdpcid", "1"),
        ("session", "1"),
        ("keepalive", "180"),
        ("timeout", "5,3,1"),
    ] {
        let query = format!("AT+QMTCFG=\"{key}\",0");
        assert_eq!(m.next().unwrap(), format!("{query},{value}"));
        m.reply("OK");
        assert_eq!(m.next().unwrap(), query);
        m.reply(&format!("+QMTCFG: \"{key}\",{value}\r\nOK"));
    }
    assert_eq!(m.next(), None);
    assert_eq!(m.driver.status().error, None);
    for reply in [
        "OK",
        "+QMTCFG: \"version\",3\r\nOK",
        "+QMTCFG: \"pdpcid\",4\r\nOK",
    ] {
        m.driver
            .start(Request::MqttSetup {
                keepalive_secs: 180,
            })
            .unwrap();
        m.until("AT+QMTCFG=\"version\",0,4");
        m.reply("OK");
        m.until("AT+QMTCFG=\"version\",0");
        m.reply(reply);
        assert_eq!(m.driver.status().error, Some(Error::Unverified));
        assert_eq!(m.driver.status().failed_at, Stage::MqttSetup);
    }
}

#[cfg(feature = "bg95-mqtt")]
#[test]
fn keepalive_is_chosen_by_caller_and_checked_on_readback() {
    let mut m = Modem::new();
    assert_eq!(
        m.driver.start(Request::MqttSetup {
            keepalive_secs: 3601
        }),
        Err(Error::Argument)
    );
    assert_eq!(m.next(), None);
    for keepalive_secs in [0, 120, 3600] {
        m.driver
            .start(Request::MqttSetup { keepalive_secs })
            .unwrap();
        for (key, value) in [("version", "4"), ("pdpcid", "1"), ("session", "1")] {
            m.until(&format!(r#"AT+QMTCFG="{key}",0,{value}"#));
            m.reply("OK");
            m.until(&format!(r#"AT+QMTCFG="{key}",0"#));
            m.reply(&format!("+QMTCFG: \"{key}\",{value}\r\nOK"));
        }
        assert_eq!(
            m.next().unwrap(),
            format!(r#"AT+QMTCFG="keepalive",0,{keepalive_secs}"#)
        );
        m.reply("OK");
        assert_eq!(m.next().unwrap(), r#"AT+QMTCFG="keepalive",0"#);
        m.reply("+QMTCFG: \"keepalive\",180\r\nOK");
        assert_eq!(m.driver.status().error, Some(Error::Unverified));
    }
}

#[cfg(feature = "bg95-mqtt")]
const SEND: Request<'static> = Request::PublishQos1 {
    topic: b"lab/data",
    payload: b"data",
};

#[cfg(feature = "bg95-mqtt")]
#[test]
fn peer_close_while_observing_keeps_the_query_and_reopens_each_generation() {
    let mut m = Modem::new();
    m.connect();
    for _ in 0..2 {
        let generation = m.driver.status().generation;
        m.driver.start(Request::Net).unwrap();
        let signal = m.until("AT+CSQ");
        m.reply("+QMTSTAT: 0,1");
        assert_eq!(m.driver.start(Request::Disconnect), Err(Error::Busy));
        m.answer(&signal);
        assert_eq!(m.driver.status().error, None);
        assert!(!m.driver.status().connected && !m.driver.status().subscribed);
        assert_eq!(m.driver.status().last_ack_ms, None);
        m.driver.start(Request::Disconnect).unwrap();
        assert!(!m.driver.busy());
        assert_eq!(m.driver.tx_byte(), None);
        assert_eq!(m.driver.status().error, None);
        m.driver.start(Request::ConnectActive).unwrap();
        m.finish();
        assert_eq!(m.driver.status().generation, generation + 1);
        assert_eq!(m.driver.status().lost, Some(1));
        assert!(m.driver.status().connected && m.driver.status().subscribed);
    }
    assert_eq!(m.count("AT+QMTCLOSE="), 0);
    assert_eq!(m.count("AT+QMTOPEN="), 2);
    assert_eq!(m.count("AT+QMTSUB="), 2);
    m.reply("+QMTSTAT: 1,1");
    assert!(m.driver.status().connected);
    m.driver.start(Request::Disconnect).unwrap();
    assert_eq!(m.next().as_deref(), Some("AT+QMTCLOSE=0"));
}

#[cfg(feature = "bg95-mqtt")]
#[test]
fn stale_peer_close_cannot_confirm_another_disconnect() {
    for reason in [1, 2] {
        let mut m = Modem::new();
        m.connect();
        m.reply(&format!("+QMTSTAT: 0,{reason}"));
        if reason == 1 {
            m.driver.start(Request::Disconnect).unwrap();
            assert!(!m.driver.busy());
        }
        // 重複、または別の理由で失効した後に届いた旧通知。
        m.reply("+QMTSTAT: 0,1");
        assert_eq!(m.driver.status().lost, Some(1));
        m.driver.start(Request::Disconnect).unwrap();
        assert_eq!(m.next().as_deref(), Some("AT+QMTCLOSE=0"));
        m.reply("ERROR");
        assert_eq!(m.driver.status().error, Some(Error::Response));
    }
    let mut m = Modem::new();
    m.connect();
    m.reply("+QMTSTAT: 0,1");
    m.driver.reset_transport();
    m.driver.start(Request::Disconnect).unwrap();
    assert_eq!(m.next().as_deref(), Some("AT+QMTCLOSE=0"));
}

#[cfg(feature = "bg95-mqtt")]
#[test]
fn mqtt_loss_before_terminal_fences_late_ok_before_close() {
    for loss in [r#"+QIURC: "pdpdeact",1"#, "+QMTSTAT: 0,2", "+QMTDISC: 0,0"] {
        for accepted in [false, true] {
            let mut m = Modem::new();
            m.connect();
            m.driver.start_session(SEND).unwrap();
            assert!(m.next().unwrap().starts_with("AT+QMTPUBEX=0,"));
            if accepted {
                m.reply("OK");
            }
            m.reply(loss);
            assert_eq!(m.driver.status().error, Some(Error::Offline));
            m.driver.start_session(Request::Disconnect).unwrap();
            if !accepted {
                assert_eq!(m.next().as_deref(), Some("AT+CFUN?"));
                m.reply("OK");
                assert_eq!(m.driver.status().stage, Stage::Sync);
                m.answer("AT+CFUN?");
            }
            assert_eq!(m.next().as_deref(), Some("AT+QMTCLOSE=0"));
            m.answer("AT+QMTCLOSE=0");
            assert_eq!(m.driver.status().error, None);
        }
    }
}

#[cfg(feature = "bg95-mqtt")]
#[test]
fn malformed_close_before_terminal_fences_late_ok_before_pdp_release() {
    let mut m = Modem::new();
    m.connect();
    m.driver.start_session(Request::Disconnect).unwrap();
    assert_eq!(m.next().as_deref(), Some("AT+QMTCLOSE=0"));
    m.reply(r#"+QIURC: "pdpdeact",bad"#);
    assert_eq!(m.driver.status().error, Some(Error::Malformed));
    m.driver.start_session(Request::Deactivate).unwrap();
    assert_eq!(m.next().as_deref(), Some("AT+CFUN?"));
    m.reply("OK");
    assert_eq!(m.driver.status().stage, Stage::Sync);
    m.answer("AT+CFUN?");
    assert_eq!(m.next().as_deref(), Some("AT+QIDEACT=1"));
    m.reply("OK");
    assert_eq!(m.driver.status().error, None);
    #[cfg(feature = "bg95-pdp-query")]
    assert_eq!(m.driver.status().pdp, Some(false));
}

#[cfg(feature = "bg95-mqtt")]
#[test]
fn peer_close_during_publish_finishes_the_line_and_fences_old_replies() {
    for (partial, accepted) in [(true, false), (false, false), (false, true)] {
        let mut m = Modem::new();
        m.connect();
        m.driver.start(SEND).unwrap();
        let id = if partial {
            assert_eq!(m.driver.tx_byte(), Some(b'A'));
            m.driver.tx_sent();
            m.reply("+QMTSTAT: 0,1");
            assert_eq!(m.driver.start(Request::Disconnect), Err(Error::Busy));
            let rest = m.next().unwrap();
            assert!(rest.starts_with("T+QMTPUBEX=") && rest.ends_with("\"lab/data\",\"data\""));
            message_id(&rest)
        } else {
            let id = message_id(&m.next().unwrap());
            if accepted {
                m.reply("OK");
            }
            m.reply("+QMTSTAT: 0,1");
            id
        };
        assert_eq!(m.driver.status().error, Some(Error::Offline));
        assert_eq!(m.driver.status().failed_at, Stage::Publish);
        m.driver.start(Request::Disconnect).unwrap();
        assert!(!m.driver.busy());
        assert_eq!(m.driver.status().error, None);
        m.driver.start(Request::ConnectActive).unwrap();
        if !accepted {
            assert_eq!(m.next().as_deref(), Some("AT+CFUN?"));
            m.reply("OK");
            assert_eq!(m.driver.status().stage, Stage::Sync);
            m.answer("AT+CFUN?");
        }
        m.reply(&format!("+QMTPUBEX: 0,{id},0"));
        assert_eq!(m.driver.status().last_ack_ms, None);
        m.finish();
        assert!(m.driver.status().subscribed);
        assert_eq!(m.count("AT+QMTCLOSE="), 0);
        let ack = m.driver.status().last_ack_ms;
        m.driver.start(SEND).unwrap();
        let next = message_id(&m.next().unwrap());
        assert_ne!(id, next);
        m.reply(&format!("OK\r\n+QMTPUBEX: 0,{id},0"));
        assert!(m.driver.busy());
        assert_eq!(m.driver.status().last_ack_ms, ack);
        m.reply(&format!("+QMTPUBEX: 0,{next},0"));
        assert!(!m.driver.busy());
        assert_eq!(m.driver.status().error, None);
    }
}

#[cfg(feature = "bg95-mqtt")]
#[test]
fn qos_one_requires_matching_puback_not_at_ok_retransmission_or_stale_ack() {
    let mut m = Modem::new();
    m.connect();
    let previous = m.driver.status().last_ack_ms;
    let topic = "t".repeat(30);
    let payload = "d".repeat(102);
    m.driver
        .start(Request::PublishQos1 {
            topic: topic.as_bytes(),
            payload: payload.as_bytes(),
        })
        .unwrap();
    let cmd = m.next().unwrap();
    let id = message_id(&cmd);
    assert_eq!(
        cmd,
        format!(r#"AT+QMTPUBEX=0,{id},1,0,"{topic}","{payload}""#)
    );
    m.reply(&format!("+QMTPUBEX: 0,{id},0\r\nOK\r\n+QMTPUB: 1,{id},0\r\n+QMTPUB: 0,0,0\r\n+QMTPUB: 0,{},0\r\n+QMTPUB: 0,{id},1,1",id-1));
    assert_eq!(m.driver.status().stage, Stage::Publish);
    assert_eq!(m.driver.status().last_ack_ms, previous);
    let ack = m.now;
    m.reply(&format!("+QMTPUBEX: 0,{id},0"));
    assert_eq!(m.driver.status().last_ack_ms, Some(ack));
    assert_eq!(m.driver.status().error, None);
    assert_eq!(m.next(), None);
    m.driver.start(SEND).unwrap();
    let next = message_id(&m.next().unwrap());
    assert_ne!(id, next);
    m.reply(&format!("OK\r\n+QMTPUB: 0,{id},0"));
    assert!(m.driver.busy());
    m.reply(&format!("+QMTPUB: 0,{next},2"));
    assert!(!m.driver.status().connected);
    assert_eq!(m.driver.status().error, Some(Error::Mqtt(2)));
    assert_eq!(m.next(), None);
}

#[cfg(feature = "bg95-mqtt")]
#[test]
fn qos_one_rejects_unsafe_arguments_and_accepts_full_at_buffer() {
    let mut m = Modem::new();
    m.connect();
    for (topic, payload) in [
        (&b""[..], &b"x"[..]),
        (b"t", b""),
        (b"#", b"ok"),
        (b"t/+", b"data"),
        (b"x\rAT", b"ok"),
        (b"t", b"x\"y"),
        (b"t", b"foo\\bar"),
        (b"t", b"test\nAT"),
        (&[b't'; 65], b"ok"),
        (&[b't'; 60], &[b'x'; 103]),
    ] {
        assert_eq!(
            m.driver.start(Request::PublishQos1 { topic, payload }),
            Err(Error::Argument)
        );
        assert_eq!(m.driver.tx_byte(), None);
    }
    m.driver.engine.msg = u16::MAX - 1;
    m.driver
        .start(Request::PublishQos1 {
            topic: &[b't'; 60],
            payload: &[b'x'; 102],
        })
        .unwrap();
    let cmd = m.next().unwrap();
    assert_eq!(cmd.len() + 1, 192);
    assert_eq!(message_id(&cmd), 65535);
    m.reply("OK\r\n+QMTPUB: 0,65535,0");
    m.driver.start(SEND).unwrap();
    assert_eq!(message_id(&m.next().unwrap()), 1);
    m.reply("OK\r\n+QMTPUB: 0,1,0");
    assert_eq!(m.driver.status().error, None);
}

#[cfg(feature = "bg95-mqtt")]
#[test]
fn qos_one_timeout_never_reconnects_or_accepts_late_ack() {
    let mut m = Modem::new();
    m.connect();
    m.driver.start(SEND).unwrap();
    let id = message_id(&m.next().unwrap());
    m.reply(&format!("OK\r\n+QMTPUBEX: 0,{id},1,2"));
    m.advance(20_000);
    assert_eq!(m.driver.status().error, Some(Error::Timeout));
    assert_eq!(m.driver.status().failed_at, Stage::Publish);
    assert_eq!(m.next(), None);
    m.driver.reset_transport();
    m.driver.start(Request::ConnectActive).unwrap();
    m.finish();
    let ack = m.driver.status().last_ack_ms;
    m.driver.start(SEND).unwrap();
    let new = message_id(&m.next().unwrap());
    assert_ne!(id, new);
    m.reply(&format!("OK\r\n+QMTPUBEX: 0,{id},0"));
    assert_eq!(m.driver.status().last_ack_ms, ack);
    assert!(m.driver.busy());
    m.reply(&format!("+QMTSTAT: 0,1\r\n+QMTPUBEX: 0,{new},0"));
    assert_eq!(m.driver.status().error, Some(Error::Offline));
    assert_eq!(m.driver.status().last_ack_ms, None);
    assert_eq!(m.next(), None);
}

#[cfg(feature = "bg95-mqtt")]
#[test]
fn puback_does_not_replace_missing_subscription() {
    let mut m = Modem::new();
    m.configure(b"");
    m.driver.start(Request::ConnectActive).unwrap();
    let sub = message_id(&m.until("AT+QMTSUB="));
    m.reply(&format!("OK\r\n+QMTSUB: 0,{sub},0,128"));
    assert!(!m.driver.status().subscribed);
    m.driver.start(SEND).unwrap();
    let id = message_id(&m.next().unwrap());
    m.reply(&format!("OK\r\n+QMTPUB: 0,{id},0"));
    assert!(m.driver.status().connected);
    assert!(!m.driver.status().subscribed);
    assert_eq!(m.driver.status().error, None);
}

#[cfg(all(feature = "bg95-mqtt", feature = "bg95-dns"))]
#[test]
fn mqtt_ping_failure_is_not_ip_context_loss() {
    let mut m = Modem::new();
    m.connect();
    m.driver.start(Request::Dns(b"broker.test")).unwrap();
    m.until("AT+QIDNSGIP=");
    m.reply("OK\r\n+QMTSTAT: 0,2");
    assert_eq!(m.driver.status().lost, Some(2));
    assert!(!m.driver.status().connected);
    assert_eq!(m.driver.status().pdp, Some(true));
    assert_eq!(m.driver.status().stage, Stage::Dns);
    m.reply("+QIURC: \"dnsgip\",0,1,60\r\n+QIURC: \"dnsgip\",\"192.0.2.10\"");
    assert_eq!(m.driver.status().error, None);
    assert_eq!(m.next(), None);
}

#[test]
fn apn_and_context_loss_remain_available_without_optional_features() {
    let mut m = Modem::new();
    assert_eq!(
        m.driver.start(Request::Apn(b"bad\rAT")),
        Err(Error::Argument)
    );
    assert_eq!(m.driver.tx_byte(), None);
    m.driver.start(Request::Apn(b"example.test")).unwrap();
    assert_eq!(
        m.next().as_deref(),
        Some(r#"AT+QICSGP=1,1,"example.test","","",0"#)
    );
    m.reply("OK");
    assert_eq!(m.next(), None);
    assert_eq!(m.driver.status().error, None);
    #[cfg(feature = "bg95-pdp-query")]
    {
        m.driver.start(Request::Pdp).unwrap();
        m.finish();
        assert_eq!(m.driver.status().pdp, Some(true));
        m.reply(r#"+QIURC: "pdpdeact",2"#);
        assert_eq!(m.driver.status().pdp, Some(true));
        m.reply(r#"+QIURC: "pdpdeact",1"#);
        assert_eq!(m.driver.status().pdp, Some(false));
        assert_eq!(m.next(), None);
    }
}

#[cfg(all(feature = "bg95-mqtt", feature = "bg95-pdp-query"))]
#[test]
fn a_matching_loss_still_blocks_connect_active_after_fresh_queries() {
    let mut m = Modem::new();
    m.configure(b"");
    m.reply(r#"+QIURC: "pdpdeact",1"#);
    for _ in 0..2 {
        m.driver.start(Request::Pdp).unwrap();
        m.finish();
        assert_eq!(m.driver.status().pdp, Some(true));
        m.driver.start(Request::ConnectActive).unwrap();
        m.finish();
        assert_eq!(m.driver.status().error, Some(Error::Offline));
        assert_eq!(m.count("AT+QMTOPEN"), 0);
    }
    m.driver.start_session(Request::Deactivate).unwrap();
    assert_eq!(m.next().as_deref(), Some("AT+QIDEACT=1"));
    m.reply("OK");
    assert_eq!(m.next(), None);
    m.driver.start_session(Request::Activate).unwrap();
    assert_eq!(m.next().as_deref(), Some("AT+QIACT=1"));
    m.reply("OK");
    m.finish();
    m.driver.start(Request::ConnectActive).unwrap();
    m.finish();
    assert!(m.driver.status().subscribed);
}

#[test]
fn session_release_needs_a_terminal_but_no_address_query() {
    for terminal in ["OK", "ERROR", "+CME ERROR: 563"] {
        let mut m = Modem::new();
        m.driver.start_session(Request::Deactivate).unwrap();
        assert_eq!(m.next().as_deref(), Some("AT+QIDEACT=1"));
        m.reply(terminal);
        assert_eq!(m.next(), None);
        assert_eq!(m.driver.status().error, None);
    }
    // 手動の要求には従来どおりモデムの失敗を返す。
    let mut m = Modem::new();
    m.driver.start(Request::Deactivate).unwrap();
    assert_eq!(m.next().as_deref(), Some("AT+QIDEACT=1"));
    m.reply("ERROR");
    assert_eq!(m.driver.status().error, Some(Error::Response));
}

#[test]
fn release_timeout_requires_sync_and_never_starts_activation() {
    let mut m = Modem::new();
    m.driver.start_session(Request::Deactivate).unwrap();
    assert_eq!(m.next().as_deref(), Some("AT+QIDEACT=1"));
    m.advance(45_000);
    assert_eq!(m.driver.status().error, Some(Error::Timeout));
    assert_eq!(m.next(), None);
    m.driver.start_session(Request::Deactivate).unwrap();
    m.reply("OK");
    assert_eq!(m.next().as_deref(), Some("AT+CFUN?"));
    m.reply("OK");
    assert_eq!(m.driver.status().stage, Stage::Sync);
    m.reply("+CFUN: 1\r\nOK");
    assert_eq!(m.next().as_deref(), Some("AT+QIDEACT=1"));
    m.reply("+CME ERROR: 563");
    assert_eq!(m.driver.status().error, None);
    assert_eq!(m.next(), None);
}

#[test]
fn session_activation_requires_a_corresponding_ok_and_never_reads_an_ip() {
    for (terminal, result) in [
        ("OK", None),
        ("ERROR", Some(Error::Response)),
        ("+CME ERROR: 563", Some(Error::Cme(563))),
    ] {
        let mut m = Modem::new();
        m.driver.start_session(Request::Activate).unwrap();
        m.reply("OK");
        assert_eq!(m.next().as_deref(), Some("AT+QIACT=1"));
        m.reply(terminal);
        assert_eq!(m.driver.status().error, result);
        assert_eq!(m.next(), None);
    }
}

#[test]
fn loss_during_session_activation_invalidates_old_results() {
    let mut m = Modem::new();
    m.driver.start_session(Request::Activate).unwrap();
    assert_eq!(m.next().as_deref(), Some("AT+QIACT=1"));
    m.reply("+QIURC: \"pdpdeact\",1\r\nOK");
    assert_eq!(m.driver.status().error, Some(Error::Offline));
    assert_eq!(m.next(), None);
    m.driver.start_session(Request::Deactivate).unwrap();
    assert_eq!(m.next().as_deref(), Some("AT+CFUN?"));
}

#[cfg(feature = "bg95-pdp-query")]
#[test]
fn pdp_conflict_requires_both_the_matching_loss_and_a_visible_ip() {
    let mut m = Modem::new();
    m.driver.start(Request::Pdp).unwrap();
    m.finish();
    m.reply(r#"+QIURC: "pdpdeact",2"#);
    assert!(!m.driver.pdp_conflict());
    m.reply(r#"+QIURC: "pdpdeact",1"#);
    assert!(!m.driver.pdp_conflict());
    m.driver.start(Request::Pdp).unwrap();
    m.finish();
    assert_eq!(m.driver.status().pdp, Some(true));
    assert!(m.driver.pdp_conflict());
    m.driver.start(Request::Pdp).unwrap();
    m.finish();
    assert!(m.driver.pdp_conflict());
    m.driver.start(Request::Deactivate).unwrap();
    assert_eq!(m.next().as_deref(), Some("AT+QIDEACT=1"));
    m.reply("OK");
    m.driver.start(Request::Pdp).unwrap();
    m.finish();
    assert_eq!(m.driver.status().pdp, Some(true));
    assert!(!m.driver.pdp_conflict());
}

#[test]
fn radio_and_pdp_restore_do_not_need_mqtt() {
    let mut m = Modem::new();
    #[cfg(feature = "bg95-gnss")]
    {
        m.locate(Priority::Gnss);
        m.finish();
        assert!(m.driver.status().restored);
        m.driver.start(Request::Restore).unwrap();
        m.finish();
        assert_eq!(m.driver.status().resume, Resume::None);
    }
    m.driver.start(Request::Net).unwrap();
    m.finish();
    m.driver.start(Request::Deactivate).unwrap();
    assert_eq!(m.next().unwrap(), "AT+QIDEACT=1");
    m.reply("OK");
    m.driver.start(Request::Activate).unwrap();
    assert_eq!(m.next().unwrap(), "AT+QIACT=1");
    m.reply("OK");
    m.finish();
    #[cfg(feature = "bg95-pdp-query")]
    assert_eq!(m.driver.status().pdp, Some(true));
    assert_eq!(m.driver.status().error, None);
    assert_eq!(m.count("AT+QMT"), 0);
}

#[cfg(all(feature = "bg95-gnss", feature = "bg95-mqtt"))]
#[test]
fn restoring_wwan_does_not_run_mqtt_unless_caller_opts_in() {
    let mut m = Modem::new();
    m.connect();
    m.locate(Priority::Wwan);
    m.finish();
    assert!(m.driver.status().connected && m.driver.status().subscribed);
    m.locate(Priority::Gnss);
    m.finish();
    assert!(m.driver.status().restored);
    assert_eq!(m.driver.status().error, None);
    assert_eq!(m.driver.status().resume, Resume::Unverified);
    assert_eq!(m.count("AT+QMT"), 0);
    assert_eq!(m.count("AT+QIACT"), 0);
    m.driver.start(SEND).unwrap();
    let id = message_id(&m.next().unwrap());
    m.reply(&format!("OK\r\n+QMTPUB: 0,{id},0"));
    assert_eq!(m.driver.status().resume, Resume::Reused);
    assert!(m.driver.status().connected && m.driver.status().subscribed);
    m.driver.start(Request::Restore).unwrap();
    m.finish();
    assert!(m.driver.status().restored);
    assert_eq!(m.driver.status().resume, Resume::Unverified);
    assert_eq!(m.driver.status().error, None);
    assert_eq!(m.count("AT+QMT"), 1);
    m.driver.start(Request::Subscribe).unwrap();
    m.finish();
    assert!(m.driver.status().connected && m.driver.status().subscribed);
    assert_eq!(m.count("AT+QMTSUB="), 1);
}

#[cfg(all(feature = "bg95-gnss", feature = "bg95-mqtt"))]
#[test]
fn disconnected_during_fix_reports_wwan_restore_without_reconnecting_mqtt() {
    let mut m = Modem::new();
    m.connect();
    m.locate(Priority::Gnss);
    m.until("AT+QGPSLOC=2");
    m.reply("+QMTSTAT: 0,1");
    m.reply(POSITION);
    m.finish();
    assert_eq!(m.driver.status().resume, Resume::Failed);
    assert!(!m.driver.status().connected);
    assert_eq!(m.driver.status().error, None);
    assert!(m.driver.status().restored);
    assert_eq!(m.count("AT+QMT"), 0);
    assert_eq!(m.driver.start(SEND), Err(Error::Offline));
}

#[cfg(feature = "bg95-ufs")]
#[test]
fn ufs_reports_capacity_and_forgets_stale_values() {
    let mut m = Modem::new();
    m.driver.start(Request::Ufs).unwrap();
    assert_eq!(m.next().as_deref(), Some(r#"AT+QFLDS="UFS""#));
    m.reply("+QFLDS: 1000000,1562624\r\nOK");
    assert_eq!(m.driver.status().ufs, Some((1_000_000, 1_562_624)));
    m.driver.start(Request::Ufs).unwrap();
    assert_eq!(m.next().as_deref(), Some(r#"AT+QFLDS="UFS""#));
    m.reply("OK");
    assert!(m.driver.status().error.is_some());
    assert_eq!(m.driver.status().ufs, None);
}

#[cfg(feature = "bg95-xtra")]
mod xtra {
    use super::*;

    const INFO: &str = "AT+QGPSCFG=\"xtra_info\"";
    const DOWNLOAD: &str = "AT+QGPSCFG=\"xtra_download\",1";
    const SUCCESS: &str = "+QGPSURC: \"XTRA_DL\",0";

    fn exchange(m: &mut Modem, cmd: &str, response: &str) {
        assert_eq!(m.next().as_deref(), Some(cmd));
        m.reply(response);
    }

    // XTRA 時刻が空でも、網から自動同期できる場合がある。
    fn inspect(m: &mut Modem, request: Request<'_>, time: &str, hours: u16) {
        m.driver.start(request).unwrap();
        exchange(m, "AT+QGPSXTRA?", "+QGPSXTRA: 1\r\nOK");
        exchange(
            m,
            "AT+QGPSXTRATIME?",
            &format!("+QGPSXTRATIME: \"{time}\"\r\nOK"),
        );
        exchange(
            m,
            INFO,
            &format!("+QGPSCFG: \"xtra_info\",{hours}, \"2026/12/16,06:00:00\"\r\nOK"),
        );
        if hours > 0 {
            exchange(
                m,
                "AT+QGPSXTRADATA?",
                "+QGPSXTRADATA: 4320,\"2026/12/16,06:00:00\"\r\nOK",
            );
        }
        if request == Request::XtraStatus {
            exchange(
                m,
                "AT+QGPSCFG=\"xtra_autodownload\"",
                "+QGPSCFG: \"xtra_autodownload\",1\r\nOK",
            );
        }
    }

    #[test]
    fn auto_download_is_only_written_when_requested_and_different() {
        for wanted in [true, false] {
            let mut m = Modem::new();
            m.driver.start(Request::XtraAuto(wanted)).unwrap();
            exchange(&mut m, "AT+QGPSXTRA?", "+QGPSXTRA: 1\r\nOK");
            exchange(
                &mut m,
                "AT+QGPSCFG=\"xtra_autodownload\"",
                "+QGPSCFG: \"xtra_autodownload\",0\r\nOK",
            );
            if wanted {
                exchange(&mut m, "AT+QGPSCFG=\"xtra_autodownload\",1", "OK");
            }
            assert!(!m.driver.busy());
            assert_eq!(m.driver.status().xtra.restart, wanted);
        }
    }

    fn download(m: &mut Modem) {
        inspect(m, Request::XtraRefresh, "", 0);
        exchange(m, "AT+QGPS?", "+QGPS: 0\r\nOK");
        exchange(m, "AT+CEREG?", "+CEREG: 2,5\r\nOK");
        exchange(m, "AT+CGATT?", "+CGATT: 1\r\nOK");
        assert_eq!(m.next().as_deref(), Some(DOWNLOAD));
        m.reply("OK");
        assert!(m.driver.busy());
        assert_eq!(m.driver.tx_byte(), None);
    }

    fn verify_injection(m: &mut Modem, hours: u16) {
        // 適用済みの総期間は分単位。残存時間の判定には使わない。
        exchange(
            m,
            "AT+QGPSXTRADATA?",
            "+QGPSXTRADATA: 4320,\"2026/12/20,06:00:00\"\r\nOK",
        );
        exchange(
            m,
            INFO,
            &format!("+QGPSCFG: \"xtra_info\",{hours},\"2026/12/20,06:00:00\"\r\nOK"),
        );
        assert!(!m.driver.busy());
    }

    fn enable(m: &mut Modem) {
        m.driver.start(Request::XtraEnable).unwrap();
        exchange(m, "AT+QGPSXTRA?", "+QGPSXTRA: 0\r\nOK");
        exchange(m, "AT+QGPSXTRA=1", "OK");
        assert!(!m.driver.busy() && m.driver.status().xtra.restart);
    }

    #[test]
    fn reboot_requires_an_enable_change_and_waits_for_readiness() {
        let mut m = Modem::new();
        assert_eq!(m.driver.start(Request::XtraReboot), Err(Error::Argument));
        enable(&mut m);
        // 設定を読み返せても、再起動前ならまだ更新を始めない。
        m.driver.start(Request::XtraRefresh).unwrap();
        exchange(&mut m, "AT+QGPSXTRA?", "+QGPSXTRA: 1\r\nOK");
        assert_eq!(m.driver.status().error, Some(Error::XtraDisabled));
        assert!(m.driver.status().xtra.restart);
        m.driver.start(Request::XtraReboot).unwrap();
        exchange(&mut m, "AT+CFUN=1,1", "OK");
        assert!(m.driver.busy());
        m.reply("RDY");
        assert!(m.driver.busy());
        assert_eq!(m.driver.tx_byte(), None);
        m.reply("APP RDY");
        assert!(!m.driver.busy());
        let s = m.driver.status();
        assert_eq!(s.error, None);
        assert_eq!(s.xtra.enabled, None);
        assert!(!s.xtra.restart);
        assert_eq!(m.count("AT+CFUN=1,1"), 1);
        assert_eq!(m.driver.start(Request::XtraReboot), Err(Error::Argument));
    }

    #[cfg(feature = "bg95-mqtt")]
    #[test]
    fn reboot_never_tears_down_mqtt_or_retries_after_timeout() {
        let mut m = Modem::new();
        m.connect();
        enable(&mut m);
        assert_eq!(m.driver.start(Request::XtraReboot), Err(Error::Busy));
        assert!(m.driver.status().connected && m.driver.status().subscribed);
        assert_eq!(m.driver.tx_byte(), None);
        m.driver.start(Request::Disconnect).unwrap();
        m.finish();
        m.driver.start(Request::XtraReboot).unwrap();
        exchange(&mut m, "AT+CFUN=1,1", "OK");
        m.advance(60_000);
        assert!(!m.driver.busy());
        assert_eq!(m.driver.status().error, Some(Error::Timeout));
        assert_eq!(m.count("AT+CFUN=1,1"), 1);
    }

    #[cfg(feature = "bg95-ufs")]
    const LIST_FILE: &str = "AT+QFLST=\"UFS:xtra.bin\"";
    #[cfg(feature = "bg95-ufs")]
    const INJECT: &str = "AT+QGPSXTRADATA=\"UFS:xtra.bin\"";
    #[cfg(feature = "bg95-ufs")]
    const UTC: &str = "2026/12/20,08:30:00";

    #[cfg(feature = "bg95-ufs")]
    #[test]
    fn offline_ufs_injection_uses_existing_file_and_preserves_it() {
        let mut m = Modem::new();
        inspect(&mut m, Request::XtraInject, UTC, 0);
        exchange(&mut m, "AT+QGPS?", "+QGPS: 0\r\nOK");
        exchange(&mut m, LIST_FILE, "+QFLST: \"UFS:xtra.bin\",14695\r\nOK");
        exchange(&mut m, INJECT, "OK");
        verify_injection(&mut m, 63);
        let s = m.driver.status();
        assert_eq!(s.error, None);
        assert_eq!(s.xtra.file_bytes, Some(14_695));
        assert_eq!(s.xtra.duration, Some(4320));
        assert_eq!(s.xtra.remaining, Some(63));
        assert_eq!(s.xtra.downloaded, None);
        inspect(&mut m, Request::XtraInject, UTC, 63);
        assert!(!m.driver.busy());
        assert_eq!(m.count(INJECT), 1);
        assert_eq!(m.count("AT+QFDEL"), 0);
        assert_eq!(m.count(DOWNLOAD), 0);
    }

    #[cfg(feature = "bg95-ufs")]
    #[test]
    fn ufs_injection_requires_time_and_nonempty_named_file() {
        for (time, response) in [
            ("", None),
            (UTC, Some("OK")),
            (UTC, Some("+QFLST: \"UFS:xtra.bin\",0\r\nOK")),
            (UTC, Some("+QFLST: \"UFS:xtra.bin.old\",14695\r\nOK")),
        ] {
            let mut m = Modem::new();
            inspect(&mut m, Request::XtraInject, time, 0);
            exchange(&mut m, "AT+QGPS?", "+QGPS: 0\r\nOK");
            if let Some(lines) = response {
                exchange(&mut m, LIST_FILE, lines);
            }
            assert!(!m.driver.busy());
            assert_eq!(m.driver.status().error, Some(Error::Unverified));
            assert_eq!(m.count(INJECT), 0);
        }
    }

    #[test]
    fn status_never_enables_or_refreshes() {
        let mut m = Modem::new();
        m.driver.start(Request::XtraStatus).unwrap();
        exchange(&mut m, "AT+QGPSXTRA?", "+QGPSXTRA: 0\r\nOK");
        assert!(!m.driver.busy());
        assert_eq!(m.driver.status().xtra.enabled, Some(false));
        assert_eq!(m.driver.status().error, None);
        inspect(&mut m, Request::XtraStatus, "2026/12/20,08:30:00", 0);
        assert!(!m.driver.busy());
        assert_eq!(m.driver.status().xtra.enabled, Some(true));
        assert_eq!(m.driver.status().xtra.remaining, Some(0));
        assert_eq!(m.driver.status().error, None);
    }

    #[test]
    fn enable_changes_only_a_disabled_module_and_leaves_reboot_to_the_caller() {
        for enabled in [true, false] {
            let mut m = Modem::new();
            m.driver.start(Request::XtraEnable).unwrap();
            exchange(
                &mut m,
                "AT+QGPSXTRA?",
                if enabled {
                    "+QGPSXTRA: 1\r\nOK"
                } else {
                    "+QGPSXTRA: 0\r\nOK"
                },
            );
            if !enabled {
                exchange(&mut m, "AT+QGPSXTRA=1", "OK");
            }
            assert!(!m.driver.busy());
            assert_eq!(m.driver.status().xtra.restart, !enabled);
            assert_eq!(m.driver.status().error, None);
        }
    }

    #[test]
    fn refresh_does_not_download_over_valid_data() {
        let mut m = Modem::new();
        inspect(&mut m, Request::XtraRefresh, "2026/12/20,08:30:00", 1);
        assert!(!m.driver.busy());
        assert_eq!(m.driver.status().error, None);
        assert_eq!(m.driver.status().xtra.remaining, Some(1));
        assert_eq!(m.count(DOWNLOAD), 0);
    }

    #[test]
    fn missing_validity_is_neither_a_cache_hit_nor_an_expired_file() {
        let mut m = Modem::new();
        inspect(&mut m, Request::XtraStatus, "2026/12/20,08:30:00", 25);
        assert_eq!(m.driver.status().xtra.remaining, Some(25));
        m.driver.start(Request::XtraRefresh).unwrap();
        exchange(&mut m, "AT+QGPSXTRA?", "+QGPSXTRA: 1\r\nOK");
        exchange(&mut m, "AT+QGPSXTRATIME?", "+QGPSXTRATIME: \"\"\r\nOK");
        exchange(&mut m, INFO, "OK");
        assert!(!m.driver.busy());
        assert!(m.driver.status().error.is_some());
        assert_eq!(m.driver.status().xtra.remaining, None);
        assert_eq!(m.count(DOWNLOAD), 0);
    }

    #[test]
    fn expired_data_needs_download_urc_and_new_validity() {
        let mut m = Modem::new();
        m.advance(u32::MAX - 1_000);
        download(&mut m);
        m.advance(20_000);
        assert!(m.driver.busy());
        assert_eq!(m.driver.tx_byte(), None);
        m.reply(SUCCESS);
        verify_injection(&mut m, 67);
        let s = m.driver.status();
        assert_eq!(s.error, None);
        assert_eq!(s.xtra.downloaded, Some(true));
        assert_eq!(s.xtra.remaining, Some(67));
        assert_eq!(m.count(DOWNLOAD), 1);
    }

    #[cfg(not(feature = "bg95-ufs"))]
    #[test]
    fn internal_download_and_fix_work_without_file_commands() {
        let mut m = Modem::new();
        assert_eq!(m.driver.start(Request::XtraInject), Err(Error::Argument));
        download(&mut m);
        m.reply(SUCCESS);
        verify_injection(&mut m, 67);
        assert_eq!(m.driver.status().xtra.downloaded, Some(true));
        assert_eq!(m.driver.status().error, None);
        m.locate(Priority::Gnss);
        m.finish();
        assert!(m.driver.status().fix.is_some() && m.driver.status().restored);
        assert_eq!(m.driver.status().error, None);
        assert_eq!(m.count("AT+QF"), 0);
        assert_eq!(m.count("AT+QGPSXTRADATA="), 0);
    }

    #[test]
    fn successful_transfer_alone_does_not_prove_validity() {
        let mut m = Modem::new();
        download(&mut m);
        m.reply(SUCCESS);
        verify_injection(&mut m, 0);
        assert!(m.driver.status().error.is_some());
    }

    #[test]
    fn recheck_stopped_gnss_and_network_before_downloading() {
        for (running, registered) in [(true, true), (false, false), (false, true)] {
            let mut m = Modem::new();
            inspect(&mut m, Request::XtraRefresh, "", 0);
            if running {
                exchange(&mut m, "AT+QGPS?", "+QGPS: 1\r\nOK");
            } else {
                exchange(&mut m, "AT+QGPS?", "+QGPS: 0\r\nOK");
                if registered {
                    exchange(&mut m, "AT+CEREG?", "+CEREG: 2,1\r\nOK");
                } else {
                    exchange(&mut m, "AT+CEREG?", "+CEREG: 2,2\r\nOK");
                }
                if m.driver.busy() {
                    exchange(&mut m, "AT+CGATT?", "+CGATT: 0\r\nOK");
                }
            }
            assert!(!m.driver.busy());
            assert!(m.driver.status().error.is_some());
            assert_eq!(m.count(DOWNLOAD), 0);
        }
    }

    #[test]
    fn failed_transfer_does_not_block_unassisted_positioning() {
        let mut m = Modem::new();
        download(&mut m);
        assert_eq!(
            m.driver.request_fix(Priority::Gnss, 10_000, 30_000),
            Err(Error::Busy)
        );
        m.reply("+QGPSURC: \"XTRA_DL\",-1");
        assert!(!m.driver.busy());
        assert_eq!(m.driver.status().error, Some(Error::Download));
        assert_eq!(m.driver.status().xtra.downloaded, Some(false));
        m.locate(Priority::Gnss);
        assert_eq!(m.driver.start(Request::XtraRefresh), Err(Error::Busy));
        m.finish();
        let s = m.driver.status();
        assert!(s.fix.is_some() && s.restored);
        assert_eq!(s.error, None);
        assert_eq!(m.count(DOWNLOAD), 1);
    }

    #[test]
    fn delayed_urc_after_timeout_cannot_complete_a_new_command() {
        let mut m = Modem::new();
        download(&mut m);
        m.advance(180_000);
        assert!(!m.driver.busy());
        assert_eq!(m.driver.status().error, Some(Error::Timeout));
        m.driver.start(Request::At).unwrap();
        let cmd = m.next().unwrap();
        if cmd == "AT+CFUN?" {
            m.answer(&cmd);
            assert_eq!(m.next().as_deref(), Some("AT"));
        } else {
            assert_eq!(cmd, "AT");
        }
        m.reply(SUCCESS);
        assert!(m.driver.busy());
        assert_ne!(m.driver.status().xtra.downloaded, Some(true));
        m.reply("OK");
        assert!(!m.driver.busy());
        assert_eq!(m.driver.status().error, None);
    }
}

#[cfg(feature = "bg95-xtra-init")]
mod init_xtra {
    use super::*;

    const READ: &str = "AT+QGPSXTRA?";
    const READ_AUTO: &str = r#"AT+QGPSCFG="xtra_autodownload""#;
    const ENABLE: &str = "AT+QGPSXTRA=1";
    const ENABLE_AUTO: &str = r#"AT+QGPSCFG="xtra_autodownload",1"#;
    const REBOOT: &str = "AT+CFUN=1,1";

    fn exchange(m: &mut Modem, cmd: &str, response: &str) {
        assert_eq!(m.next().as_deref(), Some(cmd));
        m.reply(response);
    }

    fn settings(m: &mut Modem, enabled: u8, auto: u8) {
        exchange(m, READ, &format!("+QGPSXTRA: {enabled}\r\nOK"));
        exchange(
            m,
            READ_AUTO,
            &format!("+QGPSCFG: \"xtra_autodownload\",{auto}\r\nOK"),
        );
    }

    fn reboot(m: &mut Modem) {
        exchange(m, REBOOT, "OK");
        m.reply("RDY");
        assert!(m.driver.busy());
        assert_eq!(m.driver.tx_byte(), None);
        m.reply("APP RDY");
        exchange(m, "AT+CFUN?", "+CFUN: 1\r\nOK");
    }

    fn done(m: &Modem, expected: Option<Error>) {
        assert!(!m.driver.busy(), "{:?}", m.commands);
        assert_eq!(m.driver.tx_byte(), None);
        assert_eq!(m.driver.status().error, expected);
    }

    #[test]
    fn writes_only_disabled_settings_then_reboots_once_and_reads_back() {
        for (enabled, auto) in [(1, 1), (0, 1), (1, 0), (0, 0)] {
            let mut m = Modem::new();
            m.driver.init_xtra_auto().unwrap();
            settings(&mut m, enabled, auto);
            if enabled == 0 {
                exchange(&mut m, ENABLE, "OK");
            }
            if auto == 0 {
                exchange(&mut m, ENABLE_AUTO, "OK");
            }
            if enabled == 0 || auto == 0 {
                reboot(&mut m);
                settings(&mut m, 1, 1);
            }
            done(&m, None);
            assert_eq!(m.count(REBOOT), usize::from(enabled == 0 || auto == 0));
        }
    }

    #[test]
    fn readback_mismatch_never_rewrites_or_reboots_again() {
        for (enabled, auto) in [(0, 1), (1, 0), (0, 0)] {
            let mut m = Modem::new();
            m.driver.init_xtra_auto().unwrap();
            settings(&mut m, 0, 0);
            exchange(&mut m, ENABLE, "OK");
            exchange(&mut m, ENABLE_AUTO, "OK");
            reboot(&mut m);
            settings(&mut m, enabled, auto);
            done(&m, Some(Error::Unverified));
            assert_eq!(m.count(REBOOT), 1);
        }
    }

    #[test]
    fn missing_app_ready_has_a_deadline_even_across_tick_wrap() {
        let mut m = Modem::new();
        m.advance(u32::MAX - 2_000);
        m.driver.init_xtra_auto().unwrap();
        settings(&mut m, 1, 0);
        exchange(&mut m, ENABLE_AUTO, "OK");
        exchange(&mut m, REBOOT, "OK");
        m.reply("RDY");
        m.advance(44_900);
        assert!(m.driver.busy());
        m.advance(100);
        done(&m, Some(Error::Timeout));
        assert_eq!(m.count(REBOOT), 1);
        m.driver.start(Request::At).unwrap();
        exchange(&mut m, "AT+CFUN?", "+CFUN: 1\r\nOK");
        exchange(&mut m, "AT", "OK");
        done(&m, None);
    }

    #[test]
    fn missing_or_bad_value_never_triggers_a_write() {
        for response in ["OK", "+QGPSXTRA: 2\r\nOK"] {
            let mut m = Modem::new();
            m.driver.init_xtra_auto().unwrap();
            exchange(&mut m, READ, response);
            done(&m, Some(Error::Malformed));
        }
        let mut m = Modem::new();
        m.driver.init_xtra_auto().unwrap();
        exchange(&mut m, READ, "+QGPSXTRA: 0\r\nOK");
        exchange(&mut m, READ_AUTO, "+QGPSCFG: \"xtra_autodownload\",2\r\nOK");
        done(&m, Some(Error::Malformed));
    }

    #[test]
    fn cme_stops_the_sequence_without_resetting_the_modem() {
        let mut m = Modem::new();
        m.driver.init_xtra_auto().unwrap();
        settings(&mut m, 0, 0);
        exchange(&mut m, ENABLE, "+CME ERROR: 504");
        done(&m, Some(Error::Cme(504)));
        assert_eq!(m.count(REBOOT), 0);
    }

    #[cfg(feature = "bg95-mqtt")]
    #[test]
    fn connected_mqtt_session_is_left_alone() {
        let mut m = Modem::new();
        m.connect();
        assert_eq!(m.driver.init_xtra_auto(), Err(Error::Busy));
        done(&m, None);
        assert!(m.driver.status().connected && m.driver.status().subscribed);
    }
}

#[cfg(feature = "bg95-mqtt-extra")]
mod remote {
    use super::*;

    #[test]
    fn extra_topics_require_matching_urcs_without_renewing_main_subscription() {
        let mut m = Modem::new();
        assert_eq!(m.driver.subscribe_extra(b"lab/cmd"), Err(Error::Offline));
        m.connect();
        let ack = m.driver.status().last_ack_ms;
        let generation = m.driver.status().generation;
        m.driver.subscribe_extra(b"lab/cmd").unwrap();
        assert_eq!(m.driver.unsubscribe_extra(b"lab/cmd"), Err(Error::Busy));
        #[cfg(feature = "bg95-remote")]
        assert_eq!(m.driver.diagnostic_at(b"AT"), Err(Error::Busy));
        assert_eq!(m.next().unwrap(), r#"AT+QMTSUB=0,2,"lab/cmd",0"#);
        m.reply("+QMTSUB: 0,2,0,0\r\nOK\r\n+QMTSUB: 0,1,0,0\r\n+QMTSUB: 1,2,0,0");
        assert!(m.driver.busy());
        m.reply("+QMTSUB: 0,2,0,0");
        assert_eq!(m.driver.status().error, None);
        m.driver.publish_extra(b"lab/dbg", b"start").unwrap();
        assert_eq!(
            m.next().unwrap(),
            r#"AT+QMTPUBEX=0,0,0,0,"lab/dbg","start""#
        );
        m.reply("+QMTPUB: 0,0,0\r\nOK\r\n+QMTPUB: 0,3,0\r\n+QMTPUB: 1,0,0");
        assert!(m.driver.busy());
        m.reply("+QMTPUBEX: 0,0,0");
        assert_eq!(m.driver.status().error, None);
        m.driver.unsubscribe_extra(b"lab/cmd").unwrap();
        assert_eq!(m.next().unwrap(), r#"AT+QMTUNS=0,3,"lab/cmd""#);
        m.reply("+QMTUNS: 0,3,0\r\nOK\r\n+QMTUNS: 0,2,0\r\n+QMTUNS: 0,3,1,1");
        assert!(m.driver.busy());
        m.reply("+QMTUNS: 0,3,0");
        let s = m.driver.status();
        assert_eq!(s.error, None);
        assert!(s.connected && s.subscribed && !m.driver.busy());
        assert_eq!((s.generation, s.last_ack_ms), (generation, ack));
        m.driver.start(Request::Subscribe).unwrap();
        assert_eq!(m.next().unwrap(), r#"AT+QMTSUB=0,4,"lab/set",0"#);
        m.reply("OK\r\n+QMTSUB: 0,4,0,0");
        assert_ne!(m.driver.status().last_ack_ms, ack);
    }

    #[test]
    fn extra_rejection_preserves_main_subscription_and_timeout_requires_resync() {
        let mut m = Modem::new();
        m.connect();
        let ack = m.driver.status().last_ack_ms;
        m.driver.subscribe_extra(b"lab/cmd").unwrap();
        m.next().unwrap();
        m.reply("OK\r\n+QMTSUB: 0,2,0,128");
        assert_eq!(m.driver.status().error, Some(Error::Mqtt(128)));
        assert_eq!(m.driver.status().failed_at, Stage::SubscribeExtra);
        assert!(m.driver.status().subscribed && m.driver.status().connected);
        assert_eq!(m.driver.status().last_ack_ms, ack);
        m.driver.unsubscribe_extra(b"lab/cmd").unwrap();
        m.next().unwrap();
        m.reply("OK");
        m.advance(20_000);
        assert_eq!(m.driver.status().error, Some(Error::Timeout));
        assert!(!m.driver.status().subscribed && !m.driver.status().connected);
        m.driver.start(Request::At).unwrap();
        assert_eq!(m.next().unwrap(), "AT+CFUN?");
        m.reply("OK\r\n+QMTUNS: 0,3,0");
        assert_eq!(m.driver.status().stage, Stage::Sync);
        m.reply("+CFUN: 1\r\nOK");
        assert_eq!(m.next().unwrap(), "AT");
        m.reply("OK");
        assert_eq!(m.driver.status().error, None);
    }

    #[test]
    fn extra_publish_uses_the_entire_tx_line_and_rejects_one_byte_more() {
        let mut m = Modem::new();
        m.connect();
        let topic = "t".repeat(64);
        const MAX: usize = if cfg!(feature = "bg95-remote") {
            165
        } else {
            102
        };
        let body = "x".repeat(MAX);
        assert_eq!(
            m.driver.publish_extra(topic.as_bytes(), &[b'x'; MAX + 1]),
            Err(Error::Argument)
        );
        assert!(!m.driver.busy());
        assert_eq!(m.driver.tx_byte(), None);
        m.driver
            .publish_extra(topic.as_bytes(), body.as_bytes())
            .unwrap();
        assert_eq!(
            m.next().unwrap(),
            format!(r#"AT+QMTPUBEX=0,0,0,0,"{topic}","{body}""#)
        );
        m.reply("OK\r\n+QMTPUBEX: 0,0,0");
        assert!(!m.driver.busy());
        assert_eq!(m.driver.status().error, None);
    }

    #[test]
    fn extra_operations_stop_on_connection_loss() {
        for stage in [
            Stage::SubscribeExtra,
            Stage::UnsubscribeExtra,
            Stage::PublishExtra,
        ] {
            let mut m = Modem::new();
            m.connect();
            let late = match stage {
                Stage::SubscribeExtra => {
                    m.driver.subscribe_extra(b"lab/cmd").unwrap();
                    "+QMTSUB: 0,2,0,0"
                }
                Stage::UnsubscribeExtra => {
                    m.driver.unsubscribe_extra(b"lab/cmd").unwrap();
                    "+QMTUNS: 0,2,0"
                }
                _ => {
                    m.driver.publish_extra(b"lab/dbg", b"test").unwrap();
                    "+QMTPUBEX: 0,0,0"
                }
            };
            m.next().unwrap();
            m.reply("OK\r\n+QMTSTAT: 0,1");
            m.reply(late);
            let s = m.driver.status();
            assert!(!m.driver.busy() && !s.connected && !s.subscribed);
            assert_eq!((s.failed_at, s.error), (stage, Some(Error::Offline)));
            assert_eq!(s.last_ack_ms, None);
        }
    }

    #[cfg(not(feature = "bg95-remote"))]
    #[test]
    fn extra_keeps_normal_mqtt_buffers() {
        assert_eq!(
            (command::TX_BYTES, LINE_BYTES, PAYLOAD_BYTES),
            (192, 240, 96)
        );
        let mut m = Modem::new();
        let payload = "a".repeat(96);
        m.reply(&format!(r#"+QMTRECV: 0,0,"lab/cmd",96,"{payload}""#));
        assert_eq!(
            m.driver.read_message(),
            Some((&b"lab/cmd"[..], payload.as_bytes()))
        );
        m.reply(&format!(r#"+QMTRECV: 0,0,"lab/cmd","{payload}x""#));
        assert_eq!(m.driver.read_message(), None);
        assert_eq!(m.driver.status().dropped, 1);
        assert_eq!(m.driver.status().rx_errors, 0);
    }

    #[cfg(feature = "bg95-identity")]
    #[test]
    fn only_remote_drops_subscription_on_identity_timeout() {
        let mut m = Modem::new();
        m.connect();
        m.driver.request_identity(Identity::Imei).unwrap();
        m.next().unwrap();
        m.advance(5_000);
        let s = m.driver.status();
        assert_eq!(s.error, Some(Error::Timeout));
        assert_eq!(s.connected, !cfg!(feature = "bg95-remote"));
        assert_eq!(s.subscribed, !cfg!(feature = "bg95-remote"));
    }

    #[cfg(feature = "bg95-remote")]
    #[test]
    fn diagnostic_sanitizes_multiline_results_without_capturing_urcs() {
        let mut m = Modem::new();
        m.connect();
        let ack = m.driver.status().last_ack_ms;
        m.driver.diagnostic_at(b"AT+QTEST?").unwrap();
        m.reply("OK");
        assert_eq!(m.next().unwrap(), "AT+QTEST?");
        m.reply("AT+QTEST?\r\n+QTEST: 0,\"a\\b\"\r\n+CEREG: 5\r\n+QIURC: \"recv\",1");
        m.reply("+QMTRECV: 0,0,\"lab/set\",3,\"set\"\r\n+QMTSUB: 0,9,0,0");
        m.reply("+QMTRECV: 1,0,\"foreign\",\"ignored\"\r\n+QTEST: 1\r\n+CSQ: 22,99");
        assert!(m.driver.diagnostic_response().is_empty());
        assert_eq!(
            m.driver.read_message(),
            Some((&b"lab/set"[..], &b"set"[..]))
        );
        assert_eq!(m.driver.take_registration_urc(), Some(5));
        m.reply("OK");
        assert_eq!(m.driver.status().error, None);
        let expected = b"+QTEST: 0,*a*b***+QTEST: 1**OK";
        assert_eq!(m.driver.diagnostic_response(), expected);
        m.driver.publish_diagnostic_response(b"lab/cmdres").unwrap();
        assert_eq!(
            m.next().unwrap(),
            r#"AT+QMTPUBEX=0,0,0,0,"lab/cmdres","+QTEST: 0,*a*b***+QTEST: 1**OK""#
        );
        m.reply("OK\r\n+QMTPUB: 0,0,0");
        assert_eq!(m.driver.status().last_ack_ms, ack);
        assert!(m.driver.diagnostic_response().is_empty());
        assert_eq!(
            m.driver.publish_diagnostic_response(b"lab/cmdres"),
            Err(Error::Argument)
        );
    }

    #[cfg(all(feature = "bg95-remote", any(feature = "bg95-ping", feature = "bg95-dns")))]
    #[test]
    fn diagnostic_probe_only_accepts_enabled_ip_queries() {
        let mut m = Modem::new();
        m.connect();
        assert!(valid_dns_host(b"broker.test"));
        assert!(!valid_dns_host(b"192.0.2.1"));
        for bad in [
            Request::At,
            Request::Shutdown,
            Request::Deactivate,
            Request::Ping(b"broker.test"),
            Request::Ping(b"0.0.0.0"),
            Request::Dns(b"192.0.2.1"),
            Request::Dns(b"bad..test"),
            Request::Dns(b"host\",1"),
            #[cfg(not(feature = "bg95-ping"))]
            Request::Ping(b"192.0.2.1"),
            #[cfg(not(feature = "bg95-dns"))]
            Request::Dns(b"broker.test"),
        ] {
            assert_eq!(m.driver.diagnostic_probe(bad), Err(Error::Argument));
            assert_eq!(m.driver.tx_byte(), None);
            assert!(!m.driver.busy());
        }
    }

    #[cfg(all(feature = "bg95-remote", feature = "bg95-ping"))]
    #[test]
    fn remote_ping_collects_the_matching_packet_and_totals_only() {
        let mut m = Modem::new();
        m.connect();
        let ack = m.driver.status().last_ack_ms;
        let ping = Request::Ping(b"192.0.2.1");
        m.driver.diagnostic_probe(ping).unwrap();
        assert_eq!(m.driver.diagnostic_probe(ping), Err(Error::Busy));
        m.reply("OK\r\n+QPING: 569");
        assert_eq!(m.next().unwrap(), r#"AT+QPING=1,"192.0.2.1",5,1"#);
        m.reply("+QPING: 569\r\nOK\r\n+CEREG: 5\r\n+QPING: 0,\"192.0.2.2\",32,18,42");
        m.advance(5_000);
        m.reply("+QPING: 0,\"192.0.2.1\",32,20,50\r\n+QMTRECV: 0,0,\"lab/set\",\"set\"");
        assert!(m.driver.busy());
        assert!(m.driver.diagnostic_response().is_empty());
        assert_eq!(m.driver.take_registration_urc(), Some(5));
        assert_eq!(m.driver.read_message(), Some((&b"lab/set"[..], &b"set"[..])));
        m.reply("+QPING: 0,1,1,0,20,20,20");
        assert_eq!(m.driver.status().error, None);
        assert_eq!(
            m.driver.diagnostic_response(),
            b"+QPING: 0,*192.0.2.1*,32,20,50**+QPING: 0,1,1,0,20,20,20"
        );
        m.driver.publish_diagnostic_response(b"lab/cmdres").unwrap();
        assert_eq!(
            m.next().unwrap(),
            r#"AT+QMTPUBEX=0,0,0,0,"lab/cmdres","+QPING: 0,*192.0.2.1*,32,20,50**+QPING: 0,1,1,0,20,20,20""#
        );
        m.reply("OK\r\n+QMTPUB: 0,0,0");
        assert_eq!(m.driver.status().last_ack_ms, ack);
        m.driver.diagnostic_probe(ping).unwrap();
        m.next().unwrap();
        m.reply("OK\r\n+QPING: 0,\"192.0.2.2\",32,20,50\r\n+QPING: 0,1,1,0,20,20,20");
        assert_eq!(m.driver.status().error, Some(Error::Offline));
        assert!(m.driver.diagnostic_response().is_empty());
        m.driver.diagnostic_probe(ping).unwrap();
        m.next().unwrap();
        m.reply("OK\r\n+QPING: 569");
        assert_eq!(m.driver.diagnostic_response(), b"+QPING: 569");
        m.driver.start(ping).unwrap();
        m.next().unwrap();
        m.reply("OK\r\n+QPING: 569");
        assert!(m.driver.diagnostic_response().is_empty());
    }

    #[cfg(all(feature = "bg95-remote", feature = "bg95-dns"))]
    #[test]
    fn remote_dns_collects_the_header_and_all_its_addresses() {
        let mut m = Modem::new();
        m.connect();
        let dns = Request::Dns(b"broker.test");
        m.driver.diagnostic_probe(dns).unwrap();
        assert_eq!(m.next().unwrap(), r#"AT+QIDNSGIP=1,"broker.test""#);
        m.reply("+QIURC: \"dnsgip\",568\r\nOK\r\n+QIURC: \"dnsgip\",\"192.0.2.9\"");
        m.advance(60_000);
        m.reply("+QIURC: \"dnsgip\",0,2,60\r\n+QIURC: \"dnsgip\",\"192.0.2.1\"");
        assert!(m.driver.busy());
        assert!(m.driver.diagnostic_response().is_empty());
        m.reply("+QPING: 569\r\n+QIURC: \"recv\",1\r\n+QIURC: \"dnsgip\",\"192.0.2.2\"");
        assert_eq!(m.driver.status().error, None);
        assert_eq!(
            m.driver.diagnostic_response(),
            b"+QIURC: *dnsgip*,0,2,60**+QIURC: *dnsgip*,*192.0.2.1***+QIURC: *dnsgip*,*192.0.2.2*"
        );
        for (response, expected, error) in [
            (
                "OK\r\n+QIURC: \"dnsgip\",568",
                "+QIURC: *dnsgip*,568",
                Error::Offline,
            ),
            ("ERROR", "ERROR", Error::Response),
            ("+CME ERROR: 30", "+CME ERROR: 30", Error::Cme(30)),
        ] {
            m.driver.diagnostic_probe(dns).unwrap();
            m.next().unwrap();
            m.reply(response);
            assert_eq!(m.driver.status().error, Some(error));
            assert_eq!(m.driver.diagnostic_response(), expected.as_bytes());
            assert!(m.driver.status().connected && m.driver.status().subscribed);
        }
        m.driver.start(dns).unwrap();
        m.next().unwrap();
        m.reply("OK\r\n+QIURC: \"dnsgip\",568");
        assert!(m.driver.diagnostic_response().is_empty());
    }

    #[cfg(all(feature = "bg95-remote", feature = "bg95-dns"))]
    #[test]
    fn remote_dns_waits_for_the_last_address_even_when_the_output_is_full() {
        let mut m = Modem::new();
        m.connect();
        m.driver
            .diagnostic_probe(Request::Dns(b"broker.test"))
            .unwrap();
        m.next().unwrap();
        m.reply("OK\r\n+QIURC: \"dnsgip\",0,9,60");
        for n in 1..=9 {
            assert!(m.driver.busy());
            assert!(m.driver.diagnostic_response().is_empty());
            m.reply(&format!("+QIURC: \"dnsgip\",\"192.0.2.{n}\""));
        }
        assert_eq!(m.driver.status().error, None);
        assert_eq!(m.driver.diagnostic_response().len(), 196);
        m.driver.publish_diagnostic_response(b"lab/cmdres").unwrap();
        assert!(m.next().unwrap().ends_with('"'));
    }

    #[cfg(all(feature = "bg95-remote", any(feature = "bg95-ping", feature = "bg95-dns")))]
    #[test]
    fn incomplete_remote_probe_revokes_commands_and_discards_late_replies() {
        for (request, deadline, partial, late) in [
            #[cfg(feature = "bg95-ping")]
            (
                Request::Ping(b"192.0.2.1"),
                10_000,
                "+QPING: 0,\"192.0.2.1\",32,20,50",
                "+QPING: 0,1,1,0,20,20,20",
            ),
            #[cfg(feature = "bg95-dns")]
            (
                Request::Dns(b"broker.test"),
                65_000,
                "+QIURC: \"dnsgip\",0,1,60",
                "+QIURC: \"dnsgip\",\"192.0.2.1\"",
            ),
        ] {
            for fault in ["timeout", "mqtt", "pdp", "abort", "rx", "reset", "malformed"] {
                let mut m = Modem::new();
                m.connect();
                m.advance(u32::MAX - 2_000 - m.now);
                m.driver.diagnostic_probe(request).unwrap();
                let start = m.now;
                m.next().unwrap();
                m.reply(&format!("OK\r\n{partial}"));
                m.advance(deadline - m.now.wrapping_sub(start) - 1);
                assert!(m.driver.busy());
                match fault {
                    "mqtt" => m.reply("+QMTSTAT: 0,1"),
                    "pdp" => m.reply("+QIURC: \"pdpdeact\",1"),
                    "abort" => m.driver.abort(),
                    "rx" => m.driver.rx_fault(),
                    "reset" => m.reply("RDY"),
                    "malformed" => m.reply("+QIURC: \"pdpdeact\",bad"),
                    _ => m.advance(1),
                }
                assert!(!m.driver.busy(), "{fault}");
                assert!(!m.driver.status().connected && !m.driver.status().subscribed);
                if fault == "timeout" {
                    assert_eq!(m.driver.status().error, Some(Error::Timeout));
                }
                m.reply(late);
                assert!(m.driver.diagnostic_response().is_empty());
                assert_eq!(
                    m.driver.publish_diagnostic_response(b"lab/cmdres"),
                    Err(Error::Unverified)
                );
                if fault != "reset" {
                    assert_eq!(m.driver.start(request), Err(Error::Unverified));
                }
            }
        }
    }

    #[cfg(feature = "bg95-remote")]
    #[test]
    fn diagnostic_returns_terminal_errors_and_only_the_requested_query() {
        let mut m = Modem::new();
        for (at, reply, expected, error) in [
            (
                "AT+CEREG?",
                "+CEREG: 1\r\n+CEREG: 2,5\r\nOK",
                "+CEREG: 2,5**OK",
                None,
            ),
            ("AT+CSQ", "+CSQ: 18,99\r\nOK", "+CSQ: 18,99**OK", None),
            ("ATI", "Quectel\r\nBG95\r\nOK", "Quectel**BG95**OK", None),
            (
                "at+qgmr",
                "at+qgmr\r\nBG95_TEST\r\nOK",
                "BG95_TEST**OK",
                None,
            ),
            ("aT+qCciD", "+QCCID: 0000\r\nOK", "+QCCID: 0000**OK", None),
            (
                "At+CIMI",
                "000000000000000\r\nOK",
                "000000000000000**OK",
                None,
            ),
            ("AT+CNUM", "+CNUM: \"+00\"\r\nOK", "+CNUM: *+00***OK", None),
            (
                r#"at+qcfg="band""#,
                "+QCFG: \"band\",0\r\nOK",
                "+QCFG: *band*,0**OK",
                None,
            ),
            (
                "AT+TEST",
                "+CME ERROR: 516",
                "+CME ERROR: 516",
                Some(Error::Cme(516)),
            ),
            ("AT+TEST", "ERROR", "ERROR", Some(Error::Response)),
        ] {
            m.driver.diagnostic_at(at.as_bytes()).unwrap();
            assert_eq!(m.next().unwrap(), at);
            m.reply(reply);
            assert_eq!(m.driver.status().error, error);
            assert_eq!(m.driver.diagnostic_response(), expected.as_bytes());
            assert_eq!(m.driver.tx_byte(), None);
        }
    }

    #[cfg(feature = "bg95-remote")]
    #[test]
    fn diagnostic_response_truncates_in_place_and_can_be_published_without_copy() {
        let mut m = Modem::new();
        m.connect();
        m.driver.diagnostic_at(b"ATI").unwrap();
        m.next().unwrap();
        m.reply(&"a".repeat(203));
        m.reply("OK");
        assert_eq!(m.driver.diagnostic_response(), &[b'a'; 196]);
        assert_eq!(
            m.driver.publish_diagnostic_response(&[b't'; 34]),
            Err(Error::Argument)
        );
        assert_eq!(m.driver.tx_byte(), None);
        let topic = "t".repeat(33);
        m.driver
            .publish_diagnostic_response(topic.as_bytes())
            .unwrap();
        assert_eq!(
            m.next().unwrap(),
            format!("AT+QMTPUBEX=0,0,0,0,\"{topic}\",\"{}\"", "a".repeat(196))
        );
        m.reply("OK\r\n+QMTPUB: 0,0,0");
        assert_eq!(m.driver.status().error, None);
    }

    #[cfg(feature = "bg95-remote")]
    #[test]
    fn diagnostic_transport_errors_discard_partial_output() {
        for failure in [
            Error::Offline,
            Error::Reset,
            Error::Timeout,
            Error::Rx,
            Error::Cancelled,
        ] {
            let mut m = Modem::new();
            m.connect();
            m.driver.diagnostic_at(b"ATI").unwrap();
            m.next().unwrap();
            m.reply("Quectel");
            match failure {
                Error::Offline => m.reply("+QMTSTAT: 0,1"),
                Error::Reset => m.reply("RDY"),
                Error::Rx => m.driver.rx_fault(),
                Error::Cancelled => m.driver.abort(),
                _ => m.advance(5_000),
            }
            m.reply("OK");
            assert_eq!(m.driver.status().error, Some(failure));
            assert!(!m.driver.status().connected && !m.driver.status().subscribed);
            assert!(m.driver.diagnostic_response().is_empty());
        }
    }

    #[test]
    fn remote_arguments_reject_control_bytes_and_cannot_modify_main_filter() {
        let mut m = Modem::new();
        m.connect();
        let d = &mut m.driver;
        for t in [
            &b"lab/set"[..],
            b"lab/#",
            b"lab/+",
            b"",
            b"bad\"",
            &[b'x'; 65],
        ] {
            assert_eq!(d.subscribe_extra(t), Err(Error::Argument));
            assert_eq!(d.unsubscribe_extra(t), Err(Error::Argument));
            assert_eq!(d.publish_extra(t, b"hello"), Err(Error::Argument));
        }
        for p in [&b""[..], b"AT\rAT", b"AT\n", b"AT\x1b", b"AT\x00"] {
            #[cfg(feature = "bg95-remote")]
            assert_eq!(d.diagnostic_at(p), Err(Error::Argument));
            assert_eq!(d.publish_extra(b"lab/dbg", p), Err(Error::Argument));
        }
        assert_eq!(
            d.publish_extra(&[b't'; 64], &[b'x'; 166]),
            Err(Error::Argument)
        );
        assert_eq!(d.tx_byte(), None);
        assert!(!d.busy());
    }

    #[cfg(feature = "bg95-remote")]
    #[test]
    fn remote_receives_200_bytes_with_or_without_length_and_esc_only_in_payload() {
        let mut m = Modem::new();
        let topic = "gps/rf02/cmd/000000000000000";
        let payload = "a".repeat(200);
        for length in ["", "200,"] {
            let text = format!("+QMTRECV: 0,65535,\"{topic}\",{length}\"{payload}\"");
            m.reply(&text);
            assert_eq!(
                m.driver.read_message(),
                Some((topic.as_bytes(), payload.as_bytes()))
            );
        }
        m.reply(&format!("+QMTRECV: 0,0,\"{topic}\",\"{payload}x\""));
        assert_eq!(m.driver.status().dropped, 1);
        assert_eq!(m.driver.status().rx_errors, 0);
        m.reply("+QMTRECV: 0,0,\"lab/set\",3,\"a\x1bb\"");
        assert_eq!(
            m.driver.read_message(),
            Some((&b"lab/set"[..], &b"a\x1bb"[..]))
        );
        assert_eq!(parse(b"+QMTRECV: 0,0,\"bad\x1b\",\"abc\""), Line::Malformed);
        assert_eq!(parse(b"+CEREG: \x1b"), Line::Malformed);
        assert_eq!(parse(b"+QMTRECV: 0,0,\"abc\",\"a\x1ab\""), Line::Malformed);
    }
}

#[test]
fn shutdown_observation_requires_the_final_byte_and_follows_notification_order() {
    let mut m = Modem::new();
    m.driver.start(Request::Shutdown).unwrap();
    for &byte in b"AT+QPOWD=1\r" {
        assert_eq!(m.driver.status().power_event, PowerEvent::Unknown);
        assert_eq!(m.driver.tx_byte(), Some(byte));
        m.driver.tx_sent();
    }
    assert_eq!(m.driver.status().power_event, PowerEvent::ShutdownSent(0));
    m.reply("OK\r\nPOWERED DOWN");
    assert_eq!(m.driver.status().power_event, PowerEvent::PoweredDown);
    m.reply("RDY");
    assert_eq!(m.driver.status().power_event, PowerEvent::Ready);
    m.reply("POWERED DOWN");
    m.driver.rx_fault();
    assert_eq!(m.driver.status().power_event, PowerEvent::RxLost);
    m.driver.reset_transport();
    assert_eq!(m.driver.status().power_event, PowerEvent::Unknown);
}

#[test]
fn limited_entry_refuses_radio_off_but_can_restore_an_existing_radio_stop() {
    let mut m = Modem::new();
    assert_eq!(
        m.driver.start_session(Request::RadioOff),
        Err(Error::Argument)
    );
    assert!(!m.driver.busy());
    assert_eq!(m.driver.tx_byte(), None);
    m.driver.start_session(Request::RadioOn).unwrap();
    assert_eq!(m.next().as_deref(), Some("AT+CFUN=1"));
    m.reply("OK");
    assert_eq!(m.driver.status().rf, Some(1));
    assert!(!m.driver.busy());
}

#[test]
fn full_entry_still_resynchronizes_before_radio_off() {
    let mut m = Modem::new();
    m.driver.rx_fault();
    m.reply("");
    m.driver.start(Request::RadioOff).unwrap();
    assert_eq!(m.driver.status().stage, Stage::Sync);
    assert_eq!(m.next().as_deref(), Some("AT+CFUN?"));
    m.reply("+CFUN: 1\r\nOK");
    assert_eq!(m.next().as_deref(), Some("AT+CFUN=4"));
    m.reply("OK");
    assert_eq!(m.driver.status().rf, Some(4));
    assert!(!m.driver.busy());
}

#[test]
fn session_entry_rejects_manual_requests_without_queueing_any_bytes() {
    let mut m = Modem::new();
    #[cfg(feature = "bg95-mqtt")]
    m.configure(b"");
    for request in [
        Request::Mode,
        Request::Apn(b"lab.invalid"),
        Request::Connect,
        Request::Publish(b"sample"),
    ] {
        assert_eq!(m.driver.start_session(request), Err(Error::Argument));
        assert!(!m.driver.busy());
        assert_eq!(m.driver.tx_byte(), None);
    }
    m.driver.start_session(Request::At).unwrap();
    assert_eq!(m.driver.start_session(Request::Mode), Err(Error::Busy));
    assert_eq!(m.next().as_deref(), Some("AT"));
    m.reply("OK");
    assert_eq!(m.driver.status().error, None);
}

#[test]
fn manual_apn_keeps_its_exact_length_limit_and_wire_format() {
    let mut m = Modem::new();
    for size in [0, 73] {
        let apn = &[b'a'; 73][..size];
        assert_eq!(m.driver.start(Request::Apn(apn)), Err(Error::Argument));
        assert_eq!(m.driver.tx_byte(), None);
    }
    m.driver.start(Request::Apn(&[b'a'; 72])).unwrap();
    assert_eq!(
        m.next().unwrap(),
        format!(r#"AT+QICSGP=1,1,"{}","","",0"#, "a".repeat(72))
    );
    m.reply("OK");
    assert_eq!(m.driver.status().error, None);
}

#[cfg(feature = "bg95-mqtt")]
#[test]
fn session_connect_cannot_activate_and_diagnostic_qos_zero_still_works() {
    let mut m = Modem::new();
    m.configure(b"");
    m.driver.start_session(Request::ConnectActive).unwrap();
    m.finish();
    assert!(m.driver.status().subscribed);
    assert_eq!(m.count("AT+QIACT"), 0);
    assert_eq!(
        m.driver.start_session(Request::Publish(b"x")),
        Err(Error::Argument)
    );
    assert_eq!(
        m.driver.start(Request::Publish(&[b'x'; 73])),
        Err(Error::Argument)
    );
    assert_eq!(m.driver.tx_byte(), None);
    m.driver.start(Request::Publish(&[b'x'; 72])).unwrap();
    assert_eq!(
        m.next().unwrap(),
        format!(r#"AT+QMTPUBEX=0,0,0,0,"lab/set","{}""#, "x".repeat(72))
    );
    m.reply("OK\r\n+QMTPUB: 0,0,0");
    assert!(!m.driver.busy());
    assert!(m.driver.status().subscribed);
    assert_eq!(m.driver.status().error, None);
}

#[test]
fn pump_nonblocking_serial_bridges_hal_uart_and_reports_line_faults() {
    use std::collections::VecDeque;
    use sunshow_hal::{HalError, NonBlockingSerialHw};

    struct MockUart {
        rx: VecDeque<Result<u8, HalError>>,
        tx: Vec<u8>,
    }
    impl NonBlockingSerialHw for MockUart {
        fn try_read_byte(&mut self) -> Result<Option<u8>, HalError> {
            match self.rx.pop_front() {
                Some(Ok(b)) => Ok(Some(b)),
                Some(Err(e)) => Err(e),
                None => Ok(None),
            }
        }
        fn try_write_byte(&mut self, byte: u8) -> Result<bool, HalError> {
            self.tx.push(byte);
            Ok(true)
        }
        fn is_tx_complete(&self) -> bool {
            true
        }
        fn set_rx_interrupt(&mut self, _enabled: bool) {}
        fn set_tx_empty_interrupt(&mut self, _enabled: bool) {}
    }

    let mut driver = Driver::new();
    let mut uart = MockUart {
        rx: VecDeque::new(),
        tx: Vec::new(),
    };

    driver.start(Request::At).unwrap();
    let (rx_n, tx_n) = driver.pump_nonblocking_serial(&mut uart, 0, 16, 16);
    assert_eq!(rx_n, 0);
    assert_eq!(tx_n, 3);
    assert_eq!(uart.tx, b"AT\r");

    for &b in b"OK\r\n" {
        uart.rx.push_back(Ok(b));
    }
    let (rx_n, tx_n) = driver.pump_nonblocking_serial(&mut uart, 5, 16, 16);
    assert_eq!(rx_n, 4);
    assert_eq!(tx_n, 0);
    assert!(!driver.busy());
    assert_eq!(driver.status().error, None);

    // ハードウェア Overrun エラーが rx_fault() へ伝播すること
    uart.rx.push_back(Err(HalError::Overrun));
    let _ = driver.pump_nonblocking_serial(&mut uart, 10, 16, 16);
    assert_eq!(driver.status().error, Some(Error::Rx));
}
