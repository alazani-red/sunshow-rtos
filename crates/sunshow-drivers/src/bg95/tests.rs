//! 仮想 UART と単調時計だけで AT 要求、応答、割込み通知を再現する。
use super::*;
use std::{format, string::String, vec::Vec};

#[test]
fn discard_overlong_line_once_then_receive_next_message() {
    let mut d = Driver::new();
    for _ in 0..240 {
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

    fn locate(&mut self, priority: Priority) -> u16 {
        self.driver
            .request_fix(
                priority,
                self.now.wrapping_add(10_000),
                self.now.wrapping_add(30_000),
            )
            .unwrap()
    }

    fn configure(&mut self, probe: &[u8]) {
        self.driver
            .configure(b"broker.test", 1883, b"unit", b"lab/set", probe)
            .unwrap();
    }

    fn connect(&mut self) {
        self.configure(b"lab/probe");
        self.driver.start(Request::Connect).unwrap();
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
    }
}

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

#[test]
fn mqtt_survives_gnss_without_a_second_subscription() {
    let mut m = Modem::new();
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

#[test]
fn disconnect_during_fix_reconnects_and_restores_subscription() {
    let mut m = Modem::new();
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

#[test]
fn subscription_needs_matching_final_result_not_ok_or_old_notifications() {
    let mut m = Modem::new();
    m.configure(b"lab/probe");
    m.driver.start(Request::Connect).unwrap();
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

#[test]
fn refused_subscription_never_sets_subscribed() {
    let mut m = Modem::new();
    m.configure(b"lab/probe");
    m.driver.start(Request::Connect).unwrap();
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

#[test]
fn context_loss_during_fix_only_restores_the_managed_context() {
    let mut m = Modem::new();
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

#[test]
fn delayed_registration_after_gnss_does_not_churn_mqtt() {
    let mut m = Modem::new();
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

    #[test]
    fn ufs_reports_capacity_and_forgets_stale_values() {
        let mut m = Modem::new();
        m.driver.start(Request::Ufs).unwrap();
        exchange(&mut m, "AT+QFLDS=\"UFS\"", "+QFLDS: 1000000,1562624\r\nOK");
        assert_eq!(m.driver.status().ufs, Some((1_000_000, 1_562_624)));
        m.driver.start(Request::Ufs).unwrap();
        exchange(&mut m, "AT+QFLDS=\"UFS\"", "OK");
        assert!(m.driver.status().error.is_some());
        assert_eq!(m.driver.status().ufs, None);
    }

    const LIST_FILE: &str = "AT+QFLST=\"UFS:xtra.bin\"";
    const INJECT: &str = "AT+QGPSXTRADATA=\"UFS:xtra.bin\"";
    const UTC: &str = "2026/12/20,08:30:00";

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
