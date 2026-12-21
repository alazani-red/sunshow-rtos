//! Optional operations on client 0. Management of the additional subscription,
//! diagnostic permissions and command policy belongs to the application.
use super::{Driver, Engine, Error, Job, Line, Stage, valid};

fn is_at(data: &[u8]) -> bool {
    matches!(data, [b'A' | b'a', b'T' | b't', ..])
}

impl Driver {
    fn extra(&mut self, topic: &[u8]) -> Result<&mut Engine, Error> {
        let e = &mut self.engine;
        e.require_idle()?;
        if !e.session || !e.s.connected || !e.s.subscribed {
            return Err(Error::Offline);
        }
        if topic.len() > 64 || !valid(topic) || super::wildcard(topic) || topic == e.cfg.topic.get()
        {
            return Err(Error::Argument);
        }
        Ok(e)
    }

    /// Add one literal QoS 0 filter without changing the main subscription.
    pub fn subscribe_extra(&mut self, topic: &[u8]) -> Result<(), Error> {
        self.extra(topic)?.change_subscription(topic, true)
    }

    /// Remove one additional filter. The configured main filter is protected.
    pub fn unsubscribe_extra(&mut self, topic: &[u8]) -> Result<(), Error> {
        self.extra(topic)?.change_subscription(topic, false)
    }

    /// Publish QoS 0, retain off. Topic and payload together may occupy 229 B.
    pub fn publish_extra(&mut self, topic: &[u8], payload: &[u8]) -> Result<(), Error> {
        let e = self.extra(topic)?;
        if payload.len() > 229 - topic.len() || !valid(payload) {
            return Err(Error::Argument);
        }
        e.tx.publish(0, topic, payload)?;
        e.start_extra(Stage::PublishExtra);
        Ok(())
    }

    /// Issue a single application-approved AT command, without CR/LF. The
    /// application must exclude prompt, binary and transport mode operations.
    pub fn diagnostic_at(&mut self, at: &[u8]) -> Result<(), Error> {
        let e = &mut self.engine;
        e.require_idle()?;
        if !is_at(at) || at.len() >= 255 || !at.iter().all(|c| matches!(c, 32..=126)) {
            return Err(Error::Argument);
        }
        e.tx.set(at)?;
        e.tx.add(b"\r")?;
        e.start_extra(Stage::Diagnostic);
        Ok(())
    }

    /// First 196 sanitized bytes, including the final OK/ERROR/CME line if it
    /// fits. Read immediately after completion, before starting another request.
    pub fn diagnostic_response(&self) -> &[u8] {
        if self.busy() {
            return &[];
        }
        self.engine.tx.response(self.engine.response_len)
    }

    /// Send the last diagnostic result directly, without a second buffer. Topic length ≤ 33 B.
    pub fn publish_diagnostic_response(&mut self, topic: &[u8]) -> Result<(), Error> {
        let e = self.extra(topic)?;
        e.tx.publish_response(topic, e.response_len)?;
        e.start_extra(Stage::PublishExtra);
        Ok(())
    }
}

impl Engine {
    fn require_idle(&self) -> Result<(), Error> {
        if self.s.stage != Stage::Idle {
            return Err(Error::Busy);
        }
        if self.interrupted {
            return Err(Error::Restore);
        }
        if self.dirty {
            return Err(Error::Unverified);
        }
        Ok(())
    }

    fn start_extra(&mut self, stage: Stage) {
        self.begin(Job::Single);
        self.arm(stage, 0);
    }

    fn change_subscription(&mut self, topic: &[u8], subscribe: bool) -> Result<(), Error> {
        self.msg = self.msg.wrapping_add(1).max(1);
        self.tx.set(if subscribe {
            b"AT+QMTSUB=0,"
        } else {
            b"AT+QMTUNS=0,"
        })?;
        self.tx.decimal(self.msg)?;
        self.tx.add(b",\"")?;
        self.tx.add(topic)?;
        self.tx.add(if subscribe { b"\",0\r" } else { b"\"\r" })?;
        self.start_extra(if subscribe {
            Stage::SubscribeExtra
        } else {
            Stage::UnsubscribeExtra
        });
        Ok(())
    }

    // Keep notifications on the normal receive path even when they interrupt
    // a query. Only capture named responses matching the command we sent.
    pub(super) fn diagnostic_line<'a>(&mut self, raw: &[u8], line: Line<'a>) -> Line<'a> {
        if self.s.stage != Stage::Diagnostic || self.sent as usize != self.tx.get().len() {
            return line;
        }
        let raw = raw.trim_ascii();
        let result = match line {
            Line::Ok | Line::Error | Line::Cme(_) => line,
            Line::Ready
            | Line::AppReady
            | Line::PoweredDown
            | Line::RegistrationUrc(_)
            | Line::Message(..)
            | Line::Lost(..)
            | Line::PdpLost(_)
            | Line::Disconnected(..)
            | Line::Sub(..)
            | Line::Unsub(..)
            | Line::Pub(..)
            | Line::Closed(..)
            | Line::Open(..)
            | Line::Connect(..) => return line,
            _ if raw.starts_with(b"+CME ERROR:") => Line::Error,
            _ if raw.starts_with(b"+") => {
                let Some(end) = raw.iter().position(|&c| c == b':') else {
                    return line;
                };
                let query = &self.tx.get()[2..];
                if !matches!(query.get(end), Some(b'?' | b'=' | b'\r'))
                    || !query[..end].eq_ignore_ascii_case(&raw[..end])
                {
                    return line;
                }
                Line::Other
            }
            _ if raw.is_empty()
                || is_at(raw)
                || matches!(raw, b"RING" | b"NO CARRIER" | b"SMS DONE" | b"PB DONE") =>
            {
                return line;
            }
            _ => Line::Other,
        };
        self.tx.append_response(&mut self.response_len, raw);
        result
    }
}
