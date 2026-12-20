//! 送信、終端応答、非同期通知を直列化する。受信を止めず時刻で再照会を駆動する。
use super::{Engine, Error, Job, Line, Resume, Stage, reached};
use Stage::*;

const RESUME_MS: u32 = 300_000;
const REGISTER_MS: u32 = 30_000;

impl Engine {
    pub(super) fn begin(&mut self, job: Job) {
        self.job = job;
        self.recovery = false;
        self.s.error = None;
        self.s.failed_at = Idle;
    }

    pub(super) fn finish(&mut self, error: Option<Error>) {
        if self.job == Job::Connect && !self.session {
            self.wanted = false;
        }
        if error.is_some() {
            self.s.failed_at = self.s.stage;
            if self.s.resume == Resume::Pending {
                self.s.resume = Resume::Failed;
            }
            if matches!(self.job, Job::Fix | Job::Restore) && !self.s.restored {
                self.interrupted = true;
                self.s.radio = None;
                self.s.priority = None;
                self.s.running = None;
                if self.job == Job::Fix && !self.cleaning {
                    self.s.fix_error = error;
                }
            }
        }
        self.s.error = if self.job == Job::Fix {
            error.or(self.s.fix_error)
        } else {
            error
        };
        self.deferred = None;
        self.tx.clear();
        self.s.stage = Idle;
        self.job = Job::Single;
    }

    pub(super) fn next(&mut self, stage: Stage) {
        self.issue(stage, 0, &[]);
    }

    pub(super) fn issue(&mut self, mut stage: Stage, mut delay: u32, arg: &[u8]) {
        if self.dirty {
            self.retry = stage;
            stage = Sync;
            delay = 500;
        }
        match stage {
            Probe | Subscribe => self.msg = self.msg.wrapping_add(1).max(1),
            Locate => self.location = None,
            Pdp => self.s.pdp = None,
            PriorityRead | Verify => {
                self.s.priority = None;
                self.s.radio = None;
            }
            Running | Stopped => self.s.running = None,
            Register => self.s.registration = None,
            Attach => self.s.attached = None,
            Begin => self.start_sent = true,
            Connection => self.reported = false,
            _ => {}
        }
        self.s.stage = stage;
        self.reply = false;
        self.accepted = false;
        self.deferred = None;
        self.sent = 0;
        self.due = self.now.wrapping_add(delay);
        self.deadline = self.due.wrapping_add(match stage {
            // NTP と補助データの取得はそれぞれ最大約35秒を見込む。
            XtraDownload => 80_000,
            XtraReboot => 45_000,
            XtraInject => 15_000,
            Activate => 150_000,
            Deactivate | Open => 45_000,
            Close | Login | Subscribe | Publish | Probe => 20_000,
            Begin | Stop => 10_000,
            _ => 5_000,
        });
        if let Err(err) = self.tx.build(stage, self.mode, &self.cfg, self.msg, arg) {
            self.finish(Some(err));
        }
    }

    pub(super) fn poll(&mut self, now: u32) {
        self.now = now;
        if self.s.stage == Idle {
            return;
        }
        if matches!(self.job, Job::Fix | Job::Restore) && !self.s.restored {
            if reached(now, self.restore_deadline) {
                self.dirty = true;
                self.finish(Some(Error::Restore));
                return;
            }
            if !self.cleaning {
                if reached(now, self.fix_deadline) && self.s.fix_error.is_none() {
                    self.s.fix_error = Some(Error::NoFix);
                    self.s.failed_at = self.s.stage;
                }
                // 未送信なら待機を打ち切る。送信途中なら終端まで読み取り、結果を捨てる。
                if self.s.fix_error.is_some() && self.sent == 0 && self.s.stage != Sync {
                    self.cleanup();
                    return;
                }
            }
        } else if self.s.resume == Resume::Pending && reached(now, self.resume_deadline) {
            self.dirty = true;
            self.s.connected = false;
            self.finish(Some(Error::Timeout));
            return;
        }
        if reached(now, self.deadline) {
            self.dirty = true;
            self.fail(Error::Timeout);
        }
    }

    fn cleanup(&mut self) {
        self.cleaning = true;
        // 早く測位できた場合や中止時に、残りの測位時間まで復帰待ちに加えない。
        let budget = self.restore_deadline.wrapping_sub(self.fix_deadline);
        if !reached(self.now, self.fix_deadline) {
            self.restore_deadline = self.now.wrapping_add(budget);
        }
        self.next(if self.start_sent { Stop } else { Stopped });
    }

    fn invalidate(&mut self) {
        self.session = false;
        self.s.connected = false;
        self.s.subscribed = false;
        self.s.last_ack_ms = None;
    }

    pub(super) fn resume(&mut self) {
        self.s.resume = Resume::Pending;
        self.s.connected = false;
        self.resume_deadline = self.now.wrapping_add(RESUME_MS);
        self.reactivated = false;
        self.next(Register);
    }

    fn reconnect(&mut self) {
        self.invalidate();
        if self.recovery {
            self.finish(Some(Error::Offline));
        } else {
            self.recovery = true;
            self.next(Close);
        }
    }

    // UART は全二重。送信中の切断通知や受信欠落で次の AT を連結しない。
    pub(super) fn interrupt(&mut self, err: Error) {
        if self.sent != 0 && (self.sent as usize) < self.tx.get().len() {
            self.deferred = Some(err);
        } else {
            self.fail(err);
        }
    }

    pub(super) fn fail(&mut self, err: Error) {
        let stage = self.s.stage;
        if stage == Sync {
            self.finish(Some(err));
        } else if self.job == Job::Fix && !self.cleaning {
            if self.s.fix_error.is_none() {
                if stage == Locate && err == Error::Cme(516) {
                    self.s.no_fix_count = self.s.no_fix_count.saturating_add(1);
                    self.issue(Locate, 1000, &[]);
                    return;
                }
                self.s.fix_error = Some(err);
                self.s.failed_at = stage;
            }
            self.cleanup();
        } else if stage == Stop {
            // 停止済み、あるいは応答欠落でも、照会して確認できれば復帰を続行する。
            self.next(Stopped);
        } else if stage == Probe && self.wanted {
            self.reconnect();
        } else if stage == Close
            && err == Error::Response
            && self.recovery
            && self.wanted
            && self.job != Job::Disconnect
        {
            // モデムが既にソケットを解放している場合もある。OPEN は一度だけ。
            self.next(Open);
        } else {
            if stage == Close {
                self.invalidate();
            }
            if stage == Subscribe {
                self.s.subscribed = false;
            }
            if stage == Publish {
                self.s.connected = false;
            }
            self.finish(Some(err));
        }
    }

    fn complete(&mut self) {
        if self.s.stage == Sync {
            self.dirty = false;
            self.next(self.retry);
            return;
        }
        if let Job::Xtra(op) = self.job {
            return self.xtra_step(op);
        }
        if self.job == Job::Fix && !self.cleaning && self.s.fix_error.is_some() {
            self.cleanup();
            return;
        }
        match self.s.stage {
            Sim => self.next(Rf),
            Rf => self.next(Register),
            Register => self.next(Attach),
            Attach if self.job == Job::Net => self.next(Signal),
            Attach
                if matches!(self.s.registration, Some(1 | 5)) && self.s.attached == Some(true) =>
            {
                self.next(Pdp)
            }
            Attach
                if matches!(self.job, Job::Fix | Job::Restore)
                    && !reached(
                        self.now,
                        self.resume_deadline.wrapping_sub(RESUME_MS - REGISTER_MS),
                    ) =>
            {
                // WWAN ロード直後は再登録に時間がかかる。登録前に OPEN を発行しない。
                self.issue(Register, 2000, &[]);
            }
            Attach => self.finish(Some(Error::Offline)),
            Numeric => self.next(PriorityRead),
            PriorityRead if self.job == Job::Mode => self.finish(None),
            PriorityRead if self.s.priority == Some(self.mode as u8) => self.next(Begin),
            PriorityRead => self.next(Select),
            Select => self.issue(Begin, 500, &[]),
            Begin => {
                self.fix_started = self.now;
                self.issue(Locate, 1000, &[]);
            }
            Locate => {
                self.s.fix = self.location.take();
                self.s.ttff_ms = Some(self.now.wrapping_sub(self.fix_started));
                self.cleanup();
            }
            Running if self.job == Job::Mode => self.next(PriorityRead),
            Running if self.s.running == Some(true) => self.next(Stop),
            Stop => self.next(Stopped),
            Stopped if self.s.running != Some(false) => self.finish(Some(Error::Restore)),
            Running | Stopped => self.next(Restore),
            Restore => self.issue(Verify, 500, &[]),
            Verify if (self.s.priority, self.s.radio) == (Some(1), Some(3)) => {
                self.s.restored = true;
                self.s.paused = false;
                self.interrupted = false;
                if self.wanted && (self.s.resume == Resume::Pending || self.job == Job::Restore) {
                    self.resume();
                } else {
                    self.finish(None);
                }
            }
            Verify => self.issue(Verify, 500, &[]),
            Deactivate => {
                self.deactivated = false;
                self.next(Activate);
            }
            Activate => {
                self.reactivated = true;
                self.next(Pdp);
            }
            Pdp => {
                if self.s.pdp.is_none() {
                    self.s.pdp = Some(false);
                }
                if self.job == Job::Single {
                    self.finish(None);
                } else if self.s.pdp != Some(true) || self.deactivated {
                    self.invalidate();
                    if self.reactivated {
                        self.finish(Some(Error::Offline));
                    } else if self.deactivated {
                        self.next(Deactivate);
                    } else {
                        self.next(Activate);
                    }
                } else if self.job == Job::Connect {
                    self.next(Open);
                } else {
                    self.next(Connection);
                }
            }
            Connection if !self.session || !self.reported => self.reconnect(),
            Connection if self.cfg.probe.get().is_empty() => {
                self.s.resume = Resume::Unverified;
                self.finish(Some(Error::Unverified));
            }
            Connection => self.next(Probe),
            Probe => {
                self.s.connected = true;
                self.s.last_ack_ms = Some(self.now);
                if self.s.subscribed {
                    self.s.resume = Resume::Reused;
                    self.finish(None);
                } else {
                    self.next(Subscribe);
                }
            }
            Close => {
                self.invalidate();
                if self.job == Job::Disconnect {
                    self.finish(None);
                } else {
                    self.next(Open);
                }
            }
            Open => self.next(Login),
            Login => {
                self.session = true;
                self.s.connected = true;
                self.s.generation = self.s.generation.wrapping_add(1);
                self.s.subscribed = false;
                self.next(Subscribe);
            }
            Subscribe => {
                self.s.subscribed = true;
                self.s.connected = true;
                self.s.last_ack_ms = Some(self.now);
                if matches!(self.s.resume, Resume::Unverified | Resume::Failed)
                    || (self.s.resume == Resume::Pending
                        && !self.recovery
                        && self.job != Job::Connect)
                {
                    self.s.resume = Resume::Reused;
                } else if self.s.resume == Resume::Pending {
                    self.s.resume = Resume::Reconnected;
                }
                self.finish(None);
            }
            _ => self.finish(None),
        }
    }

    pub(super) fn receive(&mut self, line: Line<'_>) {
        let stage = self.s.stage;
        match line {
            // CFUN による再起動では RDY に続く APP RDY まで新規要求を受けない。
            Line::Ready if stage == XtraReboot && self.accepted => return,
            Line::Ready | Line::AppReady => {
                self.invalidate();
                self.s.ufs = None;
                self.s.xtra = super::Xtra::new();
                self.s.sim = None;
                self.s.rf = None;
                self.s.csq = None;
                self.s.attached = None;
                self.s.registration = None;
                self.s.registration_urc = None;
                self.s.pdp = None;
                self.s.fix = None;
                self.s.ttff_ms = None;
                self.s.fix_error = Some(Error::Reset);
                self.s.paused = false;
                self.unread = false;
                self.deactivated = false;
                self.s.running = None;
                self.s.priority = None;
                self.s.radio = None;
                self.s.restored = false;
                self.dirty = true;
                if stage == XtraReboot && self.accepted {
                    self.s.error = None;
                    self.s.fix_error = None;
                    self.finish(None);
                } else if stage != Idle {
                    self.finish(Some(Error::Reset));
                } else {
                    self.s.error = Some(Error::Reset);
                    self.s.failed_at = Idle;
                }
                return;
            }
            Line::RegistrationUrc(reg) => {
                self.s.registration_urc = Some(reg);
                return;
            }
            Line::Message(topic, payload) => {
                self.s.messages = self.s.messages.saturating_add(1);
                if topic.len() > 64 || payload.len() > 96 {
                    self.s.dropped = self.s.dropped.saturating_add(1);
                } else {
                    if self.unread {
                        self.s.dropped = self.s.dropped.saturating_add(1);
                    }
                    self.unread =
                        self.topic.set(topic).is_ok() && self.payload.set(payload).is_ok();
                }
                return;
            }
            Line::Lost(0, _) | Line::PdpLost(1) | Line::Disconnected(0, _) => {
                self.invalidate();
                if let Line::Lost(_, why) = line {
                    self.s.lost = Some(why);
                }
                if let Line::PdpLost(_) = line {
                    self.s.pdp = Some(false);
                    self.deactivated = true;
                }
                if matches!(stage, Probe | Publish | Login | Open | Subscribe) {
                    self.interrupt(Error::Offline);
                }
                return;
            }
            _ => {}
        }
        // 未送信のコマンドには遅れて届いた OK や前世代の通知を割り当てない。
        if stage == Idle || self.sent as usize != self.tx.get().len() {
            return;
        }
        match (stage, line) {
            (_, Line::Error) => return self.fail(Error::Response),
            (_, Line::Cme(n)) => return self.fail(Error::Cme(n)),
            (_, Line::Malformed) => return self.fail(Error::Malformed),
            (_, Line::Ok) => {
                self.accepted = true;
                match stage {
                    Close | Open | Login | Subscribe | Probe | Publish | XtraDownload
                    | XtraReboot => return,
                    Sync | Sim | Rf | Register | Attach | Signal | PriorityRead | Verify
                    | Locate | Running | Stopped | XtraRead | XtraTime | XtraInfo | XtraVerify
                    | XtraData | XtraCached | XtraAutoRead | Ufs
                        if !self.reply =>
                    {
                        return self.fail(Error::Malformed);
                    }
                    _ => return self.complete(),
                }
            }
            (XtraRead, Line::Xtra(enabled)) => self.s.xtra.enabled = Some(enabled),
            (XtraAutoRead, Line::XtraAuto(auto)) => self.s.xtra.auto = Some(auto),
            (XtraTime, Line::XtraTime(set)) => self.s.xtra.time = Some(set),
            (XtraInfo | XtraVerify, Line::XtraInfo(n)) => self.s.xtra.remaining = Some(n),
            (XtraData | XtraCached, Line::XtraData(n)) => self.s.xtra.duration = Some(n),
            (Ufs, Line::Ufs(free, total)) => self.s.ufs = Some((free, total)),
            (XtraFile, Line::UfsFile(n)) => self.s.xtra.file_bytes = Some(n),
            (Sync | Rf, Line::Rf(n)) => self.s.rf = Some(n),
            (Sim, Line::Sim(v)) => self.s.sim = Some(v),
            (Register, Line::Registration(n)) => self.s.registration = Some(n),
            (Attach, Line::Attached(v)) => self.s.attached = Some(v),
            (Signal, Line::Csq(n)) => self.s.csq = Some(n),
            (Pdp, Line::Pdp(1, active)) => self.s.pdp = Some(active),
            (PriorityRead | Verify, Line::Priority(p, r)) => {
                self.s.priority = Some(p);
                self.s.radio = Some(r);
            }
            (Running | Stopped, Line::Gnss(v)) => self.s.running = Some(v),
            (Locate, Line::Location(fix)) => self.location = Some(fix),
            (Connection, Line::Connection(0, state)) => self.reported = state == 3,
            _ if !self.accepted => return,
            (XtraDownload, Line::XtraDownload(ok)) => {
                self.s.xtra.downloaded = Some(ok);
                if ok {
                    self.complete();
                } else {
                    self.fail(Error::Download);
                }
                return;
            }
            (Close, Line::Closed(0, result)) => return self.mqtt(i16::from(result)),
            (Open, Line::Open(0, result)) => return self.mqtt(result),
            (Login, Line::Connect(0, rc, code)) => return self.mqtt(i16::from(rc.max(code))),
            (Subscribe, Line::Sub(0, id, rc, qos)) if id == self.msg && rc != 1 => {
                return self.mqtt(i16::from(if rc == 0 { qos } else { rc }));
            }
            (Probe, Line::Pub(0, id, rc)) if id == self.msg && rc != 1 => {
                return self.mqtt(i16::from(rc));
            }
            (Publish, Line::Pub(0, 0, rc)) if rc != 1 => return self.mqtt(i16::from(rc)),
            _ => return,
        }
        self.reply = true;
    }

    fn mqtt(&mut self, rc: i16) {
        if rc == 0 {
            self.complete();
        } else {
            self.fail(Error::Mqtt(rc));
        }
    }
}
