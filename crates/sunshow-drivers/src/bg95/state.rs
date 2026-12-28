//! 送信、終端応答、非同期通知を直列化する。受信を止めず時刻で再照会を駆動する。
use super::{Engine, Error, Job, Line, PowerEvent, Resume, Stage, reached};
use Stage::*;

#[cfg(feature = "bg95-mqtt")]
const RESUME_MS: u32 = 300_000;
#[cfg(all(feature = "bg95-mqtt-check", feature = "bg95-gnss"))]
const REGISTER_MS: u32 = 30_000;

// 各段階の期限は秒単位。AVR では 32 bit の定数を分岐ごとに展開しない。
#[cfg_attr(target_arch = "avr", inline(never))]
fn timeout_secs(stage: Stage) -> u8 {
    match stage {
        // NTP と補助データの取得はそれぞれ最大約35秒を見込む。
        #[cfg(feature = "bg95-xtra")]
        XtraDownload => 80,
        #[cfg(any(feature = "bg95-xtra", feature = "bg95-xtra-init"))]
        XtraReboot => 45,
        #[cfg(all(feature = "bg95-ufs", feature = "bg95-xtra"))]
        XtraInject => 15,
        Shutdown => 65,
        #[cfg(feature = "bg95-dns")]
        Dns => 65,
        #[cfg(feature = "bg95-operator")]
        OperatorRead | OperatorSelect | OperatorFormat => 180,
        Activate => 150,
        Deactivate | Open => 45,
        Close | Login | Subscribe | Publish | Probe | RadioOff | RadioOn => 20,
        #[cfg(feature = "bg95-mqtt-extra")]
        SubscribeExtra | UnsubscribeExtra | PublishExtra => 20,
        Begin | Stop => 10,
        #[cfg(feature = "bg95-ping")]
        Ping => 10,
        _ => 5,
    }
}

impl Engine {
    #[cfg(feature = "bg95-mqtt-extra")]
    fn extra_stage(&self) -> bool {
        #[cfg(all(feature = "bg95-remote", any(feature = "bg95-ping", feature = "bg95-dns")))]
        if self.job == Job::DiagnosticProbe {
            return true;
        }
        matches!(self.s.stage, SubscribeExtra | UnsubscribeExtra | PublishExtra)
            || (cfg!(feature = "bg95-remote") && self.s.stage == Diagnostic)
    }

    #[cfg(any(
        feature = "bg95-identity",
        feature = "bg95-temperature",
        feature = "bg95-apn-auth",
        feature = "bg95-operator",
        feature = "bg95-mqtt-extra"
    ))]
    #[cfg_attr(target_arch = "avr", inline(never))]
    pub(super) fn require_idle(&self) -> Result<(), Error> {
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

    pub(super) fn begin(&mut self, job: Job) {
        #[cfg(any(
            feature = "bg95-identity",
            feature = "bg95-temperature",
            feature = "bg95-operator"
        ))]
        self.clear_info();
        #[cfg(feature = "bg95-remote")]
        {
            self.response_len = 0;
        }
        self.job = job;
        #[cfg(feature = "bg95-mqtt-check")]
        {
            self.recovery = false;
        }
        self.s.error = None;
        self.s.power_event = PowerEvent::Unknown;
        self.s.failed_at = Idle;
    }

    #[cfg(feature = "bg95-mqtt")]
    fn connecting(&self) -> bool {
        #[cfg(feature = "bg95-pdp-query")]
        if matches!(self.job, Job::Connect | Job::ConnectChecked) {
            return true;
        }
        self.job == Job::ConnectActive
    }

    pub(super) fn finish(&mut self, error: Option<Error>) {
        #[cfg(feature = "bg95-mqtt")]
        if self.connecting() && !self.session {
            self.wanted = false;
        }
        if error.is_some() {
            self.s.failed_at = self.s.stage;
            if self.s.resume == Resume::Pending {
                self.s.resume = Resume::Failed;
            }
            if self.restoring_wwan() {
                self.interrupted = true;
                self.s.radio = None;
                self.s.priority = None;
                self.s.running = None;
                if matches!(self.job, Job::Fix) && !self.cleaning {
                    self.s.fix_error = error;
                }
            }
        }
        self.s.error = if matches!(self.job, Job::Fix) {
            error.or(self.s.fix_error)
        } else {
            error
        };
        self.deferred = None;
        #[cfg(any(feature = "bg95-apn-auth", feature = "bg95-mqtt-auth"))]
        if matches!(self.s.stage, Apn | Login) {
            self.tx.wipe();
        }
        self.tx.clear();
        self.s.stage = Idle;
        self.job = Job::Single;
    }

    pub(super) fn next(&mut self, stage: Stage) {
        self.issue(stage, 0, &[]);
    }

    // 再同期中は固定の照会を使う。送信バッファは引数を含む次の要求を保持する。
    pub(super) fn command(&self) -> &[u8] {
        if self.s.stage == Sync {
            b"AT+CFUN?\r"
        } else {
            self.tx.get()
        }
    }

    #[cfg(feature = "bg95-mqtt")]
    pub(super) fn publish_qos1(&mut self, topic: &[u8], payload: &[u8]) -> Result<(), Error> {
        // 192 B の AT バッファには、5 桁の ID を含めて最大 30 B の固定部が必要。
        if topic.len() > 64
            || payload.len() > 162 - topic.len()
            || !super::valid(topic)
            || super::wildcard(topic)
            || !super::valid(payload)
        {
            return Err(Error::Argument);
        }
        if self.dirty {
            return Err(Error::Unverified);
        }
        if !self.session || !(self.s.connected || self.s.resume == Resume::Unverified) {
            return Err(Error::Offline);
        }
        self.msg = self.msg.wrapping_add(1).max(1);
        if let Err(err) = self.tx.publish(self.msg, topic, payload) {
            self.tx.clear();
            return Err(err);
        }
        self.begin(Job::PublishQos1);
        self.arm(Publish, 0);
        Ok(())
    }

    pub(super) fn issue(&mut self, stage: Stage, delay: u32, arg: &[u8]) {
        if matches!(stage, Probe | Subscribe) {
            self.msg = self.msg.wrapping_add(1).max(1);
        }
        if let Err(err) = self
            .tx
            .build(stage, self.mode, &self.cfg, self.msg, self.setup_step, arg)
        {
            self.s.stage = stage;
            self.finish(Some(err));
            return;
        }
        self.arm_or_sync(stage, delay);
    }

    pub(super) fn arm_or_sync(&mut self, stage: Stage, delay: u32) {
        if self.dirty {
            self.retry = stage;
            self.arm(Sync, 500);
        } else {
            self.arm(stage, delay);
        }
    }

    // 各種の単発要求に同じ期限設定処理を展開しない。
    #[cfg_attr(target_arch = "avr", inline(never))]
    pub(super) fn arm(&mut self, stage: Stage, delay: u32) {
        #[cfg(feature = "bg95-mqtt")]
        if matches!(
            stage,
            Open | Close | Deactivate | RadioOff | RadioOn | Shutdown
        ) {
            self.peer_closed = false;
        }
        match stage {
            #[cfg(feature = "bg95-dns")]
            Dns => self.dns_left = 0,
            Deactivate | RadioOff | RadioOn | Shutdown
                if matches!(self.job, Job::Single | Job::SessionPdp) =>
            {
                self.invalidate();
                self.wanted = false;
                self.s.resume = Resume::None;
                self.unread = false;
                #[cfg(feature = "bg95-pdp-query")]
                {
                    self.s.pdp = None;
                }
                if stage != Deactivate {
                    self.s.rf = None;
                    self.s.registration = None;
                    self.s.registration_urc = None;
                    self.s.attached = None;
                    self.s.csq = None;
                }
            }
            #[cfg(feature = "bg95-gnss")]
            Locate => self.location = None,
            #[cfg(feature = "bg95-pdp-query")]
            Pdp | Activate => self.s.pdp = None,
            #[cfg(feature = "bg95-gnss")]
            PriorityRead | Verify => {
                self.s.priority = None;
                self.s.radio = None;
            }
            #[cfg(feature = "bg95-gnss")]
            Running | Stopped => self.s.running = None,
            Register => self.s.registration = None,
            Attach => self.s.attached = None,
            #[cfg(feature = "bg95-gnss")]
            Begin => self.start_sent = true,
            #[cfg(feature = "bg95-mqtt-check")]
            Connection => self.reported = false,
            _ => {}
        }
        self.s.stage = stage;
        self.reply = false;
        self.accepted = false;
        self.deferred = None;
        self.sent = 0;
        self.due = self.now.wrapping_add(delay);
        self.deadline = self
            .due
            .wrapping_add(u32::from(timeout_secs(stage)) * 1_000);
    }

    pub(super) fn poll(&mut self, now: u32) {
        self.now = now;
        if self.s.stage == Idle {
            return;
        }
        if self.restoring_wwan() {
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
        } else if cfg!(feature = "bg95-mqtt")
            && self.s.resume == Resume::Pending
            && reached(now, self.resume_deadline)
        {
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

    fn restoring_wwan(&self) -> bool {
        match self.job {
            #[cfg(feature = "bg95-gnss")]
            Job::Fix | Job::Restore => !self.s.restored,
            _ => false,
        }
    }

    #[cfg(feature = "bg95-gnss")]
    fn auto_resume(&self) -> bool {
        #[cfg(feature = "bg95-mqtt-check")]
        {
            self.mqtt_auto_resume
        }
        #[cfg(not(feature = "bg95-mqtt-check"))]
        {
            false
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

    #[cfg_attr(target_arch = "avr", inline(never))]
    fn invalidate(&mut self) {
        #[cfg(feature = "bg95-remote")]
        {
            self.response_len = 0;
        }
        self.session = false;
        self.s.connected = false;
        self.s.subscribed = false;
        self.s.last_ack_ms = None;
    }

    #[cfg(feature = "bg95-mqtt")]
    pub(super) fn resume(&mut self) {
        self.s.resume = Resume::Pending;
        self.s.connected = false;
        self.resume_deadline = self.now.wrapping_add(RESUME_MS);
        #[cfg(feature = "bg95-pdp-query")]
        {
            self.reactivated = false;
        }
        self.next(Register);
    }

    #[cfg(feature = "bg95-mqtt-check")]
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
        if self.deferred == Some(Error::Cancelled) {
            return;
        }
        if self.sent != 0 && (self.sent as usize) < self.command().len() {
            self.deferred = Some(err);
        } else {
            self.fail(err);
        }
    }

    pub(super) fn fail(&mut self, err: Error) {
        let stage = self.s.stage;
        // 非同期結果に要求番号がない。AT の再同期だけでは旧結果を区別できない。
        let err = self.deferred.unwrap_or(err);
        #[cfg(feature = "bg95-operator")]
        if matches!(stage, OperatorRead | OperatorSelect | OperatorFormat)
            && !self.accepted
            && err == Error::Malformed
        {
            self.dirty = true;
        }
        // 情報照会の値だけが壊れていても終端 OK を確認できれば再同期は不要。
        #[cfg(any(feature = "bg95-identity", feature = "bg95-temperature"))]
        if matches!(stage, Identity | Temperature) && !self.accepted && err == Error::Malformed {
            self.dirty = true;
        }
        #[cfg(feature = "bg95-mqtt-extra")]
        if (self.extra_stage()
            || (cfg!(feature = "bg95-remote")
                && matches!(stage, Identity | Temperature)
                && !self.accepted))
            && matches!(err, Error::Malformed | Error::Timeout | Error::Rx)
        {
            // 終端未確認のため、再接続前に再同期する。
            self.dirty = true;
            self.invalidate();
        }
        #[cfg(any(feature = "bg95-ping", feature = "bg95-dns"))]
        let uncertain = matches!(
            err,
            Error::Timeout | Error::Rx | Error::Malformed | Error::Cancelled
        );
        #[cfg(all(feature = "bg95-remote", any(feature = "bg95-ping", feature = "bg95-dns")))]
        let uncertain = uncertain || (err == Error::Offline && self.job == Job::DiagnosticProbe);
        #[cfg(feature = "bg95-ping")]
        if stage == Ping && uncertain {
            self.dirty = true;
            self.ping_unknown = true;
        }
        #[cfg(feature = "bg95-dns")]
        if stage == Dns && uncertain {
            self.dirty = true;
            self.dns_unknown = true;
        }
        if stage == Deactivate && self.job == Job::SessionPdp
            && matches!(err, Error::Response | Error::Cme(_))
        {
            // 既に解放済みでもエラーになる。終端を確認した場合だけ次の試行を許す。
            self.finish(None);
            return;
        }
        if err == Error::Malformed
            && !self.accepted
            && matches!(
                stage,
                Register | Attach | Pdp | Activate | Deactivate | MqttSetup | Connection
                    | Probe | Close | Open | Login | Subscribe | Publish
            )
        {
            self.dirty = true;
        }
        if err == Error::Cancelled {
            self.invalidate();
            self.wanted = false;
            self.s.resume = Resume::None;
            self.unread = false;
            self.finish(Some(err));
        } else if stage == Sync {
            self.finish(Some(err));
        } else if cfg!(feature = "bg95-gnss") && matches!(self.job, Job::Fix) && !self.cleaning {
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
        } else if cfg!(feature = "bg95-gnss") && stage == Stop {
            // 停止済み、あるいは応答欠落でも、照会して確認できれば復帰を続行する。
            self.next(Stopped);
        } else {
            #[cfg(feature = "bg95-mqtt-check")]
            if stage == Probe && self.wanted && !self.deactivated {
                return self.reconnect();
            } else if stage == Close && err == Error::Response && self.recovery && self.wanted {
                // 明示的な Disconnect では recovery をセットしない。
                return self.next(Open);
            }
            if stage == Close {
                self.invalidate();
            }
            if stage == Subscribe {
                self.s.subscribed = false;
            }
            if matches!(self.job, Job::PublishQos1) {
                self.invalidate();
            } else if stage == Publish {
                self.s.connected = false;
            }
            self.finish(Some(err));
        }
    }

    fn clear_probes(&mut self) {
        #[cfg(feature = "bg95-ping")]
        {
            self.ping_unknown = false;
        }
        #[cfg(feature = "bg95-dns")]
        {
            self.dns_unknown = false;
        }
    }

    fn complete(&mut self) {
        if self.s.stage == Sync {
            self.dirty = false;
            self.arm(self.retry, 0);
            return;
        }
        #[cfg(feature = "bg95-xtra-init")]
        if let Job::XtraInit {
            verify,
            enabled,
            auto,
        } = self.job
        {
            // 両方を照会できてから書き込む。再起動後は読み戻しのみ。
            return match self.s.stage {
                XtraRead => self.next(XtraAutoRead),
                XtraAutoRead if enabled && auto => self.finish(None),
                XtraAutoRead if verify => self.finish(Some(Error::Unverified)),
                XtraAutoRead if !enabled => self.next(XtraOn),
                XtraAutoRead | XtraOn if !auto => self.next(XtraAutoOn),
                XtraOn | XtraAutoOn => self.next(XtraReboot),
                _ => self.finish(Some(Error::Malformed)),
            };
        }
        #[cfg(feature = "bg95-xtra")]
        if let Job::Xtra(op) = self.job {
            return self.xtra_step(op);
        }
        if cfg!(feature = "bg95-gnss")
            && matches!(self.job, Job::Fix)
            && !self.cleaning
            && self.s.fix_error.is_some()
        {
            self.cleanup();
            return;
        }
        match self.s.stage {
            #[cfg(feature = "bg95-mqtt")]
            MqttSetup if self.setup_step % 2 == 1 && !self.reply => {
                self.finish(Some(Error::Unverified));
            }
            #[cfg(feature = "bg95-mqtt")]
            MqttSetup if self.setup_step + 1 < super::command::SETUP_STEPS => {
                self.setup_step += 1;
                self.next(MqttSetup);
            }
            Sim => self.next(Rf),
            Rf => self.next(Register),
            Register => self.next(Attach),
            Attach if matches!(self.job, Job::Net) => self.next(Signal),
            #[cfg(feature = "bg95-mqtt")]
            Attach
                if matches!(self.s.registration, Some(1 | 5)) && self.s.attached == Some(true) =>
            {
                #[cfg(feature = "bg95-pdp-query")]
                if self.job != Job::ConnectActive {
                    return self.next(Pdp);
                }
                self.next(Open)
            }
            #[cfg(all(feature = "bg95-mqtt-check", feature = "bg95-gnss"))]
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
            #[cfg(feature = "bg95-gnss")]
            Numeric => self.next(PriorityRead),
            #[cfg(feature = "bg95-gnss")]
            PriorityRead if matches!(self.job, Job::Mode) => self.finish(None),
            #[cfg(feature = "bg95-gnss")]
            PriorityRead if self.s.priority == Some(self.mode as u8) => {
                // 網優先のまま WWAN がロード済みなら通信休止がない。
                if !self.auto_resume()
                    && self.mode == super::Priority::Wwan
                    && self.s.radio == Some(3)
                    && self.s.connected
                {
                    self.s.resume = Resume::None;
                }
                self.next(Begin);
            }
            #[cfg(feature = "bg95-gnss")]
            PriorityRead => self.next(Select),
            #[cfg(feature = "bg95-gnss")]
            Select => self.issue(Begin, 500, &[]),
            #[cfg(feature = "bg95-gnss")]
            Begin => {
                self.fix_started = self.now;
                self.issue(Locate, 1000, &[]);
            }
            #[cfg(feature = "bg95-gnss")]
            Locate => {
                self.s.fix = self.location.take();
                self.s.ttff_ms = Some(self.now.wrapping_sub(self.fix_started));
                self.cleanup();
            }
            #[cfg(feature = "bg95-gnss")]
            Running if matches!(self.job, Job::Mode) => self.next(PriorityRead),
            #[cfg(feature = "bg95-gnss")]
            Running if self.s.running == Some(true) => self.next(Stop),
            #[cfg(feature = "bg95-gnss")]
            Stop => self.next(Stopped),
            #[cfg(feature = "bg95-gnss")]
            Stopped if self.s.running != Some(false) => self.finish(Some(Error::Restore)),
            #[cfg(feature = "bg95-gnss")]
            Running | Stopped => self.next(Restore),
            #[cfg(feature = "bg95-gnss")]
            Restore => self.issue(Verify, 500, &[]),
            #[cfg(feature = "bg95-gnss")]
            Verify if (self.s.priority, self.s.radio) == (Some(1), Some(3)) => {
                self.s.restored = true;
                self.s.paused = false;
                self.interrupted = false;
                if self.wanted
                    && (self.s.resume == Resume::Pending || matches!(self.job, Job::Restore))
                {
                    #[cfg(feature = "bg95-mqtt-check")]
                    if self.auto_resume() {
                        return self.resume();
                    }
                    // 網優先に戻るだけで MQTT には触れない。上位層が必要な場合に検証する。
                    self.s.connected = false;
                    self.s.last_ack_ms = None;
                    self.s.resume = if self.session {
                        Resume::Unverified
                    } else {
                        Resume::Failed
                    };
                }
                self.finish(None);
            }
            #[cfg(feature = "bg95-gnss")]
            Verify => self.issue(Verify, 500, &[]),
            RadioOff | RadioOn | Deactivate => {
                #[cfg(feature = "bg95-pdp-query")]
                {
                    self.deactivated = false;
                    if self.s.stage != RadioOn {
                        self.s.pdp = Some(false);
                    }
                }
                if self.s.stage != RadioOn {
                    self.clear_probes();
                }
                if self.s.stage != Deactivate {
                    self.s.rf = Some(if self.s.stage == RadioOn { 1 } else { 4 });
                }
                #[cfg(feature = "bg95-pdp-query")]
                if !matches!(self.job, Job::Single | Job::SessionPdp) {
                    return self.next(Activate);
                }
                self.finish(None);
            }
            #[cfg(feature = "bg95-pdp-query")]
            Activate => {
                self.deactivated = false;
                if self.job == Job::SessionPdp {
                    self.finish(None);
                } else {
                    self.reactivated = true;
                    self.next(Pdp);
                }
            }
            #[cfg(feature = "bg95-pdp-query")]
            Pdp => {
                if self.s.pdp.is_none() {
                    self.s.pdp = Some(false);
                }
                if !cfg!(feature = "bg95-mqtt") || matches!(self.job, Job::Single) {
                    self.finish(None);
                } else if self.s.pdp != Some(true) || self.deactivated {
                    self.invalidate();
                    #[cfg(feature = "bg95-mqtt")]
                    if self.job == Job::ConnectChecked {
                        return self.finish(Some(Error::Offline));
                    }
                    if self.reactivated {
                        self.finish(Some(Error::Offline));
                    } else if self.deactivated {
                        self.next(Deactivate);
                    } else {
                        self.next(Activate);
                    }
                } else {
                    #[cfg(feature = "bg95-mqtt-check")]
                    if !self.connecting() {
                        return self.next(Connection);
                    }
                    self.next(Open);
                }
            }
            #[cfg(feature = "bg95-mqtt-check")]
            Connection if !self.session || !self.reported => self.reconnect(),
            #[cfg(feature = "bg95-mqtt-check")]
            Connection if self.cfg.probe.get().is_empty() => {
                self.s.resume = Resume::Unverified;
                self.finish(Some(Error::Unverified));
            }
            #[cfg(feature = "bg95-mqtt-check")]
            Connection => self.next(Probe),
            #[cfg(feature = "bg95-mqtt")]
            Publish if matches!(self.job, Job::PublishQos1) => {
                self.s.last_ack_ms = Some(self.now);
                self.s.connected = true;
                if self.s.resume == Resume::Unverified {
                    self.s.resume = Resume::Reused;
                }
                self.finish(None);
            }
            #[cfg(feature = "bg95-mqtt-check")]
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
            #[cfg(feature = "bg95-mqtt")]
            Close => {
                self.invalidate();
                if matches!(self.job, Job::Disconnect) {
                    self.finish(None);
                } else {
                    self.next(Open);
                }
            }
            #[cfg(feature = "bg95-mqtt")]
            Open => self.next(Login),
            #[cfg(feature = "bg95-mqtt")]
            Login => {
                #[cfg(feature = "bg95-mqtt-auth")]
                self.tx.wipe();
                self.session = true;
                self.s.connected = true;
                self.s.generation = self.s.generation.wrapping_add(1);
                self.s.subscribed = false;
                self.next(Subscribe);
            }
            #[cfg(feature = "bg95-mqtt")]
            Subscribe => {
                self.s.subscribed = true;
                self.s.connected = true;
                self.s.last_ack_ms = Some(self.now);
                self.s.resume = match self.s.resume {
                    Resume::Unverified | Resume::Failed => Resume::Reused,
                    #[cfg(feature = "bg95-mqtt-check")]
                    Resume::Pending if !self.recovery && !self.connecting() => Resume::Reused,
                    Resume::Pending => Resume::Reconnected,
                    other => other,
                };
                self.finish(None);
            }
            _ => self.finish(None),
        }
    }

    pub(super) fn receive(&mut self, line: Line<'_>) {
        let stage = self.s.stage;
        match line {
            // CFUN による再起動では RDY に続く APP RDY まで新規要求を受けない。
            #[cfg(any(feature = "bg95-xtra", feature = "bg95-xtra-init"))]
            Line::Ready if stage == XtraReboot && self.accepted => return,
            Line::Ready | Line::AppReady | Line::PoweredDown => {
                self.s.power_event = if matches!(line, Line::PoweredDown) {
                    PowerEvent::PoweredDown
                } else {
                    PowerEvent::Ready
                };
                #[cfg(any(
                    feature = "bg95-identity",
                    feature = "bg95-temperature",
                    feature = "bg95-operator"
                ))]
                self.clear_info();
                self.invalidate();
                #[cfg(feature = "bg95-mqtt")]
                {
                    self.peer_closed = false;
                }
                #[cfg(feature = "bg95-ufs")]
                {
                    self.s.ufs = None;
                }
                #[cfg(feature = "bg95-xtra")]
                {
                    self.s.xtra = super::Xtra::new();
                }
                self.s.sim = None;
                self.s.rf = None;
                self.s.csq = None;
                self.s.attached = None;
                self.s.registration = None;
                self.s.registration_urc = None;
                #[cfg(feature = "bg95-pdp-query")]
                {
                    self.s.pdp = None;
                }
                self.s.fix = None;
                self.s.ttff_ms = None;
                self.s.fix_error = Some(Error::Reset);
                self.s.paused = false;
                self.unread = false;
                #[cfg(feature = "bg95-pdp-query")]
                {
                    self.deactivated = false;
                }
                self.clear_probes();
                self.s.running = None;
                self.s.priority = None;
                self.s.radio = None;
                self.s.restored = false;
                self.dirty = true;
                if self.accepted
                    && matches!(
                        (stage, line),
                        (XtraReboot, Line::AppReady) | (Shutdown, Line::PoweredDown)
                    )
                {
                    self.s.error = None;
                    self.s.fix_error = None;
                    #[cfg(feature = "bg95-xtra-init")]
                    if let Job::XtraInit { .. } = self.job {
                        self.job = Job::XtraInit {
                            verify: true,
                            enabled: false,
                            auto: false,
                        };
                        self.next(XtraRead);
                        return;
                    }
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
            #[cfg(feature = "bg95-mqtt")]
            Line::Message(topic, payload) => {
                self.s.messages = self.s.messages.saturating_add(1);
                if topic.len() > 64 || payload.len() > super::PAYLOAD_BYTES {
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
                // lost は履歴。接続中に届いた相手からの切断だけを今回の根拠にする。
                #[cfg(feature = "bg95-mqtt")]
                if self.session && self.wanted && matches!(line, Line::Lost(0, 1)) {
                    self.peer_closed = true;
                }
                self.invalidate();
                if let Line::Lost(_, why) = line {
                    self.s.lost = Some(why);
                }
                // QMTSTAT: 0,2 は MQTT PING の失敗。PDP や別の IP 操作の失敗とは限らない。
                if matches!(line, Line::PdpLost(1)) {
                    #[cfg(feature = "bg95-pdp-query")]
                    {
                        self.s.pdp = Some(false);
                        self.deactivated = true;
                    }
                    // QIACT の完了と次の要求の間に受けた失効も呼出し側へ返す。
                    // QIDEACT の実行中は自身が要求した解放なので終端まで待つ。
                    if stage == Idle && self.s.error.is_none() {
                        self.s.error = Some(Error::Offline);
                        self.s.failed_at = Idle;
                    } else if (cfg!(feature = "bg95-ping") && stage == Ping)
                        || (cfg!(feature = "bg95-dns") && stage == Dns)
                    {
                        // PING・DNS は受付 OK 後も非同期の結果を待っている。
                        self.dirty = true;
                        self.interrupt(Error::Offline);
                        return;
                    } else if (stage == Activate && self.job == Job::SessionPdp)
                        || stage == MqttSetup
                        || (self.job == Job::ConnectActive
                            && matches!(stage, Register | Attach | Sync))
                    {
                        self.dirty |= self.sent != 0 && !self.accepted;
                        self.interrupt(Error::Offline);
                        return;
                    }
                }
                #[cfg(feature = "bg95-mqtt-extra")]
                if self.extra_stage() {
                    self.dirty |= self.sent != 0 && !self.accepted;
                    self.interrupt(Error::Offline);
                }
                if matches!(stage, Probe | Publish | Login | Open | Subscribe) {
                    // 終端前の切断では遅れた OK を次の CLOSE や PDP 解放に渡さない。
                    self.dirty |= self.sent != 0 && !self.accepted;
                    self.interrupt(Error::Offline);
                }
                return;
            }
            _ => {}
        }
        // 未送信のコマンドには遅れて届いた OK や前世代の通知を割り当てない。
        if stage == Idle || self.sent as usize != self.command().len() {
            return;
        }
        match (stage, line) {
            (Sync, Line::Ok) if !self.reply => return,
            (_, Line::Error) => return self.fail(Error::Response),
            (_, Line::Cme(n)) => return self.fail(Error::Cme(n)),
            (_, Line::Malformed) => return self.fail(Error::Malformed),
            (_, Line::Ok) => {
                self.accepted = true;
                match stage {
                    Close | Open | Login | Subscribe | Probe | Publish | XtraDownload
                    | XtraReboot | Shutdown => return,
                    #[cfg(feature = "bg95-ping")]
                    Ping => return,
                    #[cfg(feature = "bg95-dns")]
                    Dns => return,
                    #[cfg(feature = "bg95-mqtt-extra")]
                    SubscribeExtra | UnsubscribeExtra | PublishExtra => return,
                    #[cfg(feature = "bg95-identity")]
                    Identity if !self.identity_valid() => return self.fail(Error::Malformed),
                    #[cfg(feature = "bg95-temperature")]
                    Temperature if self.temperature.is_none() => {
                        return self.fail(Error::Malformed);
                    }
                    #[cfg(feature = "bg95-operator")]
                    OperatorRead if self.operator.is_none() => return self.fail(Error::Malformed),
                    // Net の CSQ は任意。終端 OK のみなら今回の強度は None のまま。
                    Sync | Sim | Rf | Register | Attach | PriorityRead | Verify | Locate
                    | Running | Stopped | XtraRead | XtraTime | XtraInfo | XtraVerify
                    | XtraData | XtraCached | XtraAutoRead | Ufs
                        if !self.reply =>
                    {
                        return self.fail(Error::Malformed);
                    }
                    _ => return self.complete(),
                }
            }
            #[cfg(feature = "bg95-mqtt")]
            (MqttSetup, Line::MqttSetting(key, value)) => {
                let &(name, expected) = super::command::mqtt_setting(self.setup_step);
                self.reply = key == name
                    && match expected {
                        Some(expected) => value == expected,
                        None => super::parse::number(value) == Some(self.cfg.keepalive_secs.into()),
                    };
                return;
            }
            #[cfg(any(feature = "bg95-xtra", feature = "bg95-xtra-init"))]
            (XtraRead, Line::Xtra(value)) => {
                #[cfg(feature = "bg95-xtra-init")]
                if let Job::XtraInit {
                    ref mut enabled, ..
                } = self.job
                {
                    *enabled = value;
                }
                #[cfg(feature = "bg95-xtra")]
                {
                    self.s.xtra.enabled = Some(value);
                }
            }
            #[cfg(any(feature = "bg95-xtra", feature = "bg95-xtra-init"))]
            (XtraAutoRead, Line::XtraAuto(value)) => {
                #[cfg(feature = "bg95-xtra-init")]
                if let Job::XtraInit { ref mut auto, .. } = self.job {
                    *auto = value;
                }
                #[cfg(feature = "bg95-xtra")]
                {
                    self.s.xtra.auto = Some(value);
                }
            }
            #[cfg(feature = "bg95-xtra")]
            (XtraTime, Line::XtraTime(set)) => self.s.xtra.time = Some(set),
            #[cfg(feature = "bg95-xtra")]
            (XtraInfo | XtraVerify, Line::XtraInfo(n)) => self.s.xtra.remaining = Some(n),
            #[cfg(feature = "bg95-xtra")]
            (XtraData | XtraCached, Line::XtraData(n)) => self.s.xtra.duration = Some(n),
            #[cfg(feature = "bg95-ufs")]
            (Ufs, Line::Ufs(free, total)) => self.s.ufs = Some((free, total)),
            #[cfg(all(feature = "bg95-ufs", feature = "bg95-xtra"))]
            (XtraFile, Line::UfsFile(n)) => self.s.xtra.file_bytes = Some(n),
            (Sync | Rf, Line::Rf(n)) => self.s.rf = Some(n),
            (Sim, Line::Sim(v)) => self.s.sim = Some(v),
            (Register, Line::Registration(n)) => self.s.registration = Some(n),
            (Attach, Line::Attached(v)) => self.s.attached = Some(v),
            (Signal, Line::Csq(n)) => self.s.csq = Some(n),
            #[cfg(feature = "bg95-pdp-query")]
            (Pdp, Line::Pdp(1, active)) => self.s.pdp = Some(active),
            #[cfg(feature = "bg95-gnss")]
            (PriorityRead | Verify, Line::Priority(p, r)) => {
                self.s.priority = Some(p);
                self.s.radio = Some(r);
            }
            #[cfg(feature = "bg95-gnss")]
            (Running | Stopped, Line::Gnss(v)) => self.s.running = Some(v),
            #[cfg(feature = "bg95-gnss")]
            (Locate, Line::Location(fix)) => self.location = Some(fix),
            #[cfg(feature = "bg95-mqtt-check")]
            (Connection, Line::Connection(0, state)) => self.reported = state == 3,
            _ if !self.accepted => return,
            #[cfg(feature = "bg95-ping")]
            (Ping, Line::PingReply(ip)) if self.tx.ping_matches(ip) => {}
            #[cfg(feature = "bg95-ping")]
            (Ping, Line::PingResult(ok)) => {
                return self.finish((!ok || !self.reply).then_some(Error::Offline));
            }
            #[cfg(feature = "bg95-dns")]
            (Dns, Line::DnsCount(0)) => return self.finish(Some(Error::Offline)),
            #[cfg(feature = "bg95-dns")]
            (Dns, Line::DnsCount(n)) => {
                self.dns_left = n;
                self.reply = false;
                return;
            }
            #[cfg(feature = "bg95-dns")]
            (Dns, Line::DnsAddress(valid)) if self.dns_left > 0 => {
                self.reply |= valid;
                self.dns_left -= 1;
                if self.dns_left == 0 {
                    self.finish((!self.reply).then_some(Error::Offline));
                }
                return;
            }
            #[cfg(feature = "bg95-xtra")]
            (XtraDownload, Line::XtraDownload(ok)) => {
                self.s.xtra.downloaded = Some(ok);
                if ok {
                    self.complete();
                } else {
                    self.fail(Error::Download);
                }
                return;
            }
            #[cfg(feature = "bg95-mqtt")]
            (Close, Line::Closed(0, result)) => return self.mqtt(i16::from(result)),
            #[cfg(feature = "bg95-mqtt")]
            (Open, Line::Open(0, result)) => return self.mqtt(result),
            // 送信失敗 (result=2) はブローカーからの拒否 (ret_code=2) と区別する。
            #[cfg(feature = "bg95-mqtt")]
            (Login, Line::Connect(0, 0, code)) => return self.mqtt(i16::from(code)),
            #[cfg(feature = "bg95-mqtt")]
            (Login, Line::Connect(0, 2, _) | Line::Connection(0, 2)) => {
                return self.fail(Error::Offline);
            }
            #[cfg(feature = "bg95-mqtt")]
            (Subscribe | SubscribeExtra, Line::Sub(0, id, 2, _)) if id == self.msg => {
                return self.fail(Error::Offline);
            }
            #[cfg(feature = "bg95-mqtt")]
            (Subscribe | SubscribeExtra, Line::Sub(0, id, 0, qos)) if id == self.msg => {
                return self.mqtt(i16::from(qos));
            }
            #[cfg(feature = "bg95-mqtt-extra")]
            (UnsubscribeExtra, Line::Unsub(0, id, rc)) if id == self.msg && rc != 1 => {
                return self.mqtt(i16::from(rc));
            }
            #[cfg(feature = "bg95-mqtt-check")]
            (Probe, Line::Pub(0, id, rc)) if id == self.msg && rc != 1 => {
                return self.mqtt(i16::from(rc));
            }
            #[cfg(feature = "bg95-mqtt")]
            (Publish | PublishExtra, Line::Pub(0, id, rc)) if rc != 1 => {
                let expected = if matches!(self.job, Job::PublishQos1) {
                    self.msg
                } else {
                    0
                };
                if id == expected {
                    self.mqtt(i16::from(rc));
                }
                return;
            }
            _ => return,
        }
        self.reply = true;
    }

    #[cfg(feature = "bg95-mqtt")]
    fn mqtt(&mut self, rc: i16) {
        if rc == 0 {
            self.complete();
        } else {
            self.fail(Error::Mqtt(rc));
        }
    }
}
