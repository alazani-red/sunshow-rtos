//! BG95-M3 の非同期 AT、GNSS、LTE、内蔵 MQTT。時刻の単位は ms。
//! 同じタスクで poll / rx_byte / tx_byte を駆動する。網状態の評価は利用側で行う。
mod command;
mod parse;
mod state;
mod xtra;
use xtra::Operation;
pub use xtra::Xtra;
#[cfg(test)]
mod tests;

use command::{Bytes, Command, Profile, valid};
pub use parse::{Fix, Line, parse};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Priority {
    Gnss = 0,
    Wwan = 1,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Request<'a> {
    At,
    Net,
    Mode,
    Pdp,
    Apn(&'a [u8]),
    Activate,
    Restore,
    Connect,
    Check,
    Subscribe,
    Publish(&'a [u8]),
    Disconnect,
    /// 設定・XTRA 時刻の有無・残存時間を読み出す。
    XtraStatus,
    /// 無効時だけ設定を保存する。反映には別途モデム再起動が必要。
    XtraEnable,
    /// 測位開始時の自動取得を設定する。設定変更後はモデム再起動が必要。
    XtraAuto(bool),
    /// 有効化に必要なときだけ、通信していないモデムを明示的に再起動する。
    XtraReboot,
    /// 既存データが失効していれば、BG95 内蔵機能で取得・注入・確認する。
    XtraRefresh,
    /// 既存データが失効していれば、UFS:xtra.bin を注入・確認する。
    XtraInject,
    /// 内蔵 UFS の空き容量・総容量を問い合わせる。
    Ufs,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    Busy,
    Argument,
    Timeout,
    Response,
    Cme(u16),
    Malformed,
    Rx,
    Reset,
    NoFix,
    Cancelled,
    Restore,
    Offline,
    Unverified,
    Mqtt(i16),
    XtraDisabled,
    Download,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Stage {
    Idle,
    Sync,
    At,
    Sim,
    Rf,
    Register,
    Attach,
    Signal,
    Pdp,
    Apn,
    Activate,
    Deactivate,
    Numeric,
    PriorityRead,
    Select,
    Begin,
    Locate,
    Stop,
    Running,
    Stopped,
    Restore,
    Verify,
    Connection,
    Probe,
    Close,
    Open,
    Login,
    Subscribe,
    Publish,
    XtraRead,
    XtraAutoRead,
    XtraAutoOn,
    XtraAutoOff,
    XtraCached,
    XtraOn,
    XtraReboot,
    XtraTime,
    XtraInfo,
    XtraDownload,
    XtraFile,
    XtraInject,
    XtraData,
    XtraVerify,
    Ufs,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Resume {
    None,
    Pending,
    Reused,
    Reconnected,
    Unverified,
    Failed,
}

/// None は未観測。特に CSQ=99 と未観測を区別する。
#[derive(Debug)]
pub struct Status {
    pub stage: Stage,
    pub failed_at: Stage,
    pub error: Option<Error>,
    pub xtra: Xtra,
    /// UFS の空き容量と総容量（バイト）。
    pub ufs: Option<(u32, u32)>,
    pub sim: Option<bool>,
    pub rf: Option<u8>,
    pub registration: Option<u8>,
    /// 非同期の変化通知。同期照会結果とは独立に保持する。
    pub registration_urc: Option<u8>,
    pub attached: Option<bool>,
    pub csq: Option<u8>,
    pub pdp: Option<bool>,
    pub priority: Option<u8>,
    pub radio: Option<u8>,
    pub running: Option<bool>,
    pub fix_id: u16,
    pub fix: Option<Fix>,
    /// QGPS=1 の受理から初回有効な QGPSLOC 終端まで。照会間隔を含む。
    pub ttff_ms: Option<u32>,
    /// 今回の測位で位置照会が未測位 (CME 516) になった回数。
    pub no_fix_count: u16,
    pub fix_error: Option<Error>,
    pub restored: bool,
    pub paused: bool,
    pub connected: bool,
    pub subscribed: bool,
    pub generation: u16,
    pub last_ack_ms: Option<u32>,
    pub resume: Resume,
    pub lost: Option<u8>,
    pub rx_errors: u16,
    pub messages: u16,
    pub dropped: u16,
}

impl Status {
    const fn new() -> Self {
        Self {
            stage: Stage::Idle,
            failed_at: Stage::Idle,
            error: None,
            xtra: Xtra::new(),
            ufs: None,
            sim: None,
            rf: None,
            registration: None,
            registration_urc: None,
            attached: None,
            csq: None,
            pdp: None,
            priority: None,
            radio: None,
            running: None,
            fix_id: 0,
            fix: None,
            ttff_ms: None,
            no_fix_count: 0,
            fix_error: None,
            restored: false,
            paused: false,
            connected: false,
            subscribed: false,
            generation: 0,
            last_ack_ms: None,
            resume: Resume::None,
            lost: None,
            rx_errors: 0,
            messages: 0,
            dropped: 0,
        }
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Job {
    Single,
    Net,
    Mode,
    Fix,
    Restore,
    Connect,
    Check,
    Disconnect,
    Xtra(Operation),
}

struct Engine {
    s: Status,
    job: Job,
    cfg: Profile,
    tx: Command,
    sent: u8,
    deferred: Option<Error>,
    now: u32,
    due: u32,
    deadline: u32,
    fix_started: u32,
    fix_deadline: u32,
    restore_deadline: u32,
    resume_deadline: u32,
    mode: Priority,
    cleaning: bool,
    start_sent: bool,
    interrupted: bool,
    dirty: bool,
    retry: Stage,
    reply: bool,
    accepted: bool,
    location: Option<Fix>,
    msg: u16,
    wanted: bool,
    session: bool,
    recovery: bool,
    reactivated: bool,
    deactivated: bool,
    reported: bool,
    unread: bool,
    topic: Bytes<64>,
    payload: Bytes<96>,
}

/// 固定バッファ。受信した下りは read_message で次の受信前に回収できる。
pub struct Driver {
    engine: Engine,
    line: Bytes<240>,
    discard: bool,
}

fn reached(now: u32, deadline: u32) -> bool {
    now.wrapping_sub(deadline) as i32 >= 0
}

impl Default for Driver {
    fn default() -> Self {
        Self::new()
    }
}

impl Driver {
    pub const fn new() -> Self {
        Self {
            engine: Engine {
                s: Status::new(),
                job: Job::Single,
                cfg: Profile::new(),
                tx: Command::new(),
                sent: 0,
                deferred: None,
                now: 0,
                due: 0,
                deadline: 0,
                fix_started: 0,
                fix_deadline: 0,
                restore_deadline: 0,
                resume_deadline: 0,
                mode: Priority::Wwan,
                cleaning: false,
                start_sent: false,
                interrupted: false,
                dirty: false,
                retry: Stage::Idle,
                reply: false,
                accepted: false,
                location: None,
                msg: 0,
                wanted: false,
                session: false,
                recovery: false,
                reactivated: false,
                deactivated: false,
                reported: false,
                unread: false,
                topic: Bytes::new(),
                payload: Bytes::new(),
            },
            line: Bytes::new(),
            discard: false,
        }
    }

    pub fn busy(&self) -> bool {
        self.engine.s.stage != Stage::Idle
    }
    pub fn status(&self) -> &Status {
        &self.engine.s
    }

    /// 内蔵 MQTT の client 0、PDP 1。probe は試験送信先。空なら自動送信しない。
    pub fn configure(
        &mut self,
        host: &[u8],
        port: u16,
        id: &[u8],
        topic: &[u8],
        probe: &[u8],
    ) -> Result<(), Error> {
        let e = &mut self.engine;
        if e.s.stage != Stage::Idle || e.wanted || e.session {
            return Err(Error::Busy);
        }
        if port == 0
            || !valid(host)
            || !valid(id)
            || !valid(topic)
            || (!probe.is_empty() && !valid(probe))
            || probe.contains(&b'#')
            || probe.contains(&b'+')
            || host.len() > 64
            || id.len() > 48
            || topic.len() > 64
            || probe.len() > 48
        {
            return Err(Error::Argument);
        }
        e.cfg.host.set(host)?;
        e.cfg.port = port;
        e.cfg.id.set(id)?;
        e.cfg.topic.set(topic)?;
        e.cfg.probe.set(probe)
    }

    pub fn start(&mut self, request: Request<'_>) -> Result<(), Error> {
        use Request::*;
        if self.busy() {
            return Err(Error::Busy);
        }
        let e = &mut self.engine;
        if e.interrupted && !matches!(request, At | Mode | Restore | Disconnect) {
            return Err(Error::Restore);
        }
        e.cleaning = false;
        let mut arg: &[u8] = &[];
        let (job, stage) = match request {
            At => (Job::Single, Stage::At),
            XtraStatus => return e.start_xtra(Operation::Status),
            XtraEnable => return e.start_xtra(Operation::Enable),
            XtraAuto(on) => return e.start_xtra(Operation::Auto(on)),
            XtraReboot => return e.start_xtra(Operation::Reboot),
            XtraRefresh => return e.start_xtra(Operation::Refresh),
            XtraInject => return e.start_xtra(Operation::Inject),
            Ufs => {
                e.s.ufs = None;
                (Job::Single, Stage::Ufs)
            }
            Net => {
                e.s.sim = None;
                e.s.rf = None;
                e.s.registration = None;
                e.s.attached = None;
                e.s.csq = None;
                (Job::Net, Stage::Sim)
            }
            Mode => (Job::Mode, Stage::Running),
            Pdp => (Job::Single, Stage::Pdp),
            Activate => (Job::Single, Stage::Activate),
            Restore => {
                e.cleaning = true;
                e.s.restored = false;
                e.restore_deadline = e.now.wrapping_add(30_000);
                (Job::Restore, Stage::Running)
            }
            Connect if e.cfg.port != 0 && !e.wanted && !e.session => {
                e.wanted = true;
                (Job::Connect, Stage::Register)
            }
            Check if e.wanted => (Job::Check, Stage::Register),
            Subscribe if e.session && (e.s.connected || e.s.resume == Resume::Unverified) => {
                (Job::Single, Stage::Subscribe)
            }
            Disconnect => {
                e.wanted = false;
                e.s.resume = Resume::None;
                e.s.connected = false;
                (Job::Disconnect, Stage::Close)
            }
            Apn(a) | Publish(a) if valid(a) && a.len() <= 72 => {
                if e.dirty {
                    return Err(Error::Unverified);
                }
                arg = a;
                if matches!(request, Apn(_)) && !e.wanted && !e.session {
                    (Job::Single, Stage::Apn)
                } else if matches!(request, Publish(_))
                    && e.s.connected
                    && e.s.subscribed
                    && !e.cfg.topic.get().contains(&b'+')
                    && !e.cfg.topic.get().contains(&b'#')
                {
                    (Job::Single, Stage::Publish)
                } else {
                    return Err(Error::Offline);
                }
            }
            _ => return Err(Error::Argument),
        };
        e.begin(job);
        if matches!(job, Job::Check | Job::Connect) {
            e.resume();
        } else {
            e.issue(stage, 0, arg);
        }
        Ok(())
    }

    /// 絶対期限は現在から 2^31 ms 未満。中止・期限後も復帰処理を続ける。
    pub fn request_fix(
        &mut self,
        mode: Priority,
        fix_deadline: u32,
        restore_deadline: u32,
    ) -> Result<u16, Error> {
        if self.busy() {
            return Err(Error::Busy);
        }
        let e = &mut self.engine;
        if e.interrupted {
            return Err(Error::Restore);
        }
        if reached(e.now, fix_deadline)
            || reached(fix_deadline, restore_deadline)
            || reached(e.now, restore_deadline)
        {
            return Err(Error::Argument);
        }
        e.begin(Job::Fix);
        e.mode = mode;
        e.fix_deadline = fix_deadline;
        e.restore_deadline = restore_deadline;
        e.cleaning = false;
        e.start_sent = false;
        e.s.fix_id = e.s.fix_id.wrapping_add(1).max(1);
        e.s.fix = None;
        e.s.ttff_ms = None;
        e.s.no_fix_count = 0;
        e.s.fix_error = None;
        e.s.restored = false;
        e.s.paused = mode == Priority::Gnss;
        e.s.resume = if e.wanted && e.session {
            Resume::Pending
        } else {
            Resume::None
        };
        e.next(Stage::Numeric);
        Ok(e.s.fix_id)
    }

    pub fn cancel_fix(&mut self, id: u16) -> Result<(), Error> {
        let e = &mut self.engine;
        if e.job != Job::Fix || e.s.fix_id != id {
            return Err(Error::Argument);
        }
        if !e.cleaning {
            e.s.fix_error = Some(Error::Cancelled);
            e.s.failed_at = e.s.stage;
        }
        Ok(())
    }

    /// 電源断や外部リセット。未完了の操作・旧接続・古い測位を無効化する。
    pub fn power_lost(&mut self) {
        self.line.clear();
        self.discard = false;
        self.engine.accepted = false;
        self.engine.receive(Line::Ready);
    }

    pub fn poll(&mut self, now: u32) {
        self.engine.poll(now);
    }

    /// UART が受理したときだけ tx_sent で進める。
    pub fn tx_byte(&self) -> Option<u8> {
        let e = &self.engine;
        if reached(e.now, e.due) {
            e.tx.get().get(e.sent as usize).copied()
        } else {
            None
        }
    }

    pub fn tx_sent(&mut self) {
        if self.tx_byte().is_none() {
            return;
        }
        let e = &mut self.engine;
        e.sent += 1;
        if e.sent as usize == e.tx.get().len() {
            if let Some(error) = e.deferred.take() {
                e.dirty = true;
                e.fail(error);
            }
        }
    }

    pub fn rx_byte(&mut self, byte: u8) {
        if matches!(byte, b'\r' | b'\n') {
            if !self.discard && !self.line.get().is_empty() {
                self.engine.receive(parse(self.line.get()));
            }
            self.line.clear();
            self.discard = false;
        } else if !self.discard && !self.line.push_byte(byte) {
            self.rx_fault();
        }
    }

    /// UART のオーバーラン、フレーミング異常、受信 FIFO 欠落を通知する。
    pub fn rx_fault(&mut self) {
        self.discard = true;
        self.line.clear();
        let e = &mut self.engine;
        e.s.rx_errors = e.s.rx_errors.saturating_add(1);
        e.s.subscribed = false;
        e.s.connected = false;
        e.s.last_ack_ms = None;
        e.dirty = true;
        if e.s.stage != Stage::Idle {
            e.interrupt(Error::Rx);
        }
    }

    pub fn read_message(&mut self) -> Option<(&[u8], &[u8])> {
        let e = &mut self.engine;
        if !e.unread {
            return None;
        }
        e.unread = false;
        Some((e.topic.get(), e.payload.get()))
    }
}
