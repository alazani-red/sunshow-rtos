//! BG95-M3 の非同期 AT、GNSS、LTE、内蔵 MQTT。時刻の単位は ms。
//! 同じタスクで poll / rx_byte / tx_byte を駆動する。網状態の評価は利用側で行う。
#[cfg(any(feature = "bg95-apn-auth", feature = "bg95-mqtt-auth"))]
mod auth;
#[cfg(feature = "bg95-apn-auth")]
pub use auth::ApnAuth;
#[cfg(feature = "bg95-mqtt-auth")]
pub use auth::MqttLogin;
mod command;
#[cfg(any(
    feature = "bg95-identity",
    feature = "bg95-temperature",
    feature = "bg95-operator"
))]
mod info;
#[cfg(feature = "bg95-identity")]
pub use info::Identity;
#[cfg(feature = "bg95-temperature")]
pub use info::Temperature;
#[cfg(feature = "bg95-operator")]
mod operator;
#[cfg(feature = "bg95-operator")]
pub use operator::{Operator, Plmn};
mod parse;
#[cfg(feature = "bg95-mqtt-extra")]
mod remote;
mod state;
#[cfg(feature = "bg95-xtra")]
mod xtra;
#[cfg(feature = "bg95-xtra")]
use xtra::Operation;
#[cfg(feature = "bg95-xtra")]
pub use xtra::Xtra;
#[cfg(test)]
mod tests;

use command::{Bytes, Command, Profile, valid};
pub use parse::{Fix, Line, parse};

#[cfg(feature = "bg95-mqtt")]
fn wildcard(topic: &[u8]) -> bool {
    topic.iter().any(|b| matches!(b, b'+' | b'#'))
}

/// Ping に指定できる、未割当値を除いた数値 IPv4。
pub fn valid_ping_ip(ip: &[u8]) -> bool {
    parse::ipv4_assigned(ip) == Some(true)
}

/// DNS 照会に使える ASCII ホスト名。数値 IPv4 は含めない。
#[inline]
pub fn valid_dns_host(host: &[u8]) -> bool {
    command::hostname(host)
}

/// 接続先として使える ASCII ホスト名または数値 IPv4。
pub fn valid_host(host: &[u8]) -> bool {
    valid_dns_host(host) || valid_ping_ip(host)
}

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
    /// CID 1 を解放する。自動的には再確立しない。
    Deactivate,
    /// CID 1 で指定した数値 IPv4 に 1 回送信する。
    Ping(&'a [u8]),
    /// CID 1 でホスト名を解決し、IPv4 の取得を確認する。
    Dns(&'a [u8]),
    RadioOff,
    RadioOn,
    /// 通常終了を要求して POWERED DOWN を待つ。給電は利用側で制御する。
    Shutdown,
    Restore,
    /// 接続前に client 0 の通信条件を設定し、各項目を読み返す。Keep Alive は 0〜3600 秒。
    MqttSetup {
        keepalive_secs: u16,
    },
    Connect,
    /// PDP の再確立を許可しない新規 MQTT 接続。
    ConnectActive,
    Check,
    Subscribe,
    Publish(&'a [u8]),
    /// client 0 の指定先に QoS 1、retain 無効で送信する。購読の有無は問わない。
    /// トピック 1〜64 B、本文 1 B 以上、合計 162 B 以下。ASCII、引用符と \\ を除く。
    PublishQos1 {
        topic: &'a [u8],
        payload: &'a [u8],
    },
    /// 現接続で相手の切断を確認済みなら、次の 1 回は AT を送らず同期完了する。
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
    #[cfg(feature = "bg95-rssi")]
    /// CSQ だけを取得する。開始時に前回値を消し、終端成功時の Status::csq を使う。
    Rssi,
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
    Ping,
    Dns,
    RadioOff,
    RadioOn,
    Shutdown,
    MqttSetup,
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
    SubscribeExtra,
    UnsubscribeExtra,
    PublishExtra,
    Diagnostic,
    Identity,
    Temperature,
    #[cfg(feature = "bg95-operator")]
    OperatorRead,
    #[cfg(feature = "bg95-operator")]
    OperatorSelect,
    #[cfg(feature = "bg95-operator")]
    OperatorFormat,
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

/// 今回の要求を開始してから最後に観測した終了要求の送出または電源通知。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PowerEvent {
    Unknown,
    RxLost,
    /// QPOWD の終端まで UART が受理した時点のドライバー時計。
    ShutdownSent(u32),
    PoweredDown,
    Ready,
}

/// None は未観測。特に CSQ=99 と未観測を区別する。
#[derive(Debug)]
pub struct Status {
    pub stage: Stage,
    pub failed_at: Stage,
    pub power_event: PowerEvent,
    pub error: Option<Error>,
    #[cfg(feature = "bg95-xtra")]
    pub xtra: Xtra,
    #[cfg(feature = "bg95-ufs")]
    /// UFS の空き容量と総容量（バイト）。
    pub ufs: Option<(u32, u32)>,
    pub sim: Option<bool>,
    pub rf: Option<u8>,
    pub registration: Option<u8>,
    /// 非同期の変化通知。同期照会結果とは独立に保持する。
    pub registration_urc: Option<u8>,
    pub attached: Option<bool>,
    pub csq: Option<u8>,
    #[cfg(feature = "bg95-pdp-query")]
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
            power_event: PowerEvent::Unknown,
            error: None,
            #[cfg(feature = "bg95-xtra")]
            xtra: Xtra::new(),
            #[cfg(feature = "bg95-ufs")]
            ufs: None,
            sim: None,
            rf: None,
            registration: None,
            registration_urc: None,
            attached: None,
            csq: None,
            #[cfg(feature = "bg95-pdp-query")]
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
    // 共通の完了・失敗判定でも照合する。機能を外すと対応する要求の生成元がなくなる。
    Single,
    SessionPdp,
    Net,
    #[cfg(feature = "bg95-gnss")]
    Mode,
    #[cfg_attr(not(feature = "bg95-gnss"), expect(dead_code))]
    Fix,
    #[cfg(feature = "bg95-gnss")]
    Restore,
    #[cfg(all(feature = "bg95-pdp-query", feature = "bg95-mqtt"))]
    Connect,
    #[cfg(all(feature = "bg95-pdp-query", feature = "bg95-mqtt"))]
    ConnectChecked,
    ConnectActive,
    #[cfg(feature = "bg95-mqtt-check")]
    Check,
    #[cfg_attr(not(feature = "bg95-mqtt"), expect(dead_code))]
    PublishQos1,
    #[cfg_attr(not(feature = "bg95-mqtt"), expect(dead_code))]
    Disconnect,
    #[cfg(feature = "bg95-xtra")]
    Xtra(Operation),
    #[cfg(feature = "bg95-xtra-init")]
    XtraInit {
        verify: bool,
        enabled: bool,
        auto: bool,
    },
    #[cfg(all(feature = "bg95-remote", any(feature = "bg95-ping", feature = "bg95-dns")))]
    DiagnosticProbe,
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
    #[cfg(feature = "bg95-gnss")]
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
    #[cfg(feature = "bg95-gnss")]
    location: Option<Fix>,
    msg: u16,
    #[cfg(feature = "bg95-mqtt-check")]
    mqtt_auto_resume: bool,
    wanted: bool,
    session: bool,
    #[cfg(feature = "bg95-mqtt")]
    peer_closed: bool,
    #[cfg(feature = "bg95-mqtt-check")]
    recovery: bool,
    #[cfg(feature = "bg95-pdp-query")]
    reactivated: bool,
    #[cfg(feature = "bg95-pdp-query")]
    deactivated: bool,
    #[cfg(feature = "bg95-mqtt-check")]
    reported: bool,
    #[cfg(feature = "bg95-dns")]
    dns_left: u8,
    setup_step: u8,
    #[cfg(feature = "bg95-ping")]
    ping_unknown: bool,
    #[cfg(feature = "bg95-dns")]
    dns_unknown: bool,
    unread: bool,
    #[cfg(feature = "bg95-mqtt")]
    topic: Bytes<64>,
    #[cfg(feature = "bg95-mqtt")]
    payload: Bytes<PAYLOAD_BYTES>,
    #[cfg(feature = "bg95-remote")]
    response_len: u8,
    #[cfg(feature = "bg95-identity")]
    identity: Identity,
    #[cfg(feature = "bg95-identity")]
    identity_len: u8,
    #[cfg(feature = "bg95-temperature")]
    temperature: Option<Temperature>,
    #[cfg(feature = "bg95-operator")]
    operator: Option<Operator>,
}

#[cfg(feature = "bg95-mqtt")]
const PAYLOAD_BYTES: usize = if cfg!(feature = "bg95-remote") {
    200
} else {
    96
};
const LINE_BYTES: usize = if cfg!(feature = "bg95-remote") {
    255
} else {
    240
};

/// 固定バッファ。受信した下りは read_message で次の受信前に回収できる。
pub struct Driver {
    engine: Engine,
    line: Bytes<LINE_BYTES>,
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
                #[cfg(feature = "bg95-gnss")]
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
                #[cfg(feature = "bg95-gnss")]
                location: None,
                msg: 0,
                #[cfg(feature = "bg95-mqtt-check")]
                mqtt_auto_resume: false,
                wanted: false,
                session: false,
                #[cfg(feature = "bg95-mqtt")]
                peer_closed: false,
                #[cfg(feature = "bg95-mqtt-check")]
                recovery: false,
                #[cfg(feature = "bg95-pdp-query")]
                reactivated: false,
                #[cfg(feature = "bg95-pdp-query")]
                deactivated: false,
                #[cfg(feature = "bg95-mqtt-check")]
                reported: false,
                #[cfg(feature = "bg95-dns")]
                dns_left: 0,
                setup_step: 0,
                #[cfg(feature = "bg95-ping")]
                ping_unknown: false,
                #[cfg(feature = "bg95-dns")]
                dns_unknown: false,
                unread: false,
                #[cfg(feature = "bg95-mqtt")]
                topic: Bytes::new(),
                #[cfg(feature = "bg95-mqtt")]
                payload: Bytes::new(),
                #[cfg(feature = "bg95-remote")]
                response_len: 0,
                #[cfg(feature = "bg95-identity")]
                identity: Identity::Imei,
                #[cfg(feature = "bg95-identity")]
                identity_len: 0,
                #[cfg(feature = "bg95-temperature")]
                temperature: None,
                #[cfg(feature = "bg95-operator")]
                operator: None,
            },
            line: Bytes::new(),
            discard: false,
        }
    }

    pub fn busy(&self) -> bool {
        self.engine.s.stage != Stage::Idle
    }
    #[cfg_attr(target_arch = "avr", inline(never))]
    pub fn status(&self) -> &Status {
        &self.engine.s
    }

    #[cfg(feature = "bg95-pdp-query")]
    /// CID 1 の失効通知が未解消のまま、同じ CID に有効な IPv4 が表示されている。
    /// 照会の完了・成否は別に確認する。読み出しても失効記録は消えない。
    pub fn pdp_conflict(&self) -> bool {
        self.engine.deactivated && self.engine.s.pdp == Some(true)
    }

    /// 最新の登録変化通知だけを取り出す。同期照会の結果は保持する。
    pub fn take_registration_urc(&mut self) -> Option<u8> {
        self.engine.s.registration_urc.take()
    }

    #[cfg(feature = "bg95-mqtt-check")]
    /// 測位・網優先復帰後に既存 MQTT の確認と自動再接続を許可する。既定は無効。
    /// 無効なら網優先への復帰で完了し、利用側が必要な上位プロトコルの復帰を行う。
    pub fn set_mqtt_auto_resume(&mut self, enabled: bool) {
        self.engine.mqtt_auto_resume = enabled;
    }

    #[cfg(feature = "bg95-mqtt")]
    /// 内蔵 MQTT の client 0、PDP 1。probe は試験送信先。成功時に以前の MQTT 認証値を消す。
    /// bg95-mqtt-check が無効な構成では空の probe だけを受け付ける。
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
            || !valid_host(host)
            || !valid(id)
            || !valid(topic)
            || (!probe.is_empty() && (!cfg!(feature = "bg95-mqtt-check") || !valid(probe)))
            || wildcard(probe)
            || id.len() > 48
            || topic.len() > 64
            || probe.len() > 48
        {
            return Err(Error::Argument);
        }
        e.cfg.host.set(host)?;
        e.cfg.port = port;
        #[cfg(feature = "bg95-mqtt-auth")]
        e.cfg.login.wipe();
        e.cfg.login.set(id)?;
        e.cfg.topic.set(topic)?;
        #[cfg(feature = "bg95-mqtt-check")]
        e.cfg.probe.set(probe)?;
        Ok(())
    }

    /// 初期設定専用。GNSS と通信を始める前に明示的に呼ぶ。
    /// 差分を保存したときだけ BG95 を一度再起動し、両方の設定を読み戻す。
    /// 更新・ダウンロード・時刻同期はモデムに任せる。
    #[cfg(feature = "bg95-xtra-init")]
    pub fn init_xtra_auto(&mut self) -> Result<(), Error> {
        let e = &mut self.engine;
        if e.s.stage != Stage::Idle || e.wanted || e.session || e.s.running == Some(true) {
            return Err(Error::Busy);
        }
        if e.interrupted {
            return Err(Error::Restore);
        }
        #[cfg(feature = "bg95-xtra")]
        if e.s.xtra.restart {
            return Err(Error::Busy);
        }
        e.begin(Job::XtraInit {
            verify: false,
            enabled: false,
            auto: false,
        });
        e.next(Stage::XtraRead);
        Ok(())
    }

    /// ビルド対象外の要求は待機中に Error::Argument を返し、送信を開始しない。
    /// 既存の Request と Stage の番号は機能選択によらず共通。
    pub fn start(&mut self, request: Request<'_>) -> Result<(), Error> {
        self.start_inner::<true>(request)
    }

    /// 接続管理に必要な要求だけを使う場合の入口。手動の Apn・Publish・Mode・
    /// Connect・RadioOff は受け付けない。Deactivate は明示エラーでも完了、
    /// Activate は終端 OK が必要。ConnectActive は登録・アタッチ後に直接 OPEN する。
    pub fn start_session(&mut self, request: Request<'_>) -> Result<(), Error> {
        self.start_inner::<false>(request)
    }

    fn start_inner<const MANUAL: bool>(&mut self, request: Request<'_>) -> Result<(), Error> {
        use Request::*;
        if self.busy() {
            return Err(Error::Busy);
        }
        let e = &mut self.engine;
        if e.interrupted && !matches!(request, At | Mode | Restore | Disconnect | Shutdown) {
            return Err(Error::Restore);
        }
        e.cleaning = false;
        #[cfg(not(any(feature = "bg95-ping", feature = "bg95-dns")))]
        let arg: &[u8] = &[];
        #[cfg(any(feature = "bg95-ping", feature = "bg95-dns"))]
        let mut arg: &[u8] = &[];
        let (job, stage) = match request {
            At => (Job::Single, Stage::At),
            #[cfg(feature = "bg95-xtra")]
            XtraStatus => return e.start_xtra(Operation::Status),
            #[cfg(feature = "bg95-xtra")]
            XtraEnable => return e.start_xtra(Operation::Enable),
            #[cfg(feature = "bg95-xtra")]
            XtraAuto(on) => return e.start_xtra(Operation::Auto(on)),
            #[cfg(feature = "bg95-xtra")]
            XtraReboot => return e.start_xtra(Operation::Reboot),
            #[cfg(feature = "bg95-xtra")]
            XtraRefresh => return e.start_xtra(Operation::Refresh),
            #[cfg(all(feature = "bg95-xtra", feature = "bg95-ufs"))]
            XtraInject => return e.start_xtra(Operation::Inject),
            #[cfg(feature = "bg95-ufs")]
            Ufs => {
                e.s.ufs = None;
                (Job::Single, Stage::Ufs)
            }
            #[cfg(feature = "bg95-rssi")]
            Rssi => {
                e.s.csq = None;
                (Job::Single, Stage::Signal)
            }
            Net => {
                e.s.sim = None;
                e.s.rf = None;
                e.s.registration = None;
                e.s.attached = None;
                e.s.csq = None;
                (Job::Net, Stage::Sim)
            }
            #[cfg(feature = "bg95-gnss")]
            Mode if MANUAL => (Job::Mode, Stage::Running),
            #[cfg(feature = "bg95-pdp-query")]
            Pdp => (Job::Single, Stage::Pdp),
            Activate | Deactivate => {
                let stage = match request {
                    Activate => Stage::Activate,
                    _ => Stage::Deactivate,
                };
                let job = if MANUAL { Job::Single } else { Job::SessionPdp };
                (job, stage)
            }
            #[cfg(feature = "bg95-ping")]
            Ping(ip) if valid_ping_ip(ip) => {
                if e.ping_unknown {
                    return Err(Error::Unverified);
                }
                arg = ip;
                (Job::Single, Stage::Ping)
            }
            #[cfg(feature = "bg95-dns")]
            Dns(host) if valid_dns_host(host) => {
                if e.dns_unknown {
                    return Err(Error::Unverified);
                }
                arg = host;
                (Job::Single, Stage::Dns)
            }
            RadioOff if MANUAL => {
                // 専用入口から到達しない操作の文字列を共用のコマンド表に残さない。
                e.tx.set(b"AT+CFUN=4\r")?;
                e.begin(Job::Single);
                e.arm_or_sync(Stage::RadioOff, 0);
                return Ok(());
            }
            RadioOn => (Job::Single, Stage::RadioOn),
            Shutdown => (Job::Single, Stage::Shutdown),
            #[cfg(feature = "bg95-mqtt")]
            MqttSetup { keepalive_secs } if keepalive_secs <= 3600 => {
                if e.wanted || e.session {
                    return Err(Error::Busy);
                }
                e.cfg.keepalive_secs = keepalive_secs;
                e.setup_step = 0;
                (Job::Single, Stage::MqttSetup)
            }
            #[cfg(feature = "bg95-gnss")]
            Restore => {
                e.cleaning = true;
                e.s.restored = false;
                e.restore_deadline = e.now.wrapping_add(30_000);
                (Job::Restore, Stage::Running)
            }
            #[cfg(feature = "bg95-mqtt")]
            Connect | ConnectActive
                if ((cfg!(feature = "bg95-pdp-query") && MANUAL) || matches!(request, ConnectActive))
                    && e.cfg.port != 0 && !e.wanted && !e.session =>
            {
                e.wanted = true;
                #[cfg(feature = "bg95-pdp-query")]
                let job = match request {
                    Connect => Job::Connect,
                    _ if MANUAL => Job::ConnectChecked,
                    _ => Job::ConnectActive,
                };
                #[cfg(not(feature = "bg95-pdp-query"))]
                let job = Job::ConnectActive;
                (job, Stage::Register)
            }
            #[cfg(feature = "bg95-mqtt-check")]
            Check if e.wanted => (Job::Check, Stage::Register),
            #[cfg(feature = "bg95-mqtt")]
            Subscribe if e.session && (e.s.connected || e.s.resume == Resume::Unverified) => {
                (Job::Single, Stage::Subscribe)
            }
            #[cfg(feature = "bg95-mqtt")]
            Disconnect => {
                e.wanted = false;
                e.s.resume = Resume::None;
                e.s.connected = false;
                (Job::Disconnect, Stage::Close)
            }
            #[cfg(feature = "bg95-mqtt")]
            PublishQos1 { topic, payload } => return e.publish_qos1(topic, payload),
            Apn(a) if MANUAL && valid(a) && a.len() <= 72 => {
                if e.dirty {
                    return Err(Error::Unverified);
                }
                if e.wanted || e.session {
                    return Err(Error::Offline);
                }
                e.tx.set(b"AT+QICSGP=1,1,\"")?;
                e.tx.add(a)?;
                e.tx.add(b"\",\"\",\"\",0\r")?;
                e.begin(Job::Single);
                e.arm(Stage::Apn, 0);
                return Ok(());
            }
            #[cfg(feature = "bg95-mqtt")]
            Publish(a) if MANUAL && valid(a) && a.len() <= 72 => {
                if e.dirty {
                    return Err(Error::Unverified);
                }
                if !e.s.connected || !e.s.subscribed || wildcard(e.cfg.topic.get()) {
                    return Err(Error::Offline);
                }
                e.tx.publish(0, e.cfg.topic.get(), a)?;
                e.begin(Job::Single);
                e.arm(Stage::Publish, 0);
                return Ok(());
            }
            _ => return Err(Error::Argument),
        };
        e.begin(job);
        #[cfg(feature = "bg95-mqtt")]
        if matches!(job, Job::Disconnect) && core::mem::take(&mut e.peer_closed) {
            // 旧セッションは失効済み。AT 再同期の要否は次の送信まで保持する。
            e.finish(None);
            return Ok(());
        }
        #[cfg(feature = "bg95-mqtt")]
        if matches!(request, Connect | ConnectActive | Check) {
            e.resume();
            return Ok(());
        }
        e.issue(stage, 0, arg);
        Ok(())
    }

    #[cfg(feature = "bg95-gnss")]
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

    #[cfg(feature = "bg95-gnss")]
    pub fn cancel_fix(&mut self, id: u16) -> Result<(), Error> {
        let e = &mut self.engine;
        if !matches!(e.job, Job::Fix) || e.s.fix_id != id {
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
        self.engine.s.power_event = PowerEvent::Unknown;
    }

    /// 終了要求用。送信途中の 1 行だけは CR まで完送し、後続の AT を止める。
    /// 測位停止と網優先への復帰を続行する場合は cancel_fix を使う。
    pub fn abort(&mut self) {
        if self.busy() {
            self.engine.dirty = true;
            self.engine.interrupt(Error::Cancelled);
        }
    }

    /// 再給電や無線切断で旧接続の消滅を確認した後に呼ぶ。物理切断は行わない。
    /// 設定、時刻、世代通番を保持し、Driver 全体をスタック上に作り直さない。
    pub fn reset_transport(&mut self) {
        self.power_lost();
        let e = &mut self.engine;
        e.wanted = false;
        e.interrupted = false;
        e.dirty = false;
        e.s.error = None;
        e.s.fix_error = None;
        e.s.failed_at = Stage::Idle;
        e.s.resume = Resume::None;
        e.s.lost = None;
    }

    pub fn poll(&mut self, now: u32) {
        self.engine.poll(now);
    }

    /// UART が受理したときだけ tx_sent で進める。
    pub fn tx_byte(&self) -> Option<u8> {
        let e = &self.engine;
        if reached(e.now, e.due) {
            e.command().get(e.sent as usize).copied()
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
        if e.sent as usize == e.command().len() {
            // 受信欠落があっても送信中の行は完送する。欠落の記録を優先する。
            if e.s.stage == Stage::Shutdown && e.s.power_event == PowerEvent::Unknown {
                e.s.power_event = PowerEvent::ShutdownSent(e.now);
            }
            if let Some(error) = e.deferred.take() {
                e.dirty = true;
                e.fail(error);
            }
        }
    }

    pub fn rx_byte(&mut self, byte: u8) {
        if matches!(byte, b'\r' | b'\n') {
            if !self.discard && !self.line.get().is_empty() {
                let raw = self.line.get();
                let line = parse::parse(raw);
                #[cfg(feature = "bg95-remote")]
                let line = self.engine.diagnostic_line(raw, line);
                #[cfg(any(
                    feature = "bg95-identity",
                    feature = "bg95-temperature",
                    feature = "bg95-operator"
                ))]
                if matches!(line, Line::Other) {
                    self.engine.info_line(raw);
                }
                self.engine.receive(line);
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
        #[cfg(feature = "bg95-remote")]
        {
            e.response_len = 0;
        }
        #[cfg(any(
            feature = "bg95-identity",
            feature = "bg95-temperature",
            feature = "bg95-operator"
        ))]
        e.clear_info();
        e.s.power_event = PowerEvent::RxLost;
        e.s.rx_errors = e.s.rx_errors.saturating_add(1);
        e.s.subscribed = false;
        e.s.connected = false;
        e.s.last_ack_ms = None;
        e.dirty = true;
        if e.s.stage != Stage::Idle {
            e.interrupt(Error::Rx);
        } else if e.s.error != Some(Error::Reset) {
            // 待機中でも通知を失った可能性がある。次の要求まで欠落を明示する。
            e.s.failed_at = Stage::Idle;
            e.s.error = Some(Error::Rx);
        }
    }

    #[cfg(feature = "bg95-mqtt")]
    pub fn read_message(&mut self) -> Option<(&[u8], &[u8])> {
        let e = &mut self.engine;
        if !e.unread {
            return None;
        }
        e.unread = false;
        Some((e.topic.get(), e.payload.get()))
    }

    /// 任意の [`sunshow_hal::NonBlockingSerialHw`] 実装と接続し、受信取り込み・状態機械進行・送信を 1 回駆動する。
    ///
    /// 返り値は `(rx_bytes, tx_bytes)` の処理バイト数。回線エラー（オーバーラン／フレーミング／パリティ）時は
    /// [`Self::rx_fault`] へ通知して異常状態を確実に伝播する。
    pub fn pump_nonblocking_serial<S: sunshow_hal::NonBlockingSerialHw>(
        &mut self,
        serial: &mut S,
        now_ms: u32,
        max_rx_bytes: usize,
        max_tx_bytes: usize,
    ) -> (usize, usize) {
        let mut rx_count = 0usize;
        for _ in 0..max_rx_bytes {
            match serial.try_read_byte() {
                Ok(Some(byte)) => {
                    self.rx_byte(byte);
                    rx_count += 1;
                }
                Ok(None) => break,
                Err(
                    sunshow_hal::HalError::Overrun
                    | sunshow_hal::HalError::Framing
                    | sunshow_hal::HalError::Parity
                    | sunshow_hal::HalError::HardwareFault,
                ) => {
                    self.rx_fault();
                    break;
                }
                Err(_) => break,
            }
        }

        self.poll(now_ms);

        let mut tx_count = 0usize;
        for _ in 0..max_tx_bytes {
            let Some(byte) = self.tx_byte() else {
                break;
            };
            match serial.try_write_byte(byte) {
                Ok(true) => {
                    self.tx_sent();
                    tx_count += 1;
                }
                Ok(false) | Err(sunshow_hal::HalError::BusBusy) => break,
                Err(_) => break,
            }
        }
        (rx_count, tx_count)
    }
}
