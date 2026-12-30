//! `sunshow_kernel::runtime`: ハードウェア割り込み（`SysTick` / `PendSV` / `SVCall` / Fault、または他アーキテクチャのタイマ・トラップ）と
//! 統合された真のプリエンプティブ実行ランタイム（`KernelRuntime` / `KernelCell`）および
//! `async/await` Waker と OS スレッド起床を直結する [`TaskWakeBinding`]。
//!
//! - 完全 `no-alloc`（ヒープ 0 バイト）・`panic!` 不使用
//! - 特権タスクのゼロコスト実行と、選択的な非特権 MPU 隔離タスクの `SVC` システムコール／ハードウェアフォルト封じ込めを単一ランタイムで統治
//! - ホスト PC 単体テスト（[`sunshow_arch::HostArch`]）と組み込み実機（`CortexMArch` 等）の両方で同一ロジックを検証可能

#[cfg(feature = "syscall")]
use crate::ipc::{
    DEFAULT_MAX_IPC_ENDPOINTS, IpcHandle, IpcSubOp, KernelIpcEndpoint, SyscallTimerReq, TimerSubOp,
    TypedIpcChannel, TypedIpcSignal, noop_syscall_waker, unpack_ipc_arg0,
};
#[cfg(feature = "syscall")]
use crate::sync::{AsyncChannel, AsyncSignal};
use crate::timer::{DEFAULT_MAX_TIMERS, DelayFuture, TimeoutFuture, TimerTable, with_timeout};
use crate::{
    CrashRecord, FaultAction, FaultKind, FixedChannel, KernelDiagSummary, KernelError,
    PreemptDecision, Priority, Scheduler, TaskDiagSnapshot, TaskId, TaskState,
};
use core::cell::UnsafeCell;
use core::future::Future;
use core::marker::PhantomData;
use core::pin::Pin;
use core::sync::atomic::Ordering;
use core::task::{Context, Poll, RawWaker, RawWakerVTable, Waker};
#[cfg(feature = "mpu")]
use sunshow_arch::armv8m_mpu::{Armv8mIsolationRegion, TaskMpuSlots};
#[cfg(feature = "cortex-m")]
use sunshow_arch::cortex_m::{
    CORTEX_M_EXCEPTION_FRAME_BYTES, FaultStatusSnapshot, NextTaskContext,
    capture_and_clear_fault_registers, cfsr_bits, clear_psp, fault_cfsr_has_stacking_error,
    read_exception_pc_lr_at,
};
#[cfg(feature = "syscall")]
use sunshow_arch::cortex_m::{
    SvcallFrame, issue_svcall_frame, issue_svcall_result, read_svcall_frame_at, read_svcall_psp,
    write_svcall_return_at,
};
#[cfg(feature = "cortex-m")]
use sunshow_arch::{
    CortexMArch, CortexMStackInit, init_cortex_m_stack, init_cortex_m_stack_with_cushion,
};
use sunshow_arch::{
    Arch, ArchError, PortableAtomicBool, PortableAtomicU8, PrivilegeLevel, TaskStackInit,
    TicklessClock, default_task_exit_trap, scan_painted_stack_peak_used_bytes,
};

/// タスクエントリ関数の標準シグネチャ（発散関数 `fn() -> !`）。
pub type TaskEntryFn = fn() -> !;

/// 特権層またはカーネル自身で回復不能な異常が発生した際に呼ばれる緊急フェイルセーフフック型。
pub type FatalFaultHook = fn(CrashRecord) -> !;

/// 非特権／特権タスクから `svc #0` で呼び出す標準カーネルシステムコール番号。
#[cfg(feature = "syscall")]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum SyscallNumber {
    /// 現在のタスクを指定 tick 数だけ `Sleeping` に遷移させる（`arg0 = ticks`）。
    SleepTicks = 1,
    /// 現在のタスクの実行権を譲り、同優先度・他タスクへの再スケジュールを要求する。
    YieldNow = 2,
    /// 現在のタスクをイベント通知まで `Blocked` に遷移させる。
    BlockCurrent = 3,
    /// 現在の 64-bit システムティック数を検証済み出力先ポインタ（`arg0 = *mut u64`）へ書き込む。
    ReadNowTicks = 4,
    /// 送信元・宛先双方の MPU アクセス権を検証した上でバイト列をコピーする（`arg0 = dst, arg1 = src, arg2 = len`）。
    CopyChecked = 5,
    /// カーネル IPC／タイマ通知または許可メモリ上の `AtomicBool` をアトミック検査し、未通知なら `Blocked` / `Sleeping` へ遷移する。
    WaitNotification = 6,
    /// 非特権タスク用の非同期 [`TimerTable`] 待機・キャンセルを要求する（`arg0 = TimerSubOp, arg1 = ptr_or_token`）。
    TimerCtl = 7,
    /// 登録済み [`KernelIpcEndpoint`]（`AsyncChannel` / `AsyncSignal`）への境界検証付き送受信・非同期待機を要求する。
    IpcOp = 8,
}

#[cfg(feature = "syscall")]
impl SyscallNumber {
    #[inline]
    pub const fn from_raw(raw: u32) -> Option<Self> {
        match raw {
            1 => Some(Self::SleepTicks),
            2 => Some(Self::YieldNow),
            3 => Some(Self::BlockCurrent),
            4 => Some(Self::ReadNowTicks),
            5 => Some(Self::CopyChecked),
            6 => Some(Self::WaitNotification),
            7 => Some(Self::TimerCtl),
            8 => Some(Self::IpcOp),
            _ => None,
        }
    }
}

/// `SVCall` の `R0` レジスタ経由で返却するエラーコード変換。
#[cfg(feature = "syscall")]
#[inline]
pub const fn encode_syscall_result(res: Result<(), KernelError>) -> u32 {
    match res {
        Ok(()) => 0,
        Err(KernelError::TaskTableFull) => 1,
        Err(KernelError::InvalidTaskId) => 2,
        Err(KernelError::TaskFaulted) => 3,
        Err(KernelError::ChannelFull) => 4,
        Err(KernelError::ChannelEmpty) => 5,
        Err(KernelError::PoolExhausted) => 6,
        Err(KernelError::InvalidPoolSlot) => 7,
        Err(KernelError::InvalidSyscall) => 8,
        Err(KernelError::MemoryAccessDenied) => 9,
        Err(KernelError::InvalidMpuConfig) => 10,
        Err(KernelError::MutexBusy) => 11,
        Err(KernelError::Timeout) => 12,
        Err(KernelError::WouldBlock) => 13,
    }
}

/// `SVCall` の `R0` 戻り値から [`Result<(), KernelError>`] を復元する。
#[cfg(feature = "syscall")]
#[inline]
pub const fn decode_syscall_result(code: u32) -> Result<(), KernelError> {
    match code {
        0 => Ok(()),
        1 => Err(KernelError::TaskTableFull),
        2 => Err(KernelError::InvalidTaskId),
        3 => Err(KernelError::TaskFaulted),
        4 => Err(KernelError::ChannelFull),
        5 => Err(KernelError::ChannelEmpty),
        6 => Err(KernelError::PoolExhausted),
        7 => Err(KernelError::InvalidPoolSlot),
        9 => Err(KernelError::MemoryAccessDenied),
        10 => Err(KernelError::InvalidMpuConfig),
        11 => Err(KernelError::MutexBusy),
        12 => Err(KernelError::Timeout),
        13 => Err(KernelError::WouldBlock),
        _ => Err(KernelError::InvalidSyscall),
    }
}

/// `svc #0` システムコールを発行して現在のタスクを `ticks` の間スリープさせる（非特権タスクから呼出可）。
#[cfg(feature = "syscall")]
#[inline]
pub fn syscall_sleep_ticks(ticks: u32) -> Result<(), KernelError> {
    decode_syscall_result(issue_svcall_result(SyscallNumber::SleepTicks as u32, ticks))
}

/// `svc #0` システムコールを発行して現在のタスクから自発的に CPU を譲る（非特権タスクから呼出可）。
#[cfg(feature = "syscall")]
#[inline]
pub fn syscall_yield_now() -> Result<(), KernelError> {
    decode_syscall_result(issue_svcall_result(SyscallNumber::YieldNow as u32, 0))
}

/// `svc #0` システムコールを発行して現在のタスクを `Blocked` 状態へ遷移させる（非特権タスクから呼出可）。
#[cfg(feature = "syscall")]
#[inline]
pub fn syscall_block_current() -> Result<(), KernelError> {
    decode_syscall_result(issue_svcall_result(SyscallNumber::BlockCurrent as u32, 0))
}

/// 指定した出力ポインタ `out_ticks` へ現在の 64-bit システムティック数を書き込むよう `svc #0` を発行する。
///
/// 非特権タスクが自身の MPU 書き込み許可領域外のアドレス（特権カーネル変数等）を渡した場合、
/// カーネルのポインタ境界検査により [`KernelError::MemoryAccessDenied`] で安全に拒否される。
#[cfg(feature = "syscall")]
#[inline]
pub fn syscall_read_ticks_to_ptr(out_ticks: *mut u64) -> Result<(), KernelError> {
    decode_syscall_result(issue_svcall_frame(SvcallFrame {
        id: SyscallNumber::ReadNowTicks as u32,
        arg0: out_ticks as usize,
        arg1: 0,
        arg2: 0,
    }))
}

/// `svc #0` システムコール経由で現在の 64-bit システムティック数を安全に取得する（非特権タスクから呼出可）。
#[cfg(feature = "syscall")]
#[inline]
pub fn syscall_now_ticks() -> Result<u64, KernelError> {
    let mut ticks: u64 = 0;
    syscall_read_ticks_to_ptr(&raw mut ticks)?;
    Ok(ticks)
}

/// `svc #0` 4 引数システムコール経由で MPU 境界検査付きのメモリコピーを要求する。
#[cfg(feature = "syscall")]
#[inline]
pub fn syscall_copy_checked(
    dst: *mut u8,
    src: *const u8,
    len: usize,
) -> Result<(), KernelError> {
    decode_syscall_result(issue_svcall_frame(SvcallFrame {
        id: SyscallNumber::CopyChecked as u32,
        arg0: dst as usize,
        arg1: src as usize,
        arg2: len,
    }))
}

/// 標準の最低優先度 Idle タスク関数（次の割り込みまで省電力待機を繰り返す）。
pub fn idle_task_entry<A: Arch>() -> ! {
    loop {
        A::wait_for_interrupt();
    }
}

/// 任意の CPU アーキテクチャ [`Arch`] 向けにバイト配列から初期タスクスタックフレームとカナリアペイントを構築する。
#[inline]
pub fn prepare_arch_task_stack<A: Arch>(
    stack_bytes: &mut [u8],
    entry: TaskEntryFn,
    guard_cushion_bytes: usize,
) -> Result<TaskStackInit, ArchError> {
    A::init_task_stack(
        stack_bytes,
        entry as *const () as usize,
        0,
        default_task_exit_trap as *const () as usize,
        guard_cushion_bytes,
    )
}

/// Cortex-M 実機向けの標準最低優先度 Idle タスク関数（`WFI` 省電力ループ）。
#[cfg(feature = "cortex-m")]
pub fn cortex_m_idle_task() -> ! {
    idle_task_entry::<CortexMArch>()
}

/// タスクエントリ関数 `entry` 用の Cortex-M 初期スタックフレームを構築する。
#[cfg(feature = "cortex-m")]
#[inline]
pub fn prepare_task_stack(
    stack_words: &mut [u32],
    entry: TaskEntryFn,
) -> Result<CortexMStackInit, ArchError> {
    init_cortex_m_stack(
        stack_words,
        entry as *const () as usize,
        0,
        default_task_exit_trap as *const () as u32,
    )
}

/// ARMv8-M `PSPLIM` 下限クッション付きの Cortex-M 初期タスクスタックフレームを構築する。
#[cfg(feature = "cortex-m")]
#[inline]
pub fn prepare_task_stack_with_cushion(
    stack_words: &mut [u32],
    entry: TaskEntryFn,
    psplim_cushion_bytes: usize,
) -> Result<CortexMStackInit, ArchError> {
    init_cortex_m_stack_with_cushion(
        stack_words,
        entry as *const () as usize,
        0,
        default_task_exit_trap as *const () as u32,
        psplim_cushion_bytes,
    )
}

/// PendSV で退避済みのタスクスタックポインタ（標準整数 16-word フレーム）から例外復帰 `PC`（index 14）を読み取る。
///
/// FPU 拡張フレームを含む可能性があるタスクには [`inspect_saved_task_pc_ext`] または [`KernelRuntime::saved_task_pc`] を使用する。
///
/// # Safety
/// `saved_psp` は `init_cortex_m_stack` または `pendsv_trampoline` が退避した有効な 16-word スタック領域を指していること。
#[cfg(feature = "cortex-m")]
#[inline]
pub unsafe fn inspect_saved_task_pc(saved_psp: usize) -> u32 {
    // SAFETY: 呼び出し元が標準整数退避フレームの妥当性を保証する。
    unsafe { inspect_saved_task_pc_ext(saved_psp, false) }
}

/// PendSV で退避済みのタスクスタックポインタから、FPU 拡張フレーム有無（`fpu_active`）を考慮して例外復帰 `PC` を読み取る。
///
/// - `fpu_active == false`: `[R4..R11 (8w)] + [R0..LR (6w), PC]` -> `offset = 14 words`
/// - `fpu_active == true`:  `[R4..R11 (8w)] + [S16..S31 (16w)] + [R0..LR (6w), PC]` -> `offset = 30 words`
///
/// # Safety
/// `saved_psp` は `fpu_active` に対応する有効な退避スタックフレームを指していること。
#[cfg(feature = "cortex-m")]
#[inline]
pub unsafe fn inspect_saved_task_pc_ext(saved_psp: usize, fpu_active: bool) -> u32 {
    if saved_psp != 0 && (saved_psp & 0x3) == 0 {
        let pc_offset = if fpu_active { 30 } else { 14 };
        // SAFETY: 呼び出し元が退避フレームの妥当性を保証している。
        unsafe { core::ptr::read_volatile((saved_psp as *const u32).add(pc_offset)) }
    } else {
        0
    }
}

/// Cortex-M の `CFSR` / `MMFAR` / `BFAR` スナップショットから正確な [`FaultKind`]・違反アドレス・発生 `PC` を分類する。
#[cfg(feature = "cortex-m")]
pub const fn classify_fault_snapshot(
    default_kind: FaultKind,
    snap: &FaultStatusSnapshot,
) -> (FaultKind, u32, u32) {
    if (snap.cfsr & cfsr_bits::UFSR_STKOF) != 0 {
        // ARMv8-M STKOF 発火時は PSP へのフレーム退避が抑止されるため、下限突破した PSP を fault_addr に記録する
        (FaultKind::StackOverflow, snap.current_psp as u32, 0)
    } else if (snap.cfsr & cfsr_bits::MMFSR_MASK) != 0 {
        let addr = if (snap.cfsr & cfsr_bits::MMFSR_MMARVALID) != 0 {
            snap.mmfar
        } else {
            0
        };
        (FaultKind::MpuAccessViolation, addr, snap.stacked_pc)
    } else if (snap.cfsr & cfsr_bits::BFSR_MASK) != 0 {
        let addr = if (snap.cfsr & cfsr_bits::BFSR_BFARVALID) != 0 {
            snap.bfar
        } else {
            0
        };
        (FaultKind::BusFault, addr, snap.stacked_pc)
    } else if (snap.cfsr & cfsr_bits::UFSR_MASK) != 0 {
        (FaultKind::UsageFault, 0, snap.stacked_pc)
    } else {
        (default_kind, 0, snap.stacked_pc)
    }
}

/// コンテキストスイッチ時に CPU へロードすべき次タスクのハードウェア実行情報。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DispatchedTask {
    pub id: TaskId,
    pub stack_ptr: usize,
    pub privilege: PrivilegeLevel,
    pub stack_limit: usize,
    #[cfg(feature = "fpu")]
    pub fpu_active: bool,
    #[cfg(feature = "mpu")]
    pub mpu_slots: Option<TaskMpuSlots>,
}

#[cfg(feature = "cortex-m")]
impl DispatchedTask {
    /// Cortex-M `PendSV` トランポリンへ返却する [`NextTaskContext`] に変換する。
    #[inline]
    pub const fn to_cortex_m_context(self) -> NextTaskContext {
        #[cfg(feature = "fpu")]
        let next_fpu_active = self.fpu_active;
        #[cfg(not(feature = "fpu"))]
        let next_fpu_active = false;

        #[cfg(feature = "mpu")]
        let next_mpu_slots = self.mpu_slots;
        #[cfg(not(feature = "mpu"))]
        let next_mpu_slots = None;

        NextTaskContext {
            next_psp: self.stack_ptr,
            next_control: self.privilege.cortex_m_control_bits(),
            next_psplim: self.stack_limit,
            next_fpu_active,
            next_mpu_slots,
        }
    }
}

/// `PendSV` コンテキストスイッチ実行時の判定結果。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PendSvOutcome {
    /// 次に実行するタスクが確定した（非特権タスクの退避スタック超過を封じ込めて次タスクへ移行した場合を含む）。
    Dispatched(DispatchedTask),
    /// 特権タスクがコンテキスト退避時に `stack_limit` 下限を突破したため緊急フェイルセーフが必要。
    FatalStackOverflow(CrashRecord),
    /// 実行可能なタスクが存在しない。
    NoRunnableTask,
}

impl PendSvOutcome {
    #[inline]
    pub const fn into_dispatched(self) -> Option<DispatchedTask> {
        match self {
            Self::Dispatched(d) => Some(d),
            Self::FatalStackOverflow(_) | Self::NoRunnableTask => None,
        }
    }
}

/// 非特権隔離タスクで発生し、カーネルが単一タスク単位で封じ込めたフォルト詳細通知。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ContainedFaultNotice {
    pub task_id: TaskId,
    pub kind: FaultKind,
    pub fault_addr: u32,
    pub fault_pc: u32,
    pub record: CrashRecord,
}

/// ハードウェアフォルトまたは Watchdog タイムアウトに対するカーネル統治結果。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FaultResolution {
    /// 非特権隔離タスクのみを `Faulted` に停止して封じ込め完了（他タスクは無停止継続）。
    Contained(ContainedFaultNotice),
    /// 特権タスクまたはカーネル層の致命的異常（フェイルセーフ実行＋システムリセットが必要）。
    Fatal(CrashRecord),
}

/// 割り込みマスクによる排他保護を提供するゼロアロケーション共有状態コンテナ。
///
/// Composition Root 内で複数タスクや ISR から共有するユースケース／Watchdog 等を
/// 生の `static mut` や手書き `UnsafeCell` なしで安全に保護する。
pub struct CriticalCell<A: Arch, T> {
    inner: UnsafeCell<T>,
    _arch: PhantomData<A>,
}

// SAFETY: 内部データへのアクセスはすべて `A::with_critical`（割り込みマスク）で直列化される。
unsafe impl<A: Arch, T: Send> Sync for CriticalCell<A, T> {}
unsafe impl<A: Arch, T: Send> Send for CriticalCell<A, T> {}

impl<A: Arch, T> CriticalCell<A, T> {
    pub const fn new(value: T) -> Self {
        Self {
            inner: UnsafeCell::new(value),
            _arch: PhantomData,
        }
    }

    /// クリティカルセクション内で内部状態への排他可変参照を取得してクロージャを実行する。
    #[inline]
    pub fn with<R>(&self, f: impl FnOnce(&mut T) -> R) -> R {
        A::with_critical(|| {
            // SAFETY: クリティカルセクション内で排他アクセスし、参照を外部へ漏らさない。
            let guard = unsafe { &mut *self.inner.get() };
            f(guard)
        })
    }
}

/// カーネルランタイムの障害隔離通知ストレージ抽象（通常構成は [`FaultInbox`]、特権専用構成は `()`）。
pub trait FaultStorage {
    /// 特権タスクのみを許可する構成か。
    const PRIVILEGED_ONLY: bool;
    /// 初期状態（空）。
    const EMPTY: Self;
    /// 保持している隔離通知を初期化する。
    fn clear(&mut self);
    /// 累積の隔離封じ込め件数を返す。
    fn contained_fault_total(&self) -> u32;
}

/// 通常構成の隔離通知を保持する。特権限定ハンドルはこの領域を確保しない。
pub struct FaultInbox<const N: usize> {
    pending: FixedChannel<ContainedFaultNotice, N>,
    count: u32,
}

impl<const N: usize> FaultStorage for FaultInbox<N> {
    const PRIVILEGED_ONLY: bool = false;
    const EMPTY: Self = Self {
        pending: FixedChannel::new(),
        count: 0,
    };

    #[inline]
    fn clear(&mut self) {
        self.pending = FixedChannel::new();
        self.count = 0;
    }

    #[inline]
    fn contained_fault_total(&self) -> u32 {
        self.count
    }
}

impl FaultStorage for () {
    const PRIVILEGED_ONLY: bool = true;
    const EMPTY: Self = ();

    #[inline]
    fn clear(&mut self) {}

    #[inline]
    fn contained_fault_total(&self) -> u32 {
        0
    }
}

/// スケジューラ・非同期タイマ・現在実行中タスク・`PSPLIM` 境界・FPU 状態・タスク別動的 MPU・システムコール境界検査を統合管理するランタイムエンジン。
pub struct KernelRuntime<
    const MAX_TASKS: usize,
    const MAX_TIMERS: usize = DEFAULT_MAX_TIMERS,
    F = FaultInbox<MAX_TASKS>,
> {
    scheduler: Scheduler<MAX_TASKS>,
    timers: TimerTable<MAX_TIMERS>,
    active_on_cpu: Option<TaskId>,
    idle_task: Option<TaskId>,
    faults: F,
    tickless_suppressed_ticks: u64,
    tickless_sleep_entries: u32,
    #[cfg(feature = "mpu")]
    common_mpu_slots: TaskMpuSlots,
    #[cfg(feature = "mpu")]
    mpu_partition_active: bool,
    #[cfg(feature = "syscall")]
    ipc_endpoints: [Option<&'static dyn KernelIpcEndpoint>; DEFAULT_MAX_IPC_ENDPOINTS],
}

impl<const MAX_TASKS: usize, const MAX_TIMERS: usize> Default
    for KernelRuntime<MAX_TASKS, MAX_TIMERS>
{
    fn default() -> Self {
        Self::new()
    }
}

impl<const MAX_TASKS: usize, const MAX_TIMERS: usize, F: FaultStorage>
    KernelRuntime<MAX_TASKS, MAX_TIMERS, F>
{
    const fn with_faults(faults: F) -> Self {
        Self {
            scheduler: Scheduler::new(),
            timers: TimerTable::new(),
            active_on_cpu: None,
            idle_task: None,
            faults,
            tickless_suppressed_ticks: 0,
            tickless_sleep_entries: 0,
            #[cfg(feature = "mpu")]
            common_mpu_slots: TaskMpuSlots::empty(),
            #[cfg(feature = "mpu")]
            mpu_partition_active: false,
            #[cfg(feature = "syscall")]
            ipc_endpoints: [None; DEFAULT_MAX_IPC_ENDPOINTS],
        }
    }

    /// ランタイム状態を初期状態へリセットする（ホスト単体テストでの再初期化用）。
    pub fn reset(&mut self) {
        self.scheduler = Scheduler::new();
        self.timers = TimerTable::new();
        self.active_on_cpu = None;
        self.idle_task = None;
        self.faults.clear();
        self.tickless_suppressed_ticks = 0;
        self.tickless_sleep_entries = 0;
        #[cfg(feature = "mpu")]
        {
            self.common_mpu_slots = TaskMpuSlots::empty();
            self.mpu_partition_active = false;
        }
        #[cfg(feature = "syscall")]
        {
            self.ipc_endpoints = [None; DEFAULT_MAX_IPC_ENDPOINTS];
        }
    }

    #[inline]
    pub const fn now_ticks(&self) -> u64 {
        self.scheduler.now_ticks()
    }

    #[inline]
    pub const fn active_task(&self) -> Option<TaskId> {
        self.active_on_cpu
    }

    #[inline]
    pub const fn idle_task(&self) -> Option<TaskId> {
        self.idle_task
    }

    #[inline]
    pub const fn scheduler(&self) -> &Scheduler<MAX_TASKS> {
        &self.scheduler
    }

    #[inline]
    pub fn scheduler_mut(&mut self) -> &mut Scheduler<MAX_TASKS> {
        &mut self.scheduler
    }

    #[inline]
    pub const fn timers(&self) -> &TimerTable<MAX_TIMERS> {
        &self.timers
    }

    #[inline]
    pub fn timers_mut(&mut self) -> &mut TimerTable<MAX_TIMERS> {
        &mut self.timers
    }

    /// Tickless Idle 省電力制御用：スレッドスリープおよび非同期タイマ（[`TimerTable`]）の双方を統合し、
    /// 次にシステムが起床すべき最短残り tick 数を返す。
    pub fn next_wake_ticks(&self) -> Option<u64> {
        let sched_rem = self.scheduler.next_wake_ticks(self.idle_task);
        let timer_rem = self
            .timers
            .next_due_tick()
            .map(|due| due.saturating_sub(self.scheduler.now_ticks()));
        match (sched_rem, timer_rem) {
            (Some(a), Some(b)) => Some(if a <= b { a } else { b }),
            (Some(a), None) => Some(a),
            (None, Some(b)) => Some(b),
            (None, None) => None,
        }
    }

    /// Tickless Idle で抑制された経過ティック統計を記録する。
    #[inline]
    pub fn record_tickless_sleep(&mut self, suppressed_ticks: u64) {
        if suppressed_ticks > 0 {
            self.tickless_suppressed_ticks = self
                .tickless_suppressed_ticks
                .saturating_add(suppressed_ticks);
            self.tickless_sleep_entries = self.tickless_sleep_entries.saturating_add(1);
        }
    }

    /// 全登録タスクのスタック・ハイウォーターマーク、ディスパッチ回数、優先度状態、および
    /// システム全体の CPU 稼働率／Tickless 省電力サマリを一括収集する（ヒープ 0 バイト・1B 整列互換）。
    pub fn collect_diagnostics(
        &self,
        out_tasks: &mut [Option<TaskDiagSnapshot>; MAX_TASKS],
    ) -> (KernelDiagSummary, usize) {
        self.collect_diagnostics_inner(out_tasks, |limit, top| {
            // SAFETY: 呼び出し元のペイント済み有効タスクスタック範囲をバイト単位で走査する。
            unsafe { scan_painted_stack_peak_used_bytes(limit, top) }
        })
    }

    /// 指定した CPU アーキテクチャ [`Arch`] の高速カナリア走査を用いて診断サマリを一括収集する。
    pub fn collect_diagnostics_with<A: Arch>(
        &self,
        out_tasks: &mut [Option<TaskDiagSnapshot>; MAX_TASKS],
    ) -> (KernelDiagSummary, usize) {
        self.collect_diagnostics_inner(out_tasks, |limit, top| {
            // SAFETY: `prepare_task_stack*` / `prepare_arch_task_stack` でペイント済みの有効スタック範囲を走査する。
            unsafe { A::scan_stack_peak_used(limit, top) }
        })
    }

    fn task_snapshot(
        &self,
        tcb: &crate::TaskControlBlock,
        scan_stack: impl Fn(usize, usize) -> usize,
    ) -> TaskDiagSnapshot {
        let capacity = if tcb.stack_limit != 0 && tcb.stack_top > tcb.stack_limit {
            (tcb.stack_top - tcb.stack_limit) as u32
        } else {
            0
        };
        let current_used = if tcb.stack_ptr != 0 && tcb.stack_top >= tcb.stack_ptr {
            (tcb.stack_top - tcb.stack_ptr) as u32
        } else {
            0
        };
        let psp_peak = if tcb.min_stack_ptr != 0 && tcb.stack_top >= tcb.min_stack_ptr {
            (tcb.stack_top - tcb.min_stack_ptr) as u32
        } else {
            current_used
        };
        let canary_peak = if tcb.stack_painted && capacity > 0 {
            scan_stack(tcb.stack_limit, tcb.stack_top) as u32
        } else {
            0
        };
        let peak_used = if canary_peak >= psp_peak {
            canary_peak
        } else {
            psp_peak
        };

        #[cfg(feature = "mpu")]
        let has_mpu_isolation = tcb.mpu_slots.is_some()
            || (tcb.privilege == PrivilegeLevel::Unprivileged && self.mpu_partition_active);
        #[cfg(not(feature = "mpu"))]
        let has_mpu_isolation = false;

        TaskDiagSnapshot {
            id: tcb.id,
            base_priority: tcb.base_priority,
            effective_priority: tcb.priority,
            privilege: tcb.privilege,
            has_mpu_isolation,
            is_idle: Some(tcb.id) == self.idle_task,
            state: tcb.state,
            dispatch_count: tcb.dispatch_count,
            run_ticks: tcb.run_ticks,
            stack_capacity_bytes: capacity,
            stack_current_bytes: current_used,
            stack_peak_bytes: peak_used,
        }
    }

    fn collect_diagnostics_inner(
        &self,
        out_tasks: &mut [Option<TaskDiagSnapshot>],
        scan_stack: impl Fn(usize, usize) -> usize,
    ) -> (KernelDiagSummary, usize) {
        out_tasks.fill(None);
        let mut count = 0usize;
        let mut faulted_count = 0u8;
        let mut busy_ticks = 0u64;
        let mut idle_ticks = 0u64;

        for tcb in self.scheduler.tasks.iter().flatten() {
            let is_idle = Some(tcb.id) == self.idle_task;
            if matches!(tcb.state, TaskState::Faulted(_)) {
                faulted_count = faulted_count.saturating_add(1);
            }
            if is_idle {
                idle_ticks = idle_ticks.saturating_add(tcb.run_ticks as u64);
            } else {
                busy_ticks = busy_ticks.saturating_add(tcb.run_ticks as u64);
            }

            // 集計だけを要求された場合はスタックを走査しない。
            if let Some(dst) = out_tasks.get_mut(count) {
                *dst = Some(self.task_snapshot(tcb, &scan_stack));
            }
            count += 1;
        }

        let total_accounted = busy_ticks.saturating_add(idle_ticks);
        let cpu_busy_permille = if total_accounted > 0 {
            let pm = (busy_ticks.saturating_mul(1_000)) / total_accounted;
            if pm > 1_000 { 1_000 } else { pm as u16 }
        } else {
            0
        };

        let summary = KernelDiagSummary {
            uptime_ticks: self.scheduler.now_ticks(),
            task_count: count as u8,
            faulted_task_count: faulted_count,
            contained_fault_total: self.faults.contained_fault_total(),
            active_timers: self.timers.len() as u8,
            busy_ticks,
            idle_ticks,
            cpu_busy_permille,
            tickless_suppressed_ticks: self.tickless_suppressed_ticks,
            tickless_sleep_entries: self.tickless_sleep_entries,
        };
        (summary, count)
    }

    /// 初期構築済みスタック（[`TaskStackInit`] または `CortexMStackInit`）を持つタスクを登録する。
    pub fn spawn_task(
        &mut self,
        priority: Priority,
        privilege: PrivilegeLevel,
        stack: impl Into<TaskStackInit>,
    ) -> Result<TaskId, KernelError> {
        if F::PRIVILEGED_ONLY && privilege != PrivilegeLevel::Privileged {
            return Err(KernelError::MemoryAccessDenied);
        }
        let stack = stack.into();
        let id = self
            .scheduler
            .spawn_task_with_stack(priority, privilege, stack)?;
        let _ = self.scheduler.mark_task_stack_painted(id, stack.is_painted());
        Ok(id)
    }

    /// 全タスク待機時のフォールバックとなる最低優先度（`Priority(255)`・特権）Idle タスクを登録する。
    pub fn spawn_idle_task(
        &mut self,
        stack: impl Into<TaskStackInit>,
    ) -> Result<TaskId, KernelError> {
        let id = self.spawn_task(Priority(u8::MAX), PrivilegeLevel::Privileged, stack)?;
        self.idle_task = Some(id);
        Ok(id)
    }

    /// 指定した `elapsed_ticks` 分だけ時刻を進め、タスク起床判定と期限到来済み非同期タイマの [`Waker`] 回収を行う。
    pub fn advance_ticks_and_collect_timers(
        &mut self,
        elapsed_ticks: u64,
        expired_out: &mut [Option<Waker>; MAX_TIMERS],
    ) -> (PreemptDecision, usize) {
        let decision = self.scheduler.advance_ticks(elapsed_ticks);
        let expired_count = self
            .timers
            .collect_expired(self.scheduler.now_ticks(), expired_out);
        (decision, expired_count)
    }

    /// 下限違反時は退避値を TCB に書き込まず、処置を呼出側へ委ねる。
    fn save_previous(&mut self, saved_psp: usize, saved_fpu_active: bool) -> Option<TaskId> {
        if saved_psp != 0
            && let Some(prev_id) = self.active_on_cpu
            && let Some(prev_tcb) = self.scheduler.task(prev_id)
            && !matches!(prev_tcb.state, TaskState::Faulted(_))
        {
            if prev_tcb.stack_limit != 0 {
                if saved_psp < prev_tcb.stack_limit {
                    return Some(prev_id);
                }
                if prev_tcb.stack_painted
                    && prev_tcb.stack_top > prev_tcb.stack_limit
                    // SAFETY: `stack_painted == true` は `init_task_stack` 等で実メモリ上の
                    // `[stack_limit..stack_top)` が `STACK_PAINT_CANARY_BYTE` でペイント済みであることを保証する。
                    && unsafe { core::ptr::read_volatile(prev_tcb.stack_limit as *const u8) }
                        != sunshow_arch::STACK_PAINT_CANARY_BYTE
                {
                    return Some(prev_id);
                }
            }
            let _ = self
                .scheduler
                .save_task_context(prev_id, saved_psp, saved_fpu_active);
        }
        None
    }

    fn dispatch(&mut self) -> Option<DispatchedTask> {
        let next_id = self.scheduler.select_next().or(self.idle_task)?;
        let tcb = self.scheduler.task(next_id)?;
        if matches!(tcb.state, TaskState::Faulted(_)) {
            return None;
        }

        #[cfg(feature = "mpu")]
        let mpu_slots = match tcb.privilege {
            PrivilegeLevel::Privileged => None,
            PrivilegeLevel::Unprivileged => {
                if let Some(slots) = tcb.mpu_slots {
                    Some(slots)
                } else if self.mpu_partition_active {
                    Some(TaskMpuSlots::empty())
                } else {
                    None
                }
            }
        };

        self.active_on_cpu = Some(next_id);
        Some(DispatchedTask {
            id: next_id,
            stack_ptr: tcb.stack_ptr,
            privilege: tcb.privilege,
            stack_limit: tcb.stack_limit,
            #[cfg(feature = "fpu")]
            fpu_active: tcb.fpu_active,
            #[cfg(feature = "mpu")]
            mpu_slots,
        })
    }
}

impl<const MAX_TASKS: usize, const MAX_TIMERS: usize> KernelRuntime<MAX_TASKS, MAX_TIMERS> {
    pub const fn new() -> Self {
        Self::with_faults(FaultInbox {
            pending: FixedChannel::new(),
            count: 0,
        })
    }

    #[inline]
    pub const fn contained_fault_count(&self) -> u32 {
        self.faults.count
    }

    /// パーティション型動的 MPU モードを有効化し、全非特権タスク共通の静的リージョンスロット（Region `0..=3`）を登録する。
    #[cfg(feature = "mpu")]
    pub fn configure_mpu_partition(&mut self, common_slots: TaskMpuSlots) {
        self.common_mpu_slots = common_slots;
        self.mpu_partition_active = true;
    }

    /// 単一プロファイル MPU 利用時などに、非特権タスクの `SVC` ポインタ境界検査基準となる共通スロットを登録する。
    #[cfg(feature = "mpu")]
    pub fn set_shared_mpu_whitelist(&mut self, slots: TaskMpuSlots) {
        self.common_mpu_slots = slots;
    }

    /// タスク固有の動的 PMSAv8 MPU リージョン群（最大 4 領域：専用スタックアリーナ・専用 MMIO 等）を伴う
    /// 非特権隔離タスクを検証・登録する。
    ///
    /// 登録時に以下を静的/構成時検証し、不整合があれば起動前に [`KernelError::InvalidMpuConfig`] で拒否する：
    /// 1. 32B アライメント・W^X（書き込み可能かつ実行可能の禁止）・タスク内リージョン重複なし
    /// 2. 共通 MPU リージョン（`common_mpu_slots`）とのアドレス重複なし（PMSAv8 Overlap Fault 防止）
    /// 3. タスク自身の初期スタック領域（`stack_limit .. stack_top`）が RW 許可リージョン内に完全に収まっていること
    #[cfg(feature = "mpu")]
    pub fn spawn_isolated_task(
        &mut self,
        priority: Priority,
        stack: impl Into<TaskStackInit>,
        task_regions: &[Armv8mIsolationRegion],
    ) -> Result<TaskId, KernelError> {
        let stack = stack.into();
        let slots = TaskMpuSlots::from_regions(task_regions)
            .map_err(|_| KernelError::InvalidMpuConfig)?;
        if self.mpu_partition_active && slots.overlaps_with(&self.common_mpu_slots) {
            return Err(KernelError::InvalidMpuConfig);
        }
        // 初期フレームおよび stack_limit までのスタック領域が RW 許可されていることを事前検証
        if stack.stack_top < stack.initial_sp {
            return Err(KernelError::InvalidMpuConfig);
        }
        let check_base = if stack.stack_limit != 0 && stack.stack_limit <= stack.initial_sp {
            stack.stack_limit
        } else {
            stack.initial_sp
        };
        let check_len = stack.stack_top - check_base;
        if !slots.allows_access(check_base, check_len, true, false) {
            return Err(KernelError::InvalidMpuConfig);
        }

        let id = self.scheduler.spawn_task_with_stack_and_mpu(
            priority,
            PrivilegeLevel::Unprivileged,
            stack,
            Some(slots),
        )?;
        let _ = self.scheduler.mark_task_stack_painted(id, stack.is_painted());
        Ok(id)
    }

    /// サスペンド中（非実行中）タスクの退避スタックから、FPU 拡張フレーム有無を自動判別して例外復帰 `PC` を取得する。
    ///
    /// # Safety
    /// 対象タスク `id` が現在 CPU 上で実行中でなく、有効な退避スタックポインタを保持していること。
    #[cfg(feature = "cortex-m")]
    #[inline]
    pub unsafe fn saved_task_pc(&self, id: TaskId) -> u32 {
        if let Some(tcb) = self.scheduler.task(id) {
            // SAFETY: 呼び出し元がサスペンド状態の退避スタック妥当性を保証し、fpu_active で正確にオフセットを選択する。
            unsafe { inspect_saved_task_pc_ext(tcb.stack_ptr, tcb.is_fpu_active()) }
        } else {
            0
        }
    }

    /// 指定タスクがシステムコール引数として渡したメモリ範囲 `(addr, len, writable)` へのアクセス権を検証する
    /// （Confused Deputy 攻撃の遮断）。
    pub fn validate_task_buffer(
        &self,
        task_id: TaskId,
        addr: usize,
        len: usize,
        writable: bool,
    ) -> Result<(), KernelError> {
        let tcb = self
            .scheduler
            .task(task_id)
            .ok_or(KernelError::InvalidTaskId)?;
        if len == 0 {
            return Ok(());
        }
        if addr == 0 || addr.checked_add(len - 1).is_none() {
            return Err(KernelError::MemoryAccessDenied);
        }

        match tcb.privilege {
            PrivilegeLevel::Privileged => Ok(()),
            PrivilegeLevel::Unprivileged => {
                #[cfg(feature = "mpu")]
                {
                    if let Some(ref slots) = tcb.mpu_slots {
                        if slots.allows_access(addr, len, writable, false) {
                            return Ok(());
                        }
                        if !writable && self.common_mpu_slots.allows_access(addr, len, false, false)
                        {
                            return Ok(());
                        }
                        Err(KernelError::MemoryAccessDenied)
                    } else if self.mpu_partition_active {
                        // パーティション MPU 有効時に専用スロット未割当の非特権タスクは共通 RO 領域の読み取りのみ許可
                        if !writable && self.common_mpu_slots.allows_access(addr, len, false, false)
                        {
                            Ok(())
                        } else {
                            Err(KernelError::MemoryAccessDenied)
                        }
                    } else if !self.common_mpu_slots.is_empty() {
                        // 単一静的 MPU ホワイトリスト登録時
                        if self.common_mpu_slots.allows_access(addr, len, writable, false) {
                            Ok(())
                        } else {
                            Err(KernelError::MemoryAccessDenied)
                        }
                    } else {
                        Ok(())
                    }
                }
                #[cfg(not(feature = "mpu"))]
                {
                    let _ = writable;
                    Ok(())
                }
            }
        }
    }

    /// 非特権タスクの `SVCall` ハードウェア例外フレーム（`psp .. psp + 32`）自体が正当なスタック／MPU RW 領域内にあるか検証する。
    #[cfg(feature = "cortex-m")]
    pub fn validate_caller_psp_frame(&self, psp: usize) -> Result<(), KernelError> {
        if (psp & 0x3) != 0 {
            return Err(KernelError::MemoryAccessDenied);
        }
        let caller = self.active_on_cpu.ok_or(KernelError::InvalidTaskId)?;
        let tcb = self
            .scheduler
            .task(caller)
            .ok_or(KernelError::InvalidTaskId)?;
        let end = psp
            .checked_add(CORTEX_M_EXCEPTION_FRAME_BYTES)
            .ok_or(KernelError::MemoryAccessDenied)?;
        if tcb.stack_limit != 0 && psp < tcb.stack_limit {
            return Err(KernelError::MemoryAccessDenied);
        }
        if tcb.stack_top != 0 && end > tcb.stack_top {
            return Err(KernelError::MemoryAccessDenied);
        }
        self.validate_task_buffer(caller, psp, CORTEX_M_EXCEPTION_FRAME_BYTES, true)
    }

    /// フォルトハンドラ等から現在実行中タスクの `PSP` 例外フレーム（`[PSP .. PSP + 32)`）を安全に読み取れるか判定する。
    #[cfg(feature = "cortex-m")]
    #[inline]
    pub fn is_valid_exception_psp_frame(&self, psp: usize) -> bool {
        self.validate_caller_psp_frame(psp).is_ok()
    }

    /// システムタイマ割り込み（`SysTick`）で 1 tick 進め、プリエンプション要否を返す。
    ///
    /// 非同期タイマ（[`DelayFuture`]）の起床も一括処理する場合は [`KernelCell::on_tick`] /
    /// [`KernelCell::advance_ticks`] または [`Self::advance_ticks_and_collect_timers`] を使用する。
    #[inline]
    pub fn on_tick(&mut self) -> PreemptDecision {
        self.scheduler.on_tick()
    }

    /// アーキテクチャ中立のコンテキストスイッチハンドラ（AVR / RISC-V / Cortex-M 共通）。
    #[inline]
    pub fn on_context_switch(&mut self, saved_sp: usize) -> PendSvOutcome {
        self.on_pendsv_ext(saved_sp, false)
    }

    /// `PendSV` コンテキストスイッチハンドラ（整数フレーム互換ラッパー）。
    pub fn on_pendsv(&mut self, saved_psp: usize) -> Option<DispatchedTask> {
        self.on_pendsv_ext(saved_psp, false).into_dispatched()
    }

    /// `PendSV` コンテキストスイッチハンドラの中核処理（Lazy FPU 状態・退避後スタック下限監視・動的 MPU スロット切替統合）：
    ///
    /// 1. 中断された旧タスクの `saved_psp` が `stack_limit` を割り込んでいれば即座に `StackOverflow` として封じ込め／フェイルセーフ通知
    /// 2. 健全なら `saved_psp` と `saved_fpu_active` を TCB に保存
    /// 3. 次実行タスクを選択し、非特権タスクへの遷移時のみ動的 MPU スロットを添付（特権タスクへは切替コストゼロ）
    pub fn on_pendsv_ext(&mut self, saved_psp: usize, saved_fpu_active: bool) -> PendSvOutcome {
        if let Some(prev_id) = self.save_previous(saved_psp, saved_fpu_active) {
            match self.report_task_fault(
                prev_id,
                FaultKind::StackOverflow,
                saved_psp as u32,
                0,
            ) {
                Ok(FaultResolution::Contained(_)) => {
                    // 非特権タスクのスタック下限超過はその場で隔離停止し、次の健全タスクへスイッチ継続
                }
                Ok(FaultResolution::Fatal(rec)) => {
                    return PendSvOutcome::FatalStackOverflow(rec);
                }
                Err(_) => {
                    return PendSvOutcome::FatalStackOverflow(CrashRecord::new(
                        prev_id,
                        FaultKind::StackOverflow,
                        0,
                    ));
                }
            }
        }
        match self.dispatch() {
            Some(task) => PendSvOutcome::Dispatched(task),
            None => PendSvOutcome::NoRunnableTask,
        }
    }

    /// `SVCall` 例外経由で要求されたシステムコール（2引数互換）を現在実行中タスクに対して処理する。
    #[cfg(feature = "syscall")]
    pub fn handle_svcall(
        &mut self,
        syscall_id: u32,
        arg0: u32,
    ) -> Result<PreemptDecision, KernelError> {
        self.handle_svcall_frame(SvcallFrame {
            id: syscall_id,
            arg0: arg0 as usize,
            arg1: 0,
            arg2: 0,
        })
    }

    /// 静的 [`KernelIpcEndpoint`]（[`AsyncChannel`] / [`AsyncSignal`]）を登録し、非特権タスクへ配布可能な [`IpcHandle`] を返す。
    /// 同一オブジェクトが既に登録済みの場合は既存ハンドルを冪等に返す。
    #[cfg(feature = "syscall")]
    pub fn register_ipc_endpoint(
        &mut self,
        endpoint: &'static dyn KernelIpcEndpoint,
    ) -> Result<IpcHandle, KernelError> {
        let target_data = (endpoint as *const dyn KernelIpcEndpoint) as *const ();
        for (idx, slot) in self.ipc_endpoints.iter().enumerate() {
            if let Some(existing) = slot {
                let existing_data = (*existing as *const dyn KernelIpcEndpoint) as *const ();
                if core::ptr::eq(existing_data, target_data) {
                    return Ok(IpcHandle(idx as u8));
                }
            }
        }
        for (idx, slot) in self.ipc_endpoints.iter_mut().enumerate() {
            if slot.is_none() {
                *slot = Some(endpoint);
                return Ok(IpcHandle(idx as u8));
            }
        }
        Err(KernelError::PoolExhausted)
    }

    /// `SVCall` 例外経由で要求された 4 引数システムコールをポインタ境界検査付きで処理する。
    #[cfg(feature = "syscall")]
    pub fn handle_svcall_frame(
        &mut self,
        frame: SvcallFrame,
    ) -> Result<PreemptDecision, KernelError> {
        let (res, waker) = self.handle_svcall_frame_with_waker(frame, |_| noop_syscall_waker());
        if let Some(w) = waker {
            w.wake();
        }
        res
    }

    /// カーネル側で信頼済みタスク起床 [`Waker`] ファクトリを注入して 4 引数 `SVCall` を処理し、
    /// クリティカルセクション外で実行すべき相手側起床 `Waker` を分離返却する。
    #[cfg(feature = "syscall")]
    pub fn handle_svcall_frame_with_waker(
        &mut self,
        frame: SvcallFrame,
        waker_for_task: impl Fn(TaskId) -> Waker,
    ) -> (Result<PreemptDecision, KernelError>, Option<Waker>) {
        let Some(caller) = self.active_on_cpu else {
            return (Err(KernelError::InvalidTaskId), None);
        };
        let Some(cmd) = SyscallNumber::from_raw(frame.id) else {
            return (Err(KernelError::InvalidSyscall), None);
        };

        match cmd {
            SyscallNumber::SleepTicks => (
                self.scheduler
                    .sleep_task(caller, frame.arg0 as u64)
                    .map(|()| PreemptDecision::ContextSwitchNeeded),
                None,
            ),
            SyscallNumber::YieldNow => (Ok(PreemptDecision::ContextSwitchNeeded), None),
            SyscallNumber::BlockCurrent => (
                self.scheduler
                    .block_task(caller)
                    .map(|()| PreemptDecision::ContextSwitchNeeded),
                None,
            ),
            SyscallNumber::ReadNowTicks => {
                let out_addr = frame.arg0;
                if (out_addr & 0x3) != 0 {
                    return (Err(KernelError::MemoryAccessDenied), None);
                }
                if let Err(e) =
                    self.validate_task_buffer(caller, out_addr, core::mem::size_of::<u64>(), true)
                {
                    return (Err(e), None);
                }
                let ticks = self.scheduler.now_ticks();
                // SAFETY: 呼び出し元タスクの RW 許可領域内かつ 4 バイト整列を確認済み。write_unaligned で ARMv6-M とも完全互換。
                unsafe {
                    core::ptr::write_unaligned(out_addr as *mut u64, ticks);
                }
                (Ok(PreemptDecision::KeepRunning), None)
            }
            SyscallNumber::CopyChecked => {
                let dst_addr = frame.arg0;
                let src_addr = frame.arg1;
                let len = frame.arg2;
                if let Err(e) = self.validate_task_buffer(caller, src_addr, len, false) {
                    return (Err(e), None);
                }
                if let Err(e) = self.validate_task_buffer(caller, dst_addr, len, true) {
                    return (Err(e), None);
                }
                if len > 0 {
                    // SAFETY: src (RO以上) と dst (RW) の双方が呼び出し元タスクの許可メモリ範囲内であることを検証済み。
                    unsafe {
                        core::ptr::copy(src_addr as *const u8, dst_addr as *mut u8, len);
                    }
                }
                (Ok(PreemptDecision::KeepRunning), None)
            }
            SyscallNumber::WaitNotification => {
                let flag_addr = frame.arg0;
                let already_signaled = if flag_addr != 0 {
                    if let Err(e) = self.validate_task_buffer(
                        caller,
                        flag_addr,
                        core::mem::size_of::<PortableAtomicBool>(),
                        false,
                    ) {
                        return (Err(e), None);
                    }
                    // SAFETY: 呼び出し元タスクの読み取り許可領域内の 1 バイト整列 `PortableAtomicBool`（`AtomicBool` と透過互換）であることを確認済み。
                    let flag = unsafe { &*(flag_addr as *const PortableAtomicBool) };
                    flag.load(Ordering::Acquire)
                } else {
                    false
                };
                let timeout = if frame.arg2 != 0 {
                    Some(frame.arg1 as u64)
                } else {
                    None
                };
                (
                    self.scheduler
                        .consume_or_wait_ipc_notification(caller, already_signaled, timeout),
                    None,
                )
            }
            SyscallNumber::TimerCtl => {
                if frame.arg0 == TimerSubOp::Cancel as usize {
                    let tok = frame.arg1 as u32;
                    if tok != 0 {
                        let _ = self.timers.cancel(tok);
                    }
                    return (Ok(PreemptDecision::KeepRunning), None);
                }
                if frame.arg0 != TimerSubOp::PollOrArm as usize {
                    return (Err(KernelError::InvalidSyscall), None);
                }
                let req_addr = frame.arg1;
                if (req_addr & 0x3) != 0 {
                    return (Err(KernelError::MemoryAccessDenied), None);
                }
                if let Err(e) = self.validate_task_buffer(
                    caller,
                    req_addr,
                    core::mem::size_of::<SyscallTimerReq>(),
                    true,
                ) {
                    return (Err(e), None);
                }
                // SAFETY: 呼び出し元タスクの RW 許可領域内かつ 4 バイト整列を確認済み。
                let mut req = unsafe { core::ptr::read_unaligned(req_addr as *const SyscallTimerReq) };
                let now = self.scheduler.now_ticks();
                if req.is_absolute == 0 {
                    req.duration_or_deadline = now.saturating_add(req.duration_or_deadline);
                    req.is_absolute = 1;
                }
                if now >= req.duration_or_deadline {
                    if req.token != 0 {
                        let _ = self.timers.cancel(req.token);
                        req.token = 0;
                    }
                    unsafe {
                        core::ptr::write_unaligned(req_addr as *mut SyscallTimerReq, req);
                    }
                    (Ok(PreemptDecision::KeepRunning), None)
                } else {
                    let mut opt_tok = if req.token == 0 {
                        None
                    } else {
                        Some(req.token)
                    };
                    let caller_waker = waker_for_task(caller);
                    let evicted = self.timers.register_or_update(
                        now,
                        &mut opt_tok,
                        req.duration_or_deadline,
                        &caller_waker,
                    );
                    req.token = opt_tok.unwrap_or(0);
                    unsafe {
                        core::ptr::write_unaligned(req_addr as *mut SyscallTimerReq, req);
                    }
                    (Err(KernelError::WouldBlock), evicted)
                }
            }
            SyscallNumber::IpcOp => {
                let (handle_idx, Some(op), item_size) = unpack_ipc_arg0(frame.arg0) else {
                    return (Err(KernelError::InvalidSyscall), None);
                };
                let Some(Some(ep)) = self.ipc_endpoints.get(handle_idx) else {
                    return (Err(KernelError::InvalidPoolSlot), None);
                };

                match op {
                    IpcSubOp::CancelSend => {
                        let baton = ep.cancel_send_wait(frame.arg1 as u32);
                        (Ok(PreemptDecision::KeepRunning), baton)
                    }
                    IpcSubOp::CancelRecv => {
                        let baton = ep.cancel_recv_wait(frame.arg1 as u32);
                        (Ok(PreemptDecision::KeepRunning), baton)
                    }
                    IpcSubOp::TrySend | IpcSubOp::PollSend => {
                        if item_size != ep.item_size() {
                            return (Err(KernelError::InvalidSyscall), None);
                        }
                        if item_size > 0
                            && let Err(e) =
                                self.validate_task_buffer(caller, frame.arg1, item_size, false)
                        {
                            return (Err(e), None);
                        }
                        if op == IpcSubOp::TrySend {
                            // SAFETY: src_ptr (frame.arg1) の読み取り権限とサイズ一致を検証済み。
                            let (res, waker) =
                                unsafe { ep.try_send_erased(frame.arg1 as *const u8, None) };
                            (res.map(|()| PreemptDecision::KeepRunning), waker)
                        } else {
                            let tok_addr = frame.arg2;
                            if (tok_addr & 0x3) != 0 {
                                return (Err(KernelError::MemoryAccessDenied), None);
                            }
                            if let Err(e) = self.validate_task_buffer(
                                caller,
                                tok_addr,
                                core::mem::size_of::<u32>(),
                                true,
                            ) {
                                return (Err(e), None);
                            }
                            // SAFETY: tok_addr は検証済み 4 バイト整列 RW 領域。
                            let raw_tok = unsafe { core::ptr::read_volatile(tok_addr as *const u32) };
                            let mut opt_tok = if raw_tok == 0 { None } else { Some(raw_tok) };
                            let prio = self
                                .scheduler
                                .task(caller)
                                .map(|t| t.priority)
                                .unwrap_or(Priority(128));
                            let caller_waker = waker_for_task(caller);
                            let (res, waker) = unsafe {
                                ep.try_send_erased(
                                    frame.arg1 as *const u8,
                                    Some((&mut opt_tok, prio, &caller_waker)),
                                )
                            };
                            unsafe {
                                core::ptr::write_volatile(
                                    tok_addr as *mut u32,
                                    opt_tok.unwrap_or(0),
                                );
                            }
                            (res.map(|()| PreemptDecision::KeepRunning), waker)
                        }
                    }
                    IpcSubOp::TryRecv | IpcSubOp::PollRecv => {
                        if item_size != ep.item_size() {
                            return (Err(KernelError::InvalidSyscall), None);
                        }
                        if item_size > 0
                            && let Err(e) =
                                self.validate_task_buffer(caller, frame.arg1, item_size, true)
                        {
                            return (Err(e), None);
                        }
                        if op == IpcSubOp::TryRecv {
                            // SAFETY: dst_ptr (frame.arg1) の RW 書き込み権限とサイズ一致を検証済み。
                            let (res, waker) =
                                unsafe { ep.try_recv_erased(frame.arg1 as *mut u8, None) };
                            (res.map(|()| PreemptDecision::KeepRunning), waker)
                        } else {
                            let tok_addr = frame.arg2;
                            if (tok_addr & 0x3) != 0 {
                                return (Err(KernelError::MemoryAccessDenied), None);
                            }
                            if let Err(e) = self.validate_task_buffer(
                                caller,
                                tok_addr,
                                core::mem::size_of::<u32>(),
                                true,
                            ) {
                                return (Err(e), None);
                            }
                            // SAFETY: tok_addr は検証済み 4 バイト整列 RW 領域。
                            let raw_tok = unsafe { core::ptr::read_volatile(tok_addr as *const u32) };
                            let mut opt_tok = if raw_tok == 0 { None } else { Some(raw_tok) };
                            let prio = self
                                .scheduler
                                .task(caller)
                                .map(|t| t.priority)
                                .unwrap_or(Priority(128));
                            let caller_waker = waker_for_task(caller);
                            let (res, waker) = unsafe {
                                ep.try_recv_erased(
                                    frame.arg1 as *mut u8,
                                    Some((&mut opt_tok, prio, &caller_waker)),
                                )
                            };
                            unsafe {
                                core::ptr::write_volatile(
                                    tok_addr as *mut u32,
                                    opt_tok.unwrap_or(0),
                                );
                            }
                            (res.map(|()| PreemptDecision::KeepRunning), waker)
                        }
                    }
                }
            }
        }
    }

    /// 現在 CPU 上で実行中のタスクが引き起こしたハードウェア例外（`MemManage` / `UsageFault` 等）を統治する。
    pub fn handle_active_fault(
        &mut self,
        kind: FaultKind,
        fault_addr: u32,
        fault_pc: u32,
    ) -> FaultResolution {
        self.handle_active_fault_detailed(kind, fault_addr, fault_pc, 0, 0)
    }

    /// `LR` および `CFSR` を含めて現在実行中タスクのハードウェア例外を統治する。
    pub fn handle_active_fault_detailed(
        &mut self,
        kind: FaultKind,
        fault_addr: u32,
        fault_pc: u32,
        fault_lr: u32,
        cfsr: u32,
    ) -> FaultResolution {
        let Some(culprit) = self.active_on_cpu else {
            return FaultResolution::Fatal(CrashRecord::with_details(
                TaskId(u8::MAX),
                kind,
                fault_pc,
                fault_lr,
                fault_addr,
                cfsr,
            ));
        };
        match self.report_task_fault_detailed(culprit, kind, fault_addr, fault_pc, fault_lr, cfsr) {
            Ok(res) => res,
            Err(_) => FaultResolution::Fatal(CrashRecord::with_details(
                culprit, kind, fault_pc, fault_lr, fault_addr, cfsr,
            )),
        }
    }

    /// 指定タスク（Watchdog タイムアウト検知対象など）への段階的フォルト封じ込めを実行する。
    pub fn report_task_fault(
        &mut self,
        target: TaskId,
        kind: FaultKind,
        fault_addr: u32,
        fault_pc: u32,
    ) -> Result<FaultResolution, KernelError> {
        self.report_task_fault_detailed(target, kind, fault_addr, fault_pc, 0, 0)
    }

    /// `LR`・違反アドレス・`CFSR` 詳細を含めて指定タスクへの段階的フォルト封じ込めを実行する。
    ///
    /// 複数の非特権タスクがスーパーバイザ巡回前に連続してフォルトした場合も、FIFO キュー（容量 `MAX_TASKS`）に保持して取りこぼしを防ぐ。
    pub fn report_task_fault_detailed(
        &mut self,
        target: TaskId,
        kind: FaultKind,
        fault_addr: u32,
        fault_pc: u32,
        fault_lr: u32,
        cfsr: u32,
    ) -> Result<FaultResolution, KernelError> {
        let (action, record) = self.scheduler.report_fault_detailed(
            target, kind, fault_pc, fault_lr, fault_addr, cfsr,
        )?;
        if self.active_on_cpu == Some(target) {
            self.active_on_cpu = None;
        }
        match action {
            FaultAction::TaskContained => {
                self.faults.count = self.faults.count.saturating_add(1);
                let notice = ContainedFaultNotice {
                    task_id: target,
                    kind,
                    fault_addr,
                    fault_pc,
                    record,
                };
                if self.faults.pending.try_send(notice).is_err() {
                    let _ = self.faults.pending.try_recv();
                    let _ = self.faults.pending.try_send(notice);
                }
                Ok(FaultResolution::Contained(notice))
            }
            FaultAction::SystemResetRequired => Ok(FaultResolution::Fatal(record)),
        }
    }

    /// 封じ込め済みの未処理フォルト通知を FIFO 順で 1 件取り出す（Supervisor タスクからの監視・復旧用）。
    #[inline]
    pub fn take_contained_fault(&mut self) -> Option<ContainedFaultNotice> {
        self.faults.pending.try_recv().ok()
    }

    /// 現在キューに待機中の未処理フォルト通知件数を返す。
    #[inline]
    pub const fn pending_contained_faults(&self) -> usize {
        self.faults.pending.len()
    }

    /// 封じ込め停止中（`Faulted`）のタスクを再初期化したスタックで `Ready` 状態に再起動する。
    pub fn restart_task(
        &mut self,
        id: TaskId,
        fresh_stack: impl Into<TaskStackInit>,
    ) -> Result<PreemptDecision, KernelError> {
        let fresh_stack = fresh_stack.into();
        let dec = self
            .scheduler
            .restart_faulted_task_with_stack(id, fresh_stack)?;
        let _ = self
            .scheduler
            .mark_task_stack_painted(id, fresh_stack.is_painted());
        Ok(dec)
    }
}

impl<A: Arch, const M: usize, const MAX_TIMERS: usize, F>
    CriticalCell<A, KernelRuntime<M, MAX_TIMERS, F>>
{
    fn advance_ticks(&self, elapsed_ticks: u64) {
        if MAX_TIMERS == 0 {
            let decision = self.with(|rt| rt.scheduler.advance_ticks(elapsed_ticks));
            if decision == PreemptDecision::ContextSwitchNeeded {
                A::pend_context_switch();
            }
            return;
        }
        let (decision, expired) = self.with(|rt| {
            let decision = rt.scheduler.advance_ticks(elapsed_ticks);
            (decision, rt.timers.take_due(rt.scheduler.now_ticks()))
        });

        // リエントラント借用を防ぐため、クリティカルセクションの外で順に起床させる。
        for waker in expired.into_iter().flatten() {
            waker.wake();
        }
        if decision == PreemptDecision::ContextSwitchNeeded {
            A::pend_context_switch();
        }
    }

    fn sleep_current(&self, duration_ticks: u64) {
        let switched = self.with(|rt| {
            if let Some(curr) = rt.active_on_cpu {
                rt.scheduler.sleep_task(curr, duration_ticks).is_ok()
            } else {
                false
            }
        });
        if switched {
            A::pend_context_switch();
        }
    }
}

mod privileged;
pub use privileged::PrivilegedKernelCell;

#[cfg(test)]
mod privileged_tests;

/// 静的配置して割り込みハンドラおよび各タスクから安全に操作できる統合プリエンプティブ・カーネルハンドル。
///
/// `syscall` feature 有効時は 64 バイト境界整列により、下位 6 ビットへ [`TaskId`]（`0..64`）をタグ付けした
/// ヒープ 0 バイトのカーネル内 [`Waker`] を生成する。`syscall` 無効時は不要なアライメントパディングを省く。
#[cfg_attr(feature = "syscall", repr(align(64)))]
pub struct KernelCell<
    A: Arch,
    const MAX_TASKS: usize,
    const MAX_TIMERS: usize = DEFAULT_MAX_TIMERS,
    F = FaultInbox<MAX_TASKS>,
> {
    runtime: CriticalCell<A, KernelRuntime<MAX_TASKS, MAX_TIMERS, F>>,
}

impl<A: Arch, const MAX_TASKS: usize, const MAX_TIMERS: usize, F: FaultStorage> Default
    for KernelCell<A, MAX_TASKS, MAX_TIMERS, F>
{
    fn default() -> Self {
        Self::new()
    }
}

impl<A: Arch, const MAX_TASKS: usize, const MAX_TIMERS: usize, F: FaultStorage>
    KernelCell<A, MAX_TASKS, MAX_TIMERS, F>
{
    pub const fn new() -> Self {
        Self::from_runtime(KernelRuntime::with_faults(F::EMPTY))
    }

    #[inline]
    pub(crate) const fn from_runtime(runtime: KernelRuntime<MAX_TASKS, MAX_TIMERS, F>) -> Self {
        Self {
            runtime: CriticalCell::new(runtime),
        }
    }

    #[inline]
    pub(crate) fn with_runtime<R>(
        &self,
        f: impl FnOnce(&mut KernelRuntime<MAX_TASKS, MAX_TIMERS, F>) -> R,
    ) -> R {
        self.runtime.with(f)
    }

    /// ランタイムを初期状態へリセットする。
    pub fn reset(&self) {
        self.with_runtime(|rt| rt.reset());
    }

    /// 現在のシステムティック数を取得する。
    #[inline]
    pub fn now_ticks(&self) -> u64 {
        self.with_runtime(|rt| rt.now_ticks())
    }

    /// 現在 CPU 上で実行中のタスク ID を返す。
    #[inline]
    pub fn active_task(&self) -> Option<TaskId> {
        self.with_runtime(|rt| rt.active_task())
    }

    /// 指定タスクの現在の実効優先度（優先度継承適用後の値）を返す。
    #[inline]
    pub fn task_effective_priority(&self, id: TaskId) -> Option<Priority> {
        self.with_runtime(|rt| rt.scheduler().task(id).map(|t| t.priority))
    }

    /// 指定タスクの本来の基本優先度を返す。
    #[inline]
    pub fn task_base_priority(&self, id: TaskId) -> Option<Priority> {
        self.with_runtime(|rt| rt.scheduler().task(id).map(|t| t.base_priority))
    }

    /// [`crate::PriorityMutex`] 獲得時にオーナーの保持数を記録する。
    pub fn notify_mutex_acquired(&self, owner: TaskId) {
        let _ = self.with_runtime(|rt| rt.scheduler_mut().on_mutex_acquired(owner));
    }

    /// [`crate::PriorityMutex`] (`mutex_key`) 獲得時にオーナーの保持スロットと初期待機天井優先度を記録する。
    pub fn notify_mutex_acquired_keyed(
        &self,
        owner: TaskId,
        mutex_key: usize,
        initial_ceiling: Option<Priority>,
    ) {
        let decision = self.with_runtime(|rt| {
            rt.scheduler_mut()
                .on_mutex_acquired_keyed(owner, mutex_key, initial_ceiling)
        });
        if decision == Ok(PreemptDecision::ContextSwitchNeeded) {
            A::pend_context_switch();
        }
    }

    /// [`crate::PriorityMutex`] 競合時に低優先度オーナーの実効優先度を `waiter_prio` まで継承引き上げし、必要なら即プリエンプト起票する。
    pub fn boost_task_priority(&self, owner: TaskId, waiter_prio: Priority) {
        let decision =
            self.with_runtime(|rt| rt.scheduler_mut().inherit_priority(owner, waiter_prio));
        if decision == Ok(PreemptDecision::ContextSwitchNeeded) {
            A::pend_context_switch();
        }
    }

    /// [`crate::PriorityMutex`] (`mutex_key`) の現在の最高待機優先度 `highest_waiter` を `owner` に同期し、
    /// 昇格またはキャンセル降格に伴うプリエンプトが必要なら即座に起票する。
    pub fn sync_mutex_priority_ceiling(
        &self,
        owner: TaskId,
        mutex_key: usize,
        highest_waiter: Option<Priority>,
    ) {
        let decision = self.with_runtime(|rt| {
            rt.scheduler_mut()
                .sync_mutex_ceiling(owner, mutex_key, highest_waiter)
        });
        if decision == Ok(PreemptDecision::ContextSwitchNeeded) {
            A::pend_context_switch();
        }
    }

    /// [`crate::PriorityMutex`] 解放時にオーナーの保持数を減算して優先度継承を解除し、より高優先度の Ready タスクがいれば即プリエンプト起票する。
    pub fn notify_mutex_released(&self, owner: TaskId) {
        let decision = self.with_runtime(|rt| rt.scheduler_mut().on_mutex_released(owner));
        if decision == Ok(PreemptDecision::ContextSwitchNeeded) {
            A::pend_context_switch();
        }
    }

    /// [`crate::PriorityMutex`] (`mutex_key`) 解放時に当該ロック分の優先度継承のみを解除し、必要なら即座にプリエンプト起票する。
    pub fn notify_mutex_released_keyed(&self, owner: TaskId, mutex_key: usize) {
        let decision =
            self.with_runtime(|rt| rt.scheduler_mut().on_mutex_released_keyed(owner, mutex_key));
        if decision == Ok(PreemptDecision::ContextSwitchNeeded) {
            A::pend_context_switch();
        }
    }

    /// 登録済みの非同期タイマトークンをキャンセルする。
    pub fn cancel_timer(&self, token: u32) -> bool {
        self.with_runtime(|rt| rt.timers_mut().cancel(token))
    }

    /// Tickless Idle 省電力制御用：次にシステムが起床すべき最短残り tick 数を返す。
    #[inline]
    pub fn next_wake_ticks(&self) -> Option<u64> {
        self.with_runtime(|rt| rt.next_wake_ticks())
    }

    /// 指定した `elapsed_ticks` 分だけシステム時刻を進め、期限到来タスクおよび非同期 [`DelayFuture`] / [`TimeoutFuture`] を一括起床させる。
    pub fn advance_ticks(&self, elapsed_ticks: u64) {
        self.runtime.advance_ticks(elapsed_ticks);
    }

    /// システム時刻を 1 tick 進め、期限到来タスクおよび非同期タイマを起床させる。
    #[inline]
    pub fn on_tick(&self) {
        self.advance_ticks(1);
    }

    /// ハードウェア [`TicklessClock`]（Cortex-M `SysTickTickless` や `LPTIM` / `RTC` 等）と連動し、
    /// 割り込み取りこぼしゼロで動的インターバル抑制スリープ（Tickless Idle）を 1 サイクル実行する。
    ///
    /// 実際に抑制スリープ中に経過して進められたシステムティック数を返す。
    #[inline]
    pub fn step_tickless_idle<C: TicklessClock>(&self, clock: &mut C) -> u64 {
        self.step_tickless_idle_with(clock, |clk| {
            let _ = clk;
            A::wait_for_interrupt_in_critical();
        })
    }

    /// カスタム待機アクション `on_sleep`（実機では `WFI`、ホストテストでは模擬カウンタ進行・IRQ 注入）を伴う
    /// Tickless Idle 1 サイクル実行エンジン。
    ///
    /// `WFI` 起床直後、外部割り込み（UART RX 等）のマスクを解除する**前**に `elapsed` 分のシステム時刻進行と
    /// 期限到来済みタスク／非同期タイマの起床処理を完了させることで、早期起床 ISR や起床タスクが古い `now_ticks()` を
    /// 観測する競合（Time-Warp）および満了タイマ起床の遅延を完全に防止する。
    pub fn step_tickless_idle_with<C: TicklessClock>(
        &self,
        clock: &mut C,
        on_sleep: impl FnOnce(&mut C),
    ) -> u64 {
        let irq_state = A::enter_wfi_critical();
        // 待機不要なら、未使用のコールバックを割り込みマスク復元後まで保持する。
        let (elapsed, need_switch, _unused_sleep) = self.tickless_idle_in_critical(clock, on_sleep);
        A::exit_wfi_critical(irq_state);
        if need_switch {
            A::pend_context_switch();
        }
        elapsed
    }

    // AVR では WFI 区間の終了時に同期的にタスクを切り替える。
    // 満了タイマーの作業領域と切替処理のスタックを重ねないようにする。
    #[cfg_attr(target_arch = "avr", inline(never))]
    #[cfg_attr(not(target_arch = "avr"), inline(always))]
    fn tickless_idle_in_critical<C: TicklessClock, S: FnOnce(&mut C)>(
        &self,
        clock: &mut C,
        on_sleep: S,
    ) -> (u64, bool, Option<S>) {
        let next_wake = self.next_wake_ticks();

        let elapsed = match next_wake {
            Some(0) => return (0, true, Some(on_sleep)),
            Some(1) => {
                on_sleep(clock);
                0
            }
            Some(rem) => {
                let armed = clock.arm_suppress_ticks(rem);
                on_sleep(clock);
                if armed > 0 {
                    clock.complete_sleep_and_restore()
                } else {
                    0
                }
            }
            None => {
                let max_ticks = clock.max_suppress_ticks();
                let armed = clock.arm_suppress_ticks(max_ticks);
                on_sleep(clock);
                if armed > 0 {
                    clock.complete_sleep_and_restore()
                } else {
                    0
                }
            }
        };

        let mut need_switch = false;
        if elapsed > 0 {
            if MAX_TIMERS == 0 {
                let decision = self.with_runtime(|rt| {
                    rt.record_tickless_sleep(elapsed);
                    rt.scheduler_mut().advance_ticks(elapsed)
                });
                need_switch = decision == PreemptDecision::ContextSwitchNeeded;
            } else {
                let mut expired: [Option<Waker>; MAX_TIMERS] = [const { None }; MAX_TIMERS];
                let (decision, count) = self.with_runtime(|rt| {
                    rt.record_tickless_sleep(elapsed);
                    rt.advance_ticks_and_collect_timers(elapsed, &mut expired)
                });
                for slot in expired.iter_mut().take(count) {
                    if let Some(waker) = slot.take() {
                        waker.wake();
                    }
                }
                need_switch = decision == PreemptDecision::ContextSwitchNeeded;
            }
        }

        (elapsed, need_switch, None)
    }

    /// タスク配列を確保せず、スタックを走査せずに全体の統計だけを集計する。
    pub fn diagnostics_summary(&self) -> KernelDiagSummary {
        self.with_runtime(|rt| rt.collect_diagnostics_inner(&mut [], |_, _| 0).0)
    }

    /// 指定したタスクだけの診断情報を取得する。未登録の ID には `None` を返す。
    /// スタック走査を含むクリティカルセクションは 1 タスク分に限定する。
    pub fn task_diagnostics(&self, id: TaskId) -> Option<TaskDiagSnapshot> {
        self.with_runtime(|rt| {
            let tcb = rt.scheduler.tasks.get(usize::from(id.0))?.as_ref()?;
            Some(rt.task_snapshot(tcb, |limit, top| {
                // SAFETY: task_snapshot は登録済みのペイント済みスタックの有効範囲だけを渡す。
                unsafe { A::scan_stack_peak_used(limit, top) }
            }))
        })
    }

    /// カーネル全体の診断サマリおよび全タスクのスタック水位・実行統計スナップショットを一括取得する。
    pub fn collect_diagnostics(
        &self,
        out_tasks: &mut [Option<TaskDiagSnapshot>; MAX_TASKS],
    ) -> (KernelDiagSummary, usize) {
        self.with_runtime(|rt| rt.collect_diagnostics_with::<A>(out_tasks))
    }

    /// Idle タスクのエントリループから呼び出し、[`TicklessClock`] 連動の省電力 Tickless Idle を永続実行する。
    pub fn run_tickless_idle_loop<C: TicklessClock>(&self, mut clock: C) -> ! {
        loop {
            let _ = self.step_tickless_idle(&mut clock);
        }
    }

    /// 新しいタスクを登録する。
    pub fn spawn_task(
        &self,
        priority: Priority,
        privilege: PrivilegeLevel,
        stack: impl Into<TaskStackInit>,
    ) -> Result<TaskId, KernelError> {
        self.with_runtime(|rt| rt.spawn_task(priority, privilege, stack))
    }

    /// 標準の最低優先度 Idle タスクを登録する。
    pub fn spawn_idle_task(
        &self,
        stack: impl Into<TaskStackInit>,
    ) -> Result<TaskId, KernelError> {
        self.with_runtime(|rt| rt.spawn_idle_task(stack))
    }

    /// 現在実行中のタスクを `duration_ticks` だけスリープさせ、即座に他タスクへコンテキストスイッチする。
    ///
    /// 特権タスクからは直接スケジューラ操作＋コンテキストスイッチ起票を行い、
    /// `syscall` feature 有効時の非特権タスクからは自動的に `svc #0` システムコールを発行する。
    pub fn sleep_current(&self, duration_ticks: u64) {
        #[cfg(feature = "syscall")]
        if A::is_unprivileged_thread() {
            let clamped = if duration_ticks > (u32::MAX as u64) {
                u32::MAX
            } else {
                duration_ticks as u32
            };
            let _ = syscall_sleep_ticks(clamped);
            return;
        }

        self.runtime.sleep_current(duration_ticks);
    }

    /// 現在実行中のタスクから自発的に CPU を譲る（特権・非特権両対応）。
    pub fn yield_current(&self) {
        #[cfg(feature = "syscall")]
        if A::is_unprivileged_thread() {
            let _ = syscall_yield_now();
            return;
        }
        A::pend_context_switch();
    }

    /// 現在実行中のタスクを `Blocked` 状態へ遷移させてサスペンドする（特権・非特権両対応）。
    pub fn block_current(&self) {
        #[cfg(feature = "syscall")]
        if A::is_unprivileged_thread() {
            let _ = syscall_block_current();
            return;
        }

        let blocked = self.with_runtime(|rt| {
            if let Some(curr) = rt.active_task() {
                rt.scheduler_mut().block_task(curr).is_ok()
            } else {
                false
            }
        });
        if blocked {
            A::pend_context_switch();
        }
    }

    /// `Blocked` または `Sleeping` 中の指定タスクを起床（`Ready`）させ、必要に応じて即座にプリエンプトを要求する（ISR 呼出可）。
    pub fn wake_task(&self, id: TaskId) {
        let decision = self.with_runtime(|rt| rt.scheduler_mut().wake_task(id));
        if decision == Ok(PreemptDecision::ContextSwitchNeeded) {
            A::pend_context_switch();
        }
    }

    /// 初回コンテキストスイッチを起票し、ブートコンテキスト（`MSP`）からプリエンプティブマルチタスク実行（`PSP`）へ移行する。
    pub fn start_first_task(&self) -> ! {
        A::pend_context_switch();
        loop {
            A::wait_for_interrupt();
        }
    }
}

impl<A: Arch, const MAX_TASKS: usize, const MAX_TIMERS: usize>
    KernelCell<A, MAX_TASKS, MAX_TIMERS>
{
    /// クリティカルセクション内で内部 [`KernelRuntime`] にアクセスする。
    #[inline]
    pub fn with<R>(&self, f: impl FnOnce(&mut KernelRuntime<MAX_TASKS, MAX_TIMERS>) -> R) -> R {
        self.runtime.with(f)
    }

    /// アーキテクチャ中立のコンテキストスイッチエントリ（AVR / RISC-V / Cortex-M 共通）。
    /// 特権タスクがスタック下限を突破していた場合は `on_fatal` フェイルセーフフックへ移行する。
    #[inline]
    pub fn on_context_switch(
        &self,
        saved_sp: usize,
        on_fatal: FatalFaultHook,
    ) -> Option<DispatchedTask> {
        match self.with(|rt| rt.on_context_switch(saved_sp)) {
            PendSvOutcome::Dispatched(dispatched) => Some(dispatched),
            PendSvOutcome::FatalStackOverflow(record) => on_fatal(record),
            PendSvOutcome::NoRunnableTask => None,
        }
    }

    /// パーティション型動的 MPU モードを有効化し、共通静的スロット（Region `0..=3`）を登録する。
    #[cfg(feature = "mpu")]
    pub fn configure_mpu_partition(&self, common_slots: TaskMpuSlots) {
        self.with(|rt| rt.configure_mpu_partition(common_slots));
    }

    /// 単一プロファイル利用時の非特権 `SVC` ポインタ境界検査ホワイトリストを登録する。
    #[cfg(feature = "mpu")]
    pub fn set_shared_mpu_whitelist(&self, slots: TaskMpuSlots) {
        self.with(|rt| rt.set_shared_mpu_whitelist(slots));
    }

    /// タスク固有の動的 PMSAv8 MPU リージョン群を持つ非特権隔離タスクを検証・登録する。
    #[cfg(feature = "mpu")]
    pub fn spawn_isolated_task(
        &self,
        priority: Priority,
        stack: impl Into<TaskStackInit>,
        task_regions: &[Armv8mIsolationRegion],
    ) -> Result<TaskId, KernelError> {
        self.with(|rt| rt.spawn_isolated_task(priority, stack, task_regions))
    }

    /// `Faulted` 停止中の隔離タスクを新しい初期スタックで再起動する。
    pub fn restart_task(
        &self,
        id: TaskId,
        fresh_stack: impl Into<TaskStackInit>,
    ) -> Result<(), KernelError> {
        let decision = self.with(|rt| rt.restart_task(id, fresh_stack))?;
        if decision == PreemptDecision::ContextSwitchNeeded {
            A::pend_context_switch();
        }
        Ok(())
    }
}

impl<
    A: Arch + 'static,
    const MAX_TASKS: usize,
    const MAX_TIMERS: usize,
    F: FaultStorage + 'static,
> KernelCell<A, MAX_TASKS, MAX_TIMERS, F>
{
    /// 指定した `duration_ticks` 経過まで非同期待機する `no-alloc` [`DelayFuture`] を返す。
    #[inline]
    pub const fn delay_ticks(
        &self,
        duration_ticks: u64,
    ) -> DelayFuture<'_, A, MAX_TASKS, MAX_TIMERS, F> {
        DelayFuture::new_relative(self, duration_ticks)
    }

    /// 指定した絶対システムティック時刻 `deadline_tick` までジッタ蓄積なしで非同期待機する [`DelayFuture`] を返す（定周期制御向け）。
    #[inline]
    pub const fn sleep_until(
        &self,
        deadline_tick: u64,
    ) -> DelayFuture<'_, A, MAX_TASKS, MAX_TIMERS, F> {
        DelayFuture::new_absolute(self, deadline_tick)
    }

    /// 任意の非同期 `future` に `timeout_ticks` のデッドラインを付与した [`TimeoutFuture`] を返す。
    #[inline]
    pub const fn with_timeout<Fut: Future>(
        &self,
        future: Fut,
        timeout_ticks: u64,
    ) -> TimeoutFuture<'_, A, Fut, MAX_TASKS, MAX_TIMERS, F> {
        with_timeout(self, future, timeout_ticks)
    }
}

impl<A: Arch + 'static, const MAX_TASKS: usize, const MAX_TIMERS: usize>
    KernelCell<A, MAX_TASKS, MAX_TIMERS>
{

    /// 静的 [`AsyncChannel`] をシステムコール IPC エンドポイントとして登録し、非特権タスクへ配布可能な [`TypedIpcChannel`] を返す。
    #[cfg(feature = "syscall")]
    pub fn register_ipc_channel<T: Copy + Send + 'static, const N: usize, const MW: usize>(
        &self,
        channel: &'static AsyncChannel<A, T, N, MW>,
    ) -> Result<TypedIpcChannel<T>, KernelError> {
        let handle = self.with(|rt| rt.register_ipc_endpoint(channel))?;
        Ok(TypedIpcChannel::from_handle(handle))
    }

    /// 静的 [`AsyncSignal`] をシステムコール IPC エンドポイントとして登録し、非特権タスクへ配布可能な [`TypedIpcSignal`] を返す。
    #[cfg(feature = "syscall")]
    pub fn register_ipc_signal<T: Copy + Send + 'static, const MW: usize>(
        &self,
        signal: &'static AsyncSignal<A, T, MW>,
    ) -> Result<TypedIpcSignal<T>, KernelError> {
        let handle = self.with(|rt| rt.register_ipc_endpoint(signal))?;
        Ok(TypedIpcSignal::from_handle(handle))
    }

    /// 指定タスクにカーネル IPC／非同期タイマ起床通知を配送し、必要に応じて即座にプリエンプトを要求する（ISR 呼出可）。
    #[cfg(feature = "syscall")]
    pub fn notify_task_ipc(&self, id: TaskId) {
        let decision = self.with(|rt| rt.scheduler_mut().mark_ipc_notified(id));
        if decision == Ok(PreemptDecision::ContextSwitchNeeded) {
            A::pend_context_switch();
        }
    }

    /// カーネル内部の信頼済み VTable とタグ付きポインタから、指定タスク専用のゼロアロケーション起床 [`Waker`] を生成する。
    #[cfg(feature = "syscall")]
    pub fn task_ipc_waker(&'static self, task_id: TaskId) -> Waker {
        const TAG_MASK: usize = 0x3F;

        unsafe fn clone_raw<A: Arch + 'static, const N: usize, const MT: usize>(
            data: *const (),
        ) -> RawWaker {
            RawWaker::new(
                data,
                &RawWakerVTable::new(
                    clone_raw::<A, N, MT>,
                    wake_raw::<A, N, MT>,
                    wake_by_ref_raw::<A, N, MT>,
                    drop_raw,
                ),
            )
        }
        unsafe fn wake_raw<A: Arch + 'static, const N: usize, const MT: usize>(data: *const ()) {
            // SAFETY: `KernelCell` は 64 バイト整列された `'static` 実体であり、下位 6 ビットに `TaskId` が格納されている。
            unsafe {
                wake_by_ref_raw::<A, N, MT>(data);
            }
        }
        unsafe fn wake_by_ref_raw<A: Arch + 'static, const N: usize, const MT: usize>(
            data: *const (),
        ) {
            let addr = data as usize;
            let kernel_ptr = (addr & !TAG_MASK) as *const KernelCell<A, N, MT>;
            let id = TaskId((addr & TAG_MASK) as u8);
            if !kernel_ptr.is_null() {
                // SAFETY: `kernel_ptr` は有効な `'static KernelCell<A, N, MT>` を指す。
                let kernel = unsafe { &*kernel_ptr };
                kernel.notify_task_ipc(id);
            }
        }
        unsafe fn drop_raw(_data: *const ()) {}

        const { assert!(core::mem::align_of::<Self>() >= 64) };
        let base = (self as *const Self as usize) & !TAG_MASK;
        let tagged = (base | ((task_id.0 as usize) & TAG_MASK)) as *const ();
        let vtable = &RawWakerVTable::new(
            clone_raw::<A, MAX_TASKS, MAX_TIMERS>,
            wake_raw::<A, MAX_TASKS, MAX_TIMERS>,
            wake_by_ref_raw::<A, MAX_TASKS, MAX_TIMERS>,
            drop_raw,
        );
        // SAFETY: すべての VTable 関数が `'static` かつ割り込み安全であり `Waker` 契約を満たす。
        unsafe { Waker::from_raw(RawWaker::new(tagged, vtable)) }
    }

    /// 4 引数 `SVCall` フレームを評価し、クリティカルセクション外での相手タスク `Waker` 起床およびプリエンプト起票まで一括実行する。
    #[cfg(feature = "syscall")]
    pub fn dispatch_svcall_frame(
        &'static self,
        frame: SvcallFrame,
    ) -> Result<PreemptDecision, KernelError> {
        let (res, to_wake) = self.with(|rt| {
            rt.handle_svcall_frame_with_waker(frame, |id| self.task_ipc_waker(id))
        });
        if let Some(w) = to_wake {
            w.wake();
        }
        if matches!(res, Ok(PreemptDecision::ContextSwitchNeeded)) {
            A::pend_context_switch();
        }
        res
    }

    /// 64-bit ホスト単体テスト用：本 `KernelCell` を `svc #0` システムコール発行先として接続する。
    #[cfg(all(feature = "syscall", not(target_arch = "arm")))]
    pub fn install_host_svcall_bridge(&'static self) {
        fn bridge_fn<A: Arch + 'static, const N: usize, const MT: usize>(
            frame: SvcallFrame,
            ctx: usize,
        ) -> u32 {
            // SAFETY: `install_host_svcall_bridge` で登録された `&'static KernelCell<A, N, MT>` アドレスを復元する。
            let kernel = unsafe { &*(ctx as *const KernelCell<A, N, MT>) };
            let res = kernel.dispatch_svcall_frame(frame);
            encode_syscall_result(res.map(|_| ()))
        }
        sunshow_arch::cortex_m::set_host_svcall_hook(Some((
            bridge_fn::<A, MAX_TASKS, MAX_TIMERS>,
            self as *const Self as usize,
        )));
    }
}

#[cfg(feature = "cortex-m")]
impl<const MAX_TASKS: usize, const MAX_TIMERS: usize>
    KernelCell<CortexMArch, MAX_TASKS, MAX_TIMERS>
{
    /// Cortex-M `SysTick` 例外ハンドラエントリ（タスクスリープ解除＋非同期タイマ起床統合）。
    #[inline]
    pub fn on_cortex_m_systick(&self) {
        self.advance_ticks(1);
    }

    /// Cortex-M `PendSV` 例外ハンドラエントリ（整数フレーム互換ラッパー）。
    #[inline]
    pub fn on_cortex_m_pendsv(&self, saved_psp: usize) -> NextTaskContext {
        if let Some(dispatched) = self.with(|rt| rt.on_pendsv(saved_psp)) {
            dispatched.to_cortex_m_context()
        } else {
            NextTaskContext {
                next_psp: saved_psp,
                next_control: PrivilegeLevel::Privileged.cortex_m_control_bits(),
                next_psplim: 0,
                next_fpu_active: false,
                next_mpu_slots: None,
            }
        }
    }

    /// Cortex-M `PendSV` 例外ハンドラエントリ（Lazy FPU・スタック下限監視・動的 MPU 切替対応）。
    #[inline]
    pub fn on_cortex_m_pendsv_ext(
        &self,
        saved_psp: usize,
        saved_fpu_active: bool,
        on_fatal: FatalFaultHook,
    ) -> NextTaskContext {
        match self.with(|rt| rt.on_pendsv_ext(saved_psp, saved_fpu_active)) {
            PendSvOutcome::Dispatched(dispatched) => dispatched.to_cortex_m_context(),
            PendSvOutcome::FatalStackOverflow(record) => on_fatal(record),
            PendSvOutcome::NoRunnableTask => NextTaskContext {
                next_psp: saved_psp,
                next_control: PrivilegeLevel::Privileged.cortex_m_control_bits(),
                next_psplim: 0,
                next_fpu_active: saved_fpu_active,
                next_mpu_slots: None,
            },
        }
    }

    /// Cortex-M `SVCall` 例外ハンドラエントリ（`PSP` フレーム自身の境界検査を実行後、4 引数システムコールを処理し `R0` へ返却）。
    /// `syscall` feature 無効時は no-op となる。
    ///
    /// # Safety
    /// Cortex-M `SVCall` Handler モード内から呼び出すこと。
    #[inline]
    pub unsafe fn on_cortex_m_svcall(&'static self) {
        #[cfg(feature = "syscall")]
        {
            // SAFETY: SVCall Handler モード内で現在の PSP 値を読み取る。
            let Some(psp) = (unsafe { read_svcall_psp() }) else {
                return;
            };

            let outcome = self.with(|rt| {
                // 非特権タスクが不正な PSP を設定してカーネルに戻り値書き戻しをさせようとした場合は即座にフォルト封じ込めする
                if rt.validate_caller_psp_frame(psp).is_err() {
                    let _ = rt.handle_active_fault(FaultKind::MpuAccessViolation, psp as u32, 0);
                    return Err(());
                }
                // SAFETY: PSP .. PSP + 32 が呼び出し元タスクの有効な RW 領域内であることを確認済み。
                let frame = unsafe { read_svcall_frame_at(psp) };
                Ok(rt.handle_svcall_frame_with_waker(frame, |id| self.task_ipc_waker(id)))
            });

            match outcome {
                Err(()) => {
                    // SAFETY: 不正 PSP を破棄し次タスクへコンテキストスイッチする。
                    unsafe {
                        clear_psp();
                    }
                    CortexMArch::pend_context_switch();
                }
                Ok((res, to_wake)) => {
                    if let Some(w) = to_wake {
                        w.wake();
                    }
                    let ret_code = encode_syscall_result(res.map(|_| ()));
                    // SAFETY: コンテキストスイッチ起票前かつ検証済みの PSP[0] (R0) へ戻り値を書き戻す。
                    unsafe {
                        write_svcall_return_at(psp, ret_code);
                    }
                    if matches!(res, Ok(PreemptDecision::ContextSwitchNeeded)) {
                        CortexMArch::pend_context_switch();
                    }
                }
            }
        }
    }

    /// Cortex-M `MemManage` / `BusFault` / `UsageFault` 例外ハンドラエントリ。
    ///
    /// - `CFSR` / `MMFAR` / `BFAR` から正確な [`FaultKind`] と違反アドレスを特定する。
    /// - 非特権隔離タスクの違反は当該タスクのみを `Faulted` に封じ込め、
    ///   `PSP = 0`（および保留 Lazy FPU `FPCCR.LSPACT` クリア）で破損スタックへの退避をスキップして次タスクへ無停止切替する。
    /// - 特権タスクまたはカーネル層の違反は `on_fatal` フェイルセーフフックへ即座に移行する。
    ///
    /// # Safety
    /// Cortex-M Fault Handler モード内から呼び出すこと。
    pub unsafe fn on_cortex_m_fault(&self, default_kind: FaultKind, on_fatal: FatalFaultHook) {
        // SAFETY: 特権 Fault Handler モード内で PSP メモリに触れず CFSR/MMFAR/BFAR/PSP 値のみを取得し CFSR をクリアする。
        let mut snap = unsafe { capture_and_clear_fault_registers() };

        let resolution = self.with(|rt| {
            if !fault_cfsr_has_stacking_error(snap.cfsr)
                && rt.is_valid_exception_psp_frame(snap.current_psp)
            {
                // SAFETY: PSP .. PSP + 32 が対象タスクの有効なスタック／MPU RW 領域内であることを検証済み。
                let (pc, lr) = unsafe { read_exception_pc_lr_at(snap.current_psp) };
                snap.stacked_pc = pc;
                snap.stacked_lr = lr;
            }
            let (kind, fault_addr, fault_pc) = classify_fault_snapshot(default_kind, &snap);
            rt.handle_active_fault_detailed(kind, fault_addr, fault_pc, snap.stacked_lr, snap.cfsr)
        });
        match resolution {
            FaultResolution::Contained(_) => {
                // SAFETY: Handler モード (MSP) 中に PSP = 0 & FPCCR.LSPACT = 0 にクリアし、旧スタック汚染を防ぐ。
                unsafe {
                    clear_psp();
                }
                CortexMArch::pend_context_switch();
            }
            FaultResolution::Fatal(record) => {
                on_fatal(record);
            }
        }
    }

    /// Cortex-M `HardFault` 例外ハンドラエントリ（`PSP` 境界検査後に `PC` / `LR` / `CFSR` を回収して `on_fatal` へ引き渡す）。
    ///
    /// # Safety
    /// Cortex-M `HardFault` Handler モード内から呼び出すこと。
    pub unsafe fn on_cortex_m_hard_fault(&self, on_fatal: FatalFaultHook) -> ! {
        // SAFETY: HardFault Handler モードから PSP 先を即デリファレンスせず SCB フォルト状態と PSP 値のみを取得する。
        let snap = unsafe { capture_and_clear_fault_registers() };
        let record = self.with(|rt| {
            let culprit = rt.active_task().unwrap_or(TaskId(u8::MAX));
            let (stacked_pc, stacked_lr) = if !fault_cfsr_has_stacking_error(snap.cfsr)
                && rt.is_valid_exception_psp_frame(snap.current_psp)
            {
                // SAFETY: PSP .. PSP + 32 が対象タスクの有効なスタック範囲内であることを検証済み。
                unsafe { read_exception_pc_lr_at(snap.current_psp) }
            } else {
                (0, 0)
            };
            let fault_addr = if (snap.cfsr & cfsr_bits::MMFSR_MMARVALID) != 0 {
                snap.mmfar
            } else if (snap.cfsr & cfsr_bits::BFSR_BFARVALID) != 0 {
                snap.bfar
            } else {
                snap.current_psp as u32
            };
            CrashRecord::with_details(
                culprit,
                FaultKind::HardFault,
                stacked_pc,
                stacked_lr,
                fault_addr,
                snap.cfsr,
            )
        });
        on_fatal(record)
    }
}

/// タスク内 `async/await` Executor の [`Waker`] と OS スケジューラのタスク起床（`Blocked`/`Sleeping` → `Ready`）を
/// ゼロアロケーションかつ Lost-Wakeup なしで直結する静的バインディング。
///
/// [`crate::AsyncChannel`] や [`crate::AsyncSignal`] にこの `Waker` を登録しておくと、
/// ISR や他スレッドからデータが到着した瞬間に OS タスク自体が起床してプリエンプト実行される。
pub struct TaskWakeBinding<
    A: Arch + 'static,
    const MAX_TASKS: usize,
    const MAX_TIMERS: usize = DEFAULT_MAX_TIMERS,
    FS: FaultStorage + 'static = FaultInbox<MAX_TASKS>,
> {
    kernel: &'static KernelCell<A, MAX_TASKS, MAX_TIMERS, FS>,
    bound_task: PortableAtomicU8,
    woken: PortableAtomicBool,
}

impl<
    A: Arch + 'static,
    const MAX_TASKS: usize,
    const MAX_TIMERS: usize,
    FS: FaultStorage + 'static,
> TaskWakeBinding<A, MAX_TASKS, MAX_TIMERS, FS>
{
    const UNBOUND: u8 = u8::MAX;

    pub const fn new(kernel: &'static KernelCell<A, MAX_TASKS, MAX_TIMERS, FS>) -> Self {
        Self {
            kernel,
            bound_task: PortableAtomicU8::new(Self::UNBOUND),
            woken: PortableAtomicBool::new(true),
        }
    }

    /// 起床対象の OS タスク ID を紐付け、初回ポーリング用に起床フラグをセットする。
    pub fn bind_task(&self, task_id: TaskId) {
        self.bound_task.store(task_id.0, Ordering::Release);
        self.woken.store(true, Ordering::Release);
    }

    /// 起床フラグをセットし、紐付けられた OS タスクが `Blocked` / `Sleeping` なら即座に `Ready` へ起床させる（ISR 呼出可）。
    pub fn wake(&self) {
        self.woken.store(true, Ordering::Release);
        let raw_id = self.bound_task.load(Ordering::Acquire);
        if raw_id != Self::UNBOUND {
            self.kernel.wake_task(TaskId(raw_id));
        }
    }

    /// 起床フラグを検査してクリアする。
    #[inline]
    pub fn take_woken(&self) -> bool {
        self.woken.swap(false, Ordering::AcqRel)
    }

    /// 起床通知が届いている場合のみ `Future` を 1 ステップ `poll` する。
    pub fn poll_if_woken<F: Future>(&'static self, future: Pin<&mut F>) -> Option<Poll<F::Output>> {
        if !self.take_woken() {
            return None;
        }
        let waker = self.as_waker();
        let mut cx = Context::from_waker(&waker);
        Some(future.poll(&mut cx))
    }

    /// 起床通知が届いている場合のみ `Future` を 1 ステップ `poll` し、
    /// 未完了ならアトミックに自タスクを待機させる（特権・非特権・`PrivilegedKernelCell` 共通）。
    pub fn step_or_wait<F: Future>(
        &'static self,
        future: Pin<&mut F>,
        timeout_ticks: Option<u64>,
    ) -> Poll<F::Output> {
        if let Some(Poll::Ready(out)) = self.poll_if_woken(future) {
            return Poll::Ready(out);
        }
        self.wait_until_woken(timeout_ticks);
        Poll::Pending
    }

    /// `Future` が完了するまで [`Self::step_or_wait`] を繰り返す統一ブロッキング実行ヘルパ。
    pub fn block_on<F: Future>(&'static self, future: F) -> F::Output {
        self.woken.store(true, Ordering::Release);
        let mut future = core::pin::pin!(future);
        loop {
            if let Poll::Ready(out) = self.step_or_wait(future.as_mut(), None) {
                return out;
            }
        }
    }

    /// 2 つの独立した `Future` を単一タスクスタック上で相乗りポーリングする。
    pub fn poll_pair_if_woken<F1: Future, F2: Future>(
        &'static self,
        f1: Pin<&mut F1>,
        f2: Pin<&mut F2>,
    ) -> Option<(Poll<F1::Output>, Poll<F2::Output>)> {
        if !self.take_woken() {
            return None;
        }
        let waker = self.as_waker();
        let mut cx = Context::from_waker(&waker);
        Some((f1.poll(&mut cx), f2.poll(&mut cx)))
    }

    /// 起床フラグが立っていない場合のみ、クリティカルセクション内でアトミックに自タスクをサスペンドさせる（TOCTOU / Lost-Wakeup 完全防止）。
    ///
    /// - `timeout_ticks == None`: `wake()` が呼ばれるまで無期限に `Blocked` で待機（完全イベント駆動・アイドル時 0 CPU 消費）
    /// - `timeout_ticks == Some(t)`: `wake()` による即時起床、または最大 `t` ticks 経過のいずれか早い方で起床
    pub fn wait_until_woken(&self, timeout_ticks: Option<u64>) {
        if timeout_ticks == Some(0) {
            return;
        }
        #[cfg(feature = "syscall")]
        if A::is_unprivileged_thread() {
            let clamped = timeout_ticks.map(|t| {
                if t > (u32::MAX as u64) {
                    u32::MAX
                } else {
                    t as u32
                }
            });
            let _ = crate::ipc::syscall_wait_until_portable_flag(&self.woken, clamped);
            return;
        }

        let should_switch = self.kernel.with_runtime(|rt| {
            if self.woken.load(Ordering::Acquire) {
                return false;
            }
            let target = {
                let raw = self.bound_task.load(Ordering::Acquire);
                if raw != Self::UNBOUND {
                    Some(TaskId(raw))
                } else {
                    rt.active_task()
                }
            };
            let Some(task_id) = target else {
                return false;
            };
            match timeout_ticks {
                Some(ticks) => rt.scheduler_mut().sleep_task(task_id, ticks).is_ok(),
                None => rt.scheduler_mut().block_task(task_id).is_ok(),
            }
        });

        if should_switch {
            A::pend_context_switch();
        }
    }

    /// 標準の [`core::task::Waker`] を生成する（`&'static self` 制約によりスタック解放後のダングリング参照をコンパイル時に完全防止）。
    pub fn as_waker(&'static self) -> Waker {
        unsafe fn clone_raw<
            A: Arch + 'static,
            const N: usize,
            const MT: usize,
            FS: FaultStorage + 'static,
        >(
            data: *const (),
        ) -> RawWaker {
            RawWaker::new(
                data,
                &RawWakerVTable::new(
                    clone_raw::<A, N, MT, FS>,
                    wake_raw::<A, N, MT, FS>,
                    wake_by_ref_raw::<A, N, MT, FS>,
                    drop_raw,
                ),
            )
        }
        unsafe fn wake_raw<
            A: Arch + 'static,
            const N: usize,
            const MT: usize,
            FS: FaultStorage + 'static,
        >(
            data: *const (),
        ) {
            // SAFETY: data は `'static` ライフタイムの `TaskWakeBinding<A, N, MT, FS>` への有効な共有ポインタ。
            let binding = unsafe { &*(data as *const TaskWakeBinding<A, N, MT, FS>) };
            binding.wake();
        }
        unsafe fn wake_by_ref_raw<
            A: Arch + 'static,
            const N: usize,
            const MT: usize,
            FS: FaultStorage + 'static,
        >(
            data: *const (),
        ) {
            // SAFETY: data は `'static` ライフタイムの `TaskWakeBinding<A, N, MT, FS>` への有効な共有ポインタ。
            let binding = unsafe { &*(data as *const TaskWakeBinding<A, N, MT, FS>) };
            binding.wake();
        }
        unsafe fn drop_raw(_data: *const ()) {}

        let vtable = &RawWakerVTable::new(
            clone_raw::<A, MAX_TASKS, MAX_TIMERS, FS>,
            wake_raw::<A, MAX_TASKS, MAX_TIMERS, FS>,
            wake_by_ref_raw::<A, MAX_TASKS, MAX_TIMERS, FS>,
            drop_raw,
        );
        let raw = RawWaker::new(self as *const Self as *const (), vtable);
        // SAFETY: VTable の各関数は `'static` なアトミック操作と割り込み安全な `KernelCell` のみを呼び出し `Waker` 契約を満たす。
        unsafe { Waker::from_raw(raw) }
    }
}

/// ARM Cortex-M ターゲット向けにベクタテーブル・RAM 初期化・`SysTick`・`SVCall`・`PendSV`・
/// 段階的フォルト封じ込め・外部割り込みを [`KernelCell`] へ一括結線する標準カーネル起動マクロ。
///
/// 外部リポジトリ（Out-of-Tree アプリ）からも追加クレート `use` なしで利用できるよう完全衛生パスで展開される。
#[cfg(feature = "cortex-m")]
#[macro_export]
macro_rules! define_preemptive_kernel_boot {
    (
        kernel: $kernel:path,
        on_main: $on_main:path,
        on_fatal_fault: $on_fatal_fault:path $(,)?
    ) => {
        $crate::define_preemptive_kernel_boot!(
            kernel: $kernel,
            on_main: $on_main,
            on_fatal_fault: $on_fatal_fault,
            on_irq: __sunshow_kernel_noop_irq,
        );

        #[cfg(target_arch = "arm")]
        fn __sunshow_kernel_noop_irq(_irqn: u8) {}
    };
    (
        kernel: $kernel:path,
        on_main: $on_main:path,
        on_fatal_fault: $on_fatal_fault:path,
        on_irq: $on_irq:path $(,)?
    ) => {
        #[cfg(target_arch = "arm")]
        fn __sunshow_kernel_systick() {
            $kernel.on_cortex_m_systick();
        }

        #[cfg(target_arch = "arm")]
        fn __sunshow_kernel_svcall() {
            // SAFETY: SVCall 例外ハンドラから直接呼び出される。
            unsafe {
                $kernel.on_cortex_m_svcall();
            }
        }

        #[cfg(target_arch = "arm")]
        fn __sunshow_kernel_pendsv(
            saved_psp: usize,
            saved_fpu_active: bool,
        ) -> $crate::__arch::cortex_m::NextTaskContext {
            $kernel.on_cortex_m_pendsv_ext(saved_psp, saved_fpu_active, $on_fatal_fault)
        }

        #[cfg(target_arch = "arm")]
        fn __sunshow_kernel_mem_manage() {
            // SAFETY: MemManage 例外ハンドラから直接呼び出される。
            unsafe {
                $kernel.on_cortex_m_fault(
                    $crate::FaultKind::MpuAccessViolation,
                    $on_fatal_fault,
                );
            }
        }

        #[cfg(target_arch = "arm")]
        fn __sunshow_kernel_bus_fault() {
            // SAFETY: BusFault 例外ハンドラから直接呼び出される。
            unsafe {
                $kernel.on_cortex_m_fault($crate::FaultKind::BusFault, $on_fatal_fault);
            }
        }

        #[cfg(target_arch = "arm")]
        fn __sunshow_kernel_usage_fault() {
            // SAFETY: UsageFault 例外ハンドラから直接呼び出される。
            unsafe {
                $kernel.on_cortex_m_fault($crate::FaultKind::UsageFault, $on_fatal_fault);
            }
        }

        #[cfg(target_arch = "arm")]
        fn __sunshow_kernel_hard_fault() -> ! {
            // SAFETY: HardFault 例外ハンドラから直接呼び出される。
            unsafe { $kernel.on_cortex_m_hard_fault($on_fatal_fault) }
        }

        $crate::__arch::define_cortex_m_boot!(
            on_main: $on_main,
            on_systick: __sunshow_kernel_systick,
            on_svcall: __sunshow_kernel_svcall,
            on_pendsv: __sunshow_kernel_pendsv,
            on_hard_fault: __sunshow_kernel_hard_fault,
            on_mem_manage: __sunshow_kernel_mem_manage,
            on_bus_fault: __sunshow_kernel_bus_fault,
            on_usage_fault: __sunshow_kernel_usage_fault,
            on_irq: $on_irq,
        );
    };
}
