#![no_std]
//! `sunshow-kernel`: 極小プリエンプティブ・スケジューラ、タスク内 `async` Executor、
//! 統合同期プリミティブ（`AsyncSignal`, `AsyncChannel`）、タイマ管理、固定長メモリプール、
//! および段階的フォルト封じ込めコア。
//!
//! - 原則完全 `no-alloc`（ヒープ 0 バイト）
//! - カーネル内 `panic!` 不使用（すべて `Result` で返却）
//! - `AtomicU64` を使わず 32bit/クリティカルセクションベースで設計し ARMv6-M（Cortex-M0+）に完全対応。

#[cfg(test)]
extern crate std;

pub mod futures;
#[cfg(feature = "syscall")]
pub mod ipc;
pub mod runtime;
pub mod sync;
pub mod timer;

#[doc(hidden)]
pub use sunshow_arch as __arch;

pub use futures::{Either, Join2, Select2, join2, select2};
#[cfg(feature = "syscall")]
pub use ipc::{
    DEFAULT_MAX_IPC_ENDPOINTS, IpcHandle, IpcRecvFuture, IpcSendFuture, IpcSignalWaitFuture,
    IpcSubOp, KernelIpcEndpoint, SyscallDelayFuture, SyscallTimeoutFuture, SyscallTimerReq,
    TimerSubOp, TypedIpcChannel, TypedIpcSignal, noop_syscall_waker, syscall_block_on,
    syscall_delay_ticks, syscall_sleep_until, syscall_wait_notification,
    syscall_wait_until_portable_flag, with_syscall_timeout,
};
#[cfg(all(feature = "syscall", not(target_arch = "avr")))]
pub use ipc::syscall_wait_until_flag;
pub use runtime::{
    ContainedFaultNotice, CriticalCell, DispatchedTask, FatalFaultHook, FaultInbox,
    FaultResolution, FaultStorage, KernelCell, KernelRuntime, PendSvOutcome, PrivilegedKernelCell,
    TaskEntryFn, TaskWakeBinding, idle_task_entry, prepare_arch_task_stack,
};
#[cfg(feature = "cortex-m")]
pub use runtime::{
    classify_fault_snapshot, cortex_m_idle_task, inspect_saved_task_pc, inspect_saved_task_pc_ext,
    prepare_task_stack, prepare_task_stack_with_cushion,
};
#[cfg(feature = "syscall")]
pub use runtime::{
    SyscallNumber, decode_syscall_result, encode_syscall_result, syscall_block_current,
    syscall_copy_checked, syscall_now_ticks, syscall_read_ticks_to_ptr, syscall_sleep_ticks,
    syscall_yield_now,
};
pub use sync::{
    AsyncChannel, AsyncSignal, ChannelRecvFuture, ChannelSendFuture, MutexLockFuture,
    PriorityMutex, PriorityMutexGuard, SignalWaitFuture, WaitQueue,
};
pub use timer::{DEFAULT_MAX_TIMERS, DelayFuture, TimeoutFuture, TimerTable, with_timeout};

use core::future::Future;
use core::mem::MaybeUninit;
use core::pin::Pin;
use core::sync::atomic::Ordering;
use core::task::{Context, Poll, RawWaker, RawWakerVTable, Waker};
#[cfg(feature = "mpu")]
use sunshow_arch::armv8m_mpu::TaskMpuSlots;
pub use sunshow_arch::{
    Arch, CORTEX_M_INITIAL_FRAME_BYTES, PortableAtomicBool, PortableAtomicU8, PrivilegeLevel,
    STACK_PAINT_CANARY, STACK_PAINT_CANARY_BYTE, TaskStackInit, TicklessClock,
    scan_painted_stack_peak_used, scan_painted_stack_peak_used_bytes,
};

/// タスク識別子。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TaskId(pub u8);

/// タスク優先度（数値が小さいほど高優先度：`0` が最高優先度）。
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub struct Priority(pub u8);

/// タスクのライフサイクル状態。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TaskState {
    Ready,
    Running,
    /// イベントやチャネル通知を待機してブロック中。
    Blocked,
    /// 指定 tick 時刻までスリープ中。
    Sleeping { wake_tick: u64 },
    /// MPU 違反またはタスク内パニックにより封じ込め停止された状態。
    Faulted(FaultKind),
}

/// ハードウェア例外・異常の種別（`core::fmt` を使わずコンパクトに記録）。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum FaultKind {
    MpuAccessViolation = 1,
    StackOverflow = 2,
    TaskPanic = 3,
    WatchdogTimeout = 4,
    HardFault = 5,
    BusFault = 6,
    UsageFault = 7,
}

impl FaultKind {
    /// `CrashRecord` 等に保存された `u8` コードから [`FaultKind`] を復元する。
    #[inline]
    pub const fn from_code(code: u8) -> Self {
        match code {
            1 => Self::MpuAccessViolation,
            2 => Self::StackOverflow,
            3 => Self::TaskPanic,
            4 => Self::WatchdogTimeout,
            6 => Self::BusFault,
            7 => Self::UsageFault,
            _ => Self::HardFault,
        }
    }

    /// ログ出力用のコンパクトな静的識別文字列を返す。
    #[inline]
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::MpuAccessViolation => "MpuAccessViolation",
            Self::StackOverflow => "StackOverflow",
            Self::TaskPanic => "TaskPanic",
            Self::WatchdogTimeout => "WatchdogTimeout",
            Self::HardFault => "HardFault",
            Self::BusFault => "BusFault",
            Self::UsageFault => "UsageFault",
        }
    }
}

/// `.uninit` RAM 等へ保存可能な CRC-32 整合性保護付きバイナリクラッシュレコード（28 バイト固定）。
///
/// - `core::fmt` を一切使用せず、`PC`・`LR`・違反アドレス（`MMFAR` / `BFAR` / `PSP`）・`CFSR` を保持する。
/// - コールドブート直後の未初期化 SRAM ゴミやブラウンアウト途中書き込みによる破損を IEEE 802.3 `crc32` で確実に検出・除外する。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(C)]
pub struct CrashRecord {
    pub magic: u32,
    pub program_counter: u32,
    pub link_register: u32,
    pub fault_addr: u32,
    pub cfsr: u32,
    pub task_id: u8,
    pub fault_kind: u8,
    pub reserved: u16,
    pub crc32: u32,
}

impl CrashRecord {
    pub const MAGIC: u32 = 0x5355_4E53; // "SUNS"

    /// 無効（空）状態のゼロ初期化レコードを返す（`.uninit` 静的変数の初期値およびクリア用）。
    #[inline]
    pub const fn empty() -> Self {
        Self {
            magic: 0,
            program_counter: 0,
            link_register: 0,
            fault_addr: 0,
            cfsr: 0,
            task_id: 0,
            fault_kind: 0,
            reserved: 0,
            crc32: 0,
        }
    }

    #[inline]
    const fn crc32_update_u32(mut state: u32, word: u32) -> u32 {
        // Little-endian の 4 バイトを下位ビットから処理する。反転形式では
        // 各バイトを順に XOR する代わりに、シフト前に 1 ワードをまとめて XOR できる。
        state ^= word;
        let mut bit = 0;
        while bit < 32 {
            let mask = 0u32.wrapping_sub(state & 1);
            state = (state >> 1) ^ (0xEDB8_8320 & mask);
            bit += 1;
        }
        state
    }

    /// ペイロード 24 バイトに対する標準 IEEE 802.3 CRC-32 を `const fn` で算出する（ROM テーブル 0 バイト）。
    #[inline]
    pub const fn expected_crc32(&self) -> u32 {
        let meta_word = (self.task_id as u32)
            | ((self.fault_kind as u32) << 8)
            | ((self.reserved as u32) << 16);
        let mut s = 0xFFFF_FFFFu32;
        s = Self::crc32_update_u32(s, self.magic);
        s = Self::crc32_update_u32(s, self.program_counter);
        s = Self::crc32_update_u32(s, self.link_register);
        s = Self::crc32_update_u32(s, self.fault_addr);
        s = Self::crc32_update_u32(s, self.cfsr);
        s = Self::crc32_update_u32(s, meta_word);
        !s
    }

    /// 基本情報（タスク ID・フォルト種別・発生 `PC`）から CRC-32 署名済みレコードを生成する。
    #[inline]
    pub const fn new(task_id: TaskId, fault: FaultKind, pc: u32) -> Self {
        Self::with_details(task_id, fault, pc, 0, 0, 0)
    }

    /// `LR`・違反アドレス・`CFSR` を含む完全な詳細情報から CRC-32 署名済みレコードを生成する。
    #[inline]
    pub const fn with_details(
        task_id: TaskId,
        fault: FaultKind,
        pc: u32,
        lr: u32,
        fault_addr: u32,
        cfsr: u32,
    ) -> Self {
        let mut rec = Self {
            magic: Self::MAGIC,
            program_counter: pc,
            link_register: lr,
            fault_addr,
            cfsr,
            task_id: task_id.0,
            fault_kind: fault as u8,
            reserved: 0,
            crc32: 0,
        };
        rec.crc32 = rec.expected_crc32();
        rec
    }

    /// `MAGIC` および `CRC-32` チェックサムの双方が一致する有効なクラッシュレコードかを検証する。
    #[inline]
    pub const fn is_valid(&self) -> bool {
        self.magic == Self::MAGIC && self.crc32 == self.expected_crc32()
    }

    /// `.uninit` 等に配置された永続クラッシュスロットから volatile 読み出しして検証し、
    /// 次回通常リセット時に古い記録が残留しないよう即座にスロットをゼロクリアする。
    ///
    /// # Safety
    /// `slot` は有効かつ読み書き可能な 4 バイト整列 `CrashRecord` メモリを指していること。
    pub unsafe fn take_from_uninit(slot: *mut Self) -> Option<Self> {
        // SAFETY: 呼び出し元が slot の有効性を保証する。読み取り直後に必ず無効化して二重報告を防ぐ。
        let rec = unsafe {
            let loaded = core::ptr::read_volatile(slot);
            core::ptr::write_volatile(slot, Self::empty());
            loaded
        };
        if rec.is_valid() { Some(rec) } else { None }
    }
}

/// カーネル操作のエラー種別。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum KernelError {
    TaskTableFull,
    InvalidTaskId,
    TaskFaulted,
    ChannelFull,
    ChannelEmpty,
    PoolExhausted,
    InvalidPoolSlot,
    InvalidSyscall,
    /// 非特権タスクがシステムコール引数として自身の MPU 許可領域外・未整列・書き込み不可ポインタを指定した。
    MemoryAccessDenied,
    /// タスク用 MPU プロファイルのアライメント・W^X・重複・スタック包含検証に失敗した。
    InvalidMpuConfig,
    /// `PriorityMutex::try_lock` 時に既に他コンテキストがロックを保持している。
    MutexBusy,
    /// 非同期タイムアウト待機（`with_timeout` 等）が指定 tick 期限を超過した。
    Timeout,
    /// 非同期システムコールポーリングにおいて完了条件未達のため待機登録された（`Poll::Pending` 相当）。
    WouldBlock,
}

/// 単一タスクが同時に個別天井優先度を追跡できる [`PriorityMutex`] の最大保持スロット数。
pub const MAX_HELD_MUTEXES_PER_TASK: usize = 4;

// 空きタスクの Option がゼロ初期値になりやすいよう 0 を使わない。
// メモリ表現には依存せず、判定には列挙値だけを使用する。
#[derive(Debug, Clone, Copy)]
#[repr(u8)]
enum IpcNotification {
    Clear = 1,
    Pending = 2,
}

/// タスク制御ブロック（TCB）。
#[derive(Debug, Clone, Copy)]
pub struct TaskControlBlock {
    /// IPC / 非同期タイマ起床通知。WaitNotification の確認と待機の間の通知を保持する。
    ipc_notification: IpcNotification,
    pub id: TaskId,
    /// タスク生成時に割り当てられた本来の基本優先度。
    pub base_priority: Priority,
    /// スケジューリングに使用される現在の実効優先度（優先度継承中は `<= base_priority` に引き上げられる）。
    pub priority: Priority,
    /// 現在このタスクが保持している [`PriorityMutex`] の数（`0` に戻った時点で `priority = base_priority` へ復元）。
    pub held_mutexes: u8,
    /// 保持中 [`PriorityMutex`] ごとの識別キー（アドレス由来、空きは `0`）。
    pub(crate) mutex_keys: [usize; MAX_HELD_MUTEXES_PER_TASK],
    /// 保持中 [`PriorityMutex`] ごとの現在の最高待機優先度（待機なしは `Priority(u8::MAX)`）。
    pub(crate) mutex_boosts: [Priority; MAX_HELD_MUTEXES_PER_TASK],
    pub privilege: PrivilegeLevel,
    pub state: TaskState,
    pub stack_ptr: usize,
    pub stack_limit: usize,
    /// タスクスタックの上端アドレス（`initial_psp + 64`、スタック使用量算出基準）。
    pub stack_top: usize,
    /// コンテキスト退避時に観測された最小 `PSP`（スタック下方向への最大伸長位置）。
    pub min_stack_ptr: usize,
    /// スタックメモリ実体が [`STACK_PAINT_CANARY`] でペイント済みか（実メモリ走査可否フラグ）。
    pub stack_painted: bool,
    /// 現在スタック上に FPU 拡張フレーム（`S16..S31` + 26-word HW フレーム）が退避されているか。
    #[cfg(feature = "fpu")]
    pub fpu_active: bool,
    /// スケジューラによりディスパッチされた累積回数。
    pub dispatch_count: u32,
    /// このタスクが実行中（`current`）の状態で経過した累積ティック数。
    pub run_ticks: u32,
    /// 非特権タスク固有の動的 PMSAv8 MPU スロット（Region `4..=7` 切替・`SVC` 境界検査用）。
    #[cfg(feature = "mpu")]
    pub mpu_slots: Option<TaskMpuSlots>,
}

impl TaskControlBlock {
    /// 現在このタスクの退避スタック上に FPU 拡張フレームが存在するかを返す（`fpu` feature 無効時は常に `false`）。
    #[inline]
    pub const fn is_fpu_active(&self) -> bool {
        #[cfg(feature = "fpu")]
        {
            self.fpu_active
        }
        #[cfg(not(feature = "fpu"))]
        {
            false
        }
    }

    fn recompute_effective_priority(&mut self) {
        if self.held_mutexes == 0 {
            self.mutex_keys = [0; MAX_HELD_MUTEXES_PER_TASK];
            self.mutex_boosts = [Priority(u8::MAX); MAX_HELD_MUTEXES_PER_TASK];
            self.priority = self.base_priority;
            return;
        }
        let mut eff = self.base_priority;
        for idx in 0..MAX_HELD_MUTEXES_PER_TASK {
            if self.mutex_keys[idx] != 0 && self.mutex_boosts[idx] < eff {
                eff = self.mutex_boosts[idx];
            }
        }
        self.priority = eff;
    }
}

/// 単一タスクの実行統計・優先度継承状態・スタックウォーターマーク診断スナップショット。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TaskDiagSnapshot {
    pub id: TaskId,
    pub base_priority: Priority,
    pub effective_priority: Priority,
    pub privilege: PrivilegeLevel,
    pub has_mpu_isolation: bool,
    pub is_idle: bool,
    pub state: TaskState,
    pub dispatch_count: u32,
    pub run_ticks: u32,
    /// 有効スタック総容量（`stack_top - stack_limit` バイト、未指定時は `0`）。
    pub stack_capacity_bytes: u32,
    /// 直近退避時点（または初期フレーム時点）のスタック使用量（バイト）。
    pub stack_current_bytes: u32,
    /// カナリア走査および最小退避 `PSP` の双方から算出した最大スタック消費量（High-Water Mark、バイト）。
    pub stack_peak_bytes: u32,
}

impl TaskDiagSnapshot {
    /// 最大スタック消費率（`0..=100` %）を FPU および 64-bit 除算不使用で整数算出する。
    #[inline]
    pub const fn stack_peak_percent(&self) -> u8 {
        if self.stack_capacity_bytes == 0 {
            return 0;
        }
        if self.stack_peak_bytes >= self.stack_capacity_bytes {
            return 100;
        }
        let pct = match self.stack_peak_bytes.checked_mul(100) {
            Some(scaled) => scaled / self.stack_capacity_bytes,
            None => {
                let div = self.stack_capacity_bytes / 100;
                if div == 0 {
                    100
                } else {
                    self.stack_peak_bytes / div
                }
            }
        };
        if pct > 100 { 100 } else { pct as u8 }
    }

    /// 残りの安全スタックヘッドルーム（バイト）を返す。
    #[inline]
    pub const fn stack_free_headroom_bytes(&self) -> u32 {
        self.stack_capacity_bytes.saturating_sub(self.stack_peak_bytes)
    }
}

/// カーネル全体の稼働時間・CPU 負荷・Tickless 省電力・フォルト封じ込め診断サマリ。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct KernelDiagSummary {
    pub uptime_ticks: u64,
    pub task_count: u8,
    pub faulted_task_count: u8,
    pub contained_fault_total: u32,
    pub active_timers: u8,
    /// 非 Idle タスクの実稼働累積ティック数。
    pub busy_ticks: u64,
    /// Idle タスクでの省電力待機累積ティック数。
    pub idle_ticks: u64,
    /// CPU 実稼働率（パーミル `0..=1000`、例：`125` = `12.5%`、FPU 不要）。
    pub cpu_busy_permille: u16,
    /// Tickless Idle によって周期割り込みを抑制して省電力スリープした累積ティック数。
    pub tickless_suppressed_ticks: u64,
    /// Tickless 長周期スリープへの突入回数。
    pub tickless_sleep_entries: u32,
}

/// フォルト発生時にカーネルが選択した対処アクション。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FaultAction {
    /// 非特権隔離タスクのみを停止し、他タスクは継続可能。
    TaskContained,
    /// 特権層の異常のため、フェイルセーフフック実行後にシステムリセットが必要。
    SystemResetRequired,
}

/// ティック進行またはタスク起床時のプリエンプション判定結果。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PreemptDecision {
    /// 現在のタスクを継続。
    KeepRunning,
    /// より優先度の高いタスクが起床した、またはタイムスライス満了のため切替要求。
    ContextSwitchNeeded,
}

/// 静的配列ベースの極小優先度付きプリエンプティブ・スケジューラ。
pub struct Scheduler<const MAX_TASKS: usize> {
    tasks: [Option<TaskControlBlock>; MAX_TASKS],
    current: Option<usize>,
    rr_cursor: usize,
    now_ticks: u64,
}

impl<const MAX_TASKS: usize> Default for Scheduler<MAX_TASKS> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const MAX_TASKS: usize> Scheduler<MAX_TASKS> {
    pub const fn new() -> Self {
        Self {
            tasks: [None; MAX_TASKS],
            current: None,
            rr_cursor: 0,
            now_ticks: 0,
        }
    }

    /// 現在のシステムティック数を返す。
    #[inline]
    pub const fn now_ticks(&self) -> u64 {
        self.now_ticks
    }

    /// 指定したタスク ID の現在のタスク制御ブロック（TCB）を参照取得する。
    #[inline]
    pub fn task(&self, id: TaskId) -> Option<TaskControlBlock> {
        self.tasks.get(id.0 as usize).and_then(|slot| *slot)
    }

    /// PendSV コンテキストスイッチ時に退避完了した旧タスクの PSP（スタックポインタ）を更新する。
    /// 当該タスクがすでに `Faulted` 状態の場合は更新せず `Err(KernelError::TaskFaulted)` を返す。
    pub fn save_task_sp(&mut self, id: TaskId, sp: usize) -> Result<(), KernelError> {
        self.save_task_context(id, sp, false)
    }

    /// PendSV コンテキストスイッチ時に退避完了した旧タスクの PSP および FPU フレーム有無を更新する。
    pub fn save_task_context(
        &mut self,
        id: TaskId,
        sp: usize,
        fpu_active: bool,
    ) -> Result<(), KernelError> {
        let Some(Some(tcb)) = self.tasks.get_mut(id.0 as usize) else {
            return Err(KernelError::InvalidTaskId);
        };
        if matches!(tcb.state, TaskState::Faulted(_)) {
            return Err(KernelError::TaskFaulted);
        }
        tcb.stack_ptr = sp;
        if sp != 0 && (tcb.min_stack_ptr == 0 || sp < tcb.min_stack_ptr) {
            tcb.min_stack_ptr = sp;
        }
        #[cfg(feature = "fpu")]
        {
            tcb.fpu_active = fpu_active;
        }
        #[cfg(not(feature = "fpu"))]
        {
            let _ = fpu_active;
        }
        Ok(())
    }

    /// 指定タスクのスタック実体が [`STACK_PAINT_CANARY`] でペイント済みであることをマークする。
    pub fn mark_task_stack_painted(&mut self, id: TaskId, painted: bool) -> Result<(), KernelError> {
        let Some(Some(tcb)) = self.tasks.get_mut(id.0 as usize) else {
            return Err(KernelError::InvalidTaskId);
        };
        tcb.stack_painted = painted;
        Ok(())
    }

    /// 指定タスクに動的 PMSAv8 MPU スロット（Region `4..=7` 用）を設定する。
    #[cfg(feature = "mpu")]
    pub fn set_task_mpu_slots(
        &mut self,
        id: TaskId,
        slots: Option<TaskMpuSlots>,
    ) -> Result<(), KernelError> {
        let Some(Some(tcb)) = self.tasks.get_mut(id.0 as usize) else {
            return Err(KernelError::InvalidTaskId);
        };
        tcb.mpu_slots = slots;
        Ok(())
    }

    /// 新しいタスクを静的テーブルへ登録する。
    pub fn spawn_task(
        &mut self,
        priority: Priority,
        privilege: PrivilegeLevel,
        initial_sp: usize,
    ) -> Result<TaskId, KernelError> {
        self.spawn_task_with_limit(priority, privilege, initial_sp, 0)
    }

    /// スタック下限ガード（ARMv8-M `PSPLIM` 等）を指定して新しいタスクを静的テーブルへ登録する。
    pub fn spawn_task_with_limit(
        &mut self,
        priority: Priority,
        privilege: PrivilegeLevel,
        initial_sp: usize,
        stack_limit: usize,
    ) -> Result<TaskId, KernelError> {
        self.spawn_task_with_stack(
            priority,
            privilege,
            TaskStackInit::new(
                initial_sp,
                stack_limit,
                initial_sp.saturating_add(CORTEX_M_INITIAL_FRAME_BYTES),
            ),
        )
    }

    /// アーキテクチャ中立の [`TaskStackInit`]（正確な `initial_sp` / `stack_limit` / `stack_top`）でタスクを登録する。
    pub fn spawn_task_with_stack(
        &mut self,
        priority: Priority,
        privilege: PrivilegeLevel,
        stack: TaskStackInit,
    ) -> Result<TaskId, KernelError> {
        for (idx, slot) in self.tasks.iter_mut().enumerate() {
            if slot.is_none() {
                let id = TaskId(idx as u8);
                *slot = Some(TaskControlBlock {
                    ipc_notification: IpcNotification::Clear,
                    id,
                    base_priority: priority,
                    priority,
                    held_mutexes: 0,
                    mutex_keys: [0; MAX_HELD_MUTEXES_PER_TASK],
                    mutex_boosts: [Priority(u8::MAX); MAX_HELD_MUTEXES_PER_TASK],
                    privilege,
                    state: TaskState::Ready,
                    stack_ptr: stack.initial_sp,
                    stack_limit: stack.stack_limit,
                    stack_top: stack.stack_top,
                    min_stack_ptr: stack.initial_sp,
                    stack_painted: false,
                    #[cfg(feature = "fpu")]
                    fpu_active: false,
                    dispatch_count: 0,
                    run_ticks: 0,
                    #[cfg(feature = "mpu")]
                    mpu_slots: None,
                });
                return Ok(id);
            }
        }
        Err(KernelError::TaskTableFull)
    }

    /// スタック下限ガードおよびタスク固有動的 MPU スロットを指定して新しいタスクを登録する。
    #[cfg(feature = "mpu")]
    pub fn spawn_task_full(
        &mut self,
        priority: Priority,
        privilege: PrivilegeLevel,
        initial_sp: usize,
        stack_limit: usize,
        mpu_slots: Option<TaskMpuSlots>,
    ) -> Result<TaskId, KernelError> {
        self.spawn_task_with_stack_and_mpu(
            priority,
            privilege,
            TaskStackInit::new(
                initial_sp,
                stack_limit,
                initial_sp.saturating_add(CORTEX_M_INITIAL_FRAME_BYTES),
            ),
            mpu_slots,
        )
    }

    /// [`TaskStackInit`] およびタスク固有動的 MPU スロットを指定して新しいタスクを登録する。
    #[cfg(feature = "mpu")]
    pub fn spawn_task_with_stack_and_mpu(
        &mut self,
        priority: Priority,
        privilege: PrivilegeLevel,
        stack: TaskStackInit,
        mpu_slots: Option<TaskMpuSlots>,
    ) -> Result<TaskId, KernelError> {
        let id = self.spawn_task_with_stack(priority, privilege, stack)?;
        self.set_task_mpu_slots(id, mpu_slots)?;
        Ok(id)
    }

    /// [`PriorityMutex`] 獲得時にオーナーの保持カウントをインクリメントする（キー省略互換版）。
    pub fn on_mutex_acquired(&mut self, owner: TaskId) -> Result<(), KernelError> {
        let _ = self.on_mutex_acquired_keyed(owner, 0, None)?;
        Ok(())
    }

    /// [`PriorityMutex`] 獲得時にオーナーの保持スロットを記録し、既存ウェイタがいれば即座に優先度天井を反映する。
    pub fn on_mutex_acquired_keyed(
        &mut self,
        owner: TaskId,
        mutex_key: usize,
        initial_ceiling: Option<Priority>,
    ) -> Result<PreemptDecision, KernelError> {
        let current_prio = self
            .current
            .and_then(|c| self.tasks.get(c))
            .and_then(|opt| opt.as_ref())
            .map(|t| t.priority);

        let Some(Some(tcb)) = self.tasks.get_mut(owner.0 as usize) else {
            return Err(KernelError::InvalidTaskId);
        };
        if matches!(tcb.state, TaskState::Faulted(_)) {
            return Err(KernelError::TaskFaulted);
        }
        tcb.held_mutexes = tcb.held_mutexes.saturating_add(1);
        let ceiling_val = initial_ceiling.unwrap_or(Priority(u8::MAX));

        if mutex_key != 0 {
            let mut recorded = false;
            for idx in 0..MAX_HELD_MUTEXES_PER_TASK {
                if tcb.mutex_keys[idx] == mutex_key || tcb.mutex_keys[idx] == 0 {
                    tcb.mutex_keys[idx] = mutex_key;
                    tcb.mutex_boosts[idx] = ceiling_val;
                    recorded = true;
                    break;
                }
            }
            if !recorded && ceiling_val < tcb.priority {
                tcb.priority = ceiling_val;
            }
        }

        let prev_prio = tcb.priority;
        if (tcb.held_mutexes as usize) <= MAX_HELD_MUTEXES_PER_TASK && mutex_key != 0 {
            tcb.recompute_effective_priority();
        } else if ceiling_val < tcb.priority {
            tcb.priority = ceiling_val;
        }

        if tcb.priority < prev_prio && tcb.state == TaskState::Ready {
            return match current_prio {
                Some(curr_p) if tcb.priority < curr_p => Ok(PreemptDecision::ContextSwitchNeeded),
                None => Ok(PreemptDecision::ContextSwitchNeeded),
                _ => Ok(PreemptDecision::KeepRunning),
            };
        }
        Ok(PreemptDecision::KeepRunning)
    }

    /// 優先度継承（Priority Inheritance）：ロック保持中の `owner` に対し、待機中タスクの優先度 `waiter_prio` が
    /// より高い（数値が小さい）場合のみ実効優先度を一時的に引き上げ、プリエンプション要否を返す。
    pub fn inherit_priority(
        &mut self,
        owner: TaskId,
        waiter_prio: Priority,
    ) -> Result<PreemptDecision, KernelError> {
        let current_prio = self
            .current
            .and_then(|c| self.tasks.get(c))
            .and_then(|opt| opt.as_ref())
            .map(|t| t.priority);

        let Some(Some(tcb)) = self.tasks.get_mut(owner.0 as usize) else {
            return Err(KernelError::InvalidTaskId);
        };
        if matches!(tcb.state, TaskState::Faulted(_)) {
            return Err(KernelError::TaskFaulted);
        }

        if waiter_prio < tcb.priority {
            tcb.priority = waiter_prio;
            if tcb.state == TaskState::Ready {
                return match current_prio {
                    Some(curr_p) if waiter_prio < curr_p => {
                        Ok(PreemptDecision::ContextSwitchNeeded)
                    }
                    None => Ok(PreemptDecision::ContextSwitchNeeded),
                    _ => Ok(PreemptDecision::KeepRunning),
                };
            }
        }
        Ok(PreemptDecision::KeepRunning)
    }

    /// 指定 [`PriorityMutex`] (`mutex_key`) の現在の最高待機優先度 `highest_waiter` を `owner` に同期する。
    ///
    /// - 高優先度ウェイタ新規到着時は `owner` の実効優先度を即座に引き上げる。
    /// - ウェイタのタイムアウト／途中キャンセル（`Drop`）時は他保持 Mutex の天井と `base_priority` から
    ///   正確な実効優先度を再計算して降格させ、より高優先度の `Ready` タスクがいればプリエンプションを要求する。
    pub fn sync_mutex_ceiling(
        &mut self,
        owner: TaskId,
        mutex_key: usize,
        highest_waiter: Option<Priority>,
    ) -> Result<PreemptDecision, KernelError> {
        let owner_idx = owner.0 as usize;
        let current_prio = self
            .current
            .and_then(|c| self.tasks.get(c))
            .and_then(|opt| opt.as_ref())
            .map(|t| t.priority);

        let (prev_prio, new_prio, owner_state) = {
            let Some(Some(tcb)) = self.tasks.get_mut(owner_idx) else {
                return Err(KernelError::InvalidTaskId);
            };
            if matches!(tcb.state, TaskState::Faulted(_)) {
                return Err(KernelError::TaskFaulted);
            };
            let prev = tcb.priority;
            let ceiling = highest_waiter.unwrap_or(Priority(u8::MAX));

            let mut matched = false;
            if mutex_key != 0 {
                for idx in 0..MAX_HELD_MUTEXES_PER_TASK {
                    if tcb.mutex_keys[idx] == mutex_key {
                        tcb.mutex_boosts[idx] = ceiling;
                        matched = true;
                        break;
                    }
                }
            }

            if matched && (tcb.held_mutexes as usize) <= MAX_HELD_MUTEXES_PER_TASK {
                tcb.recompute_effective_priority();
            } else if ceiling < tcb.priority {
                tcb.priority = ceiling;
            }
            (prev, tcb.priority, tcb.state)
        };

        if new_prio < prev_prio && owner_state == TaskState::Ready {
            return match current_prio {
                Some(curr_p) if new_prio < curr_p => Ok(PreemptDecision::ContextSwitchNeeded),
                None => Ok(PreemptDecision::ContextSwitchNeeded),
                _ => Ok(PreemptDecision::KeepRunning),
            };
        }

        if new_prio > prev_prio && self.current == Some(owner_idx) {
            for tcb in self.tasks.iter().flatten() {
                if tcb.id != owner && tcb.state == TaskState::Ready && tcb.priority <= new_prio {
                    return Ok(PreemptDecision::ContextSwitchNeeded);
                }
            }
        }
        Ok(PreemptDecision::KeepRunning)
    }

    /// [`PriorityMutex`] 解放時に保持カウントを減算し、`0` になった時点で実効優先度を `base_priority` へ復元する。
    pub fn on_mutex_released(&mut self, owner: TaskId) -> Result<PreemptDecision, KernelError> {
        self.on_mutex_released_keyed(owner, 0)
    }

    /// [`PriorityMutex`] (`mutex_key`) 解放時に当該ロックの優先度天井を解除し、残存保持ロックの天井と `base_priority` から
    /// 実効優先度を再計算する。複数ロック保持中の部分アンロックでも過剰な優先度保持（逆転）が発生しない。
    pub fn on_mutex_released_keyed(
        &mut self,
        owner: TaskId,
        mutex_key: usize,
    ) -> Result<PreemptDecision, KernelError> {
        let owner_idx = owner.0 as usize;
        let (restored_prio, lowered) = {
            let Some(Some(tcb)) = self.tasks.get_mut(owner_idx) else {
                return Err(KernelError::InvalidTaskId);
            };
            let prev = tcb.priority;
            tcb.held_mutexes = tcb.held_mutexes.saturating_sub(1);
            if mutex_key != 0 {
                for idx in 0..MAX_HELD_MUTEXES_PER_TASK {
                    if tcb.mutex_keys[idx] == mutex_key {
                        tcb.mutex_keys[idx] = 0;
                        tcb.mutex_boosts[idx] = Priority(u8::MAX);
                        break;
                    }
                }
            }
            if tcb.held_mutexes == 0
                || (mutex_key != 0 && (tcb.held_mutexes as usize) <= MAX_HELD_MUTEXES_PER_TASK)
            {
                tcb.recompute_effective_priority();
            }
            (tcb.priority, tcb.priority > prev)
        };

        if lowered && self.current == Some(owner_idx) {
            for tcb in self.tasks.iter().flatten() {
                if tcb.id != owner && tcb.state == TaskState::Ready && tcb.priority <= restored_prio
                {
                    return Ok(PreemptDecision::ContextSwitchNeeded);
                }
            }
        }
        Ok(PreemptDecision::KeepRunning)
    }

    /// 指定タスクを tick 数だけスリープ状態に遷移させる。
    pub fn sleep_task(&mut self, id: TaskId, duration_ticks: u64) -> Result<(), KernelError> {
        let idx = id.0 as usize;
        let wake_tick = self.now_ticks.saturating_add(duration_ticks);
        let Some(Some(tcb)) = self.tasks.get_mut(idx) else {
            return Err(KernelError::InvalidTaskId);
        };
        if matches!(tcb.state, TaskState::Faulted(_)) {
            return Err(KernelError::TaskFaulted);
        }
        tcb.state = if duration_ticks == 0 {
            TaskState::Ready
        } else {
            TaskState::Sleeping { wake_tick }
        };
        if self.current == Some(idx) && duration_ticks > 0 {
            self.current = None;
        }
        Ok(())
    }

    /// 指定タスクをイベント待機（`Blocked`）へ遷移させる。
    pub fn block_task(&mut self, id: TaskId) -> Result<(), KernelError> {
        let idx = id.0 as usize;
        let Some(Some(tcb)) = self.tasks.get_mut(idx) else {
            return Err(KernelError::InvalidTaskId);
        };
        if matches!(tcb.state, TaskState::Faulted(_)) {
            return Err(KernelError::TaskFaulted);
        }
        tcb.state = TaskState::Blocked;
        if self.current == Some(idx) {
            self.current = None;
        }
        Ok(())
    }

    /// `Blocked` または `Sleeping` のタスクを起床（`Ready`）させ、プリエンプション要否を返す。
    pub fn wake_task(&mut self, id: TaskId) -> Result<PreemptDecision, KernelError> {
        let idx = id.0 as usize;
        let current_prio = self
            .current
            .and_then(|c| self.tasks.get(c))
            .and_then(|opt| opt.as_ref())
            .map(|t| t.priority);

        let Some(Some(tcb)) = self.tasks.get_mut(idx) else {
            return Err(KernelError::InvalidTaskId);
        };
        if matches!(tcb.state, TaskState::Faulted(_)) {
            return Err(KernelError::TaskFaulted);
        }
        tcb.state = TaskState::Ready;
        let woken_prio = tcb.priority;

        match current_prio {
            Some(curr_p) if woken_prio < curr_p => Ok(PreemptDecision::ContextSwitchNeeded),
            None => Ok(PreemptDecision::ContextSwitchNeeded),
            _ => Ok(PreemptDecision::KeepRunning),
        }
    }

    /// 指定タスクにカーネル IPC／非同期タイマ起床通知フラグを立て、`Blocked` / `Sleeping` 中であれば `Ready` へ起床させる。
    pub fn mark_ipc_notified(&mut self, id: TaskId) -> Result<PreemptDecision, KernelError> {
        let idx = id.0 as usize;
        let current_prio = self
            .current
            .and_then(|c| self.tasks.get(c))
            .and_then(|opt| opt.as_ref())
            .map(|t| t.priority);

        let Some(Some(tcb)) = self.tasks.get_mut(idx) else {
            return Err(KernelError::InvalidTaskId);
        };
        if matches!(tcb.state, TaskState::Faulted(_)) {
            return Err(KernelError::TaskFaulted);
        }
        tcb.ipc_notification = IpcNotification::Pending;
        if matches!(tcb.state, TaskState::Blocked | TaskState::Sleeping { .. }) {
            tcb.state = TaskState::Ready;
            let woken_prio = tcb.priority;
            return match current_prio {
                Some(curr_p) if woken_prio < curr_p => Ok(PreemptDecision::ContextSwitchNeeded),
                None => Ok(PreemptDecision::ContextSwitchNeeded),
                _ => Ok(PreemptDecision::KeepRunning),
            };
        }
        Ok(PreemptDecision::KeepRunning)
    }

    /// カーネル IPC／タイマ通知（またはユーザーフラグ `already_signaled`）をアトミックに検査・消費し、
    /// 未通知の場合のみ指定タスクを `Blocked` または `Sleeping(timeout)` に遷移させる。
    pub fn consume_or_wait_ipc_notification(
        &mut self,
        id: TaskId,
        already_signaled: bool,
        timeout_ticks: Option<u64>,
    ) -> Result<PreemptDecision, KernelError> {
        let idx = id.0 as usize;
        let Some(Some(tcb)) = self.tasks.get_mut(idx) else {
            return Err(KernelError::InvalidTaskId);
        };
        if matches!(tcb.state, TaskState::Faulted(_)) {
            return Err(KernelError::TaskFaulted);
        }
        if matches!(tcb.ipc_notification, IpcNotification::Pending) || already_signaled {
            tcb.ipc_notification = IpcNotification::Clear;
            return Ok(PreemptDecision::KeepRunning);
        }
        match timeout_ticks {
            Some(0) => Ok(PreemptDecision::KeepRunning),
            Some(ticks) => {
                self.sleep_task(id, ticks)?;
                Ok(PreemptDecision::ContextSwitchNeeded)
            }
            None => {
                self.block_task(id)?;
                Ok(PreemptDecision::ContextSwitchNeeded)
            }
        }
    }

    /// システムタイマ割り込み（SysTick 等）で 1 tick 進め、期限到来タスクを起床させる。
    #[inline]
    pub fn on_tick(&mut self) -> PreemptDecision {
        self.advance_ticks(1)
    }

    /// 指定した `elapsed_ticks` 分だけシステム時刻を進め、期限到来タスクを一括起床させる（Tickless Idle 復帰対応）。
    pub fn advance_ticks(&mut self, elapsed_ticks: u64) -> PreemptDecision {
        if elapsed_ticks == 0 {
            return PreemptDecision::KeepRunning;
        }
        self.now_ticks = self.now_ticks.wrapping_add(elapsed_ticks);
        let now = self.now_ticks;

        if let Some(curr_idx) = self.current
            && let Some(Some(curr_tcb)) = self.tasks.get_mut(curr_idx)
        {
            let delta = if elapsed_ticks > (u32::MAX as u64) {
                u32::MAX
            } else {
                elapsed_ticks as u32
            };
            curr_tcb.run_ticks = curr_tcb.run_ticks.saturating_add(delta);
        }

        let current_prio = self
            .current
            .and_then(|c| self.tasks.get(c))
            .and_then(|opt| opt.as_ref())
            .map(|t| t.priority);

        let mut need_switch = current_prio.is_none();

        for tcb in self.tasks.iter_mut().flatten() {
            match tcb.state {
                TaskState::Sleeping { wake_tick } if now >= wake_tick => {
                    tcb.state = TaskState::Ready;
                    if let Some(curr_p) = current_prio
                        && tcb.priority <= curr_p
                    {
                        need_switch = true;
                    }
                }
                TaskState::Ready => {
                    // 同優先度タスクが存在する場合はタイムスライス（ラウンドロビン）切替を許可
                    if let Some(curr_p) = current_prio
                        && tcb.priority <= curr_p
                    {
                        need_switch = true;
                    }
                }
                _ => {}
            }
        }

        if need_switch {
            PreemptDecision::ContextSwitchNeeded
        } else {
            PreemptDecision::KeepRunning
        }
    }

    /// Tickless Idle 省電力制御用：次にいずれかのタスク（`ignore_idle` を除く）が実行可能になるまでの最短残り tick 数を返す。
    ///
    /// - すでに `Running` または `Ready` の非 Idle タスクが存在する場合は `Some(0)`
    /// - `Sleeping` タスクが存在する場合は最短の残り tick 数 `Some(delta)`
    /// - 全非 Idle タスクが `Blocked` / `Faulted` の場合は `None`（外部割り込みまで無期限スリープ可）
    pub fn next_wake_ticks(&self, ignore_idle: Option<TaskId>) -> Option<u64> {
        let mut earliest: Option<u64> = None;
        for tcb in self.tasks.iter().flatten() {
            if Some(tcb.id) == ignore_idle {
                continue;
            }
            match tcb.state {
                TaskState::Running | TaskState::Ready => return Some(0),
                TaskState::Sleeping { wake_tick } => {
                    let rem = wake_tick.saturating_sub(self.now_ticks);
                    earliest = Some(match earliest {
                        Some(prev) if prev <= rem => prev,
                        _ => rem,
                    });
                }
                TaskState::Blocked | TaskState::Faulted(_) => {}
            }
        }
        earliest
    }

    /// 次に実行すべき最高優先度のタスクを選択する（同優先度はラウンドロビン）。
    pub fn select_next(&mut self) -> Option<TaskId> {
        if MAX_TASKS == 0 {
            return None;
        }

        if let Some(curr_idx) = self.current
            && let Some(Some(tcb)) = self.tasks.get_mut(curr_idx)
            && matches!(tcb.state, TaskState::Running)
        {
            tcb.state = TaskState::Ready;
        }

        let mut best_idx: Option<usize> = None;
        let mut best_prio = Priority(u8::MAX);

        for offset in 0..MAX_TASKS {
            let idx = (self.rr_cursor.wrapping_add(offset)) % MAX_TASKS;
            if let Some(Some(tcb)) = self.tasks.get(idx)
                && matches!(tcb.state, TaskState::Ready)
                && (best_idx.is_none() || tcb.priority < best_prio)
            {
                best_prio = tcb.priority;
                best_idx = Some(idx);
            }
        }

        if let Some(chosen) = best_idx
            && let Some(Some(tcb)) = self.tasks.get_mut(chosen)
        {
            tcb.state = TaskState::Running;
            tcb.dispatch_count = tcb.dispatch_count.wrapping_add(1);
            self.current = Some(chosen);
            self.rr_cursor = (chosen.wrapping_add(1)) % MAX_TASKS;
            return Some(tcb.id);
        }

        self.current = None;
        None
    }

    /// 異常が発生したタスクへの段階的フォルト処理を適用する。
    pub fn report_fault(
        &mut self,
        id: TaskId,
        fault: FaultKind,
        pc: u32,
    ) -> Result<(FaultAction, CrashRecord), KernelError> {
        self.report_fault_detailed(id, fault, pc, 0, 0, 0)
    }

    /// `LR`・違反アドレス・`CFSR` 詳細情報を含めて異常タスクへの段階的フォルト処理を適用する。
    pub fn report_fault_detailed(
        &mut self,
        id: TaskId,
        fault: FaultKind,
        pc: u32,
        lr: u32,
        fault_addr: u32,
        cfsr: u32,
    ) -> Result<(FaultAction, CrashRecord), KernelError> {
        let idx = id.0 as usize;
        let Some(Some(tcb)) = self.tasks.get_mut(idx) else {
            return Err(KernelError::InvalidTaskId);
        };

        tcb.state = TaskState::Faulted(fault);
        tcb.ipc_notification = IpcNotification::Clear;
        tcb.held_mutexes = 0;
        tcb.recompute_effective_priority();
        if self.current == Some(idx) {
            self.current = None;
        }

        let record = CrashRecord::with_details(id, fault, pc, lr, fault_addr, cfsr);
        let action = match tcb.privilege {
            PrivilegeLevel::Unprivileged => FaultAction::TaskContained,
            PrivilegeLevel::Privileged => FaultAction::SystemResetRequired,
        };
        Ok((action, record))
    }

    /// `Faulted` 状態の隔離タスクを初期スタックポインタで再起動（`Ready` 復帰）させる。
    pub fn restart_faulted_task(&mut self, id: TaskId, reset_sp: usize) -> Result<(), KernelError> {
        let idx = id.0 as usize;
        let Some(Some(tcb)) = self.tasks.get_mut(idx) else {
            return Err(KernelError::InvalidTaskId);
        };
        tcb.stack_ptr = reset_sp;
        tcb.stack_top = reset_sp.saturating_add(CORTEX_M_INITIAL_FRAME_BYTES);
        tcb.min_stack_ptr = reset_sp;
        #[cfg(feature = "fpu")]
        {
            tcb.fpu_active = false;
        }
        tcb.ipc_notification = IpcNotification::Clear;
        tcb.held_mutexes = 0;
        tcb.recompute_effective_priority();
        tcb.state = TaskState::Ready;
        Ok(())
    }

    /// `Faulted` 状態の隔離タスクを初期スタックポインタおよびスタック下限ガードで再起動し、プリエンプション要否を返す。
    /// 再初期化スタックは標準 16-word 整数フレームであるため、`fpu_active` と優先度継承状態も確実にリセットする。
    pub fn restart_faulted_task_with_limit(
        &mut self,
        id: TaskId,
        reset_sp: usize,
        stack_limit: usize,
    ) -> Result<PreemptDecision, KernelError> {
        self.restart_faulted_task_with_stack(
            id,
            TaskStackInit::new(
                reset_sp,
                stack_limit,
                reset_sp.saturating_add(CORTEX_M_INITIAL_FRAME_BYTES),
            ),
        )
    }

    /// `Faulted` 状態の隔離タスクをアーキテクチャ中立の [`TaskStackInit`] で再起動し、プリエンプション要否を返す。
    pub fn restart_faulted_task_with_stack(
        &mut self,
        id: TaskId,
        stack: TaskStackInit,
    ) -> Result<PreemptDecision, KernelError> {
        let idx = id.0 as usize;
        let current_prio = self
            .current
            .and_then(|c| self.tasks.get(c))
            .and_then(|opt| opt.as_ref())
            .map(|t| t.priority);

        let Some(Some(tcb)) = self.tasks.get_mut(idx) else {
            return Err(KernelError::InvalidTaskId);
        };
        tcb.stack_ptr = stack.initial_sp;
        tcb.stack_limit = stack.stack_limit;
        tcb.stack_top = stack.stack_top;
        tcb.min_stack_ptr = stack.initial_sp;
        #[cfg(feature = "fpu")]
        {
            tcb.fpu_active = false;
        }
        tcb.ipc_notification = IpcNotification::Clear;
        tcb.held_mutexes = 0;
        tcb.recompute_effective_priority();
        tcb.state = TaskState::Ready;
        let restarted_prio = tcb.priority;

        match current_prio {
            Some(curr_p) if restarted_prio < curr_p => Ok(PreemptDecision::ContextSwitchNeeded),
            None => Ok(PreemptDecision::ContextSwitchNeeded),
            _ => Ok(PreemptDecision::KeepRunning),
        }
    }
}

/// タスク（スレッド）内で動作する、`alloc` 不使用の極小 `async/await` Executor 起床フラグ。
pub struct AtomicWakeFlag {
    woken: PortableAtomicBool,
}

impl Default for AtomicWakeFlag {
    fn default() -> Self {
        Self::new()
    }
}

impl AtomicWakeFlag {
    pub const fn new() -> Self {
        Self {
            woken: PortableAtomicBool::new(true),
        }
    }

    pub fn wake(&self) {
        self.woken.store(true, Ordering::Release);
    }

    /// 起床通知が立っている場合のみ `Future` を 1 ステップ `poll` する。
    pub fn poll_if_woken<F: Future>(&self, future: Pin<&mut F>) -> Option<Poll<F::Output>> {
        if !self.woken.swap(false, Ordering::AcqRel) {
            return None;
        }
        let waker = self.as_waker();
        let mut cx = Context::from_waker(&waker);
        Some(future.poll(&mut cx))
    }

    /// 2つの独立した `Future` を単一タスクスタック上で相乗りポーリングするヘルパ（省 RAM 並行 I/O）。
    pub fn poll_pair_if_woken<F1: Future, F2: Future>(
        &self,
        f1: Pin<&mut F1>,
        f2: Pin<&mut F2>,
    ) -> Option<(Poll<F1::Output>, Poll<F2::Output>)> {
        if !self.woken.swap(false, Ordering::AcqRel) {
            return None;
        }
        let waker = self.as_waker();
        let mut cx = Context::from_waker(&waker);
        Some((f1.poll(&mut cx), f2.poll(&mut cx)))
    }

    pub fn as_waker(&self) -> Waker {
        const VTABLE: RawWakerVTable = RawWakerVTable::new(
            |data| RawWaker::new(data, &VTABLE),
            |data| {
                // SAFETY: data は `AtomicWakeFlag` への有効な共有参照ポインタ。
                let flag = unsafe { &*(data as *const AtomicWakeFlag) };
                flag.wake();
            },
            |data| {
                // SAFETY: data は `AtomicWakeFlag` への有効な共有参照ポインタ。
                let flag = unsafe { &*(data as *const AtomicWakeFlag) };
                flag.wake();
            },
            |_| {},
        );
        let raw = RawWaker::new(self as *const Self as *const (), &VTABLE);
        // SAFETY: VTABLE の各関数は割り込み安全な `PortableAtomicBool` のみを操作し、契約を満たす。
        unsafe { Waker::from_raw(raw) }
    }
}

/// ヒープを一切使わない固定長リングバッファチャネル（断片化ゼロ・`O(1)` 操作）。
pub struct FixedChannel<T: Copy, const N: usize> {
    buf: [Option<T>; N],
    head: usize,
    tail: usize,
    len: usize,
}

impl<T: Copy, const N: usize> Default for FixedChannel<T, N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<T: Copy, const N: usize> FixedChannel<T, N> {
    pub const fn new() -> Self {
        Self {
            buf: [None; N],
            head: 0,
            tail: 0,
            len: 0,
        }
    }

    #[inline]
    pub const fn capacity(&self) -> usize {
        N
    }

    #[inline]
    pub const fn len(&self) -> usize {
        self.len
    }

    #[inline]
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }

    #[inline]
    pub const fn is_full(&self) -> bool {
        N == 0 || self.len >= N
    }

    pub fn try_send(&mut self, item: T) -> Result<(), KernelError> {
        if self.is_full() {
            return Err(KernelError::ChannelFull);
        }
        if let Some(slot) = self.buf.get_mut(self.tail) {
            *slot = Some(item);
            self.tail = (self.tail + 1) % N;
            self.len += 1;
            Ok(())
        } else {
            Err(KernelError::ChannelFull)
        }
    }

    pub fn try_recv(&mut self) -> Result<T, KernelError> {
        if self.len == 0 {
            return Err(KernelError::ChannelEmpty);
        }
        if let Some(slot) = self.buf.get_mut(self.head)
            && let Some(item) = slot.take()
        {
            self.head = (self.head + 1) % N;
            self.len -= 1;
            return Ok(item);
        }
        Err(KernelError::ChannelEmpty)
    }
}

/// メモリ断片化ゼロ・単方向フリーリスト方式による真の `O(1)` 固定長ブロックプール（Memory Slab）。
///
/// - `MaybeUninit<T>` ベースのため初期ダミー値不要（[`FixedSlab::uninit`] で `.bss` セクション配置および非 `Copy` 型に対応）
/// - 既存の [`FixedSlab::new`] API とも完全互換を維持
pub struct FixedSlab<T, const N: usize> {
    slots: [MaybeUninit<T>; N],
    next_free: [usize; N],
    in_use: [bool; N],
    free_head: usize,
    free_count: usize,
}

impl<T, const N: usize> Default for FixedSlab<T, N> {
    fn default() -> Self {
        Self::uninit()
    }
}

impl<T, const N: usize> FixedSlab<T, N> {
    const NONE: usize = usize::MAX;

    /// 初期値を実体化せず（`.bss` 配置可能）、真の `O(1)` フリーリストを構築する。
    pub const fn uninit() -> Self {
        let mut next_free = [0usize; N];
        let mut i = 0;
        while i < N {
            next_free[i] = if i + 1 < N { i + 1 } else { Self::NONE };
            i += 1;
        }
        Self {
            slots: [const { MaybeUninit::uninit() }; N],
            next_free,
            in_use: [false; N],
            free_head: if N > 0 { 0 } else { Self::NONE },
            free_count: N,
        }
    }

    /// 後方互換コンストラクタ（引数 `_init_val` は型推論補助用であり、内部は `MaybeUninit` フリーリストで初期化）。
    pub const fn new(_init_val: T) -> Self
    where
        T: Copy,
    {
        Self::uninit()
    }

    #[inline]
    pub const fn capacity(&self) -> usize {
        N
    }

    #[inline]
    pub const fn available(&self) -> usize {
        self.free_count
    }

    /// フリーリスト先頭から `O(1)`（ループ探索なし）で空きスロットを 1 つ確保し、ハンドルを返す。
    pub fn alloc(&mut self, value: T) -> Result<usize, KernelError> {
        let idx = self.free_head;
        if idx == Self::NONE || idx >= N {
            return Err(KernelError::PoolExhausted);
        }
        self.free_head = self.next_free[idx];
        self.next_free[idx] = Self::NONE;
        self.in_use[idx] = true;
        self.free_count -= 1;
        self.slots[idx].write(value);
        Ok(idx)
    }

    /// 確保中スロットへの共有参照を `O(1)` で取得する。
    pub fn get(&self, handle: usize) -> Result<&T, KernelError> {
        if self.in_use.get(handle) == Some(&true)
            && let Some(slot) = self.slots.get(handle)
        {
            // SAFETY: `in_use[handle] == true` により `alloc` で初期化済みであることが保証されている。
            return Ok(unsafe { slot.assume_init_ref() });
        }
        Err(KernelError::InvalidPoolSlot)
    }

    /// 確保中スロットへの可変参照を `O(1)` で取得する。
    pub fn get_mut(&mut self, handle: usize) -> Result<&mut T, KernelError> {
        if self.in_use.get(handle) == Some(&true)
            && let Some(slot) = self.slots.get_mut(handle)
        {
            // SAFETY: `in_use[handle] == true` により `alloc` で初期化済みであることが保証されている。
            return Ok(unsafe { slot.assume_init_mut() });
        }
        Err(KernelError::InvalidPoolSlot)
    }

    /// 確保中スロットを `O(1)` で解放してフリーリスト先頭へ返却し、保持していた値をムーブ返却する。
    pub fn free(&mut self, handle: usize) -> Result<T, KernelError> {
        let Some(used) = self.in_use.get_mut(handle) else {
            return Err(KernelError::InvalidPoolSlot);
        };
        if !*used {
            return Err(KernelError::InvalidPoolSlot);
        }
        *used = false;
        self.next_free[handle] = self.free_head;
        self.free_head = handle;
        self.free_count += 1;
        // SAFETY: 直前まで `*used == true` で有効値を保持しており、`*used = false` により二重読み出しされない。
        Ok(unsafe { self.slots[handle].assume_init_read() })
    }
}

impl<T, const N: usize> Drop for FixedSlab<T, N> {
    fn drop(&mut self) {
        for (idx, &used) in self.in_use.iter().enumerate() {
            if used {
                // SAFETY: `in_use[idx] == true` のスロットのみ明示的にドロップする。
                unsafe {
                    self.slots[idx].assume_init_drop();
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::pin::pin;
    #[cfg(feature = "cortex-m")]
    use core::sync::atomic::AtomicBool;
    use sunshow_arch::HostArch;

    #[test]
    fn ipc_notification_survives_dispatch_is_consumed_once_and_clears_on_restart() {
        use PreemptDecision::{ContextSwitchNeeded, KeepRunning};

        let mut scheduler = Scheduler::<1>::new();
        let task = scheduler
            .spawn_task(Priority(1), PrivilegeLevel::Unprivileged, 0x1000)
            .unwrap();
        assert_eq!(scheduler.select_next(), Some(task));
        for timeout in [None, Some(20)] {
            assert_eq!(
                scheduler.consume_or_wait_ipc_notification(task, false, timeout),
                Ok(ContextSwitchNeeded)
            );
            assert_eq!(scheduler.mark_ipc_notified(task), Ok(ContextSwitchNeeded));
            assert_eq!(scheduler.select_next(), Some(task));
            assert_eq!(
                scheduler.consume_or_wait_ipc_notification(task, false, None),
                Ok(KeepRunning)
            );
            assert_eq!(scheduler.task(task).unwrap().state, TaskState::Running);
        }
        scheduler.mark_ipc_notified(task).unwrap();
        scheduler.report_fault(task, FaultKind::TaskPanic, 0).unwrap();
        assert_eq!(scheduler.mark_ipc_notified(task), Err(KernelError::TaskFaulted));
        scheduler.restart_faulted_task(task, 0x1000).unwrap();
        assert_eq!(scheduler.select_next(), Some(task));
        assert_eq!(
            scheduler.consume_or_wait_ipc_notification(task, false, None),
            Ok(ContextSwitchNeeded)
        );
        assert_eq!(scheduler.task(task).unwrap().state, TaskState::Blocked);
    }

    #[test]
    fn round_robin_skips_blocked_tasks_at_the_same_priority() {
        let mut sched: Scheduler<4> = Scheduler::new();
        let a = sched
            .spawn_task(Priority(2), PrivilegeLevel::Privileged, 0x2000_1000)
            .unwrap();
        let b = sched
            .spawn_task(Priority(2), PrivilegeLevel::Privileged, 0x2000_2000)
            .unwrap();
        assert_eq!(sched.select_next(), Some(a));
        assert_eq!(sched.select_next(), Some(b));
        assert_eq!(sched.select_next(), Some(a));
        sched.block_task(b).unwrap();
        assert_eq!(sched.select_next(), Some(a));
    }

    #[test]
    fn preemptive_priority_sleep_and_fault_containment() {
        let mut sched: Scheduler<4> = Scheduler::new();
        let low = sched
            .spawn_task(Priority(5), PrivilegeLevel::Privileged, 0x2000_1000)
            .unwrap();
        let comm_isolated = sched
            .spawn_task(Priority(2), PrivilegeLevel::Unprivileged, 0x2000_2000)
            .unwrap();
        let control_high = sched
            .spawn_task(Priority(1), PrivilegeLevel::Privileged, 0x2000_3000)
            .unwrap();

        assert_eq!(sched.select_next(), Some(control_high));

        // 制御タスクが 2 tick スリープに入ると、次に優先度の高い通信タスクへ切り替わる
        sched.sleep_task(control_high, 2).unwrap();
        assert_eq!(sched.select_next(), Some(comm_isolated));

        // 1 tick 目ではまだ起床しないが、2 tick 目で control_high が起床しプリエンプト要求が出る
        let _ = sched.on_tick();
        assert_eq!(sched.on_tick(), PreemptDecision::ContextSwitchNeeded);
        assert_eq!(sched.select_next(), Some(control_high));

        // 隔離タスクの MPU 違反は封じ込められ他タスクに影響しない
        let (action, record) = sched
            .report_fault(comm_isolated, FaultKind::MpuAccessViolation, 0x0800_1234)
            .unwrap();
        assert_eq!(action, FaultAction::TaskContained);
        assert!(record.is_valid());

        sched.block_task(control_high).unwrap();
        assert_eq!(sched.select_next(), Some(low));

        // ブロック中の高優先度制御タスクを起こすと即座に ContextSwitchNeeded になる
        assert_eq!(
            sched.wake_task(control_high),
            Ok(PreemptDecision::ContextSwitchNeeded)
        );
        assert_eq!(sched.select_next(), Some(control_high));
    }

    #[test]
    fn hybrid_thread_to_async_channel_and_signal() {
        static CH: AsyncChannel<HostArch, u32, 4> = AsyncChannel::new();
        static SIG: AsyncSignal<HostArch, u16> = AsyncSignal::new();

        let wake_flag = AtomicWakeFlag::new();
        let mut f_recv = pin!(CH.recv());
        let mut f_sig = pin!(SIG.wait());

        // 初回ポーリング：どちらもまだデータがないため Pending となり Waker が登録される
        assert_eq!(
            wake_flag.poll_pair_if_woken(f_recv.as_mut(), f_sig.as_mut()),
            Some((Poll::Pending, Poll::Pending))
        );
        // 起床イベントがない間は無駄にポーリングされない
        assert_eq!(
            wake_flag.poll_pair_if_woken(f_recv.as_mut(), f_sig.as_mut()),
            None
        );

        // 別スレッド／ISR からチャネル送信されると自動的に wake_flag が叩かれる
        CH.try_send(777).unwrap();
        assert_eq!(
            wake_flag.poll_pair_if_woken(f_recv.as_mut(), f_sig.as_mut()),
            Some((Poll::Ready(777), Poll::Pending))
        );

        // 続けてシグナル通知が届くと f_sig も完了する
        SIG.signal(42);
        assert_eq!(wake_flag.poll_if_woken(f_sig.as_mut()), Some(Poll::Ready(42)));
    }

    #[test]
    fn fixed_slab_alloc_and_free() {
        let mut slab: FixedSlab<[u8; 16], 2> = FixedSlab::new([0u8; 16]);
        assert_eq!(slab.available(), 2);
        let h0 = slab.alloc([1u8; 16]).unwrap();
        let h1 = slab.alloc([2u8; 16]).unwrap();
        assert_eq!(slab.alloc([3u8; 16]), Err(KernelError::PoolExhausted));
        assert_eq!(slab.get(h0).unwrap()[0], 1);
        assert_eq!(slab.free(h0).unwrap()[0], 1);
        assert_eq!(slab.available(), 1);
        // 二重解放は安全にエラーで検出
        assert_eq!(slab.free(h0), Err(KernelError::InvalidPoolSlot));
        let _ = slab.free(h1).unwrap();
        assert_eq!(slab.available(), 2);
    }

    fn dummy_forever() -> ! {
        loop {
            core::hint::spin_loop();
        }
    }

    #[cfg(all(feature = "cortex-m", feature = "syscall"))]
    #[test]
    fn integrated_kernel_runtime_pendsv_svcall_fault_and_task_wake_binding() {
        static TEST_KERNEL: KernelCell<HostArch, 4> = KernelCell::new();
        static IO_WAKE: TaskWakeBinding<HostArch, 4> = TaskWakeBinding::new(&TEST_KERNEL);
        static IO_CH: AsyncChannel<HostArch, u32, 4> = AsyncChannel::new();

        TEST_KERNEL.reset();
        let _ = HostArch::take_pended_switch();

        let mut ctrl_stack = [0u32; 64];
        let mut sandbox_stack = [0u32; 128];
        let mut io_stack = [0u32; 64];
        let mut idle_stack = [0u32; 32];

        let ctrl_init = prepare_task_stack(&mut ctrl_stack, dummy_forever).unwrap();
        let sandbox_init =
            prepare_task_stack_with_cushion(&mut sandbox_stack, dummy_forever, 64).unwrap();
        let io_init = prepare_task_stack(&mut io_stack, dummy_forever).unwrap();
        let idle_init = prepare_task_stack(&mut idle_stack, dummy_forever).unwrap();

        let ctrl_id = TEST_KERNEL
            .spawn_task(Priority(1), PrivilegeLevel::Privileged, ctrl_init)
            .unwrap();
        let sandbox_id = TEST_KERNEL
            .spawn_task(Priority(2), PrivilegeLevel::Unprivileged, sandbox_init)
            .unwrap();
        let io_id = TEST_KERNEL
            .spawn_task(Priority(3), PrivilegeLevel::Privileged, io_init)
            .unwrap();
        let idle_id = TEST_KERNEL.spawn_idle_task(idle_init).unwrap();
        IO_WAKE.bind_task(io_id);

        // 1. 初回 PendSV で最高優先度の ctrl_id がディスパッチされる
        let d0 = TEST_KERNEL.with(|rt| rt.on_pendsv(0)).unwrap();
        assert_eq!(d0.id, ctrl_id);
        assert_eq!(d0.privilege, PrivilegeLevel::Privileged);
        assert_eq!(TEST_KERNEL.active_task(), Some(ctrl_id));

        // 2. ctrl_id が 5 ticks スリープすると PendSV が起票され、次に sandbox_id (非特権 + PSPLIM) が選ばれる
        TEST_KERNEL.sleep_current(5);
        assert!(HostArch::take_pended_switch());
        let d1 = TEST_KERNEL
            .with(|rt| rt.on_pendsv(ctrl_init.initial_psp - 16))
            .unwrap();
        assert_eq!(d1.id, sandbox_id);
        assert_eq!(d1.privilege, PrivilegeLevel::Unprivileged);
        assert_eq!(d1.stack_limit, sandbox_init.stack_limit);

        // 3. 非特権 sandbox_id が SVCall (SleepTicks = 1, 10 ticks) を発行
        assert_eq!(
            TEST_KERNEL.with(|rt| rt.handle_svcall(SyscallNumber::SleepTicks as u32, 10)),
            Ok(PreemptDecision::ContextSwitchNeeded)
        );
        let d2 = TEST_KERNEL
            .with(|rt| rt.on_pendsv(sandbox_init.initial_psp))
            .unwrap();
        assert_eq!(d2.id, io_id);

        // 4. io_id が AsyncChannel を poll して Waker を登録し、wait_until_woken(None) で Blocked へ遷移
        let mut recv_fut = pin!(IO_CH.recv());
        assert_eq!(
            IO_WAKE.poll_if_woken(recv_fut.as_mut()),
            Some(Poll::Pending)
        );
        IO_WAKE.wait_until_woken(None);
        assert!(HostArch::take_pended_switch());

        // 全ユーザタスクが待機中のため Idle タスクへフォールバックする
        let d_idle = TEST_KERNEL
            .with(|rt| rt.on_pendsv(io_init.initial_psp))
            .unwrap();
        assert_eq!(d_idle.id, idle_id);

        // 5. ISR から IO_CH.try_send が呼ばれると TaskWakeBinding が OS タスク io_id を即座に起床させ PendSV を起票！
        IO_CH.try_send(0xCAFE_BABE).unwrap();
        assert!(HostArch::take_pended_switch());
        let d_woken = TEST_KERNEL
            .with(|rt| rt.on_pendsv(idle_init.initial_psp))
            .unwrap();
        assert_eq!(d_woken.id, io_id);
        assert_eq!(
            IO_WAKE.poll_if_woken(recv_fut.as_mut()),
            Some(Poll::Ready(0xCAFE_BABE))
        );

        // 6. 非特権 sandbox_id のハードウェアフォルト封じ込めとスタック再初期化・自動再起動
        let res = TEST_KERNEL
            .with(|rt| {
                rt.report_task_fault(
                    sandbox_id,
                    FaultKind::MpuAccessViolation,
                    0x2000_0000,
                    0x0800_1111,
                )
            })
            .unwrap();
        assert!(matches!(res, FaultResolution::Contained(_)));
        let notice = TEST_KERNEL.with(|rt| rt.take_contained_fault()).unwrap();
        assert_eq!(notice.task_id, sandbox_id);
        assert_eq!(notice.fault_addr, 0x2000_0000);

        let fresh_sandbox =
            prepare_task_stack_with_cushion(&mut sandbox_stack, dummy_forever, 64).unwrap();
        TEST_KERNEL
            .restart_task(sandbox_id, fresh_sandbox)
            .unwrap();
        // io_id (Priority 3) 実行中に sandbox_id (Priority 2) が復帰したため即プリエンプト要求が立つ！
        assert!(HostArch::take_pended_switch());
    }

    #[cfg(all(feature = "cortex-m", feature = "mpu", feature = "syscall", feature = "fpu"))]
    #[test]
    fn fpu_context_flag_per_task_mpu_svc_confused_deputy_and_stack_guard() {
        use sunshow_arch::armv8m_mpu::{Armv8mIsolationRegion, MemoryKind};
        use sunshow_arch::cortex_m::{FaultStatusSnapshot, SvcallFrame, cfsr_bits};

        #[repr(C, align(32))]
        struct AlignedArena([u32; 128]); // 512 bytes, 32-byte aligned

        let mut rt: KernelRuntime<6> = KernelRuntime::new();
        let mut priv_stack = [0u32; 64];
        let mut arena_a = AlignedArena([0; 128]);
        let mut arena_b = AlignedArena([0; 128]);
        let mut idle_stack = [0u32; 32];
        let mut kernel_secret: u64 = 0x5AFE_C0DE_CAFE_BABE;
        let ro_flash_blob: [u8; 64] = [0xA5; 64];

        // 共通静的リージョン (32B 整列を模擬するため ro_flash_blob を含むページ相当の代わりに固定 Flash 領域と個別設定を検証)
        let common_flash = [Armv8mIsolationRegion {
            base_addr: 0x0800_0000,
            size_bytes: 64 * 1024,
            writable: false,
            executable: true,
            kind: MemoryKind::Normal,
        }];
        let common_slots = TaskMpuSlots::from_regions(&common_flash).unwrap();
        rt.configure_mpu_partition(common_slots);

        let priv_init = prepare_task_stack(&mut priv_stack, dummy_forever).unwrap();
        let init_a =
            prepare_task_stack_with_cushion(&mut arena_a.0, dummy_forever, 128).unwrap();
        let init_b =
            prepare_task_stack_with_cushion(&mut arena_b.0, dummy_forever, 128).unwrap();
        let idle_init = prepare_task_stack(&mut idle_stack, dummy_forever).unwrap();

        let reg_a = [Armv8mIsolationRegion {
            base_addr: arena_a.0.as_ptr() as usize,
            size_bytes: core::mem::size_of::<AlignedArena>(),
            writable: true,
            executable: false,
            kind: MemoryKind::Normal,
        }];
        let reg_b = [Armv8mIsolationRegion {
            base_addr: arena_b.0.as_ptr() as usize,
            size_bytes: core::mem::size_of::<AlignedArena>(),
            writable: true,
            executable: false,
            kind: MemoryKind::Normal,
        }];

        // スタック領域を含まない不正 MPU 設定で spawn_isolated_task を呼ぶと構成時に拒否されること
        assert_eq!(
            rt.spawn_isolated_task(Priority(2), init_a, &reg_b),
            Err(KernelError::InvalidMpuConfig)
        );
        // 共通 Flash リージョンと重複するタスクリージョンも構成時に拒否されること
        assert_eq!(
            rt.spawn_isolated_task(Priority(2), init_a, &common_flash),
            Err(KernelError::InvalidMpuConfig)
        );

        let priv_id = rt
            .spawn_task(Priority(1), PrivilegeLevel::Privileged, priv_init)
            .unwrap();
        let task_a = rt.spawn_isolated_task(Priority(2), init_a, &reg_a).unwrap();
        let task_b = rt.spawn_isolated_task(Priority(2), init_b, &reg_b).unwrap();
        let _idle = rt.spawn_idle_task(idle_init).unwrap();

        // 1. 初回ディスパッチ (特権タスク) -> mpu_slots は None (切替コストゼロ)、fpu_active = false
        let d_priv = rt.on_pendsv_ext(0, false).into_dispatched().unwrap();
        assert_eq!(d_priv.id, priv_id);
        assert!(!d_priv.fpu_active);
        assert_eq!(d_priv.mpu_slots, None);

        // 特権タスクが FPU を使用した状態でスリープ・コンテキストスイッチ (saved_fpu_active = true)
        rt.scheduler_mut().sleep_task(priv_id, 5).unwrap();
        let d_a = rt
            .on_pendsv_ext(priv_init.initial_psp, true)
            .into_dispatched()
            .unwrap();
        assert_eq!(d_a.id, task_a);
        assert!(d_a.mpu_slots.is_some()); // 非特権タスク A 専用の動的 MPU スロットがロードされる
        assert!(rt.scheduler().task(priv_id).unwrap().fpu_active);

        // 2. 非特権タスク A 実行中の SVC ポインタ境界検査 (Confused Deputy 攻撃の遮断)
        let _ = rt.on_tick();
        let _ = rt.on_tick();
        assert_eq!(rt.now_ticks(), 2);

        // (a) 正当な自アリーナ内スタック上の出力先への ReadNowTicks は成功する
        let valid_ticks_addr = (arena_a.0.as_mut_ptr() as usize) + 32; // クッション付近の整列領域
        assert_eq!(
            rt.handle_svcall_frame(SvcallFrame {
                id: SyscallNumber::ReadNowTicks as u32,
                arg0: valid_ticks_addr,
                arg1: 0,
                arg2: 0,
            }),
            Ok(PreemptDecision::KeepRunning)
        );
        let read_back = unsafe { core::ptr::read_unaligned(valid_ticks_addr as *const u64) };
        assert_eq!(read_back, 2);

        // (b) 特権カーネル機密変数 kernel_secret のアドレスを偽装指定した Confused Deputy 攻撃は拒否され無傷！
        let secret_addr = &raw mut kernel_secret as usize;
        assert_eq!(
            rt.handle_svcall_frame(SvcallFrame {
                id: SyscallNumber::ReadNowTicks as u32,
                arg0: secret_addr,
                arg1: 0,
                arg2: 0,
            }),
            Err(KernelError::MemoryAccessDenied)
        );
        assert_eq!(kernel_secret, 0x5AFE_C0DE_CAFE_BABE);

        // (c) 別の非特権タスク B のアリーナへの書き込み・読み取り偽装も完全に拒否される！
        let task_b_addr = (arena_b.0.as_mut_ptr() as usize) + 32;
        assert_eq!(
            rt.handle_svcall_frame(SvcallFrame {
                id: SyscallNumber::ReadNowTicks as u32,
                arg0: task_b_addr,
                arg1: 0,
                arg2: 0,
            }),
            Err(KernelError::MemoryAccessDenied)
        );
        assert_eq!(
            rt.handle_svcall_frame(SvcallFrame {
                id: SyscallNumber::CopyChecked as u32,
                arg0: valid_ticks_addr,
                arg1: task_b_addr,
                arg2: 8,
            }),
            Err(KernelError::MemoryAccessDenied)
        );
        // 自アリーナ内の正当なバッファ間 CopyChecked は成功する！
        let valid_dst_addr = valid_ticks_addr + 16;
        assert_eq!(
            rt.handle_svcall_frame(SvcallFrame {
                id: SyscallNumber::CopyChecked as u32,
                arg0: valid_dst_addr,
                arg1: valid_ticks_addr,
                arg2: 8,
            }),
            Ok(PreemptDecision::KeepRunning)
        );
        let copied_ticks = unsafe { core::ptr::read_unaligned(valid_dst_addr as *const u64) };
        assert_eq!(copied_ticks, 2);
        let _ = ro_flash_blob;

        // (d) PSP 例外フレーム自体の境界検査：自スタック範囲は OK、カーネル領域や stack_limit 未満は拒否
        assert!(rt.validate_caller_psp_frame(init_a.initial_psp).is_ok());
        assert_eq!(
            rt.validate_caller_psp_frame(init_a.stack_limit - 8),
            Err(KernelError::MemoryAccessDenied)
        );
        assert_eq!(
            rt.validate_caller_psp_frame(secret_addr),
            Err(KernelError::MemoryAccessDenied)
        );

        // 3. PendSV ソフトウェア退避時の stack_limit 割り込み検知：
        // 非特権 task_a が stack_limit 未満の PSP で PendSV に入った場合、即座に封じ込められて task_b へスイッチ継続！
        let d_b = rt
            .on_pendsv_ext(init_a.stack_limit - 32, true)
            .into_dispatched()
            .unwrap();
        assert_eq!(d_b.id, task_b);
        assert_ne!(d_b.mpu_slots, d_a.mpu_slots); // タスク B 専用 MPU スロットへ切り替わる！
        let contained = rt.take_contained_fault().unwrap();
        assert_eq!(contained.task_id, task_a);
        assert_eq!(contained.kind, FaultKind::StackOverflow);

        // FPU を使用していた task_a を再起動すると fpu_active が確実に false (標準 16-word 初期フレーム) にリセットされる
        let fresh_a =
            prepare_task_stack_with_cushion(&mut arena_a.0, dummy_forever, 128).unwrap();
        rt.restart_task(task_a, fresh_a).unwrap();
        assert!(!rt.scheduler().task(task_a).unwrap().fpu_active);

        // 4. FPU 拡張退避フレーム (offset +30) と標準退避フレーム (offset +14) の両方での PC 抽出検証
        let mut mock_fpu_frame = [0u32; 32];
        mock_fpu_frame[14] = 0x0800_AAAA;
        mock_fpu_frame[30] = 0x0800_BBBB;
        let base_sp = mock_fpu_frame.as_ptr() as usize;
        unsafe {
            assert_eq!(inspect_saved_task_pc_ext(base_sp, false), 0x0800_AAAA);
            assert_eq!(inspect_saved_task_pc_ext(base_sp, true), 0x0800_BBBB);
        }

        // 5. CFSR スナップショットの精密フォルト分類検証 (STKOF / MemManage / BusFault / UsageFault)
        let bus_snap = FaultStatusSnapshot {
            cfsr: cfsr_bits::BFSR_PRECISERR | cfsr_bits::BFSR_BFARVALID,
            mmfar: 0,
            bfar: 0x5000_9999,
            current_psp: 0x2000_1000,
            stacked_pc: 0x0800_1234,
            stacked_lr: 0x0800_1201,
        };
        assert_eq!(
            classify_fault_snapshot(FaultKind::HardFault, &bus_snap),
            (FaultKind::BusFault, 0x5000_9999, 0x0800_1234)
        );
        let usg_snap = FaultStatusSnapshot {
            cfsr: cfsr_bits::UFSR_DIVBYZERO,
            mmfar: 0,
            bfar: 0,
            current_psp: 0x2000_1000,
            stacked_pc: 0x0800_5678,
            stacked_lr: 0x0800_5601,
        };
        assert_eq!(
            classify_fault_snapshot(FaultKind::StackOverflow, &usg_snap),
            (FaultKind::UsageFault, 0, 0x0800_5678)
        );
    }

    #[cfg(feature = "cortex-m")]
    #[test]
    fn priority_inheritance_mutex_prevents_inversion_and_recovers_faulted_owner() {
        struct SharedBusState {
            transactions: [u32; 4],
            count: usize,
        }

        static PI_KERNEL: KernelCell<HostArch, 6> = KernelCell::new();
        static HIGH_WAKE: TaskWakeBinding<HostArch, 6> = TaskWakeBinding::new(&PI_KERNEL);
        static SHARED_BUS: PriorityMutex<HostArch, SharedBusState, 6> = PriorityMutex::with_kernel(
            &PI_KERNEL,
            SharedBusState {
                transactions: [0; 4],
                count: 0,
            },
        );
        static SECONDARY_LOCK: PriorityMutex<HostArch, u32, 6> =
            PriorityMutex::with_kernel(&PI_KERNEL, 0);

        PI_KERNEL.reset();
        let _ = HostArch::take_pended_switch();

        let mut high_stack = [0u32; 64];
        let mut med_stack = [0u32; 64];
        let mut low_stack = [0u32; 64];
        let mut unpriv_stack = [0u32; 64];

        let high_sp = prepare_task_stack(&mut high_stack, dummy_forever).unwrap();
        let med_sp = prepare_task_stack(&mut med_stack, dummy_forever).unwrap();
        let low_sp = prepare_task_stack(&mut low_stack, dummy_forever).unwrap();
        let unpriv_sp = prepare_task_stack(&mut unpriv_stack, dummy_forever).unwrap();

        let high_id = PI_KERNEL
            .spawn_task(Priority(1), PrivilegeLevel::Privileged, high_sp)
            .unwrap();
        let med_id = PI_KERNEL
            .spawn_task(Priority(5), PrivilegeLevel::Privileged, med_sp)
            .unwrap();
        let low_id = PI_KERNEL
            .spawn_task(Priority(10), PrivilegeLevel::Privileged, low_sp)
            .unwrap();
        let unpriv_id = PI_KERNEL
            .spawn_task(Priority(8), PrivilegeLevel::Unprivileged, unpriv_sp)
            .unwrap();
        HIGH_WAKE.bind_task(high_id);

        // high, med, unpriv が一時スリープ中に low_id (Priority 10) が実行されて SHARED_BUS を獲得する
        PI_KERNEL.with(|rt| {
            rt.scheduler_mut().sleep_task(high_id, 2).unwrap();
            rt.scheduler_mut().sleep_task(med_id, 1).unwrap();
            rt.scheduler_mut().sleep_task(unpriv_id, 50).unwrap();
        });
        assert_eq!(PI_KERNEL.with(|rt| rt.on_pendsv(0)).unwrap().id, low_id);

        {
            let mut low_guard = SHARED_BUS.try_lock().unwrap();
            assert_eq!(SHARED_BUS.owner(), Some(low_id));
            assert_eq!(SHARED_BUS.try_lock_for(Some(med_id)).err(), Some(KernelError::MutexBusy));
            low_guard.transactions[0] = 0x1111_2222;
            low_guard.count = 1;

            // 2 ticks 経過で med_id (Priority 5) と high_id (Priority 1) の双方が起床 -> high_id がプリエンプト実行
            PI_KERNEL.advance_ticks(2);
            assert!(HostArch::take_pended_switch());
            assert_eq!(
                PI_KERNEL.with(|rt| rt.on_pendsv(low_sp.initial_psp)).unwrap().id,
                high_id
            );

            // high_id が SHARED_BUS.lock() を poll -> ロック競合により Pending になると同時に、
            // オーナー low_id の実効優先度が Priority(10) -> Priority(1) へ即時継承引き上げされる！
            let mut high_lock_fut = pin!(SHARED_BUS.lock());
            assert!(HIGH_WAKE.poll_if_woken(high_lock_fut.as_mut()).unwrap().is_pending());
            assert_eq!(PI_KERNEL.task_base_priority(low_id), Some(Priority(10)));
            assert_eq!(PI_KERNEL.task_effective_priority(low_id), Some(Priority(1)));

            // high_id が Blocked に入ると、Ready 状態の med_id (Priority 5) を抑えて
            // 優先度継承中の low_id (実効 Priority 1) が先にディスパッチされる！（Mars Pathfinder 優先度逆転の防止）
            HIGH_WAKE.wait_until_woken(None);
            assert!(HostArch::take_pended_switch());
            assert_eq!(
                PI_KERNEL
                    .with(|rt| rt.on_pendsv(high_sp.initial_psp))
                    .unwrap()
                    .id,
                low_id
            );

            // ネストした 2 つ目の Mutex を獲得・解放しても、1 つ目を保持している間は継承優先度 Priority(1) が維持される
            {
                let mut sec_guard = SECONDARY_LOCK.try_lock().unwrap();
                *sec_guard = 42;
            }
            assert_eq!(PI_KERNEL.task_effective_priority(low_id), Some(Priority(1)));

            // low_id がクリティカルセクションの残りを完了してガードをスコープ離脱で Drop する
            low_guard.transactions[1] = 0x3333_4444;
            low_guard.count = 2;
            let _ = HostArch::take_pended_switch();
            drop(low_guard);

            // Drop と同時に：(1) low_id が本来の Priority(10) へ自動降格し、(2) high_id が Ready 起床し、(3) PendSV が即時起票される！
            assert_eq!(PI_KERNEL.task_effective_priority(low_id), Some(Priority(10)));
            assert!(HostArch::take_pended_switch());
            assert_eq!(
                PI_KERNEL
                    .with(|rt| rt.on_pendsv(low_sp.initial_psp))
                    .unwrap()
                    .id,
                high_id
            );

            // 起床した high_id がロックを獲得し、low_id が書き込んだ非 Copy データを整合的に読み取れる
            let high_guard = match HIGH_WAKE.poll_if_woken(high_lock_fut.as_mut()).unwrap() {
                Poll::Ready(g) => g,
                Poll::Pending => panic!("high_id must acquire mutex after release"),
            };
            assert_eq!(high_guard.count, 2);
            assert_eq!(high_guard.transactions[1], 0x3333_4444);
        }

        // high_id 解放後、med_id も正常にスケジュール可能
        PI_KERNEL.with(|rt| rt.scheduler_mut().sleep_task(high_id, 10).unwrap());
        assert_eq!(
            PI_KERNEL
                .with(|rt| rt.on_pendsv(high_sp.initial_psp))
                .unwrap()
                .id,
            med_id
        );

        // 【異常系救出】非特権タスク unpriv_id がロック保持中に MPU フォルトで隔離された場合、
        // force_unlock_faulted_task で安全にロックを回収し待機中の high_id を起床させられること
        let leaked_guard = SHARED_BUS.try_lock_for(Some(unpriv_id)).unwrap();
        core::mem::forget(leaked_guard); // タスク強制停止によるアンロック未到達を模擬
        let _ = PI_KERNEL
            .with(|rt| rt.report_task_fault(unpriv_id, FaultKind::MpuAccessViolation, 0, 0))
            .unwrap();

        HIGH_WAKE.wake();
        let mut rescue_fut = pin!(SHARED_BUS.lock_for(high_id));
        assert!(HIGH_WAKE.poll_if_woken(rescue_fut.as_mut()).unwrap().is_pending());
        HIGH_WAKE.wait_until_woken(None);

        // SAFETY: unpriv_id はすでに Faulted 状態で停止済みであることを確認済み。
        let rescued = unsafe { SHARED_BUS.force_unlock_faulted_task(unpriv_id) };
        assert!(rescued);
        let rescued_guard = match HIGH_WAKE.poll_if_woken(rescue_fut.as_mut()).unwrap() {
            Poll::Ready(g) => g,
            Poll::Pending => panic!("high_id must wake and acquire mutex after force_unlock"),
        };
        assert_eq!(rescued_guard.count, 2);
    }

    #[test]
    fn bidirectional_async_channel_backpressure_priority_order_and_cancellation_baton_pass() {
        static BP_CH: AsyncChannel<HostArch, u32, 2, 2> = AsyncChannel::new();
        static MULTI_SIG: AsyncSignal<HostArch, u32, 3> = AsyncSignal::new();

        // 1. 送信バックプレッシャ & 優先度順起床 & WaitQueue 満杯時の最低優先度退去（Lost-Wakeup ゼロ）
        BP_CH.try_send(10).unwrap();
        BP_CH.try_send(20).unwrap();
        assert!(BP_CH.is_full());

        let w_low = AtomicWakeFlag::new();
        let w_med = AtomicWakeFlag::new();
        let w_high = AtomicWakeFlag::new();

        let mut send_low = pin!(BP_CH.send_with_priority(30, Priority(10)));
        let mut send_med = pin!(BP_CH.send_with_priority(40, Priority(5)));
        let mut send_high = pin!(BP_CH.send_with_priority(50, Priority(1)));

        assert_eq!(w_low.poll_if_woken(send_low.as_mut()), Some(Poll::Pending));
        assert_eq!(w_med.poll_if_woken(send_med.as_mut()), Some(Poll::Pending));
        // MAX_WAITERS=2 が満杯の状態で Priority(1) が登録されると、最低優先度の w_low が Spurious Wake 退去される！
        assert_eq!(w_high.poll_if_woken(send_high.as_mut()), Some(Poll::Pending));
        assert_eq!(w_low.poll_if_woken(send_low.as_mut()), Some(Poll::Pending)); // Lost-Wakeup なしで認識

        // 1 つ受信して空きを作ると、最高優先度 Priority(1) の send_high が最初に起床して 50 を書き込む！
        assert_eq!(BP_CH.try_recv(), Ok(10));
        assert_eq!(w_med.poll_if_woken(send_med.as_mut()), None);
        assert_eq!(w_high.poll_if_woken(send_high.as_mut()), Some(Poll::Ready(())));

        // もう 1 つ受信して空きを作ると、次に Priority(5) の send_med が起床して 40 を書き込む！
        assert_eq!(BP_CH.try_recv(), Ok(20));
        assert_eq!(w_med.poll_if_woken(send_med.as_mut()), Some(Poll::Ready(())));

        // 再登録して最後も完了させる
        w_low.wake();
        assert_eq!(w_low.poll_if_woken(send_low.as_mut()), Some(Poll::Pending));
        assert_eq!(BP_CH.try_recv(), Ok(50));
        assert_eq!(w_low.poll_if_woken(send_low.as_mut()), Some(Poll::Ready(())));
        assert_eq!(BP_CH.try_recv(), Ok(40));
        assert_eq!(BP_CH.try_recv(), Ok(30));
        assert!(BP_CH.is_empty());

        // 2. 受信キャンセル安全性（Drop 時バトンパス）：起床選出された最高優先度ウェイタが poll 前にキャンセルされても、
        // 次の待機ウェイタへ自動的に起床バトンが引き継がれアイテムが絶対に失われないこと
        let w_recv_a = AtomicWakeFlag::new();
        let w_recv_b = AtomicWakeFlag::new();
        {
            let mut recv_b = pin!(BP_CH.recv_with_priority(Priority(4)));
            {
                let mut recv_a = pin!(BP_CH.recv_with_priority(Priority(1)));
                assert_eq!(w_recv_a.poll_if_woken(recv_a.as_mut()), Some(Poll::Pending));
                assert_eq!(w_recv_b.poll_if_woken(recv_b.as_mut()), Some(Poll::Pending));

                // 送信により最高優先度の recv_a が起床選出される（この時点では recv_b はまだ未起床）
                BP_CH.try_send(0xDEAD_C0DE).unwrap();
                assert_eq!(w_recv_b.poll_if_woken(recv_b.as_mut()), None);
                // ここで内側スコープを抜けることで recv_a 実体が Drop（タイムアウトキャンセル模擬）される！
            }

            // Drop バトンパスにより自動的に w_recv_b が起床し、0xDEAD_C0DE を取りこぼしなく受信できる！
            assert_eq!(
                w_recv_b.poll_if_woken(recv_b.as_mut()),
                Some(Poll::Ready(0xDEAD_C0DE))
            );
        }

        // 3. AsyncSignal でも同様にマルチウェイタ優先度順起床とキャンセルバトンパスが機能すること
        let ws_hi = AtomicWakeFlag::new();
        let ws_lo = AtomicWakeFlag::new();
        {
            let mut sig_lo = pin!(MULTI_SIG.wait_with_priority(Priority(8)));
            {
                let mut sig_hi = pin!(MULTI_SIG.wait_with_priority(Priority(1)));
                assert_eq!(ws_hi.poll_if_woken(sig_hi.as_mut()), Some(Poll::Pending));
                assert_eq!(ws_lo.poll_if_woken(sig_lo.as_mut()), Some(Poll::Pending));

                MULTI_SIG.signal(2026);
                assert_eq!(ws_lo.poll_if_woken(sig_lo.as_mut()), None);
            } // sig_hi 実体の Drop によりキャンセルバトンパス発動！
            assert_eq!(ws_lo.poll_if_woken(sig_lo.as_mut()), Some(Poll::Ready(2026)));
        }
    }

    #[cfg(feature = "cortex-m")]
    #[test]
    fn async_timers_delay_sleep_until_with_timeout_and_tickless_next_wake() {
        static TMR_KERNEL: KernelCell<HostArch, 4, 4> = KernelCell::new();
        static TMR_WAKE: TaskWakeBinding<HostArch, 4, 4> = TaskWakeBinding::new(&TMR_KERNEL);
        static TMR_CH: AsyncChannel<HostArch, u32, 2> = AsyncChannel::new();

        TMR_KERNEL.reset();
        let _ = HostArch::take_pended_switch();

        let mut worker_stack = [0u32; 64];
        let mut idle_stack = [0u32; 32];
        let worker_sp = prepare_task_stack(&mut worker_stack, dummy_forever).unwrap();
        let idle_sp = prepare_task_stack(&mut idle_stack, dummy_forever).unwrap();

        let worker_id = TMR_KERNEL
            .spawn_task(Priority(2), PrivilegeLevel::Privileged, worker_sp)
            .unwrap();
        let _idle_id = TMR_KERNEL.spawn_idle_task(idle_sp).unwrap();
        TMR_WAKE.bind_task(worker_id);

        assert_eq!(TMR_KERNEL.with(|rt| rt.on_pendsv(0)).unwrap().id, worker_id);
        // worker_id が Running 中は最短起床残り tick は 0
        assert_eq!(TMR_KERNEL.next_wake_ticks(), Some(0));

        // 1. 同一タスク内での複数 DelayFuture (相対 3 ticks & 絶対 tick=8) と Tickless 最短起床算出
        {
            let mut d3 = pin!(TMR_KERNEL.delay_ticks(3));
            let mut until8 = pin!(TMR_KERNEL.sleep_until(8));

            assert_eq!(
                TMR_WAKE.poll_pair_if_woken(d3.as_mut(), until8.as_mut()),
                Some((Poll::Pending, Poll::Pending))
            );
            TMR_WAKE.wait_until_woken(None);
            let _ = TMR_KERNEL.with(|rt| rt.on_pendsv(worker_sp.initial_psp));

            // タスクが Blocked かつ Idle のみ稼働中 -> TimerTable の最短期限 (3 ticks) が返る！
            assert_eq!(TMR_KERNEL.next_wake_ticks(), Some(3));

            // Tickless Idle から 3 ticks 一括進行 -> クリティカルセクション外で Waker が叩かれ worker_id が自動起床！
            TMR_KERNEL.advance_ticks(3);
            assert_eq!(
                TMR_KERNEL.with(|rt| rt.on_pendsv(idle_sp.initial_psp)).unwrap().id,
                worker_id
            );
            assert_eq!(
                TMR_WAKE.poll_pair_if_woken(d3.as_mut(), until8.as_mut()),
                Some((Poll::Ready(()), Poll::Pending))
            );

            // 次の最短タイマ期限は tick=8 (現在 tick=3 なので残り 5 ticks)
            TMR_WAKE.wait_until_woken(None);
            let _ = TMR_KERNEL.with(|rt| rt.on_pendsv(worker_sp.initial_psp));
            assert_eq!(TMR_KERNEL.next_wake_ticks(), Some(5));

            TMR_KERNEL.advance_ticks(5);
            assert_eq!(TMR_WAKE.poll_if_woken(until8.as_mut()), Some(Poll::Ready(())));
            assert_eq!(TMR_KERNEL.with(|rt| rt.timers().len()), 0);
        }

        // 2. with_timeout：期限内データ到着時は Ok(val) を返し即座にタイマスロットを自動解放すること
        {
            TMR_WAKE.wake();
            let mut ok_fut = pin!(TMR_KERNEL.with_timeout(TMR_CH.recv(), 10));
            assert_eq!(TMR_WAKE.poll_if_woken(ok_fut.as_mut()), Some(Poll::Pending));
            assert_eq!(TMR_KERNEL.with(|rt| rt.timers().len()), 1);

            TMR_KERNEL.advance_ticks(2);
            TMR_CH.try_send(777).unwrap();
            assert_eq!(
                TMR_WAKE.poll_if_woken(ok_fut.as_mut()),
                Some(Poll::Ready(Ok(777)))
            );
            // Future 完了時点で Drop を待たずにタイマスロットが 0 に解放されている！
            assert_eq!(TMR_KERNEL.with(|rt| rt.timers().len()), 0);
        }

        // 3. with_timeout：データ未着のままデッドライン到達時は Err(KernelError::Timeout) を返すこと
        {
            TMR_WAKE.wake();
            let mut to_fut = pin!(TMR_KERNEL.with_timeout(TMR_CH.recv(), 4));
            assert_eq!(TMR_WAKE.poll_if_woken(to_fut.as_mut()), Some(Poll::Pending));
            TMR_KERNEL.advance_ticks(4);
            assert_eq!(
                TMR_WAKE.poll_if_woken(to_fut.as_mut()),
                Some(Poll::Ready(Err(KernelError::Timeout)))
            );
            assert_eq!(TMR_KERNEL.with(|rt| rt.timers().len()), 0);
        }
        // TimeoutFuture ドロップ後、後からチャネルへ送信してもキャンセル済みウェイタに食われず正常に受信可能
        TMR_CH.try_send(888).unwrap();
        assert_eq!(TMR_CH.try_recv(), Ok(888));
    }

    #[test]
    fn fixed_slab_o1_uninit_freelist_supports_non_copy_and_drop_lifecycle() {
        use core::sync::atomic::AtomicUsize;

        static DROPPED_COUNT: AtomicUsize = AtomicUsize::new(0);

        #[derive(Debug, PartialEq, Eq)]
        struct NonCopyPayload {
            id: u32,
        }

        impl Drop for NonCopyPayload {
            fn drop(&mut self) {
                DROPPED_COUNT.fetch_add(1, Ordering::SeqCst);
            }
        }

        DROPPED_COUNT.store(0, Ordering::SeqCst);
        {
            let mut slab: FixedSlab<NonCopyPayload, 3> = FixedSlab::uninit();
            assert_eq!(slab.capacity(), 3);
            assert_eq!(slab.available(), 3);

            let h0 = slab.alloc(NonCopyPayload { id: 100 }).unwrap();
            let h1 = slab.alloc(NonCopyPayload { id: 200 }).unwrap();
            let h2 = slab.alloc(NonCopyPayload { id: 300 }).unwrap();
            assert_eq!(
                slab.alloc(NonCopyPayload { id: 400 }),
                Err(KernelError::PoolExhausted)
            );
            // PoolExhausted 時に渡した引数 (id=400) もリークせず即座に Drop される
            assert_eq!(DROPPED_COUNT.load(Ordering::SeqCst), 1);

            slab.get_mut(h1).unwrap().id = 250;
            assert_eq!(slab.get(h1).unwrap().id, 250);

            // 中間スロット h1 を O(1) 解放してフリーリスト先頭へ戻し、ムーブ返却された値をドロップ
            let removed = slab.free(h1).unwrap();
            assert_eq!(removed.id, 250);
            drop(removed);
            assert_eq!(DROPPED_COUNT.load(Ordering::SeqCst), 2);

            // 再確保するとフリーリスト先頭の h1 が O(1) で即再利用される
            let h1_reused = slab.alloc(NonCopyPayload { id: 999 }).unwrap();
            assert_eq!(h1_reused, h1);
            assert_eq!(slab.get(h0).unwrap().id, 100);
            assert_eq!(slab.get(h2).unwrap().id, 300);

            // h0 を明示解放（Drop +1 -> 合計 3）、残り 2 スロット (h1_reused, h2) は Slab Drop 時に自動解放される
            drop(slab.free(h0).unwrap());
            assert_eq!(DROPPED_COUNT.load(Ordering::SeqCst), 3);
        }
        // Slab 自体のスコープ離脱により、使用中だった残り 2 スロットのみが正確に Drop される（合計 5）
        assert_eq!(DROPPED_COUNT.load(Ordering::SeqCst), 5);
    }

    #[cfg(feature = "cortex-m")]
    #[test]
    fn tickless_idle_hardware_systick_suppresses_ticks_and_wakes_async_timer() {
        use sunshow_arch::cortex_m::{SysTickRegs, SysTickTickless};

        static TL_KERNEL: KernelCell<HostArch, 4, 4> = KernelCell::new();
        static TL_WAKE: TaskWakeBinding<HostArch, 4, 4> = TaskWakeBinding::new(&TL_KERNEL);

        TL_KERNEL.reset();
        let _ = HostArch::take_pended_switch();

        let mut app_stack = [0u32; 64];
        let mut idle_stack = [0u32; 32];
        let app_sp = prepare_task_stack(&mut app_stack, dummy_forever).unwrap();
        let idle_sp = prepare_task_stack(&mut idle_stack, dummy_forever).unwrap();

        let app_id = TL_KERNEL
            .spawn_task(Priority(1), PrivilegeLevel::Privileged, app_sp)
            .unwrap();
        let idle_id = TL_KERNEL.spawn_idle_task(idle_sp).unwrap();
        TL_WAKE.bind_task(app_id);

        let mut systick_regs = SysTickRegs {
            csr: 0,
            rvr: 0,
            cvr: 0,
            calib: 0,
        };
        let mut icsr: u32 = 0;
        unsafe {
            SysTickRegs::init_at(&raw mut systick_regs, 16_000_000, 1000).unwrap();
        }
        let mut tickless = unsafe {
            SysTickTickless::new_at(&raw mut systick_regs, &raw mut icsr, 16_000_000, 1000)
        }
        .unwrap();

        // app_id がディスパッチされ、40 ticks の非同期 DelayFuture を登録して Blocked に遷移
        assert_eq!(TL_KERNEL.with(|rt| rt.on_pendsv(0)).unwrap().id, app_id);
        let mut delay40 = pin!(TL_KERNEL.delay_ticks(40));
        assert_eq!(TL_WAKE.poll_if_woken(delay40.as_mut()), Some(Poll::Pending));
        TL_WAKE.wait_until_woken(None);
        assert_eq!(
            TL_KERNEL.with(|rt| rt.on_pendsv(app_sp.initial_psp)).unwrap().id,
            idle_id
        );

        // 1. Idle タスクが step_tickless_idle を実行 -> SysTick RVR が 40 ticks 分に延長されるが、
        //    15 ticks 目で外部 UART 割り込みにより早期起床したケースを模擬
        let elapsed_early = TL_KERNEL.step_tickless_idle_with(&mut tickless, |_clk| unsafe {
            let rvr = core::ptr::read_volatile(&raw const systick_regs.rvr);
            assert_eq!(rvr, 40 * 16_000 - 1);
            core::ptr::write_volatile(&raw mut systick_regs.cvr, rvr - 15 * 16_000);
        });
        assert_eq!(elapsed_early, 15);
        assert_eq!(TL_KERNEL.now_ticks(), 15);
        assert_eq!(TL_KERNEL.next_wake_ticks(), Some(25)); // 残り 25 ticks

        // 2. 再び Idle タスクが step_tickless_idle を実行 -> 残り 25 ticks をフル満了すると、
        //    now_ticks == 40 に進み、DelayFuture の Waker が叩かれて app_id が Ready へ即起床する！
        let elapsed_rem = TL_KERNEL.step_tickless_idle_with(&mut tickless, |_clk| unsafe {
            let rvr = core::ptr::read_volatile(&raw const systick_regs.rvr);
            assert_eq!(rvr, 25 * 16_000 - 1);
            let csr = core::ptr::read_volatile(&raw const systick_regs.csr);
            core::ptr::write_volatile(&raw mut systick_regs.csr, csr | SysTickTickless::CSR_COUNTFLAG);
            core::ptr::write_volatile(&raw mut systick_regs.cvr, 0);
        });
        assert_eq!(elapsed_rem, 25);
        assert_eq!(TL_KERNEL.now_ticks(), 40);
        assert_eq!(systick_regs.rvr, 15_999);
        assert_eq!(
            TL_KERNEL.with(|rt| rt.on_pendsv(idle_sp.initial_psp)).unwrap().id,
            app_id
        );
        assert_eq!(TL_WAKE.poll_if_woken(delay40.as_mut()), Some(Poll::Ready(())));
    }

    #[cfg(feature = "cortex-m")]
    #[test]
    fn kernel_diagnostics_measures_stack_watermark_cpu_busy_permille_and_tickless_savings() {
        use sunshow_arch::cortex_m::{SysTickRegs, SysTickTickless};

        #[repr(C, align(8))]
        struct Stack64([u32; 64]); // 256 bytes

        static DIAG_KERNEL: KernelCell<HostArch, 4, 4> = KernelCell::new();
        DIAG_KERNEL.reset();

        let mut work_stack = Stack64([0xDEAD_BEEF; 64]);
        let mut unpriv_stack = Stack64([0xDEAD_BEEF; 64]);
        let mut idle_stack = Stack64([0xDEAD_BEEF; 64]);

        let work_init = prepare_task_stack(&mut work_stack.0, dummy_forever).unwrap();
        let unpriv_init =
            prepare_task_stack_with_cushion(&mut unpriv_stack.0, dummy_forever, 64).unwrap();
        let idle_init = prepare_task_stack(&mut idle_stack.0, dummy_forever).unwrap();

        let work_id = DIAG_KERNEL
            .spawn_task(Priority(1), PrivilegeLevel::Privileged, work_init)
            .unwrap();
        let unpriv_id = DIAG_KERNEL
            .spawn_task(Priority(2), PrivilegeLevel::Unprivileged, unpriv_init)
            .unwrap();
        let idle_id = DIAG_KERNEL.spawn_idle_task(idle_init).unwrap();

        // 1. work_id が 20 ticks 実行中にスタックを 128B 分消費した状態を模擬
        assert_eq!(DIAG_KERNEL.with(|rt| rt.on_pendsv(0)).unwrap().id, work_id);
        let work_top = work_init.initial_psp + 64;
        unsafe {
            core::ptr::write_volatile((work_top - 128) as *mut u32, 0xCAFE_0001);
        }
        DIAG_KERNEL.advance_ticks(20);
        // now=20 から 80 ticks スリープ => wake_tick = 100
        DIAG_KERNEL.with(|rt| rt.scheduler_mut().sleep_task(work_id, 80).unwrap());

        // 2. unpriv_id が 5 ticks 実行中に 96B 分スタックを使用したあと Faulted で隔離停止
        assert_eq!(
            DIAG_KERNEL
                .with(|rt| rt.on_pendsv(work_init.initial_psp))
                .unwrap()
                .id,
            unpriv_id
        );
        let unpriv_top = unpriv_init.initial_psp + 64;
        unsafe {
            core::ptr::write_volatile((unpriv_top - 96) as *mut u32, 0xCAFE_0002);
        }
        DIAG_KERNEL.advance_ticks(5);
        let _ = DIAG_KERNEL
            .with(|rt| rt.report_task_fault(unpriv_id, FaultKind::MpuAccessViolation, 0, 0))
            .unwrap();

        // 3. Idle タスクへ遷移し、SysTickTickless で 75 ticks 省電力スリープ（合計 20+5+75 = 100 ticks -> CPU Busy 25.0% = 250‰）
        assert_eq!(DIAG_KERNEL.with(|rt| rt.on_pendsv(0)).unwrap().id, idle_id);
        let mut st_regs = SysTickRegs {
            csr: 0,
            rvr: 0,
            cvr: 0,
            calib: 0,
        };
        let mut icsr: u32 = 0;
        unsafe {
            SysTickRegs::init_at(&raw mut st_regs, 16_000_000, 1000).unwrap();
        }
        let mut tickless =
            unsafe { SysTickTickless::new_at(&raw mut st_regs, &raw mut icsr, 16_000_000, 1000) }
                .unwrap();

        let slept = DIAG_KERNEL.step_tickless_idle_with(&mut tickless, |_clk| unsafe {
            let csr = core::ptr::read_volatile(&raw const st_regs.csr);
            core::ptr::write_volatile(&raw mut st_regs.csr, csr | SysTickTickless::CSR_COUNTFLAG);
            core::ptr::write_volatile(&raw mut st_regs.cvr, 0);
        });
        assert_eq!(slept, 75);

        let mut snaps = [None; 4];
        let (summary, count) = DIAG_KERNEL.collect_diagnostics(&mut snaps);
        assert_eq!(DIAG_KERNEL.diagnostics_summary(), summary);
        for snapshot in snaps.iter().flatten() {
            assert_eq!(DIAG_KERNEL.task_diagnostics(snapshot.id), Some(*snapshot));
        }
        assert_eq!(DIAG_KERNEL.task_diagnostics(TaskId(3)), None);
        assert_eq!(DIAG_KERNEL.task_diagnostics(TaskId(u8::MAX)), None);
        assert_eq!(count, 3);
        assert_eq!(summary.uptime_ticks, 100);
        assert_eq!(summary.busy_ticks, 25);
        assert_eq!(summary.idle_ticks, 75);
        assert_eq!(summary.cpu_busy_permille, 250); // 25.0%
        assert_eq!(summary.tickless_suppressed_ticks, 75);
        assert_eq!(summary.tickless_sleep_entries, 1);
        assert_eq!(summary.faulted_task_count, 1);
        assert_eq!(summary.contained_fault_total, 1);

        let s_work = snaps[0].unwrap();
        assert_eq!(s_work.stack_capacity_bytes, 256);
        assert_eq!(s_work.stack_peak_bytes, 128);
        assert_eq!(s_work.stack_peak_percent(), 50);
        assert_eq!(s_work.stack_free_headroom_bytes(), 128);

        let s_unpriv = snaps[1].unwrap();
        assert_eq!(s_unpriv.stack_capacity_bytes, 192); // 256B - 64B cushion
        assert_eq!(s_unpriv.stack_peak_bytes, 96);
        assert_eq!(s_unpriv.stack_peak_percent(), 50);

        // 4. unpriv_id を再初期化スタックで再起動すると、カナリア再ペイントにより Peak Watermark が初期フレーム (64B) にリセットされる
        let fresh_unpriv =
            prepare_task_stack_with_cushion(&mut unpriv_stack.0, dummy_forever, 64).unwrap();
        DIAG_KERNEL.restart_task(unpriv_id, fresh_unpriv).unwrap();
        let (_sum2, _) = DIAG_KERNEL.collect_diagnostics(&mut snaps);
        assert_eq!(snaps[1].unwrap().stack_peak_bytes, 64);
    }

    #[cfg(feature = "cortex-m")]
    #[test]
    fn priority_mutex_multi_lock_partial_release_and_waiter_cancel_demote_accurately() {
        static MULTI_PI_KERNEL: KernelCell<HostArch, 6, 4> = KernelCell::new();
        static WAKE_HI: TaskWakeBinding<HostArch, 6, 4> = TaskWakeBinding::new(&MULTI_PI_KERNEL);
        static WAKE_MED: TaskWakeBinding<HostArch, 6, 4> = TaskWakeBinding::new(&MULTI_PI_KERNEL);
        static LOCK_A: PriorityMutex<HostArch, u32, 6, 4, 4> =
            PriorityMutex::with_kernel(&MULTI_PI_KERNEL, 10);
        static LOCK_B: PriorityMutex<HostArch, u32, 6, 4, 4> =
            PriorityMutex::with_kernel(&MULTI_PI_KERNEL, 20);

        MULTI_PI_KERNEL.reset();
        let _ = HostArch::take_pended_switch();

        let mut s_hi = [0u32; 64];
        let mut s_p2 = [0u32; 64];
        let mut s_med = [0u32; 64];
        let mut s_low = [0u32; 64];

        let sp_hi = prepare_task_stack(&mut s_hi, dummy_forever).unwrap();
        let sp_p2 = prepare_task_stack(&mut s_p2, dummy_forever).unwrap();
        let sp_med = prepare_task_stack(&mut s_med, dummy_forever).unwrap();
        let sp_low = prepare_task_stack(&mut s_low, dummy_forever).unwrap();

        let hi_id = MULTI_PI_KERNEL
            .spawn_task(Priority(1), PrivilegeLevel::Privileged, sp_hi)
            .unwrap();
        let p2_id = MULTI_PI_KERNEL
            .spawn_task(Priority(2), PrivilegeLevel::Privileged, sp_p2)
            .unwrap();
        let med_id = MULTI_PI_KERNEL
            .spawn_task(Priority(5), PrivilegeLevel::Privileged, sp_med)
            .unwrap();
        let low_id = MULTI_PI_KERNEL
            .spawn_task(Priority(10), PrivilegeLevel::Privileged, sp_low)
            .unwrap();
        WAKE_HI.bind_task(hi_id);
        WAKE_MED.bind_task(med_id);

        // low_id (Priority 10) が LOCK_A と LOCK_B の 2 つを同時に獲得する
        MULTI_PI_KERNEL.with(|rt| {
            rt.scheduler_mut().sleep_task(hi_id, 50).unwrap();
            rt.scheduler_mut().sleep_task(p2_id, 50).unwrap();
            rt.scheduler_mut().sleep_task(med_id, 50).unwrap();
        });
        assert_eq!(MULTI_PI_KERNEL.with(|rt| rt.on_pendsv(0)).unwrap().id, low_id);

        let guard_a = LOCK_A.try_lock_for(Some(low_id)).unwrap();
        let guard_b = LOCK_B.try_lock_for(Some(low_id)).unwrap();

        {
            // 1. LOCK_A に hi_id (Priority 1)、LOCK_B に med_id (Priority 5) が競合待機 -> low_id は Priority 1 に昇格
            let mut fut_hi_a = pin!(LOCK_A.lock_for(hi_id));
            let mut fut_med_b = pin!(LOCK_B.lock_for(med_id));
            assert!(WAKE_HI.poll_if_woken(fut_hi_a.as_mut()).unwrap().is_pending());
            assert!(WAKE_MED.poll_if_woken(fut_med_b.as_mut()).unwrap().is_pending());
            assert_eq!(MULTI_PI_KERNEL.task_effective_priority(low_id), Some(Priority(1)));

            // 2. low_id が LOCK_B を握ったまま先に LOCK_A を解放すると、Priority(1) に居座らず
            //    LOCK_B の天井である Priority(5) へ即座に段階降格し、起床した hi_id への PendSV が要求される！
            let _ = HostArch::take_pended_switch();
            drop(guard_a);
            assert_eq!(MULTI_PI_KERNEL.task_effective_priority(low_id), Some(Priority(5)));
            assert!(HostArch::take_pended_switch());
            let hi_guard_a = match WAKE_HI.poll_if_woken(fut_hi_a.as_mut()).unwrap() {
                Poll::Ready(g) => g,
                Poll::Pending => panic!("hi_id must acquire LOCK_A"),
            };
            drop(hi_guard_a);

            // 3. 次に LOCK_B に対して hi_id (Priority 1) がタイムアウト付き待機を開始して一旦 Priority(1) に再昇格した後、
            //    タイムアウト満了で hi_id の待機 Future がキャンセル (Drop) された場合も、
            //    残存ウェイタ med_id の Priority(5) へ即時降格し、Ready な p2_id (Priority 2) へプリエンプト起票される！
            MULTI_PI_KERNEL.with(|rt| rt.scheduler_mut().wake_task(p2_id).unwrap());
            {
                WAKE_HI.wake();
                let mut timed_hi_b = pin!(MULTI_PI_KERNEL.with_timeout(LOCK_B.lock_for(hi_id), 3));
                assert!(matches!(
                    WAKE_HI.poll_if_woken(timed_hi_b.as_mut()),
                    Some(Poll::Pending)
                ));
                assert_eq!(
                    MULTI_PI_KERNEL.task_effective_priority(low_id),
                    Some(Priority(1))
                );

                MULTI_PI_KERNEL.advance_ticks(3);
                let _ = HostArch::take_pended_switch();
                assert!(matches!(
                    WAKE_HI.poll_if_woken(timed_hi_b.as_mut()),
                    Some(Poll::Ready(Err(KernelError::Timeout)))
                ));
            } // timed_hi_b が Drop -> LOCK_B の残存最高ウェイタ med_id (Priority 5) に再計算され p2_id (Priority 2) 向けに PendSV 起票！
            assert_eq!(MULTI_PI_KERNEL.task_effective_priority(low_id), Some(Priority(5)));
            assert!(HostArch::take_pended_switch());
        } // fut_med_b 実体がスコープ離脱で Drop される

        // 4. 残りの med_id もキャンセルされた場合は、LOCK_B 保持中でも本来の base_priority = Priority(10) へ戻る
        assert_eq!(
            MULTI_PI_KERNEL.task_effective_priority(low_id),
            Some(Priority(10))
        );
        drop(guard_b);
    }

    #[cfg(feature = "cortex-m")]
    #[test]
    fn tickless_idle_early_irq_unmask_observes_updated_ticks_and_expired_timers() {
        use core::sync::atomic::{AtomicU64, AtomicUsize};
        use sunshow_arch::{ArchError, MpuRegion};
        use sunshow_arch::cortex_m::{SysTickRegs, SysTickTickless};

        // 並列実行される他テストのクリティカルセクションと干渉しない専用模擬 Arch
        struct IsolatedIrqTestArch;
        static LOCAL_CRIT_DEPTH: AtomicUsize = AtomicUsize::new(0);
        static LOCAL_UNMASK_ISR: AtomicUsize = AtomicUsize::new(0);

        impl Arch for IsolatedIrqTestArch {
            type InterruptState = usize;
            fn enter_critical() -> usize {
                LOCAL_CRIT_DEPTH.fetch_add(1, Ordering::SeqCst)
            }
            fn exit_critical(_: usize) {
                if LOCAL_CRIT_DEPTH.fetch_sub(1, Ordering::SeqCst) == 1 {
                    let raw = LOCAL_UNMASK_ISR.swap(0, Ordering::SeqCst);
                    if raw != 0 {
                        let isr: fn() = unsafe { core::mem::transmute::<usize, fn()>(raw) };
                        isr();
                    }
                }
            }
            fn pend_context_switch() {}
            fn wait_for_interrupt() {}
            fn supports_mpu() -> bool {
                false
            }
            fn configure_mpu(_: &[MpuRegion]) -> Result<(), ArchError> {
                Ok(())
            }
        }

        static RACE_KERNEL: KernelCell<IsolatedIrqTestArch, 4, 4> = KernelCell::new();
        static CTRL_WAKE: TaskWakeBinding<IsolatedIrqTestArch, 4, 4> =
            TaskWakeBinding::new(&RACE_KERNEL);
        static IO_WAKE: TaskWakeBinding<IsolatedIrqTestArch, 4, 4> =
            TaskWakeBinding::new(&RACE_KERNEL);
        static ISR_OBSERVED_TICKS: AtomicU64 = AtomicU64::new(0);
        static ISR_OBSERVED_CTRL_READY: AtomicBool = AtomicBool::new(false);
        static CTRL_TASK_SLOT: core::sync::atomic::AtomicU8 =
            core::sync::atomic::AtomicU8::new(u8::MAX);

        fn simulated_uart_rx_isr() {
            // cpsie i (割り込みマスク解除) の瞬間に発火した外部 ISR が観測するシステム状態
            ISR_OBSERVED_TICKS.store(RACE_KERNEL.now_ticks(), Ordering::SeqCst);
            let ctrl_id = TaskId(CTRL_TASK_SLOT.load(Ordering::SeqCst));
            let is_ready = RACE_KERNEL
                .with(|rt| rt.scheduler().task(ctrl_id).map(|t| t.state == TaskState::Ready))
                .unwrap_or(false);
            ISR_OBSERVED_CTRL_READY.store(is_ready, Ordering::SeqCst);
            IO_WAKE.wake();
        }

        LOCAL_CRIT_DEPTH.store(0, Ordering::SeqCst);
        LOCAL_UNMASK_ISR.store(0, Ordering::SeqCst);
        RACE_KERNEL.reset();
        ISR_OBSERVED_TICKS.store(0, Ordering::SeqCst);
        ISR_OBSERVED_CTRL_READY.store(false, Ordering::SeqCst);

        let mut s_ctrl = [0u32; 64];
        let mut s_io = [0u32; 64];
        let mut s_idle = [0u32; 32];
        let sp_ctrl = prepare_task_stack(&mut s_ctrl, dummy_forever).unwrap();
        let sp_io = prepare_task_stack(&mut s_io, dummy_forever).unwrap();
        let sp_idle = prepare_task_stack(&mut s_idle, dummy_forever).unwrap();

        let ctrl_id = RACE_KERNEL
            .spawn_task(Priority(1), PrivilegeLevel::Privileged, sp_ctrl)
            .unwrap();
        let io_id = RACE_KERNEL
            .spawn_task(Priority(2), PrivilegeLevel::Privileged, sp_io)
            .unwrap();
        let idle_id = RACE_KERNEL.spawn_idle_task(sp_idle).unwrap();
        CTRL_TASK_SLOT.store(ctrl_id.0, Ordering::SeqCst);
        CTRL_WAKE.bind_task(ctrl_id);
        IO_WAKE.bind_task(io_id);

        // ctrl_id は 10 ticks の DelayFuture、io_id は外部 UART 割り込み待ち (Blocked)
        assert_eq!(RACE_KERNEL.with(|rt| rt.on_pendsv(0)).unwrap().id, ctrl_id);
        let mut ctrl_delay = pin!(RACE_KERNEL.delay_ticks(10));
        assert_eq!(
            CTRL_WAKE.poll_if_woken(ctrl_delay.as_mut()),
            Some(Poll::Pending)
        );
        CTRL_WAKE.wait_until_woken(None);

        assert_eq!(
            RACE_KERNEL
                .with(|rt| rt.on_pendsv(sp_ctrl.initial_psp))
                .unwrap()
                .id,
            io_id
        );
        let _ = IO_WAKE.take_woken();
        IO_WAKE.wait_until_woken(None);
        assert_eq!(
            RACE_KERNEL
                .with(|rt| rt.on_pendsv(sp_io.initial_psp))
                .unwrap()
                .id,
            idle_id
        );

        let mut st_regs = SysTickRegs {
            csr: 0,
            rvr: 0,
            cvr: 0,
            calib: 0,
        };
        let mut icsr: u32 = 0;
        unsafe {
            SysTickRegs::init_at(&raw mut st_regs, 16_000_000, 1000).unwrap();
        }
        let mut tickless =
            unsafe { SysTickTickless::new_at(&raw mut st_regs, &raw mut icsr, 16_000_000, 1000) }
                .unwrap();

        // 10 ticks 経過した瞬間に外部 UART RX 割り込みも同時に保留され、cpsie i の瞬間に ISR が走る競合を模擬
        let elapsed = RACE_KERNEL.step_tickless_idle_with(&mut tickless, |_clk| unsafe {
            assert!(LOCAL_CRIT_DEPTH.load(Ordering::SeqCst) > 0);
            let csr = core::ptr::read_volatile(&raw const st_regs.csr);
            core::ptr::write_volatile(&raw mut st_regs.csr, csr | SysTickTickless::CSR_COUNTFLAG);
            core::ptr::write_volatile(&raw mut st_regs.cvr, 0);
            LOCAL_UNMASK_ISR.store(simulated_uart_rx_isr as *const () as usize, Ordering::SeqCst);
        });

        assert_eq!(elapsed, 10);
        // 外部 ISR が走った瞬間に既に now_ticks == 10 に更新済みであり、かつ高優先度 ctrl_id のタイマ起床も完了していること！
        assert_eq!(ISR_OBSERVED_TICKS.load(Ordering::SeqCst), 10);
        assert!(ISR_OBSERVED_CTRL_READY.load(Ordering::SeqCst));
        // その後の PendSV では低優先度 io_id ではなく高優先度 ctrl_id が確実にディスパッチされる
        assert_eq!(
            RACE_KERNEL
                .with(|rt| rt.on_pendsv(sp_idle.initial_psp))
                .unwrap()
                .id,
            ctrl_id
        );
    }

    #[test]
    fn crash_crc_words_match_the_previous_byte_order() {
        for state in [0, u32::MAX, 0x3456_89ab] {
            for word in [0, 1, 0x8000_0000, 0x1234_5678, u32::MAX] {
                let mut expected = state;
                for byte in word.to_le_bytes() {
                    expected ^= u32::from(byte);
                    for _ in 0..8 {
                        expected =
                            (expected >> 1) ^ if expected & 1 == 0 { 0 } else { 0xedb8_8320 };
                    }
                }
                assert_eq!(CrashRecord::crc32_update_u32(state, word), expected);
            }
        }
    }

    #[cfg(all(feature = "cortex-m", feature = "mpu"))]
    #[test]
    fn crash_record_crc32_uninit_clear_multi_fault_queue_and_psp_frame_bounds() {
        use sunshow_arch::armv8m_mpu::{Armv8mIsolationRegion, MemoryKind};

        // 1. CrashRecord の CRC-32 整合性検証、1-bit 破損検出、および take_from_uninit 自動クリア
        let mut slot = CrashRecord::with_details(
            TaskId(2),
            FaultKind::MpuAccessViolation,
            0x0800_1234,
            0x0800_1201,
            0x3800_0538,
            0x0000_0082,
        );
        assert!(slot.is_valid());
        let mut corrupted = slot;
        corrupted.fault_addr ^= 1; // MAGIC は一致したまま 1-bit だけ SRAM 化けしたケース
        assert!(!corrupted.is_valid());

        let taken = unsafe { CrashRecord::take_from_uninit(&raw mut slot) }.unwrap();
        assert_eq!(taken.task_id, 2);
        assert_eq!(taken.program_counter, 0x0800_1234);
        assert_eq!(taken.link_register, 0x0800_1201);
        assert_eq!(taken.fault_addr, 0x3800_0538);
        assert_eq!(taken.cfsr, 0x0000_0082);
        // 読み取り直後にスロットが自動クリアされ、2回目の読み取りでは None になること
        assert_eq!(unsafe { CrashRecord::take_from_uninit(&raw mut slot) }, None);

        // 2. 複数の非特権タスクが連続してフォルトした際も FIFO キューで全件保持され上書き消失しないこと
        #[repr(C, align(32))]
        struct AlignedStack([u32; 64]);

        let mut rt: KernelRuntime<4, 4> = KernelRuntime::new();
        let mut st_a = AlignedStack([0; 64]);
        let mut st_b = AlignedStack([0; 64]);
        let sp_a = prepare_task_stack_with_cushion(&mut st_a.0, dummy_forever, 32).unwrap();
        let sp_b = prepare_task_stack_with_cushion(&mut st_b.0, dummy_forever, 32).unwrap();

        let reg_a = [Armv8mIsolationRegion {
            base_addr: st_a.0.as_ptr() as usize,
            size_bytes: core::mem::size_of::<AlignedStack>(),
            writable: true,
            executable: false,
            kind: MemoryKind::Normal,
        }];
        let reg_b = [Armv8mIsolationRegion {
            base_addr: st_b.0.as_ptr() as usize,
            size_bytes: core::mem::size_of::<AlignedStack>(),
            writable: true,
            executable: false,
            kind: MemoryKind::Normal,
        }];

        let task_a = rt.spawn_isolated_task(Priority(2), sp_a, &reg_a).unwrap();
        let task_b = rt.spawn_isolated_task(Priority(3), sp_b, &reg_b).unwrap();

        // task_a 実行中に PSP 例外フレーム境界検査を検証（正常 PSP vs 下限未満 vs 上端超過 vs 他タスクスタック偽装）
        assert_eq!(rt.on_pendsv(0).unwrap().id, task_a);
        assert!(rt.is_valid_exception_psp_frame(sp_a.initial_psp));
        assert!(!rt.is_valid_exception_psp_frame(sp_a.stack_limit - 4)); // PSPLIM 未満
        assert!(!rt.is_valid_exception_psp_frame(sp_a.initial_psp + 40)); // stack_top (initial_psp+64) を +32 フレームが超過
        assert!(!rt.is_valid_exception_psp_frame(sp_b.initial_psp)); // 他タスクのスタックへの偽装 PSP

        // スーパーバイザ巡回前に task_a と task_b が連続してフォルト
        let _ = rt
            .report_task_fault_detailed(
                task_a,
                FaultKind::MpuAccessViolation,
                0x3800_0538,
                0x1000_1111,
                0x1000_1101,
                0x82,
            )
            .unwrap();
        let _ = rt
            .report_task_fault_detailed(
                task_b,
                FaultKind::WatchdogTimeout,
                0,
                0x1000_2222,
                0x1000_2201,
                0,
            )
            .unwrap();

        assert_eq!(rt.pending_contained_faults(), 2);
        let n1 = rt.take_contained_fault().unwrap();
        let n2 = rt.take_contained_fault().unwrap();
        assert_eq!(rt.take_contained_fault(), None);

        assert_eq!(n1.task_id, task_a);
        assert_eq!(n1.kind, FaultKind::MpuAccessViolation);
        assert!(n1.record.is_valid());
        assert_eq!(n1.record.link_register, 0x1000_1101);
        assert_eq!(n1.record.cfsr, 0x82);

        assert_eq!(n2.task_id, task_b);
        assert_eq!(n2.kind, FaultKind::WatchdogTimeout);
        assert!(n2.record.is_valid());
    }

    #[cfg(all(feature = "cortex-m", feature = "mpu", feature = "syscall"))]
    #[test]
    fn unprivileged_syscall_ipc_channel_signal_async_timers_and_confused_deputy_guard() {
        use sunshow_arch::armv8m_mpu::{Armv8mIsolationRegion, MemoryKind};

        #[repr(C, align(32))]
        struct IsolatedArena {
            stack: [u32; 64],
            scratch_u32: u32,
            scratch_u64: u64,
            user_flag: AtomicBool,
            _pad: [u8; 16],
        }
        const _: () = assert!(core::mem::size_of::<IsolatedArena>().is_multiple_of(32));

        static UNPRIV_KERNEL: KernelCell<HostArch, 4, 4> = KernelCell::new();
        static PRIV_TO_SANDBOX_CH: AsyncChannel<HostArch, u32, 2> = AsyncChannel::new();
        static SANDBOX_TO_PRIV_CH: AsyncChannel<HostArch, u32, 1> = AsyncChannel::new();
        static SANDBOX_SIG: AsyncSignal<HostArch, u32> = AsyncSignal::new();
        static mut SANDBOX_MEM: IsolatedArena = IsolatedArena {
            stack: [0; 64],
            scratch_u32: 0,
            scratch_u64: 0,
            user_flag: AtomicBool::new(false),
            _pad: [0; 16],
        };
        static mut KERNEL_SECRET: u32 = 0x5AFE_BEEF;

        UNPRIV_KERNEL.reset();
        UNPRIV_KERNEL.install_host_svcall_bridge();
        while PRIV_TO_SANDBOX_CH.try_recv().is_ok() {}
        while SANDBOX_TO_PRIV_CH.try_recv().is_ok() {}
        let _ = SANDBOX_SIG.try_take();

        let mut priv_stack = [0u32; 64];
        let priv_sp = prepare_task_stack(&mut priv_stack, dummy_forever).unwrap();
        let sandbox_sp = unsafe {
            prepare_task_stack_with_cushion(&mut *(&raw mut SANDBOX_MEM.stack), dummy_forever, 32)
                .unwrap()
        };

        let sandbox_regions = [Armv8mIsolationRegion {
            base_addr: (&raw const SANDBOX_MEM) as usize,
            size_bytes: core::mem::size_of::<IsolatedArena>(),
            writable: true,
            executable: false,
            kind: MemoryKind::Normal,
        }];

        let priv_id = UNPRIV_KERNEL
            .spawn_task(Priority(1), PrivilegeLevel::Privileged, priv_sp)
            .unwrap();
        let sandbox_id = UNPRIV_KERNEL
            .spawn_isolated_task(Priority(2), sandbox_sp, &sandbox_regions)
            .unwrap();

        let rx_ipc = UNPRIV_KERNEL
            .register_ipc_channel(&PRIV_TO_SANDBOX_CH)
            .unwrap();
        let tx_ipc = UNPRIV_KERNEL
            .register_ipc_channel(&SANDBOX_TO_PRIV_CH)
            .unwrap();
        let sig_ipc = UNPRIV_KERNEL.register_ipc_signal(&SANDBOX_SIG).unwrap();

        // priv_id をスリープさせて非特権 sandbox_id を CPU アクティブにする
        UNPRIV_KERNEL.with(|rt| rt.scheduler_mut().sleep_task(priv_id, 100).unwrap());
        assert_eq!(
            UNPRIV_KERNEL.with(|rt| rt.on_pendsv(0)).unwrap().id,
            sandbox_id
        );

        // 1. Confused Deputy 防御：非特権タスクが特権 KERNEL_SECRET を IPC 受信先／送信元に指定すると拒否される
        //    （注意：ホストテストのローカルスタック変数も SANDBOX_MEM 領域外のため、正当バッファは SANDBOX_MEM 内を使う）
        assert_eq!(
            rx_ipc.try_recv_to_ptr(&raw mut KERNEL_SECRET),
            Err(KernelError::MemoryAccessDenied)
        );
        assert_eq!(
            tx_ipc.try_send_from_ptr(&raw const KERNEL_SECRET),
            Err(KernelError::MemoryAccessDenied)
        );
        assert_eq!(
            unsafe { core::ptr::read_volatile(&raw const KERNEL_SECRET) },
            0x5AFE_BEEF
        );

        // 2. 正当な SANDBOX_MEM 内のバッファを用いた双方向 IPC チャネル送受信
        PRIV_TO_SANDBOX_CH.try_send(0x1234_5678).unwrap();
        unsafe {
            rx_ipc
                .try_recv_to_ptr(&raw mut SANDBOX_MEM.scratch_u32)
                .unwrap();
            assert_eq!(
                core::ptr::read_volatile(&raw const SANDBOX_MEM.scratch_u32),
                0x1234_5678
            );
            core::ptr::write_volatile(&raw mut SANDBOX_MEM.scratch_u32, 0x9ABC_DEF0);
            tx_ipc
                .try_send_from_ptr(&raw const SANDBOX_MEM.scratch_u32)
                .unwrap();
        }
        assert_eq!(SANDBOX_TO_PRIV_CH.try_recv(), Ok(0x9ABC_DEF0));

        // 3. WaitNotification の TOCTOU 防止検証：SANDBOX_MEM.user_flag == false なら Blocked へ遷移し、
        //    特権／ISR 側からカーネル IPC 起床 (notify_task_ipc) 後に呼ぶとブロックせず即 KeepRunning で通過する
        let flag_ref = unsafe { &*(&raw const SANDBOX_MEM.user_flag) };
        syscall_wait_until_flag(flag_ref, None).unwrap();
        assert_eq!(
            UNPRIV_KERNEL
                .with(|rt| rt.scheduler().task(sandbox_id).unwrap().state),
            TaskState::Blocked
        );
        UNPRIV_KERNEL.notify_task_ipc(sandbox_id);
        assert_eq!(
            UNPRIV_KERNEL.with(|rt| rt.on_pendsv(0)).unwrap().id,
            sandbox_id
        );
        // 既に通知を受けているため今度はブロックせず Running を維持！
        syscall_wait_notification(None).unwrap();
        assert_eq!(
            UNPRIV_KERNEL
                .with(|rt| rt.scheduler().task(sandbox_id).unwrap().state),
            TaskState::Running
        );

        // 4. 特権タスク（全メモリ許可）上で非同期 IPC Future + SyscallDelayFuture + with_syscall_timeout をエンドツーエンド駆動
        UNPRIV_KERNEL.with(|rt| rt.scheduler_mut().wake_task(priv_id).unwrap());
        assert_eq!(
            UNPRIV_KERNEL
                .with(|rt| rt.on_pendsv(sandbox_sp.initial_psp))
                .unwrap()
                .id,
            priv_id
        );

        let waker = noop_syscall_waker();
        let mut cx = Context::from_waker(&waker);
        {
            let mut timed_recv = pin!(with_syscall_timeout(rx_ipc.recv(), 5));
            assert_eq!(timed_recv.as_mut().poll(&mut cx), Poll::Pending);
            // TimerTable に 1 件登録済み
            assert_eq!(UNPRIV_KERNEL.with(|rt| rt.timers().len()), 1);

            // 期限内 (2 ticks) にデータ到着 -> Ok(Ok(77)) で完了し TimerTable も即解放される
            UNPRIV_KERNEL.advance_ticks(2);
            PRIV_TO_SANDBOX_CH.try_send(77).unwrap();
            assert_eq!(timed_recv.as_mut().poll(&mut cx), Poll::Ready(Ok(Ok(77))));
            assert_eq!(UNPRIV_KERNEL.with(|rt| rt.timers().len()), 0);
        }
        {
            // データ未着のまま 4 ticks 経過 -> Err(Timeout) かつ Drop で受信ウェイタも自動解除される
            let mut timed_expire = pin!(with_syscall_timeout(sig_ipc.wait(), 4));
            assert_eq!(timed_expire.as_mut().poll(&mut cx), Poll::Pending);
            UNPRIV_KERNEL.advance_ticks(4);
            assert_eq!(
                timed_expire.as_mut().poll(&mut cx),
                Poll::Ready(Err(KernelError::Timeout))
            );
        }
        SANDBOX_SIG.signal(555);
        assert_eq!(sig_ipc.try_take(), Ok(555));
        sunshow_arch::cortex_m::set_host_svcall_hook(None);
    }

    #[test]
    fn arch_agnostic_kernel_runtime_context_switch_and_byte_stack_diagnostics() {
        static AG_KERNEL: KernelCell<HostArch, 4, 4> = KernelCell::new();
        static AG_WAKE: TaskWakeBinding<HostArch, 4, 4> = TaskWakeBinding::new(&AG_KERNEL);
        static AG_CH: AsyncChannel<HostArch, u16, 4> = AsyncChannel::new();

        fn fatal_unreachable(_: CrashRecord) -> ! {
            unreachable!("fatal fault hook must not trigger in normal execution")
        }

        AG_KERNEL.reset();
        let _ = HostArch::take_pended_switch();

        // 1. バイト配列から任意の Arch（ここでは HostArch）向けの初期スタックを構築し登録できること
        let mut work_stack = [0xCCu8; 256];
        let mut idle_stack = [0xCCu8; 160];
        let work_init = prepare_arch_task_stack::<HostArch>(&mut work_stack, dummy_forever, 16)
            .expect("work stack init");
        let idle_init = prepare_arch_task_stack::<HostArch>(&mut idle_stack, dummy_forever, 0)
            .expect("idle stack init");

        let work_id = AG_KERNEL
            .spawn_task(Priority(1), PrivilegeLevel::Privileged, work_init)
            .unwrap();
        let idle_id = AG_KERNEL.spawn_idle_task(idle_init).unwrap();
        AG_WAKE.bind_task(work_id);

        // 2. アーキテクチャ中立の on_context_switch でディスパッチされること
        let d0 = AG_KERNEL.on_context_switch(0, fatal_unreachable).unwrap();
        assert_eq!(d0.id, work_id);
        assert_eq!(d0.stack_ptr, work_init.initial_sp);

        // 3. タスク内 async チャネル + DelayFuture + TaskWakeBinding が非 Cortex-M/非 Syscall 構成でも完全動作すること
        let mut recv_fut = pin!(AG_CH.recv());
        let mut delay_fut = pin!(AG_KERNEL.delay_ticks(5));
        assert_eq!(
            AG_WAKE.poll_pair_if_woken(recv_fut.as_mut(), delay_fut.as_mut()),
            Some((Poll::Pending, Poll::Pending))
        );
        AG_WAKE.wait_until_woken(None);
        assert!(HostArch::take_pended_switch());

        let d1 = AG_KERNEL
            .on_context_switch(work_init.initial_sp, fatal_unreachable)
            .unwrap();
        assert_eq!(d1.id, idle_id);

        // 5 ticks 進めると DelayFuture が起床し、チャネル送信でデータも届くこと
        AG_KERNEL.advance_ticks(5);
        AG_CH.try_send(0x4809).unwrap();
        let d2 = AG_KERNEL
            .on_context_switch(idle_init.initial_sp, fatal_unreachable)
            .unwrap();
        assert_eq!(d2.id, work_id);
        assert_eq!(
            AG_WAKE.poll_pair_if_woken(recv_fut.as_mut(), delay_fut.as_mut()),
            Some((Poll::Ready(0x4809), Poll::Ready(())))
        );

        // 4. 非 4B 整列のバイト単位スタック消費もカナリア走査と 32-bit stack_peak_percent() で正確に観測できること
        let extra_depth = HostArch::INITIAL_FRAME_BYTES + 27;
        // SAFETY: `work_init.stack_top - extra_depth` は `work_stack` 内の有効なペイント済み領域を指す。
        unsafe {
            core::ptr::write_volatile((work_init.stack_top - extra_depth) as *mut u8, 0x77);
        }
        let mut snaps = [None; 4];
        let (summary, count) = AG_KERNEL.collect_diagnostics(&mut snaps);
        assert_eq!(count, 2);
        assert_eq!(summary.uptime_ticks, 5);
        let work_snap = snaps[0].unwrap();
        assert_eq!(work_snap.stack_peak_bytes, extra_depth as u32);
        let expected_pct = ((extra_depth as u32) * 100 / work_snap.stack_capacity_bytes) as u8;
        assert_eq!(work_snap.stack_peak_percent(), expected_pct);

        // 5. stack_peak_percent() の極端な境界値（0 容量・超過・大きな u32 値）で 64-bit 演算なしでも正確に算出されること
        let mut edge = work_snap;
        edge.stack_capacity_bytes = 0;
        assert_eq!(edge.stack_peak_percent(), 0);
        edge.stack_capacity_bytes = 100;
        edge.stack_peak_bytes = 150;
        assert_eq!(edge.stack_peak_percent(), 100);
        edge.stack_capacity_bytes = 100_000_000;
        edge.stack_peak_bytes = 50_000_000;
        assert_eq!(edge.stack_peak_percent(), 50);

        // 6. MPU / Syscall 無効化時は KernelCell の不要な 64B アライメント強制が解除されること
        #[cfg(not(feature = "syscall"))]
        assert!(core::mem::align_of::<KernelCell<HostArch, 4, 4>>() < 64);
    }

    #[test]
    fn tickless_idle_uses_in_critical_wait_and_pends_switch_after_unmask() {
        use core::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
        use sunshow_arch::TicklessClock;

        static IN_WFI_CRITICAL: AtomicBool = AtomicBool::new(false);
        static WAIT_IN_CRIT_CALLED: AtomicUsize = AtomicUsize::new(0);
        static WAIT_PLAIN_CALLED: AtomicUsize = AtomicUsize::new(0);
        static PEND_CALLED_OUTSIDE: AtomicBool = AtomicBool::new(false);
        static PEND_CALLS: AtomicUsize = AtomicUsize::new(0);

        struct StrictWfiArch;

        impl Arch for StrictWfiArch {
            type InterruptState = bool;
            fn enter_critical() -> bool {
                false
            }
            fn exit_critical(_: bool) {}
            fn enter_wfi_critical() -> bool {
                let prev = IN_WFI_CRITICAL.swap(true, Ordering::SeqCst);
                prev
            }
            fn exit_wfi_critical(prev: bool) {
                IN_WFI_CRITICAL.store(prev, Ordering::SeqCst);
            }
            fn wait_for_interrupt() {
                WAIT_PLAIN_CALLED.fetch_add(1, Ordering::SeqCst);
            }
            fn wait_for_interrupt_in_critical() {
                assert!(IN_WFI_CRITICAL.load(Ordering::SeqCst));
                WAIT_IN_CRIT_CALLED.fetch_add(1, Ordering::SeqCst);
            }
            fn pend_context_switch() {
                PEND_CALLS.fetch_add(1, Ordering::SeqCst);
                PEND_CALLED_OUTSIDE.store(!IN_WFI_CRITICAL.load(Ordering::SeqCst), Ordering::SeqCst);
            }
            fn supports_mpu() -> bool {
                false
            }
            fn configure_mpu(
                _: &[sunshow_arch::MpuRegion],
            ) -> Result<(), sunshow_arch::ArchError> {
                Ok(())
            }
        }

        struct MockClock(u64);
        impl TicklessClock for MockClock {
            fn max_suppress_ticks(&self) -> u64 {
                100
            }
            fn arm_suppress_ticks(&mut self, max_ticks: u64) -> u64 {
                max_ticks
            }
            fn complete_sleep_and_restore(&mut self) -> u64 {
                self.0
            }
        }

        IN_WFI_CRITICAL.store(false, Ordering::SeqCst);
        WAIT_IN_CRIT_CALLED.store(0, Ordering::SeqCst);
        WAIT_PLAIN_CALLED.store(0, Ordering::SeqCst);
        PEND_CALLED_OUTSIDE.store(false, Ordering::SeqCst);
        PEND_CALLS.store(0, Ordering::SeqCst);

        static STRICT_KERNEL: KernelCell<StrictWfiArch, 4, 4> = KernelCell::new();
        STRICT_KERNEL.reset();
        let mut s_work = [0u8; 256];
        let mut s_idle = [0u8; 128];
        let sp_work = prepare_arch_task_stack::<HostArch>(&mut s_work, dummy_forever, 0).unwrap();
        let sp_idle = prepare_arch_task_stack::<HostArch>(&mut s_idle, dummy_forever, 0).unwrap();
        let work_id = STRICT_KERNEL
            .spawn_task(Priority(1), PrivilegeLevel::Privileged, sp_work)
            .unwrap();
        let _idle_id = STRICT_KERNEL.spawn_idle_task(sp_idle).unwrap();
        assert_eq!(STRICT_KERNEL.with(|rt| rt.on_pendsv(0)).unwrap().id, work_id);
        STRICT_KERNEL.sleep_current(5);
        let _ = STRICT_KERNEL.with(|rt| rt.on_pendsv(sp_work.initial_sp));
        PEND_CALLS.store(0, Ordering::SeqCst);
        PEND_CALLED_OUTSIDE.store(false, Ordering::SeqCst);

        let mut clock = MockClock(5);
        let elapsed = STRICT_KERNEL.step_tickless_idle(&mut clock);
        assert_eq!(elapsed, 5);
        assert_eq!(WAIT_IN_CRIT_CALLED.load(Ordering::SeqCst), 1);
        assert_eq!(WAIT_PLAIN_CALLED.load(Ordering::SeqCst), 0);
        assert_eq!(PEND_CALLS.load(Ordering::SeqCst), 1);
        assert!(PEND_CALLED_OUTSIDE.load(Ordering::SeqCst));

        // 既に Ready なら待機せず、未使用のコールバックも割り込みマスク復元後に破棄する。
        struct SleepGuard;
        impl Drop for SleepGuard {
            fn drop(&mut self) {
                assert!(!IN_WFI_CRITICAL.load(Ordering::SeqCst));
            }
        }
        let guard = SleepGuard;
        let elapsed = STRICT_KERNEL.step_tickless_idle_with(&mut clock, move |_| drop(guard));
        assert_eq!(elapsed, 0);
        assert_eq!(PEND_CALLS.load(Ordering::SeqCst), 2);
    }

    #[test]
    fn software_stack_canary_contains_unprivileged_and_halts_privileged() {
        let kernel = KernelCell::<HostArch, 4, 2>::new();
        let mut unpriv_buf = [0u8; 256];
        let mut priv_buf = [0u8; 256];
        let mut idle_buf = [0u8; 128];

        let unpriv_init =
            prepare_arch_task_stack::<HostArch>(&mut unpriv_buf, dummy_forever, 0).unwrap();
        let priv_init =
            prepare_arch_task_stack::<HostArch>(&mut priv_buf, dummy_forever, 0).unwrap();
        let idle_init =
            prepare_arch_task_stack::<HostArch>(&mut idle_buf, dummy_forever, 0).unwrap();

        let unpriv_id = kernel
            .spawn_task(Priority(1), PrivilegeLevel::Unprivileged, unpriv_init)
            .unwrap();
        let priv_id = kernel
            .spawn_task(Priority(2), PrivilegeLevel::Privileged, priv_init)
            .unwrap();
        let _idle_id = kernel.spawn_idle_task(idle_init).unwrap();

        // 非特権タスクの stack_limit カナリアを破壊した状態で正常 SP を返しても隔離停止し、次タスクへ継続。
        let first = kernel.with(|rt| rt.on_pendsv_ext(0, false));
        assert!(matches!(first, PendSvOutcome::Dispatched(t) if t.id == unpriv_id));
        unsafe {
            core::ptr::write_volatile(unpriv_init.stack_limit as *mut u8, 0x5A);
        }
        let next = kernel.with(|rt| rt.on_pendsv_ext(unpriv_init.initial_sp, false));
        assert!(matches!(next, PendSvOutcome::Dispatched(t) if t.id == priv_id));
        assert_eq!(
            kernel.with(|rt| rt.scheduler().task(unpriv_id).unwrap().state),
            TaskState::Faulted(FaultKind::StackOverflow)
        );
        assert!(kernel.with(|rt| rt.take_contained_fault()).is_some());

        // 特権タスクの stack_limit カナリアを破壊した場合は FatalStackOverflow を返す。
        unsafe {
            core::ptr::write_volatile(priv_init.stack_limit as *mut u8, 0x00);
        }
        let fatal = kernel.with(|rt| rt.on_pendsv_ext(priv_init.initial_sp, false));
        assert!(matches!(
            fatal,
            PendSvOutcome::FatalStackOverflow(rec)
                if rec.task_id == priv_id.0 && rec.fault_kind == FaultKind::StackOverflow as u8
        ));
    }
}
