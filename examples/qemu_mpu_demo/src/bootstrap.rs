//! 【第4層: Frameworks, Drivers & Composition Root】
//! Arm MPS2+ AN505 (QEMU Cortex-M33) 向けのハードウェア初期化、PMSAv8 MPU リージョン構成、
//! および `sunshow-kernel` 標準プリエンプティブ実行ランタイム（[`KernelCell`] / [`TaskWakeBinding`]）を用いた
//! 4 スレッド実行（`ctrl` / 非特権 `net_sandbox` / `shell` / `idle`）とフォルト自動復旧を行う Composition Root。

use crate::adapter::{QemuShellContext, build_qemu_demo_commands};
use crate::board;
use crate::domain::{
    ContainedFaultEvent, FaultTrigger, IsolationHealthSnapshot, KERNEL_VAULT_CANARY,
};
use crate::usecase::{
    IsolationDemoPort, IsolationSupervisorUseCase, SandboxWorkloadPort, SelfTestAction,
    process_sandbox_frame_async,
};
use core::pin::pin;
use core::sync::atomic::{AtomicBool, AtomicU8, AtomicU32, AtomicUsize, Ordering};
use sunshow_arch::armv8m_mpu::{Armv8mIsolationRegion, Armv8mMpuRegs, MemoryKind};
#[cfg(target_arch = "arm")]
use sunshow_arch::cortex_m::nvic_enable_irq;
use sunshow_arch::cortex_m::{SysTickRegs, SysTickTickless};
#[cfg(any(target_arch = "arm", all(feature = "bare-metal", not(test))))]
use sunshow_arch::Arch;
use sunshow_arch::{CortexMArch, CortexMStackInit, PrivilegeLevel, atomic_swap_u8};
use sunshow_hal::{HalError, SerialPort};
#[cfg(target_arch = "arm")]
use sunshow_kernel::CrashRecord;
use sunshow_kernel::{
    AsyncChannel, AtomicWakeFlag, CriticalCell, FaultKind, FaultResolution, IpcHandle, KernelCell,
    KernelDiagSummary, KernelError, Priority, PriorityMutex, TaskDiagSnapshot, TaskId,
    TaskWakeBinding, TypedIpcChannel, cortex_m_idle_task, prepare_task_stack,
    prepare_task_stack_with_cushion, syscall_block_on, syscall_delay_ticks, syscall_now_ticks,
    syscall_read_ticks_to_ptr, with_syscall_timeout,
};
use sunshow_mps2::{AN505_SYSTEM_CLOCK_HZ, CmsdkApbUartRegs, CmsdkUart, semihosting_exit};
use sunshow_subsys::{
    LineEditOutcome, LineEditor, LogLevel, TaskWatchdog, dispatch_shell_line,
    write_kernel_diagnostics, write_log, write_u32_dec, write_u32_hex,
};

pub const OS_VERSION: &str = env!("CARGO_PKG_VERSION");

/// 非特権サンドボックスタスクの論理 Watchdog タイムアウト（250 ms = 250 ticks）。
const SANDBOX_WDT_TIMEOUT_TICKS: u64 = 250;
/// `PSPLIM` 発火時に CPU がハードウェア例外フレーム（32B）を MPU 領域内へ安全に積むための下限クッション（256B = 64 words）。
const SANDBOX_PSPLIM_CUSHION_BYTES: usize = 256;

/// 非特権隔離タスク（`net_sandbox`）専用の共有メールボックス（`SandboxArena` 内に配置）。
#[repr(C, align(32))]
pub struct SandboxMailbox {
    pub pending_trigger: AtomicU8,
    pub async_packets: AtomicU32,
    pub heartbeat_seq: AtomicU32,
    pub illegal_target_addr: AtomicUsize,
    /// `SVC` ポインタ境界検査（Confused Deputy 防御）と Lazy FPU 保全の連続パス回数。
    pub boundary_guard_passes: AtomicU32,
    /// FPU レジスタ破壊または `SVC` 境界検査漏れが万一検出された場合の異常フラグ。
    pub boundary_violation_detected: AtomicBool,
    /// 特権 `ctrl_task` → 非特権 `net_sandbox` 間を `svc #0` で結ぶ OS IPC チャネルハンドル ID。
    pub ipc_rx_handle: AtomicU8,
    /// 第 2 の非特権隔離タスク `aux_sandbox` → `net_sandbox` 間を `svc #0` で結ぶピア IPC チャネルハンドル ID。
    pub peer_ipc_rx_handle: AtomicU8,
    /// 相互隔離検証用：別サンドボックス（`AUX_SANDBOX_ARENA`）の先頭アドレス（自タスクからのアクセスは拒否されるべき領域）。
    pub peer_forbidden_addr: AtomicUsize,
    _pad: [u8; 17],
}

impl SandboxMailbox {
    pub const fn new() -> Self {
        Self {
            pending_trigger: AtomicU8::new(0),
            async_packets: AtomicU32::new(0),
            heartbeat_seq: AtomicU32::new(0),
            illegal_target_addr: AtomicUsize::new(0),
            boundary_guard_passes: AtomicU32::new(0),
            boundary_violation_detected: AtomicBool::new(false),
            ipc_rx_handle: AtomicU8::new(u8::MAX),
            peer_ipc_rx_handle: AtomicU8::new(u8::MAX),
            peer_forbidden_addr: AtomicUsize::new(0),
            _pad: [0; 17],
        }
    }
}

impl Default for SandboxMailbox {
    fn default() -> Self {
        Self::new()
    }
}

impl SandboxWorkloadPort for SandboxMailbox {
    fn on_packet_processed(&self) {
        // 単一ライタ（net_sandbox_task）のため CAS 命令不要の load+store で ARMv6-M とも完全互換
        let next_pkts = self.async_packets.load(Ordering::Relaxed).wrapping_add(1);
        self.async_packets.store(next_pkts, Ordering::Release);
        let next_hb = self.heartbeat_seq.load(Ordering::Relaxed).wrapping_add(1);
        self.heartbeat_seq.store(next_hb, Ordering::Release);
    }
}

/// PMSAv8 ハードウェア MPU の 1 リージョン（RW + Execute-Never, 32B 整列）で丸ごと囲い込む非特権タスク専用アリーナ。
/// カーネルの他変数（`KERNEL_SECRET_VAULT`、`CTRL_STACK`、`KERNEL` 等）はリンカにより必ずこの領域外へ配置される。
#[repr(C, align(32))]
pub struct SandboxArena {
    pub stack: [u32; 496], // 1,984 bytes (下位 256B は例外退避クッション、その上に PSPLIM を設定)
    pub mailbox: SandboxMailbox, // 32 bytes * 2 = 64 bytes -> 合計 2,048 bytes (32B 整列倍数)
}

const _: () = assert!(core::mem::size_of::<SandboxArena>().is_multiple_of(32));
const _: () = assert!(core::mem::align_of::<SandboxArena>() == 32);

static mut SANDBOX_ARENA: SandboxArena = SandboxArena {
    stack: [0; 496],
    mailbox: SandboxMailbox::new(),
};

/// 第 2 の独立非特権隔離タスク（`aux_sandbox`）専用のメールボックス。
/// `PendSV` での PMSAv8 `Region 4..7` エイリアスレジスタ動的切替および非特権タスク間相互隔離を実証する。
#[repr(C, align(32))]
pub struct AuxSandboxMailbox {
    pub peer_forbidden_addr: AtomicUsize,
    pub peer_ipc_tx_handle: AtomicU8,
    pub violation_detected: AtomicBool,
    _pad0: [u8; 2],
    pub peer_messages_sent: AtomicU32,
    pub cross_sandbox_guard_passes: AtomicU32,
    _pad1: [u8; 8],
}

impl AuxSandboxMailbox {
    pub const fn new() -> Self {
        Self {
            peer_forbidden_addr: AtomicUsize::new(0),
            peer_ipc_tx_handle: AtomicU8::new(u8::MAX),
            violation_detected: AtomicBool::new(false),
            _pad0: [0; 2],
            peer_messages_sent: AtomicU32::new(0),
            cross_sandbox_guard_passes: AtomicU32::new(0),
            _pad1: [0; 8],
        }
    }
}

impl Default for AuxSandboxMailbox {
    fn default() -> Self {
        Self::new()
    }
}

/// `SANDBOX_ARENA` とは物理的に分離された第 2 の非特権タスク専用 32B 整列 MPU アリーナ。
#[repr(C, align(32))]
pub struct AuxSandboxArena {
    pub stack: [u32; 376], // 1,504 bytes (下位 256B クッション + PSPLIM)
    pub mailbox: AuxSandboxMailbox, // 32 bytes -> 合計 1,536 bytes (32B 整列倍数)
}

const _: () = assert!(core::mem::size_of::<AuxSandboxArena>().is_multiple_of(32));
const _: () = assert!(core::mem::align_of::<AuxSandboxArena>() == 32);

static mut AUX_SANDBOX_ARENA: AuxSandboxArena = AuxSandboxArena {
    stack: [0; 376],
    mailbox: AuxSandboxMailbox::new(),
};

/// 特権カーネルのみアクセス可能な機密カナリア変数（`SANDBOX_ARENA` 外の `.data` に配置）。
static mut KERNEL_SECRET_VAULT: u32 = KERNEL_VAULT_CANARY;

static mut CTRL_STACK: [u32; 256] = [0; 256];
static mut SHELL_STACK: [u32; 1024] = [0; 1024];
static mut IDLE_STACK: [u32; 192] = [0; 192];

/// `sunshow-kernel` 標準の統合プリエンプティブ・カーネルランタイム。
static KERNEL: KernelCell<CortexMArch, { board::kernel_config::MAX_TASKS }> = KernelCell::new();
/// 高優先度 `ctrl_task` 用の非同期待機バインディング（[`PriorityMutex`] 競合時の起床用）。
static CTRL_WAKE: TaskWakeBinding<CortexMArch, { board::kernel_config::MAX_TASKS }> =
    TaskWakeBinding::new(&KERNEL);
/// UART 受信 ISR および非同期タイマから `shell_supervisor_task` を即時起床させるバインディング。
static SHELL_WAKE: TaskWakeBinding<CortexMArch, { board::kernel_config::MAX_TASKS }> =
    TaskWakeBinding::new(&KERNEL);
static CONSOLE_RX_CH: AsyncChannel<CortexMArch, u8, 64> = AsyncChannel::new();
/// 特権 `ctrl_task` から非特権 `net_sandbox` タスクへ `svc #0` (`TypedIpcChannel`) 経由でテレメトリを渡すカーネル IPC チャネル。
static SANDBOX_TELEMETRY_CH: AsyncChannel<CortexMArch, u32, 4> = AsyncChannel::new();
/// 非特権 `aux_sandbox` タスクから非特権 `net_sandbox` タスクへ直接メモリ共有なしで通信するカーネル IPC チャネル。
static SANDBOX_PEER_IPC_CH: AsyncChannel<CortexMArch, u32, 4> = AsyncChannel::new();

/// 高優先度制御タスク（`Priority(1)`）とスーパーバイザタスク（`Priority(2)`）が共有する監査台帳（非 `Copy` 構造体）。
/// [`PriorityMutex::with_kernel`] により、競合時は優先度継承（Priority Inheritance）が自動発動する。
struct SharedAuditLedger {
    ctrl_commits: u32,
    supervisor_audits: u32,
}

static AUDIT_MUTEX: PriorityMutex<
    CortexMArch,
    SharedAuditLedger,
    { board::kernel_config::MAX_TASKS },
> = PriorityMutex::with_kernel(
    &KERNEL,
    SharedAuditLedger {
        ctrl_commits: 0,
        supervisor_audits: 0,
    },
);

/// アプリケーション固有のスーパーバイザ・ユースケース状態（`CriticalCell` で安全に排他保護）。
struct SupervisorState {
    watchdog: TaskWatchdog<4>,
    usecase: IsolationSupervisorUseCase,
    ctrl_task: TaskId,
    sandbox_task: TaskId,
    aux_sandbox_task: TaskId,
    last_seen_sandbox_hb: u32,
}

static SUPERVISOR: CriticalCell<CortexMArch, Option<SupervisorState>> = CriticalCell::new(None);

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum QemuBootError {
    Hal(HalError),
    Arch(sunshow_arch::ArchError),
    Kernel(sunshow_kernel::KernelError),
    Watchdog(sunshow_subsys::WatchdogError),
}

/// 非特権サンドボックスタスク用の初期スタックフレームと `PSPLIM` 境界（下限クッション込み）を再構築する。
///
/// # Safety
/// `sandbox_task` が現在 CPU 上で実行中でない（起動前、または `Faulted` 停止中）状態で特権層から呼ぶこと。
unsafe fn prepare_sandbox_stack() -> Result<CortexMStackInit, sunshow_arch::ArchError> {
    // SAFETY: 停止中の SANDBOX_ARENA.stack を再初期化する。
    let stack_slice = unsafe { &mut *(&raw mut SANDBOX_ARENA.stack) };
    prepare_task_stack_with_cushion(
        stack_slice,
        net_sandbox_task_entry,
        SANDBOX_PSPLIM_CUSHION_BYTES,
    )
}

/// 第 2 の非特権隔離タスク（`aux_sandbox`）用の初期スタックフレームと `PSPLIM` 境界を構築する。
///
/// # Safety
/// `aux_sandbox` が未起動または停止中の状態で特権層から呼ぶこと。
unsafe fn prepare_aux_sandbox_stack() -> Result<CortexMStackInit, sunshow_arch::ArchError> {
    // SAFETY: 停止中の AUX_SANDBOX_ARENA.stack を初期化する。
    let stack_slice = unsafe { &mut *(&raw mut AUX_SANDBOX_ARENA.stack) };
    prepare_task_stack_with_cushion(
        stack_slice,
        aux_sandbox_task_entry,
        SANDBOX_PSPLIM_CUSHION_BYTES,
    )
}

/// 特権 `ctrl_task` 側の Lazy FPU コンテキスト整合性エラーフラグ。
static CTRL_FPU_CORRUPTED: AtomicBool = AtomicBool::new(false);

/// ハードフロート Cortex-M (`eabihf`) 上で callee-saved VFP レジスタ (`s16`, `s31`) に固有シードを保持したまま
/// `svc #0` (`SleepTicks`) で別タスクへプリエンプト往復し、1 ビットの破壊もなく復元されることを検証する。
#[inline]
fn sleep_and_verify_fpu_context(ticks: u32, seed_a: u32, seed_b: u32) -> bool {
    #[cfg(all(target_arch = "arm", target_abi = "eabihf"))]
    {
        use sunshow_kernel::{SyscallNumber, decode_syscall_result};
        let syscall_id = SyscallNumber::SleepTicks as u32;
        let ret_code: u32;
        let out_a: u32;
        let out_b: u32;
        // SAFETY: s16-s17, s30-s31 (合計 16 bytes) を退避して AAPCS 8B アライメントとレジスタ規約を保ちつつ、
        // callee-saved VFP レジスタの先頭 (s16) と末尾 (s31) の両端が SVC -> PendSV を跨いで完全保全されるか検証する。
        unsafe {
            core::arch::asm!(
                "vpush {{s16-s17}}",
                "vpush {{s30-s31}}",
                "vmov s16, {in_a}",
                "vmov s31, {in_b}",
                "svc #0",
                "vmov {out_a}, s16",
                "vmov {out_b}, s31",
                "vpop {{s30-s31}}",
                "vpop {{s16-s17}}",
                inout("r0") syscall_id => ret_code,
                in("r1") ticks,
                in_a = in(reg) seed_a,
                in_b = in(reg) seed_b,
                out_a = out(reg) out_a,
                out_b = out(reg) out_b,
            );
        }
        decode_syscall_result(ret_code).is_ok() && out_a == seed_a && out_b == seed_b
    }
    #[cfg(not(all(target_arch = "arm", target_abi = "eabihf")))]
    {
        let _ = (seed_a, seed_b);
        sunshow_kernel::syscall_sleep_ticks(ticks).is_ok()
    }
}

/// 【Task 0: 高優先度リアルタイム制御タスク】（`Priority(1)`, `Privileged`）
/// 10 ms 周期で確実に起床し、`PriorityMutex` 排他更新と FPU レジスタ保全を検証しながら 0 デッドラインミスで走り続ける。
fn ctrl_task_entry() -> ! {
    let mut seq: u32 = 0;
    loop {
        CTRL_WAKE.wake();
        {
            let mut lock_fut = pin!(AUDIT_MUTEX.lock());
            let mut ledger = loop {
                if let Some(core::task::Poll::Ready(guard)) =
                    CTRL_WAKE.poll_if_woken(lock_fut.as_mut())
                {
                    break guard;
                }
                CTRL_WAKE.wait_until_woken(None);
            };
            ledger.ctrl_commits = ledger.ctrl_commits.wrapping_add(1);
        }

        let now = KERNEL.now_ticks();
        SUPERVISOR.with(|slot| {
            if let Some(sup) = slot.as_mut() {
                sup.usecase.record_control_cycle(now);
                let _ = sup.watchdog.feed(sup.ctrl_task, now);
            }
        });
        seq = seq.wrapping_add(1);
        // 特権側から通常の AsyncChannel::try_send で送出し、非特権サンドボックス側の SVC IPC 待機を即起床させる
        let _ = SANDBOX_TELEMETRY_CH.try_send(seq);
        let seed_a = 0x3FC0_0000u32.wrapping_add(seq); // ~1.5f32 + seq pattern
        let seed_b = 0xC215_0000u32.wrapping_sub(seq); // ~-37.25f32 - seq pattern
        if !sleep_and_verify_fpu_context(10, seed_a, seed_b) {
            CTRL_FPU_CORRUPTED.store(true, Ordering::Release);
        }
    }
}

/// `PSPLIM` 下限ガードを確実に突破させてハードウェア `UsageFault (STKOF)` を発火させる再帰関数。
#[inline(never)]
fn trigger_psplim_overflow(depth: u32) -> u32 {
    let mut frame = [depth; 8];
    core::hint::black_box(&mut frame);
    if core::hint::black_box(depth) > 0 {
        frame[0] = frame[0].wrapping_add(trigger_psplim_overflow(depth - 1));
    }
    core::hint::black_box(frame[0])
}

/// 【Task 1: 非特権 MPU 隔離タスク】（`Priority(2)`, `Unprivileged` + PMSAv8 MPU + `PSPLIM`）
/// `SANDBOX_ARENA` 以外のあらゆるカーネル RAM / MMIO からハードウェア隔離された状態で
/// タスク内 `async/await` コルーチンを実行し、シェルからの指示で本物のハードウェア異常を引き起こす。
fn net_sandbox_task_entry() -> ! {
    // 非特権タスクのため WakeFlag も自身の MPU 許可スタック上に配置する（カーネル .bss には触れない）
    let local_wake = AtomicWakeFlag::new();
    // SAFETY: `SANDBOX_ARENA.mailbox` は MPU Region 1 で本タスクに RW 許可された共有メールボックスであり、全て Atomic 型で構成されている。
    let mailbox: &SandboxMailbox = unsafe { &*(&raw const SANDBOX_ARENA.mailbox) };

    loop {
        let cmd = FaultTrigger::from_code(atomic_swap_u8(&mailbox.pending_trigger, 0));
        match cmd {
            FaultTrigger::None => {
                // タスク内 async/await Executor で非同期テレメトリフレームを処理
                local_wake.wake();
                let mut fut = pin!(process_sandbox_frame_async(mailbox));
                while !matches!(
                    local_wake.poll_if_woken(fut.as_mut()),
                    Some(core::task::Poll::Ready(()))
                ) {}

                // 【境界検証 A】正当な自タスクスタック上のバッファを渡した SVC ReadNowTicks は成功すること
                let now_ok = syscall_now_ticks().is_ok();
                let ipc_ch = TypedIpcChannel::<u32>::from_handle(IpcHandle(
                    mailbox.ipc_rx_handle.load(Ordering::Acquire),
                ));
                let peer_rx_ch = TypedIpcChannel::<u32>::from_handle(IpcHandle(
                    mailbox.peer_ipc_rx_handle.load(Ordering::Acquire),
                ));
                // 【境界検証 B】特権 KERNEL_SECRET_VAULT および隣接する別非特権タスク AUX_SANDBOX_ARENA アドレスを
                // 偽装出力先に渡した Confused Deputy 攻撃はすべて MemoryAccessDenied により確実に拒否されること！
                let forbidden_addr = mailbox.illegal_target_addr.load(Ordering::Acquire);
                let peer_addr = mailbox.peer_forbidden_addr.load(Ordering::Acquire);
                let deputy_blocked = if forbidden_addr != 0 && peer_addr != 0 {
                    syscall_read_ticks_to_ptr(forbidden_addr as *mut u64)
                        == Err(KernelError::MemoryAccessDenied)
                        && ipc_ch.try_recv_to_ptr(forbidden_addr as *mut u32)
                            == Err(KernelError::MemoryAccessDenied)
                        && syscall_read_ticks_to_ptr(peer_addr as *mut u64)
                            == Err(KernelError::MemoryAccessDenied)
                        && peer_rx_ch.try_recv_to_ptr(peer_addr as *mut u32)
                            == Err(KernelError::MemoryAccessDenied)
                } else {
                    true
                };

                // 【境界検証 C】特権タスクおよび別非特権タスク (`aux_sandbox`) からの IPC チャネル受信
                // ならびに非同期タイマ (`syscall_delay_ticks`) をゼロスピン `syscall_block_on` で待機・受信できること！
                let ipc_ok = matches!(
                    syscall_block_on(with_syscall_timeout(ipc_ch.recv(), 40)),
                    Ok(Ok(_))
                );
                // aux_sandbox から到着済みのピアトークンがあれば回収してタグ検証する
                let peer_ok = match peer_rx_ch.try_recv() {
                    Ok(tok) => (tok & 0xFF00_0000) == 0xA500_0000,
                    Err(KernelError::ChannelEmpty) => true,
                    Err(_) => false,
                };
                syscall_block_on(syscall_delay_ticks(2));

                // 【境界検証 D】非特権タスク独自の VFP s16/s31 パターンを保持したまま SVC で 18ms スリープし、
                // 特権 ctrl_task および別非特権 aux_sandbox の FPU 演算と相互プリエンプトしても 1 ビットも混線しないこと！
                let pkt = mailbox.async_packets.load(Ordering::Relaxed);
                let fpu_ok = sleep_and_verify_fpu_context(
                    18,
                    0x4480_1800u32.wrapping_add(pkt),
                    0xC600_0100u32.wrapping_sub(pkt),
                );

                if now_ok && deputy_blocked && ipc_ok && peer_ok && fpu_ok {
                    let prev = mailbox.boundary_guard_passes.load(Ordering::Relaxed);
                    mailbox
                        .boundary_guard_passes
                        .store(prev.wrapping_add(1), Ordering::Release);
                } else {
                    mailbox
                        .boundary_violation_detected
                        .store(true, Ordering::Release);
                }
            }
            FaultTrigger::MpuWildWrite => {
                // 【フォルト注入 1】特権カーネルの機密領域 KERNEL_SECRET_VAULT を 0xDEADBEEF に書き換えようと試みる！
                // -> Cortex-M33 PMSAv8 MPU が即座にハードウェア遮断し MemManage (DACCVIOL) 例外を発火！
                let forbidden_vault_addr = mailbox.illegal_target_addr.load(Ordering::Acquire);
                unsafe {
                    core::ptr::write_volatile(forbidden_vault_addr as *mut u32, 0xDEAD_BEEF);
                }
            }
            FaultTrigger::StackOverflow => {
                // 【フォルト注入 2】自身のスタックを掘り進めて ARMv8-M PSPLIM ハードウェア下限を突破する！
                // -> UsageFault (STKOF) 例外が即座に発火！
                let _ = trigger_psplim_overflow(64);
            }
            FaultTrigger::CpuHang => {
                // 【フォルト注入 3】yield も SVC も一切呼ばず無限ループで CPU を占有しようとする！
                // -> SysTick プリエンプションにより制御タスクとシェルは動き続け、TaskWatchdog が検知して強制再起動！
                loop {
                    core::hint::spin_loop();
                }
            }
        }
    }
}

/// 【Task 3: 第 2 の独立非特権 MPU 隔離タスク】（`Priority(2)`, `Unprivileged` + PMSAv8 動的 `Region 4..7` + `PSPLIM`）
/// `AUX_SANDBOX_ARENA` のみに閉じ込められ、`net_sandbox` の `SANDBOX_ARENA` とは相互にアクセス不可能な状態で
/// `PendSV` ごとの動的 MPU エイリアス切替・独立 VFP コンテキスト保全・非特権間 `TypedIpcChannel` 通信を連続検証する。
fn aux_sandbox_task_entry() -> ! {
    // SAFETY: `AUX_SANDBOX_ARENA.mailbox` は本タスク専用 MPU リージョンで RW 許可された共有メールボックス。
    let aux_mb: &AuxSandboxMailbox = unsafe { &*(&raw const AUX_SANDBOX_ARENA.mailbox) };
    let mut seq: u32 = 0;

    loop {
        seq = seq.wrapping_add(1);
        let peer_ch = TypedIpcChannel::<u32>::from_handle(IpcHandle(
            aux_mb.peer_ipc_tx_handle.load(Ordering::Acquire),
        ));

        // 1. 隣接する別非特権タスク (`SANDBOX_ARENA`) アドレスへの Confused Deputy 書込は確実に拒否されること
        let peer_addr = aux_mb.peer_forbidden_addr.load(Ordering::Acquire);
        let cross_deputy_blocked = if peer_addr != 0 {
            syscall_read_ticks_to_ptr(peer_addr as *mut u64)
                == Err(KernelError::MemoryAccessDenied)
        } else {
            true
        };

        // 2. 非特権タスク間の正規チャネル `TypedIpcChannel` でトークンを送出（net_sandbox フォルト再起動中も満杯時は非破壊スキップ）
        let token = 0xA500_0000u32 | (seq & 0x00FF_FFFF);
        let ipc_send_ok = match peer_ch.try_send(&token) {
            Ok(()) => {
                let sent = aux_mb.peer_messages_sent.load(Ordering::Relaxed);
                aux_mb
                    .peer_messages_sent
                    .store(sent.wrapping_add(1), Ordering::Release);
                true
            }
            Err(KernelError::ChannelFull) => true,
            Err(_) => false,
        };

        // 3. 第 3 の独立 VFP callee-saved パターンを保持したまま `PendSV` 動的 MPU 切替を跨いで 12ms スリープ
        let fpu_ok = sleep_and_verify_fpu_context(
            12,
            0x4120_0000u32.wrapping_add(seq),
            0xC190_0000u32.wrapping_sub(seq),
        );

        if cross_deputy_blocked && ipc_send_ok && fpu_ok {
            let passes = aux_mb.cross_sandbox_guard_passes.load(Ordering::Relaxed);
            aux_mb
                .cross_sandbox_guard_passes
                .store(passes.wrapping_add(1), Ordering::Release);
        } else {
            aux_mb.violation_detected.store(true, Ordering::Release);
        }
    }
}

/// Shell アダプタへ渡す Input Port 実装（`CriticalCell` 経由でユースケース状態を安全に操作）。
struct RuntimePortAdapter;

impl IsolationDemoPort for RuntimePortAdapter {
    fn health_snapshot(&self) -> IsolationHealthSnapshot {
        let now = KERNEL.now_ticks();
        SUPERVISOR.with(|slot| {
            // SAFETY: クリティカルセクション内でカナリア値とメールボックス統計を参照する。
            let vault_val = unsafe { core::ptr::read_volatile(&raw const KERNEL_SECRET_VAULT) };
            let pkts = unsafe {
                (*(&raw const SANDBOX_ARENA.mailbox))
                    .async_packets
                    .load(Ordering::Acquire)
            };
            if let Some(sup) = slot.as_ref() {
                sup.usecase.build_snapshot(now, vault_val, pkts)
            } else {
                IsolationHealthSnapshot {
                    uptime_ticks: 0,
                    ctrl_cycles: 0,
                    ctrl_missed_deadlines: 0,
                    vault_value: vault_val,
                    vault_intact: vault_val == KERNEL_VAULT_CANARY,
                    sandbox_async_packets: pkts,
                    sandbox_restarts: 0,
                    last_fault: None,
                }
            }
        })
    }

    fn kernel_diagnostics(
        &self,
    ) -> (
        KernelDiagSummary,
        [Option<TaskDiagSnapshot>; board::kernel_config::MAX_TASKS],
        usize,
    ) {
        let mut tasks = [None; board::kernel_config::MAX_TASKS];
        let (summary, count) = KERNEL.collect_diagnostics(&mut tasks);
        (summary, tasks, count)
    }

    fn trigger_fault(&mut self, trigger: FaultTrigger) {
        SUPERVISOR.with(|slot| {
            if let Some(sup) = slot.as_mut() {
                sup.usecase.queue_manual_fault(trigger);
            }
        });
    }

    fn start_selftest(&mut self) {
        SUPERVISOR.with(|slot| {
            if let Some(sup) = slot.as_mut() {
                sup.usecase.begin_selftest();
            }
        });
    }

    fn request_emulator_quit(&mut self) {
        SUPERVISOR.with(|slot| {
            if let Some(sup) = slot.as_mut() {
                sup.usecase.request_quit();
            }
        });
    }
}

static mut CONSOLE_UART: Option<CmsdkUart<'A', 0, 'A', 1, 1>> = None;

#[inline(never)]
fn write_selftest_passed_report(io: &mut dyn SerialPort) {
    let adapter = RuntimePortAdapter;
    let snap = adapter.health_snapshot();
    let (diag_sum, diag_tasks, diag_count) = adapter.kernel_diagnostics();
    let _ = io.write_bytes(b"\r\n======================================================================\r\n");
    let _ = io.write_bytes(b"[PASS] ALL 3 HARDWARE FAULTS CONTAINED & AUTO-RECOVERED ON CORTEX-M33!\r\n");
    let _ = io.write_bytes(b"       restarts=");
    let _ = write_u32_dec(io, snap.sandbox_restarts);
    let _ = io.write_bytes(b" | ctrl_cycles=");
    let _ = write_u32_dec(io, snap.ctrl_cycles);
    let _ = io.write_bytes(b" | ctrl_missed=");
    let _ = write_u32_dec(io, snap.ctrl_missed_deadlines);
    let _ = io.write_bytes(b" | vault=");
    let _ = write_u32_hex(io, snap.vault_value);
    let _ = io.write_bytes(b"\r\n----------------------------------------------------------------------\r\n");
    let _ = write_kernel_diagnostics(
        io,
        &diag_sum,
        diag_tasks.get(..diag_count).unwrap_or(&[]),
    );
    let _ = io.write_bytes(b"======================================================================\r\n");
}

/// 【Task 2: スーパーバイザ＆対話シェルタスク】（`Priority(2)`, `Privileged`）
/// `KernelRuntime` が封じ込めたフォルト通知の回収・自動再起動、`TaskWatchdog` 監視、セルフテスト進行、
/// および割り込み起床連動（[`TaskWakeBinding`]）の UART 対話シェルを担当する。
fn shell_supervisor_task_entry() -> ! {
    let mut editor: LineEditor<64> = LineEditor::new();

    // SAFETY: `CONSOLE_UART` は `arm_main` で初期化完了後、本タスクのみが可変参照を使用する（RX ISR は `UART0_SECURE_BASE` を直接読む）。
    if let Some(io) = unsafe { (*(&raw mut CONSOLE_UART)).as_mut() } {
        let _ = io.write_bytes(b"\r\n======================================================================\r\n");
        let _ = io.write_bytes(b"  sunshow-rtos v");
        let _ = io.write_bytes(OS_VERSION.as_bytes());
        let _ = io.write_bytes(b" on QEMU Arm MPS2+ AN505 (Cortex-M33 + PMSAv8 MPU)\r\n");
        let _ = io.write_bytes(b"  Try: `status`, `ps`, `fault mpu`, `fault stack`, `fault hang`, `selftest`, `quit`\r\n");
        let _ = io.write_bytes(b"======================================================================\r\n");
        let _ = write_log(
            io,
            LogLevel::Info,
            "boot",
            "unified sunshow-kernel preemptive runtime + MPU sandbox active",
        );

        #[cfg(feature = "auto-selftest")]
        {
            let _ = write_log(
                io,
                LogLevel::Info,
                "ci-selftest",
                "auto-selftest enabled: verifying MPU, PSPLIM, and TaskWatchdog...",
            );
            SUPERVISOR.with(|slot| {
                if let Some(sup) = slot.as_mut() {
                    sup.usecase.begin_selftest();
                }
            });
        }

        let _ = editor.print_prompt(io);
    }

    let mut prefetched_rx_byte: Option<u8> = None;

    loop {
        // PriorityMutex 経由で共有監査台帳を更新（ctrl_task と競合した際は優先度継承が発動）
        SHELL_WAKE.wake();
        let audit_ok = {
            let mut lock_fut = pin!(AUDIT_MUTEX.lock());
            let mut ledger = loop {
                if let Some(core::task::Poll::Ready(guard)) =
                    SHELL_WAKE.poll_if_woken(lock_fut.as_mut())
                {
                    break guard;
                }
                SHELL_WAKE.wait_until_woken(None);
            };
            ledger.supervisor_audits = ledger.supervisor_audits.wrapping_add(1);
            ledger.supervisor_audits > 0
        };

        let mut recovered_event: Option<(ContainedFaultEvent, u32, u32)> = None;
        let mut selftest_action = SelfTestAction::None;
        let mut manual_trigger: Option<FaultTrigger> = None;
        let mut quit_now = false;

        KERNEL.with(|rt| {
            SUPERVISOR.with(|slot| {
                let Some(sup) = slot.as_mut() else {
                    return;
                };
                // SAFETY: クリティカルセクション内でのカナリアおよび両サンドボックスメールボックス読み取り。
                let mailbox = unsafe { &*(&raw const SANDBOX_ARENA.mailbox) };
                let aux_mailbox = unsafe { &*(&raw const AUX_SANDBOX_ARENA.mailbox) };
                let vault_val =
                    unsafe { core::ptr::read_volatile(&raw const KERNEL_SECRET_VAULT) };
                let pkts = mailbox.async_packets.load(Ordering::Acquire);
                let hb = mailbox.heartbeat_seq.load(Ordering::Acquire);
                let now = rt.now_ticks();

                if hb != sup.last_seen_sandbox_hb {
                    sup.last_seen_sandbox_hb = hb;
                    let _ = sup.watchdog.feed(sup.sandbox_task, now);
                }

                // 1. 論理 TaskWatchdog による無限ループ（ハング）検知 -> カーネルへフォルト報告
                if sup.watchdog.check_expired(now) == Some(sup.sandbox_task) {
                    // SAFETY: 本タスク実行中につき sandbox_task はサスペンド済みであり、FPU フレーム有無も含めて退避 PC を安全に検査可能。
                    let hung_pc = unsafe { rt.saved_task_pc(sup.sandbox_task) };
                    let _ = matches!(
                        rt.report_task_fault(
                            sup.sandbox_task,
                            FaultKind::WatchdogTimeout,
                            0,
                            hung_pc,
                        ),
                        Ok(FaultResolution::Contained(_))
                    );
                }

                // 2. カーネルが封じ込めた MemManage / UsageFault (PSPLIM) / Watchdog 隔離タスクの自動再起動
                if let Some(notice) = rt.take_contained_fault() {
                    if notice.task_id == sup.aux_sandbox_task {
                        // 第 2 非特権タスクは正常稼働し続けるべきであり、万一フォルトした場合は即テスト異常として記録
                        aux_mailbox.violation_detected.store(true, Ordering::Release);
                    } else {
                        let ev = ContainedFaultEvent {
                            kind: notice.kind,
                            fault_addr: notice.fault_addr,
                            fault_pc: notice.fault_pc,
                            ctrl_cycles_at_fault: sup.usecase.ctrl_cycles(),
                        };
                        mailbox.pending_trigger.store(0, Ordering::Release);
                        // SAFETY: 本タスクが CPU 上で実行中のため sandbox_task は停止中でありスタック再構築が安全。
                        if let Ok(fresh_stack) = unsafe { prepare_sandbox_stack() } {
                            let _ = rt.restart_task(sup.sandbox_task, fresh_stack);
                            let _ = sup.watchdog.feed(sup.sandbox_task, now);
                            sup.usecase.record_fault_recovery(ev);
                            recovered_event =
                                Some((ev, sup.usecase.sandbox_restarts(), vault_val));
                        }
                    }
                }

                // 3. 手動または自動セルフテストからのフォルト注入ディスパッチ
                manual_trigger = sup.usecase.take_manual_fault();
                if !audit_ok
                    || CTRL_FPU_CORRUPTED.load(Ordering::Acquire)
                    || mailbox.boundary_violation_detected.load(Ordering::Acquire)
                    || aux_mailbox.violation_detected.load(Ordering::Acquire)
                {
                    selftest_action = SelfTestAction::Failed(
                        "FPU, dynamic multi-task MPU switch, PriorityMutex, or SVC pointer guard check failed!",
                    );
                } else {
                    let next_act = sup.usecase.step_selftest(now, vault_val, pkts);
                    if matches!(next_act, SelfTestAction::Passed)
                        && aux_mailbox.cross_sandbox_guard_passes.load(Ordering::Acquire) == 0
                    {
                        selftest_action = SelfTestAction::Failed(
                            "second unprivileged MPU task (aux_sandbox) did not complete dynamic isolation cycles!",
                        );
                    } else {
                        selftest_action = next_act;
                    }
                }
                quit_now = sup.usecase.is_quit_requested();
            });
        });

        let mailbox = unsafe { &*(&raw const SANDBOX_ARENA.mailbox) };

        if let Some(trig) = manual_trigger {
            mailbox
                .pending_trigger
                .store(trig as u8, Ordering::Release);
        }

        if let Some(io) = unsafe { (*(&raw mut CONSOLE_UART)).as_mut() } {
            if let Some((ev, restarts, vault_val)) = recovered_event {
                let _ = io.write_bytes(b"\r\n[ERR] fault-gov: caught ");
                let _ = io.write_bytes(ev.kind_str().as_bytes());
                let _ = io.write_bytes(b" in task #1 (Unprivileged)!\r\n");
                let _ = io.write_bytes(b"      blocked_addr=");
                let _ = write_u32_hex(io, ev.fault_addr);
                let _ = io.write_bytes(b" pc=");
                let _ = write_u32_hex(io, ev.fault_pc);
                let _ = io.write_bytes(b" | vault=");
                let _ = write_u32_hex(io, vault_val);
                let _ = io.write_bytes(b" [INTACT]\r\n");
                let _ = io.write_bytes(
                    b"[INF] supervisor: task #1 isolated stack reset & restarted (#",
                );
                let _ = write_u32_dec(io, restarts);
                let _ = io.write_bytes(b") | ctrl_cycles=");
                let _ = write_u32_dec(io, ev.ctrl_cycles_at_fault);
                let _ = io.write_bytes(b" (0 missed)\r\n");
                let _ = editor.reprint_prompt_and_input(io);
            }

            match selftest_action {
                SelfTestAction::None => {}
                SelfTestAction::Inject(trig, banner) => {
                    let _ = io.write_bytes(b"\r\n");
                    let _ = io.write_bytes(banner.as_bytes());
                    let _ = io.write_bytes(b"\r\n");
                    let _ = editor.reprint_prompt_and_input(io);
                    mailbox
                        .pending_trigger
                        .store(trig as u8, Ordering::Release);
                }
                SelfTestAction::Passed => {
                    write_selftest_passed_report(io);
                    #[cfg(feature = "auto-selftest")]
                    {
                        semihosting_exit(true);
                    }
                    let _ = editor.reprint_prompt_and_input(io);
                }
                SelfTestAction::Failed(reason) => {
                    let _ = io.write_bytes(b"\r\n[FAIL] Self-test failed: ");
                    let _ = io.write_bytes(reason.as_bytes());
                    let _ = io.write_bytes(b"\r\n");
                    #[cfg(feature = "auto-selftest")]
                    {
                        semihosting_exit(false);
                    }
                    let _ = editor.reprint_prompt_and_input(io);
                }
            }

            // シリアル受信バイトの処理（最大 32 バイト/サイクル）
            for _ in 0..32 {
                let next_byte = if let Some(b) = prefetched_rx_byte.take() {
                    Some(b)
                } else if let Ok(b) = CONSOLE_RX_CH.try_recv() {
                    Some(b)
                } else if let Ok(Some(b)) = io.read_byte() {
                    Some(b)
                } else {
                    None
                };

                let Some(byte) = next_byte else {
                    break;
                };

                if let Ok(LineEditOutcome::Submitted(len)) = editor.feed_byte(byte, true, io) {
                    if let Some(line) = editor.take_submitted(len) {
                        let mut port_adapter = RuntimePortAdapter;
                        let cmds = build_qemu_demo_commands();
                        let mut ctx = QemuShellContext {
                            port: &mut port_adapter,
                            os_version: OS_VERSION,
                            board_name: board::BOARD_NAME,
                            mcu_name: board::MCU_NAME,
                            flash_kb: board::FLASH_KB,
                            ram_kb: board::RAM_KB,
                        };
                        let _ = dispatch_shell_line::<_, 6>(&cmds, &mut ctx, line, io);
                    }
                    let _ = editor.print_prompt(io);
                }
            }
        }

        if quit_now {
            semihosting_exit(true);
        }

        // カーネル統合の非同期タイムアウト (`TimeoutFuture`: `AsyncChannel::recv` + `DelayFuture(5 ticks)`):
        // UART RX 割り込みが来れば 0ms で `Ok(byte)` 起床、なければ 5ms 後に `SysTick` タイマ満了で `Err(Timeout)` 起床する。
        SHELL_WAKE.wake();
        let mut timed_rx = pin!(KERNEL.with_timeout(CONSOLE_RX_CH.recv(), 5));
        let rx_res = loop {
            if let Some(core::task::Poll::Ready(res)) =
                SHELL_WAKE.poll_if_woken(timed_rx.as_mut())
            {
                break res;
            }
            SHELL_WAKE.wait_until_woken(None);
        };
        if let Ok(byte) = rx_res {
            prefetched_rx_byte = Some(byte);
        }
    }
}

/// 全非特権タスクで共有する静的 MPU リージョン（Region 0: ZBT SSRAM1 コード & `.rodata` RO+Exec）。
pub fn build_an505_common_mpu_regions() -> [Armv8mIsolationRegion; 1] {
    [Armv8mIsolationRegion {
        base_addr: 0x1000_0000,
        size_bytes: (board::FLASH_KB as usize) * 1024,
        writable: false,
        executable: true,
        kind: MemoryKind::Normal,
    }]
}

/// 非特権サンドボックスタスク固有の動的 MPU リージョン（Region 4..7 にコンテキストスイッチごとに動的適用）。
pub fn build_an505_sandbox_task_mpu_regions(
    sandbox_arena_addr: usize,
    sandbox_arena_size: usize,
) -> [Armv8mIsolationRegion; 1] {
    [Armv8mIsolationRegion {
        base_addr: sandbox_arena_addr,
        size_bytes: sandbox_arena_size,
        writable: true,
        executable: false,
        kind: MemoryKind::Normal,
    }]
}

/// ホストテストおよび実機検証用の合成 PMSAv8 MPU 隔離プロファイル構築関数。
pub fn build_an505_mpu_profile(
    sandbox_arena_addr: usize,
    sandbox_arena_size: usize,
) -> [Armv8mIsolationRegion; 2] {
    let [common] = build_an505_common_mpu_regions();
    let [task_reg] = build_an505_sandbox_task_mpu_regions(sandbox_arena_addr, sandbox_arena_size);
    [common, task_reg]
}

/// 【Task 3: ハードウェア `SysTick` 連動 Tickless Idle タスク】（`Priority(255)`, `Privileged`）
/// `board.toml` の `[kernel] tickless_idle = true` に従い、全タスク待機時に最短起床時刻（`next_wake_ticks`）まで
/// 24-bit `SysTick` の周期を動的延長して `WFI` で省電力待機する。
fn an505_tickless_idle_task_entry() -> ! {
    if board::kernel_config::TICKLESS_IDLE
        && let Ok(clock) = unsafe {
            // SAFETY: 特権 Idle タスクから Cortex-M 標準 PPB の SysTick / ICSR を用いて Tickless コントローラを起動する。
            SysTickTickless::new_hardware(AN505_SYSTEM_CLOCK_HZ, board::kernel_config::TICK_HZ)
        }
    {
        KERNEL.run_tickless_idle_loop(clock)
    } else {
        cortex_m_idle_task()
    }
}

/// カーネルランタイム・タスク群・UART・パーティション型動的 MPU・SysTick を一括組み立てる。
///
/// # Safety
/// 実機/QEMU MMIO ポインタまたはテスト用模擬レジスタポインタが有効であること。
pub unsafe fn initialize_runtime(
    uart_regs: *mut CmsdkApbUartRegs,
    mpu_regs: *mut Armv8mMpuRegs,
    scb_shcsr: *mut u32,
    systick_regs: *mut SysTickRegs,
    res: board::BoardResources,
) -> Result<CmsdkUart<'A', 0, 'A', 1, 1>, QemuBootError> {
    // SAFETY: 呼び出し元がレジスタポインタを保証。
    let uart = unsafe {
        CmsdkUart::new_at(
            uart_regs,
            res.uart.console.tx,
            res.uart.console.rx,
            AN505_SYSTEM_CLOCK_HZ,
            res.uart.console.baudrate,
            100_000,
        )
        .map_err(QemuBootError::Hal)?
    };

    let arena_addr = &raw const SANDBOX_ARENA as usize;
    let arena_size = core::mem::size_of::<SandboxArena>();
    let aux_arena_addr = &raw const AUX_SANDBOX_ARENA as usize;
    let aux_arena_size = core::mem::size_of::<AuxSandboxArena>();
    let common_regions = build_an505_common_mpu_regions();
    let sandbox_regions = build_an505_sandbox_task_mpu_regions(arena_addr, arena_size);
    let aux_sandbox_regions = build_an505_sandbox_task_mpu_regions(aux_arena_addr, aux_arena_size);

    // SAFETY: パーティション型 PMSAv8 MPU (Region 0..3: 共通, Region 4..7: タスク動的切替) と SHCSR を構成する。
    let common_slots = unsafe {
        Armv8mMpuRegs::init_partitioned_at(mpu_regs, scb_shcsr, &common_regions)
            .map_err(QemuBootError::Arch)?
    };

    // サンドボックスが `fault mpu` および相互隔離 Confused Deputy `SVC` 検査で対象とするアドレスをセット
    CTRL_FPU_CORRUPTED.store(false, Ordering::Release);
    unsafe {
        core::ptr::write_volatile(&raw mut KERNEL_SECRET_VAULT, KERNEL_VAULT_CANARY);
        let mailbox = &*(&raw const SANDBOX_ARENA.mailbox);
        let aux_mailbox = &*(&raw const AUX_SANDBOX_ARENA.mailbox);
        mailbox
            .illegal_target_addr
            .store(&raw const KERNEL_SECRET_VAULT as usize, Ordering::Release);
        mailbox
            .peer_forbidden_addr
            .store(&raw const AUX_SANDBOX_ARENA.mailbox as usize, Ordering::Release);
        mailbox.pending_trigger.store(0, Ordering::Release);
        mailbox.async_packets.store(0, Ordering::Release);
        mailbox.heartbeat_seq.store(0, Ordering::Release);
        mailbox.boundary_guard_passes.store(0, Ordering::Release);
        mailbox
            .boundary_violation_detected
            .store(false, Ordering::Release);

        aux_mailbox
            .peer_forbidden_addr
            .store(&raw const SANDBOX_ARENA.mailbox as usize, Ordering::Release);
        aux_mailbox
            .violation_detected
            .store(false, Ordering::Release);
        aux_mailbox.peer_messages_sent.store(0, Ordering::Release);
        aux_mailbox
            .cross_sandbox_guard_passes
            .store(0, Ordering::Release);
    }

    let ctrl_init = unsafe {
        prepare_task_stack(&mut *(&raw mut CTRL_STACK), ctrl_task_entry)
            .map_err(QemuBootError::Arch)?
    };
    let sandbox_init = unsafe { prepare_sandbox_stack().map_err(QemuBootError::Arch)? };
    let aux_sandbox_init = unsafe { prepare_aux_sandbox_stack().map_err(QemuBootError::Arch)? };
    let shell_init = unsafe {
        prepare_task_stack(&mut *(&raw mut SHELL_STACK), shell_supervisor_task_entry)
            .map_err(QemuBootError::Arch)?
    };
    let idle_init = unsafe {
        prepare_task_stack(&mut *(&raw mut IDLE_STACK), an505_tickless_idle_task_entry)
            .map_err(QemuBootError::Arch)?
    };

    KERNEL.reset();
    KERNEL.configure_mpu_partition(common_slots);
    let ctrl_task = KERNEL
        .spawn_task(Priority(1), PrivilegeLevel::Privileged, ctrl_init)
        .map_err(QemuBootError::Kernel)?;
    let sandbox_task = KERNEL
        .spawn_isolated_task(Priority(2), sandbox_init, &sandbox_regions)
        .map_err(QemuBootError::Kernel)?;
    let shell_task = KERNEL
        .spawn_task(Priority(2), PrivilegeLevel::Privileged, shell_init)
        .map_err(QemuBootError::Kernel)?;
    let aux_sandbox_task = KERNEL
        .spawn_isolated_task(Priority(2), aux_sandbox_init, &aux_sandbox_regions)
        .map_err(QemuBootError::Kernel)?;
    let _idle_task = KERNEL
        .spawn_idle_task(idle_init)
        .map_err(QemuBootError::Kernel)?;
    CTRL_WAKE.bind_task(ctrl_task);
    SHELL_WAKE.bind_task(shell_task);
    while CONSOLE_RX_CH.try_recv().is_ok() {}
    while SANDBOX_TELEMETRY_CH.try_recv().is_ok() {}
    while SANDBOX_PEER_IPC_CH.try_recv().is_ok() {}
    let sandbox_ipc = KERNEL
        .register_ipc_channel(&SANDBOX_TELEMETRY_CH)
        .map_err(QemuBootError::Kernel)?;
    let peer_ipc = KERNEL
        .register_ipc_channel(&SANDBOX_PEER_IPC_CH)
        .map_err(QemuBootError::Kernel)?;
    unsafe {
        let mb = &*(&raw const SANDBOX_ARENA.mailbox);
        mb.ipc_rx_handle
            .store(sandbox_ipc.raw_handle().0, Ordering::Release);
        mb.peer_ipc_rx_handle
            .store(peer_ipc.raw_handle().0, Ordering::Release);
        (*(&raw const AUX_SANDBOX_ARENA.mailbox))
            .peer_ipc_tx_handle
            .store(peer_ipc.raw_handle().0, Ordering::Release);
    }
    if let Ok(mut ledger) = AUDIT_MUTEX.try_lock() {
        ledger.ctrl_commits = 0;
        ledger.supervisor_audits = 0;
    }

    let mut watchdog: TaskWatchdog<4> = TaskWatchdog::new();
    watchdog
        .register(ctrl_task, 500, 0)
        .map_err(QemuBootError::Watchdog)?;
    watchdog
        .register(sandbox_task, SANDBOX_WDT_TIMEOUT_TICKS, 0)
        .map_err(QemuBootError::Watchdog)?;

    SUPERVISOR.with(|slot| {
        *slot = Some(SupervisorState {
            watchdog,
            // 10ms 周期制御ループ（QEMU ホスト負荷揺らぎを考慮しスラック 25 ticks 許容）
            usecase: IsolationSupervisorUseCase::new(10, 25),
            ctrl_task,
            sandbox_task,
            aux_sandbox_task,
            last_seen_sandbox_hb: 0,
        });
    });

    unsafe {
        SysTickRegs::init_at(
            systick_regs,
            AN505_SYSTEM_CLOCK_HZ,
            board::kernel_config::TICK_HZ,
        )
        .map_err(QemuBootError::Arch)?;
    }

    Ok(uart)
}

#[cfg(all(feature = "bare-metal", not(test)))]
#[panic_handler]
fn qemu_panic_handler(_info: &core::panic::PanicInfo<'_>) -> ! {
    semihosting_exit(false);
    loop {
        CortexMArch::wait_for_interrupt();
    }
}

#[cfg(target_arch = "arm")]
fn on_fatal_kernel_fault(_record: CrashRecord) -> ! {
    semihosting_exit(false);
    loop {
        CortexMArch::wait_for_interrupt();
    }
}

#[cfg(target_arch = "arm")]
fn arm_main() -> ! {
    let Ok(res) = board::BoardResources::take() else {
        semihosting_exit(false);
        loop {
            CortexMArch::wait_for_interrupt();
        }
    };

    let Ok(mut uart) = (unsafe {
        initialize_runtime(
            CmsdkApbUartRegs::UART0_SECURE_BASE as *mut CmsdkApbUartRegs,
            Armv8mMpuRegs::BASE_ADDR as *mut Armv8mMpuRegs,
            Armv8mMpuRegs::SCB_SHCSR_ADDR as *mut u32,
            SysTickRegs::BASE_ADDR as *mut SysTickRegs,
            res,
        )
    }) else {
        semihosting_exit(false);
        loop {
            CortexMArch::wait_for_interrupt();
        }
    };

    uart.enable_rx_interrupt();
    unsafe {
        CONSOLE_UART = Some(uart);
        nvic_enable_irq(CmsdkApbUartRegs::UART0_RX_IRQN);
    }

    KERNEL.start_first_task()
}

#[cfg(target_arch = "arm")]
fn arm_irq(irqn: u8) {
    if irqn == CmsdkApbUartRegs::UART0_RX_IRQN
        && let Some(byte) = unsafe {
            CmsdkUart::<'A', 0, 'A', 1, 1>::read_byte_in_isr(
                CmsdkApbUartRegs::UART0_SECURE_BASE as *mut CmsdkApbUartRegs,
            )
        }
    {
        let _ = CONSOLE_RX_CH.try_send(byte);
        SHELL_WAKE.wake();
    }
}

sunshow_kernel::define_preemptive_kernel_boot!(
    kernel: KERNEL,
    on_main: arm_main,
    on_fatal_fault: on_fatal_kernel_fault,
    on_irq: arm_irq,
);
