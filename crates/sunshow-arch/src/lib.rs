#![no_std]
#![cfg_attr(target_arch = "avr", feature(asm_experimental_arch))]
//! `sunshow-arch`: CPU アーキテクチャ依存操作の抽象化レイヤ。
//!
//! ARM Cortex-M（ARMv6-M / v7E-M / v8-M）、ホスト PC テスト環境、および将来の
//! RISC-V / AVR 等の複数アーキテクチャを共通の [`Arch`] トレイト境界で分離する。

#[cfg(any(test, feature = "std-test"))]
extern crate std;

#[cfg(feature = "cortex-m")]
pub mod armv8m_mpu;
#[cfg(feature = "avr")]
pub mod avr;
#[cfg(feature = "cortex-m")]
pub mod cortex_m;

#[cfg(feature = "avr")]
pub use avr::AvrArch;

#[cfg(not(target_has_atomic = "8"))]
use core::cell::UnsafeCell;
#[cfg(not(target_arch = "avr"))]
use core::sync::atomic::{AtomicBool, AtomicU8};
#[cfg(all(target_has_atomic = "ptr", not(any(test, feature = "std-test"))))]
use core::sync::atomic::AtomicUsize;
use core::sync::atomic::Ordering;

/// 現在のコンパイルターゲットに応じた最小クリティカルセクション（割り込みマスク）内でクロージャを実行する。
///
/// - ARM Cortex-M（`target_arch = "arm"` かつ `cortex-m` feature 有効）：`CortexMArch::with_critical`
/// - 8-bit AVR（`target_arch = "avr"` かつ `avr` feature 有効）：`AvrArch::with_critical`
/// - ホスト OS / テスト環境（または明示的に `unsafe-noop-critical` を有効化した検査ビルド）：[`HostArch::with_critical`]
/// - 対応するアーキテクチャ feature を欠くベアメタル（`target_os = "none"`）ではコンパイルエラーとする。
#[inline]
pub fn with_target_critical<R>(f: impl FnOnce() -> R) -> R {
    #[cfg(all(target_arch = "arm", feature = "cortex-m"))]
    {
        CortexMArch::with_critical(f)
    }
    #[cfg(all(target_arch = "avr", feature = "avr"))]
    {
        avr::AvrArch::with_critical(f)
    }
    #[cfg(all(
        target_os = "none",
        not(any(
            all(target_arch = "arm", feature = "cortex-m"),
            all(target_arch = "avr", feature = "avr"),
            feature = "unsafe-noop-critical"
        ))
    ))]
    {
        compile_error!(
            "sunshow-arch: bare-metal target (`target_os = \"none\"`) requires a matching critical-section feature (e.g. `cortex-m` or `avr`); silent no-op fallback is forbidden (use `unsafe-noop-critical` only for bring-up checks)."
        );
    }
    #[cfg(not(any(
        all(target_arch = "arm", feature = "cortex-m"),
        all(target_arch = "avr", feature = "avr")
    )))]
    {
        HostArch::with_critical(f)
    }
}

/// CAS 命令や 8-bit アトミック型をネイティブに持たないターゲット（ARMv6-M・RISC-V IMC・8-bit AVR 等）を含む
/// 全アーキテクチャで動作するゼロ外部依存のポータブル 1 バイト原子フラグ。
///
/// - `target_has_atomic = "8"` のターゲット（ARMv7/v8-M・RISC-V IMAC・ホスト等）：`core::sync::atomic::AtomicBool` をロックフリーで使用。
/// - 上記以外のシングルコア組み込みターゲット：`UnsafeCell<bool>` と [`with_target_critical`] により割り込み安全な操作を提供。
#[repr(transparent)]
pub struct PortableAtomicBool {
    #[cfg(target_has_atomic = "8")]
    inner: core::sync::atomic::AtomicBool,
    #[cfg(not(target_has_atomic = "8"))]
    inner: UnsafeCell<bool>,
}

// SAFETY: `target_has_atomic = "8"` 環境では `core::sync::atomic::AtomicBool` が `Sync` を保証する。
// 非搭載ターゲットはシングルコア組み込み環境であり、`load`/`store` は単一バイトの volatile アクセス＋コンパイラフェンス、
// `swap` は `with_target_critical` による割り込みマスク下で排他実行されるためデータ競合しない。
#[cfg(not(target_has_atomic = "8"))]
unsafe impl Sync for PortableAtomicBool {}

impl PortableAtomicBool {
    #[inline]
    pub const fn new(v: bool) -> Self {
        #[cfg(target_has_atomic = "8")]
        {
            Self {
                inner: core::sync::atomic::AtomicBool::new(v),
            }
        }
        #[cfg(not(target_has_atomic = "8"))]
        {
            Self {
                inner: UnsafeCell::new(v),
            }
        }
    }

    #[inline]
    pub fn load(&self, order: Ordering) -> bool {
        #[cfg(target_has_atomic = "8")]
        {
            self.inner.load(order)
        }
        #[cfg(not(target_has_atomic = "8"))]
        {
            // SAFETY: シングルコア環境で 1 バイトの volatile 読み取りは不可分であり、フェンスで再配置を防ぐ。
            let val = unsafe { core::ptr::read_volatile(self.inner.get()) };
            if !matches!(order, Ordering::Relaxed) {
                core::sync::atomic::compiler_fence(Ordering::Acquire);
            }
            val
        }
    }

    #[inline]
    pub fn store(&self, val: bool, order: Ordering) {
        #[cfg(target_has_atomic = "8")]
        {
            self.inner.store(val, order);
        }
        #[cfg(not(target_has_atomic = "8"))]
        {
            if !matches!(order, Ordering::Relaxed) {
                core::sync::atomic::compiler_fence(Ordering::Release);
            }
            // SAFETY: シングルコア環境で 1 バイトの volatile 書き込みは不可分。
            unsafe {
                core::ptr::write_volatile(self.inner.get(), val);
            }
        }
    }

    #[inline]
    pub fn swap(&self, new_val: bool, order: Ordering) -> bool {
        #[cfg(target_has_atomic = "8")]
        {
            self.inner.swap(new_val, order)
        }
        #[cfg(not(target_has_atomic = "8"))]
        {
            let _ = order;
            with_target_critical(|| {
                // SAFETY: 割り込みマスクによるクリティカルセクション内で排他的に Read-Modify-Write を実行する。
                unsafe {
                    let ptr = self.inner.get();
                    let prev = core::ptr::read_volatile(ptr);
                    core::ptr::write_volatile(ptr, new_val);
                    prev
                }
            })
        }
    }
}

/// CAS 命令や 8-bit アトミック型をネイティブに持たないターゲットを含む全アーキテクチャ対応のポータブル `u8` 原子セル。
#[repr(transparent)]
pub struct PortableAtomicU8 {
    #[cfg(target_has_atomic = "8")]
    inner: core::sync::atomic::AtomicU8,
    #[cfg(not(target_has_atomic = "8"))]
    inner: UnsafeCell<u8>,
}

// SAFETY: `PortableAtomicBool` と同一の理由によりシングルコア割り込みマスク下でデータ競合しない。
#[cfg(not(target_has_atomic = "8"))]
unsafe impl Sync for PortableAtomicU8 {}

impl PortableAtomicU8 {
    #[inline]
    pub const fn new(v: u8) -> Self {
        #[cfg(target_has_atomic = "8")]
        {
            Self {
                inner: core::sync::atomic::AtomicU8::new(v),
            }
        }
        #[cfg(not(target_has_atomic = "8"))]
        {
            Self {
                inner: UnsafeCell::new(v),
            }
        }
    }

    #[inline]
    pub fn load(&self, order: Ordering) -> u8 {
        #[cfg(target_has_atomic = "8")]
        {
            self.inner.load(order)
        }
        #[cfg(not(target_has_atomic = "8"))]
        {
            // SAFETY: シングルコア環境で 1 バイトの volatile 読み取りは不可分であり、フェンスで再配置を防ぐ。
            let val = unsafe { core::ptr::read_volatile(self.inner.get()) };
            if !matches!(order, Ordering::Relaxed) {
                core::sync::atomic::compiler_fence(Ordering::Acquire);
            }
            val
        }
    }

    #[inline]
    pub fn store(&self, val: u8, order: Ordering) {
        #[cfg(target_has_atomic = "8")]
        {
            self.inner.store(val, order);
        }
        #[cfg(not(target_has_atomic = "8"))]
        {
            if !matches!(order, Ordering::Relaxed) {
                core::sync::atomic::compiler_fence(Ordering::Release);
            }
            // SAFETY: シングルコア環境で 1 バイトの volatile 書き込みは不可分。
            unsafe {
                core::ptr::write_volatile(self.inner.get(), val);
            }
        }
    }

    #[inline]
    pub fn swap(&self, new_val: u8, order: Ordering) -> u8 {
        #[cfg(target_has_atomic = "8")]
        {
            self.inner.swap(new_val, order)
        }
        #[cfg(not(target_has_atomic = "8"))]
        {
            let _ = order;
            with_target_critical(|| {
                // SAFETY: 割り込みマスクによるクリティカルセクション内で排他的に Read-Modify-Write を実行する。
                unsafe {
                    let ptr = self.inner.get();
                    let prev = core::ptr::read_volatile(ptr);
                    core::ptr::write_volatile(ptr, new_val);
                    prev
                }
            })
        }
    }
}

/// ARMv6-M（Cortex-M0+：CAS / `LDREX` 命令非搭載）・RISC-V IMC・ARMv7/v8-M・ホストで動作する
/// `AtomicBool` のアトミックスワップヘルパ。
#[cfg(not(target_arch = "avr"))]
#[inline]
pub fn atomic_swap_bool(cell: &AtomicBool, new_val: bool) -> bool {
    #[cfg(target_has_atomic = "8")]
    {
        cell.swap(new_val, Ordering::AcqRel)
    }
    #[cfg(not(target_has_atomic = "8"))]
    {
        with_target_critical(|| {
            let prev = cell.load(Ordering::Acquire);
            cell.store(new_val, Ordering::Release);
            prev
        })
    }
}

/// ARMv6-M（Cortex-M0+）・RISC-V IMC・ARMv7/v8-M・ホストで動作する `AtomicU8` のアトミックスワップヘルパ。
#[cfg(not(target_arch = "avr"))]
#[inline]
pub fn atomic_swap_u8(cell: &AtomicU8, new_val: u8) -> u8 {
    #[cfg(target_has_atomic = "8")]
    {
        cell.swap(new_val, Ordering::AcqRel)
    }
    #[cfg(not(target_has_atomic = "8"))]
    {
        with_target_critical(|| {
            let prev = cell.load(Ordering::Acquire);
            cell.store(new_val, Ordering::Release);
            prev
        })
    }
}

/// タスクの実行特権レベル（選択的 MPU 隔離で使用）。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PrivilegeLevel {
    /// カーネル・信頼済み制御タスク（MPU 切替コストなしで高速動作）。
    Privileged,
    /// 外部通信・パーサ等の隔離対象タスク（MPU リージョン内にアクセスを制限）。
    Unprivileged,
}

impl PrivilegeLevel {
    /// Cortex-M の `CONTROL` レジスタ設定値を返す（bit1: SPSEL=1 \[PSP使用\], bit0: nPRIV）。
    #[inline]
    pub const fn cortex_m_control_bits(self) -> u32 {
        match self {
            Self::Privileged => 0b10,   // PSP 使用 + 特権 Thread モード
            Self::Unprivileged => 0b11, // PSP 使用 + 非特権 Thread モード
        }
    }
}

/// 選択的 MPU 隔離用のメモリ領域記述子。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MpuRegion {
    pub base_addr: usize,
    pub size_bytes: usize,
    pub writable: bool,
    pub executable: bool,
}

/// アーキテクチャ層のエラー種別。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ArchError {
    /// 当該 CPU が MPU を搭載していない、またはリージョン数が上限を超えている。
    MpuUnsupported,
    /// アライメントやサイズ制約、または PMSAv8 リージョン重複禁止制約に違反している。
    InvalidRegion,
    /// コンテキストスイッチ用の初期スタックフレームを配置するにはスタックが小さすぎる。
    StackTooSmall,
    /// SysTick 等のクロック分周・リロード値がハードウェア許容範囲外。
    InvalidClock,
    /// 指定された割り込み番号（IRQn）がハードウェア許容範囲外。
    InvalidIrq,
    /// ブート対象スロットのベクタテーブル（`VTOR` 整列・初期 `MSP`・Thumb `Reset` エントリ）が不正。
    InvalidBootVector,
}

/// 非特権 MPU 隔離タスクにおける `PSPLIM` 下限クッションの推奨最小サイズ（128 バイト = 32 words）。
///
/// FPU 使用タスクの `PendSV` ソフトウェア退避フレーム（`R4..R11` 32B + `S16..S31` 64B = 最大 96B）を
/// タスク専用 MPU アリーナ内部で安全に受け止め、隣接カーネル RAM への越境書き込みを物理的に防ぐ。
pub const MIN_ISOLATED_PSPLIM_CUSHION_BYTES: usize = 128;

/// スタック・ハイウォーターマーク（最大スタック消費量）計測用に未使用スタック領域へ事前充填するカナリア値（32-bit ワード版）。
pub const STACK_PAINT_CANARY: u32 = 0xA5A5_A5A5;

/// スタック・ハイウォーターマーク計測用のバイト単位カナリアパターン（1B 整列の 8-bit/16-bit アーキテクチャ互換）。
pub const STACK_PAINT_CANARY_BYTE: u8 = 0xA5;

/// Cortex-M 標準整数初期スタックフレームのバイトサイズ（16 words = 64 バイト）。
pub const CORTEX_M_INITIAL_FRAME_BYTES: usize = 64;

/// アーキテクチャ非依存の初期タスクスタック構成結果。
///
/// Cortex-M の `PSP` / `PSPLIM` だけでなく、RISC-V や 8-bit AVR 等の任意の初期フレーム長・スタック境界を統一表現する。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TaskStackInit {
    /// 初回コンテキストスイッチでロードするスタックポインタ（Cortex-M の `PSP`、AVR / RISC-V の `SP`）。
    pub initial_sp: usize,
    /// スタック下限ガードアドレス（ARMv8-M の `PSPLIM` またはソフトウェア水位監視の下端）。
    pub stack_limit: usize,
    /// タスクスタックの上端アドレス（スタック容量および使用量算出基準）。
    pub stack_top: usize,
    /// `[stack_limit..stack_top)` が実メモリ上で [`STACK_PAINT_CANARY_BYTE`] によりペイント済みか。
    painted: bool,
}

impl TaskStackInit {
    #[inline]
    pub const fn new(initial_sp: usize, stack_limit: usize, stack_top: usize) -> Self {
        Self {
            initial_sp,
            stack_limit,
            stack_top,
            painted: false,
        }
    }

    /// `[stack_limit..stack_top)` が実メモリ上で [`STACK_PAINT_CANARY_BYTE`] により
    /// ペイント済みのタスクスタック構成を生成する。
    #[inline]
    pub const fn new_painted(initial_sp: usize, stack_limit: usize, stack_top: usize) -> Self {
        Self {
            initial_sp,
            stack_limit,
            stack_top,
            painted: true,
        }
    }

    /// ペイント済みフラグを上書きして返す。
    #[inline]
    pub const fn with_painted(mut self, painted: bool) -> Self {
        self.painted = painted;
        self
    }

    /// `[stack_limit..stack_top)` が実メモリ上でペイント済みかを返す。
    #[inline]
    pub const fn is_painted(&self) -> bool {
        self.painted
    }

    /// 初期フレームサイズ（`stack_top - initial_sp` バイト）を返す。
    #[inline]
    pub const fn initial_frame_bytes(&self) -> usize {
        self.stack_top.saturating_sub(self.initial_sp)
    }

    /// 有効スタック総容量（`stack_top - stack_limit` バイト）を返す。
    #[inline]
    pub const fn capacity_bytes(&self) -> usize {
        self.stack_top.saturating_sub(self.stack_limit)
    }
}

/// Cortex-M タスクスタックの構成結果（初期 PSP と ARMv8-M 用 PSPLIM 下限アドレス）。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CortexMStackInit {
    /// 初回コンテキストスイッチでロードする PSP（Process Stack Pointer）。
    pub initial_psp: usize,
    /// ARMv8-M (`PSPLIM`) 等に設定するスタック下限ガードアドレス。
    pub stack_limit: usize,
}

impl CortexMStackInit {
    /// アーキテクチャ中立の [`TaskStackInit`] へ変換する。
    #[inline]
    pub const fn into_task_stack(self) -> TaskStackInit {
        TaskStackInit::new_painted(
            self.initial_psp,
            self.stack_limit,
            self.initial_psp.saturating_add(CORTEX_M_INITIAL_FRAME_BYTES),
        )
    }
}

impl From<CortexMStackInit> for TaskStackInit {
    #[inline]
    fn from(value: CortexMStackInit) -> Self {
        value.into_task_stack()
    }
}

/// デフォルトのタスク終了トラップ関数（タスク関数が万一リターンした場合に安全に待機させる）。
pub fn default_task_exit_trap() -> ! {
    loop {
        #[cfg(all(target_arch = "arm", feature = "cortex-m"))]
        {
            CortexMArch::wait_for_interrupt();
        }
        #[cfg(all(target_arch = "avr", feature = "avr"))]
        {
            avr::AvrArch::wait_for_interrupt();
        }
        #[cfg(not(any(
            all(target_arch = "arm", feature = "cortex-m"),
            all(target_arch = "avr", feature = "avr")
        )))]
        {
            core::hint::spin_loop();
        }
    }
}

/// Cortex-M（v6-M / v7E-M / v8-M）用の初期タスクスタックフレーム（64 バイト = 16 words）を構築する。
///
/// スタックレイアウト（上位アドレスから下位アドレスへ成長）：
/// - ハードウェア自動復帰フレーム (8 words): `[R0, R1, R2, R3, R12, LR, PC, xPSR]`
/// - ソフトウェア退避フレーム (8 words): `[R4, R5, R6, R7, R8, R9, R10, R11]`
#[cfg(feature = "cortex-m")]
pub fn init_cortex_m_stack(
    stack_words: &mut [u32],
    entry_fn: usize,
    arg0: u32,
    exit_lr: u32,
) -> Result<CortexMStackInit, ArchError> {
    init_cortex_m_stack_with_cushion(stack_words, entry_fn, arg0, exit_lr, 0)
}

/// ARMv8-M `PSPLIM` 用の下限クッション領域（バイト単位、8バイト整列切り上げ）を指定して
/// Cortex-M 初期タスクスタックフレームを構築する。
///
/// 非特権 MPU 隔離タスクでは、`PSPLIM` 到達時の例外エントリ処理やハンドラ遷移余地として
/// スタック下端にクッション（例：128〜256 バイト）を確保できる。
#[cfg(feature = "cortex-m")]
pub fn init_cortex_m_stack_with_cushion(
    stack_words: &mut [u32],
    entry_fn: usize,
    arg0: u32,
    exit_lr: u32,
    psplim_cushion_bytes: usize,
) -> Result<CortexMStackInit, ArchError> {
    // 最低 16 ワード (64B) ＋ 8バイトアライン調整余地 1 ワード = 17 ワード以上を要求
    if stack_words.len() < 17 {
        return Err(ArchError::StackTooSmall);
    }

    let base_addr = stack_words.as_ptr() as usize;
    let end_idx = stack_words.len();
    let raw_top_addr = base_addr + end_idx * core::mem::size_of::<u32>();
    // AAPCS 規約に従いスタックトップを 8 バイト境界へ切り下げ整列
    let aligned_top_addr = raw_top_addr & !0x7;
    let top_idx = (aligned_top_addr - base_addr) / core::mem::size_of::<u32>();

    if top_idx < 16 {
        return Err(ArchError::StackTooSmall);
    }

    let frame_start = top_idx - 16;
    let initial_psp = base_addr + frame_start * core::mem::size_of::<u32>();
    // PSPLIM 用に下限＋クッションを 8 バイト境界へ切り上げ
    let cushioned_base = base_addr
        .checked_add(psplim_cushion_bytes)
        .ok_or(ArchError::StackTooSmall)?;
    let stack_limit = (cushioned_base + 7) & !0x7;

    // 初期 PSP より上に stack_limit が食い込む（実質スタック余地がない）設定を拒否
    if stack_limit >= initial_psp {
        return Err(ArchError::StackTooSmall);
    }

    // ウォーターマーク計測のため、初期 16-word フレームより下側の全領域をカナリアパターンでペイントする
    for word in stack_words.iter_mut().take(frame_start) {
        *word = STACK_PAINT_CANARY;
    }

    let frame = stack_words
        .get_mut(frame_start..top_idx)
        .ok_or(ArchError::StackTooSmall)?;

    // ソフトウェア退避領域 (R4..R11) をゼロ初期化
    for reg in frame.iter_mut().take(8) {
        *reg = 0;
    }

    // ハードウェア例外復帰フレーム (R0..xPSR)
    const XPSR_THUMB_BIT: u32 = 1 << 24;
    frame[8] = arg0;                       // R0 (第1引数)
    frame[9] = 0;                          // R1
    frame[10] = 0;                         // R2
    frame[11] = 0;                         // R3
    frame[12] = 0;                         // R12
    frame[13] = exit_lr | 1;               // LR (タスク終了トラップ関数, Thumb bit)
    frame[14] = (entry_fn as u32) | 1;     // PC (エントリ関数アドレス, Thumb bit 必須)
    frame[15] = XPSR_THUMB_BIT;            // xPSR (Thumb 状態ビット = 1)

    Ok(CortexMStackInit {
        initial_psp,
        stack_limit,
    })
}

/// [`STACK_PAINT_CANARY`] でペイント済みのタスクスタック領域 `[stack_limit .. stack_top)` を下端から走査し、
/// これまでに一度でも書き込まれた最大スタック消費量（High-Water Mark、バイト単位）を返す。
///
/// # Safety
/// `stack_limit .. stack_top` は 4 バイト整列された有効な読み取り可能スタックメモリ範囲を指していること。
pub unsafe fn scan_painted_stack_peak_used(stack_limit: usize, stack_top: usize) -> usize {
    if stack_limit == 0
        || stack_top <= stack_limit
        || (stack_limit & 0x3) != 0
        || (stack_top & 0x3) != 0
    {
        return 0;
    }
    let total_words = (stack_top - stack_limit) / core::mem::size_of::<u32>();
    let base_ptr = stack_limit as *const u32;
    let mut untouched_words = 0usize;
    while untouched_words < total_words {
        // SAFETY: 呼び出し元が `[stack_limit .. stack_top)` の有効な `u32` スライス境界を保証している。
        let val = unsafe { core::ptr::read_volatile(base_ptr.add(untouched_words)) };
        if val != STACK_PAINT_CANARY {
            break;
        }
        untouched_words += 1;
    }
    (total_words - untouched_words) * core::mem::size_of::<u32>()
}

/// [`STACK_PAINT_CANARY_BYTE`]（`0xA5`）でペイント済みのタスクスタック領域 `[stack_limit .. stack_top)` を
/// バイト単位で下端から走査し、最大スタック消費量（High-Water Mark、バイト単位）を返す。
///
/// 4 バイト整列を要求しないため、8-bit AVR や 16-bit マイコンを含む任意のアーキテクチャで利用できる。
///
/// # Safety
/// `stack_limit .. stack_top` は有効な読み取り可能スタックメモリ範囲を指していること。
pub unsafe fn scan_painted_stack_peak_used_bytes(stack_limit: usize, stack_top: usize) -> usize {
    if stack_limit == 0 || stack_top <= stack_limit {
        return 0;
    }
    let total_bytes = stack_top - stack_limit;
    let base_ptr = stack_limit as *const u8;
    let mut untouched_bytes = 0usize;
    while untouched_bytes < total_bytes {
        // SAFETY: 呼び出し元が `[stack_limit .. stack_top)` の有効な読み取り可能メモリ範囲を保証している。
        let val = unsafe { core::ptr::read_volatile(base_ptr.add(untouched_bytes)) };
        if val != STACK_PAINT_CANARY_BYTE {
            break;
        }
        untouched_bytes += 1;
    }
    total_bytes - untouched_bytes
}

/// CPU 依存機能（割り込み制御・コンテキストスイッチ起票・省電力待機・スタック初期化・MPU 設定）の抽象トレイト。
pub trait Arch {
    /// 割り込みマスク状態を保持するトークン型。
    type InterruptState: Copy;

    /// タスクスタック上端・下限に要求されるバイトアライメント（Cortex-M: 8、RISC-V: 16、AVR: 1）。
    const STACK_ALIGNMENT: usize = 4;

    /// タスク起動時に初期スタックフレームが消費するバイト数（Cortex-M: 64B 等）。
    const INITIAL_FRAME_BYTES: usize = CORTEX_M_INITIAL_FRAME_BYTES;

    /// 割り込みをマスクしてクリティカルセクションに入り、以前の状態を返す。
    fn enter_critical() -> Self::InterruptState;

    /// クリティカルセクションを抜け、割り込み状態を復元する。
    fn exit_critical(state: Self::InterruptState);

    /// 緊急フェイルセーフ・パニックハンドラ向けに、全マスク可能割り込みを即座に遮断する。
    #[inline]
    fn disable_all_interrupts() {
        let _ = Self::enter_critical();
    }

    /// クリティカルセクション内でクロージャを実行するヘルパ。
    #[inline]
    fn with_critical<R>(f: impl FnOnce() -> R) -> R {
        let state = Self::enter_critical();
        let result = f();
        Self::exit_critical(state);
        result
    }

    /// `WFI`（Tickless Idle 省電力スリープ）前後の起床判定・時刻更新用の全割り込みマスク状態に入る。
    ///
    /// ARMv7-M / ARMv8-M で通常クリティカルセクションに `BASEPRI` を使用する場合でも、
    /// `BASEPRI` でマスクされた割り込みは `WFI` 起床イベントを生成しないアーキテクチャ仕様があるため、
    /// `WFI` 前後では `PRIMASK` によるマスク（起床イベント有効・ISR 実行保留）を用いる。
    ///
    /// ハードウェアによる遅延コンテキストスイッチ（`PendSV`）を持たないアーキテクチャでは、
    /// この区間内に発行された [`Arch::pend_context_switch`] を [`Arch::exit_wfi_critical`] での
    /// アンマスク後まで遅延させ、割り込み禁止状態での同期タスク切替を防がなければならない。
    #[inline]
    fn enter_wfi_critical() -> Self::InterruptState {
        Self::enter_critical()
    }

    /// [`Arch::enter_wfi_critical`] で保存した割り込みマスク状態を復元する。
    ///
    /// 遅延コンテキストスイッチ機構を持たないアーキテクチャでは、保存状態の復元（アンマスク）後に
    /// 区間内で保留されたコンテキストスイッチ要求を発火させること。
    #[inline]
    fn exit_wfi_critical(state: Self::InterruptState) {
        Self::exit_critical(state);
    }

    /// コンテキストスイッチ（Cortex-M における PendSV 等）を保留・要求する。
    fn pend_context_switch();

    /// 次の割り込みが発生するまで CPU を省電力待機（WFI / sleep 等）させる。
    fn wait_for_interrupt();

    /// [`Arch::enter_wfi_critical`] によるクリティカルセクション内で割り込み取りこぼしなしに
    /// 省電力待機（WFI / sleep 等）を 1 回実行し、復帰後もクリティカルセクション状態を維持して戻る。
    #[inline]
    fn wait_for_interrupt_in_critical() {
        Self::wait_for_interrupt();
    }

    /// 現在 CPU が非特権 Thread モード（`IPSR == 0` かつ `CONTROL.nPRIV == 1`）で実行中かを返す。
    #[inline]
    fn is_unprivileged_thread() -> bool {
        false
    }

    /// MPU を搭載・有効化しているかどうかを返す。
    fn supports_mpu() -> bool;

    /// 非特権隔離タスク向けの MPU リージョンを構成する。
    fn configure_mpu(regions: &[MpuRegion]) -> Result<(), ArchError>;

    /// 任意のバイトスライス上にアーキテクチャ固有の初期タスクスタックフレームとカナリアペイントを構築する。
    fn init_task_stack(
        stack_bytes: &mut [u8],
        entry_fn: usize,
        arg0: usize,
        exit_fn: usize,
        guard_cushion_bytes: usize,
    ) -> Result<TaskStackInit, ArchError> {
        let _ = (stack_bytes, entry_fn, arg0, exit_fn, guard_cushion_bytes);
        Err(ArchError::StackTooSmall)
    }

    /// ペイント済みスタック領域 `[stack_limit .. stack_top)` から最大スタック消費量（バイト）を走査する。
    ///
    /// # Safety
    /// `stack_limit .. stack_top` は有効な読み取り可能スタックメモリ範囲を指していること。
    unsafe fn scan_stack_peak_used(stack_limit: usize, stack_top: usize) -> usize {
        // SAFETY: 呼び出し元が `[stack_limit .. stack_top)` の有効性を保証している。
        unsafe { scan_painted_stack_peak_used_bytes(stack_limit, stack_top) }
    }
}

/// カーネルの Tickless Idle 省電力制御と連動する動的インターバルタイマ抽象トレイト。
///
/// Cortex-M 標準の 24-bit `SysTick`（`cortex_m::SysTickTickless`）や、
/// Stop モード中も動作する低消費電力タイマ（`LPTIM` / `RTC` 等）を統一インターフェースで差し替え可能にする。
pub trait TicklessClock {
    /// ハードウェアカウンタが 1 回で連続抑制可能な最大ティック数を返す。
    fn max_suppress_ticks(&self) -> u64;

    /// 通常の 1-tick 周期割り込みを一時延長し、最大 `requested_ticks` 後に割り込みが発生するよう再プログラムする。
    /// 実際にハードウェアへ設定された目標抑制ティック数を返す（抑制を行わない場合は `0`）。
    fn arm_suppress_ticks(&mut self, requested_ticks: u64) -> u64;

    /// `WFI`（省電力スリープ）起床直後に呼び出し、実際に経過した整数ティック数を算出するとともに
    /// 通常の 1-tick 周期タイマ動作へ復帰させる（サブティック端数も内部で保全する）。
    fn complete_sleep_and_restore(&mut self) -> u64;
}

/// ホスト PC 単体テスト・シミュレーション用の模擬アーキテクチャ実装。
///
/// `cargo test` 実行時（`std-test` 有効時）はスレッドローカル状態で完全分離され、並列テスト間の競合が発生しない。
pub struct HostArch;

#[cfg(any(test, feature = "std-test"))]
std::thread_local! {
    static TLS_HOST_CRITICAL_DEPTH: core::cell::Cell<usize> = const { core::cell::Cell::new(0) };
    static TLS_HOST_SWITCH_PENDED: core::cell::Cell<bool> = const { core::cell::Cell::new(false) };
    static TLS_HOST_UNMASK_ISR: core::cell::Cell<usize> = const { core::cell::Cell::new(0) };
}

#[cfg(all(target_has_atomic = "ptr", not(any(test, feature = "std-test"))))]
static HOST_CRITICAL_DEPTH: AtomicUsize = AtomicUsize::new(0);
#[cfg(not(any(test, feature = "std-test")))]
static HOST_SWITCH_PENDED: PortableAtomicBool = PortableAtomicBool::new(false);
#[cfg(all(target_has_atomic = "ptr", not(any(test, feature = "std-test"))))]
static HOST_PENDING_UNMASK_ISR: AtomicUsize = AtomicUsize::new(0);

impl HostArch {
    /// テスト用：コンテキストスイッチ要求が起票されたかを取得しクリアする。
    pub fn take_pended_switch() -> bool {
        #[cfg(any(test, feature = "std-test"))]
        {
            TLS_HOST_SWITCH_PENDED.with(|c| c.replace(false))
        }
        #[cfg(not(any(test, feature = "std-test")))]
        {
            HOST_SWITCH_PENDED.swap(false, Ordering::AcqRel)
        }
    }

    /// テスト用：現在クリティカルセクション（割り込みマスク中）にあるかを返す。
    pub fn is_in_critical() -> bool {
        #[cfg(any(test, feature = "std-test"))]
        {
            TLS_HOST_CRITICAL_DEPTH.with(|c| c.get() > 0)
        }
        #[cfg(all(target_has_atomic = "ptr", not(any(test, feature = "std-test"))))]
        {
            HOST_CRITICAL_DEPTH.load(Ordering::SeqCst) > 0
        }
        #[cfg(all(not(target_has_atomic = "ptr"), not(any(test, feature = "std-test"))))]
        {
            false
        }
    }

    /// テスト用：最外周クリティカルセクション解除（`cpsie i` 相当）の瞬間に発火する模擬 ISR を登録する。
    pub fn pend_isr_on_unmask(isr: fn()) {
        let addr = isr as *const () as usize;
        #[cfg(any(test, feature = "std-test"))]
        {
            TLS_HOST_UNMASK_ISR.with(|c| c.set(addr));
        }
        #[cfg(all(target_has_atomic = "ptr", not(any(test, feature = "std-test"))))]
        {
            HOST_PENDING_UNMASK_ISR.store(addr, Ordering::SeqCst);
        }
        #[cfg(all(not(target_has_atomic = "ptr"), not(any(test, feature = "std-test"))))]
        {
            let _ = addr;
        }
    }
}

impl Arch for HostArch {
    type InterruptState = usize;
    const STACK_ALIGNMENT: usize = 8;
    const INITIAL_FRAME_BYTES: usize = CORTEX_M_INITIAL_FRAME_BYTES;

    fn enter_critical() -> Self::InterruptState {
        #[cfg(any(test, feature = "std-test"))]
        {
            TLS_HOST_CRITICAL_DEPTH.with(|c| {
                let prev = c.get();
                c.set(prev + 1);
                prev
            })
        }
        #[cfg(all(target_has_atomic = "ptr", not(any(test, feature = "std-test"))))]
        {
            HOST_CRITICAL_DEPTH.fetch_add(1, Ordering::SeqCst)
        }
        #[cfg(all(not(target_has_atomic = "ptr"), not(any(test, feature = "std-test"))))]
        {
            0
        }
    }

    fn exit_critical(_prev_depth: Self::InterruptState) {
        let raw_isr = {
            #[cfg(any(test, feature = "std-test"))]
            {
                TLS_HOST_CRITICAL_DEPTH.with(|c| {
                    let next = c.get().saturating_sub(1);
                    c.set(next);
                    if next == 0 {
                        TLS_HOST_UNMASK_ISR.with(|u| u.replace(0))
                    } else {
                        0
                    }
                })
            }
            #[cfg(all(target_has_atomic = "ptr", not(any(test, feature = "std-test"))))]
            {
                let prev = HOST_CRITICAL_DEPTH.fetch_sub(1, Ordering::SeqCst);
                if prev == 1 {
                    HOST_PENDING_UNMASK_ISR.swap(0, Ordering::SeqCst)
                } else {
                    0
                }
            }
            #[cfg(all(not(target_has_atomic = "ptr"), not(any(test, feature = "std-test"))))]
            {
                0usize
            }
        };
        if raw_isr != 0 {
            // SAFETY: `pend_isr_on_unmask` により格納された有効な `fn()` ポインタのみを復元する。
            let isr: fn() = unsafe { core::mem::transmute::<usize, fn()>(raw_isr) };
            isr();
        }
    }

    fn pend_context_switch() {
        #[cfg(any(test, feature = "std-test"))]
        {
            TLS_HOST_SWITCH_PENDED.with(|c| c.set(true));
        }
        #[cfg(not(any(test, feature = "std-test")))]
        {
            HOST_SWITCH_PENDED.store(true, Ordering::SeqCst);
        }
    }

    fn wait_for_interrupt() {
        core::hint::spin_loop();
    }

    fn supports_mpu() -> bool {
        true
    }

    fn configure_mpu(regions: &[MpuRegion]) -> Result<(), ArchError> {
        if regions.len() > 8 {
            return Err(ArchError::MpuUnsupported);
        }
        for region in regions {
            if region.size_bytes == 0 || (region.base_addr & 0x1F) != 0 {
                return Err(ArchError::InvalidRegion);
            }
        }
        Ok(())
    }

    fn init_task_stack(
        stack_bytes: &mut [u8],
        entry_fn: usize,
        arg0: usize,
        exit_fn: usize,
        guard_cushion_bytes: usize,
    ) -> Result<TaskStackInit, ArchError> {
        let _ = (entry_fn, arg0, exit_fn);
        let base_addr = stack_bytes.as_ptr() as usize;
        let raw_top = base_addr
            .checked_add(stack_bytes.len())
            .ok_or(ArchError::StackTooSmall)?;
        let stack_top = raw_top & !(Self::STACK_ALIGNMENT - 1);
        let cushioned_base = base_addr
            .checked_add(guard_cushion_bytes)
            .ok_or(ArchError::StackTooSmall)?;
        let stack_limit =
            (cushioned_base + (Self::STACK_ALIGNMENT - 1)) & !(Self::STACK_ALIGNMENT - 1);
        let initial_sp = stack_top
            .checked_sub(Self::INITIAL_FRAME_BYTES)
            .ok_or(ArchError::StackTooSmall)?;
        if stack_limit >= initial_sp || initial_sp < base_addr {
            return Err(ArchError::StackTooSmall);
        }

        let frame_start_offset = initial_sp - base_addr;
        let frame_end_offset = stack_top - base_addr;
        for byte in &mut stack_bytes[..frame_start_offset] {
            *byte = STACK_PAINT_CANARY_BYTE;
        }
        for byte in &mut stack_bytes[frame_start_offset..frame_end_offset] {
            *byte = 0;
        }
        Ok(TaskStackInit::new_painted(initial_sp, stack_limit, stack_top))
    }
}

/// ARM Cortex-M（v6-M / v7E-M / v8-M）向けアーキテクチャ実装。
///
/// - **ARMv7-M / ARMv7E-M / ARMv8-M Mainline**（Cortex-M3 / M4 / M7 / M33）：
///   通常クリティカルセクションに `BASEPRI_MAX = 0x80` を用い、ゼロ遅延ハードウェア割り込み（`0x00..=0x7F`）を一切マスクしない。
///   一方、`WFI` スリープ前後（[`Arch::enter_wfi_critical`]）では `WFI` 起床イベント生成を保証するため `PRIMASK` を用いる。
/// - **ARMv6-M / ARMv8-M Baseline**（Cortex-M0+ / M23）：`PRIMASK`（`cpsid i` / `cpsie i`）を用いる。
#[cfg(feature = "cortex-m")]
pub struct CortexMArch;

#[cfg(feature = "cortex-m")]
impl CortexMArch {
    /// 緊急フェイルセーフ・パニックハンドラ向けに、ゼロ遅延帯（`< 0x80`）を含む全設定可能割り込みを即座に遮断する。
    #[inline]
    pub fn disable_all_interrupts() {
        #[cfg(target_arch = "arm")]
        {
            // SAFETY: 特権モードで PRIMASK=1 をセットし全割り込みをマスクする。
            unsafe {
                core::arch::asm!("cpsid i", options(nomem, nostack, preserves_flags));
            }
        }
    }
}

#[cfg(feature = "cortex-m")]
impl Arch for CortexMArch {
    type InterruptState = u32;
    const STACK_ALIGNMENT: usize = 8;
    const INITIAL_FRAME_BYTES: usize = CORTEX_M_INITIAL_FRAME_BYTES;

    #[inline]
    fn disable_all_interrupts() {
        CortexMArch::disable_all_interrupts();
    }

    #[inline]
    fn enter_critical() -> Self::InterruptState {
        #[cfg(all(target_arch = "arm", sunshow_has_basepri))]
        {
            let prev_basepri: u32;
            let mask: u32 = cortex_m::KERNEL_BASEPRI_MASK as u32;
            // SAFETY: BASEPRI の保存と BASEPRI_MAX による優先度引き上げマスク (0x80..0xFF 遮断, 0x00..0x7F 通過)。
            // ARM アーキテクチャ仕様に従い BASEPRI 引き上げ直後に ISB を挿入して次命令からのマスク反映を保証する。
            unsafe {
                core::arch::asm!(
                    "mrs {prev}, BASEPRI",
                    "msr BASEPRI_MAX, {mask}",
                    "isb",
                    prev = out(reg) prev_basepri,
                    mask = in(reg) mask,
                    options(nomem, nostack, preserves_flags)
                );
            }
            prev_basepri
        }
        #[cfg(all(target_arch = "arm", not(sunshow_has_basepri)))]
        {
            let primask: u32;
            // SAFETY: PRIMASK の読み取りと割り込み無効化（cpsid i）は特権モードで安全に実行可能。
            unsafe {
                core::arch::asm!(
                    "mrs {0}, PRIMASK",
                    "cpsid i",
                    out(reg) primask,
                    options(nomem, nostack, preserves_flags)
                );
            }
            primask
        }
        #[cfg(not(target_arch = "arm"))]
        {
            0
        }
    }

    #[inline]
    fn exit_critical(saved_state: Self::InterruptState) {
        #[cfg(all(target_arch = "arm", sunshow_has_basepri))]
        {
            // SAFETY: enter_critical 時点の BASEPRI 値を復元する（ネストした高優先度マスクも維持される）。
            unsafe {
                core::arch::asm!(
                    "msr BASEPRI, {prev}",
                    prev = in(reg) saved_state,
                    options(nomem, nostack, preserves_flags)
                );
            }
        }
        #[cfg(all(target_arch = "arm", not(sunshow_has_basepri)))]
        {
            if (saved_state & 1) == 0 {
                // SAFETY: enter_critical 時点で割り込みが有効だった場合のみ再有効化する。
                unsafe {
                    core::arch::asm!("cpsie i", options(nomem, nostack, preserves_flags));
                }
            }
        }
        #[cfg(not(target_arch = "arm"))]
        {
            let _ = saved_state;
        }
    }

    #[inline]
    fn enter_wfi_critical() -> Self::InterruptState {
        #[cfg(target_arch = "arm")]
        {
            let primask: u32;
            // SAFETY: WFI で BASEPRI マスク対象 (SysTick/UART 等 >= 0x80) でも確実に起床イベントを生成させるため PRIMASK を用いる。
            unsafe {
                core::arch::asm!(
                    "mrs {0}, PRIMASK",
                    "cpsid i",
                    out(reg) primask,
                    options(nomem, nostack, preserves_flags)
                );
            }
            primask
        }
        #[cfg(not(target_arch = "arm"))]
        {
            0
        }
    }

    #[inline]
    fn exit_wfi_critical(primask: Self::InterruptState) {
        #[cfg(target_arch = "arm")]
        {
            if (primask & 1) == 0 {
                // SAFETY: enter_wfi_critical 時点で PRIMASK==0 だった場合のみ割り込みを再有効化する。
                unsafe {
                    core::arch::asm!("cpsie i", options(nomem, nostack, preserves_flags));
                }
            }
        }
        #[cfg(not(target_arch = "arm"))]
        {
            let _ = primask;
        }
    }

    #[inline]
    fn pend_context_switch() {
        #[cfg(target_arch = "arm")]
        {
            // SCB->ICSR (0xE000_ED04) の PENDSVSET ビット (bit 28) をセット
            const SCB_ICSR: *mut u32 = 0xE000_ED04 as *mut u32;
            const PENDSVSET: u32 = 1 << 28;
            // SAFETY: Cortex-M 全世代で固定された SCB ICSR レジスタへの書き込みであり、
            // DSB + ISB により Thread モードからの自発的サスペンド時もパイプライン遅延なく即座に PendSV へ突入させる。
            unsafe {
                core::ptr::write_volatile(SCB_ICSR, PENDSVSET);
                core::arch::asm!("dsb", "isb", options(nomem, nostack, preserves_flags));
            }
        }
    }

    #[inline]
    fn is_unprivileged_thread() -> bool {
        #[cfg(target_arch = "arm")]
        {
            let control: u32;
            let ipsr: u32;
            // SAFETY: MRS CONTROL は非特権モードからでも読み取りが許可されている。
            // なお非特権モードで MRS IPSR は 0 を返し、特権 Handler モードでは非ゼロを返すため両モードで正確。
            unsafe {
                core::arch::asm!(
                    "mrs {0}, CONTROL",
                    "mrs {1}, IPSR",
                    out(reg) control,
                    out(reg) ipsr,
                    options(nomem, nostack, preserves_flags)
                );
            }
            (ipsr & 0x1FF) == 0 && (control & 0x1) != 0
        }
        #[cfg(not(target_arch = "arm"))]
        {
            false
        }
    }

    #[inline]
    fn wait_for_interrupt() {
        #[cfg(target_arch = "arm")]
        {
            // SAFETY: WFI 命令は次の割り込みまでコアをスリープさせるのみでメモリ安全性を損なわない。
            unsafe {
                core::arch::asm!("wfi", options(nomem, nostack, preserves_flags));
            }
        }
    }

    fn supports_mpu() -> bool {
        cfg!(feature = "mpu")
    }

    fn configure_mpu(regions: &[MpuRegion]) -> Result<(), ArchError> {
        for region in regions {
            if region.size_bytes < 32 || (region.base_addr & 0x1F) != 0 {
                return Err(ArchError::InvalidRegion);
            }
        }
        Ok(())
    }

    fn init_task_stack(
        stack_bytes: &mut [u8],
        entry_fn: usize,
        arg0: usize,
        exit_fn: usize,
        guard_cushion_bytes: usize,
    ) -> Result<TaskStackInit, ArchError> {
        let base_addr = stack_bytes.as_ptr() as usize;
        let aligned_start = (base_addr + 3) & !0x3;
        let head_skip = aligned_start.saturating_sub(base_addr);
        if head_skip >= stack_bytes.len() {
            return Err(ArchError::StackTooSmall);
        }
        let usable = &mut stack_bytes[head_skip..];
        let word_count = usable.len() / core::mem::size_of::<u32>();
        if word_count < 17 {
            return Err(ArchError::StackTooSmall);
        }
        // SAFETY: `usable.as_mut_ptr()` は 4 バイト整列済みであり、`word_count * 4 <= usable.len()` を満たす。
        let words = unsafe { core::slice::from_raw_parts_mut(usable.as_mut_ptr() as *mut u32, word_count) };
        let cm = init_cortex_m_stack_with_cushion(
            words,
            entry_fn,
            arg0 as u32,
            exit_fn as u32,
            guard_cushion_bytes,
        )?;
        Ok(cm.into_task_stack())
    }

    unsafe fn scan_stack_peak_used(stack_limit: usize, stack_top: usize) -> usize {
        // SAFETY: 呼び出し元が 4 バイト整列済みタスクスタック領域の有効性を保証している。
        unsafe { scan_painted_stack_peak_used(stack_limit, stack_top) }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn portable_atomics_load_store_and_swap() {
        let flag = PortableAtomicBool::new(false);
        assert!(!flag.load(Ordering::Acquire));
        flag.store(true, Ordering::Release);
        assert!(flag.load(Ordering::Acquire));
        assert!(flag.swap(false, Ordering::AcqRel));
        assert!(!flag.swap(true, Ordering::AcqRel));
        assert!(flag.load(Ordering::Acquire));

        let byte = PortableAtomicU8::new(0x12);
        assert_eq!(byte.load(Ordering::Acquire), 0x12);
        byte.store(0x34, Ordering::Release);
        assert_eq!(byte.swap(0x56, Ordering::AcqRel), 0x34);
        assert_eq!(byte.load(Ordering::Acquire), 0x56);
    }

    #[test]
    fn host_arch_generic_byte_stack_init_and_unaligned_canary_scan() {
        let mut buf = [0xDDu8; 192];
        let init = HostArch::init_task_stack(&mut buf, 0x1000, 7, 0x2000, 16).unwrap();
        assert_eq!(init.initial_frame_bytes(), HostArch::INITIAL_FRAME_BYTES);
        assert!(init.is_painted());
        assert!(!TaskStackInit::new(0x100, 0x80, 0x140).is_painted());
        assert!(TaskStackInit::new(0x100, 0x80, 0x140).with_painted(true).is_painted());
        assert_eq!(init.initial_sp & 0x7, 0);
        assert_eq!(init.stack_limit & 0x7, 0);
        assert!(init.stack_limit < init.initial_sp);

        // SAFETY: `init` は `buf` 内の有効なペイント済みスタック領域を指す。
        let peak_initial = unsafe { HostArch::scan_stack_peak_used(init.stack_limit, init.stack_top) };
        assert_eq!(peak_initial, HostArch::INITIAL_FRAME_BYTES);

        // 1 バイト単位の非 4B 整列書き込みでもバイト走査カナリアが正確に水位を検出すること
        let probe_depth = HostArch::INITIAL_FRAME_BYTES + 13;
        unsafe {
            core::ptr::write_volatile((init.stack_top - probe_depth) as *mut u8, 0x42);
        }
        let peak_after = unsafe { scan_painted_stack_peak_used_bytes(init.stack_limit, init.stack_top) };
        assert_eq!(peak_after, probe_depth);
    }

    #[test]
    fn host_critical_section_and_pend_switch() {
        assert!(!HostArch::take_pended_switch());
        let val = HostArch::with_critical(|| {
            HostArch::pend_context_switch();
            42
        });
        assert_eq!(val, 42);
        assert!(HostArch::take_pended_switch());
        assert!(!HostArch::take_pended_switch());
    }

    #[test]
    fn mpu_region_alignment_validation() {
        let valid = [MpuRegion {
            base_addr: 0x2000_0000,
            size_bytes: 1024,
            writable: true,
            executable: false,
        }];
        assert_eq!(HostArch::configure_mpu(&valid), Ok(()));

        let unaligned = [MpuRegion {
            base_addr: 0x2000_0003,
            size_bytes: 1024,
            writable: true,
            executable: false,
        }];
        assert_eq!(
            HostArch::configure_mpu(&unaligned),
            Err(ArchError::InvalidRegion)
        );
    }

    #[cfg(feature = "cortex-m")]
    #[test]
    fn cortex_m_stack_frame_layout_and_bounds() {
        let mut tiny = [0u32; 8];
        assert_eq!(
            init_cortex_m_stack(&mut tiny, 0x0800_0100, 0, 0x0800_0200),
            Err(ArchError::StackTooSmall)
        );

        let mut stack = [0xDEAD_BEEFu32; 64];
        let info = init_cortex_m_stack(&mut stack, 0x0800_0400, 0x1234_5678, 0x0800_00AA).unwrap();
        assert_eq!(info.initial_psp & 0x7, 0, "PSP must be 8-byte aligned");
        assert_eq!(info.stack_limit & 0x7, 0, "PSPLIM must be 8-byte aligned");

        // PSP から 16 words を読み取ってレジスタ初期値を検証
        let psp_ptr = info.initial_psp as *const u32;
        // SAFETY: stack スライスの範囲内に配置された 16 words を読み取る。
        let frame = unsafe { core::slice::from_raw_parts(psp_ptr, 16) };
        assert_eq!(frame[0..8], [0u32; 8]); // R4..R11
        assert_eq!(frame[8], 0x1234_5678); // R0
        assert_eq!(frame[13], 0x0800_00AB); // LR | 1
        assert_eq!(frame[14], 0x0800_0401); // PC | 1 (Thumb)
        assert_eq!(frame[15], 1 << 24); // xPSR Thumb bit

        assert_eq!(PrivilegeLevel::Privileged.cortex_m_control_bits(), 0b10);
        assert_eq!(PrivilegeLevel::Unprivileged.cortex_m_control_bits(), 0b11);

        // PSPLIM 下限クッション指定時の境界計算と過大クッション拒否の検証
        let cushioned =
            init_cortex_m_stack_with_cushion(&mut stack, 0x0800_0400, 0, 0x0800_00AA, 64).unwrap();
        assert_eq!(cushioned.stack_limit, info.stack_limit + 64);
        let stack_top = cushioned.initial_psp + 64;
        // 初期状態では 16-word 初期フレーム (64B) のみが使用済みで、下側はカナリアペイントされていること
        let initial_peak =
            unsafe { scan_painted_stack_peak_used(cushioned.stack_limit, stack_top) };
        assert_eq!(initial_peak, 64);
        // スタックを深さ 128B 分掘り下げた状態を模擬すると High-Water Mark が正確に 128B になること
        unsafe {
            core::ptr::write_volatile((stack_top - 128) as *mut u32, 0x1122_3344);
        }
        let deep_peak = unsafe { scan_painted_stack_peak_used(cushioned.stack_limit, stack_top) };
        assert_eq!(deep_peak, 128);

        assert_eq!(
            init_cortex_m_stack_with_cushion(&mut stack, 0x0800_0400, 0, 0x0800_00AA, 256),
            Err(ArchError::StackTooSmall)
        );

        // `Arch::init_task_stack` バイトスライス API 経由でも同一の 8B 整列 64B フレームが構築されること
        let mut raw_bytes = [0xEEu8; 256];
        let generic =
            CortexMArch::init_task_stack(&mut raw_bytes, 0x0800_0400, 0x55, 0x0800_00AA, 32)
                .unwrap();
        assert_eq!(generic.initial_sp & 0x7, 0);
        assert_eq!(generic.stack_limit & 0x7, 0);
        assert_eq!(generic.initial_frame_bytes(), CORTEX_M_INITIAL_FRAME_BYTES);
        assert!(generic.is_painted());
        assert!(cushioned.into_task_stack().is_painted());
        // SAFETY: `generic` は `raw_bytes` 内の有効なペイント済み領域を指す。
        let generic_peak =
            unsafe { CortexMArch::scan_stack_peak_used(generic.stack_limit, generic.stack_top) };
        assert_eq!(generic_peak, CORTEX_M_INITIAL_FRAME_BYTES);
    }
}
