//! 8-bit AVR（megaAVR 0-series / `AVRxt`: ATmega4809 等）向けアーキテクチャ実装。
//!
//! - **割り込み制御**：`SREG`（I/O `0x3F`）保存＋`cli` によるクリティカルセクション
//! - **省電力待機**：`SLPCTRL` 連動の `sleep` 命令
//! - **初期スタックフレーム（35 バイト）**：2-byte ワードアドレス `PC`（ビッグエンディアン積載）＋ `r0` ＋ `SREG` (`I=1`) ＋ `r1` (`__zero_reg__ = 0`) ＋ `r2..r31`（`r24:r25 = arg0`）
//! - **ATmega4809 `CPUINT` 互換コンテキストスイッチ**：AVRxt の `reti` は `SREG.I` を変更せず `CPUINT.STATUS.LVL0EX` のみ解除するため、割り込み許可タスクへは `clt; bld r0, 7; out SREG, r0; pop r0; sei; reti` で、割り込み禁止タスクへは `out SREG, r0; pop r0; reti` で安全に復帰する。

use crate::{
    Arch, ArchError, MpuRegion, STACK_PAINT_CANARY_BYTE, TaskStackInit,
    scan_painted_stack_peak_used_bytes,
};

/// megaAVR 0-series CPU Configuration Change Protection レジスタ（I/O アドレス `0x34`）。
pub const AVR_IO_CCP: u16 = 0x0034;
/// スタックポインタ下位バイト（I/O アドレス `0x3D`）。
pub const AVR_IO_SPL: u16 = 0x003D;
/// スタックポインタ上位バイト（I/O アドレス `0x3E`）。
pub const AVR_IO_SPH: u16 = 0x003E;
/// CPU ステータスレジスタ（I/O アドレス `0x3F`）。
pub const AVR_IO_SREG: u16 = 0x003F;

/// `CPU.CCP` の保護 I/O レジスタ書き換え許可キー（4 クロック有効）。
pub const AVR_CCP_IOREG: u8 = 0xD8;
/// `CPU.CCP` の自己書き換え（SPM / NVMCTRL）許可キー。
pub const AVR_CCP_SPM: u8 = 0x9D;
/// `SREG` のグローバル割り込み許可ビット（Bit 7 = `I`）。
pub const AVR_SREG_I: u8 = 0x80;

/// ATmega4809（16-bit ワード PC / 32 本汎用レジスタ）の初期スタックフレームサイズ（バイト）。
///
/// 内訳：`PC` (2B: `PC_L`, `PC_H`) + `r0` (1B) + `SREG` (1B) + `r1..r31` (31B) = **35 バイト**。
/// AVR の `push` はポストデクリメント方式のため、退避完了時の `SP` は `stack_top - 36` を指す。
pub const AVR_INITIAL_FRAME_BYTES: usize = 35;

/// ATmega4809 の `CPU.CCP` 保護 I/O レジスタ（`CLKCTRL.MCLKCTRLA/B`, `WDT.CTRLA` 等）へ
/// 4 クロック制約を満たしつつ安全に書き込む。
///
/// # Safety
/// `reg` は有効な AVR 保護 I/O レジスタの MMIO アドレスを指していること。
#[inline]
pub unsafe fn write_ccp_protected(reg: *mut u8, value: u8) {
    #[cfg(target_arch = "avr")]
    {
        let sreg = AvrArch::enter_critical();
        // SAFETY: 割り込み禁止下で `CPU.CCP = 0xD8` 直後の 1 命令（4 クロック以内）で対象 I/O レジスタへ書き込む。
        unsafe {
            core::arch::asm!(
                "out 0x34, {ccp}",
                "st Z, {val}",
                ccp = in(reg) AVR_CCP_IOREG,
                val = in(reg) value,
                in("Z") reg,
                options(nostack, preserves_flags)
            );
        }
        AvrArch::exit_critical(sreg);
    }
    #[cfg(not(target_arch = "avr"))]
    {
        // SAFETY: ホスト単体テスト用の模擬 MMIO バッファ書き込み。
        unsafe {
            core::ptr::write_volatile(reg, value);
        }
    }
}

/// ハードウェア Watchdog タイマをフィード（リセット）する `wdr` 命令を発行する。
#[inline]
pub fn watchdog_reset() {
    #[cfg(target_arch = "avr")]
    {
        // SAFETY: `wdr` 命令はハードウェア WDT カウンタをクリアするのみでメモリ安全性を損なわない。
        unsafe {
            core::arch::asm!("wdr", options(nomem, nostack, preserves_flags));
        }
    }
}

/// AVR に `PendSV` ハードウェア例外が存在しないことを補うための、ISR 深度および遅延コンテキストスイッチ要求管理状態。
///
/// - **ISR 内（`isr_depth > 0`）**：`pend_context_switch()` は即時切替せず `switch_pending = true` を立て、
///   ISR 出口で最外周割り込みを抜ける瞬間にコンテキストスイッチを実行する。
/// - **スレッドコンテキスト（`isr_depth == 0`）**：`pend_context_switch()` が即時切替要求を返却し、
///   登録済みスレッド `yield` トランポリンへ安全に遷移する。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AvrSwitchState {
    pub isr_depth: u8,
    pub switch_pending: bool,
}

impl Default for AvrSwitchState {
    fn default() -> Self {
        Self::new()
    }
}

impl AvrSwitchState {
    pub const fn new() -> Self {
        Self {
            isr_depth: 0,
            switch_pending: false,
        }
    }

    /// 割り込みハンドラ突入時にネスト深度をインクリメントする。
    #[inline]
    pub fn enter_isr(&mut self) {
        self.isr_depth = self.isr_depth.saturating_add(1);
    }

    /// 割り込みハンドラ脱出時にネスト深度を減算し、最外周かつ遅延スイッチ要求があれば `true` を返す。
    #[inline]
    pub fn exit_isr_should_switch(&mut self) -> bool {
        self.exit_isr(false)
    }

    #[inline]
    fn exit_isr(&mut self, wfi_active: bool) -> bool {
        self.isr_depth = self.isr_depth.saturating_sub(1);
        if !wfi_active && self.isr_depth == 0 && self.switch_pending {
            self.switch_pending = false;
            true
        } else {
            false
        }
    }

    /// コンテキストスイッチを要求する。
    /// スレッドコンテキスト（`isr_depth == 0`）であれば即時スイッチすべき（`true`）、
    /// ISR 内であれば出口まで遅延する（`false`）ことを返す。
    #[inline]
    pub fn request_switch(&mut self) -> bool {
        if self.isr_depth == 0 {
            self.switch_pending = false;
            true
        } else {
            self.switch_pending = true;
            false
        }
    }
}

/// `AvrArch::pend_context_switch()` から呼び出されるターゲット固有ディスパッチ状態。
struct GlobalAvrSwitchCell {
    state: core::cell::UnsafeCell<AvrSwitchState>,
    wfi_depth: core::cell::UnsafeCell<u8>,
    yield_hook: core::cell::UnsafeCell<Option<fn()>>,
}

// SAFETY: すべてのアクセスは `AvrArch::with_critical`（AVR では `cli`、ホストでは単体検証）で保護される。
unsafe impl Sync for GlobalAvrSwitchCell {}

static GLOBAL_AVR_SWITCH: GlobalAvrSwitchCell = GlobalAvrSwitchCell {
    state: core::cell::UnsafeCell::new(AvrSwitchState::new()),
    wfi_depth: core::cell::UnsafeCell::new(0),
    yield_hook: core::cell::UnsafeCell::new(None),
};

/// スレッドコンテキストからの即時コンテキストスイッチ関数（`avr_yield_trampoline` 等）を登録する。
pub fn set_avr_yield_hook(hook: Option<fn()>) {
    AvrArch::with_critical(|| {
        // SAFETY: クリティカルセクション内で排他的にフックを更新する。
        unsafe {
            *GLOBAL_AVR_SWITCH.yield_hook.get() = hook;
        }
    });
}

/// ISR 突入時に呼び出し、`pend_context_switch()` による ISR 中の誤った即時 `yield` を抑止する。
#[inline]
pub fn avr_enter_isr() {
    AvrArch::with_critical(|| {
        // SAFETY: クリティカルセクション内で排他アクセスする。
        unsafe {
            (*GLOBAL_AVR_SWITCH.state.get()).enter_isr();
        }
    });
}

/// 最外周の ISR を抜ける時に、遅延コンテキストスイッチを実行するか返す。
/// `sleep` を解除した ISR でも深度を戻し、切替要求は最外周の `exit_wfi_critical` まで残す。
#[inline]
pub fn avr_exit_isr_should_switch() -> bool {
    AvrArch::with_critical(|| {
        // SAFETY: クリティカルセクション内で排他アクセスする。
        unsafe {
            let wfi_active = *GLOBAL_AVR_SWITCH.wfi_depth.get() != 0;
            (*GLOBAL_AVR_SWITCH.state.get()).exit_isr(wfi_active)
        }
    })
}

/// テスト・デバッグ用：現在の遅延コンテキストスイッチ要求状態を読み取る。
#[inline]
pub fn avr_is_switch_pending() -> bool {
    AvrArch::with_critical(|| {
        // SAFETY: クリティカルセクション内で排他アクセスする。
        unsafe { (*GLOBAL_AVR_SWITCH.state.get()).switch_pending }
    })
}

/// ATmega4809（16-bit ワードアドレス `PC`、32 本汎用レジスタ）向けの初期タスクスタックフレーム（35 バイト）を構築する。
///
/// スタック配置（上位アドレス `stack_top - 1` → 下位アドレス方向、`push` ポストデクリメント準拠）：
/// - `top - 1`: `PC_L` (`entry_word_addr & 0xFF`)
/// - `top - 2`: `PC_H` (`(entry_word_addr >> 8) & 0xFF`)
/// - `top - 3`: `r0` (`0`)
/// - `top - 4`: `SREG` (`0x80`: グローバル割り込み許可 `I=1`)
/// - `top - 5`: `r1` (`0`: GCC / LLVM AVR ABI `__zero_reg__`)
/// - `top - 6 .. top - 35`: `r2 .. r31`（第1引数 `r24 = arg0 & 0xFF`, `r25 = arg0 >> 8`）
///
/// 返却される `TaskStackInit.initial_sp` は `r31` の 1 バイト下（`stack_top - 36`）を指し、
/// 復帰シーケンス（`pop r31 .. pop r0; reti`）で正確にタスク先頭へ遷移する。
pub fn init_avr_mega0_stack_with_cushion(
    stack_bytes: &mut [u8],
    entry_word_addr: u16,
    arg0: u16,
    guard_cushion_bytes: usize,
) -> Result<TaskStackInit, ArchError> {
    // 初期フレーム 35B ＋ ポストデクリメント SP 用の 1B 空きスロット ＝ 最低 36B ＋ クッションを要求
    let min_required = guard_cushion_bytes
        .checked_add(AVR_INITIAL_FRAME_BYTES + 1)
        .ok_or(ArchError::StackTooSmall)?;
    if stack_bytes.len() < min_required {
        return Err(ArchError::StackTooSmall);
    }

    let base_addr = stack_bytes.as_ptr() as usize;
    let total_len = stack_bytes.len();
    let stack_top = base_addr
        .checked_add(total_len)
        .ok_or(ArchError::StackTooSmall)?;
    let stack_limit = base_addr
        .checked_add(guard_cushion_bytes)
        .ok_or(ArchError::StackTooSmall)?;

    let frame_start = total_len - AVR_INITIAL_FRAME_BYTES;
    let initial_sp = base_addr + frame_start - 1;

    if stack_limit > initial_sp {
        return Err(ArchError::StackTooSmall);
    }

    // 未使用スタック領域（SP 位置を含む下端まで）を 0xA5 でカナリアペイント
    for byte in &mut stack_bytes[..frame_start] {
        *byte = STACK_PAINT_CANARY_BYTE;
    }

    let frame = &mut stack_bytes[frame_start..total_len];
    for byte in frame.iter_mut() {
        *byte = 0;
    }

    // `frame[0]` = r31, ..., `frame[31 - k]` = r_k (2 <= k <= 31)
    frame[31 - 24] = (arg0 & 0xFF) as u8; // r24 (第1引数下位バイト)
    frame[31 - 25] = ((arg0 >> 8) & 0xFF) as u8; // r25 (第1引数上位バイト)
    frame[30] = 0; // r1 (__zero_reg__ = 0 厳守)
    frame[31] = AVR_SREG_I; // SREG (I=1: 割り込み許可状態でタスク起動)
    frame[32] = 0; // r0
    frame[33] = ((entry_word_addr >> 8) & 0xFF) as u8; // PC_H (RET/RETI が先に pop)
    frame[34] = (entry_word_addr & 0xFF) as u8; // PC_L (RET/RETI が次に pop)

    Ok(TaskStackInit::new_painted(initial_sp, stack_limit, stack_top))
}

/// AVR コンテキスト退避済みスタックポインタ（`r31` の 1 バイト下）から復帰予定の 16-bit ワード `PC` を読み取る。
///
/// # Safety
/// `saved_sp` は `init_avr_mega0_stack_with_cushion` または AVR コンテキスト退避シーケンスで構築された
/// 有効な 35 バイト退避フレームの直下（`&frame[0] - 1`）を指していること。
#[inline]
pub unsafe fn inspect_avr_saved_pc(saved_sp: usize) -> u16 {
    if saved_sp == 0 {
        return 0;
    }
    let ptr = saved_sp as *const u8;
    // SAFETY: `saved_sp + 1` が `frame[0]` (r31) であり、`+34` が `PC_H`、`+35` が `PC_L`。
    unsafe {
        let pc_h = core::ptr::read_volatile(ptr.add(34)) as u16;
        let pc_l = core::ptr::read_volatile(ptr.add(35)) as u16;
        (pc_h << 8) | pc_l
    }
}

/// 8-bit AVR（ATmega4809 / megaAVR 0-series）向け [`Arch`] 実装。
pub struct AvrArch;

impl Arch for AvrArch {
    type InterruptState = u8;
    const STACK_ALIGNMENT: usize = 1;
    const INITIAL_FRAME_BYTES: usize = AVR_INITIAL_FRAME_BYTES;

    #[inline]
    fn enter_critical() -> Self::InterruptState {
        #[cfg(target_arch = "avr")]
        {
            let sreg: u8;
            // SAFETY: SREG (I/O 0x3F) を読み取り直後に cli で全割り込みを遮断する。
            unsafe {
                core::arch::asm!(
                    "in {sreg}, 0x3F",
                    "cli",
                    sreg = out(reg) sreg,
                    options(nomem, nostack, preserves_flags)
                );
            }
            sreg
        }
        #[cfg(not(target_arch = "avr"))]
        {
            0
        }
    }

    #[inline]
    fn exit_critical(saved_sreg: Self::InterruptState) {
        #[cfg(target_arch = "avr")]
        {
            // SAFETY: enter_critical 時点の SREG（I ビットを含む）を復元する。
            unsafe {
                core::arch::asm!(
                    "out 0x3F, {sreg}",
                    sreg = in(reg) saved_sreg,
                    options(nomem, nostack)
                );
            }
        }
        #[cfg(not(target_arch = "avr"))]
        {
            let _ = saved_sreg;
        }
    }

    #[inline]
    fn disable_all_interrupts() {
        #[cfg(target_arch = "avr")]
        {
            // SAFETY: 緊急停止・パニック向けにグローバル割り込みを無条件遮断する。
            unsafe {
                core::arch::asm!("cli", options(nomem, nostack, preserves_flags));
            }
        }
    }

    #[inline]
    fn enter_wfi_critical() -> Self::InterruptState {
        let saved_sreg = Self::enter_critical();
        // SAFETY: 割り込みマスク済みクリティカルセクション内で排他アクセスする。
        unsafe {
            let depth = GLOBAL_AVR_SWITCH.wfi_depth.get();
            *depth = (*depth).saturating_add(1);
        }
        saved_sreg
    }

    #[inline]
    fn exit_wfi_critical(saved_sreg: Self::InterruptState) {
        let deferred_hook = Self::with_critical(|| {
            // SAFETY: クリティカルセクション内で深度減算と保留スイッチ要求の取り出しを行う。
            unsafe {
                let depth = GLOBAL_AVR_SWITCH.wfi_depth.get();
                *depth = (*depth).saturating_sub(1);
                let st = &mut *GLOBAL_AVR_SWITCH.state.get();
                if *depth == 0 && st.isr_depth == 0 && st.switch_pending {
                    st.switch_pending = false;
                    *GLOBAL_AVR_SWITCH.yield_hook.get()
                } else {
                    None
                }
            }
        });
        Self::exit_critical(saved_sreg);
        if let Some(yield_fn) = deferred_hook {
            yield_fn();
        }
    }

    #[inline]
    fn pend_context_switch() {
        let immediate_hook = Self::with_critical(|| {
            // SAFETY: クリティカルセクション内で状態遷移と登録済みフックを取得する。
            unsafe {
                let st = &mut *GLOBAL_AVR_SWITCH.state.get();
                if *GLOBAL_AVR_SWITCH.wfi_depth.get() > 0 {
                    st.switch_pending = true;
                    None
                } else if st.request_switch() {
                    *GLOBAL_AVR_SWITCH.yield_hook.get()
                } else {
                    None
                }
            }
        });
        if let Some(yield_fn) = immediate_hook {
            yield_fn();
        }
    }

    #[inline]
    fn wait_for_interrupt() {
        #[cfg(target_arch = "avr")]
        {
            // SAFETY: `sleep` 命令は次の割り込み発生まで CPU コアを省電力待機させる。
            unsafe {
                core::arch::asm!("sleep", options(nomem, nostack, preserves_flags));
            }
        }
        #[cfg(not(target_arch = "avr"))]
        {
            core::hint::spin_loop();
        }
    }

    #[inline]
    fn wait_for_interrupt_in_critical() {
        #[cfg(target_arch = "avr")]
        {
            // SAFETY: AVR では `sei` の直後 1 命令（`sleep`）は割り込み挿入前に原子的に実行される。
            // 復帰直後に `cli` で再度割り込みを遮断し、呼び出し元のクリティカルセクション状態を維持する。
            unsafe {
                core::arch::asm!("sei", "sleep", "cli", options(nomem, nostack));
            }
        }
        #[cfg(not(target_arch = "avr"))]
        {
            core::hint::spin_loop();
        }
    }

    #[inline]
    fn supports_mpu() -> bool {
        false
    }

    #[inline]
    fn configure_mpu(_regions: &[MpuRegion]) -> Result<(), ArchError> {
        Err(ArchError::MpuUnsupported)
    }

    fn init_task_stack(
        stack_bytes: &mut [u8],
        entry_fn: usize,
        arg0: usize,
        _exit_fn: usize,
        guard_cushion_bytes: usize,
    ) -> Result<TaskStackInit, ArchError> {
        init_avr_mega0_stack_with_cushion(
            stack_bytes,
            entry_fn as u16,
            arg0 as u16,
            guard_cushion_bytes,
        )
    }

    unsafe fn scan_stack_peak_used(stack_limit: usize, stack_top: usize) -> usize {
        // SAFETY: 呼び出し元が `[stack_limit .. stack_top)` の有効性を保証している。
        unsafe { scan_painted_stack_peak_used_bytes(stack_limit, stack_top) }
    }
}

/// ATmega4809（AVRxt）向け 32 レジスタ全退避／復帰コンテキストスイッチおよび初回起動トランポリンを生成するマクロ。
///
/// - `$on_switch`: `extern "C" fn(saved_sp: usize) -> usize`（`KernelCell::on_context_switch` をラップして次タスクの `SP` を返す）
/// - 生成シンボル：
///   - `pub unsafe extern "C" fn __sunshow_avr_restore_context() -> !`：共通 32 レジスタ復元＋`AVRxt` 互換 `sei; reti` / `reti` 復帰部
///   - `pub unsafe extern "C" fn __sunshow_avr_yield()`：スレッドコンテキストからの協調的／自発的コンテキストスイッチ
///   - `pub unsafe extern "C" fn __sunshow_avr_start_first_task(initial_sp: usize) -> !`：初回タスク起動
///
/// ATmega4809（AVRxt `CPUINT`）では `reti` 命令が `SREG.I` を変更せず、`CPUINT.STATUS.LVL0EX`（実行中割り込みレベル）のみを解除する。
/// そのため復帰時は保存済み `SREG` の `I` ビット（Bit 7）を検査し、
/// - 割り込み許可タスク（`I=1`）：`clt; bld r0, 7` で `I=0` のままフラグを `SREG` へ復元 → `pop r0` → `sei; reti`
///   （AVR 仕様上 `sei` 直後の 1 命令 `reti` 完了まで割り込みは遅延されるため、`r0` 復元〜PC 復帰が完全にアトミック）
/// - 割り込み禁止タスク（`I=0`）：`out 0x3F, r0` → `pop r0` → `reti`（`LVL0EX` を解除しつつ `SREG.I=0` を厳密維持）
/// として、スレッド発スイッチ・ISR 発プリエンプションの双方で `SREG.I` と `CPUINT.STATUS.LVL0EX` の整合性を保つ。
#[macro_export]
macro_rules! define_avr_mega0_switch {
    (
        on_switch: $on_switch:path $(,)?
    ) => {
        #[cfg(target_arch = "avr")]
        #[unsafe(no_mangle)]
        extern "C" fn __sunshow_avr_dispatch_trampoline(saved_sp: usize) -> usize {
            $on_switch(saved_sp)
        }

        /// AVRxt（ATmega4809）共通 32 レジスタ・`SREG` 復元および `CPUINT` 互換復帰シーケンス。
        #[cfg(target_arch = "avr")]
        #[unsafe(naked)]
        #[unsafe(no_mangle)]
        pub unsafe extern "C" fn __sunshow_avr_restore_context() -> ! {
            core::arch::naked_asm!(
                "pop  r31",
                "pop  r30",
                "pop  r29",
                "pop  r28",
                "pop  r27",
                "pop  r26",
                "pop  r25",
                "pop  r24",
                "pop  r23",
                "pop  r22",
                "pop  r21",
                "pop  r20",
                "pop  r19",
                "pop  r18",
                "pop  r17",
                "pop  r16",
                "pop  r15",
                "pop  r14",
                "pop  r13",
                "pop  r12",
                "pop  r11",
                "pop  r10",
                "pop  r9",
                "pop  r8",
                "pop  r7",
                "pop  r6",
                "pop  r5",
                "pop  r4",
                "pop  r3",
                "pop  r2",
                "pop  r1",
                "pop  r0",
                "sbrs r0, 7",
                "rjmp 2f",
                // r0 は下位レジスタのため andi 不可。clt + bld r0, 7 で他 7 ビットを保持したまま I ビットのみ 0 化する。
                "clt",
                "bld  r0, 7",
                "out  0x3F, r0",
                "pop  r0",
                // AVR 仕様により sei 直後の 1 命令 (reti) が完了するまで割り込みは遅延される。
                "sei",
                "reti",
                "2:",
                "out  0x3F, r0",
                "pop  r0",
                // AVRxt では reti は SREG.I を変更せず CPUINT.STATUS.LVL0EX のみ解除する。
                "reti",
            );
        }

        /// AVR スレッドコンテキストからの 32 レジスタ全退避・`SP` 切替・復帰トランポリン。
        #[cfg(target_arch = "avr")]
        #[unsafe(naked)]
        #[unsafe(no_mangle)]
        pub unsafe extern "C" fn __sunshow_avr_yield() {
            core::arch::naked_asm!(
                // 1. 汎用レジスタ r0..r31 および SREG をタスクスタックへ退避（CALL により PC は積載済み）
                "push r0",
                "in   r0, 0x3F",
                "cli",
                "push r0",
                "push r1",
                "clr  r1",
                "push r2",
                "push r3",
                "push r4",
                "push r5",
                "push r6",
                "push r7",
                "push r8",
                "push r9",
                "push r10",
                "push r11",
                "push r12",
                "push r13",
                "push r14",
                "push r15",
                "push r16",
                "push r17",
                "push r18",
                "push r19",
                "push r20",
                "push r21",
                "push r22",
                "push r23",
                "push r24",
                "push r25",
                "push r26",
                "push r27",
                "push r28",
                "push r29",
                "push r30",
                "push r31",
                // 2. 現在の SP (r25:r24) を渡して Rust スケジューラから次タスクの SP (r25:r24) を取得
                "in   r24, 0x3D",
                "in   r25, 0x3E",
                "call __sunshow_avr_dispatch_trampoline",
                // 3. 次タスクの SP を SPL/SPH へロード（割り込み禁止下のため安全）
                "out  0x3D, r24",
                "out  0x3E, r25",
                // 4. 共通コンテキスト復元シーケンスへ遷移
                "jmp  __sunshow_avr_restore_context",
            );
        }

        /// 初回タスクの `initial_sp` を `SPL/SPH` にロードしてマルチタスク実行を開始する。
        #[cfg(target_arch = "avr")]
        #[unsafe(naked)]
        #[unsafe(no_mangle)]
        pub unsafe extern "C" fn __sunshow_avr_start_first_task(_initial_sp: usize) -> ! {
            core::arch::naked_asm!(
                "cli",
                "out  0x3D, r24",
                "out  0x3E, r25",
                "jmp  __sunshow_avr_restore_context",
            );
        }
    };
}

/// ATmega4809（AVRxt）向け プリエンプティブ割り込みベクタ（`TCB0_INT` 等）を生成するマクロ。
///
/// `extern "avr-interrupt"` から `__sunshow_avr_yield()` を呼ぶ二重退避を避け、
/// `__sunshow_avr_yield` と同一の 35 バイト退避フレームを 1 回だけ積んだ上で Rust 側 ISR 本体を呼び出し、
/// 戻り値が非 0（スイッチ要求あり）の場合のみ `SP` を切り替えて `__sunshow_avr_restore_context` で `reti` 復帰する。
///
/// - `$vector_symbol`: `avr-libc` 既定のベクタシンボル名（例：`"__vector_12"` = `TCB0_INT`）
/// - `$isr_fn`: Rust 関数パス（シグネチャ `fn() -> bool`：スイッチ要なら `true`）
#[macro_export]
macro_rules! define_avr_mega0_preemptive_isr {
    (
        vector: $vector_symbol:literal,
        rust_fn: $rust_fn:ident,
        handler: $handler:path $(,)?
    ) => {
        #[cfg(target_arch = "avr")]
        #[unsafe(no_mangle)]
        extern "C" fn $rust_fn() -> u8 {
            if $handler() { 1 } else { 0 }
        }

        #[cfg(target_arch = "avr")]
        #[unsafe(naked)]
        #[unsafe(export_name = $vector_symbol)]
        pub unsafe extern "C" fn __sunshow_avr_preemptive_isr_entry() {
            core::arch::naked_asm!(
                // 1. __sunshow_avr_yield と 100% 同一の 35B コンテキストフレームを 1 回だけ積む
                "push r0",
                "in   r0, 0x3F",
                "cli",
                "push r0",
                "push r1",
                "clr  r1",
                "push r2",
                "push r3",
                "push r4",
                "push r5",
                "push r6",
                "push r7",
                "push r8",
                "push r9",
                "push r10",
                "push r11",
                "push r12",
                "push r13",
                "push r14",
                "push r15",
                "push r16",
                "push r17",
                "push r18",
                "push r19",
                "push r20",
                "push r21",
                "push r22",
                "push r23",
                "push r24",
                "push r25",
                "push r26",
                "push r27",
                "push r28",
                "push r29",
                "push r30",
                "push r31",
                // 2. Rust ISR 本体を実行（戻り値 r24 != 0 ならプリエンプティブ切替）
                concat!("call ", stringify!($rust_fn)),
                "tst  r24",
                "breq 1f",
                "in   r24, 0x3D",
                "in   r25, 0x3E",
                "call __sunshow_avr_dispatch_trampoline",
                "out  0x3D, r24",
                "out  0x3E, r25",
                "1:",
                "jmp  __sunshow_avr_restore_context",
            );
        }
    };
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn avr_mega0_initial_stack_frame_layout_and_canary_scan() {
        let mut tiny = [0u8; 32];
        assert_eq!(
            init_avr_mega0_stack_with_cushion(&mut tiny, 0x1234, 0, 0),
            Err(ArchError::StackTooSmall)
        );

        let mut stack = [0xEEu8; 128];
        let entry_word_addr: u16 = 0x1A2B;
        let arg0: u16 = 0x4809;
        let init = init_avr_mega0_stack_with_cushion(&mut stack, entry_word_addr, arg0, 8).unwrap();

        let base = stack.as_ptr() as usize;
        assert_eq!(init.stack_limit, base + 8);
        assert_eq!(init.stack_top, base + 128);
        // 35B フレームの直下 (ポストデクリメント SP) を指すこと
        assert_eq!(init.initial_sp, base + (128 - AVR_INITIAL_FRAME_BYTES) - 1);

        // 退避フレーム内容の厳密検証（PC ビッグエンディアン・SREG=0x80・r1=0・r24/r25=arg0）
        let frame_start = 128 - AVR_INITIAL_FRAME_BYTES;
        let frame = &stack[frame_start..128];
        assert_eq!(frame[34], 0x2B); // PC_L
        assert_eq!(frame[33], 0x1A); // PC_H
        assert_eq!(frame[32], 0x00); // r0
        assert_eq!(frame[31], AVR_SREG_I); // SREG (I=1)
        assert_eq!(frame[30], 0x00); // r1 (__zero_reg__)
        assert_eq!(frame[31 - 24], 0x09); // r24 = arg0 low
        assert_eq!(frame[31 - 25], 0x48); // r25 = arg0 high

        // `inspect_avr_saved_pc` で元の 16-bit ワード PC が正確に復元されること
        // SAFETY: `init.initial_sp` は `stack` 内の有効な 35B フレーム直下を指す。
        let recovered_pc = unsafe { inspect_avr_saved_pc(init.initial_sp) };
        assert_eq!(recovered_pc, entry_word_addr);

        // 初期状態では未使用領域が 0xA5 で塗られ、バイト単位水位計測が 35B を返すこと
        // SAFETY: `init.stack_limit .. init.stack_top` は `stack` 内の有効範囲。
        let peak0 = unsafe { AvrArch::scan_stack_peak_used(init.stack_limit, init.stack_top) };
        assert_eq!(peak0, AVR_INITIAL_FRAME_BYTES);

        // 非 4B 整列の 1 バイト消費（深さ 51B）も正確に検出されること
        unsafe {
            core::ptr::write_volatile((init.stack_top - 51) as *mut u8, 0x77);
        }
        let peak1 = unsafe { AvrArch::scan_stack_peak_used(init.stack_limit, init.stack_top) };
        assert_eq!(peak1, 51);
    }

    #[test]
    fn avr_switch_state_defers_in_isr_and_fires_on_outermost_exit() {
        let mut st = AvrSwitchState::new();
        // スレッドコンテキスト（深度 0）では即時スイッチ
        assert!(st.request_switch());
        assert!(!st.switch_pending);

        // ISR ネスト中は遅延フラグのみ立て、最外周 ISR 脱出時のみ true を返す
        st.enter_isr();
        st.enter_isr();
        assert!(!st.request_switch());
        assert!(st.switch_pending);
        assert!(!st.exit_isr_should_switch()); // まだ深度 1
        assert!(st.exit_isr_should_switch()); // 深度 0 到達で発火！
        assert!(!st.switch_pending);
    }

    #[test]
    fn avr_wfi_critical_defers_pend_switch_until_after_exit() {
        use core::sync::atomic::{AtomicUsize, Ordering};
        static YIELD_CALLS: AtomicUsize = AtomicUsize::new(0);
        fn test_yield() {
            YIELD_CALLS.fetch_add(1, Ordering::SeqCst);
        }

        YIELD_CALLS.store(0, Ordering::SeqCst);
        set_avr_yield_hook(Some(test_yield));

        // sei; sleep; cli の sleep を解除した ISR が切替を要求しても、Idle へ戻す。
        let saved = AvrArch::enter_wfi_critical();
        avr_enter_isr();
        AvrArch::pend_context_switch();
        assert!(!avr_exit_isr_should_switch());
        assert!(avr_is_switch_pending());
        assert_eq!(YIELD_CALLS.load(Ordering::SeqCst), 0);

        // ネスト中もまだ遅延されること
        let nested = AvrArch::enter_wfi_critical();
        AvrArch::pend_context_switch();
        AvrArch::exit_wfi_critical(nested);
        assert!(avr_is_switch_pending());
        assert_eq!(YIELD_CALLS.load(Ordering::SeqCst), 0);

        // 最外周の exit_wfi_critical 後に 1 回だけ実行されること
        AvrArch::exit_wfi_critical(saved);
        assert!(!avr_is_switch_pending());
        assert_eq!(YIELD_CALLS.load(Ordering::SeqCst), 1);

        // WFI 区間外では従来どおり、最外周 ISR の復帰時に切り替える。
        avr_enter_isr();
        AvrArch::pend_context_switch();
        assert!(avr_exit_isr_should_switch());
        assert!(!avr_is_switch_pending());
        assert_eq!(YIELD_CALLS.load(Ordering::SeqCst), 1);

        set_avr_yield_hook(None);
    }
}
