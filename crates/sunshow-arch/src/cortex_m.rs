//! ARM Cortex-M（ARMv6-M / v7E-M / v8-M）向けベアメタル起動・SysTick・PendSV コンテキストスイッチ層。
//!
//! - ベクタテーブル構造（`VectorTable`）と例外ハンドラフック
//! - SysTick タイマ計算・レジスタ初期化（`SysTickConfig`）
//! - PendSV コンテキストスイッチ交換ブリッジ（`SwitchBridge`）および ARM インラインアセンブリ

use crate::armv8m_mpu::TaskMpuSlots;
use crate::{Arch, ArchError, CortexMArch, PrivilegeLevel, TicklessClock};
use core::cell::UnsafeCell;

/// SysTick レジスタブロック（`0xE000_E010`、Cortex-M 全世代共通）。
#[repr(C)]
pub struct SysTickRegs {
    pub csr: u32,
    pub rvr: u32,
    pub cvr: u32,
    pub calib: u32,
}

impl SysTickRegs {
    pub const BASE_ADDR: usize = 0xE000_E010;

    /// プロセッサクロック（`core_clock_hz`）と目標ティック周波数（`tick_hz`）から
    /// 24bit リロード値を安全に計算する（範囲外は `Err(ArchError::InvalidClock)`）。
    pub const fn compute_reload(core_clock_hz: u32, tick_hz: u32) -> Result<u32, ArchError> {
        if tick_hz == 0 || core_clock_hz < tick_hz {
            return Err(ArchError::InvalidClock);
        }
        let ticks = core_clock_hz / tick_hz;
        if ticks == 0 || ticks > 0x0100_0000 {
            return Err(ArchError::InvalidClock);
        }
        Ok(ticks - 1)
    }

    /// 指定されたレジスタベースに対して SysTick を初期化・開始する。
    ///
    /// # Safety
    /// `regs` は有効な `SysTickRegs`（実機では `0xE000_E010`、テストでは模擬メモリ）を指す必要がある。
    pub unsafe fn init_at(
        regs: *mut Self,
        core_clock_hz: u32,
        tick_hz: u32,
    ) -> Result<u32, ArchError> {
        let reload = Self::compute_reload(core_clock_hz, tick_hz)?;
        const CSR_ENABLE: u32 = 1 << 0;
        const CSR_TICKINT: u32 = 1 << 1;
        const CSR_CLKSOURCE_CPU: u32 = 1 << 2;

        // SAFETY: 呼び出し元が有効なレジスタアドレスを保証している。
        unsafe {
            core::ptr::write_volatile(&raw mut (*regs).csr, 0);
            core::ptr::write_volatile(&raw mut (*regs).rvr, reload);
            core::ptr::write_volatile(&raw mut (*regs).cvr, 0);
            core::ptr::write_volatile(
                &raw mut (*regs).csr,
                CSR_CLKSOURCE_CPU | CSR_TICKINT | CSR_ENABLE,
            );
        }
        Ok(reload)
    }
}

/// Cortex-M `SysTick`（24-bit ダウンカウンタ）を用いた動的インターバル抑制（Tickless Idle）コントローラ。
///
/// - アイドル時に最長 `0x00FF_FFFF / cycles_per_tick` ティックまで `SysTick` 割り込みを動的抑制して省電力 `WFI` 滞在時間を最大化する。
/// - 外部割り込み（UART / GPIO 等）による途中早期起床時も `CVR` の消費サイクルとサブティック端数を正確に積算し、長期時刻ドリフトを防ぐ。
/// - カウンタ満了起床時は `SCB->ICSR.PENDSTCLR` で保留 `SysTick` 例外を消去し、`advance_ticks` との二重加算を防止する。
pub struct SysTickTickless {
    regs: *mut SysTickRegs,
    icsr: *mut u32,
    cycles_per_tick: u32,
    reload_1tick: u32,
    max_suppress_ticks: u64,
    armed_reload: Option<u32>,
    subtick_accum_cycles: u32,
}

// SAFETY: Idle タスク（または単一の省電力制御コンテキスト）および割り込みマスク下でのみ操作される。
unsafe impl Send for SysTickTickless {}

impl SysTickTickless {
    pub const SCB_ICSR_ADDR: usize = 0xE000_ED04;
    pub const CSR_ENABLE: u32 = 1 << 0;
    pub const CSR_TICKINT: u32 = 1 << 1;
    pub const CSR_CLKSOURCE_CPU: u32 = 1 << 2;
    pub const CSR_COUNTFLAG: u32 = 1 << 16;
    pub const ICSR_PENDSTCLR: u32 = 1 << 25;

    /// Cortex-M 実機 MMIO アドレス（`SysTick = 0xE000_E010`, `ICSR = 0xE000_ED04`）で Tickless コントローラを構成する。
    ///
    /// # Safety
    /// Cortex-M 特権モードから呼び出し、`SysTick` レジスタが有効であること。
    pub unsafe fn new_hardware(core_clock_hz: u32, tick_hz: u32) -> Result<Self, ArchError> {
        // SAFETY: Cortex-M アーキテクチャ標準の固定 PPB アドレスを渡す。
        unsafe {
            Self::new_at(
                SysTickRegs::BASE_ADDR as *mut SysTickRegs,
                Self::SCB_ICSR_ADDR as *mut u32,
                core_clock_hz,
                tick_hz,
            )
        }
    }

    /// 指定されたレジスタポインタ（実機またはホスト模擬メモリ）に対して Tickless コントローラを構成する。
    ///
    /// # Safety
    /// `regs` および `icsr` は有効な書き込み可能メモリを指していること。
    pub unsafe fn new_at(
        regs: *mut SysTickRegs,
        icsr: *mut u32,
        core_clock_hz: u32,
        tick_hz: u32,
    ) -> Result<Self, ArchError> {
        let reload_1tick = SysTickRegs::compute_reload(core_clock_hz, tick_hz)?;
        let cycles_per_tick = reload_1tick + 1;
        let max_suppress_ticks = (0x00FF_FFFFu32 / cycles_per_tick) as u64;
        Ok(Self {
            regs,
            icsr,
            cycles_per_tick,
            reload_1tick,
            max_suppress_ticks,
            armed_reload: None,
            subtick_accum_cycles: 0,
        })
    }

    #[inline]
    pub const fn cycles_per_tick(&self) -> u32 {
        self.cycles_per_tick
    }

    #[inline]
    pub const fn subtick_accum_cycles(&self) -> u32 {
        self.subtick_accum_cycles
    }
}

impl TicklessClock for SysTickTickless {
    #[inline]
    fn max_suppress_ticks(&self) -> u64 {
        self.max_suppress_ticks
    }

    fn arm_suppress_ticks(&mut self, requested_ticks: u64) -> u64 {
        if self.max_suppress_ticks < 2 || requested_ticks < 2 {
            self.armed_reload = None;
            return 0;
        }
        let clamped = if requested_ticks > self.max_suppress_ticks {
            self.max_suppress_ticks
        } else {
            requested_ticks
        };

        // SAFETY: 割り込みマスク下で先に CSR (COUNTFLAG Read-to-Clear) を読み取ってから SysTick を一時停止し、長周期 RVR を装填する。
        unsafe {
            let csr_pre = core::ptr::read_volatile(&raw const (*self.regs).csr);
            core::ptr::write_volatile(
                &raw mut (*self.regs).csr,
                Self::CSR_CLKSOURCE_CPU | Self::CSR_TICKINT,
            );
            let csr = csr_pre | core::ptr::read_volatile(&raw const (*self.regs).csr);
            let cvr = core::ptr::read_volatile(&raw const (*self.regs).cvr) & 0x00FF_FFFF;

            let already_elapsed = if (csr & Self::CSR_COUNTFLAG) != 0 {
                core::ptr::write_volatile(self.icsr, Self::ICSR_PENDSTCLR);
                self.cycles_per_tick
            } else if cvr > 0 && cvr <= self.reload_1tick {
                self.reload_1tick - cvr
            } else {
                0
            };
            self.subtick_accum_cycles = self.subtick_accum_cycles.saturating_add(already_elapsed);

            let total_budget = clamped * (self.cycles_per_tick as u64);
            let accum = self.subtick_accum_cycles as u64;
            if total_budget <= accum + 1 {
                // 蓄積分のみで既にデッドラインへ到達している場合は長周期スリープせず通常周期へ戻す
                core::ptr::write_volatile(&raw mut (*self.regs).rvr, self.reload_1tick);
                core::ptr::write_volatile(&raw mut (*self.regs).cvr, 0);
                core::ptr::write_volatile(
                    &raw mut (*self.regs).csr,
                    Self::CSR_CLKSOURCE_CPU | Self::CSR_TICKINT | Self::CSR_ENABLE,
                );
                self.armed_reload = None;
                return 0;
            }

            let net_cycles = (total_budget - accum).min(0x0100_0000) as u32;
            let new_reload = net_cycles - 1;
            self.armed_reload = Some(new_reload);

            core::ptr::write_volatile(&raw mut (*self.regs).rvr, new_reload);
            core::ptr::write_volatile(&raw mut (*self.regs).cvr, 0);
            core::ptr::write_volatile(
                &raw mut (*self.regs).csr,
                Self::CSR_CLKSOURCE_CPU | Self::CSR_TICKINT | Self::CSR_ENABLE,
            );
        }
        clamped
    }

    fn complete_sleep_and_restore(&mut self) -> u64 {
        let Some(programmed_reload) = self.armed_reload.take() else {
            return 0;
        };

        // SAFETY: WFI 起床直後（割り込みマスク中）に先に CSR.COUNTFLAG を読み取ってから SysTick を一時停止し、経過サイクルを逆算して通常周期へ戻す。
        let slept_cycles = unsafe {
            let csr_pre = core::ptr::read_volatile(&raw const (*self.regs).csr);
            core::ptr::write_volatile(
                &raw mut (*self.regs).csr,
                Self::CSR_CLKSOURCE_CPU | Self::CSR_TICKINT,
            );
            let csr = csr_pre | core::ptr::read_volatile(&raw const (*self.regs).csr);
            let cvr = core::ptr::read_volatile(&raw const (*self.regs).cvr) & 0x00FF_FFFF;

            let cycles = if (csr & Self::CSR_COUNTFLAG) != 0 {
                // カウンタ満了により SysTick ペンディングが立っているためクリアして二重加算を防止
                core::ptr::write_volatile(self.icsr, Self::ICSR_PENDSTCLR);
                let extra = if cvr > 0 && cvr <= programmed_reload {
                    programmed_reload - cvr
                } else {
                    0
                };
                (programmed_reload + 1).saturating_add(extra)
            } else if cvr == 0 {
                0
            } else {
                programmed_reload.saturating_sub(cvr)
            };

            core::ptr::write_volatile(&raw mut (*self.regs).rvr, self.reload_1tick);
            core::ptr::write_volatile(&raw mut (*self.regs).cvr, 0);
            core::ptr::write_volatile(
                &raw mut (*self.regs).csr,
                Self::CSR_CLKSOURCE_CPU | Self::CSR_TICKINT | Self::CSR_ENABLE,
            );
            cycles
        };

        let total = (self.subtick_accum_cycles as u64) + (slept_cycles as u64);
        let cpt = self.cycles_per_tick as u64;
        let elapsed_ticks = total / cpt;
        self.subtick_accum_cycles = (total % cpt) as u32;
        elapsed_ticks
    }
}

/// PendSV 例外ハンドラとカーネルスケジューラ間で PSP / 特権レベルを受け渡すブリッジ構造体。
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SwitchState {
    /// 現在実行中タスクの PSP 保存先（初回タスク起動前は `0`）。
    pub current_psp: usize,
    /// 次に実行するタスクの PSP。
    pub next_psp: usize,
    /// 次タスクの Cortex-M `CONTROL` レジスタ値（特権: `0b10`, 非特権: `0b11`）。
    pub next_control: u32,
    /// ARMv8-M (`PSPLIM`) 用のスタック下限アドレス。
    pub next_psplim: usize,
    /// 保留中の切替要求フラグ。
    pub switch_pending: bool,
}

impl SwitchState {
    pub const fn new() -> Self {
        Self {
            current_psp: 0,
            next_psp: 0,
            next_control: PrivilegeLevel::Privileged.cortex_m_control_bits(),
            next_psplim: 0,
            switch_pending: false,
        }
    }
}

impl Default for SwitchState {
    fn default() -> Self {
        Self::new()
    }
}

/// 割り込み安全なコンテキストスイッチ状態ホルダ。
pub struct ContextSwitchBridge {
    state: UnsafeCell<SwitchState>,
}

// SAFETY: すべてのアクセスはクリティカルセクション（割り込み無効化）内で直列化される。
unsafe impl Sync for ContextSwitchBridge {}

impl Default for ContextSwitchBridge {
    fn default() -> Self {
        Self::new()
    }
}

impl ContextSwitchBridge {
    pub const fn new() -> Self {
        Self {
            state: UnsafeCell::new(SwitchState::new()),
        }
    }

    /// 次のタスクへのコンテキストスイッチを予約し、PendSV を起票する。
    pub fn request_switch<A: Arch>(
        &self,
        next_psp: usize,
        privilege: PrivilegeLevel,
        stack_limit: usize,
    ) {
        A::with_critical(|| {
            // SAFETY: クリティカルセクション内で排他更新する。
            let s = unsafe { &mut *self.state.get() };
            s.next_psp = next_psp;
            s.next_control = privilege.cortex_m_control_bits();
            s.next_psplim = stack_limit;
            s.switch_pending = true;
        });
        A::pend_context_switch();
    }

    /// PendSV ハンドラ（またはホスト模擬テスト）から呼ばれ、旧 PSP を記録して新タスク状態を確定する。
    ///
    /// 戻り値: `(保存された旧タスクPSP [初回なら None], ロードすべき新PSP, 新CONTROL値, 新PSPLIM値)`
    pub fn complete_switch_in_isr(&self, interrupted_psp: usize) -> Option<(Option<usize>, usize, u32, usize)> {
        // SAFETY: PendSV 内（またはテストのクリティカルセクション内）から排他呼出される。
        let s = unsafe { &mut *self.state.get() };
        if !s.switch_pending {
            return None;
        }
        let prev = if s.current_psp == 0 {
            None
        } else {
            Some(interrupted_psp)
        };
        s.current_psp = s.next_psp;
        s.switch_pending = false;
        Some((prev, s.next_psp, s.next_control, s.next_psplim))
    }

    /// 現在のブリッジ状態のスナップショットを取得する。
    pub fn snapshot<A: Arch>(&self) -> SwitchState {
        A::with_critical(|| {
            // SAFETY: クリティカルセクション内でコピー取得する。
            unsafe { *self.state.get() }
        })
    }
}

/// Cortex-M 例外ベクタエントリ（通常ハンドラ、発散ハンドラ `-> !`、または予約 0）。
#[repr(C)]
#[derive(Clone, Copy)]
pub union VectorEntry {
    pub handler: unsafe extern "C" fn(),
    pub diverge: unsafe extern "C" fn() -> !,
    pub reserved: usize,
}

/// Cortex-M 例外・外部割り込みベクタテーブル（Flash 先頭 `.vector_table` 配置用）。
/// 15 個のコア例外と最大 96 個の外部ペリフェラル IRQ（STM32F4/U5 の主要 UART/Timer/DMA 等を網羅）を保持する。
#[repr(C)]
pub struct CortexMVectorTable {
    pub initial_msp: *const u32,
    pub exceptions: [VectorEntry; 15],
    pub external_irqs: [VectorEntry; 96],
}

// SAFETY: Flash 上の読み取り専用定数テーブルとして配置可能。
unsafe impl Sync for CortexMVectorTable {}

/// Cortex-M4F / Cortex-M33F 等の FPU コプロセッサ（CP10 / CP11）へのフルアクセスを有効化する。
/// ハードフロート ABI (`eabihf`) 使用時に未有効化のままだと `UsageFault (NOCP)` が起きるのを防ぐ。
/// FPU 非搭載ターゲット（Cortex-M0+ `thumbv6m-none-eabi` 等）では予約レジスタに触れない安全な no-op となる。
///
/// # Safety
/// Cortex-M 特権モードから呼び出すこと。
#[inline]
pub unsafe fn enable_fpu_coprocessor() {
    #[cfg(all(target_arch = "arm", target_abi = "eabihf"))]
    {
        // SCB->CPACR (0xE000_ED88): bits[23:20] = 0b1111 (CP10 & CP11 Full Access)
        const SCB_CPACR: *mut u32 = 0xE000_ED88 as *mut u32;
        // SAFETY: eabihf (ARMv7E-M / ARMv8-M Mainline FPU 搭載機) で CP10/11 を有効化する。
        unsafe {
            let val = core::ptr::read_volatile(SCB_CPACR) | (0xF << 20);
            core::ptr::write_volatile(SCB_CPACR, val);
            core::arch::asm!("dsb", "isb", options(nomem, nostack, preserves_flags));
        }
    }
}

/// ARMv7-M / ARMv8-M Mainline において `MemManage`・`BusFault`・`UsageFault` を `HardFault` へエスカレーションさせず
/// 個別ハンドラで精密捕捉できるよう `SCB->SHCSR` の有効化ビットをセットする（ARMv6-M / Baseline では no-op）。
///
/// # Safety
/// Cortex-M 特権モードから呼び出すこと。
#[inline]
pub unsafe fn enable_configurable_fault_handlers() {
    #[cfg(all(target_arch = "arm", sunshow_has_configurable_faults))]
    {
        const SCB_SHCSR: *mut u32 = 0xE000_ED24 as *mut u32;
        const ENABLE_ALL_FAULTS: u32 = (1 << 16) | (1 << 17) | (1 << 18); // MEM | BUS | USG
        // SAFETY: ARMv7-M / ARMv8-M Mainline の SCB->SHCSR に対する RMW。
        unsafe {
            let cur = core::ptr::read_volatile(SCB_SHCSR);
            core::ptr::write_volatile(SCB_SHCSR, cur | ENABLE_ALL_FAULTS);
            core::arch::asm!("dsb", "isb", options(nomem, nostack, preserves_flags));
        }
    }
}

/// NVIC（Nested Vectored Interrupt Controller）で指定番号 `irqn` (`0..96`) の外部割り込みを有効化する。
///
/// # Safety
/// 対応する割り込みハンドラおよびペリフェラル初期化が完了した状態で特権モードから呼び出すこと。
#[inline]
pub unsafe fn nvic_enable_irq(irqn: u8) {
    if irqn >= 96 {
        return;
    }
    #[cfg(target_arch = "arm")]
    {
        const NVIC_ISER_BASE: *mut u32 = 0xE000_E100 as *mut u32;
        let reg_idx = (irqn / 32) as usize;
        let bit = 1u32 << (irqn % 32);
        // SAFETY: NVIC ISER レジスタへの 1 書き込みは対象 IRQ のみを有効化し、0 ビットは無視される。
        unsafe {
            core::ptr::write_volatile(NVIC_ISER_BASE.add(reg_idx), bit);
        }
    }
}

/// NVIC で外部割り込み `irqn` (`0..96`) のハードウェア優先度 `priority` を設定する。
/// ARMv6-M（8-bit アクセス不可、32-bit ワードアクセス必須）と ARMv7-M / v8-M の双方と完全互換な 32-bit RMW を行う。
///
/// # Safety
/// Cortex-M 特権モードから呼び出すこと。
#[inline]
pub unsafe fn nvic_set_irq_priority(irqn: u8, priority: u8) -> Result<(), ArchError> {
    if irqn >= 96 {
        return Err(ArchError::InvalidIrq);
    }
    #[cfg(target_arch = "arm")]
    {
        const NVIC_IPR_BASE: *mut u32 = 0xE000_E400 as *mut u32;
        let word_idx = (irqn / 4) as usize;
        let byte_shift = ((irqn % 4) as u32) * 8;
        // SAFETY: クリティカルセクション内で 32-bit ワード単位の Read-Modify-Write を実行する。
        CortexMArch::with_critical(|| unsafe {
            let reg = NVIC_IPR_BASE.add(word_idx);
            let prev = core::ptr::read_volatile(reg) & !(0xFF << byte_shift);
            core::ptr::write_volatile(reg, prev | ((priority as u32) << byte_shift));
        });
    }
    let _ = priority;
    Ok(())
}

/// PendSV ハンドラから呼ばれる次タスク選択情報（`next_psp`, `next_control`, `next_psplim`, FPU/MPU 状態）。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NextTaskContext {
    pub next_psp: usize,
    pub next_control: u32,
    pub next_psplim: usize,
    /// 次タスクのスタック上に FPU 拡張フレーム（`S16..S31` + 26-word HW フレーム）が退避されているか。
    pub next_fpu_active: bool,
    /// 次タスクが非特権隔離タスクであり、動的 MPU リージョン切替が必要な場合のスロット設定。
    /// 特権タスクへのスイッチ時は `None` とすることで MPU レジスタ書き換えコストをゼロにする。
    pub next_mpu_slots: Option<TaskMpuSlots>,
}

/// Cortex-M `CFSR`（Configurable Fault Status Register）の主要ビット定義。
pub mod cfsr_bits {
    // MemManage Fault Status Register (bits[7:0])
    pub const MMFSR_IACCVIOL: u32 = 1 << 0;
    pub const MMFSR_DACCVIOL: u32 = 1 << 1;
    pub const MMFSR_MUNSTKERR: u32 = 1 << 3;
    pub const MMFSR_MSTKERR: u32 = 1 << 4;
    pub const MMFSR_MLSPERR: u32 = 1 << 5;
    pub const MMFSR_MMARVALID: u32 = 1 << 7;
    pub const MMFSR_MASK: u32 = 0x0000_00FF;

    // BusFault Status Register (bits[15:8])
    pub const BFSR_IBUSERR: u32 = 1 << 8;
    pub const BFSR_PRECISERR: u32 = 1 << 9;
    pub const BFSR_IMPRECISERR: u32 = 1 << 10;
    pub const BFSR_UNSTKERR: u32 = 1 << 11;
    pub const BFSR_STKERR: u32 = 1 << 12;
    pub const BFSR_LSPERR: u32 = 1 << 13;
    pub const BFSR_BFARVALID: u32 = 1 << 15;
    pub const BFSR_MASK: u32 = 0x0000_FF00;

    // UsageFault Status Register (bits[31:16])
    pub const UFSR_UNDEFINSTR: u32 = 1 << 16;
    pub const UFSR_INVSTATE: u32 = 1 << 17;
    pub const UFSR_INVPC: u32 = 1 << 18;
    pub const UFSR_NOCP: u32 = 1 << 19;
    pub const UFSR_STKOF: u32 = 1 << 20; // ARMv8-M PSPLIM/MSPLIM Stack Overflow
    pub const UFSR_UNALIGNED: u32 = 1 << 24;
    pub const UFSR_DIVBYZERO: u32 = 1 << 25;
    pub const UFSR_MASK: u32 = 0xFFFF_0000;
}

/// Cortex-M SCB フォルトステータスレジスタ（`CFSR` / `MMFAR` / `BFAR`）のスナップショット。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FaultStatusSnapshot {
    pub cfsr: u32,
    pub mmfar: u32,
    pub bfar: u32,
    pub current_psp: usize,
    pub stacked_pc: u32,
    pub stacked_lr: u32,
}

/// `PSP` 上のメモリを一切デリファレンスせず、特権 SCB レジスタ（`CFSR` / `MMFAR` / `BFAR`）と `PSP` 値のみを安全に取得して
/// `CFSR` のスティッキービットをクリアする。
///
/// 非特権タスクが不正・未マップな `PSP` を設定した状態で例外を起こした場合でも、カーネル側で先に [`PSP` 境界検査] を行ってから
/// スタックフレームを読み取ることで、特権フォルトハンドラ内の二重フォルト（Lockup）を完全に防ぐ。
///
/// # Safety
/// Cortex-M 特権 Handler モードから呼び出すこと。
pub unsafe fn capture_and_clear_fault_registers() -> FaultStatusSnapshot {
    #[cfg(target_arch = "arm")]
    {
        const SCB_CFSR: *mut u32 = 0xE000_ED28 as *mut u32;
        const SCB_MMFAR: *const u32 = 0xE000_ED34 as *const u32;
        const SCB_BFAR: *const u32 = 0xE000_ED38 as *const u32;

        let psp: usize;
        // SAFETY: 特権 Handler モードでのシステムレジスタ・SCB 読み書きのみを行い、PSP 先の RAM は参照しない。
        unsafe {
            core::arch::asm!(
                "mrs {0}, PSP",
                out(reg) psp,
                options(nomem, nostack, preserves_flags)
            );
            let cfsr = core::ptr::read_volatile(SCB_CFSR);
            let mmfar = core::ptr::read_volatile(SCB_MMFAR);
            let bfar = core::ptr::read_volatile(SCB_BFAR);
            core::ptr::write_volatile(SCB_CFSR, cfsr);

            FaultStatusSnapshot {
                cfsr,
                mmfar,
                bfar,
                current_psp: psp,
                stacked_pc: 0,
                stacked_lr: 0,
            }
        }
    }
    #[cfg(not(target_arch = "arm"))]
    {
        FaultStatusSnapshot {
            cfsr: 0,
            mmfar: 0,
            bfar: 0,
            current_psp: 0,
            stacked_pc: 0,
            stacked_lr: 0,
        }
    }
}

/// 境界検証済みの `psp` ハードウェア例外フレームから退避済み `(PC, LR)`（`[PSP + 24]`, `[PSP + 20]`）を読み取る。
///
/// # Safety
/// `psp` は最低 32 バイト（8 words）の有効かつ読み取り可能な 4 バイト整列例外フレーム先頭を指していること。
#[inline]
pub unsafe fn read_exception_pc_lr_at(psp: usize) -> (u32, u32) {
    let base = psp as *const u32;
    // SAFETY: 呼び出し元が psp .. psp + 32 の有効性を検証済み。
    unsafe {
        let lr = core::ptr::read_volatile(base.add(5));
        let pc = core::ptr::read_volatile(base.add(6));
        (pc, lr)
    }
}

/// `CFSR` にスタック退避失敗ビット（`STKOF` / `MSTKERR` / `STKERR`）が含まれているかを返す。
#[inline]
pub const fn fault_cfsr_has_stacking_error(cfsr: u32) -> bool {
    (cfsr & (cfsr_bits::UFSR_STKOF | cfsr_bits::MMFSR_MSTKERR | cfsr_bits::BFSR_STKERR)) != 0
}

/// Cortex-M ハードウェア例外ハンドラ（`MemManage` / `BusFault` / `UsageFault` 等）から現在の `CFSR`、`MMFAR`、`BFAR`、
/// およびタスク `PSP` 上の例外発生アドレス（`PC` / `LR`）を読み取り、`CFSR` のスティッキービットをクリアする。
///
/// タスクスタック境界／MPU 領域との照合を伴う安全な取得には [`capture_and_clear_fault_registers`] と
/// [`read_exception_pc_lr_at`] の組み合わせを推奨する。
///
/// # Safety
/// Cortex-M 特権 Handler モードから呼び出すこと。
pub unsafe fn capture_and_clear_fault_status() -> FaultStatusSnapshot {
    // SAFETY: 特権 Handler モードからの呼び出し契約をそのまま委譲する。
    let mut snap = unsafe { capture_and_clear_fault_registers() };
    if !fault_cfsr_has_stacking_error(snap.cfsr)
        && snap.current_psp != 0
        && (snap.current_psp & 0x3) == 0
    {
        // SAFETY: スタックエラービット非セットかつ 4 バイト整列 PSP。
        let (pc, lr) = unsafe { read_exception_pc_lr_at(snap.current_psp) };
        snap.stacked_pc = pc;
        snap.stacked_lr = lr;
    }
    snap
}

/// Handler モード（`HardFault` 等）から現在のタスク `PSP` と退避済み例外復帰 `PC`（`[PSP + 24]`）を読み取る。
///
/// # Safety
/// Cortex-M 特権 Handler モードから呼び出すこと。
#[inline]
pub unsafe fn read_active_psp_and_pc() -> (usize, u32) {
    #[cfg(target_arch = "arm")]
    {
        let psp: usize;
        // SAFETY: 特権 Handler モードでの PSP 読み取りと 4 バイト整列確認後のフレーム参照。
        unsafe {
            core::arch::asm!(
                "mrs {0}, PSP",
                out(reg) psp,
                options(nomem, nostack, preserves_flags)
            );
            let stacked_pc = if psp != 0 && (psp & 0x3) == 0 {
                core::ptr::read_volatile((psp as *const u32).add(6))
            } else {
                0
            };
            (psp, stacked_pc)
        }
    }
    #[cfg(not(target_arch = "arm"))]
    {
        (0, 0)
    }
}

/// `SVCall` 例外フレームから抽出された 4 引数システムコール要求（`R0 = id, R1 = arg0, R2 = arg1, R3 = arg2`）。
///
/// 32-bit ARM 実機では `usize == u32` でレジスタ幅と 1:1 一致し、
/// 64-bit ホスト単体テストでは実メモリポインタを引数に渡して境界検査とデータ転送を直接検証できる。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SvcallFrame {
    pub id: u32,
    pub arg0: usize,
    pub arg1: usize,
    pub arg2: usize,
}

/// ハードウェア例外フレームの最小バイト長（8 words = 32 bytes）。
pub const CORTEX_M_EXCEPTION_FRAME_BYTES: usize = 32;

/// `SVCall` 例外ハンドラ内で現在のタスク `PSP` を取得する（4 バイト整列かつ非ゼロの場合のみ `Some(psp)`）。
///
/// 非特権タスクからの呼び出し時は、スタック上の値をデリファレンスする前にこの `psp` 範囲に対して
/// MPU 境界検査を実行することで、悪意ある不正 `PSP` 設定によるカーネル代理読み書きを防ぐ。
///
/// # Safety
/// Cortex-M Handler モード内から呼び出すこと。
#[inline]
pub unsafe fn read_svcall_psp() -> Option<usize> {
    #[cfg(target_arch = "arm")]
    {
        let psp: usize;
        // SAFETY: 特権 Handler モードでの PSP レジスタ読み取り。
        unsafe {
            core::arch::asm!(
                "mrs {0}, PSP",
                out(reg) psp,
                options(nomem, nostack, preserves_flags)
            );
        }
        if psp != 0 && (psp & 0x3) == 0 {
            Some(psp)
        } else {
            None
        }
    }
    #[cfg(not(target_arch = "arm"))]
    {
        None
    }
}

/// 境界検証済みの `psp` アドレスから 4 引数の [`SvcallFrame`]（`[R0, R1, R2, R3]`）を読み取る。
///
/// # Safety
/// `psp` は最低 32 バイト（8 words）の有効かつ読み取り可能な例外フレーム先頭を指していること。
#[inline]
pub unsafe fn read_svcall_frame_at(psp: usize) -> SvcallFrame {
    let ptr = psp as *const u32;
    // SAFETY: 呼び出し元が psp .. psp + 32 の妥当性を保証している。
    unsafe {
        SvcallFrame {
            id: core::ptr::read_volatile(ptr),
            arg0: core::ptr::read_volatile(ptr.add(1)) as usize,
            arg1: core::ptr::read_volatile(ptr.add(2)) as usize,
            arg2: core::ptr::read_volatile(ptr.add(3)) as usize,
        }
    }
}

/// `SVCall` 例外ハンドラ内で、呼び出し元タスクが `PSP` に積んだ `(R0, R1)` 引数ペアを取得する。
///
/// # Safety
/// Thread モード（有効な PSP 使用）から `svc` 命令で遷移した Handler モード内から呼び出すこと。
#[inline]
pub unsafe fn read_svcall_psp_args() -> (u32, u32) {
    // SAFETY: 呼び出し元が有効な PSP フレームを保証する。
    if let Some(psp) = unsafe { read_svcall_psp() } {
        let frame = unsafe { read_svcall_frame_at(psp) };
        (frame.id, frame.arg0 as u32)
    } else {
        (0, 0)
    }
}

/// 境界検証済みの `psp` 例外フレーム先頭（`R0` スロット）へシステムコール戻り値を書き戻す。
///
/// # Safety
/// `psp` は有効かつ書き込み可能な例外フレーム先頭（4 バイト整列）を指していること。
#[inline]
pub unsafe fn write_svcall_return_at(psp: usize, ret_r0: u32) {
    // SAFETY: 呼び出し元が psp の妥当性と書き込み権限を保証している。
    unsafe {
        core::ptr::write_volatile(psp as *mut u32, ret_r0);
    }
}

/// `SVCall` 例外ハンドラ内で、呼び出し元タスクの `PSP` 例外フレーム先頭（`R0` スロット）へシステムコール戻り値を書き戻す。
///
/// # Safety
/// Thread モード（有効な PSP 使用）から `svc` 命令で遷移した Handler モード内から呼び出すこと。
#[inline]
pub unsafe fn write_svcall_psp_return(ret_r0: u32) {
    // SAFETY: 呼び出し元が有効な PSP フレームを保証する。
    if let Some(psp) = unsafe { read_svcall_psp() } {
        unsafe {
            write_svcall_return_at(psp, ret_r0);
        }
    }
}

/// フォルトにより破棄されたタスクへの退避書き込みをスキップさせるため、Handler モード内から `PSP = 0` にリセットし、
/// 同時に保留中の Lazy FPU Stacking（`SCB->FPCCR.LSPACT`）をキャンセルする。
///
/// `FPCCR.LSPACT` をクリアしないと、FPU 使用中にクラッシュしたタスクのスタックを再初期化した後に
/// 遅延していたハードウェア FPU 退避（`FPCAR` 宛て）が発火して新スタックを破壊する危険（ARM AN298）があるため必須となる。
///
/// # Safety
/// Cortex-M 特権 Handler モード（`MSP` 使用中）から呼び出すこと。
#[inline]
pub unsafe fn clear_psp() {
    #[cfg(target_arch = "arm")]
    {
        #[cfg(target_abi = "eabihf")]
        {
            // SCB->FPCCR (0xE000_EF34): bit 0 = LSPACT (Lazy state preservation active)
            const SCB_FPCCR: *mut u32 = 0xE000_EF34 as *mut u32;
            const FPCCR_LSPACT: u32 = 1 << 0;
            // SAFETY: 特権 Handler モードから破棄対象タスク宛ての保留 Lazy FPU 保存をキャンセルする。
            unsafe {
                let fpccr = core::ptr::read_volatile(SCB_FPCCR);
                if (fpccr & FPCCR_LSPACT) != 0 {
                    core::ptr::write_volatile(SCB_FPCCR, fpccr & !FPCCR_LSPACT);
                }
            }
        }
        // SAFETY: Handler モード中は MSP で動作しており、PSP を 0 にしても現在のスタックに影響しない。
        unsafe {
            core::arch::asm!(
                "movs {tmp}, #0",
                "msr PSP, {tmp}",
                "isb",
                tmp = out(reg) _,
                options(nomem, nostack)
            );
        }
    }
}

#[cfg(not(target_arch = "arm"))]
pub type HostSvcallHook = fn(SvcallFrame, usize) -> u32;

#[cfg(all(not(target_arch = "arm"), any(test, feature = "std-test")))]
std::thread_local! {
    static TLS_HOST_SVCALL: core::cell::Cell<Option<(HostSvcallHook, usize)>> =
        const { core::cell::Cell::new(None) };
}

#[cfg(all(not(target_arch = "arm"), not(any(test, feature = "std-test"))))]
static HOST_SVCALL_FN: core::sync::atomic::AtomicUsize = core::sync::atomic::AtomicUsize::new(0);
#[cfg(all(not(target_arch = "arm"), not(any(test, feature = "std-test"))))]
static HOST_SVCALL_CTX: core::sync::atomic::AtomicUsize = core::sync::atomic::AtomicUsize::new(0);

/// 64-bit ホスト単体テスト用：[`issue_svcall_frame`] 発行時に呼び出されるカーネル SVCall エミュレーションフックを設定する。
#[cfg(not(target_arch = "arm"))]
pub fn set_host_svcall_hook(hook: Option<(HostSvcallHook, usize)>) {
    #[cfg(any(test, feature = "std-test"))]
    {
        TLS_HOST_SVCALL.with(|c| c.set(hook));
    }
    #[cfg(not(any(test, feature = "std-test")))]
    {
        match hook {
            Some((f, ctx)) => {
                HOST_SVCALL_CTX.store(ctx, core::sync::atomic::Ordering::SeqCst);
                HOST_SVCALL_FN.store(
                    f as *const () as usize,
                    core::sync::atomic::Ordering::SeqCst,
                );
            }
            None => {
                HOST_SVCALL_FN.store(0, core::sync::atomic::Ordering::SeqCst);
                HOST_SVCALL_CTX.store(0, core::sync::atomic::Ordering::SeqCst);
            }
        }
    }
}

/// Thread モード（非特権／特権）から `usize` 幅の 4 引数 [`SvcallFrame`] システムコールを発行し、`R0` の戻り値を受け取る。
///
/// - 32-bit ARM 実機では `svc #0` 命令へ 1:1 展開される（ゼロオーバーヘッド）。
/// - 64-bit ホスト単体テストでは 64-bit ポインタ引数を切り詰めず登録済みカーネルフックへ転送する。
#[inline]
pub fn issue_svcall_frame(frame: SvcallFrame) -> u32 {
    #[cfg(target_arch = "arm")]
    {
        issue_svcall4_result(
            frame.id,
            frame.arg0 as u32,
            frame.arg1 as u32,
            frame.arg2 as u32,
        )
    }
    #[cfg(not(target_arch = "arm"))]
    {
        #[cfg(any(test, feature = "std-test"))]
        {
            if let Some((hook, ctx)) = TLS_HOST_SVCALL.with(|c| c.get()) {
                hook(frame, ctx)
            } else {
                0
            }
        }
        #[cfg(not(any(test, feature = "std-test")))]
        {
            let raw_fn = HOST_SVCALL_FN.load(core::sync::atomic::Ordering::SeqCst);
            if raw_fn != 0 {
                let ctx = HOST_SVCALL_CTX.load(core::sync::atomic::Ordering::SeqCst);
                // SAFETY: `set_host_svcall_hook` で登録された `HostSvcallHook` 関数ポインタを復元する。
                let hook: HostSvcallHook =
                    unsafe { core::mem::transmute::<usize, HostSvcallHook>(raw_fn) };
                hook(frame, ctx)
            } else {
                0
            }
        }
    }
}

/// Thread モード（非特権／特権）から最大 3 引数を伴うシステムコールを発行し（`svc #0`）、`R0` の戻り値を受け取る。
#[inline]
pub fn issue_svcall4_result(syscall_id: u32, arg0: u32, arg1: u32, arg2: u32) -> u32 {
    #[cfg(target_arch = "arm")]
    {
        let ret: u32;
        // SAFETY: R0..R3 に引数を載せて SVC 例外を発生させ、Handler 側が書き戻した PSP[0] (R0) を受け取る。
        unsafe {
            core::arch::asm!(
                "svc #0",
                inout("r0") syscall_id => ret,
                in("r1") arg0,
                in("r2") arg1,
                in("r3") arg2,
                options(nostack)
            );
        }
        ret
    }
    #[cfg(not(target_arch = "arm"))]
    {
        issue_svcall_frame(SvcallFrame {
            id: syscall_id,
            arg0: arg0 as usize,
            arg1: arg1 as usize,
            arg2: arg2 as usize,
        })
    }
}

/// Thread モード（非特権／特権）から特権カーネルへシステムコールを発行し（`svc #0`）、`R0` の戻り値を受け取る。
#[inline]
pub fn issue_svcall_result(syscall_id: u32, arg: u32) -> u32 {
    issue_svcall4_result(syscall_id, arg, 0, 0)
}

/// 非特権（Unprivileged）タスクから特権カーネルへシステムコールを発行する（`svc #0`）。
#[inline]
pub fn issue_svcall(syscall_id: u32, arg: u32) {
    let _ = issue_svcall_result(syscall_id, arg);
}

/// カーネルクリティカルセクション（`BASEPRI`）がマスクする境界優先度（`0x80`）。
///
/// - `0x00..=0x7F`：ゼロ遅延ハードウェア割り込み帯（`KernelCell` クリティカルセクションおよび `PendSV` 中もマスクされない。カーネル API 呼出不可）。
/// - `0x80..=0xFF`：OS 管理下割り込み帯（`TaskWakeBinding::wake` や `AsyncChannel::try_send` 等のカーネル API を安全に呼出可能）。
pub const KERNEL_BASEPRI_MASK: u8 = 0x80;

/// ブート時に全外部 NVIC IRQ（`0..96`）へ初期設定される安全な OS 管理下デフォルト優先度（`0xA0`）。
///
/// リセット直後の `NVIC_IPR = 0x00` のまま外部 IRQ を有効化すると `BASEPRI = 0x80` を貫通するため、
/// ブート時に全スロットを `0xA0`（`KERNEL_BASEPRI_MASK` 以上、かつ `SVCall = 0xC0` より高優先）に初期化する。
/// ゼロ遅延応答が必要な IRQ のみ [`nvic_set_irq_priority`] で明示的に `< 0x80` を設定する。
pub const DEFAULT_KERNEL_IRQ_PRIORITY: u8 = 0xA0;

/// ベクタテーブルがカバーする外部 IRQ 本数（96 本 = 24 x 32-bit `NVIC_IPR` レジスタ）。
pub const EXTERNAL_IRQ_COUNT: usize = 96;

/// 指定された `SHPR2`、`SHPR3`、および `NVIC_IPR[0..24]` レジスタアドレスへコア例外・外部 IRQ 優先度階層を書き込む。
///
/// # Safety
/// `shpr2`、`shpr3` は有効な 32-bit レジスタ、`nvic_ipr_base` は連続 24 ワード分の有効な 32-bit レジスタ領域を指すこと。
pub unsafe fn configure_exception_and_nvic_priorities_at(
    shpr2: *mut u32,
    shpr3: *mut u32,
    nvic_ipr_base: *mut u32,
) {
    let default_ipr_word = u32::from_le_bytes([DEFAULT_KERNEL_IRQ_PRIORITY; 4]);
    // SAFETY: ARMv6-M とも完全互換な 32-bit ワード単位アクセスのみで SHPR2/SHPR3/NVIC_IPR を設定する。
    unsafe {
        let prev2 = core::ptr::read_volatile(shpr2) & 0x00FF_FFFF;
        core::ptr::write_volatile(shpr2, prev2 | (0xC0 << 24));

        let prev3 = core::ptr::read_volatile(shpr3) & 0x0000_FFFF;
        let val3 = prev3 | (0xFF << 16) | (0xE0 << 24);
        core::ptr::write_volatile(shpr3, val3);

        let ipr_words = EXTERNAL_IRQ_COUNT / 4;
        for idx in 0..ipr_words {
            core::ptr::write_volatile(nvic_ipr_base.add(idx), default_ipr_word);
        }
    }
}

/// `SVCall` (`0xC0`)、`SysTick` (`0xE0`)、`PendSV` (`0xFF`: 最低優先度)、および外部 NVIC IRQ 初期値 (`0xA0`) の優先度階層を設定する。
///
/// これにより明示設定した高優先度ハードウェア割り込み (`0x00..=0x7F`) のゼロ遅延応答を保証しつつ、
/// 標準のペリフェラル IRQ が `BASEPRI = 0x80` クリティカルセクションを安全に遵守し、
/// かつ `IRQ (0xA0) -> SVCall (0xC0) -> SysTick (0xE0) -> PendSV (0xFF)` のテールチェイン順序を確立する。
///
/// # Safety
/// Cortex-M 特権モードから呼び出すこと。
#[inline]
pub unsafe fn configure_core_exception_priorities() {
    #[cfg(target_arch = "arm")]
    {
        const SCB_SHPR2: *mut u32 = 0xE000_ED1C as *mut u32;
        const SCB_SHPR3: *mut u32 = 0xE000_ED20 as *mut u32;
        const NVIC_IPR_BASE: *mut u32 = 0xE000_E400 as *mut u32;
        // SAFETY: Cortex-M 全世代共通の SCB SHPR2/SHPR3 および NVIC IPR アドレスを設定する。
        unsafe {
            configure_exception_and_nvic_priorities_at(SCB_SHPR2, SCB_SHPR3, NVIC_IPR_BASE);
        }
    }
    let _ = CortexMArch;
}

/// Cortex-M `SCB->AIRCR` (`SYSRESETREQ`) によりシステム全体のハードウェアクリーンリセットを発行する。
///
/// 緊急フェイルセーフ出力および `.uninit` への `CrashRecord` 保存完了後に呼び出す。
///
/// # Safety
/// Cortex-M 特権モードから呼び出すこと。
pub unsafe fn system_reset() -> ! {
    #[cfg(target_arch = "arm")]
    {
        const SCB_AIRCR: *mut u32 = 0xE000_ED0C as *mut u32;
        const AIRCR_VECTKEY: u32 = 0x05FA << 16;
        const AIRCR_PRIGROUP_MASK: u32 = 0x7 << 8;
        const AIRCR_SYSRESETREQ: u32 = 1 << 2;
        // SAFETY: VECTKEY と既存の PRIGROUP を維持して SYSRESETREQ をアサートし DSB で確定させる。
        unsafe {
            core::arch::asm!("dsb", options(nomem, nostack, preserves_flags));
            let prigroup = core::ptr::read_volatile(SCB_AIRCR) & AIRCR_PRIGROUP_MASK;
            core::ptr::write_volatile(
                SCB_AIRCR,
                AIRCR_VECTKEY | prigroup | AIRCR_SYSRESETREQ,
            );
            core::arch::asm!("dsb", options(nomem, nostack, preserves_flags));
        }
    }
    loop {
        CortexMArch::wait_for_interrupt();
    }
}

/// Cortex-M ブートローダが遷移先アプリケーションスロットのベクタテーブルを事前検証した結果。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BootVectorTarget {
    /// `SCB->VTOR` へ設定する 128 バイト整列済みベクタテーブル先頭物理アドレス。
    pub vector_table_addr: u32,
    /// ベクタテーブル `[0]` から読み取った初期 `MSP`（8 バイト整列・有効 SRAM 範囲内）。
    pub initial_msp: u32,
    /// ベクタテーブル `[1]` から読み取った `Reset` エントリアドレス（Thumb `bit 0 == 1`・対象スロット範囲内）。
    pub reset_handler: u32,
}

/// 指定ポインタ上のベクタテーブルを検証し、安全な遷移先 [`BootVectorTarget`] を構築する。
///
/// 以下の条件をすべて満たさない場合（未消去 `0xFFFF_FFFF` スロットや破損イメージ等）は
/// `Err(ArchError::InvalidBootVector)` を返し、不正アドレスへの暴走ジャンプを未然に遮断する：
/// 1. `vector_table_addr` が Cortex-M `VTOR` 最小要件の 128 バイト境界（`& 0x7F == 0`）に整列し、
///    `code_range` 内に最低 16 エントリ（64B）分の領域があること。
/// 2. `initial_msp` が AAPCS 8 バイト境界（`& 0x7 == 0`）に整列し、`(sram_start + 256) ..= sram_end` にあること。
/// 3. `reset_handler` の Thumb ビット（`bit 0 == 1`）が立っており、命令アドレス（`& !1`）が `code_range` 内にあること。
///
/// # Safety
/// `vector_ptr` は少なくとも 2 ワード（8 バイト）分の読み取り可能な 4 バイト整列メモリを指すこと。
pub unsafe fn validate_boot_vector_table_at(
    vector_ptr: *const u32,
    vector_table_addr: u32,
    sram_range: (u32, u32),
    code_range: (u32, u32),
) -> Result<BootVectorTarget, ArchError> {
    let (sram_start, sram_end) = sram_range;
    let (code_start, code_end) = code_range;
    if vector_ptr.is_null()
        || !(vector_ptr as usize).is_multiple_of(4)
        || (vector_table_addr & 0x7F) != 0
        || sram_end <= sram_start.saturating_add(256)
        || code_end <= code_start.saturating_add(64)
        || vector_table_addr < code_start
        || vector_table_addr > code_end - 64
    {
        return Err(ArchError::InvalidBootVector);
    }

    // SAFETY: 呼び出し元が先頭 2 ワードの読み取り可能性を保証している。
    let (initial_msp, reset_handler) = unsafe {
        (
            core::ptr::read_volatile(vector_ptr),
            core::ptr::read_volatile(vector_ptr.add(1)),
        )
    };

    let min_msp = sram_start + 256;
    if (initial_msp & 0x7) != 0 || initial_msp < min_msp || initial_msp > sram_end {
        return Err(ArchError::InvalidBootVector);
    }

    if (reset_handler & 1) == 0 {
        return Err(ArchError::InvalidBootVector);
    }
    let reset_insn_addr = reset_handler & !1;
    if reset_insn_addr < code_start || reset_insn_addr > code_end - 2 {
        return Err(ArchError::InvalidBootVector);
    }

    Ok(BootVectorTarget {
        vector_table_addr,
        initial_msp,
        reset_handler,
    })
}

/// 実機物理アドレス `vector_table_addr` 上のベクタテーブルを直接検証する。
///
/// # Safety
/// `vector_table_addr` が実機メモリマップ上の読み取り可能な Flash / RAM 領域を指していること。
#[inline]
pub unsafe fn validate_boot_vector_table(
    vector_table_addr: u32,
    sram_range: (u32, u32),
    code_range: (u32, u32),
) -> Result<BootVectorTarget, ArchError> {
    if !vector_table_addr.is_multiple_of(4) {
        return Err(ArchError::InvalidBootVector);
    }
    // SAFETY: 呼び出し元が実機アドレスの読み取り可能性を保証する。
    unsafe {
        validate_boot_vector_table_at(
            vector_table_addr as usize as *const u32,
            vector_table_addr,
            sram_range,
            code_range,
        )
    }
}

/// アプリケーションスロットへのジャンプ直前に、SysTick 停止・全 96 外部 NVIC IRQ 無効化＆保留クリア・
/// 保留 PendSV/SysTick クリア・`SCB->VTOR` 再設定を一括実行する。
///
/// # Safety
/// 各ポインタは有効なレジスタ（`nvic_icer_base` / `nvic_icpr_base` は連続 3 ワード以上）を指すこと。
pub unsafe fn prepare_for_bootloader_jump_at(
    systick: *mut SysTickRegs,
    scb_vtor: *mut u32,
    nvic_icer_base: *mut u32,
    nvic_icpr_base: *mut u32,
    scb_icsr: *mut u32,
    vector_table_addr: u32,
) {
    const ICSR_PENDSVCLR: u32 = 1 << 27;
    const ICSR_PENDSTCLR: u32 = 1 << 25;
    // SAFETY: ブートローダ使用中のタイマ・外部割り込み・保留例外をすべて鎮静化してから VTOR を切り替える。
    unsafe {
        core::ptr::write_volatile(&raw mut (*systick).csr, 0);
        core::ptr::write_volatile(&raw mut (*systick).rvr, 0);
        core::ptr::write_volatile(&raw mut (*systick).cvr, 0);

        for word_idx in 0..(EXTERNAL_IRQ_COUNT / 32) {
            core::ptr::write_volatile(nvic_icer_base.add(word_idx), 0xFFFF_FFFF);
            core::ptr::write_volatile(nvic_icpr_base.add(word_idx), 0xFFFF_FFFF);
        }

        core::ptr::write_volatile(scb_icsr, ICSR_PENDSVCLR | ICSR_PENDSTCLR);
        core::ptr::write_volatile(scb_vtor, vector_table_addr);
    }
}

/// 検証済みの [`BootVectorTarget`] に対して割り込み鎮静化・`SCB->VTOR` 再配置・`MSP` 装填を行い、
/// 新ファームウェアの `Reset` ハンドラへ制御を移す（ブートローダ専用）。
///
/// # Safety
/// - Cortex-M 特権 Thread モードから呼び出すこと。
/// - `target` は [`validate_boot_vector_table`] により検証済みの有効なファームウェアスロットであること。
pub unsafe fn relocate_vtor_and_jump(target: BootVectorTarget) -> ! {
    #[cfg(target_arch = "arm")]
    {
        const SYSTICK_BASE: *mut SysTickRegs = SysTickRegs::BASE_ADDR as *mut SysTickRegs;
        const SCB_ICSR: *mut u32 = 0xE000_ED04 as *mut u32;
        const SCB_VTOR: *mut u32 = 0xE000_ED08 as *mut u32;
        const NVIC_ICER_BASE: *mut u32 = 0xE000_E180 as *mut u32;
        const NVIC_ICPR_BASE: *mut u32 = 0xE000_E280 as *mut u32;

        // SAFETY: 割り込みを遮断した上でタイマ・NVIC・VTOR・スタックポインタをリセット直後と同等のクリーン状態に整えてジャンプする。
        unsafe {
            CortexMArch::disable_all_interrupts();
            prepare_for_bootloader_jump_at(
                SYSTICK_BASE,
                SCB_VTOR,
                NVIC_ICER_BASE,
                NVIC_ICPR_BASE,
                SCB_ICSR,
                target.vector_table_addr,
            );
            crate::armv8m_mpu::set_armv8m_psplim(0);
            #[cfg(sunshow_has_basepri)]
            {
                core::arch::asm!(
                    "movs {z}, #0",
                    "msr BASEPRI, {z}",
                    z = out(reg) _,
                    options(nomem, nostack, preserves_flags)
                );
            }
            core::arch::asm!(
                "msr CONTROL, {z}",
                "msr PSP, {z}",
                "dsb",
                "isb",
                "msr MSP, {msp}",
                "cpsie i",
                "bx {entry}",
                z = in(reg) 0u32,
                msp = in(reg) target.initial_msp,
                entry = in(reg) target.reset_handler,
                options(noreturn)
            );
        }
    }
    #[cfg(not(target_arch = "arm"))]
    {
        let _ = target;
        loop {
            CortexMArch::wait_for_interrupt();
        }
    }
}

/// ARM Cortex-M 実機ターゲット向けの共通ベクタテーブル・RAM初期化・PendSV ディスパッチを一括定義するマクロ。
///
/// アプリケーションの `bootstrap`（Composition Root）層から呼び出すことで、
/// リンカシンボルやベクタテーブルの低レベル起動ボイラープレートがアプリ層に重複漏出するのを防ぐ。
#[macro_export]
macro_rules! define_cortex_m_boot {
    (
        bridge: $bridge:path,
        on_main: $on_main:path,
        on_systick: $on_systick:path,
        on_hard_fault: $on_hard_fault:path,
        on_mem_manage: $on_mem_manage:path,
        on_usage_fault: $on_usage_fault:path $(,)?
    ) => {
        $crate::define_cortex_m_boot!(
            bridge: $bridge,
            on_main: $on_main,
            on_systick: $on_systick,
            on_hard_fault: $on_hard_fault,
            on_mem_manage: $on_mem_manage,
            on_usage_fault: $on_usage_fault,
            on_irq: __sunshow_noop_irq,
        );

        #[cfg(target_arch = "arm")]
        fn __sunshow_noop_irq(_irqn: u8) {}
    };
    (
        bridge: $bridge:path,
        on_main: $on_main:path,
        on_systick: $on_systick:path,
        on_hard_fault: $on_hard_fault:path,
        on_mem_manage: $on_mem_manage:path,
        on_usage_fault: $on_usage_fault:path,
        on_irq: $on_irq:path $(,)?
    ) => {
        $crate::define_cortex_m_boot!(
            on_main: $on_main,
            on_systick: $on_systick,
            on_svcall: __sunshow_noop_svcall,
            on_pendsv: __sunshow_bridge_pendsv,
            on_hard_fault: $on_hard_fault,
            on_mem_manage: $on_mem_manage,
            on_usage_fault: $on_usage_fault,
            on_irq: $on_irq,
        );

        #[cfg(target_arch = "arm")]
        fn __sunshow_noop_svcall() {}

        #[cfg(target_arch = "arm")]
        fn __sunshow_bridge_pendsv(
            saved_psp: usize,
            _saved_fpu_active: bool,
        ) -> $crate::cortex_m::NextTaskContext {
            if let Some((_prev, next_psp, next_control, next_psplim)) =
                $bridge.complete_switch_in_isr(saved_psp)
            {
                $crate::cortex_m::NextTaskContext {
                    next_psp,
                    next_control,
                    next_psplim,
                    next_fpu_active: false,
                    next_mpu_slots: None,
                }
            } else {
                let snap = $bridge.snapshot::<$crate::CortexMArch>();
                $crate::cortex_m::NextTaskContext {
                    next_psp: if saved_psp != 0 {
                        saved_psp
                    } else {
                        snap.next_psp
                    },
                    next_control: snap.next_control,
                    next_psplim: snap.next_psplim,
                    next_fpu_active: false,
                    next_mpu_slots: None,
                }
            }
        }
    };
    (
        on_main: $on_main:path,
        on_systick: $on_systick:path,
        on_svcall: $on_svcall:path,
        on_pendsv: $on_pendsv:path,
        on_hard_fault: $on_hard_fault:path,
        on_mem_manage: $on_mem_manage:path,
        on_usage_fault: $on_usage_fault:path,
        on_irq: $on_irq:path $(,)?
    ) => {
        $crate::define_cortex_m_boot!(
            on_main: $on_main,
            on_systick: $on_systick,
            on_svcall: $on_svcall,
            on_pendsv: $on_pendsv,
            on_hard_fault: $on_hard_fault,
            on_mem_manage: $on_mem_manage,
            on_bus_fault: $on_mem_manage,
            on_usage_fault: $on_usage_fault,
            on_irq: $on_irq,
        );
    };
    (
        on_main: $on_main:path,
        on_systick: $on_systick:path,
        on_svcall: $on_svcall:path,
        on_pendsv: $on_pendsv:path,
        on_hard_fault: $on_hard_fault:path,
        on_mem_manage: $on_mem_manage:path,
        on_bus_fault: $on_bus_fault:path,
        on_usage_fault: $on_usage_fault:path,
        on_irq: $on_irq:path $(,)?
    ) => {
        #[cfg(target_arch = "arm")]
        mod __sunshow_cortex_m_boot {
            use super::*;
            use $crate::armv8m_mpu::{apply_armv8m_task_mpu_slots, set_armv8m_psplim};
            use $crate::cortex_m::{
                CortexMVectorTable, NextTaskContext, VectorEntry,
                configure_core_exception_priorities, enable_configurable_fault_handlers,
                enable_fpu_coprocessor, init_ram_sections, pack_pendsv_return_ext,
                pendsv_trampoline,
            };

            unsafe extern "C" {
                static _stack_start: u32;
                static _sidata: u32;
                static mut _sdata: u32;
                static mut _edata: u32;
                static mut _sbss: u32;
                static mut _ebss: u32;
            }

            #[unsafe(no_mangle)]
            pub unsafe extern "C" fn Reset() -> ! {
                // SAFETY: PSP と PSPLIM を 0 にリセットし、FPU 有効化・個別フォルト有効化および .data / .bss 初期化を行う。
                unsafe {
                    set_armv8m_psplim(0);
                    core::arch::asm!(
                        "movs {tmp}, #0",
                        "msr PSP, {tmp}",
                        tmp = out(reg) _,
                        options(nomem, nostack)
                    );
                    enable_fpu_coprocessor();
                    init_ram_sections(
                        &raw const _sidata,
                        &raw mut _sdata,
                        &raw mut _edata,
                        &raw mut _sbss,
                        &raw mut _ebss,
                    );
                    configure_core_exception_priorities();
                    enable_configurable_fault_handlers();
                }
                $on_main()
            }

            #[unsafe(no_mangle)]
            pub unsafe extern "C" fn SysTick() {
                $on_systick();
            }

            #[unsafe(no_mangle)]
            pub unsafe extern "C" fn SVCall() {
                $on_svcall();
            }

            #[unsafe(no_mangle)]
            pub unsafe extern "C" fn MemManage() {
                $on_mem_manage();
            }

            #[unsafe(no_mangle)]
            pub unsafe extern "C" fn BusFault() {
                $on_bus_fault();
            }

            #[unsafe(no_mangle)]
            pub unsafe extern "C" fn UsageFault() {
                $on_usage_fault();
            }

            #[unsafe(no_mangle)]
            pub unsafe extern "C" fn HardFault() -> ! {
                $on_hard_fault()
            }

            #[unsafe(no_mangle)]
            pub unsafe extern "C" fn ExternalIrqDispatch() {
                let ipsr: u32;
                // SAFETY: IPSR には現在実行中の例外番号 (外部 IRQ は 16 + irqn) が格納されている。
                unsafe {
                    core::arch::asm!(
                        "mrs {0}, IPSR",
                        out(reg) ipsr,
                        options(nomem, nostack, preserves_flags)
                    );
                }
                let exc_num = ipsr & 0x1FF;
                if exc_num >= 16 {
                    $on_irq((exc_num - 16) as u8);
                }
            }

            #[unsafe(no_mangle)]
            pub unsafe extern "C" fn DefaultExceptionHandler() {
                loop {
                    <$crate::CortexMArch as $crate::Arch>::wait_for_interrupt();
                }
            }

            #[unsafe(no_mangle)]
            pub extern "C" fn __sunshow_pendsv_select(
                saved_psp: usize,
                saved_fpu_active: u32,
            ) -> u64 {
                // SAFETY: PSP 切替中の過渡的な境界違反を避けるため一旦 PSPLIM を解除してから新境界と動的 MPU を設定する。
                unsafe {
                    set_armv8m_psplim(0);
                }
                let ctx: NextTaskContext = $on_pendsv(saved_psp, saved_fpu_active != 0);
                unsafe {
                    if let Some(ref slots) = ctx.next_mpu_slots {
                        apply_armv8m_task_mpu_slots(slots);
                    }
                    set_armv8m_psplim(ctx.next_psplim);
                }
                pack_pendsv_return_ext(ctx.next_psp, ctx.next_control, ctx.next_fpu_active)
            }

            #[unsafe(link_section = ".vector_table")]
            #[unsafe(no_mangle)]
            pub static VECTOR_TABLE: CortexMVectorTable = CortexMVectorTable {
                initial_msp: &raw const _stack_start,
                exceptions: [
                    VectorEntry { diverge: Reset },
                    VectorEntry {
                        handler: DefaultExceptionHandler,
                    },
                    VectorEntry { diverge: HardFault },
                    VectorEntry { handler: MemManage },
                    VectorEntry { handler: BusFault },
                    VectorEntry {
                        handler: UsageFault,
                    },
                    VectorEntry { reserved: 0 },
                    VectorEntry { reserved: 0 },
                    VectorEntry { reserved: 0 },
                    VectorEntry { reserved: 0 },
                    VectorEntry { handler: SVCall },
                    VectorEntry {
                        handler: DefaultExceptionHandler,
                    },
                    VectorEntry { reserved: 0 },
                    VectorEntry {
                        handler: pendsv_trampoline,
                    },
                    VectorEntry { handler: SysTick },
                ],
                external_irqs: [VectorEntry {
                    handler: ExternalIrqDispatch,
                }; 96],
            };
        }
    };
}

/// Reset 起動直後に `.data` セクションの初期値コピーと `.bss` セクションのゼロクリアを行う。
/// `.uninit` セクションには一切触れないため、リセット前の `CrashRecord` が保全される。
///
/// # Safety
/// - `sidata` は `(edata - sdata)` ワード分の読み取り可能な領域を指すこと。
/// - `sdata..edata` および `sbss..ebss` は 4 バイト整列された書き込み可能な RAM 領域であること。
pub unsafe fn init_ram_sections(
    mut sidata: *const u32,
    mut sdata: *mut u32,
    edata: *mut u32,
    mut sbss: *mut u32,
    ebss: *mut u32,
) {
    // SAFETY: リンカスクリプトまたは呼び出し元が境界とアライメントを保証する。
    unsafe {
        while (sdata as usize) < (edata as usize) {
            core::ptr::write_volatile(sdata, core::ptr::read_volatile(sidata));
            sdata = sdata.add(1);
            sidata = sidata.add(1);
        }
        while (sbss as usize) < (ebss as usize) {
            core::ptr::write_volatile(sbss, 0);
            sbss = sbss.add(1);
        }
    }
}

/// `pack_pendsv_return_ext` の上位 32bit（`r1`）において、次タスクが FPU 拡張フレームを持つことを示すビット。
pub const PENDSV_RET_FPU_ACTIVE_BIT: u32 = 1 << 8;

/// AAPCS32 `extern "C"` で `r0 = next_psp`（下位32bit）、`r1 = next_control`（上位32bit）として
/// レジスタ返却するための 64bit パック関数（整数フレーム互換）。
#[inline]
pub const fn pack_pendsv_return(next_psp: usize, next_control: u32) -> u64 {
    pack_pendsv_return_ext(next_psp, next_control, false)
}

/// FPU コンテキスト有無フラグ（`bit 8`）を含めて `PendSV` 復帰情報を 64bit（`r0`, `r1`）へパックする。
#[inline]
pub const fn pack_pendsv_return_ext(
    next_psp: usize,
    next_control: u32,
    next_fpu_active: bool,
) -> u64 {
    let flags = (next_control & 0xFF)
        | if next_fpu_active {
            PENDSV_RET_FPU_ACTIVE_BIT
        } else {
            0
        };
    (next_psp as u32 as u64) | ((flags as u64) << 32)
}

/// ハードフロート FPU 搭載ターゲット（ARMv7E-M Cortex-M4F / ARMv8-M Mainline Cortex-M33F: `eabihf`）向けの
/// Lazy FPU Stacking 完全対応 `PendSV` コンテキストスイッチ・ネイキッドハンドラ。
///
/// - `EXC_RETURN` (`LR`) の `bit 4` (`FType`) が `0` のタスクのみ `S16..S31`（64B）をオンデマンド退避・復元し、
///   FPU 未使用タスクに対しては一切の VFP レジスタ転送コスト・スタック消費を発生させない。
/// - ARMv8-M TrustZone Secure / Non-Secure のいずれの実行状態でも、`EXC_RETURN` 上位ビット（`S`, `DCRS`, `ES`）を
///   保持したまま `Mode=1 (Thread)`, `SPSEL=1 (PSP)`, `FType=!next_fpu_active` を正確に構成して復帰する。
#[cfg(all(target_arch = "arm", target_abi = "eabihf"))]
#[unsafe(naked)]
pub unsafe extern "C" fn pendsv_trampoline() {
    core::arch::naked_asm!(
        // OS 管理下割り込み (0x80..0xFF) のみをマスクし、ゼロ遅延ハードウェア ISR (0x00..0x7F) は通過させる
        "movs r2, #0x80",
        "msr BASEPRI_MAX, r2",
        "isb",
        "mrs r0, PSP",
        "movs r1, #0",
        // PSP == 0 (初回タスク起動前またはフォルト破棄直後) の場合は退避をスキップしてロードへ進む
        "cmp r0, #0",
        "beq 2f",
        // EXC_RETURN (lr) bit 4 (FType) == 0 なら FPU 使用中 -> S16..S31 (64B) を退避 (同時に Lazy Stacking 確定)
        "tst lr, #0x10",
        "bne 1f",
        "vstmdb r0!, {{s16-s31}}",
        "movs r1, #1",
        "1:",
        // R4..R11 (32B) を退避フレーム先頭 [0..8] に格納
        "stmdb r0!, {{r4-r11}}",
        "2:",
        // MSP の 8 バイト AAPCS アライメントを維持するため 2 ワード (r3, lr) を push
        "push {{r3, lr}}",
        "bl __sunshow_pendsv_select",
        // AAPCS32 u64 戻り値: r0 = next_psp, r1 = (next_control & 0xFF) | (next_fpu_active << 8)
        "uxtb r2, r1",
        "msr CONTROL, r2",
        "isb",
        // 新タスクのスタック先頭から R4..R11 (32B) を復元
        "ldmia r0!, {{r4-r11}}",
        // [sp+0] (旧r3) -> r2, [sp+4] (退避した lr = EXC_RETURN テンプレート) -> r3
        "pop {{r2, r3}}",
        // Thread モード (bit3: Mode=1) かつ PSP 使用 (bit2: SPSEL=1) をセット
        "orr r3, r3, #0x0C",
        // next_fpu_active (r1 bit 8) に応じて S16..S31 復元と EXC_RETURN.FType (bit4) を切替
        "tst r1, #0x100",
        "beq 3f",
        "vldmia r0!, {{s16-s31}}",
        "bic r3, r3, #0x10",
        "b 4f",
        "3:",
        "orr r3, r3, #0x10",
        "4:",
        "msr PSP, r0",
        "movs r2, #0",
        "msr BASEPRI, r2",
        "bx r3",
    );
}

/// ソフトフロート ABI かつ `BASEPRI` 搭載ターゲット（Cortex-M3 `thumbv7m-none-eabi` 等）向けの
/// `BASEPRI` 対応 `PendSV` コンテキストスイッチ・ネイキッドハンドラ。
#[cfg(all(target_arch = "arm", not(target_abi = "eabihf"), sunshow_has_basepri))]
#[unsafe(naked)]
pub unsafe extern "C" fn pendsv_trampoline() {
    core::arch::naked_asm!(
        "movs r2, #0x80",
        "msr BASEPRI_MAX, r2",
        "isb",
        "mrs r0, PSP",
        "movs r1, #0",
        "cmp r0, #0",
        "beq 2f",
        "stmdb r0!, {{r4-r11}}",
        "2:",
        "push {{r3, lr}}",
        "bl __sunshow_pendsv_select",
        "uxtb r2, r1",
        "msr CONTROL, r2",
        "isb",
        "ldmia r0!, {{r4-r11}}",
        "msr PSP, r0",
        "pop {{r2, r3}}",
        "orr r3, r3, #0x1C",
        "movs r2, #0",
        "msr BASEPRI, r2",
        "bx r3",
    );
}

/// FPU 非搭載・`BASEPRI` 非搭載ターゲット（ARMv6-M Cortex-M0+ `thumbv6m-none-eabi` / Cortex-M23 等）向けの
/// Thumb-1 互換 `PendSV` コンテキストスイッチ・ネイキッドハンドラ。
#[cfg(all(target_arch = "arm", not(target_abi = "eabihf"), not(sunshow_has_basepri)))]
#[unsafe(naked)]
pub unsafe extern "C" fn pendsv_trampoline() {
    core::arch::naked_asm!(
        "cpsid i",
        "mrs r0, PSP",
        "movs r1, #0",
        // PSP == 0 (初回タスク起動前またはフォルト破棄直後) の場合は退避をスキップしてロードへ進む
        "cmp r0, #0",
        "beq 2f",
        // R4..R11 (8 words = 32 bytes) を現在のタスクスタックへ退避 (ARMv6-M Thumb-1 互換)
        "subs r0, r0, #32",
        "stmia r0!, {{r4-r7}}",
        "mov r4, r8",
        "mov r5, r9",
        "mov r6, r10",
        "mov r7, r11",
        "stmia r0!, {{r4-r7}}",
        "subs r0, r0, #32",
        "2:",
        // MSP の 8 バイト AAPCS アライメントを維持するため 2 ワード (r3, lr) を push
        "push {{r3, lr}}",
        "bl __sunshow_pendsv_select",
        // AAPCS32 u64 戻り値: r0 = next_psp, r1 = next_control (下位8bitを取り出す)
        "movs r2, #0xFF",
        "ands r1, r2",
        "msr CONTROL, r1",
        "isb",
        // 新タスクのスタックから R4..R11 を復元 (下位 16B が R4..R7、上位 16B が R8..R11)
        "adds r0, r0, #16",
        "ldmia r0!, {{r4-r7}}",
        "mov r8, r4",
        "mov r9, r5",
        "mov r10, r6",
        "mov r11, r7",
        "subs r0, r0, #32",
        "ldmia r0!, {{r4-r7}}",
        "adds r0, r0, #16",
        "msr PSP, r0",
        // [sp+0] (旧r3) -> r2, [sp+4] (退避した lr = EXC_RETURN) -> r3
        "pop {{r2, r3}}",
        // PSP (bit2=1), Thread モード (bit3=1), 標準整数フレーム (bit4=1) で復帰
        "movs r2, #0x1C",
        "orrs r3, r2",
        "cpsie i",
        "bx r3",
    );
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::HostArch;

    #[test]
    fn systick_reload_calculation_and_register_init() {
        // 16 MHz HSI / 1000 Hz (1ms tick) => reload = 15,999
        assert_eq!(SysTickRegs::compute_reload(16_000_000, 1000), Ok(15_999));
        // 0 Hz や 24bit 上限超過はエラーで安全に拒否（panic しない）
        assert_eq!(
            SysTickRegs::compute_reload(16_000_000, 0),
            Err(ArchError::InvalidClock)
        );
        assert_eq!(
            SysTickRegs::compute_reload(100_000_000, 1),
            Err(ArchError::InvalidClock)
        );

        let mut mock_regs = SysTickRegs {
            csr: 0,
            rvr: 0,
            cvr: 0x1234,
            calib: 0,
        };
        // SAFETY: ローカル変数 `mock_regs` への有効なポインタを渡す。
        let reload = unsafe { SysTickRegs::init_at(&raw mut mock_regs, 84_000_000, 1000).unwrap() };
        assert_eq!(reload, 83_999);
        assert_eq!(mock_regs.rvr, 83_999);
        assert_eq!(mock_regs.cvr, 0);
        assert_eq!(mock_regs.csr, 0b111); // CLKSOURCE | TICKINT | ENABLE
    }

    #[test]
    fn context_switch_bridge_lifecycle() {
        let bridge = ContextSwitchBridge::new();
        assert_eq!(bridge.complete_switch_in_isr(0), None);

        // 初回タスク起動（特権タスク）
        bridge.request_switch::<HostArch>(0x2000_1F00, PrivilegeLevel::Privileged, 0x2000_1000);
        assert!(HostArch::take_pended_switch());
        let first = bridge.complete_switch_in_isr(0).unwrap();
        assert_eq!(first, (None, 0x2000_1F00, 0b10, 0x2000_1000));

        // 2回目：非特権隔離タスクへのコンテキストスイッチ（旧PSPが退避されて返る）
        bridge.request_switch::<HostArch>(0x2000_2F00, PrivilegeLevel::Unprivileged, 0x2000_2000);
        assert!(HostArch::take_pended_switch());
        let second = bridge.complete_switch_in_isr(0x2000_1EC0).unwrap();
        assert_eq!(
            second,
            (Some(0x2000_1EC0), 0x2000_2F00, 0b11, 0x2000_2000)
        );
    }

    #[test]
    fn ram_sections_init_preserves_uninit_crash_record() {
        let flash_init_data = [0x1122_3344u32, 0x5566_7788];
        // [data(2), bss(2), uninit(1)] を連続した模擬 RAM として配置
        let mut ram = [0xFFFF_FFFFu32, 0xFFFF_FFFF, 0xAAAA_AAAA, 0xBBBB_BBBB, 0x5355_4E53];
        let base = ram.as_mut_ptr();
        // SAFETY: スライス内の有効な境界ポインタを渡す。
        unsafe {
            init_ram_sections(
                flash_init_data.as_ptr(),
                base,
                base.add(2),
                base.add(2),
                base.add(4),
            );
        }
        assert_eq!(ram[0..2], [0x1122_3344, 0x5566_7788]); // .data copied
        assert_eq!(ram[2..4], [0, 0]); // .bss zeroed
        assert_eq!(ram[4], 0x5355_4E53); // .uninit preserved!
    }

    #[test]
    fn pendsv_fpu_return_packing_and_svcall_frame_access() {
        let int_packed = pack_pendsv_return_ext(0x2000_1F00, 0b11, false);
        assert_eq!(int_packed as u32, 0x2000_1F00);
        assert_eq!((int_packed >> 32) as u32, 0b11);

        let fpu_packed = pack_pendsv_return_ext(0x2000_2E00, 0b10, true);
        assert_eq!(fpu_packed as u32, 0x2000_2E00);
        assert_eq!(
            (fpu_packed >> 32) as u32,
            0b10 | PENDSV_RET_FPU_ACTIVE_BIT
        );

        let mut mock_psp_frame = [42u32, 0x100, 0x200, 0x300, 0, 0, 0x0800_0101, 1 << 24];
        let psp_addr = mock_psp_frame.as_mut_ptr() as usize;
        // SAFETY: 8-word 模擬スタックフレームを渡す。
        let frame = unsafe { read_svcall_frame_at(psp_addr) };
        assert_eq!(
            frame,
            SvcallFrame {
                id: 42,
                arg0: 0x100,
                arg1: 0x200,
                arg2: 0x300,
            }
        );
        unsafe {
            write_svcall_return_at(psp_addr, 0xABCD_0000);
        }
        assert_eq!(mock_psp_frame[0], 0xABCD_0000);

        assert_eq!(unsafe { nvic_set_irq_priority(96, 0x80) }, Err(ArchError::InvalidIrq));
        assert_eq!(unsafe { nvic_set_irq_priority(38, 0x80) }, Ok(()));

        // SHPR2/SHPR3 コア例外優先度および全 96 本の外部 NVIC IRQ 優先度 (0xA0 >= KERNEL_BASEPRI_MASK) 初期化検証
        let mut shpr2: u32 = 0x0012_3456;
        let mut shpr3: u32 = 0x0000_789A;
        let mut nvic_ipr = [0u32; EXTERNAL_IRQ_COUNT / 4];
        unsafe {
            configure_exception_and_nvic_priorities_at(
                &raw mut shpr2,
                &raw mut shpr3,
                nvic_ipr.as_mut_ptr(),
            );
        }
        assert_eq!(shpr2, 0xC012_3456); // SVCall = 0xC0, lower reserved bits preserved
        assert_eq!(shpr3, 0xE0FF_789A); // SysTick = 0xE0, PendSV = 0xFF
        assert!(DEFAULT_KERNEL_IRQ_PRIORITY >= KERNEL_BASEPRI_MASK);
        for word in nvic_ipr {
            assert_eq!(word, 0xA0A0_A0A0);
        }
    }

    #[test]
    fn systick_tickless_full_sleep_early_irq_wakeup_and_subtick_drift_compensation() {
        let mut regs = SysTickRegs {
            csr: 0,
            rvr: 0,
            cvr: 0,
            calib: 0,
        };
        let mut icsr: u32 = 0;

        // 16 MHz / 1000 Hz => 1 tick = 16,000 cycles, reload_1tick = 15,999, max_suppress = 1048 ticks
        unsafe {
            SysTickRegs::init_at(&raw mut regs, 16_000_000, 1000).unwrap();
        }
        let mut tickless =
            unsafe { SysTickTickless::new_at(&raw mut regs, &raw mut icsr, 16_000_000, 1000) }
                .unwrap();
        assert_eq!(tickless.max_suppress_ticks(), 1048);

        // 1. 100 ticks のフル満了スリープ検証
        assert_eq!(tickless.arm_suppress_ticks(100), 100);
        assert_eq!(regs.rvr, 100 * 16_000 - 1);
        // ハードウェアカウンタが 0 に到達して COUNTFLAG (bit 16) が立った状態を模擬
        regs.csr |= SysTickTickless::CSR_COUNTFLAG;
        regs.cvr = 0;
        assert_eq!(tickless.complete_sleep_and_restore(), 100);
        assert_eq!(icsr, SysTickTickless::ICSR_PENDSTCLR); // 二重カウント防止の PENDSTCLR 書込確認
        assert_eq!(regs.rvr, 15_999); // 通常 1-tick 周期へ自動復元
        assert_eq!(tickless.subtick_accum_cycles(), 0);

        // 2. 外部 UART/GPIO 割り込みによる途中早期起床（50 ticks 予定中 12.4 ticks = 198,400 cycles で起床）
        icsr = 0;
        assert_eq!(tickless.arm_suppress_ticks(50), 50);
        let programmed = regs.rvr; // 799,999
        // COUNTFLAG は立たず、CVR が 198,400 cycles だけ減少した状態で WFI から目覚めたことを模擬
        regs.cvr = programmed - (12 * 16_000 + 6_400);
        assert_eq!(tickless.complete_sleep_and_restore(), 12);
        assert_eq!(icsr, 0); // 満了していないため PENDSTCLR は不要
        assert_eq!(tickless.subtick_accum_cycles(), 6_400); // 0.4 tick 端数を正確に保持！

        // 3. 続けて 10 ticks スリープを要求すると、保持していた 0.4 tick 端数を差し引いた 9.6 ticks 分だけ RVR に装填され、
        //    満了時に正確に 10 ticks 経過・端数 0 へドリフトなく合流する！
        assert_eq!(tickless.arm_suppress_ticks(10), 10);
        assert_eq!(regs.rvr, (10 * 16_000 - 6_400) - 1);
        unsafe {
            core::ptr::write_volatile(&raw mut regs.csr, regs.csr | SysTickTickless::CSR_COUNTFLAG);
            core::ptr::write_volatile(&raw mut regs.cvr, 0);
        }
        assert_eq!(tickless.complete_sleep_and_restore(), 10);
        assert_eq!(regs.rvr, 15_999);
        assert_eq!(tickless.subtick_accum_cycles(), 0);
    }

    #[test]
    fn bootloader_vector_table_validation_and_jump_preparation() {
        let sram = (0x2000_0000u32, 0x2001_8000u32); // 96 KB SRAM
        let slot_b = (0x0803_8080u32, 0x0806_8000u32); // OTA Slot B (+128B header)

        // 1. 正常なベクタテーブル (MSP = SRAM 終端 8B 整列, Reset = Slot B 内 Thumb アドレス)
        let valid_vec = [0x2001_8000u32, 0x0803_8101u32];
        let target = unsafe {
            validate_boot_vector_table_at(valid_vec.as_ptr(), 0x0803_8080, sram, slot_b).unwrap()
        };
        assert_eq!(
            target,
            BootVectorTarget {
                vector_table_addr: 0x0803_8080,
                initial_msp: 0x2001_8000,
                reset_handler: 0x0803_8101,
            }
        );

        // 2. VTOR 非 128B 整列は拒否
        assert_eq!(
            unsafe { validate_boot_vector_table_at(valid_vec.as_ptr(), 0x0803_8040, sram, slot_b) },
            Err(ArchError::InvalidBootVector)
        );

        // 3. 未消去/白紙 Flash (0xFFFF_FFFF) は MSP 範囲外・非 8B 整列で拒否
        let blank_vec = [0xFFFF_FFFFu32, 0xFFFF_FFFFu32];
        assert_eq!(
            unsafe { validate_boot_vector_table_at(blank_vec.as_ptr(), 0x0803_8080, sram, slot_b) },
            Err(ArchError::InvalidBootVector)
        );

        // 4. Thumb ビット (bit 0) が 0 の Reset アドレスは INVSTATE 防止のため拒否
        let arm_mode_vec = [0x2001_8000u32, 0x0803_8100u32];
        assert_eq!(
            unsafe {
                validate_boot_vector_table_at(arm_mode_vec.as_ptr(), 0x0803_8080, sram, slot_b)
            },
            Err(ArchError::InvalidBootVector)
        );

        // 5. スロット外を指す Reset アドレスは拒否
        let oob_code_vec = [0x2001_8000u32, 0x0800_0101u32];
        assert_eq!(
            unsafe {
                validate_boot_vector_table_at(oob_code_vec.as_ptr(), 0x0803_8080, sram, slot_b)
            },
            Err(ArchError::InvalidBootVector)
        );

        // 6. ジャンプ前鎮静化シーケンス (SysTick 停止, NVIC ICER/ICPR クリア, ICSR 保留例外クリア, VTOR 書込)
        let mut systick = SysTickRegs {
            csr: 0b111,
            rvr: 15_999,
            cvr: 42,
            calib: 0,
        };
        let mut vtor = 0x0800_0000u32;
        let mut icer = [0u32; 3];
        let mut icpr = [0u32; 3];
        let mut icsr = 0u32;
        unsafe {
            prepare_for_bootloader_jump_at(
                &raw mut systick,
                &raw mut vtor,
                icer.as_mut_ptr(),
                icpr.as_mut_ptr(),
                &raw mut icsr,
                target.vector_table_addr,
            );
        }
        assert_eq!(systick.csr, 0);
        assert_eq!(systick.rvr, 0);
        assert_eq!(icer, [0xFFFF_FFFF; 3]);
        assert_eq!(icpr, [0xFFFF_FFFF; 3]);
        assert_eq!(icsr, (1 << 27) | (1 << 25));
        assert_eq!(vtor, 0x0803_8080);
    }
}
