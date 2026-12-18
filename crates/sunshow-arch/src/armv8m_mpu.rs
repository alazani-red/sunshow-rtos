//! ARMv8-M Mainline（Cortex-M33: STM32U5A5 等）向けの PMSAv8 MPU ハードウェア隔離および
//! `PSPLIM` スタック上限ガード実装。
//!
//! 設計方針の「選択的 MPU 隔離」に基づき、`MPU_CTRL.PRIVDEFENA = 1` を用いることで：
//! - **特権タスク（カーネル・ハードリアルタイム制御等）**：背景メモリマップでオーバーヘッドゼロ動作
//! - **非特権タスク（外部ネットワーク通信・プロトコルパーサ等）**：明示許可された MPU リージョン（自身のスタック、
//!   専用バッファ、許可された MMIO、読み取り専用 Flash）以外へのアクセスをハードウェアで即座に遮断する。

use crate::{ArchError, MpuRegion};

/// 静的共通 MPU リージョン（Region `0..=3`）の最大スロット数。
pub const MAX_COMMON_MPU_SLOTS: usize = 4;

/// タスク固有の動的 MPU リージョン（Region `4..=7`）の最大スロット数。
/// ARMv8-M の 4 連続エイリアスレジスタ（`RBAR` + `RBAR_A1..A3`）と 1 対 1 に対応する。
pub const MAX_TASK_MPU_SLOTS: usize = 4;

/// 動的タスク MPU スロットの開始リージョン番号（4 の倍数整列必須：`MPU_RNR[7:2] : alias[1:0]` 仕様に準拠）。
pub const DYNAMIC_TASK_MPU_BASE_REGION: u8 = 4;

/// メモリ空間の属性種別（`MPU_MAIR0` のインデックスに対応）。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum MemoryKind {
    /// 通常のキャッシュ可能 SRAM / Flash メモリ（MAIR Attr0 = `0xFF`）。
    Normal = 0,
    /// ペリフェラル MMIO レジスタ空間（MAIR Attr1 = `0x00`: Device-nGnRnE、必ず XN=1）。
    DeviceMmio = 1,
}

/// 非特権隔離タスクに許可する 1 つ分の PMSAv8 リージョン記述子。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Armv8mIsolationRegion {
    pub base_addr: usize,
    pub size_bytes: usize,
    pub writable: bool,
    pub executable: bool,
    pub kind: MemoryKind,
}

impl Armv8mIsolationRegion {
    /// 汎用 `MpuRegion` から通常メモリ領域として変換する。
    pub const fn from_generic(region: MpuRegion) -> Self {
        Self {
            base_addr: region.base_addr,
            size_bytes: region.size_bytes,
            writable: region.writable,
            executable: region.executable,
            kind: MemoryKind::Normal,
        }
    }

    /// 32 バイト境界アライメントおよび W^X（書き込み可能かつ実行可能の禁止）を検証し、
    /// PMSAv8 の `(RBAR, RLAR)` レジスタ値ペアを算出する。
    pub const fn encode_rbar_rlar(&self) -> Result<(u32, u32), ArchError> {
        // PMSAv8 は開始アドレス・サイズともに 32 バイト粒度を要求
        if self.size_bytes < 32
            || (self.base_addr & 0x1F) != 0
            || (self.size_bytes & 0x1F) != 0
        {
            return Err(ArchError::InvalidRegion);
        }
        // W^X セキュリティ原則：書き込み可能かつ実行可能な領域は拒否、Device MMIO の実行も拒否
        if (self.writable && self.executable)
            || (matches!(self.kind, MemoryKind::DeviceMmio) && self.executable)
        {
            return Err(ArchError::InvalidRegion);
        }
        let Some(end_minus_one) = self.base_addr.checked_add(self.size_bytes - 1) else {
            return Err(ArchError::InvalidRegion);
        };

        // RBAR:
        //   bits[31:5] = BASE[31:5]
        //   bits[4:3]  = SH (0b00 Non-shareable)
        //   bits[2:1]  = AP (0b01 = RW Any privilege, 0b11 = RO Any privilege)
        //   bit[0]     = XN (1 = Execute Never, 0 = Executable)
        let base_bits = (self.base_addr as u32) & !0x1F;
        let ap_bits: u32 = if self.writable { 0b01 << 1 } else { 0b11 << 1 };
        let xn_bit: u32 = if self.executable { 0 } else { 1 };
        let rbar = base_bits | ap_bits | xn_bit;

        // RLAR:
        //   bits[31:5] = LIMIT[31:5]
        //   bits[3:1]  = AttrIndx (0 = Normal, 1 = DeviceMmio)
        //   bit[0]     = EN (1)
        let limit_bits = (end_minus_one as u32) & !0x1F;
        let attr_idx = (self.kind as u32) << 1;
        let rlar = limit_bits | attr_idx | 1;

        Ok((rbar, rlar))
    }
}

/// ARMv8-M PMSAv8 MPU レジスタマップ（Base: `0xE000_ED90`）。
#[repr(C)]
pub struct Armv8mMpuRegs {
    pub typer: u32,      // 0x00 MPU Type Register (0xE000_ED90)
    pub ctrl: u32,       // 0x04 MPU Control Register (0xE000_ED94)
    pub rnr: u32,        // 0x08 MPU Region Number Register (0xE000_ED98)
    pub rbar: u32,       // 0x0C MPU Region Base Address Register (0xE000_ED9C)
    pub rlar: u32,       // 0x10 MPU Region Limit Address Register (0xE000_EDA0)
    pub rbar_a1: u32,    // 0x14
    pub rlar_a1: u32,    // 0x18
    pub rbar_a2: u32,    // 0x1C
    pub rlar_a2: u32,    // 0x20
    pub rbar_a3: u32,    // 0x24
    pub rlar_a3: u32,    // 0x28
    _reserved: u32,      // 0x2C
    pub mair0: u32,      // 0x30 MPU Memory Attribute Indirection Register 0 (0xE000_EDC0)
    pub mair1: u32,      // 0x34 MPU Memory Attribute Indirection Register 1 (0xE000_EDC4)
}

impl Armv8mMpuRegs {
    pub const BASE_ADDR: usize = 0xE000_ED90;
    pub const SCB_SHCSR_ADDR: usize = 0xE000_ED24;

    pub const CTRL_ENABLE: u32 = 1 << 0;
    pub const CTRL_HFNMIENA: u32 = 1 << 1;
    /// 特権モードではデフォルトメモリマップを許可し、非特権タスクのみホワイトリスト強制するビット。
    pub const CTRL_PRIVDEFENA: u32 = 1 << 2;

    /// `SCB->SHCSR`: MemManage (bit 16), BusFault (bit 17), UsageFault / PSPLIM STKOF (bit 18) の個別有効化ビット。
    pub const SHCSR_MEMFAULTENA: u32 = 1 << 16;
    pub const SHCSR_BUSFAULTENA: u32 = 1 << 17;
    pub const SHCSR_USGFAULTENA: u32 = 1 << 18;

    /// 指定された MPU レジスタブロックと `SCB->SHCSR` に非特権タスク用の単一隔離プロファイルを書き込む。
    ///
    /// # Safety
    /// `mpu` および `scb_shcsr` は有効なレジスタ（またはテスト用模擬メモリ）を指していること。
    pub unsafe fn apply_isolation_profile_at(
        mpu: *mut Self,
        scb_shcsr: *mut u32,
        regions: &[Armv8mIsolationRegion],
        out_rbar_rlar_log: Option<&mut [(u32, u32)]>,
    ) -> Result<(), ArchError> {
        // SAFETY: 呼び出し元が有効なレジスタポインタを保証している。
        let hw_regions = unsafe {
            let typer = core::ptr::read_volatile(&raw const (*mpu).typer);
            let count = ((typer >> 8) & 0xFF) as usize;
            if count == 0 { 8 } else { count }
        };

        if regions.len() > hw_regions {
            return Err(ArchError::MpuUnsupported);
        }

        // 先に全リージョンのバリデーション・エンコード・重複検査を完了させる（PMSAv8 は重複リージョンが即 MemManage Fault になる）
        let mut encoded = [(0u32, 0u32); 16];
        if regions.len() > encoded.len() {
            return Err(ArchError::MpuUnsupported);
        }
        for (i, reg) in regions.iter().enumerate() {
            let pair = reg.encode_rbar_rlar()?;
            let hi = extract_high_addr_bits(reg.base_addr);
            let mut j = 0;
            while j < i {
                let prev_hi = extract_high_addr_bits(regions[j].base_addr);
                if encoded_pairs_overlap_ext(encoded[j], prev_hi, pair, hi) {
                    return Err(ArchError::InvalidRegion);
                }
                j += 1;
            }
            encoded[i] = pair;
        }

        // SAFETY: バリデーション完了後に MPU を一旦無効化して書き換え、再有効化する。
        unsafe {
            // MemManage / BusFault / UsageFault (PSPLIM stack overflow) を個別有効化
            let shcsr = core::ptr::read_volatile(scb_shcsr);
            core::ptr::write_volatile(
                scb_shcsr,
                shcsr
                    | Self::SHCSR_MEMFAULTENA
                    | Self::SHCSR_BUSFAULTENA
                    | Self::SHCSR_USGFAULTENA,
            );

            // 設定変更中は MPU を停止
            core::ptr::write_volatile(&raw mut (*mpu).ctrl, 0);

            // Attr0 = 0xFF (Normal Memory), Attr1 = 0x00 (Device-nGnRnE)
            core::ptr::write_volatile(&raw mut (*mpu).mair0, 0x0000_00FF);

            // 使用リージョンを設定し、残りの未使用リージョンは明示的に無効化 (RLAR = 0)
            for idx in 0..hw_regions {
                core::ptr::write_volatile(&raw mut (*mpu).rnr, idx as u32);
                if idx < regions.len() {
                    let (rbar, rlar) = encoded[idx];
                    core::ptr::write_volatile(&raw mut (*mpu).rbar, rbar);
                    core::ptr::write_volatile(&raw mut (*mpu).rlar, rlar);
                } else {
                    core::ptr::write_volatile(&raw mut (*mpu).rbar, 0);
                    core::ptr::write_volatile(&raw mut (*mpu).rlar, 0);
                }
            }

            // ENABLE | PRIVDEFENA で MPU を有効化（HFNMIENA=0 により緊急 Fault ハンドラは常に動作保証）
            core::ptr::write_volatile(
                &raw mut (*mpu).ctrl,
                Self::CTRL_ENABLE | Self::CTRL_PRIVDEFENA,
            );

            #[cfg(target_arch = "arm")]
            {
                core::arch::asm!("dsb", "isb", options(nomem, nostack, preserves_flags));
            }
        }

        if let Some(log) = out_rbar_rlar_log {
            for (dst, src) in log.iter_mut().zip(encoded.iter().take(regions.len())) {
                *dst = *src;
            }
        }

        Ok(())
    }

    /// 複数非特権タスク隔離向けのパーティション型 MPU 初期化：
    /// - Region `0..=3`: 全非特権タスク共通の静的リージョン（Flash コード & `.rodata` 等）を設定
    /// - Region `4..=7`: `PendSV` コンテキストスイッチ時にタスク単位で動的切替するスロットとしてクリア予約
    ///
    /// 戻り値として検証・エンコード済みの共通 [`TaskMpuSlots`] を返す。
    ///
    /// # Safety
    /// `mpu` および `scb_shcsr` は有効なレジスタ（またはテスト用模擬メモリ）を指していること。
    pub unsafe fn init_partitioned_at(
        mpu: *mut Self,
        scb_shcsr: *mut u32,
        common_regions: &[Armv8mIsolationRegion],
    ) -> Result<TaskMpuSlots, ArchError> {
        if common_regions.len() > MAX_COMMON_MPU_SLOTS {
            return Err(ArchError::MpuUnsupported);
        }
        // SAFETY: 呼び出し元が有効なレジスタポインタを保証している。
        let hw_regions = unsafe {
            let typer = core::ptr::read_volatile(&raw const (*mpu).typer);
            let count = ((typer >> 8) & 0xFF) as usize;
            if count == 0 { 8 } else { count }
        };
        if hw_regions < (DYNAMIC_TASK_MPU_BASE_REGION as usize) + MAX_TASK_MPU_SLOTS {
            return Err(ArchError::MpuUnsupported);
        }

        let common_slots = TaskMpuSlots::from_regions(common_regions)?;

        // SAFETY: 共通スロット検証後に SHCSR, MAIR0, Region 0..hw_regions を初期化して MPU を有効化する。
        unsafe {
            let shcsr = core::ptr::read_volatile(scb_shcsr);
            core::ptr::write_volatile(
                scb_shcsr,
                shcsr
                    | Self::SHCSR_MEMFAULTENA
                    | Self::SHCSR_BUSFAULTENA
                    | Self::SHCSR_USGFAULTENA,
            );

            core::ptr::write_volatile(&raw mut (*mpu).ctrl, 0);
            core::ptr::write_volatile(&raw mut (*mpu).mair0, 0x0000_00FF);

            for idx in 0..hw_regions {
                core::ptr::write_volatile(&raw mut (*mpu).rnr, idx as u32);
                if idx < MAX_COMMON_MPU_SLOTS {
                    let (rbar, rlar) = common_slots.pairs[idx];
                    core::ptr::write_volatile(&raw mut (*mpu).rbar, rbar);
                    core::ptr::write_volatile(&raw mut (*mpu).rlar, rlar);
                } else {
                    core::ptr::write_volatile(&raw mut (*mpu).rbar, 0);
                    core::ptr::write_volatile(&raw mut (*mpu).rlar, 0);
                }
            }

            core::ptr::write_volatile(
                &raw mut (*mpu).ctrl,
                Self::CTRL_ENABLE | Self::CTRL_PRIVDEFENA,
            );

            #[cfg(target_arch = "arm")]
            {
                core::arch::asm!("dsb", "isb", options(nomem, nostack, preserves_flags));
            }
        }

        Ok(common_slots)
    }

    /// `PendSV` コンテキストスイッチ時に、次実行の非特権タスク専用の動的 4 リージョン（Region `4..=7`）を
    /// ARMv8-M エイリアスレジスタ（`RBAR..RLAR_A3`）への単一バースト書き込みで高速適用する。
    ///
    /// 未使用スロットは `(0, 0)` が書き込まれるため、前タスクのアクセス権が残留しない。
    ///
    /// # Safety
    /// `mpu` は有効な `Armv8mMpuRegs` を指し、特権モード（`PendSV` 等）から呼び出すこと。
    #[inline]
    pub unsafe fn switch_dynamic_slots_at(mpu: *mut Self, slots: &TaskMpuSlots) {
        // SAFETY: 特権モード中は MPU_CTRL=0 でも背景マップで安全に動作し、
        // RNR=4 (4の倍数) に対して RBAR, RBAR_A1, RBAR_A2, RBAR_A3 が正確に Region 4, 5, 6, 7 を更新する。
        unsafe {
            core::ptr::write_volatile(&raw mut (*mpu).ctrl, 0);
            core::ptr::write_volatile(
                &raw mut (*mpu).rnr,
                DYNAMIC_TASK_MPU_BASE_REGION as u32,
            );

            core::ptr::write_volatile(&raw mut (*mpu).rbar, slots.pairs[0].0);
            core::ptr::write_volatile(&raw mut (*mpu).rlar, slots.pairs[0].1);

            core::ptr::write_volatile(&raw mut (*mpu).rbar_a1, slots.pairs[1].0);
            core::ptr::write_volatile(&raw mut (*mpu).rlar_a1, slots.pairs[1].1);

            core::ptr::write_volatile(&raw mut (*mpu).rbar_a2, slots.pairs[2].0);
            core::ptr::write_volatile(&raw mut (*mpu).rlar_a2, slots.pairs[2].1);

            core::ptr::write_volatile(&raw mut (*mpu).rbar_a3, slots.pairs[3].0);
            core::ptr::write_volatile(&raw mut (*mpu).rlar_a3, slots.pairs[3].1);

            core::ptr::write_volatile(
                &raw mut (*mpu).ctrl,
                Self::CTRL_ENABLE | Self::CTRL_PRIVDEFENA,
            );

            #[cfg(target_arch = "arm")]
            {
                core::arch::asm!("dsb", "isb", options(nomem, nostack, preserves_flags));
            }
        }
    }
}

/// 2 つのエンコード済み `(RBAR, RLAR)` ペア（および 64-bit ホストテスト時の上位アドレスビット）の範囲が重複しているかを判定する。
/// PMSAv8 では複数有効リージョンの重複アクセスがハードウェアで `MemManage` Fault となるため事前検証で防止する。
#[inline]
pub const fn encoded_pairs_overlap_ext(
    a: (u32, u32),
    a_high: usize,
    b: (u32, u32),
    b_high: usize,
) -> bool {
    if (a.1 & 1) == 0 || (b.1 & 1) == 0 {
        return false;
    }
    if a_high != b_high {
        return false;
    }
    let a_base = a.0 & !0x1F;
    let a_end = (a.1 & !0x1F) | 0x1F;
    let b_base = b.0 & !0x1F;
    let b_end = (b.1 & !0x1F) | 0x1F;
    a_base <= b_end && b_base <= a_end
}

/// 32-bit アドレス空間における 2 つのエンコード済み `(RBAR, RLAR)` ペアの重複判定。
#[inline]
pub const fn encoded_pairs_overlap(a: (u32, u32), b: (u32, u32)) -> bool {
    encoded_pairs_overlap_ext(a, 0, b, 0)
}

/// 1 つのエンコード済み `(RBAR, RLAR)` ペアが、指定された非特権メモリアクセスを許可するか `O(1)` 判定する。
#[inline]
pub const fn encoded_pair_allows_access_ext(
    rbar: u32,
    rlar: u32,
    high_addr_bits: usize,
    addr: usize,
    len: usize,
    is_write: bool,
    is_exec: bool,
) -> bool {
    if len == 0 {
        return true;
    }
    if (rlar & 1) == 0 {
        return false;
    }
    let Some(last_byte) = addr.checked_add(len - 1) else {
        return false;
    };
    let reg_base = high_addr_bits | ((rbar & !0x1F) as usize);
    let reg_end_incl = high_addr_bits | (((rlar & !0x1F) | 0x1F) as usize);
    if addr < reg_base || last_byte > reg_end_incl {
        return false;
    }
    let writable = ((rbar >> 1) & 0b11) == 0b01;
    let executable = (rbar & 1) == 0;
    if writable && executable {
        return false;
    }
    if is_write && !writable {
        return false;
    }
    if is_exec && !executable {
        return false;
    }
    true
}

/// 32-bit アドレス空間におけるエンコード済み `(RBAR, RLAR)` ペアのアクセス許可判定。
#[inline]
pub const fn encoded_pair_allows_access(
    rbar: u32,
    rlar: u32,
    addr: usize,
    len: usize,
    is_write: bool,
    is_exec: bool,
) -> bool {
    encoded_pair_allows_access_ext(rbar, rlar, 0, addr, len, is_write, is_exec)
}

#[inline]
const fn extract_high_addr_bits(addr: usize) -> usize {
    #[cfg(target_pointer_width = "32")]
    {
        let _ = addr;
        0
    }
    #[cfg(not(target_pointer_width = "32"))]
    {
        addr & !0xFFFF_FFFFusize
    }
}

/// タスク単位（または共通枠単位）で保持する事前検証・エンコード済みの PMSAv8 4 リージョンスロット。
///
/// - 32-bit ARM 実機では追加オーバーヘッドゼロの `(u32, u32) * 4` 構成で `MPU_RBAR..RLAR_A3` へ直結
/// - 64-bit ホスト単体テスト時のみ上位アドレスビットを補助保持し、ホスト実メモリに対する `SVC` 境界検査テストも完全動作させる
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TaskMpuSlots {
    pub pairs: [(u32, u32); MAX_TASK_MPU_SLOTS],
    pub active_count: u8,
    #[cfg(not(target_pointer_width = "32"))]
    host_high_bits: [usize; MAX_TASK_MPU_SLOTS],
}

impl Default for TaskMpuSlots {
    fn default() -> Self {
        Self::empty()
    }
}

impl TaskMpuSlots {
    /// 全スロット無効の空プロファイルを返す。
    #[inline]
    pub const fn empty() -> Self {
        Self {
            pairs: [(0, 0); MAX_TASK_MPU_SLOTS],
            active_count: 0,
            #[cfg(not(target_pointer_width = "32"))]
            host_high_bits: [0; MAX_TASK_MPU_SLOTS],
        }
    }

    #[inline]
    pub const fn is_empty(&self) -> bool {
        self.active_count == 0
    }

    #[inline]
    const fn slot_high_bits(&self, idx: usize) -> usize {
        #[cfg(target_pointer_width = "32")]
        {
            let _ = idx;
            0
        }
        #[cfg(not(target_pointer_width = "32"))]
        {
            self.host_high_bits[idx]
        }
    }

    /// リージョン配列（最大 4 個）から W^X・32B アライメント・重複禁止を検証して事前エンコードする。
    pub const fn from_regions(regions: &[Armv8mIsolationRegion]) -> Result<Self, ArchError> {
        if regions.len() > MAX_TASK_MPU_SLOTS {
            return Err(ArchError::MpuUnsupported);
        }
        let mut pairs = [(0u32, 0u32); MAX_TASK_MPU_SLOTS];
        #[cfg(not(target_pointer_width = "32"))]
        let mut host_high_bits = [0usize; MAX_TASK_MPU_SLOTS];

        let mut i = 0;
        while i < regions.len() {
            let pair = match regions[i].encode_rbar_rlar() {
                Ok(p) => p,
                Err(e) => return Err(e),
            };
            let hi = extract_high_addr_bits(regions[i].base_addr);
            let Some(end_minus_one) = regions[i]
                .base_addr
                .checked_add(regions[i].size_bytes.saturating_sub(1))
            else {
                return Err(ArchError::InvalidRegion);
            };
            if extract_high_addr_bits(end_minus_one) != hi {
                return Err(ArchError::InvalidRegion);
            }

            let mut j = 0;
            while j < i {
                #[cfg(target_pointer_width = "32")]
                let prev_hi = 0usize;
                #[cfg(not(target_pointer_width = "32"))]
                let prev_hi = host_high_bits[j];

                if encoded_pairs_overlap_ext(pairs[j], prev_hi, pair, hi) {
                    return Err(ArchError::InvalidRegion);
                }
                j += 1;
            }
            pairs[i] = pair;
            #[cfg(not(target_pointer_width = "32"))]
            {
                host_high_bits[i] = hi;
            }
            i += 1;
        }
        Ok(Self {
            pairs,
            active_count: regions.len() as u8,
            #[cfg(not(target_pointer_width = "32"))]
            host_high_bits,
        })
    }

    /// 別の [`TaskMpuSlots`]（例：共通リージョン枠）とアドレス重複がないかを判定する。
    pub const fn overlaps_with(&self, other: &Self) -> bool {
        let mut i = 0;
        while i < MAX_TASK_MPU_SLOTS {
            let mut j = 0;
            while j < MAX_TASK_MPU_SLOTS {
                if encoded_pairs_overlap_ext(
                    self.pairs[i],
                    self.slot_high_bits(i),
                    other.pairs[j],
                    other.slot_high_bits(j),
                ) {
                    return true;
                }
                j += 1;
            }
            i += 1;
        }
        false
    }

    /// 本スロット群のいずれか単一リージョン内で `(addr, len, is_write, is_exec)` アクセスが許可されるか判定する。
    #[inline]
    pub const fn allows_access(
        &self,
        addr: usize,
        len: usize,
        is_write: bool,
        is_exec: bool,
    ) -> bool {
        if len == 0 {
            return true;
        }
        let mut i = 0;
        while i < MAX_TASK_MPU_SLOTS {
            let (rbar, rlar) = self.pairs[i];
            if encoded_pair_allows_access_ext(
                rbar,
                rlar,
                self.slot_high_bits(i),
                addr,
                len,
                is_write,
                is_exec,
            ) {
                return true;
            }
            i += 1;
        }
        false
    }
}

/// 実機 ARMv8-M（`feature = "mpu"` 有効時）のハードウェア MPU 動的スロット（Region `4..=7`）を更新する。
/// `mpu` feature 無効ターゲット（Cortex-M0+ / M4 最小構成）では完全なゼロコスト no-op となる。
///
/// # Safety
/// 特権モード（`PendSV` ハンドラ等）から呼び出すこと。
#[inline]
pub unsafe fn apply_armv8m_task_mpu_slots(slots: &TaskMpuSlots) {
    #[cfg(all(target_arch = "arm", feature = "mpu"))]
    {
        // SAFETY: ARMv8-M 特権モードから固定の PMSAv8 MPU ベースアドレス (0xE000_ED90) を更新する。
        unsafe {
            Armv8mMpuRegs::switch_dynamic_slots_at(
                Armv8mMpuRegs::BASE_ADDR as *mut Armv8mMpuRegs,
                slots,
            );
        }
    }
    let _ = slots;
}

/// ARMv8-M の `PSPLIM`（Process Stack Pointer Limit）レジスタを設定し、
/// タスクスタックの下限突破をハードウェア（UsageFault `STKOF`）で即時検知させる。
///
/// # Safety
/// ARMv8-M 特権モードから呼び出すこと。
#[inline]
pub unsafe fn set_armv8m_psplim(stack_limit: usize) {
    #[cfg(all(target_arch = "arm", feature = "mpu"))]
    {
        // SAFETY: PSPLIM への書き込みは現在の PSP 下限ガードを更新するのみ。
        unsafe {
            core::arch::asm!(
                "msr PSPLIM, {0}",
                in(reg) stack_limit,
                options(nomem, nostack, preserves_flags)
            );
        }
    }
    let _ = stack_limit;
}

/// ホスト単体テスト・事前検証用：指定された非特権隔離プロファイルのもとで、
/// 非特権タスクによるメモリアクセス `(addr, len, write, execute)` が許可されるかを厳密判定する。
pub fn check_unprivileged_access(
    regions: &[Armv8mIsolationRegion],
    addr: usize,
    len: usize,
    is_write: bool,
    is_exec: bool,
) -> Result<(), ArchError> {
    if len == 0 {
        return Ok(());
    }
    let Some(end_excl) = addr.checked_add(len) else {
        return Err(ArchError::InvalidRegion);
    };

    for reg in regions {
        let _ = reg.encode_rbar_rlar()?;
        let Some(reg_end) = reg.base_addr.checked_add(reg.size_bytes) else {
            continue;
        };
        if addr >= reg.base_addr && end_excl <= reg_end {
            if is_write && !reg.writable {
                return Err(ArchError::InvalidRegion);
            }
            if is_exec && !reg.executable {
                return Err(ArchError::InvalidRegion);
            }
            return Ok(());
        }
    }
    Err(ArchError::InvalidRegion)
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::mem::offset_of;

    #[test]
    fn armv8m_pmsav8_register_offsets_and_wx_enforcement() {
        assert_eq!(offset_of!(Armv8mMpuRegs, typer), 0x00);
        assert_eq!(offset_of!(Armv8mMpuRegs, ctrl), 0x04);
        assert_eq!(offset_of!(Armv8mMpuRegs, rnr), 0x08);
        assert_eq!(offset_of!(Armv8mMpuRegs, rbar), 0x0C);
        assert_eq!(offset_of!(Armv8mMpuRegs, rlar), 0x10);
        assert_eq!(offset_of!(Armv8mMpuRegs, mair0), 0x30);

        // W^X 違反（書き込み可能かつ実行可能）はコンパイル/構成時に確実に拒否される
        let wx_bad = Armv8mIsolationRegion {
            base_addr: 0x2000_0000,
            size_bytes: 1024,
            writable: true,
            executable: true,
            kind: MemoryKind::Normal,
        };
        assert_eq!(wx_bad.encode_rbar_rlar(), Err(ArchError::InvalidRegion));
    }

    #[test]
    fn armv8m_mpu_profile_blocks_unauthorized_mmio_access() {
        let mut mpu: Armv8mMpuRegs = unsafe { core::mem::zeroed() };
        mpu.typer = 8 << 8; // 8 regions supported
        let mut shcsr: u32 = 0;

        // 非特権通信タスク用のホワイトリスト：
        // 1. Flash コード (RO, Exec)
        // 2. タスク専用スタック & ワーク RAM (RW, XN)
        // 3. 通信用 LPUART1 MMIO のみ (RW, Device, XN)
        let profile = [
            Armv8mIsolationRegion {
                base_addr: 0x0800_0000,
                size_bytes: 64 * 1024,
                writable: false,
                executable: true,
                kind: MemoryKind::Normal,
            },
            Armv8mIsolationRegion {
                base_addr: 0x2001_0000,
                size_bytes: 4096,
                writable: true,
                executable: false,
                kind: MemoryKind::Normal,
            },
            Armv8mIsolationRegion {
                base_addr: 0x4600_2400, // LPUART1
                size_bytes: 1024,
                writable: true,
                executable: false,
                kind: MemoryKind::DeviceMmio,
            },
        ];

        let mut pairs = [(0u32, 0u32); 3];
        unsafe {
            Armv8mMpuRegs::apply_isolation_profile_at(
                &raw mut mpu,
                &raw mut shcsr,
                &profile,
                Some(&mut pairs),
            )
            .unwrap();
        }

        assert_eq!(
            mpu.ctrl,
            Armv8mMpuRegs::CTRL_ENABLE | Armv8mMpuRegs::CTRL_PRIVDEFENA
        );
        assert_ne!(shcsr & Armv8mMpuRegs::SHCSR_MEMFAULTENA, 0);
        assert_ne!(shcsr & Armv8mMpuRegs::SHCSR_USGFAULTENA, 0);

        // 許可された LPUART1 と専用 RAM への書き込みは通る
        assert!(check_unprivileged_access(&profile, 0x4600_2428, 4, true, false).is_ok());
        assert!(check_unprivileged_access(&profile, 0x2001_0100, 16, true, false).is_ok());

        // 許可されていない特権 GPIO MMIO (0x4202_1400) やカーネル RAM (0x2000_0000) へのアクセスは遮断される！
        assert_eq!(
            check_unprivileged_access(&profile, 0x4202_1418, 4, true, false),
            Err(ArchError::InvalidRegion)
        );
        assert_eq!(
            check_unprivileged_access(&profile, 0x2000_0100, 4, false, false),
            Err(ArchError::InvalidRegion)
        );
        // Flash への書き込みや RAM 上でのコード実行も遮断される！
        assert_eq!(
            check_unprivileged_access(&profile, 0x0800_0100, 4, true, false),
            Err(ArchError::InvalidRegion)
        );
        assert_eq!(
            check_unprivileged_access(&profile, 0x2001_0000, 4, false, true),
            Err(ArchError::InvalidRegion)
        );
    }

    #[test]
    fn per_task_mpu_slots_reject_overlap_and_switch_via_alias_registers() {
        let mut mpu: Armv8mMpuRegs = unsafe { core::mem::zeroed() };
        mpu.typer = 8 << 8;
        let mut shcsr: u32 = 0;

        let common = [Armv8mIsolationRegion {
            base_addr: 0x0800_0000,
            size_bytes: 128 * 1024,
            writable: false,
            executable: true,
            kind: MemoryKind::Normal,
        }];
        let common_slots = unsafe {
            Armv8mMpuRegs::init_partitioned_at(&raw mut mpu, &raw mut shcsr, &common).unwrap()
        };
        assert_ne!(shcsr & Armv8mMpuRegs::SHCSR_BUSFAULTENA, 0);

        // 重複リージョンは PMSAv8 Region Overlap Fault 防止のため事前拒否されること
        let overlapping = [
            Armv8mIsolationRegion {
                base_addr: 0x2001_0000,
                size_bytes: 1024,
                writable: true,
                executable: false,
                kind: MemoryKind::Normal,
            },
            Armv8mIsolationRegion {
                base_addr: 0x2001_0200,
                size_bytes: 512,
                writable: true,
                executable: false,
                kind: MemoryKind::Normal,
            },
        ];
        assert_eq!(
            TaskMpuSlots::from_regions(&overlapping),
            Err(ArchError::InvalidRegion)
        );

        // 非特権タスク A (0x2001_0000..+4KB + LPUART1) と 非特権タスク B (0x2002_0000..+4KB) の相互隔離
        let task_a = TaskMpuSlots::from_regions(&[
            Armv8mIsolationRegion {
                base_addr: 0x2001_0000,
                size_bytes: 4096,
                writable: true,
                executable: false,
                kind: MemoryKind::Normal,
            },
            Armv8mIsolationRegion {
                base_addr: 0x4600_2400,
                size_bytes: 1024,
                writable: true,
                executable: false,
                kind: MemoryKind::DeviceMmio,
            },
        ])
        .unwrap();
        let task_b = TaskMpuSlots::from_regions(&[Armv8mIsolationRegion {
            base_addr: 0x2002_0000,
            size_bytes: 4096,
            writable: true,
            executable: false,
            kind: MemoryKind::Normal,
        }])
        .unwrap();

        assert!(!task_a.overlaps_with(&common_slots));
        assert!(!task_b.overlaps_with(&common_slots));

        // タスク A は自領域のみ RW 可能、タスク B の RAM や オーバーフロー長は拒否
        assert!(task_a.allows_access(0x2001_0000, 4096, true, false));
        assert!(!task_a.allows_access(0x2001_0000, 4097, false, false));
        assert!(!task_a.allows_access(0x2002_0000, 4, false, false));
        assert!(!task_a.allows_access(usize::MAX - 3, 8, false, false));

        // タスク A へ動的スイッチ -> RNR=4 および RBAR..RLAR_A3 に反映
        unsafe {
            Armv8mMpuRegs::switch_dynamic_slots_at(&raw mut mpu, &task_a);
        }
        assert_eq!(mpu.rnr, DYNAMIC_TASK_MPU_BASE_REGION as u32);
        assert_eq!(mpu.rbar, task_a.pairs[0].0);
        assert_eq!(mpu.rlar, task_a.pairs[0].1);
        assert_eq!(mpu.rbar_a1, task_a.pairs[1].0);
        assert_eq!(mpu.rlar_a1, task_a.pairs[1].1);

        // タスク B へ動的スイッチ -> スロット 1 (タスク A の LPUART1) が確実に (0, 0) クリアされ権限残留しないこと！
        unsafe {
            Armv8mMpuRegs::switch_dynamic_slots_at(&raw mut mpu, &task_b);
        }
        assert_eq!(mpu.rbar, task_b.pairs[0].0);
        assert_eq!(mpu.rlar, task_b.pairs[0].1);
        assert_eq!(mpu.rbar_a1, 0);
        assert_eq!(mpu.rlar_a1, 0);
    }
}
