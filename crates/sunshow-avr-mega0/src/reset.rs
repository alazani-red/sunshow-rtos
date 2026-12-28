//! ATmega4809 のリセット要因とソフトウェアリセット要求。

use core::ptr::{read_volatile, write_volatile};
use sunshow_arch::avr::write_ccp_protected;
use sunshow_hal::{ResetController, ResetReason};

use crate::RSTCTRL_BASE;

/// `RSTFR` に同時に記録され得るリセット要因。複数のビットは `|` で組み合わせる。
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
#[repr(transparent)]
pub struct ResetFlags(u8);

impl ResetFlags {
    /// 電源投入。
    pub const PORF: Self = Self(1 << 0);
    /// 電源電圧低下。
    pub const BORF: Self = Self(1 << 1);
    /// 外部リセット。
    pub const EXTRF: Self = Self(1 << 2);
    /// ウォッチドッグ。
    pub const WDRF: Self = Self(1 << 3);
    /// ソフトウェアリセット。
    pub const SWRF: Self = Self(1 << 4);
    /// UPDI リセット。
    pub const UPDIRF: Self = Self(1 << 5);
    /// ATmega4809 が定義する全要因。上位 2 ビットは予約領域。
    pub const ALL: Self = Self(0x3f);

    pub const fn bits(self) -> u8 {
        self.0
    }

    /// 指定した要因がすべて記録されているかを返す。
    pub const fn contains(self, flags: Self) -> bool {
        self.0 & flags.0 == flags.0
    }
}

impl core::ops::BitOr for ResetFlags {
    type Output = Self;

    fn bitor(self, rhs: Self) -> Self {
        Self(self.0 | rhs.0)
    }
}

#[repr(C)]
struct RstCtrlRegs {
    rstfr: u8, // +0x00 (W1C)
    swrr: u8,  // +0x01 (CCP)
}

/// リセット制御レジスタの単独所有者。取得時にリセット要因を変更しない。
pub struct Mega0Reset {
    regs: *mut RstCtrlRegs,
}

impl Mega0Reset {
    /// `RSTCTRL` を取得する。
    ///
    /// # Safety
    /// ATmega4809 上で呼び出し、使用中は ISR を含めて `RSTCTRL` を排他所有すること。
    pub unsafe fn new() -> Self {
        Self {
            regs: RSTCTRL_BASE as *mut RstCtrlRegs,
        }
    }

    /// 未クリアの要因を一度の読み出しで取得する。予約ビットを除外する。
    #[inline]
    pub fn flags(&self) -> ResetFlags {
        // SAFETY: new の契約により RSTFR は読み出し可能。
        let bits = unsafe { read_volatile(&raw const (*self.regs).rstfr) };
        ResetFlags(bits & ResetFlags::ALL.bits())
    }

    /// 指定した要因だけをクリアする。読み取った値をそのまま渡すと観測済みの全要因を消す。
    #[inline]
    pub fn clear_flags(&mut self, flags: ResetFlags) {
        // SAFETY: RSTFR は W1C。読み出し・変更・書き戻しを避け、指定マスクのみを書き込む。
        unsafe { write_volatile(&raw mut (*self.regs).rstfr, flags.bits()) };
    }

    /// `SWRR.SWRE` にソフトウェアリセットを要求する。過去の要因を自動消去しない。
    ///
    /// 永続化などの終了処理は事前に完了させること。要求後の処理継続や
    /// リセット完了を保証しない。必要なフォールバックは呼び出し側で用意する。
    #[inline]
    pub fn request_software_reset(&mut self) {
        const SWRE: u8 = 1 << 0;
        // SAFETY: new の契約で SWRR を排他所有。CCP 解除と書き込みは arch に委ねる。
        unsafe { write_ccp_protected(&raw mut (*self.regs).swrr, SWRE) };
    }
}

impl ResetController for Mega0Reset {
    fn reset_reason(&self) -> ResetReason {
        let flags = self.flags();
        let mut reason = ResetReason::NONE;
        if flags.contains(ResetFlags::PORF) {
            reason |= ResetReason::POWER_ON;
        }
        if flags.contains(ResetFlags::BORF) {
            reason |= ResetReason::BROWN_OUT;
        }
        if flags.contains(ResetFlags::EXTRF) {
            reason |= ResetReason::EXTERNAL_PIN;
        }
        if flags.contains(ResetFlags::WDRF) {
            reason |= ResetReason::WATCHDOG;
        }
        if flags.contains(ResetFlags::SWRF) {
            reason |= ResetReason::SOFTWARE;
        }
        if flags.contains(ResetFlags::UPDIRF) {
            reason |= ResetReason::DEBUG_PROBE;
        }
        reason
    }

    fn clear_reset_reason(&mut self) {
        self.clear_flags(ResetFlags::ALL);
    }

    fn request_software_reset(&mut self) {
        Mega0Reset::request_software_reset(self);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn register_map_and_masks_match_atmega4809() {
        assert_eq!(RSTCTRL_BASE, 0x0040);
        assert_eq!(core::mem::offset_of!(RstCtrlRegs, rstfr), 0);
        assert_eq!(core::mem::offset_of!(RstCtrlRegs, swrr), 1);
        let causes = [
            ResetFlags::PORF,
            ResetFlags::BORF,
            ResetFlags::EXTRF,
            ResetFlags::WDRF,
            ResetFlags::SWRF,
            ResetFlags::UPDIRF,
        ];
        assert_eq!(causes.map(ResetFlags::bits), [1, 2, 4, 8, 16, 32]);
        assert_eq!(ResetFlags::ALL.bits(), 0x3f);
    }

    #[test]
    fn read_is_non_destructive_and_clear_writes_only_selected_bits() {
        let mut regs = RstCtrlRegs {
            rstfr: 0xeb,
            swrr: 0,
        };
        let mut reset = Mega0Reset {
            regs: &raw mut regs,
        };
        let flags = reset.flags();
        assert_eq!(flags.bits(), 0x2b);
        assert!(flags.contains(ResetFlags::WDRF | ResetFlags::UPDIRF));
        assert!(!flags.contains(ResetFlags::WDRF | ResetFlags::SWRF));
        assert_eq!(regs.rstfr, 0xeb);

        // 模擬 RAM に残る値は W1C へ書いたバス値。
        reset.clear_flags(ResetFlags::WDRF);
        assert_eq!(regs.rstfr, 0x08);
        reset.clear_flags(ResetFlags::PORF | ResetFlags::BORF);
        assert_eq!(regs.rstfr, 0x03);
        reset.clear_flags(flags);
        assert_eq!(regs.rstfr, 0x2b);
        assert_eq!(regs.swrr, 0);
    }

    #[test]
    fn software_reset_request_leaves_causes_untouched() {
        let mut regs = RstCtrlRegs {
            rstfr: 0x12,
            swrr: 0,
        };
        let mut reset = Mega0Reset {
            regs: &raw mut regs,
        };
        reset.request_software_reset();
        assert_eq!(regs.swrr, 0x01);
        assert_eq!(regs.rstfr, 0x12);
    }

    #[test]
    fn reset_controller_trait_maps_flags_clears_and_requests_reset() {
        let mut regs = RstCtrlRegs {
            rstfr: 0xC0 | ResetFlags::ALL.bits(),
            swrr: 0,
        };
        let mut reset = Mega0Reset {
            regs: &raw mut regs,
        };
        let ctl: &mut dyn ResetController = &mut reset;
        let reason = ctl.reset_reason();
        assert!(reason.contains(ResetReason::POWER_ON));
        assert!(reason.contains(ResetReason::BROWN_OUT));
        assert!(reason.contains(ResetReason::EXTERNAL_PIN));
        assert!(reason.contains(ResetReason::WATCHDOG));
        assert!(reason.contains(ResetReason::SOFTWARE));
        assert!(reason.contains(ResetReason::DEBUG_PROBE));
        assert!(!reason.contains(ResetReason::LOW_POWER));
        assert!(!reason.contains(ResetReason::OPTION_BYTE));

        ctl.clear_reset_reason();
        assert_eq!(regs.rstfr, ResetFlags::ALL.bits());
        ctl.request_software_reset();
        assert_eq!(regs.swrr, 0x01);
    }
}
