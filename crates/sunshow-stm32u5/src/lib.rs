#![no_std]
//! `sunshow-stm32u5`: STM32U575/585/595/5A5 (RM0456) 向け軽量レジスタレベル汎用 HAL ドライバ。
//!
//! 特定の応用製品や基板に依存せず、STM32U5 シリーズ標準の以下のハードウェア機構を抽象化する：
//! - **RCC** (`0x4602_0C00`): GPIOA..I (`AHB2ENR1`), `USART1/2` / `LPUART1`, `SPI1/2`, `I2C1/2`, HSI16 (16MHz) 選択
//! - **PWR** (`0x4602_0800`): `GPIOG` (`PG2..PG15`) 利用時に必須となる独立 I/O 電源 `VDDIO2` (`SVMCR.IO2SV`) 有効化
//! - **GPIO** (`0x4202_0000..`): 所有権 `Pin` を消費する `DigitalOutput` / `DigitalInput` / Push-Pull & Open-Drain AF 構成
//! - **USART / LPUART** (`USART1`, `USART2`, `LPUART1`): 8段 FIFO・LPUART 256倍 BRR・`SerialPort` & `NonBlockingSerialHw`
//! - **SPI v2** (`SPI1 = 0x4001_3000`, `SPI2 = 0x4000_3800`): 独立 `TXDR`/`RXDR` 8-bit FIFO アクセス対応 `SpiBus`
//! - **I2C v2** (`I2C1 = 0x4000_5400`, `I2C2 = 0x4000_5800`): `TIMINGR` / `CR2.AUTOEND` / NACK 自動解除対応 `I2cBus`
//! - **IWDG** (`0x4000_3000`): ミリ秒指定自動分周対応 `HardwareWatchdog`
//! - **EXTI** (`0x4602_2000`): 統合 8-bit `EXTICR`・独立 `RPR1`/`FPR1` エッジ割り込み入力 (`ExtiLineHw`)
//! - **FLASH** (`0x4002_2000`): 8 KB ページ消去・128-bit Quad-Word ECC 書き込み対応内蔵 `NorFlash` ドライバ

#[cfg(test)]
extern crate std;

use sunshow_hal::{
    Alternate, AlternateOpenDrain, DigitalInput, DigitalOutput, ExtiEdge, ExtiLineHw, HalError,
    HardwareWatchdog, I2cBus, Input, NonBlockingSerialHw, NorFlash, OutputPushPull, Pin,
    ResetController, ResetReason, SerialPort, SpiBus, SpiMode,
};

/// STM32U5 リセット時のデフォルト MSIS クロック周波数（4 MHz）。
pub const MSIS_DEFAULT_HZ: u32 = 4_000_000;
/// 内蔵高速発振器 HSI16 のクロック周波数（16 MHz）。
pub const HSI16_CLOCK_HZ: u32 = 16_000_000;

/// STM32U5 RCC レジスタマップ（RM0456 Section 11.8.36, Non-Secure Base: `0x4602_0C00`）。
#[repr(C)]
pub struct U5RccRegs {
    pub cr: u32,         // 0x00 Clock control register
    _pad0: [u32; 34],    // 0x04..0x88
    pub ahb2enr1: u32,   // 0x8C AHB2 peripheral clock enable register 1 (GPIOA..I)
    pub ahb2enr2: u32,   // 0x90
    pub ahb3enr: u32,    // 0x94 AHB3 peripheral clock enable register (bit 2: PWREN)
    _pad1: u32,          // 0x98
    pub apb1enr1: u32,   // 0x9C APB1 peripheral clock enable register 1 (bit 17: USART2EN)
    pub apb1enr2: u32,   // 0xA0
    pub apb2enr: u32,    // 0xA4 APB2 peripheral clock enable register (bit 14: USART1EN)
    pub apb3enr: u32,    // 0xA8 APB3 peripheral clock enable register (bit 6: LPUART1EN)
    _pad2: [u32; 13],    // 0xAC..0xDC
    pub ccipr1: u32,     // 0xE0 Peripherals independent clock config 1 (USART2SEL bits[3:2])
    pub ccipr2: u32,     // 0xE4
    pub ccipr3: u32,     // 0xE8 Peripherals independent clock config 3 (LPUART1SEL bits[2:0])
    _pad3: u32,          // 0xEC
    pub bdcr: u32,       // 0xF0 Backup domain control register
    pub csr: u32,        // 0xF4 Control/status register
}

/// STM32U5 リセット制御（`RCC_CSR` + Cortex-M `SCB->AIRCR`）。
///
/// STM32U5（RM0456）では POR/PDR と BOR が `RCC_CSR.BORRSTF` (bit 27) に統合されている。
pub struct U5Reset {
    rcc: *mut U5RccRegs,
    aircr: *mut u32,
}

impl U5Reset {
    /// Cortex-M Application Interrupt and Reset Control Register (`SCB->AIRCR`)。
    pub const SCB_AIRCR_ADDR: usize = 0xE000_ED0C;
    /// `AIRCR` 書き込みキー（`0x05FA << 16`）。
    pub const AIRCR_VECTKEY: u32 = 0x05FA << 16;
    /// `AIRCR.SYSRESETREQ` (bit 2)。
    pub const AIRCR_SYSRESETREQ: u32 = 1 << 2;
    /// `AIRCR.PRIGROUP` (`bits[10:8]`) 保持マスク。
    pub const AIRCR_PRIGROUP_MASK: u32 = 0x7 << 8;

    /// `RCC_CSR.RMVF` (bit 23): リセット要因フラグ一括クリア。
    pub const CSR_RMVF: u32 = 1 << 23;
    /// `RCC_CSR.OBLRSTF` (bit 25): オプションバイトローダリセット。
    pub const CSR_OBLRSTF: u32 = 1 << 25;
    /// `RCC_CSR.PINRSTF` (bit 26): 外部 NRST ピンリセット。
    pub const CSR_PINRSTF: u32 = 1 << 26;
    /// `RCC_CSR.BORRSTF` (bit 27): BOR / POR / PDR 統合リセット。
    pub const CSR_BORRSTF: u32 = 1 << 27;
    /// `RCC_CSR.SFTRSTF` (bit 28): ソフトウェアリセット。
    pub const CSR_SFTRSTF: u32 = 1 << 28;
    /// `RCC_CSR.IWDGRSTF` (bit 29): 独立ウォッチドッグリセット。
    pub const CSR_IWDGRSTF: u32 = 1 << 29;
    /// `RCC_CSR.WWDGRSTF` (bit 30): ウィンドウウォッチドッグリセット。
    pub const CSR_WWDGRSTF: u32 = 1 << 30;
    /// `RCC_CSR.LPWRRSTF` (bit 31): 低消費電力管理リセット。
    pub const CSR_LPWRRSTF: u32 = 1 << 31;

    /// 実機 MMIO アドレスから [`U5Reset`] を構築する。
    ///
    /// # Safety
    /// STM32U5 実機上で呼び出し、`RCC_CSR` および `SCB->AIRCR` へのアクセスを排他管理すること。
    pub const unsafe fn from_hardware() -> Self {
        Self {
            rcc: U5RccRegs::BASE_ADDR as *mut U5RccRegs,
            aircr: Self::SCB_AIRCR_ADDR as *mut u32,
        }
    }

    /// テストや注入用に任意ポインタから [`U5Reset`] を構築する。
    ///
    /// # Safety
    /// `rcc` と `aircr` は有効かつ整合したレジスタ記憶域を指していること。
    pub const unsafe fn from_raw(rcc: *mut U5RccRegs, aircr: *mut u32) -> Self {
        Self { rcc, aircr }
    }

    /// 生の `RCC_CSR` レジスタ値を読み出す。
    #[inline]
    pub fn raw_csr(&self) -> u32 {
        // SAFETY: コンストラクタの契約により `self.rcc` は読み取り可能。
        unsafe { core::ptr::read_volatile(&raw const (*self.rcc).csr) }
    }
}

impl ResetController for U5Reset {
    fn reset_reason(&self) -> ResetReason {
        let csr = self.raw_csr();
        let mut reason = ResetReason::NONE;
        if (csr & Self::CSR_OBLRSTF) != 0 {
            reason |= ResetReason::OPTION_BYTE;
        }
        if (csr & Self::CSR_PINRSTF) != 0 {
            reason |= ResetReason::EXTERNAL_PIN;
        }
        // STM32U5 では POR/PDR/BOR が BORRSTF に統合されている。
        if (csr & Self::CSR_BORRSTF) != 0 {
            reason |= ResetReason::BROWN_OUT;
        }
        if (csr & Self::CSR_SFTRSTF) != 0 {
            reason |= ResetReason::SOFTWARE;
        }
        if (csr & (Self::CSR_IWDGRSTF | Self::CSR_WWDGRSTF)) != 0 {
            reason |= ResetReason::WATCHDOG;
        }
        if (csr & Self::CSR_LPWRRSTF) != 0 {
            reason |= ResetReason::LOW_POWER;
        }
        reason
    }

    fn clear_reset_reason(&mut self) {
        // SAFETY: コンストラクタの契約により `RCC_CSR` へ排他的に書き込み可能。下位 LSI ビット等を保持する。
        unsafe {
            let cur = core::ptr::read_volatile(&raw const (*self.rcc).csr);
            core::ptr::write_volatile(&raw mut (*self.rcc).csr, cur | Self::CSR_RMVF);
        }
    }

    fn request_software_reset(&mut self) {
        // SAFETY: `PRIGROUP` を保持したまま `VECTKEY | SYSRESETREQ` を書き込む。
        unsafe {
            let cur = core::ptr::read_volatile(self.aircr);
            let value =
                Self::AIRCR_VECTKEY | (cur & Self::AIRCR_PRIGROUP_MASK) | Self::AIRCR_SYSRESETREQ;
            #[cfg(target_arch = "arm")]
            core::arch::asm!("dsb sy", options(nostack, preserves_flags));
            core::ptr::write_volatile(self.aircr, value);
            #[cfg(target_arch = "arm")]
            core::arch::asm!("dsb sy", options(nostack, preserves_flags));
        }
    }
}

impl U5RccRegs {
    pub const BASE_ADDR: usize = 0x4602_0C00;
    pub const CR_HSION: u32 = 1 << 8;
    pub const CR_HSIRDY: u32 = 1 << 10;

    /// 指定 GPIO ポート (`'A'`..=`'I'`) の AHB2 クロックを有効化する。
    ///
    /// # Safety
    /// `rcc` は有効な `U5RccRegs` を指していること。
    pub unsafe fn enable_gpio_port(rcc: *mut Self, port: char) -> Result<(), HalError> {
        let bit = match port {
            'A'..='I' => (port as u32) - ('A' as u32),
            _ => return Err(HalError::InvalidConfig),
        };
        // SAFETY: 呼び出し元が有効な RCC ポインタを保証する。
        unsafe {
            let cur = core::ptr::read_volatile(&raw const (*rcc).ahb2enr1);
            core::ptr::write_volatile(&raw mut (*rcc).ahb2enr1, cur | (1 << bit));
            let _ = core::ptr::read_volatile(&raw const (*rcc).ahb2enr1);
        }
        Ok(())
    }

    /// HSI16 (16 MHz) を起動し、指定された UART/LPUART のクロックを有効化＆HSI16 ソースへ接続する。
    ///
    /// # Safety
    /// `rcc` は有効な `U5RccRegs` を指していること。
    pub unsafe fn enable_uart_with_hsi16(
        rcc: *mut Self,
        peripheral: &str,
        max_hsi_spins: u32,
    ) -> Result<(), HalError> {
        let p = peripheral.as_bytes();
        // SAFETY: 呼び出し元が有効な RCC ポインタを保証する。
        unsafe {
            let cr = core::ptr::read_volatile(&raw const (*rcc).cr);
            if (cr & Self::CR_HSION) == 0 {
                core::ptr::write_volatile(&raw mut (*rcc).cr, cr | Self::CR_HSION);
            }
            let mut spins = 0u32;
            while (core::ptr::read_volatile(&raw const (*rcc).cr) & Self::CR_HSIRDY) == 0 {
                spins = spins.saturating_add(1);
                if spins > max_hsi_spins {
                    return Err(HalError::Timeout);
                }
            }

            if eq_bytes(p, b"USART2") {
                // CCIPR1.USART2SEL (bits[3:2]) = 0b10 (HSI16)
                let cc1 = (core::ptr::read_volatile(&raw const (*rcc).ccipr1) & !(0b11 << 2))
                    | (0b10 << 2);
                core::ptr::write_volatile(&raw mut (*rcc).ccipr1, cc1);

                let en = core::ptr::read_volatile(&raw const (*rcc).apb1enr1) | (1 << 17);
                core::ptr::write_volatile(&raw mut (*rcc).apb1enr1, en);
                let _ = core::ptr::read_volatile(&raw const (*rcc).apb1enr1);
                Ok(())
            } else if eq_bytes(p, b"LPUART1") {
                // CCIPR3.LPUART1SEL (bits[2:0]) = 0b010 (HSI16)
                let cc3 = (core::ptr::read_volatile(&raw const (*rcc).ccipr3) & !0b111) | 0b010;
                core::ptr::write_volatile(&raw mut (*rcc).ccipr3, cc3);

                let en = core::ptr::read_volatile(&raw const (*rcc).apb3enr) | (1 << 6);
                core::ptr::write_volatile(&raw mut (*rcc).apb3enr, en);
                let _ = core::ptr::read_volatile(&raw const (*rcc).apb3enr);
                Ok(())
            } else if eq_bytes(p, b"USART1") {
                // CCIPR1.USART1SEL (bits[1:0]) = 0b10 (HSI16)
                let cc1 = (core::ptr::read_volatile(&raw const (*rcc).ccipr1) & !0b11) | 0b10;
                core::ptr::write_volatile(&raw mut (*rcc).ccipr1, cc1);

                let en = core::ptr::read_volatile(&raw const (*rcc).apb2enr) | (1 << 14);
                core::ptr::write_volatile(&raw mut (*rcc).apb2enr, en);
                let _ = core::ptr::read_volatile(&raw const (*rcc).apb2enr);
                Ok(())
            } else {
                Err(HalError::InvalidConfig)
            }
        }
    }

    /// 指定 SPI ペリフェラル (`"SPI1"`, `"SPI2"`) の APB クロックを有効化する。
    ///
    /// # Safety
    /// `rcc` は有効な `U5RccRegs` を指していること。
    pub unsafe fn enable_spi(rcc: *mut Self, peripheral: &str) -> Result<(), HalError> {
        let p = peripheral.as_bytes();
        // SAFETY: 呼び出し元が有効な RCC ポインタを保証する。
        unsafe {
            if eq_bytes(p, b"SPI1") {
                let en = core::ptr::read_volatile(&raw const (*rcc).apb2enr) | (1 << 12);
                core::ptr::write_volatile(&raw mut (*rcc).apb2enr, en);
                let _ = core::ptr::read_volatile(&raw const (*rcc).apb2enr);
                Ok(())
            } else if eq_bytes(p, b"SPI2") {
                let en = core::ptr::read_volatile(&raw const (*rcc).apb1enr1) | (1 << 14);
                core::ptr::write_volatile(&raw mut (*rcc).apb1enr1, en);
                let _ = core::ptr::read_volatile(&raw const (*rcc).apb1enr1);
                Ok(())
            } else {
                Err(HalError::InvalidConfig)
            }
        }
    }

    /// HSI16 (16 MHz) を起動し、指定 I2C ペリフェラル (`"I2C1"`, `"I2C2"`) を HSI16 クロックソースで有効化する。
    ///
    /// # Safety
    /// `rcc` は有効な `U5RccRegs` を指していること。
    pub unsafe fn enable_i2c_with_hsi16(
        rcc: *mut Self,
        peripheral: &str,
        max_hsi_spins: u32,
    ) -> Result<(), HalError> {
        let p = peripheral.as_bytes();
        let (cc_shift, apb_bit) = if eq_bytes(p, b"I2C1") {
            (10u32, 21u32)
        } else if eq_bytes(p, b"I2C2") {
            (12u32, 22u32)
        } else {
            return Err(HalError::InvalidConfig);
        };

        // SAFETY: 呼び出し元が有効な RCC ポインタを保証する。
        unsafe {
            let cr = core::ptr::read_volatile(&raw const (*rcc).cr);
            if (cr & Self::CR_HSION) == 0 {
                core::ptr::write_volatile(&raw mut (*rcc).cr, cr | Self::CR_HSION);
            }
            let mut spins = 0u32;
            while (core::ptr::read_volatile(&raw const (*rcc).cr) & Self::CR_HSIRDY) == 0 {
                spins = spins.saturating_add(1);
                if spins > max_hsi_spins {
                    return Err(HalError::Timeout);
                }
            }
            // CCIPR1: I2CxSEL = 0b10 (HSI16)
            let cc1 = (core::ptr::read_volatile(&raw const (*rcc).ccipr1) & !(0b11 << cc_shift))
                | (0b10 << cc_shift);
            core::ptr::write_volatile(&raw mut (*rcc).ccipr1, cc1);

            let en = core::ptr::read_volatile(&raw const (*rcc).apb1enr1) | (1 << apb_bit);
            core::ptr::write_volatile(&raw mut (*rcc).apb1enr1, en);
            let _ = core::ptr::read_volatile(&raw const (*rcc).apb1enr1);
        }
        Ok(())
    }
}

/// STM32U5 PWR レジスタマップ（RM0456 Section 10.8, Non-Secure Base: `0x4602_0800`）。
#[repr(C)]
pub struct U5PwrRegs {
    pub cr1: u32,   // 0x00
    pub cr2: u32,   // 0x04
    pub cr3: u32,   // 0x08
    pub vosr: u32,  // 0x0C
    pub svmcr: u32, // 0x10 Supply voltage monitoring control register (bit 29: IO2SV)
}

impl U5PwrRegs {
    pub const BASE_ADDR: usize = 0x4602_0800;
    pub const SVMCR_IO2SV: u32 = 1 << 29;

    /// `GPIOG` (`PG2..PG15`) を使用する際に必須となる独立 I/O 電源ドメイン
    /// `VDDIO2` の有効化（`PWR_SVMCR.IO2SV = 1`）を行う。
    ///
    /// # Safety
    /// `rcc` および `pwr` は有効なレジスタ構造体を指していること。
    pub unsafe fn enable_vddio2(rcc: *mut U5RccRegs, pwr: *mut Self) {
        // SAFETY: PWR クロック (AHB3ENR bit 2) を有効化してから SVMCR.IO2SV をセットする。
        unsafe {
            let ahb3 = core::ptr::read_volatile(&raw const (*rcc).ahb3enr) | (1 << 2);
            core::ptr::write_volatile(&raw mut (*rcc).ahb3enr, ahb3);
            let _ = core::ptr::read_volatile(&raw const (*rcc).ahb3enr);

            let svmcr = core::ptr::read_volatile(&raw const (*pwr).svmcr) | Self::SVMCR_IO2SV;
            core::ptr::write_volatile(&raw mut (*pwr).svmcr, svmcr);
        }
    }
}

/// STM32U5 GPIO ポートレジスタマップ（RM0456 Section 13.4, `GPIOA = 0x4202_0000`, stride `0x0400`）。
#[repr(C)]
pub struct U5GpioRegs {
    pub moder: u32,   // 0x00
    pub otyper: u32,  // 0x04
    pub ospeedr: u32, // 0x08
    pub pupdr: u32,   // 0x0C
    pub idr: u32,     // 0x10
    pub odr: u32,     // 0x14
    pub bsrr: u32,    // 0x18
    pub lckr: u32,    // 0x1C
    pub afrl: u32,    // 0x20
    pub afrh: u32,    // 0x24
    pub brr: u32,     // 0x28
}

impl U5GpioRegs {
    pub const GPIOA_BASE: usize = 0x4202_0000;
    pub const PORT_STRIDE: usize = 0x0400;

    pub const fn hardware_addr(port: char) -> Result<usize, HalError> {
        match port {
            'A'..='I' => {
                let idx = (port as usize) - ('A' as usize);
                Ok(Self::GPIOA_BASE + idx * Self::PORT_STRIDE)
            }
            _ => Err(HalError::InvalidConfig),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum U5PullMode {
    Floating = 0b00,
    PullUp = 0b01,
    PullDown = 0b10,
}

/// 所有権 `Pin<PORT, NUM, OutputPushPull>` を保持する STM32U5 デジタル出力ドライバ。
pub struct U5GpioOutput<const PORT: char, const NUM: u8> {
    regs: *mut U5GpioRegs,
    _pin: Pin<PORT, NUM, OutputPushPull>,
}

impl<const PORT: char, const NUM: u8> U5GpioOutput<PORT, NUM> {
    /// 指定レジスタベースに対して出力ピンを構成する（グリッチ防止のため初期レベルを先に BSRR 設定）。
    ///
    /// # Safety
    /// `regs` は有効な `U5GpioRegs` を指していること。
    pub unsafe fn new_at(
        regs: *mut U5GpioRegs,
        pin: Pin<PORT, NUM, OutputPushPull>,
        initial_high: bool,
    ) -> Result<Self, HalError> {
        if NUM > 15 {
            return Err(HalError::InvalidConfig);
        }
        let shift2 = (NUM as u32) * 2;
        // SAFETY: 呼び出し元が有効なレジスタ領域を保証する。
        unsafe {
            let bsrr_bit = if initial_high {
                1u32 << NUM
            } else {
                1u32 << (NUM + 16)
            };
            core::ptr::write_volatile(&raw mut (*regs).bsrr, bsrr_bit);

            let otyper = core::ptr::read_volatile(&raw const (*regs).otyper) & !(1u32 << NUM);
            core::ptr::write_volatile(&raw mut (*regs).otyper, otyper);

            let moder = (core::ptr::read_volatile(&raw const (*regs).moder) & !(0b11 << shift2))
                | (0b01 << shift2);
            core::ptr::write_volatile(&raw mut (*regs).moder, moder);
        }
        Ok(Self { regs, _pin: pin })
    }
}

impl<const PORT: char, const NUM: u8> DigitalOutput for U5GpioOutput<PORT, NUM> {
    #[inline]
    fn set_high(&mut self) -> Result<(), HalError> {
        // SAFETY: アトミックな BSRR セット書き込み。
        unsafe {
            core::ptr::write_volatile(&raw mut (*self.regs).bsrr, 1u32 << NUM);
        }
        Ok(())
    }

    #[inline]
    fn set_low(&mut self) -> Result<(), HalError> {
        // SAFETY: アトミックな BSRR リセット書き込み。
        unsafe {
            core::ptr::write_volatile(&raw mut (*self.regs).bsrr, 1u32 << (NUM + 16));
        }
        Ok(())
    }

    #[inline]
    fn toggle(&mut self) -> Result<(), HalError> {
        // SAFETY: ODR の対象ビットを読み取り BSRR で反転する。
        let is_set = unsafe {
            (core::ptr::read_volatile(&raw const (*self.regs).odr) & (1u32 << NUM)) != 0
        };
        if is_set {
            self.set_low()
        } else {
            self.set_high()
        }
    }
}

/// 所有権 `Pin<PORT, NUM, Input>` を保持する STM32U5 デジタル入力ドライバ。
pub struct U5GpioInput<const PORT: char, const NUM: u8> {
    regs: *const U5GpioRegs,
    _pin: Pin<PORT, NUM, Input>,
}

impl<const PORT: char, const NUM: u8> U5GpioInput<PORT, NUM> {
    /// 指定レジスタベースに対して入力ピンを構成する。
    ///
    /// # Safety
    /// `regs` は有効な `U5GpioRegs` を指していること。
    pub unsafe fn new_at(
        regs: *mut U5GpioRegs,
        pin: Pin<PORT, NUM, Input>,
        pull: U5PullMode,
    ) -> Result<Self, HalError> {
        if NUM > 15 {
            return Err(HalError::InvalidConfig);
        }
        let shift2 = (NUM as u32) * 2;
        // SAFETY: 呼び出し元が有効なレジスタ領域を保証する。
        unsafe {
            let moder = core::ptr::read_volatile(&raw const (*regs).moder) & !(0b11 << shift2);
            core::ptr::write_volatile(&raw mut (*regs).moder, moder);

            let pupdr = (core::ptr::read_volatile(&raw const (*regs).pupdr) & !(0b11 << shift2))
                | ((pull as u32) << shift2);
            core::ptr::write_volatile(&raw mut (*regs).pupdr, pupdr);
        }
        Ok(Self { regs, _pin: pin })
    }
}

impl<const PORT: char, const NUM: u8> DigitalInput for U5GpioInput<PORT, NUM> {
    #[inline]
    fn is_high(&self) -> Result<bool, HalError> {
        // SAFETY: IDR からの読み取り専用アクセス。
        let idr = unsafe { core::ptr::read_volatile(&raw const (*self.regs).idr) };
        Ok((idr & (1u32 << NUM)) != 0)
    }
}

/// STM32U5 EXTI レジスタマップ（RM0456 Section 17.6.18, Non-Secure Base: `0x4602_2000`）。
///
/// STM32F4 と異なり、ポート選択マルチプレクサ `EXTICR1..4`（1 ラインあたり 8-bit フィールド、オフセット `0x60`）が
/// `EXTI` ペリフェラル内部に直接統合されており、立ち上がり保留（`RPR1`）と立ち下がり保留（`FPR1`）も独立している。
#[repr(C)]
pub struct U5ExtiRegs {
    pub rtsr1: u32,       // 0x00 Rising trigger selection register 1
    pub ftsr1: u32,       // 0x04 Falling trigger selection register 1
    pub swier1: u32,      // 0x08 Software interrupt event register 1
    pub rpr1: u32,        // 0x0C Rising edge pending register 1 (rc_w1)
    pub fpr1: u32,        // 0x10 Falling edge pending register 1 (rc_w1)
    pub seccfgr1: u32,    // 0x14 Security configuration register 1
    pub privcfgr1: u32,   // 0x18 Privilege configuration register 1
    _res0: [u32; 17],     // 0x1C..0x5C
    pub exticr: [u32; 4], // 0x60..0x6C External interrupt selection registers (EXTICR1..EXTICR4: 8-bit/line)
    pub lockrg: u32,      // 0x70 EXTI lock register
    _res1: [u32; 3],      // 0x74..0x7C
    pub imr1: u32,        // 0x80 CPU wakeup with interrupt mask register 1
    pub emr1: u32,        // 0x84 CPU wakeup with event mask register 1
}

impl U5ExtiRegs {
    pub const BASE_ADDR: usize = 0x4602_2000;

    pub const fn port_code(port: char) -> Result<u32, HalError> {
        match port {
            'A'..='I' => Ok((port as u32) - ('A' as u32)),
            _ => Err(HalError::InvalidConfig),
        }
    }

    /// STM32U5 では EXTI0..EXTI15 がそれぞれ独立した NVIC 割り込み番号（`11..=26`）を持つ（RM0456 Table 125）。
    pub const fn irqn_for_line(line: u8) -> Result<u8, HalError> {
        if line <= 15 {
            Ok(11 + line)
        } else {
            Err(HalError::InvalidConfig)
        }
    }

    /// ISR 内から指定ライン（`0..=15`）の `RPR1` / `FPR1` を検査して Write-1-to-Clear で消去し、
    /// `(rising_fired, falling_fired)` を返す。
    ///
    /// # Safety
    /// `exti` は有効な `U5ExtiRegs` を指していること。
    pub unsafe fn check_and_clear_line_in_isr(exti: *mut Self, line: u8) -> (bool, bool) {
        if line > 15 {
            return (false, false);
        }
        let bit = 1u32 << line;
        // SAFETY: RPR1 / FPR1 はいずれも rc_w1（1 書き込みで当該ビットのみクリア）のため競合なくクリア可能。
        unsafe {
            let r_fired = (core::ptr::read_volatile(&raw const (*exti).rpr1) & bit) != 0;
            if r_fired {
                core::ptr::write_volatile(&raw mut (*exti).rpr1, bit);
            }
            let f_fired = (core::ptr::read_volatile(&raw const (*exti).fpr1) & bit) != 0;
            if f_fired {
                core::ptr::write_volatile(&raw mut (*exti).fpr1, bit);
            }
            (r_fired, f_fired)
        }
    }
}

/// `EXTICR` 8-bit ポート選択と `RPR1`/`FPR1` 独立エッジ保留クリアを備えた STM32U5 EXTI 入力ドライバ。
pub struct U5ExtiInput<const PORT: char, const NUM: u8> {
    input: U5GpioInput<PORT, NUM>,
    exti: *mut U5ExtiRegs,
}

impl<const PORT: char, const NUM: u8> U5ExtiInput<PORT, NUM> {
    /// 実機 MMIO アドレス（事前に `U5RccRegs::enable_gpio_port` 済みであること）に対して EXTI 入力を構成する。
    ///
    /// # Safety
    /// 対象ポートの RCC クロック（`GPIOG` の場合は `VDDIO2` も含む）が有効であり、同一ライン `NUM` の競合がないこと。
    pub unsafe fn new_hardware(
        pin: Pin<PORT, NUM, Input>,
        pull: U5PullMode,
        edge: ExtiEdge,
    ) -> Result<Self, HalError> {
        let gpio_addr = U5GpioRegs::hardware_addr(PORT)?;
        // SAFETY: 実機固定アドレスに対して構成する。
        unsafe {
            Self::new_at(
                gpio_addr as *mut U5GpioRegs,
                U5ExtiRegs::BASE_ADDR as *mut U5ExtiRegs,
                pin,
                pull,
                edge,
            )
        }
    }

    /// 指定レジスタベースに対して `GPIO` 入力・8-bit `EXTICR` ポート選択・`EXTI` トリガマスクを構成する。
    ///
    /// # Safety
    /// `gpio` および `exti` は有効なレジスタ構造体を指していること。
    pub unsafe fn new_at(
        gpio: *mut U5GpioRegs,
        exti: *mut U5ExtiRegs,
        pin: Pin<PORT, NUM, Input>,
        pull: U5PullMode,
        edge: ExtiEdge,
    ) -> Result<Self, HalError> {
        if NUM > 15 {
            return Err(HalError::InvalidConfig);
        }
        let port_code = U5ExtiRegs::port_code(PORT)?;
        // SAFETY: 呼び出し元がレジスタポインタを保証。
        let input = unsafe { U5GpioInput::new_at(gpio, pin, pull)? };
        let cr_idx = (NUM / 4) as usize;
        let cr_shift = ((NUM % 4) as u32) * 8;
        unsafe {
            let prev = core::ptr::read_volatile(&raw const (*exti).exticr[cr_idx])
                & !(0xFF << cr_shift);
            core::ptr::write_volatile(
                &raw mut (*exti).exticr[cr_idx],
                prev | (port_code << cr_shift),
            );
        }
        let mut drv = Self { input, exti };
        drv.enable_edge(edge)?;
        Ok(drv)
    }

    /// このピンに対応する STM32U5 NVIC IRQn（`11 + NUM`）を返す。
    #[inline]
    pub const fn irqn(&self) -> Result<u8, HalError> {
        U5ExtiRegs::irqn_for_line(NUM)
    }
}

impl<const PORT: char, const NUM: u8> DigitalInput for U5ExtiInput<PORT, NUM> {
    #[inline]
    fn is_high(&self) -> Result<bool, HalError> {
        self.input.is_high()
    }
}

impl<const PORT: char, const NUM: u8> ExtiLineHw for U5ExtiInput<PORT, NUM> {
    fn enable_edge(&mut self, edge: ExtiEdge) -> Result<(), HalError> {
        if NUM > 15 {
            return Err(HalError::InvalidConfig);
        }
        let bit = 1u32 << NUM;
        // SAFETY: 単一ライン `NUM` のトリガ選択・RPR1/FPR1 事前クリア・IMR1 マスク有効化を行う。
        unsafe {
            let mut rtsr = core::ptr::read_volatile(&raw const (*self.exti).rtsr1) & !bit;
            if edge.includes_rising() {
                rtsr |= bit;
            }
            core::ptr::write_volatile(&raw mut (*self.exti).rtsr1, rtsr);

            let mut ftsr = core::ptr::read_volatile(&raw const (*self.exti).ftsr1) & !bit;
            if edge.includes_falling() {
                ftsr |= bit;
            }
            core::ptr::write_volatile(&raw mut (*self.exti).ftsr1, ftsr);

            core::ptr::write_volatile(&raw mut (*self.exti).rpr1, bit);
            core::ptr::write_volatile(&raw mut (*self.exti).fpr1, bit);
            let imr = core::ptr::read_volatile(&raw const (*self.exti).imr1) | bit;
            core::ptr::write_volatile(&raw mut (*self.exti).imr1, imr);
        }
        Ok(())
    }

    fn disable_exti(&mut self) {
        if NUM <= 15 {
            let bit = 1u32 << NUM;
            unsafe {
                let imr = core::ptr::read_volatile(&raw const (*self.exti).imr1) & !bit;
                core::ptr::write_volatile(&raw mut (*self.exti).imr1, imr);
            }
        }
    }

    fn check_and_clear_pending(&mut self) -> (bool, bool) {
        // SAFETY: `self.exti` は構築時に検証済み。
        unsafe { U5ExtiRegs::check_and_clear_line_in_isr(self.exti, NUM) }
    }
}

/// GPIO ピンを Alternate Function モードに設定する。
///
/// # Safety
/// `regs` は有効な `U5GpioRegs` を指していること。
pub unsafe fn configure_u5_gpio_af(
    regs: *mut U5GpioRegs,
    pin_num: u8,
    af: u8,
) -> Result<(), HalError> {
    if pin_num > 15 || af > 15 {
        return Err(HalError::InvalidConfig);
    }
    let shift2 = (pin_num as u32) * 2;
    // SAFETY: 呼び出し元が有効なレジスタ領域を保証する。
    unsafe {
        if pin_num < 8 {
            let af_shift = (pin_num as u32) * 4;
            let afrl = (core::ptr::read_volatile(&raw const (*regs).afrl) & !(0xF << af_shift))
                | ((af as u32) << af_shift);
            core::ptr::write_volatile(&raw mut (*regs).afrl, afrl);
        } else {
            let af_shift = ((pin_num - 8) as u32) * 4;
            let afrh = (core::ptr::read_volatile(&raw const (*regs).afrh) & !(0xF << af_shift))
                | ((af as u32) << af_shift);
            core::ptr::write_volatile(&raw mut (*regs).afrh, afrh);
        }

        let pupdr = (core::ptr::read_volatile(&raw const (*regs).pupdr) & !(0b11 << shift2))
            | (0b01 << shift2);
        core::ptr::write_volatile(&raw mut (*regs).pupdr, pupdr);

        let moder = (core::ptr::read_volatile(&raw const (*regs).moder) & !(0b11 << shift2))
            | (0b10 << shift2);
        core::ptr::write_volatile(&raw mut (*regs).moder, moder);
    }
    Ok(())
}

/// GPIO ピンをオープンドレイン Alternate Function モード（I2C SDA/SCL 等）に設定する。
///
/// # Safety
/// `regs` は有効な `U5GpioRegs` を指していること。
pub unsafe fn configure_u5_gpio_af_open_drain(
    regs: *mut U5GpioRegs,
    pin_num: u8,
    af: u8,
) -> Result<(), HalError> {
    if pin_num > 15 || af > 15 {
        return Err(HalError::InvalidConfig);
    }
    // SAFETY: 呼び出し元が有効なレジスタ領域を保証する。
    unsafe {
        let otyper = core::ptr::read_volatile(&raw const (*regs).otyper) | (1u32 << pin_num);
        core::ptr::write_volatile(&raw mut (*regs).otyper, otyper);
        configure_u5_gpio_af(regs, pin_num, af)
    }
}

/// STM32U5 新世代 FIFO 対応 USART / LPUART 共通レジスタマップ
/// （RM0456 Section 62.8 / 63.7: `USART2 = 0x4000_4400`, `LPUART1 = 0x4600_2400`）。
#[repr(C)]
pub struct U5UsartRegs {
    pub cr1: u32,   // 0x00 Control register 1
    pub cr2: u32,   // 0x04 Control register 2
    pub cr3: u32,   // 0x08 Control register 3
    pub brr: u32,   // 0x0C Baud rate register
    pub gtpr: u32,  // 0x10
    pub rtor: u32,  // 0x14
    pub rqr: u32,   // 0x18
    pub isr: u32,   // 0x1C Interrupt and status register
    pub icr: u32,   // 0x20 Interrupt flag clear register
    pub rdr: u32,   // 0x24 Receive data register
    pub tdr: u32,   // 0x28 Transmit data register
    pub presc: u32, // 0x2C Prescaler register
}

/// 通常 USART と低消費電力 LPUART1 のボーレート分周方式の区別。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum U5UartKind {
    /// 通常の USART1/2/3/UART4/5（OVER8=0 時 `BRR = clk / baud`）。
    StandardUsart,
    /// LPUART1（RM0456 規定により `BRR = 256 * clk / baud`, 許容範囲 `0x300..=0xFFFFF`）。
    LpUart,
}

impl U5UsartRegs {
    pub const USART2_BASE: usize = 0x4000_4400;
    pub const USART1_BASE: usize = 0x4001_3800;
    pub const LPUART1_BASE: usize = 0x4600_2400;

    /// STM32U5 RM0456 NVIC 外部割り込み番号。
    pub const USART1_IRQN: u8 = 61;
    pub const USART2_IRQN: u8 = 62;
    pub const LPUART1_IRQN: u8 = 66;

    pub const CR1_UE: u32 = 1 << 0;
    pub const CR1_RE: u32 = 1 << 2;
    pub const CR1_TE: u32 = 1 << 3;
    pub const CR1_RXFNEIE: u32 = 1 << 5;
    pub const CR1_TCIE: u32 = 1 << 6;
    pub const CR1_TXFNFIE: u32 = 1 << 7;
    pub const CR1_FIFOEN: u32 = 1 << 29;

    pub const ISR_FE: u32 = 1 << 1;
    pub const ISR_ORE: u32 = 1 << 3;
    pub const ISR_RXFNE: u32 = 1 << 5;
    pub const ISR_TC: u32 = 1 << 6;
    pub const ISR_TXFNF: u32 = 1 << 7;

    pub const ICR_FECF: u32 = 1 << 1;
    pub const ICR_ORECF: u32 = 1 << 3;

    pub const fn compute_brr(
        kind: U5UartKind,
        ker_clk_hz: u32,
        baudrate: u32,
    ) -> Result<u32, HalError> {
        if baudrate == 0 {
            return Err(HalError::InvalidConfig);
        }
        match kind {
            U5UartKind::StandardUsart => {
                if ker_clk_hz < baudrate * 16 {
                    return Err(HalError::InvalidConfig);
                }
                let brr = (ker_clk_hz + (baudrate / 2)) / baudrate;
                if brr == 0 || brr > 0xFFFF {
                    return Err(HalError::InvalidConfig);
                }
                Ok(brr)
            }
            U5UartKind::LpUart => {
                // RM0456 Section 63.4.4: f_ck は 3*baud .. 4096*baud の範囲、BRR >= 0x300
                if (ker_clk_hz as u64) < (baudrate as u64) * 3 {
                    return Err(HalError::InvalidConfig);
                }
                let scaled = (256u64 * (ker_clk_hz as u64)) + ((baudrate as u64) / 2);
                let brr = scaled / (baudrate as u64);
                if brr < 0x300 || brr > 0x000F_FFFF {
                    return Err(HalError::InvalidConfig);
                }
                Ok(brr as u32)
            }
        }
    }
}

/// STM32U5 ハードウェア FIFO 有効化・タイムアウト上限付き USART / LPUART ドライバ。
pub struct U5Uart<
    const TX_PORT: char,
    const TX_NUM: u8,
    const RX_PORT: char,
    const RX_NUM: u8,
    const AF: u8,
> {
    regs: *mut U5UsartRegs,
    max_tx_spins: u32,
    _tx: Pin<TX_PORT, TX_NUM, Alternate<AF>>,
    _rx: Pin<RX_PORT, RX_NUM, Alternate<AF>>,
}

// SAFETY: 単一タスク専有または `CriticalCell` / `PriorityMutex` により直列化される。
unsafe impl<
    const TX_PORT: char,
    const TX_NUM: u8,
    const RX_PORT: char,
    const RX_NUM: u8,
    const AF: u8,
> Send for U5Uart<TX_PORT, TX_NUM, RX_PORT, RX_NUM, AF>
{
}

impl<
    const TX_PORT: char,
    const TX_NUM: u8,
    const RX_PORT: char,
    const RX_NUM: u8,
    const AF: u8,
> U5Uart<TX_PORT, TX_NUM, RX_PORT, RX_NUM, AF>
{
    /// 指定レジスタ群を初期化し、8段ハードウェア FIFO と送受信を有効化する。
    ///
    /// # Safety
    /// `uart_regs`, `tx_gpio_regs`, `rx_gpio_regs` は有効なレジスタ構造体を指していること。
    #[allow(clippy::too_many_arguments)]
    pub unsafe fn new_at(
        uart_regs: *mut U5UsartRegs,
        tx_gpio_regs: *mut U5GpioRegs,
        rx_gpio_regs: *mut U5GpioRegs,
        kind: U5UartKind,
        tx: Pin<TX_PORT, TX_NUM, Alternate<AF>>,
        rx: Pin<RX_PORT, RX_NUM, Alternate<AF>>,
        ker_clk_hz: u32,
        baudrate: u32,
        max_tx_spins: u32,
    ) -> Result<Self, HalError> {
        let brr = U5UsartRegs::compute_brr(kind, ker_clk_hz, baudrate)?;
        // SAFETY: 呼び出し元が各レジスタポインタの妥当性を保証している。
        unsafe {
            configure_u5_gpio_af(tx_gpio_regs, TX_NUM, AF)?;
            configure_u5_gpio_af(rx_gpio_regs, RX_NUM, AF)?;

            core::ptr::write_volatile(&raw mut (*uart_regs).cr1, 0);
            core::ptr::write_volatile(&raw mut (*uart_regs).cr2, 0);
            core::ptr::write_volatile(&raw mut (*uart_regs).cr3, 0);
            core::ptr::write_volatile(&raw mut (*uart_regs).presc, 0);
            core::ptr::write_volatile(&raw mut (*uart_regs).brr, brr);
            core::ptr::write_volatile(
                &raw mut (*uart_regs).cr1,
                U5UsartRegs::CR1_FIFOEN
                    | U5UsartRegs::CR1_TE
                    | U5UsartRegs::CR1_RE
                    | U5UsartRegs::CR1_UE,
            );
        }

        Ok(Self {
            regs: uart_regs,
            max_tx_spins,
            _tx: tx,
            _rx: rx,
        })
    }

    /// 受信 FIFO 非空割り込み（`CR1.RXFNEIE`）を有効化する。
    #[inline]
    pub fn enable_rx_interrupt(&mut self) {
        self.set_rx_interrupt(true);
    }

    /// ISR 内から 1 バイト非ブロッキング読み出しを行う（ORE/FE ラッチの `ICR` 自動クリア付き）。
    ///
    /// # Safety
    /// `regs` は有効な `U5UsartRegs` を指していること。
    #[inline]
    pub unsafe fn read_byte_in_isr(regs: *mut U5UsartRegs) -> Option<u8> {
        // SAFETY: ISR 確認・エラーラッチ解除・RDR 読み取り。
        unsafe {
            let isr = core::ptr::read_volatile(&raw const (*regs).isr);
            if (isr & (U5UsartRegs::ISR_ORE | U5UsartRegs::ISR_FE)) != 0 {
                core::ptr::write_volatile(
                    &raw mut (*regs).icr,
                    U5UsartRegs::ICR_ORECF | U5UsartRegs::ICR_FECF,
                );
            }
            if (isr & U5UsartRegs::ISR_RXFNE) != 0 {
                Some((core::ptr::read_volatile(&raw const (*regs).rdr) & 0xFF) as u8)
            } else {
                None
            }
        }
    }
}

impl<
    const TX_PORT: char,
    const TX_NUM: u8,
    const RX_PORT: char,
    const RX_NUM: u8,
    const AF: u8,
> SerialPort for U5Uart<TX_PORT, TX_NUM, RX_PORT, RX_NUM, AF>
{
    fn write_bytes(&mut self, bytes: &[u8]) -> Result<(), HalError> {
        for &byte in bytes {
            let mut spins = 0u32;
            loop {
                // SAFETY: ISR レジスタの TXFNF (Transmit FIFO Not Full) 確認。
                let isr = unsafe { core::ptr::read_volatile(&raw const (*self.regs).isr) };
                if (isr & U5UsartRegs::ISR_TXFNF) != 0 {
                    break;
                }
                spins = spins.saturating_add(1);
                if spins > self.max_tx_spins {
                    return Err(HalError::Timeout);
                }
            }
            // SAFETY: TDR レジスタへの 8bit 書き込み。
            unsafe {
                core::ptr::write_volatile(&raw mut (*self.regs).tdr, byte as u32);
            }
        }
        Ok(())
    }

    fn read_byte(&mut self) -> Result<Option<u8>, HalError> {
        // SAFETY: ISR 確認および ICR による ORE/FE ラッチ自動解除。
        unsafe {
            let isr = core::ptr::read_volatile(&raw const (*self.regs).isr);
            if (isr & (U5UsartRegs::ISR_ORE | U5UsartRegs::ISR_FE)) != 0 {
                core::ptr::write_volatile(
                    &raw mut (*self.regs).icr,
                    U5UsartRegs::ICR_ORECF | U5UsartRegs::ICR_FECF,
                );
                if (isr & U5UsartRegs::ISR_ORE) != 0 {
                    return Err(HalError::Overrun);
                }
                return Err(HalError::Framing);
            }
            if (isr & U5UsartRegs::ISR_RXFNE) != 0 {
                let b = (core::ptr::read_volatile(&raw const (*self.regs).rdr) & 0xFF) as u8;
                Ok(Some(b))
            } else {
                Ok(None)
            }
        }
    }
}

impl<
    const TX_PORT: char,
    const TX_NUM: u8,
    const RX_PORT: char,
    const RX_NUM: u8,
    const AF: u8,
> NonBlockingSerialHw for U5Uart<TX_PORT, TX_NUM, RX_PORT, RX_NUM, AF>
{
    #[inline]
    fn try_read_byte(&mut self) -> Result<Option<u8>, HalError> {
        self.read_byte()
    }

    #[inline]
    fn try_write_byte(&mut self, byte: u8) -> Result<bool, HalError> {
        // SAFETY: ISR.TXFNF (8段 TX FIFO に空きあり) のときのみスピンせず 1 バイト書き込む。
        unsafe {
            let isr = core::ptr::read_volatile(&raw const (*self.regs).isr);
            if (isr & U5UsartRegs::ISR_TXFNF) == 0 {
                return Ok(false);
            }
            core::ptr::write_volatile(&raw mut (*self.regs).tdr, byte as u32);
            Ok(true)
        }
    }

    #[inline]
    fn is_tx_complete(&self) -> bool {
        // SAFETY: ISR.TC (Transmission Complete) の読み取り確認。
        let isr = unsafe { core::ptr::read_volatile(&raw const (*self.regs).isr) };
        (isr & U5UsartRegs::ISR_TC) != 0
    }

    #[inline]
    fn set_rx_interrupt(&mut self, enabled: bool) {
        // SAFETY: CR1.RXFNEIE ビットを更新する。
        unsafe {
            let prev = core::ptr::read_volatile(&raw const (*self.regs).cr1);
            let next = if enabled {
                prev | U5UsartRegs::CR1_RXFNEIE
            } else {
                prev & !U5UsartRegs::CR1_RXFNEIE
            };
            core::ptr::write_volatile(&raw mut (*self.regs).cr1, next);
        }
    }

    #[inline]
    fn set_tx_empty_interrupt(&mut self, enabled: bool) {
        // SAFETY: CR1.TXFNFIE ビットを更新する。
        unsafe {
            let prev = core::ptr::read_volatile(&raw const (*self.regs).cr1);
            let next = if enabled {
                prev | U5UsartRegs::CR1_TXFNFIE
            } else {
                prev & !U5UsartRegs::CR1_TXFNFIE
            };
            core::ptr::write_volatile(&raw mut (*self.regs).cr1, next);
        }
    }
}

/// STM32U5 新世代 SPI v2 レジスタマップ（RM0456 Section 61.11: `SPI1 = 0x4001_3000`, `SPI2 = 0x4000_3800`）。
#[repr(C)]
pub struct U5SpiRegs {
    pub cr1: u32,       // 0x00 Control register 1
    pub cr2: u32,       // 0x04 Control register 2
    pub cfg1: u32,      // 0x08 Configuration register 1
    pub cfg2: u32,      // 0x0C Configuration register 2
    pub ier: u32,       // 0x10 Interrupt enable register
    pub sr: u32,        // 0x14 Status register
    pub ifcr: u32,      // 0x18 Interrupt/status flags clear register
    _res0: u32,         // 0x1C Reserved
    pub txdr: u32,      // 0x20 Transmit data register (8-bit access prevents FIFO packing)
    _res1: [u32; 3],    // 0x24..0x2C Reserved
    pub rxdr: u32,      // 0x30 Receive data register
}

impl U5SpiRegs {
    pub const SPI1_BASE: usize = 0x4001_3000;
    pub const SPI2_BASE: usize = 0x4000_3800;

    pub const CR1_SPE: u32 = 1 << 0;
    pub const CR1_CSTART: u32 = 1 << 9;
    pub const CR1_SSI: u32 = 1 << 12;

    pub const CFG1_DSIZE_8BIT: u32 = 7; // DSIZE = N - 1 = 7 (8 bits)

    pub const CFG2_MASTER: u32 = 1 << 22;
    pub const CFG2_CPHA: u32 = 1 << 24;
    pub const CFG2_CPOL: u32 = 1 << 25;
    pub const CFG2_SSM: u32 = 1 << 26;
    pub const CFG2_AFCNTR: u32 = 1 << 31;

    pub const SR_RXP: u32 = 1 << 0;
    pub const SR_TXP: u32 = 1 << 1;
    pub const SR_OVR: u32 = 1 << 6;
    pub const SR_MODF: u32 = 1 << 9;
    pub const SR_TXC: u32 = 1 << 12;

    pub const IFCR_OVRC: u32 = 1 << 6;

    pub const fn compute_mbr_code(ker_clk_hz: u32, target_sck_hz: u32) -> Result<u32, HalError> {
        if ker_clk_hz == 0 || target_sck_hz == 0 {
            return Err(HalError::InvalidConfig);
        }
        let mut code = 0u32;
        while code < 8 {
            let div = 2u32 << code;
            if ker_clk_hz.div_ceil(div) <= target_sck_hz {
                return Ok(code);
            }
            code += 1;
        }
        Err(HalError::InvalidConfig)
    }
}

/// ピン所有権を保持する STM32U5 8-bit FIFO 対応 SPI マスタドライバ。
pub struct U5Spi<
    const SCK_PORT: char,
    const SCK_NUM: u8,
    const MISO_PORT: char,
    const MISO_NUM: u8,
    const MOSI_PORT: char,
    const MOSI_NUM: u8,
    const AF: u8,
> {
    regs: *mut U5SpiRegs,
    max_spins: u32,
    _sck: Pin<SCK_PORT, SCK_NUM, Alternate<AF>>,
    _miso: Pin<MISO_PORT, MISO_NUM, Alternate<AF>>,
    _mosi: Pin<MOSI_PORT, MOSI_NUM, Alternate<AF>>,
}

// SAFETY: 単一所有者または `PriorityMutex` 経由で直列化アクセスされる。
unsafe impl<
    const SCK_PORT: char,
    const SCK_NUM: u8,
    const MISO_PORT: char,
    const MISO_NUM: u8,
    const MOSI_PORT: char,
    const MOSI_NUM: u8,
    const AF: u8,
> Send for U5Spi<SCK_PORT, SCK_NUM, MISO_PORT, MISO_NUM, MOSI_PORT, MOSI_NUM, AF>
{
}

impl<
    const SCK_PORT: char,
    const SCK_NUM: u8,
    const MISO_PORT: char,
    const MISO_NUM: u8,
    const MOSI_PORT: char,
    const MOSI_NUM: u8,
    const AF: u8,
> U5Spi<SCK_PORT, SCK_NUM, MISO_PORT, MISO_NUM, MOSI_PORT, MOSI_NUM, AF>
{
    /// 指定レジスタベースで STM32U5 SPI マスタを初期化する。
    ///
    /// # Safety
    /// 各レジスタポインタは有効な `U5SpiRegs` / `U5GpioRegs` を指していること。
    #[allow(clippy::too_many_arguments)]
    pub unsafe fn new_at(
        spi_regs: *mut U5SpiRegs,
        sck_gpio: *mut U5GpioRegs,
        miso_gpio: *mut U5GpioRegs,
        mosi_gpio: *mut U5GpioRegs,
        sck: Pin<SCK_PORT, SCK_NUM, Alternate<AF>>,
        miso: Pin<MISO_PORT, MISO_NUM, Alternate<AF>>,
        mosi: Pin<MOSI_PORT, MOSI_NUM, Alternate<AF>>,
        mode: SpiMode,
        ker_clk_hz: u32,
        target_sck_hz: u32,
        max_spins: u32,
    ) -> Result<Self, HalError> {
        let mbr = U5SpiRegs::compute_mbr_code(ker_clk_hz, target_sck_hz)?;
        let cfg1 = (mbr << 28) | U5SpiRegs::CFG1_DSIZE_8BIT;
        let mut cfg2 =
            U5SpiRegs::CFG2_AFCNTR | U5SpiRegs::CFG2_SSM | U5SpiRegs::CFG2_MASTER;
        if mode.cpol_high() {
            cfg2 |= U5SpiRegs::CFG2_CPOL;
        }
        if mode.cpha_second_edge() {
            cfg2 |= U5SpiRegs::CFG2_CPHA;
        }

        // SAFETY: RM0456 規定に従い SPE=0 の状態で CFG1/CFG2 を設定してから SPE=1 & CSTART=1 に遷移する。
        unsafe {
            configure_u5_gpio_af(sck_gpio, SCK_NUM, AF)?;
            configure_u5_gpio_af(miso_gpio, MISO_NUM, AF)?;
            configure_u5_gpio_af(mosi_gpio, MOSI_NUM, AF)?;

            core::ptr::write_volatile(&raw mut (*spi_regs).cr1, U5SpiRegs::CR1_SSI);
            core::ptr::write_volatile(&raw mut (*spi_regs).cr2, 0); // TSIZE=0 (endless master stream)
            core::ptr::write_volatile(&raw mut (*spi_regs).cfg1, cfg1);
            core::ptr::write_volatile(&raw mut (*spi_regs).cfg2, cfg2);
            core::ptr::write_volatile(
                &raw mut (*spi_regs).cr1,
                U5SpiRegs::CR1_SSI | U5SpiRegs::CR1_SPE,
            );
            core::ptr::write_volatile(
                &raw mut (*spi_regs).cr1,
                U5SpiRegs::CR1_SSI | U5SpiRegs::CR1_SPE | U5SpiRegs::CR1_CSTART,
            );
        }

        Ok(Self {
            regs: spi_regs,
            max_spins: if max_spins == 0 { 1 } else { max_spins },
            _sck: sck,
            _miso: miso,
            _mosi: mosi,
        })
    }

    fn exchange_byte(&mut self, tx_byte: u8) -> Result<u8, HalError> {
        let mut spins = 0u32;
        loop {
            // SAFETY: SR.TXP (TX Packet space available) 確認。
            let sr = unsafe { core::ptr::read_volatile(&raw const (*self.regs).sr) };
            if (sr & U5SpiRegs::SR_MODF) != 0 {
                return Err(HalError::HardwareFault);
            }
            if (sr & U5SpiRegs::SR_TXP) != 0 {
                break;
            }
            spins = spins.saturating_add(1);
            if spins >= self.max_spins {
                return Err(HalError::Timeout);
            }
        }

        // SAFETY: 32-bit 書込による 4-byte FIFO パッキングを防ぐため、必ず `*mut u8` として 1 バイト書き込む。
        unsafe {
            core::ptr::write_volatile((&raw mut (*self.regs).txdr).cast::<u8>(), tx_byte);
        }

        spins = 0;
        loop {
            // SAFETY: SR.RXP (RX Packet available) 確認および `*const u8` による 1 バイト読み出し。
            let sr = unsafe { core::ptr::read_volatile(&raw const (*self.regs).sr) };
            if (sr & U5SpiRegs::SR_RXP) != 0 {
                let rx =
                    unsafe { core::ptr::read_volatile((&raw const (*self.regs).rxdr).cast::<u8>()) };
                if (sr & U5SpiRegs::SR_OVR) != 0 {
                    unsafe {
                        core::ptr::write_volatile(&raw mut (*self.regs).ifcr, U5SpiRegs::IFCR_OVRC);
                    }
                    return Err(HalError::Overrun);
                }
                return Ok(rx);
            }
            spins = spins.saturating_add(1);
            if spins >= self.max_spins {
                return Err(HalError::Timeout);
            }
        }
    }
}

impl<
    const SCK_PORT: char,
    const SCK_NUM: u8,
    const MISO_PORT: char,
    const MISO_NUM: u8,
    const MOSI_PORT: char,
    const MOSI_NUM: u8,
    const AF: u8,
> SpiBus for U5Spi<SCK_PORT, SCK_NUM, MISO_PORT, MISO_NUM, MOSI_PORT, MOSI_NUM, AF>
{
    fn transfer(&mut self, read: &mut [u8], write: &[u8]) -> Result<(), HalError> {
        let total = if read.len() >= write.len() {
            read.len()
        } else {
            write.len()
        };
        for idx in 0..total {
            let tx = write.get(idx).copied().unwrap_or(0x00);
            let rx = self.exchange_byte(tx)?;
            if let Some(dst) = read.get_mut(idx) {
                *dst = rx;
            }
        }
        Ok(())
    }

    fn flush(&mut self) -> Result<(), HalError> {
        let mut spins = 0u32;
        loop {
            // SAFETY: SR.TXC (TxFIFO transmission complete) の確認。
            let sr = unsafe { core::ptr::read_volatile(&raw const (*self.regs).sr) };
            if (sr & U5SpiRegs::SR_TXC) != 0 {
                return Ok(());
            }
            spins = spins.saturating_add(1);
            if spins >= self.max_spins {
                return Err(HalError::Timeout);
            }
        }
    }
}

/// STM32U5 新世代 I2C v2 レジスタマップ（RM0456 Section 59.7: `I2C1 = 0x4000_5400`, `I2C2 = 0x4000_5800`）。
#[repr(C)]
pub struct U5I2cRegs {
    pub cr1: u32,      // 0x00 Control register 1
    pub cr2: u32,      // 0x04 Control register 2
    pub oar1: u32,     // 0x08 Own address 1 register
    pub oar2: u32,     // 0x0C Own address 2 register
    pub timingr: u32,  // 0x10 Timing register
    pub timeoutr: u32, // 0x14 Timeout register
    pub isr: u32,      // 0x18 Interrupt and status register
    pub icr: u32,      // 0x1C Interrupt clear register
    pub pecr: u32,     // 0x20 PEC register
    pub rxdr: u32,     // 0x24 Receive data register
    pub txdr: u32,     // 0x28 Transmit data register
}

impl U5I2cRegs {
    pub const I2C1_BASE: usize = 0x4000_5400;
    pub const I2C2_BASE: usize = 0x4000_5800;

    pub const CR1_PE: u32 = 1 << 0;

    pub const CR2_RD_WRN: u32 = 1 << 10;
    pub const CR2_START: u32 = 1 << 13;
    pub const CR2_STOP: u32 = 1 << 14;
    pub const CR2_RELOAD: u32 = 1 << 24;
    pub const CR2_AUTOEND: u32 = 1 << 25;

    pub const ISR_TXE: u32 = 1 << 0;
    pub const ISR_TXIS: u32 = 1 << 1;
    pub const ISR_RXNE: u32 = 1 << 2;
    pub const ISR_NACKF: u32 = 1 << 4;
    pub const ISR_STOPF: u32 = 1 << 5;
    pub const ISR_TC: u32 = 1 << 6;
    pub const ISR_TCR: u32 = 1 << 7;
    pub const ISR_BERR: u32 = 1 << 8;
    pub const ISR_ARLO: u32 = 1 << 9;

    pub const ICR_NACKCF: u32 = 1 << 4;
    pub const ICR_STOPCF: u32 = 1 << 5;
    pub const ICR_BERRCF: u32 = 1 << 8;
    pub const ICR_ARLOCF: u32 = 1 << 9;

    /// カーネルクロック `ker_clk_hz` と目標バス速度 `bus_hz` (`100 kHz` / `400 kHz`) から `I2C_TIMINGR` を算出する。
    pub const fn compute_timingr(ker_clk_hz: u32, bus_hz: u32) -> Result<u32, HalError> {
        if ker_clk_hz < 4_000_000 || bus_hz == 0 || bus_hz > 400_000 {
            return Err(HalError::InvalidConfig);
        }
        // PRESC で内部約 4 MHz (250 ns step) に正規化して SCLH / SCLL / SCLDEL / SDADEL を構築
        let presc = (ker_clk_hz / 4_000_000).saturating_sub(1);
        if presc > 0xF {
            return Err(HalError::InvalidConfig);
        }
        let t_clk_hz = ker_clk_hz / (presc + 1);
        let half_cycles = t_clk_hz.div_ceil(2 * bus_hz);
        if half_cycles < 4 || half_cycles > 256 {
            return Err(HalError::InvalidConfig);
        }
        let scll = (half_cycles - 1) & 0xFF;
        let sclh = (half_cycles.saturating_sub(2)) & 0xFF;
        let sdadel = if bus_hz <= 100_000 { 2u32 } else { 1u32 };
        let scldel = if bus_hz <= 100_000 { 4u32 } else { 2u32 };
        Ok((presc << 28) | (scldel << 20) | (sdadel << 16) | (sclh << 8) | scll)
    }
}

/// オープンドレイン AF ピン所有権を強制する STM32U5 I2C マスタドライバ。
pub struct U5I2c<
    const SCL_PORT: char,
    const SCL_NUM: u8,
    const SDA_PORT: char,
    const SDA_NUM: u8,
    const AF: u8,
> {
    regs: *mut U5I2cRegs,
    max_spins: u32,
    _scl: Pin<SCL_PORT, SCL_NUM, AlternateOpenDrain<AF>>,
    _sda: Pin<SDA_PORT, SDA_NUM, AlternateOpenDrain<AF>>,
}

// SAFETY: 単一所有者または `PriorityMutex` 経由で直列化アクセスされる。
unsafe impl<
    const SCL_PORT: char,
    const SCL_NUM: u8,
    const SDA_PORT: char,
    const SDA_NUM: u8,
    const AF: u8,
> Send for U5I2c<SCL_PORT, SCL_NUM, SDA_PORT, SDA_NUM, AF>
{
}

impl<
    const SCL_PORT: char,
    const SCL_NUM: u8,
    const SDA_PORT: char,
    const SDA_NUM: u8,
    const AF: u8,
> U5I2c<SCL_PORT, SCL_NUM, SDA_PORT, SDA_NUM, AF>
{
    /// 指定レジスタベースで STM32U5 I2C マスタを初期化する。
    ///
    /// # Safety
    /// 各レジスタポインタは有効な `U5I2cRegs` / `U5GpioRegs` を指していること。
    #[allow(clippy::too_many_arguments)]
    pub unsafe fn new_at(
        i2c_regs: *mut U5I2cRegs,
        scl_gpio: *mut U5GpioRegs,
        sda_gpio: *mut U5GpioRegs,
        scl: Pin<SCL_PORT, SCL_NUM, AlternateOpenDrain<AF>>,
        sda: Pin<SDA_PORT, SDA_NUM, AlternateOpenDrain<AF>>,
        ker_clk_hz: u32,
        bus_hz: u32,
        max_spins: u32,
    ) -> Result<Self, HalError> {
        let timingr = U5I2cRegs::compute_timingr(ker_clk_hz, bus_hz)?;
        // SAFETY: 呼び出し元が各レジスタポインタを保証している。
        unsafe {
            configure_u5_gpio_af_open_drain(scl_gpio, SCL_NUM, AF)?;
            configure_u5_gpio_af_open_drain(sda_gpio, SDA_NUM, AF)?;

            core::ptr::write_volatile(&raw mut (*i2c_regs).cr1, 0);
            core::ptr::write_volatile(&raw mut (*i2c_regs).timingr, timingr);
            core::ptr::write_volatile(
                &raw mut (*i2c_regs).icr,
                U5I2cRegs::ICR_NACKCF
                    | U5I2cRegs::ICR_STOPCF
                    | U5I2cRegs::ICR_BERRCF
                    | U5I2cRegs::ICR_ARLOCF,
            );
            core::ptr::write_volatile(&raw mut (*i2c_regs).cr1, U5I2cRegs::CR1_PE);
        }

        Ok(Self {
            regs: i2c_regs,
            max_spins: if max_spins == 0 { 1 } else { max_spins },
            _scl: scl,
            _sda: sda,
        })
    }

    fn wait_isr_mask(&mut self, mask: u32) -> Result<u32, HalError> {
        let mut spins = 0u32;
        loop {
            // SAFETY: ISR 読み取りと NACK / ARLO / BERR 自動クリア。
            let isr = unsafe { core::ptr::read_volatile(&raw const (*self.regs).isr) };
            if (isr & (U5I2cRegs::ISR_NACKF | U5I2cRegs::ISR_ARLO | U5I2cRegs::ISR_BERR)) != 0 {
                unsafe {
                    core::ptr::write_volatile(
                        &raw mut (*self.regs).icr,
                        U5I2cRegs::ICR_NACKCF
                            | U5I2cRegs::ICR_STOPCF
                            | U5I2cRegs::ICR_ARLOCF
                            | U5I2cRegs::ICR_BERRCF,
                    );
                }
                if (isr & U5I2cRegs::ISR_NACKF) != 0 {
                    return Err(HalError::Nack);
                }
                if (isr & U5I2cRegs::ISR_ARLO) != 0 {
                    return Err(HalError::ArbitrationLoss);
                }
                return Err(HalError::HardwareFault);
            }
            if (isr & mask) != 0 {
                return Ok(isr);
            }
            spins = spins.saturating_add(1);
            if spins >= self.max_spins {
                return Err(HalError::Timeout);
            }
        }
    }

    fn write_segment(&mut self, addr_7bit: u8, bytes: &[u8], autoend: bool) -> Result<(), HalError> {
        if addr_7bit > 0x7F || bytes.len() > 255 {
            return Err(HalError::InvalidConfig);
        }
        let mut cr2 = ((addr_7bit as u32) << 1)
            | ((bytes.len() as u32) << 16)
            | U5I2cRegs::CR2_START;
        if autoend {
            cr2 |= U5I2cRegs::CR2_AUTOEND;
        }

        // SAFETY: CR2 へ転送長と START を発行し TXIS/TXE ごとに TXDR へ送出する。
        unsafe {
            core::ptr::write_volatile(&raw mut (*self.regs).cr2, cr2);
        }
        for &b in bytes {
            let _ = self.wait_isr_mask(U5I2cRegs::ISR_TXIS | U5I2cRegs::ISR_TXE)?;
            unsafe {
                core::ptr::write_volatile(&raw mut (*self.regs).txdr, b as u32);
            }
        }

        if autoend {
            let _ = self.wait_isr_mask(U5I2cRegs::ISR_STOPF)?;
            unsafe {
                core::ptr::write_volatile(&raw mut (*self.regs).icr, U5I2cRegs::ICR_STOPCF);
            }
        } else {
            let _ = self.wait_isr_mask(U5I2cRegs::ISR_TC)?;
        }
        Ok(())
    }
}

impl<
    const SCL_PORT: char,
    const SCL_NUM: u8,
    const SDA_PORT: char,
    const SDA_NUM: u8,
    const AF: u8,
> I2cBus for U5I2c<SCL_PORT, SCL_NUM, SDA_PORT, SDA_NUM, AF>
{
    fn write(&mut self, addr_7bit: u8, bytes: &[u8]) -> Result<(), HalError> {
        self.write_segment(addr_7bit, bytes, true)
    }

    fn read(&mut self, addr_7bit: u8, buffer: &mut [u8]) -> Result<(), HalError> {
        if addr_7bit > 0x7F || buffer.len() > 255 {
            return Err(HalError::InvalidConfig);
        }
        let cr2 = ((addr_7bit as u32) << 1)
            | U5I2cRegs::CR2_RD_WRN
            | ((buffer.len() as u32) << 16)
            | U5I2cRegs::CR2_START
            | U5I2cRegs::CR2_AUTOEND;
        // SAFETY: CR2 へ受信要求を発行し RXNE ごとに RXDR を回収して最後に STOPCF をクリアする。
        unsafe {
            core::ptr::write_volatile(&raw mut (*self.regs).cr2, cr2);
        }
        for slot in buffer.iter_mut() {
            let _ = self.wait_isr_mask(U5I2cRegs::ISR_RXNE)?;
            *slot = unsafe { (core::ptr::read_volatile(&raw const (*self.regs).rxdr) & 0xFF) as u8 };
        }
        let _ = self.wait_isr_mask(U5I2cRegs::ISR_STOPF)?;
        unsafe {
            core::ptr::write_volatile(&raw mut (*self.regs).icr, U5I2cRegs::ICR_STOPCF);
        }
        Ok(())
    }

    fn write_read(
        &mut self,
        addr_7bit: u8,
        bytes: &[u8],
        buffer: &mut [u8],
    ) -> Result<(), HalError> {
        // AUTOEND=0 で TC まで書き込み後、Repeated START で読み取りへ遷移する
        self.write_segment(addr_7bit, bytes, false)?;
        self.read(addr_7bit, buffer)
    }
}

/// STM32U5 IWDG（独立ハードウェアウォッチドッグ）レジスタマップ（RM0456 Section 49.4, `0x4000_3000`）。
#[repr(C)]
pub struct U5IwdgRegs {
    pub kr: u32,   // 0x00 Key register
    pub pr: u32,   // 0x04 Prescaler register
    pub rlr: u32,  // 0x08 Reload register
    pub sr: u32,   // 0x0C Status register
    pub winr: u32, // 0x10 Window register
    pub ewcr: u32, // 0x14 Early wakeup interrupt register
}

pub struct U5Iwdg {
    regs: *mut U5IwdgRegs,
    timeout_ms: u32,
}

impl U5Iwdg {
    pub const BASE_ADDR: usize = 0x4000_3000;
    pub const LSI_APPROX_HZ: u32 = 32_000;
    const KEY_UNLOCK: u32 = 0x5555;
    const KEY_RELOAD: u32 = 0xAAAA;
    const KEY_START: u32 = 0xCCCC;

    /// LSI クロック周波数（標準 `32_000` Hz）と希望タイムアウト `target_ms` から
    /// 最適な `(prescaler_code [0..=7], reload_12bit [1..=4095], actual_timeout_ms)` を算出する。
    pub const fn compute_prescaler_and_reload(
        lsi_hz: u32,
        target_ms: u32,
    ) -> Result<(u8, u16, u32), HalError> {
        if lsi_hz == 0 || target_ms == 0 {
            return Err(HalError::InvalidConfig);
        }
        // STM32U5 RM0456 Section 49.4.2: PR[3:0] は /4 (0) .. /1024 (8) まで対応、ここでは共通範囲 0..=7 (/4../512)
        let mut code = 0u8;
        while code <= 7 {
            let div = 4u64 << code;
            let ticks = ((target_ms as u64) * (lsi_hz as u64)).div_ceil(1_000 * div);
            if ticks >= 1 && ticks <= 0x0FFF {
                let actual_ms = ((ticks * div * 1_000) / (lsi_hz as u64)) as u32;
                return Ok((code, (ticks - 1) as u16, actual_ms));
            }
            code += 1;
        }
        Err(HalError::InvalidConfig)
    }

    /// 目標タイムアウト（ミリ秒）を指定して STM32U5 IWDG を起動する。
    ///
    /// # Safety
    /// `regs` は有効な `U5IwdgRegs` を指していること。
    pub unsafe fn start_with_timeout_at(
        regs: *mut U5IwdgRegs,
        timeout_ms: u32,
    ) -> Result<Self, HalError> {
        let (pr, rlr, actual_ms) =
            Self::compute_prescaler_and_reload(Self::LSI_APPROX_HZ, timeout_ms)?;
        // SAFETY: 呼び出し元が有効なレジスタポインタを保証している。
        unsafe {
            core::ptr::write_volatile(&raw mut (*regs).kr, Self::KEY_UNLOCK);
            core::ptr::write_volatile(&raw mut (*regs).pr, pr as u32);
            core::ptr::write_volatile(&raw mut (*regs).rlr, rlr as u32);
            core::ptr::write_volatile(&raw mut (*regs).kr, Self::KEY_RELOAD);
            core::ptr::write_volatile(&raw mut (*regs).kr, Self::KEY_START);
        }
        Ok(Self {
            regs,
            timeout_ms: actual_ms,
        })
    }

    #[inline]
    pub fn feed(&mut self) {
        // SAFETY: KR への 0xAAAA 書き込みは常に安全。
        unsafe {
            core::ptr::write_volatile(&raw mut (*self.regs).kr, Self::KEY_RELOAD);
        }
    }
}

impl HardwareWatchdog for U5Iwdg {
    #[inline]
    fn feed(&mut self) {
        U5Iwdg::feed(self);
    }

    #[inline]
    fn timeout_ms(&self) -> u32 {
        self.timeout_ms
    }
}

/// STM32U5 内蔵 FLASH コントローラレジスタマップ（RM0456 Section 7.9, Non-Secure Base: `0x4002_2000`）。
#[repr(C)]
pub struct U5FlashRegs {
    pub acr: u32,      // 0x00 Access control register
    _res0: u32,        // 0x04 Reserved
    pub nskeyr: u32,   // 0x08 Non-secure key register
    pub seckeyr: u32,  // 0x0C Secure key register
    pub optkeyr: u32,  // 0x10 Option key register
    _res1: u32,        // 0x14 Reserved
    pub pdkey1r: u32,  // 0x18 Power-down key 1 register
    pub pdkey2r: u32,  // 0x1C Power-down key 2 register
    pub nssr: u32,     // 0x20 Non-secure status register
    pub secsr: u32,    // 0x24 Secure status register
    pub nscr: u32,     // 0x28 Non-secure control register
    pub seccr: u32,    // 0x2C Secure control register
    pub eccr: u32,     // 0x30 ECC register
}

impl U5FlashRegs {
    pub const BASE_ADDR: usize = 0x4002_2000;
    pub const FLASH_MEM_BASE: usize = 0x0800_0000;
    pub const PAGE_BYTES: usize = 8192;
    pub const QUAD_WORD_BYTES: usize = 16;

    pub const KEY1: u32 = 0x4567_0123;
    pub const KEY2: u32 = 0xCDEF_89AB;

    pub const NSSR_EOP: u32 = 1 << 0;
    pub const NSSR_OPERR: u32 = 1 << 1;
    pub const NSSR_PROGERR: u32 = 1 << 3;
    pub const NSSR_WRPERR: u32 = 1 << 4;
    pub const NSSR_PGAERR: u32 = 1 << 5;
    pub const NSSR_SIZERR: u32 = 1 << 6;
    pub const NSSR_PGSERR: u32 = 1 << 7;
    pub const NSSR_OPTWERR: u32 = 1 << 13;
    pub const NSSR_BSY: u32 = 1 << 16;
    pub const NSSR_WDW: u32 = 1 << 17;
    pub const NSSR_ERR_MASK: u32 = Self::NSSR_OPERR
        | Self::NSSR_PROGERR
        | Self::NSSR_WRPERR
        | Self::NSSR_PGAERR
        | Self::NSSR_SIZERR
        | Self::NSSR_PGSERR
        | Self::NSSR_OPTWERR;

    pub const NSCR_PG: u32 = 1 << 0;
    pub const NSCR_PER: u32 = 1 << 1;
    pub const NSCR_PNB_SHIFT: u32 = 3;
    pub const NSCR_PNB_MASK: u32 = 0xFF << 3;
    pub const NSCR_BKER: u32 = 1 << 11;
    pub const NSCR_STRT: u32 = 1 << 16;
    pub const NSCR_LOCK: u32 = 1 << 31;
}

/// STM32U5 内蔵デュアルバンク Flash ドライバ（8 KB 均一ページ消去・16 バイト Quad-Word ECC 書き込み）。
///
/// `FlashPartition` と組み合わせることで `NvsStore` や `OtaSlotManager` のバックエンドとして直接利用できる。
pub struct U5InternalFlash {
    regs: *mut U5FlashRegs,
    mem_base: *mut u8,
    capacity_bytes: usize,
    pages_per_bank: usize,
    max_spins: u32,
    simulate_hw_controller: bool,
}

// SAFETY: 単一所有者または `PriorityMutex` で排他制御される。
unsafe impl Send for U5InternalFlash {}

impl U5InternalFlash {
    /// STM32U595 / STM32U5A5（4 MB デュアルバンク = 各バンク 256 ページ × 8 KB）の実機ドライバを生成する。
    ///
    /// # Safety
    /// 実機 STM32U5（4 MB Flash 搭載品）上で単一インスタンスのみ生成し、XIP 実行中コード領域を上書きしないこと。
    pub const unsafe fn hardware_4mb(max_spins: u32) -> Self {
        Self {
            regs: U5FlashRegs::BASE_ADDR as *mut U5FlashRegs,
            mem_base: U5FlashRegs::FLASH_MEM_BASE as *mut u8,
            capacity_bytes: 4 * 1024 * 1024,
            pages_per_bank: 256,
            max_spins: if max_spins == 0 { 1 } else { max_spins },
            simulate_hw_controller: false,
        }
    }

    /// STM32U575 / STM32U585（2 MB デュアルバンク = 各バンク 128 ページ × 8 KB）の実機ドライバを生成する。
    ///
    /// # Safety
    /// 実機 STM32U5（2 MB Flash 搭載品）上で単一インスタンスのみ生成し、XIP 実行中コード領域を上書きしないこと。
    pub const unsafe fn hardware_2mb(max_spins: u32) -> Self {
        Self {
            regs: U5FlashRegs::BASE_ADDR as *mut U5FlashRegs,
            mem_base: U5FlashRegs::FLASH_MEM_BASE as *mut u8,
            capacity_bytes: 2 * 1024 * 1024,
            pages_per_bank: 128,
            max_spins: if max_spins == 0 { 1 } else { max_spins },
            simulate_hw_controller: false,
        }
    }

    /// 任意のレジスタ・バックエンドメモリ領域で初期化する（ホスト単体テストでのコントローラ模擬に対応）。
    ///
    /// # Safety
    /// `regs` は有効な `U5FlashRegs`、`mem_base` は 4 バイト以上整列された `capacity_bytes` 以上の有効メモリを指すこと。
    pub unsafe fn new_simulated_at(
        regs: *mut U5FlashRegs,
        mem_base: *mut u8,
        capacity_bytes: usize,
        pages_per_bank: usize,
        max_spins: u32,
    ) -> Result<Self, HalError> {
        if regs.is_null()
            || mem_base.is_null()
            || !(mem_base as usize).is_multiple_of(4)
            || capacity_bytes == 0
            || !capacity_bytes.is_multiple_of(U5FlashRegs::PAGE_BYTES)
            || pages_per_bank == 0
            || pages_per_bank > 256
            || capacity_bytes / U5FlashRegs::PAGE_BYTES > pages_per_bank * 2
        {
            return Err(HalError::InvalidConfig);
        }
        Ok(Self {
            regs,
            mem_base,
            capacity_bytes,
            pages_per_bank,
            max_spins: if max_spins == 0 { 1 } else { max_spins },
            simulate_hw_controller: true,
        })
    }

    #[inline]
    fn memory_barrier() {
        #[cfg(target_arch = "arm")]
        // SAFETY: Flash Quad-Word ラッチ確定のためのデータ同期バリア。
        unsafe {
            core::arch::asm!("dsb sy", options(nostack, preserves_flags));
        }
        #[cfg(not(target_arch = "arm"))]
        core::sync::atomic::compiler_fence(core::sync::atomic::Ordering::SeqCst);
    }

    fn wait_not_busy(&self) -> Result<u32, HalError> {
        let mut spins = 0u32;
        loop {
            // SAFETY: NSSR ステータスの読み取り。
            let nssr = unsafe { core::ptr::read_volatile(&raw const (*self.regs).nssr) };
            if (nssr & (U5FlashRegs::NSSR_BSY | U5FlashRegs::NSSR_WDW)) == 0 {
                if (nssr & U5FlashRegs::NSSR_ERR_MASK) != 0 {
                    // SAFETY: rc_w1 エラーフラグをクリアして復帰可能にする（模擬 RAM レジスタ時はビット解除）。
                    unsafe {
                        let clear_val = if self.simulate_hw_controller {
                            nssr & !(U5FlashRegs::NSSR_ERR_MASK | U5FlashRegs::NSSR_EOP)
                        } else {
                            nssr & (U5FlashRegs::NSSR_ERR_MASK | U5FlashRegs::NSSR_EOP)
                        };
                        core::ptr::write_volatile(&raw mut (*self.regs).nssr, clear_val);
                    }
                    return Err(HalError::HardwareFault);
                }
                return Ok(nssr);
            }
            spins = spins.saturating_add(1);
            if spins >= self.max_spins {
                return Err(HalError::Timeout);
            }
        }
    }

    fn clear_status_flags(&mut self) {
        // SAFETY: NSSR の保留 EOP および全エラーフラグを消去する（実機は rc_w1 書込、模擬 RAM 時はビットクリア）。
        unsafe {
            let val = if self.simulate_hw_controller {
                let cur = core::ptr::read_volatile(&raw const (*self.regs).nssr);
                cur & !(U5FlashRegs::NSSR_ERR_MASK | U5FlashRegs::NSSR_EOP)
            } else {
                U5FlashRegs::NSSR_ERR_MASK | U5FlashRegs::NSSR_EOP
            };
            core::ptr::write_volatile(&raw mut (*self.regs).nssr, val);
        }
    }

    fn unlock(&mut self) -> Result<(), HalError> {
        // SAFETY: NSCR.LOCK が立っている場合のみ NSKEYR へ KEY1 -> KEY2 を書き込んで解錠する。
        unsafe {
            let nscr = core::ptr::read_volatile(&raw const (*self.regs).nscr);
            if (nscr & U5FlashRegs::NSCR_LOCK) != 0 {
                core::ptr::write_volatile(&raw mut (*self.regs).nskeyr, U5FlashRegs::KEY1);
                core::ptr::write_volatile(&raw mut (*self.regs).nskeyr, U5FlashRegs::KEY2);
                if self.simulate_hw_controller {
                    core::ptr::write_volatile(
                        &raw mut (*self.regs).nscr,
                        nscr & !U5FlashRegs::NSCR_LOCK,
                    );
                }
            }
            let after = core::ptr::read_volatile(&raw const (*self.regs).nscr);
            if (after & U5FlashRegs::NSCR_LOCK) != 0 {
                return Err(HalError::HardwareFault);
            }
        }
        Ok(())
    }

    fn relock(&mut self) {
        // SAFETY: PG / PER / PNB / BKER を落とした上で NSCR.LOCK を再セットする。
        unsafe {
            core::ptr::write_volatile(&raw mut (*self.regs).nscr, U5FlashRegs::NSCR_LOCK);
        }
    }
}

impl NorFlash for U5InternalFlash {
    #[inline]
    fn erase_size(&self) -> usize {
        U5FlashRegs::PAGE_BYTES
    }

    #[inline]
    fn write_granularity(&self) -> usize {
        U5FlashRegs::QUAD_WORD_BYTES
    }

    #[inline]
    fn capacity(&self) -> usize {
        self.capacity_bytes
    }

    fn read(&mut self, offset: u32, out: &mut [u8]) -> Result<(), HalError> {
        let start = offset as usize;
        let end = start.checked_add(out.len()).ok_or(HalError::InvalidConfig)?;
        if end > self.capacity_bytes {
            return Err(HalError::InvalidConfig);
        }
        if out.is_empty() {
            return Ok(());
        }
        let _ = self.wait_not_busy()?;
        for (i, dst) in out.iter_mut().enumerate() {
            // SAFETY: 範囲検証済みメモリマップド Flash からの 1 バイト volatile 読み取り。
            *dst = unsafe { core::ptr::read_volatile(self.mem_base.add(start + i)) };
        }
        Ok(())
    }

    fn erase(&mut self, offset: u32, len: u32) -> Result<(), HalError> {
        let start = offset as usize;
        let len_usize = len as usize;
        let end = start.checked_add(len_usize).ok_or(HalError::InvalidConfig)?;
        if !start.is_multiple_of(U5FlashRegs::PAGE_BYTES)
            || !len_usize.is_multiple_of(U5FlashRegs::PAGE_BYTES)
            || end > self.capacity_bytes
        {
            return Err(HalError::InvalidConfig);
        }
        if len_usize == 0 {
            return Ok(());
        }

        let _ = self.wait_not_busy()?;
        self.clear_status_flags();
        self.unlock()?;

        let first_page = start / U5FlashRegs::PAGE_BYTES;
        let page_count = len_usize / U5FlashRegs::PAGE_BYTES;
        let mut last_cmd_no_lock = 0u32;

        let res = (|| -> Result<(), HalError> {
            for idx in 0..page_count {
                let abs_page = first_page + idx;
                let (bker, bank_pnb) = if abs_page >= self.pages_per_bank {
                    (U5FlashRegs::NSCR_BKER, abs_page - self.pages_per_bank)
                } else {
                    (0u32, abs_page)
                };
                let cmd = U5FlashRegs::NSCR_PER
                    | bker
                    | (((bank_pnb as u32) << U5FlashRegs::NSCR_PNB_SHIFT)
                        & U5FlashRegs::NSCR_PNB_MASK);
                last_cmd_no_lock = cmd;
                // SAFETY: RM0456 Section 7.3.6 ページ消去手順に従い PER | BKER | PNB 設定後に STRT を立てる。
                unsafe {
                    core::ptr::write_volatile(&raw mut (*self.regs).nscr, cmd);
                    core::ptr::write_volatile(
                        &raw mut (*self.regs).nscr,
                        cmd | U5FlashRegs::NSCR_STRT,
                    );
                }
                Self::memory_barrier();
                let _ = self.wait_not_busy()?;

                if self.simulate_hw_controller {
                    let page_byte_off = abs_page * U5FlashRegs::PAGE_BYTES;
                    for b in 0..U5FlashRegs::PAGE_BYTES {
                        // SAFETY: ホスト模擬バッファの該当 8 KB ページを 0xFF 消去状態にする。
                        unsafe {
                            core::ptr::write_volatile(self.mem_base.add(page_byte_off + b), 0xFF);
                        }
                    }
                }
            }
            Ok(())
        })();

        self.clear_status_flags();
        if self.simulate_hw_controller {
            // テストから直前の BKER / PNB 構成を検証できるよう LOCK ビットを付加して保持する
            unsafe {
                core::ptr::write_volatile(
                    &raw mut (*self.regs).nscr,
                    (last_cmd_no_lock & !U5FlashRegs::NSCR_PER) | U5FlashRegs::NSCR_LOCK,
                );
            }
        } else {
            self.relock();
        }
        res
    }

    fn write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), HalError> {
        let start = offset as usize;
        let end = start
            .checked_add(bytes.len())
            .ok_or(HalError::InvalidConfig)?;
        if !start.is_multiple_of(U5FlashRegs::QUAD_WORD_BYTES)
            || !bytes.len().is_multiple_of(U5FlashRegs::QUAD_WORD_BYTES)
            || end > self.capacity_bytes
        {
            return Err(HalError::InvalidConfig);
        }
        if bytes.is_empty() {
            return Ok(());
        }

        let _ = self.wait_not_busy()?;
        self.clear_status_flags();
        self.unlock()?;

        let res = (|| -> Result<(), HalError> {
            // SAFETY: Quad-Word 書き込みモード (NSCR.PG) を有効化する。
            unsafe {
                core::ptr::write_volatile(&raw mut (*self.regs).nscr, U5FlashRegs::NSCR_PG);
            }

            let mut chunk_off = 0usize;
            while chunk_off < bytes.len() {
                let dst_u32 = unsafe { self.mem_base.add(start + chunk_off).cast::<u32>() };
                if self.simulate_hw_controller {
                    // STM32U5 ECC Flash は未消去 (非 0xFFFF_FFFF) の Quad-Word への再書き込みで PROGERR を起こす
                    for w in 0..4 {
                        let cur = unsafe { core::ptr::read_volatile(dst_u32.add(w)) };
                        if cur != 0xFFFF_FFFF {
                            unsafe {
                                core::ptr::write_volatile(
                                    &raw mut (*self.regs).nssr,
                                    U5FlashRegs::NSSR_PROGERR,
                                );
                            }
                            let _ = self.wait_not_busy()?;
                        }
                    }
                }

                for w in 0..4 {
                    let b = chunk_off + w * 4;
                    let word =
                        u32::from_le_bytes([bytes[b], bytes[b + 1], bytes[b + 2], bytes[b + 3]]);
                    // SAFETY: 16 バイト境界整列済みの Flash アドレスへ 32-bit 4 連続書き込みを行う。
                    unsafe {
                        core::ptr::write_volatile(dst_u32.add(w), word);
                    }
                }
                Self::memory_barrier();
                let _ = self.wait_not_busy()?;
                chunk_off += U5FlashRegs::QUAD_WORD_BYTES;
            }
            Ok(())
        })();

        self.clear_status_flags();
        self.relock();
        res
    }
}

const fn eq_bytes(a: &[u8], b: &[u8]) -> bool {
    if a.len() != b.len() {
        return false;
    }
    let mut i = 0;
    while i < a.len() {
        if a[i] != b[i] {
            return false;
        }
        i += 1;
    }
    true
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::mem::offset_of;

    #[test]
    fn rm0456_stm32u5_register_offsets_are_exact() {
        assert_eq!(offset_of!(U5RccRegs, cr), 0x00);
        assert_eq!(offset_of!(U5RccRegs, ahb2enr1), 0x8C);
        assert_eq!(offset_of!(U5RccRegs, ahb3enr), 0x94);
        assert_eq!(offset_of!(U5RccRegs, apb1enr1), 0x9C);
        assert_eq!(offset_of!(U5RccRegs, apb2enr), 0xA4);
        assert_eq!(offset_of!(U5RccRegs, apb3enr), 0xA8);
        assert_eq!(offset_of!(U5RccRegs, ccipr1), 0xE0);
        assert_eq!(offset_of!(U5RccRegs, ccipr3), 0xE8);
        assert_eq!(offset_of!(U5RccRegs, bdcr), 0xF0);
        assert_eq!(offset_of!(U5RccRegs, csr), 0xF4);

        assert_eq!(offset_of!(U5PwrRegs, svmcr), 0x10);

        assert_eq!(offset_of!(U5UsartRegs, cr1), 0x00);
        assert_eq!(offset_of!(U5UsartRegs, brr), 0x0C);
        assert_eq!(offset_of!(U5UsartRegs, isr), 0x1C);
        assert_eq!(offset_of!(U5UsartRegs, icr), 0x20);
        assert_eq!(offset_of!(U5UsartRegs, rdr), 0x24);
        assert_eq!(offset_of!(U5UsartRegs, tdr), 0x28);

        assert_eq!(offset_of!(U5SpiRegs, cr1), 0x00);
        assert_eq!(offset_of!(U5SpiRegs, cfg1), 0x08);
        assert_eq!(offset_of!(U5SpiRegs, cfg2), 0x0C);
        assert_eq!(offset_of!(U5SpiRegs, sr), 0x14);
        assert_eq!(offset_of!(U5SpiRegs, ifcr), 0x18);
        assert_eq!(offset_of!(U5SpiRegs, txdr), 0x20);
        assert_eq!(offset_of!(U5SpiRegs, rxdr), 0x30);

        assert_eq!(offset_of!(U5I2cRegs, cr1), 0x00);
        assert_eq!(offset_of!(U5I2cRegs, timingr), 0x10);
        assert_eq!(offset_of!(U5I2cRegs, isr), 0x18);
        assert_eq!(offset_of!(U5I2cRegs, icr), 0x1C);
        assert_eq!(offset_of!(U5I2cRegs, rxdr), 0x24);
        assert_eq!(offset_of!(U5I2cRegs, txdr), 0x28);

        assert_eq!(offset_of!(U5IwdgRegs, kr), 0x00);
        assert_eq!(offset_of!(U5IwdgRegs, winr), 0x10);
        assert_eq!(offset_of!(U5IwdgRegs, ewcr), 0x14);

        assert_eq!(offset_of!(U5ExtiRegs, rtsr1), 0x00);
        assert_eq!(offset_of!(U5ExtiRegs, ftsr1), 0x04);
        assert_eq!(offset_of!(U5ExtiRegs, rpr1), 0x0C);
        assert_eq!(offset_of!(U5ExtiRegs, fpr1), 0x10);
        assert_eq!(offset_of!(U5ExtiRegs, exticr), 0x60);
        assert_eq!(offset_of!(U5ExtiRegs, lockrg), 0x70);
        assert_eq!(offset_of!(U5ExtiRegs, imr1), 0x80);
        assert_eq!(offset_of!(U5ExtiRegs, emr1), 0x84);

        assert_eq!(offset_of!(U5FlashRegs, acr), 0x00);
        assert_eq!(offset_of!(U5FlashRegs, nskeyr), 0x08);
        assert_eq!(offset_of!(U5FlashRegs, optkeyr), 0x10);
        assert_eq!(offset_of!(U5FlashRegs, nssr), 0x20);
        assert_eq!(offset_of!(U5FlashRegs, nscr), 0x28);
        assert_eq!(offset_of!(U5FlashRegs, eccr), 0x30);
    }

    #[test]
    fn vddio2_lpuart1_pg7_pg8_af8_and_brr_calculation() {
        // LPUART1: 256 * 16,000,000 / 115,200 = 35,556 (0x8AE4)
        assert_eq!(
            U5UsartRegs::compute_brr(U5UartKind::LpUart, HSI16_CLOCK_HZ, 115_200),
            Ok(35_556)
        );
        // USART2: 16,000,000 / 115,200 = 139 (0x8B)
        assert_eq!(
            U5UsartRegs::compute_brr(U5UartKind::StandardUsart, HSI16_CLOCK_HZ, 115_200),
            Ok(139)
        );

        let mut rcc: U5RccRegs = unsafe { core::mem::zeroed() };
        let mut pwr: U5PwrRegs = unsafe { core::mem::zeroed() };
        let mut gpiog: U5GpioRegs = unsafe { core::mem::zeroed() };
        let mut lpuart1: U5UsartRegs = unsafe { core::mem::zeroed() };

        unsafe {
            // HSI16 レディビットを模擬セット
            core::ptr::write_volatile(&raw mut rcc.cr, U5RccRegs::CR_HSIRDY);
            U5PwrRegs::enable_vddio2(&raw mut rcc, &raw mut pwr);
            U5RccRegs::enable_gpio_port(&raw mut rcc, 'G').unwrap();
            U5RccRegs::enable_uart_with_hsi16(&raw mut rcc, "LPUART1", 10).unwrap();
        }

        // PWREN, IO2SV (PG7/PG8 用 VDDIO2), GPIOGEN, LPUART1EN, CCIPR3=HSI16 を確認
        assert_ne!(rcc.ahb3enr & (1 << 2), 0);
        assert_ne!(pwr.svmcr & U5PwrRegs::SVMCR_IO2SV, 0);
        assert_ne!(rcc.ahb2enr1 & (1 << 6), 0);
        assert_ne!(rcc.apb3enr & (1 << 6), 0);
        assert_eq!(rcc.ccipr3 & 0b111, 0b010);

        let pg7 = unsafe { Pin::<'G', 7>::summon() }.into_alternate::<8>();
        let pg8 = unsafe { Pin::<'G', 8>::summon() }.into_alternate::<8>();
        let mut modem_uart = unsafe {
            U5Uart::new_at(
                &raw mut lpuart1,
                &raw mut gpiog,
                &raw mut gpiog,
                U5UartKind::LpUart,
                pg7,
                pg8,
                HSI16_CLOCK_HZ,
                115_200,
                10,
            )
            .unwrap()
        };

        // PG7 は AFRL[31:28] = 8、PG8 は AFRH[3:0] = 8 に設定されていること！
        assert_eq!((gpiog.afrl >> 28) & 0xF, 8);
        assert_eq!(gpiog.afrh & 0xF, 8);
        assert_eq!(lpuart1.brr, 35_556);

        // ORE エラー発生時は ICR.ORECF を自動書き込んで復帰し HalError::Overrun を返すこと
        unsafe {
            core::ptr::write_volatile(&raw mut lpuart1.isr, U5UsartRegs::ISR_ORE);
        }
        assert_eq!(modem_uart.read_byte(), Err(HalError::Overrun));
        assert_eq!(
            lpuart1.icr,
            U5UsartRegs::ICR_ORECF | U5UsartRegs::ICR_FECF
        );
    }

    #[test]
    fn u5_spi_v2_8bit_fifo_i2c_v2_autoend_and_iwdg_operations() {
        let mut rcc: U5RccRegs = unsafe { core::mem::zeroed() };
        let mut gpioa: U5GpioRegs = unsafe { core::mem::zeroed() };
        let mut gpiob: U5GpioRegs = unsafe { core::mem::zeroed() };
        let mut spi1_regs: U5SpiRegs = unsafe { core::mem::zeroed() };
        let mut i2c1_regs: U5I2cRegs = unsafe { core::mem::zeroed() };
        let mut iwdg_regs: U5IwdgRegs = unsafe { core::mem::zeroed() };

        unsafe {
            core::ptr::write_volatile(&raw mut rcc.cr, U5RccRegs::CR_HSIRDY);
            U5RccRegs::enable_spi(&raw mut rcc, "SPI1").unwrap();
            U5RccRegs::enable_i2c_with_hsi16(&raw mut rcc, "I2C1", 10).unwrap();
        }
        assert_ne!(rcc.apb2enr & (1 << 12), 0);
        assert_ne!(rcc.apb1enr1 & (1 << 21), 0);
        assert_eq!((rcc.ccipr1 >> 10) & 0b11, 0b10); // I2C1SEL = HSI16

        // U5 SPI1: 独立 TXDR (0x20) / RXDR (0x30) への 8-bit アクセスを検証
        let sck = unsafe { Pin::<'A', 5>::summon() }.into_alternate::<5>();
        let miso = unsafe { Pin::<'A', 6>::summon() }.into_alternate::<5>();
        let mosi = unsafe { Pin::<'A', 7>::summon() }.into_alternate::<5>();
        let mut spi = unsafe {
            U5Spi::new_at(
                &raw mut spi1_regs,
                &raw mut gpioa,
                &raw mut gpioa,
                &raw mut gpioa,
                sck,
                miso,
                mosi,
                SpiMode::Mode3,
                HSI16_CLOCK_HZ,
                4_000_000,
                8,
            )
            .unwrap()
        };
        assert_ne!(spi1_regs.cr1 & U5SpiRegs::CR1_CSTART, 0);
        assert_ne!(
            spi1_regs.cfg2 & (U5SpiRegs::CFG2_CPOL | U5SpiRegs::CFG2_CPHA),
            0
        );

        spi1_regs.sr = U5SpiRegs::SR_TXP | U5SpiRegs::SR_RXP | U5SpiRegs::SR_TXC;
        spi1_regs.rxdr = 0x7E;
        let mut rx = [0u8; 1];
        spi.transfer(&mut rx, &[0x3C]).unwrap();
        assert_eq!((spi1_regs.txdr & 0xFF) as u8, 0x3C);
        assert_eq!(rx[0], 0x7E);
        spi.flush().unwrap();

        // U5 I2C1: PB8/PB9 Open-Drain AF4, AUTOEND write & NACK handling
        let scl = unsafe { Pin::<'B', 8>::summon() }.into_alternate_open_drain::<4>();
        let sda = unsafe { Pin::<'B', 9>::summon() }.into_alternate_open_drain::<4>();
        let mut i2c = unsafe {
            U5I2c::new_at(
                &raw mut i2c1_regs,
                &raw mut gpiob,
                &raw mut gpiob,
                scl,
                sda,
                HSI16_CLOCK_HZ,
                400_000,
                8,
            )
            .unwrap()
        };
        assert_eq!((gpiob.otyper >> 8) & 0b11, 0b11);
        i2c1_regs.isr = U5I2cRegs::ISR_TXIS | U5I2cRegs::ISR_STOPF;
        i2c.write(0x50, &[0xAB]).unwrap();
        assert_eq!(i2c1_regs.txdr, 0xAB);
        assert_ne!(i2c1_regs.cr2 & U5I2cRegs::CR2_AUTOEND, 0);

        i2c1_regs.isr = U5I2cRegs::ISR_NACKF;
        assert_eq!(i2c.write(0x50, &[0x00]), Err(HalError::Nack));
        assert_ne!(i2c1_regs.icr & U5I2cRegs::ICR_NACKCF, 0);

        // U5 IWDG: 1000 ms 起動 & フィード確認
        let mut iwdg = unsafe { U5Iwdg::start_with_timeout_at(&raw mut iwdg_regs, 1_000).unwrap() };
        assert_eq!(iwdg.timeout_ms(), 1_000);
        HardwareWatchdog::feed(&mut iwdg);
        assert_eq!(iwdg_regs.kr, 0xAAAA);

        // U5 EXTI: PC13 (EXTI13 = IRQn 24, 8-bit EXTICR4[15:8] = Port C(2), Both edges RPR1/FPR1)
        let mut gpioc: U5GpioRegs = unsafe { core::mem::zeroed() };
        let mut exti: U5ExtiRegs = unsafe { core::mem::zeroed() };
        let pc13 = unsafe { Pin::<'C', 13>::summon() }.into_input();
        let mut u5_exti = unsafe {
            U5ExtiInput::new_at(
                &raw mut gpioc,
                &raw mut exti,
                pc13,
                U5PullMode::PullDown,
                ExtiEdge::Both,
            )
            .unwrap()
        };
        assert_eq!(u5_exti.irqn(), Ok(24));
        assert_eq!((exti.exticr[3] >> 8) & 0xFF, 2); // Port C = 2 in 8-bit slot
        assert_ne!(exti.rtsr1 & (1 << 13), 0);
        assert_ne!(exti.ftsr1 & (1 << 13), 0);
        assert_ne!(exti.imr1 & (1 << 13), 0);

        unsafe {
            core::ptr::write_volatile(&raw mut exti.rpr1, 1 << 13);
            core::ptr::write_volatile(&raw mut exti.fpr1, 0);
        }
        assert_eq!(u5_exti.check_and_clear_pending(), (true, false));
        unsafe {
            core::ptr::write_volatile(&raw mut exti.rpr1, 0);
            core::ptr::write_volatile(&raw mut exti.fpr1, 1 << 13);
        }
        assert_eq!(u5_exti.check_and_clear_pending(), (false, true));
    }

    #[test]
    fn u5_internal_flash_8kb_dual_bank_erase_16b_quadword_ecc_and_relock() {
        #[repr(align(16))]
        struct Aligned32Kb([u8; 4 * U5FlashRegs::PAGE_BYTES]);

        let mut flash_regs: U5FlashRegs = unsafe { core::mem::zeroed() };
        flash_regs.nscr = U5FlashRegs::NSCR_LOCK;
        let mut backing = Aligned32Kb([0x55; 4 * U5FlashRegs::PAGE_BYTES]);

        // 4 ページ構成 (各バンク 2 ページ = Bank 1: page 0..1, Bank 2: page 2..3) を模擬
        let mut flash = unsafe {
            U5InternalFlash::new_simulated_at(
                &raw mut flash_regs,
                backing.0.as_mut_ptr(),
                backing.0.len(),
                2,
                16,
            )
            .unwrap()
        };
        assert_eq!(flash.erase_size(), 8192);
        assert_eq!(flash.write_granularity(), 16);

        // 非 8KB 整列消去や非 16B 整列書き込みは拒否されること
        assert_eq!(flash.erase(4096, 8192), Err(HalError::InvalidConfig));
        assert_eq!(flash.write(0, &[0xAA; 8]), Err(HalError::InvalidConfig));

        // 未消去 (0x55) の Quad-Word への直接書き込みは ECC PROGERR (HardwareFault) で遮断され、再ロックされること
        assert_eq!(flash.write(0, &[0x11; 16]), Err(HalError::HardwareFault));
        assert_ne!(flash_regs.nscr & U5FlashRegs::NSCR_LOCK, 0);

        // Bank 2 先頭ページ (abs_page = 2 => BKER=1, PNB=0, offset = 16384) を消去
        flash.erase(16_384, 8_192).unwrap();
        assert_eq!(flash_regs.nskeyr, U5FlashRegs::KEY2);
        assert_ne!(flash_regs.nscr & U5FlashRegs::NSCR_BKER, 0);
        assert_eq!(
            (flash_regs.nscr & U5FlashRegs::NSCR_PNB_MASK) >> U5FlashRegs::NSCR_PNB_SHIFT,
            0
        );
        assert_ne!(flash_regs.nscr & U5FlashRegs::NSCR_LOCK, 0);

        // 消去済み Bank 2 ページへ 32 バイト (2 Quad-Words) を書き込み & 読み戻し検証
        let payload: [u8; 32] = core::array::from_fn(|i| (0xA0 + i) as u8);
        flash.write(16_384, &payload).unwrap();
        assert_eq!(flash_regs.nscr, U5FlashRegs::NSCR_LOCK);

        let mut readback = [0u8; 32];
        flash.read(16_384, &mut readback).unwrap();
        assert_eq!(readback, payload);

        // 同一 Quad-Word への二重上書きは ECC PROGERR として検出されること
        assert_eq!(
            flash.write(16_384, &[0x00; 16]),
            Err(HalError::HardwareFault)
        );
    }

    #[test]
    fn u5_reset_controller_maps_csr_flags_preserves_lsi_and_sets_aircr() {
        let mut rcc: U5RccRegs = unsafe { core::mem::zeroed() };
        let mut aircr: u32 = 0x0000_0300; // PRIGROUP = 3
        rcc.csr = 0x0000_0003 // LSION | LSIRDY
            | U5Reset::CSR_OBLRSTF
            | U5Reset::CSR_PINRSTF
            | U5Reset::CSR_BORRSTF
            | U5Reset::CSR_SFTRSTF
            | U5Reset::CSR_IWDGRSTF
            | U5Reset::CSR_WWDGRSTF
            | U5Reset::CSR_LPWRRSTF;

        let mut reset = unsafe { U5Reset::from_raw(&raw mut rcc, &raw mut aircr) };
        let ctl: &mut dyn ResetController = &mut reset;
        let reason = ctl.reset_reason();
        assert!(reason.contains(ResetReason::OPTION_BYTE));
        assert!(reason.contains(ResetReason::EXTERNAL_PIN));
        assert!(reason.contains(ResetReason::BROWN_OUT));
        assert!(reason.contains(ResetReason::SOFTWARE));
        assert!(reason.contains(ResetReason::WATCHDOG));
        assert!(reason.contains(ResetReason::LOW_POWER));
        assert!(!reason.contains(ResetReason::POWER_ON));
        assert!(!reason.contains(ResetReason::DEBUG_PROBE));

        ctl.clear_reset_reason();
        assert_ne!(rcc.csr & U5Reset::CSR_RMVF, 0);
        assert_eq!(rcc.csr & 0x0000_0003, 0x0000_0003);

        ctl.request_software_reset();
        assert_eq!(
            aircr,
            U5Reset::AIRCR_VECTKEY | 0x0000_0300 | U5Reset::AIRCR_SYSRESETREQ
        );
    }
}
