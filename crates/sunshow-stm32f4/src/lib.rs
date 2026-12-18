#![no_std]
//! `sunshow-stm32f4`: STM32F401xD/E (RM0368) 向け軽量レジスタレベル HAL ドライバ。
//!
//! - **RCC** (`0x4002_3800`): GPIO ポート、USART1/2/6、SPI1/2/3、I2C1/2/3 クロック有効化（デフォルト HSI = 16 MHz）
//! - **GPIO** (`0x4002_0000..`): 所有権 `Pin` を消費する `DigitalOutput` / `DigitalInput` / Push-Pull & Open-Drain AF 構成
//! - **USART1/2/6** (`USART2 = 0x4000_4400`): `SerialPort` およびゼロスピン割り込み駆動用 `NonBlockingSerialHw` 実装
//! - **SPI1/2/3** (`SPI1 = 0x4001_3000`): ボーレート分周・4 モード対応 `SpiBus` マスタ実装
//! - **I2C1/2/3** (`I2C1 = 0x4000_5400`): Standard (100kHz) / Fast (400kHz)・NACK 自動復旧対応 `I2cBus` マスタ実装
//! - **IWDG** (`0x4000_3000`): ミリ秒指定自動分周対応 `HardwareWatchdog` 実装
//!
//! すべてのドライバは実機 MMIO アドレスだけでなく模擬レジスタポインタ注入にも対応し、
//! ホスト PC 上でビットレベルのレジスタ遷移を単体テスト可能にしている。

#[cfg(test)]
extern crate std;

use sunshow_hal::{
    Alternate, AlternateOpenDrain, DigitalInput, DigitalOutput, HalError, HardwareWatchdog,
    I2cBus, Input, NonBlockingSerialHw, OutputPushPull, Pin, SerialPort, SpiBus, SpiMode,
};

/// STM32F401 リセット直後の内蔵高速発振器（HSI）クロック周波数（16 MHz）。
pub const HSI_CLOCK_HZ: u32 = 16_000_000;

/// RCC レジスタマップ（RM0368 Section 6.3, Base: `0x4002_3800`）。
#[repr(C)]
pub struct RccRegs {
    pub cr: u32,         // 0x00
    pub pllcfgr: u32,    // 0x04
    pub cfgr: u32,       // 0x08
    pub cir: u32,        // 0x0C
    pub ahb1rstr: u32,   // 0x10
    pub ahb2rstr: u32,   // 0x14
    _res0: [u32; 2],     // 0x18..0x1C
    pub apb1rstr: u32,   // 0x20
    pub apb2rstr: u32,   // 0x24
    _res1: [u32; 2],     // 0x28..0x2C
    pub ahb1enr: u32,    // 0x30
    pub ahb2enr: u32,    // 0x34
    _res2: [u32; 2],     // 0x38..0x3C
    pub apb1enr: u32,    // 0x40
    pub apb2enr: u32,    // 0x44
}

impl RccRegs {
    pub const BASE_ADDR: usize = 0x4002_3800;

    /// 指定 GPIO ポート (`'A'`..=`'E'`, `'H'`) の AHB1 クロックを有効化する。
    ///
    /// # Safety
    /// `rcc` は有効な `RccRegs` を指していること。
    pub unsafe fn enable_gpio_port(rcc: *mut Self, port: char) -> Result<(), HalError> {
        let bit = match port {
            'A' => 0,
            'B' => 1,
            'C' => 2,
            'D' => 3,
            'E' => 4,
            'H' => 7,
            _ => return Err(HalError::InvalidConfig),
        };
        // SAFETY: 呼び出し元が有効な RCC ポインタを保証する。
        unsafe {
            let cur = core::ptr::read_volatile(&raw const (*rcc).ahb1enr);
            core::ptr::write_volatile(&raw mut (*rcc).ahb1enr, cur | (1 << bit));
            // クロック有効化直後のパイプライン遅延同期用ダミーリード
            let _ = core::ptr::read_volatile(&raw const (*rcc).ahb1enr);
        }
        Ok(())
    }

    /// 指定 USART ペリフェラル (`"USART1"`, `"USART2"`, `"USART6"`) の APB クロックを有効化する。
    ///
    /// # Safety
    /// `rcc` は有効な `RccRegs` を指していること。
    pub unsafe fn enable_usart(rcc: *mut Self, peripheral: &str) -> Result<(), HalError> {
        let p = peripheral.as_bytes();
        // SAFETY: 呼び出し元が有効な RCC ポインタを保証する。
        unsafe {
            if eq_bytes(p, b"USART2") {
                let cur = core::ptr::read_volatile(&raw const (*rcc).apb1enr);
                core::ptr::write_volatile(&raw mut (*rcc).apb1enr, cur | (1 << 17));
                let _ = core::ptr::read_volatile(&raw const (*rcc).apb1enr);
                Ok(())
            } else if eq_bytes(p, b"USART1") {
                let cur = core::ptr::read_volatile(&raw const (*rcc).apb2enr);
                core::ptr::write_volatile(&raw mut (*rcc).apb2enr, cur | (1 << 4));
                let _ = core::ptr::read_volatile(&raw const (*rcc).apb2enr);
                Ok(())
            } else if eq_bytes(p, b"USART6") {
                let cur = core::ptr::read_volatile(&raw const (*rcc).apb2enr);
                core::ptr::write_volatile(&raw mut (*rcc).apb2enr, cur | (1 << 5));
                let _ = core::ptr::read_volatile(&raw const (*rcc).apb2enr);
                Ok(())
            } else {
                Err(HalError::InvalidConfig)
            }
        }
    }

    /// 指定 SPI ペリフェラル (`"SPI1"`, `"SPI2"`, `"SPI3"`) の APB クロックを有効化する。
    ///
    /// # Safety
    /// `rcc` は有効な `RccRegs` を指していること。
    pub unsafe fn enable_spi(rcc: *mut Self, peripheral: &str) -> Result<(), HalError> {
        let p = peripheral.as_bytes();
        // SAFETY: 呼び出し元が有効な RCC ポインタを保証する。
        unsafe {
            if eq_bytes(p, b"SPI1") {
                let cur = core::ptr::read_volatile(&raw const (*rcc).apb2enr);
                core::ptr::write_volatile(&raw mut (*rcc).apb2enr, cur | (1 << 12));
                let _ = core::ptr::read_volatile(&raw const (*rcc).apb2enr);
                Ok(())
            } else if eq_bytes(p, b"SPI2") {
                let cur = core::ptr::read_volatile(&raw const (*rcc).apb1enr);
                core::ptr::write_volatile(&raw mut (*rcc).apb1enr, cur | (1 << 14));
                let _ = core::ptr::read_volatile(&raw const (*rcc).apb1enr);
                Ok(())
            } else if eq_bytes(p, b"SPI3") {
                let cur = core::ptr::read_volatile(&raw const (*rcc).apb1enr);
                core::ptr::write_volatile(&raw mut (*rcc).apb1enr, cur | (1 << 15));
                let _ = core::ptr::read_volatile(&raw const (*rcc).apb1enr);
                Ok(())
            } else {
                Err(HalError::InvalidConfig)
            }
        }
    }

    /// 指定 I2C ペリフェラル (`"I2C1"`, `"I2C2"`, `"I2C3"`) の APB1 クロックを有効化する。
    ///
    /// # Safety
    /// `rcc` は有効な `RccRegs` を指していること。
    pub unsafe fn enable_i2c(rcc: *mut Self, peripheral: &str) -> Result<(), HalError> {
        let p = peripheral.as_bytes();
        let bit = if eq_bytes(p, b"I2C1") {
            21
        } else if eq_bytes(p, b"I2C2") {
            22
        } else if eq_bytes(p, b"I2C3") {
            23
        } else {
            return Err(HalError::InvalidConfig);
        };
        // SAFETY: 呼び出し元が有効な RCC ポインタを保証する。
        unsafe {
            let cur = core::ptr::read_volatile(&raw const (*rcc).apb1enr);
            core::ptr::write_volatile(&raw mut (*rcc).apb1enr, cur | (1 << bit));
            let _ = core::ptr::read_volatile(&raw const (*rcc).apb1enr);
        }
        Ok(())
    }
}

/// GPIO ポートレジスタマップ（RM0368 Section 8.4, `GPIOA = 0x4002_0000`, stride `0x0400`）。
#[repr(C)]
pub struct GpioRegs {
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
}

impl GpioRegs {
    pub const GPIOA_BASE: usize = 0x4002_0000;
    pub const PORT_STRIDE: usize = 0x0400;

    /// ポート文字から実機 MMIO ベースアドレスを算出する。
    pub const fn hardware_addr(port: char) -> Result<usize, HalError> {
        let idx = match port {
            'A' => 0,
            'B' => 1,
            'C' => 2,
            'D' => 3,
            'E' => 4,
            'H' => 7,
            _ => return Err(HalError::InvalidConfig),
        };
        Ok(Self::GPIOA_BASE + idx * Self::PORT_STRIDE)
    }
}

/// GPIO 入力プル抵抗設定。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PullMode {
    Floating = 0b00,
    PullUp = 0b01,
    PullDown = 0b10,
}

/// 所有権 `Pin<PORT, NUM, OutputPushPull>` を保持する STM32F4 デジタル出力ドライバ。
pub struct F4GpioOutput<const PORT: char, const NUM: u8> {
    regs: *mut GpioRegs,
    _pin: Pin<PORT, NUM, OutputPushPull>,
}

impl<const PORT: char, const NUM: u8> F4GpioOutput<PORT, NUM> {
    /// 実機 MMIO アドレスを使用して出力ピンを構成する（事前に RCC でポートクロック有効化が必要）。
    ///
    /// # Safety
    /// STM32F4 実機上で対象ポートの RCC クロックが有効化されていること。
    pub unsafe fn new_hardware(
        pin: Pin<PORT, NUM, OutputPushPull>,
        initial_high: bool,
    ) -> Result<Self, HalError> {
        let addr = GpioRegs::hardware_addr(PORT)?;
        // SAFETY: 実機アドレスと単一ピン所有権が保証されている。
        unsafe { Self::new_at(addr as *mut GpioRegs, pin, initial_high) }
    }

    /// 指定レジスタベースに対して出力ピンを構成する（ホスト模擬テスト兼用）。
    ///
    /// # Safety
    /// `regs` は有効な `GpioRegs` を指していること。
    pub unsafe fn new_at(
        regs: *mut GpioRegs,
        pin: Pin<PORT, NUM, OutputPushPull>,
        initial_high: bool,
    ) -> Result<Self, HalError> {
        if NUM > 15 {
            return Err(HalError::InvalidConfig);
        }
        let shift2 = (NUM as u32) * 2;
        // SAFETY: 呼び出し元が有効なレジスタ領域を保証している。
        unsafe {
            // 初期出力レベルを先に BSRR で確定してグリッチを防止
            let bsrr_bit = if initial_high {
                1u32 << NUM
            } else {
                1u32 << (NUM + 16)
            };
            core::ptr::write_volatile(&raw mut (*regs).bsrr, bsrr_bit);

            // OTYPER: Push-Pull (0)
            let otyper = core::ptr::read_volatile(&raw const (*regs).otyper) & !(1u32 << NUM);
            core::ptr::write_volatile(&raw mut (*regs).otyper, otyper);

            // MODER: General purpose output (0b01)
            let moder = (core::ptr::read_volatile(&raw const (*regs).moder) & !(0b11 << shift2))
                | (0b01 << shift2);
            core::ptr::write_volatile(&raw mut (*regs).moder, moder);
        }
        Ok(Self { regs, _pin: pin })
    }
}

impl<const PORT: char, const NUM: u8> DigitalOutput for F4GpioOutput<PORT, NUM> {
    #[inline]
    fn set_high(&mut self) -> Result<(), HalError> {
        // SAFETY: BSRR への単一ビット書き込みはアトミックで他ピンに影響しない。
        unsafe {
            core::ptr::write_volatile(&raw mut (*self.regs).bsrr, 1u32 << NUM);
        }
        Ok(())
    }

    #[inline]
    fn set_low(&mut self) -> Result<(), HalError> {
        // SAFETY: BSRR 上位16ビットへの書き込みはアトミックなリセットとして作用する。
        unsafe {
            core::ptr::write_volatile(&raw mut (*self.regs).bsrr, 1u32 << (NUM + 16));
        }
        Ok(())
    }

    #[inline]
    fn toggle(&mut self) -> Result<(), HalError> {
        // SAFETY: ODR の現在ビットを読んで BSRR で反転させる。
        let is_set = unsafe { (core::ptr::read_volatile(&raw const (*self.regs).odr) & (1u32 << NUM)) != 0 };
        if is_set {
            self.set_low()
        } else {
            self.set_high()
        }
    }
}

/// 所有権 `Pin<PORT, NUM, Input>` を保持する STM32F4 デジタル入力ドライバ。
pub struct F4GpioInput<const PORT: char, const NUM: u8> {
    regs: *const GpioRegs,
    _pin: Pin<PORT, NUM, Input>,
}

impl<const PORT: char, const NUM: u8> F4GpioInput<PORT, NUM> {
    /// 指定レジスタベースに対して入力ピンを構成する。
    ///
    /// # Safety
    /// `regs` は有効な `GpioRegs` を指していること。
    pub unsafe fn new_at(
        regs: *mut GpioRegs,
        pin: Pin<PORT, NUM, Input>,
        pull: PullMode,
    ) -> Result<Self, HalError> {
        if NUM > 15 {
            return Err(HalError::InvalidConfig);
        }
        let shift2 = (NUM as u32) * 2;
        // SAFETY: 呼び出し元が有効なレジスタ領域を保証する。
        unsafe {
            // MODER: Input (0b00)
            let moder = core::ptr::read_volatile(&raw const (*regs).moder) & !(0b11 << shift2);
            core::ptr::write_volatile(&raw mut (*regs).moder, moder);

            // PUPDR: Pull 設定
            let pupdr = (core::ptr::read_volatile(&raw const (*regs).pupdr) & !(0b11 << shift2))
                | ((pull as u32) << shift2);
            core::ptr::write_volatile(&raw mut (*regs).pupdr, pupdr);
        }
        Ok(Self { regs, _pin: pin })
    }
}

impl<const PORT: char, const NUM: u8> DigitalInput for F4GpioInput<PORT, NUM> {
    #[inline]
    fn is_high(&self) -> Result<bool, HalError> {
        // SAFETY: IDR からの読み取り専用アクセス。
        let idr = unsafe { core::ptr::read_volatile(&raw const (*self.regs).idr) };
        Ok((idr & (1u32 << NUM)) != 0)
    }
}

/// GPIO ピンを Alternate Function モード（例：USART2 = `AF7`）に設定する。
///
/// # Safety
/// `regs` は有効な `GpioRegs` を指していること。
pub unsafe fn configure_gpio_af(regs: *mut GpioRegs, pin_num: u8, af: u8) -> Result<(), HalError> {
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

        // PUPDR: Pull-Up (RX フローティングノイズ防止)
        let pupdr = (core::ptr::read_volatile(&raw const (*regs).pupdr) & !(0b11 << shift2))
            | (0b01 << shift2);
        core::ptr::write_volatile(&raw mut (*regs).pupdr, pupdr);

        // MODER: Alternate Function (0b10)
        let moder = (core::ptr::read_volatile(&raw const (*regs).moder) & !(0b11 << shift2))
            | (0b10 << shift2);
        core::ptr::write_volatile(&raw mut (*regs).moder, moder);
    }
    Ok(())
}

/// GPIO ピンをオープンドレイン Alternate Function モード（例：I2C1/2/3 = `AF4`）に設定する。
///
/// # Safety
/// `regs` は有効な `GpioRegs` を指していること。
pub unsafe fn configure_gpio_af_open_drain(
    regs: *mut GpioRegs,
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
        configure_gpio_af(regs, pin_num, af)
    }
}

/// USART レジスタマップ（RM0368 Section 19.6, `USART2 = 0x4000_4400`）。
#[repr(C)]
pub struct UsartRegs {
    pub sr: u32,   // 0x00 Status register
    pub dr: u32,   // 0x04 Data register
    pub brr: u32,  // 0x08 Baud rate register
    pub cr1: u32,  // 0x0C Control register 1
    pub cr2: u32,  // 0x10 Control register 2
    pub cr3: u32,  // 0x14 Control register 3
    pub gtpr: u32, // 0x18 Guard time and prescaler register
}

impl UsartRegs {
    pub const USART2_BASE: usize = 0x4000_4400;
    pub const USART1_BASE: usize = 0x4001_1000;
    pub const USART6_BASE: usize = 0x4001_1400;

    /// STM32F4 シリーズ共通の USART2 NVIC 割り込み番号（IRQn = 38）。
    pub const USART2_IRQN: u8 = 38;

    pub const SR_FE: u32 = 1 << 1;
    pub const SR_ORE: u32 = 1 << 3;
    pub const SR_RXNE: u32 = 1 << 5;
    pub const SR_TC: u32 = 1 << 6;
    pub const SR_TXE: u32 = 1 << 7;

    pub const CR1_RE: u32 = 1 << 2;
    pub const CR1_TE: u32 = 1 << 3;
    pub const CR1_RXNEIE: u32 = 1 << 5;
    pub const CR1_TCIE: u32 = 1 << 6;
    pub const CR1_TXEIE: u32 = 1 << 7;
    pub const CR1_UE: u32 = 1 << 13;

    pub const fn hardware_addr_and_af(peripheral: &str) -> Result<(usize, u8), HalError> {
        let bytes = peripheral.as_bytes();
        if eq_bytes(bytes, b"USART2") {
            Ok((Self::USART2_BASE, 7))
        } else if eq_bytes(bytes, b"USART1") {
            Ok((Self::USART1_BASE, 7))
        } else if eq_bytes(bytes, b"USART6") {
            Ok((Self::USART6_BASE, 8))
        } else {
            Err(HalError::InvalidConfig)
        }
    }

    /// OVER8=0（16倍オーバーサンプリング）時の `USART_BRR` 値を算出する。
    pub const fn compute_brr(pclk_hz: u32, baudrate: u32) -> Result<u32, HalError> {
        if baudrate == 0 || pclk_hz < baudrate * 16 {
            return Err(HalError::InvalidConfig);
        }
        let brr = (pclk_hz + (baudrate / 2)) / baudrate;
        if brr == 0 || brr > 0xFFFF {
            return Err(HalError::InvalidConfig);
        }
        Ok(brr)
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

/// STM32F4 USART ドライバ（無限スピン防止のタイムアウト上限付き）。
pub struct F4Usart<
    const TX_PORT: char,
    const TX_NUM: u8,
    const RX_PORT: char,
    const RX_NUM: u8,
    const AF: u8,
> {
    regs: *mut UsartRegs,
    max_tx_spins: u32,
    _tx: Pin<TX_PORT, TX_NUM, Alternate<AF>>,
    _rx: Pin<RX_PORT, RX_NUM, Alternate<AF>>,
}

// SAFETY: レジスタアクセスは単一タスク専有または `CriticalCell` / `PriorityMutex` により直列化される。
unsafe impl<
    const TX_PORT: char,
    const TX_NUM: u8,
    const RX_PORT: char,
    const RX_NUM: u8,
    const AF: u8,
> Send for F4Usart<TX_PORT, TX_NUM, RX_PORT, RX_NUM, AF>
{
}

impl<
    const TX_PORT: char,
    const TX_NUM: u8,
    const RX_PORT: char,
    const RX_NUM: u8,
    const AF: u8,
> F4Usart<TX_PORT, TX_NUM, RX_PORT, RX_NUM, AF>
{
    /// 指定レジスタ群を初期化して USART 送受信を有効化する。
    ///
    /// # Safety
    /// `usart_regs`, `tx_gpio_regs`, `rx_gpio_regs` はそれぞれ有効なレジスタ構造体を指していること。
    pub unsafe fn new_at(
        usart_regs: *mut UsartRegs,
        tx_gpio_regs: *mut GpioRegs,
        rx_gpio_regs: *mut GpioRegs,
        tx: Pin<TX_PORT, TX_NUM, Alternate<AF>>,
        rx: Pin<RX_PORT, RX_NUM, Alternate<AF>>,
        pclk_hz: u32,
        baudrate: u32,
        max_tx_spins: u32,
    ) -> Result<Self, HalError> {
        let brr = UsartRegs::compute_brr(pclk_hz, baudrate)?;
        // SAFETY: 呼び出し元が各レジスタポインタの妥当性を保証している。
        unsafe {
            configure_gpio_af(tx_gpio_regs, TX_NUM, AF)?;
            configure_gpio_af(rx_gpio_regs, RX_NUM, AF)?;

            core::ptr::write_volatile(&raw mut (*usart_regs).cr1, 0);
            core::ptr::write_volatile(&raw mut (*usart_regs).cr2, 0);
            core::ptr::write_volatile(&raw mut (*usart_regs).cr3, 0);
            core::ptr::write_volatile(&raw mut (*usart_regs).brr, brr);
            core::ptr::write_volatile(
                &raw mut (*usart_regs).cr1,
                UsartRegs::CR1_UE | UsartRegs::CR1_TE | UsartRegs::CR1_RE,
            );
        }

        Ok(Self {
            regs: usart_regs,
            max_tx_spins,
            _tx: tx,
            _rx: rx,
        })
    }

    /// 受信レジスタ非空割り込み（`CR1.RXNEIE`）を有効化する。
    #[inline]
    pub fn enable_rx_interrupt(&mut self) {
        // SAFETY: CR1 レジスタの RXNEIE ビットをセットする。
        unsafe {
            let cr1 = core::ptr::read_volatile(&raw const (*self.regs).cr1);
            core::ptr::write_volatile(&raw mut (*self.regs).cr1, cr1 | UsartRegs::CR1_RXNEIE);
        }
    }

    /// 指定された USART レジスタから ISR 内で 1 バイト非ブロッキング読み出しを行う（エラーラッチ自動解除付き）。
    ///
    /// # Safety
    /// `regs` は有効な `UsartRegs` を指していること。
    #[inline]
    pub unsafe fn read_byte_in_isr(regs: *mut UsartRegs) -> Option<u8> {
        // SAFETY: ISR 内で SR -> DR の順に読み出し、RXNE / ORE / FE フラグを確実にクリアして割り込みループを防ぐ。
        unsafe {
            let sr = core::ptr::read_volatile(&raw const (*regs).sr);
            if (sr & (UsartRegs::SR_ORE | UsartRegs::SR_FE)) != 0 {
                let _ = core::ptr::read_volatile(&raw const (*regs).dr);
                return None;
            }
            if (sr & UsartRegs::SR_RXNE) != 0 {
                Some((core::ptr::read_volatile(&raw const (*regs).dr) & 0xFF) as u8)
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
> SerialPort for F4Usart<TX_PORT, TX_NUM, RX_PORT, RX_NUM, AF>
{
    fn write_bytes(&mut self, bytes: &[u8]) -> Result<(), HalError> {
        for &byte in bytes {
            let mut spins = 0u32;
            loop {
                // SAFETY: SR レジスタの読み取り。
                let sr = unsafe { core::ptr::read_volatile(&raw const (*self.regs).sr) };
                if (sr & UsartRegs::SR_TXE) != 0 {
                    break;
                }
                spins = spins.saturating_add(1);
                if spins > self.max_tx_spins {
                    return Err(HalError::Timeout);
                }
            }
            // SAFETY: TXE 確認後の DR レジスタへの 8bit 書き込み。
            unsafe {
                core::ptr::write_volatile(&raw mut (*self.regs).dr, byte as u32);
            }
        }
        Ok(())
    }

    fn read_byte(&mut self) -> Result<Option<u8>, HalError> {
        // SAFETY: SR -> DR の順で読み取る（RM0368 規定のエラーフラグクリア手順にも準拠）。
        unsafe {
            let sr = core::ptr::read_volatile(&raw const (*self.regs).sr);
            if (sr & (UsartRegs::SR_ORE | UsartRegs::SR_FE)) != 0 {
                // DR を空読みして ORE/FE ラッチをクリアしハングを防ぐ
                let _ = core::ptr::read_volatile(&raw const (*self.regs).dr);
                if (sr & UsartRegs::SR_ORE) != 0 {
                    return Err(HalError::Overrun);
                }
                return Err(HalError::Framing);
            }
            if (sr & UsartRegs::SR_RXNE) != 0 {
                let data = (core::ptr::read_volatile(&raw const (*self.regs).dr) & 0xFF) as u8;
                Ok(Some(data))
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
> NonBlockingSerialHw for F4Usart<TX_PORT, TX_NUM, RX_PORT, RX_NUM, AF>
{
    #[inline]
    fn try_read_byte(&mut self) -> Result<Option<u8>, HalError> {
        self.read_byte()
    }

    #[inline]
    fn try_write_byte(&mut self, byte: u8) -> Result<bool, HalError> {
        // SAFETY: SR.TXE が立っている場合のみスピンせず 1 バイト DR へ書き込む。
        unsafe {
            let sr = core::ptr::read_volatile(&raw const (*self.regs).sr);
            if (sr & UsartRegs::SR_TXE) == 0 {
                return Ok(false);
            }
            core::ptr::write_volatile(&raw mut (*self.regs).dr, byte as u32);
            Ok(true)
        }
    }

    #[inline]
    fn is_tx_complete(&self) -> bool {
        // SAFETY: SR.TC (Transmission Complete) の読み取り専用確認。
        let sr = unsafe { core::ptr::read_volatile(&raw const (*self.regs).sr) };
        (sr & UsartRegs::SR_TC) != 0
    }

    #[inline]
    fn set_rx_interrupt(&mut self, enabled: bool) {
        // SAFETY: CR1.RXNEIE ビットを更新する。
        unsafe {
            let prev = core::ptr::read_volatile(&raw const (*self.regs).cr1);
            let next = if enabled {
                prev | UsartRegs::CR1_RXNEIE
            } else {
                prev & !UsartRegs::CR1_RXNEIE
            };
            core::ptr::write_volatile(&raw mut (*self.regs).cr1, next);
        }
    }

    #[inline]
    fn set_tx_empty_interrupt(&mut self, enabled: bool) {
        // SAFETY: CR1.TXEIE ビットを更新する。
        unsafe {
            let prev = core::ptr::read_volatile(&raw const (*self.regs).cr1);
            let next = if enabled {
                prev | UsartRegs::CR1_TXEIE
            } else {
                prev & !UsartRegs::CR1_TXEIE
            };
            core::ptr::write_volatile(&raw mut (*self.regs).cr1, next);
        }
    }
}

/// STM32F4 SPI レジスタマップ（RM0368 Section 20.5: `SPI1 = 0x4001_3000`, `SPI2 = 0x4000_3800`, `SPI3 = 0x4000_3C00`）。
#[repr(C)]
pub struct SpiRegs {
    pub cr1: u32,     // 0x00 Control register 1
    pub cr2: u32,     // 0x04 Control register 2
    pub sr: u32,      // 0x08 Status register
    pub dr: u32,      // 0x0C Data register
    pub crcpr: u32,   // 0x10 CRC polynomial register
    pub rxcrcr: u32,  // 0x14 RX CRC register
    pub txcrcr: u32,  // 0x18 TX CRC register
    pub i2scfgr: u32, // 0x1C I2S configuration register
    pub i2spr: u32,   // 0x20 I2S prescaler register
}

impl SpiRegs {
    pub const SPI1_BASE: usize = 0x4001_3000;
    pub const SPI2_BASE: usize = 0x4000_3800;
    pub const SPI3_BASE: usize = 0x4000_3C00;

    pub const CR1_CPHA: u32 = 1 << 0;
    pub const CR1_CPOL: u32 = 1 << 1;
    pub const CR1_MSTR: u32 = 1 << 2;
    pub const CR1_SPE: u32 = 1 << 6;
    pub const CR1_SSI: u32 = 1 << 8;
    pub const CR1_SSM: u32 = 1 << 9;

    pub const SR_RXNE: u32 = 1 << 0;
    pub const SR_TXE: u32 = 1 << 1;
    pub const SR_MODF: u32 = 1 << 5;
    pub const SR_OVR: u32 = 1 << 6;
    pub const SR_BSY: u32 = 1 << 7;

    /// `pclk_hz / (2 << br) <= target_sck_hz` を満たす最小のボーレート分周フィールド `BR[2:0]` (`0..=7`) を算出する。
    pub const fn compute_br_code(pclk_hz: u32, target_sck_hz: u32) -> Result<u32, HalError> {
        if pclk_hz == 0 || target_sck_hz == 0 {
            return Err(HalError::InvalidConfig);
        }
        let mut code = 0u32;
        while code < 8 {
            let div = 2u32 << code;
            let sck = pclk_hz.div_ceil(div);
            if sck <= target_sck_hz {
                return Ok(code);
            }
            code += 1;
        }
        Err(HalError::InvalidConfig)
    }
}

/// ピン所有権を保持する STM32F4 8-bit SPI マスタドライバ。
pub struct F4Spi<
    const SCK_PORT: char,
    const SCK_NUM: u8,
    const MISO_PORT: char,
    const MISO_NUM: u8,
    const MOSI_PORT: char,
    const MOSI_NUM: u8,
    const AF: u8,
> {
    regs: *mut SpiRegs,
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
> Send for F4Spi<SCK_PORT, SCK_NUM, MISO_PORT, MISO_NUM, MOSI_PORT, MOSI_NUM, AF>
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
> F4Spi<SCK_PORT, SCK_NUM, MISO_PORT, MISO_NUM, MOSI_PORT, MOSI_NUM, AF>
{
    /// 指定レジスタベースで 8-bit フルデュプレックス SPI マスタを初期化する。
    ///
    /// # Safety
    /// 各レジスタポインタは有効な `SpiRegs` / `GpioRegs` を指していること。
    #[allow(clippy::too_many_arguments)]
    pub unsafe fn new_at(
        spi_regs: *mut SpiRegs,
        sck_gpio: *mut GpioRegs,
        miso_gpio: *mut GpioRegs,
        mosi_gpio: *mut GpioRegs,
        sck: Pin<SCK_PORT, SCK_NUM, Alternate<AF>>,
        miso: Pin<MISO_PORT, MISO_NUM, Alternate<AF>>,
        mosi: Pin<MOSI_PORT, MOSI_NUM, Alternate<AF>>,
        mode: SpiMode,
        pclk_hz: u32,
        target_sck_hz: u32,
        max_spins: u32,
    ) -> Result<Self, HalError> {
        let br = SpiRegs::compute_br_code(pclk_hz, target_sck_hz)?;
        let mut cr1 = SpiRegs::CR1_MSTR
            | SpiRegs::CR1_SSM
            | SpiRegs::CR1_SSI
            | (br << 3)
            | SpiRegs::CR1_SPE;
        if mode.cpol_high() {
            cr1 |= SpiRegs::CR1_CPOL;
        }
        if mode.cpha_second_edge() {
            cr1 |= SpiRegs::CR1_CPHA;
        }

        // SAFETY: 呼び出し元がレジスタポインタを保証している。
        unsafe {
            configure_gpio_af(sck_gpio, SCK_NUM, AF)?;
            configure_gpio_af(miso_gpio, MISO_NUM, AF)?;
            configure_gpio_af(mosi_gpio, MOSI_NUM, AF)?;

            core::ptr::write_volatile(&raw mut (*spi_regs).cr1, 0);
            core::ptr::write_volatile(&raw mut (*spi_regs).cr2, 0);
            core::ptr::write_volatile(&raw mut (*spi_regs).i2scfgr, 0);
            core::ptr::write_volatile(&raw mut (*spi_regs).cr1, cr1);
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
            // SAFETY: SR レジスタの TXE 確認。
            let sr = unsafe { core::ptr::read_volatile(&raw const (*self.regs).sr) };
            if (sr & SpiRegs::SR_MODF) != 0 {
                return Err(HalError::HardwareFault);
            }
            if (sr & SpiRegs::SR_TXE) != 0 {
                break;
            }
            spins = spins.saturating_add(1);
            if spins >= self.max_spins {
                return Err(HalError::Timeout);
            }
        }

        // SAFETY: DR への 8-bit 送信データ書込。
        unsafe {
            core::ptr::write_volatile(&raw mut (*self.regs).dr, tx_byte as u32);
        }

        spins = 0;
        loop {
            // SAFETY: SR レジスタの RXNE 確認。
            let sr = unsafe { core::ptr::read_volatile(&raw const (*self.regs).sr) };
            if (sr & SpiRegs::SR_RXNE) != 0 {
                let rx = unsafe { (core::ptr::read_volatile(&raw const (*self.regs).dr) & 0xFF) as u8 };
                if (sr & SpiRegs::SR_OVR) != 0 {
                    // RM0368 OVR クリアシーケンス: DR 読取後に SR を読む
                    let _ = unsafe { core::ptr::read_volatile(&raw const (*self.regs).sr) };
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
> SpiBus for F4Spi<SCK_PORT, SCK_NUM, MISO_PORT, MISO_NUM, MOSI_PORT, MOSI_NUM, AF>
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
            // SAFETY: SR.TXE == 1 かつ SR.BSY == 0 になるまでバウンデッド待機。
            let sr = unsafe { core::ptr::read_volatile(&raw const (*self.regs).sr) };
            if (sr & SpiRegs::SR_TXE) != 0 && (sr & SpiRegs::SR_BSY) == 0 {
                return Ok(());
            }
            spins = spins.saturating_add(1);
            if spins >= self.max_spins {
                return Err(HalError::Timeout);
            }
        }
    }
}

/// STM32F4 I2C レジスタマップ（RM0368 Section 18.6: `I2C1 = 0x4000_5400`, `I2C2 = 0x4000_5800`, `I2C3 = 0x4000_5C00`）。
#[repr(C)]
pub struct I2cRegs {
    pub cr1: u32,   // 0x00 Control register 1
    pub cr2: u32,   // 0x04 Control register 2
    pub oar1: u32,  // 0x08 Own address register 1
    pub oar2: u32,  // 0x0C Own address register 2
    pub dr: u32,    // 0x10 Data register
    pub sr1: u32,   // 0x14 Status register 1
    pub sr2: u32,   // 0x18 Status register 2
    pub ccr: u32,   // 0x1C Clock control register
    pub trise: u32, // 0x20 TRISE register
    pub fltr: u32,  // 0x24 FLTR register
}

impl I2cRegs {
    pub const I2C1_BASE: usize = 0x4000_5400;
    pub const I2C2_BASE: usize = 0x4000_5800;
    pub const I2C3_BASE: usize = 0x4000_5C00;

    pub const CR1_PE: u32 = 1 << 0;
    pub const CR1_START: u32 = 1 << 8;
    pub const CR1_STOP: u32 = 1 << 9;
    pub const CR1_ACK: u32 = 1 << 10;
    pub const CR1_SWRST: u32 = 1 << 15;

    pub const SR1_SB: u32 = 1 << 0;
    pub const SR1_ADDR: u32 = 1 << 1;
    pub const SR1_BTF: u32 = 1 << 2;
    pub const SR1_RXNE: u32 = 1 << 6;
    pub const SR1_TXE: u32 = 1 << 7;
    pub const SR1_BERR: u32 = 1 << 8;
    pub const SR1_ARLO: u32 = 1 << 9;
    pub const SR1_AF: u32 = 1 << 10;

    pub const CCR_FS: u32 = 1 << 15;

    /// APB1 クロック `pclk1_hz` (`2..=50 MHz`) と目標バス速度 `bus_hz` (`<= 400 kHz`) から
    /// `(cr2_freq_mhz, ccr_reg, trise_reg)` を算出する。
    pub const fn compute_timing(pclk1_hz: u32, bus_hz: u32) -> Result<(u32, u32, u32), HalError> {
        let freq_mhz = pclk1_hz / 1_000_000;
        if freq_mhz < 2 || freq_mhz > 50 || bus_hz == 0 || bus_hz > 400_000 {
            return Err(HalError::InvalidConfig);
        }
        if bus_hz <= 100_000 {
            // Standard mode (<= 100 kHz): T_high = T_low = CCR * T_pclk1 => CCR = pclk1 / (2 * bus_hz), min 4
            let mut ccr = pclk1_hz.div_ceil(2 * bus_hz);
            if ccr < 4 {
                ccr = 4;
            }
            if ccr > 0x0FFF {
                return Err(HalError::InvalidConfig);
            }
            let trise = freq_mhz + 1; // 1000 ns max rise time
            Ok((freq_mhz, ccr, trise))
        } else {
            // Fast mode (<= 400 kHz, DUTY=0 => T_low = 2 * T_high): CCR = pclk1 / (3 * bus_hz), min 1
            let mut ccr = pclk1_hz.div_ceil(3 * bus_hz);
            if ccr < 1 {
                ccr = 1;
            }
            if ccr > 0x0FFF {
                return Err(HalError::InvalidConfig);
            }
            let trise = ((freq_mhz * 300) / 1_000) + 1; // 300 ns max rise time
            Ok((freq_mhz, Self::CCR_FS | ccr, trise))
        }
    }
}

/// オープンドレイン AF ピン所有権を強制する STM32F4 I2C マスタドライバ。
pub struct F4I2c<
    const SCL_PORT: char,
    const SCL_NUM: u8,
    const SDA_PORT: char,
    const SDA_NUM: u8,
    const AF: u8,
> {
    regs: *mut I2cRegs,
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
> Send for F4I2c<SCL_PORT, SCL_NUM, SDA_PORT, SDA_NUM, AF>
{
}

impl<
    const SCL_PORT: char,
    const SCL_NUM: u8,
    const SDA_PORT: char,
    const SDA_NUM: u8,
    const AF: u8,
> F4I2c<SCL_PORT, SCL_NUM, SDA_PORT, SDA_NUM, AF>
{
    /// 指定レジスタベースで I2C マスタを初期化する。
    ///
    /// # Safety
    /// 各レジスタポインタは有効な `I2cRegs` / `GpioRegs` を指していること。
    #[allow(clippy::too_many_arguments)]
    pub unsafe fn new_at(
        i2c_regs: *mut I2cRegs,
        scl_gpio: *mut GpioRegs,
        sda_gpio: *mut GpioRegs,
        scl: Pin<SCL_PORT, SCL_NUM, AlternateOpenDrain<AF>>,
        sda: Pin<SDA_PORT, SDA_NUM, AlternateOpenDrain<AF>>,
        pclk1_hz: u32,
        bus_hz: u32,
        max_spins: u32,
    ) -> Result<Self, HalError> {
        let (cr2, ccr, trise) = I2cRegs::compute_timing(pclk1_hz, bus_hz)?;
        // SAFETY: 呼び出し元が各レジスタポインタを保証している。
        unsafe {
            configure_gpio_af_open_drain(scl_gpio, SCL_NUM, AF)?;
            configure_gpio_af_open_drain(sda_gpio, SDA_NUM, AF)?;

            core::ptr::write_volatile(&raw mut (*i2c_regs).cr1, I2cRegs::CR1_SWRST);
            core::ptr::write_volatile(&raw mut (*i2c_regs).cr1, 0);
            core::ptr::write_volatile(&raw mut (*i2c_regs).cr2, cr2);
            core::ptr::write_volatile(&raw mut (*i2c_regs).ccr, ccr);
            core::ptr::write_volatile(&raw mut (*i2c_regs).trise, trise);
            core::ptr::write_volatile(&raw mut (*i2c_regs).cr1, I2cRegs::CR1_PE);
        }

        Ok(Self {
            regs: i2c_regs,
            max_spins: if max_spins == 0 { 1 } else { max_spins },
            _scl: scl,
            _sda: sda,
        })
    }

    fn check_and_clear_errors(&mut self, sr1: u32) -> Result<(), HalError> {
        if (sr1 & (I2cRegs::SR1_AF | I2cRegs::SR1_ARLO | I2cRegs::SR1_BERR)) == 0 {
            return Ok(());
        }
        // SAFETY: エラーフラグを 0 書込クリアし、バス解放のため STOP を発行する。
        unsafe {
            core::ptr::write_volatile(
                &raw mut (*self.regs).sr1,
                sr1 & !(I2cRegs::SR1_AF | I2cRegs::SR1_ARLO | I2cRegs::SR1_BERR),
            );
            let cr1 = core::ptr::read_volatile(&raw const (*self.regs).cr1);
            core::ptr::write_volatile(&raw mut (*self.regs).cr1, cr1 | I2cRegs::CR1_STOP);
        }
        if (sr1 & I2cRegs::SR1_AF) != 0 {
            Err(HalError::Nack)
        } else if (sr1 & I2cRegs::SR1_ARLO) != 0 {
            Err(HalError::ArbitrationLoss)
        } else {
            Err(HalError::HardwareFault)
        }
    }

    fn wait_sr1_mask(&mut self, mask: u32) -> Result<u32, HalError> {
        let mut spins = 0u32;
        loop {
            // SAFETY: SR1 ステータスの読み取り。
            let sr1 = unsafe { core::ptr::read_volatile(&raw const (*self.regs).sr1) };
            self.check_and_clear_errors(sr1)?;
            if (sr1 & mask) != 0 {
                return Ok(sr1);
            }
            spins = spins.saturating_add(1);
            if spins >= self.max_spins {
                return Err(HalError::Timeout);
            }
        }
    }

    fn send_start_and_addr(&mut self, addr_7bit: u8, is_read: bool) -> Result<(), HalError> {
        if addr_7bit > 0x7F {
            return Err(HalError::InvalidConfig);
        }
        // SAFETY: START コンディション発行 -> SB 待機 -> スレーブアドレス送出 -> ADDR 待機。
        unsafe {
            let cr1 = core::ptr::read_volatile(&raw const (*self.regs).cr1);
            core::ptr::write_volatile(
                &raw mut (*self.regs).cr1,
                (cr1 & !I2cRegs::CR1_STOP) | I2cRegs::CR1_START | I2cRegs::CR1_ACK,
            );
        }
        let _ = self.wait_sr1_mask(I2cRegs::SR1_SB)?;
        let addr_byte = (addr_7bit << 1) | u8::from(is_read);
        unsafe {
            core::ptr::write_volatile(&raw mut (*self.regs).dr, addr_byte as u32);
        }
        let _ = self.wait_sr1_mask(I2cRegs::SR1_ADDR)?;
        Ok(())
    }

    fn write_inner(&mut self, addr_7bit: u8, bytes: &[u8], send_stop: bool) -> Result<(), HalError> {
        self.send_start_and_addr(addr_7bit, false)?;
        // RM0368 ADDR クリア手順: SR1 読取後に SR2 を読む
        unsafe {
            let _ = core::ptr::read_volatile(&raw const (*self.regs).sr2);
        }
        for &b in bytes {
            let _ = self.wait_sr1_mask(I2cRegs::SR1_TXE)?;
            unsafe {
                core::ptr::write_volatile(&raw mut (*self.regs).dr, b as u32);
            }
        }
        let _ = self.wait_sr1_mask(I2cRegs::SR1_BTF | I2cRegs::SR1_TXE)?;
        if send_stop {
            unsafe {
                let cr1 = core::ptr::read_volatile(&raw const (*self.regs).cr1);
                core::ptr::write_volatile(&raw mut (*self.regs).cr1, cr1 | I2cRegs::CR1_STOP);
            }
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
> I2cBus for F4I2c<SCL_PORT, SCL_NUM, SDA_PORT, SDA_NUM, AF>
{
    fn write(&mut self, addr_7bit: u8, bytes: &[u8]) -> Result<(), HalError> {
        self.write_inner(addr_7bit, bytes, true)
    }

    fn read(&mut self, addr_7bit: u8, buffer: &mut [u8]) -> Result<(), HalError> {
        self.send_start_and_addr(addr_7bit, true)?;
        let len = buffer.len();
        if len == 0 {
            unsafe {
                let _ = core::ptr::read_volatile(&raw const (*self.regs).sr2);
                let cr1 = core::ptr::read_volatile(&raw const (*self.regs).cr1);
                core::ptr::write_volatile(&raw mut (*self.regs).cr1, cr1 | I2cRegs::CR1_STOP);
            }
            return Ok(());
        }

        if len == 1 {
            // RM0368 1-byte 受信手順: ADDR クリア前に ACK=0 を設定し、クリア直後に STOP=1 を出す
            unsafe {
                let cr1 = core::ptr::read_volatile(&raw const (*self.regs).cr1) & !I2cRegs::CR1_ACK;
                core::ptr::write_volatile(&raw mut (*self.regs).cr1, cr1);
                let _ = core::ptr::read_volatile(&raw const (*self.regs).sr2);
                core::ptr::write_volatile(
                    &raw mut (*self.regs).cr1,
                    cr1 | I2cRegs::CR1_STOP,
                );
            }
            let _ = self.wait_sr1_mask(I2cRegs::SR1_RXNE)?;
            buffer[0] = unsafe { (core::ptr::read_volatile(&raw const (*self.regs).dr) & 0xFF) as u8 };
            return Ok(());
        }

        unsafe {
            let _ = core::ptr::read_volatile(&raw const (*self.regs).sr2);
        }
        for idx in 0..len {
            if idx + 1 == len {
                // 最終バイトの直前で ACK=0, STOP=1 をセット
                unsafe {
                    let cr1 =
                        (core::ptr::read_volatile(&raw const (*self.regs).cr1) & !I2cRegs::CR1_ACK)
                            | I2cRegs::CR1_STOP;
                    core::ptr::write_volatile(&raw mut (*self.regs).cr1, cr1);
                }
            }
            let _ = self.wait_sr1_mask(I2cRegs::SR1_RXNE)?;
            buffer[idx] =
                unsafe { (core::ptr::read_volatile(&raw const (*self.regs).dr) & 0xFF) as u8 };
        }
        Ok(())
    }

    fn write_read(
        &mut self,
        addr_7bit: u8,
        bytes: &[u8],
        buffer: &mut [u8],
    ) -> Result<(), HalError> {
        self.write_inner(addr_7bit, bytes, false)?;
        self.read(addr_7bit, buffer)
    }
}

/// IWDG（独立ハードウェアウォッチドッグ）レジスタマップ（RM0368 Section 17.4, `0x4000_3000`）。
#[repr(C)]
pub struct IwdgRegs {
    pub kr: u32,  // 0x00 Key register
    pub pr: u32,  // 0x04 Prescaler register
    pub rlr: u32, // 0x08 Reload register
    pub sr: u32,  // 0x0C Status register
}

pub struct F4Iwdg {
    regs: *mut IwdgRegs,
    timeout_ms: u32,
}

impl F4Iwdg {
    pub const BASE_ADDR: usize = 0x4000_3000;
    pub const LSI_APPROX_HZ: u32 = 32_000;
    const KEY_UNLOCK: u32 = 0x5555;
    const KEY_RELOAD: u32 = 0xAAAA;
    const KEY_START: u32 = 0xCCCC;

    /// LSI クロック周波数（標準 `32_000` Hz）と希望タイムアウト `target_ms` から
    /// 最適な `(prescaler_code [0..=6], reload_12bit [1..=4095], actual_timeout_ms)` を算出する。
    pub const fn compute_prescaler_and_reload(
        lsi_hz: u32,
        target_ms: u32,
    ) -> Result<(u8, u16, u32), HalError> {
        if lsi_hz == 0 || target_ms == 0 {
            return Err(HalError::InvalidConfig);
        }
        let mut code = 0u8;
        while code <= 6 {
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

    /// 目標タイムアウト（ミリ秒）を指定して IWDG を起動する。
    ///
    /// # Safety
    /// `regs` は有効な `IwdgRegs` を指していること。
    pub unsafe fn start_with_timeout_at(
        regs: *mut IwdgRegs,
        timeout_ms: u32,
    ) -> Result<Self, HalError> {
        let (pr, rlr, actual_ms) =
            Self::compute_prescaler_and_reload(Self::LSI_APPROX_HZ, timeout_ms)?;
        // SAFETY: 呼び出し元が有効なレジスタポインタを保証している。
        let mut wdt = unsafe { Self::start_at(regs, pr, rlr)? };
        wdt.timeout_ms = actual_ms;
        Ok(wdt)
    }

    /// IWDG（LSI 約 32 kHz 駆動）を指定プリスケーラコード (`0..=6`) と 12bit リロード値で起動する。
    ///
    /// # Safety
    /// `regs` は有効な `IwdgRegs` を指していること。
    pub unsafe fn start_at(
        regs: *mut IwdgRegs,
        prescaler_code: u8,
        reload_12bit: u16,
    ) -> Result<Self, HalError> {
        if prescaler_code > 6 || reload_12bit > 0x0FFF {
            return Err(HalError::InvalidConfig);
        }
        let div = 4u64 << prescaler_code;
        let approx_ms =
            ((((reload_12bit as u64) + 1) * div * 1_000) / (Self::LSI_APPROX_HZ as u64)) as u32;
        // SAFETY: 呼び出し元が有効なレジスタポインタを保証している。
        unsafe {
            core::ptr::write_volatile(&raw mut (*regs).kr, Self::KEY_UNLOCK);
            core::ptr::write_volatile(&raw mut (*regs).pr, prescaler_code as u32);
            core::ptr::write_volatile(&raw mut (*regs).rlr, reload_12bit as u32);
            core::ptr::write_volatile(&raw mut (*regs).kr, Self::KEY_RELOAD);
            core::ptr::write_volatile(&raw mut (*regs).kr, Self::KEY_START);
        }
        Ok(Self {
            regs,
            timeout_ms: approx_ms,
        })
    }

    /// ハードウェアウォッチドッグをフィード（カウンタリセット）する。
    #[inline]
    pub fn feed(&mut self) {
        // SAFETY: KR への 0xAAAA 書き込みは常に安全。
        unsafe {
            core::ptr::write_volatile(&raw mut (*self.regs).kr, Self::KEY_RELOAD);
        }
    }
}

impl HardwareWatchdog for F4Iwdg {
    #[inline]
    fn feed(&mut self) {
        F4Iwdg::feed(self);
    }

    #[inline]
    fn timeout_ms(&self) -> u32 {
        self.timeout_ms
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::mem::offset_of;

    #[test]
    fn rm0368_register_offsets_are_exact() {
        assert_eq!(offset_of!(RccRegs, ahb1enr), 0x30);
        assert_eq!(offset_of!(RccRegs, apb1enr), 0x40);
        assert_eq!(offset_of!(RccRegs, apb2enr), 0x44);

        assert_eq!(offset_of!(GpioRegs, moder), 0x00);
        assert_eq!(offset_of!(GpioRegs, pupdr), 0x0C);
        assert_eq!(offset_of!(GpioRegs, idr), 0x10);
        assert_eq!(offset_of!(GpioRegs, odr), 0x14);
        assert_eq!(offset_of!(GpioRegs, bsrr), 0x18);
        assert_eq!(offset_of!(GpioRegs, afrl), 0x20);
        assert_eq!(offset_of!(GpioRegs, afrh), 0x24);

        assert_eq!(offset_of!(UsartRegs, sr), 0x00);
        assert_eq!(offset_of!(UsartRegs, dr), 0x04);
        assert_eq!(offset_of!(UsartRegs, brr), 0x08);
        assert_eq!(offset_of!(UsartRegs, cr1), 0x0C);

        assert_eq!(offset_of!(SpiRegs, cr1), 0x00);
        assert_eq!(offset_of!(SpiRegs, sr), 0x08);
        assert_eq!(offset_of!(SpiRegs, dr), 0x0C);
        assert_eq!(offset_of!(SpiRegs, i2spr), 0x20);

        assert_eq!(offset_of!(I2cRegs, cr1), 0x00);
        assert_eq!(offset_of!(I2cRegs, dr), 0x10);
        assert_eq!(offset_of!(I2cRegs, sr1), 0x14);
        assert_eq!(offset_of!(I2cRegs, sr2), 0x18);
        assert_eq!(offset_of!(I2cRegs, ccr), 0x1C);
        assert_eq!(offset_of!(I2cRegs, trise), 0x20);
        assert_eq!(offset_of!(I2cRegs, fltr), 0x24);

        assert_eq!(offset_of!(IwdgRegs, kr), 0x00);
        assert_eq!(offset_of!(IwdgRegs, sr), 0x0C);
    }

    #[test]
    fn rcc_and_gpio_output_input_bit_operations() {
        let mut rcc: RccRegs = unsafe { core::mem::zeroed() };
        let mut gpioa: GpioRegs = unsafe { core::mem::zeroed() };
        let mut gpioc: GpioRegs = unsafe { core::mem::zeroed() };

        unsafe {
            RccRegs::enable_gpio_port(&raw mut rcc, 'A').unwrap();
            RccRegs::enable_gpio_port(&raw mut rcc, 'C').unwrap();
            RccRegs::enable_usart(&raw mut rcc, "USART2").unwrap();
        }
        assert_eq!(rcc.ahb1enr, (1 << 0) | (1 << 2));
        assert_eq!(rcc.apb1enr, 1 << 17);

        // PA5 (NUCLEO-F401RE User LED LD2)
        let pa5 = unsafe { Pin::<'A', 5>::summon() }.into_push_pull_output();
        let mut led = unsafe { F4GpioOutput::new_at(&raw mut gpioa, pa5, false).unwrap() };
        assert_eq!((gpioa.moder >> 10) & 0b11, 0b01); // PA5 Output mode
        assert_eq!(gpioa.bsrr, 1 << (5 + 16)); // Initial reset

        led.set_high().unwrap();
        assert_eq!(gpioa.bsrr, 1 << 5);

        // PC13 (NUCLEO-F401RE User Button B1, active-low)
        let pc13 = unsafe { Pin::<'C', 13>::summon() }.into_input();
        let btn = unsafe { F4GpioInput::new_at(&raw mut gpioc, pc13, PullMode::PullUp).unwrap() };
        assert_eq!((gpioc.pupdr >> 26) & 0b11, 0b01); // Pull-up
        unsafe {
            core::ptr::write_volatile(&raw mut gpioc.idr, 0); // Button pressed (Low)
        }
        assert!(btn.is_low().unwrap());
    }

    #[test]
    fn usart2_af7_brr_and_serial_tx_rx_timeout() {
        // 16 MHz / 115200 bps => BRR = 139 (0x8B)
        assert_eq!(UsartRegs::compute_brr(HSI_CLOCK_HZ, 115_200), Ok(0x008B));

        let mut gpioa: GpioRegs = unsafe { core::mem::zeroed() };
        let mut usart2: UsartRegs = unsafe { core::mem::zeroed() };

        let pa2 = unsafe { Pin::<'A', 2>::summon() }.into_alternate::<7>();
        let pa3 = unsafe { Pin::<'A', 3>::summon() }.into_alternate::<7>();

        let mut serial = unsafe {
            F4Usart::new_at(
                &raw mut usart2,
                &raw mut gpioa,
                &raw mut gpioa,
                pa2,
                pa3,
                HSI_CLOCK_HZ,
                115_200,
                10,
            )
            .unwrap()
        };

        // PA2, PA3 が AF7 (0x7) かつ MODER=0b10 (AF) に設定されていること
        assert_eq!((gpioa.afrl >> 8) & 0xF, 7);
        assert_eq!((gpioa.afrl >> 12) & 0xF, 7);
        assert_eq!((gpioa.moder >> 4) & 0b1111, 0b1010);
        assert_eq!(usart2.brr, 0x008B);
        assert_eq!(
            usart2.cr1,
            UsartRegs::CR1_UE | UsartRegs::CR1_TE | UsartRegs::CR1_RE
        );

        // TXE が 0 のままだと無限ハングせず HalError::Timeout で返る
        unsafe {
            core::ptr::write_volatile(&raw mut usart2.sr, 0);
        }
        assert_eq!(serial.write_bytes(b"A"), Err(HalError::Timeout));

        // TXE が立っていれば DR に書き込まれる
        unsafe {
            core::ptr::write_volatile(&raw mut usart2.sr, UsartRegs::SR_TXE);
        }
        serial.write_bytes(b"Z").unwrap();
        assert_eq!(usart2.dr, b'Z' as u32);

        // RXNE 受信確認
        unsafe {
            core::ptr::write_volatile(&raw mut usart2.sr, UsartRegs::SR_RXNE);
            core::ptr::write_volatile(&raw mut usart2.dr, b'!' as u32);
        }
        assert_eq!(serial.read_byte(), Ok(Some(b'!')));
    }

    #[test]
    fn f4_spi_i2c_iwdg_and_nonblocking_uart_operations() {
        let mut rcc: RccRegs = unsafe { core::mem::zeroed() };
        let mut gpioa: GpioRegs = unsafe { core::mem::zeroed() };
        let mut gpiob: GpioRegs = unsafe { core::mem::zeroed() };
        let mut spi1_regs: SpiRegs = unsafe { core::mem::zeroed() };
        let mut i2c1_regs: I2cRegs = unsafe { core::mem::zeroed() };
        let mut iwdg_regs: IwdgRegs = unsafe { core::mem::zeroed() };

        unsafe {
            RccRegs::enable_spi(&raw mut rcc, "SPI1").unwrap();
            RccRegs::enable_i2c(&raw mut rcc, "I2C1").unwrap();
        }
        assert_ne!(rcc.apb2enr & (1 << 12), 0);
        assert_ne!(rcc.apb1enr & (1 << 21), 0);

        // SPI1: PA5(SCK), PA6(MISO), PA7(MOSI) AF5, 16MHz -> <= 2MHz (div /8 => BR=2)
        let sck = unsafe { Pin::<'A', 5>::summon() }.into_alternate::<5>();
        let miso = unsafe { Pin::<'A', 6>::summon() }.into_alternate::<5>();
        let mosi = unsafe { Pin::<'A', 7>::summon() }.into_alternate::<5>();
        let mut spi = unsafe {
            F4Spi::new_at(
                &raw mut spi1_regs,
                &raw mut gpioa,
                &raw mut gpioa,
                &raw mut gpioa,
                sck,
                miso,
                mosi,
                SpiMode::Mode0,
                HSI_CLOCK_HZ,
                2_000_000,
                8,
            )
            .unwrap()
        };
        assert_eq!((spi1_regs.cr1 >> 3) & 0b111, 2);
        unsafe {
            core::ptr::write_volatile(&raw mut spi1_regs.sr, SpiRegs::SR_TXE | SpiRegs::SR_RXNE);
        }
        let mut rx_buf = [0u8; 1];
        spi.transfer(&mut rx_buf, &[0xA5]).unwrap();
        assert_eq!(spi1_regs.dr, 0xA5);
        assert_eq!(rx_buf[0], 0xA5);
        spi.flush().unwrap();

        // I2C1: PB8(SCL), PB9(SDA) Open-Drain AF4, 16MHz / 100kHz => CCR=80, TRISE=17
        let (cr2, ccr, trise) = I2cRegs::compute_timing(HSI_CLOCK_HZ, 100_000).unwrap();
        assert_eq!((cr2, ccr, trise), (16, 80, 17));
        let scl = unsafe { Pin::<'B', 8>::summon() }.into_alternate_open_drain::<4>();
        let sda = unsafe { Pin::<'B', 9>::summon() }.into_alternate_open_drain::<4>();
        let mut i2c = unsafe {
            F4I2c::new_at(
                &raw mut i2c1_regs,
                &raw mut gpiob,
                &raw mut gpiob,
                scl,
                sda,
                HSI_CLOCK_HZ,
                100_000,
                8,
            )
            .unwrap()
        };
        // PB8, PB9 の OTYPER が Open-Drain (1) になっていること！
        assert_eq!((gpiob.otyper >> 8) & 0b11, 0b11);
        // NACK (AF) 発生時は SR1.AF クリア + CR1.STOP 送出の上で Err(HalError::Nack) を返すこと
        i2c1_regs.sr1 = I2cRegs::SR1_AF;
        assert_eq!(i2c.write(0x48, &[0x00]), Err(HalError::Nack));
        assert_eq!(i2c1_regs.sr1 & I2cRegs::SR1_AF, 0);
        assert_ne!(i2c1_regs.cr1 & I2cRegs::CR1_STOP, 0);

        // IWDG: 500 ms タイムアウト構成 & HardwareWatchdog トレイト検証
        let mut wdt = unsafe { F4Iwdg::start_with_timeout_at(&raw mut iwdg_regs, 500).unwrap() };
        assert_eq!(wdt.timeout_ms(), 500);
        HardwareWatchdog::feed(&mut wdt);
        assert_eq!(iwdg_regs.kr, 0xAAAA);
    }
}
