#![no_std]
#![cfg_attr(
    all(target_arch = "avr", feature = "eeprom"),
    feature(asm_experimental_arch)
)]
//! `sunshow-avr-mega0`: Microchip megaAVR 0-series（ATmega4809 等・DS40002016）向けの
//! ゼロ外部依存レジスタレベル HAL ドライバ群。
//!
//! - **リセット (`RSTCTRL`)**：[`Mega0Reset`] による要因の取得・選択クリアとソフトウェアリセット要求
//! - **クロック＆省電力 (`CLKCTRL` / `SLPCTRL`)**：`CPU.CCP` 保護書き込みによる 20/16 MHz メインクロック設定・`Idle`/`Standby` スリープ構成
//! - **GPIO (`PORTA..PORTF`)**：型状態 [`Pin`] 所有権ムーブ＋`OUTSET`/`OUTCLR`/`OUTTGL` アトミック操作＋外部割り込み [`ExtiLineHw`]
//! - **タイマ (`TCB0..3` / `RTC`)**：システムティック周期タイマ [`Mega0TcbTick`] および低消費電力 [`TicklessClock`] 実装 [`Mega0RtcTickless`]
//! - **シリアル (`USART0..3`)**：同期 [`SerialPort`] および割り込み駆動ゼロスピン [`NonBlockingSerialHw`]
//! - **共有バス (`SPI0` / `TWI0`)**：[`SpiBus`] / [`I2cBus`] マスタ実装
//! - **ウォッチドッグ (`WDT`)**：[`HardwareWatchdog`]（`CCP` 保護有効化＋`wdr` フィード）
//! - **アナログ入力**（feature `adc`）：ADC0 の 10 bit 単発変換と内部基準電圧
//! - **内蔵 EEPROM**（feature `eeprom`）：NVMCTRL の 1 バイト更新、検証、逐次書き込み

#[cfg(test)]
extern crate std;

#[cfg(feature = "adc")]
pub mod adc;
#[cfg(any(feature = "adc", feature = "eeprom"))]
mod deadline;
#[cfg(feature = "eeprom")]
pub mod eeprom;
mod reset;

pub use reset::{Mega0Reset, ResetFlags};

use core::marker::PhantomData;
use core::ptr::{read_volatile, write_volatile};
use sunshow_arch::TicklessClock;
use sunshow_arch::avr::{watchdog_reset, write_ccp_protected};
use sunshow_hal::{
    DigitalInput, DigitalOutput, ExtiEdge, ExtiLineHw, GpioPull, HalError, HardwareWatchdog,
    I2cBus, Input, NonBlockingSerialHw, OutputPushPull, Pin, SerialPort, SpiBus, SpiMode,
};

// ============================================================================
// ATmega4809 ペリフェラルベースアドレス定義 (DS40002016 Table 7-1)
// ============================================================================

pub const RSTCTRL_BASE: usize = 0x0040;
pub const SLPCTRL_BASE: usize = 0x0050;
pub const CLKCTRL_BASE: usize = 0x0060;
pub const WDT_BASE: usize = 0x0100;
pub const RTC_BASE: usize = 0x0140;

pub const PORTA_BASE: usize = 0x0400;
pub const PORTB_BASE: usize = 0x0420;
pub const PORTC_BASE: usize = 0x0440;
pub const PORTD_BASE: usize = 0x0460;
pub const PORTE_BASE: usize = 0x0480;
pub const PORTF_BASE: usize = 0x04A0;

pub const PORTMUX_BASE: usize = 0x05E0;

pub const USART0_BASE: usize = 0x0800;
pub const USART1_BASE: usize = 0x0820;
pub const USART2_BASE: usize = 0x0840;
pub const USART3_BASE: usize = 0x0860;

pub const TWI0_BASE: usize = 0x08A0;
pub const SPI0_BASE: usize = 0x08C0;

pub const TCB0_BASE: usize = 0x0A80;
pub const TCB1_BASE: usize = 0x0A90;
pub const TCB2_BASE: usize = 0x0AA0;
pub const TCB3_BASE: usize = 0x0AB0;

/// ポート文字（`'A'..='F'`）から megaAVR 0-series の `PORTx` ベースアドレスを返す。
#[inline]
pub const fn port_base_addr(port: char) -> Option<usize> {
    match port {
        'A' => Some(PORTA_BASE),
        'B' => Some(PORTB_BASE),
        'C' => Some(PORTC_BASE),
        'D' => Some(PORTD_BASE),
        'E' => Some(PORTE_BASE),
        'F' => Some(PORTF_BASE),
        _ => None,
    }
}

// ============================================================================
// 1. CLKCTRL & SLPCTRL (メインクロック分周・スリープモード制御)
// ============================================================================

/// `CLKCTRL` レジスタマップ (`0x0060`)。
#[repr(C)]
pub struct ClkCtrlRegs {
    pub mclkctrla: u8,  // +0x00
    pub mclkctrlb: u8,  // +0x01
    pub mclklock: u8,   // +0x02
    pub mclkstatus: u8, // +0x03
}

/// メインクロックプリスケーラ設定（`CLKCTRL.MCLKCTRLB`）。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MainClockPrescaler {
    /// プリスケーラ無効（発振器フルスピード：20 MHz または 16 MHz）。
    Div1,
    Div2,
    Div4,
    Div6,
    Div8,
    Div16,
}

impl MainClockPrescaler {
    /// `MCLKCTRLB` へ書き込むレジスタ値（`PEN` + `PDIV[4:1]`）を返す。
    #[inline]
    pub const fn to_mclkctrlb(self) -> u8 {
        match self {
            Self::Div1 => 0x00,
            Self::Div2 => (0x00 << 1) | 0x01,
            Self::Div4 => (0x01 << 1) | 0x01,
            Self::Div6 => (0x08 << 1) | 0x01,
            Self::Div8 => (0x02 << 1) | 0x01,
            Self::Div16 => (0x03 << 1) | 0x01,
        }
    }
}

/// `CLKCTRL.MCLKCTRLB` を `CPU.CCP` 保護書き込みで設定する。
///
/// # Safety
/// `regs` が有効な `CLKCTRL` レジスタ領域を指していること。
pub unsafe fn configure_main_clock_at(regs: *mut ClkCtrlRegs, prescaler: MainClockPrescaler) {
    // SAFETY: 呼び出し元が有効な `CLKCTRL` ポインタを保証し、`write_ccp_protected` が 4 クロック制約を満たす。
    unsafe {
        write_ccp_protected(&raw mut (*regs).mclkctrlb, prescaler.to_mclkctrlb());
    }
}

/// 実機 ATmega4809 のメインクロックプリスケーラを設定する。
///
/// # Safety
/// ATmega4809 実機環境から初期化時に呼び出すこと。
#[inline]
pub unsafe fn configure_main_clock(prescaler: MainClockPrescaler) {
    // SAFETY: `CLKCTRL_BASE` は ATmega4809 固有の固定 MMIO アドレス。
    unsafe { configure_main_clock_at(CLKCTRL_BASE as *mut ClkCtrlRegs, prescaler) };
}

/// `SLPCTRL` レジスタマップ (`0x0050`)。
#[repr(C)]
pub struct SlpCtrlRegs {
    pub ctrla: u8, // +0x00: SMODE[2:1] | SEN[0]
}

/// ATmega4809 スリープモード。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum SleepMode {
    /// Idle モード（全ペリフェラル・TCB・USART 稼働のまま CPU コアのみ停止）。
    Idle = 0x00 << 1,
    /// Standby モード（`RUNSTDBY=1` の RTC / ペリフェラルのみ稼働）。
    Standby = 0x01 << 1,
    /// Power-Down モード（最小消費電力・PIT/外部ピン起床）。
    PowerDown = 0x02 << 1,
}

/// `SLPCTRL.CTRLA` にスリープモードと `SEN`（Sleep Enable）を設定する。
///
/// # Safety
/// `regs` が有効な `SLPCTRL` レジスタ領域を指していること。
#[inline]
pub unsafe fn configure_sleep_mode_at(regs: *mut SlpCtrlRegs, mode: SleepMode, enable: bool) {
    let val = (mode as u8) | if enable { 0x01 } else { 0x00 };
    // SAFETY: 呼び出し元が有効な `SLPCTRL` ポインタを保証している。
    unsafe {
        write_volatile(&raw mut (*regs).ctrla, val);
    }
}

/// 実機 ATmega4809 の `SLPCTRL.CTRLA` を設定する。
///
/// # Safety
/// ATmega4809 実機環境から呼び出すこと。
#[inline]
pub unsafe fn configure_sleep_mode(mode: SleepMode, enable: bool) {
    // SAFETY: `SLPCTRL_BASE` は ATmega4809 固有の固定 MMIO アドレス。
    unsafe { configure_sleep_mode_at(SLPCTRL_BASE as *mut SlpCtrlRegs, mode, enable) };
}

// ============================================================================
// 2. PORTMUX (USART / SPI / TWI ピンルート切替)
// ============================================================================

/// `PORTMUX` レジスタマップ (`0x05E0`)。
#[repr(C)]
pub struct PortMuxRegs {
    pub evsysroutea: u8,  // +0x00
    pub cclroutea: u8,    // +0x01
    pub usartroutea: u8,  // +0x02
    pub twispiroutea: u8, // +0x03
    pub tcaroutea: u8,    // +0x04
    pub tcbroutea: u8,    // +0x05
}

/// `PORTMUX.USARTROUTEA` で指定 USART (`0..=3`) のピンルート（`0=DEFAULT`, `1=ALT1`, `3=NONE`）を設定する。
///
/// # Safety
/// `regs` が有効な `PORTMUX` レジスタ領域を指していること。
pub unsafe fn set_usart_route_at(
    regs: *mut PortMuxRegs,
    usart_idx: u8,
    route_bits: u8,
) -> Result<(), HalError> {
    if usart_idx > 3 || route_bits > 3 {
        return Err(HalError::InvalidConfig);
    }
    let shift = usart_idx * 2;
    let mask = 0x03u8 << shift;
    // SAFETY: 呼び出し元が有効な `PORTMUX` ポインタを保証している。
    unsafe {
        let cur = read_volatile(&raw const (*regs).usartroutea);
        let next = (cur & !mask) | ((route_bits & 0x03) << shift);
        write_volatile(&raw mut (*regs).usartroutea, next);
    }
    Ok(())
}

// ============================================================================
// 3. PORTA..PORTF (型安全 GPIO & 外部割り込み ExtiLineHw)
// ============================================================================

/// `PORTx` レジスタマップ (`0x0400 + 0x20 * idx`)。
#[repr(C)]
pub struct PortRegs {
    pub dir: u8,           // +0x00
    pub dirset: u8,        // +0x01
    pub dirclr: u8,        // +0x02
    pub dirtgl: u8,        // +0x03
    pub out: u8,           // +0x04
    pub outset: u8,        // +0x05
    pub outclr: u8,        // +0x06
    pub outtgl: u8,        // +0x07
    pub input: u8,         // +0x08 (IN)
    pub intflags: u8,      // +0x09 (Write-1-to-Clear)
    pub portctrl: u8,      // +0x0A
    _reserved: [u8; 5],    // +0x0B..+0x0F
    pub pinctrl: [u8; 8],  // +0x10..+0x17 (PIN0CTRL..PIN7CTRL)
}

impl PortRegs {
    /// テスト・模擬 MMIO 用に全フィールドをゼロ初期化した `PortRegs` を返す。
    pub const fn zeroed() -> Self {
        Self {
            dir: 0,
            dirset: 0,
            dirclr: 0,
            dirtgl: 0,
            out: 0,
            outset: 0,
            outclr: 0,
            outtgl: 0,
            input: 0,
            intflags: 0,
            portctrl: 0,
            _reserved: [0; 5],
            pinctrl: [0; 8],
        }
    }
}

const PINCTRL_PULLUPEN: u8 = 1 << 3;
const PINCTRL_ISC_MASK: u8 = 0x07;
const PINCTRL_ISC_INTDISABLE: u8 = 0x00;
const PINCTRL_ISC_BOTHEDGES: u8 = 0x01;
const PINCTRL_ISC_RISING: u8 = 0x02;
const PINCTRL_ISC_FALLING: u8 = 0x03;

/// 所有権ムーブによりピン二重使用を防止する ATmega4809 プッシュプルデジタル出力ドライバ。
pub struct Mega0GpioOutput<const PORT: char, const NUM: u8> {
    regs: *mut PortRegs,
    _pin: PhantomData<Pin<PORT, NUM, OutputPushPull>>,
}

// SAFETY: 各ピンは `Pin<PORT, NUM>` の単一所有権により他インスタンスと共有されず、
// `OUTSET`/`OUTCLR`/`OUTTGL`・`DIRSET` のアトミックレジスタのみを操作する。
unsafe impl<const PORT: char, const NUM: u8> Send for Mega0GpioOutput<PORT, NUM> {}

impl<const PORT: char, const NUM: u8> Mega0GpioOutput<PORT, NUM> {
    /// 実機 MMIO レジスタ上にデジタル出力を構成する。
    ///
    /// # Safety
    /// ATmega4809 実機上で `PORT` (`'A'..='F'`)・`NUM` (`0..=7`) が有効であること。
    pub unsafe fn new(
        pin: Pin<PORT, NUM, OutputPushPull>,
        initial_high: bool,
    ) -> Result<Self, HalError> {
        let Some(base) = port_base_addr(PORT) else {
            return Err(HalError::InvalidConfig);
        };
        // SAFETY: `base` は `PORT` に対応する固定 MMIO アドレス。
        unsafe { Self::from_raw_regs(pin, base as *mut PortRegs, initial_high) }
    }

    /// 任意の `PortRegs` バッファ（実機 MMIO またはホスト単体テスト用メモリ）へ結線する。
    ///
    /// # Safety
    /// `regs` が有効な `PortRegs` を指していること。
    pub unsafe fn from_raw_regs(
        _pin: Pin<PORT, NUM, OutputPushPull>,
        regs: *mut PortRegs,
        initial_high: bool,
    ) -> Result<Self, HalError> {
        if NUM > 7 || regs.is_null() {
            return Err(HalError::InvalidConfig);
        }
        let bit = 1u8 << NUM;
        // SAFETY: 出力方向設定前に初期出力レベルを確定してグリッチを防ぐ。
        unsafe {
            if initial_high {
                write_volatile(&raw mut (*regs).outset, bit);
            } else {
                write_volatile(&raw mut (*regs).outclr, bit);
            }
            write_volatile(&raw mut (*regs).dirset, bit);
        }
        Ok(Self {
            regs,
            _pin: PhantomData,
        })
    }
}

impl<const PORT: char, const NUM: u8> DigitalOutput for Mega0GpioOutput<PORT, NUM> {
    #[inline]
    fn set_high(&mut self) -> Result<(), HalError> {
        // SAFETY: `OUTSET` は 1 命令アトミックに当該ビットのみをセットする。
        unsafe { write_volatile(&raw mut (*self.regs).outset, 1u8 << NUM) };
        Ok(())
    }

    #[inline]
    fn set_low(&mut self) -> Result<(), HalError> {
        // SAFETY: `OUTCLR` は 1 命令アトミックに当該ビットのみをクリアする。
        unsafe { write_volatile(&raw mut (*self.regs).outclr, 1u8 << NUM) };
        Ok(())
    }

    #[inline]
    fn toggle(&mut self) -> Result<(), HalError> {
        // SAFETY: `OUTTGL` は 1 命令アトミックに当該ビットのみを反転する。
        unsafe { write_volatile(&raw mut (*self.regs).outtgl, 1u8 << NUM) };
        Ok(())
    }
}

/// 所有権ムーブによりピン二重使用を防止する ATmega4809 デジタル入力＋外部割り込みドライバ。
pub struct Mega0GpioInput<const PORT: char, const NUM: u8> {
    regs: *mut PortRegs,
    configured_edge: Option<ExtiEdge>,
    _pin: PhantomData<Pin<PORT, NUM, Input>>,
}

// SAFETY: `Pin<PORT, NUM, Input>` の単一所有権により排他性が保証される。
unsafe impl<const PORT: char, const NUM: u8> Send for Mega0GpioInput<PORT, NUM> {}

impl<const PORT: char, const NUM: u8> Mega0GpioInput<PORT, NUM> {
    /// 実機 MMIO レジスタ上にデジタル入力（プル設定含む）を構成する。
    /// ATmega4809 は内蔵プルダウン非搭載のため `GpioPull::PullDown` は `Err(HalError::InvalidConfig)` を返す。
    ///
    /// # Safety
    /// ATmega4809 実機上で `PORT`・`NUM` が有効であること。
    pub unsafe fn new(pin: Pin<PORT, NUM, Input>, pull: GpioPull) -> Result<Self, HalError> {
        let Some(base) = port_base_addr(PORT) else {
            return Err(HalError::InvalidConfig);
        };
        // SAFETY: `base` は `PORT` に対応する固定 MMIO アドレス。
        unsafe { Self::from_raw_regs(pin, base as *mut PortRegs, pull) }
    }

    /// 任意の `PortRegs` バッファ（実機 MMIO またはホストテスト用）へ結線する。
    ///
    /// # Safety
    /// `regs` が有効な `PortRegs` を指していること。
    pub unsafe fn from_raw_regs(
        _pin: Pin<PORT, NUM, Input>,
        regs: *mut PortRegs,
        pull: GpioPull,
    ) -> Result<Self, HalError> {
        if NUM > 7 || regs.is_null() {
            return Err(HalError::InvalidConfig);
        }
        let pull_bit = match pull {
            GpioPull::None => 0u8,
            GpioPull::PullUp => PINCTRL_PULLUPEN,
            GpioPull::PullDown => return Err(HalError::InvalidConfig),
        };
        let bit = 1u8 << NUM;
        // SAFETY: `DIRCLR` で入力方向へ遷移し、`PINnCTRL` のプルアップビットを更新する。
        unsafe {
            write_volatile(&raw mut (*regs).dirclr, bit);
            let pinctrl_ptr = &raw mut (*regs).pinctrl[NUM as usize];
            let cur = read_volatile(pinctrl_ptr);
            write_volatile(pinctrl_ptr, (cur & !PINCTRL_PULLUPEN) | pull_bit);
        }
        Ok(Self {
            regs,
            configured_edge: None,
            _pin: PhantomData,
        })
    }
}

impl<const PORT: char, const NUM: u8> DigitalInput for Mega0GpioInput<PORT, NUM> {
    #[inline]
    fn is_high(&self) -> Result<bool, HalError> {
        // SAFETY: `IN` レジスタから現在レベルを volatile 読み取りする。
        let v = unsafe { read_volatile(&raw const (*self.regs).input) };
        Ok((v & (1u8 << NUM)) != 0)
    }
}

impl<const PORT: char, const NUM: u8> ExtiLineHw for Mega0GpioInput<PORT, NUM> {
    fn enable_edge(&mut self, edge: ExtiEdge) -> Result<(), HalError> {
        let isc = match edge {
            ExtiEdge::Rising => PINCTRL_ISC_RISING,
            ExtiEdge::Falling => PINCTRL_ISC_FALLING,
            ExtiEdge::Both => PINCTRL_ISC_BOTHEDGES,
        };
        // SAFETY: 既存フラグを W1C クリアしてから `PINnCTRL.ISC` にトリガエッジを設定する。
        unsafe {
            write_volatile(&raw mut (*self.regs).intflags, 1u8 << NUM);
            let pinctrl_ptr = &raw mut (*self.regs).pinctrl[NUM as usize];
            let cur = read_volatile(pinctrl_ptr);
            write_volatile(pinctrl_ptr, (cur & !PINCTRL_ISC_MASK) | isc);
        }
        self.configured_edge = Some(edge);
        Ok(())
    }

    fn disable_exti(&mut self) {
        // SAFETY: `PINnCTRL.ISC` を `INTDISABLE` に戻す。
        unsafe {
            let pinctrl_ptr = &raw mut (*self.regs).pinctrl[NUM as usize];
            let cur = read_volatile(pinctrl_ptr);
            write_volatile(
                pinctrl_ptr,
                (cur & !PINCTRL_ISC_MASK) | PINCTRL_ISC_INTDISABLE,
            );
        }
        self.configured_edge = None;
    }

    fn check_and_clear_pending(&mut self) -> (bool, bool) {
        let mask = 1u8 << NUM;
        // SAFETY: `INTFLAGS` の該当ビットを確認し、立っていれば Write-1-to-Clear で消去する。
        let fired = unsafe {
            let flags = read_volatile(&raw const (*self.regs).intflags);
            if (flags & mask) != 0 {
                write_volatile(&raw mut (*self.regs).intflags, mask);
                true
            } else {
                false
            }
        };
        if !fired {
            return (false, false);
        }
        match self.configured_edge {
            Some(ExtiEdge::Rising) => (true, false),
            Some(ExtiEdge::Falling) => (false, true),
            Some(ExtiEdge::Both) => {
                // 両エッジ検知時は現在ピンレベルで立ち上がり／立ち下がりを判別
                if self.is_high().unwrap_or(false) {
                    (true, false)
                } else {
                    (false, true)
                }
            }
            None => (false, false),
        }
    }
}

// ============================================================================
// 4. TCB0..3 (システムティック周期タイマ) & RTC (TicklessClock 省電力タイマ)
// ============================================================================

/// `TCBn`（16-bit Type B タイマ）レジスタマップ (`0x0A80 + 0x10 * idx`)。
#[repr(C)]
pub struct TcbRegs {
    pub ctrla: u8,    // +0x00 (ENABLE=bit0, CLKSEL[2:1])
    pub ctrlb: u8,    // +0x01 (CNTMODE[2:0]=0x0 Periodic Interrupt)
    _res0: [u8; 2],   // +0x02..+0x03
    pub evctrl: u8,   // +0x04
    pub intctrl: u8,  // +0x05 (CAPT=bit0)
    pub intflags: u8, // +0x06 (CAPT=bit0, W1C)
    pub status: u8,   // +0x07
    pub dbgctrl: u8,  // +0x08
    pub temp: u8,     // +0x09
    pub cnt: u16,     // +0x0A
    pub ccmp: u16,    // +0x0C
}

/// ATmega4809 `TCB0..3` を用いた周期ティックタイマ（1 kHz 等）。
pub struct Mega0TcbTick {
    regs: *mut TcbRegs,
}

impl Mega0TcbTick {
    /// 周期割り込みモードの `INTCTRL.CAPT` / `INTFLAGS.CAPT`。
    pub const INT_CAPT: u8 = 1 << 0;

    /// 指定クロック周波数 `f_clk_per_hz` と目標ティック周波数 `tick_hz` から
    /// `(clkdiv2: bool, ccmp: u16)` を算出する（16-bit カウンタに収まらなければ `InvalidConfig`）。
    pub const fn compute_periodic_config(
        f_clk_per_hz: u32,
        tick_hz: u32,
    ) -> Result<(bool, u16), HalError> {
        if f_clk_per_hz == 0 || tick_hz == 0 {
            return Err(HalError::InvalidConfig);
        }
        let ticks_div1 = f_clk_per_hz / tick_hz;
        if ticks_div1 >= 2 && ticks_div1 <= 65_536 {
            return Ok((false, (ticks_div1 - 1) as u16));
        }
        let ticks_div2 = (f_clk_per_hz / 2) / tick_hz;
        if ticks_div2 >= 2 && ticks_div2 <= 65_536 {
            return Ok((true, (ticks_div2 - 1) as u16));
        }
        Err(HalError::InvalidConfig)
    }

    /// `TCBn` を周期割り込みモードで初期化する。
    ///
    /// # Safety
    /// `regs` が有効な `TcbRegs` を指していること。
    pub unsafe fn init_at(
        regs: *mut TcbRegs,
        f_clk_per_hz: u32,
        tick_hz: u32,
    ) -> Result<Self, HalError> {
        if regs.is_null() {
            return Err(HalError::InvalidConfig);
        }
        let (use_div2, ccmp) = Self::compute_periodic_config(f_clk_per_hz, tick_hz)?;
        let ctrla = 0x01u8 | if use_div2 { 0x01u8 << 1 } else { 0x00 };
        // SAFETY: タイマ停止状態で `CCMP`/`CNT`/`CTRLB`/`INTCTRL` を設定してから有効化する。
        unsafe {
            write_volatile(&raw mut (*regs).ctrla, 0);
            write_volatile(&raw mut (*regs).ctrlb, 0x00); // Periodic Interrupt mode
            write_volatile(&raw mut (*regs).cnt, 0);
            write_volatile(&raw mut (*regs).ccmp, ccmp);
            Self::clear_interrupt_flag_at(regs);
            write_volatile(&raw mut (*regs).intctrl, Self::INT_CAPT);
            write_volatile(&raw mut (*regs).ctrla, ctrla);
        }
        Ok(Self { regs })
    }

    /// TCB 周期割り込み ISR の先頭で呼び出し、`INTFLAGS.CAPT` をクリアする。
    #[inline]
    pub fn clear_interrupt_flag(&mut self) {
        // SAFETY: init_at で取得したタイマを使用する。
        unsafe { Self::clear_interrupt_flag_at(self.regs) };
    }

    /// タイマの所有者を直接参照できない ISR で `INTFLAGS.CAPT` をクリアする。
    ///
    /// # Safety
    /// `regs` は有効な `TcbRegs` を指し、対象タイマの割り込み処理を直列化すること。
    #[inline]
    pub unsafe fn clear_interrupt_flag_at(regs: *mut TcbRegs) {
        // SAFETY: INTFLAGS は W1C。CAPT のマスクのみを書き込む。
        unsafe { write_volatile(&raw mut (*regs).intflags, Self::INT_CAPT) };
    }
}

/// `RTC`（Real-Time Counter）レジスタマップ (`0x0140`)。
#[repr(C)]
pub struct RtcRegs {
    pub ctrla: u8,       // +0x00 (RTCEN=bit0, PRESCALER[6:3], RUNSTDBY=bit7)
    pub status: u8,      // +0x01 (CTRLABUSY=0, CNTBUSY=1, PERBUSY=2, CMPBUSY=3)
    pub intctrl: u8,     // +0x02 (OVF=bit0, CMP=bit1)
    pub intflags: u8,    // +0x03 (OVF=bit0, CMP=bit1, W1C)
    pub temp: u8,        // +0x04
    pub dbgctrl: u8,     // +0x05
    _res0: u8,           // +0x06
    pub clksel: u8,      // +0x07 (0=INT32K, 1=INT1K)
    pub cnt: u16,        // +0x08
    pub per: u16,        // +0x0A
    pub cmp: u16,        // +0x0C
    _res1: [u8; 2],      // +0x0E..+0x0F
    pub pitctrla: u8,    // +0x10
    pub pitstatus: u8,   // +0x11
    pub pitintctrl: u8,  // +0x12
    pub pitintflags: u8, // +0x13
}

impl RtcRegs {
    /// テスト・模擬 MMIO 用に全フィールドをゼロ初期化した `RtcRegs` を返す。
    pub const fn zeroed() -> Self {
        Self {
            ctrla: 0,
            status: 0,
            intctrl: 0,
            intflags: 0,
            temp: 0,
            dbgctrl: 0,
            _res0: 0,
            clksel: 0,
            cnt: 0,
            per: 0,
            cmp: 0,
            _res1: [0; 2],
            pitctrla: 0,
            pitstatus: 0,
            pitintctrl: 0,
            pitintflags: 0,
        }
    }
}

/// ATmega4809 `RTC`（16-bit フリーラン `CNT` ＋ `CMP` 比較一致割り込み）を用いた
/// 低消費電力 [`TicklessClock`] 実装（`Idle` / `Standby` スリープ対応）。
pub struct Mega0RtcTickless {
    regs: *mut RtcRegs,
    armed_start_cnt: u16,
    armed_target_ticks: u16,
}

impl Mega0RtcTickless {
    pub const INT_CMP: u8 = 1 << 1;
    pub const CLKSEL_INT1K: u8 = 0x01;
    pub const CTRLA_ENABLE_RUNSTDBY: u8 = 0x81; // RUNSTDBY=1 | RTCEN=1 (DIV1 -> 1024Hz ≈ 1 tick/ms)
    const MAX_SUPPRESS_TICKS: u16 = 30_000;

    /// `RTC` を `INT1K`（約 1.024 kHz、1 カウント ≒ 1 ms）フリーラン比較モードで初期化する。
    ///
    /// # Safety
    /// `regs` が有効な `RtcRegs` を指していること。
    pub unsafe fn init_int1k_at(regs: *mut RtcRegs) -> Result<Self, HalError> {
        if regs.is_null() {
            return Err(HalError::InvalidConfig);
        }
        // SAFETY: 同期ビット待ち（ホスト模擬メモリでは即 0）のうえでフリーラン `PER=0xFFFF` を構成。
        unsafe {
            write_volatile(&raw mut (*regs).ctrla, 0);
            write_volatile(&raw mut (*regs).clksel, Self::CLKSEL_INT1K);
            write_volatile(&raw mut (*regs).per, u16::MAX);
            write_volatile(&raw mut (*regs).cnt, 0);
            write_volatile(&raw mut (*regs).cmp, 1);
            write_volatile(&raw mut (*regs).intflags, Self::INT_CMP);
            write_volatile(&raw mut (*regs).intctrl, Self::INT_CMP);
            write_volatile(&raw mut (*regs).ctrla, Self::CTRLA_ENABLE_RUNSTDBY);
        }
        Ok(Self {
            regs,
            armed_start_cnt: 0,
            armed_target_ticks: 0,
        })
    }

    #[inline]
    fn wait_cmp_sync(&self) {
        // SAFETY: `STATUS.CMPBUSY` (bit 3) が落ちるまで待機（ホストテスト時は初期値 0 で即通過）。
        unsafe {
            while (read_volatile(&raw const (*self.regs).status) & (1 << 3)) != 0 {
                core::hint::spin_loop();
            }
        }
    }
}

impl TicklessClock for Mega0RtcTickless {
    #[inline]
    fn max_suppress_ticks(&self) -> u64 {
        Self::MAX_SUPPRESS_TICKS as u64
    }

    fn arm_suppress_ticks(&mut self, requested_ticks: u64) -> u64 {
        if requested_ticks < 2 {
            self.armed_target_ticks = 0;
            return 0;
        }
        let target = if requested_ticks > (Self::MAX_SUPPRESS_TICKS as u64) {
            Self::MAX_SUPPRESS_TICKS
        } else {
            requested_ticks as u16
        };

        self.wait_cmp_sync();
        // SAFETY: 現在 `CNT` から `target` カウント先へ `CMP` を再設定し、`CMP` 割り込みを有効化。
        unsafe {
            let now_cnt = read_volatile(&raw const (*self.regs).cnt);
            let next_cmp = now_cnt.wrapping_add(target);
            write_volatile(&raw mut (*self.regs).intflags, Self::INT_CMP);
            write_volatile(&raw mut (*self.regs).cmp, next_cmp);
            write_volatile(&raw mut (*self.regs).intctrl, Self::INT_CMP);
            self.armed_start_cnt = now_cnt;
        }
        self.armed_target_ticks = target;
        target as u64
    }

    fn complete_sleep_and_restore(&mut self) -> u64 {
        let target = self.armed_target_ticks;
        if target == 0 {
            return 0;
        }
        self.armed_target_ticks = 0;

        self.wait_cmp_sync();
        // SAFETY: スリープ前後での 16-bit ラップアラウンド差分から実経過ティックを算出し、1-tick 比較へ戻す。
        unsafe {
            let now_cnt = read_volatile(&raw const (*self.regs).cnt);
            let raw_elapsed = now_cnt.wrapping_sub(self.armed_start_cnt);
            let elapsed = if raw_elapsed > target {
                target
            } else {
                raw_elapsed
            };
            write_volatile(&raw mut (*self.regs).intflags, Self::INT_CMP);
            write_volatile(&raw mut (*self.regs).cmp, now_cnt.wrapping_add(1));
            elapsed as u64
        }
    }
}

// ============================================================================
// 5. USART0..3 (同期 SerialPort & 割り込み駆動 NonBlockingSerialHw)
// ============================================================================

/// `USARTn` レジスタマップ (`0x0800 + 0x20 * idx`)。
#[repr(C)]
pub struct UsartRegs {
    pub rxdatal: u8, // +0x00
    pub rxdatah: u8, // +0x01 (BUFOVF=bit6, FERR=bit2, PERR=bit1)
    pub txdatal: u8, // +0x02
    pub txdatah: u8, // +0x03
    pub status: u8,  // +0x04 (RXCIF=bit7, TXCIF=bit6, DREIF=bit5)
    pub ctrla: u8,   // +0x05 (RXCIE=bit7, TXCIE=bit6, DREIE=bit5)
    pub ctrlb: u8,   // +0x06 (RXEN=bit7, TXEN=bit6)
    pub ctrlc: u8,   // +0x07 (CHSIZE=0x03 -> 8N1)
    pub baud: u16,   // +0x08
}

const USART_STATUS_RXCIF: u8 = 1 << 7;
const USART_STATUS_TXCIF: u8 = 1 << 6;
const USART_STATUS_DREIF: u8 = 1 << 5;
const USART_CTRLA_RXCIE: u8 = 1 << 7;
const USART_CTRLA_DREIE: u8 = 1 << 5;
const USART_CTRLB_RXEN: u8 = 1 << 7;
const USART_CTRLB_TXEN: u8 = 1 << 6;
const USART_CTRLC_8N1: u8 = 0x03;
const USART_RXDATAH_BUFOVF: u8 = 1 << 6;
const USART_RXDATAH_FERR: u8 = 1 << 2;
const USART_RXDATAH_PERR: u8 = 1 << 1;

/// ATmega4809 `USART0..3` ドライバ（`SerialPort` および `NonBlockingSerialHw` 両対応）。
pub struct Mega0Usart {
    regs: *mut UsartRegs,
}

// SAFETY: ペリフェラル実体ごとに単一所有して利用する。
unsafe impl Send for Mega0Usart {}

impl Mega0Usart {
    /// データシート式 `BAUD = (64 * f_clk_per) / (16 * baud) = (4 * f_clk_per) / baud` を算出する。
    /// ハードウェア仕様の下限（`>= 64`）および 16-bit 上限を検査する。
    pub const fn compute_baud_reg(f_clk_per_hz: u32, baudrate: u32) -> Result<u16, HalError> {
        if f_clk_per_hz == 0 || baudrate == 0 {
            return Err(HalError::InvalidConfig);
        }
        // 丸め付き (4 * f_clk_per + baud/2) / baud を u64 でオーバーフローなく算出
        let num = (f_clk_per_hz as u64) * 4 + (baudrate as u64) / 2;
        let baud_val = num / (baudrate as u64);
        if baud_val < 64 || baud_val > (u16::MAX as u64) {
            return Err(HalError::InvalidConfig);
        }
        Ok(baud_val as u16)
    }

    /// 指定した `UsartRegs` を 8N1・指定ボーレートで初期化する。
    ///
    /// # Safety
    /// `regs` が有効な `UsartRegs` を指していること。
    pub unsafe fn init_at(
        regs: *mut UsartRegs,
        f_clk_per_hz: u32,
        baudrate: u32,
    ) -> Result<Self, HalError> {
        if regs.is_null() {
            return Err(HalError::InvalidConfig);
        }
        let baud_reg = Self::compute_baud_reg(f_clk_per_hz, baudrate)?;
        // SAFETY: 送受信を無効化してからボーレート・8N1 を設定し、TX/RX を有効化する。
        unsafe {
            write_volatile(&raw mut (*regs).ctrlb, 0);
            write_volatile(&raw mut (*regs).ctrla, 0);
            write_volatile(&raw mut (*regs).baud, baud_reg);
            write_volatile(&raw mut (*regs).ctrlc, USART_CTRLC_8N1);
            write_volatile(&raw mut (*regs).ctrlb, USART_CTRLB_RXEN | USART_CTRLB_TXEN);
        }
        Ok(Self { regs })
    }
}

impl NonBlockingSerialHw for Mega0Usart {
    fn try_read_byte(&mut self) -> Result<Option<u8>, HalError> {
        // SAFETY: `STATUS.RXCIF` 確認後、データシート規定どおり `RXDATAH` を先に読んでから `RXDATAL` を読む。
        unsafe {
            let status = read_volatile(&raw const (*self.regs).status);
            if (status & USART_STATUS_RXCIF) == 0 {
                return Ok(None);
            }
            let rxh = read_volatile(&raw const (*self.regs).rxdatah);
            let rxl = read_volatile(&raw const (*self.regs).rxdatal);
            if (rxh & USART_RXDATAH_BUFOVF) != 0 {
                return Err(HalError::Overrun);
            }
            if (rxh & USART_RXDATAH_FERR) != 0 {
                return Err(HalError::Framing);
            }
            if (rxh & USART_RXDATAH_PERR) != 0 {
                return Err(HalError::Parity);
            }
            Ok(Some(rxl))
        }
    }

    fn try_write_byte(&mut self, byte: u8) -> Result<bool, HalError> {
        // SAFETY: `STATUS.DREIF` が立っていれば空きあり、`TXDATAL` へ 1 バイト書き込む。
        unsafe {
            let status = read_volatile(&raw const (*self.regs).status);
            if (status & USART_STATUS_DREIF) == 0 {
                return Ok(false);
            }
            write_volatile(&raw mut (*self.regs).txdatal, byte);
            Ok(true)
        }
    }

    fn is_tx_complete(&self) -> bool {
        // SAFETY: `STATUS.TXCIF` を読み取る。
        let status = unsafe { read_volatile(&raw const (*self.regs).status) };
        (status & USART_STATUS_TXCIF) != 0
    }

    fn set_rx_interrupt(&mut self, enabled: bool) {
        // SAFETY: `CTRLA.RXCIE` ビットのみを更新する。
        unsafe {
            let cur = read_volatile(&raw const (*self.regs).ctrla);
            let next = if enabled {
                cur | USART_CTRLA_RXCIE
            } else {
                cur & !USART_CTRLA_RXCIE
            };
            write_volatile(&raw mut (*self.regs).ctrla, next);
        }
    }

    fn set_tx_empty_interrupt(&mut self, enabled: bool) {
        // SAFETY: `CTRLA.DREIE` ビットのみを更新する。
        unsafe {
            let cur = read_volatile(&raw const (*self.regs).ctrla);
            let next = if enabled {
                cur | USART_CTRLA_DREIE
            } else {
                cur & !USART_CTRLA_DREIE
            };
            write_volatile(&raw mut (*self.regs).ctrla, next);
        }
    }
}

impl SerialPort for Mega0Usart {
    fn write_bytes(&mut self, bytes: &[u8]) -> Result<(), HalError> {
        for &b in bytes {
            let mut spin: u32 = 0;
            while !self.try_write_byte(b)? {
                spin += 1;
                if spin > 100_000 {
                    return Err(HalError::Timeout);
                }
                core::hint::spin_loop();
            }
        }
        Ok(())
    }

    fn read_byte(&mut self) -> Result<Option<u8>, HalError> {
        self.try_read_byte()
    }
}

// ============================================================================
// 6. SPI0 (同期 SpiBus マスタドライバ)
// ============================================================================

/// `SPI0` レジスタマップ (`0x08C0`)。
#[repr(C)]
pub struct SpiRegs {
    pub ctrla: u8,    // +0x00 (ENABLE=bit0, PRESC[2:1], CLK2X=bit4, MASTER=bit5)
    pub ctrlb: u8,    // +0x01 (MODE[1:0], SSD=bit2)
    pub intctrl: u8,  // +0x02
    pub intflags: u8, // +0x03 (IF=bit7)
    pub data: u8,     // +0x04
}

/// ATmega4809 `SPI0` クロックプリスケーラ。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SpiPrescaler {
    Div2,
    Div4,
    Div8,
    Div16,
    Div32,
    Div64,
    Div128,
}

impl SpiPrescaler {
    #[inline]
    pub const fn to_ctrla_bits(self) -> u8 {
        match self {
            Self::Div2 => (0x00 << 1) | (1 << 4),
            Self::Div4 => 0x00 << 1,
            Self::Div8 => (0x01 << 1) | (1 << 4),
            Self::Div16 => 0x01 << 1,
            Self::Div32 => (0x02 << 1) | (1 << 4),
            Self::Div64 => 0x02 << 1,
            Self::Div128 => 0x03 << 1,
        }
    }
}

/// ATmega4809 `SPI0` マスタドライバ（`sunshow-hal::SpiBus` 実装）。
pub struct Mega0Spi {
    regs: *mut SpiRegs,
}

// SAFETY: 単一所有される物理 SPI0 ペリフェラル。
unsafe impl Send for Mega0Spi {}

impl Mega0Spi {
    /// `SPI0` をマスタモード（`SSD=1`、指定 `SpiMode` および分周比）で初期化する。
    ///
    /// # Safety
    /// `regs` が有効な `SpiRegs` を指していること。
    pub unsafe fn init_at(
        regs: *mut SpiRegs,
        mode: SpiMode,
        prescaler: SpiPrescaler,
    ) -> Result<Self, HalError> {
        if regs.is_null() {
            return Err(HalError::InvalidConfig);
        }
        let mode_bits = match mode {
            SpiMode::Mode0 => 0x00,
            SpiMode::Mode1 => 0x01,
            SpiMode::Mode2 => 0x02,
            SpiMode::Mode3 => 0x03,
        };
        let ctrlb = (1 << 2) | mode_bits; // SSD=1 (SS ピンによるスレーブ誤遷移防止)
        let ctrla = (1 << 5) | prescaler.to_ctrla_bits() | 0x01; // MASTER=1 | ENABLE=1
        // SAFETY: `CTRLB` を構成してから `CTRLA` でマスタ有効化する。
        unsafe {
            write_volatile(&raw mut (*regs).ctrla, 0);
            write_volatile(&raw mut (*regs).ctrlb, ctrlb);
            write_volatile(&raw mut (*regs).ctrla, ctrla);
        }
        Ok(Self { regs })
    }

    fn exchange_byte(&mut self, tx: u8) -> Result<u8, HalError> {
        // SAFETY: `DATA` 書き込みで転送開始し、`INTFLAGS.IF` (bit 7) 完了後に受信バイトを読む。
        unsafe {
            write_volatile(&raw mut (*self.regs).data, tx);
            let mut spin: u32 = 0;
            while (read_volatile(&raw const (*self.regs).intflags) & 0x80) == 0 {
                spin += 1;
                if spin > 100_000 {
                    return Err(HalError::Timeout);
                }
                core::hint::spin_loop();
            }
            Ok(read_volatile(&raw const (*self.regs).data))
        }
    }
}

impl SpiBus for Mega0Spi {
    fn transfer(&mut self, read: &mut [u8], write: &[u8]) -> Result<(), HalError> {
        let len = if read.len() >= write.len() {
            read.len()
        } else {
            write.len()
        };
        for i in 0..len {
            let tx = write.get(i).copied().unwrap_or(0x00);
            let rx = self.exchange_byte(tx)?;
            if let Some(slot) = read.get_mut(i) {
                *slot = rx;
            }
        }
        Ok(())
    }

    fn flush(&mut self) -> Result<(), HalError> {
        Ok(())
    }
}

// ============================================================================
// 7. TWI0 (I2C マスタドライバ)
// ============================================================================

/// `TWI0` レジスタマップ (`0x08A0`)。
#[repr(C)]
pub struct TwiRegs {
    pub ctrla: u8,    // +0x00
    pub dualctrl: u8, // +0x01
    pub dbgctrl: u8,  // +0x02
    pub mctrla: u8,   // +0x03 (ENABLE=bit0)
    pub mctrlb: u8,   // +0x04 (ACKACT=bit2, MCMD[1:0])
    pub mstatus: u8,  // +0x05 (RIF=7, WIF=6, RXACK=4, ARBLOST=3, BUSERR=2, BUSSTATE[1:0])
    pub mbaud: u8,    // +0x06
    pub maddr: u8,    // +0x07
    pub mdata: u8,    // +0x08
}

const TWI_MSTATUS_RIF: u8 = 1 << 7;
const TWI_MSTATUS_WIF: u8 = 1 << 6;
const TWI_MSTATUS_RXACK: u8 = 1 << 4;
const TWI_MSTATUS_ARBLOST: u8 = 1 << 3;
const TWI_MSTATUS_BUSERR: u8 = 1 << 2;
const TWI_MSTATUS_BUSSTATE_IDLE: u8 = 0x01;
const TWI_MCTRLB_ACKACT_NACK: u8 = 1 << 2;
const TWI_MCTRLB_MCMD_RECVTRANS: u8 = 0x02;
const TWI_MCTRLB_MCMD_STOP: u8 = 0x03;

/// ATmega4809 `TWI0` I2C マスタドライバ（`sunshow-hal::I2cBus` 実装）。
pub struct Mega0Twi {
    regs: *mut TwiRegs,
}

// SAFETY: 単一所有される物理 TWI0 ペリフェラル。
unsafe impl Send for Mega0Twi {}

impl Mega0Twi {
    /// データシート式 `MBAUD = (f_clk_per / (2 * f_scl)) - 5` を算出する。
    pub const fn compute_mbaud(f_clk_per_hz: u32, scl_hz: u32) -> Result<u8, HalError> {
        if f_clk_per_hz == 0 || scl_hz == 0 {
            return Err(HalError::InvalidConfig);
        }
        let half_ratio = f_clk_per_hz / (2 * scl_hz);
        if half_ratio < 5 || (half_ratio - 5) > 255 {
            return Err(HalError::InvalidConfig);
        }
        Ok((half_ratio - 5) as u8)
    }

    /// `TWI0` をマスタモードで初期化し、バス状態を強制的に `IDLE` へ遷移させる。
    ///
    /// # Safety
    /// `regs` が有効な `TwiRegs` を指していること。
    pub unsafe fn init_at(
        regs: *mut TwiRegs,
        f_clk_per_hz: u32,
        scl_hz: u32,
    ) -> Result<Self, HalError> {
        if regs.is_null() {
            return Err(HalError::InvalidConfig);
        }
        let mbaud = Self::compute_mbaud(f_clk_per_hz, scl_hz)?;
        // SAFETY: `MBAUD` 設定後にマスタを有効化し、`BUSSTATE = IDLE` を書き込む。
        unsafe {
            write_volatile(&raw mut (*regs).mctrla, 0);
            write_volatile(&raw mut (*regs).mbaud, mbaud);
            write_volatile(&raw mut (*regs).mctrla, 0x01); // ENABLE=1
            write_volatile(&raw mut (*regs).mstatus, TWI_MSTATUS_BUSSTATE_IDLE);
        }
        Ok(Self { regs })
    }

    fn issue_stop(&mut self) {
        // SAFETY: STOP 条件を送出する。
        unsafe {
            write_volatile(&raw mut (*self.regs).mctrlb, TWI_MCTRLB_MCMD_STOP);
        }
    }

    fn wait_flag(&mut self, mask: u8) -> Result<u8, HalError> {
        let mut spin: u32 = 0;
        loop {
            // SAFETY: `MSTATUS` をポーリング読み取りする。
            let st = unsafe { read_volatile(&raw const (*self.regs).mstatus) };
            if (st & TWI_MSTATUS_ARBLOST) != 0 {
                return Err(HalError::ArbitrationLoss);
            }
            if (st & TWI_MSTATUS_BUSERR) != 0 {
                return Err(HalError::HardwareFault);
            }
            if (st & mask) != 0 {
                return Ok(st);
            }
            spin += 1;
            if spin > 100_000 {
                self.issue_stop();
                return Err(HalError::Timeout);
            }
            core::hint::spin_loop();
        }
    }
}

impl I2cBus for Mega0Twi {
    fn write(&mut self, addr_7bit: u8, bytes: &[u8]) -> Result<(), HalError> {
        if addr_7bit > 0x7F {
            return Err(HalError::InvalidConfig);
        }
        // SAFETY: START + 7-bit Write アドレス送信。
        unsafe { write_volatile(&raw mut (*self.regs).maddr, addr_7bit << 1) };
        let st = self.wait_flag(TWI_MSTATUS_WIF)?;
        if (st & TWI_MSTATUS_RXACK) != 0 {
            self.issue_stop();
            return Err(HalError::Nack);
        }
        for &b in bytes {
            // SAFETY: 1 バイトデータ送信。
            unsafe { write_volatile(&raw mut (*self.regs).mdata, b) };
            let st = self.wait_flag(TWI_MSTATUS_WIF)?;
            if (st & TWI_MSTATUS_RXACK) != 0 {
                self.issue_stop();
                return Err(HalError::Nack);
            }
        }
        self.issue_stop();
        Ok(())
    }

    fn read(&mut self, addr_7bit: u8, buffer: &mut [u8]) -> Result<(), HalError> {
        if addr_7bit > 0x7F {
            return Err(HalError::InvalidConfig);
        }
        if buffer.is_empty() {
            return Ok(());
        }
        // SAFETY: START + 7-bit Read アドレス送信。
        unsafe { write_volatile(&raw mut (*self.regs).maddr, (addr_7bit << 1) | 0x01) };
        let last = buffer.len() - 1;
        for (i, slot) in buffer.iter_mut().enumerate() {
            let st = self.wait_flag(TWI_MSTATUS_RIF | TWI_MSTATUS_WIF)?;
            if (st & TWI_MSTATUS_RXACK) != 0 && (st & TWI_MSTATUS_RIF) == 0 {
                self.issue_stop();
                return Err(HalError::Nack);
            }
            // SAFETY: 受信データを読み、最終バイトは NACK+STOP、それ以外は ACK+RECVTRANS を送出。
            unsafe {
                *slot = read_volatile(&raw const (*self.regs).mdata);
                if i == last {
                    write_volatile(
                        &raw mut (*self.regs).mctrlb,
                        TWI_MCTRLB_ACKACT_NACK | TWI_MCTRLB_MCMD_STOP,
                    );
                } else {
                    write_volatile(&raw mut (*self.regs).mctrlb, TWI_MCTRLB_MCMD_RECVTRANS);
                }
            }
        }
        Ok(())
    }

    fn write_read(
        &mut self,
        addr_7bit: u8,
        bytes: &[u8],
        buffer: &mut [u8],
    ) -> Result<(), HalError> {
        if addr_7bit > 0x7F {
            return Err(HalError::InvalidConfig);
        }
        if !bytes.is_empty() {
            // SAFETY: START + Write アドレスとレジスタアドレス等を送出（STOP せず Repeated START へ移行）。
            unsafe { write_volatile(&raw mut (*self.regs).maddr, addr_7bit << 1) };
            let st = self.wait_flag(TWI_MSTATUS_WIF)?;
            if (st & TWI_MSTATUS_RXACK) != 0 {
                self.issue_stop();
                return Err(HalError::Nack);
            }
            for &b in bytes {
                unsafe { write_volatile(&raw mut (*self.regs).mdata, b) };
                let st = self.wait_flag(TWI_MSTATUS_WIF)?;
                if (st & TWI_MSTATUS_RXACK) != 0 {
                    self.issue_stop();
                    return Err(HalError::Nack);
                }
            }
        }
        if buffer.is_empty() {
            self.issue_stop();
            return Ok(());
        }
        self.read(addr_7bit, buffer)
    }
}

// ============================================================================
// 8. WDT (ハードウェアウォッチドッグ)
// ============================================================================

/// `WDT` レジスタマップ (`0x0100`)。
#[repr(C)]
pub struct WdtRegs {
    pub ctrla: u8,  // +0x00 (PERIOD[3:0], WINDOW[7:4])
    pub status: u8, // +0x01 (SYNCBUSY=bit0, LOCK=bit7)
}

/// ATmega4809 ハードウェア WDT タイムアウト周期（1 kHz OSCULP32K 基準）。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum WdtPeriod {
    Ms8 = 0x01,
    Ms16 = 0x02,
    Ms32 = 0x03,
    Ms64 = 0x04,
    Ms128 = 0x05,
    Ms256 = 0x06,
    Ms512 = 0x07,
    Ms1024 = 0x08,
    Ms2048 = 0x09,
    Ms4096 = 0x0A,
    Ms8192 = 0x0B,
}

impl WdtPeriod {
    #[inline]
    pub const fn approx_ms(self) -> u32 {
        match self {
            Self::Ms8 => 8,
            Self::Ms16 => 16,
            Self::Ms32 => 32,
            Self::Ms64 => 64,
            Self::Ms128 => 128,
            Self::Ms256 => 256,
            Self::Ms512 => 512,
            Self::Ms1024 => 1024,
            Self::Ms2048 => 2048,
            Self::Ms4096 => 4096,
            Self::Ms8192 => 8192,
        }
    }
}

/// ATmega4809 ハードウェア独立ウォッチドッグ（[`HardwareWatchdog`] 実装）。
pub struct Mega0Wdt {
    period: WdtPeriod,
}

impl Mega0Wdt {
    /// `WDT.CTRLA` を `CPU.CCP` 保護書き込みで設定してウォッチドッグを起動する。
    ///
    /// # Safety
    /// `regs` が有効な `WdtRegs` を指していること。
    pub unsafe fn start_at(regs: *mut WdtRegs, period: WdtPeriod) -> Result<Self, HalError> {
        if regs.is_null() {
            return Err(HalError::InvalidConfig);
        }
        // SAFETY: `SYNCBUSY` 解除を待ってから `CCP` 保護書き込みで周期を設定する。
        unsafe {
            while (read_volatile(&raw const (*regs).status) & 0x01) != 0 {
                core::hint::spin_loop();
            }
            write_ccp_protected(&raw mut (*regs).ctrla, period as u8);
        }
        watchdog_reset();
        Ok(Self { period })
    }
}

impl HardwareWatchdog for Mega0Wdt {
    #[inline]
    fn feed(&mut self) {
        watchdog_reset();
    }

    #[inline]
    fn timeout_ms(&self) -> u32 {
        self.period.approx_ms()
    }
}

// ============================================================================
// ホスト単体テスト（模擬 MMIO レジスタ検証）
// ============================================================================

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn clkctrl_sleep_and_wdt_registers_configure_correctly() {
        let mut clk = ClkCtrlRegs {
            mclkctrla: 0,
            mclkctrlb: 0x11, // reset default: /6
            mclklock: 0,
            mclkstatus: 0,
        };
        unsafe { configure_main_clock_at(&raw mut clk, MainClockPrescaler::Div1) };
        assert_eq!(clk.mclkctrlb, 0x00);

        let mut slp = SlpCtrlRegs { ctrla: 0 };
        unsafe { configure_sleep_mode_at(&raw mut slp, SleepMode::Standby, true) };
        assert_eq!(slp.ctrla, (0x01 << 1) | 0x01);

        let mut wdt_regs = WdtRegs {
            ctrla: 0,
            status: 0,
        };
        let mut wdt = unsafe { Mega0Wdt::start_at(&raw mut wdt_regs, WdtPeriod::Ms2048) }.unwrap();
        assert_eq!(wdt_regs.ctrla, WdtPeriod::Ms2048 as u8);
        assert_eq!(wdt.timeout_ms(), 2048);
        wdt.feed();
    }

    #[test]
    fn port_gpio_atomic_ops_and_exti_edge_detection() {
        let mut portf = PortRegs {
            dir: 0,
            dirset: 0,
            dirclr: 0,
            dirtgl: 0,
            out: 0,
            outset: 0,
            outclr: 0,
            outtgl: 0,
            input: 0,
            intflags: 0,
            portctrl: 0,
            _reserved: [0; 5],
            pinctrl: [0; 8],
        };

        // SAFETY: 単体テスト内の排他生成ピン。
        let led_pin = unsafe { Pin::<'F', 5>::summon() }.into_push_pull_output();
        let mut led = unsafe { Mega0GpioOutput::from_raw_regs(led_pin, &raw mut portf, true) }.unwrap();
        assert_eq!(portf.dirset, 1 << 5);
        assert_eq!(portf.outset, 1 << 5);

        led.set_low().unwrap();
        assert_eq!(portf.outclr, 1 << 5);
        led.toggle().unwrap();
        assert_eq!(portf.outtgl, 1 << 5);

        // 入力ピンは PullDown を拒否し、PullUp + Falling EXTI を構成できること
        let bad_pin = unsafe { Pin::<'F', 6>::summon() }.into_input();
        assert_eq!(
            unsafe { Mega0GpioInput::from_raw_regs(bad_pin, &raw mut portf, GpioPull::PullDown) }
                .err(),
            Some(HalError::InvalidConfig)
        );

        let sw_pin = unsafe { Pin::<'F', 6>::summon() }.into_input();
        let mut sw =
            unsafe { Mega0GpioInput::from_raw_regs(sw_pin, &raw mut portf, GpioPull::PullUp) }
                .unwrap();
        assert_eq!(portf.dirclr, 1 << 6);
        assert_eq!(portf.pinctrl[6] & PINCTRL_PULLUPEN, PINCTRL_PULLUPEN);

        sw.enable_edge(ExtiEdge::Falling).unwrap();
        assert_eq!(portf.pinctrl[6] & PINCTRL_ISC_MASK, PINCTRL_ISC_FALLING);
        unsafe { write_volatile(&raw mut portf.intflags, 1 << 6) };
        assert_eq!(sw.check_and_clear_pending(), (false, true));
    }

    #[test]
    fn tcb_init_and_isr_write_only_capt_to_intflags() {
        assert_eq!(TCB0_BASE + core::mem::offset_of!(TcbRegs, intflags), 0x0a86);
        // SAFETY: TcbRegs の全フィールドは整数または整数配列。模擬レジスタのみ使用。
        let mut regs: TcbRegs = unsafe { core::mem::zeroed() };
        // SAFETY: 有効なローカル変数へ排他的に結線する。
        let mut tick = unsafe { Mega0TcbTick::init_at(&raw mut regs, 20_000_000, 1000) }.unwrap();
        assert_eq!(regs.intctrl, 1);
        assert_eq!(regs.intflags, 1);
        regs.intflags = 0xff;
        tick.clear_interrupt_flag();
        assert_eq!(regs.intflags, 1);
        regs.intflags = 0xfe;
        // SAFETY: 先の操作完了後に同じ模擬タイマで ISR のクリア経路を試す。
        unsafe { Mega0TcbTick::clear_interrupt_flag_at(&raw mut regs) };
        assert_eq!(regs.intflags, 1);
        assert_eq!(regs.ccmp, 19_999);
    }

    #[test]
    fn tcb_periodic_and_rtc_tickless_wraparound_math() {
        // 20 MHz / 1000 Hz = 20000 -> DIV1, CCMP = 19999
        assert_eq!(
            Mega0TcbTick::compute_periodic_config(20_000_000, 1000),
            Ok((false, 19_999))
        );
        // 20 MHz / 200 Hz = 100000 -> DIV2 (50000), CCMP = 49999
        assert_eq!(
            Mega0TcbTick::compute_periodic_config(20_000_000, 200),
            Ok((true, 49_999))
        );

        let mut rtc_regs = RtcRegs {
            ctrla: 0,
            status: 0,
            intctrl: 0,
            intflags: 0,
            temp: 0,
            dbgctrl: 0,
            _res0: 0,
            clksel: 0,
            cnt: 0,
            per: 0,
            cmp: 0,
            _res1: [0; 2],
            pitctrla: 0,
            pitstatus: 0,
            pitintctrl: 0,
            pitintflags: 0,
        };
        let mut tickless = unsafe { Mega0RtcTickless::init_int1k_at(&raw mut rtc_regs) }.unwrap();
        assert_eq!(rtc_regs.clksel, Mega0RtcTickless::CLKSEL_INT1K);

        // 16-bit ラップアラウンド境界を跨ぐ Tickless スリープ（65530 + 20 = 14）
        rtc_regs.cnt = 65_530;
        assert_eq!(tickless.arm_suppress_ticks(20), 20);
        assert_eq!(rtc_regs.cmp, 14);
        // 途中で早期起床（12 ticks 経過 -> cnt = 6）
        rtc_regs.cnt = 6;
        assert_eq!(tickless.complete_sleep_and_restore(), 12);
        assert_eq!(rtc_regs.cmp, 7);
    }

    #[test]
    fn usart_baud_calculation_and_non_blocking_io() {
        // 20 MHz, 115200 bps -> (80_000_000 + 57_600) / 115_200 = 694
        assert_eq!(Mega0Usart::compute_baud_reg(20_000_000, 115_200), Ok(694));
        // 16 MHz, 115200 bps -> 556
        assert_eq!(Mega0Usart::compute_baud_reg(16_000_000, 115_200), Ok(556));
        // 不正ボーレート（下限 64 未満）はエラー
        assert_eq!(
            Mega0Usart::compute_baud_reg(20_000_000, 2_000_000),
            Err(HalError::InvalidConfig)
        );

        let mut regs = UsartRegs {
            rxdatal: 0x5A,
            rxdatah: 0,
            txdatal: 0,
            txdatah: 0,
            status: USART_STATUS_RXCIF | USART_STATUS_DREIF | USART_STATUS_TXCIF,
            ctrla: 0,
            ctrlb: 0,
            ctrlc: 0,
            baud: 0,
        };
        let mut usart = unsafe { Mega0Usart::init_at(&raw mut regs, 20_000_000, 115_200) }.unwrap();
        assert_eq!(regs.baud, 694);
        assert_eq!(regs.ctrlc, USART_CTRLC_8N1);
        assert_eq!(usart.try_read_byte(), Ok(Some(0x5A)));
        assert_eq!(usart.try_write_byte(0xA5), Ok(true));
        assert_eq!(regs.txdatal, 0xA5);
        assert!(usart.is_tx_complete());

        usart.set_rx_interrupt(true);
        usart.set_tx_empty_interrupt(true);
        assert_eq!(regs.ctrla, USART_CTRLA_RXCIE | USART_CTRLA_DREIE);
    }

    #[test]
    fn spi_and_twi_bus_config_and_transfer() {
        let mut spi_regs = SpiRegs {
            ctrla: 0,
            ctrlb: 0,
            intctrl: 0,
            intflags: 0x80, // IF ready
            data: 0,
        };
        let mut spi =
            unsafe { Mega0Spi::init_at(&raw mut spi_regs, SpiMode::Mode3, SpiPrescaler::Div4) }
                .unwrap();
        assert_eq!(spi_regs.ctrlb, (1 << 2) | 0x03);
        let mut rx = [0u8; 2];
        spi.transfer(&mut rx, &[0x9F, 0x00]).unwrap();
        assert_eq!(rx, [0x9F, 0x00]); // 模擬レジスタは書き込んだ DATA をそのまま返却

        // 20 MHz, 100 kHz -> 20M / 200k - 5 = 95
        assert_eq!(Mega0Twi::compute_mbaud(20_000_000, 100_000), Ok(95));
        // 20 MHz, 400 kHz -> 20M / 800k - 5 = 20
        assert_eq!(Mega0Twi::compute_mbaud(20_000_000, 400_000), Ok(20));

        let mut twi_regs = TwiRegs {
            ctrla: 0,
            dualctrl: 0,
            dbgctrl: 0,
            mctrla: 0,
            mctrlb: 0,
            mstatus: TWI_MSTATUS_WIF | TWI_MSTATUS_RIF,
            mbaud: 0,
            maddr: 0,
            mdata: 0x33,
        };
        let mut twi = unsafe { Mega0Twi::init_at(&raw mut twi_regs, 20_000_000, 100_000) }.unwrap();
        assert_eq!(twi_regs.mbaud, 95);
        // NACK なし模擬ステータスで Write / Read が完了すること
        twi_regs.mstatus = TWI_MSTATUS_WIF | TWI_MSTATUS_RIF;
        twi.write(0x48, &[0x01]).unwrap();
        assert_eq!(twi_regs.maddr, 0x48 << 1);
        assert_eq!(twi_regs.mdata, 0x01);
        assert_eq!(twi_regs.mctrlb, TWI_MCTRLB_MCMD_STOP);
    }
}
