//! ATmega4809 ADC0。内部基準電圧、外部アナログ入力、10 bit 単発変換専用。
//! 入力端子の選択と信号源に応じたサンプリング時間の決定は呼び出し側が担う。

mod registers;
#[cfg(test)]
mod tests;

use crate::deadline::Deadline;
use crate::{PINCTRL_ISC_MASK, PINCTRL_PULLUPEN, PortRegs, port_base_addr};
use registers::Reg::*;
#[cfg(not(test))]
use registers::Registers;
use sunshow_hal::{HalError, Input, Pin};
#[cfg(test)]
use tests::Registers;

const ENABLE: u8 = 1;
const STCONV: u8 = 1;
const RESRDY: u8 = 1;
const SAMPCAP: u8 = 1 << 6;
const ADC0REFSEL: u8 = 0x70;
const INITDLY_128: u8 = 4 << 5;

/// VREF.CTRLA の ADC0REFSEL。AC0 用の選択には干渉しない。
#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Reference {
    V0_55 = 0,
    V1_1 = 1,
    V2_5 = 2,
    V4_3 = 3,
    V1_5 = 4,
}

/// CLK_PER から CLK_ADC への分周比。値は CTRLC.PRESC。
#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Prescaler {
    Div2,
    Div4,
    Div8,
    Div16,
    Div32,
    Div64,
    Div128,
    Div256,
}

/// 内部基準電圧を用いる 10 bit 設定。
#[derive(Debug, Clone, Copy)]
pub struct Config {
    /// 実際の周辺クロック。品種・動作温度の速度等級を守り、使用中は変更しない。
    pub clk_per_hz: u32,
    /// 使用条件での電源電圧の下限 (mV)。
    pub vdd_mv: u16,
    pub reference: Reference,
    pub prescaler: Prescaler,
    /// SAMPCTRL.SAMPLEN の追加周期数 (0..=31)。計 2～33 ADC クロック。
    pub sample_len: u8,
}

impl Config {
    // DS40002173C 表 32-22, 32-25, 32-26。除算による上限の切り捨てを避ける。
    fn ctrlc(self) -> Result<u8, HalError> {
        let min_mv = match self.reference {
            Reference::V0_55 | Reference::V1_1 => 1800,
            Reference::V1_5 => 2000,
            Reference::V2_5 => 3000,
            Reference::V4_3 => 4800,
        };
        let (min_hz, max_hz, cap) = match self.reference {
            Reference::V0_55 => (100_000, 260_000, 0),
            _ => (200_000, 1_500_000, SAMPCAP),
        };
        let max_per_hz = match self.vdd_mv {
            0..=2699 => 5_000_000,
            2700..=4499 => 10_000_000,
            _ => 20_000_000,
        };
        let divisor = 2u32 << (self.prescaler as u8);
        if !(min_mv..=5500).contains(&self.vdd_mv)
            || self.clk_per_hz > max_per_hz
            || !(min_hz * divisor..=max_hz * divisor).contains(&self.clk_per_hz)
            || self.sample_len > 31
        {
            return Err(HalError::InvalidConfig);
        }
        Ok(cap | self.prescaler as u8) // REFSEL = INTERNAL
    }
}

/// 選択した AIN 端子を入力にし、デジタル入力バッファとプルアップを無効にする。
/// ADC0 の入力チャネルは変更しない。
///
/// # Safety
/// ATmega4809 のパッケージと配線に合う AIN 端子を渡し、他の機能と共用しないこと。
pub unsafe fn configure_input_pin<const PORT: char, const NUM: u8>(
    _pin: Pin<PORT, NUM, Input>,
) -> Result<(), HalError> {
    let base = port_base_addr(PORT).ok_or(HalError::InvalidConfig)?;
    // SAFETY: 呼び出し側が対象端子を所有し、PORT に対応する MMIO へ結線する。
    unsafe { configure_input_pin_at(base as *mut PortRegs, NUM) }
}

/// # Safety
/// `regs` は有効な PORT レジスタを指し、対象端子を排他所有すること。
unsafe fn configure_input_pin_at(regs: *mut PortRegs, num: u8) -> Result<(), HalError> {
    const ISC_INPUT_DISABLE: u8 = 0x04;
    if num > 7 {
        return Err(HalError::InvalidConfig);
    }
    // SAFETY: num は 0..=7。DIRCLR と対象 PINnCTRL の ISC / PULLUPEN だけを更新する。
    unsafe {
        core::ptr::write_volatile(&raw mut (*regs).dirclr, 1 << num);
        let ctrl = &raw mut (*regs).pinctrl[num as usize];
        let keep = core::ptr::read_volatile(ctrl) & !(PINCTRL_ISC_MASK | PINCTRL_PULLUPEN);
        core::ptr::write_volatile(ctrl, keep | ISC_INPUT_DISABLE);
    }
    Ok(())
}

/// ADC0 の排他的な所有者。割り込み、イベント、連続変換は使用しない。
pub struct Mega0Adc {
    io: Registers,
    pending: Option<Deadline>,
}

impl Mega0Adc {
    /// ADC0 を設定する。成功後は無効状態。使用前に [Self::enable] を呼ぶ。
    ///
    /// # Safety
    /// ATmega4809 上で ADC0 を単独所有し、ISR も含めて同じ ADC0 へアクセスしないこと。
    /// 設定中は VREF.CTRLA の他の書き手を排除し、使用中は ADC0REFSEL を維持すること。
    pub unsafe fn init(config: Config) -> Result<Self, HalError> {
        // SAFETY: 呼び出し側が ADC0 と VREF のアクセス条件を保証する。
        let io = unsafe { Registers::new() };
        let mut adc = Self { io, pending: None };
        adc.configure(config)?;
        Ok(adc)
    }

    /// 無効時のみ再設定できる。設定不正や稼働中ならレジスタを変更しない。
    pub fn configure(&mut self, config: Config) -> Result<(), HalError> {
        let ctrlc = config.ctrlc()?;
        if self.pending.is_some() || self.is_enabled() || self.io.read(Command) & STCONV != 0 {
            return Err(HalError::BusBusy);
        }

        self.io.write(CtrlA, 0); // 10 bit、単発
        self.io.write(CtrlB, 0); // 積算なし
        self.io.write(EvCtrl, 0);
        self.io.write(IntCtrl, 0);
        self.io.write(CtrlE, 0);
        self.io.write(Calib, 1); // 25% duty、CLK_ADC ≤ 1.5 MHz
        let preserved = self.io.read(VrefA) & !ADC0REFSEL;
        self.io
            .write(VrefA, preserved | ((config.reference as u8) << 4));
        self.io.write(CtrlC, ctrlc);
        // 内部基準の起動待ちをハードウェアに任せる。1.5 MHz でも約 85 µs。
        self.io.write(CtrlD, INITDLY_128);
        self.io.write(SampCtrl, config.sample_len);
        self.io.write(IntFlags, RESRDY); // W1C
        Ok(())
    }

    pub fn is_enabled(&self) -> bool {
        self.io.enabled()
    }

    /// ADC0 が VREF を自動要求する。初回の待ち時間は変換に含まれる。
    pub fn enable(&mut self) {
        self.io.write(CtrlA, ENABLE);
    }

    /// 変換中なら中止し、未取得の結果を破棄する。
    pub fn disable(&mut self) {
        self.io.write(CtrlA, 0);
        self.io.write(IntFlags, RESRDY);
        self.pending = None;
    }

    /// AIN0～AIN15 を選択し、単発変換を開始する。期限は 1～32767 ms。
    /// 最遅設定の初回は約 1.72 ms。時刻の量子化も考慮して期限を選ぶ。
    /// 完了した結果も [Self::poll] で取り出すまで上書きしない。
    pub fn start(&mut self, channel: u8, now_ms: u16, timeout_ms: u16) -> Result<(), HalError> {
        let deadline = Deadline::new(now_ms, timeout_ms)?;
        if channel > 15 || !self.is_enabled() {
            return Err(HalError::InvalidConfig);
        }
        if self.pending.is_some() || self.io.read(Command) & STCONV != 0 {
            return Err(HalError::BusBusy);
        }
        self.io.write(MuxPos, channel);
        self.io.write(IntFlags, RESRDY);
        self.io.write(Command, STCONV);
        self.pending = Some(deadline);
        Ok(())
    }

    /// 単調時刻の下位 16 bit (ms) で、32,767 ms 以内の間隔で呼び出す。
    /// 期限と完了を同時に検出した場合は完了を優先し、生値を一度だけ返す。
    /// 未完了なら None、期限到達なら無効化して Timeout。
    pub fn poll(&mut self, now_ms: u16) -> Result<Option<u16>, HalError> {
        let deadline = self.pending.ok_or(HalError::InvalidConfig)?;
        if !self.is_enabled() {
            self.disable();
            return Err(HalError::HardwareFault);
        }
        if self.io.read(IntFlags) & RESRDY != 0 {
            // RESL 読み出し時に上位バイトが TEMP にラッチされる。RES 読み出しで RESRDY は消える。
            let raw = u16::from_le_bytes([self.io.read(ResL), self.io.read(ResH)]);
            self.pending = None;
            if raw > 1023 {
                self.disable();
                return Err(HalError::HardwareFault);
            }
            return Ok(Some(raw));
        }
        if deadline.expired(now_ms) {
            self.disable();
            return Err(HalError::Timeout);
        }
        Ok(None)
    }
}

impl sunshow_hal::NonBlockingAdc for Mega0Adc {
    type Channel = u8;

    #[inline]
    fn start_conversion(
        &mut self,
        channel: Self::Channel,
        now_ms: u16,
        timeout_ms: u16,
    ) -> Result<(), HalError> {
        self.start(channel, now_ms, timeout_ms)
    }

    #[inline]
    fn poll_conversion(&mut self, now_ms: u16) -> Result<Option<u16>, HalError> {
        self.poll(now_ms)
    }

    #[inline]
    fn resolution_bits(&self) -> u8 {
        10
    }
}
