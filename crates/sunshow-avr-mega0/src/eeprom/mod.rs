//! ATmega4809 の内蔵 EEPROM。相対アドレスで扱い、記録形式や領域配置は規定しない。
//! 書き込み中は CPU を待たせる読み出しを避ける。複数バイトの更新は非原子的。

#[cfg(not(test))]
mod registers;
#[cfg(test)]
mod tests;

use crate::deadline::Deadline;
use core::task::Poll;
#[cfg(not(test))]
use registers::Registers;
#[cfg(test)]
use tests::Registers;

pub const CAPACITY: usize = 256;
pub const PAGE_SIZE: usize = 64;

const BUSY: u8 = 0x03; // STATUS.EEBUSY | FBUSY
const WRERROR: u8 = 0x04;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    OutOfRange,
    InvalidTimeout,
    /// 他の操作が進行中、または開始済みのバイトが未検証。
    Busy,
    NoWrite,
    /// NVMCTRL がエラーを報告した。
    Write,
    /// 完了後の読み戻し値が一致しない。
    Verify,
    /// 期限時点でもハードウェアが Busy。書き込みの成否は不明。
    Timeout,
}

#[derive(Clone, Copy)]
struct Pending {
    address: u8,
    value: u8,
    deadline: Deadline,
}

/// NVMCTRL と共用ページバッファの単独所有者。生成時には NVM を変更しない。
pub struct Mega0Eeprom {
    io: Registers,
    pending: Option<Pending>,
}

fn check_range(offset: usize, len: usize) -> Result<(), Error> {
    if offset > CAPACITY || len > CAPACITY - offset {
        Err(Error::OutOfRange)
    } else {
        Ok(())
    }
}

impl Mega0Eeprom {
    /// ATmega4809 の EEPROM を取得する。
    ///
    /// # Safety
    /// NVMCTRL とページバッファを独占すること。Flash・USERROW 操作、割り込み、
    /// 他タスク、外部プログラマからの並行アクセスを禁止し、EEREADY 割り込みを無効にすること。
    /// 書き込みは自己プログラミング可能な領域から発行し、電源と書き込み許可範囲を管理すること。
    #[cfg(any(target_arch = "avr", test, doc))]
    pub unsafe fn new() -> Self {
        // SAFETY: 呼び出し側がデバイスと NVMCTRL の排他を保証する。
        Self {
            io: unsafe { Registers::new() },
            pending: None,
        }
    }

    /// ハードウェアの状態のみ。完了判定と検証には [Self::poll_write] を使う。
    /// [`sunshow_hal::ByteEeprom::is_busy`] は未検証の書き込みも含む。
    pub fn is_busy(&self) -> bool {
        self.io.status() & BUSY != 0
    }

    fn ensure_idle(&self) -> Result<(), Error> {
        if self.pending.is_some() || self.is_busy() {
            Err(Error::Busy)
        } else {
            Ok(())
        }
    }

    pub fn read_byte(&self, offset: usize) -> Result<u8, Error> {
        check_range(offset, 1)?;
        self.ensure_idle()?;
        Ok(self.io.read(offset as u8))
    }

    /// 全範囲を検査してから読み出す。空のバッファでは終端直後も許可する。
    pub fn read(&self, offset: usize, dest: &mut [u8]) -> Result<(), Error> {
        check_range(offset, dest.len())?;
        self.ensure_idle()?;
        for (index, out) in dest.iter_mut().enumerate() {
            *out = self.io.read((offset + index) as u8);
        }
        Ok(())
    }

    /// 同値なら Ready。変更が必要なら 1 バイトを開始し Pending を返す。
    /// 期限は単調ミリ秒時計の下位 16 bit、1～32767 ms。
    pub fn start_write_byte(
        &mut self,
        offset: usize,
        value: u8,
        now_ms: u16,
        timeout_ms: u16,
    ) -> Result<Poll<()>, Error> {
        let deadline = Deadline::new(now_ms, timeout_ms).map_err(|_| Error::InvalidTimeout)?;
        if self.read_byte(offset)? == value {
            return Ok(Poll::Ready(()));
        }
        let address = offset as u8; // read_byte で 0..=255 を確認済み
        // 共用バッファを空にしてから ERWP を発行するまでのみ排他。完了は待たない。
        sunshow_arch::with_target_critical(|| {
            self.io.clear_buffer()?;
            self.check_status()?;
            self.io.load(address, value);
            self.check_status()?;
            self.io.erase_write()
        })?;
        self.pending = Some(Pending {
            address,
            value,
            deadline,
        });
        Ok(Poll::Pending)
    }

    fn check_status(&self) -> Result<(), Error> {
        match self.io.status() {
            s if s & BUSY != 0 => Err(Error::Busy),
            s if s & WRERROR != 0 => Err(Error::Write),
            _ => Ok(()),
        }
    }

    /// 32,767 ms 以内の間隔で呼ぶ。Busy 解除後は WRERROR と読み戻しを検査する。
    /// タイムアウトは物理動作を中断しない。Busy 中は再投入も読み込みも拒否する。
    pub fn poll_write(&mut self, now_ms: u16) -> Result<Poll<()>, Error> {
        let current = self.pending.ok_or(Error::NoWrite)?;
        let status = self.check_status();
        if status == Err(Error::Busy) {
            if !current.deadline.expired(now_ms) {
                return Ok(Poll::Pending);
            }
            self.pending = None;
            return Err(Error::Timeout);
        }
        self.pending = None;
        status?;
        if self.io.read(current.address) != current.value {
            return Err(Error::Verify);
        }
        Ok(Poll::Ready(()))
    }

    /// 全範囲を検査し、借用したデータの逐次更新を準備する。開始は最初の [Write::poll]。
    pub fn write<'a>(
        &'a mut self,
        offset: usize,
        data: &'a [u8],
        timeout_ms: u16,
    ) -> Result<Write<'a>, Error> {
        check_range(offset, data.len())?;
        Deadline::new(0, timeout_ms).map_err(|_| Error::InvalidTimeout)?;
        self.ensure_idle()?;
        Ok(Write {
            device: self,
            offset,
            data,
            timeout_ms,
            error: None,
        })
    }
}

/// 1 回に最大 1 バイトを進める。破棄時は後続バイトを開始しない。
/// 開始済みの 1 バイトは所有者に残り、[Mega0Eeprom::poll_write] で回収できる。
#[must_use]
pub struct Write<'a> {
    device: &'a mut Mega0Eeprom,
    offset: usize,
    data: &'a [u8],
    timeout_ms: u16,
    error: Option<Error>,
}

impl Write<'_> {
    /// 同値のスキップまたは検証が済んでいない先頭のアドレス。完了時は終端直後。
    pub fn position(&self) -> usize {
        self.offset
    }

    /// 同値を含め 1 回 1 バイトまで。エラー時は以後も同じエラーを返し、自動再試行しない。
    pub fn poll(&mut self, now_ms: u16) -> Result<Poll<()>, Error> {
        if let Some(error) = self.error {
            return Err(error);
        }
        let Some((&value, rest)) = self.data.split_first() else {
            return Ok(Poll::Ready(()));
        };
        let result = if self.device.pending.is_some() {
            self.device.poll_write(now_ms)
        } else {
            self.device
                .start_write_byte(self.offset, value, now_ms, self.timeout_ms)
        };
        match result {
            Ok(Poll::Pending) => Ok(Poll::Pending),
            Ok(Poll::Ready(())) => {
                self.offset += 1;
                self.data = rest;
                Ok(if rest.is_empty() {
                    Poll::Ready(())
                } else {
                    Poll::Pending
                })
            }
            Err(error) => {
                self.error = Some(error);
                Err(error)
            }
        }
    }
}

impl Error {
    /// 汎用 HAL エラー（[`sunshow_hal::HalError`]）へ変換する。
    #[inline]
    pub const fn into_hal_error(self) -> sunshow_hal::HalError {
        match self {
            Self::OutOfRange | Self::InvalidTimeout | Self::NoWrite => {
                sunshow_hal::HalError::InvalidConfig
            }
            Self::Busy => sunshow_hal::HalError::BusBusy,
            Self::Write | Self::Verify => sunshow_hal::HalError::HardwareFault,
            Self::Timeout => sunshow_hal::HalError::Timeout,
        }
    }
}

impl sunshow_hal::ByteEeprom for Mega0Eeprom {
    #[inline]
    fn capacity(&self) -> usize {
        CAPACITY
    }

    #[inline]
    fn is_busy(&self) -> bool {
        // 物理完了後も poll_write で検証するまでは読み出し・次の書き込みを受け付けない。
        self.ensure_idle().is_err()
    }

    #[inline]
    fn read(&self, offset: usize, dest: &mut [u8]) -> Result<(), sunshow_hal::HalError> {
        Mega0Eeprom::read(self, offset, dest).map_err(Error::into_hal_error)
    }

    #[inline]
    fn start_write_byte(
        &mut self,
        offset: usize,
        value: u8,
        now_ms: u16,
        timeout_ms: u16,
    ) -> Result<Poll<()>, sunshow_hal::HalError> {
        Mega0Eeprom::start_write_byte(self, offset, value, now_ms, timeout_ms)
            .map_err(Error::into_hal_error)
    }

    #[inline]
    fn poll_write(&mut self, now_ms: u16) -> Result<Poll<()>, sunshow_hal::HalError> {
        Mega0Eeprom::poll_write(self, now_ms).map_err(Error::into_hal_error)
    }
}
