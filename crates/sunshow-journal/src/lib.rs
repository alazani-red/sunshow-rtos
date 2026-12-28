#![no_std]
#![forbid(unsafe_code)]
//! 1 バイトずつ更新できる EEPROM 向けの循環記録。面数は型引数で固定する。
//! 利用側が領域を排他所有し、各バイトの完了と読戻しを確認してから次へ進める。
//! 失敗時は更新を破棄し、再試行時に全記録を読み直す。

pub mod record;
use core::marker::PhantomData;
use record::{COMMIT_OFFSET, COMMITTED, Prepared, Slot, Value};

/// 記録領域へのアクセス。空き領域は全バイト 0xff、読出し不能は None。
pub trait Store<const N: usize> {
    fn slots(&self) -> Option<[Slot; N]>;
    /// 書込み開始または同値の確認に成功したら true を返す。
    fn write(&mut self, index: usize, offset: usize, value: u8, now_ms: u16) -> bool;
}

#[derive(Debug, PartialEq, Eq)]
pub enum Error {
    Read,
    Invalid(record::Fault),
    Write,
    Verify,
    NotReady,
}

#[derive(Debug, PartialEq, Eq)]
pub enum Progress {
    Writing,
    Ready,
    Verified,
}

pub struct Update<V, const N: usize> {
    plan: Prepared,
    offset: u8,
    value: PhantomData<V>,
}

impl<V: Value, const N: usize> Update<V, N> {
    // 0 で準備中の印、1..=7 で本文、8 で読戻し、9 で確定可能。
    const CHECK: u8 = (COMMIT_OFFSET + 1) as u8;
    const READY: u8 = Self::CHECK + 1;

    pub fn new(port: &impl Store<N>, value: V) -> Result<Self, Error> {
        let slots = port.slots().ok_or(Error::Read)?;
        let prev = record::load::<V, N>(&slots).map_err(Error::Invalid)?;
        Ok(Self {
            plan: record::prepare::<V, N>(prev, value),
            offset: 0,
            value: PhantomData,
        })
    }

    /// 1 回で最大 1 バイトを開始する。Ready で利用側が確定するか破棄するかを決める。
    pub fn advance(&mut self, port: &mut impl Store<N>, now_ms: u16) -> Result<Progress, Error> {
        let Prepared { index, bytes } = &self.plan;
        if self.offset >= Self::CHECK {
            let slots = port.slots().ok_or(Error::Read)?;
            if slots[*index] != *bytes {
                return Err(Error::Verify);
            }
            if bytes[COMMIT_OFFSET] != COMMITTED {
                self.offset = Self::READY;
                return Ok(Progress::Ready);
            }
            let latest = record::load::<V, N>(&slots).map_err(Error::Invalid)?;
            return match latest {
                Some(r) if r.index == *index => Ok(Progress::Verified),
                _ => Err(Error::Verify),
            };
        }
        // 旧確定印の消去を確認するまでは本文に触らない。
        if self.offset == 1
            && port.slots().ok_or(Error::Read)?[*index][COMMIT_OFFSET] != bytes[COMMIT_OFFSET]
        {
            return Err(Error::Verify);
        }
        let pos = if self.offset == 0 {
            COMMIT_OFFSET
        } else {
            usize::from(self.offset - 1)
        };
        if !port.write(*index, pos, bytes[pos], now_ms) {
            return Err(Error::Write);
        }
        self.offset += 1;
        Ok(Progress::Writing)
    }

    /// 本文照合後に限り確定印を開始する。完了後の advance で全記録を検査する。
    pub fn commit(&mut self, port: &mut impl Store<N>, now_ms: u16) -> Result<(), Error> {
        if self.offset != Self::READY {
            return Err(Error::NotReady);
        }
        if !port.write(self.plan.index, COMMIT_OFFSET, COMMITTED, now_ms) {
            return Err(Error::Write);
        }
        self.plan.bytes[COMMIT_OFFSET] = COMMITTED;
        self.offset = Self::CHECK;
        Ok(())
    }
}

/// 任意の [`sunshow_hal::ByteEeprom`] 実装上に循環記録領域をマッピングする汎用 [`Store`] アダプタ。
///
/// [`Update::advance`] が [`Progress::Writing`] を返した後と [`Update::commit`] の成功後は
/// [`Self::is_busy`] を確認する。同値で即時完了なら次へ進む。未検証なら false になるのを
/// 待たずに [`Self::poll_write`] を呼び、`Pending` の間は次の処理周期で再度ポーリングする。
/// `Ready(())` で次の [`Update::advance`] に進む。エラー時は更新を破棄し、物理動作の
/// 終了後に [`Update::new`] で全記録を読み直す。
pub struct EepromJournalStore<E, const N: usize> {
    eeprom: E,
    base_offset: usize,
    write_timeout_ms: u16,
}

impl<E: sunshow_hal::ByteEeprom, const N: usize> EepromJournalStore<E, N> {
    /// `base_offset` から `N * record::SLOT_BYTES` バイトが `eeprom.capacity()` 内に収まることを検証して生成する。
    pub fn new(
        eeprom: E,
        base_offset: usize,
        write_timeout_ms: u16,
    ) -> Result<Self, sunshow_hal::HalError> {
        let total_bytes = N
            .checked_mul(record::SLOT_BYTES)
            .ok_or(sunshow_hal::HalError::InvalidConfig)?;
        let end = base_offset
            .checked_add(total_bytes)
            .ok_or(sunshow_hal::HalError::InvalidConfig)?;
        if write_timeout_ms == 0 || end > eeprom.capacity() {
            return Err(sunshow_hal::HalError::InvalidConfig);
        }
        Ok(Self {
            eeprom,
            base_offset,
            write_timeout_ms,
        })
    }

    /// 進行中の 1 バイト更新完了をポーリングする。
    #[inline]
    pub fn poll_write(&mut self, now_ms: u16) -> Result<core::task::Poll<()>, sunshow_hal::HalError> {
        self.eeprom.poll_write(now_ms)
    }

    /// 書き込み中または保留中の未検証バイトがあるかを返す。
    #[inline]
    pub fn is_busy(&self) -> bool {
        self.eeprom.is_busy()
    }

    #[inline]
    pub fn eeprom(&self) -> &E {
        &self.eeprom
    }

    #[inline]
    pub fn eeprom_mut(&mut self) -> &mut E {
        &mut self.eeprom
    }
}

impl<E: sunshow_hal::ByteEeprom, const N: usize> Store<N> for EepromJournalStore<E, N> {
    fn slots(&self) -> Option<[Slot; N]> {
        let mut out = [[0u8; record::SLOT_BYTES]; N];
        for (idx, slot) in out.iter_mut().enumerate() {
            let offset = self
                .base_offset
                .checked_add(idx.checked_mul(record::SLOT_BYTES)?)?;
            self.eeprom.read(offset, slot).ok()?;
        }
        Some(out)
    }

    fn write(&mut self, index: usize, offset: usize, value: u8, now_ms: u16) -> bool {
        if index >= N || offset >= record::SLOT_BYTES {
            return false;
        }
        let Some(slot_base) = index
            .checked_mul(record::SLOT_BYTES)
            .and_then(|rel| self.base_offset.checked_add(rel))
        else {
            return false;
        };
        let Some(addr) = slot_base.checked_add(offset) else {
            return false;
        };
        self.eeprom
            .start_write_byte(addr, value, now_ms, self.write_timeout_ms)
            .is_ok()
    }
}

#[cfg(test)]
mod tests;
