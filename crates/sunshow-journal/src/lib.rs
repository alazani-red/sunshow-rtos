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

#[cfg(test)]
mod tests;
