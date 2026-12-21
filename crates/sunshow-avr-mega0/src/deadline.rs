//! 呼び出し側の単調ミリ秒時計の下位 16 bit を使用する。

use sunshow_hal::HalError;

#[derive(Clone, Copy)]
pub(crate) struct Deadline(u16);

impl Deadline {
    pub(crate) fn new(now_ms: u16, timeout_ms: u16) -> Result<Self, HalError> {
        if timeout_ms == 0 || timeout_ms > i16::MAX as u16 {
            return Err(HalError::InvalidConfig);
        }
        Ok(Self(now_ms.wrapping_add(timeout_ms)))
    }

    pub(crate) fn expired(self, now_ms: u16) -> bool {
        now_ms.wrapping_sub(self.0) as i16 >= 0
    }
}
