//! DS40002173C §7.5, §9.3～9.5。EEPROM 以外のアドレスや全消去コマンドは扱わない。

use super::Error;

const EEPROM_BASE: usize = 0x1400;
const STATUS: usize = 0x1002;

pub(super) struct Registers(());

impl Registers {
    #[cfg(any(target_arch = "avr", doc))]
    pub(super) unsafe fn new() -> Self {
        Self(())
    }

    #[inline]
    pub(super) fn status(&self) -> u8 {
        // SAFETY: 生成元が ATmega4809 の NVMCTRL を所有している。
        unsafe { core::ptr::read_volatile(STATUS as *const u8) }
    }

    #[inline]
    pub(super) fn read(&self, address: u8) -> u8 {
        // SAFETY: u8 の全域が EEPROM 内。呼び出し元で Busy 解除を確認済み。
        unsafe { core::ptr::read_volatile((EEPROM_BASE + address as usize) as *const u8) }
    }

    #[inline]
    pub(super) fn load(&mut self, address: u8, value: u8) {
        // SAFETY: 排他区間内で EEPROM の 1 バイトだけをページバッファに指定する。
        unsafe { core::ptr::write_volatile((EEPROM_BASE + address as usize) as *mut u8, value) }
    }

    #[inline]
    pub(super) fn clear_buffer(&mut self) -> Result<(), Error> {
        self.command(0x04) // PBC は共用ページバッファだけをクリアする。
    }

    #[inline]
    pub(super) fn erase_write(&mut self) -> Result<(), Error> {
        self.command(0x03) // ERWP は指定したバイトだけを更新する。
    }

    #[inline]
    fn command(&mut self, cmd: u8) -> Result<(), Error> {
        #[cfg(target_arch = "avr")]
        {
            // SAFETY: 短い排他区間で SPM キーの直後に NVMCTRL.CTRLA を書く。
            // 既存の IOREG 用 CCP 関数とはキーが異なる。間に別命令を挟まない。
            unsafe {
                core::arch::asm!(
                    "out 0x34, {key}",
                    "sts 0x1000, {cmd}",
                    key = in(reg) sunshow_arch::avr::AVR_CCP_SPM,
                    cmd = in(reg) cmd,
                    options(nostack, preserves_flags)
                );
            }
            Ok(())
        }
        #[cfg(not(target_arch = "avr"))]
        {
            // 非 AVR では実レジスタの所有者を生成できない。
            let _ = cmd;
            Err(Error::Write)
        }
    }
}
