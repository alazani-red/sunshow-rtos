//! DS40002173C §8.1, §18.4, §29.4。アクセスするバイトだけを列挙する。

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(usize)]
pub(super) enum Reg {
    VrefA = 0x00a0,
    CtrlA = 0x0600,
    CtrlB = 0x0601,
    CtrlC = 0x0602,
    CtrlD = 0x0603,
    CtrlE = 0x0604,
    SampCtrl = 0x0605,
    MuxPos = 0x0606,
    Command = 0x0608,
    EvCtrl = 0x0609,
    IntCtrl = 0x060a,
    IntFlags = 0x060b,
    ResL = 0x0610,
    ResH = 0x0611,
    Calib = 0x0616,
}

#[cfg(not(test))]
pub(super) struct Registers(());

#[cfg(not(test))]
impl Registers {
    /// # Safety
    /// ATmega4809 の ADC0 を独占し、VREF.CTRLA 更新を直列化すること。
    pub(super) unsafe fn new() -> Self {
        Self(())
    }

    #[inline]
    pub(super) fn enabled(&self) -> bool {
        self.read(Reg::CtrlA) & super::ENABLE != 0
    }

    #[inline]
    pub(super) fn read(&self, reg: Reg) -> u8 {
        // SAFETY: new の契約と Reg により有効な MMIO に限定する。
        unsafe { core::ptr::read_volatile(reg as usize as *const u8) }
    }

    #[inline]
    pub(super) fn write(&mut self, reg: Reg, value: u8) {
        // SAFETY: new の契約と Reg により有効な MMIO に限定する。
        unsafe { core::ptr::write_volatile(reg as usize as *mut u8, value) }
    }
}
