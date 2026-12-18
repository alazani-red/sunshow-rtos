#![no_std]
//! Standalone 4-layer Clean Architecture starter application for `sunshow-rtos`.

#[cfg(test)]
extern crate std;

pub mod board {
    include!(concat!(env!("OUT_DIR"), "/board_gen.rs"));
}

pub mod adapter;
pub mod bootstrap;
pub mod domain;
pub mod usecase;

#[cfg(test)]
mod tests {
    use crate::board;
    use crate::bootstrap::StarterSystem;
    use sunshow_arch::cortex_m::SysTickRegs;
    use sunshow_mps2::CmsdkApbUartRegs;

    #[test]
    fn starter_template_assembles_and_handles_shell_commands() {
        let mut uart: CmsdkApbUartRegs = unsafe { core::mem::zeroed() };
        let mut systick: SysTickRegs = unsafe { core::mem::zeroed() };
        let mut stack = [0u32; 64];

        let res = board::BoardResources::take().unwrap();
        let mut sys =
            unsafe { StarterSystem::assemble(&raw mut uart, &raw mut systick, res, &mut stack) }
                .unwrap();

        sys.usecase.step_tick();
        for &b in b"ping\r\nstatus\r\n" {
            sys.feed_byte(b).unwrap();
        }
        assert!(!sys.usecase.is_quit_requested());
    }
}
