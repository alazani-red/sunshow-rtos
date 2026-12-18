#![no_std]
#![no_main]
//! ARM Cortex-M（v6-M / v7E-M / v8-M Mainline）実ターゲット向け最小フットプリント計測・起動バイナリ。
//!
//! `VECTOR_TABLE`・`Reset`（`.data` / `.bss` 初期化）・`PendSV` コンテキストスイッチアセンブリ・
//! コア例外優先度初期化を含む本物のリンク済み ARM ELF を生成して ROM/RAM バジェットを検証する。

#[cfg(target_arch = "arm")]
use sunshow_arch::cortex_m::ContextSwitchBridge;
use sunshow_arch::{Arch, CortexMArch};

#[cfg(target_arch = "arm")]
static MINIMAL_BRIDGE: ContextSwitchBridge = ContextSwitchBridge::new();

#[cfg(target_arch = "arm")]
fn minimal_arm_main() -> ! {
    let res = sunshow_minimal::sunshow_minimal_kernel_entry(core::hint::black_box(1));
    core::hint::black_box(res);
    loop {
        CortexMArch::wait_for_interrupt();
    }
}

#[cfg(target_arch = "arm")]
fn minimal_systick() {}

#[cfg(target_arch = "arm")]
fn minimal_fault() {}

#[cfg(target_arch = "arm")]
fn minimal_hard_fault() -> ! {
    CortexMArch::disable_all_interrupts();
    loop {
        CortexMArch::wait_for_interrupt();
    }
}

#[cfg(target_arch = "arm")]
sunshow_arch::define_cortex_m_boot!(
    bridge: MINIMAL_BRIDGE,
    on_main: minimal_arm_main,
    on_systick: minimal_systick,
    on_hard_fault: minimal_hard_fault,
    on_mem_manage: minimal_fault,
    on_usage_fault: minimal_fault,
);

#[cfg(not(target_arch = "arm"))]
#[unsafe(no_mangle)]
pub extern "C" fn main() -> i32 {
    let _ = CortexMArch::enter_critical();
    sunshow_minimal::sunshow_minimal_kernel_entry(1) as i32
}
