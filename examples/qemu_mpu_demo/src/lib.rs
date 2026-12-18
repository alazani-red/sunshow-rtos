#![no_std]
//! `sunshow-qemu-mpu-demo`: 実機ボード不要で QEMU Arm MPS2+ AN505（Cortex-M33）上で
//! プリエンプティブ制御タスク・PMSAv8 MPU 隔離 `async` タスク・`PSPLIM`・`TaskWatchdog` の
//! フォルト封じ込めと単一タスク自動再起動を体験・自動検証できる 4 層クリーンアーキテクチャ構成デモ。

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
    use crate::adapter::{QemuShellContext, build_qemu_demo_commands};
    use crate::board;
    use crate::bootstrap::{build_an505_mpu_profile, initialize_runtime};
    use crate::domain::{FaultTrigger, IsolationHealthSnapshot, KERNEL_VAULT_CANARY};
    use crate::usecase::IsolationDemoPort;
    use std::vec::Vec;
    use sunshow_arch::armv8m_mpu::{Armv8mMpuRegs, check_unprivileged_access};
    use sunshow_arch::cortex_m::SysTickRegs;
    use sunshow_hal::{HalError, SerialPort};
    use sunshow_kernel::{
        KernelDiagSummary, Priority, PrivilegeLevel, TaskDiagSnapshot, TaskId, TaskState,
    };
    use sunshow_mps2::CmsdkApbUartRegs;
    use sunshow_subsys::InteractiveShell;

    struct MockSerial(Vec<u8>);
    impl SerialPort for MockSerial {
        fn write_bytes(&mut self, bytes: &[u8]) -> Result<(), HalError> {
            self.0.extend_from_slice(bytes);
            Ok(())
        }
        fn read_byte(&mut self) -> Result<Option<u8>, HalError> {
            Ok(None)
        }
    }

    struct MockDemoPort {
        last_trigger: FaultTrigger,
        selftest_started: bool,
    }

    impl IsolationDemoPort for MockDemoPort {
        fn health_snapshot(&self) -> IsolationHealthSnapshot {
            IsolationHealthSnapshot {
                uptime_ticks: 1200,
                ctrl_cycles: 120,
                ctrl_missed_deadlines: 0,
                vault_value: KERNEL_VAULT_CANARY,
                vault_intact: true,
                sandbox_async_packets: 60,
                sandbox_restarts: 2,
                last_fault: None,
            }
        }
        fn kernel_diagnostics(
            &self,
        ) -> (
            KernelDiagSummary,
            [Option<TaskDiagSnapshot>; board::kernel_config::MAX_TASKS],
            usize,
        ) {
            let mut tasks = [None; board::kernel_config::MAX_TASKS];
            tasks[0] = Some(TaskDiagSnapshot {
                id: TaskId(0),
                base_priority: Priority(1),
                effective_priority: Priority(1),
                privilege: PrivilegeLevel::Privileged,
                has_mpu_isolation: false,
                is_idle: false,
                state: TaskState::Running,
                dispatch_count: 120,
                run_ticks: 150,
                stack_capacity_bytes: 1024,
                stack_current_bytes: 64,
                stack_peak_bytes: 256,
            });
            let sum = KernelDiagSummary {
                uptime_ticks: 1200,
                task_count: 1,
                faulted_task_count: 0,
                contained_fault_total: 2,
                active_timers: 1,
                busy_ticks: 150,
                idle_ticks: 1050,
                cpu_busy_permille: 125,
                tickless_suppressed_ticks: 980,
                tickless_sleep_entries: 98,
            };
            (sum, tasks, 1)
        }
        fn trigger_fault(&mut self, trigger: FaultTrigger) {
            self.last_trigger = trigger;
        }
        fn start_selftest(&mut self) {
            self.selftest_started = true;
        }
        fn request_emulator_quit(&mut self) {}
    }

    #[test]
    fn an505_runtime_assembly_mpu_isolation_and_shell_adapter() {
        let mut uart: CmsdkApbUartRegs = unsafe { core::mem::zeroed() };
        let mut mpu: Armv8mMpuRegs = unsafe { core::mem::zeroed() };
        mpu.typer = 8 << 8;
        let mut shcsr: u32 = 0;
        let mut systick: SysTickRegs = unsafe { core::mem::zeroed() };

        let res = board::BoardResources::take().unwrap();
        let _console = unsafe {
            initialize_runtime(
                &raw mut uart,
                &raw mut mpu,
                &raw mut shcsr,
                &raw mut systick,
                res,
            )
            .unwrap()
        };

        // 25 MHz / 1000 Hz = reload 24,999
        assert_eq!(systick.rvr, 24_999);
        assert_eq!(
            mpu.ctrl,
            Armv8mMpuRegs::CTRL_ENABLE | Armv8mMpuRegs::CTRL_PRIVDEFENA
        );
        // 2 つの独立した非特権アリーナ同士が互いにアクセス遮断されることを確認
        let profile_b = build_an505_mpu_profile(0x3802_0000, 1536);
        assert!(check_unprivileged_access(&profile_b, 0x3802_0100, 8, true, false).is_ok());
        assert!(check_unprivileged_access(&profile_b, 0x3801_0000, 4, true, false).is_err());

        // 非特権タスク用 MPU プロファイルが自分のアリーナと RO Flash 以外（カーネル RAM 0x3800_0000 や UART0 0x5020_0000）を遮断することを確認
        let profile = build_an505_mpu_profile(0x3801_0000, 2048);
        assert!(check_unprivileged_access(&profile, 0x1000_0100, 4, false, true).is_ok());
        assert!(check_unprivileged_access(&profile, 0x3801_0200, 8, true, false).is_ok());
        assert!(check_unprivileged_access(&profile, 0x3800_0040, 4, true, false).is_err());
        assert!(check_unprivileged_access(&profile, 0x5020_0000, 4, true, false).is_err());

        // DI 型 Shell コマンドディスパッチの検証
        let cmds = build_qemu_demo_commands::<MockDemoPort>();
        let shell: InteractiveShell<'_, QemuShellContext<'_, MockDemoPort>, 64, 6> =
            InteractiveShell::new(&cmds);
        let mut mock_port = MockDemoPort {
            last_trigger: FaultTrigger::None,
            selftest_started: false,
        };
        let mut ctx = QemuShellContext {
            port: &mut mock_port,
            os_version: "0.1.0+0",
            board_name: board::BOARD_NAME,
            mcu_name: board::MCU_NAME,
            flash_kb: board::FLASH_KB,
            ram_kb: board::RAM_KB,
        };
        let mut out = MockSerial(Vec::new());

        shell.execute_line(&mut ctx, "status", &mut out).unwrap();
        let text = core::str::from_utf8(&out.0).unwrap();
        assert!(text.contains("vault=0x5AFEC0DE [INTACT]"));
        assert!(text.contains("missed=0"));

        out.0.clear();
        shell.execute_line(&mut ctx, "ps", &mut out).unwrap();
        let ps_text = core::str::from_utf8(&out.0).unwrap();
        assert!(ps_text.contains("[DIAG] uptime=1200t cpu_busy=12.5%"));
        assert!(ps_text.contains("tickless_saved=980t/98x"));
        assert!(ps_text.contains("stack=64/256/1024B(25%)"));

        shell.execute_line(&mut ctx, "fault mpu", &mut out).unwrap();
        assert_eq!(ctx.port.last_trigger, FaultTrigger::MpuWildWrite);

        shell.execute_line(&mut ctx, "selftest", &mut out).unwrap();
        assert!(ctx.port.selftest_started);
    }
}
