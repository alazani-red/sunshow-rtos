#![no_std]
//! `sunshow-minimal`: TOML＋Overlay 型安全コード生成、極小プリエンプティブ・スケジューラ、
//! タスク内 `async` チャネル連携、論理 Watchdog、および Interactive Shell を統合した
//! 最小リファレンスファームウェアコア。

#[cfg(test)]
extern crate std;

use core::pin::pin;
use core::task::Poll;
use sunshow_arch::{Arch, CortexMArch, PrivilegeLevel};
use sunshow_hal::HalError;
use sunshow_kernel::{
    AsyncChannel, AtomicWakeFlag, FaultKind, FaultResolution, KernelError, KernelRuntime, Priority,
    TaskId, prepare_task_stack,
};
use sunshow_subsys::TaskWatchdog;

#[cfg(feature = "shell")]
use sunshow_hal::SerialPort;
#[cfg(feature = "shell")]
use sunshow_subsys::{InteractiveShell, ShellCommand};

/// パニック・緊急フォルト発生時に `core::fmt` を一切使わず原因を残す静的クラッシュスロット。
#[cfg(all(feature = "bare-metal", not(test)))]
static mut LAST_CRASH_RECORD: sunshow_kernel::CrashRecord =
    sunshow_kernel::CrashRecord::new(TaskId(u8::MAX), FaultKind::TaskPanic, 0);

#[cfg(all(feature = "bare-metal", not(test)))]
#[panic_handler]
fn sunshow_minimal_panic_handler(_info: &core::panic::PanicInfo<'_>) -> ! {
    let _ = CortexMArch::enter_critical();
    // SAFETY: 割り込み遮断済みかつパニック終了パスでの単一書き込み。
    unsafe {
        core::ptr::write_volatile(
            &raw mut LAST_CRASH_RECORD,
            sunshow_kernel::CrashRecord::new(TaskId(u8::MAX), FaultKind::TaskPanic, 0),
        );
    }
    loop {
        CortexMArch::wait_for_interrupt();
    }
}

/// `build.rs` により `board.toml` + `app.overlay.toml` から自動生成された型安全ボード定義。
pub mod board {
    include!(concat!(env!("OUT_DIR"), "/board_gen.rs"));
}

/// OS バージョン文字列（Cargo パッケージバージョンと同期）。
pub const OS_VERSION: &str = env!("CARGO_PKG_VERSION");

/// タスクごとの静的スタック領域（各 256 バイト = 64 words、最小構成検証用）。
static mut CONTROL_TASK_STACK: [u32; 64] = [0; 64];
static mut COMM_TASK_STACK: [u32; 64] = [0; 64];

/// 制御タスク → `async` 通信タスク間の静的固定長チャネル（ヒープ 0 バイト）。
static TELEMETRY_CHANNEL: AsyncChannel<CortexMArch, u32, 4> = AsyncChannel::new();
static ASYNC_WAKE: AtomicWakeFlag = AtomicWakeFlag::new();

/// 最小システム状態（すべてのカーネル構造体を Const Generics で静的サイズ確定）。
pub struct MinimalRuntime {
    pub runtime: KernelRuntime<{ board::kernel_config::MAX_TASKS }>,
    pub watchdog: TaskWatchdog<{ board::kernel_config::MAX_TASKS }>,
    pub control_task: TaskId,
    pub comm_task: TaskId,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BootError {
    Hal(HalError),
    Arch(sunshow_arch::ArchError),
    Kernel(KernelError),
    Watchdog(sunshow_subsys::WatchdogError),
}

fn dummy_task_entry() -> ! {
    loop {
        core::hint::spin_loop();
    }
}

impl MinimalRuntime {
    /// ボード資源の単一初期化、Cortex-M 初期スタック構築、統合ランタイムへのタスク登録、Watchdog 設定を行う。
    pub fn boot(
        ctrl_stack: &mut [u32],
        comm_stack: &mut [u32],
    ) -> Result<(Self, board::BoardResources), BootError> {
        let resources = board::BoardResources::take().map_err(BootError::Hal)?;

        let ctrl_sp = prepare_task_stack(ctrl_stack, dummy_task_entry).map_err(BootError::Arch)?;
        let comm_sp = prepare_task_stack(comm_stack, dummy_task_entry).map_err(BootError::Arch)?;

        let mut runtime = KernelRuntime::new();
        // 高優先度：特権制御タスク
        let control_task = runtime
            .spawn_task(Priority(1), PrivilegeLevel::Privileged, ctrl_sp)
            .map_err(BootError::Kernel)?;

        // 中優先度：通信・非同期 I/O タスク（MPU 有効ボードでは自動的に非特権隔離モードで起動）
        let comm_priv = if board::kernel_config::MPU_ENABLED {
            PrivilegeLevel::Unprivileged
        } else {
            PrivilegeLevel::Privileged
        };
        let comm_task = runtime
            .spawn_task(Priority(2), comm_priv, comm_sp)
            .map_err(BootError::Kernel)?;

        let mut watchdog = TaskWatchdog::new();
        watchdog
            .register(control_task, 1000, 0)
            .map_err(BootError::Watchdog)?;
        watchdog
            .register(comm_task, 2000, 0)
            .map_err(BootError::Watchdog)?;

        Ok((
            Self {
                runtime,
                watchdog,
                control_task,
                comm_task,
            },
            resources,
        ))
    }

    /// 1 サイクル分のハイブリッド実行（制御タスク送信 → PendSV ディスパッチ → タスク内 `async` 受信 → Watchdog 監視）を駆動する。
    pub fn step_cycle<A: Arch>(
        &mut self,
        channel: &AsyncChannel<A, u32, 4>,
        wake_flag: &AtomicWakeFlag,
        sample_value: u32,
    ) -> Result<Option<u32>, KernelError> {
        let _ = self.runtime.on_tick();
        let now = self.runtime.now_ticks();

        // 1. 高優先度制御タスクのスケジュールとデータ送出
        let active = self.runtime.on_pendsv(0).map(|d| d.id);
        if active == Some(self.control_task) {
            channel.try_send(sample_value)?;
            let _ = self.watchdog.feed(self.control_task, now);
            // 制御処理完了後、次 tick までスリープへ遷移
            self.runtime.scheduler_mut().sleep_task(self.control_task, 1)?;
        }

        // 2. 次に優先度の高い通信タスクへスイッチし、タスク内 async Future を 1 ステップ駆動
        let next_active = self.runtime.on_pendsv(0).map(|d| d.id);
        let mut received = None;
        if next_active == Some(self.comm_task) {
            wake_flag.wake();
            let mut fut = pin!(channel.recv());
            if let Some(Poll::Ready(val)) = wake_flag.poll_if_woken(fut.as_mut()) {
                received = Some(val);
            }
            let _ = self.watchdog.feed(self.comm_task, now);
        }

        // 3. もし Watchdog タイムアウトが発生していれば段階的フォルト封じ込めを実行
        if let Some(hung_id) = self.watchdog.check_expired(now) {
            let resolution =
                self.runtime
                    .report_task_fault(hung_id, FaultKind::WatchdogTimeout, 0, 0)?;
            if matches!(resolution, FaultResolution::Fatal(_)) {
                A::pend_context_switch();
            }
        }

        Ok(received)
    }
}

#[cfg(feature = "shell")]
fn cmd_version(_ctx: &mut (), _args: &[&str], io: &mut dyn SerialPort) -> Result<(), HalError> {
    io.write_bytes(b"sunshow-rtos ")?;
    io.write_bytes(OS_VERSION.as_bytes())?;
    io.write_bytes(b"\r\n")
}

#[cfg(feature = "shell")]
fn cmd_board(_ctx: &mut (), _args: &[&str], io: &mut dyn SerialPort) -> Result<(), HalError> {
    io.write_bytes(b"board=")?;
    io.write_bytes(board::BOARD_NAME.as_bytes())?;
    io.write_bytes(b" mcu=")?;
    io.write_bytes(board::MCU_NAME.as_bytes())?;
    io.write_bytes(b"\r\n")
}

#[cfg(feature = "shell")]
pub const MINIMAL_SHELL_COMMANDS: &[ShellCommand<()>] = &[
    ShellCommand {
        name: "version",
        summary: "Show sunshow-rtos firmware version",
        handler: cmd_version,
    },
    ShellCommand {
        name: "board",
        summary: "Show target board and MCU name",
        handler: cmd_board,
    },
];

/// フットプリント計測用エントリポイント：リンカの Dead Code Elimination で消えないよう
/// 最小カーネルの起動・ハイブリッド実行・フォルト制御パスを実体化する。
#[unsafe(no_mangle)]
pub extern "C" fn sunshow_minimal_kernel_entry(sample: u32) -> u32 {
    // SAFETY: シングルスレッドのブートエントリ内で静的スタック領域を初期化する。
    let stacks = unsafe {
        (
            &mut *(&raw mut CONTROL_TASK_STACK),
            &mut *(&raw mut COMM_TASK_STACK),
        )
    };

    let Ok((mut rt, res)) = MinimalRuntime::boot(stacks.0, stacks.1) else {
        return 0;
    };

    // Overlay で追加された aux_out ピンとコンソール設定がゼロコストで実体化されていることを確認
    let _aux_pin = res.gpio.aux_out.pin_number();
    let _baud = res.uart.console.baudrate;

    let step_res = match rt.step_cycle(&TELEMETRY_CHANNEL, &ASYNC_WAKE, sample) {
        Ok(Some(v)) => v,
        _ => 0,
    };

    #[cfg(feature = "shell")]
    {
        step_res.wrapping_add(sunshow_minimal_shell_poll(sample as u8) as u32)
    }
    #[cfg(not(feature = "shell"))]
    {
        step_res
    }
}

/// Shell feature 有効時の対話コマンド実行エントリ（サイズ計測にも確実に含まれるよう公開）。
#[cfg(feature = "shell")]
#[unsafe(no_mangle)]
pub extern "C" fn sunshow_minimal_shell_poll(byte: u8) -> u8 {
    struct SinkSerial(u8);
    impl SerialPort for SinkSerial {
        fn write_bytes(&mut self, bytes: &[u8]) -> Result<(), HalError> {
            for &b in bytes {
                self.0 = self.0.wrapping_add(core::hint::black_box(b));
            }
            Ok(())
        }
        fn read_byte(&mut self) -> Result<Option<u8>, HalError> {
            Ok(None)
        }
    }
    let mut shell: InteractiveShell<'_, (), 64, 4> = InteractiveShell::new(MINIMAL_SHELL_COMMANDS);
    let mut io = SinkSerial(0);
    let _ = shell.poll_byte(&mut (), byte, &mut io);
    let _ = shell.poll_byte(&mut (), b'\n', &mut io);
    io.0
}

#[cfg(test)]
mod tests {
    use super::*;
    #[cfg(feature = "shell")]
    use std::vec::Vec;
    use sunshow_arch::HostArch;
    #[cfg(feature = "shell")]
    use sunshow_hal::SerialPort;

    #[cfg(feature = "shell")]
    struct VecSerial(Vec<u8>);
    #[cfg(feature = "shell")]
    impl SerialPort for VecSerial {
        fn write_bytes(&mut self, bytes: &[u8]) -> Result<(), HalError> {
            self.0.extend_from_slice(bytes);
            Ok(())
        }
        fn read_byte(&mut self) -> Result<Option<u8>, HalError> {
            Ok(None)
        }
    }

    #[test]
    fn end_to_end_toml_codegen_hybrid_kernel_and_shell() {
        // Overlay で max_tasks = 4, aux_out = PC6 が合成されていることを検証
        assert_eq!(board::kernel_config::MAX_TASKS, 4);
        assert_eq!(core::mem::size_of::<board::BoardGpio>(), 0);

        let mut s1 = [0u32; 64];
        let mut s2 = [0u32; 64];
        let (mut rt, res) = MinimalRuntime::boot(&mut s1, &mut s2).unwrap();

        assert_eq!(res.gpio.aux_out.port(), 'C');
        assert_eq!(res.gpio.aux_out.pin_number(), 6);
        assert_eq!(res.uart.console.baudrate, 115_200);

        // BoardResources の二重取得は安全に BusBusy エラーで拒否される
        assert_eq!(board::BoardResources::take().err(), Some(HalError::BusBusy));

        // 制御タスク → タスク内 async 受信の 1 サイクル実行
        let ch: AsyncChannel<HostArch, u32, 4> = AsyncChannel::new();
        let wake = AtomicWakeFlag::new();
        let out = rt.step_cycle(&ch, &wake, 12345).unwrap();
        assert_eq!(out, Some(12345));

        // Interactive Shell のコマンド応答確認
        #[cfg(feature = "shell")]
        {
            let shell: InteractiveShell<'_, (), 64, 4> =
                InteractiveShell::new(MINIMAL_SHELL_COMMANDS);
            let mut io = VecSerial(Vec::new());
            shell.execute_line(&mut (), "board", &mut io).unwrap();
            let text = core::str::from_utf8(&io.0).unwrap();
            assert!(text.contains(board::BOARD_NAME));
            assert!(text.contains(board::MCU_NAME));
        }
    }
}
