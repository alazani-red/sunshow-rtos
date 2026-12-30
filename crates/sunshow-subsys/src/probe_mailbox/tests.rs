use super::*;
use core::mem::offset_of;

const INFO: DeviceInfo<'static> = DeviceInfo {
    version: "0.5.0+0",
    board: "sample",
    mcu: "ATmega4809",
    flash_kb: 48,
    ram_kb: 6,
    tick_hz: 1000,
};

// 模擬ホストは要求番号を最後に書く。引数・予約領域の不正も再現できる。
fn stage(m: &mut Mailbox, seq: u8, op: u8) {
    m.data[..REQUEST].fill(0);
    m.data[0] = op;
    m.data[REQUEST - 1] = crc8(seq, &m.data[..REQUEST - 1]);
    m.request = seq;
}

fn answer(m: &Mailbox) -> &[u8] {
    assert_eq!(m.request, m.ack);
    let frame = &m.data[..usize::from(m.length)];
    let (crc, body) = frame.split_last().unwrap();
    assert_eq!(*crc, crc8(m.ack, body));
    body
}

#[test]
fn wire_layout_and_ping_match_host() {
    assert_eq!(offset_of!(Mailbox, request), 8);
    assert_eq!(offset_of!(Mailbox, ack), 9);
    assert_eq!(offset_of!(Mailbox, length), 10);
    assert_eq!(offset_of!(Mailbox, heartbeat), 11);
    assert_eq!(offset_of!(Mailbox, data), 12);
    let mut m = Mailbox::EMPTY;
    assert_eq!(m.magic, [0; 8]);
    // SAFETY: 単一スレッドでホストとターゲットが交互に同じ領域を使用する。
    let mut shell = unsafe { Server::attach(&raw mut m) };
    assert_eq!(&m.magic, b"SUNSH\x01\x20\x60");
    shell.poll(&INFO, || unreachable!());
    assert_eq!((m.heartbeat, m.ack, m.length), (1, 0, 0));
    stage(&mut m, 42, 1);
    assert_eq!(m.data[31], 0x55);
    shell.poll(&INFO, || unreachable!());
    assert_eq!((m.heartbeat, m.ack, m.length), (2, 42, 3));
    assert_eq!(&m.data[..3], &[1, 0, 0x39]);
}

#[test]
fn read_only_commands_wrap_and_do_not_repeat() {
    let mut m = Mailbox::EMPTY;
    // SAFETY: 有効なローカル領域を単一の模擬ホストと同期して利用する。
    let mut shell = unsafe { Server::attach(&raw mut m) };
    stage(&mut m, 253, 2);
    shell.poll(&INFO, || unreachable!());
    assert_eq!(answer(&m), b"\x02\x000.5.0+0");
    stage(&mut m, 254, 3);
    shell.poll(&INFO, || unreachable!());
    assert_eq!(answer(&m), b"\x03\x00\x30\0\0\0\x06\0\0\0sample\0ATmega4809");
    stage(&mut m, 255, 4);
    shell.poll(&INFO, || (0x1_0000_0002, true));
    assert_eq!(answer(&m), &[4, 0, 2, 0, 0, 0, 1, 0, 0, 0, 232, 3, 0, 0]);
    stage(&mut m, 1, 5);
    shell.poll(&INFO, || (7, true));
    let status = [5, 0, 7, 0, 0, 0, 0, 0, 0, 0, 232, 3, 0, 0, 1];
    assert_eq!(answer(&m), status);
    shell.poll(&INFO, || unreachable!());
    assert_eq!(answer(&m), status);
}

#[test]
fn invalid_frames_never_sample() {
    let mut m = Mailbox::EMPTY;
    // SAFETY: このテスト専用の領域に同期した模擬要求のみ注入する。
    let mut shell = unsafe { Server::attach(&raw mut m) };
    for (seq, bad_offset) in [(1, 1), (2, 2), (3, 30), (4, 31)] {
        stage(&mut m, seq, 5);
        m.data[bad_offset] ^= 1;
        if bad_offset != 31 {
            m.data[31] = crc8(seq, &m.data[..31]);
        }
        shell.poll(&INFO, || unreachable!());
        assert_eq!(answer(&m), [5, INVALID]);
    }
    stage(&mut m, 5, 0xff);
    shell.poll(&INFO, || unreachable!());
    assert_eq!(answer(&m), [0xff, INVALID]);
}

#[test]
fn reply_reserves_space_for_crc_and_refuses_truncation() {
    let mut m = Mailbox::EMPTY;
    // SAFETY: このテスト専用の領域に同期した模擬要求のみ注入する。
    let mut shell = unsafe { Server::attach(&raw mut m) };
    for (seq, len) in [(1, 93), (2, 94), (3, 95)] {
        let version = "x".repeat(len);
        let info = DeviceInfo { version: &version, ..INFO };
        stage(&mut m, seq, 2);
        shell.poll(&info, || unreachable!());
        if len == 93 {
            assert_eq!(m.length, 96);
            assert_eq!(&answer(&m)[2..], version.as_bytes());
        } else {
            assert_eq!(answer(&m), [2, TOO_LONG]);
        }
    }
}

fn stage_tasks(m: &mut Mailbox, seq: u8, start: u8) {
    stage(m, seq, 7);
    m.data[1] = 1;
    m.data[2] = start;
    m.data[31] = crc8(seq, &m.data[..31]);
}

#[test]
fn kernel_diagnostics_page_tasks_and_preserve_fault_notifications() {
    use sunshow_kernel::{
        __arch::HostArch, FaultKind, KernelCell, Priority, PrivilegeLevel, TaskId, TaskStackInit,
    };
    let kernel = KernelCell::<HostArch, 6, 0>::new();
    let mut stacks = [[sunshow_kernel::STACK_PAINT_CANARY_BYTE; 80]; 5];
    for (i, stack) in stacks.iter_mut().enumerate() {
        stack[48] = 0;
        let limit = stack.as_ptr() as usize;
        let init = TaskStackInit::new_painted(limit + 64, limit, limit + 80);
        if i == 4 {
            kernel.spawn_idle_task(init).unwrap();
        } else {
            kernel
                .spawn_task(Priority(2), PrivilegeLevel::Unprivileged, init)
                .unwrap();
        }
    }
    kernel.with(|rt| {
        rt.on_context_switch(0);
        rt.report_task_fault(TaskId(2), FaultKind::TaskPanic, 0, 0)
            .unwrap();
    });
    kernel.advance_ticks(7);
    let mut m = Mailbox::EMPTY;
    // SAFETY: このテスト専用の領域を単一スレッドで交互に利用する。
    let mut shell = unsafe { Server::attach(&raw mut m) };
    stage(&mut m, 42, 6);
    shell.poll_with_kernel(&INFO, &kernel, || true);
    let response = answer(&m);
    assert_eq!(response.len(), 38);
    assert_eq!(&response[..2], &[6, OK]);
    assert_eq!(&response[2..10], &7u64.to_le_bytes());
    assert_eq!(&response[10..18], &[232, 3, 0, 0, 1, 5, 0, 1]);
    assert_eq!(&response[18..22], &1u32.to_le_bytes());
    assert_eq!(&response[22..30], &7u64.to_le_bytes());
    assert_eq!(&response[30..], &0u64.to_le_bytes());
    stage_tasks(&mut m, 43, 0);
    shell.poll_with_kernel(&INFO, &kernel, || unreachable!());
    let page = answer(&m);
    assert_eq!(page.len(), 3 + 4 * 21);
    assert_eq!(&page[..8], &[7, OK, 4, 0, 1, 2, 0, 0]);
    assert_eq!(&page[8..12], &1u32.to_le_bytes());
    assert_eq!(&page[12..16], &7u32.to_le_bytes());
    assert_eq!(&page[16..20], &80u32.to_le_bytes());
    assert_eq!(&page[20..24], &32u32.to_le_bytes());
    assert_eq!(&page[45..50], &[2, 4, 2, 0, 3]);
    stage_tasks(&mut m, 44, 4);
    shell.poll_with_kernel(&INFO, &kernel, || unreachable!());
    assert_eq!(answer(&m).len(), 24);
    assert_eq!(&answer(&m)[..8], &[7, OK, 0, 4, 0, 255, 1, 0]);
    assert_eq!(kernel.with(|rt| rt.pending_contained_faults()), 1);
}

#[test]
fn diagnostic_commands_are_opt_in_and_validate_requests_before_sampling() {
    use sunshow_kernel::{__arch::HostArch, PrivilegedKernelCell};
    let kernel = PrivilegedKernelCell::<HostArch, 2, 1>::new();
    let mut m = Mailbox::EMPTY;
    // SAFETY: このテスト専用の領域を単一スレッドで交互に利用する。
    let mut shell = unsafe { Server::attach(&raw mut m) };
    for op in [6, 7] {
        stage(&mut m, op, op);
        shell.poll(&INFO, || unreachable!());
        assert_eq!(answer(&m), &[op, INVALID]);
    }
    for (seq, offset, bad) in [(8, 1, 0), (9, 2, 2), (10, 30, 1), (11, 31, 1)] {
        stage_tasks(&mut m, seq, 0);
        if offset == 31 {
            m.data[31] ^= bad;
        } else {
            m.data[offset] = bad;
            m.data[31] = crc8(seq, &m.data[..31]);
        }
        shell.poll_with_kernel(&INFO, &kernel, || unreachable!());
        assert_eq!(answer(&m), &[7, INVALID]);
    }
    stage(&mut m, 12, 6);
    m.data[31] ^= 1;
    shell.poll_with_kernel(&INFO, &kernel, || unreachable!());
    assert_eq!(answer(&m), &[6, INVALID]);
    stage_tasks(&mut m, 13, 0);
    shell.poll_with_kernel(&INFO, &kernel, || unreachable!());
    assert_eq!(answer(&m), &[7, OK, 0]);
    stage(&mut m, 14, 6);
    shell.poll_with_kernel(&INFO, &kernel, || false);
    assert_eq!(&answer(&m)[..2], &[6, OK]);
    shell.poll_with_kernel(&INFO, &kernel, || unreachable!());
    stage(&mut m, 15, 5);
    shell.poll_with_kernel(&INFO, &kernel, || true);
    assert_eq!(
        answer(&m),
        &[5, OK, 0, 0, 0, 0, 0, 0, 0, 0, 232, 3, 0, 0, 1]
    );
}

#[test]
fn boot_diagnostics_mailbox_reports_reset_and_crash_and_rejects_when_disabled() {
    use crate::diag::BootDiagnostics;
    use sunshow_hal::ResetReason;
    use sunshow_kernel::{__arch::HostArch, CrashRecord, FaultKind, PrivilegedKernelCell, TaskId};

    let kernel = PrivilegedKernelCell::<HostArch, 2, 1>::new();
    let mut m = Mailbox::EMPTY;
    // SAFETY: このテスト専用の領域を単一スレッドで交互に利用する。
    let mut shell = unsafe { Server::attach(&raw mut m) };

    // poll_with_kernel では op=8 (BOOT) を明示的に INVALID で拒否する。
    stage(&mut m, 1, 8);
    shell.poll_with_kernel(&INFO, &kernel, || unreachable!());
    assert_eq!(answer(&m), &[8, INVALID]);

    // クラッシュなし
    let clean = BootDiagnostics::new(ResetReason::POWER_ON | ResetReason::EXTERNAL_PIN, None);
    stage(&mut m, 2, 8);
    shell.poll_with_kernel_and_boot(&INFO, &kernel, &clean, || unreachable!());
    let resp = answer(&m);
    assert_eq!(resp.len(), 2 + 21);
    assert_eq!(&resp[..2], &[8, OK]);
    assert_eq!(
        &resp[2..4],
        &(ResetReason::POWER_ON | ResetReason::EXTERNAL_PIN)
            .bits()
            .to_le_bytes()
    );
    assert!(resp[4..].iter().all(|&b| b == 0));

    // クラッシュあり
    let crash = CrashRecord::with_details(
        TaskId(2),
        FaultKind::BusFault,
        0x0800_1234,
        0x0800_5678,
        0x2000_ABCD,
        0x0000_8200,
    );
    let dirty = BootDiagnostics::new(ResetReason::WATCHDOG, Some(crash));
    stage(&mut m, 3, 8);
    shell.poll_with_kernel_and_boot(&INFO, &kernel, &dirty, || unreachable!());
    let resp = answer(&m);
    assert_eq!(resp.len(), 2 + 21);
    assert_eq!(&resp[..2], &[8, OK]);
    assert_eq!(&resp[2..4], &ResetReason::WATCHDOG.bits().to_le_bytes());
    assert_eq!(&resp[4..7], &[1, 2, FaultKind::BusFault as u8]);
    assert_eq!(&resp[7..11], &0x0800_1234u32.to_le_bytes());
    assert_eq!(&resp[11..15], &0x0800_5678u32.to_le_bytes());
    assert_eq!(&resp[15..19], &0x2000_ABCDu32.to_le_bytes());
    assert_eq!(&resp[19..23], &0x0000_8200u32.to_le_bytes());
}
