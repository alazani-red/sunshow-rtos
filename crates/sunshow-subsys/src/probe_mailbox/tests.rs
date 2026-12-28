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
